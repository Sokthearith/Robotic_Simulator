"""The telemetry recorder and its CSV (P5-T5, ADR-0012)."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from robotic_simulator.analysis.types import Recording
from robotic_simulator.hardware.manager import TelemetryFrame
from robotic_simulator.hardware.mapping import ChannelMapping, JointMapping
from robotic_simulator.telemetry import MAX_RECORDING_SECONDS, MAX_RECORDINGS, Recorder
from robotic_simulator.telemetry.csv import COLUMNS, read_csv, write_csv
from robotic_simulator.telemetry.recorder import MappedTrace, TelemetryRecorder

RATE = 500
FIELDS = ("pos", "vel", "cur", "err", "out")
SHOULDER = ChannelMapping("shoulder", "dev1", 0)
ELBOW = ChannelMapping("elbow", "dev1", 1)


def frame(i: int, device: str = "dev1", channels: int = 2, rate: int = RATE) -> TelemetryFrame:
    """Frame ``i``: every field of channel ``c`` is a distinct function of ``i``."""
    t = i / rate
    rows = tuple(
        {
            "pos": math.sin(t + c) + 0.1 * c,
            "vel": math.cos(t + c),
            "cur": 0.5 + 0.01 * c + 1e-4 * i,
            "err": 1e-3 * math.sin(3 * t + c),
            "out": 0.2 * math.cos(2 * t) - c,
        }
        for c in range(channels)
    )
    return TelemetryFrame(device, t, rows)


def make(fields: tuple[str, ...] = FIELDS, rate: int = RATE) -> TelemetryRecorder:
    recorder = TelemetryRecorder(clock=lambda: 1_796_724_000.25)
    recorder.configure("dev1", fields=fields, rate_hz=rate, firmware="0.5.0")
    return recorder


def feed(recorder: TelemetryRecorder, start: int, stop: int, **kw: int) -> None:
    for i in range(start, stop):
        recorder.add(frame(i, **kw))


def test_it_implements_the_recorder_protocol() -> None:
    recorder: Recorder = TelemetryRecorder()
    assert isinstance(recorder, TelemetryRecorder)


# -- recordings -------------------------------------------------------------------
def test_a_recording_keeps_the_frames_between_start_and_stop() -> None:
    recorder = make()
    feed(recorder, 0, 100)
    rid = recorder.start([SHOULDER, ELBOW], gains={"shoulder": {"kp": 2.5}}, robot="scara")
    assert recorder.recording_id == rid
    assert recorder.get(rid) is None  # kept once it stops
    feed(recorder, 100, 350)
    recording = recorder.stop()
    assert recording is not None and recording.id == rid
    assert recorder.stop() is None
    assert recorder.get(rid) is recording
    shoulder = recording.trace("shoulder")
    assert len(shoulder.t) == 250
    assert shoulder.t[0] == 100 / RATE and shoulder.t[-1] == 349 / RATE
    assert set(shoulder.fields) == set(FIELDS)
    assert shoulder.fields["pos"][0] == frame(100).channels[0]["pos"]
    assert recording.trace("elbow").fields["vel"][-1] == frame(349).channels[1]["vel"]
    assert shoulder.gains == {"kp": 2.5} and recording.trace("elbow").gains == {}
    assert recording.rate_hz == {"dev1": RATE}
    assert recording.firmware == {"dev1": "0.5.0"}
    assert recording.robot == "scara"
    assert recording.started_at == 1_796_724_000.25


def test_seconds_stops_a_recording_by_itself_and_tells_on_stop() -> None:
    recorder = make()
    stopped: list[Recording] = []
    recorder.on_stop = stopped.append
    rid = recorder.start([SHOULDER, ELBOW], seconds=10)
    feed(recorder, 0, 6000)
    assert recorder.recording_id is None
    assert [r.id for r in stopped] == [rid]
    trace = recorder.get(rid).trace("shoulder")  # type: ignore[union-attr]
    assert len(trace.t) == 10 * RATE  # t - t0 < 10 s
    assert trace.t[-1] - trace.t[0] < 10


def test_a_device_clock_going_back_stops_a_recording() -> None:
    """A reboot mid-recording: the recording ends at the last frame before it."""
    recorder = make(rate=100)
    stopped: list[Recording] = []
    recorder.on_stop = stopped.append
    feed(recorder, 50_000, 50_100, rate=100)
    rid = recorder.start([SHOULDER], seconds=10)
    feed(recorder, 50_100, 50_150, rate=100)
    feed(recorder, 0, 200, rate=100)  # t is back at 0
    assert recorder.recording_id is None and [r.id for r in stopped] == [rid]
    trace = recorder.get(rid).trace("shoulder")  # type: ignore[union-attr]
    assert len(trace.t) == 50 and trace.t[0] == 501.0 and trace.t[-1] == 501.49


def test_a_reboot_back_to_a_time_after_the_first_frame_still_stops_it() -> None:
    recorder = make(rate=100)
    rid = recorder.start([SHOULDER], seconds=10)
    feed(recorder, 10, 200, rate=100)  # t = 0.1 .. 1.99
    feed(recorder, 50, 60, rate=100)  # the clock restarts at 0.5
    assert recorder.recording_id is None
    trace = recorder.get(rid).trace("shoulder")  # type: ignore[union-attr]
    assert len(trace.t) == 190 and trace.t[-1] == 1.99


def test_a_device_faster_than_its_rate_stops_before_frames_are_lost() -> None:
    """The ring holds 61 s at the configured rate; frames twice as fast fill it in
    30.5 s. The recording stops then, with every frame since its start."""
    recorder = make(rate=100)
    rid = recorder.start([SHOULDER], seconds=60)
    feed(recorder, 0, 200 * 40, rate=200)
    recording = recorder.get(rid)
    assert recording is not None
    trace = recording.trace("shoulder")
    assert trace.t[0] == 0.0 and np.all(np.diff(trace.t) > 0)
    assert len(trace.t) == recorder._rings["dev1"].capacity  # noqa: SLF001
    assert trace.t[-1] - trace.t[0] < 60


def test_a_recording_is_at_most_60_s() -> None:
    recorder = make(rate=100)
    rid = recorder.start([SHOULDER], seconds=600)
    feed(recorder, 0, 100 * 75, rate=100)
    recording = recorder.get(rid)
    assert recording is not None
    assert len(recording.trace("shoulder").t) == 100 * MAX_RECORDING_SECONDS


def test_a_second_start_stops_the_first() -> None:
    recorder = make()
    first = recorder.start([SHOULDER])
    feed(recorder, 0, 10)
    second = recorder.start([ELBOW])
    feed(recorder, 10, 30)
    assert len(recorder.get(first).trace("shoulder").t) == 10  # type: ignore[union-attr]
    assert len(recorder.stop().trace("elbow").t) == 20  # type: ignore[union-attr]
    assert second != first


def test_only_the_last_20_recordings_are_kept() -> None:
    recorder = make()
    ids = []
    for k in range(MAX_RECORDINGS + 5):
        ids.append(recorder.start([SHOULDER]))
        feed(recorder, k, k + 1)
        recorder.stop()
    assert len(set(ids)) == len(ids)
    assert all(recorder.get(i) is None for i in ids[:5])
    assert all(recorder.get(i) is not None for i in ids[5:])


def test_last_cuts_the_newest_seconds_from_the_buffer_and_keeps_it() -> None:
    recorder = make()
    feed(recorder, 0, 5 * RATE)
    recording = recorder.last([SHOULDER, ELBOW], 2.0)
    trace = recording.trace("elbow")
    assert len(trace.t) == 2 * RATE + 1  # both ends: 2.998 - 0.998 = 2.0
    assert trace.t[-1] == (5 * RATE - 1) / RATE
    assert recorder.get(recording.id) is recording
    with pytest.raises(ValueError, match="positive"):
        recorder.last([SHOULDER], 0)
    stepped = recorder.last([SHOULDER], 1.0, gains={"shoulder": {"kp": 3.0}}, robot="scara")
    assert stepped.robot == "scara" and stepped.trace("shoulder").gains == {"kp": 3.0}
    assert "# robot: scara" in write_csv(stepped)


# -- the ring buffer --------------------------------------------------------------
def test_the_ring_buffer_wraps_and_keeps_the_newest_minute() -> None:
    rate = 50
    recorder = make(rate=rate)
    total = rate * 200  # over three times round the buffer
    feed(recorder, 0, total, rate=rate)
    held = recorder.buffered("dev1")
    assert rate * 60 <= held < rate * 62
    recording = recorder.last([SHOULDER, ELBOW], 60.0)
    trace = recording.trace("shoulder")
    assert len(trace.t) == rate * 60 + 1
    expected = np.arange(total - len(trace.t), total) / rate
    np.testing.assert_array_equal(trace.t, expected)
    pos = [frame(i, rate=rate).channels[0]["pos"] for i in range(total - len(trace.t), total)]
    np.testing.assert_array_equal(trace.fields["pos"], pos)
    # A recording across the wrap point is in order too.
    rid = recorder.start([ELBOW])
    n = rate * 50
    feed(recorder, total, total + n, rate=rate)
    elbow = recorder.stop().trace("elbow")  # type: ignore[union-attr]
    assert recorder.get(rid) is not None
    np.testing.assert_array_equal(elbow.t, np.arange(total, total + n) / rate)
    vel = [frame(i, rate=rate).channels[1]["vel"] for i in range(total, total + n)]
    np.testing.assert_array_equal(elbow.fields["vel"], vel)


def test_add_is_constant_time() -> None:
    recorder = make()
    frames = [frame(i) for i in range(30_000)]
    began = time.perf_counter()
    for f in frames:
        recorder.add(f)
    elapsed = time.perf_counter() - began
    print(f"30,000 frames × 2 channels × 5 fields added in {elapsed * 1000:.0f} ms")
    assert elapsed < 0.5
    # A second pass, over a full buffer, costs the same (no growth).
    began = time.perf_counter()
    for f in frames:
        recorder.add(f)
    assert time.perf_counter() - began < max(0.5, 3 * elapsed)


def test_configure_clears_the_buffer_and_stops_a_recording_on_it() -> None:
    recorder = make()
    stopped: list[Recording] = []
    recorder.on_stop = stopped.append
    feed(recorder, 0, 50)
    rid = recorder.start([SHOULDER])
    feed(recorder, 50, 80)
    recorder.configure("dev1", fields=["pos"], rate_hz=200)
    assert recorder.buffered("dev1") == 0
    assert [r.id for r in stopped] == [rid]
    assert len(recorder.get(rid).trace("shoulder").t) == 30  # type: ignore[union-attr]


# -- odd input ---------------------------------------------------------------------
def test_frames_of_an_unconfigured_device_are_ignored_and_counted() -> None:
    recorder = make()
    for i in range(7):
        recorder.add(frame(i, device="dev2"))
    assert recorder.buffered("dev2") == 0
    assert recorder.ignored_frames == {"dev2": 7}
    with pytest.raises(ValueError, match="'dev2'"):
        recorder.start([ChannelMapping("wrist", "dev2", 0)])
    with pytest.raises(ValueError, match="'dev2'"):
        recorder.last([ChannelMapping("wrist", "dev2", 0)], 1.0)
    assert recorder.recording_id is None


def test_only_the_configured_fields_are_kept_and_missing_values_are_nan() -> None:
    recorder = make(fields=("pos", "err"))
    rid = recorder.start([SHOULDER, ELBOW, ChannelMapping("wrist", "dev1", 5)])
    recorder.add(frame(0))
    recorder.add(TelemetryFrame("dev1", 0.002, ({"pos": 1.0}, {"vel": 3.0})))  # partial
    recorder.add(TelemetryFrame("dev1", 0.004, ({"pos": 2.0, "err": 0.5},)))  # one channel
    recording = recorder.stop()
    assert recording is not None and recording.id == rid
    shoulder, elbow, wrist = recording.joints
    assert set(shoulder.fields) == {"pos", "err"}
    np.testing.assert_array_equal(shoulder.fields["pos"][1:], [1.0, 2.0])
    assert math.isnan(shoulder.fields["err"][1]) and shoulder.fields["err"][2] == 0.5
    assert np.isnan(elbow.fields["pos"][1:]).all()
    assert np.isnan(wrist.fields["pos"]).all() and len(wrist.t) == 3  # no such channel


def test_bad_configure_and_start_arguments_are_refused() -> None:
    recorder = TelemetryRecorder()
    with pytest.raises(ValueError, match="unknown telemetry field"):
        recorder.configure("dev1", fields=["pos", "torque"], rate_hz=100)
    with pytest.raises(ValueError, match="rate_hz"):
        recorder.configure("dev1", fields=["pos"], rate_hz=0)
    recorder.configure("dev1", fields=["pos"], rate_hz=100)
    with pytest.raises(ValueError, match="seconds"):
        recorder.start([SHOULDER], seconds=-1)
    with pytest.raises(ValueError, match="at least one joint"):
        recorder.start([])


# -- the mapping -------------------------------------------------------------------
def test_values_are_on_the_joint_side_through_the_mapping() -> None:
    gear = JointMapping(gear_ratio=50.0, direction=-1, zero_offset=0.1)
    recorder = make()
    recorder.start([ChannelMapping("shoulder", "dev1", 0, gear), ELBOW])
    feed(recorder, 0, 20)
    recording = recorder.stop()
    assert recording is not None
    trace = recording.trace("shoulder")
    assert isinstance(trace, MappedTrace) and trace.mapping == gear
    for k in range(20):
        raw = frame(k).channels[0]
        assert trace.fields["pos"][k] == pytest.approx(gear.to_joint(raw["pos"]), abs=1e-15)
        assert trace.fields["vel"][k] == pytest.approx(raw["vel"] / -50.0, abs=1e-15)
        assert trace.fields["err"][k] == pytest.approx(raw["err"] / -50.0, abs=1e-15)
        assert trace.fields["cur"][k] == raw["cur"]  # as sent
        assert trace.fields["out"][k] == raw["out"]
    # The identity mapping leaves the values alone.
    assert recording.trace("elbow").fields["pos"][3] == frame(3).channels[1]["pos"]


# -- CSV ---------------------------------------------------------------------------
def test_ten_seconds_at_500_hz_on_two_channels_round_trip_through_csv() -> None:
    recorder = make()
    rid = recorder.start(
        [ChannelMapping("shoulder", "dev1", 0, JointMapping(20.0, -1, 0.3)), ELBOW],
        seconds=10,
        gains={"shoulder": {"kp": 2.5, "kd": 0.01}},
        robot="scara",
    )
    feed(recorder, 0, 10 * RATE + 10)
    recording = recorder.get(rid)
    assert recording is not None
    began = time.perf_counter()
    text = write_csv(recording)
    written = time.perf_counter() - began
    lines = text.splitlines()
    assert all(line.startswith("#") for line in lines[: lines.index(",".join(COLUMNS))])
    rows = lines[lines.index(",".join(COLUMNS)) + 1 :]
    print(f"10 s × 500 Hz × 2 channels: {len(rows)} rows, written in {written * 1000:.0f} ms")
    assert len(rows) == 10_000

    back = read_csv(text)
    assert back.id == rid and back.robot == "scara"
    assert back.started_at == recording.started_at
    assert back.rate_hz == {"dev1": RATE} and back.firmware == {"dev1": "0.5.0"}
    for original, read in zip(recording.joints, back.joints, strict=True):
        assert (read.joint, read.device, read.channel) == (
            original.joint,
            original.device,
            original.channel,
        )
        assert read.gains == original.gains
        assert isinstance(read, MappedTrace) and isinstance(original, MappedTrace)
        assert read.mapping == original.mapping
        np.testing.assert_allclose(read.t, original.t, rtol=0, atol=1e-9)
        assert set(read.fields) == set(original.fields)
        for name, values in original.fields.items():
            np.testing.assert_allclose(read.fields[name], values, rtol=0, atol=1e-9)


def test_csv_rows_are_in_time_order_with_target_and_empty_cells() -> None:
    recorder = make(fields=("pos", "err"))
    recorder.start([SHOULDER, ELBOW])
    feed(recorder, 0, 3)
    recording = recorder.stop()
    assert recording is not None
    text = write_csv(recording)
    assert '# device: {"device": "dev1", "fw": "0.5.0", "rate_hz": 500}' in text
    assert '"mapping": {"gear_ratio": 1.0, "direction": 1, "zero_offset": 0.0}' in text
    rows = [line.split(",") for line in text.splitlines()[-6:]]
    assert [(r[0], r[1]) for r in rows] == [
        (repr(i / RATE), joint) for i in range(3) for joint in ("shoulder", "elbow")
    ]
    t, joint, channel, pos, vel, cur, err, out, target = rows[3]
    assert (joint, channel, vel, cur, out) == ("elbow", "1", "", "", "")
    raw = frame(1).channels[1]
    assert float(pos) == raw["pos"] and float(err) == raw["err"]
    assert float(target) == pytest.approx(raw["pos"] + raw["err"], abs=1e-15)
    # No err streamed: no target either.
    only_pos = make(fields=("pos",))
    only_pos.start([SHOULDER])
    feed(only_pos, 0, 2)
    last_row = write_csv(only_pos.stop()).splitlines()[-1].split(",")  # type: ignore[arg-type]
    assert last_row[6:] == ["", "", ""]


def test_read_csv_refuses_other_files_and_reads_one_without_a_header() -> None:
    with pytest.raises(ValueError, match="column row"):
        read_csv("a,b,c\n1,2,3\n")
    text = ",".join(COLUMNS) + "\n0.0,j1,2,1.5,,,,,\n0.01,j1,2,1.75,,,,,\n"
    recording = read_csv(text)
    (trace,) = recording.joints
    assert (trace.joint, trace.channel, list(trace.fields)) == ("j1", 2, ["pos"])
    np.testing.assert_array_equal(trace.fields["pos"], [1.5, 1.75])


def test_csv_round_trips_awkward_names() -> None:
    """Commas, quotes and line breaks in a joint name; spaces around a robot name."""
    recorder = TelemetryRecorder(clock=lambda: 0.0)
    recorder.configure("dev1", fields=("pos", "err"), rate_hz=RATE)
    odd = [ChannelMapping('a, "b"', "dev1", 0), ChannelMapping("line\nbreak", "dev1", 1)]
    feed(recorder, 0, 3)
    recording = recorder.last(odd, 1.0, robot=" my robot ")
    back = read_csv(write_csv(recording))
    assert back.robot == " my robot "
    assert [tr.joint for tr in back.joints] == ['a, "b"', "line\nbreak"]
    for tr in back.joints:
        assert len(tr.t) == 3


def test_an_infinite_target_is_an_empty_cell_without_a_warning() -> None:
    import warnings

    recorder = TelemetryRecorder(clock=lambda: 0.0)
    recorder.configure("dev1", fields=("pos", "err"), rate_hz=RATE)
    recorder.add(TelemetryFrame("dev1", 0.0, ({"pos": math.inf, "err": -math.inf},)))
    recording = recorder.last([SHOULDER], 1.0)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        text = write_csv(recording)
    assert text.rstrip("\n").endswith(",")  # the target cell is empty
