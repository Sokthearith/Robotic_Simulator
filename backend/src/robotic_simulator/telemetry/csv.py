"""Recordings as CSV, and back (ADR-0012).

The format::

    # Robotic_Simulator telemetry recording (ADR-0012). SI units: ...
    # id: r-3
    # started_at: 1796724000.123456 (2026-12-08T10:00:00.123456+00:00)
    # robot: scara
    # device: {"device": "dev1", "fw": "0.5.0", "rate_hz": 500}
    # joint: {"joint": "shoulder", "device": "dev1", "channel": 0,
    #         "fields": ["pos", "vel", "err"],
    #         "mapping": {"gear_ratio": 50.0, "direction": 1, "zero_offset": 0.0},
    #         "gains": {"kp": 2.5}}
    t,joint,channel,pos,vel,cur,err,out,target
    0.002,shoulder,0,0.1,0.0,,0.0,,0.1

(each ``device`` and ``joint`` line is one line of JSON). One row per frame
and joint, in time order (joints in recording order at equal times). Values
are on the joint side (s, rad or m, rad/s or m/s, A, the controller's output
as sent), written with Python's shortest round-trip ``repr``, so reading the
file back gives the same floats. A field the device doesn't stream is an
empty cell; ``target`` is ``pos + err`` and empty without both. UTF-8, ``.``
decimals, ``\\n`` line ends.
"""

from __future__ import annotations

import csv
import io
import json
import math
from datetime import UTC, datetime
from typing import cast

import numpy as np

from robotic_simulator.analysis.types import FloatArray, JointTrace, Recording, TelemetryFieldName
from robotic_simulator.hardware.manager import TELEMETRY_FIELDS
from robotic_simulator.hardware.mapping import JointMapping
from robotic_simulator.telemetry.recorder import MappedTrace

COLUMNS = ("t", "joint", "channel", "pos", "vel", "cur", "err", "out", "target")
"""The CSV's column row."""
TITLE = (
    "Robotic_Simulator telemetry recording (ADR-0012). SI units: t s, pos rad or m,"
    " vel rad/s or m/s, err as pos, cur A, out as the controller sends it;"
    " target = pos + err. Joint side (the mapping applied)."
)


def _cells(values: FloatArray | None, n: int) -> list[str]:
    if values is None:
        return [""] * n
    return ["" if math.isnan(v) else repr(v) for v in values.tolist()]


def write_csv(recording: Recording) -> str:
    """The recording as ADR-0012 CSV text."""
    out = io.StringIO()
    out.write(f"# {TITLE}\n")
    out.write(f"# id: {recording.id}\n")
    when = datetime.fromtimestamp(recording.started_at, UTC).isoformat()
    out.write(f"# started_at: {recording.started_at!r} ({when})\n")
    if recording.robot is not None:
        out.write(f"# robot: {recording.robot}\n")
    for device, rate in recording.rate_hz.items():
        about = {"device": device, "fw": recording.firmware.get(device), "rate_hz": rate}
        out.write(f"# device: {json.dumps(about)}\n")
    for trace in recording.joints:
        info: dict[str, object] = {
            "joint": trace.joint,
            "device": trace.device,
            "channel": trace.channel,
            "fields": [f for f in TELEMETRY_FIELDS if f in trace.fields],
        }
        mapping = getattr(trace, "mapping", None)
        if isinstance(mapping, JointMapping):
            info["mapping"] = {
                "gear_ratio": mapping.gear_ratio,
                "direction": mapping.direction,
                "zero_offset": mapping.zero_offset,
            }
        info["gains"] = trace.gains
        out.write(f"# joint: {json.dumps(info)}\n")

    columns: list[list[str]] = []
    times: list[FloatArray] = []
    order: list[np.ndarray] = []
    for k, trace in enumerate(recording.joints):
        n = len(trace.t)
        pos, err = trace.fields.get("pos"), trace.fields.get("err")
        target = None
        if pos is not None and err is not None:
            with np.errstate(invalid="ignore"):  # inf + -inf: no target, an empty cell
                target = pos + err
        rows = zip(
            _cells(trace.t, n),
            [trace.joint] * n,
            [str(trace.channel)] * n,
            *(_cells(trace.fields.get(f), n) for f in TELEMETRY_FIELDS),
            _cells(target, n),
            strict=True,
        )
        columns.extend(list(r) for r in rows)
        times.append(trace.t)
        order.append(np.full(n, k))
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(COLUMNS)
    if columns:
        sort = np.lexsort((np.concatenate(order), np.concatenate(times)))
        writer.writerows(columns[i] for i in sort.tolist())
    return out.getvalue()


def read_csv(text: str) -> Recording:
    """Parse ``write_csv``'s text back into a ``Recording``.

    Traces carry their mapping (``MappedTrace``) when the header has one. A
    file without the header block still reads: the fields are the columns
    with at least one value, the rest is unknown. ``target`` is derived, so it
    is not read back. ``ValueError`` for a file that isn't this format.
    """
    # The header lines are single lines (their values are names or JSON); the
    # rows are CSV, where a quoted cell may hold a line break.
    header: list[str] = []
    body = text
    while body.startswith("#"):
        line, _, body = body.partition("\n")
        line = line.removesuffix("\r")[1:]
        header.append(line.removeprefix(" "))
    rows = list(csv.reader(io.StringIO(body, newline="")))
    if not rows or tuple(rows[0]) != COLUMNS:
        raise ValueError(f"not a recording CSV: the column row must be {','.join(COLUMNS)}")

    recording_id, started_at, robot = "", 0.0, None
    rate_hz: dict[str, int] = {}
    firmware: dict[str, str] = {}
    joints: dict[str, dict[str, object]] = {}
    for line in header:
        key, _, value = line.partition(": ")
        if key == "id":
            recording_id = value
        elif key == "started_at":
            started_at = float(value.split()[0])
        elif key == "robot":
            robot = value
        elif key == "device":
            info = json.loads(value)
            rate_hz[info["device"]] = int(info["rate_hz"])
            if info.get("fw") is not None:
                firmware[info["device"]] = info["fw"]
        elif key == "joint":
            info = json.loads(value)
            joints[info["joint"]] = info

    data: dict[str, list[list[str]]] = {}
    where: dict[str, tuple[str, int]] = {}
    for row in rows[1:]:
        if not row:
            continue
        if len(row) != len(COLUMNS):
            raise ValueError(f"a row has {len(row)} cells, not {len(COLUMNS)}: {row}")
        joint = row[1]
        data.setdefault(joint, []).append(row)
        where.setdefault(joint, ("", int(row[2])))

    names = list(joints) + [j for j in data if j not in joints]
    traces: list[JointTrace] = []
    for joint in names:
        info = joints.get(joint, {})
        cells = data.get(joint, [])
        table = list(zip(*cells, strict=True)) if cells else [()] * len(COLUMNS)
        t = np.array([float(v) for v in table[0]], dtype=np.float64)
        column = {name: table[3 + k] for k, name in enumerate(TELEMETRY_FIELDS)}
        if "fields" in info:
            wanted = cast(list[str], info["fields"])
        else:
            wanted = [f for f in TELEMETRY_FIELDS if any(column[f])]
        fields: dict[TelemetryFieldName, FloatArray] = {
            cast(TelemetryFieldName, f): np.array(
                [float(v) if v else math.nan for v in column[f]], dtype=np.float64
            )
            for f in TELEMETRY_FIELDS
            if f in wanted
        }
        device = cast(str, info.get("device", where.get(joint, ("", 0))[0]))
        channel = cast(int, info.get("channel", where.get(joint, ("", 0))[1]))
        gains = {k: float(v) for k, v in cast(dict[str, float], info.get("gains", {})).items()}
        mapping = info.get("mapping")
        if isinstance(mapping, dict):
            traces.append(
                MappedTrace(
                    joint=joint,
                    device=device,
                    channel=channel,
                    t=t,
                    fields=fields,
                    gains=gains,
                    mapping=JointMapping(
                        float(mapping["gear_ratio"]),
                        int(mapping["direction"]),
                        float(mapping["zero_offset"]),
                    ),
                )
            )
        else:
            traces.append(JointTrace(joint, device, channel, t, fields, gains))
    return Recording(
        id=recording_id,
        started_at=started_at,
        rate_hz=rate_hz,
        joints=tuple(traces),
        robot=robot,
        firmware=firmware,
    )


__all__ = ["COLUMNS", "read_csv", "write_csv"]
