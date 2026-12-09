"""
Version 7 tests: step-response math, and the Motor lab features end to end against the
simulated DCLabRobot 0.3.0 board (tools/simulated_board.py) - no hardware needed.

    python tests/test_motor_lab.py
"""

import asyncio
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from backend.analysis.step_response import step_metrics, tuning_hints  # noqa: E402
from backend.devices.manager import DeviceManager  # noqa: E402
from backend.devices.robot_link import DeviceRequestError  # noqa: E402
from tools.simulated_board import SimulatedBoard, attach, check_config, default_config  # noqa: E402

BASE, SHOULDER, ELBOW = 0, 1, 2


# ------------------------------------------------------------------ pure math
def second_order(zeta, wn, t):
    """Unit step response of wn^2 / (s^2 + 2 zeta wn s + wn^2), 0 < zeta < 1."""
    wd = wn * math.sqrt(1 - zeta * zeta)
    phi = math.acos(zeta)
    return 1 - math.exp(-zeta * wn * t) * math.sin(wd * t + phi) / math.sqrt(1 - zeta * zeta)


def test_step_metrics():
    zeta, wn = 0.5, 10.0
    times = [i * 0.001 for i in range(-200, 3000)]
    resp = [0.0 if t < 0 else second_order(zeta, wn, t) for t in times]
    m = step_metrics(times, resp, 0.0, 0.0, 1.0)
    expected_os = 100 * math.exp(-math.pi * zeta / math.sqrt(1 - zeta ** 2))      # 16.3 %
    assert abs(m["overshoot_pct"] - expected_os) < 0.3, m
    assert abs(m["peak_time"] - math.pi / (wn * math.sqrt(1 - zeta ** 2))) < 0.003, m
    assert 0.12 < m["rise_time"] < 0.2, m                                       # ~0.164 s for these values
    assert m["settled"] and 0.6 < m["settling_time"] < 0.9, m                  # ~4/(zeta wn) = 0.8 s
    assert abs(m["steady_state_error"]) < 1e-3 and m["iae"] > 0

    # Same response going down from 2 to 1.5: identical relative numbers
    down = [2.0 - 0.5 * r for r in resp]
    m2 = step_metrics(times, down, 0.0, 2.0, 1.5)
    assert abs(m2["overshoot_pct"] - m["overshoot_pct"]) < 1e-6 and m2["direction"] == "down"

    # A response that never gets there
    slow = [0.0 if t < 0 else 0.5 * (1 - math.exp(-t)) for t in times]
    m3 = step_metrics(times, slow, 0.0, 0.0, 1.0)
    assert m3["rise_time"] is None and not m3["settled"]
    assert "never reached" in tuning_hints(m3, "pid")[0]
    hints = tuning_hints(m, "pid")
    assert any("overshoot" in h for h in hints), hints
    print("  step metrics: ok (overshoot %.1f %%, rise %.3f s, settle %.3f s)" % (m["overshoot_pct"], m["rise_time"], m["settling_time"]))


def test_config_checks():
    assert check_config(default_config()) is None
    cfg = default_config()
    del cfg["joints"][3:]                     # 3 joints, 2 of them ESP32-driven
    for name in ("a", "b", "c"):
        cfg["joints"].append({"name": name, "drv": {"type": "dc", "mode": "pwm_dir", "pwm": 1, "dir": 2},
                              "menc": {"type": "quadrature", "a": 3, "b": 4, "cpr": 100}})
    assert "too many ESP32-driven motors" in check_config(cfg)
    cfg = default_config()
    cfg["joints"][2]["menc"] = {"type": "none"}
    assert "DC motor needs an encoder" in check_config(cfg)
    cfg["joints"][2]["fb"] = "joint"
    cfg["joints"][2]["enc"] = {"type": "as5047", "cs": 5}
    assert check_config(cfg) is None          # DC motor closing the loop on the joint encoder
    print("  config checks: ok")


# ------------------------------------------------------------------ end to end
async def wait_for(predicate, seconds=3.0, what="condition"):
    for _ in range(int(seconds / 0.02)):
        if predicate():
            return
        await asyncio.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


async def end_to_end():
    events = []

    async def broadcast(kind, payload):
        events.append((kind, payload))

    manager = DeviceManager(broadcast)
    manager.start()
    board = SimulatedBoard(manager)
    await attach(manager, board)
    runner = asyncio.create_task(board.run())
    robot = manager.robot
    try:
        await wait_for(lambda: robot.detected, what="HELLO")
        assert robot.hello["proto"] == 2 and "gains" in robot.hello["caps"]
        assert robot.hello["ctl"][:3] == ["pid", "odrive", "pid"], robot.hello["ctl"]

        # Faster telemetry, and full-rate samples reach the browser in batches
        await robot.set_telemetry_rate(200)
        events.clear()
        await asyncio.sleep(0.6)
        batches = [p for k, p in events if k == "robot.samples"]
        total = sum(len(b["ms"]) for b in batches)
        assert total >= 80, f"only {total} samples in 0.6 s at 200 Hz"
        cols = batches[-1]["joints"][BASE]
        assert set(cols) >= {"pos", "vel", "mpos", "jpos", "tgt", "out", "en"}
        print(f"  telemetry: {total} samples in 0.6 s, extended columns present")

        # Gains: read, change, save, refuse bad values
        g = await robot.get_gains(ELBOW)
        assert g["kind"] == "pid" and g["driver"] == "pwm_dir" and g["names"][0] == "kp"
        assert g["gains"]["kp"] == 0.5
        g2 = await robot.set_gains(ELBOW, {"kp": 0.8, "kd": 0.02}, save=True)
        assert g2["gains"]["kp"] == 0.8 and g2["saved"] is True
        assert board.config["joints"][ELBOW]["pid"]["kp"] == 0.8
        try:
            await robot.set_gains(ELBOW, {"omax": 3})
            raise AssertionError("omax 3 should be refused for a DC motor")
        except DeviceRequestError as exc:
            assert "duty" in exc.message
        od = await robot.get_gains(SHOULDER)
        assert od["kind"] == "odrive" and od["gains"]["pos_gain"] is None
        try:
            await robot.set_gains(SHOULDER, {"vel_gain": 0.2})
            raise AssertionError("vel_gain alone should be refused")
        except DeviceRequestError as exc:
            assert "together" in exc.message
        od = await robot.set_gains(SHOULDER, {"pos_gain": 25, "vel_gain": 0.2, "vel_int_gain": 0.4})
        assert od["gains"]["pos_gain"] == 25
        print("  gains: read / set / save / validation ok (PID and ODrive)")

        # Step test on the DC elbow (local PID) and on the ODrive shoulder
        await robot.command("enable")
        await wait_for(lambda: robot.telemetry["joints"][ELBOW]["enabled"], what="enabled")
        result = await robot.step_test(ELBOW, math.radians(10), duration=1.2)
        m = result["metrics"]
        assert m["rise_time"] is not None and m["settled"], m
        assert len(result["t"]) == len(result["pos"]) >= 150
        assert any(k == "robot.step_result" for k, _ in events)
        print("  step test DC/PID: rise %.3f s, overshoot %.1f %%, settle %.3f s, sse %.4f rad - %s"
              % (m["rise_time"], m["overshoot_pct"], m["settling_time"], m["steady_state_error"], result["hints"][0]))
        result = await robot.step_test(SHOULDER, math.radians(8), duration=1.2)
        m = result["metrics"]
        assert m["rise_time"] is not None, m
        print("  step test ODrive: rise %.3f s, overshoot %.1f %%, settled=%s" % (m["rise_time"], m["overshoot_pct"], m["settled"]))
        try:
            await robot.step_test(ELBOW, math.radians(120))
            raise AssertionError("120 deg step should be refused")
        except DeviceRequestError as exc:
            assert exc.code == "bad_value"

        # Encoder comparison on the stepper base: move back and forth, the gap = backlash
        diffs = {"up": [], "down": []}

        def collect(sample):
            row = sample["joints"][BASE]
            if row["mpos"] is not None and row["jpos"] is not None and row["vel"] is not None:
                if row["vel"] > 0.05:
                    diffs["up"].append(row["mpos"] - row["jpos"])
                elif row["vel"] < -0.05:
                    diffs["down"].append(row["mpos"] - row["jpos"])

        robot._sample_listeners.append(collect)
        for target in (0.5, -0.5, 0.5, -0.5):
            await robot.command("position", BASE, target)
            await asyncio.sleep(0.9)
        robot._sample_listeners.remove(collect)
        backlash = sum(diffs["up"]) / len(diffs["up"]) - sum(diffs["down"]) / len(diffs["down"])
        assert 0.008 < backlash < 0.016, backlash          # simulated gearbox backlash is 0.012 rad
        print(f"  encoder compare: motor side vs joint encoder backlash {math.degrees(backlash):.2f} deg (sim: 0.69 deg)")

        # Following error: a very weak PID cannot follow a fast move -> FOLLOWING_ERROR latched
        await robot.set_gains(ELBOW, {"kp": 0.01, "ki": 0, "kd": 0})
        events.clear()
        await robot.command("position", ELBOW, -1.5)
        await wait_for(lambda: any(k == "robot.fault" and p["code"] == "FOLLOWING_ERROR" for k, p in events), 4.0, "following-error fault")
        try:
            await robot.command("enable", ELBOW)
            raise AssertionError("enable should be refused while the fault is latched")
        except DeviceRequestError as exc:
            assert exc.code == "FAULT"
        await robot.command("clear_fault", ELBOW)
        await robot.set_gains(ELBOW, {"kp": 0.5})
        await robot.command("enable", ELBOW)
        print("  following-error fault: latched, enable refused, cleared ok")
        await robot.command("stop")
    finally:
        board.closed = True
        runner.cancel()
        await manager.shutdown()


def main():
    test_step_metrics()
    test_config_checks()
    asyncio.run(end_to_end())
    print("motor lab tests passed")


if __name__ == "__main__":
    main()
