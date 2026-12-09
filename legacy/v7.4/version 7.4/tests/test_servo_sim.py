"""
Version 7.4 tests: the RC servo path ("direct" architecture) on the simulated DCLabRobot 0.4 board,
and the v7.3 configurations unchanged.

    python tests/test_servo_sim.py
"""

import asyncio
import copy
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from backend.devices.manager import DeviceManager  # noqa: E402
from backend.devices.robot_link import DeviceRequestError  # noqa: E402
from tools.simulated_board import SimulatedBoard, attach, check_config, default_config  # noqa: E402

SERVO = {"name": "pan", "drv": {"type": "servo", "pin": 18, "min_us": 1000, "max_us": 2000, "range": 1.5708},
         "enc": {"type": "driver"}, "gear": 1, "dir": 1, "min": -0.7, "max": 0.7}


def servo_config():
    cfg = default_config()
    cfg["joints"] = [cfg["joints"][1], copy.deepcopy(SERVO)]     # ODrive shoulder + RC servo
    return cfg


def test_config_checks():
    assert check_config(default_config()) is None, "v7.3 default configuration still valid"
    assert check_config(servo_config()) is None
    bad = servo_config()
    bad["joints"][1]["drv"]["max_us"] = 900
    assert "servo pulse" in check_config(bad)
    bad = servo_config()
    bad["joints"][1]["menc"] = {"type": "quadrature", "a": 34, "b": 35, "cpr": 100}
    assert "closes its loop inside" in check_config(bad)
    bad = servo_config()
    bad["joints"][1]["fb"] = "joint"
    assert "external encoder" in check_config(bad)
    bad = servo_config()
    del bad["joints"][1]["drv"]["pin"]
    assert "signal pin" in check_config(bad)
    print("  config checks: servo accepted, bad pulse / motor encoder / feedback / pin refused, v7.3 config unchanged")


async def wait_for(predicate, seconds=3.0, what="condition"):
    for _ in range(int(seconds / 0.02)):
        if predicate():
            return
        await asyncio.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


async def end_to_end():
    async def broadcast(kind, payload):
        return None

    manager = DeviceManager(broadcast)
    manager.start()
    board = SimulatedBoard(manager)
    board.apply_config(servo_config())
    await attach(manager, board)
    runner = asyncio.create_task(board.run())
    robot = manager.robot
    try:
        await wait_for(lambda: robot.detected, what="HELLO")
        assert robot.hello["ctl"] == ["odrive", "open"], robot.hello["ctl"]
        g = await robot.get_gains(1)
        assert g["kind"] == "open" and g["driver"] == "servo", g
        try:
            await robot.set_gains(1, {"kp": 1})
            raise AssertionError("servo gains should be refused")
        except DeviceRequestError as exc:
            assert "inside the servo" in exc.message
        try:
            await robot.test_direction(1)
            raise AssertionError("servo direction test should be refused")
        except DeviceRequestError as exc:
            assert "no feedback" in exc.message

        await robot.command("enable")
        await wait_for(lambda: robot.telemetry["joints"][1]["enabled"], what="enabled")
        await robot.command("position", 1, 0.5)
        await wait_for(lambda: abs((robot.telemetry["joints"][1]["pos"] or 0) - 0.5) < 0.01, seconds=3, what="servo at 0.5 rad")
        # the target beyond the joint limit is clamped (0.7 rad), and never beyond the servo travel (+-0.785)
        await robot.command("position", 1, 2.0)
        await wait_for(lambda: abs((robot.telemetry["joints"][1]["pos"] or 0) - 0.7) < 0.01, seconds=3, what="clamped at the limit")
        await robot.command("disable")
        print("  end to end: servo enabled, moved to 0.5 rad, clamped at 0.7 rad, gains / direction test refused")
    finally:
        runner.cancel()
        await manager.shutdown()


def main():
    test_config_checks()
    asyncio.run(end_to_end())
    print("servo (v7.4) simulated-board tests passed")


if __name__ == "__main__":
    main()
