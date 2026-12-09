"""
Version 7.1 tests: the calibration commands (TEST_DIR, SET_CAL, ZERO with a value) end to end
against the simulated DCLabRobot 0.3.1 board with deliberate wiring mistakes (--miswired):

    Base Yaw   stepper coil reversed, real gear 5.2 (config says 5), AS5600 joint encoder
    Shoulder   ODrive, quadrature joint encoder with A/B swapped
    Elbow      DC motor, motor encoder A/B swapped

    python tests/test_calibration.py
"""

import asyncio
import copy
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from backend.devices.manager import DeviceManager  # noqa: E402
from backend.devices.robot_link import DeviceRequestError  # noqa: E402
from tools.simulated_board import SimulatedBoard, attach  # noqa: E402

BASE, SHOULDER, ELBOW = 0, 1, 2
DEG = math.pi / 180


async def wait_for(predicate, seconds=3.0, what="condition"):
    for _ in range(int(seconds / 0.02)):
        if predicate():
            return
        await asyncio.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


def tel(robot, j):
    return robot.telemetry["joints"][j]


async def settle(robot, j, seconds=1.5):
    await asyncio.sleep(seconds)
    return tel(robot, j)


async def main():
    async def broadcast(kind, payload):
        pass

    manager = DeviceManager(broadcast)
    manager.start()
    board = SimulatedBoard(manager, miswired=True, hand=False)
    await attach(manager, board)
    runner = asyncio.create_task(board.run())
    robot = manager.robot
    try:
        await wait_for(lambda: robot.detected and robot.config, what="HELLO + CONFIG")
        assert "calib" in robot.hello["caps"]
        await robot.set_telemetry_rate(100)
        await wait_for(lambda: robot.telemetry is not None, what="telemetry")

        # 1. Base: the stepper runs backwards -> motor encoder and joint encoder both see a negative move
        r = await robot.test_direction(BASE, 0.5)
        assert r["motor_encoder"] < -0.3 and r["joint_encoder"] < -0.05, r
        # the closed loop would run away: enabling + moving trips the following-error fault
        await robot.command("enable", BASE)
        await robot.command("position", BASE, 0.2)
        await wait_for(lambda: tel(robot, BASE)["fault"], what="following-error fault")
        await robot.command("clear_fault", BASE)
        try:
            await robot.command("enable", BASE)
            await robot.set_calibration(BASE, {"rev": True})
            raise AssertionError("changing the direction of an enabled joint must be refused")
        except DeviceRequestError as exc:
            assert exc.code == "DISABLE_FIRST", exc.code
        await robot.command("disable", BASE)
        fixed = await robot.set_calibration(BASE, {"rev": True})
        assert fixed["saved"] is False and robot.config["joints"][BASE]["drv"].get("rev") is None   # live only
        r = await robot.test_direction(BASE, 0.5)
        assert r["motor_encoder"] > 0.3 and r["joint_encoder"] > 0.05, r
        print(f"  Base direction: reversed motor found and fixed (motor {r['motor_encoder']:+.2f} rad, joint {r['joint_encoder'] / DEG:+.1f} deg)")

        # 2. Base gear: config 5, real 5.2 -> motor side / joint encoder = 5.2 / 5
        await robot.command("enable", BASE)
        start = tel(robot, BASE)
        await robot.command("position", BASE, start["pos"] + 30 * DEG)
        end = await settle(robot, BASE, 2.5)
        assert not end["fault"], "the fixed stepper must follow now"
        ratio = (end["mpos"] - start["mpos"]) / (end["jpos"] - start["jpos"])
        assert abs(5 * ratio - 5.2) < 0.08, ratio
        await robot.command("disable", BASE)
        await robot.set_calibration(BASE, {"gear": 5.2})
        print(f"  Base gear: measured {5 * ratio:.3f} (real 5.2) and applied")

        # 3. Shoulder (ODrive): small closed-loop move, the joint encoder counts the other way
        await robot.command("enable", SHOULDER)
        start = tel(robot, SHOULDER)
        await robot.command("position", SHOULDER, start["mpos"] + 3 * DEG)
        end = await settle(robot, SHOULDER, 1.5)
        dm, dj = end["mpos"] - start["mpos"], end["jpos"] - start["jpos"]
        assert dm > 2 * DEG and dj < -2 * DEG, (dm, dj)
        try:
            await robot.test_direction(SHOULDER)
            raise AssertionError("TEST_DIR is only for ESP32-driven motors")
        except DeviceRequestError as exc:
            assert exc.code == "NOT_LOCAL"
        await robot.command("disable", SHOULDER)
        await robot.set_calibration(SHOULDER, {"erev": True})
        await robot.command("enable", SHOULDER)
        start = tel(robot, SHOULDER)
        await robot.command("position", SHOULDER, start["mpos"] + 3 * DEG)
        end = await settle(robot, SHOULDER, 1.5)
        assert end["jpos"] - start["jpos"] > 2 * DEG
        await robot.command("disable", SHOULDER)
        print("  Shoulder: reversed joint encoder found with an ODrive move and fixed")

        # 4. Elbow (DC): motor encoder A/B swapped -> negative reading on a positive duty
        r = await robot.test_direction(ELBOW, 1.5, 0.3)
        assert r["motor_encoder"] < -1.0 and r["joint_encoder"] is None, r
        await robot.set_calibration(ELBOW, {"mrev": True})
        r = await robot.test_direction(ELBOW, 1.5, 0.3)
        assert r["motor_encoder"] > 1.0, r
        print(f"  Elbow: reversed motor encoder found and fixed ({r['motor_encoder']:+.2f} rad)")

        # 5. Zero: the current pose becomes 10 deg (motor side and joint encoder together)
        reply = await robot.command("zero", BASE, 10 * DEG)
        assert "ezero" in reply and "offset" in reply
        await asyncio.sleep(0.1)
        t = tel(robot, BASE)
        assert abs(t["pos"] - 10 * DEG) < 0.3 * DEG and abs(t["mpos"] - 10 * DEG) < 0.3 * DEG, t

        # 6. Limits, power-on pose; then save everything and check the stored config
        await robot.set_calibration(BASE, {"min": -1.0, "max": 1.2})
        await robot.command("enable", BASE)
        await robot.command("position", BASE, 2.0)          # beyond the new limit
        t = await settle(robot, BASE, 2.5)
        assert abs(t["tgt"] - 1.2) < 0.01, t["tgt"]
        await robot.command("disable", BASE)
        try:
            await robot.set_calibration(BASE, {"min": 1.0, "max": -1.0})
            raise AssertionError("min > max must be refused")
        except DeviceRequestError as exc:
            assert "min < max" in exc.message
        saved = await robot.set_calibration(BASE, {"gear": 5.2, "rev": True, "min": -1.0, "max": 1.2}, save=True)
        assert saved["saved"] is True
        stored = robot.config["joints"][BASE]
        assert stored["gear"] == 5.2 and stored["drv"]["rev"] is True and stored["max"] == 1.2 and "zero" in stored["enc"], stored
        await robot.set_calibration(SHOULDER, {"erev": True, "home": -0.5}, save=True)
        await robot.set_calibration(ELBOW, {"mrev": True, "home": 0.25}, save=True)
        assert robot.config["joints"][SHOULDER]["home"] == -0.5 and robot.config["joints"][SHOULDER]["enc"]["rev"] is True
        print("  zero at a value, limits (clamped targets), save to the board config: ok")

        # 7. "Restart": a new board with the stored config powers up at the physical rest pose
        #    Shoulder/Elbow (incremental encoders) start at their power-on pose; Base (absolute AS5600)
        #    reads its stored zero and the motor side is aligned to it.
        stored_config = copy.deepcopy(robot.config)
        board.apply_config(stored_config)
        await asyncio.sleep(0.3)
        t = robot.telemetry["joints"]
        assert abs(t[SHOULDER]["pos"] - (-0.5)) < 0.01 and abs(t[SHOULDER]["mpos"] - (-0.5)) < 0.01, t[SHOULDER]
        assert abs(t[ELBOW]["pos"] - 0.25) < 0.01, t[ELBOW]
        assert abs(t[BASE]["mpos"] - t[BASE]["pos"]) < 0.01, t[BASE]
        await robot.set_calibration(SHOULDER, {"home": None})
        assert board.joints[SHOULDER].home is None
        print("  after restart: power-on poses applied, motor side aligned to the absolute joint encoder")

        # 8. STOP aborts a running direction test
        task = asyncio.create_task(robot.test_direction(BASE, 3.0))
        await asyncio.sleep(0.2)
        await robot.command("stop")
        try:
            await task
            raise AssertionError("the aborted test must fail")
        except DeviceRequestError as exc:
            assert exc.code == "aborted" or "ABORTED" in exc.code.upper(), exc.code
        print("  STOP aborts a direction test: ok")
    finally:
        board.close()
        runner.cancel()
    print("calibration tests passed")


if __name__ == "__main__":
    asyncio.run(main())
