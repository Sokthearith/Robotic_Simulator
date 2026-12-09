"""
WebSocket + HTTP test of the studio server with a simulated DCLabRobot board.
Needs aiohttp:   python tests/test_server_ws.py
"""

import asyncio
import io
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aiohttp.test_utils import TestClient, TestServer  # noqa: E402

from backend import server  # noqa: E402
from tests.test_robot_link import CONFIG, FakeBoard  # noqa: E402


async def main():
    app = server.create_app()
    async with TestClient(TestServer(app)) as client:
        # Arduino library download
        resp = await client.get("/downloads/DCLabRobot.zip")
        names = zipfile.ZipFile(io.BytesIO(await resp.read())).namelist()
        assert resp.status == 200
        assert "DCLabRobot/library.properties" in names
        assert "DCLabRobot/src/DCLabRobot.h" in names
        assert "DCLabRobot/examples/01_WebConfigured/01_WebConfigured.ino" in names

        # Plug a simulated board into the device manager
        hub = app["hub"]
        manager = hub.devices
        board = FakeBoard(manager)
        manager._transport = board
        manager.state.update(state="connected", port="FAKE", baud=115200)
        await manager.robot.on_connected()

        ws = await client.ws_connect("/ws")
        seq = 0

        async def request(kind, payload=None):
            nonlocal seq
            seq += 1
            await ws.send_json({"type": kind, "id": seq, "payload": payload or {}})
            while True:
                msg = await ws.receive_json(timeout=5)
                if msg.get("id") == seq:
                    return msg

        hello = await request("hello")
        assert hello["type"] == "server.info"
        assert hello["payload"]["capabilities"]["robot_protocol"] == 2

        for _ in range(40):
            await asyncio.sleep(0.05)
            if manager.robot.detected:
                break
        state = await request("robot.get")
        assert state["payload"]["detected"] is True

        refused = await request("robot.command", {"cmd": "position", "joint": 0, "value": 0.5})
        assert refused["type"] == "error" and refused["payload"]["code"] == "NOT_ENABLED", refused

        applied = await request("robot.config.apply", {"config": CONFIG})
        assert applied["type"] == "robot.reply", applied
        for _ in range(40):
            await asyncio.sleep(0.05)
            if manager.robot.config_source == "web":
                break
        assert manager.robot.hello["joints"] == ["base", "shoulder"]

        assert (await request("robot.command", {"cmd": "enable"}))["type"] == "robot.reply"
        moved = await request("robot.command", {"cmd": "position", "joint": 1, "value": 0.25})
        assert moved["type"] == "robot.reply", moved
        last_pos = [m for m in board.received if m["t"] == "POS"][-1]
        assert last_pos["j"] == 1 and last_pos["v"] == 0.25

        bad = await request("robot.command", {"cmd": "position", "joint": 1, "value": "abc"})
        assert bad["type"] == "error" and bad["payload"]["code"] == "bad_value"

        scan = await request("robot.scan")
        assert [n["id"] for n in scan["payload"]["nodes"]] == [0, 2]

        # Live telemetry reaches the browser
        board.emit({"t": "TEL", "ms": 99, "j": [[0.1, 0.0, 8, 0, 7], [0.2, 0.0, 8, 0, 7]]})
        while True:
            msg = await ws.receive_json(timeout=5)
            if msg["type"] == "robot.telemetry":
                assert msg["payload"]["joints"][1]["enabled"] is True
                break

        stop = await request("robot.command", {"cmd": "stop"})
        assert stop["type"] == "robot.reply"
        await ws.close()
        await manager.robot.on_disconnected()
    print("server websocket tests passed")


if __name__ == "__main__":
    asyncio.run(main())
