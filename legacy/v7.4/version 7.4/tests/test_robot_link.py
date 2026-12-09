"""
Backend test with a simulated DCLabRobot board (no hardware needed).

    cd "version 5"
    python -m pytest tests -q        (or: python tests/test_robot_link.py)
"""

import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from backend.devices import dclab_protocol  # noqa: E402
from backend.devices.manager import DeviceManager  # noqa: E402
from backend.devices.robot_link import DeviceRequestError  # noqa: E402


class FakeBoard:
    """Answers like the firmware: HELLO, CONFIG, ACK/NACK, TEL, SCAN."""

    def __init__(self, manager: DeviceManager):
        self.manager = manager
        self.received = []
        self.enabled = False
        self.source = "none"
        self.config = None
        self.bytes_rx = 0
        self.bytes_tx = 0

    def emit(self, message):
        self.manager._on_data_threadsafe(dclab_protocol.encode(message))

    def write(self, data: bytes):
        for line in data.decode().splitlines():
            kind, msg = dclab_protocol.decode(line)
            assert kind == "frame", line
            self.received.append(msg)
            self.handle(msg)

    def close(self):
        pass

    def hello(self, seq=None):
        names = [j["name"] for j in (self.config or {}).get("joints", [])]
        reply = {"t": "HELLO", "lib": "DCLabRobot", "ver": "0.1.0", "proto": 1, "chip": "esp32",
                 "src": self.source, "ok": True, "tel_ms": 50, "joints": names}
        if seq is not None:
            reply["re"] = seq
        self.emit(reply)

    def handle(self, msg):
        t, s = msg["t"], msg.get("s")
        if t == "HB":
            return
        if t == "HELLO":
            self.hello(s)
        elif t == "GET_CONFIG":
            self.emit({"t": "CONFIG", "re": s, "src": self.source, **({"cfg": self.config} if self.config else {})})
        elif t == "SET_CONFIG":
            node_ids = [j["drv"].get("node") for j in msg["cfg"]["joints"] if j["drv"]["type"] == "odrive_can"]
            if len(node_ids) != len(set(node_ids)):
                self.emit({"t": "NACK", "re": s, "code": "CONFIG", "msg": "CAN node id used by two joints"})
                return
            self.emit({"t": "ACK", "re": s})
            self.config, self.source = msg["cfg"], "web"
            self.hello()  # board restarted with the new configuration
        elif t in ("ENABLE", "DISABLE", "STOP", "CLEAR_FAULT", "TEL_RATE", "ZERO"):
            self.enabled = t == "ENABLE"
            self.emit({"t": "ACK", "re": s})
        elif t in ("POS", "VEL"):
            if not self.enabled:
                self.emit({"t": "NACK", "re": s, "code": "NOT_ENABLED", "msg": "enable the joint first"})
            else:
                self.emit({"t": "ACK", "re": s})
        elif t == "SCAN":
            self.emit({"t": "SCAN", "re": s, "can": True, "nodes": [{"id": 0, "st": 1, "err": 0}, {"id": 2, "st": 8, "err": 0}]})
        else:
            self.emit({"t": "NACK", "re": s, "code": "UNKNOWN", "msg": "unknown"})


CONFIG = {
    "v": 1, "board": "esp32",
    "can": {"tx": 5, "rx": 4, "bitrate": 500000},
    "joints": [
        {"name": "base", "drv": {"type": "odrive_can", "node": 0}, "enc": {"type": "driver"}, "gear": 10, "dir": 1},
        {"name": "shoulder", "drv": {"type": "odrive_can", "node": 2}, "enc": {"type": "driver"}, "gear": 10, "dir": 1},
    ],
}


async def scenario():
    events = []

    async def broadcast(kind, payload):
        events.append((kind, json.loads(json.dumps(payload))))

    manager = DeviceManager(broadcast)
    manager.start()
    board = FakeBoard(manager)
    manager._transport = board
    manager.state["state"] = "connected"
    manager.state["port"] = "FAKE"
    await manager.robot.on_connected()

    # The library is detected through the HELLO handshake, then the config is read
    for _ in range(40):
        await asyncio.sleep(0.05)
        if manager.robot.detected and manager.robot.config_source:
            break
    assert manager.robot.detected, "HELLO handshake failed"
    assert manager.robot.config_source == "none"

    # Plain text lines still reach the log, protocol frames do not
    manager._on_data_threadsafe(b"# boot log line\nplain text from other firmware\n")
    board.emit({"t": "TEL", "ms": 10, "j": [[0.5, 0.0, 1, 0, 5], [None, None, -1, 0, 0]]})
    manager._on_data_threadsafe(b'{"t":"TEL","ms":1}*0000\n')  # corrupted frame
    await asyncio.sleep(0.15)
    assert "plain text from other firmware" in manager.log_history
    assert not any('"TEL"' in line for line in manager.log_history)
    assert manager.robot.bad_frames == 1
    telemetry = [p for k, p in events if k == "robot.telemetry"][-1]
    # A 0.1/0.2 board sends 5 values per joint: the v7 fields are simply None
    assert telemetry["joints"][0] == {"pos": 0.5, "vel": 0.0, "state": 1, "error": 0, "online": True,
                                      "enabled": False, "motor": True, "fault": False, "local": False,
                                      "mpos": None, "jpos": None, "tgt": None, "out": None}

    # Commands: refused while disabled, accepted after enable
    try:
        await manager.robot.command("position", 0, 1.0)
        raise AssertionError("POS should be refused while disabled")
    except DeviceRequestError as exc:
        assert exc.code == "NOT_ENABLED"
    await manager.robot.command("enable")
    await manager.robot.command("position", 0, 1.0)
    pos = [m for m in board.received if m["t"] == "POS"][-1]
    assert pos["j"] == 0 and pos["v"] == 1.0

    # Configuration from the website, including a duplicate CAN id being refused
    bad = json.loads(json.dumps(CONFIG))
    bad["joints"][1]["drv"]["node"] = 0
    try:
        await manager.robot.apply_config(bad)
        raise AssertionError("duplicate node id should be refused")
    except DeviceRequestError as exc:
        assert exc.code == "CONFIG"
    manager._reconnect_until = 0
    await manager.robot.apply_config(CONFIG)
    for _ in range(40):
        await asyncio.sleep(0.05)
        if manager.robot.config_source == "web":
            break
    assert manager.robot.config_source == "web"
    assert manager.robot.hello["joints"] == ["base", "shoulder"]

    scan = await manager.robot.scan()
    assert [n["id"] for n in scan["nodes"]] == [0, 2]

    # Heartbeats keep the board's watchdog fed
    before = sum(1 for m in board.received if m["t"] == "HB")
    await asyncio.sleep(0.5)
    assert sum(1 for m in board.received if m["t"] == "HB") - before >= 2

    # Faults are forwarded with the joint name
    board.emit({"t": "FAULT", "j": 1, "code": "DRIVER_OFFLINE", "msg": "ODrive node 2 not answering on CAN"})
    await asyncio.sleep(0.15)
    fault = [p for k, p in events if k == "robot.fault"][-1]
    assert fault["joint_name"] == "shoulder" and fault["code"] == "DRIVER_OFFLINE"

    await manager.robot.on_disconnected()
    await manager.shutdown()


def test_robot_link():
    asyncio.run(scenario())


def test_crc_matches_firmware():
    # Same algorithm as firmware DCLabProtocol.cpp (CRC-16/CCITT-FALSE check value)
    assert dclab_protocol.crc16(b"123456789") == 0x29B1


if __name__ == "__main__":
    test_crc_matches_firmware()
    test_robot_link()
    print("all backend robot-link tests passed")
