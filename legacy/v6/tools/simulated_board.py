"""
Run DC_LAB Robotic Studio with a SIMULATED DCLabRobot board - no hardware needed.

    python tools/simulated_board.py            # opens http://localhost:8000/#/hardware
    python tools/simulated_board.py --port 8080 --no-browser

The simulated board speaks the real protocol (HELLO, CONFIG, ENABLE, POS, TEL, SCAN, ...).
While its joints are disabled, it pretends someone moves the robot by hand, so the
encoder values change and "Follow encoders" in the Robot model panel can be tried.
Enable a joint and use Go / jog to watch it move to a target instead.
"""

import argparse
import asyncio
import math
import sys
import time
import webbrowser
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aiohttp import web  # noqa: E402

from backend import server  # noqa: E402
from backend.devices import dclab_protocol  # noqa: E402

DEFAULT_JOINTS = ["Base Yaw", "Shoulder Pitch", "Elbow Pitch", "Forearm Roll", "Wrist Pitch", "Tool Roll"]
SPEED_RAD_S = 1.5


def default_config():
    return {
        "v": 1,
        "board": "esp32",
        "can": {"tx": 5, "rx": 4, "bitrate": 500000, "xcvr": "SN65HVD230"},
        "joints": [
            {"name": name, "drv": {"type": "odrive_can", "node": i}, "enc": {"type": "driver"}, "gear": 1, "dir": 1}
            for i, name in enumerate(DEFAULT_JOINTS)
        ],
    }


class SimulatedBoard:
    """Stands in for the serial transport: write() receives studio frames, emit() answers."""

    kind = "simulated"

    def __init__(self, manager):
        self.manager = manager
        self.bytes_rx = 0
        self.bytes_tx = 0
        self.closed = False
        self.studio_enabled = False
        self.apply_config(default_config())

    # ------------------------------------------------------------ transport API
    def write(self, data: bytes) -> None:
        self.bytes_tx += len(data)
        for line in data.decode("utf-8", errors="replace").splitlines():
            kind, message = dclab_protocol.decode(line)
            if kind == "frame":
                self.handle(message)

    def close(self) -> None:
        self.closed = True

    def describe(self):
        return {"transport": "simulated", "port": "SIMULATED"}

    # ------------------------------------------------------------ board model
    def apply_config(self, config):
        self.config = config
        n = len(config["joints"])
        self.pos = [0.0] * n
        self.vel = [0.0] * n
        self.target = [None] * n
        self.enabled = [False] * n
        self.offset = [0.0] * n
        self.started = time.monotonic()

    def names(self):
        return [j["name"] for j in self.config["joints"]]

    def emit(self, message):
        data = dclab_protocol.encode(message)
        self.bytes_rx += len(data)
        self.manager._on_data_threadsafe(data)

    def hello(self, seq=None):
        reply = {"t": "HELLO", "lib": "DCLabRobot", "ver": "0.1.0-sim", "proto": 1, "chip": self.config.get("board", "esp32"),
                 "src": "web", "ok": True, "tel_ms": 50, "joints": self.names()}
        if seq is not None:
            reply["re"] = seq
        self.emit(reply)

    def ack(self, seq):
        self.emit({"t": "ACK", "re": seq})

    def nack(self, seq, code, text):
        self.emit({"t": "NACK", "re": seq, "code": code, "msg": text})

    def joint_index(self, message, seq, required):
        j = message.get("j")
        if j is None:
            if required:
                self.nack(seq, "BAD_JOINT", "joint index 'j' is required")
                return -2
            return -1
        if not isinstance(j, int) or not 0 <= j < len(self.pos):
            self.nack(seq, "BAD_JOINT", "no joint with that index")
            return -2
        return j

    def has_motor(self, i):
        return self.config["joints"][i]["drv"]["type"] == "odrive_can"

    def handle(self, m):
        t, seq = m.get("t"), m.get("s")
        if t == "HB":
            return
        if t == "HELLO":
            self.hello(seq)
        elif t == "GET_CONFIG":
            self.emit({"t": "CONFIG", "re": seq, "src": "web", "cfg": self.config})
        elif t == "SET_CONFIG":
            nodes = [j["drv"]["node"] for j in m["cfg"]["joints"] if j["drv"]["type"] == "odrive_can"]
            if len(nodes) != len(set(nodes)):
                self.nack(seq, "CONFIG", "a CAN node id is used by two joints")
                return
            self.ack(seq)
            self.apply_config(m["cfg"])
            asyncio.get_running_loop().call_later(0.6, self.hello)   # "restarted"
        elif t == "CLEAR_CONFIG":
            self.ack(seq)
            self.apply_config(default_config())
            asyncio.get_running_loop().call_later(0.6, self.hello)
        elif t in ("ENABLE", "DISABLE", "CLEAR_FAULT"):
            j = self.joint_index(m, seq, False)
            if j == -2:
                return
            for i in range(len(self.pos)):
                if j in (-1, i) and t != "CLEAR_FAULT" and self.has_motor(i):
                    self.enabled[i] = t == "ENABLE"
                    self.target[i] = None
                    self.vel[i] = 0.0
            self.studio_enabled = any(self.enabled)
            self.ack(seq)
        elif t == "STOP":
            self.enabled = [False] * len(self.pos)
            self.target = [None] * len(self.pos)
            self.studio_enabled = False
            self.ack(seq)
        elif t in ("POS", "VEL"):
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            if not self.has_motor(j):
                self.nack(seq, "NO_MOTOR", "that joint has no motor")
            elif not self.enabled[j]:
                self.nack(seq, "NOT_ENABLED", "enable the joint first")
            else:
                if t == "POS":
                    self.target[j] = float(m["v"])
                else:
                    self.target[j] = None
                    self.vel[j] = float(m["v"])
                if m.get("a", True):
                    self.ack(seq)
        elif t == "ZERO":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            self.offset[j] += self.pos[j]
            self.pos[j] = 0.0
            self.emit({"t": "ACK", "re": seq, "offset": self.offset[j]})
        elif t == "TEL_RATE":
            self.ack(seq)
        elif t == "SCAN":
            nodes = [{"id": j["drv"]["node"], "st": 8 if self.enabled[i] else 1, "err": 0}
                     for i, j in enumerate(self.config["joints"]) if j["drv"]["type"] == "odrive_can"]
            self.emit({"t": "SCAN", "re": seq, "can": True, "nodes": nodes})
        else:
            self.nack(seq, "UNKNOWN", "unknown message type")

    def step(self, dt):
        t = time.monotonic() - self.started
        for i, joint in enumerate(self.config["joints"]):
            if self.enabled[i]:
                if self.target[i] is not None:
                    error = self.target[i] - self.pos[i]
                    step = max(-SPEED_RAD_S * dt, min(SPEED_RAD_S * dt, error))
                    self.vel[i] = step / dt
                    self.pos[i] += step
                else:
                    self.pos[i] += self.vel[i] * dt
            else:
                # Idle axes: someone moves the robot by hand, the encoders follow
                name = joint["name"].lower()
                if "stroke" in name or name.startswith("z"):
                    new = 40.0 + 35.0 * math.sin(t * 0.7 + i)     # lead screw: rad of screw rotation
                else:
                    new = 0.7 * math.sin(t * 0.55 + i * 1.1)
                self.vel[i] = (new - self.pos[i]) / dt
                self.pos[i] = new

    def telemetry(self):
        rows = []
        for i in range(len(self.pos)):
            motor = self.has_motor(i)
            flags = 1 | (2 if self.enabled[i] else 0) | (4 if motor else 0)
            rows.append([round(self.pos[i], 4), round(self.vel[i], 3), (8 if self.enabled[i] else 1) if motor else -1, 0, flags])
        self.emit({"t": "TEL", "ms": int(time.monotonic() * 1000) % 2**31, "j": rows})

    def status(self):
        self.emit({"t": "STATUS", "up": int((time.monotonic() - self.started) * 1000), "en": self.studio_enabled, "ok": True, "bad": 0,
                   "can": {"st": "running", "tx": 0, "rx": 0, "drop": 0, "txe": 0, "rxe": 0, "boff": 0},
                   "vbus": [24.0 if self.has_motor(i) else None for i in range(len(self.pos))]})

    async def run(self):
        last_status = 0.0
        while not self.closed:
            await asyncio.sleep(0.05)
            self.step(0.05)
            self.telemetry()
            now = time.monotonic()
            if now - last_status > 1.0:
                last_status = now
                self.status()


async def main(port: int, open_browser: bool):
    app = server.create_app()
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", port).start()

    manager = app["hub"].devices
    board = SimulatedBoard(manager)
    async with manager._lock:
        manager._transport = board
        manager.state.update(state="connected", transport="simulated", port="SIMULATED", baud=115200, error=None,
                             device={"hint": "Simulated DCLabRobot board", "description": "tools/simulated_board.py"})
    await manager.robot.on_connected()
    await manager._broadcast("device.state", manager.snapshot())
    asyncio.get_running_loop().call_later(0.3, board.hello)
    task = asyncio.create_task(board.run())

    url = f"http://localhost:{port}/#/hardware"
    print(f"DC_LAB Robotic Studio with a SIMULATED board: {url}  (Ctrl+C to stop)", flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        while True:
            await asyncio.sleep(3600)
    finally:
        task.cancel()
        await runner.cleanup()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="DC_LAB Robotic Studio with a simulated DCLabRobot board")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    try:
        asyncio.run(main(args.port, not args.no_browser))
    except KeyboardInterrupt:
        print("\nStopped.")
