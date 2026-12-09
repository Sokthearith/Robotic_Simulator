"""
DC_LAB Robotic Studio - localhost backend (aiohttp, one process, one port).

    GET  /                 start screen (frontend/index.html)
    GET  /static/...       start-screen assets
    GET  /simulator        existing robot visualizer, unchanged
    GET  /api/config       \
    POST /api/ik            > visualizer API (served by sim_bridge)
    POST /api/fk           /
    GET  /api/status       backend health/capabilities (plain HTTP)
    GET  /downloads/DCLabRobot.zip   Arduino library for the ESP32 (Add .ZIP Library)
    WS   /ws               studio WebSocket (sessions, ports, device state, robot control)
"""

import asyncio
import io
import os
import socket
import sys
import time
import webbrowser
import zipfile
from pathlib import Path
from typing import Any, Dict, Optional, Set

from aiohttp import WSMsgType, web

from . import sim_bridge
from .devices.discovery import PortWatcher, list_serial_ports
from .devices.manager import DeviceManager
from .devices.robot_link import DeviceRequestError
from .devices.transports.serial_transport import SERIAL_AVAILABLE
from .ws_protocol import PROTOCOL_VERSION, ProtocolError, make_error, make_message, parse_message

APP_NAME = "DC_LAB Robotic Studio"
APP_VERSION = "7.4.0"
FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"
LIBRARY_DIR = Path(__file__).resolve().parent.parent / "firmware" / "DCLabRobot"


class StudioHub:
    """Shared backend state and the set of connected browser tabs."""

    def __init__(self):
        self.clients: Set[web.WebSocketResponse] = set()
        catalog = sim_bridge.robot_catalog()
        self.session: Dict[str, Any] = {
            "robot_type": catalog[0]["key"] if catalog else None,
            "updated": time.time(),
        }
        self.devices = DeviceManager(self.broadcast)
        self.ports = PortWatcher(self._ports_changed)

    # ------------------------------------------------------------ messaging
    async def broadcast(self, msg_type: str, payload: Dict[str, Any]) -> None:
        text = make_message(msg_type, payload)
        dead = []
        for ws in list(self.clients):
            try:
                await ws.send_str(text)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    async def _ports_changed(self, change: Dict[str, Any]) -> None:
        await self.broadcast("ports.changed", change)

    def server_info(self) -> Dict[str, Any]:
        return {
            "app": APP_NAME,
            "version": APP_VERSION,
            "protocol": PROTOCOL_VERSION,
            "capabilities": {
                "simulation": True,
                "serial": SERIAL_AVAILABLE,
                "network": False,
                "robot_protocol": 2,     # DCLabRobot 0.3.0 (still talks to 0.1/0.2 boards)
                "motor_lab": True,       # graphs, PID tuning, step test, encoder comparison
                "calibration": True,     # v7.1 bring-up & calibration wizard
                "simulation2": True,     # v7.2 robot platform: URDF, CAD renderer, IK, trajectories
            "robot_builder": True,   # v7.3 Robot Builder: joint types R/C/P/F, modules, end effectors, mounts, paint
            "hw_architectures": True,   # v7.4 CAN / MCU-driver / direct (servo) architectures, driver catalog, wiring diagrams
                "arduino_library": LIBRARY_DIR.is_dir(),
            },
            "transports": [
                {"key": "serial", "label": "USB Serial", "available": SERIAL_AVAILABLE},
                {"key": "network", "label": "Network", "available": False},
            ],
            "robots": sim_bridge.robot_catalog(),
            "visualizer_sha256": sim_bridge.VISUALIZER_SHA256,
            "python": sys.version.split()[0],
        }

    # ------------------------------------------------------------- handlers
    async def handle(self, ws: web.WebSocketResponse, msg_type: str, msg_id: Any,
                     payload: Dict[str, Any]) -> None:
        if msg_type == "hello":
            await ws.send_str(make_message("server.info", self.server_info(), msg_id))
            await ws.send_str(make_message("session.state", self.session))
            await ws.send_str(make_message("device.state", self.devices.snapshot()))
            await ws.send_str(make_message("robot.state", self.devices.robot.snapshot()))
            if self.devices.robot.telemetry:
                await ws.send_str(make_message("robot.telemetry", self.devices.robot.telemetry))
            if self.devices.log_history:
                await ws.send_str(make_message("device.log", {
                    "lines": list(self.devices.log_history), "dropped": 0, "history": True,
                }))
        elif msg_type == "ping":
            await ws.send_str(make_message("pong", {"time": time.time()}, msg_id))
        elif msg_type == "session.get":
            await ws.send_str(make_message("session.state", self.session, msg_id))
        elif msg_type == "session.set":
            robot_type = payload.get("robot_type")
            valid = {r["key"] for r in sim_bridge.robot_catalog()}
            if robot_type not in valid:
                raise ProtocolError("bad_value", f"Unknown robot model '{robot_type}'")
            self.session.update(robot_type=robot_type, updated=time.time())
            await ws.send_str(make_message("session.state", self.session, msg_id))
            await self.broadcast("session.state", self.session)
        elif msg_type == "ports.list":
            ports = await self.ports.refresh()
            await ws.send_str(make_message("ports.result", {
                "ports": ports, "serial_available": SERIAL_AVAILABLE,
            }, msg_id))
        elif msg_type == "device.get":
            await ws.send_str(make_message("device.state", self.devices.snapshot(), msg_id))
        elif msg_type == "device.connect":
            port = payload.get("port")
            info = next((p for p in self.ports.ports if p["port"] == port), None)
            if info is None and SERIAL_AVAILABLE:
                info = next((p for p in await asyncio.to_thread(list_serial_ports) if p["port"] == port), {})
            try:
                snap = await self.devices.connect(payload.get("transport", "serial"), port,
                                                  payload.get("baud", 115200), info or {})
            except ValueError as exc:
                raise ProtocolError("connect_failed", str(exc))
            await ws.send_str(make_message("device.state", snap, msg_id))
        elif msg_type == "device.disconnect":
            snap = await self.devices.disconnect()
            await ws.send_str(make_message("device.state", snap, msg_id))
        elif msg_type.startswith("robot."):
            await self.handle_robot(ws, msg_type, msg_id, payload)

    async def handle_robot(self, ws: web.WebSocketResponse, msg_type: str, msg_id: Any,
                           payload: Dict[str, Any]) -> None:
        robot = self.devices.robot
        try:
            if msg_type == "robot.get":
                reply = robot.snapshot()
            elif msg_type == "robot.command":
                reply = await robot.command(payload.get("cmd"), payload.get("joint"), payload.get("value"))
            elif msg_type == "robot.config.get":
                await robot.request("GET_CONFIG", timeout=2.0)
                reply = robot.snapshot()
            elif msg_type == "robot.config.apply":
                reply = await robot.apply_config(payload.get("config"))
            elif msg_type == "robot.config.clear":
                reply = await robot.clear_config()
            elif msg_type == "robot.scan":
                reply = await robot.scan()
            elif msg_type == "robot.telemetry_rate":
                reply = await robot.set_telemetry_rate(payload.get("hz"))
            elif msg_type == "robot.gains.get":
                reply = await robot.get_gains(payload.get("joint"))
            elif msg_type == "robot.gains.set":
                reply = await robot.set_gains(payload.get("joint"), payload.get("gains"), bool(payload.get("save")))
            elif msg_type == "robot.calib.test_direction":
                reply = await robot.test_direction(payload.get("joint"), payload.get("amount"), payload.get("duty"))
            elif msg_type == "robot.calib.set":
                reply = await robot.set_calibration(payload.get("joint"), payload.get("cal"), bool(payload.get("save")))
            elif msg_type == "robot.step_test":
                reply = await robot.step_test(payload.get("joint"), payload.get("amplitude"),
                                              payload.get("duration", 1.5), bool(payload.get("return_to_start", True)))
            else:
                raise ProtocolError("unknown_type", f"Unknown message type '{msg_type}'")
        except DeviceRequestError as exc:
            raise ProtocolError(exc.code, exc.message)
        await ws.send_str(make_message("robot.reply", reply, msg_id))


async def websocket_handler(request: web.Request) -> web.WebSocketResponse:
    hub: StudioHub = request.app["hub"]
    ws = web.WebSocketResponse(heartbeat=20)
    await ws.prepare(request)
    hub.clients.add(ws)
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            msg_id = None
            try:
                msg_type, msg_id, payload = parse_message(msg.data)
                await hub.handle(ws, msg_type, msg_id, payload)
            except ProtocolError as exc:
                await ws.send_str(make_error(exc.code, exc.message, msg_id if msg_id is not None else exc.msg_id))
            except Exception as exc:  # keep the socket alive on unexpected errors
                await ws.send_str(make_error("internal", f"{type(exc).__name__}: {exc}", msg_id))
    finally:
        hub.clients.discard(ws)
    return ws


async def library_zip(request: web.Request) -> web.Response:
    """The Arduino library as a .zip for Sketch > Include Library > Add .ZIP Library."""
    if not LIBRARY_DIR.is_dir():
        raise web.HTTPNotFound(text="firmware/DCLabRobot is missing")
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(LIBRARY_DIR.rglob("*")):
            if path.is_file():
                archive.write(path, Path("DCLabRobot") / path.relative_to(LIBRARY_DIR))
    return web.Response(body=buffer.getvalue(), content_type="application/zip", headers={
        "Content-Disposition": 'attachment; filename="DCLabRobot.zip"',
        "Cache-Control": "no-cache",
    })


async def index_page(request: web.Request) -> web.FileResponse:
    return web.FileResponse(FRONTEND_DIR / "index.html", headers={"Cache-Control": "no-cache"})


async def api_status(request: web.Request) -> web.Response:
    hub: StudioHub = request.app["hub"]
    return web.json_response({**hub.server_info(), "device": hub.devices.snapshot(), "session": hub.session})


@web.middleware
async def no_cache_static(request: web.Request, handler):
    response = await handler(request)
    if request.path.startswith("/static/"):
        response.headers["Cache-Control"] = "no-cache"
    return response


def create_app() -> web.Application:
    app = web.Application(middlewares=[no_cache_static])
    hub = StudioHub()
    app["hub"] = hub
    app.router.add_get("/", index_page)
    app.router.add_get("/ws", websocket_handler)
    app.router.add_get("/api/status", api_status)
    app.router.add_get("/downloads/DCLabRobot.zip", library_zip)
    app.router.add_static("/static/", FRONTEND_DIR)
    sim_bridge.add_routes(app)

    async def on_startup(app):
        hub.devices.start()
        await hub.ports.refresh()
        hub.ports.start()

    async def on_cleanup(app):
        await hub.ports.stop()
        await hub.devices.shutdown()
        for ws in list(hub.clients):
            await ws.close()

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app


def _port_is_free(host: str, port: int) -> bool:
    # Explicit check: on Windows SO_REUSEADDR can let two servers share a port.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        if os.name == "nt" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            s.bind((host, port))
            return True
        except OSError:
            return False


async def _serve(host: str, port: int, open_browser: bool, page: str = "") -> None:
    chosen: Optional[int] = next((p for p in range(port, port + 10) if _port_is_free(host, p)), None)
    if chosen is None:
        print(f"[!] No free port in {port}..{port + 9}")
        return
    app = create_app()
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    site = web.TCPSite(runner, host, chosen, reuse_address=(os.name != "nt"))
    await site.start()

    url = f"http://localhost:{chosen}"
    print("\n" + "=" * 70)
    print(f" {APP_NAME}  v{APP_VERSION}")
    print("=" * 70)
    print(f" [✓] Studio running at:     {url}")
    print(f" [✓] Simulation 2.0:        {url}/#/sim2")
    print(f" [✓] Robot Builder:         {url}/#/builder")
    print(f" [✓] Classic simulator:     {url}/simulator")
    print(f" [{'✓' if SERIAL_AVAILABLE else '!'}] Serial driver:         "
          f"{'pyserial available' if SERIAL_AVAILABLE else 'missing - run: pip install pyserial'}")
    print(" Press Ctrl+C to stop.\n", flush=True)
    if open_browser:
        webbrowser.open(f"{url}/#/{page}" if page else url)
    try:
        while True:
            await asyncio.sleep(3600)
    finally:
        await runner.cleanup()


def run(host: str = "127.0.0.1", port: int = 8000, open_browser: bool = True, page: str = "") -> None:
    try:
        asyncio.run(_serve(host, port, open_browser, page))
    except KeyboardInterrupt:
        print("\n[!] Studio stopped.")
