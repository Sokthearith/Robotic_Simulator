"""
Simulation bridge: serves the existing robot visualizer without modifying it.

simulation/robot_visualizer_4.py is imported as a module (its own server only
starts under __main__). The only addition is a "Studio" back button inserted into
the page as it is served (see simulator_html). This bridge reproduces exactly what that file's HTTP
handler does - the page at /simulator and the /api/config, /api/ik and /api/fk
routes it calls - using the visualizer's own engines, geometry and lock.
"""

import asyncio
import hashlib
import importlib.util
import json
from pathlib import Path
from typing import Any, Dict, List

from aiohttp import web

VISUALIZER_PATH = Path(__file__).resolve().parent.parent / "simulation" / "robot_visualizer_4.py"


def _load_visualizer():
    spec = importlib.util.spec_from_file_location("robot_visualizer_4", VISUALIZER_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


viz = _load_visualizer()
VISUALIZER_SHA256 = hashlib.sha256(VISUALIZER_PATH.read_bytes()).hexdigest()


def robot_catalog() -> List[Dict[str, Any]]:
    """Robot models offered on the start screen (straight from ROBOT_GEOMETRY)."""
    catalog = []
    for key, geom in viz.ROBOT_GEOMETRY.items():
        catalog.append({
            "key": key,
            "name": geom["name"],
            "dof": len(geom["joints"]),
            "joints": [j["name"] for j in geom["joints"]],
        })
    return catalog


# "Back to studio" button added to the page as it is served. The visualizer
# file itself is not modified; if its header ever changes and the anchor is
# missing, the page is served exactly as the visualizer produces it.
BACK_BUTTON_ANCHOR = '<button id="btn-theme-toggle"'
BACK_BUTTON_HTML = (
    '<a href="/" id="btn-dclab-back" title="Back to DC_LAB Robotic Studio" '
    'class="glass-panel px-3.5 py-2 rounded-xl flex items-center gap-2 shadow-2xl '
    'hover:scale-105 active:scale-95 transition-transform cursor-pointer">'
    '<i data-lucide="arrow-left" class="w-4 h-4 text-blue-500"></i>'
    '<span class="text-xs font-bold">Studio</span></a>\n            '
)


def simulator_html() -> str:
    html = viz.HTML_CONTENT.replace("__ROBOT_CONFIG_JSON__", viz.ui_config_json())
    if html.count(BACK_BUTTON_ANCHOR) == 1:
        html = html.replace(BACK_BUTTON_ANCHOR, BACK_BUTTON_HTML + BACK_BUTTON_ANCHOR)
    return html


async def simulator_page(request: web.Request) -> web.Response:
    return web.Response(text=simulator_html(), content_type="text/html", charset="utf-8")


async def api_config(request: web.Request) -> web.Response:
    return web.json_response(viz.ROBOT_GEOMETRY)


async def _read_json(request: web.Request) -> Dict[str, Any]:
    body = await request.read()
    if not body:
        return {}
    try:
        data = json.loads(body.decode("utf-8"))
    except ValueError as exc:
        raise web.HTTPBadRequest(text=f"Invalid JSON: {exc}")
    if not isinstance(data, dict):
        raise web.HTTPBadRequest(text="JSON body must be an object")
    return data


def _engine_for(data: Dict[str, Any]):
    robot_type = data.get("robot_type", "scara")
    engine = viz.ENGINES.get(robot_type)
    if engine is None:
        raise web.HTTPBadRequest(text=f"Invalid Request Body: unknown robot_type '{robot_type}'")
    return robot_type, engine


def _locked(fn, *args):
    with viz.ENGINE_LOCK:
        return fn(*args)


async def api_ik(request: web.Request) -> web.Response:
    data = await _read_json(request)
    robot_type, engine = _engine_for(data)
    default = viz.ROBOT_GEOMETRY[robot_type]["default_target"]
    try:
        target = viz.Vec3(data.get("x", default[0]), data.get("y", default[1]), data.get("z", default[2]))
    except (TypeError, ValueError) as exc:
        raise web.HTTPBadRequest(text=f"Invalid Request Body: {exc}")
    result = await asyncio.to_thread(_locked, engine.solve_ik, target)
    return web.json_response(result)


async def api_fk(request: web.Request) -> web.Response:
    data = await _read_json(request)
    robot_type, engine = _engine_for(data)
    try:
        q = [float(v) for v in data["q"]]
    except (KeyError, TypeError, ValueError) as exc:
        raise web.HTTPBadRequest(text=f"Invalid Request Body: {exc}")
    if len(q) != len(viz.ROBOT_GEOMETRY[robot_type]["joints"]):
        raise web.HTTPBadRequest(text="Invalid Request Body: wrong number of joint values")
    result = await asyncio.to_thread(_locked, engine.set_joints_ui, q)
    return web.json_response(result)


async def api_report(request: web.Request) -> web.Response:
    # The visualizer's /?selftest=1 posts its report here; the studio does not store it.
    return web.json_response({"ok": True, "stored": False})


def add_routes(app: web.Application) -> None:
    app.router.add_get("/simulator", simulator_page)
    app.router.add_get("/simulator/", simulator_page)
    app.router.add_get("/api/config", api_config)
    app.router.add_post("/api/ik", api_ik)
    app.router.add_post("/api/fk", api_fk)
    app.router.add_post("/api/report", api_report)
