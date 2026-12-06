"""FastAPI app serving the v4 REST endpoints unchanged (ADR-0005).

Endpoints, as in v4:

- ``GET  /api/config``  the legacy robot geometry
- ``POST /api/ik``      ``{robot_type, x, y, z}`` -> solver result
- ``POST /api/fk``      ``{robot_type, q: [deg | mm, ...]}`` -> solver result
- ``POST /api/report``  the browser self-test report (only with ``--report``)

New in Phase 1.5 Step 2 (docs/WEBSOCKET_API.md §1):

- ``GET  /api/robots``         the robot files, with load errors if any
- ``GET  /api/robots/{name}``  one loaded, SI-normalised robot model

New in Phase 1.5 Step 5: ``WS /ws``, one ``RobotSession`` per connection with
validated messages (``api/ws.py``, ``api/schemas.py``).

The v4 REST solver endpoints keep their v4 behaviour (shared engines,
``robot_type`` defaulting to ``"scara"``) until the frontend has moved to
``/ws``; then they are removed.
"""

from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from robotic_simulator import __version__
from robotic_simulator.api.ws import create_ws_router
from robotic_simulator.kinematics.legacy_articulated import LegacyArticulatedEngine
from robotic_simulator.kinematics.legacy_geometry import ROBOT_GEOMETRY
from robotic_simulator.kinematics.legacy_scara import LegacyScaraEngine
from robotic_simulator.math3d import Vec3
from robotic_simulator.model import RobotCatalog, RobotDescriptionError
from robotic_simulator.model.loader import did_you_mean

WEB_DIR = Path(__file__).resolve().parent.parent / "web"

_NO_FRONTEND_PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Robotic Simulator</title></head>
<body style="font-family: system-ui, sans-serif; max-width: 40rem; margin: 3rem auto;">
<h1>Robotic Simulator backend is running</h1>
<p>The browser app has not been built into this package yet. Either:</p>
<ul>
<li>run the dev server: <code>npm --prefix frontend run dev</code>, then open
<a href="http://localhost:5173">http://localhost:5173</a>, or</li>
<li>build it once: <code>npm --prefix frontend run build</code>, then reload this page.</li>
</ul>
<p>API docs: <a href="/docs">/docs</a></p>
</body></html>
"""


def create_app(
    report_path: str | None = None,
    web_dir: Path | None = WEB_DIR,
    robots_dir: Path | None = None,
) -> FastAPI:
    """Build the app. ``report_path`` enables ``POST /api/report`` (self-test)."""
    app = FastAPI(title="Robotic Simulator", version=__version__)
    catalog = RobotCatalog(robots_dir)

    engines: dict[str, Any] = {
        "articulated": LegacyArticulatedEngine(ROBOT_GEOMETRY["articulated"]),
        "scara": LegacyScaraEngine(ROBOT_GEOMETRY["scara"]),
    }
    # The legacy solvers keep state and FastAPI runs sync handlers in a
    # thread pool, so access is serialised exactly as in v4.
    engine_lock = threading.Lock()

    async def read_json(request: Request) -> dict[str, Any]:
        body = await request.body()
        try:
            data = json.loads(body.decode("utf-8")) if body else {}
        except ValueError as exc:
            raise HTTPException(400, f"Invalid JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise HTTPException(400, "Invalid Request Body: expected a JSON object")
        return data

    def engine_for(data: dict[str, Any]) -> tuple[str, Any]:
        robot_type = data.get("robot_type", "scara")
        engine = engines.get(robot_type)
        if engine is None:
            raise HTTPException(400, f"Invalid Request Body: unknown robot_type '{robot_type}'")
        return robot_type, engine

    @app.get("/api/config")
    def get_config() -> JSONResponse:
        return JSONResponse(ROBOT_GEOMETRY)

    @app.post("/api/ik")
    async def post_ik(request: Request) -> JSONResponse:
        data = await read_json(request)
        robot_type, engine = engine_for(data)
        default = ROBOT_GEOMETRY[robot_type]["default_target"]
        try:
            target = Vec3(
                data.get("x", default[0]), data.get("y", default[1]), data.get("z", default[2])
            )
        except (TypeError, ValueError) as exc:
            raise HTTPException(400, f"Invalid Request Body: {exc}") from exc
        with engine_lock:
            result = engine.solve_ik(target)
        return JSONResponse(result)

    @app.post("/api/fk")
    async def post_fk(request: Request) -> JSONResponse:
        data = await read_json(request)
        robot_type, engine = engine_for(data)
        try:
            q = [float(v) for v in data["q"]]
        except (KeyError, TypeError, ValueError) as exc:
            raise HTTPException(400, f"Invalid Request Body: {exc!r}") from exc
        if len(q) != len(ROBOT_GEOMETRY[robot_type]["joints"]):
            raise HTTPException(400, "Invalid Request Body: wrong number of joint values")
        with engine_lock:
            result = engine.set_joints_ui(q)
        return JSONResponse(result)

    @app.get("/api/robots")
    def list_robots() -> JSONResponse:
        out = []
        for entry in catalog.entries():
            if entry.model is not None:
                out.append({**entry.model.summary(), "problems": []})
            else:
                assert entry.error is not None
                out.append(
                    {
                        "name": entry.name,
                        "title": entry.name,
                        "description": None,
                        "joints": None,
                        "problems": [str(p) for p in entry.error.problems],
                    }
                )
        return JSONResponse(out)

    @app.get("/api/robots/{name}")
    def get_robot(name: str) -> JSONResponse:
        try:
            model = catalog.load(name)
        except KeyError:
            names = catalog.names()
            return JSONResponse(
                {
                    "detail": f"no robot named '{name}'{did_you_mean(name, names)}",
                    "available": names,
                },
                status_code=404,
            )
        except RobotDescriptionError as exc:
            return JSONResponse(
                {
                    "detail": f"robot file '{name}' has {len(exc.problems)} problem(s)",
                    "problems": [str(p) for p in exc.problems],
                },
                status_code=422,
            )
        return JSONResponse(model.to_json())

    if report_path:

        @app.post("/api/report")
        async def post_report(request: Request) -> JSONResponse:
            data = await read_json(request)
            with open(report_path, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=2)
            print(f" [✓] Self-test report written to {report_path}", flush=True)
            return JSONResponse({"ok": True})

    # Before the static mount at "/", which would otherwise claim /ws.
    app.include_router(create_ws_router(catalog))

    if web_dir is not None and (web_dir / "index.html").is_file():
        app.mount("/", StaticFiles(directory=web_dir, html=True), name="web")
    else:

        @app.get("/", response_class=HTMLResponse, include_in_schema=False)
        def no_frontend() -> str:
            return _NO_FRONTEND_PAGE

    return app
