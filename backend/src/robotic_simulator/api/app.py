"""The FastAPI app (ADR-0005).

- ``GET  /api/robots``         the robot files, with load errors if any
- ``GET  /api/robots/{name}``  one loaded, SI-normalised robot model
- ``WS   /ws``                 everything live: one ``RobotSession`` per connection
  (``api/ws.py``, messages in ``api/schemas.py``, docs/WEBSOCKET_API.md)
  and one ``DeviceManager`` for the whole backend (``app.state.hardware``),
  which stops every device when the app shuts down (SAFETY.md rule 5)
- ``POST /api/report``         the browser self-test report (only with ``--report``)
- ``GET  /api/robots/{name}/workspace``  the workspace cloud (``api/workspace.py``, P7-T4)
- ``GET  /api/motion/last.csv``  the last move's samples (``api/motion.py``, P7-T3)

The v4 REST endpoints (``/api/config``, ``/api/ik``, ``/api/fk``) and their
shared, stateful engines were removed in the Phase 1.5 final integration.
"""

from __future__ import annotations

import json
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from robotic_simulator import __version__
from robotic_simulator.api import editor, motion, recordings, workspace
from robotic_simulator.api.ws import create_ws_router
from robotic_simulator.hardware.manager import DeviceManager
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
    hardware: DeviceManager | None = None,
) -> FastAPI:
    """Build the app. ``report_path`` enables ``POST /api/report`` (self-test)."""
    devices = hardware if hardware is not None else DeviceManager()

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        yield
        await devices.shutdown()  # STOP every device before the backend exits

    app = FastAPI(title="Robotic Simulator", version=__version__, lifespan=lifespan)
    app.state.hardware = devices
    catalog = RobotCatalog(robots_dir)
    app.state.catalog = catalog  # for the routers (Phase 6: api/editor/*)

    async def read_json(request: Request) -> dict[str, Any]:
        body = await request.body()
        try:
            data = json.loads(body.decode("utf-8")) if body else {}
        except ValueError as exc:
            raise HTTPException(400, f"Invalid JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise HTTPException(400, "Invalid Request Body: expected a JSON object")
        return data

    @app.get("/api/robots")
    def list_robots() -> JSONResponse:
        out = []
        for entry in catalog.entries():
            # ADR-0019: shipped with the app, or made in the editor (Phase 6
            # gives the catalog's entries a source; until then all are built in).
            source = getattr(entry, "source", "builtin")
            if entry.model is not None:
                out.append({**entry.model.summary(), "problems": [], "source": source})
            else:
                assert entry.error is not None
                out.append(
                    {
                        "name": entry.name,
                        "title": entry.name,
                        "description": None,
                        "joints": None,
                        "problems": [str(p) for p in entry.error.problems],
                        "source": source,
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

    # Before the static mount at "/", which would otherwise claim /ws and /api/*.
    app.include_router(create_ws_router(catalog, manager=devices))
    app.include_router(recordings.router)  # GET /api/recordings/{id}.csv (P5-T5)
    app.include_router(editor.router)  # /api/editor/* (Phase 6)
    app.include_router(workspace.router)  # GET /api/robots/{name}/workspace (P7-T4)
    app.include_router(motion.router)  # GET /api/motion/last.csv (P7-T3)

    if web_dir is not None and (web_dir / "index.html").is_file():
        app.mount("/", StaticFiles(directory=web_dir, html=True), name="web")
    else:

        @app.get("/", response_class=HTMLResponse, include_in_schema=False)
        def no_frontend() -> str:
            return _NO_FRONTEND_PAGE

    return app
