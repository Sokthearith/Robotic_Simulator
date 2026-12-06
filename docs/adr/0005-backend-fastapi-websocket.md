# ADR-0005: Backend uses FastAPI + uvicorn, with a WebSocket for live traffic

- **Status:** Accepted (approved by the project owner on 2026-12-06)
- **Date:** 2026-12-06

## Context
v4 uses the standard library's `http.server`, which has no WebSocket support.
The backend must push joint state and hardware telemetry to the browser
continuously (up to about 200 Hz), validate every incoming message, and
manage serial connections concurrently.

## Options considered
1. **FastAPI + uvicorn.** WebSocket built in, request and message validation
   with pydantic, async (good alongside serial I/O), automatic API docs at
   `/docs`. Widely known.
2. **`websockets` library + stdlib HTTP.** Minimal dependencies, but routing,
   validation and static files would be written by hand.
3. **aiohttp.** Capable, but less common and validation is manual.

## Decision
Option 1, adopted **in Phase 1.5 Step 1**. The v4 REST endpoints are re-served
by FastAPI unchanged, so the server is only rewritten once.

## Consequences
- **Dependencies:** `fastapi`, `uvicorn[standard]`, `pydantic`, and
  `pyserial` / `pyserial-asyncio` later.
- **Message schemas:** pydantic models are the backend's definition of
  [WEBSOCKET_API.md](../WEBSOCKET_API.md).
- **Serial I/O:** runs in asyncio tasks, or in threads bridged to asyncio.
  This is decided in Phase 2.
- **Binding:** the server binds to `127.0.0.1` only by default, since it
  controls hardware.

## Revisit if
The backend ever has to run on a very constrained host (e.g. inside the
robot), where a lighter server would matter.
