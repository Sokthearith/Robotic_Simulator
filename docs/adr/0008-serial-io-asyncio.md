# ADR-0008: Serial and device I/O runs on asyncio

- **Status:** Accepted (chosen by the project owner on 2026-12-06)
- **Date:** 2026-12-06

## Context
The backend is a FastAPI app ([ADR-0005](0005-backend-fastapi-websocket.md))
running on one asyncio event loop. In Phase 2 it also has to read and write
serial ports (and later TCP sockets) continuously: telemetry at 50–200 Hz,
ACK timeouts of about 100 ms, heartbeats, and port hot-plug detection.

## Options considered
1. **asyncio** with `pyserial-asyncio` (or `serial_asyncio_fast`). Serial, TCP
   and WebSocket all live on one event loop, and timeouts are plain
   `asyncio.wait_for`. Code that blocks stalls everything, so CPU-heavy work
   (IK) must stay short or go to a thread.
2. **Threads** with plain pyserial, one reader thread per port, bridged to
   asyncio with `loop.call_soon_threadsafe`. Simple blocking code, but shared
   state needs locks, and shutdown is harder.

## Decision
Option 1. Every transport implements an async interface
(`async read() / write() / close()`). `DeviceClient`, the heartbeat and
telemetry handling are asyncio tasks owned by the session. Kinematics calls
that may take longer than about 5 ms run in `asyncio.to_thread`.

## Consequences
- One concurrency model across WebSocket, serial and TCP. The
  `LoopbackTransport` and `FakeDevice` used in tests are async too.
- Tests use `pytest-asyncio`.
- On Windows, pyserial-asyncio's serial support needs the proactor-compatible
  implementation. Check this when Windows support is tested.

## Revisit if
A transport library offers only blocking calls. Wrap it in a thread behind the
same async interface instead of changing the model.
