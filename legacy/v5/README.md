# DC_LAB Robotic Studio — version 5

Start screen and workspace selection for the modular robotics platform.
The robot visualizer (`simulation/robot_visualizer_4.py`) is an unchanged copy of v4.

## Run

```powershell
cd legacy/v5
pip install -r requirements.txt     # once: aiohttp + pyserial
python dc_lab_studio.py             # opens http://localhost:8000
```

Options: `--port 8080`, `--no-browser`. Stop with Ctrl+C.
If port 8000 is busy the studio uses the next free port and prints it.

## Workflows

| Screen | URL | Needs hardware |
|---|---|---|
| Start screen | `/` | No |
| Simulator (v4 visualizer, unchanged file + "Studio" back button added when served) | `/simulator?robot=articulated` or `scara` | No |
| Hardware connection | `/#/hardware` | Optional |

The serial connection is owned by the Python backend, so it stays open while you move
between the start screen and the simulator. The chosen robot model is shared by both
workflows — connecting hardware never rebuilds the model.

## Architecture

```
Browser (frontend/)  ──WebSocket /ws──►  Python backend (backend/)  ──USB Serial──►  any controller
   start + hardware views                 server.py   (aiohttp, one port)          ESP32 / STM32 / Arduino /
   simulator page (unchanged) ─HTTP─►     sim_bridge  (/simulator, /api/ik, /api/fk)  RP2040 / custom
                                          devices/    (discovery, manager, transports)
```

- `backend/ws_protocol.py` — message format `{type, id, payload}` and the list of message types.
- `backend/devices/transports/base.py` — Transport interface; `serial_transport.py` implements USB Serial.
  Network/other links plug in here later without frontend changes.
- `backend/devices/board_hints.py` — USB VID/PID → display hint only. Nothing branches on the board type.
- `backend/devices/manager.py` — connection state machine: disconnected → connecting → connected / error.

### WebSocket messages

| Browser → backend | Backend → browser |
|---|---|
| `hello` | `server.info` (version, capabilities, robots) |
| `session.get`, `session.set {robot_type}` | `session.state` |
| `ports.list` | `ports.result`, `ports.changed` (plug/unplug) |
| `device.connect {transport, port, baud}`, `device.disconnect`, `device.get` | `device.state`, `device.log` (raw text lines) |
| `ping` | `pong`, `error {code, message}` |

Not included yet: motor control, encoders, PID, firmware protocols.
