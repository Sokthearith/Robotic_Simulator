# Legacy prototypes

Earlier versions of the project, kept **frozen** for reference. Never edit them
(see [CLAUDE.md](../CLAUDE.md)). The current platform lives in `backend/`,
`frontend/` and `robots/`.

| Version | Folder | What it added |
|---|---|---|
| v1 | [`v1/`](v1/) | 6-DOF arm visualizer: Python DLS IK, `http.server`, Three.js UI |
| v2 | [`v2/`](v2/) | Second robot: 4-DOF SCARA with an analytical solver |
| v3 | [`v3/`](v3/) | Dark and light themes for the UI and the 3D scene |
| v4 | [`v4/`](v4/) | Shared geometry, collision checking, self-test. **The regression baseline** ([audit](../docs/V4_AUDIT.md)) |
| v5 | [`v5/`](v5/) | Start screen and hardware connection (serial discovery, aiohttp WebSocket). Reference for Phase 2 |
| v6 | [`v6/`](v6/) | "DC_LAB Robotic Studio": hardware control for ESP32 + CAN + MKS ODrive Mini (pins, transceiver, CAN ID per joint), a D-H robot model panel with a kinematic diagram, and a simulated board. Includes the **DCLabRobot 0.2.0 Arduino library** ([`v6/firmware/DCLabRobot/`](v6/firmware/DCLabRobot/), [changelog](v6/firmware/CHANGELOG.txt), [install](v6/firmware/HOW_TO_INSTALL.txt)). Reference for the owner's real hardware |

Each one runs on its own, for example:

```bash
python3 legacy/v3/robot_visualizer_3.py
```

v6 needs `pip install -r legacy/v6/requirements.txt` (aiohttp, pyserial). v1–v4 load Three.js from a CDN, so they need an internet connection.
