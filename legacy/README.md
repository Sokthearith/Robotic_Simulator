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

Each one runs on its own, for example:

```bash
python3 legacy/v3/robot_visualizer_3.py
```

v1–v4 load Three.js from a CDN, so they need an internet connection.
