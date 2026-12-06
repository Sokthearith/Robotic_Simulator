"""Robot geometry for the two v4 robots, copied verbatim from the prototype.

This dict is what ``GET /api/config`` serves and what both legacy engines
read. It is replaced by ``robots/*.yaml`` in Phase 1.5 Step 2.
"""

from typing import Any, Dict

ROBOT_GEOMETRY: Dict[str, Dict[str, Any]] = {
    "articulated": {
        "name": "6-DOF Articulated Arm",
        "L_base": 0.22,  # floor -> shoulder (J2) axis
        "L_boom": 0.38,  # shoulder axis -> elbow axis
        "L_forearm": 0.32,  # elbow axis -> wrist pitch axis
        "L_tool": 0.12,  # wrist pitch axis -> gripper TCP (fingertip centre)
        "keepout_radius": 0.24,  # no TCP targets inside this radius ...
        "keepout_height": 0.18,  # ... below this height (pedestal + turntable)
        "floor_clearance": 0.02,
        "joints": [
            {"name": "Q1 (Base Yaw)", "min": -170, "max": 170, "unit": "°"},
            {"name": "Q2 (Shoulder Pitch)", "min": -60, "max": 110, "unit": "°"},
            {"name": "Q3 (Elbow Pitch)", "min": -140, "max": 30, "unit": "°"},
            {"name": "Q4 (Forearm Roll)", "min": -170, "max": 170, "unit": "°"},
            {"name": "Q5 (Wrist Pitch)", "min": -110, "max": 110, "unit": "°"},
            {"name": "Q6 (Tool Roll)", "min": -180, "max": 180, "unit": "°"},
        ],
        "home": [0, -10, -100, 0, -70, 0],
        "workspace": {"x": [-0.75, 0.75], "y": [0.02, 0.90], "z": [-0.75, 0.75]},
        "default_target": [0.30, 0.20, 0.30],
    },
    "scara": {
        "name": "4-DOF SCARA Assembly Robot",
        "L1": 0.35,  # shoulder axis -> elbow axis
        "L2": 0.30,  # elbow axis -> quill axis
        "column_top": 0.355,
        "link1_y": 0.40,  # link 1 centre height (thickness link1_t)
        "link1_t": 0.08,
        "link2_y": 0.49,  # link 2 centre height - stacked above link 1
        "link2_t": 0.07,
        "nut_bottom": 0.44,  # ball-screw/spline nut housing at the quill
        "nut_top": 0.56,
        "shaft_len": 0.48,  # spline shaft length above the tool flange
        "flange_y0": 0.42,  # tool flange height at Q3 = 0
        "tool_len": 0.10,  # flange -> suction-cup TCP
        "joints": [
            {"name": "Q1 (Base Yaw)", "min": -135, "max": 135, "unit": "°"},
            {"name": "Q2 (Elbow Yaw)", "min": -140, "max": 140, "unit": "°"},
            {"name": "Q3 (Z Stroke Quill)", "min": 0, "max": 300, "unit": "mm"},
            {"name": "Q4 (Tool Roll)", "min": -180, "max": 180, "unit": "°"},
        ],
        "home": [0, 0, 150, 0],
        "workspace": {"x": [-0.65, 0.65], "y": [0.02, 0.32], "z": [-0.65, 0.65]},
        "default_target": [0.26, 0.15, 0.30],
    },
}
