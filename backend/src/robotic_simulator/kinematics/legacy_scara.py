"""The v4 4-DOF SCARA engine, copied verbatim (class renamed).

Analytical IK that picks the feasible elbow branch closest to the current
pose. Y-up world, as in v4. Replaced by the generic model plus the
``scara_analytic`` plugin in Phase 1.5 Step 4.
"""

import math
from typing import Any, Dict, List, Tuple

from robotic_simulator.math3d import ORIGIN, Vec3, clamp, wrap_angle


class LegacyScaraEngine:
    """Shoulder/elbow yaw about vertical axes, Q3 = downward quill stroke,
    Q4 = tool roll. TCP y = flange_y0 - Q3 - tool_len."""

    def __init__(self, geometry: Dict[str, Any]):
        self.g = geometry
        self.L1 = geometry["L1"]
        self.L2 = geometry["L2"]
        self.flange_y0 = geometry["flange_y0"]
        self.tool_len = geometry["tool_len"]
        j = geometry["joints"]
        self.joint_limits = [
            (math.radians(j[0]["min"]), math.radians(j[0]["max"])),
            (math.radians(j[1]["min"]), math.radians(j[1]["max"])),
            (j[2]["min"] / 1000.0, j[2]["max"] / 1000.0),
            (math.radians(j[3]["min"]), math.radians(j[3]["max"])),
        ]
        home = geometry["home"]
        self.q = [
            math.radians(home[0]),
            math.radians(home[1]),
            home[2] / 1000.0,
            math.radians(home[3]),
        ]

        elbow_limit = max(abs(v) for v in self.joint_limits[1])
        self.r_min = (
            math.sqrt(self.L1**2 + self.L2**2 + 2 * self.L1 * self.L2 * math.cos(elbow_limit))
            + 0.001
        )
        self.r_max = self.L1 + self.L2 - 0.001
        self.y_min = self.flange_y0 - self.joint_limits[2][1] - self.tool_len
        self.y_max = self.flange_y0 - self.joint_limits[2][0] - self.tool_len
        self.tool_yaw = 0.0  # Q4 holds the tool at this world yaw

    def forward_kinematics(self, q_state: List[float] = None) -> Tuple[Vec3, List[Vec3]]:
        q1, q2, q3, _ = q_state if q_state is not None else self.q
        g = self.g
        x1 = self.L1 * math.sin(q1)
        z1 = self.L1 * math.cos(q1)
        x2 = x1 + self.L2 * math.sin(q1 + q2)
        z2 = z1 + self.L2 * math.cos(q1 + q2)
        flange_y = self.flange_y0 - q3
        ee_pos = Vec3(x2, flange_y - self.tool_len, z2)
        nodes = [
            ORIGIN,
            Vec3(0, g["link1_y"], 0),
            Vec3(x1, g["link1_y"], z1),
            Vec3(x2, g["link2_y"], z2),
            Vec3(x2, flange_y, z2),
            ee_pos,
        ]
        return ee_pos, nodes

    def solve_ik(self, target_request: Vec3) -> Dict[str, Any]:
        tx, ty, tz = target_request.x, target_request.y, target_request.z
        clamped = False

        r = math.hypot(tx, tz)
        if r > self.r_max or r < self.r_min:
            if r < 1e-6:
                tx, tz, r = 0.0, 1.0, 1.0
            s = clamp(r, self.r_min, self.r_max) / r
            tx *= s
            tz *= s
            r = math.hypot(tx, tz)
            clamped = True
        if ty < self.y_min or ty > self.y_max:
            ty = clamp(ty, self.y_min, self.y_max)
            clamped = True

        cos_q2 = clamp((r**2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2), -1.0, 1.0)
        q2_abs = math.acos(cos_q2)
        beta = math.atan2(tx, tz)

        candidates = []
        for sign in (1.0, -1.0):
            q2 = sign * q2_abs
            alpha = math.atan2(self.L2 * math.sin(q2), self.L1 + self.L2 * math.cos(q2))
            q1 = wrap_angle(beta - alpha)
            feasible = (
                self.joint_limits[0][0] <= q1 <= self.joint_limits[0][1]
                and self.joint_limits[1][0] <= q2 <= self.joint_limits[1][1]
            )
            motion = abs(q1 - self.q[0]) + abs(q2 - self.q[1])
            candidates.append((not feasible, motion, q1, q2))
        candidates.sort()
        infeasible, _, q1, q2 = candidates[0]
        if infeasible:
            clamped = True
        q1 = clamp(q1, *self.joint_limits[0])
        q2 = clamp(q2, *self.joint_limits[1])

        q3 = clamp(self.flange_y0 - ty - self.tool_len, *self.joint_limits[2])
        q4 = clamp(wrap_angle(self.tool_yaw - (q1 + q2)), *self.joint_limits[3])

        self.q = [q1, q2, q3, q4]
        target = Vec3(tx, ty, tz)
        if infeasible:
            # Behind the Q1 stops: report the closest pose the limits allow.
            target, _ = self.forward_kinematics()
        return self.result(target_request, target, clamped)

    def set_joints_ui(self, q_ui: List[float]) -> Dict[str, Any]:
        q = [math.radians(q_ui[0]), math.radians(q_ui[1]), q_ui[2] / 1000.0, math.radians(q_ui[3])]
        self.q = [clamp(v, lo, hi) for v, (lo, hi) in zip(q, self.joint_limits)]
        tcp, _ = self.forward_kinematics()
        return self.result(tcp, tcp, False)

    def result(self, requested: Vec3, target: Vec3, clamped: bool) -> Dict[str, Any]:
        q1, q2, q3, q4 = self.q
        ee_pos, nodes = self.forward_kinematics()
        q_ui = [
            round(math.degrees(q1), 3),
            round(math.degrees(q2), 3),
            round(q3 * 1000, 2),
            round(math.degrees(q4), 3),
        ]
        return {
            "robot_type": "scara",
            "q_ui": q_ui,
            "q_deg": q_ui,
            "q_raw": [round(v, 6) for v in self.q],
            "ee_pos": ee_pos.to_dict(),
            "target_pos": target.to_dict(),
            "requested_pos": requested.to_dict(),
            "clamped": clamped,
            "offset_mm": round((requested - target).norm() * 1000, 1),
            "nodes": [n.to_dict() for n in nodes],
            "error_mm": round((target - ee_pos).norm() * 1000, 2),
            "tool_tilt_deg": 0.0,
        }
