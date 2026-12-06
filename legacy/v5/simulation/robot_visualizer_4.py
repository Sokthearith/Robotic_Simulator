"""
MULTI-ROBOT 3D KINEMATICS VISUALIZER (PYTHON ENGINE + THREE.JS FRONTEND)  - v4
-------------------------------------------------------------------------------
Supported Models:
 1. 6-DOF Industrial Articulated Robotic Arm
 2. 4-DOF SCARA Assembly Robot (Selective Compliance Assembly Robot Arm)

Features:
 - Python kinematics engines (weighted DLS 6-DOF with tool-down orientation,
   analytical SCARA with elbow-branch selection)
 - ROBOT_GEOMETRY is the single source of truth: the Three.js meshes are built
   from the same link lengths, offsets and joint limits the solvers use
 - Live mesh-based interference check (self-collision, base and floor)
 - Built-in `http.server` on http://localhost:8000
 - REST API: GET /api/config, POST /api/ik, POST /api/fk
 - Dark / Light UI & 3D environment themes

Geometry revision (v4) - conflicts fixed:
 * SCARA: the drawn suction-cup tip was 285 mm below the solved TCP; the
   tool/quill now sit exactly on the kinematic TCP.
 * SCARA: link 1 and link 2 were coplanar and passed through each other when
   the elbow folded; link 2 now rides on top of link 1 with a bearing gap.
 * SCARA: the quill shaft detached from the arm at long strokes; the spline
   shaft now runs through a nut housing over the full stroke.
 * SCARA: minimum reach ignored the +/-140 deg elbow limit; IK now picks the
   feasible elbow branch closest to the current pose.
 * 6-DOF: the gripper fingertip did not reach L_tool; it now ends on the TCP.
 * 6-DOF: the upper arm is a twin-plate yoke so the forearm folds between the
   plates instead of through them; shoulder/elbow/wrist hubs have running gaps.
 * 6-DOF: IK keeps the tool pointing down and respects the base keep-out and
   the reachable shell, so solutions stay off the pedestal and the floor.
 * The frontend now only calls the IK server when the target changes.
"""

import argparse
import http.server
import json
import math
import os
import sys
import threading
import urllib.parse
import webbrowser
from typing import Any, Dict, List, Optional, Tuple

# ==============================================================================
# 0. SHARED ROBOT GEOMETRY (single source for solvers and 3D meshes, metres)
# ==============================================================================

ROBOT_GEOMETRY: Dict[str, Dict[str, Any]] = {
    "articulated": {
        "name": "6-DOF Articulated Arm",
        "L_base": 0.22,      # floor -> shoulder (J2) axis
        "L_boom": 0.38,      # shoulder axis -> elbow axis
        "L_forearm": 0.32,   # elbow axis -> wrist pitch axis
        "L_tool": 0.12,      # wrist pitch axis -> gripper TCP (fingertip centre)
        "keepout_radius": 0.24,   # no TCP targets inside this radius ...
        "keepout_height": 0.18,   # ... below this height (pedestal + turntable)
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
        "L1": 0.35,          # shoulder axis -> elbow axis
        "L2": 0.30,          # elbow axis -> quill axis
        "column_top": 0.355,
        "link1_y": 0.40,     # link 1 centre height (thickness link1_t)
        "link1_t": 0.08,
        "link2_y": 0.49,     # link 2 centre height - stacked above link 1
        "link2_t": 0.07,
        "nut_bottom": 0.44,  # ball-screw/spline nut housing at the quill
        "nut_top": 0.56,
        "shaft_len": 0.48,   # spline shaft length above the tool flange
        "flange_y0": 0.42,   # tool flange height at Q3 = 0
        "tool_len": 0.10,    # flange -> suction-cup TCP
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


# ==============================================================================
# 1. PURE PYTHON RIGID BODY & SE(3) KINEMATICS ENGINES
# ==============================================================================

class Vec3:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    def __add__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x - o.x, self.y - o.y, self.z - o.z)

    def __mul__(self, s: float) -> "Vec3":
        return Vec3(self.x * s, self.y * s, self.z * s)

    def __rmul__(self, s: float) -> "Vec3":
        return self * s

    def dot(self, o: "Vec3") -> float:
        return self.x * o.x + self.y * o.y + self.z * o.z

    def cross(self, o: "Vec3") -> "Vec3":
        return Vec3(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )

    def norm(self) -> float:
        return math.sqrt(self.dot(self))

    def normalize(self) -> "Vec3":
        n = self.norm()
        return Vec3(self.x / n, self.y / n, self.z / n) if n > 1e-9 else Vec3()

    def copy(self) -> "Vec3":
        return Vec3(self.x, self.y, self.z)

    def to_dict(self) -> Dict[str, float]:
        return {"x": round(self.x, 6), "y": round(self.y, 6), "z": round(self.z, 6)}


class Mat4:
    def __init__(self, data: List[List[float]] = None):
        if data:
            self.m = data
        else:
            self.m = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]

    @staticmethod
    def translation(x: float, y: float, z: float) -> "Mat4":
        return Mat4([
            [1.0, 0.0, 0.0, float(x)],
            [0.0, 1.0, 0.0, float(y)],
            [0.0, 0.0, 1.0, float(z)],
            [0.0, 0.0, 0.0, 1.0],
        ])

    @staticmethod
    def rot_y(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4([
            [ct, 0.0, st, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-st, 0.0, ct, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])

    @staticmethod
    def rot_z(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4([
            [ct, -st, 0.0, 0.0],
            [st, ct, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])

    def __matmul__(self, o: "Mat4") -> "Mat4":
        a = self.m
        b = o.m
        return Mat4([
            [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)
        ])

    def transform_point(self, v: Vec3) -> Vec3:
        m = self.m
        return Vec3(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3],
        )

    def transform_vector(self, v: Vec3) -> Vec3:
        m = self.m
        return Vec3(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        )


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def solve_linear(a: List[List[float]], b: List[float]) -> Optional[List[float]]:
    """Gauss-Jordan elimination with partial pivoting (small dense systems)."""
    n = len(b)
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        for row in range(n):
            if row == col:
                continue
            factor = m[row][col] / m[col][col]
            if factor != 0.0:
                for k in range(col, n + 1):
                    m[row][k] -= factor * m[col][k]
    return [m[i][n] / m[i][i] for i in range(n)]


AXIS_Y = Vec3(0, 1, 0)
AXIS_Z = Vec3(0, 0, 1)
ORIGIN = Vec3(0, 0, 0)


# --- 1A. 6-DOF ARTICULATED ROBOT ENGINE ---
class KinematicsEngine6DOF:
    """Chain: J1 yaw(Y) @ shoulder height, J2 pitch(Z), J3 pitch(Z), J4 roll(Y),
    J5 pitch(Z), J6 roll(Y), TCP at L_tool along the J6 axis."""

    def __init__(self, geometry: Dict[str, Any]):
        self.g = geometry
        self.L_base = geometry["L_base"]
        self.L_boom = geometry["L_boom"]
        self.L_forearm = geometry["L_forearm"]
        self.L_tool = geometry["L_tool"]
        self.joint_limits = [
            (math.radians(j["min"]), math.radians(j["max"])) for j in geometry["joints"]
        ]
        self.home_q = [math.radians(v) for v in geometry["home"]]
        self.q = list(self.home_q)
        self.tool_down = Vec3(0, -1, 0)

        # Closest the wrist centre can come to the shoulder at the elbow limit.
        fold = max(abs(lim) for lim in self.joint_limits[2])
        self.d_min = math.sqrt(
            self.L_boom ** 2 + self.L_forearm ** 2
            + 2 * self.L_boom * self.L_forearm * math.cos(fold)
        )
        self.d_max = self.L_boom + self.L_forearm

    # ---------------- kinematics ----------------
    def chain(self, q: List[float]):
        T1 = Mat4.translation(0, self.L_base, 0) @ Mat4.rot_y(q[0])
        T2 = T1 @ Mat4.rot_z(q[1])
        T3 = T2 @ Mat4.translation(0, self.L_boom, 0) @ Mat4.rot_z(q[2])
        T4 = T3 @ Mat4.rot_y(q[3])
        T5 = T4 @ Mat4.translation(0, self.L_forearm, 0) @ Mat4.rot_z(q[4])
        T6 = T5 @ Mat4.rot_y(q[5])
        T_tcp = T6 @ Mat4.translation(0, self.L_tool, 0)

        frames = [T1, T2, T3, T4, T5, T6]
        local_axes = [AXIS_Y, AXIS_Z, AXIS_Z, AXIS_Y, AXIS_Z, AXIS_Y]
        axes = [T.transform_vector(a) for T, a in zip(frames, local_axes)]
        origins = [T.transform_point(ORIGIN) for T in frames]
        tcp = T_tcp.transform_point(ORIGIN)
        tool_axis = T6.transform_vector(AXIS_Y)
        return axes, origins, tcp, tool_axis

    def forward_kinematics(self, q_state: List[float] = None) -> Tuple[Vec3, List[Vec3]]:
        q = q_state if q_state is not None else self.q
        _, origins, tcp, _ = self.chain(q)
        nodes = [ORIGIN, origins[0], origins[2], origins[4], tcp]
        return tcp, nodes

    def clamp_joints(self, q: List[float]) -> List[float]:
        return [clamp(v, lo, hi) for v, (lo, hi) in zip(q, self.joint_limits)]

    # ---------------- reachable target ----------------
    def reachable_target(self, target: Vec3) -> Tuple[Vec3, bool]:
        """Project the request into the region the arm can reach tool-down
        without entering the pedestal keep-out or the floor."""
        g = self.g
        p = target.copy()
        clamped = False

        r_xz = math.hypot(p.x, p.z)
        if p.y < g["keepout_height"] and r_xz < g["keepout_radius"]:
            if r_xz < 1e-6:
                p.x, p.z = 0.0, g["keepout_radius"]
            else:
                s = g["keepout_radius"] / r_xz
                p.x *= s
                p.z *= s
            clamped = True

        shoulder = Vec3(0, self.L_base, 0)
        wrist = Vec3(p.x, p.y + self.L_tool, p.z)
        d = wrist - shoulder
        dn = d.norm()
        d_hi = self.d_max - 0.01
        d_lo = self.d_min + 0.02
        if dn > d_hi or dn < d_lo:
            direction = d.normalize() if dn > 1e-6 else Vec3(0, 0, 1)
            wrist = shoulder + direction * clamp(dn, d_lo, d_hi)
            p = Vec3(wrist.x, wrist.y - self.L_tool, wrist.z)
            clamped = True

        if p.y < g["floor_clearance"]:
            p.y = g["floor_clearance"]
            clamped = True
        return p, clamped

    # ---------------- solver ----------------
    def _dls(self, q_seed: List[float], target: Vec3, w_ori: float, iters: int,
             damping: float = 0.02) -> List[float]:
        q = list(q_seed)
        for _ in range(iters):
            axes, origins, tcp, tool_axis = self.chain(q)
            e_p = target - tcp
            e_o = tool_axis.cross(self.tool_down) if w_ori > 0 else Vec3()
            if e_p.norm() < 2e-5 and e_o.norm() < 2e-4:
                break

            cols = []
            for axis, origin in zip(axes, origins):
                lin = axis.cross(tcp - origin)
                col = [lin.x, lin.y, lin.z]
                if w_ori > 0:
                    col += [w_ori * axis.x, w_ori * axis.y, w_ori * axis.z]
                cols.append(col)
            err = [e_p.x, e_p.y, e_p.z]
            if w_ori > 0:
                err += [w_ori * e_o.x, w_ori * e_o.y, w_ori * e_o.z]

            m = len(err)
            jjt = [
                [sum(cols[k][i] * cols[k][j] for k in range(6)) + (damping ** 2 if i == j else 0.0)
                 for j in range(m)]
                for i in range(m)
            ]
            sol = solve_linear(jjt, err)
            if sol is None:
                break
            dq = [sum(cols[k][i] * sol[i] for i in range(m)) for k in range(6)]

            step = max(abs(v) for v in dq)
            scale = 0.25 / step if step > 0.25 else 1.0
            q = self.clamp_joints([q[k] + dq[k] * scale for k in range(6)])
        return q

    def _errors(self, q: List[float], target: Vec3) -> Tuple[float, float]:
        _, _, tcp, tool_axis = self.chain(q)
        tilt = math.degrees(math.acos(clamp(tool_axis.dot(self.tool_down), -1.0, 1.0)))
        return (target - tcp).norm(), tilt

    def solve_ik(self, target_request: Vec3) -> Dict[str, Any]:
        target, clamped = self.reachable_target(target_request)

        yaw = clamp(math.atan2(-target.z, target.x), *self.joint_limits[0])
        home_seed = list(self.home_q)
        home_seed[0] = yaw
        seeds = [list(self.q), home_seed]

        best_q, best_cost = None, float("inf")
        for index, seed in enumerate(seeds):
            q = self._dls(seed, target, w_ori=0.35, iters=80)
            pos_err, tilt = self._errors(q, target)
            if pos_err > 2e-4:
                q = self._dls(q, target, w_ori=0.0, iters=40)
                pos_err, tilt = self._errors(q, target)
            motion = sum(abs(a - b) for a, b in zip(q, self.q))
            cost = pos_err * 1000.0 + 0.05 * tilt + 0.05 * motion
            if cost < best_cost:
                best_q, best_cost = q, cost
            if index == 0 and pos_err < 1e-4 and tilt < 1.0:
                break

        self.q = best_q
        tcp, _ = self.forward_kinematics()
        if (target - tcp).norm() > 1e-3:
            # Outside the joint-limited workspace: report the closest pose reached.
            target, clamped = tcp, True
        return self.result(target_request, target, clamped)

    def set_joints_ui(self, q_ui: List[float]) -> Dict[str, Any]:
        self.q = self.clamp_joints([math.radians(v) for v in q_ui])
        tcp, _ = self.forward_kinematics()
        return self.result(tcp, tcp, False)

    def result(self, requested: Vec3, target: Vec3, clamped: bool) -> Dict[str, Any]:
        ee_pos, nodes = self.forward_kinematics()
        pos_err, tilt = self._errors(self.q, target)
        q_deg = [round(math.degrees(a), 3) for a in self.q]
        return {
            "robot_type": "articulated",
            "q_ui": q_deg,
            "q_deg": q_deg,
            "q_raw": [round(a, 6) for a in self.q],
            "ee_pos": ee_pos.to_dict(),
            "target_pos": target.to_dict(),
            "requested_pos": requested.to_dict(),
            "clamped": clamped,
            "offset_mm": round((requested - target).norm() * 1000, 1),
            "nodes": [n.to_dict() for n in nodes],
            "error_mm": round(pos_err * 1000, 2),
            "tool_tilt_deg": round(tilt, 2),
        }


# --- 1B. 4-DOF SCARA ROBOT ENGINE ---
class KinematicsEngineSCARA:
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
        self.q = [math.radians(home[0]), math.radians(home[1]), home[2] / 1000.0, math.radians(home[3])]

        elbow_limit = max(abs(v) for v in self.joint_limits[1])
        self.r_min = math.sqrt(
            self.L1 ** 2 + self.L2 ** 2 + 2 * self.L1 * self.L2 * math.cos(elbow_limit)
        ) + 0.001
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

        cos_q2 = clamp((r ** 2 - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2), -1.0, 1.0)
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
        q_ui = [round(math.degrees(q1), 3), round(math.degrees(q2), 3),
                round(q3 * 1000, 2), round(math.degrees(q4), 3)]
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


# Instantiate Global Engines
engine_6dof = KinematicsEngine6DOF(ROBOT_GEOMETRY["articulated"])
engine_scara = KinematicsEngineSCARA(ROBOT_GEOMETRY["scara"])
ENGINES = {"articulated": engine_6dof, "scara": engine_scara}
ENGINE_LOCK = threading.Lock()  # solvers keep state; serialise access across server threads

# ==============================================================================
# 2. EMBEDDED HTML + THREE.JS MULTI-ROBOT VISUALIZER DASHBOARD WITH THEMES
# ==============================================================================

HTML_CONTENT = r"""<!DOCTYPE html>
<html lang="en" class="dark">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Multi-Robot Kinematics Visualizer | Light & Dark Mode</title>
    <script src="https://cdn.tailwindcss.com"></script>
    <script>
        tailwind.config = { darkMode: 'class', theme: { extend: {} } }
    </script>
    <script src="https://unpkg.com/lucide@latest"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
    <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
    <style>
        body { margin: 0; overflow: hidden; font-family: 'Inter', system-ui, -apple-system, sans-serif; transition: background-color 0.3s ease, color 0.3s ease; }
        .dark body { background: #07090e; color: #e2e8f0; }
        .light body { background: #f8fafc; color: #0f172a; }

        .glass-panel { transition: background-color 0.3s ease, border-color 0.3s ease, color 0.3s ease; }
        .dark .glass-panel { background: rgba(13, 17, 23, 0.78); backdrop-filter: blur(16px); border: 1px solid rgba(255, 255, 255, 0.08); }
        .light .glass-panel { background: rgba(255, 255, 255, 0.85); backdrop-filter: blur(16px); border: 1px solid rgba(0, 0, 0, 0.1); color: #0f172a; box-shadow: 0 10px 25px -5px rgba(0, 0, 0, 0.05); }

        .custom-card { transition: background-color 0.3s ease, border-color 0.3s ease; }
        .dark .custom-card { background: rgba(15, 23, 42, 0.4); border: 1px solid rgba(255, 255, 255, 0.05); }
        .light .custom-card { background: rgba(241, 245, 249, 0.9); border: 1px solid rgba(203, 213, 225, 0.8); }

        .custom-scrollbar::-webkit-scrollbar { width: 4px; }
        .custom-scrollbar::-webkit-scrollbar-thumb { background: rgba(148, 163, 184, 0.3); border-radius: 4px; }

        input[type=range] { -webkit-appearance: none; width: 100%; background: rgba(148, 163, 184, 0.2); border-radius: 4px; height: 6px; }
        input[type=range]::-webkit-slider-thumb { -webkit-appearance: none; height: 16px; width: 16px; border-radius: 50%; background: #3b82f6; cursor: pointer; border: 2px solid #ffffff; box-shadow: 0 2px 4px rgba(0,0,0,0.2); }
    </style>
</head>
<body class="select-none">

    <div id="canvas-container" class="w-full h-screen absolute inset-0"></div>

    <header class="absolute top-4 left-4 right-4 flex items-center justify-between pointer-events-none z-20">
        <div class="glass-panel px-4 py-3 rounded-xl flex items-center gap-3 pointer-events-auto border-l-4 border-l-blue-500 shadow-2xl">
            <div class="p-2 bg-blue-500/20 text-blue-400 rounded-lg">
                <i data-lucide="bot" class="w-6 h-6"></i>
            </div>
            <div>
                <h1 class="text-sm font-bold tracking-wide uppercase flex items-center gap-2">
                    Multi-Robot Kinematics Engine
                    <span class="text-[10px] bg-emerald-500/20 text-emerald-500 dark:text-emerald-400 px-2 py-0.5 rounded-full border border-emerald-500/30">Python REST Sync</span>
                </h1>
                <p class="text-xs text-slate-500 dark:text-slate-400">Global World Frame (X Right/Left, Y Elevation, Z Depth)</p>
            </div>
        </div>

        <div class="flex items-center gap-3 pointer-events-auto">
            <button id="btn-theme-toggle" onclick="toggleTheme()" class="glass-panel px-3.5 py-2 rounded-xl flex items-center gap-2 shadow-2xl hover:scale-105 active:scale-95 transition-transform cursor-pointer">
                <span id="theme-icon-wrap"><i data-lucide="sun" class="w-4 h-4 text-amber-500"></i></span>
                <span id="theme-text" class="text-xs font-bold">Light Mode</span>
            </button>

            <div class="glass-panel px-4 py-2 rounded-xl flex items-center gap-4 shadow-2xl">
                <div class="flex items-center gap-2">
                    <i data-lucide="cpu" class="w-4 h-4 text-purple-500 dark:text-purple-400"></i>
                    <span class="text-xs font-semibold">Robot:</span>
                </div>
                <select id="select-robot-type" onchange="onRobotTypeChange(this.value)" class="bg-slate-100 dark:bg-slate-900 text-xs font-bold text-blue-600 dark:text-blue-400 border border-blue-500/40 rounded-lg px-3 py-1.5 focus:outline-none cursor-pointer">
                    <option value="articulated">🤖 6-DOF Articulated Industrial Arm</option>
                    <option value="scara" selected>⚡ 4-DOF SCARA Assembly Robot</option>
                </select>
                <div class="text-xs text-slate-500 dark:text-slate-400 border-l border-slate-300 dark:border-slate-700/60 pl-4">
                    Latency: <span id="hud-latency" class="font-mono text-blue-500 dark:text-blue-400 font-bold">-- ms</span>
                </div>
                <div class="text-xs text-slate-500 dark:text-slate-400 border-l border-slate-300 dark:border-slate-700/60 pl-4">
                    IK Error: <span id="hud-error" class="font-mono text-emerald-500 dark:text-emerald-400 font-bold">0.00 mm</span>
                </div>
            </div>
        </div>
    </header>

    <div class="absolute top-20 left-4 bottom-4 w-96 glass-panel rounded-2xl flex flex-col p-4 pointer-events-auto shadow-2xl z-10 custom-scrollbar overflow-y-auto">
        <div class="grid grid-cols-2 gap-1 p-1 bg-slate-200/60 dark:bg-slate-900/60 rounded-xl mb-4 border border-black/5 dark:border-white/5">
            <button id="btn-mode-ik" onclick="setMode('ik')" class="py-2 text-xs font-semibold rounded-lg bg-blue-600 text-white shadow-lg transition-all flex items-center justify-center gap-2">
                <i data-lucide="target" class="w-3.5 h-3.5"></i> Python IK Mode
            </button>
            <button id="btn-mode-fk" onclick="setMode('fk')" class="py-2 text-xs font-semibold rounded-lg text-slate-500 dark:text-slate-400 hover:text-slate-900 dark:hover:text-white transition-all flex items-center justify-center gap-2">
                <i data-lucide="sliders" class="w-3.5 h-3.5"></i> Manual FK Mode
            </button>
        </div>

        <div id="panel-ik" class="space-y-4">
            <div class="flex items-center justify-between">
                <span class="text-xs font-bold uppercase tracking-wider text-blue-600 dark:text-blue-400 flex items-center gap-1.5">
                    <i data-lucide="crosshair" class="w-4 h-4"></i> Task Target (World Frame)
                </span>
                <span class="text-[10px] text-slate-500 dark:text-slate-400">Values in Meters (m)</span>
            </div>

            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-red-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-red-500"></span> World X (Right / Left)
                    </span>
                    <span id="val-target-x" class="font-mono font-bold text-slate-900 dark:text-white">+0.26 m</span>
                </div>
                <input type="range" id="slider-target-x" min="-0.60" max="0.60" step="0.01" value="0.26" oninput="updateTargetFromSliders()">
            </div>

            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-emerald-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-emerald-500"></span> World Y (Elevation / Up)
                    </span>
                    <span id="val-target-y" class="font-mono font-bold text-slate-900 dark:text-white">+0.15 m</span>
                </div>
                <input type="range" id="slider-target-y" min="0.02" max="0.70" step="0.01" value="0.15" oninput="updateTargetFromSliders()">
            </div>

            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-blue-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-blue-500"></span> World Z (Depth / Front)
                    </span>
                    <span id="val-target-z" class="font-mono font-bold text-slate-900 dark:text-white">+0.30 m</span>
                </div>
                <input type="range" id="slider-target-z" min="-0.60" max="0.60" step="0.01" value="0.30" oninput="updateTargetFromSliders()">
            </div>

            <div class="pt-2 border-t border-slate-200 dark:border-slate-800">
                <label class="text-xs font-bold uppercase tracking-wider text-slate-500 dark:text-slate-400 mb-2 block flex items-center gap-1.5">
                    <i data-lucide="route" class="w-4 h-4 text-purple-500 dark:text-purple-400"></i> Parametric Auto Trajectories
                </label>
                <div class="grid grid-cols-2 gap-2">
                    <button onclick="setAutoPath('off')" id="btn-path-off" class="py-1.5 text-xs rounded-lg bg-blue-600 text-white border border-blue-400 font-medium shadow-md transition">Off (Manual)</button>
                    <button onclick="setAutoPath('lissajous')" id="btn-path-lissajous" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">3D Lissajous</button>
                    <button onclick="setAutoPath('circle')" id="btn-path-circle" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">Orbital Circle</button>
                    <button onclick="setAutoPath('box')" id="btn-path-box" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">Pick & Place</button>
                </div>
            </div>
        </div>

        <div id="panel-fk" class="space-y-3 hidden">
            <div class="flex items-center justify-between">
                <span class="text-xs font-bold uppercase tracking-wider text-indigo-500 dark:text-indigo-400 flex items-center gap-1.5">
                    <i data-lucide="rotate-cw" class="w-4 h-4"></i> Direct Joint State (FK)
                </span>
                <span class="text-[10px] text-slate-500 dark:text-slate-400" id="fk-unit-label">Degrees & Stroke</span>
            </div>
            <div id="joint-sliders-container" class="space-y-2"></div>
        </div>

        <div class="mt-auto pt-4 border-t border-slate-200 dark:border-slate-800">
            <div class="text-xs font-bold uppercase tracking-wider text-slate-500 dark:text-slate-400 mb-2 flex items-center justify-between">
                <span id="telemetry-title">Joint Angle State</span>
                <span class="text-[10px] text-blue-500 dark:text-blue-400 font-mono" id="telemetry-labels">Q1..Q4</span>
            </div>
            <div id="joint-telemetry-grid" class="grid grid-cols-3 gap-2"></div>
        </div>
    </div>

    <!-- Status: TCP / reach / interference -->
    <div class="absolute bottom-4 right-4 w-80 glass-panel rounded-xl px-4 py-3 text-xs space-y-1.5 z-10 shadow-2xl">
        <div class="flex justify-between"><span class="text-slate-500 dark:text-slate-400">TCP (world)</span><span id="hud-tcp" class="font-mono font-bold">--</span></div>
        <div class="flex justify-between"><span class="text-slate-500 dark:text-slate-400">Target reach</span><span id="hud-reach" class="font-mono font-bold">--</span></div>
        <div class="flex justify-between"><span class="text-slate-500 dark:text-slate-400">Interference</span><span id="hud-coll" class="font-mono font-bold">--</span></div>
        <div id="hud-coll-detail" class="text-[10px] text-red-500 leading-snug"></div>
    </div>

    <pre id="selftest-output" class="hidden absolute top-24 right-4 max-w-xl max-h-[70vh] overflow-auto glass-panel rounded-xl p-3 text-[10px] z-30"></pre>

    <script>
        lucide.createIcons();

        const CFG = __ROBOT_CONFIG_JSON__;
        const URLP = new URLSearchParams(window.location.search);
        const SELFTEST = URLP.has('selftest');
        const DEG = Math.PI / 180;

        let scene, camera, renderer, controls, gridHelper, ambientLight, hemiLight, groundPlane;
        let robotBaseGroup, jointGroups = [], tcpAnchor = null, targetMarker, reachMarker, reachLine, worldTriad;
        let trailLine, trailPositions, trailCount = 0;
        const TRAIL_N = 400;
        let activeRobotType = 'scara';
        let isDarkMode = true;
        let currentMode = 'ik';
        let autoPathType = 'off';
        let autoPathTime = 0.0;
        let targetPos = { x: 0.26, y: 0.15, z: 0.30 };
        let jointValues = [0, 0, 150, 0];
        let ikDirty = true, ikInFlight = false, fkDirty = false, fkInFlight = false, poseDirty = true;

        // ------------------------------------------------------------------
        //  Part factory: every mesh carries an analytic shape + body id so the
        //  interference checker can test the real geometry that is drawn.
        // ------------------------------------------------------------------
        const COLL_TOL = 0.0015;        // overlaps smaller than 1.5 mm are ignored (touching faces)
        const SAMPLE_STEP = 0.012;      // surface sample spacing for interference tests
        let collisionParts = [], collisionPairs = [];
        const collisionMat = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xb91c1c, emissiveIntensity: 0.7, roughness: 0.4 });
        const AXIS_Z = [Math.PI / 2, 0, 0];   // rotate a Y-axis cylinder onto Z
        const AXIS_X = [0, 0, Math.PI / 2];   // rotate a Y-axis cylinder onto X
        const NO_ROT = [0, 0, 0];

        function hullShape(r1, r2, L) {
            // Tangent hull of circle r1 at (0,0) and circle r2 at (0,L) in the XY plane.
            const a = Math.asin((r1 - r2) / L);
            const s = new THREE.Shape();
            s.moveTo(r1 * Math.cos(a), r1 * Math.sin(a));
            s.lineTo(r2 * Math.cos(a), L + r2 * Math.sin(a));
            s.absarc(0, L, r2, a, Math.PI - a, false);
            s.lineTo(-r1 * Math.cos(a), r1 * Math.sin(a));
            s.absarc(0, 0, r1, Math.PI - a, 2 * Math.PI + a, false);
            return s;
        }

        function inHull2D(s, x, y, tol) {
            if (s.holes) {
                for (const h of s.holes) {
                    if (Math.hypot(x - h.x, y - h.y) <= h.r + tol) return false;
                }
            }
            const r1 = s.r1 - tol, r2 = s.r2 - tol;
            if (x * x + y * y < r1 * r1) return true;
            if (x * x + (y - s.L) * (y - s.L) < r2 * r2) return true;
            if (y < s.r1 * s.sa || y > s.L + s.r2 * s.sa) return false;
            return (s.ca * x + s.sa * y < s.r1 - tol) && (-s.ca * x + s.sa * y < s.r1 - tol);
        }

        function insideShape(s, x, y, z, tol) {
            if (s.type === 'box') {
                return Math.abs(x) < s.hx - tol && Math.abs(y) < s.hy - tol && Math.abs(z) < s.hz - tol;
            }
            if (s.type === 'cyl') {
                if (Math.abs(y) >= s.hy - tol) return false;
                const r = s.rBot + (s.rTop - s.rBot) * (y + s.hy) / (2 * s.hy);
                const rr = Math.hypot(x, z);
                if (s.rInner && rr <= s.rInner + tol) return false;
                return rr < r - tol;
            }
            if (s.type === 'hull') {
                if (Math.abs(z) >= s.hz - tol) return false;
                return inHull2D(s, x, y, tol);
            }
            return false;
        }

        function sampleShape(s) {
            const pts = [];
            const count = (len, step = SAMPLE_STEP) => Math.max(2, Math.ceil(len / step) + 1);
            const lin = (a, b, n, i) => a + (b - a) * i / (n - 1);
            if (s.type === 'box') {
                const H = [s.hx, s.hy, s.hz];
                for (let ax = 0; ax < 3; ax++) {
                    const u = (ax + 1) % 3, v = (ax + 2) % 3;
                    const nu = count(2 * H[u]), nv = count(2 * H[v]);
                    for (const sg of [-1, 1]) {
                        for (let i = 0; i < nu; i++) {
                            for (let j = 0; j < nv; j++) {
                                const p = [0, 0, 0];
                                p[ax] = sg * H[ax];
                                p[u] = lin(-H[u], H[u], nu, i);
                                p[v] = lin(-H[v], H[v], nv, j);
                                pts.push(p[0], p[1], p[2]);
                            }
                        }
                    }
                }
            } else if (s.type === 'cyl') {
                const ring = (y, r) => {
                    if (r <= 1e-6) { pts.push(0, y, 0); return; }
                    const na = Math.max(10, Math.ceil(2 * Math.PI * r / SAMPLE_STEP));
                    for (let k = 0; k < na; k++) {
                        const t = 2 * Math.PI * k / na;
                        pts.push(r * Math.cos(t), y, r * Math.sin(t));
                    }
                };
                const ny = count(2 * s.hy);
                for (let i = 0; i < ny; i++) {
                    const y = lin(-s.hy, s.hy, ny, i);
                    const r = s.rBot + (s.rTop - s.rBot) * (y + s.hy) / (2 * s.hy);
                    ring(y, r);
                    if (s.rInner) ring(y, s.rInner);
                }
                for (const [y, r] of [[-s.hy, s.rBot], [s.hy, s.rTop]]) {
                    const r0 = s.rInner || 0;
                    for (const f of [0, 0.33, 0.66]) ring(y, r0 + (r - r0) * f);
                }
            } else if (s.type === 'hull') {
                const nz = count(2 * s.hz);
                for (let i = 0; i < nz; i++) {
                    const z = lin(-s.hz, s.hz, nz, i);
                    for (const p of s.outline) pts.push(p.x, p.y, z);
                }
                const rmax = Math.max(s.r1, s.r2), capStep = 0.02;
                for (let x = -rmax; x <= rmax; x += capStep) {
                    for (let y = -s.r1; y <= s.L + s.r2; y += capStep) {
                        if (inHull2D(s, x, y, 0)) pts.push(x, y, -s.hz, x, y, s.hz);
                    }
                }
                if (s.holes) {
                    for (const h of s.holes) {
                        const na = Math.max(10, Math.ceil(2 * Math.PI * h.r / SAMPLE_STEP));
                        for (let i = 0; i < nz; i++) {
                            const z = lin(-s.hz, s.hz, nz, i);
                            for (let k = 0; k < na; k++) {
                                const t = 2 * Math.PI * k / na;
                                pts.push(h.x + h.r * Math.cos(t), h.y + h.r * Math.sin(t), z);
                            }
                        }
                    }
                }
            }
            return new Float32Array(pts);
        }

        function placeMesh(mesh, parent, body, name, shape, pos, rot, opts = {}) {
            mesh.position.set(pos[0], pos[1], pos[2]);
            mesh.rotation.set(rot[0], rot[1], rot[2]);
            mesh.castShadow = true;
            mesh.receiveShadow = true;
            mesh.name = name;
            mesh.userData = { body, shape, baseMat: mesh.material, noCollide: !!opts.noCollide };
            if (!opts.noCollide) {
                shape.samples = sampleShape(shape);
                mesh.geometry.computeBoundingSphere();
            }
            parent.add(mesh);
            return mesh;
        }

        function addBox(parent, body, name, mat, w, h, d, pos = [0, 0, 0], rot = NO_ROT, opts = {}) {
            const shape = { type: 'box', hx: w / 2, hy: h / 2, hz: d / 2 };
            return placeMesh(new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat), parent, body, name, shape, pos, rot, opts);
        }

        function addCyl(parent, body, name, mat, rTop, rBot, h, pos = [0, 0, 0], rot = NO_ROT, opts = {}) {
            const shape = { type: 'cyl', rTop, rBot, hy: h / 2, rInner: opts.rInner || 0 };
            const geo = new THREE.CylinderGeometry(rTop, rBot, h, opts.segments || 40);
            return placeMesh(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
        }

        function addHull(parent, body, name, mat, r1, r2, L, thick, pos = [0, 0, 0], rot = NO_ROT, opts = {}) {
            // Rounded, tapered link plate: outline in local XY (along +Y), extruded along Z.
            const bevel = Math.min(0.004, thick * 0.2);
            const outline2d = hullShape(r1 - bevel, r2 - bevel, L);
            (opts.holes || []).forEach(h => {
                const hole = new THREE.Path();
                hole.absarc(h.x, h.y, h.r + bevel, 0, 2 * Math.PI, true);
                outline2d.holes.push(hole);
            });
            const depth = thick - 2 * bevel;
            const geo = new THREE.ExtrudeGeometry(outline2d, {
                depth, bevelEnabled: true, bevelThickness: bevel, bevelSize: bevel, bevelSegments: 2, curveSegments: 24,
            });
            geo.translate(0, 0, -depth / 2);
            const a = Math.asin((r1 - r2) / L);
            const shape = {
                type: 'hull', r1, r2, L, hz: thick / 2, ca: Math.cos(a), sa: Math.sin(a),
                holes: opts.holes || null, outline: hullShape(r1, r2, L).getPoints(12),
            };
            return placeMesh(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
        }

        function newJointGroup(parent, pos = [0, 0, 0]) {
            const g = new THREE.Group();
            g.position.set(pos[0], pos[1], pos[2]);
            parent.add(g);
            jointGroups.push(g);
            return g;
        }

        function addTcpAnchor(parent, y) {
            tcpAnchor = new THREE.Object3D();
            tcpAnchor.position.set(0, y, 0);
            parent.add(tcpAnchor);
            const dot = new THREE.Mesh(
                new THREE.SphereGeometry(0.006, 16, 12),
                new THREE.MeshBasicMaterial({ color: 0x22d3ee })
            );
            tcpAnchor.add(dot);
        }

        // ------------------------------------------------------------------
        //  Scene
        // ------------------------------------------------------------------
        function init3D() {
            const container = document.getElementById('canvas-container');
            scene = new THREE.Scene();

            camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.05, 100);
            camera.position.set(1.55, 1.15, 1.75);

            try {
                renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: SELFTEST });
                renderer.setSize(window.innerWidth, window.innerHeight);
                renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
                renderer.shadowMap.enabled = true;
                renderer.shadowMap.type = THREE.PCFSoftShadowMap;
                renderer.outputEncoding = THREE.sRGBEncoding;
                container.appendChild(renderer.domElement);
                controls = new THREE.OrbitControls(camera, renderer.domElement);
                controls.enableDamping = true;
                controls.dampingFactor = 0.05;
                controls.target.set(0, 0.32, 0.1);
            } catch (err) {
                console.warn('WebGL unavailable, running without rendering:', err);
                renderer = null;
            }
            camera.lookAt(0, 0.32, 0.1);

            ambientLight = new THREE.AmbientLight(0xffffff, 0.35);
            scene.add(ambientLight);
            hemiLight = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.55);
            scene.add(hemiLight);

            const dirLight = new THREE.DirectionalLight(0xffffff, 1.1);
            dirLight.position.set(2.5, 4.5, 2.0);
            dirLight.castShadow = true;
            dirLight.shadow.mapSize.set(2048, 2048);
            dirLight.shadow.camera.left = -1.2;
            dirLight.shadow.camera.right = 1.2;
            dirLight.shadow.camera.top = 1.2;
            dirLight.shadow.camera.bottom = -1.2;
            dirLight.shadow.camera.near = 0.5;
            dirLight.shadow.camera.far = 10;
            dirLight.shadow.bias = -0.0004;
            scene.add(dirLight);

            const bluePoint = new THREE.PointLight(0x3b82f6, 0.8, 5);
            bluePoint.position.set(-2, 2, -1);
            scene.add(bluePoint);

            groundPlane = new THREE.Mesh(new THREE.PlaneGeometry(10, 10), new THREE.ShadowMaterial({ opacity: 0.25 }));
            groundPlane.rotation.x = -Math.PI / 2;
            groundPlane.position.y = -0.0005;
            groundPlane.receiveShadow = true;
            scene.add(groundPlane);

            worldTriad = createFrameTriad(0.3);
            scene.add(worldTriad);

            targetMarker = createTargetMarker();
            scene.add(targetMarker);

            reachMarker = new THREE.Mesh(
                new THREE.SphereGeometry(0.012, 16, 12),
                new THREE.MeshBasicMaterial({ color: 0xf59e0b })
            );
            reachMarker.visible = false;
            scene.add(reachMarker);
            const lineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
            reachLine = new THREE.Line(lineGeo, new THREE.LineDashedMaterial({ color: 0xf59e0b, dashSize: 0.015, gapSize: 0.01 }));
            reachLine.visible = false;
            scene.add(reachLine);

            trailPositions = new Float32Array(TRAIL_N * 3);
            const trailGeo = new THREE.BufferGeometry();
            trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
            trailGeo.setDrawRange(0, 0);
            trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xa855f7, transparent: true, opacity: 0.85 }));
            trailLine.frustumCulled = false;
            scene.add(trailLine);

            applyTheme3D();
            rebuildActiveRobotMesh();

            window.addEventListener('resize', onWindowResize);
        }

        function createFrameTriad(scale = 0.2) {
            const group = new THREE.Group();
            const specs = [
                [0xef4444, [0, 0, -Math.PI / 2], [scale / 2, 0, 0]],
                [0x10b981, [0, 0, 0], [0, scale / 2, 0]],
                [0x3b82f6, [Math.PI / 2, 0, 0], [0, 0, scale / 2]],
            ];
            for (const [color, rot, pos] of specs) {
                const m = new THREE.Mesh(
                    new THREE.CylinderGeometry(0.006 * scale, 0.006 * scale, scale),
                    new THREE.MeshBasicMaterial({ color })
                );
                m.rotation.set(rot[0], rot[1], rot[2]);
                m.position.set(pos[0], pos[1], pos[2]);
                group.add(m);
            }
            return group;
        }

        function createTargetMarker() {
            const group = new THREE.Group();
            const sphereMat = new THREE.MeshStandardMaterial({ color: 0x22c55e, emissive: 0x22c55e, emissiveIntensity: 0.6, wireframe: true });
            const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.03, 16, 12), sphereMat);
            group.add(sphere);
            group.userData.sphereMat = sphereMat;
            group.add(createFrameTriad(0.15));
            return group;
        }

        function setTargetMarkerColor(hex) {
            const m = targetMarker.userData.sphereMat;
            m.color.setHex(hex);
            m.emissive.setHex(hex);
        }

        function applyTheme3D() {
            const bgColor = isDarkMode ? 0x07090e : 0xf8fafc;
            scene.fog = new THREE.FogExp2(bgColor, isDarkMode ? 0.18 : 0.12);
            if (renderer) renderer.setClearColor(bgColor, 1);
            ambientLight.intensity = isDarkMode ? 0.35 : 0.6;
            groundPlane.material.opacity = isDarkMode ? 0.35 : 0.18;

            if (gridHelper) scene.remove(gridHelper);
            gridHelper = new THREE.GridHelper(10, 100, isDarkMode ? 0x3b82f6 : 0x2563eb, isDarkMode ? 0x1e293b : 0xcbd5e1);
            gridHelper.position.y = 0;
            scene.add(gridHelper);
        }

        function toggleTheme() {
            isDarkMode = !isDarkMode;
            const html = document.documentElement;
            html.classList.toggle('dark', isDarkMode);
            html.classList.toggle('light', !isDarkMode);
            document.getElementById('theme-icon-wrap').innerHTML = isDarkMode
                ? '<i data-lucide="sun" class="w-4 h-4 text-amber-500"></i>'
                : '<i data-lucide="moon" class="w-4 h-4 text-indigo-600"></i>';
            document.getElementById('theme-text').innerText = isDarkMode ? 'Light Mode' : 'Dark Mode';
            lucide.createIcons();
            applyTheme3D();
        }

        function disposeGroup(group) {
            group.traverse(o => {
                if (o.geometry) o.geometry.dispose();
            });
        }

        function rebuildActiveRobotMesh(sync = true) {
            if (robotBaseGroup) {
                scene.remove(robotBaseGroup);
                disposeGroup(robotBaseGroup);
            }
            robotBaseGroup = new THREE.Group();
            scene.add(robotBaseGroup);
            jointGroups = [];
            tcpAnchor = null;

            if (activeRobotType === 'articulated') {
                build6DOFArmMesh();
            } else {
                buildSCARAMesh();
            }
            rebuildCollisionSet();

            const cfg = CFG[activeRobotType];
            jointValues = [...cfg.home];
            configureTargetSliders();
            buildFkSliders();
            updateRobot3DMesh();
            updateTelemetryUI();
            clearTrail();
            if (sync) {
                if (currentMode === 'ik') ikDirty = true;
                else fkDirty = true;
            }
        }

        // ------------------------------------------------------------------
        //  6-DOF articulated arm (all lengths from CFG.articulated)
        // ------------------------------------------------------------------
        function build6DOFArmMesh() {
            const G = CFG.articulated;
            const LB = G.L_base, LU = G.L_boom, LF = G.L_forearm, LT = G.L_tool;

            const orange = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.35, metalness: 0.35 });
            const graphite = new THREE.MeshStandardMaterial({ color: 0x1f2937, roughness: 0.45, metalness: 0.6 });
            const steel = new THREE.MeshStandardMaterial({ color: 0x9ca3af, roughness: 0.25, metalness: 0.9 });
            const chrome = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.1, metalness: 0.95 });

            const base = robotBaseGroup;

            // --- Static base: floor flange, low pedestal, anchor bolts (0 .. 0.06 m).
            // Kept low so the upper-arm plates clear the turntable at Q2 = +110 deg.
            const pedTop = 0.06, turnTop = 0.09;
            addCyl(base, 'base', 'floor flange', graphite, 0.20, 0.20, 0.02, [0, 0.01, 0]);
            addCyl(base, 'base', 'pedestal', graphite, 0.15, 0.17, pedTop - 0.02, [0, (pedTop + 0.02) / 2, 0]);
            for (let k = 0; k < 8; k++) {
                const t = (k + 0.5) * Math.PI / 4;
                addCyl(base, 'base', 'anchor bolt', steel, 0.009, 0.009, 0.012, [0.185 * Math.cos(t), 0.026, 0.185 * Math.sin(t)], NO_ROT, { segments: 6 });
            }

            // --- J1 turntable + shoulder yoke (frame origin on the shoulder axis)
            const j1 = newJointGroup(base, [0, LB, 0]);
            addCyl(j1, 'j1', 'turntable', orange, 0.14, 0.14, turnTop - pedTop, [0, (turnTop + pedTop) / 2 - LB, 0]);
            const yokeZ = 0.085, yokeT = 0.025, yokeH = LB - turnTop;
            for (const s of [-1, 1]) {
                addBox(j1, 'j1', 'shoulder yoke upright', orange, 0.10, yokeH, yokeT, [0, -yokeH / 2, s * yokeZ]);
                addCyl(j1, 'j1', 'shoulder yoke boss', orange, 0.05, 0.05, yokeT, [0, 0, s * yokeZ], AXIS_Z);
            }
            const motorZ0 = yokeZ + yokeT / 2;
            addCyl(j1, 'j1', 'J2 motor', graphite, 0.045, 0.045, 0.07, [0, 0, motorZ0 + 0.035], AXIS_Z);
            addCyl(j1, 'j1', 'J2 motor cap', steel, 0.03, 0.03, 0.01, [0, 0, motorZ0 + 0.075], AXIS_Z);
            addCyl(j1, 'j1', 'J2 gearbox cover', graphite, 0.05, 0.05, 0.02, [0, 0, -(motorZ0 + 0.01)], AXIS_Z);

            // --- J2 upper arm: twin side plates so the forearm can fold between them
            const j2 = newJointGroup(j1);
            const plateZ = 0.055, plateT = 0.025;          // plates occupy |z| 0.0425 .. 0.0675
            addCyl(j2, 'j2', 'shoulder hub', graphite, 0.055, 0.055, 2 * (plateZ + plateT / 2), [0, 0, 0], AXIS_Z);
            addCyl(j2, 'j2', 'shoulder pin', steel, 0.018, 0.018, 0.22, [0, 0, 0], AXIS_Z, { noCollide: true });
            for (const s of [-1, 1]) {
                addHull(j2, 'j2', 'upper arm plate', orange, 0.06, 0.05, LU, plateT, [0, 0, s * plateZ]);
            }
            const tunnel = plateZ - plateT / 2;            // 0.0425 clear half-width between plates
            addBox(j2, 'j2', 'upper arm brace', orange, 0.06, 0.12, 2 * tunnel, [0, 0.17, 0]);
            addCyl(j2, 'j2', 'elbow pin', steel, 0.014, 0.014, 2 * (plateZ + plateT / 2) + 0.01, [0, LU, 0], AXIS_Z, { noCollide: true });
            const m3z = plateZ + plateT / 2;
            addCyl(j2, 'j2', 'J3 motor', graphite, 0.04, 0.04, 0.06, [0, LU, m3z + 0.03], AXIS_Z);
            addCyl(j2, 'j2', 'J3 motor cap', steel, 0.026, 0.026, 0.01, [0, LU, m3z + 0.065], AXIS_Z);

            // --- J3 elbow housing (non-rolling part of the forearm)
            const j3 = newJointGroup(j2, [0, LU, 0]);
            const foreHalf = 0.0375;                       // stays inside the 0.0425 tunnel
            addCyl(j3, 'j3', 'elbow hub', graphite, 0.05, 0.05, 2 * foreHalf, [0, 0, 0], AXIS_Z);
            addHull(j3, 'j3', 'forearm housing', orange, 0.04, 0.042, 0.14, 2 * foreHalf - 0.005, [0, -0.08, 0]);
            addCyl(j3, 'j3', 'J4 roll bearing', graphite, 0.038, 0.038, 0.04, [0, 0.08, 0]);

            // --- J4 forearm roll: tube + wrist fork
            const j4 = newJointGroup(j3);
            addCyl(j4, 'j4', 'roll collar', graphite, 0.038, 0.038, 0.02, [0, 0.115, 0]);
            const forkY0 = LF - 0.065;
            addCyl(j4, 'j4', 'forearm tube', orange, 0.03, 0.034, forkY0 - 0.125, [0, (0.125 + forkY0) / 2, 0]);
            addBox(j4, 'j4', 'wrist fork block', orange, 0.064, 0.02, 0.088, [0, forkY0 + 0.01, 0]);
            for (const s of [-1, 1]) {
                addHull(j4, 'j4', 'wrist fork plate', orange, 0.032, 0.032, LF - (forkY0 + 0.015), 0.014, [0, forkY0 + 0.015, s * 0.037]);
            }

            // --- J5 wrist pitch body (sits in the fork with 2 mm running gap)
            const j5 = newJointGroup(j4, [0, LF, 0]);
            addCyl(j5, 'j5', 'wrist hub', graphite, 0.028, 0.028, 0.056, [0, 0, 0], AXIS_Z);
            addCyl(j5, 'j5', 'wrist pin', steel, 0.009, 0.009, 0.095, [0, 0, 0], AXIS_Z, { noCollide: true });
            addCyl(j5, 'j5', 'wrist nose', graphite, 0.026, 0.028, 0.045, [0, 0.0225, 0]);

            // --- J6 tool roll: flange + parallel gripper, fingertips end exactly on the TCP
            const j6 = newJointGroup(j5);
            addCyl(j6, 'j6', 'tool flange', chrome, 0.03, 0.03, 0.008, [0, 0.049, 0]);
            addBox(j6, 'j6', 'gripper body', graphite, 0.07, 0.03, 0.035, [0, 0.068, 0]);
            const fingerLen = LT - 0.083;
            for (const s of [-1, 1]) {
                addBox(j6, 'j6', 'gripper finger', steel, 0.012, fingerLen, 0.022, [s * 0.017, 0.083 + fingerLen / 2, 0]);
            }
            addTcpAnchor(j6, LT);
        }

        // ------------------------------------------------------------------
        //  SCARA (all heights/lengths from CFG.scara)
        // ------------------------------------------------------------------
        function buildSCARAMesh() {
            const G = CFG.scara;
            const bodyMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.3, metalness: 0.45 });
            const coverMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.35, metalness: 0.2 });
            const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45, metalness: 0.7 });
            const chromeMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.08, metalness: 0.95 });
            const goldMat = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.3, metalness: 0.6 });
            const rubberMat = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.9, metalness: 0.0 });
            const VERT = [Math.PI / 2, 0, 0];   // hull outline along +Z, extruded vertically

            const base = robotBaseGroup;
            const l1Bot = G.link1_y - G.link1_t / 2, l1Top = G.link1_y + G.link1_t / 2;
            const l2Bot = G.link2_y - G.link2_t / 2, l2Top = G.link2_y + G.link2_t / 2;

            // --- Static base column + rear cable duct
            addCyl(base, 'base', 'base flange', darkMat, 0.17, 0.17, 0.02, [0, 0.01, 0]);
            addCyl(base, 'base', 'column', bodyMat, 0.10, 0.115, G.column_top - 0.02, [0, 0.02 + (G.column_top - 0.02) / 2, 0]);
            addBox(base, 'base', 'cable duct', darkMat, 0.10, 0.24, 0.05, [0, 0.14, -0.135]);
            addBox(base, 'base', 'connector panel', coverMat, 0.07, 0.06, 0.006, [0, 0.07, -0.163]);

            // --- J1: link 1 (lower arm)
            const j1 = newJointGroup(base);
            addHull(j1, 'j1', 'link 1', bodyMat, 0.09, 0.07, G.L1, G.link1_t, [0, G.link1_y, 0], VERT);
            addCyl(j1, 'j1', 'shoulder cap', coverMat, 0.06, 0.06, 0.008, [0, l1Top + 0.004, 0]);
            addCyl(j1, 'j1', 'J2 motor', darkMat, 0.045, 0.045, 0.06, [0, l1Bot - 0.03, G.L1]);

            // --- J2: link 2 (upper arm), stacked above link 1 with a bearing gap
            const j2 = newJointGroup(j1, [0, 0, G.L1]);
            addCyl(j2, 'j2', 'elbow bearing', darkMat, 0.06, 0.06, l2Bot - (l1Top + 0.002), [0, (l2Bot + l1Top + 0.002) / 2, 0]);
            const quillHole = [{ x: 0, y: G.L2, r: 0.02 }];
            addHull(j2, 'j2', 'link 2', bodyMat, 0.07, 0.055, G.L2, G.link2_t, [0, G.link2_y, 0], VERT, { holes: quillHole });
            addHull(j2, 'j2', 'link 2 cover', coverMat, 0.06, 0.045, G.L2 - 0.07, 0.006, [0, l2Top + 0.003, 0], VERT);
            addCyl(j2, 'j2', 'spline nut housing', darkMat, 0.042, 0.042, G.nut_top - G.nut_bottom, [0, (G.nut_top + G.nut_bottom) / 2, G.L2], NO_ROT, { rInner: 0.018 });
            addBox(j2, 'j2', 'J3/J4 motor pack', darkMat, 0.06, 0.05, 0.08, [0, l2Top + 0.025, G.L2 - 0.12]);

            // --- J3: vertical spline shaft (moves with the stroke)
            const j3 = newJointGroup(j2, [0, G.flange_y0, G.L2]);
            addCyl(j3, 'j3', 'spline shaft', chromeMat, 0.016, 0.016, G.shaft_len, [0, G.shaft_len / 2, 0]);
            addCyl(j3, 'j3', 'shaft stopper', darkMat, 0.022, 0.022, 0.015, [0, G.shaft_len - 0.0075, 0]);

            // --- J4: tool roll - flange, tool body, suction cup ending on the TCP
            const j4 = newJointGroup(j3);
            const T = G.tool_len;
            addCyl(j4, 'j4', 'tool flange', chromeMat, 0.03, 0.03, 0.01, [0, -0.005, 0]);
            addCyl(j4, 'j4', 'tool body', darkMat, 0.022, 0.022, 0.05, [0, -0.035, 0]);
            addBox(j4, 'j4', 'tool roll index', goldMat, 0.012, 0.03, 0.006, [0.026, -0.035, 0]);
            addCyl(j4, 'j4', 'vacuum stem', chromeMat, 0.008, 0.008, T - 0.07, [0, -(0.06 + (T - 0.07) / 2), 0]);
            addCyl(j4, 'j4', 'suction cup', rubberMat, 0.012, 0.03, 0.03, [0, -(T - 0.015), 0]);
            addTcpAnchor(j4, -T);
        }

        function updateRobot3DMesh() {
            if (activeRobotType === 'articulated' && jointGroups.length === 6) {
                const q = jointValues.map(deg => deg * DEG);
                jointGroups[0].rotation.y = q[0];
                jointGroups[1].rotation.z = q[1];
                jointGroups[2].rotation.z = q[2];
                jointGroups[3].rotation.y = q[3];
                jointGroups[4].rotation.z = q[4];
                jointGroups[5].rotation.y = q[5];
            } else if (activeRobotType === 'scara' && jointGroups.length === 4) {
                jointGroups[0].rotation.y = jointValues[0] * DEG;
                jointGroups[1].rotation.y = jointValues[1] * DEG;
                jointGroups[2].position.y = CFG.scara.flange_y0 - jointValues[2] / 1000.0;
                jointGroups[3].rotation.y = jointValues[3] * DEG;
            }
            poseDirty = true;
        }

        // ------------------------------------------------------------------
        //  Interference checking on the drawn meshes
        // ------------------------------------------------------------------
        function rebuildCollisionSet() {
            collisionParts = [];
            robotBaseGroup.traverse(o => {
                if (o.isMesh && o.userData.shape && !o.userData.noCollide) {
                    o.userData.wc = new THREE.Vector3();
                    collisionParts.push(o);
                }
            });
            collisionPairs = [];
            for (let i = 0; i < collisionParts.length; i++) {
                for (let j = i + 1; j < collisionParts.length; j++) {
                    if (collisionParts[i].userData.body !== collisionParts[j].userData.body) {
                        collisionPairs.push([collisionParts[i], collisionParts[j]]);
                    }
                }
            }
        }

        const _inv = new THREE.Matrix4(), _rel = new THREE.Matrix4();

        function partHitsPart(A, B) {
            _inv.copy(B.matrixWorld).invert();
            _rel.multiplyMatrices(_inv, A.matrixWorld);
            const e = _rel.elements, pts = A.userData.shape.samples, sB = B.userData.shape;
            for (let i = 0; i < pts.length; i += 3) {
                const x = pts[i], y = pts[i + 1], z = pts[i + 2];
                const lx = e[0] * x + e[4] * y + e[8] * z + e[12];
                const ly = e[1] * x + e[5] * y + e[9] * z + e[13];
                const lz = e[2] * x + e[6] * y + e[10] * z + e[14];
                if (insideShape(sB, lx, ly, lz, COLL_TOL)) return true;
            }
            return false;
        }

        function partBelowFloor(P) {
            const e = P.matrixWorld.elements, pts = P.userData.shape.samples;
            for (let i = 0; i < pts.length; i += 3) {
                const y = e[1] * pts[i] + e[5] * pts[i + 1] + e[9] * pts[i + 2] + e[13];
                if (y < -COLL_TOL) return true;
            }
            return false;
        }

        function checkInterference() {
            robotBaseGroup.updateMatrixWorld(true);
            for (const P of collisionParts) {
                P.userData.wc.copy(P.geometry.boundingSphere.center).applyMatrix4(P.matrixWorld);
            }
            const hits = [], hitParts = new Set();
            for (const [A, B] of collisionPairs) {
                const ra = A.geometry.boundingSphere.radius, rb = B.geometry.boundingSphere.radius;
                if (A.userData.wc.distanceTo(B.userData.wc) > ra + rb) continue;
                if (partHitsPart(A, B) || partHitsPart(B, A)) {
                    hits.push({ a: A.name, b: B.name, bodies: `${A.userData.body}/${B.userData.body}` });
                    hitParts.add(A);
                    hitParts.add(B);
                }
            }
            for (const P of collisionParts) {
                if (P.userData.body === 'base') continue;
                if (P.userData.wc.y - P.geometry.boundingSphere.radius > 0) continue;
                if (partBelowFloor(P)) {
                    hits.push({ a: P.name, b: 'floor', bodies: `${P.userData.body}/floor` });
                    hitParts.add(P);
                }
            }
            return { hits, hitParts };
        }

        function showInterference(result) {
            for (const P of collisionParts) {
                P.material = result.hitParts.has(P) ? collisionMat : P.userData.baseMat;
            }
            const el = document.getElementById('hud-coll');
            const detail = document.getElementById('hud-coll-detail');
            if (result.hits.length === 0) {
                el.innerText = 'Clear';
                el.className = 'font-mono font-bold text-emerald-500';
                detail.innerText = '';
            } else {
                el.innerText = `${result.hits.length} contact${result.hits.length > 1 ? 's' : ''}`;
                el.className = 'font-mono font-bold text-red-500';
                const names = [...new Set(result.hits.map(h => `${h.a} ↔ ${h.b}`))];
                detail.innerText = names.slice(0, 4).join('\n');
            }
        }

        // ------------------------------------------------------------------
        //  UI
        // ------------------------------------------------------------------
        function buildFkSliders() {
            const container = document.getElementById('joint-sliders-container');
            container.innerHTML = '';
            CFG[activeRobotType].joints.forEach((lim, idx) => {
                const div = document.createElement('div');
                div.className = 'custom-card p-2.5 rounded-xl';
                div.innerHTML = `
                    <div class="flex justify-between text-xs mb-1">
                        <span class="font-semibold text-slate-700 dark:text-slate-300">${lim.name}</span>
                        <span id="val-q${idx + 1}" class="font-mono font-bold text-indigo-600 dark:text-indigo-400">0.0${lim.unit}</span>
                    </div>
                    <input type="range" id="slider-q${idx + 1}" min="${lim.min}" max="${lim.max}" step="1" value="${jointValues[idx]}" oninput="onFkSliderChange(${idx})">
                `;
                container.appendChild(div);
            });
        }

        function fmtJoint(val, unit) {
            return `${val >= 0 && unit !== 'mm' ? '+' : ''}${val.toFixed(1)}${unit}`;
        }

        function updateTelemetryUI() {
            const grid = document.getElementById('joint-telemetry-grid');
            grid.innerHTML = '';
            const joints = CFG[activeRobotType].joints;
            document.getElementById('telemetry-labels').innerText = `Q1..Q${joints.length}`;
            jointValues.forEach((val, idx) => {
                const box = document.createElement('div');
                box.className = 'custom-card p-2 rounded-lg text-center';
                box.innerHTML = `
                    <div class="text-[10px] font-bold text-slate-500 dark:text-slate-400">Q${idx + 1}</div>
                    <div class="text-xs font-mono font-bold text-blue-600 dark:text-blue-400">${fmtJoint(val, joints[idx].unit)}</div>
                `;
                grid.appendChild(box);
                const txt = document.getElementById(`val-q${idx + 1}`);
                if (txt) txt.innerText = fmtJoint(val, joints[idx].unit);
                const slider = document.getElementById(`slider-q${idx + 1}`);
                if (slider && currentMode !== 'fk') slider.value = val;
            });
        }

        function fmtM(v) {
            return `${v >= 0 ? '+' : ''}${v.toFixed(2)} m`;
        }

        function refreshTargetUI() {
            for (const ax of ['x', 'y', 'z']) {
                document.getElementById(`slider-target-${ax}`).value = targetPos[ax];
                document.getElementById(`val-target-${ax}`).innerText = fmtM(targetPos[ax]);
            }
            targetMarker.position.set(targetPos.x, targetPos.y, targetPos.z);
        }

        function configureTargetSliders() {
            const ws = CFG[activeRobotType].workspace;
            const dt = CFG[activeRobotType].default_target;
            for (const ax of ['x', 'y', 'z']) {
                const s = document.getElementById(`slider-target-${ax}`);
                s.min = ws[ax][0];
                s.max = ws[ax][1];
            }
            targetPos = { x: dt[0], y: dt[1], z: dt[2] };
            refreshTargetUI();
        }

        async function postJSON(url, payload) {
            const resp = await fetch(url, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(payload),
            });
            if (!resp.ok) throw new Error(`${url} -> HTTP ${resp.status}`);
            return resp.json();
        }

        function showSolverStatus(data) {
            const p = data.ee_pos;
            document.getElementById('hud-tcp').innerText = `${p.x.toFixed(3)}, ${p.y.toFixed(3)}, ${p.z.toFixed(3)}`;
            document.getElementById('hud-error').innerText = `${data.error_mm.toFixed(2)} mm`;
            const reach = document.getElementById('hud-reach');
            const tp = data.target_pos;
            if (currentMode === 'ik' && data.clamped) {
                reach.innerText = `Limited (${data.offset_mm} mm)`;
                reach.className = 'font-mono font-bold text-amber-500';
                setTargetMarkerColor(0xf59e0b);
                reachMarker.position.set(tp.x, tp.y, tp.z);
                reachLine.geometry.setFromPoints([targetMarker.position.clone(), reachMarker.position.clone()]);
                reachLine.computeLineDistances();
                reachMarker.visible = reachLine.visible = true;
            } else {
                reach.innerText = currentMode === 'ik' ? 'Reachable' : 'FK (manual)';
                reach.className = 'font-mono font-bold text-emerald-500';
                setTargetMarkerColor(data.error_mm > 1.0 ? 0xef4444 : 0x22c55e);
                reachMarker.visible = reachLine.visible = false;
            }
        }

        async function syncPythonIK() {
            ikDirty = false;
            ikInFlight = true;
            const robot = activeRobotType;
            const t0 = performance.now();
            try {
                const data = await postJSON('/api/ik', { robot_type: robot, ...targetPos });
                if (robot !== activeRobotType || currentMode !== 'ik') return;
                document.getElementById('hud-latency').innerText = `${(performance.now() - t0).toFixed(1)} ms`;
                jointValues = data.q_ui.slice();
                updateRobot3DMesh();
                updateTelemetryUI();
                showSolverStatus(data);
                if (autoPathType !== 'off') pushTrail(data.ee_pos);
            } catch (err) {
                console.error('Python API Error:', err);
            } finally {
                ikInFlight = false;
            }
        }

        async function syncPythonFK() {
            fkDirty = false;
            fkInFlight = true;
            const robot = activeRobotType;
            try {
                const data = await postJSON('/api/fk', { robot_type: robot, q: jointValues });
                if (robot !== activeRobotType) return;
                showSolverStatus(data);
            } catch (err) {
                console.error('Python API Error:', err);
            } finally {
                fkInFlight = false;
            }
        }

        function pushTrail(p) {
            if (trailCount < TRAIL_N) {
                trailCount++;
            } else {
                trailPositions.copyWithin(0, 3);
            }
            const i = (trailCount - 1) * 3;
            trailPositions[i] = p.x;
            trailPositions[i + 1] = p.y;
            trailPositions[i + 2] = p.z;
            trailLine.geometry.attributes.position.needsUpdate = true;
            trailLine.geometry.setDrawRange(0, trailCount);
        }

        function clearTrail() {
            trailCount = 0;
            if (trailLine) trailLine.geometry.setDrawRange(0, 0);
        }

        function updateTargetFromSliders() {
            targetPos.x = parseFloat(document.getElementById('slider-target-x').value);
            targetPos.y = parseFloat(document.getElementById('slider-target-y').value);
            targetPos.z = parseFloat(document.getElementById('slider-target-z').value);
            refreshTargetUI();
            ikDirty = true;
        }

        function onFkSliderChange(idx) {
            if (currentMode !== 'fk') return;
            jointValues[idx] = parseFloat(document.getElementById(`slider-q${idx + 1}`).value);
            updateRobot3DMesh();
            updateTelemetryUI();
            fkDirty = true;
        }

        function onRobotTypeChange(type) {
            activeRobotType = type;
            document.getElementById('select-robot-type').value = type;
            rebuildActiveRobotMesh();
        }

        function setMode(mode) {
            currentMode = mode;
            document.getElementById('btn-mode-ik').className = mode === 'ik'
                ? 'py-2 text-xs font-semibold rounded-lg bg-blue-600 text-white shadow-lg transition-all flex items-center justify-center gap-2'
                : 'py-2 text-xs font-semibold rounded-lg text-slate-500 dark:text-slate-400 hover:text-slate-900 dark:hover:text-white transition-all flex items-center justify-center gap-2';
            document.getElementById('btn-mode-fk').className = mode === 'fk'
                ? 'py-2 text-xs font-semibold rounded-lg bg-indigo-600 text-white shadow-lg transition-all flex items-center justify-center gap-2'
                : 'py-2 text-xs font-semibold rounded-lg text-slate-500 dark:text-slate-400 hover:text-slate-900 dark:hover:text-white transition-all flex items-center justify-center gap-2';
            document.getElementById('panel-ik').classList.toggle('hidden', mode !== 'ik');
            document.getElementById('panel-fk').classList.toggle('hidden', mode !== 'fk');
            targetMarker.visible = mode === 'ik';
            if (mode === 'ik') {
                ikDirty = true;
            } else {
                buildFkSliders();
                fkDirty = true;
            }
        }

        function setAutoPath(type) {
            autoPathType = type;
            autoPathTime = 0;
            clearTrail();
            ['off', 'lissajous', 'circle', 'box'].forEach(t => {
                const btn = document.getElementById(`btn-path-${t}`);
                if (btn) {
                    btn.className = t === type
                        ? 'py-1.5 text-xs rounded-lg bg-blue-600 text-white border border-blue-400 font-medium shadow-md transition'
                        : 'py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition';
                }
            });
        }

        // ------------------------------------------------------------------
        //  Trajectories (kept inside each robot's reachable, collision-free zone)
        // ------------------------------------------------------------------
        function smoothstep(u) {
            u = Math.min(1, Math.max(0, u));
            return u * u * (3 - 2 * u);
        }

        function pickAndPlace(t, A, B, yHi, yLo) {
            const ph = (t * 0.8) % 6;
            const k = Math.floor(ph);
            const u = smoothstep(ph - k);
            const lerp = (a, b) => a + (b - a) * u;
            switch (k) {
                case 0: return { x: A[0], y: lerp(yHi, yLo), z: A[1] };
                case 1: return { x: A[0], y: lerp(yLo, yHi), z: A[1] };
                case 2: return { x: lerp(A[0], B[0]), y: yHi, z: lerp(A[1], B[1]) };
                case 3: return { x: B[0], y: lerp(yHi, yLo), z: B[1] };
                case 4: return { x: B[0], y: lerp(yLo, yHi), z: B[1] };
                default: return { x: lerp(B[0], A[0]), y: yHi, z: lerp(B[1], A[1]) };
            }
        }

        function pathTarget(robot, type, t) {
            if (robot === 'scara') {
                if (type === 'lissajous') return { x: 0.38 * Math.sin(t), y: 0.17 + 0.10 * Math.sin(3 * t), z: 0.38 + 0.14 * Math.sin(2 * t) };
                if (type === 'circle') return { x: 0.17 * Math.cos(t), y: 0.12, z: 0.42 + 0.17 * Math.sin(t) };
                return pickAndPlace(t, [-0.30, 0.30], [0.30, 0.30], 0.26, 0.05);
            }
            if (type === 'lissajous') return { x: 0.35 * Math.sin(t), y: 0.25 + 0.15 * Math.sin(3 * t), z: 0.35 + 0.12 * Math.sin(2 * t) };
            if (type === 'circle') return { x: 0.20 * Math.cos(t), y: 0.28, z: 0.42 + 0.20 * Math.sin(t) };
            return pickAndPlace(t, [-0.30, 0.35], [0.30, 0.35], 0.30, 0.06);
        }

        function animate() {
            requestAnimationFrame(animate);

            if (currentMode === 'ik' && autoPathType !== 'off') {
                autoPathTime += 0.012;
                targetPos = pathTarget(activeRobotType, autoPathType, autoPathTime);
                refreshTargetUI();
                ikDirty = true;
            }
            if (currentMode === 'ik' && ikDirty && !ikInFlight) syncPythonIK();
            if (currentMode === 'fk' && fkDirty && !fkInFlight) syncPythonFK();
            if (poseDirty && currentMode !== 'selftest') {
                poseDirty = false;
                showInterference(checkInterference());
            }

            targetMarker.position.set(targetPos.x, targetPos.y, targetPos.z);
            targetMarker.rotation.y += 0.01;
            if (controls) controls.update();
            if (renderer) renderer.render(scene, camera);
        }

        function onWindowResize() {
            camera.aspect = window.innerWidth / window.innerHeight;
            camera.updateProjectionMatrix();
            if (renderer) renderer.setSize(window.innerWidth, window.innerHeight);
        }

        // ------------------------------------------------------------------
        //  Self-test (open /?selftest=1): FK mesh-vs-Python check, joint-space
        //  interference sweep, and interference along the auto trajectories.
        // ------------------------------------------------------------------
        function linspace(a, b, n) {
            return Array.from({ length: n }, (_, i) => a + (b - a) * i / (n - 1));
        }

        async function runSelfTest() {
            currentMode = 'selftest';
            const out = document.getElementById('selftest-output');
            out.classList.remove('hidden');
            const report = { robots: {} };
            for (const robot of ['articulated', 'scara']) {
                activeRobotType = robot;
                rebuildActiveRobotMesh(false);
                const cfg = CFG[robot];
                const R = { parts: collisionParts.length, fk_samples: 0, fk_max_dev_mm: 0, sweep_poses: 0, sweep_hits: {}, paths: {} };

                // 1) Mesh TCP vs Python FK at random joint states
                const p = new THREE.Vector3();
                for (let k = 0; k < 60; k++) {
                    const q = cfg.joints.map(j => j.min + Math.random() * (j.max - j.min));
                    jointValues = q;
                    updateRobot3DMesh();
                    robotBaseGroup.updateMatrixWorld(true);
                    tcpAnchor.getWorldPosition(p);
                    const res = await postJSON('/api/fk', { robot_type: robot, q });
                    const d = Math.hypot(p.x - res.ee_pos.x, p.y - res.ee_pos.y, p.z - res.ee_pos.z) * 1000;
                    R.fk_max_dev_mm = Math.max(R.fk_max_dev_mm, d);
                    R.fk_samples++;
                }

                // 2) Joint-space sweep: home pose + grid
                const grid = robot === 'articulated'
                    ? [[0], linspace(-60, 110, 9), linspace(-140, 30, 9), [-90, 0, 45, 90], linspace(-110, 110, 9), [0, 90]]
                    : [[-135, -45, 0, 90, 135], linspace(-140, 140, 15), linspace(0, 300, 7), [0, 90]];
                jointValues = [...cfg.home];
                updateRobot3DMesh();
                R.home_hits = checkInterference().hits.map(h => `${h.a} <-> ${h.b}`);
                const idx = grid.map(() => 0);
                let done = false;
                while (!done) {
                    jointValues = idx.map((v, i) => grid[i][v]);
                    updateRobot3DMesh();
                    for (const h of checkInterference().hits) {
                        const key = `${h.a} <-> ${h.b}`;
                        if (!R.sweep_hits[key]) R.sweep_hits[key] = { bodies: h.bodies, count: 0, example: jointValues.map(v => Math.round(v)) };
                        R.sweep_hits[key].count++;
                    }
                    R.sweep_poses++;
                    if (R.sweep_poses % 400 === 0) {
                        out.textContent = `${robot}: sweep ${R.sweep_poses} poses...`;
                        await new Promise(r => setTimeout(r, 0));
                    }
                    let k = idx.length - 1;
                    while (k >= 0) {
                        idx[k]++;
                        if (idx[k] < grid[k].length) break;
                        idx[k] = 0;
                        k--;
                    }
                    if (k < 0) done = true;
                }

                // 3) Auto trajectories through the Python IK
                for (const path of ['lissajous', 'circle', 'box']) {
                    const P = { samples: 0, max_err_mm: 0, max_tilt_deg: 0, clamped: 0, interference: 0, examples: [] };
                    const span = path === 'box' ? 7.5 : 2 * Math.PI;
                    for (let i = 0; i < 180; i++) {
                        const tgt = pathTarget(robot, path, span * i / 180);
                        const res = await postJSON('/api/ik', { robot_type: robot, ...tgt });
                        jointValues = res.q_ui.slice();
                        updateRobot3DMesh();
                        const hits = checkInterference().hits;
                        P.samples++;
                        P.max_err_mm = Math.max(P.max_err_mm, res.error_mm);
                        P.max_tilt_deg = Math.max(P.max_tilt_deg, res.tool_tilt_deg);
                        if (res.clamped) P.clamped++;
                        if (hits.length) {
                            P.interference++;
                            if (P.examples.length < 3) P.examples.push({ target: tgt, q: jointValues, hits: hits.map(h => `${h.a} <-> ${h.b}`) });
                        }
                    }
                    R.paths[path] = P;
                }
                report.robots[robot] = R;
            }
            out.textContent = JSON.stringify(report, null, 2);
            try {
                await postJSON('/api/report', report);
            } catch (err) {
                console.error(err);
            }
            document.title = 'SELFTEST DONE';
        }

        function applyUrlParams() {
            const robot = URLP.get('robot');
            if (robot && CFG[robot]) onRobotTypeChange(robot);
            if (URLP.get('theme') === 'light') toggleTheme();
            const q = URLP.get('q');
            if (q) {
                setMode('fk');
                jointValues = q.split(',').map(Number);
                buildFkSliders();
                updateRobot3DMesh();
                updateTelemetryUI();
                fkDirty = true;
            }
            const path = URLP.get('path');
            if (path) {
                setAutoPath(path);
                autoPathTime = parseFloat(URLP.get('t') || '0');
            }
        }

        window.onload = () => {
            document.getElementById('select-robot-type').value = activeRobotType;
            init3D();
            if (SELFTEST) {
                runSelfTest();
            } else {
                applyUrlParams();
            }
            animate();
        };
    </script>
</body>
</html>
"""

# ==============================================================================
# 3. HTTP SERVER & MULTI-ROBOT API ROUTER
# ==============================================================================

def ui_config_json() -> str:
    return json.dumps(ROBOT_GEOMETRY)


class KinematicsRequestHandler(http.server.BaseHTTPRequestHandler):
    report_path: Optional[str] = None

    def log_message(self, format, *args):
        pass

    def _send_json(self, payload: Any, status: int = 200):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ["/", "/index.html"]:
            body = HTML_CONTENT.replace("__ROBOT_CONFIG_JSON__", ui_config_json()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif parsed.path == "/api/config":
            self._send_json(ROBOT_GEOMETRY)
        else:
            self.send_error(404, "Endpoint Not Found")

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        content_length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(content_length)
        try:
            data = json.loads(body.decode("utf-8")) if body else {}
        except ValueError as exc:
            self.send_error(400, f"Invalid JSON: {exc}")
            return

        robot_type = data.get("robot_type", "scara")
        engine = ENGINES.get(robot_type)

        try:
            if parsed.path == "/api/ik":
                if engine is None:
                    raise ValueError(f"unknown robot_type '{robot_type}'")
                default = ROBOT_GEOMETRY[robot_type]["default_target"]
                target = Vec3(data.get("x", default[0]), data.get("y", default[1]), data.get("z", default[2]))
                with ENGINE_LOCK:
                    result = engine.solve_ik(target)
                self._send_json(result)
            elif parsed.path == "/api/fk":
                if engine is None:
                    raise ValueError(f"unknown robot_type '{robot_type}'")
                q = [float(v) for v in data["q"]]
                if len(q) != len(ROBOT_GEOMETRY[robot_type]["joints"]):
                    raise ValueError("wrong number of joint values")
                with ENGINE_LOCK:
                    result = engine.set_joints_ui(q)
                self._send_json(result)
            elif parsed.path == "/api/report" and self.report_path:
                with open(self.report_path, "w", encoding="utf-8") as fh:
                    json.dump(data, fh, indent=2)
                print(f" [✓] Self-test report written to {self.report_path}")
                self._send_json({"ok": True})
            else:
                self.send_error(404, "API Endpoint Not Found")
        except (KeyError, TypeError, ValueError) as exc:
            self.send_error(400, f"Invalid Request Body: {exc}")


class KinematicsHTTPServer(http.server.ThreadingHTTPServer):
    # On Windows SO_REUSEADDR lets a second server silently share a busy port,
    # so an old instance keeps answering. Only enable it where it is safe.
    allow_reuse_address = os.name != "nt"
    daemon_threads = True


def run_server(port: int = 8000, host: str = "127.0.0.1", open_browser: bool = True,
               report_path: Optional[str] = None):
    KinematicsRequestHandler.report_path = report_path
    httpd = None
    for candidate in range(port, port + 10):
        try:
            # Threaded: a browser's idle pre-connect must not block the API calls.
            httpd = KinematicsHTTPServer((host, candidate), KinematicsRequestHandler)
            port = candidate
            break
        except OSError:
            continue
    if httpd is None:
        print(f"[!] No free port in {port}..{port + 9}")
        sys.exit(1)

    url = f"http://localhost:{port}"
    print("\n" + "=" * 70)
    print(" MULTI-ROBOT KINEMATICS VISUALIZER (DYNAMIC LIGHT/DARK THEMES)")
    print("=" * 70)
    print(f" [✓] Python Kinematics Server Running at: {url}")
    print(f" [✓] Geometry self-test available at:      {url}/?selftest=1")
    print(" Press Ctrl+C to terminate the server.\n", flush=True)

    if open_browser:
        webbrowser.open(url)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[!] Server shutting down cleanly.")
        httpd.server_close()
        sys.exit(0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Multi-robot kinematics visualizer")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--report", default=None, help="write the browser self-test report to this JSON file")
    args = parser.parse_args()
    run_server(args.port, args.host, not args.no_browser, args.report)
