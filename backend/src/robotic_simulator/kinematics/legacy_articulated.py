"""The v4 6-DOF articulated-arm engine, copied verbatim (class renamed).

Weighted damped-least-squares IK with tool-down orientation, pedestal
keep-out and reach clamping. Y-up world, as in v4. The engine is stateful:
each solve seeds from the previous joint vector. Replaced by the generic
solver in Phase 1.5 Step 4.
"""

import math
from typing import Any, Dict, List, Tuple

from robotic_simulator.math3d import AXIS_Y, AXIS_Z, ORIGIN, Mat4, Vec3, clamp, solve_linear


class LegacyArticulatedEngine:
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
            self.L_boom**2 + self.L_forearm**2 + 2 * self.L_boom * self.L_forearm * math.cos(fold)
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
    def _dls(
        self, q_seed: List[float], target: Vec3, w_ori: float, iters: int, damping: float = 0.02
    ) -> List[float]:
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
                [
                    sum(cols[k][i] * cols[k][j] for k in range(6)) + (damping**2 if i == j else 0.0)
                    for j in range(m)
                ]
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
