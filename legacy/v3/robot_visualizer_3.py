"""
MULTI-ROBOT 3D KINEMATICS VISUALIZER (PYTHON ENGINE + THREE.JS FRONTEND)
-----------------------------------------------------------------------
Supported Models:
 1. 6-DOF Industrial Articulated Robotic Arm
 2. 4-DOF SCARA Assembly Robot (Selective Compliance Assembly Robot Arm)

Features:
 - Dual Python Kinematics Engines (DLS 6-DOF + Analytical SCARA)
 - Built-in `http.server` running on http://localhost:8000
 - REST API: `/api/ik`
 - Dynamic Dark / Light UI & 3D Environment Theme Engine
"""

import http.server
import json
import math
import os
import sys
import urllib.parse
import webbrowser
from typing import List, Tuple, Dict, Any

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

    def to_dict(self) -> Dict[str, float]:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "z": round(self.z, 4)}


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
            [0.0, 0.0, 0.0, 1.0]
        ])

    @staticmethod
    def rot_y(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4([
            [ ct, 0.0,  st, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-st, 0.0,  ct, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    @staticmethod
    def rot_z(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4([
            [ct, -st, 0.0, 0.0],
            [st,  ct, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])

    def __matmul__(self, o: "Mat4") -> "Mat4":
        res = [[0.0] * 4 for _ in range(4)]
        for i in range(4):
            for j in range(4):
                res[i][j] = sum(self.m[i][k] * o.m[k][j] for k in range(4))
        return Mat4(res)

    def transform_point(self, v: Vec3) -> Vec3:
        x = self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z + self.m[0][3]
        y = self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z + self.m[1][3]
        z = self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z + self.m[2][3]
        return Vec3(x, y, z)

    def transform_vector(self, v: Vec3) -> Vec3:
        x = self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z
        y = self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z
        z = self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z
        return Vec3(x, y, z)


# --- 1A. 6-DOF ARTICULATED ROBOT ENGINE ---
class KinematicsEngine6DOF:
    def __init__(self):
        self.L_base = 0.22
        self.L_boom = 0.38
        self.L_forearm = 0.32
        self.L_tool = 0.12

        self.joint_limits = [
            (-math.pi * 0.95, math.pi * 0.95),       # Q1: Base Yaw (±170°)
            (-math.radians(60), math.radians(110)),  # Q2: Shoulder Pitch (-60° to +110°)
            (-math.radians(140), math.radians(30)),  # Q3: Elbow Pitch (-140° to +30°)
            (-math.pi * 0.95, math.pi * 0.95),       # Q4: Forearm Roll (±170°)
            (-math.radians(110), math.radians(110)), # Q5: Wrist Pitch (±110°)
            (-math.pi, math.pi),                     # Q6: Tool Roll (±180°)
        ]

        self.q = [0.0, math.radians(30), -math.radians(45), 0.0, math.radians(15), 0.0]

    def get_joint_transforms(self, q_state: List[float] = None) -> Tuple[List[Mat4], List[Vec3]]:
        q = q_state if q_state is not None else self.q
        
        T0 = Mat4()
        T1 = T0 @ Mat4.translation(0, self.L_base, 0) @ Mat4.rot_y(q[0])
        T2 = T1 @ Mat4.rot_z(q[1])
        T3 = T2 @ Mat4.translation(0, self.L_boom, 0) @ Mat4.rot_z(q[2])
        T4 = T3 @ Mat4.rot_y(q[3])
        T5 = T4 @ Mat4.translation(0, self.L_forearm, 0) @ Mat4.rot_z(q[4])
        T6 = T5 @ Mat4.rot_y(q[5]) @ Mat4.translation(0, self.L_tool, 0)

        transforms = [T1, T2, T3, T4, T5, T6]
        
        axes = [
            T1.transform_vector(Vec3(0, 1, 0)),
            T2.transform_vector(Vec3(0, 0, 1)),
            T3.transform_vector(Vec3(0, 0, 1)),
            T4.transform_vector(Vec3(0, 1, 0)),
            T5.transform_vector(Vec3(0, 0, 1)),
            T6.transform_vector(Vec3(0, 1, 0)),
        ]
        return transforms, axes

    def forward_kinematics(self, q_state: List[float] = None) -> Tuple[Vec3, List[Vec3]]:
        transforms, _ = self.get_joint_transforms(q_state)
        positions = [T.transform_point(Vec3(0, 0, 0)) for T in transforms]
        return positions[-1], positions

    def solve_ik(self, target_pos: Vec3, max_iter: int = 35, damping: float = 0.05) -> Dict[str, Any]:
        r_xz = math.sqrt(target_pos.x**2 + target_pos.z**2)
        max_reach = self.L_boom + self.L_forearm + self.L_tool - 0.02
        if r_xz > max_reach:
            scale = max_reach / r_xz
            target_pos.x *= scale
            target_pos.z *= scale
        elif r_xz < 0.10 and r_xz > 1e-4:
            scale = 0.10 / r_xz
            target_pos.x *= scale
            target_pos.z *= scale
            
        target_pos.y = max(0.04, min(0.95, target_pos.y))

        q_curr = list(self.q)
        for iteration in range(max_iter):
            curr_ee, positions = self.forward_kinematics(q_curr)
            error = target_pos - curr_ee
            err_norm = error.norm()
            if err_norm < 1e-4:
                break

            transforms, axes = self.get_joint_transforms(q_curr)
            p_ee = positions[-1]

            J = [[0.0] * 6 for _ in range(3)]
            for j in range(6):
                z_j = axes[j]
                p_j = positions[min(j, len(positions) - 1)]
                j_col = z_j.cross(p_ee - p_j)
                J[0][j] = j_col.x
                J[1][j] = j_col.y
                J[2][j] = j_col.z

            J_T = [[J[i][j] for i in range(3)] for j in range(6)]

            JJT = [[0.0] * 3 for _ in range(3)]
            for i in range(3):
                for j in range(3):
                    JJT[i][j] = sum(J[i][k] * J_T[k][j] for k in range(6))
                    if i == j:
                        JJT[i][j] += damping ** 2

            det = (
                JJT[0][0] * (JJT[1][1] * JJT[2][2] - JJT[1][2] * JJT[2][1])
                - JJT[0][1] * (JJT[1][0] * JJT[2][2] - JJT[1][2] * JJT[2][0])
                + JJT[0][2] * (JJT[1][0] * JJT[2][1] - JJT[1][1] * JJT[2][0])
            )
            if abs(det) < 1e-9:
                continue

            inv_det = 1.0 / det
            inv_JJT = [
                [
                    (JJT[1][1] * JJT[2][2] - JJT[1][2] * JJT[2][1]) * inv_det,
                    (JJT[0][2] * JJT[2][1] - JJT[0][1] * JJT[2][2]) * inv_det,
                    (JJT[0][1] * JJT[1][2] - JJT[0][2] * JJT[1][1]) * inv_det,
                ],
                [
                    (JJT[1][2] * JJT[2][0] - JJT[1][0] * JJT[2][2]) * inv_det,
                    (JJT[0][0] * JJT[2][2] - JJT[0][2] * JJT[2][0]) * inv_det,
                    (JJT[0][2] * JJT[1][0] - JJT[0][0] * JJT[1][2]) * inv_det,
                ],
                [
                    (JJT[1][0] * JJT[2][1] - JJT[1][1] * JJT[2][0]) * inv_det,
                    (JJT[0][1] * JJT[2][0] - JJT[0][0] * JJT[2][1]) * inv_det,
                    (JJT[0][0] * JJT[1][1] - JJT[0][1] * JJT[1][0]) * inv_det,
                ],
            ]

            e_vec = [error.x, error.y, error.z]
            temp = [sum(inv_JJT[i][j] * e_vec[j] for j in range(3)) for i in range(3)]
            dq = [sum(J_T[i][j] * temp[j] for j in range(3)) for i in range(6)]

            for i in range(6):
                q_curr[i] += dq[i] * 0.8
                q_curr[i] = max(self.joint_limits[i][0], min(self.joint_limits[i][1], q_curr[i]))

        self.q = q_curr
        ee_pos, joint_nodes = self.forward_kinematics(self.q)
        final_err = (target_pos - ee_pos).norm()
        
        return {
            "q_deg": [round(math.degrees(angle), 2) for angle in self.q],
            "q_raw": [round(angle, 4) for angle in self.q],
            "ee_pos": ee_pos.to_dict(),
            "target_pos": target_pos.to_dict(),
            "nodes": [n.to_dict() for n in joint_nodes],
            "error_mm": round(final_err * 1000, 2),
        }


# --- 1B. 4-DOF SCARA ROBOT ENGINE ---
class KinematicsEngineSCARA:
    def __init__(self):
        self.L1 = 0.35      # Shoulder link length (m)
        self.L2 = 0.30      # Elbow link length (m)
        self.Y_base = 0.45  # Top of SCARA main housing (m)
        self.tool_len = 0.10

        self.joint_limits = [
            (-math.radians(135), math.radians(135)), # Q1: Base Yaw (±135°)
            (-math.radians(140), math.radians(140)), # Q2: Elbow Yaw (±140°)
            (0.02, 0.35),                            # Q3: Linear Z Stroke (m)
            (-math.pi, math.pi)                      # Q4: Tool Roll (±180°)
        ]
        self.q = [0.0, 0.0, 0.15, 0.0]

    def forward_kinematics(self, q_state: List[float] = None) -> Tuple[Vec3, List[Vec3]]:
        q = q_state if q_state is not None else self.q
        q1, q2, q3, q4 = q

        x1 = self.L1 * math.sin(q1)
        z1 = self.L1 * math.cos(q1)
        y1 = self.Y_base

        x2 = x1 + self.L2 * math.sin(q1 + q2)
        z2 = z1 + self.L2 * math.cos(q1 + q2)
        y2 = self.Y_base

        x_ee = x2
        z_ee = z2
        y_ee = self.Y_base - q3 - self.tool_len

        ee_pos = Vec3(x_ee, y_ee, z_ee)
        nodes = [Vec3(0, 0, 0), Vec3(0, y1, 0), Vec3(x1, y1, z1), Vec3(x2, y2, z2), ee_pos]
        return ee_pos, nodes

    def solve_ik(self, target_pos: Vec3, elbow_sign: int = 1) -> Dict[str, Any]:
        """Analytical Inverse Kinematics for 4-DOF SCARA Robot."""
        tx, ty, tz = target_pos.x, target_pos.y, target_pos.z

        r = math.sqrt(tx**2 + tz**2)
        max_r = self.L1 + self.L2 - 0.001
        min_r = abs(self.L1 - self.L2) + 0.001

        if r > max_r:
            scale = max_r / r
            tx *= scale
            tz *= scale
            r = max_r
        elif r < min_r and r > 1e-4:
            scale = min_r / r
            tx *= scale
            tz *= scale
            r = min_r

        cos_q2 = (r**2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
        cos_q2 = max(-1.0, min(1.0, cos_q2))
        q2 = math.atan2(elbow_sign * math.sqrt(1.0 - cos_q2**2), cos_q2)

        beta = math.atan2(tx, tz)
        alpha = math.atan2(self.L2 * math.sin(q2), self.L1 + self.L2 * math.cos(q2))
        q1 = beta - alpha

        q1 = max(self.joint_limits[0][0], min(self.joint_limits[0][1], q1))
        q2 = max(self.joint_limits[1][0], min(self.joint_limits[1][1], q2))

        q3 = self.Y_base - ty - self.tool_len
        q3 = max(self.joint_limits[2][0], min(self.joint_limits[2][1], q3))

        q4 = 0.0

        self.q = [q1, q2, q3, q4]
        ee_pos, joint_nodes = self.forward_kinematics(self.q)
        err = (target_pos - ee_pos).norm()

        return {
            "q_deg": [round(math.degrees(q1), 2), round(math.degrees(q2), 2), round(q3 * 1000, 1), round(math.degrees(q4), 2)],
            "q_raw": [round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)],
            "ee_pos": ee_pos.to_dict(),
            "target_pos": target_pos.to_dict(),
            "nodes": [n.to_dict() for n in joint_nodes],
            "error_mm": round(err * 1000, 2),
        }


# Instantiate Global Engines
engine_6dof = KinematicsEngine6DOF()
engine_scara = KinematicsEngineSCARA()

# ==============================================================================
# 2. EMBEDDED HTML + THREE.JS MULTI-ROBOT VISUALIZER DASHBOARD WITH THEMES
# ==============================================================================

HTML_CONTENT = r"""<!DOCTYPE html>
<html lang="en" class="dark">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Multi-Robot Kinematics Visualizer | Light & Dark Mode</title>
    <!-- Tailwind CSS & Lucide Icons -->
    <script src="https://cdn.tailwindcss.com"></script>
    <script>
        tailwind.config = {
            darkMode: 'class',
            theme: { extend: {} }
        }
    </script>
    <script src="https://unpkg.com/lucide@latest"></script>
    <!-- Three.js Engine & OrbitControls -->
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

        input[type=range] { -webkit-appearance: none; background: rgba(148, 163, 184, 0.2); border-radius: 4px; height: 6px; }
        input[type=range]::-webkit-slider-thumb { -webkit-appearance: none; height: 16px; width: 16px; border-radius: 50%; background: #3b82f6; cursor: pointer; border: 2px solid #ffffff; box-shadow: 0 2px 4px rgba(0,0,0,0.2); }
    </style>
</head>
<body class="select-none">

    <!-- 3D Canvas Viewport -->
    <div id="canvas-container" class="w-full h-screen absolute inset-0"></div>

    <!-- UI Overlay Header -->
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
            <!-- Theme Toggle Button -->
            <button id="btn-theme-toggle" onclick="toggleTheme()" class="glass-panel px-3.5 py-2 rounded-xl flex items-center gap-2 shadow-2xl hover:scale-105 active:scale-95 transition-transform cursor-pointer">
                <i id="theme-icon" data-lucide="sun" class="w-4 h-4 text-amber-500"></i>
                <span id="theme-text" class="text-xs font-bold">Light Mode</span>
            </button>

            <!-- Robot Architecture Selector -->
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

    <!-- Control Dashboard Sidebar -->
    <div class="absolute top-20 left-4 bottom-4 w-96 glass-panel rounded-2xl flex flex-col p-4 pointer-events-auto shadow-2xl z-10 custom-scrollbar overflow-y-auto">
        <!-- Control Mode Switcher -->
        <div class="grid grid-cols-2 gap-1 p-1 bg-slate-200/60 dark:bg-slate-900/60 rounded-xl mb-4 border border-black/5 dark:border-white/5">
            <button id="btn-mode-ik" onclick="setMode('ik')" class="py-2 text-xs font-semibold rounded-lg bg-blue-600 text-white shadow-lg transition-all flex items-center justify-center gap-2">
                <i data-lucide="target" class="w-3.5 h-3.5"></i> Python IK Mode
            </button>
            <button id="btn-mode-fk" onclick="setMode('fk')" class="py-2 text-xs font-semibold rounded-lg text-slate-500 dark:text-slate-400 hover:text-slate-900 dark:hover:text-white transition-all flex items-center justify-center gap-2">
                <i data-lucide="sliders" class="w-3.5 h-3.5"></i> Manual FK Mode
            </button>
        </div>

        <!-- TARGET POSITION SLIDERS (IK MODE) -->
        <div id="panel-ik" class="space-y-4">
            <div class="flex items-center justify-between">
                <span class="text-xs font-bold uppercase tracking-wider text-blue-600 dark:text-blue-400 flex items-center gap-1.5">
                    <i data-lucide="crosshair" class="w-4 h-4"></i> Task Target (World Frame)
                </span>
                <span class="text-[10px] text-slate-500 dark:text-slate-400">Values in Meters (m)</span>
            </div>

            <!-- Target X Slider -->
            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-red-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-red-500"></span> World X (Right / Left)
                    </span>
                    <span id="val-target-x" class="font-mono font-bold text-slate-900 dark:text-white">+0.26 m</span>
                </div>
                <input type="range" id="slider-target-x" min="-0.60" max="0.60" step="0.01" value="0.26" oninput="updateTargetFromSliders()">
            </div>

            <!-- Target Y Slider -->
            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-emerald-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-emerald-500"></span> World Y (Elevation / Up)
                    </span>
                    <span id="val-target-y" class="font-mono font-bold text-slate-900 dark:text-white">+0.20 m</span>
                </div>
                <input type="range" id="slider-target-y" min="0.02" max="0.70" step="0.01" value="0.20" oninput="updateTargetFromSliders()">
            </div>

            <!-- Target Z Slider -->
            <div class="custom-card p-3 rounded-xl">
                <div class="flex justify-between text-xs mb-1">
                    <span class="text-blue-500 font-semibold flex items-center gap-1">
                        <span class="w-2 h-2 rounded-full bg-blue-500"></span> World Z (Depth / Front)
                    </span>
                    <span id="val-target-z" class="font-mono font-bold text-slate-900 dark:text-white">+0.30 m</span>
                </div>
                <input type="range" id="slider-target-z" min="-0.60" max="0.60" step="0.01" value="0.30" oninput="updateTargetFromSliders()">
            </div>

            <!-- Parametric Auto Paths -->
            <div class="pt-2 border-t border-slate-200 dark:border-slate-800">
                <label class="text-xs font-bold uppercase tracking-wider text-slate-500 dark:text-slate-400 mb-2 block flex items-center gap-1.5">
                    <i data-lucide="route" class="w-4 h-4 text-purple-500 dark:text-purple-400"></i> Parametric Auto Trajectories
                </label>
                <div class="grid grid-cols-2 gap-2">
                    <button onclick="setAutoPath('off')" id="btn-path-off" class="py-1.5 text-xs rounded-lg bg-blue-600/20 text-blue-600 dark:text-blue-300 border border-blue-500/40 font-medium hover:bg-blue-600/40 transition">Off (Manual)</button>
                    <button onclick="setAutoPath('lissajous')" id="btn-path-lissajous" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">3D Lissajous</button>
                    <button onclick="setAutoPath('circle')" id="btn-path-circle" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">Orbital Circle</button>
                    <button onclick="setAutoPath('box')" id="btn-path-box" class="py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition">Pick & Place Box</button>
                </div>
            </div>
        </div>

        <!-- MANUAL JOINT SLIDERS (FK MODE) -->
        <div id="panel-fk" class="space-y-3 hidden">
            <div class="flex items-center justify-between">
                <span class="text-xs font-bold uppercase tracking-wider text-indigo-500 dark:text-indigo-400 flex items-center gap-1.5">
                    <i data-lucide="rotate-cw" class="w-4 h-4"></i> Direct Joint State (FK)
                </span>
                <span class="text-[10px] text-slate-500 dark:text-slate-400" id="fk-unit-label">Degrees & Stroke</span>
            </div>

            <div id="joint-sliders-container" class="space-y-2"></div>
        </div>

        <!-- REAL-TIME JOINT TELEMETRY DISPLAY -->
        <div class="mt-auto pt-4 border-t border-slate-200 dark:border-slate-800">
            <div class="text-xs font-bold uppercase tracking-wider text-slate-500 dark:text-slate-400 mb-2 flex items-center justify-between">
                <span id="telemetry-title">Joint Angle State</span>
                <span class="text-[10px] text-blue-500 dark:text-blue-400 font-mono" id="telemetry-labels">Q1..Q4</span>
            </div>
            <div id="joint-telemetry-grid" class="grid grid-cols-3 gap-2">
                <!-- Populated dynamically via JS -->
            </div>
        </div>
    </div>

    <!-- Three.js Setup & Multi-Robot Logic -->
    <script>
        lucide.createIcons();

        let scene, camera, renderer, controls, gridHelper, ambientLight;
        let robotBaseGroup, jointGroups = [], targetMarker, worldTriad;
        let activeRobotType = 'scara'; // 'scara' or 'articulated'
        let isDarkMode = true;
        let currentMode = 'ik';
        let autoPathType = 'off';
        let autoPathTime = 0.0;
        let targetPos = { x: 0.26, y: 0.20, z: 0.30 };
        let jointValues = [0, 0, 150, 0];
        let isSyncing = false;

        const ROBOT_CONFIGS = {
            articulated: {
                name: '6-DOF Articulated Arm',
                joints: [
                    { min: -170, max: 170, name: 'Q1 (Base Yaw)', unit: '°' },
                    { min: -60,  max: 110, name: 'Q2 (Shoulder Pitch)', unit: '°' },
                    { min: -140, max: 30,  name: 'Q3 (Elbow Pitch)', unit: '°' },
                    { min: -170, max: 170, name: 'Q4 (Forearm Roll)', unit: '°' },
                    { min: -110, max: 110, name: 'Q5 (Wrist Pitch)', unit: '°' },
                    { min: -180, max: 180, name: 'Q6 (Tool Roll)', unit: '°' }
                ],
                defaultJoints: [0, 30, -45, 0, 15, 0]
            },
            scara: {
                name: '4-DOF SCARA Assembly Robot',
                joints: [
                    { min: -135, max: 135, name: 'Q1 (Base Yaw)', unit: '°' },
                    { min: -140, max: 140, name: 'Q2 (Elbow Yaw)', unit: '°' },
                    { min: 20,   max: 350, name: 'Q3 (Z Stroke Quill)', unit: 'mm' },
                    { min: -180, max: 180, name: 'Q4 (Tool Roll)', unit: '°' }
                ],
                defaultJoints: [0, 0, 150, 0]
            }
        };

        function init3D() {
            const container = document.getElementById('canvas-container');
            scene = new THREE.Scene();

            camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.1, 100);
            camera.position.set(2.0, 1.4, 2.0);

            renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
            renderer.setSize(window.innerWidth, window.innerHeight);
            renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
            renderer.shadowMap.enabled = true;
            renderer.shadowMap.type = THREE.PCFSoftShadowMap;
            container.appendChild(renderer.domElement);

            controls = new THREE.OrbitControls(camera, renderer.domElement);
            controls.enableDamping = true;
            controls.dampingFactor = 0.05;
            controls.target.set(0, 0.35, 0);

            // Lighting Setup
            ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
            scene.add(ambientLight);

            const dirLight = new THREE.DirectionalLight(0xffffff, 1.2);
            dirLight.position.set(4, 6, 4);
            dirLight.castShadow = true;
            dirLight.shadow.mapSize.width = 2048;
            dirLight.shadow.mapSize.height = 2048;
            scene.add(dirLight);

            const bluePoint = new THREE.PointLight(0x3b82f6, 1.5, 5);
            bluePoint.position.set(-2, 2, -1);
            scene.add(bluePoint);

            // Global World Frame Triad
            worldTriad = createFrameTriad(0.3);
            worldTriad.position.set(0, 0, 0);
            scene.add(worldTriad);

            // Target Marker Mesh
            targetMarker = createTargetMarker();
            scene.add(targetMarker);

            // Apply Theme & Rebuild Floor Grid
            applyTheme3D();

            // Build Active Robot 3D Mesh
            rebuildActiveRobotMesh();

            window.addEventListener('resize', onWindowResize);
            animate();
        }

        function createFrameTriad(scale = 0.2) {
            const group = new THREE.Group();
            const xMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
            const xGeo = new THREE.CylinderGeometry(0.006 * scale, 0.006 * scale, scale);
            const xMesh = new THREE.Mesh(xGeo, xMat);
            xMesh.rotation.z = -Math.PI / 2;
            xMesh.position.x = scale / 2;
            group.add(xMesh);

            const yMat = new THREE.MeshBasicMaterial({ color: 0x10b981 });
            const yGeo = new THREE.CylinderGeometry(0.006 * scale, 0.006 * scale, scale);
            const yMesh = new THREE.Mesh(yGeo, yMat);
            yMesh.position.y = scale / 2;
            group.add(yMesh);

            const zMat = new THREE.MeshBasicMaterial({ color: 0x3b82f6 });
            const zGeo = new THREE.CylinderGeometry(0.006 * scale, 0.006 * scale, scale);
            const zMesh = new THREE.Mesh(zGeo, zMat);
            zMesh.rotation.x = Math.PI / 2;
            zMesh.position.z = scale / 2;
            group.add(zMesh);

            return group;
        }

        function createTargetMarker() {
            const group = new THREE.Group();
            const sphereMat = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xef4444, emissiveIntensity: 0.6, wireframe: true });
            const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.035, 16, 16), sphereMat);
            group.add(sphere);

            const triad = createFrameTriad(0.18);
            group.add(triad);
            return group;
        }

        function applyTheme3D() {
            const bgColor = isDarkMode ? 0x07090e : 0xf8fafc;
            scene.fog = new THREE.FogExp2(bgColor, isDarkMode ? 0.25 : 0.15);
            renderer.setClearColor(bgColor, 1);
            ambientLight.intensity = isDarkMode ? 0.6 : 0.95;

            if (gridHelper) scene.remove(gridHelper);
            gridHelper = new THREE.GridHelper(
                10, 40, 
                isDarkMode ? 0x3b82f6 : 0x2563eb, 
                isDarkMode ? 0x1e293b : 0xcbd5e1
            );
            gridHelper.position.y = 0;
            scene.add(gridHelper);
        }

        function toggleTheme() {
            isDarkMode = !isDarkMode;
            const html = document.documentElement;

            if (isDarkMode) {
                html.classList.add('dark');
                html.classList.remove('light');
                document.getElementById('theme-icon').setAttribute('data-lucide', 'sun');
                document.getElementById('theme-icon').className = 'w-4 h-4 text-amber-500';
                document.getElementById('theme-text').innerText = 'Light Mode';
            } else {
                html.classList.add('light');
                html.classList.remove('dark');
                document.getElementById('theme-icon').setAttribute('data-lucide', 'moon');
                document.getElementById('theme-icon').className = 'w-4 h-4 text-indigo-600';
                document.getElementById('theme-text').innerText = 'Dark Mode';
            }

            lucide.createIcons();
            applyTheme3D();
        }

        function rebuildActiveRobotMesh() {
            if (robotBaseGroup) scene.remove(robotBaseGroup);
            robotBaseGroup = new THREE.Group();
            scene.add(robotBaseGroup);
            jointGroups = [];

            if (activeRobotType === 'articulated') {
                build6DOFArmMesh();
            } else {
                buildSCARAMesh();
            }

            jointValues = [...ROBOT_CONFIGS[activeRobotType].defaultJoints];
            buildFkSliders();
            updateTelemetryUI();
            syncPythonIK();
        }

        function build6DOFArmMesh() {
            const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.8 });
            const orangeMat = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.3, metalness: 0.6 });
            const chromeMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.1, metalness: 0.95 });

            // Base Pedestal
            const baseCyl = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.20, 0.12, 32), darkMat);
            baseCyl.position.y = 0.06;
            baseCyl.castShadow = true;
            robotBaseGroup.add(baseCyl);

            // Joint 1 (Base Turntable)
            const j1Group = new THREE.Group();
            j1Group.position.y = 0.22;
            robotBaseGroup.add(j1Group);
            jointGroups.push(j1Group);

            const j1Housing = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.14, 0.10, 32), orangeMat);
            j1Housing.position.y = -0.05;
            j1Group.add(j1Housing);

            // Joint 2 (Shoulder Pitch)
            const j2Group = new THREE.Group();
            j1Group.add(j2Group);
            jointGroups.push(j2Group);

            const link1Mesh = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.38, 0.08), orangeMat);
            link1Mesh.position.y = 0.19;
            j2Group.add(link1Mesh);

            // Joint 3 (Elbow Pitch)
            const j3Group = new THREE.Group();
            j3Group.position.y = 0.38;
            j2Group.add(j3Group);
            jointGroups.push(j3Group);

            const elbowCyl = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.10, 24), darkMat);
            elbowCyl.rotation.x = Math.PI / 2;
            j3Group.add(elbowCyl);

            // Joint 4 (Forearm Roll)
            const j4Group = new THREE.Group();
            j3Group.add(j4Group);
            jointGroups.push(j4Group);

            const rail1 = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.32), chromeMat);
            rail1.position.set(-0.025, 0.16, 0);
            j4Group.add(rail1);

            const rail2 = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.32), chromeMat);
            rail2.position.set(0.025, 0.16, 0);
            j4Group.add(rail2);

            // Joint 5 (Wrist Pitch)
            const j5Group = new THREE.Group();
            j5Group.position.y = 0.32;
            j4Group.add(j5Group);
            jointGroups.push(j5Group);

            const wristCyl = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.07), orangeMat);
            wristCyl.rotation.x = Math.PI / 2;
            j5Group.add(wristCyl);

            // Joint 6 (Tool Roll & Gripper)
            const j6Group = new THREE.Group();
            j5Group.add(j6Group);
            jointGroups.push(j6Group);

            const palm = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.02, 0.04), darkMat);
            palm.position.y = 0.04;
            j6Group.add(palm);

            const fingerL = new THREE.Mesh(new THREE.BoxGeometry(0.015, 0.06, 0.02), orangeMat);
            fingerL.position.set(-0.03, 0.07, 0);
            j6Group.add(fingerL);

            const fingerR = new THREE.Mesh(new THREE.BoxGeometry(0.015, 0.06, 0.02), orangeMat);
            fingerR.position.set(0.03, 0.07, 0);
            j6Group.add(fingerR);
        }

        function buildSCARAMesh() {
            const bodyMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.3, metalness: 0.7 });
            const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.8 });
            const chromeMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.1, metalness: 0.95 });
            const goldMat = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.2, metalness: 0.8 });

            const baseCyl = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.22, 0.10, 32), darkMat);
            baseCyl.position.y = 0.05;
            robotBaseGroup.add(baseCyl);

            const pillar = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.14, 0.35, 32), bodyMat);
            pillar.position.y = 0.225;
            robotBaseGroup.add(pillar);

            const j1Group = new THREE.Group();
            j1Group.position.y = 0.45;
            robotBaseGroup.add(j1Group);
            jointGroups.push(j1Group);

            const shoulderHousing = new THREE.Mesh(new THREE.CylinderGeometry(0.10, 0.10, 0.14, 32), darkMat);
            j1Group.add(shoulderHousing);

            const link1Arm = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.12, 0.35), bodyMat);
            link1Arm.position.set(0, 0, 0.175);
            j1Group.add(link1Arm);

            const j2Group = new THREE.Group();
            j2Group.position.set(0, 0, 0.35);
            j1Group.add(j2Group);
            jointGroups.push(j2Group);

            const elbowHousing = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 0.12, 32), darkMat);
            j2Group.add(elbowHousing);

            const link2Arm = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.10, 0.30), bodyMat);
            link2Arm.position.set(0, 0, 0.15);
            j2Group.add(link2Arm);

            const j3Group = new THREE.Group();
            j3Group.position.set(0, 0, 0.30);
            j2Group.add(j3Group);
            jointGroups.push(j3Group);

            const quillShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.45, 24), chromeMat);
            quillShaft.position.y = -0.10;
            j3Group.add(quillShaft);

            const j4Group = new THREE.Group();
            j4Group.position.y = -0.325;
            j3Group.add(j4Group);
            jointGroups.push(j4Group);

            const suctionCup = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.015, 0.06, 24), goldMat);
            suctionCup.position.y = -0.03;
            j4Group.add(suctionCup);
        }

        function updateRobot3DMesh() {
            if (activeRobotType === 'articulated') {
                const q = jointValues.map(deg => deg * (Math.PI / 180));
                if (jointGroups.length === 6) {
                    jointGroups[0].rotation.y = q[0];
                    jointGroups[1].rotation.z = q[1];
                    jointGroups[2].rotation.z = q[2];
                    jointGroups[3].rotation.y = q[3];
                    jointGroups[4].rotation.z = q[4];
                    jointGroups[5].rotation.y = q[5];
                }
            } else if (activeRobotType === 'scara') {
                const q1_rad = jointValues[0] * (Math.PI / 180);
                const q2_rad = jointValues[1] * (Math.PI / 180);
                const q3_m = jointValues[2] / 1000.0;
                const q4_rad = jointValues[3] * (Math.PI / 180);

                if (jointGroups.length === 4) {
                    jointGroups[0].rotation.y = q1_rad;
                    jointGroups[1].rotation.y = q2_rad;
                    jointGroups[2].position.y = -q3_m;
                    jointGroups[3].rotation.y = q4_rad;
                }
            }
        }

        function buildFkSliders() {
            const container = document.getElementById('joint-sliders-container');
            container.innerHTML = '';
            const config = ROBOT_CONFIGS[activeRobotType];

            config.joints.forEach((lim, idx) => {
                const div = document.createElement('div');
                div.className = 'custom-card p-2.5 rounded-xl';
                div.innerHTML = `
                    <div class="flex justify-between text-xs mb-1">
                        <span class="font-semibold text-slate-700 dark:text-slate-300">${lim.name}</span>
                        <span id="val-q${idx+1}" class="font-mono font-bold text-indigo-600 dark:text-indigo-400">0.0${lim.unit}</span>
                    </div>
                    <input type="range" id="slider-q${idx+1}" min="${lim.min}" max="${lim.max}" step="1" value="${jointValues[idx]}" oninput="onFkSliderChange(${idx})">
                `;
                container.appendChild(div);
            });
        }

        function updateTelemetryUI() {
            const grid = document.getElementById('joint-telemetry-grid');
            grid.innerHTML = '';
            const config = ROBOT_CONFIGS[activeRobotType];

            document.getElementById('telemetry-labels').innerText = `Q1..Q${config.joints.length}`;

            jointValues.forEach((val, idx) => {
                const unit = config.joints[idx].unit;
                const box = document.createElement('div');
                box.className = 'custom-card p-2 rounded-lg text-center';
                box.innerHTML = `
                    <div class="text-[10px] font-bold text-slate-500 dark:text-slate-400">Q${idx+1}</div>
                    <div class="text-xs font-mono font-bold text-blue-600 dark:text-blue-400">${val >= 0 && unit !== 'mm' ? '+' : ''}${val.toFixed(1)}${unit}</div>
                `;
                grid.appendChild(box);
            });

            jointValues.forEach((val, idx) => {
                const txt = document.getElementById(`val-q${idx+1}`);
                const unit = config.joints[idx].unit;
                if (txt) txt.innerText = `${val >= 0 && unit !== 'mm' ? '+' : ''}${val.toFixed(1)}${unit}`;
            });
        }

        async function syncPythonIK() {
            if (isSyncing || currentMode !== 'ik') return;
            isSyncing = true;
            const t0 = performance.now();
            try {
                const resp = await fetch('/api/ik', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ robot_type: activeRobotType, ...targetPos })
                });
                const data = await resp.json();
                const latency = (performance.now() - t0).toFixed(1);
                
                document.getElementById('hud-latency').innerText = `${latency} ms`;
                document.getElementById('hud-error').innerText = `${data.error_mm} mm`;

                jointValues = data.q_deg;
                updateRobot3DMesh();
                updateTelemetryUI();
            } catch (err) {
                console.error("Python API Error:", err);
            } finally {
                isSyncing = false;
            }
        }

        function updateTargetFromSliders() {
            targetPos.x = parseFloat(document.getElementById('slider-target-x').value);
            targetPos.y = parseFloat(document.getElementById('slider-target-y').value);
            targetPos.z = parseFloat(document.getElementById('slider-target-z').value);

            document.getElementById('val-target-x').innerText = `${targetPos.x >= 0 ? '+' : ''}${targetPos.x.toFixed(2)} m`;
            document.getElementById('val-target-y').innerText = `${targetPos.y >= 0 ? '+' : ''}${targetPos.y.toFixed(2)} m`;
            document.getElementById('val-target-z').innerText = `${targetPos.z >= 0 ? '+' : ''}${targetPos.z.toFixed(2)} m`;

            targetMarker.position.set(targetPos.x, targetPos.y, targetPos.z);
            syncPythonIK();
        }

        function onFkSliderChange(idx) {
            if (currentMode !== 'fk') return;
            jointValues[idx] = parseFloat(document.getElementById(`slider-q${idx+1}`).value);
            updateRobot3DMesh();
            updateTelemetryUI();
        }

        function onRobotTypeChange(type) {
            activeRobotType = type;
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

            if (mode === 'ik') syncPythonIK();
        }

        function setAutoPath(type) {
            autoPathType = type;
            ['off', 'lissajous', 'circle', 'box'].forEach(t => {
                const btn = document.getElementById(`btn-path-${t}`);
                if (btn) {
                    btn.className = t === type 
                        ? 'py-1.5 text-xs rounded-lg bg-blue-600 text-white border border-blue-400 font-medium shadow-md transition'
                        : 'py-1.5 text-xs rounded-lg bg-slate-200 dark:bg-slate-800 text-slate-700 dark:text-slate-300 hover:bg-slate-300 dark:hover:bg-slate-700 transition';
                }
            });
        }

        function animate() {
            requestAnimationFrame(animate);

            if (currentMode === 'ik') {
                if (autoPathType !== 'off') {
                    autoPathTime += 0.015;
                    if (activeRobotType === 'scara') {
                        if (autoPathType === 'lissajous') {
                            targetPos.x = 0.30 * Math.sin(autoPathTime);
                            targetPos.z = 0.30 * Math.cos(autoPathTime);
                            targetPos.y = 0.20 + 0.10 * Math.abs(Math.sin(3 * autoPathTime));
                        } else if (autoPathType === 'circle') {
                            targetPos.x = 0.32 * Math.cos(autoPathTime);
                            targetPos.z = 0.32 * Math.sin(autoPathTime);
                            targetPos.y = 0.18;
                        } else if (autoPathType === 'box') {
                            const phase = (autoPathTime % 4);
                            if (phase < 1) { targetPos.x = -0.20 + 0.4 * phase; targetPos.z = 0.20; targetPos.y = 0.10; }
                            else if (phase < 2) { targetPos.x = 0.20; targetPos.z = 0.20 + 0.2 * (phase - 1); targetPos.y = 0.25; }
                            else if (phase < 3) { targetPos.x = 0.20 - 0.4 * (phase - 2); targetPos.z = 0.40; targetPos.y = 0.10; }
                            else { targetPos.x = -0.20; targetPos.z = 0.40 - 0.2 * (phase - 3); targetPos.y = 0.25; }
                        }
                    } else {
                        if (autoPathType === 'lissajous') {
                            targetPos.x = 0.35 * Math.sin(autoPathTime);
                            targetPos.y = 0.40 + 0.15 * Math.cos(2 * autoPathTime);
                            targetPos.z = 0.30 + 0.20 * Math.sin(3 * autoPathTime);
                        } else if (autoPathType === 'circle') {
                            targetPos.x = 0.35 * Math.cos(autoPathTime);
                            targetPos.y = 0.45;
                            targetPos.z = 0.35 * Math.sin(autoPathTime);
                        } else if (autoPathType === 'box') {
                            const phase = (autoPathTime % 4);
                            if (phase < 1) { targetPos.x = -0.25 + 0.5 * phase; targetPos.z = 0.25; }
                            else if (phase < 2) { targetPos.x = 0.25; targetPos.z = 0.25 + 0.3 * (phase - 1); }
                            else if (phase < 3) { targetPos.x = 0.25 - 0.5 * (phase - 2); targetPos.z = 0.55; }
                            else { targetPos.x = -0.25; targetPos.z = 0.55 - 0.3 * (phase - 3); }
                            targetPos.y = 0.40;
                        }
                    }

                    document.getElementById('slider-target-x').value = targetPos.x;
                    document.getElementById('slider-target-y').value = targetPos.y;
                    document.getElementById('slider-target-z').value = targetPos.z;

                    document.getElementById('val-target-x').innerText = `${targetPos.x >= 0 ? '+' : ''}${targetPos.x.toFixed(2)} m`;
                    document.getElementById('val-target-y').innerText = `${targetPos.y >= 0 ? '+' : ''}${targetPos.y.toFixed(2)} m`;
                    document.getElementById('val-target-z').innerText = `${targetPos.z >= 0 ? '+' : ''}${targetPos.z.toFixed(2)} m`;
                }
                syncPythonIK();
            }

            targetMarker.position.set(targetPos.x, targetPos.y, targetPos.z);
            controls.update();
            renderer.render(scene, camera);
        }

        function onWindowResize() {
            camera.aspect = window.innerWidth / window.innerHeight;
            camera.updateProjectionMatrix();
            renderer.setSize(window.innerWidth, window.innerHeight);
        }

        window.onload = () => {
            init3D();
            updateTargetFromSliders();
        };
    </script>
</body>
</html>
"""

# ==============================================================================
# 3. HTTP SERVER & MULTI-ROBOT API ROUTER
# ==============================================================================

class KinematicsRequestHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ["/", "/index.html"]:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_CONTENT.encode("utf-8"))
        else:
            self.send_error(404, "Endpoint Not Found")

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/api/ik":
            content_length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(content_length)
            try:
                data = json.loads(body.decode("utf-8"))
                robot_type = data.get("robot_type", "scara")
                target = Vec3(data.get("x", 0.26), data.get("y", 0.20), data.get("z", 0.30))

                if robot_type == "scara":
                    result = engine_scara.solve_ik(target)
                else:
                    result = engine_6dof.solve_ik(target)
                
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps(result).encode("utf-8"))
            except Exception as e:
                self.send_error(400, f"Invalid Request Body: {str(e)}")
        else:
            self.send_error(404, "API Endpoint Not Found")


def run_server(port: int = 8000):
    server_address = ("", port)
    httpd = http.server.HTTPServer(server_address, KinematicsRequestHandler)
    url = f"http://localhost:{port}"
    print("\n" + "=" * 70)
    print(" MULTI-ROBOT KINEMATICS VISUALIZER (DYNAMIC LIGHT/DARK THEMES)")
    print("=" * 70)
    print(f" [✓] Python Kinematics Server Running at: {url}")
    print(f" [✓] Embedded HTML/Three.js Visualizer ready in browser")
    print(" Press Ctrl+C to terminate the server.\n")

    webbrowser.open(url)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[!] Server shutting down cleanly.")
        sys.exit(0)


if __name__ == "__main__":
    run_server()