"""Small 3D math helpers, copied verbatim from the v4 prototype.

Source: ``legacy/v4/robot_visualizer_4.py`` (``Vec3``, ``Mat4``, ``clamp``,
``wrap_angle``, ``solve_linear``). v4 conventions are kept: Y-up, metres,
radians. Phase 1.5 Step 2 moves to Z-up (ADR-0002); Step 3 replaces this with
numpy-backed transforms.
"""

import math
from typing import Dict, List, Optional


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
        return Mat4(
            [
                [1.0, 0.0, 0.0, float(x)],
                [0.0, 1.0, 0.0, float(y)],
                [0.0, 0.0, 1.0, float(z)],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )

    @staticmethod
    def rot_y(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4(
            [
                [ct, 0.0, st, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [-st, 0.0, ct, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )

    @staticmethod
    def rot_z(theta: float) -> "Mat4":
        ct, st = math.cos(theta), math.sin(theta)
        return Mat4(
            [
                [ct, -st, 0.0, 0.0],
                [st, ct, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )

    def __matmul__(self, o: "Mat4") -> "Mat4":
        a = self.m
        b = o.m
        return Mat4(
            [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
        )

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
