"""Analytic part shapes for the interference check, ported from the frontend.

The port is deliberately literal (``frontend/src/collision/shapes.ts``): the
same sample points in the same order, the same float32 storage and the same
"strictly inside, shrunk by a tolerance" tests, so the backend and the
browser find exactly the same contacts.

Shapes are three.js-style "Y-axis primitives" in their own part frame:

- ``Box``: centred on the origin, half sizes ``hx, hy, hz``.
- ``Cyl``: along local Y from ``-hy`` to ``+hy``, radius ``r_bot`` at the
  bottom and ``r_top`` at the top, optionally hollow (``r_inner``).
- ``Sphere``: centred on the origin.
- ``Hull``: a rounded, tapered plate. The outline is the tangent hull of a
  circle ``r1`` at (0, 0) and a circle ``r2`` at (0, L) in local XY,
  extruded from ``-hz`` to ``+hz`` along Z, with optional round holes.
- ``Capsule`` (0.2, ADR-0021): the points within ``r`` of the segment from
  (0, -hy, 0) to (0, hy, 0): a cylinder with hemispherical ends, along Y.

``checker.py`` turns robot-description shapes (cylinder along Z, hull along
+X) into these with a fixed turn, exactly like ``viewer/buildRobot.ts``.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np

SAMPLE_STEP = 0.012
"""Surface sample spacing (m)."""

COLL_TOL = 0.0015
"""Overlaps smaller than 1.5 mm are ignored (touching faces)."""


@dataclass(frozen=True)
class Box:
    hx: float
    hy: float
    hz: float


@dataclass(frozen=True)
class Cyl:
    r_top: float
    r_bot: float
    hy: float
    r_inner: float = 0.0


@dataclass(frozen=True)
class Sphere:
    r: float


@dataclass(frozen=True)
class Hole:
    x: float
    y: float
    r: float


@dataclass(frozen=True)
class Hull:
    r1: float
    r2: float
    length: float
    hz: float
    holes: tuple[Hole, ...] = ()
    ca: float = field(init=False)
    sa: float = field(init=False)

    def __post_init__(self) -> None:
        a = math.asin((self.r1 - self.r2) / self.length)
        object.__setattr__(self, "ca", math.cos(a))
        object.__setattr__(self, "sa", math.sin(a))


@dataclass(frozen=True)
class Capsule:
    r: float
    hy: float
    """Half the distance between the two hemisphere centres."""


PartShape = Box | Cyl | Sphere | Hull | Capsule


# ---------------------------------------------------------------------------
# Inside tests (vectorised over points)
# ---------------------------------------------------------------------------
_BOX, _CYL, _SPHERE, _HULL, _CAPSULE = range(5)


class ShapeTable:
    """Many shapes as arrays, so points against many shapes is one numpy pass.

    ``params`` rows hold, by kind: box ``hx hy hz``; cylinder
    ``r_top r_bot hy r_inner``; sphere ``r``; hull ``r1 r2 L hz ca sa``;
    capsule ``r hy``.
    Hull holes are padded with radius ``-inf`` (never excludes a point).
    """

    def __init__(self, shapes: Sequence[PartShape]) -> None:
        n = len(shapes)
        n_holes = max((len(s.holes) for s in shapes if isinstance(s, Hull)), default=0)
        self.kind = np.zeros(n, dtype=np.int8)
        self.params = np.zeros((n, 6))
        self.holes = np.zeros((n, n_holes, 3))
        self.holes[:, :, 2] = -np.inf
        for k, s in enumerate(shapes):
            if isinstance(s, Box):
                self.kind[k], self.params[k, :3] = _BOX, (s.hx, s.hy, s.hz)
            elif isinstance(s, Cyl):
                self.kind[k], self.params[k, :4] = _CYL, (s.r_top, s.r_bot, s.hy, s.r_inner)
            elif isinstance(s, Sphere):
                self.kind[k], self.params[k, 0] = _SPHERE, s.r
            elif isinstance(s, Capsule):
                self.kind[k], self.params[k, :2] = _CAPSULE, (s.r, s.hy)
            else:
                self.kind[k] = _HULL
                self.params[k] = (s.r1, s.r2, s.length, s.hz, s.ca, s.sa)
                for h, hole in enumerate(s.holes):
                    self.holes[k, h] = (hole.x, hole.y, hole.r)

    def inside(self, shape: np.ndarray, p: np.ndarray, tol: float = COLL_TOL) -> np.ndarray:
        """Is point ``p[n]`` (local to shape ``shape[n]``) strictly inside it, shrunk by ``tol``?

        The tests are the frontend's (``insideShape`` in shapes.ts), term for term.
        """
        out = np.zeros(len(p), dtype=bool)
        kinds = self.kind[shape]
        for kind in np.unique(kinds):
            sel = np.nonzero(kinds == kind)[0]
            q = self.params[shape[sel]].T
            x, y, z = p[sel, 0], p[sel, 1], p[sel, 2]
            if kind == _BOX:
                hx, hy, hz = q[0], q[1], q[2]
                ok = (np.abs(x) < hx - tol) & (np.abs(y) < hy - tol) & (np.abs(z) < hz - tol)
            elif kind == _CYL:
                r_top, r_bot, hy, r_inner = q[0], q[1], q[2], q[3]
                r = r_bot + ((r_top - r_bot) * (y + hy)) / (2 * hy)
                rr = np.hypot(x, z)
                ok = (np.abs(y) < hy - tol) & (rr < r - tol)
                ok &= (r_inner == 0) | (rr > r_inner + tol)
            elif kind == _SPHERE:
                ok = np.sqrt(x * x + y * y + z * z) < q[0] - tol
            elif kind == _CAPSULE:
                dy = np.maximum(np.abs(y) - q[1], 0.0)
                ok = np.sqrt(x * x + dy * dy + z * z) < q[0] - tol
            else:
                r1, r2, length, hz, ca, sa = q
                dy = y - length
                band = (y >= r1 * sa) & (y <= length + r2 * sa)
                sides = (ca * x + sa * y < r1 - tol) & (-ca * x + sa * y < r1 - tol)
                in_2d = (
                    (x * x + y * y < (r1 - tol) * (r1 - tol))
                    | (x * x + dy * dy < (r2 - tol) * (r2 - tol))
                    | (band & sides)
                )
                holes = self.holes[shape[sel]]  # (m, H, 3)
                gap = np.hypot(x[:, None] - holes[:, :, 0], y[:, None] - holes[:, :, 1])
                ok = (np.abs(z) < hz - tol) & in_2d & np.all(gap > holes[:, :, 2] + tol, axis=1)
            out[sel] = ok
        return out


def inside(s: PartShape, p: np.ndarray, tol: float = COLL_TOL) -> np.ndarray:
    """For (N, 3) local points: is each strictly inside the shape shrunk by ``tol``?"""
    return ShapeTable([s]).inside(np.zeros(len(p), dtype=np.intp), p, tol)


def _in_hull_2d_scalar(s: Hull, x: float, y: float, tol: float) -> bool:
    for h in s.holes:
        if math.hypot(x - h.x, y - h.y) <= h.r + tol:
            return False
    r1 = s.r1 - tol
    r2 = s.r2 - tol
    if x * x + y * y < r1 * r1:
        return True
    if x * x + (y - s.length) * (y - s.length) < r2 * r2:
        return True
    if y < s.r1 * s.sa or y > s.length + s.r2 * s.sa:
        return False
    return s.ca * x + s.sa * y < s.r1 - tol and -s.ca * x + s.sa * y < s.r1 - tol


# ---------------------------------------------------------------------------
# Bounding spheres (broad phase)
# ---------------------------------------------------------------------------
_MARGIN = 1e-6
"""Slack for the float32 rounding of the samples (m)."""


def bounding_box(s: PartShape) -> tuple[np.ndarray, np.ndarray]:
    """Local corners ``(lo, hi)`` of a box that contains the whole solid and its samples."""
    if isinstance(s, Box):
        h = np.array([s.hx, s.hy, s.hz])
    elif isinstance(s, Cyl):
        r = max(s.r_top, s.r_bot)
        h = np.array([r, s.hy, r])
    elif isinstance(s, Sphere):
        h = np.array([s.r, s.r, s.r])
    elif isinstance(s, Capsule):
        h = np.array([s.r, s.hy + s.r, s.r])
    else:
        rmax = max(s.r1, s.r2)
        lo = np.array([-rmax, -s.r1, -s.hz]) - _MARGIN
        hi = np.array([rmax, s.length + s.r2, s.hz]) + _MARGIN
        return lo, hi
    return -h - _MARGIN, h + _MARGIN


def bounding_sphere(s: PartShape) -> tuple[np.ndarray, float]:
    """A local centre and radius that contain the whole solid and its samples."""
    if isinstance(s, Box):
        return np.zeros(3), math.sqrt(s.hx**2 + s.hy**2 + s.hz**2) + _MARGIN
    if isinstance(s, Cyl):
        return np.zeros(3), math.hypot(max(s.r_top, s.r_bot), s.hy) + _MARGIN
    if isinstance(s, Sphere):
        return np.zeros(3), s.r + _MARGIN
    if isinstance(s, Capsule):
        return np.zeros(3), s.hy + s.r + _MARGIN
    lo, hi = bounding_box(s)
    return (lo + hi) / 2, float(np.linalg.norm(hi - lo) / 2)


# ---------------------------------------------------------------------------
# Surface samples
# ---------------------------------------------------------------------------
def _count(length: float, step: float = SAMPLE_STEP) -> int:
    return max(2, math.ceil(length / step) + 1)


def _lin(a: float, b: float, n: int, i: int) -> float:
    return a + ((b - a) * i) / (n - 1)


def hull_outline(r1: float, r2: float, length: float) -> list[tuple[float, float]]:
    """The points of three.js ``hullShape(r1, r2, L).getPoints(12)``.

    The shape is: a line up the right side, an arc of ``r2`` over the top, a
    line down the left side and an arc of ``r1`` under the bottom. Lines give
    their two ends, arcs 25 points; three.js adds a joining line when an arc
    doesn't start exactly where the path is, and drops consecutive duplicates.
    """
    a = math.asin((r1 - r2) / length)
    ca, sa = math.cos(a), math.sin(a)

    def arc(cx: float, cy: float, r: float, start: float, end: float) -> list[tuple[float, float]]:
        delta = end - start
        two_pi = math.pi * 2
        while delta < 0:
            delta += two_pi
        while delta > two_pi:
            delta -= two_pi
        out = []
        for d in range(25):
            t = d / 24
            angle = start + t * delta
            out.append((cx + r * math.cos(angle), cy + r * math.sin(angle)))
        return out

    curves: list[list[tuple[float, float]]] = []
    current = (r1 * ca, r1 * sa)

    def line_to(x: float, y: float) -> None:
        nonlocal current
        curves.append([current, (x, y)])
        current = (x, y)

    def absarc(cx: float, cy: float, r: float, start: float, end: float) -> None:
        nonlocal current
        pts = arc(cx, cy, r, start, end)
        if curves and pts[0] != current:
            line_to(*pts[0])
        curves.append(pts)
        current = pts[-1]

    line_to(r2 * ca, length + r2 * sa)
    absarc(0, length, r2, a, math.pi - a)
    line_to(-r1 * ca, r1 * sa)
    absarc(0, 0, r1, math.pi - a, 2 * math.pi + a)

    points: list[tuple[float, float]] = []
    for pts in curves:
        for p in pts:
            if points and points[-1] == p:
                continue
            points.append(p)
    return points


def sample_shape(s: PartShape) -> np.ndarray:
    """(N, 3) points on the surface, in the local frame, rounded to float32 like the frontend."""
    pts: list[tuple[float, float, float]] = []
    if isinstance(s, Box):
        h = (s.hx, s.hy, s.hz)
        for ax in range(3):
            u = (ax + 1) % 3
            v = (ax + 2) % 3
            nu = _count(2 * h[u])
            nv = _count(2 * h[v])
            for sg in (-1, 1):
                for i in range(nu):
                    for j in range(nv):
                        p = [0.0, 0.0, 0.0]
                        p[ax] = sg * h[ax]
                        p[u] = _lin(-h[u], h[u], nu, i)
                        p[v] = _lin(-h[v], h[v], nv, j)
                        pts.append((p[0], p[1], p[2]))
    elif isinstance(s, Cyl):

        def ring(y: float, r: float) -> None:
            if r <= 1e-6:
                pts.append((0.0, y, 0.0))
                return
            na = max(10, math.ceil((2 * math.pi * r) / SAMPLE_STEP))
            for k in range(na):
                t = (2 * math.pi * k) / na
                pts.append((r * math.cos(t), y, r * math.sin(t)))

        ny = _count(2 * s.hy)
        for i in range(ny):
            y = _lin(-s.hy, s.hy, ny, i)
            r = s.r_bot + ((s.r_top - s.r_bot) * (y + s.hy)) / (2 * s.hy)
            ring(y, r)
            if s.r_inner:
                ring(y, s.r_inner)
        for y, r in ((-s.hy, s.r_bot), (s.hy, s.r_top)):
            r0 = s.r_inner or 0.0
            for f in (0, 0.33, 0.66):
                ring(y, r0 + (r - r0) * f)
    elif isinstance(s, Capsule):
        # Rings along the straight part, then each end's hemisphere in rings of
        # latitude from its pole down to (not including) the equator.
        def capsule_ring(y: float, r: float) -> None:
            if r <= 1e-6:
                pts.append((0.0, y, 0.0))
                return
            na = max(10, math.ceil((2 * math.pi * r) / SAMPLE_STEP))
            for k in range(na):
                t = (2 * math.pi * k) / na
                pts.append((r * math.cos(t), y, r * math.sin(t)))

        ny = _count(2 * s.hy)
        for i in range(ny):
            capsule_ring(_lin(-s.hy, s.hy, ny, i), s.r)
        n_lat = max(2, math.ceil((math.pi / 2 * s.r) / SAMPLE_STEP))
        for i in range(n_lat):
            phi = (math.pi / 2 * i) / n_lat
            for sign in (1, -1):
                capsule_ring(sign * (s.hy + s.r * math.cos(phi)), s.r * math.sin(phi))
    elif isinstance(s, Sphere):
        n_lat = max(4, math.ceil((math.pi * s.r) / SAMPLE_STEP))
        for i in range(n_lat + 1):
            phi = (math.pi * i) / n_lat
            y = s.r * math.cos(phi)
            rr = s.r * math.sin(phi)
            if rr <= 1e-6:
                pts.append((0.0, y, 0.0))
                continue
            na = max(6, math.ceil((2 * math.pi * rr) / SAMPLE_STEP))
            for k in range(na):
                t = (2 * math.pi * k) / na
                pts.append((rr * math.cos(t), y, rr * math.sin(t)))
    else:
        nz = _count(2 * s.hz)
        outline = hull_outline(s.r1, s.r2, s.length)
        for i in range(nz):
            z = _lin(-s.hz, s.hz, nz, i)
            pts.extend((x, y, z) for x, y in outline)
        rmax = max(s.r1, s.r2)
        cap_step = 0.02
        # Accumulated steps, as the frontend's `x += capStep` loops.
        x = -rmax
        while x <= rmax:
            y = -s.r1
            while y <= s.length + s.r2:
                if _in_hull_2d_scalar(s, x, y, 0):
                    pts.append((x, y, -s.hz))
                    pts.append((x, y, s.hz))
                y += cap_step
            x += cap_step
        for h in s.holes:
            na = max(10, math.ceil((2 * math.pi * h.r) / SAMPLE_STEP))
            for i in range(nz):
                z = _lin(-s.hz, s.hz, nz, i)
                for k in range(na):
                    t = (2 * math.pi * k) / na
                    pts.append((h.x + h.r * math.cos(t), h.y + h.r * math.sin(t), z))
    return np.asarray(pts, dtype=np.float32).astype(np.float64).reshape(-1, 3)
