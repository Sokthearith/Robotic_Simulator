"""Self and floor interference check, driven by the robot description.

A port of the browser's v4 check (``frontend/src/collision/interference.ts``)
for the backend, where it will gate hardware commands (SAFETY.md rule 7).
Every part with ``collide: true`` (box, cylinder, sphere, hull, capsule) is
sampled on its surface; two parts on
different links touch when a sample of one lies more than ``COLL_TOL``
inside the other. A part touches the floor when a sample is more than
``COLL_TOL`` below ``z = 0``.

Which pairs are checked comes from the description's ``collision`` block:
parts on the same link never; links joined by a joint unless
``ignore_adjacent`` is false; ``ignore_pairs`` never; the floor only when
``floor`` is true, and never for the base link.

``check(model, fk)`` is pure. The constant part (the parts, their samples
and the pair list) is built once per model and cached; models are immutable,
so the cache can never go stale (the same pattern as ``kinematics.fk``).
"""

from __future__ import annotations

import weakref
from dataclasses import dataclass

import numpy as np

from robotic_simulator.collision.shapes import (
    COLL_TOL,
    Box,
    Capsule,
    Cyl,
    Hole,
    Hull,
    PartShape,
    ShapeTable,
    Sphere,
    bounding_box,
    bounding_sphere,
    sample_shape,
)
from robotic_simulator.kinematics.fk import FkResult, origin_transform
from robotic_simulator.model.robot import RobotModel, Shape

FLOOR = "floor"


@dataclass(frozen=True)
class CollisionPair:
    """Two parts that touch. For the floor, ``b`` and ``link_b`` are ``"floor"``."""

    a: str
    b: str
    link_a: str
    link_b: str

    def to_json(self) -> dict[str, str]:
        return {"a": self.a, "b": self.b, "link_a": self.link_a, "link_b": self.link_b}


@dataclass(frozen=True)
class CollisionReport:
    pairs: tuple[CollisionPair, ...]

    @property
    def ok(self) -> bool:
        return not self.pairs

    def to_json(self) -> dict[str, object]:
        """The ``collision`` field of the WebSocket ``state`` message."""
        return {"ok": self.ok, "pairs": [p.to_json() for p in self.pairs]}


@dataclass(frozen=True)
class Part:
    name: str
    link: str
    shape: PartShape
    local: np.ndarray
    """(4, 4) part frame in its link frame."""
    samples: np.ndarray
    """(N, 3) surface samples in the part frame."""
    center: np.ndarray
    radius: float
    """Bounding sphere (part frame); it holds the solid and every sample."""
    lo: np.ndarray
    hi: np.ndarray
    """Bounding box corners (part frame)."""


def check(model: RobotModel, fk: FkResult) -> CollisionReport:
    """Which parts of ``model`` touch each other or the floor, at the pose ``fk``."""
    plan = _plan(model)
    parts = plan.parts
    if not parts:
        return CollisionReport(())
    links = np.stack([fk.links[p.link] for p in parts])
    world = links @ plan.locals_  # (P, 4, 4)
    centers = np.einsum("pij,pj->pi", world[:, :3, :3], plan.centers) + world[:, :3, 3]

    # Rigid inverses: (R, t)^-1 = (R^T, -R^T t).
    rot_t = world[:, :3, :3].transpose(0, 2, 1)
    inverse = np.zeros_like(world)
    inverse[:, :3, :3] = rot_t
    inverse[:, :3, 3] = -np.einsum("pij,pj->pi", rot_t, world[:, :3, 3])
    inverse[:, 3, 3] = 1.0

    hits: list[CollisionPair] = []
    if len(plan.pair_i):
        # Broad phase: bounding spheres overlap.
        d = np.linalg.norm(centers[plan.pair_i] - centers[plan.pair_j], axis=1)
        near = np.nonzero(d <= plan.pair_reach)[0]
        i_s, j_s = plan.pair_i[near], plan.pair_j[near]
        # For each direction, can any sample of one part be inside the other?
        # Only if its bounding sphere reaches the other's bounding box.
        a_in_b = _sphere_reaches_box(plan, centers, inverse, i_s, j_s)
        b_in_a = _sphere_reaches_box(plan, centers, inverse, j_s, i_s)
        # Narrow phase, one pass for every directed pair (samples of a, inside b?).
        k_ab, k_ba = np.nonzero(a_in_b)[0], np.nonzero(b_in_a)[0]
        pair_of = np.concatenate([k_ab, k_ba])
        a = np.concatenate([i_s[k_ab], j_s[k_ba]])
        b = np.concatenate([j_s[k_ab], i_s[k_ba]])
        touching = np.zeros(len(near), dtype=bool)
        touching[pair_of[_samples_inside(plan, world, inverse, centers, a, b)]] = True
        for k in np.nonzero(touching)[0]:
            i, j = int(i_s[k]), int(j_s[k])
            hits.append(CollisionPair(parts[i].name, parts[j].name, parts[i].link, parts[j].link))

    for i in plan.floor_parts:
        p = parts[i]
        if centers[i, 2] - p.radius > 0:
            continue
        z = p.samples @ world[i, 2, :3] + world[i, 2, 3]
        if np.any(z < -COLL_TOL):
            hits.append(CollisionPair(p.name, FLOOR, p.link, FLOOR))
    return CollisionReport(tuple(hits))


def collision_parts(model: RobotModel) -> tuple[Part, ...]:
    """The parts the check uses, in the frontend's order."""
    return _plan(model).parts


def _sphere_reaches_box(
    plan: _Plan, centers: np.ndarray, inverse: np.ndarray, a: np.ndarray, b: np.ndarray
) -> np.ndarray:
    """For pairs (a, b): does the bounding sphere of a reach the bounding box of b?"""
    c = np.einsum("kij,kj->ki", inverse[b, :3, :3], centers[a]) + inverse[b, :3, 3]
    gap = np.maximum(plan.los[b] - c, 0.0) + np.maximum(c - plan.his[b], 0.0)
    return np.einsum("ki,ki->k", gap, gap) <= plan.radii[a] ** 2


def _samples_inside(
    plan: _Plan,
    world: np.ndarray,
    inverse: np.ndarray,
    centers: np.ndarray,
    a: np.ndarray,
    b: np.ndarray,
) -> np.ndarray:
    """For directed pairs (a, b): is any sample of part a inside part b? (bool per pair)"""
    if len(a) == 0:
        return np.zeros(0, dtype=bool)
    # Every sample in world coordinates, once.
    own = plan.sample_owner
    ws = np.einsum("nij,nj->ni", world[own, :3, :3], plan.samples) + world[own, :3, 3]
    # The samples of a, once per pair.
    counts = plan.sample_count[a]
    pair = np.repeat(np.arange(len(a)), counts)
    first = np.cumsum(counts) - counts
    idx = np.repeat(plan.sample_start[a] - first, counts) + np.arange(int(counts.sum()))
    pts = ws[idx]
    # A point outside b's bounding sphere can't be inside b.
    bp = b[pair]
    d = pts - centers[bp]
    near = np.einsum("ni,ni->n", d, d) <= plan.radii[bp] ** 2
    pts, pair, bp = pts[near], pair[near], bp[near]
    inv = inverse[bp]
    local = np.einsum("nij,nj->ni", inv[:, :3, :3], pts) + inv[:, :3, 3]
    hit = plan.table.inside(bp, local)
    return np.bincount(pair[hit], minlength=len(a)) > 0


# ---------------------------------------------------------------------------
# The per-model plan
# ---------------------------------------------------------------------------
# Description shape frame -> part frame, as viewer/buildRobot.ts:
# a cylinder's axis (Z) onto Y, a hull's length (+X) onto +Y.
_CYLINDER_TURN = np.array([[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]])
_HULL_TURN = np.array([[0, 1.0, 0, 0], [-1.0, 0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]])


@dataclass(frozen=True)
class _Plan:
    parts: tuple[Part, ...]
    locals_: np.ndarray
    centers: np.ndarray
    pair_i: np.ndarray
    pair_j: np.ndarray
    pair_reach: np.ndarray
    radii: np.ndarray
    los: np.ndarray
    his: np.ndarray
    table: ShapeTable
    samples: np.ndarray
    """Every part's samples, one after another."""
    sample_start: np.ndarray
    sample_count: np.ndarray
    sample_owner: np.ndarray
    """The part of each sample."""
    floor_parts: tuple[int, ...]


_PLANS: dict[int, tuple[weakref.ref[RobotModel], _Plan]] = {}


def _plan(model: RobotModel) -> _Plan:
    key = id(model)
    cached = _PLANS.get(key)
    if cached is not None and cached[0]() is model:
        return cached[1]
    plan = _build_plan(model)
    _PLANS[key] = (weakref.ref(model, lambda _ref: _PLANS.pop(key, None)), plan)
    return plan


def _part_shape(s: Shape) -> tuple[PartShape, np.ndarray | None]:
    p = s.params
    if s.shape == "box":
        x, y, z = p["size"]
        return Box(x / 2, y / 2, z / 2), None
    if s.shape == "cylinder":
        cyl = Cyl(
            p["radius_top"], p["radius_bottom"], p["length"] / 2, p.get("radius_inner") or 0.0
        )
        return cyl, _CYLINDER_TURN
    if s.shape == "sphere":
        return Sphere(p["radius"]), None
    if s.shape == "capsule":  # along Z, like a cylinder
        return Capsule(p["radius"], p["length"] / 2), _CYLINDER_TURN
    if s.shape == "hull":
        holes = tuple(Hole(-h["center"][1], h["center"][0], h["radius"]) for h in p["holes"])
        return Hull(p["r1"], p["r2"], p["length"], p["thickness"] / 2, holes), _HULL_TURN
    raise ValueError(f"shape {s.shape!r} has no collision geometry")


def _build_plan(model: RobotModel) -> _Plan:
    by_name = {link.name: link for link in model.links}
    parts: list[Part] = []

    def add_link(name: str) -> None:
        link = by_name[name]
        for s in (*link.visuals, *link.collisions):
            if not s.collide:
                continue
            shape, turn = _part_shape(s)
            local = origin_transform(s.origin)
            if turn is not None:
                local = local @ turn
            center, radius = bounding_sphere(shape)
            lo, hi = bounding_box(shape)
            label = s.name or f"{name} {s.shape}"
            samples = sample_shape(shape)
            parts.append(Part(label, name, shape, local, samples, center, radius, lo, hi))
        for joint in model.joints:
            if joint.parent == name:
                add_link(joint.child)

    add_link(model.base_link)

    skip: set[frozenset[str]] = {frozenset(p) for p in model.collision.ignore_pairs}
    if model.collision.ignore_adjacent:
        skip |= {frozenset((j.parent, j.child)) for j in model.joints}
    pi, pj = [], []
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            a, b = parts[i].link, parts[j].link
            if a != b and frozenset((a, b)) not in skip:
                pi.append(i)
                pj.append(j)
    pair_i = np.array(pi, dtype=np.intp)
    pair_j = np.array(pj, dtype=np.intp)
    radii = np.array([p.radius for p in parts], dtype=float)
    counts = np.array([len(p.samples) for p in parts], dtype=np.intp)
    floor = (
        tuple(i for i, p in enumerate(parts) if p.link != model.base_link)
        if model.collision.floor
        else ()
    )
    return _Plan(
        parts=tuple(parts),
        locals_=np.stack([p.local for p in parts]) if parts else np.zeros((0, 4, 4)),
        centers=np.stack([p.center for p in parts]) if parts else np.zeros((0, 3)),
        pair_i=pair_i,
        pair_j=pair_j,
        pair_reach=radii[pair_i] + radii[pair_j],
        radii=radii,
        los=np.stack([p.lo for p in parts]) if parts else np.zeros((0, 3)),
        his=np.stack([p.hi for p in parts]) if parts else np.zeros((0, 3)),
        table=ShapeTable([p.shape for p in parts]),
        samples=np.concatenate([p.samples for p in parts]) if parts else np.zeros((0, 3)),
        sample_start=np.cumsum(counts) - counts,
        sample_count=counts,
        sample_owner=np.repeat(np.arange(len(parts)), counts),
        floor_parts=floor,
    )


__all__ = ["FLOOR", "CollisionPair", "CollisionReport", "Part", "check", "collision_parts"]
