"""Path interference check: the straight joint-space move between two poses.

Checking only the target of a hardware move misses a move that swings the arm
*through* the floor or itself. ``first_collision`` samples the straight line
in joint space from the current command to the target and returns the first
sample where ``collision.check`` finds a contact (SAFETY.md rule 7).

The line is a model of the motion, not a guarantee. The session synchronizes
hardware moves (``session.robot_session.synchronized_speeds``): every joint
gets the ``vel_max`` that makes it arrive together with the slowest one, so
the cruise follows the line. The device still ramps each joint at its own
configured acceleration, so the real path bends off the line while speeding
up and slowing down. In FakeDevice's motion model that bend (joint space) is
at most about 0.4° (two_link_arm) and 1.5° (articulated) at the 25 %
first-motion speed, under the 2° sampling step; it grows about with the
square of the speed, to about 5° and 16° at full speed
(``test_sync_moves.py``). This check doesn't add a margin for that.

**Sampling.** At most ``REVOLUTE_STEP`` (2°) per revolute or continuous joint
and ``PRISMATIC_STEP`` (2 mm) per prismatic joint between two samples; the
joint that changes most sets the count. Both ends are samples. A sample's
``at`` is its fraction of the move, 0 at the start and 1 at the target.

**Same answer as ``check``, faster.** Calling ``check`` at every sample of a
90° move of the 6-joint arm takes about 100 ms. This module runs the same
check on a block of samples at once, with the same per-model plan (parts,
surface samples, pair list), the same broad phase (bounding spheres, then
sphere against box) and the same point test (``ShapeTable.inside``, shrunk by
``COLL_TOL``), so it finds the pairs ``check`` finds, in the same order
(``test_path_collision.py`` compares the two at the v4 sweep poses). What is
cheaper only skips work whose answer is known:

- a pair whose links no changed joint separates (or a part no changed joint
  moves, for the floor) keeps its start result, so it is checked once;
- a sample of one part can only be inside another part if it is inside that
  part's bounding box (``shapes.bounding_box`` holds the solid): first the
  whole part's box, then a cell of nearby samples (``_CELL`` grid, with a
  bounding sphere), then each sample is tested against the box before the
  shape test;
- the search stops at the first block (``_BLOCK`` samples) with a contact.

Pure: the only state is the cells, built once per plan and cached like the
plan itself (plans are immutable).

**Contacts at the start.** With ``ignore_start=True``, a pair that already
touches at the start sample is ignored along the path: the arm may leave a
contact it is in (say it was enabled resting on the floor), but not make a
new one. The session uses this; the target itself is checked in full.
"""

from __future__ import annotations

import math
import weakref
from collections.abc import Sequence
from typing import NamedTuple

import numpy as np

from robotic_simulator.collision.checker import FLOOR, CollisionPair, _Plan, _plan
from robotic_simulator.collision.shapes import COLL_TOL
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.robot import RobotModel

REVOLUTE_STEP = math.radians(2.0)
"""Largest change of a revolute (or continuous) joint between two samples, rad."""
PRISMATIC_STEP = 0.002
"""Largest change of a prismatic joint between two samples, m."""

_BLOCK = 16
"""Path samples checked together; a hit in a block ends the search."""
_CELL = 0.04
"""Grid size (m) that groups a part's surface samples for the narrow phase."""
_SLACK = 1e-9
"""m, so rounding in the bounding-box filters can only let more samples through."""
_STEP_SLACK = 1e-9
"""So a move of exactly 90° takes 45 steps, not 46."""

_Hit = tuple[int, int]
"""Part indices (i, j) with i < j, or (i, -1) for part i on the floor."""


class PathCollision(NamedTuple):
    """The first colliding sample of a path."""

    at: float
    """Fraction of the move, 0 (start) to 1 (target)."""
    pairs: tuple[CollisionPair, ...]
    """What touches there, in ``check``'s order (without contacts ignored at the start)."""


def path_steps(model: RobotModel, q_from: Sequence[float], q_to: Sequence[float]) -> int:
    """Number of steps between ``q_from`` and ``q_to``; the path has one more sample."""
    joints = model.moving_joints
    if not len(q_from) == len(q_to) == len(joints):
        raise ValueError(
            f"'{model.name}' has {len(joints)} moving joints, "
            f"got {len(q_from)} and {len(q_to)} values"
        )
    steps = 0
    for joint, a, b in zip(joints, q_from, q_to, strict=True):
        if not (math.isfinite(a) and math.isfinite(b)):
            raise ValueError(f"{joint.name}: the joint values must be finite")
        step = PRISMATIC_STEP if joint.type == "prismatic" else REVOLUTE_STEP
        steps = max(steps, math.ceil(abs(b - a) / step - _STEP_SLACK))
    return steps


def path_samples(model: RobotModel, q_from: Sequence[float], q_to: Sequence[float]) -> np.ndarray:
    """(n + 1, J) joint vectors from ``q_from`` to ``q_to``, both included."""
    n = path_steps(model, q_from, q_to)
    a = np.asarray(q_from, dtype=float)
    b = np.asarray(q_to, dtype=float)
    if n == 0:
        return a[None, :].copy()
    t = np.arange(n + 1, dtype=float) / n
    out = a + t[:, None] * (b - a)
    out[-1] = b  # exactly the target, whatever the rounding
    return out


def first_collision(
    model: RobotModel,
    q_from: Sequence[float],
    q_to: Sequence[float],
    *,
    ignore_start: bool = False,
) -> PathCollision | None:
    """The first sample of the straight move ``q_from`` -> ``q_to`` that collides, or None.

    ``ignore_start``: pairs touching at ``q_from`` don't count (see the module doc).
    """
    qs = path_samples(model, q_from, q_to)
    plan = _plan(model)
    if not plan.parts:
        return None
    n = len(qs) - 1
    start = _block_hits(model, plan, qs[:1], _everything(plan))[0]
    if start and not ignore_start:
        return PathCollision(0.0, _pairs(plan, start))
    # A pair with no changed joint between its links keeps its start result all
    # the way: clear, or touching and ignored. Only the others are checked.
    moving = _moving(model, plan, qs[0], qs[-1])
    for first in range(1, len(qs), _BLOCK):
        block = _block_hits(model, plan, qs[first : first + _BLOCK], moving)
        for k, hits in enumerate(block):
            if new := hits - start:
                return PathCollision((first + k) / n, _pairs(plan, new))
    return None


def sample_hits(
    model: RobotModel, qs: Sequence[Sequence[float]]
) -> list[tuple[CollisionPair, ...]]:
    """What touches at each pose of ``qs``, as ``check`` reports it (to test this module)."""
    plan = _plan(model)
    if not plan.parts or not len(qs):
        return [() for _ in qs]
    block = _block_hits(model, plan, np.asarray(qs, dtype=float), _everything(plan))
    return [_pairs(plan, hits) for hits in block]


# ---------------------------------------------------------------------------
# The check on a block of samples
# ---------------------------------------------------------------------------
class _Select(NamedTuple):
    """What to check: pairs (indices into the plan's pair list) and parts on the floor."""

    pairs: np.ndarray
    floor: tuple[int, ...]


def _everything(plan: _Plan) -> _Select:
    return _Select(np.arange(len(plan.pair_i)), plan.floor_parts)


def _moving(model: RobotModel, plan: _Plan, q_from: np.ndarray, q_to: np.ndarray) -> _Select:
    """The pairs and floor parts whose relative pose changes between ``q_from`` and ``q_to``."""
    index = {name: k for k, name in enumerate(model.joint_order)}
    changed = {k for k in range(len(index)) if q_from[k] != q_to[k]}
    up = {j.child: j for j in model.joints}

    def chain(link: str) -> frozenset[int]:
        """The changed joints between the base and ``link``."""
        out: set[int] = set()
        while link in up:
            k = index.get(up[link].name)
            if k in changed:
                out.add(k)
            link = up[link].parent
        return frozenset(out)

    chains = {name: chain(name) for name in {p.link for p in plan.parts}}
    links = [chains[p.link] for p in plan.parts]
    pairs = [
        k
        for k, (i, j) in enumerate(zip(plan.pair_i, plan.pair_j, strict=True))
        if links[i] != links[j]  # some changed joint lies between the two links
    ]
    floor = tuple(i for i in plan.floor_parts if links[i])
    return _Select(np.array(pairs, dtype=np.intp), floor)


def _order(hit: _Hit) -> tuple[int, int, int]:
    """``check``'s order: part pairs by (i, j), then the floor by part."""
    i, j = hit
    return (1, i, 0) if j < 0 else (0, i, j)


def _pairs(plan: _Plan, hits: set[_Hit]) -> tuple[CollisionPair, ...]:
    out = []
    for i, j in sorted(hits, key=_order):
        a = plan.parts[i]
        if j < 0:
            out.append(CollisionPair(a.name, FLOOR, a.link, FLOOR))
        else:
            b = plan.parts[j]
            out.append(CollisionPair(a.name, b.name, a.link, b.link))
    return tuple(out)


def _block_hits(model: RobotModel, plan: _Plan, qs: np.ndarray, select: _Select) -> list[set[_Hit]]:
    """The touching pairs among ``select`` at every pose of ``qs`` ((S, J)), as part indices."""
    s_count = len(qs)
    names = list(dict.fromkeys(p.link for p in plan.parts))
    of_part = [names.index(p.link) for p in plan.parts]
    links = np.stack(
        [
            np.stack([fk.links[name] for name in names])
            for fk in (forward_kinematics(model, q.tolist()) for q in qs)
        ]
    )  # (S, links, 4, 4)
    world = links[:, of_part] @ plan.locals_  # (S, P, 4, 4)
    rot = world[..., :3, :3]
    pos = world[..., :3, 3]
    centers = np.einsum("spij,pj->spi", rot, plan.centers) + pos
    rot_t = rot.swapaxes(-1, -2)
    inv_pos = -np.einsum("spij,spj->spi", rot_t, pos)
    hits: list[set[_Hit]] = [set() for _ in range(s_count)]

    if len(select.pairs):
        # Broad phase, as check: bounding spheres overlap ...
        pair_i, pair_j = plan.pair_i[select.pairs], plan.pair_j[select.pairs]
        d = np.linalg.norm(centers[:, pair_i] - centers[:, pair_j], axis=-1)
        s_near, k_near = np.nonzero(d <= plan.pair_reach[select.pairs])
        i_s, j_s = pair_i[k_near], pair_j[k_near]
        # ... and one part's sphere reaches the other's box (each direction).
        a_in_b = _sphere_reaches_box(plan, centers, rot_t, inv_pos, s_near, i_s, j_s)
        b_in_a = _sphere_reaches_box(plan, centers, rot_t, inv_pos, s_near, j_s, i_s)
        k_ab, k_ba = np.nonzero(a_in_b)[0], np.nonzero(b_in_a)[0]
        cand = np.concatenate([k_ab, k_ba])
        touching = _samples_inside(
            plan,
            rot,
            pos,
            rot_t,
            inv_pos,
            s=s_near[cand],
            a=np.concatenate([i_s[k_ab], j_s[k_ba]]),
            b=np.concatenate([j_s[k_ab], i_s[k_ba]]),
        )
        for k in np.unique(cand[touching]):
            hits[int(s_near[k])].add((int(i_s[k]), int(j_s[k])))

    for i in select.floor:
        low = np.nonzero(centers[:, i, 2] - plan.radii[i] <= 0)[0]
        if not len(low):
            continue
        row = world[low, i, 2]  # (m, 4): the world z row of the part frame
        z = plan.parts[i].samples @ row[:, :3].T + row[:, 3]  # (N, m)
        for s in low[np.any(z < -COLL_TOL, axis=0)]:
            hits[int(s)].add((i, -1))
    return hits


def _sphere_reaches_box(
    plan: _Plan,
    centers: np.ndarray,
    rot_t: np.ndarray,
    inv_pos: np.ndarray,
    s: np.ndarray,
    a: np.ndarray,
    b: np.ndarray,
) -> np.ndarray:
    """For (sample, a, b): does the bounding sphere of a reach the bounding box of b?"""
    c = np.einsum("kij,kj->ki", rot_t[s, b], centers[s, a]) + inv_pos[s, b]
    gap = np.maximum(plan.los[b] - c, 0.0) + np.maximum(c - plan.his[b], 0.0)
    return np.einsum("ki,ki->k", gap, gap) <= plan.radii[a] ** 2


def _samples_inside(
    plan: _Plan,
    rot: np.ndarray,
    pos: np.ndarray,
    rot_t: np.ndarray,
    inv_pos: np.ndarray,
    *,
    s: np.ndarray,
    a: np.ndarray,
    b: np.ndarray,
) -> np.ndarray:
    """For directed (sample, a, b): is any surface sample of part a inside part b?"""
    out = np.zeros(len(a), dtype=bool)
    if not len(a):
        return out
    cells = _cells(plan)
    # a's frame -> b's frame, once per candidate: R = Rb^T Ra, t = Rb^T pa - Rb^T pb.
    rel_rot = rot_t[s, b] @ rot[s, a]  # (K, 3, 3)
    rel_pos = np.einsum("kij,kj->ki", rot_t[s, b], pos[s, a]) + inv_pos[s, b]
    lo = plan.los[b] - _SLACK
    hi = plan.his[b] + _SLACK
    # A sample outside b's bounding box can't be inside b. First a's whole box:
    # its extent in b's frame must overlap b's box.
    half = (plan.his[a] - plan.los[a]) / 2
    mid = np.einsum("kij,kj->ki", rel_rot, (plan.his[a] + plan.los[a]) / 2) + rel_pos
    extent = np.einsum("kij,kj->ki", np.abs(rel_rot), half)
    keep = np.nonzero(np.all((mid + extent >= lo) & (mid - extent <= hi), axis=1))[0]
    # Then cells: per part of a, every cell into b's frame of every candidate at once.
    rows: list[np.ndarray] = []
    found: list[np.ndarray] = []
    for part in np.unique(a[keep]):
        ks = keep[a[keep] == part]
        first = int(cells.part_start[part])
        span = slice(first, first + int(cells.part_count[part]))
        c = rel_rot[ks] @ cells.center[span].T + rel_pos[ks, :, None]  # (m, 3, cells)
        r = cells.radius[span]
        reach = (c + r >= lo[ks, :, None]) & (c - r <= hi[ks, :, None])
        m_idx, c_idx = np.nonzero(np.all(reach, axis=1))
        rows.append(ks[m_idx])
        found.append(first + c_idx)
    if not rows or not len(row := np.concatenate(rows)):
        return out
    # Then the samples of the cells that reach it.
    rep, idx = _expand(
        cells.sample_start[np.concatenate(found)], cells.sample_count[np.concatenate(found)]
    )
    row = row[rep]
    pts = np.einsum("nij,nj->ni", rel_rot[row], cells.samples[idx]) + rel_pos[row]
    in_box = np.all((pts >= lo[row]) & (pts <= hi[row]), axis=1)
    row, pts = row[in_box], pts[in_box]
    out[np.unique(row[plan.table.inside(b[row], pts)])] = True
    return out


def _expand(start: np.ndarray, count: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The ranges ``start[n] .. start[n] + count[n]`` one after another: (n, index)."""
    which = np.repeat(np.arange(len(start)), count)
    first = np.cumsum(count) - count
    idx = np.repeat(start - first, count) + np.arange(int(count.sum()))
    return which, idx


# ---------------------------------------------------------------------------
# Surface samples by cell, per model
# ---------------------------------------------------------------------------
class _Cells(NamedTuple):
    """Each part's surface samples, grouped by a ``_CELL`` grid in the part frame."""

    samples: np.ndarray
    """The plan's samples, reordered by part, then cell."""
    sample_start: np.ndarray
    sample_count: np.ndarray
    """Per cell: its samples in ``samples``."""
    center: np.ndarray
    radius: np.ndarray
    """Per cell: a sphere (part frame) that holds its samples."""
    part_start: np.ndarray
    part_count: np.ndarray
    """Per part: its cells."""


_CELLS: dict[int, tuple[weakref.ref[_Plan], _Cells]] = {}


def _cells(plan: _Plan) -> _Cells:
    """Built once per plan (plans are immutable, so the cache can't go stale)."""
    key = id(plan)
    cached = _CELLS.get(key)
    if cached is not None and cached[0]() is plan:
        return cached[1]
    cells = _build_cells(plan)
    _CELLS[key] = (weakref.ref(plan, lambda _ref: _CELLS.pop(key, None)), cells)
    return cells


def _build_cells(plan: _Plan) -> _Cells:
    grid = np.floor(plan.samples / _CELL).astype(np.int64)
    keys = np.column_stack([plan.sample_owner, grid])
    order = np.lexsort(keys.T[::-1])
    keys = keys[order]
    samples = plan.samples[order]
    new = np.ones(len(keys), dtype=bool)
    new[1:] = np.any(keys[1:] != keys[:-1], axis=1)
    sample_start = np.nonzero(new)[0]
    sample_count = np.diff(np.append(sample_start, len(keys)))
    center = np.add.reduceat(samples, sample_start, axis=0) / sample_count[:, None]
    dist = np.linalg.norm(samples - np.repeat(center, sample_count, axis=0), axis=1)
    radius = np.maximum.reduceat(dist, sample_start) + _SLACK
    part_count = np.bincount(keys[sample_start, 0], minlength=len(plan.parts))
    return _Cells(
        samples=samples,
        sample_start=sample_start,
        sample_count=sample_count,
        center=center,
        radius=radius,
        part_start=np.cumsum(part_count) - part_count,
        part_count=part_count,
    )


__all__ = [
    "PRISMATIC_STEP",
    "REVOLUTE_STEP",
    "PathCollision",
    "first_collision",
    "path_samples",
    "path_steps",
    "sample_hits",
]
