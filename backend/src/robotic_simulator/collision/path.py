"""Path interference check: the way between two poses, not only the target.

Checking only the target of a hardware move misses a move that swings the arm
*through* the floor or itself. This module samples the way there and returns
the first sample where ``collision.check`` finds a contact (SAFETY.md rule 7):
``first_collision`` on the straight joint-space line, and
``first_collision_along`` on any samples, such as the predicted motion.

**The predicted motion** (``trajectory_samples``, what the session checks).
The session synchronizes hardware moves
(``session.robot_session.synchronized_speeds``): every joint gets the
``vel_max`` that makes it arrive together with the slowest one, so the cruise
follows the line. The device still ramps each joint at its own configured
acceleration (``SET_POSITION`` can't change it), so the real path bends off
the line while speeding up and slowing down: in FakeDevice's motion model at
most about 0.4° (two_link_arm) and 1.5° (articulated) at the 25 %
first-motion speed, but about 5° and 16° at full speed
(``test_sync_moves.py``). So the session doesn't check the line: it samples
each joint's trapezoid (``move_time``) in time, from rest at the start, with
the speeds and accelerations it is about to send. A clear line can hide a
collision on that motion (``test_path_collision.py``, ``BENT``).

What isn't modelled: the motor's lag behind its trajectory (FakeDevice's
first-order lag trails it by up to ~6° at full speed, but *along* the
predicted path, at most ~0.1° off it, well under the 2° step, so no margin is
added), and a move that starts while the previous one is still running (the
model starts from rest at the last command).

**Sampling.** At most ``REVOLUTE_STEP`` (2°) per revolute or continuous joint
and ``PRISMATIC_STEP`` (2 mm) per prismatic joint between two samples; the
joint that changes most sets the count (on the line; in time, the joint
that is first to move another step sets the next sample). Both ends are
samples. A sample's ``at`` is its fraction of the move, 0 at the start and 1
at the target: of the distance on the line, of the time on the predicted
motion.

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
from robotic_simulator.collision.shapes import _MARGIN as _MARGIN_OF_BOX
from robotic_simulator.collision.shapes import COLL_TOL, Hull, PartShape, bounding_box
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
_STEP_SHRINK = 1e-9
"""Relative: a trajectory step aims a little short, so rounding can't take it past 2°."""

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

    The geometric line (``path_samples``); ``at`` is the fraction of the way,
    sample k of n at k / n. The session checks the predicted motion instead
    (``first_collision_along`` on ``trajectory_samples``).
    ``ignore_start``: pairs touching at ``q_from`` don't count (see the module doc).
    """
    qs = path_samples(model, q_from, q_to)
    return first_collision_along(model, qs, ignore_start=ignore_start)


def first_collision_along(
    model: RobotModel,
    qs: np.ndarray | Sequence[Sequence[float]],
    at: np.ndarray | Sequence[float] | None = None,
    *,
    ignore_start: bool = False,
) -> PathCollision | None:
    """The first of the poses ``qs`` ((n + 1, J), in order) that collides, or None.

    ``qs[0]`` is the start. A hit reports ``at[k]`` for sample k: pass
    ``Trajectory.at`` (the fraction of the move time); without ``at`` it is
    k / n. ``ignore_start``: pairs touching at ``qs[0]`` don't count (see
    the module doc).
    """
    qs = np.asarray(qs, dtype=float)
    if qs.ndim != 2 or not len(qs) or qs.shape[1] != len(model.moving_joints):
        raise ValueError(
            f"'{model.name}' has {len(model.moving_joints)} moving joints, "
            f"got samples of shape {qs.shape}"
        )
    n = len(qs) - 1
    fraction = (
        np.arange(n + 1, dtype=float) / max(n, 1) if at is None else np.asarray(at, dtype=float)
    )
    if fraction.shape != (n + 1,):
        raise ValueError(f"expected {n + 1} values of at, got {fraction.shape}")
    plan = _plan(model)
    if not plan.parts:
        return None
    start = _block_hits(model, plan, qs[:1], _everything(plan))[0]
    if start and not ignore_start:
        return PathCollision(float(fraction[0]), _pairs(plan, start))
    # A pair with no changed joint between its links keeps its start result all
    # the way: clear, or touching and ignored. Only the others are checked.
    moving = _moving(model, plan, qs)
    for first in range(1, len(qs), _BLOCK):
        block = _block_hits(model, plan, qs[first : first + _BLOCK], moving)
        for k, hits in enumerate(block):
            if new := hits - start:
                return PathCollision(float(fraction[first + k]), _pairs(plan, new))
    return None


# ---------------------------------------------------------------------------
# The predicted motion: one trapezoid per joint, all arriving together
# ---------------------------------------------------------------------------
def move_time(distance: float, speed: float, acceleration: float | None) -> float:
    """Seconds a trapezoidal move of ``distance`` takes, cruising at most at ``speed``.

    The profile of DEVICE_PROTOCOL ``SET_POSITION``: speed up at
    ``acceleration``, cruise, slow down at ``acceleration``; a short move never
    reaches ``speed`` (a triangle). ``acceleration=None`` means instant changes
    of speed (``distance / speed``).
    """
    d = abs(distance)
    if acceleration is None:
        return d / speed
    if speed * speed >= acceleration * d:  # never reaches speed
        return 2.0 * math.sqrt(d / acceleration)
    return d / speed + speed / acceleration


class _Profile(NamedTuple):
    """One joint's trapezoid from rest to rest: distance travelled against time."""

    d: float
    """Distance, >= 0."""
    v: float
    """Peak speed: the cruise speed, or sqrt(a d) for a triangle."""
    a: float | None
    """Acceleration; None: instant changes of speed."""
    t_ramp: float
    """Seconds to reach ``v`` (0 without acceleration)."""
    d_ramp: float
    """Distance covered while reaching ``v``."""
    t_end: float
    """Seconds to arrive (``move_time``)."""

    @classmethod
    def of(cls, distance: float, speed: float, acceleration: float | None) -> _Profile:
        d = abs(distance)
        t_end = move_time(d, speed, acceleration)
        if acceleration is None:
            return cls(d, speed, None, 0.0, 0.0, t_end)
        v = min(speed, math.sqrt(acceleration * d))
        t_ramp = v / acceleration
        return cls(d, v, acceleration, t_ramp, v * t_ramp / 2.0, t_end)

    def at(self, t: float) -> float:
        """Distance travelled after ``t`` seconds."""
        if t >= self.t_end:
            return self.d
        if t <= 0.0:
            return 0.0
        if self.a is None:
            return self.v * t
        if t < self.t_ramp:
            return self.a * t * t / 2.0
        if t <= self.t_end - self.t_ramp:
            return min(self.d, self.d_ramp + self.v * (t - self.t_ramp))
        left = self.t_end - t
        return min(self.d, max(0.0, self.d - self.a * left * left / 2.0))

    def time_to(self, s: float) -> float:
        """Seconds until the distance travelled reaches ``s`` (the inverse of ``at``)."""
        if s >= self.d:
            return self.t_end
        if s <= 0.0:
            return 0.0
        if self.a is None:
            return s / self.v
        if s < self.d_ramp:
            return math.sqrt(2.0 * s / self.a)
        if s <= self.d - self.d_ramp:
            return self.t_ramp + (s - self.d_ramp) / self.v
        return self.t_end - math.sqrt(2.0 * (self.d - s) / self.a)


class Trajectory(NamedTuple):
    """Samples of a predicted move, in time."""

    at: np.ndarray
    """(n + 1,) each sample's time as a fraction of ``duration``, 0 to 1."""
    q: np.ndarray
    """(n + 1, J) the joint vectors, ``q_from`` first and ``q_to`` last, exactly."""
    duration: float
    """The move time, s (0 for no move)."""


def trajectory_samples(
    model: RobotModel,
    q_from: Sequence[float],
    q_to: Sequence[float],
    speeds: Sequence[float],
    accelerations: Sequence[float | None],
) -> Trajectory:
    """The predicted move ``q_from`` -> ``q_to`` from rest, sampled in time.

    Each joint follows its own trapezoid (``move_time``): cruise speed
    ``speeds[j]`` (> 0, the ``qd_max`` sent with ``SET_POSITION``) and
    ``accelerations[j]`` (``limits.acceleration``; None: instant). With the
    speeds of ``synchronized_speeds`` they all arrive together (other speeds
    work too: a joint that arrives early then waits there), but a joint
    with a lower acceleration ramps for longer, so the path bends off the
    straight line. The motor's lag behind this trajectory isn't modelled (see
    the module doc).

    From each sample, the next is the first time some joint has moved
    ``REVOLUTE_STEP`` (2°) or ``PRISMATIC_STEP`` (2 mm) more, so no joint
    moves further between two samples. Both ends are samples; ``at`` is the
    fraction of the move time.
    """
    joints = model.moving_joints
    n = len(joints)
    if not len(speeds) == len(accelerations) == n:
        raise ValueError(
            f"'{model.name}' has {n} moving joints, "
            f"got {len(speeds)} speeds and {len(accelerations)} accelerations"
        )
    path_steps(model, q_from, q_to)  # the length and finite checks
    a = np.asarray(q_from, dtype=float)
    b = np.asarray(q_to, dtype=float)
    moving = [k for k in range(n) if b[k] != a[k]]
    for k in moving:
        v, acc = speeds[k], accelerations[k]
        if not (v > 0 and math.isfinite(v)) or (acc is not None and not 0 < acc < math.inf):
            raise ValueError(f"{joints[k].name}: the speed and acceleration must be > 0")
    if not moving:
        return Trajectory(np.zeros(1), a[None, :].copy(), 0.0)
    profiles = [_Profile.of(b[k] - a[k], speeds[k], accelerations[k]) for k in moving]
    steps = [
        (PRISMATIC_STEP if joints[k].type == "prismatic" else REVOLUTE_STEP) * (1 - _STEP_SHRINK)
        for k in moving
    ]
    duration = max(p.t_end for p in profiles)
    times = [0.0]
    done = [0.0] * len(moving)  # distance travelled at the last sample
    while times[-1] < duration:
        # A joint that has arrived sets no next sample: with speeds that aren't
        # synchronized it arrives early, and its time_to would be in the past.
        t = min(
            (
                p.time_to(s + step)
                for p, s, step in zip(profiles, done, steps, strict=True)
                if s < p.d
            ),
            default=duration,
        )
        t = min(duration, max(t, math.nextafter(times[-1], math.inf)))  # always forward
        times.append(t)
        done = [p.at(t) for p in profiles]
    out = np.repeat(a[None, :], len(times), axis=0)
    for k, p in zip(moving, profiles, strict=True):
        sign = 1.0 if b[k] > a[k] else -1.0
        out[:, k] = a[k] + sign * np.array([p.at(t) for t in times])
    out[-1] = b  # exactly the target, whatever the rounding
    return Trajectory(np.array(times) / duration, out, duration)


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


def _moving(model: RobotModel, plan: _Plan, qs: np.ndarray) -> _Select:
    """The pairs and floor parts whose relative pose changes anywhere along ``qs``."""
    index = {name: k for k, name in enumerate(model.joint_order)}
    changed = {int(k) for k in np.nonzero(np.any(qs != qs[0], axis=0))[0]}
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
    # Only a point in b's inner box can be inside b (``_inner_box``): the
    # samples on b's surface, where touching parts meet, are culled here.
    lo = cells.inner_lo[b]
    hi = cells.inner_hi[b]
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
    inner_lo: np.ndarray
    inner_hi: np.ndarray
    """Per part: a box (part frame) holding every point ``inside`` counts as inside it."""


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
    inner = [_inner_box(p.shape) for p in plan.parts]
    return _Cells(
        samples=samples,
        sample_start=sample_start,
        sample_count=sample_count,
        center=center,
        radius=radius,
        part_start=np.cumsum(part_count) - part_count,
        part_count=part_count,
        inner_lo=np.array([lo for lo, _ in inner]).reshape(-1, 3),
        inner_hi=np.array([hi for _, hi in inner]).reshape(-1, 3),
    )


def _inner_box(shape: PartShape) -> tuple[np.ndarray, np.ndarray]:
    """The shape's own bounding box shrunk by ``COLL_TOL`` (less ``_SLACK``) where
    that is exact. ``inside`` counts a point only if it is inside the shape
    shrunk by ``COLL_TOL``, and that lies in this box:

    - Box, Cyl, Sphere, every axis: ``|x| < hx - tol``; a cylinder's
      ``hypot(x, z) < r(y) - tol`` with ``r(y) <= max(r_top, r_bot)``; a
      sphere's radius ``r - tol``.
    - Hull, x and z: each circle ``r - tol``; ``|z| < hz - tol``; between the
      tangent points ``ca |x| < r1 - tol - sa y``, at most ``r ca - tol / ca``
      at either end. y: the circles fit since ``|r1 - r2| <= length``; the
      straight part reaches ``y = r1 sa`` and ``length + r2 sa``, so y shrinks
      only if ``r1 (1 + sa)`` and ``r2 (1 - sa)`` are both at least ``tol``
      (always, unless one circle nearly holds the other).

    Holes only take points away.
    """
    lo, hi = bounding_box(shape)
    shrink = np.full(3, _MARGIN_OF_BOX + COLL_TOL - _SLACK)
    if isinstance(shape, Hull) and not (
        shape.r1 * (1 + shape.sa) >= COLL_TOL and shape.r2 * (1 - shape.sa) >= COLL_TOL
    ):
        shrink[1] = -_SLACK
    return lo + shrink, hi - shrink


__all__ = [
    "PRISMATIC_STEP",
    "REVOLUTE_STEP",
    "PathCollision",
    "Trajectory",
    "first_collision",
    "first_collision_along",
    "move_time",
    "path_samples",
    "path_steps",
    "sample_hits",
    "trajectory_samples",
]
