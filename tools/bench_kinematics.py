"""Time FK, the Jacobian and IK for every robot file, and check the IK speed goal.

Phase 1.5 Step 4 asks for a "6-DOF IK solve under 5 ms median (60 Hz
interactive)". This script measures it on every robot with six or more moving
joints and exits with status 1 if the median is over the limit.

Workloads (the same for every robot, nothing robot-specific):

- **fk**, **jacobian:** random in-limit joint vectors.
- **ik interactive:** like dragging the IK target. A random walk in joint space
  (small steps) gives a stream of reachable targets; each solve is seeded with
  the previous answer. This is the workload the speed goal is about.
- **ik cold:** random reachable targets, each solved from the home pose (a
  target typed in). Reported, not checked.

The "reached" column is the share of solves with ``ok``. For ``scara_analytic``
it is lower by design: like v4, it keeps targets 1 mm inside full stretch, and
the walk starts stretched (home has the elbow at 0).

Times are wall clock (``time.perf_counter``), so a busy machine inflates them.
Run from the repository root:

    .venv/bin/python tools/bench_kinematics.py              # table, exit 1 on failure
    .venv/bin/python tools/bench_kinematics.py --json       # machine-readable
    .venv/bin/python tools/bench_kinematics.py --robot articulated --samples 2000
"""

from __future__ import annotations

import argparse
import json
import random
import statistics
import sys
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import joint_bounds, solve_ik
from robotic_simulator.kinematics.jacobian import jacobian
from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.model import RobotModel, load_robot

ROOT = Path(__file__).resolve().parent.parent
LIMIT_MS = 5.0
"""The plan's goal: median interactive IK time for a 6-DOF robot."""
CHECKED_DOF = 6
WALK_STEP = 0.02
"""rad (or m for sliding joints, scaled by 0.1): the largest joint change between two targets."""
SEED = 20261206


def _percentiles(times_ms: list[float]) -> dict[str, float]:
    ordered = sorted(times_ms)
    return {
        "median_ms": statistics.median(ordered),
        "p95_ms": ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))],
        "max_ms": ordered[-1],
        "n": len(ordered),
    }


def _time(calls: list[Callable[[], object]]) -> list[float]:
    times = []
    for call in calls:
        start = time.perf_counter()
        call()
        times.append((time.perf_counter() - start) * 1000.0)
    return times


def _random_q(model: RobotModel, rng: random.Random) -> np.ndarray:
    lower, upper = joint_bounds(model)
    lo = np.where(np.isfinite(lower), lower, -np.pi)
    hi = np.where(np.isfinite(upper), upper, np.pi)
    return np.array([rng.uniform(a, b) for a, b in zip(lo, hi, strict=True)])


def _reachable_target(model: RobotModel, q: np.ndarray, ee: str) -> np.ndarray | None:
    """FK of ``q``, unless the workspace projection would move it (not a fair IK target)."""
    target = forward_kinematics(model, q).end_effectors[ee][:3, 3]
    return None if project_target(model.ik, target)[1] else target


def _walk(model: RobotModel, ee: str, samples: int, rng: random.Random) -> list[np.ndarray]:
    """Targets along a small-step random walk in joint space, starting at home."""
    lower, upper = joint_bounds(model)
    scale = np.array([0.1 if j.type == "prismatic" else 1.0 for j in model.moving_joints])
    q = np.clip(np.array(model.home, dtype=float), lower, upper)
    targets: list[np.ndarray] = []
    while len(targets) < samples:
        step = np.array([rng.uniform(-WALK_STEP, WALK_STEP) for _ in q]) * scale
        q = np.clip(q + step, lower, upper)
        target = _reachable_target(model, q, ee)
        if target is not None:
            targets.append(target)
    return targets


def bench_robot(model: RobotModel, samples: int) -> dict[str, object]:
    rng = random.Random(SEED)
    ee = model.end_effectors[0].name
    poses = [_random_q(model, rng) for _ in range(samples)]

    fk_ms = _time([lambda q=q: forward_kinematics(model, q) for q in poses])
    jac_ms = _time([lambda q=q: jacobian(model, q, ee) for q in poses])

    interactive_ms: list[float] = []
    interactive_ok = 0
    seed: tuple[float, ...] = model.home
    for target in _walk(model, ee, samples, rng):
        result = solve_ik(model, target, seed, ee)
        interactive_ms.append(result.ms)
        interactive_ok += result.ok
        seed = result.q

    cold_ms: list[float] = []
    cold_ok = 0
    while len(cold_ms) < samples:
        target = _reachable_target(model, _random_q(model, rng), ee)
        if target is None:
            continue
        result = solve_ik(model, target, model.home, ee)
        cold_ms.append(result.ms)
        cold_ok += result.ok

    report: dict[str, object] = {
        "robot": model.name,
        "dof": len(model.joint_order),
        "solver": model.ik.solver,
        "fk": _percentiles(fk_ms),
        "jacobian": _percentiles(jac_ms),
        "ik_interactive": {**_percentiles(interactive_ms), "ok_share": interactive_ok / samples},
        "ik_cold": {**_percentiles(cold_ms), "ok_share": cold_ok / samples},
    }
    if len(model.joint_order) >= CHECKED_DOF:
        median = statistics.median(interactive_ms)
        report["check"] = {
            "what": f"interactive IK median < {LIMIT_MS} ms",
            "median_ms": median,
            "passed": median < LIMIT_MS,
        }
    return report


def _table(reports: list[dict[str, object]]) -> str:
    rows = [
        "| robot | DOF | solver | what | median ms | p95 ms | max ms | reached |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in reports:
        for key, label in (
            ("fk", "FK"),
            ("jacobian", "Jacobian"),
            ("ik_interactive", "IK interactive"),
            ("ik_cold", "IK cold start"),
        ):
            s = r[key]
            assert isinstance(s, dict)
            share = f"{s['ok_share']:.1%}" if "ok_share" in s else ""
            rows.append(
                f"| {r['robot']} | {r['dof']} | {r['solver']} | {label} | "
                f"{s['median_ms']:.3f} | {s['p95_ms']:.3f} | {s['max_ms']:.2f} | {share} |"
            )
    lines = ["\n".join(rows), ""]
    for r in reports:
        check = r.get("check")
        if isinstance(check, dict):
            verdict = "PASS" if check["passed"] else "FAIL"
            lines.append(
                f"{verdict}: {r['robot']}: {check['what']} (median {check['median_ms']:.3f} ms)"
            )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--robots-dir", type=Path, default=ROOT / "robots")
    parser.add_argument("--robot", action="append", help="only this robot (repeatable)")
    parser.add_argument("--samples", type=int, default=500, help="calls per workload")
    parser.add_argument("--json", action="store_true", help="print JSON instead of a table")
    args = parser.parse_args(argv)

    files = sorted(args.robots_dir.glob("*.yaml"))
    if args.robot:
        files = [f for f in files if f.stem in args.robot]
    if not files:
        print("no robot files found", file=sys.stderr)
        return 2

    reports = [bench_robot(load_robot(f), args.samples) for f in files]
    print(json.dumps(reports, indent=2) if args.json else _table(reports))
    checks = [r["check"] for r in reports if "check" in r]
    return 0 if all(c["passed"] for c in checks if isinstance(c, dict)) else 1


if __name__ == "__main__":
    sys.exit(main())
