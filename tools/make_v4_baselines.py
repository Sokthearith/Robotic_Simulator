"""Generate golden FK/IK baselines from the frozen v4 prototype.

Runs the engines in ``legacy/v4/robot_visualizer_4.py`` itself (not the
package copy) on fixed joint vectors and IK target sequences, and writes
``backend/tests/golden/v4_fk_ik.json``. ``backend/tests/test_legacy_golden.py``
then checks that the package engines reproduce every value exactly.

Run from the repository root:

    python tools/make_v4_baselines.py

The legacy engines are stateful (each IK solve seeds from the previous pose),
so IK cases are recorded as sequences, each started from a fresh engine at
the home pose. Re-running this script must give a byte-identical file.
"""

from __future__ import annotations

import importlib.util
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LEGACY = ROOT / "legacy" / "v4" / "robot_visualizer_4.py"
OUT = ROOT / "backend" / "tests" / "golden" / "v4_fk_ik.json"

SEED = 20261206
FK_SAMPLES = 200
FK_OUT_OF_LIMIT = 20
IK_RANDOM = 150
PATH_SAMPLES = 180  # same as the v4 browser self-test


def load_legacy():
    spec = importlib.util.spec_from_file_location("robot_visualizer_4", LEGACY)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)  # safe: the server only starts under __main__
    return module


# --- v4 trajectories, ported 1:1 from the browser script (pathTarget) ---------
def smoothstep(u: float) -> float:
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def pick_and_place(t, a, b, y_hi, y_lo):
    ph = (t * 0.8) % 6
    k = math.floor(ph)
    u = smoothstep(ph - k)

    def lerp(p, q):
        return p + (q - p) * u

    if k == 0:
        return a[0], lerp(y_hi, y_lo), a[1]
    if k == 1:
        return a[0], lerp(y_lo, y_hi), a[1]
    if k == 2:
        return lerp(a[0], b[0]), y_hi, lerp(a[1], b[1])
    if k == 3:
        return b[0], lerp(y_hi, y_lo), b[1]
    if k == 4:
        return b[0], lerp(y_lo, y_hi), b[1]
    return lerp(b[0], a[0]), y_hi, lerp(b[1], a[1])


def path_target(robot: str, kind: str, t: float):
    s, c = math.sin, math.cos
    if robot == "scara":
        if kind == "lissajous":
            return 0.38 * s(t), 0.17 + 0.10 * s(3 * t), 0.38 + 0.14 * s(2 * t)
        if kind == "circle":
            return 0.17 * c(t), 0.12, 0.42 + 0.17 * s(t)
        return pick_and_place(t, [-0.30, 0.30], [0.30, 0.30], 0.26, 0.05)
    if kind == "lissajous":
        return 0.35 * s(t), 0.25 + 0.15 * s(3 * t), 0.35 + 0.12 * s(2 * t)
    if kind == "circle":
        return 0.20 * c(t), 0.28, 0.42 + 0.20 * s(t)
    return pick_and_place(t, [-0.30, 0.35], [0.30, 0.35], 0.30, 0.06)


# --- case generation -----------------------------------------------------------
def fk_cases(geometry: dict, rng: random.Random) -> list[list[float]]:
    joints = geometry["joints"]
    cases = [list(map(float, geometry["home"]))]
    cases.append([float(j["min"]) for j in joints])
    cases.append([float(j["max"]) for j in joints])
    for _ in range(FK_SAMPLES):
        cases.append([rng.uniform(j["min"], j["max"]) for j in joints])
    for _ in range(FK_OUT_OF_LIMIT):  # exercises the joint clamping
        cases.append([rng.uniform(j["min"] - 60, j["max"] + 60) for j in joints])
    return cases


def ik_random_targets(geometry: dict, rng: random.Random) -> list[list[float]]:
    ws = geometry["workspace"]
    targets = [list(geometry["default_target"])]
    for _ in range(IK_RANDOM):
        targets.append([rng.uniform(*ws["x"]), rng.uniform(*ws["y"]), rng.uniform(*ws["z"])])
    # Deliberately awkward requests: origin, far away, under the floor, straight up.
    targets += [[0.0, 0.0, 0.0], [2.0, 0.5, 2.0], [0.3, -0.5, 0.3], [0.0, 1.5, 0.0]]
    return targets


def ik_sequences(robot: str, geometry: dict, rng: random.Random) -> dict[str, list]:
    seqs: dict[str, list] = {}
    for kind in ("lissajous", "circle", "box"):
        span = 7.5 if kind == "box" else 2 * math.pi
        seqs[kind] = [
            list(path_target(robot, kind, span * i / PATH_SAMPLES)) for i in range(PATH_SAMPLES)
        ]
    seqs["random"] = ik_random_targets(geometry, rng)
    return seqs


def main() -> int:
    v4 = load_legacy()
    engine_classes = {
        "articulated": v4.KinematicsEngine6DOF,
        "scara": v4.KinematicsEngineSCARA,
    }
    rng = random.Random(SEED)
    golden: dict = {
        "source": "legacy/v4/robot_visualizer_4.py",
        "generator": "tools/make_v4_baselines.py",
        "seed": SEED,
        "geometry": v4.ROBOT_GEOMETRY,
        "robots": {},
    }
    for robot, cls in engine_classes.items():
        geometry = v4.ROBOT_GEOMETRY[robot]

        engine = cls(geometry)
        fk = []
        for q_ui in fk_cases(geometry, rng):
            result = engine.set_joints_ui(q_ui)
            fk.append({"q_ui": q_ui, "q": list(engine.q), "result": result})

        ik = {}
        for name, targets in ik_sequences(robot, geometry, rng).items():
            engine = cls(geometry)  # every sequence starts from the home pose
            steps = []
            for x, y, z in targets:
                result = engine.solve_ik(v4.Vec3(x, y, z))
                steps.append({"target": [x, y, z], "q": list(engine.q), "result": result})
            ik[name] = steps

        golden["robots"][robot] = {"fk": fk, "ik": ik}

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(
        json.dumps(golden, separators=(",", ":"), ensure_ascii=False) + "\n", encoding="utf-8"
    )
    n_fk = sum(len(r["fk"]) for r in golden["robots"].values())
    n_ik = sum(len(s) for r in golden["robots"].values() for s in r["ik"].values())
    print(f"wrote {OUT.relative_to(ROOT)}: {n_fk} FK cases, {n_ik} IK steps")
    return 0


if __name__ == "__main__":
    sys.exit(main())
