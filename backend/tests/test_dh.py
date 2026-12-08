"""D-H rows in the robot description (P6-T2, ADR-0017, ROBOT_DESCRIPTION.md §4a).

The loader turns each standard D-H row into a joint origin and a z axis, so
the one FK in ``kinematics.fk`` runs D-H robots too. These tests compare it
with the textbook product ``T = A_1(q_1) · … · A_n(q_n)``, written here from
the formula and not from ``model.dh``.
"""

from __future__ import annotations

import copy
import json
import math
import time
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml

from robotic_simulator.kinematics.fk import forward_kinematics, origin_transform
from robotic_simulator.model import dh
from robotic_simulator.model import robot as m
from robotic_simulator.model.loader import RobotDescriptionError, load_robot_text

DEG = math.pi / 180
ROOT = Path(__file__).resolve().parents[2]


# ---- the textbook, independently ----------------------------------------------
def rot_z(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def rot_x(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def trans(x: float, y: float, z: float) -> np.ndarray:
    t = np.eye(4)
    t[:3, 3] = (x, y, z)
    return t


def textbook_a(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    return rot_z(theta) @ trans(0, 0, d) @ trans(a, 0, 0) @ rot_x(alpha)


# ---- robots from D-H tables (the owner's v6 presets, legacy/v6/.../kinematics.js) --
# (name, type, theta deg, d mm, a mm, alpha deg, lower, upper): limits in deg or mm
Row = tuple[str, str, float, float, float, float, float, float]
ARTICULATED6: list[Row] = [
    ("base_yaw", "revolute", 0, 150, 0, 90, -170, 170),
    ("shoulder_pitch", "revolute", 90, 0, 250, 0, -60, 110),
    ("elbow_pitch", "revolute", 0, 0, 0, 90, -140, 30),
    ("forearm_roll", "revolute", 0, 220, 0, -90, -170, 170),
    ("wrist_pitch", "revolute", 0, 0, 0, 90, -110, 110),
    ("tool_roll", "revolute", 0, 80, 0, 0, -180, 180),
]
SCARA: list[Row] = [
    ("base_yaw", "revolute", 0, 250, 225, 0, -135, 135),
    ("elbow_yaw", "revolute", 0, 0, 175, 180, -140, 140),
    ("z_stroke", "prismatic", 0, 0, 0, 0, 0, 150),
    ("tool_roll", "revolute", 0, 60, 0, 0, -180, 180),
]


def dh_robot(rows: list[Row], name: str = "dh_arm") -> dict[str, Any]:
    links = [{"name": "base"}] + [{"name": f"link{i + 1}"} for i in range(len(rows))]
    joints = []
    for i, (jname, jtype, theta, d, a, alpha, lo, hi) in enumerate(rows):
        unit = "mm" if jtype == "prismatic" else "deg"
        joints.append(
            {
                "name": jname,
                "type": jtype,
                "parent": links[i]["name"],
                "child": links[i + 1]["name"],
                "dh": {
                    "theta": f"{theta}deg",
                    "d": f"{d}mm",
                    "a": f"{a}mm",
                    "alpha": f"{alpha}deg",
                },
                "limits": {"lower": f"{lo}{unit}", "upper": f"{hi}{unit}"},
            }
        )
    return {
        "schema": "robot-description/0.1",
        "name": name,
        "base_link": "base",
        "links": links,
        "joints": joints,
        "end_effectors": [{"name": "tool", "parent": links[-1]["name"]}],
    }


def load(data: dict[str, Any]) -> m.RobotModel:
    return load_robot_text(yaml.safe_dump(data, sort_keys=False), f"robots/{data['name']}.yaml")


def textbook_frames(rows: list[Row], q: np.ndarray) -> list[np.ndarray]:
    """``T_0^i`` for i = 1..n, straight from the table (v6's forwardKinematics)."""
    t, out = np.eye(4), []
    for (_, jtype, theta, d, a, alpha, _, _), qi in zip(rows, q, strict=True):
        theta_i, d_i = theta * DEG, d / 1000
        if jtype == "prismatic":
            d_i += qi
        else:
            theta_i += qi
        t = t @ textbook_a(theta_i, d_i, a / 1000, alpha * DEG)
        out.append(t)
    return out


def random_poses(model: m.RobotModel, n: int, seed: int = 6) -> np.ndarray:
    rng = np.random.default_rng(seed)
    lo = np.array([j.limits.lower for j in model.moving_joints])
    hi = np.array([j.limits.upper for j in model.moving_joints])
    return lo + (hi - lo) * rng.random((n, len(lo)))


# ---- the conversion -----------------------------------------------------------
def test_dh_matrix_is_rz_tz_tx_rx() -> None:
    rng = np.random.default_rng(1)
    for theta, d, a, alpha in rng.uniform(-3, 3, (200, 4)):
        got = dh.dh_matrix(theta, d, a, alpha)
        np.testing.assert_allclose(got, textbook_a(theta, d, a, alpha), atol=1e-12)
        np.testing.assert_allclose(
            got,
            dh.head(m.DhRow(theta, d, a, alpha)) @ dh.tail(m.DhRow(theta, d, a, alpha)),
            atol=1e-12,
        )


def test_origin_of_round_trips_every_rotation_including_pitch_90deg() -> None:
    rng = np.random.default_rng(2)
    for k in range(4000):
        roll, pitch, yaw = rng.uniform(-math.pi, math.pi, 3)
        if k % 4 == 0:
            pitch = math.copysign(math.pi / 2, pitch)  # gimbal lock: roll and yaw share an axis
        t = origin_transform(m.Origin((0.1, -0.2, 0.3), (roll, pitch, yaw)))
        np.testing.assert_allclose(origin_transform(dh.origin_of(t)), t, atol=1e-12)


@pytest.mark.parametrize(("rows", "label"), [(ARTICULATED6, "6-axis"), (SCARA, "SCARA")])
def test_fk_equals_the_textbook_dh_product(rows: list[Row], label: str) -> None:
    model = load(dh_robot(rows))
    names = [r[0] for r in rows]
    worst = 0.0
    for q in random_poses(model, 1000):
        fk = forward_kinematics(model, q)
        frames = dh.dh_frames(model, fk.links)
        for name, expected in zip(names, textbook_frames(rows, q), strict=True):
            worst = max(worst, float(np.abs(frames[name] - expected).max()))
        # every joint turns about, or slides along, z of the previous D-H frame
        for joint, before in zip(fk.joints, [np.eye(4), *textbook_frames(rows, q)], strict=False):
            np.testing.assert_allclose(joint.axis, before[:3, 2], atol=1e-9)
    assert worst < 1e-9, f"{label}: {worst}"


def test_the_joint_variable_adds_to_theta_or_to_d() -> None:
    model = load(dh_robot(SCARA))
    base_yaw, z_stroke = model.joint("base_yaw"), model.joint("z_stroke")
    assert base_yaw.dh == m.DhRow(0.0, 0.25, 0.225, 0.0)  # unit strings, in SI
    assert (base_yaw.type, z_stroke.type, z_stroke.axis) == ("revolute", "prismatic", (0, 0, 1))
    q = np.array([0.0, 0.0, 0.1, 0.0])
    tip = dh.dh_frames(model, forward_kinematics(model, q).links)["z_stroke"]
    # elbow alpha = 180 deg flips z down, so the stroke moves the quill down by q
    np.testing.assert_allclose(tip[:3, 3], (0.4, 0.0, 0.25 - 0.1), atol=1e-12)


def test_dh_rows_and_origin_joints_mix_in_one_chain() -> None:
    """D-H, then an origin joint, then D-H again (ROBOT_DESCRIPTION.md §4a)."""
    data = dh_robot(
        [
            ("j1", "revolute", 30, 100, 200, 90, -180, 180),
            ("j2", "revolute", 0, 0, 0, 0, -180, 180),
            ("j3", "revolute", -20, 50, 120, -90, -180, 180),
        ]
    )
    data["joints"][1].pop("dh")
    data["joints"][1]["origin"] = {"xyz": [0.05, 0.01, 0.02], "rpy": [0.1, 0.2, 0.3]}
    data["joints"][1]["axis"] = [0, 1, 0]
    model = load(data)
    o2 = origin_transform(m.Origin((0.05, 0.01, 0.02), (0.1, 0.2, 0.3)))
    for q in random_poses(model, 200):
        # link1 sits on the j1 axis, before a and alpha; the origin joint is relative to it
        link1 = rot_z(30 * DEG + q[0]) @ trans(0, 0, 0.1)
        turn = origin_transform(m.Origin(rpy=(0.0, q[1], 0.0)))  # q about y
        link2 = link1 @ o2 @ turn
        # the next D-H row starts from link2's frame: the origin joint has no a, alpha
        frame3 = link2 @ textbook_a(-20 * DEG + q[2], 0.05, 0.12, -90 * DEG)
        fk = forward_kinematics(model, q)
        np.testing.assert_allclose(fk.links["link2"], link2, atol=1e-12)
        np.testing.assert_allclose(dh.dh_frames(model, fk.links)["j3"], frame3, atol=1e-12)
        frame1 = dh.dh_frames(model, fk.links)["j1"]
        np.testing.assert_allclose(frame1, textbook_a(30 * DEG + q[0], 0.1, 0.2, 90 * DEG), 1e-12)


def test_planar_3dof_in_dh_rows_has_the_same_fk_as_its_origin_form() -> None:
    """Done-when 1, second half: the same arm, written with D-H rows instead of origins."""
    original = yaml.safe_load((ROOT / "robots" / "planar_3dof.yaml").read_text("utf-8"))
    rows = {
        "shoulder": {"theta": 0, "d": "120mm", "a": "300mm", "alpha": 0},
        "elbow": {"theta": 0, "d": "30mm", "a": "250mm", "alpha": "0deg"},
        "wrist": {"theta": 0, "d": "25mm", "a": 0, "alpha": 0},
    }
    rewritten = copy.deepcopy(original)
    for joint in rewritten["joints"]:
        joint.pop("origin")
        joint.pop("axis")
        joint["dh"] = rows[joint["name"]]
    a, b = load(original), load(rewritten)
    assert [j.dh is not None for j in b.joints] == [True, True, True]
    worst = 0.0
    for q in random_poses(a, 1000):
        fa, fb = forward_kinematics(a, q), forward_kinematics(b, q)
        for name, t in [*fa.links.items(), *fa.end_effectors.items()]:
            other = fb.links[name] if name in fb.links else fb.end_effectors[name]
            worst = max(worst, float(np.abs(t - other).max()))
    assert worst < 1e-9, worst


def test_a_fixed_joint_may_be_a_dh_row() -> None:
    data = dh_robot(SCARA)
    data["links"].append({"name": "flange"})
    data["joints"].append(
        {
            "name": "flange_mount",
            "type": "fixed",
            "parent": "link4",
            "child": "flange",
            "dh": {"theta": 0, "d": "10mm", "a": "20mm", "alpha": 0},
        }
    )
    model = load(data)
    fk = forward_kinematics(model, model.home)
    expected = fk.links["link4"] @ dh.dh_matrix(0, 0.01, 0, 0)
    np.testing.assert_allclose(fk.links["flange"], expected, atol=1e-12)


def test_dh_rows_are_served_and_joints_without_one_are_unchanged() -> None:
    data = dh_robot(SCARA)
    data["joints"][3].pop("dh")
    data["joints"][3]["origin"] = {"xyz": [0, 0, 0.06]}
    served = load(data).to_json()["joints"]
    assert served[0]["dh"] == {"theta": 0.0, "d": 0.25, "a": 0.225, "alpha": 0.0}
    assert served[1]["dh"]["alpha"] == pytest.approx(math.pi)
    assert "dh" not in served[3]  # robots without D-H rows are served exactly as before
    assert json.loads(json.dumps(served[0]["origin"])) == {
        "xyz": [0.0, 0.0, 0.25],
        "rpy": [0.0, 0.0, 0.0],
    }


def test_a_7_row_chain_converts_in_under_1_ms() -> None:
    rows = [m.DhRow(0.1 * i, 0.05, 0.2, (-1) ** i * math.pi / 2) for i in range(7)]

    def convert() -> list[m.Origin]:
        return [dh.joint_origin(row, rows[i - 1] if i else None) for i, row in enumerate(rows)]

    convert()
    best = min(_timed(convert) for _ in range(50))  # the best of 50: a loaded machine adds noise
    assert best < 1e-3, f"{best * 1e3:.3f} ms"


def _timed(fn: Any) -> float:
    t0 = time.perf_counter()
    fn()
    return time.perf_counter() - t0


# ---- errors name the joint and the field ---------------------------------------
def problems(data: dict[str, Any]) -> str:
    with pytest.raises(RobotDescriptionError) as info:
        load(data)
    return str(info.value)


def with_joint(change: dict[str, Any], index: int = 1) -> dict[str, Any]:
    data = dh_robot(SCARA)
    data["joints"][index].update(change)
    return data


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        ({"origin": {"xyz": [0, 0, 0.1]}}, "joint 'elbow_yaw': give either dh or origin, not both"),
        ({"axis": [0, 0, 1]}, "joint 'elbow_yaw': give either dh or axis, not both"),
        (
            {"dh": {"theta": 0, "d": 0, "a": 0.175, "alpha": "180deg", "convention": "modified"}},
            "joint 'elbow_yaw': only the standard (distal) D-H convention",
        ),
        ({"dh": {"theta": 0, "d": 0, "a": 0.175}}, "joint 'elbow_yaw'"),
        ({"dh": {"theta": "90mm", "d": 0, "a": 0, "alpha": 0}}, "joint 'elbow_yaw': dh.theta:"),
        (
            {"dh": {"theta": 0, "d": "90deg", "a": 0, "alpha": 0}},
            "joint 'elbow_yaw': dh.d: '90deg'",
        ),
        (
            {"dh": {"theta": 0, "d": 0, "a": "90deg", "alpha": 0}},
            "joint 'elbow_yaw': dh.a: '90deg'",
        ),
        ({"dh": {"theta": 0, "d": 0, "a": 0, "alpha": "9mm"}}, "joint 'elbow_yaw': dh.alpha:"),
        ({"dh": {"theta": 0, "d": 0, "a": 0, "alpha": 0, "beta": 0}}, "beta"),
    ],
    ids=[
        "dh and origin",
        "dh and axis",
        "modified",
        "missing alpha",
        "theta unit",
        "d unit",
        "a unit",
        "alpha unit",
        "unknown",
    ],
)
def test_a_wrong_row_is_refused_naming_the_joint_and_field(
    change: dict[str, Any], expected: str
) -> None:
    text = problems(with_joint(change))
    assert expected in text, text


def test_the_missing_field_is_named() -> None:
    text = problems(with_joint({"dh": {"theta": 0, "d": 0, "a": 0.175}}))
    assert "alpha" in text, text
    text = problems(with_joint({"dh": {"theta": "90mm", "d": 0, "a": 0, "alpha": 0}}))
    assert "theta" in text, text
