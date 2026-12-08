"""The robot editor's backend (P6-T6; ADR-0016, ADR-0019, ROBOT_DESCRIPTION.md §12-13).

Routes in ``api/editor/robots.py`` and ``api/editor/urdf.py``, the user
folder in ``model/catalog.py``. Every test gets its own user folder through
``ROBOTIC_SIMULATOR_HOME``, so nothing touches the real home folder.
"""

from __future__ import annotations

import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import RobotCatalog
from robotic_simulator.model.catalog import HOME_ENV, user_name_problem
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.model.urdf_export import export_urdf

ROOT = Path(__file__).resolve().parents[2]
ROBOTS = ROOT / "robots"
URDF = Path(__file__).resolve().parent / "data" / "urdf"
BUILTIN = sorted(p.stem for p in ROBOTS.glob("*.yaml"))
DEG = math.pi / 180


@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    folder = tmp_path / "data"
    monkeypatch.setenv(HOME_ENV, str(folder))
    return folder


@pytest.fixture
def client(home: Path) -> TestClient:
    return TestClient(create_app(web_dir=None))


def draft_of(name: str) -> dict[str, Any]:
    data = yaml.safe_load((ROBOTS / f"{name}.yaml").read_text("utf-8"))
    assert isinstance(data, dict)
    return data


def model_of(draft: dict[str, Any]) -> RobotModel:
    return load_robot_text(yaml.safe_dump(draft, sort_keys=False), "test.yaml")


def random_poses(model: RobotModel, n: int, seed: int = 6) -> list[list[float]]:
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        q = []
        for j in model.moving_joints:
            lo = j.limits.lower if j.limits.lower is not None else -math.pi
            hi = j.limits.upper if j.limits.upper is not None else math.pi
            q.append(float(rng.uniform(lo, hi)))
        out.append(q)
    return out


# --------------------------------------------------------------------------
# validate
def test_validate_a_good_draft(client: TestClient) -> None:
    reply = client.post("/api/editor/validate", json={"robot": draft_of("two_link_arm")})
    assert reply.status_code == 200
    assert reply.json() == {"problems": [], "warnings": []}


def test_validate_gives_the_loaders_words_and_where(client: TestClient) -> None:
    draft = draft_of("two_link_arm")
    draft["joints"][0]["limits"]["lower"] = "abc"
    draft["joints"][1]["parent"] = "nope"
    reply = client.post("/api/editor/validate", json={"robot": draft})
    assert reply.status_code == 200
    problems = reply.json()["problems"]
    assert [p["path"] for p in problems] == ["joints[0].limits.lower", "joints[1].parent"]
    assert "'abc' is not an angle" in problems[0]["message"]
    assert "parent 'nope' is not a link" in problems[1]["message"]
    assert all(":" not in p["message"].split(" ")[0] for p in problems)  # no file:line prefix


def test_validate_a_missing_field_points_at_its_parent(client: TestClient) -> None:
    draft = draft_of("two_link_arm")
    del draft["joints"][1]["child"]
    problems = client.post("/api/editor/validate", json={"robot": draft}).json()["problems"]
    assert problems and problems[0]["path"].startswith("joints[1]")


@pytest.mark.parametrize(
    ("body", "status"),
    [
        ({}, 400),
        ({"robot": [1, 2]}, 400),
        ({"robot": "name: x"}, 400),
    ],
)
def test_validate_refuses_a_body_without_a_robot(
    client: TestClient, body: dict[str, Any], status: int
) -> None:
    reply = client.post("/api/editor/validate", json=body)
    assert reply.status_code == status
    assert "robot" in reply.json()["detail"]


def test_not_json_is_400(client: TestClient) -> None:
    reply = client.post("/api/editor/validate", content=b"{nope")
    assert reply.status_code == 400 and "JSON" in reply.json()["detail"]


# --------------------------------------------------------------------------
# preview
@pytest.mark.parametrize("name", BUILTIN)
def test_preview_frames_equal_forward_kinematics(client: TestClient, name: str) -> None:
    draft = draft_of(name)
    model = model_of(draft)
    q = random_poses(model, 1)[0]
    reply = client.post("/api/editor/preview", json={"robot": draft, "q": q})
    assert reply.status_code == 200
    data = reply.json()
    fk = forward_kinematics(model, q)
    assert [f["name"] for f in data["frames"]] == [link.name for link in model.links]
    for frame in data["frames"]:
        np.testing.assert_allclose(
            np.array(frame["matrix"]).reshape(4, 4), fk.links[frame["name"]], atol=1e-12
        )
    assert [j["name"] for j in data["joints"]] == list(model.joint_order)
    for joint, ref in zip(data["joints"], fk.joints, strict=True):
        assert joint["type"] == ref.type
        np.testing.assert_allclose(joint["origin"], ref.origin, atol=1e-12)
        np.testing.assert_allclose(joint["axis"], ref.axis, atol=1e-12)
    assert data["problems"] == []


def test_preview_q_defaults_to_home(client: TestClient) -> None:
    draft = draft_of("articulated")
    model = model_of(draft)
    assert any(v != 0 for v in model.home)
    implicit = client.post("/api/editor/preview", json={"robot": draft}).json()
    explicit = client.post("/api/editor/preview", json={"robot": draft, "q": list(model.home)})
    assert implicit == explicit.json()
    fk = forward_kinematics(model, model.home)
    last = implicit["frames"][-1]
    np.testing.assert_allclose(np.array(last["matrix"]).reshape(4, 4), fk.links[last["name"]])


# The owner's v6 D-H preset (test_dh.py): theta deg, d mm, a mm, alpha deg
ARTICULATED6 = [
    (0, 150, 0, 90),
    (90, 0, 250, 0),
    (0, 0, 0, 90),
    (0, 220, 0, -90),
    (0, 0, 0, 90),
    (0, 80, 0, 0),
]


def textbook_a(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
    )


def dh_draft(rows: list[tuple[float, float, float, float]]) -> dict[str, Any]:
    links = [{"name": "base"}] + [{"name": f"link{i + 1}"} for i in range(len(rows))]
    joints = [
        {
            "name": f"j{i + 1}",
            "type": "revolute",
            "parent": links[i]["name"],
            "child": links[i + 1]["name"],
            "dh": {"theta": f"{t}deg", "d": f"{d}mm", "a": f"{a}mm", "alpha": f"{al}deg"},
            "limits": {"lower": "-180deg", "upper": "180deg"},
        }
        for i, (t, d, a, al) in enumerate(rows)
    ]
    return {
        "schema": "robot-description/0.1",
        "name": "dh_arm",
        "base_link": "base",
        "links": links,
        "joints": joints,
        "end_effectors": [{"name": "tool", "parent": links[-1]["name"]}],
    }


def test_preview_of_a_dh_draft_gives_the_textbook_frames(client: TestClient) -> None:
    q = [0.3, -0.4, 0.7, 1.1, -0.5, 0.9]
    reply = client.post("/api/editor/preview", json={"robot": dh_draft(ARTICULATED6), "q": q})
    assert reply.status_code == 200
    data = reply.json()
    t = np.eye(4)
    textbook = []
    for (theta, d, a, alpha), qi in zip(ARTICULATED6, q, strict=True):
        t = t @ textbook_a(theta * DEG + qi, d / 1000, a / 1000, alpha * DEG)
        textbook.append(t)
    assert [f["name"] for f in data["dh_frames"]] == [f"j{i + 1}" for i in range(6)]
    for frame, ref in zip(data["dh_frames"], textbook, strict=True):
        np.testing.assert_allclose(np.array(frame["matrix"]).reshape(4, 4), ref, atol=1e-9)
    # Each joint turns about z of the frame before it (D-H), through its origin.
    previous = [np.eye(4), *textbook[:-1]]
    for joint, ref in zip(data["joints"], previous, strict=True):
        np.testing.assert_allclose(joint["axis"], ref[:3, 2], atol=1e-9)
        offset = np.array(joint["origin"]) - ref[:3, 3]
        np.testing.assert_allclose(np.cross(offset, ref[:3, 2]), 0, atol=1e-9)


def test_preview_of_a_draft_with_problems_is_200_with_empty_frames(client: TestClient) -> None:
    draft = draft_of("two_link_arm")
    draft["base_link"] = "nowhere"
    reply = client.post("/api/editor/preview", json={"robot": draft})
    assert reply.status_code == 200
    data = reply.json()
    assert data["frames"] == [] and data["joints"] == [] and data["dh_frames"] == []
    assert data["problems"] and data["problems"][0]["path"] == "base_link"


@pytest.mark.parametrize("q", [[0.1], [0.1, 0.2, 0.3], [0.1, "x"], [0.1, True], "0.1"])
def test_preview_refuses_a_bad_q(client: TestClient, q: Any) -> None:
    reply = client.post("/api/editor/preview", json={"robot": draft_of("two_link_arm"), "q": q})
    assert reply.status_code == 422
    assert "'q'" in reply.json()["detail"]


def test_validate_and_preview_of_8_joints_are_fast(client: TestClient) -> None:
    draft = dh_draft([(0, 100, 50, 90 * (i % 2)) for i in range(8)])
    client.post("/api/editor/preview", json={"robot": draft})  # warm up
    best = math.inf
    for _ in range(5):
        start = time.perf_counter()
        assert client.post("/api/editor/validate", json={"robot": draft}).json()["problems"] == []
        assert len(client.post("/api/editor/preview", json={"robot": draft}).json()["frames"]) == 9
        best = min(best, time.perf_counter() - start)
    assert best < 0.1  # acceptance: < 50 ms each (generous here: the CI machine is shared)


# --------------------------------------------------------------------------
# save, list, load, delete
def my_arm(name: str = "my_arm") -> dict[str, Any]:
    draft = draft_of("two_link_arm")
    draft["name"] = name
    draft["title"] = "My arm"
    return draft


def test_save_list_load_delete(client: TestClient, home: Path) -> None:
    reply = client.put("/api/editor/robots/my_arm", json={"robot": my_arm()})
    assert reply.status_code == 201, reply.text
    assert reply.json()["source"] == "user"
    saved = home / "robots" / "my_arm.yaml"
    assert saved.is_file()
    assert [p.name for p in saved.parent.iterdir()] == ["my_arm.yaml"]  # no temp file left

    robots = {r["name"]: r for r in client.get("/api/robots").json()}
    assert robots["my_arm"]["source"] == "user" and robots["my_arm"]["title"] == "My arm"
    assert all(robots[name]["source"] == "builtin" for name in BUILTIN)

    loaded = client.get("/api/robots/my_arm").json()
    assert loaded["name"] == "my_arm" and loaded["title"] == "My arm"
    opened = client.get("/api/editor/robots/my_arm/draft").json()
    assert opened["source"] == "user" and opened["robot"] == my_arm()

    # The file is an ordinary robot file.
    load_robot_text(saved.read_text("utf-8"), "my_arm.yaml", expected_name="my_arm")

    assert client.delete("/api/editor/robots/my_arm").status_code == 204
    assert not saved.exists()
    assert "my_arm" not in {r["name"] for r in client.get("/api/robots").json()}
    assert client.get("/api/robots/my_arm").status_code == 404


def test_saving_again_updates(client: TestClient, home: Path) -> None:
    assert client.put("/api/editor/robots/my_arm", json={"robot": my_arm()}).status_code == 201
    draft = my_arm()
    draft["title"] = "My arm, take 2"
    reply = client.put("/api/editor/robots/my_arm", json={"robot": draft})
    assert reply.status_code == 200
    assert client.get("/api/robots/my_arm").json()["title"] == "My arm, take 2"


def test_a_draft_with_problems_is_not_saved(client: TestClient, home: Path) -> None:
    draft = my_arm()
    draft["joints"][1]["parent"] = "nope"
    reply = client.put("/api/editor/robots/my_arm", json={"robot": draft})
    assert reply.status_code == 422
    data = reply.json()
    assert "isn't saved" in data["detail"]
    assert [p["path"] for p in data["problems"]] == ["joints[1].parent"]
    assert not (home / "robots").exists()


def test_the_name_must_match_the_robots_name(client: TestClient, home: Path) -> None:
    reply = client.put("/api/editor/robots/other_arm", json={"robot": my_arm()})
    assert reply.status_code == 422
    problem = reply.json()["problems"][0]
    assert problem["path"] == "name" and "other_arm" in problem["message"]
    assert not (home / "robots").exists()


@pytest.mark.parametrize("name", BUILTIN)
def test_a_builtin_name_is_refused(client: TestClient, home: Path, name: str) -> None:
    before = (ROBOTS / f"{name}.yaml").read_bytes()
    reply = client.put(f"/api/editor/robots/{name}", json={"robot": my_arm(name)})
    assert reply.status_code == 409
    assert "built-in" in reply.json()["detail"]
    assert (ROBOTS / f"{name}.yaml").read_bytes() == before
    assert not (home / "robots").exists()


@pytest.mark.parametrize(
    "name",
    ["My_Arm", "my arm", "my.arm", "..", ".hidden", "a" * 65, "con", "lpt1", "arm%00", ""],
)
def test_bad_names_are_refused(client: TestClient, home: Path, name: str) -> None:
    assert user_name_problem(name) is not None
    reply = client.put(f"/api/editor/robots/{name}", json={"robot": my_arm()})
    assert reply.status_code in (404, 405, 422)
    assert not (home / "robots").exists()


@pytest.mark.parametrize(
    "url",
    [
        "/api/editor/robots/..%2Fescape",
        "/api/editor/robots/%2Ftmp%2Fescape",
        "/api/editor/robots/../escape",
        "/api/editor/robots/%2E%2E",
    ],
)
def test_a_save_cant_leave_the_user_folder(
    client: TestClient, home: Path, tmp_path: Path, url: str
) -> None:
    reply = client.put(url, json={"robot": my_arm("escape")})
    assert reply.status_code in (404, 405, 422)
    written = [p for p in tmp_path.rglob("*.yaml")]
    assert written == []


def test_a_hyphen_name_passes_the_file_rule_but_not_the_robot_name(
    client: TestClient, home: Path
) -> None:
    assert user_name_problem("my-arm") is None
    reply = client.put("/api/editor/robots/my-arm", json={"robot": my_arm("my-arm")})
    assert reply.status_code == 422
    assert any(p["path"] == "name" for p in reply.json()["problems"])


def test_delete_a_builtin_is_403_and_unknown_is_404(client: TestClient) -> None:
    reply = client.delete("/api/editor/robots/scara")
    assert reply.status_code == 403 and "built-in" in reply.json()["detail"]
    assert (ROBOTS / "scara.yaml").is_file()
    reply = client.delete("/api/editor/robots/no_such_robot")
    assert reply.status_code == 404 and "no_such_robot" in reply.json()["detail"]
    assert client.delete("/api/editor/robots/CON").status_code == 404


def test_open_a_builtin_as_a_draft(client: TestClient) -> None:
    reply = client.get("/api/editor/robots/scara/draft")
    assert reply.status_code == 200
    data = reply.json()
    assert data["source"] == "builtin" and data["robot"] == draft_of("scara")
    assert client.get("/api/editor/robots/nope/draft").status_code == 404


# --------------------------------------------------------------------------
# The catalog and the user folder
def test_a_broken_user_file_is_listed_with_its_problem(client: TestClient, home: Path) -> None:
    (home / "robots").mkdir(parents=True)
    (home / "robots" / "broken.yaml").write_text("schema: robot-description/0.1\nname: [", "utf-8")
    (home / "robots" / "not a robot name.yaml").write_text("x: 1", "utf-8")
    robots = {r["name"]: r for r in client.get("/api/robots").json()}
    assert robots["broken"]["source"] == "user" and robots["broken"]["problems"]
    assert "not a robot name" not in robots
    assert client.get("/api/robots/broken").status_code == 422


def test_a_user_file_with_a_builtin_name_is_skipped(client: TestClient, home: Path) -> None:
    (home / "robots").mkdir(parents=True)
    (home / "robots" / "scara.yaml").write_text("name: scara\n", "utf-8")
    robots = [r for r in client.get("/api/robots").json() if r["name"] == "scara"]
    assert len(robots) == 1 and robots[0]["source"] == "builtin" and robots[0]["problems"] == []


def test_user_directory_argument_overrides_the_env(tmp_path: Path, home: Path) -> None:
    catalog = RobotCatalog(ROBOTS, user_directory=tmp_path / "elsewhere")
    catalog.save_user("my_arm", yaml.safe_dump(my_arm(), sort_keys=False))
    assert (tmp_path / "elsewhere" / "my_arm.yaml").is_file()
    assert not (home / "robots").exists()
    assert catalog.source("my_arm") == "user"
    assert catalog.load("my_arm").name == "my_arm"


# --------------------------------------------------------------------------
# URDF import
def test_import_a_fixture_with_warnings(client: TestClient) -> None:
    text = (URDF / "unsupported_elements.urdf").read_text("utf-8")
    reply = client.post("/api/editor/urdf/import", json={"urdf": text})
    assert reply.status_code == 200
    data = reply.json()
    assert data["warnings"] and all(isinstance(w, str) for w in data["warnings"])
    assert (
        client.post("/api/editor/validate", json={"robot": data["robot"]}).json()["problems"] == []
    )


@pytest.mark.parametrize("fixture", sorted(p.name for p in URDF.glob("*.urdf")))
def test_every_fixture_imports_to_a_draft_that_loads(client: TestClient, fixture: str) -> None:
    text = (URDF / fixture).read_text("utf-8")
    data = client.post("/api/editor/urdf/import", json={"urdf": text}).json()
    model_of(data["robot"])


def test_import_refuses_an_entity(client: TestClient) -> None:
    text = (
        '<?xml version="1.0"?>\n<!DOCTYPE robot [<!ENTITY x SYSTEM "file:///etc/passwd">]>\n'
        '<robot name="r"><link name="a">&x;</link></robot>'
    )
    reply = client.post("/api/editor/urdf/import", json={"urdf": text})
    assert reply.status_code == 422
    assert "ENTITY" in reply.json()["detail"] or "DOCTYPE" in reply.json()["detail"]


def test_import_refuses_what_isnt_a_urdf(client: TestClient) -> None:
    reply = client.post("/api/editor/urdf/import", json={"urdf": "<html/>"})
    assert reply.status_code == 422 and "<robot>" in reply.json()["detail"]
    assert client.post("/api/editor/urdf/import", json={"urdf": 3}).status_code == 400


def test_import_refuses_more_than_2_mb(client: TestClient) -> None:
    text = "<robot name='r'><link name='a'/>" + " " * (2 * 1024 * 1024) + "</robot>"
    reply = client.post("/api/editor/urdf/import", json={"urdf": text})
    assert reply.status_code == 413 and "2 MB" in reply.json()["detail"]


# --------------------------------------------------------------------------
# URDF export
@pytest.mark.parametrize("name", BUILTIN)
def test_export_every_builtin_is_well_formed_xml(client: TestClient, name: str) -> None:
    reply = client.get(f"/api/editor/robots/{name}.urdf")
    assert reply.status_code == 200
    assert reply.headers["content-type"].startswith("application/xml")
    assert reply.headers["content-disposition"] == f'attachment; filename="{name}.urdf"'
    root = ET.fromstring(reply.content)
    assert root.tag == "robot" and root.get("name") == name
    warnings = json.loads(reply.headers["x-urdf-warnings"])
    model = RobotCatalog(ROBOTS).load(name)
    assert warnings == export_urdf(model).warnings
    assert reply.headers["x-urdf-warnings"].isascii()


def test_export_a_user_robot_and_unknown_is_404(client: TestClient) -> None:
    client.put("/api/editor/robots/my_arm", json={"robot": my_arm()})
    assert client.get("/api/editor/robots/my_arm.urdf").status_code == 200
    assert client.get("/api/editor/robots/nope.urdf").status_code == 404


# --------------------------------------------------------------------------
# Done-when 2: export -> import -> load keeps FK
@pytest.mark.parametrize("name", BUILTIN)
def test_urdf_round_trip_keeps_fk(client: TestClient, name: str) -> None:
    original = RobotCatalog(ROBOTS).load(name)
    urdf = client.get(f"/api/editor/robots/{name}.urdf").text
    imported = client.post("/api/editor/urdf/import", json={"urdf": urdf}).json()
    again = model_of(imported["robot"])

    assert again.joint_order == original.joint_order
    ee_links = export_urdf(original).end_effector_links
    for q in random_poses(original, 200):
        a = forward_kinematics(original, q)
        b = forward_kinematics(again, q)
        for link in original.links:  # exported link names are valid, so kept
            np.testing.assert_allclose(b.links[link.name], a.links[link.name], atol=1e-9)
        for ee, frame in a.end_effectors.items():  # the end effector's empty link
            np.testing.assert_allclose(b.links[ee_links[ee]], frame, atol=1e-9)
