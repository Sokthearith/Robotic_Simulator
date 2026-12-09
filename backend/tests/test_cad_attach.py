"""STEP import, the backend half (ADR-0032): ``model/cad_attach.py`` and
``POST /api/editor/robots/{name}/cad`` (``api/editor/cad.py``).

The browser reads the STEP file; these tests post what it would: boxes as
indexed triangles, modelled in the zero pose of the built-in ``two_link_arm``
(the same boxes as ``frontend/tests/fixtures/step/two_link_arm.step``).
"""

from __future__ import annotations

import base64
import json
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import cad_attach
from robotic_simulator.model.cad_attach import (
    CAPSULE_NAME,
    CadError,
    CadFrame,
    CadPart,
    attach_cad,
    parse_frame,
    parse_parts,
    zero_pose_frames,
)
from robotic_simulator.model.catalog import HOME_ENV
from robotic_simulator.model.loader import load_robot_text
from robotic_simulator.model.schema import SCHEMA_ID_V2

ROOT = Path(__file__).resolve().parents[2]
ROBOTS = ROOT / "robots"

# name, size (mm), centre in the assembly (mm): the fixture's three boxes
BOXES = {
    "Base": ((200.0, 200.0, 120.0), (0.0, 0.0, 60.0), "base"),
    "Upper_Link": ((300.0, 60.0, 30.0), (150.0, 0.0, 135.0), "upper_link"),
    "Fore Link": ((250.0, 50.0, 25.0), (425.0, 0.0, 162.5), "fore_link"),
}


def box(size: tuple[float, float, float], centre: tuple[float, float, float]):
    """An indexed box: (8, 3) corners and (12, 3) triangles."""
    corners = np.array(
        [[(1 if i & 1 else -1), (1 if i & 2 else -1), (1 if i & 4 else -1)] for i in range(8)],
        dtype=np.float64,
    ) * (np.asarray(size) / 2) + np.asarray(centre)
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    tris = [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]
    return corners, np.asarray(tris, dtype=np.int64)


def draft_of(name: str) -> dict[str, Any]:
    data = yaml.safe_load((ROBOTS / f"{name}.yaml").read_text("utf-8"))
    assert isinstance(data, dict)
    return data


def frames_of(draft: dict[str, Any]) -> dict[str, np.ndarray]:
    model = load_robot_text(yaml.safe_dump(draft, sort_keys=False), "t.yaml")
    fk = forward_kinematics(model, [0.0] * len(model.joint_order))
    return zero_pose_frames(fk.links, model.base_link)


def parts_of(*names: str, color: tuple[float, float, float] | None = None) -> list[CadPart]:
    out = []
    for name in names:
        size, centre, link = BOXES[name]
        points, tris = box(size, centre)
        out.append(CadPart(name, link, points, tris, color))
    return out


def glb_points(data: bytes) -> np.ndarray:
    """The POSITION accessor of a GLB written by ``glb.py``, back in Z-up."""
    (json_len,) = struct.unpack_from("<I", data, 12)
    doc = json.loads(data[20 : 20 + json_len])
    binary = data[20 + json_len + 8 :]
    count = doc["accessors"][0]["count"]
    yup = np.frombuffer(binary, dtype="<f4", count=count * 3).reshape(-1, 3).astype(float)
    return np.stack((yup[:, 0], -yup[:, 2], yup[:, 1]), axis=-1)


def glb_color(data: bytes) -> list[float]:
    (json_len,) = struct.unpack_from("<I", data, 12)
    doc = json.loads(data[20 : 20 + json_len])
    return doc["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"][:3]


# ---------------------------------------------------------------------------
# The CAD frame
# ---------------------------------------------------------------------------
def test_frame_units_up_axis_and_offset() -> None:
    p = np.array([[1000.0, 2000.0, 3000.0]])
    assert np.allclose(CadFrame().to_base(p), [[1, 2, 3]])
    assert np.allclose(CadFrame(unit="m").to_base(p), [[1000, 2000, 3000]])
    assert np.allclose(CadFrame(unit="in").to_base(np.array([[10.0, 0, 0]])), [[0.254, 0, 0]])
    # Y-up: CAD +Y is the robot's +Z, CAD +Z is the robot's -Y
    assert np.allclose(CadFrame(up="y").to_base(p), [[1, -3, 2]])
    assert np.allclose(CadFrame(offset=(0.1, 0, -0.2)).to_base(p), [[1.1, 2, 2.8]])


def test_parse_frame_and_its_refusals() -> None:
    assert parse_frame(None) == CadFrame()
    frame = parse_frame({"unit": "in", "up": "y", "offset": [0, 0.5, 1]})
    assert frame == CadFrame("in", "y", (0.0, 0.5, 1.0))
    for bad, words in [
        ({"unit": "cm"}, "mm, m or in"),
        ({"up": "x"}, "z or y"),
        ({"offset": [0, 0]}, "three numbers"),
        ({"offset": [0, 0, math.inf]}, "finite"),
        ("mm", "an object"),
    ]:
        with pytest.raises(CadError, match=words):
            parse_frame(bad)


def test_parse_parts_reads_base64_and_lists() -> None:
    points, tris = box((10, 10, 10), (0, 0, 0))
    raw = [
        {
            "name": "a",
            "link": "base",
            "positions": base64.b64encode(points.astype("<f4").tobytes()).decode(),
            "indices": base64.b64encode(tris.astype("<u4").tobytes()).decode(),
            "color": [0.5, 2, -1],
        },
        {
            "name": "b",
            "link": "base",
            "positions": points.ravel().tolist(),
            "indices": tris.ravel().tolist(),
        },
    ]
    a, b = parse_parts(raw)
    assert np.allclose(a.positions, points) and np.array_equal(a.triangles, tris)
    assert a.color == (0.5, 1.0, 0.0)  # clamped
    assert b.color is None and np.allclose(b.positions, points)


@pytest.mark.parametrize(
    ("raw", "words"),
    [
        ([], "nothing is assigned"),
        ([{"name": "a", "link": None, "positions": [], "indices": []}], "has no link"),
        (
            [{"name": "a", "link": "x", "positions": [0, 0, 0], "indices": [0, 0, 1]}],
            "doesn't exist",
        ),
        ([{"name": "a", "link": "x", "positions": [0, 0], "indices": []}], "threes"),
        ([{"name": "a", "link": "x", "positions": "%%", "indices": []}], "base64"),
        ([{"name": "a", "link": "x", "positions": [0, 0, 0], "indices": []}], "no triangles"),
    ],
)
def test_parse_parts_refusals(raw: Any, words: str) -> None:
    with pytest.raises(CadError, match=words):
        parse_parts(raw)


def test_too_many_triangles(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(cad_attach, "MAX_TRIANGLES", 20)
    points, tris = box((10, 10, 10), (0, 0, 0))
    one = {
        "name": "a",
        "link": "base",
        "positions": points.ravel().tolist(),
        "indices": tris.ravel().tolist(),
    }
    parse_parts([one])
    with pytest.raises(CadError, match="more than 20 triangles"):
        parse_parts([one, one])


# ---------------------------------------------------------------------------
# Placing parts on links
# ---------------------------------------------------------------------------
def test_parts_land_in_their_link_frames() -> None:
    draft = draft_of("two_link_arm")
    result = attach_cad(draft, frames_of(draft), parts_of("Base", "Upper_Link", "Fore Link"))
    links = {link["name"]: link for link in result.robot["links"]}
    by_link = {}
    for name, link in links.items():
        (visual,) = link["visuals"]
        assert visual["shape"] == "mesh" and visual["collide"] is False
        assert visual["uri"].startswith("meshes/two_link_arm/cad_")
        by_link[name] = glb_points(result.meshes[visual["uri"]])
    # base: as modelled (the base frame is the CAD frame)
    assert np.allclose(by_link["base"].min(axis=0), [-0.1, -0.1, 0], atol=1e-6)
    assert np.allclose(by_link["base"].max(axis=0), [0.1, 0.1, 0.12], atol=1e-6)
    # upper_link: the shoulder is at z = 0.12, so the box starts at the link origin
    assert np.allclose(by_link["upper_link"].min(axis=0), [0, -0.03, 0], atol=1e-6)
    assert np.allclose(by_link["upper_link"].max(axis=0), [0.3, 0.03, 0.03], atol=1e-6)
    # fore_link: the elbow is at x = 0.3, z = 0.15
    assert np.allclose(by_link["fore_link"].min(axis=0), [0, -0.025, 0], atol=1e-6)
    assert np.allclose(by_link["fore_link"].max(axis=0), [0.25, 0.025, 0.025], atol=1e-6)
    # the input is not changed
    assert draft["links"][1]["visuals"][0]["shape"] == "hull"


def test_parts_follow_their_joints() -> None:
    """A part drawn in the zero pose, placed by FK at another pose, is where the
    zero-pose CAD point moves with its link."""
    draft = draft_of("two_link_arm")
    result = attach_cad(draft, frames_of(draft), parts_of("Fore Link"))
    model = load_robot_text(yaml.safe_dump(result.robot, sort_keys=False), "t.yaml")
    uri = result.robot["links"][2]["visuals"][0]["uri"]
    local = glb_points(result.meshes[uri])
    q = [0.7, -1.1]
    world = forward_kinematics(model, q).links["fore_link"]
    moved = local @ world[:3, :3].T + world[:3, 3]
    # the far corner of the fore link box sits at the tool tip's height and distance
    tip = forward_kinematics(model, q).end_effectors["tip"][:3, 3]
    nearest = np.min(np.linalg.norm(moved[:, :2] - tip[:2], axis=1))
    assert nearest < 0.026  # the box's corner is half its 50 mm width from the tip line


def test_collision_capsule_and_schema() -> None:
    draft = draft_of("two_link_arm")
    assert draft["schema"] != SCHEMA_ID_V2
    result = attach_cad(draft, frames_of(draft), parts_of("Upper_Link"))
    link = result.robot["links"][1]
    (capsule,) = link["collisions"]
    assert capsule["shape"] == "capsule" and capsule["name"] == CAPSULE_NAME
    assert 0.03 < capsule["radius"] < 0.04  # half the box's 60 x 30 mm cross diagonal
    assert result.robot["schema"] == SCHEMA_ID_V2
    assert any("capsule" in w for w in result.warnings)
    # the other links keep their shapes
    assert result.robot["links"][0] == draft["links"][0]
    load_robot_text(yaml.safe_dump(result.robot, sort_keys=False), "t.yaml")


def test_keep_shapes_keeps_the_old_visuals_and_their_collision() -> None:
    draft = draft_of("two_link_arm")
    result = attach_cad(draft, frames_of(draft), parts_of("Upper_Link"), keep_shapes=True)
    link = result.robot["links"][1]
    assert [v["shape"] for v in link["visuals"]] == ["hull", "mesh"]
    assert "collisions" not in link  # the hull still collides
    assert result.robot["schema"] == draft["schema"]


def test_a_second_import_replaces_the_first() -> None:
    draft = draft_of("two_link_arm")
    frames = frames_of(draft)
    first = attach_cad(draft, frames, parts_of("Upper_Link"))
    second = attach_cad(
        first.robot, frames, parts_of("Upper_Link", color=(1, 0, 0)), keep_shapes=True
    )
    link = second.robot["links"][1]
    assert [v["shape"] for v in link["visuals"]] == ["mesh"]  # the old CAD mesh went
    assert link["visuals"][0]["uri"] != first.robot["links"][1]["visuals"][0]["uri"]
    assert [c["name"] for c in link["collisions"]] == [CAPSULE_NAME]


def test_one_file_per_colour() -> None:
    draft = draft_of("two_link_arm")
    red = parts_of("Upper_Link", color=(1, 0, 0))
    plain = [CadPart("bolt", "upper_link", red[0].positions, red[0].triangles, None)]
    result = attach_cad(draft, frames_of(draft), [*red, *plain])
    visuals = result.robot["links"][1]["visuals"]
    assert len(visuals) == 2 and len(result.meshes) == 2
    assert glb_color(result.meshes[visuals[0]["uri"]]) == [1, 0, 0]
    assert visuals[1]["material"] == "arm"  # no colour in the CAD: the link's material


def test_unknown_link_and_limits(monkeypatch: pytest.MonkeyPatch) -> None:
    draft = draft_of("two_link_arm")
    points, tris = box((10, 10, 10), (0, 0, 0))
    with pytest.raises(CadError, match="link 'link_9', which robot 'two_link_arm' doesn't have"):
        attach_cad(draft, frames_of(draft), [CadPart("x", "link_9", points, tris)])
    with pytest.raises(CadError, match="nothing is assigned"):
        attach_cad(draft, frames_of(draft), [])
    monkeypatch.setattr(cad_attach, "MAX_GLB_BYTES", 100)
    with pytest.raises(CadError, match="more than 0 MB"):
        attach_cad(draft, frames_of(draft), parts_of("Base"))


# ---------------------------------------------------------------------------
# The route
# ---------------------------------------------------------------------------
@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    folder = tmp_path / "data"
    monkeypatch.setenv(HOME_ENV, str(folder))
    return folder


@pytest.fixture
def client(home: Path) -> TestClient:
    return TestClient(create_app(web_dir=None))


def wire(*names: str, link: str | None = None, color: list[float] | None = None) -> list[dict]:
    out = []
    for name in names:
        size, centre, own = BOXES[name]
        points, tris = box(size, centre)
        out.append(
            {
                "name": name,
                "link": link or own,
                "positions": base64.b64encode(points.astype("<f4").tobytes()).decode(),
                "indices": base64.b64encode(tris.astype("<u4").tobytes()).decode(),
                "color": color,
            }
        )
    return out


def save_copy(client: TestClient, name: str = "my_arm") -> None:
    draft = {**draft_of("two_link_arm"), "name": name}
    assert client.put(f"/api/editor/robots/{name}", json={"robot": draft}).status_code == 201


def test_route_attaches_saves_and_serves(client: TestClient, home: Path) -> None:
    save_copy(client)
    reply = client.post(
        "/api/editor/robots/my_arm/cad",
        json={"parts": wire("Base", "Upper_Link", "Fore Link", color=[0.2, 0.4, 0.6])},
    )
    assert reply.status_code == 200, reply.text
    body = reply.json()
    assert body["name"] == "my_arm" and len(body["meshes"]) == 3
    for uri in body["meshes"]:
        assert (home / "robots" / uri).is_file()
        served = client.get(f"/api/robots/my_arm/{uri}")
        assert served.status_code == 200 and served.content[:4] == b"glTF"
    # the saved file is the reply's robot, and it loads with mesh visuals
    saved = client.get("/api/editor/robots/my_arm/draft").json()["robot"]
    assert saved == body["robot"]
    model = client.get("/api/robots/my_arm")
    assert model.status_code == 200, model.text


def test_route_removes_the_earlier_import(client: TestClient, home: Path) -> None:
    save_copy(client)
    first = client.post("/api/editor/robots/my_arm/cad", json={"parts": wire("Upper_Link")}).json()
    second = client.post(
        "/api/editor/robots/my_arm/cad",
        json={"parts": wire("Upper_Link", color=[1, 0, 0]), "frame": {"unit": "mm", "up": "z"}},
    ).json()
    folder = home / "robots" / "meshes" / "my_arm"
    assert sorted(p.name for p in folder.iterdir()) == sorted(
        u.split("/")[-1] for u in second["meshes"]
    )
    assert first["meshes"] != second["meshes"]


@pytest.mark.parametrize(
    ("robot", "body", "status", "words"),
    [
        ("nope", {"parts": []}, 404, "no robot named 'nope'"),
        ("two_link_arm", {"parts": []}, 409, "save it as your own copy first"),
        ("my_arm", {"parts": []}, 422, "nothing is assigned"),
        (
            "my_arm",
            {"parts": wire("Base", link="link_9")},
            422,
            "which robot 'my_arm' doesn't have",
        ),
        ("my_arm", {"parts": wire("Base"), "frame": {"unit": "cm"}}, 422, "mm, m or in"),
        ("my_arm", {"parts": wire("Base"), "keep_shapes": "yes"}, 400, "true or false"),
    ],
)
def test_route_refusals(
    client: TestClient, robot: str, body: dict, status: int, words: str
) -> None:
    save_copy(client)
    reply = client.post(f"/api/editor/robots/{robot}/cad", json=body)
    assert reply.status_code == status, reply.text
    assert words in reply.json()["detail"]
