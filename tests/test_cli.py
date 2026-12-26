"""Acceptance tests for cad2robot-cli, one per numbered spec test."""

from __future__ import annotations

import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

from cad2robot.cli import main
from cad2robot.generator import build_model, generate_urdf
from cad2robot.parser import load_mesh
from cad2robot.utils import compute_convex_hull

FIXTURES = Path(__file__).parent / "fixtures"


def _copy(name: str, target: Path) -> Path:
    dest = target / name
    shutil.copy(FIXTURES / name, dest)
    return dest


def test_01_base_stl_has_twelve_faces(tmp_path):
    stl = _copy("base.stl", tmp_path)
    mesh = load_mesh(stl)
    assert len(mesh.faces) == 12


def test_02_convex_hull_of_unit_cube(tmp_path):
    stl = _copy("base.stl", tmp_path)
    mesh = load_mesh(stl)
    hull = compute_convex_hull(mesh)
    assert len(hull.vertices) == 8


def test_03_urdf_links_and_joints(tmp_path):
    input_dir = tmp_path / "cad"
    input_dir.mkdir()
    _copy("base_link.stl", input_dir)
    _copy("shoulder_joint.stl", input_dir)

    model = build_model(input_dir)
    document = generate_urdf(model)

    # Parsed from bytes so the check works whether or not a declaration is
    # emitted; the structure (tag + attributes) is what matters, not markup.
    root = ET.fromstring(document.encode("utf-8"))
    links = {el.get("name") for el in root.findall("link")}
    assert "base" in links

    joints = {el.get("name"): el.get("type") for el in root.findall("joint")}
    assert joints.get("shoulder") == "revolute"


def test_04_tessellated_step_parses(tmp_path):
    step = _copy("sample.step", tmp_path)
    mesh = load_mesh(step)
    assert len(mesh.faces) > 0


def test_05_mjcf_asset_references_convex_mesh(tmp_path):
    # The spec expects the asset to reference "base_convex.obj", which is the
    # collision-mesh naming convention produced by --simplify (see the spec's
    # own MJCF example, which passes --simplify), so the flag is included.
    input_dir = tmp_path / "cad"
    input_dir.mkdir()
    _copy("base.stl", input_dir)
    output = tmp_path / "robot.xml"

    code = main(
        [
            "convert",
            "--input",
            str(input_dir),
            "--format",
            "mjcf",
            "--output",
            str(output),
            "--simplify",
        ]
    )
    assert code == 0

    root = ET.parse(output).getroot()
    asset = root.find("asset")
    assert asset is not None
    mesh_el = asset.find("mesh")
    assert mesh_el is not None
    assert mesh_el.get("name") == "base"
    assert mesh_el.get("file") == "base_convex.obj"


def test_06_joint_prefix_is_stripped(tmp_path):
    input_dir = tmp_path / "cad"
    input_dir.mkdir()
    _copy("shoulder_joint.stl", input_dir)
    output = tmp_path / "robot.urdf"

    code = main(
        [
            "convert",
            "--input",
            str(input_dir),
            "--format",
            "urdf",
            "--output",
            str(output),
            "--joint-prefix",
            "_joint_",
        ]
    )
    assert code == 0

    root = ET.parse(output).getroot()
    joint_names = [el.get("name") for el in root.findall("joint")]
    assert "shoulder" in joint_names


def test_07_empty_input_directory_fails(tmp_path, capsys):
    empty = tmp_path / "empty"
    empty.mkdir()
    output = tmp_path / "robot.urdf"

    code = main(
        [
            "convert",
            "--input",
            str(empty),
            "--format",
            "urdf",
            "--output",
            str(output),
        ]
    )
    assert code == 1

    captured = capsys.readouterr()
    assert "No STL/STEP files found in input directory." in (
        captured.out + captured.err
    )


def test_08_collision_obj_is_valid_wavefront(tmp_path):
    input_dir = tmp_path / "cad"
    input_dir.mkdir()
    _copy("base.stl", input_dir)
    output = tmp_path / "robot.urdf"

    code = main(
        [
            "convert",
            "--input",
            str(input_dir),
            "--format",
            "urdf",
            "--output",
            str(output),
            "--simplify",
        ]
    )
    assert code == 0

    obj_path = tmp_path / "base_convex.obj"
    assert obj_path.is_file()

    lines = obj_path.read_text(encoding="utf-8").splitlines()
    assert lines, "OBJ file is empty"
    assert lines[0].startswith("#") or lines[0].startswith("v ")
    assert any(line.startswith("v ") for line in lines)
    assert any(line.startswith("f ") for line in lines)
