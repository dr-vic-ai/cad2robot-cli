"""Tests for hierarchical attachment ordering."""

from __future__ import annotations

import pathlib

import trimesh
from cad2robot.generator import build_model, generate_urdf
from cad2robot.utils import element

def _export_mesh(mesh: trimesh.Trimesh, path: pathlib.Path) -> None:
    """Export *mesh* to STL at *path*."""
    mesh.export(str(path), file_type="stl")


def test_09_three_part_chain_ordering(tmp_path):
    """Base link, then two joint parts stacked in Z; expect base->zeta->alpha."""
    # Create simple cube mesh (0.2 size) and translate to desired positions.
    cube = trimesh.creation.box(extents=(0.2, 0.2, 0.2))

    base = cube.copy()
    base.apply_translation((0, 0, 0))  # occupies z [0, 0.2]
    base_path = tmp_path / "base_link.stl"
    _export_mesh(base, base_path)

    zeta = cube.copy()
    zeta.apply_translation((0, 0, 0.2))  # occupies z [0.2, 0.4]
    zeta_path = tmp_path / "zeta_joint.stl"
    _export_mesh(zeta, zeta_path)

    alpha = cube.copy()
    alpha.apply_translation((0, 0, 0.4))  # occupies z [0.4, 0.6]
    alpha_path = tmp_path / "alpha_joint.stl"
    _export_mesh(alpha, alpha_path)

    model = build_model(tmp_path)
    urdf = generate_urdf(model)
    root = element("robot")  # dummy to parse with ElementTree
    import xml.etree.ElementTree as ET

    root = ET.fromstring(urdf.encode("utf-8"))
    # Find joint elements and map child -> parent
    joints = {el.get("name"): (el.find("parent").get("link"), el.find("child").get("link")) for el in root.findall("joint")}
    # Expect alpha joint's parent to be zeta, not base
    assert joints["alpha"][0] == "zeta"


def test_10_sideways_chain_ordering(tmp_path):
    """Three parts aligned along X; expect base->mid->end."""
    cube = trimesh.creation.box(extents=(0.2, 0.2, 0.2))

    base = cube.copy()
    base.apply_translation((0, 0, 0))
    base_path = tmp_path / "base_link.stl"
    _export_mesh(base, base_path)

    mid = cube.copy()
    mid.apply_translation((0.2, 0, 0))
    mid_path = tmp_path / "mid_joint.stl"
    _export_mesh(mid, mid_path)

    end = cube.copy()
    end.apply_translation((0.4, 0, 0))
    end_path = tmp_path / "end_joint.stl"
    _export_mesh(end, end_path)

    model = build_model(tmp_path)
    urdf = generate_urdf(model)
    import xml.etree.ElementTree as ET

    root = ET.fromstring(urdf.encode("utf-8"))
    joints = {el.get("name"): (el.find("parent").get("link"), el.find("child").get("link")) for el in root.findall("joint")}
    # The joint for 'end' should have parent 'mid'
    assert joints["end"][0] == "mid"
