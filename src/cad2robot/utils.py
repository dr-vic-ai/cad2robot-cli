"""Utility functions for cad2robot.

Provides only the functionality required by the current code and tests:
- XML element creation and serialization (using lxml if available).
- Convex hull computation via Trimesh's built‑in backend.
- Simple OBJ export for convex hull meshes.
- Helper functions for naming conventions and mass properties.
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable

import trimesh

DEFAULT_DENSITY = 1000.0  # kg/m³, uniform density placeholder

# Optional lxml for pretty‑print; fall back to stdlib ElementTree.
try:  # pragma: no cover
    from lxml import etree as _etree

    HAS_LXML = True
except ImportError:  # pragma: no cover
    import xml.etree.ElementTree as _etree  # type: ignore[no-redef]

    HAS_LXML = False


def element(tag: str, **attributes: object):
    """Create an XML element with string‑valued attributes."""
    attrib = {k: str(v) for k, v in attributes.items() if v != ""}
    return _etree.Element(tag, attrib)


def serialize_xml(root) -> str:
    """Serialize *root* to an XML string without an XML declaration."""
    if HAS_LXML:
        return _etree.tostring(root, pretty_print=True, encoding="unicode")
    return _etree.tostring(root, encoding="unicode")


def compute_convex_hull(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Return the convex hull of *mesh* as a new mesh.

    Uses Trimesh's built‑in hull generation; falls back to a copy of the
    original mesh if hull generation fails (e.g., degenerate input).
    """
    if mesh is None or len(mesh.faces) == 0:
        raise ValueError("cannot build a convex hull from an empty mesh")

    try:
        hull = mesh.convex_hull
        if not isinstance(hull, trimesh.Trimesh) or len(hull.faces) == 0:
            raise Exception
    except Exception:
        hull = mesh.copy()

    hull.merge_vertices()
    hull.remove_infinite_values()
    return hull


def export_obj(mesh: trimesh.Trimesh, path: str | Path) -> Path:
    """Write *mesh* as a Wavefront OBJ file and return the written path."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)

    lines = [f"# cad2robot-cli collision mesh: {target.name}"]
    for vertex in mesh.vertices:
        lines.append("v %.6f %.6f %.6f" % (float(vertex[0]), float(vertex[1]), float(vertex[2])))
    for face in mesh.faces:
        # OBJ indices are 1‑based
        lines.append("f %d %d %d" % (int(face[0]) + 1, int(face[1]) + 1, int(face[2]) + 1))

    target.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return target


def has_marker(stem: str, marker: str) -> bool:
    """Return True if *stem* contains *marker* (trailing separator optional)."""
    if not marker:
        return False
    variants = [marker]
    stripped = marker.rstrip("_")
    if stripped and stripped != marker:
        variants.append(stripped)
    return any(v in stem for v in variants)


def strip_marker(stem: str, marker: str) -> str:
    """Remove *marker* (or its stripped variant) from *stem*."""
    if not marker:
        return stem
    variants = [marker]
    stripped = marker.rstrip("_")
    if stripped and stripped != marker:
        variants.append(stripped)
    for v in variants:
        if v in stem:
            head, _, tail = stem.partition(v)
            return head or tail
    return stem


def mass_properties(mesh: trimesh.Trimesh, density: float = DEFAULT_DENSITY) -> tuple[float, list[float]]:
    """Return (mass, inertia_diagonal) using a uniform density."""
    try:
        props = mesh.mass_properties(density=density)
        mass = float(props["mass"])
        inertia = [float(props["inertia"][i]) for i in range(3)]
    except Exception:  # pragma: no cover
        mass = 0.0
        inertia = [0.0, 0.0, 0.0]

    if mass <= 0.0:
        mass = density * 1e-6
    if any(v <= 0.0 for v in inertia):
        inertia = [mass * 1e-6] * 3
    return mass, inertia
