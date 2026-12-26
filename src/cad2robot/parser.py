"""Discovery and loading of CAD export meshes.

Supported inputs are STL files (handled by ``trimesh``) and *tessellated*
STEP files.  Native B-Rep STEP kernels are out of scope for v0.1: the STEP
reader only understands STEP files that already contain explicit triangle
vertices as ``CARTESIAN_POINT`` entities, grouped in threes.
"""

from __future__ import annotations

import re
from pathlib import Path

import trimesh

MESH_SUFFIXES = (".stl", ".step", ".stp")

_STEP_POINT_RE = re.compile(
    r"CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*"
    r"([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)"
    r"\s*,\s*([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)"
    r"\s*,\s*([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)"
    r"\s*\)\s*\)"
)


class MeshLoadError(ValueError):
    """Raised when a file cannot be interpreted as a mesh."""


def discover_files(input_dir: str | Path) -> list[Path]:
    """Return every STL/STEP file in *input_dir*, sorted by file name."""
    directory = Path(input_dir)
    if not directory.is_dir():
        raise FileNotFoundError(f"input directory does not exist: {directory}")
    files = [
        path
        for path in directory.iterdir()
        if path.is_file() and path.suffix.lower() in MESH_SUFFIXES
    ]
    return sorted(files, key=lambda path: path.name)


def load_mesh(path: str | Path) -> trimesh.Trimesh:
    """Load *path* as a single :class:`trimesh.Trimesh`."""
    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"mesh file does not exist: {file_path}")

    suffix = file_path.suffix.lower()
    if suffix == ".stl":
        return _load_stl(file_path)
    if suffix in (".step", ".stp"):
        return load_tessellated_step(file_path)
    raise MeshLoadError(f"unsupported file type: {file_path.name}")


def _load_stl(path: Path) -> trimesh.Trimesh:
    loaded = trimesh.load(str(path), force="mesh")
    if isinstance(loaded, trimesh.Scene):
        loaded = loaded.dump(concatenate=True)
    if not isinstance(loaded, trimesh.Trimesh):
        raise MeshLoadError(f"could not read a mesh from {path.name}")
    return loaded


def load_tessellated_step(path: str | Path) -> trimesh.Trimesh:
    """Parse a tessellated STEP file into a triangle mesh.

    Vertices are read from ``CARTESIAN_POINT('', (x, y, z))`` entities in file
    order and consumed three at a time as triangles.
    """
    file_path = Path(path)
    text = file_path.read_text(encoding="utf-8", errors="replace")

    points: list[tuple[float, float, float]] = []
    for match in _STEP_POINT_RE.finditer(text):
        points.append(
            (float(match.group(1)), float(match.group(2)), float(match.group(3)))
        )

    if len(points) < 3:
        raise MeshLoadError(
            f"{file_path.name} contains no tessellated CARTESIAN_POINT data"
        )

    usable = (len(points) // 3) * 3
    vertices = points[:usable]
    faces = [(i, i + 1, i + 2) for i in range(0, usable, 3)]
    return trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
