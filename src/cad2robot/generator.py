"""Model assembly and deterministic URDF/MJCF generation."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Tuple

import numpy as np
import trimesh

from .parser import discover_files, load_mesh
from .utils import (
    DEFAULT_DENSITY,
    compute_convex_hull,
    element,
    export_obj,
    has_marker,
    mass_properties,
    serialize_xml,
    strip_marker,
)

# Tolerance for bounding‑box contact detection (meters). Small enough to treat exact touches as true.
_BOX_TOL = 1e-6

DEFAULT_JOINT_PREFIX = "_joint_"
LINK_MARKER = "_link_"
COLLISION_SUFFIX = "_convex.obj"


class NoInputFilesError(FileNotFoundError):
    """Raised when the input directory holds no STL/STEP files."""


@dataclass
class Link:
    name: str
    mesh: trimesh.Trimesh
    source: Path


@dataclass
class Joint:
    name: str
    joint_type: str
    parent: str
    child: str


@dataclass
class Model:
    name: str
    links: List[Link] = field(default_factory=list)
    joints: List[Joint] = field(default_factory=list)

    def link(self, name: str) -> Link | None:
        for candidate in self.links:
            if candidate.name == name:
                return candidate
        return None


def _bounds(mesh: trimesh.Trimesh) -> Tuple[np.ndarray, np.ndarray]:
    """Return (min, max) bounds of *mesh* as numpy arrays."""
    return mesh.bounds[0], mesh.bounds[1]


def _box_distance(a_min: np.ndarray, a_max: np.ndarray, b_min: np.ndarray, b_max: np.ndarray) -> float:
    """Return the Euclidean distance between two axis‑aligned boxes (0 if they intersect)."""
    sep = np.maximum(0.0, np.maximum(b_min - a_max, a_min - b_max))
    return float(np.linalg.norm(sep))


def _boxes_touch(a_min: np.ndarray, a_max: np.ndarray, b_min: np.ndarray, b_max: np.ndarray) -> bool:
    """Return True if two boxes intersect or touch (within tolerance)."""
    return _box_distance(a_min, a_max, b_min, b_max) <= _BOX_TOL


def build_model(
    input_dir: str | Path,
    joint_prefix: str = DEFAULT_JOINT_PREFIX,
) -> Model:
    """Build a link/joint model from the naming conventions in *input_dir*.

    The algorithm:
    1. Load all STL/STEP files, classifying each as a joint file (contains *joint_prefix*)
       or a plain link file (contains *LINK_MARKER* or none).
    2. The first non‑joint link becomes the root of the assembly.
    3. Remaining parts are attached iteratively to the already‑attached part whose
       bounding box is *nearest* (minimum Euclidean distance).  If multiple parts are
       equally near, the first encountered is used.  If no part is found (should not happen
       after the root), the part is attached to the world.
    4. Joint type is ``revolute`` for joint files, otherwise ``fixed``.
    """
    files = discover_files(input_dir)
    if not files:
        raise NoInputFilesError("No STL/STEP files found in input directory.")

    directory = Path(input_dir)
    model = Model(name=directory.resolve().name or "robot")

    # Load meshes and classify
    entries = []
    for path in files:
        stem = path.stem
        mesh = load_mesh(path)

        is_joint = bool(joint_prefix and has_marker(stem, joint_prefix))
        # Determine logical name by stripping the appropriate marker
        if is_joint:
            name = strip_marker(stem, joint_prefix)
        else:
            name = strip_marker(stem, LINK_MARKER)

        entries.append(
            {
                "path": path,
                "mesh": mesh,
                "is_joint": is_joint,
                "name": name,
                "bounds": _bounds(mesh),
            }
        )

    # Identify root link: first entry that is NOT a joint
    root_entry = None
    for e in entries:
        if not e["is_joint"]:
            root_entry = e
            break
    if root_entry is None:
        # All entries are joints – pick the first as root
        root_entry = entries[0]

    # Add root link
    model.links.append(Link(root_entry["name"], root_entry["mesh"], root_entry["path"]))
    attached = {root_entry["name"]: root_entry}

    # If the root entry is a joint, create a revolute joint linking it to the world
    if root_entry["is_joint"]:
        model.joints.append(Joint(root_entry["name"], "revolute", "world", root_entry["name"]))

    # Prepare list of remaining entries
    remaining = [e for e in entries if e is not root_entry]

    # Iteratively attach the nearest remaining part
    while remaining:
        # Find the remaining entry with the smallest distance to any attached part
        best_entry = None
        best_parent = "world"
        best_distance = None

        for entry in remaining:
            # Determine nearest parent for this entry
            nearest_parent = "world"
            nearest_dist = None
            for parent_entry in attached.values():
                dist = _box_distance(
                    entry["bounds"][0],
                    entry["bounds"][1],
                    parent_entry["bounds"][0],
                    parent_entry["bounds"][1],
                )
                if nearest_dist is None or dist < nearest_dist:
                    nearest_dist = dist
                    nearest_parent = parent_entry["name"]

            # Compare with global best
            if best_distance is None or (nearest_dist is not None and nearest_dist < best_distance):
                best_distance = nearest_dist
                best_entry = entry
                best_parent = nearest_parent

        # Attach the best entry
        if best_entry is None:
            # Fallback (should not happen)
            best_entry = remaining[0]
            best_parent = "world"

        # Record link
        model.links.append(Link(best_entry["name"], best_entry["mesh"], best_entry["path"]))
        # Determine joint type
        joint_type = "revolute" if best_entry["is_joint"] else "fixed"
        model.joints.append(Joint(best_entry["name"], joint_type, best_parent, best_entry["name"]))

        # Mark as attached
        attached[best_entry["name"]] = best_entry
        remaining.remove(best_entry)

    return model


def collision_filename(link: Link, simplify: bool) -> str:
    """Name of the mesh referenced for a link's URDF geometry."""
    return f"{link.name}{COLLISION_SUFFIX}" if simplify else link.source.name


def mjcf_mesh_filename(link: Link) -> str:
    """Name of the mesh referenced for a link's MJCF asset (always convex hull)."""
    return f"{link.name}{COLLISION_SUFFIX}"


def export_collision_meshes(
    model: Model, output_dir: str | Path, density: float = DEFAULT_DENSITY
) -> list[Path]:
    """Write a convex‑hull OBJ per link into *output_dir*."""
    target_dir = Path(output_dir)
    written: list[Path] = []
    for link in model.links:
        hull = compute_convex_hull(link.mesh)
        written.append(export_obj(hull, target_dir / f"{link.name}{COLLISION_SUFFIX}"))
    return written


def generate_urdf(
    model: Model, simplify: bool = False, density: float = DEFAULT_DENSITY
) -> str:
    """Generate a URDF document for *model*."""
    robot = element("robot", name=model.name)

    for link in model.links:
        link_el = element("link", name=link.name)

        mesh_file = collision_filename(link, simplify)
        visual = element("visual")
        visual_geometry = element("geometry")
        visual_geometry.append(element("mesh", filename=mesh_file))
        visual.append(visual_geometry)

        collision = element("collision")
        collision_geometry = element("geometry")
        collision_geometry.append(element("mesh", filename=mesh_file))
        collision.append(collision_geometry)

        mass, inertia = mass_properties(link.mesh, density)
        inertial = element("inertial")
        inertial.append(element("mass", value=f"{mass:.6f}"))
        inertial.append(
            element(
                "inertia",
                ixx=f"{inertia[0]:.6f}",
                ixy="0.000000",
                ixz="0.000000",
                iyy=f"{inertia[1]:.6f}",
                iyz="0.000000",
                izz=f"{inertia[2]:.6f}",
            )
        )
        link_el.append(inertial)
        link_el.append(visual)
        link_el.append(collision)
        robot.append(link_el)

    for joint in model.joints:
        joint_el = element("joint", name=joint.name, type=joint.joint_type)
        joint_el.append(element("parent", link=joint.parent))
        joint_el.append(element("child", link=joint.child))
        if joint.joint_type == "revolute":
            joint_el.append(
                element(
                    "limit",
                    lower="-3.141593",
                    upper="3.141593",
                    effort="100.0",
                    velocity="3.141593",
                )
            )
            joint_el.append(element("axis", xyz="0 0 1"))
        robot.append(joint_el)

    return serialize_xml(robot)


def generate_mjcf(
    model: Model, simplify: bool = False, density: float = DEFAULT_DENSITY
) -> str:
    """Generate a MuJoCo MJCF document for *model*."""
    root = element("mujoco")

    asset = element("asset")
    for link in model.links:
        asset.append(
            element(
                "mesh",
                name=link.name,
                file=mjcf_mesh_filename(link),
            )
        )
    root.append(asset)

    # Group joints by their parent link name
    joints_by_parent: dict[str, list[Joint]] = {}
    for joint in model.joints:
        joints_by_parent.setdefault(joint.parent, []).append(joint)

    worldbody = element("worldbody")
    root.append(worldbody)

    # Links that are children of any joint are not top‑level bodies
    child_names = {joint.child for joint in model.joints}
    for link in model.links:
        if link.name in child_names:
            continue
        _append_body(worldbody, link, model, joints_by_parent, density, set())

    return serialize_xml(root)


def _append_body(
    parent_el,
    link: Link,
    model: Model,
    joints_by_parent: dict[str, list[Joint]],
    density: float,
    visited: set[str],
) -> None:
    body = element("body", name=link.name, pos="0 0 0")
    parent_el.append(body)

    if link.name in visited:
        return
    visited = visited | {link.name}

    body.append(_geom(link))
    body.append(_inertial(link, density))

    for joint in joints_by_parent.get(link.name, []):
        child = model.link(joint.child)
        if child is None:
            continue
        _append_child_body(
            body, child, model, joints_by_parent, density, visited, joint
        )


def _append_child_body(
    parent_el,
    link: Link,
    model: Model,
    joints_by_parent: dict[str, list[Joint]],
    density: float,
    visited: set[str],
    joint: Joint,
) -> None:
    body = element("body", name=link.name, pos="0 0 0")
    parent_el.append(body)

    if joint.joint_type == "revolute":
        body.append(
            element(
                "joint",
                name=joint.name,
                type="hinge",
                axis="0 0 1",
                range="-3.141593 3.141593",
            )
        )

    body.append(_geom(link))
    body.append(_inertial(link, density))

    if link.name in visited:
        return
    visited = visited | {link.name}

    for child_joint in joints_by_parent.get(link.name, []):
        child = model.link(child_joint.child)
        if child is None:
            continue
        _append_child_body(
            body, child, model, joints_by_parent, density, visited, child_joint
        )


def _geom(link: Link):
    return element(
        "geom",
        name=f"{link.name}_collision",
        type="mesh",
        mesh=link.name,
        contype="1",
        conaffinity="0",
    )


def _inertial(link: Link, density: float):
    mass, _ = mass_properties(link.mesh, density)
    return element(
        "inertial",
        pos="0.000000 0.000000 0.000000",
        mass=f"{mass:.6f}",
        diaginertia="1e-06 1e-06 1e-06",
    )
