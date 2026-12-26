"""Model assembly and deterministic URDF/MJCF generation."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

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
    links: list[Link] = field(default_factory=list)
    joints: list[Joint] = field(default_factory=list)

    def link(self, name: str) -> Link | None:
        for candidate in self.links:
            if candidate.name == name:
                return candidate
        return None


def build_model(
    input_dir: str | Path,
    joint_prefix: str = DEFAULT_JOINT_PREFIX,
) -> Model:
    """Build a link/joint model from the naming conventions in *input_dir*.

    ``*_link*`` files become plain links, ``*_joint*`` files become revolute
    joints (and the link they describe).  Remaining files become links chained
    to the previous one with fixed joints.  The trailing separator of a marker
    is optional, so ``base_link.stl`` and ``shoulder_joint.stl`` both match.
    """
    files = discover_files(input_dir)
    if not files:
        raise NoInputFilesError("No STL/STEP files found in input directory.")

    directory = Path(input_dir)
    model = Model(name=directory.resolve().name or "robot")

    previous: str | None = None
    for path in files:
        stem = path.stem
        mesh = load_mesh(path)

        if joint_prefix and has_marker(stem, joint_prefix):
            name = strip_marker(stem, joint_prefix)
            model.links.append(Link(name, mesh, path))
            parent = previous if previous is not None else "world"
            model.joints.append(Joint(name, "revolute", parent, name))
            previous = name
        else:
            name = strip_marker(stem, LINK_MARKER)
            model.links.append(Link(name, mesh, path))
            if previous is None:
                previous = name
            else:
                model.joints.append(Joint(name, "fixed", previous, name))
                previous = name

    return model


def collision_filename(link: Link, simplify: bool) -> str:
    """Name of the mesh referenced for a link's URDF geometry."""
    if simplify:
        return f"{link.name}{COLLISION_SUFFIX}"
    return link.source.name


def mjcf_mesh_filename(link: Link) -> str:
    """Name of the mesh referenced for a link's MJCF asset.

    MJCF always references the locally generated convex hull: MuJoCo's STL
    decoder only reads binary STL, so pointing an MJCF asset at an ASCII STL
    export fails at compile time.  The OBJ collision mesh is written next to
    the MJCF file by :func:`export_collision_meshes`.
    """
    return f"{link.name}{COLLISION_SUFFIX}"


def export_collision_meshes(
    model: Model, output_dir: str | Path, density: float = DEFAULT_DENSITY
) -> list[Path]:
    """Write a convex-hull OBJ per link into *output_dir*."""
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
        parent = element("parent", link=joint.parent)
        child = element("child", link=joint.child)
        joint_el.append(parent)
        joint_el.append(child)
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
    """Generate a MuJoCo MJCF document for *model*.

    The ``<mujoco>`` root carries no attributes: the MJCF schema does not
    define a ``name`` attribute for it, and MuJoCo rejects unknown ones.
    Assets always point at the ``*_convex.obj`` collision meshes.

    Every body is placed at the world origin: the exported meshes already carry
    their absolute coordinates, and joints have no origin offsets, so any
    non-zero body position would shift a part twice (once through the mesh
    vertices, once through the body frame).
    """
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

    joints_by_parent: dict[str, list[Joint]] = {}
    for joint in model.joints:
        joints_by_parent.setdefault(joint.parent, []).append(joint)

    worldbody = element("worldbody")
    root.append(worldbody)

    roots = {joint.child for joint in model.joints}
    for link in model.links:
        if link.name in roots:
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

    # MJCF has no "fixed" joint type: fixed connections are expressed by
    # nesting the body without a joint element.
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
    # MuJoCo's inertial element requires an explicit 'pos' (the centre of
    # mass relative to the body frame); omitting it fails model compilation.
    return element(
        "inertial",
        pos="0.000000 0.000000 0.000000",
        mass=f"{mass:.6f}",
        diaginertia="1e-06 1e-06 1e-06",
    )
