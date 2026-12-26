"""cad2robot: headless CAD-export to URDF/MJCF conversion."""

from .utils import compute_convex_hull, export_obj
from .parser import MeshLoadError, discover_files, load_mesh
from .generator import (
    Joint,
    Link,
    Model,
    NoInputFilesError,
    build_model,
    export_collision_meshes,
    generate_mjcf,
    generate_urdf,
)

__all__ = [
    "Joint",
    "Link",
    "Model",
    "MeshLoadError",
    "NoInputFilesError",
    "build_model",
    "compute_convex_hull",
    "discover_files",
    "export_collision_meshes",
    "export_obj",
    "generate_mjcf",
    "generate_urdf",
    "load_mesh",
]

__version__ = "0.1.0"

