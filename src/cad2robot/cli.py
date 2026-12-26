"""Command line interface for cad2robot-cli."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .generator import (
    DEFAULT_JOINT_PREFIX,
    NoInputFilesError,
    build_model,
    export_collision_meshes,
    generate_mjcf,
    generate_urdf,
)
from .parser import MeshLoadError, discover_files
from .utils import DEFAULT_DENSITY

NO_FILES_MESSAGE = "No STL/STEP files found in input directory."


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="cad2robot-cli",
        description="Convert CAD exports (STL / tessellated STEP) to URDF or MJCF.",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    convert = subparsers.add_parser("convert", help="convert an input directory")
    convert.add_argument("--input", required=True, help="directory of CAD exports")
    convert.add_argument(
        "--format",
        choices=("urdf", "mjcf"),
        default="urdf",
        help="target robot description format",
    )
    convert.add_argument("--output", required=True, help="path of the XML file to write")
    convert.add_argument(
        "--joint-prefix",
        default=DEFAULT_JOINT_PREFIX,
        help="file-name marker that identifies joint files (default: %(default)s)",
    )
    convert.add_argument(
        "--simplify",
        action="store_true",
        help="export convex-hull collision meshes as *_convex.obj",
    )
    convert.add_argument(
        "--density",
        type=float,
        default=DEFAULT_DENSITY,
        help="uniform density in kg/m^3 used for mass/inertia defaults",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    try:
        files = discover_files(args.input)
    except FileNotFoundError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    if not files:
        print(NO_FILES_MESSAGE, file=sys.stderr)
        return 1

    try:
        model = build_model(args.input, joint_prefix=args.joint_prefix)
        if args.format == "mjcf":
            document = generate_mjcf(model, simplify=args.simplify, density=args.density)
        else:
            document = generate_urdf(model, simplify=args.simplify, density=args.density)
    except (MeshLoadError, NoInputFilesError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(document, encoding="utf-8")

    # MJCF assets always reference the generated *_convex.obj collision meshes
    # (MuJoCo cannot read ASCII STL), so they are written unconditionally for
    # that format; for URDF they are written only when --simplify is given.
    if args.simplify or args.format == "mjcf":
        export_collision_meshes(model, output_path.parent, density=args.density)

    print(f"Wrote {output_path}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
