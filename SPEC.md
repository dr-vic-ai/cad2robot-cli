# cad2robot-cli

## Problem
Robotics pipelines that generate CAD exports (STEP/STL) via AI or automated tools lack a lightweight, headless converter to simulation-ready URDF or MuJoCo MJCF formats. Manual conversion is slow, error-prone, and requires heavy desktop CAD software or complex build chains.

## Who it is for
Solo robotics developers, simulation engineers, and AI agent pipelines that produce CAD exports and need deterministic URDF/MJCF files for ROS2 or MuJoCo without GUI or network dependencies.

## Scope (v0.1)
- CLI entry point accepting an input directory and target format (`urdf` or `mjcf`).
- Parses STL and tessellated STEP files using `trimesh`.
- Auto-generates joint definitions using file naming conventions (`_joint_`, `_link_`) and spatial proximity heuristics.
- Produces simplified collision meshes (convex hulls) from input STLs.
- Outputs valid URDF or MJCF XML with embedded or referenced collision assets.
- Dependencies: Python 3.11+, `trimesh`, `lxml` (2 well-known packages).

## Non-goals
- Semantic understanding of CAD intent, assembly constraints, or kinematic chains.
- Native B-Rep STEP kernel support or complex assembly tree reconstruction.
- GUI, web UI, or runtime network access.
- Accurate dynamic parameter tuning (mass/inertia use uniform density defaults).

## Interface
```bash
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf
cad2robot-cli convert --input ./cad_exports --format mjcf --output robot.xml --simplify
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf --joint-prefix _joint_
```

## Layout
```
cad2robot-cli/
├── pyproject.toml
├── src/
│   └── cad2robot/
│       ├── __init__.py
│       ├── cli.py
│       ├── parser.py
│       ├── generator.py
│       └── utils.py
└── tests/
    ├── fixtures/
    │   ├── base.stl
    │   ├── base_link.stl
    │   ├── shoulder_joint.stl
    │   └── sample.step
    └── test_cli.py
```

## Tests
1. Input: `tests/fixtures/base.stl` (contains exactly 12 triangles). Expected: `parser.load_mesh()` returns a mesh with `len(mesh.faces) == 12`.
2. Input: `tests/fixtures/base.stl` (a unit cube). Expected: `utils.compute_convex_hull()` returns a mesh with `len(mesh.vertices) == 8`.
3. Input: Directory containing `tests/fixtures/base_link.stl` and `tests/fixtures/shoulder_joint.stl`. Expected: `generator.generate_urdf()` outputs XML containing `<link name="base"/>` and `<joint name="shoulder" type="revolute"/>`.
4. Input: `tests/fixtures/sample.step` (tessellated). Expected: `parser.load_mesh()` returns a mesh with `len(mesh.faces) > 0`.
5. Input: `--format mjcf` flag with `tests/fixtures/base.stl`. Expected: Output XML contains `<asset>` block with `<mesh name="base" file="base_convex.obj"/>`.
6. Input: `--joint-prefix _joint_` flag with `tests/fixtures/shoulder_joint.stl`. Expected: Output joint name is `shoulder` (prefix stripped).
7. Input: Empty input directory. Expected: CLI exits with code 1 and prints `"No STL/STEP files found in input directory."`
8. Input: `tests/fixtures/base.stl`. Expected: Collision mesh export writes `base_convex.obj` to output directory containing valid Wavefront OBJ format (starts with `v ` or `#` and includes `f ` face definitions).

## Difference from existing projects
- `Siddhartha-coder/UAV-Quadcopter-Simulation-using-Matlab-and-UAV-toolBox`: MATLAB/Simulink focused, requires heavy toolboxes, no CLI or programmatic API.
- `yhc007/CAD2Robot`: Rust/WASM core with React UI, requires WASM runtime and web environment, not headless.
- `ahmedsleem109/jointly-desktop-releases`: Windows desktop app, closed-source, no automated pipeline integration.
This project differs by being a lightweight Python CLI with zero GUI, deterministic XML generation, explicit collision mesh simplification, and direct CI/headless compatibility.

## Risks and open questions
- STEP parsing relies on tessellated data; native B-Rep STEP support is out of scope for v0.1.
- Auto-joint detection uses naming conventions and proximity; complex assemblies may require manual override.
- Custom naming convention: `*_convex.obj` collision meshes are generated locally and referenced by relative paths.
- Inertia defaults are uniform density; accurate dynamics require manual tuning.

## License
MIT

## Review notes
- Test 2: Changed fixture description to "unit cube" and expected vertex count to 8 to guarantee achievable convex hull result.
- Test 3: Updated fixture names to `base_link.stl` and `shoulder_joint.stl` to match the `_link_`/`_joint_` naming convention claim; adjusted expected XML accordingly.
- Test 4: Replaced URDF parsing test (unsupported by spec) with tessellated STEP parsing test aligned with `trimesh` scope.
- Test 6: Updated fixture to `shoulder_joint.stl` and expected output to `shoulder` to correctly demonstrate prefix stripping logic.
- Test 8: Refined OBJ format validation to standard Wavefront OBJ structure (`v `, `#`, `f `) instead of arbitrary string checks.
- Layout: Updated fixture filenames to match corrected tests.
- Risks: Changed "Invented format" to "Custom naming convention" since OBJ is a real, standardized mesh format.
- All tests now strictly align with stated methods, achievable fixture properties, and real file formats.
