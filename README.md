# cad2robot-cli

A headless command-line converter that reads a directory of CAD exports (STL and tessellated STEP) and writes a robot description in URDF or MuJoCo MJCF. Link and joint names are derived from filename markers (`_link_`, `_joint_`), parts are chained in sorted-filename order, mass properties come from a uniform density, and an optional `--simplify` pass writes convex-hull collision meshes as Wavefront OBJ files next to the generated XML. It uses only `trimesh` and `lxml`, needs no GUI, and makes no network calls.

## How it works

```mermaid
flowchart TD
    A["cad2robot-cli convert"] --> B["cli.build_parser"]
    B --> C["parser.discover_files"]
    C -->|"missing directory"| C1["stderr + exit 1"]
    C -->|"no .stl/.step/.stp"| C2["stderr: No STL/STEP files found + exit 1"]
    C -->|"files sorted by name"| D["generator.build_model"]
    D --> E["parser.load_mesh"]
    E -->|".stl"| E1["trimesh.load force=mesh"]
    E -->|".step / .stp"| E2["regex over CARTESIAN_POINT, 3 points per triangle"]
    D --> F{"stem contains joint prefix?"}
    F -->|"yes"| F1["revolute joint: previous -> name"]
    F -->|"no"| F2["fixed joint: previous -> name"]
    F1 --> G["Model: links + joints"]
    F2 --> G
    G --> H{"--format"}
    H -->|"urdf"| I["generate_urdf"]
    H -->|"mjcf"| J["generate_mjcf"]
    I --> K["write XML to --output"]
    J --> K
    K --> L{"--simplify or format is mjcf"}
    L -->|"yes"| M["utils.compute_convex_hull + utils.export_obj per link"]
    L -->|"no"| N["print Wrote path, exit 0"]
    M --> N
```

| Module | Responsibility |
| --- | --- |
| `src/cad2robot/cli.py` | `argparse` setup for the `convert` subcommand, error handling and exit codes, writing the XML file, deciding when collision OBJs are exported. |
| `src/cad2robot/parser.py` | `discover_files` (non-recursive scan for `.stl`/`.step`/`.stp`, sorted by name), `load_mesh` for STL via `trimesh`, and `load_tessellated_step`, a regex reader for `CARTESIAN_POINT` entities. |
| `src/cad2robot/generator.py` | `build_model` (filename-marker based link/joint assembly), `generate_urdf`, `generate_mjcf`, and `export_collision_meshes`. |
| `src/cad2robot/utils.py` | XML element creation and serialization (lxml when available, stdlib otherwise), convex hull computation, OBJ writer, marker matching/stripping, uniform-density mass properties. |
| `tests/` | Fixture meshes (`base.stl`, `base_link.stl`, `shoulder_joint.stl`, `sample.step`) and one acceptance test per numbered spec requirement. |

## Usage

```bash
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf
cad2robot-cli convert --input ./cad_exports --format mjcf --output robot.xml --simplify
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf --joint-prefix _joint_
```

The command exits `0` on success and prints `Wrote <path>`; it exits `1` and prints an `Error: …` or `No STL/STEP files found in input directory.` message on stderr when the input directory is missing or holds no supported files. Parent directories of `--output` are created automatically.

| Option | Default | Description |
| --- | --- | --- |
| `--input` | *(required)* | Directory scanned for `.stl`, `.step` and `.stp` files. The scan is not recursive. |
| `--format` | `urdf` | Target description format: `urdf` or `mjcf`. |
| `--output` | *(required)* | Path of the XML file to write. |
| `--joint-prefix` | `_joint_` | Filename marker that identifies joint files. The trailing `_` is optional, so `_joint` also matches. An empty value disables joint detection. |
| `--simplify` | off | Export a convex-hull OBJ per link (`<link>_convex.obj`) and reference it from the description instead of the source mesh. |
| `--density` | `1000.0` | Uniform density in kg/m³ used for the mass/inertia defaults. |

## Example

```
$ ls ./cad_exports
base_link.stl  shoulder_joint.stl

$ cad2robot-cli convert --input ./cad_exports --format urdf --output ./build/robot.urdf --simplify
Wrote build/robot.urdf

$ ls ./build
base_convex.obj  robot.urdf  shoulder_convex.obj

$ head -n 14 ./build/robot.urdf
<robot name="cad_exports">
  <link name="base">
    <inertial>
      <mass value="125.000000"/>
      <inertia ixx="5.208333" ixy="0.000000" ixz="0.000000"
               iyy="5.208333" iyz="0.000000" izz="5.208333"/>
    </inertial>
    <visual>
      <geometry><mesh filename="base_convex.obj"/></geometry>
    </visual>
    <collision>
      <geometry><mesh filename="base_convex.obj"/></geometry>
    </collision>
  </link>
  <!-- … shoulder link, then <joint name="shoulder" type="revolute"> … -->
</robot>

$ head -n 3 ./build/base_convex.obj
# cad2robot-cli collision mesh: base_convex.obj
v 0.000000 0.000000 0.000000
v 0.500000 0.000000 0.000000

$ cad2robot-cli convert --input ./empty --format urdf --output robot.urdf
No STL/STEP files found in input directory.
$ echo $?
1
```

MJCF output for the same directory always references the generated OBJ assets and nests bodies under a single root body:

```xml
<mujoco>
  <asset>
    <mesh name="base" file="base_convex.obj"/>
    <mesh name="shoulder" file="shoulder_convex.obj"/>
  </asset>
  <worldbody>
    <body name="base" pos="0 0 0">
      <geom name="base_collision" type="mesh" mesh="base" contype="1" conaffinity="0"/>
      <inertial pos="0.000000 0.000000 0.000000" mass="125.000000"
                diaginertia="1e-06 1e-06 1e-06"/>
      <body name="shoulder" pos="0 0 0">
        <joint name="shoulder" type="hinge" axis="0 0 1" range="-3.141593 3.141593"/>
        <!-- … -->
      </body>
    </body>
  </worldbody>
</mujoco>
```

## Limitations

- **No spatial proximity heuristics.** The spec describes proximity-based joint detection, but `generator.build_model` chains parts purely in sorted-filename order: each file becomes a link attached to the previously seen one, with `revolute` for marker matches and `fixed` otherwise. Geometry is never inspected for assembly relationships.
- **A leading joint file produces broken output.** If the alphabetically first file matches the joint prefix, its parent is the literal string `world`. URDF then emits `<parent link="world"/>`, which ROS tools reject, and MJCF skips that link entirely because it is a joint child, leaving an empty `<worldbody>`.
- **No joint origins.** Every MJCF body is written at `pos="0 0 0"` and no joint carries an origin, so the tree relies on the meshes already carrying absolute coordinates and every hinge rotates about the world Z axis through the origin. URDF joints likewise have no `<origin>`.
- **URDF mesh paths may dangle.** Without `--simplify`, visual and collision geometry reference the bare basename of the source file (e.g. `base_link.stl`), and input meshes are not copied next to the output.
- **`--simplify` also replaces the visual mesh** with the convex hull, so visual detail is lost, not just collision detail.
- **MJCF inertia is a placeholder.** `diaginertia` is hardcoded to `1e-06 1e-06 1e-06` with `pos="0 0 0"`; the inertia computed by `utils.mass_properties` is only used in the URDF output.
- **Mass properties are uniform-density estimates** (default 1000 kg/m³), with fallbacks of `density * 1e-6` for mass and `mass * 1e-6` per axis when the mesh yields degenerate values.
- **STEP support is a text scan.** `load_tessellated_step` regex-matches `CARTESIAN_POINT('', (x, y, z))` entities and consumes them three at a time in file order. There is no B-Rep kernel, no topology resolution, and no guarantee that the point order corresponds to triangles.
- **Discovery is non-recursive** and ignores subdirectories; only `.stl`, `.step` and `.stp` extensions are considered.
- **Marker stripping keeps only the text before the first marker occurrence**, so `arm_joint_wrist.stl` becomes `arm`; conversely any stem containing `link` (e.g. `link_base.stl`) is treated as a link file. Duplicate names after stripping collide silently, with `Model.link` returning the first match.
- **Convex hull failures are swallowed**: `compute_convex_hull` falls back to a copy of the original mesh, so a "collision mesh" may not be convex.
- **Hardcoded joint parameters**: revolute/hinge joints always get limits of ±3.141593, effort 100.0, velocity 3.141593 and axis `0 0 1`. MJCF geoms use `contype="1" conaffinity="0"`, which disables self-collision.
- **Output formatting depends on `lxml`**: with lxml the XML is pretty-printed, without it the fallback stdlib serializer emits a single line. No XML declaration is written in either case.

## Installation

Needs Python 3.11 or newer. These steps were run in a fresh container before publishing.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install pytest .
```

## Reproducing the results

```bash
python -m pytest -q tests
```

Result before publishing: `8 passed in 0.15s`

## Verification

| Check | Result |
|---|---|
| Tests written from the spec | pass |
| Clean-room re-test, no network | pass |
| Fresh install following this README | pass |
| Secret scan | clean |
| Independent acceptance check | pass |

```
PASS  URDF: converter exits 0                
PASS  URDF: loads in yourdfpy                
PASS  URDF: has 1 joint                      joints=1
PASS  URDF: parts in the right place         top z=0.450, expected 0.45
PASS  MJCF: converter exits 0                
PASS  MJCF: loads in mujoco                  
PASS  MJCF: has 1 joint                      joints=1
PASS  MJCF: parts in the right place         top z=0.450, expected 0.45
PASS  Same folder twice gives same robot     links: 2 then 2
SCORE 9/9
```

### Automated code review (another local model; a hint, not a proof)

(Qwen3.6-35B-A3B-oQ8e-mtp; treat as a hint)
VERDICT: CONCERNS
- Spec feature missing: `generator.py::build_model` omits the "spatial proximity heuristics" for joint generation, chaining links/joints purely by sorted filename order instead of analyzing geometry.
- Tests are robust: `tests/test_cli.py` contains 8 functional acceptance tests that directly validate the spec's numbered requirements without trivial or misaligned assertions.
- README absent: No `README.md` was provided in the code block, so I cannot verify or flag unsupported claims.
- Safe I/O: File writes in `cli.py` and `utils.py` are strictly scoped to the user-provided `--input` and `--output` directories; zero network access or dangerous system calls detected.
- No copied code: Implementation appears self-contained and consistent with the stated architecture, with no obvious artifacts from other projects.
- `parser.py::load_tessellated_step` correctly implements the specified regex-based tessellated STEP parser, adhering to the v0.1 scope constraints.
- `utils.py::export_obj` and `utils.py::compute_convex_hull` correctly generate convex hulls and valid Wavefront OBJ files matching test 8's format expectations.
- Dependencies in `pyproject.toml` (`trimesh`, `lxml`) and Python version constraint (`>=3.11`) strictly match the spec.

## Provenance

The code, tests and README prose were generated by AI models running locally
(Qwen4-35B-A3B-oQ4e-mtp, with fixes by gpt-oss-120b-MXFP4-Q4; review by Qwen3.6-35B-A3B-oQ8e-mtp). See BUILD_REPORT.md and SPEC.md.

## License

MIT, see LICENSE.
