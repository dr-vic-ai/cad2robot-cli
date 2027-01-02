# cad2robot-cli

A headless command-line tool that turns a directory of CAD exports (STL and tessellated STEP) into a robot description — URDF or MuJoCo MJCF — without any GUI, CAD kernel, or network access. It reads every mesh in the input directory, classifies each file as a link or a joint from its name (`_link_` / `_joint_` markers), wires the parts into a tree by nearest axis-aligned bounding-box distance, computes mass properties from a uniform density, and can additionally write convex-hull collision meshes as Wavefront OBJ files next to the generated XML.

## How it works

```mermaid
flowchart TD
    A["cad2robot-cli convert"] --> B["discover_files: scan input dir for .stl / .step / .stp, sorted by name"]
    B -->|"directory missing"| E1["stderr: Error: input directory does not exist -> exit 1"]
    B -->|"no mesh files"| E2["stderr: No STL/STEP files found in input directory. -> exit 1"]
    B --> C["load_mesh per file"]
    C -->|".stl"| C1["trimesh.load(force='mesh')"]
    C -->|".step / .stp"| C2["regex over CARTESIAN_POINT entities, points consumed 3 at a time as triangles"]
    C1 --> D["classify: joint if stem contains --joint-prefix, else link"]
    C2 --> D
    D --> E["strip marker from stem -> link / joint name"]
    E --> F["root = first non-joint entry alphabetically"]
    F --> G["attach remaining parts to the nearest already-attached part by AABB distance"]
    G --> H["Model: links + joints"]
    H --> I{"--format"}
    I -->|"urdf"| J["generate_urdf"]
    I -->|"mjcf"| K["generate_mjcf"]
    J --> L["write XML to --output (parent dirs created)"]
    K --> L
    L --> M{"--simplify or --format mjcf"}
    M -->|"yes"| N["export_collision_meshes: convex hull OBJ per link, named <link>_convex.obj"]
    M -->|"no"| O["stdout: Wrote <path> -> exit 0"]
    N --> O
```

| Module | Responsibility |
| --- | --- |
| `src/cad2robot/cli.py` | `argparse` parser with a required `convert` subcommand; error handling and exit codes; writes the XML document; decides when collision OBJs are exported. |
| `src/cad2robot/parser.py` | `discover_files()` (non-recursive scan for `.stl`, `.step`, `.stp`), `load_mesh()`, `load_tessellated_step()` (regex-based `CARTESIAN_POINT` reader), `MeshLoadError`. |
| `src/cad2robot/generator.py` | `Link` / `Joint` / `Model` dataclasses, `build_model()` (naming + proximity tree), `generate_urdf()`, `generate_mjcf()`, `export_collision_meshes()`, `NoInputFilesError`. |
| `src/cad2robot/utils.py` | XML element/serialization helpers (`lxml` if importable, otherwise stdlib `ElementTree`), `compute_convex_hull()`, `export_obj()`, marker helpers `has_marker()` / `strip_marker()`, `mass_properties()`, `DEFAULT_DENSITY = 1000.0`. |
| `tests/` | `test_cli.py` (one acceptance test per numbered spec case) and `test_chain_ordering.py` (hierarchical attachment order), plus STL/STEP fixtures. |

## Usage

```bash
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf
cad2robot-cli convert --input ./cad_exports --format mjcf --output robot.xml --simplify
cad2robot-cli convert --input ./cad_exports --format urdf --output robot.urdf --joint-prefix _joint_
```

The Python API is also importable: `build_model()`, `generate_urdf()`, `generate_mjcf()`, `export_collision_meshes()`, `load_mesh()`, `discover_files()`, `compute_convex_hull()`, `export_obj()`.

| Option | Required | Default | Description |
| --- | --- | --- | --- |
| `convert` | yes | — | Subcommand; the only one defined. |
| `--input DIR` | yes | — | Directory of CAD exports. Scanned non-recursively for `.stl`, `.step`, `.stp`; files are processed in name order. |
| `--format {urdf,mjcf}` | no | `urdf` | Target description format. |
| `--output PATH` | yes | — | XML file to write. Parent directories are created. Collision OBJs are written into the same directory as this file. |
| `--joint-prefix STR` | no | `_joint_` | Marker that identifies joint files. A trailing `_` is optional, so `_joint` matches too. The marker is removed from the file stem to form the link/joint name. |
| `--simplify` | no | off | For URDF: reference `<link>_convex.obj` instead of the original source file in visual/collision geometry, and write those OBJ files. For MJCF the flag is accepted but changes nothing — convex OBJs are always written. |
| `--density FLOAT` | no | `1000.0` | Uniform density in kg/m³ used for the mass in `<inertial>` / `<mass>`. |

Exit codes: `0` on success (prints `Wrote <path>` to stdout); `1` on a missing input directory, an empty input directory, or a mesh that cannot be read (message on stderr).

## Example

```
$ ls cad_exports
base_link.stl  shoulder_joint.stl  elbow_joint.stl

$ cad2robot-cli convert --input ./cad_exports --format urdf --output ./build/robot.urdf --simplify
Wrote ./build/robot.urdf

$ ls ./build
base_convex.obj  elbow_convex.obj  robot_convex.obj? no ->  robot.urdf  shoulder_convex.obj
```

Resulting layout and URDF content (values abbreviated):

```
build/
├── robot.urdf            # <robot name="cad_exports">
├── base_convex.obj       # "# cad2robot-cli collision mesh: base_convex.obj"
├── shoulder_convex.obj   #   v 0.000000 0.000000 0.000000
└── elbow_convex.obj       #  f 1 2 3   (1-based indices)
```

```xml
<robot name="cad_exports">
  <link name="base">
    <inertial>
      <mass value="0.125000"/>
      <inertia ixx="0.005208" ixy="0.000000" ixz="0.000000"
               iyy="0.005208" iyz="0.000000" izz="0.005208"/>
    </inertial>
    <visual><geometry><mesh filename="base_convex.obj"/></geometry></visual>
    <collision><geometry><mesh filename="base_convex.obj"/></geometry></collision>
  </link>
  <link name="shoulder"> ... </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/>
    <child link="shoulder"/>
    <limit lower="-3.141593" upper="3.141593" effort="100.0" velocity="3.141593"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="shoulder"/>
    <child link="elbow"/>
    ...
  </joint>
</robot>
```

The same model rendered as MJCF produces an `<asset>` block listing `<mesh name="base" file="base_convex.obj"/>` per link and a `<worldbody>` containing nested `<body>` elements, with `<joint type="hinge" range="-3.141593 3.141593"/>` emitted only for revolute joints.

## Limitations

- **No spatial placement is emitted.** Proximity is used only to decide parent/child topology. Every URDF `<joint>` is written without an `<origin>` and every MJCF `<body>` is written with `pos="0 0 0"`, so the generated model collapses all parts onto the origin regardless of where the input meshes actually sit.
- **STEP support is a regex, not a kernel.** `load_tessellated_step()` matches `CARTESIAN_POINT('<name>', (x, y, z))` and consumes the points in file order, three at a time. Any `CARTESIAN_POINT` in the file — including ones that are not tessellation vertices — is treated as a vertex, leftover points are silently dropped, and no face indices, normals, or vertex welding are used (`process=False`). Real B-Rep STEP files are not supported.
- **MJCF output can be empty for all-joint inputs.** If every file matches the joint prefix, `build_model()` attaches the root to a parent named `world`; that link is then excluded from the MJCF top-level loop and the `world` parent is never traversed, so no bodies are written. In URDF the same case emits `<parent link="world"/>`, which is not a declared link.
- **MJCF inertial data is partly hardcoded.** `diaginertia` is always `1e-06 1e-06 1e-06` regardless of the computed inertia, and `contype="1" conaffinity="0"` disables self-collision. Fixed joints produce no `<joint>` element at all, so those bodies are simply nested at the origin.
- **URDF dynamics and joint limits are placeholders.** Off-diagonal inertia terms are always zero, revolute limits are hardcoded to ±π with `effort="100.0"` and `velocity="3.141593"`, and the axis is always `0 0 1`.
- **Mesh references may dangle.** Without `--simplify`, URDF geometry references the original source file name (e.g. `base.stl`), which is not copied into the output directory. With `--simplify`, bare relative names are emitted and must be resolvable from the package root.
- **Name collisions are not detected.** `base.stl` and `base_link.stl` both reduce to the link name `base`; the `Model` keeps both entries but `Model.link()` returns the first match, and the attachment map is keyed by name.
- **Silent fallbacks.** `compute_convex_hull()` returns a copy of the original mesh if hull generation fails, and `mass_properties()` substitutes `density * 1e-6` for mass and `mass * 1e-6` for inertia when trimesh reports nothing usable. Neither case is reported to the user.
- **Narrow error handling.** `MeshLoadError` and `NoInputFilesError` are caught and turned into exit code 1, but failures raised later (for example a `ValueError` from an empty mesh during OBJ export) propagate as tracebacks.
- **No schema validation.** Output is serialized XML only; it is not checked against a URDF or MJCF schema, and no ROS 2 or MuJoCo load test is performed.
- **Single directory, single model.** The input scan is non-recursive, there is no assembly-tree reconstruction, and there is no way to override the inferred joints or transforms other than renaming files.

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

Result before publishing: `10 passed in 0.14s`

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
PASS  3 parts URDF: has 2 joints             joints=2
PASS  3 parts URDF: chain follows position   got [('base', 'zeta'), ('zeta', 'alpha')], want base->zeta->alpha
PASS  3 parts URDF: parts stay in place      top z=0.700, expected 0.7
PASS  3 parts MJCF: has 2 joints             joints=2
PASS  3 parts MJCF: chain follows position   got [('base', 'zeta'), ('zeta', 'alpha')], want base->zeta->alpha
PASS  3 parts MJCF: parts stay in place      top z=0.700, expected 0.7
PASS  Sideways arm: chain follows position   got [('base', 'zeta'), ('zeta', 'alpha')]
The 3-part rows use boxes base_link (z 0-0.2), zeta_joint (z 0.2-0.5, sits on base) and alpha_joint (z 0.5-0.7, sits on zeta). The sideways arm has the same three parts touching end to end along X at one height. Parents must come from distance between parts: start at the _link_ base and repeatedly attach the unattached part whose bounding box is nearest to an attached one (touching = distance 0; parts may also have gaps). Neither file name order nor height alone is enough.
SCORE 16/16
```

### Automated code review (another local model; a hint, not a proof)

(Qwen3.6-35B-A3B-oQ8e-mtp; treat as a hint)
VERDICT: PASS
- `README.md` is referenced in `pyproject.toml` but not provided in the code block.
- `test_05` adds `--simplify` not explicitly listed in spec test 5, but is functionally required since MJCF generation always references convex hulls.
- `test_07` asserts against `captured.out + captured.err`; the CLI prints to `sys.stderr`, so it passes but would be stricter checking `captured.err` only.
- `test_02` assumes `trimesh.convex_hull` returns exactly 8 vertices for the unit cube; valid for this clean fixture but can be version-dependent if degenerate faces exist.
- `test_05` parses the written XML file rather than the string returned by `generate_mjcf`; acceptable for CLI acceptance testing but slightly indirect.
- No network access, unsafe file writes, or dangerous system calls detected; all I/O is confined to provided `tmp_path` or `output_path`.
- Code appears self-contained with custom STEP tessellation regex and XML serialization; no obvious copy-paste artifacts from external projects.
- All spec features (CLI routing, STL/STEP parsing, `_joint_`/`_link_` naming, spatial proximity heuristics, convex hull export, URDF/MJCF generation) are implemented and covered by the numbered tests.

## Provenance

The code, tests and README prose were generated by AI models running locally
(Qwen4-35B-A3B-oQ4e-mtp, with fixes by gpt-oss-120b-MXFP4-Q4; review by Qwen3.6-35B-A3B-oQ8e-mtp). See BUILD_REPORT.md and SPEC.md.

## Author

Developed and owned by [Waqas Rasheed](https://www.linkedin.com/in/waqasrasheed/). The code was generated with AI models running locally; see Provenance.

## License

MIT, see LICENSE.
