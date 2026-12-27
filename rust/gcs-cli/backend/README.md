# Native OCCT bridge

`solventc --step FILE` calls OCCT directly through a small C ABI around its C++ API.
C++ owns all kernel objects and catches exceptions. Rust owns the construction DAG,
reads solved core geometry, and replaces the destination only after native construction
and STEP reimport succeed. There is no Python process or gear-specific native operation.
Lengths cross the interface in millimetres and angles in radians. Native validity and
volume agreement do not certify export accuracy.

Install native Open CASCADE development files (for example, `brew install opencascade`)
and build the optional CLI feature:

```sh
make solventc OCCT=1
build/solventc rust/examples/spiral_bevel/hypoid.sv --solid pair.gear_blank.material --step blank.step
```

For another installation prefix, set `OCCT_ROOT` to the directory containing
`include/opencascade/` and `lib/`. Cargo also accepts `-p gcs-cli --features occt`.
OCCT 7.8 or later is the reference; a distribution's 7.6 (`apt install libocct-*-dev`) builds too,
its STEP and STL libraries linked by their older names and a STEP text written through a file.
The bridge currently builds on Unix native hosts. The default Cargo build, the core,
and WebAssembly have no OCCT dependency. A CLI built without the feature explains
how to enable it when asked for STEP.

Supported operations are extrusion, revolution and Boolean bodies with line/arc/circle/spline
profiles, holes and through cutters: static solids alone, as the oracle of the core's own kernel,
which every export uses by default. A body with swept cuts is refused by name (#699 F; the
construction that built them here is in git history, through 2026-12), as are face families.
A model naming no unit is in millimetres.
Export requires a successful solve, including when `--allow-unsolved` is specified.

The optional independent tests use Python's OCCT bindings only to read resulting STEP
files and check them against analytic volumes. Install `requirements.txt` in a test
Python environment, then run:

```sh
SOLVENTC="$PWD/build/solventc" python -m unittest discover \
  -s rust/gcs-cli/backend -p test_occt.py
```

The tests point the former Python-host variable at a nonexistent interpreter to catch
any accidental subprocess fallback.

Validated on Intel macOS with native OCCT 7.9.3. The FFI bevel-blank export matches the former host's blank
under both directed native Boolean differences (neither leaves a solid).

The files beyond construction and export (`occt.cpp`) answer the refine path's features and the
oracles' questions of a solid:

- `occt.cpp` also meshes at the caller's absolute and angular deflections (`solvent_cad_stl`,
  `solvent_cad_remesh`), reads the chordal sag a mesh actually has against each face's surface
  (`solvent_cad_mesh_sag`), and reads a STEP file back unrepaired for the accuracy meter
  (`solvent_cad_read_step`).
- `surfaces.cpp` lists a shape's faces, and queries a bounded face in its own finite UV trim box
  (`solvent_cad_face_point`: outside, inside or on a trim, with position and oriented normal),
  its surface's kind (`solvent_cad_face_kind`) and its surface on an even grid over that box
  with no trim test (`solvent_cad_surface_grid`).
- `cells.cpp` samples a solid's interior (a sliver along rays between its faces), asks whether
  points are in it, and reads its tolerances and volume (`solvent_cad_plain_volume` by the
  rules a program opening a file asks for).
- `boundary.cpp` reads the actual topology of a constructed solid, Boolean edges included:
  rows of edge, both incident faces and seam/pole flags, and per edge a position, unit tangent,
  two outward material normals, their incidence discrepancies in mm and the signed dihedral
  (15 doubles; negative convex, positive concave, zero smooth, read from the oriented face
  boundary). Seams keep both parameter curves; collapsed edges refuse tangent queries.
- `trims.cpp` answers a face's periodic seams and the support normals at many points' nearest
  feet, from a guess of each (`solvent_cad_surface_feet_near`).
- `dump.cpp` hands a solid to the core's B-rep as JSON (`solvent_cad_brep_json`).

```sh
cargo test --manifest-path rust/Cargo.toml -p gcs-cli --features occt --test native_boundary -- --nocapture
cargo test --manifest-path rust/Cargo.toml -p gcs-cli --features occt --test native_measure -- --nocapture
cargo test --manifest-path rust/Cargo.toml -p gcs-cli --features occt --test brep_oracle -- --nocapture
cargo test --manifest-path rust/Cargo.toml -p gcs-cli --features occt --test fillet_oracle -- --nocapture
```

`native_boundary` checks the topology reader on a blind hole, a drilled cube, a sphere and a
torus, the gear cutters' edges against their independent source field, and a sliver cell's
interior samples; `native_measure` reads turned parts' STEP and STL exports
against their exact surfaces (`solventc --measure`), and the same STL offset 20 µm as 20 µm;
`brep_oracle`, `fillet_oracle`, `mirror_oracle` and `loft_oracle` hold the core's kernel to OCCT's solids.
