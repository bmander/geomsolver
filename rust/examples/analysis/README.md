# The verification corpus

The analytic cases every structural analysis of #510 (design intent as structural performance)
is held to, item P8. Each is a Solvent document: a solid, or a frame of beams, made of a
material, and a `scenario` whose claims bracket the case's answer. The frames are analysed by the
core since S0, which judges their claims (`rust/gcs-core/tests/beams.rs`), the cases read in the
plane since S2, each scenario saying so (`plane stress plate`; `rust/gcs-core/tests/prisms.rs`),
and the solids read in three dimensions since S3, each a prism stacked in quadratic tetrahedra
(`rust/gcs-core/tests/bodies.rs`); an external solver is held beside them all.

- **The gate** (`rust/gcs-core/tests/analysis_corpus.rs`, every `make test`) holds each document
  to what it says it is. It solves to no freedom, its solid is the size its numbers say, and every
  bracket it claims is the closed form of its own drawing. That closed form is read off the solved
  solid, the material and the scenario, not off the text. The closed forms are held in turn to the
  equations that make them the answer: equilibrium, boundary conditions and limits
  (`analysis_corpus/closed.rs`).
- **The frames' analysis** (`rust/gcs-core/tests/beams.rs`, every `make test`) is the core's
  own: each frame case's answers are its references, exact where a cubic is exact (a load at a
  joint or spread evenly along a member) and within 1e-5 where it approximates (a mode, a
  buckling load), and every claim is kept.
- **The plane cases' analysis** (`rust/gcs-core/tests/prisms.rs`, every `make test`) is the
  core's own too: each answers its reference — Kirsch's and LE1's stress within 1%, FV32's
  frequencies within 0.1% — over its face meshed in quadratic triangles, and keeps every claim.
- **The solid cases' analysis** (`rust/gcs-core/tests/bodies.rs`, every `make test`) is the core's
  own as well: each answers its reference within 1% — the cantilever's sag −0.13%, Euler's
  column +0.11%, Lamé's bore +0.003%, NAFEMS LE10's stress +0.30%, the plate's six modes within +0.28% — read in three
  dimensions over its face's mesh stacked through its depth, keeps every claim, and says beside
  each answer the error it estimates, which bounds the error where the reference is exact.
- **The oracle** (`analysis_corpus/ccx.rs`, `make test-ccx`, with `ccx` and `gmsh` on the path)
  is CalculiX, kept in the tests alone as OCCT is for the B-rep kernel. It reads the solids; a
  frame is no oracle's. Each solid is built by this kernel and written as STEP. gmsh meshes it
  in quadratic tetrahedra, or in quadratic triangles for a case read in the plane. The supports and loads go on the facets that lie on the faces the
  scenario names. CalculiX's answer must fall inside every bracket.

Read them in this order:

| File | Case | Reference | Read as | Stage |
|---|---|---|---|---|
| `cantilever.sv` | A bar built in at its root, loaded at its tip; its first mode | `P L³ / 3EI`, Timoshenko's shear inside the bracket; `1.8751² / 2πL² · √(EI / ρA)`; its mass exactly | solid | S3 |
| `column.sv` | Euler's strut, built in at its foot, pressed on its head | `π² E I / 4L²`, a repeated pair (the section is square) | solid | S3 |
| `lame.sv` | Lamé's thick cylinder under internal pressure, ends open | the bore's `u(a)`, and von Mises `A √(1 + 3c⁴/a⁴)` at the bore; exact in three dimensions | solid | S3 |
| `kirsch.sv` | Kirsch's plate with a hole, pulled | `Kt = 3`, Heywood's 3.008 for a plate 20 holes wide | plane stress | S2 |
| `plate_modes.sv` | A simply supported square plate's first six modes | the flexural Rayleigh–Lamb root at `π √(m² + n²) / a`, exact in three dimensions under diaphragm supports; two repeated pairs | solid | S3 |
| `nafems_le1.sv` | NAFEMS LE1, the elliptic membrane | σyy = 92.7 MPa at D, stated as a stress and as a factor of safety | plane stress | S2 |
| `nafems_le10.sv` | NAFEMS LE10, the thick plate | σyy = −5.38 MPa at D, on the pressed face | solid | S3 |
| `nafems_fv32.sv` | NAFEMS FV32, the cantilevered tapered membrane | 44.623, 130.03, 162.70, 246.05, 379.90, 391.44 Hz | plane stress | S2 |
| `cantilever_frame.sv` | The cantilever as a beam on its neutral axis | `P L³ / 3EI` and the root's `P L / S`, exact; its first mode and mass as the solid's | frame | S0 |
| `column_frame.sv` | Euler's column as a beam | `π² E I / 4L²`, a repeated pair | frame | S0 |
| `clamped_frame.sv` | A beam built in at both ends, loaded at its middle, then by its weight | `P L³ / 192EI` and `P L / 8`; `q L⁴ / 384EI` and `q L² / 12`, exact | frame | S0 |
| `nafems_fv2.sv` | NAFEMS FV2, the pin-ended double cross, in its plane | 11.336 Hz, 17.709 Hz seven times, 45.345 Hz, 57.390 Hz seven times | frame | S0 |

Each document states its tolerance in its own claims. A displacement, a frequency or a buckling
factor is bracketed within 1%. A factor of safety is bracketed within 3%, since stress is read at
nodes and is the least forgiving output.

What the documents write:

- **Supports are symmetry where the case is a quarter.** `pinned F along: d` holds a face square
  to itself, so a cut face is a plane of symmetry. One point held along the thickness takes out
  what the cuts leave free.
- **Every case is drawn in the front** (`std.front`, x along and z up) and swept across y. A case
  read in the plane says so in its scenario (`plane stress plate`) and is read in the face the
  solid sweeps, its depth the thickness; the oracle refuses one swept any other way. A point held
  across the thickness is the solid reading's alone, and holds nothing in the plane.
- **A tension is a negative pressure** (`pressure plate.pulled -sigma`), since a pressure pushes
  into the face.

- **A frame is drawn on its axis lines** in the front: each line a beam's member, its section's
  z the front's normal, so `Iz` bends it in the front and `Iy` across it.  A point drawn on a
  member where a load stands cuts it there.

What is not here yet, and why (NAFEMS FV52), is recorded in the
contract: `docs/contract/analysis.md`, "What P8 leaves".
