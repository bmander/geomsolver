# The constraint solver as a crate of its own: plan

Put the geometric constraint solver — the model of points, lines, circles, arcs, splines, axes and
frames, the constraints over them, the kernels, the compiled `System`, the trust-region solve,
drags, diagnosis and decomposition — in a crate below `gcs-solve`, **`cad-constraint`**, that knows
no solid, no envelope, no motion, no analysis and no B-rep, so that a program wanting a sketch
solver takes that and nothing else. `gcs-solve` builds on it and keeps everything the model
evaluates, as it does today: **the solids stay the solver's** (architecture.md, step 6). What
changes is that the solver's evaluator reaches the constraint crate through a registered
extension instead of through arms the constraint crate names. Nothing above `gcs-solve` changes:
`gcs-core`, the ABI, the binding, `solventc` and the app read what they read now.

The precedent is the kernel's (#1077): `cad-kernel` was taken out from under the solver, a crate
the compiler keeps from naming what is built on it, its tests its own, re-exported under the old
names so no caller moved. This plan does the same one layer up, with one thing the kernel did not
need — a way for the layer above to add rows to the layer below's solve.

## Why

- **A sketch solver on its own.** A CAM editor (booper's, which cuts plywood parts on a router)
  wants 2D sketching: lines, arcs and circles held by constraints and dimensions, dragged and
  diagnosed. It wants this solver, not the engine. Today the only wasm is the engine:
  **32,260,334 bytes, 9,685,387 gzipped** (`make wasm` at `b1682acd2`, measured below).
- **The seam is already there in the solve.** Every kernel a row runs is a `Kernel` — function
  pointers over `(params, consts)` — static or built per sketch (`system::build_kernel`), the
  solid-dependent ones included: an envelope's contact, a meshing's, a traced body's, an interior
  output's each reach the solve as numbers. The coupling is in *compiling* a sketch (which kernel,
  which consts) and in the model's tables, not in the trust-region loop.
- **The rule the Bible already states.** "Nothing about a solid is ever solved for"
  (`model/entities.rs`); solids are "evaluated after the drawing is solved" (`model.rs`). The
  crate boundary makes the compiler hold it.

## What the wasm is made of (measured)

`make wasm` at `b1682acd2` (release, thin LTO), each function body in the code section attributed
by its symbol to crate and module (a script reading the `name` section; v0 mangling):

| part | code bytes | share |
|---|---:|---:|
| `cad_kernel`, outside `util` (the B-rep, `swept` 2.4 MB alone) | 6.0 MB | 22.6% |
| `gcs_solve`, outside the modules below (`envelope` 2.1 MB, `solid` 1.3 MB, `interior` 0.7 MB) | 5.6 MB | 21.1% |
| generic `core` and `alloc` instantiated for all of it | 9.0 MB | 33.9% |
| `gcs_core` (the language) | 2.9 MB | 11.0% |
| **the modules this crate takes** (list below) | **1.65 MB** | 6.2% |
| `cad_kernel::util` | 0.51 MB | 1.9% |

The modules: kernels 376k, model 310k, constraints 149k, decompose 125k, diagnose 112k, expr 101k,
solve 98k, graft 59k, system 58k, taylor 53k, cholesky 31k, homotopy 28k, newton 26k, cgraph 24k,
graph 21k, witness 20k, sparse 14k, units 11k, vocab 10k, amd 8k, complex 7k, plane 4k. Part of
`model` and `kernels` is the solid-dependent arms this plan moves out. With its share of the
generic code, **a `cad-constraint` wasm should be about 2.5–4 MB, about 1 MB gzipped** — a tenth
of today's. Stage 4 measures it; this is the estimate it is held to.

## What goes in, and what stays

**Entities.** In: `Point` (with `z`, `plane`, `chart`), `Line`, `Circle`, `Arc`, `Spline`,
`Frame`, `Axis`. Stay in `gcs-solve`, registered: `Curve` (a language-defined curve, reaching
`tape`, `locus`, `extremal`, `generate`, `developable`), `Face`, `Solid`, `Surface`, `Motion`,
`Envelope`/`Meshing`, `Traced`. `Face` is pure topology but is read only by solids; it stays with
them.

**Constraints.** In: the 61 kinds over those entities — every sketch relation, the space
relations (`Project`, `Lift`, `ChartLift`, `AngleAbout`, the `Plane*`/`Axis*`/`Line*` relations),
`Mapped*`, the ordinates, `Level`, `Fix`, `Ccw`/`Cw`, `SplineLength`, `LineFraction`. Stay,
registered: the 21 whose rows the evaluator computes —

| kinds | what their rows read |
|---|---|
| `PointOnCurve`, `PointOnExtrusion`, `CurveTangentLine`, `CurveCurvature` | a curve family's kernel |
| `PointOnEnvelope`, `PointOnMeshing`, `RegularWithin` | `envelope::{held, meshing, regular}` |
| `CarriedPoint`, `CarriedPointIn` | `envelope::screw` |
| `PointOnTraced` | `traced` |
| `Rate`, `RateDistance` | `contact_rate` |
| `Deflection`, `Integral` | `interior`, `beams`, `prisms`, `bodies`, `measured` |
| `Stationary`, `CurveTouchesLine`, `CurveLength` | `variational` |
| `DevelopedLength`, `PlaneTangentLine`, `PlaneTangentRound`, `PlaneSupportsCorner` | `developable` |

**The sketch's tables.** In: `params`, `points`, `lines`, `circles`, `arcs`, `splines`, `axes`,
`frames`, `lifts`, `duals`, `twins`, `rides`, `turns`, `mirrors`, `rigid`, `constraints`, the
branch and orientation maps, `placements`, `free_vars`, `shared`, `held`, `free_dimensions`,
`declared`, `units`, `hidden`, `kinds`, the epochs, `presentation`. Stay, in the extension's
tables: `curves`, `curve_defs`, `faces`, `solids`, `surfaces`, `motions`, `envelopes`, `meshings`,
`traced`, `derived`, `solid_claims`, `solid_bearings`, `rates`, `rounds`, `variational`,
`parameters` (and `standing`), `materials`, `beams`, `scenarios`, `measured`, `panels`, `meshed`,
`meshed_at`, `field_surfaces`, `field_meshing`, `cut`, and the solid caches of `Caches`. Stage 2
settles each by what reads it; a table read in the solve path by both sides is decided there,
with the reason written here.

**Modules.** In (about 27–33k lines once the arms above leave): `model` (entities, construction,
geometry, intrinsic, parameters, duals, attitude, turns, topology), `constraints`, `kernels`,
`system`, `newton`, `sparse`, `cholesky`, `amd`, `solve` and its drags, `diagnose` without
`analysis` and `solid_claims`, `graph`, `cgraph`, `decompose`, `graft`, `witness`, `homotopy`,
`complex`, `plane`, `taylor`, `expr`, `units`, `vocab`. Everything else stays.

**Splines.** `curve` re-exports the kernel's `cubic`, which reads `nurbs`. The B-spline
basis moves down into `cad-util` (a few hundred lines; the kernel re-exports it), so `Spline` is
the constraint crate's — a sketch solver without splines is not one.

## The extension

One trait, implemented by `gcs-solve` and handed to a sketch, through which the constraint crate
reaches every kind it does not own — a closed core and one extension point, as the kernel's
geometry became in #1113 (`Curve::Defined` behind `CurveDefinition`, which answers everything a
reader of a curve reads, so that none names the type):

- **Kernels.** `KernelKey` gains `Ext { kind: u16, key: [u32; 4] }`; the extension's
  `kernel(&Sketch, key) -> Kernel` builds it, as `build_kernel` builds a family's today. The
  inner loop is unchanged: a `Kernel` is function pointers and consts, and the solve never calls
  the extension.
- **Constraint kinds.** `CKind` keeps its 61 own variants and gains `Ext(u16)`; the extension
  answers what a variant answers now — `spec`, `params`, `consts`, `default_arg`, `degree`,
  `kernel_key`, validation and the report's words — and `report::registry_json` lists its kinds
  after the crate's, so both bindings' generated classes see every kind as today.
- **Entity kinds.** `EntKind` keeps its 7 and gains `Ext(u16)`. Each exhaustive `match e.kind`
  site CLAUDE.md lists (`entity_params`, `own_params`, `children`, `count`, `bounds`,
  `distance_between`, `spatial`, `graft`'s remap, `class_of`/`set_class`, `kind_initial`, …) gets
  one arm that asks the extension. `svg::entity`, `overview::drawable`, `program`'s build and the
  FFI's `ent`/`kind_id` are in `gcs-core`/`gcs-ffi` and match `gcs-solve`'s full set, unchanged.
- **Tables.** The extension's tables ride on the sketch as an annex, as `presentation` does
  (`model::Annex`), with the two hooks an annex lacks: clone and `graft`'s remap.
- **How a sketch gets it.** Per sketch, not global: `Sketch` holds an
  `Option<Rc<dyn Extension>>`; `gcs-solve`'s constructors set it, so every sketch the language
  builds has it, and a sketch built by `cad-constraint` alone has none and needs none. No global
  registry, so nothing about a solve depends on what was installed before it (determinism).
- **Diagnosis.** `diagnose`'s reads of `solid`, `beams`, `deformed` and `eigen` become the
  extension's `diagnose` hook, called where they are read now; `analysis.rs` and
  `solid_claims.rs` stay in `gcs-solve`.

## Stages

Each is a PR with `make test` green, every STEP and SVG output and every solved coordinate
unchanged, and `make bench` no slower.

0. **This plan**, and the measurement above.
1. **`util` a crate of its own**, **`cad-util`**, below `cad-kernel` (done): the whole of `util`,
   the kernel's numerical ground and its lowest layer (contract/kernel.md); `error.rs`, which names
   nothing of the kernel and which `json` and two conversions return; and the B-spline basis
   (`cubic`, but for `fit_sampled` and `fit_held`, which read `nurbs` and stay). `cad-kernel`
   re-exports the crate as `util` and `error` and the basis in its `cubic`, so every path it and the
   solver name stays, and `api.txt` does not change. The tests that name nothing but `util` are
   `cad-util`'s own suite, with `nalgebra`. The hot modules are `#[inline]`: across the crate
   boundary, without the LTO the suites build without, one sweep test took twice as long; marked,
   the kernel's suite is within 2% of what it was, and the release bench no slower. `cad-util` is
   released with the kernel, by the kernel's workflow, first where crates.io lacks its version.
2. **The extension, inside `gcs-solve`.** Nothing moves between crates yet, so every test runs at
   every step. In order, each its own commit: `KernelKey::Ext` and the extension's kernels (the
   envelope family first, then the others); `CKind::Ext` and the 21 kinds behind it, a family at a
   time; `EntKind::Ext` and the 7 entity kinds; the tables into the annex; diagnosis's hook. A
   gate test lists the modules the crate will take and fails if one names `solid`, `envelope`,
   `interior`, `traced`, `motion`, `variational`, `developable`, `brep` or `cad_kernel` outside
   `util` — the scanning gate the language split used (`tests/layering.rs`, steps 0–6) until the
   compiler could hold it.
3. **`cad-constraint`.** The modules move into `rust/cad-constraint/`; `gcs-solve` depends on it,
   implements the extension and re-exports each module under its old name, as it re-exports the
   kernel's, so `crate::model` in `gcs-solve` and `gcs_core::model` outside it are what they were.
   The gate test goes, and `cargo tree -p cad-constraint` names no `cad-kernel`. Its tests are its
   own where they name nothing above it.
4. **Its ABI, wasm and binding.** A second cdylib, `cad-constraint-ffi`, exporting the sketch's
   share of today's ABI under the same names and JSON: `gcs_sketch_*`, `cad_constraint_*`,
   `gcs_registry_json`, `gcs_solve`, the drags (`gcs_drag_*`, `gcs_plan_solver_*`,
   `gcs_plan_drag_*`, `gcs_radius_drag_*`), `gcs_diagnose_json`, `gcs_minimal_conflict_set_json`,
   `gcs_sketch_to_json`/`from_json`, `gcs_arc_angles`, `gcs_entity_points`, `guard` and
   `gcs_last_error`. `make wasm-constraint` builds it; its size is recorded here against the
   estimate. The binding's sketch modules (`wasm`, `model`, `constraints`, `system`, `decompose`,
   `diagnose`) run over either wasm, tested over both; `initCore` takes the core's URL or bytes
   from its caller, the bundled path the default.

## What it costs, and what to watch

- **Indirection where a sketch is compiled**, not where it is solved: an extension's kinds are
  asked through a trait object once per row per compile. `make bench` (drag frames, decomposition)
  is the check.
- **Three places a kind lives** for the 21: its variant is the extension's, its kernel the
  extension's, its words the language's. A new solid-reading relation is added to `gcs-solve`'s
  extension, a new plain one to `cad-constraint`; solver.md and CLAUDE.md's rule for a new
  constraint type say which.
- **The contract moves with the code**: solver.md's rules on kernels, `KERNELS` and diagnosis,
  architecture.md's map, and CLAUDE.md's layout and its rules for a new entity kind and a new
  constraint type are edited in the stage that changes them.

## Decided

- **The names**: `cad-constraint` and `cad-util`, both free on crates.io (2026-12-10).
- **Splines are the constraint crate's**: the B-spline basis (`cubic`, without `fit_held`, which
  reads `nurbs` and stays in the kernel) moves down into `cad-util` in stage 1.
- **Both are published**, MIT OR Apache-2.0, as the kernel is. `cad-util` is released before the
  kernel release that first depends on it: crates.io resolves a published crate's dependencies
  from crates.io, and the kernel's release checks its package outside the workspace.
