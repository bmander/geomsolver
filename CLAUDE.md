# geomsolver

A geometric constraint solver, and **Solvent**, the language a drawing in it is written as.

**The [Design Bible](docs/design-bible.md) governs every decision.**  Its four principles: do it
right even if it's hard; Solvent borrows the generality of math (its primitives are sets, no CAD
kernel shapes it, and it shrinks rather than grows); Solvent encodes design intent (declarative,
and trigonometry and cartesian constraints are lints); and Solvent is to be useful to industry
(assemblies of any size from functional components and frames, a kernel robust to every target
geometry, elastic, electromagnetic and fluid behaviour in scope).  Where a rule below or in a
contract file conflicts with it, the rule is the defect.

**Start here.** Asked to *draw* something — a sketch, constraints, why a figure will not solve —
read [`docs/solvent-primer.md`](docs/solvent-primer.md) first: the language as the implementation
accepts it. `solvent-spec.md` is the normative specification but specifies a construct that does not
parse yet (`hint` as a statement), so write from the primer.  Asked to work on the
*solver* — kernels, diagnosis, decomposition, the bindings, the app — this file and the topic
files it lists are the contract, and `gcs-solver-program.md` is the staged program it is built to.

## Layout

* **core**: the whole engine in Rust, no dependencies, as three crates.
  * **B-rep kernel** (`rust/cad-kernel/`): the exact B-rep, its Booleans, mesher and STEP, and the
    numerical ground under everything (`util`: `fmath`, `space`, `linalg`, `json`, …).  Knows no
    solver; MIT OR Apache-2.0, to be published on its own.  `gcs-solve` re-exports it as `brep`
    and each `util` module by its old name.  **Its tests are its own** (`rust/cad-kernel/tests/`,
    `cargo test -p cad-kernel`, no solver built).
  * **solver** (`rust/gcs-solve/`): model, constraints, kernels, solvers, diagnosis,
    decomposition, and what they evaluate: curves, solids, motions, the generating sweeps and
    the export over the kernel.  It knows no Solvent, and the compiler holds it: nothing in it
    can name the crate built on it.
  * **language** (`rust/gcs-core/`): the Solvent language and what is built on it, over
    `gcs-solve`, whose modules it re-exports by name (`gcs_core::model` is `gcs_solve::model`).
* **ABI** (`rust/gcs-ffi/`): one flat C ABI over the core, built as a native `cdylib` and as a
  `wasm32-unknown-unknown` module.
* **binding** (`web/src/core/`): thin TypeScript proxies over the wasm core. No algorithm.
* **CLI** (`rust/gcs-cli/`): `solventc`, which parses, elaborates, solves, diagnoses, reports and
  exports. It invents no wording: every line it prints is the core's.
* **app** (`web/src/app/`): the 3D-workspace sketcher, the only front end.

The full map, and what each layer may and may not hold, is
[docs/contract/architecture.md](docs/contract/architecture.md).

## Commands

`make` (native `build/libgcs.dylib`), `make solventc` (`build/solventc`),
`make wasm` (`web/src/wasm/gcs.wasm`),
`make test` (both released artefacts, cargo and the web suite),
`make test-changed` (the modules a change can reach, and a smoke set: before a push; `LIST=1`
prints the selection), `make test-times` (every test timed into `rust/test-times.tsv`),
`cargo test --manifest-path rust/Cargo.toml` (**never `--release`**: the suite runs under
`[profile.test]` — optimised, no LTO, no debuginfo; `rust/Cargo.toml` says why; one file of the
core suite is filtered as `cargo test -p gcs-core chain::`, one of the kernel's as
`cargo test -p cad-kernel meeting::`),
`cd web && npm test`, `make bench` (the native `bench` binary and `npm run bench`, read side by
side, then `npm run bench:open`, the page opening the largest assembly), `cd web && npm run serve`.

`npm run build` is `tsc` (module per file, what `node --test` runs against) then esbuild
(`tools/bundle.js`, which writes the core's size in as `GCS_WASM_BYTES`), which
rolls `dist/app/main.js` into one `dist/app/bundle.js`, what the page loads.  The bundle is written
*beside* the entry module: `core/wasm.ts` finds the core at `../wasm/gcs.wasm` relative to
`import.meta.url`, which under bundling is the bundle's URL.  The node-only fallback imports in
`wasm.ts` are left external.  **three.js is the project's one runtime dependency**, bundled (not
from a CDN) so the app opens from a file.

## The contract, by subsystem

This file is the index; the rules themselves are in `docs/contract/`, and the kernel's in its
crate, `rust/cad-kernel/contract/`. **Before changing an area, read its file** — each paragraph
there is a rule the code and its tests hold, and most name the gate test that checks it (in the
kernel's files every rule is a heading that states it, with its gate named under it). When a
change adds or alters a rule, edit the topic file (not this one), and add a row here only for a
new topic. Language changes are also recorded in the [changelog](docs/solvent-changelog.md) under
their spec version.

| file | covers | read when |
|---|---|---|
| [architecture.md](docs/contract/architecture.md) | the core, the ABI, the TypeScript binding, the CLI and the app, and what each may hold | you need the map: which layer a change belongs in |
| [language.md](docs/contract/language.md) | `:=`, `hint(…)` and writeback, anonymous children, modules and imports, a given module (a `use` of a STEP file) and the body it gives, relation words, predicates applied, components, a closed instance's binding and its mirrored placement, interfaces, `ring` and the instances it places, `when`, `rate` and `initially`, recursion, styles and classes | you touch `syntax/`, `flatten/` (`flatten/given.rs` too), `program/`, `modules.rs` (its given module too), `style.rs`, or write `.sv` |
| [relations.md](docs/contract/relations.md) | how a relation is written and settled into a `CKind`, chains and threading, corner rounds as joints, sides and selectors, ordinates and `level`, statement identity under expansion | you touch `constraints::infix_op`/`prefix_op`, `Written`, chains, `program/rounds.rs`, `model/rounds.rs`, or add a relation word |
| [numbers.md](docs/contract/numbers.md) | dimension expressions, units and their checking, declared unknowns, free variables | you touch `expr.rs`, `units.rs`, `param`, or a dimension's text |
| [space.md](docs/contract/space.md) | points in space, axes, planes and their origins, `in` membership, twins, `project`, stacks | you touch `planes.rs`, `views.rs`, `reading.rs`, axes or planes |
| [sets.md](docs/contract/sets.md) | the notation of sets (`in`, `not in`, `or`, `some`, `boundary`) and how it is lowered, sets and their uses, a set drawn from a point on it, a face carried up a screw or along a slide over an interval in place, derivatives along a set, regions and region solids, faces as sets, distances from a set and offsets, a body grown, a plane tangent to a set | you touch `syntax/notation.rs`, `flatten/sets.rs`, `set_trace.rs`, `program/set_uses.rs`, `solid/region.rs`, `solid/carried.rs`, `solid/faces.rs`, `solid/conditions.rs`, `solid/grown.rs`, or a set in `std.sets` |
| [rounds.md](docs/contract/rounds.md) | rounds and chamfers as words of `std.rounds`, the lowering table, the conrod, draft, rounds taken off (`sharp`) | you touch `solid/lowering.rs`, `solid/unrounded.rs`, `brep/fillet.rs`, `brep/corners.rs`, or `std.rounds.Rounded` |
| [curves.md](docs/contract/curves.md) | splines (rational too), the chords one is drawn in, control-polygon edits, curve parameters, curves as points of components, loci and traces, variational (free) curves, rates along a running formal, the method of lines, the rate of a contact (one kernel for every `at:` statement), the ellipse | you touch `curve.rs`, `locus.rs`, `tape.rs`, `variational.rs`, `extremal.rs`, `ode.rs`, `rates.rs`, `lines.rs`, `contact_rate.rs` |
| [frames.md](docs/contract/frames.md) | frames that move: a frame riding on the frames of its blocks, `in` nested in `in`, carriers, readings at a roll that infer their carrier, what a reading makes riding on its observer, a point or a frame read at a roll owned or stated, joints about a frame's axes, the station words | you touch `program/motions.rs`, `program/planes.rs`'s paths, `Sketch::carriers`, a reading's `under:`, `flatten/carried.rs`, `flatten/valued.rs`, `motion/guide.rs` or `envelope/screw.rs` |
| [parameters.md](docs/contract/parameters.md) | numbers that run (#391): `model::Running`, a declared `param t: Angle over (a, b)`, and the face family's running number, a traced body's formals and the roll's intervals as uses of it; the two readings of what moves, `x at τ` and `over t in (a, b)` (`sweep`, `trace`, an envelope's and a meshing's); a joint's value, `fix(value == τ) f`, and `n := x in f`, drawn where it puts `x`; relations over a parameter, continuation and singular instants, the ledger per parameter, `trace(m over t)`; a joint driven by a law of a parameter (a cam), its jet and its interval bounds; faces swept over a declared parameter, a valued frame's block, frames along a path (#398); a drawing stood at an instant of its march, the timeline's core (#398 L); a frame the drawing moves read as a motion, a trace in space (#398 F); a limit all along a parameter, which moves the drawing's free numbers (#74) | you touch `model/running.rs`, a `param … over`, `sweep(… over s)`, `flatten/valued.rs`, `motion/guide.rs`, `followed.rs`, a joint's `value`, `x in f`, `SolidDef::Family::over`, `TracedE::over`, `CurveE::over`, a reading's roll interval, `flatten/carried.rs`, `P::instant`, `follow.rs`, `CurveBody::Followed`, `motion/law.rs`, `MotionDef::Driven`, `tape::eval_interval`, `follow::stand`/`Scrub` `motion/track.rs`, `limits.rs` or `Constraint::over` |
| [analysis.md](docs/contract/analysis.md) | structural analysis as design intent (#510): a scenario drawn — where its lines fall and how the drawing moves under it, the mesh that was solved, one reading with its answers, read in a worker; an output of a linear solve `K(x)u = f` as a row, its interior a kernel and not a boundary, the adjoint gradient on the factor in hand, the stiffness as strain rows' Gram matrix, a structure's columns and constants, a structure with no displacement to give; load scenarios, `scenario { }` parsed and elaborated into `model::Scenario` — supports, loads, requirements and their grades, targets through the selectors, units, extension and scoping, nothing solved yet; materials as model values in SI, a solid's `of`, their JSON and report; the sparse symmetric factor and its inertia, the lowest modes of a pencil by shift-invert Lanczos, linear buckling, no repeated pair missed; the diagnosis words for analysis (#510 P7) — a rigid-body motion named from the supports, a structure's mechanism, unbounded stress at a re-entrant edge, a degenerate modal pair and its ring, a requirement out of reach; a volume mesh fit for analysis — cells refined to a radius–edge ratio, a size and a least dihedral angle, slivers by their picking region, TET10 nodes on the surface and the feature curves, no element inverted by its Bernstein coefficients; the verification corpus (#510 P8), analytic cases and NAFEMS benchmarks as documents whose claims are their own closed forms, CalculiX as the oracle; frames as claims (#510 S0) — the Euler–Bernoulli beam as the interior's second element, its rows, gradient, mass and geometric stiffness, `beam(…) of m` as a statement, the drawing as the mesh, a scenario's requirements on a frame answered and judged; a frame's driving deflection as a row (#510 S1) — its frame meshed at its joints, its columns the joints' lifts and the unknowns a section is read over by a tape, a spread load's `∂f/∂x`, the row the source's alone; solids read in their plane (#510 S2) — `plane stress`/`plane strain` as a scenario's line, the quadratic triangle as the interior's third element, loads laid on the plane, a region meshed by Ruppert's refinement with its nodes on the drawing's curves, a plane structure factored under minimum degree, what a region answers and why not, a region's driving deflection as a row whose compiled mesh moves with the drawing; solids read in three dimensions (#510 S3) — the quadratic tetrahedron as the interior's fourth element, loads a solid bears, a prism as its face's mesh stacked through its depth, any other solid its exact boundary refined and filled, the six outputs of a solid, a solid's driving deflection as a row stacked over its face's, the error estimated beside every output, the eigensolver's factor as P1's supernodal LDLᵀ, a tension's buckling counted; a filled body's mesh moved by its sheets (#567) — its faces' surfaces as closed forms of the drawing, its nodes placed vertex, edge, face and inside — so its deflection and its measure drive, solved coarse first, and the page leaves its drive to `solventc`; what a body is made of and where, the drawing's: `integral(EXPR over p in S)` and an equation of integrals stated as one row or claimed, `std.measures`'s words over it (`mass`, `volume`, `area`, `moment`, `centroid`, `centerofmass`), a bound given through a word | you touch `interior.rs`, `KernelKey::Interior` or `sparse::Ata::least_pivot`; `model/scenario.rs`, `syntax/scenario.rs`, `parser/scenario.rs`, `program/scenarios.rs`, or write a `scenario`; `model/material.rs`, a `material(…)` group or a solid's `of`; `eigen.rs`, `cholesky::Symmetric`, `sparse::Ldl` or `sparse::Pencil`; `diagnose/analysis.rs`, `Structure::free` or `reach`, `BodyFaces::whole`; `delaunay/refine/cells.rs`, `delaunay/refine/volume.rs` or `delaunay/tetra.rs`; `rust/examples/analysis/` or `tests/analysis_corpus*`; `interior::Beam`, `model/beam.rs`, `syntax/beam.rs`, `program/beams.rs`, `beams.rs` or `report::scenario_answers`; `CKind::Deflection`, `beams::Row`, `interior::Spread`/`Sizing`, `model::Over` or `Sketch::scenarios`; `interior/plane.rs`, `interior/moved.rs`, `delaunay/plane.rs`, `prisms.rs`, a scenario's `plane stress` line or `Sketch::meshed`; `interior/solid.rs`, `interior::Stack`, `bodies.rs`, `beams::Read::errors`, `cholesky::Cholesky::factor_ldl` or `eigen::UNBUCKLED`; `deformed.rs`, `overview/scenario.rs`, a reader's `read_pictured` or `report::scenarios_pictured_json`; `interior::Reads`, `interior::Gauge`, `CKind::Integral`, `model::Measured`, `measured.rs`, `program/measures.rs`, `lib/std/measures.sv`, a reader's `measure`; `pcg.rs`, `Structure::solve_by` or `BodyFaces::reading`; `hulls.rs`, `interior/hull.rs`, `interior::Mover`, `Sketch::refine` or `bodies::COARSEST` |
| [solver.md](docs/contract/solver.md) | constraints owning unknowns, scaling, "solved", rank, tangencies, claims, bounds, the least of a number (`least L`, #74), diagnosis, decomposition, drags, the block-triangular solve and root search | you touch `kernels.rs`, `system.rs`, `solve.rs`, `least.rs`, `diagnose*`, `decompose.rs`, `cgraph.rs`, `sparse.rs`, `cholesky.rs`, `amd.rs` |
| [developables.md](docs/contract/developables.md) | developable panels (#645): `std.panels.Developable` and `std.panels.Development` recognised by what their bodies say, the one path reader, correspondence and branch, supports, fans and ends, closure, refusals, the sheet's band as a solid, the development exact and generic and its isometry, the laid rails as curves, the report, and the four relations the words are written in — a plane touching a path, a contact over an interval, rates against rates, the sides of a sheet | you touch `path.rs`, `developable.rs`, `model/developed.rs`, `solid/sheet.rs`, `flatten/developable.rs`, `program/developed.rs`, `RegionShape::Sheet`, `CurveBody::Developed`, `PlaneTangent*`, `LineFraction`, `Word::Holds`, a rate row comparing rates, or `std.panels.Developable`/`std.panels.Development` |
| [solids.md](docs/contract/solids.md) | the body rule and its words, `std.solids`'s `cut`, `union` and `common` over `B and S` / `B or S`, the containment claim `every q in a: q in b`, faces and their names, a refused solid said once, sheets, solid claims, glTF, meshes, a solid cut by a plane, a flat part's outline and its DXF, solids of one binding evaluated once and placed, a mirrored instance's solids reflected, a body a file gives (`SolidDef::Given`, its B-rep untouched), the spiral bevel | you touch `solid.rs`, `csg.rs`, `differ.rs`, `mesh.rs`, `mesh/section.rs`, `hidden.rs`, `gltf.rs`, `flat.rs`, `dxf.rs`, `model/bindings.rs`, `model/solids.rs`'s `Given`, `program/refused.rs`, `solid/says.rs`, `solid/endless.rs`, `flatten/said.rs`, or `hypoid.sv` |
| [generating.md](docs/contract/generating.md) | named motions, the kernel's trajectory, a surface's contact under a twist and the constant twist's walk and sheet, planar generation, solid placement, swept solids and their admission, export tolerance, sectors, screws, the Wankel | you touch `motion.rs`, `generate.rs`, `solid/admission.rs`, `brep/sweep`, the kernel's `trajectory.rs`, `contact.rs` or `swept/` (a toolpath cut piece by piece: `swept/pieces.rs`, a ball-end mill's runs `swept/raster.rs`), or the native export |
| [analytic.md](docs/contract/analytic.md) | surface references, envelopes, interval bounds, shell topology, and the post-solve B-rep as Rust API (patches, seams, corners, edges, face boundaries) | you touch `envelope/`, `patch.rs`, `seam.rs`, `interval.rs`, `topology.rs` |
| [fields.md](docs/contract/fields.md) | continuous motion solids, field meshing in the page, material fields, an operand built exactly read by its own boundary, removed tracks | you touch `solid/field/`, `delaunay/`, `crease.rs`, or the mesh worker |
| [brep.md](docs/contract/brep.md) | the solver's use of the kernel: which kernel an export uses, OCCT as oracle, the bodies `brep::sweep` builds, what the app reads as an exact B-rep; and the index of the kernel's own contract, the rows below | you touch `brep::export`, `brep::sweep`, the CLI's `--kernel`, or look for a kernel rule's file |
| [kernel.md](rust/cad-kernel/contract/kernel.md) | the kernel as a whole: the clean-room crate and how it is released, its public surface (what the root names, listed in `api.txt`; the module tree hidden), its modules, its errors, the context a caller passes in and what a curve or a sheet keeps of itself, the recipe and the solid graph it builds from | you touch the crate's `lib.rs`, `error`, `util::context`, `util::kept`, `recipe`, `graph`, `plan`, make an item `pub`, or the release |
| [geometry.md](rust/cad-kernel/contract/geometry.md) | curves and surfaces: their kinds, parameters, feet, enclosures, nets and fits, and their images under an affine map | you touch `brep/geom`, `nurbs`, `affine`, `enclose`, `plane2`, `cubic` |
| [topology.md](rust/cad-kernel/contract/topology.md) | the B-rep itself: faces, edges and their uses, pcurves, seams and poles, tolerant topology and the tolerance passed in with its named reaches, sewing, the solids built from profiles, a B-rep reflected, and what is measured of them | you touch `brep/topo`, `tolerant`, `util::part`, `sew`, `build`, `props`, `pattern`, `planar` |
| [intersection.md](rust/cad-kernel/contract/intersection.md) | where surfaces, curves and points meet: closed forms, traces and marches, touches, certified roots, and a point read against a face | you touch `brep/ssi`, `query`, `meeting`, `zero_set`, `isolate.rs`, `interval.rs` |
| [booleans.md](rust/cad-kernel/contract/booleans.md) | the arrangement of two solids into a cell complex and the selection from it, flush faces, slivers, and a solid cut by a plane | you touch `brep/boolean`, `complex`, `flush`, `sliver`, `section` |
| [rounds.md](rust/cad-kernel/contract/rounds.md) | the kernel's rounds and chamfers: the rolling ball, runs, corners, spills, a radius that varies (the words and their lowering are [rounds.md](docs/contract/rounds.md)'s) | you touch `brep/fillet`, `rounds`, `spill`, `corners` |
| [offsets.md](rust/cad-kernel/contract/offsets.md) | a solid grown, shrunk, shelled or thickened, faces drafted, faces deleted, rounds taken out | you touch `brep/offset`, `draft`, `defeature`, `taken_out` |
| [meshing.md](rust/cad-kernel/contract/meshing.md) | the mesh of a B-rep, to a measured sag | you touch `brep/mesh` |
| [step-written.md](rust/cad-kernel/contract/step-written.md) | the STEP file the kernel writes: what it states, its curves and pcurves, its tolerance | you touch `brep/step`, `fit`, `step_check` |
| [step-read.md](rust/cad-kernel/contract/step-read.md) | the STEP file the kernel reads: read correctly or refused by name, the corpus and its mutants | you touch `brep/step_read`, `step_file` |
| [app.md](docs/contract/app.md) | the document as source, splicing edits, graft, solid gestures, every word and command as one menu (the lexicon, the palette, the word in hand written as its statement), the workspace, the glass box, callouts, the program panel and editor, the signs drawn over the notation of sets, the names under its caret, drags in the page, the timeline | you touch `edit.rs`, `io.rs`, `lexicon.rs`, `overview/`, `callout.rs`, `syntax/symbols.rs`, `syntax/ligatures.rs`, or `web/src/app/` |

## Rules for every change

- **Model and drawing are separate files.** `.sv` is geometry, constraints, hints and assertions
  only; presentation belongs in `.svd` ([docs/solvent-drawing.md](docs/solvent-drawing.md)).
  Never write `class`, `style`, `view`, `section`, `dimensions` or callout placements in model
  source (the full rule: [language.md](docs/contract/language.md)).
- **The core owns every algorithm.**  A change to the model, a constraint type, diagnosis,
  decomposition or the solvers lands in `rust/gcs-solve/` (the language's in `rust/gcs-core/`)
  with a Rust test in `rust/gcs-core/tests/`, the suite of both crates — **a new file there is
  listed in `tests/main.rs`** (one binary, `autotests = false`; `every_file_is_a_module` fails
  an unlisted file).  A binding changes only when the *surface* changes.  Geometry or numerics
  in TypeScript belong in Rust instead.
- **A kernel change is tested in the kernel** (#1077): a test that names nothing of the model,
  the solver or the language is `rust/cad-kernel/tests/`'s (its own `tests/main.rs`, one binary,
  the same gate on an unlisted file), written against `cad_kernel::…` and run with no solver
  built.  A test that elaborates a document to reach the kernel is the core's.  No file under
  `rust/gcs-core/tests/` tests the kernel alone.
- A new *entity* kind stops the build in the exhaustive `match e.kind` arms — `model.rs`
  (`entity_params`, `own_params`, `own_length_params`, `children`, `min_children`, `count`,
  `bounds`, `distance_between`, `point_to_drawn`, `class_of`, `set_class`, `spatial`), `graft`'s
  remap, `overview::drawable`, `svg::entity`, `program`'s build and `set_class`,
  `model::kind_initial` and the FFI's `ent`/`kind_id`.  Give it an arm in each; `primitives()`
  and `topology_key` are where it joins the document.  A kind **evaluated rather than drawn**
  (`Face`, `Solid`) answers `spatial()` and owns no parameter.
- Every new constraint type = a vectorized kernel in `kernels.rs` (added to `KERNELS`; the
  registration order **is** the kernel id) declaring its `degree` — the power of length its
  residual carries, 1 for a signed distance and 2 for a squared one — a `CKind` variant in
  `constraints.rs` declaring its `spec` (constructor args as (attr, kind) pairs), `params()`,
  `consts()` and `default_arg()`, and a row in `rust/gcs-core/tests/jacobians.rs` (FD check,
  spec round-trip).  Both bindings generate their classes from `report::registry_json`.
- A type whose spec carries a `Length` or an `Angle` is a *dimension*, and dimensions are drawn.
  `callout.rs` matches `CKind` exhaustively in two places: give a new type a `Pen` arm (its
  drafting figure) and a `frame` arm (the `Frame` its placement is written in), or list it in
  `undrawn!`.  `every_dimension_is_drawn` checks the arm produces a figure.
- **Every case in the library is a Solvent document**: a `.sv` file in `rust/examples/` whose
  builder elaborates the text (`examples::document`).  `with_params` gives the document's own
  named numbers (`w := 100`, `distance(a := 30)`) the caller's values — no second copy in Rust.
  A start off the solution is `jitter`, a function of the sketch.  **Seeds must track
  parameters** (`pythagoras.sv` places its square from `la`/`lb`).  `tests/examples_sv.rs` holds
  each document to what the library advertises.
- **What is not a drawing is not a case** (`fixtures.rs`).  `laman` and `henneberg_edges` make
  random graphs for property tests; they stay in the core, in their own module, off the case
  library and the app's menu.  A case belongs in Solvent when its numbers are things a person
  would state, and stays a generator when a program measured them.
- **Which tests run when** is [docs/testing.md](docs/testing.md).  CI is the gate: the fast
  suite, every crate, the release wasm and the web suite on every push
  (`.github/workflows/test.yml`, the kernel's suite alone and the core's in four shards), the native
  release library every night (`slow.yml`).  Before a push run
  `make test-changed`, not the whole of `make test`; while editing, the module in hand.
- Slow tests are gated by `#[ignore]` (cargo). The **slow tier** — a test of ten seconds or more
  timed alone, up to minutes (gear whole-member verifications) — is
  `#[cfg_attr(not(feature = "slow"), ignore = "slow tier, …")]`, run by `make test-slow`
  (`OCCT=1` for the OCCT oracles too) and by CI every night (`.github/workflows/slow.yml`); `make
  test` leaves it out.  A fast test that grows past ten seconds is made smaller or moves there,
  unless a contract file names it as its gate: that one is made smaller or stays.
- **Measure compile time and test time separately**
  ([`docs/build-performance.md`](docs/build-performance.md)). `make test` builds both release
  artefacts and runs every integration suite and doc test. Release: incremental ThinLTO, 16
  codegen units; native test profile: opt-level 2, debug assertions, no debuginfo. The core suite
  is one binary (`gcs-core/tests/main.rs`) and the kernel's another (`cad-kernel/tests/main.rs`);
  libraries and binaries have `test = false`, so an
  in-source unit test needs that target's harness enabled again. The TypeScript cache lives in
  `web/dist`, so removing the output removes it.
  Unpacked debuginfo in `target/debug/deps` makes macOS launches slow: keep `debug = 0`;
  `cargo clean --profile dev` clears an existing accumulation.
- Benchmark on a quiet machine (`uptime`; a JVM indexer often runs here).  Native:
  `rust/gcs-core/src/bin/bench.rs` (`cargo run --release -p gcs-core --bin bench`); wasm: `npm run
  bench`; opening an assembly in the page: `npm run bench:open`; `make bench` runs them all.
  Wall-clock medians only — no harness dependency.
- The ABI is a panic boundary: every entry point runs inside `guard`, so a core panic becomes
  `gcs_last_error()` and a neutral return.  That needs `panic = "unwind"` in the release profile.
  `wasm32-unknown-unknown` aborts whatever the profile says, so untrusted input (a document) is
  bounds-checked in the core as well.
- Determinism: ordered containers only (`Vec`, `BTreeMap`/`BTreeSet`), never `HashMap` iteration
  in the solve path.  Every random draw comes from the seeded `rng::Rng`.
- The trust-region loop is `newton::dogleg` over a `TrustRegion`; a new thing to minimise
  implements the trait rather than copying the loop.
- Nothing in the project is auto-formatted: there is no `rustfmt.toml`, and `cargo fmt` would
  reformat every file.  Match the surrounding style by hand (100 columns).
- No LAPACK/BLAS: the QR, complete-orthogonal, SVD, LDLᵀ and sparse Cholesky routines are ours,
  and `linalg.rs` checks them against `nalgebra`, on purpose — the dense ones where they live, in
  `rust/cad-kernel/tests/`, the solver's factors and eigensolver in `rust/gcs-core/tests/`.  **The
  library has no dependencies; its tests have one reference implementation**, a
  `[dev-dependencies]` entry of each of the two crates so nothing links into the cdylib or wasm.  Each test also states the property (`A ≈ QR`,
  `NᵀN ≈ I`, minimum-norm orthogonal to the null space): agreement is evidence, the property the
  contract.

