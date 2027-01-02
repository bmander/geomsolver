# Architecture

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you need the map: which
layer a change belongs in. An issue number (#n) or a spec version ([0.n], see the [language
changelog](../solvent-changelog.md)) says where a rule came from.

Currently: **Stage 5 done, and Stage 7a/7b — solids**, in **one** implementation —

* **core** (`rust/cad-kernel/`, `rust/gcs-solve/`, `rust/gcs-core/`): the whole engine in Rust, no
  dependencies.
  Model and constraints
  (`model.rs`, `constraints.rs`), vectorized kernels and the compile-to-plan `System` (`kernels.rs`,
  `system.rs`), our own DogLeg/LM plus dense and sparse linear algebra (`newton.rs`, `linalg.rs`,
  `sparse.rs`, and `cholesky.rs` over `amd.rs` for a mesh's system) and a sparse symmetric
  eigensolver (`eigen.rs`), structural diagnosis (`graph.rs`, `diagnose.rs`), decomposition into
  solve plans (`cgraph.rs`, `decompose.rs`), witness analysis (`witness.rs`), presentation
  (`style.rs`), drag/solution management (`solve.rs`, `homotopy.rs`), dimension callouts
  (`callout.rs`), dimension
  expressions (`expr.rs`), parametric curves (`curve.rs`), **solids** (`solid.rs`, `csg.rs`,
  `mesh.rs`, `hidden.rs`), the **Solvent** language (`syntax.rs`, `flatten.rs`, `program.rs`,
  `edit.rs`, `tape.rs`), JSON export (`io.rs`, `json.rs`), the rebuild walk behind deletion, copy,
  paste and a drag's part (`graft.rs`) and the reference sketches (`examples.rs`, over
  `rust/examples/`).  **The solver is a crate of its own, and knows no Solvent** (#409, step
  7): `gcs-solve` (`rust/gcs-solve/`) is the model, its constraints and kernels, the solvers,
  diagnosis and decomposition, and everything they reach — the curves, the solids, the motions
  and the B-rep that the model evaluates, for **the solids are the solver's** (step 6, decided).
  `gcs-core` is the language and what is built on it: the parser, elaboration, modules,
  presentation, the case library, the reports and `io`, the callouts, the renderer, SVG and
  glTF.  It depends on `gcs-solve` and re-exports each of its modules under its own name, so
  `crate::model` in the core and `gcs_core::model` outside it name what they always did, and
  the ABI, the CLI and the suite (`gcs-core/tests`, which tests both) are unchanged.  **The
  compiler holds the line**: nothing in `gcs-solve` can name the crate built on it, so no route
  from the solver arrives at the language.  The source-scanning gate that held it inside one
  crate (`tests/layering.rs`, steps 0–6) is gone with the reason for it.  **The B-rep kernel is
  a crate below the solver** (`cad-kernel`, `rust/cad-kernel/`, MIT OR Apache-2.0, to be
  published on its own): the exact B-rep, its geometry, Booleans, mesher, STEP, the recipe
  and the plan that builds it from its root, the graph a Rust program writes (`graph`, #1068), and the numerical ground both stand on (`util`: `fmath`, `space`, `interval`, `roots`,
  `linalg`, `json`, `par`, `clock`, `rng`, `bvh`, the exact `expansion`s and the filtered
  `predicates` over them, a union-find and the Gauss rule).  `gcs-solve` re-exports it as `brep` (beside `brep::sweep` and `brep::export`,
  which read the model and stay the solver's) and each `util` module under its old name, so
  `crate::fmath`, `gcs_core::brep::geom` and the rest name what they always did.  Nothing in it
  can name the solver or the language.  **Its tests are in the crate** (#1077,
  `rust/cad-kernel/tests`, one binary, `cargo test -p cad-kernel`): a test that names nothing of
  the model, the solver or the language is the kernel's and is written against `cad_kernel::…`,
  so the same compiler holds the line for the tests as for the code, and a release runs that
  suite from the package; a test that elaborates a document to reach the kernel stays the
  core's (`gcs-core/tests`).  No file of the core's suite tests the kernel alone.  **Its contract
  is in the crate too** (`rust/cad-kernel/contract/`, a file a layer of the kernel): each rule
  under a heading that states it, with the tests that hold it named beneath, which the kernel's
  suite reads (`contract::`) and the core's for the gates that are its own
  (`kernel_contract::`).  **The sweep is the kernel's** (#721 F2): the trajectory a
  solid is carried along, each face's contact under it, the walk of the characteristic, the sheets,
  the trims and the closed swept solid belong in `cad-kernel`, which chooses its method from the
  trajectory's structure; `gcs-solve` keeps the drawing's reading — a motion lowered to the
  kernel's `trajectory::Trajectory` (`Family::trajectory`), the tool and the blank read off the
  model — and puts the kernel's refusals, typed by geometry with a witness, into words.  The
  trajectory (`trajectory`: the pose and its rate `Motion`, the constant twist `Screw`, the
  instantaneous `Twist`) and each surface's contact under a twist (`contact`) are there, and
  `envelope::Motion`, `envelope::Error` and `motion::Screw` are their re-exports.  So is the
  constant twist (F2b, `swept`): the tool as its faces (`swept::tool`, `swept::surface`), the walk
  of its characteristic (`swept::constant_twist`), the sheet fitted and judged (`swept::sheet`) and
  the screw's sheet (`swept::helical`); `solid::constant_twist` and `brep::sweep::helical` hand
  them what the drawing says, and the readers of a tool's faces off a drawing are the solver's
  extension traits (`solid::ReadRevolved` and the rest).  So is the generating class's reading
  (F2c): a tool point's contact chart and its contact times along the trajectory
  (`swept::generating`), the cutter sectioned at its stations (`swept::cutter`) and its contact
  curves traced into a sheet (`swept::trace`); `Family::normal_velocity` says the kernel's
  `Uncharted` in the drawing's words, and `SweepContacts::chart` hands the tracer the lowered
  motion and the roll.  So is a ball's tube (`canal`), its rows typed (`canal::Row`,
  `Seen`), and the ball read from the tool's B-rep (`canal::ball`, #721 F1c); `solid::canal`
  gates the tube against the sweep's field and says its refusals.  So is a tool on fitted faces slid
  (`swept::lifted`, #993).  So are the planar classes' readings: a closed curve's inner
  envelope under a planar motion (`swept::planar`) and the region a planar tool sweeps
  (`swept::region`), each refusing by a typed row, and the tool a planar subtraction reads, its
  section at each height cut from its B-rep (`swept::subtraction`, #721 F1c); `envelope::planar`
  reads the curve and its material (`PlanarField`) off the drawing, and it and
  `envelope::swept_region` say the refusals.  So are the generating class's rows asked of one placement (`swept::admission`:
  `check` for a relative rotation, `check_screw` for a constant twist, failing by
  `constant_twist::Row`), and the choice of a sweep's class: one `swept::dispatch::sweep` reads
  the tool from its B-rep and the trajectory by its structure, asks the classes in order and admits
  by the first that takes it, or refuses by a typed `dispatch::Row` with a witness (#721 F1c);
  `solid::admission::admit_body` reads the body's sweeps, each tool's B-rep, placements and blank
  off the drawing, hands each sweep to the kernel and says its refusals in the drawing's words.
  So are the planar classes' builds (an envelope's prism, `InnerEnvelope::prism`; a swept
  region's profiles and lofts, `swept::region::profiles` and `lofted`), on the cubic B-spline
  basis and its fit (`cubic`: what a drawing's curves are read by, `curve` re-exporting it), and
  the generating class's traced sheet (`swept::trace::traced_sheet`), and the sector an indexed
  body is built as: its indexing, the side through its cuts' gaps and the cells it is split into
  (`swept::sector`), which `brep::sweep::sector` judges by the body's material field, the
  semantic reference.  So is the extruded cutter's sheet (`swept::extruded`), its profile's cuts
  under a motion of its plane read in closed form (`swept::planar_cut`, the drawing's generated
  profiles' `generate` held to it); `brep::sweep::extruded` reads the cutter and the motion in
  the profile's plane (`Family::in_frame`). the trims and the closed solid move
  with no change in behaviour; until each has, it is held where it is, and no new walk is built
  in the solver.  The solver is usable
  without the language at run time as well: a sketch is built from entities and constraint
  records, solved and diagnosed through the ABI with no document
  (`gcs-ffi/tests/without_a_document.rs`).  What the two share is defined below both: the words
  and types the model shares with the language (`Cmp`, `BodyWord`, `Span`, `num`, `snake`,
  `one_of`, `public_path`) in `vocab.rs`, which depends on nothing (`syntax`, or `program` for
  `public_path`, re-exports them), and which solids are *objects* in the model
  (`model::objects`, re-exported by `overview`).  What elaboration hands the solver checked is
  made by a constructor (`model::SolidClaim::new`, `model::Sweep::new`), never a literal: the
  fields stay the solver's, so nothing past elaboration rewrites one.
  **Presentation rides on the model as tags and an annex** (#409, step 5): an entity and a
  constraint carry their classes as names (`vocab::Classes`, re-exported by `style`), which
  nothing that solves reads; the document's sheet is on the sketch as `Sketch::presentation`, a
  `model::Annex` the model clones and grafts and never reads, and `style` alone puts it there and
  resolves it.  `sheet`, `set_sheet`, `style_of` and `style_named` are the trait
  `style::Presented`, implemented for `Sketch` in `style.rs`: a crate adds no method to
  another's type, so a caller imports the trait.  The sketch stays the one document a handle names, so the ABI is unchanged.
* **the solver without its evaluator** (`solid::EVALUATES`): a program that solves constraints and
  evaluates no solid takes `gcs-core`, or `gcs-solve` under it, with `default-features = false`,
  which turns the `solids` feature off.  The feature is on by default, so the ABI, the CLI, the app
  and the suites are the whole engine.  **The solids stay the solver's** (#409, step 6): this is
  one crate built two ways and no second boundary, since the evaluator's memos live among the
  model's own.
  * *What it leaves out* is whatever reads a body's exact boundary: building, meshing and
    exporting a solid, its faces, measures and claims, a field, a driven filled body, and a body
    given by a STEP file; and a scenario on a solid, or a deflection of one that drives, which
    find their supports and loads on its faces.  What reads none stays: constraints, frames,
    motions, a beam frame's analysis, and an integral over a prism, which is read off its face.
  * *It refuses, and never passes over.*  Each way into the evaluator answers
    `solid::UNEVALUATED`: a claim about solids is undecided, a `use` of a STEP file is refused where
    it stands, an equation that drives the drawing by a solid's boundary is refused as one the solve
    cannot read, and a drawing with solids is told once (N080, and once in the diagnosis) that none
    of them was checked.
  * *The guard is a constant, not a `#[cfg]`*: `if !EVALUATES { return … }` at the way in, so every
    build checks the code behind it, and the linker drops what no call reaches.  A new way into the
    evaluator needs the guard.  A wrapper whose callers go on into the kernel with its answer is
    `#[inline]`, or their code is kept for an answer that never comes.
  * *Gates*: `gcs-core/tests/unevaluated` (the solver's own tests again, and the refusals) and
    `scripts/solver-size.sh`, which fails where the kernel is linked again.  Both need
    `--no-default-features`, and CI's `solver` job runs them.  It is compiled whole either way: the
    feature makes what is linked smaller, and the build little faster.
* **ABI** (`rust/gcs-ffi/`): one flat C ABI over the core, built twice — a self-contained
  `wasm32-unknown-unknown` module and a native `cdylib`, where the *panic boundary* is checked
  (`gcs-ffi/tests/panic_boundary.rs`): `guard`'s `catch_unwind` only catches on native (wasm
  aborts), hence `panic = "unwind"` in release.
* **binding**: `web/src/core/` (TypeScript, WebAssembly) — *thin*: proxies over handles, buffers for
  hot-path numbers, JSON for ragged results.  It contains no algorithm and re-derives no number the
  report carries (a motion's `movingParams`).  **A `use` resolves against what the host handed over,
  then the library**: `gcs_module_set` is the browser's "beside the document" — `core/modules.ts`
  asks `gcs_program_uses`, fetches each through the app and hands it over, transitively; linking
  stays the core's (`modules::link`, in the CLI's order).  Which paths a `use` is looked for at is
  the core's answer too (`gcs_module_search_paths`, `modules::search_paths`), and so is whether a
  text is an exchange file that gives a body (`gcs_text_is_step`, asked of the text's head): the
  binding never asks the `use`s of one, which is not Solvent and may be megabytes, and
  `gcs_program_uses` answers `[]` for one without parsing it.  `gcs_module_set` takes a module's
  bytes and the path the host found them at as `modules::decode` reads them, an exchange file
  lossily where its strings are not UTF-8, and refuses any other text that is not UTF-8 with 0 and
  `gcs_last_error`, never storing an empty module (`host_modules.rs`; `core.test.ts`, "an exchange
  file is handed over as it came and never asked for its uses").  It keeps what `link` is handed
  (`modules::Found`: the text, shared, whether its path names an exchange file, and its digest)
  and the path beside it, which `gcs_module_path` answers, so a host passing a module on passes
  its path with it.  **A module's text crosses to a worker once** (#993 stage 2):
  `gcs_module_digest` names the text a `use` reads by the core's `modules::digest` (taken once, as
  it is handed over, and what a fresh link finds a file read before by), so `related` copies a
  text out of the core only when its digest is new, a job names each module `[name, digest, path,
  text]` with the text left out where that worker was sent it last (a `ModuleOutbox`, the page's
  account of each worker, made with it; `modules.received`, the worker's, as each message
  arrives), and a worker tells two lists apart by `modulesKey` — names, digests and paths —
  installing a list its core has already not again
  (`core.test.ts`, "a module's text crosses to a worker once, and is named by its digest after";
  `object-builds.test.ts`, "a module's text crosses to a pool worker once, …"; `host_modules.rs`).  The dev server serves `rust/examples/` as
  `examples/…` and `app/remote.ts` asks it first (edits show on refresh, no wasm rebuild), else the
  compiled-in copy is read.  **File ▸ Open GitHub project gathers texts and nothing more**:
  `app/github.ts` reads a repository's (or a folder's) project files — the tree from GitHub's API,
  the files from `raw.githubusercontent.com`, or, given a token for a private repository, from
  the API's contents, the token held in the page's memory and sent to `api.github.com` only — and
  opens them as a drawing folder is opened (`program::openProject`), the panel on its tree
  (`github.test.ts`).  The page's address carries the project as `?github=owner/repo/…` (the
  dialog's address without its host, `githubPath`, never the token), so a repository can link
  to its drawing and a page opened on one opens it.
* **CLI** (`rust/gcs-cli/`): `solventc` parses, elaborates, solves, diagnoses and reports on a
  document, and resolves modules (`engine/parts.sv` beside the document or an ancestor, then
  `library::MODULES`).  **Every host looks for a module in one order** (#993 stage 2):
  `NAME.sv`, then `NAME.step`, then `NAME.stp` in each directory, the document's own first and
  then its ancestors, nearest first, then the library (`modules::search_paths`,
  `module_search.rs`) — in one directory the Solvent document wins, and a nearer exchange file
  wins over a farther document (`a_use_is_looked_for_as_sv_then_step_then_stp_nearest_first`).
  **A document is never its own module**: `search_paths` does not name the document itself, so
  `foo.sv` saying `use foo` reads the `foo.step` beside it, and a `use` only the document would
  answer is E070, "no module `foo`" (`a_document_is_never_among_its_own_candidates`,
  `a_document_named_like_the_file_it_reads_reads_the_file`).
  **Every spelling of one file finds the same modules** (#1391).  `search_paths` is a function of
  text and tries a directory for each part of the path it is given, so a host gives it the
  document's whole path, not what was typed: the CLI its canonical path (`main::whereabouts`), as
  a drawing's loader does, the page its path in the project.  The ancestors are then all of them,
  to the filesystem's root — nothing in Solvent marks where a project ends, and nearest first
  means a stray file high in the tree answers only a `use` nothing nearer does, though before the
  library.  A document opened through a symbolic link looks where the file is, and is not its own
  module under the link's name either.  Paths are said as they were typed: a module's is joined to
  the directory as typed, except through a link to the file
  (`every_spelling_of_a_document_finds_the_same_modules`,
  `a_document_opened_through_a_link_looks_where_it_is`).
  The CLI, a drawing's loader, the `fixtures` crate, the ABI and the examples' gates read a module
  file's bytes through `modules::decode`, given the path they found it at: UTF-8 as it stands, an
  exchange file lossily (its geometry is ASCII; real files carry Latin-1 in their strings),
  anything else refused.  **A file found by an exchange file's name is one whatever its text**:
  the resolver `modules::link` takes answers what the host found (`modules::Found`, `Found::at` a
  path), so an empty `bracket.step`, or one not starting `ISO-10303-21;`, is given to the kernel's
  reader as found by that name, never marked in its text, and the reader refuses it at the `use`
  in its own words, once — E072
  "`bracket`: line 1, byte 0: the file does not start `ISO-10303-21;` at …" — never linked as an
  empty Solvent module or parsed as Solvent
  (`a_file_found_as_an_exchange_file_is_read_as_one_and_refused_if_it_is_none`,
  `a_step_file_that_is_no_exchange_file_is_refused_at_the_use`,
  `a_file_found_as_an_exchange_file_that_is_none_is_refused_at_the_use`).  The first candidate
  that is a file is the module: one that does not read is said beside its path and resolves
  nothing — on stderr and E070 at the `use` for a model; for a drawing's loader, whose answer is
  `drawing::Loaded` (none there, a text, or why one there does not read), the drawing's error
  names the module and why — rather than a farther file or the library's copy standing in for it
  (`a_module_file_is_read_lossily_if_an_exchange_file_and_said_if_it_does_not_read`). It **invents no wording**: a per-document line is `diagnose::summary`, a
  culprit is `io::describe_with` (`SourceMap` names, never `P0`; the app uses `gcs_elab_describe`; a set of rows holding
  some of a defined word's and not all names the row, `io::describe_among`, #529),
  `--json` is `report::*_json`.
  **A reader that has gone stops nothing** (#1056): every line goes through `streams.rs`'s
  `println!` and `eprintln!`, which drop what a closed pipe refuses, so under `solventc … | head`
  the files asked for are written and the exit code is the run's; any other failure to write
  panics, as std's (`cli::a_closed_pipe_is_no_panic`).
  **Where a name landed is part of the report**: `report::positions` zips `EntKind::scalar_names`
  against `Sketch::entity_params` (`hinge.x`, `base.r`); `--where NAME` filters it (a name and
  everything under it), `--json` publishes it, narrowed by the same flag.  **What a body
  measures is read only where a name asks for it** (#904 A12): a solid's volume, area, bounds and
  faces, a panel's rulings, a development's lengths are a build each, so `--json` unasked
  publishes the drawing's numbers and no body's, as the text report builds none unasked; a
  `--where` reaching a body builds it in either (`positions_where`'s `asked`), and the JSON costs
  what the text costs (`the_json_report_builds_no_solid_the_text_report_does_not`).  **A measure
  asked of a solid that is not built is no success** (#387): where neither its build nor a stand-in
  measures a solid `--where` asks for — the one it names a measure of, or one under the name —
  `report::solids_refused_where` says why, never "names nothing there", led by where the statement
  that refused it is written (`` `part[0]` is not built: 34:3: … ``), and the
  run exits 1 (2 where it did not solve), with `--json` too, whose refusals go to stderr.  A
  measure read off a stand-in is there, said so, and exits as it did.  A repeated block's solid is
  asked for by its key or as a reference writes it (`asked_by`: `part`, `part[0].volume`)
  (`cli::a_measure_of_a_solid_not_built_exits_non_zero_and_says_where`).
  **And so is what a value came to** (#596): `Elaborated::values` is read by the same rule, each line
  `report::value_text` (`torque = 0.0864 N·m`), published as `values` (`report::values_json`);
  each claim over values is `report::value_claim_text`, said under the outcome line and published
  as `valueClaims` (`a_documents_values_are_read_and_claimed`); of a refused document each
  refuted one is said, which is often why (`a_refused_document_says_its_refuted_claims`).  **A top-level value can be
  given for one run** (#656): `--set NAME=VALUE` hands the text and the values to
  `edit::rebind`, which splices each value where the document's top-level `NAME := …` writes
  its own — every other byte and every line kept, so the run reports under the file's own name,
  resolves its modules beside it and places a diagnostic on the author's line — and refuses, in
  its words and exit 64, a name inside a component, one that is no value, an input nothing
  binds, or a value that is no expression; the report says `report::rebound_text` first under
  the outcome, published as `set` (`report::rebound_json`), and `--set` takes one document
  (`a_value_is_set_for_a_run`, `a_top_level_value_is_given_for_a_run_and_nothing_else_is`).
  **A bare number keeps the unit it replaces** (#940): `edit::rebind` appends the unit of the
  value it is spliced over where that is one literal (`-6` over `1"` is `-6"`), else the
  document's unit or `deg` where the value is a length or an angle by its declared type or
  worked out over the values bound above it (`a_bare_number_given_keeps_the_unit_it_replaces`).
  **A drawing hands its values on** (#940): `drawing::compile_with` gives each model the drawing
  imports its import's `with` values and each of the run's it binds at its top level
  (`edit::binds` says which; a name none binds is refused), the import's own over
  the run's, a model given values being a snapshot of its own; `Compiled::rebound` is said under
  `drawing compiled` per alias and published as `set` (`a_drawing_gives_its_models_values`).
  **A drawing that compiles may still be told something** (#1373): `Compiled::warnings`, each a
  code, a span and the core's words, said on stderr and published in the JSON's `diagnostics`,
  by the ABI as `warnings` and by the page under the sheet; the SVG and the exit are unchanged.
  The one there is, D002, is a view whose shown geometry reaches past its paper
  (`drawing/render.rs`'s `off_sheet`, over the points it strokes and not `sketch_bounds`' box, which
  is loose in a turned plane), said for a view, a section and a sketch and not of a dimension
  (`a_view_running_off_its_sheet_is_told_how_far`).  D001 is a drawing refused.
  **A report names a copy as a reference writes it** (#940): `report::positions` publishes a
  repeated block's key (`#53.0.c0.x`) by `public_path` (`c0[0].x`), keeping the key only where two
  copies come to one path, and a line or an arc adds its `length` in space; `--where c0` reaches
  `c0[0]` (`a_report_names_copies_by_their_index_and_lines_by_their_length`).
  **A point asked about says where it stands** (#904 B9): one drawn in a plane or a spatial frame
  other than the front at the origin adds `world.x`, `.y`, `.z` beside its own numbers
  (`Sketch::world_point`) — a reading of the report and no name of the language, given where the
  point is asked and never in the unasked table (`where_says_where_a_point_stands`).
  **A name that is another's is read through** (#904 B9): `SourceMap::called` keeps the flattener's
  aliases (a group's member naming geometry or a group, a formal and what it was given), and
  `SourceMap::read_through` says what a name asked is, so `--where arm.ends.foot` prints the point
  the group calls `foot`, by the name asked; an instance asked lists its own names alone, never
  its formals, and the unasked table none of them (`where_reads_a_groups_members`).
  **A cut list is the core's** (#940): `--parts` prints `stock::text` of `stock::cut_list`, each
  part by binding (then alike by name, box and volume), its box `stock::oriented`'s — the
  smallest square to pairs of its largest flat faces' normals or its own axes — published as
  `cutList` (`tests/stock.rs`).  `--flat DIR` writes the flat ones among those parts as DXF, what
  is flat and what its outline is being `gcs_core::flat`'s ([solids.md](solids.md)).  The files are
  staged and committed together, a part refused is said on stderr in the core's words and fails
  the run, and the parts that are flat are written still
  (`flat_parts_are_written_and_the_rest_refused`).
  **What two models differ by is the core's** (#1056): `--diff OLD.step NEW.step` prints
  `differ::text` of `differ::compared` ([solids.md](solids.md)) and exits as `diff` does, 0, 1 or
  2 (`two_step_files_are_compared`).
  Exit codes 0/1/2 are
  `Diag::severity` and `SolveResult::success`; 64 is the command line itself (`misuse`: the one
  line saying what was wrong, the synopsis and a pointer to `--help`, never the whole of it), and
  `--help` names every option the parser reads (`help_lists_every_option_examples_and_the_primer`).
  **A solid read at an unsolved pose never hides the solve** (#571): `solid_diagnostics` of a
  pose the solve did not settle on blame statements nothing is wrong with, so they are no
  document error and no exit — the run says its outcome and its diagnosis, then
  `program::NOT_BUILT` with each as a `note[E080]` line beneath; `--json` fills `diagnosis` and
  carries them as `notBuilt`, apart from `diagnostics`; the exit stays 2
  (`a_solid_at_an_unsolved_pose_does_not_hide_the_diagnosis`).
  The importer seam is a `Source { name, text }` list in, a report per source out — **the core
  takes text and has no filesystem** (it runs in wasm).
  `--stl` writes binary STL through `gcs_core::mesh` (`--solid` says which).
  **A run's outputs are a list, and each solid is built once for all of them** (#592): every
  `--stl`/`--step` pair, `--step-assembly`, `--flat`, `--gltf` and `--png` is an output of its own (`Writes`), and a
  qualifier (`--solid`; `--view`, `--size`, `--hide`, `--zoom` for a picture) belongs to the last output
  before it that it qualifies, or, given before every output, to each output told none of its
  own (`Opts::qualified`).  A `--measure` reads the solid the run wrote its file from.  An option
  that takes one value (`ONCE`), a qualifier given twice to one output, two outputs to one file
  and a qualifier with nothing to qualify are each refused as a command line (64), never dropped
  (`a_repeated_option_or_output_is_refused`).  Every output reads the one solved sketch, so its
  memo builds a solid once, and the pictures come after the exports and read a copy of it given
  what each export built (`brep::export::supply`: a static body's B-rep about its own origin,
  `solid::exact::about_origin`; a swept body's as `supply_exact` gives it), so a part pictured and
  exported is shaped once.  The export keeps its own build, never the memo's: the two are one
  solid but the memo's stands about the solid's origin, its surfaces drawn from there and its
  faces named apart, and an export's file never depends on what else the run asks.  A picture
  given the export's build is the picture drawn alone, byte for byte
  (`several_outputs_of_one_run_build_each_solid_once`).  A picture is fitted to what it draws, or to
  the objects `--zoom` names, everything else drawn still as far as it comes into it (#904 C12,
  `a_png_keeps_what_is_nearest_the_eye`).  `--output` writes SVG
  through `gcs_core::svg`, as `File ▸ Export SVG` does; it **chooses a `unit`** from the page width
  (`--width`) and every constant size follows.  The *camera* is never consulted.
  **`--png` draws what the workspace shows, headless** (#541, `gcs-cli/src/picture.rs`): the
  objects of `overview::shown_objects`, each the mesh the box cuts it to
  (`ApproximationPolicy::Mesh`) where its placement stands it, and the edges the box inks over it
  (`EvaluatedSolid::drawn`: its B-rep's own, sharp dark and tangent lighter, #668) with its
  silhouettes (`EvaluatedSolid::outline`, a drawing's view's own), from the box's eye (`eye_frame`; `home` is `view.ts`'s three-quarter view, and a
  named view is a sheet's, `drawing::named_view`).  A part file is its `preview`, so it draws that.  A
  **depth buffer** at two samples a pixel, never a painter's sort, each instance one colour by
  the order the document's objects come in (so a cutaway keeps it).  A swept object is drawn
  from its exact build where this kernel builds one (`brep::export::supply_exact_where`, the
  display's admission), as the workspace replaces its field's preview with it, and from its field
  only where that build is refused (#614: a field the mesher cannot close no longer leaves out a
  solid the export builds; `a_swept_object_is_pictured_from_its_exact_build`).  An object that
  does not evaluate is left out, said against the picture with its solid's name (a field
  mesher's refusal names it, `EvaluatedSolid::of_field`), and the run exits 1 with the picture
  written: a picture missing a part is never taken for the whole
  (`a_picture_missing_a_solid_fails_naming_it`).  An object with no material is no failure of the
  picture's (#1056): it is said against it, naming the statement that emptied it as an export of it
  does (`brep::export::empty_drawn`), the exit unchanged, and refuses the picture, in those words
  and not a section's, only where nothing else is drawn
  (`a_picture_of_an_empty_solid_says_what_emptied_it`).  **A check builds no solid, and `--build`
  builds them all** (#1056, `brep::export::all_built`): the objects as a picture evaluates them,
  and each static body they are made of read for its emptiness alone, since a cutter with no
  material leaves its part uncut and says nothing.  The empty ones are named with the statement
  that emptied each, and an object with no exact build with why; the exit is 1 where there is
  either (`building_every_body_names_the_empty_ones`).  **A region they are made of that holds no
  point is empty too** (#993, `brep::export::empty_pieces`: "its bounds have no point in common"),
  asked of those built as the common of their terms, not of a round's pieces: `--build` names it,
  and each file and picture of a body it is united with or cut from is said against
  (`empty_pieces_said`), the exit unchanged, since the body is built as though the statement were
  not there (`a_piece_that_holds_no_point_is_said`).  The check says in one note that it built
  none and that `--build` checks them (`report::none_built_text`; `notes` in `--json`), where the
  document has a solid, it solved, and nothing the run was asked built one
  (`a_check_that_builds_no_solid_says_so`) — asked of what is remembered alone, no round lowered
  to say it (#1875, `held_still::that_no_solid_was_built_is_said_without_lowering_a_round`).  An object drawn from its field or its facet
  term, not its exact build — a round its gate refuses, a shell whose cavity no construction
  builds — is in the picture and said against it as not built, in the core's words
  (`EvaluatedSolid::unbuilt`, `report::unbuilt_text`, solids.md; #762), the exit unchanged —
  said before the solid is drawn where its field is to be meshed for it
  (`Sketch::field_meshed_ahead`, #961), so a picture waiting on that refinement has said why
  first (`a_picture_of_a_refused_round_says_so_first_and_is_drawn_in_bounded_time`); a
  `--gltf` and a faceted `--stl` say the same of their files
  (`a_picture_of_a_solid_not_built_says_so`).  A sliver an object's exact build holds — a face
  thinner than the export's tolerance somewhere, an edge shorter (`brep::export::slivers_drawn`,
  generating.md, #836) — is said against the picture as its export says it against a file, the
  exit unchanged (`a_sliver_is_said_against_each_file_and_picture`).  The PNG writer is the CLI's (`png.rs`, fixed-code
  deflate); it computes no geometry, and `tests/cli.rs` reads its pictures back.
  **A `.svd` drawing's `--png` is its sheet** (#319, `gcs-cli/src/paper.rs`): the SVG the core
  writes of it, rasterised, never a second layout, so the picture and `--output` are one sheet.  It
  reads the elements the core's writer writes and refuses any other by name, so a new element in
  the writer is given to it in the same change (`the_librarys_sheets_are_pictured`).  It has
  `--size` and no other of a picture's words: a sheet lays out its own views
  (`a_drawings_sheet_is_a_png`).
  **`--section PLANE` cuts what a picture draws** (`EvaluatedSolid::section`, solids.md): a view's
  word through the world origin, its normal toward that view's eye (`front` takes away what is
  nearer a front view's eye), or a model plane by its path, both read by the core
  (`drawing::plane_named`), or `AXIS=LENGTH` square to a world axis, facing the picture's eye so
  what is nearer it is taken away (`drawing::plane_across`; `a_section_across_an_axis_faces_the_eye`,
  #657); `-PLANE` keeps the other side, `PLANE@LENGTH` moves it along its normal
  (`Basis::moved_along`; a bare number in the document's unit), and `PLANE±LENGTH` (or `+-`) is a
  slab, two cuts facing apart, each sample, edge and cut face kept where every cut but its own
  keeps it (`a_slab_keeps_a_thickness_either_side`); the text is checked as a command line (64)
  before any document is read.  Each sample of a triangle the cut takes away
  is left out (its height is linear across it, so the triangle is clipped exactly), each edge
  clipped by `Section::clip`, the cut face filled hatched in the picture's own pixels, winning a
  tie with a face lying in the plane, and its loops inked; the picture is fitted to what is kept.
  A plane that takes away everything fails the picture (1, nothing written), as a plane the
  document lacks does.  What a section takes away whole is drawn as if hidden, byte for byte
  (`a_section_takes_away_what_is_in_front_of_its_plane`).
  **Batch builds** (#1126). Each `solventc` process starts fresh. `compile` writes
  an editable `.svo`. `solve` writes a `.svs` only for a settled solution, including
  the compiled section, branch choices and serializable static parts. `build` and
  `--step-assembly` use a content-addressed directory. `--clean` bypasses automatic
  reads and writes. There is no persistent process. A missing cache is a cold build.
  The portable format (`gcs-core::object`) is fixed-width little-endian, for trusted
  builds. Check its version, compiler and kernel sources, and checksum before use.
  Explicit object inputs carry their own source snapshot. A cache hit also requires
  the effective source and ordered linked inputs, including exchange files, to match.
  **Component boundaries**. A compiled module's lowered syntax is independent of
  its caller. Link it with new spans, anonymous names and statement IDs. Resolve
  transitive imports again and leave preview geometry out of callers
  (`compiled_definitions_relocate_like_a_fresh_parse`). Match local constraints
  by incidence and owned and unbound columns. Reuse an isolated pose only for
  the same reduced system including held inputs, seeds and orientations. The
  assembly solves coupled variables and placement afresh after an edit
  (`reuse_local_structure_and_isolated_solution_but_solve_the_mate_again`).
  **Exact exports**. Reuse a validated round or chamfer only when its terms,
  measured inputs and the recipe, origin and inputs of the body it reads match.
  Persist static parts under the kernel's solved recipe
  identity, and where the store keeps exact parts each body built on the way too
  (`Incremental::body`, told as `Made::BodyReused`), with what each placed or
  reflected operand is of (`Incremental::identity`), so an edit builds the bodies it
  changes and those standing on them. A face family's march and the walls read of it are
  kept so too (`Incremental::kept`), by the digest of all its stepping reads
  (`family::stepping_key`): gate `held_still::another_run_reads_back_the_march_of_a_family`. Recheck the loaded boundary. Mirrored parts
  and continuous sweeps take their regular paths. Always write current names, colours and placements and
  verify STEP. `--progress` counts reused and rebuilt parts once per definition.
  **A run over a cache answers as the first did, and as a clean one** (#1980): an object file
  holds the model to the last bit and none of the solids its elaboration made, so nothing those
  are read by may tell less than the last bit, and where they were read is stored (`Sketch::read_at`,
  solids.md): `incremental.rs`'s `a_seated_rounded_part_is_one_file_on_every_run` and
  `a_round_along_a_round_is_one_answer_on_every_run`.
  `gcs-cli/tests/incremental.rs` compares fresh processes with clean outputs and
  exercises the standalone files. The slow tier includes the 13 rounded pads.
  **Published examples**. Build with the deployed WASM. Verify content hashes
  and use the opening solution only for the default solver. Keep the compiled
  checkpoint when a solve times out. Drawing overrides and changed dependencies
  invalidate the bound model. The browser's surface store takes precedence over
  published surfaces (`web/src/test/compiled.test.ts`).
  **A long run says what it is doing** (#320): the core tells whoever listens on its thread
  (`progress::listen`) when work begins and ends — the elaboration, the solve and the diagnosis,
  which the CLI wraps in `progress::during`, and inside them each solid built
  (`Sketch::exact_solid`) or evaluated (`Sketch::evaluated_solid`), each claim about solids
  judged, and each march along a declared parameter (`follow::followed`, #591), and every other
  stage the core runs (#851): the planes placed before the solve (`Work::place`), the parts
  checked (`Work::check`), the diagnosis read through the parts (`Work::parts`) with each part's
  rows ranked inside it by its definition (`Work::rank`), the definitions classified
  (`Work::classify`) and a load scenario read (`Work::scenario`), a statement's blocks over a
  solid's faces as the first is expanded, with what they run over and how many of those faces
  meet (`Work::expand`, #994: `` expanded `round(r: 1.5mm) whole` over 210 faces of `whole`, of
  which 318 pairs meet and 212 threes meet each other ``), all inside the CLI's whole run
  of the document (`Work::run`), whose own time is what no stage names, so none goes unsaid —
  timed by
  `clock::Instant` and worded by `progress::Work`; with nobody listening the work is not even
  named.  Work that knows how far it has got says so on its `Gauge` (`progress::gauge`, which sets
  the innermost open work's; shared by every copy, so a listener on another thread reads it, and
  no part of what the work is): a march says the instant it has reached, `still following t, now
  at 120deg of (0deg, 360deg), 3.1 s so far` (`tests/progress.rs`); a body's build the term it
  has reached, a round's region lowered and gated each (`cad::Walk::sets`, #994: `still building
  whole, now at term 120 of 530 of `whole`, 10 s so far`); the elaboration the statement whose
  blocks over faces it is expanding (`expanding `round(r: 1.5mm) whole` over 210 faces …`).
  That is where a large round's count is said unasked: on a terminal, an elaboration still going
  past 5 s says it on its line; the report says nothing of it, which is of the drawing and not of
  the run (#994).
  `solventc --progress` says
  each on stderr when it is done (the same work again, a solid at each pose of a sweep, the first
  time only), and work still going past 5 s is said again, then each time it doubles, so a slow
  boolean, or a long march, is told from a hang; on a terminal,
  unasked, the stages of a second or more are said (`--no-progress` silences it).  `--timings`
  lists every stage in the order run (`Timings::stages`), then the solids, claims and parts' rows
  by their own time after the report, each at its statement — a module's solid at the document's
  instance of it (`Program::document_stmt`) — so a run that spends its time anywhere says where
  (`tests/progress.rs`, `cli.rs`'s `a_run_says_its_stages_and_their_times`).
  **Every claim is answered**: the report says each claim over the drawing's geometry under its
  verdict — `claim theorem` (its margin after it where one is proved, `report::certified_text`,
  solver.md), `claim refuted`, `claim independent` — the one that holds as well as
  the one that does not (#904 B10, `a_claim_that_holds_is_said`), as one over values, over
  measurements or about solids is said either way.
  **`--no-check` judges no claim about solids**, a curve said to lie on a face (#1394) counted with
  them (`DiagnoseOptions::solid_claims` false, as the
  page's diagnosis leaves them to its worker): no solid is built for one, and where their
  verdicts would be the report says how many were left, in the core's words
  (`report::solid_claims_unjudged_texts`; `solidClaimsUnjudged` in `--json`), so a run that judged
  none is not read as one where each held.  The claims over values and the geometry's are judged
  still: they build nothing (`no_check_leaves_the_claims_about_solids_unjudged_and_says_so`).
  **`--no-diagnose` leaves the same ones and says the same** (#1852), once where both are given.
  The words hold whatever else the run builds: no solid is built *to judge a claim*, and a curve
  stated on a face, on a line of its own, is judged only by an output that would carry it
  (solids.md).  That nothing was built at all is the note's to say (#762, #1056; a `--png` says
  each it draws unbuilt, below) (`no_diagnose_says_what_it_leaves_unjudged`).
  **A claim over a set of faces is judged under `--no-check` where that builds nothing** (#1867).
  Whatever its condition asks, judging one reads the boundary of each solid it is of; but the
  elaboration reads that boundary to name the faces, at the pose the drawing solves to, and what it
  read is remembered.  So `program::faces_read` asks what is remembered, building nothing, before
  the run builds anything: read already, or over no face, the claim is judged; otherwise (a
  document taken compiled, a pose the solve moved since) it is left, and said as those about solids
  are (`report::face_claims_unjudged_text`; `faceClaimsUnjudged`, `solidClaimsUnjudged` counting
  what it did) (`a_claim_over_faces_is_judged_or_said_left_under_every_flag`).
  **No flag drops a claim in silence**: the claims over the geometry are the diagnosis's to judge,
  so `--no-diagnose` counts them, a statement once however many rows it is
  (`report::geometry_claims`, `geometryClaimsUnjudged`), and what needs no diagnosis — a claim
  over measurements, an equation of integrals, a scenario — is in its `--json` as in its text
  (`no_diagnose_drops_no_other_claim_in_silence`).
  **`--components` classifies each component against the boundary contract** (#452,
  `boundary::classify`, worded by `boundary::text`/`json`): read through its first instance at the
  solved pose (`SourceMap::instances`, each with its path and definition; `holds`/`chosen`, whose
  `fix` and whose `ccw`), its own unknowns ranked with its inputs held and at inputs moved from
  them (whole up to `NUMERIC_MAX` free columns, part by part past it, #1056), its roots searched
  from scattered starts, and what it reads of the world said.  Advisory:
  nothing is refused on its word, and the search is labelled the heuristic it is.
* **app** (`web/src/app/`): a 3D-workspace sketcher (see **The workspace** in [app.md](app.md)), the only front
  end.  The *view* is the canvas:
  `view.ts` holds the state and modules take that view as first argument (`paint`, `gesture`,
  `tools`, `dimension`, `edit`, `camera`); `underlay` is the picture traced over — **view state,
  never the document** (never saved, exported, solved or undone), handled by the ordinary select
  tool, with two rules: **the drawing outranks it**, and **only its frame is clickable, never its
  interior**.  It is not a `Primitive` and never joins `selected`, but the two selections are
  exclusive, so Delete is unambiguous.  Each direction is **one place**: `pickImage` clears
  `selected`, and `selected` is a *setter* that lets the picture go, so paste, a rubber band and the
  constraint list inherit the rule.  Pick precedence is stated once, in `gesture::whatIsAt`.
  `SketchView` keeps a one-line delegator for each verb the shell calls.  The *shell*: `shell.ts`,
  `words` (the Words menu and its palette: every word and command, **no toolbars**), `wordbox`
  (the word in hand, written as its statement), `commands` (what the constraint commands read
  off the selection), `dialogs`, `lists`, `dimbox` (a dimension's number), `program` over
  `editor` (knows nothing of Solvent), `ui`, `main.ts` (only wiring). `index.html` is structure and
  `app.css` the whole of the styling.  **A phone**: the Words button, the palette and the menu
  are the same at any width, the palette scrolling along its strip; under 720px the program is a drawer above the footer, opened folded
  (`program.ts::bindDrawer`), its head carrying Compile (`applyProgram`, what ⌘↵ does); a finger
  picks within `TOUCH_PICK_PX` (`SketchView::pickPx`, set per press by `pointerType`).
