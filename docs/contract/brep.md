# The Rust B-rep kernel

Part of the [contract](../../CLAUDE.md) the code is held to. The kernel is its own crate,
`cad-kernel` (`rust/cad-kernel/`), and **its contract is in the crate, a file a layer** (#1077):
[`rust/cad-kernel/contract/`](../../rust/cad-kernel/contract/README.md). Read the layer's file
when you touch `brep/`; where another file here says "brep.md", the rule is in one of these.

| file | covers |
|---|---|
| [geometry.md](../../rust/cad-kernel/contract/geometry.md) | curves and surfaces: their kinds, parameters, feet, enclosures, nets and fits, and their images under an affine map |
| [topology.md](../../rust/cad-kernel/contract/topology.md) | the B-rep itself: faces, edges and their uses, pcurves, seams and poles, tolerant topology, sewing, the solids built from profiles, and what is measured of them |
| [intersection.md](../../rust/cad-kernel/contract/intersection.md) | where surfaces, curves and points meet: closed forms, traces and marches, touches, certified roots, and a point read against a face |
| [booleans.md](../../rust/cad-kernel/contract/booleans.md) | the arrangement of two solids into a cell complex and the selection from it, flush faces, slivers, and a solid cut by a plane |
| [rounds.md](../../rust/cad-kernel/contract/rounds.md) | rounds and chamfers: the rolling ball, runs, corners, spills, a radius that varies |
| [offsets.md](../../rust/cad-kernel/contract/offsets.md) | a solid grown, shrunk, shelled or thickened, faces drafted, faces deleted |
| [meshing.md](../../rust/cad-kernel/contract/meshing.md) | the mesh of a B-rep, to a measured sag |
| [step-written.md](../../rust/cad-kernel/contract/step-written.md) | the file the kernel writes: what it states, its curves and pcurves, its tolerance |
| [step-read.md](../../rust/cad-kernel/contract/step-read.md) | the file the kernel reads: read correctly or refused by name, the corpus and its mutants |
| [kernel.md](../../rust/cad-kernel/contract/kernel.md) | what the crate is and how it is released, its modules, its errors, its work on threads, the recipe and solid graph it builds from, and its plan's rungs |

Each rule there is a heading that states it and names its gate test; what a case read before its
rule held is in [`history.md`](../../rust/cad-kernel/contract/history.md). Swept solids are
[generating.md](generating.md)'s.

What is left in this file is **the solver's use of the kernel**: the rules that need the model, a
Solvent document or the CLI to state. Each names its gate as the kernel's do; a plain name is a
test of `rust/gcs-core/tests`.

## This kernel is every export's default, and OCCT answers only as the oracle

**Gate:** no test of this suite; gcs-cli's, tests/brep_oracle.rs.

**This kernel is every export's default** (phase 5): OCCT answers only `--kernel occt` /
`--stl-backend occt` / `SOLVENT_KERNEL=occt` (the oracle, of static solids alone: swept cuts are this
kernel's, #699 F; refused in a build without OCCT), its STEP
checked by `step_check` against `Solid::of`. `gcs-cli tests/brep_oracle.rs` builds every corpus
recipe node both ways, OCCT handed the node and what it is built of and nothing else
(`alone`: it stops at the first node it does not build) (where OCCT is off the bar a closed form or OCCT's own declaration decides: a
whole revolution of lines and arcs is held to Pappus, `pappus`; a Boolean whose edges OCCT declares
far coarser than its operands' — two tori touching in the hypoid's tooth space — to that tolerance
times its area, ours rebuilt at tolerances ten times either way within 1e-9, `rebuilt`; a general
surface OCCT builds for an analytic one of ours must lie on ours within its declared face
tolerance); `tests/brep_census.rs` holds a census and `brep_body_debug`; `SOLVENT_BREP_DEBUG`
narrates, `SOLVENT_BREP_TIME` times slow Boolean steps (read by `solventc` and the FFI into the
kernel's `Context`, which the kernel reads in place of its environment). OCCT's volumes are read by
its Gauss–Kronrod rule at 1e-11 (`backend/occt.cpp`'s `volume`): its other adaptive rule,
`BRepGProp::VolumeProperties(shape, props, eps)`, is 5e-8 off a turned part's closed form at 1e-9 and
says it is within 1e-15 (7.6.3, #63), so it judges nothing here. And where OCCT's faces do not close, its pcurves leaving gaps at its
corners, its volume moves with the point the fluxes are taken about (`Session::volume_spread`): a
node off the bar by no more than that is judged by OCCT's solid measured closed, by `brep::props`
through the dump, against the same bar. A mirrored instance's solid is
`mirror_oracle.rs`'s, not the census's; a loft and a sweep along a path, which the recipe's OCCT
build refuses, are `loft_oracle.rs`'s, their sections stated to OCCT by the test (docs/lofts). OCCT's volume of a STEP it reads (~1e-5) is
no gate on our accuracy. Rung 1 is done: every corpus solid with a recipe agrees with OCCT (volume
1e-9, faces by kind) but for named refusals of self-touching designs (surfaces meeting under 1°,
pinches).

## Phase 1: OCCT's solid is read into the kernel, which writes and meshes it by its own

**Gate:** in the kernel's suite `brep::a_box_read_from_json_is_its_closed_form`,
`rational::a_surface_of_revolution_is_read_by_the_angle_it_is_turned`,
`rational::a_ball_handed_over_encloses_its_volume`,
`rational::a_surface_of_extrusion_is_read_as_its_section`.

**Phase 1 (OCCT's shape, our files):** `SOLVENT_WRITER=rust` reads OCCT's solid into `brep`
(`backend/dump.cpp` → `Session::brep_json` → `brep::json::read`; uses ordered by vertex and
parameters since OCCT's wire explorer misreads a closed edge) and writes STEP/STL by ours.
**Nothing is converted whose parameter the conversion changes**: a surface of revolution is handed
over as its meridian turned, one of extrusion as its section, and a conic in a face's parameters as
that conic, since a net or a spline made of one runs in a rational parameter, not the angle its edge
runs in. A pole's degenerate edge is read as the line it is in the face's parameters, which is what
the measures weigh there. `brep_oracle.rs` reads every body OCCT builds back so, to OCCT's volume.

## Phases 3-5: an admitted swept body is built by `brep::sweep` without OCCT, the same file native and wasm

**Gate:** `brep_export::a_sheet_ending_in_the_blank_is_carried_out_of_it`,
`brep_export::the_pinion_as_written_is_built_by_sectors`; in the kernel's suite
`planar::a_line_parallel_within_the_tolerance_sections_as_parallel`,
`brep::a_net_extended_is_its_own_polynomials_carried_on`.

**Phases 3–5 (the gear without OCCT):** `brep::sweep` builds an admitted swept body: blank from its
meridian region (`brep::planar`, `recipe::meridian`), cutters sectioned exactly (`brep::section`,
`planar::Chart`; revolutions about lines parallel within the recipe's `tol`, the sine between the
lines times the meridian's reach, as a solved line is; a stretch of a planar Boolean's piece is on
the other's boundary only if its middle and both its ends are, `planar.rs`), sheets traced and
fitted (`sweep::sheet`, `nurbs::interpolate_net`; a fitted edge still in the blank between its nodes
— a cutter's corner grazing it at stations where it is elsewhere a fan the rows stop before,
`contact_trace::charted` — is carried on past it by its own surface, `Net::extended`, only where
what that puts in the blank is within the fit's bar, else left as it is: an edge in the blank
divides nothing; `brep_export.rs`'s gear at 0.625), blank split (`boolean::split`), cells judged by
the field (`sweep::sector`; else `sector::whole`), sector patterned.
`brep::export::{exact,step,stl}` is shared by `solventc` and `app/export-worker.ts`
(`gcs_solid_exact`, and `gcs_solid_exact_note` for the sliver its solid holds,
`brep::export::slivers`, which the page says beside the file as `solventc` does, #836), so native
and wasm files are byte-identical: the core's trigonometry, `exp`, `ln`, `pow`, `hypot` are its own
(`fmath`, `x.dsin()` via `Det`; no platform libm). With OCCT and `--verify-step full` the CLI reads
our STEP back (`cad::read_back`). A face met twice is told apart by `cutter::OCCURRENCE`; a trace
ends off a sheet's patch (`Surface::off_patch`, a revolution's or an extrusion's of a curve too); a
revolution about the axis is kept by `pattern`'s turns; interpolations past `nurbs::BANDED` points
solve banded; a gross sheet falls back to chord length.

## Rung 3: the app reads a static solid, and a body a generating sweep cuts, as its exact B-rep

**Gate:** `renderer::a_view_draws_every_corner_and_only_the_silhouettes_of_a_round_face`.

**Rung 3 (the app reads the exact solid):** a static solid's `EvaluatedSolid` is the B-rep's
(`solid::Exact`, `Sketch::exact_solid`, cached against `solid::reads`; `from_brep`), built about its
own origin (`cad::recipe_about`, every point written through `recipe::Writer`), faces named by
document path (caps leading as the facet term's, so edges are named alike), meshed no coarser than
`BREP_RELATIVE_SAG` or 64 steps a turn, one polyhedral `Prim`. The facet term answers what the exact
path refuses (touching tori, empty solids); `SOLVENT_SOLIDS=facets` throughout. Silhouettes on
curved faces are traced on the surfaces (`EvaluatedSolid::silhouettes`), never the mesh's seams,
which zigzag.

## A body a generating sweep cuts is exact_solid's too, built as the export builds it

**Gate:** `object_builder::exact_solid_builds_a_generated_body_as_the_export_does`.

**A body a generating sweep cuts is `exact_solid`'s too** (#536): built as the export builds it
(`solid::exact::swept`) where the sketch builds its own solids; where a host builds them
(`FieldMeshing::Deferred`, `Supplied`) it is the host's build supplied, and until one is the refusal
names `brep::export::Builder` (`object_builder.rs`'s
`exact_solid_builds_a_generated_body_as_the_export_does`).

## The meter reads a static body by accuracy::Exact and a field taking splines as chords within CHORD_SLACK

**Gate:** `accuracy::a_static_spline_face_offset_reads_as_its_offset`.

The meter reads a static body by `accuracy::Exact` and a field taking splines as chords within
`CHORD_SLACK`.

## Phase 0: SOLVENT_ABI_TRACE logs native entry points, Boolean face pairs and smallest pieces

**Gate:** none yet.

Phase 0: `SOLVENT_ABI_TRACE=FILE` logs native entry points, Boolean face pairs (`backend/probe.hpp`,
`BOPDS_InterfFF`) and smallest pieces; `rust/gcs-cli/tools/abi_trace.py`.
