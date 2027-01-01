# Fields and field meshing

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `solid/field/`,
`delaunay/`, `crease.rs`, or the mesh worker. An issue number (#n) or a spec version ([0.n], see the
[language changelog](../solvent-changelog.md)) says where a rule came from.

**Continuous motion solids:** `removal := solid({ p | some t in (-30deg, 30deg): p in tool
at(under: generating) t })` ([0.199], [0.205]; through 0.198 `sweep(tool over t in (…), under:
generating)`)
is the union over the whole interval, not posed meshes; `at:` and intervals exclusive.
`MaterialField::read` promotes static DAGs when a sweep appears; caches
read the whole motion graph. The native recipe rejects sweeps; `EvaluatedSolid` meshes the field
(`from_surface`, `solid::FieldMesher`). Terminal and tests mesh in place (`FieldMeshing::Now`); a
host meshing fields elsewhere supplies them (`Deferred`, `Sketch::field_jobs`, `supply_field`).
**The page never does** (#671): an object is its exact B-rep, built as the STEP export builds it,
or it is unbuilt with the kernel's reason.  **An object refused for its rounds is drawn without
them** (#961), its other steps built exactly and never a field: `Builder::without_refused` builds a
copy of the drawing that leaves the refused rounds and chamfers out (`solid::without::refused`), the
worker sends it beside the refusal, and the page says both.  The object stays refused.  The part drawn
is held apart (`Sketch::draw_without`) and read by what draws and picks (`Sketch::drawn_solid`); a
measure, a claim or an export asks `evaluated_solid`, and is given the refusal
(`refused_look::a_part_without_its_refused_round_is_drawn_and_never_measured`,
`object-builds.test.ts`, "a part whose round is refused is drawn without it, …").  Where the rest does
not build either, the reason is given alone.  The page's sketch builds every object elsewhere
(`FieldMeshing::Supplied`, `Sketch::supply_objects`): `Sketch::object_jobs` names one job a binding
(`Sketch::job_of`: the placements of one build share it, and the sketch places each from it by its
evaluation, a closed instance's swept copy too, and a swept solid that only says another, followed
to the solid it is a build of (`Sketch::copied`, #668) — `Sketch::placing`), keyed by
`solid::field_key`; the same jobs of a drawing whoever builds its objects, since a worker names one
as the page that asks for it does.
A build supplied says whether it is current: what the solid reads is what the build read within a
solve's own tolerance (`solid::same_reads`, `NEAR`), so an object's last build, offered to the next
drawing, is filed under its new key where a solve settling the drawing again moved nothing it
reads, and asked of no worker.  `app/object-builds.ts` hands the jobs, swept first, to a pool of
`min(hardwareConcurrency − 1, 4)` workers (`app/build-work.ts` in `app/mesh-worker.ts`, a core each,
keeping its document between jobs and reading again only for a structural edit or other modules;
the number is measured in [build-performance.md](../build-performance.md)), each stepping `brep::export::Builder` to the end.  **The jobs are dealt ahead**, each to the worker
with the fewest in hand, up to `AHEAD` of them: a worker goes from one job to the next without the
page, whose thread a solve, a drawing or a timeline's march holds for seconds, and one left idle is
given the last job of the longest hand (`object-builds.test.ts`, "a worker has its next jobs in
hand, …", "a worker that dies loses the job it was at, …").  The build crosses as one buffer
(`Display::bytes`), the volume and each face's area measured of the exact solid in it, and is supplied
(`Sketch::supply_object`, `from_exact_surface`).  **An object a
host builds is never validated by the sketch that awaits it** (`Sketch::awaits_supply`): the host
validated it and says a refusal in its own words, and validating a sweep finds its roll
(`solid::roll::interval`), a march along its motion that held the page's thread for seconds an
object.  So `EvaluatedSolid::evaluate` takes its supply before `validate_at`, with the operands
walked unvalidated (`solid::operands_reached`, over `evaluation_operands`), and `solid::has_sweep`
answers false for it without validating it: it has no field here, its boundary is its build,
whatever approximation is asked.  Gate:
`roll_through.rs`'s `a_rolled_object_a_host_builds_is_drawn_from_its_build`.  Until then the
object is refused, on its way — `overview::unbuilt` leaves it out — and a build refused is unbuilt in
the export's words (`refuse_object`), never a field meshed in its place; an earlier drawing's build
is drawn stale (`EvaluatedSolid::stale`) till the new one arrives; a swept solid that is no object
is meshed by nothing.  `object-builds.test.ts` is the gate: no `FieldMesher` made, no object cut
on the page's thread.  Field fineness (`FieldMesher::with_fineness`, 0.25–4) is the core's alone.
**One builder serves every object** (#670): `brep::export::Builder` builds a static body as the
export builds it (`export::exact`, a stage, then its mesh) and a swept one by the generating
class's stages (admitted, blank, sheets, sector, cut, pattern), meshed at
`DISPLAY_SAG`/`DISPLAY_ANGULAR`; a body whose sweeps are built within their envelopes counts no
sheet, plan or cut.  A body built from swept material is built as `export::compose` builds it, to
any depth: each operand that holds sweeps by stages of its own to its B-rep (moved where a
placement stands it), then combined by the body rule and meshed — a compound of two shaped gears,
a gear made of a shaped blank (`a_body_of_swept_bodies_is_built_by_stages_as_the_export_composes_it`).  Its `Display` names each face as `solid::exact::named` does, carries what the
solid read, and the B-rep's edges read off the mesh — a polyline through its vertices a pair of
faces' stretch, the two faces, smooth where their own normals meet within `SMOOTH_EDGE` (a round's
tangent edge), sharp otherwise; a seam bounds nothing and is none (`solid::ExactEdge`).  A refusal
is the export's `ExportRefusal`, its stage and its words.  `tests/object_builder.rs`: every object
the export builds the builder builds — a static one with its face count and volume, a swept one,
admitted at the display's samples, to its volume within the export's gross bar (`GROSS` deep over
its surface) — and refuses what it refuses in its words: static documents here, the whole library
in the slow tier.

**Field meshing** ([docs/field-meshing.md](../field-meshing.md)): resumable Delaunay refinement
(`delaunay::refine::Progressive`, exact predicates, a `refine::Domain`), sharp edges protected by
weighted points, **set as close as the curve's bend asks** (`protect::Sizing::following`, #1933: no
chord between two farther than `facet_distance` off the curve, down to an eighth of `edge_size`; a
chord is a mesh edge, and the facets on it answer only to ten times that distance, so a grown boss's
foot was cut 0.05 mm short where the faces beside it were held to 0.005;
`refine::a_rims_chords_stand_no_farther_off_it_than_the_facets_do`; a volume mesh's stay
`edge_size` apart, its elements' mid-edge nodes being on the curve). A first pass on `MaterialField::tight_support`, `solid::crease` traces creases,
the final pass protects them. A crease is where the deciding operand changes (leaf,
`PlanarField::carrier` piece, sweep contact time; `OperandId::whole`); a point needs the field at
zero and both leaves active; `End` says why one ends. A crease runs on across a seam where a
followed leaf's next piece is tangent to the last: the piece the field names past it, or, where
two leaves' faces lie on one another and the field names the other's (a boss's base on its
plate's face, facing down), the followed leaf's own — else the seam is a corner coming one way and
a hand-off going the other, and the crease ran twice over the round and ended microns from its
start (`crease::trace`, #780 R1;
`composed_rounds::a_chamfer_spilled_onto_a_rounded_plate_has_one_closed_crease_over_the_seam`).
A tool sweeping has two kinds of contact no one face's carrier gives (#1401; a box turned about an
axis square to its ends has both). A piece the motion carries along itself (the box's end) reads
the same at every roll time: its contact time is where the whole tool touches the point, never what
a search over a level function ends at (`swept::level`; `swept::follow` stays where nothing is
lower). A surface an *edge* of the tool generates (the ring's outer wall) is the operand of the two
pieces that meet there, one falling and one rising through the contact (`OperandId::and`,
`MaterialField::generator`), its gradient their mix that is level in the roll, and it runs on past
the roll's end as a carrier runs on past its piece, reading there as the piece that holds the pose
alone (`swept::edge`). A sweep's point is on a crease only where both its surfaces shape the boundary
(`trace::shapes`): the last pose's side reads zero across the whole of the end it stands on. A
hand-off is taken where the crease is seen to run on along it, before a corner is looked for, and
what carries it on is asked for off both faces too, so a rim closes over the roll's end. Every edge
is then traced whole at any roll, twelve short of a turn and four rims past it
(`swept_slides::a_box_that_slides_along_its_own_ends_has_its_edges_whole`), and drawn, its volume the
exact one's (`swept_slides::a_box_turned_is_drawn_at_the_rolls_that_were_refused`; every roll in the
slow tier). Where such an edge touches, the least over the roll is a corner and not a parabola's, and
is read to the accuracy asked all the same (`swept::minimum_between`;
`swept_slides::the_field_where_an_edge_touches_is_read_to_its_accuracy`,
`roots::brent_is_not_stopped_on_the_side_of_a_corner` in the kernel's suite).
**Feature curves meet only at ends they share** (`crease::joined`, #961): two crossing or
overlapping between their ends have balls that meet however fine, and the body is not drawn. So a
crease is cut where another ends on it, where one passes through a corner others already share, and
where two cross (`crossings`: a wall's edge running on down a plate's side flush with it); a closed
one met twice is cut at both; one whose ends both lie on another cuts the half each is on; and a
trace's second side stops at the first's end where it comes round to it (`trace::looped`). What is
near a walk is its own path come back to only a step's length back along it or more, however short
its steps (`refused_look::a_crease_that_comes_to_nothing_is_not_walked_back`), and a hand-off's
point is asked as any step's is.
`crease::creases_crossing_between_their_ends_share_a_corner_there`,
`crease::a_closed_crease_met_twice_is_cut_at_both`; in the slow tier
`refused_look::a_refused_rounds_body_is_drawn_where_its_edges_cross`.
Crease reads only `crease::CreaseSource`.
Rays seed beside the centre, never on it. `MaterialField::reading`: value, gradient, `OperandId`,
crease flag. Terms compile once (`material/plan.rs`); support, bounds, enclosure are `Fold`s. Every
point query is `MaterialField::query(p, &mut Query)` (`Want::Sign | Reading`, `Source::Exact |
Cached(Resolution) | Warm {hints,local}`; shorthands `side`, `reading`); `SweptField::query` takes
box, floor table, cache, search, in order. Readings are branch and bound; crossings by safeguarded
Newton, memoised. A surface centre within the refinement's margin of a vertex is not inserted
(`Refiner::crowded`, #780 R1): a restricted facet's surface ball is empty, so such a centre is
off its facet's dual edge — four corners nearly on one circle and in its plane, two pairs of a
symmetric part's protecting balls, have an orthocentre rounding puts anywhere on the circle's
axis, its side with it — and inserted it was a vertex again, 10⁻¹⁵ off: the library rod at its
reading's size held three corners of an element there, and its drive could not be refined
(`hulls::the_librarys_rod_is_sized_by_its_sag`, the slow tier). A `construction` solid is never an object. `spiral_bevel` (`hypoid.sv`) is built
exactly, both members, as every object the page draws is. `solventc --stl-backend refine` skips admission, gated by field agreement; it needs no OCCT
(#904 A15): the features it protects are read off the static blank as the core's own kernel
builds it (`blank_features::KernelBlank`, over `brep::query::Located`: the edges two faces meet
along, each face by its trimmed parameters), by OCCT only where the build has it and it is asked
for by name, or traced from the field alone (`SOLVENT_FEATURES=field`)
(`kernel_blank::a_blanks_features_are_read_by_the_core_kernel`,
`cli::a_refined_mesh_is_written_without_occt`). Whether a sweep took a point of a sharp edge is asked
of the field a little way in between the edge's two faces, and near a corner no deeper than the
corner's other faces leave room for: out through a third face, the end of an edge no sweep touched
was read as taken, and its curve stopped short of the corner the others run to. An edge ends at its
vertices, not at its curve's own ends, which stand off them by what the drawing was solved to
(`kernel_blank::a_sharp_plates_features_end_at_its_corners`,
`cli::a_plate_with_an_arc_for_an_edge_is_refined`).

**A convex meridian's arc ending on the axis about a centre off it is bounded by its tangent there**
(`solid/field/profile.rs`'s `convex`, #721 G5): the convex construction bounds an arc's disk only
within its angular sector, and the axis is no wall, so at an ogive's tip nothing bounded the wedge
between the arc's radius there and the axis — the field read material behind the tip, which a sweep
carried through a rod's core. The arc's tangent at such an end, a supporting line of the convex
loop, bounds it: it moves no boundary, and the distance within stays exact (the tangent lies
outside the loop). Gate: `swept_apex::the_drawings_field_reads_behind_an_ogives_point_as_outside`.

**A drafted prism of any loop is read by its sections** (#607, #588; `solid/field/sections.rs`): a
convex loop of lines and whole circles is its profile's field moved, exactly (`draftable`); any
other loop of lines and arcs is read at a point as the signed distance to its section at the
point's depth — every side moved `|w| tan draft` into the material along its own normal, each corner
where its moved sides meet (`build::drafted`'s section), a line–line corner moving affinely —
divided by `√(1 + (tan·mitre)²)`, the most the field can change per unit length, so it stays
one-Lipschitz with the drafted sides its zero; its interval bound is its value at a box's middle
widened by the box's half-diagonal.  A section that loses a side within the prism's depths is
refused when read.  `planar_subtraction::the_field_reads_a_drafted_plus`; the exact kernel builds
the same sections, a corner where an arc meets a side at an angle along its conic, and the two are
held alike (`draft_corners`, #962).

**An operand built exactly is read by its own boundary** (#419; `document.rs`'s `built`,
`field/built.rs`): a body some of whose terms read its faces (the stratum's late ones: a round),
with neither a sweep nor a region only the field builds among what it reads (`solid::has_sweep`),
that `Sketch::exact_solid` builds with every face a plane, cylinder, cone, sphere or torus, is one
leaf of another solid's field (`BuiltField`, `SpatialField`'s `Built`), none of its terms read:
the signed distance from its B-rep (`BodyFaces::of` the whole body, `signed_distance`) — a face's
foot on the face, signed by its side, else an edge's nearest point, outside a convex edge and
inside a concave one (a ball in the material cannot touch a convex edge), by `Located::solid_place`
where the edge is no corner or the point is at its end; edges no nearer than their faces' feet are
not asked — one-Lipschitz, so a box's enclosure is its centre's value within the half-diagonal and
the boundary's tolerance; its support the faces' boxes (`BodyFaces::reach`); its pieces its faces,
each carried by its surface's side, so a crease is found as a region's terms' are. Never the solid
read itself, nor a sweep's source the walk meets (a sweep reads it box by box over the roll); a
placed copy is transformed as any leaf; anything else, or a body the kernel refuses, is composed
of its terms as before. Remembered in `Caches::built` against `solid::reads`. Composed, a rounded
operand reads a sheet of nothing where the round's cut lies on the face it rounds, which a spilled
chamfer's flat crosses, ending one feature curve on another (`tests/composed_rounds.rs`).

**A loft is one such leaf** (#243; `document.rs`'s `boundary_field`): a face family, like a body a
file gives, has no terms, so its material is the signed distance from the shell it is built as, and
a region, a grown solid or a motion's sweep over it reads that. Where every wall is a plane,
cylinder, cone, sphere or torus — a loft between straight-sided sections, a pyramid, an elbow — the
feet are closed forms, as above; where one is a sheet, a twisted loft's, the distance is the kernel's
`Distances`, proved to within the boundary's tolerances over the sheets' enclosures
([intersection.md](../../rust/cad-kernel/contract/intersection.md)), never one foot a walk found and
never read off a faceting. A wall no distance is proved from is refused by its surface's kind. A
rounded operand whose terms the field composes (the paragraph before) keeps its terms unless its
feet are closed forms
(`tests/face_family.rs`: `a_lofts_material_is_the_distance_from_its_walls`,
`a_loft_carried_by_a_turn_sweeps_what_its_prism_does`,
`a_twisted_lofts_material_is_the_distance_from_its_walls`,
`a_twisted_loft_carried_by_a_turn_sweeps_where_it_goes`,
`every_loft_drawn_is_read_as_a_field`).

**A volume, for analysis** (#510 P6): `refine::volume` and `Progressive::with_cells` fill the
surface's inside after it is done (`Stage::Filling`); the rules are
[analysis.md](analysis.md)'s. The surface stage is unchanged by them, except that a filling
refinement takes its last build's surface, never an earlier one.

**A distance's readings clear a crossing's bracket** (#510; `Readings::Distance`,
`Domain::slack`): a domain whose readings are `Agreeing` and its value a distance from the
boundary (one-Lipschitz, reading over the distance by no more than its `slack` there) says so,
and Newton's crossing closes the bracket at every reading by the reading's size less the slack —
no point nearer it than that is across the boundary — and where Newton's step would leave the
bracket reads next at its near end, as far as the boundary is known not to be: on a body's
boundary two or three readings a crossing where the bracket alone took a dozen, an orthocentre's
nearest wall often another than the one its dual edge crosses. Any other domain is read as
before (`a_distances_readings_clear_a_crossings_bracket`).

**A stretch of roll is dropped only where the tool cannot reach the point over it** (#585;
`field/chord.rs`, `RollSearch`). Over a stretch the point's path stays within an eighth of its
acceleration (`Family::inverse_point_acceleration_bound`) by the width squared of the chord between
its ends, and `SpatialField::along` says what the tool's field is nowhere below over a segment, so
beside a contact the tool slides along a stretch settles by its width squared, where by the speed
alone it settles by its width. Each basin is still searched first, for a reading to prune by; what
is open after that is split until it is proven, or a pass is found that no basin's search did: to
a hundred-thousandth of the tool's diagonal (`PROVEN`), a contact held by the tool sliding along
itself being flat over its whole length and costing the root of the depth asked. It
was left at the basins, a sixty-fourth of the roll each and one search a run of them: a corner
crossing the point between two readings was missed, and the field read material, by up to 0.6 mm,
where the star of #585 had cut, at 8 points in 10,000 of its wheel.
- **Proven**: a tool whose every leaf reads a segment as such (`SpatialField::chorded`) — a prism
  or a turning of lines and arcs, any loop, drafted or not (a side of a section moves along its
  own normal and an arc about its own centre, `Sections::along`; past an end, the end's), and their
  Booleans — under a motion of constant twists (a turn, a slide, a screw), alone or one seen from
  another.
- **Not proven**: a conic's arc, a region's or a built body's faces, and a paced motion (a cam's) or
  a path, whose acceleration no bound reads. Only the speed bounds these, and proving them by it
  cost `cam_plate.sv` three times its mesh; they are left at the basins' searches, and a brief
  second pass within a run of basins may still be missed.
  A tool that is itself a sweep is read by its ends too, so the outer roll of a sweep of a sweep is
  not proven; the inner one is, wherever its own tool is.
- **What reads it**: the field's meshes (`--stl-backend mesh` and `refine`, a picture of a part not
  built), the accuracy meter, and a lowering's gate, which can only refuse by it. Admission reads
  the uncut blank, with no roll to miss, but for a ball's tube put on it, read as the ball's sweep: a
  pass missed there would hide the tube from a sweep admitted beside it. None was provoked: over
  half a million points from 0.1 to 1e-4 of the radius inside the skin of tubes on helices of up to
  200 turns and splines of up to 200 legs, neighbouring passes nearly touching, all read material.
`swept_dips.rs`: the points found by hand, a count that shares no code with the field, and every
range against the readings it is of.

**A sweep's tool may be a sweep** (#1548, [0.378]; `swept_twice.rs`): `MaterialField::tool` makes the
tool of a `SweptField` a `SpatialField` in which each sweep is one leaf (`Node::Swept`), its own
tool's leaves numbered as its, so a body with sweeps among its terms is a tool as well. `SWEEPS`
deep (3) at most, since each level is a search of the one within at every reading; deeper is refused
by name.
- **Over a box the inner sweep is enclosed, never sampled**: `SpatialField::bounds_within` runs the
  interval search over the whole inner roll, to the box's width or a quarter of what the outer is
  asked, and what it says when it stops early is an enclosure still
  (`a_box_is_enclosed_through_both_sweeps`, at budgets of 8, 64 and 512).
- **A reading names a contact time a sweep** (`OperandId::time`, the outermost, and `inner`).  A sweep
  hands its tool an operand less its own time (`within`) and puts its time on the answer (`swept`);
  a crease traced keeps both (`at_contact`).  An edge that generates a surface is one sweep's own,
  the innermost that has it (`deep`).  Without them the rims of a cleared pocket are not found.
- The inner sweep keeps no floor table (`cube_of`): a cube is sixty-four searches of it, and a
  mesher's distance field asks each point once.
- **An inner sweep is asked its value alone** (`RollSearch::tool`), not when it is least nor what
  ties it: a stretch the tool stays level along is settled by its chord as it is met, where a search
  narrowed a level value to a hundred-millionth of its bracket.  A nested value is within its accuracy
  and the point's alone, and a sweep that is no other's tool reads as it did, bit for bit
  (`a_tools_search_moves_no_lone_sweep`).
- It is costly still: the pocket, 40 by 20, is drawn in 9 s and an arm's reach in two minutes, where
  one sweep takes a second.
- **The exact kernel builds a sweep of a sweep** ([0.390], `cad::tool_chain`): its recipe is the outer's node
  over the inner's over the tool's, each built by the kernel's door as the next one's tool, so the
  page draws it and a body it cuts, and a STEP file holds them
  (`a_sweep_of_a_sweep_is_built_to_its_closed_form`, `an_arms_reach_is_built_exactly`). **A body with
  a sweep among its terms is no such tool yet**: it is refused by name wherever it is met
  (`cad::swept_twice`), and a picture, an STL, a volume and a claim of its sweep are `solventc`'s,
  off the field.
- **A number resting on a search not proven says so**: `solid::unproven_sweep` finds the sweep whose
  roll is left at its basins' searches (a tool that is a sweep, a region, a paced motion: above), and
  `--where`'s note of a volume read off a mesh names it (`report::off_a_mesh_text`,
  `a_volume_off_a_search_not_proven_says_so`).

**Meshing speed (2026-09-25):** sweeps read from adaptive distance fields (`solid/field/adf.rs`,
`SweptField::cached`, `Source::Cached`): an octree per sweep and `Resolution`, exact corners,
trilinear between, split while wider than a facet or its centre, or the centre of a face the
surface may cross, reads off by over a tenth of the facet distance (the centre alone passed cells
0.17 off beside others split, #961:
`refused_look::a_round_read_from_its_distance_field_is_near_it_all_round`). The surface may cross
no cell and no face with every corner farther from it, one way, than half its diagonal, nor one
whose corners and cell's centre are all past 0.56 of its side; such a cell is not split and such a
face not asked, for each exact reading is a search (#1731). Readings, never claims;
creases and admission read exactly. Sweep readings are one `RollSearch` (`swept.rs`) under a `Goal`;
clones share `SweepCaches`; keys and locks in `field/memo.rs` (immutable). Root finders are
`crate::roots`. A body's cuts are one union (`document.rs`, `Spread` lower bounds);
`MaterialField::symmetries` / `crease::creases_under` trace each crease once.  What is near a point
of a trace — the crease it walks onto (`graph::meets`), a seed already on one, an image already
there — is asked of the segments a grid lists in the point's cell (`graph::Segments`: each segment
in every cell its box, grown by half a step, touches; kept beside the creases as each is traced and
split), never of every segment traced (#996: asked at every step of every trace, that was quadratic
in the creases' length: 88% of the samples of a rounded casting's half-hour field mesh); the choice
is the one reading every segment makes.  **A trace that walks back onto its own path ends there**
(`End::Looped`, #996): handed on to a crease that runs round a loop its start is not on, it never
came back within a step and a half of its start, and went round again until its 200,000 points ran
out — over half an hour of exact readings on a casting whose round was refused, where it now ends
after one lap (the path's segments in a `graph::Segments` of its own, the last few steps left out).
**A body's faces are read by their boxes** (#996): which of a group of faces has the nearest patch
(`BodyFaces::nearest_patch`) and which edge is nearest (`nearest_edge`, and a face's own edges in
`patch_distance`) read only the faces and edges whose boxes (`Located::face_gap`, `edge_gap`, less
the boundary's tolerance) come within the best so far, nearest box first, and choose what reading
every one in order chooses — the least, the first among equals; a field over a body's faces asks it
at every step of every query, and a traced edge is a search to invert
(`refused_look::the_nearest_face_and_edge_read_by_their_boxes_are_the_scans`, each read from no warm
start: a search starts from the last foot its thread found on that surface, so two reads of one
patch agree to the bit only from the same start).  Measure with instructions retired (`/usr/bin/time
-l`); Spotlight on a fresh target doubles wall-clock noise.

**A static field that searches is read as a sweep is** (#961): a region whose terms are read by a
nearest-point search rather than in closed form (`RegionField::searched`: a `Measure::Signed` —
a distance from a body's faces or a set of them, a hull, a carried section; a round over a body's
faces the kernel refused, read point by point; `BuiltField::searched`: an exact boundary with a
fitted wall, #243) makes every static operand holding it
(`SpatialField`'s `searched`, from its leaves) read from an adaptive distance field when the query
is a mesher's (`Source::Cached`; `SpatialField::cached`, through `MaterialField::sign` and
`below`): one octree per field and `Resolution`, kept with the field so clones share it, its root
sixteen of the coarsest wide, each corner the field's exact value held within two roots of zero
(a gate's `1e30` interpolates to nothing, and a corner past its cell's reach settles the cell
either way); a reading names no operand, as a sweep's cached one does.  A corner searches only for
what can decide it (`SpatialField::within`: the value between two numbers, and on its side of them
past either): a Boolean's second operand is asked no further than the first leaves open, a region's
terms no further than the first past it, those in closed form first — so a round cut from a body is
searched for only where it may be nearer than the body's own boundary, not over the whole of it (a
plate's hole-mouth round the kernel refuses is pictured in about 42 s natively, where it took two and
a half minutes; `region_signs::a_mesher_searches_for_a_cut_only_near_it`,
`region_signs::a_field_read_between_two_numbers_is_its_value_there`).  So the searches a
surface costs follow the octree the facets need — cells a facet wide over a smooth stretch, the
finest, twice the facet distance, only along a crease — not the refinement's every value, sign
and difference gradient: a picture of a post whose rim round the kernel refuses took about a
minute and is drawn in about 6 s (`refused_look::a_mesher_reads_a_round_that_searches_from_its_distance_field`,
`cli::a_picture_of_a_refused_round_says_so_first_and_is_drawn_in_bounded_time`, and in the slow tier
`a_picture_of_a_round_the_kernel_refuses_says_so_first_and_is_drawn_in_bounded_time`).  A field read in
closed form is read exactly whatever is asked, bit for bit, and creases, admission and every
query that is not a mesher's read exactly.  `FieldMesher::finish` steps 256 facets at a time,
saying how far it has got on the gauge of the work it is inside (`progress::gauge`: `meshing its
material field, final pass, 1890 points`); the step's size changes nothing refined.

**Removed tracks (2026-09-25/26):** the certified swept boundary (`solid/swept_boundary`), the
Manifold arrangement (`--stl-backend manifold`, `solid::sweep_candidates`), CGAL Mesh_3, the Ju et
al. experiment, and the candidate construction (contact covers, meridian charts,
`envelope::edge_contact`, `solid::tool_faces`, `rust/examples/swept_boundary/`). Git history keeps
them; do not revive them without a new plan.
`solid::MaterialField` composes static and swept operands; its evaluator keeps every sweep query's
domain, witness, enclosure and status. Budgets apply per sweep query; exhausted operands are never
omitted; memo includes the input box; indexed clones share a capped pose cache; cached visits
repeat no evidence. An interval containing zero stays unresolved.
`MaterialField::support_bounds` is a conservative box or explicit unknown. **A prism's is its
profile's own** ([0.194]): `ExtrudedField::support_bounds` takes the disk about its plane's origin
in common with the profile's box carried by its frame (`PlanarField::box_bound`: a convex loop's
`hull`, a loop's edges' boxes, recorded where `profile::convex` builds it beside its bounding
disk and where `from_loop` builds any other loop's), wherever every section is within the profile (no draft, or one leaning in) — a plug drawn
in a placed instance's plane 140mm from its origin was sized to that disk, and the mesher's facets
with it, and found no boundary (`tests/grown.rs::a_prism_far_from_its_planes_origin_has_its_own_box`).
**A profile's side reads no distance it need not** (`Profile::side`, the ray's parity and then only
the edges within the level): an extruded field's side is its profile's at the point's section, a
revolved field's its meridian profile's at the point's radius and height (`RevolvedField::side`) —
the swept admission's blank membership read a turned blank's whole distance at every sample —
and each says what comparing the value says
(`swept_speed::a_fields_side_of_a_level_is_what_its_value_says`, a pierced sphere and the hypoid
pinion's blank among them). **A conic wall's distance over a box is bounded by its pieces' control
triangles, nearest first** (`profile::Wall::conic`): the arc within each piece's triangle, the
triangle within the piece's bulge of the arc, so a piece's gap is off by its bulge at most, which
falls with the square of its size; the pieces halved once into a tree (`Conic`), past it as reached,
read till the nearest left bulges no more than an eighth of the box or the rounding's slack. Read by
discs about the triangles, whose gaps fall only as their size, a point's box halved a band of pieces
to the deepest — the hypoid pinion's field agreement read 1 400 pieces a call, 320 million in all,
where it reads one or two (`swept_speed::a_turned_conics_field_holds_its_values_over_any_box`: every
box's enclosure holds its sampled values, and a point's is within 10⁻⁸ mm).
`MaterialEvaluator::boundary` needs that support, complete cells, strict corner signs and two-sided
distance evidence for `FieldBoundary`. `BoundaryOptions::domain` takes a caller's box instead, but
it **is** an arbitrary crop: its signs prove nothing beyond it, and closure is the caller's
judgement. Never substitute a crop, residual magnitude or same-sign corners for coverage.
Ambiguous vertices, missing mesh evidence, work limits and failed topology refuse extraction (see
`docs/field-boundary-extraction.md`). Keep the extractor as a measured baseline; evaluate
`docs/implicit-meshing-methods.md` before extending uniform refinement.
