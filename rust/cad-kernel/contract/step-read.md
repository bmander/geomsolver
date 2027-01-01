# STEP read

Part of [the kernel's contract](README.md): the file the kernel reads: read correctly or refused by
name, the corpus and its mutants. Read it when you touch `step_read`, `step_file`. Each rule is a
heading that states it; its **Gate** names the tests that hold it, by module and name — in this
crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## A STEP file is read correctly or refused naming the entity at fault, never read wrong

**Gate:** `step_read::what_is_not_read_is_refused_naming_the_entity`,
`step_read::every_solid_the_kernel_writes_reads_back_to_itself`.

`step_read::read(text)` gives the manifold solids a STEP file holds, each a `Brep` with the file's
entity for every face, edge and vertex (`Given`), or a `Refusal {why, entity, msg}` naming the
entity at fault: **read correctly or refused, never read wrong.** `step_read::reading` gives the
solids and what the file holds beside them. OCCT is the oracle in tests only.

## Every file the kernel writes reads back to the same solid

**Gate:** `step_read::every_solid_the_kernel_writes_reads_back_to_itself`; in the solver's suite
`step_roundtrip::the_sample_reads_back`,
`step_roundtrip::the_sample_reads_back_at_export_tolerances`,
`step_roundtrip::a_nets_collapsed_side_reads_back`.

**Every file the kernel writes reads back to the same solid**, stated as one property
(`step_roundtrip::same`): every written face, edge and vertex read once from its own entity, of its
kind and sense, each edge between its written vertices; nothing laid but a pole's degenerate edge
where the surface its face is written on has that pole (a net's collapsed row, a cone's apex, a
sphere's pole), one at the point of each the built solid holds there — a degenerate edge bounds
nothing and has no length, so one the built solid keeps where its face is written on a surface with
no pole there (a loft's side collapsed to a point, written as the plane triangle it is) is set aside
on both sides, with the vertices only it ends at; each face's area and flux, the volume and the area
within what the writer's own fits allow (`Bars`: rounding where a curve is written as itself, twice
the fit times its length for a traced or fitted curve, a fitted surface's share, and 1e-6 of the
area on a surface with no closed form, whose area rule is not exact where its flux's is); the solid
read, written again, passing `step_check::verify` and reading to itself; and no edge read looser
than the file states. A `Brep` of several lumps or with a void is written as the solids it is
(below) and its solids read are joined back into one (`step_roundtrip::joined`). Over the library's
exact solids (`census`, a tool): all 496 the same, no edge read looser than its file states, none
refused and none a panic. Gates: `step_roundtrip::the_sample_reads_back` (a sample taking every
writer path a solid that reads back takes, `PATHS`, at 1e-7),
`the_sample_reads_back_at_export_tolerances`, `a_nets_collapsed_side_reads_back` (`pyramid`); a
solid that does not read back is an ignored test named for its defect, and there is none.

`same` reads a pole as the reader does, where the collapsing parameter sweeps no more than the
file's uncertainty or the vertex's tolerance (a tolerant vertex a hair off a sphere's pole or 1e-5
off a net's collapsed row is that pole).

## A STEP file's syntax is read as Part 21 means it, whatever the cores

**Gate:** `step_file::syntax_as_writers_write_it`, `step_file::answer_independent_of_runs`,
`step_file::errors_say_where`, `step_file::line_ends_of_every_kind`.

**A STEP file's syntax is read as Part 21 means it, whatever the cores** (`step_file`). What writers
write is read: a byte-order mark, comments wherever a token may stand, every kind of line end,
entities several to a line or one over many, strings holding a statement's punctuation, every form
of real that has one meaning, typed parameters and user keywords, and the header (`Header`, with its
schemas' names). The data section is cut into runs at `;`…`#` and each run must parse exactly to its
end, so a cut inside a string or a comment cannot pass unseen; where any run fails the section is
parsed again from its start on one core, and that answer, entities or error, is the answer. Every
error names the instance it is in where there is one, and the line and byte where it stopped. What
is not read (a SCOPE, a second DATA section, edition 3's sections) is said to be unsupported, not
malformed.

## The STEP parser follows no structure past its bounds: a list nested deeper than 64 is refused as malformed

**Gate:** `step_mutants::syntax_never_panics`, `step_file::no_panic_under_fuzz`.

**The parser follows no structure past its bounds**: a list nested deeper than `step_file::DEPTH`
(64) is refused as malformed — following it would overflow the stack, an abort no `catch_unwind`
reaches and which stops wasm — so any bytes the reader is given return, a refusal or solids. Gates:
`step_file::syntax_as_writers_write_it`, `line_ends_of_every_kind`,
`reals_as_the_grammar_writes_them`, `strings_decode_as_names`, `errors_say_where`,
`answer_independent_of_runs`, `no_panic_under_fuzz`; `step_mutants::syntax_never_panics` (a written
file truncated at every 97th byte, 300 seeded single-byte substitutions, its lines shuffled, a list
nested 100,000 deep, each within 5 s).

## A file's schema, units and uncertainty are read, never assumed

**Gate:** `step_file::header_and_schema`, `step_file::units_by_conversion_factor`,
`step_file::units_unresolved_refused`, `step_read::a_files_unit_of_length_scales_what_it_reads`.

**A file's schema, units and uncertainty are read, never assumed** (`step_read::context`). A file is
read under AP203, AP214 or AP242, named by its FILE_SCHEMA; any other schema is refused naming it,
because an entity means what its schema says. A unit of length or plane angle is an SI unit under
any prefix, or a conversion-based unit followed through its factors down to SI, never read by its
name; a unit that cannot be resolved is refused naming the unit. Every length read is in millimetres
and every angle in radians. The uncertainty is the context's stated distance accuracy, in the unit
its own measure names, absent where the file states none: it is reported (`Context::uncertainty`),
and no check is widened by it. Gates: `step_file::header_and_schema`, `units_by_conversion_factor`,
`units_unresolved_refused`, `step_read::a_files_unit_of_length_scales_what_it_reads`.

## A solid stands in its product's space, and a placed solid is the solid moved

**Gate:** `step_file::a_mapped_solid_is_moved`, `step_file::product_structure_refused`,
`step_file::a_placement_item_places_nothing`, `step_file::solids_found_with_names`.

**A solid stands in its product's space, and a placed solid is the solid moved.** A solid — a
MANIFOLD_SOLID_BREP or BREP_WITH_VOIDS — is an item of a representation its product's shape
definition reaches, and its name is that product's. A representation relationship without a
transformation shares that space. A mapped item among a representation's items places its map's
representation by the rigid motion taking the map's origin onto its target; a relationship with an
item-defined transformation places its first representation in its second. Each axis is read in its
own representation's units, so a part in inches mapped into a product in millimetres is placed, not
scaled. The solid is read in its own context and moved exactly (`Brep::moved`). An axis placement
that is merely an item places nothing (a datum, or the part's frame), and a mapped item in a
draughting model presents the shape and places nothing. Product structure is refused `Unsupported`
naming its entity — a usage occurrence, the same representation placed twice, solids in two
products' shapes, a transformation that is not two axis placements (one that could scale or mirror):
`read` gives the solids of one product, and `assembly` a product structure's (below). Gates: `step_file::solids_found_with_names`,
`a_placement_item_places_nothing`, `a_mapped_solid_is_moved`, `a_mapped_solid_reads_moved`,
`product_structure_refused`.

## An assembly is read as each part once and every place its product structure stands one

**Gate:** `step_structure::a_written_assembly_reads_back_where_it_stands`,
`step_structure::another_kernels_assembly_reads_where_it_is_placed`,
`step_structure::a_structure_that_does_not_say_where_a_solid_stands_is_refused`,
`step_structure::an_axis_is_read_in_the_shape_that_holds_it`,
`step_structure::a_component_in_its_assemblys_space_stands_once`,
`step_structure::a_component_is_told_by_its_uses`,
`step_structure::no_component_is_dropped_unsaid`,
`step_structure::a_shape_mapped_twice_stands_twice`; in the solver's suite
`step_assembly::an_assembly_written_reads_back_whole`.

**An assembly is read as each part once and every place its product structure stands one**
(`step_read::assembly`, `context::structure`, #1056). Each `NEXT_ASSEMBLY_USAGE_OCCURRENCE` is a use
of one product in another, placed by the relationship its `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`
names, between the used product's shape (as a rule its `rep_1`) and the using one's, whichever way
it is written; each of the two axes is read in the shape that holds it as an item, for taken in the
other order they stand the part at the inverse place; and a relationship of no transformation
stands the part where its assembly is, once; the uses are followed down
from the one root, and a solid stands wherever they carry it, so a part used a hundred times is read
once and stands a hundred times. A component is called by its occurrence's name after those it is
within, or its product's where that is empty or only a place in its writer's tree (Open CASCADE's
`=>[0:1:1:2]` of one nobody named); those uses are given one by one too (`Component::uses`), each by its
entity, which is what tells two of one name apart. A file of no usage is its one product's solids, where
`read` stands them, and as often as its shape does (a representation mapped twice, which `read`
refuses). **No component is dropped unsaid** (#1610): one whose product's shape holds something and
no solid (a sheet, a wireframe) is said beside the solids by its usage (`Beside`), and one whose
product has no shape in the file is refused. Within a product a solid is placed as `read` places it (the one walk,
`context::Walk`). Refused naming the entity: a usage nothing places, or two things place apart; a
placement between shapes that are not those two products', or by axes the two do not hold one
each; a usage of
another kind (a specified higher one moves a component within one use of its assembly; a quantity says no
places); solids of
two products nothing uses together; a solid that stands nowhere. `read` refuses an assembly still: a
body a document uses is one product's.

## What a file holds beside its solids is said, not refused and not hidden

**Gate:** `step_file::beside_the_solid_is_said`, `step_file::what_is_no_solid_refused`.

**What a file holds beside its solids is said, not refused and not hidden** (`step_read::reading`,
`Beside`): surface models, wireframes, sets of curves, tessellated bodies, construction geometry and
annotation, each by its entity. `read` is its solids. A file holding no solid is refused saying what
it holds. Gates: `step_file::beside_the_solid_is_said`, `what_is_no_solid_refused`.

## A file's curve or surface is read as the kernel holds the same points, exactly, nothing refitted

**Gate:** `step_kinds::a_b_spline_reads_whatever_says_its_knots`,
`step_kinds::a_curve_wrapped_is_the_curve_it_wraps`,
`step_kinds::a_surface_wrapped_is_the_surface_it_is`,
`step_kinds::an_offset_of_an_elementary_surface_is_one_of_its_kind`.

**A file's curve or surface is read as the kernel holds the same points, exactly, nothing refitted**
(`step_read::geometry`). A B-spline's knots are its written ones or those its kind implies (uniform,
quasi-uniform, piecewise Bézier); knots not clamped are clamped over the domain by insertion, and
`closed_curve`/`u_closed` are not believed. A parabola's arc is the quadratic Bézier over its own
parameter and a hyperbola's rational quadratics, each bounded by its edge's vertices or its trims. A
trimmed curve is its basis, a one-segment composite or an identity replica its parent. An offset of
a plane, cylinder, cone, sphere or torus is the surface of that kind, a spline sheet's is
`Surface::Offset`. An extrusion's curve is carried into the plane square to its direction (an affine
image: the same points). A cone written with a negative radius is the cone its formula gives, its
origin at the apex (against the standard's `radius >= 0`, read because the formula's points and
normal are unambiguous for any radius). A placement's reference direction left unset is the
standard's (`first_proj_axis`: `[1, 0, 0]`, or `[0, 1, 0]` about an axis along `±x`). Refused naming
the entity: what has no exact form here (an offset curve, a composite of several segments, a moved
replica, a self-intersecting offset, a line of no length, a conic or line whose two halves sweep the
same points facing opposite ways where nothing says which), and any kind not listed. Gates:
`step_kinds::a_b_spline_reads_whatever_says_its_knots`, `a_curve_wrapped_is_the_curve_it_wraps`,
`a_surface_wrapped_is_the_surface_it_is`, `an_offset_of_an_elementary_surface_is_one_of_its_kind`,
`a_conic_without_end_is_read_as_its_arc`, `a_degenerate_torus_is_its_spindle_torus`,
`a_placement_without_a_reference_direction_takes_the_standards`.

## A revolution whose form waits on its faces is seated on them: where its seam stands, which half is turned

**Gate:** `step_kinds::a_curve_turned_off_its_axis_plane_is_seated_where_no_face_crosses`,
`step_kinds::a_line_turned_off_its_axis_plane_sweeps_its_hyperboloid`.

**A form that waits on its faces is seated on them** (`geometry::Seat`, `Sheet::seated`, called once
from `topology::solid`). A curve turned off its axis's plane, or a line turned skew to its axis, is
the exact rational net of its revolution; the net has no period, so its turn starts at the file's
own seam where a face's seam runs along it, and otherwise runs only over the angles its faces take,
a quarter of the widest gap past each end (CADGenBench 249 read an edge 217 mm off its face where a
face crossed the file's `u = 0`). A line meeting its axis is the revolution of the half its faces
lie on, refused where they lie on both; an open conic in its axis's plane is the revolution of its
arc bounded by its faces. Gates:
`step_kinds::a_curve_turned_off_its_axis_plane_is_seated_where_no_face_crosses`,
`a_line_turned_off_its_axis_plane_sweeps_its_hyperboloid`.

## A STEP file's topology is read to the solid it writes, identity the file's

**Gate:** `step_read::every_solid_the_kernel_writes_reads_back_to_itself`,
`step_read::what_is_not_read_is_refused_naming_the_entity`,
`step_read::an_empty_shell_is_refused_naming_it`.

**A STEP file's topology is read to the solid it writes, identity the file's**
(`step_read::topology`). Each VERTEX_POINT, EDGE_CURVE and ADVANCED_FACE is read once by its `#n`,
and a vertex or edge shared by reference is shared in the `Brep`; nothing is merged by proximity,
and what the reader lays (a pole's edge, a seam, the far piece of an edge cut at a pole) names no
entity or the file's one. Each edge's ends are the points of its curve nearest its vertices, an arc
running counter-clockwise from its first to its second and a closed edge a whole turn; an edge
running against its curve is laid along it with its vertices swapped and every use turned. A loop
whose edges do not meet at the same vertex entity is malformed (the schema's `edge_loop` rule); a
shell of no face is refused `Empty` naming it; an edge farther off its faces or vertices than
max(100 × the stated uncertainty, 1e-3 × the solid's size) is refused naming the edge; a boundary
`Brep::check` refuses is Open, NotManifold or Unsound naming the face or edge the check names.
Gates: `step_read::every_solid_the_kernel_writes_reads_back_to_itself`,
`what_is_not_read_is_refused_naming_the_entity`, `an_empty_shell_is_refused_naming_it`.

## A face's parameters are walked round each loop, and a walk keeps its branch

**Gate:** `step_read::a_cap_written_with_no_seam_reads_to_its_closed_form`,
`step_read::a_lens_whose_circle_passes_a_pole_reads_to_its_closed_form`,
`step_read::a_spheres_curve_a_turn_off_in_v_reads_where_the_face_is`.

**A face's parameters are walked round each loop, and a walk keeps its branch**
(`topology::walk_loop`, `track`). Each use starts where the last ended, its points read on the
branch nearest the last, in as many steps as its curve turns round a period (by the surface's speed
along it: a thread's helix of sixteen turns read by chords was no turn at all), a step sweeping more
than a twelfth of a period halved. The file's curve in the face's parameters is the use's pcurve
where its image is the edge's — at the edge's own parameter, or as a set within the tolerance the
edge measures anyway — and never widens a tolerance; otherwise the edge inverted between the walk's
ends (`Pcurve::Inverse`) — where a point of its walk stands half a period from the line between them
the inverse changes branch mid-edge, which `sound` refuses as a leap of a period. A file without
pcurves reads the same.

The outer loop is the one enclosing the most of the face's parameters, never FACE_OUTER_BOUND. A
sphere's file curve a whole turn off in `v` (OCCT's habit) is moved back. At a pole the collapsed
parameter's branch keeps the face on the loop's left; a use's end there is its curve's own where its
tangent and its feet agree, else its foot a hundredth of its span in; an edge crossing its face's
pole between its ends is cut there, `close_poles` laying the pole's edge.

## A seam the file does not write is laid by the reader, or the face refused naming its entity

**Gate:** `step_read::a_cap_written_with_no_seam_reads_to_its_closed_form`,
`step_read::a_band_written_with_no_seam_reads_to_its_closed_form`.

**A seam the file does not write is laid**: a loop winding once round a pole is joined to it by a
meridian or a generator; two loops winding a period opposite ways (a cylinder between two circles,
Parasolid's habit) by a seam at one value of the period, vertex to vertex where one stands there,
else cutting the other's edge, and crossing no other loop of the face; a whole torus or sphere
bounded by lone vertices gets its seams. A band where no seam can be laid, a loop that both winds
and crosses its pole, an edge two seams would cut, are refused `Unsupported` naming the entity.
Gates: `step_read::a_cap_written_with_no_seam_reads_to_its_closed_form`,
`a_band_written_with_no_seam_reads_to_its_closed_form`,
`a_spheres_curve_a_turn_off_in_v_reads_where_the_face_is`,
`a_lens_whose_circle_passes_a_pole_reads_to_its_closed_form`,
`an_edges_feet_off_its_face_run_at_their_own_rate`,
`net_inverse::a_points_foot_near_a_hint_does_not_depend_on_what_was_asked_before`.

## A tolerant edge is read by its 3D curve, whatever its file names its master

**Gate:** `step_kinds::a_tolerant_edge_is_read_by_its_3d_curve_whatever_its_master`,
`step_kinds::a_master_pcurve_on_another_surface_is_set_aside`, `step_corpus::nothing_is_read_wrong`.

**A tolerant edge is read by its 3D curve, whatever its file names its master**
(`topology::file_pcurve`). A `SURFACE_CURVE`'s `master_representation` (ISO 10303-42: the
representation preferred where a tolerant file's 3D curve and pcurves differ) is not followed: the
edge is its 3D curve, a face's own pcurve kept only where its image is that edge's (above), else the
curve's foot. Followed — each face on the master pcurve's surface bounded by it, the others by their
own pcurves where they follow it — the rule read the kernel's own thin lens 5.5e-6 under its volume
(its `.PCURVE_S1.` pcurves fits within `step::EXACT`, agreeing with each other to 6e-12 and 6.6e-9
off the 3D circle), read faces of OCCT's own files 3e-3 mm² off where OCCT and the measurer agree to
3e-7, put 212 and 229 further outside their rows' bars, and set apart from both references faces
they agree on (CADGenBench's `.PCURVE_S1.`, 201's edge #6220 6.7e-2 mm off a 3D curve and second
pcurve 6.4e-4 apart, read #6071 a hundredth under both): the writers that say `.PCURVE_S1.` (OCCT,
CADGenBench's, the kernel's, arris's — 97,631 of the corpus's 118,648 surface curves) say it of
every edge, of the pcurves they fitted. A pcurve said to lie on another surface than its face's is a
curve of no face of the edge's. Gates:
`step_kinds::a_tolerant_edge_is_read_by_its_3d_curve_whatever_its_master`,
`a_master_pcurve_on_another_surface_is_set_aside`; `step_corpus::nothing_is_read_wrong`.

## A tolerant boundary is read as known to within its measured tolerances

**Gate:** `step_sound::tolerances_past_the_geometry_are_refused`,
`step_sound::a_loop_crossing_itself_is_refused`.

**A tolerant boundary is read as known to within its measured tolerances** (`sound`, which `step_read::sound` says as
the file's refusal, run
on every solid `topology::solid` builds). Tolerances are measured (`Brep::measure_tolerances`),
never taken from the file and never widened to pass a check; the file's stated uncertainty is
reported, not enforced (CADGenBench's own files measure up to nine times what they state). Pieces of
a face's loops within their tolerances of each other touch and are read — a pcurve wiggling at a
tolerant edge, a cusp at a corner, two loops pinched at their vertices, an edge used both ways
through a corner — and so are an edge shorter than its tolerance, two vertices within their
tolerances (identity is the file's) and a face of no area: these are what a tolerant file means, not
defects.

## A refusal is for a boundary that is not a solid's by more than its tolerances can explain

**Gate:** `step_sound::a_loop_crossing_itself_is_refused`,
`step_sound::holes_crossing_outside_or_overlapping_are_refused`,
`step_sound::a_band_whose_seam_leans_is_read`,
`step_sound::tolerances_past_the_geometry_are_refused`.

**A refusal is for a boundary that is not a solid's by more than its tolerances can explain.** A
crossing is refused where it is transversal at the tolerance's scale: both loops are followed out
from it to a radius at which every arc end stands farther than the tolerance from the other arc,
measured in space, and they cross an odd number of times; never within a few tolerances of a corner
both reach. A loop reaching round its surface more than a period is refused only where the face and
its images a period along cover a point of the surface twice (a band whose seam leans is read). No
tolerance may exceed `sound::LOOSE` (1e-3) of the boundary's size: past that the reading says
nothing (the corpus's right readings stand at or under 4.6e-4, the next above at 7e-2).

## A ring of a face's boundary that runs out and back over its own edges is refused

**Gate:** `step_retraced::a_ring_run_out_and_back_is_refused`,
`step_retraced::a_slit_a_millionth_wide_is_read`,
`step_retraced::a_slit_of_no_width_between_open_curves_is_read`.

**A ring of a face's boundary that runs out and back over its own edges is refused** (`sound`'s
`retraced`). A loop is taken apart at each vertex it comes back to, so a seam with a ring at each
end falls into the two rings and the seam; a ring of two or more edges, each used once, that all lie
along one another encloses nothing. One of them covers the rest where it should close them: its
sense is turned, on a closed curve they share. The edges are all used once each way and nothing
crosses, but the face is no longer the one its edges bound: half a ball with its rim so was read as
the whole of it. Which edge is wrong is not said by the file, so it is refused, not turned back.
Read to rounding (`geom::tolerance` of the boundary's size), never to the edges' tolerances: a
slit's two sides stand apart, however little, and are read. So is a ring with no edge on a closed
curve: out by one line and back by another between the same corners is a slit of no width, no edge
of it turned, and the face is the one its edges bound. Edges fitted apart, each its own spline
within a tolerance of the others, are not caught. The whole of a face's outer loop so is a face of
no area, which is read; the faces across its edges are held to this rule.

## A face whose edges lie along its sheet's domain's rows is bounded by those rows

**Gate:** `step_kinds::a_face_whose_edges_lie_along_its_sheets_rows_is_bounded_by_them`,
`step_rewrite::a_face_read_on_its_sheets_rows_is_written_again`; in the solver's suite
`given_solids::a_body_read_on_its_sheets_rows_exports_and_reads_back`.

**The foot of an edge is where its face is: a face whose edges lie along its sheet's domain's rows
is bounded by those rows** (`topology::sound_solid`, `rows`, `along_row`). Where `sound` refuses a
face read by its edges' nearest feet, the solid is read again with each use of that face lying along
a row of its spline sheet at the domain's edge — the row not a pole's (its ends and middle not
within the tolerance the boundary is checked to, max(1e-9 × size, the stated uncertainty), of one
another), every one of 65 points of the edge within the reader's bound for an edge off its faces
(max(100 × the stated uncertainty, 1e-3 × the solid's size)) of the row at its foot on the row, the
feet running one way — its pcurve laid along that row (a line where the feet run linear in the
edge's parameter, else through them), and taken where that reading passes `Brep::check` and `sound`;
again for the next face `sound` then refuses, up to eight; else the first refusal stands. A face
sound as first read is never read again, so no trimmed face near a row changes. What is newly
accepted: a face whose nearest-foot reading is not a boundary (its uses leap) read as bounded by the
rows its edges stand along, their tolerances measured against those rows as any edge's are, and held
to `sound::LOOSE` as any. Benchy's face #27487 is its sheet's whole domain, the net's corner
crumpled (its normal turning over within 0.06 of `u` and 0.0012 of `v` of it): its edges stand up to
4.4e-3 off the rows and within 1e-4 of the crumple, and read by those feet their curves in the
face's parameters leapt into the crumple and back; read on the rows, their tolerances measure 4.2e-3
to 4.4e-3 (OCCT's 5.8e-3) and every one of benchy's 1385 faces is within its bar of both references.

## A pole's row is judged at the tolerance points are one at, never at the bar for an edge off its face

**Gate:** `step_rewrite::a_face_read_on_its_sheets_rows_is_written_again`,
`step_kinds::a_face_whose_edges_lie_along_its_sheets_rows_is_bounded_by_them`; in the solver's suite
`given_solids::a_body_read_on_its_sheets_rows_exports_and_reads_back`.

**A pole's row is judged at the tolerance points are one at, never at the bar for an edge off its
face** (#993 stage 2): written again, the file states 1e-2 (what its edges stand off the rows,
`step::write_stating`), its bar a millimetre, and read again by its feet the face leaps as before —
the writer's curves in its parameters, which lie along the rows, kept by no rule that keeps a file's
curve only where it is as near the edge as the sheet's nearest foot, which the crumple is. Gate:
`step_kinds::a_face_whose_edges_lie_along_its_sheets_rows_is_bounded_by_them` (a slab under that
face, refused before, its faces their sheets' whole domains after),
`step_rewrite::a_face_read_on_its_sheets_rows_is_written_again`,
`given_solids::a_body_read_on_its_sheets_rows_exports_and_reads_back`, the corpus row.

## A use is one curve in its face's parameters, its region what its leaps close; shells nest by their senses

**Gate:** `step_sound::a_use_leaping_a_period_is_refused`,
`step_sound::a_use_swinging_round_a_pole_it_ends_at_is_read`,
`step_sound::shells_inside_out_or_apart_are_refused`, `step_mutants::an_empty_shell_is_refused`.

**A use is one curve in its face's parameters, its region what its leaps close, and the shells nest
by their senses** (`sound`'s `Drawn::leap` and `reach`, `shells`). A face's region is its uses
closed across each leap by the chord between the leap's two sides in the face's parameters — `props`
closes each use's ends to where its curve arrives so (a hair in, carried back by its rate) — and a
leap is judged by what that chord does to the region: a chord whose image in space keeps within
twice the tolerance of the leap's start (`reach`, read at 256 steps with half a step's run between)
adds or takes only points within that disc, at most `π (2τ)²`, and is read — a corner's slop, or a
use's feet swinging round a pole it ends at or passes within its tolerance of, whatever the swing in
parameters (CADGenBench 215, 240, 242 and 247, read face by face within every bar). A leap of a
whole period, a chord across a closed sheet's seam (reaching round the sheet), or ends apart in
space past twice the tolerance adds a strip and is refused naming its face. A face on a spline sheet
closed on itself is read on the window of the sheet its loops lie in (below), so a band round it is
one region (CADGenBench 217). Each shell faces out or in as points stepped off its largest faces are
located against it, its signed volume used where none locates or they tie (217's drilled void of
three faces); a lump lies inside nothing or inside a void, a void inside a lump, none crossing
another; any number of lumps is sound, in one shell's faces as files written before #993 stage 2 put
them; a boundary of no faces is refused. Whether faces that are not neighbours cross in space is not
decided yet. Gates: `step_sound::a_use_leaping_a_period_is_refused`,
`a_use_swinging_round_a_pole_it_ends_at_is_read`, `shells_inside_out_or_apart_are_refused`,
`step_mutants::an_empty_shell_is_refused`.

## A face bounded by vertices alone is the whole of a surface that closes

**Gate:** `step_kinds::a_face_bounded_by_vertices_alone_is_the_whole_of_a_surface_that_closes`.

**A face bounded by vertices alone is the whole of a surface that closes**
(`topology/closed.rs::whole`, called once from `topology::face`; a sphere and a ring torus keep
`whole_sphere` and `whole_torus`).

ISO 10303-42 lets a face's bounds be `VERTEX_LOOP`s. Whether the surface closes is read from the
surface — its points at a parameter's two ends agreeing, or its period — never from the file's
`u_closed`, and the face is laid in one of two shapes: closed round one parameter with both end rows
of the other collapsed to points (a spheroid's net, a revolution of a half ellipse), its seam along
the closed parameter's start and its poles each the file's vertex where one stands there, laid
otherwise; or closed round both and pinched nowhere (a torus's net), with both seams. A vertex
standing on a seam the reader lays cuts it there, and a period starts at a vertex. Refused naming
the face: a surface that does not close round its vertices; a vertex on neither a pole nor a seam
laid; and a surface pinched to a point inside its domain (`pinched`) — a whole spindle torus, a
circle crossing its axis turned, an ellipse about its own axis turned twice over — which touches
itself and is the face of no manifold solid, one vertex saying nothing of which part is meant.

Gates: `step_kinds::a_face_bounded_by_vertices_alone_is_the_whole_of_a_surface_that_closes` (a
spheroid's rational net bounded by its south pole, the spheroid as a revolution, a ring torus by a
vertex on its equator, to 1e-9, and both refusals), `an_edge_that_is_a_point_reads_as_one`.

## An edge on a line of no length is a point only at its vertex

**Gate:** `step_kinds::an_edge_that_is_a_point_reads_as_one`.

**An edge on a line of no length is a point only at its vertex** (`Walk::points_only`): a loop of
edges each running from one vertex to itself along a `LINE` whose point stands at that vertex within
the stated uncertainty (brepkit's torus seams) is that point, its edges naming the seams the reader
lays; a line of no length between two vertices, or off its vertex, is refused as malformed.

## A closed conic turned across its axis is the revolution of its arc on its faces' side

**Gate:** `step_kinds::a_conic_turned_across_its_axis_is_its_arc_on_its_faces_side`.

**A closed conic turned across its axis is the revolution of its arc on its faces' side**
(`geometry::Seat::Crossing`, `crossing_side`): each point of its faces is carried round into the
conic's plane, the side is the one where `±ρ` lies on the conic, and the surface is the `Revolution`
of the exact rational arc between the two crossings of the axis (a lemon, or the apple, of a spindle
torus written as a circle turned); where its faces lie on both sides or on neither, the whole turn's
net is kept.

## A net the reader made takes no curve of the file's in its parameters

**Gate:** `step_corpus::nothing_is_read_wrong`.

**A net the reader made takes no curve of the file's in its parameters** (`geometry::UNMAPPED`): a
turned, swept, throat or crossing net's rational arcs meet the file's angle only at their knots, and
a file's curve read past the clamped net's domain was taken for on its edge, point and foot both at
the domain's edge (springrep's coin, 3.55 mm). A turned net's seam goes wherever a face's seam runs
at one angle (`Sheet::seated`; springrep writes it at `u = π`). A file's curve lying wholly past a
closed spline sheet's domain is moved by its width, and one leaving it otherwise is dropped for the
walk's own (`closed::onto_net`).

## A closed edge's vertex may stand anywhere on its closed spline

**Gate:** `step_kinds::a_closed_edge_on_a_spline_runs_round_from_its_vertex`.

**A closed edge's vertex may stand anywhere on its closed spline** (`geometry::restarted`,
`closed::restarted`, in `read_edge`): the spline is cut at the vertex and its two pieces put end to
end by knot insertion, the same points, the vertex taken for a knot within 1e-9 of the domain of
one; that edge's curves in its faces' parameters are then the walk's. Gates:
`step_kinds::a_conic_turned_across_its_axis_is_its_arc_on_its_faces_side` (the lemon, and the apple
by Pappus, to 1e-9), `a_closed_edge_on_a_spline_runs_round_from_its_vertex`; the nets' three rules
by their corpus rows (springrep coin-turned-about-a-line-through-its-rim,
bull-nose-carried-along-a-spline, v-wheel-turned-once-round-rod).

## An edge along a closed spline runs through the point the spline closes at

**Gate:** `step_kinds::an_edge_runs_through_the_point_its_closed_spline_closes_at`.

**An edge whose second vertex comes no later than its first along a closed spline runs through the
point the spline closes at** (`topology::parameters`, `closed::restarted`): an `edge_curve` runs from
its start to its end in the sense it states, and on a closed curve that is one stretch. A vertex
within the reader's tolerance (the file's uncertainty, or 1e-7 of its size) of that point is at the
spline's start where the edge leaves it and at its end where the edge reaches it. CADGenBench 217's
edge #2590 has both vertices 1.3e-3 and 1.6e-3 mm from it, the file's uncertainty 0.01 mm: it is the
whole spline, the hair back between them edge #3249, and the two together the rim both their faces
wind round; taken for the hair alone, neither face's loop would wind. Where neither vertex stands
there, the spline is started again at the first, as a closed edge's is. On a spline that does not
close, a second vertex before the first is refused as running against its curve.

## A band round a torus is the part of its tube its bounds keep left

**Gate:** `step_kinds::a_band_round_a_torus_is_the_part_its_bounds_keep_left`.

**A band round a torus is the part of its tube its bounds keep left** (`topology::band`'s `lift`). A
face between two loops each winding once round one period of a surface closed round both (a torus's
band round its axis or round its tube, written with no seam) is joined by a seam the reader lays
from the one loop to the other. Its other parameter is periodic too, so the two loops' walks, each
on the branch its own inverse gave, settle nothing of which way round the tube the seam runs: the
second loop is moved by whole periods onto the side of the first the face lies on — its left as it
runs, its right where the face's sense turns the surface's normal — and the seam is laid across the
face, never round the rest of the tube. On a cylinder or a cone, which close round one parameter
only, nothing moves; two loops running the same way are refused as before. Gate:
`step_kinds::a_band_round_a_torus_is_the_part_its_bounds_keep_left` (eight files: the band's reach,
the torus's axis up or down, the vertices in line or a quarter turn apart).

## A surface closed on itself is periodic whether or not its form has a period, and its loops are walked so

**Gate:** `step_read::a_face_across_a_closed_nets_closing_line_reads_to_its_closed_form`,
`step_closed_walls::a_plate_with_a_leaning_hole_grown_is_read_back`; in the
solver's suite `step_roundtrip::the_sample_reads_back`,
`step_roundtrip::a_loop_across_a_closed_nets_closing_reads_back`.

**A surface closed on itself is periodic whether or not its form has a period, and a loop on it is
walked as on any periodic surface** (`topology::Rolled`, `closes`, `rolled`, `unrolled`, `window`).
A B-spline sheet (or its offset) whose rows at a parameter's two ends are one curve, to 1e-7 of its
size, and whose derivative across them keeps its direction to a thousandth of a radian (a pole's
row, nought, asks none; a writer's fitted net closes with its tangents 4e-5 apart) closes along that
parameter, read off its own points and tangents and never off the file's `u_closed`. The kernel's
net holds no period, so a loop crossing the closing line was no one curve in its face's parameters —
a leap of the domain's width, a break, an edge read millimetres off its face. Such a sheet is rolled
out: put three times end to end along each parameter it closes in (knots of full multiplicity
between, each copy's poles as written: the same points, exactly; **each joint one number, the
domain's own end**, #1933: written `hi + w − w`, a rounding off `hi`, a joint had a span of no width
at it, and a correct file's edge along that side was read as winding round with no seam), each loop set out from the middle
copy, and walked with the domain's width as its period, the walk's every rule — branches, a pole's
collapsed parameter (a file curve leaving a pole on the branch that keeps the face on the left; a
seam's second use a whole period from its first, which, where the loop came round the pole between
them along an apex's own closed edge, is that branch itself), a band's seam between two winding
loops laid along the net's iso-curve (the net cut there by knot insertion, its row), a loop winding
round the net's collapsed row joined to it along one — as on a cylinder or a sphere. Each face is
then read on the sheet as the file gives it where its loops, moved by whole widths, lie within its
domain, else on the window of the rolled sheet one width wide — centred on its loops' reach, or
starting where they reach right round exactly (a seam written or laid); a seam leaning a hair, its
uses a hair more than a width apart (CADGenBench 217's, by 2.5e-7), split between the window's two
edges — the sheet cut where no loop crosses and its pieces put end to end, held to the file's at 25
points; its loops' ends within 1e-9 of the window's edges are put on them. A face reaching round
farther than a hair more than once, or a use whose points read on the window leap half its width (a
foot past an edge read on the far one: 217's band, its window starting at the least its loop
reached, was measured at half its area), is refused naming it.

Not read yet: a closing line that is a crease past a thousandth of a radian (no period: a loop
across it leaps, refused); an extrusion or a revolution of a closed spline curve a file gives, which
`Curve::period` gives none (a file's spline is not read round as a profile's is, `BSpline::looped`),
is not rolled. A sheet crossing itself is no closed sheet: springrep's ring pushed in past its fold
extrudes a profile through itself (`C(1.9013)` and `C(6.2019)` one point), and face #10191's loop
runs up the line where the sheet meets itself and leaves it on the other sheet, a leap `sound`
refuses rightly (read past it, the face is 15% over). Gates:
`step_read::a_face_across_a_closed_nets_closing_line_reads_to_its_closed_form` (half a drum across
its net's closing line with no seam, a drum on a net with no seam whose vertices stand off the
closing line, a ball's cap round the net's pole off it, each wherever the closing line stands),
`step_roundtrip::the_sample_reads_back` (the round trip takes a closed net turned, the same points
at every parameter to 1e-12, for the surface written), and the corpus rows (brepkit ellipsoid and
ellipsoid-half, kentron and springrep oblate spheroid and lens of two nurbs balls, springrep v-wheel
turned round a rod and bull nose carried along a spline).

## A face on a sheet covering its points twice facing opposite ways is the reading of the two the solid needs

**Gate:** `step_kinds::a_face_on_a_sheet_covering_its_points_twice_is_the_one_the_solid_needs`.

**A face on a sheet covering its points twice facing opposite ways is the one of its two readings
the solid needs** (`topology::twice`, `doubled`, `other_foot`). On a whole curve turned a whole turn
about an axis it is symmetric about (kentron's oblate spheroid) every point is the sheet's twice,
its normal turned on the second, so a face's sense says nothing of which way it faces and its bound
reads two faces: on one half the region on its left facing one way, on the other the rest of the
sheet facing the other. Where the sheet holds another foot of a face's point half a width along one
of its periods, its normal turned, and no curve of the file's is in the face, the face is read on
both halves (each use's first step sought from the half asked for, a use leaving a pole from the
side the loop arrived on); faces meeting tangent along an edge are read on opposite sides of it, as
with any neighbour they meet tangent, which leaves each group two readings, one the other turned;
and of those the one the solid is sound with is taken. Refused naming the face where both are sound
or no reading meets its neighbours. A face's sense on such a sheet is no statement: a whole spheroid
written with either sense, or about its axis turned over, is the spheroid. Gate:
`step_kinds::a_face_on_a_sheet_covering_its_points_twice_is_the_one_the_solid_needs`.

## The corpus says whether a file was read right, and accounts for every file that is not

**Gate:** `step_corpus::nothing_is_read_wrong`, `step_corpus::the_corpus_reads`,
`step_corpus::the_table_is_whole`, `step_corpus::nothing_panics`.

**The corpus says whether a file was read right, and accounts for every file that is not**
(`tests/step_corpus.rs`, `scripts/step-corpus/`). Every file of `$STEP_CORPUS` — the 32 CADGenBench
inputs, the STEP every kernel brep-bench runs here writes for its settled cases, a sample of both
written again by OCCT under other writers' habits (no pcurves, AP203, AP242, inches), and NIST's
public test parts as commercial systems exported them — is refused with a witness naming the entity,
or read to exactly the solids its text holds: each ADVANCED_FACE, EDGE_CURVE and VERTEX_POINT read
once (`Given.faces`, `edges`, `vertices`; 0 for what the reader lays itself), its volume and area
within their bars of its row of `step_corpus/reference.tsv`. The reference is the case's closed form
at the bench's own grade where the file holds the case's solid and the case states one (`closed`); a
case's value that is a measure — the mean of kernels' values of their own models, or the measurer's
of the reference shape — is said to be one (`measured`). Otherwise the file read two independent
ways — OCCT, healing off, its solids only, its volume by its Gauss–Kronrod rule asked for ever finer
precisions until two agree (its other adaptive rule agrees with itself away from the volume: 4.4e-5
off CADGenBench 204, saying 2.9e-7), its area by that other rule and only where it has converged,
and brep-bench's measurer — and, where both share an error, a third reader's quadrature of the faces
in question (`mass+quad`: brep-bench's Utah teapot, whose case area is 7.1e-6 under its whole faces'
Gauss quadrature from the file's own control points, its knob's four patches read low by OCCT, the
measurer and the kernels whose mean the case takes), and where the account shows one reader misreads
the file, the other's alone (`account.tsv`'s fifth column, `occt!`: brepkit's torus grown past its
hole, a whole spindle torus, which the measurer reads as its apple).

## A reading's totals are held to its row's bar or to what the file determines, whichever is wider

**Gate:** `step_corpus::nothing_is_read_wrong`, `step_corpus::the_corpus_reads`.

**A reading's totals are held to its row's bar or to what the file determines, whichever is wider**
(`determined`, `bars`, `closure`). Its volume: the flux of a boundary is linear in the point it is
taken about, `Φ(o + t) = Φ(o) − t·C`, `C = ∮ n dA` the boundary's closure vector (nought where it
closes), so moving the solid by `t` changes its volume by exactly `t·C/3` (CADGenBench 212 moved 10
mm: +1.044e-6, `t·C/(3V)` +1.044e-6); nothing in the file fixes that point, and over points in the
solid's box the volume spans `size·|C|/3`, so the file determines it to `size·|C|/(3V)`, `size` the
box's diagonal, measured only where the volume is outside the row's bar. Its area: the sum of its
faces' own bars, which holds the faces the per-face check cannot (unmeasured, laid by the reader,
disputed). A reading within that but outside its row's own bar (the readers agree closer than the
file closes, and it does not) is said (`read~`), not failed, and so is a face within its bar but
outside the two readers' agreement.

## Every file not read right has an account: a verdict, a witness entity and the evidence

**Gate:** `step_corpus::the_table_is_whole`, `step_corpus::the_corpus_reads`,
`step_corpus::nothing_is_read_wrong`, `step_corpus::nothing_panics`.

**Every file not read right has an account** (`step_corpus/account.tsv`, a verdict, a witness entity
and the evidence, written into the table by `table.py`): `gap`, the reader's; `defective`, no
solid's boundary by ISO 10303-42 — a loop not closed by vertex identity, a loop's sense against its
face or its neighbours, a closed shell using an edge otherwise than once each way, bounds that cross
or overlap, a face that covers itself, crosses its surface's self-intersection or has no area at
all, a whole surface that meets itself ("the domains of faces and closed shells, if present, are
2-manifolds", a 2-manifold "a non-self-intersecting surface"; a horn torus, which only touches
itself at a point, is read), a real written `NaN` — or edges standing off their faces past
`sound::LOOSE` of its size, each shown without the kernel's reader (`check.py`: OCCT's analyzer
healing off, OCCT's projections of each edge's curve onto its faces' surfaces, the text's own loop,
use and sense checks); `assembly`; `nosolid`; `open`, not settled by the evidence in hand;
`reference` and `bar`, a row corrected; `unchecked`, faces whose one reference no second reader has
checked, a face past its bar of it said and not failed until a third reader's table holds it. A file
that represents no solid, an assembly, or a defective file is finished by its refusal, and a
defective file read is no pass until its account says what its own geometry holds; a dispute the
account settles (a reader shown to misread) is no excuse. `step_corpus::nothing_is_read_wrong` and
`nothing_panics` hold at every commit; `the_corpus_reads` is the stage's finish line, its table the
account by source and verdict; `the_table_is_whole` holds every account to a verdict of the
vocabulary and a witness.

## The corpus holds each face, not only the totals

**Gate:** `step_corpus::nothing_is_read_wrong`, `step_mutants::no_mutant_is_read_wrong`.

**The corpus holds each face, not only the totals** (`step_corpus::Refs`, `face_bar`,
`faces_judged`; `scripts/step-corpus/faces.py`). A total within its bar does not show a solid read
right: a face read at half its area in a part of thousands moves the total by less than a loose bar
(CADGenBench 214's face #28635, its sheet's whole domain, read 11.27 mm² against 16.82 while the
file's totals passed). So a file read right in total also has each face, named by its ADVANCED_FACE,
within its bar of OCCT's area of that face and of brep-bench's measurer's, and, where a third
reader's quadrature over the file's own boundary has measured it (`oracle/<path>.quad.faces.tsv`,
`face_quadrature`), of that, a reader past its bar of it set aside for that face. OCCT's faces are
named by the shells' order where the kinds agree, else by OCCT's own record of the translation (a
face it split is the sum of its parts); the measurer's faces are put on their surfaces from the
edges' curves in space, scaled by the unit read off the faces both readers share. The bar is `Σ
max(tol, u)·length + 1e-6·area + 1e-9 mm²` over the face's edges — the area a tolerant boundary's
slack can sweep, at the edge's measured tolerance or the file's stated uncertainty, whichever is
larger, plus the quadrature's — its constants measured on the corpus (the worst agreeing face past
its slack stands 9.4e-8 of its area off). Where the two readers disagree past the bar the face is
disputed and may be read to either; a reader whose faces do not sum to the file's area is no
reference for any of them; a table missing or of other bytes is said and counted, never taken for
agreement. The per-face tables (340,000 faces) are read from `$STEP_CORPUS/oracle/` at run time, not
committed. What the bar cannot see: a thin face's slack can approach a tenth of its area.
`step_survey --faces [--past-sound]` prints the same judgement a face a line. Gates:
`step_corpus::nothing_is_read_wrong`, `step_mutants::no_mutant_is_read_wrong`.

## A file written wrong is refused or read as OCCT reads it: never read wrong, never a panic, never past 60 s

**Gate:** `step_mutants::no_mutant_is_read_wrong`, `step_mutants::kernel_written_mutants`.

**Never wrong on files written wrong** (`tests/step_mutants.rs`, `scripts/step-corpus/mutants.py`).
Each mutant of the corpus — one edit of a well-formed file: a sense or an orientation flipped, a
face dropped or listed twice, vertices swapped, a vertex moved, a radius scaled, a direction
negated, a knot or a weight changed, a pcurve pointed at another surface, the unit or the
uncertainty changed, a reference retargeted to the wrong type, to nothing, or to itself — is
refused, or read to OCCT's reading of that same mutant within its row's bar; never read where OCCT
finds no solid or an inverted one; never a panic; never more than 60 s. Where an edit leaves the
curves and surfaces whole and only loosens a vertex, the bar is the corpus's own rule at the
tolerance OCCT's reading ends with, and the unedited solid's measures are accepted too. Gates:
`step_mutants::no_mutant_is_read_wrong` (over `$STEP_CORPUS/mutants/`),
`step_mutants::kernel_written_mutants` (333 mutants of six solids the kernel writes, on every push).
