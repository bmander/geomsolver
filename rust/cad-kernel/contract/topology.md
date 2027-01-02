# Topology and tolerance

Part of [the kernel's contract](README.md): the B-rep itself: faces, edges and their uses, pcurves,
seams and poles, tolerant topology, sewing, the solids built from profiles, and what is measured of
them. Read it when you touch `topo`, `tolerant`, `sew`, `build`, `props`, `pattern`, `planar`. Each
rule is a heading that states it; its **Gate** names the tests that hold it, by module and name — in
this crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## A loop's area in its face's parameters is Simpson's, by one rule

**Gate:** in the solver's suite `brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams`.

**A loop's area in its face's parameters is Simpson's, by one rule** (`topo::green_area`, which
`Brep::loop_area` and a Boolean's cycles' `fine_area` both read): Green's theorem, each curved use
sampled at `n` steps and a straight one by its chord, each pair of steps' bulge past its chord taken
as a parabola's, `n` doubled from 32 — the samples kept, the new ones read between — until the
readings at `n` and `n/2` agree to a thousandth, or 4096 steps a use. A polygon's area misses each
arc's segments by more than a thin strip holds: a crescent between a turn's cap's rim and a leg's a
thousandth inside it, 308° long, read so turned the wrong way, a loop refused and a Boolean's cycle
dropped as a hole.

**It is summed from the loop's own first point** (#711), as an outline's is: from the parameters'
origin each term is as large as the loop stands far off, and the ring a cone's tip leaves a plane
in, 1.7e-7 across and five from it, was turned by their rounding, the disc and the hole round it
changing places (`pokes::a_cones_tip_a_few_tolerances_through_a_face_is_cut`).

## A use ending within its vertex's or its edge's tolerance of a pole is at the pole

**Gate:** `brep::a_plane_through_a_toruss_axis_meets_it_in_its_meridians`; in the solver's suite
`brep_export::a_solid_through_a_near_miss_turns_poles_is_built`,
`brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams`,
`countersink::a_surfaces_points_within_a_ball_reach_no_farther_along_it_than_said`.

**A use ending within its vertex's or its edge's tolerance of a pole is at the pole**, by one
reading wherever the pole is read (`topo::near_pole`: the point within that tolerance of the pole in
space, half a turn of the collapsed parameter moving it no farther than π times it): an inverse
pcurve's end (`topo::on_pole`, its edge's tolerance), the corner a loop is closed at by a pole edge
(`Brep::close_poles`, its vertex's and its edges'), and in a Boolean an edge's end laid across a
face (the arrangement's) and a half's points (`uv_seeded`, its edge's gap and its vertices'). And
**a pole's half runs along the parameter the pole collapses** (`pieces_of_face`'s ways), its ends'
other parameter disagreeing by a node's width read as no way at all, where the pole's vanishing rate
along the first had made that disagreement its whole way and tied it with a meridian there. And
**two uses of one edge at one place, walked out and back, are a spur and not a seam**
(`reading::judged`): no side lies between them, so a cap's crescent whose two sides the tolerance
made one edge has no inside and is merged into its edge, where the side of one use had read a point
outside it as in it. So an axle joined along the bend axis and a slab cut along a plane through it,
through the turn's poles, and a bore across its bend are built over every near-miss
(`brep_export::a_solid_through_a_near_miss_turns_poles_is_built`; the fixture's refusal "loop 0
breaks in parameters" at a pole was the slab's at 1e-8 and the turn's alone at −1e-7).
`countersink::a_surfaces_points_within_a_ball_reach_no_farther_along_it_than_said` (spindle and horn
tori among its surfaces), `brep::a_plane_through_a_toruss_axis_meets_it_in_its_meridians` and
`brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams` (ring, horn and spindle sections,
turns of 45° to 135°, one arc or two, the legs either way round or the turn first, and a tube a
thousandth wider than its legs, each held to Pappus and the legs' own union) are the gate.

## A solid's bounds enclose it, exact for lines and conics, never read off a sample grid

**Gate:** `brep::curve_boxes_hold_every_point_and_reach_the_extremes`,
`brep::balls_tori_and_turns_are_boxed_by_their_closed_forms`,
`brep::a_cylinder_is_boxed_by_its_rim_whichever_way_its_circle_starts`,
`brep::a_cut_along_a_traced_edge_is_boxed`,
`sheet_reads::a_boundary_changed_after_its_box_was_read_is_boxed_again`.

`Brep::bounds` encloses (issue #59; through-prism cutters, tool culls): `Curve::bounds` exact for
lines and conics, the poles reaching a B-spline's range, a trace by its measured sagitta; a face
bulges past its edges only off a `ruled` surface (`Surface::bounds_over`: meridians at each axis's
extreme angle). Never a sample grid: extremes between samples were missed.

It is read once of a boundary an editor has finished and kept by its copies (`Brep::boxed`), a
boundary being edited read as it stands
(`sheet_reads::a_boundary_changed_after_its_box_was_read_is_boxed_again`).

## A box a verdict rests on is proved, or not given

**Gate:** `brep::a_proved_box_holds_the_solid_or_is_not_given`.

`Brep::bounds` is what a cull may rest on: a traced edge's box is grown by a measured sag, and how
far a face runs over its surface is read at points along its loops. `Brep::proved_bounds` takes
neither (geomsolver #1888). An edge is boxed by its curve's closed form or its poles, and any other
by its enclosure (geometry.md), the solid given no box where that is measured (`Patch::proved`
false); a face that may bulge past its edges is boxed as the whole of its surface, and one run on
past its surface's domain gives none; and all is grown by the farthest tolerance an edge or a vertex
states and the tolerance a solid of the size is worked to. Half a ball is so boxed as the ball: too
wide costs its reader a measurement, too narrow a wrong verdict.

## An edge's nearest point is sought within its stretch

**Gate:** `edge_feet::half_an_ellipse_is_read_inside_its_ends`,
`edge_feet::a_spline_cut_short_is_read_inside_its_ends`,
`edge_feet::a_groove_screwed_round_a_rod_is_read_along_its_edges`,
`nearest_census::a_threads_cut_edge_is_read_at_its_nearest_point`.

**An edge's nearest point is sought within its stretch** (`topo::nearest_on`, behind
`Located::nearest` and `nearest_feature`; #699). Where the whole curve's nearest point lies in the
stretch it is the edge's. Where it lies past an end, the edge may still pass nearer than either end,
and is searched for it (`nearest_past`): stretches read nearest first by the curve's enclosure, one
drawing nearer all the way to an end read at the end, one nowhere nearer than the best dropped, any
other halved, to a billionth of the distance or 256 halvings, whichever is first. A line and an arc
need no search, and nor does a point whose nearest end is as near as the whole curve comes. An end
nearer than the whole curve's foot says that foot is not its nearest, wherever it lies, and the
stretch is searched: taken for the edge's nearest, such an end stood 12.17 off where the edge passes
at 9.64 (`nearest_census::a_threads_cut_edge_is_read_at_its_nearest_point`). Such a cut keeps what
it encloses over the edge's own stretch and is searched over that alone (`SheetCut::inverse_over`). A traced
curve's chords over the stretch are read in place of its enclosure, which is a proof through both its
surfaces and too dear to ask at every point. Held to the end alone, half an ellipse, 6 by
3 and its ends those of its longer axis, was read at 6.0008 from a point it passes at 3.1.

## An edge's gap is measured as a reader measures it

**Gate:** `swept_tube::the_crossed_members_combine`,
`measured_gaps::a_poles_edge_stands_off_its_vertex_as_measured`,
`measured_gaps::a_poles_edge_laid_again_is_measured`.

**An edge's gap is measured as a reader measures it** (`Brep::measure_tolerances`, read as
`standing`: 64 places, the knots and the ends, and halfway between each two). The gate is
`swept_tube::the_crossed_members_combine` (slow tier): brep-bench's crossed members combined as its
runner asks, at their own tolerance, union, difference and intersection each `check`ed, meshed
within a thousandth of its volume, and the three held to `|A ∪ B| + |A ∩ B| = |A| + |B|` and `|A −
B| = |A| − |A ∩ B|` to 1e-7 (they agree to 3e-9). At the kernel's own tolerance, a billionth of the
size, five hundred times finer than the sheets are fitted, they are refused: the runner asks at the
sweep's (brep-bench's `Tumble::tolerance`).

A pole's edge is measured so too, its surface against its vertex: a file's sheet may collapse to its
pole only within the file's tolerance, and `check` reads that gap. One
`Brep::close_poles` lays or moves (a Boolean closing its pieces) is measured as it is laid, and keeps
the larger of what it held. Read from a file, it is held to the
uncertainty that file states (or `1e-7 (1 + size)`, what the reader takes for one place, where that is
more or none is stated); a pole farther off is refused there (`step_read::sound`).

## A profile's loop that is one periodic spline is read round

**Gate:** `brep::a_spline_closed_with_no_corner_is_read_round`,
`brep::a_beans_rim_chamfered_is_its_closed_form`,
`brep::a_ball_rolled_round_an_ellipse_written_as_a_spline_is_its_closed_form`.

**A profile's loop that is one such spline is read round** (`build::walks`), so a prism or a
revolution of it is closed round it as of an ellipse — the plane across it meets it on the spline
read round, a chamfer's flat and a ball run whole round its rim, its strips seamed at the spline's
seam — and its offset (`swept_net`, the spline's sheet) closes along `u` (`Net::closes_u`, its first
row of poles its last and its tangent across them one way to a thousandth of a radian, as the reader
asks of a closed sheet), **a foot on a sheet so closed taken round it** (`continued_foot`), never
onto its end spans' polynomials: a warm start carried once round the loop ran off the sheet's end, a
chamfer's leg read 2e-7 off its face.

## A profile's spline that is a circle's arc is that arc

**Gate:** `circular_arcs::a_groin_vault_of_rational_arcs_is_two_cylinders`,
`circular_arcs::an_arc_turned_or_drafted_is_the_ball_the_torus_or_the_cone`,
`circular_arcs::a_spline_round_a_circle_is_the_whole_circle`,
`circular_arcs::an_arc_past_a_half_turn_is_turned_through_whole`,
`circular_arcs::a_spline_near_a_circle_is_a_spline`; in the solver's suite
`brep_export::a_groin_vault_is_built_exactly`.

**A rational quadratic or cubic whose poles and weights are a circle's is swept as the circle's arc**
(#718, `Profile::recognised`, `BSpline::circular_arc`), by a prism, a draft, a revolution and a plane
face: its side is a cylinder, a cone, a ball or a torus, met in closed form, where a sheet of the
spline is traced and fitted (the groin vault came to 3e-11 of its volume). The edge is the arc by its
angle, under the same name. **Exact is the poles' to say, never a sample's**: over each knot span
`W² (|C − c|² − r²)` is a polynomial whose Bernstein coefficients bound it, and put the curve within
1e-12 of its reach of the circle; a spline farther off stays the spline it is, and so does one of
degree four or more, which can turn back on its circle. **A loft or a screw reads its sections as
drawn** (`ruled`): it joins the points of one section to the other's by their parameters, so the
arc by its angle would be another surface.

**Not yet**: a sheet's net, or a file's extrusion or revolution of such a spline, is not read as the
surface it is, but where `ssi::same` finds it lying on one.

## A profile's loop that is one spline closing at a corner is halved into two edges

**Gate:** `spline_bands::a_band_shrunk_is_its_operands_shrunk_and_met`.

**A profile's loop that is one spline with no period closing at a corner is halved at the middle of
its parameters** (#1154 item 6, `build::walks`): two edges meeting at two vertices, so the corner is
an edge two faces meet at and no face's seam is a crease, which an offset and a round read as
smooth; its offset sweeps each face open, each end's section square to its own tangent
(`offset::extruded_sweep` closes a face round its curve only where its normals at the two ends are
one), and the corner is a crease's.

## Tolerant topology holds every rule by which two features are one in one place, applied once and in order

**Gate:** `arrangement::a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet`,
`arrangement::a_plane_crossing_where_two_surfaces_touch_crosses_there_once`.

**A3, tolerant topology** (`brep::tolerant`): every rule by which two features are the same in one
place — a point onto a vertex within `tol` (`Pool`, each vertex keeping how far the farthest point
merged into it stood: `topo::Vertex::tol`, which `check` reads an edge's end against), a vertex onto
an edge and an edge onto an edge within `ON_CURVE` tolerances, a point onto a meeting within
`on_meeting`, a flat root onto a crossing within `FLAT`, a sliver into its edge — applied once, in
that order.

## An edge another curve was merged into is measured against its faces' own pcurves

**Gate:** `swept_general::one_arm_of_a_tilted_star_is_cut_its_merged_edges_measured`,
`eave_overruns::a_booleans_loose_edges_are_read_once_against_each_face`.

An edge stands off the faces of a curve merged into it by as far as that curve stood from it, past
the tolerance where the two part by more (`merged`). That is read curve against curve, and `check`
reads the edge against the pcurve, which ends at the vertex's foot. So once the faces are laid each
such edge is measured on them (`Editor::measure_merged`, by `standing`, as every tolerance is). **A
measure is taken only past the tolerance, and up to the merged curve's gap (the tolerance, where the
gap is less) and one tolerance more, the vertex's**: a pcurve farther off is wrong, and `check`
refuses it.

**A reading is taken once** (`Readings`): the arrangement's complex, the result chosen from it and the
result with its poles closed hold most of the same edges on the same faces, so each reading is kept
with all it was read from — the edge's curve, stretch, ends and, on a surface with a pole, its
tolerance; the face's surface and the use's pcurve — and stands for another only where every one of them
is the same (brep-bench's nist-ctc-05, a B-spline blend cut by one Boolean after another, read each three
times).

(Beside a corner of a tilted star's sweep the gap read
1.6100163e-7 and the pcurve 3.4e-13 more, past what `check` allows for rounding.)

## Two faces' surfaces within ON_CURVE tolerances of each other over what both faces' boxes hold are one surface

**Gate:** `brep_coincident::a_pad_leaning_a_hair_off_a_plate_is_united_with_it`,
`brep_coincident::coaxial_rods_of_one_radius_leaning_a_hair_are_united`,
`brep_coincident::a_pad_leaning_past_the_reach_keeps_its_foot`; in the solver's suite
`brep_coincident::fixture_115s_strips_unite_at_every_precision`.

**A surface onto a surface** (#961, `meeting::Shared::index_over`, `ssi::same_over`): two faces'
surfaces standing within `ON_CURVE` tolerances of each other over the part of space both faces'
boxes hold (their edges' bounds) are one surface of the arrangement, whatever angle they lean apart
at elsewhere — the reach at which an edge lying along another is that edge. `same_over` reads planes
by the corners of the region, and cylinders, cones and tori as one turned by the lean about a point
of its axis (its apex, its centre) and moved, a point within the region moving no farther than the
lean times its distance from that point, the move and the difference of their sizes; a sphere has no
axis, and `same` reads two by centre and radius alone. A surface swept or turned from a curve
(`Extrusion`, `Revolution`), a blend, a sheet, an affine image, a family and an offset stay on
`same`, parallel to `1e-12`. The face the two pieces become is written on the lower operand's
surface (the solid's, in a body's Boolean), and the other operand's edges and corners laid on it
stand off it by no more than the two stood apart there, within the reach (`brep_coincident`'s
`built` holds every edge of every result to it, and the result to `check` at the ten tolerances
`combined` checks it to). Every phase asks the one index each face's surface is given
(`surface_index`): the meetings, a flat root's given curves, and which face of another operand a
piece lies on, a piece holding a point of such a face read on it before its place in that solid is.
Read with `same`'s fixed `1e-12` on the angle, two faces meant on one plane and drawn through points
rounded to a few decimals (`1e-6` to `1e-10` rad apart) were two planes whose meeting was laid along
an edge both bound, and the complex refused them as coinciding along it, or a piece of one touched
the other along no face (fixture 115's strips at five, seven and nine decimals);
`brep_coincident::a_pad_leaning_a_hair_off_a_plate_is_united_with_it`,
`flush_blocks_overlapping_in_part_are_united`,
`coaxial_rods_of_one_radius_leaning_a_hair_are_united`,
`frustums_of_one_cone_leaning_a_hair_are_united`, `sectors_of_one_torus_leaning_a_hair_are_united`,
`a_ball_drawn_a_few_tolerances_off_itself_is_one_ball` and
`fixture_115s_strips_unite_at_every_precision` are the gates (volumes to the closed form, either
operand first), and `a_pad_leaning_past_the_reach_keeps_its_foot` holds a lean past the reach two
planes.

## Which faces are on one surface is read face by face before any phase asks, the same in any order of the faces

**Gate:** `brep_coincident::strips_in_a_plates_thickness_at_its_true_edge_unite_in_every_order`; in
the solver's suite
`brep_coincident::fixture_115s_lip_and_foot_unite_with_the_plate_at_its_true_edge_in_any_order`.

**Which faces are on one surface is read face by face, before any phase asks, and the answer is the
same whatever order the faces come in** (#994, `Arrangement::classed`): every two faces of one kind
not clear of the other operands are joined where `same` or `same_over` over their two boxes holds,
each class of faces so joined given one index (`meeting::Shared::class`; two classes of one kind are
never one), and the surface standing for it is one every face of the class stands within the reach
of over its own box, the lowest operand's first.

## A class takes the index of a surface given the arrangement that a face of it is the same as, in any frame

**Gate:** `arrangement::a_face_takes_the_index_of_a_surface_given_it_is_the_same_as_in_any_frame`,
`swept_rings::the_tumbling_torus_comes_to_one_solid_wherever_its_start_poses_seam_stands`,
`swept_rings::the_full_turn_is_built_wherever_its_end_poses_seams_stand`.

**A class takes the index of a surface given the arrangement (`give`) that one of its faces'
surfaces is the same as, in any frame** (#880, `Shared::class`): `ssi::same` to the tolerance, the
rule `Shared::index` reads a face against a surface given by, so a meeting given on a surface is
found from a face on it however either is written — and only an index no other class has taken,
never one read the same over a region alone, which would join what the classes parted.
`arrangement::a_face_takes_the_index_of_a_surface_given_it_is_the_same_as_in_any_frame` (a torus's
meeting with a plane given on the torus with its seam turned, laid as given) and
`swept_rings::the_tumbling_torus_comes_to_one_solid_wherever_its_start_poses_seam_stands` and
`the_full_turn_is_built_wherever_its_end_poses_seams_stand` are the gates.

## An arrangement's tolerance is one value passed in, and every reach of it is named

**Gate:** `tolerance::no_exponent_literal_in_the_operations_layer_outside_a_documented_const`,
`tolerance::a_reach_is_the_product_it_names`, `tolerance::the_gate_sees_exponents_in_code_alone`.

**An arrangement's tolerance is one value** (#1082), `tolerant::Tol`, made once at the door — from
the size of what is built (`Tol::of_size`, `geom::tolerance_over`) or as a caller gives it
(`Tol::new`, where a public reading takes a bare length) — and passed in to every function of the
operations layer (`ssi`, `query`, `meeting`, `tolerant`, `boolean`, `complex`, `sew`, `flush`) that
reads by it, as the arrangement's, its pool's and its complex's own.  What a rule reads within is
asked of it by name, never written out again as a multiple of it: `on_curve` (`ON_CURVE`, 8) and
`flat` (`FLAT`, 16), the rules' own; `on_meeting(sine)`; and the reaches the readings share —
`both` (2), `pad` (4), `clear` (64), `near` (10³), `landed` (10⁴), `checked` (10), `fit` (¼),
`half` (½), `bracket` (10⁻²), `root` (10⁻³) and `converged` (10⁻⁶) — each its number times the
length, so a reach is the same bits as the product it names.  No exponent literal stands in the
operations layer outside a `const` with its reason written above it: a bar that is no reach is one
of `util::part`'s — `NOUGHT`, a part of a scale (`ROUNDED`, `SETTLED`, `BRACKETED`, `PART`, `FINE`,
`NUDGE`) or a sine (`PARALLEL`, `ALIGNED`), all dimensionless — or a constant of its own module, its
reason beside it.  The few still absolute (`LENGTH_NOUGHT`, `PARAM_NOUGHT`, `PARAM_SLACK`, a
module's absolute constants, each saying so) are named as absolute, to be read as a part of a size
in a change of their own: naming them changed no result.

## The rules an arrangement reads two features as one by agree on the reach

**Gate:** `brep_coincident::strips_in_a_plates_thickness_at_its_true_edge_unite_in_every_order`,
`brep_coincident::strips_abutting_a_plates_true_edges_unite_in_every_order`; in the solver's suite
`brep_coincident::fixture_115s_lip_and_foot_unite_with_the_plate_at_its_true_edge_in_any_order`,
`flush_ends::a_boss_standing_on_a_side_turned_by_the_drawings_numbers_is_filled_to_it`.

**The rules an arrangement reads two features as one by agree on the reach** (`tolerant`): two
curves on one surface cross where they come within `ON_CURVE` tolerances, inside both stretches by
as much (`query::crossings_in`: `curve_curve`'s closed forms read at that reach in every test they
make, each a test of two curves coming within it of one another; two cuts of screwed sheets and a
carrier's roots kept on the other curve within it, inside its stretch by it, the carrier's roots and
whether two sheets, screws or planes are one read to the tolerance), so an edge of a face leaning
within the reach crosses the edges of the face it lies on, where read to the tolerance it lay across
the face as a slit; a vertex standing on an edge within the reach of its end is that end, the two
made one in step 3b (`tolerant::at_end`, `collapsed`), where it was neither cut at nor joined and
one point was two vertices; and the box a vertex is sought on an edge in is padded by that reach.
`brep_coincident::strips_in_a_plates_thickness_at_its_true_edge_unite_in_every_order` and
`strips_abutting_a_plates_true_edges_unite_in_every_order` (a plate, a lip and a foot bent from
sheet, their pads in the plate's thickness or abutting its edges, each leaning within the reach,
united in all six orders and with the strips first: closed, every edge on its faces, the closed
form's volume and as many faces in every order; of 128 such placements, under the rules before, 110
were refused in some order and 36 built with a face more or fewer in one order than another) and
`fixture_115s_lip_and_foot_unite_with_the_plate_at_its_true_edge_in_any_order` are the gates.

## Two faces are read over what their boxes share and past it by the reach onto their meeting at the least sine

**Gate:** `brep_coincident::strips_crossing_a_plates_faces_in_its_thickness_unite_in_every_order`.

**Two faces are read over what their boxes share and as far past it as a point near both is read
onto their meeting at the least sine** (#994, `Arrangement::classed`, `tolerant::on_meeting` at
`LEAST_SINE`): two faces whose boxes share only the line they cross along are one surface only where
they lean apart less than the arrangement resolves a meeting at, and two otherwise, their meeting
laid.

## Two faces' boxes share space where they come within the reach of one surface

**Gate:** `brep_coincident::blocks_whose_faces_stand_a_hair_apart_are_combined`.

**Two faces' boxes are read as sharing space where they come within `ON_CURVE` tolerances of each
other** (`Tol::sharing`, half the reach a box: `tolerant::one_surface`, `Surfaces::one`,
`Shared::index_over`, `Shared::one`): two faces within the reach of one surface have boxes no farther apart than
it, and an edge of either lies within the reach of the other, where it is laid as one edge with
the other's. Read with each box widened by the tolerance alone, two parallel planes a few
tolerances apart — flat boxes with no thickness across them — shared nothing and were two
surfaces, while the edges they each make with a third were laid as one edge: two faces round it
that a step in does not part, and the complex refused (`faces … (a plane and a plane) coincide
along it`). A block united with a copy of itself whose faces each stand `10⁻⁸` to `10⁻⁵` off its
own (brep-bench's `tangent/boxes-a-hair-apart-united`), the moves dealt round its faces six ways
and turned, combined every way either first, is closed and holds the boxes' volume to what
reading a face on the other's surface moves it by
(`brep_coincident::blocks_whose_faces_stand_a_hair_apart_are_combined`). A face standing past the
reach is a surface of its own, its edges laid where they lie.

## One rule, tolerant::one_surface, reads a surface onto a surface, and what reads a Boolean's result reads by it

**Gate:** `brep_coincident::faces_a_union_made_one_surface_are_one_surface_after_it`.

**That reading is the one rule of a surface onto a surface, and what reads a Boolean's result reads
it too** (#994, `tolerant::one_surface`): `classed` joins two faces by it, and two faces of one body
are one surface the same way out to a ball's sides and to the field (`fillet::one_surface`,
`BodyFaces::same_surface`) by it over their own boxes — each face a Boolean keeps carries its own
operand's surface, which may lean off the class's within the reach, so read as the same surface to
the tolerance alone (`ssi::same`, axes parallel to `1e-12`) two pieces of a plate's top the union
made one surface were two to the ball rolled along them and to the field after it
(`faces_a_union_made_one_surface_are_one_surface_after_it`). Not yet read by it: `Shared::one` (two
indices of two kinds, a sheet lying in a plane, or not given a class) and `Surfaces::one` for a face
a trim met with nothing read over what the boxes share (each widened by `Tol::sharing`) without the
reach past it, and two faces whose boxes share nothing so as not one; routing them through
`tolerant::one_surface` moves what a Boolean reads, and was not tried.

## A span of a meeting lying along a face's boundary within ON_CURVE tolerances at every eighth is on that face

**Gate:** `brep_coincident::strips_crossing_a_plates_faces_in_its_thickness_unite_in_every_order`,
`brep_coincident::strips_crossing_a_plates_true_edges_unite_in_every_order`.

**A span of a meeting lying along a face's boundary within `ON_CURVE` tolerances, at every eighth of
it, is on that face** (`tolerant::along_boundary`, a rule of tolerant topology beside its siblings,
read by `Arrangement::kept`): the edge it lies along, as the vertex-onto-edge rule reads a point so
near, merged into it in step 4, the other face cut along it, where phase 1 did not lay that edge in
the other face as it is (`Meets::Along`, kept as `Crossings::along_face`, which `kept` looks up —
then the span would be a second edge beside it: `flush_ends`'s side turned `1e-8` under a boss) —
read Out of the face at the tolerance alone it was dropped, and a lip's foot turned `1e-3` rad,
crossing the side of a foot abutting it a tolerance and a half under that foot's edge, kept the
meeting leading up to it as a slit, its two sides one shell.
`brep_coincident::strips_crossing_a_plates_faces_in_its_thickness_unite_in_every_order` and
`strips_crossing_a_plates_true_edges_unite_in_every_order` (the strips turned `1e-5` to `1e-3` rad
about their own lengths, united in the six orders and with the strips first: closed, the closed form
of the turned strips' volume, `Strips::united`, and as many faces in every order) are the gates.

**Not yet**: strips abutting a plate's two edges whose turns about the middle of the sheet's
thickness differ put four planes through one point, the plate's corner, two pairs of them crossing
there at `1e-4` to `1e-3` rad — a vertex minted at one pair's crossing stands `tol / θ` off where
the other pair's exact line passes, past the `ON_CURVE` reach a closed form's meeting takes a vertex
onto (`points_on`), and the union is refused in some orders; and strips turned `1e-6` to `1e-4` rad
across a plate's faces in its thickness, or `1e-6` to `3e-6` abutting its edges, past the reach and
under `LEAST_SINE`, are refused, or built with a face more, in some or all orders.

## A piece the collapse made a loop of no length is collapsed too

**Gate:** none yet.

**A piece the collapse made a loop of no length is collapsed too** (`collapsed`, step 3b): a piece a
few reaches long whose ends the merges made one vertex — one a hair past the reach, beside a piece
that collapsed — is gone, where it was left a loop round the vertex and the face's pieces did not
close.

## Points along a shallow meeting are one by its reach

**Gate:** `arrangement::a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet`,
`arrangement::a_plane_crossing_where_two_surfaces_touch_crosses_there_once`,
`arrangement::a_plane_tangent_to_a_hyperboloid_at_its_throat_is_cut_along_its_rulings`,
`arrangement::a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet_at_a_tenth_of_the_tolerance`.

**Points along a shallow meeting are one by its reach** (A3): a crossing with a meeting is read to
that meeting's `on_meeting` reach at the point, not the pool's (a meeting traced between surfaces
meeting at a few degrees is known no better); a triple point whose three surfaces' Newton cannot
settle because two of them touch there is the third's root along the touching pair's closed-form
curve where it crosses that steeply (`touch_point`), else the vertex either tangent meeting already
has within the stretch they stay within reach of each other (`crossing_in_touch`); an edge touching
a surface where a face of its own touches that surface along a curve touches it at its crossing with
that curve (the known meeting's, above), not at a double root placed to the square root of the
tolerance; two closed-form curves of one meeting are crossed open or closed, over their stretch
within the faces' box (`crossings_among`: a plane tangent to a hyperboloid at its throat meets it in
two rulings, cut where they cross); and the faces round an edge are ordered where their ways in
stand farthest apart along it, not at its middle beside a touch.

## An edge's flux settles: refined where its readings disagree most, the least estimated error kept

**Gate:** `brep::an_unequal_lens_near_a_pole_measures_its_spherical_caps`.

**An edge's flux settles** (`props`'s `settled`): read over its pieces, then twice as many, the
coarser kept where the readings agree to rounding. Otherwise the interval whose rule and its two
halves disagree most is split, against one error budget set by the edge's integrand's mean
magnitude. The reading with the least estimated error is kept: ever nearer an exact pole the
inverse's rounding grows, so the finest is not always the best. Refinement ends at that budget,
after 32 splits without an improvement, or at its depth/work bounds (twenty levels, 4096 splits). A
circle close to a ball's pole sweeps half a turn of `u` in a tiny part of its span: six doublings of
the whole edge still left brep-bench's boolean/unequal-lens-aslant 1.5% off its volume. Local
refinement resolves that turn without refining the whole circle to its width.
`brep::an_unequal_lens_near_a_pole_measures_its_spherical_caps` holds its volume and area to the
closed forms of its two caps under three placements of the balls' charts.

## A face's inner integral is closed on the analytic surfaces

**Gate:** `brep::the_sphere_the_cone_and_the_torus_are_their_closed_forms`.

**A face's inner integral is closed on the analytic surfaces** (`props`'s `Closed`, prepared once a
face): Green's `G`, the area's `|S_u × S_v|` or the flux's `X · (S_u × S_v)` integrated along one
parameter, is read in closed form on a plane, a cylinder, a cone, a sphere and a torus (along either
parameter) and along an extrusion's rulings — in the surface's frame each integrand is a sum of
powers and products of the angle's sine and cosine and the length along it — where it was a Gauss
rule of forty points or more at every node of every edge. An area whose `|·|` changes sign within
the span (a sphere's past a pole, a spindle torus's) is still read by the rule. Every face of
spheres, cones (to a point too), tori and cylinders, whole, moved and cut at a slant, agrees with
the rule to 6e-16, and a cube rounded all over is measured in a millisecond and a half, where its
area took 26 ms.

## A sheet carried between two straight edges is integrated along its rulings by two nodes

**Gate:** `swept_closed::a_tetrahedron_screwed_is_built_to_the_benchs_measures`.

**A sheet carried between two straight edges is integrated along its rulings by two nodes**: its
point is affine in `u` at every `v` (the carry is rigid, its rate affine in the point), so the
flux's `g` is a polynomial of degree two at most in `u` and `G` is exact by a two-node Gauss rule,
read along `u` whichever parameter the face spans less (along `v` the screw's turn makes it no
polynomial, and the rule read forty nodes a stretch); its area keeps the rule.

## A polynomial net's G is tabled from the face's own middle

**Gate:** `brep::a_nets_face_is_read_cell_by_cell`,
`brep::a_faces_measures_are_cut_at_its_nets_knot_lines`.

**A polynomial net's `G` is tabled from the face's own middle** (`props::Prefix`): `G` from any `u`
knot differs by a function of `v` alone, which closes to nought round a loop, so each `v` span's
column is filled out from the knot nearest the face's middle only as far as a `u` asked reaches, a
span at a time by the net's rows read at that `v` (the sheet and `S_v` B-spline curves in `u` there)
— a fitted sheet's face was integrated across its hundreds of spans per column, each node a 2D
evaluation.

## Every other reading of a net's face is Green's theorem cell by cell

**Gate:** `brep::a_nets_face_is_read_cell_by_cell`, `brep::a_polygon_on_a_net_is_read_cell_by_cell`,
`brep::a_rational_torus_is_read_cell_by_cell_across_its_seams`,
`brep::a_nets_area_read_on_every_core_is_one_threads`.

**Every other reading of a net's face is Green's theorem cell by cell** (`props`'s `Cells` and
`by_cells`, #880): the area, a rational net's flux, a field's flux and a weighed area on a B-spline
or offset face take `G` along each stretch of a use — cut where it crosses a knot line (`crossings`,
a kink a sixteenth lands on exactly crossed there) so it lies in one cell — from the knot line
bounding its strip on the side of the face's middle, one span's rule, and where the loop hands over
from one knot to another at `v_c` add the strips' columns between, `± Σ H_j(v_c)`, `H_j = ∫ I_j dv`
tabled once per strip a whole cell at a time along `v` (the constant each table starts from cancels:
a closed loop crosses each knot line as often each way).  The cell holding a crossing is read by its
part on the face's side of it along the knot line, so nothing beyond the trim is read: a sheet
trimmed at its fold folds back past it, `|S_u × S_v|` kinked there, and a cell read whole across it
was 1.1e-7 off a face of the crossed forward member.  Each span across, cell along and stretch is
read by ten nodes where their Kronrod extension agrees (`checked`); the cost is the cells the face
spans and its uses' nodes, where `G` gathered across every span from the middle cost each node the
spans between — 34 to 50 million integrand reads a face of the crossed forward member, its area 78
s, now 3 to 11 million and 18 s.  **A read costs a sum over the poles, not a basis** (`Net::basis`,
`Net::d1_by`): each way's basis kept where it is read again — a column's nodes across, read at every
node along in the same order (`Across`), and its basis along once at each — `Surface::d1`'s very
bits, and a polynomial net's area off its rates alone (`Net::rates_by`).  **And a strip's whole
cells are read on every core** (`Cells::columns`, from `MANY_CELLS` on), each as one thread reads
it, summed in their order, the reads the workers made counted as the caller's: the same measure, to
the bit, and the same reads (`brep::a_nets_area_read_on_every_core_is_one_threads`).  A face
reaching a collapsed row (a degenerate use's line, or a row all but collapsed) keeps `integrated`'s
reading along the parameter collapsed; a stretch is read as there (ten nodes, `checked`), and a
use's ends closed where its curve arrives; a line in the parameters is cut at every knot line it
crosses, in closed form.  A net creased at its knots needs nothing more: each cell's nodes lie
inside it, on its own span's side (`brep::a_creased_net_is_read_cell_by_cell`). 
`brep::a_nets_face_is_read_cell_by_cell` (an annulus of a paraboloid on a graded net, the polynomial
net and the same net rational; the integrand's reads, `props::reads`, no more than doubled as the
knots are doubled in `u` and then in `v`), `brep::a_polygon_on_a_net_is_read_cell_by_cell` (a
pentagon with a square hole whose sides lie on knot lines, a triangle with a pole row, a triangle
inside one cell) and `brep::a_rational_torus_is_read_cell_by_cell_across_its_seams` hold area and
flux to their closed forms within 1e-12.

## An inverse edge's nodes are sought from the last

**Gate:** none yet.

**An inverse edge's nodes are sought from the last** (`Pcurve::at_and_derivative_from`): each node's
foot from the previous node's, carried along by its rate, where that node is just behind it, the
branch still the one nearest the line between the ends — from that line, Newton took some ten steps
a node on a fitted sheet's curved edge.

## A swept sheet's face across its fold is read by columns

**Gate:** `swept_loci::the_tight_ball_holds_at_the_kernels_tolerance`.

**A swept sheet's face across its fold is read by columns** (`props`'s `by_columns`, #880 T1b):
where a carried section's sheet (`blend::Blend`) folds at a face — its area factor
(`Surface::area_factor`, `|S_u × S_v|` over `|S_u| |S_v|`) below a millionth at a point of a use the
face's box is read from, no point inverted but those, the fold point's path — a point beside the
fold stands in the parameters at the square root of its distance in space, and a use inverted onto
the sheet there is off along the fold's way by that much. Green's theorem reads it through `G`,
gathered from the face's middle and no smaller there: the ball screwed tighter than its radius had
two such faces read 1.65e-7 and 4e-8 off their own boundaries (by their edges, ½∮ x × dx), its
volume 3.3e-9 off. Read as `∬ g du dv` column by column in `u` instead — each column's crossings
with the loops bisected on the uses' own curves, `g` gathered between them, the columns cut at the
uses' ends and turns — the error stands where `g` itself vanishes, and the ball reads 2.4e-10 off
(`swept_loci::the_tight_ball_holds_at_the_kernels_tolerance`); its side is its loops' way round the
parameters. A sheet running round (a period) keeps Green's reading, as every other face does, to the
bit. (Gated on the area factor below `geom::NEAR_FOLD` anywhere across the box instead, a spline bar
screwed four turns, its sheets leaning so without folding, was read by columns at every reading its
trim made, its build eight times as long.)

## A net's face standing beside its fold is measured from the fold's line

**Gate:** `brep::a_nets_face_reaching_its_fold_is_measured_by_edges_off_it`,
`brep::a_nets_face_reaching_two_folds_is_measured_from_a_line_through_both`; in the solver's suite
`step_roundtrip::a_solid_read_is_written_again_within_a_minute` and
`step_roundtrip::a_loop_across_a_closed_nets_closing_reads_back`.

**A net's face standing beside its fold is measured from the fold's line** (#880): where a net's
area factor at a point of a use the face's box is read from is below
`geom::NEAR_FOLD`, `G` is gathered from the line of the point where it is least (`integrated`'s
`from`), not from the face's middle. An edge standing `e` off the sheet, as a file's does to its
uncertainty, inverts `e / κ` off along the fold's way (`κ` the area factor), or past it at the
square root of `e`, and its rate is as ill; `G`, nought on that line and small beside it, weighs
both by next to nothing. It is the same integral: the two `G`s differ by a function of the other
parameter alone, which closes to nought round a loop, as a pole's does (`collapsed`). The net's
table starts from a knot, so its `G` is read from the line as a difference. **A face reaching two
folds has its line through both**: `u` a function of `v`, straight between the points beside a fold
and level past them (the nearest a fold first, none within a sixteenth of the box of one taken),
what it takes off still a function of `v` alone. Through one of them only it stood twice as far from
the other, and a tumbling torus's volume read 1.3e-6 off where from its middles it read 4e-7 off;
through both, 2e-8 (`swept_tumbles::the_trims_leaving_no_angle_free_is_built`). `solid_sweeps/
tight_ball.sv`'s folded face read back from its own file, 7.6e-5 of its flux off gathered from its
middle, agrees with the face built to 3e-8 of it. A net whose use reaches no such point is read from
its middle, to the bit, and so is a swept sheet's face: its own edges lie on it, a fold it reaches
is `by_columns`'s, and its rule, of a set order, reads twice as far from a line at the face's side
(`solid_sweeps/helical_groove.sv`'s blend, 2.3e-5 of its area off so). (Reading every such face by columns was tried and taken back: brep-bench's
`swept/tumbling-torus-crossed-intersection`, two swept nets' Boolean, read 2.9e-4 off its volume, in
518 s for 68.) The cells' reading of a net's area starts from the knot nearest the line.

## A traced edge inverted onto its face is measured across planes

**Gate:** `brep::a_rod_grooved_by_a_balls_helix_is_measured_along_its_traced_meetings`,
`swept_closed::planes_through_the_axis_cut_a_screwed_rims_ramp_in_closed_form`,
`brep::a_faces_measures_are_cut_at_its_nets_knot_lines`.

**A traced edge inverted onto its face is measured across planes** (`props`'s `along_trace`, #798):
Green's integral is the curve's, however parameterised, so it is read not by the trace's own
parameter — which counts its points (its rate stepped at each before #1034), every stretch a rule of
its own and each node three projections onto both surfaces — but over spans of its points whose
chords turn within 15° of the first, each by its distance `σ` along its chord `n`: a node is where
the curve crosses the plane `n·x = σ` (`Traced::across`, Newton on both surfaces and the plane), its
rate `T / (T·n)` read at that point, as exact as the trace, so each span is one smooth integrand. It
is read on cells of its stretches, doubled until two readings agree to rounding or each cell is one
stretch. The march's points follow the curve in space, though, and its image on the face may turn
between two of them, as over a pinch of a sheet: one rule a stretch read a hypoid pinion's cut's
face 2e-3 of its area off, and called eleven tooth spaces alike unlike one another (#1864). Two
things tell: the last two readings part by more than `PARTED`, or, where both passed the turn over
and agree, the way across the face between its ends' feet is more than its nodes account for
(`Ruled::passed`, `PASSED`), both as the integral of the edge's rate on the face and from one node
to the next, past what the rate comes to at either. (A net's knot lines step the rate and leave the
integral smooth: the first alone, chased, took a triangle across 300 of them from 80 ms to 50 s.)
Either way its stretches are halved on, the worst read first (`refined`), each by both signs
(`traced_pinch::a_traced_edge_over_a_pinch_is_measured_by_its_turn_on_the_face`). An area asked for
less near (`props::area_to`) is read only so near along a traced edge as along any other: the two
readings part by no more than is asked, and no more of the way is passed over than that part of the
integrand (`traced_pinch::a_traced_edge_is_read_no_nearer_than_an_area_is_asked`). Halved on to a
measure's digits for a check that allows far more (`Arrangement::adding_up`), two rounds of a boat's
rims took 15 s to apply for 2. So its nodes crowd
where the march crowded its points: spread evenly along the chord, they missed the turn at a span's
end, the tip of the sliver a plane through a screwed rim's ramp's axis cuts from it, by 2e-5 of the
span, and that ramp's volume, held to its closed form within 1e-6
(`swept_closed::planes_through_the_axis_cut_a_screwed_rims_ramp_in_closed_form`), now holds it to
3e-14 where the stretches' central differences held it to 3e-7. A span not crossed as a graph over
its chord (its rate past 60° from it, or a crossing off the stretch it was sought in) is read
stretch by stretch as before. A canal's meeting with an end disc, a thousand stretches, measured in
9 s and does in 30 ms, and the same whichever way the solid is moved, where the stretches' central
differences moved it by 2e-10
(`brep::a_rod_grooved_by_a_balls_helix_is_measured_along_its_traced_meetings`, brep-bench's
swept/ball-thread-groove, its volume and areas in under 5 s, its end discs one area). Each node's
foot on the face is sought from the last node's, carried along the edge, and again from the line
between the edge's ends where that stands off the face (`topo::inverse_carried`): from the line
alone a foot on a screwed rim's thin ramp was read 1.7e-7 off it once the trace's parameter ran
evenly along it, the ramp's cut 1.5e-8 of its volume off
(`swept_closed::planes_through_the_axis_cut_a_screwed_rims_ramp_in_closed_form`).

## A shell's volume is its faces' fluxes summed, each face's read once

**Gate:** none yet.

A shell's volume is its faces' fluxes summed, each face's read once (`props::fluxes`) and turned
with it, not each shell integrated whole.

## A sewn shell is turned by its volume's sign, a large net's fluxes estimated first within a bound

**Gate:** `brep::a_large_nets_flux_is_estimated_within_its_bound`.

A sewn shell is turned by its volume's sign (`sew::orient`), its faces' fluxes estimated first where
a face lies on such a net (`props::fluxes_bounded`: the midpoint rule on two grids over its loops'
box, weighed by their winding number, its bound the readings' difference twice over and `|g|` a cell
where each row crosses a loop) and the estimate taken only where every shell's volume stands clear
of ten times its bound — else every flux is read exactly, as on any smaller face
(`brep::a_large_nets_flux_is_estimated_within_its_bound`). A rational net is large from 512 poles
where a polynomial one is from 40 000 (`props::ESTIMATED_RATIONAL`): it has no table, only a rule
within a rule, and a round's canal a few hundred sections long costs many times its grid.

## props::fluxes tables a polynomial net's G per span and closes every loop in the face's parameters

**Gate:** `brep::a_box_read_from_json_is_its_closed_form`.

`props::fluxes` tables a polynomial B-spline face's `G` per span (a rational one's Gauss stretch by
stretch) and **closes every loop in the face's parameters** across the kernel's gaps (unclosed, the
volume moved with the origin).

## An edge starting outside a sheet's border is measured along the border until its foot moves

**Gate:** `measured_past_the_border::the_pieces_of_a_face_cut_across_a_gap_at_its_border_add_up_to_it`.

A file's edge may stand a hair outside the sheet it bounds, its foot there held at the border. An
edge cut across that gap starts outside: its foot is still, then moves. `props::crossings` cuts the
use where the foot leaves the border, so a face's pieces add up to it. Uncut, every node of the rule
fell past the still stretch, two rules agreed on the wrong value, and the loop stayed open by the gap
times the face's width: two parts of CADGenBench 211 read 2.26 mm³ over the whole.

## A face with a corner on a sheet's collapsed row is measured across that row

**Gate:** `measured_past_the_border::a_face_with_a_corner_on_a_sheets_collapsed_row_is_measured_across_it`.

Beside a row a spline sheet collapses to a point, the feet of an edge standing off the sheet leap
from one end of the row to the other. The integral is gathered along that row, so a leap weighs
nothing, whether the row is collapsed whole or nearly: read the other way, three faces of
CADGenBench 242 were 1.6 to 1.8% off.

## Phase 2: a one-sector body is turned into the whole by the pattern, never by a union

**Gate:** `brep::a_disc_sliced_through_its_axis_patterned_is_the_disc`,
`brep::a_net_segmented_is_the_same_surface`; in the solver's suite
`brep::a_sector_patterned_is_its_whole_revolution`.

**Phase 2 (the pattern ours):** `brep::pattern` turns a one-sector body into the whole (the kernel's
union is never made): sides matched by a pitch's turn, revolution faces keep the sector's surface
with pcurves shifted along `u`, pieces of one surface across a side become one face, a ring keeps
its last junction as seam. A sector through the axis (a solid disc's slice, its sides meeting along
it): what its two sides share is the turn's own, left out with them — no vertex of it partnered (in
matching a far edge to a near one, it is its own), no face joined across it — so the caps' pieces
close into whole discs (`brep::a_disc_sliced_through_its_axis_patterned_is_the_disc`).
`Net::segment` cuts sheets exactly. `Built::mesh` meshes the sector once (`mesh::mesh_with`) and
shares seam points by index. Full verification reads our STEP back by OCCT and measures it by
`props` (1e-5; OCCT's volume held only to 1e-4).

## A sector is patterned with no seam of its blank's across it

**Gate:** `sectors_leaned::a_sector_that_leans_across_its_blanks_seam_is_patterned`.

**A sector is patterned with no seam of its blank's across it** (`pattern`'s `unseamed`): a tube's wall
starts along a line, and a sector cut from the tube is parted along it wherever it falls. The pieces of one
named face of revolution about the axis, met along an edge between them, are made one before the sides are
matched, their pcurves on one branch of `u`, and the edges the seam cut are whole again
(`boolean::rejoined`). A sector leaned across the seam meets it at one height on its near side and at
another on its far one: left in, neither crossing had a partner, and the body was refused. A face that closes
round the axis keeps its seam, whose two sides are a period apart.

## Pieces across a side that are no pieces of one surface the turn keeps stay two faces, along a kept edge

**Gate:** `swept_generated::the_helicon_face_gear_is_hobbed_whole_by_its_worm`.

**A side edge kept** (`pattern`'s `split`): where the faces either side of a side's edge are no
pieces of one surface the turn keeps (of revolution about the axis, or a plane square to it) — a
sheet of a sweep running across the side, the helicon's tooth spaces curved across the ring, cut
from the blank's sector — they are not joined but stay two faces, copy k's and copy k + 1's, meeting
along copy k + 1's near edge: the near edge is emitted in every copy, and copy k's far use of it is
that edge, its pcurve the far use's own ends inverted onto the piece's surface (`Pcurve::Inverse`).
Before, the pattern refused a side so crossed.

## A section turned about its own side sweeps no wall there

**Gate:** `family_hinges::a_strip_turned_about_its_own_side_is_a_sector`,
`family_hinges::a_strip_that_narrows_as_it_turns_is_its_integral`,
`family_hinges::a_divided_side_and_a_corner_alone`, `family_hinges::an_end_that_slides_back`,
`family_hinges::a_whole_turn_about_its_own_side_has_no_caps`; in the solver's suite
`face_family::a_strip_turned_about_its_own_side_sweeps_no_wall_there`,
`face_family::a_strip_turned_about_its_own_side_joins_what_it_bends`.

A straight edge of a face family's section whose two ends stay on one line at every node (`hinged`),
or a run of such edges, has no face (`Hinge`): between nodes each end is the polynomial through its
places there, so it never leaves the line. The line between all the places the ends come to at the
bands' ends is cut at each, and each piece is an edge of two of the caps, where the section's side
lies at that end, and of the walls beside, along which an end slides as the side grows or narrows.
A piece is a straight line, its walls' parameters linear in it, but where an end slides over it
unevenly: there it is that end's rail, whose parameter is the running number. An end that stands
still is a vertex, a degenerate edge of the wall beside it; so is a corner alone on the line, once
for each of its two walls. An end that turns back inside a band is refused, naming the edge; where a
band ends, the wall meets itself along the line, and is built. What such a wall narrows to is a
degenerate edge, so it is lowered to a plane or stays on its sheet.

A whole turn comes back to its first section, and has no caps (below): the line is then an edge of
nothing, but where an end slides along it, and a cylinder's axis is none of its edges.

## A face family is built in bands, cut at its creases and where its motion changes

**Gate:** `family_chain::a_round_pipes_links_are_cylinders_and_tori`,
`family_chain::a_box_pipes_flat_walls_stay_whole`,
`family_chain::a_spline_link_among_lines_is_alone_on_its_sheets`,
`family_chain::a_smooth_path_is_one_band`; in the solver's suite `loft_examples::the_bottle_is_its_frusta_and_its_rails_integral`,
`laws::a_law_in_pieces_is_one_expression`.

**Creases** (#243 L7, `creases`): a joint of the pieces at which some wall's `S_s` turns, read from
either piece (`Sheet::rate_in`) at five places along it, by more than `CREASE` (`1 − cos`, 1e-6) is
a section the walls meet at an angle — a ruled loft's, where a family runs chains in step.  The
solid is built in **bands** between them (`Band`, `Stations::band`/`Sheet::band`: each wall's pieces
of the band alone), each wall a face a band under its one name, each band's rims edges shared with
the next, rails a band at a time; the caps and the vanished ends as before, and each band's walls
lowered on their own (a ruled bottle's two cones).  A joint within `CREASE_GAP` of another or of an
end is none: the pieces closing in on a law's kink (`max`) stay in their face.

**Joints** (`joints`): a section carried along lines and arcs that meet tangent has no crease there,
yet each link is a rigid motion of its own.  The pieces are gathered into runs, each the longest one
motion carries (`carried`), and the family is cut where a run begins or ends too — unless the piece
beside the run strays from its motion by less than `JOINT` times what passes for none, which is a
path bending smoothly in short pieces and no joint.  Links of one motion (two lines on one line) are
one run.  **Each band is carried rigidly or not on its own** (`carried`, geometry.md): a pipe's
straights are cylinders and its bends tori, and a spline among them is the only link on its sheets.
**A wall that is one plane, cylinder, cone or torus over every band is one face** (a square pipe's
top), its rails still an edge a band; where such a wall does not stand on that surface after all,
it is a face a band as any other.

## A face family that comes back to its first section has no caps

**Gate:** `family_rings::a_family_that_comes_back_to_its_first_section_has_no_caps`,
`family_rings::a_section_that_comes_back_turned_is_refused_by_name`,
`family_rings::a_half_turn_in_one_bend_is_a_torus`.

Where the last section is the first, place for place (`comes_back`), the first cut is the last: no
cap stands at either, and there is a cut between, every wall a face a band, that no face meet itself
across its own rim; one loop with no cut of its own is `ring`'s. A round's torus is known from the
first section and the one nearest square to it, so a half turn or a whole one is one. Its caps built, they lay on each other, a cut
of no thickness through the ring, which a STEP file held as a solid. A section that comes back
turned round on itself, a square by a side or a circle by its seam, is refused by name. (Held to
OCCT's own rings by gcs-cli's `loft_oracle`.)

## A curve closing with no corner is drafted as the blend of its exact parallels, nothing fitted

**Gate:** `drafted_curves::a_drafted_ellipse_is_its_parallels_ruled`,
`drafted_curves::a_drafted_ellipse_across_its_parting_plane_is_two_pieces`,
`drafted_curves::a_drafted_ellipse_united_with_its_wall`,
`drafted_curves::a_draft_past_the_curves_bend_is_refused`.

**A drafted prism of a curve closing with no corner** (issue #1065's item 10, NIST CTC-02's elliptic
side pads; `build::drafted_round`): an ellipse, or a spline round on itself, drafted — its section
at ordinate `h` the curve's parallel `|h| tan θ` into its material, each point moved square to the
curve in its plane: the curve carried along the normal of the sheet it sweeps along the profile's
normal (`plane_parallel::PlaneParallel`), exactly, each point at its own
parameter. Its side between two ordinates is the `Blend` of their sections, its ruling at `t` the
segment joining their points at `t` — the drafted surface itself, a ruled developable, nothing
fitted (the ellipse with its semi-axes grown, the workaround, is not it: an ellipse's parallel is no
ellipse) — built as a `drafts::Draft` (#1097), so it is known for one again (its offset a draft,
[geometry.md](geometry.md)), periodic along the curve (`Blend::closed`: a foot is found across the
seam as anywhere else, where a patch held at its ends gave a ball's centre beside the seam a foot
0.02 off), seamed along the ruling at the curve's start, its caps planes, and across the parting
plane two pieces glued at the section they share. Refused where a section would pass the centre of
the curve's sharpest bend the material's way (an ellipse drafted in past `b²/a`), held by a bound
over the whole curve (`drafts::turned_back`, [geometry.md](geometry.md)). `drafted_curves`
is the gate: the ellipse 20 by 12 drafted 3° over 35, in and out, as itself and as its rational
spline, and across the parting plane, against Steiner's `A − P d + π d²` and `P − 2π d` integrated
up its height (volume and area to 1e-9), united with the plate it stands on, and a draft past its
bend refused.

## A B-rep is reflected by an improper motion

**Gate:** `family_reflected::a_familys_walls_are_reflected_point_for_point`,
`family_reflected::a_screwed_sections_faces_are_reflected_point_for_point`,
`family_reflected::a_reflected_family_is_a_solid_of_the_same_volume`; in the solver's suite
`mirrored::a_reflected_brep_holds_over_planes_cylinders_cones_and_a_torus`,
`mirrored::a_reflected_faces_material_side_pcurves_and_loops_follow`,
`mirrored::a_bent_half_and_its_image_are_the_whole_bend`.

**A B-rep is reflected by an improper motion** (#578, `Brep::reflected`): what a mirrored instance's
solid is, its body's own B-rep moved by a rigid motion of determinant −1. Every point is the
reflection's and every parameter its own: a vertex and an edge's curve moved (`Curve::reflected` — a
line's and a B-spline's poles; a circle's and an ellipse's frame made right-handed by its normal,
which its points do not read; a traced intersection between its two surfaces reflected), and each
face's surface reflected and placed right-handed again by the one rule a native kernel's left-handed
placement is read by (`Frame::rehanded`, `brep::json`): a plane and a B-spline sheet by their normal
`z = x × y`, an extrusion by its section's `y`, and a surface of revolution (cylinder, cone, sphere,
torus, a curve turned) by `y = z × x`, which runs its `u` the other way, so its pcurves' `u` is
negated (`Pcurve::u_negated`, a circle's and an ellipse's in its parameters too). A reflection turns
which way a loop walks about the material, so every loop is walked the other way round
(`reverse_loop`); and it turns `S_u × S_v` against the material normal, which a revolution's `u` run
the other way turns back, so a face's sense is turned exactly where its `u` was not. Every edge is
still used once each way, and `Brep::check` holds. A face family's wall whose edge is a line, a round
or a spline is linear in its points and directions, so its image is those reflected, `(u, s)` its own,
and so are its rails and rims. A blend is its edges reflected and carried by the carry's image: a
line's step reflected, a screw about its axis's image, advanced along it alike and turned the other
way (`Carry::moved`), so a rail and a plane's cut of a screwed sheet follow it. A wall that poses a
tool's curve or surface, whose third axis is its first two's cross product, is refused by name. `tests/mirrored.rs` is the
gate (`a_reflected_brep_holds_over_planes_cylinders_cones_and_a_torus`: the check, every placement
right-handed, every vertex its preimage's reflection and the volume;
`a_reflected_faces_material_side_pcurves_and_loops_follow`: on a B-spline sheet and every face of a
turned part, a point and its material normal reflected, each pcurve on its edge, each loop's signed
area in its parameters agreeing with its face's sense), and `gcs-cli/tests/mirror_oracle.rs` in the
native slow tier (`OCCT=1`) holds it to OCCT's `gp_Trsf::SetMirror` (`solvent_cad_mirror`): the body
built by OCCT where it was solved, mirrored there and dumped back, its volume, its faces by kind and
every vertex ours.

## A loop through a pole is closed along it

**Gate:** `cone_points::two_cones_at_one_apex_touching_along_a_generator`,
`near_spheres::a_sunk_ball_has_its_poles_whichever_way_it_lies`; in the solver's suite
`brep::two_sectors_sharing_an_apex_meet_in_lines_and_mesh_closed`.

**A loop through a pole is closed along it** (#797; brep-bench's singular/sectors-sharing-an-apex).
Two cones with one apex meet in the generators of the first that the second holds, exactly (`ssi`'s
`cones_at_one_apex`: `A + R cos(u − φ) = ±cos β`, a double root the generator they touch along, the
one's sheet against the other's other sheet — given up for the trace, which refused it as untouched
where every point of the line was as near a meeting as any other: two cones of 60° about axes 60°
apart, a grown Meissner body's tip cones at a corner where three rounded edges end);
traced, the meeting of two spherical sectors sharing their apex crowded its steps toward the apex
and was fitted with 36 000 knots a curve, and each face's area took seconds. A pcurve read through
the surface's inverse ends on a pole at the value its line from `a` to `b` gives (`topo`'s
`on_pole`: at a pole every value of the collapsed parameter is the one point, and the inverse reads
one value whatever the curve, a cone's apex `u = 0`), and a Boolean's result closes every loop that
passes through a pole along it (`Brep::close_poles`): each use the inverse carries there ends at the
value its tangent points along, and between the use arriving and the use leaving a degenerate edge
runs from the one to the other — an operand's pole edge kept, cut to the span the face reaches, or
one laid — as a primitive's loop does. It mends the parameters alone: which use follows which at the
pole is the face's split as walked.
`brep::two_sectors_sharing_an_apex_meet_in_lines_and_mesh_closed` (the common's volume and areas
their closed forms by Gauss–Bonnet, its mesh closed) is the gate.

**A Boolean closes to its own tolerance, and lays no edge shorter than an end's value is known to**
(`Editor::close_poles_to`, #1978). A use ending within that tolerance of the pole is at it though its edge
records no gap so small: a circle a tolerance beside a ball's pole was left with a corner there and no
edge along it. And an end standing off the pole is at its value only to its coordinates' rounding over how
far off it stands: a rim 3.9e-7 from one read 1.25e-9 past the seam it met, and a pole's edge that long,
laid against the way its loop goes, left the face without a mesh.

## A use is one curve in its face's parameters, leaping no period

**Gate:** `near_spheres::a_rim_leaping_a_period_is_refused`.

**A use is one curve in its face's parameters** (`Brep::check`'s `leap`, #1978). An inverse's pcurve is read
on the branch nearest the line between its ends. An edge running the other way round from the one end to
the other is on its face all along and leaps a period on the way, its loop closing round what the edge does
not. So a ball's face held a pole its loop did not reach, its seam and the pole's edge missing, and was
passed: its loop closed, every point of it on its edge, its edges used once each way. `check` reads each use
between the eighths it is held to its edge at, halving where two stand more than half a period apart until no
parameter is left between, and refuses a jump of a period there. At a pole, where an edge turns half a period
at once and within its tolerance of one any part of it, there is nothing to refuse. What a file gives is read
so by `sound`, which the same rule holds more closely ([step-read.md](step-read.md)).

## A loop of one use through a pole is closed along it

**Gate:** `pinch_points::a_cone_apex_on_a_torus_top_circle`.

**A loop of one use through a pole is closed along it** (`close_pole_after`): a loop whose one use
leaves the pole it arrives at — a meeting from a cone's apex round to it, the cone's piece inside
bounded by that edge and the apex — has its pole edge laid between its two ends as any loop's, its
far end read from its pcurve with its near end already set there, the one pcurve written once.
Before, a loop of one use was passed over and the piece refused ("loop breaks in parameters").

## The convex hull of points is a solid of plane faces, one a facet

**Gate:** `brep_hull::the_platonic_solids_are_the_hulls_of_their_corners`,
`brep_hull::points_inside_on_a_face_or_along_an_edge_are_no_corners`,
`brep_hull::a_cloud_of_points_gives_one_hull_in_any_order`,
`brep_hull::points_bounding_nothing_are_refused`.

**The convex hull of points is a solid of plane faces, one a facet** (`build::hull`; brep-bench's
offset/tetrahedron-grown, swept/box-slid-aslant, loft/square-to-octagon and the octahedra are each
the hull of their corners): built with its topology whole, no block cut and no Boolean. The
triangles are found exactly, by quickhull on the filtered orientation test
(`util::predicates::orient`, moved down from the solver's Delaunay machinery, which re-exports it):
a point is placed beyond a triangle only when it stands strictly past its plane, so what lies on one
plane never decides by rounding, and a point on a triangle's plane is no corner. They are then made
faces at the kernel's tolerance of the points' box: a face grows from its largest triangle across
each edge to a neighbour whose corners all lie within the tolerance of *that first triangle's* plane
— never a run of neighbours each nearly level with the next — and only while it stays a disc (a
neighbour met along one edge adds a corner the face does not have), so its rim is one cycle; a
corner on the edge between two faces only, within the tolerance of the line through its neighbours
there, is dropped from both. Points within the tolerance of one kept are merged into it
(`tolerant::Pool`, the first given kept); each face is the plane of its largest triangle, its edges
lines between its corners, and every corner a point given. Fewer than four points, points on one
point, one line or one plane (within the tolerance), and a point not finite are refused by what they
are. `brep_hull::the_platonic_solids_are_the_hulls_of_their_corners` (the dodecahedron's pentagons
on their planes only to rounding), `points_inside_on_a_face_or_along_an_edge_are_no_corners` (a
cube's corners given twice, a hair off, with its centre, its faces' and edges' middles and a lattice
through it: eight corners, twelve edges, six faces),
`the_benchs_slid_box_and_lofted_octagon_are_hulls` (to the bench's closed forms),
`a_cloud_of_points_gives_one_hull_in_any_order` and `points_bounding_nothing_are_refused` are the
gate, each hull checked closed, every point given on or beneath every face, no two faces across an
edge one plane, and `V − E + F = 2`.

## The convex hull of two circles that cross each other's planes is their developable, ruled between them

**Gate:** `circles_hull::the_oloid_is_its_closed_forms`,
`circles_hull::two_circles_linked_aslant_are_the_hull_of_their_points_in_the_limit`,
`circles_hull::circles_one_beside_the_others_plane_are_refused`.

**The convex hull of two circles that cross each other's planes is their developable, ruled
between them** (`build::hull_of_circles`; brep-bench's geometry/oloid): built with its topology
whole, no Boolean. A segment joining the circles lies in the boundary where one plane supports
both, so the rulings are the outward normals `m` where the circles' support values agree,
`Γ: h₁(m) = h₂(m)` with `hᵢ(m) = m·cᵢ + rᵢ |m − (m·nᵢ) nᵢ|`. The gradient of `hᵢ` is the point the
plane touches circle `i` at, so the gradient of `h₁ − h₂` along `Γ` is the ruling: `Γ` is smooth
where the circles do not meet, and every piece of it parts normals holding one of `±n₁` from ones
holding one of `±n₂`, so it is found where it crosses the great arcs between them and traced round.
Where a circle's touch point turns back along `Γ` its fold ends, and there the surface is parted
into faces; between two such points both touch points run one way, so `σ = r₁|Δθ₁| + r₂|Δθ₂|` is a
regular parameter of the face's rulings. Each face is the B-spline ruled between the touch points,
of degree 7 along `σ` on the fewest uniform spans that hold both rims to an eighth of the tolerance
(the rulings' ends are tied by an elliptic relation, so no rational net is exact), linear along the
rulings; its edges are the circles' arcs, exact, and the rulings at its ends. A circle that does not
cross the other's plane (a disc of it would be a face), circles that meet, and a face no 4096 spans
hold are refused by what they are. The oloid (two circles of radius 10 at right angles, each through
the other's centre) is four faces between six corners, its folds two arcs of 240°, its volume
`(2/3)(2E(3/4) + K(3/4)) r³` and its area `4πr²` each to 1e-9; two circles of other radii linked
aslant stand above the hull of 300 points on each by no more than its area times the chords' sag.

## Faces built apart are sewn into a solid by tolerant topology

**Gate:** `brep::faces_sewn_are_a_solid_by_tolerant_topology`,
`brep::a_nurbs_cone_is_its_side_sewn_to_its_base`,
`brep::curved_faces_sewn_across_curves_parametrised_apart`.

**Faces built apart are sewn into a solid by tolerant topology** (`sew::sewn`; brep-bench's
geometry/nurbs-cone): a rational net whose last row is nine copies of its apex (`build::sheet`) and
the disc closing its base (`build::face`, a profile's region of its plane alone), or any shell's
faces, joined where their boundaries are one curve, nothing intersected. The rules are `tolerant`'s,
against the tolerance the pieces were built to, in one order: an edge whose curve lies within it of
its start is a pole, a degenerate edge its face uses once (a B-spline's by its poles, which hold
it); vertices merged by the pool; a boundary edge cut at another's vertex (`tolerant::on_stretch`,
by `boolean::cut_with`, as a Boolean cuts its edges), so a side held in pieces pairs one to one —
but first two boundary edges, and two only, on one and the same spline over one stretch between the
same vertices are one edge as given, their builder's own (`sew`'s `pair_shared`): beside a
swallowtail's point an arc 1e-4 long lies within the tolerance of the rim it leaves, and cut against
it three faces met along one edge (`swept_tumbles::an_arc_given_twice_is_sewn_as_one_edge`); two
boundary edges between the same vertices one edge where the middle of one lies on the other
(`tolerant::same_edge`, a Boolean's own test) — a third along them `NotManifold`, none `Open`. The
curve kept is the one bounding the face hardest to invert onto (`Surface::inversion`: searched over
a closed form, a closed form over a plane), the face given first where they are alike, so its pcurve
stays as built and the other side's is its own where the curves are one parametrisation, else the
kept curve inverted. Each edge's tolerance is measured and one standing past `ON_CURVE` off a face
refused, never widened: what holds the rest of two curves matched by their middles. The faces are
turned to agree across every edge — a one-sided shell refused — each connected set a shell turned
outward, a void (inside an odd number of the others) inward. The cone is its closed forms to
rounding, its edges' tolerances 0: `brep::a_nurbs_cone_is_its_side_sewn_to_its_base` and
`brep::faces_sewn_are_a_solid_by_tolerant_topology` (a box's faces facing any way, its top in
halves, a void, faces a hair apart, a face missing, four faces along an edge) and
`brep::curved_faces_sewn_across_curves_parametrised_apart` (two nets and a cylinder end to end and
two discs, every circle begun at another angle and one run at another pace, so each is cut at the
other's vertex and the dropped halves inverted onto a net and onto the cylinder across its seam) are
the gate.

## A degenerate edge is measured by its curve in the face's parameters

**Gate:** `brep::a_point_edge_drawn_by_a_curve_is_measured`.

A face's flux and its other measures are line integrals round its loops in its parameters, and a loop
is closed only with every use in it: an edge shorter in space than the tolerance is a point there and
not in the parameters, where a sheet's kernel runs along it. So a degenerate edge counts by its curve,
straight or not (`props`' `integrated`, `by_cells`); an inverted one alone counts nothing, a point
having no curve to invert. Only a straight one counted before (#1729).

## A net creased at its knots is measured as a smooth one

**Gate:** in the solver's suite `step_roundtrip::a_net_creased_at_its_stations_is_measured`.

**A net creased at its knots is measured as a smooth one** (`props::Prefix::rows`): each `v` span's
column of `G` reads the net's rows at its nodes, its far end too, through that span's own knots and
poles. A B-spline read at a knot takes the next span, and across a knot of the degree's multiplicity
— where a net is joined in value only and `S_v` jumps — that node tabled `G` from the wrong patch: a
face family's wall, written piece by piece between its stations, read its flux 2.8e-5 off while its
area, which takes no table, stayed right. A line in a face's parameters is cut, in closed form,
where it crosses such a crease, since `G` jumps there.

## A stretch of a use is measured by ten Gauss nodes only where their Kronrod extension agrees with them

**Gate:** `rational::a_rational_arcs_stretch_is_read_to_its_closed_form`,
`step_corpus::nothing_is_read_wrong`.

**A stretch of a use is read by ten nodes only where they read it** (`props::checked`): each stretch
between breaks is checked by the rule's 21-point Kronrod extension and kept, to the bit, where the
two agree to rounding; otherwise the extension is kept within its estimated error, or the stretch is
settled.

## An inverse curve's rate reads second derivatives on its foot's side of a joint

**Gate:** `step_read::a_foot_just_past_a_joint_runs_at_its_own_rate`.

**An inverse curve's rate reads second derivatives on its foot's side of a joint** (`topo::second`):
a net's own in the span holding the foot, any other surface's differences taken on one side of a
break within their step.

## A face is gathered along a sharp section by no set rule

**Gate:** `sharp_sections::a_prism_over_a_sharp_conic_is_measured_right`,
`sharp_sections::a_ring_of_a_sharp_conic_is_measured_right`,
`sharp_sections::a_net_sharp_between_its_knots_is_measured_right`,
`sharp_sections::a_sheet_off_a_sharp_net_is_measured_right`,
`swept_folds::thread::a_solved_walls_noise_is_not_cut_for`; a bull-nose mill's ramp, whose side is such a
face, `raster_moves::a_bull_nose_mills_shallow_ramp_is_measured_right`,
`raster_moves::a_ramp_turning_a_corner_in_plan_is_cut_right`.

**What stands between a rule's nodes is never read as if nothing did.** Green's `G` was gathered along the
parameter a face spans less, by forty nodes where no closed form or table reads it, whatever the section: one
running nearly all at once was stepped over, the solid right and its volume wrong with nothing saying so. A
prism 20 tall over a conic of weight 1,000 was measured 30% off, one of weight 30 by 8e-6.

- **An extruded face whose section no set rule reads whole is gathered along its rulings**
  (`props::read_whole`), in closed form: the section is read round the boundary alone, which is settled. A
  line's or a circle's section is read whole; an ellipse's and a polynomial spline's too, but for its area; no
  other.
- **Any other face but a net's is cut where that rule would step over it**, once a face, and every reading
  of `G` takes the same cuts, so that it stays a smooth function of the other parameter, which the reading
  round the boundary needs. A face with nothing sharp has none, and is read as it always was, to the bit.
  - **Two rules agree on what neither sees, and the ends do not**: a stretch is halved while the ten-point
    rule's integral of the surface's rate along it is not the way between its ends, to a part in 1e9
    (`props::unseen`). An edge on a rational spline is cut so too, but only where the checked reading it
    is given (the rule, where its extension agrees, else each half's) would itself miss the way: an arc of 170° in one
    span is read whole.
  - What is left is halved while the rule and its 21-point Kronrod extension part by more than 1e-13 of
    `∫|g|` (`props::sharp_cuts`), or by more than the surface's own noise where that is more
    (`props::noise`): the middle one of the second differences of `g` about the rule's ten nodes, 1e-8 of the
    piece apart. A swept thread's walls, whose points are solved for, read to 1e-12 to 4e-11, however
    short the piece: one was cut at 9,431 places for it, and every reading of `G` took them all.
  - A turned face's cuts are its section's own: its `g` at any turn is a combination of five turns'. Any
    other face is probed along five lines across it.
- **A rational net is cut where its spans hide a sharp turn** (`props::cut_where_sharp`, #1770), once a net and
  kept in it: a knot more wherever `unseen` cuts one of its lines, by its cells' own reading, at each knot across and
  midway between.
  Knots put in leave the surface point for point, so its cells, and an offset sheet's, are read as any net's
  are. It is asked only where one weight stands over four times another; any other net is read to the bit as
  before. A prism 20 tall whose side is such a net of weight 1,000 was measured 30% off, its cells' two
  rules both stepping over the turn and agreeing.
- **Known limits**, where a volume or an area may be wrong with nothing saying so:
  - A sharp feature that stands between the five lines is not seen; nor one that leaves a stretch's end and
    comes back to the same place between a rule's nodes.
  - `sharp_cuts` stops at 128 cuts of a line, and at a piece four halvings running have not bettered, and
    the piece is read as it stands.

## A polynomial net's G away from the flux's table is read along its iso curve, the same values to rounding

**Gate:** `step_corpus::nothing_is_read_wrong`.

**A polynomial net's `G` away from the flux's table is read along its iso curve** (`props::Iso`),
the rows across the held parameter read once per node, the same values to rounding (a 91×143
quintic's area in half the time). Gates:
`step_roundtrip::a_net_creased_at_its_stations_is_measured`,
`rational::a_rational_arcs_stretch_is_read_to_its_closed_form` (a 340° band of two rational arcs,
1e-8 off under the ten nodes alone), `step_read::a_foot_just_past_a_joint_runs_at_its_own_rate`,
`step_corpus::nothing_is_read_wrong`.

## A face reaching a pole is integrated along the parameter the pole collapses

**Gate:** `step_read::the_value_a_use_arrives_at_a_pole_along_weighs_nothing`,
`step_read::a_spindle_torus_reads_to_its_closed_form`,
`step_read::a_lens_whose_circle_passes_a_pole_reads_to_its_closed_form`.

**A face reaching a pole is integrated along the parameter the pole collapses**
(`props::integrated`): where a degenerate edge lies in its loop, or a sheet's row is all but
collapsed, `G` is nought at the pole, so the value a use arrives along weighs nothing in the
measure. Its edges' rules are settled stretch by stretch and cut where a pcurve crosses a sheet's
knot line or an area's turning line (on a net, where its normal turns over along the use); a spindle
torus's area is the closed form of `∫|R + r cos v|`. Each use's ends are closed to where its curve
arrives, a hair in, so the region read is the one `sound` judges. A solid farther from the origin
than ten times its size is measured moved to its middle (`props::volume`). Gates:
`step_read::the_value_a_use_arrives_at_a_pole_along_weighs_nothing`,
`a_spindle_torus_reads_to_its_closed_form`.

## A face whose boundary passes beside a pole is integrated as one that reaches it

**Gate:** `pole_measures::a_ball_halved_beside_its_poles_measures_half_a_ball`,
`pole_measures::a_ball_halved_beside_its_poles_has_its_moments`,
`pole_measures::a_cut_past_one_pole_of_a_ball_measures_its_cap`,
`pole_measures::an_ellipsoid_halved_beside_its_poles_measures_half_of_it`,
`pole_measures::a_turned_spline_halved_beside_its_poles_measures_its_half`,
`pole_measures::a_cone_halved_beside_its_tip_measures_its_half`,
`pole_measures::a_horn_torus_halved_beside_its_middle_measures_its_half`; in the solver's suite
`beside_poles::a_halved_balls_claims_are_judged_by_its_true_measures`.

**A face whose boundary passes beside a pole is integrated as one that reaches it** (#1977,
`props::beside_pole`): on a surface turned about an axis (a sphere, a cone, a horn or a spindle
torus, a turned curve, or one's image under an affine map) whose face's edges come nearer the axis
anywhere than a thousandth of the farthest they reach from it (`BESIDE_POLE`), `G` is gathered along
`u`, whether or not a degenerate edge is laid there. A curve passing a pole `d` off turns half round
it in `u` in some `d` of its length. Gathered along `v`, `G` at the pole is as large as the face and
that turn is a term of the integral; the two readings `settled` compares can both step over it and
agree, and no number of halvings finds what neither has seen. Gathered along `u`, `G` is nought there
and the turn weighs nothing, seen or not. How near the edges come is read in space and between
samples, not off their feet, and each is cut where it passes nearest.

**What a pole collapses on such a surface is `u`**, never read off which way its degenerate edge runs
farther: one laid between two uses that arrive a hair apart, each a few billionths off the pole, ran
twice as far along `v`.

## A solid whose faces do not quite meet measures one volume

**Gate:** `far_from_origin::a_solid_whose_faces_part_measures_one_volume`,
`far_from_origin::a_corner_its_edges_stop_short_of_is_closed_to_its_vertex`.

**The gaps in a boundary are closed before it is measured** (`props::strips`; #993). A face read off
its loops ends at its edges' feet on its own surface, and its neighbour at theirs on its own; a
file's solid has them its tolerance apart, and an open boundary has no volume: a benchmark's part
read 4537, 4568 or 4558 mm³ as its flux was taken along x, y or z, and every such solid's reading ran
with its distance from the origin. So wherever a loop's edges or vertices stand off by more than
`props::LOOSE` (a hundred-thousandth of a millimetre), the ruled strip from each use's image out to
its edge's own curve is measured with the face, and at each corner the triangles out to the vertex;
an edge its faces meet to `LOOSE` is left by both. Both faces' strips end on the one curve, so what
they complete is closed. The corner's triangles turn as the strips do, against the way the face's own
loop goes from one image to the next: turned with it, a corner two edges stop short of was counted
twice, not closed. A solid closed to `LOOSE` is read as it was. Most of the kernel's own are, not
every one: the crossed reverse member's unaligned fit has one edge 1.56e-5 off its faces, and closing
it moved the member's volume by 6.8e-8
(`swept_tube::original_reverse_grid_remains_available`).

**A face beside a gap is measured about its own middle** (`props::middle`): a field constant over a
closed face flows through it as `½ ∮ X × dX` round its edges' curves says, with nothing read over the
face, so only what is left once the field's value at the middle is taken off is. A spline's face
misread at a folded corner then errs by its own size: read about the solid's, one part's volume moved
4.4 mm³ in 4559 with a metre's travel.

**What the gaps can hide is said beside the number** (`props::moments_within`, `face_hidden`): the
volume of a tube along each edge as wide as its gap there, with a ball at each vertex, and, for a face
beside a gap that is itself misread, how far its area by its normal (closed out to its edges) stands
from `½ ∮ X × dX` round them, by the face's reach. It is nought where the faces meet to `LOOSE`.

## Each loop turns as its face's sense says, judged against its measured tolerances

**Gate:** `step_sound::a_face_turned_against_its_loops_is_refused`,
`brep::a_face_thinner_than_its_tolerance_turns_no_way`.

**Each loop turns as its face's sense says** (#993 stage 2, `Brep::turned`, the one rule
`Brep::check` holds a solid to): the outer loop counter-clockwise in the face's parameters about its
sense, each hole clockwise, by the signed area it encloses there — read against the measured
tolerances of its edges and vertices, never the uncertainty the file states (a bound, which on
CADGenBench 240 is 0.02 mm while its edges measure 1e-4). A loop turning the other way is a face
whose stated normal points into the material its own edges bound it on: its sense and its boundary
contradict each other, and which the file meant is not guessed.

## An edge's gap read again is held to its measure and its feet's rounding

**Gate:** `measured_gaps::a_body_checks_against_its_own_measured_tolerances`.

**An edge's gap read again is held to its measure and its feet's rounding** (`Brep::check`,
`topo::regap`): an edge's tolerance is its gap to each face as measured (`standing`, each foot on a
sheet sought from the one before), and `check` reads the gap again at every eighth of the edge from
the line between its pcurve's ends. A foot on a sheet sought from other seeds lands elsewhere by its
rounding, and the gap read there with it: by the rounding of the point's coordinates, `1e-14` of
its distance from the origin, and a share of the gap, `FOOT_ROUNDING` (`1e-9`, the share a file's
tolerances carry as measured, `Editor::measure_step_tolerances`). The tolerance itself is not
widened. Before, benchy's well floor's ring — a section arc's gap to the fitted canal measured
2.6455313802e-6 and read again 7e-16 more — was refused, or not, as the warm starts before it
left the feet. The gate's bodies (a block rounded against a boss's lip, a block split by a creased
wall) check at no tolerance of their own once measured; their readings agree to the bit without the
allowance too, and benchy's disagreement is not reproduced there.

**A vertex's gap to its curve's end is read so too** (`Brep::vertex_off`; gate
`measured_gaps::a_vertex_off_its_curve_as_measured_is_so_wherever_the_solid_is_moved`): a solid
moved has its coordinates rounded again, and the gap read there differs by that. Two rounds of
benchy's band are tangent to each other where they meet on its side, so where their crossing ends is
known only across the tangency, 1.03e-5 from the vertex, which the edge's tolerance says; moved to be
exported, the gap read 9e-16 more than it was measured and the export was refused (slow tier,
`benchy::the_band_with_two_of_its_rims_rounded_is_exported`). A solid moved back from so far that the
rounding out there passes the allowance where it lands is not covered.

## A profile turned about a line off its plane is its meridian turned, or its sheets carried

**Gate:** `turned_off_plane::a_section_turned_about_a_line_off_its_plane_sweeps_its_volume`,
`turned_off_plane::a_section_is_built_clear_of_the_plane_across_and_refused_from_where_it_touches`,
`turned_off_plane::a_splines_poles_past_the_plane_refuse_nothing`.

`build::carried` of a turn (`turned`, #49 item 8). Each circle about the axis meets the profile's
plane in two points or none, mirror images in the plane through the axis square to the profile's, so
a profile clear of that plane is swept by each circle once and its sweep meets itself nowhere. One
that crosses the plane is refused, and one that touches it (its wall there leaves along its own end),
read off its edges exactly and a spline by its poles, halved until they decide (`spline_reach`); so
is a profile square to the axis, which sweeps no volume. Through part of a turn the solid is the
profile's edges carried (`ruled`, a screw of no advance), its two ends the profile where it starts and
stops. Through a whole one it is the meridian revolved: a line level, along the axis or in one plane
with it stays a line; any other is `turned::Line`, a hyperbola's stretch; an arc is a sharp circle's
`turned::Rim`. A spline through a whole turn is refused by name.

## A sliver its tolerances cannot orient turns no way

**Gate:** `brep::a_face_thinner_than_its_tolerance_turns_no_way`.

**A sliver its tolerances cannot orient turns no way** (`topo`'s `sliver`): its area in its
parameters, carried into space at its first corner, no more than its length times the widest
tolerance among its edges and vertices; or every point of each of its uses within twice that of
another of them — two edges of a strip narrower than their tolerance are no farther apart — where
its area in its parameters is no measure (CADGenBench 242's face #75264, a spline's strip some 1e-5
mm wide whose feet wander along its narrow way: read turning one way from the file and the other
from the same edges written again, so the export of the file was refused when read as a given body).
Gates: `step_sound::a_loop_crossing_itself_is_refused`,
`holes_crossing_outside_or_overlapping_are_refused`, `a_band_whose_seam_leans_is_read`,
`a_band_wound_round_a_cylinder_overlaps_itself_only_where_its_turns_meet`,
`tolerances_past_the_geometry_are_refused`, `the_kernels_own_solids_are_sound`,
`a_face_turned_against_its_loops_is_refused`,
`brep::a_face_thinner_than_its_tolerance_turns_no_way`.

## A ring torus is one whose hole is wider than a millionth of its radius; narrower, it is a horn torus

**Gate:** in the solver's suite
`step_roundtrip::a_use_ending_at_a_horn_toruss_pole_a_bit_open_reads_back`.

**A ring torus is one whose hole is wider than a millionth of its radius** (`topo::poleless`):
narrower, it is a horn torus to every tolerance a pole is read at (`pole_at`), its middle a pole the
reader closes a corner at with the pole's degenerate edge and `close_poles` mends, whichever way the
platform's `sin` rounded the radius it was built with
(`step_roundtrip::a_use_ending_at_a_horn_toruss_pole_a_bit_open_reads_back`).

## A net's face is measured cut where its normal turns over, and a foot held on a domain edge runs along it

**Gate:** none yet.

Measures read a net's face cut where its normal turns over along a use (its area factor's kink, a
spindle torus's net crossing its axis), and an inverse curve's foot held on a sheet's domain edge —
the edge standing off its face past it — runs along that edge alone (CADGenBench 246's whole-domain
face read 6.5e-4 over it).

## A B-rep keeps its own invariants behind Editor: private fields, typed ids, certified shells, cached adjacency, and typed provenance

**Gate:** `topo_invariants::editor_maintains_edge_use_counts_and_closure`,
`topo_invariants::shells_and_lumps_are_kept_and_invalidated_on_edit`,
`topo_invariants::cached_adjacency_matches_uses_and_invalidates_on_edit_and_clone`,
`topo_invariants::typed_ids_index_brep_and_editor_and_keep_tables_separate`,
`topo_invariants::face_origin_separates_solid_and_face_without_control_chars`,
`topo_invariants::face_source_history_is_carried_by_booleans_rounds_and_offsets`.

**A B-rep keeps its own invariants** (#1081, `topo`):

- **Private fields behind one writer (`topo::Editor`)**: `Brep`'s tables (`vertices`, `edges`,
  `faces`, `given`, `shells`, `lumps`, `history`) and the measured tolerances (`Vertex::tol`,
  `Edge::tol`) are private, read through slice accessors (`vertices()`, `edges()`, `faces()`, …)
  and typed indexing (`b[v]`, `b[e]`, `b[f]`, `b[s]`). Every mutation goes through `Editor`, which
  checks index bounds, maintains per-edge `(along, against)` use counts (`edge_use_count`,
  `is_closed`, `check_topology`), and only ever measures or carries tolerances from geometry —
  never allowing arbitrary widening to make a check pass (what records a merged point is the
  crate's own). `finish_checked` refuses by those counts first, and `Brep::check` counts the uses
  off the kept adjacency (`uses`); `finish` is the unchecked exit, for sheets and working
  boundaries.
- **Typed ids (`VertexId`, `EdgeId`, `FaceId`, `ShellId`)**: newtypes over `u32` separate the four
  topology tables in every stored link (`Edge::v`, `Coedge::edge`, `EdgeUse::face`, `Shell::faces`,
  `Lump::{outer, voids}`) and index `Brep` and `Editor` directly.
- **Certified shells and lumps (`Shell`, `Lump`)**: a solid of one shell built by `build`,
  `boolean`, `sew`, `rounds` or `pattern` is certified as it is built, on its kept use counts —
  closed (every edge used as a closed manifold's are) and one connected shell, facing out as its
  producer built it — and an open or non-manifold boundary never is. Several shells are nested
  where they are asked for (`query::nesting`: the STEP writer, and `step_read`, which records the
  nesting it judged sound), never on every Boolean. What is certified (`shells()`, `lumps()`) is
  preserved across rigid motions, reflections, affine maps, and compaction, and cleared
  automatically on any structural `Editor` mutation; `Editor::set_shells` refuses shells that do
  not partition the faces.
- **Cached per-edge adjacency (`Brep::uses`, `Brep::edge_uses`, `EdgeUse`)**: computed once on
  first read in a `OnceLock` and dropped on every structural `Editor` edit and `Clone`, so callers
  never rebuild an edge-to-face incidence table on every query.
- **Typed face provenance (`FaceOrigin`, `FaceSource`)**: a face's name is a structured
  `FaceOrigin { solid, face }` with no `'\u{1}'` control character anywhere (a string equals only an
  unattributed name: a dotted join is ambiguous where a key holds a dot), and Booleans, rounds,
  and offsets carry per-face derivation history (`Brep::history`, `Brep::face_source`) in one
  channel rather than ad-hoc side tables. A face of several operands answers to each one's name
  (`FaceOrigin::others`, #1930; what gives them is [booleans.md](booleans.md)'s), which a move, a
  reflection, a B-rep's own file (`swept::dump`) and a renaming keep: `Brep::rename_faces` rewrites every
  name of a face in turn, and two made one are held once (`flush_names::every_name_is_carried`).
