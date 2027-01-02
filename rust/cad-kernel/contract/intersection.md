# Intersection

Part of [the kernel's contract](README.md): where surfaces, curves and points meet: closed forms,
traces and marches, touches, certified roots, and a point read against a face. Read it when you
touch `ssi`, `query`, `meeting`, `zero_set`, `util::isolate`, `util::interval`. Each rule is a
heading that states it; its **Gate** names the tests that hold it, by module and name — in this
crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## Two surfaces are met in closed form by rows of kinds, each turned off by its name

**Gate:** `defined_surfaces::a_pair_form_is_a_row_read_by_kind_and_bypassed_by_its_name`,
`swept_turned::a_leaning_drum_turned_builds_through_its_given_touches`.

**Where two surfaces meet in closed form is read from a table** (#1083, `ssi::FORMS`): once an
affine image is pulled back, one surface found the same as the other and a sheet that is a cylinder
read as its cylinder, `meeting_of` reads rows of (kinds, kinds, way, name, form) in order, and the
first whose form answers is the meeting; a pair no row answers is traced. A row names the kinds it
reads on either side by `Surface::kind` (none is any), so a surface a feature defines
(`Surface::Defined`) is read by its kind as every other is, and one no row names is traced. It reads
the pair as given, or each way round its kinds fit, or the first way alone, as the match arms it
replaced did, and the rows stand in their order, so the meeting of every pair is what it was. Each
row is turned off by its name (`ssi::Recognised`, `ssi::bypassing`, carried to `util::par`'s
workers by `util::bypass`), the pair then read by the rows after it — the touches a sweep's
construction gives (`OwnContact`, `SlidTouch`, `RimHeld`) among them.

## Two spline sheets are searched for a meeting only if their enclosures may meet

**Gate:** `brep::spline_columns_with_overlapping_boxes_keep_their_meetings`.

**Two spline sheets are searched for a meeting only if their enclosures may meet**
(`boolean::separated_nets`): overlapping face boxes alone need not mean the surfaces meet. Bisect
the parameter whose reach (its range times its derivative's enclosure) can take the most of what the
two boxes share of one axis, of those the one of greatest reach — the greatest reach alone halves
parameters along axes the sheets share wholly, and left the gate's own columns, 0.3 apart, unproved
— discarding a box pair only when its outward-rounded point enclosures stand apart by more than the
arrangement's padding. An unbounded enclosure, a box no longer worth splitting, 256 box pairs read
(those discarded counted too) or one still meeting 32 bisections down — where crossing sheets lead
the search, which is given up there rather than followed to the budget — leaves the pair to the
ordinary intersection algorithm; uncertainty never means separation. The proof reads the two nets
alone, so it is made once for every two faces on them. The teapot's rim and lid stand apart despite
their overlapping boxes: projecting a grid onto each other searched for meetings they cannot have.
`brep::spline_columns_with_overlapping_boxes_keep_their_meetings` holds separated and crossing
polynomial sheets to their columns' exact volumes, and two columns sharing a sheet (coincident
spline supports, one net: `ssi::same`) to the one column they make, that meeting read and not
dropped; the volumes hold with or without the proof, so it reads `separated_nets` itself: true of
the separated columns' sheets, false of coincident and of crossing ones and under a padding wider
than the gap.

## A traced pair is seeded where edges cross faces, and a face is searched for curves no edge reaches

**Gate:** `brep::one_closed_intersection_found_does_not_hide_another`.

A traced pair is seeded where edges cross faces; between analytic surfaces `ssi::unseen` then
searches one face for curves no edge reaches (cells proved clear by the signed distance's Lipschitz
and second-order bounds, else beside a known curve, else seeded), refusing what it cannot resolve:
an untraced meeting is never read as none (issue #58).

## A section carried by a slide or a screw is searched for meetings no edge reaches too

**Gate:** `coil_through_rod::the_search_walks_a_coils_tube`,
`coil_through_rod::a_carried_sections_derivatives_keep_within_their_bounds`,
`coil_through_rod::a_coil_united_with_a_leaning_rod`.

**A section carried by a slide or a screw is searched too** (`ssi::searched_over`,
`coil_through_rod::`): its derivatives are bounded in closed form over any strip of `v`
(`ssi::derivative_bounds`'s `blend_bounds`: the sections' rates turned by the carry, and the turn's
own rate at most its angle times the length it turns; lines, circles, ellipses and polynomial
splines), so it is walked against an analytic surface's signed distance — never the other way, its
implicit no distance — over its own patch, `u` and `v` within `[0, 1]`: run on past its ends it
meets what no trace, which keeps to the patch, follows.

## A cone's apex another surface touches there alone is a point met, not a seed

**Gate:** `apex_touches::cones_on_their_apex_at_leans_and_bearings`,
`apex_touches::the_benchs_cones_on_their_apex`, `apex_touches::a_cone_on_its_apex_on_a_rods_side`,
`apex_touches::a_cone_leaning_into_the_block_is_met_along_two_generators`.

**A cone's apex another surface touches there alone is a point met, not a seed** (`ssi::apex_alone`,
`apex_touches::`): where the other's tangent plane at the apex leaves every generator of the nappe
to one side by more than `SHALLOW` (`|A| − R > SHALLOW` in `generators`' terms), nothing is traced
from it, and the search for unseen meetings knows it as a meeting point. The cone's gradient at its
apex is no normal; marched from there, a trace left both surfaces and came back as a loop.

## A spindle torus's pole is a cone's apex, and two double cones at one point meet there alone where no sheets cross

**Gate:** `cone_points::a_lemons_tip_on_a_block_touches_it_there_alone`,
`cone_points::two_lemons_tip_to_tip_at_a_meissner_corner_touch_there_alone`,
`cone_points::two_lemons_tip_to_tip_apart_touch_there_alone`,
`cone_points::two_lemons_tip_to_tip_crossing_have_their_common_part`,
`cone_points::two_cones_are_apart_where_they_cross_along_no_generator`.

**A spindle torus's pole is read as a cone's apex** (`ssi::tips_of`, read by `apex_alone`, by
`apices_held`, where a march ends, and by the search for unseen meetings, each surface's once a
trace): where `r > |R|` its lemon and its outer sheet meet on the axis at `z =
±√(r² − R²)`, each leaving at `β` to it, `tan β = √(r² − R²) / |R|` — the double cone of half-angle
`β` about the axis, as a cone is at its apex. A lemon's tip on a plane that leaves its tangent cone to
one side is the point they meet in alone: the search for loops no edge crosses found the tip of a
Meissner body's lemon on the plane of its neighbour's wedge, 35° off the lemon's axis, and could
trace nothing from it ("in a curve that could not be traced"). **Two surfaces each a double cone at
one point meet there alone where no sheet of the one's tangent cone crosses a sheet of the other's**
(`ssi::cones_apart`): every root of `A + R cos(u − φ) = ±cos β` a double one, by the one reading
(`generator_roots`) and the one bar (`ALIGNED`) `cones_at_one_apex` lays two cones' generators by, so
their tangent cones share no generator but where two sheets touch (#1172). Read apart by the angle
between the axes instead, with a degree's slack (`SHALLOW`), lemons crossing at the tip near a touch
had their common part lost: two of 30° about axes 58° apart shared nothing, one of 20° and one of 40°
about axes 20.5° apart the whole of the second. The bar is a closed form's, so tips laid a touch but
for more than about 1e-9 of an angle are read as crossing, and refused as nearly touching where the
march from them is ill-conditioned. Two lemons of a
Meissner body tip to tip at a corner (30° each, about edges 60° apart, touching along the generator
between them) were marched from the tip along a tangent read off gradients that are no normals
there, and refused as nearly touching at one placing in six; an axis and its half-angles alike
(nearly one cone) are not apart. Two sheets that touch along a generator and cross at second order —
the two lemons' outer sheets, which no face of a lemon holds — are read as apart too: a meeting along
them arrives by a march, refused at the point, never built without it.

## A trace's end gives way in its fit only to a vertex at its own place

**Gate:** `saddle_level::a_saddle_drum_cut_level_through_its_saddle`,
`saddle_level::a_block_touching_a_saddle_at_its_pass_combines_with_it`.

**A trace's end gives way in its fit only to a vertex at its own place** (`ssi::fitted`,
`saddle_level::`): within the march's slack, `16 tol`, of it — a march landing past a patch's edge,
the edge's crossing its end; any other end (a touch, a vertex) is kept beside one near it. **A
seed a search laid inside a face is no vertex** (`ssi::Known::interior`, #1279) and takes no end's
place, however near: within that slack of an end the fit leaves it out. A saddle's tangent plane
meets it in four branches from the touch; at a tolerance of `1e-4` a grid seed stood 13 tolerances
from it, one branch gave up its end to that seed, and the cells either side were joined past the end.

## A trace one smooth cubic is left off is fitted piece by piece between its surfaces' curvature seams

**Gate:** `brep::a_trace_across_a_curvature_jump_is_fitted_in_pieces`,
`brep::an_offset_sheets_trace_is_fitted_either_side_of_a_simple_knot`.

**A trace one smooth cubic is left off is fitted piece by piece between the lines it crosses where
either surface's curvature jumps** (`ssi::fitted`, `Surface::curvature_seams`): a net's knots, or a
swept curve's, of multiplicity its degree less one or more. The meeting turns its curvature at once
there, which no cubic of two continuous derivatives follows but by halving without end; the pieces
join at the crossing's own point, a knot of the degree's multiplicity. A well's transom of splines and lines met by its side wall was
left 7.7e-6 off the transom over two fifths of its length, at a tolerance of 5.6e-8.

**A sheet's offset, and the pipe about a curve, have a seam at a knot of multiplicity one less**
(#880): each stands off along the normal, one derivative less smooth than what it is of, so a cubic
sheet's offset turns its curvature at once at every simple knot. The Benchy's well, its hull's offset
cut by its deck, was left 9.3e-7 off at such a knot, over ten of its body's tolerances, and the
edge said nothing of it. An affine image's seams are its preimage's.

## A trace no cubic is fitted to is given as itself, never as its nearest miss

**Gate:** `brep::a_trace_no_cubic_follows_is_given_as_itself`,
`brep::a_point_is_carried_onto_two_surfaces_that_all_but_touch`,
`brep::a_trace_of_a_folded_offset_stays_on_its_layer`,
`brep::two_knots_an_offsets_trace_crosses_in_one_step_are_each_a_break`,
`brep::a_meeting_ending_at_a_touch_off_its_surface_says_how_far`.

**A fit is offered only where it stands on both surfaces between its points** (`ssi::fitted`, #880),
to the trace's own four tolerances; where neither one cubic nor the pieces between the curvature seams
do, the trace is the curve, on both to rounding wherever it is read. The nearest of the fits was given
in its place and nothing told its caller: a foot's was 5.4e-6 off, two walls' 2.1e-3, and one looped
17 mm away from its trace, each of an edge that said it stood on its faces. **Beside a point of the
trace that itself stands off a surface** — a touch it was carried to, a few tolerances off (#711) — a
fit is held to no less than that: it passes through the point, and none is nearer there. A fit is refined
while fewer of its gaps are off or the farthest of them falls by half, and the pieces break at every seam
the trace crosses, two crossed in one of its steps each a break of its own.
A trace that crosses more such lines than it has steps is not cut at them: the surface is knotted
finer than the trace is read, and no stretch lies between two lines for a piece to follow. (A round's
canal on a sheet run on past its seam, 540 lines, crossed 150 of them a step: it was cut without end.)

**A trace of an offset sheet is read on the layer its points are on** (`Traced::feet`), as one of the
sheet itself is: an offset by more than its sheet's radius folds over itself, and the sheet's foot nearest
a point of it is another layer's. Read from that, a hull's two inner sides' offsets met in a trace that
began 0.25 off its own first point.

**A trace whose end was carried off its branch is eased onto it** (#1972, `ssi::Eased`, gate
`grown_over_an_edge::a_boss_whose_meeting_ends_off_its_branch_is_grown_as_fast_as_its_neighbours`).
Beside a touch a branch's end is carried to the vertex the two surfaces cannot tell it from
(`Known::end`), some `D` along them, a thousand tolerances and more, and every point read between is
pulled back onto the branch: the curve turns a corner at the vertex, and no cubic follows it. A point
`s` from the touch and `d` off the branch stands off the surfaces by about `s d` times how fast they
part, so the curve need not turn there: it comes to the vertex off the branch by `D (1 - w)⁴`, `w` the
part run of the longest stretch whose points keep within a fit's reach. Only where the trace as it
stands has no fit, and only at an end where the surfaces stand under `SHALLOW`. **However short, that
stretch crosses from one branch to the other over the rise between them**, up to the tolerance itself
(`boolean`'s `leaves`); where that is more than a fit's reach the fit is held there to the rise, and
never past `Tol::both`, past which no end is carried. Given as itself, the trace was right and slow:
each crossing with it is isolated by distances from both its surfaces, a swept wall's sought each time,
and a body took 24 million of them where its neighbours take 80 thousand.

**Where its surfaces all but touch a trace is carried onto both along the normal they share**
(`Traced::projected`): under a sine of 1e-4 the two ways onto them are one to rounding and the least
move has no two to solve for, so the point was left where it was guessed, 2e-7 off both. Only where
both distances ask for one move, to a tenth: where they differ the surfaces stand apart there, a
touch short by a few tolerances, and the mean of the two is on neither. And only for a trace that is
itself the curve (`Traced::kept`). A march's probe is told it can stand on no point there, by which a
round's spine ends where its sides come tangent (in the solver's suite, slow,
`benchy::the_hull_is_widened_by_one_number`), and a trace is fitted as its march read it
(`Traced::fitting`): read along the shared normal by the fit alone, the stubs a march leaves beside a
touch ran on along it, and a band's pieces did not close
(slow, `spline_bands::a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met`).

## A near-contact the unseen search cannot resolve off either face is clear, not refused

**Gate:** in the solver's suite `countersink::a_face_is_clear_only_off_it_and_away_from_its_edges`,
`countersink::a_countersink_beside_a_counterbore_is_built`,
`countersink::a_near_contact_within_both_patches_is_still_refused`,
`countersink::a_surfaces_points_within_a_ball_reach_no_farther_along_it_than_said`.

**What it cannot resolve off either face is none of theirs** (#961, `Located::face_clear`): the
search keeps to the face's box of parameters, grown past its edges (a cone's past its apex, onto the
other nappe), and to the box every face on the two surfaces fills, so it reaches where both surfaces
run on past the faces; a cell down to the leaf whose every point — within its reach of its middle,
and of that point's foot on the other surface — stands off one of the two faces is answered clear
and never refused. Off a face means outside it (`face_place`) with every edge of its loops (a seam,
an apex) farther by its box than the surface's points within that ball reach along it
(`ssi::disc_reach`, each kind's bound argued by a path in its comment; none where the ball crosses a
tube or reaches an apex or an axis, or a horn's or a spindle torus's other sheet): a near-contact
beside a face's edge is held to it and refused as before, and so is one within both faces, and any
near-contact of a meeting over boxes (`meeting::meet`), which has no faces. A countersink beside a
counterbore, whose cone past its apex came within 4e-7 of the wall's cylinder run on below the
floor, was refused so; `tests/countersink.rs`'s `a_countersink_beside_*` hold the part to its closed
form, centred by the wall, turned and turned over, against a cylinder and a drafted wall's cone;
`a_near_contact_within_both_patches_is_still_refused` holds the same near-contact, met over boxes
that hold it, refused; and `a_face_is_clear_only_off_it_and_away_from_its_edges` the rule at a
face's edges and a cone's apex;
`a_surfaces_points_within_a_ball_reach_no_farther_along_it_than_said` holds each bound to seeded
points and their paths.

## A turn's torus is read whole, its lemon and its poles included

**Gate:** in the solver's suite
`countersink::a_surfaces_points_within_a_ball_reach_no_farther_along_it_than_said`,
`brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams`.

**A turn's torus is read whole, its lemon and its poles included** (#996). A spindle torus (`minor >
|big|`, a section clipped where it reaches its axis) has in each meridian half-plane two circles of
its tube's radius, about `±|big|`: its outer sheet and its lemon, which meet at the two poles on the
axis (a horn's touch there, a ring's second lies wholly across it). A point's distance from a
surface of revolution is its distance from the meridian in its own half-plane, so a ball about a
point farther than its radius from the other circle holds points of its own sheet alone, and
`ssi::disc_reach` gives every torus the ring torus's reach there (`minor ≥ 2r`, `ρ ≥ 2r`): a
near-contact on the lemon past a turn's clipped arc, where a leg's cylinder runs on tangent to the
torus's continuation, is clear of the turn's face and no longer refused as unresolved. The search's
derivative bounds over a strip of `v` (`ssi::derivative_bounds`) are the parallels' own, `|big +
minor cos v|`, which vanish at a pole: read as the widest parallel's, a strip beside a pole, all one
point, was halved along `u` until the search's four million cells ran out.

## A plane through a torus's axis meets it in its meridian either side, two circles in closed form

**Gate:** `brep::a_plane_through_a_toruss_axis_meets_it_in_its_meridians`; in the solver's suite
`brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams`.

**A plane through a torus's axis meets it in its meridian either side**, two circles in closed form
(`ssi::intersect`, as a plane through a cone's axis holds its generators): a turn's caps stand in
such planes, and traced, each cap took its circles in two marches of 100 000 points, a quarter elbow
and its two legs 3.3 s, now some 20 ms.

## A meeting the unseen search finds off either face is not traced

**Gate:** in the solver's suite
`brep_export::a_turn_a_near_miss_off_its_legs_is_the_tangent_turn_or_built_with_its_step`,
`brep_export::the_fixtures_elbow_cored_and_flanged_is_built`.

**A meeting the unseen search finds off either face is not traced** (`ssi::unseen_beside`): a curve
through it lies outside the faces or crosses an edge into them, where that edge's crossing seeds it,
and traced it was a march of a hundred thousand points no face kept (a tube a ten-thousandth inside
its leg, crossing the leg's cylinder run on under the seam, seconds a build).
`brep_export::a_turn_a_near_miss_off_its_legs_is_the_tangent_turn_or_built_with_its_step` (δ either
way by decades from 1e-8 to 1e-2, two, three, five and seven of each decade from 1e-8 to 1e-6, and
the issue's document, its radius left to its ends' hints: the tangent turn at the tube's radius
within the reach, the step past it, each to its closed form within the tolerance's band over its
boundary) and `the_fixtures_elbow_cored_and_flanged_is_built` (the issue's document cored by a bent
passage of radius 17 and flanged at each end, to its closed form) are the gate.

## A crossing no curve leaves is the whole of the meeting there

**Gate:** `grown_over_an_edge::a_boss_leaning_across_an_edge_is_grown_to_the_points_within_reach`,
`grown_over_an_edge::a_boss_whose_plane_passes_a_corner_cut_off_the_wall_is_grown`.

**A crossing no curve leaves is the whole of the meeting there** (`boolean`'s `traced_meeting_with`,
#1914): a patch may come to the other face at its corner alone, as the wall a leaning boss's foot
sweeps does to the planes beside the vertex where the boss crosses the block's edge. An edge's
crossing seeds a march there, both ways off the patch, so no curve is laid. The search for unseen
meetings knows curves only, found the corner again, and was refused ("in a curve that could not be
traced"). Two things hold it:

- a meeting found where a surface runs on past its patch's edge is none of the patch's
  (`ssi::unseen_beside`): held to the patch as a march is, by `Tol::flat`, and the cell halved;
- one no march leaves is an edge's crossing already seeded where it stands within `Tol::near` of it,
  or where every point between them is on both surfaces and both patches by that same reach. It is
  known from then on, and the search goes on for the rest. Any other is refused as before.

**So is an edge's crossing past the face, on both patches** (#1950, `Crossings::past_face`). The search
walks each face's patch, and a union before may have cut the patch's corner off the face: the crossing
there is read outside it, seeds no march, and stood nowhere for the meeting found to be told by. It is
kept, and the meeting found at it is known as at any other. The plane of a boss's end, passing the
corner of the wall the boss's foot sweeps, met that wall at the corner alone, and the body was refused.

## A march that steps across a touch on a face's edge ends at the touch, not where it landed

**Gate:** `grown_over_an_edge::a_boss_leaning_square_across_an_edge_is_grown`,
`grown_over_an_edge::a_boss_leaning_square_across_an_edge_is_shrunk`; in the solver's suite
`rim_rounds::rounds_that_cross_at_a_corner_are_built_on_either_cap`.

**A march that steps across a touch ends at the touch** (#879, `ssi::trace_beside`). Two rounds
tangent to one face meet in a curve that ends where both touch it, a point where the two surfaces
touch and their meeting's branches cross (`ssi::touch`); where that point is on a face's own edge (a
corner's round ending at the side a rim's round is tangent to), the far side of the crossing is off
that face, so a step landing there is beside a meeting already known (`Touches::outside`). Such a
step ends the march at the touch it ran across — a touch behind it with a branch along the way it
came — not where it landed: ended past it, the curve ran through that vertex, and traced the other
way round as well, through it twice; an edge laid along it took one passage, the stretch from the
other was never laid, and two cells of the arrangement joined across it ("a shell … kept on one side
… and dropped on another"), or not, as the steps fell — a box's top rim refused where its bottom rim
was built.
**So does one that lands beside a known meeting short of a touch ahead, where that touch stands on
an edge the two cross along** (#1933, `Known::held`, `boolean`'s `touch_on_edge`): one of the
touch's branches is that edge, and near it the two stand as near parallel as beside an edge they
touch along, so the march read as arrived at a meeting already known, a few tenths short of the
vertex its curve ends at. The wall a boss's foot sweeps, grown, touches the boss at the foot of the
boss's seam where the boss leans square to the block's edge, and of the four marches arriving there
one was ended at the touch only where its last step chanced to cross it; where none was, the boss
stood uncut and the body was refused. The edge may end at the touch: a place where the two are
tangent at an edge's own end is a root there though nothing changes sign (`root_near` reads past
each end by the tolerance), and an edge the touch stands on is one of its branches, whatever
directions are read for it at the corner a face's patch ends at. The change of sign is of more than
rounding (`TURNED`, a tolerance either side of it): along an edge the two touch all along the sine is
rounding alone, and a ball's wall rolled on to a rib's round off its side was ended nowhere a branch
crosses (`seam_ends::a_foot_whose_ball_stands_on_a_ribs_round_at_its_low_end_is_rounded`).

## A touch past a patch's edge does not end a march on that patch

**Gate:** `grown_over_an_edge::a_boss_leaning_a_hair_past_square_is_grown`,
`grown_over_an_edge::a_boss_leaning_a_hair_short_of_square_is_grown`.

**A touch past a patch's edge does not end a march on that patch** (#1950, `ssi::trace_landing`): the
meeting there ends where it crosses the edge. Sought over the patch, the touch is held at the edge's
nearest place to it, and a march ahead of it, the two surfaces nearly parallel, ended there. Held so, the
two still meet there at a sine, which says how far past the edge the touch is; on the edge itself they
are parallel, and the march ends at it as at any other. Past it by more than `ON_CURVE` tolerances, with
another vertex ahead nearer than it, the march goes on by `∇a × ∇b`, however small, to that vertex; it
ends at it where its heading passes it, and comes to it by halves of the way. The wall swept from the
foot of a boss leaning a hair off square touches the boss past the wall's own edge, and their meeting
crosses that edge `0.04 δ` from the corner the edge ends at.

**A touch a hair past a patch's edge is read over that patch** (#1972, `trace_landing`'s `touch_at`,
gate `grown_over_an_edge::a_boss_whose_touch_stands_a_hair_past_the_walls_edge_is_grown`). Sought over
the surface that runs on past the other's edge, a touch a hair past that edge settles by height alone
anywhere about it, and past the edge the other runs straight on, where no second order reads the two.
Where the place found has none to read and stands off the other's patch, the touch is sought over that
patch: it is held to the edge, and its branches are read. Taken from the first alone, the boss `1.9e-4`
off square had no touch: its march was refused as shallow, and the search that follows a refusal read
the near touch as a stretch of its own, 0.015 long (`meeting::marched`), the two branches beginning at
its far end, and the body did not close. Only off the patch: two flanks that are one surface but for a
rounding read no touch over the first, and over the second one read in that rounding left a spline and
its hub undecided (in the solver's suite, `contact_claims::a_spline_and_its_hub_of_one_profile_are_clear`).

**A touch is the edge's end where the edge's two crossings beside it are one** (`Known::end`,
`boolean`'s `at_an_end`): by the edge's rise off the other surface, and not by how far the touch stands
from the end ([booleans.md](booleans.md), "Two crossings of a surface the edge leaves between are
two").

## A definite touch is alone by its own orders, not by the faces' size

**Gate:** `touch_curves::a_rims_round_crossing_a_blends_foot_touches_it_at_a_point_alone`,
`meeting::a_cylinder_laid_across_a_surface_from_outside_touches_it_at_one_point_alone`; in the
solver's suite `rim_rounds::a_rims_round_crossing_the_foot_of_a_lugs_blend_is_built`,
`rim_seams::a_corner_too_nearly_tangent_to_round_is_said_by_its_faces`.

**A definite touch is alone by its own orders, not by the faces' size** (#996 §3, `Touches::alone`,
`ssi::alone_over`). Where two faces touch at a point and `ssi::touch`'s `Q` is definite, nothing
within its radius `2 SHALLOW / λ` (`λ` its least bend) — where a trace cannot follow the two and the
search for unseen meetings cannot part them — meets but the point, so long as the higher orders keep
what the second says: `b`'s distance along `a` grows from its own at the touch the way `Q` turns it,
by at least `¼ λ ρ²`, on rings about the touch from its radius in to a 256th of it, its samples
closer than that growth lets the distance fall between them. From its own: the two are found to
touch within some tolerances of nought, and a loop they cross in within that (a side turned `3e-4`
off a lobe, 5e-7 inside the round's torus over 7e-3) is the touch
(`rim_seams::a_corner_too_nearly_tangent_to_round_is_said_by_its_faces`, built at `3e-4`). Shown,
the touch is read alone and the search passes it, however small the faces beside it — an
arrangement's (`Touches::alone`), and `meeting::meet_with`'s past the touches its critical set
found, which before found each again, traced nothing from it and refused the meeting; not shown, it
is not. Before, a touch was read alone only where its radius was under a twentieth of the smaller
face — a rule for the crossing touch, whose branches are asked after twice the radius out on both
faces, and kept for it — so a rim's round on a short side, a cylinder crossed square with a wide
blend's cylinder at the point where the blend's foot crosses the round's tangent line (`2 SHALLOW ·
8 = 0.28` beside a face 5.5 across), was refused: "a cylinder and a cylinder meet … where no edge
crosses, in a curve that could not be traced" (CADGenBench fixtures 104 and 122). Gates:
`touch_curves::a_rims_round_crossing_a_blends_foot_touches_it_at_a_point_alone` (the round's bar cut
from a wall going on into a blend 8 to 40, rounded 1 to 3, the touch on its face's edge and inside
it, turned and mirrored, to the closed form at 1e-9),
`meeting::a_cylinder_laid_across_a_surface_from_outside_touches_it_at_one_point_alone` (a cylinder
laid across a cylinder, a cone, a ball and a torus, crossed 90° to 25°) and
`rim_rounds::a_rims_round_crossing_the_foot_of_a_lugs_blend_is_built` (the issue's plate, rounded 1
to 3, either order, mirrored, to its accounted volume).

## A traced meeting is one curve, on both surfaces, keeping its turns

**Gate:** `brep::a_trace_keeps_a_sharp_turn_at_its_end`,
`brep::a_trace_is_fitted_through_one_seed_a_place`; in the solver's suite
`object_builder::a_sharp_rims_fan_builds_at_the_displays_samples`,
`flat_faces::an_end_mill_turned_cuts_a_ring_groove`.

**A traced meeting is one curve, on both surfaces, keeping its turns** (`ssi::trace_beside`, #684
E). A march ending at a patch's edge or a touch drops the points crowding that end (within a quarter
of its step `h0`) only while the chord from the point kept before them to the end passes within
`tol` of each, so a turn sharper than `h0` near an end is kept, not cut to a chord
(`drop_crowding`). Its fit is accepted near every traced point and then on both surfaces between its
points, to the trace's `tol`, refined where it strays for as long as that leaves fewer gaps off
them; where it does not (a gap narrower than the trace's noise, whose splitting crowds the cubic's
points and makes it wiggle the more) the fit with the fewest is kept (`fitted`). Of two traces, one
lying along the other — its ends within two marches' slack — is that meeting traced again from a
seed the first left unrecognised, and only one is kept, before either is fitted: the one reaching
farther, else the one whose longest step is shorter (`distinct`).

**It is fitted through one seed a place**: a seed within `tol` of one taken is that vertex again and
is passed by. Each is placed along the trace only to its search's width (1e-8 of a step), and two a
hair apart placed apart were both interpolated, the cubic magnifying their rounding into a swing out
along the meeting and back, on both surfaces all the way (a ring groove's floor ran 0.17 mm past its
corner, a crossing seeded again 4e-14 off it by another face's edge:
`brep::a_trace_is_fitted_through_one_seed_a_place` and
`flat_faces::an_end_mill_turned_cuts_a_ring_groove` are its gate).
`brep::a_trace_keeps_a_sharp_turn_at_its_end` (a V of apex radius 0.003 mm, 0.03 mm from the sheet's
edge, against an `h0` of 0.2) and `object_builder::a_sharp_rims_fan_builds_at_the_displays_samples`
(`vthread.sv` at the page's samples, which each of the three builds alone) are the gate.

## A march stepping across a touch ends there, and its other branches are traced from the touch

**Gate:** `brep::a_trace_stepping_across_a_touch_ends_there`,
`brep::a_groin_vault_is_four_vaults_meeting_at_the_crown`,
`traced_touches::vaults_of_unequal_radii_meet_at_their_crown`,
`traced_touches::vaults_crossed_aslant_meet_at_their_crown`,
`traced_touches::a_fitted_sheet_and_a_vault_meet_at_their_crown`,
`traced_touches::a_march_ends_at_the_touch_wherever_its_steps_fall`.

**A march stepping across a touch ends there** (brep-bench's nurbs/groin-vault): where two surfaces
touch and their meeting's branches cross, a step of the meeting's scale lands either side of the
little disc where they stand nearer parallel than a trace follows, and `∇a × ∇b` turns about between
its ends. A touch found there along the march's branch (`touch_near` from the chord's point where
the two sines' sizes say it vanished) ends the march as one arriving at a touch does, and the
branches no curve has arrived along are traced from it. The Boolean pools where traced curves of one
meeting end at one another (`boolean::ends_met`), the touch a vertex its half-branches share.
`touch_near` is settled by a step a thousandth of `tol`, or one within a tenth of it no longer
shrinking, its differences' rounding (the crown at a `tol` of 1e-9 cycled through steps of 1.3e-11).
`brep::a_trace_stepping_across_a_touch_ends_there` and
`a_groin_vault_is_four_vaults_meeting_at_the_crown` are the gate, their arcs raised to quartics (the
case's own are read as circles, and its vaults meet in closed form: topology.md, "A profile's
spline that is a circle's arc is that arc"), and `traced_touches::` holds it off the right-angled vault (#716): vaults of unequal radii at one crown height, crossed at
60° and 35°, one a fitted sheet, each common to its closed form, and one seed's march begun at
places along each half-branch through more than its step, some stepping across the crown and some
landing beside it.

## A touch's every half-branch is traced, whichever march first met the touch

**Gate:** `traced_touches::two_touches_on_one_meeting_are_each_found`.

**A traced curve arrives along the half-branch nearest the way it leaves the touch, and no other**
(#716, `ssi::queue_branches`). Two branches crossing at a small angle each lie within the reach a
curve was read as arriving along the other by, so one was never traced: a vault of two ribs under a
plain one, its branches 33° apart at each crown, lost both curves between the crowns, and the common
was refused with a shell kept on one side and dropped on the other. **And a touch first met by a
march from another touch is left along its own other branches** too: the touches are queued as they
are met, once each, until none is left, not once when the seeds run out.

## A march steps no farther than to where the two would be parallel, and never runs through a touch it cannot read

**Gate:** `degenerate_touches::branches_tangent_at_a_touch_are_refused_not_run_through`,
`degenerate_touches::two_touches_within_a_step_part_the_meeting`,
`degenerate_touches::a_dip_a_step_passes_over_is_seen_from_its_knots`,
`degenerate_touches::a_touch_along_a_curve_is_not_stepped_over`,
`degenerate_touches::a_curve_ending_at_a_touch_is_not_carried_on_to_the_next`,
`degenerate_touches::a_block_under_the_sheet_cut_level_is_right_or_refused_for_the_touch`.

**A step is no longer than the way to where the sine the two meet at would vanish** (#717,
`ssi::trace_landing`), at the rate it falls along the march: by the last step, and by a difference
at the point where that shows it falling. A step past that place may have run across a touch whose
branches are tangent there, where `∇a × ∇b` comes to nothing and does not turn, or across two, where
it turns twice; one as long arrives at the first and is read there. Where `∇a × ∇b` has turned and no
touch is found, the step is halved down to the least, and the meeting then refused as shallow: it
was carried on through as one curve, met by the others at no vertex. (Beside a double
cone's tip a gradient turns about with no touch, and the march goes on:
`cone_points::a_lemon_along_a_rods_wall`.) **And it goes on where the two stand well apart at the
least step**: over one so short a normal turns through less than a whole step's turn (`STEP_TURN`),
so two parallel within it meet at no more than that at its ends. The crossed tori's sheets turn about
at their creases meeting at 40° to 90°; refused there, the meeting was read by the fallback, five
times slower, and their cut's mesh came out open (`swept_tube::the_crossed_members_combine`, slow
tier; `degenerate_touches::a_march_round_a_hairpin_on_a_crease_is_not_refused_as_a_touch`). **A traced curve that still
runs through a touch another march found is parted there** (`parted_at`), and one that ends at a
touch is not carried on to the next touch along (the rule for a march stopped short of one took it
there, over the first).

**A touch of a higher order than the second is read as none** (`touch_near`): towards one Newton
goes a part of the way a step for ever, the slope falling to `(1 − 1/m)^m` of itself, and four such
steps running say so. Settled by height on the way — along a branch no step rises — a touch was read
a thousandth of a sheet off, with the branches its form has there and not at the touch. The refusal
says it (`Shallow::osculating`), and is still read past by the one fallback, which builds some of
these. **Where the arrangement then does not close, the refusal is the touch's**, its surfaces and
its point (`boolean::blamed`), not "a bspline's pieces do not close", nor two faces that "coincide
along" an edge laid beside it.

**And no step passes over a sheet's detail finer than itself unread** (`ssi::detail_passed`): between
two places the surfaces' angle is level, two touches, or a tangent one, within one step leave no
trace at either end of it, and a dip a five-hundredth of its sheet wide was run through. The sheet's
knots say where its detail is: a step past any of them is read at each and in the middle of each
span between, its own ends' among them, and shortened where the way `∇a × ∇b` faces has turned about
there, or fallen to under half what it is at the step's ends. One knot is enough: a touch along a
curve square to the march, on a knot, was run over by a step past that knot alone. The step a march
leaves a touch by, and the one to a touch found ahead of it, are read whatever they pass: the search
settles on either of two touches a step
holds, and the march ends at the nearer.

**A touch is settled by height only where the two stand nearly parallel** (`ssi::touch_near`, within
`SHALLOW`): the height Newton's step changes, `½ |g · δ|`, is nothing along a saddle's branch however
far the touch is, and one was read where the two surfaces cross at twenty-six degrees.

**Not yet**: tangent branches are refused, not traced.

## A touch's half-branch that leaves the faces while the two still touch along it is traced to their edge

**Gate:** `touch_branches::a_touchs_half_branches_into_a_sheets_run_on_trace_nothing`,
`spline_bands::a_band_shrunk_is_its_operands_shrunk_and_met`.

**A half-branch leaving a touch is stepped out only over the faces** (#1161): a march from a touch
steps out along its half-branch, doubling, until the two part beyond `SHALLOW`. A step-out that lands
off either patch (a sheet run on past its edge, `Surface::off_patch`) or out of the box while the two
still stand that near parallel has left the faces: the half-branch is traced up to where it leaves
them, bisected, and is a curve only where that point stands farther from the touch than the two can
be told apart at (`Tol::on_meeting`); else nothing, and no refusal. A blend narrower than a step
about its touch (a band's corner shrunk) holds a piece of each half-branch that way; a touch on a
patch's edge, whose half-branch leaves at once, holds none. Two rounds of one radius on one floor, each a sheet run on into the floor past its foot,
touch where their feet cross; one half-branch runs up into the corner and the other three into the
run-on, where the two are one plane, or a round on its own foot. Stepped out there to sixty-four
steps, the trace refused the whole meeting as shallow, the corner's curve with it (#3DBenchy's well,
its aft round on its side round); or, where a run-on parts from the round it touches at last, took
that point 3 mm off for its curve's second (a round of 0.6 on the stern touching the top edge of the
aft round of 1 there). The gate traces the corner within a box about it and within one wide enough
to hold the sixty-four steps, each the Steinmetz diagonal alone.

## A touch is held at a vertex it cannot be told from

**Gate:** `touch_branches::a_touch_is_held_at_a_vertex_it_cannot_be_told_from`,
`traced_touches::a_fitted_sheet_and_a_vault_meet_at_their_crown`.

**A touch's place is a vertex's within the meeting's reach of it** (#1161): `touch_near` settles a
touch by height, its place along the way the two curve nearly alike fixed only to the slope's
rounding. A seed where a face's edge crosses the other (on both within `Tol::flat`) and within
`Tol::on_meeting` of the touch, at the sine the two meet at there, cannot be told from the touch: the
touch is read there, so the curves leaving it end at the vertex the faces' edges end at. Read 4e-6
along a tangent edge from its vertex (the top edge of a round of 1 tangent to a stern a round of 0.6
is tangent to as well), the curve leaving the touch passed beside the vertex, and the face's cut did
not close. The gate seeds the corner of two rounds on one floor 1e-5 along the floor from their
touch: the curve passes through that seed. Only a
seed a face's edge gave is a vertex (`ssi::Known::interior`, #716): one a search laid inside a face,
a sheet's grid or the search for unseen meetings, holds no touch. A fitted vault's grid had one
2.4e-4 along the other vault's crown line, and the crown, found to 1e-12, was moved there.

**A curve that ends beside a known meeting, short of a vertex the two touch at, is carried on to
it** (`trace_landing`'s `corners`): two rounds of a rim's two walls are each tangent to the ledge the
rim stands on, so they touch where their feet cross, and the mitre between them ends there. The seed
at that vertex stands beside the feet, a meeting known, so none is traced from it; and it was
forgotten, so the mitre's march, ending beside the same feet, stopped 3e-3 short of the corner, cut
neither round, and the union was refused ("a shell of the arrangement is kept on one side of a
cylinder and dropped on another"). It is remembered as an end alone, its other branches the feet
themselves, and only along a branch of its own. Two rounds rolled on one bar meet at the corner
without it; it is held by the solver's slow tier, `benchy::the_hull_is_widened_by_one_number` and
`benchy::the_sheer_is_raised_by_one_number` (the 3DBenchy's gunwale, the rims of its side and its
bow over the round under its brow).

## Near a degenerate edge the face's parameters decide where a point is

**Gate:** `swept_apex::behind_a_point_is_outside_the_tool`.

**Near a degenerate edge the face's parameters decide** (`Located::face_place`): within the
near-edge reach of a pole or an apex every edge of the face meets in space, so the side of the edge
nearest in space is no reading of where a point is — a point of a cone's other nappe just past its
apex was read beside its seam, in the face — and the winding of the loops drawn in the parameters
says. Gate: `swept_apex::behind_a_point_is_outside_the_tool` (every point of a cone and a spindle
torus its own foot, every point past the apex off the face, the tool's material behind its point the
distance to the apex, and behind it and beside it the distance to the face's own nappe).

## A point is read against a face by one drawing of its boundary

**Gate:** `brep::a_point_is_placed_right_beside_an_edge_that_bends_both_ways`,
`brep::a_small_ball_beside_a_slant_cut_bars_edge_is_combined_right`,
`waves::a_tool_beside_a_wavy_wall_is_cut_as_the_wall_stands`.

**A point is read against a face by one drawing of its boundary** (`query::Outline`): each edge cut
in chords until every chord's middle, its quarter and every mark of the edge's curve it spans
(`Curve::marks`, [geometry.md](geometry.md)) lie within a bar of the edge in space, carrying
its `sag`, how far a chord strays there at most. (At a mark, within the edge's own distance off the
face where that is more: no chord on the face comes nearer.) The middle alone says nothing of a chord across a
stretch that bends one way and then the other, its middle on the edge wherever the rest of it
stands: a bar sawn aslant had its wall drawn 0.03 of its radius off the cut, and a point between the
two was read out of the solid it was in, so a small ball there was combined with the bar as if it
stood on the other side of its wall, a wrong solid and nothing said (#699 E). Nor do both say anything of
a curve that comes round with the halving: a rim of sixteen waves was drawn as the line its every
sixteenth stands on, and a tool in the open beside a wave came back as material (#993). Its winding says
inside only for a point clear of every edge by more than the sag; nearer, the side of the nearest
edge says (`Located::face_place`, and `boolean`'s `reading`: a piece's inner points, a hole's host).

## A face's outline is drawn once to each fineness

**Gate:** `swept_general::an_outline_is_drawn_once_to_each_fineness`.

**A face's outline is drawn once to each fineness** (`Located::finer`, #1041): a point nearer the
trims of a folded sheet than the face's first outline tells apart is read against a finer one, on a
ladder of bars each half the last, each rung drawn the first time it is asked for and kept with the
face. A point is read against the first rung at least as fine as its clearance asks, a function of
the face and that clearance alone, so no reading depends on what was asked before. Drawn to each
point's own bar, one fan's face of the hypoid gear, an edge of it cut in 2¹⁵ chords, was drawn whole
some two thousand times to bars alike to their ninth digit, and the cut ran out of the budget its
chords are counted against; it is cut in 0.3 million chords, where it took 14 million.

## A seam is read by its sides only where the point is beside it in the face's parameters

**Gate:** `bored_block_grown::a_bore_small_or_shallow_beside_its_growth_is_measured`;
`step_kinds::a_face_on_a_sheet_covering_its_points_twice_is_the_one_the_solid_needs` holds the
reading beside a seam.

**A seam is read by its sides only where the point is beside it in the face's parameters**
(`Located::face_place`): near an edge in space, a point is read by the side of the edge it stands
on in the face's parameters; near a seam in space is not near it there. Round a cylinder as thin
as that reading's reach every point is near its seam, and the point opposite it, half a period
from each of its uses, was read beside neither and out of the face: a block bored 2e-5 across was
refused, its bore's rim read off its wall. Farther than a quarter period round from every use of
the seam, the winding of the loops, which run along both, decides.

## Near an edge in space is not near it on a wall folded nearly flat

**Gate:** `raster_moves::an_end_mill_fed_down_a_ramp_and_up_again_cuts_what_it_passes_over`.

**A point is read by the side of the edge nearest it only where the way to it in the face's parameters
stays by the point** (`Located::face_place`, #931): on a sheet, and on a round surface's image, that
edge may stand on the other leaf of a fold, and there the winding of the loops decides. The oblique
wall a mill's rim makes, fed 0.1° down, is 6 mm across and 0.01 thick. An ellipse on its one leaf was
read inside a face on its other by the rim a hundredth away, and the face's pieces did not close.

## A face is held on every branch of its surface's periods its loops reach

**Gate:** `many_turns::a_wall_of_more_than_a_turn_is_read_all_the_way_round`,
`many_turns::a_boolean_on_a_wall_of_more_than_a_turn_is_its_closed_form`;
`seams_aslant::a_wall_with_a_leaned_seam_holds_every_point_of_itself` and
`seams_aslant::a_rod_wholly_in_a_wall_with_a_leaned_seam_is_in_it` hold a wall a turn wide at each
height whose seam leans (a helical gear's bore, patterned from its sector).

A wall may run more than a turn about its axis in its parameters: what a bar screwed four turns past a
rod leaves of its side runs three and a half. A point's parameters are known up to the period, so one
within the loops on one branch may lie outside them on the next. `Located::wound` reads the loops'
winding on each branch their box reaches, where that box is longer than the period; one no longer is
read once, on the branch nearest its middle. Read there alone, 455 of 1,600 points a hundredth beneath
the rod's side stood on the wrong side of it: a pocket sunk where the solid is was read outside it and
the rod handed back whole, and a slab's cut was refused, a shell "kept on one side of a cylinder and
dropped on another" (#699).

## A cone's or a torus's face is read at both feet of a point

**Gate:** `across_axis::a_lemon_is_read_past_the_apple_it_is_trimmed_from`,
`across_axis::a_frustum_is_read_from_beneath_its_apex`

A point has two nearest places on a cone or a torus, one each side of the axis (`Surface::feet`), and
`Surface::inverse` answers the nearer. A face may be trimmed away from that one and hold the other: the
lemon a spindle torus's inner sheet makes, the frustum on one side of its apex. `Located::nearest_feature`
asks for the face at the nearer foot, then at the other, and only then of its edges. Asked at the nearer
alone, points beside a lemon 8 long were read from the ends of its seam, up to 3.1 too far (#699). Both
are closed forms, so they are read afresh where a path of points is read (`nearest_warm`).

## A place is read from no warm start: a point is in or out of a face by where it lies, whatever was read before

**Gate:** `swept_general::a_point_of_a_face_beside_its_walls_fold_is_read_where_it_lies_whatever_was_read_before`.

**A place is read from no warm start** (#1038, `Located::face_place`, `Located::uv`,
`query::on_bounded`): a point's foot on a face's surface is Newton's from the parameters in hand
(the face's middle, or the nearest edge's point) where that stands within the tolerance of it; else
the nearest of that, the foot in hand and the surface's own foot read cold
(`Surface::inverse_cold`: a wall's, a swept section's and a sheet's search from no foot found
before), taken on by Newton from where it stops while it comes nearer; and, where that is still off
the point at a foot where the surface's rates run parallel (its area factor within `HALF_READ` of
nought, a fold's or a pinch's), the nearest of it and of Newton's from each point of a 7×7 grid
over the face's parameters, each taken on likewise — the first among equals. (Off the surface at a
regular foot, that foot is the point's.) So a point is read in or out of a face by where it lies,
whatever the thread read before: beside a wall's fold, Newton from the fold rail's own point stalls
there (the rates parallel) and was accepted within a millionth of the wall's size, the side then
read by rounding, and the wall's warm inverse read one point of the hypoid's flank in its face or
out of it by what was asked before (the gate: the exact meeting of the toe's fan and flank, 4
tolerances and more inside both faces, read in both cold and after the flank's inverse is asked
elsewhere; before, read out 24 and 4 tolerances inside the fold rail).

## A point's distance from a solid is signed by the face or the edge it is nearest

**Gate:** `signed_near::a_box_reads_its_distance_signed_by_its_faces_edges_and_corners`.

**A point's distance from a solid within a reach is signed** (`Located::signed_near`): the nearest
of each face's foot that lies in the face (`face_place`, the face's own drawing of its boundary)
and each edge's nearest point, each within the reach; a face's foot signs it by the face's outward
normal, an edge's (or a corner's, an edge's end) by the solid's own classification of the point
(`solid_place`), which a point beside an edge reads soundly where the normals of the faces meeting
there disagree. Nothing within the reach is `None`, and a point on the boundary by classification
is `None` too: the reader that asked keeps its own answer. Beside a box's face a quarter in, its
distance is −0.25; half out beside an edge, +0.5; beside a corner the corner's distance.

## A face's foot read along a path is held by the face as `face_place` holds it near the face's edges

**Gate:** `burial::a_point_in_a_hole_a_hair_past_its_edge_is_not_held_by_the_cap_read_warm`.

**A face's foot read along a path is held as `face_place` holds it** (#880 N8, `Located::nearest_warm`,
what `Swept::deepest` reads step by step, each foot the nearest there is, #699): the foot's parameters
are in hand, so the face's loops drawn in them hold it by their winding — but only where every
edge of the face stands farther from the point than `face_place`'s near reading (the coarse reach,
or twice the drawing's sag). Nearer, `face_place` itself, the edges measured, says. Beside a
concave run of the boundary (a hole's rim in its cap, the end disc's outline of a tapered worm)
the drawing's chords bulge past the edge by their sag, and a foot a hair past the edge, held by
the winding, read a point beyond the edge as buried by the face: in the gate, a point in a hole a
millionth from its wall read half a millionth deep under the cap; on the tapered worm's fan, a band
1.6e-4 deep that no meeting bounded. The winding is kept where it is sound, and the edges are
measured only for a foot nearer than any found: on the tapered worm the burials cost 4% more,
where measuring them for every foot cost five times as much.

## A face's box holds every point of it, a face wound round an axis many times included

**Gate:** `brep::every_kind_of_face_is_boxed_whole`,
`swept_helicon::a_thread_kept_between_two_planes_is_read_point_by_point_either_hand`.

**A face's box holds every point of it** (`query::face_box`, what `Located` culls a ray's faces
by and a Boolean pairs faces by): it is `Brep::face_bounds` and nothing sampled (#63) — its edges'
`Curve::bounds` grown by their tolerances, and its surface's `bounds_over` the parameters its loops
reach, `Brep::bounds` face by face. Read off samples of its edges and a grid, grown by a quarter
of the longest step, it held an arc's bulge only between samples no more than a semicircle apart,
and any other curve's by luck; a thread's flank screwed 18 turns, its edges read at 17 points more
than a turn apart, was boxed short of its sides, so a ray from a point inside the thread read no
crossing of it there and the point out, and a plane cutting the thread a second time kept and
dropped its section at once ("a shell of the arrangement is kept on one side of a plane"). And
grown so, a flat face's box stood a quarter of its longest edge's sixteenth past it, meeting faces
it comes nowhere near. The second gate reads every point of each face of the once-cut thread inside
its box, every point of the section at the second plane where the thread's definition puts it, and
both hands' twice-cut threads one volume.

**A posed wall's box is little larger than the wall** (`family::Sheet::bounds`, #1121; gate:
`swept_folds::thread::a_walls_box_holds_it_and_little_more`): a carried or contact run is boxed a
piece of its stations at a time (`posed_piece`), each halved while its enclosure stands past points
read on it, its middle carried along its path as one polynomial and only what the section reaches
about it turned in intervals.  Its numbers' ranges over the whole roll taken at once hold the
products of any two poses, and the tapered thread's walls over a radian, none past 36 mm across,
were boxed 77 mm to 2.7 m across.  Such a box holds every point and says nothing: the judge of a built sweep
(`swept::closed::judge`) spread its grid over the empty space about the solid and read either side
of each face a quarter of a millimetre off it, both in proportion to the solid's box.

What reads a box adds the reach it needs and says so: two faces are met where their boxes stand
within what a shallow meeting is known to (`Tol::on_meeting` at its least sine), a trace runs with
room about the faces it is for (`boolean`'s `roomy`), and a point is on a face of the class of its
own surface within `Tol::on_curve` of the box, as far as two surfaces that are one may stand apart.
Read within the tolerance alone, which the padding had hidden, a piece on a face 5e-7 off its twin's
had no twin, and two of the arrangement's cells were joined
(`brep_coincident::blocks_whose_faces_stand_a_hair_apart_are_combined`).

**The parameters a face's loops reach are read once** (`Brep::parameters`, #63): at 17 points along
each use, widened by what the caller names (`topo::Margin`) — by the largest step between two of
them for a box, by a sixteenth or to a whole period for what a meeting is sought over, or not at
all.

## Whoever asks of a face often reads how far it is tile by tile

**Gate:** `family_rounds::a_face_is_no_nearer_than_its_tiles_boxes_say`.

**A face is no nearer than the nearest of its tiles' boxes** (`Located::patch_gap`): eight a side
over the parameters its loops reach, each its surface's enclosure (`enclose`) grown by the loosest
of its edges and the tolerance, read the first time the face is asked of, never less than its one
box says (`face_gap`); a plane's box is taken as it is, and so is the box of a face no enclosure
bounds. A wall bending half way round a hull fills a box the size of the hull, and every point of
the deck was within the box of nearly every wall of it: a field reading the faces near a point read
the feet of thirty of them, where two were near.

## Two circles in two planes are read along the one their planes' line passes nearer the middle of

**Gate:** `pokes::a_ball_a_few_tolerances_through_a_cubes_faces_is_cut`.

**Two circles in two planes are read along the one their planes' line passes nearer the middle of**
(#711, `query::curve_curve`), as a part of its radius. Along a circle the line all but touches, its two
crossings are one touch between them, on that circle within the reach and on the other not: a ball's
seam, whose pole is two tolerances past a plane, was found to cross the ring the plane cuts from the
ball nowhere, and the ball was never cut along it.

## Two circles in one plane meet as far apart as they stand

**Gate:** `brep_lobes::two_circles_overlapping_a_few_tolerances_cross_twice`; in the solver's suite
`round_lowering::a_wide_turned_rim_is_chamfered_and_rounded_exactly`.

**Two circles in one plane meet as far apart as they stand** (`query::curve_curve`,
`plane2::circles`), not as the chord they share stands inside the first: that is half as deep where
their radii are one, so a lens twice the reach deep read as a touch between the two crossings the
cylinders through the circles meet in, a third vertex on the edge
(`brep_lobes::two_circles_overlapping_a_few_tolerances_cross_twice`). A fixed polygon of a circle
once cut its chords short by more than a narrow strip beside it is wide, and read the strip at the
hole next to it (a turned rim's chamfer from 32 out,
`round_lowering::a_wide_turned_rim_is_chamfered_and_rounded_exactly`).

## A plane a hair off a cylinder's axis meets it in two lines

**Gate:** `meeting::a_plane_a_hair_off_a_cylinders_axis_meets_it_in_two_lines`,
`meeting::a_cylinder_cut_a_hair_off_its_axis_is_the_leaning_segments_volume`,
`meeting::a_plane_touching_a_cylinder_a_hair_off_its_axis_touches_it_in_one_line`,
`meeting::a_slabs_rim_is_cut_to_its_round_though_its_side_leans_a_hair`,
`crossed_cylinders::a_plane_touching_an_oblique_cylinder_touches_it_in_one_line`.

**A plane parallel to a cylinder's axis, or leaning so little that a point of their ellipse is read
to no nearer than the tolerance, its parameter's rounding times its length, meets it in two lines**
(`ssi`'s `plane_cylinder`). Each leans as the plane does and goes round the cylinder as the chord's
end goes, the ellipse's tangent: off it by the square of what the plane leans over the part, a
thousandth of the tolerance at most, else (beside a touch, where the chord's ends run fast) the
ellipse stays. Over the bar for parallel by a third, the 3DBenchy's rim cut along its sheer's
cylinder was an ellipse 6e13 long, a point of it read to no nearer than millimetres, and a vertex
laid at its start. Read as lines only where the
ellipse was longer than any vertex may stand, a rod cut 1e-11 to 1e-9 off its axis was refused, and
beside a touch cut 2e-5 out of its volume unsaid (#948, a round's end read off a fitted spine).

**Where such a plane touches the cylinder it touches it along one ruling**, as one along the axis
does: where the ruling, with what the plane leans over the part, stands within the reach the two touch
at (the next rule's) from end to end. Their ellipse was kept there, 1e11 long, a cut edge of both
faces beside the one they share: moved by 1e-11 of its size, the 3DBenchy's roof was refused its rim's
round.

**Of a cylinder's image under an affine map, both are asked in space** (`Under`): how long the ellipse is
by what the map makes of a ruling's length, whether the plane touches by what it makes of a distance off
the plane. Asked of the preimages at the shrunk tolerance, a ramp down 0.001° met the side of the plunge
beside it in an ellipse just short enough there, and 57,000 times as long in space (#931).

**A closed meeting that no edge crosses and that begins past any part is refused by name**
(`Arrangement::meetings`): its one vertex would be laid there. No test reaches it.

## A plane a hair off square to a cylinder's axis meets it in a circle

**Gate:** `meeting::a_plane_a_hair_off_square_to_a_cylinder_meets_it_in_a_circle`.

**Where the ellipse's two half axes are one number to rounding, the meeting is a circle** (`ssi`'s
`plane_cylinder`): `r` and `r/cos` part by half the square of the plane's sine, of `r`, so where that
is under a double's own spacing, a lean to 2.1e-8. The circle lies in the plane, and off the cylinder
by no more than that: no tolerance is spent. A plane leaning more meets it in the ellipse it is.

An edge's kind is what its round is built by, a circle's a torus and an ellipse's a fitted canal,
which knows its contact with the two faces it rolls on and not with a wall it ends tangent to: moved
by 1e-11 of its size, the 3DBenchy's bow had its rim read as an ellipse of equal axes, and its
gunwale was refused, the canal and the hull's side "nearly touching" (held of a drawing by the core's
`rim_rounds::a_rim_a_hair_off_square_is_rounded_as_the_square_one`).

## A wall touches a plane or another wall at the reach an edge lies on it at

**Gate:** `grazed_walls::the_four_drawings_of_the_issue_are_cut`,
`grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`.

**A plane beside a cylinder's axis, and two cylinders of parallel axes, touch where they come within
`ON_CURVE` tolerances of tangent** (`ssi`'s `plane_cylinder`, `parallel_cylinders`), in one line, and
cross in two past that (#976): the reach the rims in a plane across them are read to touch at
(`query::curve_curve`) and their edges are one edge at. Read as crossing at one tolerance, a plane
grazing the middle of a round wall three tolerances deep met it in two lines a hundredth apart where
its edge met the wall's rim in one point between them, and neither line ended at a vertex.

## A line meets a cylinder or a sphere in closed form

**Gate:** `brep::a_line_meets_a_cylinder_in_closed_form`,
`brep::a_line_meets_a_sphere_in_closed_form`.

A line meets a cylinder or a sphere in closed form (`query::line_cylinder`, `line_sphere`, one
chord, `line_chord`): one touch exactly at the foot where it is tangent, in one evaluation where a
sampled search takes thousands.

## A line or a circle leaning a rounding off a circle's plane is in it

**Gate:** `tangent_ends::a_line_leaning_a_rounding_off_a_circles_plane_crosses_it_as_one_in_the_plane`.

**A line that stands within the tolerance of a circle's plane all across the circle crosses it as a
line in the plane does** (`query::curve_curve`), and a circle within it of another's all round as one
in its plane, however little or much each leans. Read by where the two planes, or the line and the
plane, cross — which a lean of a rounding puts anywhere — a chord's two crossings were none and a
tangent's touch stood wherever that point fell within the tolerance of the circle: 7e-5 from the
vertex a corner's ball leaves tangent to the face it rolls on, two cut planes 2e-11 apart, and the
sliver between was refused as two faces coinciding along an edge (the 3DBenchy's well).

## A line along a generator of a cone is read by its sheets

**Gate:** `cone_points::a_line_along_a_cones_generator_is_read_by_its_sheets`.

**A line along a generator of a cone is read by its sheets** (`query::line_cone`): within the
tolerance of the double cone at its stretch's ends and middle, it lies along the own sheet where the
radius there, `r + z tan a`, is none or more at both ends; past the apex on the other sheet at both
it meets the cone nowhere, or at an end standing at the apex, a touch; through the apex it is the
general reading's. The quadratic along it, both sheets', is nought all along such a line, and no
isolation proves anything of it: a wedge's edge running out along the other sheet of a grown
Meissner body's tip cone, a quarter of the body's side off the cone's own, was refused once its
search had read more boxes than any may, and the general reading's after it, whose enclosure of the
cone is no sheet's either.

## A plane cutting every generator of a cone meets it in an ellipse, and a circle and an ellipse cross certified

**Gate:** `swept_turned::a_plane_cutting_every_generator_of_a_cone_meets_it_in_an_ellipse`,
`swept_turned::a_circle_and_an_ellipse_in_one_plane_cross_where_certified`.

A plane cutting every generator of a cone meets it in an ellipse, exactly (`ssi`'s
`plane_cone_ellipse`: about `A + d n + u₀ e` of radii `|d| c s / (c² − κ²)` and `|d| s / √(c² −
κ²)`, nothing where it is the nappe the surface is not; traced before, a level plane's cut of a
leaning frustum and the circle it cuts from a surface of revolution tangent to it were sampled
apart; `swept_turned::a_plane_cutting_every_generator_of_a_cone_meets_it_in_an_ellipse`), and a
circle and an ellipse in one plane cross where the ellipse meets the circle's cylinder, certified, a
touch one root (`query::curve_curve`;
`swept_turned::a_circle_and_an_ellipse_in_one_plane_cross_where_certified`).

## The cylinder over a slid torus's apparent contour meets its neighbours in closed form

**Gate:** `swept_slid::a_slid_contours_cylinder_meets_its_neighbours_in_closed_form`.

The cylinder over a slid torus's apparent contour (#805, `ssi`'s `slid_meeting`) meets the torus at
a pose along the slide in its contact there, touching (each line along the slide through it meeting
the torus there alone, short of the fold), a plane square to the slide in the contour carried onto
it, a plane along it in lines along it through the contour's crossings (isolated certified; a touch
left traced), a plane leaning to it in the contour sheared along the slide onto it
(`affine::MappedCurve`), and another contour's cylinder along the same slide nowhere where the two
contours stand apart (`swept_slid::a_slid_contours_cylinder_meets_its_neighbours_in_closed_form`).

## Two coaxial surfaces of revolution meet in circles where their meridians cross

**Gate:** `meeting::two_coaxial_hyperboloids_meet_in_circles_in_closed_form`.

Two coaxial surfaces of revolution meet in circles where their meridians cross in one half-plane,
two spline meridians too (a turned contact's meridian read as a spline's, #780 C3)
(`ssi::spline_spline`: the first read against the second's signed distance, its nearest point's
normal; left traced where the two run together over a stretch), so two swept edges' hyperboloids
meet in exact circles (`meeting::two_coaxial_hyperboloids_meet_in_circles_in_closed_form`).

## A sampled search reads crossings as sign changes and a touch as a root of the distance's rate

**Gate:** `roots::sampled_roots_place_a_touch_where_the_derivative_turns`,
`brep::a_cube_trimmed_by_its_midsphere_is_pinched_at_each_edges_middle`.

A spline meridian's meeting with another and a planar step's with another are read by one search
(`util::roots::sampled_roots`): sign changes of the distance between samples are crossings, and a
**touch is a root of the distance's rate**, bracketed where it changes sign beside a sampled minimum
of the distance's size (ties included) — never a least `|f|`, which a double root places only to the
square root of `f`'s rounding, too loosely for the curves meeting there to share its vertex (a
round's contact on the face it rolls on; a cube's edges touching its midsphere lost their twelve
touches, and the sphere's pieces a hole meeting an outer cycle at no vertex:
`roots::sampled_roots_place_a_touch_where_the_derivative_turns`,
`brep::a_cube_trimmed_by_its_midsphere_is_pinched_at_each_edges_middle`, `midsphere_common.sv`).

## Every curve's meeting with every surface is certified in outward-rounded arithmetic, or refused with a witness

**Gate:** `enclosures::a_reading_that_proves_nothing_is_refused_with_its_witness`,
`enclosures::the_general_reading_holds_every_closed_form`,
`swept_closed::an_edge_is_read_certified_and_settled_as_a_ray_is`.

**Every curve's meeting with every surface is certified in outward-rounded arithmetic, or refused
with a witness — never sampled, never guessed** (#777 M1, V1, #814). Three boundaries hold it, each
a swap made without its callers knowing:

## A box is proved by the Krawczyk operator, a stretch in one unknown by the interval slope

**Gate:** `enclosures::the_tests_behind_the_boundary_find_the_same_roots`,
`roots::a_crossing_beside_a_sheets_kink_is_read_on_the_sheet`,
`swept_closed::a_ring_turned_about_an_axis_along_its_own_closes_into_its_sweep`,
`roots::a_double_root_a_stretch_ends_on_is_found`.

**What proves a box** (`util::isolate::Test`, `Test1`). By default **the Krawczyk operator**: a box
`X` about its middle `m` holds no root where `0 ∉ F(m) + J(X)(X − m)` or where `K(X) = m − Y F(m) +
(I − Y J(X))(X − m)` misses it, and exactly one where `K(X) ⊂ int X`, `F(m)` and the Jacobian `J(X)`
enclosed in intervals (`util::interval::Iv`), so rounding is inside the proof (#796, #780 R2), not a
margin added after it. Only first derivatives are enclosed, and the mean-value inclusion holds for
any Lipschitz function: across a C⁰ knot the enclosure is the hull of both one-sided slopes, so a
kink costs nothing (#812: a hand bound of nought across a gear flank's kink certified a crossing
1e-3 off the flank, and a 64-tooth gear's material cell read as out;
`roots::a_crossing_beside_a_sheets_kink_is_read_on_the_sheet`). In one unknown, **the interval
slope**: a stretch is off where `0 ∉ g(m) + g'(X)(X − m)`, or where the function's own enclosure
over it excludes nought (`Function::over`, a conic's form along it by its Taylor model,
`query::Taylored`), monotone — one root at most, where its ends differ in sign, bisected within them
— where `0 ∉ g'(X)`. Beside a touch of the fourth order the slope's form spreads by the rate's
enclosure, a constant times the stretch, against a function rising as the fourth power of the way,
and could exclude a stretch only as narrow as the cube of its distance from the touch: a circle
touching a torus (a bull-nose floor's rim and the round's turned ring) read twelve thousand
stretches round it, and reads a few dozen by the Taylor model. Kantorovich's theorem and hand bounds
on `|g'|`, `|g''|` stay behind the same boundary (`Kantorovich`, `Bounded`) so a search can be read
both ways and held to the same roots
(`enclosures::the_tests_behind_the_boundary_find_the_same_roots`); no curve–surface reading uses
them. A box is halved otherwise; one narrower than its width that cannot be parted is a touch where
the caller's tolerance accepts its middle. A stretch's sign at its ends is proved by its value's
enclosure, never read in floats — rounding's noise beside a double root once made a circle's
tangency to a torus dozens of crossings — and two crossings a hair apart the opposite ways are kept
as the pair they are: merged into one, a trace touching a plane flipped a ray's count and a ring
turned about an axis built three times its volume
(`swept_closed::a_ring_turned_about_an_axis_along_its_own_closes_into_its_sweep`).

## A run of a curve within the tolerance of a surface is proved, not parted

**Gate:** `enclosures::a_curve_lying_along_a_surface_for_a_while_is_one_run_proved`,
`enclosures::a_circle_touching_a_torus_is_read_alike_at_every_attitude`.

**A run is proved, not parted**: where a curve keeps within the tolerance of a surface for a while,
no box can part its roots nor exclude them, so the run is proved — along the curve against an
algebraic surface by the form's enclosure over a whole stretch (`Function::within`), and along a
circle or an ellipse also by the Taylor model of the polynomial the form is along it
(`query::Taylored`, the same at every attitude: the form over the curve's box, a box of the world's
axes, proved the run beside a circle's touch with a torus only a hair wide, and at one attitude in a
dozen the search ran out of boxes and refused a gear member's tool that built in the pair's own
frame, #904 A4, `enclosures::a_circle_touching_a_torus_is_read_alike_at_every_attitude`), against a
sheet piece by piece along a straight path of its parameters between feet found by Gauss–Newton,
`C(t) − S(path(t))` enclosed so the tangents cancel (`System::run`) — its ends read as touches and
nothing inside it searched again
(`enclosures::a_curve_lying_along_a_surface_for_a_while_is_one_run_proved`; a tee's crotch, a canal
touching its operands, a conrod's pocket rims). A curve all but tangent to a sheet is told off it
along the sheet's normal (`System::frame`), where the world axes' components are not.

## A curve running within the tolerance of a surface over a stretch is read past that stretch

**Gate:** `tangent_ends::a_curve_ending_tangent_on_a_spline_wall_touches_it_at_its_end`,
`flat_stretches::a_curve_hugging_a_wall_and_leaving_it_at_a_tangent_is_met_once`,
`shallow_ends::a_rim_ending_at_a_shallow_crease_rounds_as_its_plane_does`,
`shallow_ends::a_curved_rim_ending_at_a_shallow_crease_is_rounded`.

**A stretch within the tolerance is one meeting** (#1154, #1161): where a curve keeps within the
tolerance of a surface for a while and leaves it at a tangent, a box beside the stretch neither
parts nor excludes its roots, and the search runs out of boxes. Where a reader's search gives up,
the stretches the curve keeps within the tolerance of the surface at the steps the sampled search
takes are each one meeting, and the rest of the stretch — from where the curve stands
`FLAT_CLEAR` tolerances off the surface beside one (stepped from it at twice the tolerance and
doubled) to beside the next — is read again by the same reader (`query::past_flat_stretches`). A
stretch at an end is a touch at the end, as every touch is a double root known only to the square
root of the tolerance (the rule settling roots, below); one inside is its two ends on the
tolerance's edge, one run to that rule: a crossing where the surface's side changes across it, a
touch where it does not. Where the curve does not stand clear between two stretches, or the rest
is not read either, the reading is refused. A search that settles is never read again: only what
was refused is. The seam two pieces of a round mitred at a shallow crease meet along ends on the
wall the round rolls on, tangent to it, and marched in both surfaces' parameters and fitted by a
cubic (where it was once a polyline, whose last chord crossed the wall) it refused the Boolean
applying the round; and two solids drawn apart from the same lines — a model and the reference it
is checked against — lie within billionths of each other along whole edges, so an edge of one
leaving a face of the other at a tangent refused their difference.

## A curve that strays past the tolerance and never clears it lies along the surface

**Gate:** `flat_stretches::a_curve_straying_a_hair_past_the_tolerance_lies_along_the_surface`,
`foot_over_fillet::a_foot_running_from_a_drum_onto_a_fillet_is_one_piece`.

**Proved, never sampled, and only where a search gave up** (#1872): a curve known to a fit may lie
along a surface nearly everywhere and stand a hair past the tolerance off it over a hundredth of its
length. It does not lie along the surface by its samples (`along`), no box parts it from the surface,
and it stands clear nowhere, so no stretch of it can be read past (the rule above): the search runs
out of boxes. There the curve is read against the reach an edge lies on a surface at
(`Tol::on_curve`, eight tolerances), and where it is proved to keep within it over the whole of its
stretch it lies along the surface, a run and no meetings (`query::keeps_beside`): against an algebraic
surface by the form at each piece's middle and its rate across the piece, against any other by the
curve's difference from the surface over a straight path of its parameters, both in intervals, in no
more pieces than a search may read boxes. A curve that leaves the reach anywhere, or is not proved
to keep within it, is refused as before. The seam two pieces of a rib's foot are cut at, one rolled
on a drum and one on the fillet beside it, is such a curve: 1.05 tolerances off the drum's round.

## A box is read grown past its sides, so a root on the face two halves share is found once

**Gate:** `roots::a_crossing_on_the_face_two_halves_share_is_found_once`,
`arrangement::a_bilinear_sheets_block_in_common_with_a_drum_is_the_drum_under_the_sheet`.

**A box is read grown past its sides** (`isolate::GROW`), so a root on the face two halves share is
inside both and the two that find it are one
(`roots::a_crossing_on_the_face_two_halves_share_is_found_once`,
`arrangement::a_bilinear_sheets_block_in_common_with_a_drum_is_the_drum_under_the_sheet`).

## A box is halved across the side it smears farthest along

**Gate:** `enclosures::a_spline_edge_hugging_a_fine_net_is_found_where_it_crosses`,
`spline_bands::a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met`,
`enclosures::an_edge_standing_still_on_a_profiles_plane_until_its_end_is_found_where_it_crosses`;
in the solver's suite `brep_export::the_pinion_as_written_is_built_by_sectors`.

**A box is halved across the side it smears farthest along** (`isolate::solve_by`): each side's
width times the most of its unknown's Jacobian column at the middle, the quarters and the ends along
that side, among the sides still wider than the resolution, the widest side where that is not
finite — so a box stays about as wide in what it reads every way. The quarters are #1154 item 6's:
a traced edge round a periodic plan read against a spline extrusion, its shadow on the profile's
plane standing still at the stretch's middle (the loop turning square to the plane there), was read
at the middle alone never to carry the system along it, and the other sides were halved to rounding
while the stretch stayed whole (`GaveUp::Most`). The ends are #1161's: #3DBenchy's gunwale's inner
round's contact runs along the top behind the transom, along the way the transom's inside is
extruded, and turns the corner into its crossing with that face at the end of a box; read at the
middle and the quarters, its shadow stood still over the whole side, and the profile's side was
halved to rounding beside the root over 65536 boxes.

## Not proved means refused: a root is returned only once settled within the box it was certified in

**Gate:** `enclosures::a_root_that_cannot_be_settled_is_refused_never_returned`,
`roots::a_root_certified_over_a_flat_system_is_where_it_is`,
`enclosures::a_reading_that_proves_nothing_is_refused_with_its_witness`,
`roots::a_search_says_why_it_gave_up`.

**Not proved means refused** (#814 P0). A root is returned only once it is settled within the box it
was certified in — Krawczyk's own contraction `X ← K(X) ∩ X`, then Newton's method within what is
left — and the caller's tolerance accepts it there. A Newton step that leaves the certified ball, a
polish that does not settle, or a box too narrow to part whose enclosure proved nothing gives up as
`GaveUp::Unsettled`, with the box: never the last iterate labelled certified
(`enclosures::a_root_that_cannot_be_settled_is_refused_never_returned`,
`roots::a_root_certified_over_a_flat_system_is_where_it_is`). A reading that gives up is
`Meets::Refused`, its witness (`query::Refusal`) the curve's and the surface's kinds, the stretch
and the box: a ray locating a point abandons its direction (`Located::solid_place`: a point off the
box its faces' boxes fill is out, past which no face stands, and a ray need reach only out of that
box, the five directions tried by how soon they leave it), a Boolean is refused with it in words
(`boolean`'s edge-against-face phase, an along-face crossing, a triple point; `query::crossings_in`
answers the refusal too), and a fillet's leg says so
(`enclosures::a_reading_that_proves_nothing_is_refused_with_its_witness`). The sampled search is
retired as an answer path; the profile counts each reading proved or measured (`util::meter`).

## An end of a stretch is on a net only near one of its spans

**Gate:** none yet.

**An end of a stretch is on a net only near one of its spans** (`query::near_net`): `settled` reads
whether each end of the stretch stands on the surface, and a net's distance is a foot searched for —
from afar, at every sheet a ray passed, by Newton from four spans and the grid — so an end standing
farther than the tolerance from every span's box (`net_index`) is off it unread; likewise `along`
reads a curve lying in a net only where its start, middle and end are each by a span.

## Every pair of curve and surface has a general reading, and the closed forms are fast paths held to it

**Gate:** `enclosures::the_general_reading_holds_every_closed_form`,
`enclosures::a_spline_edge_hugging_a_fine_net_is_found_where_it_crosses`,
`net_pieces::a_curve_against_a_sheet_joined_from_nets_of_unlike_rates_is_read_piece_by_piece`,
`swept_closed::a_rims_sheet_in_closed_form_is_held_to_the_general_search`,
`swept_closed::a_conic_and_a_spline_edge_are_read_certified`.

**How a pair is read** (`query::Reader`): `General`, **the general reading every pair has** — a
surface with an algebraic form (a plane, a quadric, a torus) along the curve, one unknown, `F(C(t))`
and `∇F · C'` enclosed from the curve's enclosure; an extrusion and a revolution, two unknowns, the
curve against the profile seen along the way or against the meridian in `(ρ², z)` (no singularity on
the axis, and a line along an extrusion's way no singular system); any other as `C(t) = S(u, v)`,
three unknowns over the curve's stretch and the parameters the surface reaches (onto a sheet's
offset, a box is also excluded where `|C − S|²` misses `d²`, `S` the sheet's point: a meeting stands
exactly `d` off the sheet, which tells a curve on the sheet off its offset where the offset's own
enclosure is only the sheet's point grown by `|d|`; `isolate::System::excluded`, `query`'s
`Meeting::excluded`), a line with no end clipped to a bounded surface's own box. A non-rational net
is read by its spans' restricted Bézier patches and its boxes halved by smear (above): the hypoid
pinion's side, a spline edge a few spans long hugging its cut's sheet of 240 × 66 poles, read past
any search's boxes from #814 until both
(`enclosures::a_spline_edge_hugging_a_fine_net_is_found_where_it_crosses`, its roots held to ones
found apart from the kernel; the pinion's sheet is laid on fewer rows since #904 A4,
`brep_export::the_pinion_as_written_is_built_by_sectors`); a line is read span by span, clipped to
each span's box grown by its size (`net_index`), against a rational net too once it has more than
sixteen spans, whatever its poles come to (a round's canal, three poles across and eighty along, was
read whole for every point asked of the solid); any other curve over the whole net, and only where
that reads past any search's boxes (`GaveUp::Most`) over the hull of the spans its pieces reach
(`query::reached`: halved about a span across, a piece reaching no span's box dropped), and where
that hull reads past them too, piece by piece over the hull of the spans each reaches, and a piece
whose hull does over each span it reaches alone, grown by a thousandth of itself within the net, a
root two pieces or spans share one (#1154: a sheet joined from nets whose parameters run at unlike
rates, a bow's side over a whole unit beside its nose over a fortieth, its spans 1e-5 of the side's;
a stretch beside the nose reaches the side's span and the nose's, and their hull halved past any
search's boxes, the bow's support refused where its nets were joined into one face;
`net_pieces::a_curve_against_a_sheet_joined_from_nets_of_unlike_rates_is_read_piece_by_piece`, a
hairpin's nose a thousandth and a hundred-thousandth of its sides' parameters). The whole
first: a curve along a sheet across many spans is one run proved over the whole, which a box cutting
the run proves less readily or not at all; the hull for a circle along a quintic tube's rim, which
the whole net read by restricted Bézier patches reads past them
(`swept_patches::a_bull_nose_along_a_spline_frame_closes_into_the_volume_its_faces_advance_through`)
— and `Fast` (what `curve_surface` reads by), **the closed forms kept as fast paths**, each held to
the general reading: a line against a plane, a cone, a torus and a conic turned as polynomials along
it (`query::line_revolution`, a quartic in the meridian's own parameter), against a turned contact's
meridian (#780 C3, `query::line_turned`) and the cylinder a slid torus's contact sweeps (#805,
`query::line_slid`) through their jets in intervals, a cylinder and a ball as a chord, a level
circle's screwed sheet on one unknown, a line along a screw's axis along the helices; a circle or an
ellipse against an algebraic surface as the form along it, a trigonometric polynomial
(`query::conic_algebraic`), and against a conic turned as the turned surface's algebraic form, span
by span (`query::conic_revolution`: the arc's `F(r, z)` from its Bézier poles' barycentric
coordinates, `F(ρ, z) F(−ρ, z)` — `F` alone where the arc is symmetric about the axis, so a contact
on it keeps its order — a trigonometric polynomial of degree four along the curve, a run within the
tolerance proved by its Taylor model about each stretch's middle, where the polynomial's terms
cancel and its interval enclosure does not; a root kept on the bounded surface): the ball's meridian
in a paraboloid cup that fits its bottom, within the fourth power of the way from the pole it ends
at, which the general reading's two unknowns saw as a patch nearly coinciding and refused
(brep-bench's `tangent/ball-in-a-paraboloid-cup`,
`brep::a_ball_in_a_paraboloid_cup_that_fits_its_bottom`); a B-spline against a plane as its poles'
heights (`query::spline_plane`) (`enclosures::the_general_reading_holds_every_closed_form`,
`swept_closed::a_rims_sheet_in_closed_form_is_held_to_the_general_search`,
`swept_turned::a_line_meets_a_turned_contacts_surface_where_sampling_finds_it`,
`swept_slid::a_line_meets_a_slid_contours_cylinder_where_a_scan_finds_it`,
`swept_closed::an_edge_is_read_certified_and_settled_as_a_ray_is`,
`…::a_conic_and_a_spline_edge_are_read_certified`).

## An edge a Boolean meets with a surface and a ray a point is located by are read alike

**Gate:** `swept_closed::an_edge_is_read_certified_and_settled_as_a_ray_is`.

**An edge a Boolean meets with a surface and a ray a point is located by are read alike** (#780 R2,
`query::curve_surface`; there is no `ray` switch).

## Whatever any reader of a curve against a surface returns is settled by one rule

**Gate:** `swept_closed::an_edge_is_read_certified_and_settled_as_a_ray_is`,
`net_pieces::a_curve_from_a_sheet_keeps_each_crossing_however_they_are_spaced`; in the solver's suite
`round_lowering::rounds_that_run_out_onto_a_face_are_rolled_and_cut_off`,
`rounds_examples::the_runouts_are_the_stacks`,
`round_lowering::a_round_across_seams_between_arcs_on_a_drafted_prism_is_glued`.

**Whatever any reader returns is settled by one rule** (`query::settled`): a curve lying in the
surface (read at its quarters, then at steps a fraction of the surface's feature apart) is `Along`
before any reader is asked; a root past either end by more than the tolerance is no meeting, one
within it is at the end; a run of roots the curve stays within the tolerance of the surface between
is one meeting — a crossing where the surface's side changes across it, read where the curve has
left the tolerance, a touch where it does not — one, standing where the surface's distance turns
along the run as far as the curve keeps within the tolerance (its rate read at those ends, past
rounding's: counted inside the run, rounding's flips read two touches on one machine and one on
another, and a turned ring built three times its volume on the first), at its middle where it does
not turn — (a double root rounding parts, a root two spans or stretches both find, and the noise a
polynomial's rounding makes where a line runs along a torus's tube top, its distance the fourth
power of the way: hundreds of crossings a micrometre apart before); and an end on the surface is a
crossing there, taking the run the curve keeps within the tolerance beside it — the run beside the
end only, as between two runs the curve has left the tolerance (read against every run, the quarters
between an end on a wall and a crossing four even steps on were crossings, and that crossing and the
eighth were taken for the end's and lost,
`net_pieces::a_curve_from_a_sheet_keeps_each_crossing_however_they_are_spaced`) — not only the roots
within the tolerance of it along the curve: a touch rounding places a little way in from an end on
the surface, kept beside the end's crossing, left a plane's pieces open
(`round_lowering::rounds_that_run_out_onto_a_face_are_rolled_and_cut_off`,
`rounds_examples::the_runouts_are_the_stacks`). An edge clipped to a face's box
(`query::curve_surface_within`) is read stretch by stretch — a stretch kept where the curve's
enclosure reaches the box, never by samples it can leave the box between — and settled once over the
whole, a stretch's end cut at the box no end of the edge; a stretch refused refuses the whole.

## Touch curves are found generally, and shallow crossings built, not refused

**Gate:** `touch_curves::a_vaults_crown_on_its_tangent_plane_reads_as_a_critical_curve`,
`touch_curves::a_vault_cut_at_and_below_its_crown_is_the_vault_less_its_segment`,
`touch_curves::a_vault_cut_by_a_tilted_plane_through_its_crown_is_the_vault_less_its_wedge`,
`touch_curves::a_fitted_sheet_touching_a_plane_along_a_wavy_curve_keeps_whole_below_it`.

**Touch curves are found generally, and shallow crossings built, not refused** (#778, #777 M3). A
meeting's critical set is read in one surface's parameters, over the one whose partner's distance is
exact (`meeting::exact_distance`; a sheet's is a numerical foot, too rough to difference twice): `f
= b ∘ a`'s critical points by minimum-norm Newton steps — the Hessian inverted on its well-bent ways
alone — each classified by the Hessian's rank (`critical_set`): rank 2 an isolated point
(`ssi::touch`'s), rank 1 a point of a critical curve, rank 0 refused, typed, naming the surfaces and
the point (#717) — only where that point lies on the sheet itself (`Surface::off_patch` within `8
tol`): past a sheet's edge its distance runs on along the normal at the edge, so beside a fillet's
exact arc, whose normal at its contact is the face's, `f` is nought over the whole face beyond the
contact, and nothing coincides there (brep-bench's fillet/elliptic-boss-root, its halves united). A
point where `f` still slopes along the null way is a fold, no critical point. From each rank-1 point
whose fold stands within reach of nought the **ridge** `∂f/∂n = 0` is traced along the null way to
the box's edge or round to its start (`ridges`); where its fold is within `tol` of nought it is a
touch (`Contact::Touching`), and where the fold has the sign opposite `f`'s curvature across it the
two crossings beside it are the roots of `f` along `n` at each of its points, isolated from bounds
measured off `f`'s own samples (`ridge_branches`, #777 M1, read by `isolate::Bounded`: a surface's
signed distance through a numerical foot is no curve's reading and no interval encloses it) —
however shallow, the fold solved in its two-root form.

## The bounds a ridge's crossings are isolated from are read off a grid, never a difference at a hair's step

**Gate:** `ctc_booleans::a_band_in_common_with_a_rolled_round_finishes`.

**Those bounds are read off a grid, never a difference at a hair's step** (#1065): `f` through a
spline's numerical foot carries noise near 1e-10, so its second difference at `1e-6` of the reach
read a bend near 300 where the curve's is 0.3, and the hand's bounds took up to 65 536 stretches at
each of 431 ridge points — a band in common with a rolled round did not finish.  The bend is the
largest second difference over a grid of an eighth of the reach (and the fold's own curvature), the
slope along the normal is the foot's gradient by the chart's partials (one foot, no difference), and
the ridge's Newton stops where its step no longer halves and is within `1e-6` of the size: the
foot's noise floor, which it would otherwise walk to its forty steps
(`ctc_booleans::a_band_in_common_with_a_rolled_round_finishes`, its two halves the whole to 1e-7:
the band's floor touches the round's).

## Two surfaces touching along an edge and crossing beside it past a lune cross there of their own

**Gate:** `touch_lunes::a_crossing_beside_a_touch_past_a_lune_is_its_own`.

**Past a lune between, a point near a touch is not that touch** (`meeting::parted`): where the
two surfaces' gap rises between a point and its foot on the touch by more than the tolerance past
what it is at either, they cross at the point of their own, however near the touch and however
shallow. A point standing off the two with their gap closing all the way to the touch is beside
it — a seed read near a meeting is not on it (benchy's well floor's round, seeds 3e-5 and 2e-3 off
a face beside its contact). Read so by every reach a touch is given: a seed within the spread of
an edge two faces touch along (`Touches::touching`), a point within a touch branch's reach
(`meeting::on_a_branch`, `feature/12` off a ridge), and a vertex taken onto a meeting's curve at
the sine where it stands (`points_on`: at a touch the sine is nought and the reach `on_meeting`'s
widest). A slab's floor tangent to a block's top along its near edge, dipping 1.5e-6 under it and
crossing it a millimetre in at a sine of a hundredth, had the crossing's seeds taken for the touch,
then the touch's end vertices onto the crossing, and was refused united and cut.

**A ridge's crossings are searched for over the box alone** (`ridge_branches`): past a side a
spline clamped to its edge reads that edge's distance all the way out — nought along a side lying
in the other surface — a stretch no bound parts, halved to the root's width until the search gave
up, nine milliseconds at each of the slab's ridge's 1537 points. A root is a crossing where `f`
goes on past it to the other side of nought by more than the tolerance: beside such a side `f`
stays within rounding of nought, and the rounding's own changes of sign are none.

## A crossing with no ridge, too shallow to march, is marched in both surfaces' parameters at once

**Gate:** `touch_curves::two_cylinders_crossed_a_hair_deep_meet_in_their_one_shallow_loop`,
`meeting::two_surfaces_crossing_at_a_fiftieth_of_a_degree_are_met_in_their_closed_form`.

**A crossing with no ridge, too shallow for the march along `∇a × ∇b`, is marched in both surfaces'
parameters at once** (`parametric`, #942 F1): the solutions of `A(u_a, v_a) = B(u_b, v_b)` followed
along the null vector of their 3 × 4 Jacobian, each point settled by minimum-norm Newton — no foot
read on either surface, so it holds at a pinch of two fitted sheets and where one surface's
parameters degenerate, held to within a quarter of `tol` by the cubic through its points (a polyline
where none follows), bounded by both surfaces' boxes of parameters and closed where it comes back to
its start. Each step turns through no more than the trace's few degrees (its tangent in space at
either end): bounded by its length alone, a loop smaller than the box's thousandth step went round
in seven steps, passed its start before a close was looked for, and was laid twice, its hole cut
twice from each face's area; a step shortened for its turn whose shorter steps do not land (the
tangent swinging beside a touch) is taken as it was, so the bound leaves no march worse off.

**The cubic through a branch so marched is refined while each round brings its worst stray from
the meeting to a quarter or less, within `MARCHED_MOST` points**, a polyline (held to as many)
taken only where it stops converging (about a pinch, where the meeting turns within a few points):
a cubic that follows the meeting strays as the cube of its spacing, an eighth a round, and three
rounds left the one loop of two rods of one radius whose axes pass `2e-4` apart,
54 long and met at 0.64° beside its necks, `1.2e-8` off where its fit asks a quarter of the
tolerance; its polyline asked more points than it may have, and the meeting was refused ("a
cylinder and a cylinder meet at 0.64° … nearly touching"; brep-bench's
`tangent/equal-cylinders-crossing-a-hair-apart`). Gate:
`crossed_cylinders::rods_of_one_radius_passing_a_hair_apart`, the bench's rods of 3.5 and 14 long,
`2e-4` and `1e-3` apart, every Boolean either way round to `rods_shared` within `1e-9`.

**The point the march was refused at is a seed too**, counted only for what it finds (at a touch it
settles nowhere, and holds nothing up): a loop no edge crosses, found by the search inside both
faces (`ssi::unseen_beside`) and too shallow to march, has no ridge and no edge's seed, and was
refused (brep-bench's `tangent/crossed-cylinders-a-hair-deep-*`: radii 2 and 5.5 crossed square,
sunk 1e-6 to 3e-4 into each other, a loop 0.015 across met at 0.08°). Gate: the union, cut and
common at four depths, each face's area and the common volume to their quadratures
(`touch_curves::two_cylinders_crossed_a_hair_deep_meet_in_their_one_shallow_loop`). Gate: a plane
crossing a cylinder and a ball, each of radius 100, at 0.02°, the closed forms bypassed, met in the
closed form's two lines and its circle to 1e-9
(`meeting::two_surfaces_crossing_at_a_fiftieth_of_a_degree_are_met_in_their_closed_form`). A point
is on such a branch within `8 tol / sin θ` (`on_a_branch`, A3's reach).

## A march in both surfaces' parameters takes no step over a saddle beside the meeting

**Gate:** `saddle_level::a_torus_a_hair_off_a_cubes_sides_is_cut_past_its_saddles`,
`saddle_level::a_plane_a_hair_off_a_torus_saddle_meets_it_in_branches_that_turn_away`.

**A step of `parametric` is no longer than a quarter of the way to an isolated critical point beside
the meeting** (`PAST_SADDLE`, #711), and need be no shorter than a quarter of how far the meeting
passes it, `√(2 |f| / |κ|)`. At a saddle of one surface's distance `f` from the other, where they stand
parallel and do not meet, two branches turn away from each other. A torus twenty tolerances past a
cube's side has the two within 3e-4 of the saddle, where the march's step was 0.02: it landed on the
other branch, and the turn it is held to is read at a step's two ends, whose ways agreed. Both
branches were laid across the gap, and the cube's sides did not close.

The critical points are those read already where the march is refused (`critical_within`), so none is
searched for: a meeting read through given seeds alone (`meeting::through`), and one whose refused
point lies on a side of a box, read none and are marched as before. One nearer the meeting than
`ON_CURVE` tolerances is a touch, which the branches run through.

## A step marched in both surfaces' parameters lands ahead of where it set out while any shorter one does

**Gate:** `ctc_booleans::either_half_of_a_band_in_common_with_a_rolled_round_is_built`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`.

**A step of `parametric` that lands behind the point it left is shortened, down to the shortest, and
taken as it was only where none lands ahead** (#1065's fourth item): beside a touch the two surfaces
are all but parallel, and Newton slides along them about as far as the step was long, back as well
as on. Taken at once, the march walked back over it to its first point and was called closed there,
the branch left 3e-4 short of the touch: NIST CTC-05's band in common with the hub's rolled round
lost its cut where both are tangent to the hub, on one side of the bar and not on the other, and the
half turn there was refused ("a shell of the arrangement is kept on one side of a plane and dropped
on another"). A shorter step lands ahead, and the march goes by the touch. Where the two touch along
a whole curve (a ball at a pipe's end) none may, and the march is what it was.

## A meeting's analysis is done once, and the march and what follows its refusal go through one fallback

**Gate:** `ctc_booleans::two_sectors_in_common_with_a_rolled_round_at_once_are_the_two_apart`,
`touch_curves::two_cylinders_crossed_a_hair_deep_meet_in_their_one_shallow_loop`.

**A meeting's analysis is done once** (#780 R4): `meet_with` finds each side's critical set once and
reads it for the singular points, the ridges (`ridges_from`) and the seeds alike; the branches a
point is asked about are sampled once into chords filed by their boxes (`meeting::Sampled`), a point
held only to the chords within reach of it and no foot sought beyond reach of a branch's poles.
Where the profile is printed it counts each (`util::meter::analysis`: critical sets and their jets,
branch tests, samples and feet). `meeting::meet` reads the ridges on its traced road before it
marches; an arrangement reads them where its march is refused as nearly touching
(`Arrangement::traced_meeting`). Both go through **one fallback** (`meeting::marched`, #780 R3): the
march, and where it is refused as shallow the ridges (where not read yet) and then each seed no
branch holds marched in both surfaces' parameters, each touch a stretch the march ends at, each seed
then traced alone and one refused again passed by (`traced_alone`); refused still where a seed the
march does not settle stands on the meeting, held by no branch — on both surfaces and within both
faces' boxes of parameters (`in_box`): a seed off a face's box, lying on its surface past the face
(a seed from another sector's touch in a Common of two at once), is no point of this meeting and is
not one it is stuck on (#1065: two bands in common with a rolled round were refused as "a torus and
a bspline meet at 0.40°" though each alone was built;
`ctc_booleans::two_sectors_in_common_with_a_rolled_round_at_once_are_the_two_apart`).

**The general road and the trim go through it too** (`meeting::through`, the meeting through given
seeds, no ridges read: `swept::general::beside_rails`, and the trim's completion from a witness),
where they called the trace and a march of their own beside it.

## A side of a face's box lying in the other surface is a branch of their meeting, read before its ridges

**Gate:** `spline_walls::a_round_on_a_spline_wall_unites_with_a_solid_cut_by_that_wall`,
`meeting::two_stretches_of_a_rims_round_join_where_its_canals_side_turns_sharply`.

**A side of a face's box of parameters lying in the other surface is a branch of their meeting**
(#1154, `meeting::box_sides_on`), read in `marched` where the march is refused as shallow, before
any ridge: a side of either box whose 33 points, and its places between either surface's marks, are
within `ON_CURVE` of the other surface is laid as a branch: a B-spline sheet's as the spline it is, the
end row or column of its net there (`net_side`), any other through 65 (or as many more as bring its fit
as near them), touching where the normals are along each other at nine of them, crossing
otherwise (a periodic parameter spanning its period has no side). Where the march was refused on
such a side, or past either box (the touch run on past both faces), no ridge is sought: a shallow
stretch inside both boxes no side holds is refused again when the march is read with them known. A
round's canal touches the wall it was rolled on along its contact, the side of its net's box; a
solid cut by that wall, united with the rounded one, met the canal and the wall in a touch the
ridges over the canal's parameters did not reach (it is at the box's edge) and the ridges over the
wall's read only by a search on the canal's net at every sample: 5.8 s of a 6 s union, now 0.2 s.

## The trace's refusal as shallow is known by its type and is where the meeting is read another way

**Gate:** `touch_curves::a_march_refused_as_shallow_says_so_by_its_type`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`,
`meeting::every_kind_touching_along_a_curve_and_crossing_shallowly_is_met_completely`,
`touch_curves::the_boolean_reads_touches_and_shallow_crossings_through_each_road`.

**The trace's refusal below `SHALLOW` is no longer the kernel's answer**: it is where the meeting is
read another way, known by its type (`ssi::Shallow`: the kinds, the angle, the point), never by its
words (`touch_curves::a_march_refused_as_shallow_says_so_by_its_type`). The closed forms that know a
touch — `plane_cylinder`'s, a cone's generator, `parallel_touch`, `ball_in_tube`,
`tube_along_torus`, `tori_touching`, `pipe_end`, `screwed_circle_round`, and `extruded`'s plane
through a spline extrusion — are fast paths, each held to the general method with them bypassed
(`meeting::meet_with`, an argument, not a switch): within 1e-5 (2e-5 on a sheet's rim), a touch
being a double root placed to its differences' rounding, and each three to five orders faster
(`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`; every kind touching
along a curve and crossing at under a degree met completely with and without them,
`meeting::every_kind_touching_along_a_curve_and_crossing_shallowly_is_met_completely`). Held on
brep-bench's vault, as a prism of its arc and as its rational sheet, to 1e-9 of the closed forms:
cut at its crown and from a billionth to a tenth below it, and by a plane through the crown leaning
0.001°, 0.1° and 1° (`touch_curves::a_vault_cut_*`), through `combined`, `kept` and `split` alike,
six faces at the crown, eight below, seven leaning
(`touch_curves::the_boolean_reads_touches_and_shallow_crossings_through_each_road`); and a fitted
sheet touching a plane along `y = 0.2 sin x`, no closed form's, kept whole below it
(`touch_curves::a_fitted_sheet_touching_a_plane_along_a_wavy_curve_keeps_whole_below_it`).

## Two nets of one sheet, or a sheet lying on a plane, a cylinder or a ball, are one surface

**Gate:** `sheet_rounds::a_sheet_carried_on_is_the_same_sheet`,
`sheets_on_surfaces::flat_nets_in_one_plane_are_one_surface`,
`sheets_on_surfaces::a_net_on_a_cylinder_or_a_ball_is_that_surface`,
`sheets_on_surfaces::flat_spline_slabs_united`,
`sheets_on_surfaces::offsets_of_one_sheet_are_one_surface`.

**A sheet is the sheet of one net** (`ssi::same`): two nets of the same degrees, knots and weights
whose poles stand within `tol` are one surface, and so are two whose nets over the domain they share
are (`Net::segment`, after nine of its points agree) — a net and itself carried on, so the Boolean
reads a strip and the face it lies on as coincident. A reparameterised net is not recognised, but
**a sheet lying on another surface is that surface** (brep-bench's nurbs/flat-bspline-slabs-united,
nurbs/drum-in-a-nurbs-sleeve, boolean/thread-crest-on-the-shank-across-its-runout): two flat nets
whose poles lie within `tol` of one plane, however parameterised (`nets_in_one_plane`, weights
positive, so each sheet a convex combination of its poles); a net on a cylinder or a ball, where `W²
F(S(u, v))` — `F` the quadric's implicit, `W` the net's weight — a polynomial of degrees `2 du` and
`2 dv` on each span, read at its Chebyshev points and bounded over the span by their Lebesgue
constants, puts the sheet within `tol` of it (`net_on_quadric`, answered at the first node past the
bound). **Two offsets of one sheet as far off it are one surface** (`one_off`), one of them off the
sheet run on past its edge or not. Each is held to `same` and to what is not the surface by
`sheets_on_surfaces::`.

## A sheet that is a cylinder is read as that cylinder, by same and by intersect alike

**Gate:** `sheets_on_surfaces::a_threaded_shank_run_out_and_pointed`,
`sheets_on_surfaces::a_line_screwed_about_a_cylinders_axis_at_its_radius_is_the_cylinder`.

**A sheet that is a cylinder is read as that cylinder, by `same` and by `intersect` alike**
(`ssi::sheet_cylinder`, `sheets_on_surfaces::a_threaded_shank_run_out_and_pointed`): a line along a
screw's axis screwed about it (`Blend::screwed_line`, the section and its image carried back one) is
the cylinder about the axis through the line — a thread's crest one with its shank's cylinder, two
such crests one with each other, and a thread's root meeting a point's cone in a circle, exact.

## An edge lying along a face crosses its edges where their enclosures say

**Gate:** `sheet_rounds::splines_lying_in_a_face_cross_where_they_cross`,
`sheet_rounds::splines_cross_wherever_they_are_carried`,
`sheet_rounds::the_bezier_dome_block_rounded_along_one_top_edge`,
`sheet_rounds::a_sheet_carried_on_is_the_same_sheet`.

**An edge lying along a face crosses its edges where their enclosures say**
(`query::enclosed_crossings`, which the Boolean reads where `query::crossings_in` has no closed form
— `crossings_in` reads one curve against a surface carrying the other: a line's plane square to the
face, an ellipse's plane, and a circle's plane — or its cylinder where the plane's reading is
refused (#942 F3: a bull-nose's round touches its flat end's plane all along the circle they share,
so a curve on the round reaching that circle touches the plane, a double root no search proves, and
crosses the cylinder square; the plane first, since a helix about the circle's axis lies on its
cylinder and crosses its plane), and a traced curve of two algebraic surfaces against each surface
in the plane's stead (below) — its meetings' crossings still searched by `meeting::crossings` within
their reach): where neither is a line or a conic, pairs of their stretches whose enclosures
(`Enclosed`, a spline's poles restricted to the stretch; `Curve::bounds`, a span's whole hull, never
shrank and the search gave up) stand apart by more than `8 tol` are dropped, the rest halved until
each is a hundredth of its curve's box, and from each pair left Gauss–Newton on `a(s) − b(t)`
settles the crossing — at rest where a step moves neither point by more than its rounding, a part of
the point's own size and not of the parameter's; none where 4096 pairs read or 256 left, or where a
root is shallower than `ssi::SHALLOW` — one curve running along the other (a face's edge and a round's cut of the same
sheet at the same cap, where Newton's method settles anywhere, and `meeting::crossings`, which
`boolean::along_one_another` guards only where they run along each other whole, read a crossing
every few hundredths) or touching it — which leaves the edge unsplit as before. So a flat root finds
its crossing (`Arrangement::flat_roots`): a fillet's canal cut off at a cap touches the side its
contact lies along, and the solid's edge where that side meets the cap touches the canal at a root
placed only by the fit's tangent, 1.8e-6 along the edge from where the contact, lying along the
side, crosses that edge; read, that crossing is the root, and the arrangement's pieces close round
it, where unread they did not ("a plane's pieces do not close"). The round of brep-bench's case is
held to its volume integrated from the patch alone, section by section along x, the ball's arc in
each from its centre 1 under the patch on the plane y = 1, to 1e-7 (it agrees to 1.2e-8), in 0.3 s:
`sheet_rounds::the_bezier_dome_block_rounded_along_one_top_edge`, with
`a_sheet_carried_on_is_the_same_sheet` and `splines_lying_in_a_face_cross_where_they_cross`.

**A flat root at a crossing found beside its edge is that crossing** (#1154), and is taken to no
other along the stretch: a round's contact on a carrier, touched along it by the round's canal, is
crossed there by another round's trimmed edge 1.6e-5 from where the contact ends at the next wall,
and moved onto that end it left the carrier's face cut on one side only ("two of its cells joined
round an edge"; gate, in the solver's suite, `benchy::the_bands_rounded_rims_are_the_references`).

## A line or a conic crosses a traced curve of two algebraic surfaces where it meets both

**Gate:**
`swept_partway::the_bull_nose_swung_partway_its_meridian_beside_its_foot_stops_inside_the_ring`; in
the solver's suite `round_onto_round::a_boss_across_a_trays_filled_wall_is_its_closed_form`.

**A line or a conic crosses a traced curve of two algebraic surfaces where it meets both**
(`query::crossings_in`): its roots on each surface in closed form, its stretch read past its ends by
the reach, kept where they stand within the reach of the trace inside its stretch, one place once —
no search along the trace — and an end of the trace standing within the reach of the carrier a
crossing there, as an end on a surface is (`settled`): where the carrier touches one of the
surfaces, the touch places its root only to about the square root of the tolerance, and a tray's rim
circle, lying in the plane its fillet's cylinder touches where the fillet's trace ends, was crossed
a hair beside that vertex, at the reach, or not at all, and the round across it refused
(`round_onto_round::a_boss_across_a_trays_filled_wall_is_its_closed_form`). It is read on its plane
(or cylinder) as above only where it lies in both surfaces, or where a reading is refused. On the
plane, a trace whose two surfaces touch where it ends, and touch the plane there too, is a search no
enclosure helps: the bull-nose's round turned (brep-bench's
`swept/bull-nose-swung-partway-into-ring-sector`) meets its turned ring in a trace ending where both
tori touch the floor's plane, and leaves the plane as the fourth power of the way along; its
enclosures beside the tangency prove nothing wider than a few hundred-thousandths of its parameter,
and fourteen such readings took four fifths of the build's search boxes and two thirds of its time.
Read on the tori, the floor's circle lies in the one and touches the other, a run the closed form's
Taylor model proves (`conic_algebraic`): the same 15 faces, volume and area, in 4.2 s for 6.5.
`swept_partway::the_bull_nose_swung_partway_its_meridian_beside_its_foot_stops_inside_the_ring` is
the gate.

## A minimum is a `util::roots::Least`, its place and its value named, never a pair

**Gate:** `roots::brent_finds_the_minimum_of_a_parabola_and_of_a_quartic`.

A minimum is a `util::roots::Least`, its place and its value named, never a pair.

## A plane across a sheet one linear span across meets it in its first row's curve carried there, exactly

**Gate:** `swept_speed::a_plane_across_a_swept_sheet_meets_it_in_its_curve_carried_there`.

A plane crossing a sheet one linear span across whose second row is its first moved by one step is
met in the first row's curve carried along the step onto it (`ssi::intersect`), exactly, not traced
and fitted.

## A line's or an edge's crossings with a sheet's face are searched on the face's own stretch of the net

**Gate:** `patch_layers::a_patch_folded_over_its_rim_is_notched_across_the_rim`.

**A line's or an edge's crossings with a sheet's face are searched on the face's own stretch of the
net** (#1013, `Located::read_surface`). For the solid's rays and for the arrangement's edges against
faces, a face whose surface is a B-spline net is read on that net cut down to its parameter box,
grown by a sixteenth each way (`Located::grown_parameters`, the box the rule above cuts to;
`Net::segment`, the same surface at the same parameters, cut once a face, and only for a face a ray
or an edge reaches). No crossing past the face's parameters is a crossing of the face.
`rust/cad-kernel/examples/patch_fuzz.rs` reads the folded patch at random (patch, trim, box), every
Boolean against its closed form, whole net and cut down.

A face's **outward normal** is read on that surface too (`Located::outward`): a face family's
wall folded back past its cuspidal edge holds a second layer at a point beside the fold, and a foot
found on the whole wall may settle on it, its normal turned against the face's. The trim's verdict
on a piece and the judge's reading of each face's side go through it: the 14-tooth helical rack's
flank, read on the whole wall, was settled facing behind at one point and ahead at the rest, and its
built solid judged with a face turned against it that was not
(`swept_helical_rack::a_helical_rack_hobbing_fourteen_teeth_takes_its_transverse_sections_volume`,
slow).

## A plane meets a face family's wall of lines in closed form, rail to rail through its fold

**Gate:** `swept_helical_rack::a_plane_meets_a_flanks_wall_from_rail_to_rail_through_its_fold`.

**A plane meets a wall whose run is a line in closed form** (`ssi::wall_plane`): the wall's rulings
are a flat face's characteristic chords, `S(u, s) = A(s) + u (B(s) − A(s))`, and the chord at `s`
crosses the plane `n · x = h` at `u = α / (α − γ)`, `α = n · A − h`, `γ = n · B − h`, wherever the two
differ in sign. The meeting is `C(s) = A + u (B − A)` over each stretch of the interval where they
do, ended where a rail crosses the plane (`α` or `γ` nought, its root halved to the rounding) or at
the interval's end, fitted as the cubic interpolating `C` at parameters `s`, its samples halved
until it stands within a quarter of the tolerance of `C` between them. `C` is as smooth in `s` as
the wall is, through the cusp it has in space where the plane crosses the wall's fold (the rail
there the wall's edge of regression, the chords tangent to it, `C′` nought): marched along
`∇a × ∇b` instead, the turn grew without bound toward it, the march stopped 1.3e-3 short of the
rail, and the fit by chord length strayed off both surfaces (the 14-tooth helical rack, its reach's
end plane across the flank's wall beside the undercut, the reach's end left open in the trim). Any
other wall, a ring's, one where a rail touches the plane without crossing it, or one where the
plane holds a chord is traced as before.

## A face's parameter box is grown only while its net stays regular

**Gate:** `patch_layers::a_cuspidal_patch_trimmed_nearer_is_sliced_through_its_cusp`,
`patch_layers::a_pinched_patch_trimmed_nearer_is_sliced_beside_its_pinch`.

**A face's parameter box is grown only while its net stays regular** (#1013 T3, T4,
`query::regular_growth`). The box `grown_parameters` returns, which every reading above uses, is
grown a sixteenth each way. On each side the added strip is read on a 4 × 17 grid across the other
parameter's grown range, corners included. That side's growth is halved, at most twelve times, while
anywhere in the strip `S_u × S_v` falls below half its least along the face's own edge, or turns
more than 60° from the normal at the face's edge beside it. A fold flips the normal, and a pinch
`(s³, t³, st)` turns it about the point however narrow the region where `S_u × S_v` is small, so no
sample need come near either. A face's own edge at a pole reads nought there and holds nothing back.

## A march ends where it can go no farther on a pair of sheets

**Gate:** `swept_tube::the_crossed_members_combine`,
`traced_touches::a_march_to_a_sheets_fold_ends_at_the_vertex_on_it`.

**A march ends where it can go no farther on a pair of sheets** (#1013, `ssi::trace_landing`). Five
ends, each read where the march stands, none needing the faces:
- **landed back where it stood**: eight steps running that each carry it on less than a thousandth
  of their length (a fitted sheet's foot held, each 1e-4 step landing 1e-8 on);
- **run back onto its own path**: asked every sixteenth step of the path but its last four points
  (`on_path`), a point within a quarter step of it. A meeting crosses itself only where a surface is
  singular or the two touch, so a march come back anywhere but by its start entered a loop, and ends
  where its second lap began (by its start, a closed curve);
- **across a sheet's fold**: a sheet's normal turned about between two points of a march, which a
  regular march's few degrees a step never do. Past it the meeting runs on the net's other layer,
  which no face on one layer holds; carried on, the crossed tori's meeting beside B's sheet's
  near-singular point turned back along itself and was fitted 7e-4 off both sheets. **At the vertex
  an edge crosses the other surface at, where one lies a step ahead** (#1041, `ssi::vertex_ahead`):
  the fold is then the sheet's own edge (a sweep's cuspidal rail), and the march comes on by shorter
  steps to a quarter of a step from it and ends at it, as it does where a step leaps to the net's
  other layer beside the fold or lands on the vertex, where the sheet has no normal. No nearer:
  points a rounding apart beside a cusp are out of order, and the fit through them leaves the
  surfaces. Ended up to a step short (1.2e-4), the hypoid gear's wall left its vertex to a stub, and
  its cut was arranged three times over (136 s for 25).
  **A step is projected on the layer the march stands on** (`on_its_layer`): beside a fold a step's
  end stands off the sheet by the curve's sag, nearer the layer behind, and its nearest foot is
  there. So where the normal turns about, the step is projected again from the feet of the point it
  leaves, and the march ends only if it turns about there too (the gate's sheet, read to a
  thousandth of its size, held the march on its layer by its warm foot; read exactly, the march
  ended 0.023 short of the vertex and left a stub);
- **at a touch, one point**: a march arriving at a touch known within `8 tol` ends at the point it
  is known by (`end_at_touch`), where its other branches leave from; settled again from the arriving
  march, the sheets' touch at the crossed tori's shared pose stood 8.4e-6 off itself, two vertices
  twice the tolerance apart, and the face's cut through it did not close;
- **short of a touch this trace knows, at it**: once every march has run, an open curve whose end
  stopped within a touch's reach and heading for it, a touch this trace leaves branches from, is
  carried on to the point the touch is known by (the fourth branch ended 4.8e-3 short of the touch
  its three others leave). Asked as the march stops, the touch was not yet known; and a touch the
  trace never met is left to the meeting known beside it (`round_onto_round`'s boss, its torus
  touching the plane at the plane's edge, where the march ends at its step).

## touch_near takes sixteen Newton steps: a touch it finds is settled in a dozen

**Gate:** none yet.

`touch_near` takes sixteen Newton steps (`TOUCH_STEPS`): a touch it finds it settles in a dozen, and
the crossed tori asked it a hundred times beside their folds, most running all of thirty-two to
nothing.

## A sheet's grid seeds settle each sign change by false position and drop a side the foot leapt across

**Gate:** none yet.

A sheet's grid seeds settle each sign change by false position (Illinois) and drop a side at once
where the distance changes by more than twice its ends stand apart (a distance is 1-Lipschitz, so
the foot leapt; halving gave such a side up after forty readings).

## A traced meeting is read on the layers its march walked

**Gate:** `swept_tube::the_crossed_members_combine`.

**A traced meeting is read on the layers its march walked** (`geom::Traced::feet`, `Traced::at`,
`Surface::side_from`). A march holds each point to a sheet from the last one's foot, so its points
lie on one layer of the net where the sheet comes back near itself; nothing said which. A point of
the curve between two marched points was pulled onto both sheets by the sheets' signed distances
from the thread's last foot on each (`Surface::side`), which is the march's own while it marches and
whatever the thread read last after. Each point's feet are now read once, carried along the march
(Newton's from the last point's foot where it lands within a millionth of the point's size, searched
where it does not, and a searched foot replaced by the next one's carried back, so a vertex where
the layers cross takes its neighbours' layer), and a curve's point is pulled onto each sheet from
the foot of its nearest marched point. Read so, the crossed tori's union, difference and
intersection hold inclusion–exclusion to 1e-8 — and with the members' sheets fitted otherwise, where
the reading from the thread's last foot built a wrong union — the same with one core or four, each
in about half the time (no search of the whole sheet a point). Read from a cold search's foot, or
the nearest one, a chord's point beside the double curve went onto the other layer wherever that was
nearer, and every Boolean refused. Every reading of the curve is so (#1034): its point, its rates
(`Traced::d1`, `d2`, the gradients read on the same layers) and its points pulled onto both sheets
once (`traced::read`), each from the feet of the point nearest (`Traced::hint`).
`swept_tube::the_crossed_members_combine` is the gate.

## A spline extruded meets a surface the same all along it in closed form

**Gate:** `brep::an_extruded_spline_meets_surfaces_along_it_in_closed_form`; in the solver's suite
`planar_subtraction::a_flanks_prism_meets_the_tip_and_the_chamfers_in_closed_form`.

**A spline extruded meets a surface the same all along it in closed form** (#644, `ssi::extruded`):
a plane along the extrusion or a cylinder about a line along it in the lines along it through where
the spline crosses or touches that surface, exactly; a plane across it (square to it, or at a slant
meeting each line along it at `ssi::SHALLOW` or more) in the spline carried along it onto the plane,
its poles carried, exactly (and a line's in a line); a cone about such a line in the spline carried
along it onto the cone, a quintic over the spline's own parameter on its knots each twice more
(`nurbs::interpolate_on`, so the spline itself is held exactly and only the height is fitted), a
span halved where it strays past a quarter of the tolerance. Only where every meeting is steeper
than `ssi::SHALLOW` and no two crossings may hide between the samples crossings are read at (the
distance turning there within the tolerance of zero or past it): a touch or a crossing nearly one (a
tool's side in the pocket it cut, along the pocket's wall) is traced, where touches are read.
`brep::an_extruded_spline_meets_surfaces_along_it_in_closed_form` and
`planar_subtraction::a_flanks_prism_meets_the_tip_and_the_chamfers_in_closed_form` are the gates.

## Two surfaces' meeting is complete, computed once a pair of surfaces and handed to every two faces on them

**Gate:** `meeting::a_planes_meeting_with_every_kind_is_complete`,
`meeting::a_toruses_meeting_with_every_kind_is_complete`,
`meeting::a_sheets_meeting_with_a_sheet_is_complete`,
`meeting::two_equal_cylinders_crossing_meet_in_branches_crossing_twice`.

**A2, the meeting** (`brep::meeting`): two surfaces' meeting over boxes of their parameters as
branches (each crossing or touching all along), singular points (a touch alone, or branches
crossing) and coincidence, complete — boundary crossings, every critical point of one's distance
across the other's parameters (a closed branch encloses one; one at zero is a touch), and between
analytic surfaces `ssi::unseen`'s proved search for the rest; an arrangement computes each pair of
surfaces' meeting once (`meeting::Shared`, surfaces the kernel holds the same one index) and hands
it to every two faces on them — a closed form found the first time, and a traced meeting traced over
the box every face on the two surfaces fills, kept, and handed to every later pair of faces on them,
which are seeded only off it, so one meeting curve bounds every face that uses it, traced or not.
`meeting::a_*_meeting_with_every_kind_is_complete` (every pair of the kernel's surface kinds, seeded
placements, against a dense sampling of one across the other) and the singular-point cases are the
gates.

## The zero set of a scalar function over a rectangle is traced in pieces within the caller's tolerance in space

**Gate:** `zero_set::a_circle_and_an_ellipse_inside_a_rectangle_are_traced_closed`,
`zero_set::the_union_of_two_discs_is_two_arcs_meeting_at_the_circles_crossings`,
`zero_set::a_long_meeting_all_but_tangent_is_answered_beside_under_a_lipschitz_bound`,
`zero_set::the_pieces_through_a_callers_seeds_alone`.

**The zero set of a scalar function, traced** (#942, `brep::zero_set`): where a sheet is trimmed by
its depth inside a union of poses rather than by meeting other surfaces, the trim is the zero set of
`f(u, v) = min over s of g(u, v, s)` over a rectangle of the sheet's parameters, and
`zero_set::trace` returns it as pieces whose chords keep within the caller's tolerance of it in
space, each point carrying the minimiser, cut at corners where the minimiser switches
(`End::Switch`, solved as `g(·, s₁) = g(·, s₂) = 0`) and at the rim and given inner edges (fold
curves; a touch of one, `f` vanishing to second order, is reached as a seed found there, never
solved for), or closed. Seeds come from the rim and the edges (sign changes and touches), the
caller, and a halving search: with `Field::bound` enclosing `f` and its gradient, each cell is
cleared, shown monotone in a parameter (no closed curve inside; its edges' zeros isolated by the
bound and seeded), or halved to the tolerance and answered beside a traced piece or returned in
`Search::unresolved` — so every component is traced but one within the tolerance of another, one in
an unresolved cell, and a touch of an inner edge between its samples (they are sampled at the
caller's feature size); with a Lipschitz bound alone what it does not clear is answered beside a
traced piece within the feature size of it, at once, and with none the search is sampled
(`Search::sampled`): cells' middles pulled onto the zero set, rays from `f`'s critical points. The
march steps by arclength in space, corrects by Newton along the gradient held to half the step,
keeps a step only where its chord's quarter points, each pulled onto the zero set, moved no farther
in space than the tolerance (not `|f| / |∇f|`, no measure where a sheet's rates all but coincide)
and are undercut by no other branch, and refuses by name a step under the rounding.
`zero_set::through` traces the pieces through the caller's seeds alone, with no boundary seeds and
no search, and says so (`Search::sought` false). Every number is the caller's tolerance or feature
size, the rounding's or structural (#942 F6). `zero_set::*` are the gates: loops inside a rectangle
(one a fiftieth of the feature across, two a two-hundredth apart), the union of two discs with its
corners at the circles' crossings, a parabola touching an inner edge and a cusp ending on one, a
curve rim to rim and one touching the rim, a ball's depth swept along a line and round a circle (a
stadium, an annulus), a long meeting all but tangent under a Lipschitz bound, and `through` from one
seed.

## A sheet lying in a plane is that plane over its patch

**Gate:** in the solver's suite
`closed_class::a_fitted_sheet_lying_in_a_candidates_plane_is_one_surface_with_it`.

**A sheet lying in a plane is that plane over its patch** (#780 C4): a B-spline surface every pole
of which stands within the tolerance of a plane lies within it everywhere (its poles' hull), and
`ssi::same` reads the two as one — a coincidence, not a touch to trace — so a piece of either on a
face of the other is one face of the complex naming both; a point is on a face whose surface is the
same as its own only where it is on that face's patch too, where the surface has a rim
(`query::Located::face_holds`), not where the sheet's foot is clamped to the patch's edge
(`closed_class::a_fitted_sheet_lying_in_a_candidates_plane_is_one_surface_with_it`).

## A B-spline's reading against a plane proves a run where its heights are enclosed within half the tolerance

**Gate:** none yet.

A non-rational B-spline's heights over a plane are its distances from it, so its reading against a
plane (`query::spline_plane`) proves a run where a stretch's heights are enclosed within half the
tolerance (`HeightsWithin`), settled as one meeting: a contact curve running in the plane of a
torus's seam circle over a stretch read 185 roots a hair apart and was halved past any search's
boxes (#880 Q1b).

## A branch arriving at a touch along an edge joins it

**Gate:** `swept_contacts::a_contact_carried_back_through_its_start_pose_is_arranged_with_it`.

**A branch arriving at a touch along an edge joins it** (`boolean`'s `landing`,
`ssi::trace_landing`, #880 Q1b): along the edge, one surface stands off the other by `d²(c(s) +
O(d))` a distance `d` across it, so a transversal branch of the two's meeting leaves the touch where
`c` changes sign, and near it the two part too slowly for a march to land. A march stopped beside
such an edge is followed down to it — at gaps halved to the tolerance, the branch's root along the
points that far off the edge nearest the last — and ends where the last two levels run on to the
edge, a point of it, one curve; it stopped short before, the stop read as a touch of its own whose
other half-branches were traced along the edge, and the pieces did not close
(`swept_contacts::a_contact_carried_back_through_its_start_pose_is_arranged_with_it`, the leaning
torus's carried contact re-entering the start pose it touches along its rim).

## A touch along a line has no half-branch to march

**Gate:** `cone_points::two_cones_tangent_along_a_generator_by_the_general_road`.

**A touch along a line has no half-branch to march** (`ssi::touch`, `touch_along`): where the two
are tangent along a line, a touch's quadratic is singular along it, and the branches read off it are
the rounding of its least eigenvalue, leaving the line by a few degrees (6° at a Meissner body of side
412). So where the quadratic is near enough singular for its branches to lean on one another, its
near-null way is read by the touch itself: the two surfaces' gradients at a point a short way along
it, settled across it, still parallel, the two are tangent along a curve there and the touch gives
none (`None`) — whether or not that curve is an edge of either, where a list of the edges the two
touch along was asked before. The step the quadratic is differenced by is of the size of the
surfaces' curvature *at the point*, a cone's its radius of curvature there, not at its frame's
origin, and never below what rounding allows: by a step a cone's frame at its apex set, the
quadratic was noise. Two cones tangent along a generator both faces' edges lie on — the cone a grown
Meissner body's rounded edge's tip sweeps, beside the wedge of a sharp edge from the same corner —
were read with a touch on the generator whose half-branch along it was marched, along the touch, and
refused as nearly touching.

## A touch along a line that is no edge is its ridge, and a branch crossing it crosses where the two curve alike

**Gate:** `cone_points::whole_cones_touching_along_a_generator_by_the_general_road`,
`cone_points::whole_cones_crossing_along_a_generator_by_the_general_road`,
`cone_points::a_cone_lying_along_a_cylinder_by_the_general_road`,
`cone_points::a_cone_lying_along_an_extruded_spline`.

**Two surfaces tangent along a line that is no edge of either, their pair with no closed form**
(#1183), meet in the line, read off its ridge, and in what else the march finds:

- **The ridge is stepped by the surfaces' curvature at each of its points**
  (`Surface::feature_at`), and **ends at a cone's tip the other surface passes through**, a step on.
  A cone's radius at its frame's origin is nought where that is its apex: stepped by it, a ridge ran
  out of steps half a unit on, and one ran in nineteen pieces; stepped past a tip it stopped short
  of it, and the seed at the tip was held by no branch. A point is held beside a branch
  (`on_a_branch`) by the curvature at it too.
- **A branch crosses the touch where the two surfaces' normal curvatures across it are equal**
  (`boolean::arriving`): a distance `d` across it they stand `d² (c(s) + O(d))` apart, `c` half those
  curvatures' difference, so the crossing is a root of `c` along the touch alone, read from the
  curvatures. About the point itself nothing settles: it is degenerate to the third order. A march
  the shallows stop beside a known touch, at a degree and as far as a radius off, is followed down to
  that crossing; before, it was refused there, or ended at a touch read 5e-5 beside the line. The
  crossing is its point's alone, so it is sought once for the two ways a seed is followed
  (`boolean::crossing_near`, #948; `cone_points::a_crossing_of_a_touch_is_sought_once_a_point`).
- **A seed standing in those shallows** is followed down to the crossing one way and walked out the
  other (`ssi::trace_landing`).
- **Once a ridge gives a touch along a curve, the march is asked again** with it known
  (`meeting::marched`), before the meeting is marched in both surfaces' parameters, which runs through
  a crossing without a vertex there. It is taken only where every curve of it that comes to the touch
  ends on it: against a rolled round's canal, whose distance is too rough to be followed down, one
  stopped beside the touch and the arrangement did not close
  (`ctc_booleans::a_band_in_common_with_a_rolled_round_finishes`).

## A cone and a cone or a cylinder tangent along a generator meet in that line and a conic

**Gate:** `cone_points::two_whole_cones_tangent_along_a_generator`,
`cone_points::two_whole_cones_tangent_along_a_generator_crossing`,
`cone_points::a_cone_lying_along_a_cylinder`,
`cone_points::two_cones_tangent_along_a_generator_both_faces_end_on`.

**A cone and a cone or a cylinder tangent along a generator meet in that line, twice over, and a
conic** (`ssi::along_a_generator`, #1170): with `x` along the line, `h` along their shared tangent
plane's normal and `y` square to both, each is `2 (t x + c) h + (t² − 1) h² = y²` (`t = ± tan α` and
`c = − t s` a cone's of half-angle `α` with its apex at `s`, `t = 0` and `c = ± r` a cylinder's), so
their difference is `h` times a plane: the tangent plane, holding the line, and one crossing it at
`x₀ = (c₂ − c₁) / (t₁ − t₂)`, holding the conic `y² + (1 + t₁ t₂) h² = 2 (t₁ x₀ + c₁) h` — an
ellipse, a parabola or a hyperbola as `1 + t₁ t₂` is above, at or below nothing, touching the line at
`x₀`. An ellipse is written exactly, an open conic as rational quadratic arcs, and only where it is
on the nappe each cone is. Neither the line nor the conic can be marched through `x₀`, where the two
part as the square of the way along it: whole cones so were refused as nearly touching, whichever
side of the tangent plane they were on.

## A plane through a quadric's asymptotic cone is tangent where its constant at the centre is rounding

**Gate:** `meeting::a_plane_holding_a_hyperboloids_ruling_meets_it_in_two_lines_at_any_tolerance`.

**A plane through a quadric's asymptotic cone is tangent where its constant at the centre is
rounding** (`ssi`'s plane–quadric closed form): the quadric's misfit to its meridian, or the
cancellation of the terms that constant sums — not its square root, the hyperbola's semi-axis,
against the tolerance, which a plane holding a hyperboloid's ruling exactly (some 1e-14 left, a
semi-axis of some 1e-7) failed at any tolerance finer, its rulings coming out as branches
(`meeting::a_plane_holding_a_hyperboloids_ruling_meets_it_in_two_lines_at_any_tolerance`).

## A plane tangent to a cone along a generator meets it in that line

**Gate:** `swept_closed::a_frustum_slid_aslant_closes_into_its_shadow_carried`,
`complex::a_block_tangent_to_a_cone_along_a_generator_touches_it_along_that_line`.

**A plane tangent to a cone along a generator meets it in that line** (`ssi`'s plane–cone closed
form, a plane through the apex leaning to the axis by the half-angle, judged by the gap): a cone
narrowing along its axis too, its half-angle below nothing (`build::cone`'s frustum from the larger
radius), whose tangent planes were traced and refused as nearly touching
(`swept_closed::a_frustum_slid_aslant_closes_into_its_shadow_carried`, a ruling slid into its
tangent plane against the frustum at its end poses).

## Parallel cylinders and cones touching along a line, and a ball in a torus's tube, meet in closed form

**Gate:** `swept_closed::round_tools_turned_part_of_a_turn_sweep_their_sections_by_pappus`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`.

**Parallel cylinders and cones touching along a line, and a ball in a torus's tube, meet in closed
form** (`ssi::parallel_touch`, `ball_in_tube`): two cylinders or cones whose axes are parallel and
whose sections' circles touch at two heights (their centres apart by the sum or the difference of
their radii) touch along the line through those points — a frustum at an end pose and the cone its
generator turns into about an axis along its own; a ball centred on a torus's middle circle with its
tube's radius lies in its solid and touches it round the meridian through its centre — where they
were traced and refused as nearly touching
(`swept_closed::round_tools_turned_part_of_a_turn_sweep_their_sections_by_pappus`).

## Two surfaces clear of one another, or resting at a point alone, meet in no curve, whatever their kinds

**Gate:** `cylinders_touching::rods_resting_on_one_another_or_apart_meet_in_no_curve`,
`resting_touches::a_ball_clear_of_a_cylinder_or_a_torus_meets_it_in_no_curve`,
`resting_touches::a_ring_resting_aslant_on_a_plane_meets_it_in_no_curve`.

**Two surfaces clear of one another, or resting on one another at a point alone, meet in no curve —
one rule, whatever their kinds** (#994 item 5, `ssi::apart`): where their least distance, signed
(less than nothing where they cross by so much), is more than the tolerance they are clear; within
it either way they meet at most about the pair of points it is reached at, and the touch there is
their whole meeting where it is alone by the very rule an arrangement reads a resting touch by
(`ssi::touch` definite, and `ssi::alone_over` over its radius, below) — read, as a ball resting on a
plane is, as meeting in no curve, and never traced. What is kind by kind is only the closed form of
the least distance and where it is reached (`ssi::least`): two cylinders whose axes lean apart, the
axes' gap less both radii (each bounds a convex rod, and the plane square to their common normal
between them keeps one on each side); a sphere and a plane, a cylinder, a sphere or a torus, whose
signed distance is the distance itself, that distance from the centre less the radius (it changes by
no more than the distance moved, so nothing of the surface is nearer the centre); a plane and a
torus, the core circle's least height less the tube's radius.

## How far a near-touch may spread is derived from the two surfaces' relative curvature, not borrowed

**Gate:** `cylinders_touching::rods_rest_at_a_point_from_a_lean_of_shallow_over_root_two`,
`resting_touches::a_ball_a_hair_off_a_tubes_axis_is_never_read_as_meeting_it_in_no_curve`,
`resting_touches::a_ring_resting_aslant_on_a_plane_meets_it_in_no_curve`,
`resting_touches::a_ring_resting_aslant_on_a_plate_is_its_own_volume_under_every_boolean`.

**How far a near-touch may spread is derived, not borrowed**: the two stand within the tolerance
over an ellipse about the touch `√(2 tol / λ)` long (`λ` the least size of their relative curvature:
for rods leaning `θ`, `sin² θ / (r + s)`, the ellipse `√(2 tol (r + s)) / sin θ`), which at a lean
of a millionth is the part's length, a touch along a curve the meeting's ridges read
(`meeting::marched`) and the faces tangent there are laid along. `alone_over` holds the touch's
distance to its second order out to its radius `2 SHALLOW / λ`, and two rods part only linearly past
`(r + s) / sin θ` — slower than the second order says from `2√2 (r + s) / sin θ` on — so they rest
alone exactly where `sin θ ≥ SHALLOW / √2` (0.71°), whatever their radii; where `λ` is too small
beside the larger curvature to read (`touch`'s `1e-6`) there is no point touch at all. Before, two
rods were read by a rule of their own, at a lean of `SHALLOW` (a degree, the sine below which a
trace is ill-conditioned) or more, and a ball by one of its own, against a cylinder or a torus off
their axes and core circle by more than the tolerance — so a ball `2 tol` off a tube's axis, within
the tolerance of it round the whole circle, met it in no curve. Nearer, or sunk in, they cross and
are traced as before (`cylinders_touching`: radii from 1 on 2 to 0.5 on 20 and of one radius, leans
from 90° to 2°, whole or ending at the touch, each Boolean the rods' own volumes; 0.5° and under
left to the trace; sunk a tenth, still crossing;
`resting_touches::a_ring_resting_aslant_on_a_plane_meets_it_in_no_curve`, a ring leaning 15° to 60°
on a plane or under it — resting, within the tolerance either way, and clear — in no curve, where it
was traced, sunk a hundredth traced, all but level never no curve;
`a_ring_resting_aslant_on_a_plate_is_its_own_volume_under_every_boolean`, built before by the
general method and now in closed form; and
`a_ball_a_hair_off_a_tubes_axis_is_never_read_as_meeting_it_in_no_curve`).

## Two cylinders whose axes lean apart meet in a graph over the lesser's angle

**Gate:** `crossed_cylinders::rods_crossing_square_at_radii_nearly_equal`,
`crossed_cylinders::rods_passing_a_hair_apart`,
`crossed_cylinders::a_groove_in_a_pockets_floor_through_its_ends_axes`,
`brep::surfaces_meet_in_curves_on_both`.

**Two cylinders whose axes lean apart meet in a graph over the lesser's angle** (#994, fixture 146;
`ssi::crossed_cylinders`, `cylinder_loops`): its point at angle `u` round the lesser is on the other
where a quadratic in the height along the lesser's axis holds, whose roots `h± = (−B ± √D) / A` are
the two branches. Three bands, for axes crossing (or passing a hair apart) at radii equal or nearly,
whose two loops come within `2 √(2 r δ)` at two necks: the radii's difference `δ` and the axes' gap
both within the tolerance — the singular case, the two ellipses crossing at the necks, as before,
and no wider (a plane through the necks, a pocket's floor through a groove's axis, meets the two
cylinders in curves that past the tolerance miss one another by `δ`); past it, where `D` keeps above
nothing all round (the lesser right through the other), two closed traces whose points are the
graph's, on both surfaces to rounding, no chord longer than a quarter of the branches' gap at its
ends, so a projection between two never crosses a neck to the other loop (marched, the trace jumped
between the loops at a neck, a cylinder's pieces not closing); and where `D` falls below nothing (a
loop turning back: the lesser cutting into the other's side, or one neck closed by an axes' gap), or
the axes lean under `SHALLOW`, traced.

## Two cylinders, cones or toruses a hair off one axis meet in branches proved, and not traced

**Gate:** `near_axis::leaning_cylinders_are_met_at_every_offset`,
`near_axis::cones_a_hair_apart_are_met_at_every_offset`,
`near_axis::a_torus_moved_by_a_hair_is_met_at_every_offset`,
`near_axis::toruses_a_hair_apart_are_met_at_every_offset`,
`near_axis::a_torus_leaning_about_its_own_centre_is_met`.

**Two surfaces of one kind whose normals nowhere part by `SHALLOW` are read one on the other**
(#1973, `near_axis::meeting`): cylinders and cones together, and toruses, moved, leaning, and of radii or
angles a hair apart. A trace has nothing to steer by there, for the two cross at the sine their offset is
of their size. But what parts them is a polynomial: the one's implicit at the other's point of an angle
and a height (two angles, on a torus), a few harmonics by a few powers. Its great terms are the two
surfaces' own and cancel; they are taken from one another once, in intervals, and what is left is
divided by its greatest coefficient. So the function read is of the order of one however near the two
are, and one reading serves every offset and all three kinds.

- **Its zeros are certified, not sampled**: a tree of cells over the two parameters, each shown to hold no
  zero, or the function shown to run one way across it, by interval bounds. So every branch is found, and
  each is a graph between the cells' sides it is followed by. It is fitted to a part of the tolerance.
- **Where two branches cross, or all but do, they cross exactly.** Every critical point the function is
  within the tolerance at is proved alone by Krawczyk's operator, and the function moved there by its own
  value: no more than two tolerances anywhere. Two congruent surfaces' branches cross so at any offset.
- **The two are one surface where what parts them is shown within a vertex's reach all over** (`ON_CURVE`,
  `near_axis::within`, which `ssi::same_over` asks past its own bound): one reading begins where the other
  ends. What a point moves by, `same_over`'s bound, is a cone's apex's way and not its wall's, and two cones
  2 tolerances apart were two surfaces, and too near to meet.
- **What is not proved is not answered**, and is traced as before: a cone whose apex is in or beside the
  part read, and a torus whose tube all but closes its hole. A torus leaning about its own centre by 2.5e-8 of
a radian, just past the reach, has its meeting moved by its frame's rounding farther than a vertex reaches,
and some of its Booleans are refused there, by name.

The meeting stays a trace to whoever asks its closed form (`Ssi::Traced`): its branches are kept beside it
(`Shared::branches`), and the arrangement lays them with no seed and no march.

## Crossed cylinders leaning under SHALLOW have no closed form, but those of one radius with axes that cross

**Gate:** `crossed_cylinders::rods_of_one_radius_crossing_at_a_small_lean`,
`crossed_cylinders::rods_of_one_radius_crossing_within_their_ends`,
`crossed_cylinders::rods_nearly_of_one_radius_at_a_small_lean_are_cut_right_or_refused`.

**The lean's bound is the meeting's, not the closed form's**: the graph keeps within the tolerance
of both surfaces down to a lean's sine of about `ε (r + s) / tol`, but two rods whose axes cross
meet at the lean itself where the lesser's normal lies along the plane of both axes (`n_a · n_b = ±
cos θ` there), so under `SHALLOW` the meeting is as ill-conditioned somewhere as `SHALLOW` bounds
every meeting by, a trace's included. Leaning by that little all along, and near one axis, they are read one
on the other (the rule above); else traced.

**But of one radius with axes that cross, the meeting is the two ellipses at any lean** (#931): their
planes are known by the axes alone, each square to the other. Off by `e`, in radius or between the
axes, the meeting moves by `e / sin θ` along the two, so `e` is held to the tolerance times the lean's
sine. A ball-end mill's half cylinders, a move and the next `3.8e-3` apart in their slopes, were
refused there as nearly touching.

## Two cylinders between the same two planes meet in two plane sections

**Gate:** `crossed_cylinders::cylinders_between_the_same_two_planes_meet_in_two_sections`,
`raster_moves::an_end_mill_fed_down_a_ramp_and_up_again_cuts_what_it_passes_over`.

**Two cylinders of any section, elliptic ones among them, that stand between the same two parallel
planes meet in two plane sections** (`ssi::between_two_planes`, #931). With `n` square to both axes,
each is `(n · w / h)² + l(w)² = 1`, `l` linear and nought along its own axis; where the first terms
are one, the meeting is `l₁ = ±l₂`. An upright mill plunged and fed down a ramp leaves such a pair,
the round wall and the oblique one its rim makes, meeting in the rim and an ellipse; traced, the
ellipse was not found at a ramp of 1° and the cut was refused. The half widths and the axes may part
by the tolerance times `h` over the widest half axis, and times the lean's sine under `SHALLOW`; past
it the pair is traced.

## Whether crossed cylinders' discriminant D keeps above nothing is proved from its enclosures, not sampled

**Gate:** `crossed_cylinders::rods_crossing_square_at_radii_nearly_equal`,
`crossed_cylinders::rods_crossing_at_60_at_radii_nearly_equal`,
`crossed_cylinders::rods_crossing_at_30_at_radii_nearly_equal`,
`crossed_cylinders::a_groove_in_a_pockets_floor_through_its_ends_axes`.

**Whether `D` keeps above nothing is proved, not sampled**: `D` is one formula over the angle, its
roots isolated from its own enclosures (`util::isolate`), so a dip below nothing narrower than any
sampling (a neck `√(2 e / r)` wide where the axes pass `e` apart) is never missed, and a dip to
within its rounding of nothing is a touch, traced; it was read at 4096 samples and a golden-section
search about each least one. A loop's chords are no longer than `LOOP_CHORD` (an eighth) of the
radius — sagging `r / 512` where the loop bends as the cylinder does, so `Traced::project` starts
well inside its basin — refined no finer than a chord within the arrangement's reach of its ends (`2
ON_CURVE tol`) or than the parameter parts, and a loop that would take more than `LOOP_POINTS`
points is traced, where it was cut off there and given as it stood. The gates are
`crossed_cylinders`: rods of 6 crossing at 90°, 60° and 30°, radii 0 to `1e-2` apart either way and
axes `1e-7` to `1e-4` apart, every Boolean either way the closed form's (the strips' parallelogram
integrated by Gauss–Legendre) to `1e-7` of what they share; and fixture 146's block, obround pocket
and groove in its floor through the ends' axes, its radius a micron to a tenth off or its axis a
tenth aside, in three orders, to its own closed form to `1e-10`. Still refused: radii `1.5e-7` to
`5e-7` apart (a tolerance to four), where the groove stands that far through or short of the
pocket's sides and floor edges — a sliver of the side no deeper than a few tolerances between lines
`2 √(2 r δ)` apart, which the arrangement cannot place — and rods of one radius with axes a hair
apart but where the march along `∇a × ∇b` is refused as shallow beside the necks and the loop is
marched in both surfaces' parameters (the bench's rods of 3.5,
`crossed_cylinders::rods_of_one_radius_passing_a_hair_apart`). Rods of 6 and 72 long, `1e-7` to
`1e-3` apart, at 90° (the second's axis leaning `6e-17` off square) are traced in space with steps
near 0.85 that cross a neck onto the loop's other side, `2 √(2 e r)` away, and close two loops each
passing two of the four seeds ("a shell of the arrangement is kept on one side of a cylinder and
dropped on another"), and at 60° and at 30° most are still refused as nearly touching.

## Two surfaces resting on one another at a point meet there alone, whatever their kinds

**Gate:** `resting_touches::surfaces_resting_on_one_another_are_their_own_volumes`,
`resting_touches::a_rod_resting_on_a_saddle_crosses_through_its_touch`,
`cylinders_touching::rods_resting_on_one_another_are_known_to_meet_at_their_touch`,
`resting_touches::surfaces_sunk_into_one_another_still_cross`.

**Two surfaces resting on one another at a point meet there alone, whatever their kinds** (#994 item
5): a definite touch (an elliptic one, its relative curvature `Q` definite) is read alone by the one
rule above, merged with #996's §3 (`ssi::alone_over`, over the touch's radius, whatever the faces'
size); #994 read it over eight discs `√(2 tol / λ)` (`ssi::resting`), refused past a twentieth of
the smaller face, and that reading is gone. `ssi::touch_near` finds the point by Newton on the
difference of the two exact unit normals over one surface's tangent plane, settled by the height a
step changes (a thousandth of `tol`), not by a step a fraction of `tol` long, which a small `λ` does
not let it reach. An indefinite `Q` (a saddle against a rod, two vaults' crown) is two branches
crossing at the point, which the trace starts from, as before. An edge whose search is refused where
a surface of its own rests on the other (a blend's seam circle through the point where a torus rests
on the blend) meets it there alone within the touch's radius, shown alone over it
(`ssi::alone_over`), a touch, the rest of its stretch searched either side (`boolean::resting_on`).
Where the two surfaces' least distance has a closed form, the touch `ssi::apart` reads is kept as
their known meeting — no curve, and that point (`ssi::meeting_resting`, `meeting::Shared::known`) —
and an edge lying in either is read against it by #990's one rule (`boolean`'s `on_known`): a touch
where it passes through the point, nothing elsewhere, no sample and no search; `resting_on` reads
only pairs whose meeting has no closed form (a torus on a blend). And in closed form, a ball whose
centre stands its radius or more from a cylinder or a torus meets it in no curve where its touch is
alone, by the one rule above (`ssi::apart`). The gates are `resting_touches`: rods across and at
60°, a ring and a ball resting on an R20 cylinder, an R20 torus and a frustum's side, every Boolean
either way the operands' own volumes (read the old way, six of the twelve refused: "nearly
touching", "a cylinder's pieces do not close", a seam circle "not proved"); the same sunk a tenth
still crossing; a rod resting on a torus's inner equator crossing through its touch (refused before:
"a shell of the arrangement is kept on one side of a cylinder and dropped on another"); and as
documents a hoop resting on a beam (on `main`: "a cylinder and a torus meet at …, where no edge
crosses, in a curve that could not be traced"), and the clevis of fixture 122's class, a band bowed
in under its eye, the eye blended into the top by R20 and every edge of the top rounded — the bowed
side's round a torus resting on the blend where the blend leaves the top — built and its boundary
the field's about that touch.

**Not yet**: a shallow crossing, not a touch — a rod sunk `0.01` into a frustum's side at 30° — is
still traced and refused as nearly touching.

## A touch is settled only where Newton has stopped converging on it

**Gate:** `pinch_points::equal_tori_side_by_side`.

**A touch is settled only where Newton has stopped converging on it** (`ssi::touch_near`;
brep-bench's tangent/equal-tori-side-by-side-*): the search above stops where a step changes the
height by under a thousandth of the tolerance, but along a branch of the meeting through the touch
the height is nothing everywhere, so a first step from a march along the branch rose nothing though
it left the point as far as the square of the march's distance from it. Two equal tori side by
side, their meeting two loops crossing where the tubes cross square, had one curve through the
crossing end 2e-4 along from where the other did: two vertices, and neither torus's cut closed (the
common part empty, the union refused). A step under the height's bar ends the search only where it
shrank by less than half the one before. The tori 6 apart at three bearings, every Boolean, are the
quadrature's 153.3096352426 to 1e-9.

## A march arriving at a cone's apex the other surface holds ends there

**Gate:** `pinch_points::a_cone_along_a_rods_wall`,
`pinch_points::a_cone_inside_a_rod_its_apex_on_the_wall`,
`pinch_points::a_cone_apex_on_a_torus_top_circle`,
`cone_points::a_march_along_a_lemon_ends_at_its_tips`, `cone_points::a_lemon_along_a_rods_wall`.

**A march arriving at a cone's apex the other surface holds ends there** (`ssi::apex_ahead`, in
`trace_landing`; brep-bench's singular/cone-along-a-cylinders-wall-*): the cone is singular at its
apex and the meeting crosses itself there, so a step across it landed on whichever branch the
projection took. A cone stood on a rod's floor with its axis on the rod's wall and its apex on the
top rim meets the wall in a loop from rim to rim through the apex; its march up one branch came back
down the other, the curve was fitted through that hook and inverted onto the cone's far side, and the
Boolean refused ("a shell of the arrangement is kept on one side of a cylinder and dropped on
another"). Where the apex lies on the other surface, within the step ahead and along the march's
way (its chord within 26° of the march's tangent), the march takes the apex as its last point. A
march that stalls drops the points that stood where the one before them did: one from the apex,
where the cone has no gradient, stood seven steps there, and the curve ending on them had no way
there, its pcurve on the cone run backwards. Each Boolean is the quadrature's 120.4389549151182 to
1e-9 at four bearings of the cone round the rod.

**A spindle torus's pole ends a march as an apex does** (#1172: `ssi::apices_held` reads `tips_of`). A
march along a lemon into its tip stepped across it onto the arc on the axis's other side: with a
plane through the axis it stopped 5e-7 short, went round both arcs as one curve, or hooked back in a
fit that ran off the surfaces altogether, and a lemon with its axis on a rod's wall was refused at
five of nine stands. Each march is now the meridian's arc from tip to tip, to 1e-8, and each Boolean the lens's
quadrature to 1e-9.

So too from the apex (the cone's seam crosses the other surface there, so the apex is a seed): a
march from it that comes back to it has gone round a loop, the meeting whole, and the other way round
is that loop again — a cone stood inside a rod, its axis a radius off the rod's and its apex on the
rod's wall, was traced round twice, end to end, a curve over its own path, and refused. And a
march from the apex leaves it along two branches with a corner between them, each a curve of its own:
joined, the fit through the corner bent round onto the other nappe, and the fit with no gap off was
the one whose cut kept and dropped a shell of the cone (the same cone of base radius 3 stood below
the rod's floor). Both are the quadrature's common part to 1e-9 at four bearings, every Boolean.

## Where a meeting turns a corner on a sheet's crease, the corner is found once and every leg ends there

**Gate:** `crease_corners::a_plane_cutting_a_vee_across_a_creased_sheets_ridge_combines_with_it`,
`crease_corners::a_vee_across_a_shallow_ridge_combines_at_every_tolerance`,
`crease_corners::a_drum_through_a_creased_sheets_ridge_turns_a_corner_at_each_side`,
`crease_corners::two_ridges_crossing_are_one_corner_of_four_legs`,
`crease_corners::a_plane_across_a_peak_of_two_ridges_turns_a_corner_on_each`.

Across a knot where a B-spline sheet's tangent plane jumps, its meeting with another surface is
continuous and no more: it leaves the crease on the far side its own way.  A march knows nothing of
that.  Its step, projected from the one side's tangent, landed a few tenths of a micrometre past the
ridge on the other slope, and each of a vee's two arms ended there, in no vertex they shared: a roof
cut by a plane tilted along its ridge was refused, "two of its cells joined round an edge" (#1280).

So the corners are found before anything is marched (`creased::corners`): the crease's own curve met
with the other surface, whose root is the point both arms run to.  The legs there are read, not
traced: along each side of each surface, the line the two tangent planes share, where it leads into
both sides.  Two legs turning by no more than a march's step may (`STEP_TURN`) are one curve passing
through, and no corner.  A corner is a touch in the march's sense from there on: a march arriving at
it ends there, and each leg no march arrived along is traced from it.  A seed on both
surfaces only by the tolerance is the corner's and starts no curve (`creased::is_corner`): one within
`Tol::on_meeting` of it at the sine the surfaces meet at, or on the crease at the sine the crease
crosses the other surface at.

Where a crease lies along the other surface, or a leg runs along the crease or crosses at under
`SHALLOW`, there is no corner read, and the meeting is marched as it was.  A sheet extruded or
turned from a creased profile is not read for corners.

## A cylinder touching a torus round a meridian meets it there and crosses it beside the meridian

**Gate:** `swept_door::a_bull_nose_along_a_line_an_arc_and_a_line_through_the_door_is_its_sweep`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`,
`touch_curves::a_spindles_lemon_is_not_crossed_where_its_outer_sheet_is`; in the solver's suite
`flat_faces::a_bull_nose_mill_slid_to_a_stop_inside_the_block`.

**A cylinder touching a torus round a meridian meets it there** (`ssi::tube_along_torus`): of the
tube's radius, its axis through a point of the tube's middle circle along that circle's tangent, it
is the ball there carried along the tangent and touches the torus round the meridian through that
point, where it was traced and refused as nearly touching (a bull-nose mill's round at an end pose
and the cylinder its meridian sweeps under a slide,
`flat_faces::a_bull_nose_mill_slid_to_a_stop_inside_the_block`) — **and crosses it beside the
meridian** (#880 K1), where the middle circle bends away from the tangent: at the height `h` across
the tube the cylinder's line `q = √(r² − h²)` in from the axis meets the torus's circle of radius
`R + q` at `±2√(Rq)` along the tangent, two curves from the meridian's lowest point to its highest
in closed form, laid through their points with their ends there. A spindle's lemon is crossed nowhere: at
each level it is the one circle of radius `q − R`, which the line `q` in touches at the meridian. It
was given its outer sheet's crossing, and a cylinder's edge ran by that to the lemon's corner and
back (brep-bench's `integration/nist-ctc-02`). Two tori touching round a meridian (`tori_touching`)
are read so too, a lemon's crossing on the part of a circle that is its own left to the march.

## A level circle screwed meets what the screw's axis runs along in closed form

**Gate:** `swept_closed::a_screwed_circle_meets_planes_and_cylinders_in_closed_form`,
`swept_closed::a_frustums_screwed_rim_and_ruling_meet_what_they_touch_in_closed_form`.

**A level circle screwed meets what the screw's axis runs along in closed form**
(`ssi::screwed_circle_meeting`): at each `v` the circle is level, so a plane square to the axis
meets the sheet in the circle the screw lifts there; a cylinder about the axis in the helices of its
points at that radius (`Iso`, one where it touches); a cylinder about another line along the axis (a
round tool's side at an end pose) where the two circles of that level meet, `A(v) cos θ + B(v) sin θ
= C(v)`, its two branches joined where they turn and ended at the circle where the two coincide —
its points written in closed form and handed over as a traced meeting, so no near touch is traced
(`swept_closed::a_screwed_circle_meets_planes_and_cylinders_in_closed_form`); a cone about another
line along the axis likewise, its radius `R(v)` the cone's at the height the circle has climbed to
(#780 C2: a frustum's rim screwed and the frustum at an end pose), each branch ending at the
coincidence on the roots of the coefficients' rates there — the circle's points square to the
centre's way on a cylinder, the feet of the cone's contact rulings on a cone, where the sheet
touches it (`swept_closed::a_frustums_screwed_rim_and_ruling_meet_what_they_touch_in_closed_form`);
any other plane (a sector's side through the axis) where its line in each level meets the circle,
the same branches (`branches`).

## A line screwed meets a level circle screwed by the same screw, and a cone, in closed form

**Gate:** `swept_closed::a_frustums_screwed_rim_and_ruling_meet_what_they_touch_in_closed_form`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`,
`countersunk_thread::a_flank_along_a_countersinks_generators_meets_it_in_one_curve_on_the_cone`,
`countersunk_thread::a_threaded_nut_countersunk_at_both_ends_is_its_bench_measures`.

**A line screwed meets a level circle screwed by the same screw, and a cone, in closed form** (#780
C2): the circle's sheet in the helices of the line's points the screw carries to the circle's height
onto the circle, `|w(u) − R_{s(u)} c₀|² = r²`, isolated by its enclosure, written once over `Num`
(`ssi::screwed_line_circle`, #814); a cone where each ruling meets it, `A(v) u² + B(v) u + C(v) =
0`, the two roots joined where they turn and a ruling the cone holds returned whole, the cut ended
on it at its limit — the roots of the coefficients' first differences across it, or where the sheet
touches the cone along it their second (`ssi::screwed_line_cone`, on `branches`, which reads a
screwed circle's meetings alike). A branch's end at a coincidence is that circle's point square to
the centre's way there, the way read across it (a one-sided reading leans by the hair and bends the
first chord, which its projection then slides onto the circle); points are added beside a turn,
where the roots part as a square root, and wherever either turns by more than `π/1024`, which a
traced edge's flux reads one stretch at a time.

The two roots are told apart by the sign of `√D`, `u± = (−B ± √D) / 2A`, never by which is larger:
where the line runs along the cone's generators (a thread's 60° flank against a 120° countersink)
`A` is nought but for rounding, one root stands at infinity on the side rounding chooses, and an
order by size swapped the finite root between the branches at every sample — 36,000 pieces of a
meeting that is one curve. The quadratic is the double cone's, so a root is kept on the cone's own
nappe alone (`r + h tan α ≥ 0`: the other nappe's points, three millimetres off the cone, threw the
projection onto it far out), as is a held ruling (the parallel flank's ruling lying whole on the
mirror came back as a line of the meeting), as the plane's ellipse is; and a root only within
`RULING_MARGIN` of the sheet's sides, where it leaves or enters that reach found by bisection
between the samples; the projection of a point run out to the line's double was a cold search at
every point. The turn of a chord is measured at the cone's radius where it stands, not at the radius
of the cone's frame, which is nought at an apex and made one trace of 2.4 million points.

## Two sheets of one level circle under one screw are one surface only where they share some of its turn

**Gate:** none yet.

Two sheets of one level circle under one screw are one surface only where they share some of its
turn (`one_screwed_circle`); apart along it they meet nowhere.

## A line meets a screwed level circle's sheet exactly

**Gate:** `swept_closed::a_line_meets_a_screwed_rims_sheet_exactly`,
`swept_closed::a_rims_sheet_in_closed_form_is_held_to_the_general_search`.

**A line meets the sheet exactly** (`query::line_screwed_circle`): the circle level with the line's
point is at the `v` its height gives, linear along the line, and screwed back the point's distance
from the circle's centre is `|A(t)|`; `G = |A|² − r²` has its roots isolated by bounds on `G'` and
`G''` over each stretch, so a ramp thinner than any sampled step has both crossings found — a ray's
parity, a solid's point location, by it (`swept_closed::a_line_meets_a_screwed_rims_sheet_exactly`:
a sampled search was wrong at seven of 400 points about a ramp half a millimetre a turn).

## A line along the screw's axis meets any circle's sheet exactly

**Gate:**
`swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`.

**A line along the screw's axis meets any circle's sheet exactly** (`query::line_along_screw`,
#791): the screw keeps a point's distance from the axis, so the line meets the sheet only along the
helices `ssi::screwed_circle_round` reads on its cylinder, each where it has turned round to the
line's angle; a touch helix read once and placed where the circle's distance from the axis turns,
the line tangent there (the seam of the cylinder a ball's pipe touches along that helix) meets the
sheet at the helix's own point whatever the rounding, where searched it was found at one lead and
missed at another and the helix crossed the seam uncut
(`swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`).

## A line along the screw's axis meets a straight edge's sheet in closed form

**Gate:** `countersunk_thread::a_line_along_a_screws_axis_meets_a_screwed_lines_sheet_in_closed_form`.

**A line along the screw's axis meets a straight edge's sheet in closed form**
(`query::screwed_line_helices`): the screw keeps a point's distance from the axis, so the line, at
radius `ρ`, meets the sheet only along the helices of the edge's points at that radius, the roots of
`|w₀ + u w₁|² = ρ²` in the edge's square to the axis, each where it has turned round to the line's
angle (`on_screw_helix`, as a circle's). An edge along the axis, at one radius, is answered only
clear of the line's radius; a root at an end of the edge, or a double root, is the general
reading's. Where `line_screwed_line` has `F ≡ 0` (the line and every ruling coplanar when turned
back) and was no form, a bore's seam against a thread's crest and root was searched at 0.45 s an
edge.

## A line meets a straight edge's screwed sheet in closed form where it crosses it cleanly

**Gate:** `enclosures::the_general_reading_holds_every_closed_form`,
`swept_closed::a_straight_edges_sheet_in_closed_form_is_held_to_the_general_search`,
`swept_closed::a_tetrahedron_screwed_is_built_to_the_benchs_measures`.

**A line meets a straight edge's sheet in closed form where it crosses it cleanly**
(`query::line_screwed_line`): the sheet is ruled, `S(u, v) = Q(v) + u W(v)`, so a line `p + t d`
meets the ruling at `v` only where the two are coplanar, `F(v) = (Q − p) · (d × W) = 0`; turned back
by the screw's turn at `v` the triple product is `α(v) + β(v) cos θv − γ(v) sin θv`, three
quadratics, its roots isolated by its enclosures, and at a root `F' = det[d, W, S_v]`, so a double
root is a line tangent to the sheet. Only a reading whose every root is simple, the line across its
ruling there, and clear inside or clear outside the sheet's square and the line's stretch is
answered so; a touch, and a meeting at an end of either, are the general reading's, by its rules
(`enclosures::the_general_reading_holds_every_closed_form`,
`swept_closed::a_straight_edges_sheet_in_closed_form_is_held_to_the_general_search`).

## A screwed circle's sheet meets a plane square to the axis in closed form, each run ended at the sheet's edge

**Gate:** `swept_closed::a_screwed_circle_meets_planes_and_cylinders_in_closed_form`,
`swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`.

**A circle's sheet meets a plane square to the axis in closed form** (`ssi::screwed_circle_level`),
each run of the circle's points reaching the plane ended where its `v` reaches the sheet's edge, not
the tolerance past it: the meeting's end is the vertex where the edge's circle crosses the plane, on
both (#791: set out a millionth past it, the meeting stood that far off the vertex where it, the
foot's rim and a touch helix touch).

## Two tori touching round a meridian meet in closed form

**Gate:** `swept_closed::two_tori_touching_and_a_plane_on_both_hold_every_piece`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`,
`swept_closed::a_ring_turned_about_an_axis_along_its_own_closes_into_its_sweep`.

**Two tori touching round a meridian meet in closed form** (`ssi`'s `tori_touching`: their axes
along one another, their middle circles at one height and touching, their tubes of one radius — a
torus at an end pose of a turn about an axis along its own, and the torus a meridian of it turns
into): the meridian, and in each level the one pair of the two tori's circles that crosses, as the
rim's branches are (`branches`), drawn in toward the tube's top and bottom, where they reach the
meridian tangent to the level circle.

## Two touching tori's crossing is read with the gap the touch says, not the centres' own

**Gate:** `swept_door::a_bull_nose_turned_from_a_pose_turned_two_radians_is_its_sweep`.

**The crossing is read with the gap the touch says** (#880 K1): the middle circles' gap `|R − S|` or
`R + S`, not the centres' own, and the crossing's `C = r₂² − g² − r₁²` written as `∓2 r₁ g` and a
product whose factor `(s₂ ∓ s₁) q` is exact — so at the tube's top and bottom, where the crossing
runs into the touch, `|C|` is the circle's `ρ` to the last bit and the branches end at the
meridian's points.

## A traced curve is the meeting read smoothly

**Gate:** in the solver's suite `traced_meeting::a_traced_meetings_rates_are_its_closed_forms`.

**A traced curve is the meeting read smoothly** (#1034, `traced`): at each of its points the
meeting's unit tangent `T = ∇a × ∇b / |∇a × ∇b|` and its curvature vector `K` in closed form (`n_a ·
K = κ_a`, `n_b · K = κ_b`, `T · K = 0`, each surface's normal curvature along `T` its distance's
Hessian on the analytic surfaces and its second fundamental form on any other, `Surface::bend`);
between two, the quintic of the arc length through both with their `T` and `K`, its length the fixed
point of `L = ∫ |P'|`, pulled onto both surfaces.

## A traced curve's parameter runs evenly along its length

**Gate:** `traced_meeting::a_wall_between_traced_rails_is_a_smooth_net`; in the solver's suite
`traced_meeting::a_traced_meetings_rates_are_its_closed_forms`.

**Its parameter runs evenly along its length** (`traced::read`): its `m` stretches over `[0, m]` as
before, but each point where the length run to it puts it (`Traced::parameter_of`), so its speed is
the same everywhere, through every point. A trace moved, reflected or mapped keeps its parameter at
each point (`Traced::carried`), so what was placed on it is where it was — by a similarity, which
scales every stretch alike; under any other affine map, which changes their lengths unevenly, a
trace's image is the image of the curve, `Curve::Affine`, smooth in its parameter as the trace is
(carried, its speed stepped at every point, and a ruled wall between two such rails needed a net
broken at each, `fit_net_broken`, gone). Whatever reads a trace by its points' indices converts
(`index_at`, `parameter_at_index`): `ssi`'s fit, a cut of a trace in `swept::general`, a bound's
chords.

## A traced curve's rates are the meeting's own at the point read, not differenced

**Gate:** in the solver's suite `traced_meeting::a_traced_meetings_rates_are_its_closed_forms`.

Its rates are the meeting's own at the point read (`Traced::d1`, `d2`): `C' = T (T · g')`, `g` the
guess the projection pulled, and `C'' = K v² + T (v K · g' + T · g'')` — not differenced, and not
nothing (`traced_meeting::a_traced_meetings_rates_are_its_closed_forms`: a spiric section's and two
crossed cylinders' tangent and curvature to 1e-9 against their closed forms, the speed with no step
at any point, the same all along it to a part in a million).

## A point's foot on a traced curve is sought by Newton from the chord nearest the point

**Gate:** `meeting::a_cylinders_meeting_with_every_kind_is_complete`.

A point's foot on it (`Curve::inverse`) is sought by Newton from the chord nearest the point, at the
parameter its foot on the chord stands at: with a pace swaying within a stretch, it started a step
off where a stretch nine times its neighbour's length bulged it, and Newton stopped 3e-3 short
(`meeting::a_cylinders_meeting_with_every_kind_is_complete`).

## A stretch of a trace beside a touch, or turning too far for its chord, is read on a parabola

**Gate:** `swept_closed::two_tori_touching_and_a_plane_on_both_hold_every_piece`.

A stretch with an end within `traced::CLEAR` of a touch, or turning too far for its chord (its ends'
tangents past 25° from it, or its curvature times its length past one), is **read between its points
on a parabola** (`Traced::between`: through the two and a neighbour, by their chords' lengths, where
the three run smoothly — chords within `SMOOTH_RATIO` of each other's length, turning by less than
`acos(SMOOTH_COS)`), then pulled onto both surfaces: a chord's sag, quadratic in it, stood off the
curve where two surfaces all but touch by more than the projection could recover, and onto another
branch of their meeting — a branch leaving a point where three surfaces touch pairwise read on the
wrong side of the circle it leaves along, and a piece of the arrangement lost
(`swept_closed::two_tori_touching_and_a_plane_on_both_hold_every_piece`).

## A ball's pipe under a screw meets what touches it in closed form

**Gate:** `swept_closed::a_ball_screwed_closes_into_the_pipe_about_its_centres_helix`,
`swept_closed::the_ball_end_mills_pipe_beside_its_side_is_arranged`,
`touch_curves::each_closed_form_for_a_touch_is_held_to_the_general_method`.

**A ball's pipe under a screw meets in closed form** what touches it: the ball at either end pose
round the great circle there (`ssi`'s `pipe_end`), and a cylinder about the screw's axis in the
helices of the circle's points at its radius, the roots of a trigonometric polynomial of degree two
round the circle, a touch where it only reaches nought (`screwed_circle_round`).

## A sheet a line square to a screw's axis screws into meets what the screw keeps in closed form

**Gate:** `meeting::a_screwed_lines_sheet_meets_what_keeps_the_screw_in_helices`,
`meeting::a_plane_holding_a_screwed_sheets_ruling_meets_it_in_the_ruling_and_a_cut_through_the_touch`.

**A sheet a line square to a screw's axis screws into meets what the screw keeps in closed form**
(`ssi`'s screwed meetings, a `Blend` of a line and itself carried by a screw): a coaxial cylinder in
the helices of the line's points at its radius (`blend::Iso`), one where the line passes at it (the
sheet touching it along the foot's helix, judged by the gap); another such sheet of the same pitch
in the helix of the point where the two lines meet carried level, none where they run parallel
there; a level plane in the one ruling at its height; any other plane in its cut `S(−α/β, v)`
(`blend::SheetCut`, **a new curve kind**: `α + u β` the ruling's reach to the plane), with the
rulings it holds as lines, read about the nearest held ruling by differences so the cut runs through
the point it touches the sheet at as exactly as anywhere.

## A plane's cut of a screwed line's sheet crosses each ruling it holds at that ruling's v, in closed form

**Gate:** `arrangement::a_meeting_crossing_an_edge_lying_in_the_other_surface_cuts_it_there`,
`meeting::a_screwed_lines_sheet_meets_what_keeps_the_screw_in_helices`,
`meeting::a_plane_holding_a_screwed_sheets_ruling_meets_it_in_the_ruling_and_a_cut_through_the_touch`.

**The cut crosses each ruling it holds at that ruling's `v`, in closed form**
(`SheetCut::held_along`, `query::crossings_in`; #885), and the two curves of the meeting are crossed
there (`crossings_among`), so an edge lying in the sheet along a held ruling — a tool's edge at a
sweep's end pose, its own sheet's ruling there — is cut where the cut leaves it, by the vertex
inside it, and the cut is laid from that point, not to the face's corner
(`arrangement::a_meeting_crossing_an_edge_lying_in_the_other_surface_cuts_it_there`). Two curves on
one sheet, each a rule `u(v)`, cross where the rules agree, and two planes' cuts of two such sheets
on one plane where the plane meets the sheets' helix (`query::crossings_in`); a point's foot on such
a sheet starts from the ruling level with it (`Blend::inverse`), with no search
(`meeting::a_screwed_lines_sheet_meets_what_keeps_the_screw_in_helices`,
`a_plane_holding_a_screwed_sheets_ruling_meets_it_in_the_ruling_and_a_cut_through_the_touch`, at
1e-6, 1e-7 and 1e-9).

## A cut beside its pole is read on its patch, and a curve is dropped as far only by proof

**Gate:** `enclosures::a_planes_cut_beside_its_pole_is_read_on_its_patch`,
`swept_closed::a_frustum_screwed_across_a_ring_sector_mills_its_tapered_groove`.

**A cut beside its pole is read on its patch, and a curve is dropped as far only by proof** (#880):
where a plane through the screw's axis cuts the sheet a nearly radial line screws into (a cone's
contact ruling, turned off the plane through both axes by a hundredth of a radian), the ruling runs
nearly parallel to the plane where it crosses it, and the cut's whole stretch on its patch is a
ten-thousandth of its `v` wide beside the pole where `β` vanishes. Its speed (`Curve::speed`) is
read over the stretches `v` is halved into where `u` enclosed may lie on the patch
(`SheetCut::on_patch`), not at even samples only, which missed it and read nought, so the span was
dropped as shorter than the tolerance; and a meeting's curve is left out as far from both faces
(`boolean`'s `far`) only where its enclosures over its own parameter, halved where one reaches the
faces' box, are each proved clear of it — a sample missing the box is no proof, and a stretch
enclosed unbounded or measured is never far. Without either, the sector's planes through the axis
left brep-bench's frustum screwed across a ring sector's groove walls uncut and the build was judged
wrong (`enclosures::a_planes_cut_beside_its_pole_is_read_on_its_patch`,
`swept_closed::a_frustum_screwed_across_a_ring_sector_mills_its_tapered_groove`, the bench's volume
and area to 1e-6).

## A cut is read off its patch beside a double root of β at once, however near nought β comes

**Gate:** `enclosures::a_planes_cut_beside_a_double_pole_is_read_off_its_patch_at_once`,
`swept_closed::a_tetrahedron_screwed_is_built_to_the_benchs_measures`.

**A cut is read off its patch beside a double root of `β` at once, however near nought `β` comes**:
where a sheet's rulings turn parallel to the plane and back (`β` nought to second order, `α` far
from it: a tetrahedron's edges screwed past the planes of its faces), `SheetCut::on_patch` reads
each stretch's `α` and `β` as the tighter of their natural enclosures and their Taylor forms about
its middle (`SheetCut::centred`; `u` likewise by its mean value), the one overestimating by the
stretch's width and the other by its cube; and a stretch whose `β` may still vanish — within
rounding of the root, where no enclosure keeps it from nought however narrow the stretch — is past
the patch where the least `|α|` over the most `|β|` is past its bounds (`SheetCut::beyond`), `u`
there or the cut run off to infinity. Read by the natural enclosure alone, `β` held nought over a
stretch as wide as the square root of its own width and over every stretch within rounding, so the
halving kept twice as many stretches every second level down to its finest: 2.4 million at its
last, nine seconds for one plane's cut, and brep-bench's swept/tetrahedron-screwed took 48 s where
it now takes under 2, the same solid to the byte. A held ruling, where `α` vanishes too, is
read by the divided differences of both (`u_held`).

## curve_surface drops roots off the surface

**Gate:** none yet.

`curve_surface` drops roots off the surface.

## A plane through a cone's apex meets it in the generators it holds

**Gate:** `apex_touches::a_cone_leaning_into_the_block_is_met_along_two_generators`; in the solver's
suite `brep::a_cone_cut_through_its_apex_is_its_part`.

**A plane through a cone's apex meets it in the generators it holds**, exactly (`ssi`'s
`plane_through_apex`: `R cos(u − φ) = −cos α (n·z)`, two where the plane leans to the axis by more
than they do; one, a touch, read as above; none left to the trace); traced, a plane cutting a cone
aslant through its apex crowded its steps toward the apex past a hundred thousand points and was
refused there as a near touch. `brep::a_ball_cut_through_its_poles_is_its_part`,
`meetings_through_a_balls_pole_split_it` and `a_cone_cut_through_its_apex_is_its_part` are the gate,
each case to its closed forms to 1e-9 and meshed closed at the bench's sag.

## A plane cuts a draft in its section where it is square to the pull, and in a curve exact over its own parameter where it leans

**Gate:** `drafted_rounds::a_plane_square_to_the_pull_cuts_a_draft_in_its_section`,
`drafted_rounds::a_plane_leaning_to_the_pull_cuts_a_draft_a_point_a_ruling`,
`profile_offsets::a_drafted_ellipse_cut_aslant_is_shrunk`.

**A plane square to a draft's pull cuts it in its section** (#1097; `drafts::Draft::cut`, in
`ssi::intersect`): a drafted curve's side (`blend::Blend` read as a draft,
[geometry.md](geometry.md)) meets a plane square to its pull in the curve's parallel at that
ordinate — `plane_parallel::PlaneParallel`, exact, one curve closing wherever the drafted curve does,
an end's own section where the plane holds that end within the tolerance — and no trace: a pad's
foot on the plate it stands on is that curve, and so is a ball's spine where it rolls between the two
(the plate's offset is such a plane and the side's a draft). One passing the face by meets it
nowhere. Traced, the foot was a fitted curve with two ends at the seam, which a closed round has no
period to run on.

**A plane leaning to the pull cuts each ruling once** (#1030; `drafts::Draft::slanted`): where every
ruling of a side closing round its curve is held to cross the plane inside the face, the cut is one
closed curve over the drafted curve's own parameter, the ruling's point on the plane in closed form
(`drafts::Slant`), its rate and its enclosure read from the curve's; where every ruling is held to one
side, there is none; and where a ruling may run along the plane, or the plane leaves the face across
an end, the pair is traced as any blend's. A side cut aslant, moved along its normal, has its rim
moved with it as the same kind of curve, the step in the draft's `(h, d)` being one at every ruling
(`drafts::Moved::cut`): traced, the rim's moved copy was enclosed so loosely that no wall beside it
settled at a corner.

## What leans off one curve meets in the plane of its ordinate and its distance

**Gate:** `drafted_rounds::two_drafts_of_one_curve_meet_in_its_parallel`,
`profile_offsets::a_drafted_ellipse_is_grown`.

**What leans off one curve meets in the plane of its ordinate and its distance** (#1030;
`drafts::drafts_meeting`, `drafts::in_normal_plane`): a point near a plane curve stands at one foot
`t`, an ordinate `h` along the pull and a distance `d` along the curve's normal, and there a draft of
the curve, or a sweep of a parallel of it along the pull, is one straight line, the same at every `t`.
Two of them meet where their lines cross, whole: the curve's parallel there, exact, or nowhere. A line
or a circle lying in a plane square to the curve stays at one `t`, so it meets a draft as it meets that
line: once, twice, or in a touch — the round about a drafted side's edge touching the side moved, a
double root no search settled. Held only where a point has one foot: the curve closing on itself and
bending one way all round (`drafts::bends_one_way`, enclosed), and nothing past the centre of its
sharpest bend (Blaschke's rolling ball); any other pair is read by the general forms.

## Two blends made alike are one surface

**Gate:** `drafted_rounds::a_drafted_pad_is_filled_into_its_plate`.

**Two blends made alike are one surface** (#1097; `ssi::same`): the same sections over the same
stretches under the same carry (a blend's sections stand in space; its frame places nothing) — a
face of a round's piece lying on the drafted side it rolls on, a copy of that side's surface —
where only two sheets of one screwed circle were known for one, and the two faces were traced
against one another from no seed, their shared stretch left an edge with one use.

## How far a point stands from a solid is proved to within a slack, whatever its walls

**Gate:** `distances::a_twisted_bars_distance_is_its_nearest_points`,
`distances::a_leaning_round_towers_distance_is_its_nearest_circles`,
`distances::a_bored_wall_is_read_only_where_it_is_left`,
`distances::a_point_is_read_the_same_whatever_was_read_before`.

**How far a point stands from a solid is proved to within a slack, whatever its walls** (#243;
`query::Distances`): a wall whose nearest point is no closed form (a blend, a family's wall) has
several feet, and Newton finds one of them; on a bar turned three times and a half, one point in
twenty near it was read at the wrong one. Its parameters are halved instead, the nearest tile first,
and a tile is left out only by proof, in intervals: no point of it is nearer than one found; or the
distance runs one way across it, and it holds no foot; or the squared distance is convex over it, and
its own nearest point is walked to and read. Only a foot is read, the way to it square to the wall: a
tile's nearest point on its rim is the tile's beside it or the edge's, and the wall's normal there
would say the wrong side of a corner. A foot past the face's edges is not read, the way to it from
any point the face has there crossing an edge nearer. Edges are sought the same way,
lines and circles in closed form, so no point of the boundary is nearer than the one given by more
than the slack. Points near each other start from what may hold the nearest point of any point of their
cell of space (`Cell`), by the same bounds: what stands farther from the cell's middle than the
boundary does, and the cell is across, is no nearer to any point in it. What is read does not depend on
what was read before: the tiles kept, and a cell's, are the same whichever point asks for them. The slack is the one asked, or, where an edge stands farther off its faces by the
B-rep's own measure, that (`slack()`). A surface or a curve not enclosed with a proof, a face without
end, and an edge farther off its face than its tolerance says are refused by name when it is made; a
point whose side of the solid no ray settles is read as nothing.

## A face bears on a face where the two share area

**Gate:** `bearing::a_ring_on_a_shoulder_bears_on_the_annulus_they_share`,
`bearing::flat_faces_bear_on_what_their_outlines_share_and_nothing_less_than_area`,
`bearing::what_flat_faces_share_is_what_the_boolean_of_their_prisms_makes_of_them`,
`bearing::a_shaft_bears_in_a_bore_of_its_radius_over_the_length_they_share`,
`bearing::a_cone_bears_in_its_seat_and_a_ball_on_its_washer`,
`bearing::a_film_a_solve_leaves_is_contact_and_a_thicker_one_is_not`,
`bearing::a_ring_bears_in_its_groove`, `bearing::a_swept_wall_bears_on_one_of_its_own_curve`,
`bearing::a_splines_sheet_bears_on_one_of_its_own_curve`,
`bearing::what_is_not_read_is_never_said_to_bear`.

**A face of one solid bears on a face of another where they lie on one surface, their materials
either side of it, and share area** (#1895; `bearing::bearing`). The surfaces are one by
`ssi::same_over` over the faces' boxes, to the tolerance `contact` the caller gives, and to `fine`
where they are one to that, so that what is shared is known the better. Each bounding edge of either
is cut where it crosses the other's (`query::crossings_in`, else `enclosed_crossings`) and at the
other's ends, and each piece is in the other face, out of it or along its edge (`face_place`): those
in, and those along with both faces to the one side, go round what is shared. Its area is the integral
round them of a form whose rate is area, on a plane, a cylinder, a cone and a sphere, on a ring cut
open where no edge comes, on a wall a curve sweeps (its length by its height) and on a spline's sheet (by
the area under each edge, read along it; #1956), given with how
far off it may be: the edges' length by the tolerance, and the gaps between the pieces. Under that it is
an edge or a point shared, and no area.

**What is not read is refused, never said to bear**: pieces that do not close up, a crossing not
proved, one surface of another kind than those, a ring bounded all the way round both its ways, a
sheet closed on itself or drawn in to a point, and two that may be one and are not known to be. Two
sheets are known to be one where one curve sweeps both one way, or one net gives both, and by nothing
less: that their points agree to a tolerance is no proof. Two of the plain kinds (`plain`), neither so
nearly another of them that the faces could not tell, are two surfaces where `same_over` says so; two
of any other are where they are shown to stand apart (`apart`), each face's surface halved across its
parameters and the boxes its enclosure proves standing clear of the other's, past the reach within
which two may be one (#1956). Shown neither, the two are refused, and why is said.

**How far apart two that do not bear stand is found, not proved** (`least`): the nearest of points
spread along the edges and over the inside of each, closed on. It is the distance of two points of the
faces, so never under the least there is; nothing is refuted by it.
