# Rounds

Part of [the kernel's contract](README.md): rounds and chamfers: the rolling ball, runs, corners,
spills, a radius that varies. Read it when you touch `fillet`, `rounds`, `spill`, `corners`. Each
rule is a heading that states it; its **Gate** names the tests that hold it, by module and name — in
this crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## A ball rolls on a sheet with its centre on the faces' offsets, traced only round the run

**Gate:** `sheet_rounds::the_bezier_dome_block_rounded_along_one_top_edge`,
`brep::a_net_extended_is_its_own_polynomials_carried_on`.

**A ball rolls on a sheet** (`fillet::roll`, brep-bench's fillet/bezier-dome-one-edge): its centre
runs on the faces' offsets read so, traced only round the run — the run's box grown by `r + 2r /
sin(θ/2)`, as far as a ball rolling on past an end needs, its section's corner within `r / sin(θ/2)`
of its centre: the whole body grown by its size, a sheet's continuation wandered off under the solid
and the trace took 23,000 points and four seconds to fit. Its contacts are read along the offsets'
gradients (the faces' own where they have one in closed form, the continued sheet's past a sheet's
edge), and a run that ends lays each sheet's strip on the sheet extended as far as the strip reaches
(`Net::extended`, exactly the sheet over its domain; where the ball rolled past a sheet's edge, the
sheet run on along its tangents, below), the faces' meeting past the ends read on those, not on a
net held at its edge.

## Rounds taken together over a corner left sharp meet there

**Gate:** `rounds_meeting::rounds_over_a_crowns_edges_run_on_over_its_sharp_uprights_until_they_meet`.

Each run is cut off by the face it ends on, which is where the solid's own material ends: so runs of
one body whose edges end on a corner left sharp, taken from it one after another, meet over the
sharp edge, whatever their radii (issue #1065's item 8: NIST CTC-05's crown rounded along its walls
and its flat). The solid is what the two faces' bodies, each rounded alone where no run ends on the
other's face, have in common.

## A run that rolls past a sheet's edge rolls on the sheet run on along its tangents

**Gate:** `net_ends::a_rim_rolled_past_the_edge_of_its_sheet_is_its_closed_form`,
`net_ends::a_sheet_run_on_is_its_tangent_extension`,
`sheet_rounds::the_bezier_dome_block_rounded_along_one_top_edge`,
`sheet_rounds::the_bezier_domes_round_is_its_balls_arc_across`.

**Where a run that ends rolls on past the edge of a sheet it runs along** (#1159 item 2, brep-bench's
benchy, its gunwale rim along the bow's support), the sheet is run on along its tangents across that
edge (`Net::run_on`, `fillet::run_on_past`) as far as the ball's contact reaches rolling on past
each end (`Cut::beyond`, from the ball over the end's vertex), and the ball rolls on that: the
offset its centre runs on, the spine traced there, the strips laid on it. The sheet's polynomials
carried on bend on at the curvature of its end span. A rail fitted with a short last span folds a
tenth of a millimetre past its edge, and the spine traced on its offset stalled there, short of
where the section clears the face that cuts the run off ("cannot roll on past where … cut it off").
The tangent extension never folds. It meets the sheet with its rate and not its curvature, so the
canal is fitted in pieces broken where a contact crosses the sheet's own edge (`edge_crossings`),
as at a tangent seam. The piece's contacts are given as meetings with the faces' own surfaces.

The gate's slab has a front that is the plane `y = 0` as a bicubic whose parameter along `x` slows
to its end, 0.3 past the rim's, and turns back: carried on by its polynomials it reaches 2e-5 farther.
Its top front rim, cut off by a wall leaning 30° back (or forward) across the slab, needs the ball
some 0.68 past the end. The round takes off `S (L + tan α ȳ)`, the corner's section `S = (1 − π/4)
r²` from `x = 0` to the wall, `ȳ` its middle's depth, to 1e-9 of the slab. The Bézier dome's round,
rolled on past the caps, is its sections integrated on the dome's tangent extension past them, to
1e-7 (it reads 7e-9), its canal no more than 160 poles along.

A rational sheet is run on so too (`Net::run_past`): each line of its homogeneous poles across the
edge goes on straight, the greatest rise of a weight taken out of the rate, which leaves the point
and the tangent at the edge as they are and lets the line reach as far as it is asked to. Left
unextended, the ball past an arc's end stood on the sheet's edge and the piece's face up to 0.2 mm
off its own surface. **Gate:** `family_rounds::a_ball_rolls_on_a_lofts_wall_over_an_arc`.
A ball going on across a smooth seam (`fillet::smooth`, `Ball::offset`) reads a rational sheet past
its patch by the sheet's own polynomials instead: the arcs of an earlier round's canal go on as the
circles they are, which their tangents leave, and a round running into that canal was refused for
it (a boat's transom and its corner). **Gate:** `family_rounds::a_round_goes_on_into_an_earlier_rounds_canal`.

## A turned spline is rolled on as a sheet is, and holds no ball from past its axis

**Gate:** `sheet_rounds::a_ball_wider_than_a_turned_bore_is_refused`,
`sheet_rounds::a_rational_turned_profile_is_run_on_as_its_polynomial_is`,
`sheet_rounds::a_flat_along_a_turned_spline_is_fitted_between_its_profiles_knots`,
`sheet_rounds::a_flat_past_a_turned_profiles_foot_keeps_clear_of_the_axis`,
`sheet_rounds::a_smooth_crease_on_one_turned_face_is_rolled_past_both_its_ends`,
`sheet_rounds::a_rim_beside_the_line_a_rings_section_closes_on_is_rounded_across_it`.

**A face turned from a spline** (`Surface::Revolution`), or from a spline's parallel, is run on past
its profile's ends as a sheet is past its edges (`fillet::turned_on_past`): the profile carried on along
its tangents, rational or not, and for a flat by its own polynomials first; never past the axis. A ball
going on across a smooth seam reads it so too (`fillet::turned_on`). Its
ends and its profile's knots break a canal as a sheet's do (`edge_crossings`, `knot_crossings`), and a
flat along it is fitted between them (`flat_on_sheet`), and between its profile's knots of a jump in the
third derivative too.

**Its parallel goes on past where a ball fits** (`Surface::parallel`): past the axis, and where the
profile curves tighter than the ball. A ball whose centre stands nearer the face than its radius there
touches it nowhere without crossing it, and is refused as larger than the face can hold
(`fillet::within_reach`), as a flat's leg is. Rolled on, a ball of 3 in a bore of 2 was a piece of
negative volume, which the Booleans took.

**A strip on a face closed round its second parameter too** (a torus, a closed section turned) is seamed
the short way round it (`fillet::seamed`), whichever side of the line the section is joined to itself
along its two loops lie.

## A sheet that closes on itself goes round as a cylinder does

**Gate:** `family_rounds::a_ball_rolls_round_a_loft_of_whole_circles`, and in the solver's suite
`loft_examples::the_leaning_posts_ends_are_a_balls_rolled_round_them`,
`rounds_on_swept::a_tooth_space_chamfered_all_round_is_one_flat`.

**A round's strip on a B-spline sheet closed on itself along `u` with no crease**
(`Net::closes_u`; a loft of whole circles, #243) **is read with that sheet's width as its period**
(`fillet::periods_of`), which `Surface::periods` leaves to the analytic kinds: a loop round it
winds, the canal starts where its contact crosses the line the sheet is joined to itself along, and
the strip is seamed there.  Unlike a cylinder's, that line is the one place such a sheet may be cut,
its parameters read nowhere past its domain, so the loop's vertex on it is the one the seam runs
from, whichever of the loop's edges it ends (`fillet::seam_vertex`: a foot on a drum, its loop cut
by the drum's own seam too), and every walk on it is brought back into its domain.  A round whose
strip crosses the line without going round the sheet (the rim of a hole drilled there) would have to
be cut in two along it, and is refused by name.

**A flat is cut on the sheet run on wherever a leg stands past the sheet's edge**
(`fillet::past_edge`), across the run as at its ends: at a rim whose wall leans in, the leg on the
other face has its foot past the wall.  Read from the sheet as it ends, the distance there is that to
the tangent plane at a foot held at the edge, and where the wall bends along the rim the flat had a
ridge no fit follows.  It is carried on by its own polynomials first and along its tangents only
beyond their span, as at the run's ends: along its tangents alone its curvature jumps at the old edge,
and where the wall curves up to its rim the flat's fit halved its stretches there without end (a gear's
tooth space chamfered all round ran past an hour, for 8 s).  A rational sheet has its tangents alone.

## A ball rolls on a drafted curve's face on the draft's exact offset, its spine closing with the curve

**Gate:** `drafted_rounds::a_drafted_pad_is_filled_into_its_plate`,
`drafted_rounds::a_pad_drafted_from_its_spline_is_filled_the_same`,
`drafted_rounds::a_drafted_circles_fill_is_the_cones_torus`,
`drafted_rounds::a_drafted_pads_rim_is_rounded`,
`drafted_rounds::a_pad_across_its_parting_plane_is_filled_wherever_it_stands`,
`drafted_rounds::a_drafted_beans_foot_is_filled`,
`drafted_rounds::a_ball_a_drafted_face_cannot_hold_is_refused`.

**A ball rolls on a drafted curve's face** (#1097, NIST CTC-02's elliptic side pads rounded to their
plate; `fillet::roll`): the side `build::drafted` makes of a curve closing with no corner is a
`Blend`, which had no offset and refused every edge on it. The offset of a draft is a draft
([geometry.md](geometry.md)), so the ball's centre stands on the blend of the curve's parallels
moved on, exactly; against a plane square to the pull — the plate a pad stands on, the pad's own
cap — the spine is that draft's section ([intersection.md](intersection.md)), the curve's parallel
again, one closed curve with its period and no trace, so the round runs whole round the crease.
The canal is the ball's arc across and fitted along as any is; its seam's iso line on the draft is
the draft's ruling (`fillet::iso`, a blend carried along a line being ruled along `v`); and the
draft is a surface the piece gives its contact on (`canal_given`: the ball touches it along the
contact and nowhere else), so the Boolean that takes the piece lays that contact with no search.
Refused, saying which: a ball whose centre's section would pass the centre of the curve's sharpest
bend, where the draft's offset folds (`… is larger than one of them can hold`), and a ball that
touches the draft past the end of its face — beyond a pad's parting plane, where the drafted face
is not carried on — named by the face (`larger than `side` can hold: it touches the face's surface
past the face's own end`), where the centre found on the offsets with no ball on the faces read
"rolls nowhere". The gates: the issue's pad — the ellipse 60 by 40 drafted 3° onto its plate —
filled to 5 and to 10, as itself and as its rational spline: a valid solid, its volume and area the
closed forms of the section square to the edge (the kite between the edge, the contacts and the
centre, less the ball's sector, times the edge's perimeter and — a point `x` out running `P + 2πx`
round — its first moment times `2π`) to 1e-9, the canal's normal within 1e-6 of each face's along
both contacts; the circle drafted as its rational spline filled to the solid the cone's torus fill
is (1e-9); the pad's rim, convex, cut to the same forms the other way round; a pad across its
parting plane, turned and moved; a bean (a periodic cubic with a hollow in its side, its parallel's
rate jumping at every knot); and the two refusals.

## A lone edge closed on itself is rolled where it runs, in a call of rounds

**Gate:** `drafted_rounds::a_closed_foot_is_rounded_by_its_edge`.

**A lone edge closed on itself is rolled in a call of rounds** (#1097; `rounds::rounded`): edges
that meet no other chosen edge at either end are each rolled in turn, and a closed edge has one
vertex, both its ends: counted once it is an edge alone (counted as two ends it was sent to the
surgery, which refused a foot that is no line). The pad's foot asked for by its edge is the filled
solid, to its closed forms.

## A canal is its ball's arc across, exactly, and fitted along only where it misses

**Gate:** `sheet_rounds::the_bezier_domes_round_is_its_balls_arc_across`,
`brep::a_band_is_the_strip_its_ball_sweeps_not_all_the_face_as_near_the_other`.

**A canal is its ball's arc across, exactly, and fitted along only where it misses**
(`fillet::canal_fitted`, for `roll`, `roll_varying` and `spill`'s canal beyond a seam): each section
is one rational quadratic span — the contacts and the corner across them (`across`), its weight the
cosine of half the arc's turn; two spans past 120° — so the net is three poles across and misses
nothing there. Along, each row of poles in homogeneous coordinates is the cubic through the sections
at its sites, halved only between two where the net misses (`nurbs::fit_refined`), the miss read off
the canal itself (off the arc of the section whose plane holds the point, not off the canal's point
at the same parameters), and fitted to a tenth of the boundary's own tolerance however loosely the
caller reads it, as springrep fits its rolling balls — the arc exact, that costs a few sections
along — so its contacts stand off their faces by no more than that wherever a Boolean cuts them (a
canal fitted to the caller's 1e-5 met the cut at its end at the same 1e-5, fillet/spline-boss-rim;
one fitted to the boundary's tolerance left a vertex where a cap crossed its contact 4e-8 off the
vane it touches, `brep::a_band_is_the_strip_its_ball_sweeps_not_all_the_face_as_near_the_other`). A
run going on tangent into another face (a `Cut::Section` end) is fitted piece by piece, the pieces
joined at that section (`Net::joined_u`), so the run and the next piece share that arc exactly and
nothing fitted past the cut reaches back before it — springrep's rolling balls' segments share
theirs. The dome's round is the gate
(`sheet_rounds::the_bezier_domes_round_is_its_balls_arc_across`): 143 × 3 poles, where a net of
cubics both ways, the arc fitted and every stretch doubled from 64, was 257 × 65.

## A round's piece gives the Booleans its contacts

**Gate:** `brep::a_rounds_piece_gives_its_canals_contacts`,
`family_rounds::a_rounds_piece_gives_its_contact_with_a_sheet`,
`family_rounds::a_smooth_creases_piece_gives_its_contact_with_a_sheet`,
`family_rounds::a_smooth_creases_piece_gives_where_its_canal_crosses_a_side_past_it`,
`family_rounds::a_round_goes_on_into_an_earlier_rounds_canal`.

**A round's piece gives the Booleans its contacts** (`fillet::canal_given`, `Brep::given`): the
canal touches each face it rounds along its contact and, rolling on that face all along, meets its
surface nowhere else — the ball lies on one side of the surface where it touches it, every section
an arc of the ball — so the
piece carries each contact as the canal's whole meeting with the face's surface (a
`topo::Given`), where that surface is analytic or a drafted curve's side, or where the contact lies
on it, read at the contact's knots and thrice between (`lies_on`): where the run is carried on past
an edge of a sheet the contact is cut there (`on_sheet`), the sheet ending too, and what is left is
their whole meeting still. (Dropped instead, a second round's cut marched along the first's contact
with the transom, and was refused as nearly touching or not by a shift of 1e-8.) A contact that
leaves its sheet anywhere else is read as any meeting is. A well's
transom, splines and lines swept straight, against the round of its side was searched for places the
two touch a hundredth of a millimetre at a time, minutes on end or not at all by the last digits of
its walls. A canal rolled along a smooth crease (`smooth::roll_on`) gives its contact with each
face it runs along the same way, a stretch of the contact a face, a sheet's as a plane's: a
gunwale's rim round a hull's sheets was refused for the one it had not given. A side going on
tangent from one face into another takes the ball off the first's surface, and that surface, going
on past the seam, may run into the ball where the second bends away from it: there the canal crosses
it, and the meeting given is the contact and those crossings (`fillet::past::crossed`), each a cubic
within half the tolerance of both from the seam to where the canal's boundary crosses the
surface; where a section crosses it twice, that surface's meeting is not given and is searched as any
other is. Every arrangement lays its operands' given
meetings with no search (`arrange_phases`), and its result, a trim's and a split's cells hand them
on while a face of theirs still lies on the canal (`boolean::given_on`), as `glued` and `Brep::join`
do, and `Brep::moved` and `Brep::reflected` carry them with the faces (an affine image's are
searched for), so the body that takes the piece, and every later step, knows them.

## A round is the same wherever the solid stands

**Gate:** `rounds_far_off::a_rims_balls_are_the_same_a_metre_and_ten_off`; in the solver's suite
`round_lowering::a_rims_rounds_are_the_same_a_metre_and_ten_off`.

**How near a section, a seam, a meeting or a face a round's point stands to be on it is a part of
the solid** (`fillet::on_bar`, a millionth of its size; #993), one bar for every such reading, never
scaled by the point's distance from the origin. Scaled so, a block's rim rounded to its corner's own
radius, its top a degree off level, was refused ten metres off and built at the origin: the crease's
end, a sixth of a millimetre past the section its ball stands still in, was taken to stand in it.
What the Booleans take for one point is still a part in 10⁹ of its distance from the origin
(`query`, `ssi`), so two pieces nearer tangent than that are refused farther off: a 5 mm ball on a
top a hundredth of a degree off level, from a tenth of a metre on.

## A flat between two planes is a plane

**Gate:** `brep::chamfers_between_planes_are_planes`,
`brep::a_box_top_chamfered_unequally_is_ten_planes`.

**A flat between two planes is a plane** (`fillet::flat_along`): the prism on its section's
triangle, carried on past each end and cut off there, no net fitted. A fitted flat is a B-spline
face, and a run chamfered after it that ends on it was refused, nothing cutting a run off at a
spline: a box's top edges chamfered one after another, each cut off by the plane of the one before
(`brep::a_box_top_chamfered_unequally_is_ten_planes`, brep-bench's chamfer/box-top-asymmetric;
`brep::chamfers_between_planes_are_planes`).

## A plane cuts a fitted flat off to the flat's own tolerance

**Gate:** `sheet_rounds::a_fitted_flat_meets_its_leaning_cap_to_model_tolerance`,
`sheet_rounds::a_flat_past_a_turned_profiles_foot_keeps_clear_of_the_axis`.

A plane cuts a run off by the Boolean of its piece with a block standing on the plane
(`build::kept_to`), which can be many times the body's size. A traced meeting's fit stands up to `PAD`
of a Boolean's tolerances off its two surfaces, so the cut is made to no more than the tolerance the
flat was asked to over `PAD`, whatever the block's size. Made to the block's, the edge a leaning cap
cuts a flat in stood 2.4e-8 off both its faces in a sector whose tolerance is 1.45e-8 (#1940).

## A chord-leg chamfer joins two measured chords in each section square to the edge

**Gate:** `sheet_rounds::a_spline_fins_chamfer_has_straight_rulings_and_chord_legs`,
`sheet_rounds::chord_legs_at_an_oblique_corner_make_the_section_triangle`,
`sheet_rounds::a_chord_chamfer_wider_than_its_faces_is_refused_by_name`.

`flat_chord_along` measures each leg from the edge's point, in the section square to the edge there, as
the straight line to where it ends on its face; `flat_along` measures it as the distance from the other
face (#1939). The flat is the straight line between the two ends in every section, linear across by its
net's degree, and is cut off at its ends as a fitted flat is. A leg its face does not reach, one past
the axis its faces are turned about, and a line between the legs that goes through a face bulging into
the section are refused, the flat wider than a face holds.

## A round between two planes is a cylinder, and about one axis a torus, no canal fitted

**Gate:** `brep::rounds_between_planes_are_cylinders`,
`brep::a_bosss_rim_and_root_rounded_to_meet_are_two_tori`.

**So a round between two planes is a cylinder** (`fillet::roll`): its spine a line and every section
the same, the piece is the prism on the section (`fillet::round_section`: the corner, its legs to
the contacts and the ball's arc, framed about the run), its spine and contacts the lines the ball's
centre and touches run along. Both prisms are cut off at each end as a run is (`fillet::carried`),
and an end cut by one plane square to the run is where the prism ends, nothing intersected. A run
going on tangent into a curved face at an end is still fitted, as the piece that takes on from its
section is. About one axis the flat is turned: between a plane square to it, cylinders and cones
about it, a closed loop's flat is the section's triangle revolved, a cone exact (`fillet::coaxial`;
a leg shrunk to a point its apex, [docs/contract/rounds.md](../../../docs/contract/rounds.md)). So
is a round there (`fillet::roll`, `fillet::revolved`): the section — the corner, its legs to the
contacts and the ball's arc — in the meridian through a vertex of the loop, revolved, a torus face
and its strips exact, no canal fitted. A fitted canal round a circle was a net of hundreds of poles
that every later Boolean cut and every measure integrated: brep-bench's fillet/boss-s-curve took 8.7
s, most of it its area, and now takes milliseconds, its volume and area to 1e-15
(`brep::a_bosss_rim_and_root_rounded_to_meet_are_two_tori`; the hole's waist too).

## How nearly flat is too flat for a round is the ball's to say

**Gate:** `brep::a_nearly_flat_ridge_is_rounded_by_a_ball_wide_enough`.

**How nearly flat is too flat is the ball's to say** (`fillet::flat_enough`, brep-bench's
fillet/nearly-flat-ridge): two faces turning through `τ` meet at a ball's centre read within `tol /
sin τ`, and a ball of radius `r` stands its round `r (1 / sin(θ/2) − 1)` off their edge; the round
is refused as too nearly flat only where that is no more than a hundred times the first. Faces
turning less than a degree were refused whatever the ball: a ridge of 179° rounded 180 stands 0.0069
off its edge, its centre read within 6e-7, and is rounded as any other; a crease of a ten-millionth
of a degree rounded 1 is not (`brep::a_nearly_flat_ridge_is_rounded_by_a_ball_wide_enough`). A flat
between faces turning less than a degree is still refused, none being asked for.

## A ball rolls into a knife edge where the faces stand twice its radius apart

**Gate:** `knife_edges::a_ball_rolls_into_a_knife_edge`,
`knife_edges::a_knife_edge_parting_gently_is_rounded`,
`knife_edges::a_flat_along_a_knife_edge_is_refused`.

**A ball rolls into a knife edge** (`fillet::roll`, brep-bench's
fillet/half-round-groove-knife-edges: a block grooved by a half-round as wide as it, each wall going
on tangent into the groove). The faces meet tangent, their outward normals opposed, and were refused
as meeting "too sharply" with any edge whose faces turn less than a degree from one another. A knife
edge parts only as its faces curve apart: `fillet::meeting` reads, a step in from the edge along
each face, how far the second stands off the first along its normal — `θ h + κ h² / 2` — whose sign
says whether the corner holds material (convex: the cusp of a wall thinning to nothing) or none
(concave: a cylinder laid on a plate), and whose size says how fast they part (`Meeting::parting`).
The ball's centre is seeded where the faces stand `2r` apart, `θ s + κ s² / 2 = 2r` along the run's
bisector and `r` off the first face (`Meeting::centre_guess`); at the corner of the two planes it
was `r / sin(θ/2)`, which a knife edge sends to infinity. It is read exactly on the offsets' meeting
as any ball's is, and over a vertex where the run ends seeded the same way (`roll_part`'s `over`),
the corner's own `across` dividing by nothing when the ways off the two faces are opposed. The step
is a thousandth of the body, grown tenfold to a tenth of it until the faces stand clear of the
tolerance: a wall going on into a cylinder of radius 500 along a block 30 high parts by a millionth
a thousandth in, and is read further in, the ball of radius 1/100 at z = 30 − 2√(Rr) to 1e-12. Faces
that do not part within a tenth of the body are one surface to the ball, and refused. A section's
corner is the edge itself, not where the tangents at the contacts cross, which for faces parting
gently stand far off, the ball's arc turning nearly a half turn: the reach of a knife edge's section
is the run's distance from the ball's centre (`fillet::knife_reach`, the loop `corner_reach` reads
with the tangents' corner, `reach_over`), the edge's curve carried on past the run's ends where the
run is (`run_foot`), and its arc may turn through anything short of a half turn, where
`corner_reach` refuses one within a degree of it. **Along a straight spine between planes and
cylinders about lines along it the round is the prism on its section**, as between two planes: the
section's legs are the faces' own sections from the edge to the contacts, a line on a plane and the
shorter arc of a cylinder (`fillet::section_on`, `ruled_along`) — the groove's rounds exact, their
volume and area the closed forms to 1e-13, where the canal fitted by default missed its pcurves by
2e-8. A flat along a knife edge is refused, saying so: the faces' meeting is a touch no section
square to it crosses, and a leg read from the other face's surface is not the chord from the edge
the case draws (`fillet::flat_along`); the section's cusp is chamfered in the plane, by the next
rule.

## A cusp in a section turns the way its faces bend apart

**Gate:** `knife_edges::a_cusps_corner_is_cut_on_the_side_its_faces_part_to`.

**A section's cusp turns the way its faces bend apart** (`corners::corners`, brep-bench's
chamfer/half-round-groove-knife-edges, the grooved block's section in the plane chamfered and
carried along it): where a step arrives at a corner and the next leaves back along it, their
tangents opposed, the cross product that says which way a corner turns is nothing, and its sign was
a rounding's. The corner turns a half turn to the side the leaving step bends away to from the
arriving one, read exactly from the steps' curvatures along their travel, a line's nothing and an
arc's `±1 / r` by its sweep: the leaving step stands `−(κ_s + κ_n) d² / 2` to the left a distance
`d` back (`corners::cusp_side`); a cusp whose steps bend alike folds the boundary back on itself and
is refused. A ball rolled into the corner (`corners::ball`) stands at the offsets' crossing whose
feet land on the two steps, the nearest the corner of those: at a cusp the crossings either way
along it stand alike from the corner, and the nearest was a tie. The groove's cusps rounded 3 are
the solid `fillet::roll` makes, and chamfered by chords 3 from the edge (`Leg::FromEdge`) the closed
forms, both to 1e-13.

## Rounds together lose what they close to nothing

**Gate:** `rounds_together::a_plate_rounded_to_half_its_thickness_loses_its_sides`.

**Rounds together lose what they close to nothing** (`rounds::rounded`, brep-bench's
fillet/plate-full-round): where a round's two corners' balls are one, the round has no length — it
vanishes, its arc at either end one edge, its faces' loops going straight on past it — and a face
whose loop closes on itself with no area, two contact lines between the same two vertices, is gone,
the two rounds either side of it meeting along that line. A plate rounded to half its thickness is
its sides' half cylinders, each in two faces, and its corners' balls, each in two, `4896 + 558π` to
1e-16; a face rounded away to nothing, no loop left (a cube rounded to half its side), is refused by
name (`rounds_together::a_plate_rounded_to_half_its_thickness_loses_its_sides`).

## A face too narrow to hold the ball is swallowed by the round across it

**Gate:** `rounds_together::a_flat_thinner_than_the_ball_is_swallowed_by_its_round`,
`rounds_together::a_corners_cut_the_ball_does_not_reach_is_swallowed`,
`rounds_together::a_tapers_top_narrower_than_the_ball_is_swallowed`,
`rounds_together::an_edge_left_sharp_is_not_rounded_where_a_face_is_swallowed`.

**A face the round swallows** (`rounds::swallowed`, fillet/round-swallowing-a-tiny-face): where the
edges cannot be rounded as they stand and a face beside them is one the ball cannot stand on
(`rounds::narrow_face`), the face is deleted (`defeature::deleted`), the edges where the faces
beside it now meet rounded in place of its own, and the answer kept only where every point read
along the face's edges stands clear of the result's boundary, all on one side — a corner broken by a
flat 0.0001 wide, rounded 1, is the corner rounded (a flat wide enough to hold the ball keeps its
rounds and itself).

**Which face that is, is read exactly between planes** (`rounds::stood_on`): a ball of radius `r`
touching two planes whose normals stand `φ` apart touches each `r tan(φ/2)` from the line they meet
in, so on a convex polygon it stands on what those bands along the rounded edges leave, and a face
they leave no more than a point of is swallowed: a box's corner cut off by a triangle, rounded past
what the triangle holds, or until it is the point the corner's ball touches; a taper's top narrower
than the ball, its sides' rounds then meeting along a ridge the solid has no edge at. Any other face
is one where two of its rounded edges stand nearer each other than the ball is wide, and only where
no face is read exactly to hold none: two rounded edges sharing a corner always do, so read so, the
first face of a block rounded all over was the one deleted. **An edge left sharp stays sharp**: one
the deleted face had shortened runs on, and is no edge to round for that.

## Faces cut from one sheet are one side to the ball, which rolls on the offset of their nets joined

**Gate:** `sheet_rounds::a_rim_on_a_side_cut_from_one_sheet_rolls_round_it`,
`seams_apart::a_run_on_one_length_of_a_drum_goes_on_round_the_other`.

**A side of faces cut from one sheet** (`fillet::ring`, brep-bench's fillet/nurbs-cylinder-rim): a
face on a B-spline sheet, and every face across an edge from it whose net goes on where its own ends
along `u` (`Net::joined_u`: clamped, one degree and `v` knots, the last row of poles the next's
first, rational weights in one ratio), are one side to the ball, which rolls on the offset of the
nets joined — no face's own net, carried on by its polynomials, is the sheet past its edge. The run
round them is one closed loop; the canal starts where its contact crosses an edge between them, its
contact is cut where it crosses each other one, and the side's strip is one face on each of them, on
that face's own surface, between the run, the contact and the edges up from the run to it
(`fillet::build_ring`), so the Boolean meets each strip on the surface of the face it lies on. A
cylinder whose side is the rational circle carried up in two faces is the analytic cylinder's
rounded rim to 5e-11 (`sheet_rounds::a_rim_on_a_side_cut_from_one_sheet_rolls_round_it`).

A caller that names one of those faces alone asks whether the run goes on past it, and where it ends
(`fillet::sheet_run`), since what is built is along all of them, and has its stretch cut from the whole
(`recipe::Whole`, a flat's as a ball's: of the parts left in its box, the one its own edge runs along).
So too of a side in pieces of one surface (`one_surface`: a drum of two flush lengths, a post's foot
over the line between them), which is one side to the ball as well.

## A flat along a fitted sheet is fitted between the lines the sheet's curvature jumps along

**Gate:** `sheet_rounds::a_flat_along_a_sheet_is_fitted_between_the_lines_its_curvature_jumps_along`.

**A chamfer's flat between a B-spline sheet and a face of closed form** (`fillet::flat_on_sheet`, #904)
is fitted over the sheet's own parameter along the run: the flat's point over a point of the sheet is
that point moved along the sheet's normal until the two distances sum to one, so no foot is sought. A
fitted sheet's curvature jumps at its knots (`Net::curvature_seams`), and the flat's with it, along a
line that leans across the sections where the sheet's lines lean across the run; a cubic across such a
line follows it only by halving without end, so the net is fitted between each two lines and joined at
them. A helical tooth space's flat is 209 by 5 poles in 0.05 s within the solid's tolerance, where the
fit across the lines took minutes and missed it. Any other pair of faces, or a sheet whose lines run
along the run, is fitted as before. The run is
cut on past its end until no such line leans across its last section, where there is room, and what the
end's section stands aside of the sheet's own stations is carried out over the piece there: an end's
section that crossed a line, or left the next piece's edge askew, was followed only by halving too.

**A flat is cut on past a sheet's edge as a ball rolls past it**: on the sheet run on as far as the run's
end needs (`fillet::run_on_past`), a spur gear's sheet ending a hair past its rim — along its own
polynomials for its last span's length (`Net::lengthened`, no knot left at the old edge for the
curvature to be read as jumping at) and its tangents from there.

**Nets joined need their `v` knots alike only as far as the joint's tolerance tells** (`Net::joined_u`):
faces of one sheet each fitted on its own have them apart by a part in 10¹², and what is asked is how far
the difference moves the surface, by its derivative's hull. Gate:
`sheet_rounds::nets_whose_knots_differ_by_less_than_the_joint_reads_are_joined`.

## A ball whose radius varies along the edge has its centre in the plane square to the edge there

**Gate:** `varying_rounds::a_cubes_edge_rounded_by_a_growing_radius_is_its_sections`,
`varying_rounds::a_half_cylinders_rim_rounded_by_a_radius_growing_round_it_is_its_sections`.

**A ball whose radius varies along the edge** (`fillet::roll_varying`, brep-bench's
fillet/variable-radius-*): at each point `p` of a run that ends, the ball of radius `radius(p)`
touching both faces with its centre in the plane square to the edge there — the centre on both
faces' offsets by that radius and in that plane, by Newton's method from `r` off each face — its arc
between its contacts the section. The run is its edges in order from one end to the other, each end
cut off as `roll` cuts one, the ball rolled on past it by the edge's own curve carried on; the canal
and the spine are fitted within `roll`'s bar, and the strips and caps are `roll`'s (`build_open`). A
cube's edge rounded by a radius growing along it, an L's inside edge, a hexagon's obtuse edge and a
half cylinder's rim rounded by a radius growing round it are their closed forms to 1e-10
(`varying_rounds`).

## A run that ends at a tangent seam is cut off in the section of the ball over the seam

**Gate:** `varying_rounds::a_pocket_floor_round_eased_through_tighter_corners_is_its_closed_forms`.

**A run that ends at a tangent seam** (a pocket's floor going on round its walls' arcs) is cut off
in the section of the ball over the seam, `roll`'s `Cut::Section`, its contact with the face going
on held to the seam (`seam_aligned`), so the next piece — a ball of the seam's radius standing still
in a corner as tight as it — takes on from there.

## A smooth crease cut off by a face at an end, or closing round a loop, is one canal rolled across its seams

**Gate:** `rolled_on_seams::a_rim_rolled_on_across_leaning_corners_and_cut_off_by_a_plane_is_steiners`,
`rolled_on_seams::a_pocket_floor_rolled_on_across_leaning_corners_and_cut_off_by_a_plane_is_steiners`,
`rolled_on_seams::a_rim_rolled_on_across_leaning_corners_round_a_loop_is_steiners`,
`rolled_on_seams::a_pocket_floor_rolled_on_across_leaning_corners_round_a_loop_is_steiners`,
`rolled_on_seams::a_rim_whose_top_side_comes_back_onto_a_face_rolls_round_as_its_halves`,
`rolled_on_seams::a_run_cut_off_by_a_face_keeps_the_canal_rolled_on_past_its_end`,
`rolled_on_seams::a_crease_cut_off_by_a_face_bounding_the_body_about_its_end_alone_is_cut_there_alone`;
in the solver's suite `round_onto_round::a_ball_between_drafted_walls_rolls_on_into_their_rounds`,
`rolled_on_seams::a_slanted_blocks_rim_rounded_round_its_loop_is_steiners`,
`rolled_on_seams::a_slanted_blocks_half_rim_rounded_to_its_cut_is_steiners` and
`benchy::the_bands_rounded_rims_are_the_references`.

**A run whose ball's contact crosses a tangent seam in another section than the crease's vertex is
rolled along the whole smooth crease as one canal** (`fillet::smooth`, #1065's item 2), its strips
cut by each seam from the crease's vertex to where the contact crosses it. The crease ends where its
two sides turn tangent to one another (the canal closes on a point there); **or where a face meets
it at an angle** (#1154 item 2a): the ball rolls on past that vertex until its whole section lies
past the cut, as `roll` carries a run on, and no farther than `4 r` over the sine the cut meets the
run at (the rule below); the canal is capped in its section there, the
crease carried on to the cap along the two faces' meeting, and the piece cut off by what `end_at`
says cuts the run off, a plane's half-space or a curved face's solid (`trimmed`), its trims the
run's; **or it closes round a loop** (#1154 item 2b): the ball rolls from the middle of the loop's
least edge round to there, the canal seamed in that section and a side of one face a ring between
the crease and the contact. Either way every run of the crease rolls the one canal from the same
end. **A side may come back onto a face it left** (a band's top along its rim, the sheer's faces
crossed going aft on one side and forward on the other): each stretch of the side between its
seams is a strip of its own, the links its own, and round a loop the last stretch is the first's
where the side comes back onto the face it started on. **What cuts the crease off at an end is cut
about that end alone**: within a cube about the vertex as wide as the ball rolls on past it and its
section reaches (`2 reach + r` more), for the face that cuts it off may bound the body about there
alone (Benchy's band: a carrier's cylinder its stern stands outside of, the aft block holding it
there) — cut by that face's whole solid, the canal was cut away wherever else it passes outside.
**Where the crease goes across a cut's surface again** the box is what the ball rolled on past that
end alone (the rule below).
`roll` builds these two (`Crease::whole`), and so does a recipe's rolled node marked `whole`
(`roll_whole`): `rolls_on` answers the crease's ends (none round a loop) and whether it is whole,
and a lowering that asks for it — where the run's own construction is refused, the caller's to
judge — has the one canal kept within the box its run's edges stand in, grown by the piece's reach
(`2 reach + r`), and cut square at the run's ends but the crease's: a loop comes back past the
planes a run is cut at, and the box keeps its other stretches out. **A cut whose plane, run on,
passes through the run somewhere but at its end is made about that end alone** (`recipe::sliced`,
read along the spine between the cuts), as far as the piece reaches, and of the parts left the one
its crease runs along is the run's: a boss's root half on a plate's land and half on its bullnose,
each face's run nearly half the circle, the plane square to one end passed through it beside the
other and took that end with it (in the solver's suite
`round_lowering::a_root_across_a_tangent_seam_is_rolled`).
**Where a run's two ends stand nearer one another than a cut reaches** (a boss's side just past the
seam, one face with all of its circle but a few degrees), either end's cut would take the other's:
what is cut away is then what lies behind both planes at once, the rest of the loop, and nothing of
the run — where the spine's stations stand so, the run's never behind both and the others' always
(`round_lowering::a_root_beside_a_tangent_seam_is_rolled_over_it`).  **At an end of the run a face
cuts the crease off at, the box takes in the canal on past the vertex to its cap** (the spine from
the vertex away from the run's other end): a crease cut off at a few degrees leaves its round
standing within the cut tens of radii on, and that round is the run's (gate
`rolled_on_seams::a_run_cut_off_by_a_face_keeps_the_canal_rolled_on_past_its_end`: the crease's
last millimetre before a cut at 4°, its stretch the canal cut at its start, to 1e-7; 13% of it was
left out, kept to 3.5 on — Benchy's band, its knuckle's run a few hundredths long before a
carrier's cylinder cuts it off, the field reading the sliver past it 3 mm on). `roll` leaves the crease to the
run's own construction where `roll_on` refuses it (a face's offset closing onto a curve), as
before. A face cutting the crease off where a
side goes on tangent too is refused. The gate is a block slanted along an axis leaning 10°, its walls going on into corners
whose axes lean: its top rim round, from either run, and its half's from its mirror plane back to
it, as a rim and as a pocket's floor, each to Steiner's formula for its opening (1e-8 round, 1e-7
cut off; refused before, its contact crossing the seams 0.52 off the vertices' sections).

**A run a face cuts off at both its ends, going on across no seam, is such a crease too, asked for**
(`rolls_cut`, `roll_whole`): where a face meets the run at a few degrees, the ball rolls on along
that face's cut for many radii, round the whole loop of its spine, before its section clears it, and
the run's own construction is refused; carried on past each end and cut off about it, it is one
canal. **What an end's cuts take off is cut from the cube about it each on its own** (`trimmed_near`):
the cube on the far side of each cut, taken from the piece in turn, and not the cube less what the
trim keeps, two solids flush over five faces. A cut by a sheet is taken in a cube reaching on past
the vertex as far as the ball rolls on: the sheet run on past its face meets the other end's run on,
which is not this end's to cut. **On a sheet the ball rolls, past its patch, on the sheet run on along
its tangents** (`geom::run_on_net`), as its strips and its caps lie on it.

## A straight run hands its ball on to its crease where the ball leaves the run's faces

**Gate:** `handed_on::a_straight_run_is_glued_to_the_crease_it_hands_on_to`,
`handed_on::what_is_no_straight_run_hands_on_nowhere`.

**A straight run between planes and cylinders along it, and the canal of the whole crease it goes on
along, are one cylinder up to the last section in which the ball touches both of the run's own faces**
(#1980, `hands_on`): its edge's vertex where each contact is on its own face there, and short of it
where the seam leans back over the run, by where the contact crosses it. The two pieces are cut there
and glued (`recipe`'s `joins`), what they share known by construction. Cut at the vertex and unioned,
the exact cylinder and the fitted canal tangent to it all along their end section were met with one
another to find that section again: "a cylinder and a bspline touch ... to a higher order than the
second", or not, by where the solid stood; and past a seam leaning back the prism stands off the
canal, by what the ball has turned onto the next face. The gate is the limb the issue is of, by its
walls' slopes: the runs' closed form and the stretches, one volume in six places.

## A face a run goes across again cuts it off about its own end alone

**Gate:** `crossed_foot::a_foot_crossed_by_a_rib_is_rolled_across_the_drums_seams_to_its_sides`,
`crossed_foot::a_foot_crossed_by_a_rib_on_the_barrel_alone_is_rolled_to_its_sides`,
`crossed_foot::a_foot_crossed_by_a_rib_the_ball_rolls_on_through_is_refused`; in the solver's suite
`round_lowering::a_foot_crossed_by_a_rib_stops_at_the_ribs_sides`.

**A run that ends on faces is kept on its side of each, wherever along it — but not of one whose
surface its crease goes across again farther on** (`Trim::crossed_again`, #1871): a boss's foot
crossed by a rib goes round from one of the rib's sides to the other, and those face each other, so
on its side of both is nowhere. Such a cut takes only what the ball rolled on past its own end: it is
made within the box about the canal's sections from the first wholly on the kept side out to the cap
(`Trim::about_end`), grown by a quarter of the ball's radius, or a twentieth where a quarter reaches
another stretch of the run past the cut. This is so of a run between two faces, which was cut to
nothing with nothing said, and of a whole smooth crease, whose cubes about its two ends, each as wide
as the ball's reach, took the other end's stretch. Where the ball rolled on past one end reaches the
other (a rib thinner than that) the round is refused. The solver's field reads a run's ends by the
same rule (`BodyFaces::about_end`): such a face bounds the run from its end half way to where the
crease first goes across it.

## Past a cut end, a smooth crease's ball rolls on against the faces its contacts go on into

**Gate:** `rolled_on_seams::past_a_cut_end_the_ball_rolls_on_against_the_faces_its_contact_goes_on_into`,
`rolled_on_seams::past_a_cut_end_the_ball_rolls_on_until_its_section_lies_past_the_cut`.

**The ball rolled on past an end a face cuts a smooth crease off at stands against each side's
smooth surface**, as the field reads a round (`a.smooth`, `std.rounds.Run`): where a contact crosses
a tangent seam of its face into a face of neither side, of nothing that ends the run and not walked
into already (`smooth::roll_on`'s `onward`, the seam's curve run on past its edge), the ball goes on
against that face, and on across that face's seams in turn, as far as it rolls on — not against the
end face's own surface run on into the air (#1154 item 2c).  Each such stretch is a stretch of the
canal, its switch a seam in the side's faces in turn as a crease vertex's is; the crease carried on
to the cap is in pieces, each on the meeting of the two faces the ball then touches (each sheet run
on past its edge as the end's is), meeting a seam onward where that seam's curve crosses the other
side's surface; each face gone on into is a strip of its own between the seam, the contact, the
crease carried on and, last, the cap.  So where a face cuts a crease off at a few degrees, the ball
rolling on dozens of radii past it — Benchy's band, its ramp cut off by a carrier's cylinder 1.2 mm
short of the knuckle rounding it into the bow — takes off what the field takes there, the round's
taken part standing within the cut as far as the cut leaves it.  The gate: a convex profile, a foot
rounded into a ramp rounded into a bow, swept and cut by a leaning plane whose crease with it is one
smooth crease; a plane meeting that crease at 4° cuts it off short of the ramp's seam.  Over points
about the end and on past it, the rounded body holds a point just where it stands within the ball's
radius of a centre within both sides (280 of 1754 read otherwise before, the ball on the ramp's plane
run on).

**It rolls on until its whole section — its centre, its arc and the corner across it — lies past
the cut by a tenth of its radius**, as `roll` carries a run on, and stops there: no farther than `4 r`
over the sine the cut meets the crease at, where a section never comes wholly past it (a carrier's
cylinder the crease runs along within the ball's reach).  `4 r` over the sine alone overshoots
where the crease turns back across the cut, or the cut curves back across it: Benchy's band, its
upper crease skimming the port carrier's cylinder, left it 2.9 mm on and was back within it 11.6 on,
the cap on its surface (the cut refused, a cell kept on one side of the canal and dropped on the
other); and the canal rolled on into the run the crease starts beyond takes that run's round off
with it.  The second gate: the profile with its ramp 40 long, cut at 4° 30 short of the knuckle,
its crease turned back into the cut's side 5 into the bow — the ball stops 23 on, before the
knuckle, and of the bow's run nothing is taken (109 of 1733 points read otherwise before, the canal
rolled 57 on to a cap 20 into the bow).

## A fill's run whose ball turns back over the face it ends on is refused by that face

**Gate:** `flush_end::a_foot_ending_on_a_flush_face_is_refused_by_that_face`,
`flush_end::a_ball_come_back_over_a_low_end_is_refused_by_that_end`; in the solver's suite
`rib_foot::a_foot_round_a_flush_rib_names_the_ribs_end`.

**A ball rolled on past an end that comes back onto the side kept, no whole section of it cut off, is
refused where it comes back** (#1906, `Ball::comes_back`): past the cut by a tenth of its radius and
then back by as much. What it rolls from there on is no run's, and the cut would leave it standing: a
foot of 2 along a rib ending 0.05 to 0.25 proud was built over the rib's end to its other side, a piece
no union took, or one it did. The refusal is the end face's, as below.

**Where a seam refuses a run of a smooth crease (`seam_aligned`) and the crease's ball never clears a
face that cuts it off, the refusal is that face's** (#1886, `smooth::turned_back`): a rib with its
top's edges rounded, ending all but flush on a barrel. Rolled on past the end, the ball goes round
over the end face and comes back through it, so no section cuts the crease off, and its runs apart
have none at the seam either. Said are the end face, the most any of its edges stands off the side it
stands on, and how far off a ball in their corner touches it. It is said only where both hold: the
ball gone past the cut comes back to the kept side, no whole section having cleared it, nor a contact
crossed a seam, or the crease comes to the face along it (a top rounded almost to a half circle, its
end a hair of a face); and the face is lower than that touch. A face as low whose ball does clear it (a rib
0.5 proud under a ball of 2) is rolled, and any other run a seam refuses is still told of the seam.
Asked of a crease a face cuts off at both its ends, and only once the run is refused, by a seam or by
the ball's coming back.

## A fill's flat stands on the faces it lies along

**Gate:** `flats_on_faces::a_flat_past_a_leaning_end_lower_in_its_middle_than_at_its_corners_is_refused`,
`flats_on_faces::a_flat_round_a_boss_past_its_floors_rim_is_refused`,
`flats_on_faces::a_flat_past_a_ledge_is_refused_and_a_convex_one_is_not_asked`.

**The strip of each face between a concave crease and the flat's leg on it, what the ends' cuts leave
of it, is entered by no edge the face ends at with the open beyond it** (#1915,
`fillet::fill_stands`), or the flat is refused by that face, the one across the edge, and how far off
the other the edge stands at its lowest: past it the flat would stand in the air. It is a ball's band
(`Band::enters`) between the crease and the leg, asked of a flat however it is built: fitted, turned
about one axis or a prism. An edge under the leg from end to end crosses no level of the band, and is
read at its samples. An edge the faces turn in at has the body beyond it, and one they go on tangent
across the next face, so neither is asked of; nor is a convex edge's flat, which takes material off.
The sentence is one with the carried flat's (`wider_than_face`).

## A run's piece stands on the body wherever its ends leave it

**Gate:** `flush_end::a_foot_round_a_low_rib_is_right_or_refused`,
`flush_end::a_foot_along_a_rib_half_proud_is_rolled_to_its_end`;
`rolled_on_seams::past_a_cut_end_the_ball_rolls_on_against_the_faces_its_contact_goes_on_into`.

**Each contact of a rolled run, but what its ends' cuts take off, lies on a face of the body, or the
run is refused** (#1906, `smooth::on_body`), whichever construction made it: read at 257 points of
each contact, on the faces it rolls between first and on the others only where none of those holds it.
A convex round that ends is let off where its contact is in the open, taking nothing off there (past the
body's own end, over a hole or a notch). A fill never is: buried, its ball would stand in the body. A run rolled in a wedge between two seams
is not asked, since it rolls on past them for the piece beyond to take. **Nor is a piece its cuts leave
nothing of, or only a wedge, a round**: where no section lies whole within what cuts the run off
(`Trim::about_end`), the faces it rolls between end lower than the ball touches them, and they are what it
is refused by. The foot across a rib's end lower than the ball's touch, its top rounded, was `Ok` with no
faces.

## A convex round whose wall is thinner than its ball is refused by the wall

**Gate:** `seams_apart::a_mouth_whose_wall_is_thinner_than_the_ball_is_refused_by_the_wall`.

A ball rounding a convex edge lies in the material against both faces, so square to either where it
touches it the wall is at least its diameter thick. Where a whole smooth crease's round is refused,
the walls behind the crease's two faces are read down to each face's far edge, at sixteen stations an
edge and between the thinnest's neighbours, and a wall nowhere the ball's diameter thick is what the
refusal names: the crease's point there, the face, the thickness and the ball (`fillet::smooth::thin`).
It is read only of a round refused already, so it refuses nothing itself; a face that goes on tangent
past its edge is not read, its wall going on with it; and a wall exactly as thick as the ball is not
said to be thinner.

## A contact and its crease over different faces of a side are walked apart

**Gate:** `seams_apart::a_foot_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches`,
`eave_overruns::a_rim_whose_ball_touches_the_eaves_all_the_way_round_is_rolled_run_by_run`,
`seams_apart::a_notch_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches`,
`seams_apart::a_foot_whose_crease_runs_up_a_housings_seam_is_rounded`,
`seams_apart::a_closed_foot_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches`,
`seams_apart::a_closed_foot_whose_ball_runs_off_the_body_is_refused`,
`seams_apart::an_edge_whose_contact_passes_the_end_of_its_seam_is_rounded_on_the_faces_beyond`.

**Where four faces of a side meet tangent at a point beside a crease, the crease may pass it on one
side and the ball's contact on the other** (#948 item 4): a housing's wall, the round of its upright
edge and each one's round of the top rim, a boss standing half out of the wall beside the corner.
The foot's crease runs up the wall and over the wall's rim onto the top; its ball touches the
corner's round and its rim. The contact then changes face at no seam that starts at a vertex of the
crease, so its side is walked for itself (`fillet::smooth::apart`): from the face it stands on over
the crease's end, across whichever tangent seam it crosses, to the other end. The side's strip is
what lies between the two walks, a face on each face of the side it lies over, **parted by the seams
within it, each followed** from where the contact, the crease or an end's cap meets it to where it
leaves the strip, and from a corner within the strip along every seam there. At an end where the
contact and the crease stand on different faces the cap crosses the seam between them, its curve
run on past the cut.

`roll_on` builds a crease this way where a face cuts it off at both ends: first where the ball
stands on another face than the crease's own over an end — rolled on the crease's own there, the
ball ran on a surface past its face's edge, and what it added was 0.8% too much with nothing said —
and otherwise where the crease's own construction refuses it.

**A run is asked where its ball stands, not only whether its contact is in the seam's line**
(`smooth::carried`, `apart::beyond`, #948): over a vertex where a side goes on tangent, the contact
may stand in the line of the seam there and past the seam's end, on a face beyond both (a wall and
its corner's round cut flat half a millimetre short of the rim's round, its edge rounded by a ball
of 1). No section there joins two runs, so the smooth crease is rolled as one, its contact walked
apart; asked of the seam's curve alone, run on without end, the round was refused as larger than
the wall holds. A piece of a surface already there (a plate's top a union left in two) is no such
face (`rim_rounds::a_rim_over_a_plate_of_pieces_is_the_rim_over_one_top`, the core's).

**A crease that closes round a loop is walked from over the middle of its first edge back to there**
(a pin square out of the wall, its foot's contact alone reaching round the corner): its canal is
seamed where it starts, with no cap; a side of one face is a ring between the crease and the
contact; and on a side of several, a loop that lies within another on one face is a hole in it.
It is walked so first where the ball stands on another face than the crease's own over the middle of
one of its edges: rolled on the crease's own, the pin's foot was 1.7% too much with nothing said.
**One whose contact goes round on a face the crease runs beside nowhere, across no seam between the
two, is not built round the loop** (`apart::roll`): no seam is laid but from where the contact or the
crease crosses it, so a strip there would be bounded by the contact alone. It is refused as soon as the
ball is walked, before its canal is fitted, and each run is rolled by itself (3DBenchy's roof, its
underside narrower than the ball's touch all round, rolled whole from each of its eight edges, 3 s of
work each, to be refused by its check). **Rolled by `roll` it is not walked** where the ball stood at
places round it is on such a face, of another surface than the crease's own, and that face's seams run
evenly beside the contact between them (`apart::elsewhere`): each edge of the roof's rim walked the
whole rim, 2 s of work. What the whole crease is refused by is worked out where one of the runs is
refused too, and says it.
**Whatever built it is held to the body** (`smooth::on_body`): nothing is cut off a loop, so its
contacts lie on the body's faces all the way round (or, a convex one's, over a hole in them, below),
or the round is refused — a ball reaching below
the wall's foot.

**A smooth concave crease's round lies on faces that are there** (`smooth::over_no_edge`, #948): an edge of a
side's faces, no tangent seam, that runs into the strip between the crease and a contact is a face
ending under the ball, and refused as such, whichever construction built the piece — a pocket in the
wall beside a boss's foot was rolled over as if the wall were whole. Read between the
crease's two ends alone, and of no edge of a face it ends at: past them the ball rolls on for what
cuts it off to take, off the body's own end where a face meets the run at a shallow crease. A point of
an edge is asked of the piece's faces whose boxes come to it alone. Gate:
`seams_apart::a_pocket_under_the_ball_between_its_creases_ends_is_refused`.

**Such a crease convex and open, its round over a hole in its side is the edge rounded and then
bored** (#948; Benchy's hawse holes through its well's rim): it takes material off, and over the hole
there is none to take. **An open crease whose contact crosses no seam apart from it refuses the same
hole**, a plain straight edge among them, the ball having no wall to touch (`holds_ball`). The
difference is known, and a refusal the side it errs on. Gate:
`rolled_on_seams::an_open_convex_rim_rolled_over_a_hole_in_its_side_is_the_rim_rounded_and_then_bored`.

**One that closes round a loop may leave the body over a hole alone** (`smooth::filled`, #948): a
contact off the body's faces stands, in the open, inside a loop of a face of its side that runs the
other way round than the face's outline, does not go round the surface, and falls into the material
at every edge. A wall that ended (a slot cut on down through the foot), a boss's foot, a post
standing in the hole and a surface run on past a seam are none of these, and are refused as before.
Gate: `rolled_on_seams::a_closed_convex_rim_rolled_over_a_hole_in_its_side_is_the_rim_rounded_and_then_bored`.

**A crease closing on one face, crossing no seam, is walked so where its ball runs off that face**
(`smooth::ring`, `rolls_over`, #948): a boss's foot beside a plate's rounded edge, its contact alone
reaching over onto the round, or its side on the seam itself. The run's own construction is tried
first, and refuses it for want of the face ("larger than it can hold"). **Where the crease touches a
seam, each goes on into its own there** (`apart::loops_of`): the crease's two edges in one loop, the
seam's two in the other, the strip's two loops touching at the point; and which loop is a hole in
which is read at its point farthest off the other. The round is continuous through the touch: a
millionth to either side it differs by as little. Gate:
`seams_apart::a_closed_crease_beside_a_seam_it_does_not_cross_is_rounded_on_the_faces_its_ball_touches`
(feet and mouths beside an edge's round and a wall's foot, to 1e-5 of the ball's sections).

**One that touches a seam and crosses another is walked so too** (#948): a pin's foot whose side
touches a wall's seam with its corner's round and whose top crosses the wall's rim. The touch cuts the
wall in two, the corner of it between the seams a face apart, so a side of a closed crease is walked over
its faces as they are, each edge of the crease on its own piece of their surface. Gate:
`seams_apart::a_closed_crease_touching_one_seam_and_crossing_another_is_rounded` (the foot and the
mouth, at the touch and to either side of it).

**Such a crease convex rolls over a hole in its face too**, held to the body as any that closes: a
drum's rim over a bore through its top, a blind one, a slot. A boss under the ball, a lip rounded and
a bore in the drum's side (its wall going round, `filled`'s loop no hole told of it) are refused as
before. Gate: `rolled_on_seams::a_drums_rim_rolled_over_a_hole_in_its_top_is_the_rim_rounded_and_then_bored`.

**A closed crease's contact may cross a seam that closes on itself** (#948, the Benchy's cabin
roof): a plate's rim rounded beside a post whose foot is one sheet closing round, a torus or fitted,
the ball touching the foot along each side and the plate's top at each corner. The seam is followed
on past the vertex it starts and ends at, and the line the foot is joined to itself along, which
starts there too, parts no two faces. A fitted sheet that closes on itself has no edge at that line:
the ball rolls on it read round itself (`geom::run_round`), not run on along its tangents from
there, which stood in the ball's way wherever it rolled; and its strip, where it lies over that
line, is laid on the same sheet opened elsewhere (`apart::opened_away`). Gate:
`seams_apart::a_rim_whose_ball_crosses_a_seam_that_closes_on_itself_is_rounded` (both feet, that
line under the strip and off it, to 1e-5 of the ball's sections).

**Not built this way:** a crease that comes to nothing, a side in pieces of one curved surface (of
one plane, below) of a crease a face cuts off, a contact crossing a seam past an end's
cut, and a sharp edge running into the strip; each is refused as before. A contact that only touches
a seam is rolled, and the Boolean joining its piece refuses the tangency it leaves there.

**A crease may run up a seam itself to that point** (the boss's side in line with the wall's edge):
the faces it runs along on either side of the vertex, the upright's round and the wall's rim, meet
there and nowhere else. The side then goes on from one into the other across each tangent seam round
the vertex between them, off the crease's own edges (`fillet::smooth::seams_between`), all of them
starting at the crease's vertex. Where the way round crosses an edge that is no tangent seam, the
crease is refused.

## A ring rolled round a loop on one periodic face is seamed along the face's own line through the crease

**Gate:** `post_foot::a_posts_foot_through_a_leaning_wall_is_rounded_round_the_post`.

**Where a crease rolled across seams closes round a loop and one side is one face of a surface
closed round its first parameter** (a post's cylinder, #1161: benchy's rod holder standing through
its transom), the strip between the crease and the contact is a ring, and its two loops are joined
by a seam along the surface's iso line (a generator of the cylinder): from a vertex of the crease to
the contact's own vertex where the contact crosses that line (`smooth::roll_on`, the contact split
there; `fillet::seamed`, each loop walked from that pair). The ball starts in the section through
the middle of the loop's least edge, and where the crease crosses the surface's lines aslant that
section's contact lies on another line than any crease vertex: joined to it, the seam was a chord
off the surface, and the Booleans refused the piece ("a cylinder's pieces end nowhere"). Each pair of
faces' offsets is traced within reach of the two faces (`4 r` and what a cut end rolls on beyond
them), not of the whole body: read on far past the faces, they may meet shallow where the ball never
comes, and the trace was refused there (benchy's transom with its rod holder, 160 below). The gate is
a slab under a well whose floor rounds up into a wall leaning back, bowed toward the well and
rounded over into the top, and a post leaning with the wall half in it: its foot's piece adds
itself to the slab whole, and its strip on the post is seamed by one line along the post's axis, on
the post.

## A crease that comes to nothing is rolled its whole length

**Gate:** `rolled_on_seams::a_crease_coming_to_nothing_between_two_rounds_is_rolled_its_whole_length`.

**A run ending where its two sides turn tangent is one canal along the whole smooth crease**
(`smooth::carried`), whether or not its ball's contacts cross the seams on the way in the vertices'
own sections: its spine ends there, and only the canal along the crease ends with it. An upright
edge between two edges' rounds, rounded less than they are, goes on down between them to the point
where both lie in the floor (the 3DBenchy's well at its transom's corners); held to the opening by
the ball, integrated apart from the kernel.

## A lowered chain that crosses itself is unioned there

**Gate:** `run_ends::a_chain_of_runs_crossing_itself_is_their_union`,
`run_ends::two_runs_either_side_of_a_short_one_are_unioned_where_they_cross`.

**A piece is glued to its chain only where it crosses no piece the chain holds** (`recipe`'s
`crosses`: other than one it is joined to, or one joined to the same corner's or rolled piece, each
in its own section of it); one that does starts a chain of its own, unioned with the first. Two
runs joined to one run are read against each other: where it is shorter than their sections are
deep nothing keeps them apart, and a plate's long sides' rounds meet past its short end's. A chain is glued at shared sections alone, so one coming
back through itself lay twice over what the two share, no solid: the rims of a boat's well, a
corner's ball each side of its ramp's foot and none where they cross at the stem.

## A side's pieces of one surface are one face to a crease rolled across seams

**Gate:** `rolled_on_seams::a_pocket_rim_whose_top_is_split_at_its_corners_rolls_as_the_top_whole`.

**A face a Boolean left split along an edge parting nothing of a side is no seam the ball
crosses** (#1161): where the crease walks on from one face of a side into another of one surface
with it (`fillet::one_surface`), its offset is the same surface, so the crease is read on the face
it came on first and the other is the side's too (`Crease::alike`), at its ends and beside it; a
seam it goes on across from such a piece is the one between the faces the links lie on. A
concave round's piece filling a corner lays its cap on the face its run is cut off by, beside that
face's own piece, along the stretch of the old crease the round filled — the old crease running on
from the side's rim tangent to the crease at the seam — and read as a seam the ball crosses there,
the crease ran along it and was refused. The gate is a pocket cut with sharp corners in a plate and
each corner filled again by what lies between the sharp corner and the round one: its top rim
rolled round the loop takes as much as it takes from the pocket cut whole, to 1e-9.

**Pieces on one plane are made one face before a whole crease is read** (#948,
`fillet::smooth::one_faced`): a plate of two blocks flush, a boss's foot or its hole's mouth over the
line between them. The line parts nothing, but the crease was in two runs at it, and the ball's
contact ran along pieces of one plane. The faces meeting edge to edge on one plane are joined
(`boolean::planes_joined`) and the edges parted there joined end to end, for the ball alone: the body
keeps its faces. Where the joined outline passes a vertex twice (the hole's circle touching the
plate's edge) it is walked round the vertex as the faces' own loops pass it, where `planes_joined`
refused.

**A contact run off its face beside the crease comes back over the seam it left by, or is walked
apart** (`smooth::rolled_along`): one that goes on from the face beyond into a third (the plate's
edge round in two pieces, the ball passing from the one the crease meets into the other and from it
onto the top) read as back where the reading's side turned over, 1.3 off the seam, and the piece had
a corner there on no curve of it: the Booleans refused it ("a cylinder's pieces end nowhere").

Gate: `seams_apart::a_crease_on_a_side_in_pieces_of_one_surface_is_rolled_as_on_the_side_whole`
(feet and mouths beside an edge's round and a wall's foot, the line through the post's middle and off
it, to 1e-5 of the ball's sections).

## A run that ends on a face no closed form bounds is cut off by the face's own sheet, or past it where it has none

**Gate:** `run_ends::a_rim_rounded_to_a_spline_wall_is_its_closed_form`,
`run_ends::a_rim_rounded_to_a_sheet_is_its_closed_form`,
`run_ends::an_inside_edge_ending_on_a_spline_wall_is_its_closed_form`,
`run_ends::an_inside_edge_ending_on_a_sheet_is_its_closed_form`,
`brep_offset::a_round_ending_on_a_sheets_offset_is_cut_off_at_it`.

**A run that ends on a face whose surface bounds no solid in closed form** (#1154 item 1): a spline
extrusion, a sheet, an offset. A plane's half-space or a cylinder's, a cone's or a sphere's solid
cuts a run off exactly (`cut_by`). Such a face has neither. Where its net runs on past its edges
(`Surface::sheet_net`) the run is cut off by that sheet, convex or concave (below); where it has none
and the run is convex, its piece is cut off by **the plane past the face** (`past_face`). That plane is square to the face's normal at
the run's vertex. It is moved off the run until the face's surface within three times the ball's
radius of the vertex lies on the run's side, and then a tenth of the radius further.

A convex run's piece is taken away from the body, and only what of it lies in the body counts. So
the piece is carried on past the face, into what lies beyond it, which holds nothing of the body,
and the Boolean that takes the piece away cuts it off at the face itself, exactly. The gates check
this against closed forms: a slab's top front rim rounded to a spline wall in plan that leans out of
square and bends back, and to a bicubic sheet bent both ways, each the corner the round's section
leaves integrated up to the wall, to 1e-9.

A concave run's piece is added, so it may not run past the face (#1161 item 3), and a convex run's is
where the round's own set ends, which the solver's gate holds it to: either is cut off by **the
face's own surface** (`Cut::Sheet`, `build::kept_by_sheet`). The sheet's exact net over its
own parameters (`Surface::sheet_net`: a spline or an ellipse swept along a line, or a B-spline sheet
run on along its tangents past its edges) is cut to the parameters the piece's box reaches, grown by
half its size either way, and laid as one face — on the swept surface itself, whose parameters are
the net's. The piece is split by it (`boolean::split`), and the cells on the run's side of its
normal are kept. The gates check this against closed forms: an L's inside edge ending on the same
spline wall, and ending on the same bicubic sheet, each the corner the round fills integrated out
to the wall, to 1e-9. **A sheet's offset** (a hull's inside, drawn in by its shell) cuts a run off as
the sheet does, the sheet's net laid the offset's distance off it (`sheet_net` says how far), and
the end it leaves is one surface with the wall it ended at (`ssi::same_within`: two offsets of one
net as far off it). A face with no name is no piece of another with none (`end_at`): a body's
unnamed walls were read as one face, and a round between two of them as ending on its own side.
`brep_offset::a_round_ending_on_a_sheets_offset_is_cut_off_at_it`, against the closed form of the
corner between a plane and a parabola's parallel. Any other surface still cuts nothing off ("cuts
nothing off yet").

## A run ending at a shallow crease is carried on until its section clears the face, and never further than its spine

**Gate:** `shallow_ends::a_rim_ending_at_a_shallow_crease_rounds_as_its_plane_does`,
`shallow_ends::a_curved_rim_ending_at_a_shallow_crease_is_rounded`,
`shallow_ends::a_run_past_a_wall_curling_in_returns`.

**A run that ends where the face cutting it off goes on nearly in the run's line** (#1154 item 3):
a wall going on out of a rim's wall by a few degrees. The ball rolls on past the vertex until its
whole section (its centre, its arc and the corner across it) lies past the cut. That takes about
`1 / sin θ` of the section's reach, `θ` the angle between the run and the cut: some twenty radii
at three degrees. So the cuts are read before the spine, and a spine traced round the run (on a
sheet's offset) is traced that far past each end, `4 r / sin θ`, held to 128 radii. A spine that
ends (a trace, a spline) holds its point at its end, so the ball rolls no farther than the spine
runs. A run whose section has not cleared the cut there is refused by name ("cannot roll on past
where … cut it off"), never stepped for ever. Whatever the faces' bands meet beyond a cut, by the
stations carried past it, is cut off with them and is no edge to the ball (`holds_ball_by`).

The gates round a slab's top rims where its front wall, a spline swept along `z`, ends and a plane
wall goes on out of its line by 90, 15 and 3 degrees. Each rim is cut off where the other wall meets
it (at 3° the two turn as one run, below). With the spline straight, each round takes off what the same slab with a plane front takes, to
1e-7. With the spline bowed, the round takes off the straight wall's and the corner's section
`(1 − π/4) r²` along the length the bow adds, to 1e-5. The run that never returned — a front
curling back in at its end, a wall going on 15° out of its line, rolled on past the end along a
spine held at its domain's end for more than ten minutes — is built.

## A run turning at a crease of under ten degrees goes on as one, its ball pivoting where the crease turns toward it

**Gate:** `shallow_ends::a_rim_turning_at_a_shallow_crease_is_one_run`,
`shallow_ends::a_rim_turning_twice_across_a_narrow_face_is_one_run`,
`shallow_ends::a_rim_turning_at_a_slanted_crease_is_one_run`,
`shallow_ends::a_curved_rim_ending_at_a_shallow_crease_is_rounded`,
`shallow_ends::a_rim_ending_at_a_shallow_crease_rounds_as_its_plane_does`.

**Where a run ends at a vertex where one of its faces is broken by a crease turning less than
`TURNED` (10°), and the edge between the other face and the face beyond the crease goes on from
there, `roll` rolls that edge too** (#1154 item 3, `turning`), and so on along every such crease.
A face going on tangent (a seam, cut off in the ball's section there) is no crease. Ended at the
crease instead, a run rolls on past the vertex until its section clears the face beyond, more
than `cot 10° ≈ 5.7` of the section's reach at ten degrees, through whatever else meets there:
#3DBenchy's gunwale turns at its bow from the wall onto a narrow face and on onto two sheets, by
2.6° to 7.6° (#1159). Each stretch is its own ball's, and the two meet in **the ball touching all
three faces** (`ball_among`). The spine and the contacts are the runs' own, cut where the ball
touches the next run's face and joined there. The edges are all the runs', and the trims are the
outer ends'.

**Where the ball touches each wall on its own side of the crease, the ball pivots there**
(`mitre_at`'s `Pivot`, #1159): the crease turns toward it, and that ball is the last of one run
and the first of the next. Each run is cut off at its own section through the ball's centre, the
plane of the ball's arc between its touches, square to its spine. Between the two the ball stands
still while the run turns: the piece there is the corner of the two walls and the face across,
cut by the two sections and the plane through the centre and the touches on both walls, less the
ball (`corner_among`, as three runs' corner is). The pieces are glued in the sections they share.
No canal is carried on past where its ball stands in the body: two canals carried on to cross
meet at the crease's few degrees, tangent to each other and to both walls at one point, and the
Boolean cannot part the curves they cut there. The ball's patch meets the sharp crease, which it
cannot reach, in a facet in that third plane, `r θ² / 8` deep. A run cut off short of its vertex
so is still rolled on past the vertex, whose section its strips run on to. Every other crease is
**mitred**: each run is cut off at the plane through the crease and the ball's centre, kept on its
own side, which for planes is the plane bisecting the crease, where the two balls' tubes meet, and
the two pieces are glued in it, or united where it parts. The crease lies in the plane, so each
run's strip on its wall ends where the body's wall does. Each run was once cut off by the next
run's face instead, as a run ending there is: that crosses the run lengthwise along the whole
stretch over which the wall bends off, so a crease turning away from the ball (concave along a
convex run) left a wedge of the corner between the two pieces, and a box bent 3° the reflex way
had 11.05 taken off where the round takes 12.88.

**Where the crease slants across the face across, it leaves the ball's cell through one run's
section** (`Exit`, #1159): the walls' angles to the face across part as the run turns, the ball
touching all three stands a radius or so along one run, and the vertex lies inside that run's
piece, past its section, rather than between the two sections. The ball still pivots, each run cut
off at its section through the centre, but the cell between them is `pivot_cell`'s: the walls',
the face across's and the facet plane's, the crease running from where it crosses that run's
section to where it crosses the facet, and the rim of the other wall and the face across from
section to section. The piece the crease crosses runs on past it out of the body, and is kept
within the other wall (its plane's half-space, the solid its surface bounds, or the body). A
convex run only: on a concave one, or where the touches on the two walls lie on the far side of
each other's sections (the sections crossing rim-side, the two canals overlapping there rather
than leaving a gap — #3DBenchy's underside, its two nets meeting the carrier), the run is mitred,
which leaves the canals' sections apart by up to a thousandth of a radius; the overlap's joint is
the two canals crossing along a curve tangent at its ends, not built. A face going on tangent at
the vertex is a seam, never a crease, however little it turns.

The gates round a box whose front is broken 3° and 4.5° along a vertical line, both ways, its top
rim rolled by one call at one edge, and a box whose front turns 4° onto a face 2 wide and 7.5° more,
both ways. Every edge is in the run. The spine is everywhere `r` under the top and `r` from the
nearer wall (bent the reflex way, the farther). The volume taken off is the prisms of the corner's
section `S = (1 − π/4) r²` along the walls' lengths to each crease, and at each crease, turned
toward the body, the two runs each `r tan(θ/2)` short of it and the ball's corner, `r³ tan(θ/2) −
θ r³ / 3` (the kite of the walls and the sections `r` deep, less the ball's wedge of `θ`); turned
away, the mitre's `−2 tan(θ/2) S ȳ`, `ȳ = r (10 − 3π) / (3 (4 − π))` the section's middle's depth
from the wall — to 1e-9 of the box. The two agree to first order in `θ`. The other two gates round
a slab whose front is a spline, bowed and straight, its wall bent 3° either way. The slanted gate
rounds the box bent 4.5° with its top tilted 25° either way along the run and its ends square to
the rim's two edges, from either edge: the crease leaves the cell through one run's section, then
the other's, and the two rounds take off the same to 1e-9 of the box, each edge's section (the
corner of its wall and the top at their dihedral angle) along its length to within a hundredth
of `r³`.

## A corner where three rolled runs meet is the ball touching all three, its runs cut off at its sections

**Gate:** `corner_patches::a_corner_of_three_rolled_runs_under_a_sheet_is_the_balls_triangle`,
`corner_patches::a_concave_corner_of_three_rolled_runs_over_a_sheet_is_the_balls_triangle`.

**A corner where three rolled runs meet, between faces of any surfaces, is closed by the ball
touching all three** (#1154 item 4, `fillet::corner_at`): its centre where the three faces' offsets
by the radius meet, by Newton's method from the corner's tangent planes, each step the three
tangent planes at the centre's feet moved by the radius and met; the corner's piece the cell the
three sections through the centre cut from the corner, less the ball (`corner_among`). Each section
is the plane of the ball's arc between two touches, which is the canal's section of the run along
that edge where its centre passes the corner's, so the ball's triangle meets each canal tangent
along a great arc; each run, cut off at the vertex by the third face as `roll` cuts it, is kept past
its section (`Corner::trimmed`), and the four meet in the sections alone. A touch on a searched
surface is the foot settled by Gauss–Newton's steps past `inverse`'s tolerance (`foot_settled`: a
sheet's touch 6e-8 along it set the triangle's area 6e-9 off). Refused where the vertex has other
than three edges or faces, where its edges turn both ways, or where no ball touches the three. The
gate is a box whose top is a shallow bicubic sheet: its triangle's area `r² E` (its spherical excess,
from a centre and touches found apart from the kernel), its piece the cell less the cone `r³ E / 3`,
the four pieces' union their sum, each to 1e-9, the canals through the arcs with the ball's normals;
and the cavity it leaves in a block, its corner the same piece, and its four pieces' union their sum
too — the upright run cut off by the sheet itself (#1161 item 3).

## A radius whose rate jumps breaks the canal at each crease

**Gate:** `varying_rounds::a_pocket_floor_round_eased_through_tighter_corners_is_its_closed_forms`,
`varying_rounds::a_radius_of_no_size_a_closed_rim_and_a_crease_off_the_run_are_refused`.

**A radius whose rate jumps** (`roll_varying_creased`, eased up to a side's middle and down again)
breaks the canal at each crease (`canal_fitted`'s breaks): each stretch fitted on its own and joined
row for row, the crease a crease of the net and not a kink the fit halves its spans round (1083
poles a side where the fit round it took 1743). brep-bench's
fillet/pocket-floor-round-eased-through-tighter-corners — four sides creased at their middles, four
standing corners, the eight pieces glued at their sections into one ring (`fillet::joined`,
`boolean::glued` at the recipe's own bar for rolled pieces, `join_bar`) and filled in at once — is
its closed forms to 1e-10
(`varying_rounds::a_pocket_floor_round_eased_through_tighter_corners_is_its_closed_forms`); filled
in one at a time, two sides' canals, carried on along the floor past their contacts, are read as
touching along a line and refused. Refused: a radius of no size anywhere along the edge, a run that
closes, a crease off the run, a face's offset that is no surface, a face that cannot hold the ball
(`holds_ball_by`).

## A canal is broken where a contact crosses a sheet's knot line its curvature jumps across

**Gate:** `knot_seams::a_rim_along_a_sheet_creased_at_its_knots_is_its_closed_form`.

**Where a contact crosses a knot line of a sheet it rolls on** that the sheet is less than twice
differentiable across — a knot of a cubic's multiplicity two or more inside its domain, of a
quadratic's one or more (`knot_crossings`) — the sheet's curvature jumps, its offset is creased
there and the ball's centre turns a corner its fit along cannot follow but by halving without end.
`roll` breaks the canal at each such crossing (`canal_fitted`'s breaks), as at the edge of a sheet
run on, each stretch fitted on its own and joined row for row. brep-bench's benchy has the knots of
its well's nets doubled: the canal along the well's floor was refused 3e-4 off its fit after 4096
stretches, and fitted within the bar, the Booleans that cut it from the well read a piece that did
not close. The gate's slab has a front cubic along its run, its knot 1 doubled, its curvature 0.30
on one side and 0.38 on the other: the round of 0.5 along its top front rim takes off `S (L − ȳ Θ)`
to 1e-9 of the slab (`S = (1 − π/4) r²` the corner's section, `L` the front's length between the
slab's ends, `Θ` the angle it turns and `ȳ` the section's centroid's depth), its contact on the
front holding a knot of full multiplicity at the front's knot.

## A contact run off its face across a tangent seam beside the run rolls on the face beyond

**Gate:** `seam_overruns::a_ball_wider_than_its_ledge_rolls_on_across_the_seam_onto_the_rim`,
`seam_overruns::a_ball_round_a_leaning_boss_rolls_on_across_the_seam_beside_its_wall`,
`eave_overruns::a_rim_whose_ball_touches_the_eaves_the_whole_run_rolls_on_them_end_to_end`,
`eave_overruns::a_rims_runs_handing_over_on_the_eaves_end_on_one_arc`,
`seam_ends::a_foot_whose_ball_stands_on_a_ribs_round_at_its_low_end_is_rounded`,
`seam_ends::a_rim_whose_ball_stands_on_a_ribs_round_at_its_low_end_is_rounded`,
`seam_ends::a_foot_whose_ball_stands_on_a_ribs_round_from_end_to_end_is_rounded`,
`seam_ends::a_foot_whose_ball_crosses_a_ribs_seam_past_its_low_end_is_rounded`.

**Where a side's face goes on tangent into another across an edge beside the run** — not from the
run's vertex, as a smooth crease's side does — and is narrower than the ball's touch over a stretch
(#1161 item 1, brep-bench's benchy: its gunwale's band underside, between the hull and the band's
rounded outer rim, narrower than a ball of 0.2 for 2 mm on each side), the ball there rolls on the
face beyond (`fillet::overrun`): its centre on that face's offset and the other side's, its contact
on it. It changes face where its contact on the side's own face crosses the seam's normal surface —
past the plane through the seam square to the face there, read from the section's corner — where
the two balls are one, touching both faces at the seam; the canal is fitted in pieces broken there,
the offsets' curvatures differing across. The side's strip is cut along the seam between the two
crossings, the stretch between the seam and the contact laid as a face on the face beyond, on its
surface, and the canal's meeting with that surface given to the Booleans as the contact over the
stretch, its whole meeting (`overrun::given`): off it the ball stands on the side's own face, the
face beyond bending away past the seam. Both `roll`'s run and the smooth crease's (`smooth::roll_on`)
read it, the second round a loop that closes too. Before, a ball wider than its face was refused
as larger than the face could hold, and where its touch only grazed past the seam — the band's,
0.0008 past it — the round rolled on the face's surface carried on, and the Boolean that added it
refused the touch it made with the face beyond, "nearly touching".

**A stretch may run to an end of `roll`'s run where the run goes on tangent into the next** (a
section cuts it there, #1161 item 4, benchy's roof: its underside between the back and the eaves'
round 0.195 wide, the rim's ball 0.4): the ball stands on the face beyond to the canal's end, the
next run taking on there in the same section. The cap at that end runs from the contact across the
face beyond to the seam and on across the side's own face to the corner, the seam's piece starting
in the cap's plane. A seam closed on its curve's ends, not periodic (the contact of a closed
crease's canal), is taken the way round past the contact's middle and broken into edges where it
passes the curve's ends; and a face beyond on a sheet closed and not periodic (that canal itself),
where the stretch crosses where the sheet joins, is laid in two faces split along the sheet's iso
line there (`sheet_join`), each read in parameters on its own side of the join. Such an end is
cut in the section of the ball standing on the face beyond — its centre where its path crosses the
plane of the ball the side's own face would hold, which holds the seam the run goes on across, and
the plane its arc — not in that other ball's plane: the next run's ball there is the same ball, its
contacts the same, so the two pieces end on one arc, where the other plane, leaning off it where
the face beyond curves across the run (the eaves round the house's corner), cut the two canals,
which part beyond it, along two curves, and the Boolean adding the second piece left a lens
between them (benchy's roof, 0.6 long and 1.2e-6 across, refused by a door frame added after).

**And it may run to an end a face cuts off** (#1873: the foot of a rib whose sloping top is rounded
into its side, the rib's low end no higher than the ball's touch): the ball rolls on past that end
against the face beyond, as it does against the side's own, its contact read against the seam's
curve run on past its edge from there to the canal's end alone, and the cut takes off the whole
piece there. Where the contact crosses the seam only past an end, as far as the ball rolls on,
the canal changes face there as anywhere else. So it is of a seam that is a line or a conic and a
face a closed form carries on past its edge; onto a sheet, which ends at its edge, it is not built.
Before, such a ball was refused as larger than the side can hold, or, its touch past the seam from
one cut end to the other, rolled on the side's plane run on, up to where no ball stands, with
nothing said.

A stretch running
to any other end of the canal, across a seam's end or on both sides at once, or past the seam by
no more than rounding, is none: the run is built as before, and a ball wider than its face refused
as larger than the face can hold.

The gates' step has a wall `x = 0` and a ledge `z = 0` holed beside it, the hole's rim rounded to 1
into the ledge, its torus 0.6 off the wall: the wall's foot rounded to 1 rolls onto the torus for
`|y| < y*`, `y* = √(6² − 5.6²)`, its centre `R + 1` from the torus's core circle with its centre 1
off the wall — the spine that closed form to 1e-7, its face on the rim spanning `±y*` to 1e-8 —
and it adds the columns under the balls' envelope over that stretch, integrated, and the corner's
section swept beyond, to 1e-8 of the step. A boss leaning 10° about `x` on a plate holed the same
way beside its wall `x = 0`, its foot's crease closing round its corners' leaning cylinders, rolls
the smooth crease's one canal, the spine the step's beside the hole, and adds beyond what it adds
on the plate with no hole the step's columns less the corner's section swept over that stretch.
The third's slab has a side `x = 0` whose run `|y| ≤ 4` goes on tangent round corners of 3 at both
ends, over a house leaning 10° about `x` whose wall `x = 1.2` is rounded into the slab's underside
by 1, one closed crease starting at the wall's vertex `y = 0`: the side's rim rounded to 0.5 rolls
on the eaves' round from end to end, its centre 0.5 off the side and 1.5 off the eaves' axis — the
spine that closed form to 1e-7 — its face on the eaves in two at their sheet's join, and it takes
off that section (by Green's theorem over its lines and arcs) over the run, to 1e-8 of the slab.
With the house's wall straight only to `|y| = 3.7`, the eaves curving round its corner where the
side's run hands over to the corner's, the two runs cut from the slab leave no face smaller than a
thousandth of a square millimetre (before, a lens of 5.2e-7 between the two curves).
The rib's gates have its side `y = 0` rounded into its top across a line falling along it: a foot's
ball of 1 against the floor and a round of 1, a bottom edge's within the rib against one of 3, the
touch crossing the seam midway, a twelfth past the high end, two and a half past it, and nowhere; and
touching the side all along the rib, the seam crossed a fifth past the low end. The spine is
the closed form (the ball's radius off the side, or off the round's axis by the two radii's sum or
difference) to 1e-6 on past both ends, and the volume the integral of the columns between the rib and
the balls' envelope, to a millionth.

## A ball rolls on against a sharp edge beside the run where the face beyond turns back over it

**Gate:** `lip_overruns::a_ball_wider_than_the_wall_under_a_boss_rolls_on_against_its_lip`,
`lip_overruns::a_ball_rolls_against_a_lip_to_the_end_that_cuts_it_off`,
`lip_overruns::an_edge_run_on_past_its_end_holds_no_ball_in_mid_run`.

**Where a side's face has a sharp edge beside the run and the face beyond turns back toward the
ball** — the material going on past the edge, so the edge is a lip: reflex to a ball inside the
material, convex to one outside — and the face is narrower than the ball's touch over a stretch
(benchy's well floor under the hawse pipes' mouths, where the bore leaves the wall narrower than
the floor's round of 1 can touch), the ball there touches the lip itself (`fillet::overrun`,
`Beyond::Lip`). A sample is on a lip where the face beyond's outward normal at the nearest point of
the edge leans toward the ball's way across it by more than a hundredth; edges of one face against
one face beyond are read as one lip. Over the stretch the centre lies on the other side's offset,
in the plane through the run's centre square to its guide, the ball's radius from the lip — walked
along the offset's line in that plane from the centre on the guide, the root bracketed over twice
the radius — and the contact is the point of the lip nearest it. The lip's contact lies on the
side's own surface, so the piece is built as the side's own (no face beyond laid, no meeting given
the Booleans) and the lip's edges are held by the ball (`holds_ball`). A stretch runs to an
end a face cuts off, the ball rolling on past it against the lip's curve run on (a line's or a
conic's, which is itself past its edge's end) and from the edge's end to the canal's alone: a line
that crosses the run again far from its edge holds nothing there; at an end where the run goes on, tangent or turning
at a shallow crease, it is none, nor, of a convex edge's round, is one from end to end of the run,
whose face holds the ball nowhere: a ball wider than its face there is refused as before. A fill's is
the rule below. Before, benchy's hawse
mouths' lips were rounded 0.003 for the ball to roll on.

The gate's block `x ≤ 0`, `z ≥ 0` has a boss of radius 2 standing out of its wall along `x`, its
bottom 0.5 over the floor; the floor's edge rounded to 1 rolls against the boss's lip, the circle
the wall and the boss meet in, for `|y|` within where the ball's touch on the wall reaches it: the
spine is the closed form `−√(R² − (R_B − ρ)²)` deep to 1e-7, R from the lip over that stretch, the
wall's contact on the lip there; and the volume taken is the integral across the lip and the
corner's section swept beyond, to 1e-8 of the block.

**A face over a convex run's end that meets a side at a reflex edge is no end of the run**
(#952, `fillet::beyond_end`): the material goes on past that edge and the ball rolls on against it.
Past the lip's lowest point the boss's cylinder faces out over the end as an end face does, and it
was taken for one: the run was kept inside the boss, and a sliver of its round, 0.023 of 1.287,
taken in silence. The second gate cuts the block off by a plane there, square and leaning, and
holds the round to the whole block's cut off by the same plane. Refused still: the run cut off
0.5 short of the lip's lowest point, its sections past the end leaning too far to pass the vertex,
and one ending within a hundredth of where the ball's touch reaches the lip.

## A fill is held by the edge its face ends at, where the face is lower than the ball touches it

**Gate:** `edge_held::a_ball_rolls_along_the_top_edge_of_a_wall_lower_than_it_touches`,
`edge_held::a_ball_rolls_round_the_rim_of_a_boss_lower_than_it_touches`,
`edge_held::a_ball_rolls_from_the_wall_onto_its_edge_where_the_wall_comes_down`,
`edge_held::a_ball_rolls_along_an_edge_across_a_barrel`,
`edge_held::a_ball_held_by_an_edge_across_a_barrel_is_rolled_past_its_end`,
`edge_held::a_ball_rests_on_a_walls_top_and_its_ledges_edge_at_once`,
`edge_held::a_ball_rests_on_a_bosss_rim_and_its_flanges_at_once`,
`edge_held::a_ball_goes_from_one_edge_onto_two_and_onto_the_other`,
`edge_held::a_ball_swings_round_the_corner_its_edge_comes_down_about`,
`edge_held::a_ball_rests_on_the_rim_under_a_holes_mouth_and_not_over_it`,
`edge_held::a_ball_held_by_a_ledge_stands_clear_of_a_wall_behind_it`,
`edge_held::a_run_ending_on_a_slots_round_end_is_cut_off_by_its_sides`,
`edge_held::a_run_ends_on_every_piece_of_a_flush_side`,
`edge_held::a_convex_edge_under_a_wall_too_low_all_along_is_refused_still`.

**A concave run's ball rests against a convex edge its face ends at, over as much of the run as the
face is too low, from end to end where it is low all along** (#1931; `overrun`'s lip). Its centre lies
on the other face's surface offset by the radius, the radius from the edge; its section is the arc from
the edge to its touch on the other face, tangent there and to nothing at the edge. By the edge and the
face that is:

- a straight edge along a plane, or along a cylinder's or a cone's line it is parallel to: a cylinder
  about the line the centre runs along, exactly (`ruled`, the strip closed by the edge's own line);
- a circle about the axis both faces are turned about: a torus, exactly (`revolved`);
- any other: the canal of the ball, fitted as every canal is, parted where the ball goes from the face
  to the edge — there it touches the face *at* the edge, so the two canals meet on one arc, tangent, their
  curvatures not the same — and where it goes from one edge to the next.

**Which way is past the edge** is read of the face, which lies on the left of its edge (`way_in`), not
of the run's corner: where the edge comes down round a corner (a rib's end between its top's rounds)
the ball swings off the face's end, its centre and its section's corner past the edge while it touches it
still. **The run is carried on by the ball the edge holds** until its whole section is past what cuts it
off, as every run is; and where a section's arc leaves the edge behind the face's surface, it is cut off
where it comes out of it (`Lip::out_of`), the strip on the face running to there. **The ball rests on
the edge alone** (`Lip::rests`): one whose centre stands over the face beyond the edge would go into the
material there, and is refused. **And it stands clear of the rest of the body** (`stands_clear`): held by an
edge its centre is nearer the wall than a ball's that touches the face, over whatever is behind the edge, and a
taller wall set back from a ledge by less than the ball needs is refused by that wall's name
(`edge_held::a_ball_held_by_a_ledge_stands_clear_of_a_wall_behind_it`). **The face lies between the edge and the run** (`Lip::stands`): a hole's
mouth in it holds the ball by the rim under it, and against the rim over it the fill would hang across
the mouth, its back bare, 0.39 of it on a hole of 1.

**The piece is bounded along the edge by the edge's own curve** (`Lip::along`, a line or a conic), not by
the net's fit of it, and its contact with the face is given in stretches parted there: the fit weaves
about the edge within its rounding, and a Boolean cut the edge at every crossing, into 240 pieces along
one of 8. The guide's points are spaced by how far the held ball goes (`guide_by`), which swings far about a
corner over a short way of the spine.

**A face beyond the run's end that meets a side at a convex edge is no end of a ball's run** (`beyond_end`,
its `ball`): the side ends at that edge with nothing beyond, and the ball is held by it. Past a rib's
short end face stood its sloping top, which faces on past the end: taken for an end face it cut the round,
rolled against the plane of the side, off at the top's own plane, 1.936 where the ball leaves 1.374. A flat
is cut off by it as it was, and so is a ball past an end that holds no whole section of it, a cylinder
or a sphere narrower than the ball: a slot's side past its round end (`edge_held::a_run_ending_on_a_slots_round_end_is_cut_off_by_its_sides`).

**A face on one surface with an end face holds no ball** (`seams_beside`): it is a piece more of that end, and
its edge with the side lies along what cuts the run off. An eye across a bar, its ends flush with the bar's
sides, has its lower rim there, whose circle read on past the bar comes round to the run over it
(`edge_held::a_run_ends_on_every_piece_of_a_flush_side`).

**The edge may let the ball go past the run's end, and before its section is clear of it** (#1957). There
the face is as high, run on, as the ball touches it: the ball goes back onto the face's surface and is rolled
on by it, parted where the edge lets go. A square end 0.7005 over a barrel at its corners held no ball of
0.705, which its edge holds to 4.08 out where the run ends at 4. **And how far below its touch an edge holds a
ball is read by the strip, not the radius**: faces at an acute angle are touched farther from their corner
than the radius is long, and a leaning wall's edge was not found at all where it stood more than a radius
short of the touch (an end at 64° under a ball of 1).

**Two edges hold it at once, one of either face** (#1957, `Lip::between`): a wall lower than the ball touches
it on a ledge narrower than that. In each section the centre is the radius from both edges' curves and the
ball touches neither face, so the section is the arc between the two: a cylinder where both run straight, a
torus where both are rims about the faces' axis, and elsewhere a canal parted where the ball goes from one
edge to two. **Where each edge is past is read of the ball the other holds, not of the ball on the two
faces**: held by the wall's edge the ball stands nearer the wall, and may touch a ledge its own touch on the
floor was past, which then holds it by its face (a wall 0.3 high on a ledge of 0.9, under a ball of 1).

Refused, as too low: a flat (a chamfer's leg stands on its face); an edge at which the face beyond turns
so little that the ball would rest on it; and an edge the ball comes off along the run and not at its end
(`roll_part`'s `lost`), where the fill would stand over the face beyond with its back bare: a rib's end 0.3 proud
of its barrel under a ball of 2, where the ball rests on the sloping top from end to end
(`flush_end::a_ball_come_back_over_a_low_end_is_refused_by_that_end`).

The gates measure the piece against an integral of what the balls leave, each ball's centre found from
the edge's own point and not by the kernel: to 1e-11 of the body for the closed forms, 1e-5 for the canals.

## A fill goes on over the face beyond where its own edge runs out

**Gate:** `runs_out::a_ball_goes_on_over_the_round_its_edge_comes_down_by`,
`runs_out::a_ball_goes_on_over_a_slope_down_to_a_low_toe`.

**An edge that comes down to the other face, or near it, holds the ball only until that rests on the face beyond**
(#1969): on a slope of 5/6 down to a flat floor, where the edge is still 0.232 of the radius up. Where that is before
the ball's section has passed the vertex the run ends at, and the face beyond does not end the run
(`overrun::runs_out`: the crease goes across its surface again, or another face ends the run), the ball goes on over
it: the same ball, at the section where it came off the edge, on the offsets of the face beyond and the floor.

- Whether a section has passed the vertex is read of what it leaves in front of the wall, as the roll itself reads
  it (`Lip::out_of`): at a rib's end whose rounds stop at a sharp upright, the ball is past the side by that while it
  still touches the edge short of it, and the run ends there as before (in the solver's suite,
  `edge_held::a_rib_whose_rounds_bring_its_end_down_to_a_cone_is_filleted_by_two`).
- The run is cut at a section of its ball: over the vertex, where one the ball has gone over stands there; else a
  little short of where it comes off the edge.
- What is past that is made by itself (`beyond_run`): the ball turning about the edge until it rests on the face
  beyond, read by its turn and not by the place along the edge, which all but stands still there (`Resting`); then
  the ball on the two faces, until its touch on the floor comes to the wall's own surface, where the piece closes
  at a point. Where its arc comes to the wall all along itself as it turns, as at a wall's toe, the
  piece closes on the curve the canal cuts the wall in.
- The faces the run ends on cut it off still, but the one it went over, and those reached only across that.
- A ball that would run off the face beyond before it is behind the wall is refused, by that face.

The gates work out what the balls leave by themselves, to 3e-4 of it over a round and 1e-4 mm³ over a slope, for
balls of 0.2 to 2 and toes from half a millimetre to 1e-4, and hold each result closed, with no face a micron thin.

## Straight edges rounded together are placed by surgery on the boundary, each corner closed by rule

**Gate:** `rounds_together::a_box_rounded_on_every_edge_is_planes_cylinders_and_spheres`,
`rounds_together::a_triangular_prism_rounded_on_every_edge_is_its_steiner_body`,
`rounds_together::a_cavitys_edges_rounded_fill_it_into_a_rounded_box`,
`rounds_together::a_boxs_top_rim_rounded_alone_is_mitred`,
`rounds_together::rounds_running_out_on_a_face_end_on_its_plane`,
`rounds_together::a_bosss_rounded_uprights_and_foot_meet_on_tori`,
`rounds_together::a_half_cylinders_rounds_meet_mitred_beside_its_side`,
`rounds_together::a_drafted_bosss_rounded_uprights_and_foot_meet_on_tubes`,
`rounds_together::a_drafted_pockets_rounded_uprights_and_rim_meet_on_tubes`,
`rounds_together::nist_ctc_02s_drafted_shell_is_rounded_in_one_call`,
`rounds_together::a_corner_whose_tube_would_fold_is_refused`,
`rounds_together::rounds_it_cannot_close_are_refused_by_name`.

**Edges rounded together, the kernel placing every piece** (`rounds::rounded(b, edges, r, tol)`,
brep-bench's fillet/box-all-edges): a set of edges rounded in one call. Where they are straight,
each between two planes or between a plane (or a cylinder) and a cylinder along its ruling, and each
vertex they reach has three edges, the solid is built anew by surgery on its boundary — nothing
fitted. Each edge becomes a cylinder about its spine, the line along the edge where the two faces'
surfaces moved `r` the ball's way meet (`rounds::spine_of`, `Surface::offset` and `ssi::intersect`:
a plane moved along its normal, a cylinder about an axis along the edge grown or shrunk by `r`;
refused where they meet in no such line; between planes the edge moved `r / tan(θ/2)` along each, θ
the angle they span on the ball's side); each face keeps its loops, each rounded edge's use replaced
by its contact line (on a cylinder one of its rulings, the face's normal the same all along it)
between where its run ends at its two corners. A corner is closed by how many of its three edges are
rounded (`rounds::Close`). **All three, of one convexity**, between planes: the triangle of the ball
touching its three faces, bounded by the three cylinders' end arcs — each spine runs through that
ball's centre, so each run ends in the plane through it square to its edge, on a great circle (the
sphere's frame turned so the triangle stands about `u = π`, clear of its seam and poles). **Two**
(issue #1065's item 7: a box's top rim alone, a boss's foot round its sharp uprights; #1075 beside
curved faces): the two runs go on past the corner and meet in a **mitre**, the plane through the
crossing of their spines bisecting their axes (normal the difference of the ways they run from the
corner) — two cylinders of one radius whose axes cross mirror each other in it, so they meet along
the one ellipse there, whatever faces they lie beside; between planes meeting the shared face at one
angle it is the plane bisecting the two faces, `n_A − n_B`. Where their arcs turn alike the ellipse
runs from the touch on the face they share to the point where both contacts meet the sharp edge,
which is shortened to it. Where one turns further — its faces meet the shared one at another angle
than the other's, or one of them is a cylinder, as a half cylinder's flat meets its side and its end
— the contacts meet the sharp edge at two points: the ellipse ends where the shorter round touches
its far face, and the longer **runs on past the mitre, out on that face**, to where its own contact
meets the sharp edge, which is shortened to there; that face's loop takes the run-out between the
shorter's contact and the sharp edge (`closed_by`). So the two take the union of their prisms run on
past the corner, each its section along its whole run within the solid; a cut at the mitre would
leave the longer's prism standing beyond the shorter's there. The sharp edge is any curve (a half
circle where a cylinder meets an end), its parameter read at its new end on the turn it had. Refused
where the two rounds end off the edge they leave sharp. **One** (a round whose run ends among sharp
edges): it **runs out on the third face**, its contacts ending where they meet that face's surface,
on the two sharp edges there (each shortened), and its end the cylinder's meeting with the surface
(`run_out`) — on a plane its section, a circle where the plane stands square to the spine, else an
ellipse (`section`: minor axis `r`, major `r / cos φ`, its parameter the cylinder's angle from where
its major axis stands); on a cylinder, cone, sphere or torus the curve the two meet in — in closed
form where `ssi::intersect` gives one through both contacts, else traced through the points where
each of the round's rulings between them crosses the surface, each crossing proved
(`query::curve_surface`), so the trace lies on both — which the third face's loop takes between the
two edges it shortened. **All three, one of the other convexity** (item 9: a boss's uprights and
foot rounded together, a pocket's uprights and rim), between planes, where the lone round's two
faces stand square to the face the pair share: the pair's ball rolls round the lone round's cylinder
on a **torus** about its axis, of radii `2r` and `r` — the lone round ends level with the pair's
spines, each of the pair ends square to its spine at the torus's meridian, and the shared face keeps
the torus's foot, the circle of radius `2r` about the lone axis; the torus's patch is bounded by
four circles, each a line of its parameters. Where the lone round's faces lean to the shared face (a
drafted boss, #1076) the pair's ball's centre runs `r` off the shared face and `2r` from the leaning
axis, on the ellipse that plane cuts the cylinder of radius `2r` about it in (semi-axes `2r` and
`2r / cos ψ`, `ψ` the axis's lean), and the ball rolls on the **pipe of radius `r` about that
ellipse** (`Surface::Tube`, [geometry.md](geometry.md); about a circle `Surface::tube` makes it the
torus, so a square boss is unchanged to the bit). The pair's spines end tangent to the ellipse,
where the centre's distance to the shared face and to the lone axis are both met, square to the
spine; the lone round ends on the plane through the corner ball's centre that halves the ellipse
radially onto the cylinder (normal `2n − (n·d) d`, `d` the axis, `n` the shared face's normal), its
end that cylinder's section there; the shared face keeps the pipe's foot, the ellipse moved `r` onto
it, a line `v` constant. The patch is bounded by those four conics, each inverted exactly onto the
pipe. Its regularity is the corner's admission (`geom::tube_regular`, as `topo::poleless` reads it):
the ellipse bends tightest at `(2r)² / (2r / cos ψ) = 2r cos ψ`, which the pipe's `r` stays under
while `ψ < 60°`; at 60° and past it the pipe folds on itself and the corner is refused by name. Every
edge is shared by construction and every pcurve written exactly (a
line in a plane's or a cylinder's parameters, a great circle's ends on the sphere, any other curve
inverted on its face, read on a surface that turns round on the turn of the use beside it), so the
cube of brep-bench's case is built and checked in a fifth of a millisecond, where rolling each edge
and cutting each piece and corner cell took seconds and left fitted canals. Refused by name: a face
beside a round neither a plane nor a cylinder along it, a face met at a corner on no plane,
cylinder, cone, sphere or torus, an edge no line does, a corner of other than three edges, a corner
where three rounds meet beside a face no plane carries, convex and concave rounds at a corner one of
whose edges stays sharp, a tube's corner leaning 60° or more, a mitre ending off its sharp edge, a round that never meets the face it
runs out on, a round wider than a face beside it holds (a contact line run past its corners, or a
sharp edge it ends on shortened to nothing). A set of which no two edges share a vertex, some
running out, is rolled instead, each edge in turn (`fillet::roll`, any faces), each piece cut off a
convex edge and filled at a concave one. A round along a curved edge (a torus where a cylinder meets
a plane square to it, a canal where two cylinders cross: NIST CTC-05's hub into its bar's flat and
crown) is not built by the surgery yet, so a chain of them run on over a sharp corner is not either
(#1075's remainder). `rounds_together` is the gate: a box (and one turned off the axes), a
triangular prism and a cavity's twelve concave edges against Steiner's formula — a convex polyhedron
rounded all over is the one its faces moved in by `r` bound, grown by the ball — to 1e-12; a box's
top rim alone (also turned) mitred, its volume the section `(1 − π/4) r²` along the perimeter less
the moment `(5/6 − π/4) r³` swept past each corner `2 cot(θ/2)` times, and its area; three edges of
its rim, mitred twice and run out twice; a triangular prism's two top edges mitred at its apex and
run out aslant, each run-out taking the moment `cot α` times; a hexagonal boss's foot mitred round
its six convex uprights, the moment added; a pocket's floor mitred into its sharp corners; a square
boss's uprights and foot, and a pocket's uprights and rim, meeting on tori, their fill turned round
the corners by Pappus — each built by the general mitre and run-out, the planar surgery's closed
forms held to 1e-12; a trapezoid prism's top edges meeting the top at 116.6° and 90°, mitred with
the square one run on out over the slanted side; a half cylinder's flat rounded along its side and
its ends, its side's rounds beside the cylinder mitred at the four corners and run on out over the
ends; and two of those rounds, a chain mitred at one corner, run out square on an end at another and
traced out on the cylinder at the third — each against its rounds' prisms integrated (no B-rep
read): the wedge as their union, each section along its whole run less what both take, to 1e-12; the
half cylinder's, where that union is each cut at the mitre and the faces it runs out on, to 1e-10
(1e-9 with the trace); a drafted boss's and a drafted pocket's meeting on pipes, every pipe edge
the pipe's at its pcurve's parameters and tangent to its neighbour across it, their volume to 1e-9
against the rolling ball's own fill — below the ball's centre the inside of the inner parallels of
the centres' curve (Steiner's, area `A − P w + π w²`), less the gap above where the ball touches a
leaning side, above it the boss less the upright rounds' corners, a quarter of the centre curve's —
which at no draft is the tori's Pappus volume; NIST CTC-02's drafted shell rounded in one call; a
corner whose pipe would fold refused; and the refusals.

## A chamfer's flat is fitted with every stretch doubled, then halved again only where it still misses

**Gate:** `brep::a_beans_rim_chamfered_is_its_closed_form`.

A chamfer's flat is fitted as before, every stretch doubled, and where that stops short, halved
again only where it still misses (`nurbs::fit_net_refined`): along a cubic its legs are once
continuous at each knot (the parallel curve's speed follows the curvature, whose rate jumps there),
where doubling every stretch stopped 14 times short of the bar; a flat doubling fits is fitted as it
was.
