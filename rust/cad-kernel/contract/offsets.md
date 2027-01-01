# Offsets and local edits

Part of [the kernel's contract](README.md): a solid grown, shrunk, shelled or thickened, faces
drafted, faces deleted, rounds taken out. Read it when you touch `offset`, `draft`, `defeature`,
`taken_out`. Each rule is a
heading that states it; its **Gate** names the tests that hold it, by module and name — in this
crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## Faces deleted are a gap their neighbours close

**Gate:** `defeature::a_convex_rounds_gap_is_taken_in`,
`defeature::a_concave_rounds_gap_is_given_up`, `defeature::a_hole_and_a_boss_close_over`,
`defeature::a_face_nothing_closes_over_is_refused`, `defeature::a_cones_foot_round_closes_to_its_apex`,
`defeature::a_shaft_is_not_given_up_with_its_domes`,
`defeature::a_solid_whose_sides_are_not_told_apart_is_refused`,
`defeature::a_crown_is_given_up_and_no_more_though_an_edge_is_loose`.

**Faces deleted are a gap their neighbours close** (`brep::defeature::deleted`; brep-bench's `edit/`
delete cases).  The faces sharing an edge with a deleted face are each run on as a sheet of its own
surface, over its face and past it as far as the solid reaches and half as far again (a plane over
the reach's extent, a cylinder or a cone over a whole turn and the reach along its axis — a cone
stopped short of its apex by a twentieth of the solid unless a face reaches nearer, and run to its
apex where a face ends in it, the sheet closed there in a degenerate edge as a sphere's is at a pole
(a parallel of no radius is no circle) — a sphere or a torus whole; any other surface refused by name), faces on one surface (`fillet::one_surface`, a
Boolean's rule) sharing one sheet.  The solid and the sheets part space into cells
(`boolean::arrangement`); a **gap** is a bounded cell bounded by a piece of a deleted face, a piece
of a sheet run on past its face, and nothing else but pieces of the faces round the deleted ones —
no face the solid keeps that is not round them.  The result is the solid's cells with every gap
turned over, so a gap outside it (a round on a convex edge, a hole, a flat) is taken in and one
inside it (a round in a concave corner, a boss) given up; nothing is classified by shape.  A deleted
face left between a cell kept and one not closes no gap, and is refused naming it (a box's top: its
sides run on and never meet). **Every face not asked for is still there, or the edit is refused**: a
face kept that would go whole is named (a shaft through a flange, its domed ends deleted, is bounded
by its side and the domes alone, and was given up from inside the flange) — a face laid in pieces,
faces on one surface each beside the next, being there while one of them is (the flats a round's
piece brought beside the caps it was joined to: `defeature::a_rounds_own_flats_go_with_it`) — and so is a face whose
two sides the arrangement does not tell apart, inside and out — else the selection is another solid,
valid, and nothing says so. Each sheet's pieces are read as pieces of its first face, and the
faces on its exact surface as one (`boolean::selection_by`, the complex left as it was), so the
selection's healing joins a face to its run-on piece (a top over a round's corner, a side over a
notch's mouth, a cone over a groove) and the result has the faces it had before the feature; where a
hole's rim and the disc closing it are each a loop of that one edge, both go (`heal`).
**A straight edge that ran up to a deleted face and runs on past it is one edge**
(`defeature::straightened`): its old piece and the piece where its two faces run on meet are one
line read twice, put on one line and joined (`boolean::rejoined`), so a box's corner cut, deleted,
is a box of twelve edges and eight corners, each corner of three
(`defeature::a_corners_cut_deleted_leaves_whole_edges`), and so is one with a side drafted out
(`brep_draft::a_boxs_four_sides_drafted_in_and_out`).
`tests/defeature.rs` (a convex round and a concave one, a hole, a boss, a ball's flat, an L-block's
step, a notch parting a side, a whole cone's foot round, a box's top refused) is the gate, and brep-bench's 47 delete cases its
corpus.

## Rounds taken out are a hole the faces round them close, and nothing is met with the rounds

**Gate:** `taken_out::a_boxs_rounds_come_out`,
`taken_out::a_concave_round_and_a_boss_foots_come_out`,
`taken_out::a_round_between_two_pipes_comes_out`, `taken_out::a_nets_round_comes_out`,
`taken_out::what_does_not_close_is_refused`,
`taken_out::a_round_with_something_standing_over_it_is_refused`,
`taken_out::a_recipes_body_takes_its_rounds_out_of_its_written_terms`,
`taken_out::a_swept_splines_own_curve_is_run_on`,
`taken_out::a_face_not_run_on_keeps_its_surface`.

A round is tangent to the faces it lies between, so an arrangement (`defeature::deleted`) meets each
of those, run on, with the round along a touch, which no meeting reads well. `taken_out::taken_out`
leaves the faces taken out **out**: the hole is a ring of **sides**, one for each face round it, and
between two of them a **spoke**, the edge that ran up to the hole, runs on along its two faces'
meeting. A side closes where its two spokes meet, and one spoke, its neighbours' meeting, goes on
from there, until two sides are left. The nearest closing goes first; a spoke that came to another
face sooner does not close; a spoke is met going through a face before one touching it. Two faces
tangent along their edge are followed where their normals stand level, their points saying nothing of
where they touch. A hole that is a band is cut across, and a net round it is run on tangentially
past its edges (`Net::run_past`; a rational one by its homogeneous poles). A spline swept along a
line has its own curve run on so (`BSpline::run_on`), its face ending within its surface: read past
its curve's end, points well inside the solid were read out of it. A face that stands within the
surface it had keeps that one, so a face on another surface was run on.

A recipe's body takes rounds out of itself (`recipe::Body::taken_out`): each named by a point well
inside it, found in the body its written terms make, and taken out of that before what reads its
faces is applied.

**It gives the solid asked for or refuses by name**: beside `Brep::check`, refused are a face's
boundary that crosses itself (`sound`), a face left no area, faces run on that are the
rounds again (a neighbour that is the same round covers the hole and changes nothing), and new faces
standing partly in the solid and partly out of it by more than a fiftieth of the deeper.

**Not closed**: a neighbour that is itself a round kept as a net (a file's), run on as a net, leaves
the wall it was tangent to within a hundredth of the hole, and there is no meeting to follow. Take
its whole chain out together, or it is refused ("meet too nearly flat", "do not close"). A spline
turned about an axis is not run on, and a round beside its end is refused.

## Faces drafted are the wedges they sweep

**Gate:** `brep_draft::a_boxs_side_drafted`,
`brep_draft::sides_drafted_until_they_close_over_the_top`,
`brep_draft::a_cylinder_parted_both_ways`, `brep_draft::a_face_square_to_the_pull_is_refused`,
`profile_offsets::an_extruded_ellipses_wall_is_drafted`.

**Faces drafted are the wedges they sweep** (`brep::draft::drafted`; brep-bench's `draft/` cases). 
A `Draft` is a pull, a point of the neutral plane square to it and an angle; a drafted face keeps
the curve where it crosses that plane and leans there from the pull by the angle, its outward normal
turned toward the pull (`draft::leaned`): a plane about its neutral line, a cylinder about an axis
along the pull into the cone through its neutral circle, and the wall of a curve closing with no
corner along the pull (an ellipse, a spline round on itself; #1030) into that curve's draft
([geometry.md](geometry.md), `drafts::Draft::leaned`), each section its parallel, made past the
face as far as the sheets reach or, short of that, as its sections turn back nowhere, and refused
where one within the face would; any other surface, a face square to the
pull and an angle of a right angle or more are refused by name.  Faces on one surface are drafted as
one.  The solid, each drafted surface and each face round a drafted one run on
(`defeature::run_on`/`sheet`, as faces deleted are) part space into cells; a drafted face's
**wedge** is the cells reached from its pieces — a piece outside its drafted surface moving the cell
behind it, one inside the cell in front — across pieces that lie in the wedge (on the material side
of its surface and outside its drafted one, or the reverse, read at a point inside the piece) and
bound nothing of its sides: no face of the solid, none of its own drafted surfaces, and neither a
face round it run on nor the drafted surface of one.  The result is the solid less every wedge into
it and with every wedge out of it, so sides drafted until they close over a top meet in a ridge with
nothing classified by shape (the cells past the ridge lie in both sides' wedges); a wedge reaching
the unbounded cell, or a drafted face left between a cell kept and one not, is refused naming the
face.  **Parted** (`Draft::parted`), each face has a drafted surface each side of the neutral plane,
the far side's pulled back, and each wedge is read on its own side.  Pieces of a drafted surface are
one face, and faces run on are healed into their sheets' pieces as faces deleted are
(`defeature::selected`, the stages both share: `surface_classes`, `reach`, `run_on_sheets`,
`hosts`).  Each piece's wedge is read at the point the arrangement placed it by (`Complex::inner`). 
`tests/brep_draft.rs` holds brep-bench's 15 draft cases to their closed forms (a box's side; four
sides in, out and about the middle; a boss, a hole and a pocket; a cross-drilled box; an L; rounds
become cones, out and in; sides closing over the top of a box, an L and a T; a parted cylinder) and
is the gate.

## Offsets are the union of the pieces their points are nearest

**Gate:** `brep_offset::a_box_grown_is_steiners_volume_and_sharp_its_moved_faces_box`,
`brep_offset::a_tetrahedron_grown_rounds_its_oblique_edges_and_corners`,
`brep_offset::an_l_grown_rounds_its_convex_edges_and_shrunk_its_concave_one`,
`brep_offset::a_cone_grown_caps_its_apex_with_a_ball`.

**Offsets are the union of the pieces their points are nearest** (`brep::offset`; brep-bench's
offset, shell and thicken cases).  A point outside a solid within `d` of it is nearest a point
inside a face, on an edge or at a vertex, so the solid grown by `d` (`offset::grown`) is the solid
with each face's **normal sweep** (`normal_sweep`: every `q + s n(q)`, `s` over `[0, d]`), the tube
of radius `d` about each crease the faces part at, and the ball about each corner nearest which some
point is — a corner where two or more such creases meet and none turns the other way, or a corner of
no crease whose faces' normals differ there (a cone's apex; `smooth_at` reads each face just inside
it, so a sphere's pole is smooth) — every piece within `d` of the solid and every such point in a
piece, united by the Booleans.

## A face no prism or band of revolution takes is carried between its moved copies where its parameters are kept

**Gate:** `brep_offset::a_spline_sheet_is_thickened_on_its_exact_offset`,
`brep_offset::a_cone_cut_aslant_grown_is_steiners`,
`brep_offset::a_torus_cut_aslant_grown_is_steiners`; in the solver's suite
`brep_offset::a_sheet_curved_both_ways_is_thickened_to_steiners_volume`.

**A face no prism or band of revolution takes is carried between its moved copies wherever its
surface moved along its normal keeps its parameters** (`offset::carried_sweep`):
`Surface::normal_moved` is the surface whose point at `(u, v)` is `S(u, v) + h N(u, v)` — a plane
moved, a cylinder's, a sphere's or a torus's radius grown, a cone stood `h sin α` back along its
axis with its radius there grown by `h cos α` (its radius at the origin less than nothing where the
origin falls past the moved apex; STEP places it at its apex, `step::cone_written`), a sheet's
offset (`Surface::Offset`, `S + h N` read exactly over the sheet's own parameters, though it has no
closed form), a spline or an ellipse swept along a line or turned about an axis its profile's
parallel swept or turned (below), a drafted curve's side the draft it is (#1030,
[geometry.md](geometry.md); its sections, rulings and leaning cuts moved exact, `drafts::Moved`) —
and `Surface::offset` makes no such promise (a cone's keeps its
frame and shifts `v`; an ellipse swept along a line is read over its rational spline's parameter).  So the face moved to `h` is the face on that
surface with its own pcurves (`offset::moved_face`), each edge the edge's curve carried along the
normal at its foot with its parameter kept (`parallel::Parallel`, a `Curve::Defined`: `q + (P − B)`
at the foot, so it stands exactly `h` off `q`; its rate by Weingarten's partials; its foot and the
foot's rate the face's pcurve's where that is a line or a curve of the parameters, `parallel::Foot`,
searched for only under an inverted pcurve; written to STEP as the cubic through it), and the wall
an edge sweeps the `Blend` of the edge and its image at one parameter — the normals along the edge,
exactly (a plane where they lie in one).  **On a plane, a cylinder or a sphere the move is one
affine map of space**, linear in `h` (a step, a stretch square to the axis, a scaling about the
centre), so there the face moved is its image instead, its edges' images of the kernel's own kinds
(an ellipse's an ellipse), which the closed forms of the meetings and a file's exact curves take —
and the wall stands on the face's neighbouring plane along the edge and along each ruling where its
far image crosses that plane, and **a plane meets a ruled sheet one of whose rails lies in it
exactly in that rail and those rulings** (`ssi::rail_in_plane`: `(1 − v) α(u) + v β(u)`, the rail's
height `α` nothing all along, is `v β(u)`; traced, the rail's ends missed its vertices by 4e-6 and
the plane's pieces did not close).  The move stretches area by `(1 − h κ₁)(1 − h κ₂)`, a quadratic
in `h` read exactly from the moved surface's partials at three distances, and where its least over
the sweep reaches nothing on a grid of each knot span of the face's box of parameters (and of each
stretch between where a torus's curvature across its tube turns, its equators; a cone's runs one way
along each generator) the sweep folds and is refused (`offset::unfolded`, every carried face) — a
spline's or an ellipse's sweep along a line, and a draft, by a bound over the whole curve instead of
a grid (`drafts::turned_back`, [geometry.md](geometry.md)); a
cone's face reaching its apex, where it has no normal, is refused; a sweep that runs into itself
across the face, a fold no point's own curvature shows, is not detected.  Gates:
`brep_offset::a_spline_sheet_is_thickened_on_its_exact_offset` (brep-bench's parabolic trough, its
closed forms to 1e-9, and refused past its vertex's radius of curvature),
`a_sheet_curved_both_ways_is_thickened_to_steiners_volume` (a paraboloid sheet, its ruled walls
blends, against Steiner's `∫ (t − t² (κ₁ + κ₂)/2 + t³ κ₁κ₂/3) dA` by Gauss's rule),
`a_cone_cut_aslant_grown_is_steiners` (a frustum cut aslant, a convex body's Steiner formula),
`a_torus_cut_aslant_shrunk_and_its_face_thickened` (a ring two spiric curves bound, shrunk the ring
of the tube shrunk under the plane moved in, and its torus lifted out and thickened either way, `∫∫
∫ (1 + h/r)(1 + h cos v/ρ) dh dA`, each over its meridians in closed form),
`a_torus_cut_aslant_grown_is_steiners` (the ring grown, its tube formula `V + S d + M d²` — its
Euler characteristic nought — and its area `S + 2 M d`: the ball's tubes along its traced creases,
refused by `offset::swept_tube` while a trace's pace stepped at each of its points, built since it
runs on smoothly through them, #1034), `a_spline_extrusion_cut_aslant_is_thickened` (the trough's
profile swept and cut aslant, its side lifted out and thickened, `∫ (t − t² κ/2) dA` by Gauss's
rule, and refused past its vertex's curvature), `a_cone_placed_at_its_apex_is_thickened_inward`
(onto a cone whose radius at its origin is less than nothing), and the same solids among
`step_roundtrip::the_sample_reads_back`'s.

## An extrusion's face is the rectangle its line sweeps along its normal, carried along its curve

**Gate:** `brep_offset::an_elliptic_cylinder_grown_and_shrunk`,
`profile_offsets::a_bend_between_any_two_samples_is_found`.

**An extrusion's face is the rectangle its line sweeps along its normal, carried along its curve**
(`offset::extruded_sweep`): the normal of `c(u) + v z` stands square to `z` and alike all along each
line, so the face's sweep is the face family of four lines in the plane of `z` and `n(u)` as `u`
runs, closed on itself round a closed curve (`family::ring`, a loop of any walls, its walls on a
plane put on it) — the offset of an ellipse or a spline, which has no closed form, its moved face
exactly `c(u) + s n(u)` swept along `z`; as a distance set's piece the rectangle reaches back past
the face a quarter of the distance (or less, clear of the fold), every point of it within `d` of the
solid, so no Boolean meets the face along its own surface; a sweep in its own right is refused where
it would fold, past the curve's least radius of curvature, and so is one no sample shows folding but
a bound over the whole curve finds to (`drafts::turned_back`)
(`brep_offset::an_elliptic_cylinder_grown_and_shrunk`); a distance set's piece is trimmed there
(below).

## Where an extrusion's sweep folds, a distance set's piece is the sweeps either side and the fan between

**Gate:** `brep_offset::an_elliptic_cylinder_shrunk_past_its_curvature_is_trimmed_where_its_offset_crosses_itself`.

**Where an extrusion's sweep folds, a distance set's piece is the rectangles swept either side of the
fold and the prism of a fan between** (`offset::trimmed`, `offset::fan`; brep-bench's
offset/elliptic-cylinder-shrunk-past-its-curvature).  Past the curve's radius of curvature the
rectangle's far side, the curve's offset, runs out to a cusp, back across itself and out to another in
a swallowtail; but a point within `d` of the face stands off its nearest point along the normal by no
more than the radius of curvature there, so the piece is the points nearest the face, not the sweep.
Each **fold** is a stretch of the curve where the far side's area is stretched by less than a quarter,
padded to where it is more; the rectangles are swept over the stretches between, their ends square to
the curve at the folds' ends, and their far sides run on into each fold until they cross — the union
trims the offset where it crosses itself, a sharp edge up an ellipse's long axis, nothing classified by
shape.  The fold is covered by the prism of a **fan**: its apex a quarter of the way on from where the
normals at the fold's ends cross toward `d` (refused unless they cross within `d` of both ends, and
unless the apex lies in both sweeps beside, on a normal of each short of `d`), its polygon standing off
the curve on its near side twice the near span, an eighth of the fold past each end.  Two things are
checked, each refused by name: **every point of the fan is within `d` of the face** (each triangle of
apex and polygon side within the greater of its corners' distances from one point of the curve, so
within `d` where the apex is and the polygon's side and chord are), and **every point nearest the
fold within `d` of it lies in the fan** (a grid of the fold and of the depths up to `d` or its radius
of curvature, the point's distance from the curve refined about each sampled least).  The curve lies
square to its sweep, the fan's prism standing on its plane; a fold reaching an end of a face that does
not close round its curve is refused.  An ellipse 5 × 3 by 10 shrunk by 2.5 (`b²/a` = 1.8), exact and
as a rational spline, is held to its section's offset over `t* ≤ |t| ≤ π − t*` by Simpson's rule,
volume and area to 1e-9 (`brep_offset::an_elliptic_cylinder_shrunk_past_its_curvature_is_trimmed_where_its_offset_crosses_itself`).

## A spline face that lies on a sphere is put on it

**Gate:** `brep_offset::a_spline_ball_grown_is_a_ball`.

**A spline face that lies on a sphere is put on it** (`offset::on_spheres`, every offset's first
step): the sphere's equation on a span of a net of degrees `du`, `dv` is a polynomial of degrees `2
du`, `2 dv`, so vanishing on a grid of `(2 du + 1) × (2 dv + 1)` points of every span it vanishes on
the sheet (`sphere_of`); the face keeps its edges, its pcurves read again on the sphere, its axis
through a pole the net collapses to, and is held to its area (`recharted`) — a ball is the set, not
the net that drew it (`a_spline_ball_grown_is_a_ball`).

## A face on an affine image is put on the image's exact net

**Gate:** `brep_offset::an_ellipsoid_is_grown_shrunk_and_hollowed_on_its_exact_offset`.

**A face on an affine image is put on the image's exact net** (`fit::on_nets`, before the
spheres): an image's offset has no closed form and keeps no parameters of its own, but the net a
file writes it as (`step::face_net`, a ball stretched one turn of a rational circle by a rational
meridian) is a sheet, whose offset is read exactly over its own parameters (`Surface::Offset`, its
poles the net's collapsed rows); the face keeps its edges, each use inverted onto the net between
its ends' parameters carried there by `OnNet::uv` (exact, so a seam's two uses keep their sides of a
net closed round, which an inversion cannot tell apart), and is held to its area (`on_net`); an edge
only it uses, each use a line along `v` at an end of the net's `u` (a ball's seam, pole to pole), is
laid on the net's own row there (`Net::row`, reversed where it runs against `v`), its parameter the
net's, so its pcurves are lines again and the seam carried along the normal has its foot
(`parallel::Foot`) — an inverted pcurve gives none, and the carried seam was enclosed only within
`|d|` of itself; a net only fitted to its face is left as it is.  So an ellipsoid is grown, shrunk
and hollowed to Steiner's polynomials, alone and as a box's cavity
(`brep_offset::an_ellipsoid_is_grown_shrunk_and_hollowed_on_its_exact_offset`, brep-bench's
spheroids).

## A face family's wall over a line, a whole spline or an arc is put on its own net, where a ball rolls and beside a sheet

**Gate:** `family_rounds::a_family_rounded_on_its_walls_is_its_nets_rounded`, and in the solver's
suite `family_rounds::a_familys_walls_are_rounded_by_their_edges_names` and
`turbine_blade::the_airfoils_foot_is_a_balls_rolled_round_it`.

**A face family's wall over a line, a whole spline or an arc is put on its own net** (`fit::on_nets`,
`fit::family_own_net`), as a face on an affine image is: the wall keeps no offset of its own read,
but it is its own net exactly (`family::own_net`, the net STEP writes it on, fit 0), so its face
keeps its edges, each use inverted onto the net and the face held to its area, and a ball rolls on
the net's exact offset.  Every entry that rolls a ball (`fillet::roll`, `roll_across`,
`roll_beside`, `flat_along`, `smooth::rolls_on`, `rounded`) reads the solid so; and a Boolean puts
an operand's family walls on their nets wherever the other operand has a B-spline face
(`fit::beside_sheets`), so the round's piece, rolled on the net, and the wall it rounds are one
surface (`ssi::same_within`) and every edge of one on the other is along it by its class.  A boat
lofted as a family — two sides over cubic rails through four waterlines, a transom between their
corners — rounded at its stem and a corner of its transom is the same boat sewn from the B-spline
sheets over those nets and rounded so, to 1e-9; before, the ball was refused as having no offset
read on the family, and then its piece as touching the family along no face of either.
**A wall over an arc** is the unit circle's rational arc by the wall's centre and radius vectors,
each a polynomial along the family (`family::round_net`): one net over one angle, no less than the
arc's sweep at any station.  Where the sweep runs with the family the wall is a part of that net and
its edge a curve on it, its parameters carried there by the angle they stand at
(`family::round_angle`, `nurbs::arc_parameter`).  A wall closed on itself (a loft of whole circles)
is one net the last row of whose poles is its first, bit for bit, so that it closes
(`Net::closes_u`) and a ball goes round it ([rounds.md](rounds.md), a sheet that closes on itself).
A wall whose sweep turns from one way to the other is left as it is, and a ball on it refused by
name.

## A crease along a curve no closed form carries a tube along is the ball carried along it

**Gate:** `brep_offset::a_cylinder_cut_aslant_grown_is_steiners`,
`brep_offset::a_ball_cut_aslant_grown_is_steiners`.

**A crease along a curve no closed form carries a tube along is the ball carried along it**
(`offset::swept_tube`, `canal::tube`), its ends flat; a closed one's is a ring with no end
(`canal::ring`, `family::ring`), so each face's moved copy of it lies along the ring's wall
whole; refused by the tube's rows where the curve turns tighter than the distance, or where it
closes at a corner (`brep_offset::a_cylinder_cut_aslant_grown_is_steiners`,
`a_ball_cut_aslant_grown_is_steiners`).

## A straight crease's tube is seamed into the material, along the faces' normals' sum turned inward

**Gate:** `brep_offset::a_drafted_box_grown_is_steiners`.

**A straight crease's tube is seamed into the material**, along the faces' normals' sum turned
inward (`offset::tube`'s `seam`), not where `Frame::about` happens to lay its x axis: each face
moved along its normal is tangent to the tube along a line, and a seam within tolerance of that line
left the face and the tube meeting along no edge — a box drafted 2°, 350 × 420 × 100, grown by 1 was
refused as "a piece of a cylinder touches `near` … along no face of either", its seam 1.2e-3 rad off
the face (#1065, CTC-02's cavity opening; `brep_offset::a_drafted_box_grown_is_steiners`, both
distances to Steiner's polytope formula).

## Where a crease's tube cannot be built, it is joined by the sector its faces' normals span

**Gate:** `brep_offset::a_cylinder_cut_aslant_grown_is_steiners`.

**Where the tube cannot be built, the crease is joined by the sector of it its faces' normals span**
(`offset::sectors`): every point nearest the crease stands in it, and it lies on the faces' outward
side, where the curve's centre of curvature is not, so it does not fold where the tube would (a
cylinder cut at 45° grown by 4, its ellipse turning on 2.12).  It is the face family of the arc of
the ball's disc between the two normals and its two radii, widened past each normal into the face's
own sweep by an eighth of a turn and its apex stood back into the solid by a quarter of `d` (or
less, clear of the fold) — the hull of an arc of the disc and a point of it lies within `d` of the
crease — so it holds the crease inside it and meets its neighbours across, as the tube does, not
face to face; a closed crease's is a ring with no end (`family::ring`), so each moved face's copy of
the crease lies along its arc's wall whole; a sheet's, exact between its normals, along any curve.

## Shrunk is the dual: the solid less the inward sweeps and its concave creases' tubes and corners' balls

**Gate:** `brep_offset::an_l_grown_rounds_its_convex_edges_and_shrunk_its_concave_one`,
`brep_offset::a_torus_grown_past_its_hole_is_an_apple_and_shrunk_a_thinner_torus`.

Shrunk (`offset::shrunk`) is the dual, the solid less the inward sweeps and the tubes and balls of
its concave creases and corners.

## A sheet's face within a solid is swept as a slab run on past its edges

**Gate:** `brep_offset::a_solid_of_sheets_is_shrunk_and_hollowed`,
`brep_offset::a_sheets_slab_ends_at_an_open_face_it_leans_in_over`.

**A solid walled by spline sheets that meet along sharp edges is shrunk by the slabs of its walls**
(`offset::slabs`; a hull's flanks and transom, drawn in by its shell). A face's own sweep starts on
the face and its walls stand on the face's edges, where its neighbours' stand too: contacts along a
curve of each that no Boolean settles. So where every edge of such a face is convex and the face is
the whole of a box of its parameters, its sheet is run on past each side along its rate there far
enough that its moved copy has left the solid, and swept from a quarter of `d` outside the face
(`PROUD`) to `d` within it. That takes nothing the shrinking keeps: the sheet run on lies outside the
solid, so the normal from a point of it to a point of the solid crosses the boundary on its way, and
the point is within `d` of the boundary. A plane beside such a face is swept as the slab of a
rectangle past the whole solid, where the solid lies all to one side of it. A sheet whose edge turns
too slowly for a slab to leave by, or that comes back into the solid run on, is swept as any other
face is. A hollow open at a face is cut by the same slabs, but a wall that leans in over the opening
(`leans_over`) ends its slab along that edge, square to itself, and the tube about the edge keeps
the rest (`offset::rims`): run on, it took points nearer the open face than any wall. The gates
check a frustum walled by planes against the same walled by sheets, open at its head; and a lens of
two parabolic walls, shrunk and hollowed through its cap, against its section integrated between the
walls' parallel curves, to 1e-9.

## A wall other walls break is swept as the band it was cut from

**Gate:** `shell_torture::equal_bores_crossing_at_a_point_are_shelled_to_their_closed_forms`,
`shell_torture::bores_that_break_one_another_are_shelled_by_their_distances`,
`shell_torture::pipes_joined_are_shelled_sharp_by_their_walls_extended`.

**A cylinder's or a cone's wall that other walls break is swept inward as the whole band it was cut
from** (`offset::tubes`), its broken faces as one. A broken face's own sweep stands walls along the
curves the walls cross in, which the other face's sweep stands on too, and where equal bores'
crossings meet, those walls touch at a point with one normal: no Boolean settles that. What the band
holds besides its faces must be one of two things, read by cells of it halved until each is settled:

- **outside the solid**, as a bore's wall is missing where another bore crosses it. It takes nothing
  the shrinking keeps, by the slabs' argument: the normal from a missing point to a point of the
  solid crosses the boundary on its way. With faces left open, no missing point may be within `d` of
  one;
- **within another wall it is joined to sharp** (`Join::Sharp`), as a pipe's side is missing where a
  branch leaves it: both cylinders with the material inside, meeting in a concave edge. The moved
  walls are extended until they meet by cutting from the band the other's inside, moved in by `d`,
  and the edge needs no join of its own. Both walls are swept so or neither is; and a third pipe
  that runs there meeting neither's edge has the band refused, its inside being the cavity's too.

A wall whose missing part is neither (a branch joined round, a cone joined sharp) is swept as any
other face is, or refused. The gates check a cube bored two and three ways by equal crossing bores
against closed forms, open and hollowed into eight; bores broken off centre, down to a sliver, and
touching from within, by the distances to their axes; and a cross and a tee of pipes against closed
forms, and those, an equal tee, six equal ends and a leaning tee against the pipes moved in.

## A round swept past its radius stops at its centre

**Gate:** `brep_offset::rounds_offset_past_their_radius_in_one_step`,
`brep_offset::a_rounded_blocks_corners_are_swept_past_their_centres`.

**A round swept past its radius stops at its centre**: past the centre of its section's circle (a
torus's tube, a sphere's) the moved face turns inside out, and a point there is no nearer the face
than the focal distance allows a nearest point to be, so a distance set's piece
(`Reach::cut_at_axis`) is cut there and the far side's faces own what lies beyond — a concave fillet
grown past its radius, a convex round shrunk past it, in one step
(`brep_offset::rounds_offset_past_their_radius_in_one_step`); a sweep in its own right (a sheet
thickened) past it is still refused.  A crease's tube as wide as its circle is a horn torus, its
section's arc closed on the axis as a sphere's meridian is (a plate grown by its hole's radius).

**A ball's patch between arcs of great circles is swept to its centre as the cone over it**
(`offset::coned_sweep`): a corner where three rounds meet is bounded by their end circles, whose
planes pass through the ball's centre, not by its sphere's own parameter lines, so its piece is the
patch and a plane's sector from each arc down to the centre
(`brep_offset::a_rounded_blocks_corners_are_swept_past_their_centres`: a block rounded all over,
shrunk past its rounds, and a hollow so rounded, grown). A patch that would keep a ball narrower than
`CLOSED` tolerances is swept to the centre, as any feature that narrow is closed; short of that the
patch moved is a sphere of what radius is left, however little, since a sphere folds at its centre
and nowhere before it. A patch bounded by any other circle is refused past the centre: its wall
there would be a cone standing on its apex.

## The tubes about curved creases are united first, then the sweeps, then the straight creases' tubes and the corners' balls

**Gate:** `bored_block_grown::a_bore_grown_level_with_its_top_is_measured_either_side`.

**The tubes about curved creases are united first, then the sweeps, then the straight creases'
tubes and the corners' balls** (`offset::grown`; brep-bench's offset/blind-bored-block-grown): a
curved crease's tube holds the whole of its edge's neighbourhood, so a sweep's end that stops all
but at the edge ends inside the tube, clear of every face. A bore's floor grown to a hair under the
top (the depth the growth to a part in 10⁷) puts the floor's moved plane a micrometre below where
the bore's wall meets its rim's torus: united first, the floor's and the wall's sweeps left a strip
of cylinder lying within the tolerance of the torus all across, which no Boolean can tell in or out
("edge 12 … faces … coincide along it", "a piece of a cylinder touches a torus … along no face of
either"). The straight creases' tubes stay after the sweeps: a slab's cylinders united with each
other first meet along seams a hair apart that the sweeps alone would have covered, and a box
0.05 thick grown by 4 was refused so. The order changes nothing exact: every piece is one of the
union's.

## A face's sweep lying within CLOSED tolerances of one of its own edges' tubes is left out

**Gate:** `bored_block_grown::a_bore_small_or_shallow_beside_its_growth_is_measured`.

**A face's sweep lying within `CLOSED` tolerances of one of its own edges' tubes is left out**
(`offset::in_a_tube`, round joins grown): where every point of a face lies within `ρ` of one of its
own edges that is tubed, the step from the point to the edge square to the face's normal, its sweep
lies within `√(d² + ρ²) − d < ρ²/2d` of the tube, so within `CLOSED` tolerances where
`ρ² ≤ 2d · CLOSED · tol`. It adds nothing the tube does not, and nothing a Boolean could tell
from it: a bore 2.7e-4 deep grown by 2 has a wall whose sweep, a band of the cylinder `r − d`,
lies within the tolerance of its rim's torus all across, and united with the torus it was refused
("a piece of a torus touches a cylinder … along no face of either"). Read for a plane and a
straight edge (the distance to a segment is convex, so the face's greatest is on its boundary) and
for a cylinder and a whole circle on it (the distance along the axis, linear over the face's
domain); any other face is kept.

## A feature an offset would build narrower than CLOSED tolerances is closed

**Gate:** `bored_block_grown::a_bore_grown_by_about_its_radius_is_measured_either_side_of_the_horn`,
`brep_offset::a_rounded_blocks_corners_are_swept_past_their_centres`.

**A feature an offset would build narrower than `CLOSED` tolerances is closed**
(`offset::CLOSED`, twice the `ON_CURVE` reach within which the Booleans take a point to be on a
curve): a hole that narrow is one whose two sides they cannot tell apart, and what is closed is
smaller than anything they would read apart, its measures under a part in 10⁷ of the solid's. So
**a tube all but as wide as its circle, its eye narrower than that, is a horn torus**
(`offset::tube`: its circle drawn in to the tube's radius, so the torus closes on the axis
exactly). A bore's rim grown by its radius to a part in 10⁹ left a ring torus with an eye a
tolerance and a half across: written to a file as the ring torus it is, its minor radius under its
major by 7e-11, a reader took it for a spindle and measured the solid 1e-3 off; built, the
Booleans refused the cylinder of that radius down the bore ("a torus's pieces end nowhere"). A
tube a hair wider than its circle keeps it: a spindle's lemon is no hair, its points on the axis
the square root of the excess apart, and its circle drawn out would lift the ring where it touches
a face moved off the circle's other face — a rim's torus touching the top's sweep at the bore's
edge — into the middle of that face. And **a straight meridian's section with a corner within that
of the axis has the corner on it** (`offset::revolved_sweep`): a bore's wall swept by its radius
to a part in 10⁸ left a shaft about the axis a tolerance wide, or a section a hair past it ("a
revolution's profile crosses its axis").

**An offset all but as deep as a round is as deep as it** (`offset::at_a_round`): a solid shrunk or
hollowed, or a hollow grown, by the radius of a round to within that of it is offset by the radius
itself, every face alike. The round's piece stops at its axis, and the faces it runs on into, moved
a hair less or more, would stand a step off it that the Booleans refuse ("a plane's pieces do not
close"): a block rounded to 1.5 and shrunk by 1.5 ± 1e-7. A bore, which runs on into no face, keeps
its distance (`brep_offset::a_rounded_blocks_corners_are_swept_past_their_centres`).


## Nothing is classified by shape: where moved faces meet, the union decides

**Gate:** `brep_offset::a_groove_grown_shut_and_a_flange_shrunk_away`,
`brep_offset::a_torus_grown_past_its_hole_is_an_apple_and_shrunk_a_thinner_torus`.

Nothing is classified by shape: where moved faces meet (a groove grown shut, a flange shrunk away, a
torus grown past its hole into an apple) the union decides, as the definition does.

## Sharp joins are the faces moved and extended until they meet, between planes only

**Gate:** `brep_offset::a_box_grown_is_steiners_volume_and_sharp_its_moved_faces_box`,
`brep_offset::a_box_shelled_open_at_its_top_inward_outward_and_sharp`.

**Sharp joins** (`Join::Sharp`) are the other set an offset is asked for, its faces moved and
extended until they meet: along a line between two planes the prism of the kite between the edge,
its moved copies and the line the moved planes meet in; at a corner of three planes the
parallelepiped the moved planes and the faces' own bound; anything else refused by name.

## A shell is the wall within t of the faces not left open, each piece that reaches an opening ended at its plane

**Gate:** `brep_offset::a_box_shelled_open_at_its_top_inward_outward_and_sharp`,
`brep_offset::an_l_shelled_outward_open_at_its_step_keeps_the_walls_past_its_plane`,
`brep_offset::a_shell_meeting_its_opening_aslant_is_cut_off_rounded_and_refused_sharp`,
`brep_offset::a_wall_runs_on_to_its_opening`,
`brep_offset::a_round_beside_an_opening_is_not_carried_round`,
`shell_torture::a_maze_shelled_sharp_through_walls_that_meet_flush_is_counted_by_cells`,
`shell_torture::a_maze_shelled_round_is_open_where_its_faces_are`,
`shell_torture::a_cube_bored_three_skew_ways_is_shelled_until_its_cavity_is_crumbs`.

**A shell** (`offset::shelled`) is the wall within `t` of the faces not left open — inside, the
solid in common with the pieces of those faces; outside, the pieces less the solid, **each piece
that reaches an opening ended at its plane, and no other** (`offset::ending`, `offset::ended`: the
pieces ended alike united and cut once, so the plane holds one face where it ends them, a box's rim
one ring; brep-bench's shell/l-block-open-at-its-step-outward-sharp, whose tall leg's walls, past
the step's plane, the whole plane once cut away: 904 for 1868).  A round's joins along an opening's
edges and at its corners are kept on the solid's side of its plane; a wall or a join meeting it
square ends in it and is left whole, so the riser of an L open at its step stands on the opening's
edge and its floor runs on past the plane; one lying in the plane is the opening's neighbour's, and
left whole too.  A rounded wall meeting the plane aslant is kept on the side it stands on, and what
it falls short of the plane is the opening's own round's to fill (its tube along the shared edge,
its ball at the shared corner), or it is refused; a sharp wall aslant, whose moved face would have
to be carried on to the plane, is refused, as is a wall aslant across it, never cut where it should
not be.  Inside, a moved wall runs on across a face left open until it meets it (a curved face's
sweep carried across that side of its box of parameters to the end of its surface's range,
`Reach::across`), which the solid then trims: in a ball's cap the cavity is the inner ball whether
the opening reaches it or not.  **A wall that turns runs on only to meet itself**
(`offset::open_sides`): a cylinder about its axis, or a torus round its tube, only where both sides
of its face border an opening (a tank's inner cylinder, whole under its open flat), and no turning
face where it leaves smoothly for the open one, turning back into the solid.  A round between an open
top and a kept side, carried round, stood a whole pipe in the cavity (a 10 × 8 × 6 block with every
edge rounded to 1.5, open at its top by 0.5: 260.02 for 311.43); it stops at its edge, and past
there the wall is its rim's.  Inside and rounded, **what lies past a kept wall's edge is the
wall's too** (`offset::rims`): where a kept face meets an open one at a convex edge whose outward
normals lean over each other (a wall leaning in over its opening, a boss's side standing on an open
top), or at one they run on smoothly across (a round's edge on an open top; not a cylinder's or a
cone's end, which runs straight on), the wall within `t` of that edge is the tube about it, and the ball at each end of such a tube
where no corner joined it, its poles along the vertex's normals' mean turned in — the open faces'
own sweeps never reaching there (brep-bench's shell/plinth-open-at-its-top, `3248 − 8/3 + 62π/3`).

## A hollow is the cavity a shell leaves, the solid less its inward wall, built once

**Gate:** `brep_offset::a_hollow_is_the_solid_less_its_wall`.

**A hollow** (`offset::hollow`) is the cavity a shell leaves, the solid less its inward wall, built
once rather than as the wall and cut again: with nothing open, the solid shrunk; with a wall as deep
as the solid, a B-rep with no faces.

## Every face an offset makes is named

**Gate:** `brep_offset::an_offsets_faces_are_named_for_the_faces_they_were_moved_from`,
`brep_offset::a_hollow_is_the_solid_less_its_wall`.

**Every face an offset makes is named**: a face's sweep for the face it is moved from (its name kept
whole), a join `""`, so a recipe's `offset` node (`Node::Offset`: `Offset::Grown { d }` or
`Offset::Hollow { t, open }`, the faces left open named by a point inside each,
`query::faces_through`, found by `query::face_points(b, faces)` on the faces asked for, meshing only
those, in the build that names them) names its faces as its `Names` says: every one alike
(`Names::Every`), or each for the face it comes from and its joins as `ByFace { joins }` says
(`brep_offset::an_offsets_faces_are_named_for_the_faces_they_were_moved_from`,
`brep_offset::a_hollow_is_the_solid_less_its_wall`).  The native host refuses the node by name.

## A sheet thickened is the union of its faces' sweeps, its creases joined by the wedge between the moved faces

**Gate:** `brep_offset::sheets_thickened`.

**A sheet** (`offset::sheet_of` lifts faces off a solid) **thickened** (`offset::thickened`) is the
union of its faces' sweeps over `[s0, s1]`, its creases joined only by the wedge of the tube between
the two moved faces and its corners by the ball's sector their normals span, its rims swept
straight.

## A band of spline extrusions is shrunk as its operands shrunk and met

**Gate:** `spline_bands::a_band_shrunk_is_its_operands_shrunk_and_met`, `spline_bands::a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met`.

**A band of spline extrusions shrunk is its operands shrunk and met** (#1154 item 6): erosion is
the meet of erosions, `shrunk(A ∩ B) = shrunk(A) ∩ shrunk(B)`, and the band — a sheer's section
swept along its length, met with a hull's plan swept up through it, interpolated (closing at a
corner) or periodic — is held to it to 1e-8 of its volume. Its moved edges are enclosed as a spline
extrusion's are (`parallel`'s `enclosed`): the profile's stretches whose enclosure reaches the
edge's shadow grown by its distance off the profile and its width, halved until no stretch reads
wider than that, each run of them enclosing the normal `(c' × z)/|c' × z|` along it, and the moved
point and its rate hulled over the runs; read over a quarter of the profile, or over a closed
profile's seam as one run, the enclosure spanned the whole turn and the search could settle
nothing. Opening the band (shrunk, then grown back) is not built yet: the interpolated plan's corner
leaves a concave crease whose round is swept to its own centre, and the periodic one's offset of a
net met by a moved edge near its seam is read too roughly to settle.

## A surface swept from a plane profile is moved by moving its profile

**Gate:** `profile_offsets::an_ellipse_extruded_and_cut_aslant_is_grown`,
`profile_offsets::a_spline_turned_and_cut_aslant_is_grown`,
`profile_offsets::a_spline_turned_is_grown_and_shrunk`,
`profile_offsets::a_turned_spline_is_hollowed_open_at_either_end`,
`profile_offsets::a_turned_spline_with_no_normal_on_its_axis_is_refused`,
`brep_offset::a_surface_moved_along_its_normal_keeps_its_parameters`.

**A surface swept from a plane profile is moved by moving its profile** (#1030,
`plane_parallel::PlaneParallel`): the normal of a curve swept along a line, or turned about an axis
in its plane, lies in the profile's plane, so the surface moved `d` along it is the profile's
parallel `C + d n`, `n = C' × w / |C'|`, swept or turned the same way, over the same parameters —
one rule whatever the profile (a spline, rational or not, an ellipse, or a parallel already, whose
distances add, back to the curve itself at nothing). The parallel is a curve defined by its own
form, exact, never fitted; its point and rate are enclosed from the profile's first and second
rates, held span by span (`plane_parallel::turning`), and an edge carried along such a surface's
normal from the profile's normal over the stretch its box can reach (`parallel::profile_normal`).
A turned face bounded by its parameter lines is the section between two such parallels and the
normals at their ends, turned; any other is carried between its moved copies. Refused: where the
face turns tighter than it is moved (`offset::unfolded`), and where its meridian comes to the axis
aslant, a point with no normal. A wall whose moved face stops short of an opening is not run on to
it: the rim's tube holds what is within the distance of the rim, as the distance set asks.

**A curve touching such a surface is read as a run** (`query::Profiled::run`): a rim's tube ends on
the wall's moved face at a tangent, a double root whose boxes were more than any search may read. A
run is one meeting: a crossing where the curve stands on opposite sides of the surface either side
of it, a touch where it does not (`query::settled`).

## A moved corner and edge step from the sheet where its offset is laid

**Gate:** `brep_offset::an_ellipsoid_cut_aslant_is_thickened`,
`brep_offset::a_foot_is_the_sheets_own_whatever_was_asked_before_it`,
`brep_offset::a_foot_on_a_sheets_continuation_is_kept_across_the_sheet`.

**A moved corner and edge step from the sheet where its offset is laid** (#1030, `parallel::ground`):
an offset `S + d N` is read past the sheet's domain on its continuation, so the step from the sheet
to it, `P(u, v) − B(u, v)`, reads the sheet there too, never held at its edge. An ellipsoid cut
aslant has its cut's highest point at the end of its net, its foot a conic farther on, and the edge
moved from it stood six units off its corner in a solid returned as good.

**A foot on a rational sheet is its own before its continuation's** (`geom::offset_jet`): the end
spans carried on are whole conics that come round again to the points the sheet holds, the normal
turned over past a pole, so a foot found past the domain gives way to the sheet's own where the two
are one point, whatever was asked before. Only there: a round carried on past its end may cross the
sheet elsewhere, whose foot is as near and another place, and the walk along the round keeps the
round's (3DBenchy's hull with its well's foot rounded 1.3 mm was refused by the other rule). The
sheet is searched for its own only where one of its spans' boxes holds the point the foot stands at:
no foot of the sheet is one point with it elsewhere (Benchy's rounds asked 290,000 such feet, half
its build, for the sheet's own where there was none).

**A sweep returned with no Boolean after it is held to `Brep::check`** (`offset::sound`): a Boolean
checks what it returns, so whatever `grown`, `shrunk`, `hollow`, `shelled` and a sheet of several
pieces build is checked already; a `normal_sweep`, and a sheet thickened as one piece, are checked
as they are returned, and refused where they fail.

## A face's sweep along its normal is exact, and a face it cannot carry is refused, never approximated

**Gate:** `brep_offset::a_box_grown_is_steiners_volume_and_sharp_its_moved_faces_box`,
`brep_offset::a_torus_grown_past_its_hole_is_an_apple_and_shrunk_a_thinner_torus`,
`brep_offset::sheets_thickened`,
`brep_offset::a_surface_moved_along_its_normal_keeps_its_parameters`.

**A sweep** is exact: a plane's the prism of its loops (an arc's frame turned to the profile's
normal); a cylinder's, cone's, sphere's or torus's bounded by its own parameter lines the section
between its meridian and its moved copies, turned through its span (a whole tube's the tube of the
far radius less the near one's, each cut at the axis); a turned curve's so bounded the section
between its meridian's parallels.  Past a surface's axis the section stands on
the far side of it: for a sweep in its own right that part mirrored and turned half a turn on is
added (a bend thickened past its radius); for an offset's piece it is cut away
(`Reach::cut_at_axis`), since a point there is nearer the surface on the axis's far side and not
this face's.  Any other face of those kinds is carried between its moved copies (above), and so is a
spline sheet's, that of a spline or an ellipse swept along a line or turned, and a drafted curve's
side (`profile_offsets::a_drafted_ellipse_is_thickened`, whole and cut aslant; `…_is_grown`,
`…_is_shrunk`); a surface whose offset over its own parameters is not read (any other curve swept or
turned, any other blend, a family's
wall, an image) is refused naming the face and a point on it — never
approximated.  A known limit of the Booleans, not a rule of offsets: a meeting through a sphere's
pole is read less exactly than one clear of it (a pole near a corner ball's kept boundary put a
grown tetrahedron 9e-7 off), so a corner's ball is built with its poles along the corner's mean
normal, clear of the circles the tubes end on; the deeper fix splits a meeting at a chart's
degenerate point.  `tests/brep_offset.rs` is the gate: a box, an L, a tetrahedron, a cone, tori past
their hole and shrunk, a groove filled and a flange taken away, boxes and caps shelled, an open box
and a bend thickened, an L shelled outward open at its step, sharp and round, a block open at its
sloping top, rounded, a cylinder cut at 45° grown past its ellipse's curvature, a cone cut aslant
grown, a torus cut aslant grown, shrunk and its face thickened, a spline extrusion cut aslant
thickened, rounds offset past their radius, an elliptic cylinder grown and shrunk, and a spline ball
grown, each to its closed form to 1e-9; sheets thickened past their curvature, an elliptic cylinder
shrunk past its curvature and that block shelled sharp refused.
