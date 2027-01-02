# Booleans

Part of [the kernel's contract](README.md): the arrangement of two solids into a cell complex and
the selection from it, flush faces, slivers, and a solid cut by a plane. Read it when you touch
`boolean`, `complex`, `flush`, `sliver`, `section`. Each rule is a heading that states it; its
**Gate** names the tests that hold it, by module and name — in this crate's `tests/` unless said to
be in the solver's suite, which is geomsolver's `rust/gcs-core/tests`. An issue number (#n) says
where a rule came from; what a case read before the rule held is in [history.md](history.md).

## A meeting's stretch is laid as edges each within reach of its chord on every periodic surface it lies on

**Gate:** `seam_returns::skew_cylinders_turned_about_the_seam`,
`seam_returns::skew_cylinders_united`, `seam_returns::plate_cross_drilled_through_its_holes`.

**A meeting's stretch is laid as edges each within reach of its chord on every periodic surface it
lies on** (`boolean::unstrayed`, `seam_returns::`): `Pcurve::Inverse` reads an edge on the branch
nearest the line between its ends' parameters, so a stretch whose walk strays more than three
eighths of a period from that line — a meeting leaving a cylinder's seam and coming back to it on
one side two hundred degrees round — is cut at its middle at a vertex of its own, until none does.
And an edge's walk over a face (`FaceCut::internal`) halves a step that turns a periodic parameter
by more than an eighth of its period: beside a pole that parameter turns as fast as the curve's
distance from the pole is small (a dimple's rim 9e-5 from the cutter's pole).

## An edge is a stretch two faces touch along only where it lies in both their surfaces

**Gate:** `rim_rounds::a_run_cut_off_by_the_cylinder_it_leaves_off_tangent_is_met_to_its_corner`; in
the solver's suite `rim_rounds::a_reflex_corner_off_tangent_rounds_its_rim`.

Clear is read only off the faces, so a refusal there no longer stands in for the faces' own meeting:
**an edge is a stretch two faces touch along only where it lies in both their surfaces**
(`boolean`'s stretches, each edge of one operand lying in the other's face held to this face's
surface too). A round's run cut off by the lobe cylinder it leaves 1e-3 rad off tangent (a plate's
rim past a reflex corner) has its wall's and end's upright edge on that cylinder, which its round
face reaches only at the foot, where the two cross at 1e-3 rad: read as theirs, the foot's seed was
dropped as a touch along it and the march, shallow there, ended 5 µm short of it on no edge, the
arrangement's shells kept and dropped on either side of the cylinder. Before #961 a near-contact
past the run's end, off the round face, was refused and the pair read from its ridges, which hid it;
now the foot is seeded, refused as shallow, and the pair read from its ridges for that.
`tests/rim_rounds.rs`'s `a_reflex_corner_off_tangent_rounds_its_rim` holds the plate rounded 1 and
2, mirrored, to its closed form (`std.rounds`' runs cut off by the faces they end on: the lobe's
disc run on past the corner and within reach of the side is taken by neither), and
`a_run_cut_off_by_the_cylinder_it_leaves_off_tangent_is_met_to_its_corner` the run cut off alone,
turned 1e-3 to 1e-2, rounded 1 to 3 and mirrored.

## A branch the ridges read as a crossing along a stretch two faces touch along is that touch

**Gate:** `touched_crossings::a_crossing_read_along_a_touch_is_the_touch` (slow).

Where a pair's trace is refused as shallow and its meeting read from its ridges (`meeting::marched`),
**a branch read as a crossing every point of which is `Touches::touching`** — shallow, within the
touch's spread of a stretch the two touch along, as a seed there is — **is that touch**, and is not
laid (`boolean`'s `traced_meeting_with`): from the stretch out to it the two stand within the
tolerance of each other. Laid, benchy's gunwale's inner rim, its canal read 1.8e-5 beside its
contact on the well's wall at a sine under 9e-5, took the vertex where the contact ends onto the
branch where that vertex's foot fell just inside the branch's end (read past it, it was not, and
the build stood or fell by that), and the span cut a sliver off the canal whose every point was on
the wall: refused as a piece touching it "along no face of either". The gate's slab lies along a
block's top at its end edge, a billionth under it to 1e-5 and crossing it again at a sine of 8e-3
two along: that crossing refused as shallow, the ridges read a crossing on the stretch, and the
union is whole and its closed form's to 1e-9. It holds the path, not the failure: its ridges put
the crossing on the stretch itself, where laid it is merged into the edge, so it stands without the
rule too; what failed is benchy with half its warm starts dropped (seed 12), whose geometry is not
the kernel's to hold. Its 150 s, with the rule or without, are the shallow crossing's own, a
slowness yet to be read.

## A spline wall is one surface however either operand writes it

**Gate:** `spline_walls::a_round_on_a_spline_wall_unites_with_a_solid_cut_by_that_wall`,
`spline_walls::a_wall_swept_to_two_lengths_is_one_wall`, `shallow_ends::a_spline_run_on_is_the_same_surface`.

**A spline wall is one surface however either operand writes it** (#1154, `ssi::same_within`): two
extrusions along one way are the same where their curves are, and two splines are the same curve
where one runs on past the other (`BSpline::run_on`), or where knots put into one, or its degree
raised, make them one (`refined_alike`: each segmented to the domain they share, raised to one
degree, given each other's interior knots, their poles compared); a sheet swept straight along the
extrusion's way, one span of degree 1 whose pole pairs step alike, is the extrusion of its first row
of poles (`swept_profile`) and so the same surface too. Every edge of one operand on such a face of
the other is then along it by its class, not searched for. A rail on a spline wall, its rim rounded
1 so its contact lies on the wall, united with a block under the wall, cut by the wall's extrusion,
by its curve with a knot put in, and by a sheet swept up it, is the two solids' volumes to 1e-9;
before, the second was refused as a piece of the extrusion touching the extrusion along no face of
either, and the third as one touching the bspline so. Two sheets swept straight along one way are one
where they sweep one curve, however long each is (#1936, `one_sweep`): a spline's flank on its shaft
and in its shorter hub, which were two nets, refused as coinciding to higher order (#717). Nothing is
widened by it: the curves are compared as above, pole by pole, seen along the way they are swept.
Two knots a rounding apart are one (`one_knot`): a profile drawn twice and solved twice has its poles
and its knots to the last digit or so, and is one curve.
The surface standing for such a wall is as long as every length of it (`ssi::whole_wall`, #1979): a meeting is
asked of it for them all, and a plane past the first length's end was found to meet none of them, so a
sheet parted along its sweep left the part it met whole
(`spline_walls::a_sheet_parted_along_its_sweep_parts_a_block_as_it_does_whole`).

## Two solids with nothing in common share nothing deeper than is stated

**Gate:** `empty_common::two_solids_whose_common_is_empty_share_nothing_deeper_than_is_stated`,
`empty_common::two_solids_that_touch_have_nothing_in_common`.

**A common with no face says the two share nothing deeper than `boolean::SHARED` tolerances of the
larger's size** (#1936), however they touch: over a plane, a cylinder, a cone or a sphere, along a
line, at a point, on an edge or a corner. Two faces nearer each other than an edge is taken for lying
on a face (`tolerant::ON_CURVE`, 8) are read as one, and a film between them as nothing; `SHARED` is
twice that. Measured over nineteen kinds of contact in twelve poses at sixteen depths, no common was
empty at 9 tolerances or deeper: one is a film of the two's depth there, or refused by name. And two
that only touch have nothing in common, no sliver of the rounding of placing them. A caller that
says of two solids that they are disjoint says it to this.

**A common refused is asked finer, and never coarser** (`boolean::common`, #1956): a gap or an overlap of
a few tolerances is read as nothing by one reach and as something by the next, and a pair so read is
refused; asked to a quarter of the tolerance, and at most twice more, it is something to every reach.
What an empty one says is the same whichever answered, for a finer reading reads less as nothing. Only
where every two faces near each other meet in closed form, or in branches proved (`near_axis`, #1973; beside
those a plane's cut, short in the tracing, is traced again): any other traced is refused as it was, and once. It is
for a caller that says of two solids what they share: a body's own steps have it by
`combined_written`, and `combined` alone is asked once.

## Two spheres nearly one meet in a circle, and a strip beside it has a side

**Gate:** `near_spheres::two_spheres_of_one_centre_do_not_meet`,
`near_spheres::a_ball_a_hair_into_its_seat_is_read_at_every_offset`,
`near_spheres::the_film_a_sunk_ball_shares_is_its_depth_by_the_seats_shadow`,
`near_spheres::a_plane_beside_a_balls_pole_cuts_it`.

**Two spheres are one surface where their centres stand within a reach of each other and their radii
differ by no more** (#1956; `ssi::same_within`): the tolerance to `ssi`, and `ON_CURVE` (8) of it to the
arrangement, which asks `same_over`. Past that they meet in the circle square to the line of their
centres, or nowhere, in closed form, however near the centres are; two of one centre have an axis as any
two have, and meet nowhere. They had none, and were searched for a meeting to the search's limit.

The circle is known and what it parts is thin: two balls a micrometre apart cross at 1e-7 of a radian,
so between the circle and a rim near it lies a strip no point of which stands a tolerance off the other.
- **A strip's side of the other solid is read off the way into it from that circle** (`side_of_meeting`),
  where no point inside it says: the two surfaces cross along the circle and nowhere in the strip. Only
  from a meeting in closed form or proved (`near_axis`), and only where the two do not part by less than rounding tells.
- **A rim lying within reach of the other sphere all round is still crossed by the circle**
  (`across_meeting`): between 8 tolerances and about 13 the two are two surfaces and the rim lies along
  the other, and the circle had no vertex where it left the face.
- **A curve that ends at the vertex of a pole's own edge ends at the pole** (`FaceCut::internal`), as far
  off it as it was taken onto it from; and **beside a pole a point's side of an edge is read in space**
  (`reading::side_of`), for a step there is any part of a turn in the parameters. A walk leaping at the
  pole is halved only while a parameter stands between its step's two ends, so an edge as short as that ends.
- **A hole's place is asked of several points of it** (`PROBED`): one an outer cycle cannot read says nothing.

Not every offset is built. Over thirteen ways, three axes, nine differences of radius and twenty-six
offsets, 18,252 pairs of a ball with its seat and with a ball, what they share is refused of some twenty, each by
name and most at ten to a hundred and sixty tolerances; a written cut is refused of 192 and a written union
of 101. Cylinders leaning a hair, and cones and toruses a hair off one axis, have no closed form to read: they
are met in branches proved (`near_axis`, in `intersection.md`), and have a strip's side from those.

## A tube all but tangent to another at a seam is on it

**Gate:** `brep_lobes::a_boss_or_a_bore_on_a_lobe_of_its_own_radius_builds`; in the solver's suite
`brep_export::a_turn_a_near_miss_off_its_legs_is_the_tangent_turn_or_built_with_its_step`,
`brep_export::the_fixtures_elbow_cored_and_flanged_is_built`.

**A tube all but tangent to another at a seam is on it** (#996, `flush::tubes_flushed`, the tube's
sibling of an end all but flush with a plane): before a body's operand is combined with the solid
(`boolean::combined_written`), a cylinder of either whose end circle stands concentric with and in
the plane of a circle of the other — a leg on a turn's cap — with radii differing at all but by no
more than `FLUSH` of the Boolean's tolerances (a part in a million of their size) is moved onto the
other's radius, exactly: its surface, its circles and its seam carried square to its axis, its ends'
planes where they were (the operand's cylinders first, onto any circle of the solid's; then the
solid's, onto a circle of the operand's no cylinder bounds — a turn's rim). A cylinder whose ends
meet anything but planes square to its axis, or whose circles ask for two radii, is left as drawn.
So a turn a near-miss off its legs within that reach is the tangent turn, its legs at its tube's
radius, whichever order the three are written in and whatever is joined or cut after; past it, its
tube leaves a cap's crescent `δ` wide between the turn's rim and the leg's, a step round the seam,
built as the solid it is. Within the reach the arrangement's readings of the seam parted — a point
onto a vertex within the tolerance, a vertex onto an edge and an edge onto an edge within eight, the
turn's poles and the legs' crossings of its axis 2.3δ apart — and one near-miss in three, joined to
the legs or to anything after, was refused ("a shell of the arrangement is kept on one side … and
dropped on another", "a plane's pieces do not close", "edge 3's pcurve is 1.3e-6 off it") or, at
1e-7, built 2.6 times too large. The readings below make the step itself sound where the tube is
past the reach.

## A piece thinner than any outline it is drawn to has an inside all the same

**Gate:** `brep_lobes::a_boss_or_a_bore_on_a_lobe_of_its_own_radius_builds`; in the solver's suite
`brep_export::a_turn_a_near_miss_off_its_legs_is_the_tangent_turn_or_built_with_its_step`,
`brep_export::a_swept_elbow_joins_its_legs_at_their_tangent_seams`.

**A piece thinner than any outline it is drawn to has an inside all the same** (`boolean`'s
`reading::inside`): where the spans of its outlines, drawn down to a few ten-thousandths of the
piece, hold no point, steps square to each curved half from its middle, down to twice the tolerance,
are read against the halves by the side of the nearest, and a piece whose sides stand apart by more
than the tolerance is kept; only one with no inside so is a sliver merged into its edge.

## A closed curve with no period has its vertex at both ends

**Gate:** in the solver's suite `rim_rounds::rounds_that_cross_at_a_corner_are_built_on_either_cap`.

**A closed curve with no period has its vertex at both ends** (`boolean::spans`): the vertex both
ends of such a fitted meeting are is set at its start and at its end wherever along the curve it was
read; read at the far end and set down at the start alone, it stood after the points it comes
before, and the stretch from the last of them round to it was not laid. `tests/rim_rounds.rs` is the
gate (a rim's run crossing a corner's round at a box's sharp corner, on either cap, to one volume).

## A piece of a Boolean is kept or dropped at an Inner point, and a piece with none is a sliver, dropped

**Gate:** `brep::a_boss_tangent_to_a_face_inside_it`; in the solver's suite
`swept_closed::a_block_leaning_to_the_axis_turned_part_of_a_turn_is_its_slices_swept`.

A piece of a Boolean is kept or dropped at an `Inner` point (made only by `reading::inside`, so no
unread point classifies a piece): a middle of a level line's span across the piece's outline read
so, the outline drawn finer while none is; then, where every middle is on the other's boundary along
no face of its own on that surface, a point either side of the middles (a boss tangent to a side at
its middle, #597, `brep::a_boss_tangent_to_a_face_inside_it`). A piece no point of which leaves the
other's boundary that way is refused naming its face and the other's it touches. A piece with no
`Inner` point at all, its outline drawn as fine as it goes, has no inside: the sliver a surface
touching the other solid only along an edge of it cuts off (a hyperboloid along the ruling a face of
the other holds, #721 X6). It bounds nothing and is dropped; whether what is left closes is the
result's check
(`swept_closed::a_block_leaning_to_the_axis_turned_part_of_a_turn_is_its_slices_swept`).

## A piece narrower than any outline the readings draw has an inside all the same

**Gate:** `brep_lobes::a_boss_or_a_bore_on_a_lobe_of_its_own_radius_builds`.

**A piece narrower than any outline the readings draw has an inside all the same** (#994, merged
with #996: one reading, the strip's above, `reading::beside_halves`): a band a few tolerances wide
between two curves is narrower than the sag of any outline, and dropped as having no inside it left
a hole — a boss a micron wider than the plate's lobe it stands on overhangs the plate's top along
the lobe in a crescent that wide, and the boss's wall stood open along it ("a plane's pieces do not
close", "a shell … kept on one side … and dropped on another"); #994 read it off the exact boundary
from the halves' middles and quarters (`off_halves`), #996 by steps square to each curved half read
against the halves, and the one kept is #996's (`brep_lobes` and `bosses_on_seams` hold the lobe's).

## A point where three surfaces' meetings meet is solved once, and every later finding takes that vertex

**Gate:** `arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`,
`arrangement::a_plane_crossing_where_two_surfaces_touch_crosses_there_once`.

**A point where three surfaces' meetings meet is solved once** (#711, #777 M2:
`Arrangement::triple_points`, keyed by the three surfaces' indices among the shared meetings), and
every later finding of it from another of the three faces takes that vertex. Each two meetings'
crossings on a face are sought on every core, as phase 1 reads every edge against every face — each
reading the curves and surfaces alone, which nothing it finds changes — and taken in the pairs'
order, as read one after another: the same vertices, cut in the same order.

## A shell bounds a cell by its volume or, under 1e-12 of the whole's cube, by its area times the tolerance

**Gate:** `rounds_together::a_flat_thinner_than_the_ball_is_swallowed_by_its_round`.

**A cell is a cell by its own measure** (`complex::cells_found`): a shell holds a volume past
`1e-12` of the whole's cube, or, under that, past its own area times the tolerance (its faces' areas
read only then); the flat's gap, 2.5e-8 of a complex 40 across, was read as no cell and the flat as
closing no gap.

## A meeting along a sheet's iso line is read over the face's own parameters

**Gate:** `patch_layers::a_patch_folded_over_its_rim_is_notched_across_the_rim`.

**A meeting along a sheet's iso line is read over the face's own parameters** (#1013 T1,
`boolean::iso_parameter`). Where two faces meet in a closed-form curve whose parameter is one of a
face's net's own, the curve is cut to the face's parameter box (`Located::grown_parameters`) before
its spans are read. That holds whether the net's other parameter is constant along the curve (a
level iso line) or runs (a row carried onto a plane). The other parameter is found at each of nine
samples by Gauss–Newton along it alone, so a fold the curve crosses reads as well as any other
point. A net may run on past its face and fold back over it, as a swept tube's sheet does past its
cuspidal edge. The curve's stretch on the folded-back layer is then the face's own points again:
read by its middle's nearest foot, it was put on the face and laid a second time. Only its
parameters put it off the face.
`patch_layers::a_patch_folded_over_its_rim_is_notched_across_the_rim` is the gate (brep-bench's
`nurbs/folded-patch-notched-at-its-rim`, which also has a control on the net cut down to the face).

## A sheet's grid of seeds is read only within reach of the box the two faces share

**Gate:** no test of its own: it changes what is read, not what is found, and every Boolean of a
sheet in this suite holds it.

**A sheet's grid of seeds is read where a seed may be kept** (`boolean::grid_seeds`): a 25 × 25
grid across the sheet's face in its parameters, the other surface's distance read at a grid point
only where the point stands within its farthest neighbour's reach of the box the two faces share
(grown by the pad), and a grid line with an end not read no bracket. A grid line crossing the other
inside that box has both its ends within its own length of the crossing, so within that reach: no
seed the box would keep is lost. An exact sheet's distance is a search (`Surface::implicit`), and
the tapered thread's fans, each wound a whole turn about the worm's axis, were read across all of
it for a meeting with a wall along a few degrees of it: 1 100 core-seconds of its arrangement.

For two spline sheets and a grid inside the first net's domain, restrict these
readings further. A seed accepted by `off_patch` lies within `Tol::near` of
the second net. Its first knot span's Bézier box, grown by that distance,
must overlap a box of the second net. Retain grid cells covering every such
span, including both ends of each bracket and a grid step of padding.

## A sheet's face is traced and settled on its own stretch of the net

**Gate:** `patch_layers::a_patch_over_a_near_layer_is_pierced`.

**A sheet's face is traced and settled on its own stretch of the net** (#1013 T2). A meeting is
traced (`Arrangement::traced_on`) on its surface class's net cut down to the union of its faces'
grown parameter boxes. It is the union, and not each face's box, because a meeting is traced once
for every face of the class, and cut at one face's edge it would stop there and the next face would
never be traced. A class whose faces lie on more than one net is left whole. An edge's crossing is
settled onto the face's own stretch (`on_surface` on `read_surface`), and a span's on-patch test
reads it too. `patch_layers::a_patch_over_a_near_layer_is_pierced` is the gate (brep-bench's
`nurbs/patch-over-a-near-layer-pierced`). `patch_fuzz` draws half its patches so (`c s³`, `c` from
1e-5 to 3e-2): on three seeds `main` fails 669 of 1,800 Booleans, T1 alone 420, with T2 none. The
same reading keeps a march clear of a cusp or a pinch of the net more than a sixteenth of the face's
parameters past it.

## Any set of surfaces is divided into one cell complex, each Boolean, split and closed sweep a selection of it

**Gate:** `arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`,
`arrangement::every_cells_membership_is_its_points_against_each_operand`.

**The surface arrangement** (#735): any set of surfaces divided into one consistent cell complex, a
Boolean, a split and the closed swept solid each a selection over it.

## The complex holds every face once, each parting two cells, an edge's faces taken in order round it

**Gate:** `complex::two_blocks_meeting_along_an_edge_are_two_cells_round_one_edge`,
`complex::faces_tangent_along_an_edge_are_ordered_by_their_curvature`,
`complex::a_void_is_a_shell_of_the_cell_holding_it`,
`swept_closed::a_drum_screwed_a_short_lead_cut_from_a_slab_a_hundred_times_its_sweep_takes_its_sweep`.

**A1, the complex** (`brep::complex::Complex`): every face once, each parting two cells, an edge
bounding any number of faces taken in order round it — by the way into each at the edge's middle,
and where two ways agree to `1e-6` (faces tangent along it) by where each stands a step into the
face, its curvature's difference; an edge of one or two uses is ordered by its uses' senses alone,
no geometry read. Its shells are the classes of face sides joined round edges; a shell bounding
positive volume is a bounded cell's outer one, any other a void of the smallest such holding a point
of it and a volume past its own, or the unbounded cell's (found only when asked, `cells`): a solid's
outside, read by a point of an edge its file left off its faces, is no void in one of the solid's
cells (`defeature::a_crown_is_given_up_and_no_more_though_an_edge_is_loose`). A touch along an edge (four faces
round it) or at a point is a state it holds, not a check failure; `select` keeps the faces between
kept and unkept cells, each wedge of a kept cell round an edge where the result touches itself given
an edge of its own, and says where (`Touch`). `complex::two_blocks_meeting_along_an_edge_…`,
`…_at_a_corner_…`, `a_void_is_a_shell_…`, `faces_tangent_along_an_edge_…`,
`a_ball_in_a_cylinder_of_its_radius_…` and `a_block_tangent_to_a_cone_along_a_generator_…` are the
gates. Ways into faces from an edge within `TANGENT` (1e-4 rad) of one another are ordered a step
in: a fitted surface — a round's net — is tangent to the faces it joins only as closely as its fit,
some 1e-5, and read to first order that error put a round's strip on the wrong side of it, every
cell one shell (the round-lowering cases, each a Boolean's selection with none falling back).
`TANGENT` decides two fitted surfaces' ways alone, and caps the rest (`complex::tie_between`): where
either surface is exact, the tie is what an edge's point read off its face within `8 tol` turns that
exact surface's normal by, twice, `16 tol / ρ` at its least radius (the smaller of two) — so an
exact face and a fitted one leaving an edge a millionth apart are ordered as they leave it, not on
the fitted tie (#942, the ring's ends kept: with it, and with `TANGENT` itself at 1e-12, the fast
suite and the slow tiers of the arrangement, the kernel and the sweeps stand; `SOLVENT_BREP_DEBUG`
names each pair the fitted tie alone would still tie). The step is read nearest first (#942 F6):
sixty-four tolerances in, and ten times farther only while two ways still agree within what a
tolerance's lean turns a way by there (`4 tol / step`), to at most a hundredth of the least exact
radius among them or a thousandth of the complex.

## The step into a face is read from the face's own point at the edge, not the edge's

**Gate:** `brep_lobes::a_boss_or_a_bore_on_a_lobe_of_its_own_radius_builds`.

**The step is read from the face's own point at the edge, not the edge's** (#994): an edge lies
within the reach of its faces (`ON_CURVE` tolerances), not on them — a meeting laid on a class of
faces one surface lies on the class's surface — and a step sixty-four tolerances long read from a
point standing eight off the face turns its way by an eighth of a radian: a boss a micron wider than
the lobe of a plate it stood on, its wall one surface with the lobe's, was read 0.12 rad off its way
where it touched the blend beside the lobe, ordered across it, and two cells joined
(`brep_lobes::a_boss_or_a_bore_on_a_lobe_of_its_own_radius_builds`: radii `1e-8` to `1e-4` off, the
axis within the reach of the lobe's).

**Not yet**: a boss of the lobe's radius whose axis stands `1e-6` to `1e-5` off the lobe's is
refused.

## An edge ending at a touch carries how far the touch stands off its faces

**Gate:** `brep::a_meeting_ending_at_a_touch_off_its_surface_says_how_far`.

A meeting traced to where an edge touches one of its surfaces ends on that edge, off the surface by as
far as the touch stands, up to the reach a touch is found within. **The edge laid there has that
distance for its tolerance** (#711), measured at each end from its foot on each of the two faces it
was laid between, where it is past the tolerance. Without it the solid was built with an edge off its
face and nothing said, and failed `Brep::check`.

## An edge's touch of a surface is on the face where its foot there is

**Gate:** `brep::a_cube_trimmed_by_nearly_its_midsphere_is_pinched_as_by_it`.

An edge touches a surface within a reach, so where it touches it stands off the surface by up to that.
**Whether the touch is on the face is asked of its foot on the surface**, not of the edge's own point
(#711): where the foot lies on the face's boundary, a ball's own seam, the edge's point is off that
boundary by as much as off the surface, and past the tolerance was read outside the face. The touch
was lost, and with it the vertex every meeting through it shares: a cube in common with a ball a
tolerance larger than the one through its edges' middles was refused, "two of its cells joined round
an edge". A crossing is on the surface, and is read where it is. So is a touch past the rim of a
patch, which has no foot: the nearest point there is on the rim, not square under the edge
(`foot_under`; `net_ends::a_rim_rolled_past_the_edge_of_its_sheet_is_its_closed_form`).

## Two exact faces no way apart round an edge are ordered by where they stand

**Gate:** `raster_moves::two_passes_cut_move_by_move_are_the_path_cut_at_once`,
`raster_moves::a_pass_crossing_the_last_beside_a_joint_is_cut_move_by_move`.

A run of tangent ways round an edge is ordered by each way a step in, read from its own face's foot at
the edge, deeper until every two are told apart. **Where two still agree as deep as they are read, and
every face of the run is exact, they are ordered by where they stand there**, read from the edge
itself. Beside a curve two surfaces touch along they run on side by side, no way apart and off each
other by less than the tolerance: a ball and the cylinder of its radius about its centre, 1.3e-3
along the axis from the circle they touch in, stand 3e-7 apart (`s² / 2r`), and the ball is inside.
Their ways differ by rounding and by how far apart their feet are, and gave the other order (#931: a
ball-end mill's second pass, where one slide meets the next, "kept on one side of a plane and dropped
on another"). An approximate face's place is known no better than its fit, so a run with one in it
keeps the order of its ways.

**Two exact faces are one way where the edge's own place could part them so far**
(`complex::off_edge`): an edge `off` a surface of radius `ρ` turns its normal by up to `√(2 off /
ρ)`, and within that, and `TANGENT`, no angle at the edge orders two. Where a third surface crosses
a ball and the cylinder it touches a hair from their circle, the two crossings are one edge, on the
one and 2e-7 off the other, and the two left it 6e-6 apart in the wrong order (#931: moves 141, 143
and 153 of a nine-pass raster cut one after another). Only where a touch beside the edge
accounts for `off`, the two normals leaning `√(2 off / ρ)` from one another there: two walls running
side by side a merging's reach apart touch nowhere near, and are ordered by their ways (#976's
grazed corners, two arcs 1e-6 off and 8e-7 of a radian apart).

**Where an exact surface stands a step in is where it crosses the circle of that radius about the
edge**, in the plane across it (`complex::standing`), not where a step in its own parameters ends:
that runs along the edge too, by the square of the step and by no two surfaces alike, and at a
hundredth of the radius put the ball outside its cylinder.

## An edge's faces are read no farther in than a quarter of the radius it bends in

**Gate:** `pokes::a_ball_a_few_tolerances_through_a_cubes_faces_is_cut`.

**An edge's faces are read no farther in than a quarter of the radius it bends in** (#711,
`complex::room`: the circle through its points a quarter, a half and three quarters along). Two
surfaces meeting in a ring meet again across it. A ball two tolerances through a plane leaves it in a
ring 1e-4 of its radius across, and read a hundredth of that radius in the two were past the ring's
far side, in the other order. Neither the sixty-four tolerances the nearest step is nor the least
radius of the faces says how small a ring is.

**Not yet**: a cone's tip 5 to 8 tolerances through a plane is refused, "a cone's pieces do not
close": near enough the plane to touch it, too far from the ring to be a point of it.

## Two ways in that a step in turns the other way round are one way where they stood apart within the tolerance

**Gate:**
`arrangement::a_sheet_tangent_to_a_face_at_the_tolerance_is_ordered_round_its_rim_by_a_step_in`,
`swept_rings::the_tumbling_torus_is_built_at_every_spelling_of_its_motion`.

**Two ways in that a step in turns the other way round are one way where they stood apart by no more
than that reach** (#942, `complex::turned_back`): `g` apart at the edge and `h` the other way a
step `s` in, their curvatures `2 (g − h) / s` apart across it bring them back across one another
having stood apart in the edge's order by `g² s / 4 (g − h)` at most, and within `ON_CURVE`
tolerances, the reach an edge along the one is an edge along the other at (#976), that
order is none the complex holds (`h` is `g` and what the step turned it by, the least way round:
a wall's two sides, half a turn apart and a rounding more a step in, have not turned back on one
another, `bored_block_grown::a_bore_grown_by_about_its_radius_is_measured_either_side_of_the_horn`)
— they are ordered as a run of tangent ways, a step in, however far
apart they leave the edge.
`arrangement::a_sheet_tangent_to_a_face_at_the_tolerance_is_ordered_round_its_rim_by_a_step_in` (a
quadratic sheet leaning 2e-4 under a plane at its rim, the wedge under it a cell) and
`swept_rings::the_tumbling_torus_is_built_at_every_spelling_of_its_motion` are the gates.

## The crossing a flat root goes onto is one of its edge's own cuts, or one found beside the edge

**Gate:** `swept_rings::the_tumbling_torus_as_the_bench_spells_it_is_built_closed`.

The crossing a flat root goes onto is one of its edge's own cuts, or one found beside the edge
(`Crossings::beside`): where an edge of the other operand lying along a face the edge bounds crosses
it — or an end of the edge itself, where a face of its own solid on that very surface has the end for
a corner: the edge meets the surface there, whatever flat root the search read a hair along it (the
3DBenchy's well, its transom's edge running into the floor both operands stand on; held by
geomsolver's slow tier, `benchy::the_gunwales_rims_are_the_references`, no small case of it known). A circle of a torus at a sweep's end pose meets the fitted sheet that touches the torus along
its rim flatly; the fit crosses the circle within the tolerance of the touch, a proved search finds
that crossing 2.7e-4 off, and the rim's own crossing of the circle is the root (#880 R1,
brep-bench's `swept/tumbling-torus`, refused by 0.7.0;
`swept_rings::the_tumbling_torus_as_the_bench_spells_it_is_built_closed`).

A point found on both faces the edge bounds is one found beside it: a corner of the other operand
standing on the edge, whose own edges each touch one of the two. And a flat root stays where it is
only where it lies on every curve given between those faces and the surface it was found on, not on
one: a round touching both faces, its two contacts ending at that corner, was crossed by the edge
1.8e-5 along one of them, and the two vertices left a face no width between them (the 3DBenchy's
band; no small case of it is known, so it is held by geomsolver's own slow tier,
`benchy::the_bands_rounded_rims_are_the_references`).

A flat root stands at every edge met there, not at the first alone: two edges of two operands that
end at one corner, each leaving it along a face of the other's, find it at one vertex, and each is
moved onto the corner. Moved off the one that minted it alone, the corner stood twice, a
ten-thousandth apart, and the wall both run on did not close (the 3DBenchy's well, its foot rounded
1.3 or 0.8 instead of 1; no small case of it is known, so it is held by the solver's slow tier,
`benchy::a_round_of_the_hull_is_changed_by_one_number`).

## Two pieces round the same edges, no farther apart than those were merged at, are one

**Gate:** `touched_crossings::a_foot_lapping_the_line_a_round_leaves_it_along_stands_on_the_round`.

Two pieces of two operands' faces round the same edges, no farther apart than the reach those edges
were merged at, are one piece, though their surfaces are two (`boolean`'s `twins`). A corner of a
plane laps the line a cylinder leaves it along by a micrometre; what the corner's walls cut off the
cylinder there parts from it by a hundredth of a millionth, so the walls' edges and the cuts are
merged two and two, and the plane's piece and the cylinder's have one boundary between them. Held as
two they were a cell with no thickness, with no order round its edges ("a shell of the arrangement
is kept on one side of a cylinder and dropped on another"), or, nearer, each on the other's boundary
and on no face of its surface ("a piece of a cylinder touches a plane … along no face of either").
Asked only of pieces with an edge a curve was merged into: a shallow cap over a face, round the one
curve the two meet in, is a cell however shallow.

**Where a piece reads on the other's boundary at every point of it and has no such twin**, the
point standing farthest off the faces it reads on says which side of them the piece is
(`Located::side_of_boundary`): the arrangement has cut it from those faces, so it stands on one,
where it is at least `SIDED` (0.1) of the tolerance off and those faces agree. Nearer than that the
side is no reading, and the piece is refused as touching the face along no face of either. Held by
the solver's slow tier, `benchy::the_deck_is_raised_by_one_number`.

## The arrangement splits any number of solids' faces by all the others at once into the faces of one complex

**Gate:** `arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`,
`arrangement::every_cells_membership_is_its_points_against_each_operand`,
`arrangement::a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search`,
`brep::a_torus_cut_along_its_seam_is_half_of_it`,
`arrangement::a_plane_crossing_where_two_surfaces_touch_crosses_there_once`,
`arrangement::a_plane_tangent_to_a_hyperboloid_at_its_throat_is_cut_along_its_rulings`,
`arrangement::a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet`.

**A4, the arrangement** (`boolean::arrangement`, `arrangement_within`, `members`, `selected`): any
number of solids' faces split by all the others at once — where three faces of three operands meet
at a point no edge passes, the two meetings on each face cut there (`triple_points`) — a span two
faces only touch along laid as an edge, every piece a face of the complex but a sliver, coincident
pieces one face naming each operand; a traced meeting along an edge one face already has is that
edge, laid once (`along_an_edge`), and so is a span of one along edges either face has, however many
(`span_along_edges`: a trace runs on past the faces, and a face may hold its stretch in two edges —
a ring kept within a cylinder its round crosses 0.001 deep, built at the cylinder's tolerance and
cut at its top plane's circle where the meeting passes 5e-7 under it; laid again beside them, a hair
apart and tangent all along, the walk round the face could not order the two,
`curved_ends::a_rim_ending_on_another_arc_at_a_corner_is_built`), and laid across the other face too
wherever it lies inside it (`Meetings::along_edges`: a torus's seam in the plane through its axis
that holds it, `brep::a_torus_cut_along_its_seam_is_half_of_it`); a meeting known before any is
sought given it (`Given`, `arrangement_given`, #810): curves on two operands' surfaces that are
their whole meeting, laid as an edge of both with no search for that pair, and the points where the
two touch besides (`Given::touches`, #942 F3), an edge of either through one read as touching the
other there with no search, a touch being a double root no search proves (gated with no sweep by
`arrangement::a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search`: a drum's rim
touching a parabolic channel's two extruded walls at a point each, refused with nothing given, read
there given the walls' meetings and the points, its volumes to the rounding); a given curve that is
an edge either face already has (equal to its curve, no tolerance read) is that edge, laid once, its
crossings with the meeting's other curves read first and kept on them (#942 F3: a ring's tube cut
along its crossing of the tool where it starts, given that chord as their meeting — the ring along a
spline, its tube face's "pieces do not close" with the chord laid twice, now arranged; gated by
`a_tubes_chord_given_as_its_meeting_with_the_tool_is_its_own_edge_laid_once`, each of its tubes, its
chord a later span of a curve of several, arranged with the torus where it ends and no curve laid
twice over one stretch; the ring's two tubes come no nearer than 0.9, so its near-coincidence was
that chord and not one surface crossing itself) — what a sweep knows of its candidates' touches by
construction (generating.md, #810); each cell's membership in each operand read off a face of it
bounding the cell, else at a point deep inside.

`arrangement::a_plane_crossing_where_two_surfaces_touch_…`, `a_plane_tangent_to_a_hyperboloid_…` and
`a_plane_crossing_a_shallow_meeting_…` are the gates, at 1e-6 and 1e-7.

## A trim is the arrangement's phases with no cell, each piece kept, turned or dropped by its caller's side test

**Gate:** `swept_trim::closeds_candidates_trimmed_are_their_arrangements_solid`,
`swept_trim::the_bar_screwed_two_turns_is_trimmed_from_hand_entered_candidates`.

**A trim is the same phases with no cell** (#880 E1, `boolean::trimmed`): only the pairs of faces a
`Meet` names met (an edge with a face only where a face it bounds is), each piece kept, turned or
dropped by a side test its caller gives, coincident pieces stood for by the lowest operand's, and
the kept pieces assembled and healed as a selection's are; with no `Meet` the arrangement is as it
was (generating.md's trimming by membership).

## A Boolean is a selection over the arrangement, each shell kept as the operation keeps its sides

**Gate:** `arrangement::a_sheets_piece_parting_nothing_is_no_cell`,
`arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`.

**A Boolean is a selection over it**: each piece's two sides' membership read as before, the complex
formed, each shell kept as the operation keeps its sides — which agree round it, with no face kept
by its own sides instead: a shell kept on one side and dropped on another is refused, two cells
joined round an edge — and the result touching itself along an edge given an edge for each wedge;
`split` is the complex's shells inside the solid, but for a shell holding every face of it by both
sides — a sheet's piece inside a cell that parts nothing, touching none of its faces: it bounds
nothing and is no cell (#812, `arrangement::a_sheets_piece_parting_nothing_is_no_cell`; returned as
one, of volume nought and no point inside, it refused a gear built whole), while a piece slit into a
cell from its boundary is of the cell's shell.

## Every arrangement lays its touches as edges, and a selection's result heals what parts nothing

**Gate:** `arrangement::a_boolean_lays_a_touch_and_heals_it_where_a_face_is_kept_on_both_sides`,
`arrangement::a_hole_whose_caps_touch_the_bore_and_the_rim_is_cut_whole`,
`arrangement::a_split_heals_a_touch_out_of_each_cell`.

**Every arrangement lays its touches as edges, and a selection's result heals what parts nothing**
(`heal`, `boolean::selection`): a span two faces only touch along is laid as an edge (a Boolean's, a
split's and an arrangement's alike), so the cells either side are classified apart; then, in a
Boolean's or a split's result or a swept solid's, an edge a meeting laid — a touch, or another
operand's surface crossing a face where none of that operand is kept — is no edge wherever one face
of an operand is kept on both sides of it, answering to the same names (the rule below): that face's pieces joined again across it, and a slit
left inside it closed, so the result is the manifold B-rep it would be had the meeting never been
laid, its faces whole and touching where they touch. A meeting bounding a face kept on one side only
stays an edge, and an operand's own edge (a seam) is never taken out
(`arrangement::a_boolean_lays_a_touch_and_heals_it_where_a_face_is_kept_on_both_sides`, a rod lying
on a block united and cut either way; `a_hole_whose_caps_touch_the_bore_and_the_rim_is_cut_whole`,
the V-twin disc's set-screw hole, its caps tangent to the bore and the rim, at twelve angles, to its
section's run in closed form; `a_split_heals_a_touch_out_of_each_cell`).

## A face on the boundary of two written operands answers to both names, and is parted where one of them ends

**Gate:** `flush_names::the_sides_two_members_share_are_faces_of_both`,
`flush_names::a_face_flush_over_a_part_is_parted_there`,
`flush_names::three_members_flush_are_three_names`,
`flush_names::rods_on_one_axis_share_their_wall`,
`flush_names::faces_turned_to_one_another_are_none_or_both_s`,
`flush_names::what_a_round_makes_names_no_face_it_is_laid_on`,
`flush_names::a_meridians_booleans_name_a_shared_face_by_both`,
`flush_names::a_tool_of_flush_members_is_one_prism_named_by_each`.

Where two operands' faces lie on one surface, one piece stands for both: the first operand's, its
surface and its sense (#1930). Which operand is first is the order a body's terms are written in, and the
body is the same set in every order, so the piece takes the other's name beside its own
(`FaceOrigin::others`, each name once and in order), and the names another Boolean gave either. What each
name covers is then what its operand leaves on the result, in every order, on any kind of surface.

- **Where only a part of a face is on the other operand, that part is a face.** A name given to the whole
  face would cover what the other operand never bounded, and by one order alone. So `heal` joins the pieces
  of a face again only where they answer to the same names. A boss standing on the plane its plate stands on
  leaves a disc of both in the plate's underside.
- **Faces turned to one another.** Two operands joined back to back leave no face where they meet. A cut that
  only touches a face leaves it a face of both: the cut's boundary is its complement's.
- **Only an operand a statement writes gives its name** (`combined_written`). What a round or a chamfer
  makes is laid on the faces it rounds and is no operand of theirs (`combined_known`), and a name under no
  solid says nothing of whose face it is.
- **A face's own name, `solid` and `face`, is the first operand's**, as it was: the one name a file gives it.
- **A recipe of revolutions built by its meridian names them so too** (#1958, `Recipe::meridian`): where its
  sections are combined in the plane, a stretch on both boundaries is the edge of a face of both
  (`planar::boolean_shared`, `recipe::answering`), and is joined to the next only where that answers to the
  same names. Its faces and their names are those its solids' Booleans give.
- **What a sweep's tool cuts answers to each name of the face that cut it** (#1979): the tool's sides are
  read with every name (`Sectioned::face_of`, `Cutter::face_of`), and a sheet is named and placed by them
  all. A prism of members flush over a part is one prism: a side is one strip however many faces it is in
  (`read::once_a_side`), read along the prism whichever edge each face's loop starts from
  (`Reader::lengths`), and its faces stacked along it (`Cutter::partings`) part the sheet a slide or a rack
  cuts, each stretch by the names of the face there. A sheet traced by another motion is not parted so: it
  goes by the names its stretch has all along (`FaceOrigin::in_common`).

## A given meeting is held to the tolerance where two meetings on a face are crossed, not to a trace's reach

**Gate:** none yet.

**A given meeting is held to the tolerance** where two meetings on a face are crossed
(`triple_points`, `meeting::Shared::given`): its curves lie on both its surfaces, so the reach a
trace is held to — the tolerance over the sine of its surfaces' angle — does not apply, and at a
point where several surfaces are tangent it cut two given curves at a near miss far from where they
meet. So too wherever a given meeting's reach is asked: their crossing is kept where the two curves
cross, with no Newton on the three surfaces (singular where all three are tangent, it slid 3e-3
along the valley).

## Two given curves one operand holds as edges cross on a face of another at a vertex they share

**Gate:** `arrangement::two_given_edges_of_one_operand_crossing_on_a_face_share_a_vertex`,
`swept_rings::the_full_turn_is_built_closed`.

**Two given curves one operand holds as edges cross on a face of another at a vertex they share**
(#942, `Arrangement::given_crossings`, `Meetings::given_along`): a sweep's sheet passing back over
itself holds two given curves as its own edges, each laid across a pose's face as that edge (#942
F3); phase 1 reads an operand's edges against the other operands' faces, never against one another,
and `triple_points` reads only the meetings laid, so their crossing, a point of the pose's face and
the sheet's two, was cut by nothing — the full turn's start rim dangled on the start torus where the
tube, late in the roll, passes over it, and a piece leaked round it. Each two such edges of one
operand laid across one face are cut where their curves cross, to the tolerance
(`arrangement::two_given_edges_of_one_operand_crossing_on_a_face_share_a_vertex`); only given curves
are read so, since a sound operand's edges cross nowhere but at its vertices.

## Two edges of one operand are two, however loosely each lies on its faces

**Gate:** `loose_slivers::a_body_with_a_loose_lune_is_cut_away_from_it`,
`side_by_side::two_edges_of_a_body_side_by_side_are_two`.

Pieces between the same two vertices are merged as one edge as far apart as either was measured off
its faces (`tolerant::same_edge`). Two edges of one operand that bound one of its faces are not
merged on that measure: the operand holds them apart, and they are one only within the tolerance
itself, nor is either merged into an edge the other already was. A file's face between tangent
rounds is a lune of two edges nearer one another than either is to its faces (CADGenBench 246's, up
to 0.0176 mm off); merged, its two sides were one edge used four times, with no order round it, and
every cut of the body was refused, by a tool that touched nothing too.

Nor need the two bound one face: the edges of two pairs of faces may run side by side between the same
two vertices (CADGenBench 242's, 0.0138 mm long). Merged, either four faces were left round one edge and
the selection refused, or the cut came out short of the body by the sliver between.

## A cut across a loose edge ends where the edge crosses, from as far as the edge was measured off

**Gate:** `loose_edges::a_block_with_a_loose_edge_is_cut_across_it`,
`loose_edges::a_leaning_tool_reaches_a_loose_edge_by_the_sine_it_leans_at`,
`loose_edges::a_loose_edge_cut_nearly_along_itself_is_refused_by_name`,
`loose_edges::a_loose_edge_of_a_sheet_is_cut_past_the_sheets_side`,
`loose_edges::a_pcurve_running_ahead_of_its_edge_is_cut_where_the_edge_is`,
`loose_edges::a_half_ball_with_a_loose_rim_is_cut_through_and_beside_its_pole`.

A file's edge may stand off its two faces, its tolerance how far (`Edge::tol`). A tool's face meets
the edge in one place and each of the two faces in a line ending elsewhere, and the three are one
corner. The reach is the measured gap, so an edge on its faces is cut as it was before:

- **The crossing is where the edge crosses outright** (`crossings`), where it does so as many times as
  read at its own gap: read at the gap it stands anywhere the edge comes that near.
- **Two faces' meeting takes it from the gap over the sine of their angle** (`loose_reach`), as
  `Tol::on_meeting` has it for the tolerance (the lesser sine of the reach's two ends, a curved face
  turning over the gap itself), down to a sine of `LEANING`, 0.1. Leaning less, the cut is
  refused by name where it does not close (`leant`): the measure no longer says where the three meet.
- **It seeds the meeting's trace from its foot on both surfaces** (`traced_meeting_with`), where no
  curve traced passes it within that reach: a face crossed at loose edges alone had no seed. A march so
  seeded that runs back over one that stopped at the face's side is the same meeting, and the longer of
  the two is kept (`runs_along`): CADGenBench 211 cut at z 85 had one line twice, no small case known.
- **Line ends at one vertex are one node of a face's pieces as far apart as their feet on the face
  stand off it** (`pieces_of_face`). The foot, not the edge's end: a file's pcurve may run ahead of its
  edge, and the cut's two sides then turned back at a node of their own, the face left whole.
  Only at a vertex where some edge, the face's or another's, was measured off its faces: an exact body's
  corner is its nodes' width alone (`swept_rings::a_rings_tubes_beside_its_whole_touched_meridians_are_arranged_with_it_at_both_ends`).
- **An edge ending there is measured on its faces again** (`WEdge::bar`), and says what is measured, up to
  its own gap, how far its ends stand off its vertices, and the gap of the loosest edge ending there. So a
  new edge may say a gap though neither tool nor cut had one: a neighbour's, met at its end.

**A loop is closed along a pole by how far its two edges stand off that corner**, not by their whole
looseness (`Brep::close_pole_after`): a cut as loose as a file's rim at its other end passed 0.027 beside a
ball's pole, was closed as though through it, and failed `Brep::check`.

CADGenBench 207, 209, 211, 238, 246 and 248 were refused for want of it, "a shell of the arrangement is
kept on one side of a plane and dropped on another", or a face's pieces ending nowhere.

## The ways round a loose edge's corner are read from the corner, past the gap

**Gate:** `loose_walks::a_loose_side_passing_a_vertex_of_the_faces_other_side_is_walked_round_it`,
`loose_walks::a_side_ending_short_of_its_faces_point_is_joined_to_its_own_end_of_it`.

Uses ending at one loose vertex end apart in the face's parameters by up to the gap, and are one node.
Read each from its own end, two crossing on their way to one another tell the wrong order round it. So at a
node taken as far as a loose edge stands off it, each way is read from the node, at no less than eight gaps
along the use (`CLEAR_OF`), where the gap turns it by an eighth at most.

A vertex at the point a face narrows to has a node at each end of that point's row, no way apart in space.
A use ending there is joined to the node at its own parameters, and only where none is to one within reach.

## A loose edge says the gap `Brep::check` reads

**Gate:** `loose_walks::a_loose_edge_says_the_gap_check_reads`.

`Brep::standing` measures an edge along feet each sought from the last, and as `check` reads it, each foot
sought afresh: beside the point a sheet narrows to the two differ. The loose edges of a result are measured
once its loops are closed along their poles, which seats their pcurves' ends anew. Either left out, a body
built right was returned and failed `check` by 7e-12 of a gap of 5.4e-3.

## A loose seam lying in the cut is the cut's line there

**Gate:** `loose_seams::a_body_is_cut_through_a_loose_seam_in_the_plane_of_the_cut`,
`loose_seams::two_loose_seams_side_by_side_are_not_both_the_cuts_line`,
`loose_seams::a_cut_beside_a_loose_seam_is_right_or_refused`.

A body mirrored in the plane it is cut by has its own edges there. Left off the faces either side, such an
edge lies on the plane and its faces' lines with the plane do not lie on it, and laid beside it they are
slivers no walk tells from it.

- **A span of a meeting is the loose edges lying along it** (`span_along_loose`), whatever the meeting's
  curve: each on the other operand's surface itself, within the tolerance, and off the span by no more
  than its own gap puts it there (`loose_reach`), one after another over all the span. It is asked before
  the span is read against the faces: off the edge by the gap, it is outside the face where the edge
  stands in.
- **An edge off that surface by more than the tolerance is no such edge**, however near: it crosses the
  surface or stands clear of it, and what lies between is there. Nor are two edges side by side over any of
  the span: a step's foot and head each bound their own face, and each is that face's line.
- **A loose edge crossing a surface within its gap of its own vertex on that surface crosses it there**
  (`at_loose_vertex`). Each edge a file ends at a vertex ends off it by its own gap, and a cut through the
  vertex met every one of them at a corner of its own, up to 0.006 from it (CADGenBench 209).

A seam that wavers across the plane by more than its gap is cut where it does, or refused by name.

## The pieces of a face cut at a loose edge add up to it

**Gate:** `loose_edges::a_block_with_a_loose_edge_is_cut_across_it`, whose cuts all pass it.

`Brep::check` reads each piece alone, so a piece lost, laid twice or run the wrong way round a joined
corner would pass. Where a face is cut and one of its edges is loose, its pieces are held to it twice
(`Arrangement::adding_up`), and refused by name where they fail either:

- **By count.** Every way along an edge the face was given, its boundary's once and a cut's both, is in
  one piece once. So a piece lost or laid twice is found whatever its size. An edge in no piece either
  way bounded nothing, and is left out.
- **By area**, for what a count does not see: a piece read with a wrong outline. The pieces' areas sum to
  the face's own within an allowance that is derived, not fitted. A piece's outline is closed straight from
  each use's end to the next's start, and the piece across the cut walks the same closing back: a corner
  two pieces share leaves nothing. Where `n` lines end within `d` of a vertex, their closings bound no
  more than `n d²`. The rest is the measuring's: each use's budget, and the strip a loose edge may run
  outside its sheet unseen, at worst its gap by its length, most of the allowance (30 mm² of a face of 3,417 in
  CADGenBench 211, whose pieces came within 3e-4). An outline wrong by less than that is not caught. The areas are
  read to a thousandth of what the outlines may differ by and no nearer (`props::area_to`): read to a
  measure's last digits, an edge fitted with 5,000 knots took half the build of a part (brep-bench's
  `integration/nist-ctc-05`), eight readings of it at 0.6 s.

A face its cut leaves whole, or cut along one line twice, passes both: nothing is lost. What refuses it
is the selection, where a shell is kept on one side of a face and dropped on the other, before a face of the
result is laid. No gate shows it for a line laid twice: the one body
known to lay one, 211 at z 85, was refused so before its second line was dropped.

Nor need the two bound one face: the edges of two pairs of faces may run side by side between the same
two vertices (CADGenBench 242's, 0.0138 mm long). Merged, either four faces were left round one edge and
the selection refused, or the cut came out short of the body by the sliver between.

## An edge is another only where the middle of each lies on the other

**Gate:** `rims_left_open::a_body_whose_rim_a_hair_closes_is_cut`.

Two pieces between the same two vertices are one where the middle of each stands by the other, inside
its stretch (`tolerant::same_edge`). One middle does not say it: an edge a few tolerances long has its
middle by the end of every edge between its two vertices, the longest too. A file's rim 43 mm round is
left open by 1.6 nm and closed with an edge that long (CADGenBench 217); taken for one edge, used four
times by two faces, the two had every cut of the body refused, by a tool that touched nothing too. Nor
does the answer turn on which of the two is asked of the other.

## A piece merged into another edge keeps its own pcurve, carried

**Gate:** `swept_rings::the_full_turn_is_built_closed`,
`swept_rings::the_thin_tumbling_torus_is_built_closed`.

**A piece merged into another edge keeps its own pcurve, carried** (#942, `carried_pcurve`): where
an operand's edge has a polyline pcurve of its own (a double curve's chord on one leaf of a sweep's
sheet, drawn through the places its trace passes) and is merged into another's (the other leaf's
drawing, one curve in space), its pcurve's vertices are moved to the other's parameter of their
nearest points, a stretch that does not hold given its middle until it does; inverted onto the face
from the other's curve, the full turn's landed on the leaf past the fold, 1.3e-5 off. It holds where
the surface along it stands within a quarter of the tolerance of the other's curve, or the merge's
gap, at each stretch's quarters; else the inverse is read as before. The merge's gap is read at the
eighths of the piece and at each vertex of either polyline (they crowd where a drawing bends: the
full turn's two drawings part by 4.1e-6 within a ten-thousandth of an end, which the eighths read as
7.7e-7).

## A vertex is taken onto a given curve only within ON_CURVE tolerances

**Gate:** none yet.

A vertex is taken onto a given curve only within `ON_CURVE` tolerances (`points_on`: two sheets
meeting smoothly along their shared rail, the sine of their angle nought, took a vertex 3e-3 off
it).

## A vertex reaches an edge as far as its own edges were measured off

**Gate:** `grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`,
`grazed_walls::two_corners_a_merged_ones_gap_apart_stay_two`.

**A vertex cuts an edge it stands on within `ON_CURVE` tolerances, or within what it or an edge
ending at it was measured off and a tolerance, where that is farther** (`boolean`'s
`vertices_inside`, `tolerant::onto_edge`, #976). An edge standing a gap off its faces ends that far
off them, so a line laid along it on one of those faces passes its end by as much: a pocket's corner,
its edge measured 1.23e-6 off, stood 1.42e-6 from the line a groove's wall laid there, past the 1.2e-6
of `ON_CURVE`, and the line was not cut at it. The reach is measured, not a tolerance widened: a
vertex whose edges stand on their faces reaches no farther than before.

**It cuts an edge from that far and is never made one with an edge's end from it.** What a vertex was
measured off says where an edge passes it, not that another vertex is this one: two corners 1.83e-6
apart, one ending an edge measured 1.82e-6 off, were taken for one, and the two flat ends between them
coincided (a keyed bore's rim chamfered beside a flat, geomsolver's `curved_ends`). An end is
taken for a vertex within `ON_CURVE` tolerances of **the end of the edge's curve**, not of the corner
the edge ends at, which may stand off its curve: so two corners a little past `ON_CURVE` apart can
still be made one (1.27e-6 at a reach of 1.04e-6, `side` at 7 degrees). Measured to the corner
instead, six other drawings are refused.

## An operand's own corner cuts its own edge only where it stands on it

**Gate:** `corners_near_edges::a_loose_corner_leaves_its_own_bodys_edge_whole`.

What a vertex was measured off reaches the other operands' edges and the meetings laid, not an edge of an
operand it is itself a corner of (`vertices_inside`): the operand has the two apart, and there the reach
is `ON_CURVE` tolerances alone. A file's corner between two slivers, measured 1.8e-5 off, stood nearer
than that to a rim that passes it (CADGenBench 242). Any cut, by a tool that touched nothing too, split the
rim at it: two edges were left between the same two corners, which the export read as the solid touching
itself along a line, and a face passed one corner twice, which the reader refuses.

## A corner on a plane two operands share is on it for both, and is one corner

**Gate:** `grazed_walls::a_corner_on_a_plane_two_solids_share_is_one_corner`,
`grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`,
`grazed_walls::a_circles_two_halves_on_a_shared_plane_stay_two`,
`grazed_walls::two_corners_a_merged_ones_gap_apart_stay_two`.

**Where faces of two operands are read as one plane (`classed`), the steps after read what lies on it by
that, and not by distance from one of the two again** (`OnePlanes`, #976). Two planes are one where they
stand within `ON_CURVE` tolerances over the space their faces share, so a corner of one's stands that
much farther from the other's than it was itself measured off. For such a plane and one other surface or
two, with what the edges there were measured off, each reach is `ON_CURVE` tolerances past it:

- a vertex on both an edge's surfaces cuts the edge (`vertices_inside`);
- two vertices on the plane and the same two other surfaces are one corner (`OnePlanes::corners`);
- two pieces on the plane and the same other surface, between the same two vertices, are one edge, where
  one stands beside the other all along it, over the other's own stretch (`merged`).

A groove's wall drawn along the plane its pocket was clipped by was that plane, and one of the pocket's
corners stood 1.26 or 1.63 µm off the wall at a reach of 1.04 or 1.26: it cut nothing, or left two corners
beside each other, and with those made one, two edges between the same two corners (`side` at 7, 32, 58
and 83 degrees, "a shell of the arrangement is kept on one side of a plane and dropped on another"). All three are needed; the first two alone cure none of
the four.

**An operand's own two corners are two**, however loosely a file left the edges there: a low rib's feet, nearer
each other than an edge beside them stood off its face, were made one by a tool flush with the block's end
(`loose_corners::a_low_rib_keeps_its_two_corners`). **Nor are they joined through a third vertex**, each pair
allowed: the nearest pair is taken first, and one that would put two of an operand's corners in one group is
left out (`union_find::joined_apart`, `loose_corners::two_ribs_end_to_end_keep_both_their_feet`). Where none
would, the groups are those of every pair.

**The surfaces are what make this safe, not the reach.** Two corners as near each other that lie on
different surfaces stay two, a sliver's. On the same three they are two only where a line of the plane
crosses a round wall twice within that reach, and that is told by which way the three turn (the next section
but one). A circle's halves lie on the same two surfaces between the same two corners, and neither stands over the other's
stretch. It says nothing of two walls that are *not* read as one (`side` at 31 and 59
degrees, still refused).

## An edge on a plane two operands share crosses a face ending on it at the face's rim

**Gate:** `grazed_walls::an_edge_on_a_shared_plane_crosses_a_face_ending_there_on_its_rim`,
`grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`,
`loose_edges::a_loose_edge_ending_short_of_a_shared_wall_is_not_drawn_onto_its_rim`.

**Where an edge lying on a plane two operands share crosses the other's face just past its rim, and that
rim lies on the plane too, the crossing is on the rim** (`Arrangement::on_shared_rim`, #976), from `ON_CURVE`
tolerances past what the crossing stands off that plane (never more than the edge was measured off), and its
vertex is the rim's point there. It is the section
before this one's rule, asked where an edge is first met with a face: that a point is past a rim is read by
distance alone, and an edge measured 1.08 µm off its plane was past the rim at a reach of 1.02.

A pocket's upright edge stood so off the plane a groove's wall was drawn on, and the groove's floor ends on
that plane. At one of the pocket's two corners the crossing was dropped, the floor's rim ran on uncut, and two
walls lay on one plane beside it (`side` at 5, 19, 22, 68, 71 and 85 degrees as written, "faces 14 and 20 (a
plane and a plane) coincide along it"). A crossing past a rim on any other surface is past it still.

**The reach is the crossing's own height off the plane, not how loose its edge is** (#993). A crossing on the
plane meets the rim as two edges in one plane meet, and is no rim's for being near one. CADGenBench 238 has an
edge measured 5 µm off, its end on the shared plane and 0.08 µm short of a wall both solids have, beside a
corner of its own: drawn onto the rim that end was a second corner there, and the union was refused ("a
extrusion's pieces do not close"). An edge ending as far *past* such a wall is the next section's.

## An edge ending past what its own corner stands on crosses it at that corner

**Gate:** `loose_edges::a_loose_edge_ending_past_a_shared_wall_crosses_it_at_its_corner`,
`loose_edges::a_loose_edge_ending_short_of_a_shared_wall_is_not_drawn_onto_its_rim`.

**Where a loose edge's curve ends off its vertex, that vertex is on the face or the edge it crosses, and the
crossing is no farther from the curve's end than the end is from the vertex, over the sine the two cross at,
the crossing is the vertex** (`Arrangement::past_its_end`, #1755). The curve leaves its corner on one side of
the wall and its end stands on the other, so it comes back over the wall on its way out: the corner again, not
a second one. The sine is taken down to `LEANING`, as every reach for a loose edge is. It is read for a
crossing of a face and for a crossing of two edges along one face, of whichever edge the end is; an edge
ending within a tolerance of its vertices is crossed as it was.

Two slabs sharing a plane and a front wall, the lower's edge in that plane loose and ending 0.08 µm past the
wall, were refused ("a plane's pieces do not close"): the end's crossing stood beside the corner the wall's
rim already had there. So was one ending beside its corner along the wall. The rule covers an edge ending
short of the wall as well; the section before this one's reach stands for a crossing that is no end's.

## A corner on the same three walls is one corner, though none is one plane of two operands

**Gate:** `grazed_walls::a_corner_on_the_same_three_walls_is_one_corner`,
`grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`,
`grazed_walls::a_circles_two_halves_on_a_shared_plane_stay_two`,
`grazed_walls::a_line_in_and_out_of_a_round_wall_is_at_two_corners` (of the rule itself: the solids tried
that bring such a line to it, ribs whose rims a file left loose, come out the same with it or without),
`loose_corners::a_low_rib_keeps_its_two_corners`,
`side_by_side::two_edges_of_a_body_side_by_side_are_two`.

**Two vertices on the same three surfaces, from `ON_CURVE` tolerances past what the edges there were measured
off, are one corner where the three cross steeply at both and turn the same way round** (`ssi::cross_once`,
#976). Three surfaces crossing steeply have one point in common thereabouts, so two were laid for it. A line
may cross a round wall twice as near, in and out: there the three normals turn opposite ways, and the corners
stay two, those on a plane two operands share as well. Two of one operand's own are its own two, however near.
Steeply is `ssi::SHALLOW`: nearer tangent than that, being on all three says little of where.
Both stand on all three, within `ON_CURVE` tolerances: a loose edge's own vertex is cut into a meeting from
as far as its gap, 5e-3 in `loose_seams::a_cut_beside_a_loose_seam_is_right_or_refused`, and was joined to
the place a cut that far beside it crosses the edge; the cut was refused.

Two pieces between the same two vertices are then one edge, one running beside the other all along it over
the other's own stretch (`merged`):

- **on the same two surfaces, crossing steeply there**, as far apart as such a corner is one corner;
- **on one surface in common, no farther apart than the corners at their ends were joined across.** A plane's
  edge along a flat wall, and its edge along a round one all but tangent to that wall, stood 1.45 µm apart
  between corners 1.45 µm apart (`tan2` at 19 degrees, solved; so at 32).

A groove's round end drawn tangent to a pocket's side, both cut by the pocket's flat end and the groove's
floor, had its corner laid twice, 1.2 to 1.7 µm apart at reaches of 1.0 to 1.3, and the cut was refused
(`tan2` at 5 and 61 degrees as written; 19, 32 and 58, solved).

## A written Boolean refused is asked again to a finer tolerance

**Gate:** `grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`, the same at six decimals, and
at seven, where a groove drawn exactly tangent to a pocket touches itself still.

**A Boolean a body's statement writes, refused, is asked once more at a quarter of its
tolerance** (`boolean::combined_written`, `FINER`, #1785). Two walls standing from under one to a few micrometres
apart are about as far apart as the reaches the steps read them by (eight tolerances are 1.0 to 1.3 µm on a
plate 100 mm wide), so one step takes them for one wall and another for two, and the pieces do not fit. At a
quarter every reach is well under the gap, so all read two walls. The numbers a drawing gives are exact, so it
means the gap it leaves.

- **Only what is refused.** A Boolean that builds is never asked again, so none moves, a step of a body that
  built loosely included.
- **Only a boundary that did not come together** (`Kind::Failed`, `Kind::Open`). A solid touching itself to the
  tolerance (`Kind::NotManifold`) touches itself; no shape at all (`Impossible`) and a budget spent (`Stopped`)
  are answers.
- **Only where no operand is looser than this kernel's own joining leaves one**: every edge and vertex within
  twice the coarse reach of what it bounds. An edge says how far off it stands and is read by that at any
  tolerance (the pocket of `tan2` at 57 and 71 has one 1.3 and 1.4 µm off, from the step before), but a file's loose
  body is not read finer than it was made. Nor is one whose caller's own `floor` is over the size's tolerance.
- **What is built is checked to the finer tolerance**, and the refusal said is the first one's.
- **Not the kernel's own Booleans** (a round's fill, a sweep's pieces: `combined`, `combined_known`), which read a
  refusal as another road to take.

Of the 2,848 drawings of #976 (`grazed_walls`' four, each whole degree from 1 to 89, at four to seven decimals, as
written and solved) thirteen were refused before and two are now: `tan2` at 57 and 71 degrees to five decimals, as
written. Each drawing cut holds what its own rounded lines and arcs do to 3.4e-4 mm³ of 114,000, worked out with no
solid built. In the two the step before is what gives the gap away: the pocket's flat end is cut within 1.3 and 1.4 µm of
the ends of its round one, the two are joined, and the pocket's edges stand that far off its flat face. The
groove is refused beside them at every tolerance from twice to a sixteenth of the size's. Both are cut where the
pocket's own steps are made at a half of the tolerance or finer.

## A closed meeting lying within a vertex's reach all round is that vertex

**Gate:** `bored_block_grown::a_bore_grown_past_its_radius_is_measured_by_its_dimple`.

**A closed meeting lying within a vertex's reach all round is that vertex** (`Arrangement`'s face
pairs): where a closed meeting's one point taken onto it is a vertex and the meeting lies within
`ON_CURVE` tolerances of it everywhere, the faces touch at the vertex and no edge is laid. A plane
a tenth of a micrometre over the point where a spindle torus's sheets cross on its axis, its pole
(a bore's floor grown to a hair under the dimple of its rim's torus), met the torus in a circle as
small; the pole taken onto it, the edge laid from the pole round to the pole a hair off the
torus's degenerate edge left its pieces open ("a torus's pieces do not close").

## A vertex farther from a meeting's box than any reach is not on it

**Gate:** every arrangement's, by what it does not change; its cost the spiroid's
(`swept_smooth::the_spiroids_face_gear_is_hobbed_whole_however_its_worms_faces_are_parted`, slow).

**A vertex farther from a meeting's curve's box than any reach is not on it** (#1068,
`points_on`): read before the curve's inverse, which for a trace is a walk along it. The box is the
curve's own (`Curve::bounds` over its domain) grown by twice the widest reach a point of two
surfaces has (`on_meeting` at the least sine), read only for a curve whose box is exact, its poles'
hull or its trace's points grown by its sag — a B-spline, a trace, a circle or an ellipse. A line runs
on without end, and a sheet's cut by a plane is boxed by samples of its ruling, which miss where that
ruling runs nearly parallel to the plane: a frustum screwed across a ring held a vertex of its cut
0.8 below its box. The blank a plug's thirty copies are cut from holds every copy's crossings on each
of its faces, and each copy's meeting with it inverted all of them: 11.6 s of the cut's 22.

## A metered arrangement traces its meetings on every core, in order only where its budget stops it

**Gate:** `kernel_error::a_metered_boolean_traces_as_an_unmetered_one_and_stops_where_it_always_does`.

**The traced meetings of every two surfaces are read on every core before the pairs are laid in
order, under a budget too** (#1068, `meetings`): each two surfaces' pairs traced in the order the
pairs are laid, each knowing the curves its predecessors traced, from no warm start, so the
arrangement is the same however they were shared out. Under a meter they are read so, and only where
the meter stops them is it put back where it stood (`Meter::mark`, `restore`) and the pairs traced as
they are laid, one after another — `util::par::map_in_order`'s rule — so a build its budget refuses
stops where it always does. Read in order under every meter, the spiroid's plug, built through
`sweeps::cut_from`, traced on one core: 33 s of its trim's Boolean, 9 on four. So are the proofs
that two nets lie apart (`separated_nets`), one for every two nets, and the crossings of an edge
lying along a face with the face's own edges (`crossings_within`, `query::enclosed_within`): each
reads its two alone, and they are laid in the order they were.

## An edge of a face a hair off the other's crosses it where it does, not where it comes near

**Gate:** `near_axis::leaning_cylinders_are_met_at_every_offset`,
`near_axis::cones_a_hair_apart_are_met_at_every_offset`,
`near_axis::toruses_a_hair_apart_are_met_at_every_offset`,
`near_axis::a_torus_leaning_about_its_own_centre_is_met`.

**Where two faces' surfaces are a hair off one another (`Shared::branches`, #1973), the tolerance is a way
along the edge**: the two part by it over a millimetre and more. What is read within the tolerance elsewhere
is read here by what crosses.

- **An edge of the one is read against the other to a part of the tolerance** (`SHARP`), and its crossing is
  its end only within a vertex's reach of it in space. Read to the tolerance a rim seven tolerances deep was
  a touch half way between its two crossings.
- **Where the edge runs flatter than that, it crosses where it crosses a branch** (`across_branch`): a torus
  leaning about its own centre carries its equator along itself, 1e-11 off the other.
- **Two edges crossing one branch beside one another cross it at one vertex** (`crossing_beside`), where each
  passes within a vertex's reach of it and the branch runs along the edge between: two rods' seams.
- **A branch is taken only through a crossing read for itself, or within a vertex's reach** (`struck`): the
  reach two surfaces crossing at a small sine widen is, here, as long as the face.
- **A span laid along a face's rim is cut where the other face's edge crosses it**, though that crossing was
  read off the face (`dropped_on`): the span is taken for the rim it is beside. Left whole, a torus united
  with its seat was closed and wrong.
- **A strip between a branch and a rim has the side its way in from the branch says** (`side_of_meeting`):
  the branch is proved, as a closed form's curve is. And **the ways in at a proved branch order the faces
  round it** (`Complex::crossed`), no step in asked: a curve within the tolerance of both may stand a
  millimetre along them from where they cross.

## An edge is read against a known meeting by one rule

**Gate:** `arrangement::a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search`,
`brep::a_cap_in_a_plane_a_torus_touches_round_a_circle_meets_it_on_that_circle`,
`cylinders_touching::rods_resting_on_one_another_are_known_to_meet_at_their_touch`,
`swept_closed::a_tetrahedron_screwed_is_built_to_the_benchs_measures`.

**An edge is read against a known meeting by one rule** (#990, `Arrangement::known`,
`meeting::Shared::known`, `on_known`): it lies in each of its own faces' surfaces, so it meets
another operand's surface only where one of those meets that surface. Where a face of its own lies
on that very surface, the edge lies along it (a rolled fill's crease, a fitted meeting of a sphere
and a cylinder, against the cylinder a ring's cap lies on). Else the meetings of its faces with that
surface that are known — given, with the points the two are given to touch at, or found in closed
form, whatever the other faces it bounds do — are where it meets it: where it crosses their curves,
all along one it lies along, or through a touch given. Where every one of those crossings is read in
closed form (an edge and a meeting's curve both lines or circles, `query::curve_curve`; a tangency
among the crossings, and a meeting's line running on without end) that is the reading, with no
search; the search would read a double root it cannot settle at the kernel's tolerance (a fill's cap
in the plane of a vane's end, which the next fill's torus touches round its contact circle: "read
more boxes than any search may"), and a touch it did settle was placed only to the square root of
the tolerance. Where any other crossing is read — a meeting's curve that
is a plane's cut of a screwed sheet in closed form (`cut_crossings`: a line in the cut's plane as two
curves on that plane cross, `query::crossings_in`; any other line where it meets the plane, if that
point lies on the cut; a helix or a cut of a sheet of the screw where their rules agree,
`query::screwed_crossings`), else sampled (`meeting::crossings`) — the search is read first, and
each of its roots taken onto the crossing nearest it (a crossing of two curves all but tangent — a
rim crossing a path near a fold of its contact — the search settles where the sampled polish misses
it), or read off the crossings alone where the search is refused (a swept sheet's rail leaves the
tool posed at its end tangent to it). Where every meeting read is given, it is the whole of what the
edge meets the surface on, and the stretches near its curves are read along the edge, not searched
(#880 N4, `signed_roots`): the surface's implicit at `SIGNED_READS` places along each, each change
of its sign a crossing halved to the edge's rounding, and a least of its size between two places of
one sign, standing within the reach of a curve of the meeting, a touch. The search there read boxes
along a swept sheet's rail on a family's exact sheet, near where the rail crosses a cut at a shallow
angle, up to five seconds an edge (the tapered thread's whole turn: its arrangement's edges 153 s
before, 129 s after). Sampled, the 236 cuts' crossings of brep-bench's
swept/tetrahedron-screwed were more than half its arrangement's edges' time, the solid the same
either way.

**An edge lies on every surface it is given on** (#880 N4, `meeting::Shared::given_holding`):
beside its own faces' surfaces, on each surface whose given meeting with one of those has the
edge's own curve among its curves — the same curve, by construction, not one read within a
tolerance of it — and it meets another operand's surface also where that surface's given meeting
with this one crosses it; where this one is that very surface, the edge lies along it. A swept
sheet's rim carried onto the face of the tool posed at the start, given as their meeting, crossed a
fan there where the posed face's given cut with that fan crosses it. The sheet and the fan were
given apart — their meeting bounds nothing — and no vertex was laid at the crossing. The walk round
the posed face then closed in one cycle holding the buried side and the bounding side both ("a
piece of a blend is off the boundary at one point and the boundary at another"; the tapered thread
turned once in mesh, whose kernel test is to be this rule's gate).

A closed form meeting in no curve is no knowledge of it: it leaves out a point the two touch at,
which the edge may pass (`a_cap_in_a_plane_a_torus_touches_round_a_circle_meets_it_on_that_circle`).
So a drum's rim, touching a channel's walls at two points, is read with nothing given off its top's
meeting with each wall — the ruling through the point, which the rim touches there — each touch a
vertex, where until #962 the search was refused
(`arrangement::a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search`).

## A sampled crossing the search left is a root still

**Gate:** `swept_closed::a_box_screwed_inside_a_tilted_rod_is_the_tunnel_turned`,
`swept_closed::the_tilted_tunnel_an_ulp_moved_and_turned_a_little_more`.

**A sampled crossing the search left is a root still** (`with_crossings`, #880): a crossing the
polish landed within `ON_CURVE` tolerances of the meeting, inside both stretches, is a point of the
edge on the surface whatever the search read, and is kept where no root stands within `onto`'s reach
of it — a touch is a double root, which no search proves by a change of sign. The seam of the
cylinder a screwed box's inner face's contact line sweeps, crossed by the helix the sheet of that
face's lower edge touches it along, a turn apart three times: the search read the middle one, the
helix was laid across the seam twice with no vertex there, and the face's pieces either side of the
seam were spliced into one whose second loop turned the wrong way (brep-bench's
`swept/box-screwed-inside-a-tilted-rod`, its seam an eighth of a turn past the first contact;
untilted, the seam stands on it; gates
`swept_closed::a_box_screwed_inside_a_tilted_rod_is_the_tunnel_turned` and
`the_tilted_tunnel_an_ulp_moved_and_turned_a_little_more`, slow tier).

## An edge is searched only near a known meeting, and not where it crosses a given one steeply

**Gate:** `arrangement::an_edge_crossing_a_given_meeting_steeply_is_read_off_it_with_no_search`.

**An edge is searched only near a known meeting, and not where it crosses a given one steeply**
(#1077, `on_known`, `meeting::near`, `STEEP`): it meets the other surface only on the meeting, so where a
curve of it is sampled, the search reads the edge only where it comes near that curve — its
chords within the reach and a chord of either curve of one of the curve's, sampled as
`meeting::crossings` samples (`crossings_near`), grown by a chord either side — or passes a touch
given. Where the meeting was **given** (`Met::On`'s flag: the caller's word that its curves are the
whole of it, exact), a stretch where the polish found the edge crossing the curve at a sine of a
tenth or more is read off that crossing and not searched: two crossings within those few chords
would turn the curve through more than its chords are sampled to bend. A meeting the kernel traced
itself keeps the search there: a trace across a net folded just past its face may leave a branch
or a crossing the search finds (`patch_layers::a_patch_over_a_near_layer_is_pierced`, and four
screwed solids of `swept_closed`, failed without it). A search finding nothing is the whole reading
(no crossing at all) only where it read every crossing's place — no crossing was settled steeply
and none read in closed form. The search over the whole edge was what the tapered thread's whole
turn spent most of its arrangement on — its rails, rims and fans read against the family sheets,
each a contact solved anew at every point the search asked: 377 of 470 core-seconds, 122 of 264
with this rule.

## A known meeting is sampled once for all the edges read against it

**Gate:** `arrangement::a_given_meeting_is_sampled_once_for_all_the_edges_read_against_it`.

**A curve of a known meeting is sampled once in an arrangement** (#1041, `meeting::Chorded`,
`Samplings`): its points, its longest chord, the hierarchy of its chords' boxes and each chord's sag
are the curve's and its stretch's alone, so they are kept with the face it was given with and handed
to every edge read against it; an edge's own samples serve every curve it is read against. A line is
sampled for each edge, its stretch the edge's shadow on it. What is read off the samples does not
change with who sampled them. (Every rim of a swept strip is read against the same few meetings: a
hypoid gear's trim reads 7,300 rims against family sheets, and sampling the meetings again for each
was half of what a rim cost.)

## An end of an edge on a known meeting is read there by construction

**Gate:**
`arrangement::an_edge_leaving_a_point_of_a_given_meeting_and_hugging_the_face_is_read_at_its_end`.

**An end on the meeting is read there by construction** (#942, the ring's ends kept): where an end
of the edge lies on one of the known curves and the edge runs on from it within `ON_CURVE`
tolerances of the surface, that run is the touch `at_its_ends` would read at the end — read there,
and the search reads only the rest of the edge, from where it first stands off by more (a
transversal crossing at the end is no touch: its run is shorter than the step a touch is read
across).

## An edge's crossing beside its end is the end only where the meeting passes the end

**Gate:** `raster_moves::a_slide_crossing_the_last_ones_wall_beside_its_corner_is_cut`,
`near_spheres::a_ball_sunk_sideways_has_its_seam_and_its_pole_at_every_depth`,
`meeting::a_leaning_rim_is_cut_to_its_round_past_a_vertex_on_its_contact`.

An edge lies in each of its own faces, so where it meets a surface it is on each one's meeting with
it, and a meeting found in closed form takes a vertex only from within `ON_CURVE` tolerances.
`at_its_ends` reads a root at the edge's end where the edge hugs the surface between the two: but
**where the edge crosses the surface clear of its end (`Tol::clear`), at a point on every one of its
faces' meetings, and the end is off one of them, the crossing is the vertex** (#711). Two half
cylinders of one radius a degree apart cross 1e-3 from where the first leaves the stock's top, and the
corner there stands 7e-7 off the second. Read at the corner, the crossing gave the edge a vertex the
top's meeting took and the cylinder's own did not; that one ran on past the top and left a slit. A
crossing within `clear` of a corner is the corner: the two are one place to every phase after, and the
meeting of the third face there takes the vertex.

**Within `clear` too, the crossing is the vertex where nothing takes one at the end** (#1978): the end is off
every one of the edge's faces' meetings, or no face comes to it but the edge's own. A hollow's seam crosses
the ball sunk `k` tolerances aslant into it `k/√2` from the seam's foot at the rim, the rim crosses it as near,
and the circle the two balls meet in passes that foot `k/2` away. Read at the foot, the circle had no vertex
from 16 tolerances, where it leaves `on_curve`, to 90, where the crossing is `clear`: its piece was closed
about the ball's pole with no seam and no edge there, its pcurve leaping a turn, or the cut was refused.
Taken so at a corner as well, a plate's strips leaning 1e-5 did not unite in every order
(`brep_coincident::strips_crossing_a_plates_true_edges_unite_in_every_order`).

**Two faces that cross beside such an edge are ordered by where they stand at it**
(`complex::crossed_beside`): the short edge between the corner and the crossing is one with the top's
meeting, 3e-7 off one of the two cylinders, which leave it 1.2e-4 apart and cross again 2.4e-3 in,
along the edge of both that leaves its end. Which comes first round it is read before that crossing.
Their ways alone give the order past it, and two cells were joined.

**An edge that runs on out of the other is no crossing**: a round touches its wall along one curve,
and where a vertex parts it, the next piece leaves the end as the edge arrives, to the sine an edge's
direction is known to over the length the order is read in, `on_curve` over `clear`, an eighth
(`meeting::a_leaning_rim_is_cut_to_its_round_past_a_vertex_on_its_contact`). Taken for a crossing, a
torus 2e-11 off the cylinder it touches was ordered round their contact a tolerance's reach in, where
the gap turns a way by more than the torus's curve does, and the rim's cut was refused.
What that sine gives up: a contact ending where a true crossing begins tangent to it (faces whose gap
goes as `y·(y − x²)`, the edge along `y = 0`) is read as if nothing crossed beside it. None is known.

## A run of an edge along a known meeting is read there by construction

**Gate:** `arrangement::an_edge_running_along_a_given_meeting_for_a_stretch_is_cut_at_its_ends`.

**A run along the meeting is read there by construction too** (`run_along`): where one of the known
curves lies along the edge all its length — its ends and fifteen points between within `ON_CURVE`
tolerances of the edge, their feet running one way along it — the stretch of the edge between its
ends' feet runs along the surface: its ends are the edge's roots there, that curve gives no
crossing, and the search reads only what the runs leave, each piece from where it stands off the
surface (an end of a run is a point of the meeting, so read as an end of the edge on it is). Where
every other curve's crossings are closed forms, nothing is searched. The search proves such a run
only piece by piece, each piece no longer than its mean-value bound allows (the square root of the
tolerance over the curvature): the bull-nose carried along a spline, its mill's top rim — a circle
closed at a seam the meeting misses — running along its sheet's start rim for half a turn, was read
for 37 s of the cores' time, and is now read with no search
(`arrangement::an_edge_running_along_a_given_meeting_for_a_stretch_is_cut_at_its_ends`, a drum's rim
along a quarter given as its meeting with a cone flaring from it, cut at the quarter's ends to the
rounding).

## Where two surfaces touch along an operand's own edge, that edge is their meeting there

**Gate:** `tangent_rounded::a_boss_on_a_lobe_its_blends_miss_being_tangent_to_builds`.

Two arcs drawn through points kept to five decimals are tangent but for that rounding: they cross at
their joint at a microradian and again micrometres on, a lens thinner than the tolerance between, or
pass a hair apart. That contact is a double root, which the surfaces alone place only to the band
they stay within the tolerance of each other over, while the joint's edge, which both faces end on,
places it. So where another operand has a face on either surface, `Arrangement::seamed` settles their
meeting on the edge's own curve before any phase asks (`Shared::settle`): what their closed form
finds beside the edge, the two nowhere past `ON_CURVE` tolerances apart between, is that edge, and a
crossing past such a lens is another and stays. An edge drawn in the plane of a face it lies along
crosses the joint's other arc there too (`on_settled`). Every phase then reads one line, bit for bit
(#976, and #711 of a touch along an edge). Found by each phase for itself and matched by distance, it
was laid a second time a few micrometres from the joint, and the two faces round it had no order: a
boss on a lobe of a blended outline, refused at five decimals and built at seven.

**So too where a straight edge bounds one of the two surfaces alone** and lies on the other, another
operand's: a groove's side, tangent to a pocket's end, touches the pocket's wall at the groove's own
corner on it, not six micrometres along where the plane and the cylinder come nearest. **And an edge
crossing a face's surface beside such an edge crosses it there** (`on_settled`): the pocket's rim
meets the groove's side where the plate's top cuts that side, a line crossing the rim's circle at the
corner and again 22 micrometres on, and a second vertex laid there left both walls standing on an edge
too short to order them round (`grazed_walls::`, below). **Each of their meeting's
curves is settled so, on an edge of its own** (`grazed_walls::two_walls_crossing_at_two_corners_meet_at_both`):
two round walls crossing a few micrometres deep meet in two lines, and the clipped pocket's two
corners stand beside one each. The first alone settled, the groove's wall passed through that corner
and by the other, and the strip between the two did not close. A touch no operand has an edge at (a plane
grazing the middle of a round wall) is not placed by this: the surfaces' closed form places it
(intersection.md, "A wall touches a plane or another wall at the reach an edge lies on it at"). Of a
circle it does not hold: a torus of a tube 4 mm round stands within that reach of the plane it lies on
over a micrometre either side of the circle they touch in, wider than a pinhole's own circle is
(`bored_block_grown::a_bore_small_or_shallow_beside_its_growth_is_measured`).

## An edge off its own face is read off it as far everywhere

**Gate:** `grazed_walls::the_four_drawings_of_the_issue_are_cut`,
`grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`.

**An edge known to lie off its own faces by more than the tolerance (its own, `Edge::tol`) carries
that reach into each rule that asks where it is** (#976, and #711's "a crossing is on the meeting by
construction"): where it crosses another operand's face, that face's meetings with its own faces pass
through the crossing out to it (`points_on`, `Crossings::off`), and a meeting laid between the same
two vertices is that edge out to it (`tolerant::same_edge`). A pocket clipped by a plane through its
own drawn corner has that corner's edge 1.39e-6 off the plane and says so; cut from its plate, read to
1.3e-7, the corner was found on the plate's top, no meeting of the clip's face passed within eight
tolerances of it, and the face went uncut.

**But its crossing is taken to its own end at the arrangement's tolerance, not its own**
(`at_its_ends`): the edges along the two walls that cross there are each read at the arrangement's.
A groove's round end passes that pocket's corner 1.4e-6 along the corner's edge, some ten tolerances.
At the groove's floor the end's circle crossed the clip there, a point of its own; at the plate's top
the clip's edge, taken to its end from eight times the 1.2e-6 it was measured at, crossed it at the
corner. The strip between was closed at its foot and open at its top, and "a plane's pieces do not
close".

## An edge of a face read as one surface with another lies off that other as far as the two stand apart

**Gate:** `grazed_walls::the_four_drawings_of_the_issue_are_cut`; an edge laid along another's face,
`raster_moves::a_ball_mill_turning_a_tenth_of_a_degree_is_cut_move_by_move`.

**Where an edge of one face bounds a piece of another face taken for one surface with it, how far it
stands off that other face is measured, and the edge says so** (`off_shared`, #976). Two faces within
`ON_CURVE` tolerances of each other are one surface (`classed`): no meeting is laid between them and no
second edge is merged into the first, so nothing else measures it. A groove's side 0.7 µm off the
plane its pocket was clipped by was that plane, the pocket's corner bounded the side too, 1.9e-6 off
it, and the solid failed its own check. The measure is of the geometry, taken at nine places along the
edge, and none past the edge's own gap and that reach together is recorded: an edge farther off than
the rule allows still fails the check.

**An edge laid along another solid's face is measured alike** (`Crossings::along_face`, #931), whatever
that face's surface: it is laid where it stands within the same reach. Two slides of a mill turning by
0.03° leave the line the second's wall parts from its tool's by 4e-7 off the first's wall, three
tolerances, and it parts that wall in two.

## Two fits of one shallow meeting are one edge as far as its faces can tell them apart

**Gate:** `shallow_edges::a_shared_ridge_of_a_shallow_bend_is_one_edge_where_its_faces_cannot_tell`,
`shallow_edges::a_gap_its_faces_can_tell_is_not_closed_over`.

Two pieces between the same two vertices are one edge where the middle of each stands off the other by
no more than `ON_CURVE` tolerances (`same_edge`). Past that they are one where the middle of either
stands within the tolerance `tol` of **both faces the other lies between**, and off the other by no more
than

    min(2 tol / sin θ, CLEAR tol),   θ the angle those two faces cross at there, sin θ ≥ SHALLOW

(`lean_apart`): a point within `tol` of both faces stands off their meeting by up to `tol / sin θ`, and
so does each of two fits of it. A curve off either face by more than `tol` is another edge, however near:
the strip between the two is a sliver the faces tell. Under `SHALLOW` nothing is added, since near
tangent, standing on both faces is not standing on their meeting. The edge kept records how far the
other stood from it, as any merged edge does. (Benchy's `band` held the meeting of its bow with a
cylinder, crossing at 5°, as two fits 8.3 tolerances apart along the cylinder, each under one off both faces. They were laid as two
edges, and the cut was refused in one order of its statements and not in another, #1350.)

## Two crossings of a surface the edge leaves between are two

**Gate:** `grown_over_an_edge::a_boss_leaning_a_hair_short_of_square_is_grown`,
`grown_over_an_edge::a_boss_leaning_a_hair_past_square_is_grown`,
`grown_over_an_edge::a_boss_whose_touch_passes_the_corner_of_the_wall_is_grown`.

**Two crossings of a surface by one edge are two where the edge leaves the surface by more than the
tolerance between them** (#1950, `Arrangement::leaves`), however near they stand and however near the
edge stays: it goes out through the surface at one and back at the other. Under the tolerance they are
one. That is read along the edge, and no distance between the two decides it. A boss of radius 4
leaning `δ` in 20 off square to the edge its foot crosses has its seam rise off the wall that foot
sweeps and come back, 9 tolerances off at 0.12 and one at 0.04 (it goes as `δ²`), between the seam's
foot and where the wall's other meeting with the boss crosses it. So:

- a flat root beside an exact crossing stays its own (`flat_roots`), and so does a root beside the
  edge's end (`at_its_ends`);
- a saddle's touch is between the two crossings only where it is neither (`at_a_saddle`);
- a meeting's curve that passes one of the two within `ON_CURVE` tolerances takes the other from no
  farther, whatever the angle the surfaces meet at there (`points_on`);
- a touch, or the end of a traced branch, beside the edge's end is that end where the edge keeps
  within `Tol::both` of the other surface as far as it stands from it, and the edge has no second
  crossing (`at_an_end`). A second crossing counts where the edge leaves the end as steeply as it comes
  to that one: through a touch it leaves as the square.

**A meeting lies along an edge only where its feet run along it** (`along_an_edge`): beside a touch the
reach of a vertex is no bound, and a curve shorter than it stands within it of every edge there. From
the touch to the corner of the wall, 0.0065 along the wall's foot, one was taken for the wall's side,
square to it.

**A traced meeting no longer than the tolerance is a point, and lays no edge**: which way it runs is
rounding. Gate `cone_points::a_lemons_tip_on_the_cone_an_edges_normals_sweep_is_a_point`. Two faces
meeting at a corner alone are marched from that vertex back to it. Two balls with a lemon between them,
cut by the wedge the normals along an edge of a Meissner body sweep, had such a meeting 2e-14 long,
read against an edge by the two's rounding, and were refused, "two of its cells joined round an edge".

## Two crossings either side of a saddle are the touch between them

**Gate:** `pokes::a_rings_inner_side_a_few_tolerances_through_a_cubes_walls_is_cut`.

**Two crossings either side of a saddle are the touch between them** (#711, `boolean::at_a_saddle`).
Two surfaces that touch at a saddle a few tolerances through, within the reach a touch is found in, are
traced as meeting there: their branches cross at that point. An edge of one passing it crosses the
other a little to either side, and no traced curve runs through either crossing. A ring's inner side
five tolerances through a wall had its seam cut 7e-4 above the touch and below it, and was refused, "a
torus's pieces do not close". Where the edge stands within `ON_CURVE` tolerances of the surface all the
way between the two crossings, and the touch lies on it between them, they are read as the touch. Only
a saddle's: round a touch the two rest on one another at, what they meet along is a curve of its own,
which the edge crosses. And only where the two surfaces' meeting is traced: one known in closed form
says itself where the edge crosses it.

**Not yet**: a ring 12 tolerances through a cube's edge is refused, "two of its cells joined round an
edge".

## A touch run reaching an edge's own end is that end

**Gate:** `threads::a_thread_is_cut_through_its_axis_however_many_turns_it_has`,
`even_steps::a_rim_waving_about_a_bore_crosses_it`, for what is no such run.

**A touch run reaching an edge's own end is that end** (`at_its_ends`): a root the edge reaches from
its nearer end within `ON_CURVE` tolerances of the surface all the way is read there, a touch (a
swept sheet's rail leaves the pose it starts on tangent to it, and the run's far end was read as a
vertex of its own).

Whether an edge lies on a surface or a known meeting all the way is read at places the curve itself says
are enough (`Curve::places`), here, before any search (`query::along`), and where it is asked of an edge
beside a meeting. A spline's each span is a polynomial of its degree `p` over its weight, so it meets an
algebraic surface of degree `n` in at most `p n` points or lies on it, and is read at one more, and at the whole's
sixteenths too (within a reach of the surface at a few places, a curve may leave it between them; and a
surface with no degree says nothing, so of one the curve is read besides between the surface's own marks along
it, `query::places_on`: an arc has no marks to say that a wall waves about it, and one bored through a rim of
thirty-two waves lost its middle crossing to its end). Even steps along the whole are one place of a helix's turn at some number of turns: a
thread of sixteen, or sixty-four, cut through its axis from where it starts was taken to lie in the plane,
or lost the crossing sixteen turns from its end (CADGenBench 238 in its middle plane).

## A Boolean is the selection with no other road, and the arrangement holds what the pairwise Boolean never met

**Gate:** `arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`.

**A Boolean is the selection, with no other road**: a shell kept on one side and dropped on another
is refused (two cells joined round an edge), where each face was once kept by its own sides; the
fifteen round cases that took that road did so because a fitted round leaves the edge some 1e-5 off
the face it is tangent to, which `TANGENT` now reads as tangent. Every Boolean of the suite gives
the same result through it as before (the agreement gate: the whole fast suite). What the
arrangement holds that the pairwise Boolean never met: a cycle of a face's pieces whose outline is
coarser than it is wide has its side read along its curves (`fine_area`, a cusp-thin strip between
two curves tangent at its end); a meeting off either surface's patch is not laid (a hyperboloid's
rulings past its heights, which a revolution's inverse puts on its rim); a traced meeting along an
edge either face has is that edge (`along_an_edge`); two meetings crossing on a face with no closed
form for it are crossed by search (`meeting::crossings`: polished from each curve's own ends first,
where an end on the other curve is the meeting exactly, then from chords standing within reach and
their sags, where they may cross within those or stand at a least of the chords' distance — #780 C2,
whose contact ruling's foot a polish from chords crawled toward along two tangent curves and stopped
4e-4 short of, after three thousand polishes; each polish alternating feet, then Gauss–Newton on
`a(s) − b(t)` over both parameters, which closes in at a shallow crossing where alternating feet
gain only `cos² θ` a step — #1034, a trace setting out from a touch beside a pipe's rail, its polish
stopped 2e-3 along it from its start and cut there, the ball-end mill screwed then missing a cell)
and the point polished onto all three surfaces (`shared_point`); and a cell too thin to mesh is read
inside at its faces' points stepped in (`Complex::inside_points`).

## Two parallel edges leaving one vertex are ordered from the vertex they share

**Gate:** `grazed_walls::a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut`.

**Ways out of a node still one to rounding (`part::ALIGNED`) at the farthest they are read are read
from the node they share, half way along the shortest of them** (`boolean::pieces_of_face`, #976).
Two parallel edges a hair apart, their ends there merged into one vertex, agree at every length while
each is read from its own end: the walk took either, and the face's pieces did not close. From the
one node each turns to the side it stands on. Ways that part at any length read before are ordered as
they were.

## A face's pieces are ordered by their curvature where they leave a point tangent

**Gate:** `brep::a_face_rounded_from_both_edges_short_of_its_middle_keeps_a_sliver`,
`swept_closed::the_drawn_ball_end_mills_pipe_beside_its_screwed_side_is_arranged_at_every_lead`.

**A face's pieces are ordered by their curvature where they leave a point tangent**
(`boolean::pieces_of_face`): each half's way out of a node is read a ten-thousandth along its own
length, and where two of the ways there agree within `TANGENT_TIE` (a thousandth of a radian, what a
step along an arc turns its chord) they are read again at one length along each — first where a
tolerance's lean (`4 tol / δ`) turns a way by the tie itself, `δ = 4 tol / TANGENT_TIE`, no more
than a quarter of the shortest of those tied (#942 F6; nearer the node no reading parts two ways the
tie holds as one), and ten times on while they still agree — each half's chord to its point that far
from the node, the part of its way there found by halving (a curve's parameter runs at no one speed:
a trace's counts its points, which crowd where it sets out, and two probes of its parameter there,
extrapolated to that length, once read a way 80 radians off, #791) — so two arcs touching there part
by their curvature, where an arc of five times another's radius and length read alike to rounding (a
drum at its end pose and the cylinders its generators turn into, in a plane square to the turn); and
a fitted round's own small lean off tangent, read at the scale the face is drawn at, does not rule
(`brep::a_face_rounded_from_both_edges_short_of_its_middle_keeps_a_sliver`). A fitted half's first
reading is held tied the wider by what a tolerance's lean turns it at the length it was read at
(`4 tol` over the chord a ten-thousandth along, the two readings' leans added), off a fold: a cut
1.3e-3 long reaching the tapered thread's start-pose corner tangent to the face's side, read 1.3e-7
along, stood a hair past `TANGENT_TIE` on the wrong side of the side read 1e-3 along, and both
took one way on (#880). An exact curve's way is its own however near the node it is read (a
blend's parameter lines 1.6e-4 long, read 1.6e-8 along, would lean 24 radians), and a pole's is
read in the parameters.

## Where a closed form's traced pieces end on one another, each end is laid as a point on both

**Gate:** none yet.

Where a closed form's traced pieces end on one another (a branch on its coincidence circle), each
end is laid as a point on both (`boolean`'s `ends_on_one_another`), which no crossing of two curves
finds.

## A traced branch's open end on an edge lying in the other surface is a vertex of it

**Gate:** `spline_bands::a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met`,
`touch_curves::a_vault_cut_at_and_below_its_crown_is_the_vault_less_its_segment`.

**An open end of a traced branch is laid as a vertex of the edge it ends on where that edge, of
either face, lies in the other surface** (#1154 item 6, `boolean`'s `Ssi::Traced` arm): no crossing
of an edge with a face finds such a point, the edge lying in the face. An end standing off both
faces' edges but within the touches' spread (`8·sqrt(tol·size)`) of one lying in both surfaces is
first carried onto the touch along that edge (`end_on_touch`): where the touch read at the end's
foot has a branch along the edge, the root of `(n_a × n_b) · c'/|c'|` along it is bracketed in
windows growing from the spread (`touch_on_edge`), and the curve's end pole put there. An end on an
edge crossing the other surface is that crossing's, found by the edges' search, and is not laid
again: a vault cut a hair under its crown, its meeting read as one curve along the crown, ended on
the end caps' arcs beside the two crossings and the pieces did not close. A periodic band's marched
branch ended 2.7e-6 off the edge it arrived along — a strip the normals of a moved face sweep from
its edge, tangent to the wall that edge bounds where the wall's plan turns — and its piece was kept
on one side of the edge and dropped on the other.

## A face's walk ending on a closed net's seam takes the side it came from

**Gate:** `spline_bands::a_band_round_a_periodic_plan_shrunk_is_its_operands_shrunk_and_met`.

**A face's walk ending on the seam of a net closed round with no period takes the side it came
from** (#1154 item 6, `FaceCut::internal`'s `walk`): where a parameter with no period ends within
`PARAM_SLACK` of either end of the surface's domain, and the two sides are one point in space, the
walk's end takes the side nearer its last point. An offset of a periodic spline extrusion keeps no
period of its own, and its pieces' walks leapt across the seam (`a offset has a hole in no piece`).

## An open sheet reaching past the domain is an operand of arrangement_within as a solid is

**Gate:** `swept_closed::two_sheets_meeting_a_cylinder_in_one_helix_split_it_once`.

An open sheet reaching past the domain is an operand of `arrangement_within` as a solid is, its
pieces within the domain parting cells.

## The closed swept solid is one arrangement and one selection, and so is a sweep cut from a blank

**Gate:** `swept_closed::a_bar_slid_along_a_block_cuts_a_groove_on_one_arrangement`,
`arrangement::three_blocks_arranged_at_once_are_their_booleans_in_turn`,
`arrangement::every_cells_membership_is_its_points_against_each_operand`,
`arrangement::the_arrangement_is_the_same_in_any_order_of_its_operands`.

**The closed swept solid is one arrangement and one selection, and so is a sweep cut from a blank**
(`swept::closed`, `graph::cut_from`: the blank the domain, its cells kept where they are not
swept; docs/contract/generating.md); `arrangement::three_blocks_arranged_at_once_…`,
`every_cells_membership_…`, `the_arrangement_is_the_same_in_any_order_…` and
`coincident_faces_are_one_face_…` are its own.

## An arrangement may be met within a reach, so a cut from a blank costs the sweep's, not the blank's

**Gate:** in the solver's suite
`screwed_copies::a_turned_copy_of_a_screwed_slot_is_cut_as_the_first`.

**What a cut from a blank costs is the sweep's, not the blank's** (#847). An arrangement may be met
within a reach (`arrangement_reached`, its operand 1): the operands after it are left out wherever
they lie outside it, each piece read against the reach — a box — before the domain, and the pieces
read across the cores.

## Two meetings lying along one another on a face cross nowhere and are not searched for crossings

**Gate:** `screwed_copies::two_meetings_lying_along_one_helix_are_read_as_one_curve`.

Two meetings lying along one another on a face (a screwed level edge's sheet touching the cylinder
its foot runs on along the foot's helix, which a second sheet meets the cylinder along too) cross
nowhere, and are not searched for crossings (`along_one_another`: every point of one within
`ON_CURVE` tolerances of the other — the reach at which a vertex cuts an edge it lies inside and two
edges along one curve are one, which then join them — over more than that reach), where every pair
of their chords had been cut — hundreds of vertices along one helix
(`screwed_copies::two_meetings_lying_along_one_helix_are_read_as_one_curve`).

## A selection's edges a healed meeting cut are one again

**Gate:** in the solver's suite `screwed_copies::one_screwed_slot_leaves_the_tubes_edges_whole`.

A selection's edges a healed meeting cut are one again (`rejoined`): two pieces of one curve, end to
end at a vertex no other edge reaches and walked one after the other by every face using them (a
seam's two uses in one loop too), are one edge, the vertex and the sliver beside a true corner gone.

## A Boolean's traced meetings are read on every core before its face pairs are laid in order

**Gate:** `brep_offset::a_solid_is_the_same_bits_on_one_core_as_on_many`.

A Boolean's traced meetings (`ssi::Traced`) are read on every core before its face pairs are laid in
order: each two surfaces' pairs traced in their order, each knowing what its predecessors traced,
from no warm start — the same arrangement however they were shared out; a build under a budget
traces them in order only where the budget stops it. One thread reads them ahead in the same way, so a
machine of one core, the page and a build inside a parallel item give the bits every core gives.

## A Boolean's faces are split, and its pieces placed, on every core

**Gate:** `sheet_reads::a_boolean_is_the_same_on_one_core_as_on_every_one`.

A Boolean's faces are split by what lies on them, and each piece's inside read against the other
solid, on every core (`Arrangement::faces_split`, `boolean_known`): each reads the arrangement alone
and starts warm from nothing (`util::par::over`), so what comes of it is the same to the bit however
the faces were shared out, and an error is the first face's to have one. The pieces join the complex
one after another, in their order.

## A Boolean's work is where its solids meet

**Gate:** `brep::a_run_of_cuts_hands_its_far_faces_on`.

**A Boolean's work is where its solids meet** (#589): a face of one whose box misses the box the
other's faces fill is clear of it (`boolean::Arranged::clear`) — nothing of the other meets it, so
it is one piece, its own loops, outside the other: kept by a union and by a cut of the solid it
belongs to, dropped otherwise, with no point of it read; an edge whose `Curve::bounds` misses that
box is not sampled against the other's faces. A face's outline is drawn the first time it is asked
about (`Located::drawn`), its box read once (`Located::boxed`), the solid's size once. A run of
Booleans on one solid (a body's operands, `recipe::body`) hands each step's `boolean::Known` to the
next (`combined_known`): the box of each face it carried whole, and which were checked as faces of a
result, which `Brep::check_settled` reads for their loops' ends and their edges' uses alone. A
plane's `Surface::inverse` and `d1` are its frame's coordinates, read before any angle; a straight
image in a face's parameters (`Pcurve::straight`) is its corners in `loop_area` and its ends in the
check. A point of a half on a plane, a cylinder, a cone, a sphere or a torus is inverted as it is
asked, and only one on a surface searched is kept (`tolerant::Inverted`): a formula costs less than
the look. A flat root's edge asks the surface of the faces its end is a corner of, not of every face
of its solid (`Arrangement::flat_roots`). So a shaper's run of 270 bites against a blank (`bench
bites`, in `make bench`) built in 3.3 s where it took 21.8, on the machine that was measured on; on
four cores of a Xeon at 2.1 GHz that build takes 2.6 s and this one 3.3, or 6.0 with every inversion
kept and every face asked.
What remains grows with the blank's two faces every bite meets (each of 744 edges by the end, traced
again at every bite).

## Operands standing clear of one another are applied at once, to the bits each in turn would make

**Gate:** `holes_together::a_row_of_holes_is_one_boolean_however_many`,
`holes_together::holes_blind_flush_and_in_a_grid_are_as_cut_in_turn`,
`holes_together::pockets_and_dimples_are_as_cut_in_turn`,
`holes_together::bosses_are_as_united_in_turn`,
`holes_together::holes_in_a_rods_wall_are_as_cut_in_turn`,
`holes_together::what_does_not_stand_clear_goes_in_turn`,
`holes_together::a_step_refused_is_refused_as_it_was`; in the solver's suite
`strata::bosses_clear_of_one_another_are_one_boolean_however_many`.

**A body's written unions, and its written cuts, standing clear of one another are one Boolean**
(#1916, `recipe::together`): a Boolean reads the whole boundary of each face it meets, and a drilled
plate's top holds the rim of every hole cut before, so a hole at a time cost the square of the holes
(a row of 1024 took 38 s; at once it takes 1). The operands of a run are fetched, joined into one tool
and combined by `boolean::combined_parts`, and what comes of it is what each in its turn would have
made, bit for bit: faces, names, sources, loops, edges, vertices, and the order of them. So a run
(`Apart::run`) goes on, in the statements' order, only as far as each operand

- stands farther than any reach of the arrangement from the others and from every edge of the body, an
  edge read by the boxes of its stretches and not by its own box (a hole down a boss stands in the box
  of the boss's rim);
- is bounded by planes, cylinders, cones and spheres, meeting each face of the body it is near in a
  closed form: a trace is read from the faces' boxes and from the curves traced before it;
- leaves the body its size, so every step would have been made to one tolerance (a first boss that
  raises the body is alone, the rest a run).

The arrangement is told which faces are which operand's (`Known::parts`). Each operand is classed with
the faces of the body near it and with no other operand's (`Arrangement::classed`): the walls of a row
of pockets lie on one plane, and the plate's top meets each in the line of its own wall's plane. Where
two are in one class through the body's faces, one face of the body must stand for all of it, else the
run is refused. A run refused, by that or by the Boolean, or that leaves a face of the body in two (a
ring cut through it, leaving a plug), is applied one operand after another, and a refusal said is that
step's. An operand read of the body so far (a sweep, `Fetched::Asks`) ends a run; so does a hole that
touches, overlaps or crosses the one before it, or an edge: those cost what they did.

## A face's pieces among thousands are read only against those near them

**Gate:** `drilled_plate::a_plate_cut_by_four_hundred_drills_at_once_is_its_closed_form`,
`drilled_plate::drills_off_the_plate_or_across_its_edge_cut_only_what_they_meet`,
`drilled_plate::a_plate_cut_by_ten_thousand_drills_at_once_is_its_closed_form` (slow tier),
`same_surface::two_surfaces_the_same_have_their_keys_in_one_window`,
`same_surface::ten_thousand_caps_in_a_plane_are_read_once_each`,
`same_surface::the_classes_are_those_every_pair_read_would_give`.

**A face's pieces among thousands are read only against those near them**: a plate's top cut by
ten thousand drills in one Boolean (the drills taken together by `Brep::joined`, which meet nowhere)
has ten thousand outer cycles, as many halves and the drills' twenty thousand caps on two planes,
and every reading that walked them all for each of them made the cut quadratic. A point is placed
in a solid of more than `INDEXED` (64) faces against the faces whose boxes, grown by
`Tol::both`, hold it or meet the ray (a bounding volume hierarchy grown at the first point,
`Located::indexed`); a piece's point is read against a face of the other solid for its surface only
where the face's box stands within the tolerance of it, the faces the same tree holds it in
(`Located::faces_near`) and each box (`face_gap`) asked before `Surfaces::one`
(`Surfaces::holding`).
A hole is offered to an outer cycle only when its probe is not clear of the cycle's outline box in
the parameters and its halves' box in space (`reading::Clearing`, drawn the first time a hole asks);
an end laid across at a vertex is read against the parameters the halves record at that vertex, not
every half (`FaceCut::nodes`). `Arrangement::classed` reads a pair of faces for one surface only
where their grown boxes meet or their surfaces could be one (`classed_pairs`): each plane, cylinder,
sphere, cone and torus has a key, a point fixed by the surface whatever frame it is written in
(`ssi::same_key`: the foot of the origin on the plane or the axis, the centre, the apex), and two
surfaces `ssi::same_within` holds the same have their keys within `ssi::same_window` of each other.
The key and the window stand beside that predicate, and a change to one of its arms is a change to
them. Swept in order of the keys, a face is read against a class found there only until one of the
class is on its surface (#1171), so the caps ten thousand drills leave in one plane are read once
each; a face no member of a class is on the surface of is read against them all, so the classes are
the ones every pair read would give. So the plate of `scale/plate-drilled-with-ten-thousand-holes` is cut in
14 s where it took 145, and a plate of four hundred holes is its closed form to 1e-9.

## An end all but flush with a face is moved onto it before the Boolean

**Gate:** `brep_flush::an_end_within_reach_of_a_face_is_moved_onto_it`,
`brep_flush::an_end_whose_walls_lean_is_left_where_it_is`; in the solver's suite
`brep_export::an_end_all_but_flush_with_a_face_is_cut_on_it`.

**An end all but flush with a face is on it** (#836, `brep::flush`): before a body's written operand
is combined with the solid (`boolean::combined_written`, which `recipe::body` and the export's
`combine` over swept material call, at the Boolean's own tolerance; never a round's or a chamfer's,
built on the faces already, `combined_known`), each planar face of the operand standing parallel to
a plane of a face of the solid near it, farther than the Boolean's tolerance but within `FLUSH` (a
thousand) of them — a part in a million of the two solids' size, wherever they stand — is moved onto
the nearest such plane, with every face of the operand on its plane: exactly, its plane, edges and
corners carried along its normal and every other edge reaching it a line along the normal lengthened
or shortened, the faces beside it (planes, cylinders and extrusions along the normal, which the move
leaves where they were) given their uses anew. A face whose walls are anything else stays as drawn,
as does every end farther off. So a cut ending a few nanometres past another's floor is cut on it
and leaves no strip of wall (`brep_flush::an_end_within_reach_of_a_face_is_moved_onto_it`,
`an_end_whose_walls_lean_is_left_where_it_is`,
`brep_export::an_end_all_but_flush_with_a_face_is_cut_on_it`).

## A sliver is found by its boundary

**Gate:** `brep_flush::a_sliver_is_found_by_its_boundary_wherever_it_stands`,
`brep_flush::a_hole_near_the_rim_is_as_thin_at_any_angle`,
`brep_flush::a_corner_clear_of_the_rim_is_not_thin`,
`brep_flush::a_hole_near_an_ellipse_or_a_spline_is_as_thin_as_it_is`,
`brep_flush::an_edge_is_as_long_as_its_curve`; in the solver's suite
`brep_export::a_sliver_the_brep_holds_is_said_wherever_it_stands`,
`brep_export::a_face_is_said_thin_by_its_curves_not_their_chords`.

**A sliver is found by its boundary** (`sliver::slivers`): a face thinner than a bar somewhere — two
points of its boundary nearer than the bar, on edges sharing no vertex (no corner is a sliver,
however sharp: a round's run-out meets its fill's cap tangentially, and a seam cut in pieces passes
a vertex twice), where the boundary between them runs more than four bars and sixteen times their
distance (two loops, or one far round) — and an edge shorter than the bar of no such face; a pole is
none. Read off the B-rep, it is the same wherever the solid stands
(`brep_flush::a_sliver_is_found_by_its_boundary_wherever_it_stands`).

**The distance is the curves', not their chords'** (#1885), whatever a curve's size or kind. An
edge's chords, sixteen a smooth stretch, say only where two curves may come within the bar: each
chord is held to how far its curve stands off it (`sliver::off_chord`: an arc's rise; for a spline a
quarter of the stretch times the range of its enclosed rate; for a trace, or a curve its feature
defines, twice the sag measured, over no more than an eighth of a turn), and a pair nearer than the
bar and the two sags is halved until the chords lie on the curves to a thousandth of the bar, the
least found then followed down on the curves. So a coarse chord costs time and never the
answer, and only curves that come near each other are read finely. Read off the sixteen chords
themselves, a 10 mm circle stood 0.19 mm inside its own rim: a face 0.19 mm wide was said to be
640 nm, and one 5 µm wide was missed where it stood half a chord round. An edge is as long as its
curve, too.

## A closed spline meeting is one edge round

**Gate:** `brep_offset::a_tee_tangent_at_a_point_unites`,
`brep_offset::an_elliptic_bore_cuts_through_its_plate`.

**A closed spline meeting is one edge round** (brep-bench's geometry/elliptic-hole): a plane square
to a spline's sweep meets it in the spline carried along the sweep, its weights and knots kept
(`ssi::intersect`; a rational rim carried without its weights is another curve, on neither surface),
and a clamped spline whose ends meet, running round a loop far wider than the tolerance, is split as
a closed curve is (`boolean::closed_domain`), its last stretch running round to its first — not
dropped as an open one's past its last point, which left an elliptic bore out of its plate and one
use of a cylinder's seam unmatched where a branch touches it inside at one point
(`a_tee_tangent_at_a_point_unites`).

## A traced meeting whose ends meet is a loop with its vertex at both ends

**Gate:** `pinch_points::a_cone_apex_on_a_torus_top_circle`.

**A traced meeting whose ends meet is a loop with its vertex at both ends** (`closed_domain`;
brep-bench's singular/cone-apex-on-a-torus-top-circle-common): as a clamped spline whose ends meet
is, an open trace whose two ends are one point and which runs round a loop far wider than the
tolerance is split as a closed curve, its one vertex at both ends. A cone lying level with its apex
on a torus's top circle meets it in one loop from the apex round to the apex; with no span it cut
neither face and the common part was read as nothing. The common part is now 15.5100223 at twelve
bearings round the torus (two other kernels agreeing to 3e-10), to 1e-8, the worst where the
torus's seam runs through the apex; with its march ended at the apex (intersection.md) and its
pole edge laid by its one use (topology.md).

## A face is split along a meeting through its pole

**Gate:** in the solver's suite `brep::a_ball_cut_through_its_poles_is_its_part`,
`brep::meetings_through_a_balls_pole_split_it`, `brep::a_cone_cut_through_its_apex_is_its_part`.

**A face is split along a meeting through its pole** (brep-bench's singular cases: a ball halved
through its poles, a ball cut aslant through one, two balls meeting through a pole of each, a napkin
ring with its ball's poles on its rims, a cone halved through its apex). In the face's parameters a
pole is a segment, its degenerate edge running along the collapsed parameter, and a meeting through
it arrives on that segment where it runs, not at the segment's ends: an edge laid across a face
(`FaceCut::internal`) ends on a pole at the value it arrives along (`topo::leaving_pole`, the foot
of a point a hair out along its tangent, which `close_poles` reads too), and each pole edge of the
face is cut at every such value inside it (`boolean::poles_cut`), its pieces no edges of their own
(`Half::pole`: a piece's loop leaves them out, and the result's `close_poles` — a Boolean's, a
split's and a selection's — lays one between the uses arriving and leaving).

## A corner of a face's outline within a node's width is walked round, its vertex at two places

**Gate:** `swept_smooth::the_spiroids_face_gear_is_hobbed_whole_however_its_worms_faces_are_parted`
(slow), its fourth parting.

**Where a face's own outline passes a vertex twice within a node's width, its walk is read again with
the two places apart** (#1104, `boolean`'s `nodes_apart`): two sides of a sheet leaving a corner along
one another, a crossing within the tolerance of both is one vertex on each, the corner between them.
Read as one node (`NODE`, a thousandth of the parameters) the outline pinched off its own corner, two
ways in had one way on, and the face's pieces "do not close". Each arrival of the outline at such a
node is joined to its nearest departure there, each pair a node of its own, and a cut's end is at the
nearest of them; no width decides it. Read only where every other walk of a sheet has failed, so no
face that closes is read otherwise. On the spiroid parted 5.4 rad before half a turn, a wall's vertex
stood at (0.99991, 0) and (1, 1.3e-5), 5e-4 from the corner in space: refused, and now the solid its
other partings give, its volume within 1e-10.

## A way out of a node at a pole is ordered by the surface's rates along its chord

**Gate:** `pinch_points::viviani_through_a_balls_poles`,
`pinch_points::a_balls_pole_on_a_frustums_rim`.

**A way out of a node at a pole is ordered by the surface's rates along its chord**
(`pieces_of_face`'s `dir_at`; brep-bench's singular/viviani-*-through-the-balls-poles
and singular/ball-pole-on-a-frustums-rim-united-turned): the ways out of a node are ordered by their
angle in the face's chart, each parameter scaled by the surface's rate along it, and at a pole the
collapsed parameter has no rate, so every way read square to it — a meeting leaving the pole along
the seam's meridian tied with the meridian itself however far it ran, though it turns off it in the
parameters as fast as it bends. At a pole (`topo::near_pole`, the one reading of it) the rates are
read at the chord's middle instead. Viviani's curve, a rod of half a ball's radius through
its centre and both its poles, was refused at every bearing of the rod against the seam ("a sphere's
pieces do not close"), and a ball centred on a frustum's top rim, its poles over and under the rim,
at a quarter turn from its seam; each is its closed form to 1e-9 at four bearings, every Boolean.

## A half's point at a pole takes the half's own value of the collapsed parameter

**Gate:** `brep::a_cut_through_a_pole_along_the_seams_meridian_parts_the_sphere`; in the solver's
suite `sphere_rounds::a_vane_whose_side_runs_through_the_crowns_axis`,
`sphere_rounds::the_vane_filled_at_every_radius_its_crown_holds`.

**A half's point at a pole takes the half's own value of the collapsed parameter** (#962's 7,
`boolean`'s `uv_seeded`): there the surface's inverse reads it as it likes — a sphere's `u` as 0 or
2π — and a piece whose boundary runs along the seam's meridian into the pole and out along the
opposite one was drawn from 2π back to π across itself, its area read with the wrong sign: taken for
a hole, the face was refused ("a sphere has a hole in no piece"), a slab on a ball with its face on
the seam's meridian, a vane's side through a crowned disc's axis, a fill over a crown's top
(`a_cut_through_a_pole_along_the_seams_meridian_parts_the_sphere`, to its closed form to 1e-9;
`sphere_rounds`).

## A trace lying on one its meeting already has is that one

**Gate:** `degenerate_touches::a_trace_running_on_past_anothers_end_does_not_lie_on_it` and, slow
tier, `swept_tube::the_crossed_members_combine`; in the solver's suite
`benchy::the_bands_rounded_rims_are_the_references`.

**A trace lying on one its meeting already has is that one** (`boolean::lies_on`): two
surfaces' meeting is traced once for every pair of faces on them, from the seeds no curve known
passes. Where the two meet at a shallow angle a vertex stands the tolerance over that angle's sine
off the curve, so its seed is traced again. A trace every one of whose points stands within that
reach (`Tol::on_meeting`) of a curve the meeting has is dropped. **One that runs on past that curve's
end is not**: the reach is how far across itself a shallow meeting is placed, and a point past the
end is held to the tolerance. Towards a touch the sine goes to nothing and the reach bounds nothing
(0.35 in a part 8 across): a trace to the crossed tori's touch was dropped for one stopped 1.5e-2
short of it, the branches met in no vertex, and no shell closed. Kept, the copies ended at one point
where the sheet's edge stopped them, and that end, read as branches meeting there (`ends_met`), was a
vertex beside the faces' corner.
Any place of the other within reach answers for a point of the trace, so each point's is looked for from
the one before by Newton's method, and its nearest asked for only where that comes to none: two traces
of twenty thousand places, one on the other, took 75 s by the nearest of each
(`degenerate_touches::a_long_trace_lying_on_another_is_told_in_one_walk`).
