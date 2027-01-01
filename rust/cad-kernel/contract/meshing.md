# Meshing

Part of [the kernel's contract](README.md): the mesh of a B-rep, to a measured sag. Read it when you
touch `mesh`. Each rule is a heading that states it; its **Gate** names the tests that hold it, by
module and name — in this crate's `tests/` unless said to be in the solver's suite, which is
geomsolver's `rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case
read before the rule held is in [history.md](history.md).

## A mesh runs along a surface's rulings

**Gate:** in the solver's suite `swept_speed::a_swept_gears_faces_mesh_along_their_rulings`.

**A mesh runs along a surface's rulings** (`brep::mesh`): a face on a surface straight along one
parameter — a swept curve's, a cylinder's or a cone's `v`, a sheet one linear span across — is
triangulated with that parameter's scale shrunk (`STRAIGHT`), so its triangles join neighbouring
rulings across the face and only the curved way is refined; every triangle is still held to the bar
in space. An edge's samples are its chords within the bar at their middles, their quarter points and
every mark they span (`Curve::marks`, [geometry.md](geometry.md)), not a cut at every knot: a fitted
curve of hundreds of spans is sampled as finely as it bends.

## The mesher is a constrained Delaunay triangulation refined for sag and for a facet turned from its surface

**Gate:** `smoke::a_mesh_is_closed_and_bounds_the_solid`,
`brep_offset::a_spheroids_cavity_is_read_on_its_surface_beside_its_poles_and_meshes_closed`; in the
solver's suite `canal::a_half_balls_pole_is_meshed_as_any_point`.

The mesher is a neighbour-array CDT, refined for sag **and** for a facet turning from the surface's
outward normal (signed), never at a pole's corner, whose normal is degenerate — a revolution's
sphere holds its `v` to the poles (`build::revolve`: run a rounding past one, its chart's normal
turned over and the mesher refined into it without end, until float32 wrote the triangles as none,
`canal::a_half_balls_pole_is_meshed_as_any_point`, #684 D). A corner is a pole's where its rates'
cross product is under a millionth of their lengths' product **or one rate is under a billionth of
the other**: a pole's rate along its collapsed row is rounding (an offset's closing on a point is
nothing, `geom::offset_at_pole`) at any angle to the other, and read as a normal it turned a spheroid's cavity's corners at its pole over
and the mesh was refined into the pole until two of its points were welded and it folded there
(`brep_offset::a_spheroids_cavity_is_read_on_its_surface_beside_its_poles_and_meshes_closed`).
Slivers get a point off the longest
side; each point's place and normal are read once, whichever triangles it is a corner of, and the
refinement asks only the triangle's middles anew; points nearer than 1e-9 are welded (filed in a
`util::space::Grid` of cells eight welds wide, each looked for in the cells a weld about it meets —
its own, mostly, where it was 27; with each point's place read once for every pass, the same
triangles, bit for bit, in a third less time), and a vertex a face's loops pass through twice at one
place (a hole touching the outer loop, #597) is one corner of its triangulation.

## Some of a solid's faces mesh as they do in the whole

**Gate:** `mesh_sides::faces_meshed_alone_are_the_whole_meshs`.

**`mesh_faces` meshes the faces it is told to**, each to the same bar as `mesh` would, sampling the
edges those faces use and no others: what reads a solid finer where it is read closely (#904 A17).
What it gives is open where a face was left out.

## A face's loops, as sampled, are simple polygons in its parameters

**Gate:** `brep::a_face_thinner_than_its_chords_sag_still_meshes`,
`brep::a_segment_thinner_than_its_arcs_chord_sags_still_meshes`.

**A face's loops, as sampled, are simple polygons in its parameters** (`mesh::crossings`): two
chords that meet anywhere but at the corner they share — that cross (a crescent thinner than its
arcs' chords sag, the drill's end face, #64), touch, lie along one another from that corner, or run
between the same two corners (a circle's segment thinner than its arc's chord sags, its arc one
chord, the very chord its line is: a boss's end cap poking 28 µm out of a cylinder about another
axis, #904 A9) — are split at their middles, each edge's samples shared by its faces, until none do;
corners are one as the triangulation welds them, by id and place, and an edge the face uses twice (a
seam, or a slit the face lies either side of) is one chord each way, no fault
(`brep::a_face_thinner_than_its_chords_sag_still_meshes`,
`a_segment_thinner_than_its_arcs_chord_sags_still_meshes`).

## A use's last corner is read where the triangulation lays it

**Gate:** `brep::a_crescent_whose_ends_stand_apart_at_a_vertex_meshes`.

**A use's last corner is read where the triangulation lays it**, the next use's first (each use's
last sample left for it): a file's vertex gathers points its tolerance apart, so two uses' ends at
one vertex may stand apart in the face's parameters, and a crescent of two arcs each one chord, 3 µm
apart at one end (CADGenBench 248's plane face #17), read with both ends was a thin triangle while
the triangulation was given two corners and no area — refused, and with it the body's volume and its
mesh; read as laid, its two chords run between the same two corners and are split (#993 stage 2,
`brep::a_crescent_whose_ends_stand_apart_at_a_vertex_meshes`).

## An edge is sampled from first pieces no midpoint test can be blind to

**Gate:** in the solver's suite `helix::a_screwed_wall_is_written_and_meshed`.

An edge is sampled from first pieces no midpoint test can be blind to: a B-spline's knot spans, a
family rail's pieces, a screwed rail a quarter turn at most (`edge_params`; a coil of four turns has
its ends, middle and quarter points in one line, and was one chord).

## Mesh::turned counts facets facing against their surface, and the export refuses any

**Gate:** in the solver's suite `helical_mesh::a_helical_gear_built_whole_meshes_facing_out`.

`Mesh::turned` counts facets facing against their surface (thicker than a tenth of the bar); the
export refuses any.

## Refining a facet's turn is bounded by a budget, but a facet turned against its surface is refined past it

**Gate:** in the solver's suite
`helical_mesh::a_helical_gear_chamfered_at_both_faces_meshes_facing_out`.

**The refinement for a turn short of that is bounded by a budget, and a facet the export would count
is refined past it**, as a sag over the bar is: a helical gear's flank, one face the gear's width
long whose root bends tight, spent the budget on its bends before a facet inside it turned right
over was reached, one a tooth, and which turned on the chamfers at its ends (#904 A7,
`helical_mesh::a_helical_gear_chamfered_at_both_faces_meshes_facing_out`).

A turn asks for points in the first half of the rounds alone (`TURNING`): beside a pole it can walk
along a row of thin facets a point a round, and used up every round there was while a facet past the
bar waited (#1907).

## No facet shorter than a tenth of the bar is refined for its turn alone

**Gate:** `mesh_sides::a_sheet_folded_over_at_a_corner_is_not_refined_into_the_fold`.

**No facet shorter than a tenth of the bar is refined for its turn alone**, turned right over or not:
one so short is no thicker, and `Mesh::turned` never counts it. Beside a tight fold — a sheet lapping
back over itself for a few micrometres at a face's corner — each half of a facet turned over is turned
over again, and cut without this floor the points crowd until single precision writes two of them as
one: the tumbling Benchy's STL had 22 sides that more than one triangle ran along each way, on a
B-rep that is sound (#1846).

## A face whose facets beside an edge face against it asks that edge's chords halved, up to TURNED_ROUNDS times

**Gate:** in the solver's suite `closed_characteristics::the_drum_screwed_bores_its_helical_groove`.

A face whose facets beside an edge face against it — a sheet folding along that edge tighter than
the edge's chords sag, which no point inside the face can mend (a round rim screwed a short lead,
its ramp folding against the wall its side sweeps over about a tenth of a micrometre) — asks the
chords those facets stand on halved, and the faces are meshed again with the edges so sampled, up to
`TURNED_ROUNDS` times (`closed_characteristics::the_drum_screwed_bores_its_helical_groove`, its STL
agreeing with the field).

## A sector's two sides are halved together

**Gate:** `mesh_sides::a_sectors_sides_are_halved_together`.

A pattern's sector is sampled again as any solid is: a chord asked of either of its sides is halved
on both, the far side's new sample the near one's turned, so neighbouring copies still meet sample
for sample. Left as they were first sampled, a hypoid's twelve-tooth pinion was refused for one
facet a tooth facing against its surface (#904 A1).

## A boundary chord that sags across its face is halved

**Gate:** `swept_tube::the_crossed_members_combine`.

**A boundary chord that sags across its face is halved too**: a side of a face's loops, straight in
the face's parameters, lifted at its middle and quarter points and read off the chord between its
ends in space by more than the bar — the side running across a stretch of the net the edge does not,
beside a fold or a near-pinch just outside the face, its image twisting out of every plane through
the chord — asks its chord halved, in the same rounds. No point inside mends such a side: each
triangle against it reads the twist again, thinner each time.

## A point is put into a triangle only strictly inside it

**Gate:** `swept_tube::the_crossed_members_combine`.

**A point is put into a triangle only strictly inside it** (by the exact orientation of each side):
the middle of a triangle a few ulps thick rounds onto its side, split there it leaves a triangle of
no area that the flips about it turn over, and the triangulation folds on itself.

## No two faces draw one diagonal

**Gate:** `mesh_sides::a_lens_thinner_than_the_bar_is_meshed_closed`, and in the solver's suite
`frame_cluster::a_seat_tube_its_top_tube_and_both_stays_write_one_closed_mesh`.

**No two faces draw one diagonal**: each face is triangulated alone, its boundary's samples shared
by id, so two faces may each join the same two samples by an inner side (two samples of an edge they
share, not neighbours along it, cutting off the sample between) — a side of the written mesh four
triangles meet at, which a strict reader of an STL refuses though the B-rep is sound.  Once every
face is meshed, each face past the one that keeps such a side has its two triangles split at the
side's middle (`mesh::split_shared_diagonals`), the side the new half takes with it listed from then
on as that half's, for it may be shared too: left the old one's, it was split for its other triangle
alone, and a lens thinner than the bar was meshed open; a mesh with no such side is untouched, so a
placed copy's mesh is still a fresh evaluation's (`bindings`).

## Edge sampling and curve::tessellate test quarter points, since a midpoint misses a cubic's S-bend

**Gate:** none yet.

Edge sampling and `curve::tessellate` test quarter points (a midpoint misses a cubic's S-bend).

## A face's parameters are scaled by its speed at their box's middle unless the chart nearly collapses there

**Gate:** `brep_offset::a_horn_torus_meshes_within_its_sag`.

**A face's parameters are scaled by its speed at their box's middle unless the chart nearly
collapses there** (`brep::mesh`): a horn torus's pinch, every `u` one point, would shrink `u` to
nothing over the whole face; there the mean speed over the box is taken.
`brep_offset::an_elliptic_bore_cuts_through_its_plate`, `a_horn_torus_meshes_within_its_sag`.

## A face bent both ways is meshed near the fewest facets its sag allows

**Gate:** `round_facets::a_rounds_facets_are_near_the_fewest_its_sag_allows`,
`round_facets::a_balls_facets_are_near_the_fewest_its_sag_allows`,
`round_facets::a_facet_beside_a_pole_is_within_its_bar_in_space`.

**A face bent both ways is meshed near the fewest facets its sag allows** (#1907): within twice the
fewest a sag allows at all, which is one inscribed facet over `3√3/2 · bar` of `∫ √|κ₁κ₂| dA`. It took
two and a half times that on a ball and more than four on a disc's round, from two causes, and a
face with rulings has neither (it is cut only across them).

- *Its facets are drawn out along its lesser curvature* (`mesh::Bends::leaned`): the parameter the
  face bends less along is shrunk by the root of the two curvatures' ratio. As long as wide, a facet
  of a round of 4 about a radius of 30 was as fine along the round as across it, where it bends a
  seventh as much.
- *Its first points are laid before any is measured* (`mesh::lay`): a lattice of equilateral
  triangles in those parameters, sized cell by cell by the bar and the curvature there. The
  refinement puts a point in a triangle's middle, three where one was, so from the boundary's own
  triangles it stops anywhere from the count needed to three times it.

What the count is still over the fewest is needed. The lattice is laid a little finer than the bar
asks (`SPACING`), since a facet over the bar is cut in three: laid at the bar's own size, a ball or a
torus, whose curvature changes within a cell, is cut again over much of itself. It keeps clear of the
boundary's corners and sides, whose samples are their edges'. And no point is laid in a cell at a
pole (`POLE`), where the chart collapses and an even lattice is a thread of thin facets.

A facet laid at the bar's own size is measured closer than one refined to under it was. The most of
the quadratic through its corners and its sides' middles counts too, where that falls inside it
(`mesh::bowed`); and where the chart collapses across a facet, beside a pole, the surface is read at
the feet of the facet's own middles, since its parameters' straight sides run outside it in space. So
the surface stands no further off a mesh than it did.

## How far a mesh stands from its surface is bounded beside the sag it was made to

**Gate:** `facets::a_facets_bound_is_never_under_what_is_sampled`,
`facets::a_surface_with_no_proved_enclosure_is_named`, `facets::every_kind_is_proved_or_named`,
`facets::a_meshs_facets_are_held_and_the_mesh_is_the_one_made`.

**How far a mesh stands from its surface is bounded beside the sag it was made to** (#61,
`facets::strays`): the sag is measured, at each triangle's middle and its inner sides', and decides
the mesh; the bound is proved, over every point of the triangle's parameters, by the surface's
enclosure, and decides nothing. It is read off the mesh made, which is `mesh`'s to the bit. A
piece of the triangle is within the greatest of its corners' distances and `Σ h/2 · rad J`, `h` its
width along a parameter and `rad J` half the width of that partial's enclosure: of the second order
with no second partial read. The worst piece is halved, never along a parameter the surface runs
straight along, until the bound is within a quarter of a distance read or of the mesh's own sag.

The distance is to the mesh and not to the facet, nor to its plane: beside a pole the surface over
a facet's parameters lies along other facets, sixteen sags off the facet itself on a ball and two
facets away on an ellipsoid, so a facet its own triangle does not bound is read against those about
it, ring by ring. A piece may be measured to two facets sharing a side (`facets::Target`), whose
convex hull is within the gap between that side and the other two corners' line of them: a chart
that runs unevenly slides the surface past a facet's slanted side onto the next (0.018 on the
wankel's chamber, meshed to 0.0006), and to one facet alone a piece across the side is as far as it
slides (`facets::a_wall_that_slides_past_its_facets_sides_is_bounded_by_its_sag`).

Where the enclosure is not proved the facet has no bound, and says the surface's kind: a contact's
wall and an extrusion or a revolution of a trace that comes to a touch (`Patch::proved`), and a pipe
about a curve that is no conic.

## The strip of a face between an edge and its chord is bounded as its facets are

**Gate:** `facets::the_strip_between_an_edge_and_its_chord_is_held`,
`facets::a_flat_faces_strip_is_its_edges_rise_over_the_chord`.

**The strip of a face between an edge and the chord it is sampled by is over no triangle, and is
bounded apart** (`facets::Rim`, `facets/rim.rs`): drawing the stretch of the loop to its chord
crosses the strip, so any convex set of the parameters that holds both holds it. The one read is a
parallelogram on the chord, its two triangles held to the mesh as a facet's is. Where the edge runs is
proved: a line or a curve in the parameters by its own enclosure, an edge inverted onto its surface by
the curve's rate over the surface's partials, about a foot, in a box it is shown not to leave: a
first guess, each parameter of it doubled until it holds what the two give, and one that does left as
it is, for the other's answer is as loose as it is wide. A piece
with no enclosure is halved, five times at most, and then the strip has no bound and names the curve
or the surface: an edge through a pole of its surface, where it has no rate, is one.
`Strays::most` is the greatest over facets, dropped facets and strips: how far any point of the
solid's faces stands from the mesh.

What is taken and not proved: that the edge's curve is on its face's surface to the edge's own
tolerance, or to what it is read to be off where that is more, and that the B-rep has the faces the
solid has.

## No two solids' faces are nearer than the gap proved between their meshes, less what each stands off its own

**Gate:** `apart::a_proved_gap_is_under_its_closed_form_and_near_it`,
`apart::a_meshes_gap_is_under_every_pair_and_reaches_the_nearest`,
`apart::solids_that_meet_have_no_gap_proved`, `apart::a_face_with_no_bound_leaves_the_gap_unproved`.

**The gap between two facets is read along a direction** (`apart::gap`): `min d·(b − a)/|d|` over
their corners, in intervals, is under the distance of any two of their points whatever `d` is, and is
the distance where `d` joins the nearest two. Those are read in floats, so a pair misread gives a gap
too small and never too great; facets that meet have none. `apart::faces_gap` takes from it each
solid's `Strays::most`, and names the kind of a face or an edge that has no bound. It says the faces
are apart, not the solids: one inside the other has its faces clear of it too.
