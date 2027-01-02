# STEP written

Part of [the kernel's contract](README.md): the file the kernel writes: what it states, its curves
and pcurves, its tolerance. Read it when you touch `step`, `step_check`. Each rule is a heading that
states it; its **Gate** names the tests that hold it, by module and name — in this crate's `tests/`
unless said to be in the solver's suite, which is geomsolver's `rust/gcs-core/tests`. An issue
number (#n) says where a rule came from; what a case read before the rule held is in
[history.md](history.md).

## A traced intersection is written as a cubic, held to the kernel's bar or to the tolerance stated

**Gate:** in the solver's suite `step_curves::a_cross_holes_curves_follow_the_tolerance`,
`face_edits::a_traced_curve_is_written_as_a_cubic`,
`step_curves::the_files_faces_measure_the_solid`.

**A traced intersection is written as a cubic, held to the kernel's own bar where no tolerance is
stated and to the tolerance where one is** (#961, `step::bezier_curve`, `step::hermite_fit`,
`step::Fit`): no entity of the standard writes a `Traced` curve, so the file carries a piecewise
Hermite cubic through its points and rates.

`tests/step_curves.rs` (the file read back and every traced cubic and pcurve sampled 64 times a knot
span: within the bar of the curve, of both surfaces and, its feet, of the meeting along each face,
at three stated tolerances and none, each finer tolerance nearer and in more poles, none nearer than
a sixteenth of its bar, for crossing cylinders at several places and radii, a ball drilled off its
centre, a frustum and a torus drilled; a torus cut beside its axis (the half torus, cut through it,
is cut along its meridians in closed form since #996), the ball bored off its centre and the grazing
cylinders as the file trims them, measured by `props`: within 1e-8 with no tolerance stated, within
the bar's strip at one; ellipses written exactly),
`tests/face_edits.rs::a_traced_curve_is_written_as_a_cubic`.

## A reader measures the faces the file trims, so the stated uncertainty and the fit are two numbers

**Gate:** in the solver's suite `step_curves::the_files_faces_measure_the_solid`.

**A reader measures the faces the file trims**: it puts each face's loop where the edge's curve
falls on the face, so how far a curve stands off decides how far off the reader's volume, area and
moments are — a polyline at 1e-4 mm read brep-bench's half torus, a ball bored off its centre and
the saddle drums 1e-6 to 1e-5 off their closed forms, and a cubic fitted to 5e-5 mm in space took
the half torus to 2e-6, the lens of two spline balls to 7e-6 and the grazing cylinders to 1.2e-4,
where the fit before #961 (a piece at every marched point, each within 1e-7 mm) read them 1.6e-9,
6e-9 and 6.1e-9 off, and `Fit::Exact` reads them 3.7e-11, 1.3e-10 and 6.1e-10 off (no brep-bench
case graded worse). So `step::write` takes two numbers apart: the uncertainty the file states
(`tol`, what a reader may take two points to be one within, and the bar of a pcurve's polyline
written where no cubic closes in) and how near its fitted curves are held (`Fit`).

## With no tolerance stated, every fitted curve is held within step::EXACT

**Gate:** `step_parameters::every_pcurve_lies_on_its_edge_at_the_edges_parameter`; in the solver's
suite `step_curves::the_files_faces_measure_the_solid`,
`step_curves::a_cross_holes_curves_follow_the_tolerance`.

**No tolerance stated is no licence**: `Fit::Exact` holds every fitted curve within `step::EXACT` (a
thousandth of `step::FIT`, 1e-9 mm), whatever the stated uncertainty (1e-4 mm).

## A fit is measured where whole turns do not hide, so no helix is written as a line

**Gate:** `fits_between::a_coil_of_whole_turns_reads_back_from_its_file`,
`fits_between::a_helix_is_fitted_between_its_samples`,
`fits_between::a_wound_wall_is_fitted_between_its_samples`,
`fits_between::a_wound_rings_sheet_is_fitted_between_its_samples`,
`fits_between::a_rings_small_wobble_is_not_lost`.

**A fit through even samples is measured beside the middles of its spans as well as at them**
(`nurbs::BESIDE`, `fit_curve`, `fit_net`; #904), at fractions of the golden section, which no number
of turns a span brings round to the sample's own angle. Measured at the middles alone, a helix of
sixteen turns read at eight spans' ends and middles stood at one angle at all of them, and the file
carried each edge of the thread as a straight line of nine poles said to miss by nothing; a wall so
wound was 19 mm off its net, said to miss by 1e-9. **So are the fits that halve only where they
miss** (a ring's sheet, `tube::faces::fit_graded`; a run's, `swept::fit`; a touched ring's,
`swept::touched`), once every middle holds: a ring carried up 32 turns of a screw was 19 mm off its
sheet. There a miss beside the middles splits a span only where it is eight times any at them as
well as past the bar (`nurbs::wound`), as lost turns are however small what they wind round, so a
sheet that loses none is fitted as its middles alone fit it, bit for bit
(`swept_tube::the_crossed_reverse_member_builds_by_the_tube_road`, slow tier). A rail no cubic of
4096 spans holds within `step::FIT`, a helix of some thirty turns and more, is written as the
quintic that does (`step::smooth`).

## With a tolerance stated, fitted curves are held within half of it, on the faces they trim

**Gate:** `step_parameters::every_pcurve_lies_on_its_edge_at_the_edges_parameter`; in the solver's
suite `step_curves::a_cross_holes_curves_follow_the_tolerance`,
`step_curves::the_files_faces_measure_the_solid`, `step_curves::other_cross_holes_follow_it_too`.

**A tolerance stated is one** (`Fit::stated`): the curves within half the uncertainty the export
states for it (`export::step_accuracy`), and the file is the smaller for it. Either bar is held **on
the faces the curve trims**: each piece of the cubic is kept where, at sixteen points, it stands
within the bar of the exact curve at the same parameter (and at every mark of the curve it spans
where those are more, `Curve::marks`: a rim's sixteen waves were written as one straight pcurve) and its foot on each of the two surfaces
stands within the bar of the meeting along that surface — where the surfaces meet at an angle `θ`, a
point `δ` off the meeting in space has a foot up to `δ / sin θ` along the face, so at a grazing
meeting the cubic is held nearer in space. Its pcurves are fitted alike (`bezier_pcurve`, measured
on the surface the file writes against the edge's foot there), so the cubic and each pcurve's image
stand within twice the bar of each other at every parameter, and their ends are the edge's vertices.
The pieces are marched along the curve as long as the bar allows (a cubic's miss goes as the fourth
power of its length, so each is shortened where it misses and the next lengthened by the fourth root
of the bar over the miss), stopping at every break of the curve (a spline's knots where it is no
more than once differentiable, as many times over as its degree less one — across a cubic's simple
knot its rate and curvature run on, and a cubic over several follows it, its miss measured as every
piece's is: stopped at every knot, a worm wheel's flank's pcurves took three poles to each span of
their edges' cubics, 290 beside 105, at a thirtieth of the bar; a trace's kinks, `Traced::kinks`,
its points beside a stretch read on a parabola; `step::breaks_of`); joints where the curve is smooth
share their rate and are double knots.

**An offset's curves are held to it too** (`step::tighter`, #2017): an edge moved with its face, and the
profile of a swept or turned face moved, are fitted within that bar where it is finer than `step::FIT`,
within which every other curve no entity of the standard writes is fitted. Where no spline holds the
finer bar the curve is fitted within `FIT`, and the file states what that holds
(`brep_offset::a_step_offset_fits_its_parallel_rims_to_the_requested_tolerance`,
`brep_offset::a_step_offset_fits_a_turned_profile_to_the_requested_tolerance`).

## Every use's pcurve is read before anything is written, so the file is the same byte for byte

**Gate:** `step_rewrite::a_face_read_on_its_sheets_rows_is_written_again`.

**Every use's pcurve is read before anything is written** (`step::pcurve_plan`, on every core with
each use's distance off its face, `Brep::standing`), and written in the edges' order
(`pcurve_written`), so the file is the same byte for byte; an inverse pcurve's feet along one edge
are each found once (`topo::Feet`, a cubic's end read both as a point and for its rate), each from
the line between the edge's ends as `Pcurve::at` finds it — sought from a foot found beside it, a
face read on its sheet's rows had a pcurve written 3.4e-3 off its edge.

## An arc's pcurves start where a reader starts the arc

**Gate:** `step_parameters::an_arc_from_its_circles_start_has_its_pcurves_there`.

**The pcurves of an arc are over the parameters a reader gives the arc** (`step::turns_read`;
#993). The file states none: a reader finds the first vertex's on the circle or the ellipse, within
its first turn, and OCCT takes one no more than 1e-7 mm short of the whole turn to stand at the
curve's own start, 0. So the whole turns taken off an edge's parameter are read from its first
vertex, snapped as a reader snaps it, and not from the parameter: an arc starting 6e-14 before 0 had
its pcurves written over `[2π, 2π + a]`, OCCT gave the edge `[0, a]`, and two of a benchmark
fixture's ball faces read invalid in a file whose given one was valid.

## A pcurve is written only where the curve in space does not say it

**Gate:** `step_roundtrip::the_curve_in_space_is_the_master_where_it_is_exact`,
`step_folds::an_edge_on_a_folded_sheet_is_told_in_the_parameters_of_both_its_faces`,
`step_closed_walls::an_edge_along_the_side_a_wall_closes_on_is_written_with_its_side`; in the solver's
suite `step_curves::a_cross_holes_curves_follow_the_tolerance`,
`face_edits::a_traced_curve_is_written_as_a_cubic`.

**A pcurve is written only where the curve in space does not say it** (#1045, `step::solid`): a
seam's two, which alone say which side of the seam each use is; one a reader would not read off the
edge's curve alone (`step::derivable`: the edge walked onto its face as the reader walks it, its
first foot sought over the whole surface and each next from the last, at 64 points, each foot within
the tolerance of the edge's point and its parameters the pcurve's own, a whole period apart on a
surface closed round one); and the kernel's own spline in a face's parameters where the curve in
space was fitted to it (the master representation, `.PCURVE_S1.`).
**So is every edge of a face that comes to a fold of its sheet** (#1019, `step::folded`: along one of
its edges the sheet's two rates run within 1e-2 of each other's line, or its normal turns about):
there a foot is not fixed by its point, and past the fold the net runs on back over the face, so
that the kernel's walk finds the edge's own foot says nothing of another reader's. (The crossed
tumbling tori's forward member, 16.61100 mm³, was read by OCCT as 16.62678, and called valid.)
**So is an edge along the side its face's written net closes on** (#1933, `step::along_closing`): the
kernel's wall has a period and its net none, its two sides one place a whole turn apart, and
`derivable` asks the kernel's surface, which holds both. With nothing written, a reader had to guess
which side the face is at. A plate's leaning hole grown has such an edge, its rim's tube met by the
plate's face along `v = 3π/2`, where the net was ended: of four growths two were read a turn out, and
the file's own check refused them.
**An edge one face needs its pcurve of is told in each of its faces**: with one of the two written
and the other left to the curve in space, OCCT read a torus's face 2e-4 of its area out.
Keep an explicit piecewise linear spline with interior knots as well.
Its parameter speed can change between all 64 stations, even when the
edge follows a straight line in the face's parameters. The gate
`swept_membership::band::tapered_thread_step_round_trip` checks this
on adjacent strips of the tapered thread. Every other is the edge's curve
read on the face, which a reader reads as the kernel does (brep-bench measures each face by its
edges' curves in space; cadrs writes no pcurve), and is neither fitted nor written — an edge with
none is written as its curve alone, no `SURFACE_CURVE`. The worm wheel: 10.2 MB of STEP, from 12.7,
and nothing read back moved. (Its points written to 1e-11 mm besides, a V wheel's groove read back
0.49 mm off its edge, and the files of the library read surfaces back with other numbers: every real
is written as the shortest that reads back to it.) **A traced curve is written over its own
parameter, as any smooth curve** (#1034): its parameter runs evenly along its length, its rates the
meeting's own, so a cubic over several of its points follows it. (Before, it counted the march's
points and its speed stepped at each, so the file wrote it over a length of its own, `Along`, `C¹`
across the points; and where no cubic closed in, a polyline within the stated uncertainty.) **The
pieces follow the bar, not the march**: held to 1e-7 mm and cut at every marched point, the issue's
tube with one cross-hole was 3.3 MB, each of its curves some 3,370 poles, the same at every
tolerance.

## Where no cubic of MOST pieces holds a trace within the bar, the least bar they hold is written and stated

**Gate:** in the solver's suite `rim_rounds::a_reflex_corner_off_tangent_rounds_its_rim`.

Where no cubic of `MOST` pieces holds a trace within the fit's bar — a trace with a kink in the
edge's stretch, beside a touch, where its point is read no nearer than the two surfaces part — the
cubic within the least bar `MOST` pieces hold, from the stated uncertainty doubled, is written, and
the file states it (a rim rounded at a reflex corner off tangent, two cylinders all but tangent
there, `rim_rounds::a_reflex_corner_off_tangent_rounds_its_rim`); no trace is written as a polyline,
and `step_roundtrip`'s trip refuses a traced edge read back as one.

## A meeting with a closed form STEP carries is written so and fitted nowhere

**Gate:** `step_curves::a_meeting_in_closed_form_is_written_exactly`.

A meeting with a closed form STEP carries — a line, a circle, an ellipse, a conic as a rational
quadratic — is written so and fitted nowhere (a plane cutting a cone in a hyperbola or a parabola is
traced yet).

## A face family's sheet is written to STEP as the net fitted within step::FIT, its rails and rims as cubics

**Gate:** in the solver's suite `face_family::a_family_is_written_as_step`,
`helix::a_screwed_wall_is_written_and_meshed`.

STEP writes a sheet as the net fitted within `step::FIT` (`family_net`, cubic along the edge and
quintic along `s`: a cubic through 512 rows misses a 3½-turn auger by 1e-6), rails and rims as
cubics within it.

## A face family's wall over a line or a whole spline is written on its own net, exactly

**Gate:** `family_nets::a_wall_over_spline_rails_is_written_as_their_tensor_product`,
`family_nets::a_wall_is_written_as_it_is_read_wherever_its_pieces_break`,
`family_nets::a_line_wall_is_written_on_its_ends`.

**A wall whose edge is a line, or a spline over its whole span the same at every node, is written
on its own net** (`family::own_net`): along the edge the line's ends or the spline's knots, weights
and poles (reflected where the span runs backward), along `s` each piece's quintic in Bernstein
form joined in value at the joints — the very polynomials the wall reads its numbers from, so the
net is the wall to the rounding, held at each piece's middle within `family::EXACT`.  Benchy's hull,
waterlines lofted through station sketches, was refused fitted no nearer than 3e-6 where the file
holds 1e-6; on its own net it is measured as the kernel's to 2e-11.  Any other run, or a span that
moves over the nodes, is fitted as above.

## A loft face whose rails are splines is written on the rails' own poles, fitted along its screw alone within step::EXACT

**Gate:** `step_lofts::a_spline_screwed_is_written_on_its_own_poles`,
`step_lofts::two_splines_screwed_are_written_on_their_merged_knots`,
`step_lofts::a_spline_slid_is_written_exactly`.

**A loft face whose rails are lines or B-splines is written on the rails' own poles**
(`step::blend_net`, `rails_carried`): its surface is `Σ Nᵢ(u) carry_v((1 − v) Pᵢ + v Qᵢ)`, the carry
affine and the basis summing to one, so along `u` the net is the rails' knots and poles exactly, the
two rails raised to one degree and each given the other's knots (`nurbs::compatible`; rational
rails only where they then weigh their poles alike), at the face's own `u`; and each pole's path is its row
along `v`. A line's carry is written exactly, two rows. A screw's is no rational curve: every pole's
helix is interpolated on one clamped, uniform knot vector of degree nine, over `[0, 1]` widened by
nine spans each way and cut back to it (an interpolant clamped at its ends bows most just inside
them), its waves scaled by the reciprocal of their mean radius so the net stands either side of the
face, not off it to one side by its miss all along (its mean offset within a hundredth of the
bar). The number of spans is the least whose miss is within `step::EXACT`, the bar the file's
curves are held to, so the edges that trim the face lie on it as near as they lie on the exact one;
where doubling the spans stops bringing the net nearer (a float's rounding, on a part far larger than
any the kernel builds) it is held within `step::FIT`. The miss is bounded in closed form: the
interpolation reproduces the poles' parts along the axis, linear in `v`, so a pole's miss is its
distance off the axis times the waves' (`cos θv`, `sin θv`, and `v cos θv`, `v sin θv` for two
rails), and the net's, a convex combination of its poles' paths, no more than the most of theirs.
A rail of any other kind (a trace, a circle, whose angle no rational parametrization keeps), or a
screw needing more than 2048 spans, is fitted on uniform samples within `FIT` as before.

## A loft face carried along a line is fitted finer only where it misses

**Gate:** `step_roundtrip::the_curve_in_space_is_the_master_where_it_is_exact` (the drafted ellipse
cut aslant thickened).

**A loft face carried along a line whose rails are not splines is fitted evenly, then halved along
its rails only where it still misses** (`fit::blend_net`, `nurbs::fit_net_refined`; #1030): a rail
whose second rate steps at its curve's knots — a drafted ellipse's rim cut aslant, moved along the
side's normal — is smooth but at a few lines, where an even fit at its most, 1024 stretches, stood
2.8e-6 off against `step::FIT`'s 1e-6 and the solid was refused. A face the even fit holds is
written as it was.

## What a STEP file writes is in the standard's parameters

**Gate:** `step_parameters::every_pcurve_lies_on_its_edge_at_the_edges_parameter`,
`step_parameters::a_lemon_is_written_as_a_degenerate_torus`.

**What the file writes is in the standard's parameters** (#993 stage 1, `step::step_uv`,
`step::turned`): a face's curves in its parameters are written as ISO 10303-42 reads the surface. A
cone's `v` runs along its axis there, `C + (R + v tan α)(cos u x + sin u y) + v z`, so the file's
`v` is the kernel's (along the generator, as OCCT's is) times `cos α` — written as the kernel's,
every pcurve on a cone lay off its edge (a drilled frustum's traced edges by 2.5 mm, which OCCT read
1.4e-4 off in volume). A lemon (the kernel's torus of negative major radius, which a
`toroidal_surface`'s positive lengths forbid) is the `DEGENERATE_TOROIDAL_SURFACE` of major radius
`−big` with `select_outer` false, its curves at `(u + π, π − v)` and its face's sense turned. A
curve in a net's parameters is written as a line only where sixteen uneven samples find one (eighths
of a turn, where an affine torus's arc parameter and its angle agree by symmetry, found lines 0.075
mm off their edges), otherwise as the cubic within `EXACT`. Gates:
`step_parameters::every_pcurve_lies_on_its_edge_at_the_edges_parameter` (each pcurve, read through
the reader's evaluation of the standard, on its edge within `FIT + 2·EXACT`),
`a_lemon_is_written_as_a_degenerate_torus`.

## The faces on one sheet's net that share no edge are written on one surface

**Gate:** `step_shared_nets::faces_on_one_net_sharing_no_edge_are_written_on_one_surface`.

**The faces on one sheet's net that share no edge are written on one surface** (`step::face_nets`).
A face on a sheet's net is written on its own stretch of the net, its parameter box grown by a
sixteenth (`Net::segment`, the same surface at the same parameters, #1013; whole, the crossed tori's
union was a 2.4 GB file). The faces of one window of a swept sheet lie on its net side by side,
their boxes overlapping, and each stretch wrote the overlap again: the crossed tori's forward member
wrote 242 thousand poles of the 136 thousand in its nets. So faces are taken in the order written,
each into the first stretch of its net none of whose faces it shares an edge with, where the
stretch, the least box holding theirs, then holds no more poles than the two apart; else a stretch
of its own, and a net several faces share is written once. Two faces sharing an edge are never on
one surface: on a sheet's double curve the edge's two pcurves lie on two layers of the net, and only
their surfaces tell a reader which is whose (a reader takes two pcurves on one surface for a seam).
Nor two faces of two lumps: each solid is read on its own surfaces, so the halves of a block cut
through, on one net, read back on two. `step_check::Solid` reads the faces' surfaces as `face_nets`
writes them. `step_shared_nets::faces_on_one_net_sharing_no_edge_are_written_on_one_surface` is the
gate: a block under a patch slotted across its top, its top's two halves one surface and the file
read back to the same solid; cut through, no two lumps' faces on one surface, read back the same.

## A STEP file never states less than it holds

**Gate:** in the solver's suite `step_roundtrip::a_files_uncertainty_covers_the_solids_own`,
`step_roundtrip::a_lofts_file_states_what_its_fits_hold`, `step_roundtrip::the_sample_reads_back`.

**A STEP file never states less than it holds** (#993 stage 1, `step::write_stating`,
`step::statement`). The uncertainty a file states is the tolerance asked (at least 1e-7) where that
covers a quarter more than its geometry holds, and otherwise what it holds, rounded up to 1, 2 or 5
× 10ᵏ (`creased.sv` states 5e-5, a drill 1e-6, an exact solid 1e-7); `export::step`'s stage line
says when a file states more than was asked. What a file holds is, an edge, its distance off each of
its faces (measured afresh at 64 points, its curves' knots, halfway between them and every point a
pcurve's fit reads — not `Edge::tol`, which the kernel lets go stale) with the measured misses of
its curve, its faces' surfaces and its pcurves, and each vertex's tolerance.

Gates: `step_roundtrip::the_sample_reads_back` (no edge read looser than its file states, no curve
past `3 MOST + 1` points), `a_lofts_file_states_what_its_fits_hold`,
`a_files_uncertainty_covers_the_solids_own`, `a_toolpaths_pcurve_is_written_in_few_points`,
`a_drill_is_written_within_a_minute`, `the_curve_in_space_is_the_master_where_it_is_exact`, and in
the slow tier `a_family_wall_is_written`, `a_slid_contour_reads_back`,
`a_solid_read_is_written_again_within_a_minute`.

## A fitted pcurve is held no nearer than its edge stands off its face; no curve has over `3 MOST + 1` points

**Gate:** in the solver's suite `step_roundtrip::a_toolpaths_pcurve_is_written_in_few_points`,
`step_roundtrip::a_drill_is_written_within_a_minute`, `step_roundtrip::the_sample_reads_back`,
`step_roundtrip::a_loop_across_a_closed_nets_closing_reads_back`.

**A fitted pcurve is held no nearer than its edge stands off its face, and no curve is written in
more than `3 MOST + 1` points** (`step::MOST`, 4096 pieces): held to `EXACT` where the edge stood
1e-7 off its net, a toolpath's pcurve never closed in and fell to a polyline of millions of points
(a screw's whole turn 3.1 GB and 227 s, now 0.14 s). Past the bound a pcurve is left out, a seam's
two written both or neither — an edge needs only its curve in space, and the reader walks a face
without them — and a traced curve's cubic is written within what `MOST` pieces hold, the file
stating it.

## A wall closed round is written over the period its face lies on

**Gate:** `step_closed_walls::a_wall_closed_round_is_written_on_the_period_its_face_lies_on`; in the
solver's suite `helix::a_screwed_wall_is_written_and_meshed`.

A face stands on any period of its surface. The net fitted to a loft's or a face family's wall runs
over the first, and a reader holds a net to its own knots, so the net is moved by whole periods to
the one the face lies on (`fit::beside`): its knots are, its points and the face's pcurves are not. A
spring's wire, its seam's foot found 1.7e-15 short of the seam and walked on from there, lay on
`[1, 2]`, and its seam's far side was written at 2 on a net over `[0, 1]`. OCCT, which sees that the
net closes, read the right solid; a reader that does not sees a curve a width off its face. A
Boolean's faces are cut at the seam, so none lies across two periods; one that did would be refused
by the file's check.

## A fitted pcurve stays on its sheet, and the file's check reads every pcurve past the domain as a reader does

**Gate:** `step_corner_nets::curves_beside_a_collapsed_corner_stay_on_the_sheet`,
`step_corner_nets::a_curve_runs_straight_in_where_its_sheet_is_narrower_than_its_gap`,
`step_corner_nets::a_curve_off_its_sheet_is_not_verified`,
`step_corner_nets::a_curve_running_on_past_its_edge_is_verified`,
`step_corner_nets::a_curve_given_off_its_edge_is_stated`,
`step_corner_nets::chords_follow_an_edge_past_its_joint`.

`Net::point` holds a point at its domain's edge; another reader evaluates the net it was given
wherever the curve goes, on its end spans' continuation (`Net::d2_continued`). So a fit measured
through `Net::point` does not see a curve that leaves the sheet beside a corner the sheet is
collapsed at (a row of its poles one point): held at the edge, every place past it is the corner. An
edge standing a little off the sheet there makes such a curve: its foot's rate along the row is a
quotient by next to nothing, finite, and the cubic through it ran thousands of the domain's widths
off (CADGenBench 243 read and written again: OCCT read 644,553 mm³ of a part of 297,163 and called it
valid; 215: invalid).

- **At an end where the sheet is collapsed the curve arrives where its feet are heading, at the rate
  they head there** (`step::arrival`): along the row that is one point every parameter names the
  end, and the foot found there is any of them. Fitted to that foot, 5e-4 of the width from where
  the curve came in, a pole lay half the width off (CADGenBench 206, 238 and 242). On the way, a
  rate is read one-sided where the sheet is collapsed (`step::collapsed`), as where a foot has none.
- **Where the sheet is narrower on the way than the edge stands off it, the curve runs straight in**
  (`Arrival::narrow`), from as far back as the sheet is thirty times that wide, an eighth of the
  edge at the most: a foot there is whichever border is the nearer. Fitted to such feet, the curves
  of 242's fillets swung across the sheet at the point, and OCCT called four faces' wires
  self-intersecting. There the image is let stand off the edge by four times what the edge
  stands off its sheet, and the file states what it does.
- **A curve a file gave is written as it is, and the file states what it stands off its edge by**
  (`step::own_miss`), read at eight places between each two of its knots.
- **Chords, where no cubic closes in, follow the edge at their quarters**, joined at the edge's own
  breaks: at the middle alone, a bend inside a chord can cancel.
- **The fit is measured on the continuation, and off the domain nothing is near** (`step::image_off`):
  a piece past the domain is a miss, and is cut again.
- **`step_check::pcurves` holds the file to it**: along the edge's own stretch of its curve (a curve
  may run on past its edge, and there off the face; an arc's from where a reader starts it,
  `step::start_read`, as its pcurves are written), every pcurve's image, read past a net's domain on
  its continuation, stands within twice the stated uncertainty of the edge's curve at the same
  parameter, and on a net it stays on the domain within a hundredth of its width (sound files'
  own curves run 1.6e-3 past it). A file that does not is refused, naming the edge and the curve. A
  surface the reader seats by its faces (`Sheet::seat`), or whose parameters are no scaling of the
  file's, is not compared.

(OCCT's own reading of such a part written again is held to the solid's volume in the native tier,
by its plain rule and its adaptive one: gcs-cli's `brep_oracle`.)

## The representation a curve on a surface prefers is the exact one

**Gate:** `step_roundtrip::the_curve_in_space_is_the_master_where_it_is_exact`.

**The representation a curve on a surface prefers is the exact one**: `.CURVE_3D.` wherever the
curve in space is written as itself, `.PCURVE_Sk.` only where that curve is a fit and the `k`-th
pcurve is the kernel's own spline in the parameters of a surface written exactly.

## A face family's wall and rails turning at their stations' joints are fitted piece by piece and joined in value

**Gate:** in the solver's suite `step_roundtrip::a_family_wall_is_written`.

**A face family's wall and its rails, turning at their stations' joints, are fitted piece by piece
and joined in value** (`step::family_pieces`, `fitted_stretches`): a net smooth across the joints
stops 1.7e-2 off at its cap of rows.  Each piece's grid is doubled only the way it misses
(`nurbs::fit_net_each`): a ball's ring along a spline ellipse needs its columns round the tube,
never its rows along it, and doubled alike was written as 7233 rows of 129 (381 MB, 14 s) where 566
hold it.

## A face on an offset is written as OFFSET_SURFACE of its sheet's net, so a solid read with one is written again

**Gate:** `step_roundtrip::an_offset_read_is_written_again`.

A face on an offset is written as `OFFSET_SURFACE` of its sheet's net, so a solid read with one is
written again.

## The kernel writes every solid its reader reads

**Gate:** `step_rewrite::every_solid_read_is_written_again`,
`step_rewrite::the_corpus_is_written_again`.

**The kernel writes every solid its reader reads** (#993 stage 2): a body a file gives is exported
again, so `step::write` and `step_check` are handed B-reps the kernel did not build, and write each
exactly or refuse it with a reason — never a panic, which aborts the wasm build.

A `Brep` whose indices leave its arrays, or whose geometry holds no finite uncertainty, is refused,
not followed. Gate: `step_rewrite::every_solid_read_is_written_again` (every checked-in file the
reader reads, and nine written by hand — a prism on extrusions of lines, upright and aslant; an
extrusion of a circle, of a circle aslant read as an ellipse, of an ellipse; a revolution of a line
along its axis and meeting it, of a circle and of an ellipse beside the axis — each written again,
verified, and read back the same solid, every face on its original surface; the nine panicked the
writer); `step_rewrite::the_corpus_is_written_again` (a tool over `$STEP_CORPUS`): the 32
CADGenBench inputs each written again, verified and read back the same, 217's drilled void as a
`BREP_WITH_VOIDS`.

## A surface swept or turned from a line, a circle or an ellipse is written as STEP's own entity over that curve

**Gate:** `step_rewrite::every_solid_read_is_written_again`; in the solver's suite
`step_roundtrip::a_slid_contour_reads_back`.

**A surface swept or turned from a line, a circle or an ellipse** (`Surface::Extrusion`,
`Surface::Revolution`, which a reading makes of a file's `SURFACE_OF_LINEAR_EXTRUSION` or
`SURFACE_OF_REVOLUTION`, a cone's nappe turned from its line) **is written as STEP's own entity over
that curve** (`Out::swept`): the standard's two sweep any curve over its own parameter, as the
kernel's do — the extrusion `C(u) + v V`, the revolution the curve turned by `u` — so the face's
parameters are the file's and its pcurves are written in them unchanged, a line's vector its own `d`
(unit direction and length) so its parameter is the line's. It is not written as the exact rational
net: the net would replace the file's surface by another form of it, its parameters the arc's and
not the angle's, and a second reading would give a net where the first gave a revolution. A curve no
entity of the standard writes is refused (a turned contact's meridian and a slid contour keep their
fitted cubic, #780, #805). `step_check::verify` holds a swept surface's axis (a revolution's point
and direction) or vector (an extrusion's direction and length) and its curve — a line's point,
direction and length, a conic's placement and radii, a spline's degree, poles, knots and weights —
to the solid's (`Solid::of`, a curve the writer fits checked for a spline alone), and an offset's
distance and basis net; `step_roundtrip::same` compares those numbers too, as it does every other
surface's, a curve the writer fits held as `verify` holds it — the axis or vector the solid's and
the curve read a B-spline, the fit's numbers no solid's (`a_slid_contour_reads_back`,
`leaning_ring.sv`'s extrusion of a slid contour, refused while `same` compared the fit's 650 numbers
with the solid's five).

## A body is written as the solids it is

**Gate:** `step_rewrite::lumps_and_voids_are_written_as_the_solids_they_are`,
`step_rewrite::every_solid_read_is_written_again`, `layers::step_does_not_name_step_read`.

**A body is written as the solids it is** (#993 stage 2, #1081, `step::lumps`). ISO 10303-42 holds a
`closed_shell` to be a `connected_face_set` (its faces, with their edges and vertices, connected), a
`manifold_solid_brep` to be bounded by one outer closed shell, and a `brep_with_voids`'s voids to be
closed shells inside it, apart from it and each other: so a `Brep` whose faces fall into several
components by the edges they share is no one closed shell, and one written so (every face in one
`CLOSED_SHELL`, as `step::write` did) does not conform, and what a reader makes of it is that
reader's guess. Its shells are read from the `Brep`'s own certified `shells()` and `lumps()` when
present, or nested by `query::nesting` (the one rule both the writer and `step_read` share, without
`step` ever naming `step_read`: each faces out, a lump, or in, a void, a void inside the lump nearest
about it), and
each lump is written as its own `MANIFOLD_SOLID_BREP` among the representation's items (as the
reader reads several solids in one product's shape), a lump with voids as a `BREP_WITH_VOIDS` whose
voids are `ORIENTED_CLOSED_SHELL`s of orientation `.F.` (as OCCT writes them and the reader reads
them): each void's closed shell faces out of its void, a closed shell of its own, every face's sense
and loops turned, and the oriented shell turns it back. A lump inside a void is a solid of its own.
The faces are written lump by lump, its outer shell's then its voids', each in the `Brep`'s order;
one shell is one solid whatever it faces, as before. Shells that nest as no solid's do are refused
at the write. `write_assembly` writes a part so (each of its solids styled), and
`step_check::verify` walks what was written: as many solids and shells as the lumps say, each void
an oriented shell turned, each face's sense in its solid (its shell's turn undone) the solid's.
Gate: `step_rewrite::lumps_and_voids_are_written_as_the_solids_they_are` (a block with a void
holding an island, a block with two spherical voids, two blocks apart: their solids, voids and
turned shells counted, verified, and read back the same body twice over), and OCCT's
`void_ap214.step` in `every_solid_read_is_written_again`.

## A part's marks are written beside its solid, as curves of its shape

**Gate:** `step_marks::a_parts_marks_are_written_as_curves_of_its_shape`,
`step_marks::a_file_is_held_to_its_marks`, `step_marks::a_mark_a_file_would_only_fit_is_refused`.

A `step::Mark` is a named stretch of a line, a circle, an ellipse or a B-spline carried with a part: a
score, a bend. `write_marked`, and a `Product`'s `marks` in `write_assembly`, write a part's marks as
one `GEOMETRIC_CURVE_SET` in a `GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION`, in the part's
own context and related to its B-rep's representation by a `SHAPE_REPRESENTATION_RELATIONSHIP`: each a
`TRIMMED_CURVE` between two parameters, named, or a whole conic the conic itself. The solid's entities
are what they are without, and a part with no marks has none of this. Any other curve, which a file
would state only fitted, is refused by name. The file is held to its marks (`step_check::verify_marks`,
`verify_assembly`): each part's, in order, by name, curve and trims, and no set of curves besides.
