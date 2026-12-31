# Geometry

Part of [the kernel's contract](README.md): curves and surfaces: their kinds, parameters, feet,
enclosures, nets and fits, and their images under an affine map. Read it when you touch `geom`,
`nurbs`, `affine`, `enclose`, `plane2`, `cubic`. Each rule is a heading that states it; its **Gate**
names the tests that hold it, by module and name — in this crate's `tests/` unless said to be in the
solver's suite, which is geomsolver's `rust/gcs-core/tests`. An issue number (#n) says where a rule
came from; what a case read before the rule held is in [history.md](history.md).

## Even steps along a curve are no evidence of how it runs

**Gate:** `waves::a_tool_beside_a_wavy_wall_is_cut_as_the_wall_stands`,
`waves::a_wavy_edge_is_meshed_as_it_runs`, `waves::a_wavy_rim_is_written_as_it_runs`,
`even_steps::a_wall_waving_across_an_edge_crosses_it`, `even_steps::a_rim_waving_about_a_bore_crosses_it`,
`even_steps::a_curve_dipping_to_a_line_between_two_crossings_crosses_it_twice`,
`even_steps::a_side_rippling_across_a_plane_does_not_lie_in_it`,
`even_steps::an_edge_with_marks_a_rounding_apart_is_drawn`.

**Even steps along a curve are no evidence of how it runs**: a rim of sixteen waves stands on one line at
its every sixteenth, and one of sixty-four too. Whether a chord follows a curve is asked at the curve's own
**marks** besides (`Curve::marks`): each of a spline's spans' ends and as many places evenly between them as
its degree, a trace's own points, and every eighth of a turn of a curve that turns as it runs
(`CurveDefinition::turning`, which a definition that comes round answers) — a line has none, nor a circle or
an ellipse, whose chord stands off it in its middle until it is a whole turn. What asks it: a face's outline
(`query::Outline`), an edge's mesh (`mesh::edge_params`), and a pcurve's fit (`step`'s). A claim about the
whole of a stretch — that an edge lies on a face, or along a meeting, or that a curve never leaves a vertex
— is read at even steps and then at every mark (`Curve::read_over`). That one curve lies along
another is asked of **both** (`boolean`'s `marks_near`): either may be the one that waves, about an arc with no
marks of its own. And that a side of a surface's box lies in another surface is read between the marks of
either (`meeting::side_places`), the branch laid only where its fit comes as near the side. Two marks may stand
a rounding apart: a chord between them has no middle and is cut no further. A loop's area says which way it turns by `topo::green_area`, never by a polygon of fixed
steps.

## An affine map carries a solid onto its image exactly

**Gate:** `affine::a_kind_is_its_own_image_where_it_has_one`,
`affine::a_curves_image_is_its_points_images`, `affine::an_affine_maps_algebra_holds`; in the
solver's suite `affine::every_kind_of_face_maps_to_its_image`.

**An affine map carries a solid onto its image exactly** (`Brep::mapped`, `affine::Affine`, any
invertible `p ↦ M p + t`): its topology and pcurves are the solid's own, because every surface's and
curve's image keeps their parameters. A kind whose image is a kind of its own is written so
(`Surface::mapped`, `Curve::mapped`, each saying what its parameters become): a rigid map moves it,
a similarity scales it (a sphere stays a sphere, a cone a cone), a plane is a plane on its frame
made orthonormal again (its pcurves carried by the 2D map of its parameters), a B-spline its poles
mapped, a line a line at the speed the map gives it, a circle or an ellipse an ellipse about its
principal axes started where the map takes its start, a traced curve its points and surfaces, a
blend carried along a line the blend of its edges' images. Anything else is wrapped,
`Surface::Affine` and `Curve::Affine`, `A(S(u, v))` over the preimage's own parameters: an ellipsoid
is a sphere's image (`build::ellipsoid`, brep-bench's geometry/ellipsoid and ellipsoid-half), an
elliptic cylinder a cylinder's, a sheared torus, revolution, extrusion, screwed blend or face
family's wall theirs.

## Of an image, what is measure is measured in space and what is incidence is read in the preimage

**Gate:** `affine::a_boolean_of_images_is_the_image_of_the_boolean`,
`ellipsoid::an_ellipsoids_foot_is_its_nearest_point`; in the solver's suite
`affine::every_kind_of_face_maps_to_its_image`, `face_family::a_family_mapped_is_its_image`.

**What is measure is measured in space; what is incidence is read in the preimage.** A wrapped
surface's foot is the nearest point in space's own metric (the next rule), and its signed
distance the distance there, on the side the preimage's says; past the edge of a patch it is read
on, a canal's by its own formula, any other's along the normal at the edge. Where it meets another surface is
where its preimage meets that surface carried back, found in the preimage's closed forms at the
tolerance shrunk by the map's greatest stretch and mapped back (`ssi::intersect`'s `pulled_back`: a
plane meets a sphere's image in an ellipse, a box's sheared faces each other in lines); traced where
the other, carried back, is still an image, or where the preimages have none. A line meets one
likewise (`query::curve_surface`); two images are one where their preimages are, or their quadrics'
forms agree (`ssi::same`). A map reversing space walks every loop the other way round, and a face's
sense follows its normal's image (`M⁻ᵀ`, by the sign of `det M` and of its parameters' map). An
image is not of revolution and has no offset in closed form (an offset puts its face on its exact
net, whose offset is read exactly: `fit::on_nets`). STEP has no image of a surface: each wrapped
face is written as its preimage's exact net over the parameters it reaches, poles mapped
(`step::face_net`, the net a sheet, a loft's face and a family's wall are written as too: one turn
of a rational circle by a sphere's or a torus's meridian, a cylinder's or a cone's generator, a
revolution's spline, an extrusion's spline by its step; a blend's or a family wall's fitted net),
its pcurves fitted in the net's parameters (`nurbs::arc_parameter`, a quarter arc reaching the angle
`θ` at the fraction `τ` where `τ / (1 − τ) = sin(θ/2) / sin((d − θ)/2)`) and measured on the net. A
sheet's face is written on the net cut to its parameter box grown by a sixteenth, and on the whole
net where that box reaches the net's ends — within a part in 10⁹ of its domain, so a net fitted over
the box its face was read to and read to again a rounding inside is not cut a sliver short of its
end (the drill's flute, `step_roundtrip::a_drill_is_written_within_a_minute`, #1034).
`affine::every_kind_of_face_maps_to_its_image` (every kind under a shear, a skew stretch, a
reversing map and a similarity: valid, `|det M|` times the volume, mapped back itself, its nets its
surfaces, read back from STEP, meshed closed),
`affine::a_boolean_of_images_is_the_image_of_the_boolean`,
`face_family::a_family_mapped_is_its_image` and the `ellipsoid::` tests are the gate.

## Every kind of surface promised the nearest point is read there

**Gate:** `nearest_census::every_kind_promised_the_nearest_point_is_read_there`.

**`Surface::inverse` is the nearest point there is, to a billionth of the surface's size, of every kind but a
sheet's offset, a pipe about a curve and what a feature defines without saying so** (a face family's wall),
whose foot is one of the normal's (#699). The gate reads one or two of each kind promised at points on it,
beside it, about it and far off, against a scan; its list is a match on `Surface`, so a kind added is placed
there or the suite does not build. A kind that comes to be searched whole is moved to the list with it.

## An image's foot is the nearest there is, to a ten-billionth of its size

**Gate:** `affine_feet::an_images_foot_is_its_nearest_point`,
`affine_feet::a_strongly_stretched_images_foot_is_its_nearest_point`,
`affine_feet::a_foot_is_found_where_a_whole_circle_is_as_near`,
`affine_feet::a_foot_is_found_where_one_section_is_as_near`,
`affine_feet::an_images_edge_is_read_at_its_nearest_point`,
`ellipsoid::an_ellipsoids_foot_is_its_nearest_point`.

**An image's foot is the nearest there is** (`affine::Mapped::inverse`, `MappedCurve::inverse`,
#699). The preimage's foot is nearest in the preimage's metric, not in space's: gone down from alone,
it stopped short of the nearest point or came to rest on another stretch of the surface for one point
in seven about the kernel's own images, by as much as three times the solid's size. It is a place to
begin from and no more.

* **A sphere's, a cylinder's and a cone's image has a closed form** (`Quadric`, its principal axes by
  `util::linalg::sym_eigen`): Eberly's bisection for the first two (`ellipsoid_foot`,
  `ellipse_foot`), and for the elliptic cone the one root of its own such function on each side of
  its apex (`cone_feet`), so `Surface::feet` gives a face trimmed to one nappe that nappe's.
* **An extrusion's is a plane curve's**: its rulings are parallel still, and the foot is that of the
  curve's shadow along them (`ruled_foot`).
* **A torus's or a revolution's that is one of revolution still**, stretched along its axis, is its
  meridian's (`turned_foot`): on the axis every turn is as near.
* **Any other's, and a curve's, is searched whole** (`nearest`): a part of the patch is passed only
  where its enclosure proves it no nearer — by its box, its slope, its mean value, or its second
  partials (`enclose::surface_second`, `curve_second`) — and halved otherwise, to 1e-10 of the
  image's size. The parts a search begins from are cut once and kept with the image, each with what
  it encloses (`nearest::Tiles`); what is kept is the image's alone, never what a point asked, so a
  foot is the same whatever was asked before it. They are found through a tree, and none is begun from
  that stands farther than another's far corner (`Tiles::near`). Where a whole curve of the image is as near, to a
  rounding, the search still ends, proved, in some quarter of a second. A trace's enclosure is measured where it is not proved, and a tube about a spline has
  none: the first is as good as its measure, the second is read at a grid's places, and the build's
  profile counts either (`a foot not proved the nearest`).

A foot is held to its patch, as the preimage's is; so a cut of a canal's image is sought over the
patch alone, as a canal's is (`boolean`, its `unseen` search). `inverse_near` keeps the foot Newton's
method finds from its hint where that stands on the surface or no other is nearer; `foot_from`
answers from its hint alone.

## A foot in hand is kept where nothing is nearer by more than rounding

**Gate:** `swept_envelope::every_worm_face_covers_the_closed_form_contact_times`; in the slow tier
`swept_folds::thread::the_strip_road_closes_where_a_fold_crosses_a_rail`.

**A search answers the foot it began from, to the last bit, unless another place is nearer by more than the
rounding of the two distances** (`nearest::nearest`, #699), and it begins from the foot the shape's own
Newton's method settles on: a cut edge's from its sheet's own `v` at the point, not from the edge's end.
A foot is read again beside others — a rail's crossing on the rail and on the sheet it bounds — and one
swapped for another as near moved by its last digits: a thread's boundary was left open
along a piece of rail 6.7e-6 long.

**Most are told the nearest with no search** (`nearest::stands`, a spline's): every part near stands off
by its box or by its end, but the one the foot is in, which is convex with no slope at the foot. A foot
not told so is searched for as any other.

## A swept section's foot is the nearest there is, to a ten-billionth of its size

**Gate:** `blend_feet::a_swept_sections_foot_is_its_nearest_point`,
`blend_feet::a_point_between_two_near_arms_is_read_on_the_nearer`,
`blend_feet::a_bar_turned_seven_quarters_is_read_at_its_walls_nearest_points`,
`burial::a_point_passing_a_coils_turns_is_read_on_the_turn_it_is_nearest`,
`swept_closed::a_balls_pipe_is_inverted_off_its_spine`,
`enclosures::a_point_carried_back_over_a_stretch_is_boxed`.

**A swept section's foot is the nearest there is** (`blend::Blend::inverse`, #699). Its searches settle
on a foot (`Blend::foot`) — from the last one, the turns that face the point, or a grid — that is the
nearest for a point of the patch and was not for a third of the points about one, by up to four fifths
of the patch's size. That foot is where the whole patch's search begins (`nearest`, as an image's); a
ball's pipe is read off its spine instead, exactly.

* **The stretches a coil passes near a point in are told for its whole section at once**
  (`Shape::near`): a box of a coil's patch is as long as the stretch it is carried, one of its section
  as wide as the section, so the point is carried back along the screw and held to the section's own
  boxes, kept with the patch, before any curve is read. Its box carried back over a stretch is read in
  closed form, in floats with a margin past their rounding (`enclose::carried_back`): some hundreds are
  read a point, and by intervals' turns they were three parts in four of the search.
* **A part whose two rates run nearly one way is judged across its valley** (`nearest::valley`): a
  section a few degrees off the way its screw carries it was halved a thousand times a point, its
  distance convex by less than its rates' enclosures told.
* **A stretch that begins on a break is held to its side of it** (`Blend::stretches`): rounded outward
  past a knot it encloses both sides' rates however short it is.

**What a search encloses is kept with the patch** (`nearest::Tiles`, `blend::Sections`, `Arcs`, `Stretch`),
since none of it is of the point sought from: a part halved for one point serves every point beside it, and
a section's edges enclosed over a stretch of `u` serve every place the carry takes them. Kept or enclosed
again the numbers are the same, so a foot never depends on what was asked before, and there is a bound on
how much one patch keeps. The section and its carry are halved together, whichever runs the wider in space
(`Blend::near`): a short section carried far nearly along itself is a strip its coarse boxes all slant
across, and ten thousand points beside one each enclosed a hundred and thirty of them afresh.

* Beside a fold, and between two sheets a hair apart, the search goes on until every part is told from the
  nearest, as anywhere (`blend_feet::a_point_between_two_near_arms_is_read_on_the_nearer`); no distance
  seen to be safe stands in for that.

**A foot carried on from a hint is the hint's, not the nearest** (`Surface::inverse_near`): a point within a
millionth of the patch's size of it is an edge's point on the face, and where the patch passes through itself
beside a fold it lies on both sheets, the nearer by rounding and the edge's by the hint. Given the nearer
there, a groove cut at its sheet's double point was refused as folded
(`swept_contacts::a_narrow_swallowtail_is_cut_at_its_double_point`). The nearest is `Surface::inverse`'s.
So what walks along an edge or a curve on a face asks `inverse_near`, and what answers a distance or a side
asks `inverse`: how far a file's edge stands from its face (`step_read`), and a solid's nearest point
(`Located`). A point read along a path keeps the distances it stood from each face and edge, by which one far
enough is passed over, and not its feet: read on from them it stayed on the part it set out beside, and was
buried 0.30 deep in a coil's wire 0.2 through
(`burial::a_point_passing_a_coils_turns_is_read_on_the_turn_it_is_nearest`).

**The side of a patch keeps the foot the searches settle on**: it is of the patch carried on past its
edges, not of its nearest point (`Surface::side`, through `SurfaceDefinition::foot`).

**An edge's own point is Newton's from its hint up to ten times that far off** (`Surface::inverse_beside`), or
to the edge's gap: an edge laid to the tolerance stood three times the millionth off a small patch, and a
search of the whole patch proved Newton's place the nearest at each of 18,000 such places.

## A point held to a bar asks whether a curve passes within it, and not for its foot

**Gate:** `nearest_census::a_threads_cut_edge_is_read_at_its_nearest_point`,
`nearest_census::a_splines_needle_is_read_at_its_nearest_point`,
`nearest_census::a_many_turned_rail_is_read_at_its_nearest_point`.

`Curve::passes(p, reach)` says whether any place of the curve is as near (`nearest::passes`, #699): one is
the proof that it does, and that none is asks only that each part stand as far as `reach`, most by their
boxes. Its foot (`Curve::inverse_within`) is sought where it does. The Boolean holds points to its tolerance
by the ten thousand, nearly all far from the curve asked of, and a proof of each one's foot took half of a
screwed box's build. A foot whose distance is used, or compared with another's, is `inverse`'s.

## A rolled polyhedron's contact patches are read at their nearest point

**Gate:** `contact_feet::a_contact_patchs_foot_is_its_nearest_point`.

**The foot of a point on a contact patch, its polyhedron's edges rounded or sharp, is the nearest there
is**, to a ten-billionth of the patch's size (`contact::native::nearest_from`, #699). Newton's method from
the patch's middle and corners settled on another for one point in five, and for some points of the patch
itself. That foot is where the whole patch's search begins (`nearest`), and is what its side is read from
past its edges, as a swept section's is.

**A patch's equations are written once and read to the order asked** (`contact::partials`): a point and its
rates in `First`, its second rates in `Second`, over floats or intervals, and in the jets' cubic series only
where a third rate is wanted. Read in that series throughout, a point cost some fifty times as much, and a
search up to a second and a half to begin.

## A clamped cubic with four poles is evaluated in its Bernstein basis

**Gate:** `brep::a_cubic_bezier_and_its_quartic_have_the_same_two_derivatives`.

**A clamped cubic with four poles is evaluated in its Bernstein basis** (`nurbs::with_basis`),
including the first two derivatives scaled by its knot interval; other knot vectors still use Cox–de
Boor. Rational curves use the same basis in homogeneous coordinates as before.
`brep::a_cubic_bezier_and_its_quartic_have_the_same_two_derivatives` checks it against degree
elevation over translated and scaled domains, with and without weights, at the ends and outside the
domain, and checks that an unclamped cubic keeps its own basis.

## A curve one feature makes is a definition that feature holds, read through what it answers

**Gate:** `defined_curves::a_curve_defined_outside_the_crate_is_read_as_every_curve_is`,
`defined_curves::two_defined_curves_are_one_where_their_definitions_are`,
`layers::no_module_names_a_higher_layer`.

**A curve one feature makes is a definition that feature holds** (#1083): `Curve::Defined` holds a
`geom::CurveDefinition` in the feature's own module, and every reader of a curve — `geom`'s
evaluation, foot, box and domain, `enclose`'s certified enclosure, `affine`'s image, `ssi`'s cut of
an extrusion, `step`'s fitted curve — reads it through what the trait answers and never by its
type, so `geom` names none of them. A definition answers its kind and whose it is (as a refusal
names it), its point and two derivatives, its enclosure over a stretch, its span, period and
breaks, its box and speed, its foot, and its images under a rigid motion and a reflection. What
it may answer defaults to a refusal, never a guess: no foot refined from a hint (its surface's
foot read whole, its size none), no plane it lies in (an extrusion's cut by a plane square to it
traced), and no image under an affine map but its rigid motion's (any other wrapped,
`Curve::Affine`). Two are one curve where their definitions are of
one type and equal by its own `PartialEq` (`Same`); a curve of the core is never one. A
definition is read back as its type (`Defined::of`, `Curve::defined`) only by the feature that made
it (a profile's trochoid written back as its stroke, a sweep's dump) and by a closed form of a pair
it is one of (a plane's cut of a slid contact's extrusion, a circle's crossing of a turned contact,
a fan's rail held to a stretch of its wall), whose module stands no lower than the definition's —
so a definition a lower layer reads in closed form stays in the geometry layer. The closed core —
the kinds whose pairs have closed forms, and those not yet moved out — is matched exhaustively as
before. Defined are a point's path under turns and slides (`trochoid::Trochoid`, the features
layer's), a turned and a slid contact (`turned::Turned`, `slid::Slid`), a face's edge carried along
its normal (`parallel::Parallel`), a face family's rail and rim (`family::Rail`, `family::Rim`),
and a swept section's patch's rail and a plane's cut of a screwed sheet (`blend::Iso`,
`blend::SheetCut`); a curve defined outside the crate is read as every curve is.

## A surface one feature makes is a definition that feature holds, read through what it answers

**Gate:** `defined_surfaces::a_surface_defined_outside_the_crate_is_read_as_every_surface_is`,
`defined_surfaces::two_defined_surfaces_are_one_where_their_definitions_are`,
`layers::no_module_names_a_higher_layer`.

**A surface one feature makes is a definition that feature holds** (#1083), as a curve is:
`Surface::Defined` holds its frame and a `geom::SurfaceDefinition` in the feature's own module, and
every reader reads it through what the trait answers. A definition answers its kind, its point and
two partials, its enclosure over a square, its domain, periods and breaks, its box over the
parameters a face on it reaches, the length over which it turns, the size its foot is judged by, its
foot from a hint and cold, and its images under a rigid motion and a reflection (refused in its
feature's words where it has none). What it may answer defaults to what the surface does not have:
not ruled, not a sheet, no image of its own kind under an affine map (wrapped, `Surface::Affine`,
or under a scaling refused), no parallel stood off it. Two are one surface where their definitions
are of one type and equal by its own `PartialEq`; a definition is read back as its type
(`Surface::defined`, `Surface::defined_shared`) only by its feature and by the closed forms of a
pair it is one of, whose module stands no lower. Defined are a swept section's patch
(`blend::Blend`) and a face family's sheet (`family::Sheet`). An affine image (`Surface::Affine`,
`Curve::Affine`) and a sheet's offset (`Surface::Offset`) stay in the core: each wraps another of
any kind and no one feature makes it — the image is the geometry layer's own map, read wherever it
is met by pulling the pair back to its preimage, and the offset is what a file's `OFFSET_SURFACE`
reads as, what a ball rolling on a sheet centres on and what a sheet's face thickened lies on —
so each is read by every reader as the core is, not through a definition. So does a plane curve's
pipe (`Surface::Tube`), the torus's own continuation, scaled, reflected and enclosed in closed form.

## A plane's cut of a screwed sheet is read at its nearest point

**Gate:** `nearest_census::a_threads_cut_edge_is_read_at_its_nearest_point`,
`enclosures::a_planes_cut_beside_a_ruling_it_holds_is_enclosed_as_finely_as_it_is_read`.

A `SheetCut`'s foot is the nearest there is over `[0, 1]`, searched whole (`nearest`, #699) by its
enclosure and its second rate, `C″ = 2 u′ S_uv + u″ S_u + S_vv`. Where the cut runs off to infinity
nothing encloses it, and how near it comes is told from below by its ruling: `|u| ≥ |α|/|β|` lengths
of it from its start (`SheetCut::runs_off`), read once a part and kept; a part four times the sheet's size off
is cut no finer beforehand. A search halves on beside such a place (`Shape::halved_on`): given up at a
thirty-second of the cut, as a shape that encloses nothing is, a cut of four turns lost the good
stretch beside it, and a point 0.24 off it was put 17.8 off. Newton's method from the sheet's own `v` at the point
rested on another of the turns the cut runs through: a hobbing worm's flank cut off square, read at
244 points about it, was given a farther place of the cut or of its edge in 115 of 488 readings. A
point beside that worm read 12.17 from an edge 9.64 off, so another edge as its nearest feature, and
10.8 inside a tool it stands outside.

**Beside a ruling the plane holds, the cut is enclosed by its divided differences** (`SheetCut::u_held`):
`α` and `β` both vanish there, and `−α/β` in intervals divides their rounding by the way from the
ruling, its rate by the square of it, however short the stretch. Within a tenth of a radian `α/δ` and
`β/δ` are enclosed instead, from the series of `α` and `β` about the ruling with their remainder. Without
it a point 1e-9 to 3e-8 off the cut of a screwed bar's side was read against a million parts, seven
seconds, and its foot not proved.

## The point of a cone or a torus nearest a point is read across its axis

**Gate:** `swept_apex::behind_a_point_is_outside_the_tool`.

**The point of a cone or a torus nearest a point is read across its axis** (`Surface::inverse`, #721
G5): a cone's generator runs on past its apex into the other nappe, and a spindle torus's meridian
circle (`r > |big|`) crosses its axis to make the lemon, so each one's meridians in the half-planes
either side of the axis are one curve. The nearest point lies on the meridian in the point's own
half-plane (`u`) or the opposite one (`u + π`, the point at `−ρ` there), whichever is the nearer;
where the meridian reaches no farther than the axis (an ordinary torus, `big ≥ r`, the near circle
always nearer by the triangle inequality, the far one not measured) the own one is, as before. A
face trimmed to one side of the axis may hold only the other foot: `Surface::feet` gives both, the
nearer first, and the tool's material (`read::Boundary::nearest`) takes the nearest the face holds;
a foot at a pole or an apex (a degenerate edge's point) says no side, the face's chart having no
normal there (just past a cone's apex it reads the other nappe's), and the point's place decides.

## Each kind of curve and surface encloses its point and first derivatives over a box of its parameters

**Gate:** `enclosures::every_kind_of_curve_is_held_by_its_enclosure`,
`enclosures::every_kind_of_surface_is_held_by_its_enclosure`,
`enclosures::a_sheets_offset_is_held_by_its_enclosure_to_its_poles`,
`enclosures::a_long_curves_kept_span_forms_enclose_as_its_spans_blossomed`,
`enclosures::a_box_across_a_repeated_knot_closes_on_the_nets_point`.

**What a kind of geometry is** (`enclose::Enclosed`): each `Curve` and `Surface` kind encloses,
once, its point and first derivatives over a box of its parameters — a non-rational B-spline curve
or net of degree below `enclose::BEZIER`, over a box within its domain and a few spans, by its
spans' Bézier forms restricted to the box: their control points blossoms of its poles at the box's
ends (the patch over the box in their hull), its partials' the difference nets' alike, each hull
widened by a bound on its rounding (`Net::restricted`, `BSpline::restricted`) — tighter than de Boor
read in intervals, which loses the blending's dependence on the one parameter, and read in floats;
over many spans the hulls of its poles and their differences (`Net::hulled`), the spans counted and
never the knots between, so a box a hair wide across a knot five times over is read as its two
spans' and closes on the point as it narrows
(`enclosures::a_box_across_a_repeated_knot_closes_on_the_nets_point`); a long curve's spans
it covers whole read off their Bézier forms blossomed once for the curve and kept
(`enclose::span_forms`, the same enclosure,
`enclosures::a_long_curves_kept_span_forms_enclose_as_its_spans_blossomed`); a stretch a rounding
past a curve's domain read as the curve is there, clamped, its derivative with nought; a rational
one, or one of a higher degree, by de Boor's algorithm in intervals span by span, the hull over the
spans — a rational one's quotient taken span by span and the hull after, across a few, since at a
knot as many times over as the degree the homogeneous rates step where the curve's own need not
(`enclosures::a_rational_splines_smooth_knot_is_enclosed_as_beside_it`), a rational net's alike; lines, conics, quadrics, the torus, extrusions, revolutions, blends and their carries, a face
family's runs by their own formulas in intervals; affine images through the map; **a sheet's
offset** (`enclose::offset_enclosed`): the sheet's point and its unit normal from the sheet's
partials where `S_u × S_v` stays off nought — and there its partials by Weingarten's, `N_u` the part
of `n_u / |n|` square to `N`, from the net's second partials (`Net::second_partials`: the
homogeneous form's difference nets taken twice, restricted to the box by blossoms, and `S_uu = (A_uu
− 2 S_u W_u − S W_uu) / W` and its kin in intervals), so a ray's crossing of an offset is certified
as any surface's (a writer's read-back of a hollowed spheroid took 48 s refining boxes it could not
certify, now 1.4 s) — and beside a row of its net collapsed to one point (a pole: an ellipsoid's net
at its ends, held there exactly by `step::face_net`, `cos(π/2)` not being nought) from the net
divided by its collapse — over the end span `S − P = τ R`, `R` a rational net of the same weights
(each Bernstein polynomial of the row's side divided by its factor of `τ`, raised to its degree
again), so `S_u × S_v = τ (R_u × R / Δ + τ R_u × R_v)`, whose bracket `R`'s enclosure bounds off
nought at the pole itself (`enclose::pole_normal`); else every unit vector, within `|d|` of the
sheet; a box past the domain by a rounding read at its edge, as a net's is, and farther past it (the
sheet carried on) nothing; beside a pole its partials not enclosed, so a box there is excluded and
never certified (`enclosures::a_sheets_offset_is_held_by_its_enclosure_to_its_poles`); a curve
carried along a sheet's normal onto its offset (`parallel::Parallel`) through its foot where its
face's pcurve gives it, its rate then unread; turned and slid contacts by their own jets; a plane's
cut of a screwed sheet by `−α/β` and, beside a ruling the plane holds, by divided differences
enclosed by the mean value; a trace proved (#1034, `enclose::traced_piece`) where both its surfaces
bound how fast their normals turn (`ssi::curvature_bound`): within `ℓ` of a piece's start each
normal stands within `κℓ` of its value there, so the meeting's tangent within a cone of `asin(ε /
sin θ)` about its own; turned to the piece's chord it climbs it at `c` at least, so the arc reaches
the plane through the piece's end within `|chord| / c ≤ ℓ` and, the system of both surfaces and that
plane having no singular Jacobian there, reaches it at the end itself — the arc in the ball, its
tangent in the cone, its point by the mean value; halved where `ℓ` is not shown; a piece a rounding
or two long, whose ends say nothing of a chord, in the ball its rate cannot leave
(`enclosures::a_trace_cut_a_rounding_from_its_own_point_is_proved`); **where one of its
surfaces is a sheet**, whose normals' turning has no closed bound (`enclose::sheets`), in the
parameters of both: the Krawczyk operator over a box about its ends' feet, landing inside it at every
height along the piece at once, shows one arc there and no other, its normals those the two
surfaces' enclosures give over the box — a box past a sheet's edge, or past a crease the piece ends
on, read on the sheet carried on from there, the arc within it where its parameter runs one way
between two ends within (`traced_meeting::a_trace_on_a_sheet_is_proved`); a stretch on a sheet
proved whole or measured whole; and only where no certificate holds (a touch, a sheet whose own
enclosure is not proved: a family's contact wall) by its own error bound, measured and said so
(`Patch::proved`).
Each is held to samples of itself over random boxes
(`enclosures::every_kind_of_curve_is_held_by_its_enclosure`,
`…::every_kind_of_surface_is_held_by_its_enclosure`). No reading depends on a bound written by hand
for a pair of types: `Net::second_bounds`, `blend_bounds`, `Heights::bounds` and the amplitude,
screw and helix bounds are gone, and every closed form's search reads its function written once over
`Num` (`isolate::Formula`), its value and rate enclosed by the same formula in intervals.

## Each kind of curve and surface, and a motion's pose, is read as a series over a box of its parameters

**Gate:** `series::a_series_is_a_truncated_ring`, `series::a_series_coefficients_are_its_derivatives`,
`series::a_series_is_cut_to_an_order_and_composed_with_a_map`,
`series::a_surfaces_series_holds_it`, `series::a_motions_series_holds_it`,
`swept_folds::the_threads_flank_read_in_series_holds_it`.

**Past the first derivatives** (#1121 §1): what a certificate asks of a function made of curves,
surfaces and a motion — a quantity read from their second partials, its gradient over a box — is read
in `util::taylor`'s series, every partial derivative to the third in three variables, its arithmetic
written over `Num`: in floats a truncated ring (a quotient times its divisor, a root squared, a
sine's and cosine's squares summed give back what they were made of, coefficient by coefficient), and
its coefficients the derivatives over their factorials; in intervals, each variable seeded as its box
(`Tay::var`), each coefficient encloses its derivative over the whole box. A partial of a series
(`Tay::partial`) is one order shorter, its cubic none of the derivative's. A product's coefficients
of an order are made of its factors' of no higher, so a formula wanted only to an order is summed
only so far (`Tay::times_to`: seven pairs of the 84 to the first order, the swept wall's `F″` and
its rates), and a series at a point is read along a map of other variables by substituting the
map's powers (`Tay::composed`) — a function read along a box's map without reading it again. `jets` reads each kind in
them by its own closed form: lines and conics, the quadrics and the torus, extrusions and
revolutions, a spline by de Boor's rule span by span (each part of the box a span holds read over
it, their hull — a step written `d₀ + α (d₁ − d₀)`, which widens by the poles' difference rather
than their size: a side of a contact strip, near straight over 263 knots, read a hundred times
tighter for it), an affine image through its map, a definition by its own answer
(`CurveDefinition::jet`, `SurfaceDefinition::jet`: a trochoid by its exact jet, a blend between two
curves carried along a line or a screw by Rodrigues' formula, its ruling `a + v (b − a)`; read in
floats, by its `jet_at`, which those two answer in floats, the rest through their models); none for a
periodic spline, a traced curve, an offset or a tube. A trajectory's pose (`jets::motion`): a screw by
Rodrigues' formula and its rise, one seen from another, a twist placed, a path of pieces by the piece
the box lies in; none for a paced or general path; its body twist (`jets::body`) the axial vector of
`rᵀ ∂r/∂s` and `rᵀ ∂p/∂s`. For a screw seen from another, `jets::twist` subtracts the
observer's angular velocity and its velocity at the source's moving origin, rotated back
into the source frame, from the source twist. This avoids enclosing a rotation multiplied
by its own transpose. The two readings agree through second order on translated screws
with pitch (`series::relative_screws_give_the_body_twist_and_both_rates`). Each is held to its kind's own point and first partials, and its second
partials differenced, at points across boxes of three sizes. A spline's span is read by its own
polynomial in powers about the span's middle, each coefficient enclosed in intervals (the blossom at
the middle and the unit direction, kept in the curve), by Horner's rule and carried by the rest of
the series — what de Boor's rule run in series costs a hundred times over; `jets::bspline_over`
reads one ordinate of a model by the spans of a stretch alone, for a caller that hulls it with what
lies past it (a contact strip's side, of which the strip reads one ordinate).

In intervals a series is the natural extension of the formula, so a deep one whose terms cancel (the
fold's `F″` of a swept wall) is enclosed only within a constant times the box's width that may be a
hundred thousand times the quantity. Read in Taylor models (`jets::M`), it is not.

## A Taylor model holds its function over its box, its remainder of the third order

**Gate:** `series::a_model_holds_its_function`, `series::a_surfaces_series_in_models_holds_it`,
`series::a_nought_model_stays_nought`, `swept_folds::a_walls_fold_is_solved_as_a_curve`.

`util::model::Model` (#1121 §1) encloses a function over a box as a quadratic in the box's own
coordinates `(x, y, z) ∈ [−1, 1]³` with float coefficients, and a radius: for every point of the
box the function lies within the radius of the quadratic there. Its arithmetic is rigorous — each
product's terms past the second order bounded by their magnitudes by degree, each coefficient's
rounding within 16 ε of the magnitudes it sums, the radius grown outward — and an elementary
function (a reciprocal, a root, a sine and cosine) is its expansion about the constant to the second
order with Lagrange's remainder over the stretch. A model that leaves its domain holds everything.
Nought scaled or multiplied is nought exactly, no radius grown on it, so a series of models skips
its nought coefficients (`Num::nought`) as a series of floats does: a motion's series, in the roll
alone, reads four of its twenty, and it was read five times slower while each nought gained the
least radius and stood as a number.
A model is a `Num`, so a series of models (`Tay<Model>`) reads a formula's derivatives over a box
with what cancels cancelled: the radius falls as the cube of the box's width (a hundredfold or more
for every tenfold shrink), where an interval falls as the width. What a definition answers in
(`CurveDefinition::jet`, `SurfaceDefinition::jet`) is a series of models; a series of intervals or
floats reads one through them. A quantity known within a reach (a root enclosed by Newton's step)
is a coordinate of its own, never a radius: a radius is forgotten at every step it passes through.

## A solid is the same wherever it stands: a step of every input decides nothing but its coordinates' rounding

**Gate:** `far_from_origin::a_surface_is_enclosed_as_closely_far_from_the_origin_as_at_it`; in the
solver's suite `far_from_origin::the_issues_blade_unites_with_its_hub_wherever_it_is_drawn`,
`far_from_origin::a_cut_far_from_the_origin_is_the_cut_at_it`,
`far_from_origin::a_point_of_a_patch_is_its_own_foot_wherever_the_patch_stands`.

**A solid is the same wherever it stands** (#1002): a step of every input is to decide nothing the
kernel reads but the rounding of its coordinates. What is near, on or one is a part of the size of
what is read, and what is enclosed is read from a point of its own — never a part of a point's
distance from the origin. Three readings were, and a part built at the origin was refused, or built
hundreds of times slower, a few of its own sizes from it.

## A wall's foot is held at a bound only the way past it

**Gate:** `family_nets::a_flat_walls_foot_is_found_from_every_start`.

**A wall's foot is held at a bound only the way past it** (`family::Sheet::newton`, #1041): a
parameter at a bound of the wall's domain is held there while nearer the point leads out past it, and
the other is stepped alone; the search has settled when each parameter not held is square to the
point's offset. Stepped together from a corner of the domain, both were held, the step moved nothing,
and the corner was given for the foot — up to 2.5e-3 off a point lying on the hypoid gear's wall. A
second asking of the same point used to start again from there and walk on; since a foot asked twice
is answered once (`util::warm::found`), the first is the answer.

## A wall's foot not settled in sixty steps is walked on with the wall's curvature

**Gate:** `family_nets::a_foot_near_the_walls_centre_of_curvature_is_reached`.

**A wall's foot not settled in sixty steps is walked on with the wall's curvature**
(`family::Sheet::newton`, #1041): a step of Gauss–Newton leaves the wall's curvature out, and comes
nearer the foot each time only by the point's distance over the radius the wall curves by. Sixty of
them were all there were, and where they ran out the walk stood was given for the foot: 5e-4 of the
radius short, nine tenths of the way to the centre. A walk not settled by then goes on with the
curvature read into its steps, Newton's own, for forty more, each bent by the wall's second rates where
that bends it by no more than its length (beside a fold a straight step runs off the wall); one that
has settled is what it was, to the last digit.  It is no promise of a foot: at the centre itself and on
a fold some walks still run out, and stand where they stood.

## Near is a part of what is searched: a foot is kept from the last within a thousandth of the patch's size

**Gate:** `swept_closed::a_point_of_a_long_section_screwed_a_fine_lead_is_its_own_foot`,
`swept_closed::a_thread_with_sharp_crests_is_cut`,
`swept_general::a_walls_foot_held_at_its_bound_is_searched_again`; in the solver's suite
`far_from_origin::a_point_of_a_patch_is_its_own_foot_wherever_the_patch_stands`,
`far_from_origin::the_issues_blade_and_its_hub_moved_unite_as_at_the_origin`.

**Near is a part of what is searched** (`geom::NEAR`, a thousandth): a patch whose foot is searched
for — a face family's wall (`family::Sheet::inverse`), a blend (`Blend::inverse`), a B-spline sheet
and its offset (`net_search`, `offset_foot`) — keeps the foot Newton's method settles on from the
last one found where it stands within `NEAR` of the patch's own size of the point (a layered wall's
within `HALF_READ` of it), and searches the patch otherwise. A wall's search settles from its
grid's nearest point (a layered wall's nearest four), and a foot it settles held at a bound of the
domain and off its point is searched again from the nearest four (`HELD_STARTS`): a wall that
slides along itself (the tapered thread's over a whole turn) has its grid's nearest point to a point
lying on it a turn's part away, from which Newton's method walked to the start rim and was held
there 4.8e-3 off, and the piece holding the point was read by that foot. A layered wall's foot still
off its point is sought from each place its grid comes near (`searched_layers`: every grid point
nearer than its neighbours, of each piece whose box is as near as that foot): the four nearest may
all lie on the layer the point is not on, and the tapered thread's wall gave a point lying on it a
foot up to 5.5e-2 off with its normal turned about, so the judge of its whole turn read a face
facing in that faces out (#1121,
`swept_folds::thread::a_point_on_a_folded_walls_layer_has_its_foot_there`). Within some 1.5e-6 of
where two layers cross, one's foot is still taken for the other's. A foot refined from a hint
(`Surface::inverse_near`) is on its patch within a millionth of that size, and two of a blend's
sections are one within the tolerance of theirs (`geom::tolerance`). The size is the patch's: a
wall's the box its pieces' boxes fill (`Sheet::size`), a blend's the box of its two sections (not of
its sweep: a coil comes back within its pitch of itself however long it runs) — and its foot near by
no more than the rise a turn of a screw carrying it (`Blend::reach`, #1004: a section longer than
its lead comes back within the lead of itself, and twists within it about the axis; the screw's
domain in brep-bench's fine thread with sharp crests, its edges 116 long screwed thirty turns at a
lead of 1, kept a stationary foot a tenth of the lead off a point of its own rim, and the thread was
refused) — a sheet's its poles' box, a swept or turned curve's its own (the last two read once and
kept by address, `geom`'s `kept_size`).

## A rational spline is enclosed from a point among its poles

**Gate:** `far_from_origin::a_surface_is_enclosed_as_closely_far_from_the_origin_as_at_it`; in the
solver's suite `far_from_origin::a_cut_far_from_the_origin_is_the_cut_at_it`.

**A rational spline is enclosed from a point among its poles** (`enclose`'s `lift`): its quotient's
rate `(A' − P W') / W` cancels only as far as its terms are enclosed, and with each pole read from
the origin they are as wide as the spline stands far from it — a rational net ten of its sizes out
had rates enclosed ten times too wide, no box of a ray's reading against it was proved, every
direction placing a point against its solid was given up, and a NURBS ball there could not be cut by
a plane ("a piece of a plane touches the other solid's boundary … along no face of either", after
three minutes where the cut at the origin takes a tenth of a second). The poles reaching the box are
read from the middle of their hull (a family's run's from its middle pole), the point carried back
by the quotient itself (`quotient`); a curve's, a net's and a family's run alike.

## A blend's point is enclosed from a point between its sections

**Gate:** `far_from_origin::a_surface_is_enclosed_as_closely_far_from_the_origin_as_at_it`; in the
solver's suite `far_from_origin::a_cut_far_from_the_origin_is_the_cut_at_it`,
`far_from_origin::the_issues_blade_unites_with_its_hub_wherever_it_is_drawn`,
`far_from_origin::a_point_of_a_patch_is_its_own_foot_wherever_the_patch_stands`.

**A blend's point is enclosed from a point between its sections**: `(1 − v) A + v B` over a stretch
of `v` is as wide as `A` and `B` stand far from where they are read from; from the middle of their
hull it is as wide as they stand apart (a canal ten thousand sizes out was cut 700 times slower, and
refused ten times farther). A bar that says rounding reads the coordinates' size, as rounding does
(`Traced::project`'s `settled`, four units in the last place of the point): no tolerance stands near
it until a part is a million of its sizes out.

**Not yet read so**: the bars `1e-9 (1 + |p|)` by which `query`, `ssi`, `topo`, `fillet` and the
swept admission take two points for one or a point for on a surface, and `step_read`'s own — each
the Boolean's tolerance for a solid standing its own size from the origin and wider the farther it
stands (some forty tolerances for the issue's blade) — and the `1e-12 (1 + |p|)` a sheet's foot is
settled within (`net_newton`, `continued_foot`, `net_settle`), which passes the tolerance a thousand
sizes out: a hundred thousand out a rational net's feet stand a hundred tolerances off, and by its
poles more. None decided a cut the gates below read, to a hundred thousand sizes out. Gates,
`tests/far_from_origin.rs`: `the_issues_blade_unites_with_its_hub_wherever_it_is_drawn` (the issue's
document at the origin and 6.318 m out: seven faces, fifteen edges, one volume within the
tolerance's band), `the_issues_blade_and_its_hub_moved_unite_as_at_the_origin` (its two solids moved
1, 2 and 4 m, where it was refused a different way at each, united by the kernel alone to the
origin's solid), `a_cut_far_from_the_origin_is_the_cut_at_it` (every kind of solid — `affine`'s, a
rational net closed onto its poles, the blade — cut 10, 1000 and 100 000 sizes out to the origin's
volume), `a_point_of_a_patch_is_its_own_foot_wherever_the_patch_stands` (points of every searched
patch, on it and a millionth off, asked in no order, where it stands and a thousand sizes out, each
its own foot within the tolerance and a sheet's `1e-12 |p|`) and
`a_surface_is_enclosed_as_closely_far_from_the_origin_as_at_it` (`enclosures`' surfaces of every
kind over the same boxes, moved 30 000 out: every sample held, no enclosure wider but by the
coordinates' rounding). #1004's, `tests/swept_closed.rs`:
`a_point_of_a_long_section_screwed_a_fine_lead_is_its_own_foot` (a line 116 long screwed thirty
turns at a lead of 1, twenty thousand of its points asked in no order, a third on each rim, each its
own foot within the tolerance — and a point of its first rim, whose level start
(`Blend::from_level`) is on it, kept that foot though Newton's method reads it a unit in the last
place farther, not searched onto the next turn), `a_thread_with_sharp_crests_is_cut` (the bench's
thread a unit long, a twentieth of its volume within ten tolerances) and, slow tier,
`the_benchs_thread_with_sharp_crests_is_cut` (the bench's case itself, 20 s).

## A B-spline sheet's foot held at its patch's rim is let go once the descent pulls it back in

**Gate:** `arrangement::a_bilinear_sheets_block_in_common_with_a_drum_is_the_drum_under_the_sheet`.

**A B-spline sheet's foot held at its patch's rim is let go once the descent pulls it back in**
(`geom::net_newton`): its other parameter settled alone, the foot was returned on the rim a long way
from a point of the patch, and the point read outside its face.

## A surface offset by a distance is a surface, or what it closes onto where its radius comes to nothing

**Gate:** `brep::a_surface_offset_moves_its_signed_distance_by_the_offset`.

A surface offset by a distance is a surface (a cone shrunk past its apex the cone of its own apex),
or what it closes onto where the distance takes its radius to nothing — a cylinder's axis, a
sphere's centre, a torus's middle circle — and nothing only past that (`Surface::offset`,
`geom::Offset`; `brep::a_surface_offset_moves_its_signed_distance_by_the_offset`); whether a kind
has an offset in closed form at all is its own question (`Surface::has_offset`). A caller that wants
a surface says so (`Offset::surface`, or `Surface::offset_surface`, which refuses a closing offset
as that), and none reads a collapse as no offset at all (a ball as wide as its cylinder,
[docs/contract/rounds.md](../../../docs/contract/rounds.md)).

## A pipe about a plane curve is a surface of its own, exact, and about a circle the torus

**Gate:** `tubes::a_tube_about_a_circle_is_its_torus`,
`tubes::a_tube_about_an_ellipse_is_the_balls_envelope`, `tubes::a_tubes_offset_is_a_tube`,
`tubes::a_tube_moved_scaled_and_reflected_carries_its_points`,
`tubes::a_tubes_face_is_written_as_its_net_within_the_fit`,
`enclosures::every_kind_of_surface_is_held_by_its_enclosure`.

`Surface::Tube(frame, curve, r)` (#1076) is the surface a ball of radius `r` sweeps with its centre
on a curve in the frame's plane: `C(u) + r (cos v n(u) + sin v z)`, `n = C' / |C'| × z` the curve's
normal in its plane. Its point, partials, normal, foot and signed distance are closed forms — the
foot is on the circle about the curve's point nearest the point's shadow on the plane
(`Curve::inverse`, an ellipse's in closed form), its `v` the angle about it from `n` toward `z`. It
is regular, and its face poleless (`geom::tube_regular`, `topo::poleless`), while `r` is less than
the curve's least radius of curvature (`geom::tube_bend`: an ellipse's `b² / a`). Grown it is the
tube of the grown radius, shrunk to nothing its curve; moved and scaled it is a tube; reflected,
about a conic on its own frame, the tube over `(−u, v)`. About a conic whose plane is the tube's
it is enclosed over a box in closed form (`enclose::tube_enclosed`, its speed read as
`b² + (a² − b²) sin² u` so `sin² + cos² = 1` is kept across a box); about any other curve nothing is
known. About a circle `Surface::tube` makes it the torus over the same parameters, which is the same
surface with its closed forms. No pipe about a curve is a standard STEP surface, and an ellipse's
is no rational one: a face of it is written as a cubic net fitted over its own parameters within
`FIT` (`step::tube_net`).

## A surface moved along its normal with its parameters kept is what a face carried along its normal lies on

**Gate:** `brep_offset::a_surface_moved_along_its_normal_keeps_its_parameters`; in the solver's
suite `brep_offset::a_spline_extrusion_cut_aslant_is_thickened`.

**The surface moved along its normal with its parameters kept** (`Surface::normal_moved`) is what a
face carried along its normal lies on (`offset::carried_sweep`): its point at `(u, v)` is `S(u, v) +
d N(u, v)` exactly, which `offset` and `parallel` do not promise — a cone's offset keeps its frame
and shifts `v`, so the moved cone is stood `d sin α` back along its axis with its radius there grown
by `d cos α` (less than nothing where its origin falls past the moved apex, which STEP places at its
apex, `step::cone_written`), and an ellipse swept along a line is read over its rational spline's
parameter and has none (`brep_offset::a_surface_moved_along_its_normal_keeps_its_parameters`).

## A sheet's offset is read by its signed distance

**Gate:** `sheet_rounds::a_sheets_offset_stands_its_distance_off_along_its_normal`,
`sheet_rounds::a_sheet_carried_on_is_the_same_sheet`,
`enclosures::a_sheets_offset_is_held_by_its_enclosure_to_its_poles`,
`brep_offset::a_spline_sheet_is_thickened_on_its_exact_offset`.

**A sheet's offset is read by its signed distance** (`Surface::parallel`, `Surface::Offset`): a
B-spline sheet has no offset in closed form, and a fitted net would be an approximation, so the
surface standing `d` off it is the level `d` of its signed distance, `S + d N` over the sheet's own
parameters (`Surface::Offset` holds the sheet's frame and net, and `d`) — its point and partials
from the sheet's second partials by Weingarten's equations, its distance the sheet's less `d`, its
gradient the sheet's normal, a point's foot on it the foot on the sheet, warm from the last foot
read where that settles `d` off (a point on an offset stands too far off the sheet for the sheet's
own warm start, and every reading searched the whole sheet). It is a face's where a file gives one
(`OFFSET_SURFACE`, written so again) and where a sheet's face is moved along its normal (a sheet
thickened, `offset::carried_sweep`); the sweep's dump refuses it. Past the sheet's domain it is read
on the sheet **carried on by its own polynomials** (`Net::d2_continued`, the end spans' polynomials
past the knot they end at, and `Surface::continued_inverse`, Newton's foot with no domain to hold
it), where the sheet's own signed distance runs on along the tangent extension: there the curvature
is switched off at the edge, and a ball's centre rolling on past a face's edge on it turned its
curvature from 25 to 9 at once, which no cubic net fits (the canal missed its bar by 1.7e-4).
`Surface::parallel` is `offset`, in closed form, else a sheet's offset (an offset's offset by the
sum), a draft's the draft below, and none for the kinds whose second partials are not read (any
other curve swept, a curve turned, any other blend, a family's wall, an image).

## A spline or an ellipse swept along a line is the sheet it is

**Gate:** `brep::an_ellipses_foot_is_its_nearest_point`,
`sheet_rounds::a_sheets_offset_stands_its_distance_off_along_its_normal`.

**A spline or an ellipse swept along a line is the sheet it is** (`Surface::swept_net`): its
spline's poles (an ellipse's rational one) carried each way along the sweep, one straight span in
`v`, exact — so its offset is a sheet's, read by its signed distance as above, and a ball rolls on
it and a chamfer's leg is read from it. The span is as long each way as the curve is wide, and a
foot past it is read on the line it runs on: **a net that is one straight span along a parameter
carries on exactly along it** (degree 1, two poles, each pair weighed alike), so `continued_foot`
holds a foot to the domain's width past it along every other way only.
`sheet_rounds::a_sheets_offset_stands_its_distance_off_along_its_normal` is the gate, and
`brep::an_ellipses_foot_is_its_nearest_point` the swept ellipse's (its offset 2 in stands its
distance off with its foot at the point's own height, 3000 up the sweep and 500 below).

## A spline swept along a line runs on past its curve's ends along its tangents

**Gate:** `shallow_ends::a_swept_spline_runs_on_along_its_tangents`,
`shallow_ends::a_spline_run_on_is_the_same_surface`.

**An extrusion of a spline that ends is the whole surface its curve's tangent extension sweeps**
(#1154 item 3). Its signed distance always read it so (`swept_side`, the distance to the tangent
line at the foot). Its point and rates (`d1`) and its parameters (`inverse`, a foot held at the
curve's end carried on along the tangent) now read it the same way past the curve's ends. Its sheet
(`swept_net`, its offset's) is swept from the spline run on along its tangents too
(`BSpline::run_on`). That spline is unchanged over its own domain. Beyond each end it has a straight
span, joined where the curve ends with its point and rate matched, so the sheet's own continuation
past it is that line. A ball carried past a face's end therefore rolls on the surface its piece is
written on. A spline read round (`periodic`), and a rational one, is not run on.

**A spline run on past its ends is the curve it was** (`ssi::same`). Two splines of one degree are
the same where one's domain holds the other's and, over that, their pieces (`segment`) agree. So a
face's strip carried on past its edge (`carried_on`, as a sheet's is by its own polynomials) is the
face's surface to the Booleans. The gates read a two-span cubic's extrusion at 0.4 and 0.3 of its
domain past each end: its point is on the tangent line, its parameters are read back to 1e-9, and
its signed distance and its offset's stand 0.3 off. Each of the curve and its run-on is the same
surface as the other, and a curve bent 0.01 at one pole is not.

## The offset of a draft is a draft

**Gate:** `drafted_rounds::a_drafts_offset_is_the_draft_of_its_curves_parallel`,
`drafted_rounds::a_pad_across_its_parting_plane_is_filled_wherever_it_stands`,
`profile_offsets::a_bend_between_any_two_samples_is_found`.

**The offset of a draft is a draft** (#1097; `drafts::Draft`, `Surface::parallel`, and
`Surface::normal_moved`, its parameters being its own still): a drafted curve's side is `C(t) + h(v)
z + d(v) n(t)` — `z` the pull, `n = C' / |C'| × z` the curve's normal in its plane, `h` and `d`
running evenly in `v` — the `Blend` of the curve's parallel `d₀` at the ordinate `h₀` with its
parallel `d₁` at `h₁`. Its normal lies along `Δh n − Δd z`, the same all along a ruling, so what
stands `e` off it is every section moved `e Δh / l` farther along `n` and `e Δd / l` back along the
pull (`l = hypot(Δh, Δd)`, the ruling's length: `e cos θ` and `e sin θ` at a draft of `θ`), each
point at its own parameter: the blend of two parallels of the same curve again, at the same angle,
exact — no second partial read, nothing fitted, and closed round wherever the curve is. `Draft::of`
reads a blend as a draft by what it is made of — carried along a line, that line the pull of the
sheet the curve sweeps, both sections over one stretch of the curve's parameter, each the curve's
parallel lifted along it (`plane_parallel::PlaneParallel`), or the sheet's own curve lifted (a
section the draft moves nowhere, at a parting plane: the same degree, knots and weights, its poles
the sheet's one step along the pull, to the rounding of a rigid move) — so a draft moved with its
body is a draft still, and `build::drafted` builds its side through the same type (`Draft::blend`).
There is none where a section of it would pass a centre of the curve's curvature, `1 + d κ ≤ 0`
somewhere round it: **held by a bound, never sampled** (`drafts::turned_back`), `κ` enclosed from
the curve's first and second rates piece by piece, a piece halved until it is clear or a point of it
is not — at 513 places round it a bend a ten-thousandth of the curve long was never seen, and a
folded side was built. The same bound holds every sweep of a curve's extrusion along its normal
([offsets.md](offsets.md)). Past the bend the offset folds as the parallel does, and a ball that
large has nowhere to roll. `drafted_rounds::a_drafts_offset_is_the_draft_of_its_curves_parallel` is
the gate — the ellipse 60 by 40 drafted 3°, 5 and 10 off either way: a draft again, every point its
distance off the side (1e-11) along the side's normal at the same parameters, and 30 in, past `40² /
60`, none.

## A parallel of a curve closed on itself is read on the turn its foot is written over

**Gate:** `drafted_rounds::a_closed_parallel_is_enclosed_on_the_turn_its_foot_is_written_over`,
`drafted_rounds::a_plane_square_to_the_pull_cuts_a_draft_in_its_section`.

**A parallel of a curve closed on itself is read on the turn its foot is written over** (#1097;
`Parallel::round`, `parallel::enclosed`): a `parallel::Parallel` has its curve's period, and a
Boolean reads an edge on it a turn or more past the stretch it was made over; its foot along a line
of the sheet (`Foot::Line`) written over exactly one turn is linear in the parameter, so read a turn
on it stood a period along the sheet, off its domain, and the point came back wherever the sheet's
continuation put it. The parameter is taken back whole turns onto the foot's own before its point
and its rate are read, and so is its enclosure, by the one rule (`round`, the turn's start and
length) — a foot over a stretch of the curve shorter than its turn is read on along its line as
before: a stretch within a turn is enclosed there, one
across the turn's end as the hull of its two pieces, each on its own side of the end (a box
straddling it was left the curve's own grown by the distance, which no search of the edge against a
face settles on), and one a whole turn long or more as that grown box. The gate reads the pad's
foot over stretches a 512th, an 8192nd and a 131072nd of its turn long — within the turn, whole
turns before and after, and across its end — each held by its enclosure, in a box no more than six
times the stretch's own length.

## A rational net is read as tightly as a polynomial one

**Gate:** `net_inverse::a_point_on_a_rational_net_is_read_back_to_itself`.

**A rational net is read as tightly as a polynomial one**: its spans boxed in homogeneous
coordinates (`query::net_index`), which a rational sheet's foot is searched from as any other's — by
Newton's method not stopped by its seam or its poles (`net_settle`) — and the boxes `reached` reads
where a whole sheet's search gives up; and its enclosure over a box within its domain its Bézier
forms there (`enclose`'s `Net::restricted_rational`), where de Boor read in intervals left the
contact of one round along another's canal unproved (fillet/rounded-block-top-rim, benchy).

## A spline's foot steps by Gauss–Newton where Newton's curvature is not positive

**Gate:** `patch_layers::a_cuspidal_patch_trimmed_nearer_is_sliced_through_its_cusp`,
`patch_layers::a_pinched_patch_trimmed_nearer_is_sliced_beside_its_pinch`.

**A spline's foot steps by Gauss–Newton where Newton's curvature is not positive**
(`BSpline::refined`): an iso line beside a fold, `x = s²`, had `|C'|² + (C − p)·C''` negative a step
from its end, and the search stopped there, the foot of the face's rim read 3e-3 off at the end. The
gates are `patch_layers::a_cuspidal_patch_trimmed_nearer_is_sliced_through_its_cusp` and
`a_pinched_patch_trimmed_nearer_is_sliced_beside_its_pinch`, the face within a sixteenth of the
singularity. `patch_fuzz … cusp` and `… pinch` draw faces trimmed as near as `0.505` to the cusp or
the pinch, cut by planes through points within 0.003 (5e-4) of them, each side against the net cut
down: on three seeds, `main` fails 213 of 900 cusp cuts and 555 of 900 pinch cuts, T2's commit 41
and 7, and this none, the slowest 0.06 s where `main`'s took 5 s.

## Four curves closing a loop are filled by their bilinearly blended Coons patch, exactly a net

**Gate:** `coons::the_block_under_the_coons_patch_of_four_parabolas`,
`coons::the_coons_patch_of_four_parabolas_is_the_saddle`,
`coons::a_curve_raised_is_the_same_curve_on_each_knot_once_more`,
`coons::a_coons_patch_is_refused_an_open_loop_and_rational_curves`.

**Four curves closing a loop are filled by their bilinearly blended Coons patch, exactly a net**
(`nurbs::coons`; brep-bench's fill/coons-patch-of-four-parabolas): opposite curves made one space
(the lower raised, `BSpline::elevated` — Bézier pieces raised and each inner knot taken out again,
so each knot is once more and the curve as continuous as it was, never a kink `Net::kinks` would
read — and each given the other's knots), each ruled blend a net whose linear direction's poles are
at the other's Greville abscissae, the patch the sum less the corners' bilinear net, its boundary
rows the curves' own poles bit for bit. Each curve's parameter is carried onto `[0, 1]`; no fill by
another rule (an energy, a Hermite blend) is made under this name. Rational curves and an open loop
are refused. `coons::the_block_under_the_coons_patch_of_four_parabolas` is the gate.

## A B-spline curve's foot is sought from the nearest of seventeen samples a knot span, and proved the nearest

**Gate:** `swept_speed::a_splines_foot_is_the_nearest_point_of_it`,
`crease_corners::a_foot_beside_a_curves_corner_is_on_the_nearest_arm`.

**A B-spline curve's foot** (`BSpline::nearest`) is the nearest of seventeen samples a knot span,
read off the span's Bézier form, the spans nearest box first and none past the nearest sample found,
refined by Newton; the curve holds the last few feet it gave, by the point (a trace asks a swept
surface's distance and gradient at one point), the answer it would find again — a thread that finds
them in another's hands finds its own and holds nothing (`util::kept::Held`). A spline swept or
turned is inverted near a hint (a pcurve's) by Newton on its curve where that lands on the surface,
and globally otherwise, as a sheet is.

**Beside a corner the foot is sought down each arm** (`BSpline::beside_corners`): where a knot the
curve turns at stands within a sample of the nearest one, the corner itself and the
feet refined from either side of it are read, the nearest kept.  Refined from the corner alone it
went down the arm the corner's rates are read on: a point `4e-4` off a vee's left arm had its foot
on the right one, and a crossing of a plane there was never found (#1280).

**A closed spline's foot held at one end is read again from the other, the nearer kept**
(`BSpline::settled`), closed being its two ends one point, however it passes between them: a loop
marched round a meeting and interpolated through its points ends where it began, its slopes there
no one's, and the nearest sample of a point just short of its end is the shared point, read at the
start, where Newton is clamped. Held to ends whose slopes agree too, a seed `2e-4` short of the end
of two rods' loop was read `2e-4` off it, taken for a branch no march had found and traced again
over the loop (`crossed_cylinders::rods_of_one_radius_passing_a_hair_apart`, the rod across first).

**That foot is where a search of the whole curve begins** (`geom::nearest_held`, `nearest`, #699;
`nearest_census::a_splines_needle_is_read_at_its_nearest_point`): the spans whose poles' boxes come
nearer than it, each discarded by its enclosure or halved, what each encloses kept with the curve. From
a sample on a needle a thousandth of the curve wide, Newton's method stepped off it onto the slack
curve beside, which it kept.

## A swept patch's rail is read at its nearest point

**Gate:** `nearest_census::a_many_turned_rail_is_read_at_its_nearest_point`.

**An `Iso`'s foot is the nearest there is over `[0, 1]`** (`blend::Iso`, #699): the foot Newton's method
finds from the rail's samples, and the whole rail searched from it (`nearest`). A point beside a
screw's axis stands about as far from every turn of the rail and from its ends, and was given another.

**An ellipse's foot is the nearest its angle can say**: on one so long that its angle's last bit moves a
point by more than a ten-billionth of its size (a cylinder cut a hair off its axis, its half axis some
hundred million), the foot stands off by as much, and nothing nearer has a number.

## A spline closed on itself with no corner is periodic

**Gate:** `brep::a_spline_closed_with_no_corner_is_read_round`.

**A spline closed on itself with no corner is periodic** (`BSpline::periodic`, `looped`, `closes`):
its ends one point to a billionth of its poles' reach and its tangent there one way to a billionth
of a radian, it is clamped over its domain, its last pole put on its first, and read round — every
evaluation takes its parameter modulo the domain's width, `Curve::period` is that width, and
Newton's foot steps round its seam. A stretch across the seam (`segment`) and turns laid end to end
(`unrolled`, a knot of full multiplicity but one between them, a rational turn's weights scaled so
the shared pole weighs one thing) are splines not read round, with the same points at the same
parameters; its knots across the seam (`breaks`) are its own a turn on, the seam among them; and
**what is read off its knots and poles over a stretch leaving its domain is read on the stretch
moved back onto it by whole turns, or across the seam on its own spline** (`on_domain`, `leaves`):
its poles (`poles_over`, every one across the seam), its box in intervals (`enclose`, which clamped
such a stretch into the domain — no bound of it), a plane's crossings (`query::spline_plane`), and a
closed curve's 64 samples a turn (`query::samples`, a turn its period, not 2π).

A spline a file gives is not read round (see the closed sheet below). An edge running round a
periodic spline's seam is written to STEP on its own stretch (`segment`), the whole curve between
its vertices being the other. Gates: `brep::a_spline_closed_with_no_corner_is_read_round`,
`brep::a_beans_rim_chamfered_is_its_closed_form` (brep-bench's chamfer/spline-boss-rim, and the
ellipse written as a rational spline chamfered to the exact one's closed form),
`brep::a_ball_rolled_round_an_ellipse_written_as_a_spline_is_its_closed_form`. Not yet: the kernel's
own fits closed round a loop (a canal's, a flat's contacts) are clamped, not read round; a sheet
closed along `u` reports no period (`Surface::periods`) though its feet are taken round it; and a
chamfer's flat is not fitted piece by piece between the run's knots, as a canal is between its
breaks.

## A screwed circle's sheet's inverse starts level with the point, not from the last foot found

**Gate:** none yet.

The sheet's inverse starts level with the point (`Blend::level_circle`, `LevelCircle`) and not from
the last foot found: a ramp thinner than that start's reach holds its other side within it.

## A screwed sheet's piece, and a helix or a plane's cut on it, is boxed by what its parameters reach

**Gate:** `screwed_copies::a_piece_of_a_screwed_sheet_is_boxed_by_what_it_reaches`.

A screwed sheet's piece, and a helix or a plane's cut on it, is boxed by what its parameters reach
of the sheet — its sections over the stretch, each corner's arc over the turn there, stepped by the
advance — within the ring the whole sheet turns in (`Surface::bounds_over`, `Curve::bounds`), where
it had been boxed as that ring, a sliver of a cell a hundred millimetres across whose interior was
sought over all of it (`screwed_copies::a_piece_of_a_screwed_sheet_is_boxed_by_what_it_reaches`).

## Work on a sheet graded to hundreds of knots each way is read once, and on every core

**Gate:** `brep::a_large_sheets_feet_are_its_nearest_points_warm_or_cold`.

**Work on a sheet graded to hundreds of knots each way is read once, and on every core**
(brep-bench's crossed tumbling tori, whose reverse member's sheets are nets of some 940 × 850 poles
beside a spine all but pinched a second time). A net's span index (`query::net_index`) is built once
however many threads ask for it at once, the others waiting for it, and a large one's rows and spans
are read on every core even from a worker (`query::indexed`): every worker asking waits on it, so
the cores are otherwise idle.

## A net's index reads each span's weights once each way, and a large tree's first levels grow on threads

**Gate:** `brep::a_large_tree_answers_as_a_scan_of_its_boxes`.

A span's Bézier points are linear in the poles reaching it, so a net's index reads each span's
weights once each way (`nurbs::blossom_weights`) and every row's and column's points by them, not a
blossom a point; and a large tree's first levels are grown on threads of their own (`util::bvh`,
past 32 768 items), the very tree one thread grows
(`brep::a_large_tree_answers_as_a_scan_of_its_boxes`).

## A sheet's foot is the thread's warm foot where that stands near off a crease, and its nearest poles are read through a tree

**Gate:** `brep::a_large_sheets_feet_are_its_nearest_points_warm_or_cold`,
`creased_sheets::a_foot_held_on_a_crease_is_weighed_against_the_sheet_beyond`.

A sheet's foot (`geom::net_search`) is the thread's warm foot, without its spans' boxes searched,
where that foot stands within a billionth of the sheet's size of the point — no box is nearer than
nought, so the search keeps it anyway — and where the boxes leave a point off the sheet unsettled,
its nearest poles are read through a tree of them (`query::net_poles`, past 4 096 poles) as the scan
of every pole reads them, the first in the rows' order among equals
(`brep::a_large_sheets_feet_are_its_nearest_points_warm_or_cold`): the crossed tori's Boolean 20 s
to 12 s, the case 28.5 s to 20.6 s, its file the same. **A warm foot held on a crease is weighed
against the search** (`geom::crease_knots`): Newton's method stops on a crease where neither side
leads nearer, and the sheet may come back past it, so the nearest span's feet are found as cold and
the nearest of them and the warm one taken. Kept, benchy's bow round's canal — pieced where its run
turns, a span 5.5e-8 wide between two triple knots — gave a point on its edge a foot held on the
first crease 1.07e-6 off (past the Boolean's 7.1e-7) where the true one, 6.5e-7 on, stood 7e-14
off, and the round's contact edge was read as not lying in the canal: its points seeded a trace
where the canal and the wall are tangent, refused as nearly touching. The gate's wall turns up a
span 1e-4 long between two triple knots and folds back through a point a millionth past the first;
from three warm feet along the wall the point's foot is on it to 1e-12.

## A B-spline surface is a net, rational where it carries weights

**Gate:** `rational::an_arc_is_its_circle_exactly`,
`rational::weights_that_are_not_finite_and_positive_are_refused`.

`Surface::BSpline` is a `nurbs::Net`, **rational where it carries weights** (`BSpline`/`Net`
`weights: Option<…>`, finite and positive; `None` divides nothing, so polynomial exports keep their
bytes; `nurbs::arc` is a circle exactly; STEP's `RATIONAL_B_SPLINE_*` complex entities;
`tests/rational.rs`, `brep_oracle.rs`'s OCCT round trip); `Pcurve::Curve` written exactly;
`Edge::tol` is measured and `check` honours it, so it no longer proves pcurves meet edges: a reader
holds tolerances to a bar itself.

## A face family's walls are sheets through its stations, lowered to analytic surfaces where they are one

**Gate:** in the solver's suite `face_family::walls_lie_on_the_surfaces_their_numbers_say`,
`face_family::a_twisted_prism_is_cavalieri_at_any_twist`,
`face_family::a_scaled_prism_is_a_frustum_and_a_pyramid_its_limit`,
`face_family::a_square_lofts_to_a_circle`.

**A face family's walls** (#243 L2, `brep::family`): `family::Sheet`, a `Surface::Defined` — an edge's
kind (`Run`: line, round, spline), the pieces of the interval with six nodes each (`Stations`, the
Vandermonde inverses kept), and the edge's numbers at every node — `S(u, s)` the edge's own form in
`u` (never differenced) of numbers that are, between nodes, the degree-five polynomial through them;
`S_s` the polynomial's own derivative, a rail's `S_ss` a central difference of it (as a loft's
rail's).  `u ∈ [0, 1]` (periodic for a lone circle), `s` the running number; `breaks` the pieces'
joints, so `props` integrates each piece exactly; `bounds` by each number's polynomial range
(constant term ± the rest), never a sample; `inverse` per piece nearest box first, warm from the
thread's last foot.  Rails are `family::Rail` (the wall at `u = 0`, parameter `s`), rims at the ends
`Curve::Line`/`Circle` where they are one, else `family::Rim`; an edge vanished at an end is a
degenerate edge, its rails meeting in one vertex, and a section vanished whole has no cap.  **The
fast path** (`lower`) puts a wall on a plane (a line edge in one plane), a cylinder or cone (a line
turned about one axis, or coaxial arcs square to their axis, radius constant or affine in the
height) or a torus (an arc turned about an axis in its plane) — read off the numbers, never a word —
kept only when the sheet's points at every node lie on it and the face's area there (`props::area`)
agrees with the sheet's, both within `AGREE` (1e-10).

## A flat wall that narrows to a point has no edge there

**Gate:** `tapered_walls::a_flat_wall_narrowing_to_a_point_has_no_edge_there`,
`tapered_walls::a_ball_on_a_wall_narrowing_to_a_point_leaves_its_half`,
`tapered_walls::a_pyramid_is_cut_across_below_its_apex`.

A degenerate edge is the run a surface's parameters collapse at a pole, and a plane's collapse
nowhere. A wall whose edge vanished at an end, put on a plane, is a triangle: its two rails meet in
the corner and the vanished edge is left out of its loop, as it is out of a cap's. Kept, it was a
loop of its own to a Boolean, which refused the face ("a plane has a hole of no curve"): a pyramid
could not be cut by a slab. A wall that stays on its sheet keeps the edge, its sheet's pole.

## Two sides of a section that close on each other at an end are one edge

**Gate:** `tapered_walls::a_roof_ends_in_its_ridge`, `tapered_walls::a_roof_is_cut_at_its_ridge`,
`tapered_walls::a_fin_thins_to_an_edge_beside_its_cap`,
`tapered_walls::a_section_closed_otherwise_is_refused`,
`tapered_walls::a_ring_thinned_to_an_arc_is_refused`.

A face family's section may close on a line at an end, as a roof's does along its ridge. Two straight
sides lying along each other there, end for end, are one edge of the solid, used by their two walls
(`closing`), and no cap has it: a section closed whole ends in the ridge, and one closed in part (a
fin thinned to nothing) keeps the cap of what is left. Built as two edges with a cap between them, the
solid measured right and was written to STEP with a face of no area and nothing said. Sides that lie
along each other over part of their length, or curved, and a section closed between two parts still
open, are refused by name.

## A swept wall's section is a curve of the tool posed, or the contact across a strip of its surface

**Gate:** `exact_runs::a_carried_run_is_its_curve_posed`,
`exact_runs::a_contact_run_touches_to_its_rounding`, `exact_runs::a_posed_run_is_held_by_its_enclosure`,
`chained_curves::a_chain_reads_each_piece_over_its_span`,
`chained_curves::a_point_on_a_chain_is_found_on_its_piece`.

**A face family's wall carries a section read in the tool's own coordinates** (`family::Run`), so
that a sweep's walls are exact and fitted only when a file is written. `Run::Carried` is a curve of
the tool posed: its numbers the pose (a rotation and a place, nine) and the span of the curve. A
sharp chain of the tool's edges, met end to end, is one curve (`chained::Chained`, over `[0, n]`,
its `k`th piece over `[k, k + 1]` either way along its own span, its rates the piece's scaled, broken
at every joint), so a chain's fan is one carried run with no seam where its edges meet.
`Run::Contact` is the root across a strip of the tool's surface of `N · (v₀ + ω × S) = 0`, the
tool's surface tangent to its own motion: its numbers the pose, the body twist (`ω`, `v₀`), the
strip's two ends, the root's Chebyshev series across (`family::contact_numbers`,
`family::chebyshev`) and the series' measured miss. The point is the root polished by Newton from
the series, its partials by the implicit function theorem, so the wall touches the tool to the
root's rounding at every point. Each coefficient is held between stations to `SEED_HOLD` (1e-10) of
the strip, and a road chooses the series' length by its miss, doubling until within that. **Its
enclosure** is the series enclosed term by term (`chebyshev_range`; Clenshaw's recurrence in
intervals widens by `1 + √2` a step), widened by its coefficients' hold and twice its miss, the
surface's enclosure read over the root's box. The point is also met by the mean-value form, about
the sheet's own point at the box's middle (its root polished, exact to its rounding) with the
box's enclosed rates. Those rates are the series', widened by a millionth of themselves and by
the slack times the series' length squared (Markov's bound on a polynomial's rate). On the
thread's walls the series' rates stand within 1.2e-8 of the root's. So the enclosure narrows
with its box to the rounding and has no floor: about the series alone it stopped at 1.7e-6, along
a strip running a turn and a half up a flank, thirty times the kernel's tolerance, and a rail
lying on the fan beside it could be proved there in no piece. It contains every point and both
rates, and closes on the sampled spread to within 1.5 times at 1/64 of the strip. It is not proved (`Patch::proved` false)
until an interval Newton step on the root proves it.

**A search is proved where what decided it was** (`query::general`, `Told`): a box dropped or a root
certified by an enclosure that is not proved makes the reading measured, whichever of the curve and
the surface it was, and one such read on the way to smaller, proved boxes does not
(`exact_runs::a_line_across_a_measured_wall_is_counted_measured`). It was the curve's enclosure
alone that was asked, so a line against a contact wall was counted proved while the wall's was
measured.

## A candidate fan is parted by its incident faces' contact rails

**Gate:** `swept_candidates::a_chain_touch_between_looks_is_a_root`,
`swept_candidates::every_candidate_has_a_closed_boundary` (over 0.3 rad; over a whole turn,
`swept_candidates::every_candidate_has_a_closed_boundary_over_a_whole_turn`, slow tier),
`swept_candidates::a_plane_contact_line_sweeps_a_cylinder`,
`zero_set::a_whole_rim_in_contact_is_not_a_list_of_isolated_roots`.

On each sharp edge the two incident groups give two functions
`g(t,s) = (n, C × n) · (v₀, ω)` (#1121 §2). The first factor depends only on the edge parameter,
the second only on the roll. The strip road encloses both factors and their derivatives and
traces each zero set in these parameters. Under a constant twist an isolated root, including
a touch, gives a rail over the whole roll. Between rails a fan can bound only where the two
outward normal velocities have opposite signs. A frame at rest leaves the source's body
twist unchanged. If a segment's roots cannot be isolated within the one-dimensional search
budget, the trace fails with that segment's endpoints.

Each rail carries the group and the chain. Its fan image uses the edge's fraction in the
chain, reversed when the chain walks it backwards. Its wall image uses the same instant.
A plane's contact line is carried as a line over the roll and cut by the same rails.
Each sheet's rim and rail images close in its own parameters before depth is read.

## A screwed or slid section's side is its distance to the surface the carry makes whole

**Gate:** `blend_sides::the_continued_surface_is_the_zero_set_and_the_side_its_normal_distance`,
`blend_sides::the_side_is_continuous_past_the_patch_edges`.

**A definition may give the distance to the surface it continues** (`SurfaceDefinition::side`), and
`Surface::implicit`, `gradient` and `side` read that before the patch's own. A swept section's
patch (`blend::Blend`, one section, a line or a spline, screwed or slid) answers it in the carry's
invariants: a point's radius about the screw's axis and its height less the lead's share of its
angle, modulo the pitch, or its place in a slide's section plane. It finds the section's nearest
point there (a line's past either end of its span: the line runs on), carries it level with the
point, and gives the distance along the normal there. The nearest point is the best of every
sample nearer than those beside it, each refined: a contact curve screwed passes near itself in
the invariants, and its nearest sample alone read a point of the patch 1.5e-4 off it
(`swept_contacts::each_sheet_is_given_its_meeting_with_the_tool_at_each_end`). The side is smooth across every edge of the
patch, and its zero set is the whole screw or slide. The patch's own distance (its nearest point,
clamped) jumps where that point passes from one edge to another. A march across a tool's flank
posed at the end of a roll laid a branch along each jump, and a foot held at the line's end gave a
normal that was the end's, a rate 3e-4 for nought along the rim the flank touches. The pose
meeting took 72 s for that and now takes 0.06 s.

## A wall's warm foot held at the edge of its domain is believed only on its point

**Gate:** `swept_helical_rack::a_plane_meets_a_flanks_wall_from_rail_to_rail_through_its_fold`;
`swept_helical_rack::a_helical_rack_hobbing_fourteen_teeth_takes_its_transverse_sections_volume`
(slow).

**A face family's wall takes the thread's last foot on it** (`Sheet::inverse_from`) where that
stands near the point, and **where the foot is held at a bound of the wall's domain** — on a rail
(`u` nought or one, the wall not closed) or at an end of its interval (not a ring's) — only where it
stands on the point (within `ON_FOOT`, 1e-10 of the wall's size). A foot settled on a fold's rail,
the wall's cuspidal edge, is where Newton stops for any point beside it, the rates parallel there;
taken within a thousandth of the size, the distance off the wall read from it (`off_patch`) was the
point's distance from the rail, not from the wall, and the trace of the reach's end plane across the
14-tooth helical rack's flank ended 1.3e-3 short of the rail. Off the bound, or a layered wall's, the
warm foot is taken as before.

## A section carried rigidly is built exact throughout

**Gate:** `swept_closed::a_rail_screwed_many_turns_is_read_on_its_own_turn`,
`swept_contacts::a_contact_carried_over_the_roll_is_inverted_exactly_at_its_own_points`,
`swept_closed::a_box_screwed_inside_a_rod_is_a_sealed_tunnel_of_its_volume`; in the solver's suite
`helix::a_rigid_screw_lies_on_its_swept_rim`.

**A section carried rigidly** (`carried`, #243 L6): where every station is the first one moved by
one screw (a turn about one axis and a step along it in proportion, a turn alone included) or by one
step along a line — read off the section's points at every node and both ends, the turn's axis off
the station turned farthest, its centre off the one nearest a half turn, each turn unwound from the
last, every point then held to the motion within `AGREE` of the size and the turn running one way —
the solid, or the band of it that is (topology.md, `joints`), is built **exact throughout**: each
rail the corner's path (`rail_curve`: a line for a step, a circle for a turn short of a whole one,
else `blend::Iso` of the swept wall, parameter `[0, 1]`), each wall the analytic surface where it is one, else the surface its
first rim sweeps (`swept`: `blend::Blend` of the rim with itself under the `Carry`), each held as
above against the solid on its sheets (`general`, edge for edge); where any wall will not lower, the
general solid is kept, lowered wall by wall.  The sheet is exact only at its nodes (between them
within its piece check), so the rails must be the motion's too: on the sheet's rails a lowered
face's area missed by 2e-10.  `Blend::inverse` starts warm from the thread's last foot on it where
that settles near the point (as a family's wall does: the evaluated solid asks at every triangle's
corners, and searched afresh the spring meshed 6× slower), else seeds each `u` where the screw turns
it to face the point (`turned_to`; a grid along `v` alone starts on a coil's next turn), and a rail
(`blend::Iso`) is read the same way, the nearest of its samples and of those turns, one seeding for
both (`Blend::nearest_v`) (#886: a rail of 5.8 turns rising 6 a turn, its 33 samples 16 apart along
it at the radius 14.4 of the helix two sheets meet a cylinder in, was read a turn off, so
`same_edge` never merged that helix's two pieces and the cylinder's pieces did not close;
`swept_closed::a_rail_screwed_many_turns_is_read_on_its_own_turn`,
`two_sheets_meeting_a_cylinder_in_one_helix_split_it_once` and, slow tier,
`the_square_bar_screwed_four_turns_closes_into_its_helical_sweep` are the gate). A fitted section
carried by its own carry (a piece of a tool's contact carried over a roll, `contacts::carried`) is
read off the motion's invariants before any warm start (`Blend::carried_uv`, #880 Q1b): a slide
keeps a point's shadow on the plane square to it, a turn its radius and height about the axis, a
screw its radius and its height along the helix modulo a turn's rise; the section's points, eight a
span, are read once a section (`carried_samples`, kept by the spline's address with the spline),
every local least of their gap from the point in those invariants a seed, the four least closed on
by golden section, each polished by Newton and the nearest in space kept. Seeded from sixteen points
round the section, the leaning torus's contact under `torus-screwed-through-rod`'s screw — one
closed curve carried 456° — was read 0.13 to 2.2 off at points of its own sheet
(`swept_contacts::a_contact_carried_over_the_roll_is_inverted_exactly_at_its_own_points`);
`inverse_near` runs Newton from its hint first, and a foot it settles with `v` held at the patch's
edge is polished in `u` alone there (the coupled step, clamped, settled a point of a sheet's end rim
3.8e-8 along it where the sheet's two rates nearly agree, a loop broken in its parameters at the
kernel's tolerance; stepping `u` alone at every step held at the edge feet the coupled step leaves
for the inside, the box screwed inside a rod 0.015 off,
`swept_closed::a_box_screwed_inside_a_rod_is_a_sealed_tunnel_of_its_volume`, #880 Q1b S5);
`step::blend_net` writes a blend of lines and splines on their own poles, its screw alone fitted
([step-written.md](step-written.md)), and fits any other quintic along a screw a cubic cannot
follow at the fit's cap.  A twisted
duct, a thread, an auger's flight and a coil lie on blends; a section that changes as it runs stays
on its sheets (`tests/helix.rs`, `a_rigid_screw_lies_on_its_swept_rim`).

## A section screwed along a cone is built exact throughout, its corners conical helices

**Gate:** `tapered::a_thread_on_a_cone_is_built_exactly`,
`tapered::a_lifted_trochoid_is_a_conical_helix_read_exactly`,
`tapered::a_side_parallel_to_the_axis_of_a_tapering_section_is_refused`.

**A tapered thread** (`build::tapered`, brep-bench's spiroid worm): a section of lines in a
half-plane through an axis, turned about it while each of its points rises `k` along it and slides
`g = k tan taper` out from it a radian, moves rigidly at each turn `ψ` but under no one motion (its
radius grows as it turns), so its sweep is no screw's and no `Blend` of the whole. Each of its
pieces is read exactly all the same: a corner runs a conical helix, `(ρ₀ + g ψ) e^{iψ}` raised
`h₀ + k ψ` — a `trochoid::Trochoid` lifted along its frame's normal (`Trochoid`'s `lift`; a trochoid in its
plane lifts by nothing, and only it is a profile's edge, an extrusion's curve or a plane's cut of an
extrusion), its points and derivatives closed forms, its box its middle grown by its speed's bound
(which counts the lift) over the half stretch; a side along the cone's generator — `(g, k)` in the
section's `(ρ, h)` — sweeps a cone about the axis (a cylinder where there is no taper); any other
side's line, sliding along itself by `g / Δρ` a radian, is screwed at a rise of its own,
`k − g Δh / Δρ` a radian: its sheet the line's `Blend` with itself under that screw, the side a
sheared stretch of the line on it, every pcurve a straight line in its face's parameters. Every
face is cut each half turn, so no cone's face runs round its period; the ends are the section in its
half-plane. A side parallel to the axis where the section tapers would sweep an Archimedean
spiral's cylinder and is refused, as is a section of other curves or with holes. The spiroid's
thread over 59 radians, nineteen half turns of four sides, holds its volume to the closed form
`A ∫ (ρ_c + g ψ) dψ` (its centroid's path square to the section) within 1e-13, and cut off at
x = 0 and 52 by `kept`, the case's definition `∫∫ 2 (π/2 − (r − R) tan 20°) r dr dx` within 1e-13.

## A stretch of a traced or formula curve in a profile is held as near as a surface the kernel fits

**Gate:**
`cubic::a_fit_is_held_where_it_closes_in_and_stands_within_its_tolerance_where_it_does_not`; in the
solver's suite `solid_lang::a_stretch_turned_is_held_as_near_as_a_fitted_surface`.

**A stretch of a traced or formula curve in a profile is held as near as a surface the kernel fits**
(`cad::HELD_MM`, which is `step::FIT`, 1e-6 mm; `brep::cubic::fit_held`): the stretch is what the
solid's face is carried along or turned from, and a reader measures the solid by that face, so the
bar of what may be refused (`cad::FIT_MM`, 1e-4 mm) is no licence to stand that far off — a
hyperbola turned, fitted within `FIT_MM` alone, read 1.03e-6 off its closed form where brep-bench
grades to 1e-6, and within `HELD_MM` reads 1.7e-9 off. The samples are doubled until the fit stands
within `HELD_MM`; where a doubling no longer brings it four times nearer (a cubic through a smooth
curve comes sixteen times nearer, so the fit is at the curve's own roughness) or its spans pass
`cubic::HELD_SPANS`, the nearest fit met within `FIT_MM` stands, and only a curve with no fit within
`FIT_MM` is refused, as before. `tests/cubic.rs`
(`a_stretch_turned_is_held_as_near_as_a_fitted_surface`, a hyperbola stated by its foci turned, to
1e-8 of its closed form;
`a_fit_is_held_where_it_closes_in_and_stands_within_its_tolerance_where_it_does_not`) is the gate.

## A rational net's foot is not stopped by a seam or a pole

**Gate:** `net_inverse::a_point_on_a_rational_net_is_read_back_to_itself`.

**A rational net's foot is not stopped by a seam or a pole** (`geom::net_settle`, `pole_newton`): a
foot Newton's method holds on the domain's edge is sought again across a closed net's seam and from
beside a collapsed row, and only a strictly nearer foot is taken (a point on a ball's net with poles
was read 2.19 off).

## A sheet's foot is no farther off than a place its search stood

**Gate:** `net_inverse::a_point_beside_a_corner_the_sheet_folds_at_is_read_there`.

**A sheet's foot is no farther off than a place its search stood** (`geom::net_search`, `Stood`):
by a corner where the sheet's two rates run along one line, Newton's method comes to the foot and
does not settle, rounding turning its steps until they run out. The nearest place it stood so is
kept, and given where the foot the poles' starts settle on stands farther off (a point on a
tapered worm's wall was read 10.7 off it, on another part of the wall, the search having stood
7e-11 from it).

## A sheet's foot is proved the nearest

**Gate:** `net_inverse::a_sheets_foot_is_the_nearest_of_its_feet`.

**A sheet's foot is proved the nearest, to a billionth of the sheet's size** (`geom::net_search`,
`NEAREST_BY`; `geom::proved`), or to the rounding of the coordinates where that is more: no point of
the sheet is nearer the point asked by more, the size the diagonal of the box of its poles. Where
the foot stands within that of the nearest span's box, the box is the proof; elsewhere the spans
whose boxes are nearer are read by their Bézier points. A patch comes no nearer than `t` where every
Bernstein coefficient of `g = |A|² − t² w²` is nought or more, `A` its points about the point asked
in homogeneous coordinates and `w` its weight, or where `g` is convex over it and its tangent plane
at its least is, or where `g` less the square of `A` along the way the patch runs longest is nought
or more, the patch as far off across that way alone; one none settles is halved, and Newton's method
started from its corners nearer than the foot. Each is held past the rounding of its terms. The
slack ends the halving, so there is no budget and no answer unproved. **No caller asking for the nearest is given a looser one**: a
foot decides a side, a distance or a seed wherever it is asked. A foot carried on from a hint is
another question (`Surface::inverse_near`): it is the hint's own where that is on the patch, within a
millionth of its size, and the nearest otherwise. **B-spline sheets only, so far**: a face family's
wall and a blend's keep a warm foot within a thousandth of their size of the point (`NEAR`), and
neither is proved; an offset's has its own rule (**a point on a sheet's offset is read there**, below).

The first foot settled on inside the domain was taken: of points by a folded sheet a third were read
on another fold, a fifth of its size off at the worst, and the Benchy hull's lip round 21.29 off
where its collapsed edge is 20.53. A foot within a thousandth of the sheet's size was then near
enough, and a point lying on a tapered thread's wall 11.6 across was read 0.0115 off it.
The last reading is for a sheet whose two rates run together along a line inside it: over a curve of
its parameters it hardly moves, each place of it as near the point, and by the first two alone a foot
beside it took 50,000 patches, and a Boolean hours
(`a_foot_beside_rates_run_together_is_proved_in_a_moment`).
**A proof reads few patches**: of a net of 32,000 spans the boxes of 600 come nearer a far point than
its foot does, and a span is passed over by its own poles, all past a plane, before it is written by
its Bézier points (`a_far_points_foot_on_a_net_of_many_spans_reads_few_of_them`). And a convex patch's
plane is taken at its least, found by Newton's method: a foot a hair across a knot is not over the
neighbouring span's least where the sheet's rates lean, and by the plane there the span was halved
some twenty times over (`a_foot_a_hair_across_a_knot_halves_its_neighbour_little`). Nothing is carried
from one point to the next but the foot a march's last point had, which is the first the proof is
given, with no search before it.
Gates: also `of_two_layers_a_hair_apart_the_points_own_is_read`,
`a_point_on_a_sheet_is_read_there`, `a_canals_foot_on_its_collapsed_edge_is_found`,
`a_foot_along_an_edge_is_not_the_corner`, `a_foot_is_proved_where_every_place_is_as_near`.

## Most feet are told the nearest by what a sheet keeps of its spans, whatever room it has to keep it

**Gate:** `net_inverse::a_walked_foot_is_the_nearest`,
`net_inverse::a_foot_is_the_same_whatever_was_kept_of_its_sheet`.

Before a sheet's foot is searched for past a warm one, or proved by its patches (above), it is asked
whether it is told the nearest at once (`geom::told`). A sheet keeps, of each span asked about, a ball
about its points, one about each of its two rates and one about each of its three second rates, and the
halves of one that turns too far for them. By those `½|S − p|²` is convex over the rectangle of
parameters that holds every part of the sheet that may come nearer, no crease across it, and a foot in
it is then the nearest there; what is left of the sheet stands off by its boxes or its poles. The rates
are read along one way of a span and across it, a shear that keeps what is convex so: along a gear's
flank, whose rates stand a few degrees apart, their own bounds told nothing. A foot not told so is
proved as any other, so the rule above holds of every foot.

A sheet keeps so many parts and no more (`told::KEPT`); past that a part is made for the one reading
and dropped. **A full room costs time and changes no foot**: which thread takes the last of it is
chance, and a foot searched for instead can differ in its last bits.

## A sheet's offset at a pole is the limit of its normal along the collapsed row

**Gate:** `net_inverse::a_balls_net_offset_is_a_ball`.

**A sheet's offset at a pole is the limit of its normal along the collapsed row**
(`offset_at_pole`): a ball's net offset is the ball grown, an apex's offset the circle of its rows'
limits. Gates: `net_inverse::a_point_on_a_rational_net_is_read_back_to_itself`,
`a_balls_net_offset_is_a_ball`.

## A sheet's offset beside a pole reads the sheet's rates about its point

**Gate:** `brep_offset::a_spheroids_cavity_is_read_on_its_surface_beside_its_poles_and_meshes_closed`.

**A sheet's offset beside a pole reads the sheet's rates about its point** (`geom::sheet_d2`,
`Net::d2_about`): where a rate of the sheet is under a thousandth of the point's distance from the
origin and its rates', the net is read again with each pole taken less the point. Beside a row
collapsed to a pole, `S_u` is otherwise a difference of sums of the pole's coordinates, off by
their rounding, and the normal built on it any direction at a hair from the pole; read about the
point, the collapsed row adds nothing and each rate is held to rounding of its own size, so the
offset stands its distance along the sheet's normal to rounding however near the pole it is read.
Elsewhere the sheet is read once, as before, to the bit.

## A point's foot on a spline sheet near a hint is a function of the point and the hint alone

**Gate:** `net_inverse::a_points_foot_near_a_hint_does_not_depend_on_what_was_asked_before`.

**A point's foot on a spline sheet near a hint is a function of the point and the hint alone**
(`Surface::inverse_near`, `geom::net_search`): where Newton's method from the hint settles off the
sheet, the whole sheet is searched cold for a nearer foot — not from the thread's last foot, which
the search keeps wherever it stands within a thousandth of the point's size of the sheet — so a
walk's end and its pcurve's end read the same point the same (benchy's face #27487, its corner
crumpled back within 9.5e-5 of its corner vertex: the vertex read on the corner as one edge's end
and on the crumple as the next's start, a loop broken in parameters where the file's is whole).

## A foot from a hint is not held at a knot where the sheet stands still

**Gate:** `net_inverse::a_foot_from_a_hint_is_not_held_where_the_sheet_stands_still`.

**A foot from a hint is not held at a knot where the sheet stands still** (`geom::net_newton`,
`nearer_beside`; #1161): where Gauss–Newton comes to rest with the gap square to no rate of the
sheet — at a knot where a rate jumps (a joint of continuity none) or comes to nothing (a row of
poles given twice: a run-on started from the last row again) the one-sided step stands still
though the sheet comes nearer across the knot — a step a ten-millionth of the domain along either
parameter that brings the sheet nearer by more than the coordinates' rounding is taken, and the
method goes on from there; where none does it is a foot (or the domain's edge with the point beyond
it), as before. Held at the knot, benchy's well wall, run on past its bow row from that row again,
gave a point 0.024 off the wall the knot as its foot; the meeting of the wall with the gunwale's top
pulled a point between two of its traced points onto that foot 0.02 along itself, the curve fitted
through it folded back on itself there, and the round at the bow, applied, met that edge with its
faces ordered back to front.

## An offset's foot from a hint is not held where its sheet stands still

**Gate:** `net_inverse::an_offsets_foot_from_a_hint_is_not_held_where_the_sheet_stands_still`.

**An offset's foot from a hint is not held where its sheet stands still** (`geom::continued_foot`;
#1161): a point's foot on a sheet's offset is its foot on the sheet's continuation, sought by
Newton's method from a hint, and where it comes to rest within the sheet's domain at a knot where
the sheet stands still it is stepped across as the sheet's own is (`nearer_beside`, the rule above)
and goes on. Held there, a point 0.6 off a sheet run on from its last row again, its foot just
short of that row, read its foot 0.01 off the true one.

## A point on a sheet's offset is read there, though another part of the sheet is nearer

**Gate:** `net_inverse::a_point_on_an_offset_is_read_there`,
`net_inverse::a_point_a_hair_off_an_offset_is_read_beside_the_last`.

**A point on a sheet's offset is read there, though another part of the sheet is nearer**
(`geom::offset_foot`, `geom::proved::standing`; #1104): the sheet's nearest foot is not the one a
point on its offset stands `d` off along the normal where the sheet comes nearer elsewhere, and of
points on the offsets of crumpled sheets, a twentieth of their size off, 395 of 960 were read off
their own offset. Where the foot in hand does not stand `d` off to a billionth of the size, every
place within the sheet's domain the point stands square to is weighed, and the one it stands nearest
`d` off, along the normal, is the foot, if any does so better than the foot in hand and to a
thousandth of the size. None is missed: a patch is passed over only by its Bernstein coefficients,
where all of it is nearer the point than such a place could be or all farther; where the distance
rises or falls all across it one way; where the point is on the offset's other side of it all; or
where it holds one place square to the point at most (`single`: the distance's two rates take no
value twice over it) and that one is known. Any other is halved. The last reading is what makes the
search cheap, most being asked of a foot already right to a millionth. **Where the last point's
foot leads to the foot in hand, only a place the point is on the offset of, to a billionth of the
size, is taken before it**: a march's next point is off the offset it follows until it is settled,
and read on another part that stood nearer its distance by a hair, the march went on there (3DBenchy's
hull, its rounds led onto another part of it: brep-bench's `integration/benchy`). **Not weighed**: a place on
the sheet's edge the point is not square to, and one on the sheet carried on past its domain, which
is still found from the last foot or the sheet's own.

## That a point stands nowhere else is proved for a ball of points at once

**Gate:** `net_inverse::a_march_beside_an_offset_is_read_by_its_balls_as_point_by_point`.

**That a point stands nowhere else is proved for a ball of points at once**
(`geom::proved::stands_nowhere`): the points of a march stand a hair off the offset it follows till
it is settled, and each was asked, by a proof of its own over the whole sheet, whether it is on the
offset of another part: none is, all along it. One proof answers for every point within a radius:
the sheet's patches are passed over by the same readings, each held as far as the ball's points
move it, and what is left lies in rectangles of the parameters that hold one place square to the
point at most, whichever of them it is (`lone`: the two slopes' rates, over all the rectangle and
the ball, have a determinant of one sign). A point of the ball is then asked of each rectangle's one
place alone. **A ball says only that there is none**: where it does not say so, or is not proved
in 160 patches, `standing` is asked as before, so an answer is the same with a ball or without, and
balls outlast a search's warm starts. Read on 3DBenchy: 603,000 answers, each the full proof's.

## A point's distance from an offset is read from its foot on the offset's side

**Gate:** `net_inverse::a_points_distance_from_an_offset_is_read_on_the_offsets_side`.

**A point's distance from an offset is read from its foot on the offset's side** (`geom::offset_foot`,
the `implicit` of `Surface::Offset`; #1161): the thread's last foot on the sheet is kept as a
point's only where the point stands `d` off it on the side `d` lays the offset, along `S_u × S_v`;
and where the foot found from the sheet's own warm start stands `d` off on the other side, the
sheet is searched cold. Both warm starts kept a foot within a thousandth of the sheet's size of the
nearest, as an offset's still does, so a point on the offset beside a second layer of the sheet a hair farther, the point on
that layer's other side, read `2d` off its own offset after a point near that layer. #3DBenchy's
well walls, each run on past the stem round under the other: a ball's centre on both walls' offsets
read 1.2 off one of them from a foot along the run-on, the march of the two offsets' meeting stepped
onto a second branch 1.4 away, and the round of 0.6 down the bow's crease rolled off its own meeting
and was refused.


## A foot on a sheet's continuation is a foot, or none is given

**Gate:** `net_inverse::a_foot_on_a_sheets_continuation_is_one_or_none`.

**A foot on a sheet's continuation is a foot, or none is given** (`geom::continued_foot`): Newton's
method that spends its steps without settling gives a foot only where the point stands along the
normal there, to the millionth of a radian `net_newton` reads by; else none, and the caller searches
the sheet. Where it had stopped was given before. A ball's centre on the offset of #3DBenchy's well's
wall, its deck at 9 mm, was sought from a foot at the wall's top and given one past the wall's bottom
edge, 0.6023 off it and 0.6014 along the normal, within the `NEAR` a thread's last foot is believed
by: the centre was moved 0.024 along the crease, and the spine fitted through it folded back on
itself. The gate's wall bends into its floor, its offset past the bend's own radius and short of it,
each point sought from every start up the wall.

## A sheet's distance at a crease is the point's from the crease, and a foot's search stops on it

**Gate:** `creased_sheets::a_sheets_distance_in_a_creases_fan_is_the_points_from_the_crease`,
`creased_sheets::a_foot_held_a_rounding_inside_an_edge_is_on_the_edge`.

**A sheet's distance at a crease is the point's from the crease** (`geom::patch_side`, the
`implicit` and `gradient` of `Surface::BSpline`, `Surface::Offset` and `Surface::Defined`): a
crease is a knot within the domain of multiplicity at least the degree whose two sides' rates turn
by more than a millionth of a radian there (`geom::creased`). A point in the fan between the two
sides' normals has its foot on the crease, where the distance along either side's normal falls
short of the point's by `1 − cos` of its angle off that normal; where a foot inside the domain
has the point standing off the normal there, the distance is the point's from the foot, signed by
the side it stands, and its gradient the way from the foot — both sides read alike. **A foot
within `BESIDE` of the domain's width of its edge is on the edge**, and a point past the edge reads
its distance along the normal there, the sheet's extension's: Newton's method holds a foot a
rounding inside the edge it is clamped to, and read as a crease's, benchy's rim round's canal gave
a point a step past its edge that step as its distance — a march off the canal projected back onto
its start, took it twice more, and the cap's curve fitted through them stood 4e-5 off the plane it
was cut by, enough for the next Boolean's face walk to take the wrong edge. A
normal made of a rate's rounding, where the rate comes to nothing, is none: read a step toward the
domain's middle, as where it is not defined. **A foot's search stops on a crease** (`net_newton`,
`continued_foot`; `crease_ways`, `crease_step`): Newton's method, its model one side's, would step
over the corner to that side's foot past it and back without end; a step is stopped at the first
crease it would cross, from a crease it goes to the side whose own rate leads nearer — a
ten-millionth of the domain's width where the model's step does not — and a parameter on a crease
neither side of which leads nearer is held there, the other found alone. No foot is taken on a
crease from one side's rates square to the gap (a rate there coming to nothing) where the other
side leads nearer. Before, benchy's well wall — its knot of multiplicity three followed by its pole
row given again, 0.7° creased — read a ball's centre on the round's offset 8.4e-5 off it from one
side's warm foot (8.6e-13 cold), and the round's canal missed its fit by 0.24; a point in a plain
crease's fan was given a foot 2e-4 in parameters past the crease, 4.5e-5 off in distance. The
gate's walls turn by 0.05 at a crease, plainly and with the pole given again; a sweep round the
crease and back at three distances, from either side's warm foot, reads the sheet's and its
offset's distance to 1e-10 of the closed form, the gradient within the fan the way from the
crease. The second's square holds the foot of a point past an edge 1e-14 inside it, and a point a
millionth to 0.2 past each edge, on the plane and off it, reads the plane's distance and normal.

## A curve or a sheet cut a rounding off a knot is cut at that knot

**Gate:** `brep::a_curve_cut_a_rounding_off_a_knot_is_cut_there`.

**A curve or a sheet cut a rounding off a knot is cut at that knot** (`nurbs::segment`): a knot
within `part::ROUNDED` of the stretch's end, as a part of the knots' span, is taken to be that end.
The end put in beside it closed a span of no length, its poles one point and the curve's rate there
none, and the search for a foot, started at the end, never left it: a round's contact cut where its
canal's strips join, 3e-17 off the knot there, did not hold a point 9e-3 along it, and the edge
ending at that point was not read there ("a plane's pieces do not close").

## A face family's wall is read past its patch on its own net run on

**Gate:** `family_rounds::a_wall_read_past_its_patch_is_its_net_run_on`; in the solver's suite
`benchy::the_bands_rounded_rims_are_the_references`.

**A face family's wall is read past its patch on its own net run on along its tangents**
(`family::Sheet::side`, `family::own_net`, `geom::run_on_net`): that is the continuation it is cut
by once put on its net (`fit::on_nets`), and the plane an arc's wall goes on into. Its own
polynomials carried on bend away from both. Within a millionth of the wall's size of its edge the
wall's own reading holds, so a point of the edge stands on one surface whichever side it is read
from; a wall with no such net is read as before.

## A spline wall is read on the poles its span holds, and its foot sought from a grid it keeps

**Gate:** `family_nets::a_wall_over_spline_rails_is_written_as_their_tensor_product`,
`family_rounds::a_wall_read_past_its_patch_is_its_net_run_on`.

**A face family's wall over a B-spline is read on the poles its span holds** (`Sheet::spline_ders`,
`nurbs::ders_of`): each pole is a polynomial of the station, and a point of the wall reads the
`degree + 1` its span reaches, not every one, summed in the order the whole edge's are, so the point
is the same to the bit. **The grid a foot is sought from is the wall's alone**, read once and kept in
it (`Sheet::grid_starts`), a spline's and a round's as a line's rulings are. A wall of 172 poles made
a spline of them all for each of the 85 points a piece's search starts from, and that was more than
half of what Benchy's band took to build.
