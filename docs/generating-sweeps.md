# Generating sweeps: the supported class

**Decision (2026-09-22).** The goal is a declarative hypoid gear pair. The two prerequisite
projects set on 2026-09-10 were an arbitrary spacetime sweep and reliable Boolean meshes.
The first has turned out to be a research problem. Five milestones and Phase 3a–3d of
`solid/swept_boundary` close the closed-form cases. The tumbling, slid and tilted cylinders
and the thin plate still refuse. The ordinary cylinder still fails 324 centroid checks
through the production constructor. We therefore stop pursuing arbitrary sweeps. Solvent
supports one class of sweep: the class that generates bevel and hypoid gears. It refuses
everything else, naming the condition that failed.

This is a scope reduction, not a relabelling. A sweep outside the class is refused even when
some construction happens to produce a plausible mesh for it.
[The execution plan](generating-sweeps-plan.md) holds the phases and exit gates.

## Why this class is tractable

For a full revolution under a rigid motion, the contact condition on one circle of latitude
is `A cos θ + B sin θ + C = 0` (`RevolvedSurface::contacts`). It has at most two roots, and
they are found in closed form. The swept boundary is then a small, known set of pieces:

- one envelope per profile segment (line, arc or circle), and
- one sharp-edge sweep (a fan of normals) per convex crease.

A rack (a prism under a translation seen from a rotation, 2026-10-03, issue #61) is simpler
still: the contact condition of a point of the prism's side is affine in the roll,
`s n·d − n·(ω×(p−o)) − s t n·(ω×d) = 0` (`NormalVelocity::Affine`), one root in closed form.

Nothing about the boundary has to be discovered by tracing an arbitrary field. If the tool
clears the blank at both roll limits, the end caps lie outside the blank and need not be
built. A general tumbling sweep has none of these properties, which is where the
general project spent its effort.

## The class

A sweep `removal := solid({ p | p inside(under: generating, over t in (a, b)) tool })`, or `solid({
p | p inside(under: generating) tool })` cut from a body, over the
roll it takes through the body's material (`solid::roll::interval`, the one interval every reader
asks), is **admitted** when all of
the following hold. Each condition is a predicate evaluated on the solved model, and each
failure is reported with its witness.

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| T1 | The tool is read from its B-rep (`SweepContacts::read`, `Tool::read`, #721 F1b), whatever drew it — revolutions, regions, prisms drafted or not, placements, intersections — every face a face of revolution of lines and circles, a ruled side of lines or arcs (drafted or not), or a plane; a plane that is no side clear of the blank over the roll unless it is a cap of one prism standing alone (its B-rep one prism, drafted or not and of any loops, `admission::Lone::read`; #684 F, AC; under a screw, a turn or a slide, AE), or under a constant twist holds no contact (a partial revolution's end the motion's normals never lie in, #721 F1d); or a union of such tools, each member swept alone (below). | Every face has closed-form contacts. A prism within another tool, or drafted, cuts with its sides only; one prism standing alone is sectioned across where its cap reaches the blank (T3), or under a constant twist its characteristic walked over the cap. | The face no reading takes (a free-form face, a meridian no line or circle, `read::Unread`) with a point of it, a drafted corner where an arc meets a side at an angle, a conic the class pairs no corner of (#721 G8, #962), or the plane that passes through the blank where it is no lone prism's cap (and, under a constant twist, the contact crosses it). |
| T2 | Every profile vertex inside the swept region is convex or tangent, and so is every crease where a drafted prism's halves fold (#721 F1b: drafted outward both ways, it is concave). | A convex corner sweeps a fan of normals. A concave corner sweeps nothing, but it trims two envelopes against each other, which is not supported. | The vertex and its turning angle. |
| M1 | The motion is one rotation about a fixed axis, or one rotation (or one translation) relative to another rotation (`motion(about: …)`, `motion(along: …)`, `motion(m, relative_to: n)`), at constant ratios, with a finite increasing roll. | This is the generating motion of a face-milled bevel or hypoid, including skew axes, and of a rack cutting a spur gear. | The motion node outside the class. |
| M2 | Each tool point's contact condition changes over the roll, or holds a nonzero value. | Where it is zero throughout, the point is on the boundary at every time, and a contact time cannot parameterize the surface; a nonzero constant touches at no time and bounds nothing (#684 F: a prism's side square to a rack's line of centres). A single rotation is like that everywhere (its tool-frame twist is constant), so the generator's motion is a relative one. This is the native path's existing refusal. It is checked at the samples, at a pole (whose normal is the axis), and between samples: the equation is C + a cos + b sin in the roll, and where (a, b) turns right round between two samples, or winds round a sample cell, with roots on every side, a point there has C and the amplitude both zero. That happens where the tool's normal passes through the point where two meeting axes cross. | A tool point whose path reaches the blank. |
| E1 | The tool at both roll limits has no common volume with the blank. | Then no end caps are needed inside the blank (the existing refusal). A sweep rolling `through:` its body (#271, `solid::roll`) holds it by construction: its roll is found by marching out from 0 until the tool is proved clear of the body's material, so only a stated `from:`/`to:` can fail it. | The limit and the overlap volume. |
| E2 | Every source point whose contact reaches the blank has at most one contact time within the roll. | One sheet per placement, as the bevel pinion already satisfies. | The source point and both times. |
| E3 | The generated area factor J stays away from zero over the region reaching the blank. | A zero is a fold of the envelope: the cusp of undercut. J alone passes through infinity where a point's two contact times merge, which is a fold of the time chart and not of the surface. So the sign is read from J times the rate of the contact condition, which changes sign only at a true fold. | The contact point and the factor. |
| E4 | A placement's sheet does not cross itself inside the blank. | Sheets of different placements may cross, since the kernel split handles that. A self-crossing sheet is the defect the hypoid investigation found (`split_at_crossings`). | The pair of sheet points. |

### Screws: the constant-twist class

A screw (`motion(about: axis, advance: lead)`) has constant tool-frame twist: every tool point
moves the same way relative to the tool at every time, so M2 fails everywhere and a contact time
cannot parameterize the surface. Instead the contact set is fixed on the tool. Its **characteristic**
is, on each ring of a revolved face, the roots of the same `A cos θ + B sin θ + C = 0`, read once
under the screw's twist, and the boundary is that curve carried along the screw:
S(s, t) = M(t)·c(s), its normal the tool's. `admit_body` dispatches on `Family::screw()`. A screw's
sweep is asked T1, T2, M1, E0 and E1 as above, then (`solid::constant_twist`):

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | The characteristic is regular through the reach and a margin past it: no ring is about to lose its two roots (a double point, where the curve turns back on the ring), none is stationary, and the walk never jumps at a concave corner. | The sheet is one regular curve carried along; at a convex corner it runs round the corner's fan (below), and where both faces meet the corner at one point it is creased there (#684 V, below). | The face or the corner, and the ring. |
| S2 | At most one characteristic point of a ring reaches the blank, and every point that does lies on one stretch. | One sheet per placement, one point per station. | The second point. |
| S3 | The characteristic never runs along the screw's velocity: `(c′ × v)·n` keeps one sign and stays above `least_factor`. | A zero is a fold of the sheet. Read at each node in closed form and signed by `F″` (#1119), so a node past a fold is refused by itself. | The face and the factor. |
| S4 | The section square to the axis (each characteristic point carried along its path to one height) does not cross itself. | The sheet is the same at every height, turned and raised, so it meets itself exactly where its section does. | The two points. |

The walk samples `rows` rings along every face, then samples the stretch it found `rows` times
across its reach, so a reach that is a sliver of a large round is asked as finely as one that is a
whole face. Each point's path through the blank is read a degree of turn apart. These rows are
sampled too.

The sheet (`brep::sweep::helical`) is exact at every node and every withheld point: rows run along
the sheet's section square to the axis, `Characteristic::on_section`. The characteristic itself has
a corner wherever the tool's profile changes curvature, by a step along the screw's path that the
sheet does not show, while its section is as smooth as the sheet. Columns run along the roll over
the stretch that carries the section past the blank. It is fitted, judged and refined by the loop
the traced sheet shares (`sheet::settle`). The split, cells, agreement and files are the generating
class's. `rust/examples/twist_drill/` is the worked case (`tests/twist_drill.rs`).

**Finite screws at a short lead (#721 F4).** The roll can fail to carry the section past the
blank even when E1 and S1–S4 hold: the delays that carry all characteristic points onto one
plane take their spread out of the finite roll, and can span more than all of it. Where an end
of the section's columns that the roll cut short stands in the blank (read at the
characteristic's nodes), or none is left, `helical_sheet` uses `M(t)·c(s)` directly, with rows
along the original characteristic and columns over exactly the stated roll. It keeps the
same sampled admission, edge-clearance, withheld-position and normal checks; no extra
poses or relaxed tolerances are used. `short_screw.sv` advances 3 mm per turn over 280°,
while its section's delays span 323°; over 400° the same pass leaves the section 77° of the
240° it needs. Gates:
`prism_twists::a_screws_section_can_span_more_than_its_roll` (both signs of the lead, and
the longer roll),
`solid_sweeps_examples::the_short_screw_carries_its_characteristic_over_the_stated_roll`
(independent half-space volume, zero STL/field disagreement at 0.01 mm, stepped build),
`turns_and_slides::a_torus_screwed_at_a_short_lead_is_carried_across_its_seam` (a tool of
revolution, its characteristic across its face's seam) and
`swept_vertex::a_short_screw_whose_section_crosses_still_fails_s4` (a genuine crossing
still refused). The native path retains its temporal-contact refusal for a screw.
This settles the roll that stops short of the section only: S4 crossings, rim fits and
inverted triangles remain F4 work; at 2 mm per turn the same bar builds but STL export refuses
two inverted triangles.

### Turns and slides: the constant twist's two limits (issue #684)

A turn about one axis (a screw of no advance) and a slide along one line (a screw of no turn) have
constant twist too, so their contact set is fixed on the tool as a screw's is, and the boundary
is the characteristic carried. `Family::twist` reads all three, a slide as a screw turning at no
ratio about the line along its direction through the origin; `admit_body` asks each the rows above,
T1, T2, E0, E1 and S1–S4. What differs is the section the sheet is read along (`Screw::station`):

- a **slide's** is the plane square to it, a station a height along it, as a screw's is; its sheet
  is the section extruded, its columns spread across the blank's heights (eight to start, the fit
  refining them), and each point's path through the blank is read in 360 steps across them;
- a **turn's** is a half-plane through its axis, a station an angle about it: each characteristic
  point is carried round to it at its own height and radius, so the sheet is the section revolved,
  its columns over the roll (a turn keeps every height). Each node's delay to the section is read
  along the walk, within half a turn of the one before, as the section is one curve. S4 reads the
  section in its half-plane, by radius and height.

One refusal is the limits' own:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | No ring the walk passes between two of its stations is in contact all round where its path enters the blank. | Such a ring is all characteristic, and the boundary leaves the walked branch along it. A turn about an axis the tool's own axis meets has one, every normal of it through the point where the axes meet (found before the walk and walked onto, below, #684 X); a slide square to the tool's axis, or a turn about an axis parallel to it, has one wherever the normal lies along that axis, in a plane the motion keeps (a slide along the tool's axis is read whole, below). The roots either side need not move (the ring's two roots stay in the plane of the two axes), so a sampled station never sees it: the contact equation's amplitude turns right round instead, and where it turns more than a quarter turn between two walked stations, the least of the ring's three coefficients between them is sought (Brent's method). The field gate found the first one, on a torus leaning toward the turn's axis, before this row did. | The face, and a point of the ring in the blank. |

E1 holds as for a screw, so a slide passes the tool right through the blank and a turn swings it
across from clear to clear, unless the turn is a whole one (below). A flat face the motion keeps
in its own plane (a disc square to the turn, a face along the slide) is walked across its line
where it reaches the blank (below, #684 O), and a characteristic that closes on itself within the
blank's reach, a tool passed wholly through it, is built as a tube (below, #684 W); a tool slid
along its own axis, whose rings touch nowhere or all round, bores the cylinder of its greatest
radius, and a tool turned about an axis its own meets is walked onto its ring in contact all round
and off it (below, #684 X). Still refused: a ring in contact all round in a plane the motion keeps
(S1). A prism tool is read along its rulings
(below, #684 M). A ball under
a turn or a slide is still its tube (`solid::canal`, below), never asked these rows.
`tests/turns_and_slides.rs` and `tests/solid_sweeps_examples.rs` are the gate: a torus slid up a
rod, square (its tube's lens, `rust/examples/solid_sweeps/slide.sv`) and tilted, a cylinder slid
with its caps clear (a circular segment), and a torus turned across a ring sector, upright
(Pappus) and leaning across the turn (`solid_sweeps/turn.sv`), each removed volume computed apart
from the core — a tilted torus's from its centre circle alone — and held to the exact solid, whose
STL agrees with the field; and the straight-fluted drill
(`rust/examples/twist_drill/straight_flute.sv`, the twist drill's wheel slid square to the axis,
its flute the wheel's own profile).

### A whole turn (issue #684 N)

A sweep depends only on the path its motion takes, not on how fast or how often it is taken. A
turn carried round a whole turn or more therefore sweeps what one whole turn sweeps: a solid of
revolution, its boundary the characteristic's section in a half-plane through the axis revolved
all the way round (`Characteristic::whole`). Its contacts are read once round from the roll's
start where they are read (`SweepContacts::read`, `whole`, `domain`), so the walk, its rows, the
sheet and the accuracy meter all ask and build of a roll of two turns what they do of one. The rows are a turn's, S1–S3 and S4's
section read by radius and height, but for one:

- **E1 is not asked.** The tool at either end of a whole turn lies within what the turn sweeps,
  so its ends need not be clear of the blank and no end pose is built: the roll may start and end
  inside it, as a part turned once in a lathe against a form tool does.

The sheet (`brep::sweep::helical`) is laid as a turn's is, its columns once round from the roll's
start, the last column's pose the first's to the bit, so its first and last columns are one curve.
Only its rows' ends (the characteristic's ends) must leave the blank; the columns' ends lie where
they will. Fitted and judged as any, the sheet is then cut into faces round the turn
(`Fitted::named` with `around`, `brep::build::grid_sheet`), four of them, and where it runs onto
and off a convex corner's fan, into bands across them too, every neighbour sharing its edges and
the last round closing on the first's. One face of a closed surface would carry a seam across the
blank, which a split does not finish; a ring of faces carries an edge. The split, cells and
agreement are the class's; the blank's own seams, where it is a solid of revolution about the same
axis, are crossed as any edge is.

`tests/turns_and_slides.rs` (`a_whole_turn_grooves_the_whole_ring`: `turn.sv`'s leaning torus
round the whole ring, over one turn and over two, Pappus over its shadow six times the sector's)
and `tests/solid_sweeps_examples.rs` (`rust/examples/solid_sweeps/whole_turn.sv`: a V wheel leaning
across a rod turned once round it, its sheet twelve faces, three bands each four round; Pappus over
the wheel's shadow, read by the signed distance from the nearer flank round each circle about the
axis) are the gate, each STL agreeing with the field; `tests/object_builder.rs` builds the wheel's
at the page's samples. A ball turned a whole turn is still its tube, the canal's whole torus.

### A joint driven by a law: a sweep is its path's (issue #684 L)

What a sweep removes is every pose its motion stands the tool at over the roll, whatever the rate
each is reached at, how often, or in which order. A joint driven by a law of the roll
(`fix(value == law) f`, #391 S5) stands the tool at the joint's own pose at the law's value, so over
a roll `[a, b]` it stands it at the joint's poses over the values the law takes there. The law is
continuous (its enclosure carries only continuous functions), so those values are every one between
its least and its greatest, and the sweep is the **joint's sweep over that interval**: a turn, a
slide or a screw at a constant rate, admitted and built as one. A cam's rise, dwell and return, a
rocker swung out and back, a slide that overshoots and settles: each sweeps what its joint does
over its reach.

- **The reach** (`Law::range`) is the global minimum search the swept field uses
  (`interval::minimum`), run each way over the law's enclosure narrowed by the mean value form (its
  value at a stretch's middle and its rate's enclosure across the rest), to `RANGE` (1e-12
  radians, or that fraction of the law's values at the roll's ends where they pass a radian). Its
  least and greatest are values the law takes at the search's witnesses; a law the search leaves
  unsettled is not ranged. A law no enclosure is carried of (`tan`, `exp`, the roundings, …) is not
  ranged, and its sweep is refused as before.
- **The restatement** (`solid::paced`): a body reaching a sweep under a driven joint is built from a
  copy of the drawing in which that sweep, in its place and under its name, is the joint's sweep
  (`MotionDef::Driven`'s `of`) over a roll stated as the law's reach (`paced::lowered`). Admission,
  the exact construction, the accuracy meter and the page's stepped build read the copy
  (`solid::lowered`), before a union is distributed (#684 C), so a union under a drive is its
  members' sweeps under the joint.
  The export holds what it builds to the drawing's own field, the driven sweep's, so the gate
  compares the restatement with the law it restates. A ball under a drive becomes the canal's
  closed form; read along its path, it would stop where the law turns back (B1).
- **Not read so:** a driven joint seen from another motion (`seen_from:`, a cam's follower as the
  cam sees it). Its screw moves as the law runs, a path no constant-rate joint takes, and it is
  refused at M1, saying so. A law that stands still over the roll moves nothing and is not read.

The native OCCT path refuses such a body by name (`--kernel rust` builds it).
`tests/paced_sweeps.rs` is the gate: laws' reaches against their closed forms (1e-12), monotone,
kinked, dwelling and turning back within the roll; `slide.sv`'s wheel risen, dwelt and returned,
the slide's lens; `ball.sv`'s ball rocked out and back, Pappus; a drive seen from a turn, refused.
`tests/solid_sweeps_examples.rs` holds `rust/examples/solid_sweeps/rocked.sv` (`turn.sv`'s cutter
rocked out and back by the simple harmonic law) to `turn.sv`'s figure, each STL agreeing with the
driven sweep's field, and `tests/object_builder.rs` builds it at the page's samples.

### Sharp edges: a convex corner's fan (issue #684 E)

A convex corner of the tool's profile turns to a circle of the tool, and every normal between its
two faces' there is the tool's. A point of the circle is on the boundary wherever one of those
normals is square to its velocity, which under a constant twist is again `A cos θ + B sin θ + C =
0` on the circle, its coefficients the fan normal's (`RingFrame::coefficients`). So the corner is
walked as a piece of its own: its stations are the fan's normals, turned in the plane through the
axis from the first face's outward normal to the second's, and each station's ring is the circle.
Where the two faces' characteristics meet the circle at different points (the jump S1 refused
before), the walk runs from the one round the fan to the other, and the sheet there is the
circle's own sweep, tangent to both faces' sheets. S1–S4 are asked of the fan's nodes as of any
face's (`solid::constant_twist`, `Piece::Corner`), under a screw, a turn or a slide alike.

A join is a corner where the faces' normals turn more than a millionth of a radian apart, with the
tool's material between them; a circle's own ends and a tangent join are not. Where both faces'
characteristics meet a convex corner at one point, every normal of its fan is in contact there and
the sweep has a sharp edge along that point's path: the walk steps straight across it and the
sheet is creased there (#684 V, below). A V wheel slid square to its axis is one, its rim moving
along its own tangent where it is nearest the rod.

A fan is usually short and turns far: a 60° V wheel set along a thread's helix touches over 0.06 mm
of its rim while the normal turns 100°, since the rim moves nearly along itself there. The sheet's
rows are therefore laid by length along the section plus each turn of its normal counted as the
section's length over a half turn, which gives the fan a third of them, and the rows where the walk
runs onto and off the fan are rows of the grid exactly. The fitted sheet is cut there into faces
(`Fitted::named`): one sheet across the fan's sharp turn let the kernel read a point of one flank on
the other, and its split found no cell.

`rust/examples/solid_sweeps/vthread.sv` is the case: a V wheel screwed up a rod as a thread is
ground. `tests/solid_sweeps_examples.rs` holds it to a section read apart from the core (each
point's helix back through the roll tested against the V by the signed distance from its nearer
flank) to 2e-6, and `tests/turns_and_slides.rs` a V wheel slid tilted 25° to its shadow along the
slide to 3e-6, each STL agreeing with the field; slid square, it was refused at S1 before #684 V.

### Prisms under a constant twist (issue #684 M)

A prism's side has no rings, but it has rulings: the lines along it from one cap to the other,
one through each point of its edge. A screw, a turn or a slide moves the points of a ruling as one
affine field moves them, `v(p) = ω × p + d` read on the tool, and a ruling's normal is one (a
drafted side's too: each side is ruled between its two end sections, #684 G). So the contact
`n·v` is linear along each ruling, and a ruling has one point of the characteristic, read from its
contact at the ruling's two ends — or none on the tool, where that point lies past a cap. A convex
corner of the profile is a ruling the two sides share, carrying every normal between theirs, so
it is walked as a revolution's corner is (#684 E): a station on it is a normal of its fan, and its
ruling the same line at every station. The walk crosses from a side round a corner's fan onto the
next side where the characteristic jumps there (`solid::constant_twist`, `Piece::Ruled`), and S1–S4
are asked of every node as of a revolution's; the sheet is built as a revolution's is
(`brep::sweep::helical`), cut into faces where it runs onto and off a fan.

A ruling's root runs out along it toward a cap wherever its normal turns square to `ω × e`, `e`
the ruling's direction — under a turn, where the normal lies in the plane of the axis and the
ruling; at a corner, as its fan's normal turns toward such a side's. Stations spread evenly in the
piece's own parameter crowd far from where the root moves fast, so a piece's stations are spread
by the characteristic's length instead (`Ruled::lengths`: each root held a quarter of the ruling
past either cap, each turn of the normal counted as the ruling's length over a half turn). The
walk then samples the root's run out to the blank's edge and the margin past it as finely as
anywhere.

Where the motion moves every point of each ruling alike — a slide, or a screw along the prism's
own extrusion — the contact is the same all along each ruling, and no ruling has one root: the
rulings in contact are whole, the silhouette. Each side and each corner's fan is read across at
256 parameters for the roots of `n·v`, each refined between two that differ in sign, and each
silhouette ruling is a piece of its own whose stations run along it (`Piece::Line`). Two of them
in the blank are two stretches (S2); the sheet is one of them carried.

A motion that keeps the plane of the tool's prisms (a turn about an axis along the extrusion, a
slide square to it) is still the planar subtraction class's (below): `admit_body` asks it the
planar rows outright, as it did before the constant twist read prisms. A cap of a prism standing
alone or placed is walked where the characteristic runs over it (below, #684 AE), and the crease
where a drafted prism running both ways from its parting plane folds (below, #684 AG); any other
prism's caps T1 asks clear of the blank over the roll (`admission::ends`). One row more is the
prism's own:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | No ruling of a side or a corner is in contact all along it where its path enters the blank, but a lined side's (below, #684 AF), and none of a plane side the motion keeps in its own plane, square to a turn's axis, which is walked across its line (below, #684 O). | There the characteristic runs along the ruling, off the stretch the walk follows, which crosses each ruling once. A ruling's contact is nought at both its ends there, so between two of the coarse stations where both ends' contacts change sign (or are nought), the least of the two together is sought (Brent's method). Under a slide, a side in contact at every parameter read is a face kept in its own plane, which the class reads of a prism only under a turn. | The side or the corner, and a point of the ruling in the blank. |

`rust/examples/solid_sweeps/square_thread.sv` is the case: a rectangular bar standing across a rod,
screwed along it as a lathe cuts a square thread. The tip touches along its middle and the
corners where it meets the flanks out along their rulings, ever farther as their fans' normals
turn toward the flanks', which the screw slides along and never touches; the groove widens outward
by the turn a corner point makes to come round to the tip's plane. `tests/solid_sweeps_examples.rs`
holds it to that groove in closed form, `2π L/p ∫ r (w + p acos(r₀/r)/π) dr`, within 5e-6, and
`tests/prism_twists.rs` holds a bar of square section stood on a corner and leaning 20° across a
turn (the groove its corner's line turned, a hyperboloid of one sheet, in closed form), the same bar
drafted 2° (its corner still a line, its square distance from the axis quadratic in the height),
and the bar slid aslant across a cube's top (its lowest corner's silhouette ruling slid, a plane),
each STL agreeing with the field and each volume within 7e-6; with an upright bar turned still the
planar subtraction class's, and refused: a side along a slide (S1; a side square to a turn is
walked since #684 O, below), and
the thread's bar too short to stand past the rod (S1: its corners reach the caps at the prism's
vertices, below). `tests/object_builder.rs` builds the thread at the page's samples.

### A prism's cap under a constant twist (issue #684 AE)

A cap is a plane, so under a screw, a turn or a slide its contact `n·v` is linear across it, and
nought along one line of it: under a turn the line where the cap meets the plane through the axis
and the cap's normal, which a screw's advance moves across the cap. Where a side meets the cap,
the rim carries every normal between theirs, a fan as a corner's does, and its line is the side's
edge there; so a rim of a plane side is walked as a prism's corner is (`Ruling::Rim`), its
stations the fan's normals turned from the side's to the cap's, its ring the rim's line and one
root a station, read from the contact at the line's two ends. Read along the side's rulings, the
side's root reaches the rim partway along the side rather than at a station's end, so the side's
stations take in those where the contact at a ruling's capped end is nought (`Ruled::crossing`,
read at 256 parameters and refined between two that differ in sign), and the walk steps there onto
the rim's fan. Off the fan's far end it steps onto the cap's contact line (`Piece::Line`, from rim
to rim: the points where the line crosses the profile's edges, in order along it, each stretch
between two whose middle lies on the tool), across the cap, and off its far end round the next
rim onto the next side. S1–S4 are asked of every node as of any; the sheet is the characteristic
carried (`brep::sweep::helical`), cut into faces where it runs onto and off each rim's fan, which
turns a right angle.

The tool is a prism standing alone or placed, undrafted, its profile one loop (`admission::Lone`,
as the generating class's caps ask), and only its plane sides' rims are walked. Its own rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | No corner's, rim's or crease's root runs off its line within the walk's margin of the blank at a vertex some edge of which is no fan the walk reads (a concave corner, a side no line, a cap it does not walk). | There it reaches a vertex of the prism, where three faces meet and every normal of the cone between them is the tool's: the sweep has a sharp edge along the vertex's path. At a vertex every edge of which is a fan the walk goes round it (#721 G1, below); at any other the cone is not bounded by fans the walk reads. | The corner, rim or crease, and a point of the walk in the blank. |
| S1 | A side's root reaches a cap only over a rim that is a line, and the cap's contact line leaves the cap only onto one. | A round side's rim is its arc turned to a fan of its own, which is not walked. | The side or the cap, and a point of the walk in the blank. |
| S1 | Under a slide, or a screw along the extrusion, the walk runs over no cap. | A cap is in contact there all over or nowhere, and the silhouette, whole rulings, turns at a vertex of the prism to run along a rim. | The silhouette's piece, and a point of it in the blank. |

The rows are sampled, as every row is. `rust/examples/solid_sweeps/flat_end.sv` is the case: a
bar leaning 20° out from upright, its flat end facing down toward the axis, turned across
`turn.sv`'s ring sector. The end's contact line turned is a cone, the cut's floor, falling outward;
the inner side's line, crossing its rulings because the section is turned 5° in its plane (a side
facing the axis squarely would touch all along a ruling), is the wall; the rim's fan joins them.
`tests/solid_sweeps_examples.rs` holds it to the bar's shadow read apart from the core — each
height's slice of the bar, a polygon of its six half-spaces, its least and greatest distances
from the axis bounding what the turn removes at that height, summed by Simpson's rule — within
2e-5 at 0.001 mm (at 0.01 mm the fitted sheet's bias over the floor is 9e-5 of the part), its STL
agreeing with the field. `tests/prism_twists.rs` holds the bar leaning 45° screwed 8 mm a turn,
whose advance moves the end's line `k cot 45°` across it, to arithmetic that reads what the screw
keeps, `z − kθ`: a block point is removed where that lies within the span the bar's points at its
radius give, read along each line up through the bar (within 2e-5 at 0.002 mm); and refuses the
bar slid aslant short enough for its caps to stand in the cube (a silhouette over a cap). The
square thread's bar too short to stand past the rod, its corners reaching the caps at vertices,
is walked round them (#721 G1, `capped_thread.sv`, below); the flat
end's bar within a `common` that leaves it whole is the bar, read from its B-rep (#721 F1b), and
cuts as it does. Leaning 40° and screwed 6 mm a turn, the bar is admitted
but the screw's sheet across the rim's fan misses its normals' bars, and the export refuses it.
`tests/object_builder.rs` builds `flat_end.sv` at the page's samples.

### A drafted prism running both ways under a constant twist (issue #684 AG)

Drafted inward both ways from its parting plane, a prism's side folds there in a convex crease
across it whose fan turns from the lower half's normal to the upper's (#684 P). The crease of a
plane side is a line, the halves' edge at the plane, so it is walked as a cap's rim is
(`Ruling::Rim`, `Across::Half`): its stations the fan's normals from the half below's to the half
above's, its ring the crease's line, stepped onto partway along a half's stations where that
half's root reaches the plane (`Ruled::crossing`, as a rim is) and off its other end onto the
other half at the station where its root leaves the plane. A crease turns a few degrees, so its
stretch of the sheet is not cut out as a face of its own (`helical::SHALLOW_FAN`: a fan turning a
tenth of a radian or less stays in the faces either side, its ends still rows of the grid): cut
out, the band was 0.08 mm wide, and the split met the block's side plane in a pcurve 3e-5 off its
edge; the flanks either side are near enough alike that neither is read on the other, which is
what cutting a sharp fan out is for (#684 E). The rows are those above: a corner
of a half whose root reaches the plane does so at a vertex of the prism (S1), a round side's
crease is not walked (S1), and under a slide, or a screw along the extrusion, the silhouette turns
at the crease, which T1 refuses. Drafted outward, the crease is concave, and T2 refuses it, as a
concave corner (#721 F1b).

`rust/examples/solid_sweeps/creased.sv` is the case: a bar of oblong section leaning 20° across
the turn, its inner side facing the axis, drafted 2° both ways from the plane its section is
drawn in. Each half of the inner side touches along its own line, a little either side of the
plane through the axis, and the crease carries the contact between them, nearest the axis where
it crosses the block's middle. `tests/solid_sweeps_examples.rs` holds it to its shadow read as
`flat_end.sv`'s is, from its ten half-spaces, within 2e-5 at 0.001 mm, and `tests/prism_twists.rs`
the same bar screwed 6 mm a turn by `z − kθ` within 2e-5 at 0.001 mm (1.7e-5 at 0.01), each STL
agreeing with the field; the bar of square section stood on a corner and drafted both ways, its
characteristic, the corner's line, reaching the plane at the vertex where the corner meets the
crease, is walked round that vertex (#721 G1, below: refused at S1 before).
`tests/object_builder.rs` builds `creased.sv` at the page's samples, where
the display's fewer samples first showed the thin band's split failing.

### A ruling in contact all along it under a constant twist (issue #684 AF)

A side's contact is linear along each ruling, so read ruling by ruling the walk crosses each
ruling once. Where a plane side's normal lies in the plane of the screw's axis and the side's
rulings, `n·(ω × e)` is nought for its direction `e`, and the screw moves each ruling square to
the normal alike: the contact is the same all along each ruling, a side facing a turn's axis
squarely. No ruling has one root then; the side touches along the whole rulings where that
contact is nought, and nowhere else. Such a side is **lined** (`Ruled::lined`, its rulings read
at 256 parameters, each one's two ends' contacts within `NOUGHT` of the tool's speed of each
other): each ruling where its contact is nought (read as a silhouette's are, refined between two
parameters that differ in sign) is a piece of its own, a line from cap to cap whose stations run
along it (`Piece::Line`, its `side`), the section reading a slide's silhouette gets. Off either
end the walk steps onto the fan of the rim its side meets at that cap, at the fan's first
station, whose normal is the side's and whose root is the ruling's end, and off a rim's first end
onto the lined side's ruling there (`step`); where the line's ends stand past the blank's margin
the walk starts and ends on it. A side in contact all over is no lined side but a flat face kept
in its own plane (below, #684 O). S1–S4 are
asked of every node as of any; the sheet is the characteristic carried (`brep::sweep::helical`):
under a turn, the line in a plane through the axis revolved, a cone.

Under a turn a lined side's ruling lies in a plane through the axis, and the side's edge at a cap
runs square to that plane, along the turn's velocity at the ruling's end: every normal of that
rim's fan is in contact at the one point, and the floor and the wall meet in a sharp edge along
its path. Under a screw the advance moves the rim's root along its line as the fan turns, and the
walk runs from the cap's line round the fan onto the ruling. Elsewhere a ruling in contact all
along it is still refused: at a corner whose fan holds a normal along a turn's axis, or a rim's,
the rulings of the fan either side have their roots, and the walk crosses the ruling where it
stands nearest the axis, so the characteristic branches there, the cut's flat top or floor
running off the walk. The rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | No ruling of a corner, a rim or a side but a lined side's is in contact all along it where its path enters the blank. | The rulings either side crossed, the walk crosses it at one point and the characteristic branches; not crossed, the characteristic runs along a ruling no lined side's, which the class does not walk. Read as #684 M's row is, and the rulings `1e-4` of a station either side read for a root on the tool. | The corner, rim or side, whether it branches, and a point of the ruling in the blank. |

The rows are sampled, as every row is. `rust/examples/solid_sweeps/facing.sv` is the case: a bar
leaning 20° out from upright in a plane through the axis, its inner side facing the axis
squarely, standing past `turn.sv`'s ring sector above and below, turned across it. The side
touches along its ruling in the plane through the axis, and the wall is that line turned, a cone
`10 + z tan 20°` from the axis at height z, the bar's outer side beyond the block at every
height. `tests/solid_sweeps_examples.rs` holds it to the closed form `π/3 · 80 − π/6 (88 −
2/3 tan² 20°)` within 1e-5 (-7.2e-6, alike at 0.01 and 0.001 mm), and `tests/prism_twists.rs`
holds `flat_end.sv`'s bar leaning 45° with its section square, screwed 8 mm a turn, to the
arithmetic over `z − kθ` within 2e-5 at 0.002 mm (1.3e-5), the walk running from the end's line
round the rim onto the ruling `y = −k tan 45°`, each STL agreeing with the field. Both were
refused at S1 before. The same bar turned, leaning 20°, its rim's fan standing at one point, was
refused at S1 until #684 V, which creases the sheet there (below). Refused: a bar of square
section lying across the turn with a corner up in the block (its fan holding the axis's
direction, the characteristic branching, S1). `tests/object_builder.rs` builds `facing.sv` at the
page's samples.

### Flat faces a turn or a slide keeps in their own planes (issue #684 O)

A flat face square to a turn's axis, or along a slide, is kept in its own plane: its contact
`n·v` is nought all over it, so every point of it is on the boundary, and what it sweeps is a
region of its own plane. That is an end mill's flat bottom under a slide, or under a turn about a
line along its axis, and a prism's side square to a turn's axis. Each of its points is carried
onto the motion's section where it stands across the sections — its distance from a turn's axis,
its offset along the face square to a slide — so the section reads the face as the stretch of a
line between where it stands least and where it stands most, and any line on the face between
those two points is a characteristic of it. The walk takes the straight one
(`constant_twist::Flat`): a disc's diameter square to the slide, or along the line from the turn's
axis through its centre; a prism's side from its point nearest the turn's axis (on one of its
edges) to its corner farthest, which stays on the side, the side being convex, and only moves
away from the axis along it. Its stations run along that line, and its sweep is a strip of the
face's plane: the region planar subtraction would read of the face, within the blank, as E1
leaves the tool clear of the blank at both ends.

A face beside the flat meets it where its own characteristic meets the flat's edge, and there
`n·v` of the face's normal is nought, so the in-plane part of its normal is square to the
velocity: the point stands least or most across the sections, an end of the flat's line. Every
normal of the fan between the two faces is in contact at that one point, so the fan is not walked
(`corners` and `prism` leave out a fan beside a flat): the sweep has a sharp edge along the
point's path, between the strip and the face's sheet. The walk steps from the face's root at its
end straight onto the flat's line at the end that is this point, along it, and off its other end
onto the face beside it whose characteristic meets the edge there (`step`). Where a face joins the
flat smoothly (a bull-nose's round), its ring at the join is in contact all round, its normals the
flat's; the walk runs on from the flat's line across that ring at the line's two ends, which lie
on the join. A slot's two walls are both in the blank, two roots of one of the side's rings: S2
lets them be where the walk runs from the one across the flat's line to the other.

The sheet (`brep::sweep::helical`) is the characteristic carried, as every constant twist's is,
and creased where the walk runs onto or off a flat (`Characteristic::creases`). One smooth fit
through a right-angled turn rings out of both faces, so the fit is creased there
(`nurbs::interpolate_creased`): the rows are interpolated along the columns as before, and each
stretch of rows between two creases along the rows at its own rows' parameters, the stretches
joined at their shared row by a knot standing three times over. Each side is then its own
stretch's fit, and a flat strip is its plane to rounding, since an interpolation reproduces the
plane its points lie in. The crease is a row of the grid at every refinement, each stretch at
least four rows; the sheet is cut into faces there (`Fitted::named`), no turn of the normal across
it is counted in the rows' lengths, no withheld contact sits on it, the fold check does not
compare readings across it, and S3 is not read at its node, whose normal is one face's. The rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | A flat face kept in its own plane that reaches the blank is a disc turned all the way round, or a prism's plane side, and a turn's axis passes outside it. | The line across a ring would cross its hole, a partial revolution's would leave it, and a face the axis passes through sweeps across the axis, the section's line reaching it. Read across a 17 × 17 net of the face. | The face, and a point of it in the blank. |
| S1 | The walk meets a flat face only at an end of its line, and runs off its other end onto a face whose characteristic meets the flat there. | Elsewhere the face beside it does not meet it where it stands least or most across the sections; off the end, a vertex of the prism (where the line runs to a corner of a side) is a sharp edge the class does not build. | The flat, and a point of the walk in the blank. |
| S1 | Under a slide, a prism's side kept in its own plane does not enter the blank. | A prism is read there by its silhouette, and the line across the side runs between vertices of the prism, where a cap meets it. | The side, and a point of it in the blank. |
| S2 | Two roots of one ring in the blank both lie on the walk, a flat face's line between them. | One sheet: the walk runs from the one down a wall, across the floor and up the other. | The second root. |

The rows are sampled, as every row is. `rust/examples/solid_sweeps/slot.sv` is the case: an end
mill of radius 2 slid across a block, its flat bottom 3 below the top, cutting a slot whose
section, 4 × 3, the block loses along its 20 mm, exactly (`tests/solid_sweeps_examples.rs`: the
walls and the floor are all planes). `tests/flat_faces.rs` holds the mill set along the block's
edge (a step, the walk ending on the bottom's line, exactly); a bull-nose mill (its quarter round
of radius 0.5 rounding the slot's corners, `(1 − π/4) 0.25` each, within 7e-8 at 0.001 mm, 1.9e-5
at 0.01 by the fit over the round); the mill turned about z across `turn.sv`'s block, 10 from the
axis (the annulus from 9 to 11 over the block's top millimetre, 8.7e-7), and turned a whole turn
(the same, -6.6e-7); and a tapered mill turned (its walls cones `10 ∓ (1 + z/4)` from the axis,
`2π/3 · 10 · 9/8`, 1.0e-6). `tests/prism_twists.rs` holds a bar of oblong section lying along the
turn, its underside square to the axis cutting the floor and its inner side's line the wall, a
cylinder of radius 10 (`π/6 (12² − 10²)`, -2.0e-6), refused at S1 before. Each STL agrees with the
field. Refused by this class: a hollow mill's ring of a bottom slid, which the closed class
builds (a whole slot, `20 × 4 × 3`, exactly; `flat_faces::a_hollow_mill_slid_across_the_block_cuts_a_whole_slot`),
a mill turned a whole turn about an axis through its bottom (S1), which the closed class builds
too (`flat_faces::a_mill_turned_whole_about_an_axis_through_its_bottom_bores_a_disc`, the disc it
covers, exactly), and a bar's side along a slide (S1, `tests/prism_twists.rs`), likewise. `tests/object_builder.rs` builds `slot.sv` at the page's samples.

**Read from its B-rep, a tool standing along the plane its flat face lies in is the planar
subtraction class's first (#721 F1c).** The kernel's dispatch asks the planar subtraction class
before the constant twist's rows under a constant twist, of any tool whose B-rep stands along the
normal of a plane the twist keeps, however it was drawn: an end mill of a cylinder and flat ends
slid square to its axis or turned about a line along it is such a tool, and so are the tapered
mill (its cone a draft), the hollow mill and the mill turned whole about an axis through its
bottom, and the bar lying along the turn. So `slot.sv` and those of `tests/flat_faces.rs` and
`tests/prism_twists.rs` are that class's now, each to the same closed form; the flat-face walk
above is held where no class reads the tool before it — a bull-nose mill, its round a torus, which
stands along no normal (`flat_faces::a_bull_nose_mill_slid_rounds_the_slots_corners`).

### A sharp edge along one point's path (issue #684 V)

Where both faces' characteristics meet a convex corner of the tool at one point, every normal of
the corner's fan is in contact there: the fan's normals lie between the faces', each a positive
mix of theirs, so each is square to the point's velocity where both are. The corner's edge runs
along that velocity, and the sweep has a sharp edge along the point's path, between the two faces'
sheets. That is a V wheel slid square to its axis, where its rim runs along the slide nearest the
blank; a V wheel stood upright and turned about a parallel axis; a prism lying across a turn,
whose rulings the turn moves along themselves where they cross the plane through the axis; and a
prism's side facing a turn's axis squarely, whose ruling meets the rim at its cap where the rim
runs along the turn (#684 AF, refused before).

The walk does not go round such a fan: at the first face's end, where the next face's root is the
same point (within 1e-7 of the tool's size), it steps straight onto it (`Walker::step`, `Step::Sharp`),
and a fan it runs round whose nodes all stand at the point it runs onto it at is dropped, the walk
going from the face before to the face after; the step straight across is read as that fan
standing there in no steps, so one rule drops both. Either way the node at the point is a crease,
marked on the node (`Node::sharp`, `Characteristic::sharp`, `Characteristic::creases`), and the sheet is built over it as over #684
O's: an exact row there at every refinement, fitted along the rows stretch by stretch and joined
by a knot three times over (`nurbs::interpolate_creased`), each side its own face's fit; no turn of
the normal counted across it, no withheld contact on it, no fold read across it, and the sheet cut
into faces there. The fan's own roots at that point are the crease's, on the walk (S2), and S3 is
not read at the crease's node. A standing fan among the walk's last rings past the blank is where
the walk ends, one node at its point.

A face that meets the tool's own axis at an angle, a cone to a point (an engraving bit), is the
same sharp edge at an apex, walked by its own junction (issue #721 G5, below). The rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | A fan standing at one point that reaches the blank lies between two faces' nodes. | There it is a crease; at the walk's end it would leave the sheet's edge on that point's path in the blank. The margin leaves none there. | The fan, and its point in the blank. |
| S2 | Every root that reaches the blank is on the walk, or is a root at a crease's point of the fan the walk stepped across there. | The fan stands at that point, so every station's root there is the crease's point, one point of the sheet. | The second stretch's point. |

The rows are sampled, as every row is. `rust/examples/solid_sweeps/vgroove.sv` is the case: a V
wheel with a 60° rim lying across a block, dipping 2 into it, slid along it square to its axis; the
walls are the flanks' meridians slid, two planes, and the block loses `2² tan 30°` along its 20,
exactly (`tests/solid_sweeps_examples.rs`, to the last digit printed). `tests/turns_and_slides.rs`
holds the V wheel slid square up the rod to the wedge its profile cuts from the rod's circle, two
triangles and a segment in closed form (exactly), and `whole_turn.sv`'s wheel stood upright and
turned once round, the V turned, `4π tan 30° · 7/3` by Pappus (-5.1e-8); `tests/prism_twists.rs`
holds a bar of square section lying across the turn on a corner toward the axis, its section
turned, `π/3 · 101/3` (-6.2e-6, alike at 0.001 mm: the class's other bars turned across this
block read -2e-6 to -7e-6), and `flat_end.sv`'s bar with its section square turned leaning 20°, its end's
line and its inner side's ruling meeting at the rim, to the bar's half-spaces read slice by slice
(-4.8e-6 at 0.001 mm). Each STL agrees with the field. The V wheel slid square was refused at S1
before (`turns_and_slides.rs`'s negative control), and the bar facing the axis turned (#684 AF);
refused by this class: as before a corner's or a rim's root running into a vertex of a prism
some edge of which is no fan the walk reads (S1, `VERTEX`, `swept_vertex.rs`; at any other it goes
round the vertex, #721 G1). `tests/object_builder.rs` builds
`vgroove.sv` at the page's samples.

### An apex on the tool's axis (issue #721 G5)

A face of revolution that meets its own axis at an angle ends in an apex: a cone to a point (an
engraving bit, a countersink, a pointed thread tool), or an arc to one (an ogive, a spindle
torus's lemon). Every normal of the cone of normals round the apex is the tool's there, so where
the motion's velocity at the apex lies square to any of them the apex is on the boundary, and the
characteristic passes through it: on each ring beside it the two roots lie either side, and they
meet at the apex. The sweep has a sharp edge along the apex's path, as V's has along a corner's
point, but the apex's ring is a point and there is no corner's circle to step across.

The walk turns there (`Junction::Apex`, read once where a face of revolution's meridian ends on
its axis with no face beyond and its normal there off the axis, `constant_twist::apex`): it runs
down one root of the face's rings to the apex and back up the other, the way it came, at the
apex's ring's other root. That ring is a ring of no radius, read in closed form as any ring is
(`apex_roots`, `RingFrame::coefficients` and `Sinusoid::roots`): its every point is the apex, moving
at one velocity `w`, and the face's normals round it are the meridian's tangent there `α a + β e(φ)`
turned square to itself in each half-plane, along `β a − α e(φ)`, so the contact is
`β a·w − α (cos φ e₀·w + sin φ f₀·w)`, a sinusoid in the angle round the axis, its two roots the two
normals the characteristic turns between. Each is turned outward as the face's normal is a
thousandth along the meridian, where the material reads the side; the apex itself does not tell it.
Each step takes the next ring's nearest root and, of roots as near as each other, the one whose
normal is nearest the one it stands on: onto or off the apex every root of its ring is the one
point, and every root of the ring beside it as far from it. The nodes hold the apex once, marked (`Crease::Apex`, `Characteristic::apexes`), a crease
as V's: the sheet's exact row there, the creased fit, no turn counted across it, no fold read at
it, the sheet cut into faces along the apex's path. A pointed tool screwed is a thread chased with
its point; turned, an arc engraved; slid along a line not square to its axis, a V cut with the bit
raked toward its feed. Each is the constant-twist class's, under any of its three motions. The
rows, sampled as every row is:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | The walk turning at an apex finds the apex's ring's second root (`APEX` where it does not: the rings beside it have no second root, the apex's path no edge of the sweep). | The characteristic turns from one root of the rings beside the apex to the other there. | The face, and a point of the walk in the blank. |
| S2 | A ring's two roots that reach the blank lie either side of an apex the walk turns at, between them on the walk. | They are one characteristic, in along one root and out along the other, not two sheets over one station. | The second root. |

A face meeting the axis square to it, a smooth pole (a disc's centre, a dome's top), is no apex:
the characteristic runs on across the axis to each ring's other root, and the walk still ends there
by name (`POLE`, D3).

Reading a pointed tool needed the point read right about its apex, in the kernel and in the
drawing's field. A cone's and a spindle torus's meridians in the half-planes either side of the
axis are one curve running across it, so the point of the surface nearest a point lies on the
meridian in its own half-plane or in the opposite one, whichever is nearer (`Surface::inverse`);
read in its own alone, a point behind the apex fell on the generator past it, and the tool's
material read up to a millimetre behind an ogive's point as inside it. Near a degenerate edge, an
apex or a pole, every edge of a face meets in space, so the face's parameters decide whether a
point of its surface is on the face (`Located::face_place`), not the side of the edge nearest in
space. And the drawing's field bounds a convex meridian's arc only within its angular sector, so
where an arc reaches the axis about a centre off it (an ogive's tip) nothing bounded the wedge
between its radius there and the axis: the arc's tangent at the tip bounds it, a supporting line of
the convex loop that moves no boundary. The sweep's field had read the ogive's phantom carried
through a rod's core.

`rust/examples/solid_sweeps/` holds a case for each motion: `chased_point.sv`, a V-bit with a 60°
point lying across a rod a millimetre deep, screwed 6 mm a turn, the rod losing in helical
coordinates what each radius's slice of the cone spans along the helix (`chased`, worked from the
cone alone, within 1e-6: 4e-7, the fitted sheet's); `engraved_arc.sv`, the bit leaning 25° across a
turn, its point half a millimetre into a curved block, the block losing its 60° of the cone's
shadow turned, `π/6 ∫ (ρ_max² − ρ_min²) dz` (`engraved`, within 1e-6: 7e-8); and `raked_vee.sv`,
the bit leaning 20° along its slide, the walls two planes touching the cone and holding the slide,
`depth² tan(asin(sin 30° / cos 20°))` along the block's 20, exactly. Each STL agrees with the field
(`tests/solid_sweeps_examples.rs`), and `object_builder` holds the page's stepped build of
`chased_point.sv` to the export's. `tests/swept_apex.rs` holds the walk in the kernel alone under a
screw, a turn and a slide, for cones of 30° and 60° and an ogive, each meridian drawn from the apex
and toward it: every node a point of the tool in contact (`n·v` within 1e-13 of `|v|`), its normal
outward, the apex once, the walk reaching the blank either side of it and the sheet creased there
alone; and the point's reading — every point of the cone and the torus its own foot, every point
past the apex off the face, the material behind the point the distance to the apex, and the
drawing's field outside behind an ogive's tip. An engraving bit slid square to its axis stands
along the normal of the planes its slide keeps, so the dispatch asks the planar subtraction class
first and, where that refuses, the closed class, which builds it as before
(`turns_and_slides::an_engraving_bit_slid_square_to_its_axis_grooves_its_shadow`); the walk is
not asked.

### A vertex of a prism (issue #721 G1)

A prism's corner, rim or crease is walked along its fan, a station a normal of the fan and its
root the one point of its ruling where that normal is square to the motion. As the fan's normal
turns the root runs along the ruling, and it can run to an end of it: a vertex of the prism, where
three or more faces meet (two sides and a cap, or four halves of a prism drafted both ways where a
corner meets its crease). Every normal of the cone between those faces' normals is the tool's
there, and the cone is bounded by the fans of the edges meeting there. The normals square to the
motion's velocity at the vertex lie on one great circle, which crosses the cone along one arc: in
at the fan the walk came along, out at another. Every normal of that arc stands at the vertex, so
the vertex is on the boundary all along it and the sweep has a sharp edge along the vertex's path,
as V's has along a corner's point; past it the characteristic goes on along the other fan, from the
station whose root is the vertex.

The walk goes round the vertex so (`Junction::Vertex`, read once in `Junctions::new`): each fan takes
among its stations those where its root reaches either end of its ruling (`Ruled::crossing`, as a
side's take those where it reaches a rim), and where its next ring has no root and its root stands
at a ruling's end, it steps onto the first of the vertex's other fans with a station whose root is
the vertex, the way its roots go on. The vertex is read only where it is convex and every edge of
it is a fan the walk reads: as many fans as faces meet there, three at least. The nodes hold the
vertex once, marked (`Crease::Vertex`, `Characteristic::vertices`), a crease as V's: the sheet's exact
row there, the creased fit, no turn counted across it, no fold read at it, the sheet cut into faces
along the vertex's path. A bar whose corner runs to its end in the blank, a square-ended slotting
bar, and a square thread's bar too short to stand past the rod are each the constant-twist
class's, turned or screwed. The row narrowed, sampled as every row is:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | A corner's, rim's or crease's root runs off its line only at a vertex every edge of which is a fan the walk reads (`VERTEX` where some edge is not: a concave corner, a side no line, a cap of a tool no lone prism). | Only there is the vertex's cone of normals bounded by fans the walk can go on along. | The corner, rim or crease, and a point of the walk in the blank. |

Still refused, each by its own name: under a slide, or a screw along the extrusion, the silhouette
turning at a vertex onto a rim (`SILHOUETTE_OVER_CAP`, G4); a cap's contact line leaving at a vertex
of the profile (`OFF_CAP`); a round side's crease (`OVER_CREASE`); a flat's line running off at a
vertex (`OFF_FLAT`); and the generating class's corner within a cap's band (T3).

`rust/examples/solid_sweeps/` holds a case for each motion: `square_end.sv`, `flat_end.sv`'s bar
with its section turned 30° so a corner stands nearest the axis, turned across the ring sector,
the corner's point of contact running out to the bar's far end and round the vertex onto the end's
rim; and `capped_thread.sv`, `square_thread.sv`'s bar standing only 2.5 either side of its plane,
screwed, the tip's corners carrying the contact out to the bar's ends and round both vertices onto
the ends' rims. `tests/solid_sweeps_examples.rs` holds `square_end.sv` to the bar's shadow read
slice by slice from its half-spaces (`prism_twists::Bar::removed`) and `capped_thread.sv` to the
rod's loss read apart (`closed_class::screwed_partway_away`, each circle's angle the bar covers,
its half-angle at radius `ρ` the lesser of `acos(4 / ρ)` and `asin(2.5 / ρ)`), each within 2e-5 at
0.01 mm, each STL agreeing with the field, the page's stepped build held to the export's; and
`tests/prism_twists.rs` the bar drafted both ways whose corner meets its crease, turned and screwed,
to `Bar::removed` and `Bar::screwed_removed` within 2e-5. The fitted sheets come out a few
millionths low, as every turned or screwed bar's do (F4); the closed class built these exactly
before, and the screwed thread in 25 s. `tests/swept_vertex.rs` holds the walk in the kernel alone,
`flat_end.sv`'s bar with its section turned 30°, 45°, 60° and −30° and the bar drafted both ways,
each turned and screwed: every node a point of the tool in contact (`n·v` within 1e-9 of `|v|`),
its normal outward, the sheet creased at a vertex of the prism and nowhere else, and the walk
reaching the blank either side of one; a bar whose inner side bulges to an arc, its rim on the end
no line, is still refused (`VERTEX` turned, `OVER_CAP` screwed, where its round side's root runs
over the end first).

### A characteristic that closes on itself (issue #684 W)

A tool passed wholly through the blank — a drum pushed edge first through a plate, a drum turned
through a ring with its axis along the turn's — touches it along a curve that closes on itself:
the walk, going round the tool's profile from face to face, comes back to the root it began at
without ever leaving the blank for `MARGIN` rings. The stretch the class sweeps is then the whole
loop (`Characteristic::closed`), and its sweep is a tube whose ends, its first and last columns,
lie past the blank while it has no ends along the characteristic at all. The walk goes back from
the seed first, as before; where it comes round to the seed the loop is closed there, and where
instead the walk ahead comes round onto a root the walk back took (the loop leaving the blank for
fewer rings than the two margins together), the loop is the seed, what ahead took and what back
took up to there. The rows are asked of the loop as of any stretch: S1 and S2 of every root on it
(two roots of a ring on the loop, a drum's side's two lines, lie either side of a flat's line, as
a slot's walls do), S3 of every node, and S4 of its section as a **closed polygon**, its last point
its first, so its first and last segments are neighbours and not a crossing.

The loop's nodes are begun again at a crease (`Characteristic::creases`, #684 O and V), so the
characteristic's first and last node, one point, stand where the sweep has a sharp edge anyway:
its first is the node at the crease, its last the same node again (`reach` is all of them). The
sheet (`brep::sweep::helical`) is laid as any constant twist's, its last row its first's to the bit,
twice the first rows a stretch's (the loop passes the tool out one side and back the other), no
withheld contact on that row, and only its columns' ends must leave the blank. Fitted as any (its
first and last rows each one stretch's end of the creased fit), it is cut into faces at its
creases (and at its middle row besides where it has but the one), every face's edges its
neighbours', the last band closing on the first's (`Fitted::named`'s `closed`,
`brep::build::grid_sheet` closed along `u`, as #684 N's ring is closed along `v`). The split, the
cells and agreement are the class's, the sheet an annulus as a whole turn's is. The rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | A characteristic that closes on itself passes a crease. | Its sheet is closed where its first and last rows meet, which the fit leaves continuous but not smooth; at a crease it is creased there anyway. The loops met on revolutions without a crease turn back on a ring, or meet one in contact all round, each refused at S1 first, but for a torus leaning toward a turn's axis wholly within the blank (#684 X), whose loop joins its rings in contact all round smoothly. | The face the walk began on, and a point of it in the blank. |
| S1 | A characteristic that closes on itself is not carried round a whole turn. | The sheet would close round the turn too, a ring with no edge, which the split does not cut a blank by. | The same. |

The rows are sampled, as every row is. `rust/examples/solid_sweeps/punch.sv` is the case: a drum of
radius 2 and length 8 lying on its side, pushed up through a plate 4 thick from clear below to
clear above. Its side touches along its two lines square to the push and its flat ends, kept in
their planes, along their diameters square to it, so the loop is a rectangle, creased at its four
corners; the plate loses `8 × 4 × 4` exactly (`tests/solid_sweeps_examples.rs`). `tests/
closed_characteristics.rs` holds the drum turned through `turn.sv`'s ring sector, its axis along the
turn's, a tunnel of its section by Pappus, `π/3 (11² − 9²)/2` (8.7e-7), and a bull-nosed drum pushed
through the plate, the slot its shadow with the corners rounded to 0.5, within 2e-6 at 0.001 mm
(the fit over the four rounds, 1.9e-5 at 0.01 mm as the bull-nose mill's slot reads there); each STL
agrees with the field. `tests/brep.rs` cuts a cylinder's net closed along its rows into a tube of
faces that splits a block into its core. The torus slid through the rod's middle
(`turns_and_slides::a_torus_slid_through_the_rods_middle_grooves_its_shadow`), refused before as a
closed characteristic, is refused by
this class where its rings at the tube's top and bottom are in contact all round, the
characteristic branching (S1) — and built by the closed class
(`turns_and_slides::a_torus_slid_through_the_rods_middle_grooves_its_shadow`, its shadow in closed
form, issue #721). Refused (`closed_characteristics::what_a_closed_characteristic_still_refuses`): the
drum turned a whole turn (S1, above); screwed, its flat ends kept in no plane, so both of each
ring's points on its side reach the blank with no flat between them (S2); a bar pushed aslant wholly through, its silhouette turning at a vertex of
the prism to run over a cap (S1, #684 AE's row); and a small bar turned wholly within the sector,
a ruling of its outer rim in contact all along it (S1, #684 AF's row) — a prism turned wholly
within stands farthest from the axis at a vertex, where three faces meet. (Pushed square to its length the bar
keeps its section's plane and is the planar subtraction class's.) The row for a loop with no
crease met its first case in #684 X: a small torus leaning toward the turn's axis wholly within the
sector, its tube circles' outer halves joined smoothly to its two rings in contact all round. `tests/object_builder.rs` builds `punch.sv` at the page's samples.

Read from its B-rep (#721 F1c), a drum stands along its axis, and a push square to the axis or a
turn about a line along it keeps the planes square to it, so the kernel's dispatch asks the planar
subtraction class first: `punch.sv` and the drum turned through the ring sector, partway or whole,
are that class's now, to the same closed forms (the whole turn within 1e-6, its circles fitted).
The closed characteristic above is held where no class reads the tool before it: the bull-nosed
drum, its rounds tori.

### A ring in contact all round (issue #684 X)

Where every point of a ring of a revolved tool is in contact, the characteristic branches there:
the ring is all characteristic, and the boundary may leave the walked branch along it. A ring's
normals all make one angle with the tool's axis and all meet it at one point (or, where they lie
along it, none), so three motions have such rings:

- **a slide along the tool's own axis**, or a screw about it: every ring's normal makes one angle
  with the slide all round it, so a ring touches nowhere or, where its normal lies square to the
  slide, all round. The walk finds no root at all, and the ring of greatest radius sweeps the
  cylinder of that radius;
- **a turn about an axis the tool's own axis meets** at a point P: the ring whose normals all pass
  through P lies on a sphere about P, which the turn keeps, and sweeps a zone of it. Every other
  ring touches at its two points in the plane of the two axes (there the normal lies in that plane
  and the velocity is square to it), so the walked branch is the tool's profile in that plane, and
  it passes through the ring at its highest and lowest points about the turn's axis;
- **a slide square to the tool's axis**, or a turn about an axis parallel to it: the ring whose
  normal lies along the tool's axis, in a plane the motion keeps (the tube's top and bottom of a
  torus slid square to its axis), which sweeps a strip of that plane.

The first two are built; the third is refused at S1, saying the face is in contact all round a
ring (read at the walk's station, or between two by `stationary`).

**A slide along the tool's own axis** (`constant_twist::along_axis`): where every face of the tool
is a revolution about one line along the slide (a screw about that line is read the same, its turn
carrying each ring into itself), the characteristic is the ring of greatest radius R alone, closed
on itself (#684 W's `closed`, a `Round` piece read round it). R is read from each face's points on
the tool at 400 stations along it, the greatest refined between the stations either side
(`roots::brent`), and two rows are asked of the same points:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S2 | The tool's shadow along the slide is its whole disc: the radii of its faces' points, each stretch between two stations on one face covering at least what its ends' do, run from its axis to R with no gap. | The sweep is then every point within R the tool passes, and the rings of lesser radius in contact all round (a cylinder's every ring, a lemon's below its widest) sweep cylinders within it. Where the shadow is a ring (a torus), its least radius's ring sweeps a second wall and leaves the blank's core standing, a second sheet. | The gap's radii, and a point of the tool beside it in the blank. |
| E1 | The tool passes wholly through the blank's heights along the slide: every point of it comes to them after the roll's start and leaves them before its end. | Then each point of the blank within R is passed by the tool's point at its radius and angle, and none beyond R is: the sweep within the blank is the blank within the cylinder, exactly. Clear of the blank at both ends alone, the tool could start beside a part of the blank taller than its travel. | The tool's point at the roll's end. |

The rows are sampled, as every row is. S3 and S4 are asked of the ring as of any loop. The sheet
(`brep::sweep::helical`) is the cylinder itself, not fitted: four faces of the one cylinder of
radius R about the axis (`build::tube`, a prism of the disc's quarter arcs, its caps left off),
from the first column's height to the last, its ends clear of the blank. Nothing is approximated,
so the solid's volume is the closed form to rounding. The native path refuses it by name, as any
closed characteristic. `rust/examples/solid_sweeps/drill.sv` is the case: a drill of radius 2 with
a 118° point pushed down through a plate 4 thick, which loses `π 2² 4` to the last digit
(`tests/solid_sweeps_examples.rs`, within 1e-12). `tests/rings_all_round.rs` holds the drill fed
as it turns about its axis, a screw, to the same hole, and a lemon, whose greatest radius 2 is a
ring within its one arc, read and refined there, to the same (each within 1e-9); each STL agrees
with the field. Refused there: a torus slid along its axis, its shadow a ring (S2), which the
closed class builds (`rings_all_round::a_torus_slid_along_its_axis_bores_an_annulus`), and the drill
beside a post taller than its travel (E1, a conservative refusal: the hole is the cylinder's
there too), which the closed class builds (`rings_all_round::a_drill_beside_a_post_bores_its_hole`,
issue #721). `tests/object_builder.rs` builds `drill.sv` at the page's samples.

**A turn about an axis the tool's own meets** (`constant_twist::rounds`): before the walk, each
revolved face and convex corner is read at 400 stations for a ring whose contact coefficients are
all nought (its amplitude turning right round between two stations, their least sought between
them by `roots::brent`, as `stationary` seeks one) and whose normals meet the tool's axis at a
point P of the turn's. Each is a piece, a `Round` walked half round, from its highest point about
the turn's axis (in the plane of the two axes) to its lowest, through which every other ring's
roots pass. Read about P in a half-plane through the turn's axis, the ring is an arc of the circle
about P, and each branch through either end of it goes on two ways: one leaves the arc's angles
from the axis (rising past its highest end, falling past its lowest), the other runs back within
them. The boundary is the arc and the branches that leave it, where the tool lies on one side of
the sphere through the ring there (within it if the ring's normals point away from P, without if
toward; a convex corner's fan always does, a face read a thousandth of the way along it either
side). So the walk (`step`), coming to the ring along a face or a fan, turns onto it at the end it
is at, runs half round, and steps off its other end onto the branch that leaves the arc there
(`Walker::sides`, read in the coarse pass where each branch first moves off the end, `Round::lean`,
and taken again by the fine; a fan that stands at the ring's end is walked, not stepped across, and
dropped as #684 V's, a crease). The branches the other way, which the ring trims, are walked from
each end to another ring's end, their own end, or `MARGIN` rings past the blank, and the walk does
not begin on them. The rows:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| S1 | A ring in contact all round the walk comes to has the tool on one side of its sphere there. | Where the tool crosses the sphere, the ring's zone lies within what it sweeps, and the branch walked runs on across the ring; the class does not build that (no case has reached it). | The face or corner, and a point of the walk in the blank. |
| S1 | The walk comes onto such a ring along the branch that leaves its zone, and both branches through each end are read. | The branch the other way runs within the zone; coming along it, the walk has strayed from the boundary. | The same. |
| S2 | Every root of a trimmed branch that reaches the blank lies within the zone of a ring that trims it: nearer P than the ring where the tool lies within the sphere, farther where without, its normal facing the zone, and the line from it straight away from P to the zone ends within the zone's angles and crosses no other part of the characteristic's section. | Behind the root is the tool's material, and before it, up to the zone, what the tool sweeps just under the zone, with nothing of the boundary between: the root's sweep lies within the sweep, no part of its boundary. | The root, and its point in the blank. |
| S2 | A ring's two roots both in the blank both lie on the walk with a ring in contact all round (or a flat face's line) between them, or one lies on a trimmed branch; and every root in the blank is on the walk or a trimmed branch. | One sheet, its branches trimmed. Where the turn's axis meets a revolved face's, every ring's two roots lie in the plane of the two axes, so the walk is let run before this is asked. | The second root. |
| S1 | The walk meets no pole: a revolved face reaching the tool's axis square to it (a disc's centre, a dome's top). | There the characteristic runs on across the axis to each ring's other root, which the walk does not cross to; under a turn about an axis the tool's meets every face that reaches the axis is crossed so. A ring of no radius is read as a pole (or an apex), not a ring in contact all round. | The face, and a point of the walk in the blank. |

S3 is not read at a ring's ends, where the characteristic turns along the motion's path: the
zone's edge, which is no fold. The rows are sampled, as every row is. The sheet is the walk's
characteristic carried as any constant twist's (`brep::sweep::helical`), the arc its section's
stretch along the zone; the native path refuses it by name. `rust/examples/solid_sweeps/spoke.sv`
is the case: a pin of radius 0.5 lying along a radius of the turn from 6 to 11, swung across
`turn.sv`'s ring sector; its side's top and bottom lines sweep the slot's roof and floor, and the
ring of its end's rim whose normals pass through the centre the zone of the sphere of radius
`√(11² + 0.5²)` that ends it, the walk running from the top line up the rim's fan (standing at the
line's end) onto the ring, half round, and down the fan onto the bottom line, the branch across the
pin's end trimmed. The block loses `π/6 (57.25 − 1/12)` in closed form, within 1e-5
(`tests/solid_sweeps_examples.rs`: 2.9e-6, alike at 0.001 mm). `tests/rings_all_round.rs` holds the
torus leaning 25° toward the turn's axis (`turns_and_slides`'s, the field gate's first find,
refused at S1 before) to Pappus over its shadow read from its centre circle within 2e-5 (2.3e-6),
its far ring's zone the groove's floor and outer side and its tube circle's inner half trimmed, and
turned a whole turn round the ring (#684 N) to six times that (7.5e-7); each STL agrees with the
field. Refused there: the pin with its end domed, its characteristic over the dome's pole, and the
pin set wholly within the block, its loop through its base's centre (S1, pole); and the upright
torus turned across a taller block, its tube's top ring, along both axes, in contact all round in a
plane the turn keeps (S1, the third motion's); and a small leaning torus wholly within the block,
its loop closing smoothly (S1, #684 W's row) — the pin within the block and the small torus built
since by the contact's road, and the domed pin built by it within the blank's reach (#880 T1c, below).
The torus slid square to its axis through the rod's middle is the third motion's too, and is still
refused here (the closed class builds it). `tests/object_builder.rs` builds `spoke.sv` at the page's
samples.

Still refused, and why: the third motion's ring, kept in a plane the motion keeps, whose strip
would be walked as a flat face's line is (#684 O) but is a curve, not a face; a characteristic
crossing a pole (a whole tool passed wholly through under a turn about a meeting axis always
crosses two, its profile reaching its axis), which would step to the ring's other root across the
axis; a closed loop with no crease (W's `SMOOTH_LOOP`: a torus leaning toward the turn's axis wholly
within the blank, its two zones joining its tube circles' outer halves smoothly, a sheet closing
where it is smooth, whose fit the class does not close); a ring the tool crosses (no case); and a prism's corner whose fan holds the turn's axis, a ruling in contact all along it
(#684 AF's T), which is no ring and is not walked this way.

### A rack (issue #61)

A prism's stations are planes square to its extrusion, a station a distance along it, and its
section is the profile itself (`brep::sweep::cutter`, `Kind::Extruded`): each edge a face, the
walk's left turns its convex fans. The reach samples stations along the prism; the band runs
from the first hit to the last, and may not grow past the prism's own length (`Band::limit`).
Under a motion keeping the profile's plane (a rack's: a slide seen from a turn about the plane's
normal) every station meets the same curve, so the sheet is not traced (issue #70):
`brep::sweep::extruded` builds it from the profile's planar envelope (`generate.rs`, the curve the
drawing's `envelope` is) — each edge cut as a line or arc over the rolls its cut lies on it, each
convex corner as a point between the rolls its sides reach it, read exactly by
`generate::cut_at`, interpolated by Hermite spans halved to 0.1 µm (or the fit's bar) at their
quarter points, and extruded linearly over the prism's length. The rack's tooth space is 28 spans
in 40 ms, and every contact the trace finds lies within 5e-6 mm of it
(`rack_cut::the_racks_sheet_is_its_planar_envelope_extruded`). A prism leaned along the rack's
slide, a helical rack's tooth, meets every plane square to the blank's axis in the base section
slid along the rack's line, whose envelope is the base's turned: its sheet is the transverse
envelope carried up a helix, not traced (#826, `extruded::screwed`; `tests/helical_rack.rs`).
Any other motion is traced.
A sector's flat caps join across its sides (`brep::pattern`, `Kept::Flat`): a plane square to
the axis is kept by the turn, its pcurves turned about the axis's foot, and a ring of it is an
annulus with no seam. A blank reaching its axis is built whole (neighbouring sectors' sides
would meet in it), so `rust/examples/generation/rack_cut_gear.sv` has a bore.
`tests/rack_cut.rs` is the gate: one space's volume against arithmetic (an arc of each circle per
roll, unioned over the roll) to 1e-4, the whole 20-tooth gear patterned from one sector, field
agreement, and the toleranced build. The OCCT oracle (`--kernel occt`) sections revolutions only.

### Drafted prisms (issue #684 G)

A drafted prism's section at ordinate `h` is its profile moved `|h| tan draft` into its material
(`build::drafted`). Where each corner joins two lines or goes on tangent, a point at a fixed
fraction of each edge moves along a line as `h` runs, so each side is the ruled surface between its
edge's sections at the prism's two ends: a plane where the edge is a line, a cone where it is an arc
(`ExtrudedSurface::drafted`, read through the field's `Sections`). A point of it has a normal of its
own, the same along each ruling, so its contact condition is read by the motion in closed form as
an undrafted side's is, and every row is asked of it as of any prism's side: the caps clear of the
blank (T1), M2, E1–E4. A prism running both ways from its profile's plane is two such halves,
folding where the draft parts (below, #684 P). What the class does not read is refused, saying
why (the concave crease at T2, the rest at T1, where the kernel builds no boundary of the tool):

- a prism drafted outward both ways from its profile's plane: its sides meet there in a concave
  crease, which trims the two halves' envelopes against each other;
- an arc meeting a side at an angle, a corner the draft moves along the curve its cone and the
  side meet in (`Sections::linear`; `build::drafted` builds it, #962, but a section between is no
  blend of the ends, `build::corners_move_straight`);
- a side that is no line, arc or circle, or one the draft takes to nothing within the prism.

The cutter sections a drafted prism at a station as the blend of its half's two end sections
(`brep::sweep::cutter`, `Half::ends`, each walked step for step as the profile is), and walks
it by the profile's lengths, not its own: a walk length then names the same fraction of each edge
at every station, a ruling of each side, as it does along an undrafted prism whose section is the
same at every station. The sheet's rows are walk lengths read across the stations, and walked by
its own lengths a section that shrinks with depth moves where its contacts leave the roll's window,
so a station outside the blank ended the chart inside it. The sheet is traced: a drafted side's
normal leans out of the profile's plane, so a motion keeping that plane does not reduce it to the
profile's planar envelope extruded (`Cutter::prism_profile` is the undrafted prism's only).

A drafted tooth under a rack's motion keeps its plane, so before this the planar subtraction class
read it (below), as it still reads whatever the generating rows refuse; it is now built by its
sheet. `rust/examples/solid_sweeps/helical.sv` is a case no planar class reads: the rack's tooth
leaned 15° across the blank, as a helical rack's teeth are, and drafted 2°. `tests/drafted_tools.rs`
and `tests/solid_sweeps_examples.rs` are the gate: the drafted rack's narrowing space and the
helical one, each held within 2e-4 to arithmetic made apart from the core — each section of the
blank square to its axis cut by the tooth's section there, a quadrilateral read from the tooth's
four drafted planes, swept by `rack_cut`'s arc-per-roll arithmetic and summed across the blank by
Gauss–Legendre — 72.065 mm³ and 71.836 mm³ (undrafted 80.68 and 83.26), each exact solid within
7e-5 of it and its STL agreeing with the field; a drafted slot's sides lying on the tool's field
with its normal, its lines' planes and its arcs' cones; and both T1 refusals above, on the helical
tooth, where no planar class takes the sweep instead.

### A drafted prism running both ways from its plane (issue #684 P)

A prism drafted from a parting plane it runs both ways from, as a tool forged or cast from a
parting line is, is thickest at the plane: its section there is the profile, and each side's
section moves `|h| tan draft` into the material either side. So each side is two halves, each the
ruled surface between the profile and its own end's section, and they meet at the plane in a crease
across the side. Drafted inward the crease is convex, and every normal between the two halves' is
the tool's there: a fan, as a convex corner's is, but running along the parting section rather than
along a profile corner. A point of the crease is on the boundary wherever one of those normals is
square to its velocity, so the fan carries the contact from the one half's envelope, along the
crease point's path, to the other's (`ExtrudedSurface::drafted` reads the halves,
`SweepContacts::creases` pairs them). The halves are asked every row as sides are; a half's end at
the plane is no cap's rim (T1). The crease is asked as a cap's rim is (#684 F): where a half's
contact in the blank meets it, the half's envelope stepped onto the crease and the fan stepped off
it must run the same way, or E3 refuses the fold; each fan normal touches the blank once (E2); and
the fans' contacts join E4's. Under a motion keeping the profile's plane every normal of the fan is
in contact at the instant both halves are, so the fan carries the contact nowhere, and the halves'
envelopes meet in a ridge. Drafted outward, the crease is concave and trims the halves' envelopes
against each other, which T2 refuses (#721 F1b).

The cutter's stations run along the extrusion and cross the crease's fan between the halves
(`brep::sweep::cutter`, `Drafted`): a station below the plane is its ordinate, the fan's turning is
laid as a millimetre of stations a radian (`CREASE_SCALE`), and a station above the plane is its
ordinate that much further on, its section the blend of that half's two end sections. A fan's
stations are the profile at the plane, each point's normal turned from the lower half's to the
upper's. A draft's crease turns a few degrees, and its fan carries a contact only a little further
along its point's path (a fraction of a degree of the roll on the case below), so its stretch of the
sheet is about as long in space as in stations; laid at 20 mm a radian, it left columns standing on
one curve, a fold of the fitted sheet.

`rust/examples/solid_sweeps/parted.sv` is the case: `helical.sv`'s tooth, leaned 15° across the
blank, drafted 2° both ways from a plane through the blank's middle. `tests/solid_sweeps_examples.rs`
and `tests/drafted_tools.rs` are the gate: its space, 79.70 mm³ (the tooth drafted one way from the
front cuts 71.84, the undrafted 83.26), and the unleaned rack tooth's drafted the same way, 77.40 mm³
(undrafted 80.68), each within 2e-4 of arithmetic made apart from the core — each section of the
blank square to its axis is what of a square the tooth's eight half-planes keep, each side's
material below the plane and above it, swept by `rack_cut`'s arithmetic, over pieces of the blank
split where the crease passes a corner of the profile — each STL agreeing with the field, and built
in the page (`tests/object_builder.rs`). Drafted outward, the tooth is refused at T2, at its
concave crease.

### A prism's cap in the blank (issue #684 F)

A prism standing alone as the tool — the swept solid the prism itself, or the prism placed (`p
at(under: m) τ`, `p in f`, #684 AC), undrafted, its profile one loop of lines and arcs
(`admission::Lone`) — may pass a cap through the blank. The cap is a plane, and a
plane's contact at each instant is a line on it; where a side meets it, the rim carries every
normal between the two, a fan as a revolution's convex corner does. So the caps are faces of the
tool (`ToolSurface::Cap`, read over the box the profile lies in), asked E1 and M2–E4 with the
sides where one reaches the blank, and the rims are read too: at each rim point where a face's
contact in the blank meets the rim, the face's envelope stepped onto the rim and the fan stepped
off it must run the same way (E3; where they do not, the fan sweeps back over the face's envelope,
as a flat end swung on an arm does, its corners digging past it), each fan normal touches the blank
once (E2), and the fans' contacts join E4's.
Stations along the extrusion end at the cap, so the prism is sectioned across instead
(`brep::sweep::cutter`, `Kind::Across`): a station is a distance along a direction in the
profile's plane, its section the profile's chord there carried along the extrusion — the low cap's
chord, a ruling of the side at the chord's far end, the high cap's chord and the near end's ruling,
its four corners the caps' rims, convex, each a quarter turn of fan. The walk runs from a side over
a rim and across a cap as a revolution's meridian runs from a flank over its tip. A section's side
leaps from one face's normal to the next's where it crosses a corner of the profile, and the
section closes to a ruling at the profile's ends along the direction, so one more row asks for a
band clear of both:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| T3 | Of 36 directions across the profile, the best sections the band the contacts in the blank reach (their tool points, sampled) clear of the profile's corners and its ends by a quarter of the band's width and two of the reach's 96 stations either side. | A corner in the band is a crease the one fitted sheet does not build (a vertex of the prism, its path a sharp edge of the sweep); a section closing at an end has no chord. The margin is what the sheet's widening asks. | The band, the corner or end it comes nearest, and a contact at that end of the band. |

The rows are sampled, as every row is. The sheet (`sheet::capped_sheet`) is traced at the
admitted direction's sections and is the generating class's from there on: the rims' fans are
walked a millimetre a radian (`RIM_SCALE`), so the rows step through a rim, from a cap's contact
time to a side's, a radian of the motion at a time and `charted` keeps them; and each chord is
walked as long as the band's middle one, so the stations of a tapering profile start each piece at
the same walk length and the rows lie on the same pieces in every column. Only the core's kernel
builds it; the native path refuses it by name.

`rust/examples/solid_sweeps/bar_end.sv` is the case: a bar pointing at a disc's centre, rolled
as a rack's tooth on a circle of 16 mm, its flat end 18 mm from the centre. Seen from the disc the
end keeps that distance, so its envelope is the floor of the space (the 18 mm cylinder) and its
rims carry the walls; its sides face along the slide and touch nothing (M2's nonzero constant).
Its profile tapers through the disc, so the space is no prism of one section. Sectioned across the
disc's height (T3's choice: the profile's corners are all above or below the disc), it is built
within 1e-6 of the part's volume at 0.01 mm, and of the space within 2e-6 at 0.002 mm, against
each height's space read by `rack_cut`'s arithmetic apart from the core and integrated over the
height, its STL agreeing with the field (`tests/solid_sweeps_examples.rs`, `tests/prism_caps.rs`,
with the page's stepped build in `tests/object_builder.rs`). The same bar swung on an arm is
refused at E3, a corner on its profile's side within the disc at T3, and the bar within a `common`
at T1.

A placed prism (#684 AC) is read through its placements: its sides and caps are the prism's,
carried by the placements' pose (`SweepContacts::read`), and its cutter is the prism's with its
profile moved by them (`Cutter::prism` follows a recipe's `placed` nodes down to its prism), so the
sections across, T3's spread and the sheet are read where the placed prism stands.
`rust/examples/solid_sweeps/next_tooth.sv` is the case: `bar_end.sv`'s bar placed a quarter turn
of the roll along the rack, as a rack's further teeth are, and rolled a quarter turn earlier. It
cuts the bar's space turned a quarter turn round the disc, built within 1e-6 of the same volume,
its STL agreeing with the field, which reads the placed tool apart from its sections
(`tests/solid_sweeps_examples.rs`, with the page's stepped build in `tests/object_builder.rs`).

Still refused: a corner of the profile within the band, a vertex of the prism whose path crosses
the blank (T3); and a cap of a tool whose B-rep is no one undrafted prism of one loop — an end a
`common` cuts aslant, a drafted prism, a profile with holes (T1). A prism a Boolean leaves whole is
one, read from its B-rep (#721 F1b). A cap under a screw, a turn or a slide is the constant twist's, which walks it (above,
#684 AE).

### Pocketed prisms under a planar motion: the planar generating class

A Wankel rotor is the other half of envelope theory (#65): not the union of a tool over a motion
but the largest body inside a moving pocket at every pose, an intersection over the motion. By De
Morgan it is its blank less the pocket's *wall* swept over the motion, which is a cut, so the body
rule says it already (`swept cut rotor`, `rust/examples/wankel/`). Over a whole period the cut
leaves the blank within the pocket's **inner envelope** (`envelope::planar`), carried along the
prisms. A sweep whose tool is a prism cut by a pocket (a housing; a prism alone is a rack, asked
the rows above) is asked these rows (`solid::planar_class`) in place of T1–E4:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| P1 | The motion turns the pocket's plane in itself about axes square to it, the same face up. | Then every pose is a rigid motion of the plane and the sweep is planar. | The motion. |
| P2 | The tool is a stock cut by one pocket, both prisms standing on the pocket's plane and spanning the blank's height along its normal (the blank boxed by its own B-rep); the pocket's profile is one closed curve. | The section is the same at every height through the blank, so the body is a prism of it. | The solid that is not. |
| P3 | The roll is a whole period: the last pose is the first. | A closed envelope with no limit poses to cap. | The roll. |
| P4 | The pocket's inner envelope is one regular loop: every kept contact found and linked, its pieces meeting at corners, with no fold or crossing. | The rotor's flanks are its pieces, its apexes their corners. | The point where it fails. |
| P5 | The stock's outer wall never reaches the blank: every point of the blank's mid-height section, on a grid, lies within the stock at every pose of a grid of the roll. | Then the pocket alone decides what is kept. | The point the wall reaches. |

The envelope is read by sampling the pocket's profile — its curve as the tool's B-rep carries it
(#721 F1d, `pocket::Pocket::read`), the Wankel's bore the apex's own planar envelope
(`envelope(apex, under: rotor_turn, …)`) carried there exactly as its path under the turns
(`brep::trochoid::Trochoid`): at each sample every root in the roll of the
contact condition `∂X/∂s × ∂X/∂θ = 0` (brackets on a grid of the roll, then regula falsi), each
image kept where it lies inside the curve at every pose (the curve's signed distance read on a grid
and bounded between by the image's speed, to a thousandth of a radian), images touched at three
samples or more corners, the rest linked by continuity and marched onto their corners. The body
(`brep::sweep::planar`) is the blank kept in common with the envelope's prism, a cubic B-spline a
piece fitted within `FIT_MM` through contacts solved exactly; nothing is traced, split or judged
cell by cell. The accuracy meter reads it as the envelope's region times the blank's slab
(`accuracy::Planar`). Below the limiting K = R/e = 3 the bore crosses itself and the pocket is no
face, refused before any row is read.

### Prisms cut under a planar motion: the planar subtraction class

A conjugate wheel (#590) is what a tool would cut if it were a gear shaper: `space := solid({ p
| p inside(under: handle_turn, seen_from: wheel_turn, over t in (0deg, 540deg)) star })`, `space
cut wheel`. Its tool is always in mesh (E1), its arms' straight sides touch twice in a passage (E2),
and a stepped handle is no single revolution or prism (T1). Each of those rows exists so
that no sheet needs trimming; under a motion that keeps the tool's plane the trimming is cheap and
exact in the plane. Within a slab of the blank that no face of the tool square to the plane's
normal crosses, the section is the same at every height (or, drafted, moves as its draft does), and
so is what the sweep removes: `R = ∪ₜ poseₜ(section)`, the slab's cut the blank less `R`'s prism.
The class reads the tool from its B-rep (`brep::swept::subtraction`, #721 F1c), however it was
drawn — prisms joined, cut or drafted, a disc or an end mill turned — and the kernel's dispatch
asks it outright under a constant twist, before the constant twist's rows, and in place of the
generating rows where they refuse (`brep::swept::dispatch`):

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| P1 | The motion turns the tools' plane in itself about axes square to it, the same face up. | Every pose is a rigid motion of the plane. | The motion. |
| Q1 | The tool stands along that plane's normal: every face of its B-rep a plane square to it (a cap), a plane or a cylinder along it, or a plane or a cone about a line along it leaning to it, the sides across any one height leaning alike (by one draft, or none). Its section at a height is the face the B-rep cut there leaves on the plane, lines and arcs; a drafted slab is read at stations through it (#607). | Each piece's contact is exact. | The face that stands along no normal the motion keeps, or leans unlike its neighbours, with a point of it. |
| Q2 | The blank is split into slabs at every height within it where the tool has a cap, ends, or starts or stops leaning; a drafted slab's region keeps its shape through the slab. | Within a slab the section is one (drafted, one shape lofted); a stepped tool's bands split the blank themselves. | The blank whose extent is unknown; the height where a drafted slab's region changes, to step the tool at. |
| Q3 | The roll is a whole period of the motion (the tool stands where it began, its own symmetry counted), or the tool is clear of the blank at both ends. | A whole period closes `R` and leaves no caps (#585). | The roll, the pose in the blank and the period to roll. |
| Q4 | The kept boundary is regular: its pieces meet at corners or leave the blank's shadow, with no fold and no crossing. | What the region keeps must be loops the builder can fit. | The end that meets nothing, the fold or the crossing. |

`R`'s boundary (`envelope::swept_region`) is read from every candidate a piece of the section can
make — a line's contact (the foot of the perpendicular from the instant centre), each side of an
arc's, a corner's path while the line from the instant centre lies in its fan of normals, and, over
a roll that is no period, every edge held at each end pose — each point valid only on the section's
boundary at its own pose and **kept only where it lies outside the section at every pose**: the
meaning of the cut, which drops a second contact, an envelope's other branch and every trim at a
concave corner where members meet. Kept stretches are linked with `R` on their left through
crossings (solved exactly), junctions at one roll, end poses and the sides of a box about the
blank's shadow, so only loops meeting the blank are built. Where several stretches meet at one
point — at an end pose's corner, the held edge, the corner's path and a hair of the next edge
that the keeping test's tolerance keeps — the boundary of the union takes the rightmost turn, and a
hair joined at neither end is dropped as bounding nothing (#613: a box reaching past the rack
tooth's tip, as a placement turned 30° makes it, meets one). Each slab is the blank less its loops'
prism (`brep::sweep::subtraction`, one Boolean a placement); a drafted slab is lofted through
stations, each stretch a B-spline surface. Nothing is traced, split or judged cell by cell, and
field agreement gates the export as for every sweep. The #585 star wheel is 24 candidates and 33
kept stretches, read in half a second; its volume agrees with arithmetic made apart from the core
to 1e-4, with the field's at every probe 0.02 mm off the surface, and lies below the long form's
(#589) by its scallop; drafted 8° it is lofted through nine stations and exports in seconds
(`tests/planar_subtraction.rs`). A drafted slab's stations are read within a box grown until they
are alike, since a change only where the box's sides cut the region is none of the blank's; the
radiator valve's measured handle is one (#612).

### A union tool: every class, member by member (issue #684 C)

A sweep distributes over union: under one motion over one roll, `sweep(A ∪ B) = sweep(A) ∪
sweep(B)`, so `blank − sweep(A ∪ B)` is `blank − sweep(A) − sweep(B)`. A body cutting the sweep
of a union is admitted and built from a copy of the drawing with that cut written as one cut a
member (`solid::distributed::lowered`): each member's sweep under the union's motion, over the
union's roll (a whole roll is the union's, found once), placed wherever the union's sweep
is, and its faces named by their routes in the union (`removal.tool.ring`). Each member's sweep
is then whatever it is alone, and is asked that class's rows: a ball's under any motion is its tube
(`canal`), a revolution's under a screw, a turn or a slide the constant twist's, under a relative
rotation the generating class's. No row is added. What the union's crease would fail as one tool
— a concave corner where the members meet, carried through the blank (T2), or two sheets
crossing (E4) — is no corner and no crossing of either member's sweep, and the body's split and
its cells, judged by the field of the union's sweep, trim one sheet by the other as they trim
any two placements'. A member refused is refused by its own row, saying so: `` `groove` is
outside the constant-twist class (S1: …): its tool's member `bead2`: … ``.

A union is its members where it is the whole tool, a union within a union, or a placement of
one, each member placed as it is — but one solid under a constant twist is swept whole, as its
set (#721 F1d, `distributed::whole`): its B-rep's faces joined into one solid, read by the kernel,
the walk ending its characteristic at the concave corners where the members meet and trimming the
sheets that meet there. A union of separate solids (two balls on one arm) and one under a turn
seen from a turn (whose class refuses a concave corner carried through the blank, T2) are still
their members' sweeps. Still refused by these classes: a union within an intersection
or a cut (`(A ∪ B) ∩ C`, which is not distributed) is read whole by its B-rep, the constant twist
crossing its concave crease where both faces' points meet it (#721 F1d,
`union_tools::a_union_within_an_intersection_is_the_constant_twists`), and the closed class reads
one by its B-rep where no other class takes it;
a member the closed class takes beside one another class takes, each member its own sweep, built
by the other's road and then cut on one arrangement (where its union is distributed: the grown bead
that one class refuses alone is now swept whole with its twin,
`union_tools::a_member_its_class_refuses_alone_is_built_whole`); and a body that cuts a ball's tube beside a
sweep of another class, which the static remainder does not read as either form, written as a
union or as two cuts. A union of prisms under a motion keeping their plane is not distributed:
the planar subtraction class reads its swept region whole (below). Only the core's kernel builds
a distributed cut; the native path refuses it by name. `tests/union_tools.rs` is the gate: two
overlapping tori on one axis slid up a rod (`rust/examples/solid_sweeps/union.sv`), the groove
what of the rod's disc either tube's shadow covers, computed in rows across the rod apart from
the core and held to the exact solid (2e-8 off a chord-by-chord integral), whose STL agrees with
the field, swept whole; that union placed half a turn round the rod and turned about its own
axis; the two cuts written one after another, the same solid as the union's whole sweep to 2e-7; two balls swung on one arm, two tubes
(Pappus); two tori rolled through the post, each admitted to the generating class and built as
the long form builds them; and a member refused by its own row, and a union within an
intersection, read from its B-rep whole and refused by the generating rows, then built by the
closed class.

### A ball along any path: the canal class (issue #684 D)

A ball looks the same however it is turned, so its sweep depends on its centre's path alone:
everything it passes through is the points within its radius of that path, the tube about it,
with the ball where the path starts and where it ends. No contact is solved and no clearance is
asked (its end poses are the construction's own), so the tube may stop inside what it cuts and a
sweep may stand alone; it is built for any motion (`solid::canal`), and the body it cuts is
static material, so no other class is asked.

- **In closed form** where the motion is one turn, screw or slide (`Family::twist`): the disc
  square to the path revolved (a torus's stretch), carried along the helix (a screw's `Blend`) or
  along the line (a cylinder, built exactly; a slide's ends in the blank were refused at E1).
- **Fitted** under any other motion — a roll, a frame along a path (#398 C), one the drawing
  moves, a joint driven by a law: the centre's path read off the motion, its disc the one round
  wall of a face family (`brep::family`) whose stations are the path's points and the frame square
  to it, carried from the start by double reflection, its seam turned off the path's own normal
  as a turn's is; between the stations, degree-five polynomials held within a part in 10¹⁰ of the
  disc's diameter of the disc read between their nodes. Where the numbers lie on a cylinder or a
  torus (a frame along an arc carries the centre round its circle), the wall lies on it.

Each is held to the sweep's own field before it stands (the canal's gate). Two rows refuse the
tube that would meet itself, read along a path no closed form carries at points an eighth of the
radius apart along it (at least 1024, at most 32768), so **sampled**, and said so:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| B1 | The centre's path never stops and turns nowhere tighter than the ball's radius. | Tighter, the discs square to the path cross inside the turn and the tube folds; where the centre stops, its path has no tangent and no disc. | The roll and the radius, and the point of the path. |
| B2 | The centre's path comes back within the ball's diameter of itself nowhere it has run half a turn of a circle of the radius from (read with the points' spacing to spare). | Two discs that far apart along a path that turns no tighter than the radius meet only where the path comes back: the tube crosses itself. | The two rolls and their distance, and the point between them. |

Under a turn or a screw the tube is refused where its centre stands within the radius of the axis
or a helix of more than a turn climbs no more than the diameter a turn; there, as before, the
constant-twist class is asked instead. The native path refuses a ball's tube by name.
`tests/ball_paths.rs` and `tests/solid_sweeps_examples.rs` are the gate: a ball slid with its ends
in a block (half a capsule, its faces a cylinder and two balls), along a spline in space (its
torsion), rolled along a trochoid (once refused at M2, a pole in contact at every time), along an
arc (a torus), and riding a frame along a spline in a block's top face
(`rust/examples/solid_sweeps/path.sv`), each volume π r² L + 4/3 π r³ with L integrated apart from
the core and held to 1e-9, the body's STL agreeing with the field; and B1 and B2, each refused by
name with a point of the path.

### A polyhedral tool on one arrangement: the closed class (issue #721)

A sweep every class above refuses, of a tool whose faces are all planes and whose edges are all
lines, under one slide, turn or screw — or, under a slide, of a tool whose faces are planes,
cylinders, cones and balls and whose edges are lines and circles, or under a turn one whose round
faces stand about axes along the turn's or are balls — is built by the kernel's one pipeline
(`docs/swept-solid-design.md`; `brep::swept::closed::cut_from`, on #735's arrangement): the blank
split at once by every face the sweep's boundary can lie on — each face of the tool at the end
poses, each edge swept, each face's contact line swept (under a slide, a cylinder's or a cone's
rulings square to it swept into their tangent planes, a ball's great circle square to it into a
cylinder, and each circle edge into an oblique cylinder) — and each cell kept where the kernel's
membership reads it no member of the sweep. Nothing about the contacts is sampled or walked, so
the classes' refusals — a tool that stops inside the blank (X1), a silhouette turning at a
vertex, a ruling in contact all along it, a self-meeting sweep (X5), a concave edge's sheets
crossing (X3) — are no question here: the arrangement and the classification resolve them. It is
asked only where the others refuse (`solid::closed_class`, after the class the sweep was first
asked), and its rows read the tool's B-rep and the motion's structure, not its contacts
(`brep::swept::closed::reads`):

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| C1 | Every face of the tool is a plane and every edge a line; under a slide, every face a plane, a cylinder, a cone, a ball or a torus (its axis along the slide or square to it) and every edge a line or a circle; under a turn, every round face a cylinder, a cone or a torus about an axis along the turn's, or a ball clear of its axis, and every circle square to it; under a screw, every round face a cylinder or a cone about an axis along the screw's, and every circle square to it, or the tool's round faces balls alone (beside planes). | The candidates are the planes, cylinders, cones and hyperboloids such a tool's faces and edges sweep, the helicoidal sheets of its level edges under a screw and the solids its level circles' discs sweep there, a ball's pipe there, a cone's contact rulings' patches there, and under a slide a round face's tangent planes along its contact rulings, a ball's cylinder and its circles' oblique cylinders; any other curved face sweeps a curved envelope, the design's later step. | A point of the curved face or edge. |
| C2 | The motion is one slide, turn or screw, and under a screw every face and edge of the tool runs along its axis or square to it. | A leaning edge or face under a screw sweeps a screw surface no closed solid or sheet holds yet; any other motion is K2's. | A point of the leaning edge or face. |
| C3 | Every cell the candidates split the blank into is read in or out of the sweep at a point clear of its boundary. | Membership is read on the tool's mesh: a point within its sag of the swept boundary is unsettled, not guessed. | The cell's deepest point. |

C1 and C2 are asked at admission; C3 while the body is built (`brep::sweep::closed`), the sweep
cut at each placement on one arrangement. Where C1 or C2 refuses, the refusal is the first class's,
unchanged. A body whose sweeps fall to the closed class and to another is built by the other's
road first and each closed sweep then cut from what it leaves on one arrangement
(`closed_class::a_closed_sweep_is_cut_from_what_another_classs_sweep_leaves`; a union's members
alike, each its own sweep). The native path refuses the class by name: only the core's kernel
builds it. `tests/closed_class.rs` and `tests/solid_sweeps_examples.rs` are the gate, each held to
a volume made apart from the build and its STL to the field: a bar pushed aslant wholly through a
plate (its shadow along the push) and partway into it (`plunge.sv`, each section's swept hexagon
clipped to the plate), `punch.sv`'s drum pushed aslant wholly through the plate (its shadow,
`32 + 4πk` across, through the plate's 4) and partway into it (`stopped_punch.sv`, each section's
swept hexagon clipped to the plate), a bar turned partway into a ring sector (`stopped_turn.sv`, each circle's
covered angle) and wholly through it leaning to the axis (its solid of revolution's sixth, slow
tier), and `square_thread.sv`'s bar screwed only halfway up its rod (`stopped_screw.sv`, each
circle's angle over the rolls reaching its height, slow tier); each a sweep another class refuses.
The constant-twist class's prism refusals it covers are its admitted cases now
(`tests/prism_twists.rs`): a side along a slide (the cube's top 0.2 taken, in closed form), a cap
in the blank under a slide (each section's reach along the bar, integrated exactly), a corner
meeting its crease turned (the bar's half-spaces' slices) and a corner reaching a cap under a screw
(slow tier), each to 1e-9, as the closed characteristics' prism slid aslant wholly through and
prism turned wholly within are (`tests/closed_class.rs`), and a corner holding the turn's axis
and a cap of a tool that is no lone prism, each turned (`prism_twists::a_corner_holding_the_turns_axis_is_the_closed_classs`,
in closed form, and `a_cap_of_a_tool_no_lone_prism_turned_is_the_closed_classs`, the bar's
half-spaces' slices), each to 1e-9: refused while built until a face at an end pose touching its
own contact cone along a generator, the cone narrowing along its axis, was met in that line.
Under a slide its curved cases are the constant-twist class's curved refusals there: a hollow
mill's ring bottom, an engraving bit's apex, a drill beside a post it does not pass wholly through
the heights of, and a lens stopping in a post at both ends
(`admission::a_slide_that_ends_in_the_blank_is_the_closed_classs`, the post's disc clipped to the
lens's sections slid, each to 1e-9).

### A whole turn of any tool, by its shadow (issue #880 Q1)

Under a turn every point moves round a circle about the axis, and over a whole turn the sweep holds
each such circle whole or not at all: the sweep is the solid of revolution of the tool's **shadow**,
the set of `(ρ, z)` in a half-plane through the axis whose circle meets the tool. The kernel's
closed sweep builds a whole turn there first (`brep::swept::shadow::turned`, asked by
`swept::closed::closed` before its arrangement whenever the roll covers a whole turn), with no
surface met in space and no blank:

1. **Candidates**, each the exact image in the half-plane of something on the tool: a face's
   contact under the turn (a plane's, a line, so a hyperbola's arc; a cylinder's or a cone's about
   an axis along the turn's, in a plane with it, or leaning to it, `turned::Contact`; a ball's great
   circle through the axis, mirrored where it reaches across), a face the turn keeps in itself (a
   plane square to the axis, a cylinder, a cone, a ball or a torus about it) its own meridian, a
   sharp edge's image (a line's hyperbola, a circle's ring meridian `turned::Rim`, a curve lying
   level its stretch of height between its nearest and farthest points), and the axis. A face's
   contact is read over the face alone, its ends placed on the edges it crosses.
2. **Arranged**: each split where another crosses it and where another's end stands on it (a
   contact running into the sharp edge it ends on is tangent to that edge's image there, given by
   construction).
3. **Kept by membership**: a piece bounds the shadow where the sweep's membership a hair to each
   side differs, the hair under a third of the way to the nearest other candidate, read on the tool
   meshed finer where the sag leaves it unsettled.
4. **Linked and revolved**: loops with the shadow on their left, each region and its holes turned
   once (`build::revolve`) with the candidates' exact curves as its meridians; the result judged by
   membership before it is returned (`closed::judge`).

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| W1 | Every face is a plane, a cylinder or a cone (about any axis), a ball, or a torus about the turn's axis; every edge a line, a circle, or a curve lying level. | Their contacts and images have closed forms in the half-plane; a torus leaning to the axis, or a free-form face, has a contact read only numerically, T1's. | A point of the face or edge. |
| W2 | A leaning round face's contact is a curve over the face: two roots apart on every ring, clear of the axis. | Where the roots meet, or the contact reaches the axis, the curve branches or folds, which the candidates do not hold yet. | A point of the contact. |
| W3 | Every piece's sides settle, and the kept pieces close into loops. | Membership is read on the tool's mesh, refined twice where it is unsettled; a boundary that does not close is not guessed. | The point, or the vertex where it does not close. |
| W4 | The solid revolved agrees with membership at the judge's points. | Never built wrong (#777). | The point and how it was placed. |

Where W1–W3 refuse, the closed class's arrangement is asked as before; W4's refusal, and a budget
run out, are the build's. A convex polyhedral tool keeps its closed form (its slices' radial spans,
`turned_whole`), asked before this road: no mesh and no membership, about fifty times faster. Every
other whole turn the arrangement built before builds this way, held to the same gates
(`swept_turned::a_leaning_drum_turned_closes_into_its_sweep`, the frustum, the rounded key and the
ball on its stem, each to 1e-9 or finer), and so does brep-bench's
`swept/v-wheel-turned-once-round-rod`, which the arrangement refused: a V wheel leaning 20° across
the turn, its flanks' and bore's contacts and three sharp circles in the half-plane, 11 faces in a
tenth of a second, held to the volume of its shadow worked apart from the build (each height's radii
whose circle meets the wheel's analytic margin, adaptive Simpson) to 1e-6, to membership, to a
closed STEP file, and the rod it grooves to the same integral within the rod
(`swept_shadow::a_leaning_v_wheel_turned_whole_is_its_shadow_revolved`).

### A prism under a motion that keeps a plane, swept closed (issue #880 Q2)

The kernel's closed sweep (`brep::swept::closed::closed`), which reads no blank, takes a prism under
a motion that keeps the plane square to it — a rack rolled on a blank, a plus in mesh with a wheel,
a square carried on a planet — by the planar subtraction class's reading of its section, over the
whole roll: the region the section sweeps in the plane, carried through each slab between the
tool's caps (`brep::swept::planar_solid`). It is asked where the motion is no constant twist nor a
path of pieces, before K2's road, which reads only convex solids of revolution:

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| R1 | Every pose turns one plane in itself, the same face up, and the tool stands along its normal: every face a cap square to it or a side along it, no side leaning. | Each point of the tool moves within its own height, so the sweep is a region in the plane carried through each slab. | Not refused: the sweep goes on to K2's road. |
| R2 | The region's loops close, fold nowhere and cross nowhere, within a box holding every pose of the section, and no loop runs along the box. | What the region keeps must be loops that bound it, all of them the region's. | The fold (`Folded`), or what was seen and where (`Failed`). |

The solid is judged by membership before it is returned, as every closed build is. The gate is
`tests/swept_planar_solid.rs`: brep-bench's `square-on-a-planet-carrier`, `plus-cut-wheel` and
`rack-cut-tooth-space`, each to 1e-6 of a measure made apart from the build, and the square's
surface besides to 1e-7 of its region's area and boundary read ray by ray from the axis (#880 E4:
282.19271199, met to 2e-8, where cadrs's is 0.0705 larger with the same volume). A box along a spline
frame (`path.sv`'s) is asked it and refused at R2 (`Folded`): its long sides' contacts stand at their
corners at every instant, which the region does not yet read (the fold cut, #880 T1). No drawing
asks it yet: a drawing's sweep is cut from its blank (`closed::cut_from`), and a motion keeping a
plane is the planar classes' there; the drawing reaches it when its cut is the sweep and then the
ordinary Boolean (#880 T6).

### The contact's road: a slide, a turn or a screw over part of its orbit (issue #880 Q1b)

Under a slide, a turn or a screw every point of the tool moves the same way relative to the tool at
every instant, so the points in contact (`n · v = 0`) form a set fixed on the tool, and the swept
boundary lies in that set carried over the roll and the tool at its two ends. Where the closed
class reads no candidate for a face or an edge (`Unbuilt::Curved`), its build asks this road
(`brep::swept::closed::closed`, `swept::contacts`, `swept::trim`; docs/swept-solid-design.md §13),
which reads the whole tool and no blank:

1. **The contact on every face, a graph**: each face's zero set of `n · v` traced on a grid in its
   parameters and polished onto it (closed forms where a ring or ruling gives them), with its
   double points, its poles where it reaches the axis, its ends on the face's edges, and each sharp
   edge's stretch where its two faces meet the motion oppositely (the edge's fan).
2. **Cut into pieces that sweep one sheet each**: where a piece's meridian image folds back under a
   turn or crosses the axis (a pole, its sheets closing there); at its double points; where the path
   of its points passes from dipping inside the tool to rising off it (its burial, which also leaves
   out a part that sweeps only the inside); and in stretches short enough to carry.
3. **Carried exactly over the roll**: each piece fitted through points of the contact and carried
   by the motion (`contacts::carried`): under a turn onto the surface of revolution of its meridian
   (a plane, a cylinder, a cone, a ball or a torus where the meridian is a line or a circle), else a
   sheet whose every point is a contact point carried (`Blend`), inverted exactly at its own points.
4. **Every meeting given**: two neighbouring stretches their shared rail; every two sheets the paths
   they share, found in the motion's invariants; each sheet its meeting with the tool posed at each
   end of the roll, read in the sheet's own parameters (`pose_meeting`).
5. **Trimmed by membership** (`trim::trim`, #880 E1's method): the candidates zoned by the sweep's
   depth, only near zones met, each piece kept where membership a hair to either side differs, and
   the solid judged before it is returned; then cut from the blank by the ordinary Boolean.

A sheet that folds goes the road too (#880 T1): what the closed class reads as `Folded` under a
constant twist — a ring slid leaning past its fold, a ball screwed round a helix tighter than its
radius — the road builds, its trim keeping of the folded sheet what bounds the sweep, at the
kernel's tolerance within 1e-9 of the volume made apart
(`swept_contacts::the_fold_cases_hold_at_the_kernels_tolerance`). Its stretches are cut clear of
the folds, never on a cusp, where a stretch's end would run along the fold's path and the sheet's
rates together (#880 T1b); a swallowtail narrower than a stretch (a ring at 56°) is cut at its
double point instead, where its outer leaves cross, and the rim of one leaf crossing the other's
branch on the tool posed at an end of the roll is laid as a crossing of the two splines (#880 T1e). The admission still refuses a fold by name (E3, S3), so a drawing's folded sheet is not yet
the road's (T1c).

A drawing reaches it through the closed class's admission: under a slide, a turn or a screw a tool
the class reads no candidate for is admitted where the class asked first refused it for what the
road reads past — a tool the walk does not read (T1, T2), a contact that is no regular curve (S1: a
pole, a branch, a ring in contact all round), an end of the roll in the blank (E1), and a fold (E3,
S3; the class's own `Folded` too), which the road keeps of what bounds the sweep since #880 T1b. A
stock reached twice on a ring (S2) and a sheet's own crossing (E4, S4) keep their first refusal.
Where the road refuses at the build, the first class's refusal is said there, naming what stops it.
Where the whole sweep's trim does not close and the sweep is cut from a blank, the road trims it
within a box about the blank, which is all the cut asks (#880 T1c). Two cases build so. The domed
pin, its pole on the turn's axis, builds to its closed form. So does the twist drill's flute wheel
too steep for its helix, S3. Its body clearance is built first, by a field without the flute. Its
folded flank's cusp meets the wheel posed at the roll's ends far outside the stock, where the trim
does not close the meetings beside the cusp (#880 T1e). Two drawings fold (#880 T1c): `folded_ring.sv`, a ring
pushed in past its fold, and `tight_ball.sv`, a ball screwed round a helix tighter than itself. A
fold under a turn builds too: its two leaves lie on one surface of revolution and overlap, and the
trim keeps them once (`tangent_rod.sv`, a rod turned along itself), as it keeps once two sections
whose images about the axis are one curve — the rod's two end rims — swept on the one surface their
first section made, matched on that meridian itself rather than its polyline, whose chords' sag
stood above the tolerance and fitted the second a surface of its own.

| # | Condition | Why | Refusal names |
| --- | --- | --- | --- |
| Q1b-1 | No face is in contact all over (a face the motion keeps in its own surface is the closed class's). | Its sweep is the face's own surface, no sheet of a curve. | The face (`Curved`). |
| Q1b-2 | Every piece is fitted and carried within the tolerance; its sheet's meeting with each end pose closes. | A sheet is held to the motion's own points; a meeting not closed is not guessed. | What was not fitted or closed (`Failed`). |
| Q1b-3 | The pieces' sides settle by membership and the kept pieces close; the solid agrees with membership. | Never built wrong (#777). | The point, or the piece that does not close (`Failed`, `Wrong`). |

Its gates are brep-bench's fourteen Q1b cases built through the front door, each held to a volume
made apart from the build and to a STEP file that reads back (`tests/swept_contacts.rs`: S4's three,
S5's seven, S6's four, the slow tier at the kernel's tolerance), and three drawings, one a motion
(`rust/examples/solid_sweeps/`, `tests/solid_sweeps_examples.rs`): `arched_bar.sv` (a slide, a
spline's extrusion, to its shadow in closed form), `coin.sv` (a turn, its contact reaching the axis,
to half its sweep integrated apart) and `drum_end.sv` (a screw, its contact a graph through its end,
to its section unrolled). Four drawings the walk refused by S1 or E1, negative controls before, are
built by it and held to their definitions: the pin within the block and the small leaning torus
(`rings_all_round::what_a_turn_about_an_axis_the_tools_meets_is_built_by_the_contacts_road`), the
leaning torus turned to a stop inside the ring
(`turns_and_slides::a_leaning_torus_turned_to_a_stop_inside_the_ring_is_built_by_the_contacts_road`)
and the tapered mill leaning to a screw
(`closed_class::a_tapered_mill_leaning_to_a_screw_stopped_inside_is_built_by_the_contacts_road`).

### The front door: the sweep alone, then the Boolean (issue #880 T6)

`swept::sweep(tool, path, roll, tolerance)` returns the closed solid the tool fills over the roll,
and takes no blank: a cut is that solid less nothing but the ordinary Boolean
(`boolean::combined(body, &swept, Op::Cut, tol)`). It asks the roads `closed::closed` asks with no
blank, in that order, by what the tool and the motion are:

| the motion | the tool | the road | refused by |
|---|---|---|---|
| a whole turn | convex, every face flat | the radii each slice holds turned once (`turned_whole`) | — |
| a whole turn | any other | its shadow in a half-plane, revolved (`shadow::turned`); else as below | the arrangement's refusal |
| a slide, a turn, a screw, a path of slides and turns | what the closed class reads | its candidates in closed form, one arrangement, kept by membership | `Unsettled`, `Budget`, `Wrong`, `Failed` |
| a path of pieces, each a constant twist, a screw among them (#880 K1) | what each piece's road takes | each piece by its own road, the sweeps united by the Boolean, the union judged against the whole path (`closed::united`) | the first piece's refusal, `Failed` (a union), `Wrong` |
| a slide, a turn or a screw | what the closed class refuses as `Curved` or `Folded` | the contact's road, trimmed by membership | the closed class's `Curved` or `Folded` |
| any motion keeping a plane | a prism along its normal, or an upright tool of revolution | `planar_solid`, `upright` | as K2 below |
| any other rigid motion | a convex solid of revolution / a polyhedron / a ring | K2's sheet (`patches`) / the general road / the ring road, then the tube road | `Curved`, `Folded`, `Returns`, and the road's own |

Membership's bar is the door's (`door::bar`): a thousandth of the least radius the tool's round
faces and curved edges hold, or of its size. The front door's gates are `swept_door` (one case per
road, each held to a volume made apart from the build, the door against the road called directly,
and one refusal of each kind). On brep-bench, 49 entries that called `cut_from` are written as the
sweep and the Boolean; what does not yet hold through the door (toolpaths of many pieces, sweeps
built only within a blank's reach, one Boolean) is measured case by case in
docs/swept-solid-design.md §14. Every road's build is judged before it is returned, and the judge
reads a hair either side of every face as well as its grid over the domain (#880 K1): the bull
nose along a line, an arc and a line, built 0.70 over its sweep by two meetings read short at its
joins and passed by the grid, is refused so when kept whole, and built right since
(`swept_door::the_judge_refuses_the_bull_nose_built_wrong`,
`swept_door::a_bull_nose_along_a_line_an_arc_and_a_line_through_the_door_is_its_sweep`).

### Trimming by membership, face by face (issue #880 E1)

The closed class's sweep built by trimming rather than by arranging (`brep::swept::trim`,
docs/swept-solid-design.md §12): the candidates are given, each zoned by the sweep's depth, only
the faces whose near zones meet are met, and each piece is kept by membership either side of it — no
cell, no blank. It is E1's experiment, not yet a class: nothing in the drawing asks it, and its
candidates are entered by hand (`tests/swept_trim.rs`). It builds the bar of
`square-bar-screwed-through-rod` over its four turns, which the closed class refuses, and the
closed class's own candidates to the same solid from 4–13 times fewer meetings; the ring pushed past
its fold stops at the fold's cusps, and the cone spun about a line through it has no candidates to
enter yet (#880 T1).

### Undercut is excluded deliberately

A pinion with few teeth often has some undercut. There, the envelope of the blade tip's
round trims the flank envelope. A real gear has this, and E3/E4 refuse it. The first
version refuses undercut and requires the design to avoid it. Supporting it means one
*declared* intersection between two known envelopes of the same sweep. `BoundarySeam` and
`EnvelopeSeam` already perform that operation. Supporting it is a later, separately gated
extension. An undeclared crossing stays refused.

A spur rack's undercut is built all the same: its tooth is a prism square to the plane its roll
keeps, and the planar subtraction class cuts the swept region whole, trochoid and all (#644;
`rack_cut::a_pinion_a_full_depth_rack_undercuts_is_cut_with_its_fillets`, ten teeth, #70). A
helical rack's tooth leans across that plane, so only the generating rows read it, and E3 refuses
the fold. Where the fold is a rack's straight flank reaching past the line of action's end, E3
says so by name (#822): which flank, the base circle `R cos αₜ` it undercuts below, how far the
flank reaches past the pitch line against the `R sin² αₜ` it may, and what fixes it — the rack
shifted out by the difference, `reach / (R sin² αₜ)` times the teeth, or the straight flank ended
at that depth.

The classes are implemented as `solid::admission::admit_body`. `solventc --step/--stl` runs it
before building a body with swept cuts. Placements whose blank reads the same at every point
the checks read are checked once: the gear's 24 indexed cuts are one check.

## Refused, and how

Everything outside the class is refused at elaboration or export, never meshed on a
best-effort basis. The refusal names the condition row and the witness. The tumbling and tilted
cylinders, the thin plate, the dumbbell and every prism sweep but a rack's with its caps clear, a
prism's standing alone or placed whose cap's sections pass T3, a prism's under a screw, a turn or
a slide with its caps clear (#684 M) or crossed over their rims (AE), walked along a lined side's ruling too (AF) or across a side a turn keeps in its own plane (O), or creased where a corner's or a rim's fan stands at one point (V), a pocketed prism's under a planar motion and a prism tool's
under a motion that keeps its plane are outside the classes, unless the closed class builds
them (a polyhedral tool under one slide, turn or screw, or a tool of planes, cylinders, cones and
balls under a slide, issue #721: a hollow mill's ring bottom, an engraving bit's apex and a drill
beside a post among them); a slid cylinder is in the constant-twist class, its flat caps, which the
slide keeps in their own planes, walked across their diameters where they reach the blank (#684 O). Their fixtures stay
in the tree as **negative controls**: each must
produce its refusal.

## Acceptance

An admitted sweep is accepted only by evidence that caught the earlier failure. The
traced-sheet mesh arrangement passed its recorded volume and closed-shell gates while
19–37% of the hypoid pinion's triangles disagreed with the material field. So:

- **Field agreement is the gate.** Probe points 0.1 mm inside and outside every face or
  triangle against `MaterialEvaluator` (`a_hypoid_pinion_space_agrees_with_its_field`), with
  zero disagreement allowed.
- Recorded tooth-space volumes (`gear_crowns.rs`, `native_sweeps.rs`) and encoded shell/STEP
  round-trip checks remain necessary but are not sufficient.
- The admission predicates are **sampled** in the first version and must say so.
  Certifying them over whole regions uses the interval machinery
  (`docs/interval-geometry.md`), which already covers the circular crown. That
  certification is scheduled, not assumed.

## What was removed

These tracks were closed and deleted on 2026-09-25; git history keeps them.

- `solid/swept_boundary`, the general certified sweep closure, and its Phase 0–3 records
  (`docs/swept-boundary*.md` and `docs/fixtures/`).
- `gcs-cli/src/cad/mesh_sweep.rs`, the traced-sheet Manifold arrangement, with
  `solid::sweep_candidates` (`--stl-backend manifold`). It failed the field gate on 18% of a
  hypoid space.
- The Ju et al. reference experiment (`experiments/ju-sweep-reference`).
- The CGAL Mesh_3 backend (`--stl-backend cgal`), superseded by the core's own refinement
  (`docs/field-meshing.md`).

## Open decisions

1. **Backend.** Decided: the core's own kernel (`brep::sweep`), native and wasm; the OCCT path
   described next was retired with #699 F, and git history keeps it. The native OCCT
   split-and-classify path already exported the common-apex bevel pair from source alone. It agrees with the field on
   both sides of every sheet node and reproduces the recorded volumes. It is native-only and
   took 6–11 minutes per member (12–20 s since docs/native-speed-plan.md). The one-core WASM target needs a kernel-free path
   eventually. The plan builds on the OCCT path first and keeps the admission predicates
   in the core, so a later backend reuses them.
2. **Supported offsets.** Whether the hypoid offsets the design needs satisfy E2–E4 is
   an unmeasured question. The investigation found crossing envelope branches at 15° to 45°,
   but in the mesh path, which also had construction defects. Phase 1 of the plan measures
   it. If the needed offsets fall outside, widening the class (declared branch trimming) is
   a decision for the user, not a default.
3. **Undercut.** It is refused for now, as described above.
