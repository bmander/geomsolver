# Space: planes, axes, points in space and membership

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `planes.rs`,
`views.rs`, `reading.rs`, axes or planes. An issue number (#n) or a spec version ([0.n], see the
[language changelog](../solvent-changelog.md)) says where a rule came from.

**An axis or a line turned round is written `-a`** (#1897), and is one rule in the reading of a
reference.  The parser reads the sign as the last step of the reference's path (`Seg::Opposite`,
printed back by `write_ref`), so an alias composes with it and `resolve::rewrite`'s one reader
(`fix`) counts the signs once the name is found and read as it is with none (`opposites::signs`,
`Turned::round`): two are none, and one turns what is an axis, a line, a frame's `u` or `v` or a
plane's `normal`, and is E040 before anything else.  No word reads a sign of its own.  What it comes to
is an entity by a key no source writes (`{key}#opposite`, `keys::opposite`), one however many times it
is read (`Expansion::opposites`), derived from the one it is of (`Sketch::oppose`, a `model::Mirror`
marked `opposite`): an axis's direction negated and its place its own, held where it is held; a line
over the same two points, last to first.  So it adds no unknown and no row, `placed_axes` reaches the
axis there is through it, and it is never drawn (`unseen_of_mirrors`).  In a mirrored instance an
axis's opposite is taken of its image, and a line's is imaged with the body.  **What the parser cannot
tell it does not guess**: `-w` as an argument is a number's text until the formal it is given to says
an entity (`opposites::given`, before anything is elaborated); a definition, a group's member and a
list's item are a number where they come to one, else a name for the opposite (`turned_name`), judged
once every name is known (`turned_names`).  A curve's body, compiled apart, has the lines it reads so
declared (`declare_opposites`).  `tests/opposites.rs` is the gate: `it_is_read_where_the_issue_asks_for_it`,
`it_adds_no_unknown_and_no_equation`, `two_signs_are_none`,
`a_name_that_is_a_number_here_and_an_axis_there`, `before_what_has_no_direction_it_is_refused`.

**Points in space, planes from axes (0.42–0.43, #81, #84, [plan](../planes-plan.md)):** a point no `in`
reaches stands in space (`PointE.z`, given by `Sketch::give_place` once memberships are in; its
own lift, no row); a 2D drawing is `use std` + `in std.front { … }`. There is no page: a point
with neither plane nor `z` is only a 2D sketch's (JSON, hand-built tests), with no lift. An **axis**
(`t := axis hint(dir: (x, y, z))`, `AxisE` a[3], d[3]; its own rows `axis_unit` and `axis_foot`,
`Owner::Axis`, the second a row only once something says where it is, `Sketch::placed_axes`) is a directed line with no start;
a drawn line reads as one. A plane over a line holds a hidden axis that is the line
(`entities::axes_along` sets `Chart::along`, an `Along { line, at }` per axis, whose rows are the
plane's own, `Owner::Frame`: `Parallel3`, sensed `same` so the axis runs from the line's `p1` toward
its `p2` by its row and not its seed ([0.173], #535), and `PointOnAxis` at its `p1`, or at the end
where the plane's other axis meets it). **A plane whose two axes meet by construction stands
there** (#88, #819, `entities::meeting`, `Chart::stands_at`): its two `PlaneAxis` rows give way to
one `Coincident3` of its origin and that point — four rows over three unknowns would be a dependency the structural count
cannot see, and read as a part's own rows (language.md) the fourth is E109.  An axis along a line
stands on the line's two ends (each line's own image of one, a twin's included,
`Sketch::twinned`); any other axis on the place of each frame it is `u`, `v` or normal of, built
before the plane or held where it stands (so no plane is stood through one stood through it), the
frame's origin its point there, and on the point that frame stands at where it stands at one (so
`plane(u: P.v, v: P.normal)`, `P` a plane over two lines from one point, stands there: #1866,
`called_in_valued_frames.rs`); and a point held at `(0, 0)` in a frame (`std.origin`) stands on
that frame's place, two held places at one spot being one.  So `plane(u: l, v: std.y)` with `l`
from `std.origin`, and `plane(u: std.x, v: std.y)` over a seated part's own frame, add no row past
their unknowns; a plane already held where its axes meet (`origins_on_axes`), or standing where a
frame does (`plane_at`), keeps what it has.  **An axis the document holds through a point
stands on it too** (#850, `entities::stood_on_points`, once the relations are stated): `x
coincident a`, written and acting, puts `x` among the points `meeting` reads `a` standing on, so
`plane(u: a, v: b)` over axes held through one point — or one held through `std.origin` and the
other `std.x` — stands there: the primer's "a plane is two axes through its origin" written over
axes held through a held point counts as the seven relations for its seven numbers do, not one
row past them (`two_planes.rs`, `a_plane_on_two_axes_held_through_one_point_stands_at_it`).  And
a point the document makes one with another stands where it does (#904 B4): after `l0 coincident
std.side.origin` a line from `l0` stands on the datum as it does after `fix((0, 0)) l0`, however
many such statements away (`a_plane_over_a_line_from_a_point_made_one_with_a_datum_stands_there`).
The lift writes both rows (`r parallel l`, `p
coincident r`).
A **plane** is `P := plane(u: r1, v: r2)` (`PlaneE { u, v, o, origin }`): right u, out u × v, up
out × u; it owns `o` (three unknowns); members `P.u`, `P.v`, `P.origin` (a point drawn in P held at
(0, 0)), and `P.normal` (below). **Its axes pass through its origin** (0.43, #84): its two
`PlaneAxis` rows (`point_on_axis` over `o`; `Owner::Frame`, derived by `push_plane`), placing both
axes, standing one it is first to place through `o`. A frame's own standard datum (#542,
[language.md](language.md)) is the one plane that owns no `o`: `Sketch::plane_at` stands it at its
frame's place (`Chart::place` is `Place::Of(frame)`, so a copy stands it there too, with no place
of its own), and an axis already through
that place (the frame's `u`, `v`, normal, or a normal of a plane standing there) takes no
`PlaneAxis` row, so the datums add no unknown and no row that carries no information. A slot left
out mints a free axis (`P.u`/`P.v`, `build_plane`): `p := plane` is 7 DOF.
`views::origins_on_axes` (right after the `fix` pass) holds `o` where two wholly held axes
meet, so std's planes add no row; held axes that miss or run alike, or a plane held off its held
axes, are E067. A plane standing off another takes its own axes (held, or `parallel`): with
shared axes it would sit on them. `P.origin coincident p`, `P coincident p`, `P distance(d) Q`
(one row along P's normal); `P parallel Q` (`PlaneParallel`, normals alike either way, two
rows; no plane–plane angle yet); `fix(origin == (x, y, z)) P`. A plane's child slot takes a seed,
`plane(u: hint(dir: (x, y, z)))` (`KidSeed` carries x, y, z; a point's refuses z), and
`commit_seeds` writes a minted axis's direction back there. **Or read off geometry** (0.81, #252):
`hint(dir: up)` an axis, a line `p1`→`p2` in space, `P.n`; `turn: θ, about: g` turns it
(`KidSeed::dir`, `syntax::DirRef`; `Deferred::Dir`, `entities::direction_of`, read again after
`views::place` where it reads what that places, `crosses_views`); never written back. The loft
station `std.stations.On` seeds `n` so (drafted in `docs/lofts/l0/stations/lofts.sv`);
`tests/seeds.rs` is the gate.
An origin already on one axis is placed in fewer rows than three (`P.origin coincident
std.front`), or the structural count sees a redundancy. W113 warns of two planes lying on one
another, said where the document holds the later one (`refused::Placing`, #904 A13): a plane a
module's definition declares at the instance that drew it, and a frame's own datum (`std.front`
read in an instance's body) at its frame's declaration — the instance's line — named as the
document reads it (`crank.std.front`), never at a line of `std` about an anonymous plane
(`spatial_lang.rs`'s `a_part_seated_on_the_front_is_said_at_its_instance`). **A relation that
places an instance raises none** (#1374, `views::Seats`): one of the two things it relates is the
instance's own `std.origin` or axis, and the other is drawn outside the instance — a mate has no
form in the plane to write instead. It is told by what it reads, so `seats` and its three relations
written out are read alike (`a_mate_on_a_plane_the_part_lies_on_is_quiet`); a relation to what the
instance *draws*, a circle about its `std.origin` among it, is said as ever
(`a_relation_to_what_a_seated_part_draws_is_still_said`), and so is one to its `std.origin` from
within it (`a_parts_origin_read_within_it_is_still_said`).  **Nor does a point carried by
a motion** (`a coincident b at(under: g) 0deg`, #1552, `Constraint::motion_reading`): it is turned in
space whatever the angle comes to (`a_point_carried_by_no_turn_is_quiet`). `views::place`
settles axes and plane origins before the solve, round by round with seed settlement; they stay
unknowns.  A round reads of its solve only what moves (`diagnose::movable`): the rest of a
diagnosis — a conflict searched, the constraints worth removing named — took seconds a round of a
document of hundreds of planes, read for nothing (`diagnose.rs`'s
`reading_only_what_moves_moves_what_the_whole_diagnosis_moves`).
A point held in a frame (its origin, an instance's `std.origin`) stands for the frame
there, a spatial chart's as a plane's, so a statement on it places the frame (#764,
[language.md](language.md)); one drawn in a frame and not held is read through it once it stands. `p distance(d, along: u) P` is an ordinate from `P.origin` along `P.u` (`CKind::Ordinate`,
in space across planes with no callout); `hint(at: P, (x, y))` seeds in P's coordinates. Circles and
arcs over a point in space are drawn in a plane they mint (#363 S6, [0.127];
`entities::arcs_in_space`, `circles_in_space`, in `holds`, before E060 is asked): an arc the plane
through its centre and ends (axes `u` toward the start and `v` in the plane, its normal
`(s − c) × (e − c)` — the short way round; collinear, E060), a circle the plane through its centre
square to its `normal:` (`Decl::normal`, a `syntax::Normal`: an axis or a line named, or
**[0.227]** a seed, `normal: hint(dir: …)`, minting an axis of the circle's own along it, free —
`RoundIn::own` — which `commit_seeds` writes back where a solve turns it; parsed for a circle as a
spline's `through:` is, rescoped by `rewrite_decl`, read as `Deferred::Normal` once the axes are
built; none, E060 saying to give one; a seed along nothing, E103; on a circle drawn in a plane,
E040; a seed is a direction, so one written short of unit length that the solve did not turn is
not written back; `a_circle_in_space_stands_square_to_an_axis_of_its_own`).  **What a round is drawn over is
its own** (`Sketch::round_owned`: its plane, axes and points, its gauge, its normal where `own`),
declared, held and drawn nowhere (`Sketch::undrawn`): `reconcile` and the lift write the round
over the points the document wrote (`lift::written_children`, through `stands_for`) with its
`normal:` as said and no `in` (`a_round_in_space_is_lifted_as_it_was_written`).  The round is drawn over points of its own there — the
centre the plane's origin, an arc's start on the plane's `u` (a gauge, its `y` held), its end free
— each tied to the point written by a `Coincident3`, the axes held square (`Perpendicular3`), and a
circle's turn about its normal held square to the world axis least along it (a held hidden axis),
a gauge: all of it the round's field (`ArcE::round`, `CircleE::round`: a `RoundIn` of its plane,
its points each with the point written, a circle's normal and gauge), whose rows are its own
(`Owner::Round`), read as `Sketch::stands_for` (so a chain's links still meet:
`solids::faces::validate_chain`) and `Sketch::round_gauges`, and copied by `graft` and the JSON.  No one axis serves every
normal (a field of tangents on the sphere vanishes somewhere), so the gauge follows the normal:
where a solve ends (`System::solve`, so drags and the plan solver too), a gauge within 45° of its
normal is turned onto the plane's `v` as it stands, square to `u`, its row still holding
(`Sketch::retake_round_gauges`); within a solve the rows stay consistent where the normal passes
it (`u ⟂ n` says `u ⟂ e`), so a solved circle is never left a freedom it does not have
(`a_circles_gauge_follows_a_normal_that_swings_onto_it`).  So the round is an arc or a circle in a plane: its
radius, its contacts, a chain's joints, a face swept from it.  A spline there is a curve traced in
space ([0.126], `curves.md`); faces E080.  `tests/space_paths.rs`: the bent pipe with no plane
written, its tube at Pappus to 1e-9 and each bend's plane; a disc swept from a circle square to a
line at πr²h; the refusals. `use std` gives axes
`std.x/y/z/back`, planes `std.front` (x, z), `std.top` (x, y), `std.side` (y, z), `std.up` (z,
back), and `std.origin` (in front, fixed) — flattened after the document, present whenever the
document or a module it reads says `use std` (the workspace offers them as places to draw; a
definition's body reads them as its frame's, [language.md](language.md)). **A plane may be carried**
(#366, [0.138]): `n := base at τ` is `base` where the pose at the roll `τ` of what it
rides on (or of the frame `under: m` names) carries it, origin, axes and normal
([frames.md](frames.md)) — a plane over the lines from its carried origin to its carried axes'
points, each seeded where the motion carries it before the planes are placed
(`Sketch::seed_carried`), so its axes run with their lines.  `std.Turned(o, t)`
is a frame turned within a plane (`.axes` the plane, `.u` the line o→t). No coordinate-placement
helper: model contours with alignments, incidences, symmetry and dimensions — `std.place`'s words
`offset`, `right_of`/`left_of`/`above`/`below`, `coords`, `on_u`/`on_v` are pairs of those
dimensions (an ordinate and an ordinate or a level) said as one statement, still dimensions;
`skew` and `turned` are the same for two lines (#103's corpus pass), `P square(up: d) l` the three
statements a plane square to a line takes (#250), its normal the way `l` runs whatever it starts as
(`relation_words::square_stands_one_way_whatever_the_plane_starts_as`), and `aligned`, `leans(by)` and `faces(turn,
lean)` lay a plane from another ([0.238]): its axes along, turned about their `u`, or turned about
their `v` and then leaned, all three held with no seed (`plane_lang::a_plane_lies_from_another`).
`g seats(turn, up, east) p` is the three relations
of a mate on an instance's frame (#595, [language.md](language.md)), `g stands(z, y) p` the mate by
where its z and its y lie, with no turn (#1370; by z and x it is `seats` at `0deg`;
`frame_datums::a_part_stands_by_where_its_z_and_its_y_lie`), and `q raised(d, along) p`
a point `d` along a direction from another, on the axis through it — held by an axis, not a line
from `p` to `q`, so its direction stands at any `d`. Components have no
implicit frame; `instance := Part(f) in view` supplies membership. Aliases keep subentity paths
(`f.origin`). Calls may omit `name :=`; anonymous keys stay out of user-facing names. E.g. `cyl
:= Cylinder(std.Turned(std.origin, up), fw: components.dims.fwA)`
(`vtwin/components/cylinder.sv`'s preview). Retired: the
datum rotor, `toward:`, `from:`, `fold:`, `offset:`, `through:`, `attitude: free`, quaternions,
hinges, `against`, the role rule, page placement, `std.ThreeViews`.

**A frame** ([0.134], #383, [frames plan](../frames-plan.md)): `EntKind::Plane` is
`EntKind::Frame` (ABI id 6, `as_str` still `"plane"`), `Sketch::frames` of `FrameE { parent,
chart: Option<Chart>, class }`; a chart is what a plane was (`u`, `v`, `o`, `origin`, `normal`)
with `planar`, read through `FrameE`'s `Deref` — so only a frame with one is read as a chart, and
every walk over the frames asks `Sketch::charted()` (or `planes()`, the flat ones) first;
`Sketch::basis` of a bare frame is the world's, `plane_fixed` true, `children` none. `f := frame`
(`syntax::Decl::bare`, `P::frame_decl`; `words::bare_frame_at`, the word read so only as a
definition's whole value, and `named_frame_at` for `in (f := frame) { … }`, whose `InBlock::declares`
lets `edit::remove` splice the header whole) builds `FrameE::bare()` unless the flattener saw its
axes read (`Expansion::charts`: a reference ending `u`, `v`, `origin`, `normal`, a `hint(at: f, …)`
place, an ordinate `along: u|v|n`), when `build_plane` mints them (its `v` seeded along `y`) and
`Sketch::spatial_chart` makes the chart spatial, its origin `(0, 0, 0)` in it. A point `in` it is
`PointE.chart` (`draw_in_chart`, in `planes::memberships`; `plane` stays `None`, so every reader
of `plane_of` sees a point in space) with three numbers, `world_point` its `chart_lift`, its lift
the intrinsic `ChartLift` row (`kernels::chart_lift`: X − (o + x·û + y·up + z·out)),
`lifted_off` saying its lift is a point of its own (`relift`, `views::place`), `place_of` and the
block solve's `place` reading back with `chart_coords`. A point in a frame with no chart is a point
in space. `relations::spatial_as_set` (and the `PlaneSide` branch, and `incidences`) refuse a
spatial frame read as a set, E040. JSON writes a bare frame `{"bare": true}`, a spatial chart
`"planar": false` and a point's `"chart"`; `graft` and `lift` carry both. The binding's kind is
`frame` (`KIND_ID`, `Frame` with `planar` by `gcs_frame_planar`, `Plane` its alias) and the
choosers offer the planar ones. `tests/frames.rs` (stage 2) is the gate: a point lifting through
a spatial chart, a bare frame's axes placed by relations, an unnamed frame owning no unknown, the
words.

**A plane's normal, `P.normal`** (0.89): an axis along `u × v` through the origin, no field of
the declaration (`fields()` and the JSON keys stay three) but `PlaneE::normal`, minted only where
a reference reads it — the flattener records each (`Expansion::normals`, in `rewrite`'s `fix`)
and `build_plane` mints it with the plane (`Sketch::plane_normal`, bound as `P.normal`), so a later
declaration may name it and an earlier one is E040 (`follow_building`). Its rows are its own,
derived from `Chart::normal` (`Owner::Normal`): `Perpendicular3` to `u`, `PerpendicularAbout(v, n, about: u, ccw)` — square to `v` and a quarter
turn on from it about `u`, so on `u × v`'s side — and `PlaneAxis` through `o`: three rows over its
direction with the unit row, two over its place, no freedom. **Its sense is a row** (#629): a
normal against `u × v` is no root but the turn's cut, so a solve cannot turn it over alone and
leave the plane mirrored with every row holding (a part seated on its frame once stood upside
down so, solved). A plane standing where its axes meet (`Chart::stands_at`) keeps its normal's
`PlaneAxis` where its own two give way to a `Coincident3`. `Sketch::seed_normals` turns it along `u × v` after `axes_along`, in
`views::place` and after `settle_turns`. `place` solves the statements reading a normal without
its rows, then reads it off the axes again; where a round solved it against them, the plane is
turned over (`views::turn_over`: its free `v` reversed, else its `u`), so the solve starts on the
statement's side and not at the cut. `tests/plane_normal.rs`
(`a_normal_held_against_its_seed_turns_its_plane_over`) and `tests/frame_datums.rs`
(`a_part_seated_a_half_turn_round_on_a_raised_station_stands_upright`) are the gates for the
sense. `follow` resolves it; `hint(dir: P.normal)` reads the basis as `P.n` does. **Drawn
nowhere**: `Sketch::drawn` leaves it out (so the workspace's scene, picks and boxes) and
`nearest_axis` skips it. JSON writes a plane's `"normal"` (an axis index) only where one was read,
and the reader and `graft` set the field again (`stand_normal`), its rows derived from it; `lift` names it `vK.normal`
and declares no axis. `tests/plane_normal.rs` is the gate.

**A point drawn in two planes** (0.58, #145): `O := point in P, G` (`Membership::also`). The
flattener declares a hidden **twin** per further plane beside it (`Walk::twins_of`, key `O@1`,
`hint(at: O)`, `Expansion::twins`); the elaborator records them (`Sketch::twins`) and, after the
relations, ties each (`planes::tie_twins`, E040 a plane twice; `planes::parallel_twins` E061 after
`views::place`, of the planes it placed — `place` says which — and of a plane only seeded where the
solve leaves it, `views::degenerate`'s twin row, #252): its rows, `Owner::Twin` (`Sketch::tie_twin`,
derived again by `hold_twins` and by every copy), the twin on the point's plane and `Project`, and
the point on the twin's plane — left out where a stated row holds it there, or a line the plane is
built along (`Chart::along`, `Sketch::built_through`) ends at the point or has it stated on it, a
dependency the structural count cannot see (#88). The crown's normal section N is square so. A point is read where its reader
is drawn: `planes::memberships` puts a twin in a drawn element's slot (`Sketch::twin_in`,
`replace_point`), `reading::read_twins` in a relation's before `in_space`. A twin goes by its
point's name (`SourceMap::twin_of`, read by `name_of`/`writable_name`; never filed in `names`, so
`--where` lists the point once), and a sheet's view selects a point with its twins
(`drawing/render.rs`). JSON `"twins"`, `graft`,
`lift` (prints `in P, G`, never a twin) and `edit::remove` (keeps the other planes) carry it.

**Said as a relation** (0.74, #211, #145 F11): `gear.M coincident q`, point first, of a point
its own `in` or an `in` block draws in a plane, is the same twin. `Walk::drawn_incidences`, at the
head of `resolve` so the memberships read first know it, makes the statement the twin's
declaration (`Walk::twin`, shared with `twins_of`), std's datums read from `StandardDatums`
(`Walk::datums`). The row stays for `q coincident gear.M` (the plane through the point: what
`edit::add_datum` writes, the plane perhaps lying on the point's own, where a twin is E061), a
point only its instance's `in` puts in a view (in space to its component:
`two_planes.rs::a_point_its_instance_puts_in_a_view_keeps_the_row`), a claim, a derivative, a set's application, a ring's statement, the point's own
plane and a line's minted end (`l.p1`); a point in space is `planes::incidences`'. `project`
never reads a twin (`relations::constrain`): it relates two planes, each operand in its own, so
`m coincident P; O project m` still elaborates.
`tests/two_planes.rs` is the gate.

**Membership is one rule (§6.7, §6.21, 0.54, #105):** a plane is a set and `in` membership of
it. `q coincident P` (or `l coincident P`, its ends) of a point standing in space is lowered to
`PointE.plane` (`planes::incidences`, after `memberships`; the statement
then states nothing, `drawn` in `program.rs`), the rows `in P` makes. Kept in space, a row:
a point with a `Deferred::Height` seed, held by a `fix`, a dual's point (`along.point`), a
ring's, or claimed; and a mirror image (`star := port mirrored(side)`), which stands where its
original puts it and which no statement can draw (#141, `a_mirror_image_on_a_plane_is_a_row`). A
statement that drew a point states nothing more, so **a point one drew is drawn there still once
everything has its place**: `elaborate` asserts it of `SourceMap::drawn` after `holds`, so a new
thing that places a point and is not in the list fails on the first document to use both. **Statement order says nothing** (P2, [0.252], #141): every such statement is
gathered before one draws a point, a point two of them put on two planes is drawn in neither and
each stays its row, and one on a curve drawn in a plane is drawn there whatever planes it is put
on, before or after (`tests/membership.rs`, `the_order_of_two_planes_says_nothing`;
`tests/curve_membership.rs`, `a_curve_draws_its_point_whatever_plane_it_is_also_on`). **A point on a curve drawn in a plane is in it** (#249): `m coincident g` (pins
allowed), `g` a spline or a traced curve (`planes::drawn_plane`, not an extrusion) drawn in `P` — a planar
envelope too, built after this and read off its declaration's tool (`planes::generated_from`, #243,
[0.240]) — draws a
point in space in `P`, and `g tangent l` (either way round, `at:` too, #251) a line's free ends —
as does a line touching an arc or a circle at a point of it (`TangentCircleAt`, #243 L4:
`std.stations.On` over an arc) — and where the line's ends are drawn elsewhere already (a chain's
straight between bends in two planes), the tangency is the one in space, `TangentCircleAt3` (#363
S4, [0.124]; `reading::in_space`, from `TangentCircleAt`, `TangentArcLine` or
`TangentLineCircleAt`; a chain's joint is `RunsOn3` there, [0.273], relations.md): two rows, `r̂·d̂` and `n̂·d̂` over the line's unit direction `d̂ = (B −
A)/|B − A|` (degree 0, #521: a line of no length is tangent to nothing, `COLLAPSED`), the line
square to the radius at the point and in the round's plane; at no point named, `l tangent k` with
the line and the round not drawn in one plane is `TangentLineCircle3` (**[0.233]**,
`reading::in_space` from `TangentLineCircle`): three rows, `n̂·(A − C)`, `n̂·(B − C)` and the centre's signed distance from
the line in the round's plane less `side·r`, no unknown of its own, `side:` looking down `n̂` and,
unsaid ([0.361]), either side by the start (`TangentLineCircle3Magnitude`); a line and a curve traced in space at no point
named is refused at the word, saying to hold `m` on the curve and write `g tangent(at: m) l`
(`relations::settle`) — `tests/space_paths.rs`
(`a_line_touches_a_circle_in_space_in_its_plane`) —
read off the kind `relations::settle` gives, so a word the operands do not take draws nothing; the
statement stays the 2D contact. A
kept point is E062 naming what keeps it (`kept`'s cause), its statement returned apart from the
lowered ones and skipped; a circle or an arc keeps `PointOnCircle3`. `tests/curve_membership.rs`. **A set whose body is a circle's is the circle**, the one entry so far of
**`lowering.rs`**, the table of what a set may be drawn as (#140): `lowering::shape` reads `{ p
| p coincident X; p distance(r) Y }` (the flattener's and `edit::set_dimension`'s one reader),
and `lower_circle` (in `set_made`, outside applications) emits `circle(center: Y)` under the
set's name (its statement's) and `radius(r)` on it (`Radius::at`: the body's number, or the
family call's argument); a use the element answers (`Form::answers`: plain `coincident`) stays
as written against it (`set_use`), `tangent` uses read the body. The elaborator judges each (`Expansion::lowered`,
`lowering::refused`: `X` a plane, `Y` drawn in it, after `incidences`) and one that is none is
walked again as a set (`elaborate` loops over `elaborate_in`, `flatten::expand_with`'s
`unlowered`). The judgment cannot precede the expansion — `Y` may be drawn by another set's use
(`o coincident on`) — so a pass ends at it, before any constraint; a refusal is final.
Lowering is a representation, never a meaning: the solutions are the same either way.
`tests/membership.rs` is the gate.

**Axes** (`docs/planes-plan.md`, #81): `t := axis hint(dir: (x, y, z))` is a directed line in space,
`AxisE { d, a }`: a unit direction (`axis_unit`, intrinsic, held like `quat_unit` when `fix`
holds all three) and the point nearest the origin (`axis_foot`, `a·d = 0`, intrinsic too).
**Where it stands is an unknown only where something says so** (#87, `Sketch::placed_axes`): a
relation that reads it (`CKind::place_slots`: `PointOnAxis`, `PointAxisDistance`, `AxisCoincident`, `PlaneAxis`), or a
`fix` of any of its three numbers — `fix(origin == (x, y, z)) t`, and std's axes. Of any other axis
the place is no unknown (`Sketch::free_mask`) and its foot compiles no row (`Constraint::rows_in`),
so an axis read only as a direction counts two freedoms and not four. It is read off the drawing
each time and kept nowhere: `Param::fixed` of a place says a hold was stated, and nothing else. A
part of the drawing asked about alone keeps the rest of the statements carried
(`Sketch::keep_rows`), so what they place is still placed (`tests/axis.rs`, `tests/bare_plane.rs`). `t coincident s` between axes is `AxisCoincident` (4 rows, either sense); `l coincident t`, a
line on an axis, is `LineOnAxis` (both ends, 4 rows, places the axis); `p distance(d) t` is
`PointAxisDistance` ([0.323], #904 B1), `PointLine3`'s magnitude over the axis's place and direction,
in space whatever the point is drawn in, and it places the axis
(`axis::a_point_stands_a_distance_from_an_axis`, `a_distance_from_an_axis_places_it`);
`p symmetry(t) q`, the
mirror in an axis (Solvent [0.220]), is `SymmetricAxis` — `program::relations::settle` takes
`Symmetric` there when the parenthesised entity is an axis — the half turn about its line,
`symmetric3`'s three rows over the axis's place and direction rather than a line's ends
(`kernels::symmetric_axis_rows`), in space whatever the points are drawn in, and it places the
axis (`place_slots`); `axis::a_point_mirrored_in_an_axis_is_its_half_turn_about_it` and
`a_mirror_in_an_axis_places_it` are the gate. JSON writes which
numbers of a place are held as `a_fixed`, where any is; a load or `graft` puts places back after
the planes, which stand the axes they are first to place (`Sketch::place_restored`). `parallel`/`perpendicular`/`angle` over an axis
are `Parallel3`/`Perpendicular3`/`Angle3` (slots `SpecKind::Direction`, a line or an axis): an
axis is handed to the line kernels as the segment
`(0, d)` from `Sketch::origin_param`, a fixed 0 (`Constraint::axis_columns`). An unsigned angle
of 0°/180° is E040 by value (`program/relations.rs`). `tests/axis.rs` is the gate.
**Held in a definition's body, an axis is held in the frame the body stands in** (#1900,
`flatten/held_axes.rs`): `fix(dir == …, origin == …) t`, either alone, or any one of their numbers,
says of `t` what `std.y` and `fix((x, y, z)) p` say there, so a seated part's axis goes with the
part. An axis's own numbers stay the world's, as every reader of them reads them: the flattener
writes the hold out, once every name is known, as holds of hidden points drawn in the frame
(`t#from`, `t#to`, `t#at`) and relations of `t` to them — parallel in the same sense to the line
from the frame's origin, through the point its place is held at, and nearest the frame's origin
there where the two are not both held whole. A plane's `origin`, and its own `P.u` and `P.v`, are
held so too. The frame is that of the **declaration** (`Lookup::stood_in`, `std`'s own rule), as a
point's numbers are of where it is drawn: an axis handed to a word or to another definition, or
held from outside its instance, keeps it. At the root, and in an instance that stands in no frame,
the numbers held are the world's and the axis is no unknown. `tests/held_axes.rs` is the gate
(`a_seated_pin_keeps_its_cross_hole`, `an_axis_outside_a_body_is_held_in_the_world`).
`l perpendicular P` of a drawn line and a plane ([0.153]) is `LinePerpendicularPlane`, either way
round: the line's ends' hidden points, two rows across `P`'s normal as `AxisPerpendicularPlane`'s
(`kernels::line_perpendicular_plane_rows`, its directions read off the pose, `reads_pose`).
`spatial_lang::a_plane_square_to_a_drawn_line_turns_with_it` is the gate.

- A **`plane`** (Solvent §6.7) is also a **view**: `Sketch::basis(P)` is `plane::Basis` `(u, v)`
  over its axes' directions, `n = u × v` toward the viewer, standing at `o`.  A point drawn in
  it is lifted into space by the intrinsic `lift` row (`kernels::lift`: X, p, o, d_u, d_v;
  `Sketch::lift_point`, minted on request, never serialized).  `f := frame` declares a spatial
  frame bare (above).
  A point's **membership** is `PointE.plane`, set by `a := point in top` (every point the
  declaration mints or names; filled by `program::memberships` after every kind is built, before
  any constraint); it moves nothing — only `Project` reads it.  `a project b` is one row over 12
  columns (`kernels::project`) with the line the planes share as consts (`plane::fold_line`).  The two
  plane slots are real entity slots and **inferred**: `infers_arg` marks them, the registry
  publishes null, and **`constraints::seed_omitted` is the one seam** that fills them
  (`constraints::infer_entity`) and refuses (`constraints::validate`: no plane, one plane,
  parallel planes) — so the elaborator (E061), `from_json`, `gcs_constraint_add` and
  `Constraint::project` share one rule.  `operator_text` skips an inferred slot (`a project b`).
  A plane's minted label starts with `v` (`model::kind_initial`).  Its glyph (`plane::glyph`)
  is drawn under the *implicit class* `.plane` (`EntKind::implicit_class`, resolved in `style_of`; JSON
  never writes it); in the workspace it is a pane, picked by its frame as anything else is.
  Deleting a plane (`edit::remove`) splices the `in` clause out of every
  surviving declaration, and dooms every statement whose *elaborated* constraint named it.
  `commit_seeds` replaces the bracket list at `Decl::list_span`.
  **`in top { … }` is the clause written once**: the parser **hoists** the body into the
  enclosing body, stamping each declaration (`Decl::plane_from_block`, `stamp_plane` into
  `repeat`/`cycle` bodies), so writeback, carets, the DOF ledger and `edit::in_root` see root
  statements; only header and brace are the block's (`Program::in_blocks`, spliced by
  `remove`).  Printers spell no clause a statement did not write; a membership edit on a
  block-stamped declaration is refused with the cause.  Top level only.  **An instance joins a
  view whole** (`t := Tooth(…) in top`): the flattener stamps it (`Stamps::plane`,
  `stamp_scope_plane`, the ref resolved with the prefixes of the scope it was written in, #45.4),
  skipping datum and curve kinds and refusing a plane given twice.  `add_rectangle` takes the
  plane.  Not commutative (`same_args` swaps only the first two entity slots).  `cgraph` leaves it
  unsupported.  `bracket.sv` is the case; `tests/plane.rs` and `tests/plane_lang.rs` the gates.
  **Across views a word means space** (`program/reading.rs`): `in_space` reads each operand's
  points' views by membership (a point in space is its own view) and where they differ maps the 2D kind
  to its twin in space (`Distance3`, `PointLine3`, `LineLine3`, `Angle3`, `PointOnLine3`,
  `EqualLength3`, …) or refuses (E062; E040 for `side:`/`sense:`).  Radii, ordinates (their
  form is the operands') and `project` are view-free, but a page word across views is E062 —
  adding, where one of its points is another view's origin (`std.origin`, drawn in the front one),
  which origin is the view's at hand, `std.top.origin` (#1056, `reading::origin_of_another`, E109's
  over a coincidence too;
  `refusals::a_refusal_over_another_views_origin_names_this_views`);
  `coincident` to a plane is spatial from `infix_op`.  `tests/cross_view_audit.rs` asserts the corpus's
  cross-membership relations keep their 2D kinds.

- **A stack is planes and distances**: parts standing on one another are drawn in parallel
  planes, `P distance(d) Q` with an axis square to both through both origins (`against`, placed
  planes and E083 are gone, #81).  `hardware.Groove` states the O-ring rule once (10–20% squeeze,
  a groove a third wider), given the line the body is about and a point on it, and claims the groove a
  floor and two walls in the body (`tests/oring_groove.rs`, over `rust/examples/oring_piston.sv`);
  `dims.sv` derives `grooveb` and `groovew` by the same rule.
  **A component contributes a `cut` to a body it was handed**, which is the body rule being a
  set and not a sequence: the feature owns the void it cuts.
