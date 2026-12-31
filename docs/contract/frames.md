# Frames: joints, riding and readings

The rules for frames that move (#383, [frames plan](../frames-plan.md)): a frame's joint, the
`in` blocks that make a declaration ride on frames, how a reading at a roll finds what it carries,
and a frame or a point read at a roll — owned or stated — with the station words written so
(#366).  A frame as a place to draw — a plane, a spatial chart, `f := frame` — is
[space.md](space.md)'s; the motion graph the readings lower to, and the generating classes that
read it, are [generating.md](generating.md)'s.

**A frame rides on the frames of the blocks around its declaration** (stage 4): `in (arm :=
frame) { in (planet := frame) { … } }` declares `planet` in `arm`'s block, so `FrameE::rides` is
`[arm]`, outermost first, set by `planes::memberships` from the declaration's membership path.
`Sketch::carriers_of(path)` is every jointed frame a path carries, each after the frames it rides
on, each once; `Sketch::carriers(e)` is a point's path's (`Sketch::rides`), a frame's own path
and itself, and anything drawn (a line, a circle, an arc, a spline, a face, a solid, a surface)
what its parts ride on, which must agree — `Err` names two parts riding on different paths, and
`motions::carriers` says it in the document's names.  A motion, an axis, a datum and a curve of
expressions ride on nothing unless `rides` says so.  `motions::frame_motion` of a frame is the
chain of its carriers' joints, so `under: planet` is `arm·planet`; read over a declared parameter
that moves a frame of the path with no joint, that frame carries what rides on it as well
([0.348], [parameters.md](parameters.md), `motions::legs`).  `tests/frames.rs` is the gate
(`a_planet_drawn_in_its_arm_rides_on_both`).

**`in` nests in `in`** (stage 4): the parser counts the braced bodies that are `in` blocks
(`P::in_in`), so a block inside another is no nested root block, and records every header in
`Program::in_blocks` for the editor.  `stamp_frame` stamps the innermost block first: a
declaration already in a frame — an inner block's or its own clause — rides on the outer one
(`Membership::ride_in`, `rides`, outermost first), and a frame declared in a block takes the
block's frame the same way.  An instance's frame reaches its body's declarations through
`Stamps::{plane, rides}`, each resolved where it was written (`rewrite_decl`).  The elaborator
draws a point in the **innermost frame of its path with axes** (a plane, or a spatial frame with
a chart), and the path itself is what it rides on; a frame with axes further out says nothing of
where, which is W115 — but for a plane standing at the outer frame's own place, one of its
standard datums (#542, [0.169], `Sketch::plane_at`), which is where in it a definition standing
in the frame draws, and for a frame declared standing in a spatial outer one, which rides it
(#820): a body's own `normal := plane(…)` drawn `in normal { … }`, its instance seated in a frame
of its own, says nothing W115 would say.  A plane is no frame a body stands in, so one declared
in a view is no plane of the view's and stays warned.  `planes::said_nothing` judges each once
every frame's path is read, whatever order they are declared in
(`a_plane_a_seated_body_declares_and_draws_in_says_nothing_of_its_frame`).  So a body standing in `f` that draws `in std.front { … }` is drawn in `f`'s front and
rides `f` (and whatever `f` rides) by this rule alone: the datums stand at the frame's rest pose,
built over its chart and riding nothing themselves, and an instance in a frame with a joint is
carried whole at a roll with no `under:` (`tests/frame_datums.rs`,
`a_definition_in_a_frame_with_a_joint_rides_it_at_a_roll`,
`an_instance_stands_in_the_innermost_frame_which_rides_those_outside_it`).  An instance read as a
frame from outside (#548, [0.171], [language.md](language.md)) stands in a frame of its own declared
in the `in`s around its call, so it rides that frame by this same rule and is carried whole by a
joint outside (`an_instance_in_a_frame_with_a_joint_rides_it`); it starts at that frame's pose
(`views::instance_frames`).  At rest a riding point
is drawn where it stands: `Sketch::world_point` reads no joint, so no relation naming no roll sees
riding at all.  A point already riding keeps its path: drawn again on another is E060.  A line
(or anything drawn) declared in a spatial frame reads a part already drawn where it was declared
— in a plane, or along a frame's axes — where it is, as a line in space does, and leaves its path
alone (#624, `planes::member`): `std.sets.ConeThrough` in a seated part, its lines through a point
the part draws in its front (`a_seated_parts_cone_reads_a_point_drawn_in_its_front`); the parts'
carriers must still agree.

**A reading at a roll infers its carrier** (stage 4): where a reading leaves `under:` out, the
motion is what its tool rides on, seen from the frame `seen_from:` names (`motions::riding`,
`reading_of`), and a tool riding on nothing is refused saying so:
- `X coincident(t == τ) x`, both points: the carried point over `path(X)⁻¹·path(x)` — `x`'s
  carriers seen from `X`'s, or from `seen_from:` — with `under: #motion{n}` put on the relation
  (`relations::riding_point`); both riding alike, it is read as written;
- an envelope in the plane, a prism's side, an envelope in space (its source a drawn tool, a
  revolution's side read by its edge, `envelopes::ridden`; a set applied to its hidden point rides
  on nothing);
- a meshing: the second flank's carriers seen from the first's (`motions::meshing`), an
  envelope flank riding on its observer;
- a solid read at an instant (`tool at θ`), swept over an interval (`solid({ p | p inside(over t
  in (a, b)) tool })`) or rolled through the bodies it is cut from (`solid({ p | p inside(seen_from:
  g) tool })`, [0.199]; through 0.198 `sweep(tool over t in (a, b))` and `sweep(tool, through:
  body)`, now E001 naming the set).

**A line named where a frame would be is the turn about it** ([0.200], #748): `under: l` or
`seen_from: l`, `l` a line or an axis, is a radian a radian of the roll about it — a
`MotionDef::Rotation` about a line, a `Joint` about an axis, ratio 1 and no advance — minted once
per line beside the inverse and the relative by `motions::turn_about`, which `frame_motion` calls,
so every reader of `under:` takes it: a carried point, a solid placed, swept or rolled, an envelope,
a meshing, a face's patch swept into a region solid (`relations::swept_term`).  It is found again
by what it is, `MotionE::about`, never by its name (the line's), and holds nothing: no frame, no
unknown.  `tests/turn_about_a_line.rs` holds a point
carried under a line (and seen from another) to the turn's closed form and to a frame that
`turns(1)` it, and a solid placed, swept and a face's patch swept under a line to the same under
the frame, adding no frame and no free unknown to the drawing either way (the patch's set under a
line, or under a frame held to turn about one, says a revolution about it, #744, so it is that
sweep and makes no region point).

**A line named `along:` is the slide along it, by a length** ([0.313], #1056): `x at(along: l) d`,
what `at(under:)` reads at an instant — a solid, a frame, a point — read under the slide along `l`,
a `MotionDef::Translation` along a line or a `Joint` of ratio 0 along an axis, minted once per line
by `motions::slide` and marked `MotionE::about` as the turn is, so it holds nothing and adds no
unknown. It advances 360 of the drawing's units a turn, a degree for each unit: a placed solid's
length is its degree (`Sweep::Placed::along`), a carried point's is written as the roll it is
(`syntax::slide_roll`, over an unknown or a running number too, so a station stated so is a stated
carry) and read back as the length wherever the row is said (`syntax::slide_length`).  A number of
another dimension is E103 (`motions::slid`); `along:` beside `under:` or `seen_from:` is E001; and
`x` is slid from where it is drawn, whatever it rides on, as `x in f` is.  A row read under a line,
turned or slid, calls the motion by the line's name (`SourceMap::read_as`).  What a
reading makes is its source's kind, a point of anything a point (`l.p1`, `std.origin`, a frame's own:
`Walk::part_kind`; `slid_along::a_point_of_anything_is_slid`).  `tests/slid_along.rs`
is the gate.

`under:` names the frame of an operand that rides on none: naming one for a tool drawn riding is
refused (`motions::under_riding`, over `Sketch::drawn_carriers`, its points' paths alone) — what a
reading made rides on its observer and may still be read under another frame, a generating cut
indexed `under:` its blank's turn.  **What a reading makes rides on its observer**: a profile
generated in the plane, an envelope in space and a swept solid get `rides` of the `seen_from:`
frame's path (`generated::ride_on`) — the profile a rack cuts rides on the blank.  The parser
takes an envelope's, a meshing's and a solid's `under:` as optional (`Sweep::{Placed, Swept,
Rolled}::motion` is an `Option`).  `tests/frames.rs` holds the rack and the swept tool against
the same readings written `under:` (`a_rack_riding_its_frame_cuts_what_the_reading_under_it_cuts`,
`a_tool_riding_its_frame_is_placed_and_swept_as_under_it`) and the refusals
(`riding_refuses_what_it_cannot_mean`).

**What is made in a block is read as its frame sees it** ([0.336], `motions::seen`, `Seen`).  The
parser stamps a reading's declaration with the frames of the `in`s around it
(`Membership::stands`, put there by `stamp_frame` for a solid, an envelope and a meshing:
`Decl::reads_motion`), which the flattener scopes as it scopes a membership, an instance's own first;
they are who sees it, not where it is drawn, so nothing reads them as a path.  The observer is the
innermost with carriers.  Every reading asks `seen` for it, a region's face by the declaration whose
probe it is (`Probes::seen`, `elaborate::seen_by_blocks`), and what is made gets the block's path as
it gets a `seen_from:`'s.
- **A tool at rest** is read in a block as the inverse of the block's motion, where outside one it
  is refused for want of an `under:`.
- **`seen_from:` in a block** names the block's frame, the one thing, or a frame riding on it: a
  definition's own `seen_from: wheel`, its instance standing in a turning frame, keeps its cut
  (`a_definitions_own_cut_is_the_same_standing_in_a_moving_frame`).  Another is E080.
- **Refused**: a tool that rides as the block does (it stands still), a block whose frame has a
  value (a family's `sweep(sec over s)` drawn there reads none, and is as it was), a meshing whose
  first flank does not ride on the block's frame.
- **A frame the drawing moves** has no carrier, and whether it moves is known only once the drawing
  is followed: `motions::unseen` records a reading over a declared parameter in one's block
  (`SourceMap::unseen`), and `solid_diagnostics` refuses it, naming `seen_from:`, where
  `motion::moves` finds the frame moved
  (`followed_frames::what_is_made_in_the_couplers_block_says_it_is_not_seen_from_it`).
- **Slid along a line, or stood at a frame's value**, a solid is at no roll (`tool at(along: l) d`,
  `tool at f`), and is where it is outside a block (`what_is_at_no_roll_reads_no_block`).  A value
  is how far its own joint has moved ([0.332]) and no instant of the roll: `in blank { s := pin at
  arm }`, `arm` at 90° and `blank` stating no value, has the pin of (10, 0) at (0, 10), `blank`
  standing at rest, where `pin at(under: arm, seen_from: blank) 90deg` has it at (10, 0), the two
  turned alike.  In the block of a frame **with** a value it is refused, as a point is ([0.348],
  `a_block_that_has_a_value_refuses_a_solid_at_no_roll`).
- **A point read `under:` a frame** is read from the world in a block as outside one, and
  `reciprocal`, `Screw` and `claim over` make nothing there: each names its observer
  (`a_point_read_under_a_frame_in_a_block_is_the_worlds`).

`tests/seen_from_blocks.rs` holds each kind to the same reading written `seen_from:`, pose for pose
over the roll and riding on the same frames.

**A joint's axis runs the way it is held** ([0.173], #535): `std.motion`'s `turns`, `screws` and
`slides` write `l coincident(sense: same) f.axis` and `spins` `f.axis parallel(sense: same)
o.plane.normal`, so the joint's axis runs along its line from `p1` toward `p2`, along an axis its
own way, or out of the view — rows with that root alone (`K::LineOnAxisSensed`,
`K::AxisCoincidentSensed`, `K::Parallel3Sensed`), where through 0.172 the solve kept whatever sense
`Sketch::seed_joints` gave it.  `program::motions` reads a holding statement with a `sense:` as one
without.  `axis_sense::a_joints_axis_runs_the_way_its_line_does_whatever_its_start` is the gate.

**Joints in the solve** (stage 5): a joint's ratio or advance no `fix` states (`f turns(k) l`
over a declared unknown `k`, `program::motions` reading a `Tie` slot or none) stays a free
parameter of the frame's, seeded where its unknown is, and the motion node carries both as
`MotionE::numbers`.
The kind is still read off the holding statements: an axis on a line with its ratio unknown is a
turn.  `envelope::held::motion` puts the two numbers among the motion's columns past its axis's
(`held::Free`, encoded in a step's constants as where they start, one past, and whether the step
runs back), and `held::Step::numbers` reads them in place of the constants — so `CarriedPoint`,
the rates and the rate of a contact, `PointOnEnvelope` and its words, and `PointOnMeshing` hold
them as columns (`Meshing::new` reads the source's ratio off its parts).  `tests/jacobians.rs`
FD-checks every such row over the joints' columns
(`a_joints_free_numbers_agree_with_finite_differences`).  `a rolls(at: p, along: d) b` holds
the rate of `at` carried by `a` seen from `b`, at roll 0, to nothing along `d` — one row, the
other parts of the rate zero by construction for parallel or meeting shafts with `at` on the line
of centres.  `tests/frames.rs` is the gate: a pair's ratio solved from rolling against `−R/r`,
the centre distance solved from a stated ratio, a joint nothing holds reported free with its six
numbers.  A joint stating no number is no longer refused (E080 through 0.136).

**A frame that moves as a number runs is a frame read at a roll** (#366, [0.138]) — one notion,
wherever a frame moves.  `X coincident x at τ` ([0.140]; `X coincident(at: τ) x` through 0.139) is
`x` carried to the roll `τ` by what it rides on (seen from what `X` rides on, or from `seen_from:`),
or by the frame `under: m` names where `x` rides on none — the same reading as `t == τ`, one kind,
`CKind::CarriedPoint`, whose roll slot is read two ways (`Constraint::stated_roll`): **owned**, `t
== τ`, the relation's own unknown in degrees, a column, pinned or solved, which a rate runs over;
**stated**, `at: τ`, the text the statement wrote, worked out as a dimension is
(`Constraint::arg_kind` an angle, `expr::evaluate`), no unknown (`Sketch::add` allocates none), so
it may be written over a face family's running number and is read again at every station, and a free
variable it names is its twin's last column (`envelope::screw::Reading::At`, constants `[free, m, c,
steps…]`, the roll `m·a + c`).  Saying both is refused (`Written::assemble`).  At a stated roll a
point drawn in a plane is held where that plane sees it, two rows along the plane's axes
(`CarriedPointIn`, `program::reading`, as a relation in space has its kind in a view) — as many rows
as it has numbers.  A roll read where nothing rides and no frame is named is refused saying so
(`relations::riding_point`).

**A frame carried** is `n := base at τ` ([0.140]; `syntax::Decl::carried`, `at(under: m, seen_from:
g)` as on a point), the reading at an instant a frame's source makes of it — a solid's is a solid
placed, a point's a point held ([parameters.md](parameters.md)): the flattener writes it out where
it walks the body (`flatten::carried`) — three points drawn in `base` and held there (its origin and
ten along each axis), riding as `base` does; each carried to `τ` into a point riding on nothing; the
plane over the lines from the carried origin — so its carrier is found as a point's is, its `u`, `v`
and normal are `base`'s carried, and the source prints the one statement.  `under:` on a `base` that
rides is refused (`motions::under_riding`).  Before the solve each joint held to an axis is seeded
on it and each point carried to a stated roll where its motion carries it, round by round with the
planes placed over them (`Sketch::seed_joints`, `Sketch::seed_carried`, `program::place_planes`), so
a plane drawn over carried points stands along its lines however far round the roll is.

**A joint about a frame's own axis** (#366): `f turns(r) P.normal`, or `P.u`, holds
`f.axis` coincident with an axis no drawn line is — `Joint { axis }` — which the held steps read as
a turn (a slide, its ratio stated 0) about the joint's axis as the solve places it, its point and
its direction (`held::Step::Rotation { dir: true }`, codes 5 and 6), seeded where the axis it is
held to stands.  **The station words are frames whose value is written over `s`** (`std.stations`,
#391 S3 — a joint's value and `n := x in f`, drawn in a jointed frame, are
[parameters.md](parameters.md)'s): `Helix`'s screw about `base.normal` (`advance: pitch`) stands
at `360deg · turns · s`, `n` is `base` drawn in it, and `axial` is `n` drawn in a quarter turn
about its `u`; `OnHelix` is `base` drawn in a screw about `base.u` standing at the helix's start,
then in the helix's screw; `Twisted`'s point is `reach` along `n.u` drawn in a turn in `n` about
its origin standing at `twist · s` (`spins`, `CarriedPointIn`) — no `cos`/`sin` of a running
number and no geometry drawn to hold an axis.  Each lowers to the reading at an instant it was
written as through [0.140], row for row.  A family a station so carried sweeps is
its motion's sweep ([generating.md](generating.md)).  The gates: `tests/carried_frame.rs` (frames,
points and the station words against `Family::at` and their closed forms to `EXACT`, a roll owned
and stated read alike, a frame carried by what its source rides on), `jacobians.rs`'s
`carried_at_rows_agree_with_finite_differences` (a joint about a plane's normal among them).

**A frame driven by a parameter** (#391 S5): a jointed frame whose value reads a declared
parameter stands where its joint carries it at the law's value of the roll, for every reading of
its motion over the roll — the joint's node and a `MotionDef::Driven` beside it, `x in f` reading
the one and every other reading the other; a relation the solve holds reads a drive only as a
point carried to a roll and its rate, the law carried in the row's constants (#398 G,
[parameters.md](parameters.md)).

**Drawn in a frame with a value** (#398 B, [0.145]): what a valued frame's `in` block draws
stands where the value puts it — the planes it draws in read as those planes drawn in the frame
(`flatten::valued`, a twin `P in f` per plane), so it rides on the valued frame no more; the rules
are [parameters.md](parameters.md)'s.  **A frame declared in such a block** (#823, [0.207]) rides
on it no more either: a planet in its carrier, its joint about the pin the carrier's block draws
where the value puts it, its own block drawn in the carrier's twins and riding on the planet — or,
the planet valued too, in twins of those, `(P in carrier) in planet` (`tests/epicyclic.rs`).  An
instance called in such a block reads the planes it is handed, and the `std` its body names, as the
values carry them (#1866, `tests/called_in_valued_frames.rs`).

**A frame along a path** (#398 C, [0.145]): a joint held along a path, `g coincident f.axis`
(`std.stations.Along`, `std.stations.AlongFrenet`, each making the frame `f` it holds), is no turn
about a line but `MotionDef::Guided`, its pose read off the path after the solve (`motion::guide::read`, the kernel's `trajectory::Along`) —
the rotation-minimising frame for ratio 0, the path's own for ratio 1, from where the frame is
drawn. The path may be a named chain of lines and arcs, or a line given as a path (#880). What is
drawn in it rides on it, and a face so drawn is swept as a declared parameter runs; a
row reads no such motion.  The rules are [parameters.md](parameters.md)'s.

**Not built in stage 4**: the app offers only planar frames as places to draw (a spatial chart is
drawn in text), and the printer writes no `in` blocks of its own, so the plan's "jointed frame
outermost" is the author's order.
