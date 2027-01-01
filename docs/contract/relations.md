# Relations: operators, chains, sides and ordinates

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch
`constraints::infix_op`/`prefix_op`, `Written`, chains, or add a relation word. An issue number (#n)
or a spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a rule
came from.

- **Which way is a word, not a sign** (Solvent §9.2, §9.4; issue #48, item 4).  A distance measured
  *from a line* (`PointLineDistance`, `ParallelDistance`) is a **magnitude**: its kernel is `|g| −
  d` (`kernels::point_line_magnitude`, degree 1 — **not** the squared form, whose gradient vanishes
  at `distance(0)`), both sides are solutions, and the seed picks.  `side: left|right` pins one, and
  then the *signed* kernel runs with the word's sign. `CKind::side_words` is the one table of words
  and signs (`left`: +1 of a line).  A negative magnitude is E040 **by value**,
  so `p distance(-hw) axis` is refused, and **a station is held to it too** (#630,
  `follow::negative`): a magnitude read off a running number that comes to less than nothing there
  (a side of `20mm * (1 - s)` past `s = 1`) refuses the station, where its row would square the sign
  away (`tests/face_family.rs`).  Where a sign is arithmetic, use a signed datum ordinate. The
  run, the rise and the directed angle are signed, and no word says the sign again ([0.395], #76):
  `along: right|left|up|down`, those words in `level(…)` and `sense:` beside an angle's number are
  E040, each naming the statement to write (`constraints::RETIRED`, `Written::assemble`; gate
  `refusals::a_run_and_a_turn_are_signed`).  `sense:` stays where no number has a sign: a quarter turn, two
  angles made equal, two directions made parallel.  An axis or a line may be called by those words.
  A line's tangency to a round names its side the same way ([0.361]): with no
  `side:` it is `|g| − r` (`TangentLineCircleMagnitude`, and `TangentLineCircle3Magnitude` in space;
  the plan reads the side drawn, `Constraint::drawn_side`), where the side was `left` by default.  A
  tool that states one with none says the side it is drawn on (`on_drawn_side`), so what the page
  writes has its `side:`; `tests/radius_sign.rs` is the gate.  `io::dimension_text` draws the number the statement **makes**.  A component
  takes a side as `Ty::Side` — a word in `Scope::sides`, never a ±1 in `vals`.  `cgraph`'s PL edge
  asks `Constraint::signed_gap`: the word where pinned, the *pose* where not. `tests/refusals.rs` is
  the gate.  The JSON of a sketch holds the word too, and a number in a word's place is refused with
  the word it meant ([0.393], #76; `io::a_number_where_a_word_goes_is_refused`).
- **A distance the drawing finds is a length** ([0.260]).  Between two points, over an unknown,
  `distance` is the specification's own row, `|p − q| − d` (`kernels::distance_found`,
  `distance3_found`, degree 1), **not** the squared form the stated one takes: `|p − q|² = d²` holds
  at `−d` too, so the length came out negative by its hint, and what else read it — an ordinate, a
  bound — read a number no distance is.  A stated `d` is refused negative where it is written, and
  keeps the squared row; so does a traced body's (`distance_free`), whose number is given at each
  reading and never found.  A drawing met only by a negative length does not solve, and the distance
  is named, with the number the solve meets it at (`diagnose::negative`, in
  `Diagnosis::out_of_reach`): found by solving a copy over `−d`, and said only where the drawing as
  written does not solve from that answer with the sign turned, since a length another start finds
  is no conflict.  `tests/found_distance.rs` is the gate.
- **A perpendicular says which way the same way** ([0.163], #497).  `perpendicular` between two
  lines takes `sense: ccw|cw` (`CKind::Perpendicular`'s third slot, in `side_words`); unsaid it
  is the square either way (`K::Perpendicular`), said it is `angle`'s kernel at `±π/2`
  (`Constraint::kernel`, `own_consts_on`), one root and a gradient where the lines start as one.
  No number, so no dimension and no callout.  A sided pair is not `commutative` (swapped, it is
  its mirror), so `compare::matches` swaps only unsided ones; in space it is E040 at the key
  (`reading::in_space`, `Written::assemble` between axes), its message naming `about:` (below).
  `std.Turned` states its turn so.  `tests/angle_and_arc_words.rs` and
  `coordinates::a_turned_frame_keeps_its_handedness_however_far_its_datum_turns` are the gates.
- **A direction says which way it runs** ([0.173], #535).  `parallel` (`Parallel`, `Parallel3`)
  and `coincident` between a line and an axis or two axes (`LineOnAxis`, `AxisCoincident`) take
  `sense: same|opposite` as their third slot, in `side_words`; unsaid each holds either way.  In
  a plane a sensed `parallel` is `angle`'s kernel at 0 or π; in space each is its own kernel
  (`K::Parallel3Sensed`, `K::AxisCoincidentSensed`, `K::LineOnAxisSensed`, `kernels::turn_onto`):
  the turn carrying the first direction onto the second, axis times angle, across the first —
  of size π where the two run the other way, so that pose is no root (a smooth two-row residual
  over the sphere has an even number of roots; this one has a seam there instead) — its sign the
  last constant (`Constraint::consts_on`).  Alike or apart is the same statement swapped, so
  `compare::matches` swaps them (only a sided `perpendicular` is held to one order); the word
  carries into space (`reading::in_space`) and through a copy (`graft`).  Exactly the other way
  round no turn's axis is defined, and the row reads π along `e₁` less the cross product over the
  lengths: a residual with a gradient a step leaves that pose by.  **The rule:** an axis the
  language holds to a direction unasked runs its way — `axes_along`'s intrinsic row and `std.motion`'s
  joint words are sensed `same`.  No number, so no dimension and no callout.
  `tests/axis_sense.rs` is the gate, the kernels' rows in `jacobians.rs`.
- **Two lines `coincident` are on one endless line** ([0.311], #904).  `a coincident b` is
  `LineOnLine` (`LineOnLine3` across views): both ends of `b` on `a`'s infinite extension, a
  `PointOnLine`'s rows for each, so either may run either way, be any length and touch the other or
  not; there is no `sense:`.  Lines that share an end point state the far end alone, a
  `PointOnLine` (`program::relations::joined`), the shared one's row being identically zero.  It
  reads `a` by its direction (`direction_lines`; `b`'s ends are held to `a`'s line whatever `b`'s
  length), adds no number and no callout, and is
  `commutative`.  `tests/collinear.rs` is the gate, the kernels' rows in `jacobians.rs`.
- **A turn is read about an axis named** ([0.174], #558).  `angle(θ, about: a)` is
  `CKind::AngleAbout` (`l1, l2, about, theta, sense`) and `perpendicular(sense:, about: a)`
  `CKind::PerpendicularAbout` (`l1, l2, about, sense`), settled by `infix_op` where `about:` is
  written over two directions; the parser reads the key's value as a reference.  One kernel,
  `kernels::angle_about` (degree 0, its free twin `angle_about_free`): `wrap(atan2(â·(d₁ × d₂),
  d₁ₚ·d₂ₚ) − θ)` over the shadows square to `â`, the plane's `angle_gap` about any axis, one root,
  its cut at θ + π; the perpendicular's θ is `±π/2` (`own_consts_on`), no number, so no dimension
  and no callout, and the angle is drawn by no view (`undrawn!`).  A shadow under `MIN_LINE_LEN`
  reads the half turn, never a NaN, so neither kind reads a line by direction (`direction_lines`).
  Columns are the two directions and the axis, a line's ends lifted.  In a plane
  (`reading::about_axis`) two lines drawn there turn about its normal: `about: P.normal` is the
  plane's own `Angle` or sided `Perpendicular`, and any other axis E040 at the key, as are a
  perpendicular about an axis with no `sense:`; `about:` on another word is `assemble`'s "takes no
  `about`".  Neither kind is `commutative` (swapped, each is its mirror); `graft` and the file
  carry the axis as any entity slot, and `print` writes `about:` last.  `tests/angle_about.rs` is
  the gate, the kernels' rows in `jacobians.rs`.
- **`side:` beside `at:` is an orientation** ([0.312], #904).  `l tangent(at: p1, side: left) c` is
  flattened to two statements (`flatten/expand.rs`'s `turned`): the tangency at the end, its one
  row, and `ccw(l.p1, l.p2, c.center)`, the line's ends swapped for `right`, under the statement's
  own span — so it is a stated root like any `ccw`, in a component, a block or a traced body, and
  the row is not the signed one, which at a point held on the round is a double root.  The model
  holds no slot for it. A claim with both is E040 at `side`.  `tests/tangent_side.rs` is the gate.
- **A selector says what it means, or it is refused** (Solvent §9.2). `CKind::words(slot)` is the
  vocabulary a `Str` slot takes (`at: start|end`, `at: p1|p2`) and `constraints::ALONG` the one
  table `along:` is read by (choice and message).  A key naming no slot, a word outside a slot's
  set, and a bad `along:` (e.g. `along: z`) are all E040 **at the key** (`Written::key_span`), never
  silently dropped or misread; `report::registry_json` publishes each slot's words.
  `tests/refusals.rs` is the gate.  `along:` also takes a reference (an axis, a line): see the
  ordinate below.
- **An ordinate is one kind along any direction, and `level` its zero**
  ([plan](../ordinate-plan.md), Solvent [0.46]).  `a distance(d, along: t) b` is `CKind::Ordinate`,
  `(q − p)·t̂ − d`, signed along `t`; `a level(t) b` is `CKind::Level`, no number, no callout (the
  direction positional, as `symmetry(l)`'s line).  Slots `(p, q, t: SpecKind::Along, [d], along:
  Str, form: Int)`: `t` an axis, a line, or a plane standing for its normal (only via the word
  `n`); the word (`constraints::ALONG`, `Toward`) keeps the spelling and the sign
  (`right`/`left`/`up`/`down`), and `infer_entity` reads a page word's axis off the view both points
  are drawn in (none in a planeless sketch: refused).  **One vocabulary for a view's directions**
  (#268, Solvent [0.92]): a view is a plane, so `u` and `v` are the plane at hand's — the plane
  operand's against one, else the shared view's (`Toward::in_view`; `against_plane` tells the two
  apart once rewritten, and from a view's own origin they are one ordinate) — and `right`/`up`
  are the same two with the sign said.  `x` and `y` are retired (`constraints::RETIRED`): no longer
  words, so a scope's `x` is a reference, and one naming nothing is E040 at the key saying what it
  became (`no_direction`).  `form` (`OrdinateForm`: `PageU`, `PageV`,
  `InView`, `Space`, `CoordU`/`CoordV` — from a view's own origin, the point's one coordinate, the
  radius kernel's one column — and `FrameU`/`FrameV`/`FrameN` — a plane's own word from its origin
  for a point drawn elsewhere, over the plane's columns, so `v` is its frame's `v̂`, square to `u`,
  which an axis `P.v` written outright need not be) is set by `Sketch::add_quiet` from `constraints::ordinate_form` and picks the
  kernel (`Constraint::kernel`; the run and the rise keep their constant-Jacobian kernels,
  `K::OrdinateU`/`V`); `Constraint::reads_space` asks it where `CKind::spatial` would.
  The plane forms (`q distance(d, along: u) P`) are rewritten from `P.origin` along `P.u` in
  `program::relations::ordinate_operands`, which also refuses a plane as a direction and `n` with no
  plane operand. A word that also names a line or an axis where it is written is refused
  (`flatten::resolve::shadowed`): the file's own in the file's statements, and [0.365] a component's
  or a word's own in its body, a formal typed `line` or `axis` among them whatever a call gives it
  (`a_direction_word_that_names_a_components_own_direction_is_refused`). A file's is never read in a
  component's or a word's body, which cannot see it (#1580,
  `a_line_named_for_a_direction_word_reaches_no_text_the_file_uses`). An ordinate's number
  is a dimension whatever it comes to, a literal zero as much as a name for one or `(x0 + x1) / 2` (Solvent
  [0.188]: through 0.187 the literal was E040, naming the level, so a component placing a point
  by its ordinates had to branch on each being zero); `a horizontal b`
  is `std.place`'s word for `level(v)`, and `horizontal l` for a level of the line's ends (`use
  std.place (horizontal)`, §9.9; #1926).  **`Level` is the one kind of both**: its kernels are
  `horizontal` and `vertical` in the view's `v` and `u`, and the constraint graph reads its
  direction off the line that joins the two points where one is drawn (`cgraph::build`).
  `midpoint` is not `coincident(t == 0.5)`: its row is twice as long, which moves the pose a
  drawing with freedom left settles at, so it stays a kind.  The printer
  (`print::ordinate_text`) spells each case back.  `tests/ordinate.rs` is the gate.

- **`distance` relates two things; `length` measures one** (#269, Solvent 0.90).  A path's
  length is `length(d) g` for every kind of path: `prefix_op` settles `("length", Line)` to
  `Distance` between the line's own ends (`Written::assemble` expands the one operand to its
  `p1`/`p2`), and an arc, a spline and a free curve to `ArcLength`, `SplineLength` and
  `CurveLength` — so a word over `g: path` states `length(L) g` whatever it is given.  The prefix
  `distance(d) l` is retired: `constraints::retired_prefix` keeps it a prefix word to the grammar
  (`prefix_word`, so a statement or a chain link written that way still parses, and
  `builtin_word`, so no definition takes it) and `program::settle` refuses it (E040) naming
  `length(…)` and not the operand, which in a block's copy is a minted name.  The infix `a distance(d) b` is unchanged.  `tests/refusals.rs` and
  `tests/tangent_at.rs` (`length_of_any_path`) are the gate.

- **A word a file defines stands in a chain as the language's do** ([0.408], #1926).  The words a
  file may write bare — those it defines, each with its fixity, and the names its `use` lines read —
  are read off its tokens once (`syntax::words::Words`), and the parser's lookaheads (`chain_starts`,
  `joint_words`, `link`) and the colouring ask that one answer: `leads`, a word before the element
  it states something of, and `defined_joint`, one at a joint.  The parser resolves nothing past
  that: after a joint's marker or word and before an element, an imported word of one operand and
  one of two are the same text, so the statement is read as the link's own word and listed with the
  link before it (`Program::unsettled`), and `Program::settle_words`, which `modules::link` ends
  with, makes it the joint's where only an infix word of that name is found.  Both leave the `->`
  when taken out, so both are `Chained::Prefix`; a word with no marker before such a one is
  `Fall::Stuck`.  A word nothing defines is read by its place alone, before an element or in its
  parentheses, so it is E102 there and no syntax error.  `Plate(face(…))` at a statement's start is
  a call (`P::call_of_a_link`).  `tests/words_in_chains.rs` is the gate.
- **Every constraint is written as a prefix or an infix operator** (Solvent §9.2); `name(args…)`
  is retired.  `radius(25) c`, `p1 distance(80) p2`, `horizontal l`, `fix((0, 0)) p`,
  `a symmetry(l) b` — the word, its one or two operands, and everything else in the parentheses on the word: the
  number, a selector (`side: -1`, `at: start`, `along: u`), a third entity, a pin (`t == 0.4`).
  A *seed* for an owned slot stays the trailing `hint(t: 0.4)`, where every seed is.
  **A pin and a seed are one `OpArg::Slot { key: Name, arg: Arg }`** — the word is the only
  difference (as separate variants a pin lost its expression, a key naming no slot filled any
  `Param` slot, and `write_written` disagreed with `operator_text`).  The value is
  **`syntax::Arg` and not a second encoding of it**: `assemble` hands it straight on, and
  `flatten::settle_arg` is the one walk that reads a component's parameters out of an argument.
  `Written::assemble` matches the key against the spec; an unknown one is an E040 **at the key's
  own span**, so the key is a `Name`, `assemble` returns a `Result` and `settle` carries a `Span`
  beside its message, in `program.rs`'s `(Span, String)` order.  `syntax::slot_text` is the one
  place a slot is spelled, read by both printers, as `hint_of` is for the clause around it.
  **The shape is the library's**: every user-facing kind has one or two entity slots, always first
  in spec order, with `Symmetric` the single three-slot exception.  Several kinds share a word —
  **`coincident` is twenty-one kinds, `distance` nine, `tangent` fifteen** (twins in space included; a set's uses besides).  **Over an envelope in space** (#283, [0.90]) a point
  is `coincident`, and at a point held there a line or an axis `tangent` or `perpendicular`, a
  plane `tangent` and a circle or arc `curvature` — each a `Rate` of the contact, its word
  `in_plane`, `normal`, `plane` or `curvature` (#365; `settle` reads which from the word and the
  operands): the parser reads `at:` after `perpendicular` and `curvature` as a point, as after
  `tangent` (`op_args`), and `settle` names the envelope first whatever was written first
  (`curve_last`, the symmetric swap).  **On a meshing** (#283, [0.94]) a point is
  `coincident` (`PointOnMeshing`), its phase and lag slots pinned by `t ==` and `lag ==`; at a
  point held there (#345, [0.112]) a line or an axis is `perpendicular` (the common normal) or
  `tangent` (the path of contact, the point's rate along the phase) — a `Rate`, `normal` or
  `tangent` (#365) — `(Meshing, Line | Axis)` with `at:` a point, the meshing named first whatever
  was written first.  A rate shares the first of the holding contact's unknowns, the phase
  (`Constraint::tangent_at`, `holds_on`, `share_place`), and reads the rest as columns
  (`rate_contact`); one at a point no contact holds is E040 naming the statement (`tangents_at`).
  **A motion is an operand** (#326, [0.105]): `SpecKind::Motion`, the slot a motion fills — of a
  point it carries, below.  Its twist has no words of its own (#365, [0.130]): `reciprocal` and
  `screw` are the standard library's, rates of carried points (`L reciprocal m`,
  `std.motion.Screw(isa, m)`), so neither is an `OPERATORS` word any more, and `std.motion` may
  define them. **The rate of a contact** (#365, [0.130]): `CKind::Rate`, slots `(on: Carrier, to:
  Against, at: Point, t: Param, over: Str, word: Str)`, and `CKind::RateDistance` (`on`, `along:
  Direction`, `at`, `d: Length`, `t`, `over`) — every statement at a point a contact holds, its word
  what of the contact's frame it holds (curves.md's "The rate of a contact"): `rate(p over t)
  parallel l` / `perpendicular l`, and `rate(X over t) distance(d, along: l)`; `g tangent(at: m) l`
  of a spline, a curve, a meshing or a traced curve (`tangent`), of a traced surface or an envelope
  (`in_plane`); `S perpendicular(at: p) l` of a surface or a meshing (`normal`); `S tangent(at: p)
  P` (`plane`); `S curvature(at: p) k` (`curvature`).  `infix_op` settles every such `at:` word to
  `Rate` and `settle` fills its word and `over` from the word written and the operands
  (`relations::traced_contact` turns a traced surface's `tangent` into `in_plane` and refuses a
  curve's surface words); `settle_rate` lowers a written relation one of whose rates the flattener
  marked a slot (`RateOf::slot`), before any word table: one rate, of a point, the other operand a
  line or an axis; `parallel` and `perpendicular` with two operands, `distance` with one and
  `along:`; anything else E040.  `on`, the carrier — a spline, a curve, a traced body, a meshing,
  an envelope, or the motion of `X coincident(under: m)` (`SpecKind::Carrier`) — is inferred
  (`infers_arg`) at `constraints::seed_omitted` from the contacts holding the point that own a
  slot by that name (`infer::rate_carriers`): none is E061 ("`s` is no formal here, and no
  contact holding …"), two E061 naming both.  `t` is the contact's first unknown, shared through
  `tangent_at`/`share_place` ([3] of `Rate`, [4] of `RateDistance`; `holds_on` hands a
  `CarriedPoint`'s roll too), so a rate is claimable (`CKind::claimable`).  `validate`
  (`infer::validate_rate`) refuses a word the source has no frame for (a curve's normal, an
  envelope's rate), an `over` other than the contact's slot (a traced surface's `u` or `s`), what it
  is held against of the wrong kind (`SpecKind::Against`: a line or an axis, a plane for `plane`, a
  circle drawn in a plane for `curvature`), and in a view a line drawn elsewhere.  Neither is drawn
  (`undrawn!`); `program::reading` leaves its operands where they stand.
  `tests/rate_of_contact.rs`, `jacobians`, `held_envelopes`, `traced`, `meshing` and
  `tests/phillips.rs` are the gate.
  **A point as a moving frame sees it** ([0.106]) is `coincident` between two points with a motion
  `under:` (`CKind::CarriedPoint`, `(Point, Point)` with the selector: the parser reads `under:` as
  a reference, `op_args`), slots `(p, q, under: Motion, t: Param)`, `t` in degrees; `Reading::
  Carried`, three rows `X − Pose(t)·x` over both lifts, the roll and the motion's axes, reading
  any motion `held::Moving::of_any` reads — a turn about a point of a view too (`Step::Turn`: the
  centre's lift and the view's two axes, the axis their cross), which an envelope in space still
  refuses (`Moving::of`).  `tests/carried.rs` is the gate (the epicycloid against its closed form
  and the planar envelope, a screw's helix in space).  **At a stated roll** ([0.138], #366):
  `X coincident x at τ` ([0.140]; `coincident(at: τ)` through 0.139) — the parser reads the
  number after `at` as the relation's own (`P::coincident_at`, `P::instant`, `OpArg::Dim`), and
  `Written::assemble` puts it in the same kind's roll slot (`CKind::roll_slot`)
  as text, the slot `t` names no unknown then (`Constraint::stated_roll`): read as an angle, re-read
  where a held number is (a face family's station) and free where it names an unknown, undrawn
  (`undrawn!`); `t ==` and `at` together are the slot given twice.  At a stated roll a first point
  drawn in a plane is `CarriedPointIn` (`reading::in_space`).  Both print the `at` after the
  operand, the frames on it (`print::instant_text`, `operator_text`).  What a frame that moves is
  ([frames.md](frames.md)).
  **A solid is an operand** (#345 S3, [0.115]): `flank regular(>= m, by: tool) blank` is `CKind::RegularWithin`, `(Envelope, Solid)`, slots
  `(flank: Envelope, blank: Solid, by: Solid, margin: Ratio)` — `SpecKind::Solid` the first solid
  slot (`kind_matches`, `is_entity`), `SpecKind::Ratio` the first number with no unit (a
  dimension, `Dim::SCALAR`, so `assemble` puts the bare number there and `bounded` prints its
  bound; the bindings' `DIMENSION_KINDS` carry it).  It is written between its operands as
  every infix word is ([0.245]); `within` before the blank, the spelling through 0.244, is refused naming this one
  (`P::retired_within`), and the printer writes the tool `by:` its key as `at:` is
  (`operator_text`).  No number written is the bound `>= 0` (`constrain`).  It reads
  region solids' terms, which exist once the solids are built and read unknowns bound once the
  expressions are: `constraints::reads_regions` defers such a statement, and the elaborator states
  it after `expressions` (`regions_read`), working out its number there (`expr::set_dimension`,
  its spelling kept) and refusing a number that reads an unknown.  It is a bound that **steers
  nothing** (`CKind::steers`, solver.md).  Not a dimension drawn (`undrawn!`).  `tests/regular.rs`
  is the gate.
  **A point carried by a map** (#357, [0.117]) is `q mapped(from -> a, to -> b, third -> c) p`:
  `CKind::Mapped`, slots `(q, p, from, a, to, b, third, c)`, and with two pairs
  `CKind::MappedSimilar`, `(q, p, from, a, to, b, mirror: Bool)`.  The pairs are new syntax for a
  relation word and **no new `OpArg`**: `op_args` reads each `x -> y` as two unlabelled
  `OpArg::Ent`, source first, so every walk that rewrites a reference (a component's prefix, a
  block's copy) carries them unchanged; `program::relations::mapped_pairs` counts them (two or
  three, `mirror:` only with two, E040 at the word or the key) and hands the count to `infix_op`
  as the selector `pairs`, which picks the kind.  `written_parts` (`pairs: true` for the word) and
  `operator_text` join each two back with ` -> `, and leave `mirror: false` unsaid.  Kernels
  `mapped` (16 columns) and `mapped_similar` (12, its constant the turn's sign) take **the
  source points as columns**: `(i, j)` is Cramer's rule in the source frame (the similarity's the
  projection on `to − from` and its quarter turn), so the rows are rational and exact wherever the
  frame stands, held or solved — a station's held profile drops out of the Jacobian as any held
  column does, and no held number is read.  **Each side is read in its own plane**
  (`reading::mapped_planes`, E062 naming the side; `CKind::map_sides` is the one table of which
  slot is which side, read there and by `validate`): every column is a point's page coordinate, the
  targets' in theirs and the source's in its, which is how a profile drawn in `std.front` is
  carried into a station's plane; a map between points in space is not said.  A source frame held
  in a line, or two of its points one, is E061 naming them (`constraints::validate`); one the
  solve moves reads NaN there.  No number, so `undrawn!`.  `tests/mapped.rs` is the gate (a
  triangle's centroid to the image's, the similarity and the mirror against closed forms, the
  printer, the refusals), with `jacobians.rs`'s three rows.  **A circle carried by a
  similarity** ([0.118]) is `k mapped(from -> a, to -> b) disc` over two circles:
  `CKind::MappedCircle`, `(k, from_k, from, a, to, b, mirror)`, kernel `mapped_circle` — the
  centre's two rows and `r₂ − r·|b − a| / |to − from|`; three pairs are E040 at the word (an
  ellipse, `settle`).  What a face carried whole makes of its circles (`solids.md`).
  **What a word means is the kinds of its operands, and a name does not carry its kind until
  elaboration** — so the parser resolves *nothing*: it produces a `syntax::Written` and
  `program::settle` turns it into a `CKind` plus arguments in spec order, through
  `constraints::infix_op` / `prefix_op` and `Written::assemble`.  A **lone infix statement is a
  one-joint chain**.  `CKind::operator()` is the inverse and is matched exhaustively, so a new
  kind stops the build there; `syntax::operator_text` is the one printer, read by
  `write_relation` and `io::describe`.  **The surface word and the wire name are separate**: the
  registry goes on publishing snake_case `name`, which the binding and the JSON export key on,
  with `operator`/`fixity`/`operands` beside it — **the binding is untouched**.  `ccw` keeps a
  call (`Fixity::Call`, every operand in the parentheses): the predicate is about the *triangle*.
  It is the only spelling ([0.386], #76): `cw(a, b, c)`, which is `ccw(b, a, c)`, stays a call to the
  grammar (`constraints::retired_call`) and is refused at the word with that line in the document's
  own points (`P::retired_turn`), so nothing past the parser meets it; a record that turns clockwise
  is written with its first two points swapped (`report::orientation_text`, `program::lift`).
  `a_clockwise_call_is_refused_with_the_line_that_says_it` (`tests/orientation.rs`) is the gate.
  **The gauges and the orientation predicates are entries of the same table** (issue #47):
  `CKind::Fix` and `Ccw`, read by the one relation parser and settled by the word alone
  (`constraints::gauge_op`, before the operands' kinds are asked — which numbers `fix` holds is
  the entity's, and `ccw(a, b, c)` has no operand outside its parentheses).  They are
  **applied, not added**: `program::gauges::apply_gauge` marks the parameters fixed or records the root
  choice, `constrain` returns no id, and no `Constraint` is one — so they are not in `ALL_KINDS`,
  the registry never publishes them, and `CKind::gauge` is the question every table that would
  reach for a kernel asks first.  A `claim` on one is refused (E040): a gauge adds no row.
  **A `fix` states what it holds** ([0.34]): `fix((0, 0)) p`, `fix(x == 5) p` (partial),
  `fix(r == 25) c`, `fix(half == 30deg) k`, `fix(dir == (0, 0, 1), origin == (0, 0, 0)) t` —
  pinned slots named by the entity's members (`EntKind::members`: `x`, `dir.x`, `origin.z`;
  `Fix`'s spec is their union; `apply_gauge` checks the kind's).  **A vector** ([0.45]) is `(a,
  b[, c])`: `OpArg::Vector` keeps it whole so `apply_gauge` refuses one shorter or longer than
  what it holds (a point in space is three, so `(0, 0)` cannot leave `z` free unsaid; a partial
  hold is by member); `Written::slots` expands it into member slots, and `hint_body` expands a
  seed's at parse.  Writers say each vector whole where all of it is given, else by member
  (`syntax::said`; `lift_gauge` writes a `Written` fix).  `o := (10mm, 20mm)` is a group of
  members `x`, `y` (`o.x`).  `ground`, `fix c.r` and a bare
  `fix p` are gone (`gauges::fix_spelling` refuses the others where written).  **A held number
  is its own seed**: fixes are applied once points have their places (`entities::places`), before
  `axes_along`, motions, envelopes and `settle_deferred` (`gauges::is_fix`), and
  `views::stand_axes` then stands each plane's free axes through its held origin, so no `hint`
  repeats a `fix`.  Holds and root choices are gathered (`gauges::Gauges`) and applied once
  all are in (`hold_all` after the fix pass, `choose_all` after phase 5's `branch`es): alike, one
  gauge; differing, E031 at each statement and nothing applied, so no order decides (#113).
  A root choice agreed is written to `Sketch::branches` (the plan's) **and**
  `Sketch::orientations` (the document's), the one a document solve holds the drawing to
  ([solver.md](solver.md): *a stated root choice is enforced*, #157).
  `commit_seeds` takes a held number out of a written clause (the whole clause
  where all are held) and writes it back when the hold goes.  `tests/seeds.rs::a_fix_is_its_own_seed`.
  `edit::reconcile` diffs holds per entity and field (`gauge_key`, `held_refs` over
  `program::holds`) and appends a statement built by `program::lift_gauge` with the numbers.  A
  number held by a `fix` that is no top-level statement of the root (a component's, or a
  word's body's: `f turns(2) l` holding the joint of a frame the root declared, #464) is
  recorded in `SourceMap::held_within` and left out (`holds_except`): it is said where it is, and never written again at the root.  A
  frame's holds are named by what it has (`Sketch::frame_members`: a joint alone is `ratio` and
  `advance`).  `tests/gauges.rs::a_hold_a_component_says_is_not_written_again_at_the_root`.  A
  root choice under a key no triple spells stays the
  `branch(KEY, ±1)` statement (`StmtKind::Branch`).
  Operand order carries meaning — `arc tangent line` is `TangentArcLine`, `line tangent circle`
  is `TangentLineCircle` — and an element keyword standing bare as an operand is a **name** ([0.239], #107): on either
  side of a joint no `->` threads, before a `.` or `[`, and after a prefix word or before a trailing
  clause where a formal of the definition around it is so called.  It resolves or is E101, saying
  how one is declared, and never mints.  One predicate over the tokens says so,
  `words::keyword_names`, asked by the parser's `link` and by the colouring.  Only a formal may bear
  such a word: a declaration may not (`spline_follower.sv`'s spline is `cam`, not `curve`).
  `anonymous::a_keyword_as_an_operand_reads_the_formal_it_names`,
  `anonymous::a_keyword_that_names_nothing_is_refused_and_a_declared_one_is_not`.
- A **chain** (Solvent §6.6) is parser-level sugar and nothing else: `horizontal line bottom(b1,
  b2) -> tangent arc a(center: c) hint(r: r) -> tangent …` desugars in `syntax.rs` into the
  ordinary statements it stands for — a prefix word (any `CKind` whose spec is one entity slot)
  becomes that unary relation, and a joint's word the relation between its two neighbours:
  `tangent` maps per pair of kinds, and any binary `CKind` (`perpendicular`, `equal_length`, …)
  is an infix spelling of itself, type-checked against the pair.  No other module knows chains.
  **Threading is a statement, not an inference** (issue #31): the `->` marker on a joint says
  its two links share a boundary point, threaded left-to-right (`p1 → p2`; `start → end`, CCW),
  and its absence says they do not — `->` alone is the plain corner (`to` is retired into it),
  `-> tangent` a corner also tangent there, and a bare word states the relation and welds nothing.
  A joint may state *several* relations (`-> equal angle(30deg)`), its marker once and before them
  — one after them is refused with what to write ([0.338], #76, `Parser::second_marker`,
  `chain::a_joints_marker_stands_once_before_its_words`); the run ends at the first word opening the next link, so fixity sorts them.  A doomed word
  splices out where it stands (`Chained::Member`); for a whole joint doomed at once each member
  carries the joint's written word count and one-word doom (`of`, `fall`, `out_of`) and
  `edit::doomed_splices` composes the single splice for `remove` and `reconcile` alike, and
  `remove` refuses a doom set whose splices leave text that no longer parses.
  A trailing placement attaches to the line's **one** relation and is refused on a line stating
  several; where none is written the parser records the spot (`place_span`, an empty span), so
  callout writeback splices where the parser said and re-derives nothing.
  **`-> tangent` runs on** (0.273): the walk leaves one link in the direction it enters the next.
  A tangency at a point holds at a cusp too, and the seeds chose between them: seven of the
  shipped examples doubled back once their hints were taken out.  Which way each link is walked is
  the chain's to know, so the joint says it, in a row with one root: the turn from one link's
  direction onto the other's, nil where the walk runs on and half a turn at the cusp, its cut.
  `CKind::RunsOn` is a line and an arc in one plane, `RunsOn3` the same out of the arc's plane,
  and `TangentArcsAt` two arcs.  `RunsOn`'s is the turn times the radius, a length that closes with
  the arc: a corner round may vanish at a loft's end, where an angle asked for its point closer
  than a coordinate is rounded.  Not a stated orientation (`Sketch::orientations`): steering
  carries one point at a time and a few in all, and `rect_fillets_under` with no hint starts six
  joints doubled back.  **An outline that loops at a round is said** (W123): a side shorter than
  the rounds at its ends is met by turning each through 270°, true to every statement and seldom
  what was meant.  `solid::arcs_looped` reads, at the solved pose, each arc joined so to a line at
  both ends that turns more than half a turn, its two lines crossing within their lengths — the
  turn alone would take in a teardrop's nose and a belt's pulley — and `solid_diagnostics` says it
  at the arc's statement (`runs_on::an_outline_that_loops_at_a_round_is_said`).  A loop whose lines
  are too short to cross is not said.  The parser and `flatten::threads` write the at-form as before
  (`TangentArcLine`, `TangentLineCircleAt`), and `program::relations::across_views` lowers it
  where `Stmt::chained` says the statement is a joint (`Chained::threads`) — so an infix
  `k tangent(at: end) l` leaves both roots, as does `j tangent(at: end) k` of two arcs, which a
  joint makes `TangentArcsAt` (`relations::arcs_run_on`).  The kinds name the line's end, which says which link is walked first,
  so a drawing written back as source writes the joint (`syntax::operator_text`), never the infix.
  A line of no length holds the row, as it does `tangent_arc_line`'s (`direction_lines`): a
  section's flat may vanish at a loft's end, and `solve::collapsed` refuses one in a drawing.  A
  drag through the turn-back point stops there.  `tests/runs_on.rs`.
  At a threaded joint the shared point is named by exactly one side (or both, in agreement — or
  an arc with both ends written names it as its end, entered there, or as its start, left there:
  walked end to start, [0.129], `solids.md`), so a threaded `tangent` always desugars to the regular At-form (`TangentArcLine`/
  `TangentLineCircleAt`, lowered to `RunsOn`; `TangentArcsAt` between arcs; `Parallel` between
  lines) — never the bare pair, rank-deficient at
  every solution; `at:` is only supplied by a threaded joint, and an *unthreaded* `tangent` is the
  plain pair, correct exactly when the two are separate.  At a corner with a name-link the
  declared side names the shared point (`(t := line(p3, k.start)) -> tangent k`;
  `follow_building` resolves such a child when the entity's kind builds later).  Only lines and
  arcs are threaded.  `equal` is the second polymorphic word (`syntax::equal_kind`): length
  between lines, radius between circles/arcs; `Relation::poly` carries it and
  `program::constrain` settles it once the entities resolve, **before** reading the spec.  Each
  desugared statement keeps its own id and a span into the chain's text.
  **How a statement is spelled is recorded, never sniffed back out of the characters**:
  `Stmt::chained` is a `Chained` (`No`/`Link`/`Prefix`/`Joint`/`Infix`/`Member`/`Stuck`/`Close`)
  and `edit::doom_splice` matches on it — a doomed threaded joint steps down to `->`, a doomed
  unthreaded joint becomes a statement break (inside a closed chain there is no safe break:
  `Stuck`, refused), a doomed prefix word goes where it stands, and a link has *no* splice, which
  is how deleting one is refused.  Which slots a chain threads is `EntKind::ends()` in `model.rs`,
  exhaustive, so a new kind with ends stops the build.  A line ending in a joint continues its
  chain onto the next — **save a word the document declares as a name** (`level := point`),
  bare and last on its line after another joint's word: it is that joint's right operand
  (`words::named_at_line_end`, asked by the joint's words and by the colouring alike;
  `tests/word_names.rs`, #904 / `shaft_drive` finding 21).  `-> close` seals a loop, and a
  `close` with no marker is an error.
  The colouring asks `opens_link` — the *same* predicate `chain_starts` asks.  Both reach it
  through `past_args`, the lookahead **stepping over the operator's own parentheses**, returning
  an **index** (like `past_ref`) since callers ask both what word is there and whether the line
  ends there.  A bare name in an argument list (followed by `,` or `)`) stays untinted.  It runs
  per keystroke: put the pointer test before the registry lookup (`chain_kind` allocates), and
  `tint_word` computes the lookahead only in the arm that reads it.
  **A block body may end mid-joint** (issue #38): a *threaded* trailing joint at the body's `}`
  threads onto the next copy's first link — every pair in a `cycle` (`cycle 4 { (s := line) ->
  perpendicular equal }` is the square), all but the last in a `repeat`.  Recorded as
  `Block::joint` (an `OpenJoint`), its word statements minted through `joint_relation` with the
  right operand `next.<leaf>`, which `flatten::lookup`'s `next` arm resolves under the block's
  `cyc` (a `repeat` body still may not say `next`).  The weld is the flattener's (`weld`/`fill`):
  `builds_first` generalized to (kind, copy, statement), since `follow_building` refuses a reach
  into an unbuilt entity's implicit child.  At most one boundary slot may name its point; a
  name-link boundary of an open joint is refused.  A statement in a braced body ends at the `}`
  (`end_of_stmt`).  `square.sv`, `ngon.sv` are the cases; `tests/open_joint.rs` is the gate, and
  `tests/chain.rs` holds `rect_fillets`'s chain spelling to the shipped longhand.
- **A corner between names is threaded from their declarations** (#35, [0.253]).  Where neither side
  of a `->` names the point and one is a name, `chains::thread` leaves the corner: the parser writes
  a relation whose word is the marker (`syntax::MARKER`, which no file can define), and
  `flatten::threads` — at the head of `resolve`, every declaration walked and no reference read yet —
  fills one slot with the other's boundary by `thread`'s own rule and takes the statement out, so
  nothing past the flattener sees it and nothing merges two points already made.  The `-> tangent`
  on such a corner is given its at-form there (`constraints::tangency_at`).  A corner alone on its
  line is deleted as a statement (`Chained::No`); one inside a chain is `Stuck`.
  `tests/threads.rs` is the gate.
- **A corner round is a joint** (#576, [0.179]): `A -> round(r: R) B` (`-> (k := round(r: R))` to
  name the arc) is read by `chains::round_word` only beside a marker — a bare `A round(r) B` stays
  `std.rounds`' round of solids — and is the whole of its joint (another word there is refused).  It is
  sugar the parser writes (`round_corner`, `round_stmts`): the corner the two lines were written
  meeting at (either side, or both agreeing; a side that is a reference refuses a named corner)
  leaves both declared slots, each now an implicit child — `A.p2`, `B.p1` — and the round states
  the arc over them (centre implicit, `Decl::round` naming the lines and the corner), `radius`,
  `k tangent(at: A.p2) A` and `… B` (`TangentCircleAt`, the point named, so no `at: start|end`
  depends on which way it turns) and the corner `coincident` both lines; every statement
  `Chained::Link`, the round's span, deleted only with its line.  A named chain walks the arc
  between its lines (`chain_links`); `-> round(…) close` rounds the closing corner; an open
  joint's round is `OpenJoint::round`, which welds nothing (`Walk::weld`) and is E040 in a
  `repeat`; `stamp_frame` stamps an open joint's statements too.  **What only the drawn corner
  says** is `program::rounds`, after the walk's seeds: the turn at the seeded corner
  (`model::rounded`, its sides toward the corners the lines run to, `Sketch::round_far`) — at a
  right turn the arc's start and end swapped and filed in `Sketch::reversed` (#573: names, `at:`
  and `t == …` read it as written), so `validate_chain` reads it entered at its start; each
  scattered point it touches seeded `R /
  tan(θ/2)` from the corner, its centre on the bisector, the radius the `radius` row's (a ring
  copy's, its representative's); and, on a stated statement, three orientations through
  `Gauges::orient` — the centre on the turn's side of `A`, of `B` and of its chord — so the one
  root is the round inside the corner.  A corner straight through or folded back as seeded is
  E040.  A side the parser could not know the kind of (a reference) that names a curve declared
  before the round is E040 once, at the round, naming it (`program::names`, #948), and nothing
  of the round made or stated — its `re.p2` named nothing an arc has, said at 1:1, and each row
  over an arc never built followed.
  **A corner nothing seeded turns the way its sides meet in the solved figure** ([0.333], #904
  B14).  A round whose turn was read off a point still where `scatter` minted it — its corner, or
  the far end of a side — is `SourceMap::loose`.  Once the document is elaborated,
  `rounds::placed` solves the figure without its rounds (each side's end coincident with its
  corner; no row over a round's arc, radius or touching points; of the rest only what the loose
  corners reach)
  and compares each loose round's turn there.  One turning otherwise has the document elaborated
  again, once, those corners started where that solve put them (`elaborate`'s `corners`, a seed
  and never held).  Where none does, or the figure does not settle, the seeds stand: a drawing
  whose turns were right is the drawing it was, to the bit.  Rows that measure a round itself (a
  span to its arc's middle, `star_handle.sv`) are not the figure's without it, so a corner only
  they place keeps its hint.
  `Sketch::rounds` (`model::Round`) carries each, and `model::overruns` says after a solve,
  in `Diagnosis::warnings`, a round past its line's end (with the radius that fits) and two
  overlapping on one line.  `render_flat` refuses it.  `tests/corner_rounds.rs` is the gate: the
  slot's pocket to `rounds/slot.sv`'s longhand to 1e-9 in volume, drafted and with its solid
  round, the inside fillet drawn from its end, the star handle at DOF 0 on one root.
  **A solve written back leaves the corner's name**: a side's end the round takes is seeded from the
  corner and has no pose to record, and `round_corner` keeps the name each side wrote where it
  empties the slot (`Decl::rounded`), so `line(a, b)` stays as written — a ring's open joint too,
  whose two sides name the one corner `next.tip` and `tip` — and a side with one rounded end
  records the other beside the name
  (`corner_rounds::a_solve_written_back_keeps_the_corners_named`).
- **Two arcs tangent at the corner they meet at** (#952, [0.337]): `a tangent(at: end) b`
  states `TangentCirclesAt` at the corner, the relation `a tangent(at: p) b` states at any point both
  hold (#962), and `a -> tangent b` the root of its two that runs on (`TangentArcsAt`, 0.273).  `constraints::tangency_at` names the end, `at: end` of the arc written first — an
  arc's, never a circle's, which has none — and `program::relations::settle` reads that word as the
  point it is (`a.end`), so a chain's joint, a corner between names (`flatten::threads`) and the
  app's Tangent (`tangencyAt`) write one statement.  Said by no joint, the row holds the two centres and the corner on one
  line and says nothing of which side: one arc inside the other and side by side are two regular
  roots, full rank at each, and the seed picks.  `threads::two_arcs_are_tangent_at_their_corner`
  is the gate.
- **A round's side may be an arc** (#962, [0.224]): `A -> round(r: R) B` where either side, or
  both, is an arc the chain declares.  The construction is one for every pair: **the round is the
  circle of radius `R` tangent to both sides inside the corner**, its centre on each side's offset
  by `R` toward the turn — a line moved square to itself, an arc's circle shrunk by `R` where the
  walk turns toward its centre (the round inside it) and grown where it turns away — and of the
  two crossings of a line's offset and a circle's, or two circles', mirror images, the one on the
  corner's side of the mirror, the root that comes to the corner as `R` comes to nothing
  (`model::rounded`, every number a closed form; between two lines the bisector's, as before).
  The parser names an arc's ends as an arc's (`end_ref`, `round_corner` reading each side's own
  `EntKind::ends`: `A.end`, `B.start`), its slot at the corner given up as a line's is; the round
  states `k tangent(at: A.end) A`, between two rounds **`TangentCirclesAt`** (`infix_op`'s round
  pair with `at:` a point — the centres and the point on one line, one regular row, degree 1,
  where `TangentCircleCircle` is a double root once both pass through it; `at:` naming an end
  stays refused), and the corner `coincident` the arc, `PointOnCircle`.  `program::names` counts
  a round's arc, and `geometry` builds it, after every other arc, since an arc it rounds mints the
  end it names (a `ring`'s next copy's too).  `program::rounds` reads an arc side through the
  corner (`RoundSide::Arc`, its radius the centre's distance from a corner written, seeded so), and
  orients the round by its chord, a line side as before, and an arc side by the arc's centre on
  the chord's same side where the round is inside its circle and the other where it is outside
  (`Rounded::inside`) — so of the eight circles tangent to a line and a circle the one inside the
  corner is the only root.  `Sketch::side_ends`, `round_side`, `round_far` and `round_corner`
  read a side either way (an unwritten corner of an arc the crossing nearest the round).  **What
  does not fit is said after a solve** (`model::overruns`, the radius the `radius` row states): a
  corner an arc turns toward holds a round only up to `Rounded::most` — `(ρ + h)/2` beside a line
  whose turn's side the arc's centre stands `h` off, `(ρ₁ + ρ₂ − D)/2` between two arcs both
  turning toward it, `(ρᵢ − ρⱼ + D)/2` where one does — said as `` `k` (r 17mm) is more than the
  corner of `flat` and `bowl` holds: `bowl` turns toward it there; it fits up to r 16mm ``; a
  round past an arc's far end is said as past a line's, with the radius of the round touching the
  side at that end (`model::fitting`), and two overlapping on an arc by their lengths along it.
  Refused: an arc declared apart from the chain (E040 at the round, `program::names`: the parser
  named its ends as a line's), an arc written to be walked from its end (the corner named twice,
  saying so), a circle or any side with no ends (the parser's "a corner joins lines and arcs").
  `tests/corner_rounds.rs` is the gate: a jamb into a bulging and a sagging arch, turned, walked
  clockwise and closing the loop, each round's centre and ends to their closed forms to 1e-9 and
  the extruded window to its area; two arcs rounded round a `ring`; `rounded` at, under and over
  `most`; the shipped `arched_window.sv`.
- A **step** (#330, Solvent §6.6 [0.101]) is a prefix word over a line, `step(u: s, dv: b) l`,
  the end's ordinates by label — `du`/`dv` from `l.p1`, `u`/`v` from the frame's origin — and the
  ordinate it does not name kept.  It is **no operator and no `CKind`**: `constraints::step_word`
  admits it as a prefix (`syntax::words::prefix_word`, so a chain's link takes it) and reserves it
  from definition (`builtin_word`), its parentheses read as a defined word's are (`word_args`,
  every value kept as text), and a formal may still be called `step`.  `Written::is_step` is
  the one test of a relation for it, and `constraints::STEP_AXES` the one table of its labels.  The flattener expands it
  where it stands, in the statement's own scope (`flatten::steps`, `Walk::walk_step`, asked
  before `apply_word`): one `Written` per axis of the frame, `u` then `v` — `distance(d, along:)`
  from `l.p1` or from `P.origin`, or a `level` for an ordinate kept or written as a literal zero
  (`program::written_zero`) — each the statement's (id, span, `Relation::word` so it is described
  `step(u: 32mm) ab`), each number at its argument's span.  `edit::set_dimension` finds that
  argument by the constraint's place among the statement's (`step_dimension`).  **The frame** is
  `from: P` (read by reference, along `P.u`/`P.v`), or the view the line is drawn in, which the
  parser hands on from the `in` block (`stamp_plane` adds `from:` as an `Arg::Ref`, a form no
  source writes, read along the page's words `u` and `v`); a step with neither is E040.
  **Seeds follow the walk**: every point minted with no seed is recorded (`Deferred::Scattered`),
  and once the relations are stated `entities::walk_seeds` sets each such corner a step places
  from its line's start or the frame's origin, in statement order, twice round — along the
  directions its frame has in the view (`bends::Way`): the page's, or the lines of axes turned in
  it (`from: tilted.axes`), read where the walk has put what they stand on.  An ordinate read in
  space, its frame not drawn in the line's view, is not walked, and never over a number naming an unknown, whose provisional zero
  would collapse the line.  **It goes on through an arc** touching the runs either side of it, a
  link or a corner round (#338, `program::bends`): the arc's far end, centre and radius follow from
  where the run before ends and which way it goes, the stated radius, the arc's turn (a round's
  the one under half a turn) and the way the next step runs, and are written where nothing seeded
  them.  `tests/step.rs` is the gate.
- A statement expanded by `flatten` **keeps the id of the statement it came from**: the line is
  what a span points at, a caret lands on and a splice edits; the `path` every `Site` carries
  tells copies apart, and `commit_seeds` needs to see the multiplicity.  `Program::stmts` walks
  into block bodies; whether the *root* may splice a statement on its own is asked against
  `root().body` (`edit::in_root`).
- **`ring` solves one copy** (#96, the `ring` paragraph in [language.md](language.md); it was refused from #47 until it
  could).  A diagnostic carrying its own code (E041) goes
  through `Expansion::coded`, since plain `errors` are sorted into E101/E103 by message.  An
  expression's failure is an `expr::ExprError` with a `Fault` — `Dimension` (E103, §3.3:
  `distance(45deg)` is an error, never a coercion), `ClaimFree` (E040, §9.7) or `Uncomputable`
  (W110, the last number stands).  A point-to-point distance and a radius are
  `CKind::magnitude`; a negative literal in one is E040 where written.

**A plane touching a path, and a contact over an interval** (#645, [0.192],
[developables.md](developables.md)). `T tangent(at: m) k` with `T` a plane settles by `k`'s kind
in `constraints::infix_op`: a line `PlaneTangentLine`, a circle or an arc `PlaneTangentRound` (two
rows each, `m` in the plane and the tangent), a curve traced in space a `Rate` of its contact with
the word `holds` beside a `PointOnPlane` made by the same statement (`program::relations`, after
`traced_contact` turns a curve's `plane` into `holds`); a curve drawn in a view is E040, and so is
`sense:` (`Written::assemble` says why: it is read between two paths in a sheet's body). `p
coincident(t in (a, b)) l` is parsed as `OpArg::Within` and split by the flattener
(`Walk::within`) into the incidence and a `coincident` carrying the low end and an `in:` bound,
marked with `syntax::WITHIN` (a selector no source can spell, so a bound written
`coincident(in: (a, b))` is never read as one), which `settle` reads as `LineFraction`: a bound, so a branch choice outside a
set's body and never a row; inside one the interval is dropped from the row and read by the
recogniser. Both kinds are undrawn (`callout::undrawn!`); `LineFraction` has its free twin.

**A contact's place bounded on an arc, a spline or a curve, and one-sided** (#109, [0.286];
`CKind::places`). `OpArg::Within`'s `cmp` is `In`, or `Ge`/`Le` with no `hi` (`t >= 0`). The bound is
emitted **after** its contact. Of an arc it is `ArcFraction`, geometry as `LineFraction` is: the
bearing about the centre over the turn, cut opposite the arc's middle so a point past an end reads
past it; an arc drawn from its end swaps its ends and its plane's axes in the columns, never a
constant. Of a spline or a curve it is `CurvePlace`, whose slot is the **contact's own unknown**, shared
as a rate's is (`Constraint::tangent_at`) but of the *last* contact holding the point there
(`Sketch::places_holding`), so a point where a curve crosses itself has two places bounded apart. It is
steered by moving that place and its point with it (`bounds::along`), never the point alone, which the
reading does not see. A curve traced in space ([0.325]) is a `CurvePlace` too, its slot the first of
the contact's two, its point moved in its own axes (its chart's, its view's) and read in no plane
(`reading::in_space`); a surface's place is two numbers, refused by name
(`relations::traced_contact`). An envelope's and a meshing's are `CurvePlace`s of the contact's `t`
([0.326]; `Constraint::reads_place`: the last of an envelope's place, the first of a meshing's), and a
prism's generated side's the curve's own (`Constraint::placed_on`), held to no interval but the one
stated. Steered, the whole place moves with its point: an envelope's to the nearest there at that
roll (`held::at_roll`), a meshing's walked along its path of contact from where it stands
(`constraints::place_at_roll`), since a seed taken afresh may be another contact. Its ends are numbers in the curve's parameter, read as a pin is
(`place_number`). Printed `t in (a, b)`; lifted as the one statement, contact and bound
(`lift::to_program`). A number in `coincident`'s parentheses no slot reads is E040
(`Written::assemble`), never dropped. `tests/bounded_places.rs`.
