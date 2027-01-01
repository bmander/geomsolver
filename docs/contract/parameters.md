# Parameters: numbers that run

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch
`model/running.rs`, a `param … over`, a face family's running number, a traced body's formals, an
interval of the roll a reading states, `follow.rs` (continuation), `trace(m over t)` and what is
held to it (`followed.rs`), a drive (`motion/law.rs`, `MotionDef::Driven`,
`tape::eval_interval`), a face swept over a declared parameter or a valued frame's block
(`flatten/valued.rs`, #398 B), a frame along a path (`motion/guide.rs`, `MotionDef::Guided`,
#398 C), a drawing stood at an instant of its march (`follow::stand`, `Scrub`, #398 L), a frame
the drawing moves read as a motion (`motion/track.rs`, `MotionDef::Followed`, #398 F), or a
profile in the plane generated under a drive (`generate::Drive`, #398 G), a point carried
under one (`envelope::held::Moving::driven`) or an envelope in space generated under one
(`envelope::held::Parts::of`). The
direction is [#391](https://github.com/bmander/geomsolver/issues/391): geometry over a
parameter, trajectories rather than snapshots; this file holds what is built of it. An issue
number (#n) or a spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says
where a rule came from.

- **One type for a number that runs** (#391 stage 1): `model::Running { name, dim, from, to }`,
  a parameter and the interval it runs over. Its ends are in the units a person reads,
  **degrees for an angle**, as every named number of the core is (`HeldNumber`, `Declared`).
  `Running::radians` is the one conversion: radians for an angle, as written otherwise. It is
  the `to_radians` each builder applied before the type stood between the readers and the text,
  so a kernel reads the bit it read before. `from < to` is checked where the interval is written
  (the flattener, the builders); a reader takes the ends as they stand. `tests/parameters.rs` is
  the gate, and the corpus's own tests hold that no solved value moved.
- **A declared parameter** (#391 S1, [0.139]): `param t: Angle over (0deg, 360deg)` parses to
  `ParamDecl` with `Input::over` (`syntax::Over`: the two ends' text, the word's span),
  `P::param_over`. It says what it is (`Length`, `Angle` or `Scalar`; none, or `Int`, is a syntax
  error), takes no `:=` and no `hint(…)` (syntax errors: it is neither a value nor an unknown),
  and stands at a document's top level or among a component's own statements (the parser refuses
  one in a block). **A component's is each instance's own** ([0.271], `Walk::parameter`): it is
  recorded under its absolute name, `hull.v`, and a name it is read by finds the one the innermost
  body that sees it declares — its own, never its caller's: what a body reads from outside is a
  formal. So a hull owns the number its loft runs over, and two hulls run apart. A stretch of it
  names it as the whole does (`claim over v in (a, b)`, `trace(p over v in (a, b))`), and a lifted
  program writes it under a name that parses (`hull_v`).
  `face_family::a_component_owns_the_number_its_body_runs_over`,
  `face_family::a_stretch_of_a_components_number_is_its_own` and
  `face_family::a_components_number_is_lifted_under_a_name` are the gates. A module's is
  its drawing's (#593, [0.181]): `modules::link` leaves it out of the root it keeps, as it leaves
  the preview, so a part declaring one is `use`d as it stands, and no table of a module's numbers
  (`module_params`, `file_number_names`, an import's `defines`) has it — `tests/modules.rs`'s
  `a_modules_parameter_is_left_out_with_its_drawing`. The flattener (`Walk::parameter_axis`,
  after `work_out`, so an end may read any number the body defines) works each end out as a
  constant of the declared type, finite
  — reading an unknown of the drawing, or the wrong dimension, is E103 — and the interval
  increasing (E103), and records it once: `Expansion::parameters` → `Sketch::parameters`, by
  name. **It is no unknown**: it makes no free value, no `Declared`, no column. `syntax::print`
  writes it as declared and `lift::unknowns` declares a sketch's again (ends as numbers in the
  document's units); `graft` carries none, as it carries no `declared` but into a drag's part.
- **A declared parameter is read by a reading over the roll** (#391 S2, [0.140]), and since S4 by
  the document's relations (below): `over t` with no interval (`syntax::RunsOver::declared`) names
  it, and `Walk::declared_interval` writes its ends into the reading's `from`/`to` before they are
  settled — a parameter of another type than `Angle`, or a name no parameter is declared by in the
  body it is read in, is E103 at the name. Through S3 a dimension reading one was
  E103 and the relation refused (`Walk::runs`, `values::runs`, `settle_dim`, `Checks::refused`);
  that refusal now stands only where the document's relations are not — a component's body
  (`out_of_reach` says it first) — so no free variable is ever made of its name.
- **The three uses read it** (#391 S1): every number the language already ran over is a
  `Running`, with the meaning it had:
  - **a face family's running number** — `SolidDef::Family::over`, its name the absolute key the
    station is held under (`#f0.s`, `Sketch::held`), its dimension the formal's (the
    `HeldNumber`'s), its ends `over s in (a, b)`. `SolidDef::legs` reads it; `HeldNumber` stays
    the fixed parameter the station is solved at.  The instance's key is the family's count in
    its file (`P::family`), never its offset: the family's `solid::reads` read the name, and a
    write-back above it (`edit::reconcile`) moves the offset and not the drawing, so a worker
    reading the written text names the job as the page did
    (`a_face_familys_job_keeps_its_key_through_the_write_back`).
  - **a traced body's formals** — in space, `TracedE::over`, one per formal that runs (one for a
    curve, two for a surface), each its name and dimension in the component (`TracedE::domain`
    packs the ends for a contact's constants; a spline drawn over points in space runs `t`, a
    `Scalar`); in the plane, `CurveE::over`, the definition's swept formal (`u`, a `Scalar` over
    `(0, 1)`, for a free curve), which `curve_domain` reads unless a trim says otherwise.
  - **the shared roll** — the one number every joint turns by (#383), an `Angle`: no document
    need declare it. A reading over an interval of it holds a `Running` named as its `over` names
    the parameter (S2: `over t in (a, b)` is `t`; `Running::ROLL`, `roll`, where nothing names
    one — a reading built in Rust, `Running::roll`): an envelope in the plane (`CurveE::over`), an
    envelope in space (`EnvelopeE::roll`), a meshing (`MeshingE::roll`), a swept solid
    (`Roll::Stated`); each kernel reads `radians()`, so the name moves no value. A claim's
    sweep (`model::Sweep::over`) is a `Running` under the claim's own name, a frame's roll, a
    number of the drawing or a declared parameter (#633: the drawing stood at each sample, see
    solids.md).
- **Two operations on what moves** (#391 S2, [0.140]): every reading of a frame's motion is
  evaluation at an instant or a union over an interval, each written once.
  - **`x at τ`** (`P::instant`: `at`, then `(under: m, seen_from: g)` where the frames are named,
    then the roll as a dimension's text to the statement's end, its `hint(…)`, `class` or a
    placement — `instant_ahead` tells `at (t, r)`, two numbers, from it). After a `coincident`'s
    right operand (`relation`, and `chain` for the one-joint chain a lone relation is) its
    arguments join the relation's as `OpArg::Named` and `OpArg::Dim`, the `CarriedPoint` they
    always were; `under:` on the `coincident` itself is refused beside it. As a definition's value,
    `n := x at τ` is a `Decl` with `carried` set (`P::read_at`), and what it makes depends on what
    `x` is, which the parser cannot see: `flatten::carried::ways` writes it out all three ways
    — a frame carried (`frame`), a solid placed (`solid`, `Sweep::Placed`), a point held (`point`,
    `X := point` and `X coincident x at τ`) — each statement walked with its `Scope::reading`
    tagged, and `Walk::settle_readings`, once every name is known (before `face_sets` and at the
    head of `resolve`), keeps the one the source's declaration asks for: a solid's, a point's, or
    otherwise (a datum the library draws after the document, anything not found) the frame's; a
    source that is itself a reading waits for that one. The gate is `tests/carried_frame.rs` and
    `tests/frames.rs`, their spellings changed and nothing else, and `tests/parameters.rs`
    (`a_point_read_at_an_instant_is_held_where_its_frame_carries_it`).  `x at(along: l) d` ([0.313])
    is the same reading, its instant a length along a line ([frames.md](frames.md)).
  - **`over t in (a, b)`** after the operand that runs (`P::runs_over`, `syntax::RunsOver`):
    `envelope(tool over …)` and `meshing(f1, f2 over …)` an `AngularSpan` with `over` set
    (`AngularSpan::running`, the name the model's `Running` takes).  **[0.199]** (#737) a solid
    under a motion is a set, `solid({ p | some t in (a, b): p in tool at(under:, seen_from:) t })`,
    which the flattener reads as the sweep it says (`flatten/said.rs`, #744):
    `Sweep::Swept`, with no `over` `Sweep::Rolled`, naming no body (#746), and
    `solid({ p | some s: p in Comp(…).f at s })` the face family (`said::family`, told by the
    instance written in place); `sweep(…)` itself is E001 naming the set
    (`parser/statements.rs`).  `trace(C(…).p over u in (a, b))` is the traced curve
    (`curve_spec` in the brackets). The printer writes every one so (`print::instant_text`,
    `sweep_text`, `over_text`; a canonical `CarriedPoint` at a stated roll `operator_text`'s ` at`).
  - **Reparametrisation**: a sweep and an envelope are unions, read off the path alone; a meshing,
    a rate and a reading at an instant read the roll itself. Nothing in the core depends on the
    name of the parameter a reading runs over.
  - **Retired, each refused naming its replacement**: `solid(tool, at: θ)`
    (`parser::declarations::AT_RETIRED`), `solid(tool, under: m, from:, to:)` and `through:`
    (`SWEPT_RETIRED`, `ROLLED_RETIRED`; over a solid that rides, `build_solid`, E080), `carried(at:
    τ)`, `coincident(at: τ)`, an envelope's and a meshing's `from:`/`to:`, `solid(… over …)` and a
    curve written bare (`k := leg.toe over …`). The corpus is written in the new spellings and no
    solved value moved.
- **A joint's value** (#391 S3, [0.141]; its movement since #398 D, [0.332]): how far the joint has
  moved from where it is drawn, `fix(value == v) f` (`constraints::JOINT_VALUE`; the parser keeps
  the slot's text as `Arg::Dim`, so the flattener settles it as a dimension and it may read a face
  family's running number, read again at every station, or a declared unknown): the angle turned of a
  turn and of a screw, whose travel is its advance by it, and the length gone of a slide.  A frame
  stating none stands at rest.
  - **Stated once** (`program::joint_values`, E040): beside a ratio other than 1 or a slide's
    advance the movement is said twice, and an Angle for a slide says none; each is refused with
    what to leave out and the value that then says the same, so no document written before 0.332
    changes what it means in silence.  A joint word whose number is read only as a slot of a `fix`
    may leave it out (`f turns l`, `f slides l`; `flatten/words.rs`), and the slot goes with it.
  - **Read in a dimension**: `a.value`, kept in the text by the flattener
    (`Expansion::joint_reads`) and written in as the text of `a`'s value before anything reads a
    number, so a row, a placed solid, a drive's law and an instant followed work out one text.
    Joints reading one another are a linear system `v = Mv + c`, solved here and by no unknown of
    the drawing's; a system not linear or singular is E103.
  - **As the shared roll runs**: a joint stating none moves by its ratio or advance, one stated
    outright turns with the roll from its value, and one reading others moves at the rate of its
    text in theirs, which is the node's ratio (or advance) `motions` lowers it by.  One with no such
    rate — a slide stated outright, a value nonlinear in what it reads — is read where it stands
    and refused over the roll (`motions::carried`).  A joint over a declared parameter reads only
    joints stated over it (E103).
  - **Gate**: `tests/joint_values.rs`.

  The node keeps an instant of the roll within: its joint turned `ratio · τ` and risen `advance ·
  τ / 360°`, `τ` the instant at which it has moved by its value (`motions::value_of`).  The value is no number of the frame's and states no row:
  `program::motions::values` reads it off the statement into `Resolver::values`, after the
  memberships and before any reading is built, and `motions::holding` hands the `fix` the rest of
  its slots; a reconcile reads it as no gauge, so a gesture never takes the statement out
  (`a_joints_value_survives_a_reconcile`).  An Angle, or a slide's Length, checked once (E103);
  refused: a value of anything but a jointed frame (E080), one given twice
  (E040), a frame with a value riding on another, and one a frame rides on (E080, naming
  `n := base in f`) — a frame declared in its block rides on it no more (#823, below).  What its
  `in` block draws stands where the value puts it (#398 B, below); through [0.144] anything drawn
  there was refused.
  - **`n := x at f`, drawn in a jointed frame** ([0.205]; through 0.204 `n := x in f`)
    (`P::drawn_in`, a `Decl::carried` whose args are `in: f`; the printer's `print::frame_drawn_in`;
    the label `syntax::DRAWN_IN`): `x` read at `f`'s
    value, the very statements `x at(under: f) τ` writes out (`flatten::carried::ways`, settled as
    an instant is), so it makes a frame, a solid or a point as `x` is.  The elaborator reads `in:`
    as `under:` with the frame's value appended as the stated roll (`relations::carried_motion`),
    and a solid's `Sweep::Placed { at: Arg::Word(DRAWN_IN) }` the same
    (`solids::build::under_motion`).  `x` is carried from where it is drawn whatever it rides on (no
    `under_riding` refusal), and what it makes rides on nothing, as a reading's product rides on its
    observer.  `p := point in P` stays a membership: the parser takes `in` after a reference that is
    no kind word.
  - **The station words are frames whose value is written over `s`** (`std.stations`): `Helix`'s
    screw `fix(value == 360deg * turns * s)`, `n := base at screw`, `axial := n at stand` (a quarter
    turn's value); `OnHelix`'s `start := base at tilt` and `n := start at screw`; `Twisted`'s
    `t := x at turn`, the turn's value `twist * s`.  Their readings at an instant are retired, and
    their rows are the readings' row for row, so `tests/carried_frame.rs` (the stations against
    their closed forms to `EXACT`) and `tests/carried_family.rs` (the two springs one tube on one
    screw) pass unchanged.  `tests/parameters.rs` is the gate for the rest
    (`what_is_drawn_in_a_jointed_frame_stands_where_its_value_puts_it`,
    `a_joints_value_may_be_an_unknown_the_drawing_solves_for`,
    `a_joints_value_prints_back_and_refuses_what_it_cannot_mean`).
  - **Decided here** (the epic's open questions 2 and 4): **one clock** — every joint still runs
    on the one shared roll, a value is an instant of it, and what is drawn in `f`, read under `f` at
    `τ`, is the joint at `value + τ`; **rest** is each frame at its value, the shared roll at 0, so
    `Sketch::world_point` is the drawing as before and reads no joint.
  - **Not built in stage 3**: a value written over a declared parameter (built in stage 4,
    below), a value any but linear in its instant (built in stage 5, below), a frame with a value
    riding on another, and a declaration drawn in a valued frame's own block (built by #398 B,
    below).
- **Relations over a parameter** (#391 S4, [0.142]): a relation reading a declared parameter holds
  for every value of it, and the drawing is followed along it.
  - **Read as a held number.** `Walk::parameter_axis` puts the parameter into the root's `vals` as
    a free value and into `Held::names` at its interval's start, so a dimension's text keeps it by
    name (`of_vals_in`) and `program::elaborate` holds it (`Sketch::hold`, `Sketch::held[t]`, a
    fixed param `~t`) exactly as a face family's running number is held: no unknown, no column,
    `expr::evaluate` reading it at whatever value the param stands at.  **The drawing stands at
    the interval's start** (rest, the epic's question 2 for a declared parameter), so a document
    reading one solves and draws as one instant of itself.  A value reading one is E103
    (`work_out`, `running`: "a value is worked out once").  A
    joint's value may read one (`motions::values` reads `Sketch::held`), so what is drawn in the
    frame is a trajectory (`tests/parameters.rs`,
    `a_joints_value_may_run_over_a_declared_parameter`, against the motion's closed form).
  - **Carried down through parts** (the engine's cams): a part's formal bound to a text over a
    declared parameter (`Camshaft(…, cycle: t)`) carries it into the body, and a value of the body
    not affine in it (`lift := max(rb, dn * cos(cycle / 2) + rn) - rb`) is kept as text over it, as
    one over a face family's running number is (`held_text`) — the body never names the parameter
    itself, so this is no value reading one.  Given on as another part's or a relation word's
    argument, the text is read there by the parameter's name: a word's body reads a parameter its
    argument texts carry in as the use's statement would (`apply_word` gives the application's
    scope its free value, so `b offset(dx: 5mm, dy: lift) o` is a reader); and a hint over it,
    a seed, is read where the drawing stands (`seed_texts` reads a hint through `Home`, which
    gives a declared parameter the scope has no value for at its start, so `hint((o.x, o.y +
    lift))` is no free name at build; a scope that has one, the root's or a station's, reads it as
    before).
    Gate: `tests/continuation.rs`
    (`a_parameter_passed_down_through_parts_drives_what_they_draw`), a cam's reach through two
    parts into `offset` and a hint, followed over 720° and stood at its closed form (1e-9).
  - **The default quantifier** (the epic's question 3, decided): no word.  Every relation of the
    drawing holds at every value of every parameter, the ones reading none included — a relation
    between geometry that does not move is the same row at every instant, and one between a moving
    entity and a static one holds throughout, which is what a linkage's ground is.  A relation
    holding *at* one instant (`at t0`) is not built.
  - **Continuation** (`follow.rs`, the epic's question 6, decided): `follow::follow(sk, "t")` solves
    the drawing at the start and marches to the end, each station the drawing's own solve started
    where the secant through the two before carries it (`follow::settle`, the one station solve,
    which a face family's stations share, as they share `follow::short`'s rank check). A step is
    kept when it solves, when the solve moved the predicted station no more than `TURN` (0.1) of the
    step's own motion in world length (`Param::scale`, over the unknowns; plus a floor of `1e-9` of
    the extent), and when the **orientation** of the conditioned Jacobian (the sign of its
    determinant) is the one it had — an assembly mode keeps it, so a flip is a branch jump or a
    singular instant crossed. **The Jacobian is read a block at a time** (`follow::Jacobian`, #398
    K): the square blocks of its block-triangular order (`System::block_order`), each conditioned
    and factored alone (`linalg::rrqr_with` for its rank, `lu_factor` for its sign). A
    block-triangular matrix is singular exactly where a diagonal block is, and its determinant is
    theirs times the order's sign, which every station shares (each compiles the same structure),
    so the rank and the orientation cost a few small factorisations — the V-twin's march, 924
    unknowns, went from 166 s to one. A block wider than `ORIENTED` (512) has no sign read. **An
    over part** (#850), the first block of more rows than columns, has no orientation of its own
    and is of full rank where its columns are: it is read a block at a time in its own
    lower-triangular order (`graph::over_blocks`, `BlockOrder::over_order`) — the matched rows'
    blocks, each redundant row joined to the block of the last of the columns it reads, so a
    block's columns are of full rank where its rows are — and whole by the dense rank only where
    one of those blocks is short. Benchy's over part, 2050 rows by 1884 columns, was factored
    dense at every station, 0.7 s each; read so, the drawing's solve went from 162 s to 31 (gate `family_rounds::a_drawings_over_part_is_read_a_block_at_a_time`). An under part, or a
    square block short of rank, is read whole by the dense rank, which also counts what `not_held`
    says.
    Otherwise the step is halved; kept easily (`EASY`) it grows by `GROW` up to `COARSEST` (1/128)
    of the interval. **A singular instant** is where no step is kept at `FINEST` (1e-7) of the
    interval — the solve fails or the orientation flips — or a kept station is short of rank;
    `beyond` reads a solve `PROBE` (1e-4) of the interval past it: none stands there, `Kind::Limit`
    (the motion turns back: a crank at its dead point), one does, `Kind::Branch` (two branches
    cross: a four-bar at its change point). The march stops at the last station that stands and
    records the instant (`Followed::singular`). A drawing short of rank at the start is refused
    (`not_held`): its freedom is a free function of the parameter. A drawing no relation of which
    reads the parameter (`follow::readers`, the constraints whose `Arg::Expr` text reads its name,
    and a contact pinned at it, `m coincident(t == t) g`, whose place is the parameter's own column:
    `followed_held::a_place_pinned_at_the_parameter_runs_with_it`) is refused too. A contact with
    a spline is lowered over the whole spline (`Constraint::whole_spline`: `RowKind::Spline`, and a
    line along its tangent `RowKind::SplineRate`), as the place runs past the span the drawing stands
    on, whose four control points are all its own kernel reads
    (`followed_held::a_trace_runs_past_the_span_it_starts_on`); a point a motion carries to a roll
    of the parameter is `RowKind::Carried` (`Constraint::carried_along`).
    `Followed::put` stands a drawing at any instant reached, solved from the
    stations either side, on the branch carried. `follow::followed` remembers a march on the sketch
    (`Caches::followed`) against every parameter, every constraint's numbers and the interval.
    **A station solves only what the parameter reaches** (`follow::Still`, #498): the blocks of
    the drawing's block-triangular order at home that no reader's row is in, that read no unknown
    of a block that is, and that hold there and are of full rank, are set aside for every station
    solve (the order's over part, where the parameter reaches it, a block of it at a time,
    `BlockOrder::over_blocks`, a statement in two of them set aside whole or not at all) — their
    statements carried (`Constraint::carried`, no row), their unknowns held, both
    given back after — so what the parameter does not move keeps its numbers to the bit at every
    station and every instant stood, rather than being settled again to the solve's precision
    (the V-twin's plate and its pistons' own numbers: `rigid_solids.rs`,
    `a_stand_leaves_what_the_crank_does_not_reach_to_the_bit`).  A reader is a row whose text
    reads the parameter, that reads a held number, or whose unknowns' numbers and compiled
    constants differ with the parameter held at the golden section of its interval (`ELSEWHERE`:
    the stride's tangencies to the path its toe traces); a station that finds a set-aside row
    reading otherwise than at home (a constant read off where a moving part stands, as a valued
    frame's block's) solves the whole drawing, and the march is made again with that row a
    reader, so every orientation is read over one system.  Nothing is set aside of a drawing whose
    order is not square — once **what it implies is left out** (`follow::implied`, #591): the rows
    of the order's over part at home, which have no unknown of their own, that hold there and
    whose rank the rest of that part has without them, whole statements tried the last written
    first until what is left is square and of full rank (none where there is an under part, the
    over part is short of rank or wider than `ORIENTED`, or no choice of statements squares it).
    They are carried at every station solve and every stand like what is set aside, and judged
    where each ends (`Still::implied_hold`, the solve's own measure): a station where one does not
    hold does not stand, so a statement implied at home alone stops the march where it starts, as
    the drawing solved with it did.  Carried, one row restating what a point's two planes say
    made the order not square, every station's rank read whole and nothing set aside — a march of
    586 unknowns took 44 s rather than 0.2 (`continuation.rs`,
    `a_statement_the_others_imply_is_left_out_of_the_march`).  **An over part is a part like a
    block** (#850): where no whole statement squares it — a row said twice across statements
    each needed (`Diagnosis::said_twice`) — and there is no under part, `Still::of` reads it as
    the first block, solved first and read by those after, and one the parameter does not reach,
    whose rows hold and whose columns they place, is set aside as any still block is, so what each
    station solves is square; and `Jacobian::read` reads one the parameter reaches as a first
    block of more rows than columns, of full rank where the whole is and oriented by nothing
    (`BlockOrder::over_block`).  Carried, four statements over a point and two axes left 1 700
    unknowns read whole at every station: 220 s rather than 0.6
    (`a_row_said_twice_is_named_and_set_aside_by_the_march`).  The start's
    rank and every orientation are read over what is solved, the rest's blocks of full rank and
    the same at every instant.  Smaller, each station is cheaper: the V-twin's march and a stand
    take half what they did.
  - **The ledger per parameter** (`Diagnosis::parameters`, `diagnose::Driven`): each declared
    parameter's readers and the freedom they drive — the rank their rows add to the rest's, on the
    conditioned Jacobian, `None` past the dense limit.  `summary` says `1 DOF over t` and, where
    freedom is left, `each DOF left a free function of t`; `diagnosis_json` carries `parameters`
    (name, readers, dof) but not the march, which is a solve a station: `report::parameter_text`
    says how far the drawing is followed and where it stopped, and `solventc` prints it with the
    readers (`driven by t: …`).
  - **What is said over one parameter says where the others were held** (#1548,
    `follow::held_beside`): a march and a stand along one send every other home to its start, so two
    marches that each reach their end say nothing of both at once.  Every other declared parameter
    the drawing reads is named with where it stood, in words (`held_text`: ` with w held at -90deg`)
    and as the record's `held` (`report::set_held`), by the march (`parameter_text`,
    `parameter_json`, so the timeline's row too), the diagnosis's `parameters`, a claim over solids
    or measurements, a limit, and `--interference --over`.  With no other, neither is there.  One a
    face family runs over is said to be, for that body reads the whole of it.  A new reading over a
    parameter says it too.  `tests/continuation.rs`
    (`what_is_said_over_one_parameter_says_where_the_others_were_held`).
  - **`trace(m over t)`**: a point of the drawing itself as `t` runs (§6.5).  The parser takes
    `trace(REF over IDENT)` with no `in` (an empty domain), the flattener fills the parameter's
    interval (E103 where the name is no declared parameter, or in a component), and `resolve`
    gives a `CurveOf` with no instance where `owner_of` finds none and the name is a parameter.
    `program::curves::followed` builds a `CurveE` over the point (`args[0]`) and the interval or a
    stretch of it (E103 outside), its definition `CurveBody::Followed` (one per parameter,
    `followed:t`); `Sketch::followed_points` stands a copy of the drawing at each instant asked
    (`curve_sweep`, `curve_point`), clamped to what the march reached, so the curve ends at a
    singular instant, and `curve_polyline`'s key reads every parameter.  It is a view's curve: a
    point in space is E060 (`entities::drawn_in_planes`, once memberships are known).  A relation
    holds to it (#398 A, below); it cuts nothing (`generated::tool_of`), no envelope is read of
    it and no marched body starts on it.  `print` writes `trace(m over t)`;
    `lift_curve` writes the point over its stretch.
  - **Gate**: `tests/continuation.rs` — the four-bar's rocker pin and coupler midpoint at every
    station against the closed form (`a_four_bars_coupler_curve_is_its_closed_form`, 1e-8); the
    slider-crank's slider through both dead centres; a Grashof four-bar 1e-4 mm from its change
    point held on its branch through the near-fold at 180°; a non-Grashof crank stopped at its
    closed-form limit (`Kind::Limit`, 1e-3°) and a change-point four-bar at its fold
    (`Kind::Branch`, 180°); a drawing not held, refused; the coupler curve as `trace(m over t)`
    against the closed form, closed over the whole turn and ending at the limit; printing and the
    refusals; the ledger (a four-bar's 1 DOF over `t`, a five-bar driven twice 2, the free function
    left). The case library's documents over a parameter are the series
    `rust/examples/mechanisms/`, each held to its closed form by `tests/mechanism_examples.rs`: a
    four-bar round a whole turn, a slider-crank through its dead centres, a triple rocker stopped
    at its limit and a four-bar stopped at its change point.
  - **Not built in stage 4**: a relation holding at an instant (`at t0`), several parameters
    followed together (each is followed alone, the others at their starts), a trace of a point in
    space (a traced body in space is a component's, §6.5), a trace held to by a relation (built
    by #398 A, below), a sweep
    of a section over a declared parameter (`solid({ p | some s: p in sec at s })`, built by
    #398 B, below),
    continuation past a singular
    instant onto a chosen branch, and the app's timeline (stage 6, built by #398 L, below).
- **Relations held to a followed trace** (#398 A, [0.144]): `trace(m over t)` is a curve the
  solve works through — a point on it at an instant, a line tangent to it, a circle osculating it,
  a claim over it — and a number of the drawing that does not run with `t` solves through it.
  - **Lowered to a locus** (`followed::lower`): the point, its derivatives in `t` and its
    sensitivities to the drawing's unknowns are what a component's trace gives (`locus.rs`: the
    implicit function theorem at the place, `C''` and `C'''` off the rows' Taylor forms), so the
    followed drawing's moving part is lowered to one and held to by the curve contacts every trace
    has (`CurveBody::Followed(Some(locus))`, a definition of its own per curve, `followed:t#i`;
    `CurveBody::locus` is what the kernels, the constants and `validate` ask).  **What moves**:
    the rows reading `t` (`follow::readers`) and every row joined to them through an unknown that
    is no free value — not a row held to a followed point, nor a soft one, a claim or a bound —
    their unknowns the locus's `q`, each an entity's own scalar (`CurveE::pose`, read off the
    sheet).  **Its columns** are the free values those rows read (`CurveE::unknowns`, a declared
    unknown or an instance's unbound number, `leg.h`): a free value joins no rows, since it holds
    a number rather than moving it.  Its values are the fixed numbers they read (a fixed point's
    coordinates, a held number), as they stand (`CurveE::values`).  A row reading `t` is its kind's free twin over a tape of its text, as a
    component trace's dimension over its formal is.  The traced point is no column of the curve
    (`Sketch::entity_params` leaves a followed curve's argument out).
  - **What the moving rows leave free is set aside** ([0.328], `followed::placed`): a point held to
    the trace at an instant and tied to the mechanism besides (`y coincident(t == 90deg) path`,
    `swung := line(d, y)`, `ground angle(100deg) swung`) is joined to the block through the pin
    they share, and only the held relation places it.  The under-determined part of the block's
    Dulmage–Mendelsohn decomposition is no part of the locus, so no row kept reads a number set
    aside; a relation at an instant is stated so, and there is no `when` of one.
    `tests/followed_held.rs`'s `a_ground_solves_so_the_rocker_stands_at_an_angle_at_an_instant`.
  - **And so is what only hangs on the point** ([0.335], `followed::upstream`): of what is left,
    the lowering keeps the rows the traced point is worked out from — each number given an equation
    of its own, the first written first, and the rows followed back from the point through what they
    read — so a frame on the coupler, or a part drawn about the point that says something twice,
    neither spends the numbers a curve reads (`tape::MAX_VARS`) nor leaves the body no square
    system.  A row that says again what the kept ones say is kept, and the body refused.
    `tests/followed_frames.rs`'s `what_hangs_on_a_traced_point_is_no_part_of_its_trace`.
  - **A point carried to an instant is no part of a march** ([0.335], `Still::carried`): `y := m
    at(under: f) τ` is held to the trace of a point `f` holds, so while that point stands still in
    `f` its contact is the same at every instant, and is set aside like any still block: `y` keeps
    its numbers to the bit.  Each station judges it (`Still::strayed`, to the solve's own reach): a
    point that moves in the frame, as a ground point does in a coupler's, puts its contact among
    the readers and the march is made again — carried then from where each station stands, right and
    slow, since each solves a contact that marches the linkage itself.
    `tests/followed_frames.rs`'s `a_point_a_coupler_carries_is_where_its_pose_puts_it` and
    `a_ground_point_a_coupler_carries_goes_from_where_the_drawing_stands`.
  - **One solve** (the issue's order question, decided): the locus is anchored where the drawing
    stands, at the instant `t` is held (`Sketch::curve_home`), its pose the drawing's own, so a
    solve holding a relation to the trace solves the drawing there and the trace from there
    together; the trace at `τ` is the locus's march from the pose, remembered per contact and
    resumed (`locus::eval_at`), and no row reads `Caches::followed`. In a march of the drawing
    (`follow::follow`) what is held to a trace over that very parameter is set aside as a point
    carried is (`Still::carried`, #1636): the trace is one curve from whichever station it is read,
    so only where the reading starts moves. Solved at every station it marched the linkage anew at
    each (0.6 s for `osculating_stride.sv`, 0.04 s set aside). `tests/followed_held.rs`'s
    `what_a_trace_holds_is_set_aside_as_its_parameter_runs`. `Sketch::curve_point` of a lowered
    curve reads the locus too, so a solve asking where the curve closes (`clamp_contacts`) marches
    nothing. Every reading marches from the pose, a bound's along the curve ([0.350]) from the
    place beside it (`locus::eval_beside`; `tests/ranged_bounds.rs`'s
    `a_traced_stance_is_kept_level`). Its polyline is still
    the march's, which agrees with it on the branch carried and ends at a singular instant.
    `follow::followed` answers no march from inside its own (`MARCHING`).
  - **A place the motion does not come to holds nothing** (#1636).  A trace is carried from the pose
    to the place asked for a step at a time, along its tangent, each step kept where it continues
    the branch (`newton::continues`) and the block keeps its orientation, as a march of the drawing
    does, else halved (`locus::carry`; `traced::View::carried` in space).  So it stops at a fold,
    and does not pass over a stretch where the linkage does not close, however narrow, onto the
    mirrored assembly.  Asked for a place past that, its contact reads the
    linkage where it stopped, so a solve may ask on its way and go on.  A
    document solve that ends there is a failed solve, status `UNREACHED`, judged where a collapsed
    line is (`solve::unreached`, the plan solver falling back to it), and the relation is violated
    whatever its row reads: `Diagnosis::out_of_reach` names it with the place it asks for, where the
    motion stops, and whether it turns back there or two of its branches cross.  A point held at
    120° of a crank that stops at 87.6° was called solved.
    A curve traced from a component is drawn by the same walk (`locus::sweep`): past where the body
    stops its samples stand at the last place it came to
    (`tests/trace.rs`'s `a_curve_is_drawn_as_far_as_its_body_goes`).  It is stated over its whole
    interval, so a claim measuring it has no answer (`Sketch::curve_short`,
    `a_curve_not_all_there_has_no_length_to_claim`); a trace of the drawing is as far as the drawing
    goes, which its parameter's report says, and is measured.
    `tests/followed_held.rs`'s `a_place_past_where_the_motion_stops_is_not_held_and_said` and
    `a_trace_passes_over_no_gap_in_its_motion`; in space `tests/followed_frames.rs`'s
    `a_place_past_where_a_motion_in_space_stops_is_said`.
  - **Stated late** (`program::elaborate`'s `held_to_followed`): a relation naming a followed
    point is stated after every other row, once `expr::evaluate` has bound the unknowns their
    numbers read; the point is lowered then, and the numbers worked out again.  **Refused**
    (E061, and `validate` wherever the curve is not lowered): what moves leaving free the traced
    point (a coordinate solved through the trace is declared as a number instead, `param l:
    Length`), stating more rows than it places, a row with no static kernel (a curve contact, a
    derivative), a number no point, circle or arc owns, a turned copy's, a traced point that does
    not move, nothing reading `t`, and more than `tape::MAX_VARS` outer numbers or the locus's own
    bounds.  A graft carries a lowered curve unlowered (`graft`): its lowering is the whole
    drawing's.
  - **Gate**: the corpus rewritten onto `param t`, to the same numbers — `stride.sv`,
    `osculating_stride.sv` and `dwell.sv` (`tests/generation_examples.rs`; the rod and the offset
    unchanged at every station of the march), `peaucellier.sv` (`tests/claim.rs`, the claim a
    theorem) and `jansen.sv` (`tests/jansen.rs`, the frame's height and the rod against the leg
    built from circle intersections; `tests/examples_sv.rs`, DOF 0).  `tests/followed_held.rs`: a
    four-bar's rocker solved so its coupler curve passes a point, against the closed form (1e-8);
    the march holding it at every station; the point, tangent and curvature contacts' Jacobians
    against differences of their residuals; printing; the refusals.  The drag that stepped
    Jansen's leg went with its free crank (#398 L).
- **Limits along a parameter drive** (#74, [0.369]): `over t { m distance(>= 3mm) g }`.
  - **Written**: `syntax::ClaimOver` with `claimed` false (`P::opens_over`), walked away by the
    flattener (`Walk::walk_limits`): each statement of the body is walked where the block stands,
    and what it makes carries the stretch (`Relation::over`).  All it makes MUST be bounds
    (`Written::states_bound`), and something must be made, or it is E040: nothing in the body is
    dropped.  `solids::stretch` reads the ends as a swept claim's are.
  - **Held**: `Constraint::over` beside `bound`.  It compiles no row, as a bound, and **is no root
    choice**: `bound_reading` is none of one, so nothing steers it and `bounds_hold` leaves it
    out.  No reader of `t` (`follow::readers`), whatever its number reads.
  - **What moves is what is one number however `t` runs** (`limits::constants`): a declared unknown
    with a freedom left — the rule of #398 A, that a free value does not run with `t`; one the
    drawing works out is a measurement and runs — and the free coordinates of what no chain of rows
    ties to a reader of `t`.  A march over a parameter a limit runs over holds every one of them
    (`Followed::outer`), so the timeline, a trace and a claim over it are had with freedoms left.
    `follow::settle` lets them go before the texts are worked out: a fixed unknown is a retired one
    to `expr::free_param`, which starts it at its hint again.
  - **A number a bound has set is held for every march** (`ranged::at_edges`): where no limit runs
    over the parameter, the march holds those of them a bound along a curve, a bound on a size or a
    limit over another parameter stands against at its edge.  It stays where the solve put it, so
    `level_stride.sv`'s three rods and its ground have a claim over the crank.  One no bound stands
    against (a slack band's) is a free function of `t` still, and the claim says so.
  - **Met by the one exchange** (`solve::ranged`, with the bounds along a curve): `touches` lists
    every place a bound is held at, `At::Own`, `At::Along` a curve or `At::When` at an instant;
    `gradients` is how far each is past its edge along the drawing's ways, an instant's by its slope
    in the numbers there with the instant held (`limits::slope`, the envelope theorem);
    `least_step` the least move for all of them to first order (Lawson and Hanson's dual); and
    `band_steps` takes the drawing to the nearest to where it stood that meets them, the rows solved
    again and the places looked for afresh, a step kept where an exact penalty comes to less.
    Nearest is by its numbers where it states a limit (`Measure`): where its points stand is one
    instant's.  A station of a march meets none of it (`follow::unlimited`) and judges no bound
    along a curve.
  - **Where**: the last of `System::steer`, so every caller has it.  Not met, the drawing is left
    where it is least broken and the status is `BOUND_BROKEN` or `LIMIT_BROKEN`.  A drawing with
    neither, or whose bounds all hold, solves to the same bits.
  - **Said** by `report::limits_text`, off `Diagnosis::limits`: read at the solved pose, not kept
    from the drive.
  - **Claimed** ([0.405]): `claim over t { m distance(>= 3mm) g }` is the same `Constraint` with
    `claim` set, made by `Walk::walk_claim_over` of each statement of the body that writes a bound,
    over a declared parameter alone; the rest of the body is the swept claim's.  It is no limit:
    `limits::stated`, which all that drives reads, leaves it out, and `limits::claimed` reads it as
    `limits::read` reads a stated one.  `Diagnosis::claims_over` has each, and one refuted is in
    `claims_violated` too; one that holds is in no list, being read and not proved.
    `report::claims_over_texts`, `claimsOver` in the JSON; `tests/claimed_bounds.rs` is the gate.
  - **Gate**: `tests/limits.rs`, against closed forms: the least move, a hump come up past the one
    brought down, one out of reach, two against each other, nothing free, several starts, a stretch.
- **General drives** (#391 S5, [0.143]): a joint's value that reads a declared parameter
  *drives* the frame by it — the value is a law, any expression of the parameter, and the frame
  stands at its joint moved by `law(θ)` at the roll `θ` (a screw risen `advance · law(θ) / 360°`).
  - **One clock**: a reading of the frame's motion over the roll reads the roll as that parameter,
    so the joint stands at the law's value of the roll rather than at the roll — a value of `t`
    alone is the frame undriven.  Stage 3's rule for a value that reads none stands: the joint
    runs with the roll, and the value is only where `x in f` puts what is drawn.
  - **The node** (`program::motions::motions`): where a frame's value reads a declared parameter
    (`runs`, the declared parameter its text reads) a `MotionDef::Driven { of, law, over }` is minted
    beside the joint's own node; `motions::carried` hands every reading of the frame's motion the
    drive (`driven`), and `x in f` the joint itself (`undriven`: `relations::carried_motion` and
    `solids::build::under_motion`), read at the value worked out where the drawing stands
    (`value_now`, `t` at the instant held) — so a row reads no law, and what is drawn in the frame
    is followed along `t` as stage 4 follows it.  A value reading two parameters is E103
    (`motions::values`); a drive over a parameter that is no `Angle` is read over the roll by
    nothing (`reading_of`, E080: the roll is an angle) and followed all the same.
  - **The law** (`motion::Law`): the value's text compiled once over the held numbers
    (`tape::Tape::compile_wide`, every name but the parameter where the drawing stands when the
    motion is read, as `Family::read` reads its axes; a name no held number is is refused) and
    read three ways — its value at a roll (`eval_num` over `f64`), its value and rate there off a
    Taylor jet (`eval_num` over `taylor::Jet`; nothing is differenced), and an enclosure of both
    over a stretch
    of the roll (`tape::eval_interval`, the fourth walker: forward duals over
    `interval::Interval`, failing closed for `tan`, the inverse trigonometry, `exp`/`ln`/`log`,
    the roundings, `atan2`, a power not a whole number, and a division, a root or a length's
    derivative reaching zero).  Angles in radians a radian; the tape's own trigonometry stays in
    degrees.
  - **In `Family`** (`motion::Step::{Rotation, Translation}::law`, the joint's step with its law,
    `MotionDef::Driven` read by `Family::read`): `at` stands the joint at the law's value and
    carries its rate by the chain rule (`driven`), `pose_at` the value alone, `bounds` encloses
    the joint over the law's enclosure of the interval (`MotionBounds::rotation`/`advanced` over
    it), and `inverse_point_speed_bound_over` scales each driven step's speed by the bound on the
    law's rate and its reach by the bound on its value — so the roll search through a body
    (`solid::roll`) and a swept field's minimum stay conservative under a drive.  A drive is no
    constant twist: `screw`, `turning`, `sliding`, `in_plane`, `in_frame` and `instantaneous`
    refuse one, as does `NormalVelocity` (`motion::contact`).  A sweep whose own motion is one
    driven joint is built exactly all the same, as the joint's sweep over the law's reach
    (`Law::range`, `solid::paced`, #684 L, [generating.md](generating.md)); one seen from another
    motion is the field's.  `solid::reads` keys a drive by its text and every held number.
  - **Refused** where a row would read it: `envelope::held::motion` read without laws (a
    meshing's own motion, a traced body's frames; E061 where the solve is told it cannot hold to
    the meshing), in `motion::unread_drive`'s words.  Through [0.157] a relation held to an
    envelope in space generated under one was refused too (E061), through [0.155] a carried point
    at a roll and its rate (`relations::carried_motion`, E080), and through [0.154]
    `program::generated::program_signed` refused a profile in the plane under one; #398 G (below)
    holds the first two and generates the third.  A meshing on no drive of its own reads the law
    its flank is *generated* under: a pinion's flank cut with the gear at `t + A sin 2t` leaves the
    gear lagging by `A sin 2φ` in the drawn mesh (`tests/meshing.rs`,
    `a_flank_cut_under_a_drive_lags_by_its_law`).  A graft carries a drive with its joint (`graft`), its law reading the
    parameter by name.
  - **A constant twist by what is stated** (`expr::Ast::affine_in`): a face family's carried rows
    are its motion's sweep (`solid::family::stated_carry`) only where the roll they state is affine
    in the running number as written; through [0.142] three samples (the ends and the middle)
    decided it, which `900deg · s + 30deg · sin(360deg · s)` passes.  A single joint at a monotone
    law sweeps the same surface at another pace (a sweep reads the path alone), and the B-rep still
    reads such walls off the stations as their screw's (`tests/carried_family.rs`,
    `a_law_reparametrises_its_screws_sweep`).
  - **Gate**: `tests/drives.rs` — a radial cam: the follower's roller followed along `t` against
    its law at every station (1e-9); the follower's drive seen from the cam against the closed
    form, its pose and its rate against a difference of it (1e-9, 1e-6); `MotionBounds` holding
    every sampled pose of every 15° stretch and the speed bound every sampled speed; the ball
    swept along the law as the cam sees it, its field's distance against the closed form's at
    points on, inside and outside the groove (1e-6); a tool placed at a roll and drawn in the
    frame; a roll through a blank found never short of the closed form's and within three steps
    of it; a law three ways (`a_laws_jet_and_enclosure_agree_with_its_value`, over every function
    the walker carries); the refusals.  `tests/expr.rs`'s
    `affinity_is_read_off_how_a_number_is_written`.
  - **Not built in stage 5** (the first two built by #398 B and C, below): the guide-following
    station words as frames driven along a path —
    a guide's frame (`std.stations.On`, `std.stations.Minimal`, `std.stations.Frenet`) is no joint
    at any value, its pose read off the guide's geometry and its derivatives (and for
    `On`/`Minimal`, integrated), so it needs a motion of its own kind in `Family` (the guide
    enclosed over a stretch for its bounds) and a sweep over a declared parameter that is no angle
    (`solid({ p | some s: p in sec at s })`, left unbuilt by stage 4); a relation the solve
    holds reading a drive (a
    law in a kernel's constants), built for a profile in the plane by #398 G (below) and for nothing
    else; a slide's value written as a length (it is an instant of the roll: `advance: 360mm` makes
    its degrees millimetres); and the app's timeline (stage 6, built by #398 L, below).
- **Faces swept over a declared parameter** (#398 B, [0.145]): one parameter axis for the face
  families as for the drawing.
  - **A face family reads its parameter as declared**: `solid({ p | some s: p in Station(…).f at
    s })` ([0.199], [0.205]; `p coincident(over s) Station(…).f` through 0.204;
    `sweep(Station(…).f over s)` through 0.198), `s` a `param s: … over (a, b)` of the document
    (`Walk::family_parameter`) or of the
    component the family stands in ([0.271]), its interval the family's.  The formal that runs
    is the one the call gives the parameter by name (`some s2: p in Tube(hose, std.x, r: r, s:
    s2).f at s2`:
    the argument is taken off the call, the formal left unbound as before) or else the one named
    as it, and it is of the parameter's kind (E103); the call gives it nothing else (E103).  The
    flattener records the formal by the instance's key (`Held::formals`), and everything after it
    is the family it was: the drawn station at the middle, `#f12.s` held, no solved value moved.
    **Nothing else a station in place is given may run** (#1728): a number of the call that reads
    the parameter is refused (E103, `walk_family`), since what a call gives is worked out once, and
    so is geometry of the drawing the parameter moves (`stations::reads_still`, by
    `followed::moves`), which every station would read where the drawing stands. Both say to name
    the station, `st := Station(…, s: s)`: it is the drawing's, and solved with it. A traced call is
    refused the number it runs alike. Gates
    `face_family::a_station_in_place_reads_nothing_else_that_runs` and
    `face_family::a_traced_call_is_not_given_the_number_it_runs`.
    `over s in (a, b)` in a family's brackets is refused naming the new spelling (`P::family`),
    and the printer writes `over s`.  A formal given a text kept over a family's running number
    answers for its name before the document's parameter of that name does (`settle_text`): the
    eased twist's `s: 3 * s^2 - 2 * s^3` reads `#f12.s` though the document declares `s`.
  - **A section may turn about its own side**: each station is to stand wholly ahead of the one
    before (`Family::ahead`, "crosses itself"), but for the samples on the line the one turns into
    the other about, at every station (`Family::hinged`, `HINGED` of the section's size): they sweep
    nothing, and the exact walls have no face there
    ([topology.md](../../rust/cad-kernel/contract/topology.md)). A section the line runs through is
    still refused. Gates `face_family::a_strip_turned_about_its_own_side_sweeps_no_wall_there` and
    `face_family::a_section_across_its_own_axis_is_refused`.
  - **A face of the drawing itself**: `solid({ p | some s: p in sec at s })`, the tool a face
    and no `under:` or
    `seen_from:`, is `SolidDef::Family` over the parameter itself (`build::drawn_family`): its
    `over` the declared `Running`, its station every entity of the drawing, the part its face
    reaches what each station solves (`solid::family::leg_part`, the prefix empty for a name
    under no instance), drawn where the parameter stands — the interval's start — and stepped from
    there (`step`: the run down from the start is empty).  `Walk::declared_interval` writes a
    non-angle parameter's ends for a sweep without refusing it; the elaborator refuses a solid
    swept over one (E103: the roll is an angle), but a `Scalar` under a frame along a path, whose
    number it is ([0.352], below).  A drive over a parameter that is no angle is
    left out of the motions read after the solve (`program::solid_diagnostics`): no reading over
    the roll reads it, and one that would is refused where it is made (`reading_of`).
  - **Drawn in a frame with a value** (`flatten::valued`): a body's statements whose `in`-block
    path names a frame the body gives a value (`fix(value == …) f`, matched by its text) are
    lowered before the walk.  Each plane such a declaration or instance is drawn in (the innermost
    frame of its path but the valued one) gets one twin per body, `#in<offset> := P in f`, walked
    as a reading at an instant is; the declaration is drawn in the twin and rides on the valued
    frame no more; and every reference to the plane (or a member of it) in a statement of the
    block — a declaration's children and membership, an instance's arguments, a relation's
    operands and arguments — reads the twin (`syntax::Relation::within`, stamped by the parser,
    keeps the blocks around a relation).  The twin's rows are `x in f`'s, row for row: its value
    read again at every station.  Refused: one drawn in the valued frame and no plane of it
    (E080).  `std.stations.Twisted` stays a point drawn in `n` (`t := x in turn`): drawn in the
    block it would stand in the twin, and `mapped` reads its targets in one plane.
  - **A frame declared in a valued frame's block** (#823, [0.207]): a frame declared bare in the
    block (`in (planet := frame)`) is ridden on and never read as a plane; it leaves the valued
    frames of its membership (`Membership::leave`), so it rides on none of them, and its joint
    turns about its axis as the relations hold it — held to what the block draws (the carrier's
    pin), where the value puts that.  A declaration in its block is drawn in the twins of the
    planes of its path, one per **train** of valued frames: `#in<offset> := P in carrier`, and
    where the inner frame has a value too `#in<offset>_2 := #in<offset> in planet` — turned about
    the carried pin after carrying, which is carrying after turning about the pin at rest — and
    rides on the inner frame where it has none.  A declaration in its block in no plane and
    not drawn (a solid, a face, an instance) rides on the inner frame alone.  Refused (E080): a
    statement in two valued frames the inner of which is declared outside the outer's block, and
    one in the inner frame's block outside the outer's, which no value would carry.  **A refusal of
    these is said of the statement the author wrote** (#1853, `misdrawn`), at it and once: by its
    name, whatever calls it writes in place (`Chained::InPlace`), and by what it is where it has
    none (`` `std.sets.Ball(…)` ``, `a line`), never by a key
    (`swept_over_parameters::what_a_valued_frame_refuses_is_named_as_written`).  Each
    twin's key is hidden, and what the source calls it (`std.top in carrier`, `(std.top in
    carrier) in planet`) is `Expansion::carried_planes`, the plane's name a diagnostic says
    (`Sketch::plane_names`, `planes::said`).
  - **A call in the block is carried whole** (#1866, `flatten::handed`).  A definition's body reads
    its formals and the standard datums of where it stands, and nothing else, so an instance stands
    where the values put it exactly where both are read as they carry them.  *A plane it is handed*
    — a standard one or an axis or the origin of one (`std.x` is `std.top.u`), one the document or
    the body makes, a formal's, a member of an instance; by position, by label, or in a group,
    which is then handed written in place — is read through a twin of its own, whether or not the
    block draws in it.  *A `std` its body reads*, or a body it calls does, is the world as the train
    carries it: `#world<offset>_<k>`, `std.top` drawn in the frames as a twin is, declared a frame
    and put last of what the instance stands in (`Membership::stands`), so its body's datums are
    `frame_datums`' of it.  A relation of the block that names what such an instance makes (a mate)
    reads the datums it names in the same way.  Blocks in the block, `repeat` and `when`, are read
    as it is; a `ring`'s centre is carried where it is a plane's origin, and one that is a plane's
    axis is refused (E080), a ring's axis being held where it stands (E023 where a body called in
    the block rings about its own `std.z`).
    A plane made of what is carried — over lines the block draws, or by an instance of the block —
    is carried with it and read through no twin, so nothing is carried twice (`carried_by`).  What
    is no plane and is drawn outside the block — a point, a line, a face, an axis the document
    makes — is read where it stands, and so is what is made of it alone.  A group a definition is
    handed and hands on whole, a plane of it read there, is refused by the statement that hands it
    (E080).  An instance in no plane of a single valued frame's block is refused as before.
    Gate: `tests/called_in_valued_frames.rs`, each case held to the same part drawn directly at its
    turned place, points and exact B-rep.
  - **Gate** (#823): `tests/epicyclic.rs` — a carrier and its planet, both valued over `t`, the
    planet's point and centre against the train's closed form at stations of the march to
    `EXACT`; the rest pose spun on its pin and the copy carried round (`spun := part at spin`,
    `shown := spun at orbit`) corner for corner the riding planet's exact B-rep at every station;
    and the issue's source, which says nothing, and twins named as the source reads them.
  - **Gate**: `tests/swept_over_parameters.rs` — the epic's helix as written (its value in the
    `fix` stage 3 settled on) against the screw's closed form at stations of the march along `s`
    to `EXACT`, against Pappus off its exact B-rep, every wall the surface its first rim sweeps,
    and corner for corner the thread `std.stations.Helix`'s station sweeps; the block's relations
    holding the drawing at rest at every station; the refusals.  `tests/face_family.rs`: a station
    drawn in the document and given the parameter sweeps the reducer's 5120 mm³, and a family's
    refusals.  The corpus is written over declared parameters (`lofts/`, `paths/`, the loose
    families, `turbine_blade.sv`; `lofts/thread.sv`'s thread is the epic's helix;
    `twist_drill/drill.sv`'s roll is a declared `t`) and every test of it passes unchanged in its
    numbers.
- **Frames along a path** (#398 C, [0.145], `motion/guide.rs`): a frame whose pose is read off its
  guide at the path's parameter — a motion of its own kind.
  - **Stated as a joint held along a path**: `g coincident f.axis`, `g` an arc, a spline, a curve
    or a curve traced in space (`motions::motions`, `Held::guide`), with
    `fix(ratio == ρ, advance == 0mm) f`, `ρ` 0 or 1 (E080 otherwise, and for an advance), makes
    `MotionDef::Guided { guide, frame, frenet: ρ == 1 }`; the statement states no row
    (`Resolver::guides`, skipped by `elaborate::constraints`) and the joint's axis is held where it
    stands.  `std.stations.Along(g, up: u, home: h)` (ρ 0) and `std.stations.AlongFrenet(g, home:
    h)` (ρ 1) make the frame `f`, draw it at its home square to the path and state the joint.
    **A line is a turn's axis, unless it was given as a path** (#880): where a `path` formal was
    given it (`Expansion::on_paths`) and the joint states ratio 0 and advance 0, about which no turn
    moves anything, the frame rides along it.  Taken for the axis it stood still, and a pin swept
    along the line was the pin (`chain_frames::a_solid_runs_over_the_paths_own_number`).
  - **A named chain of lines and arcs is a path** (#880, [0.351]; `Resolver::chain`, the guide a
    `Rail` of its links), its number running from 0 to how many links it has, link `k` over `(k,
    k + 1)`, as `path::Path::Chain` and a face family read one.  What is said of a chain at a place
    of it — the home's contact `m coincident(t == home) route`, its tangent, a step along it — is
    lowered to the link that place is on (`flatten::on_chain`), one past its ends E080, wherever the
    chain is drawn (a link in an instance is one name, `run.k1`:
    `chain_frames::a_chain_drawn_in_a_component_is_run_along`).  The frame
    is the links' slides and turns, each taken up where the one before leaves it (`guide::Chained`):
    they have no torsion, so that is the rotation-minimising frame itself, integrated nowhere.
    **A joint that is no tangency is refused, by the frame, the links and the place** (E080, past a
    sine of 1e-8): the frame would stand two ways there.  A closed chain is refused by name, and so
    is the path's own frame along a chain, a line having no centre of curvature.
  - **A solid is swept over the path's own number** (#880, [0.352]): a declared `Scalar` where the
    motion is a frame along a path, that undone, or one such seen from another
    (`build::along_paths`); an angle's interval is still read, in radians.
  - **Read after the solve** (`motion::guide::read`, `Step::Guided`), the motion the kernel's frame
    carried along a curve (`brep::trajectory::Along` over the path as its `trajectory::Guide`, one
    type for the kernel's callers and the drawing's): the path read four ways (`Path`: a
    line's and an arc's fraction of the run exactly; a spline, in a plane lifted or over points in
    space through `Sketch::spline_traced`, by its basis with three derivatives; a traced curve by
    `traced::at`, its third derivative a difference of its exact second — what a Frenet frame's
    rate alone reads); its home the parameter nearest the frame's origin (refused past 1e-6 of
    it: drawn off its path); `M(u) x = R(u)(x − c(h)) + c(u)`, `R(u) = F(u) F(h)ᵀ`.  ρ 0: the
    rotation-minimising frame integrated by double reflection over `GRID` steps laid from the
    home, any `u` one step from its nearest node, `ω = T × T′`; ρ 1: the Frenet frame read
    directly, `ω = T × T′ + τ |C′| T`.  `at` carries the rate (`envelope::Motion::of_parts`), `pose_at`
    the pose; an inverse is the step undone (`back`).  No constant twist: `screw`, `turning`,
    `sliding`, `in_plane`, `in_frame`, `instantaneous` and `NormalVelocity` refuse it.
  - **Swept, a frame along a line is the slide it is, along an arc or a circle the turn, and along
    a chain its links' slides and turns as one path of pieces** (#880 K1, `guide::carried`): a
    sweep under it over a roll within the path is carried along that, over the roll read from the
    frame's home, or a chain's own number (`Family::swept_over`), so its tool cuts by every road
    a slide's, a turn's or a toolpath's does.  A roll past the path's ends is left as it
    was, the frame standing nowhere there.  Gate:
    `guided_frames::a_pin_carried_along_an_arc_cuts_exactly`; `tests/chain_frames.rs`, grooves along a line, an arc and a line against the strip and its two half discs to 1e-9, homed
    on every link and at the ends, over parts of it, from its other end, and where the solver finds
    the tangencies; the pieces against the motion's poses and rates; the refusals.
  - **A solid's roll under one says its unit** ([0.342], #880, `solids::build::said_in_an_angle`):
    a bound or a pose written as a bare number other than 0 is E103, naming the radian to write,
    where the motion is a frame along a path, its inverse, or a relative motion of one
    (`follows_path`); a declared `Scalar` is the path's own number, and says so (above).
    Read in degrees, as a turn's is, it stopped a 57th of the way along.  Gate:
    `guided_frames::a_bare_number_of_a_paths_roll_is_refused`.
  - **Enclosed over a stretch** (`Along::stretch`): samples a step `w` apart, every point within
    `|C′|·w/2` of one and every turn within `|ω|·w/2`, `|C′|` and `|C″|` bounded over the whole
    path for certain — a line's and an arc's exactly, a polynomial spline's off its hodographs'
    control points — and `|ω| ≤ |C″| / min|C′|`; `MotionBounds` (`bounds`) and the speed bound
    (`inverse_point_speed_bound_over`) read it.  It fails closed for a rational spline, a traced
    curve, and the path's own frame (no bound on the torsion).
  - **What reads it**: a face drawn in the frame and swept as a declared parameter runs
    (`solid::family`, `Along`): at each station its samples and plane, and the exact walls' node
    numbers, carried by `M(s) · C_home · C(s)⁻¹` — the frame's chart as the drawing has it and as
    the part stands there — so a frame the station moves and one it does not are read alike.
    Refused: a relation the solve holds reading it (`envelope::held::motion`, E080), a profile in
    the plane generated under it.  A graft carries one with its path and its frame
    (`MotionDef::remapped`, #684 D: `solid_sweeps/path.sv`'s rebuild keeps it whole,
    `rebuild::keeps_everything`, asked by `every_example`), and leaves behind one along a
    curve traced in space, which its walk renumbers after the motions.  Today's station words
    (`std.stations.On`, `std.stations.Minimal`, `std.stations.Frenet`) still solve a plane at every
    station; the corpus is not moved onto the frames.
  - **A face of the drawing is carried from where it is drawn** ([0.372], #243): `solid({ p | some s:
    p in F at(under: m) s })`, `s` a declared parameter, is the face family `sweep(F over s)` with
    `SolidDef::Family::under` the motion `m` (`build::carried_family`), a frame along a path, that
    undone, or one seen from another (`along_paths`, as a solid's: any other is E040).  Its station
    is the drawing, which reads `s` where the section does, and `M(s)` alone carries it
    (`Along::drawn_in` none).  Gate: `tests/carried_along.rs`, a ring's area times its centroid's way
    along a line, an arc, a chain and a spline, on the path and off it; part of a path; a section that
    changes; drawn in a mirrored instance, its image built with it reflected; after a dimension
    changes; and the refusals, a section past the path's centre of curvature among them.
  - **Gate**: `tests/guided_frames.rs` — a rectangle in `std.stations.Along`'s frame swept over `s`
    against the same rectangle in `std.stations.On`'s plane, corner for corner and by volume to
    1e-9, along the planar spline (home-free) and the cubic in space (homed where `On`'s family is);
    the ribbon in `std.stations.AlongFrenet`'s frame against `std.stations.Frenet`'s the same way;
    the frame along a traced helix against the helix's rotation-minimising frame in closed form to
    1e-9 and its rate against a difference of its pose; `MotionBounds` holding every sampled pose of
    sixteen stretches forward and back and the speed bound every sampled speed; the refusals.
- **A drawing shown at an instant** (#398 L, [0.146]): the app's timeline and a drawing's
  `at t = 90deg`, one mechanism in the core.
  - **Standing** (`follow::stand`, `follow::home`, `Sketch::standing`): the drawing stood at `t`
    on the branch its march carried (`Followed::put`), remembering **home** — every parameter and
    every constraint's numbers as they were (a put works out again the numbers that read `t`).
    Stood at one parameter it is sent home from any other first (each is followed alone).  An
    instant not reached, or a parameter not followed, is refused and the drawing left at home.
    `home` puts the parameters back and works the texts out again; a sketch grown while it stood
    (a parameter vector is only appended to in place) keeps what was drawn where it was put, and
    one of fewer parameters is only forgotten.  **Standing is presentation**: `follow::followed`
    keys and starts a march on the drawing at home (`Standing::home` and its numbers), and a
    followed curve's polyline key reads home, so standing anywhere re-marches nothing and redraws
    no trace; `edit::commit_seeds` writes no seed from a drawing standing at an instant.  Never
    written to a document, never grafted.
  - **What is drawn in a valued frame stands where its value puts it** (#697): `n := x in f`,
    `fix(value == t) f`, is a `SolidDef::Placed` whose `at` is the value's text, worked out at
    elaboration (`value_now`) and **again wherever the texts that read held numbers are**
    (`expr::evaluate`'s `place_held`, over `Sketch::held_numbers`), one reading
    (`expr::placement_value`) — so `settle`, `home`, `stand`
    and a put at a station itself (`Followed::put`, which works the texts out there) all place it,
    and `home` puts it back; a value that does not work out at an instant leaves the last one
    standing.  A placement whose value reads `t` **reads `t`** (`follow::placed`): a drawing whose
    only reader is one is followed, a march of two stations, the drawing at home at either end of
    the interval, along which only the held number moves and nothing is solved (no
    `Followed::still`); a drawing where nothing reads `t` is refused as before, and a trace's
    lowering (`followed.rs`) and the ledger count rows alone.  A placement **moves its solid, never builds
    it again**: its shape key (`solid::ShapeKey`) reads each plane under it where the placements
    above put it, relative to a reference they put there too, and the placement's pose relative to
    that reference — the same at every instant — so a scrub moves the evaluation built at home
    (#412); a source that reads the world itself (a sweep, a region) is read as it is stated,
    beside that pose, and one of no face relative to the page the placements carry, so it moves
    too; a solid read under two placements is not one that moves with either.  The claim judge
    stands its copy of the drawing and reads it (`Poses::Stood`).
  - **An instant as written** (`follow::instant`): `90deg`, read in the drawing's units as the
    interval's ends are — the parameter's dimension, finite.  A drawing's `model m from "…" at t =
    90deg` (`drawing::Instant`, the parser's `instant`, one word as `t=90deg`) is a snapshot of its
    own, keyed by the file and the instant, solved at home and stood there (`drawing::compile`);
    refused at the import, saying why.
  - **A drag along a march** (`follow::Scrub`): a point taken hold of, its track read once off the
    stations (in its own plane, or on the eye's picture plane for a point in space), and each
    pointer walked to from the instant shown, downhill in distance, so a track crossing itself is
    not jumped and nothing past the march's reach is found; round a whole turn of an angle whose
    track closes the walk wraps.  The segment walked to and one either side are each fitted with
    the parabola in `t` through its stations and the next and the nearest instant on it taken (a
    chord's corner is nearer than its middle from outside a bend): no solve, a ten-thousandth of
    a degree on a crank at `COARSEST`.  A point that does not move as `t` runs is refused.
  - **What a timeline is told** (`report::parameters_json`, `parameter_json`): each parameter's
    name, dimension and ends, as numbers and as read, and whether the drawing itself reads it
    (`follow::runs`: a relation or a placement's value does, not only a solid built over it), the
    one question a march's own refusal asks; and a march's start and reach, its singular
    instant (`at`, `kind`, the core's `Singular::text`) and `parameter_text`, or why it is not
    followed.  The ABI is `gcs_parameters_json`,
    `gcs_parameter_json`, `gcs_parameter_stand`/`_home`/`_instant`/`_reading` and
    `gcs_scrub_new`/`_move`/`_free` (`gcs-ffi/src/parameters.rs`; a move stands the drawing at the
    instant found); the binding `web/src/core/parameters.ts`.
  - **Gate**: `tests/timeline.rs` — the four-bar stood at instants on its closed form (1e-8), its
    march the same `Rc` and its trace the same polyline wherever it stands, home to the bit and
    solving at `t = 0` again; an instant past the triple rocker's limit refused at home; no seed
    from an instant; the crank's pin dragged round past a whole turn and the coupler's midpoint
    finding their instants (1e-3°), a drag stopped at the limit, the fixed pivot refused; the
    JSON in the core's words.  `tests/drawing.rs`
    (`a_model_is_shown_at_the_instant_its_drawing_states`): a sheet measuring the rocker pin at
    home and a quarter turn on, the one-word spelling, the refusals.  The web suite's
    `timeline.test.ts` (the app's side, `app.md`).  `tests/timeline.rs`
    (`a_solid_in_a_valued_frame_stands_where_its_value_puts_it`, #697): #633's arm in a frame
    whose value is `t`, the only reader, followed over `(0deg, 90deg)`; stood at instants, the arm
    the evaluation built at home and the swung arm that built at home moved — never built again —
    standing where a fresh build does; in the post at `45deg` (-5) and clear home again (18); a
    sheet's `model m from "…" at t = 45deg` drawing it there.
  - **Not built**: several parameters stood together (H), an instant past a singular one (J), an
    envelope or a sweep re-read at the instant shown (a solid riding the drawing is evaluated
    where it stands, one drawn in a valued frame placed where its value puts it (#697), a swept
    field meshed at home), and a paper preview's own scrubber writing the `.svd`'s `at`.
- **The V-twin over its crank angle** (#398 K, [0.147]): each moving part drawn in its own frame,
  its pose a function of the crank angle.  `param t: Angle over (0deg, 360deg)` is bound to the
  crank's arm (`Crank(O, ref, theta: t)`); each bank's two statements place its cylinder's frame
  at the pivot and its piston's at the crown (`std.Turned`), and the disc's turns with the pin.
  Each part is written `in f.axes { … }` in its own coordinates — the frame's origin
  (`f.axes.origin`) its datum, its pin `on_u` — and called outside any `in` block, so it rides on
  nothing (W115); `Crank`, `Bank` and `Frame` draw their kinematics in the plane their operands
  are drawn in (`in o.plane`, #501).  The drawing is held (DOF 0, `1 DOF over t`) and followed
  round the whole turn.
  - **Gate**: `tests/coordinates.rs` (`vtwin_parts_follow_a_complete_crank_turn`): stood at every
    eighth of the turn, the crank pin at `(R sin t, R cos t)` and each bank's crown, cylinder
    corner, piston flank and eye where an oscillating cylinder's closed form puts them, read in the
    front plane (1e-6); each part's body the volume it had; every part sheet's labels unchanged;
    the assembly sheet at `t = 180deg` the sheet it was, number for number; `tests/examples_sv.rs`
    the counts (the pins drawn in their parts' frames) and DOF 0.
  - **Not built**: a part's solid evaluated in its own frame and placed by the frame's pose — the
    bodies are evaluated where they stand, so a scrub re-evaluates every moving part's (about a
    second an instant natively); and the march is taken again after every edit (1.3 s in the page
    for the V-twin).
- **The four-cylinder engine over its cycle** (`engine.sv`): `param t: Angle over
  (engine.dims.cycle, engine.dims.cycle + 720deg)`, cylinder 1's angle in its four-stroke cycle
  from the table's 400° round to it again, is bound to the crankshaft (`theta: t`, both throws and
  every pin's height in the side section) and to the cylinder head, both camshafts and every pair
  of valves (`cycle: t`), which work out each cylinder's angle in its cycle and each lobe's reach
  from it.  The drawing is held, drawn at the table's angle (so the sheet and each part's preview
  are as they were) and followed over the whole cycle, two turns of the crank (about 6 s
  natively).  Neither end of the interval is a dead centre: at one exactly (`t` a multiple of
  180°) every rod stands square to the world's axes and the kernel refuses its body and its cap (a
  bolt's hole touching a face of the edge-on outline), which a stand there shows as such.
  - **Gate**: `tests/engine.rs` (`the_engine_turns_through_its_cycle`): stood at every eighth of a
    turn over the cycle, cylinder 1's pin at `(R sin t, R cos t)` in the end section, each rod's
    small end at the slider-crank's height, and each of the sixteen valves `max(rb, dn cos φ + rn)`
    from its cam's centre, `φ` half its cylinder's angle from its lobe's centre in the firing
    order 1-3-4-2 (1e-6).
  - **Not built**: a rod's solid at a dead centre (above); the timing pulleys and the belt do not
    turn (a toothed pulley is generated, and turning one is a placement of its solid, not a
    relation); the bodies are evaluated where they stand, so a scrub re-evaluates every moving
    part's.
- **A frame the drawing moves** (#398 F, [0.150], `motion/track.rs`): a frame with axes and no
  joint, placed by relations on geometry the drawing moves as a declared parameter
  runs (`coupler := std.Turned(b, c) in std.front`), is a motion over it — so a sweep, an envelope
  and a placement read the followed drawing as they read a joint.
  - **Minted where a reading runs over a declared parameter** (`motions::frame_motion`'s `over`,
    `motions::followed`): `under:` or `seen_from:` naming such a frame in a reading whose `over`
    names a declared parameter (`motions::declared`, a `RunsOver` the flattener filled) is
    `MotionDef::Followed { frame, over }`, minted once; a placement at an instant and a point
    carried at one name no parameter and read the one declared where they stand, by the innermost
    component around them declaring any, else by the document (`motions::sole`).  Anywhere else the frame stands still, as every frame with no joint did.
    The roll is the parameter (one clock, as for a drive), so it is an `Angle` (`reading_of`,
    E080; the flattener's E103 says it first for a sweep).
  - **The track** (`motion::Track`, `Caches::tracks` against the march by identity): the frame at
    every station (`Sketch::basis`, its axes as columns) as its turn from the first station's, a
    unit quaternion (each sign the nearer to the one before), and its origin; **fitted** between
    nodes by the polynomial through the eight about the span (`WINDOW`, Lagrange's, over the nodes'
    own spacing), the quaternion normalised, so a pose and its rate are a few multiplications and
    nothing is differenced.  Two spans share their node's pose and not its rate, which parts there by
    the fit's error over a span's length; what is fitted to the motion to a ten-thousand-millionth (a
    ball's tube, square to the path's rate) sees a corner in that, so the degree is one that leaves
    none past what the drawing is solved to (#1752: by cubics no ball's sweep under such a frame was
    ever built, `a_coupler_curves_groove_closes_on_itself`); **refined** where read: the drawing stood at the middle of each span
    (`Followed::put`), the node kept where the fit strays there by more than `TOL` (1e-10) of the
    drawing's reach about the frame (its origin, and its turn times the reach), until no span is
    kept or `MAX_NODES`.  `Ride` carries it from where the frame now stands: `x ↦ R(t)(x − o) +
    c(t)`, `R(t) = R(q(t)) F_ref F_nowᵀ`.  Past what the march reached it is refused.
  - **In `Family`** (`Step::Followed`, `back` its inverse): `at` the pose and its rate (`ω = 2
    vec(q̇ q̄)`), `pose_at` the pose; no constant twist (`screw`, `turning`, `sliding`,
    `in_plane`, `in_frame`, `instantaneous`, `NormalVelocity` refuse it).  **Enclosed** span by
    span by the fit's Bernstein hulls (`Hull`, `controls`: the origin's control points, the derivative's,
    and the least the quaternion's length falls to), each whole span's worked out once when the
    track is made (`Track::spans`) and only a stretch's partial end spans per query
    (`Track::hulls`): `Ride::stretch` is a `trajectory::Stretch` for `MotionBounds`, built from its
    samples' extremes as a frame along a path's is (`trajectory::Extremes`), one sample at an
    instant, and the speed bound reads `Ride::speed_over`, each span's origin speed plus
    its angular speed times the farthest the box stands from its origin there or now — over a
    whole turn twice the true speed where one box over the turn was twelve times, which is what
    the roll search's evaluations go as.  `solid::reads` keys it by the march's key
    (`follow::march_key`) and where the frame stands.
  - **In the plane** (`generate::Op::Table`, #398 F): a profile generated under such a frame
    (`program::generated`, `Step::Table`, its node and whether it runs back, in the definition's
    key) reads a table attached after the solve (`Sketch::generated_flat`, remembered per curve
    against the rides it read and its plane in `Caches::generated`; `generate::with_tables`):
    `Ride::planar`, the turn now and the origin now, and at each node
    the parameter, the quaternion's scalar and its part along the plane's normal and the origin,
    in the plane — the same fit, read in `taylor::Jet`, `φ = 2 atan2(z, w)`.  A motion leaving the
    plane (a turn about another axis, the origin off its level) is E080 after the solve
    (`program::solid_diagnostics`), and draws nothing.
  - **A point carried by one** ([0.335], `program/moved_points.rs`) is written out in what a
    followed drawing is held to by, since no row reads the march: a **twin** of the point drawn in
    the frame's own coordinates (`Sketch::draw_held`), tied to it where the drawing stands (so it is
    carried from there, as a placed solid is by `Track`); the twin's trace in space, lowered
    (`followed::lower`'s `held`) with the twin's three numbers among its columns, after the free
    values; and a point on that trace at the instant, which the relation is stated of — three rows
    in space, and for a point drawn in a view at a stated instant its two there (`CKind::Level`
    along each of the view's axes), as a joint's `CarriedPointIn` is.  A trace serves every instant
    one point is read at under one frame.  Every followed point is lowered before any twin is tied
    (`elaborate::held_to_followed`), so no body is lowered over a tie.  None of it is declared,
    drawn or reported (`Sketch::carried_owned`, in `undrawn` and past `reconcile`).
  - **A frame riding on one** ([0.348], `motions::Leg`, `legs`): a path of frames
    ([frames.md](frames.md)) is read as legs, outermost first — a run of joints, or a frame the
    drawing moves.  Where such a frame stands is already where the drawing puts it, whatever it
    rides on, so of several before a joint only the **innermost** carries it: `[coupler, wheel]` is
    `C(τ)·J(τ)`, `J` about its axis where the drawing now stands, and `[coupler, wheel, grip]` is
    `C·J·C⁻¹·G` where the drawing moves `grip` as well.  Seen from another path, `o⁻¹·s`, what the
    two share is left out (`motions::parted`), so the wheel seen from its coupler is its joint, a
    constant twist that reads no march.
    - **Which frames the drawing moves is known once its rows are stated** (`followed::moves`): one
      some number of whose origin or axes is worked out, by the matching `upstream` reads, from a
      row reading the parameter.  A number something moving is only held to is worked out from none
      of it.  Until then a reading through a frame it may move (`motions::movable`: axes, no joint,
      not held outright) is a motion node of its own (`motions::borne`, `Resolver::borne`), its
      joints' alone, and `motions::settle` makes it its legs composed.  Where the parameter moves
      none of the path's frames the node is left as its joints', so a document that declares a
      parameter beside a seated gear reads the gear's turn as if it declared none.
    - A face swept over a roll of the set's own (`some r in (a, b)`) is not read over the parameter
      (`relations::swept_term`): the joint turns by `r`, the drawing standing where it is
      (`a_face_swept_over_its_own_roll_leaves_the_coupler_standing`).  One swept over the parameter
      stays the region its set says until its motion is settled, and only then is read as the
      revolution it may be (`defined::recognised`).
    - A profile in the plane is cut again under the settled motion (`Resolver::profiles`).
    - **A carried point** goes a leg at a time (`moved_points::Plan`): a run of joints is a joint's
      carried point to a place minted on the way, a frame the drawing moves the twin, the trace and
      the point on it, and one undone the same with its ends changed about, `y` where `C(τ)·y` is
      the place the leg starts at.  The relation is stated of the last.  It is **seen from another
      moving frame** so.  Every trace is still lowered before any twin is tied.
  - **Refused**: a point read by several motions at an instant the solve is left to find (E080,
    `moved_points::plan`: a joint's roll and a place along a trace are not one unknown); an
    envelope in space the solve holds to, a prism's side or a meshing under a frame riding on one
    (E080, `motions::settle`, `motion::unread_march`'s words); one at an instant outside the
    parameter's interval (E080, `motion::past`, a placed solid's words); a relation held to a
    profile generated under one (`constraints::validate`); a graft carries none.
  - **A trace in space**: `trace(m over t)` of a point in space is no longer E060
    (`entities::drawn_in_planes`): `Sketch::followed_world` is where the drawing puts it at
    `CURVE_STEPS` instants, in the world (`Caches::traced3`, against the march by identity and
    the stretch), drawn by
    `overview::scene3d` and in no view (`followed_points` reads none).
  - **Held to in space** ([0.329]): a relation naming one lowers it to a **traced body**
    (`followed::lower`'s `space`), the same block a planar one's locus is made of — the rows that
    move with `t`, the free values their columns — over whatever unknowns move, a point's lift
    among them.  A row reading a round no plane holds, refused where it is drawn (E060), is
    read for no columns (`Constraint::round_unplaced`,
    `a_circle_no_plane_holds_is_read_by_no_march`).  The body is a `TracedE` whose one argument is the followed curve and whose `pose`
    is those unknowns; the name reads it, so its contacts are a curve in space's (a point, in space
    or in a plane, a line tangent, a rate) and it is drawn once, by the march's points
    (`overview::traced_polyline`).  **It is carried from where the drawing stands**
    (`traced::Body::posed`, `View::carried`): solved at the home from the pose, both read off the
    sheet at every compile (`traced::consts_of`), and stepped to a place along its tangent, each
    correction judged one of the same branch's or the step halved — never solved from seeds, since
    the drawing is what picks the branch.  The last few readings are kept against every number they
    read, so a Jacobian marches nothing its residual did.  A graft carries it unlowered, as a
    planar one's.
  - **Gate**: `tests/followed_frames.rs` — a frame on a four-bar's coupler carrying the coupler's
    midpoint along the closed form (1e-8) and its direction with the coupler's, its rate against a
    difference (1e-5); `MotionBounds` holding every sampled pose of 24 stretches and the speed
    bound every sampled speed; a ball on the coupler swept along the coupler curve, its field's
    distance against the closed form's (1e-6), cut from a plate; a ball placed at 90°; a roller on
    the coupler, its envelope square to the coupler curve at its radius and on the near side of
    the instant centre (1e-6); an RSSR's coupler midpoint traced in space against its closed form
    (1e-8), drawn in the scene; a point held to it at an instant and at every station of the march,
    the body's place and rate at each degree of the turn, a line tangent to it, where it crosses a
    plane, and the coupler's length solved through it, their Jacobians against differences; a
    point on the coupler and one on the ground carried to six instants of the turn against the
    closed form's pose (1e-8), in a view by two rows, a plane whole, and the coupler's length and an
    instant solved through one; the refusals.
  - **Gate for what rides** ([0.348]): `followed_frames` again — a wheel on the coupler, five
    points, a placed ball and a sweep each 5° of the turn against the closed form (1e-8)
    (`a_frame_riding_on_a_coupler_turns_as_the_coupler_goes`); a frame with no axes and a point drawn
    in the wheel's block (`what_a_couplers_block_holds_rides_on_the_coupler`); points seen from the
    rocker, from a drum, and on a drum from the rocker
    (`a_carried_point_is_seen_from_another_moving_frame`); the wheel seen from its coupler and an
    idler on a frame at rest, each a constant twist (`a_wheel_seen_from_what_carries_it_is_its_joint`);
    a roller's profile under the wheel (`a_profile_is_generated_under_a_wheel_on_a_coupler`).
  - **A rebuild** (`graft`) carries such a motion with its frame, and what is made under it, though
    the parameter is the source's alone: a copy says which it lacks until it is elaborated
    (`followed_frames::a_rebuilt_drawing_keeps_the_motion_of_a_frame_it_moves`).
  - **In the library**: `mechanisms/coupler_mill.sv`, a ball on the four-bar's coupler milling the
    coupler curve into a plate, its field held to the closed form's curve
    (`followed_frames::a_ball_on_a_coupler_mills_its_curve_into_a_plate`) and its exact solid,
    the groove a ring, to its length (`a_coupler_curves_groove_closes_on_itself`).
  - **Not built**: an instant several motions share solved for, a jointed frame whose own axes the
    drawing moves (it is its joint's, about where that now stands), a roll through a
    body under one (the whole roll, `solid({ p | some t: p in tool at(under: f) t })` cut from a
    body,
    reads the roll about 0), and a meshing on one.
- **A profile in the plane generated under a drive** (#398 G, [0.155], `generate::Drive`): a
  turn or a slide in a planar envelope's motion whose frame's value reads a declared parameter
  stands at the law's value of the roll, so a cam is cut from its law.
  - **The program** (`program::generated::program_signed`): `MotionDef::Driven` compiles to its
    joint's own step (`Step::Turn`/`Step::Slide`, run back where the reading inverts it), marked
    with the law it reads, a `motion::Law` (`Law::carried`: its tape over the held numbers its text
    reads, as every law is compiled, where they stand when the profile is built).  A law reading a
    held number of the geometry (`HeldNumber::reads`), which the solve moves while the curve's
    constants do not, is E080.  The law's text and its numbers join the definition's key, so two
    profiles share a definition only under the same law.  The profile's last roll is one of its
    values.
  - **The encoding** (`generate::Generated`): a driven turn `[5, centre, ratio, law]`, a driven
    slide `[6, line, advance, law]`, and after the steps the laws, `[n, end, (len, flat…, n_x, x…,
    at)…]` (`[0]` for none; `end` where the outer vector holds the last roll), each read as a
    borrowed `generate::Drive` (`Law::drive`, whose `series` `Law::jet` reads too) — a contact on the profile carries them in its constants, so a relation the
    solve holds reads the law (`p coincident f`, `f tangent l`, `f curvature k`), and a prism's
    side under a drive (`extruded_envelopes`) is generated the same way.
  - **Read in `taylor::Jet`** (`generate::run`): the joint's roll is the law's series
    (`Drive::series`, over `tape::eval_num`) about a roll a hair (1e-9 of the roll) from `t` and composed back to `t`,
    so the profile's orders are as exact as at a constant rate.  **A corner of the law** (`abs`,
    `min`, `max`: a uniform rise meeting its fall) is read from above, and at the profile's last
    roll from below, so each piece of a profile reads the law on its own side of the corner,
    whatever the corner's spelling (the tape's `abs` takes the sign of the constant term, so
    which side a jet at the corner reads depends on how it is written).
  - **Gate**: `tests/drives.rs` — a radial cam cut under `5deg * (1 - cos(t))` and its pitch
    curve against the closed form at every degree (1e-9); a circle held osculating the cam, its
    radius and centre against the polar curve's radius of curvature less the roller's (1e-6).
    `tests/generation_examples.rs` — `generation/heart_cam.sv` written over `param t` with one
    law, `180deg - abs(180deg - t)`, in place of its two constant-rate slides: the pitch curve the
    uniform-rise spiral (1e-9), its halves meeting at the point, the profile's halves parting
    there by the spiral's lean either side (each half reading the corner on its own side), and the
    osculating radius unchanged.  `rates/pitch.sv` is cut from the same law, its march unchanged
    (`tests/drawn_cauchy.rs`).  `tests/cams.rs` (#483) holds the corpus written on it against
    closed forms: `generation/dwell_cam.sv`, a cycloidal dwell-rise-dwell-return in one law of
    `min`/`max` and one envelope per piece (1e-9, the pieces meeting); `rocker_cam.sv`, a driven
    *turn*, the roller on its pivot's arc (1e-9); `flat_cam.sv`, a line as the tool, the cam its
    support function and its bend `base + s + s''` (1e-9, a held osculating circle 1e-6);
    `sized_cam.sv`, the base circle an unknown solved through the law so the tightest bend is a
    stated radius (1e-6); `cam_plate.sv`, a prism's side under the drive holding a point in space,
    the plate's swept field changing sign there; and `mechanisms/cam_follower.sv`, the roller drawn
    in the follower (`x in f`) a roller's radius from the profile turned to `t` at every station of
    the march (and scrubbed in the web suite's `timeline.test.ts`).  A driven sweep seen from another
    motion is outside the classes exported exactly: `cam_plate.sv`'s plate is a field (one driven
    alone is its joint's, #684 L).
  - **Not built**: a meshing on one; a relation held to an envelope in space generated under one
    is held since [0.158] (below).
- **A point carried under a drive, held** (#398 G, [0.156], `envelope::held::Moving::driven`):
  `X coincident x at(under: f) τ` and `X coincident(under: f, t == τ) x`, `f` driven (or seen from
  another frame, `seen_from:`), hold `X` where the joint stands at its law's value of `τ` — the
  one clock, as every reading over the roll.
  - **The motion** (`held::motion` with laws to collect): `MotionDef::Driven` is its joint's own
    step again, over the same axis columns, and the law (`motion::Law::held`: its tape over the
    held numbers its text reads, as they stand) is recorded against that step; an inverse of a
    driven joint runs back at the same law.  Read so by what carries a point
    (`Constraint::motion_parts`, the roll's seed `infer::carried_roll`, `validate`) and, since
    [0.158], by an envelope in space (`held::Parts::of`, below); a meshing's own motion and a
    traced body's frames are read without laws, and refuse a drive as before.
  - **The constants** (`held::encode_motion`/`read_motion`, both over the borrowed `held::Driven`,
    `Moving::drives`): `[n, steps…, laws, (step, len, flat…, n_x, x…, at)…]` — the steps as
    `encode_steps` writes them, then each driven step's law — what `screw::rows` (after a stated
    roll's `[free, m, c]`), the rate of a carried point (`contact_rate`, `Source::Carried`) and a
    traced body's carried rows (no laws) read alike.
  - **Read in Taylor arithmetic** (`held::law_of`): a driven step's roll is the law's series about
    the roll's value (`Drive::series`, degrees), turned to radians and composed with what the roll
    carries besides its value (`H2::chain`) — so an owned roll's column reads the law's rate, the
    Jacobian is exact by forward differentiation, and `rate(X over t)` reads the law's rate by the
    chain rule.  Nothing is differenced.
  - **Refused** (E080, `relations::carried_motion` in `Moving::driven`'s words): a law naming a
    number the drawing does not state, an unknown the solve finds (`Law::read`, which says so
    rather than the tape's wording), or a number of the geometry (`Law::held`).
  - **Gate**: `tests/drives.rs` — the follower's roller carried to six stated rolls under the
    follower and seen from the cam against the closed form (1e-9), the system's Jacobian against
    differences; the instant the follower has risen 3 mm, the roll left to the solve and held
    `BASE + 3` from the cam's centre, against `acos(0.4)` (1e-8); the roller's rate seen from the
    cam against a difference of the closed form (1e-7); the refusal.
- **An envelope in space generated under a drive, held** (#398 G, [0.158], `envelope::held::Parts::of`):
  `p coincident g`, `g := envelope(skin over t, under: follower, seen_from: cam)` with `follower`
  driven, holds `p` where the moving source touches its envelope, the driven joint standing at its
  law's value of the place's roll — and so every relation at a point held there (its normal, a
  line or a plane touching it, its curvature) and a flank's regularity within a blank.
  - **The motion**: `Parts::of` reads the envelope's motion as a carried point's is
    (`Moving::driven`: laws collected, and a turn about a point of a view as `Step::Turn`, the turn
    about the line through it square to the view): a cam spinning in a view seen as a turn in space.
  - **The constants** (`held::consts`, `Layout::read_any`): past the source's header, the motion
    as a carried point's is written (`encode_motion`/`read_motion`, from the step count on), so the
    laws follow the steps — a count of none where there is no drive.  `Layout` borrows them (`Layout<'a>`, its
    `laws` the `held::Driven` of `encode_motion`), and `held::pose` stands each driven step at its
    law's value of the roll through `held::poses` — the contact's rows, its seed (`held::seed`), the
    envelope's frame (`contact_rate`, `Source::Envelope`), a meshing's generated flank and a
    regularity's search alike.  A law with no value at the roll is no pose (NaN), not the source
    standing still.
  - **Read in Taylor arithmetic**, as a carried point's (`held::law_of`): the place's roll carries
    its derivatives into the law's, so `n · ∂X/∂t` reads the law's rate and the curvature its
    second order, and the Jacobian is exact by forward differentiation.
  - **Refused**: a law reading an unknown or a number of the geometry (`Law::held`, E061 where the
    solve is told it cannot hold to the envelope); a meshing whose own motion is driven
    (`meshing::Parts::of` reads it with `Moving::of`, no laws), E061.
  - **Gate**: `tests/drives.rs` — a ball whose radius is an unknown, its side swept under the
    follower as the cam sees it, held through a point stated off the path: the radius against the
    point's distance from the path `seen` (1e-9), met at the roll whose point is nearest (60°,
    1e-7); a line held along the tube's normal there runs from the path's point through the point
    (1e-8); both systems' Jacobians against differences; the meshing's refusal.
    `tests/held_envelopes.rs` — an envelope under a spin about a point of the top view holds its
    contacts where the turn about the line through it square to the view does (1e-9).  A flank's
    regularity and a meshing's generated flank read the same `Layout`, ungated under a drive.
