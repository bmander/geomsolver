# The solver

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `kernels.rs`,
`system.rs`, `solve.rs`, `diagnose*`, `decompose.rs`, `cgraph.rs`, `sparse.rs`, `cholesky.rs`,
`amd.rs`. An issue number (#n) or a spec version ([0.n], see the [language
changelog](../solvent-changelog.md)) says where a rule came from.

- **An intrinsic row is derived from the model, and stored as a cache of it** (#831,
  `model/intrinsic.rs`).  A row the drawing adds itself — an axis's unit and foot, an arc's ends
  on it, a plane's axes through its place, a frame square, along drawn lines or standing where
  they meet, a normal's three, a lift, a twin's tie, an arc's or a circle's plane in space, a
  development's held length — follows from a field of the entity it is about, and
  `Sketch::rows_of(owner)` is the one place one is made: `Owner` (`Axis`, `Arc`, `Frame`,
  `Normal`, `Lift`, `Twin`, `Round`, `Developed`) is matched exhaustively there, so a new
  structural fact does not compile without its derivation.  A constructor sets the field and
  calls `Sketch::derive(owner)`, which replaces the owner's rows with `rows_of` — a row still
  implied keeps its place and id, one no longer implied gives them to a new row of its kind or
  goes, the rest are added last — and a pass that changes structure changes the field and
  derives again; nothing edits an intrinsic row.  Each row says whose it is
  (`Constraint::origin`, `Origin::Intrinsic(owner)`; `is_intrinsic()` for the readers that ask
  only stated or not) and stays in `constraints`, so the solve, the block order and the
  diagnosis read one list.  **No reader infers structure from an intrinsic row**: a plane's
  axes along lines are `Chart::along` (`Sketch::axes_along`, `built_through`), a frame's
  squareness `Chart::square`, a round's points and gauge its `RoundIn` (`Sketch::stands_for`,
  `round_gauges`).  A constraint record from a binding states a row and never an intrinsic one
  (`report::constraint_from_json`), and `Constraint::remapped` copies none.  Should a cached row
  ever disagree with its owner, computing the rows inside `System::new` is the further step; the
  gates in app.md would show it.
- **A recorded root choice is one record of one triangle** (`decompose::branch_record`).  `ccw(a, b,
  c)` ("c left of a→b") is the same fact as `ccw(a, c, b)` with the sign turned, so a record is
  **canonical**: point indices ascending, the sorting permutation's parity folded into the sign
  (else `apply_gauge` and `Step::stated` write different keys).  Every writer goes through
  `branch_record` — the elaborator, the plan's `branches`/`apply_branches`, `graft`,
  `Part::branches_out` — and `io::from_json` **re-records** what it reads, so older documents
  migrate on load.  `tests/decompose.rs` and `tests/order.rs` are the gates.
- **A stated root choice is enforced; a recorded one is not** (§9.6, #157, [0.161]).
  `Sketch::branches` mixes what the document states with what the plan records (a non-sticky
  replay reads the seeds' turn and writes it back), so the elaborator writes each agreed
  `ccw` twice (`Gauges::choose_all`): into `branches`, which the plan replays, and into
  **`Sketch::orientations`**, the statements alone, canonical the same way, saved (JSON
  `"orientations"`, only where there is one) and grafted beside `branches`.  Only `orientations`
  is enforced, so no drawing whose cache disagrees with its seeds changes.  It is held as a bound
  is, by the same machinery (`solve/orientations.rs` over `bounds::carry`, the Newton crossing
  `across` is): `orientations::holds` is the verdict — the triangle's least height (twice its
  signed area over its longest side), signed by its turn, holds only beyond `bound_tol`, so three
  points the drawing puts on one line turn neither way and break it; **the triangle is read in the
  plane its points are drawn in** (`orientations::plane`: each there, or by a twin), a point in space
  (a tangency's contact on a set) at its foot there, and one with no such plane is E040
  (`apply_gauge`; #109, `tests/bounded_sets.rs`) — never a space point's world x and y beside a
  drawn one's coordinates; `cross_bounds` carries the
  point of a broken one on the seeds (the last of the three, in the key's order, with a coordinate
  the solve moves; its twins and lifts with it) to its mirror in the line through the other two,
  or half that line's length onto the stated side, and `program::elaborate` elaborates again from
  there (`crossed_seeds`) — **but not across a line through a point nothing seeded** (#904 A13:
  `SourceMap::unseeded`, a point the source wrote no seed for still where `scatter` minted it,
  whose bearing is its creation order's, so a side read against it is noise that carried hinted
  points wherever the count of points before it pointed); `System::steer` steers a broken one
  after the bounds (a `Choice`, one budget of `STEER_ROUNDS`), from the start and then the
  solution, kept only where it solves and holds, and where crossing one point at a time leaves
  one broken — a figure turned over, its orientations broken together — the block search runs
  as for a bound; still broken, **the rest of the figure follows the point carried** (#1056,
  `System::led`: a corner level with another is brought back by it, and is solved in a block of
  one root): each broken choice's point, bound or orientation, is stood where it holds and held
  there, the drawing solved as near as it comes and then let go and solved, kept only where it
  solves and every choice holds (`a_figure_follows_the_corner_a_choice_carries`); still broken,
  `success` false, status **`ORIENTATION_BROKEN`** (7, "a stated orientation
  does not hold"; a broken bound is said first), `Diagnosis::orientations_violated` (keys; report
  `orientationsViolated`), the CLI's `orientation broken: ccw(a, b, x)`
  (`report::orientation_text`).  `PlanSolver::solve` replays a stated choice as stated over its
  cache, falls back to the numeric solve where its root breaks one, keeps no `ORIENTATION_BROKEN`
  result, and writes the stated sign back to `branches`.  The block pass's root search
  (`blocks::Search`) reads the stated orientations beside the bounds, each deciding the block
  that solves the last of its triangle's coordinates (a block holding a contact is started within
  its bounds alone, `start_within`).  A drag (`retry` off), a drawing stating none and one whose
  seeds keep theirs solve to the same bits; a traced body's are the locus's at its anchor
  (`locus`), and its drawn instance stands where they hold.  The component classifier still
  applies them itself to the roots its probes find (`boundary::search`: a probe steers nothing).
  `tests/orientation.rs` is the gate.

- A constraint may own *unknowns* of its own: a `SpecKind::Param` slot in its `spec`, allocated
  by `Sketch::add` and moved by the solver like any other parameter.  The slot holds a seed
  number on the way in (what a document stores, `graft` copies, and `constraints::seed_param`
  supplies when omitted — the `Param` counterpart of `infers_arg`) and an index into
  `Sketch::params` once added.  It is not a stated value: `describe` leaves it out, both bindings
  publish it read-only, `same_constraint` ignores it.  `Sketch::remove` retires an orphaned one to
  `fixed` (a parameter no equation mentions is no DOF); the rebuild walk reclaims the slot.
  **A contact's place may be shared** (#70 part 2): `t == s` over a declared unknown (`param s:
  Angle hint(318)`, or an unbound formal) is `syntax::Arg::Tie` seeded by the declaration
  (flattener; a `hint(t:)` beside it is refused in `assemble`), then
  `Arg::Shared`, which `Sketch::add` turns into one `Param` per name for every contact on that
  curve (E040 otherwise). **A name is one unknown, whoever reads it** (#75, #243, [0.270]): places
  stand in `Sketch::free_vars` beside the numbers ([numbers.md](numbers.md)), and a name may be
  both, whichever came first, scaled as the place is and kept while either reads it; the two must
  be one kind of number, a curve's own running number or a bare one (`constraints::place_reads`,
  `Fault::Place`, E040). `expr::free_param` allocates and revives them, `expr::evaluate` retires
  them, and `Part` follows and pairs them by name, so a part that reaches one reader of a name
  reaches them all. Which are places, and along what, is read off the contacts (`Sketch::places`),
  never kept; `free_numbers` are the rest and those a number is read of too. A component's formal
  that is only a place is an unbound formal as any is (`parts::instances`), no freedom of the
  definition's own (E108). `graft` and `lift` read `Sketch::owned_arg`, the JSON `"shared"`.
  `tests/shared_contact.rs`.
  **A place tied to it by a number is derived, never a row** (#75): `t == s + 120deg` (`Arg::Tie`'s
  `m`, `c`; the JSON's `times`, `plus`) owns a `Param` of its own that `Sketch::ties` works out
  from the unknown, folded into its column as a ring's copy is (`Sketch::derived`), so any number
  of places tied to one unknown are one freedom. A tied contact off its curve's end moves the
  unknown back (`curve::clamp_contacts`); the unknown lives while a contact owns it or a tie reads
  it. A joint's `ratio`/`advance` takes the bare name alone.
  **A point at a fraction of a line's run or an arc's turn** (#248, 0.82): `m coincident(t == 0.25)
  g` is `PointAlongLine` / `PointAlongArc` (twins in space `PointAlongLine3` / `PointAlongArc3`,
  `reading::in_space` carrying the place), chosen in `infix_op` only where `t` is written (a pin or
  a seed, `relations::settle`'s `sel`), so plain `coincident` pays no column; kernels written once
  over `Num` (`kernels::arc_bearings`, which `taylor`'s arc length reads too). `CKind::place_on` /
  `Constraint::place` are the one reading of a contact's place on any carrier (spline, curve, run):
  `contact_carrier`, `param_scale`, `System::new`'s scale; `fraction_slots` / `fraction_contact`
  the runs' own; `seed_param` (the point's foot, its bearing), `contact_speed` (the run's length).
  A line's runs on past its ends (as `PointOnLine`); an arc's is clamped to `[0, 1]`
  (`clamp_contacts`; `System::on_arcs` turns the rehome on) and a pin outside is E040 (`constraints::on_the_arc`, asked by `validate` and before
  `seed_omitted`); a circle with `t` is E040. A shared fraction may span lines and arcs
  (`shared_on_one_curve`), never a curve's parameter. A traced body takes a line's fraction pinned
  (`compile_trace`: a pinned `Param` slot a scratch Param on a `w` tape column; the flattener
  keeps a pin's text in symbolic mode,
  `settle_arg`). `tests/fractions.rs` is the gate (with the lofts probes' stations).

- `Param::scale` is the world length one unit of a parameter is worth — 1 for a coordinate or
  radius, the curve's mean speed |C'| for a curve parameter (read by `System::new`).  `System`
  solves in `z = x * col_scale`, so trust region and minimum-norm step measure world units;
  unscaled, tangencies stall as a drawing grows.  All-1 systems take the untouched path.
  The sparse step is `(JᵀJ + εI) p = −g`, ε of the largest diagonal (`newton::normal_step`), which
  holds back a direction whose eigenvalue is near ε, so a DogLeg converging on one creeps to its
  iteration limit (the spiral bevel's polish: a hundred iterations at 0.86 each).  A document's
  solve refines that step toward the Gauss–Newton step (`newton::refine`, iterated Tikhonov: the
  error is `ε p`, each correction one solve with the factorisation in hand) while ε holds it back
  more than `REFINE_TOL` of `‖g‖`; a step ε barely touches is left to the bit, nothing is added
  along the null space, so the least change stands, and a drag (`SolveOpts::document` false) is
  never refined.  A λ far under ε is past that: it does not show in `‖g‖` beside the rounding of
  the rest, and `ε / λ` corrections would be needed.  So **a solve that creeps has its step
  finished** (#1751; `TrustRegion::crept`, `newton::finish`): once a whole step has done what its
  model said and left more than `CREEP` of the error, the next is taken on by conjugate gradients
  on `J p ≈ −r`, the factorisation in hand their preconditioner, measured on the residual.
  One that comes to a direction J is short of rank in, or does not settle in `FINISH_MAX`
  corrections, is left as it was (`sheet/hook.sv` again, which creeps over such directions: run to
  the end of thirty-two it was a quarter more work for the same step).
  `meshing_problem.sv`, λ about ε/800, was taken 4% of the way a step and stopped at the iteration
  limit, `UNSOLVED` with every row reading as holding
  (`meshing_problem::the_drawing_opens_solved`).  A solve that does not creep is left alone, on
  purpose: a seed's near-singular column can put ε over every other column's scale, and ε is then
  the damping that keeps the first step in its linear reach
  (`meshing_problem::a_damped_first_step_is_not_finished`, `sheet/hook.sv`).
- **A dense column is factored last** (#440, `sparse::order`).  `Ata` orders JᵀJ by reverse
  Cuthill–McKee, which on a column touching most of the others (one unknown every instance
  reads: a free margin, a pitch) puts all it touches in one level and interleaves every instance
  with every other, a factor close to dense and a solve cubic in the instances.  A column of more
  than `max(16, 10·√n)` neighbours (AMD's rule) is left out of the search and appended last in
  index order, so it costs one row of L.  With no such column the order is RCM's on A as it
  stands, and nothing in the library has one.  `tests/many_instances.rs` is the gate: the factor
  of the plates with the margin free within 2× the fixed plates', at 100 and 200, and no case of
  the library with a dense column.
- **A band order that fills is given up for minimum degree** (`sparse::Factor::new`, `FILLS`). Where
  the factor under RCM holds more than three times A's own entries, `amd::order`'s is counted too and
  taken where it at least halves it; any other drawing keeps RCM's order, and so its every step to
  the bit. A face family's level, all its points in one plane that moves, was such a drawing:
  Benchy's hull, 751 unknowns, filled 108,000 entries of 21,000 and took 16 ms a step at each of 133
  stations, three times an elaboration. Gate:
  `many_instances::a_band_order_that_fills_is_given_up_for_minimum_degree`.
- **A mesh's system is factored by supernodal Cholesky** (#510, P1; `cholesky.rs`, `amd.rs`).
  `Ata`'s band order fills a tetrahedral mesh like `n^{5/3}`; `Cholesky` orders a symmetric
  positive definite `Symmetric` (its lower triangle by column; an assembly's upper entries are
  ignored) by approximate minimum degree (Davis's `cs_amd`, a column dense by
  `sparse::dense_limit`, `Ata`'s rule), postorders the elimination tree (the same fill, the
  supernodes consecutive) and factors `PAPᵀ = LLᵀ` left-looking, a dense panel per supernode.
  `analyse` reads the pattern only and `factor` the values, gathered by position into the
  panels, so a mesh moved within a solve refactors without its
  analysis.  A kernel keeps nothing between calls, so `cholesky::assembled` remembers it: the
  last `KNOWN` (4) patterns a thread assembled — how its triplets are summed (`Summed`: the
  sort's order, each triplet's entry) and their analysis — reused for the next assembly whose
  triplets come at the same places in the same sequence, every one checked.  `from_triplets` sums
  in that same recorded order, so a remembered analysis changes no bit: the drilled plate reads
  the same safety, to the last figure, at under half the time an evaluation.  A pivot within the rounding of its own computation (`r_j·ε·a_jj`, `r_j` row j's
  count in L: Cholesky's backward error) or not positive is `NotPositive`, naming the column of
  A.  That is all the factor promises: a free body's rigid-body modes fall under it in AMD's
  order, but in a band order they can round just above it while a slender supported body's
  pivots fall to 1e-9 of their diagonal honestly, so no pivot ratio separates the two and naming
  a freedom is the diagnosis's (#510, P7), from the supports.  The gates are in
  `tests/linalg.rs`: L entry for entry against `nalgebra`'s dense Cholesky of the same PAPᵀ under
  every order, with the property `PAPᵀ ≈ LLᵀ`; a stiffness of linear tetrahedra solved against
  the reference's dense solve, refactored on the same pattern; AMD's fill under half RCM's on a
  20³ grid, the gap widening with the block, and under 0.85 of it on the 3630-unknown block; a
  zero and a negative pivot refused, a supported body's pivots all fair; a dense hub ordered
  last, unfilled.
- "Solved" is `System::max_relative_residual <= 1e-6`: each row's residual over its own units,
  its kernel's power of **its own size** (#492, `system::Sizes`, `System::row_size`): the longest
  side of the box round the points it reads, or its largest radius, at least a tenth of the
  largest number it reads (`system::OFF_ORIGIN`: rounding is in proportion to that, and the
  fixtures solve to 1e-12) and a unit, at most `max(1, extent)`, and the larger of its size where
  the system was compiled and where it is judged.  A point standing more than `system::FAR_OUT`
  (100) times the size of the rest a row reads outside their box is left out of the row's size
  (`x` far out on a run, `(x − s) × (e − s)`, is judged at the run's size); a row reading no
  point and no radius is judged at the extent.  Never one absolute threshold — kernels are of
  degree 0, 1 and 2 — and **never the drawing's extent alone**, which one far-out point stretches:
  seeded 1e6 mm out, a contact a micrometre off its 20 mm circle read as 5e-14, and a belt of
  equal circles held to meet, which has no solution, as solved with its claim a theorem.  **The
  iteration steps on the extent**: `residuals_into` and `compute_csr` divide every row by
  `row_scale` (`max(1, extent)^degree`), so the dogleg weighs an `angle` row and a `distance` row
  alike (issue #43), and `System::judged` multiplies a row back to its own size.  A test comparing
  against a kernel multiplies by `row_scale` to get the raw residual.  A failed document solve
  whose every row holds over the extent and not over its own size stopped where the extent read
  what it left as solved (a gradient of `1e-16 / extent` after one step); it is solved on with
  `row_scale` at the rows' own sizes (`System::scale_rows`, `System::at_own_sizes`), kept where
  that settles nearer to holding, no more than `RESIZE` times as wide (a point run off to
  infinity reads as holding at any measure) as it began, and put back over the extent either way.  The
  violated rows (`constraint_errors`), a claim's test and a witness block's read the same sizes;
  the rank keeps the extent (below).  Corpus: no solve's outcome moves (`turbine_blade`'s areas,
  in the 16th digit: a failed station's retry kept by the new measure); `maxResidual` is it.  `tests/far_seed.rs` is the gate, `tests/size_measure.rs` the measurement.
  **A rate's rows carry the degree of what they compare** (#365, `contact_rate::Word::degree`, by
  the source's `Form`): a carried point's rate across or along a line a velocity, degree 1, a
  length a radian of the roll, so the rows stay regular where the point stands still (on the axis
  of a screw of no pitch); a traced curve's tangent and a meshing's path of contact the line's
  direction against the unit rate, cosines, degree 0, as their own kernels were; a curve's in its
  view `(C′ × (B − A))/‖B − A‖`, degree 1; a rate's distance, degree 1; a direction against a
  surface's normal (`normal`, `plane`, `in_plane`) cosines, degree 0; a section's circle and a
  curve's centre of curvature, lengths.  A rate never owns an unknown: its slot is its contact's, and its
  other columns are that contact's and its source's.
  `System::stationary` tells apart two non-solutions: at a stationary point the residual is what
  the constraints cannot agree on (a conflict); elsewhere the solver merely stopped, the
  diagnosis solves a scratch copy, and a consistent drawing is `State::Unsolved` — no conflict
  set, no culprits, the unsatisfied rows listed.  **The conflict search asks the same of its own
  trials** (`diagnose::minimal_conflict_set`): only one the solver can take no further, its
  rows not holding, is evidence: at rest, or out of steps and brought less than a tenth nearer by
  as many again (`CLOSING`), up to `ROUNDS` times over.  One still
  closing after that, of no more than `DENSE_MAX` unknowns, is taken to its rest by Newton on the
  squared residual with its whole second derivative (`newton::to_rest`), since the trust region
  creeps where what is left is not small
  (`a_rod_too_long_is_named_where_the_solve_closes_slowly`).  **And one met only as an unknown runs
  off is evidence** (`Trying::runs_off`, #1763): that unknown held where it ran to, and at twice,
  four and eight times that, what the rest leaves falls by one power of it, never to nothing
  (`what_is_met_only_at_infinity_is_a_conflict`, `a_rope_that_hangs_nowhere_is_named`).  No limit
  of time or of steps decides.  One still closing otherwise shows nothing, so a consistent drawing whose
  trials run out is `Unsolved` too (`a_trial_out_of_steps_is_no_conflict`).  It tries the
  candidates all at once, then adds them in runs that double and drops them by halves, some
  `k log n` solves for a conflict of `k` among `n`; only one alone is ever named
  (`a_conflict_among_many_rows_is_its_own_rows`).  **A trial at rest may be at rest in a bad
  place**, so a set is named only where it does not hold apart from the drawing, or else with the
  rows held beside it as it was found (`by_itself`): tried from where it holds without one of its
  statements, and from scores of poses farther and farther off, as many as a set so small allows
  (`ROWS_ALONE`), more of them refused than stopped short, since a pose where a row has no reading
  says nothing; and only those of it the refusal needs are named (`needed`;
  `a_trial_at_rest_in_a_bad_place_is_no_conflict`,
  `a_frame_that_closes_in_another_shape_is_no_conflict`), whatever other conflicts the drawing has
  (`of_many_conflicts_one_is_named`).  Where it holds after all, the search is made again from
  there (`AGAIN`); where nothing is shown, another
  conflict is looked for beside the first, until `WORK` rows have been solved or the rest solves,
  and what was taken away is put back from there (`OFF`).  A drawing no
  conflict is shown of is `Unsolved`, at rest or not, and its summary says none was found.  A page
  leaves the search to a worker (app.md): its diagnosis is made with `DiagnoseOptions::behind`, which
  says only that one is called for (`Diagnosis::searching`) and solves nothing, and again with what
  was found (`Searched`, `diagnose_found`; `a_search_left_to_another_is_read_with_the_rest`): the
  solves that say whether to search at all, a scratch one and those for a length below nothing, are
  the search's (`what_says_whether_to_search_is_left_with_the_search`).  The rows are asked first, no
  trial steered to a stated orientation; where they hold together, they are asked again **with the
  turns stated** (`minimal_conflict`, `Diagnosis::conflict_turns`, #1763), each a member of the set
  like a row.  Rods close in as many shapes as their triangles turn, so a trial whose rows hold is
  walked from shape to shape, a point of a stated triangle carried to its mirror and the rows solved
  again (`Trying::turned`), before it is refused for a turn
  (`a_linkage_that_closes_the_other_way_round_names_its_turns`, against its shapes enumerated).  An
  energy proven to have no least is named with no search (curves.md).  Before either, a failed drawing whose failing
  driven deflections are all out of reach of what drives them (`System::stop_at`, at the
  pose or where the scratch solve stopped) is a conflict of those rows, said with why
  (`Diagnosis::out_of_reach`), and no conflict search runs; a solve whose first attempt stops so
  runs none of its `RETRIES` (`analysis.md`, a requirement out of reach), nor one that stops
  folded on a region's mesh (`Stop::Folded`), whose meshes are made again where it stopped
  after `RECOVERIES`, up to `REMESHES` times (`System::remeshed`; `analysis.md`, a region is
  meshed again).  A drawing still at its mesh's edge then is said as one out of reach is.
- Its Jacobian twin: rank and null space are judged on `System::conditioned` — hard rows over
  `extent^(degree−1)`, columns in world length — against one absolute, dimensionless
  `system::RANK_TOL`.  Never a raw `J`, never relative to `σ₀` (the largest row may be in another
  figure).  `Conditioned` is the only matrix the *diagnosis* judges, taking only an absolute
  tolerance; the `Tol`-taking factorisations are `pub(crate)`.  (`decompose::deficiency` and
  `homotopy` keep a relative rank on their own synthetic matrices.)  `jacobian_dense` stays the
  raw `∂r/∂z` for solvers and finite-difference checks.
- A tangency whose contact the drawing already holds to the curve is stated *at* that point, or it
  is a double root: `PointOnCircle(p, C)` + `TangentLineCircle(L, C)` with p an endpoint of L is
  rank-deficient at *every* solution.  `TangentLineCircleAt(line, circle, at)` (the
  `tangent_arc_line` kernel) is regular.  **Which At-form a contact means is one table**,
  `constraints::tangency_at` (#5: an arc's own end first, `TangentArcLine`; then a line's against a
  rim, `TangentLineCircleAt`; two lines `parallel`; two round things none; `at:` always an end of
  the operand written first), matched over every `Run` a kind given ends must name
  (`EntKind::ends`), so a new way to run stops the build there.  A chain's threaded joint asks it,
  and `commands::cTangent` through the registry's `tangencyAt` (`C.tangencyAt`) once it finds where
  the two already meet.  For degenerate pairs that still arise, the diagnosis and the witness
  settle-test the surplus motions: step along a null direction, settle, and a motion that walks back
  is `shaky` — out of the DOF, "blocked at second order", never painted under- or over-constrained.
  `numeric_rank` already includes them; nothing adds `shaky` back.  Every guard is inside
  `witness::screen`: at a solution, removals capped at what the matching cannot account for (so
  no solve runs where the numbers see every row the matching does), at most `SCREEN_MAX`.  **No
  kind of constraint is asked for** (#961): a tangency at its contact is only the double root
  written as a word.  The ends of an arc of a half turn held with its radius are the circles
  about the ends touching, and a coordinate held where a circle runs square to it is the circle
  touching that line; neither carries a tangency, and gated on one the first read `DOF 1` with
  the radius `over` (`tests/half_turn.rs`, `the_ends_and_a_radius_are_a_double_root`;
  `the_screen_blocks_no_real_freedom` holds that a theorem's real motions still settle away).
  **A motion that walks back is asked again with the step held** (#1723): a settle goes the
  shortest way, which back along a motion that bends more than it runs is home, so Bennett's
  linkage and two contacts sliding along one dip read `DOF 0`.  The unknown the motion moves most
  is held where it stepped, one way and the other, and the rest solved from where it stood; solved
  to `SCREEN_SOLVED`, the bar the screen itself asks of the drawing, the motion is a freedom.
  **What is counted is the ways apart the drawing was found to go**, not the columns that went: the
  null space is cut any way between what is blocked and what is real, so a column is some of each,
  and judged one by one a point rigid between two bars laid straight, another swinging about it,
  read a freedom too many (`tests/diagnose.rs`, `a_motion_held_where_it_cannot_go_is_blocked`).
  **The step follows what moves** (`witness::stride`): a hundredth of the drawing's size, and no
  more than half the length the motion bends in, so a verdict does not turn on what stands far off;
  never under `SCREEN_LEAST` of the size, where a double root's slack would pass for a motion.  A
  way that bent as it went is drawn in towards the pose until it runs along the null space before
  it is told from the others (`straightened`): a rod swung far round ends up nowhere near the way
  it set out.  A rod under about a five-thousandth of the drawing is past the floor
  (`a_short_rod_beside_a_double_root_hides_nothing`).  The
  march asks the same (`witness::blocked`): a drawing rigid only by a double root is told so, and
  not of a freedom the diagnosis says it has not
  (`a_motion_that_settles_home_is_still_a_motion`; `continuation.rs`,
  `a_double_root_is_no_freedom_to_the_march`).
- **A conflict of a figure's own rows is a conflict** (#1723, `Diagnosis::undrawable`).  An
  intrinsic row is no statement, so the conflict set never names one; where the set the search
  proves holds nothing else (an arc whose fixed ends are unequally far from its fixed centre), the
  figure is named instead, with why (`undrawable_text`), and the status is a conflict — left out,
  an empty set read as "every constraint holds".  Where no conflict is proven and only such rows
  fail, the drawing is unsolved and the summary says which rows (`Diagnosis::unshaped`).  Gates:
  `an_arc_held_off_any_circle_is_the_conflict`, `an_unsolved_figure_is_not_said_to_hold`.
  Where every row holds and what fails is no row — a bound, an orientation stated, a statement met
  only by a degenerate figure — the summary says which of those it is and how many, never that
  every constraint holds (#1723).  Gate: `an_unsolved_drawing_says_what_is_broken`.
  What bounds its cost is `cap` and `SCREEN_MAX`, not a kind: at most eight settles from a step
  beside a solution, and only where the numbers see fewer rows than the matching.  Over the 297
  documents of `rust/examples/` that elaborate, three tangency-free ones reach it (`altitudes`,
  `square`, `polygon_chain`, at most eight settles, 0.5 ms to 1.7 ms); a grid of a hundred
  rectangles each with its fourth right angle stated (800 columns, read by parts) diagnoses in
  0.4 s either way.  **Each is settled on what its motion can reach**
  (`witness::Reach`): the connected pieces of the statements the null direction moves, every other
  statement and unknown set aside (`follow::Aside`), for no row is shared with one — a drawing of thousands
  of unknowns with seven views left to turn was solved whole seven times
  (`half_turn::a_double_root_beside_parts_it_does_not_reach`).
  A double root's singular value is as small as a real freedom's, so a candidate is recognised
  only by trying it.
  **Nor is a double root a surplus** (#1723): its rows depend at that pose alone, and a drawing with
  an equation said twice elsewhere named them all with it.  A repeat is an identity, which holds as
  the drawing moves, so its combination of rows has no second derivative along a motion the screen
  blocked; the one that blocks it has (`numeric::Bent`, asked only where one is blocked).  And a row
  takes part in a dependency by more than its null space is known to (`numeric::known`: rounding over
  the least singular value kept), so a linkage a hair off its toggle, which the screen does not see,
  names none either.  A constraint is implied whole by all its rows, those a dependency is nothing
  on too, read whole or part by part (`half_turn::a_toggle_beside_a_repeated_equation_is_no_surplus`,
  `…::a_linkage_a_hair_off_its_toggle_is_no_surplus`).
  **A linkage may move by its numbers** (#67, `diagnose/mobile.rs`): three equal parallel cranks on
  one coupler count to nothing free and move, their rows dependent at every pose of the motion
  because of what the dimensions measure.  The Jacobian reads that as it reads a surplus, a
  dependency with a dimension in it, so the drawing is asked: at a solution, where the numbers see
  fewer rows than the matching past what the settle test blocked, each constraint `over` with a
  number of its own has it changed by a hundredth, either way, and the drawing is solved again.  A
  solution there with fewer freedoms is a linkage that **locks**, and the constraint is
  `Diagnosis::moving` (`moves by` in the CLI, `moving` in the JSON), not `over`: `over` is a
  dimension whose change is the next conflict.  A relation has no number to change, and goes with
  the dimensions beside it only where every one of them is `moving`.  **It is asked near dead centre
  too**: three cranks on one straight bar (`double_parallelogram.sv`) answer a crank changed only
  where the cranks all but lie along the bar, so beside any other pose it reads as a conflict.  A
  dimension nothing answers where the drawing stands is tried again from where the drawing's own
  motion, followed both ways, takes its rows nearest dependent once more
  (`mobile::toward_dead_centre`), and the reading is the same at every pose of the motion.  At most
  `mobile::TRIED` dimensions are tried, of a drawing of at most `NUMERIC_MAX` unknowns, past which
  all stay `over`.  **A linkage whose rows are more than its unknowns take is `over` and moves**:
  Bennett's four bars on four hinges, Hoberman's ring and sphere (`bennett.sv`, `hoberman_ring.sv`,
  `hoberman_sphere.sv`) have a surplus the matching itself counts, so any one dimension can go and
  any one changed is a conflict, which is what `over` says; `dof` beside it is the motion, and the
  `over` set the numbers the motion hangs on.  Such a dimension is not tried from dead centre.
  A drag's plan has such a linkage one rigid body and holds it still, so a frame it holds short is
  asked once whether the rows' rank is below their matching's (`diagnose::moves_uncounted`), and
  where it is the numeric drag takes over. `tests/mobile_linkages.rs` is the gate
  (`coupling_rods.sv` and the four above).
  **The tangent at a point of any path** (#251): `g tangent(at: m) l`, the parser reading `at:`
  as a point unless it is `start`/`end`/`p1`/`p2` — of a spline or a curve the contact's **rate**
  there held along the line, `CKind::Rate` (#365, the one kernel every rate of a contact runs,
  `contact_rate`: `spline_tangent_line`'s direction row over `C′` from the spline's or the curve's
  frame), of a circle or arc `TangentCircleAt` (the
  `tangent_arc_line` kernel over `[at, centre, line]`), of a line `parallel`; and **two rounds
  touching at a point of both** (#962), `a tangent(at: p) b`, `TangentCirclesAt`: the
  `tangent_circles_at` kernel over `[p, a's centre, b's centre]`, `(p − a) × (p − b) / |p − b|`,
  how far `a`'s radius to `p` runs along `b`'s tangent there — degree 1, nil with the centres and
  `p` on one line, inside or out (the drawing's branch), regular where `TangentCircleCircle` is a
  double root once both pass through `p`.  The spline's and
  curve's own `t` is **the contact's**: `Sketch::add` hands it the place of the contact holding
  `m` on `g` (`Constraint::tangent_at`/`holds_on`, `Sketch::holding`), whichever comes first
  (`share_place` re-points an earlier tangent), whatever it arrived carrying, so a graft, JSON and
  a lifted program (which never writes its `t`) share it again; `remove` keeps a place free while
  any constraint owns it. None holding it is E040 (`relations::tangents_at`). A place is a list of
  unknowns (`tangent_at` returns its slots, `holds_on`/`holding` its Params): one along a curve,
  three on an envelope in space (`[u, v, t]`, #283, `analytic.md`). A line and a spline
  or curve touch whichever is written first (`settle` puts the curve first). A **`path`** formal
  (`Ty::Path`) is an entity formal judged by kind at elaboration: what the call gave it must be a
  line, arc, circle, spline or curve (`Expansion::paths`, `relations::paths`, E103 at the
  argument). `tests/tangent_at.rs` and `tests/curve_contact.rs` are the gates.
- **A row that reads a line by its direction reads its unit direction** (#479): `perpendicular`
  is the cosine of the angle between the two lines, `â · b̂` (`cos2`), `parallel` the sine,
  `â × b̂` (`sin2`), both degree 0 as `perpendicular3`'s `cos3` is; the `tangent_arc_line` kernel
  (`TangentArcLine`, `TangentLineCircleAt`, `TangentCircleAt`) is `(p − c)·(b − a)/|b − a|`, how
  far the radius to the contact runs along the line, degree 1, its Taylor forms the same; and in
  space `tangent_circle_at3` (`TangentCircleAt3`, #521) is `r̂·d̂` and `n̂·d̂`, degree 0.  They
  were the unnormalised dot and cross of the ends' differences, which hold wherever a line has no
  length, and a solve found those roots: a rectangle threaded `perpendicular` from scattered
  corners ended with its third side a point and its fourth across the diagonal, residual nil; a
  run tangent at both ends (`engine.parts.Span`, the conrod's flanks) with both ends at the
  crossing of its two rounds — isolated, of full rank, no rank, diagnosis or witness can tell them
  from the figure.  Read by unit direction, a shrinking line is no nearer a root, and its
  gradient grows as 1/its length.  The price is the cosine's and sine's own extremes: two lines
  started square to the answer (`perpendicular` from parallel, `parallel` from square) stand at a
  stationary point of the row, which the raw form left only by shrinking a line, so which way they
  turn is the other rows'.  A line of no length still has no direction (its floored unit is nil,
  so every such row holds there), so the lines a row reads by direction are named
  (`Constraint::direction_lines`, #496: the three tangencies' line and a
  chain's joint's, `RunsOn` and `RunsOn3`, both of `Parallel`'s and an
  unsensed `Perpendicular`'s, a spline's or a curve's tangent line, a rate's line, a `Level`'s
  along a line, a `PointOnLine`'s, a `Symmetric`'s mirror, and in space both of `Perpendicular3`'s
  and an unsensed `Parallel3`'s (a sensed one reads a nil line at a half turn, #535),
  `PointOnLine3`'s, `TangentCircleAt3`'s and `LinePerpendicularPlane`'s — an exhaustive match over
  `CKind`, so a new kind says, and `every_row_read_by_direction_is_declared` holds it to the
  kernels: every line slot of every row of the Jacobian corpus is declared exactly when shrinking
  that line toward either end leaves the residual where it was and its collapse puts it at nil
  whatever else) and `solve::collapsed` lists every acting row with one — or with a line it reads by
  a direction it says the way of (`Constraint::sensed_lines`, #1056) — no longer, in space, than
  `COLLAPSE_TOL` (the solve's own relative tolerance) of the extent. A document solve ending there
  is a failed solve (`solve::unless_collapsed`), recovered as any is (`RECOVERIES` and
  `System::at_own_sizes`; a recovery's solve that ends collapsed is never kept), else fails, status
  `COLLAPSED`, never reported solved; the plan solver falls back to the numeric solve where its root
  collapses one and keeps no `COLLAPSED` result; `Diagnosis::collapsed` names them (report
  `collapsed`, the CLI's `degenerate`).  A drag (`retry` off) is not judged.
  **A tangency at a cusp is no tangency** (#70, `solve::at_cusps`): where a curve or a spline
  stops, `C′ = 0`, its row holds for every line through the point, so a tangency whose contact
  stands there is listed with the collapsed and judged as they are, the message naming the cusp
  (`tests/cusps.rs`).
  `tests/collapsed_side.rs`, `tests/collapsed_tangent.rs`, `tests/collapsed_mirror.rs` and
  `tests/collapsed_space.rs` are the gates.
- **A document solve ends on no negative radius** ([0.360]).  The rows that read a radius hold at a
  negative one too: a point on a circle and two circles touching read squares, and a line touching a
  circle a signed gap over its stated side.  So where a document solve ends on one
  (`System::solve_unsteered`, which every recovery and every steer goes through as well) its sign is
  turned (`System::positive`): kept there where every row holds, only the number having been wrong,
  else solved on from there, up to `TURNS` times.  One that comes back negative is a failed solve,
  status `NEGATIVE_RADIUS`, and `diagnose::negative_radius` names the rows that need the sign, in
  `Diagnosis::out_of_reach` and `negative`.  The plan solver falls back to it where its root has
  one.  A drag's frame is not judged, nor a radius the drawing fixes.  No row changes: a radius
  crosses zero on its way as it did.  `tests/radius_sign.rs` is the gate.
- A `Level` along a view's own axis has the kernels `horizontal` and `vertical`, and a line held
  level is a level of its ends (`std.place`'s `horizontal l`, #1926).  `cgraph` puts the line drawn
  between the two points in the ground x-axis's direction class, or a `virtual_line` where none is,
  so a levelled pair decomposes rather than falling to the residue.

- A **`claim`** (Solvent §9.7) is *judged, never solved for*: **no** `System` compiles a row for
  it, and `cgraph`, `graft::Part` and the witness's jitter skip it, so it never moves geometry,
  welds drag parts, or paints Over or Conflict.  `Constraint::acts()` is the named half, asked by
  `hard_constraints`/`hard_ids`; seams needing a row index spell it out inline, as `soft` is.
  Anything learning what determines the drawing (`known_radii`, entity colouring, conflict
  candidates, `duplicated`) must go through `acts()`.  The diagnosis reads it in
  `diagnose::claims`, a phase of `diagnose_with`, via `System::conditioned_with`, stacking its
  rows onto the compiled system:
  *theorem*, *violated*, or *consuming* (holds only by the pose).  Never judge it by compiling a
  second `System` — a compile calls `locus::forget`.  A claim may not own a `Param` slot nor bind
  a free variable (`CKind::claimable`; E040 at elaboration; document readers drop the flag;
  `expr::evaluate` refuses the binding).  The flag travels through `graft`, JSON (`"claim"`,
  written only when set) and both bindings.  `peaucellier.sv` is the case, `tests/claim.rs` the
  gate.  **A `claim { … }` block** (#460, [0.151]) is one claim over witnesses of its own, the
  drawing having held them (language.md): after the plain claims, `diagnose::witnessed` solves
  each block's witnesses by its rows (and the witnesses' intrinsic rows) on a copy holding every
  other number — a compile of its own, the one `locus::forget` a block costs — and tests each row
  at its own size no larger than the drawing's extent from *before* that solve (#492), so a
  witness run off to infinity cannot loosen its own test.  None holds: *violated*, the
  witnesses left as they were.  Else they are written back and the block is a *theorem* iff
  `rank [J_m 0; G_p G_w] = rank J_m + rank G_w`
  (`System::conditioned_over`, a column per witness unknown after the free ones) — every motion
  the drawing allows is followed by one of the witnesses; with no witness it is the lone claim's
  test — and *consuming* otherwise.  Every row of the block is filed under the one verdict.
  **A theorem's margin is proved, or not stated** (#61, [0.347], `diagnose::certified`): *theorem*
  is the rank test's word and stays so; "certified to X" says besides that every equation the claim
  rests on — those that reach its columns through others — holds exactly at some pose by the
  drawn one, and the claim is out there by at most `X` of its own size (`Sizes`) to its kernel's degree.
  Krawczyk's test over the equations' own rows read as outward-rounded intervals, `m` of them over
  `m` pivot columns, the freedoms left held where drawn; the inverse, the middle and the box are
  floats, whose error can only fail it.  None is given where a row has no enclosure (a curve's, a
  trace's, an analysis's), where the equations depend on one another, or past `certified::MOST` of
  them.  Asked for by `DiagnoseOptions::certify`, which `solventc` sets and the page does not, and
  read off the system in hand; it changes nothing else the diagnosis says
  (`a_margin_changes_nothing_else`).  **A number a solid is made of is proved a block at a time**
  ([0.358], `certified::Order`, `Boxes::stands`): each column is matched to an equation of its own,
  the matching as large as there is, the columns that settle one another are one block, and a block is
  enclosed with those it reads anywhere in their boxes, so `MOST` bounds a block and not the drawing
  and an equation with no enclosure stops only what rests on it.  A column left without an equation
  is a freedom, held where drawn; an equation left without a column holds at the pose
  proved wherever the drawing's do at all, since it reads no freedom: one that reads any, however
  little it moves with it, leaves what rests on that freedom not proved.  Two lines stated no distance
  apart are read by the signed gap (`certified::instance`): `|s| = 0` and `s = 0` hold at the one
  pose, and the magnitude's crease there leaves no box a slope.  **A kernel's rows are written over `enclosure::Row`, which
  gives no value**: a floor, a wrap, a sign or a comparison is asked of the number, and an interval
  that stands on both sides says it cannot tell, so a kernel that branches on a value does not
  compile into an enclosure.  `Row::bearing` is a bearing to whole turns, for a row that wraps it or
  takes its sine; one that scales it reads `Row::atan2`.  A constant is squared or turned in the
  row's own arithmetic, never in floats before it.  `tests/certified.rs` holds every enclosure to
  its kernel (`an_enclosure_holds_what_the_kernel_reads`) and names the kernels with none.
  `io::describe` prefixes `claim `; `callout.rs` draws a claimed dimension
  **parenthesised** — the whole label (`(R50)`, never `R(50)`), wrapped *before* measuring.
  **A verdict is shown where the claim is written, quietly**: a wash behind the statement
  (`app/program.ts::marks`, `.claim-proved` / `.claim-refuted` / `.claim-independent`), no banner.
  *proved* (entailed), *refuted* (this drawing is a counterexample), *independent* (true here, not
  implied) — never "inconsistent".  `CodeEditor` carries a *set* of overlapping marks; a mark
  tints and **never changes the face** (background/box-shadow/outline, not border/padding).  Run
  `npm run overlay` (headless Chrome, the real `CodeEditor`) when you touch `editor.ts`;
  `make test` cannot.
- **How a measurement varies with the drawing's limits is read off its linear equations** (#1898,
  `diagnose::certified::linear`). The measurement is one row more on a copy of the drawing, and from
  its columns back through `Order`'s blocks it is written as a sum of the drawing's rows, each times
  a number. That holds at every pose the rows hold at, so what one of each number with limits is
  worth in it is the sum's, with a bound on what the solve and rounding leave. Nothing is stepped or
  sampled. **No answer** (`Bent`), asked of everything joined to the measurement through what the
  limits move, before it and after: an equation that is not linear, a loop of stated sizes, a bound
  (what is held at one moves with it: it is followed as an equation is), a size of a magnitude less
  than nothing, a freedom. A freedom that cancels is none: what rounding leaves of it counts at
  `FAR` times the drawing's size. Gate: `tests/tolerances.rs`.
- **The least of a number** (`least L`, §9.13, 0.370, #74; `least.rs`, `CKind::Least`,
  `StmtKind::Least`, `program/least.rs`): no freedom of the drawing makes the declared unknown `L`
  smaller.  **It is met last, and then is rows.**  A document solve clears `Sketch::leasts`, solves the
  other rows, and `least::settle` lowers `L` from there by Newton steps along their freedoms, the rows
  solved again after each; what it comes to is kept as `Settled`: the rate of `L`'s gradient along
  each freedom it takes, a row linear in the drawing and exact where it stands, and a row for each
  bound it stands on.  `KernelKey::Least(cid)` compiles those, so rank, freedoms, blocks, claims and
  a drag read a least as any statement and nothing else knows of it.
  **They hold at that pose alone**: a drag's frame takes them again where it ends (`least::follow`,
  `PullPolish`, `TurnDrag`; a frame with no least there goes back), a diagnosis of a drawing no solve
  has just left reads them there or not at all (`least::read`), and no plan's step carries them
  (`PlanSolver`, `PlanDrag` go numeric).
  **A frame asks whether a least held along a curve still stands before it is found again** (#1761,
  `least::all_stand`, `band::stands`): every bound met, and no slope along the freedoms but what the
  bounds hold up, near a pose it was found least at.  A leg slid whole keeps the one it had, and
  finding it afresh was nine tenths of a move.  A move asks once, where it ends.  **A drag let go is
  met in full**, its second order too (`settle` on each drag, `least::let_go`): the page writes down
  where the last frame left the drawing and does not solve it again.  A drag starts from what the
  document's leasts came to and gives them back (`least::carry`).  Gates:
  `dragged_parts::a_least_that_stands_is_not_found_again_until_the_drag_is_let_go`,
  `a_least_a_frame_leaves_is_found_again`; `--example drag_moves` times a drag of every document.
  **The second order is differences of the rows' own Jacobian** along the freedoms (`Local::read`),
  taken over a step and over half of it and the step's own error taken out between the two; where
  the two orders disagree it is read again over a tenth and a hundredth of the step, a length about
  to vanish being shorter than the first (gate: `least::a_length_about_to_vanish_is_read_surely`).
  It is trusted only where it reads the same in either order (`AGREE`): else the statement that does not
  is named and the least refused (`Verdict::Unread`), never answered loosely.  Gate that every kernel
  does: `jacobians::every_kernels_second_order_reads_the_same_either_way`.
  **A bound it runs into is held as the equation at its edge** (`pressed`), and let go where `L` falls
  inside it (`lets_go`); held, it is not steered and moves nothing.  A bound alone may read `L`
  (`expr::bind_least`), which then starts where they hold (`raise`); and a part of a drawing with a
  least is welded by its bounds too (`graft::Part`).  A place with no fall to first order is a least
  only if every freedom `L` curves along curves up; one that curves down is left along it, and one
  that does not curve is tried a finite way.  Two leasts are each settled with the others' rows held
  and asked again without them: one that moves shares a freedom (`Verdict::Shared`).
  A step ends on no negative radius, as a solve does not (`least::upright`): the sign is turned where
  the rows still hold, and else the step is not taken; a circle `L` falls until is named (`Shrinks`).
  **Held up along a curve, or by a limit along a parameter, `L` is lowered by the exchange**
  (`least/band.rs`; `lower` hands over where a bound is `ranged` or, outside a march, `over`): the
  places are `solve::ranged`'s one list (`Touch`), so none of the three kinds is met by breaking
  another.  Each step lowers `L` farthest with every place kept inside, by the same active set
  (`least_step`, whose multipliers say which places hold `L` up), in a trust region whose metric is the
  second order; the rows are solved again and the places met again (`onto`), and it is kept only where
  `L` fell and nothing is broken.  **A step holds each bound at places evenly along its curve too, and
  closer about each touch** (`ranged::places`): a path nearly level is nearest to breaking its bound at
  places that run far as it moves.  The verdict is judged at the touches alone, each let move along its
  curve (`peaks`).  **One lost at the limit of a motion says so** (#1799, `Verdict::Halts`): where a
  search is lost and a trace a bound is read along stops short of its interval a little farther the
  way `L` falls (`band::limit_below`), the verdict is that curve, the instant its block stops at
  (`Sketch::curve_halted`, `locus::halted`) and the two drawn lines nearest to one line there,
  within `IN_LINE` (`least::a_least_at_the_limit_of_the_motion_says_what_comes_into_line`).  Its
  rows are over the numbers the places read, and where nothing else holds `L` up
  they are the same wherever the drawing stands (`Settled::closed`), so **a drawing followed keeps
  them** (`least::keep`) and does not lower `L` again at each station; a number a march holds is not
  lowered at all.  One that falls by less than a bound's tolerance in `CREEPS` steps is left there and
  said to fall still (`Verdict::Slow`), never called least, and takes only what its places hold.
  **Where the other rows lead to no start, the numbers they leave free are held first** (#904 A2,
  `least::from_hints`): an unknown no row holds may be carried off its hint while they are solved, to
  where a bound breaks and no steer mends it.  A drawing with a `least` whose first solve fails is
  tried once more, each declared unknown its rows can do without (`spare`, by matching) held at its
  hint; they are let go, and `L` is lowered from there.  A bound the hints break stops no step until
  it holds, and is a bound like any other from then; kept only where every bound holds at the end, and
  never tried where the first solve succeeds, nor where what its bounds depend on has more than
  `DENSE_BACK` unknowns (`core::widest`), which each step would read densely.
  **`L` is lowered over what its bounds depend on, and what stands on that is solved after, once**
  (#1783, `least/core.rs`): each row is given an unknown of its own by a matching that leaves the
  free ones to the bounds reading `L`, and the core is what those reach by the rows their unknowns
  are the own of.  A row left over has its unknown outside, so it takes no freedom from the core.  A
  bound the rest breaks joins what the core answers to, and it is lowered again.  The structure is
  not trusted where the numbers part from it: where the rest is not met, an orientation turns or a
  bound `L` stands on reads otherwise in the whole, `L` is lowered over everything fastened to it.
  A drawing with a bound `ranged` or `over` is lowered whole.
  **A drawing whose least is not met stands with its rows met**: where the first solve left a row far
  off and the rows are met from the hints, it is left there and the bound or the least is what is
  said, so a diagnosis seeks no conflict among rows that agree.
  **A step's rows are met whatever the size of what they state** (`back`): the sparse step squares
  them, so a stated hundredth of a millimetre in a drawing of hundreds is closed on by a part at a
  time and is not met; a step's solve that fails is made again by the orthogonal step, up to
  `DENSE_BACK` unknowns.
  The verdicts are `least::Verdict`, said by `report::least_text`; W125 where nothing moves `L`.
  `tests/least.rs` is the gate.
- A **bound** (Solvent §9.6, 0.60, #109) *chooses the root*: `distance(>= d)`, `distance(<= d)`,
  `distance(in: (a, b))` and `p inside P` / `p outside P` (point, plane: the ordinate along `n`
  from `P.origin`, `<=`/`>=` 0, lowered by `relations::side_of_plane`; `Written::side`).
  Parsed as `OpArg::Bound { cmp: syntax::Cmp, hi }` before the number's `OpArg::Dim`, which every
  number reader keeps reading; `RelationForm::bound`, `ResolvedRelation::bound`, the canonical
  form's `bound`; checked by `relations::bound_of` (`CKind::boundable`: ordinate, distances, sizes;
  E040). `Constraint::bound` compiles **no row**: `Constraint::states_rows()` (false for a
  claim or a bound) is what every seam that compiles, counts or welds rows asks (`System::new`,
  `n_residuals`, `cgraph`, `witness`, `graft::Part`), and `acts()` is `!soft && states_rows()`;
  callouts skip it, the witness drops it, `topology_key` marks it `~`. `Constraint::reading` is the number that
  would make the row hold (secant along the number); `solve::bound_reading` (with `bound_tol`) is
  the one verdict — holds, edge, aim — the steering, the elaborator and the diagnosis share.
  **It chooses the seed's side first**: `program::elaborate` reads the bounds on a pass's seeds
  (`solve::cross_bounds`: the measured point, the last point operand with a coordinate the solve
  moves, carried by Newton steps on the reading to its mirror, `Bound::aim`, its twins —
  `Sketch::twin_group` — and lifts with it: `across`) and elaborates again with those
  numbers written over the point's seed right after `entities::places` (`crossed_seeds`; held from
  `settle_deferred`), so `axes_along`, the views folded through it and every seed read through
  them stand as if the source had seeded it so — patching placement in place does not reproduce
  `views::place`. Then `System::solve` ends in `steer`: with `retry`, a bound still broken is
  crossed from the start pose (accumulating) and then the solution, and solved again, kept only if
  it holds; else `success` false, status `BOUND_BROKEN` (named by the diagnosis, the CLI's `bound
  broken`). `PlanSolver::solve` falls back to it where the plan's root breaks a bound. A drag
  (`retry` off) and a drawing whose seeds keep their bounds solve to the same bits. `Diagnosis::bounds_violated`/`bounds_active`, report `boundsViolated`/
  `boundsActive`; JSON `"bound": {cmp, hi}`; `graft`, `lift`, `describe` (`syntax::bounded`).
  A free name in one is E040 (`expr::Fault::ClaimFree`) unless a row of the drawing reads it too, or a
  `least` settles it:
  `expr::evaluate` asks the bounds last, binding `Constraint::free` without minting (0.64). A
  `ccw` the document states is steered alike (#157: *a stated root choice is enforced*, above).
  `tests/bounds.rs` is the gate.
  **A bound along a curve** ([0.350], #74): `every q in path: B` / `some q in path: B` is one
  `Constraint` with `ranged: Option<Ranged { point, on, every }>` beside its `bound`.  `point` is a
  point of the drawing whose numbers are fixed, so it is no unknown, takes no freedom and adds no
  row, and is never drawn (`Sketch::undrawn`); after a solve it stands where the bound is nearest to
  breaking (`ranged::put_all`).  `Constraint::reading` reads it there (`solve::ranged::nearest`: 240
  places, `SAMPLES`, each least closed on by golden section, a trace carried from place to place by
  `Sketch::curve_reaches`), so the verdict, the diagnosis and the report are those of any bound; a
  place the curve does not reach is broken.  Carrying one point across an edge does not meet it
  (`Constraint::steers`): `steer` ends in `System::banded`, which moves the drawing along the null
  space of its rows by the least step that meets every bound at every place nearest to breaking
  (`least_step`, an active set on the dual), solves the rows again, finds the places again, and halves
  a step that does not come nearer.  It is kept only where every bound and orientation holds and no
  radius is negative.  A drawing that keeps its bounds already is not moved, and one with none along a
  curve solves to the same bits.  `report::ranged_texts` says each verdict, its place and that it is sampled;
  `boundsAlong` in the JSON.  `tests/ranged_bounds.rs` is the gate.
  **And one claimed is proved, not sampled** ([0.387], #1669): `claim every q in path: B` is the same
  `Constraint` with `claim` set.  It is no bound of the solve: `bound_reading`, `bounds_hold`,
  `ranged::stated` and every reader of `bound` that steers, counts a root choice or asks which root
  is meant leave a claim out, so the drawing is what it is without it.  `solve/ranged/proved.rs`
  judges it, on a settled pose alone: the 240 places first, for one that breaks an `every` or holds a
  `some`; then the curve a stretch at a time from its start, each read as an enclosure and halved
  until the bound is told over it, `MOST` stretches at most.  A line, a round and a spline are read
  by `Path::over`, a computed curve by its tape (`tape::eval_interval`), a trace, in its plane or in
  space, by its equations (`enclosure/block.rs`): Krawczyk's test with the parameter an interval,
  about the pose at the middle and how fast it moves there, so the box is second order in the
  stretch.  Two stretches are one branch only where the pose where they meet, enclosed by itself, is
  the only one of both.  What the bound measures is its own kernel's row over the point's box, met
  with the mean value from the middle.  A place where a march finds no pose refutes nothing: there
  is no proof there is none.  Three outcomes (`proved::Outcome`): `Holds` is filed in
  `claims_theorem` too and `Broken` in `claims_violated`; `Open`, with why, is in
  `Diagnosis::claims_along` alone.  `claimsAlong` in the JSON, `report::claims_along_texts` the
  lines.  The edge is `bound_tol`, a stated bound's, so a band stated and then claimed agree.
  `tests/claims_along.rs` is the gate.
  **Any other bound is claimed as it is stated** ([0.405]): `claim a distance(<= 40mm) b` is the
  `Constraint` the statement is, with `claim` set.  It drives nothing (`Constraint::steers` and
  `moves` leave a claim out), so the drawing is what it is without it.  `diagnose::claims::bounded`
  judges it: whether it holds is `solve::claim_reading`, which `bound_reading` is for a stated one,
  so the two cannot disagree.  It has no row to test the rank of: it is a theorem where no freedom of
  the drawing (`limits::ways`) moves how far what it reads is from its edges, by slope or by crease (a
  distance of nothing has no slope), else consuming.  A bend counts as a crease only where a shorter
  step has it still: the drawing's own curve falls away with the step, and is no freedom however small
  the link.  A theorem that is a bound is given no certified margin.  In a `claim { … }` block one is
  E040: the block's witnesses are drawn by equations.
  `report::claimed_bound_text` says what it reads.  `tests/claimed_bounds.rs` is the gate.
  **A bound on a size is met by moving** ([0.405]): `CKind::sizes`, a radius and the length of an arc,
  a spline or a curve, has no point to carry across its edge, so it does not `steer`; it is met by
  `System::banded`, with the bounds along a curve (`Constraint::moves`).  What reads the number a `Radius` states (a round's,
  a bend's, `cgraph`'s) asks `states_rows` (`Sketch::radius_row`): a bound states none.  The same gate.
  **A bound that steers nothing** (#345 S3, [0.115]): `CKind::steers` is `boundable` less the sizes
  and `RegularWithin`, a flank's least area factor read at a point a search finds — no point of the
  drawing to carry across its edge, no root to choose.  `solve::bounds::broken`, so `cross_bounds`
  and `steer`'s crossings and its block search, and `blocks::Search`'s bounds read only bounds
  that steer; the verdict reads every bound (`bounds_hold`), so one broken is still `BOUND_BROKEN`.
  Steering it would restart every block for nothing (a broken regularity cost the Formate pair two
  minutes a solve).
- `same_constraint` is "says exactly the same thing"; `same_relation` is the same *without* the
  numbers.  A repeated *relation* is refused by the app (`edit::applyConstraints`): equations
  without rank.  A **dimension is never deduped by the UI**: redundant or contradictory is the
  diagnosis's reading (`over` naming both).  `gcs_constraint_stating` is the core's question;
  `commands::dimension` states, `commands::editDimension` opens an existing one (double-click).
- An argument the core reads off the geometry (a tangency's side or sense) declares
  `CKind::infers_arg`; the registry publishes a null default for it so a binding leaves it
  omitted and the core fills it in.  A binding that substitutes a constant picks the branch.
- Mutating a constraint's constants (drag target, edited dimension) must be followed by
  `System::update_consts` / `refresh_consts` on any compiled system, or a recompile.
- `System` is the compile-once / evaluate-many seam; keep the object model out of the hot loop.
  The bindings own a handle — call `dispose()` when you drop one (the drags, the plan solver and
  diagnosis all do).
- Diagnosis is structural (matching/DM); numeric rank cross-check is the only thing that sees
  theorem-type dependencies — that residue is Stage 4's corpus, keep logging it
  (`Diagnosis.warnings`).  Above `NUMERIC_MAX` (300) free parameters the whole SVD is not
  taken, since it runs after every edit: the rank is read **part by part** (#88,
  `diagnose/parts.rs`, `Diagnosis::by_parts`) over the block-triangular order of the entries
  the Jacobian has where it is taken (`parts::order`, #858: `System::conditioned_sparse` keeps
  no entry zero there — a unit row's against a component of its direction that is zero — or the
  matching pairs the row with it and the block is singular) — over part first, square blocks in solve order, under part
  last, **itself in a block-triangular order of its own** (`graph::under_blocks`, #858: its
  columns no row is matched to, each free, then its rows in square blocks over the columns
  matched to them, so a chain of parts each turning on the one before is a block per link, not
  one under-determined lump the cube of all of them — the planes a chain of a hundred and sixty
  seated parts places, 47 s to 0.6 s) — each factored alone (pivoted QR where it is only asked
  for a null space, `linalg::null_by_qr` of its transpose wherever what the QR holds past its
  rank is all together under the tolerance, short of full row rank as well as of it; SVD
  otherwise, and where it is not), each part first
  cut into the pieces its own structure falls into (`pieces`: the connected components of its
  rows over its own columns, over which it is block-diagonal, #851 — an under part of every
  plane a pass of `views::place` leaves turning is many small pieces, not one matrix the cube of
  all of them; only earlier parts' null vectors are made up in a piece, one piece's being zero on
  another's rows),
  every part's null vectors carried into later parts by minimum-norm solves and checked against
  the rows a part could not make up — only the candidates that put something on one of those
  rows combined, the rest null vectors already (#858), **and those cut into pieces in their turn**
  (`combined`: the candidates connected by the short rows they reach — two hundred planes touching
  one cylinder, each short of a row, were one matrix of them all;
  `planes_touching_one_cylinder_are_read_one_at_a_time`): exact, not a bound
  (`tests/numeric_parts.rs` holds it to the whole SVD over the library, forced by parts, and over
  the large cases up to a thousand columns; past that, the engine's 4,859, to the Jacobian itself
  — every motion and dependency the parts read sent to zero by it, independent, and the rank read
  forward over the columns the same as backward over the rows; Henneberg's frameworks past the
  limit read as they were built; and a turning chain's under part cut a link at a time,
  `a_turning_chain_is_read_a_link_at_a_time`).  The second-order screen runs
  on its null space as on the whole's.  The V-twin (925) reads in ~0.2 s.  A consistent dependency is `over` ("remove one") only when a
  dimension takes part in it — editing that dimension is the next conflict; one among pure
  relations is a theorem that nothing can break, so its wholly-implied constraints are
  `implied`: noted, never painted as an error.  **A row said twice where no statement can go is
  named too** (#850, `Diagnosis::said_twice`, `numeric::said_twice`): the dependencies that
  leaving out every constraint `over` and `implied` name would not take — those of the left null
  space that vanish on their rows, `W · null(W[R])`, read whole or by parts alike — by the
  constraints whose rows they reach, the language's own among them, with how many there are
  (`n_said_twice`).  A point held on two axes that meet, the axes held through a point there, is
  four statements of two rows each needed and one row past them: before, the count ("1700
  equations, structural rank 1699") was all the report said.  `summary` says `1 equation(s) said
  twice across 4 constraint(s), none of which the others imply whole`, `solventc` names each
  (`said twice among: …`) and `diagnosis_json` carries `saidTwice`
  (`continuation.rs`, `a_row_said_twice_is_named_and_set_aside_by_the_march`).

- Decomposition maps constraints onto F–H elements in `cgraph::build`; a new constraint type is
  either an edge (PP/PL), a direction relation, or `unsupported` (numeric residual).  Merge
  decisions use generic-rank at witness poses; chirality of PPP merges is the triangle
  orientation sign from the current sketch.
- Replays are warm-started on the current geometry (leaves re-derived each frame), so the root a
  sketch is on is "nearest the identity"; alternatives are applied by writing geometry, not by
  caching transforms.

- A drag is an operation on the dragged point's *part* of the document (`graft::Part`): what is
  reached through shared points and constraints, stopping at fixed entities.  `PlanDrag` builds its
  plan, systems and numeric fallback on that part alone and writes each frame back, so a drag
  costs the figure, never the document; anything exchanged by point index (guards, flips, branch
  keys) crosses through the part's maps.
  - **What is worked out from other geometry is reached from it, and comes with it**
    (`graft::Made`): a curve with its arguments, the panel and the home a laid rail is read off
    (#645) and the entities its pose is read off, a followed point's (#398) all the drawing moves
    with it; a traced body, a motion, a surface, an envelope and a meshing with theirs.  It is held
    only where all of that is, whatever numbers it owns, and what is stated of it moves with any of
    it.  A bound held all along a curve names the curve (`Constraint::ranged`).
  - **A part is solved as it is, so everything in it says there what it says in the document**
    (`Walk::whole`): a followed point keeps what it was lowered to, which any other rebuild leaves
    for an elaboration to lower again; an unknown keeps what it was declared as, by which a row's
    text over it is worked out (`v + 0mm`), and stands where the document has it.
  - **Every number a part may move is paired with the document's own**, a tangency's motion
    (§6.21) and an unknown only a curve reads too, stands where that one does, and is written
    back to it.
  - **A frame ends where its rows, read again there, hold** (`PullPolish::pull_polish`), as a
    document solve ends (`REFRAMES`), or is not called good: the rows read off the pose
    (`CKind::reads_pose`, and every row on a laid rail), which a drawing where none can move
    does not pay for (`drag::moves_what_is_read`), and a contact that ran into the next span of
    its spline, or off its end, where it is held for the retry.
  - **A frame that does not solve leaves the drawing where the last one did** (`drag::stood`), so
    what a drag shows, and leaves where it is let go, solved: pulled past what a clothoid's bend can
    reach, the straight it starts along ran off to 9·10⁹ mm and every later frame stayed there
    (`a_frame_that_does_not_solve_leaves_the_drawing_where_it_did`).  A drawing that held nowhere
    is left where its solve got to.
  Gate: `tests/dragged_parts.rs`, whose law takes lines out of every document in turn and drags
  what each leaves (`a_line_taken_out_leaves_a_drawing_that_drags`).
- A drag made `PlanDrag::on` the document's own `PlanSolver` (`view.plan()`, cached per topology
  and pinned for the gesture) starts with one pass over the residuals
  (`PlanSolver::ensure_solved`) and runs on the document itself; `PlanDrag::new` builds a plan
  over the part.  The plan comes back with every `move_to`/`guard_triangles`/`branches` (`None`
  for a drag of its own), and `part` is `None` exactly while the drag moves the document directly.
- Within the part, a frame costs the *region*: `decompose::Wave` moves the plan's roots as rigid
  bodies — those holding the dragged point, growing by shared elements only while the cursor is
  out of reach — with every element shared with the rest an anchor and every direction class the
  rest carries pinning a rotation.  Pull (cursor row) then polish (anchors only, min-norm from the
  pulled pose) on the tiny merge system, rotations about each body's centroid scaled by
  `TURN_COST` × its gyration radius so a free body slides rather than spins.  The wave keeps its
  poses and never re-reads what it moved, so nothing compounds; it starts solved (`PlanDrag::new`
  solves first) and hands over to the numeric `Drag` only for unsupported constraints, a region
  past `WAVE_MAX`, a body solve that will not converge, or a frame that breaks a row.
  A region too short to reach the pointer is grown without a solve (#1714,
  `decompose::out_of_reach`): a point is no farther from a held one than the distances along the
  bodies between them, so the bound refuses only what no pose does, and the drag ends where it did.
  A solve that cannot land spends its whole budget finding that out.  A frame's `njev` is the steps
  its body solves took
  (`drag::a_region_too_short_to_reach_the_pointer_is_not_solved_for`).
  The bodies keep what the plan's elements can say, and a row may say more: an arc that runs on from
  a line is held to its direction and not to its sense.  So a frame is judged by the rows that read
  what it moved (`Wave::stands`), and one that breaks a row is put back and handed to the numeric
  drag (`drag::a_frame_of_bodies_breaks_no_row_the_bodies_do_not_read`,
  `guarantees::a_frame_of_a_drags_bodies_stands`).
- In `decompose`, a direction class is a *relation*, not an *adjacency*: merge candidates, the
  worklist refresh and the core frontier come from shared elements (`neighbours`), and the class
  counts toward rank once on the table (`pair_rel`, `relation_bound`) — as adjacency, one
  ground class of levels made every cluster a neighbour of every other.  `relation_bound` must stay an
  upper bound on the merge rank: validate a change by forcing the factorisation on every call and
  asserting `rank <= bound` across the cases.

- `solve::Drag` is the one point-drag implementation (pull + polish), `RadiusDrag` its scalar
  counterpart for circle/arc radii (a `Radius` with `soft` set — its residual is already
  r − target, so no kernel of its own); the front end only translates coordinates.
  `solve::TurnDrag` turns a body whole (a shift-drag): no soft row pulls a plane's attitude, so
  every free number the body carries is **put** where the rigid turn of its start puts it — a
  point's place, a frame's `o`, an axis's `d` and the foot `a` of the turned line — and the hard
  rows polished alone (re-homing their contacts), the turn taken in steps of at most
  `TURN_STEP`, over the part the body can move (`graft::Part`, as a drag's numeric fallback is),
  written back once a move.  It turns in space when a
  frame, an axis or a point in space is in the body (about the eye's up and right, `turn_seen`),
  else in the plane its first entity is drawn in (`sweep`, the angle the pointer swept about the
  pivot); the pivot is the middle of what the body holds, else of all it carries (a lone plane's
  origin).  `tests/turn.rs` is the gate.

- **Block-triangular solve** ([docs/block-triangular-solve-plan.md](../block-triangular-solve-plan.md)):
  `System::block_order` (memoised per compile) is the DM-matched square part in strongly
  connected blocks (`graph::blocks`: Tarjan, lowest row first), over/under parts beside it.
  `System::subset` evaluates through the whole system's helpers, so its numbers match to the bit,
  and writes only the free columns its rows read (`Subset::reads`, `System::apply_cols`): every
  parameter it reads is held, free among them or derived from bases among them, so the bits are
  `apply_z`'s, and a block of four rows costs four columns, not a document's every one (#459);
  `BlockTr` minimises one block with `newton::dogleg`, compiling no `System`.
  `SolveOpts::blocks`: `Rescue` (default) runs the pass and a whole-system DogLeg polish after a
  failed DogLeg, before LM, only with `retry` and ≥2 blocks, kept only if it solves; `First` is
  for measurement only (it changes bits and roots). `BLOCK_XTOL` 1e-15, accepted at
  `acceptance_tol`. The spiral bevel relies on it (`hypoid_layout.rs` holds rough starts).
- **Words choose roots; the block pass searches for them** (#217, F8): a block is accepted when
  its rows meet `acceptance_tol` **and every bound it decides holds** (`solve::blocks::Search`: a
  bound whose columns are all solved so far, some the block's own — and so a stated orientation,
  by its triangle's coordinates, #904 A13); where not, it is started again —
  each broken bound's point carried across it (`across`) and the block mirrored across the plane
  that point crossed (an offset's other hand), from its solution and its start, and from each root
  a bound refuses that the search comes to on the way (`Attempts::found`, `ROOTS` of them, one
  within `SAME_ROOT` of another being that one), then `RESTARTS`
  starts with its points scattered about what the blocks before it placed, at their size, and its
  axes turned (a fixed `rng::Rng` stream per start) — each a DogLeg, else followed along the
  Newton homotopy `r(z) = (1 − t) r(start)` (`follow_block`, `HOMOTOPY_STEPS`); a drawing stating
  no bound and no orientation has no root to search for. A block that comes to no root and holds a
  chain's joint (`RunsOn`, `RunsOn3`, `TangentArcsAt`) is searched for all the same, the joint having
  one root (#373): a line tangent to two arcs, started on the side the walk turns back on, shortens
  to a point between them and stops there (`tests/runs_on.rs`, the loft's section drawn on a plane
  the same solve turns). **A start that came to no root is not
  tried again** (`System::rootless`): a steered solve searches a block once for each place it stands
  a point, from the same scattered starts, and `start_key` is everything such a try depends on, to
  the bit; a block with a row that keeps something between readings (`System::plain`) is tried
  afresh (`a_bound_no_contact_meets_is_refused_without_trying_a_start_twice`). An envelope contact is
  differentiated in the columns that move alone (`held::moved_jac`). **A root a bound refuses is a
  place to cross from**: two bounds choose one root of four, and crossing one may come to the root
  that breaks the other alone. A tip relief's kink is on one side of its flank or the other, 8 µm
  apart, and one side of the cutter's axis or the other, and from its own solution and start alone
  the shaft drive written back found its kinks or not by the thirteenth digit of its hints
  (`written_back::a_kink_is_found_by_crossing_one_bound_and_then_the_other`, and in the slow tier
  `the_shaft_drive_written_back_solves_at_every_last_digit`). **Nor is a root that collapses a
  line a row reads by its direction one of the block's** (`Search::directions`, by
  `solve::collapsed`'s rule and tolerance, for a line the block places an end of): the rows hold
  there whatever else, a bound at zero holds at its edge, and the blocks after it, solved off such
  a figure, come to nothing. The hypoid's pinion cone so stood with its apex and its foot on one
  point (`written_back::a_block_does_not_rest_on_a_line_of_no_length`). It is asked only where a
  search is made, so a drawing stating no bound and no orientation is judged whole, at its end, as
  before; so is a tangency at a cusp. Constants read off the pose
  (`CKind::reads_pose`) are refreshed before each block (`refresh_consts`) and put back for the
  polish. A steered solve whose crossings leave a bound or a stated orientation broken runs the
  pass from its start (not under `BlockMode::Off`). **A drawing is judged at its own size**: a failed document solve ending more
  than `RESIZE` times the extent it was compiled at is compiled there and solved again from its
  start (`System::resized`), so an unseeded start about the origin at unit size reaches a drawing
  hundreds of millimetres across. **Constants are read again where a solve ends**
  (`solve_unsteered`, `REFRAMES`): a row in space taken across a line (`parallel`, a point on a
  line, a plane over a line's hidden axis) is measured along directions across the line as
  compiled, and a line turned square to them leaves a root of the frame and none of the drawing's;
  so a succeeding document solve with such a row refreshes and, where its rows no longer hold,
  solves on.
  **A chart is gauged where a failed solve ends** (`System::recharted`, `Sketch::charts_moved`):
  one chosen where an unseeded point started can lie in the tangent plane the solve ends at;
  changed, the system is compiled again and solved on, kept only where it succeeds. (A point on
  a meshing needs no recovery of its own: it is seeded where its block comes up, below.)
  **A line starts with a direction** (`System::parted`, #1056): a failed document solve that
  started with a constrained line's two ends at one place (`hint(at: p)`, set off `p` by rows) is
  started again with them apart. A line is refused as of no length (E061) only where both its ends
  are held (`tests/collapsed_side.rs`).  Two points a distance is stated between, and a point on a
  circle and its centre, are started apart the same way: the row reads the square of how far apart
  they stand, which pulls neither way where they stand as one.  They are judged one, and set apart,
  by the distance or the radius stated, never by the extent a point far out stretches
  (`a_point_seeded_on_the_one_it_is_set_off_solves`), in a view or in space.  What a recovery
  starts is solved on at its rows' own sizes where the extent's measure stops it, as a first solve
  is (`System::recompiled`).  An angle's
  bound is held to the relative tolerance itself, not the length one read as radians
  (`bound_reading`): an offset's side about a far apex is a turn of 1e-4.
  `Parallel3` frames across its second operand where that is held and the first not. **A skew
  distance is a magnitude** (`|s| − d`, `line_line3`, consts `[d, pinned]`): its `sign` slot is no
  longer read off the seed (0, inferred), so both sides are roots and a bound chooses; ±1 pins.
  `tests/words_alone.rs` is the gate (each change's small case), the hypoid its large one.
- **A drawing holding contacts on envelopes solves block by block** (#283, #304): a document
  solve whose sketch holds a `PointOnEnvelope` or `PointOnMeshing` (`blocks::holds_contacts`)
  runs the pass first (`First`, not `Rescue`), since a whole-system minimisation reaches a root
  on another sheet of an envelope that every word allows.  So does one holding a row a search
  reads (`blocks::holds_searches`: a `RegularWithin` stated as an equation, not a bound, #904):
  from the seeds that search reads a flank its blank does not yet hold, and a whole-system
  DogLeg steps on nothing, each trial a search afresh (at no offset the hypoid's took some
  seventy searches, five seconds, before its pass began).  Each block's contacts are seeded at
  its start (`seed_contacts`: the place and the lift sought again with the flanks where the
  blocks before it left them, `seed_param`/`meshing_seed`), but only where the compiled rows are
  more than `SEEDED_OFF` off, so a converged place keeps its sheet; a bound the start alone
  breaks is crossed before the block is solved (`Search::start_within`, its own parameters
  moved), and a solved block whose frame moved is refreshed and solved on (`REFRAMES`).  That
  is the whole of it: no recovery seeds a contact again after a failed solve.  A line along a
  meshing's common normal or path at a point (#345) owns nothing and is not seeded: it reads its
  contact's unknowns as that contact's block leaves them.  Gates:
  `spiral_bevel/contact.sv` solves from its seeds (`meshing::the_mean_points_bearing_…`), and a
  point held to an envelope whose cylinder is placed by relations away from its hints lands where
  it is drawn, at a roll within the bounds, not on the far side or the inner sheet the hinted
  cylinder's seed leads to (`held_envelopes::an_envelope_contact_starts_where_…`).
- **A block is torn at its declared unknowns** (#283, `blocks::torn`): a block finding a free
  number with a declared seed (`param w: Length hint(…)`, an unbound formal so seeded) from a
  contact on an envelope is solved as a designer would: the number held, the rest of the block
  in its own block-triangular order (`tearing`: one or two statements left over whose rows
  number the unknowns, the rest square and perfectly matched, the widest inner block smallest),
  swept until still (`TEAR_SWEEPS`), and the rows left over brought to zero by damped Newton
  over the numbers alone, by differences (`TEAR_DIFF`, `TEAR_STEPS`, `TEAR_HALVINGS`).  At most
  `TEAR_MAX` (2) numbers; tried first in such a block, after a failed whole solve elsewhere, and
  `z` is left as it was where it fails.  **A block finding such a number from a row a search
  reads is torn first too** (#904, `finds_numbers`, `is_searched`: a flank's least area factor
  within its blank, `envelope::regular`): whole, its row reads nothing until the rest of the block
  is placed, so it comes to no root, and each start `Search` tries — its points scattered at the
  drawing's size — asks the search afresh, far from any answer it remembers.  The hypoid's balance
  so took a hundred searches and twelve seconds before its tearing found what it finds torn first
  (8.854877°) in six; `regular_cost::the_balance_searches_each_flank_a_few_times` is the gate.  The tearing is a fact of the compile's structure, worked
  out once (`System::tearings`; a steered solve passes the blocks again): each choice is matched
  alone and compared by its widest part (`graph::widest_block`), only the one chosen ordered.
  **Where no statements can be left over for all of them, a block finding them from a contact
  is torn at each one alone** (#345 S4, `torn_at`), the later column first and the other only
  where it does not come out, the number not held found inside with the geometry.  A lag stated
  of a meshing's contact is ten rows a tearing can leave over only whole, so two ease
  curvatures, one read off that lag and one off the angle of the contact's path (one row), have
  no tearing together; the structure allows holding either, and which comes out is the search's:
  `spiral_bevel/meshing_problem.sv` comes out torn at its lengthwise ease (the later), its
  profile ease found inside from the lag's contact, from seeds on either side of what it comes to
  (`meshing_problem::the_pair_solves_to_its_ease_from_its_seeds`); solved whole, that block's
  Newton wanders off from seeds a few percent from its root.  A block that fails whole elsewhere
  is torn only at all its numbers, as before.
  A seed of a place (`seed_param`, `meshing_seed`) is a grid search, and its last `SEEDS_KEPT`
  answers are remembered against their whole question (`infer::Recent`): the elaborator's passes
  and a steered solve ask the same ones again.  The spiral bevel's face mill was the case: its
  pressure shift and cutter radius were found by balancing the profile radii of its flanks, and at
  a ten-tooth pinion, where that balance had no root, the solve ran to its iteration limit; since
  #904 the shift is found by tying two flanks' least area factors, and is found there too
  (`hypoid_machine::the_pair_retargeted_finds_its_shift`).
- **A pass through every block is polished in its own frames** (`blocks_then_polish`, #283): the
  constants it read last stand for the whole-system DogLeg that follows, since a point it held on
  a line turned since compiling is off that line by the turn in the compiled ones; they are put
  back where the pass broke or the polish fails, so a pass not kept leaves the system as it was.
- **A bound reads its number as solved**: `Constraint::reading` of a constraint whose number is
  a free variable reads the number where it stands, not the seed, so `distance(>= R)` with `R`
  found is decided at the found `R`.
- **Settled** ([docs/iteration-limit-rescue-plan.md](../iteration-limit-rescue-plan.md)):
  `SolveResult::settled` is `success && status != 4`; a DogLeg accepted on its iteration limit
  can be 1e-3 of the extent off. With `retry` and `Rescue`, `System::block_rescue` tries the block
  pass on an unsettled DogLeg: a failure from the start, kept if it succeeds; a limit stop from
  the stop, kept if it converges (status 0), else from the start, kept if it settles, else the
  first pass that settled, else the stop bit for bit. Drags (`retry` off) never see it.
  **A failure the pass leaves is tried a part at a time** (`parts_then_polish`, method `parts`):
  what the start settles already is held (`settled_at`: a block whose rows are met there and read
  only what is settled, in solve order), the rest falls into the connected components of its
  equations and unknowns, each is minimised alone from where its blocks, solved in order from
  their own seeds, leave it (`in_order`), or from where it was drawn where one comes to no root —
  by blocks searched for their roots where whole it comes to none — and the whole system from
  there; kept only where it succeeds.  The order is what keeps a point where it is hinted: solved
  with a midpoint nothing hints, a point on the ray through it turned over to the ray's far end
  (`block_solve::a_point_drawn_on_a_ray_to_a_midpoint_stays_at_its_end_of_the_ray`). Two chain
  pipes through a hull, a cabin and a hull's own drawing are tied only by their frames' origins,
  which stand from the start, and minimised at once they share a trust region that steps each no
  further than the worst allows: every part added to an assembly so cost the others their
  iterations, and a boat whose parts each solved in tens of steps failed at a hundred.
  `block_solve::parts_tied_by_what_the_seeds_settle_are_solved_as_each_is_alone` is the gate.
  **And as soon as the whole is slow** (`System::whole_or_parts`): a document's whole-system
  DogLeg not come out in `PATIENCE` (25) iterations gives way to the parts, kept where they settle,
  and runs from the start to its limit only where they do not, or the drawing is one part; where
  that fails too, what the parts came to is the rescue's and is not solved for again.  A boat
  of a hull, a cabin and fittings ran the whole to its limit twice, then its parts in the time of
  one of those iterations, at every solve its elaboration makes.
  **Only a settled solve is an answer** (#449): a recovery of a failed document solve
  (`RECOVERIES`, `System::recompiled`) is kept only where it settles — a remesh
  (`recompiled`'s `nearer`) also where it ends nearer to holding, still a failure, so that what is
  said of the drawing is how far it read — since a recompile changes
  the yardstick — a point run off towards infinity (two equal circles' parallel tangents held to
  meet) widens the extent `resized` compiles at until a contact 0.13 mm off its 20 mm circle
  reads as 3e-8, and was accepted on the iteration limit.  **Nor is a drawing solved by how far it
  ran** (`unless_run_off`, status `RUN_OFF`): a row that comes to a number at infinity and not to
  nothing, `|p − q| − d` with `p` and `d` going together, is under the tolerance from far enough
  out, so a document solve that ends more than `RESIZE` times as wide as it began holds only
  where what it is off by, times the square of how far past that it ran, is within the tolerance too,
  its recoveries judged alike.  The square, since a row need not fall as the distance does: a tangency
  to a set stated by an angle is a rate of that angle, and a cone's tip 196 m off read as touching
  (#1798, `unsettled::a_cone_run_off_does_not_touch`).  `tests/found_distance.rs` is the gate.  `SolveResult::outcome` is the one
  wording — *solved*, *stopped at the iteration limit*, *did not solve* — that `solventc`
  prints and the report's JSON carries (`settled`, `outcome`); its exit code and its exports
  read `settled`; the ABI's result is nine numbers, `settled` last (`write_result`, the
  binding's `RESULT_LEN`).  The diagnosis cannot tell from a pose whether a solve settled there,
  so the caller says (`DiagnoseOptions::settled`, true by default; `solventc` and the page pass
  the solve's): where not, no claim is judged on the pose (no list holds it), the conflict
  search runs even where every row reads as holding, and a drawing it finds no conflict in is
  `Unsolved`.  A caller reading only what moves asks `diagnose::movable` (`views::place`'s
  rounds): `under_params` as the whole diagnosis reads it, whole and by parts, and nothing else —
  no left null space, no conflict search, no claim, no solid
  (`reading_only_what_moves_moves_what_the_whole_diagnosis_moves`).
  The diagnosis's own scratch solve (`stationary` above) counts only where it
  settles.  `tests/unsettled.rs` is the gate.  A pose *already* far out when the system is
  compiled settled under the old yardstick — every row over an extent that point stretched —
  and so passed every guard here; rows are now judged at their own sizes ("Solved" above,
  #492).
- **A drawing over a declared parameter is followed, not solved once** (#391 S4): continuation
  (`follow.rs`) marches the drawing's own solve along the parameter from its interval's start, one
  branch carried by the Jacobian's orientation and a bounded corrector step, and stops at a
  singular instant, saying whether the motion turns back there or two branches cross. The
  diagnosis counts per parameter the freedom it drives (`Diagnosis::parameters`). The contract —
  step control, what is a branch jump, how a singular instant is reported — is
  [parameters.md](parameters.md)'s.
