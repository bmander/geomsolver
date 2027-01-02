# The kernel as a whole

Part of [the kernel's contract](README.md): what the crate is and how it is released, its modules,
its errors, its work on threads, the context a caller passes in and what is kept in a curve or a
sheet, the recipe and solid graph it builds from, and its plan's rungs.
Read it when you touch `lib.rs`, `error`, `util::context`, `util::kept`, `recipe`, `graph`, `plan`, the public surface
(`api.txt`), or the release. Each rule is a
heading that states it; its **Gate** names the tests that hold it, by module and name — in this
crate's `tests/` unless said to be in the solver's suite, which is geomsolver's
`rust/gcs-core/tests`. An issue number (#n) says where a rule came from; what a case read before the
rule held is in [history.md](history.md).

## The kernel is a clean-room crate of its own, cad-kernel, kept in and released from this repository

**Gate:** no test; the release's workflow, .github/workflows/cad-kernel.yml, which runs this suite
from the package.

**The Rust B-rep kernel** ([plan](../../../docs/rust-kernel-plan.md)); clean-room — OCCT is LGPL,
this repo MIT: its code is never translated, only its behaviour and conventions studied.  It is its
own crate, `cad-kernel` (`rust/cad-kernel/`, MIT OR Apache-2.0), which names neither the solver nor
the language; `gcs-solve` re-exports it as `brep` and adds what reads the model (`brep::sweep`,
`brep::export`), so its paths below are `gcs_core::brep`'s as before.  **It lives here and is
released from here**, to crates.io, by a tag `cad-kernel-vX.Y.Z` on main
(`.github/workflows/cad-kernel.yml`, prepared and tagged by `scripts/release-cad-kernel.sh`); no
other repository holds a copy.  A release is the commit the whole fast suite passed at, whose
`rust/cad-kernel/Cargo.toml` names the tag's version and whose `rust/cad-kernel/CHANGELOG.md` has
its section; its package builds alone and runs its own suite (`rust/cad-kernel/tests/`, #1077),
documents without a warning, builds for wasm, and keeps semver against the version before it (`cargo
semver-checks`: under 0.x a breaking change is a minor bump).  What builds on the kernel from
outside pins a released version: it is measured beside other kernels on
https://github.com/bmander/brep-bench at the version that names.

## The public surface is what the crate's root names, listed in api.txt; the module tree is no part of it

**Gate:** `smoke::a_block_drilled_through`, `smoke::a_step_file_written_and_read_from_the_root`,
`smoke::two_squares_of_the_plane_unite_into_one_region` (named from the root alone); and, for the
list, no test: test.yml's kernel job, which fails where scripts/cad-kernel-api.py --check reads a
surface that is not rust/cad-kernel/api.txt.

**The surface is decided** (#1078).  What a stranger builds on is re-exported from the crate's root
(`lib.rs`, its block of `pub use`s, and the root's own namespaces `region`, `sweeps`, `exchange`,
`space` and `plane`, where names would otherwise meet), so a caller's imports name no module of the
tree and a module moved inside the crate breaks
none of them.  Every module of the tree is `#[doc(hidden)]`: it is the door through which
geomsolver's solver, this crate's suite (`tests/`) and its probes (`examples/`) reach the kernel's
internals — a sweep's pieces, a debugging dump, the typed recipe — by paths any release may move,
which the documentation does not show and semver (`cargo semver-checks`, which skips hidden items)
does not hold; a method of a public type the solver needs and a stranger should not build on is
`#[doc(hidden)]` itself (`Profile::of`, `Surface::offset`, `Solid::recipe`).  A payload a geometry
kind carries that the kernel computes (a traced, slid or turned curve, an affine image) is opaque:
its type is named nowhere on the surface.  An item no one outside the crate names is `pub(crate)` or private, so a helper is no
commitment; one the solver or the suite needs is `pub` behind the door, and joins the surface only
by a line of the root.  **The surface is a written list**, `rust/cad-kernel/api.txt`: every item
rustdoc documents — a function with its signature, a type with its public fields or variants, the
methods of its inherent impls and the traits it implements — read from rustdoc's JSON by
`scripts/cad-kernel-api.py` (`--write` writes it, `--check` fails on a difference), so a new public
item is a line a review sees.  **A release that changes no line of it is a patch release**, and one
that changes a line is not (`scripts/release-cad-kernel.sh prepare` refuses either mistake against
the list at the last release's tag).

## The kernel's modules are geom, topo, build, props, query, ssi, boolean, mesh, step and recipe

**Gate:** `brep::a_net_closed_round_onto_two_poles_is_a_ball`,
`brep::the_sphere_the_cone_and_the_torus_are_their_closed_forms`.

`gcs_core::brep`: `geom` (surfaces parameterised as OCCT/STEP do, closed-form inverses, signed
distances, `Traced` intersections), `topo` (`Brep`: oriented uses with pcurves, degenerate poles — a
sheet's net whose row of poles collapses to a point one too, `build::grid_sheet` as `sew::sewn`,
`brep::a_net_closed_round_onto_two_poles_is_a_ball`; `check`, `pinches`), `build` (prisms, drafted
prisms, revolutions and canals of line/arc/circle/spline profiles; the sphere, the cone and the
torus by their numbers as OCCT's `MakeSphere`/`MakeCone`/`MakeTorus` take them, each its meridian
turned — `sphere(c, axis, r)`, `cone(o, axis, r0, r1, h)`, `torus(c, axis, major, minor)` — and the
ellipsoid, `ellipsoid(c, axis, x, [a, b, c])`, the unit ball on that frame stretched — and what is
no such solid refused by name: the kernel's API speaks the vocabulary its other users bring, which
the language need not, `std.sets.Sphere` staying a set over `distance`; `tests/brep.rs`'s
`the_sphere_the_cone_and_the_torus_…`), `props` (volume by Green's theorem), `query`, `ssi` (closed
forms, else traced), `boolean` (split, arrange, classify, assemble), `mesh` (constrained Delaunay
refined to a measured sag), `step` (AP214, its pcurves only where the curve in space does not say
them, and seam curves), `recipe`.

## The kernel's modules stand in layers, and a module names only its own layer and those below it

**Gate:** `layers::no_module_names_a_higher_layer`, `layers::every_module_stands_in_one_layer`,
`layers::step_does_not_name_step_read`, `layers::the_reader_finds_what_a_path_names`.

**The kernel is layered** (#1079), lowest first: numerics (`util`, and `error`, the one error every
layer refuses by); geometry (`geom`, `nurbs`,
`affine`, `enclose`, `jets`, `plane2`, `planar`, `cubic`, and what a curve or surface is defined by: the
turned, slid, traced and parallel curves, a face family's sheets, the motions of `trajectory`);
topology (`topo` — a face's name in two halves, the meetings a B-rep is given, its image under an
affine map — and what is read of a B-rep alone, `props` and `mesh`); operations (`ssi`, `near_axis`, `query`, `bearing`,
`meeting`, `tolerant`, `boolean`, `complex`, `sew`, `flush`, `sliver`, `sound`, whether a boundary
is a solid's, and `fit`, a face's surface as a net); features (`build` — with a profile as written, `build::written`, and the solid a face
family bounds, `build::family` — `canal`, `fillet`, `rounds`, `spill`, `corners`, `offset`,
`draft`, `defeature`, `taken_out`, `pattern`, and `section`, a solid of revolutions read from its B-rep and cut
by a half-plane); exchange (`step`, `step_read`, `step_file`, `step_check`, `json`); sweeps
(`swept`, `contact`, `zero_set`); the graph (`recipe` and `graph`, over the sweeps: the front doors
that write or plan a node are the graph's, `graph::sweep` and `graph::cut_from`, and what reads a
recipe is the recipe's — the sector's `recipe::sphere_centres` and `blank_from`, and a recipe of
revolutions read as a section, `Sectioned::of`).  A module names only modules of its own layer and
the layers below it, with no exception.  The order is read from the source, not kept by hand:
`tests/layers.rs` reads every path a module writes from the crate's root (`crate::m`, `super::`
climbed to the root, a group's first names) and fails a name of a higher layer and a module placed
in no layer.
`lib.rs` is the door, and no rule.

## A search's warm start is forgotten at every arrangement and parallel item: a split is the same on any thread

**Gate:** `arrangement::a_split_is_the_same_narrated_or_not_on_any_thread`,
`family_rounds::a_kept_roll_is_the_same_whatever_its_thread_was_asked_before`,
`creased_sheets::a_sheet_made_where_one_was_dropped_answers_with_its_own_foot`,
`traced_meeting::a_traced_curves_point_is_the_same_asked_again`,
`swept_closed::the_ball_end_mill_screwed_through_a_ring_sector_is_refused_by_its_inverse_maps_budget`.

A search's warm start (`util::warm`: a sheet's, a blend's, a wall's last foot) is forgotten at every
arrangement and every parallel item and kept as it was across narration, so a split is the same bits
run under a context that says `Say::Booleans` and one that does not, and on any thread
(`arrangement::a_split_is_the_same_narrated_or_not_on_any_thread`).

What a boundary keeps of itself (`Brep::kept_of`, its nets) is made from no warm start either, and
leaves its thread's as they were: whichever of its readers asks first makes it, on whichever thread,
and every other takes it (`family_rounds::a_kept_roll_is_the_same_whatever_its_thread_was_asked_before`;
the 3DBenchy's file differed run to run in the last digits of 24 000 of its lines).

A start is kept by the surface's own number (`warm::Own`), never by its address: a sheet made where
one was dropped answered the same point with the dropped one's foot
(`creased_sheets::a_sheet_made_where_one_was_dropped_answers_with_its_own_foot`), and which sheets
those were was the allocator's to choose, so one run in six wrote another file.

What a thread keeps of answers (`warm::Answers`: a traced curve's point and rate at a parameter, a
sheet's foot from a hint) is no start. It is the answer itself, found again by the thing's own number
and the bits of all that was asked, and kept only where no start was asked for in reading it: so it is
a function of what was asked alone, it needs no forgetting, and keeping it changes no bit
(`traced_meeting::a_traced_curves_point_is_the_same_asked_again`). Nor is an answer kept whose reading
is charged to a build's budget (`meter::charge`): the build would be refused at another place asked
again (`swept_closed::the_ball_end_mill_screwed_through_a_ring_sector_is_refused_by_its_inverse_maps_budget`).
About half of the points a sweep asks
of its body's edges it has asked before.

## What a caller sets is one context passed in, and the kernel reads no environment

**Gate:** `context::no_read_of_the_environment_in_the_crate`,
`context::a_context_is_what_its_variables_ask`, `context::a_context_run_reaches_every_core_and_is_put_back`,
`context::counts_are_the_contexts`.

What a caller sets — what the kernel narrates (`Say`), the plan's mode (`Mode`), a trim meeting
every pair, where a failed build is written, and the counts a meter reads (`Counts`) — is one value,
`Context` (`util::context`), made by the caller and either set once for the process
(`Context::set_default`) or run under (`Context::run`), which the parallel map hands to every worker
and puts back after, a panic too (#1082).  The library reads no environment: the CLI and the FFI read
theirs at the door and make a context of it (`Context::from_vars`, which names each variable, the
caller doing the reading), and so do the examples.  A count is the context's, its clones', and no
other's, so two pieces of work counted apart are counted apart on any thread.

## Nothing is kept beside what it is read of: no `static` and no `thread_local!` outside `util`

**Gate:** `context::no_static_and_no_thread_local_outside_util`,
`arrangement::two_booleans_share_nothing_on_two_threads_or_in_either_order`,
`family_rounds::a_familys_nets_are_read_once_and_kept_in_it`.

What an operation keeps is a field of it (an arrangement's joins are its `Complex`'s, the feet it
inverted its tolerant pool's), and what is read once of a curve or a sheet — a spline's span index,
forms, size and last feet, a net's index, pole tree and size, a blend's reach and samples, a turned
or slid curve's size — is kept in the thing (`util::kept`), read the first time it is asked and
dropped with it (#1082).  A kept slot is no part of what the thing is: a clone starts empty, every
slot equals every other, and none prints; a thing is built through its constructors (`BSpline::of`,
`Net::of`, `Blend::of`, `Turned::of`, `Slid::of`, `Trochoid::of`, and the `with_*` that make a
changed one), and one changed in place while it is built forgets what it kept (`forget`).  A
`Brep` keeps its edges' uses and its boundary put on its nets (`fit::on_nets`: each face on an
affine image or a family's own net put on that net, which a body rounded run by run asks of every
run, and its family walls' areas measured each time cost a Benchy minutes), and forgets both when
it is changed in place (an editor taken of it, its faces renamed, its tolerances measured).  So two
Booleans, on two threads or one after the other in either order, are the same bits, sharing nothing.
Only `util`, the numerical ground, holds a `static` or a thread-local: the context, the meter, the
warm starts, a thread's answers (`warm::Answers`), the balls an offset's feet are proved in
(`warm::balls`) and the parallel map's marks of
its own workers.

## Every elementary function is the crate's own, never the platform's

**Gate:** `fmath::the_trigonometric_functions_are_within_two_ulps`,
`fmath::the_hyperbolic_functions_are_within_three_ulps`; and, that no other is called, no test:
test.yml's solver job, which runs make platform-math.

`f64::sin` and its kin are the platform's: the C library picks their code by the processor (glibc's
for one with FMA and one without differ in the last digit of some hundreds of arguments in a
million), and a wasm build has another's. So a sine, a power, a `hypot` is `util::fmath`'s (`x.dsin()`,
by the trait `Det`), the same bits everywhere, `powi` too, whose precision Rust leaves open.
`sqrt`, `mul_add`, `floor` and the four operations are exact by IEEE and stay the language's. The
gate is clippy's `disallowed-methods` (`rust/clippy.toml`), which reads types: an interval's or a
jet's own `sin_cos` is not one of them. An enclosure that takes one of these widens it by a part in
1e12, far past the two units in the last place they are good to.

## A solid is the same bits on a machine of any number of cores

**Gate:** `any_cores::a_run_of_traced_booleans_is_the_same_on_any_number_of_cores`,
`any_cores::a_hollow_and_rounds_are_the_same_on_any_number_of_cores`,
`any_cores::a_sweeps_coverage_is_the_same_on_any_number_of_cores`,
`brep_offset::a_solid_is_the_same_bits_on_one_core_as_on_many`.

How many threads there are decides how fast an answer comes, never which: work read ahead because
there was a core for it is dropped where one thread would not have asked it, its refusal too, and
shares are joined in the order of the work, not of the threads. No clock is read but to be told. A
test asks what a machine of `n` cores answers by `util::par::as_if`. (That a sine is the same on any
processor is the rule above.)

## Work asked of the cores from a worker of theirs is done on that worker

**Gate:** `any_cores::a_run_of_traced_booleans_is_the_same_on_any_number_of_cores`.

And work asked of the cores from a worker of theirs is done on that worker (`util::par::threads` is
one there), not on threads started for it, which a cell's interior read inside a read of every cell
spent most of its time doing.

## The recipe is typed values, never text

**Gate:** no test; the types hold it (recipe::Node has no text to read).

**The recipe is typed values, never text** (`recipe::Recipe`, `recipe::Node`): `solid::cad` and
every node writer build the nodes themselves, and every reader — this kernel's build and meridian,
`section`, the swept cutter and sector, `solid::exact`/`canal`, the native host's `Session` —
matches a `Node`; nothing is written as JSON and read back.  A profile stays as written
(`recipe::Section`, the numbers the native host hands on) until `Profile::of` reads it, and
`Profile::section` writes one back.  A new node or field is one variant or field and one arm of each
match.  Every writer writes its points through one `recipe::Writer` (millimetres, about the world's
origin or `cad::recipe_about`'s), which returns the numbers themselves.

## A placement that reflects gives the solid's image

**Gate:** `placed_images::a_reflecting_placement_is_the_solids_image`,
`placed_images::a_body_is_cut_by_an_image`.

`Node::Placed` takes any rigid matrix, one of determinant −1 included (`Rigid::reflects`): its solid
is `Brep::placed`, the source moved, or reflected into a B-rep of its own hand (`Brep::reflected`).
The plan asks a reflected source whole, since the solids a region is asked within are moved and not
reflected, and a sweep behind a reflection is fused by none of its rules (`Plan::fused`): it is
built and then reflected.

## A kernel error has a kind

**Gate:** `brep::an_edge_used_twice_each_way_touches_and_one_used_once_is_open`.

**A kernel error has a kind** (`brep::KernelError`, `Kind`): `Brep::check`'s edge used as often each
way, more than once, is `NotManifold` (material touching along it: what `boolean::combined` and the
body's stratum act on), one used more often one way or never `Open` (a face missing: the kernel's
own failure, which the stratum never reads as rounds meeting;
`brep::an_edge_used_twice_each_way_touches_and_one_used_once_is_open`), a recipe of another kind
than a route builds (`Recipe::meridian`, `Sectioned`) or a sweep refused by its road is `Refused`
(its caller builds it another way), a search that proved nothing `Unproved`, a build past its budget
`Stopped`, and a shape shown not to exist at all `Impossible`; its message is all it says, and it
becomes a `String` where a caller outside `brep` wants one. Never match an error's text.

**`Impossible` is said only where it is shown** (#961): that no ball of a round's radius stands in
the wall behind its edge (`fillet::smooth::thin`;
`seams_apart::a_mouth_whose_wall_is_thinner_than_the_ball_is_refused_by_the_wall`). A shape this
kernel has not learnt to build, or gave up on, is `Failed`, however unlikely it looks: a caller
tells its reader the one cannot be had, and the other not yet. `Kind` and `KernelError` are
`#[non_exhaustive]`, so a kind or a field more breaks no caller.

## The kernel has one error, from the innermost refusal to the door

**Gate:** `kernel_error::a_meeting_the_trace_could_not_follow_reaches_combined_with_its_point`,
`kernel_error::a_build_past_its_budget_reaches_combined_stopped_with_its_point`,
`kernel_error::a_query_refusal_converts_keeping_its_kind_and_witness`,
`kernel_error::a_shallow_march_converts_keeping_its_point`,
`kernel_error::a_refusal_said_is_its_words_alone`.

**Every fallible function of the kernel answers in `KernelError`** (#1080, `error.rs`): no
signature returns `Result<_, String>`, and nothing converts a string into it — the compiler refuses a
bare string as an error, so an error is built by its kind (`KernelError::failed`, `refused`, `new`).
Beside its kind and its words it carries a witness where there is one (`Witness`: a point, a
parameter, a point of a surface's parameters, the box a search could not settle), what it is about by
id (`About`: a face, an edge, a vertex, a file's entity, a recipe's node) and the phase it stopped in
(a Boolean's `"arrangement"`, `"selection"`, `"check"`; a sweep's stage); `at`, `of` and `during`
add them and keep what an inner refusal named, and `saying` rewords an error and keeps the rest, so
a caller that adds its own words loses nothing of the refusal it carries. A typed refusal stays where
a caller matches on it (`query::Refusal`, `ssi::Shallow`, `swept::closed::Unbuilt`,
`step_read::Refusal`, …) and converts into the one error keeping its witness (`From`): a refusal
raised in `ssi` or `query` arrives at `combined`'s caller with its kind and witness (an edge's
reading refused is `Unproved`, its box the witness, the edge and the face what it is about; a
meeting no trace followed, the point where the surfaces meet). Said (`Display`),
an error is its words alone, and written out (`Debug`) its kind and words as before the error carried
more — as `Unbuilt::Failed`'s is its words — so no message the solver or `solventc` prints changes.

## A recipe is built from its root

**Gate:** `solid_graph::the_arrangement_and_the_reach_trim_are_held_to_the_plain_plan_as_sets`,
`solid_graph::the_shadow_and_the_pieces_are_held_to_the_plain_plan_as_sets`,
`solid_graph::the_clip_is_held_to_the_plain_plan_as_sets`, `solid_graph::the_plan_is_deterministic`.

**A recipe is built from its root** (#1068, `recipe::plan`; the rules themselves are
docs/contract/generating.md's): `Recipe::build` is `plan::Plan::new(recipe, Mode::asked()).built()`
— each node built under the request its readers hand down (`Whole`, or `Within` a region: a meet of
boxes and solids, `plan::Region`, which a placement carries back by its motion), a node any reader
asks whole built whole once. The body rule is one walk with two drivers (`recipe::body_by`): its
stock and each operand fetched as the build hands them (`Fetched::Operand`), or a step answered by a
rule fused over the body so far and the operand (`Fetched::Done`, what the body knew of its faces
going no further); an operand with nothing of it where the step reads it changes nothing, or kept in
common leaves nothing. Faces are named by their nodes as `build` names them (`FaceOrigin`, routes) or,
for a graph a program wrote, left as the kernel built them (`Plan::unnamed`).

## A recipe a node of which is built from itself is refused by a solid of the cycle

**Gate:** `cyclic_recipes::a_drill_ended_by_a_round_of_what_it_cuts_is_refused_by_name`,
`cyclic_recipes::a_cycle_of_any_kind_and_length_is_refused_by_the_name_of_a_solid_in_it`,
`cyclic_recipes::what_only_looks_like_a_cycle_is_built`.

**A recipe is walked for a cycle before any of it is asked or built** (#1891, `plan::cyclic`): from the
root, through what each node reads (`plan::reads`), the walk keeping its own stack. A node met on its
own path is refused, by the first of the cycle that has a name and through which others it is built
from itself, about that node (`About::Node`). The plan's own walks go down the graph with no guard, and
end because it does. A node read by several is no cycle, nor is one the root does not reach, and the
order the nodes are listed in is nothing to it.

## A set of no end is ended by material read where that is made

**Gate:** `endless_sets::a_set_ended_by_material_a_motion_puts_elsewhere_reaches_it`.

**What ends a `through`, a `half` or an `endless` node is a list of `Use`s** (#737, #1913): nodes built
before it, and the motion that puts what the node says among them. A prism's profile is moved by it
and spans the box of the nodes; a half-space or a set is ended by that box moved back (`Use::about`).
So a set may be ended by a copy of a node without the copy being built first, which where the copy is
of what the set cuts would be a cycle.

**A `Use` may say a box itself** (`Use::reach`, #1953), read as the box of its nodes is: about what of the
node is kept, where that is closed by what no node has an end for (two half-spaces across a prism).
Whoever writes the recipe works it out of the geometry.
**Gate:** `endless_sets::a_box_ends_a_set_as_material_does`.

## A meridian asked for towards its own line is read in the line's own half-plane

**Gate:** `planar::a_meridian_towards_its_own_line_is_read_in_the_lines_half_plane`, in the solver's
suite `rack_cut::a_blank_turned_about_any_axis_is_cut`.

**A meridian asked for towards its own line is read in the line's own half-plane** (#527,
`Recipe::meridian`): the seam a caller names is its part across the line, and one within a
thousandth of a radian of the line has none but rounding, which normalised is not square to the
line. The half-plane is then one the line gives (`space::across`), so a revolution about any line,
the world's x among them, reads one well-defined region.

## A sweep is a node of the recipe, and asked whole it is its door's solid

**Gate:** `solid_graph::a_swept_node_asked_whole_is_its_doors_solid`,
`solid_graph::a_body_cutting_a_sweep_with_no_rule_is_the_sweep_then_the_boolean`.

**A sweep is a node** (`Node::Swept`), asked whole its door's solid to the bit
(`solid_graph::a_swept_node_asked_whole_is_its_doors_solid`), and with no rule a body cutting it is
that solid then the Boolean (`a_body_cutting_a_sweep_with_no_rule_is_the_sweep_then_the_boolean`).

## A writer's rules answer a body's stock and its cuts at once; what they leave is the kernel's rules'

**Gate:** in the solver's suite `solid_graph::a_drawings_closed_sweep_is_built_by_its_graphs_plan`,
`solid_graph::a_generated_gear_stays_on_the_sheets_rule`.

**A writer's rules** (`plan::Rules`, #1068 G4) are asked of a planned body with nothing put on it
and no late term before the kernel's: what reads what the kernel is not handed (a drawing's classes
of sweep, docs/contract/generating.md) answers the body's stock and the cuts it takes at once
(`plan::Brought`), never building the stock's node, each cut recorded under its rule
(`Rule::Envelope`, `Region`, `Sheet`); every step it leaves goes to the kernel's rules from what it
built, and its refusal is the body's. The plan with no rule applied asks none of them.

## A node's identity is what it is made of

**Gate:** `solid_graph::a_nodes_identity_is_what_it_is_made_of`.

**A node's identity is what it is made of** (`recipe::identities`: its name and its node's `Debug`
text, every node it reads renamed by that node's identity, `Node::relabeled`, SipHash under fixed
keys): the plan builds a node written twice once, a sweep's door is asked once by its identity, and
a body's stratum is known by its terms' identities (`StratumKey`, `Strata::of`, `Offered`;
docs/contract/rounds.md) — `solid_graph::a_nodes_identity_is_what_it_is_made_of`.

## What a boundary keeps of itself its copies share, and a change parts them

**Gate:** `family_rounds::a_familys_nets_are_read_once_and_kept_in_it`.

**A boundary keeps what is read of the whole of it once** (`Brep::on_nets_kept`, the boundary on its
nets; `Brep::kept_of`, whatever is made of it alone by all that is asked of it: the ball rolled along
a whole smooth crease by its edges, the radius and the tolerance, a run's finished piece, the body
grown, shrunk or hollowed by a node), and a copy,
being the same boundary, shares it: a rim over fourteen walls is fourteen runs, each its stretch of
one roll, and the gate of the region a run is of reads the piece the body built of it takes. A
refusal is not kept. **Whatever changes a boundary parts it from its copies first** (`unshare`: the
editor as it opens and as it finishes, `forget`, a renaming, a pole closed), and what is made by
changing a copy starts from one that shares nothing (`apart`: moved, reflected, mapped) — a boat
moved a hundred up and read on the nets of the boat it was a copy of would be rounded where it no
longer stood.

## A program writes the solid graph, lowered to a recipe and built by its plan

**Gate:** `solid_graph::the_rust_frontend_writes_the_same_graph`.

**A program writes the graph** (`graph::Solid`): a leaf, a primitive (built as the graph is
lowered), a sweep, a Boolean, a placement, lowered to a recipe one node per handle (`Solid::recipe`)
and built by its plan.

## Rung 2 is done: spline curves, extrusions and revolutions, stretches of curves, a section carried to its image

**Gate:** none yet.

Rung 2 is done: `Curve::BSpline` (`brep::nurbs`), `Surface::Extrusion`/`Revolution`, a face's
stretch of a traced or formula curve (`k from p to q`, `CurveE::trim`, `cad::HELD_MM`), and a
section carried to its own image (`build::ruled`: a drafted prism's offset — its corners where an
arc meets a side at an angle on the conics they move along, `build::ruled_by`, #962 — a canal's
screwed disc; `blend::Blend`, `blend::Iso` rails, `step::FIT`), each edge joined to the edge it
became at equal parameter fractions.  Two sections drawn apart are no input to it (#243 L3): what a
section becomes along a path is the face family's (`brep::family`).
