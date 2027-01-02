# Solvent: names, seeds, components, modules, words and blocks

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `syntax/`,
`flatten/`, `program/`, `modules.rs`, `style.rs`, or write `.sv`. An issue number (#n) or a spec
version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a rule came from.

**Model/drawing split (0.20):** `.sv` is geometry, constraints, hints and assertions only;
presentation belongs in `.svd` ([docs/solvent-drawing.md](../solvent-drawing.md)). This
supersedes older presentation instructions below: never write `class`, `style`, `view`, `section`,
`dimensions` or callout placements in model source. Model serialization and reconciliation omit
presentation. The drawing compiler and renderer stay in the core; hosts supply texts. Browser
examples are file or directory entries in `app/example-catalog.ts`, loaded via `app/remote.ts`;
V-twin is `rust/examples/vtwin/` (shared modules in `components/`). `.svd` shows the paper preview,
`.sv` the model canvas; `app/program.ts` keeps each file's source across switches; the `file` URL
parameter keeps the selected file. Every parsed file has an anonymous root; component definitions
are not instances. A file-level `preview { … }` adds root statements when opened as a model (also
via `.svd`) and is omitted entirely on `use` (params included).  **Its `unit` is the file's where
the file names none outside it** ([0.383], `own_units::file`): a part is the size used that it is
opened (`a_part_is_the_size_used_that_it_is_opened`); a file with a line of its own is in that,
and one with neither in millimetres.  **A file of `std` that names no unit has none**: a file of
definitions that carries no length of its own takes its caller's.  That is kept to `std`: what a
file of a user's means by a plain number does not turn on who uses it
(`std_takes_its_callers_unit_where_it_names_none`). Each V-twin part's setup
is its component's `preview` block (the plate's in `vtwin/components/frame.sv`); only the assembly
has a top-level `.sv`. Each of the engine's part files (`engine/*.sv` but its table) previews its
part about the world's origin as `engine.sv` places it, solid included (`tests/engine.rs`).
Source edits add geometry inside the preview, reusable definitions outside.
Hosts look for modules beside the model, then its ancestors, then the library, however the
model's path is spelled (architecture.md, **CLI**).
`web/tools/copy-examples.js` packages sources for static hosts; live files override them.

**Nothing is imported bare unless the `use` names it (Solvent §14.4, [0.30], [0.48], #94):** a
used module's component, relation word, param or group is written by full path —
`engine.parts.Rod(…)`, `hardware.nut14_af`, `components.dims.D` — only through the
file's own `use`, or bare where it lists the name: `use std.place (horizontal, vertical)`
(`Use::names`; `Module::uses` keeps each module's `Use`s). `Program::imported` is the one lookup;
`resolve_component`/`resolve_word` consult it after the file's own; `Walk::imported_params` puts
values and groups under their bare names at a root (a group as an alias of the module's). Per
file, not transitive, no prelude. `program/words.rs` checks every import as written: undefined
E101, twice / two modules / over the file's own top-level name / over a built-in word E071; a
module names its own bare. **What a module's top level reads is found in the module** (#1902): its
own names, what it imports bare, and the paths of the modules it `use`s, each by the key the walk
holds it under (`Walk::file_keys`), never a name of the document, whichever file is the document.
So `use big (seal)` and `mine := seal` name `big`'s group from any file importing the module, bare
or by path, to run over or hand on, and a name the module lacks is refused there though the
document has one (`Walk::written_in`). `tests/imported_groups.rs` is the gate, reading each module
alone and from files calling something of their own by the names it reads.
`Program::resolve_component(name, from)` resolves from the calling file (`Scope::module`);
`component_id` is program-wide identity (keys `CurveDef`s). `Walk::used_params` qualifies module
numbers (`module_params` keeps the module's own); groups register under their path.

**Relation words (§9.9, #94):** `a horizontal b := a level(v) b`, `flat(d) l := …`, `a above(d)
b := b distance(d, along: v) a` at a file's top level (`syntax::WordDef`, `Program::words`,
parsed by `parser/definitions.rs`: `word_definition_ahead`, `defined_prefix_ahead` before a call,
`word_args` keeping labelled texts). The flattener applies a use (`flatten/words.rs`,
`Walk::apply_word`, over `flatten/apply.rs`, #103): params by label (E004/E040) — but a word of
one parameter takes it bare too (`Walk::word_args`, [0.152], #463: `r above(7) q`; bare to a word
of two or more E004, to one of none E040; a bare argument inside a body passed on to a defined word
as a labelled one is, `pass_on`, and `word_dimension` edits it), a number
parameter bound in the body's scope, a word parameter where a word stands, an **entity parameter**
(`Param::Entity`, read where an entity stands: `n square(up: std.z) g`, #250) aliased as an operand
is — its text read as a reference at the use (`syntax::reference_at`), a direction word put in
place unless a name there is spelt so (`names_here`: a formal `up` given on) — and one only passed
whole to another word (`Param::Passed`) decided by what it is given, operands aliased,
every relation's span moved to the use's word (a parameter's dimension to its argument, so
`written` and `edit::set_dimension`'s `word_dimension` read it); nested words resolve from the
definition's file, a cycle is E003, an unknown word E102 naming the import. **A point's plane**
([0.152], #463): `o.plane` is the frame a point is drawn in (`program::resolve::follow`, `PLANE`,
`drawn_in`), so a word about a point in a view reads the view from its operand and stays closed;
`o.plane.normal` is minted once the memberships are in: `planes::drawn_normals` follows every name
in the flattener's `normals` to the frame it reaches, by whatever path, and gives it a normal
where it has axes and none yet (`Sketch::frame_normal`, #469; `tests/plane_normal.rs`). **An `in` reads it too** ([0.159], #461): `in pin.plane { … }`, through any
path to a point (`in pin.end.plane`), is that point's plane, so a body draws where its operand is
drawn with no plane formal. `planes::memberships` reads every other membership first and then
those reading a point's plane round by round, each once its point is drawn (`waits`, `frame_of`);
one whose point is drawn nowhere after the last round is E040 at the reference, as a point in space
is. `tests/relation_words.rs` (`a_body_draws_in_the_plane_its_operand_is_drawn_in`) is the gate. **An
instance's frame** ([0.185], #595): a body reading `g.std.D` of an operand or an entity parameter
`g` makes the use read the datums of the instance given for `g` — the pre-pass
(`framed::read_outside`) asks each use of a defined word what its body reads (`use_reads`,
through the words it uses in turn, a cycle ending it), so the instance stands in its own frame as
`d.std.D` written would make it, and the application reads the alias as an instance's datum
(`Lookup::instance_datum`); E111 for an instance whose body reads none is said at the use's word
(`Walk::resolve`), and `WordUse` names the instance as written beside the sets (`sets`), so the
culprit reads `d seats(…) b`. `std.place.seats`, `stands` and `raised` are the words;
`tests/frame_datums.rs` (`a_relation_word_over_an_instance_reads_its_frame_and_places_it`) is the
gate. A point standing in space is E040 at the operand, or at the use where the operand is a word's
body's — a relation that cannot settle says first why an operand whose name is found names nothing
past it (`relations::constrain`), rather than that it has no kind; before the memberships (a
declaration's child) it is refused as not yet known. `Relation::word` (`Worded`) becomes
the source map's `WordUse` (`SourceMap::word_of`, entities), filed under the row the statement
made, and `io::describe_with` is handed it (`p horizontal q`): **the word is the statement's and
no `Constraint` holds one** (#108), so a row met without its source — a grafted copy's,
`io::describe`'s — reads as what it states (`tests/relation_words.rs::a_row_knows_no_word`).
`flatten::word_faults` (closure E101, a reserved word or a builtin of the fixity E071 —
`constraints::builtin_word` — names twice E001) is asked of
every definition (`program/words.rs`) and blocks its expansion. A body is one relation or several
with their declarations (#103); none is defined in a body. `horizontal` and `vertical` live in
`rust/lib/std/place.sv`, each twice: **one name, a line or two points, told by fixity** (words are
keyed by spelling and fixity, and an import of the name brings both, #1926). The core has neither;
the printer writes `level(v)` (`print::ordinate_text`).
`tests/relation_words.rs` is the gate. E071 is a component defined twice in one file, the document's
own included (a value twice is E001). `std.front` needs the document's own `use std` — a
definition's body, its file's ([0.167]). A drawn callout drops a module path
(`relations::unqualified`), and a module with a `preview` draws its own dimensions there and not in
a document using it (`Constraint::elsewhere`, [app.md](app.md)).

**A use named (§9.9, [0.149]):** `rim := A round(r) B` (and `rim := round(r) X`) parses as the
relation with `Relation::name` (`parser/definitions.rs`' `named_relation_ahead`, asked in
`definition` after the words read past a reference and ahead of the instance; a word of the
language's own — `is_operator`, `reserved_word` — is no such use, read as the declaration it
would name and refused there; `print::write_relation` writes the name back). Its application's
prefix is `{scope}{label}#{statement}.{n}.` (`flatten::keys::labelled`, `Walk::begin_nth`): the
label one segment with the statement, which no source name spells, so the steps a face's route is
read by — `solid::step_through` past the body's scope, `route_step` from a use's segment on, the
one reading `operand_primitives`, `brep::recipe` (a body's `steps`), `faces::face_reach` and
`carrier` share (`past_step`) — put each named use's label before its
solid's own leaf (`plate.rim.taken.round`) and two named uses' faces stay apart; the recipe lumps
lowered regions by their labels (`cad::Walk::lump`), so a named round's pieces keep its names. The
label is the body's (`Walk::body`: a declaration, a param, a group, an instance, a set or another
named use of it is E001), and a named relation no defined word expands is E001 at the name
(`walk_relation`). `tests/composed_rounds.rs` is the gate.

**Predicates, applied (§9.9, §6.21, 0.50, #103):** a relation word and a set are one predicate —
parameters given at the call, **bound variables** (a word's operands, a set's point) filled at
the use — applied by one routine, `flatten/apply.rs`: `begin` (an `Application`: the closure
under the use's prefix `{scope}#{stmt}.0.`, and where its output starts), `bind_to_use` (each
bound variable an alias of the use's operand; one naming nothing is E101 once at the operand,
`use_aliases`/`failed` in `resolve`), `inherited_twin` (differentiated already where the use is),
`apply` (a dimension that is a parameter put at its argument for `written` and
`edit::word_dimension`, every other at an empty span; the body walked per `walks`; every relation
the application made stamped with the use's id/span/path, claim, placement when it makes one
relation, word spans at the use, and `Worded`, the outermost use's, its operands by their
absolute names: a word used in the body has operands of its own,
`relation_words::a_word_in_a_body_leaves_the_outer_use_its_operands`).  `syntax::Relation::of`
builds a relation with nothing but its form.  Words: `WordDef::body` is `Vec<Stmt>` (one relation, or `{ … }` of relations and
declarations, and [0.222] equations of integrals, §9.12 — what an equation measures and is over
read as entities and what its numbers read as numbers, `param_kinds`; a claimed use claims them
and each carries the use's text as its `head`), applied synchronously in the walk's Relation arm (`Walk::apply_word`; numbers
bound in the closure's `vals`, selector words substituted; `applying_words` for E003, and E103 past `MAX_DEPTH`); sets:
`expand_use`.  A set may be written in place on the right of `in`/`tangent`/`distance(…)`
(`P::inline_set_use`, hoisted by `P::hoist_in_place` as a statement under a key the source
cannot write, `Chained::InPlace` naming the relation that holds it (#745), described by its
text).  The lexer reads a brace after `:=` as a group only before `}` or `name:` (`group_ahead`).
`tests/applied.rs` is the gate.

**A bound through a word ([0.222], §9.12, `flatten::words::bound_through`):** a word's number
parameter given as a bound — bare, `claim mass(<= 2kg) arm` (`[Bound, Dim]`, one parameter), or
labelled, `moment(i: <= I, about: l)` (the text `<= I`, `bound_of`) — is bound as its number, and
each comparison its body states with the parameter alone on one side becomes that bound: an
equation's `==` turned `<=` or `>=` as the parameter stands (`m == X` turned round), a relation
stating the parameter as its number given an `OpArg::Bound` before it. A parameter so given that
nothing in the body compares is E040 at the word. An unknown a given number reads is carried into
the closure's table as itself (`Aff::free`), so the number written into the body says its
coefficient's dimension (`values::of_vals_in`: `(480000 * (1mm)^(3) * bm)`, never a bare
`(480000 * bm)`). `tests/hydrostatics.rs` and `tests/measured.rs` are the gate.

**`ring N about C { … }`, solved over one copy (0.47, #96):** copies that are turns of the first
(the representative) about a point (in its view) or an axis held in its direction (in space).
The flattener expands it as a `cycle` (`BlockKind::Ring`, `Block::about`, `InBlock::ring`) and marks
every statement of copy k ≥ 1 `ir::Statement::turned` (`Site::turned`): its declarations are
built, its relations, holds, claims and branches are not (`program.rs`'s `stating`) — **save a
relation bounding the copy's own region solid's probe** (`{solid}#probe`, `flatten::is_probe`):
never a row, it is the copy's solid's term, read over its turned points, and the probe itself is
turned with nothing (`rings.rs` skips it), so a ball written as a set is one ball a copy (#904 /
`shaft_drive` finding 20, `tests/ring_balls.rs`).  So too every other point a copy's sets are
read at, whatever its key — a distance's from a set (`#7.m0`), a set's point outside (`#7.c`), a
point a `some` binds (`Probes::terms`, `Probes::binders`, `Expansion::probes`) — and every bound
on measurements (`Operation::Measured`): a countersink in a ring is one cone a copy, under its
rim (#948, `countersink::countersinks_in_a_ring_are_turned_with_their_rims`).
`program/rings.rs` pairs each turned entity with the representative's by key
(`prefix#id.k.rest` ↔ `prefix#id.0.rest`) into `Sketch::turns` (`model/turns.rs`): a point's,
circle's or arc's numbers are then **derived** (`Sketch::derived`, linear in the
representative's and the centre's params), owning no column — `System::col_of` is `-2 - k` for
one, its Jacobian folded into its bases by weights (`ent_w`, 1 elsewhere so every other bit
stands), its value settled in `apply_z`/`full_x`, at `expr::sync_free` and as each seed is written
(`settle_deferred`'s `Seeds`, so a seed reads a copy turned, #225); a turned arc's
intrinsic rows are not compiled; a turned curve evaluates as its representative, turned
(`curve_turn`). Readers outside `System` are told: `cgraph` leaves rows on copies to the
numeric residual, `decompose` writes none, the diagnosis reads a copy as free as its bases,
`Part`/`graft`/JSON (`"turns"`)/`topology_key` carry turns. E015 the index read in the body
(parser finds the reads, `Block::index_reads`), E021 a reference the turn would move or a copy
by index (`judge_rings`; an instance's entity argument or a use's operand is judged at the call as
written, `next.u` a turn, and a body reading the formal is not judged again: `WordState::arguments`,
#226), E022 a ring in a ring, E023
what a ring cannot turn (`rings.rs`). The ring's own turn is gauged outside (`hub horizontal
tip[0]`). `std.shapes.Polygon` and `Hex`, `gear.sv`, `gear_trace.sv`, `ngon.sv` and the Wankel rotor
are rings; `tests/ring.rs` and `tests/turns.rs` are the gates.
**A block's word may be a name** ([0.182], #598): `ring := Disc(…)` is a definition like any
(`defines` reads it before any keyword), and a statement opening with the word reads it as that
name where `words::opens_block` says no block opens — the next token `.`, `:=`, or a constraint
word with no `{` on the line; a header (a count, a condition, a walk) always runs on its line to
its `{`.  The parser's dispatch (`stmt`), its relation lookahead (`chain_starts`, which takes no
other opener as an operand), the colouring and the symbol index all ask it.
`a_block_word_defined_as_a_name_is_read_as_that_name` (`tests/ring.rs`) is the gate.
**An orientation word may be a name** ([0.186], #616): `ccw`, and `cw` retired (#76), are calls and
nothing else, so either with no `(` after it is a name the document defined (`cw :=
ConjugateWheel(…)`) — at a statement's head (`claim cw.body clear(1mm) ccw.body`) or after a joint
(`hub coincident cw.rim.center`).  `words::call_named` says so; the relation parser (`relation`),
the chain lookahead (`chain_starts`) and the colouring ask it, and `joint_word` never admits a call
word. `an_orientation_word_defined_as_a_name_is_read_as_that_name` (`tests/orientation.rs`) is the
gate.
**An instance declared in a ring stands in its copy's frame** ([0.177], #566): copy k's is the
representative's frame turned k steps, as its entities are, so a relation of the instance's body
reading the standard datums of the frame it stands in (`std.origin`, `std.x`, …:
`Lookup::reads_datum`, only where `Scope::in_instance_of` the ring) is not judged at all — nor is
a relation word's operand there, where the application declares nothing (`WordState::declaring`,
the applications whose body made a declaration, read in `judge_arguments`).  A declaration built on such a datum is the same datum in every copy,
unturned, and stays E021 unless it is invariant already (the centre); so does a datum read by the
ring's own body outside any instance, an entity argument and an outside reference.
`tests/bindings.rs` is the gate (`a_ring_of_instances_is_built_once_and_each_copy_stands_turned`,
`reaching_outside_the_ring_is_still_refused`).

**A closed instance has a binding** ([0.177], #566): `flatten::Walk::bind_closed`, once a pass's
aliases are absolute, gives each drawn instance of a definition (no set family) whose formals are
numbers, or groups carrying numbers alone (no alias under the formal), each given a constant
(`Aff::free` none), a `flatten::Bound`: a key of its component, the datum of its frame its call is
drawn in (`drawn_in`: `page` with no `in`, `frame` for the frame itself, a datum's path or a
field past one, `origin.plane`; any other plane leaves it open) and its numbers by value, and
the frame it stands in (`Lookup::stood_in`, `datum`'s), read at the body's own scope as the walk
entered it (`Walk::bodies`) — so a body of nothing but calls, which emits no statement of its own,
is bound and its `mirrored` read like any other (#1056).  A body a pass did not walk (the datums'
pass) keeps what the pass that walked it said.  `program::bound::stamp`, last in `finish`, stamps
each solid with the innermost closed instance its name is under — the key, its path in the body
and which of the solids so named it is, the frame's index, and the turn of the one ring copy past
the first it is in (`rings::copy_of`; two such, and it stays its own) — as `model::Binding`; what the core does with
it is solids.md's.  No row, column or solved position changes.

**A mirrored placement** ([0.178], #578): `left := Cover(…) mirrored(front)` — a trailer on an
instance's call (`syntax::Mirrored`, beside `in` and `class`, read on the call's own line, printed
back last), naming one of the body's own datum planes by its word, `front`, `top` or `side`
(anything else a parse error); `Mirrored::axis` is the frame's axis square to it (`y`, `z`, `x`).
It is the instance's binding reflected in that plane of the frame it stands in, every frame
staying right-handed.  **The body is solved as its preimage**: the flattener walks it once, as it
walks any closed instance, so its rows, its freedoms and its diagnosis are those of the same
instance unmirrored, and its names are its own (`left.a`).  **What it publishes is its image**
(`program::mirrors`, after the rings' turns): each point, line, circle, arc and spline its body
made has an image (`model::Mirror`, derived — a point drawn in one of the frame's datum planes the
same two numbers in that plane's image, one in the frame itself its three with the mirrored one
negated, one in space in the world likewise; a radius its own; a datum's image a plane over the
frame's axes with the mirrored one reversed, `Sketch::image_plane`/`image_axis`, standing where
the frame does — linear with weights ±1 wherever the frame stands), and a point of the frame's
datums the body draws over (`std.origin`) is imaged as the point at its numbers in its plane's
image — a datum image (`Mirror::datum`), not derived and not unique to its datum, read only by
the body's own dimensions.  A reference from outside the instance to something its body made is
read as the image (`flatten::resolve`'s `fix`: any prefix of the statement's scope under the instance is inside, so
a relation word applied in the body reads the preimage), under `keys::image` — `{key}#image`,
bound by the elaborator to every key of the preimage — but a solid, which is published reflected
and keeps its name; and `b.std.D` from outside names the image's datums (`Lookup::instance_datum`,
`keys::image_datum`, `{b.}#std.D`), so a mate reads the mirrored part and `b.std.x × b.std.y =
−b.std.z`.  The image goes by its preimage's name (`SourceMap::image_of`, read in `called`), its
site and its statement's (`also_made`); the preimage is not drawn (`Sketch::drawn`, through
`unseen_of_mirrors`, the image datums neither), and a dimension of the body is drawn on the image
(`Sketch::drawn_constraint` over `Sketch::images`, in `callout::layout_selected` and `frame`
and in `Views::constraint_view`, so it is laid out in the image's view).  Each solid the instance
makes is stamped with its binding and the axis (`model::Binding::mirror`, `bound::stamp`: the
outermost mirrored instance a solid is under, else the innermost closed one).  **E112** refuses
what a reflection cannot be made of: a mirrored call that is not closed (`bind_closed`: at the
first argument that is no number, an entity it would no longer touch reflected, else at the
trailer), one in a `ring` or in another mirrored body (`walk_instance`), and a body declaring a
frame, a curve or a motion, or drawing a point where its image is no linear function of its numbers
(`mirrors::images`).  **What a body declares in space** ([0.238]) is reflected where the instance
stands in the world (`Bound::frame` none; `mirrors::World`): a plane and an axis at rest as their
origins and directions with one number of each negated (`model::turns::reflected_plane`,
`reflected_axis`), a curve traced over points in space as the curve over their images; in a frame of
its own, whose numbers they are not, a plane or an axis is refused.  **What it made is stamped
before a body's faces are read** (`bound::stamp`, in `solids_and_surfaces` and again last in
`finish`), and a memo of a solid reading a mirrored operand says so (`reads_from`): a round's
reading of the body and the body itself take the same image.  Every document that does not say
`mirrored` elaborates to the same solve.  `tests/mirrored.rs` is the gate
(`an_images_planar_entities_hold_its_preimages_numbers`, `a_relation_outside_reads_the_image`,
`a_mirrored_instance_placed_by_mates_is_held_wholly`, `what_a_reflection_cannot_be_made_of_is_refused`,
`a_document_that_says_mirrored_prints_it_back`,
`a_mirrored_bodys_dimension_is_laid_out_in_its_images_view`,
`a_body_of_nothing_but_calls_is_mirrored_wholly`,
`a_mirrored_component_may_declare_a_plane_of_its_own`,
`a_round_meets_a_mirrored_solid_where_its_image_is`).

**A named thing mirrored** ([0.238], [0.310]): `b := a mirrored(front)`, a point, a line, an arc, a
circle, a spline, a sheet, a solid or an instance (`Decl::carried` with the word
`syntax::MIRRORED`), is set aside as the walk meets it and written out once every name is known
(`flatten::reflected`): the declaration of its kind over its points' images, a sheet's over its
rails' points', each image a point of the document given its representative's numbers by
`program::mirrors::reflected` (`Mirror::beside`: what it is the image of is drawn too), so it adds
no unknown and no row.  A point's image is made once, and a point a `fix` holds at nothing across
the mirror is its own.  A point in a frame's own coordinates has the same numbers in the frame's
image, the third negated (its `u × v` runs the other way from its normal's image).  A circle's image
is given its radius, and an arc's its radius and its sense: where the image is drawn in the plane
itself, its axes kept, it runs the other way round (`mirrors::reflected`'s set, read by
`entities::arcs_in_space`).  **A solid's** is a solid of its own (`Sweep::Mirrored`,
`model::SolidDef::Mirrored`), evaluated from its source (solids.md). **An instance's image is the
image of what it drew** (`Walk::reflect_instance`, #1056): each declaration under the instance's
prefix, and each name under it that reaches one (a formal, a group's member, a chain's end), under
the image's prefix, a repeated block's copies by their index. It is no instance, so it has no
arguments to be parted from, no binding and no witness, and is refused of nothing that a mirrored
call is refused for being given; what has no image by name (a face, a plane, a value) is left out,
and a reference to it is E101; one that draws a curve with a rule of its own, a surface or an
envelope is refused whole, a figure less one of its curves being another figure.  It is written once everything under the prefix is (`sheets::waits`),
an image of an image after the image, and one of a member of an image after that.  An image of a
reading at an instant waits for the reading to be settled, and a reading of an image not made yet is
settled as what the image is of (`Walk::imaged_by`).  What an image
within is drawn as is what its source is (`mirrors::roles`): scaffolding is scaffolding, and a
feature's image is construction, no object.  The name in E112 of a mirrored call not closed is this
form's (`flatten::bound`).  E112 for any other kind, for an instance that is or holds a mirrored
placement, in a plane's block, and in a body whose datums are not the world's. Gates:
`mirrored::a_point_and_a_line_are_mirrored_by_name`, `mirrored::an_instance_is_mirrored_by_name`,
`mirrored::an_arc_mirrored_by_name_runs_over_its_reflection`,
`mirrored::a_solid_is_mirrored_by_name`,
`mirrored::an_image_is_of_a_reading_and_a_reading_of_an_image`, `mirrored::what_stands_in_a_frame_is_mirrored_by_name`,
`mirrored::a_mirrored_call_given_a_point_names_the_form_that_works`,
`mirrored::an_image_takes_no_freedom_and_adds_none`,
`mirrored::what_is_not_mirrored_by_name_is_refused`,
`sheets_over_curves::a_mirrored_sheet_shares_the_points_held_on_the_mirror`.

**`claim { … }`, a claim with witnesses of its own (§9.7, [0.151], #460):** hoisted as an `in` body
is (`parser::statements::witnessed`), the block minting a statement id of its own; `stamp_witness`
marks each declaration in it (through a `when`) with the block's id as `GeometryRoles::witness` and
each relation `claim` with it as `Relation::witness`, and refuses anything else (an instance, a set,
another block: a syntax error).  A defined word applied there stamps what its body makes a witness
and every row it states the block's — the `coincident` placing a point it declares included
(`flatten::apply`).  `ir::Relation::witness` reaches `Constraint::witness`, and the role
`Sketch::roles`, as the block's index per copy (`Elab::witness_block`, keyed by id and path: a
word's witness past its applications), and `program::witnessed::hold` holds every number a witness
owns (`fixed`): no row of the drawing reads one, so the drawing's solve, counts and diagnosis are
those of the document with the block deleted.  A statement outside the block reading a witness — a
row, a plain claim, another block's relation — is E040 there; an entity's own intrinsic rows are the
witness's.  The role prints as no modifier (`Annotations::write`) but is a style selector,
`.witness`; the flag travels through `graft`, JSON (`"witness"` on the role and the row, written
only when set) and `to_program`, whose printer writes each block back as `claim { … }` after the
body, grouped by that index (`print::claim_blocks`), and refuses a block's statement printed alone
(`write_stmt_to`).  What the diagnosis does with one is solver.md's; `tests/claim_witness.rs` is the
gate.

**`every`, the one "for all"** (#1924, [0.411]): `every t: BODY` and `every t in (a, b): BODY` hold
all along something that runs, `every q in path: BODY` of every point of a set or a curve, and
`claim` before any of them judges it and drives nothing.
- **What it runs over is read off the head, by its marks alone**: a bare name, or one `in` an
  interval written `(…)`, is a thing in scope that runs (a declared parameter, an unknown, a frame's
  roll), and a name `in` a reference is a new one, the set's point or face.  `syntax/words.rs`'s
  `runs_at` is the one test, asked by the notation, the parser, the colouring and the signs.
- **The body is one statement, or a `{ … }` of them.**  Over what runs, the parser reads it
  (`P::every`) as `syntax::ClaimOver`, whose rules are [parameters.md](parameters.md)'s where it
  drives and [solids.md](solids.md)'s where it is claimed; over a curve or a solid a block is as many
  quantifiers as it has statements ([sets.md](sets.md)).  The printer writes a stated or claimed
  bound over a stretch as `every t in (a, b): …`.
- **The frame a claim's solids are seen from is not the quantifier's to say**: it is where each solid
  is placed, `at(seen_from: g)`, and the claim runs the roll as that solid reads it
  (`solids::claims::rolled`).  `seen_from` after the name is E001, saying so.
- **`over` opens no statement**: `over t { … }` and `claim over t { … }`, the spellings through 0.410,
  are E001 naming `every` (`P::over_retired`), and their block is skipped.  `over` after what runs
  (`param t: Angle over (a, b)`, `trace(m over t)`, an envelope's) is another word's, and a thing named
  `over` is one still.
`tests/every_quantifier.rs` is the gate.

**`when COND { … }`, a block made or not (§12.9, 0.72, #210):** `BlockKind::When`, the condition
in `Block::count` (`head` its span). The flattener decides it over the scope's `vals`
(`flatten::values::condition`: E101 a name nothing gives a number, E040 one that is or reads an
unknown, E103 two dimensions, E107 a measurement) and walks the body once in the enclosing scope
with its own copy of `vals` — no `PathStep`, no prefix, so names are the scope's (`q`, `t.tip`).
`expr::Cond` (`Cmp` `<`…`!=`, `and`/`or`/`not`) is made only by `expr::parse_condition_in` and
read by `expr::decide`; no `Ast` holds one, and its sides agree as `+`'s (`> 0mm`, never `> 0`).
The parser refuses `as` and a trailing joint; the measured-bound sniff skips a statement an
opener word starts.  **The condition runs on past a line's end** ([0.219], #952) inside a
parenthesis, as anything does, and where its line ends in `and`, `or` or `not` or the next opens
with `and` or `or` — the lexer's rule (`syntax::lexer::lex`, no `Tok::Nl` there, so the parser, the
notation's lowering and the colouring read one line).  So `and`, `or` and `not` are no name
(`syntax::words::JOINERS`, out of `is_name` and in `reserved_word`): a line defining one stands on
its own and is refused saying why (`P::statement`); `count` is its text read as one line, every run of
white space one space, so what `flatten::values` parses and quotes is the one line it is. `commit_seeds` writes into a root `when`'s body. The hypoid's tip relief is
one (`hypoid.sv`). `tests/when.rs` is the gate.

**`scenario NAME { … }`, a load case (§9.11 [0.164], #510 P4):** a block like `when` — no prefix,
the enclosing body's names — at the top of a document alone, whose body is lines (supports, loads,
requirements) and no statements; it adds nothing to the drawing.  Its rules are
[analysis.md](analysis.md)'s.

**`when` is the one conditional of statements (0.91, #267)**; a number chosen is `if(c, a, b)`
([0.191], [numbers.md](numbers.md)). Two names that are not numbers compare by
**identity**: `a == b`/`a != b` (`Cond::Cmp` over two `Ast::Var`, a side not in `vals`) holds as
`Walk::stands_for` resolves them — the absolute name through every alias, so a formal is what
its call gave. The walk answers through
`values::Names` (`expand::Asked`), reading only the aliases a condition names (`resolve::Lazy`,
as the whole table would resolve them, and held to it under debug assertions on a small walk). A number
against something drawn is E103, something drawn compared as a number E103, a name standing for
nothing E101. A switch is `when flag == 1`, never `repeat flag` — the count of zero or one named its
copies (`sm[0]`), a `when` keeps the name (`sm`).

**A copy's name ([0.322]).** `vocab::public_path` is the one spelling of a key as a reader writes it:
an index of each block the name is made in, the outermost first (`#10.0.#9.1.hole` is `hole[0][1]`),
and `resolve::copy_of` the one reading of it, matching the whole run of a key's copies against the
whole run of indices, so a name with too few or too many is no copy and `vocab::misindexed` says the
full names (E101; a reference, a face path, `--solid` and `--where` alike). What stands before the
indices is a container, resolved by itself, so `row[1].hole[2]` reads as it is published. A `when`
makes no key. **A word's application is spelled apart from a copy** (`keys::application`, `#17.u0.`
where a copy is `#17.0.`): its number is no index a document wrote, and gives none to what a block's
copy holds. Gates: `copies::a_copy_in_a_copy_is_named_by_an_index_of_each_block`,
`copies::an_index_short_of_a_nested_copy_is_refused_with_the_full_names`,
`face_names::a_grid_of_holes_is_36_names`.

**No name a reader is told holds a `#`.** What a report, a diagnosis, a refusal, a constraint list
and the page call a thing is `vocab::said_path` of its key (`SourceMap::said` of an entity), and a
sentence quoting a key goes through `vocab::public_words` (`io::describe_with` does). A named use's
label is the name the document gave it (`port_rim#17.0.taken` is `port_rim.taken`; `written_path`
keeps the statement, for the route of a face alone); a section's number is said as its section
writes it (`#f0.s` is `s`). A part the language made for itself (`rail.#srun`) has no name: the
report leaves it out, and a sentence says its kind and index (`L4`). A face no path reaches is a
face of its body, and several are counted (`vocab::face_said`, `faces_quoted`). Where two blocks of one scope make one name, the report
and the page number it (`a[0].x (2)`, `vocab::told_apart`). `--solid`
picks by the same number and by no key (`Sketch::solid_called`). Gate:
`every_example::every_example_and_library_module_elaborates` holds every example and library module
to it; `copies::a_report_of_a_copy_holds_no_key`,
`copies::solids_of_one_name_are_picked_by_their_number`,
`rim_rounds::faces_meet_in_the_layer_of_the_round_that_asks`.

**A `when` asks nothing of faces ([0.316], #993).** `a meets b`, `a parallel l`, `a perpendicular l`
and `in` ask only of faces, and `a == b` does where either name is a face's or a set of them's
(`Walk::asks_faces`, over `Cond::compared`): each is a **set of faces'** to ask (*A set of faces*,
below), and a `when` that does is **E100** at its condition, once, naming the set to write. So one
place decides what is read of faces, keeps it, and reads it again where the drawing solves, and a
block over faces runs over those it wants: `beside := { b | b in B.faces; b != a; a meets b }`,
`repeat b in beside` (`std.rounds`' `round` and `chamfer`). `repeat b in B if …` is a syntax error
naming that. The tests themselves are the next three paragraphs'; `c in B` is `Walk::faces_named`'s
list of `B`, its left a face (E103 where it is none, a point being asked of one face), and a path
past a face (`a.side`) is E103 on either side of any of them (`values::decide`). Gate:
`when::a_when_that_asks_of_faces_is_retired`, `when::a_path_past_a_face_is_refused`.

**A face by two names (#1930).** What is asked of a name is asked of the face it names, so two names
of one face, two members' faces flush with one another ([sets.md](sets.md)), come out alike. `a ==
b` holds of them (`faces::Flush::one`: the same patches of the boundary, and no others), and `c in
B` of a name whose whole face is among `B`'s (`Flush::among`), a path's, a set's or an `every`'s.
Where two faces are flush over a part, each name is its own face: neither `==` nor `in` holds, and
they meet. A symmetric family given one face by two names is one instance (`Walk::face_once`,
`flatten/same.rs`), so `round(r) body` rounds an edge of both once, and what runs over faces, a set,
a block or a word's `A`, has such a face once, by the first of its names (`listing`). A name and a
round's cap lying on its face stay two things. Read where the faces are, in the layer the condition
stands in, and again where the drawing solves (`flatten::FlushRead`): flush in one place and not in
the other, the faces are read again at the solve, and E080 says so where that does not settle it. A
claim over faces is judged by itself there, of each face once (`EveryRead::each`), and leaves
nothing to be read again: no solid is built for it where none is asked for. Gate:
`flush_members::a_condition_over_a_face_of_two`,
`flush_members::an_edge_of_two_names_is_rounded_once`,
`flush_members::sides_flush_only_where_the_drawing_solves`.

**An edge both of whose faces are both members' is each member's own** (`BodyFaces::creases`): two
members overlapping and flush on two sides of the overlap do not meet along the edge those make, and
`foot round(r) plate` rounds the crease alone (`rounds/bracket.sv`), as in either order it did. That
is of a face going on past the overlap as its own member's; faces wholly one are one face, so where
two members are flush all over, `plate.faces` are `block.faces` and a round between them is a round
of each edge. Gate: `flush_members::an_edge_both_sides_of_which_are_both_s_is_each_ones_own`,
`flush_members::members_flush_all_over_are_one`,
`round_lowering::a_round_a_slot_cuts_ends_on_the_slots_sides`.

**Faces that meet ([0.187], #625).** `a meets b` (`Cond::Meets`, made by `parse_condition_in`
only, refused by `expr::decide`) holds where two faces of one solid share an edge or a corner of
its stratum. The elaborator reads it as it names a solid's faces (`solids_and_surfaces`), where the
drawing is seeded: `solid::faces::Meets::read` over `faces::cached`, each listed `FacePath` matched
to its patches by route and face, beside the paths in `flatten::Listed` and read again only when
the paths change. `expand::Asked::meets` answers it; a face a round made that the stratum has
not is taken to meet every other, and so, **by a word of the library**, is each of a body a sweep
cuts that nothing has built (no `Meets`, `solid::faces::Unread::Swept`).  **A condition the document writes on the faces
of such a body asks for it built** (#1974).  Its faces are named, and compared by name, without it:
only two faces of different members, which alone can lie flush, need it.  Any other condition —
`meets`, a measurement, a kind, `p in a` — leaves its set waiting (`Asked::waits`,
`FaceState::asked`), `Layered::named` builds the body where the drawing solves, and the set is read
again on what was built, as on any body.  One build answers every set, claim and file
(`brep::export::made`), held to the 10 µm a file is ([generating.md](generating.md)).  A body that does
not build is refused once, E103 at the condition, which it names, with the kernel's reason.  A face the
build has under no name of its own (#1979) is refused so too, once it is so where the drawing solves
(`Asked::nameless`): a tool that does not roll yet at the seeds cuts one surface there.  And a set read at
a point of faces that wait, or were refused (`some q in ends`), says nothing of having none
(`Walk::sets.refused`).  Gate:
`swept_conditions::a_set_reads_each_condition`,
`swept_conditions::a_chamfer_takes_a_set_chosen_by_a_condition`,
`swept_conditions::a_body_is_built_once_and_only_where_it_is_asked_of`,
`swept_conditions::a_condition_no_stage_can_read_is_refused_once`.  **A body
the seeds do not build is read where the drawing solves** (#994): `Layered::read` says why a
boundary is not read (`Unread`), and of one that does not build where the drawing stands
(`Unread::Unbuilt`, the stratum's refusal) `meets` answers that no two faces meet — taken to
meet, every two and three of its faces made a copy of a round over the whole body, and a plate
with three slots whose 0.05 straights the seeds put past their ends ran to `MAX_FLAT`.  The
statement is an `flatten::Unbuilt` (`SourceMap::unbuilt`) and its span is in `unread`, so
`at_solve` reads the drawing again where it solves, as for a face held along a direction (#948);
where the body is not built there either, `refused::solids` says the statement not built, built
on that body (N080, its cause the body's root, a face's edge of no length said at the face), and
where the body is built at last but its faces were not read again (the drawing does not solve,
or is refused besides) E080 at the statement says so with the seeds' reason
(`tests/short_straights.rs`: the slot's floor rounds and rim chamfer each the closed form at
straights of 0.5, 0.05 and 0.01 seeded short, a round over the whole plate making the copies
seeded short it makes seeded where it stands, a straight of none and one of 1e-8 refused at the
face; `refused_once.rs`).  **Faces of two solids are refused**
([0.223], #961): an edge is two faces of one body meeting, so `meets` answers them with no truth,
the block is made for neither, and the pair is an `flatten::Across` at the document's statement
(`FaceState::at`), once per statement (`Expansion::across`), said by the elaborator once the
solids are built (`program::solids::across`, E103): `` `wall.far` and `plate.near` are faces of
two solids, and `wall` and `plate` are not one body ``, then the body both are faces of and their
names through it where one is made of both (`solid::faces::one_body_of`: the least body whose
operands hold both faces' primitives, each name checked against its `face_paths`), else that a
`union` makes them one.  `std.rounds`' words ask `a meets b`, so the faces are said as written.
`tests/one_body.rs` is the gate (the issue's document with `--solid` naming each solid, two
solids of six faces each — the number in range — the walls unioned into a part, the spelling the
refusal gives building the round, the round and the chamfer over whole solids said once). A pair read apart that alone
left a block out (the condition asked again with every pair meeting) is an `flatten::Apart` at the
document's statement (`FaceState::at`, carried in `Pending::at`), kept in `SourceMap::apart`.
**Then it is read where the drawing solves ([0.202], #761):** once a pass elaborates with an
`Apart`, `program::at_solve::at_solve` solves a copy of its sketch, and where the solve settles and
`apart` finds a pair meeting there, it returns each keyed entity's solved numbers (`Stood`, the
form `crossed` is kept in too), and `elaborate` names every solid's faces again — once (its
`pose`): `solids_and_surfaces` stands the sketch there by key (`program::stand`, the writer
`holds` uses for `crossed`) while it reads each `Meets`, and puts the seeds back. A document with
no `Apart` is solved by its caller alone.  So too a solid whose faces a set held against a
direction but whose boundary the seeds do not build (an arc's ends seeded off its circle by
thousandths, #948): its E103 is said only where it is not built where the drawing solves either
(`Expansion::unread`, `SourceMap::unread`, read again by `at_solve` where E103s are all the pass
refused; `faces_along::a_body_the_seeds_do_not_build_is_read_where_the_drawing_solves`).
`program::at_solve::read_again` reads it again in `solid_diagnostics` where the drawing is solved: a pair
that meets there is E080, once per statement and solid.
**Only the faces meeting one are asked (#994).**  A set of faces one of whose conditions, or of
those it joins by `and`, is `v meets y` — `v` its own name for the face, `y` a face of the same
solid (a round's `b` against `a`, a corner's `c` against `a`) — holds none `meets` reads apart from
`y`, whatever else it asks; so it asks its conditions only of the faces meeting `y`
(`Walk::apart_from`, read off `Meets`), and of its first face whatever it meets, so a condition that
cannot be decided is said as it was.  The pairs it leaves are kept as one record of the set
(`flatten::Pruned`: `y`, the faces it is of, and the place and layer of each read apart), and
every reader takes the `Apart`s and these as one list of the pairs read apart
(`flatten::read_apart`, `SourceMap::read_apart`): read where the drawing solves
(`at_solve::read_again`) and by W120 (`at_solve::unmade`, its statement's own alone,
`Selected::pruned`) — every one as if its
other conditions held, so a face newly meeting `y` there elaborates at that pose, though another
condition would have left it out too.  Not where `y` is
no face, is of another solid (refused where it is asked) or of a boundary that cannot say: every
face is asked.  A face is looked up by its name (`FaceState::index`; `c in B` by `Names::
among`), not through every face listed.  So a body's round walks its edges and corners, not
every pair and three of its faces: `tests/blanket.rs`.  The first `meets` alone prunes; a corner's
second is asked of each face the first leaves, an `Apart` only where it alone left the face out.
`std.rounds`' `round` and `chamfer` pair
only faces that meet and round only threes that meet pairwise; `tests/meets.rs` is the gate (the
block's 24 pairs and 48 corners, #625's four turned spokes against two crossed bars; #761's pin
seeded off its plate and one left to `radius(3mm)`, and a post placed by `seats`, each the solid of
the same part seeded where it stands).

**A face along a direction ([0.204], #763).** `f parallel l` and `f perpendicular l`
(`Cond::Along`, `expr::Along`, made by `parse_condition_in` only, refused by `expr::decide`) hold
where face `f` runs along direction `l` at every point, or is a plane square to it — the relation
words' meaning for a plane and an axis, asked. Each patch is read by its surface's kind, exactly
(`solid::faces::Lays`, beside `Meets` in `flatten::Listed`, both read off one `ListedFaces`, the
stratum and each listed face's patches): a plane by its normal, a cylinder, an extrusion and a
revolved line along the axis by that line, a cone, a sphere, a torus and a revolved circle along
nothing, a fitted surface, a blend, a family's wall and an affine image unread (E103, naming the
kind, as for a round's face the stratum has not, a body cut by a sweep, a name that is no face and
a direction not drawn). **Faces are named where the drawing solves, from the start**: the pass that
first meets a block over a solid's faces, or a direction asked of one, reads none and says so
(`SourceMap::unfaced`); its drawing is solved (`at_solve::stands`) and the next pass names the faces
there, so a body built to name its faces is the drawing's own and not one more at the seeds — at the
seeds still where that pass refused anything or the solve does not settle. The direction is read off the drawing where the faces are named, only
once a walk has asked for it (`Expansion::directions_wanted`, read by `program::at_solve::direction`
— an axis or a line by `analysis::direction`, a frame's `u`, `v` and `normal` or `n` off its basis
— and carried in `Again::Faces` with the faces, one `flatten::Named`, a pass more), so `std.z` in a
body standing in a frame is the frame's normal, and a document asking none reads none. A set's
conditions are decided as a truth over what they read of faces (`values::decided_all`, the one walk
of their `and`, `or` and `not`; `flatten::Truth`, each `meets` and `parallel` a `Truth::Read` with its answer, every
other condition decided), and one that read a face along a direction is kept with that truth and
its reads (`flatten::SetRead`, `FaceRead`: a pair of faces met or not, a face along a direction,
or an answer no pose changes; `SourceMap::along`). `program::at_solve::read_again` decides it again
with every read as the drawing is solved — so `not (g meets f) and f parallel std.z` turns
with either — and where it comes out the other way, `at_solve` gives the pose, and the document is
elaborated once more there, the faces and the directions asked of read at it (`Named::clear`
keeps the directions' names, so they are read with the faces); where it still does, in
`solid_diagnostics`, each read that turned is E080, once per statement and solid — a read that
turned without changing the block says nothing. A plane is settled before the faces are named, so a
deck seeded leaning and held flat reads as flat. It is what picks the edges a round takes by their
direction, written in Solvent (no option of the word): two faces both along `l` meet in lines along
it.
`tests/faces_along.rs` is the gate (`rounds/hub.sv`'s two fills to the closed form, the arc alone
by `perpendicular`, a component's `std.z` its frame's, a line drawn as the direction, the refusals,
a line seeded leaning read where it solves, a turned face that changes no block said nothing of,
and a pin seeded off its plate whose `not (g meets f) and f parallel std.z` turns where it solves).

**A point on a face ([0.291], #993).** `p in a`, `p` a drawn point and `a` a face a block runs
over, holds where `p` is on `a`: the notation of sets, asked, and the way a face with no name to
write — one of a body a file gives — is chosen.  It is `Cond::In`, told from a face among named
ones by what its left names (`values::decide`, `Names::through`: a face there is still asked among
the others), and it is read as a direction is: the point's place drawn where the faces are named
(`flatten::Drawn::Point`, in `Directions`), the face in the layer the block's use stands in
(`Layered::faces`), a `Truth::Read` (`FaceRead::Through`), decided again where the drawing solves,
and E080 where it still turns.  On is within `ON_FACE`, 1e-5, of the body's size of the face, edges
its own (`ListedFaces::through`): the figures a report prints a place to, so a point copied off
`--where` is on its face; a point on an edge is on both its faces, and a statement that means one
says so with another condition.  **A selection of nothing is said**: a point on none of the faces a
statement asked it of, where the drawing is solved, is **W122** there, with how far the nearest is
(`at_solve::off_every_face`) — never where a block was made by it (`p not in a`), nor where a face
is not read.  What is no point is E103.  Gate: `tests/faces_chosen.rs`.  **A path past a face names
none (#993)**: `a.side`, or any step past a whole face's name, on either side of an `in` is E103
naming the face (`values::decide`, `Names::past`), never a face among none, which made `in` false
and `not in` true in silence.  Gate: `tests/when.rs`, `a_path_past_a_face_is_refused`.  **And a
path that names no face is said, W116 (#993)**, in `names_no_face`'s words: by `in` and `every` in a
condition (`Names::no_face`, `Asked::over`), whose answer it would only ever leave false or true;
and in a drawn set of points (`{ p | p in part.edges }`), whether it is used or not, where the walk
hands the elaborator each path its sets read (`Expansion::set_paths`) and `elaborate::past_no_face`
looks among the solid's faces, so nothing is named for it nor any pass made.  A region solid's body
reading one is refused where it is built, as before.  Gate:
`faces_claimed::in_a_path_that_names_no_face_is_said`.  **A condition's names are references, index
and all**: `part.pin[i + 1].k` is one name of a face condition (`tokenize`'s `faces`;
`Ref::indexed`), resolved as any reference's index is; a number's text still takes none, and a set's
faces have no index by design, so `tops[1]` is E101.  Gate:
`faces_claimed::a_condition_names_a_copy_by_its_index`.

**Of every face of a set ([0.319], #993).** `every b in S.faces: COND` is a condition of a set of
faces (`Cond::Every`, read by `parse_face_condition_in` alone, `every` a word only before a name).
**It is one read, whatever it runs over** (`FaceRead::Every`, `flatten/every.rs`): what each name of
`COND` stands for is found once for the face the set asks of, and `EveryRead::decide` goes over `S`
to the first face that breaks it, the one rule at the seed and where the drawing solves.  So a set
keeps a record a face and never a pair, `S`'s faces once for them all (`Expansion::every`), and its
time is a pass over `S` a face: 406 faces against 406 is half a second, since a face's area and
radius are read off the body once each (`BodyFaces`): a radius read afresh made it 95 s.  It is
asked of one face of `S` first as any condition is (`values::every`, `decide`), which is where a
mistake in it is said, over an empty `S` of the set's own face.  **It runs over what the body has**
(`Reading::there`): a face a Boolean ate is listed by `part.faces` and passed over.  Where a solid
it reads is not built it comes to what its faces are taken to be, one by one, as a pair is
(`FaceRead::Fixed`).  `S` waits as a set's own faces do: on a set not made (E003 where it is the set
itself), on a solid whose faces are not named (`Heard::unnamed`).  `.faces` is one spelling, the
set's own first statement's: `S` alone is points wherever a name is bound over it (E103), and a set
of points stating `parallel` or `perpendicular` of its own point is E040 at the set
(`program::lying_points`, `SetLit::lies`): a set's body is otherwise read only where the set is
used.  What a statement selects (W120) reads no pair of it.  Gate: `tests/faces_every.rs`.

**A set of points run over as faces is said where it is defined** (#1892, `Walk::no_faces`): `side
:= { a | a in part.block.r }` holds the points of a face, and is right where a point is put in it or
a distance measured from it, so its definition alone is never refused.  Where a block or a word runs
over it, or a set of faces is of it, it is E103 at the definition, once however many read it, saying
to write `.faces`.  **Anything else a word is given that has no faces nor edges** — a set of points of
no face, a point — is said at its use, what the use wrote (`apply::given_a_word`), never at the word's
own line.  **So is a chain, or a face drawn, given to a word that asks of faces** (#1908, `loop
round(r) B`): a word may run over edges, so it is refused by what its block asks of each, a set of
faces' condition that takes the block's own name for a face (`Walk::edges_asked`, before a copy is
made), and an operand a condition reads itself the same way (`Walk::no_faces_asked`).  A set of the
points of a face asked of so in a condition of the document's (`b meets side`) is E103 at the set the
condition stands in, saying to write `.faces` and how the faces in it are then asked, `every`
(`PointsOf::asked`): a condition's `meets` is of one face and never of a set.  **So is one a face is
compared with** (#1917, `b != side`), which held of every face: the face is asked whether it is in the
set of faces, `b not in side`.  **A list or a group is no set of faces either**: given to a word that
asks of faces or takes its body (`A.body`, `Walk::no_body`), it is E103 at the use and never at the
word's line, and one that holds a solid is told so.  Gate: `tests/names.rs`.

**A name in a condition is a name of something** (#1908, `Walk::misnamed`): `a != b` compares what two
names stand for, and holds of what is nothing, so each name a condition reads is resolved before a
face is asked.  A path past a set of faces is E101 as anywhere (#1890), and so is one past an
instance, a group, a chain or anything drawn that has no such part (`Walk::no_part`) — said at the
set, the claim or the `when`; a number so (`area(a) > g.nosuch`, #1917) is told what numbers there are
(`values::no_member`), and never that it is drawn; one past a solid is kept for the elaborator
(`Walk::compared_past`, `Expansion::set_paths`), W116 as a set's is, and leaves the set made.  Where
the set is of no face, no condition is asked, and a name nothing gives is found there too.  Gate:
`names::a_condition_comparing_with_nothing_is_said`.

**What a face measures ([0.318], #993).** `radius(a)` and `area(a)` in a set of faces' condition,
compared as numbers are.  `area` is read only there (`expr::OF_FACES`, `parse_face_condition_in`):
elsewhere the name is `std.measures`' word or a function's.  A comparison that measures faces is one
read (`FaceRead::Measured`), kept as the comparison itself, the document's numbers written in it
(`Cond::map_vars`), and the faces it names each in its layer, so it is asked again whole where the
drawing solves; `MeasuredRead::decide` is the one rule at both, two numbers one by `Cmp::stands`.  A
face answers by `ListedFaces::measures`: its radius where every patch's surface is a cylinder or a
sphere of one radius however made (`BodyFaces::patch_radius`), its area by the kernel's quadrature
off its loops, read once a patch (`patch_area`).  **A face with no radius, or none of it left, makes
the comparison false, whichever it is**, `!=` with the rest, its dimensions checked all the same; so
`not (…)` of it holds.  One comparison is one truth: no third value is kept.  Gate:
`tests/faces_measured.rs`.

**A set of faces ([0.316], #993).** `top := { a | a in part.faces; a perpendicular std.z }` is a
statement of its own (`StmtKind::Faces`, `syntax::FaceSet`), told from a set of points by its first
statement alone (`words::faces_at`, asked by the parser, the notation and every lookahead), its other
statements kept as conditions' text, as a `when`'s is, so the notation lowers none of them.
**It alone asks of faces** (`flatten/queries.rs`): `Walk::ask_faces`
decides its conditions of one face and `Walk::hear` keeps what they read, so a
member is read in its layer, read apart, read again where the drawing solves and said where it still
turns (E080, naming the set, `SetRead::set`).  The bound name is an override in
`Asked` (`expand::Bound`), no alias a face, and `a meets b` in a condition prunes
(`apart_from`, above): a set is made in the faces its solid lists, never their square.  **It is made as
soon as it can be, and once**: where the walk meets it, or with the pending blocks
(`settle_queries`, before each is expanded), so one may be of a set written after it; a try that
does not make it keeps nothing.  Its solid's faces not named, it waits (`Waiting`) and is *unmade*:
what reads it is unmade with it that pass and nothing said (`unmade_by_refusal`) — but for a solid's
term over its own faces, made without it, whose faces those are (`Read::only_of`).  What still waits
when no more is to be named is of a solid made with it, **E003** (`elaborate::made_with`); sets of
one another are E003 (`last_queries`); a region over the faces of a body made with it is E041
(`solid::faces::reads_itself`, a body's own readers exempt as `without` takes them out), which
overflowed the stack through 0.315.
**It is read as the faces in it, wherever a path is** (`queries::Read`, in `resolve::rewrite`): one
face as that face's own path, so nothing downstream tells the set from the path (the recognisers
included); several as `Seg::Faces`, and past the resolver `model::Named::Set`, a face each path
matches being named (`FacePath::named_by`).  A block, a condition and a set read one listing
(`Walk::listing`), and a member keeps its place in the solid's list.  `.faces` past a path is that
path (`past_faces`), unless a face the solid lists is so named.  `.side` is one surface's
(`ListedFaces::one_surface`, `BodyFaces::same_surface`): of several, E040, whichever way the side is
written.  **An empty set is said once, at the set** (W116, `holds_none`: the face breaking the fewest
conditions, and which), or left to W122 where a point is on none of the faces it asked; an operand
over none is E080.  **A path past a set names nothing** (#1890): `skin.r` is E101 (`Read::has_no`),
once at each place it is written, whatever reads it.  Given to a word, a formal, a group or a list
it is said there (`check_aliases`), and nothing read through the name says it again
(`Lookup::through_said`); a block, a set of its faces, or a condition or a claim over it says it
where it stands (`Walk::no_faces_past`, `Checks::missing`), and so of a member of the set's faces
(`skin.smooth`), which a relation reads and no block runs over.  It is never taken for a set not
made yet, which is said elsewhere: a block over one was, and a round on it was dropped in silence.
Gate: `names::a_path_past_a_set_of_faces_is_refused_where_it_is_written`.  **A set in a block is one
for each copy**, and empty in some is an answer: one
the document writes in its own statement is W116 where every copy leaves it empty
(`FaceState::empty`), a word's own never, its statement being judged as it stands (W120).  A set
made in a copy stands, for W120, for what it is chosen of (`Listing::within`), to the application that
made it alone: `round`'s `beside` is its `B`, and is so named, where a set the author picks in a copy
and gives to a round is that round's operand.  A round inside a block over faces is judged copy by
copy, its own two operands in each (`at_solve::unmade`, [rounds.md](rounds.md)), so one that makes its
edges in any copy is never W120.  Gate:
`tests/faces_queried.rs`, each case over one body drawn and given.

**The expansion's limit is said once (#625).** A walk past `MAX_FLAT` statements says one E103
at the root body's statement it was walking (`FaceState::at`), naming where in a module it had got
to, and stops every body (`Walk::overflowed`); the elaborator builds nothing of the expansion
(`Expansion::overflowed` clears `flat`), so no name the rest would have made is said missing.
Where that statement's blocks ran over a solid's faces, it says what they ran over (#994,
`Walk::tally`: the statement's first line, how many faces of which solid, how many pairs and
threes of them meet, or that its boundary does not say which, so every two are taken to) and to
run it over fewer at once (`blanket::an_expansion_past_its_limit_over_faces_says_what_it_ran_over`);
the same tally is said to whoever listens as the first such block is expanded
(`progress::Work::expand`).  **And it is refused before it is made** (#994,
`Walk::projection`): the tally counts the copies its sets will hold — each pair that meets
reached both ways and each three in its six orders, as `std.rounds`' words reach them, or every
two and three of a body a sweep cuts and nothing has built (`Unread::Swept`), whose faces are all
taken to meet — and
after each of the statement's blocks over faces is expanded, the statements its copies have made
so far, over the copies that held, are projected to that count; past twice `MAX_FLAT` the one
E103 is said at once, with the projection, how far it got and what to do, and nothing more is
walked (`blanket::an_expansion_projected_past_its_limit_is_refused_at_once`: refused a few
thousand statements in).  One projected nearer the limit is walked, and said as above if it
passes it — a projection off a few copies is no count, and twice the limit is the margin it is
given.

**`rate(x over s)` and `initially { … }` (§6.5 [0.119], §6.9 [0.116], #339 D2, D3):** both
reserved (`syntax::words::OPENERS`).  A rate is an **operand** of a relation (`P::operand`,
`rate_ahead`), recorded as `syntax::RateOf { op, over }` on the `Written` — the reference stays a
plain `Ref`, so every rewrite of operands carries it, two rates fit one relation and an option
fits a rate — and printed back as written (`write_written`); `Relation::reads_rate` (syntax and
`ir`) asks whether one is.  The formal is always named (a syntax error without `over`), and the
word must read a direction, `parser::relations::RATE_WORDS` (`parallel`, `perpendicular`,
`angle`, `distance`): any other is a syntax error.  A rate alone before an infix word
(`rate(p over s) distance(1, along: l)`) is a one-operand `Infix`; `rate(` never starts a
component call.  The flattener settles each rate's formal in `settle_relation`
(`Walk::rate_over`), through the numbers in force: given a number it is a drawn instance at its
home, where a rate is no row, and the relation is dropped; given a face family's running number,
or a nonzero multiple of it, it is that held name; where a component is expanded to be traced
(`sym`) a formal handed on as itself is the caller's (`Drag(…, u: u)`) and one given an
expression in it E103; a name in scope that is no formal, E040.  **A name nothing in scope is**,
outside a trace and a face family's station, is the slot of the contact holding the rate's point
(#365, [0.130]): `rate_over` returns the empty name and the rate is marked `RateOf::slot`, kept
with the name as written, and `constrain` settles it as a row like any other (`settle_rate`,
relations.md's "The rate of a contact") rather than `rate_row`'s.  It passes no plane
membership (`drawn_incidences`, `planes::incidences`).  In a trace the lowering takes it
(`program::curves`, `program::traced`, curves.md's "Rates along a running formal"); on the sheet
`program::relations::rate_row` keeps a face family's in `Sketch::rates` (one rate, of the first
operand, before `parallel` or `perpendicular`, else E040; E040 a rate of anything but an axis or
a point, or against anything but an axis, a line or a plane) and states no constraint (solids.md).
`initially { … }` is hoisted as an `in` body is (`parser::statements::initially`), each relation
in it, through a `when`, marked `Relation::initially` (anything else in it a syntax error); a
defined word's body takes the flag as it takes `claim` — but a claimed word's `coincident`
placing a point its body declares is stated, never claimed, and so is its `fix` holding what it
declares ([0.222], `std.measures`'s held axes), so a claim judges what it says of geometry it
still makes (#365, `flatten::apply`) — and it reaches `ir::Relation::initially`
and `Constraint::initially`: on the sheet a row of the drawn home, in a trace the home's alone.
`tests/rates.rs` (a face family's) and `tests/traced_rates.rs` (a traced body's) are the gates.
**Over two formals** (§6.5 [0.121], #339 D4) a rate may be along either, at most one along the
first (marched) in a relation — `rate(x over d) perpendicular rate(x over u)` is a rate row — and
a relation reading only rates along the second is algebraic at each step, lowered with the body's
other rows (`program::traced::Lowering::rate_relation`, `rated` keyed by point and formal);
curves.md's "The method of lines" says what it may read, and its "Cauchy data on a drawn curve"
(#376, [0.133]) what `initially` may read of a curve the body is written over.  A rate to the right of its word, `nl
perpendicular rate(p over u)`, is a relation, not a chain's link (`parser::chains::chain_starts`
looks past the word for `rate(`).
**A dimension that reads the body's own points** (§6.5 [0.132], #378) is written as any other:
the symbolic expansion keeps a dotted name in a trace as text (`note_dim_reads` sets nothing aside
there), and a body traced in space resolves `p.x` against the points it declares where it lowers
the dimension (`program::traced::Lowering::dimension`); curves.md's "A number the body places"
says what it becomes.  A trace in a plane compiles its dimensions over the formals and the geometry
alone, so there the name is still E103 ("not something this curve can read").
A number a call gives as a text over the curve's variables (`k: s / A^2`) is kept under the
formal's name inside the instance (`Walk::keep_call`): bound, never the unknown an unbound formal is,
and the same read as `c.k` by the caller's relations and definitions
(`traced_rates::a_number_over_the_running_formal_is_handed_on`).

**Every braced definition is a function of its arguments and of the frame its instance stands in**
(§8.2, [0.162], [0.176], #461, #562, [plan](../parts-plan.md)).  There is one definition form:
`Component::braced` (named, no set family) is what `parts::check` reads, and relation words and set
families are untouched.  `part Name(…) {` is refused by the parser (E100, `PART_RETIRED`, read
through `words::part_at` so `part := solid(…)` and `part above(7) q` stay statements), and parsed on
as `component` so what follows is still checked; `highlight` and `symbols` no longer read the word.
`parts::check` runs once `program::elaborate` has a document that elaborated with no error.  It
reads each drawn instance as the classifier reads one (`boundary::split`).  Its own unknowns are
what it made, the numbers no entity owns that its rows read, and the free variables under its
prefix that are no formal of its own; the free variables under its prefix that *are* its formals
— a number the call left unbound — are columns its rows may determine and need not (`Read::unbound`:
in the over-determined block's matching, not in the matching E108 asks for).  Its rows are the
acting ones among those kept.  Its inputs, held, are every other column (`boundary::reduced`).
**The frame is an input** (#562): an intrinsic row places one thing, its *subject*
(`boundary::subject`: a lift's point, the origin a plane stands at, an axis held through a point or
along a line, a twin held on a plane or folded onto its point), and is the instance's exactly when
that subject is something it made — so the lift of its point into the frame it stands in is its
own and the frame's placement an input, and the lift of a point another instance draws in a plane
this one made, or a plane another stands at this one's origin, is not this one's.  An intrinsic
row with no single subject (an arc's ends on it, a unit direction) is the instance's when it names
a non-point the instance made.  **What a lift reads is its point's and its plane's** (#501,
`World::with`): a plane's axes are the plane's numbers — the axes it made, unnamed: an axis sited
of its own (named, or minted by the plane's statement) is its own, and one a plane is written over
is the first plane's, so a part's plane over its frame's `std.x` does not make the frame's axes
(#819) — and a point's hidden point (`Sketch::lifts`) the point's; and a curve's points no name reaches (an arc's centre and ends) and the plane an arc
in space is drawn in (`arcs_in_space`) are the curve's.  Before, those numbers were no entity's,
so whichever instance read one first took it, and with it every row over them.  Two rules are
judged over the compiled structure of those rows (`System::structure`,
`graph::dulmage_mendelsohn`):
- **E108** at the definition's name: an own column the matching leaves unmatched, named by its
  entity or its free variable;
- **E109** at the row's site: a row of no own column or unbound formal, or one of the
  over-determined block, worded by whether it reads either.  A block's rows are one fault, since
  any of them may be the one too many (#1056): said once, at the last statement written among them,
  naming the others (`parts::a_row_too_many_is_said_once_and_the_others_named`).  Said in the names the body reads
  (`normal.origin`, a frame's datum as `std.origin`), and, where the language built rows of a
  declaration among them, beside it (“beside what `normal`'s declaration builds”).  A row the
  language built (an axis's unit row, a plane's `PlaneAxis`, a lift) is named by the declaration
  that built what it places, at that declaration, only where no written statement is among them
  — a lift only where nothing else built is — and a plane's says to build it over axes of its own
  held to what they run along (#819).

  **A line held at one point is said by its two ends, once** (#1800, `program/no_run.rs`): E061, at
  the statement that reads its direction, or, where only a module's statements do, at the line the
  document drew. A seed's direction with no length because it was stepped `along:` such a line is
  that line's fault, and is not said beside it
  (`loft_examples::a_path_with_a_link_of_no_length_is_said_by_its_points`).

  **Two rows of the language's own are counted only where the statements leave open what they
  find** ([0.271], `parts::stands_over`): a placed instance's frame held square (`Chart::square`),
  which `part.std.top aligned std.top` states already, and the third row of a control point of a
  sheet's curve drawn in a plane (`rail := skin at v`), which says that the curve lies there.
  Each was a false E109, the first on every part placed by two of its axes inside a component.
  Gates: `parts::a_part_placed_by_two_axes_in_a_component_states_nothing_twice`,
  `sheets_over_curves::a_component_draws_a_sheets_curve_in_a_plane_of_its_own`.

  **What an arc says of its ends is no row too many** ([0.384], #1688, `parts::implied`).  A point on a round
  joins the point to its radius and equal radii are joined, so a row between two that the others
  join is implied by them at every pose.  One the language built is no row of the matching, since
  nothing in the source is its to drop: the last end of a ring of arcs about one centre, or an
  arc's between two points held on a circle.  It is not one too many, and places nothing, so a
  point only it could place is E108.  A statement that others written imply (`k2 equal k0` after
  `k0 equal k1` and `k1 equal k2`) is itself the row E109 names.  A closing that holds only at the drawing's
  pose, or over other rows, is counted as before.
  Gate: `parts::a_circle_closed_out_of_arcs_is_drawn_inside_a_component`.

Each fault is said once a definition and statement (`said`, keyed by the statement and not its
text, which differs by instance), against the first instance it is found in.  **Innermost first**
(#819): the rows an inner part's matching leaves unmatched are said there and are no rows of the
part around it, which would count them again and name its own (`seats`, `raised`) as past what its
unknowns take.  The
structure only, so it is deterministic and decided before the solve; nothing changes a row.  A
flow's home is the body's own (`initially`, from formals); a joint is a relation word (`turns`,
`spins`, `slides`, `screws`, `rolls`), the components `std.Turn`/`Spin`/`Slide` retired.
**PT5 is advice** (`parts::roots`, **W207**): `solventc --lint` asks, of the solved sketch, the
classifier's root search for each definition's first instance (`boundary::classify`), and names a part
classed *locally determined, branch not chosen* — its scattered starts came to another pose its
stated `ccw`s and its bounds admit (a bound sited under the instance is among the rows `split`
keeps, read by `bounds_hold` on each probe's root, as the orientations are by `orientation`).  A
`sense:` needs no reading: its row's only root is the one it states (#535), so a probe turned the
other way finds none, and an axis a plane holds along a drawn line is sensed so by its row.
`std.shapes.CenteredRectangle` states its corners' order by two bounds (#630), since no author
drawing one could state it from outside.  Not in `DRIFT`, which reads text alone;
`parts::roots` is its gate's.  The classifier ranks an instance as the diagnosis ranks a drawing
(#1056, `boundary::rank_of`): whole up to `NUMERIC_MAX` free columns and part by part past it
(`diagnose::rank_and_null`), so the instance that seats two hundred others is two hundred small
blocks and `--lint` grows with the drawing, not with the cube of its largest definition
(`a_definition_seating_many_is_ranked_part_by_part`).
**A drawing at the document's root is asked it too** (#1596, `boundary::loose`): what is drawn
outside every part, read as a part is, its own unknowns against its rows and what the parts made
held, **one solve component at a time**, so a large document is many small searches and not one.  It
is named at the first thing another pose moves, a repeated statement's once.  A pose is counted only
where the choices stated admit it, no line in it has shrunk to a point, and, where the component
reads what a part made, the whole document solved from it holds there.  Not searched, and not said
to be: rows linear in their unknowns (one root), more than `SEARCHED` unknowns, and a row that is a
solve at every reading (`Constraint::solves`: an integral over a body, a driven deflection, a free
curve, a marched front), whose dozen probes took minutes.
**The diagnosis is read through the parts** (#461 D1–D3, the diagnostic half of #455, from the flat
solve): `parts::read` takes the solved sketch and its `Diagnosis`, and `solventc` prints
`parts::text` after the diagnosis's own lines (and `--json` writes `"parts"` where the document
has any).
- **D1:** a conflict (`Diagnosis::conflicts`, else `over`) holding a part's rows and a row outside
  it over the part's own unknowns names that row as the one to remove, the part's rows and its
  inputs as why.
- **D2:** a part whose rows `violated` holds is named with its rows and its inputs' places, the
  innermost only, and not where D1 already said why.
- **D3:** a settled solve's part whose rows, alone with its inputs held, have numeric rank
  (`System::conditioned_sparse`, `RANK_TOL`) short of its own unknowns is said singular with the
  rank.  The rank is read **part by part** (`diagnose::rank_by_parts`, #851): the part's rows over
  its own columns cut into their own block-triangular order and each piece of it factored alone,
  exact as the diagnosis's reading past `NUMERIC_MAX` is — never one dense matrix of the part,
  which for a component seating forty others is all of theirs and took seconds an instance
  (`tests/numeric_parts.rs` holds it to the dense SVD over sampled rows and columns of the
  library).  The whole reading is a stage said to whoever listens (`progress::Work::parts`), each
  part's rank an object in it by its definition (`Work::rank`), and `parts::check` a stage of the
  elaboration (`Work::check`).

`tests/parts.rs` is the gate.

**A component may instantiate itself** (§8, 0.75): a call back into one still being expanded
is walked like any other (`Walk::instantiating` keeps each with the numbers it was given), each
level an instance under the last (`d.s.s.m`), ended by a `when` over its numbers. E003 at the
call that closes the cycle is only what never ends: the same numbers again (`sub_vals` equal, so
every `when` comes out alike), or nesting past `MAX_DEPTH`; one branching at every level
meets the instances' cap (`MAX_FLAT`, E103), since a body of calls emits no statement.
`tests/recursion.rs` is the gate
(Penrose's P3 by Robinson triangles, two components each calling the other, held to the
subdivision worked out directly).

**Interfaces (§8.1, 0.84):** `interface Gear { O: point, M: point, pitch: Length }` at a file's
top level (`syntax::Interface`, `Program::interfaces`, `parser/statements.rs::interface`; linked
from modules as words are; `resolve_interface` shares `resolve_component`'s `resolve_named`). A
formal typed by one (`gear: Gear`) is `Ty::Group` with `Formal::interface` set.
`flatten/interfaces.rs` resolves every interface once per walk (`shapes`, a cycle read as an
untyped group) and `bind` makes the formal **a group of its own** (`Walk::typed`: its key in
`names`/`group_names`/`typed`, each declared entity, set or group member an alias of the
argument's, a nested interface a group again; the numbers by `interface_numbers`, each of its
dimension), the whole argument kept under `{key}#given` for `conform` (from `resolve`: members
present, sets and groups of their sort; an entity's kind by `relations::kinds` via
`Expansion::kinds`, as a `path` formal's). So an undeclared member is no name: `Lookup::find`
refuses a field left past a typed group (`Scope::typed`, given with `access`), `Lookup::missing`
names the interface, and nothing handed on carries more. A member missing at the call is `failed`, its
reads silenced (`read_through`); a relation reading one is not stated. Text faults are
`interfaces::check` (E071/E001/E101/E003). `hypoid.sv`'s `Gear`, `Trace`, `BlankDesign`;
`tests/interfaces.rs` is the gate.

**`private` (§13.3)** says who may name a member, never what an instance may read of its arguments
([0.272], #1392). `Walk::private_names` keys each private member by its absolute name to the
component it is private to, and `Lookup::private` judges a reference by **each name it goes
through**, as `Lookup::named` resolves it: where a name is an alias (a formal, a group's member, a
block's variable) the reader is handed what it stands for, judged where that was written
(`check_aliases`), and answers past it for the names it reads itself (`Scope::shut`). So
`Tip({o: o})` hands on a private `o`, a layout handed on keeps its private members, and `t.row.q` is
E101 outside `row`'s component whatever `q` is. A reference the walk writes itself to a name it has
found (a group written in place, a symmetric family's first instance, a face a block walks, a
frame's datums) is read in `Scope::absolute`, which no reader answers for (`Scope::found`): never
the document's root standing in for one. A message says a hidden key by `keys::said`.
`tests/private_arguments.rs` is the gate. The table is shared by the scopes that read it (`Rc`), so
looking up a block set aside, a set of faces or the document's references copies none of it (#1877):
a name is added through `Walk::keep_private`, which copies the table only while a scope holds it.
`tests/many_instances.rs` is that gate, by the bytes allocated.

**Closed components:** model dependencies enter through arguments. Definitions and built-ins stay
callable. **A definition's standard datums are those of the frame it stands in** ([0.167], #524):
the one name a body reads unhanded. `walk_instance` gives the body's scope `Scope::stands`, every
`in` around the call and around each call enclosing it (`Stamps::{rides, plane}`, each an
`InPlane` carrying the file and the place it was written in), outermost first and empty at the
root; a relation word's closure, a traced body and the document's own scope have none (a word
reads only its operands: `std.measures`'s centroid declares and holds its own three axes). Where
nothing else names it, `Lookup::raw` reads `std.front` in such a body through `Lookup::datum`: a
standard datum's name (`Datums`), where the body's file says `use std` (`Datums::files`, the
document's `None` or a module's index), and the drawing has them — made whenever any file read
says `use std` (`Walk::new`, over `Program::uses_of`), while `std.front` read by its own spelling
is a datum only to a file that says it (`Lookup::unread`). Where a place it stands resolves, read
where it was written (`Scope::written_at`), to a frame (`Datums::frames`: a declaration written
`frame`, or a reading at an instant whose source is one, `walk_reading_at`, `Lookup::frame`), the
innermost such names **the frame's own datums** ([0.169], #542; through 0.167 E101): `std.x`,
`std.y`, `std.z` read as its `u`, `v`, `normal` (minting its chart as `f.u` does), and the rest as
`std`'s `FrameDatums` over it under `keys::frame_datums` (`{frame}#std.`, keys a source cannot
write, walked `Stamps::anonymous` so no reader is shown them),
`std.back` as `behind.normal`, `f.u` reversed. Their names are made with the frame
(`Walk::declare_frame`), so an alias of one resolves as any name does (a call or a word handed
`std.front`), and the frame is kept in `Datums::read`; `Walk::finish` walks `FrameDatums` once for
each frame read, after the world's, its formal an alias of the frame and sited where the frame was
declared (`Frame::path`), so a part that declares the frame makes them (`boundary::split`). Each plane
stands at the frame's own place (`Sketch::plane_at`, chosen in `entities::build_plane` by
`flatten::frame_datum`): no unknown and no row for an axis already through it, so a frame's datums
add no freedom and no dependency, and `diagnose::view_freedoms` says a chart sharing an earlier
one's place no more. Drawn in a plane standing where the frame around it does, or declared in it (#820), is no W115
(`planes::said_nothing`), and
`drawn_incidences` twins a point onto one as onto the world's. A plane is no frame, so `Tooth(…)
in top` reads the world's. `tests/frame_datums.rs` is the gate
(`a_body_reading_its_datums_at_the_root_stands_where_one_handed_them_does`,
`a_frame_at_the_worlds_pose_gives_the_roots_solve`,
`a_frame_turned_and_moved_moves_the_body_with_it`,
`two_instances_of_one_definition_stand_in_two_frames`,
`a_bare_frame_placed_by_relations_on_its_datums_is_fully_held`,
`a_frame_left_unplaced_reports_its_freedoms`,
`a_definition_in_a_frame_with_a_joint_rides_it_at_a_roll`,
`an_instance_stands_in_the_innermost_frame_which_rides_those_outside_it`,
`a_frames_datum_is_handed_on_as_any_name_is`, `nested_instances_read_the_same_datums`,
`a_modules_definition_reads_its_datums_by_the_modules_own_use`,
`a_body_reads_the_datums_of_the_frame_around_its_call_wherever_that_is_written`,
`a_frames_own_datums_are_read_by_no_name_outside_a_body`, `a_plane_is_no_frame`,
`a_relation_word_still_reads_only_its_operands`). **An instance is a frame** ([0.171], #548): read
from outside, `b.std.D` names the datum `D` of a frame of the instance's own, `keys::instance_frame`
(`{b}#frame`). What decides it is lazy and syntactic: each time a body is walked, before its
instances, `Walk::read_outside` (`flatten/framed.rs`) reads its statements — their text by
`syntax::name_uses`, and the frames they are drawn in, which a hoisted `in` header is no part of —
for a path `X.std.D`, `X` not empty and `D` a datum's name, and keeps `{prefix}X` in
`Datums::outside`, so a later statement or an enclosing body reads it as well as the one declaring
the instance. `Walk::own_frame`, at the call, declares that frame bare as `in (f := frame) { b := …
}` would — in the `in`s around the call, `Stamps::plane` stamping the parent's, so it rides the
frame its call stands in — put in `Expansion::charts` so it has axes, and stamps it as the body's
innermost `Stamps::plane`, the call's own `in` ridden, so `Scope::stands` ends in it and the body's
`std` are its datums (#542 as above). `Lookup::raw` reads the path through `Lookup::instance_datum`,
one rule with the body's (`Lookup::frame_datum`). The frame is **square**: `entities::build_plane`
gives an instance's own frame `Sketch::square_chart` — `Chart::square`, which says the frame places
an instance rigidly (a frame need not be orthogonal, and no other chart is square), its row a
`Perpendicular3` of its `u` and `v` (`Owner::Frame`) — so it has six freedoms, and names it after
the instance (`Sketch::plane_names`), so `diagnose::view_freedoms` says `cyl.attitude` and
`cyl.origin`. A drawn plane is over any two directions and is held square by a row: where a motion
the rows allow changes `u · v`, `solventc` names the missing one, `P.v perpendicular P.u`
(`diagnose::leaning_views`, #1056, `spatial_lang::a_plane_whose_axes_nothing_holds_square_is_said_to_lean`). A rebuild (`graft`, a `Part`) and the JSON copy the field and derive the row from it
(`Sketch::derive_all`, #831): a face family's station that reaches a seated instance through the point it is seated on
(its stations the whole drawing, swept over a declared parameter) holds it as the drawing does,
and does not leave its frame a shear (#817,
`a_part_rebuilt_around_a_seated_instance_keeps_its_frame_square`,
`a_part_seated_off_the_screws_line_leaves_the_station_held`). It **starts where the frame around
its call stands**: `views::instance_frames`, after the holds, seeds each from the innermost frame
with axes it rides (`Sketch::seed_at_frame`), a held number left as held; and **a mate on its
datums seeds it where the mate puts it** (#764): `views::place` reads a point held in a frame — the
instance's `std.origin`, held at its front's `(0, 0)`, as a plane's origin is — as the frame's own,
a datum standing at its frame's place read as that frame (`views::frame_of`), so `b.std.origin coincident p`, with `p` held or drawn in a frame already placed, places the frame
before the drawing is solved, its place as well as its turn, and a part seated in a seated part
(a gearbox's rails at a table's points and headings in its base) once that part stands
(`a_part_seated_in_another_frame_starts_where_its_seat_puts_it`,
`parts_seated_in_a_seated_part_start_where_they_stand`). **What is said of one frame alone places it
before what ties another to it is solved** (#1910): a frame a part's body holds along its own lines
(`std.Turned`, a plane stated along a line) follows the part's seat, and is no part of the search
that finds it — solved with it, the seat stopped part of the way or not by the order of the body's
statements (`a_seated_part_starts_alike_whatever_the_order_of_its_statements`). Where the part's
mate leaves it a freedom, the two are solved together from where the part stands by its mate and
what rides on it follows, if every statement holds there (`views::stood`,
`a_part_mated_with_a_freedom_left_starts_alike_whatever_the_order_of_its_statements`). **Of parts
mated only to one another, the one put on no other stands still** (#1937, `views::stood`): a
statement puts its first operand on the rest (`a coincident b`, `a parallel b`), but where it
measures from one to another it puts the second on the first (`a angle(t, about: n) b`, an ordinate,
`level`), told by the statement and never by the word it came from (`views::puts`). So a thing put
on nothing stands where it is seeded, and what is put on it is solved after it, outwards: solved in
one search they shared out the move between them by the order of the rows
(`two_parts_mated_only_to_each_other_start_alike_whatever_the_order_of_their_statements`). A number
such a solve moved by its rounding alone keeps its seed (`views::unmoved`): a zero left a few ulps
off makes one block of a chain the diagnosis reads a link at a time
(`a_turning_chain_is_read_a_link_at_a_time`). Where two
are each put on the other, a statement of where one is put outranks one of which way it is turned
(`a_part_is_put_on_what_its_mate_puts_it_on_and_that_one_stands`); a thing put on two that cannot
both stand stands itself, and they come to it
(`parts_mated_in_a_tree_start_alike_from_the_one_that_stands`). **A ring of parts each put on
the next by its place, and none of them held, says of none that it stands** (`views::rings`): it is
solved together, so where it starts follows the order of its statements still, and it is warned of
(W126, `views::unheld`), once a ring, its parts named in order of their names and the first of them
the place it is said at, neither being told by where a statement is written
(`parts_mated_round_a_ring_with_none_held_are_said_once_whatever_the_order`), in each instance that
makes one and where the document holds it
(`a_ring_of_mates_is_said_of_each_instance_and_where_the_document_holds_it`). It is read off the
statements with nothing solved: a part fixed, said of something held, or tied to one that is, and a
part tied to a point in space that is held, or that more than its parts is said of, make it no ring
(`mates_that_say_which_part_stands_are_no_ring`). **A point placed from a part is put on it, and
stands in its turn** (#1955, `views::Stations`): the part, then the point, then what is put on the
point, so the document's order makes no difference
(`a_part_mated_through_a_point_placed_from_another_starts_alike_whatever_the_order`,
`parts_mated_through_a_chain_of_points_start_alike_from_the_first`). It is any point the document
holds nowhere that a statement ties to a part, in space or drawn in a part not placed, read from
what is said of it over points, lines, axes and planes and never from the word
(`a_point_placed_by_plain_relations_is_put_on_the_part_they_read`). A point drawn in a part is put
on that part. An axis it is raised along runs through what is on it, so it is put on that
(`views::threaded`). Of a part and a point each put on the other, the part stands. A point put on
nothing stands where it is seeded and the parts come to it; one nothing seeds is put instead on
what is put on it (`parts_put_on_a_point_placed_from_neither_come_to_it_where_it_is_seeded`). A
point that something more is said of (it is on a curve, say) stands only where its part puts it,
and a plane on a point that no part is tied to keeps its seed, as above. On a part that is held it
is the same, and the held part starts as it did
(`a_part_on_a_point_placed_from_a_held_part_starts_on_it`). A ring that closes through such a point
is the same fault, and W126 names its parts
(`a_ring_of_mates_through_points_placed_from_the_parts_is_said`). What a part draws that reads none
of the numbers that place it, a bore's radius, is no reason to give its mates up
(`what_is_drawn_in_a_part_does_not_keep_its_mates_from_placing_it`). **A part its mates leave a
freedom they bend goes the least way it may, and how it turns is weighed against how it moves by the
size of the whole drawing** (#1976, `views::size`): each direction of an axis carries the weight the
drawing had when the axis was made, so a part drawn to a distance from a point shared the way out
between turning and moving by the order of the declarations. The size is read off the points the
document seeds, with nothing placed, and is a weight only where a part's own directions are solved
for (`a_part_drawn_to_a_distance_from_a_point_starts_alike_whatever_the_order`). **A direction said
square to what it runs along is turned there, and not searched for**: it stands balanced, every way
out as near, and rounding took one. A part one of whose axes runs where it is said to is turned
about it to where the others are (`views::turn_to_said`), and one with no such axis the way that
direction leans (`views::unbalance`), by the least turn that meets what is said. **Of two as near it
takes the one that stands the way the frame leans, and the right-handed where that is between the
two**, which no order, and no name, has a say in. A direction leans toward what it is said only to
run along (a `parallel` of no sense), and toward the first axis of space that what it is said to be
square to runs least along, as `views::lean` has it of any axis
(`a_part_square_to_what_it_runs_along_is_turned_one_way_whatever_the_order`). A choice
that no statement leans, between two ways of being square to something, is warned of (W126,
`views::unsaid`), at the part, unless another statement may tell the two apart
(`views::settled_by_more`): one of its directions the two meet differently, or one against what is
not placed yet, or a second place off its origin
(`a_part_turned_one_of_two_ways_as_near_is_said_unless_the_document_says_which`). **Where two parts
a point is placed from both of stand too far apart for it, the first stands and the point and the
second come to it in one search** (`views::Order::Together`), tried last, where each put in turn
meets no answer; where several are put on nothing none of them stands, and each moves as little as
it may (`a_point_placed_from_two_parts_starts_alike_whatever_the_order`). The same holds of a part
in a part, a mirrored instance and a point of a ring
(`a_part_in_a_part_a_mirrored_one_and_a_rings_start_alike_whatever_the_order`). *Not settled*: the
weight of a direction outside that search is still the drawing's when its axis was made, so an axis
or a plane that is no part's, left a freedom, may start by the order of the declarations. **A frame
said to run one way alone is carried round whole** by the least turn that does it (`views::carry`), and about that way to where another
of its axes is said to run, its axes placed only together: one left at its seed could stand
balanced against the one that had turned onto it
(`a_part_said_to_run_one_way_alone_is_turned_the_least_it_takes`). And **an
axis is turned along a line and held there only once it is known which way the line runs**
(`views::Placed::runs`): a point held in a frame moves with it, so a line between two such runs no
known way until the frame stands (`a_part_holding_a_turned_frame_starts_where_its_seat_puts_it`,
`parts_holding_turned_frames_start_where_they_stand_in_and_on_one_another`). **An axis seeded
square to what it is stated to run along leans toward it**, where that is held or placed (`views::lean`): an unsensed
`parallel` reads the sine of the angle, at rest at a right angle, and a part mated a quarter turn
from its seed stood there unsolved unless some other row moved it
(`a_part_mated_a_quarter_turn_from_its_seed_starts_turned`). One seeded along what it is stated to
be square to leans off it, the cosine at rest there: a circle in space whose radius starts where it is
stated (`space_paths::a_circle_in_space_stands_square_to_an_axis_of_its_own`). Leant to an axis not placed yet, a
plane of `benchy.sv` started turned to that one's seed. A valued frame's axes are placed once the
points it carries stand (`Placed::carried`), so a part mated in its block is seeded there too
(`called_in_valued_frames::a_call_mated_to_the_datums_in_the_block_is_carried`).
**What places the planes is solved a part at a time** (#61, `views::solve_apart`), a part what the free numbers tie
together, and what is left free is read of each alone: in one search a part whose statements
disagree at the seeds stalled the rest, or sent another plane to its second answer
(`a_plane_its_seeds_contradict_moves_no_other`). **Each part is solved in an excerpt of the drawing**
(#1986, `model::Excerpts`): its rows and everything they read, in the order the drawing holds them,
so it comes to the same bits there as in the whole
(`many_instances::an_excerpt_solves_as_the_drawing_it_is_of`), at the cost of the part and not of the
drawing. What a solve reads of the whole stands in for it: two points for how wide it is, a carried
row for an axis placed by another part's. A part reading what no excerpt holds (a curve, a solid, a
motion, a bound) is solved in the whole drawing, as before. An axis nothing seeds, stated to run as another
does, starts that way and not by its place among the axes (`entities::stated_directions`,
`an_axis_starts_the_way_it_is_stated_to_run`); a plane's axes are solved with a normal that is
stated (`a_plane_whose_normal_is_stated_starts_square_to_it`); a plane on an axis is placed with
what says where the axis runs, though its direction is placed before it
(`a_plane_on_an_axis_starts_on_the_axis_as_stated`); and each round starts what is not placed yet
from its seed, not from where the round before stopped, so what nothing places keeps its seed
(benchy, in any order).
A statement between two planes not placed
yet, one of which the drawing places (a loft's end, its origin on a point the solve finds), waits
until that one is placed, and where nothing places it both keep their seeds: solved there, each
leant to the other's (`views::Drawn`, `edit_datums::sketching_on_a_lofts_end_lies_where_its_section_stands`).
**A part mated by relations on what it
made starts where its own solve, placed whole, puts it** (#904 A5, `program::mated`): a mate on
its members (a gear's axis along a shaft, a pinion's square to an axis) gives nothing to seed the
frame from before the part is solved, and the frame's six numbers are read through every point
the part draws, so the document is one block of the part's whole layout and its placement — the
hypoid pair, its face mill balanced on envelopes, did not come out of it in minutes. So once a
document has elaborated, each outermost drawn instance with a square frame of its own not held,
whose rows (`boundary::split`'s, with the numbers its call left unknown) read nothing but what it
made, its frame and constants, and whose made numbers a row of the document reads with anything
else, is seated as a designer places a part: solved **alone**, with the document's rows over
nothing but what it made (a balance its caller states of its margins), its frame held where it
stands; its **frame placed**, the document solved for its frame with everything it made that
stands in space (a point's lift, a point in space, a plane's place, an axis's direction and foot)
carried rigidly — `Sketch::rigid`, each a fixed combination of the frame's place and axes (its
normal minted where none is), derived as a ring's copies are — the rest of it held and its own
rows set aside; and the **document solved** from there with its own coordinates held (a point's
in the plane or frame it is drawn in, a radius, a number, a contact's place), so what a rigid
motion does not carry (an axis's foot, nearest the world's origin; a contact's place on a surface
charted by the world's axes) is found again. Kept only where every step settles, else the seeds
stand as they were: the document's own solve then starts at its answer and confirms it. A part
handed anything the document places besides its frame is no function of its frame alone and is
left to the document's solve. `tests/mated_parts.rs` is the gate
(`a_part_mated_by_what_it_made_starts_placed`, `the_hypoid_pair_is_mated_by_its_axes`,
`the_hypoid_pair_balanced_by_its_caller_is_mated_by_its_axes`; what the frame carries is derived
in a drawing with no image too, `what_a_frame_carries_rigidly_is_derived_with_no_image`). An
instance whose `std`
nothing outside reads makes no frame and stands as before. One whose body reads no datum, nor any
body it calls (`Walk::reads_datums`), is kept in `Datums::refused`: its `b.std.D` names nothing and
`Lookup::missing` says **E111**, since it is placed by its arguments. A path past `std` naming no
datum is left as written. **An instance nothing places stands where it stands alone, whatever reads
it** (#1983, `program::standing`): a read of `b.std.D`, or of a port `b` hands out, is what may be a
mate, and the path does not say whether it is one (`pin seats(…) skeleton.far.at.origin` places the
pin). So once a pass has elaborated, each instance with a free frame of its own is asked two things:
whether any statement outside it puts it, or what it made, on something else (`views::puts`; a
`fix` counts), and, where the drawing solves, whether holding its frame costs the drawing exactly
that frame's six freedoms, which a statement putting something held on it does not
(`std.origin coincident b.std.origin`). One put nowhere and free of everything is elaborated again
with no frame made for it (`Datums::unplaced`, read by `Walk::own_frame`): it stands in the frame
around its call, its `b.std.D` that frame's datums or the world's (`Datums::standing`), mirrored
where the instance is. It is read of the solved drawing and never by counting rows, which a mate
with one parallel too many gets wrong; a drawing that does not solve is left as it is, and one with
no such instance pays for no solve. Of two parts mated to each other the one put on nothing stands
so, and holds the other; where each is put on the other, by its turn or from a point, neither is
placed by nothing and both keep their freedoms. A point drawn in one that stands is a point of a
plane that stands, and starts where it is seeded. Two that nothing places and something is put on both of both stand where
that holds there; where it cannot, each keeps its freedoms and W126 names them and how to hold one
(`standing::forked`). Each is asked where it would stand and not only where the solve brought it
(`standing::meet`), where a point loosely placed from it and from another leaves it free to move; one
that cannot be where it is drawn keeps its freedoms
(`two_a_point_is_placed_from_stand_only_where_it_reaches_both`). They are asked together and not
one by one (#1986): the motions of each connected part are read once for every instance in it
(`diagnose::ways`), and the groups nothing ties to one another are stood in one solve, by halves
only where that fails, so what is asked is linear in the instances
(`groups_held_by_nothing_elaborate_in_linear_work`). `tests/standing.rs` is the gate
(`a_skeleton_drawn_by_a_part_inside_it_stands_with_a_part_seated_on_it`). *Not settled*: a mirrored
instance whose body holds a plane in world numbers through an inner instance is refused where it is
read (E112), as it was. For the rest `tests/frame_datums.rs` is the gate
(`an_instance_whose_std_nothing_outside_reads_stands_as_before`,
`an_instances_datums_place_it_as_a_frame_written_around_it_does`,
`a_mate_on_an_instances_datums_holds_it_wholly`,
`an_instance_half_placed_reports_its_freedoms_under_its_own_name`,
`two_instances_of_one_definition_are_placed_by_two_mates`,
`an_instance_in_a_frame_with_a_joint_rides_it`,
`an_instances_frame_starts_where_the_frame_around_its_call_stands`,
`an_instance_nested_in_a_body_is_read_as_a_frame_by_its_path`,
`an_instance_whose_body_reads_no_datum_is_refused_its_frame`); the V-twin's bank mates its cylinder
so. **A definition reads the constants of its file**
([0.160], #461 PC1, PC2): `Walk::file_numbers` works out, once a file, the numbers the file reads at
its top — a module's own and its `use`s' (`used_params`, `imported_params`, `module_params`), the
document's from its root table less its root instances' numbers and its `preview`'s — and splits
them into constants (no unknown, `Aff::free` none) and the rest. Every instance's table is its
call's numbers over the constants of its component's file (`walk_instance`), and every word's
closure its parameters over its word's file's (`flatten/words.rs`), so a formal hides a constant;
the rest join `Outside::unknowns`, out of reach with their own E103 (`values::out_of_reach`: "an
unknown of the drawing, and a definition reads only constants"). **A curve's body reads them too**
(#46): a `trace`'s, an in-place call's and a computed curve's are walked by `expand_component` over
the `FileNumbers` of the file the component is written in (`InstanceInfo::document`, so a leg
traced off a drawn instance and one written in place alike). A word's definition is judged as
written against its file's numbers by name (`flatten::file_number_names`, `faults`). The gates are
`tests/closed_scopes.rs` (`a_definition_reads_the_constants_of_its_file`, `a_formal_hides_a_constant`,
`a_traced_body_reads_the_constants_of_its_file`, `a_traced_body_reads_no_unknown_of_its_file`,
`a_definition_reads_no_unknown_no_instance_number_and_no_preview_value`) and `tests/modules.rs`
(`a_definition_reads_the_constants_of_the_modules_its_file_uses`,
`a_definition_reads_no_number_of_its_caller`). **What a body says does not turn on what its caller
calls things** (#1580). The rows of a face's set, which no file wrote, stand beside none of the
document's names (`Scope::edges`), so the `n` they are stated along is the word; a direction a use
gives a relation word (`dir: right`) is the use's, whatever the word's body calls `right`; a line
or an axis called `up`, handed to a body, is that line in its `along: l` and `level(l)`: whether a
direction is the word or a thing is settled once, by what the body says and before its names are
the document's (`resolve::directed`, [0.373]); and a
unit after a number's digits is no name to put a text for (`values::SUBSTITUTED`), so a number
called `deg` leaves `360deg` alone. **A question asked of a bare name is asked in the flattener,
where the scope is**: after it, the document's names are the only bare ones. The gate is
`tests/callers_names.rs`, whose law declares every name the library writes as each kind of thing a
document can (`no_name_of_a_library_body_is_its_callers`). A component scope holds only its formals
and declarations; repetitions share it. `dims := {width: 20mm, origin: o}` bundles values and
geometry aliases; `dims: group` is a required formal. Groups nest, by name or in place
(`{bar: {at: o}}`, `InstVal::Group`, flattened to dotted members by `members_of`, each nested
group registered so `Bar(design.bar)` binds); an instance may pass as a layout group. A **`set`
formal** (`Ty::Set`, #191) takes a set — named, or a family's instance, which is both a set and an
instance, or **written in place** ([0.213]): a set literal, or a call no number reads (no operator,
built-in, measure or element word) standing whole as the argument, read by the key
`hoist_in_place` gives what stands there (`P::in_place_arg`) and hoisted there once the statement
holding the call has its `next_id` (`in_place_args`: a definition, a bare call, or a call itself
written in place, so one inside another's nests), held in its text (`Chained::InPlace`)
(`applied::a_set_formal_takes_a_set_written_in_place`), and as an operand of a word a file
defines ([0.412], `P::operand_in_place`, [solids.md](solids.md)) — and a `group` formal no named set; each refusal is E103 at the argument
(`Checks::groups`, checked in `resolve` against `sets` / `group_names`). **A group is a value**
(#594, [0.184]): `small := sizes`, a definition whose text names a group (`Walk::group_named`:
the body's, a group formal, one under the scope's prefixes, a bare import, or the file's), is
an alias of it found before the body's numbers are worked out (`definitions`, a name for a name
in any order), its members named under it as a member naming a group's are — a list's items among
them, each read as the name it is (`own.0`, no text of a number, #1902) — and recorded in
`Walk::group_aliases`; a group written in braces where a `group` formal takes it is defined under
`keys::literal` (`Walk::group_literal`: its numbers over the caller's, a member naming geometry
an alias read in the caller's scope) and bound as one named, its numbers read by the formal's
name so an interface says what it lacks by that name; braces at any other formal are E103. A
closed body hands on a group of its file whole as it reads its numbers (`Walk::file_group`, by
the key the file holds it under, `file_keys`: its own, `{module}.g`, a bare import, or a used
module's path),
unless a formal or a name of the body hides it; one carrying geometry, itself or through a group
it names (`carries_geometry`), is E103 at the argument, and an instance is no group of the file
(`Walk::defined_groups`). `value_read` says a group read as a number is one. A member may name a
member of the group of an instance the body writes (`m := {k: i.m.k}`, as `HypoidPair` handed
on its balance's margins until #904 read them as flanks), whose aliases are made as that instance
is expanded, after the body's: `Walk::alias_table` reads each alias that read nothing again once the rest are
in, until a pass reads no more, and a name another alias already gave keeps it
(`a_group_member_may_name_a_member_of_an_instances_group`). `tests/group_values.rs` is the gate. Only a number may be
left out of a call ([0.95]): an entity, path, group or set formal left out is E103 at the call
(`Walk::bind`) — but for **a point formal drawn in a plane formal**, `center: point in on`
(`Formal::within`), which the instance then owns: `Walk::owned_points` declares it as its body
would, `center := point in on`, under the call's own statement (so the call deletes and
describes it), in the formal's plane whatever plane the instance stands in, seeded by
`center: hint((x, y))` (`seed_point`), which `edit::commit_seeds` writes back
(`owned_splice`). A `within` naming no `plane` formal is E103 at the call (`check_call`); `in` on
another type, or on an interface's member, does not parse. `tests/sets.rs` is the gate
(`a_family_owns_a_point_formal_left_out`). **A number formal may state its default** (#383,
0.135), `advance: Length = 0mm` (`Formal::default`, a number type only, else a parse error), which
`Walk::bind` binds where the call leaves the formal out; and **a `frame` formal left out**
(`Formal::frame`) is the instance's own bare frame, declared by `owned_points` as `f := frame`
would be: a frame with no joint, the world, so `seen_from:` left out of a call reads from rest.
`m: motion` is refused naming `m: frame` (`formal_or_interface` keeps `motion` from being read as
an interface's name). `tests/frames.rs` is the gate
(`a_left_out_advance_is_none_and_a_left_out_observer_is_the_world`). **An
instance's numbers are read by its name**: `Walk::instance_numbers` puts every numeric formal
of every instance a body writes into its `vals` as `inst.formal` (`Walk::call_numbers`: the
number bound, else its default, else the unknown `bind` names), before the statements, so
`p distance(ball.r) ball.center` reads it and a group argument carries it (`bind`'s group arm
copies `{actual}.…`). No solver state; member units survive substitution; missing members are
errors. **And so are the numbers its body defines** ([0.189]): `shield.top`, `uno.jack_y`,
`b.dims.inner`, and through an instance the body writes, `st.base.top`.  `Walk::params` reads
each statement's text (`syntax::name_uses`) for a path whose head is an instance the body
writes, and where the path past it names a number of its component (`Walk::offers`:
a numeric formal, a `name :=` or `param` with a value, a group's number — a `when`'s are its
own — or one of a nested instance's) becomes a definition of the body (`Def::call`,
`instance_reads`), worked out with the others in dependency order: it waits for what its call
reads and, for a component of the file being worked out from its open root, for the file's
constants its body reads (`call_reads`, less the names the body binds itself), so a definition
above the call reads it and one its call reads that reads it back is E041.  It is worked out
without walking the body (`flatten/members.rs`): over the call's numbers and its groups' (by
`bind`'s rules, interfaces through `interfaces::shaped_numbers`, a group written in place
included, an argument that does not work out refused here and said by `bind`), the constants of
the component's file (the root's worked out so far, where the call is the root's and its
component the root's), and the body's own numbers it reads in turn, which hide those
constants.  **A group's member that names a group is that group** ([0.416], #1984), from outside
as in the body, and so is a name for one: a path is read through the longest beginning of it
whose text is a name alone (`members::through`, `end.bolts.r` of `end := {bolts: bolts}` as
`bolts.r`), which is the body's, its file's (any name the body does not make), or past a `group`
formal (`Offer::past`) — then what the call gives there (`given_by`), read by the body writing
the call in its turn, so `Walk::instance_read` makes `part.end.bolts.r` an alias of `bolts.r`
and reads no number twice.  The same rule reads a group of the calling body's with an
instance's as a member (`e := {bolts: part.end.bolts}`) and what a port handed on carries
(`group_reads`).  One that turns out to be no number is left to what reads it, E101; one read
through itself is E041.  `tests/group_values.rs` is the gate
(`a_port_hands_on_a_group_that_exists`, `a_group_is_read_through_however_many_names`,
`a_group_named_in_a_group_lacks_what_it_lacks`).  A number that does not work out — one over an unknown not affine, one reading what
the body cannot reach — is E103 where it is read, naming the component and why; the body says
its own fault where it is walked.  **One read through a group the instance is handed on
as** ([0.281], #1056) is a definition of the body writing the calls too: `Walk::handed_reads` asks
of each call what its component's body reads past the group formal (`Walk::group_reads`: written,
through a name for it, handed on to a component in turn, or asked for by the formal's interface),
and each path that names a number of the instance (`offers`) is worked out for the argument, where
it is said if it is not.  A number of the taker read from outside waits for those it reads so
(`Walk::member_reads`) and no other, so `Post(w: g.lift)` beside `g := G(p)` is no cycle.  It is
recorded in `Expansion::values` by the instance's walk, not the reader's.  `tests/instance_numbers.rs` is the gate
(`a_number_a_body_defines_is_read_from_outside_it`,
`an_instance_handed_on_as_a_group_carries_the_numbers_its_body_defines`,
`a_number_worked_out_from_an_instance_handed_on_is_read_from_outside`,
`what_a_call_reads_is_worked_out_before_its_numbers_are_read`,
`a_path_reads_through_instances_nested_in_one`,
`a_modules_component_is_read_from_the_document_that_calls_it`).
**A family the same set in any order** (#415, [0.148]): `component Run(a: face, b: face, r:
Length) symmetric(a, b) := { p | … }` (`Component::symmetric`, items of one or more formals,
`parser::statements::symmetric`; on no family, one item, a formal twice, items of unequal length
or places of unequal type, a parse error).  `flatten::same`: `Walk::same_instance`, asked in
`walk_instance` before anything is made, keys each such instance on its component, what each
argument stands for (`stands_for` through the instance's own formal aliases, a number's value, a
side's word; any of them unknown, or the instance drawn `in` a plane or riding a frame, or a
curve's compile: no key) with the items in the order that sorts them (`canonical`, any number of
items), and the roles and classes its parts would be stamped with (an instance stamped otherwise
is its own); an instance whose key was made before is a name for that one (its name out of
`names`, an alias to the first, its `InstanceInfo` popped; its formals' aliases and the call's
checks stay) and its body is not walked.  A **copy's** region solid of such a name is the first
copy's solid of that set (`Walk::same_solid`, through `set_named`, read once with the region
`region_of` makes; only copies' solids are remembered, so a document's own solid is never taken
for a copy's nor a copy's for it, and a document's own two solids of one set stay two).  Every
body statement is emitted; one over such a solid saying what one over it said joins nothing more
(`Sketch::join_body`: a tool a word already joins to a body is not joined again).
`tests/symmetric.rs` is the gate, beside the closed forms of
`tests/round_lowering.rs`.
Curves need fixed scalar/entity formals. The V-twin's parts, as the inline four's and the hub
motor's, read `components.dims` as constants of their definitions ([0.160], #501), each drawing
in the plane its operands are drawn in: `Frame(O, ref)`, `Bank(crank.pin, plate.pivots.r, z:
components.dims.zB)`.

**Ports** (0.217, `docs/ports-plan.md`): a relation word's operand typed by an interface
(`WordDef::types`, parsed by `operand_type`, looked ahead by `words::word_definition_at`) is bound
as a typed formal is (`flatten::words::apply_word`): the whole operand under `keys::given`, a group
of its own holding only the interface's members (`Walk::typed`), its numbers bound as the body's
(`interface_numbers`), and the use held to it once every name is known (`checks.interfaces`,
`conform`): E103 at the operand naming the missing member. **A definition that hands out a datum
of its own in a group it declares stands in a frame of its own** (`framed::ports`, read by
`own_frame` beside `Datums::outside`): a mate through the port reads the part's frame. A port hands
out a datum itself (`od := {at: std.top, …}`) or a plane an instance of the body given one declares
(`left := {at: lf.at}`, `lf := FrameOn(std.z, std.origin, …)` and its `at := plane`): a bearing
joined only by its side, abutting a shoulder, is placed by its frame.  A plane only, as a port's
frame is: the hypoid pair's `gear_member := {ax: gear_cone.ax, …}` hands out an axis and is no port
(`a_part_joined_only_by_a_side_it_frames_from_its_datums_stands_in_a_frame_of_its_own`). The ports,
mates and catalogues are Solvent (`std.ports`, `std.bearings`, `std.retaining`, `std.keys`,
`std.splines`,
`std.threads`, `std.seals`), a
catalogue's row in only where two sources of its standard agree on it; `tests/ports.rs`
is the gate, and `shaft_drive/drive.sv` the experiment the plan names.  **A port's frame is stated over
its `u` and `v`, never its normal** (`std.ports`' `FrameOn`, `seats_in`, `abuts`): `views::place`
reads a plane's normal off its axes and never solves for it, so a statement over a normal leaves
every placing round unconverged — the drive's ports, written over normals, took 25 s to place,
over `u` and `v` 6 s. **And the planes are placed once for each input** (`views::PlaceMemo`, held
by `elaborate` across its passes): each pass places a fresh drawing of the same document, and
`place` reads only the sketch and writes only its numbers, so a place from an input already
placed (the same numbers to the bit, statements and entities, `views::fingerprint`) writes the
numbers it moved then — the drive's forty placings were twenty inputs, 6 s to 2.8 s, the drive
before ports 0.9 s to 0.4 s.  **And where the input has changed, a part of it that
has not is not solved again** (#1986, `PlaceMemo::solved`): what an independent part comes to is kept
by its excerpt, and one that held and starts within `solve::XTOL` of where it came to rest stays
there.  A drawing placed again starts from where it was placed, so a part is solved from its seeds,
at most once more from where it stands, and in no placing or round after, whatever moves beside it
(`many_instances::a_plane_placed_is_not_placed_again_for_another_s_change`,
`a_plane_placed_is_not_solved_again_in_each_round`).  How wide the drawing is, which every solve is
scaled by, is no part of what a part is: one that held is kept until the drawing is `solve::RESIZE`
times another size, as a system is, and may differ in its last bits from one solved again.

- **A name is defined one way, `NAME := VALUE`** ([plan](../definitions-plan.md), Solvent §5,
  [0.29]).  `w := 100` is a value (`StmtKind::Param`), `c := circle(…)` a declaration, `t :=
  Tooth(…)` an instance, `dims := {…}` a group (a brace after `:=` is a list, lexed across lines),
  `profile := (ab := line(a, b)) -> line -> close` a chain whose link is named in place, `k :=
  trace(leg.toe over u in (a, b))` a curve ([0.140]; `S := trace(C(…).p over (phi in (a, b), s in
  (c, d)))`, two formals running, a surface traced in space, #326 — `CurveSpec::second`, parsed by
  `curve_spec` after an `over (`, printed by `write_curve_spec`, its ends settled by the flattener
  with the first's), `p := point(x: e, y: e)` a computed point.  A dimension's number defines no
  name (named dimensions are gone, [0.41]).  `:=` is `Tok::Define`; a lone `=` is no token.  `:=`
  binds loosest, so a link is named in parentheses; with no `->` in the statement the name goes to
  the one declaration (`l := horizontal line(a, b)`: a prefix word's value is its operand).
  `P::definition` lowers to the existing `StmtKind`s (`Param`, `Group`, `Instance`, `Decl`,
  `Chain`), so nothing below the parser knows; `syntax::words::named_link_at` tells `(l := line)`
  from an operator's own parentheses, and `anonymous_link_at` a link in them that names nothing,
  `(line(a, b))` — an element keyword then its own `(` — which is the bare link ([0.219], #952;
  `paren_link_at` asks both wherever a link may stand, so a chain of them is no number refused as
  "unknown function `line`").  A face's list declares nothing: `face(line(a, b), …)` is E001
  saying so, and naming the chain that draws a loop in place (`P::list_kid`).  `label:` never defines: it fills a slot.  A label that
  names no field of the kind, a field of one child given twice, and an item in the brackets of a
  kind made of nothing (an axis) are E001 at the item (`unknown_slot`): none is read by its place.  A name in a child
  slot (`line(a, q := hint(…))`) is not implemented yet.
- **A point nothing seeds, stated at a place on a path, starts there** (`m in(t == 0.3) g`,
  a traced curve [0.278], a line, an arc or a spline [0.334]; `entities::stated_on_curves`), and the
  seeds that read it are read again: where it was scattered is its creation order's, which is the
  statements', so `std.stations.Frenet`'s plane came to face either way along its curve with the
  order it was written in (P2). It is placed once its path's own points are, so along a chain of
  them each stands on a path that stands; and a point drawn in its path's own plane before the
  planes are placed, which are placed over it: a loft's end stood at the scattered point instead,
  and drew a sketch on it aside. A place *bounded* (`t in (a, b)`, `LineFraction` and `ArcFraction`)
  is no one place and starts nothing there. Gates: `guarantees::a_station_faces_the_way_its_curve_runs_in_any_order`,
  `edit_datums::sketching_on_a_splines_loft_end_stays_where_it_is_clicked`,
  `seeds::a_point_stated_on_a_path_starts_there`, `seeds::a_station_on_an_arc_faces_out_from_its_centre`.
- **A point nothing seeds, stated by both its coordinates, starts there** ([0.391], #1723: `p
  coords(du: 20, dv: 5) P`, `on_u`, `on_v`, drawn in `P`; `entities::stated_in_frames`, from the
  rows of `OrdinateForm::CoordU`/`CoordV`), the numbers known, before what is placed on a path is.
  Scattered, it came to its place in the solve and carried with it what is drawn over it: the drill's
  wheel, its round 2.8 mm, solved with the round's centre on the other side of its ends, 0.34 mm up
  where it is hinted at 3.55, and was reported solved. One coordinate, a bound, or a number the
  drawing finds starts nothing there. Gates: `seeds::a_point_stated_by_its_coordinates_starts_there`,
  `twist_drill::the_wheels_round_keeps_its_centre_whatever_its_radius`.
- **Every seed is written in one `hint(…)` clause, and nothing else is** (Solvent §4.3, §6.4): `p :=
  point hint((0, 0))`, `c := circle(center: o) hint(r: 25)`, `point_on_spline(p, s) hint(t:
  0.4)`.  Keys in any order, an omitted coordinate is 0 — an omitted *radius* is the one stated, or
  computed from the geometry (next rule; `UNSEEDED_RADIUS` where neither gives one; 0 is stationary
  for on-circle rows); the clause
  sits in the trailer loop beside `knots`, `class`.  **The brackets after the name are what the
  thing is made of; the `hint(…)` is where the solve begins.**  §4.3's rule is lexical: *a number
  inside a `hint(…)` is a seed, and every other number is not*.  The four retired spellings (`at (0,
  0)`, `hint at (0, 0)`, a scalar in a constructor arg, and `hint at REF [bearing (…)]`) do **not**
  parse, and no message names them ([0.395], #76).
  **A place is two keys of the same clause** (issue #47, item 2): `point b hint(at: orbit, bearing:
  u + f.angle)`, `point p hint(at: pin)`. `hint_body` reads `at:` as a reference (`Hint::place`),
  and the declaration's trailer loop is the one table that takes it, into `Decl::seed_at` (an
  `AtRef`); a clause with `at:` and a scalar, or `bearing:` without `at:`, is refused at the key.
  Both lower to the coordinate spelling's tapes — no second grammar or `bearing` keyword.
  A **pin** stays in the argument list — `point_on_spline(p, s, t == 0.4)` — because `hint` marks
  what a solve revises and a pin is what it does not.  **What `hint` marks is that a solve revises
  the number, not that the number is seed-class** — so a **callout placement keeps its bare `at`**:
  inert, but nothing in the solve path writes one (`callout::drag`/`callout::reset` are a person
  acting).
- **A radius nothing seeds, stated, starts there** ([0.410], #1925: `radius(E) c`;
  `entities::stated_radii`, held on `Deferred::Radius`).  Read once everything is built and **before
  any relation is settled**: a tangency's side and a place along a circle are read off the radius.
  `E` over the numbers known and the seeds its unknowns are declared with (`stated_length`); one over
  an unknown nothing seeds says nothing, since `expr::evaluate` starts that unknown from the pose.
  Only an equation seeds: no bound, no claim, but a `claim { … }` block's of a circle of its own.  A
  written `hint(r: …)` wins, and of two equations the first.
  **An arc drawn through places starts through them** (`entities::start_radius`), and at the radius
  stated only where its centre or its start is one nothing seeds, or both are one place.  The stated
  one always winning was tried: an arc whose hinted ends fit its radius to 0.01 mm was then off its
  own start, and `benchy.sv`, whose faces are named at the seeds, could not build its rail's round.
  A traced body's circle starts so at every instant (`curves::Lowering::bare_radii`).
  `commit_seeds` writes no radius so stated (`seeds::dimensioned_radii`): one over an unknown only
  where the unknown's own seed is recorded.  The circles and arcs of a corner round are seeded from
  their corner (`rounds`).  `scripts/stated_radius_seeds.py` takes the seeds that repeat a radius out
  of a document.  Gates: `seeds::a_stated_radius_starts_there` and the tests after it,
  `trace::a_blocks_circle_starts_at_the_radius_it_states`,
  `edit::a_radius_over_an_unknown_is_recorded_by_the_unknown`.
- **A seed may read geometry, and reads its seed** (Solvent §6.4).  `hint((k.center.x + k.r,
  pin.y))`, `hint(at: k, bearing: b)`, on the sheet and in a child slot. The flattener settles a seed
  text over scope parameters; failing that, a text naming a dotted scalar is kept (`settle_seed`,
  `reads_geometry`) with every dotted name resolved to its absolute name in `Decl::seed_names`
  (`rescope_seeds`, via `lookup`; never rewritten into the text); `program::build` records each as a
  `Deferred` and `settle_deferred` works them out after every kind is built, in statement order,
  round after round until one moves nothing, so a seed may read one written below it ([0.278];
  seeds in a circle keep the first round's) (`seed_read`, `place_of`).  A read is a `Length` where the document names a unit, else a bare
  number (`seed_eval`).  A `param` may not read geometry, and `commit_seeds` never writes an
  expression back, so P3 holds.  A sheet `hint(at: …)` bearing is `substitute`d over the scope's
  numbers, printed **with their unit** (`of_vals`: `(180deg)`, `(150mm)`).
  **A place may be a step** ([0.33]): `hint(at: a, toward: b, by: f, turn: θ)`, or `along: l` for
  `toward:` (`AtRef::{toward, along, by, turn}`, `entities::place_of`), not coordinate arithmetic. A
  place in another view is read in space and projected into the seeded point's (`seed_in`), so
  `program::build` settles seeds a second time after `solve_planes` when one crosses
  (`crosses_views`), and only then.  An unwritten radius settles with them (`Deferred::Radius`).
  A traced point refuses a step.  Components are closed over their arguments: only their own
  parameters and formals are available.  An entity argument naming nothing is said at the
  argument (`check_aliases`; `unseen` names the component that cannot see it and the formal it
  was for, #253), and not where the callee reads the formal: a relation reading it is not
  stated, and a declaration's reference to it is `Expansion::quiet`, which the elaborator's E101
  there yields to.  **A group's or a set's argument that is none is said there alone** (#317): the
  body reads every number of it (`dims.r`), so its call is not made — `expand_faces` walks the
  document again with the formals found void (`Checks::void`), the instance's body not walked,
  its numbers `Vals::fail`ed and its name among what a refusal leaves unmade, so what reads it is
  quiet too.  A document with no such argument is walked once.
  **What a call or a use is given is held to what its body asks, and said there alone** (#1970), the
  library's and an author's own by one rule and no list of names.  A path past what is drawn
  (`ring.nosuch`) names nothing and is E101 at the argument, used or not (`Walk::past_drawn`); an
  entity formal given a number, or nothing, is `Checks::refused_formals`, as a number given what is
  none is; a thing of a kind the body relates nothing of is E040 at it, "`ring` is a circle, and `o`
  of `std.Turned` is a point" (`Walk::unsuited`, `flatten/asked.rs`: the body's statements settled
  by the kinds of their operands, through the calls, words and sets in it).  A kind the body takes
  as well is taken, whatever is declared; a `when` not known to hold is asked nothing; and a body
  that relates nothing of what it *declares* is its own mistake, said in it.  A closed curve given
  for a `face` is the face it bounds (#1923), and a solid made of a set of a curve's points is of
  nothing (#1922).  Each is then a name for nothing (`check_aliases`): what the body makes of it, or
  hands on, is quiet, and what is wrong beside it is said.
  **A word's number is what its body reads it as** (`Walk::misgiven`): a parameter declares no type,
  so the body is read over dimensions alone, through the calls and words it uses, and where another
  dimension of one parameter mends it that one is E103 at its argument (`body.pa round(r: 2deg)
  body.far`, at `2deg`).  Where none does, the definition is wrong and says so.
  **A relation with an operand that names nothing is not stated**, so the name is all that is said,
  but for a number no operand could make right and an `along:` that is no direction.
  No curve is traced over what one was left out of (`Checks::unstated`), which would be told what is
  left free in it.
  `tests/library_mistakes.rs` is the gate.
  `module_params` exports values to importing root bodies, and they are constants of the importing file's definitions ([0.160]). `tests/seeds.rs` and `tests/closed_scopes.rs` are the gates.
- **Elaboration is linear in the instances** (#403).  The root's numbers in force hold every
  instance's by name (`P0.w`), and every statement emitted carries the table of its body, so
  `Scope::vals` is shared (`Rc`) and never copied per statement; what a closed body may not
  capture (`Scope::forbidden`) is the outer tables themselves, asked at lookup (`Outside`), not a
  set of their names built per instance.  `tests/many_instances.rs` is the gate: the bytes
  elaborating four times the plates allocates are about four times as many, counted by the
  allocator it installs for the whole core suite (a per-thread tally beside `System`'s).
  **And in the parts seated** (#1986, `seated_parts_elaborate_in_linear_work`, which counts the
  numbers of the drawings its parts are placed in, `program::parts_solved`): nothing done once for a
  part, a plane, an axis or a set looks through the whole drawing or the whole document.  What it
  would look for is indexed as it is made — the rows each owner has and the axes a row places
  (`caches::Owned`), the frames at a place (`caches::Standing`), a point's lift (`caches::Lifted`), the
  solids declared (`Emitted::declares_solid`) — and what it would copy is shared (`Walk::typed`).
  **Nor does a round of placing** (`views::Scenes`): the statements it takes are solved in the
  independent parts they are, each in a *scene* — the part of the drawing its statements say something
  of, with the frames over each axis not placed and what each frame rides on, is a datum of and is
  held along (`Excerpts::scene`) — and what is said of one thing alone is solved again only where
  something it reads, or is tied to, has been placed since (`Scenes::fresh`), so a part waiting for
  the one it is seated on waits for nothing.  Each group held by nothing (`views::stood`) is tried
  in a scene of its own (`views::Stage`) and not in a copy of the drawing.  A statement no scene
  can say (one that reads a curve, a solid or a number of the document's own), and a part turned one
  of two ways as near, which statements not taken may settle, are solved in the drawing itself, all
  such at once.  How a part's directions are weighed is by the size of the whole drawing (#1976), which
  another part changes: one that starts where it came to rest takes no step, so it is solved again
  only where that size is no longer near (`solve::RESIZE`).
  `parts_seated_each_on_the_last_elaborate_in_linear_work` and
  `groups_held_by_nothing_elaborate_in_linear_work` are the gates.  What is left that grows faster
  is a look and no solve: a round goes once down the statements that still wait and the flags of the
  axes and planes, and each axis built asks how wide the drawing is (`Sketch::bbox`).
- **The numbers in force are frames, read outward** (#405, `flatten::table::Vals`).  A body, a
  block's copy, a `when` that holds, a word's application and a number an application gives
  (`Application::give`) each add a frame of only the names they make over the table around them,
  shared by `Rc` and never copied: a copy of the root's (every instance's numbers) per block copy
  or per `when` is the instances times the copies.  **A name a frame binds, it binds whole**
  (#1865): the innermost frame to bind the first segment of `dims.h` answers for it, so a group,
  a list, an instance, a number, or a formal given anything hides everything an outer frame holds
  by its name — the members it lacks, the items past its own, and all of them where it carries no
  number (`{at: o}`, a point) — and what is missing is said as it would be of a name nothing else
  has.  The names are given to the frame before anything is read in it (`Vals::bind`, by
  `bind_names` for a body's statements, `walk_instance` for the formals, `copies` for an item,
  `apply_word` for a word's operands and parameters, `members` for a body read from outside), and
  every reader asks through them: `get`, `under`, `has_under`, `failed`, `binds`, and
  `out_of_reach` and `file_group` (`Vals::hides`).  Two frames hold a name without hiding it. A
  thing a body **draws** (`gasket := line(…)`) hides the members of its name and not a number of
  it, which it has none of to be read by (`Vals::draw`; `engine/head.sv` reads its file's `gasket`
  so); and a number of the document a use of a word writes into the word's body (`leg.theta`) is
  carried there by its whole name and binds none of it (`Vals::carry`).  In the outermost frame,
  a file's own, its top-level names hide the path of a module it `use`s that begins with one
  (`Walk::used_params`).  A group a body defines over a number of its file is the body's, as a
  number is; over one of the body around a block it is E001 still.  `tests/hidden_names.rs` is
  the gate, reading each document with the outer thing named as the inner one and named otherwise.
  An instance's table starts afresh with its call's numbers, so
  the depth is the blocks nested inside one instance.  Nothing reads the whole table per
  statement: a member is read under its prefix (`Table::under`), whether a value is affine in an
  unknown is asked of each frame's index of them (`Table::binds`), and a seed reads the table
  through `Seeded`, which answers a free value with where its unknown starts at the moment it
  is asked, where it was a table of every number built per declaration as soon as one was free.
  `groups` and `sides` are shared as `vals` is, `groups` copied only by a body declaring a group
  of its own.  Outside the walk, the elaborator reads where an instance on a constraint's path is
  written from the statements' spans gathered once (`source_map::spans`), asked only where some
  module is previewed.  `tests/many_instances.rs` holds a free root number
  and a root `repeat` and `when`s beside the plates to the same fourfold bound.
- **A part carries its views in `in view { … }` blocks** (Solvent §6.7, `P::in_comp`): the block
  form is allowed inside a component body (the plane a formal, or since [0.159] the plane an
  operand is drawn in, `in pin.end.plane`) and still refused inside a root block.  A part makes
  every view it defines, every time; which a sheet shows, and how, is the drawing's (`style
  m.rod2 in end { … }`, [solvent-drawing.md](../solvent-drawing.md)).  So a part's whole design is
  one module (`engine/block.sv`, `engine/head.sv`, `engine/crankshaft.sv`, `engine/conrod.sv`,
  every definition of the engine a `part` reading `engine.dims` as constants, #461, and every one
  of the V-twin's, `vtwin/components/`, #501); view modules
  hold only what the assembly adds.  The hub motor's parts (`hub_motor/motor/`, #502) take no
  plane either: each is given `motor.parts.Datums`, the axle's centre and centreline in its two
  views, and draws `in f.o.plane` and `in f.so.plane`.  Instances inside a block copy are indexed like declarations
  (`cyl[0].small`, `copy_of`).

- **A name declared over a built-in is said** (Solvent §3.3, §5; `program::shadowing`, W112).
  `expr::eval` knows `expr::CONSTANTS` and `FUNCTIONS` before the document and
  `flatten::substitute_with` only the document, so a value, input, formal or block index called
  `tau` reads differently in the two: the **warning**. Asked of the text (every component,
  instantiated or not, and every module body).  `expr::builtin` is the one table; `tests/names.rs`
  is the gate.
- **The drift lint is asked for, and refuses nothing** (#462; `program::drift`, codes
  `W201`–`W206`, the `W2xx` block ours as `E1xx` is).  It names six patterns that are drift from
  the language's style by definition (R10 of #448), not
  counts of an idiom: **W201** a label given the name it labels in a call (`teeth: teeth` to a
  component, `d: d` to a word a file defines — a built-in's slot, `plane(u: u, v: v)`, and a seed
  are no call); **W202** a component call standing as a statement; **W203** a component that makes
  nothing a parent can read (everything it declares is `private` or a claim's witness) and states
  relations; **W204** a path reading through an instance into its instance (`pair.gear_cone.ax`,
  the instances known by their statements, a block's next copy's too, `next.t.r.lo`; a path
  through an index or a formal is not followed);
  **W205** an `Int` formal read only by `when` conditions; **W206** a `group` formal handed on whole
  and never read through — save to an instance the level then relates (`b.od seats_in seat`): a
  bundle building a part from a catalogue row and joining it composes there (0.217,
  `a_group_handed_to_an_instance_the_level_relates_is_composed`).  Asked of a **file's own text** (its components and root; a module it
  reads is asked as a document of its own, by `program::lint`, below), and never by `elaborate`:
  only `solventc --lint` adds the warnings, which fail nothing.  `tests/drift.rs` holds each pattern to
  one document that trips it and one that does not, and holds the corpus (`rust/examples`,
  `rust/lib`) to `ALLOWED`, a list that only shrinks, for the patterns in `GATED` (W202, W204,
  W206), each of which the language can say another way today: a component called for what it states
  is a relation word, or an instance with a name whose members the caller relates (`standoff.boss
  union body`, in `solid_tray.sv`), an instance names what a parent reads of
  its instance as a group of aliases (`HypoidPair`'s `gear_member := {ax: gear_cone.ax, …}`,
  `Tooth`'s `left` and `right`), or the parent reads it off a member one level down
  (`inlet.tbore.center`, a set's `flank.apex`).  The list is empty.  The rest are said, not held:
  W201 stands 369 times in 87 documents, W203 waits on a word that may leave a number to the solve
  (`std.motion.Screw`'s pitch, a joint's ratio: a word's parameter left out is E040); W205 is a
  heuristic, since a flag chooses a model as often as a picture.
- **The lint reads the files a document imports, and draws what nothing draws** (#1985;
  `program::lint`, `program/alone.rs`).  A definition is read where an instance is made, so a file
  of components nothing in it uses elaborates whatever their bodies say; `solventc --lint` is the
  check that says so.  `tests/alone.rs` is the gate.
  * *Each imported file is linted as a document of its own*: parsed again from the text in hand,
    its modules relinked, its drift said and its components drawn.  The library's are not, and
    which those are is the host's to say (the `library` argument: where `beside` found no file).  A
    finding is at the `use`, `name:line:col` in front (`modules::localize`), and one already in
    those words, of a file further in, keeps them, so a file two others import says it once.
  * *A component no instance has been made of is drawn once*, where a call may leave its every
    input out (`left_out`: a number, a default, a side, a `frame` formal).  A component another
    calls is drawn by it.  What is drawn already, by the document or an importer, is not drawn
    again, and an imported file's own drawing (its preview) is drawn only where a component of it
    is left.
  * *A fault is what every way of calling it says.*  The instance stands in space, then in
    `std.front`, its numbers left out, then given (each its own value), until one way draws it;
    what one refuses and another does not (a circle with no plane, a number that must be a value)
    is the call's.  A fault stays an error of its own code, so `--lint` fails a file whose
    components cannot be drawn: exit 1, as the assembly would.  One with every number it needs is
    solved too: a solid of it refused is the same error as in a drawing, and rows not met are
    **W209**, a warning.
  * *What is not checked is said* (**N082**, one note a file, naming each component and what it
    needs): a component that takes geometry, a count, a quantity or a group, or that no way draws
    for reasons no two share.  W207 and W208 are asked of the document's own solved drawing alone.
- **A solid said to be a part and used as a tool is said by the lint** (#1056; `program::cutters`,
  **W208**).  A part is what nothing else is made of (`model::objects`), so a leftover cutter is
  exported and a part that came to notch another is not; `construction` on a solid says it is
  neither, and there is no other word for a cutter or a part.  Named, each at the statement that
  makes it, once: a solid only cut with that is made `of` a material; one of a block's copies only
  cut with, where another copy is a part; and a worked solid (a body with material taken or added)
  only cut with, where an instance of its definition drawn beside it makes a part.  A definition of
  a bare shape is a rod in one place and a bore in another, and a gear is a part of a gearbox and
  the shaper inside its ring's definition, so neither is named.  Read of the solids' terms,
  building none, so a leftover cutter with no copy to tell it by is `--interference`'s to find.
  `tests/cutters.rs`.
- **A call is the entities by position and the numbers by label** (Solvent §4.1,
  `flatten::check_call`).  `Cylinder(swing, side, top, piv, rod, across, dir: dir, fw: fw, o_s: o_s,
  o_t: o_t)`: an argument bound by position must fill an *entity* formal and must stand before every
  label; either mistake is **E004** at the argument.  Asked of the **text**: once per written call,
  before anything is bound.  `tests/components.rs` is the gate.
- **Modules** (Solvent §14.4, `modules.rs`, `library.rs`).  `use engine.parts` is parsed into
  `Program::uses`; `modules::link(prog, resolver)` resolves each once, transitively, via
  `syntax::parse_from(text, base, first_id)` — **every span is one integer into one virtual text**:
  the document, then each module after a one-byte gap (a splice, root body only, never meets a
  module span).  Module statements are numbered from `modules::MODULE_STMTS` (2³⁰), so a statement
  appended to the document never renumbers the library's ones the source map names.
  `Program::source_at` maps an offset to its text; `modules::localize` shows a
  module's diagnostic at its `use` (`Module::via`) with `name:line:col` in front.  A module
  contributes its components (`Component::module` says which) and its top-level params and groups,
  each reached by the module's full path (`engine.parts.Rod`, [0.30]); its own drawing is not
  drawn.  **The core has no filesystem**: the resolver is the host's — `solventc` reads
  `engine/parts.sv` beside the document, then `library::resolve`; the FFI and `examples::document`
  use `library::parse_linked`, over `library::MODULES`.  **`rust/lib/` is the standard library**
  (`std`: `std.StandardDatums`, `std.FrameDatums`, `std.Turned`), in the Makefile's `RUST_SRC`,
  and **the rest of it is modules under `std`** ([0.195]), `rust/lib/std/*.sv`, each linked by its
  own `use` and nothing more: `std.place` (the placement words), `std.shapes`, `std.sets`,
  `std.rounds`, `std.panels`, `std.sheet`, `std.stations`, `std.motion`, ([0.199]) `std.solids`,
  ([0.283]) `std.gears` and ([0.355]) `std.curves`.  No name
  is defined in two of them, and `library::home(under, name)` says which module under a path
  defines a name, by what a `use` may import (`program::defines`), over the library linked once
  and kept — read only to word a refusal: `std.Sphere` (`resolve_named`), `use std (horizontal)`
  (`program/words.rs`, E101) and a word no used module defines (`no_word`, E102) each name the
  module that has it.
  `program::reparse` relinks from the texts in hand (`modules::relink`), so an edit never asks the
  host; a module the program had not linked — a `use` the edit wrote, the Fillet tool's `use
  std.rounds (round)` — comes from `library::resolve`, and what its body refuses is said at that
  `use`, which is the edit's own (`tests/edit_rounds.rs`).  E070 no module, E071 defined twice in
  one file.  `tests/modules.rs` is the gate (`the_standard_library_is_modules_under_std`).
  **The guard on linking is on the text read, never on how many files it is in** (#1987): 64 MiB of
  modules (`modules::MAX_LINKED`), each counted as 1 KiB at least (`LEAST_LINKED`, all a given
  module counts for), so 65,536 modules at most; the one past it is E070, named.  So linking is
  held to what it reads: a module is lexed by itself and its tokens moved to its base
  (`lexer::lex_at`), `source_at` seeks by base, and **nothing recurses along the imports**, whose
  chain may be as long as the guard lets it be and wasm's stack is 1 MiB (`Walk::module_params`
  works a chain's numbers out over a list; functions calling one another are refused at the depth
  an expression nests, `expr::MAX_DEPTH`, E103).  `tests/module_scale.rs` is the gate.
  **A text that is a STEP file is a given module** (#993 stage 2, `modules::is_step`: its first
  token, past an optional byte-order mark and whitespace, is `ISO-10303-21;` — one test, which
  a host asks too), and so is a text the host found by an exchange file's name whatever it holds
  (`modules::Found::exchange`): never parsed, its `Module::text` empty (one byte of the virtual
  text, so no later module's spans move past a file of megabytes), no `root`, no `uses`, and
  what its file gave beside it in `Module::given` (`modules::Given`: the text's
  `modules::digest` — a fixed-key hash over the bytes, the same on every target — and length,
  and the solid the kernel read, a `model::Given`, or why none, and each part of a file of several), shared by every program
  linked from it.  `relink` hands the reading on (`link_from`'s `like`), so **an edit never
  reads the file again**, and a fresh link of a text read before on the thread finds it in a memo
  of the last four, by digest — the host's where it took one (`Found::digest`) — and length,
  the text neither hashed again nor compared.  The file's text is the host's: no program keeps
  it, and `Program::module_text` answers a Solvent module's alone.
  `given_bodies::an_edit_hands_the_reading_on` and
  `a_given_module_holds_its_file_beside_it` are the gates.
- **A given body** (#993 stage 2, `flatten/given.rs`).  A given module contributes one thing, the
  body its file gives, **named by the module's whole path** (`bracket`; `vendor.bracket` after
  `use vendor.bracket`), a name of the document's root where the document `use`s it (`Walk::new`
  puts it among `names` and `solid_names`), read through the one lookup wherever a solid's name
  is: `solid(bracket)`, `p in bracket` in a set's body, a body word's tool (`bracket cut pin`), a
  claim (`every q in part: q in bracket`), a reading at an instant (`bracket at(under: std.z)
  90deg`, a solid placed as `part at(under: …)` is: `Walk::read_of` takes a given module's path
  for a solid's though it is declared only after the walk,
  `given_bodies::a_given_body_is_read_at_an_instant`).  `solid({ p | p in bracket })` is the
  body `solid(bracket)` is ([sets.md](sets.md), one membership of a whole solid).  It defines nothing else: `use bracket (x)` is E101
  (`words::defines`); a file whose own top-level name is the path's head is E071
  (`program::words::given`).  **What is not read is not there**: `Lookup::raw` notes each read
  (`Lookup::stands`), and the solid is declared — `Sweep::Given` over the module's reading, its
  statement the document's `use`, built as `SolidDef::Given` — only once the walk has read it
  (`Walk::given_bodies`), one for each place it stands, however many files use it; so `use bracket` alone
  makes nothing and `part := solid(bracket)` one object (`model::objects`), the given body its
  stock.  **Never extended**: a body statement whose body is the given one (`drill cut
  bracket`, `x union bracket`, `x common bracket`, or the primitive they are written in) is E080
  where it is written, naming the body to make and the statement **as the author wrote it**,
  their own word and the given body renamed — `` `part := solid(bracket)`, then `drill bore
  part` `` for `drill bore bracket` over a word `x bore B` of their own, or, where it is read
  through a definition's formal, `` …, and give `part` where it is given `` — and nothing more of
  that read (no E106 for a formal's read inside the statement, known by where it is read and the
  body it reads, `Expansion::misplaced`: the body made of it is the one fix)
  (`program::solids::body_rule`,
  `given_bodies::a_given_body_refused_is_said_once_in_the_authors_words`).  **Where it stands** ([0.339]): where
  it is read, as a point's coordinates do.  The file's origin and axes are those of the innermost
  frame around the read — an `in f { … }` block's, `f` a frame or a datum of its own (`in f.top`),
  in whatever body it is written (`Program::frames`), then the one the instance stands in
  (`Scope::stands`), whose axes `std.x` is there — and the world's where there is none; a plane of
  `std`'s moves nothing.  A `ring`'s copy is the representative's turned about the ring's centre
  (`Stand::turns`, the outermost ring first; not a ring its frame is declared in, whose turn the
  frame has), and a mirrored instance's is its body's reflected, as its solids are.  So **each place
  it is read is a body of its own over the one B-rep** (`Lookup::stands`, `Sketch::stood`), named
  under the instance or the copy it is read in, so that an instance's binding shares it, and in an
  `in` block under the frame as `{place}#in[f].bracket` (`keys::stood`), which `vocab::public_path`
  shows as `{place}bracket`.  It rides on its frame (`Sketch::carriers`), a joint's among them.
  **Only a read by its own name places it**: one a formal was given is the caller's, and a set or a
  body made of it stands where it was made, as every solid does, so `S := { p | p in bracket }` at
  the root then `part := solid(S)` under `in f` is the body at the world.  Under a drawn plane,
  which has no origin and axes to stand a body by, the read is E106 where it is written, naming the
  plane (`given_bodies::a_given_body_stands_in_the_frame_it_is_read_in`,
  `a_given_body_in_a_ring_turns_with_its_copies`,
  `a_given_body_rides_its_frame_and_is_judged_there`, `a_placed_given_body_is_the_files_moved`,
  `a_given_body_under_a_drawn_plane_is_refused`).  Its lengths are the file's, carried to the document's unit by the model.  **A file
  the kernel refuses** is one E072 at the `use`, `` `bracket`: `` and the kernel's words
  (`Refusal`'s, `#n: …` where it names an entity);
  its name is still known to the flattener and still resolves, and nothing is declared for it.
  **What it leaves unmade** (`Walk::unmade_by_refusal`) is found by what the statements'
  references resolve to, never by how they are spelled: the refused path, every declaration a
  reference of which resolves to one (a body over it, a reading of it at an instant, a body over
  those, transitively), and every region solid whose probe's relation reads one (with its
  probe).  A reference resolving to one is quiet (`Expansion::quiet`, as a formal's whose
  argument named nothing, #253) and its statement is not stated, a declaration included — so no
  "no such entity" is made of it, and nothing reading it says more: one diagnostic.  What the
  statement says wrong of its own (`x := part.volume + nosuch`'s `nosuch`), and a name a scope
  cannot see (`point in part` in a definition's body), is said as it is with a readable file
  (`given_bodies::a_refused_file_leaves_unmade_only_what_is_made_of_it`).  Statements no text
  holds are numbered apart (`modules::GIVEN_STMTS`, `FOOT_STMTS`): a given body's declaration
  `GIVEN_STMTS` plus its place among those read, past every module's, a distance's foot's counting down
  from the top.
  A body over a body made of it, written under a
  posed frame, stands where a body over any root solid does, `part at(under: std.z) 90deg` is it
  turned, and the solid it sweeps about a line is swept.  **Edits**: it has no statement of its own, so a gesture
  over it is refused in words, the document untouched — deleting it names the statements reading
  it and the `use` (`edit::remove`, which counts it kept), rounding it names the body to make
  (`edit::add_rounds`), resizing, turning or drawing on it finds no statement or face to write —
  while the body made of it is rounded whole, cut or deleted, an edge picked between faces with
  no name to write refused rather than taken as the whole body; `retext` and `adopt` hold, and the
  outline has one row, the body (`edits_over_a_given_body_are_made_or_refused_in_words`).  The
  library's case is `rust/examples/given/bought_block.sv`, its file beside it, held by
  `every_example` and `the_librarys_case_drills_a_bought_block`; the same block changed, its top
  and its bore, is `altered_block.sv` (`the_librarys_case_alters_a_bought_block`).  **A given body is
  changed by the piece of space that changes** (#993), said by the sides of the faces round it and
  united or cut: a bore filled, widened or narrowed, a top raised or lowered, each to its closed form
  (`a_given_body_is_changed_by_the_piece_that_changes`); a piece is every place on those sides, two
  opposite holes alike (`a_piece_said_by_sides_is_every_place_on_them`).  `tests/given_bodies.rs` is the
  gate, the stage's own (`a_document_naming_a_file_exports_the_same_solid`) among it.
- **A file of several solids gives each by name** (#1610, `modules/assembly.rs`): an assembly, or
  loose solids.  `modules::Given::parts` lists every name within the module's in the file's order, a
  set before what is in it, and `flatten::given` holds each beside the module under its whole path as
  a document writes it (`gearbox.input.gear`, `gearbox.bolt[0]`), so the longest that is one is read,
  stands where it is read and is declared by the one rule a given body is.  **A name is the file's**:
  its occurrence's, or its product's where that is empty or Open CASCADE's label; made one the
  language can write (`modules::spelt`); already a path of the language's (`path_of`), that path, so
  what `--step-assembly` wrote reads back by the names it had; and of several alike, a copy each.  Two
  uses are told apart by their entities (`Component::uses`), never by their names.  **An index is
  read as part of its name before it is read as a block's copy** (`Lookup::given_part`), worked out in
  the scope it is written in, a nearer name hiding the file's.  **What is made waits for its read**:
  a part's B-rep is moved, and a set's united (`boolean::combined_known`, each part in the file's
  order), at the first `Given::body` and kept with the reading, so a file costs what is read of it;
  nothing else may ask for a set's (`Given::known` answers what is known), an E101 least of all
  (`Given::lacks`, `Given::beside`, which lists the names there are).  A set that makes no one body is
  E072 where it is read, naming the part that would not join.  Each has a digest of its own, the
  file's and its path's (`assembly::named`), since bodies are kept by it.  `report::given_parts` is the
  list a reader is given (`--where gearbox`, `givenParts`), of the file and not of the drawing.
  `tests/given_parts.rs` is the gate.
- **`port` is retired** (issue #47, item 1).  Everything an instance makes is reached by its dotted
  name (`five.s[0].p1`).  The **computed point** is `p := point(x: xexpr, y: yexpr)`
  (`Decl::computed`), refused on the sheet by the flattener and compiled to two tapes when traced.
  `port` and `ellipse` are names like any other ([0.395], #76).  Aliasing is untouched: it is argument
  passing (`bind_instance`).
- **A class stands on a relation and on an instance, and `display: none` hides** (Solvent §13.2).
  `Relation::class` is parsed in both trailing-clause loops (a chain's and a lone relation's, before
  `at`) into `Constraint::class`, through `io::dumps`, `from_json`, `graft` and `write_relation`,
  and **not** in the binding's record.  `callout::style_of` resolves `.dimension` (`.reference` for
  a claim), and `layout` skips one not `shown()`. `Instance::class` (`Stamps::class`) is stamped
  **over** each emitted declaration's and relation's own (`stamp_scope_plane`), the way `in` is.
  `Style::display` is `display: none | inline | geometry` (`style::Display`): `shown()` is what an
  entity asks, `dimensioned()` what `callout::layout` asks; `geometry` is drawn but never
  dimensioned (`style .phantom { …; display: geometry }`).  `svg::render` and `paint.ts` skip what
  is not shown, and every point is drawn under the implicit class `.point`
  (`EntKind::implicit_class`, `styleNamed('point')`).  The idiom for a dense drawing is `style
  .dimension { display: none }` and `class shown` on the few to draw.
- **A declaration need not name its children** (Solvent §6.1, §6.2).  `l := line` mints two points,
  `c := circle` one, `a := arc` three; a child slot may hold a `hint(…)` instead of a reference
  (`alt_a := line(A, hint((15, 5)))`).  `Decl::children` is `Vec<Vec<Kid>>` — a name *or* a
  seed; "anonymous and unseeded" is an *empty slot*: an **implicit child**, minted by
  `program::build` (`(l1 := line) -> (l2 := line)` is three points).  E103 refuses only a list with
  *more* children than slots.  A joint threads a *name*, so a seeded slot reads as unfilled there;
  where neither side names it, `thread` mints the earlier-built side's dotted boundary (`l1.p2`),
  refusing only a name-link whose kind has no boundary field.
  **The dotted path is the name.**  `program::build` mints an anonymous child *with* `l.p1`, binds
  it in `map.names`, and records it against the parent's statement, so it resolves, constrains,
  drags, picks and survives re-elaboration (`Document.entity`).  Its seed lives in the *parent's*
  statement, so `commit_seeds` splices inside `Kid::Hint`'s spans — and where the source wrote no
  list, writes the whole argument list at `hint_span` in one edit (two splices at one offset race).
  **The element's own name is optional too**: `line`, `line(p1, p2)`, `circle hint(r: 25)` and
  `arc(center: c)` are anonymous forms, and a name is written *before* the value (`l := line(p1,
  p2)`), never after the keyword. An anonymous declaration carries a `Decl::name` key the source
  cannot write — `#a` and its keyword's offset — with an **empty span where `name := ` would go**
  (`hint_span`'s idiom); in a chain `Decl::mint_close` says where the `)` of `(name := …)` goes.
  **A name is three questions, each known where the name is minted — never sniffed back out of the
  characters**: does it **resolve**, does the source **call the thing that** (shown, selected by),
  and may a statement be **written** with it.  `Decl::name` is a **`DeclName`** fusing the answer:
  `Written(Name)` (`l0`, `s1.p0`), `Copy(Name)` (`#3.0.p`, a block copy) and `Key(Name)` (`#a41`);
  accessors `key()`, `shown()`, `written()`, `span()`.  Stamped by the parser and by **the
  flattener, which knows whether a prefix is an instance's name or a block's id** (`InBlock::copies`,
  `DeclName::prefixed`).  `SourceMap::bind` (vocabulary `DeclName::named`) files each name into
  `by_name` always, `names` when `shown()`, `writable` when `writable()`.  So `map.names` is "what
  the source calls the thing" (`name_of` is `names.first()`); `writable_name` is `edit::reconcile`'s
  gate, refusing a gesture on a block copy *with the cause*.  `syntax::hidden` survives only for a
  thread-filled slot's `Kid::Ref`.
  The key (what a corner welds by, what `res` resolves) must never reach the source: `write_decl`
  omits it, `commit_seeds` leaves a thread-filled slot *empty* — forcing labels on kept children
  after a gap (`decl_args`) — and diagnostics spell the kind.
  `edit::reconcile` **mints on demand**: when an appended statement must reference an anonymous
  element (a constraint, a gauge on a fixed point — `held_refs` is the one walk `gauges` shares, and
  passes by the hidden point a set is read at, `SourceMap::probes`, which no gauge says), a
  real name is spliced in at that empty span, **every entity the statement made** renamed with it (a
  child by the path `program::child_names` gives its *position*) and `bind`ed `Named::Written`.
  `SourceMap::ents_made_by` (build order) is shared by `commit_seeds` and `reconcile`.  The guards
  are one question, "does the source call this anything": named, no root statement to name it on
  (refused with the cause), named since the map was made, or mint.  Insertions racing for one offset
  are ordered by `splice`'s stable sort, so reconcile pushes appends before flags before names;
  `tests/anonymous.rs` is the gate.
  Where an unseeded point *starts* (an implicit child, `a := point` with no `hint(…)`) is
  `program::scatter`, an implementation choice the spec must not carry — never the origin (a
  zero-length line, a `distance` at a stationary point), and minted points may not pile up or seed
  a self-crossing contour (a collapsed side satisfies every direction constraint).  `scatter` walks
  the bearing a fixed irrational step per minted point in creation order (a chain's traversal
  order: a simple polygon).  A contour scattered at the size of a unit whose stated sides are
  thirty no longer collapses one on the way: the direction rows read unit directions (#479,
  [solver.md](solver.md)).
  "No clause" is the empty `hint_span` (a lifted declaration has `None`), and `commit_seeds` writes
  the solved pose in as the clause.  A component's points take the same clause; `gear.sv` /
  `gear_trace.sv` state theirs (else a flank's first step can reach the mirror branch).
- **Presentation is a separate statement from what the drawing is** (`style.rs`, Solvent §13.2).
  A declaration carries a **class** (`datum := line(o, q) class construction`) and a drawing's
  `style .NAME { dash: 7 4; width: 0.5; color: #888888 }` says what a class looks like.
  **No algorithm in the core consults a class**.  `construction` is a class, not a word:
  `style .construction { dash: 7 4 }` is the one rule in `style::base()`, which a drawing may
  override.  **The core resolves and the front end strokes**: `paint.ts` reads `ent.style` (dash,
  width, colour) and knows what a class is nowhere; `app/edit.ts`'s toggle sets and clears the
  *name*.  A sheet's lengths are **screen pixels**, never world units.  An unmatched class is not
  a diagnostic (no rule, as in CSS).  The cascade is **two layers, not one interleaved pass**: the
  whole base sheet under the whole document's, each in written order, so a document beats what
  ships whichever class it is written on.  A base rule states only what its class **adds**
  (`.reference` is the lighter ink only; a reference dimension is `class dimension reference`).
  A value the sheet cannot read (`color:` with nothing after it) is **refused** by the drawing's
  parser, as an unknown property is.  A model's parser refuses `style`, `view`, `section` and
  `dimensions` once each, stepping over the braces (`drawings_own`,
  `style::a_drawings_statement_is_refused_in_a_model`).  `Sketch::style_epoch` is bumped by the
  one write path (`set_class`, `set_sheet`) so a binding may cache against it.  JSON writes and
  reads `"class"`; an entity with a `"construction"` key, from before there were classes, is refused
  by name ([0.393], #76; `style::an_entity_with_the_old_construction_key_is_refused`).

- **A chain is a named traversal** (§6.6; issue #49, item 3). `profile := line -> … -> close`
  records a `NamedChain` beside the usual desugared declarations and constraints. The flattener
  scopes the binding and its links like ordinary component members; edges stay `boss.ab`, the
  grouping is `boss.profile`. Closed traversals build ordinary faces and can be swept directly.
  Open traversals retain their ordered references for `face(trail, -> close)` and are refused
  as direct sweep sections. All geometry validation stays in the existing face/solid code.
  Source edits preserve the expression; deleting its geometry is refused under the existing
  chain rule. Canonical flat printing refuses named chains atomically and retains source,
  as it does for components. `tests/solid_lang.rs` and the browser binding test cover this.
  `repeat e in CHAIN { … }` (and `cycle e in`, refused on an open chain) makes a copy per link,
  `e` an alias to that link in each copy (`#<id>.<k>.e`); the count is the chain's, so the block
  is set aside where it stands and expanded once the chain resolves (`flatten::expand_pending`),
  a curve of it that is itself set aside — a spline through a chain's corners, or over a point named
  after it — made first (`Walk::curves_waiting`, #1717),
  through instances and group formals alike. `tests/chain_edges.rs` is the gate.
  **A block walks a face too** (#243 L8, [0.113]): `repeat e in f` over a face by name or a
  `face` formal runs its loop (`flatten::resolve::face_walk`) — a closed chain it is made of or
  the edges it names, each `e` an alias as above, or for a face of corners the straight run from
  each corner to the next (`Link::Run`), a hidden `.closure` line keyed under the face
  (`{face}#run{k}`, `keys::run`), drawn once whatever walks it, so its corners read as the face's
  geometry and not a copy's.  Holes, an anonymous corner, a trimmed stretch and corners beside
  edges are E080 at the reference.  **Walks run in step**: `cycle (ea, eb) in (a, b)`
  (`EdgesOf::zip`, `words::over_walks`) resolves every walk before it expands, copy `k` aliasing
  link `k` of each; different lengths are E080 naming what each walk stands for (a word's formal
  names it only as the word's own), a `cycle` over an open one E103.  **A face of a block's
  copies**: a face's item naming nothing as it stands, whose copies `e[0]`, `e[1]`, … exist, is
  spliced into them in order (`flatten::resolve::faces_of_copies`, before references resolve),
  and each such edge names its swept face `side[k]` (`program::solids::faces::boundary_name`
  spells a copy's public path).  `tests/correspondence.rs` is the gate.  **So wherever a list of
  names stands** ([0.238], `Walk::copies_of`): a spline's control points, a sheet's curves
  (`flatten::sheets`), and past a block's instances, `spline(a.s)` for `a[0].s`, …
  (`sheets_over_curves::a_sheet_over_a_blocks_copies_is_the_sheet_written_out`,
  `sheets_over_curves::a_spline_over_an_instances_copies`).  **A face carried
  whole** (`sec := prof mapped(…) in n`, #357) is such a block that makes no copies
  (`Block::image`): see `solids.md`.  **A frame carried** (`n := base at τ`, #366,
  [0.138]) is a declaration of kind `Frame` the parser marks (`Decl::carried`,
  `statements::carried_frame`: `at:`, and `under:` and `seen_from:` if given, read as a carried
  point's arguments) and the flattener writes out where it walks the body (`flatten::carried`), so
  the source keeps and prints the one statement (`print::write_decl`); see
  [frames.md](frames.md).
  **A block runs over a list** ([0.193]): `holes := [(a, b), (c, d)]` is parsed
  (`statements::list_items`) into the `GroupDecl` a group is, its items labelled by place, `0`,
  `1`, … (`syntax::is_list`), a vector item a group of `x`, `y`[, `z`] — so a list is worked out,
  imported, nested in a group and read in a definition's body by the group machinery, its numbers
  in the value table as `holes.0.x`, and the printer writes it back in brackets.  `repeat h in
  holes` is parsed as a walk is; `flatten::lists::list_of` tells it from one where the block is
  walked, by whether the name's members in the numbers in force are a list's, and a list written
  in place (`Block::items`) is worked out there.  Either is expanded where it stands, never set
  aside: copy `k` binds the item's numbers under the copy's name for it (`h`, `h.x`) as it binds
  its index, and an item with members is a group by that name (`#<id>.<k>.h`), handed on whole.
  **An empty list is a list** (#1851): numbered members alone would leave no trace of one, so
  `statements::list_members` gives it the one member `#empty` (`syntax::NO_ITEMS`), a number like
  any other, which goes wherever a group's numbers go — a formal, an import, a name for the group,
  an item holding the list — and `lists::named` reads as no items: a block over it makes no copies,
  a `cycle` as `cycle 0`.  It hides a list of its name further out, as any name does (#1865), is
  printed back `[]`, is no value published (`named_values` keeps no name with a `#`), is named in
  nothing said (`unbound_read` offers only a member a source can write), and an empty group, `{}`,
  is still no list (E103).  Gates: `lists::an_empty_list_makes_no_copies`,
  `lists::a_list_of_lists_some_empty`, `lists::an_empty_list_hides_one_further_out`,
  `lists::an_empty_list_is_a_list_and_nothing_else`,
  `lists::an_empty_list_is_never_named_by_its_mark`.
  **A vector held by its name** ([0.238], `lists::whole_vector`): `fix(q) p`, `q` a name whose
  members in force are `x`, `y`[, `z`] and nothing else, is `fix((q.x, q.y)) p`, and `p := fix(q)
  point` is the declaration held (`syntax::words::prefix_word` admits `fix`).  Gate:
  `lists::a_whole_item_is_a_place`.
  **A list written in place may name what is drawn** (#882, [0.211]): where its first item is a
  name no value in force answers to (`lists::is_value`), every item is a name
  (`lists::Items::Names`) and copy `k`'s name is an alias to item `k` read in the block's scope
  (`Link::Edge`, `#<id>.<k>.e`), as a walk's is to its link — expanded where it stands, since an
  alias resolves with every other; a name that names nothing is said at the item once every
  alias is known (`Walk::listed_names`), whether or not a copy reads it.  A value among names, or
  a name among values, is E103 at the item saying the items are all one or the other.  **A
  defined list of names** (`ends := [box.near, box.far]`) is a group whose members are
  references, so aliases (`alias_keys`; E103 where one names nothing, `check_bindings`):
  `repeat e in ends` finds no numbers under it, is set aside as a walk is, and `resolve::listed_links` runs it
  over `ends.0`, `ends.1`, … by absolute name, closed (a `cycle` runs over it).  A list's last
  item is a reference as the others are (`inst_arg` ends a bare one at `]`).
  `tests/lists.rs` is the gate.

## The laws

What the language promises of every document, whatever is in it (#61 §3).  Each is held over the
documents of `rust/examples/` by `tests/guarantees.rs` and `tests/spelling.rs`, the heavy ones in the
slow tier; a new document joins by being there.

- **A document is a set of statements** (P2, [0.278]): with the statements of every body shuffled —
  the document's, its components', its blocks', its sets' and its modules' — it says the same
  diagnostics, holds the same entities and stated relations (the hidden points a solid reads a set
  at apart), each by the same names, starts at the same seeds, has the same
  freedoms and surpluses, and solves to the same drawing.  Two passes read a body in an order of
  their own: `flatten/above.rs` walks a statement after the sets, chains and paths it is walked
  over, and `program/ordered.rs` puts a flat statement after what its build needs made
  (`Needs::Drawing`), or, in a traced body, after everything it reads (`Needs::Traced`).  Both
  leave a body that reads only what is above it as written.  **A new construct whose build looks
  another statement up is given its arm there**; it never says "declare it first".  And what a
  name *is* is asked of every statement of the body, not of those walked so far: `up: down` is the
  axis `down` declared below it, not the direction word (`Walk::directions`).  A list of rows
  is not read by position: a development's `f` and `g` are told apart by what the rows say
  (`development_body`), not by which is first.
  *The exception*: where an unseeded point starts is its creation order's (`program::scatter`,
  `SourceMap::unseeded`), and so may be the branch found from it.  The gate carries that document's
  starts across before it compares solutions, **and solves every other from its own start**, as
  whoever wrote it in that order would see it solved; one whose unseeded points leave several answers
  open (`SEVERAL`) is held to how it reads and not to its solve.  Nor is where it stops held of a
  drawing that both moves and holds a surplus (`bennett.sv`): which row is set aside on the way
  follows their order, and with it where along the motion the search stops.
- **A definition may stand anywhere in its file** (P2): the document's components, relation words,
  interfaces and `use` lines written below everything else and the other way up, it draws the same
  drawing (`spelling::a_definition_may_stand_anywhere`).  *Not promised of a drawing* (`.svd`), whose
  later rule overrides an earlier one ([solvent-drawing.md](../solvent-drawing.md)).
- **A name means what it names, and nothing else** (#1580): every name a document gives, written as
  another that nobody uses and that sorts the other way about, it draws the same drawing, each thing
  by its new name (`spelling::a_document_draws_the_same_under_other_names`).  So nothing in the
  elaborator, the solve or the diagnosis turns on how a name is spelt or where it sorts.  Left as they
  are: the language's own words and those a module the document reads writes too, which may be the
  module's.
- **A statement printed is the statement**: each one the printer writes (`write_stmt_to`), written over
  the text it was read from, says and draws the same
  (`spelling::a_document_printed_is_the_document`).
- **A solve written back is the drawing solved** (§4.3): `commit_seeds` changes seeds and nothing
  the document states; the text it gives solves to where the drawing stood, committing it again
  unmoved changes nothing past round-off, and the text of a statement more than one instance path
  reaches is untouched.  So a point nothing seeds is recorded even at the origin (left bare it
  would start scattered), and an argument list whose names a corner round took for its corner is
  the author's still, never written over with a pose.  A driving deflection is solved to the
  accuracy of the mesh laid out where the solve starts, so its document is held to the rest.
  `tests/anonymous.rs`, `tests/seeds.rs`, `tests/make_component.rs` and `tests/open_joint.rs` hold
  the cases.
- **A drag let go is kept, or said not to be** (#61 §3): the source its release writes, read again
  and solved, stands where the drawing was left, or the release says what does not
  (`edit::let_go`; the rule is [app.md](app.md)'s).
- **A hint states nothing** (P3): with every seed moved, a document states the same relations of
  the same entities.  A hint chooses among solutions and never what they are.  (How many copies a
  round over a body's faces makes is the solution's: one for each pair that meets there.)  *The exception*: a
  driving deflection is read over a mesh of the start, so a start whose solid gives no reading is
  refused (`the solve cannot read the deflection`), and there a hint decides more than it should.
