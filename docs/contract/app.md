# Documents, edits and the app

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `edit.rs`,
`io.rs`, `overview/`, `callout.rs`, or `web/src/app/`. An issue number (#n) or a spec version
([0.n], see the [language changelog](../solvent-changelog.md)) says where a rule came from.

- **The document is the Solvent source (`gear.sv`, `syntax.rs`, `program.rs`, `edit.rs`).**  The
  drawing is what elaborating it produces; *every* edit is a **splice** of the text somebody
  wrote and **never a reprint** (which would flatten components and drop comments).
  `edit.rs` is the whole of it: `commit_seeds` (a solve), `reconcile` (a gesture), `remove`,
  `set_dimension`, `add_point`/`add_entity`/`add_relation`, and `mint` for a name.  Three edit
  classes, and **the core says which — the front end never guesses**: `Structural`, `Numeric`
  (only numbers a solve may move, so a compiled plan survives), `None`.  Writeback is one
  lexical rule: *a seed is writable iff it is inside a `hint(…)` clause, is a literal and not an
  expression, and is reached by exactly one instance path.*  A literal with a unit is written
  back in it (#135, `edit::seed_literal`: `100mm` moved is `50.8mm`, `1' 6"` in inches, in a
  document of any unit), and one the solve did not move keeps its spelling (`3/16"`); an
  unknown's `hint(…)` and a slot's alike.  `Decl::hint_span` carries where the
  clause *is* or — empty — where it *would go*; `commit_seeds` splices each seed in place when
  all have spans, else writes the whole clause there; a decl seeded by *place* is skipped.  A
  statement in one of the document's own components is written back when everything it made
  shares **one instance path** with no block copy on it (`edit::one_path`), and only by splicing
  a seed the definition already writes — no clause is written into a definition, so the Rect
  tool's bare `Rectangle` stays bare; drawn twice, it is two poses of one statement and left
  alone.
  **What a drag moved is kept, or said not to be** (`edit::let_go`, #61): the point is dragged
  whatever drew it and the drawing stays where it was left; the release writes the seeds back and
  gives in `Edit::unkept` the one sentence for what reading the source again would not bring
  back, naming the statement as the source does: a number that moved since the press
  (`gcs_elab_take_hold`), that no seed records, and that `diagnose::movable` still finds free with
  every recorded number held.  A copy that follows a written point is therefore kept, and nothing
  is said.  Failing one, it is a contact that starts elsewhere when read: each that moved is
  started where `constraints::seed_param` puts it and the drawing solved from there.  *Not seen*:
  another discrete solution reached any other way.  The core words the sentence; the page shows it
  (`syncSeeds`).  `tests/let_go.rs` holds the cases and
  `guarantees::a_drag_let_go_is_kept_or_said_not_to_be` the law.
  **What is drawn in a plane is written in its block** (`edit::appending`, the one place an
  appended statement is written): a run of declarations in one plane is `in P { … }`, each
  without the clause the block says once, the relations appended among them inside it; a run
  starting in the plane of the `in` block the document ends with goes on in that block, indented
  as its last statement is; a statement in no plane or another closes it
  (`what_is_drawn_in_a_plane_is_written_in_its_block`).
  `reconcile` and `retext` **apply themselves to the `Elaborated` and do not rebuild the
  drawing** (that would invalidate a half-finished tool's proxies).  `retext` re-parses (same
  ids); `adopt` extends the map onto new statements.  `reconcile` reads only the *append* (past
  the map's high-water mark), but for what a plane owns and no gesture draws: its origin, and
  its normal, which `o.plane.normal` mints after every axis a statement made
  (`a_normal_read_writes_nothing_back`).  So a reconcile after a plain solve writes seeds and
  nothing structural, and the text it leaves elaborates to the parameters the drawing holds —
  which the page's workers rely on, reading that text and writing the page's values over it
  (`set_x` refuses a vector of another length).  It cannot follow a **renumbering**, so
  deletion is `edit::remove` and not `graft::without`.
- Deletion, copy and paste are one rebuild walk (`graft`): every surviving entity is
  renumbered into the destination and every reference follows, and a constraint comes along
  exactly when all its entities did.  `without` keeps what is not deleted, `copy` keeps the
  selection (so a clipboard is an ordinary sketch document), `paste` grafts one sketch onto
  another at an offset, and a drag's `Part` is the same walk.  **The document's file is its source**
  (#6; `web/src/app/files.ts`): Save writes `view.source` as `sketch.sv` (a draft as typed, a
  project's file under its name), Open reads a `.sv`, and the JSON of a sketch — which holds no
  comment, component or curve family — is only imported, never written by the app: one relating
  something to a curve is refused saying the file never held it (`io::ref_from_json`).  **The JSON
  writer is the tests'** (`io::dumps`, FFI `gcs_sketch_to_json`, `web/src/test/saved.ts`), and kept
  for being independent of the printer: two sketches compared by their source both go through it, and
  a field it dropped would be missed in neither.  No module of the page reaches it
  (`the app writes no JSON of a sketch`).
  - **The walk's answer is a `Renumbering`**: each source entity to the one it became, each
    stated constraint to its copy, and what was made in the order it was made.  `rebuild` (a
    sketch of its own: the source's unit, presentation and root choices) and `graft_onto` (added
    to a document, in that document's unit, onto the planes it already has) say which they
    are; the destination's being empty says nothing, so a paste into a new document stays a
    paste (`a_paste_into_an_empty_document_lands_in_its_unit`).  `Part` pairs the two sketches'
    points, entities and numbers from it — a constraint's own unknowns by the constraint table,
    whatever kinds it names (`a_part_pairs_a_contacts_place_on_a_traced_body`).
  - **A traced curve is pasted as text** (`edit::copy`, `edit::paste`): a curve a component traces
    is a statement calling that component, so a copy that has one carries, beside the figure, a
    document of the definitions it is written over (`Clip::source`) — the component, and every
    component, word, number, set and `use` its text reads, nothing else — and the paste is an edit
    of the program, not a graft of the page's sketch: the definitions the document lacks, then
    the figure as `reconcile` writes any new geometry.  A definition the document has **word for
    word, over the same things**, is the one called; a name it uses for something else is left
    alone and the newcomer takes another, wherever it is read.  The copy stands alone: what a
    drawn instance left to the drawing is the number it stood at.  **The paste is held to the
    figure**: every pasted curve is read against the one copied, scaled between the units, and
    one that does not come out the same is refused.  Numbers handed to the call are converted;
    a definition's text is read again in the unit it lands in, and where that changes the figure
    each expression that comes to a plain number is given the unit it was read in, if the figure
    stands with it so in a document of its own unit and every expression still comes to what it
    was or to a length (`edit/paste.rs`, `stated`), so `angle(45)` and the 2 of `t / 2`
    are kept from being lengths.  A curve no call says apart from its drawing (a free curve,
    an envelope, a followed point) is left out of the copy and counted (`Clip::left`), and a cut
    does not take it.  `tests/paste_curves.rs` is the gate, and `app.test.ts`'s `a traced curve is
    pasted with the component it is traced by, into another unit too`.
  - **What a value refers to is the value's own to say**: each kind the walk copies whole has a
    `remapped` beside it (`FaceE`, `SolidDef`, `MotionDef`, `Held`, `CurveE`, `Constraint`, …),
    naming every field, `None` where something it cannot be without did not come along (`Held`
    degrades to `Held::Not` instead).  A new field stops the build there until it is decided;
    a new flag on a constraint travels unless `Constraint::remapped` says otherwise.  Every
    field of `Sketch` is named in `graft`'s ledger — carried by a step, minted again by the
    destination, or left behind and said so — so a new one stops the build there too.
  - A rebuild that removes nothing keeps every entity where it was, every stated constraint
    and every picture, in every document of the corpus
    (`rebuild::keeps_everything`, asked of each by `every_example`).  What a removal takes with it reaches
    the removed entity through `Sketch::children`, or through one of the four things the walk
    reads that `children` does not list — a face's plane, a curve's trim, a laid rail's panel and
    home, a region term's set probe (`what_a_removal_takes_is_what_depends_on_it`); `copy` walks
    `children` alone, so closing one of those is a change to `children`, and a `Part` walks
    `graft::Made`, which lists the third (solver.md).
  - **Copying the model never mints a row** (#831): the walk copies entities and their fields —
    every field of a `Chart`, an `ArcE` and a `CircleE` named with no `..`, so a new one stops the
    build until it is decided — and each number held as the source holds it (a point held in one
    coordinate alone).  It makes no row itself: each entity comes through the constructor that
    derives its rows (`Sketch::derive`), in the elaborator's order so a stated row keeps its id,
    a plane's axes along drawn lines once the stated rows are in, and once the copy is whole every
    owner's rows are derived (`Sketch::derive_all`, solver.md).  So nothing recognises a row by its
    shape to carry a fact across, and a fact is lost only if its field is.  The JSON reader is the
    same: it reads entities and their fields (a plane's `"at"`, `"square"`, `"along"`,
    `"stands_at"`, an arc's or a circle's `"round"`, a point's `"held"`) and derives at its end.  Gates: a rebuild that removes nothing, and the JSON of every
    document it carries, keep the source's freedoms and rank and its intrinsic rows by owner and
    kind, in every document of the corpus but where the ledger leaves something behind on purpose
    (a row the source alone carries, a carried station, a declared unknown), which keeps its rows
    (`rebuild::keeps_every_freedom`, asked of each by `every_example`); a part's stored rows of every owner are those `rows_of`
    derives from it (`a_part_keeps_its_owners_rows`); the fields come back from JSON
    (`a_documents_structure_survives_its_json`).
- **Delete takes everything selected** that has a statement of its own (`edit::remove`): what a
  relation's use of a word made — the private line `m flush(d) n` draws — goes with that relation,
  as any row of it does (#108, `remove::used_by`, `deleting_what_a_word_made_takes_the_statement`);
  what a component or a block made stays, counted in `Edit::kept`, and the rest goes — so a band swept
  over the drawing that also caught `std`'s datums deletes the drawing, and the status line says
  what stayed.  Refused, saying why, only when nothing would go.  The key and Edit ▸ Delete are
  one function (`main.ts`'s `deleteSelection`): the focused constraint, else the drawing's
  selection, the solids or the picture.  Gate:
  `deleting_beside_what_a_component_made_takes_the_rest`, and the app test beside it.
- **Space selects nothing** (`SketchView.selectNone`): the drawing's selection, the solids and the
  picture let go, and with them the focused constraint (`onSelect` drops it); the tool stays down,
  an edge tool's number put away.  Gate: `app.test.ts`'s Space test.
- **Make component** (`edit::make_component`; FFI `gcs_elab_make_component`,
  `Document.makeComponent`; the Component button `⇧G`, and Insert ▸ Component… to name it) is
  the selection's statements moved, **as written**, into `component Part(…) { … }` and one
  `part0 := Part(…)` standing where the first was — a splice, comments kept, held to the
  elaborator (an error the document did not have refuses it in its words).  What moves is the
  root statement each selected thing came from (an instance or a block whole, by its path's
  first step), then every relation — and every anonymous declaration, the `line(o, q)` one is
  written over — whose root names all moved (`remove`'s rule).  A line moves whole or not at
  all (a chain, a `;`); an `in P { … }` block's run is an `in` block inside the definition, and
  the block goes when nothing in it stays.  **What the moved text reads from outside is a formal
  of the name it had**, so the text reads unchanged: a declaration by its kind, an instance or
  group as `group`, a value by label typed by its dimension (`Length`, `Angle`, else `Scalar`);
  a module's datum has no bare name, so `std.front` is handed in as `front` and rewritten.
  **What stays outside names what moved through the instance** (`part0.a`), found by
  `syntax::name_uses`, the lexer's own reading of a text's names.  What a module made stays,
  counted in `Edit::kept`; `names` are the component and the instance, and the app carries the
  selection across by them.  `tests/make_component.rs` and `app.test.ts` are the gates.

- **A gesture writes a solid** (#162 F0): `edit::add_face`, `add_solid` (`SolidSweep`, extents
  as text into `Arg::Dim`, mixtures refused by the parser's own `sweep_of`) and `add_body_word`
  append over names (FFI `gcs_elab_add_face`/`_solid`/`_body_word`, `Document.addFace`/
  `addSolid`/`addBodyWord`), each **held to the elaborator before it is handed back**
  (`append_checked`: an error inside the appended text refuses the edit in its words; one
  elsewhere was there before the gesture).  A body word written is named in the file's `use
  std.solids` ([0.206], `edit::append::imported`: grown, or a line of its own).  A hole loop that
  is not one circle is written as a
  face first: **a face is a hole as it stands** (`holes: h`, its outer loop; one holed itself is
  E080).  `edit::remove` dooms a body word or a sweep naming a gone solid.
  Fresh names pass every bound name (`taken_names`).  `tests/edit_solids.rs` is the gate.
  **The region under the cursor** is `overview::region::region_at` (FFI `gcs_elab_region_json`,
  `Document.regionAt`): the graph of a plane's drawn edges joined **by shared point identity**
  (what a face's walk accepts), dangling edges pruned, faces walked turning least right; the
  smallest bounded loop holding the place is the outer, other pieces' outlines inside it (not
  inside one another) its holes; a loop along an edge twice is refused.  `region::written` names
  it by the source.  `tests/regions.rs` is the gate.
- **Extrude** (#162 F2): the `extrude` tool (`u`) washes the region under the pointer
  (`SketchView.hoverRegion`, `regionAt`) and a click writes the face, the solid at a round default
  depth (`set_off`) and — with a body selected — `union`, or with ⌥ `cut`, or with ⌥⇧ a through
  prism + `cut`, as one splice and one undo step (`edit::extrude`).  **[0.199]** Every solid a
  gesture writes is spelled by the canonical printer (`syntax/print.rs::solid_word`, `sweep_text`,
  #737) as a word of `std.solids` — `solid(std.solids.Prism(f, from: -d, to: 0))`,
  `solid(std.solids.Through(f))`, `solid(std.solids.Revolution(f, about: ax))` — and a motion's
  sweep as its set, so a gesture splices the language's own spelling and never a retired label.  The
  new solid is then **sized** (`SketchView.liveExtent`, carried across an edit by the solid's name):
  typed in the number box at its arrow (`dimbox`'s `NumberBox`, which dimensions use too) or dragged
  by the arrow the eye sees along its face's normal (`workspace::extrude_handle`, no tip seen down
  the normal; `extent_at` reading the drag).  **Which way it runs is the core's** (`model::Way`:
  behind, `from: -d, to: 0`; front, `from: 0, to: d`; both, `from: -d/2, to: d/2`, ⇧): the drag
  previews by `Sketch::set_prism(i, way, d)`, which bumps `shape_epoch` (the box re-cuts objects on
  it, gesture or no), and writes once at release through `edit::set_sweep` with
  `SolidSweep::thick(way, text)` (the word's arguments replaced, `checked` as every gesture edit),
  taken without an undo push so it joins the click's step.  `tests/extrude.rs` is the gate.
  **A solid is sized again** by a double-click on it (F6, `extent.ts::sizeAgain`): the prism or the
  revolution clicked, or the operand of a body the face is named through (`body.boss.far`), opened
  at the size it has with the same arrow and number, and closed by a press elsewhere.  The splice
  is `set_sweep`'s or `set_turn`'s, tried first, so what the core would refuse to rewrite is said
  before anything is dragged; its first size is an undo step of its own, and one left at the size
  it had keeps its text, an expression included.  An extrusion whose ends no one thickness says
  (`from: -5, to: 2`) opens at the end the click is nearer (`workspace::prism_end_at`, `LiveExtent`
  kind `end`): that end alone is dragged (`Sketch::set_prism_end`, never onto the other or past it)
  and written (`set_sweep` given one end), the other keeping its text.  A turn that starts off its
  face (`from: 10deg, to: 60deg`) opens so too (`workspace::turn_end_at`, the nearer round its axis;
  kind `turn-end`; `Sketch::set_turn_end`, `edit::set_turn_end`), and one whose end is then written
  at its face goes on by the one number it has.  A closed part's object opens the part instead.
- **Revolve** (#162 F3): `Revolution`'s `about:` takes an **axis** lying in the face's plane as well
  as a line drawn there (`SolidDef::Revolve::axis` an `EntRef`; every reader goes through
  `Sketch::revolve_axis`, the axis in the profile plane's coordinates, `None` off the plane, within
  `AXIS_IN_PLANE`).  `build_solid` judges only what it can (`axis_may_lie_in`: the plane's own axes
  pass; an axis and plane wholly held are read now).  A line or an axis off the plane makes the
  region the set says ([0.341], sets.md), and one held square to it is E081 (`square_to`); one the
  solve places is judged where evaluated.  The `revolve` tool (`q`) washes a region; its click waits
  (`SketchView.pendingRevolve`) for a click on a line or axis (lit under the pointer), or takes one
  already selected, and writes face, `solid(std.solids.Revolution(f, about: …))` (a whole turn) and
  with a body `union` (⌥ `cut`) as one splice (`edit::revolve`, shared with `extrude` by
  `region_solid`).  Its turn is sized as an extrusion's thickness (`LiveExtent` kind `turn`, signed
  degrees, negative `cw`): the arc its profile's middle turns through (`workspace::turn_handle`, no
  tip seen along the turning plane), dragged by `turn_at` (the whole turns nearest the last, so back
  past the start turns it the other way).  Signed degrees end to end, read once by `model::turn_of`
  (sense, and a whole turn as no interval; a partial one `to: θ`, a `cw` one `from: -θ, to: 0deg`):
  previewed by `Sketch::set_turn`, written by `edit::set_turn` (the statement's own `about:` kept;
  an expression written whole the way it already turns — the elaborated solid's sense, what its
  ends evaluated to, never their text, #747, elaborated again where the ABI has taken the sketch; a
  turn off its face, built as a region, takes a number but sends an expression to where it is
  written).
  `tests/revolve.rs` is the gate.
- **Sweep** (#243 L10): the `sweep` tool (`⇧W`) washes a region; its first click waits
  (`SketchView.pendingSweep`) for a click on the path, and the two write the face, `along :=
  std.stations.Along(route, up: std.z)`, `param s: Scalar over (0, 3)` — the path's own interval, the
  document's own such parameter read again where its root declares one — and `solid({ p | some s: p
  in f0 at(under: along.f) s })`, with a body `union` (⌥ `cut`), as one splice (`edit::sweep`).
  **The path** is the curve clicked, or every line and arc that goes on from the one clicked along
  one tangent, as long as one alone does: the chain the document names over them, else one written,
  `route := l0 -> k1 -> l2`.  **The home** is the end or the joint of the path the section's plane
  crosses, the nearest the section, so a section need not stand on the path and either end will do.
  Refused with why, the section still chosen: a path that closes, a section's plane that crosses it at
  no end or runs along it, and what the solid itself is refused for.  `tests/sweep_tool.rs` is the
  gate, and `app.test.ts`'s Sweep test.
- **Loft** (#243 L10): the `loft` tool (`⇧U`) washes a region; its first click waits
  (`SketchView.pendingLoft`) for a click in the region to loft it to, and the two write a face over
  each one's corners, `face(a0, a1, a2, a3, -> close)`, `param s: Scalar over (0, 1)` — the
  document's own such parameter read again where its root declares one — and
  `solid({ p | some s: p in std.stations.Ruled(f0, f1).f at s })`, with a body `union` (⌥ `cut`), as
  one splice (`edit::loft`).  The corners, not the lines, since a line drawn either way along is one
  side.  **Each walk starts at the corner its click was nearest** (`Region::corners`), so the clicks
  say which corners join; the second walk goes the way round the first does, seen from one section to
  the other, and both move on together past a corner on a straight side, the first three rails
  placing the station.  Refused with why, the first section still chosen: a curved side, a hole,
  other numbers of corners, two sections in one plane.  `tests/loft_tool.rs` is the gate, and
  `app.test.ts`'s Loft test.
- **Union, Cut, Intersect** (#162 F4): Boolean tools (`m`, `z`, `y`; `view.ts::combines`, Intersect
  is `common`) over **the solid selection, in click order**: the first body clicked is the target,
  each after it a tool (clicked again, let go), a click back on the target or Enter
  (`finishCombine`) writes `tool word target` for every tool in one splice
  (`edit::add_body_word` takes a list), the target left picked; Escape lets the tools go, then the
  target.  **One step of the body rule**, `Sketch::join_body` (`as_body` moves a sweep to a
  stock past the last, the tool joins `word`'s set — a tool already in it joins nothing more, #415 —
  `solid::reaches` asked once it is in, since a
  through prism reads only what its body adds; a cycle popped and refused, E041 **at that
  statement**), states each statement in `program/solids.rs` and each tool of the **preview**:
  `Sketch::preview_body` joins them on a clone (the caches' operands kept) and evaluates the
  target there, so it is what the statements make and refused where they are; a body with a
  swept operand is never previewed (FFI `gcs_solid_preview_json`, one JSON a pick, faces by the
  shared `face_groups`; `core/mesh.ts::preview`).  `box3d` draws it in the target's place, the
  tools as ghosts in their word's ink (`SketchView.combining` is the key).  `tests/booleans.rs`
  is the gate.
- **Fillet, Chamfer** (`⇧F`, `⇧C`): an edge is where two faces of an object meet, read off its
  mesh (`mesh::face_edges`: triangle sides two faces share, matched to the weld's tolerance,
  turning past `EDGE_TURN` — a tangent seam is no edge; two stretches between one pair are one
  edge, as the words read them), cached on `EvaluatedSolid::face_edges`.  `workspace::pick_edge`
  picks one where the eye sees it, never through the material (a ray at it meeting a face nearer
  the eye); `solid_edges` gives them in space for the box to light (`box3d`'s fat lines, drawn
  over everything).  **The tool's picks are the selection's** (`SketchView.rounding` is read off
  `selectedSolids`, `solids::roundingOf`): edges and faces selected before it was taken up are
  where it starts, and the number is asked at once; its clicks toggle edges, or a face (every
  edge of it), on one object (another object starts over; taken up, the selection keeps the
  object picked last, `onePicked`), and a body picked whole is its every edge (`add_rounds`'s
  `whole`, the word over the body — so a body already rounded, whose round faces have no name,
  is still a body).  The number is
  asked beside the last click (`dimbox`'s `roundBox`, focused, the pointer-down's default
  prevented so it keeps the keyboard); Escape lets the picks go, the tool still down; a write
  lets them go too.  Enter writes `edit::add_rounds`: the mesh's paths mapped to the document's
  through the operand routes (`EvaluatedSolid::face_route`, the report's too; `plate.near` on `pad` is `pad.plate.near`, checked against `face_paths`; a
  round's own faces have no name to write), `F round(r: d) body` per face, `a round(r: d) b` per
  edge no face covers, `round(r: d) body` for every face, `use std.rounds` made to name the word — one
  splice, held to the elaborator over both places (the library's errors are said at the `use`).
  Corners where three rounded edges meet are a ball's only in that last form.  The offered size
  is the last written, else `edit::round_size`.  `tests/edit_rounds.rs` and `app.test.ts` are the
  gates.

- **Every word, and every command, is one menu** (`lexicon.rs`, FFI `gcs_elab_lexicon_json`,
  `core/lexicon.ts`, `app/words.ts`): there are **no toolbars**.  The Words button in the
  workspace's lower left (`/` anywhere outside a field) opens a menu of every word the document can
  be written with — the language's own, the standard library's (`std.*`, `hardware`), any other
  module it links and its own components and relation words — and, under a branch of its own
  (**App**), every command of the app: the drawing tools, the commands that read the selection
  (Dimension, Coincident, …) and what File, Edit, View, Insert, Solution and Help held, each with
  the key it always had (`main.ts`'s tables are still what the keyboard reads, `ACTION_KEYS`).  A
  search reads a word's name, module, group, sentence and what its slots take; the tree is by
  module or by what a word makes (`Word.group`), the reader's choice; **Fits selection** lists the
  words that take everything selected, each thing in a slot of its own (`wordbox::fitsSelection`).
  **What a word takes is the core's** (`lexicon::lexicon`), read off the tables the elaborator
  settles statements by and never kept as a list beside them: an entity's slots are its kind's
  `fields()`; a built-in relation word's operands are every pair of kinds `infix_op`/`prefix_op`
  settles it over — a set beside them where the flattener reads one, `p in S` and `l tangent S`,
  which no table settles — each pair with the selectors it is settled by only when given (`tangent`
  between two lines needs `at:`) — and its parentheses the specs those settle to, read as
  `operator_text` prints them; a component's slots are its formals as typed; a relation word's are
  what its body hands each operand and parameter to (`b right_of(d) a` makes `a` and `b` points and
  `d` a `Length`).  Each says what it means in a sentence: the language's from one table, a
  definition's from the comment written above it.  A word or a command dragged out of the menu, or
  starred, is kept on the **palette**, the strip beside the button, in the order put there and
  reordered or taken off (×, or dragged off) — the palette, the tree's arrangement and what was
  used lately are this browser's (`localStorage`), and a fresh one starts with what the toolbars
  held most used.  `tests/lexicon.rs` is the gate (every library word in the lexicon, said; a
  built-in word read off its tables; **every pair a built-in word publishes writes**, each held to
  the elaborator), with `web/src/test/words.test.ts`.
- **A command over a word of the library writes the word** (`app/edit.ts` `levelLines`, #1926):
  Horizontal and Vertical on lines write `horizontal l` through `edit::write_word`, its `use`
  brought in, all of them one step back; a pair of points, or a line with no name to write, is the
  language's own `a level(v) b`.  `words.test.ts` is the gate.
- **The word in hand is written as its statement** (`app/wordbox.ts`; `edit::write_word`,
  `edit::word_text`, FFI `gcs_elab_write_word`, `gcs_elab_word_text`): a box above the palette
  holds a chip for each slot in the order the statement writes them — `[p] distance([80], side:
  […]) [q]`, `[name] := solid(std.solids.Prism([section], from: [0mm], to: […]))` — each saying
  what it takes by a glyph, its placeholder and its ink (clicked on the drawing, a number, a word
  chosen) and nothing under it, the optional ones folded into `+n` until asked for.  A slot is **armed** by a click on
  its chip, by Tab, or by the box as each is filled; while one clicked on is armed **the
  workspace takes only what it takes**: the `word` tool is down, `SketchView.wordPick` answers
  which hits are wanted, what it would not take is drawn dimmed (`paint::alphaOf`), the pointer
  lights the nearest thing it takes and a click fills the slot with what the program names it — a
  click on nothing places a new point for a slot that makes one (a line's ends), in space where
  the eye sees it; a word declares no plane.  A built-in word's second operand narrows to the kinds its pairs allow
  with the first, and a selector the pair needs is asked for.  A name typed in the chip fills it
  as well.  What is selected when a word is taken up fills the slots it fits; a dimension's
  number, once its operands are known, is put in as the drawing measures it now, selected so a
  number typed replaces it; the press on the workspace keeps the focus in the box.  Enter writes
  it, Escape puts it down.  **The statement is the core's**: `write_word` composes it from the
  slots' texts (`lexicon::statement`), mints a name in its kind's alphabet where none was given,
  brings in the module it is read from (a relation word imported bare, `use std.place (right_of)`,
  `edit::imported`) and holds the whole to the elaborator — refused in its words, the box left as
  it was.  A line goes on from where it ended, so a run of clicks draws a chain; any other drawn
  word is taken up again empty; a relation is put down once written.
- **The workspace** (`overview/workspace.rs`, `app/view.ts`) is the only model canvas: one scene
  in space, every sketch on its own plane, solids and panes drawn beneath by three.js
  (`app/box3d.ts`).  A view's page reaches the eye's picture plane by **one affine map**
  (`workspace::Projection`: `Basis::lift`, the orthographic `space::eye`), so
  `camera.ts` composes it with the eye's similarity (`Camera::through` → `ViewCam`) and no 3D
  arithmetic exists above the ABI.  **What is under the pointer is asked where the eye sees it**
  (`workspace::pick`, `nearest_point`, `overlapping`, `callout::pick_seen`): two views' coordinates
  overlap but are apart in space, so nothing is picked in view coordinates.  `w2s`/`s2w` read the
  view being worked in — the painter's (`inView`), else the tool's (`toolCam`); a drag reads the
  dragged point's view, a callout its dimension's (`calloutView`).  A view seen edge on refuses a
  press (`ViewCam::readable`).  **A gesture writes the digits its zoom justifies**: what a tool
  puts down — a fresh point, a place a curve passes through, a circle's radius, a rectangle's
  sides — and where a point or a radius is dragged are read through `place`/`placeIn`/
  `placeLength`, onto the decade grid no coarser than the page length one pixel stands for there
  (`ViewCam.pixel`, along the least foreshortened way; the rule is `edit::placed`, FFI
  `gcs_placed`).  The drawing takes the rounded place, so the source still says where it is, and
  nothing moves more than half a pixel.  What the core derives from those places (an arc's
  circumcentre, a fitted control polygon) and what a solve settles keep their digits.  Gates:
  `a_click_writes_the_digits_its_pixel_justifies`, and the app test beside it.  **An object's face is picked where the eye's ray meets it**
  (`workspace::pick_solid`, nearest the viewer over each object's mesh; the path is where the face
  was made, so the object index rides beside it), beneath the drawing in `whatIsAt`'s order, an
  edge the eye sees within the pick's reach (`pick_edge`) before the face it bounds.  **A part of
  an object picked** — a face, an edge (`SolidPick.edge`, its two faces), or the body whole (no
  face, no edge; `partOf`) — is a **third selection** (`SketchView.selectedSolids`,
  `pickSolid`, toggled part by part), exclusive with `selected` and the picture, carried across
  an edit by the object's name; Delete removes the objects it is of (a face or an edge has no
  statement of its own), a Boolean tool takes each object once whole (`bodiesPicked`), and
  `box3d` tints a face or lights an edge selected in the selection's ink, a body all over a
  little less.  **The pointer lights what a click would take, as it moves** (`gesture::hover` →
  `SketchView.hovered`, a `Hit`): `whatIsAt` asked on every move, a figure or point lit in the
  highlight's ink (`SketchView.lit`), an object's edge, face or body in the box — an edge tool
  its edge or face, a Boolean its body — and put out when the pointer leaves.  **⌘-click (Ctrl
  off a Mac) lists everything under the pointer** (`workspace::under`, FFI
  `gcs_workspace_under_json`, `underSeen`; `SketchView.hitsAt`): what is drawn first (points,
  figures, axes, panes' frames, each by how near), then the objects' edges and faces nearest
  the eye first — an edge behind the material listed too, `seen: false`, said hidden — then the
  objects whole; an edge tool lists only objects' parts, a Boolean only objects.  What a tool
  picks is said once (`view.ts::picksAs`), and the hover, the list and the selection a tool is
  taken up over all read it.  One is taken
  at once; several are handed to the shell (`onChoose`, `app/choose.ts`), each row lit as the
  pointer or the arrow keys are on it (`hoverHit`), the one chosen taken as a click on it would
  be (`takeHit`; shift adds).  `tests/edit_rounds.rs`'s
  `everything_under_the_pointer_is_listed_the_drawing_first_then_nearest_the_eye` and the app
  tests beside the Fillet tool's are the gates.  **Axes are picked where the box draws them**
  (`overview::axis_segment`, one rule for both), beneath every drawn figure and never seen end
  on; the TS `Axis` proxy is kind id 16 (`kindOf` decodes a pick).  **A plane is picked by its
  pane's frame** (`workspace::nearest_pane`), beneath the axes: the place's one pane, the frame
  `overview::pane` draws, never seen edge on — and never its inside, where a press lands on what
  is drawn or starts a band (a double-click on the frame chooses the plane, as one inside it
  does).  The frame runs just outside what is drawn, so `whatIsAt` offers it last — beneath an
  object's face and the traced picture — and a press on the frame of a plane that cannot move
  selects it but, moved, is the band it would have been on bare canvas.  **A plane that can move
  is dragged as a point in space is**: the press takes hold of its origin (`PlanDrag` seen, the
  pointer offset by where the frame was grabbed), and `DragSeen` on a plane's origin moves where
  the plane stands, its own `o`.  `Drag::seen` holds the plane's axis directions while it lasts
  (its axes stand through its origin, so a step would spread into turning them), so the plane is
  **carried, not turned**, and what is drawn on it goes with it; `DragSeen`'s weak third row
  keeps the depth the drag took hold at, so it is not slid along the line of sight, while a point
  held to a line or a sphere still slides.  The seeds land in `hint(origin: …)`.  Gates:
  `a_plane_follows_the_pointer_by_its_origin_where_the_eye_sees_it` (`tests/drag.rs`),
  `a_plane_is_picked_by_its_panes_frame` (`tests/workspace.rs`), `app.test.ts`.  **A shift-drag
  turns the body** (`gesture::toggleOrTurn`, `solve::TurnDrag`): a shift-press on a figure, a
  point or a plane's frame let go within `TURN_SLOP_PX` is the click that toggles it in the
  selection; moved, it turns the selection (the figure alone, selected, where it was not in it)
  rigidly — in the plane it is drawn in, as the pointer sweeps round its middle, or, with a
  plane, a frame, an axis or a point in space in it, in space, pushed round as the workspace is
  orbited (`ORBIT_PER_PX` about the eye's up and right) about its middle or a lone plane's
  origin.  What is drawn on a turned plane goes with it; the seeds land as a drag's do (a plane's
  in `u: hint(dir: …)`, `v: hint(dir: …)`).  Shift is asked before whether a plane can be
  dragged, so a plane held at its origin still turns there; on the frame of a plane nothing of
  which turns, a shift-press that moves is the band (the plane toggled in its base), and on
  anything else that cannot turn, the status line says so.  **Plane (`n`)
  and Axis (`x`) are buttons that drop a datum at once** (`SketchView.addDatum` →
  `edit::add_datum`, one checked splice): free with nothing selected (set off the plane being
  drawn on), else
  constrained to the selection by the table on `add_datum` — a plane through a point, three
  points, a point square to a ray, two rays, parallel to a plane; an axis through a point or
  two, along a line, a plane's normal, where two planes meet — every relation an ordinary
  statement, seeds read off the live drawing; a line square to a plane is said against the
  plane's own axes (`v0.u`, `v0.v`).  The constraint bar relates them as anything else:
  `app/relate.ts` sorts the selection into bins (`axes` beside `planes`; a `direction` slot is a
  ray, a line or an axis) and asks the core what the button's word means over the pair
  (`constraints::word_between`, `infix_op` either way round; `relate::meant`).  What the core
  is handed is then read where its operands are drawn, as a statement is (`program::as_drawn`
  in `report::constraint_from_json`, over `reading::in_space`): across planes or in space the
  relation in space (`parallel` of two lines in space is `Parallel3`, a line `tangent` a round
  `TangentLineCircle3`), a slot the page left out read off the drawing in space (a tangency's
  side looking down the round's normal), a word with no meaning there refused in a statement's
  words — so a button and the statement it writes never differ (`tests/space_paths.rs`,
  `a_line_touches_a_circle_in_space_in_its_plane`).  With colour by
  state on, the box inks the drawing's own axes and planes by state
  (`paint::inkOf`, the one ink rule: selected, highlighted, state), std's keeping their quiet ink.
  Points in space stand in no view: seen where they are (`Projection::point`; per frame
  `workspace::space_points`, `gcs_workspace_space_points`, stroked through the eye's own
  camera), drawn and picked, and dragged where the eye sees them (`PlanDrag::seen`, numeric:
  `CKind::DragSeen`, two soft rows across the picture plane and a third a thousandth as strong
  holding the depth it was taken hold at, so depth is the constraints' and a free point keeps
  its own).  File ▸ New is `use std`.  `workspace::Views` is what does not depend on
  the eye — each view placed in space (slot 0 a 2D sketch's front plane, `Basis::page`), the view
  each point and entity stands in (a curve, owning no point, its tool's: `Sketch::curve_view`), and each view's **place** (the first view on the same plane in
  space: `std.front`, `std.up`)
  — read once an edit (`gcs_workspace_json`); the maps are per frame (`gcs_workspace_maps`, a
  buffer).  The front end compares place ids, never maps.  **Everything is drawn in space**:
  there is no current plane, no chooser of one and nothing a click on a plane makes current —
  but the plane the drawing is held to, by a right-click's Constrain to plane (below).  A
  tool's click is read on the eye's picture plane (`toolCam`, the eye's own camera) and mints a
  point in space where it was seen, on the plane through the origin square to the eye's ray,
  nought deep (`workspace::unseen`, `gcs_sketch_point_seen`, `Sketch.pointSeen`), each
  coordinate to the digits the zoom justifies, written `pN := point hint((x, y, z))` with no
  `in`.  Every tool draws there but those `drawsInPlane` names; an arc over
  its three points has a fresh end put on its radius along the ray from its centre
  (`Sketch::onto_radius`, `an_end_in_space_is_put_on_the_radius_along_its_ray`), so the solve
  moves none of the three, and is written as its statement, `arc(center: c, start: s, end: e)`,
  one undo step with its points; the elaborator draws it in the plane through them
  (`arcs_in_space`), its own plane, axes and points declared, held and drawn nowhere
  (`Sketch::round_owned`, `Sketch::undrawn`: `reconcile` neither declares nor holds them, the box
  draws no pane of theirs and no callout reads them,
  `a_point_drawn_beside_rounds_in_space_writes_only_the_point`).  A spline over points in space is
  read again once written, the elaborator drawing it as a curve in space (`splines_in_space`).  A
  circle stands square to the eye's line of sight, its radius as the eye sees it about where its
  centre is seen, written `circle(center: c, normal: hint(dir: (…))) hint(r: …)` — an axis of its
  own seeded along the sight to four places, free to turn (space.md) — one undo step with its
  centre (`writeInSpace`, which the arc shares; the circle word's `normal` slot, `lexicon`;
  "a circle is drawn in space square to the line of sight").  A tool that cannot draw in space
  yet — the three-point arc, the fitted curve, Rect — draws in the
  standard plane the eye is most square to (`SketchView.facingPlane`, `toolPlane`), chosen afresh
  at each press, a document without `use std` gaining it on the first (`ensureToolPlane`, one
  undo step), and snaps only to points in a plane (`snapTarget`).  **Constrain to plane** (a
  right-click on a plane or on a face of an object, flat or turned, `choose.ts::holding`) holds
  the drawing to it — plane sketching, on any plane (`SketchView.heldTo`, by name; view state as the section
  is, let go by a load, by × on its strip (`plane-bar.ts`), by the menu's Stop constraining, and
  where an undo takes the plane away).  Every tool that draws (`draws`) draws in it, as
  `toolPlane`: its clicks read on the plane, what it mints in it, written in the plane's block
  (above).  A face is held by the plane already lying on it (`Document.facePlane`: a prism's cap
  on its profile's plane is that plane), else by one written touching it (`sketchOnFace`, one
  undoable edit) — a turned face where the click met it — so what is drawn follows the face
  (`app.test.ts`, "held to a plane, what is
  drawn is drawn in it …", "held to a face, …").  **Point here**, on a face in the same menu
  (#373), puts one point where the click met it and holds it to the face, flat or turned
  (`Document.pointOnFace`, `edit::point_on_face`: `p0 in boundary(part.ring.section.side)`), one
  undoable edit, the point selected; a face that is no set yet is refused in the elaborator's words
  (`edit_datums.rs`'s `a_point_put_on_a_face_is_held_to_it`; `app.test.ts`, "a point put on a
  face …").
  Extrude and Revolve take the
  region on the nearest plane under the pointer that has one (`planesAt`, `solids::regionAt`),
  else on the page.  A plane dropped with nothing selected, and a section turned on, are set off
  the plane the eye faces.  **A plane is selected as anything else is** — a click picks it, a
  click on nothing lets it go — and nothing is drawn on it for being picked (`app.test.ts`, "a
  plane selected is drawn on no more than anything else is").  Callouts are drawn for every
  plane not seen edge on (`showsCallouts`), and the one being written or focused.  Right-drag
  orbits, middle or ⇧right-drag pans, the wheel zooms; a trackpad's pinch (ctrl-wheel, Safari's
  `gesturechange`) zooms and its scroll pans (`gesture::scrolled`), and two touch fingers pinch
  and pan (`touchNavigation`: a lone finger's press waits `TOUCH_HOLD_MS` or `TOUCH_SLOP_PX`, so
  a pinch neither clicks a tool nor drags).  **Orbit mode** (`SketchView.orbitMode`, key `o`, and
  the Orbit button in the workspace's lower-right corner, shown only under `pointer: coarse` — a
  mouse orbits with its right button; Delete is Edit ▸ Delete) makes a primary-button press —
  one finger on a phone — an orbit, whatever tool is down; a pinch still zooms and pans.  A flat
  document opens square on to the front, one with a solid or off-front geometry from three
  quarters (`homeOrbit`);
  `workspace::bounds` frames figures and solids.  The orbit is view state (never saved, exported,
  solved or undone).  `tests/workspace.rs` and `app.test.ts` are the gates.
- The **glass box scene** (`overview.rs`) folds a multiview drawing into space: each view on its
  own plane, the object reconstructed between them.  **Nothing is solved for and nothing is
  stored** — a point in view P has view coordinates `(a, b)` (what `project`'s residual reads),
  sits at `a·u_P + b·v_P` (`Basis::lift`), and a corner tied by `project` into
  two non-parallel views is four rows in three unknowns, exact *because* the projection holds.
  "Non-parallel" is `overview::RCOND`, about a degree (past it 1/σ₃ flings a corner); `validate`
  refuses only the exactly-parallel pair.  A corner is a **pair of images and never a transitive
  class** (merging `Ff project Fa` with `Ff project F2a` collapses the object), its images
  **ordered by plane**, never by the statement.  An object edge is one both views draw, deduped by
  its **3D segment to a tolerance** (`SAME_POINT`).  Where a point *stands* is `overview::view_of`
  — its membership.  A line stands with each end where that end is.  `overview::drawable` is the
  per-kind polyline walk `svg::entity` and the workspace share, refined to `curve::flatness`.
  **Every plane is a pane**, drawn in or not; `overview::pane` is the *one* rule for its reach
  (geometry and origin, grown a little, never thinner than `LEAST_SIDE`), so face and axes agree.
  **The workspace is at least `WORKSPACE_MM` (125 mm, about five inches) across**: no pane is
  narrower, an axis reaches half of it either side (`axis_reach`), and a drawing with nothing
  drawn but at one place — a blank sheet — opens framed on its panes (`workspace::bounds`).
  **A place is one pane** (`overview::places`, `Basis::coplanar`): planes standing on one plane
  in space (`std.up` on `std.front`) are drawn as the first one's pane, reaching over what is
  drawn on any of them, so drawing on the front leaves no second frame behind
  (`planes_in_one_place_are_one_pane`); a pane is lit and bold while a plane standing there is
  selected or highlighted, and only then.
  **The box shows the objects, not the features they are made of** — a solid is the object exactly
  when nothing else is made of it (`overview::objects`).  **A copy is not made of its source**
  (#904 A10): `b := a at(under: m) τ` stands another solid of `a`'s shape, and `a` stays where it
  was drawn, an object still unless something else is made of it or it is `construction` — in the
  box, the pictures, glTF and the STEP assembly alike; a sweep's stock, what a swept body is the
  passage of, is a feature of it (`a_solid_read_at_a_value_is_still_an_object`).  `box3d.ts`
  draws what `scene3d` says stands in space — panes, axes, the axes and the curves traced in space (`IN_SPACE`: `axis`,
  `traced`; a spline over points in space is one, #363 S3) — and every object in its own
  coordinates, placed by the matrix the core gives (`core/mesh.ts::drawn`, `placement`; #412),
  computing no coordinate.  A set drawn from a point on it (part `set`, #106) is stroked as the core
  gives it, in a view or in space, and one that is a surface (part `surface`) is filled, seen through and
  lit from both sides.  **A set is picked where it is drawn, by the name the document has for it**
  (`workspace::pick_set`, `SketchView.setAt`), though no entity owns it: its curve beneath every
  figure and above the axes, its surface where the eye's ray meets it with no object in front, of what
  a section keeps (`tests/set_picks.rs`).  `SketchView.hitAt` is the one statement of the order, for
  the press, the hover and the right-click.  What is selected is `SketchView.selectedSets`, held
  beside points and lines and never beside objects, since a statement joins them: a point and a set
  picked fill `in` (`p in S`), a line and a set `tangent` (`l tangent S`).  The name is the one the
  use reads (`SetUse::set`): `u.ball` in an instance, `boundary(k)` where that is what the point is on;
  every piece of the set is lit.  A set written where it is used has no name (`SetUse::unnamed`):
  picking it marks the statement using it, no word takes it, and an edit lets it go.  It is taken away
  where it is written and never by Delete (`web/src/test/sets.test.ts`).
  **A curve traced in space is a figure**: stroked as the canvas strokes
  one (`paint::strokeOf` — the style's ink, width and dash, the selection's and the hover's
  weight, colour by state, a traced curve as bad as the worst of what it is traced over,
  `diagnose::entity_states`), dimmed as one is (`alphaOf`), over the solids; picked where it is
  drawn, beneath every figure in a view and above the axes (`workspace::pick`'s
  `nearest_traced`, `a_curve_traced_in_space_is_picked_where_it_is_drawn`), selected as a
  `Traced` (kind 18), named, described and deleted by the spline's statement
  (`EntKind::from_wire`; "a spline in space is picked where it is seen, selected, and
  deleted").  **An object is drawn as a CAD viewer draws a part** (#674–#676):
  **one indexed geometry a shape** (`mesh::drawn`, `gcs_solid_drawn`: `grouped`'s triangles over
  vertices shared within a face — a flat face its corners and one normal, a round one smooth
  across its facets — each vertex with the face it is of, and one byte buffer of `f32`/`u32`),
  **shared by every object drawn from it** (`Placement.geometry`, `EvaluatedSolid::
  geometry_serial`: the solids of one binding are one evaluation renamed, #566, so one geometry),
  and **one draw call for its faces and one for its edges** — never a mesh or a material a face;
  `parts.test.ts` holds the counts.  Its faces take **one material a colour** (and a ghost of
  it), standing a hair behind their depth so an edge wins against its own faces; its **edges**
  are its B-rep's own (`mesh::drawn`, `EvaluatedSolid::drawn`; #668), sharp or tangent as the two
  faces' own normals meet along them (`brep::export::SMOOTH_EDGE`) and never by the facets beside
  them, which a coarse display turns as far at a round's run-out as at a crease; the pieces of one
  named face, split by a Boolean or a seam, run into each other with no edge.  A solid no exact
  build stands for has its mesh's (two faces meeting at more than `EDGE_TURN`, a flat face's
  facets turning, a surface ending).  They are one fat line set (`LineSegments2`, about 1.25 px),
  sharp dark and tangent lighter, the tangent ones left out by drawing fewer (View ▸ Tangent
  edges, `SketchView.showTangentEdges`), and `solventc --png` inks the same two
  (`object_builder.rs`'s `a_rounds_run_out_is_inked_tangent_at_a_displays_facets`,
  `a_shallow_crease_is_inked_sharp`, `cli.rs`'s
  `a_png_inks_a_rounds_run_out_lighter_than_a_crease`); and **a silhouette pass** draws the faces
  alone (layer `FACES`) as view normals and depths into a float target, a quad then inking, one pixel in,
  where a covered pixel meets the ground or its depth steps, more than the slopes either side of it
  and with no curved face's normal running on across it (`box3d.STEPS`: two facets of a coarse
  round meeting near its outline bend as far, and are no step; `parts.test.ts`) — one pass however many objects,
  nothing asked of the core per view (none where the renderer keeps no float target).  **Each
  object is its part's colour** (`Document.partColours`, `gcs_elab_part_colours_json`,
  `colours::parts`: by binding, every placement of a part one colour — the drawing's `fill`
  where the `.svd` beside the model names one, else the palette's, the same across a reload and
  a numeric edit; see solids.md), lit by a hemisphere, a key and a fill following the eye, and
  three's `RoomEnvironment` through `PMREMGenerator` (bundled, no network).  **A state is a tint,
  never a colour**: a face selected, a body selected or what is under the pointer is an overlay
  drawing the object's own geometry again, each face its tint from a texture its vertices'
  `face` index (`Box3D.tints`), so the part keeps its colour beneath; a Boolean's tools keep
  `INK.union`/`cut`/`common` as ghosts and a section's cut face its hatching.  **The drawing
  beside the model** (a project's `.svd` with the model's stem, `SketchView.partDrawing`) is read
  for its colours only — its sheets and views are the paper's; one that does not read is said
  in a toast and the parts keep the palette's.  An object that does not evaluate is left out, its
  `mesh()` throwing the core's reason rather than stopping every paint, and **the banner says
  which and why** in the core's words (`overview::unbuilt`, after a conflict or an over-block;
  a swept object still being meshed is not one —
  `an_object_that_does_not_evaluate_is_reported_with_its_reason`); sketches on planes are the 2D canvas's, stroked over
  it.  Its camera is set from `v.orbit` and the eye's camera; a selected plane's pane is lit and
  bold, a material write per frame.  **A section** (`⇧X`, View ▸ Section; `SketchView.section`) cuts
  every object by a plane — the standard one the eye faces when it is turned on, then whichever the
  section bar (`section-bar.ts`, the viewport's upper left) chooses among `planeChoices`, a
  standard plane the document lacks read from the library's — moved along that plane's normal
  over the range the objects reach (`workspace::reach_along`, `gcs_workspace_reach_along`) and
  flipped to keep the other side.  View state as `hidden` is: **set on the core's sketch**
  (`Sketch::cut`, `gcs_sketch_set_cut`, `core/section.ts`) on every drawing the view is handed and
  again as the pose moves its plane, carried across an edit by the plane's name, let go by a load
  or a name that no longer reaches a plane.  The box clips every object's materials (faces,
  creases, lit edges, a Boolean's preview) by the one plane the core gives
  (`gcs_sketch_cut`, three's `Plane`), and hangs each object's cut face and outline
  (`gcs_solid_section`, one buffer: the face's count, the face, the outline), in its own
  coordinates, in a group its matrix places; the face is hatched in device pixels and drawn a hair
  toward the eye.  **A pick passes by what the cut took away** (`workspace::crossings`,
  `edges_near`): a face hit in front of the plane is not met, an edge is offered only where the
  cut keeps it, and a ray that meets the plane inside the material (`EvaluatedSolid::contains`)
  meets the object whole — its cut face is no face of the document, so `under` lists the object
  and not a face.  `app.test.ts` ("a section cuts the objects") is the gate.
  **`⇧⌘B` toggles the solid's surfaces** (View ▸ Show solid; on by default; off is a
  wireframe).  The flat shaded path (`Part::Shell`, `overview::shell`, `Item.shade`) is what
  `overview_json` offers a front end without a depth buffer.

- The front end is two layers and they are kept orthogonal.  *Geometry* is the core's: a click
  picks by `workspace::pick` (what is *drawn*, where the eye sees it, as against `point_to`, the
  idealised entity a dimension means), callouts by `callout.rs`, curves by `curve.rs`.  *Linear
  algebra* is the front end's, and the whole of it is `app/camera.ts`: the eye's similarity
  (uniform scale, translation, the y flip) and a view's affine composed with it (`ViewCam`).  A
  tolerance travels as an eye length (`PICK_PX * unit`), never pixels.  Nothing outside
  `camera.ts` multiplies by `scale` or writes a minus sign in front of a y, and nothing in `app/`
  measures a distance to an entity itself.
- Dimension callouts (`callout.rs`) are geometry: extension lines, heads, leaders, arcs, the
  label's box and the hit test are laid out in the core, the front end only strokes.  Sizes are
  screen-constant through `unit` (world length of one pixel), as is the pick tolerance.  Where a
  callout sits is a *placement*: two numbers in a frame following the geometry, automatic until
  dragged, then `Sketch.placements` document state **saved on the statement it qualifies** —
  `at (t, r)` after the dimension, `"place"` in the constraint's JSON.  **The sheet takes
  everything it shares** (issue #16, §13.1): `style .dimension` / `.reference` / `.extension` own
  ink, weight and dash (`paint.ts` asks `styleNamed`, holding no callout ink).  Never by position
  in a list, entity index, type-and-arguments selector or minted id — each fails silently or
  collides.  A placement goes with its dimension (`Sketch::remove`; in the source, the splice).
  A table of them keyed by position, from before that, is refused by name ([0.393], #76;
  `order::a_table_of_placements_keyed_by_position_is_refused`).
  The stated number comes from `io::dimension_text`; a bare number is read through `expr::reading`
  (`READING_SIG`, six digits) for the callout, `arg_text` and `describe`, since `syntax::num` is
  the *source* printer.  A literal naming its unit (`60deg`) is drawn as written with no second
  sign (`expr::names_unit`), but one past six significant digits reads at six in printed text
  (`io::read_literals`): the flattener wrote it (`flatten::fold`: `13.333333333333334mm`).
  `callout::pick` owns what outranks a callout: a point within the tolerance beats its lines, but
  not the number's box, filled solid.
- **A part's dimensions are drawn in the part's own file** (§14.4): a constraint stated in a
  module with a `preview` (`Module::previewed`), or reached through an instance written in one, is
  `Constraint::elsewhere`, set in `program::elaborate`'s `finish`, and the full callout layout
  leaves it out as it does a `repeated` copy — asked for by id (focused) it is still drawn, and a
  sheet's annotations and `dimensions` draw what they name.  The V-twin's assembly draws its own
  two numbers, not the ~290 of the parts it imports; opening `components/cylinder.sv` draws the
  cylinder's.  A module with no drawing of its own is vocabulary (`std.shapes.Hex`,
  `hardware.BoltPattern`), drawn where the document calls it.  **A named set's number is the set's
  own** the same way (#108): the rows a point put on `ball` states are `elsewhere`, set where the
  relation is stated (`relations::constrain`, `Used::unnamed`), so ten points on it are not ten
  radii.  A number the statement writes is its own and drawn: of a set written in place, of a
  distance from a set, a defined word's argument
  (`a_named_sets_number_is_drawn_for_no_use_of_it`).  `tests/callout.rs`'s
  `a_part_is_dimensioned_in_its_own_file` is the gate.
- One straight dimension figure, `Pen::linear`, draws them all: it measures along a *given*
  direction, puts a head where each point falls on that line and runs an extension line out to
  each point.  `Pen::aligned` is the case where the direction is the pair's own; a run or a rise
  passes a page axis instead.
- A dimension between two points is three — `Distance`, and an `Ordinate` `along: u` or `v` —
  *stated by where the number is put*: `callout::pair_dimension` (`PairDimension`) picks the
  line (pair's own, the view's u, its v) nearest the direction from the pair's middle to the
  placement; bisector borders, no threshold, a tie to the length.  The front end asks
  (`gcs_dimension_pair_kind` → 0 length, 1 run, 2 rise) and swaps the constraint as the pointer moves
  (`SketchView.startDimension`, where a dimension is written: stated at once, number edited on
  the drawing).  Nothing reaches the undo stack until the number is accepted; Escape takes it out.
  *Nothing is solved while it is carried*: `afterEdit` skips the solve while `liveDim.placing`;
  `placeDimension` (planting click, or release of a later drag) is the one solve.
  The run and the rise are signed from the first point to the second (`(qx - px) - d`, a constant
  Jacobian), so a front end orders the pair to read positive.  In `cgraph` they are `unsupported`
  on purpose: no cluster element for the line they are measured from.

- The page is the drawing *and the source it is written as*: the program panel is a permanent
  second child of `<main>`; there is no other sidebar.  **The panel shows one pane at a time**,
  chosen on its head (`program.ts::showSide`, the `#ppanel-side` chooser): the program, the model
  outline, or — offered only while a folder is open (`offerProject`) — the project's files; the
  stylesheet hides the others by `#ppanel[data-side]`, and a head button belongs to the pane it
  acts on (Compile, Isolate/Show all).  The outline reads its tree only while shown
  (`OutlinePane.show`).  Turning from the program applies a draft as a blur does; a way to
  source (`goToSource`) and a file picked in the project's tree turn the panel to the program.
  **A project's exchange files are its files too** (#993 stage 2): `.step`/`.stp` beside the
  sources is read by every gatherer — a folder picked, a GitHub project (`github.test.ts`), the
  examples from the dev server and the packed `sources.json` (`project-explorer.ts::projectFile`,
  over the one list of a project's file kinds, `EXTENSIONS`, which the tools read too) — so a
  model's `use bracket` reads the body `bracket.step` gives, in the order every host looks
  (architecture.md, the CLI), and the page carries its text to the core and the workers unread:
  handed to the core with the path it was found at, so a `.step` that is no exchange file is the
  reader's refusal at the `use` (E072), and to each worker with that path (`gcs_module_path`),
  its text once, named by the core's digest after (a `ModuleOutbox` per worker, architecture.md).
  The tree lists one (`givenFile`, a mark of its own) and the panel, picked, names it and its
  size read-only in place of its text (`program.ts::givenNotice`): it is not Solvent, and it may
  be megabytes, so neither the editor nor the parser is given it.  Saving it saves its text as it
  was read.
  On a narrow screen the panel is a drawer above the footer: the head's chevron folds it, and
  choosing a pane opens it (`bindDrawer`).  A component selected names itself in the
  status line (`describeEntity`) and brings up one floating window listing the constraints that
  reach it, and only those, open on a `subject` — the selection, else what it was last opened on,
  so focusing a constraint does not pull it away.  `openPanel` is how a clicked callout or the
  banner's culprits pick without selecting; `closePanel`, wired to `onSelect`, is a press on
  nothing.  The banner names a conflict's culprits to remove (`lists.ts::refreshBanner`); a
  requirement out of reach of what drives it (`Diagnosis.outOfReach`, #510 P7) it says with the
  core's words for why — `…: out of reach of the dimensions that drive it: 4.79mm is the least
  they reach here` — since what is wrong is the number stated, not a statement to delete.
  A `least` (§9.13) that is not told to be one (`Verdict::told`) is said there as well, in
  `report::least_text`'s words, though the drawing is solved: one still falling where it was left,
  one a freedom may lower, one not found.  Its statement takes the amber wash, not a met one's
  green, and *Diagnose* lists every `least`.  Gate `a least that is not told to be one is met, and
  not passed for one` (`core.test.ts`).
- **The colouring is the parser's own scan** (`syntax::highlight`), not a second lexer in
  TypeScript, so a colour and the parser cannot disagree.  `Tint` names the classes and the
  stylesheet says what they look like; the front end writes one element per run, parsing nothing.
  A function of the *text*, not of an `Elaborated`, since the program is usually half-typed.
  A `.svd` is coloured by `drawing::highlight`, the drawing lexer's own scan (`gcs_drawing_highlight`,
  `core/drawing.ts`); the panel picks one by the file shown (`CodeEditor.colouring`).  Relation
  words are known by the text: those it defines or names in a `use (…)` (`relation_words`); units
  join their number's run; `expr`'s functions, constants and measures are `builtin`.
- **The notation of sets is drawn as its signs, and written as its words** (#783 P2): `in` as ∈,
  `not in` as ∉, `some` as ∃, and `every` as ∀ ([0.206], read in a claim).  Which runs are signs is the core's (`syntax::ligatures`, FFI
  `gcs_program_ligatures`, `core/program.ts::ligatures`), **standing on the colouring's scan**: `in`
  is one where it stands between two operands and is tinted a word (`p in S`, `t in (a, b)`,
  `repeat e in S`, `p := point in P`), so the block `in P { … }`, a label `in:`, a name and a word
  in a comment are none; `not in` is one sign over both words; `some` and `every` one before the
  name each binds and its `:` or `in`; `or` stays a word.  The document, the clipboard, undo and every message keep
  the ASCII — there is no second spelling to parse.  The editor draws a sign over exactly its
  words' characters (`CodeEditor.ligating`): the words stay in the copy with their ink made
  invisible (`-webkit-text-fill-color`) inside a `.ligature` box whose `::after` is the sign,
  absolutely placed and centred on them, so nothing moves and the caret, a selection and a click
  land on the ASCII.  Not a font ligature, which the editor's second rule forbids.  **Where the
  caret touches a sign, while the box has the focus, the words are shown** — so a key never acts
  on a character not drawn: at ` in ` a backspace shows `in` and takes its `n`, as plain text does,
  with no key handler.  A drawing (`.svd`) has none.  `tests/highlight.rs`
  (`membership_and_the_quantifier_are_signs`, `a_sign_needs_its_operands`) is the gate of which;
  `npm run overlay`'s `signs` case, that drawing them moves no glyph and the caret shows one.
- **The names a text gives and reads are the core's** (`syntax::symbols`, FFI
  `gcs_program_symbols`, `core/program.ts::symbols` → `Symbols`): every name, the declaration it
  names, and each place it is named, given (`def`) or read — the index an editor feature stands
  on, the occurrences under the caret now and going to a definition or renaming next.  A function
  of the *text*, as the colouring is, and **standing on the colouring's own scan**: a word tinted
  `Def` gives a name, a plain word reads one, a `Type` before its `(` calls a component, a
  `Relation` the file defines or imports reads that word, a `Label` in a component's or a word's
  call names the formal it fills; so a colour and the index cannot disagree about a word.  On that
  the language's scopes: a component's, part's, interface's or relation word's body holds its
  formals and declarations, a set's, a `claim { … }`'s and a `preview`'s keep theirs, a repetition
  or an `in` block shares the scope around it but for its header's binders (as `integral(… over p)`
  keeps its own), and a name is the innermost declaration of it read outwards.  **A member is
  reached through what it is read of**: through an instance (`t0.mid`, `Rung(…).mid`) or a formal
  typed by an interface it is the declaration in that body; where the text declares none (`l.p1`,
  `std.front`) it is one symbol per name per thing read of; a group's label is its member;
  `next.v` is `v`.  A name nothing gives is one `unknown` symbol per name per body, so a half-typed
  name lights its other spellings.  `tests/symbols.rs` (the corpus indexed end to end, each
  occurrence its symbol's word) and `web/src/test/occurrences.test.ts` are the gates.
- **The name under the caret is lit wherever else it is named** (`app/occurrences.ts`), as every
  editor does: the caret in a name or just past it (`rim|`), or a selection of exactly the name;
  given in a stronger ink (`.occurrence-def`) than read (`.occurrence`); after a short pause
  (`PAUSE`), let go at once on an edit; F7 and ⇧F7 step to the next and the previous place, round
  the ends.  On a program only — a drawing or a text file lights nothing (`Occurrences.names`).
  `CodeEditor` stays ignorant of all of it: it keeps **marks in layers** (`setMarks(marks,
  layer)`; the default layer is the panel's picked statement and verdicts, `occurrences` this) and
  tells **the caret** (`onCaret(edited)`, once per move or edit however many events report it),
  which is all a feature reading the word under the caret needs.
- **The editor has a right-click menu, as every code editor does** (`app/code-menu.ts`, wired in
  `program.ts`): **Go to definition** — the caret where the name under it is given
  (`occurrences.ts::definitionOf`, the core's index read: the first place given, or standing on
  one the next round; greyed where the text gives the name nowhere — a type, a line's `p1`, a
  name half-typed), the caret *put* there as a click puts it, so what it names is selected in
  the workspace — then Cut, Copy, Paste and Select all, through the box as typing goes so an undo
  takes them back.  A right-click outside the selection puts the caret where it was pressed
  (`CodeEditor.offsetAt`, read off the copy), one inside keeps it; ⇧F10 and the menu key open it
  at the caret (`CodeEditor.pointAt`); ⇧ on the right-click lets the browser's own through.
  **The menu never takes the focus from the text**: a blur applies a draft, whose reprint moves
  the offsets the menu was opened on, so its keys are read off the box while it is open and a
  press on it keeps the focus where it was.  `CodeMenu` knows nothing of Solvent; it is handed
  its rows when it opens.  `web/src/test/occurrences.test.ts` gates `definitionOf`.
- **The text and the drawing are one thing, read two ways** (`app/names.ts`): what is selected in
  the workspace — an entity, a set, a body, by a press, a band or the outline — is lit wherever the text
  names it, in the occurrences' inks and a layer of its own (`selected`, which an edit lets go
  of); and the caret *put* on a name — a click, an arrow, F7, never typing (`Occurrences.onName`)
  — selects what it names, as a press there would (`onSelect`, `onChanged`), a hidden row shown
  first.  One join of two core answers, the outline's rows and the text's names: a row is the
  symbol its statement gives under the last part of its path (a module's datum, written nowhere
  here, the member its whole path reads, `std.front`), named where it is written as a part of
  that path (a set a point is put on is a row beside the outline's: `Document.sets`,
  `report::sets_json`) — `t0.mid` and the bare `mid` inside `Rung` are `t0`'s, `t1.mid` is not, and the
  `mid` `Rung` declares is every instance's.  An instance named selects every member it made; a
  name that makes nothing (a number, a formal, a module's datums whole) leaves the selection
  where it was.  Only while the box holds the document's own text (`names`): a draft's offsets
  are its own, which is why an apply reprints the box with the seeds its solve committed.
  `web/src/test/names.test.ts` is the gate.
- Offsets cross the ABI in **UTF-8 bytes** and index a **UTF-16 string** on the other side
  (`gear.sv` has an em dash).  `core/program.ts::Offsets` is the conversion and `Document.adopt`
  is the **one seam** every report crosses: diagnostics, source map, coloured runs and names are
  string indices by the time anyone sees them.  A wholly-ASCII program builds nothing; otherwise
  it is a binary search, since offsets do not arrive in order.  Nothing sends an offset back.
- The box it is typed in is `app/editor.ts` — a `CodeEditor`, which knows nothing of Solvent and is
  handed the text and a function saying which runs are what: a `<textarea>` over a `<pre>` of the
  same text.  **The two layers must put every character in the same place**; shared CSS is not
  sufficient.  Four rules: the line height is a whole number of pixels; kerning and ligatures are
  off; a run may change the colour and **never the face**; and the copy is **translated** to
  follow the box, never scrolled (the box's scrollbars shorten its range).  `npm run overlay`
  (`web/tools/overlay.mjs`) drives headless Chrome against the *real* `CodeEditor`: metrics agree,
  colouring and the signs drawn over the text move no glyph, the copy follows to both ends.  Not in `npm test`: it needs Chrome,
  and `make test` must not.
- **The page says it is arriving, and asks for the core first** (`index.html`, `core/wasm.ts`,
  `app/shell.ts`).  The core is most of what a visit waits for (megabytes, against the bundle's
  hundreds of kilobytes), so `index.html` *preloads* `dist/wasm/gcs.wasm` beside its own script
  rather than after it has run, and `initCore` fetches that same address and compiles the
  module **as it arrives** (`fromResponse`, `instantiateStreaming`; a host not saying
  `application/wasm` gets it compiled whole).  Its `progress` hears bytes and no words — the
  bytes counted on a clone of the body, against the module's size, written into the bundle as
  `GCS_WASM_BYTES` by `tools/bundle.js` since a compressing host's Content-Length is the
  compressed size; told no size, it counts nothing (`wasm.test.ts`).  The words are the shell's:
  the modal is in the page before any script, sweeping (`loading the sketcher…`); the download
  is 90% of the bar, rewritten only when its label changes, then `starting the solver…` and
  `starting the sketcher…`, painted (in a visible tab) before the page wires itself and reads
  its first document.  A page opening on an example asks for its sources while the core arrives
  (`remote.prefetch`); the packed sources are asked for once a page, and only a file the host
  lists at `examples/index.json` (the demo server) is asked for — a static host lists none, and
  asking would be a refusal per file down the chain of uses.
- `SketchView` holds a `Document` (`core/program.ts`), not a `Sketch`: `view.sketch` is what the
  source came to and `view.source` the document.  **A new document is one verb**,
  `SketchView.load` (File ▸ New is `newDocument`; Open and a test case too): the outgoing text is
  one undo step; `settle()` is the one list of what is in flight — a gesture, an animation, a
  carried dimension, a tool's half-collected clicks, the remembered scene — cleared before any
  swap and before the box.  `setProgram` is the *edit* of the same shape.  Undo is program text,
  comments and all.  A selection crosses a re-elaboration **by name** (`Document.nameOf` /
  `Document.entity`); a proxy dies with its `Sketch`.  `swap` is the one seam that replaces the
  drawing, and disposes the outgoing document.
  **Only the reading is modal** (#672): the loading modal covers the core starting and the
  reading (elaboration, solve, diagnosis — `program.ts`'s `held`), and goes once the drawing can be
  painted, before any object is built.  A GitHub address says each step it waits on: the listing,
  each file as it arrives against how many the listing named (a fraction,
  `githubProject`'s `arriving`), then the file it reads.  **Nothing of a solid is read on the
  page's thread before its objects are built**: the diagnosis leaves refused solids to the pool
  (`refusals: false`, solids.md), and an object the pool builds is not validated here (fields.md),
  so a sweep's roll is found by the worker building it, never by the page drawing it.  **Nor
  is a body a file gives meshed there** (#993 stage 2): its B-rep may be thousands of faces, and
  what the page asks on opening and every edit — the objects not drawn (`overview::unbuilt`), an
  object's evaluation from its build, the unit a mesh is cut at (`solid::mesh_unit`,
  `gcs_solid_mesh_unit`), the diagnosis without refusals — reads it as its edges' box, read
  once (`model::Given::extent`, `solid::document::extent_at`), and its build, never its
  mesh.  Gate: `page_thread.rs`'s `a_given_body_is_meshed_on_no_page_thread`, which counts the
  B-reps meshed on the thread (`solid::brep_meshes`) around those calls and holds it at none.
  **The page's own thread builds no object** (#671): its
  objects are built by the pool (`SketchView.builds`, `app/object-builds.ts`; fields.md, "The page
  never does") and drawn as they arrive, an object not yet built drawn as nothing and its outline
  row marked *building…* (`.outline-row.building`), one refused marked *not built* with the
  export's words on hover (`.unbuilt`), one an edit changed drawn as its last build was, a ghost
  (`stale`, `Box3D`'s `Placed.stale` at `GHOST`), till its new one arrives — during a drag too, which asks for
  nothing till its release (`readBehind`).  **A build bar along the workspace's bottom**
  (`app/build-bar.ts`, `#build-bar`) shows while any job is left: the fraction done, each job
  weighted by its builder's stages, `building 12 of 35 · wheel_part — cutting the sector by its
  sheets` in the core's words, and the time so far; it goes when nothing is left, a refusal leaving
  a red mark until the list is opened.  Clicked, the list: a row a job — its object, its stage, its
  time, done (or kept), refused in the export's words, or waiting — and a row clicked selects its
  object as the outline does.  What it says is `barOf`'s, read from the jobs alone;
  `object-builds.test.ts`'s `the build bar says how many are left while the page takes input` is
  the gate.  **Built objects are remembered across openings** (#673, `app/surface-store.ts`): an
  IndexedDB store of each job's buffer under the core's build identity (`GCS_WASM_HASH`, the
  module's digest `tools/bundle.js` writes in) and the job's key, so a new core never reads an old
  core's; asked before a job goes to a worker, a hit supplied at once and a miss's answer stored;
  bounded at `STORE_LIMIT`, the least recently used out, and cleared by Options ▸ *Forget built
  objects*.  View state: nothing of it reaches the document, its drawing or an export.  An
  unbundled page (the test suite) keeps none unless handed a store (`SketchView.usePool`).
  The source catches up at exactly two seams and **never per frame**: `syncSeeds` at the end of a
  drag (`gesture::endGesture`, guaranteed numeric) and `syncSource` at the end of `afterEdit`.
  The panel is wired to `onProgram`, never to `onDragFrame`.
- **The scenario chooser** (#510; `app/scenario-card.ts`, `app/scenario-box.ts`,
  `SketchView.scenario`, `chooseScenario`).  In the viewport's upper right
  (`#view-picks`), `#scenario-pick` lists the document's load scenarios by name (*None*, then each
  in the order written, an extended one `heavy : shelf`; `Document.scenarioNames`), hidden for a
  document with none and inked as failing while one of them fails.  **Choosing is view state**,
  as the plane chosen is: it writes nothing and solves nothing, is kept across an edit — the
  program panel's too — by its name, let go where the name is gone, and by a load.  Chosen, its
  **card** unfolds beneath the chooser: in its head the **exaggeration** the picture is drawn at
  (`#scenario-scale`, by equal ratios from true scale at its left to ten times the picture's own
  factor at its right, opening at the picture's own — `SketchView.scenarioScale`, null for it),
  *Animate* (the picture swings from rest to its factor and back) and *Mesh* (the edges of the
  mesh that was solved); the colour ramp the moves are read by, 0 to the largest in the core's
  words; what the reading says (still reading, why a body is not drawn, the scenario's words);
  and a row per line of the scenario — the line as written, by its span, a load's value, a
  requirement's sentence in the verdict's ink — which puts the editor's caret on its line
  (`goToSource`).  **The reading arrives a level at a time** (analysis.md, "A scenario read
  progressively"; `ScenarioReading.receive`, `Reading.levelText`): each level's answers and
  picture replace the last's at once, and while a finer one is read the card says which level
  stands (the core's `levelText`), its rows' sentences dimmed (`provisional`) and a requirement
  a coarser level could not answer still *reading…*; the footer's verdict and the chooser's
  failing ink wait for the last level, so a coarse reading never flashes a failure the reading
  does not make (`a scenario read in a worker arrives a level at a time, the last its
  reading`).  **A filled body's drive is `solventc`'s** (#567, analysis.md, "The page does not
  drive a filled body"): the page solves on its own thread, so its core compiles no row for a
  driving deflection of a solid that is no prism (`bodies::DRIVES_FILLED`) and its card's
  sentence is the core's, judged as a claim and saying `` `solventc` drives it, the page does
  not ``; nothing in the page decides it.  **In the box** (`ScenarioScene`) every coordinate is the core's (the marks,
  the picture: analysis.md, "A scenario drawn"); a glyph is chrome made in pixels about its
  anchor and scaled by `unit` every frame, so it keeps its size as the eye zooms — a plate for
  `fixed` on a face (a block at a point or along a line), a cone for `pinned` pointing at its
  place (on a roller where it holds one direction), an arrow ending at its place for a load and
  for a pressure, faces tinted, a probe at a deflection's point inked by its verdict, the words
  as sprites beside their place.  The deformed bodies are **morph targets**: three.js draws
  `rest + s·moved`, the factor written per frame, so the slider needs no round trip to the core
  and no coordinate is worked out in the page; each vertex coloured on the ramp by its move as a
  fraction of the largest.  A solid the picture deforms is ghosted beneath it.  A gesture moving
  the drawing hides the scenario until the edit settles and the worker reads it again — a drag
  too, read again where it is let go (`endGesture` asks `readBehind`, as `afterEdit` does), so
  the picture never comes back as it stood before the drag.
- **What is warned of the solved drawing** is said by a worker (#993; `app/solved-warnings.ts`,
  `program::solved_warnings`): the warnings `solventc` says after its solve (W113, W118, W119,
  W123, W124, W125), which may take a Boolean to read, so no edit waits on them.  Asked at the end of an edit
  and at the release of a drag (`readBehind`), never during one, and only where one could be said
  (`program::may_warn`, read off the drawing with no solid made).  Listed after the document's own
  diagnostics in the program panel, each at its statement; taken down when the drawing or its pose
  changes, till the new answer comes.  A warning of the solved drawing belongs in
  `program.rs`'s `warnings`, which both front ends read.  Gate: `solved-warnings.test.ts`.
- **What conflicts in a drawing that does not solve** is looked for by a worker
  (`app/conflict-search.ts`), which searches to the end as `solventc` does: seconds on a large
  drawing, so no edit waits on it. The page's diagnosis is made without (`behind`,
  `Diagnosis.searching`) and says that it is being looked for; the worker names the statements it
  found by where they are in the text (`Document.said`), since a constraint's id is one reading's (a
  figure's own rows by where the figure is; a stated turn by its three points, which every reading
  numbers alike), and the page reads its drawing again with them (`found`), so the status, the
  colours and the words are still one diagnosis of the core's (`diagnose_found`, solver.md). Asked
  where the claims are (`readBehind`) and only where the diagnosis calls for it. **A search cannot
  be asked to end**, so a worker in one is let go where the drawing moves on, and the next search
  makes another. With no workers the page's own diagnosis searches. The footer says it is looking
  for as long as it is. Gate: `conflict-search.test.ts`.
- **A drag whose moves are slow is made in a worker** (`app/drags-behind.ts`, #1761;
  `app/drag-work.ts` its other half): a move, its curves traced again with it, is to hold the page for no
  more than `HOLD_S`, 50 ms, and only the first slow one of a drawing that opened quickly does.  A
  drawing any of whose moves took longer has its drags made there; till
  one has moved, what the drawing took to read and solve says which it is, and the slowest move of a
  drag says it from then on, either way.  The worker reads such a drawing ahead of the press
  (`readBehind`) and takes hold of the same thing at the page's own pose, branches and meshes, so
  its drag is the core's one drag.  Only the last place the pointer came to is asked for; each answer
  is the pose, and **the chords of its curves** (`Sketch::take_curve_polyline`), which the page would
  trace again to draw.  Let go, the gesture stays (`Gesture.landing`) until the worker has settled
  it, and only then is it written down; whatever is done before that, a press or a key anywhere,
  commits it first where it was last shown (`landNow`), which solved.  A worker that dies leaves the
  drag there, and the page makes the next.  With no workers the page makes them all.  Gate:
  `drags-behind.test.ts`.
- **The timeline** (#398 L, [0.146]; `app/timeline.ts`, `SketchView.instant`, `showInstant`):
  a row per declared parameter the drawing itself reads — in a relation or a placement's value
  (`follow::runs`, `SketchView.played`) — in the viewport's lower left: one only a solid is built
  over (a loft's or a sweep's `s`) moves nothing and has no row, and one read that cannot be
  followed keeps its row, greyed, saying why.  Its interval is a slider whose solid
  part is what the march reached, hatched past it, the singular instant marked with the core's
  words (`March.singular.text`); the readout takes an instant as written (`90deg`, read by
  `follow::instant`); Run steps the drawing along the reach and round; Home puts it back.  **The
  instant is presentation, as a wobble is**: view state (`instant: { name, at }`, `at` null at
  home), carried across an edit by the parameter's name and let go by a load, never saved.
  `showInstant` clamps to the reach and stands the drawing (`follow::stand`).  **An edit is made
  at home**: `afterEdit` sends the drawing home before it solves, writes the seeds there
  (`syncSource`) and stands the drawing back at the instant shown, following each parameter
  again to do it; and the core writes no seed from a drawing standing at an instant, whoever
  asks.  **The march is off the edit path** (#412): an edit at home follows nothing before it
  returns (`followLater`); the march is taken when it is needed — `SketchView.marches` and
  `marchOf` follow then: an instant shown, the timeline scrubbed or run, a point dragged along
  it — or once the page is idle after the edit (`requestIdleCallback`, else a timer).  Until
  then the timeline reads `followedMarch` and shows the interval, live, without its reach or
  singular instant.  **Dragging a driven drawing scrubs it**: a press on a
  point of a drawing with a followed parameter takes hold of its march (`gesture::takeScrub`,
  the parameter shown first; `Scrub` over `gcs_scrub_*`), and each move stands the drawing at
  the instant its point comes nearest the pointer — the crank turned by its pin.  A scrub is
  `transient`: nothing is written back and nothing goes on the undo stack.  A point that does not
  move as the parameter runs is dragged as before at home and, shown at an instant, not at all
  (the status line says it does not move).  A constraint reading the parameter is listed at the
  value it has at the instant shown (`onTimeline` refreshes the lists).  The gate is
  `web/src/test/timeline.test.ts`: `mechanisms/four_bar.sv` scrubbed to a quarter turn on its
  closed form and on the `.svd` stating that instant, home again with the source untouched; an
  edit at an instant stood back there with its seed written at home; the pin dragged round with
  `Scrub.live` back to zero; the triple rocker's timeline clamped at its limit; an edit at home
  followed only once idle or asked, and one at an instant stood back there; the V-twin scrubbed
  with nothing cut again in the box.
- **The interference panel** (#539, #540; `app/interference-panel.ts`, `app/interference.ts`,
  *Solution ▸ Check interference…*): every pair of the solids shown checked for shared material,
  where the drawing stands — at the instant the timeline shows — or over a parameter it declares,
  what `solventc --interference` reports.  Asked for and never run by itself: it builds every solid
  exactly.  An `interference` job in its own instance of the mesh worker steps the core's check
  (`InterferenceCheck`, `clear::Checking`, FFI `gcs_interference_*`), saying where it stands and
  what it has found so far; Stop ends it at its next step and keeps that.  The rows are the core's
  sentences (`report::checked_json`).  **A row clicked shows its finding**: the timeline at the
  instant the pair is worst at, its solids selected, and a ball as wide as the material is deep
  at the point it is deepest (`SketchView.mark`, drawn over the solids).  A check is of one text,
  one pose, one instant and one set of solids shown (`InterferenceChecking.isOf`): once any has
  changed its findings are dimmed as an earlier drawing's and a row shows nothing.
  `web/src/test/interference.test.ts`.
- **The model outline** (#435; `overview::outline`, FFI `gcs_elab_outline_json`,
  `Document.outline`, `core/outline.ts`; the pane `app/outline.ts`, its verbs `app/hidden.ts`):
  every instance the document makes and its members, as a tree — an *outline*, not a feature
  tree, since Solvent has no ordered history.  **The tree is the core's**, read off the source
  map: the root body's statements in source order; an instance `crank : Crank` with its members
  under it; a block or ring `cyl[0‥2]` with a row per copy (a copy that made one row is that
  row); what a statement made beside its own entity — a line's implicit ends, a plane's origin, a
  sweep's face — under it; an object where it was made with its operands (features, cutters, a
  sweep's stock) under it, `operand`, listed for navigation only and taken from where they were
  written; and a module's datums (`use std`) one group, last.  A row's `path` is what it is
  carried by — the source map's name, `public_path` for a copy — empty for an anonymous row
  (`line in pin`), which is listed and not carried, as a selection of it is not; its `span` is
  its statement's, none for a module's.  **Hidden is view state**, the orbit's kind: never
  written to the source or the `.svd`, never saved, solved or undone; carried across an edit
  and an undo **by path** (`SketchView.hiddenRows`, re-applied in `swap`: `hidden.carryHidden`)
  and let go by a load.  Hiding a row takes out what it *made*, its subtree — a point declared
  at the root and read by a hidden component's line stays — and still solves.  The core is told
  whole (`Sketch::set_hidden`, `gcs_sketch_set_hidden`) and **hidden means not drawn, not lit and
  not picked**: `scene3d_of` (panes, axes, traced curves, objects), `workspace::pick`,
  `pick_solid`, `pick_edge`, `under`, `overlapping` (so a band or Delete never takes it),
  `nearest_pane`, `nearest_point`, `panes_at` and `bounds` pass it by (`Sketch::seen`,
  `overview::shown_objects`; `objects` stays the document's, what is exported), `paint.ts` skips
  it, the box leaves out its objects, and a callout goes once every entity its constraint reads
  is hidden.  Beside the rows, the **kinds** — objects, planes, axes, sketches, points, fixed
  marks and dimensions — are each taken out everywhere by View ▸ Show, and a closed part's
  insides by the assembly's rule (both below); the core is told all three together.  Only
  objects are hidden of the solids; an operand has no eye.  Hiding what is selected deselects
  it; selecting a hidden row shows it (and only it: the rows above it shown,
  their other children hidden in their stead); choosing a hidden plane, or drawing on it, shows
  it.  **A right-click** that does not turn the workspace (let go within `MENU_SLOP_PX` of its
  press, `gesture::orbitGesture`) opens a menu on what it is on (`SketchView.contextAt`, as a
  press finds it; `choose.ts::onContextMenu`; an object's face or edge stands for the object):
  **Show definition**, the editor's caret on the span of the row that made it
  (`hidden.rowOf`, `program.ts::goToSource` — a member's statement in its definition, offered
  only where the row has a span); **Show in model viewer**, the panel turned to the outline
  (`program.ts::openSide`) and the tree opened to that row, brought on screen, focused and lit a
  moment (`OutlinePane.showRow`), the selection left as it is; **Hide**, which hides that row
  (`hidden.hide` — something no row with an eye made is said so); and **Show all** while anything
  is hidden.  The pane: an eye per row (dimmed under a hidden row, half where some row under it is
  hidden); an icon of what the row is (`outline.iconOf`: its row kind, or for an entity the
  core's kind word for what it stands for — a point, a line, a plane, a face); a click selects (⇧ toggles), a hover lights as the ⌘-click list's rows do, a
  double-click frames the row's subtree (`workspace::bounds_of`, hidden or not, FFI
  `gcs_workspace_bounds_of`), ↗ puts the editor's caret on its span (`program.ts::goToSource`);
  **Isolate** hides all but the selection and the rows that made it and **Show all** clears it
  — `I` and `⇧I` while the tree has the keys (`I` is Coincident's elsewhere), Edit ▸ Isolate, and
  `⇧I` everywhere.  A selection made in the workspace opens the tree to its row
  (`hidden.selectionRow`).  The tree is rebuilt only when the outline's shape changes (spans
  aside, which every splice moves), never on a drag, and a row's children are made when it is
  first opened.  Gates: `tests/outline.rs` and `web/src/test/outline.test.ts`.
- **What the workspace shows, by kind** (#678; `model::Kinds`, whose words and bits
  the registry publishes as `shown` and the page's `KIND_BIT` is held to,
  `the_registry_publishes_every_kind_and_its_bit`, `shown.test.ts`; `Sketch::set_kinds`, FFI
  `gcs_sketch_set_shown_kinds`; `SketchView.kinds`, View ▸ Show in `main.ts`): beside the rows the
  outline hides, the **kinds** — objects `⇧O` (the whole object, where `⇧⌘B` is only its surfaces),
  planes `⇧P` (a pane and its frame), axes `⇧A`, sketches `⇧S` (lines, circles, arcs, curves,
  regions and traces, and their points), points `⇧T`, fixed marks `⇧K` (off, a fixed point is drawn
  as any other) and dimensions `⇧D` (the callouts; `showDimensions` is this kind) — each turned off
  everywhere at once.  An entity is shown while every kind it is drawn as is (`Kinds::of`: a point
  is a sketch's and a point) or it is shown whatever its kind (`Sketch::shown_anyway`), and a kind
  off is held to hidden's rule — **not drawn, not lit, not picked**: `Sketch::shown` answers for
  both, so `seen`, `shown_objects`, every pick, `under`, `overlapping`, the panes and the bounds
  pass it by, `callout::layout_selected` lays out (and so picks) no dimension unless asked (the one
  being edited), a callout goes with the entities it reads, and the painter skips what the core says
  it passes by (`Sketch::unseen`, `gcs_sketch_unseen_json`, read into `hiddenEnts`).  View state, as
  hidden is: never written to the source or the `.svd`, saved, solved or undone, carried across an
  edit and kept across a load.  **A tool shows the kinds it needs while it is down**
  (`hidden.toolKinds`: a drawing tool the sketches and points it snaps to, Extrude the sketches,
  Revolve those and the axes, a Boolean or an edge tool the objects); a plane chosen to draw on, or
  drawn on, and a row chosen from the outline are shown whatever their kind
  (`SketchView.shownAnyway`, which a kind turned on or off lets go).  Gates:
  `a_kind_turned_off_is_not_picked_under_or_framed` (`tests/workspace.rs`) and
  `web/src/test/shown.test.ts`.
- **An assembly opens on its parts** (#679; `hidden.ts`): a *part* is an instance that makes an
  object, at any depth — the core's outline marks it (`outline::Node::part`, the row's `part`;
  `an_instance_that_makes_an_object_is_a_part`), or that an object made outside it **is made of**
  (#668): one making a set the object's set reads, however deep (`SourceMap::made_of`, noted where
  the walk applies a set at a solid's point), a face it is swept from or reads, or a solid it has
  as an operand (`outline::made_of`; `an_instance_an_object_outside_is_made_of_is_a_part`,
  `a_wheel_the_root_grinds_a_drill_with_is_a_part`).  An instance no object reads stays drawn, and
  so does one giving an object only a point, a line or a plane: a layout is the assembly's own.
  **A frame that only places parts is out of the way with them** (#668, `overview::placing`): one a
  part stands in — `Plate(…) in f`, or the instance's own, which `seats` turns — with its axes, its
  origin and its standard planes (`std.top` as the part's body reads it), drawn while a part standing
  in it is open and not while none is (`Node::places` on each of its rows, `Node::stands` on each
  part; `hidden.placesClosed`).  A frame is the assembly's own layout, and drawn, where anything
  outside a part stands in it or is made of what it makes: a point, a line, an instance that is no
  part, a frame it carries that is itself drawn.  A relation measured along it stands nothing in it.
  Its eye shows it, and choosing its row does, opening no part (`tests/outline.rs`,
  `a_frame_that_only_places_parts_is_marked`, `a_seated_parts_own_frame_is_the_parts`;
  `shown.test.ts`).
  **A solid's `std.stations` word is a part of its own** (#243, `outline::Node::station`): the
  instance written in place for a loft, `std.stations.Ruled(a, b).f at s`, its rails and its
  section's plane drawn nowhere till it is opened or a row of it chosen (`Sketch::stations`,
  `open_stations`; the page passes them by with what is hidden, `Sketch::unseen`), and a library's
  frame along a path that carries a solid, `along := std.stations.Along(route, up: std.z)`
  (`outline::carriers`).  The faces a loft joins, the path and the section are the drawing's.  One
  makes a document no assembly: its datums are the size they always were.  Gates:
  `a_lofts_station_is_a_part_not_drawn_till_opened`,
  `a_frame_along_a_path_is_a_part_of_what_it_carries` (`tests/outline.rs`) and `shown.test.ts`.
  And **what a closed part makes, other than its
  objects, is not drawn** — its planes, axes, sketches, points, fixed marks and callouts — told the
  core as hidden is.  The line is still *made inside an instance*, not Onshape's *used by an
  object*: what the root itself draws is the assembly's own layout and is drawn, a profile the root
  makes a solid of included, and a document with no part opens as it always did.  **Opening a
  part** — a double-click on its object (`hidden.partToOpen`; a double-click on the part open, or on an object the root
  made, draws on its face as before), *Open* on its right-click menu or the `open` on its outline
  row, or selecting one of its members' rows — draws its insides and only its own (a part inside it
  stays closed), and **dims the rest of the assembly** rather than hiding it (`DIMMED`: the box's
  other objects, the canvas's other figures); Esc, a click on nothing, *Close part* or its row's
  `close` closes it.  The part open is carried by path across an edit and let go by a load.  The
  outline's eye overrides the rule either way: a member of a closed part reads shut, the part half,
  and shown by its eye it is drawn (`SketchView.shownRows`, which Inside parts turned on or off lets
  go); View ▸ Show ▸ Inside parts draws every part's insides.  **Shown on its parts**
  (`Sketch::on_parts`), the datums left are drawn small and quiet: a pane is the box of what is
  shown on it, no narrower than half the objects' largest side (`overview::panes`, `PART_DATUM`;
  half the whole drawing's before the first object is built, `drawn_side`, #668)
  rather than the workspace, an axis reaches as far, the box draws them faint (`QUIET`) and labels
  each pane with its plane's name.  Gates:
  `an_assembly_on_its_parts_draws_its_datums_the_size_of_its_objects` (`tests/workspace.rs`) and
  `web/src/test/shown.test.ts`.
