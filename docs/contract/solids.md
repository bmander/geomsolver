# Solids

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch `solid.rs`,
`csg.rs`, `mesh.rs`, `hidden.rs`, `gltf.rs`, `program/refused.rs`, `solid/defined.rs`,
`rust/lib/std/solids.sv`, or `hypoid.sv`. An issue number
(#n) or a spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a
rule came from.

**The body rule's third side (0.22):** `tip common body` keeps what the body has in common with
`tip`: a solid is its stock, plus `union`, minus what `cut`s it, within what it is in `common`
with. The word was `bound` through 0.84 (#270: a bound is a dimension choosing a root); `X bound B`
is refused naming `common` (`parser/statements.rs`), and `bound` stays reserved. The Rust names
keep the old word: `SolidDef::Body` carries `bound`; `Term::Inter`; facets, fields and the CAD
recipe (`"bound"`, `BRepAlgoAPI_Common`) all evaluate it. Union first; `cut` and `common` commute;
a swept solid may only be `cut`. `coincident` between two solids is refused.

**The body words are words of `std.solids`, over a primitive** (#783 P3, [0.206]): `B or { p | p in
x }` adds a disjunct to the body `B`'s stock and `B and { p | p not in x }` / `B and { p | p in x
}` a conjunct, said where `B` is not declared; the parser reads the one membership the
set states (`P::joined`, the notation's `inside`/`outside` it was lowered to, `BodyWord::of_joined`) into
the body rule's term, `SolidRel`, and any other set as itself kept in common, or in union
([0.412], below; through 0.411 refused naming the three forms); the lookahead
is `words::joined_at`, which the notation asks too.  `std.solids` defines `x cut B := B and { p |
p not in x }`, `x union B` and `x common B` over it (`rust/lib/std/solids.sv`), so `bore cut body` is a word applied
(`flatten::words`), its statement identity the use's, reaching the same `SolidRel`, and everything
past the parser — `program/solids.rs`'s body pass, the stratum, `as_body`, the empty body, face
paths — is as it was.  The words are no longer reserved (`words::is_name`, `reserved_word`), so a
file may name a thing `cut`; they are imported by name (`use std.solids (cut, union)`), unimported
E102 naming the import.  `std.rounds` says its material of the body by the primitive itself
(`A.body and { p | p not in taken }`), its contributions repeated over pairs and triples of faces,
where a word applied would add an application each; `hardware` imports the words it uses.  The
Boolean gesture (`edit::add_body_word`) writes the word, as the relation it is, and names it in the
file's `use std.solids` (`edit::append::imported`), grown or a line of its own; the parser writes
`SolidRel` only from the primitive, which the printer writes back.  One solid within another is
claimed `claim every q in a: q in b` (`notation::every`, lowered to the claim word `inside` and
marked `Lowered::Every`, judged as before; the printer and the report write it as written,
`print::notation_text`, `describe_solid_claim`); `claim a inside b` is refused naming it, and
`every` outside a claim is refused.
`tests/body_words.rs` is the gate.

**A body word's operand is any set** (#1923, [0.412], `flatten/tools.rs`): the body rule is over
solids, so `Walk::tools`, before any set is used, makes one of each set a `SolidRel` names:
`solid(S)`, `construction`, keyed `{S}#tool` (`keys::tool`), walked by `Walk::body` as a
declaration a document writes is, in the scope whose words the set says itself in.  So a set that
says a sweep (`Through(sec)`) is that sweep and any other a region, and the elaborator is told
nothing new.  One set is one solid however many bodies it is a term of, made at its `union` where it
has one, for that is the statement a set with no end is refused at.  The pass runs again past the
blocks a chain or a solid's faces stand for, which state terms too.
**The name is the set's**: `vocab::public_path` leaves `#tool` out, so a face is `plate.hole.bore`
whether `hole` is a set or a solid.  `construction`, it is never an object (`model::objects`): in no
report, export, cut list or picture.
**A set outside solids is taken apart** (`Walk::taken_apart`): what is within several statements is
within each, so of a set kept in common, `{ p | p not in a; p not in b; … }`, each `p not in` a solid
is a cut of its own and the rest, `{S}#rest`, is what is kept.
**A set with no end is ended by the bodies it cuts** as by those it is kept in common with
(`solid::defined::kept_endless`, `ended_elsewhere`), so `rod cut plate` is `solid({ p | p in plate; p not in
rod })`: the same surfaces, edges and corners in the STEP file, but for which edge one loop is
counted from.  One some body has for material is ended only as that body is, by what it is cut from
or kept with (#1953, `ended_elsewhere`; of a copy of it too, #1968), and by no other the set cuts: in union with a body that stands by
itself it is refused by its name, as is a set in union whose every statement is `p not in` a solid (`taken_apart`).  What a set is outside
of ends nothing, so one is refused too where its other statements close nothing, in `union` or a solid
by itself (`defined::only_outside`, asked where the region is read).
**Written in place, a set is an operand** on either side of any word a file defines
(`P::operand_in_place`, `in_place_end`: a set literal or a call to a component, hoisted `#s…`/`#i…`
for the statement as an argument's is), so `Through(face(bore)) cut plate`; the lookahead
(`defined_use_ahead`) wants the word and its other operand after it, which a call standing alone
never has.  `B and S` and `B or S` take `S` whole the same way, and the printer writes each back
where it stood.  **It has no name, and nor have its faces**: a message calls it "the set written
here", a second in the same message "another set written in place" (`vocab::public_words`), and a
face of it "a face of `plate`", never the key; a document reading one names the set, `hole :=
Through(…)`, then `plate.hole.bore`.  No name is made up from where the set stands or what it calls:
two `Through(…) cut plate` would be told apart by order.
`tests/body_sets.rs` is the gate.

**A closed curve given to a `face` formal is, to a solid, the face it bounds** (#1923, [0.412],
`flatten/bounded.rs`): `Through(bore)`, `bore` a circle, is `Through(face(bore))`, in `std.solids`
and in any family of a document's that asks for a `face`.  `Walk::bounded_faces` makes one hidden
`face(bore)` a curve, keyed `{curve}#bounded` (`keys::bounded`, called by the curve's name), once the
walk knows every curve, and reads over it two things alone: a sweep a family says (`Sweep::Prism`,
`Through`, `Revolve`, whose section comes from a `face` formal or not at all, `said::Reader`), and a
term of a region solid's (`Walk::in_solid`: a relation or a measurement at the solid's point, or at
one a measurement there reads another set at), its operand the formal itself (`Walk::faced`).  A side
read of a drawn point (`ins in Through(bore)`) is read over the face too, and refused as the face's is
(E040): over the curve it would hold the point on the rim.
**The formal stays bound to the curve.**  Read as the face everywhere, a family taking `f.center`, a
point in `{ p | p in f }` and a drawn point in `boundary(Through(bore))` would each change or lose
what they say: a circle is its points, and only what asks for an inside asks for its face.  A set
written by hand over a circle (`some h: p in bore at(along: n) h`) sweeps the circle, a surface, and
is refused as a solid; so is a line given as a section, "a swept solid is written over a face"
(`tests/body_sets.rs`, `a_closed_curve_is_the_face_it_bounds`,
`a_curve_given_as_a_face_keeps_its_own_members`).

**A body is read by its own name** (#1892, `program/solids/past.rs`): `bore cut part.block`,
`block` a body `part` is made of, is E080, and `solid(part.block)` E101, for past a solid a path is a
face.  Each says what the path names (`Past`, which a definition naming one asks too) and what to
write: the body's own name as the statement reads it — a block's copy by the block's name, one private
to an instance or outside a component not at all, where it is to be handed in — or the body the path is
past; neither where it would join a body to itself or to what it is made of.  `F.body` is the solid a
face is of, as it was.  The operands of a word's `SolidRel` stand where its use wrote them
(`Walk::apply`), so what is wrong with one is said in the use's words.  Gate: `tests/names.rs`.

**What reads a solid that was refused adds nothing** (#1908, `solids::said_once`): a solid refused
where it is defined leaves its name naming nothing, and each statement reading it said so again.
`Resolver::refused` keeps where each refusal was said, and an E101 that such a name names nothing is
dropped while one of those is still among the diagnostics, through as many solids as were made of it —
never on the name alone, so no document loses its only error.  Gate:
`names::what_reads_a_refused_solid_says_nothing_more`.

Spiral bevel (**one file, `spiral_bevel/hypoid.sv`**, #217: no `project`, no `hint` — every root chosen by a
word, the layout solved from them alone; README walks it). **The pair is one component**,
`pair := HypoidPair(std.top, std.y, std.z, …)` over the root's `param`s (std's datums its
arguments, its unknowns `mn`, `rp`, `pa` formals the call leaves out), its steps components below
it — `GearCone`, `ToothTrace`, `PinionCone` (each cone's axis `.ax`; `fixtures::gear::axis`),
`Blank`, `FaceMill` (`mill.ax`, the flank cones, levels and reach), `Tooth`, `Space`, `Member`,
`Topping` — so every name is under `pair.` (`pair.pinion.body`, `pair.gear_cone.M`); a test reads
the recorded rows under their old labels. Each
member's blank is a region (`Blank`: the pitch cone, a `std.sets.Cone` about the member's axis, its
half left unknown so it settles from the pose, grown by the addendum
(`{ q | q distance(<= addendum) pitch }`) and its
outside by the back depth (`distance(<= d, side: inside)`), `std.sets.Ball`s about the apex the half face width either
side of M (`rim.p2 distance(w / 2, side: outside) toe`), sized by the solved layout — a region term
reads an unknown, `model::TermNumber`; the end relief two `std.rounds.Chamfered` bounds in the same
region, lowered as conics); its faces are `tip`, `heel`, `toe`, `back` (the sets its body uses),
and `tests/region_blank.rs` holds the region to their closed forms read off the layout's points
(faces, volume, material). The depths are values of the unknown normal module (`dedendum := 1.25 *
mn`); the normal module is O's distance from the trace normal over R / m. `tests/envelope/paired.rs`
reads the members built at one tooth space each (`fixtures::gear::one_space`; their topology read
at 2 mm by tooth counts, the design being proportional to its module) and holds each face to the
analytic envelope its name says (`face_source`), its seams, corners, edges and face loops made of
their parts where the built member says the faces meet; the gear's inner mate is read unplaced, one
tooth over (its space cutter's `neighbor` is the inner crown a crown pitch round). Its inputs are
`param`s at its head (`shaft_angle`, `offset`, E = 0 is bevel; `fixtures::gear::configure` sets
them where the parser says their values stand); the pinion's cone solves against the gear's;
members roll at `N_c / N`, written as tooth counts (`crown_teeth / pinion_teeth`), not `1 / sin`.
**The face mill's shift is found, not stated** (#283, #904): `pressure_shift` is a formal of
`HypoidPair` the call leaves to the solve, seeded (`hint(10deg)`); the cutter's radius is a stated
input (`param cutter_radius := 75.6122mm`). `Balanced` reads the four flanks the two blades cut on
the two members — each the envelope its blade generates, `pair.balance.pinion_inner`,
`pinion_outer`, `gear_outer`, `gear_inner` — by their least area factors within their blanks
(`regular`, what E3 judges), on the conjugate crowns ungrown and within the blanks before their
end relief, each held from its fold (`regular(by: …) …`, `>= 0`). It hands them out with
their crowns and blanks as `pair.margins`, and the caller ties the two that bind by holding both
to one unknown, the pair's formal `least` (`regular(pair.least, …)`, a margin reading an unknown,
[0.215]): a hypoid's are the pinion's inner-cut flank and the gear's outer-cut (8.8549°, the least
0.6767 at 24/48, 25 mm, the cutter as stated); with no offset it is the pinion's two flanks
(−1.195°, 0.4231), and the hypoid's tie there leaves the pinion's outer-cut flank folded, a bound
broken (`hypoid_machine::at_no_offset_the_pinions_two_flanks_tie`). Which two bind is the caller's
to say: the maximin of four margins over the shift ties the least of each blade's two, which no
statement can say yet. The cutter is not found: every margin grows with it from R to 4 R at every
design measured, so a balance of them has no root in it. The 12/24, 13/27, 16/32 (1.5 mm) and
10/48 pairs balance (`hypoid_machine::the_pair_retargeted_finds_its_shift`). Each blade (`Blade`) is
`std.sets.ConeThrough` with the side its cone opens to said, so its half reads the unknown shift as
a number times it plus a number.  At the shift found the configured pinion is built by sectors,
243 faces, its cut's sheet 69 × 39 (`hypoid_mill_sheet.rs`, the mill stated as
`fixtures::gear::FOUND_MILL`; `brep_export::the_pinion_as_written_is_built_by_sectors`, solved as
written), and its gear with 291 faces; at 12/24 the pinion builds (111 faces) and the gear's
fitted sheet is refused (0.105 mm and 62.9° from its contacts); the zero-offset pinion of the
pinion's own tie builds (243 faces); `brep_export.rs` holds the sectors at the recorded mill too.
`fixtures::gear::configure`
given a `pressure_shift` states it with the recorded cutter, 0.8 R, and drops the balance
(`recorded_machine`): every recorded number was taken of a pair so cut.
`tests/hypoid_machine.rs` is the gate. **No axial views** (#215): the
gear's triangle O–M–F and the pinion's two axes stand in space square to P on their generators
(`O level(across) foot`; the pinion's axes square to `square`, each running from its apex to the
foot of M on it, `gear.M level(ax) foot`), each side a bound (`foot inside P`, `foot outside P`
in the pinion's cone), the offset's hand and the apex behind M bounds too; only P is drawn
in, and N for the tip relief's kinks (beyond C as their pitch points: `distance(>= 0mm, along:
to_inner)`). `tests/hypoid_layout.rs` is the gate (the recorded pair to 1e-9 from the words alone,
from rough starts and from the wrong side of every bound). The mesh export refuses a sheet a
placement carries inside the blank; CLI test readers zero the offset.

- **A solid is a term, and a verb is a noun that has not been given a name** (Solvent §6.9,
  `solid.rs`; issue #48).  A solid is its **stock, plus everything in `union` with it, minus
  everything that `cut`s it**, over primitives that are faces swept — no stateful feature tree.
  Both groups are *sets*, filled anywhere in any order (P2).  A design needing the other order
  (a pocket with a boss in it) **names the intermediate**.
  **A swept solid takes features too** (§6.9, [0.31]): the first `union`/`cut`/`common` naming one
  makes it the body over its own sweep (`program/solids.rs`'s body pass) — the name keeps its
  index, and the sweep moves to a stock of the same name (`SourceMap::also_made`), which
  `operand_paths` gives no step, so `plate.near` stays its name.
  **An empty body** (§6.9 [0.99], #313): `solid()` is built nothing (`build::body`, `SolidDef::Empty`), and the
  body pass, having resolved every statement first, gives it the first `union` naming it in that
  place before any is joined; with none it is E080 at its declaration, and no statement joins it.  A solid swept in a `ring` is one solid a copy
  (`peg[3]`), so a pattern is `repeat n as i { peg[i] union pegs }`.  `tests/solid_lang.rs`.
  **Nothing three-dimensional is solved for past the sketch** (axes and planes are, with the
  sketch).  `EntKind::Face` and `EntKind::Solid` own no `Param`, and every extent is an `Extent`:
  the text written and the number the *flattener* settled.  The strata run one way: the sketch
  solves, depths are worked out, terms are ordered (`solid::resolve`), outputs are read.  No
  `SpecKind` takes a face or a solid, so a 2D constraint cannot name one.  Built after every other
  kind including `Curve` (`program::solids`).
  **The kernel is the term and nothing is built or stored**: a view, section, volume, mesh and
  clearance are questions asked of `Csg` by classification (Requicha & Voelcker), memoised against
  `solid::reads` — every scalar of every edge the term reaches, each plane's pose and basis,
  every extent, and `unit`.  Every memo lives in `Sketch::caches` (`model::Caches`, one
  `clear()`); a clone keeps every entry, sharing the `Rc`/`Arc` results, and then remembers apart
  — what a copy read slightly changed (`preview_body`, a body's stratum) reuses for its operands.
  **A solid is made once per state of the drawing, whoever asks** (#994).  Every key is what its
  entry read, so an entry is right for any drawing whose solid reads as the one it was made in,
  and three readers that once each made their own read one memo: the copy a body's stratum is
  read from (`faces::without`: the body with what reads its faces taken out) shares the drawing's
  per-solid memos (`Caches::shared`, `Memo::shared`; the copy is made with them, `Sketch::
  clone_with`, never copied to be replaced) rather than copying them, so the bodies
  beneath it — every other round, each region lowered and gated — are built for the drawing and
  not for a copy dropped once the stratum is read (a body's lists of terms are in every key that
  reaches it, so nothing reached through a body it changed is shared — and a stratum's own key,
  `MemoKey::except`, reads the body's lists with what reads its faces taken out, as the copy has
  them, so a stratum is the body an earlier pass drew before its rounds were expanded); each pass
  of the
  elaboration starts from the one before's solids (`Caches::carried`, handed over: every
  per-solid memo — the
  rest is keyed by curve or name and read afresh), so a pass drawing the document again to run a
  block over the faces the one before built builds none of what it built alike — each entry kept
  by its key beside the index it was made at, for what a pass adds moves every index after it, till
  the elaboration ends and each solid's latest is all that is left (`Memo::carried`,
  `Caches::settled`; `held_still::a_body_an_earlier_pass_built_is_found_after_another_takes_its_index`)
  — of a solid whose own index holds it still, that one; of one the last pass moved and did not
  ask for, the one kept by key, since the solid that has its old index is built over it there;
  and the reading
  where the drawing solves (`at_solve`) leaves the drawing what it made there.  **A region's key says
  which of a body's faces it reads**, not the body alone (`RegionShape::faces`, written into every key
  by `reads_from`): a pass that reads one face more puts each region of a round one place on, and one
  keyed by its body was given the field of the region that had stood there
  (`round_lowering::a_rim_is_rounded_whatever_round_is_written_after_it`).  **A reading held
  still** (`let _holding = sk.caches.held.open();`, `Caches::held`): while a reader holds the
  sketch shared nothing a key
  reads can change, so each solid's key (`MemoKey::at`, shared by `Arc` and compared by identity
  first) and each body's stratum (`faces::cached`) is worked out once for the reading, not once
  for every region of a body rounded all over, whose every key walks the body; readings nest,
  the outermost forgets what it held, and a clone holds nothing — but the copy a stratum is read
  from, made and dropped inside the reading, is held for as long as it lives, with what the
  drawing's families read (`Held::beneath`): a boat's one hull was written out whole for every
  stratum, a second a time.  **What is made of a boundary alone is keyed as a boundary**
  (`MemoKey::boundary`, a stratum's `except` too): every entity is numbered as the walk meets it,
  not by its index, and found under any index (`Memo::get`), so what a pass draws before a solid
  moves nothing; two keys are one within the solve's step (`one_drawing`), a drawing solved again
  leaving a coordinate a rounding away; and a face family is told by the stepping it reads
  (`family::boundary_reads`), not by every number of the drawing.  **What an elaboration remembers
  is read to the last bit** (#1980, `Caches::to_the_bit`): its keys are one only where every number
  is, no build of its is moved to where a solid now stands, and its evaluations end with it
  (`Caches::settled`), for a drawing just elaborated carries into the solve and the export what one
  read back from an object file builds afresh, and a body built a rounding away was another STEP
  file, or a round refused.  What a compiler session keeps across edits (`Incremental`) is read so
  too, as its store's digests are.  **So that those bodies are the drawing's, a document solve ends
  where they were read** (`Sketch::read_at`, `Sketch::stand_where_read`, `System::land_where_read`):
  each free number the solve leaves within its step tolerance (`XTOL`) of where the elaboration
  named the faces is put there, kept where the rows hold there too; the pose is stored with the
  model, so one read back ends there as well
  (`held_still::a_model_read_back_builds_the_bodies_the_first_run_did`).  **A stepping stands where the
  station starts otherwise and its solutions are the same** (`Stepping::stands`): one started where
  it stood, its turns — which way a triangle goes round, which a pass states of a start it has
  solved — each kept at every station the march solved
  (`held_still::a_family_is_not_stepped_again_for_a_turn_its_stations_keep`).  It is the drawing's own only
  to a solve's rounding, so where each march an elaboration leaves was begun is stored with the model
  (`Sketch::stepped_from`), and one read back begins it there again, to the same bits, as its walls begin
  (`stepped_walls`): a turbine blade was another STEP file read back (#1980:
  `held_still::a_family_read_back_is_stepped_as_the_first_run_stepped_it`).  **A build makes only what its
  root is made of** (`exact::nodes`): walked down from it, stopping at each body made already —
  a deck with thirty rounds on it, rounded once more, rolled the thirty again.  An evaluation, a build, a
  recipe's walk, an export, a validation and a refusal open one, as do the loops over every solid (`solid_diagnostics`, the
  diagnosis's refusals, the elaboration's reading of the faces it names, `at_solve`'s readings).
  **What is the body's alone is read with the body**: whether each edge is a seam
  (`BodyFaces::seams`) and each face's smooth chain (`chains`), read once as the boundary is
  located, so a walk across seams (`smooth`, `across_seams`, `pieces`, `with_caps`) is
  as long as the chain it walks and `chains_apart` groups by chain; each edge's convexity
  (`convex`) is read the first time it is asked, a ray through the solid each — every region over a body
  rounded all over walked it again, the normals of every edge read each time, and the field
  read the chains at every region (the diagnosis of the 204-face plate grew as the cube of its
  faces).
  **Each solid is held sound once a reading** (`Held::sound`, #534): what it says of itself — its
  face simple, its ordinates apart, its roll found — is read once, whichever of the solids built on
  it asks, so a pattern's N copies cost N and the tool and the blank they lead back to, not N times
  those (`held_still::a_shared_operand_is_validated_once_however_many_solids_lead_to_it`).
  A swept body supplied to a report asks what is wanted before whether it is swept
  (`brep::export::supply_exact_where`): the second validates the solid, which for every region
  of a body rounded all over lowered and gated it, each under a reading of its own.  What was
  made is told to whoever listens (`progress::Made`: a body built, a region lowered), so
  `tests/held_still.rs` holds a run of a plate whose pockets are rounded and then rounded all over
  to lowering each region once (four times before) and building each body once a state (`whole`
  once, `all` three times: sharp, with the pockets' rounds and with its own), and an
  edit to one plate of two to lowering again only the other's regions.  The 204-face plate of the
  issue (`--where all.volume`, release `solventc`) ran 260 s before this and 134 s after, on a
  quiet machine, and 76 s once the body's seams were read with the body (131 s without, the least
  of three each, interleaved, at a load of 3 to 9 on four cores); its 102-face one 66 s, 36 s and
  33 s.
  **An evaluated solid is keyed on its shape, and a solid that only moved is moved** (#412):
  `Caches::solid` keeps each evaluation against a `solid::ShapeKey` — what `reads` reads (a
  region's term reading each entity it measures by its kind, `reads::entity_reads`: a face by its
  loops and its plane, a plane by its attitude, a curve by its numbers, its points where they
  stand and their planes — never a face's number taken for a plane's, which read another plane's
  pose into a countersink's key and panicked where faces outnumber planes, #948), but
  every plane's pose rewritten relative to a reference plane (the first face's, found as
  `frame_origin` finds the origin), and that plane's world pose apart.  Two keys of one shape
  (`same_shape`: every number within the solve's step tolerance, `solve::XTOL`, of the larger or
  of the key's reach — the largest world number a pose in it was worked from — #498: a solve
  that settles a part it does not move, a drag's polish, leaves it anywhere a step it would not
  take away, and a nested frame's relative pose is worked through the world; a stand leaves what
  the parameter does not reach to the bit, `follow::Still`) are one solid moved rigidly:
  `Sketch::evaluated_solid` hands back the same `Shape` (`Rc`'d: boundary, mesh, edges,
  classifier) under the placement `solid::Rigid::between` the two reference poses makes, never
  building it again; the same pose within that tolerance is the evaluation itself.  **What a solid
  reads of points, lines, axes, planes and motions about them is read relative to that plane too**
  (#1371) — a region's terms, a face carried up a screw, a generating sweep's motion, a
  revolution's axis in space — so a part made of any of them, drawn in a component whose frame a
  parameter moves, is built once and moved, where it was built again at every sample of a sweep (a
  fan's web, its arms carried up a screw, 5 s a time); a solid of no face is read relative to the
  first plane its regions are drawn in (`reads::reference`).  Its exact B-rep, asked where two
  solids touch, is likewise its build moved (`Caches::exact_moved`, `Sketch::own_exact`; from where
  it was built, so no move adds to another), and whether it is the field's is asked of a shape once
  (`Caches::swept_moved`).  `rigid_solids.rs`'s
  `a_solid_of_regions_drawn_in_a_moving_frame_is_moved_and_not_built_again` and
  `a_swept_cut_and_a_revolution_drawn_in_a_moving_frame_are_moved_and_not_built_again`,
  `interference.rs`'s `a_solid_a_parameter_only_moves_is_built_once_for_the_sweep`.
  **A solid reading anything else in the world has its pose in its shape** (`Poses::world`): a
  face family's stations, a motion read off a march or along a path, a panel's rails, a given
  body, a face's point in space or another plane, any curve —
  conservative, so such a solid is reused only where it stands where it stood.  **But a placement
  carries its source whatever the source reads**: a placed solid's source is read relative to the
  reference where the placement puts it, and one that reads the world itself (a gear cut
  out of traced curves, a face family) is keyed as it is stated, in the world, beside the placement's
  pose relative to the reference — the same source at the same relative pose being that solid
  moved.  A solid of no face or plane is read relative to the page carried by the placements it is
  (`reads::placing`).  So a gear placed at a frame a parameter turns is built once and moved at
  each instant (`a_placed_solid_whose_source_stands_in_the_world_is_moved_where_stood`; the shaft
  drive's bevel pair, rolled over a claim's 37 samples, was built 37 times, 29 minutes where it
  now takes 43 s).
  `EvaluatedSolid`'s placement is a rotation and a translation (`to_world = R·p + origin`; `None`
  for a fresh one, bit for bit what it was): its own outputs (`boundary`, `bounds`, `edges`, `mesh`,
  `face_edges`, `round_features`) are the shape's; `local_basis` turns a view's plane in, so the
  renderer and the dimensions need nothing else; the world outputs (`world_*`, `world_bounds` — the
  turned boundary's own tight box — `stl`, a glTF node through `oriented_mesh`, the ABI's
  `gcs_solid_mesh`/`gcs_solid_normals`) apply it, and a pick or a scene's edges turn the eye in
  (`vector_to_local`).  `Sketch::built_solid` is the lookup without the build:
  it reads the evaluations remembered and no operand's route, each saying whether it is its field's
  (`SolidSlot::swept`), since `has_sweep` lowers every round to answer (#1875).
  `tests/rigid_solids.rs` is the gate: the V-twin stood round its crank reuses the disc's,
  cylinders' and pistons' evaluations, each equal to a fresh one where it stands (volume, faces,
  bounds and round features, its boundary on the fresh one's within the two sags), the plate the
  very solid it was, home again the evaluations built there, and a rim made larger built again.
  `bench scrub` (in `make bench`) times a step: the stand against the objects asked for where it
  leaves them and against the same built afresh — 5 ms, 1.5 ms and 507 ms on the V-twin when this
  landed, so a step is the stand.
  **Solids of one binding are one evaluation placed** (#566, [0.177]): a closed instance's solids
  are a function of its definition and its arguments, in the frame it stands in, so the language
  stamps each solid one makes with an opaque key and where the instance stands
  (`model::Binding`: the key, the instance's prefix `at`, its frame, and the turn of the `ring`
  copy it is in; `program::bound::stamp`, from `flatten::Bound`) — the core reads nothing else of
  Solvent.  Of the solids sharing a key, the first by index is the representative; every other
  is it placed (`Sketch::bound`: the motion `Rigid::between` the two instances' poses,
  `Sketch::binding_pose` — the frame's basis, the world's axes for none, turned about the ring's
  centre as the copy's entities are, `Turn`).  `evaluated_solid` and `built_solid` ask
  `placed_solid` before the per-index memo: the representative's `Shape` renamed once from its
  instance's names to the copy's (`EvaluatedSolid::renamed`, `Renamed`: a serial of its own,
  kept while the representative is that shape) and moved by the motion (`placed`), remembered in
  `Caches::placed` as a `Placement`: the representative's evaluation by identity and the motion.
  `exact_solid` places the representative's B-rep likewise (`Exact::placed`, `Caches::placed_exact`),
  and a recipe reaching a solid of a binding several share takes its B-rep from `exact_solid`,
  moved into its place (`exact::build`, `Sketch::shared`) — and so any body a recipe reaches, shared
  or not, so that bodies built one of another (a hull, its well cut, what stands on it united) are
  each built once, their rounds rolled once — and the export of a body that stands on others is the
  one the drawing holds (`export::static_part`;
  `held_still::an_export_builds_no_body_the_drawing_has`), where one that stands on none is built
  from its recipe where it stands, its numbers the drawing's —
  so a union of a ring's instances builds
  one; but a body's rounds and chamfers are the recipe's own node, never the region's own build,
  since the first stands there for every one no name was given (`cad::Walk::lump`), and its own
  build is its own pieces alone (#904 A16: a blank placed twice lost its second chamfer;
  `bindings::a_body_two_instances_share_keeps_every_one_of_its_rounds`) — its faces named in their two halves again (`Exact::halved`, as the export's mirrored
  blank takes one too), so the body's
  faces read by their routes (`joint[1].pad.cd`), and a round over a closed instance's faces in a
  frame rounds them (#760: through it they read as their keys, `#41.1.joint.pad.cd`, which no path
  names).  A key holds only while it does (`Sketch::shares_where`): a solid reaching one its instance did
  not make (a tool joined from outside) or a swept one is its own.  **And only between solids the
  whole drawing leaves made alike** (#1948, `Sketch::alike`): a statement outside the component may
  join an instance's solid to another of the same instance (`one.boss union one.body`), which
  reaches nothing foreign and changes that instance alone.  So two solids of one key are one
  evaluation where they are made of the same operands by the same words, each the other's under its
  own instance, all the way down, the bodies whose faces they read among them — and where the bodies
  the solve reads to draw either instance are (`Sketch::sizing`: a driven `volume(…) body`, a
  driving scenario's), since one changed draws every solid of its instance anew.  The
  representative is the first by index of those made alike, so of three instances with one changed the
  other two are one evaluation still, and two changed alike are one.  Every reader goes by it: the
  evaluation, `exact_solid`, the page's jobs, glTF, `--step` of a solid made of a changed one,
  `--step-assembly`'s parts and the cut list's rows (`stock::rows`, and so `--flat`); a part's
  colour is its binding's still.  Gate: `tests/instance_statements.rs`
  (`a_boss_joined_to_one_instance_is_not_the_others`,
  `every_statement_changes_the_instance_it_is_said_of`,
  `a_solid_drawn_by_a_measure_of_a_changed_body_is_its_own`).  **And only where the two came to one
  root** (#2018, `Sketch::stand_alike`, `model/stands.rs`): a bound or a `ccw` outside the component may
  choose the root of one instance, which changes no word of what its solids are made of, so what each
  is made of is compared too — every point, direction, size and ordinate it reaches, in the frame of
  its own instance (`binding_pose`), the two walks of one definition meeting the same things in the
  same order, within `stands::ALIKE` of the largest coordinate they were worked from.  It is asked of
  each solid and not of the instance, so what the root does not reach is one evaluation still.  Gate:
  `instances_at_two_roots_are_two_figures`, `a_mirrored_instance_at_another_root_is_its_own`,
  `a_claim_reads_the_root_its_own_instance_came_to`.  To the exact export a
  swept body is not its own: a closed instance's whose motions are the instance's own is its binding's first
  unmirrored solid's build placed, built once a drawing and tolerance (`Sketch::bound_where`,
  `Caches::swept_exact`, `brep::export::exact`;
  `swept_speed::two_closed_instances_of_a_swept_gear_are_built_once_and_placed`) —
  and followed on from there: **a swept solid that only says another is a copy of it** (#668,
  `Sketch::copied`), whether it is a placement of it (`x in f`, `x at τ`) or a body of its stock and
  nothing more (`gear := solid(g.gear)`), through as many of these and as many bindings as there are
  to the one solid the build is of; so nine planets, each made in an instance of its own numbers
  (unequal keys) about a gear of one binding, turned to its own mesh and carried to its place, are
  one job to a page (`Sketch::object_jobs`), one part to an assembly and one to the cut list and the
  palette (a drawing's `fill` stays the one instance's it names, below).  Its faces are named as its own build names them, by the body each was made in, under its
  own instance's prefix (`model::Naming`), and routed by the steps it is said through.  A mirrored
  solid ends the chain (it is its own evaluation reflected), and so does a sweep that is no body.
  A solid with no sweep is its binding's alone: a placement of one names its faces its own, and is
  its own evaluation (`swept_speed::gears_that_only_say_one_gear_are_one_build`) — a solid redefined where it
  stands (`Sketch::redefine`: `join_body`, `set_prism`, `set_turn`, a stratum's body) loses its
  stamp, a refusal of the representative's is asked of the copy itself, and
  `graft` drops the stamp.  Keyed by provenance, never by content: equal content is the tests'
  claim, not the lookup's.  `tests/bindings.rs` is the gate
  (`two_closed_instances_with_equal_arguments_in_two_frames_are_built_once`,
  `a_copy_whose_frame_moves_is_placed_again_and_not_built`,
  `unequal_arguments_are_two_builds_and_an_open_instance_is_built_as_its_own`,
  `a_ring_of_instances_is_built_once_and_each_copy_stands_turned`,
  `a_union_of_a_rings_instances_builds_one_of_them`): one build said to a listener, each placed
  copy what a fresh evaluation of its own solid makes (volume, faces by name, every mesh corner and
  the bounds within 10⁻⁹ mm).  The hub motor's magnets and slot cutters are two
  bindings under 95 placements: 243 B-rep nodes built for the assembly's run before, 97 after, its
  wall time unchanged (the leaf prisms were cheap).
  **A mirrored instance's solid is its body's evaluation reflected** (#578, [0.178]): the
  language stamps each solid a mirrored instance makes, however deep in its body, with that
  instance's binding — the key it shares with the same binding unmirrored — and `Binding::mirror`,
  the axis of the frame it stands in its image reverses (0 its `u`, 1 its `v`, 2 its normal).  The
  solid's own entities are the preimage's, solved where the body stands unmirrored, so it is its
  binding's representative's own evaluation (`Sketch::own_solid`, the memo, its binding unread)
  carried where its preimage stands and reflected in the frame's plane square to the axis
  (`Sketch::bound`: `Bound::raw` the motion between the two poses, `Bound::motion` that after
  its `mirror`, a `Rigid::reflection`; a mirrored solid is always bound, `Bound::tried` falling
  back to its own preimage reflected where the representative does not build).  So a left and a right of one binding are one build (`placed_solid`), whichever
  comes first, and `exact_solid` places the representative's own B-rep by the improper motion
  (`Exact::placed` reflects it, `Brep::reflected`); `exact_preimage` is the B-rep where the preimage
  stands, which the solid's own evaluation, its built field and its faces read, and a recipe of one
  of the instance's solids takes an operand of its own instance shared with others as that; a
  mirrored operand of another instance is taken as it is published (`exact::build`), and the memo
  of a body reading one says it is reflected (`reads::reads_from`), so a face of the body a round
  read before the instance was stamped is not taken for one read after
  (`mirrored::a_round_meets_a_mirrored_solid_where_its_image_is`).  The
  placement's rotation is improper (`EvaluatedSolid::improper`): the shape is shared and its own
  outputs are unchanged, and every world output written as polygons or triangles turns its winding
  so a face still faces out — `world_boundary`, `oriented_mesh` (STL, glTF, `world_mesh`, and the
  ABI's `gcs_solid_mesh`/`gcs_solid_normals`), a claim's `relative` read of one against another
  (wound back where exactly one is reflected); a host placing the shape by `matrix()` reads a
  determinant −1, which three.js and glTF wind by.  The native export takes a body that reaches a
  mirrored solid among its operands as the core publishes it (`export::exact` reads
  `exact_solid`, the body's own or an outside one built of it; one with a sweep in it is refused).
  **A mirrored instance's solid read from outside the instance is its image, whoever reads it**
  (#1835, `Sketch::reads_reflected`): a sweep's tool (`cad::tool_brep`), a recipe
  (`Walk::emit`, the image given built, `cad::image`), a material field and what is read of it
  (`field::document::read`, the roll's interval, admission's blank), and the accuracy meter.  A
  solid of the same instance is read where its preimage stands and reflected with the whole.
  `MaterialField::read` and `Builder` keep that frame of a mirrored root, and `published`, the
  meter and the field-meshed STL are the root as it stands in the drawing.  What reads a solid's
  faces off its definition (a turned face, a planar pocket, `faces::path`'s analytic surfaces)
  refuses such an operand by name, and so does a sweep inside a mirrored instance read from
  outside it.  Gates: `mirrored::a_mirrored_tool_cuts_where_its_image_is`,
  `mirrored::a_field_and_a_meter_read_a_mirrored_tool_where_its_image_is`.  Volume, mass
  and `clear` read the shape, unchanged.  `tests/mirrored.rs` is the gate
  (`every_image_vertex_is_its_preimages_reflection_and_the_volume_is_equal`: in each of the three
  planes, every exact vertex the right's reflected, the volume equal, the check holding, the mesh
  wound outward; `a_left_and_a_right_of_one_binding_build_once`, either order;
  `a_body_built_of_a_mirrored_solid_reads_it_reflected`, in the core and the export alike).  The hub motor's
  covers and its bearings, spacers and locknuts are mirrored: 17 builds for its objects before, 14
  after (three figures under six placements), every one of its 226 solids' vertices the same to
  5·10⁻¹² mm.
  **A solid mirrored by name is a solid of its own** (#1056, [0.310]; `SolidDef::Mirrored`: its source
  and the world axis reversed): no unknown, no operand of its own statement, and its source as the
  whole drawing leaves it.  It is a placement by an improper pose wherever a placement is read: the
  recipe's `Node::Placed` with a reflection's matrix, the document's leaves read through `Put` (its
  facets' loops walked the other way), a field's `Snapshot::reflected`, a bound's
  `MotionBounds::reflection`.  Named by itself it is an object, whatever its source is; one an
  instance's image holds is an object only where its source is (`program::mirrors::roles`).  A body
  that cuts sweeps is built once and its image that build reflected (`cad::placed_swept`,
  `Exact::placed`: whole, its sector's pattern not kept), in the export, the display and what the
  drawing is supplied; the image of a sweep itself cuts nothing yet, refused by name
  (`cad::swept_cut`).  A face of an image is read off its source and is no operand.  Gates:
  `mirrored::a_solid_is_mirrored_by_name`, `mirrored::a_named_image_is_a_part_of_an_assembly`,
  `mirrored::a_swept_bodys_image_is_its_build_reflected`;
  a loft's, `mirrored::a_mirrored_loft_is_its_reflection` (#1689).
  **A boolean takes its operands whole and gives back what it did not cut whole** (`csg.rs`,
  #313).  Each operand's polygons are clipped against the *other's* tree, never handed back as
  their own tree cut them (a ring's inner wall's planes cross its caps: 3,600 facets came back as
  140,000 pieces and fed every later boolean); a polygon whose pieces still cover its area is put
  back whole (`rejoin`); two operands whose boxes lie apart are concatenated.  A run of unions is
  one n-ary union (`union_all`: the operands lying apart grouped first, then the two smallest), and
  `s − a − b − …` is `s` less their union, so a pattern on a large solid builds its tree once.
  `tests/solid.rs`'s `a_pattern_on_two_rings_is_put_together_once` holds the volume to arithmetic
  and the pieces to fewer than twice the facets.
  **The classifier must read the facets the candidates are cut from** (against the true circle a
  bore's wall vanishes).  **A BSP prunes what a split loop cannot** (`csg.rs`): splitting every
  facet by every plane goes as the square of the facets.  **No coordinate snap grid**; `EPS`, four
  orders coarser than the solve's noise, and `same_plane` (near-coincident planes read as one; a
  facet is never split by its own plane) keep the classifier out of the gap.
  **A face is a loop walked in order**: an arc entered by its `end` is walked backwards over the
  same stretch of circle, never forwards over the rest (*how far* is the arc's, *which way* the
  walk's).  **A radius is read by its magnitude**: an arc's and a circle's rows read their radius
  squared or as a point's distance, so a solve may leave it negative, and every reader of a
  solid — the CAD recipe's circle (`solid/cad.rs`), a revolved patch's meridian
  (`solid/surface.rs`), admission's ball — takes its absolute value, the arc's angles being its
  own ends'.  **A triangle with no plane stands off the surface by its distance from its sides**
  (`brep::mesh::off_at`): a sphere's first triangles join its seam's samples either side of it,
  two corners one point, and read by its plane's distance such a strip stood off by nothing, was
  never refined and was dropped, the whole face with it.  `tests/seated_ball.rs` is the gate: a
  solved radius flipped builds the solid of the positive radius, and a ball seated in another
  frame (finding 19 of `shaft_drive`'s README, a bearing's balls) meshes whole.
  **A profile's corners are the drawing's points** (`solid/cad.rs`'s `arc_through`, #63): an edge
  and the next share a point, and the solve holds an arc to it within a tolerance the whole
  drawing's size sets, where a kernel closes the corner to one the profile's sets, so a small part
  of a large drawing was refused, "loop 0 does not close", for a miss of 1.1e-8 mm.  A line and a
  fitted curve end at their points as drawn; an arc that misses one of its own by more than a
  quarter of the kernel's tolerance is written as the circle through both, its centre the nearest
  such to the solved one's.  One within that is written as solved, to the last digit, and one out
  by more than a solved drawing's may be (`solve::SOLVED` of its extent) is written as solved too,
  the kernel's to refuse.  Gates: `revolve::a_small_turned_part_of_a_large_drawing_closes_at_its_arcs`
  and, slow, `benchy::the_chimney_is_built_alone_out_of_the_boat`.
  `tests/solid.rs` is the gate and checks against **arithmetic, not a second kernel**: a block is
  `w·h·d`, a bore takes exactly its faceted polygon, a flush bore and one drilled past are one
  solid, a boss's shared face counts once, a revolution is Pappus.  `tests/solid_lang.rs` holds
  the language, `tests/derived.rs` the pictures.
- **Solids as sets** (#737, [0.199], Solvent §6.9).  `solid(S)` is the one constructor, the points
  inside a set, and `solid()` the empty body; the language has no prism, draft or revolution of its
  own.  A set may be written in place in the brackets — a set literal, or a family's call, its
  argument a `face(…)` written in place (`std.solids.Through(face(hole))`) — made its own
  statement under a key the source cannot write (`parser/statements.rs::hoist_in_place`, #745),
  read where it is written: no token is rewritten.  Each such statement names the statement whose
  text holds it, `Chained::InPlace(host)` — the solid's, or the call a face is given to — and every
  reader asks that, never the key's spelling: the flat printer writes each where its host reads
  it (`syntax/print.rs::in_place`, the program's statements kept), the outline puts a face's row
  under its solid's (`overview/outline.rs::solid_written_in`), the gestures find the call and its
  face (`edit/solids.rs::reworded`), and W202 tells a bare call from one held in place.  The
  old labels (`depth: from: to: draft: about: sweep: sense: through:`) are E001, the message
  naming the replacement written from the document's own arguments, and `sweep(…)` is retired the
  same way (`syntax::print::solid_word`/`sweep_text` spell them).  **The words are
  `rust/lib/std/solids.sv`** (`use std.solids`): `Prism(section, from, to)`, `Drafted(section,
  from, to, draft)`, `Revolution(section, about, from = 0deg, to = 360deg)` (`p coincident(under: about,
  over t in (from, to)) section`: a line named `under:` is the turn about it,
  `motions::turn_about`, a motion minted once a line and holding nothing, frames.md),
  `Through(section)` (`{ p | p inside section }`), `Between(section, along, from, to)` (#310,
  [0.246]: a prism's extent stated along an axis from the world's origin, recognised as the prism
  along the section's normal where axis, origin and plane are held and square to each other —
  `solid::defined::along_the_normal`, gate `an_extent_along_an_axis_is_the_prism_along_the_normal`;
  a solved or a leaning direction stays a region) and `Countersink(rim, angle)` (#765, [0.201]:
  `Drafted`'s lean at `tan(angle / 2)` and the one ordinate `<= 0mm`, the cone under a rim to its
  point; no prism for want of a far ordinate, it stays a region the meridian folds about a whole
  circle, [sets.md](sets.md), its faces `near` and the rim's edge), and `Tube(about, at, r, bore, from,
  to)` (#904 C6, [0.263]: two distances of a line and two ordinates along it, a region its meridian
  builds exactly; `a_tube_is_its_four_rows`).  **They are recognised by their terms, never by
  a word's name** (`gcs-solve/src/solid/defined.rs`, `recognised`, called from
  `program/solids/build.rs`'s `region`): a section between two stated ordinates along its own
  plane's normal is `SolidDef::Prism`; with the lean term a drafted prism (the angle read to a
  billionth of a degree); a face's patch swept by a turn about a line in its plane
  (`MotionDef::Rotation`/`Joint`, no advance) over an interval one end of which is nothing is
  `SolidDef::Revolve` (an end below nothing `Sense::Cw`; a whole turn exactly `TAU`); an unbounded
  section alone is `SolidDef::Through { face }` (by hand, `defined.rs`'s `through`;
  `std.solids.Through` read so by `flatten/said.rs` below), which **names
  no body** (#746): the evaluator — the faceted term (`solid::document`), the field
  (`solid/field/document.rs`), the exact recipe's `through` node and the native host — bounds it
  by its context, spanning along its normal the material of every body it, or a copy of it placed
  at a roll, is cut from or kept in common with (`solid::uses`), each read from where that copy's
  placement puts the section (`document::through_span`; the recipe's `uses`, a `matrix` each),
  so one pin goes through any number of bodies and a pattern's copies each through their own;
  cut from none it is E080 at its declaration.  So the same set written by hand builds identically — the same exactness,
  face names, volume, STEP and STL bytes.  A number a term reads from an unknown is no stated
  ordinate.  A set none of these recognises stays a region (`solid::region`, [sets.md](sets.md)),
  read point by point — shown, meshed, measured — its exact export refused by the region's own
  routes.  **The faces are named by what bounds them**, one rule (`defined.rs`'s module doc) for
  `std`'s words and a set written by hand: a section's sides by the edges they are swept from; of
  two ordinates the greater bounds `near`, the lesser `far`; a turn short of a whole one is capped
  `start` and `end`.  **Before the solid is built, the flattener reads the same sets as the sweep
  they say** (`flatten/said.rs`, the precedent the developables' `sheet_body` set): a set's body —
  a family's with its formals bound to the call's arguments as written (`said::binding`), or one
  written by hand in the solid's own scope, its names what they name there (`said::Bound::Own`,
  `Walk::said_by_hand`, #744) — that is a section between two ordinates, the drafted lean, a face's
  patch turned about a line, or a section alone (naming no body, #746) is written out
  as `syntax::Sweep::Prism`/`Revolve`/`Through` — **and one that says what a body occupies under a
  motion**, `some t in (a, b): p in tool at(under: m) t` (or `t` a declared parameter, or `some t`,
  the whole roll), as `Swept`/`Rolled`, so `w := { … }` and `solid(w)`, or a family's instance, is
  the solid `solid({ … })` is, **and a face family**, `some s: p in Station(…).f at s`
  (`said::family`, read by `Walk::family_said` before the station it draws; no family's body says
  one, its parameter being the document's).  There is no other reader of a set's text: the parser
  hoists the set written in place and says nothing of it (#744)
  (`tests/solids_as_sets.rs`, `a_swept_set_is_the_same_solid_named`,
  `a_face_familys_set_is_the_same_solid_named`,
  `a_documents_swept_set_is_the_same_solid_named`) — so every reader
  of a solid's text before it is built reads it as one: a prism's sides for an envelope
  (`generated.rs`), a revolution's named side (`envelopes.rs`, `surface(S, e)`), a sketch's
  carriers on a face (`flatten/faces.rs`), the gestures' resizing (`edit::solids::reworded`, which
  reads the call's family's set, or one written by hand there, through `said` and rewrites it as
  the `std.solids` word saying the new sweep); and no probe is made, so the solve is the old spelling's to the bit,
  whichever is written.  **A revolution carries its interval as written** (#747), `Sweep::Revolve
  { axis, from, to }`: which end is nothing, how far and which way are what the ends evaluate to,
  decided in `program/solids/build.rs`'s `revolve` by `model::turn_between` (the reading
  `defined.rs` shares), so `to: 2 * pi * 1rad` is `to: 360deg` and `from: 0rad` is no end at all; a
  turn from the greater roll to the lesser is E040, one of nothing E080.  One off its face is held
  to the first where it is made a term of its region (`relations::swept_term`, the same words by
  `build::runs_back`; `tests/revolve.rs`, `a_turn_off_its_face_written_backwards_is_refused`), and
  its ends are numbers no unknown reads, so no solve turns one round.  The flattener decides
  nothing on text: it keeps the set only where the same number evaluator reads both ends and
  neither is nothing (`Walk::off_its_face`) — a turn off its face, which no sweep of the
  evaluator's is, so it stays the region it was; the turn gesture takes a number for it and sends
  an expression to where it is written.  `tests/revolve.rs`'s
  `an_interval_is_read_by_its_numbers_not_its_text` is the gate.  (An evaluator's revolution that
  carries the interval itself, turned `from` and swept `to − from`, would build such a turn exactly
  and retire the exception.)  **Nothing recognises a sweep from a word's name or a statement's
  printed text**: a section is within its face by its side (`Written::side`, so `inside` and its lowered
  `coincident(<=)` alike), and the draft by the bound's tree — `Bin(Sub, distance(p, x),
  distance(p, y))` at least a product, either way round, of `distance(p, F)` and a number whose
  expression is the one call `tan(θ)` (`said::lean_of`).  **Each number and each name is read
  where it is written** (#744, [0.309]): what a call gives where the call stands, and a number the
  family writes itself — a formal under arithmetic (`-t`, `2 * t`), a constant of its file
  — where the family is (`said::Reads`, `Walk::said_number`), never in the solid's scope,
  which may call something else by the same name.  A solid standing in another scope than the
  call (`solid(q.w)`, a set handed to a component) reads what the set names through an alias made
  there (`Walk::said_elsewhere`, `keys::said_name`) and its numbers there.  A number of the
  family's that comes to none there — over an unknown — leaves the set to the elaborator, which
  applies its body in its own scope (`a_familys_numbers_are_read_where_the_family_is`,
  `a_set_made_elsewhere_keeps_what_it_was_given`, `a_family_under_arithmetic_is_sketched_on`).
  **Which facts make which sweep is one table** (#744, [0.381], `solid::says`): the reader of the
  text and `defined.rs`, which reads the solved terms, each put what a set says of its point in a
  `Says` — the section, the ordinates, the lean, the turn — and `Says::shape` decides.
  **A set is read through what it is written over**: a set it says its point is in (`p in w`, `p in
  std.solids.Prism(…)`, a set of its own body) by what that one says, in this one's words
  (`Reader::gather`, `Gathered::over`), in the scope it was made in; a number it names itself (`lo
  := -t`) by its text.  Two things a name does not say are read off the statements walked: **an
  ordinate along a world axis** (`std.solids.Between`) where the section is drawn straight in one of
  the world's planes square to it (`Walk::squared`, from the datums' own declarations), and **the
  line a frame turns about** (`under: turn`) from what holds its joint, the interval at the joint's
  ratio (`Walk::turning`), its statements walked before the solid wherever they are written
  (`above::Over::joint`).  What only the solve knows — an ordinate from a point the drawing places
  or along a line of it, a joint held any other way — is left to `defined.rs`, which builds the
  same solid; a sketch on its faces is E040, saying they are not known before the solve.  **A set
  made in another scope is read there** (`Walk::said_where_made`): one written by hand in a
  component (`solid(k.w)`), and one that says only `p in k.w`.  One that says that and something of
  its own besides is in the words of two scopes, and is left with those
  (`a_set_made_elsewhere_keeps_what_it_was_given`,
  `a_prism_however_it_is_written_is_sketched_on`,
  `a_revolution_however_it_is_written_is_read_as_one`,
  `a_set_over_what_is_no_sweep_is_not_read_as_one`).  `tests/solids_as_sets.rs` is the
  gate (each word against its set by hand, a set by hand adding nothing to the solve and sketched
  on, a revolution by hand's named side, a draft read off its tree, a through prism bounded by
  what it cuts — two bodies at different heights, a copy through its own — the retired labels naming the set), and `tests/extrude.rs`'s
  `a_family_saying_a_prism_is_resized_by_its_set` the gestures'.
- **A tool through everything is ended by its bodies' material, and by no round rolled on them**
  (#1891, `cad::Walk::rolled`).  A prism through everything, and a set of no end kept with a body, is
  written in the recipe over the stock and additions of the bodies it is applied to
  (`document::material_of`), a late term among them — a pad read off a face of the body, which may
  stand well past the rest of it — but for a fillet or a chamfer rolled along a traced run.  That one
  is built against the body as its other terms make it, the tool's cut among them, so it waits on the
  tool: named as the tool's material, each waited on the other and the export ran out of stack.
  **The tool goes through it all the same**: what a ball adds lies between the ball and the faces it
  touches, farthest any way at a point of one of those, so within the box of the material the tool is
  ended by.  So one leaves out every rolled round, the tool's own bodies' or another's, whichever is
  written first.  And **a placed copy of such a tool is keyed where it stands**
  (`reads::ended_by_reader`): its tool is read with the body's material, the round there with the body
  it rounds, and that with the copy, which read relative to each copy in turn never ended.  What cycle
  a recipe is still written with is refused by a solid of it
  ([kernel.md](../../rust/cad-kernel/contract/kernel.md)), before any body among its nodes is asked of
  its own recipe (`exact::nodes`).  `tests/through_rounds.rs` is the gate, each case against the same
  drawing with a drill that states its ends.
- **Which member of a set is written first decides nothing** (#1911, `defined::stock_ended`).
  `{ q | q in slot; q in plate }`, `slot` a prism through everything, is `{ q | q in plate; q in slot }`:
  a body's stock is the first solid its points are in, a stock is no use of a tool (`solid::uses`), and
  a stock with no end of its own — a prism or a roll through everything, a set its terms do not close, a
  copy of one — changes places with the first solid the body is kept within that has an end.  Asked
  once every solid is built and before any statement joins it, so what is put on the body is put on the
  same one in either order; and again once they have, for a body kept in common by a statement
  (`body := solid(slot)`, `plate common body`), where nothing is in union with the stock but what reads
  the body's faces.  **What nothing ends is refused** (`defined::unended`, E080 at its declaration): a
  tool applied to no body, or only to bodies of such tools that do not end each other, so two prisms
  through everything that run one way are both refused, whichever is first (two that cross end each
  other, below).  Both are asked before the drawing is solved, so a set a number still to be
  found sizes (a cylinder with a point stated on it) ends what nothing else does (`defined::Unsolved`).
  **And what an `or` is kept within ends each of its members that has no end** (#1935).  `{ q | q in
  slot or q in block; q in plate }` is `{ q | q in both or q in block; q in plate }`, `both := { q | q in
  plate; q in slot }`: one set, so each such member is kept within the first solid the body is kept
  within that has an end, as a body of its own pushed past the last solid under the body's name
  (`trimmed`'s way), which ends it as it ends any tool kept with it and names its faces as they were
  (`body.slot.e`).  So in every order of the `or` and of the set, and for what the statements keep
  (`plate common body`).  `tests/through_first.rs` is the gate.
- **A member with no end is ended by whatever its set is kept within that has one, a plain set too**
  (#1953).  Four readings make it so, each of the whole set and none of the order it is written in:
  - **A set that names a solid whole is a body of solids**, however many `or`s and terms that read no
    face it has (`defined::trimmed`): the first `or` its stock and what is in union with it, every other
    a body pushed and kept in common with it, its plain terms one region so kept (`low`, a ball), a plain
    set that is a member of an `or` a region pushed.  An `or` with a member outside a solid, `q in a
    or q not in b`, is outside `b` less `a`, so it is cut and adds nothing.  A set that reads a face, and
    one of plain sets alone, stay the region they are.
  - **Plain sets with no end of their own end what they close about** (`document::closings`): two
    half-spaces across a prism through everything, a cylinder lying across it.  The prism's four sides,
    each where its section is, and the planes about every plain set the bodies it is material of are
    kept within leave a box (`polytope_box`), and the prism is run past that, the recipe's `Use::reach`.
    No length stands in for none: where they leave a way out there is no box.  The box is read of the solved
    drawing.  Before it, only the directions the drawing holds say there is one (`defined::Way`), and a
    tool is refused only where no turning of the others could close it: a line's hint may lie in the
    section it is solved square to.  What the solve then leaves open is refused in the same words
    (`defined::open_as_it_stands`, `a_direction_the_solve_finds_is_not_read_of_its_hint`).
  - **Two prisms through everything that cross end each other** (#1968).  What they have in common is
    within the four sides about each, eight planes that leave no way out unless the two run one way, so
    the sides of a prism are among the planes that close about another it is kept with
    (`defined::planes_of`), and the box they leave is the one above: found, and no length picked for it.
    The sides hold a section of straight sides, arcs and conics exactly, and one read in chords (a
    spline) out past what its chords may leave (`field::section_slack`).  **A prism kept with its own
    copy, turned**, is ended so too, and goes past the box wherever it stands in the body, by the copy as
    well as where it is written (`document::material_about`).  Two that run one way, or a prism and
    its copy moved along it, are refused as what nothing ends is: whether two cross is read of the
    solved drawing where the drawing does not hold it.  `tests/crossing_prisms.rs` is the gate.
  - **A prism its own set ends one way**, `half := solid({ q | q in Through(sec); q in bot })`, is the
    prism kept in common with `bot`, and is ended the other way as the prism is.
  - **A body whose material has no end is a tool with none** (`document::Holders`): `both := solid({ q | q in
    slot or q in block })` is ended by what it is cut from or kept in common with, itself or by a
    copy, and so are its members (`each_use`).  A body has an end where anything it is kept within has,
    or *all* it is made of (`defined::Ends`).

  **What nothing ends is refused once, at the member** (E080), or at the solid whose own set is a prism
  ended one way, and no warning of the diagnosis says it again of what is made over it or ended by it.
  What a mirrored instance made is ended, read from outside it, where that reads it: the reflection is a
  step of the use as a placement is (`each_use`'s `Step::Image`).  `tests/endless_members.rs` is the gate,
  each volume its closed form in every order; the kernel's is `a_box_ends_a_set_as_material_does`.
- **What a tool with no end cuts ends the cut, not the tool** (#1966, `solid::endless`).  A prism through
  everything, a roll through everything and a set its terms do not close are run, by the evaluator, past
  the material of the bodies they are applied to.  How far is nothing of the drawing's, so nothing else
  is made of it:
  - **A copy or a body made of one is refused unless something ends it** (`endless::unended`, E080 at its
    declaration, one made of itself E041): a body with an end that it is cut from or kept with, or
    what it is part of.  `slot cut plate`, `body := solid(slot)` refuses `body`, as it is refused where
    `slot` cuts nothing (there by the name of `slot`).  The innermost is refused, once; and what the
    solve leaves open is refused in the same words of the solved drawing (`unended_as_it_stands`).
  - **No solid with no end of its own is read as one** (`endless::held`), a tool that cuts soundly
    among them: not evaluated, meshed, drawn, sectioned, exported or written, its volume and `--where`
    not built, a claim of it undecided, and it is no object (`model::objects`) where only its copies
    cut.  `Sketch::exact_part` and `export::exact_part` are the part of a body it cuts, which is ended.
  - **No set reads the whole of one, nor an end of a prism through everything** (`endless::reads`): a
    sweep of it, a set at a distance from it, one grown, a round at its `near` or `far`, are refused.  Its
    sides are where they are drawn, and a round along them is the tool's.

  `tests/endless_bodies.rs` is the gate.
- **A body's own set is made first, and what is in `union` with it is added to that** (#1929,
  `Sketch::join_body`).  `boss union body`, `body := solid({ q | q in a; q in b })`, is
  `(a ∩ b) ∪ boss`.  The set is the declaration's, whole where it is written, and a statement elsewhere
  says something of the body it declares: read as the body rule's own lists, the set put its first
  member in the stock and its second in the commons, and the boss was kept within whichever came
  second.  A set read as a region, and `solid(made)` of a body made before, were always read so.
  Word by word:
  - **`union`**: added to what the set makes, whether its members are kept (`q in b`), left out (`q not
    in c`), several (`q in a or q in b`) or a set that reads no face (`q in low`, `trimmed`).  A boss
    fills what `q not in c` leaves out.
  - **`cut` and `common`**: act on the set and on every union, as on any body: `(set ∪ unions) ∖ cuts ∩
    commons`.  With no union they commute with the set's own members, so nothing is set apart.
  - **A round, a chamfer, and whatever else reads the body's faces**: read the body as the set and the
    statements make it, and act after them, fills then cuts (`faces::stratum`).  A round's fill is a
    union that is no reason to set the set apart.  The set itself is no layer of theirs
    (`faces::layer_bodies`), nor is one of a single member, `{ q | q in block }`, which a statement leaves
    as a stock with no term of its own: a round of `hole`'s edge, `hole cut body`, was looked for in the
    block with no hole, and took nothing (W120).  Gate:
    `dead_rounds::a_cut_bodys_edge_is_rounded_whatever_its_set_is_written_as`.
  - **A tool through everything**: a member of the set is ended by the set's other members and never
    goes through the boss; one a statement cuts with is ended by both.  One that is a member may not
    be in `union` with the body too: E041, as where a statement cuts with it.
  - **A member a statement says again** (`b common body`, `c cut body`, `a union body`) is the
    statement's, and acts on the boss as well.
  - **A set that holds another such body** reads it as made, all its statements among it.
  - **`solid(plate)`, `{ q | q in plate }`, `solid()` and a union of solids alone** have no member to
    hold an order with, and keep the body rule as it is: unions first, then cuts, then commons.
  Nothing is ordered by where a statement stands, above the declaration or below it.  `SolidE::own`
  counts the set's members at the head of each of a body's lists (`defined::own_set`, after
  `stock_ended` has ended the stock, so both read one set); the first union that reads no face of the
  body moves them to a body of its name, its stock (`Sketch::make_own_set`), which adds no step to a
  face's route: `body.a.near` and `body.boss.far` are called what they were.  It is no layer of the
  body's rounds (`faces::layer_bodies`).  `preview_body` joins by the same step.
  `tests/set_then_union.rs` is the gate, each case in every order of its members and statements
  against a sum of boxes.
- **A refused solid is nothing, and names no solid** (#1911, `SolidDef::Empty`).  One the elaborator
  refuses once it is declared — a tool nothing ends, an empty body nothing joins, a solid made of
  itself (E041) — keeps its place and its name, and its definition is `Empty`: no operand, no entity,
  no object of the drawing.  So no walk over `SolidE::operands` runs round, with no guard of its own,
  where such a solid once was a body whose stock was itself and any walk unguarded ran out of
  stack.  A reader of it is refused by its name (`model::EMPTY`), and as its cause was said where it is
  declared, neither the diagnosis nor `solid_diagnostics` says it again, only what follows from it
  (N080).  Gates: `through_first::a_prism_nothing_ends_is_refused_by_name_and_read_by_nothing`,
  `through_first::whatever_a_refusal_empties_is_read_by_nothing`.
- **What is made off a body's faces ends no tool where those faces are read** (#1904,
  `faces::standing_on`).  A tool with no end of its own that cuts a body and that body grown, or
  shrunk, or a lid drawn off its faces, or is kept with both, is ended by the material of both, and the
  second's is read off the first's faces as the tool's cut leaves them.  So the stratum of a body
  (`faces::without`), what those faces are read off, leaves each body whose material is made from it
  with no cut and nothing kept with it: none of them is the stratum's, and the tool is ended there by
  the rest.  Everywhere else the tool is ended by every body it is applied to, so it goes through the
  second's whole height, what it is grown by among it.  **In a recipe** the solid grown or shrunk is
  written over that body's boundary, given built (`BodyFaces::given`, the boundary its gate was held
  over), wherever the body's own node would be made from it (`document::made_from`): the tool waits on
  the solid grown, and that on no node the tool cuts.  And a tool's end is no term of the body it cuts,
  so a body cut so is grown exactly as one cut by a drill with ends is (`faces::stratum_is_whole`).
  **A body whose faces are read to make it is refused by its name** wherever it is met
  (`Held::stratum_read`: the bodies being read, shared with every copy of the drawing a stratum is read
  in), and never runs out of stack: one cut by a placed copy of itself grown, which no order of its
  statements makes.  `tests/through_grown.rs` is the gate, against the same drill with ends.
- **A body with no exact build keeps none beside it from being built** (#1912, `document::Apart`).  A
  tool with no end of its own that only cuts bodies, or is kept in common with them, shows no end: past
  the material of each, it leaves the same of it wherever it ends.  So where a solid is not had with each
  such tool ended by every body it is applied to — the material of one refused by its recipe
  (`cad::recipe_walk`), by the kernel (`cad::built`), or as no sound solid (`solid::validate_at`) — it is
  read again with them ended by the bodies it is itself made of: its operands and the bodies its terms
  read the faces of, all the way down.  **No bound on the other's extent is asked for**, so none has to
  be proved: a field's support is a box to size by, not a proof (`region::general`).  The body with no
  exact build is refused still, in its own name.  **An end that shows is every body's**: the tool
  standing as material, or its faces read, is ended by all it is applied to and refused with any of
  them, never made short; asked for itself it is no solid (#1966, above).  Where every body is built
  nothing is read again, and the solid is the one it was.  A cycle is refused however its tools are
  ended.  A roll through everything is found by every body's field all the same (`roll::interval`), so a
  body with no field refuses it.
  `tests/through_inexact.rs` is the gate.
- **What ends a tool is nothing the body it cuts is made of, and is read past a copy of that body**
  (#1913, `document::Materials`).  A tool with no end of its own (a prism or a roll through
  everything, a set of no end kept with a body) that cuts a body, and a body made of a placed copy of
  it or a mirror image, is ended by the copy's material, and the copy is of the body *cut*: read
  whole, the tool was made from itself, and the document was E041.  So a copy whose source leads back
  to the tool is read as its source's own stock and additions, each where the copy puts it, a copy of a
  copy alike.  A cut only takes away, so the tool goes through all the copy holds.  A source may lead
  back through another tool it is cut by, ended by a body the first one cuts.  **Every other copy is one
  source, as it stands**, so nothing else is read or keyed otherwise.  A source so read is left where it
  is made and the tool is moved instead, the copy's motion undone (`document::ends`): one reading of
  where the tool is ended, for the facets, the field and the recipe's `uses`; a roll moves the source's
  field, and a key says the pose in the world (`reads::ending_reads`).  `solid::unmakeable` tells the two
  cycles apart: a body reached from itself by its operands is made of itself; one reached only by what
  ends a tool, a sweep of a body the tool cuts among what it cuts, is E041 too, said of the tool.
  `tests/through_copies.rs` is the gate, against the same drawings with a drill that states its ends.
- **A body kept within half-spaces is the body in common with them** (#953, [0.221],
  `solid::defined::trimmed`, called from `program/solids.rs` once every solid is built).  A
  region whose terms keep it within one solid named whole or more (`p in hull`), outside any
  others named whole, and within terms that read no face — `p in water`, `water :=
  std.sets.HalfSpace(keel, std.z, d: T)` — is the body over those solids, kept in common with a
  region of the other terms pushed as a solid **of the same name** (as `Sketch::as_body` pushes a
  sweep's own stock), so its faces are named from it with no step of their own: the hull's
  `immersed.hull.side`, the waterplane's `immersed.water`.  That region is pushed past **every**
  solid the document declares, once all are built, never between two: every solid declared after
  the body then stands where phase 1 counted it, so a second body kept within the water is read as
  itself, not as the first's region (`tests/hydrostatics.rs`,
  `two_bodies_kept_within_the_water_are_two`), and a later region's terms — read before any solid
  was built — name the solid they were read of: a cap of a ball declared after a body kept above a
  plane is that ball's cap, not the plane's half-space within a box (#993's review, D1,
  `tests/region_solids.rs`, `a_body_kept_within_a_half_space_moves_no_later_solid`; through
  0.229 the region was pushed between them, the resolver's names shifted past it and the terms
  already read were not).  Through 0.220 such a region was read
  by the field alone and no exact construction made of it, so nothing could measure it.  A region
  of half-spaces alone kept with a body (`defined::kept_half`) has no end of its own: it is read
  with none (`region::general`, never folded about an axis, where it would be refused for having
  none), depends on the material of the bodies it is kept with (`document::evaluation_operands`),
  and is built as the kernel's `half` node (`bounded::kept`, `Node::Half`): the block standing on
  its plane over the box of that material — wide and deep enough to hold all of it, so nothing
  but the plane reaches it, exact by construction and so gated by nothing.  **That material is what
  the recipe's walk wrote before the node** (#1869, `Bounded::node`), as a prism through
  everything's is, never a list of the construction's own: a convex edge's fill is lowered to
  nothing and is no node, the rounds built as one are the first one's, and the late unions of the
  trimmed body itself go on after the half-space (`document::material_ending`).  Before that a
  rounded or chamfered body kept within a half-space was refused, "a half-space's
  material not built before it".  What the node still refuses is said by its solid
  (`exact::nodes`), so its statement is found (`tests/region_solids.rs`,
  `a_rounded_body_is_kept_within_a_half_space`, `rolled_rounds_are_kept_within_a_half_space`,
  `a_half_space_with_no_material_is_said_by_its_solid`).  Its height may read
  an unknown a row binds (`TermNumber`, a driving measure's columns, [analysis.md](analysis.md)).
  **Held to** (`tests/hydrostatics.rs`, `the_hull_in_water_is_built_exactly`): the barge's
  immersed body is a `Body`, its faces listed by those paths, its volume `L B T` and its
  waterplane's area `L B`.
- **A set with no end kept with a body is ended by that body** (#1870,
  `solid::defined::kept_endless`).  `solid({ q | q in ring; q not in shaft })` is bounded by the
  ring, whatever `shaft` is: a region of half-spaces, balls, cylinders and cones, within them or
  outside, that a body is kept in common with (the paragraph before) and that its own terms do not
  close (`region::closes`) is read with no end, depends on the body's material and is built over
  it (`bounded::kept`), as a region of half-spaces alone is: a cylinder and a cone the kernel's
  `endless` node, run past the box of that material; a ball whole; a cone wider than square, all
  but the narrow one the other way.  What the region is outside of is taken away — from the rest
  it is within, or from `Endless::Space`, a block holding the material, where it is within
  nothing.  Exact by construction, and gated by nothing.  **A region its terms close is built as
  it was**, by its meridian or its own common, and only then kept in common.  **One used on no
  body is refused** for having no end (E080): nothing else ends it.  A set of any other shape (a
  drawn face's) is still refused where nothing of its own closes it.  Through 0.400
  all but the half-spaces were refused, though the body bounded them.  `tests/region_solids.rs` is
  the gate (`a_body_kept_with_a_set_of_no_end_is_ended_by_its_own_material` and the three after
  it), each volume by hand, and the kernel's `tests/endless_sets.rs`.
- **A solid whose material has no end cuts a body as it is kept with one, and is refused only where
  what comes of it has none** (#1923, #1968, `solid::defined::kept_endless`).  `low := solid(low_half)`, then
  `low cut body`, `q not in low`, or `low` beside a block in one tool: read with no end, and run past
  the material of the bodies it is used on, each as far as its own size asks.  How far is the bodies'
  and is never a number written here, and it shows in no result: no face of it, no corner or triangle,
  and no point of the STEP file stands out past the body.
  - **Which**: a region of half-spaces, balls, cylinders and cones, within them or outside, that its own
    terms do not close; cut from a body, kept in common with one, a copy of either, or material of a tool
    so used.  One its terms do close is the solid it always was.
  - **All that is outside a solid** (`q not in block`, `block` a solid) is a body whose stock is a region
    of no terms, all of space, with `block` cut from it (`defined::laid_out`).  Beside plain sets the
    stock is the region they make.  And an `or` of plain sets alone that leaves a way out
    (`defined::may_end`, by the ways they face, never by how far off they stand) is a body of them; one
    that may have an end, or may once the solve has turned it, is the region it was.
  - **One that cuts a body goes through what joins it late too**, a pad on its faces or a round's fill, as
    a prism through everything does (`document::material_ending`); one kept in common with a body is ended
    by the body's own stratum still, for the round goes on after it.
  - **What ends it is part of its key** (`reads::uses_read`): its boundary is built again where a body it
    cuts grows.
  - **Refused, once, by the name of the solid left with no end** (E080, "`low` has no end: bound it all
    round"): one alone; one in `union` with a body, by a statement or an `or` nothing keeps; one cut from
    another, or kept with another; all that is outside a body, alone.  Two members of one set refused in
    the same words say them once (`refused::solids`, `diagnose::standing_warnings`).

  #1923 had a region cut the body it is written against, and nothing of the rest: a copy, a solid's
  outside and an `or` were refused, or read by the field alone.  `tests/endless_tools.rs` is the
  gate, each tool against its closed form and against the same one within a block written by hand;
  `through_rounds::as_with_ends` holds an endless cylinder to the drill of every `through_*` test.
- **A cone grown is ended by the body it is kept with too** (#1896, `bounded::cone_grown`).  The
  points at most `g` outside a cone of half `a` are, shrunk (`g < 0`), the cone alone whose apex
  stands `-g / sin a` along, and grown, the one whose apex stands `g / sin a` back rounded by the
  ball of `g` about the apex, the two tangent along the circle `g sin a` behind it: one section
  turned once (the kernel's `Endless::ConeGrown`), so nothing tangent is joined.  The cone's outside
  grown is all but the cone shrunk, a cone alone; one wider than square is all but the cone the
  other way, which shrinks as it grows, so there it is the outside grown that has the ball; one
  square is a half-space moved.  A cone grown or shrunk ends no region of its own here
  (`region::closes`): a region that needs it to is ended by the body, the same solid.  One closed
  by its other terms is its meridian, and refused, as it was, where those share no axis
  (`bounded::construction` takes no offset).  One shrunk and then grown is the grown one about the
  apex it was shrunk to, never the one grown by the difference (#1920; sets.md, a set offset more
  than once).  A cone of no width has no offset.  Through 0.405 every
  one was refused as having no end.  **Gate:** `region_solids.rs`,
  `a_body_kept_with_a_cone_grown_is_ended_by_its_own_material` and the two after it, by integrals of
  the distance from the cone's generator; the kernel's `endless_sets.rs`, aslant too.
- **The sheet is a report** (Solvent §6.12, `hidden::generated`; issue #48).
  `dimensions(body) in views.right` asks for the callouts that *follow from the object*: overall
  extents in that view and the diameter of every round feature seen square on.  They go through
  `callout::layout`'s pen and lanes, and their ids start at `callout::GENERATED`, past any
  constraint: a reading of the *solved* drawing, not a statement in it.
  **The boundary is the feature.**  Which datum, which fit, what is reference or controlling is
  design, which the sheet states.  `tests/sheet.rs` asserts the three it makes and no fourth.
- **A curve on a face is read on the exact face** (#1394, `solid/on_face.rs`): `model::OnFace`,
  judged beside the solid claims (`ClaimJudge`, `Diagnosis::on_faces`) and unjudged with them.
  **In the surface** is decided by counting: a curve of degree `d` meets a surface of order `n` in
  `nd` points or lies in it, so `nd + 1` points of each rational piece on it settle it; a surface or
  curve with no such count is undecided and said so.  **Within the edges** is a subdivision: a piece
  whose middle is on the face, and shorter than the way to the nearest edge, is on it, and one along
  an edge is known by the same count.  A face is closed.  Refuted, it says where the curve leaves,
  over which face, and how far off it comes (`report::on_face_text`).  **A stated one refuted is a
  drawing broken** (`FaceVerdict::broken`): `solventc` exits 1, where a claim refuted is a finding.
- **A curve stated to lie on a face is a mark, and goes where its solid goes** (#1394).
  `Sketch::marks_on(i)` is the one question every output asks: what is stated, never what is claimed
  or only lies there, so no layout line reaches a file by accident.  `on_face::marks` judges each
  again, `--no-check` or not, and refuses the file where one is off its face or undecided.  STEP
  writes them as curves of the part (`step::Mark`), in its frame in an assembly; **objects of one
  binding marked otherwise are parts apart**, and a mirrored one has its own marks, reflected.  glTF
  writes each as a line strip under its solid's node, `extras.mark` its name.  An STL has no
  curves.  A mark on what a part is made of (its stock) is in no file, and is said against it
  (`export::unmarked`).  Where a mark runs is model; how one looks is the drawing's.
  `tests/line_on_face.rs` is the gate.
- **Two faces touch where they lie on one surface, face opposite ways and share area** (#1895,
  `solid/touching.rs`): `ring.back touches shaft.shoulder`, a `model::FaceTouch`, judged after the
  curves on faces (`ClaimJudge`, `Diagnosis::face_touches`) and unjudged with them.  It compiles no
  row, and is a claim whether or not it says so.  `touches` between a free curve and a line is that
  curve's constraint still: `relations::faces_touch` reads the operands, not the word, and takes the
  statement where either is a face or a solid, so a solid named whole is refused by name.
  **The exact faces are read, as finished** (`BodyFaces::whole`), every patch of one against every
  patch of the other, both boundaries put in one frame and a mirrored one reflected into it
  (`Brep::placed`); the reading is the kernel's (`brep::bearing`, its contract's *A face bears on a
  face where the two share area*).  **Two surfaces are one to `clear::CONTACT`** of the larger
  solid's size, what an assembly's interference takes for contact, and what they share is read to
  the kernel's own tolerance where they are one to that: on a plane, a cylinder, a cone, a ball, a
  ring, a wall swept along a curve and a spline's sheet (#1956).  **What is not read never holds**: a body
  with no exact build, a face nothing is left of, a pose that is no solution, two faces neither known
  to be one surface nor shown to stand apart — undecided, and why.  A patch unread beside one that
  touches leaves the area `at least`.  The claim is of the two faces and nothing else: material the
  solids share elsewhere is `clear`'s to say.  Not read over a sweep (`claims::unswept`).
  `tests/faces_touching.rs` is the gate.
- **A claim about a solid is judged, and can never act** (Solvent §9.8, `clear.rs`; issue #48).
  `disc clear(2mm) cyl`, `head fits(0.15mm) trap`, `every q in piston: q in bore` ([0.206])
  compile **no row** —
  `tests/solid_claim.rs` asserts parameter count, equation count and DOF unchanged.  The words
  are in `constraints::OPERATORS` and settle to no `CKind`; `constraints::solid_word` reads the
  word before the spec, like `gauge_op`.
  **What a reader is owed is the measurement**, not a yes or no, with the *sagitta* beside it: a
  claim decided within the faceting is **undecided**, a third answer.  The implicit min/max
  reading of a term is only a lower bound for a difference, so it culls; the answer is piece
  against piece.
  **A clearance the solids' boxes settle is not measured** (#1888, `clear/boxes.rs`): two solids in
  boxes standing apart by what is asked, less what the boxes may be off, hold it, and neither is
  meshed.  **The box is a proof or none is read** (`EvaluatedSolid::box_ahead`): the exact B-rep's
  (`Brep::proved_bounds`), its edges' and vertices' tolerances in it, less for a build with a curved
  face the sagitta its facets would be read to, and for one a sweep is cut in the gross bar its sheets
  are fitted to; a solid with no exact build in hand, or no proved box, is measured.
  **It settles that a claim holds and nothing else**: boxes that meet or stand nearer than is asked,
  a containment, a fit, a press fit and every pose of a sweep (whose report says where the two come
  nearest) are measured.  What is said is the bound, `holds, at least 19.9988 apart by their boxes`,
  never a distance measured: the JSON's `measurement` is `{"kind": "atLeast", "lower": …}`, its
  `measured` and `nearest` null.  `clearance_memory.rs`'s
  `a_claim_the_boxes_settle_meshes_neither_solid`, `a_claim_the_boxes_do_not_settle_is_measured`.
  **What judging meshes is let go once no claim to come reads it** (`solid_claims::Meshes`): between
  two claims are held the evaluations the next reads, a placed copy's with the one it is placed from,
  and of those only a later one reads the soonest read, up to a bound of facets
  (`solid_claims::WAITING`, `ClaimJudge::keeping`).  So memory goes as the pair in hand and not as
  the solids named, and a solid many claims name is meshed once, or again only where the bound let
  it go.  An evaluation held before the judging stays.  It is gated by counts (`solid::brep_meshes`,
  `Caches::facets_held`): `what_is_held_is_the_pairs_in_hand_and_not_every_solid`,
  `a_solid_many_claims_name_is_meshed_once`, `what_waits_for_a_later_claim_is_bounded`.
  **A facet's corners and path are held once** (#1907): a piece of the boundary that is a whole facet
  shares its corners (`solid::Facet::pts`, `csg::Piece::pts`), a copy carried into another solid's
  frame its carried facet's (`evaluated::moved_with`), and a face's pieces one path
  (`csg::pieces_of`): `a_facets_corners_and_its_faces_path_are_held_once`.
  **A clearance the faceting leaves undecided is read again finer near the closest approach**
  (#904 A17, `clear/finer.rs`): the B-rep faces with a facet within the gap and twice the
  uncertainty of the other solid are the only ones the closest approach can be on, so they alone
  are meshed again (`EvaluatedSolid::finer`, `cad_kernel::mesh_faces`, kept by the shape for every
  pose that reads them), each round to a quarter of the last one's sag, until the claim settles or
  the budget is spent (`ROUNDS`, `PIECES`). A claim of some room is, and a claim of none only where
  the exact solids decided nothing (below). Boundaries apart by more than they stray are disjoint,
  and which side the material is on is read at a corner of each farther from the other than its
  facets stray; common material is a corner of one behind the other's nearest face by more than
  they stray. One still undecided says how near the surfaces it was read, one with no exact B-rep
  in hand (a field's reading, a host's mesh) why it was not. Containment and a fit are not read
  finer. `solid_claim.rs`'s `a_clearance_below_the_faceting_is_read_finer_until_it_settles` (bars
  crossed at right angles), `a_shaft_in_its_bore_is_settled_below_the_faceting`,
  `a_solid_inside_another_is_not_clear_of_it_read_finer`, and in the slow tier
  `a_planetarys_meshes_are_clear_as_they_roll`.
  **And where** (`clear::Nearest`): the face of each solid by its public path
  (`vocab::public_path`: `near_screw[1].post.rim`) and a world point on each — where two apart
  come nearest, of pairs as near the two facing most squarely; one point where boundaries touch or
  cross; and where material is common, the centre of the deepest ball `overlap` found
  (`deepest`), with the face of each nearest it.  A sweep that held the moving operand still says
  its points where the motion stands them (`GeometricEvidence::moved`).  The text says it under a
  claim refuted or undecided, the JSON (`nearest`) of every pair measured.  `solid_claim.rs`'s
  `a_refuted_claim_names_the_faces_and_where`, `a_refuted_sweep_says_where_at_its_counterexample`.
  **A gap at the figure the drawing gives is decided in closed form** (#1372, `clear/closed.rs`),
  asked only where the facets' interval leaves the claim open and both solids are meshed from an
  exact B-rep in hand.  Where two near faces are planes that face, or cylinders about parallel
  axes, every pair of near faces is read about the line they share — a face keeps to a range of
  radii and one of heights about it, read off its surface and its edges — and two faces are no
  nearer than their ranges stand apart.  **The figure is the whole solids' and not a pair of
  faces'**: the least over every pair of faces whose facets come near enough to be the nearest,
  each by the best of its lines' ranges and its own facets less their sagittas, is what the gap is
  proved to be at least; a point of one face whose foot is on the other is what proves it no more.
  No tolerance says two faces are parallel or coaxial: a lean or an offset widens the ranges by
  what it moves the faces.  That neither solid is in the other is read of a vertex of each shell
  (`Located::solid_place`).  Any other pair, two boundaries in contact and a solid with no exact
  B-rep in hand (a facet term, a field, a body a page's host supplied as a mesh) keep the
  measured interval, a `clear` then read finer (above), or, of no room, read exactly (below).
  **A spacing `d` is met at `d` less what a solve leaves** (`clear::slack`): `clear(d)` and
  `fits(d)` ask at least `d`, and a gap `g` holds where all of its interval is at or over
  `d − ε`, and is refuted where all of it is under, `ε` a millionth (`CONTACT`, the relative
  residual that counts as solved, and what the interference check calls contact) of the larger
  solid's diagonal, and never more than a thousandth of `d`.  The one rule reads every interval,
  a flat pair's exact one too (`0.3 − 0.2` rounds under `0.1`).  It is the spacing's alone:
  disjointness is given nothing by it, so two in contact never clear each other by any `d` over 0.
  `clear`, `fits`, a claim swept over anything and the interference check read this one path
  (`measure_pair`), so a running fit under the sagitta is apart in each; `every q in a: q in b`
  is settled by it too where the boundaries stand apart.  `nominal_clearance.rs` is the gate:
  under, at and over the figure, an offset bore, leaning planes, a nearer collar, floor and pin.
  **Two that touch and share nothing are clear by 0** (#1936, `clear/contact.rs`): `a clear(0mm) b`
  asks no room, only that the two share no material, which no faceting settles of two in contact,
  for the facets of two faces on one surface cross.  Left open by the facets, it is read of the
  kernel's common of the two exact B-reps before anything is meshed again.  **A common that holds
  nothing proves it, to `boolean::SHARED` of the kernel's tolerances** (16 parts in 10⁹ of the larger
  solid's size: the kernel's contract, *Two solids with nothing in common share nothing deeper than
  is stated*), and that is the far end of the interval reported, its near end the gap between two
  points found.  **A common that holds something proves nothing by itself**: what refutes is a ball
  in both solids, its middle found in the common and its radius read there off each exact
  boundary, and it is what is said, how deep and where.  A common refused is asked finer
  (`boolean::common`, #1956), and one a strip of which is too thin to mesh is read by its other faces.
  One refused still, or with no such ball wider
  than the kernel's tolerance, decides nothing, and the claim is then read finer, its verdict saying
  why it was not decided exactly.  A contact is not certified, there being no room to prove
  (`GeometricEvidence::touching`).  Two flat solids, whose facets are their surfaces, are read by their facets,
  to the rounding of placing them.  `clear(d)` of `d` over 0 is decided as it was.  `contact_claims.rs`
  is the gate: a plane, a cylinder, a cone, a ball's seat, a line, a point; a micrometre and a thousandth of one
  over and under; a press at its depth; a contact a solve makes.
  **How deep two solids overlap is the diameter of the largest ball in both** (#1967): a ball `d` into
  the seat its own size made, and a shaft `d` wider in radius than its bore, are `d` deep; a cone sunk
  in its seat is as deep as the ball at its axis, `1.17` times as wide as the two stand past each
  other.  **The facets' search bounds that ball far more loosely than the film is thick**
  (`clear::overlap`: no cell of it is as thin), so the middle of its interval is no depth.  Where the
  interval is off by more than a hundredth of its middle (`GeometricEvidence::loosely_deep`), a
  clearance of any `d` the facets refute is read of the exact solids too, and where those share
  material the depth is theirs, its verdict unmoved.  What is then measured is a ball found in both and climbed to the widest near it (`contact::climbed`), and
  **the interval's far end is proved** (`contact::no_wider`): the middle of a ball of radius `r` in
  both stands in each shrunk by `r`, so where the kernel's common of the two so shrunk holds nothing
  there is none, to `SHARED`.  Each is shrunk from some of its faces and not all: a middle another
  face would have taken only widens what is proved, and the thin sides of a film are left out, which
  a Boolean refuses.  Where the shrinking is refused (a spline's sheet), the far end is the
  facets'.  Where the exact solids say nothing, and at the poses of a sweep, which ask no common of
  the kernel for this, no figure is said: `measured only to the interval [-0.67, -0.0042]`.
  `contact_claims.rs`'s `a_ball_sunk_into_its_seat_is_as_deep_as_it_is_sunk`,
  `a_press_is_measured_as_deep_as_it_is`, `a_depth_known_only_to_an_interval_is_said_so`, and in the
  slow tier `a_ball_is_as_deep_as_it_is_sunk_at_every_depth`,
  `a_torus_is_as_deep_in_its_groove_as_it_is_pressed`.
  **A claim that holds is proved too, or says what is not** (#61, [0.349],
  `diagnose::certified_solids`; asked by `DiagnoseOptions::certify`, as a theorem's margin is,
  solver.md): `certified to X`, the two boundaries no nearer than was measured less `X` at a pose
  the drawing's equations hold at exactly.  It is read off the exact B-reps meshed anew, never the
  facets the verdict was: their gap in intervals less what each face stands off its mesh
  (`apart::gap`, `facets::strays`, the kernel's [meshing.md](../../rust/cad-kernel/contract/meshing.md)),
  less how far the box a number of the drawing is proved in (`certified::Boxes::stands`) can move a
  face, less what the B-rep is read to stand off the drawing's surfaces at the mesh's points.
  **A box is carried to a boundary by its strata** (`Body::moves`): a point of a face goes with its
  side until it meets the face's edge, and then with the edge; so no point goes farther than the
  fastest face, edge or vertex.  An edge a corner of a profile sweeps goes as that point of the
  drawing does, whatever the angle of the sides there (a line run tangent into an arc); one where two
  sheets cross by their normals' angle, enclosed along it; a vertex by its three normals, or by the
  corner's edge and the sheet it runs through.  **Where one face runs on into the next** ([0.362],
  `Body::facing`) — level with it, or touching it, a flat into a round — the edge between may lie
  anywhere along the two and is not read: the boundary there is the one face's or the other's, and a
  point of either goes as its sheet does, over the cosine between their normals wherever both run.
  That cosine is read from what the two are all over, a plane or a cylinder (`Sheet::shape`), and at
  a corner every sheet of such a run stands for it in turn, each to cross the others well; so does
  one of two sheets in one plane that face one another, a block standing out over another's edge.
  **A face of a set's solid is the bound it stands on** ([0.358], `Reader::bound`): of the planes and
  cylinders the set's terms state, the one the face's surface is within the build's reach of, found by
  where it stands and never by its name, and refused where two answer.  A cone's ([0.366],
  `Reader::met_cone`) is read about its axis from the apex, as far off it as the bound is grown by,
  its half angle and that offset each a number the solve may find.  **A placed copy's face is its
  source's, carried** (`Copied`): two are one sheet only in one copy, and what the axis of each
  placement is proved within moves the copy — its place twice over, its direction by the distance off.
  A copy placed on a joint whose numbers the solve finds, or on a motion of more than one step, is
  named as not proved.
  **A swept shape's face is read as what sweeps it** ([0.398], #1738, `certified_solids/swept.rs`),
  by where it stands, for a sweep's faces have no names: the tool's own face where the roll begins or
  ends, and one the motion slides along itself, each a copy; else the envelope of a face, or the
  track of an edge.  The sweep's boundary is where one reading is nothing, the tool's depth least over
  the roll, and the reading is moved by no more than the tool and the motion's axis are; so the
  boundary goes no farther than that over the reading's slope, which is 1 all over a face and where
  faces of one sweep meet is the shortest vector between their normals (`Body::slope`).  A normal over
  a box is read of every pose the tool may touch there at (`motion::Family::bounds`), out from the
  drawn contact to where there is none.  One axis with stated numbers alone: a sweep under any other
  motion, or one a law drives, is named as not proved, and so is a face built as a spline.
  **What is not proved is named, by the solid and the face**: a face that is no side or cap of an
  extrusion or a whole turn, no plane, cylinder or cone of a set and none a tool sweeps, or of a mirror image; two faces folded back on one another, or touching where either is no plane
  or cylinder; four sheets that cross through a point; a number whose equations are not enclosed; a surface with no
  enclosure; and a room over what is asked that is within the proof's own error.  **What is taken**:
  that the B-rep has the solid's faces and edges, and that the two stand beside or within each other as
  was judged — said once beneath the claims (`report::certified_solids_text`).  No verdict reads it.
  `certified_solids.rs` is the gate: the bound is held to the distance's closed form.
  **Every connected part of a boundary is asked where it stands** (`EvaluatedSolid::parts`), not
  one point of a solid: a body of two lumps, the first far off and the second inside another
  solid, was said to clear it (`a_lump_inside_the_other_is_no_clearance`).
  **Every pair of an assembly is checked without a claim** (#539, `clear/assembly.rs`):
  `solventc --interference` reads each pair of the solids shown where the drawing stands, those
  whose boxes meet measured as `a clear(0mm) b` is.  **Contact is not interference**: a pair the
  faceting cannot decide — a journal in its shell, whose facets cross — is decided by the volume
  of the kernel's exact common, a film no thicker than `clear::CONTACT` of the larger solid's size
  being what a solve leaves between two faces it put together.  So is the depth of an overlap
  whose measure is mostly the faceting's uncertainty.  What neither reading decides is
  undecided and says why, and a solid that does not build is said unchecked: neither is counted
  clear.  It is a report and no verdict of the document, so the exit code is unmoved.
  `interference.rs`'s `a_pair_that_shares_material_is_found_and_one_that_touches_is_not`,
  `a_shaft_as_wide_as_its_bore_touches_it_and_one_a_hair_wider_does_not`.  An assembly in the
  library shares none, gated by `the_vtwin_shares_no_material_between_its_parts` and, in the slow
  tier, `the_vtwin_shares_no_material_round_its_whole_turn`,
  `the_engine_shares_no_material_between_its_parts` and
  `the_engines_crank_clears_its_pan_round_the_cycle`.
  **A contact that is meant is claimed** ([0.299], `clear/pressed.rs`): `bush clear(-0.03mm) eye`,
  no point of the first solid deeper than that in the second — of the first's points, so the two
  ways round may differ — and a pair whose claim, either way round, holds where the check stands is
  counted (`claimed`) and not listed.  **It is decided by the exact B-reps**, never the facets,
  whose error is many times a press: a point of the kernel's common found deeper refutes it, and it
  holds where the first shares nothing thicker than contact with the second *shrunk by that much*
  (`offset::shrunk`), which finds what no sample does.  A build, a common or a shrinking refused
  leaves it undecided, saying why, and the pair listed.  What it measured is the deepest point
  found, the interval's near end; its far end is what is proved.  `interference.rs`'s
  `a_press_the_drawing_claims_is_no_interference`,
  `a_press_is_read_of_the_first_solid_in_the_second`, `a_press_is_held_to_its_claim_at_every_sample`.
  It is never read finer (`clear/finer.rs`), being no reading of facets, and agrees with a
  clearance: `a_press_claim_agrees_with_a_clearance`.
  **And over a declared parameter** (#540, `clear::interference_over`; `--interference --over t`,
  or a stretch of it, `t=680deg..760deg`): the same check with a copy of the drawing stood at each
  sample a claim over it is judged at, each pair kept at its deepest and the count of samples it
  shares material at.  It is sampling and says so.  A pair whose two stand to each other as at the
  last sample is not measured again.  Each pair is told to the caller as it is first found to share
  material (#1371, `interference_over`'s `first`, worded by `report::interference_first_text`),
  which `solventc` says on stderr with the rest of what it says as a run goes (`--progress`, or a
  terminal), so a sweep cut short has said what it had found; the report and the JSON are
  unchanged.  A solid that does not build at a sample and an instant the
  march does not reach are said, never read as clear.  `interference.rs`'s
  `a_pair_is_kept_at_its_worst_as_a_parameter_runs`, `cli.rs`'s
  `interference_is_followed_over_a_declared_parameter`.
  **And it is claimed in the document** (#1894): `claim clear pump`, that no two of several solids
  share material (`model::ClearAmong`, `diagnose::AmongVerdict`).  The word `clear` stands before what
  it is said of, as `round` does before a solid all of whose edges it rounds, and takes no figure:
  contact is clear, as it is of two solids by `clear(0mm)`, to what a solve leaves (`CONTACT`) here
  and to the kernel's tolerance there.  **It is
  the same check**, `clear::Checking` stepped by the judge (`ClaimJudge::step_among`) after the claims
  about two solids, so their builds are shared and nothing is decided a second way.  Of a list it
  is of the solids named and of the bodies of the instances named, every two of them all; with
  nothing named, of the inmost instance the statement stands in, or of the whole drawing at its top.
  **What an instance or a drawing holds is its parts** (`model::objects`): no solid another is made
  of, whose material is that other's, no construction, and no body a file gives until it is
  used.  One hidden is still a part, hiding being the drawing's.  A solid named by itself is
  itself, whichever it is.  A pair with a clearance below none of its own is held to that one, and
  where that one is undecided the pair is listed with why and refutes nothing (`Meeting::open`).
  It holds only where every pair was judged: one undecided, a solid that does not build and an
  instant not reached leave it undecided, named.  Over a declared parameter it is
  `interference_over`'s sampling; over a frame's roll or a free unknown it is refused (E040), the
  check standing the drawing at a parameter's instants and nowhere else.  It compiles no row, and leaves the
  exit code.  `clear_among.rs` is the gate, and `cli.rs`'s
  `a_claim_that_no_two_parts_share_material_is_judged_in_a_plain_run`.
  **And the page steps it** (`clear::Checking`): a solid built, a pair measured or a sample read at
  a time, so a worker can say between steps where the check stands and what it has found, and stop.
  The CLI's check is the same one run to the end.  What a page lists is the report's own sentences
  (`report::checked_json`; app.md), `interference.rs`'s
  `a_check_is_a_solid_or_a_pair_a_step_and_says_where_it_stands`,
  `a_check_over_a_parameter_says_its_sample_and_what_it_has_found_so_far`.
  **A swept operand is measured from its exact B-rep** where this kernel builds one, at every
  pose a claim reads (#615; #904 A11 for the last three): one pose, a roll moving an operand
  rigidly, a copy re-placed along a roll, the drawing stood at an instant of a declared parameter
  or solved at a sample of a free one.  The judge supplies it (`brep::export::supply_exact_of`,
  `diagnose::solid_claims::geometry`) before reading, as a drawing reads an object's — a
  placement's build its source's, built once and moved — and meshes the field only for a build
  refused: a gear train stood at each sample meshed both gears' fields, minutes a pose.
  `planar_subtraction.rs`'s
  `a_claim_over_a_parameter_reads_the_cut_wheels_exact_build_at_every_sample`.  A lone claim that cannot be measured
  says why on its line (`— undecided: <reason>`, the solid named where its field would not
  mesh); "no solved valid poses" is a sweep's, whose poses are solved.  `planar_subtraction.rs`'s
  `a_claim_about_a_cut_wheel_reads_its_exact_build`, `solid_claim.rs`'s
  `a_claim_not_measured_at_the_drawing_pose_says_why`.
  **`claim every crank.theta in (0deg, 360deg): …`** sweeps one of the drawing's **free
  variables** (never a `param` that is a number), reporting the *worst* pose — of a refuted one
  the counterexample with the least room (`SolidVerdict::counterexample`), not the first; it is
  **sampling** at `SWEEP_STEPS` and says so.  **Over a declared parameter** (#633, [0.197]),
  `claim every t in (a, b): …` or `claim every t: …` (`syntax::ClaimOver::declared`, its ends
  written in by `walk_claim_over`; a stretch outside the parameter's interval, but for a window past
  the start of a whole turn (numbers.md), or `every n: …` naming none, E103): a copy of the
  drawing stood at each sample (`Poses::Stood`, `follow::stand`), which places a solid drawn in a
  frame whose value reads `t` where that value puts it (#697, parameters.md's #398 L); a march
  refused or an instant not reached is a pose failed, saying why. The claim's operands are built
  and evaluated once where the drawing stands, before its copy is taken (`stood`), so each sample
  moves them (#412) and every claim over the parameter shares the one build; an operand whose
  evaluation is in hand, moved, is supplied no exact build again (`supply`) —
  `a_claim_over_a_parameter_measures_the_placed_solid_where_each_sample_stands_it`.
  `solid_claim.rs`'s
  `a_claim_over_a_declared_parameter_reads_the_drawing_where_it_stands` (the arm into the post
  through its depth from 42.5° to 47.5°, measured -5, and the closed form's room at every sample
  clear),
  `a_claim_over_a_declared_parameter_follows_its_march` (a slider-crank against its closed form)
  and `a_claim_over_a_declared_parameter_is_refused_outside_it`.
  Claims are read **after phase 4** (a free variable is what `expr::evaluate`
  allocates), and the interval **in the unknown's own units**, never converted as an angle.
  **A claim over a frame's roll turns only what is placed under that frame** (#904 A11,
  [0.214]): a solid it names placed at an instant of another motion stands where it was read
  through the sweep, whatever ratios tie the frames, and elaboration says so at the claim's
  operand (W117, `program/solids/claims.rs`'s `solid_claim`), naming that frame and how to run
  frames together: their values written over one declared parameter, each solid drawn at its
  frame, the claim over the parameter.  **Whose view the roll is in is read off the solids it
  names** (#1924, [0.411], `rolled`): the frame's own motion where one of them is placed under that,
  else that motion as the frame they are placed `seen_from:` sees it (`wankel.sv`, `arc_rotor
  at(seen_from: counter) 0deg`), which was written again after the claim's `over` through 0.410.
  Only a solid it names: a copy placed at an instant inside a body it names is how a pattern is drawn
  (`hypoid_drive`'s spokes) and stands still because it
  is drawn still.  `solid_claim.rs`'s `a_claim_over_one_frame_says_what_it_leaves_standing` (a
  peg against a peg held still, against its closed form) and
  `a_train_tied_to_one_parameter_is_judged_as_it_rolls` (the same pegs turned at their ratio).
  **A refuted pose costs its depth's search, indexed** (#904 A11): where two solids share
  material, `clear::overlap` searches the deepest ball in the common region at up to 8192
  points, each the nearest piece of the common boundary (a BVH, `bvh::Bvh::query_nearest`) and
  whether both solids hold it (`Csg::inside_indexed` over each primitive's `RayIndex`) — the
  same answers as every piece and every facet read, in their logarithm: a refuted sweep of two
  gears read every facet of both at every point of every pose, minutes a pose.
  A long facet is boxed there in several pieces (`solid::slabs`, #1905), so a ray is tried against
  as many facets however far they run, and what it is answered is what one box of each gives, the
  rays called ambiguous too (`renderer::a_ray_is_tried_against_as_many_faces_however_many_holes_a_plate_has`,
  `renderer::a_long_thin_face_boxed_in_pieces_hides_what_the_whole_face_does`).
  **What two solids share is read where their boundaries meet** (#1887, `csg::common_boundary`,
  `csg/common.rs`): a facet no facet of the other solid reaches is wholly in it or wholly out, for
  the other's boundary would have to cross it to be otherwise, so a facet is cut by the facets that
  reach it and by no others, in a tree of those alone (`cut`), and a point of each part left uncut
  says for all of it, as one does for a run of facets nothing reaches, joined corner to corner.
  **That point is asked of the other's whole boundary**, never of the facets
  near by, so nothing is left out for standing far from a contact: a lump of one inside the other,
  and a tooth sunk at the far end of a face it lies along, are found by the same reading.  Read of
  the boundary and not of the term, whose operands have faces the solid does not.  A face the two
  have in common is given once, where they face one way.  Two in contact so cost what the two
  standing just clear do, where a tree of either whole solid cut every facet by planes of faces
  nowhere near it.  `touching.rs` is the gate: held to the whole term's own boundary, volume and
  area, on solids square, turned at random, hollow and joined, to a count of the cubes bodies of
  whole blocks share, and to a count of work.
  **A swept claim's names resolve as a lone claim's do** (`flatten/resolve.rs`'s `rewrite`): the
  motion it runs along and the solids its body judges are found through instances
  (`frame.body`) and, inside a component, under the instance's prefix; a free variable is left as
  written for `sweep_of_claim` to find.  `tests/solid_claim.rs`'s
  `a_claim_over_a_motion_reads_the_solids_of_instances`; `hypoid_drive/drive.sv` is the case.
  **Claims are judged a pose at a time, and a page's are judged off its thread**
  (`diagnose::ClaimJudge`): `step` judges the next pose (a claim over a sweep is `SWEEP_STEPS + 1`,
  one at a pose is one) and `progress` says which claim of how many and which pose in the core's
  words (`ClaimProgress::doing`); `judge_solids` is the same judge run to the end, each claim in
  `progress::during`, so the CLI and a page cannot disagree.  A claim reads the solved pose and
  enters nothing above it, so `DiagnoseOptions::solid_claims: false` leaves `solid_claims` empty
  and every other word of the diagnosis as it was.  The page's diagnosis does so (`solidClaims:
  false`) and `app/claim-judging.ts` runs a `claims` job in its own instance of the mesh worker —
  the drawing's text, its pose and the claims as the page's core names them
  (`gcs_elab_claims_json`; a worker that names others refuses) — a newer drawing or pose
  ending it at its next pose.  A claim over a set of faces (#993, `claim every b in S.faces: …`)
  builds the solid it is of, so it is judged there too: `program::ClaimsJudge` steps those about
  solids and then those, one a step, counted together, undecided at a pose the drawing's constraints
  do not hold at (`tests/faces_claimed.rs`'s
  `a_page_judges_the_claims_over_faces_after_those_about_solids`).  The footer says where it stands (a spinner, the core's words, a bar,
  a clock); the verdict washes the claim's statement as a claim's does (`.claim-held`,
  `.claim-refuted`, `.claim-undecided`; `Document.spanOfStatement`).  Gates:
  `a_judge_stepped_a_pose_at_a_time_comes_to_the_verdicts`,
  `a_diagnosis_asked_not_to_judge_solids_says_the_rest_unchanged`, `claim-judging.test.ts`.
  **A refused solid is said by whoever builds it**: the diagnosis says one among its warnings
  (`solid::validate` of each solid that is no body) unless asked not to
  (`DiagnoseOptions::refusals`, true by default, as `solventc` says it), and nothing else it
  says changes.  A page with a pool asks not to (`refusals: false`): validating a solid that
  rolls finds its roll, a march along its motion, seconds an edit on the page's thread, and the
  pool's workers validate each object they build and say its refusal in the export's words —
  the outline's *not built*, the build bar's list, and Tools ▸ Diagnose, which lists each object
  the pool refused and how many are still being built.  Gate:
  `a_refused_solid_is_said_among_the_warnings_unless_the_host_says_it`.
  **A refused solid keeps its place until every solid is built** (`program::solids::build_solids`):
  a solid may name one declared below it, by the place that one will have, so nothing is moved up
  while solids are built.  What was built over a refused one is refused with it, as it is when
  written below it; then the solids that stand are renumbered once, in the solids, the names and the
  sets that hold one.  Moved up at each refusal, a body already built was made of the next solid
  without a word.  Gates: `a_body_is_made_of_the_solid_it_names_past_a_refused_one`,
  `a_body_over_a_refused_solid_is_refused_with_it`.
- **One builder serves every object, and the page draws only what it builds** (#670, #671):
  `brep::export::Builder` builds any object — a static body as `export::exact` builds it (one stage,
  then its mesh), a swept one by the generating class's stages — to a `Display`: its mesh, each face
  named as `solid::exact::named` names it, the B-rep's edges (`solid::ExactEdge`, sharp or smooth),
  its volume and what the solid read; a refusal is the export's.  That is all a page draws of an
  object, one build a binding, supplied to its sketch (fields.md, "The page never does"), and
  `exact_solid` builds a body a generating sweep cuts as the export does (#536, brep.md).
  `object_builder.rs` holds the builder to the export over the case library (the whole of it in
  the slow tier), and `object-builds.test.ts` the page to it.
- **A solid leaves as glTF, and that is the format this kernel's data already is** (`gltf.rs`):
  positions, normals and a named group per face — `mesh::Mesh` — in a header and two chunks, one
  JSON from `json.rs`; no ZIP, no dependency.  STEP is a B-rep, which this kernel is not.
  **Every face of every object is a named node**, the path carried **twice**, as `name` and in
  `extras`, because a loader may sanitise one (three.js strips dots; `extras` becomes `userData`).
  **Metres, because the spec says so normatively**: a document's lengths are scaled out, its
  unit in `asset.extras` — millimetres where it names none.  Exported are the document's
  *objects* (`overview::objects`) — a bore is a hole in a part, not a part — and glTF holds a
  scene, so it need not be told which part of an assembly to be.  `solventc --gltf`,
  `File ▸ Export solid (glTF)` / `(STL)`.
- **The objects leave as one STEP assembly** (`brep::export::assembly`, `step::write_assembly`):
  AP214's product structure, a root product named for the document, **a part per object** and a
  sub-assembly per step of the objects' names as a reader writes them (`vocab::public_path`:
  `wheel.hub` is `hub` in `wheel`, `p[0].body` a ring's copy), each sub-assembly placed at its
  parent's axes.  **The objects of one binding are one part, built once** and used where each
  instance stands: a solid a closed instance made is written in its instance's frame
  (`Sketch::binding_pose`, orthonormal, in millimetres) and used placed by it, so the part is the
  representative's build (`Sketch::bound`) moved into that frame, named for the first object it
  is (the representative may not be in the file).  A representative that is
  mirrored publishes its build reflected, which is not the binding's own evaluation, so the
  part is then the first unmirrored object of the binding's; **a mirrored object is a part of its
  own**, its reflection in its solid and its placement proper (STEP places by right-handed axes).
  **A copy a motion carries is the part it is a copy of** (#1056, `course := one.body at(under:
  lift) τ`, `SolidDef::Placed`): what its chain of placements ends in (`cad::placed`), used where
  the motion stands it, so a hundred courses are one part used a hundred times — and one part to the
  cut list and the colours too (`colours::carried`;
  `step_assembly::a_copy_a_motion_carries_is_a_use_of_its_part`,
  `stock::copies_a_motion_carries_are_one_row`).
  A swept one is followed further, to the solid it is a build of (`Sketch::copied`, #668), by the
  assembly, the cut list and the palette (`colours::built`) — **never by a drawing's `fill`**, which
  is a statement about the instance it names: sharing a build moves no stated colour, and a gear
  that only says another, coloured apart from it, is a part of its own, the one build written in each
  (`swept_speed::gears_that_only_say_one_gear_are_one_build`).
  Any other object is written where it stands and used at the root's axes.  A part is written
  once however often it is used: each use a next assembly usage occurrence, its shape the
  transformation carrying the child's axes onto its placement, each an item of its
  representation.  The file is parsed back against the structure it was written from
  (`step_check::verify_assembly`): each product by name, a part's one solid walked as a
  single-solid file's is, every face, edge and vertex one part's, and every use one of the
  structure's with its placement.  One part refused refuses the file, said at that solid's
  statement.  The core's kernel writes it (`solventc --step-assembly`, `--solid` narrowing it to
  the objects under a name); OCCT, which writes one solid, is refused it.  `tests/step_assembly.rs`
  is the gate (`every_object_is_its_part_carried_where_it_stands`: each object's part, carried
  down the tree, has the object's own build's volume and bounds, and each one's every vertex lies
  on the other's boundary).  **A part is written in its colour** (#677): `step::Product::colour`,
  sRGB in 0..=1, the first object's it is built for (`export::assembly`'s `colour`, by solid
  index), written as AP214's presentation on its solid — `STYLED_ITEM` → presentation style
  assignment → surface style usage (`.BOTH.`) → side style → fill area → fill colour →
  `COLOUR_RGB`, one colour's chain written once and shared — the styled items listed by one
  `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` in the shapes' context; only a part is
  coloured (`Assembly::check`).  `verify_assembly` reads them back: a coloured part's every solid
  styled once, in its colour within `NEAR`, an uncoloured one's by nothing, every styled item a
  part's solid's and presented; `step_check::colours` reads each part's colour from a file
  (`each_part_is_written_in_its_colour_and_read_back_so`, `a_colour_not_the_parts_is_refused`).
  **A part's colour is one rule for the page and the file** (`colours.rs`, #676/#677): a part is
  a solid's binding (`model::Binding`'s key), else the solid, a carried copy's the solid it is a copy
  of; its colour is the drawing's `fill`
  (`drawing::fills`/`drawing::colours`: a rule outside every sheet naming an object, a scope of
  objects or a solid one is made of, every object of that part taking it, later rules over
  earlier) and otherwise the palette's (`colours::palette`: twelve muted colours, indexed by a
  digest of the part less its numbers — `model::Binding::part` — and moved on to the next one no
  earlier part, in object order, has taken; so a reload and a numeric edit keep it, and parts
  differ while there are colours to go round).  `solventc --step-assembly` writes them, the
  drawing `--drawing PATH` names or the `.svd` beside the model with its stem (`bot.svd` beside
  `bot.sv`), and `--png` shades in them (`part_colours.rs`; the corpus case
  `examples/plates/`, `a_step_assembly_is_written_in_the_drawings_colours`).  **One part's STEP
  takes the drawing's colour and never the palette's** (#668): `solventc --step` writes the `fill`
  the drawing states for the solid (`export::step_coloured`, by `step::write_coloured`, the same
  presentation, read back by `step_check::colours`) and no presentation at all where it states
  none, since one part has no other to be told from and a palette's colour is one nobody chose
  (the same test, and `one_solids_step_states_only_the_colour_it_is_given`).  `--kernel occt`
  writes none.
- **A part cut from sheet is written as its exact outline** (`flat.rs`, `dxf.rs`, #1393,
  `solventc --flat`), read from the solid's B-rep and never from its mesh.
  **Flat** is two parallel plane faces and every other face square to them, within `step::FIT`;
  of the pairs that will do, the nearest together.  Any other part is refused, naming a face that
  is not so and how (`a_part_that_is_not_flat_is_refused_by_name`,
  `a_block_lies_on_its_largest_face`).
  **The outline** is the boundary of every face on the seen side together: an edge two of them
  share is none of it, collinear and concentric runs are one, a hole touching the edge at a point
  is still a hole (`a_flush_tab_is_one_outline`, `a_hole_touching_the_edge_is_a_hole`).  The
  seen side is the part's own top, else front, else right, and the outline is turned to lie along
  x, never turned over, so its hand is the part's (`a_part_at_an_angle_is_its_own_outline`).
  **A curve is written as what it is**: line, arc, ellipse, spline; one with no closed form is
  the spline `step::fitted_spline` writes in a STEP file, and its report line says so
  (`a_spline_side_is_a_spline`, `an_ellipse_is_an_ellipse`).
  **What a part is and how many are the cut list's** (`stock::rows`), a row parted where its
  outlines are not congruent, a mirrored one the same outline turned over
  (`a_mirrored_pair_is_one_part_and_a_look_alike_is_not`).
  **The writer knows paths and layers, not parts** (`dxf::write`): a layer takes open paths too,
  and `Outline::frame` is where the outline was read, so what else lies on the face is one more
  layer (`a_layer_of_open_paths_is_written`).  Nothing of the run is in the file, so one document
  is one file byte for byte (`a_file_is_the_same_every_time`).
  **What is marked on a part is of the part** (#1394, `Sketch::marks_on`): on `MARKS` where it lies
  on the face seen and on `MARKS_FAR` where on the other, as seen through the part, so none is
  written as if it were on the face in view (`marks_are_on_a_layer_for_each_face`).  Two parts are
  one file only where their marks lay on each other's with their outlines, and turning over changes
  a mark's face (`Outline::near`, `far`, read by `carried`): a mirrored pair that is marked is two
  files (`parts_marked_apart_are_files_apart`, `a_mirrored_pair_that_is_marked_is_two_parts`).  A
  mark on the cut edge is said, never dropped in silence (`a_mark_no_layer_holds_is_said`).
- **Two models differ by the bodies that are not one set of points** (`differ.rs`, #1056,
  `solventc --diff`), read from two STEP files as assemblies (`step_read::assembly`).
  **The same where they stand** is told by the volumes, the centres of mass, and each one's
  vertices and edges' middles on the other's boundary, to `differ::WITHIN`: never by faces, edges
  or parts, which another writer splits otherwise
  (`each_way_a_body_can_differ_is_said_and_nothing_else` reads each file shared and flat).
  **Moved** is one the same as the other under a rigid motion, the least turning of those that do,
  so a body is not said to be turned by a turn that is its own image's
  (`a_body_that_is_its_own_image_is_not_said_to_be_turned`), and a reflection is another shape
  (`a_reflection_is_another_shape`).
  **Paired by name, then by place**: a place taken under a new name is a renaming only where
  neither name is in both models, so a row moved one pitch is moved and not renamed along
  (`a_row_moved_one_pitch_is_moved_under_its_names`).
- **A bent part is its blank with bends in it, all in the library** (#1552, [0.357],
  `rust/lib/std/sheet.sv`).  `std.sheet.Bend` is given the whole blank, a line and the two edges it
  runs between, and its `body` is the whole blank bent, so the next bend is given that and nothing is
  split by hand; with `bent: 0` it is the blank, and the flat pattern is one drawing with the part.
  **The bends nearest what stays go first, and a bend rides on another by where its line is**: its
  `flange` is the pattern's plane carried, and a line of the pattern is `Carried` there by the
  interface a `Bend` satisfies as it stands (`Flange`).
  The core knows nothing of it: the strip is a face family whose corners ride the two edges, so a
  strip whose ends slant is exact, and what lies past it is the blank within half-spaces, carried.
  **All that lies past the strip goes with it**, told by the sheet's own thickness, so a flange may
  widen past its bend; only the strip ends at the two edges.  A set cannot say *joined to*: where the
  blank has other sheet past the line, `reach` says how far the bend takes it, and then no wider than
  its edges.  **What it cannot make right it claims, and the claim fails**: numbers that are no bend's,
  over the values and so judged with no solid built (`a_bend_that_is_none_is_refuted_in_its_own_words`);
  a strip that is not whole
  sheet (`gone`: a hole would be filled, a line left in the pattern when its sheet is bent away),
  sheet torn from what stays (`half`, `kept`: a missing relief, an outer bend made first, a plate
  taken with the tab in its window), and a flange that passes through the part, which would be merged
  with it (`clash`).
  **The outside corner** (`near_corner`, `far_corner`) is where the finished sizes are given from: to
  90° where the outside faces meet, and past it the bend's farthest reach.  That is this library's
  rule, stated and not cited.  `tests/bent_sheet.rs` is the gate.
- **A rib pressed into sheet keeps the sheet's thickness** (#1581, [0.389], `std.sheet`'s `Bead` and
  `Gusset`): every radius on one face is `of.t` more on the other, about one centre.  Pressing
  stretches the sheet, so there is no exact flat pattern: with `bent: 0` a rib adds nothing, and its
  line or its point says where it goes.  **A gusset's depth is from the sharp corner the two inside
  faces would meet in, square to its sloping face**, so it reads one way at any angle of bend, and the
  gusset is given its bend by an interface a `Bend` satisfies (`Elbow`).  **What cannot be pressed is
  claimed, and the claim fails**: numbers that make no rib, over the values (no flat between a
  gusset's rounds, a slope the bend's own round is in the way of, a foot too round for the bend, a
  crest its rounds cannot reach), and sheet that is not whole all round the foot (`missing`,
  `off_sheet`). `tests/pressed_sheet.rs` is the gate.
  **A gusset's foot is claimed no rounder than 0.95 of the bend** (#1771, `die <= 0.95 * on.r`):
  this library's limit, and no limit of sheet metal. There it is built and holds its closed form at
  every bend and lean tried (60° to 120°, bends of 1 to 5, sides to 25°), and to 0.97 there. Two
  limits stand past the claim. At 0.99 of the bend the shape exists and is not built: the ball's
  centres run round an arc of a hundredth of the bend's radius, and the kernel's one canal round the
  foot is not fitted there. At the bend's own radius the arc is a point: the ball stands still in
  the bend, where the kernel rolls none on across a seam.
- **A mesh is welded, and grouped by face** (`mesh.rs`).
  **Welding** is a T-junction fix and not a vertex merge: `weld` puts the vertices lying on an
  edge's interior into it.  A hash **cell** is sized to the object (`scale / 128`) while the
  tolerance stays `1e-9`; never conflate them.  `triangles` fans **from a corner where a piece has
  only corners, and from the centroid where it does not** (a vertex fan's zero-area sub-edges,
  dropped, re-open the T-junctions).  The test is per piece: has this polygon a vertex that is
  not a corner — one within the weld's tolerance of its neighbours' line, a length, since the
  rounding of the coordinates is one: read against its sides alone, a sliver 1e-4 long passed for
  a triangle and wound as the rounding of coordinates near 80 fell, against its own normal
  (#119)?  A piece no wider than the tolerance has its corners stitched into its own long edge and
  goes out along it and back; `weld` takes out what a piece walks out and straight back
  (`unfolded`), each edge with its own reverse, so its neighbours meet and nothing opens
  (`mesh::every_triangle_winds_as_its_normal_says`).
  **Grouping** is `mesh::grouped`: triangles in face-path order, a normal per vertex — the
  facet's own where flat, averaged where the face is `smooth`.  Across the ABI as **buffers plus a
  small table** (`gcs_solid_mesh`, `gcs_solid_normals`, `gcs_solid_faces_json`), all reading one
  memoised `Want::Mesh`; the same mesh as a renderer draws it, in the solid's own coordinates —
  over vertices shared within a face, with its sharp and tangent edges, its B-rep's own where it
  has one (app.md; `mesh::drawn`, `gcs_solid_drawn`, `core/mesh.ts::drawn`, #674) — and where it stands (`gcs_solid_placement`:
  the shape's serial, its geometry's — one for the solids of one binding — and a column-major
  4×4, `placement`) are what the box builds from (#412; `tests/drawn_mesh.rs`).
  `Document.solids()` names them (a solid has no proxy).  `tests/mesh.rs`
  is the gate and asserts the *before* as well as the after.
- **A mesh is cut to the object and a volume to the report** (`solid::mesh_unit`, `MESH_SAGITTA`).
  An exact solid reports its B-rep's own volume and area, its faces' fluxes and areas summed
  (`EvaluatedSolid::volume`, `area`; `solid_lang::a_reported_area_is_the_exact_solids`); for any
  other, `REPORT_UNIT` makes a *volume* good to 1e-4; a mesh is cut to a sagitta that fraction of the
  *solid's own diagonal* (scale-free), asked of the primitives' boxes.  `gcs_solid_mesh_unit`
  publishes it, and **a unit at or below zero *is* that choice**, resolved at the one seam
  (`Sketch::cut_unit`, read by `solid_boundary`, `solid_edges`, `solid_mesh`) — never per entry
  point (a sagitta of zero hangs the tab).  `tests/mesh.rs` asks it of all three.
  **The glass box asks with 0, and that is why zooming is free**: `unit` (a screen pixel) is
  wrong for a scene with its own camera.  `overview::scene3d` asks the same way (`SCENE_PX` for
  drawn polylines, `0` for the object's edges), so `Box3D`'s rebuild key omits the zoom.  **It
  includes the pose** (a fingerprint of the parameters): a drag moves numbers inside one sketch,
  so the datums (`overview::Layer::Datums`: panes, their axes, axes in space) are rebuilt every
  frame the pose moves.  **An object is meshed once and moved by its matrix** (#412): each is a
  group of its creases and faces in its own coordinates (`own`), kept while its shape's serial
  holds (`placement`) and given its new matrix every frame the pose moves, a drag or a scrub
  included; one whose shape changed is cut again, under a gesture or a wobble only where the core
  has it already (`placement(…, built)`, else it waits for the gesture to be let go) or its shape
  was changed in place (`shapeEpoch`).  `Box3D.sync` brings the scene up without rendering, and
  `stats` counts what it cut and what it only moved: `timeline.test.ts` scrubs
  `vtwin/assembly.sv` cutting nothing.
- **A solid is cut by a plane off the mesh it is drawn as** (`mesh/section.rs`,
  `EvaluatedSolid::section`).  The plane takes away the side its normal points to, and **a point
  on it goes with what stands in front of it** (`Section::height` snaps within `1e-9` of the
  mesh's extent, the weld's resolution, to nought, and nought is taken away): a face lying in the
  plane is cut along its rim and nowhere else.  **Each crossing is a point of a mesh edge,
  computed once** — filed by the edge's corners' bits, lower first, then by its own bits, so
  crossings at one corner on the plane are one point — and since the mesh is welded, a closed
  surface's crossings chain into closed loops with no tolerance (an odd-degree point starts an
  open chain, drawn and never filled).  **Which loop is a hole is how deep it is nested**, never
  which way the triangles wound it: even depth bounds material and is turned counter-clockwise
  about the normal, odd depth is a hole in the smallest loop one level out and turned clockwise.
  The face the cut leaves is each outer loop with its holes bridged in (Eberly, from each hole's
  rightmost corner) and its ears clipped by the exact `orient2`, a turn within `1e-12` of
  straight dropped as no corner (three points along one side made a sliver either way); its
  triangles are counter-clockwise about the normal, the face facing the side taken away.
  `Section::keeps`/`clip` are **the one rule** every consumer of a cut reads — `solventc --png`
  leaves out each sample and edge the cut takes away by it, the workspace's picks pass by them
  (`Sketch::cut`, app.md) — so what is drawn ends where the face begins.  `section_plane` is the
  rule with nothing sliced, for a pick.  Gates: `tests/cut_planes.rs` — the plate cut across its
  depth (outline counter-clockwise, hole clockwise) and through its hole (two pieces, either
  normal), a plane on a face or past the solid, a turned part across its axis (a ring), and
  library parts (flange, pulley, tray, elbow, a pattern) cut through their middles along each axis
  both ways, every cut closed, on its plane, facing the side taken away and **exactly its loops'
  area** (outer less holes, to `1e-9`).
- **A face is one loop and a solid's faces are named by path** (§6.8).  A face is a closed loop of
  edges on the one plane every point agrees about — *read* off the memberships, never written on
  the face.  It may have holes, `face(outer, holes: a, b)`, each a loop of the same plane; a hole
  through a body is often better a solid that `cut`s it.  An `in` block leaves
  a face and a solid alone, as it does a datum — they bear no points, and refusing them would
  split the design and the solid it is a section of across blocks.
  A boolean **never renames**: `block.near`, `block.far`, `block.side_l` (a prism), `bore.axis`,
  `bore.start` (a revolution), and through operands — `body.bore.wall`, `part.base.pocket.floor`,
  each operand by its whole path from the body's scope (`part.hub.body.ab` for an instance's
  `hub.body`, `part.joint[1].pad.near` for a copy's, [0.203], #760, [sets.md](sets.md)).
  A name whose face a boolean ate is a *fact the report carries*, never an error.
  E080 a face that is not a loop on one plane, E081 a revolution's axis, E082 a face a body no
  longer has.  A section cut across its own view is the drawing's to refuse (`drawing::render`).
- **A face of two members has one name where there is room for one** (#1930): the first written member's.
  A STEP file's `ADVANCED_FACE`, a glTF group, a mesh's groups, an edge's two faces and a callout's feature
  are each the face once, by that name, so a file's names are what they were. What is asked by a name
  (`--where`, `positions_where`) answers under every name the face has (`EvaluatedSolid::shared_areas`), and the
  solid's own area counts it once. Gate: `flush_members::a_face_is_measured_under_each_name`,
  `flush_members::a_file_names_a_face_once`.
- **A solid is called by the name the language reads it by** (#904 A14, `Sketch::solid_name`):
  a block's copy by its index on the declaration it holds (`vocab::public_path`) — the `pin` copy
  1 of a `repeat` in an instance `box` makes is `box.pin[1]`, the `body` of an instance `planet`
  made there `box.planet[1].body` — never the key it is held by (`box.#15.1.pin`), whose
  statement id moves whenever the file's statements do.  The key stays `SolidE::name`, what
  faces, layers, uses and a binding's renaming route by (statement identity under expansion,
  [relations.md](relations.md)); what is *said* reads `solid_name`: the timings, the reports, a
  refusal of export, glTF nodes, an STL's header and a STEP product, the objects the page is
  handed — and a refusal is placed by the solid it so names (`program::refusal_site` reads the
  name or the key).  **A name picks a solid by one rule** (`Sketch::solid_called`, `solventc --solid`):
  the name a solid is called, never its key; a name a block's copies go by without their index
  (`box.pin`) is refused saying each copy, one with an index short of a nested copy's
  (`peg[1]` of `peg[0][1]`, [0.322]) saying the full names, one two solids go by numbering them
  in the order they are written (`pad[0] (2)`, which picks one), and one nothing goes by saying
  the objects there are, so the name to write is learnt from the refusal.
  `a_solid_a_blocks_copy_makes_is_called_by_its_index` (`tests/face_names.rs`).
- **One cause is said once** (#572, `program::refused`).  After the solve a solid is refused
  (E080) in its own words only where nothing it is built on is refused (`solid::built_on`: its
  operands, and the solids a region's terms read — the body whose faces a round reads; a body is
  never refused itself, its operands are).  A solid refused only because such a root is, and a
  face borne on a body built on one (E082), is said by its statement **once**, as not built:
  **N080**, a note naming the roots, where each is said and the named solid between ("not built:
  it is built on `body`, made of `slot` (21:1), which could not be built"), `Diag::cause` the
  first root's span (`cause` under `solventc --json`).  So a round is one line however many
  `taken`s and `filled`s it made, and no piece of a region is a diagnostic.  Each is said where
  the document holds it (`refused::Placing`): a site in a module at the deepest instance on its
  path the document holds (the round that used `std.rounds.round`), else at the `use`
  (`modules::localize`).  **What is placed at an instance names the module's line** (#1056,
  `Placing::said`): said at `w := inner.Wall()`, its words begin with where the module writes
  it (`inner:18:36: `, as `localize` leads one said at the `use`) — a refused solid or face, and
  every other diagnostic `Placing` places (a surface's or a motion's E080, W113, W118, W119) —
  except inside a word `std` defines (`modules::is_std`), said at the statement that used it.  A
  face written inside its solid's term and named nowhere is called by the solid swept from it, by
  its path ("no solid can be made of the face of `w.p.body`: …", `refused::called_face`, W118's
  too) — so the copies of one component are told apart, and an N080 never names a face by its
  key (`` `w.p.#a477` ``).  The statement whose term writes the face says nothing more.
  **A round is refused, some, only as its body is built** (#387), never alone: a statement whose
  `a meets b` read a body left unbuilt so asks the body's own refusal, at the pose the
  drawing stands at, which solid it leads to, says that one once at its statement and itself as
  N080 pointing there — not the refusal over again at every round of a body the first is unioned
  into, and never at the one that failed
  (`a_round_refused_in_a_body_unioned_later_is_said_at_that_round`).
  `tests/refused_once.rs` is the gate.
  **An operand's fault is the operand's** (#962, [0.225]): a face no solid can be made of —
  an edge of its outline or a hole with no length where the drawing stands
  (`solid::edge_of_no_length`, by the kernel's own test `brep::build::no_length`, each edge's
  length a length whatever its parameter measures — an arc's radius times its turn — against the
  face's own reach, not its distance from the world's origin), or loops that
  bound no simple region (`section::face_polys`' refusal) — is `solid::face_fault`, read off the
  sketch before anything is built.  A primitive swept from it is refused for it (`validate`, in
  the face's words, never the kernel's `loop 0`), and `refused` says the fault **once, at the
  face's statement** (E080: the face, the edge, its two points and how far apart they are —
  "`outline`'s edge `stub` has no length: it runs from `b` to `b2`, which coincide, so no solid
  can be made of `outline`"), however many solids are swept from it; each of them, and each round
  or chamfer over them, is a note that it is not built (N080) pointing at the face
  (`refused::Root::Face`).  So a round says only that its operand was not built: through 0.224 a
  zero-length line in a prism's face was said at the prism in the kernel's words and again at the
  round by every piece (`taken[1]`, `filled[1]`, …), their body and the pieces built on each other
  all round.  **A refusal's chain never leads a solid to itself**: a stock split off its body
  (`as_body`) goes by the body's name, which picks the body, so a stock refused in its own words
  (`` `slot`: a draft … ``) was led to the body built on it (`refused::Causes::new`'s `led`), the
  body's rounds built on that, and no solid was a root — every piece of a round written straight
  over a refused operand said the refusal again; a name the solid itself goes by leads nowhere,
  and a statement a root is said at says nothing more.
  **A refusal says what the solid is built from that the drawing leaves free** (#996,
  `refused::free_beneath`): a root's E080, and an export refused (`program::with_free`, what
  `solventc` says of one), go on to name each number of what the solid's term is written over
  (`Sketch::children`, read through, each entity's own numbers) that the solve could still move
  (`Diagnosis::under_params`, read structurally, once, only where a solid is refused), as the
  document names it and at the value its hint left it, and the freedom among them — "…; what it is
  built from is not all held by the drawing: `k.r` at 8mm stands where its hint left it (1 degree
  of freedom), so its shape is the seeds', not the drawing's — state the number meant".  A note on
  the refusal, not a warning on every solid: a drawing left free on purpose (a crank's angle, a
  slider) builds what its seeds put, and the solve's report says its DOF; where a solid is
  refused, its numbers being the seeds' is the first thing to know (the issue's elbow: its arc's
  radius no dimension stated, its ends' hints putting the tube 9.2e-7 over the legs, refused as a
  kernel fault while the reporter read the arc's span for a cause).  A drawing that holds every
  number the solid reads is refused in the words alone.
  `refused_once::a_refusal_names_what_the_drawing_leaves_free` is the gate.
  `refused_once::an_edge_of_no_length_is_said_once_at_its_face`,
  `a_face_no_solid_is_made_of_is_said_once_for_every_solid_of_it` and
  `a_round_straight_over_an_unbuildable_operand_is_said_once` are the gates.
  **A declaration refused while elaborating shifts nothing onto another** (#952,
  `program::solids::res_forget`): what is declared is numbered where it is to be made, and the
  sets a region reads (`Probes::terms`) are gathered before the solids are built, so forgetting a
  refused solid or face renumbers them with the resolver — a set over the refused one itself
  refused with it, said once at the cause.  A round over a body declared past a refused solid had
  its region read itself until the stack ran out
  (`solid_lang::a_refused_solid_shifts_no_set_onto_another`).
  A solid refused in words that lead through another (`` `x`: `part`'s faces: `filled[3]`: … ``,
  a round's piece reading the faces of a body another round left unbuilt) is built on that one
  (#948, `refused::chained_cause`), so the round the kernel refused is the root, said in its own
  words from its name on, and each statement reading its body a note.
  An export refused in a solid's words (`` `b.#31.0.#…filled`: its exact construction disagrees
  with the field ``) is said the same way (#881, `program::refusal_site`): at the document's
  statement that made the innermost solid its chain names (`` `c`: `` or `` `c`'s ``, else the
  first solid it names), placed by `Placing` — a round's piece at its round — `solventc` printing
  it `file:line:col: error[E080]` as every diagnostic, from that solid's name on and once a
  statement however many exports reach it; at the exported solid's statement where it names none.
  A refusal calls a solid by `Sketch::solid_said`: the name it is called, or its key where solids
  made apart go by that name (two rounds over one body each make a `filled[3]`), which places
  none (#948); where it is said, every key in it (a kernel's face, `#71.0.#7.1.taken.round`)
  reads as its path (`vocab::public_words`, `taken[1].round`), as every message's does
  (`Diag::new`).
  `round_lowering::a_refused_rounds_piece_is_said_at_its_round` and
  `refused_once::a_refusal_is_said_at_its_round_by_the_names_the_document_reads` are the gates.
  A continuous sweep is drawn by its material field alone, so one whose field cannot be read is
  refused too (`solid::refusal`, what `refused` asks of every solid), at its statement and in a solved document as in any other (#588: "`space` sweeps
  `pyramid`, whose material the field does not read: …"), and what is built on it follows as
  N080 — never a solved report and a solid that silently names nothing
  (`planar_subtraction::a_sweep_the_field_cannot_read_is_said_at_its_statement`).
- **A solid drawn and not built says so** (#762, `EvaluatedSolid::unbuilt`).  An evaluation that
  is not its solid's exact build — its material field's surface, where `sweeps_among` finds an
  operand no exact construction builds, or the facet term, where `exact_preimage` is refused —
  carries why (`solid::Unbuilt`: what it is drawn from, the first refusal in the core's words,
  how many more): a region's refusal by the entry that recognised it (a round's gate: "its exact
  construction disagrees with the field at …"), or that none builds it; a sweep no ball's tube
  builds; a shell's cavity refused (`solid::field_only_reasons`, `sweeps_among` read for its
  reasons, building nothing it did not).  An exact build's mesh, a host's included, a solid
  built with no material, and a developable panel's band (whose faceting from its rulings is its
  build, #645; a body built on one carries its refusal) carry none, and a placement of a binding's representative carries its
  representative's.  A field the mesher cannot close (`FieldMeshing::Now`) is refused with the
  build's refusal beside its own, in `Unbuilt`'s one wording ("…; the field's to mesh, not
  built: …"), the cause to fix.  Whatever writes a look at a solid from an evaluation — `solventc --png`,
  `--gltf`, the faceted `--stl` — says it against the file it wrote, in `report::unbuilt_text`'s
  words ("`keeper` is drawn from its material field, not built: …"), the file still written and
  the exit unchanged, since what was asked is all there: a quick look is never read as "this
  builds" when the export would refuse it
  (`shell::a_shell_not_built_says_why_before_it_is_drawn`,
  `cli::a_picture_of_a_solid_not_built_says_so`).  Where the look is to be meshed from the field
  here and now, the line is said **before** that refinement, and not again after (#961,
  `Sketch::field_meshed_ahead`: the `Unbuilt` the evaluation will carry, from what it asks first —
  validation and the routes' refusals — never the mesh): the refinement is what such a look waits
  on, and a slow one is then told from a hang with its cause known at once
  (`refused_look::a_refused_round_is_said_before_its_field_is_meshed`).  Asked only whether it builds
  (`--build`, `export::all_built`), an object so refused is answered with that line and its field is
  not meshed at all (`refused_look::a_refused_round_is_said_not_built_without_its_field_meshed`).
  **And whether the shape can
  exist at all** (#961, `Unbuilt::impossible`, `lowering::Refusal`): true only where the refusal
  shows it cannot — the kernel's `Kind::Impossible`, a ball wider than its wall
  (`round_lowering::a_round_wider_than_its_wall_is_refused_by_the_wall`) or than a hollow it would
  stand in (`round_onto_round::a_ball_wider_than_the_fill_is_refused_saying_both_radii`), a corner
  tighter than a round's ball (`tight_corners::the_corner_example_is_its_closed_form`), or a circle
  smaller than the ball that rolls round it (a rod's rim,
  `tight_corners::a_round_pockets_floor_and_a_round_boss_rounded_to_their_radius`) — and such a refusal is the
  one said, whatever else of the solid is refused; anything else is a shape not finished
  (`refused_look::a_solid_whose_round_is_refused_is_drawn_in_bounded_time`).  A picture of a solid
  whose round is refused, either way, is the part without it, every other step exact, said so with
  why (`solid::without::refused`, `report::without_text`: "a round or a chamfer that cannot exist"
  only where that is shown;
  `refused_look::a_part_is_drawn_without_the_round_that_is_refused`,
  `cli::a_picture_leaves_out_a_round_that_cannot_exist`,
  `cli::a_picture_of_a_part_whose_round_is_refused_is_the_part_without_it`): the field of one may
  take minutes or never close.  Where the rest does not build either it is its field's, as a glTF
  or a faceted STL of one not finished always is.  **Of a solid whose round cannot exist neither
  file is written** (#1731, `Sketch::evaluated_for_file`): the glTF or the faceted STL ends at once
  with the reason, the run failed, its field never meshed.  What the field would draw is no shape
  there is, and nothing in the file, of the field or of the part without the round, says that it is
  not the part (`refused_look::a_part_whose_round_cannot_exist_is_written_to_no_file`,
  `cli::a_picture_of_a_solid_not_built_says_so`).
  `--where` says it too,
  before the measures (#996: a casting's measures waited minutes on a stand-in said nowhere), and
  where the stand-in could not be made says why rather than that the name measures nothing; and
  the time is the stand-in's — `progress::Work::stand_in`, `meshed part from its material field,
  its exact build refused` (or `faceted … from its facet term`), within the evaluation, so
  `--progress` and `--timings` never give it to a build
  (`cli::a_measure_of_a_solid_not_built_says_so_before_it_is_measured`).  **A named face is measured
  as the whole is**: `EvaluatedSolid::face_areas` reads each off the exact B-rep, or off the areas a
  supplied build carries (`ExactFaces::areas`, through `Display::bytes`), and the body's area is
  their sum; a face's was its display mesh's facets, 0.07 % off under an exact total, and a swept
  body's total was too.  One with no exact build is measured by its mesh, and `--where` says so
  after its numbers, a `note:`, and in the JSON's `notes` (`report::off_a_mesh_text`).
  `solid_lang::a_reported_area_is_the_exact_solids`,
  `object_builder::a_supplied_builds_faces_are_measured_exactly`.  The other way round (#904 A15): an exact
  export refused never writes the field in its place — its file is the build held to the
  tolerance, and a field's mesh is neither — but where the solid's boundary is its field's
  (`Sketch::is_swept`) an exact STL refused is followed by what writes that reading, in the core's
  words with the host's name for its faceted output (`report::field_read_instead`: "`swung` is
  read by its material field, and `--stl-backend mesh` writes that reading instead: …").  The
  faceted STL is the evaluation's, asked of no class: admission gates the exact outputs only
  (`kernel_blank::a_field_read_body_is_offered_its_fields_writing`,
  `cli::a_body_refused_exactly_names_what_writes_its_field`).

- **A face family is a face that runs** (§6.9 [0.97], `solid/family.rs`; #243 L1).
  `solid({ p | some s: p in I(…).f at s })` ([0.199], #737, [0.205]; through 0.198 `sweep(I(…).f
  over s)`) is a set the flattener reads as `Sweep::Family(FamilySpec)` (`said::family`,
  `Walk::family_said`, #744), in place or under a name, `s` a declared parameter whose interval it
  runs over (#398 B, [0.145]: `Walk::family_parameter`, the formal the call gives it or the one
  named as it, `Held::formals`; `over s in (a, b)` is refused); the flattener walks the instance
  **drawn**, under a key the source cannot write (`#f<count>.`, the families counted as they are walked, so its declarations are
  anonymous), the running formal left unbound so `bind` makes it the free value `#f12.s` — and
  **held** (`flatten::Held`): a text affine in it carries it as any unknown's, its coefficient
  written with the dimension the two differ by (`of_vals_in`: `(-12mm * #f12.s + 24mm)`), a text
  that is not is kept and written in where it is read, as a trace keeps one; a pin `t == s` ties
  to it, a seed reads it at the middle, whether the seed names it or reads a formal kept as text
  over it (#388, `seed_texts`; gate
  `face_family::a_section_seeds_itself_off_a_law_of_the_running_number`).  The elaborator holds each (`Sketch::hold`): a **fixed**
  parameter, which `expr::evaluate` reads as a number (no free variable, any arithmetic), which a
  contact pinned to it owns (`Sketch::add`), and which `owned_arg`/`graft` carry by name.
  `SolidDef::Family { face, station, own, over }`, `over` its running number as a parameter axis
  (`model::Running`, [parameters.md](parameters.md): its name the key in `Sketch::held`, its
  dimension the formal's, its ends as written): `station` is every entity the instance
  made and read (by key prefix, the face's edges and their children), and `own` what of it was made
  for the family alone — `Sketch::stations`, which `drawn()`, the panes, the pane picks and
  `callout::layout` leave out, and `Sketch::unseen` tells the page to.  The corners a loft joins,
  and the whole drawing where the station is the drawing itself, are the drawing's and are drawn
  (gate `outline::a_lofts_station_is_a_part_not_drawn_till_opened`).  The page draws one it has
  opened ([app.md](app.md), `Sketch::open_stations`).  **The drawn station is
  solved with the drawing at the middle**, so the document's DOF and diagnosis are its too.
  **Evaluation re-solves it** (`family::built`, memoised in `Caches::family` against
  `MemoKey::at`, which reads every parameter and every constraint's number, and beneath it in
  `Caches::stepping` against what the stepping reads, `family::stepping_key`: each leg's part
  written out whole and what the leg reads besides, never where the drawing numbers its
  entities, nor the family's own index, which moves as a pass draws more solids before it — so a drawing moved where the stations do not reach, as an elaboration's next pass
  draws it, steps the family and its exact walls (`family::walls`, read once of a stepping) again
  nowhere — nor does the drawing solved, where the station stands, solved at home, where it stood
  stepped before (`family::home_of`, to 1e-9: every station goes on from that one; a chain's later
  legs and a station stating a rate are read as they are drawn).  Each station after the first
  solves only what the running number reaches (`follow::Still`, [parameters.md](parameters.md));
  gate `family_rounds::a_family_is_stepped_again_only_where_its_stations_move`): the
  station's part
  (`graft::Part::around_all` from the face, every primitive, plane pose, lift and outer free
  variable not the station's held fixed — a plane's origin is no wall while its plane moves, and
  a plane held along drawn lines keeps its intrinsic rows across `graft`), then a run from the
  middle to each end: the running number moved, `expr::evaluate`, a solve started where the
  last two stations carry it, and **a station must be regular** (`System::rank` = `n_free`).
  Steps are as long as a cubic through four solved stations stays within the sheet's flatness
  (the extrapolation's miss × 9/384); the facets between are filled in by that cubic
  (`densify`): as the chord rule asks of every sample's run (owed, to `MAX_STATIONS`), and as a
  wall's twist asks of its quads within `FACETED` samples × stations.  **An end that will not
  solve is read as its limit**: the stations close in to `LIMIT_GAP` of it and the samples are
  carried there quadratically (`limit: true`, never solved); an interior station that will not
  solve is halved to `FINEST` and refused there.  Each loop is walked once (`walk_face`, the
  loop's rule), each edge sampled at fixed fractions of its own run at every station (a line its
  start, an arc by angle, a circle from its plane's `u`, a spline by parameter), the counts the
  finest station's.  **Judged** at every solved station: each loop valid on its plane and wound
  as at the middle, holes inside and apart, no edge lost (its run under the flatness) or turned
  over between stations; an end may lose an edge or the whole section (its samples run together
  within the flatness).  **And ahead**: every sample of each station on the far side of the one
  before's plane, the way the family moves, else the swept volume crosses itself.  Faceted
  (`Family::primitive`): caps by `profile::cap`'s strips, none at a vanished end; walls the quads
  between stations, flat as one facet, gently bent as two, twisted past the flatness **fanned
  from the middle** (four triangles, which hold a ruled patch's volume where a diagonal errs to
  one side); a wall is `smooth` where its facets do not lie in one plane; the caps' strips welded
  into the end rows only.  Walls are the face's edge names under the path of the face's scope in
  the instance (`body.sec.ab`, `body.sec.inner.loop.ab`), the caps `start` and `end`.  A station's
  dimension may read a number of the geometry it was given (`rim.r`, `a.x`): the flattener
  records it (`Expansion::reads`) where it would refuse one outside a trace, the elaborator holds
  it reading that scalar (`HeldNumber::reads`, refreshed by `expr::evaluate`), and the part
  brings the read geometry along; one of the station's own is E103.  **Its walls are exact** (#243
  L2, `family::walls`, `brep::family`): once the faceted family is judged, the station is run from
  the middle to each end in **pieces**, each solved at its six Gauss–Lobatto points (warm from the
  last two) and **checked against a station solved between its last two** — the polynomials
  through the six must pass every edge of it within `EXACT` (1e-10) of the section's size, else
  the piece is cut (as the miss's sixth root says) — an end that will not solve read as its
  limit, the last piece's nodes stopping `LIMIT_GAP` short.  **A piece ends where a point of the
  station passes a knot of the spline it runs along** (#1633, `family::passed`, `at_knot`): the
  stations are smooth to either side of it and no polynomial runs over it, so the running number at
  which it is passed is solved for and is where the piece ends, whether the place on the spline is
  a statement's own number (`Constraint::curve_contact`) or a traced body's (`traced::on_spline`:
  the poles of a sheet's section at a height, `skin at v`).  Left to the check, a piece lay across
  the knot wherever the lengths before it had come to, a rounding's worth of the drawing deciding,
  and the hull's inside, an offset, which reads its wall's slope, moved by 9e-7 mm where its
  drawing moved by 1e-14 (`face_family::a_walls_pieces_end_at_the_knots_its_section_passes`,
  `benchy::a_solid_moves_no_further_than_its_numbers`).  **An arc shrunk to a point at an end
  that solves turns through the limit of its turns** (`limit_turns`): a point has none, and what
  the solve leaves there, run into the polynomials, carried the arc's end off its neighbour's
  (`loft_examples::walls_meet_along_their_rails_beside_an_arc_shrunk_to_a_point`).  Each edge is **numbers** (a line its
  ends; an arc its centre, its radius vectors to its start and a quarter turn on, and its signed
  sweep; a spline its poles and parameter span), and the recipe's `family` node carries them at
  every node (points about `Writer`'s origin, directions scaled), so the solid is a recipe node
  like any other: Booleans, meshing, STEP and the evaluated solid read it (`exact_solid`, rung 3).
  A traced curve in the section has no exact wall yet (refused there; the facets answer).  The
  native OCCT host refuses the node (its lofts are the oracle at L10).  `tests/face_family.rs` is
  the gate: the L0 programs (`docs/lofts/l0/`) against their closed forms, every one to 1e-9 off
  the B-rep (`props::volume`, `Brep::check`), a slab cut by the twisted duct, STEP read back.
- **A loft is library words over the family** (§6.9 [0.100], `rust/lib/std/stations.sv`; #243 L3).
  The station words say only where a station stands: `std.stations.OnArc` (of an arc's turn), `std.stations.OnSpline` (a spline's parameter),
  `std.stations.On` (any `path`: a line, an arc, a spline, a traced curve — L4, a line touching a
  round at a point of it drawn in its plane, `planes::incidences`), `std.stations.Helix` and
  `std.stations.OnHelix` (L6, below) — each a component holding a plane `n` square to its path, its
  `v` along `up` (`On`'s at its home: [0.123], its frame integrated, below).  `On` and `OnSpline`
  seed their tangent ahead along the guide (`hint(at: m, along: g)`, `entities::rate_along`) and
  their plane off `up`, so the drawn station starts on the branch whose `v` is `up`'s
  and whose normal runs the way the guide does — never the mirror, which a sign-free `parallel`
  would otherwise leave to wherever the solve started (`tests/paths.rs`,
  `the_frame_keeps_up_up_on_every_guide`).  The section is the writer's component drawn `in st.n`,
  reading `s`; two sections correspond by being one.  **No Rust reads a word's name**, and there is
  no loft constructor: `SolidDef::Loft`, `Sweep::Along` and `solid/loft.rs` are gone, and `along:`
  in a solid's brackets is refused at the key saying what to write
  (`parser::declarations::sweep_arg`). `brep::build::ruled` joins a section only to its own image (a
  drafted prism's offset, a canal's screwed disc), edge for edge; the recipe has no `loft` node.
  The two-face word (pairing two sketches drawn apart) returns at L8 (finding 8).  `tests/loft.rs`
  is the gate: `solid_loft`, `solid_elbow`, `solid_bend` and `solid_twist` at their closed forms off
  the B-rep to 1e-9, their walls by name and kind, `std.stations.On` agreeing with each kind's word.
- **A guide in space** (#363 S1, [0.122]): a curve traced in space is a `path`, so a station
  stands on it by `m in(t == s) g`, `g tangent(at: m) tl` and a plane square to `tl`
  turned by `Minimal`'s rate from a home square to `up` — the frame integrated, as along
  `std.stations.OnHelix` — which is `std.stations.On` itself since [0.123] (S2: a frame holding `v`
  along `up` at every station leaned its plane off square to a twisted tangent, silently).  `On`
  over a planar guide is `OnSpline`'s algebraic frame, corner for corner (`tests/rates.rs`).
  `tests/space_paths.rs` is the gate: a 2 × 2 square along two turns of a traced helix (r 10, rise 10) at 4·√((40π)² + 10²)
  off the exact B-rep to 1e-9 and corner for corner `std.stations.OnHelix`'s under `Minimal`; the
  frame turning −28.5576° a turn against Frenet's (r 10, pitch 5), to 1e-9; a traced surface
  refused; `std.stations.On` on the traced helix `OnHelix`'s solid corner for corner; an off-centre
  square round `pipe.sv`'s U at 4·(60 + 23π), its frame carried across the joints.
- **Frenet's frame** (#363 S5, [0.125]): `std.stations.Frenet(g, s:)` holds its plane square to the
  guide, `u` along `line(m, c)` to the centre of curvature (`g curvature(at: m) c`, `curves.md`)
  and `v` the binormal (seeded `tl` turned −90° about it, the one sign a seed picks, and kept by
  warm starts), an algebraic station — no rate.  Where the curve has no curvature the centre's
  rows lose their rank and the station is refused there ("not held"), never followed.
  `tests/space_paths.rs`: along `ribbon.sv`'s helix as a traced curve it is `std.stations.OnHelix`'s
  `facing` solid corner for corner; a curve straight for a third of its run is refused at a
  station; a surface's centre is E040.
- **A chain is one path** (§6.9 [0.102], #243 L4, finding 6).  A `path` formal of a family's
  instance given a named open chain (`flatten::chain_argument`, the chain found among the
  statements walked so far) makes the family **legs**, one per link its interval reaches
  (`walk_legs`): the instance walked again under `#f12_k` with the formal given link `k`, its own
  running number held at the middle of its part of the interval, the formal read as `k` past it
  (`bind`: the free value's constant), so a law reads the chain's `s` everywhere; a contact pinned
  to `s` on the link itself is pinned to the leg's own number (`settle_relation`'s `leg_named`,
  the operand matched through the alias table), and one on anything else past the first link is
  E103.  The running formal must be a `Scalar`, the interval within `(0, n)`, the chain open
  (E080).  The elaborator gives `SolidDef::Family` its `legs` (`FamilyLeg`: face, running number,
  link index, and the station's entities in the order of their names under the leg, so legs
  correspond entry for entry); `face`/`over.name` are the first leg's and `station` every leg's.
  `SolidDef::legs` is the one reading: a family over one path is one leg.  `family::march` steps
  each leg over its own part (`leg_part`) — the first from its drawn station, **each later one
  from its first station, its part started where the last leg ended** (`carry_over`: points put
  at the same place in space, their lifts on them, planes in the same pose, radii the same: a lift
  left where the leg was seeded is brought over by the solve, which turned a rated frame 0.02 mm at
  a bar's corner), so the drawing's branch
  on the first link is carried along the chain — settles the samples across every leg, reads
  only the family's own ends as limits (a joint that will not solve is refused), shifts each
  leg's stations by its index, judges the whole run and densifies leg by leg; the joint station,
  solved on both legs, is kept once.  `family::walls` runs each leg's pieces the same way and
  joins them, so a wall is one name over every link; the kernel cuts it into a face a band where
  the motion changes (`brep::family`, the kernel's topology.md), so a pipe's straight is a cylinder
  and its bend a torus, and a wall one plane over them all is one face.  `tests/paths.rs` is the gate:
  `docs/lofts/l0/pipe.sv` (a U of three lines and two quarter turns) at the sum of its pieces'
  Pappus to 1e-9, its wall's faces by kind, a box carried along it, a round along the whole of that
  box's edge, their mirror images, a radius law in `s` over the chain, part of a chain, the refusals.
  **A chain across planes** (#363 S4, [0.124]): a straight between bends in two planes touches
  each by `TangentCircleAt3` (`space.md`), so the bent pipe is one chain.  **A station that
  states a rate on a link past the first is carried** (`program::solids::carry_legs`): its rows
  `Constraint::carried` (no row of the drawing: `states_rows`) and its own parameters — entities',
  points' lifts, planes' normals, contacts' places — held where seeded (`Sketch::carried`), since
  only the last leg's flow knows its frame (a guide along `up` there left the drawn station's
  turn a freedom); `part_of` gives both back to the leg's part.  `tests/space_paths.rs`: the pipe
  of #363 (line, R20 in `std.top`, line, R20 in x = 20, line) a 4 mm tube at 16π(60 + 20π), a
  2 × 2 square at 4(60 + 20π), a bar off its centre line at its centroid's path, and the end
  cap's frame (tangent +z, `u` −x, `v` −y) to 1e-9.  **A chain drawn in space turns either way at
  an arc** ([0.127], S6): an arc over points in space faces its minted plane as its points do, so
  L0's S-bend — a left turn then a right — is one chain (`in_space_a_chain_turns_either_way_at_an_arc`,
  Pappus, its second bend's plane facing −z).  **In a plane, an arc may turn clockwise** ([0.128],
  `Decl::sense`, parsed for an arc as `sense: cw`, read as `Deferred::Clockwise`).  **One no
  chain enters at its start is the counter-clockwise arc from its end** (#573): `arcs_in_space`
  swaps its start and end in its own plane and files it in `Sketch::reversed`, so it owns what
  `arc(center: k, start: b, end: a)` owns — no minted plane, whose attitude and origin cost 36
  unknowns an arc (each `ring` copy its own) and took the blame for the drawing's freedom — and
  everything that reads an end or a fraction reads it as written: `resolve::follow` and
  `Sketch::scalar_names` (`--where`, a seed's read) through `drawn_from_end`, a tangency's `at:
  start|end` (`Constraint::contact_point`), a fraction's `t` (`point_along_arc`'s constant, its
  seed in `infer`), a frame along it (`guide::Path::read`), a seed's step along it; `graft`, the
  JSON (`"reversed"`) and the lifted text (`sense: cw`, ends as written) keep it.  A clockwise
  half turn was E060 through [0.218]; it is the half clockwise from its start now, as a
  counter-clockwise half turn is the half counter-clockwise (#952).  `tests/clockwise_arc.rs`: the issue's arc and its ring at 9 unknowns
  and no plane more, a free radius named as the arc's, the names, a tangency at `start` and
  `t == 0.25` against the counter-clockwise arc's `end` and `0.75`, a copy, the JSON and the
  lifted text read back.  **One a chain enters at its start is so too** (#952): it was drawn in
  its plane turned over, on ends of its own standing for the drawing's, and a closed chain through
  it walked those ends and met neither neighbour (E080) — now it is the counter-clockwise arc from
  its end like any other, and what walks a chain reads its ends as written
  (`solids::faces::validate_chain` asks `arc_reversed`), so the S-bend in `std.top` is one chain
  still (`a_chain_in_a_plane_turns_right_at_an_arc_said_to_turn_clockwise`), the arc costs the
  unknowns it costs alone (`a_clockwise_arc_a_chain_enters_at_its_start_is_drawn_from_there`), and
  the issue's lens — a clockwise arc between two counter-clockwise ones, closed as a named chain —
  is the face `face(a, k, b, l)` is (`a_closed_chain_through_a_clockwise_arc_is_a_face`).  **A chain walks an arc it
  enters at its end from there** ([0.129]): `program::entities::walked_back` reads each named
  chain before the arcs are drawn — an arc whose end the link before leaves at, or, first, whose
  start the link after enters at — and files it in `Sketch::walked_back`.  **In a plane it is
  drawn as it is written** ([0.251], #528), on the drawing's own points, and
  `Sketch::arc_runs_back` says it runs against the way it is drawn — as one said to turn clockwise
  does, and one both does not — which is asked by what runs along it (`Path::read`, a fraction's
  `t`, a seed's step, `validate_chain`), so a closed chain through it is a face and it may be a
  half turn.  Through 0.250 it was drawn in its plane turned over on ends of its own, which met
  neither neighbour of a face's walk (E080), and a half turn was E060.  In space `arcs_in_space`
  draws it from its end (`Sketch::arc_turned_back`): start and end swapped, so the plane through
  its points faces the other way.  An end's name is the end written either way: `resolve::follow`
  reads `k.start`, and `relations::written_end` a tangency's `at: start|end`, swapped where the arc
  is drawn from its end.  The parser reads which arcs a chain walks back before it threads a joint
  (`chains::walks`, both ends written): each joint's word, a corner one side leaves unnamed and an
  open joint's weld are at the end the chain meets, an arc left where it was entered names two
  points, and a round takes no such arc.  An arc two chains walk opposite ways is E080.
  `tests/arc_from_its_end.rs`.  `a_chain_walks_an_arc_it_enters_at_its_end_from_there`: the S-bend in `std.top` with its
  right turn written from `f` to `e` (declared in the chain, or named), Pappus, the names claimed;
  the bent pipe's second bend written clockwise from `f`, both tubes; the S-bend in space.
- **A law is an expression in `s`** (§6.9 [0.103], #243 L5, finding 10).  A twist or a scale is a
  dimension of the section reading the running number; no word takes a `law:` (no function values).
  `std.stations`' `Twisted` (the point `reach` along the station's `u` turned `twist · s` — [0.118],
  the second point a section drawn once is carried to, `f := prof mapped(o -> n.origin, x ->
  tw.t) in n`; through 0.117 a plane of axes a section was drawn on corner by corner; since
  [0.138] a turn of `n` about its origin read at that roll, and since [0.141] `x` drawn in that
  turn standing at `twist * s`, `t := x in turn`), `scaled` (a point at `(du, dv)` scaled `1 +
  (scale − 1) · s` about the plane's origin) and `scaled_radius` take a total and run it linearly;
  any other law is the word given another fraction (`s: 3 * s^2 - 2 * s^3`) or the writer's own
  expression.  **A number given
  over `s` that is not affine in it is kept as text** (`Walk::held_text`), whichever formal it is
  given to: a component's (`keep_text`, into `held.texts`; `bind` then makes it no unknown, and
  `settle_text` reads the kept text before the closed scope's reach) or a relation word's
  (`apply_word`, written into the body's dimensions); the running number written in is no geometry's
  read (`note_dim_reads`).  Through 0.102 the first became an unknown of the drawing (the station
  "not held: 1 degree of freedom") and the second E103.  A `when` reading the running number is E040
  in its own words (`values::Names::running`, the walk's `held.names`): a `when` is made once, the
  station one shape over the run, and `min`/`max`/`abs` write a law in pieces.  **A station's own
  parameters are never held** (`family::part_of`): a primitive outside the station — a closing edge
  another face of the instance minted, named by nothing under it — holds only what is not the
  station's, else sweeping the instance's other face froze its corners where the drawing stood and
  no station past it solved.  `tests/laws.rs` is the gate: twisted extrusions at A·L (0°, 90°,
  −450°, eased), a twisted square round a bend at Pappus, square and round frusta (twisted too), a
  sine swell (closed form) and an eased scale (a quadrature exact for its degree), each given its
  word as a fraction, a law in pieces (`max`), the `when` refusal and two faces of one station, each
  off the exact B-rep to 1e-9.
- **A screw is a motion read at a roll** (§6.9 [0.110], [0.138]; #243 L6, #366).
  `std.stations.Helix(base, pitch:, turns:, s:)` is `base` carried by the screw about its normal
  through its origin (a frame's `screws(pitch)` about `base.normal`) to `360deg · turns · s`: `n`
  the base so carried (a section in it sweeps a twisted prism), `axial` `n` turned a quarter about
  its `u` — `u` out along `n.u`, `v` up the axis (a thread's).  `std.stations.OnHelix(base, r:,
  …)`'s `n` stands square to the helix of radius `r`, `v` up the axis leaned by the lead angle (a
  coil's wire): `base` tilted about `base.u` by `90deg + atan2(pitch, 2πr)` and slid `r` out (one
  screw about that axis, read at its turn), then carried by the helix's screw.  Every frame is a
  carried one — since [0.141] drawn in a frame whose value is the roll, `n := base in screw` with
  `fix(value == 360deg * turns * s) screw` ([parameters.md](parameters.md)), through 0.140 `n :=
  base at(under: m) τ` ([frames.md](frames.md)) — about its frames' own axes, so **no direction
  is held by a seed** and no plane stands against its lines — which the ordinates of 0.110–0.137 did
  not ensure: where the solve started decided whether a station's axes ran with their lines, and
  `lofts/spring.sv`'s, `ribbon.sv`'s and `l0/spring.sv`'s thread's drawn stations stood turned (the
  solids alike to 1e-13, the sections' frames not).  A negative pitch winds left-handed, the
  right-handed solid mirrored in the base plane.  The axis is `base`'s normal through its origin.  A
  family such a station sweeps is the screw's sweep (`stated_carry`, `generating.md`): its walls the
  first rim carried by the motion's own screw. `tests/helix.rs` is the gate: square and V threads at
  A · 2πr̄ · turns (Pappus, r̄ the centroid's), flights square to the axis at A × the rise
  (Cavalieri), a spring at A × the helix's length, left-handed mirrors (corner for corner, matched
  by place), each off the exact B-rep to 1e-9, and the fast path (`brep.md`);
  `tests/carried_frame.rs` holds each station to its closed form.
- **Several sections are drawn on rails** (§6.9 [0.111], #243 L7).  A corner's rail is its
  places in order, one a section; the station's corner stands where its rail meets the station's
  plane.  **Chains run in step**: `flatten::chain_arguments` finds every `path` formal given a
  named open chain, `walk_legs` gives each its own link `k` on leg `k` (refusing chains of unequal
  counts, E080 naming both), and `Held::legs` keeps every link a leg runs, so a contact pinned to
  `s` on any of them reads the leg's own number (`leg_named`).  A guide cut at the sections and a
  chain of lines through each corner is the **ruled** loft, piecewise in `s`; its walls meet at an
  angle at each section, which the exact build makes an edge (`brep.md`, creases).  The **smooth**
  loft's rail is `spline(through: …)` (`curves.md`), one span a link, so with the guide cut the
  same way its sections still stand at `s = k`.  **No guide**: `std.stations.Across(a, b, c, s:)` is
  the plane over the lines from the place at `s` on rail `a` to those on `b` and `c` (Helix's way, a
  plane over two lines sharing an end).  A rail drawn in a plane is reached by a corner drawn in the
  station's plane and that one (`point in st.n, front`): a point another plane already draws is not
  drawn in a spline's plane by its contact (#249's rule is for a point in space).
  `tests/sections.rs` is the gate: the spline through a chain's corners against control points
  solved apart from its end conditions on the curve's derivatives (tangent and natural), a ruled bottle at the sum of its frusta with an edge at
  the shoulder (two cones, one name), a loft with no guide at its prismatoids and, on three splines, by quadrature, a smooth bottle by
  quadrature on every span, its wall square to the base cap and tangent to a turned neck's cone,
  and the refusals; `face_family`'s bottle is `docs/lofts/l0/bottle.sv` over the spline through
  its rims.
- **Two faces drawn apart, and a section held to its rails, are library words** (#243 L8,
  [0.113]): no Rust names them.  `std.stations.Ruled(a, b, s:)` walks the two faces in step (`cycle
  (ea, eb) in (a, b)`, `language.md`), joins corner `k` of each by a straight rail, stands each
  corner `point in st.n` on its rail with `st := Across(rail[0], rail[1], rail[2], s:)`, and is
  `face(side)` of its copies, so its walls are `body.side[k]` from corner `k` and its ends the
  faces themselves; `std.stations.Apex(a, tip, s:)` the same to a point (no `end` cap).
  Correspondence is the written walks: a connector is where a walk starts, unequal counts a point
  named on an edge; the first three corners must not stand in a line (`Across`).
  `std.stations.Similar` and `std.stations.Affine` are each one statement, the face carried whole
  ([0.118], below): `f := prof mapped(from -> a, to -> b, third -> c) in n`, the profile's corners
  and frame columns of each corner's `mapped`, held where the profile is (`Framed` and `Spans`, two
  `offset`s over hidden spans of the frame, are retired, [0.117]); `lofts/blade.sv` and
  `three_rails.sv` write the word itself.  `tests/correspondence.rs` is the gate: `two_faces.sv` at
  40/6 · 1856, a connector and a split triangle at their prismatoids, a pyramid to an oblique tip, a
  blade on two rails (1560; turning, 1650), a square on three rails at its area ratio's prismatoid,
  a face walked, a face of a cycle's copies, and the refusals.  `Ruled`'s
  wall between two edges is the sheet `spline(ea, eb)` ([0.379], curves.md), so an arc is lofted to a
  line, or to an arc of its angle, between parallel faces (`unlike_edges`, `lofts/square_to_arcs.sv`).
  `Ruled` chooses nothing by an edge's kind: the sheet does.
- **A station that states a rate is integrated from its home** (§6.9 [0.116], #339 D3,
  `solid/rated.rs`).  `rate(x over s) perpendicular y` (or `parallel`) is no constraint: the
  elaborator keeps it in `Sketch::rates` (`model::RateRow`: whose rate — an axis's direction or a
  point in space — the word, what it is held against — an axis, a line or a plane — and the held
  running number its formal is given), grafted with the entities it names, so a station's part
  carries it.  `initially { … }` rows are ordinary constraints flagged `Constraint::initially`
  (graft and JSON carry it): the drawing solves them with the drawn station, the **home**.  A leg
  whose part states a rate over its running number (`rated::states_rates`) is solved at the home as
  any (regular there, with its `initially` rows), then **marched** (`rated::Flow::march`): the part
  cloned, its `initially` rows made claims, its running number unfixed and made the column every
  number written over it leans on — each such dimension's text a tape over the held numbers
  (`tape::derivatives_along`, exact), its constraint made its free twin at `m·s + c` with `m` the
  derivative (`Levers::lean`), so the running number's column of the conditioned Jacobian is `g_s`;
  a number over it that is no dimension, or a second on one statement, is refused.  The rate rows
  are linear rows over the state (`Rated::rate_rows`: an axis's rate is its unit direction's,
  `(I − d̂d̂ᵀ)d′/|d|`; square to a direction one row, along it two, a plane the other way round).
  `[G; R]·z′ = [−g_s; 0]`, rows of unit length: solved square over the rows found independent at
  the first evaluation (LU), and where that fails by the minimum-norm least squares, whose rank
  short of the state's width is the **index check** — refused there, "is short of rates: k
  degrees of freedom along its running number" (at the home, before any march), and a stack that
  is inconsistent is refused too.  `ode::march` integrates from the home to each end at
  `ode::TOL`, `rated::COLUMNS` (4) columns; `Reading::settle` reads a station off the flow
  (`Flow::put`, `ode::Path::at`: one more step from the node before) where it would solve one, so
  the faceted stepping, its judging and the exact walls (L2's pieces, each checked against one
  more integration between its nodes) are unchanged; the flow is marched once and shared with the
  walls (`Family::flows`, one a leg).  No regularity is asked of an integrated station: its rank is
  the flow's.  **A station read off its flow meets its rows** (`Rated::meet`, #363 S2):
  minimum-norm Newton steps from the integrated state, the running number held, to `MET` in each
  row's units — what the rows determine is theirs, only the freedom the rates hold the flow's, so a
  law with a kink (`max(1 − s, 0.7)`) is not smeared by the integration across it.  A contact on a
  spline that runs onto another span compiles the flow's system again (`Rated::respan`, as a solve
  does).  **A rate over a chain** (#363 S4): each leg its own flow; a leg after the first has its
  home at its start, the state carried across the joint (`carry_over`), its `initially` rows made
  claims and its rows met from there with no regularity asked (`Reading::first`), and its walls
  read off its own flow.  A station with `initially` rows and no rate is refused.  **A frame that
  cannot turn is not integrated** (#367, `rated::rested`): where a family of one leg states every
  rate as `rate(u over s) perpendicular v` of axes held square to each other and to a direction
  that stands still (a line the station does not move, or one stated parallel to it), and what it
  states `initially` reads nothing else, `u`'s rate is nothing and the rows of the home hold
  everywhere; the station is solved with them as rows, no flow marched — `std.stations.On` over a
  straight guide solves at every station, as a station with no rate does (`tests/rates.rs`,
  `a_frame_that_cannot_turn_is_not_integrated`).  A
  station's part holds **no plane's normal of its own** (`part_of`): a normal is minted where read
  (`Sketch::plane_normal`), under no name of the station's, and moves with its plane.
  `std.stations.Minimal(n, up:, s:)` (#243 L9) is the word.  `tests/rates.rs` is the gate: the
  minimal frame along a helix of radius 10 and pitch 5 turning −28.558° a turn against
  `std.stations.OnHelix`'s (Frenet's) to 1e-9, read off the caps (and three quarters of a turn, and
  the home square to the axis); a tube on four turns at A·L to 1e-9 in either frame; along a planar
  spline the word and `std.stations.On` the same solid, corner for corner; the refusals.
- **A face carried whole** (#357, [0.118]): `sec := prof mapped(from -> a, to -> b) in n` parses
  to a `Block` (`Block::image`, a `FaceImage`) — a `cycle` over `prof`'s loop under a binder no
  source writes, set aside and resolved as every block over a walk is — which makes no copies:
  `flatten::image::image_face` builds the statements a person would write, walked in the
  definition's scope and spliced where it stood.  Each link's source is an alias `sec#src{k}`
  (the link's own scope, as a copy's `e` is); a corner of a face of corners is `sec.<name> :=
  point in n` held by `mapped`, and the image `face(sec.k0, …, -> close)`, whose minted runs name
  the walls `close0`, … as the source's; the end the walk comes to an edge by (`p1`, an arc's
  `start`, or the other where the edge is drawn against the walk: `image::backward`, by the points
  neighbours share by name) is `sec#q{k}`,
  a line `sec.<name> := line(sec#q{k}, sec#q{k+1})`, an arc about `sec#c{k}` (mapped from its
  centre) and a lone circle `sec.<name>` held by `CKind::MappedCircle` — each in `n`, each image
  point seeded `hint(at:)` its source, apart from the others (an arc's image at radius zero has
  no slope in its radius), and an arc's or a circle's radius left unseeded, read off its points.
  An arc's image is one row over its unknowns, as an arc held at both ends is.  So the walls
  keep the source's edge names (`body.ab`, `body.dome`).  `mirror: true` reverses the loop and
  each arc's ends, so the image winds as the source does; three pairs whose targets turn the
  other way reflect with the loop as it is, every reader taking a line loop either way.  A spline
  is carried by its control points under any map (#1717): `sec.<name>` over `sec#q{k}`, the inner
  ones `sec#k{k}.{i}`, each held where the source's (`#ctrl{i}`) goes, and `sec#q{k+1}`, its knots
  and weights the source's own, so the image at `t` is the image of the source at `t`; the mirror
  leaves it the way it ran, as a line.  Under three pairs an arc or a circle is E080 at the word
  naming it (an ellipse), as is a curve under any and a face with holes (`face_walk`).  Printed as written (`print::write_stmt`).
  `tests/mapped.rs` is the gate (a face of corners and of edges with their wall names, an arc's
  and a circle's radii, a spline's points, knots, weights and area under each kind of map, an edge
  drawn against the walk, the mirror's winding, the refusals, the printer), with
  `lofts/tapered.sv` and `lofts/twisted_duct.sv` (each section drawn once, at their closed forms)
  and `hub_motor`'s left cover, the right's profile mirrored in the mid-plane.
- **The loft series** (`rust/examples/lofts/`, its README the reading order): one document per
  capability of #243 L1–L8, each solid at the closed form its comments give, held there off the
  exact B-rep to 1e-9 by `tests/loft_examples.rs`; the app lists the folder as one project
  (`example-catalog.ts`, *Lofts and sweeps*).
- **A face closes itself** (§6.8, `program::build_face`; issue #49).  The brackets hold a *walk*,
  and an item may be a **point**, with `-> close` sealing the run back to the first item.  Where
  two neighbours do not meet, `build_face` mints the straight line between them, class
  `.closure` (hidden by the base sheet): `pist_f := face(crown, pL0, pL1, pL2, pL3, pL4, s0.p,
  -> close)`, `hole_f := face(x0.p, x1.p, x2.p, x3.p, -> close)`.  A minted run names a face
  of what is swept (`close0`, `close1`, … in mint order, skipping existing edge names).
  **The shorthand may not swallow a mistake**: an interior gap between two *edges* is still E080
  (`face(ab, cd, bc, da)` must not become a bowtie); **an edge takes its direction from a
  neighbour it actually meets**, so one between two gaps is refused (`bad := face(a, bc, d, ->
  close)`; name the corner: `bore_f := face(m0.p, b_br.p, bore_r, hx.p, -> close)`) — save one
  whose gaps either side lead to the one point (`walk_items`' `one_corner`, [0.219], #952), whose
  two readings are one loop walked either way: `face(rim, o, -> close)`, an arc and its centre, is
  the pie slice; and the wrap is minted only under `-> close`, so "the loop closes" stays
  something the source states (on a loop that already meets it mints nothing).
  `tests/solid_lang.rs` is the gate (`a_pie_slice_is_an_arc_and_its_centre`).
- **A half turn a face turns into is said, where it was written the default way** (W118, #952).
  An arc runs counter-clockwise from its `start:`, so a slot's end written with its ends swapped
  is the semicircle turned in — a notch where it was meant to bulge — and the drawing solves either
  way.  `solid::arcs_turned_in` reads, at the pose the sketch stands in, each arc of a face's outer
  loop the walk runs against the loop's winding (the loop's exact signed area: its chords and each
  arc's segment, `½r²(φ − sin φ)`), with how far it turns; `program::solids::arcs_turned_in` says
  W118 after the solve (`solid_diagnostics`) at each arc of a half turn or more so turned that the
  source wrote turning the default way — never one said `sense: cw` (`Sketch::arc_reversed`) or a
  chain's corner round, each of which says its turn, and never a lesser arc, the inside fillet and
  the quarter bore the library draws by the hundred.  The library said none, save `std.retaining`'s
  band, now `sense: cw`.  `tests/clockwise_arc.rs`' `a_half_turn_a_face_turns_into_is_said` is the
  gate: the swapped slot end said, the slot as meant, the notch said clockwise and a hand-drawn
  inside fillet not.
- **A union that adds its body nothing while a cut takes some of it is said at its statement**
  (W119, #961).  The body rule is sets, so `hub union part` written below `hole cut part` puts
  back nothing the bore takes: a hub in the bore, or a web drawn across it with its ends in the
  wall it was to join, leaves `part` as it would be without the statement, and the document
  builds.  With `b` = (S ∪ U) ∖ C ∩ K, the statement changes the body by `u` ∖ (S ∪ U′) ∖ C ∩ K;
  that alone does not tell a lost union from a redundant one — the issue's hub lies inside its
  ring's stock, a disc the bore is cut from, so `u` ∖ S is empty for it as for a pad drawn inside
  a plate and never cut — and what tells them apart is whether the cuts take any of it.  So
  `solid::unkept` says a union where **(A)** every point of it the body keeps (outside every cut,
  inside every common) is the stock's or another union's that adds material of its own, and
  **(B)** some point of it is in a cut or outside a common.  A union clear of every other term
  satisfies (A) where the body keeps none of it, said so — `` `hub` lies wholly in what `hole`
  cuts from `part`, so `part` keeps none of it `` — and one that keeps only what others give it
  is said as that — `` `part` keeps of `web` only what `ring` gives it already, and the rest of
  `web` lies in what `hole` cuts from `part`, so `part` is as it would be without `web` `` —
  each with the body rule after it, naming the union, the body, the holders and each cut or
  common that takes some.  **No two unions vouch for one another**: a union holds a point for
  (A) only where it adds material no other term holds (`Reader::adds`, read against the stock
  and every union, never against what is said of the others), so two hubs lost in one bore are
  each said, and two copies of one pad, drilled, keep what each other holds and neither is
  said.  Each answer is read off the arrangement of `u` with the terms whose boxes meet its own
  (`brep::boolean::arrangement`, `members`); cells have positive volume — a piece with no
  inside is none — so it is the set statement decided by the kernel's classification, not a
  volume difference under a tolerance.  A hub flush with the bore's wall keeps none of itself;
  one a micrometre wider keeps a skin a micrometre thick, a cell like any other, which is the
  ring's already: said too, as holding only the ring's.  The terms are the body's written ones
  (`exact::operands` over `cad::recipe_of_terms`: what reads its faces, a round, is no term
  written and never lowered for it).  `program::unkept` says it after the solve
  (`solid_diagnostics`) at the statement that wrote the union (`SourceMap::joined`, placed by
  `Placing`), a warning as W116 is (a statement that makes nothing): the document is legal and
  builds unchanged.  **Not said**: a union that adds any kept material of its own (a boss bored
  through, its rim proud of the plate; a web running on past the ring to a lug); one nothing
  takes (a pad inside the ring, uncut) — redundant, not lost; a cut that takes nothing, which the
  body rule does not defeat and whose reading would classify every cut of every body; a
  `common` leaving nothing, the empty body said by its export (#617).  A pad inside the ring
  that a drill crosses is said: the statement changes nothing, and the drill took some of it.
  **Cost**: nothing for a body whose written terms have no union, or no cut and no common; else
  its terms built once (a body among them its own remembered build), and for each union whose
  box meets a cut's (or each, where the body has a common) a witness sought — a vertex, an
  edge's middle or a point of a three by three grid on a face, strictly outside the stock, the
  unions and the cuts beside it and inside every common, has a ball of the union's own kept
  material about it — and only where none is found, the union arranged with the near cuts and
  commons, which answers (B) alone, then with the stock and the unions beside it where
  something is taken.  Measured against main (best of three): a plate of 100 through holes
  under 100 bosses bored through +0.04 s (each boss a witness at its rim), the bosses beside the
  holes +0.06 s, 100 pads inside the plate each beside a hole and uncut +0.8 s (no witness: an
  arrangement of each with its hole); `hypoid_drive` +0.4 s on 1.0 (its nested bodies built as
  terms, none arranged), `shaft_drive` +0.85 s on 13, `turbine_blade` +0.1 s (its rounded
  stock built), every other example that unions and cuts under 0.05 s.
  `solid_diagnostics` is `solventc`'s and a drawing's; the page says it from a worker, as it does
  W118 (app.md, "What is warned of the solved drawing").
  `tests/unkept_union.rs` is the gate (the issue's hub either order, the hub reaching into the
  wall either order, flush and a hair wider, proud of a through bore, two cuts together naming
  both and no other union, a common, a web into the wall, run on to a lug and ending in one, a
  pad inside the ring uncut, beyond it and drilled, a boss bored through, two lost hubs and two
  drilled copies, the remedy of a body bored first).

- **A part carries no views; a sheet asks for them** (§6.11, `hidden.rs`).  A `.svd`'s
  `view right(m.body)` and `section across(m.body) from front cut m.swing` are *outputs*: no
  `Int` draw flag, no `when draw_side == 1 { … }`, no second copy of the geometry and no `project` to keep in step.
  Three draughtsman's rules.  **A corner is drawn and a tessellation seam is not** — a `smooth`
  seam is drawn only where it is a *silhouette*.  **What the material covers is dashed, not
  dropped** — the eye's ray is classified against the term and the piece carries `.hidden`.
  **Coincident page lines are drawn once, visible winning** — an *interval* rule, not a segment
  one (a rim seen edge-on folds onto itself, splitting at different places): every stroke is laid
  on its line, the visible stretches unioned, the hidden what is left over.
  Everything comes back in **the plane's own coordinates** (`PageFrame` over `Basis::view_coords`),
  so a derived view sits where a hand-drawn one tied by `project` would — `tests/derived.rs`'s
  strongest gate.  **The core projects and the front end strokes**:
  `hidden::layout` resolves the ink through the sheet, `svg::render` and `paint.ts` stroke what
  they are handed, and neither owns 3D arithmetic or a rule about hidden lines.
  Derived views are the `.svd` paper's; the model workspace shows a solid as its mesh.
  **Every part of the V-twin is written this way** — `vtwin/components/cylinder.sv`, `piston.sv`,
  `disc.sv`, `flywheel.sv`, `throttle.sv` and the plate in `frame.sv`: one section and its solid.
  **Where a part's turned features are is where its section has to be**: a turn about a line in
  the section puts what it makes *on* that plane (the disc's and plate's sections are mid-planes).
  A **hex pocket about a radial line** (`parts.Grub`) is neither sweep nor turn, so it stays four
  hidden lines; a feature drawn as a *centreline* (the exhaust vents) is told its width, `wch`.
- **An assembly is seen as one picture** (#940, `Renderer::project_together`).  A `.svd` view
  of a scope holding objects (`view side(m) from right`, `view bent(m.bent_c)`) projects every
  object under it together: each part's edges drawn by its own rule, split wherever *any* part's
  edge crosses it in the picture, and a piece hidden where its own solid **or another part**
  stands between it and the eye (another part asked only where the point is within its page
  bounds, the point carried through the world into its coordinates); the overlay draws a line
  two parts share once, the nearer part's ink over the hidden one's, and each `Stroke` says its
  `part`, so the sheet styles it by that object's classes.  A solid projected alone is the same
  function over one renderer, so nothing a single view drew changes.  The parts stay objects:
  `--step-assembly` writes them as before.  `drawing.rs`'s
  `an_assembly_view_hides_one_part_behind_another` is the gate.
- **A section fills the face its cut leaves** (#315, `Renderer::hatching`).  Each part cut is
  hatched by its own style (`Style::hatch`, `hatch: ANGLE PITCH`), a line's stretches between its
  crossings of the cut face's edges kept where the middle of each goes through material — asked
  just before and just behind the plane (`EvaluatedSolid::contains`), never by counting crossings,
  which a line through a corner or along an edge in two pieces would get wrong — so a face lying
  flush in the plane is left plain.  The lines are the page's, not the part's, and a pitch past
  20,000 lines is refused.  Several targets (`section ga(m.a, m.b)`) are one
  `Renderer::project_together`, as a scope's parts are.  Gates (`drawing.rs`):
  `a_section_of_several_solids_hatches_each_cut_face`,
  `a_face_flush_with_the_cut_is_not_hatched`.

**A sheet's band is a solid of its own route** (#645, [developables.md](developables.md)).
`region::form` reads a band term first (`Form::Sheet`), before a meridian or general position, and
`Route::Sheet` is the band faceted from its panel's rulings (`solid::sheet::Band::primitive`,
`Caches::sheet`), so volume, area, faces, bounds, glTF and STL read it as any evaluated solid; the
recipe refuses it once (`cad.rs`: its exact ruled walls are not yet written to STEP), and the field
refuses it (`field/document.rs`). Its refusals are the panel's, in the core's words, said at the
solid once (`solid::refusal`); the messages carry no solid name, which `refusal`'s callers add.

**A body a file gives is its B-rep, untouched** (#993 stage 2). `SolidDef::Given(Arc<Given>, Stand)`
holds a B-rep `brep::step_read` read — millimetres and radians about the world's origin, whatever
the document's unit — and a digest of the file's text; and
its `Stand` (stage 5), the frame whose axes the file's are there (the world's where none) and the
turns of the `ring`s it is in, whose pose is `Sketch::stood`. Each place it stands is one of these
over the one `Arc<Given>`, so the file is read once. It is made of nothing in the drawing but that
frame, has no face of the drawing, and is held sound where it was
read (`validate_at` checks nothing more). `Given::new` names face `k` `#given` and `k`
(`Given::face_name`, `GIVEN_FACE`, read back by `vocab::given_face`): one segment, distinct, no statement's use and no name a written
path reaches; the file's own `ADVANCED_FACE` names are dropped, since equal names would make two
faces one in `from_brep` and drop the edges between them, and face `k` stays face `k`. The recipe
hands it through as `recipe::Node::Given` — the same faces in the same order, each on its own
surface, its tolerances as measured, moved rigidly to where it stands and where a recipe is written about another origin —
so `own_exact`, a body's build and `brep::export::exact` take one path, and `solid(bracket)`, a body
whose stock it is and nothing else, builds to it untouched too; the export's `check`,
`self_touching`, `pinches` and `step_check` hold it as they hold a built solid, and what they hold
it to the reader held it to already — a loop's turn by `Brep::turned` at its measured tolerances
(brep.md) — and they read a lune of two edges as a face's two sides, never a touch: a body the
reader found sound and nothing was done to is not refused for what it is. CADGenBench 246, 248
and 250, each holding a lune between tangent rounds, were refused as touching themselves, after
34 s to 443 s spent reading the body's faces as its rounds read them, which a body a file gives
untouched has none of and is no longer asked (`export::given_read`). **What the document writes
of it reads back**: `brep::export::step` reads its file by the kernel's own reader after
`step_check`, and refuses it in the reader's words where the reader refuses it, so no file is
given back that the document's next `use` of it would refuse (so #3DBenchy's export was refused,
`step_check` passing a file the reader would not read: the reader's defect, a row judged collapsed
at the wrong tolerance — brep.md, "The foot of an edge is where its face is" — and with it mended
the export reads back the same solid, `given_solids::a_body_read_on_its_sheets_rows_exports_and_reads_back`). Its `Debug`, and
`recipe::Given`'s, is its digest and its size, never its faces; its memo key (`solid/reads.rs`) is
tag 16, the digest in two 32-bit halves and the document's millimetres per unit — every other
solid's numbers are the document's own, but the file's are millimetres in any unit while a
display's vertices are the document's, so the same file read in millimetres and in inches is two
builds, never one mesh drawn in both (`given_bodies::a_given_bodys_key_reads_the_documents_unit`).
**It is never an object** (`model::objects`), however it is read — a body's stock, a set's
membership, a claim's, a tool — so the report, the workspace (`overview::shown_objects`), the cut
list (`stock::cut_list`), the outline and an assembly's export, which all read `objects`, list
what the document makes of it and never it beside them
(`given_bodies::a_given_body_is_never_an_object`). Everything that reads a solid through its B-rep reads it
(display mesh, measures, claims, sections, glTF); its facet term, what `mesh_unit` and a refused
build read, is its B-rep's mesh (`evaluated::brep_facets`, shared with `from_brep`), never an empty
term. Its material field is `BuiltField` where every face's surface has an exact foot, else refused
naming the surface (`field/document.rs`). **A given body is a set, and an edit is a
statement over it** (the owner's ruling on #993): its faces are chosen by geometry — a condition a
face meets — and never by the file's own number, name or order, so a file written again by another
program, its faces in another order, reads and edits the same.  `face_paths` lists its faces, as
any solid's, each by a key no path writes (`Given::face_name`, a `#` in it), so a block runs over
them and `round(r: 1mm) part` rounds every edge the file gave (through 0.290 it listed none, and
the word made nothing and said nothing); which of them a statement means is said by a
set of them: `p in a`, `a parallel l`, `a meets b` ([language.md](language.md), *A set
of faces*).
Gate: `faces_chosen::every_edge_of_a_given_body_is_rounded`,
`faces_chosen::the_face_through_a_point_is_chosen` (the same whichever way the file lists its
faces, and in inches).  **No reader is shown their keys**: `--where part`
gives no row of numbers to a given body's face (`report::positions_where`; their area is
in the body's) but says each **by what it is** (`report::given_faces`, `report/faces.rs`), which is
what a condition is written from: its surface and the numbers that place it — a plane's outward
normal and its point nearest the world's origin, an axis said one way round and that same point of
it, a cone's apex and the way it opens, a sphere's or a torus's centre — whether the material is
outside it, its area and that area's middle (`props::face_moments`), a point well inside it
(`query::face_points`) and what it meets, counted by surface.  None of it is the file's choice (a
placement's origin, an axis's sense) but the point, which is any one of the face; and they stand
in an order that is theirs: surface, size, place.  A body made of a given one says those of
the file's faces it still has.  `--json` has them as `givenFaces`
(`given_bodies::a_given_bodys_faces_are_each_said_by_what_they_are`,
`given_bodies::the_files_own_order_of_faces_is_never_seen`).  Its volume and area are its B-rep's, read there (`Sketch::given_untouched`):
it is evaluated — meshed at the report's fineness, CADGenBench 201's 435 faces some eight million
facets and half a minute — only where its box is asked, and a containment claim's witness says one as `` a face of `bracket` ``
(`vocab::face_said`, `between drill.hole and a face of `bracket``) — every namer says one so,
`vocab::face_quoted` where a path is quoted: a round's refusal (`BodyFaces::said`,
`given_bodies::a_round_says_a_given_bodys_faces_as_its_faces`) and the export's warning; the
claim's JSON keeps the face's key, for a host to pick it by
(`given_bodies::a_given_bodys_faces_are_said_as_its_faces`); the export's warning of faces
thinner than its tolerance says each as `` a face of `bracket` `` too, once however many it stands
beside, and where the body is the file's untouched it gives no advice to move a cut's end, for the
document made no cut: "The file `bracket` gives it so, and the document states nothing of it: it is
written as it is given" (`brep::export::said_slivers`;
`given_solids::a_sliver_a_files_body_holds_is_said_as_the_files`).
**A body whose stock is another solid, nothing on,
through or bound and no binding placing it, is one set with that stock** (`clear::one_set`, by `SolidDef::bare_stock`, the two
evaluations standing alike), so a containment between them, either way, holds exactly — its
interval nothing — where the facets of a curved face alone would leave it within the faceting's
uncertainty; a body anything is taken from is judged by its boundary as before, never the wrong way
(`given_bodies::a_body_and_its_untouched_stock_hold_each_other`). The OCCT route refuses `Node::Given`, naming
`--kernel rust` (`gcs-cli/src/cad/native.rs`). Gate (and `given_bodies::the_corpus_through_a_document`, a tool over `$STEP_CORPUS`: each file
through the three-line document, built, exported, checked, read again as a given body, built and
exported again, and the same solid): `tests/given_solids.rs` —
`its_export_reads_back_as_the_file_gave_it` (the export read back `step_roundtrip::same` as the
file's B-rep, bare and as a body's stock), `a_slot_is_cut_from_a_given_body`,
`a_given_body_is_meshed_edged_and_cut`, `a_model_in_inches_reads_the_millimetre_b_rep`.
