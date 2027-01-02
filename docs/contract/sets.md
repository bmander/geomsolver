# Sets and regions

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch
`flatten/sets.rs`, `flatten/set_rings.rs`, `set_trace.rs`, `program/set_uses.rs`, `solid/region.rs`, `solid/faces.rs`, a set in `std.sets`, or a drawn face read
as a set (`RegionShape::Section`, an `over` in a relation's parentheses). An issue number (#n)
or a spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a rule
came from.

**Spheres, cones and cylinders are library sets** (`rust/lib/std/sets.sv`, 2026-10-06; sets #101): a
centre or a line and one number (`std.sets.Sphere(c, r)`, `std.sets.Cylinder(about, r)`,
`std.sets.Cone(about, half)`, apex at the line's start; the line is `.about`, since `axis` is an
element's word a body cannot name bare), nothing drawn, no entity kind, kernel or `CKind` of their
own.  A point on one is `p in S`, a line touching one `l tangent S` (below); two touching at
a point with one tangent plane is `k1 tangent(at: m) k2` (below, #104; `std.TangentCones` is
retired, #265), a set grown by `d` is `{ q | q distance(<= d) S }` (F4, below; `std.sets.Offset`
retired, [0.205]) and `k
on_sphere(view: v) s` is a relation word (a component until #562, which held a circle it was given).
An unbound number is the instance's unknown (`pc.half`, an angle in degrees); `edit::unknown_seeds`
writes it back into the call's `hint(…)` (`InstVal::Hint` carries the span).  A lifted program
declares it under a name it can write (`lift::declarable`: `pc_half`, apart from every other
unknown's) and every dimension reading it says so (`flatten::substitute_with`).
`tests/spatial_surfaces.rs` and `tests/spatial_lang.rs` are the gates.

**A name in a set's body is read whether or not the set is used** (#1908, `flatten/set_names.rs`): the
body is applied at each use, so `t := { p | p in nob }` was silent with `nob` nothing until something
used it, and then said it and what followed of it.  Once every name is known (`resolve`), each set an
author wrote is read where it stands (`Walk::set_names`) — a component's once for each instance, its
formals bound, and one no document makes not at all — and a name that is nothing is E101 where it is
written, once.  What the body binds or declares itself is the use's to make and is not judged, nor
an index only a use works out, nor the library's own sets.  The spans said are kept
(`SetState::said`): a statement a use makes of one is quiet, and a region solid over it unmade
(`unmade_by_refusal`), as with any other name said to be nothing.  Reading a frame's datum there is
no use of it, and makes none.  Gate: `names::a_name_for_nothing_in_a_set_is_said_used_or_not`,
`names::a_set_nothing_uses_may_name_anything_there_is`.

**So are its numbers, its words, its calls and its directions** (#1917, `Walk::set_reads`), before any
use of it is expanded (`expand_sets`), since a use reads them with its own spans: a number for nothing
is E101 at the number, bare or past a group, a call or a list's item (`g.nosuch`); a relation word
nothing defines E102 at the word, and what a defined one does not take at the argument; a call of no
component, a number of one that is none, or an argument for no formal, E103; an `along:` that is none
E040 with what it takes.  Each is said in the words a statement of the document's is refused in, at
the author's own text, and once whatever uses the set.  A name of the document's a component's body
cannot see waits for a use.  An index (`rows[0].bore`) is not read.  The set is then **broken**
(`SetState::broken`): a statement using it, or a set over it, is left unexpanded and is quiet
(`Walk::uses_broken`), and a region solid of it unmade, so nothing says it is no region.  A set
reading a number that did not work out where it is defined is broken alike, with nothing said of it.
Gate: `names::what_a_set_reads_that_is_not_there_is_said_used_or_not`,
`imported_groups::a_renamed_groups_member_is_judged_in_a_set`.

**Sets make no ring** (#1932, `flatten/set_rings.rs`): `a := { q | q not in b }` beside `b := { q | q
not in a }` says nothing of any point, and a walk that follows a set to those it is made of would go
round for ever (`reach_across` did, out of stack).  So it is asked once, first thing of
`Walk::set_reads`, and no walk guards itself: each set's body is read for the sets it names, in
place, past a block, through a call or a defined word as what that reads of what it is given, and a
set that comes back to itself is **E041** in the words a number that does is, at a set of the
document's where the ring has one, naming the others: "`a` is defined in terms of itself, through
`b`".  Once a ring, used or not, and once for all the instances of a component.  Every set in a ring
or over one is broken, as above, so what uses it is quiet.  What is read past a set (`a.r`), a block
whose `when` does not hold, and a family's call of itself are no reading of the set.  A solid over a
set that reads the solid is the solid's ring (`solid::faces::reads_itself`).  A walk that follows one
set to another by name may rely on this after `set_reads`, and not before.  Gate: `set_rings`.

**A chain of sets with no ring builds** (#1951), however each is over the one before: another set, a
side of one, a union, a boundary, an instance's, a family's handed it.  Its uses are expanded in a loop,
a round for each set (two for an `or`), on no stack and in time about linear: the table of aliases is
kept from one round to the next (`alias_table_on`), a statement that uses no set is read once, and an
application deeper than `keys::ROOTED` is named under the outermost of its keys.  A chain of distinct
families, each calling the next, is read as far (#1971): each call is made in the loop, its body read for
rings in one too (`set_rings::Reading`), and what a set made in a use reads was read with the set used, so
it is not read again.  A relation holds no more of the sets it came through than name it
(`Worded::THROUGH`).  What bounds a chain is said as a limit, once, at the document's own line and never at
a library's (`Walk::documents_own`), and the solid it leaves unmade is not called no region
(`Walk::unplaced`):

- `MAX_SETS` (2048) rounds, E103 "the sets this reads are more than 2048 deep": work, which only a chain
  with an end reaches, a ring being said before and a family's call of itself ended below.
- `MAX_FLAT` statements, E103 at the set, **counted before any is expanded** (`set_rings::wide`): each
  set used twice by the next comes to twice as many at every one.  Said used or not, as a ring
  is, and of the fewest it can come to, so none is refused whose use would build.
- `MAX_DEPTH` (32) times a family or a word is met again within itself (`sets::Within`), E103 "this is
  defined over itself, and nothing ends it by then": it may have no end, so the count ends it, and one that
  ends sooner is read.  One that calls itself twice comes to more than `MAX_FLAT` and is refused as that.
- `MAX_DEPTH` words, or components, each applied in the last's body, E103: those are walked on the stack.
- `regions::MAX_WITHIN` (64) sets each left out of the next, or measured from, E040: a region is worked out
  through each on the stack, in about 3 KB each.  The work is as their number, the box of a set left out
  being read once for the set and for what leaves it out in turn (`solid/region/general.rs`, `Boxes`).

**No nesting a document may have runs out of a megabyte of stack** (#1971), the wasm module's.  What
recurses by nesting (`Walk::body` and what it calls that walks a body again) holds only what it needs while
the next level is walked: whatever else a level works out is worked out in a function of its own that is
never inlined (`body_opened`, `instance_opened`, `word_opened`), and what it hands back is boxed.  A new
step in one of those bodies goes in such a function too.

**Groups that name one another** (`values::nested_members`) are read with each name's members followed once
they are known, in time as the names there are, and are refused past `MAX_FLAT` of them, E103.

A walk that follows sets or statements from one to another does it in a loop or stops at `MAX_DEPTH`.
Gate: `set_chains`, on a stack of a megabyte, the wasm module's.

**What is there and is of the wrong kind is said there too** (#1934, `flatten/set_kinds.rs`): `<= ring`
with `ring` a circle, `<= 30deg` for a length, `along: std.front.nosuch`, `p parallel len`.  A name has one
reading, what it is (`Says::what`: drawn and of a kind, a path past a kind to a part it has none of, a
number, a group, an instance, a set, a solid, what has no direction turned round, or unknown), and each is held to **what the relation asks
for**, never to a check of its own: the relation is settled as a statement's is (`program::settle`) by
the kinds of its operands, and its arguments held to its `spec` — a slot's kind, a number's dimension —
and said by the functions that refuse a statement's (`program::wrong_kind`, `no_field`, `no_direction`,
`an_instance`, `in_no_set`, `values::undefined`).  So are a call's formals, a `when`'s comparison, a
`repeat`'s count, a number of the body's own and what a bound on measurements measures from.  A name
drawn in the body itself is read by its declaration there.  **What is unknown is held to nothing**: a
face, a solid, a set and whatever else is evaluated, which a region's point reads as no statement does
(`p distance(in: (0mm, 4mm), along: n) sec`), and what only a use makes.  A **defined word**'s operands
are held only to being no number, and its numbers to what its body reads them as (`p near(d: 30deg)
o`, #1970, `Walk::misgiven`), limits written in one refused as the set's own are.
Each set is read once, in the document's own resolve: the standard datums are resolved after it,
with none of what it declares.  Gate: `names::what_a_set_is_given_of_the_wrong_kind_is_said_used_or_not`,
`names::a_set_given_what_it_asks_for_says_nothing`.

**A family's call is held to what its body asks** (#1952, `Says::called`, `Says::asked`): a call
making a set of the document's gives each formal that takes what is drawn something drawn, and of
the kind its body asks for, as any call does (#1970, `Walk::unsuited`, language.md): "`ring` is a
circle, and `center` of `std.sets.Ball` is a point" is E040 at the argument, the library's family or
an author's own, and the set is broken, its body read with that formal naming nothing.  A kind the
body takes as well is taken, whatever the formal is declared: an axis for a `Cylinder`'s line, a
`Ball` about a line.  So it is of a call in a set's body.  Nothing of such a call's own is made
(`Walk::miscalled`), nor a solid swept over the set (`SetState::swept`), and a call given a
**number** refused at its argument is a set as broken: what the body makes of it says no
more.  Gate: `set_mistakes::a_family_is_given_what_its_body_asks_for`.

**A set's own number is given no limits** (#1898, #1952): each use of the set would state it anew
(`values::NO_LIMITS`), so `{ q | q distance(3mm +/- 0.1mm) o }` is E103 at the number, used or not.
One drawn as a circle states it once, as a dimension does, and may (`Says::drawn`).

**A set refused is refused once** (#1952).  What refuses a statement at a set's point says why where
it is written, and the point is noted (`Expansion::refused`, `Probes::refused`, whoever refused it:
the expansion of a use, a relation settled, a bound on measurements): a region solid of it, or a
distance from it, which has then nothing to read, adds nothing, nor does what reads that solid
(`solids::note`, for `solids::said_once`).  A family that calls itself without
end is its E103 alone, and not besides a set with no surface to measure from.  Of `p in x`, `p` a
point, what is wrong is `x`, and it is named.  A set given for a direction, `along: pts`, is no
direction, and that is all that is said of it.  Gate: `set_mistakes`.

**The notation of sets** (#783, [0.205]): the parser lowers it, token by token, to the forms the
rest of this file reads (`syntax/notation.rs`, run on every text `parse_at` reads, a module's
included): `p in S` as `p inside S`, `p not in S` as `p outside S`, `p in a.side` as `p inside a`
(a face's material side), `p in a` with `a` a face — a formal `a: face` of the definition the
statement stands in, or one drawn `a := face(…)` — as `p coincident a`, `boundary(S)` anywhere as
`S.surface` (`a.side`'s `a.surface`, `a.smooth`'s itself), `p in boundary(S)` as `p coincident
S.surface`, `p in A or p not in B` in a set's body as `p outside { p | p outside A; p inside B }`,
`some t [in (a, b)]: p in X at(under: m, seen_from: g) t` as `p inside(under: m, seen_from: g[,
over t in (a, b)]) X` (`over t` where `t` names a declared `param`, none for the whole roll;
`coincident` where `X` is a face, or a family's member read at a declared parameter, `some s: p in
F(…).f at s`), `some h: p in F at(along: n) h` as `p inside F` and `not some …` as `p outside F`,
a distance from `{ q | q not in S }` as one with `side: inside` from `S`, and `n := x at f`, `f`
declared `:= frame` or a `frame` formal, as `n := x in f`; `w not in A` in a set of faces is the condition
reader's own (`expr::parser`). A lowered token carries the span of the word it stands for, so
every diagnosis lands on the source — an instance named where a set or an entity is wanted, `p in
x`, is refused naming the solid it holds, `x.body` (#49, `relations::whole_instance`,
`body_words::an_instance_where_a_solid_is_wanted_names_the_solid_in_it`) — and the relation read
from a lowered word is marked
(`Written::lowered`, `Lowered::Set` or, from `.side`, `Lowered::Side`; the parser's `lowered_word`
matches the word's start, its span widened over its parentheses). A quantifier's `under:` and
`seen_from:` are references, and among a set's other statements only a face's patch is swept: a
body or a face's side there is **E040** naming the solid of its own that says it
(`program/relations.rs::swept_term`). **A quantifier's name is fresh**
([0.254]): `some t …` and `some q in C: …` bind a name nothing in scope has, or `some t` ranges
over a declared `param t`; any other is **E001** at the name (`notation::Names`, which reads the
scopes from the tokens: the file, a component's or a word's body with its formals, a set's braces,
a `repeat`'s block for what it binds; an `in P { … }` opens none, and in a definition's body
a quantifier may hide a constant of the file, as a formal may). The retired spellings are refused
there, once each, naming their replacements: `inside` and `outside` as a relation's word (but `claim
a inside b` between solids), `.surface`, `over` in `coincident`'s parentheses, `n := x in f`, and
in the condition reader `not w in A`. **What needs the operand's kind** is read once it is known.
In the flattener, before a round of set uses (`sets::notation`): a lowered `in` against a set whose
body bounds no number is `coincident` (no number is read as a bound unasked — the one-number rule
of **Regions** below stays for the internal `inside` a probe or a foot is applied with) — so a body
kept within a `std.sets.Sphere`, its surface alone, is **E040**, said once by the set's name as
written and the set that has an inside, `std.sets.Ball`, never by a kind's (#1935,
`regions::bounds_nothing`, and **A surface is no solid's set** below) — a lowered
`not in` against one is **E040**, a `distance` with no `side:` against a region is the ordinary
distance (`side: outside`, marked lowered) and against a set with no inside **E040**, and a
`coincident` written against a set, its first operand no hidden key, is **E040** naming `in`;
`expand_reach` refuses `side:` written on a distance from a set that is no recognised sheet. In
the elaborator (`program/relations.rs::constrain`): a lowered `in` against one face of a solid (a
`Shape::Face` with a path, no `.surface`, no `.smooth`) is `coincident`, on the face, and `not in`
it **E040**; a lowered `not in` against a plane is **E040** naming the plane's side as
an ordinate. An envelope's or a meshing's operand may be `boundary(S)` (`flatten::expand`'s
`set_operand`, the probe applied to `S.surface`). The printer prints the notation back
(`syntax::print::notation_text`, and `write_ref` a surface as `boundary(…)`), so a statement the
app writes parses to what it read; a sketch on a face writes `in boundary(F.side)`.
`tests/notation.rs` is the gate.

**One word for membership** (#1922, [0.413]): `p in X` for every `X` a point is in — a line, an axis, a
circle, an arc, a spline, a curve and a plane besides a set, a face and a solid — and `l in P`, a line
or an axis in a plane.  A name is one set after `in`, `every` and `some` alike: a line the infinite
line, an arc the arc alone, a circle the whole circle, and the piece between two points
`std.sets.Segment(a, b)`.  `coincident` is between two like things, two points or two lines or axes.
  - **Which a lowered `in` is** is read where the operand's kind is known: `Walk::memberships`
    (`flatten/sets.rs`), before a round of set uses, of a name declared or reached by a path
    (`EntKind::holds_points`; a `face` formal a curve is given to is a face, `Walk::face_formal`),
    and `relations::member_of` of the rest, once it is an entity.  From
    there the statement is the one contact it always was, its internal word `coincident`, and the
    kinds a point and its holder make are spelled `in` (`CKind::operator`), so a report, the lift and
    an edit (`edit/datums.rs`: `a in v0`) write it.
  - **An axis or a line turned round is in, and holds points, as it was** (`p in -std.x`, `-l in P`):
    the notation reads the sign with the reference (`notation::signed_end`), and what it names is
    drawn, whatever it is reached through.  `tests/opposites.rs` is the gate.
  - **An element named where it stands** is in, and holds points, by its name (`notation::link_end`):
    `(q := point) in k`, `q in (m := line(a, b))`.
  - **In a traced component an arc holds no point**: the block's rows are equations and the arc's ends
    a bound, so `n in w` is refused, naming the circle (`curves::Lowering::relation`).
  - **A face of a solid by its path** is one there, in a set's body: `q in block.near` is on the
    face, bounded by its edges, as `q in a` is of a formal `a: face`, and `q in block.near.side` on
    the side its material is on.  `q not in block.near` is E040 naming `.side`,
    and so is a solid whose own points are put on a face (`solids::build::region`)
    (`region_faces::a_reach_from_an_edge_is_a_capsule`).
  - **The parentheses go with the word**: `t ==`, `t in (a, b)`, `lag ==`, `about:`.  A reading at a
    roll (`X coincident(under: m, t == τ) x`) is between two points and stays.
  - **An arc's bound**: `p in w` with nothing in its parentheses states the contact and
    `ArcFraction` in `(0, 1)` (`relations::within_arc`).  `p in(about: ax) w` is on what the whole
    circle sweeps.  A claim of such a pair is one claim with one verdict (`diagnose/claims.rs`,
    `placed`).
  - **Refused, once each, naming what to write** (`Written::retired`, E040): `coincident` or `@`
    between a point and what it is in, or a line or axis and a plane, either way round.  The notation
    marks the source's own word `Lowered::Like`, so what the flattener writes for itself is never
    judged.  And `p in q`, `l1 in l2`, `P in p`, `p not in l` (no inside), and `every q in l`, `some q
    in l` of a line, naming the segment (`ranging::runs_on`).  `claim every q in l: q in F` of a
    face is one of them (`faces::curve_on_face`): asked of `std.sets.Segment(a, b)`, or a name for
    it, the line that set draws is what the face is read along (`Walk::pieces`,
    `Site::segment`) and called as the set is; `claim l in F` is of the piece drawn.
  - **A line keeps its ends** for what reads the piece drawn (a length, a chain, a face), so a point
    past them is said where its place is asked (`report::past_ends`, `--where p`).
`tests/point_in.rs` is the gate.

**A set is an envelope's operand** (#283, [0.90]): `flank := envelope(S, under: m, …)` over a set
is applied to a hidden point keyed `{flank}#probe` (`Walk::envelope_of`, beside `region_of`, both
through `set_operand`), `probe in S` stated with it; the planar pass skips it, and
`program::envelopes` reads what the body states at the probe as the surface (a cone, a cylinder) —
never a row (`analytic.md`).

**Crown regions (#209, 0.76):** a family's body is split by its point at the instance
(`flatten::sets::instance_part`, called where `comp.set` makes the set): declarations and written
relations reading nothing of the bound point, directly or through a declaration that does, are
walked once as the instance's body, the rest is the set — so `std.sets.ConeThrough(about, q, lean)`
owns `.apex`/`.spine` (the apex held by the angle between `about` and the generator through `q`,
`lean` or its supplement by which way it opens, and the spine from it to `q`'s foot on `about`, so
the cone is held at any size, #214; half `abs(lean)`), one per instance, and a region reading it
shares the `Cone` term's line.
`std.sets.HalfSpace(o, along, d)` (`std.Level` through 0.84, #270) is an ordinate along a line:
`RegionShape::Plane { along: EntRef }` takes a plane (its `n`), a line or an axis
(`RegionShape::normal`). A reach to `{ q | q outside S }`
measures from `S`, sides turned (`Walk::side_of_set`, in `expand_reach`), so
`std.rounds.Rounded(beyond, tip, r)` lowers. A region tool's faces are its meridian's steps
(`RevolvedSurface::meridian_loops`, `SweepContacts::read`'s `Region` arm); the cutter reads its
`revolve` recipe as any. A region's tip land is a bound between its land's ends drawn on the tip,
the flanks through them. `tests/crown_regions.rs` is the gate (a crown tooth region cutting a region
blank within 10 µm).

**The hypoid's crown is regions** (#214, 0.77): `hypoid.sv`'s cutter (the axis up through C
parallel to the crown's, the flank cones through the pitch points, the four levels), its
`Tooth` and its `Space` (beyond one cone grown, within the other, between two levels,
rounded by `std.rounds.Rounded`; the space's outer mate to the reach's cylinder, its inner one
turned a crown pitch), the relief's toppings the same over cones through kinks on the grown flanks
(`kink coincident tooth.inner.surface`). What it needed: `S.surface` as any set use's operand
(`set_use`, `surface_of`), a distance a number comes to nothing is the side or `coincident`
(`expand_reach`), an offset's grow added as numbers so an unknown keeps its dimension, a bound on
measurements reading one unknown (`linear`'s `Aff`, `TermNumber`) and named through its sets
(`Measured::through`), `face_source` finding a region cutter's face under the cutter's own name,
a seed's step in space (`place_of`), `RevolvedSurface::reversed`/`meridian_loops` for the checks.
`hypoid_layout.rs` reads each crown's corners off its meridian (the recorded sections' to 1e-9);
`envelope/paired.rs` reads a cutter's faces off its meridian in its walk (`cutter_faces`).

**Sets (§6.21, 0.49, #101):** `S := { p | BODY }` (`StmtKind::Set`, `syntax::SetLit`; the lexer
reads `{ NAME |` after `:=` as a body, not a group) and `component Name(F) := { p | … }`
(`Component::set`, an empty body: the instance *is* the set).  Making one makes nothing
(`flatten::sets::Site`, `Walk::set_made`).  Uses are expanded once every name is known
(`Walk::expand_sets`, a round for each set of a chain, below): `q in S` walks the body under the
use's own prefix (`{use scope prefix}#{stmt}.0.`, path + `Instance(stmt)`), the bound name an
alias of `q`; `l tangent S` declares the contact at the bound name (in space, seeded at `l`'s
middle until it is started on the set, below), states it `coincident l`, walks the body, then walks it again with `Scope::twin` set —
relations only, each with `Relation::along` (`syntax::Along { point, toward: AlongBy::Line,
key, made }`, `key` the use's derivative, `made` the prefix its geometry is under; refs resolved
in `rewrite`).  Every relation made carries
`Worded { sets: [(k, name)], span }`, so `describe` reads `l tangent shaft` (`WordUse::sets`).

**A set is drawn from a point on it (#106, [0.287]):** its parameterisation is found, never stated.
`Walk::expand_use` marks each relation the body makes of the use's point with `Relation::used`
(`syntax::Used`: the use's prefix, the set, the point), a use in its body carrying the outer one's (`apply`);
`program::set_uses::record` gathers them into `Sketch::set_uses` (`model::SetUse`: the rows by
constraint id, the turns, what the body made that the solve moves, or why the body is not those
alone), saved, archived and grafted, a use short of a row dropped (it would be of a larger set).
A claim, the use's own derivative, a `not in` and a solid's probe register nothing.
`set_trace::trace` reads one as a system of its own: the unknowns are the point's two or three
numbers and the made points' and circles', everything else held; the rows are the constraints' own
residuals and Jacobians, scaled to lengths.  The rules, each gated in `tests/set_traces.rs`:

- *Dimension*: the null space at the point — one way is a curve; more is a surface where the set goes
  on every way, else a crossing (`freed`); none is a place alone.  A surface is no curve, and is meshed (below).
- *Piece*: the one the point is on (`another_piece_is_said_and_not_drawn`); `elsewhere` projects a
  fixed grid of places on to the set and names the nearest found off it, claiming no more.
- *Start and way*: length from the point; the determinant of the rows in the order written over the
  tangent is positive (`oriented`), over what the body makes as well as the point.  No comparison chooses either, so neither jumps
  (`a_small_change_moves_the_parameter_little`).
- *Ends*: closed where the place abreast of the start is the start (`meets`); else a bound or a turn,
  bisected to its edge, or `Stop::Past` the drawing's reach.
- *Crossing*: a dip in the least singular value is searched to its bottom (`weakest`), so a step
  cannot pass over one; at nought it is `Why::Crossing` with the place, and no branch is taken.
- *Held*: every place kept has each residual within `HELD` of the drawing's size and is inside every
  bound: the march proposes, the predicate disposes.
- *An envelope's contact, a meshing's* (**[0.327]**): the source's place and the roll are unknowns with
  no ends (`place_of`), since `over` holds no contact (§6.15.3); `t in (a, b)` in the body is its
  bound, and ends the set (`an_envelopes_section_runs_past_its_roll_until_an_interval_ends_it`).  A
  cusp of the envelope is a crossing, refused with its place: the interval stops short of it
  (`an_envelopes_section_is_the_involute_and_stops_at_its_cusp`).  What carries it is in the
  contact's constants, so `key` holds those.

It is memoised (`Caches::set_traces`) against what it reads, and drawn as `overview::Part::Set`, of no
entity, and on the sheet (`overview::sets_drawn`), while its point is shown, and picked there by the
set's name (`workspace::pick_set`, [app.md](app.md)): `SetUse::set` is what a statement of the document
would call it, `boundary(u.k)` for an instance's (`flatten/sets.rs::expand_use`), or what the use wrote
where it has no name (`unnamed`); a drawing's sketch draws it as `.visible` in its plane, by the scope
its name is in, and a style naming the set is over it (`drawing/render.rs::sets`), one naming a set drawn
as no curve refused saying why (`tests/set_sheets.rs`); `report::set_texts` is a
line a set.  No shape is recognised.  Refused by name: a point with
twins, a place tied to a number of the drawing's, a body reading a traced surface or a point a motion
carries, and one that
draws in a plane of its own, an arc or a circle through points in space with it.

**A set that is a surface is meshed from a point on it (#106, [0.284]):** `set_trace::sheet`, over the
same system of unknowns and rows, for a point standing in space.  A lattice of cells is followed from
the point's own through the faces the set crosses, each cell cut as six tetrahedra; the point's piece
alone is reached.  A corner's side is the statement's own sign where the body is one statement of its
point, and otherwise is read off the set at the corner's foot on it, walked to along the set so that
what the body makes goes with it.  The rules, gated in `tests/set_traces.rs`:

- *Held*: every corner of the mesh is put on the set and is within `HELD` and every bound; the lattice
  proposes.
- *How far*: whole where a coarse pass finds it closed or ended by its bounds within `FAR`
  (`a_surface_that_closes_is_meshed_whole_and_shut`), else to `REACH` of the point; cells are sized by
  the surface where it is whole.  An edge is found on the set
  (`a_bound_ends_a_surface_where_it_says`).
- *Side*: normals point the way the first statement's measure grows, or as the determinant says at the
  point, and are carried from cell to cell.
- *Left out*: a triangle whose corners face too far apart, or one of them away from it; its place is
  kept (`Sheet::lost`) and said (`a_cones_apex_is_left_open_and_said`).

The size both are measured by is `set_trace::reach`: `Sketch::extent` reads a page, on which a drawing
going up from it has none.  It is memoised (`Caches::set_sheets`), drawn as `overview::Part::Surface`,
triangles with a normal at each corner, and is on no sheet: a view shows what it cuts, by a point in it.

**A line's contact starts on the set (#106, [0.279]):** `program::set_uses::start_contacts`, once
everything is stated and before the solve, reads `S` in the plane `l`'s two ends are drawn in
(`Local::read_in`: the contact stands in space, held to that plane), traces the piece nearest the
contact, and starts the contact and all the body makes at the place on it where the curve runs along
`l`, the nearest `l` (`set_trace::beside_line`).  No plane, a set that is no curve there, or no such
place: the middle of the line stands.  It moves starts and states nothing, so a `hint` on the line
chooses the tangent (`a_tangent_line_starts_where_the_set_runs_along_it`).

**What a body reads beside its point is followed with it (#106):** `Local`'s unknowns are, in order,
the point's numbers, what the body makes (`firm`, what says two places are one), the places on
curves its rows own (`aux_params`, in the parameter's own `scale`), and the tangent columns of its
derivatives (`placed` on).

- *A place on a spline or a curve family* runs between the curve's ends, which are bounds
  (`Limit::Place`), and round one that closes (`curve_closed`).  A spline's row is read on the span
  its place is in, columns and knots alike (`Row::spline`): the drawing's span is the start's alone
  (`a_place_on_a_curve_runs_to_the_curves_ends`).
- *A set measured from by a foot* (`reach_foot`) states derivatives along two directions at the foot.
  The drawing gauges them by a world axis (`Toward::Chart`), which is square to the set somewhere on a
  closed curve and would read there as a crossing; the trace holds the pair square and of unit length
  to what each place already has (`Spread`, `squared`), which no place is singular for.  The pair's
  hand is taken from the rows it differentiates, so the way round is not the gauge's
  (`a_set_offset_by_a_foot_is_traced_all_the_way_round`).  A copied drawing has no tangents (they are
  never saved): `home` solves for them first, everything placed held.  Where the foot comes to an
  apex there is no plane, and it is `Why::Crossing`.
- *A frame's point* is read along the frame's axes, held where it stands
  (`a_point_in_a_frame_is_read_along_its_axes`).
- *A row's constants are read where it is* (`Constraint::consts_follow`, `Local::placed_at`): a point
  on a line in space, and two lines parallel, are held across the line as it stands, and one the body
  makes turns with the point; across it as the drawing has it, a quarter turn on says nothing and
  would read as a crossing (`a_line_that_turns_with_the_point_holds_it_all_the_way_round`).
- *An arc or an axis the body makes* comes with the rows the model derives from it, which no
  statement of the body wrote (`SetUse::owns`, `Origin::Intrinsic`): the arc's ends on its circle, the
  axis's unit length and its place on it (`an_arc_the_body_draws_goes_with_the_point`,
  `an_axis_the_body_makes_turns_with_the_point`).  A point's hidden place in space is no row of the
  trace: it is where the point's own numbers put it.  A body whose only say is in a declaration, `k :=
  arc(p, f, a)`, states no relation of the point and registers no use.
- *Two points on one curve*: what the body makes is solved for from the nearest place followed, the
  point held still (`on`, `two_places_on_one_curve_draw_it_once`).

**An equality beside a bound is as written** ([0.287]): `q in S` keeps `{ p | p distance(30mm) o; p in
near }`'s equality, for a drawn point and a solid's probe alike (`expand_use`'s `as_written`,
`a_bound_beside_an_equality_ends_a_curve`) — and at a probe it is refused (**A surface is no solid's
set**, below).

**Differentiated at elaboration (#104):** `program::relations::constrain` registers one
`model::Dual` per key (`Sketch::add_dual`: the point, `Toward::Line(l)` or `Chart`, `owned` =
`SourceMap::ents_under(made)` but the point) and sets `Constraint::along` to its index, dropping a
row that reads nothing the use moves (`Constraint::differentiable`, entity-level, the one rule
`io::from_json` shares; refuses a kernel with no Taylor form).  The kernel is
`kernels::dual_kernel(inner)` (ids past the curve families, `kernel_id_in`; in `kernel_table`
when any row has one): columns `[x, ẋ, a, b]`, consts `[kid, row consts, mask]` (`Move`: 0 held,
1–3 the line's direction `b − a`, `TANGENT` its own tangent column), residual `J·ẋ` and Jacobian
— the Hessian along `ẋ` by polarisation of the ε² coefficient, then `J` routed by the mask — all
read from `taylor::residual`, exact.  The use's own geometry (its `own_params` and lifts) moves by
**tangent unknowns** `Sketch::mint_tangents` mints in `add` (`Dual::tangent`, `{name}.d`, seeded
0, never saved; `retire_tangents` on `remove`); its intrinsic rows (a lift) are stated as
derivatives too (`twin_intrinsics`, at `add_dual` and at each later intrinsic add) — never the
point's own.  **`S1 tangent(at: m) S2`** (`expand_pair`): each body applied under
`begin_nth` (`#{stmt}.{n}.`), walked `Pass::Made` (declarations only; `PredWalk::pass` is the walk's `Pass`) then
`Pass::Along` along `Chart(0)` and `Chart(1)` (keys `#{stmt}.t{k}.`, shared by both sets); a
chart's point tangent is `e_a + s·e_c`, two components held (`set_chart`), `c` the world axis
the rows' gradient at the seed runs most along (`Sketch::choose_charts`, after phase 3 and at
`from_json`).  Refused there: a body making geometry (`sets::makes_points`), no `at:`, a claim,
inside a derivative.  `along` and `duals` travel through `graft` (duals first, remapped; one
missing its point or line is dropped with its rows), JSON (`"duals"`, `"along": index`) and
`topology_key`; `cgraph` leaves it to the residual, the witness never jitters it, callouts skip
it, `to_program` drops it (a flat program cannot spell it).  Every static kernel but the drags
has a Taylor form (the spline contacts' exact to every order, `taylor::span_frame`:
the basis about `t₀` a cubic in the jet `τ`, over `Σ wB` by the quotient rule): the spatial `*_rows` are generic over
`kernels::Num` (`Dual<N>` for res/jac, `Jet` for the form, `Kernel::form`, `num_kernel!`), the
hand-written spatial kernels have generic twins held to them by `tests/taylor.rs`.  Refused: a
set named as an entity (E040 in `rewrite`), `coincident` between two sets, parentheses, a
non-point `coincident`, a non-line or claimed `tangent`.  **A plane's membership a body states of
what is drawn in the plane already** (or twinned there) states no row (`relations::drawn_on`,
beside a plane touch's point, [0.95]): the body is true of that point, where the same words said
directly are E061.  An instance of a family given no entity for an entity formal is E103 at the
call (`Walk::bind`, as a set or group formal left out), never silently nothing — but a point
formal drawn in a plane formal (`center: point in on`), which the instance owns
([language.md](language.md)), so a family's parameters are its formals, given or not.
`tests/sets.rs` is the gate.

**Regions (§6.21, §9.6, 0.61, #145 F1):** a set whose body bounds a number is a region
(`sets::BodyShape::region`, over `Written::states_bound`). `q inside S` / `q outside S` are set
uses (`may_use`): `expand_use` rewrites the body in place before the walk (`region_body`) — its
one number (a relation with an `OpArg::Dim`) gains `OpArg::Bound` `Le`/`Ge`, a region's own is
kept or turned round (`Written::turn_bound`), a body of only uses (a conjunction) is applied as
written by `inside` and refused by `outside` (a union) but for one side of another set, turned
round, as are an interval `outside`, several numbers and none (E040). **A side is a bound**
(#192): `Written::lower_side` says `p inside X` as `p coincident(<=) X`, `p outside X` as `(>=)`,
beside a side grown, `p distance(<= d, side: outside|inside) X` (`inside(d)`/`outside(d)` are
refused by the parser naming the distance and the set grown, #266: one spelling, `op_args`); every
set's body is held so (`sets::lowered`, at `Site::new`) and each use read so, and the
elaborator's readers (`relations::shape`, `side_of_plane`, `face_term`, `ends_term`) take either spelling
through `Written::side` (the bound on the signed distance from the surface, and its level). A tangency to a region is E040, once, in
`expand_set_uses`; the derivative pass drops whatever `states_bound`. `boundable` adds `PointLine3` and `PointAxisDistance` (a cylinder in space, about a line or an axis: `RegionShape::Cylinder { about }`, `axis::a_cylinder_stands_about_an_axis`) and `Angle3` (a cone), the latter
read straight off its cosine (`Constraint::reading`); an angle in a view is refused (signed: a
half-plane), but a set's body never reads one (below). `Constraint::reading_range` (`magnitude()` without a `side:`, or `Angle3`'s half
turn) keeps `Bound::aims` — the mirror, then two, four and eight times as far past the edge,
stopping where one clamps; an interval's middle alone — within what the reading can be; `across`
finds the measured point among the operands' own points too (a cone's angle is between two lines)
and nudges a point off a stationary reading (the cone's axis). `tests/set_regions.rs` is the gate.

**A set's body is read in space wherever its point is drawn** (§6.21, 0.65): `apply` marks every
relation a set's application makes `Relation::space` (`Application::of_set`, every set use in
`sets.rs`; no later stamp clears it, so a set inside a word's body keeps it), and `reading::in_space` reads it by `Reader::Set` — in space even with
every operand in one plane where the plane's kind says which way (`Angle`, directed, becomes
`Angle3`; a `side:`/`sense:` refused as across views), the plane's kind kept where it says the same
(drags and `cgraph` keep their edges) — or `Reader::Moved`, a derivative along a chart, always in
space (`Constraint::differentiable` refuses only a row with no kind there). So `std.sets.Cone(ax)`
about a line drawn in a view is both generators; a region term's cone apex is compared by
`Sketch::twinned`; `lift::in_plane_angle` writes such an `Angle3` as the plane's `angle` with the
pose's `sense:`, so a lifted program keeps the root.

**A bounded set** (#109, 0.285): a `ccw` in a body bounds where on the set its point is — an
arc, `{ p | p in c; ccw(b, a, p) }` — applied with the body to a point put in the set and to a
tangency's contact, held as any stated orientation is ([solver.md](solver.md)) and stated of no derivative.  It
makes the set no region (`BodyShape::region`), so an arc may be touched; beside a number it is a
condition of its own (`BodyShape::turns`), so `not in` the two is E040.  A side of another set beside
one number is two conditions as well, `{ q | q in one; q distance(<= 5mm) b }` (`region_body`): a solid
reads its outside as the complement and a drawn point's is E040, and neither turns the number alone.
`tests/bounded_sets.rs`, `offsets::outside_sides_and_bounds_is_where_any_one_fails`.
A contact's place bounded in a body, `p in(t in (0, 1)) k`, is one too, its bound the
contact's (relations.md).

**A region is a solid (§6.9, 0.62, #145 F2/F3):** `blank := solid(R)`, R a set, is `SolidDef::Region
{ probe, terms }`. The flattener (`Walk::region_of`) rewrites `solid(R)`'s `Sweep::Body` over a set
to `Sweep::Region { probe }`, declares the probe `{solid}#probe` (in space, held at a fixed
irrational place; `Expansion::probes` → elaboration's `regions::Probes`) and states `probe in
R`, marked as the notation is (`Written::lowered`); `constrain` takes every bound landing on a probe as a `RegionTerm` instead of a row
(`regions::probe_of`, `region_term`: by kind — `Distance(3)` a ball, `PointLine(Distance|3)` a cylinder,
`Angle3` from a line's start a cone, an `Ordinate` along a plane's `n` a half-space; numbers by
`term_number`: stated, or affine in one unknown read when evaluated; an angle unknown read only
as unsigned, a cone's half, is kept within a half turn by `expr::sync_free`), and `build_solid`
moves them into the solid and holds the probe. **A turn (`ccw`) of a probe is no term**: it
is **E040** where it is written (`gauges::apply_gauge`), never a root chosen of the probe, which
built the solid without it (#109, `a_turn_in_a_solids_set_is_refused_and_never_dropped`).
**A surface is no solid's set** (#1954): `solid(S)` and `solid({ q | q in S })` are one thing, and no
number of either is read as a bound the set does not state. So a set that states an equality — a
sphere, a cylinder's wall, a cone's, a plane, of `std.sets`, of a family of the document's or written in
place, beside a bound or not — is **E040** wherever a solid's point is put in it or out of it: alone, a
member by `in`, `not in` or `or`, a tool, through a component, and `boundary(S)`. It is said once a set
and probe, of the innermost set that states it, as it is written there, and with the set that has an
inside of the document's own arguments (`std.sets.Ball(c, r: 5mm)`, `S` of its own boundary): the
elaborator words it by the constraint's kind (`regions::surface_refused`) and the flattener tells it
what was written (`flatten/surfaces.rs`, `Expansion::surfaces`), the formals alone (`std.sets.Ball(c,
r)`) where the number is no one argument or the body makes what it measures from. An equality at the
point a complement is read at is refused too, and not held as an interval (`Walk::complement`). Where a
surface is meant it is one: `{ q | distance(q, s) <= 1mm }` is the shell
about a sphere `s`.
`a_surface_is_no_solids_set_however_it_is_written`, `the_set_a_surfaces_refusal_gives_is_the_solid`.
`solid::region::meridian` folds the terms' (r, z)
regions in a box by `brep::planar::boolean` (coaxial, bounded, nonempty, else refused where
evaluated; coaxial to the fold's own tolerance, 1e-7 of the region's size, a plane's tilt too —
two lines a solve holds on one axis hold to its acceptance, not to the bit, #283), memoised
against `solid::reads` (`Caches::meridian`); every evaluator reads it —
the recipe a `revolve`
(`recipe::region_profile`, `Profile::section`), the field `RevolvedRegion::of_meridian` (also
`read`, so patches trim by it), facets `region::face_polys` turned by `primitive::revolve`,
admission `Turns::Line`/`Ball` and `tool()` — its loops `Region::outer_first`, a ball's
`Region::half_disc`. A set used in a predicate's body is applied under the statement it was
written as there (`PredWalk::written`, kept when `apply` stamps the use's over it; `begin_nth`), so
two uses in one body stand apart.
`tests/region_solids.rs` and `tests/region_blank.rs` (the blank as a region against today's, both
designs, both members) are the gates.

**A region in general position** (#183): one whose terms share no axis (the meridian refuses it,
`region::readable`/`in_general`) is read point by point by `solid::field::RegionField`, a
`SpatialField` leaf (each term its surface's exact signed distance, the largest; a box's enclosure
the centre's value within its half-diagonal), its support the box of the planes every term lies
within (`polytope_box`, refused unbounded). Evaluated as sweeps are (`sweeps_among` over `region::route`: the field's
surface) unless the lowering table builds it ([rounds.md](rounds.md)) or **the common of its terms** does (#238,
`solid::bounded`: every term a ball, a cylinder, a cone narrower than square, a half-space or a
drawn face's prism, no offset — each a primitive bounded past the support, kept within in common, kept outside taken
away; the recipe's `"region"` node, `"pieces"` each with `"keep"`; gated by agreement with the
field, `Caches::bounded`); else no exact construction (`cad.rs` says so, naming the region).

**A face deleted, said as a set** (`p in B.near.side; p in B.rim.side; …`, the faces round a
deleted face run on along their own surfaces until they meet): where the lowering table builds
none of it, the common of its terms builds it too (`solid::bounded`, after the table and a body
grown in `region::route`).  A face's side at a number is the solid its surface bounds grown by it
(`faces::BodyFaces::level`, a `faces::Level`): a plane's half-space, a cylinder, a ball, a cone
(its apex where the radius is nothing) or a torus (its tube short of its axis), kept within where
the material is within the surface, taken away where it is outside (a hole's wall, a
countersink); several faces on one surface as that surface, on several whose creases are all
convex as each (`Reading::levels`, at the surfaces only).  A term outside a set — a union, `p in a
or p in b`, the set of each turned — takes away that set's own region built the same way
(`bounded::gather`, a `"region"` node as a piece), from a block holding the support where it keeps
within nothing; a region of nothing but such terms is that block less them.  Its support is the
field's, which a face kept within a ball, a torus, a cylinder, a cone or its convex planes closes
as the shapes' own do (`region::general`), else the box of the bodies it reads grown by its own
diagonal — so a region reaching past that is cut off there and the gate refuses it.
`tests/face_edits.rs` (brep-bench's `edit/` cases, to closed forms) is the gate.
**Its faces are its own, each called what the face it lies on is** ([0.343], `faces::term_face`: a
term's set's name, else the face's path from its body, else the set of faces it is), listed by
`face_paths` and built so (a half-space's plane by its piece's `face`, being its block's cap), so
`round(r: 1mm) raised` finds its edges; but a region that reads the faces of the body listed is a
round's or an edit's of that body and lists only what a set names.
`region_faces::a_region_over_a_bodys_faces_is_rounded_as_the_block_it_is`.
What a set's blocks bound is bounds of the set as its own statements' are (`BodyShape::blocks`,
[0.344]): `{ p | repeat a in kept { p in a.side } }` is a region with no other line, and outside it is
a union, as of any several (`face_edits::a_set_said_by_a_block_alone_is_its_bounds`).

**A drawn face's prism is a primitive of a region** (#1056): `some h: p in sec at(along: n) h` in a
set no entry of `solid::defined` recognises is the prism over `sec` (`bounded::Shape::Prism`), kept
within or taken away (`not some h: …`), running past the region's support either way so that only
the other terms end it: a face stopped by a plane at each end that leans to it, with no length
stated, is built exactly.  Its sides are named by the face's edges, as a prism's are
(`faces::face_paths`), an edge with no name by the set; its ends by their sets, `body.top` for `p
in top`.  A section grown in its plane by a number stays the field's.
`solids_as_sets::a_prism_ends_at_planes_that_lean_to_its_section` and
`solids_as_sets::a_face_is_a_primitive_of_a_region` are the gates.

**A sum of distances the meridian folds** (#238, `region::meridian::foci`): from one point, or two alike in
weight, on its axis (the line through them chooses it when nothing else does) — a ball, an
ellipsoid's half ellipse (two `Seg::Conic` quarters), the plane midway, or a hyperboloid's lobe
(`lobe`: hyperbolic conic arcs, `w = cosh`, a unit of `u` each); held to the field as rounds are
(`agrees`). A conic's `Seg::param` tells a hyperbola's other branch off its arc (both ends'
barycentric coordinates below nothing). `tests/region_general.rs` and `tests/region_exact.rs`
(closed forms to 1e-9) are the gates; `brep_census.rs::exact_census` (ignored) sorts every corpus
object by its route.

**A bound on measurements** (#183 F3): `distance(p, f1) + distance(p, f2) <= 10mm` in a set's
body is `StmtKind::Measured`, **parsed once** (#190, `parser/measured.rs`, where a statement calls
a measurement and compares outside every bracket, `compared_ahead`): each side a
`syntax::Measuring` tree whose `Measurement`s name what they measure by `Ref`s (`at:` a labelled
one), resolved by `rewrite` as every operand is and rewritten structurally by `measured_sets`;
whatever measures nothing is one `Number` text the walk writes the scope's numbers into, read by
`expr` (whose lexer reads no hidden key mid-name: `s#probe` is no name a source writes). A
region (`BodyShape`); `inside` keeps it, `outside` turns it, and a body of bounds only is all
of them under `inside`. Elaborated
by `regions::measured_term` into `RegionShape::Measured` (Σ cᵢ·distance from a point, line,
axis or plane; `linear`: affine only, one probe) on the probe, else E040; read by the field
(`region::general::measured`, divided by Σ|cᵢ|), never the meridian.

**A drawn face is a set operand** (#737 P1, [0.199]): at a region solid's point, `p inside sec`
/ `p outside sec`, `sec` a drawn `face(…)` (or one written in place as a family's argument), is
`RegionShape::Section { face }` (`model/region.rs`), elaborated by `program::regions::section_term`
through `relations::Shape::Section`: the region of the face's plane within its loops, read at the
point's foot on that plane, so off the plane the prism over it, unbounded along the normal; `p
distance(<= d, side: outside) sec` grows it in its plane (the term's `grow`).  `p distance(>= a,
along: n) sec` is the point's ordinate along the face's normal from the plane it lies in: written
along the face, and made the plane's ordinate by `program/solids/build.rs::face_planes` once the
faces are built.  The field reads a section by `solid::field::section` (the face's `PlanarField`
in its plane's basis), a `Signed` leaf in `solid/region/general.rs`; a distance from `{ q | q
inside sec }` or `{ q | q outside sec }` is `solid::conditions::SetDistance::Section`, the distance
in the plane from the point's foot to the region (what `std.solids.Drafted`'s lean reads).  A
section is not a solid's face (`FaceRef`, below): it is the region the face bounds, never a side of
material.  A drawn point against a face is E040 — a face is read only at a region solid's point.
`tests/solids_as_sets.rs` (`a_face_is_a_set_where_no_sweep_says_it`) is the gate.

**A draft's lean about a whole circle is two lines of a meridian** (#765, [0.201]): the lean
`a (distance(p, beyond) − distance(p, within)) + c · distance(p, P)` (`defined::lean`) over a face
that is one circle of radius `r` about `o` and no hole, its own plane `P`, reads `a (r − ρ) + c |h|`
— `ρ` off the line through `o` along `P`'s normal, `h` along it — so a region whose terms are such
a lean and half-spaces square to that line (`std.solids.Countersink`'s set, not a prism for want of
a second ordinate) is folded by the meridian (`meridian::leaning`, `Fold::lean_within`: all but a
diamond where it leans in, the outside of two cones where it leans out, each clipped convex,
`clipped`), its axis the circle's (`axis_of`), and every evaluator reads it as any meridian — the
recipe a `revolve` of its triangle, the field and the facets its region turned.  Its faces are named
as a prism's, on the terms themselves before any reader sees them (`defined::name_terms`, called
by `program/solids/build.rs::region` after `face_planes`, for any region no entry recognises): a
section's or a lean's term by its face's edge where the face is one edge and no hole, an ordinate
along that face's plane `near` bounding from above and `far` from below — so its paths
(`face_paths`, `repeat a in S`), the field and the exact solid agree.  A lean grown, about a circle not square to
the axis, or about any other face is no meridian's and stays the field's (`Route::Field`, its exact
export refused).  `tests/countersink.rs` is the gate.

**There is a roll at which** (#737 P4, [0.199]; written `some t in (a, b): p in X at(under: m) t`
since [0.205], and lowered to the forms below — `syntax/notation.rs`): `over t in (a, b)` (the
interval written in place) or `over s` (a declared `param`) in a relation's parentheses is
`syntax::OpArg::Over`,
parsed by `parser/relations.rs::op_args` for `coincident` and `inside` and settled by the
flattener like any dimension.  `p coincident(under: m, over t in (a, b)) sec` at a region solid's
point is what the face occupies under the motion at some roll of the interval:
`relations::shape` names it `Shape::Swept` and `face_or_ends` reads it with every other region
term — `relations::swept_term` makes it `RegionShape::Swept { motion, roll, face }`, `m` a frame or
a line it turns about (`motions::reading`, [0.200], frames.md).  **A face carried** (#846,
[0.208], `solid/carried.rs`): where `m` is a constant twist (`motion::Family::twist`: a turn, a
screw or a slide), the region whose one term that is is the face's profile where the motion stands
it at `a` carried to `b` — `region::route` gives it `Route::Carried` ahead of every other entry,
the recipe's `carried` node (`brep::build::carried`: a screw's `screwed`, a turn's `revolve`, a
slide's `ruled`), held to the region's field by the agreement gate before it stands
(`carried::built`, remembered in `Caches::carried`, as `bounded`'s is).  The field reads a screw's
or a slide's point by point (`carried::Reading`, from `region/general.rs`): a level crossing —
a slide's face crossed by its direction, a screw's square to its axis — is passed once by each
point's path, so one roll carries the point back to the face's plane; an axial one — a screw's face
in a plane holding its axis, on one side of it — once a turn into the face's half-plane, the least
over every roll a turn apart that carries it back there.  **An axial crossing's reading is a
number everywhere and one-Lipschitz** (`Reading::through_axis`), as every term of a region is and
a sweep's source must be (a sweep of the thread reads it within its travel over the roll:
generating.md, the worm wheel): each roll's term is the section's value at the point carried back —
held to the strip the section lies in, no nearer the axis than it comes and between the heights it
spans, read exactly off its loops' edges (`field::section_span`), since a convex loop's field reads
less than the distance past a corner — or the arc the roll turns past the interval; a length round
the axis at radius `ρ` moves the carried height `c / ρ` (`c` the screw's rise a radian), so no
further out than half the section's least radius the value is taken over the stretch
`√(1 + c²/ρ₀²)` there, and within it the reading is a floor, positive and below every term.  The
least is found exactly, the rolls read outward from the one a term's bound is least at until the
bound reaches the best.  Its sign is the definition's: negative where a roll of the interval
carries the point into the face (`screwed_sets::a_screwed_sections_reading_is_a_number_everywhere_and_one_lipschitz`:
a triangle pointing at the axis up a steep screw, pair by pair and point by point).  A screw's
level crossing is read as it was, by the one roll that carries the point back to the plane: its
value moves faster than the point far from the axis, so a sweep of such a body is not yet held to
its field.  A turn's is read about a line in the face's plane as before.  **A turn about a line off it**
([0.341], #49 item 8; `Crossing::Round`, `Reading::about_line`) carries each point back to the face's
plane twice a turn, at two places mirror images in the plane through the line square to the face's:
so a face on one side of that plane is met there once, and is read there — the point's height held
to those the face spans, its way out no less than half how near the face comes, the face's value over
the stretch of that place against the point; past the interval's ends the roll as an arc, no greater
than the face's least reading within that half, where the angle turns fast.  It is finite everywhere
and one-Lipschitz.  Refused, by `Carried::checked` and so by the
field and the route alike, with its reason: a screw's face leaning on its axis, an axial face that
reaches the axis or — carried more than a turn — spans as much as the screw rises a turn (the sweep
meets itself), a slide along the face's plane, a turn about a line square to it or
about one off it whose face touches or crosses the plane through the line square to its own (past it the sweep meets
itself; read off the edges exactly, `Edge::bounds_along`); a motion that is no
constant twist (several steps, a law) is refused by the field.  It names no running parameter, so a
component's body writes it as the document's does, where a face family cannot stand.  Its faces are
named off the definition alone (`carried::face_names`, read by `face_paths`): the section's sides
by their edges, then `start` and `end` (none for a turn through a whole one), as the kernel names
the build.  `tests/screwed_sets.rs` is the gate,
`tests/turned_sets.rs` that of a turn off the plane.  Where a solid's set has a body of one
statement saying a sweep, the flattener reads it as the sweep of the same points (`flatten/said.rs`,
off its parsed statements, in place or under a name; the parser reads none, #744): `solid({ p | p inside(under: m,
seen_from: g, over t in (a, b)) tool })` the motion sweep (`SolidDef::Swept`, a stated roll), `over
t` a declared parameter's, and no `over` at all the whole roll, `Sweep::Rolled`, naming no body
(#746) — bounded by every body the solid, or a copy of it placed at a roll (`tool at(under: m)
θ`), is cut from or kept in common with (`solid::uses`); cut from none it is E080 at its
declaration; `solid({ p | p coincident(over s) Station(…).f })` a face family and `solid({ p | p
coincident(over s) sec })` a face of the drawing over a declared parameter.  The developables'
`in(t in (0, 1))` (a contact's place on a curve, [developables.md](developables.md)) is
another clause, unchanged.  `tests/solids_as_sets.rs` is the gate.

**Of a drawn curve's points** ([0.350], #74): `every q in path: B` and `some q in path: B` as
statements of the drawing, outside a set's body, go the same way with `OpArg::Some::by` a
`Binds::Every` or `Binds::Some` (a set's binder is `Binds::Set`).  The notation marks the membership
`along`, the parser declares `q` under a key of its own (`q#q<n>`, `n` how many are bound before it, `syntax::bound_key`), so two
statements may bind one name, and the printer, the reports (`SourceMap::said`) and the lift write `q`.
`Expansion::ranging` lists the points, and `program/ranging.rs` reads the membership as which curve
is meant, stating no row, and makes the bound one along it (`Constraint::ranged`, [solver.md](solver.md)).
`tests/ranged_bounds.rs` is the gate.
Claimed ([0.387], #1669), `claim every q in path: B`, it is the same lowering with `Relation::claim`
set: `notation::every` sends it there where what follows the `:` is no membership of `q`'s (`q in b`
is containment, `inside`), and `notation::claimed` reads `claim` of the statement a word opens or
stands in, never of the one before it.  `tests/claims_along.rs` is the gate.
A `q` over a set that is a stretch of one curve between that curve's own ends (`std.sets.Segment`)
ranges over that curve, and the set is what is said ([0.413]): the line its body draws is reported by
the set as the author wrote it (`ranging::between_its_ends`), its bounds are `q`'s range and no rows, and it
is not noted as undrawn.  A set whose own bounds cut its curve elsewhere is **E040**.
**A block after it** ([0.411], #1924), `every q in path: { A; B }`, stated or claimed, is a quantifier
of each statement in it (`notation::each`): the head is written again before each, so each is
its own row, its own line of the report and its own statement to edit.  A set written in place there
is one set, hoisted for the first and read by the rest (`P::head_in_place`).  Containment takes
one too (`claim every q in a: { q in b; q in c }`).  Not so a set's faces, whose conditions `and`
joins; nor `some`, whose statements would have to be true of one same point, which no reading does;
nor a quantifier of two points.  Each is E001 with what to write.

**Some points of sets** ([0.212]; written `some q in A, r in B: p in X` in a set's body): the
points `p` that some point of each set puts in `X` — a projection, each bound point ranging over
its set as a sweep's roll ranges over its interval.  The notation lowers each binder's `in` as a
membership's (`inside`, or `coincident` with a face or a boundary) and the body as a statement
(`syntax::notation::points`); the parser (`P::points`) declares each binder a private construction
point of the body with its membership of its set beside it, both held in the text of the relation
they bind (`Chained::InPlace`), which carries them (`OpArg::Some`) so the printer writes the
quantifier back; the quantifier runs on past a line break after a binder's `,` or its `:`, as a list
in parentheses does (the notation drops the breaks).  The flattener registers each binder, in every round before any statement is
read (`sets::register_binders`: a binder's membership stands before the relation binding it), as
a probe with its quantifier and the set's point its relation reads (`Expansion::binders`; where
sets nest, another quantifier's binder) — a named instance of a component binding any keeps its
body whole as the set (`instance_part`), since the binders and their memberships, which read
nothing of the set's point, are each use's — and applies the binders' memberships and the
relation **held** (`binding`), as a set measured from is (#192); a `some` whose set's point is no
probe — a drawn point's, outside a solid's set — is E040.  At a binder a point on a line with no
number is a term at nothing (`PointOnLine3`, a segment's own), since the set a binder ranges over
may be no solid's.  The elaborator routes each constraint reading a binder (`regions::bound_by`):
one reading a binder alone is that binder's term, as any probe's; one reading a quantifier's set's
point and nothing else but what it binds is the quantifier's, never a row (so a join nested in
another's set is read as its own); any other is E040.  Once every relation is stated (`settle_bound`) each
quantifier's constraints are read by their kinds, never a word's name: a point on the line through
two points, its ordinate along it from the first at least nothing and from the second at most
nothing — the segment between them — each a binder or a point of the drawing, is **the join** of
what they range over (`RegionShape::Join`, its operands `Target::Set` for a binder, filled and
held as a set measured from is, `fill_sets`); a distance from one binder at most a number is the
distance from its set (`RegionShape::Measured`), the set grown; anything else is E040 saying so,
once: the solid it was refused in is not refused again for want of a term (`Probes::refused`).
A join is read where each operand is the hull of finitely many points (`solid::joined`: a point of
the drawing, a set of one point, a segment — on a line, its ordinate along it bounded at both ends
— a drawn polygon of lines with no hole whose corners turn one way, a solid every face of which is
a plane and every edge convex (its corners), or another join), the hull of
them all by the kernel's quickhull (`brep::build::hull`): its field the most any of the hull's
planes stands below the point — the signed distance within, a lower bound without, one-Lipschitz
— each plane a support plane of the region; anything else is refused by name, for the hull of its
corners would be another set.  The `Bounded` route builds a join exactly as that hull, kept within
or taken away at nothing (the recipe's `hull` node, its faces named by the term's set), gated by
the field as every route is; grown or shrunk by a number it is the field's.
Within a union said with `or` (the outside of a set of outsides), a join's set — several
statements, so outside it is a complement — is bounded, turned round, by its own terms
(`RegionTerm::turned`, a term's complement as terms taken together).  `tests/joins.rs` is the gate: a tetrahedron the join of two opposite edges (its volume, area and
field, and grown by 1 to brep-bench's offset/tetrahedron-grown), brep-bench's square-to-octagon
transition a join of joins to its closed forms, a pyramid the join of its apex and a drawn face,
a capsule a ball about some point of a segment, the join as a component making an octahedron, a
frustum and an oblique prism, a house the join of a box and a point (an L refused), a box rounded
by a ball about some point of it, two joins united and said with `or`, the bench's grown tetrahedron
as a ball about some point of the join, the case library's documents of it (`rust/examples/
joins.sv`, `tetrahedron_grown.sv`, `house.sv`, `pyramid.sv`) to their closed forms, the pyramid
re-dimensioned, and each refusal.  The experiment the syntax
waited for — the cases before and after, what a join's field costs against its half-spaces', and
what is left (a relation read by searching every bound point; joins of curved sets, by support
functions) — is [some-points-of-sets.md](../some-points-of-sets.md).

**Faces as sets** (#183 F1, F9): in a set's body a solid and the fields past it are a face
reference (`model::FaceRef { solid, path, surface }`: `pad.plate.near`, `pad.boss` every face
`boss` gave `pad`, `block`, `.surface` its whole surface).

**A set whose members are faces** ([0.316], #993), `{ a | a in part.faces; … }`, is
[language.md](language.md)'s, *A set of faces*: here it is a face reference with several paths
(`model::Named::Set`).

**Face references as resolved operands** (#188, [0.70]): a face's name is a
`solid::faces::FacePath` (route through the operands, `document::operand_primitives`, the walk
`exact::build` names faces by, placed copies included — `Exact::named` keeps each face's two
halves — then the face's own name); `FacePath::matches` (segments from the first, never a
suffix; [0.157] a step written without an index naming a copy's, `drill` for `drill[1]`
and `drill[0][1]`, never `drill[1]` for `drill[1][0]`, `same_step`) is the one rule, read by `BodyFaces::faces` and the flattener's `face_links`, and
`face_paths` enumerates the same walk with `SolidE::caps`, the one cap table. **A face on the boundary of
two operands answers to both names** (#1930, `BodyFaces::names`, the kernel's `FaceOrigin::others`): the one it
is said by is the first written member's (`BodyFaces::paths`), and a reference by any reads it, so
`body.plate.faces` is the part of the body's boundary on `plate`'s in whatever order the members stand. It
holds of a flat face and a curved one, of any number of members flush together, of a member taken away
(`not in`), whose boundary is its complement's, and over a part of a face, which is then a face of its own;
faces of two joined members turned to one another are no face of the body. Gate: `tests/flush_members.rs`. **An operand's step
is its path as the body's scope writes it** ([0.203], #760; `document::step_through`, over two
written names `step_between`, the one reading — `operand_primitives`, `past_step`, the layers'
labels, the recipe's per-body `steps` the kernel names faces by (a node has no step of its own),
and the flattener's carrier of a face set, `flatten::faces`): the operand's `SolidE::written`
name (its `public_path`, each block copy on the way an index on the declaration it holds,
`#7.1.joint.pad` → `joint[1].pad`, a copy in a copy an index of each, `drill[0][1]`, [0.322])
past the body's scope, whole, so `hub.body` and `spine.body` unioned into `part` are
`part.hub.body` and `part.spine.body`; from its first hidden segment on (a use's `#17`, `rim#17`)
it is `route_step`'s, labels and leaf (`rim.taken`), and an operand outside the scope is
`route_step` of its name. The members
`ends`, `surface`, `body` are `syntax::Member`, written as `Seg::Member` by the flattener only
past a set or a solid where no declared name swallows the field (`rewrite`'s `fix` over
`Known::solids`; `sets::measured_sets` for `S.ends` and `S.reach`; in a measurement's text the segment
`Member::key`, `#surface`); the elaborator never matches the word. `Resolver::operand` resolves
an operand once into `resolve::Operand` (`Ent`, `Face`, `Ends`, `Reach`, `Body`; `entity` for the
entity-only readers, `operand_named` for text), so `follow` never meets a solid's fields, and
`relations::shape` (`Shape::Face`/`Ends`/`PlaneSide`/`Other`) is the one classifier `constrain`
and the claims about solids ask. **A copy the document wrote is a step with its index**
([0.157]): `SolidE::copy`, set where the program builds a solid the document wrote in a block's
body itself (`copy_written`: a `DeclName::Copy` whose statement's last path step is the copy; a
word's solids are `DeclName::Key`, and an instance's in a copy end on the instance), makes its step `drill[1]` (`SolidE::step`, read by `operand_primitives`, `past_step`
and the recipe's `step`), and a face's edges are named from the scope it is declared in
(`boundary_name`), so an edge of its own copy is `hole`, not `hole[1]`. Where `p[k]` picks no
copy of a declaration, `Lookup::face_of_copy` reads the index into its segment (`flange.drill[1]`)
and keeps the reading only where it reaches a solid (`Walk::solid_names`), so a word's argument
and a block over faces read it as written. `tests/face_names.rs` is the gate.

**One meaning, two representations** ([0.68]): a face path is the face, bounded by its edges,
and `.surface` the surface it lies on, whoever reads it. A region's point reads either here,
off the solid after the solve; a drawn point or plane reads `.surface` as #162 F5's carrier rows
(below), made under a hidden key only its statement is pointed at, so neither ever captures the
other (`tests/region_faces.rs::a_sketch_on_a_face_leaves_a_regions_reading_of_it`,
`tests/rounds_examples.rs::a_sketch_on_a_rounded_face_leaves_the_round`).
`regions::face_term` makes `p inside/outside[(d)] F` a `RegionShape::FaceSide` (signed
distance from the surface, positive away from the material), `p distance(… d) F` and `p coincident
F` a `Measured` over `Target::Face`; `distance(p, F)` in a sum the same; `angle(a, b, at: p)` (the
one labelled measurement, `syntax::Measurement::at`) a `RegionShape::Angle`, the material's angle at
the nearest point of the edges `a` and `b` share, read as a **gate** (`region::GATE`: ±1e30 by
whether it holds; convexity per edge at its middle by `solid_place`). Claims skip a point against a
solid. Read by `solid::faces::BodyFaces` off `brep::recipe::build(cad::recipe(…))` (millimetres,
unshifted; face names matched by `faces`), **the stratum**: a body read by regions that are its
own terms (`readers_of`) is read with them taken out of every body (`without`, a cloned sketch).
A region reading faces may have no support (`RegionField` with `None`): a cut needs none.
`reads` pushes a read solid. `tests/region_faces.rs` is the gate.

**How far an edge's faces reach** (`q in S.reach`, #1931; `RegionShape::Reach`, `conditions::Rims`): short of
each convex edge at which one of the edge's two faces, or a face going on from it tangent, ends with nothing
beyond, across the run — not the edge itself, a seam, or where the run ends (`BodyFaces::end_faces`, which cuts
a round off there). A face's surface goes on past such a rim and no material does. It is read with the surface
it bounds: `wall := { q | q in boundary(a.smooth); q in crease.reach }`, and `c distance(>= r) wall`
(`faces::measured_reach`) is the surface's own condition, unchanged, where `c` stands over the face, and past a
rim the distance from the rim: the same ball at the rim itself, where the two meet with one gradient. A rim
cut off by a face the run ends on is read on past it, as the run is carried on, by the kernel's own reading of
the edge that holds its rolled ball (`brep::fillet::rim_foot`), so the field and the exact build hold the ball by
one rule — a rim of that connected piece of the face alone (`RimPiece`): a slot through a gusset leaves two, and
the tall one's top read on over the other held a ball there that the kernel's does not
(`edge_held::a_rim_holds_no_ball_along_the_piece_of_a_wall_it_does_not_bound`). Where the distance is nothing the
set is on the surface, and past a rim on the rim, and never what is behind them
(`edge_held::a_wall_as_far_as_it_reaches_is_its_surface_and_not_what_is_behind_it`). A distance reads the rims within twice the ball's touch of the edge alone, so a wall tall enough is
what it was, bit for bit. `p in S.reach` of a solid's own point is that bound by itself.
`edge_held` is the gate.

**Where the edge runs out with the ball still held by a rim, the ball goes on over the face beyond the rim**
(#1969; [rounds.md](rounds.md) has the rule). Which ends those are the kernel says (`BodyFaces::runs_out`, of the
rolled ball itself), and four readings of `Fill`'s words follow from it, at that end alone: a ball that has gone
over the rim is measured off the face beyond (`Rims::off`), and may stand behind the wall's own surface (`gone_over`);
the face beyond ends the edge no more (`end_runs`, `Rims::of`), nor does the plane square to it there; and the
faces' meeting on from the vertex counts as the edge's own (`Rest::out`), so `distance(p, crease) <= distance(p,
meeting)` does not cut the round off square there. `rib_foot` and `sphere_rounds` are the gate.

**The distance from a set** (#183 F2) and **where an edge ends** (F7): a set a measurement names,
or `p inside S.ends`, gets a hidden point of its own (`sets::measured_sets`: key
`{prefix}#{stmt}.m{k}`, a probe, `inner in S` applied under a prefix of its own so two
sets of one statement bind apart); the measurement then names that point, elaborated as
`Target::Set { probe, terms }` (`regions::ends_term`: `RegionShape::Ends`), the terms filled
and the point held when the solid is built (`regions::fill_sets`). Read by
`solid::conditions::SetDistance`: points on two faces' patches are the boundary's shared edges, on
three its vertices, on one its patch; any other conjunction (a face's side, `|side|` bounds, `on
F.surface`, a distance from a point) is the nearest point by sequential projection onto the
conditions linearised (each step a ≤3-active QP, exact). Within faces and at least their one
surface's radius off it (`q inside F` with `q distance(>= d) F.surface`, a round's ball centres
where the ball is as wide as a cylinder: `rounds/dome.sv`) is what the surface's offset closes
onto (`Surface::offset`'s `Offset`), held as conditions with a gradient everywhere on it
(`conditions::closed_onto`): two planes through an axis, three through a centre, a plane and a
cylinder about a torus's middle circle — the side's own turns over on the axis, and the steps
toward it would never settle (the axis alone is exercised: no closed loop rounds with its
centres on a sphere's centre or a torus's middle circle). **Within or outside faces whose side is
convex toward the point, and at least a distance off them** (#962, `BodyFaces::bulging`): one
face a plane, or a cylinder, a sphere or a cone with that side inside it — read by its whole
surface's side, that convex solid's (a round pocket from its air, a round boss from its
material); or a smooth chain — `F.smooth` gone on across a seam — every face of which is so and
every edge between them a seam or a crease convex from that side, and each face's patch within
every other's convex solid — one sheet (#994: a block's side flush with a deck's whose corner arc
runs tangent into it is no sheet, the arc carried down through the block by its tangent planes
where the block's side stands flat) — each face its own condition,
its side carried on past its patch by its tangent planes at its seams
(`BodyFaces::carried_side_grad`, the signed distance from the convex solid the patch and those
planes bound), so the side is their common part and a point at least `d` inside it is at least `d`
inside each — a pocket's walls seen from its air, a boss's from its material. **And every face of
the chain within each other's side carried on** (#996's fifth item), read over each edge of the
chain's faces once, against each face of the chain but those it bounds: a plane's side in closed
form over a line or a circle (as `BodyFaces::goes_across` reads it), any other face's carried side
at nine points of the edge, past by more than the body's own `past` (ten times its tolerance):
convex at every seam and crease between its faces, a chain may still turn the other way along a
face's own outline — a top in two flush pieces, the flange's rim rounded and the block's side
meeting the flange's at a reflex corner of the top — where one face's carried side cuts off
another's patch and no convex solid is theirs: it bulges no way, and is read through the nearest
face (`rim_rounds::a_run_beside_a_chain_turning_back_along_its_outline_is_built`). This is the one
sheet above, one reading of it (#994's and #996's, `BodyFaces::bulging`). **Past any edge but a
seam a face's side is its own surface's** (#994): `F.smooth` is `F`'s side carried on across seams
only, so past a crease or where another face cuts the face across, its whole surface's side goes on
— an arm's rounded end half inside a hub, its cylinder carried past the hub's face by the plane
tangent there, read the centres of a ball as wide as the end off its axis, the round a few tenths
short of the ball beside the face (`tests/standing_ends.rs`). `BodyFaces::carried_past` carries the
tangent plane past a seam only, a seam as near as the nearest edge (a patch's corner where a seam
and a crease meet) still the one carried past. **The patch is the surface's, in every piece the
face lies in** (#952, `BodyFaces::patch_rim`): a lug's side in two pieces either side of its own
seam ends where neither goes on into the other, so where a plate's side runs on tangent into the
nearer piece, that seam is what both are carried past beside the plate. Each carried past its own
edges, the farther was carried past the corner at its far end, by the cylinder itself, and the
plate's own points stood outside the lug: a ball along the plate's rim was refused as 1.17 past it
(`rim_rounds::a_rim_running_on_into_a_lug_in_two_pieces_is_its_section_along_the_side`).
Its pieces apart are one patch as well, where the face's smooth chain reaches them through its other
faces: a boss across a frame's filled inside edge leaves the fill in two, the floor going on into
both. Read off the farther alone, past its crease with the boss, the fill's cylinder went on over the
floor, and a ball smaller than the fill was refused as standing too near it
(`round_onto_round::a_ball_smaller_than_the_fill_rolls_on_over_it`).
**Two faces lie on one surface where their surfaces are one and their outward normals one** (#994,
`BodyFaces::same_surface`: the kernel's `fillet::one_surface`, `ssi::same` at the boundary's tolerance, read once a body, `surface_of`) —
one rule for the field's pieces of a surface (`BodyFaces::pieces`), a face going
on along a piece of a run's own (`carries_on`), the plane's pieces below, the surfaces a reading
lies on (`Reading::surfaces`), a face the ball stands on (`piece::held`) and the sides the kernel
rolls a ball on (`fillet`'s `meeting`); five readings of it (normals to `1e-9`, a sample of five
points an edge, `Surf::same`, `reversed` alike) are gone.  **Pieces of one surface are its convex
solid** (#994, `BodyFaces::bulging`): a face left in pieces by an operand crossing it (an arm's
bottom either side of a hub) has no seam between its pieces, but is one surface's side — a plane's
half-space, a cylinder's, a cone's or a sphere's solid where its face bulges that way (a torus's
whole side is none) — read as no convex side, a projection onto it and a cylinder's offset as thin
as a ball standing still alternated and failed, and the field read no centre there.  **Faces of the
chain on one plane are one condition** (#994, `BodyFaces::one_per_plane`): a plane's side carried on
past its patch is its own, whichever of its faces says it (a curved surface's pieces
say one side too, carried on past them all, but are few and left each to say it), so a plate's top and the
caps the fills of its pockets' uprights leave on it, a chain of one face and four for each pocket,
is one condition, not one a
piece — each projection's active rows are chosen among every three (`project`), so a chain
growing with the body made each reading of a round on that top cost the cube of the body's
pockets (a plate of nine pockets rounded all over, the pockets' own edges first, built in a
twentieth of the time, its volume the same to every digit); the rounds' gates are unchanged
(`tests/tight_corners.rs`, `round_lowering`, `round_onto_round`). A torus's patch is so in a chain
where it lies on the outer half of its tube with that side inside the tube, both its curvatures'
centres there (a pocket's floor filled round its plan corners, seen from the air;
`BodyFaces::outer_half`), never alone (its whole surface's side winds round the axis): a ball
standing on a run's axis beside those stretches was read through the nearest face and the gate
refused it (`round_onto_round::a_boss_across_a_trays_filled_wall_is_its_closed_form`).
Read through the nearest face alone, a corner of the offset (an arc's offset closed onto its axis, a
pocket's corner rounded to its own radius, or past it) is where the nearest face turns, and the
steps never settled there. **A smooth chain turning both ways is read through its nearest face and
face by face besides** (#994, `conditions::faces_apart`, `BodyFaces::carried_past`): a pocket's
walls with a reflex corner (an L, six walls, a chevron) seen from its air, a block's outline with a
tab, its every upright rounded, seen from its material — sides, convex rounds and the reflex
corners' fills in one chain bulging neither way, so no face's side carried past its patch is the
chain's (a block's side carried on past a tab's fill runs through the tab). Besides the nearest
face's side, each face of the chain is a condition: its side where the point's foot lies on its
patch (the patch's distance); past a seam into a face bulging toward the point
(`BodyFaces::bulges`) where that face is nearer than the distance, the plane tangent to that next
face at the seam (`BodyFaces::tangent_side`) — the chain read as a convex one about the corner. The
next face's plane, not this one's: they are one where the seam is tangent, but at a seam tangent
only to the drawing's numbers (a turn of 1e-7 rad, `rim_seams`) this one's plane, carried 13 mm
along the next face, read a ball's centre on that face's offset 1.35e-6 under the distance once
the face's own distance rounded a hair under it, past `nearest`'s bar: no centre, material read
where the construction has none ("leaves out what the field reads beside its edge"); nothing
past a seam into any other face (a reflex corner's arc or fill, whose
tangent plane runs on through the pocket or the tab beyond it), which is nearer and says it; nothing
past an edge reflex from the side the ball is on where the chain's own reading is of another face,
its patch farther (`BodyFaces::nearest_face`: a lug standing proud of the plate whose side runs on
tangent into it, past the edge it stands on the plate's top in, #952; a clevis's blend bowed in is
still its chain's own reading there, and said), and the patch's own distance where that face is no
farther: the material goes on past that edge, so the lug's cylinder run on down through the plate bounds none of it, and read as a
condition it left no centre near the plate's far end, or none under the lug's rim a ball stands
exactly its radius below (`rim_rounds::a_rim_beside_a_lug_standing_proud_is_the_balls_section_outside_the_lug`,
`rim_rounds::a_ball_in_a_corner_its_radius_under_a_lugs_rim_is_built`); past
any other edge — a crease, a face cutting it across — its own surface's side (`carried_past`
carries a tangent plane past a seam only, below) only where the patch is nearer than the distance,
and nothing where not. A face whose box in space (`BodyFaces::patch_gap`), and every face it goes on
into across a seam, is farther than twice the distance from the point says nothing without reading
its patch (#994): where the set's point is, a face holding it back is within the distance, so the
set is the same, and a chain grown with a body (a plate's top and its pockets' caps) is read only
near the point. Each is under the distance only where the point is that near a patch of the chain,
and every patch is of the chain's surface, so each says only what the distance from that surface
says — however the nearest face is read, past the chain's rim too (`BodyFaces::nearest_face`, its
nearest patch found among those whose box in space comes as near, `nearest_patch`, so a chain that
grows with a body's pockets is measured where the point is, #994; a path's faces, caps taken in,
read once a body, `BodyFaces::faces`) — and the points kept are the same; a chain that is no one
sheet (`bulging`, a block's side flush with a deck's) is read this way as well; what the conditions
add is every wall meeting at a corner of the offset in each step, where the closing axis (a floor or
a rim rounded to a convex corner's own radius) is met as a corner of conditions, as in a convex
chain. A condition holding with no gradient is no row of the step's program (`nearest`), so a step
chooses among the faces near the point, not the whole chain. **Not yet one rule** (#994, the
second review's altitude 9): how far is "near" is `faces_apart`'s `SEEN`, twice the distance on the
face's box, a reach and no bound the set states. The set needs only the faces within the distance,
and every reading past the box test says nothing past it but one: a face whose foot lies on its
patch says its own distance, a holding row, however far. Read as nothing past the distance there
too, and the box test at the distance (one rule, the set's), four `tests/round_onto_round.rs`
cases are refused by the gate ("`filled[0]` … leaves out what the field reads beside its edge",
the boss across a filled edge or a tray's filled wall): the step lands past a face whose row it no
longer sees. The box test at the distance alone, the foot's row kept, passes `round_onto_round`
(the rest of the suite not run), but is no rule either — which faces keep a row then depends on
their boxes' shapes. What a step needs is the faces within the distance of where it can land, a
reach the projection would have to bound from its own step; until then the reach stays `SEEN`.
Read about the nearest face alone —
that face and its bulging neighbours, slots changing with the face — a 56° corner as tight as the
ball was still refused by the gate (`tests/tight_corners.rs`, six walls): which walls a step sees
there hangs on which face the step stands nearest. A chain that bulges one way is read whole, as
above. `tests/tight_corners.rs`, `tests/rim_over_rounds.rs` and `tests/rim_seams.rs` are the gate.
**The steps stop at the first point keeping every condition where every condition is convex**
(`Cond::convex`: a plane's side, a face's carried side held toward its solid): each step's
linearisation then holds the whole set, so a point of it is the nearest; their own fixed point is
not steady where a surface curves tightly about a point far off — a ball's centres a hair short of
closing onto a corner's axis, seen from the corner, moved along it by the distance over the radius
times any error in where the last step stood. A QP's active rows are chosen among every inequality,
not the first ten (`project`). `tests/tight_corners.rs` is the gate. **Where the steps do not
settle, the nearest point stood on that keeps every condition** (#994, `conditions::nearest`): a
condition holding with no gradient is no row of a step, so a step from a point keeping it can land
back where it fails, and the two alternate — a ball's centres beside a blend ended by a side an eye
stands out past, the eye's patch beyond the blend's end holding a centre back only near it. The set
was then read as empty, its distance past every number, so `Run` read every point there as one no
ball covers. A point stood on that keeps every condition is of the set, and its distance no less
than the nearest's; and where the conditions read where a step landed have no point in common (a
chain read through another face a hair inside the body), the step is taken back half way, a few
times, first. **Where the steps swing they are taken in part along the set alone** (#1771): the way
back onto it, to the linearised conditions' point nearest where the step stands, is taken whole.
Taken in part too, each step at the slowest left seven eighths of how far the last stood off the set,
and the search ended a hair past its bar and answered with a centre stood on at its start, 0.03
farther than the nearest: a ball of 4.25 rolled in a bend of 5, its centres round an arc of 0.75,
its round refused though built right. The part taken is what the last two steps say lands (one of
which `p` was taken and that left `-q` of itself lands at `p / (1 + q)`), never less than half the
last part, and never more again: grown back over a flat stretch of the set, the steps swung for good
at the join where it curves (a ball of 0.95 of the bend's radius). Steps taken in part run on while
they shorten, and are ended where forty have not halved the shortest (`STALLED`): run to their
limit, those that settle nowhere made a refused round's body six times as long to mesh. Asked only
whether a centre is near enough, a search that swings settles before it answers, its first point on
the set being only near the nearest (`the_field_reads_the_nearest_centre_between_two_rounds`).
`pressed_sheet::a_gusset_as_round_at_its_foot_as_it_claims_is_built` is the gate.
**Where every condition is convex and the steps have not settled in four, each step's
inequalities are kept as cuts beside the next's** (`conditions::nearest`, the latest 24): a convex
condition's linearisation anywhere holds all of its points, so the cuts bound the set from outside,
and the steps stop swinging across an edge where a surface curved tighter than the point is far
meets a plane — a point 4 from the ellipse where a cylinder of radius 3 meets a slanted plane, each
step onto the cylinder's tangent plane at the last turning it farther round, read as no point at
all.  Convex are a ball's, a cylinder's and a cone's (of at most a quarter turn) conditions held
within, a half-space's however held, and a face's side held within where it bulges out of the
material (`BodyFaces::bulges`).  **A cone's side past its apex is the distance from the apex**
(`BodyFaces::past_apex`, a property of the cone's surface, signed as the face is: where the
generator through the point's foot runs on past the axis): there the surface's own sheet is nearest
at its apex, and its implicit side the other sheet's distance.  A face reaching its apex holds it
as a degenerate edge, which its patch's distance and the body's signed distance read as a pole
(`Located::nearest`), so neither needs a word of its own for it.  Gates:
`grown::a_cone_grown_about_its_tip_is_built_exactly`,
`grown::a_cylinder_cut_aslant_grown_past_its_curvature_is_built_exactly` (brep-bench's
offset/cone-grown and offset/slant-cut-cylinder-grown-by-four). **Where some condition is not
convex, steps that swing back across the point they would settle on are taken in part**
(`conditions::nearest`'s `pace`): from the fourth on, a step turning back on the last and longer
than half of it halves what is taken of each after, to an eighth at the least. The steps' fixed
point is the same. Between two rounds of 1 a ball of 0.6 has its centres on offsets of radius 0.4;
from a point farther from them than that, each step onto their tangent planes swung as far past the
centre as the last, and the point kept was up to 0.38 mm farther than the nearest, so the ball
read as leaving out what it covers (the 3DBenchy's well, refused at its transom's corners, whose
chain a reflex corner keeps from bulging one way). Gate:
`round_onto_round::the_field_reads_the_nearest_centre_between_two_rounds`. **A step stands on the
rows it was solved on** (`conditions::project`, #880): of two that are one plane but for their last
digits — a rounded corner's tangent plane where it runs into its side, one face read twice — the
solve is nearly singular, and may give a point far off that breaks no row and lies on neither; it is
no answer, and the choice without one of them is read instead. Taken, the steps jumped 9 mm off as
they settled, and a slab's rim field read 0.9 mm apart at points a millionth apart. Gate:
`round_lowering::a_round_reads_on_across_where_a_corner_meets_its_side`. **A set stated as another's terms and more, measured less that one** (`d(p, E) − d(p,
M)`, `E` within `M`: `std.rounds`' `rolled` within `centres`, [rounds.md](rounds.md); #994,
`region::general`'s `measured`) is read as written, `d(p, E)` the distance to the nearer `p` of
two points of `E` found: its point nearest `p` sought from `M`'s point nearest `p`
(`SetDistance::distance_from`, `conditions::nearest`'s `start`), and its point nearest that point of
`M` — each a point of `E`, so `d(p, E)` at most, the second found where steps toward a far `p` do
not settle (`E` a point, the centre of a ball a round pocket's floor closes onto: sought from `p`
alone, half `tests/tight_corners.rs`'s probes read `E` as empty). So nothing where `M`'s point is
of `E` (a ball rolled along the edge), and nothing to say where `M`'s is found nowhere.
Sought from `p` itself, `E` a set of no inside — the centres of a ball touching both faces, two
points where a boss crosses a filled edge — its steps did not settle under a chain read through its
faces' own surfaces past their creases (a fill's round cut across by the boss), and half the gate's
probes of the boss's fill went wrong (`tests/round_onto_round.rs`); from `M`'s point they start on
the set `E` lies in. (Read instead as the distance from `M`'s point to `E`, an upper bound of the
difference by the triangle inequality, the field read a smaller set than the definition states.)
The lowering reads the term by the section it builds (`recognise::rolled_by`: within a rolled
ball's section the nearest centre is that ball's, the difference nothing). **A face standing between the point and
the chain's nearest patch is gone round only where it bounds the chain nearer the point than any
face not of the chain does** (#994, `BodyFaces::nearest_face`): past a band's floor's rim at its
bowed side, the side bounds the clevis's eye 36 mm off at its far end, its own end and top nearer,
so the floor's plane is read there, not the eye's cylinder, whose side, 36 off where the field is a
hair past nothing, kept the gate's probe of the run's tangent line from being withdrawn ("disagrees
with the field", `tests/resting_touches.rs`); a band's side on its plate bounds only faces of the
chain, and reads as before (`tests/tapered_bands.rs`); and the face gone round to has the point's
foot on it on the point's own side of the face between (#243): of a point a hair under a blade's
platform the airfoil's far wall, leaning, has the foot above the platform, and is no way round it
(`turbine_blade::the_airfoils_foot_is_a_balls_rolled_round_it`). **Where the foot lies on
none of the faces gone round to, one it runs off past its rim to a third face is read, its surface
run on** (#1907): a floor bowed out past an eye's end bounds that end, and a ball's centre off the end
stands past the floor's bow. The eye's cylinder was read there and held the centre within, so no
centre was found anywhere and the field had a pad on the end, 5 by 4 and as thick as the ball, that no
ball leaves (`resting_touches::an_eyes_end_beside_a_floor_bowed_out_past_it_carries_no_pad`). It is
run on no farther past its rim than the nearest face is past its own: a gunwale's long side bounds
every face of the outline round it, and a point at the quarter was read by the outline at the bow, 24
past its rim, so the gunwale was refused by where the probes fell, and with them by the order of the
document's statements (`benchy::the_gunwales_rim_is_read_by_the_outline_beside_it`). A foot
off a face into a hole the chain itself cuts in it, or past the face gone round, reads as before. `d(p, E) <= d(p, M)` with `E` on the patches
of the faces `M` is on the surfaces of is read as `d(p, E) − d(p, rest)` (`Rest`: `M`'s
nearest point when off `E`, where `E`'s run ends, and, where `M` comes nearer `p` going on past an
end, the nearest it comes, walked to along `M` from that end, `conditions::past`), the same points
with a negative inside. **The rest is walked to from the ends, not only sought from `p`** (#699):
`M` may come near `p` twice, on `E` and past its end, and one search finds one of the two; from
beside the centre `M` bends about its steps creep, and it finds none. Both were read as an end the
nearest of the rest, and a point nearer the rest than `E` as nearer `E`: a fill's piece, by the
field, went on past its end into the next one's. Gate:
`round_onto_round::a_point_nearer_the_meeting_past_the_creases_end_is_not_the_creases`. **Where `M`
leaves the cut past an end and comes back within it, that stretch is the rest's too** (#1731,
`conditions::stretches`): `M` is followed once from each end of `E`'s run, up to another end or four
times the body's size, and the points of each stretch kept, its nearest refined from the nearest of
them (`Stretch`). Only a search from `p` found it before: near the axis of a post under a tilted lid,
two points of the lid's rim are as near as each other, the search found the stretch from one point
and not from the next, and the round read there jumped by a quarter, leaving blades a hundredth
thick no mesh closed on. Gate: `refused_look::a_meeting_that_comes_back_within_its_cut_is_read_there`;
in the slow tier `refused_look::a_meeting_that_comes_back_within_its_cut_leaves_a_body_that_meshes`.
`ends` is `max σ·side` over the faces at each end of the run (σ the side it runs on), a face
carrying the run on none: one going on tangent from one of the run's faces across a seam
(`BodyFaces::tangent_at`) that meets another of them, or a face one goes on into across a seam (a
fill's cap flush with a side), there in an edge of the run's own turn, along which the round goes
on, or that is a piece of the surface of the run's own face there (a floor two cuts leave in two
pieces) (`BodyFaces::carries_on`, #994) — a face going on tangent that meets them there only in an
edge of the other turn carries nothing on, and the run ends on it (one meeting them there in no
edge at all carries it on, as any face going on tangent does: a block's end flush under a flange's
side, tangent to its corner arc at the vertex alone, #996's `flush_ends`) (a deck's corner
arc running tangent into its side, flush with the block's, the block's side meeting its top in a
convex edge: the foot's fill kept within the block, not hung past its wall); nor one whose
surface the run itself goes across (`BodyFaces::goes_across`: no side of it holds the run), nor one
whose surface holds the run's edge there (a face along the run, its patch past the end, #996), nor
one back to back with one of the run's faces there (#996), nor a plane of the run's own body turning back over it at a reflex corner of less than a right angle,
meeting a face of the run in an edge there (one met at the vertex alone makes no corner, #996) —
the run ends there square; another body's wall so is its end (`BodyFaces::another_body`, #994) —
and with them where an edge a run-out at that end runs along ends, a face or the plane
square to it (`BodyFaces::end_faces`, `faces::EndBy`, #952, [rounds.md](rounds.md)); a closed run
ends nowhere. A run going on across a seam ends where its smooth chain ends, on each face there
whose solid it is kept out of or that is another body's (`BodyFaces::chain_ends`, #994). Where `S`'s
edges are in several runs (`BodyFaces::runs`; a crease a slot cuts across, #881, [0.209]), a point
is held to the ends of the run nearest it (`EndRuns`: the run of the edge `nearest_edge` names), the
run `lowering`'s piece beside it is built along: within every run's ends at once is within none
where the runs either side of a slot end on its two sides, and within any run's (their union) is too
much where a run ending on one post's side goes on past the next post. **A face a rolled run goes
across again farther on bounds it about its own end alone** (`BodyFaces::about_end`, #1871): a boss's
foot going round from one side of a rib to the other ends on two faces facing each other, within both
of which is none of it. A point is held to such a face where its nearest point of the run lies from
that end half way to where the run first goes across it, as the kernel cuts the run
(`rust/cad-kernel/contract/rounds.md`); before, the round was built as nothing and nothing was said.
Gate: `round_lowering::a_foot_crossed_by_a_rib_stops_at_the_ribs_sides`. In a set measured from, `q
inside S.ends` is one condition per such face (the `k`th the nearest run's `k`th face, nothing where
it ends on fewer), and `Rest` keeps an end of `E` only where `M` carries on past it within them:
std's `meeting` is cut so, and a run is carried past its edge's end and cut off by the face it ends
on (#195). `edge` and `seam` are element keywords: a set may not be called so.

**Distance from a set, offsets (§6.21, 0.64, #145 F4):** `p distance(d, side: outside|inside) S`
(`distance` is a set use, `may_use`), its bound `p distance(<= d, side: outside) S` and
the set grown, `{ q | q distance(<= d) S }` (where one is passed or used), are one bound on the
signed distance from `S`'s surface (`Reach`: cmp toward the outside, whether
the offset grows it, `reach_of` over `Written::lower_side`'s form; only a `distance` with `side:
outside|inside` is a set use, `sets::reaches`), applied by `sets::expand_reach` in three representations: a body whose
one relation is a `distance` gets its number moved (`(r) + #grow`, the grow settled in the use's
scope and given to the application, `Application::give`); otherwise, at a region solid's probe
(`SetState::probes` through the alias table), the bound carries it (`OpArg::Bound::grow`, `Written::grow`,
read by `constrain` into `RegionTerm::grow`, a `TermNumber`; a grow off a probe is E040) and
`solid/region.rs::fold` builds the exact offset (`within(t, v, g)` is `{sd ≤ g}`; `narrow`: a cone
shrunk is its apex moved `-g / sin`, grown is the shifted generator plus an arc about the apex, one
loop; wider than square the opposite cone shrunk); otherwise a drawn point's **foot**, declared at
the body's point under the application (`hidden_point`, as a tangency's contact; `hint(at: p)`),
the body walked `Itself` then along
`Chart(0)`/`Chart(1)` (keys `{prefix}t{k}.`), with `p distance(#reach) foot` (its derivative is the
sphere about `p`'s), `p outside S` (the side) and `foot inside S` (so the seed crossing puts the
foot across the surface from `p`) appended to the body under synthetic ids (`FOOT_STATEMENTS`
down, so `PredWalk::written` keeps their uses apart). `region_body` counts no bounded side of
another set among a body's numbers (a distance from one is the set grown's). `tests/offsets.rs` is
the gate.

**A set offset more than once (#1920)** is one offset, by the sum, only where that is the same set, and
`solid::region::offsets::moves` is the one place that says where (`S` grown by `a` is `S ⊕ aB`, and
shrunk by `a` all but what is outside it grown by `a`):

* offsets **the same way** always add: a point within `a + b` of a set is within `b` of a point within
  `a` of it, on the straight line to the set;
* **there and back again** always adds, back no further than it went either side (`a`, `−b`, `c` with `b`
  no more than `a` or `c`): growing, shrinking and growing by one distance is growing by it once;
* a **convex** set grown and then shrunk, by less or by more, adds: `(S ⊕ aB) ⊖ aB = S`; and offset
  either way it is convex still, so this holds wherever in a row the pair comes;
* a set **whose outside is convex** adds shrunk and then grown, the same said of its outside; a half-space
  adds in every order;
* a ball or a cylinder shrunk by its radius or more is **nothing**, and nothing grown is nothing;
* any other pair leaves another set: a convex one shrunk and then grown is rounded wherever its corners
  were, and one neither convex nor all but a convex one, grown and then shrunk, filled at its hollows.

So a use keeps what its number came to after each offset but the last (`OpArg::Through`, no source's
spelling, given to the application beside `#grow`; `RegionTerm::through`), dropped where the sum is
known to be the same (`offsets::taken`), and every reader of a term's numbers reads them by
`RegionTerm::stood` — or by `value`, which refuses a term of two.  **A cone's two are built**: what it is
first shrunk to is a cone, its apex `s / sin a` along, and the second offset is of that one
(`OffsetBy::first`, `general::measure_at`, `meridian`'s `within`, `bounded`'s pieces, the regularity
search's `Term::first`); one wider than square the other way about.  Any other is refused by name
(`offsets::not_one`): a body whose faces do not show it convex (`BodyFaces::is_convex`: one shell of
planes and of cylinders, cones and spheres seen from outside, no edge concave), and a **drawn point's**
distance from a cone offset both ways, whose foot is on the cone and one distance from it, decided where
it is written, an unknown taken for a length more than nothing.  A drawn point's distance from a ball or a
cylinder that an unknown shrinks is stated with a bound beside it, that something was left of it
(`relations::still_there`).

**A set is the same named or written in place.**  What a body writes in place is made where the body is
walked, at a use, so a set measured from makes it itself (`Walk::in_place`), a set or a call of one, where
it reads neither the point the body binds nor anything else the body makes; `distance(…)` takes one as
`in` does (`P::inline_set_ahead`).  `tests/nested_offsets.rs` is the gate for all of this.

**A body grown, built exactly** (`std.rounds.Grown`, [0.194]): `B` grown by `d` is a set of the
language's own words, `near := { p | distance(p, within) <= d }` over `within := { c | c inside B }`
(B shrunk, `{ p | p inside B; distance(p, beyond) >= -d }` over `beyond := { c | c outside B }`),
and its field reads it as any distance from a set.  **Within a body in pieces** the set is read
shell by shell (`SetDistance::Nearest`, `BodyFaces::shells`): within the faces of a body's several
shells at once is within none — each face's surface's side taken in common
(`Reading::convex_pieces`) held nowhere for two blocks apart — so each shell's conditions stand
apart and the nearest is read (`conditions(…, shell)`, each reading of a term's faces kept to the
shell), and `convex_pieces` refuses faces on several shells.  `solid/grown.rs` builds the grown
region exactly, a route of its own (`region::Route::Grown`, after the lowering table, before
`bounded`): one term, the distance at most a stated number from a set whose one term is the inside
of every face of a body none of whose terms reads its faces (`faces::stratum_is_whole`), recognised
by what its terms say and never by the word that wrote them; the recipe walk asks the route which
node it is built on (`Route::built_on`).  **A body shrunk names its faces by the ones they line** ([0.271],
`shelled::face_names`), as a cavity does: `inner.body.south`, `inner.body.form.port` the inside of a
hull's port flank, `round` within a concave edge, so the rounds of a well sunk in a hull are written
between its walls (`grown::a_body_shrunk_is_rounded_between_the_faces_it_lines`), and either
of its set's two conditions may be written first (P2,
`grown::a_body_shrunk_is_the_same_whichever_condition_is_first`).
**The construction is the kernel's own offset**
(`brep::offset::grown`, rust/cad-kernel/contract/offsets.md): the recipe's `offset` node
(`Node::Offset`, `Offset::Grown`, its body a `placed` node of the body's own, unmoved), every face
of it called what the term's set is — each face's normal sweep `d` out, a tube about each convex
edge and a ball about each convex corner, united with the body, whatever surfaces its faces lie on
(planes, cylinders, cones, spheres, tori, splines, the kernel's sweeps of each).  The evaluator
builds no pieces of its own: the cut-back prisms, wedges, sectors and feet it once glued, refusing
a face on a cone, a sphere or a torus, a pocket narrower than twice the reach or a band shorter
than it between its feet, are the kernel's offset's to build or refuse.  Gated by the region's
field (`agreement::gate`, the node built about the body's boundary as its faces read it), which
reads within (or beyond) every face of a body, and nothing more, by the body's own signed distance
(`SetDistance::Body`, `BodyFaces::signed_distance`, where `distance_slack` says it is exact).
**An ellipse is an edge it is exact about** (#1914): a cylinder leaning on a plane, a boss's foot or
a hole's rim, meets it in one, whose nearest point is a closed form round the whole of it and
searched to a billionth over a stretch.  Refused there, the set was read as each face's surface's side
alone, which bounds no body with a concave edge: a block with a leaning boss stood square at its
edges in the field, where the kernel's rounds them rightly, and was not built.
`tests/grown_leaning.rs` is the gate, the field and the exact body each held to the distance worked
out apart from both (a boss leaning by as much as 6 in 20, two ways and across the block's edge; a
body shrunk; a leaning hole grown and shrunk; bosses square to the edge they cross; a tapered boss
opening up, opening down and at its own tip, and a tapered hole).
**A cone is a face it is exact about, held to one nappe** (#1933, `BodyFaces::one_nappe`,
`nappe_foot`): a tapered boss's wall.  `Surface::inverse` reads both nappes, so beside the boss past
its apex's level its foot is on the other, and a cone was refused outright, the block about such a
boss then square at its edges in the field as about a leaning one.  The point nearest `q` of a nappe
is a foot of the nappe's normal, so on a generator in `q`'s plane through the axis, on `q`'s side of
it or across; the one across is never the nearest, its normal having crossed the axis, where the
nappe's centre of curvature is, on its way to `q`.  So it is the foot on the one generator, or, that
foot past the apex, the apex.  A face whose radius comes to less than nothing anywhere in its box, so
that it may reach both nappes, is refused as before.
**A face held to one nappe is read on it wherever its patch is** (#1949, `BodyFaces::foot_parameters`): the
patch's distance too, which over a wide tip was the other nappe's foot, off the patch, and so the
nearest edge's (`grown_leaning::a_cones_face_is_as_far_as_its_own_nappe_is`).
**The side faces are read by where the nearest point is an edge or a corner is the one all the faces
there give together** (#1949, `BodyFaces::side_at`, `Reading::side`): `p inside B` reads every face of
`B` by the nearest, and there each is as near.  Read by the first of them, a point of the block under
the acute foot of a boss leaning across its edge was out past the block's side, 1.15 in, and the boss
shrunk was refused by that one probe in 800; its field had a pocket of nothing there, and no mesh of
it closed.  Which side the point is on is said by the sum of the faces' outward normals at the edge's
nearest point, and at a corner by that sum with each weighed by its face's angle there (Bærentzen and
Aanæs), or, where they add to no direction (a cusp, a cone's tip), by where the solid is just off the
corner toward the point.  The face read is the one farthest to that side: outside any of them is
outside a convex edge, inside any is inside a concave one, and the side has no step where one face
alone becomes the nearest.  Where every surface there has curved away past the point (under the valley
between two rods, deeper than they are thick) the side is the distance from the edge.  An edge or a
corner one of whose faces is none of those read is their rim, and read as `BodyFaces::nearest_face`
reads a rim (#994).  `tests/body_sides.rs` is the gate: uprights concave and convex, acute, square and
obtuse, tangent seams, a cusp, corners where both kinds of edge meet, a notch's corner, and the leaning
boss's ellipse, each against a distance worked out apart from the boundary, whichever order the faces
are asked in; `grown_leaning::a_boss_is_shrunk_over_the_acute_side_of_its_foot` and
`a_boss_shrunk_over_its_foot_is_meshed_from_its_field` the bodies built and meshed.
**An edge is convex or concave where it is asked, not all along it** (#1975,
`BodyFaces::signed_distance`, `BodyFaces::turns`): two walls that pass through each other's tangent
plane where they meet turn their edge from the one to the other.  A mitred elbow's ellipse is convex
round the outside of the bend and concave in its throat.  The kernel's Booleans part an edge there,
where the two surfaces touch, and a loft's wall ends on its edge and says its own side; but a body
given by a file has the ellipse whole, and some swept bodies have such edges too (the bore of
`solid_sweeps/folded_ring.sv`).  Read by its middle, the distance had the other sign all through the
throat.  The distance at an edge is signed by its two faces at the nearest point: outside between
their outward normals, inside between those turned about.  Where the point is between neither (the
foot found on a sheet is not the nearest there is), or the normals cancel but for their rounding (a
cusp), the solid is asked at the point.  And an edge that turns is convex from neither side in what
is said of the faces' shape (`Reading::convex_pieces`, `BodyFaces::bulging`, `is_convex`): taken for
convex, the elbow's walls were two whole cylinders' common part, and the elbow shrunk was meshed
closed with both its ends missing.  The material's angle is read at the point asked.
`tests/turning_edges.rs` is the gate: elbows given and united, of three bends, held round their
mitre and about its two turns to a search of the boundary; one grown and shrunk with the edge's
middle convex, concave and where it turns; sets of points kept by their distance from it; and a
loft's twisted wall; and `body_sides::the_distance_from_a_cusp_aslant_is_signed_as_the_material_is`
the cusp.  Not yet so: the kernel's offset reads such an edge at one place, so an exact build of that
elbow grown or shrunk can be refused by its field, in the gate's words.
Refused by name, the field's: the reach of only some of a body's faces, a body a term of which
reads its faces (a round), and what the kernel's offset refuses, in its words.  The native host
refuses an `offset` node by name.  `tests/grown.rs` is the gate (a block, a post, a hex bar and a
bored plate to their closed forms to 1e-9; a body in two pieces; an L-block's step and a pocketed
tray to Steiner's with its concave edges' terms negative; a plinth's boss to Steiner's; a base's
post and a cup's blind bore to Pappus's; a pocket grown shut and a post grown past its foot, built;
a post shrunk, `128π`; the field of a body with a concave edge, grown and shrunk), with
`grown::convex_corners_of_any_faces_grown_are_built_exactly` (brep-bench's
offset/tetrahedron-grown and an octahedron, to Steiner's) and
`rim_seams::a_body_grown_over_stated_seams_stands_no_corner_there`.

**A body shelled** (`std.rounds`' `shell`, [0.198]): `A shell(t) B` is a word of the language's own
words, nothing in Rust of its own: the cavity `solid({ c | c inside B })` with each face `w` of `B`
not among `A`'s (`repeat w in B { when not w in A { … } }`) cutting its wall `solid({ p | p
distance(<= t) w })` from it, and the cavity cut from `B.body`; `shell(t) X` the one region `{ p |
p inside X; distance(p, beyond) >= t }` over `beyond := { c | c outside X }` (`Grown`'s shrunk),
cut from `X.body`.  What it needed is the stratum's: **a body standing on a reader reads too**
(`faces::readers_of`, `reads_faces_of`: a region whose terms read the body's faces, or any other
body whose stock, walked down, is one — never the body itself nor a layer, whose stock is the layer
beneath), so the cavity is one of `B`'s late terms, and `without` leaves a reader as it is, since
nothing of it is in the stratum.  **Built exactly by the kernel's own offset**
(`solid/shelled.rs`): the cavity is recognised by what its sets say (`shelled::recognised`, either
form; the closed form is `Grown`'s shrunk too, so a body shrunk is a sealed shell's cavity and built
as one, its body any solid, not only a body of terms) and built as the recipe's `offset` node
(`Node::Offset`, `Offset::Hollow`, `brep::offset::hollow`): the body as its other terms make it (an
inline `body` of them, or the solid shrunk, a `placed` node of its own), less what lies within `t`
of each face kept — each face's sweep `t` in, a tube within each concave edge, a ball within each
concave corner, and beside a face left open what lies past a kept face's edge (`offset::rims`: the
tube about a convex edge whose faces lean over each other, a wall leaning in over its opening, and
the ball at each end of a tube there, a boss's foot on an open top), whatever surfaces the faces lie
on; with none open, the body shrunk; with a wall as thick as the body is deep, nothing (a B-rep with
no faces, the body whole).  **The faces left open are named to the kernel by a point well inside
each** (`brep::query::face_points` on the open faces alone, `query::faces_through` in the build), so
the build finds them whatever order its faces stand in.  `cad.rs` asks `shelled::built` once a
solid, before anything else of it, and writes the node for the cavity in place of the regions it is
made of, depending on the body's other terms (`Shelled::reads`).  `sweeps_among` reads the solids a
built cavity stands for as built (`shelled::stands_for`, by what its sets say; the cavity built only
where nothing else decides), and `exact::build` names the faces of a solid whose node is no `body`
under it as a region's — so the cavity's — each wall's inner face for the face it lines (`south`,
the face half of the name the kernel keeps on a face's sweep) and each join `round`.  Gated by the
cavity's own field (`shelled::gate`: the node built about the stratum's boundary, a `placed` node of
id `STRATUM`).  Refused by name and read by the field: walls of several thicknesses, a body whose
faces another of its terms reads as well (a round, a second shell), and what the kernel's offset
refuses, in its words.  `tests/shell.rs` is the gate: a block sealed and open through a face, an L's
concave edge rounded within by `t`, a boss shelled with its plinth, the same open through the slab's
top (its walls running on round their foot, a quarter round), a post added to a pan shelled and
named, each at a lattice of points to its closed form; built exactly, the block sealed and open, the
L (`8 (160 − π)` taken), a tray's pocket and a plate's bore, a hopper's leaning wall's lip, the
plinth sealed, as a chimney and with a pit beside its boss, the plinth open at its top
(`3248 − 8/3 + 62π/3`), a pocket's faces left open, an L and a block shelled past their depth (whole),
each to its closed form to 1e-9; the refusal said before the field is meshed, and the faces' names.
`rust/examples/shells/` is the series (`tests/shell_examples.rs`: every case's closed form to 1e-9,
a rounded enclosure, a cup, a turned can, two bosses square and round, walls leaning in and out,
120° and acute corners, what lies past a wall's edge (`openings.sv`); `gcs-cli`'s
`the_shells_export_and_measure_within_their_tolerance`: each written as STEP and STL within
10 µm).

**`P tangent(at: m) S`, a plane tangent to a set (#145, #148, 0.56):** `sets::expand_touch`
applies the body at `m` and walks it `Pass::Made` then `Pass::Along` toward `P.u` and `P.v`
(`model::Toward::Axis`: the axis's `d` columns fed where a line's ends go, `dual_kernel`
unchanged), plus `m in P`, dropped in `relations::constrain` where `m` is drawn in `P`.
**No shape in Rust:** where the drawing already says what the body says along `P` (a cone's apex
drawn on it, a cylinder's axis parallel to it), the two derivatives are dependent, and the
diagnosis finds it by rank — a derivative row counts as a relation, and a plane touch's own
derivative rows found removable are `Diagnosis::expected`, out of `implied`/`over`, never
painted. A non-plane or no `at:`, E040; a labelled reference fills its slot
(`Written::assemble`). `tests/plane_tangent.rs` is the gate.

- **A curve on a bounded face** (#1394, [0.303]): `score in plate.body.far`, a drawn line, arc,
  circle or spline and a face named bare.  The flattener reads it before the face's other uses
  (`flatten/faces.rs`, `curve_on_face`): **stated**, it makes the rows that lay the curve in the
  face's own carrier `{face}#surface`, beside the statement and worded as it was written
  (`Worded::laid`) — a line's ends, a spline's control points (`keys::control`, a path the source
  cannot write), a round's centre and its plane tangent there — and **claimed** it makes none.
  Both record a `model::OnFace`.  A face that is not flat is E040 naming the claim.
  **A row the drawing holds already is left out** (`program::laid`, `diagnose::surplus`): one whose
  removal from the solved drawing costs no rank and leaves it holding, so a line drawn in the
  face's plane, or in a view hung on it, is never said to be redundant; one that is no equation at
  all (`constraints::drawn_off`: a point against the view it is drawn in) is dropped at nothing and
  is E040 at a distance, saying it.  **Held off its face by the rest of the drawing**, a curve is
  the one statement refused, E040 with how far (`Beside::broken`): where the drawing does not solve
  with these rows it is solved without them and each is read there, so a wrong one says nothing of
  the statements placing its plane or of a right one elsewhere.  **A set of faces** (#993) on one
  surface is the face it holds (`curve_on_set`), its carrier made under the set's own name; on
  several it is E040 stated, and claimed each piece of the curve is read against the faces of each
  surface in turn (`solid::on_face::within`): on where one holds it, undecided where it passes from
  one to another along a line their surfaces share.  How far off is the farthest it comes, closed on
  between the places looked at (`on_face::farthest`).  A face of a body a file gives has no carrier: a curve is claimed on it, by a
  set, and stating one is E040.  `tests/line_on_face.rs` is the gate.

- **A face's carrier is read by absolute names** (#1394): what its set's body says is walked in a
  scope with no prefix, never closed (`faces::reading`), since the solid's own scope is a closed
  component's wherever one makes it.  Every name the body reads — the edge, the plane, the hidden
  axis, a revolution's `about` — is written absolute (`Walk::absolute`).  What is made *where the
  solid is*, the hidden axis and a run's line, keeps the instance's prefixes too
  (`faces::beside`).  **From outside a mirrored instance a face is its image** (#578): its carrier,
  its plane and its axis are each made once more under `…#image` (`Walk::image_of`), over the images
  of the edges, a cap's distance, a draft and a turn each the other way because a plane's image is
  right-handed; what is not made so is E040 from outside: a curved side, and a turn about an axis
  the instance did not make.  **A face given by
  corners** has the straight runs it makes as sides, `close0` on, named in the elaborator's order
  (`faces::runs`, to be kept with `close_gaps`); a run between two corners is the line `keys::run`
  once a side reads it, one between a corner and an edge is E040.  `tests/line_on_face.rs` holds
  each of them.

- **A face of a solid is a set** (#162 F5, [0.66], [0.68]): `b0.near`, `b0.far`, a straight side
  `b0.ab` and `body.b0.near` name the face, and `.surface` its carrier — the one a drawn point or
  plane reads, made by the flattener from the solid's own text before the uses are expanded
  (`flatten/faces.rs`, `Walk::face_sets`; a face written in place too) under the hidden key
  `{face}#surface`, the asking operand rewritten to it (`surface_of`); a bare face from a drawn
  point is E040 naming `.surface` (a region's point reads it, #183 above; a drawn curve, the bullet
  above): a cap `{ p | p
  distance(D, along: n) f0#plane }` (`coincident` at 0), a side `{ p | p
  level(M) e.p1 }` over a hidden axis `M` square to the edge, parallel to the plane.  `f0#plane`
  is a name the source cannot write, bound by the elaborator to the plane the face's edges are
  drawn in before the constraints (`planes::face_planes`, `Expansion::face_planes`, which seeds
  `M` too).  **A revolution's side** (#373, [0.266]) is `{ p | p in(about: ax) e }`, the
  edge turned about the solid's own `about:`: `PointOnTurnedLine` (a cone, a cylinder, a plane) and
  `PointOnTurnedRound` (a torus, a sphere where the centre is on the axis), one row each in space,
  the point's distance from the profile read in the half plane through it and the axis, so it is
  a relation a person may write with no solid.  An edge's ends stand out along one direction, so a
  cone's tip on the axis moves as any point does.  A plane touches one by the body's derivative, as
  it touches any set. **A partial turn's ends** (#373, [0.280], `Walk::turn_end`): `start` is the
  face's own plane, `p coincident f0#plane`, where a turn either way begins, and `end` is `{ p | p
  level(M) C }`, `C` a point of the axis, a drawn line's end or a hidden point level with the
  profile, and `M` a hidden axis square to the axis, at the turn's signed angle about it from the
  profile's normal; a whole turn has none, and is refused. `M` starts out turned by the angle
  (`planes::face_planes`, `flatten::Toward`). **A drafted prism's flat side** (#737, [0.280],
  `Walk::lean`) is a side's, its axis `M` not parallel to the plane but at `90deg ± θ` from its
  normal, `+` over ordinates above the face's plane; which way along the plane it leans is the
  material's side of the edge, where `M` starts out (`solid::material_side`). Either side of the
  plane it is two planes, refused. **A prism's side over a circle or an arc** (#162, [0.317],
  `Walk::round_side`) is `{ p | p in(about: M) L }`, the cylinder a revolution's straight
  edge sweeps: `M` a hidden axis through the centre along the face's normal, `L` a hidden line
  parallel to it from the arc's start, or from a hidden point of the circle level with its centre.
  No unknown of a use moves either, so the set is every use's, a plane touches it and a claim reads
  it. All of it starts where it stands (`planes::round_sides`).  **Drafted** (#162, [0.356]) it is
  the cone the same `L` sweeps leaning: square to a hidden axis square to the radius it stands at
  the end of, and at the draft from the normal, into the material where it starts out
  (`solid::material_within`); either side of the face's plane it is two cones, refused.  **What a
  spline sweeps square to
  its plane, or about an
  axis** (#373, #737, [0.280], `Walk::along_curve`) is read at a place of the use's own, a hidden
  point `C` on the curve and a line `L` from it along the direction swept: `p coincident L`, or
  turned, `p level(L) C` and `p in(about: ax) L`. So it too is one use's
  (`Carrier::Station`), and a claim is refused as a family's side's is, below.  **A plane touches
  it**
  (#162, [0.356], `Walk::tangent_line`) at a point said to be on it: `v tangent(at: p)` finds the
  place `C` that `p in boundary(S)` made, in whichever order the two are written, draws the curve's
  tangent line `T` there, and touches what `T` sweeps, `{ q | q in(about: ax) T }` or,
  square to the
  plane, `{ q | q level(M) C }` with `M` square to `T` and the normal.  Two surfaces swept alike by
  curves touching at `C` touch all along what `C` sweeps, so the rows are an ordinary set's
  derivative
  and none is said twice.  With no such `p in`, it is E040 naming the line to write.
  Refused at the use (E040): a through prism's caps, a side over a spline drafted, the edge turned
  about,
  a motion's sweep.
  **A face family's side** (#243, #737, [0.270]) is `{ p | p coincident e }`, `e` the edge at *a
  station of the use's own*: the family's call walked once more beside the drawn station
  (`Walk::station`, from `Held::calls`) as an ordinary instance, its running formal left unbound and
  so the point has two rows and the drawing one more unknown.  **It starts as the family's own
  station is drawn** (`program::stations::begun`, #1576), and is walked from there to the place on
  its path nearest the point, each step solved alone, all else held: its rows are met facing either
  way, and facing the other the side is the one across the section, so the way it is walked is what
  says which side it is; begun away from the point it would draw the point along the side to it.
  The station is outside the set's body, an instance whose rows are its definition's (PT2, PT3), so
  the set is one use's (`Carrier::Station`, `#surface_on{n}`) and nothing is read *along* it:
  a tangency would hold the station still and state a wrong row, so it is refused (`BodyShape::beside`),
  as is a claim, which cannot add the unknown.  **A plane touches it** (#1576, [0.364],
  `Walk::swept_side`) at a point said to be on it, `v tangent(at: p)` and `p in boundary(S)` in either
  order, and both are then read of the *surface* the edge sweeps: `trace(q over (s, t))`, `q` a hidden
  point `q in(t == t) e` on the station the family itself holds drawn, `s` its running number
  and `t` a place along the edge (round a circle, the turn of a hidden radius, `t` a turn).  It is a
  followed trace over two numbers ([parameters.md](parameters.md)), lowered and carried from the drawn
  station's pose as one over a parameter is, so its derivative is the surface's and the two rows are
  `PointOnTraced` and the plane's rate against it.  The surface is one a side, made once and named by
  its edge (`{edge}#swept#e`), and is never drawn (`Sketch::undrawn`).  A point no plane touches the
  side at stays on a station of its own.  With no such `p in`, E040 naming the line to write.  A
  station `followed::lower` has no row for (a joint driven by a law) is E061 naming the edge
  (`keys::swept_edge`).  **A cap** is `p coincident f#plane` over the station
  at that end, shared by every use, which a plane touches as it does a prism's.  Refused too: a
  station the one solve cannot read (a law not affine in its number, a rate along it whose turning
  is integrated from the family's home), said with what refused it. **A rate that leaves the frame
  known is dropped, its rows being the station** (`rated::rest_beside`): one that cannot turn it,
  `std.stations.On`'s over a straight guide (`rests`, #367), and one whose frame **keeps level**
  (`level`, #1576) — `rate(u over s) perpendicular v`, `u` and `v` square to each other and to a
  tangent that stays in one plane, and `initially` one of the two square to `up`, that plane's
  normal: the axis square to the tangent and to `up` has no rate along the other, so what is said
  `initially` is said of every station.  Read off the statements, never sampled.  The family is
  integrated all the same, its solid being the one it was. **Over a chain** (#1576) a side is one
  name, and each link's surface its own: a use reads the leg its point starts nearest
  (`Walk::leg_read`), which only the seeds say, so the first pass asks (`Expansion::links_wanted`),
  reads the first link meanwhile, and the document is expanded again with the links said
  (`stations::links_begun`, `Named::links`) where one is another.  The leg's call
  (`FamilyCall::link`) runs its own number from the link's index as the leg does.  A leg past the
  first is held and solves nothing (`solids::carry_legs`), so a surface there is carried from a
  station of the side's own (`keys::carried_from`), and its frame is the one the links before
  bring: known only where it keeps level on every one of them (`StationBeside::before`,
  `rated::levels`).  `start` is the first leg's and `end` the last's.
  **A side is named as the solid names it** (`Walk::sides`, the counterpart of
  `program::solids::faces::build_face`): through a named chain or a face standing for its edges, a
  hole's as `{loop}.{edge}`, and read wherever the edge is declared, private or not (`reading`).
  `a_point_on_a_lofts_side_follows_its_section`,
  `a_point_on_two_sides_of_a_loft_is_on_their_edge`, `a_bends_and_a_pyramids_sides_are_sets`,
  `a_plane_lies_on_a_lofts_cap`, `a_plane_touches_a_lofts_side`,
  `a_plane_touches_a_round_side_of_a_loft`, `a_plane_on_a_lofts_side_follows_the_drawing`,
  `a_point_starts_its_station_where_it_stands`,
  `a_side_whose_frame_is_carried_round_a_bend_is_a_set`,
  `a_plane_touches_a_side_whose_frame_is_carried_along_a_spline`,
  `a_plane_touches_a_side_carried_along_a_weighted_spline`,
  `a_side_of_a_loft_whose_frame_turns_is_refused`,
  `a_point_on_a_pipes_side_is_on_the_link_it_starts_by`,
  `a_plane_touches_a_pipes_side_on_each_link`, `a_plane_lies_on_a_pipes_caps`,
  `a_pipes_side_past_a_link_that_turns_its_frame_is_refused`,
  `what_a_lofts_side_cannot_say_is_refused`,
  `a_side_through_a_loop_and_a_holes_is_a_set`.
  `face_sets.rs`'s `a_point_on_a_rings_torus_follows_the_ring_and_its_tube`,
  `a_straight_edge_turned_is_a_cylinder_a_plane_or_a_cone`,
  `a_point_on_an_end_of_a_turn_stands_where_the_face_stops`,
  `a_plane_lies_on_the_end_of_a_turn`, `a_point_on_a_drafted_side_leans_with_it`,
  `a_drafted_side_that_is_no_one_plane_is_refused`,
  `a_point_on_what_a_spline_sweeps_stands_out_as_the_spline_does`,
  `a_point_on_a_curved_side_is_on_the_curve_carried`, `a_plane_touches_a_prisms_round_side`,
  `a_plane_touches_what_a_spline_sweeps`, `a_plane_touches_a_drafted_round_side`,
  `what_a_curved_side_cannot_say_is_refused`,
  `an_arc_turned_about_its_diameter_is_a_sphere`, `a_plane_touches_a_rings_torus`.
  **Sketching on a face** is `v1.origin coincident b0.near.surface` + `v1 tangent(at:
  v1.origin) b0.near.surface` (`at:` takes a path), written by `edit::sketch_on_face` seeded on the numeric twin
  `solid::carrier` where the eye's ray met it (`SolidHit::at`); `edit::face_plane` finds a plane
  already lying there.  **On a revolution's face** the plane touches what the edge sweeps at the
  point of it nearest the click, facing away from the axis or out of the tube, so the seed is
  already the solution; with no click, half way round the turn and half way along the edge.  Only a
  flat one (a line square to the axis) has a plane lying on it for `face_plane` to find; a cone's
  tip is refused, no one plane touching it there.  The app offers it as Constrain to plane
  (app.md).  **On a prism's round side** (#162) it touches at the click, out of the material, a
  hole's side facing its centre (`carrier::walled`), a drafted one square to the cone; over a spline
  at the place on it nearest the click (`carrier::splined`), and on what one sweeps about an axis at
  the place nearest in the half plane the click stands in.  **On an end or a leaning side** the
  plane lies
  on the face, and is found lying there: an end of a partial turn is the profile's plane or it
  turned as far as the solid goes, a drafted side leans off the normal into the material, a face
  family's end is the plane its section stands in there (`family::cap`).  Refused, the cause said:
  an end of a whole turn, a drafted side either side of the face's plane or over a spline.
  **On a family's wall** (#1576) the plane touches at the point of its facets nearest the click
  (`family::touching`), a seed the solve then settles on the wall.
  A plane dropped from a plane states `P distance(d) v` and is sized as an
  extrusion is (`LiveExtent` kind `offset`, `workspace::offset_handle`/`offset_at`; previewed by
  the constraint's number and a solve, written once by `set_dimension`).  `tests/face_sets.rs`
  and `tests/edit_datums.rs` are the gates.

**Sheets, their sides and the square band** (#645, [0.192], [developables.md](developables.md)).
A set whose body says what `std.panels.Developable`'s does is a sheet
(`flatten::developable::sheet_body`), and a contact over an interval in a set's body makes no region
of it: under a set's derivative the flattener keeps the incidence and emits no bound
(`Walk::within`), and a sheet's body is read whole by the recogniser. At a region solid's probe `q
distance(<= d, side: outside|inside) S` of a sheet is intercepted in `expand_reach` (`reach_sheet`):
the side said, `<=`, `d` a stated length more than nothing, else E040; its term is
`RegionShape::Sheet`, the band along the normal from a foot on the panel, so square at its edges. A
sheet used as a set any other way — a distance off a probe, an equality — is E040 naming the band's
spelling. Every set the document makes that is a sheet is recorded for the report
(`Expansion::panels`, `Sketch::panels`).

**A closed shell, and the solid it encloses** (#953, [0.221]). A set whose body is a
disjunction of memberships of panels and drawn faces, `shell := { q | q in bottom or q in port or
q in deck }`, is the union of those surfaces: `syntax::notation`'s `disjunction` lowers a drawn
face's membership to `coincident` (a panel's to `outside`, as any set's), where through 0.220 a
face there was refused. Its **side** at a region solid's probe, `hull := solid({ p | p in
shell.side })`, is what it encloses: the flattener recognises the shell by its body as written
(`Walk::shell_members` — one `q outside #s`, `#s`'s every statement a sheet's `outside` or a
face's `coincident`; a member that is a set and no sheet leaves it the union of regions it has
always been) and, at the probe, records it (`Walk::enclose`, `EnclosedInfo`, `Expansion::shells`)
rather than applying its body; `program::developed::enclosed` makes the probe's term,
`RegionShape::Enclosed { members }`, each a panel by its rails or a face by its entity, named by
the set it is. Refused (**E040**): a shell read from a drawn point, or as anything but its side.
A member that is neither is refused where the shell is used. Built by `solid::enclosed` (below,
[developables.md](developables.md)); its faces are its members' names (`hull.port`).

**Outside a set, and Booleans as sets** (#737 P3, [0.199]): `p outside S`, `S` a set no one bound
of which turns round in place (a conjunction, an interval, several numbers: `region_body` refuses
it), is outside the set as its own point says it — `sets::complement` gives `S` a hidden point,
keyed `#{stmt}.c` (`keys::outside`), applies `inner in S` there under a prefix of its own,
and rewrites the statement `p outside inner`, which `relations::shape` names `Shape::Outside` and
`face_or_ends` reads (`relations::outside_term`) at a region solid's point as
`RegionShape::Outside { set: Target::Set { probe: inner } }`, filled when the
solid is built (`regions::fill_sets`).  The field reads it as the negated field of the set's terms
taken together (`region::general::field_of`, unbounded allowed), its support the union of the
boxes of each term turned round; so the outside of a conjunction is the union of its terms'
outsides.  A set whose terms are solids named whole (`FaceSide` of a bare solid at nothing) —
within one, within or outside others, or one `Outside` of several outsides — is built as
`SolidDef::Body` over them (`solid::defined`'s `boolean`): the stock, what is in union with it,
what cuts it, what it is in common with — so `{ p | p inside plate; p outside bore }` is the body
`bore cut` makes, to the byte.  A statement then put in `union` with it is added to the body the set
makes, never among the set's members ([solids.md](solids.md), #1929).  **One membership of a whole solid and nothing more**, `{ p | p in
S }`, is `S`'s body (`solid::defined::membership`, asked once the body rule has joined every
body): `SolidDef::Body { stock: S }` with nothing on, through or bound, which is what `solid(S)`
is — two spellings of one set, one solid: the same definition, face names, volume, STEP and STL
to the byte, for a prism, a given body (#993) or any solid
(`solids_as_sets::one_membership_of_a_solid_is_its_body`,
`given_bodies::two_spellings_of_a_given_body_are_one_solid`).  Where `S` is made of the set's
solid — a shell's cavity `{ c | c in B }`, then cut from `B` (`std.rounds`'s `shell`) — the
body of `S` would be made of itself, and the membership reads `S`'s faces as its other terms leave
them (its stratum), which no body of `S`'s says: it stays the region.  A face's side named by a
path (`p in plate.near.side`, `p in cut_ball.ball.side`) is another set and stays a region.
Through 0.229 the one membership was a region read off `S`'s faces, named and exported as a
region is (a given body's seven faces reported as one `far`, a circle written as a spline).  A union of regions is read point by point (the meridian
fold takes no complement yet).  `tests/solids_as_sets.rs::a_boolean_of_solids_is_the_body_term`
and `outside_a_conjunction_is_a_union` are the gates.
