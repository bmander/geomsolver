# Rounds, chamfers and draft

Part of the [contract](../../CLAUDE.md) the code is held to. Read it when you touch
`solid/lowering.rs`, `brep/fillet.rs`, `brep/corners.rs`, or `std.rounds.Rounded`. An issue number
(#n) or a spec version ([0.n], see the [language changelog](../solvent-changelog.md)) says where a
rule came from.

**Rounds and chamfers are words of `std.rounds`** (#183 steps 4–7). `repeat a in X` over a solid (a
face path) runs over its faces (F4): set aside, and where the faces are not given the elaborator
names them once the solids are built (`solid::faces::face_paths`, structural: each primitive's
own faces under its route, `FacePath`; a body a file gives, each of its B-rep's, #993) and elaborates again (`program::Again::Faces`,
`flatten::expand_faces`, `Walk::face_links`); which of them is a set's to say,
`{ f | f in X.faces; f != g }` ([0.316], #993; an `if` through 0.89, a `when` through 0.315). A relation word's body may hold blocks, instances, sets and body statements (F5,
`parser/definitions.rs`); `A.body` in a body statement is the solid a face path is of. **The
stratum** (F6): a body's terms that read its faces (`faces::readers_of`: a region over them, or a
body standing on one, [0.198], [sets.md](sets.md)'s shell) are left out of the
boundary they read and applied last by the field (`document.rs`: fills, then cuts). A **union** among
them that no entry recognises (`lowering::face_name`), and that reads none of a cut's faces, is
**W124** at its statement where it shares material with that cut (`solid::refilled`, #993): the order
is the rule and is kept, and `raised union part` over `part.low.near` fills the hole `drill cut part`
made, where over `low.near` it is cut too. Settled by a vertex or an edge's middle of one inside the
other, or by the arrangement of the two alone, and asked where a document's warnings are said (`solventc`,
once a run, and the page's worker, app.md), never where only errors are (`program::solid_errors`: a
drawing's objects); `tests/refilled_union.rs` is the gate. A face path
is matched against `solid::exact`'s names (`BodyFaces` is built from `exact::build`, shifted to its
origin; cached in `Caches::faces`); one naming nothing holds nowhere, and a region over it is
`RegionField::empty`, no term of a body. A block over a solid's faces whose path names none the
solid lists (`FacePath::matches`, eaten or not) is **W116** at the document's statement it was met
under (`Pending::at`: the round, not `std.rounds`' block), once per statement (`Walk::once`),
naming the steps the faces go on by past the longest beginning of it that names any
(`flatten::resolve::names_no_face`, asked by `Walk::face_links`, [0.203], #760): `part.pad` where
the pads are `part.joint[0].pad`, … says `joint[0]`, `joint[1]`. `std.rounds`: `Run`, `Fill`,
`Corner`, `CornerFill`,
`Flat`, `FlatFill` (sets over faces) and the words `A round(r: …) B`, `round(r: …) X`, `A chamfer(d:
…) B`, `chamfer(d: …) X`; in a region's body `std.rounds.Rounded(a, b, r)` and
`std.rounds.Chamfered(a, b, la, lb)` over two of its own sets (`set` formals, #191; `p inside S(…)`
may be written in place). **Each edge and corner once** (#415, [0.148]): the six sets are
`symmetric` in their faces (`Flat`'s each with its leg, `symmetric((a, la), (b, lb))`), so the words
— which reach an edge as `(a, b)` and `(b, a)` and a corner in six orders — make one set, one solid
and one cut or fill of each (`flatten::same`, [language.md](language.md)): `rounds/bores.sv` is 18
regions, not 52 (240, not 1152, before the words paired only faces that meet).
`tests/symmetric.rs` holds the count and the block rounded and chamfered all over to the words
written without `symmetric`.
**A face family's walls are faces** ([0.236], `solid::family::wall_names`): `face_paths` lists a
family's walls as `exact`'s names have them — each leg's edge under the station's instance where
the face is an instance's (`duct.sec.ab`), and under the face's own scope where it is drawn in the
document (`hull.a`) — and its caps, so a round names them and is not W116.  The kernel rolls the
ball on the wall's own exact net and cuts the piece from the family on it (`fit::on_nets`,
`fit::beside_sheets`; the kernel's [offsets.md](../../rust/cad-kernel/contract/offsets.md)), so
a hull lofted as a family and rounded at its stem is its exact B-rep given to `brep::rounded` at
that edge (`family_rounds::a_familys_walls_are_rounded_by_their_edges_names`).
So is a loft of arcs: the turbine blade's airfoil goes on into its platform by a ball rolled round
its five walls (`turbine_blade.sv`, `turbine_blade::the_airfoils_foot_is_a_balls_rolled_round_it`:
every point the radius from both).
And a loft of whole circles, one wall closed on itself, at its foot and its rim
(`lofts/leaning_post.sv`, `loft_examples::the_leaning_posts_ends_are_a_balls_rolled_round_them`).

**Only faces that meet** (#625, [0.187]): the words pair `a` and `b` only where `a meets b`, and
round a corner only of three that each meet the other two ([language.md](language.md)), so a body
whose faces are many — every operand's listed, eaten or not — makes copies for its edges and
corners, not for the cube of its faces: #625's web cut by four turned spokes lists 28 faces and
rounds 16 edges and no corner (`tests/meets.rs`).  **Nor walks a copy for every pair** (#994):
a set of faces that asks `v meets y` asks only the faces meeting `y`
([language.md](language.md), `Walk::apart_from`), so `round(r: …) X` walks a copy for each face, each
pair that meets and each three — the body's edges and corners — and what it makes grows with
them (`tests/blanket.rs`: a prism's round makes as much more for each side added, however many
it has).  It says what it runs over as it starts (`progress::Work::expand`: `` expanded
`round(r: 0.5mm) whole` over 10 faces of `whole`, of which 24 pairs meet and 16 threes meet each
other ``), and the build of the body rounded says which of its terms it has reached on its gauge
([architecture.md](architecture.md)).
A body the seeds do not build (a short side
between two corner rounds seeded with its ends past each other) is read where the drawing solves,
never taken as every face meeting every other (#994, [language.md](language.md),
`tests/short_straights.rs`); a body a sweep cuts still is, where no condition of the document has
asked for it built (#1974, language.md), and its round still makes a copy for every two and three of
its faces: a round alone asks for no build as the document is read. **Both faces are one body's** (#961,
[0.223]): an edge, a corner and the material's angle are between faces of one body, so a word over a
face of one solid and a face of another is refused where `meets` is asked
([language.md](language.md), E103 naming the body both are faces of, the spelling meant), and
nothing below the walk reads one body's face numbers in another's lists: `angle(a, b, at: p)` over
faces of two solids is E040 where it is stated (`program::regions`), and the field's readers of two
or more faces' edges and corners — `RegionShape::Angle` (`region::general`) and a set on their
patches (`conditions::SetDistance::of`) — read them through `solid::faces::one_body`, which refuses
faces of two solids by name (`not_one_body`), so a model handed to the solver without the language
is refused there and never panics nor rounds the wrong face. `BodyFaces::faces` reads a reference's
path alone: each of its callers holds the reference to be of that body (`reading`; the lowering,
whose `recognise` takes faces of one solid; a shell's kept faces; a scenario's faces,
`analysis::reentrant_of` given the solid). `tests/one_body.rs`.

**A round or a chamfer that selects no edge says so** (#962, [0.225]): the words take an edge
where `b meets a` and nowhere else, and take it whichever way it turns (`Run` and `Fill`, `Flat`
and `FlatFill`, each pair both), so the set a statement over faces that are all the body's (no
W116) selects is empty exactly when no two of its faces — one of `A` and one of `B`, or two of
`X`'s — meet in an edge of the body: they meet nowhere, one side's faces were all taken in by the
body's other terms (a Boolean ate them: `Meets` gives such a face no point), they meet only at a
corner, or only along seams where one goes on tangent into the other (no edge, `BodyFaces::seam`:
a ball rolled there or a flat cut takes nothing; `meets` reads them as meeting, so the copy is
made and is empty), or `X` is one face, paired with nothing. The walk records, for each
statement whose blocks over one solid's faces had a set of them asked, the blocks and every pair
asked `meets` (`flatten::Unmade`, `Walk::unmade`; none where a set was refused, read faces of
two solids or of an unread boundary, or the path was W116), and after the solve each pair of a
face of `A` and another of `B` — the pairs whose edge the word takes; a corner's third face read
against its own side, or a face against itself, selects none — is read edge by edge in the layer
it was asked in (`Layered::listed_in`, `ListedFaces::meeting`); where none meets in an edge,
**W120** at the statement, once, naming the operands and why
(`program::at_solve::unmade`) — never where one pair does, where the boundary cannot say of a
face, nor at a statement `read_again` said E080 at. `tests/face_names.rs`
(`a_round_that_selects_no_edge_says_why`, `a_round_that_selects_an_edge_says_nothing_of_it`) is
the gate.

**So is one over what a sweep cuts** (#1979): its faces are read off the body as it is built, as
a condition over them reads them (#1974, `ListedFaces::read_above`). Where no condition has asked for the
body a word's pair is taken to meet with the boundary not read (`FaceRead::Taken`; it was recorded as
settled and the statement never judged). Where the cut's faces carry no name of their own there (a planar subtraction's,
`BodyFaces::unnamed_over`) the round is not made, and W120 says that (`ListedFaces::unnamed`); a condition that asks of one is
refused with the same reason, in a set or a claim (`faces::nameless`). Gates:
`flush_cutters::a_round_that_takes_nothing_of_a_cut_says_why`, `a_condition_on_a_cut_without_names_says_so`.

**Each statement is judged by itself, in each instance of the body it is written in** (#1901,
`flatten::Stated`, `Walk::judge_under`): never under the document's statement that instances the
body, where one round that works hid every dead one beside it. A statement is a word's use, in a
body or a block of its author's; whatever the word's own body states is that use's, and so is
whatever a component of `std` rounds the instance's, so nothing is said inside the library. Of one
statement, each application of a word is read apart, its own `A` against its own `B`
(`flatten::Selected`) — one in a `repeat` has one a copy — and the statement is alive where any of
them selects an edge, and not judged where any cannot be told. It is said once, where the document
writes it, naming the instances it is dead in (`in `a` and `c`: …`) and no other; where a module of
the author's writes it, at the document's first such instance, led by its place there
(`Placing::said`). A block over faces written by hand is one statement with the sets in it, and
says nothing where a copy of it was made. What is *read again* where the drawing solves
(`Apart`, `Pruned`, `SetRead`: E080), W116's place and the expansion's tally stay the document's
statement's (`FaceState::at`). `tests/dead_rounds.rs`.

**Which edges are the faces'** (#763, [0.204]): a word takes every edge where its faces meet, and
a block over the faces picks among them — by name, or by how each face lies (`{ f | f in hub.bar.faces; f parallel l }`,
[language.md](language.md)) — so the words take no option saying which edges: `rounds/hub.sv`
fills a bar's sides into a post (`sides round(r: r) wall`, each a set along `std.z`) and leaves the arc where
the post rises from the bar's top sharp (`tests/faces_along.rs`, the closed form's volume to 1e-9).
A set's `S.surface` is the set with each bound made an equality (`Written::equality`,
`sets::surface_of`; a grown side's is the offset surface); a distance from a one-bound region's
surface reads it (`sets::one_bound`); a set measured from is applied under `PredWalk::held`, so each
equality its body states is a bound at its number, `in: (d, d)` (`Written::held`, in `apply`),
and `region_term` reads every probe by one rule. **Lowering** (step 7, `solid::region::meridian::meridian_corner`): a `Rounded`/`Chamfered`
term whose sets are two of the region's own bounds (same measure, at its level, moved in by the
radius for a round's centres) is built in the meridian by X1's construction (`brep::corners`,
moved from `tests/fillet_meridian.rs`) — a round at any corner of lines and arcs, an offset
cone's generator and rounded apex included (#207) — and held to the region read point by point
beside each face (`region::meridian::agrees`; a disagreement is read by the field); refused (and read by the
field) at a charted corner (none a meridian folds) or a flat between two arcs. **A chamfer's flat
is its sum of distances** (#196, #208, [0.73]): between a line and an arc it bows, the conic `|q −
c| = α + β d_L` (`corners::sum`), a **`Seg::Conic`** — the rational quadratic Bézier over its ends
and where their tangents meet — carried by every meridian reader: planar Booleans (`meets_steps`'
roots, `contains` in closed form), the field's `Edge::Conic` (`Wall::conic`: pieces'
control-triangle discs, split while wide), `Meridian::Conic`, and the recipe's rational B-spline
(`region_profile`, read back by `meridian_region`). `std.rounds.Chamfered` is multiplied through by
its legs, so a leg of nothing cuts nothing (a bound weighing every measurement by nothing holds
everywhere, else E040, `measured_term`). `tests/rounds.rs` is the gate (X2's closed forms in the
slow tier), `tests/offset_corners.rs` (Pappus, `rounds/blank.sv`) the offset cone's.

**Rounds that know of one another** ([0.149], X0's findings 2 and 5): a named use's faces are
under its label ([language.md](language.md)), and **the stratum stands in layers**
(`solid::faces::layer`, run by `program::solids` after the body rule): a body's readers grouped
by the use that made them (`faces::path::use_key`, the name up to its first `#` segment), each use
one layer above the deepest use whose label one of its face references reaches
(`path::names_use`: a path past the body reaching into the label, never the whole body's empty
path nor a route through another operand), cycles E041 where the first is made. Layers below the
top are bodies of their own, **of the body's name**, each the stock of the one above (a stock of
its body's name adds no step to a route, as a swept solid's split-off sweep), their readers'
references moved to them (`RegionTerm::remapped`); so each layer reads the body as its other terms
and every layer beneath make it, and the field, the recipe and the native host apply it as late
terms of its own body — nothing new below the elaborator. No body whose readers name nothing of
each other changes. **The faces a block runs over** list a face a reader of the body (or of a
layer beneath) made with that use (`FacePath::of`), listed only to a block whose path names the
use's label and that stands outside it (`FacePath::listed_by`), so `round(r) block` never rounds its
own faces; a region's bounds no set names (`p inside a`) are none of its faces there. A block over
a solid's faces is recorded however it was named (`Walk::expand_pending`), and the elaborator names
the faces again while a pass's solids give them otherwise (`elaborate`, at most `FACE_PASSES`
times): a round over another's faces runs once that one is made, a round over an operand's
rounds' faces included. `rounds/composed.sv`, `tests/composed_rounds.rs` are the gate (the
chamfer's two edges rounded, the closed form's volume and the hand's intermediate's to 1e-9).
**From the bottom up**: a body standing on one a pass names for the first time (`stands_on`) waits
for the next, which makes that one with its rounds and names both, the one again and the other over
it; so each body's pairs are
read off the body it is of as that body ends, and no body is built without its rounds to be asked
(`held_still::a_body_is_built_sharp_and_round_once_each_whatever_it_stands_on`).

**A round over a round** (#879, [0.210]). **A face a round made is listed by the name the body's
boundary has for it**: a region the table recognises leaves a `round` or a `flat`
(`lowering::face_name`, `Section::face`: the `Stroke`'s name and the kernel's for a rolled one and
a corner's), so
`faces::face_paths` lists `vert.taken.round` — never the name of the set in the word's body
(`run`), which `solid::exact` names no face by: listed so, a round over a chamfer's face was made
(`flat` both ways, by chance) and one over a round's paired the top with a face the body has not,
and made nothing, silently. A region no entry recognises keeps its terms' names. **A name once**,
however many solids of one use leave a face of it (a round's every edge): a block runs over the
name, and a reference to it reads the faces as one in pieces (`run`'s piece per edge). **Which
faces meet, and how each lies, is read in the layer asked in** (`faces::Layers`, `faces::Layered`):
each layer's stratum read once (`ListedFaces::read_above`: a face of a use beneath the layer that
its stratum has not is no face there, where one of the layer's own cannot be said of), and a
set reads the layer of the use it stands in (`use_key` of its scope's prefix), never
beneath the layer above each use that made a face it asks of (`Layers::layer`); `FaceRead` and
`Apart` carry the layer, so `program::at_solve` asks again where it was asked. Read off the top
alone, `ab` and `bc` met where the corner's round read them and not once a round stood over its
face: the corner's `b meets a` came out false, the corner was unmade, the faces named again
without it, and the passes went round until `FACE_PASSES` left the second round naming nothing
(W116). The faces are named again where a round has come to stand in another layer
(`faces::Layers::same_uses`), and from nothing, with every pass, where they are read again at the pose
the drawing solves at (`renamed` begun again). **A rim over rounded corners** is a round of a
solid of the rounded body (`part := solid(box)`, `part.box.near round(r) part.box`): the corners'
faces are `part.box`'s, bare or named, so the top is paired with each side and each corner's
round — a `Run` along each straight edge and a `Ring`'s stretch round each arc, glued at the
seams (`assemble::same_section`) — and with a named round's faces alone (`box.near round(r)
box.vert`) the stretches end square at the seams, their caps `start` and `end`. Rounds that name
nothing of each other each read the body before either, as ever: a rim's run and a corner's
round then cross at the body's sharp corner, a mitre of two radii. `rounds/rim.sv`,
`tests/rim_rounds.rs` are the gate (the box rounded 5 at its upright edges, its top rim rounded 1
and its bottom chamfered 1: the closed form's volume by Pappus to 1e-9, ten planes, eight
cylinders, four tori and four cones; either cap, either word; the arcs alone; the crossing built
on either cap to one volume). **A round that is not built is said by its body and its label**:
its solid's name is the use's that made it (`#17.u0.….taken`), which no document wrote, so its
recipe node carries what a failure calls it (`"said"`, `` `box`'s round or chamfer `vert.taken` ``:
the body whose late sets take it, `step_through`; `recipe::Named::called`, what every
`built_names` holds). **And by the faces it stands on** (#962, `cad::faces_said`): a region over
a body's faces refused or read only by the field is said with the faces of its `FaceSide` terms in
the body's names (`` `taken[1]` (where `rod.rim` and `rod.near` meet): … ``) — the edge or
the corner in the author's terms, which a statement over many faces (`round(r) part`, the general
note) does not name. Such a statement is refused whole where one of its edges is not built: a
general note is every edge, and half of it is not the note; the faces said are what a block over
the faces leaves out ("pick edges by the faces they lie between" in the primer).
`tests/mixed_vertices.rs` (`an_edge_the_general_note_cannot_build_is_said_by_its_faces`) is the
gate. A look read from the field, and a measure, say it in the same words (`cad::said`, which
`solid::field_only_reasons` calls too), and a refusal is placed at the round through them:
`refused::backticked` reads a chain on past the faces (#387).

**Where edges of both turns meet at a vertex** (#962's 8c, [0.226]: "all edges R1.5" on a stock
block). At a vertex of three faces whose edges are not all of one turn, one edge is alone in its
turn — a step's floor meeting its wall (concave) between two convex edges of the block's side, a
pocket's upright between two convex edges of the top, a boss's upright (convex) between two
concave edges of its foot. The ball rolled along every edge leaves a smooth surface there only
where that edge is rounded first and the other two on the body it leaves: each is then a round
against the first one's chain (`F.smooth`, the face going on tangent into its round), so the
side's round goes on round the step's fill as a ring about the fill's axis — a torus of `2r` about
it, a stretch glued to the runs either side at the sections they share, as a rim goes round a
rounded corner — and a foot's fill round a boss's upright's round the same. `Corner` and
`CornerFill` say the three-of-a-turn vertices; no set says a mixed one, for the words read in
that order already say it. So **the general note is two statements**: the lone edges first (a
feature's own edges: `round(r) part.step`, `round(r) part.pocket`, `round(r) part.boss`), then
every edge on a solid of the body they leave (`whole := solid(part)`, `round(r) whole`) — the
idiom `rim.sv` writes for a rim over rounded corners. Two rules make the second statement round
what the first left. **A round's caps are faces of the body** (`lowering::CAPS`): a piece
cut off by a face it ends on, with the body's material beyond, leaves its cap there on that face's
surface — a fill's two ends on a step's sides, an upright's fill's end on a pocket's top, an
upright's round's foot on the plate a boss stands on — and a block over the faces lists them
(`far`, `near` of a run's prism, `start`, `end` of a ring's stretch; a name the boundary has not is
no face of it, `ListedFaces::read_above`, or eaten), so the edge a cap makes with its round is
paired and rounded as the face's own edges are; the face and the cap are pieces of one surface
(#952), no edge between them, the section against both. **A straight edge ends square where it
ends on no face** (`BodyFaces::end_faces`): where every other face at its end goes on from one of
its faces across a seam (into a round tangent, or a piece of the same surface) or is one the run
goes across, the run ends on the plane square to it there, as "where a run ends on a face all but
along it" below says. A run's own common part ends there already; a corner's edges have nothing
else, and the block's corner at a step's far end, its edge along the side ending where the floor
goes on into the fill, carried a run on under the step's high end — a groove 1.5 deep the field
read and the exact build had not, which the gate's probes found at one placing of the step in
five. (An arc's square plane is a half-space through its axis, which would cut a stretch of more
than half a turn short of its other end: an arc ending on no face is left to its meridian.) So
the lowering holds a corner's runs within each edge's ends **as the field reads them**
(`piece::build`): the run of the references' edges through the corner, a face in pieces of one
name going on across its seams (a floor a second cut splits, both pieces `cut1.far`), and not
the one piece's edge, whose seam would end it square and refuse the corner as "a ball larger
than the edges it rounds".
Written as one `round(r) part`, every edge reads the sharp body and the fill and the cuts touch
along a line from the vertex: the export says so **at the vertex** (`export::mixed_vertex`,
`BodyFaces::mixed_vertex`) — where it stands, the faces there by the body's names with each edge's
turn, the edge alone in its turn and the two statements to write — and not "rounds of separate
statements" alone. **The order, in general**: an edge goes in a statement after each edge it
must follow, and at each vertex where edges of both turns meet the edge alone in its turn must
come before the other two — so an author lists the vertices of both turns, marks at each its lone
edge, and writes the statements level by level: first the edges no vertex puts after another,
then (on a solid of the body they leave) those whose every earlier edge is in a level written,
then every edge left. Two steps meeting at a corner is three: the upright between their walls is
alone at its foot (convex over two concave floor edges), each floor edge is alone where it meets
the block's side, so the upright, then the floor into each wall (its fill going round the
upright's foot), then every edge. Where two vertices disagree — an edge that must come before
another at one and after it at another, which only two faces meeting in two edges can make — no
order of statements says the smooth surface, and any order is refused at the vertex it gets
wrong, as one statement is. **A name in pieces apart** (#962): statements written bare each leave
their rounds' faces under one name (`filled.round`, `filled.near`), so a reference to it holds
pieces of several statements on several surfaces, each going on smooth into a chain of its own (a
cap on a step's side into the side, another on the first step's wall into the wall, its fill and
the floor). The field reads each piece with its own chain, the one whose named piece is nearest
the point (`faces::reading`, `BodyFaces::chains_apart`), and the lowering's check of where a ball
stands the same (`piece::stands_within`); where such a round is still not built it is said with
"… names the faces of rounds or chamfers of several statements written bare under one name …:
name each of those statements" (`faces::uses_naming`, `cad::faces_said`) — but where the face a run
ends on is the cause (`Refusal::by_end`, #1886), which no name moves. **Still refused, by the gate**: two steps
meeting at a corner in its three statements. The block's top over the upright is a ring whose
ball is as wide as the upright's round (`tests/tight_corners.rs`: its centres closing onto the
axis, read face by face over a smooth chain bulging toward the ball, `BodyFaces::bulging`); here
the round's chain goes on through the fill at the upright's foot into the floor, no chain bulging
one way, and the field reads it through its nearest face, which never settles where the offset
closes: "its exact construction leaves out what the field reads beside its edge". Reading only
the chain's convex part from the faces named builds it, but changes the reading of every chain a
round's section runs beside (a slot's rim beside its ends, a round spilled onto a rim's round),
and is not taken. **A chain turning both ways is read through its nearest face and face by face
besides** (#994, [sets.md](sets.md), `conditions::faces_apart`), the same points with every wall
about a corner seen in each step — a chain bulging one way is read whole as before, a slot's rim
beside its ends included. So **a rim
over rounded uprights whose outline has a reflex corner** builds (fixture 150, a block with a
tab; an L): the uprights first, then the rims on `whole := solid(part)`, the rim to the uprights'
own radius a quarter ball about each convex upright's axis, a torus of `ru + r` about each
reflex one's fill, the rim wider than the uprights refused naming their radius. Before, the
outline's sides, rounds and fills were one chain bulging neither way, read through the nearest
face alone, which never settled on a convex upright's axis however far the reflex corner stood.
**A face takes in the caps lying on it** (#994, `BodyFaces::with_caps`): a reflex upright's
fill ends flush on each rim's plane in a cap of its own name (`vs.filled.far`), which has grown
the face: the cap lies on the face's own surface with no edge between them. So a reference to a
face of the body — `whole.part.stock.far` — reads the face and every round's or chamfer's cap
(`CAPS`, of a region the table recognises: `BodyFaces::caps`) going on from it across a seam on
its own surface, and from such a cap on; and `whole.part.stock.far round(r) whole` is the rim
all the way round, the arc where each cap meets its fill too, as the primer's "rounding a solid
of it" promises. Read the same by every reader of a reference — the field and the lowering
(`BodyFaces::faces`) and the walk's `meets`, the "selects no edge" diagnosis and its listing
(`ListedFaces::read_above`). A cap named is itself alone (`vs.filled.far round(r)
vs.filled.round` is the arcs alone), and a face of another operand on the same surface (a
post's foot flush with a plate's bottom, #952) keeps its own name: only a round's cap has grown
its face. Two names sharing a patch — the face and a cap on it — meet where the rest of each does
(`meets::apart`): a face does not meet itself, so the face and its cap are never paired, nor
taken for two faces of a corner; the cap named beside the face (or every edge, `round(r) whole`)
reaches the arc twice, one set of points, the same body. Where the body has no cap (a stratum
beneath its rounds; `part` itself, before `solid(part)`) nothing changes. Rounded in one statement
with the uprights, the reflex upright's fill and the rim's two runs each read the sharp body, and
the fill and the block's uncut corner touch along the upright's line for the run's depth
(`Corner`/`CornerFill` say a corner of one turn only): refused at the vertex as above.
`tests/rim_over_rounds.rs` is the gate (a rectangle, an L and the tab, rims of 1, 1.49 and 1.5 over
uprights of 1.5, both rims, every edge, the fixture's one rim alone and with the caps named, the L's
rim chamfered, a cap rounded alone against its fill: each the closed form's volume to 1e-9 by
Pappus; a rim of 2 refused; one statement refused at the vertex). The two steps
meeting at a corner are not re-examined under this reading.
A chamfer's flats are
no tangent chain, so a second statement chamfers the first one's flat against its own faces
again: a chamfer of every edge at such a vertex is not said by the words yet, and its refusal says
so. "All edges" over a pocket whose plan corners are arcs has no vertex of both turns, and is one
statement: corners of 3 and of exactly the round's radius are built (the floor's ring then the
corner's ball), a corner tighter than the round refused by item 1's sentence naming its radius and
the faces the round lies between. A bore's rims rounded on both faces of a plate thinner than
`2r` overlap, and the set is their union: the two tori cross in a circle halfway through.
`tests/mixed_vertices.rs` is the gate (the step at either end and moved along the block, its wall
leaning 45° with its fill 2.5 and the rest 1 and the other way round, holes beside it, the pocket,
the boss — its own edges first and its uprights alone first — a boss beside a step, two steps of
two depths in two statements (and written bare, refused saying to name them), the pocket with
rounded corners, the bore through a plate 3.2 and 2.6 thick, and `rounds/stock.sv`, each to its closed
form to 1e-9 — Pappus, the vertex parts read off three closed forms, or a quadrature of the
overlapping takes — and exported with no sliver; the field holding the high end's material where
the corner's groove ran; a corner on a floor in pieces of one name built; one statement of either
word refused at the vertex; an edge not built said by its faces).

**A round of its own name is rounded into another by their names**: `foot := a round(r: 1mm) b` and
`rims := a round(r: 1mm) c`, then `foot round(r: 0.6mm) rims`, is the crease between the two, the
ball rolled along the whole of it to the point where both turn tangent into `a`
(`brep::fillet`'s `carried`), going on from the upright edge between `b` and `c` where that is
rounded alike by a statement of its own. All the faces
one statement makes are of one name, and a word pairs faces of two, so `rims round rims` pairs none.
Where the walls lean unequally the two rounds leave them at two heights, and between those the crease
is one round's with the other's wall: a pair to be named too (`foot round c`), or it is left sharp.
Where a flat's construction across a seam (`traced_beyond`) is refused, by its faces or by its
building, a round asked for whole is tried as the ball's (`piece::run`), the gate its judge. A run of
a whole smooth crease is then that crease's stretch first, before the piece across the seam is tried
again (#1771): built across the seam by the first asking and refused by the gate, it was built the
same by the second, and the crease's one roll never tried (a gusset's foot in its bend, its sides
leaning: `pressed_sheet::a_gusset_as_round_at_its_foot_as_it_claims_is_built`).
Gate: `round_onto_round::a_round_goes_on_down_between_two_rounds_to_a_point`; on sheets, the slow
`benchy::the_gunwales_rims_are_the_references`.

**Against the smooth surface** ([0.149], #422): `F.smooth` (`Member::Smooth`, `FaceRef::smooth`, read
with `surface`) is the faces named and every face going on from them tangent across a seam
(`BodyFaces::smooth`: an edge two faces bound whose outward normals are one at its middle), a side
of it or a distance from its surface the nearest patch's (`Reading::side`; `Reading::distance` of a
smooth surface). `Run`, `Fill`, `Flat` and `FlatFill` read each face's side, its ball's centres'
reach and its legs off it, the crease and the meeting off the faces themselves. **The lowering
table builds the section against the chain** (#422): it recognises a smooth reference as its face
(`recognise::same`, `side_of`: what a region rounds is its own faces' edge) and reads the chain
where the section reaches it (`lowering::seams_beside`): a seam where the face goes on tangent
into another, running beside the edge — sharing no vertex with it — that the section's footprint
on the face lands past (a flat's leg, where a ball touches it: `lowering::footprint`, Newton's
steps in the plane square to the edge at points along it). A seam beyond the footprint is none of
it (`rounds/spill.sv` with a boss of 19.5, its leg short of the seam: built as the ring alone), nor
is one the edge runs into at its end (a slot's side into its half circle: the table's own going on
into the next piece). **Nor is a seam between two pieces of one surface** (#952,
`BodyFaces::pieces`: faces going on across seams on the same surface the same
way out, `BodyFaces::same_surface` — the kernel's `ssi::same` at the boundary's tolerance, the rule
a ball's sides are read by, [sets.md](sets.md)): a plate's top in the pieces a union of its operands
leaves it, each named by its own operand, is one plane to the section, which stands against the
surface and not the names of its faces. Its footprint is read off the pieces together
(`lowering::off_pieces`),
the seams it reaches are those where they go on into another surface, and a chain's next face,
where it lands and what lies past it are read the same way (`piece::onto`, `piece::next_face`).
A lobed flange drawn as a disc, a sector and lobes unioned, its upright edges rounded and its top
rim rounded over them, had each lobe's ring refused as reaching a seam that runs only part of
its edge — the arc where the disc's piece of the top begins — and a rib's straight run as
reaching one not along it; both are the rim over one top (`tests/rim_rounds.rs`:
`a_round_over_a_top_in_pieces_stands_against_one_plane`, to the closed form, and
`a_rim_over_a_plate_of_pieces_is_the_rim_over_one_top`, to the union taken the other way round,
whose piece of the top is reached nowhere past, to 1e-9). The section against a chain is the one
against whichever face of it is nearest: a round's ball touches the face its offset meets the
other face's in, and changes face where it touches the seam; a flat is each face's own sum of
distances with the other face, and changes face where it crosses the seam's normal surface —
there a point's distance from either face is its distance from the seam, so the two are one set:
- **along a straight edge beside a seam along it, or round a circle beside a seam about its axis**
  (`lowering::chain`, `piece::seam_along`, `seam_round`): in the section the corner of the other
  face's trace and a chain of the face's own trace to the seam and each next face's from its seam
  (lines and circles, up to four past the edge's own, `piece::CHAIN`, each found where the last
  one's footprint lands past another seam, `piece::onto`); the ball against the piece whose touch
  lies on it, the flat a line between lines else a conic's arc over each piece in turn
  (`corners::sum_between`; two circles with unequal legs a Cartesian oval, refused), changing
  piece on the chain's normal at each seam it crosses. Swept or turned like any section: the strips
  on the chain's side split at the body's seams, the flat in pieces, the one over the face's own
  surface what the table built before (`rounds/ledge.sv`, a rib beside a block's rounded rim; a
  boss centred on a rounded disc; a rib on a top going on through a round into a slope).
- **round a circle beside a seam not about its axis** (a boss near a plate's rounded rim,
  `rounds/spill.sv`; `piece::beyond`: the face a plane going on into a torus about its normal): a
  flat's ring kept within the seam's normal surface — the cylinder through the seam along the
  plane's normal (its `Kept`) — and beyond it the flat against the torus, sectioned in the
  half-planes through the ring's axis — the planes square to its circle, the face's meeting with
  the wall — between where the leg on the plane crosses the seam, fitted
  (`brep::spill::flat_beyond`): a lens of the torus's strip, the fitted flat and the cap on the
  normal cylinder, glued to the ring there. A round's ring a stretch between where its ball's touch
  crosses the seam, and between them the ball rolled against the torus — its centre where the
  wall's offset meets the torus's, its canal fitted — a piece of the canal, the plane's strip to
  the seam, the torus's lens, the wall's strip and a cap at each end in the plane of the ball's
  arc, glued to the stretch at both (`brep::spill::round_beyond`).
- **along an edge no line or coaxial circle carries** (a boss up through a slope near its rounded
  edge; `piece::traced_beyond`: the face a plane going on into a cylinder along a straight seam or a
  torus about its normal): a flat cut along the run (`fillet::flat_along`) kept short of the seam's
  normal surface — the plane through a straight seam along the face's normal (`Rolled::kept`) — and
  the flat beyond it sectioned square to the run between where the leg crosses the seam, found by
  bisecting the footprint along the run; a round's ball rolled along the run
  (`fillet::roll_across`, its band let cross the tangent seam) with the stretch between the planes
  of its arc where it touches the seam cut away (`Rolled::wedge`), and the ball rolled against the
  next face there, glued at both.
- **along a straight edge beside a seam along it into a face no line along the edge turns about**
  (#962, fixture 126's feet: a foot or a rib standing against a drafted side by its rounded corner,
  the side's plane going on into the corner's cone along a generator, its side drawn to — or a
  little short of — the tangent line the drawing dimensions; `piece::along_beyond`,
  `Piece::Along`): in the plane every distance is the same along the edge, so the section reaches
  across the seam the edge's whole length or nowhere, and the piece beyond runs the whole of it
  (`Beyond::run`). A round's ball touches the next face past the seam's normal plane all the way:
  the piece is that ball rolled against it, the plane's strip from the edge to the seam and the
  next face's from the seam to the touch, its caps in the planes of the ball's arc
  (`spill::round_beyond`). A flat changes face on the seam's normal plane all the way: the edge's
  own run, the corner of its two faces, kept within that plane, and beyond it a tube of the next
  face's strip, the flat fitted and the normal plane, capped square to the edge
  (`spill::flat_beyond`), glued to the run there (`Partner::Run`, #423). Either is carried past
  the edge's ends until its whole section lies past each plane the run ends on there and square to
  the edge where it is carried to, as a run's prism is, and cut off by them (`spill::carried_past`;
  a plane where an edge a run-out goes along ends cuts it without carrying it): the casting's
  floor, the foot's top, a pocket's floor turning back over a side leaning in, which ends it
  square (#952). `rounds/foot.sv`; `tests/composed_rounds.rs`: the foot's fill, rounded 5 and 2.5
  with its side 2 short of the seam and rounded 5 with it 3.7 µm short, mirrored and turned to the
  other corner and side, against a quadrature of `std.rounds.Fill`'s words to 1e-6, chamfered to
  `FlatFill`'s to 1e-8; a pocket's rim rounded and chamfered within the casting, its floor ending
  it square, to the same bars; the foot rounded all round, its other edges' prisms in closed form,
  to 1e-6; a ball short of the seam the side's prism, to 1e-9.
- **along a straight edge beside a seam crossing its footprint aslant** (#994, fixture 126: a foot
  standing upright against a drafted side, whose plane goes on into its corner's cone along a
  generator the foot's edge is not along; or a foot leaning against an upright side going on into
  its corner's cylinder; `piece::seam_beside`, `piece::aslant_pieces`): in the face's plane the
  ball's touch runs along the edge in a line, so it crosses the seam once, where its side of the
  seam's normal plane changes — linear along the edge. Short of that section the ball touches
  the plane and the run's prism is the region's; past it the ball touches the next face, the
  piece beyond (`along_beyond` against the seam's own line); at it the touch is on the seam,
  where the next face's normal is the plane's, so the ball's centre runs along the edge and the
  plane of its arc is the section square to the edge: the run is cut off there and the piece
  beyond starts there (`Beyond::seamed`, `spill::round_beyond`: no strip of the next face at that
  cap, the touch its vertex on the seam), carried past the other end and cut off by the planes the
  run ends on, glued to the run on that section (`Piece::Along`'s run, `Partner::Run`). The
  crossing may lie past the end the run is carried from — then the piece beyond starts there,
  beyond that end's planes, which cut it, and there is no run — but not past the end the touch goes
  on past, within the stretch carried past it (refused). Where the edge's own line meets the seam
  within that carry (#1656: a rib whose end stands half a millimetre short of its wall's rounded
  corner), the piece is carried a quarter as far, and so on (`spill::round_beyond`), while its caps
  lie past the planes that cut it; an edge ending nearer the seam than its section leans over the end
  is refused by name ("comes back short of the seam"). Gates:
  `seam_aslant::a_round_whose_edge_ends_a_little_short_of_a_seam_is_built`,
  `seam_aslant::a_round_whose_section_leans_past_the_seam_is_refused_by_name`. The seam is read once
  (`piece::seam_beside`, its pieces one line, `seam_line`), and its crossing decides: at infinity
  — the line leaving the edge's section by no more over its length than a billionth of its place
  (`crosses_nowhere`) — the seam is along the edge, as above; where the crossing lies short of
  where the seam's pieces begin along the edge (a seam all but along it, crossed only off the
  body), the touch is past the seam wherever there is one and the piece beyond runs the edge's
  whole length as above, with a seam aslant (each cap's strip from where the seam
  crosses it; `round_beyond` refuses a cap carried past the end that finds the touch back short of
  the seam rather than build it inside out). Refused by name: a chamfer's flat (its run changes face
  along a plane crossing its section aslant: no construction yet), from a face no plane, and a
  piece beyond ending on a curved face. `tests/seam_aslant.rs`: the issue's foot (its side 4.4 to
  4.7 short of the seam) rounded 10 and 7 (past the seam all along) and 5.4 (crossing partway
  up), mirrored beside the other corner, and a notch of its shape cut 40 into the box through its
  height, the rim with the north side rounded 10 and 5.4 within the box, each against a quadrature
  of `std.rounds.Fill`'s or `Run`'s words to 1e-6; a foot drafted 10° against an upright box, its
  touch crossing a cylinder's seam partway up (8) and before its foot (14), to the same bar; R4
  on either, short of the seam, the prism's closed form to 1e-9; the foot chamfered 6 refused by
  name.

`brep::spill` has **one section model** (#425): every piece beyond is read along the meeting of
the face it stands on and the wall, in the planes square to it — a ring's circle a meeting like
any other, whose square planes are the half-planes through its axis, a straight edge's whole
length (#962) the same line between other ends. Its edges are the meetings
`ssi::intersect` gives in closed form wherever it gives one through their ends (a ring's crease
its circle, a slope's an ellipse; a round cap's edge down the wall a line where its plane holds a
cylinder's or a cone's axis, an ellipse where it cuts a cylinder aslant, a circle on a sphere),
fitted only where the meeting must be traced; the seam is the circle or the line it is.
A `Beyond` says by its type which it is (#426, in both layers, `spill::Across`): a chamfer's
`Flat` — its legs and the seam's normal surface (`split`) it starts at, its signed distance
negative on the edge's side — or a round's `Round` — its radius, nothing else; `size()` reads it.
The ring off the seam's axis and the traced run classify the chain once between them
(`piece::chain_seam`: the plane's normal, the face beyond, the seam and its normal surface) and
build their piece with one constructor (`piece::beyond_of`), the legs on the chain from the wall
first whichever face of the edge's the chain's is.
`spill.sv`'s STEP is a cone, one fitted flat, and the plate's and the boss's faces. `assemble`
glues a piece beyond to the ring whose own axis puts its section where the ball touches the seam
(a round) or that is kept short of its `split` (a flat), else to a rolled run, until #423 pairs
them where they are made.

The recipe's `"beyond"` (after the rolled runs in a lowered node's joins): the edge it runs
`"along"` (the `"face"` it stands on, meeting the wall in that edge), `"toward"`, the
`"chain"`'s face and the `"wall"` with their `"sides"`, the `"seam"` (a circle or a line), a flat's
`"legs"` and `"split"` surface or a round's `"radius"` alone (which of the two is read by the key),
and the `"ends"` — along the whole length of an edge (#962) the edge's ends, with the half-spaces
its `"run"` is kept within there, `"at"` and `"normal"` as a prism's `"within"`; a rolled run's
`"kept"` and `"wedge"`; all
written through the node's `Writer`, so `cad::recipe_about` carries them. **A piece beyond is held
by the piece it is made with** (#423: `Ring::beyond`, `Rolled::beyond`, the run of
`Piece::Along`), never a `Piece` of its own: `assemble` keeps it with its partner, drops it with
its partner where another region names the same edge (two regions naming one edge in either order
still make one pair, as `canonical` needs), and copies that join — no rule of geometry pairs them,
so two runs kept short of one seam's normal surface are each glued to their own.  A round's piece
the whole length of an edge (#962) has no partner: it is all the region is there, kept once
however many regions name the edge (`Beyond::same`). `boolean::glued` glues on
a curved face too, an edge matched by a point of it on the other's (a traced meeting and a fitted
one). It is symmetric in its two pieces (#424): the shared faces' boundaries are paired run by run
between the vertices both have, each side's edges lying along the other's, and each side cut where
the other has a vertex within a run, so either may hold an edge in pieces (a traced flat's or a
round's crossing cut where its closed net is seamed) and the pieces are glued in either order
(`solids_sharing_a_face_cut_differently_are_glued_either_way`). So `traced_beyond` starts its piece
at the run's first edge's middle, as a run with no seam beyond it does, and nothing steers where
its seam falls. **Refused by name** (`piece::spilled`: "its section reaches across the seam where a face
goes on tangent into another …", the field reading the region): on both sides of its edge; into
more than one face; a curved seam beside a straight edge;
beside two seams; beside a seam running only part of its edge; past a face it goes on into across
an edge no seam, or a chain of more than four; round a circle beside a chain whose further seam is
not about its axis; for a piece beyond (`chain_seam`, a ring's and a traced run's alike) from a face
no plane, into a face no cylinder along a straight seam nor torus about the plane's normal, or
beside a wall neither a plane, a cylinder, a cone nor a sphere; off the seam's axis, round a stretch
of a circle, where the edge or the wall's strip crosses the seam's normal surface or the leg
crosses no seam; along a traced edge, where the run crosses the seam's normal surface or its
footprint crosses the seam other than twice, where the kernel's own ball rolled over the seam does
not stand in for the round either (a rounded rib's foot whose ball is on its top's round to the end
the rib's low face cuts it off at does: #1873, `rib_foot`); beside a seam along a straight edge into a face no
line along the edge turns about (#962), past that face (a chain of more than one face into it),
from a face no plane, beside or into a face neither a plane, a cylinder, a cone nor a sphere, or
where its run ends on a curved face. The gate holds every one to the
field as ever. **A fill whose edge ends where one side stands out over the other** — a boss stood on
the far face, its foot out past the seam into the rim's round, its underside hanging clear of it — has
nothing to end on: the gap closes to nothing at the edge's end. Where no construction of it stands,
that is what its refusal says, the faces named (`BodyFaces::hangs_over`, `lowering::hung_over`;
`composed_rounds::a_foot_hanging_over_a_round_is_refused_by_name`). `tests/composed_rounds.rs` is the gate (each against a closed form or a quadrature
of the set's own words: `spill.sv` at every boss radius from 21 to 21.7, chamfered and rounded, to
1e-6, and its volume to the field's mesh within the mesh's own stand-off; the straight, coaxial and
three-face chains to 1e-9; the traced flat to 1e-8 and the traced round to 1e-6; two bosses up
through one slope, each chamfered over its round, to 1e-8), `tests/brep.rs` the strip across a
tangent seam unioned into its body (the kernel's touch across a tangent edge, before the lowering
relied on it). `fillet_oracle` holds none of these yet: whether OCCT's fillet
overflowing onto a tangent face reads them as `std.rounds` does is open. A region of a body's faces the planes do not close is
supported by the bodies it reads grown by `SUPPORT_REACH` of its longest length
(`region::general`), so a fill the table refused is meshed. The field's composition of an operand
rounded by a cut would read a sheet of nothing where the cut's face lies on the face it rounds,
and a fill whose flat crosses that sheet ends a feature curve on another the mesher cannot keep
apart (`delaunay::refine::protect`), so **an operand built exactly is read by its own boundary**
(#419, [fields.md](fields.md)): a boss on a plate drawn in a plane of its own, its chamfer onto
the plate's rim round, meshes (`tests/composed_rounds.rs`, the user's part at boss radii 21 to
21.7, all but one in the slow tier).

**On a body built on swept material** (#904 C9): a body whose stock is a gear is the kernel's
Booleans over that stock (`export::combine`), and its rounds are taken as a static body's are: a
region that holds nowhere is no operand (`region::nowhere`: the fill beside a convex edge, which
every chamfer states with its cut and which was built, and refused), and what reads the body's faces acts after the
rest (`faces::stratum`), each built over the body the rest made (`cad::recipe_over`: a rolled piece
needs it to roll against) and the regions of one statement as one, as a static body's recipe has them
(`cad::lumped`). **An edge along one face of a sheet cut into several** (a tooth's end: its flank goes
on into the root's round as one fitted sheet) is a stretch of the kernel's run, which is along the whole
sheet (`fillet::ring`): the run cut square to the edge at each end where the sheet goes on
(`fillet::sheet_run` says where the sheet's own run ends; `piece::stretch`, `recipe::Whole`), as a run
along one arc of a smooth chain ends at its seam. So too an edge along one piece of a surface left in
pieces, where its run is traced (a post out of a drum of two flush lengths, a leaning one on a plate
of two blocks: `round_lowering::a_round_on_a_curved_side_in_pieces_is_the_round_on_it_whole`).
Stretches that are all of their run are it uncut (`assemble::creases`): a tooth space chamfered all
round is one flat. Gate: `rounds_on_swept.rs`.
**A round of an edge a sweep cuts in the body itself is laid on the body the sweep has cut** (#1979,
`export::rounds_the_cut`, `on_the_cut`): what reads a face the cut makes acts after it, on the stratum
without the rounds, as on a body standing on it. Built into the blank before the cut, it was a run along
an edge the blank has not, cut down to nothing, and no one was told; such a run is refused by name now
(`recipe::run_rolled`). A round of the blank's own edges is the blank's, cut with it. The page builds such
a body whole, not by its sectors. Gate: `flush_cutters.rs`.
**A chamfer whose leg is longer than the radius a face bends by along the edge is not built**: the flat has
a crease along the evolute, which one net follows only by halving (a tooth space's flank starts at a
radius of 0.15, and a chamfer of 0.3 misses by 7.3e-6 at the fit's most places, where 0.1 is within 3e-8).
A ball so large jumps from one contact to another there, and where its fit is halved into the jump the
knots heap at one place: the round is built and its STEP file refused, for those knots (#1979, not mended).
**Two pieces meeting at a seam end in one plane, the crease's own** (#1874, `BodyFaces::run_cuts`): a
traced edge's tangent is the crease's only to its fit, so where a run's edge at its end is none a
section is carried along (`BodyFaces::carried`) and the crease goes on along one that is, a line's
prism or a circle's ring ending square to it exactly, the stretch is cut square to that edge and not
to its own. Cut to its own, a rib's foot filled along a first fillet's fitted face stood 1.35e-6 of a
radian off the ring round the drum it goes on into, and a strip of the rib 4.036 nm wide lay between
the two caps (`foot_fillets::a_foot_fillet_goes_on_from_a_fillets_face_onto_the_drum_in_one_plane`),
and at a radius of 1 the solid touched itself (#1872,
`round_lowering::a_foot_over_a_drum_and_the_fillet_beside_it_is_built`).

**Rounds built exactly: the lowering table** (#194, #183 L7, `solid::lowering`): a region over a
body's faces is recognised by its terms' shapes (`recognised`: two or three `FaceSide`s alike, an
`Angle` gate per pair at a half turn, the common-part-against-meeting sum (the meeting cut or not
where its edge ends, `meeting_of`: std's is, #195), an `Ends` per pair, and
one bound saying the section — a ball's `centres` set or a flat's sum), **never by a word's name**
(`by_hand.sv`'s own `Rolled` is built by the same entry), read off the stratum (`faces::cached`,
`BodyFaces::plane`/`cylinder`/`segment`/`circle`/`coaxial`/`normal`) into **pieces**, one per edge
where a face reference names a face in pieces (`run`: every edge between the two groups, each kept
within the whole run's ends, as the field reads them): `Run` (the section along a straight edge
between planes, or a plane and a cylinder, or two cylinders, about lines along it — the section's
`Trace`s lines and circles, the ball where their offsets meet (`twin.sv`), a chamfer's flat beside
a circle the conic its sum of distances makes (the section read as a meridian's corner,
`Corner2`, its round and its flat by the meridian's own rule: `chain::cut_chain` with no seam,
the ball's arc `brep::corners::arc_between` and the flat `corners::sum_between`, which
`corners::ball`/`sum` call too — **one section builder** for every run and ring, with a chain or
without, and one chain walk, `piece::chain_from`, #427;
`Stroke::Conic`, a rational quadratic profile edge: an extrusion face; turned in a ring, a
revolution's; between two circles a Cartesian oval, refused) — carried on past each end until the plane faces it
ends on cut it off (#195's meaning: a square one is the prism's end, one at a slant a half-space it
is kept within, `Run::within`, the recipe's `"within"` as a point and a normal; a run-out); a
cylinder or a sphere it ends on carried into until every line of its section's hull has crossed
it, and kept within or outside that solid — **and where some line passes it by**, a pin through
the crease or a bore breaking out of a case's skin in front of a boss's end (#904 A8), the run on
the far side of it along the same line, between the same faces, ending on it alone too, the two
are one run over both and the gap, kept outside its surface (`piece::across_cuts`): what the field
reads, each point within the ends of the run nearest it and both runs' ends one surface; ends on
two faces (a short slot along the crease, a round end each) still refused, `a run its curved end
does not cut off` (`round_lowering::a_run_a_pin_cuts_across_is_one_run_kept_outside_it`, the closed
form to 1e-9; `a_round_between_cylinders_on_skew_axes_is_built`); where several faces meet the run's end (two chamfers
before it mitred there), carried on until its whole section lies past one and the same of their
cuts (`fillet::Trim::past`) — each point past some cut is not past the region all of them keep, and
the run took too little off (`brep_offset::edges_chamfered_one_after_another_mitre_at_their_corners`) (#218, `Run::kept`, `Kept` over a `Surf`, the recipe's
`"kept"` read by `recipe::surface_of` and built by `build::kept_by_solid`; one `ends_at` sorts a
piece's ends: `post.sv`, a D's flat, a quarter ball); a face along the edge or
another curved end refused, `unbuilt`), `Ring` (a circle where a
plane meets a coaxial cylinder or cone: the section in the meridian at its start turned through its
angle, `Ring::angle`; a sphere centred on the axis is a circle in the meridian (`Trace::Circle`,
`knob.sv`'s neck); a stretch ends at seams, at planes through the axis at its ends' meridians,
or at a plane not through it — carried on round until its whole section has crossed it (each
point's first crossing a sinusoid's rising root, `first_over` — a point on the plane at the
stretch's end rising there at once, never a turn on, #948), and kept within it, #218: a D's rim
at its flat — or at a cylinder or a sphere it runs into, carried a
quarter of the way through what its section's points spend in that solid and kept on its side,
`Kept`: the twin bar's rim; and in either case no further than the meridian halfway to where its
circle comes back within the faces it ends on, square there whatever of its section they leave,
"Where a run's end does not cut its section off" below), a run and a stretch going on from one
another **glued** at their shared section (a face going on tangent across a seam is no end,
`BodyFaces::tangent_at`, the field's and the lowering's one rule), and so two stretches going on
from one another across a seam between arcs (#574, `assemble::same_section`: one's turn ending in
the section the other's starts in, the two cones or cylinders tangent along the seam's line) —
never unioned, for two tori tangent along that section's circle meet in nothing a trace can
follow, and their union was refused at some drafts and radii and not at others (`rounds/notch.sv`,
a drafted dog-bone notched in each waist, its far rim eight stretches: the closed form's volume to
1e-9 at every draft and radius the issue found refused),
`Corner` (`corner_at` each vertex three faces share, planes or a cylinder or a sphere among
them, #218: the ball `r` from each surface, a 3×3 solve on the tangent planes then Newton's steps
on the signed distances, `roots::newton_onto` — none for planes; the vertex within its normal
cone; the cell less the ball, `fillet::corner_among` over the faces' surfaces, `Corner::faces`,
the recipe's corner `"faces"`, `fillet::corner` its three-plane case; plus each edge's run or
ring stretch, cut short at its section even where it ran out past a slanted end, a ring's
stretch turned only to the corner's meridian, glued there: `dshaft.sv`), `Rolled` (along an edge no line or coaxial circle carries — a tee's crotch, a bore's rim, a
run-out across a slope: the ball rolled along the whole run, `brep::fillet::roll`, its canal
fitted (a cylinder, exact, where both faces are planes: [brep.md](brep.md)), carried past an end
and cut off there (`fillet::end_at`'s `Cut`s: the plane, a curved end's solid, or — where a face
goes on tangent across a seam into another piece's — the section
that piece ends at, refused where the ball crosses the seam elsewhere, `seam_aligned`:
`bullnose.sv` — but where both faces go on tangent across their seams, the ball rolled on across
them, and where its crease closes or a face cuts it off, the crease rolled whole, below); one per run of the region (`BodyFaces::runs`), winding round both faces or not,
cut short at a corner's section (the plane of the ball's arc) and glued there (`frustum.sv`); a
flat the same with a line for the arc, `fillet::flat_along` (`crotch.sv`); `Beyond` (#422: a ring's
or a traced run's section past a seam's normal surface, against the chain's next face, glued to the
edge's own piece there — "Against the smooth surface" above); the recipe's
`"rolled"` rolled against
the body's stratum, from the `"stratum"` terms `cad.rs` writes beside it, the gate's
against `BodyFaces::brep` brought back by `BodyFaces::back`); no pieces where the faces never meet
or an edge turns the other way. **A ball rolled on across seams** (#1065's second item,
`fillet::roll_on`, asked through `fillet::rolls_on` by `piece::rolled_on`): where a run's faces
both go on tangent into other faces at its vertex — a drafted cross rounded all over, its inside
crease running from the walls up into the crease between the top rounds — and the ball crosses a
side's seam in another section than the crease's vertex (where `seam_aligned` refuses an end), the
crease is walked on across each such vertex, along the one edge between the faces going on from
each side, to where the two sides turn tangent to one another and it comes to nothing; the spine is
the offsets' meeting stretch by stretch, each side changing face where its *contact* crosses that
side's seam (not at the vertex), a knot of the net's degree there (`canal_fitted`'s breaks); the
canal closes on a point at both ends; and the piece's faces are the canal, a strip of each side's
faces between the crease's links and the seams, and the crease. **One piece, whichever run asks
it**: the crease is walked from its end of the lesser vertex, its side of the lesser face first, so
each region of the crease (the walls', the top rounds', the bottom rounds' — `std.rounds` makes one
per pair of faces) rolls the one canal, cut square to its run where its crease goes on
(`Rolled::cuts`), and the regions' pieces meet on one surface. The Booleans are given the canal's
contacts on each analytic side and its touch with each face it closes against at an end
(`topo::Given`). **A crease cut off by a face at an end, or closing round a loop** (#1154 item
2: a block slanted along a leaning axis, its rim going on across every corner; a boss's root
off a tangent seam) is the region's second reading: its own pieces first, as above, and only
where those are refused — by the lowering or by the gate — the region lowered again with each run
along such a crease its stretch of it (`piece::build`'s `whole`, `Rolled::whole`, the recipe's
`Whole` built by `fillet::roll_whole`) — **but a crease closing round a loop is read so at once**,
where each edge's own piece stands (a ball wider than a corner's arc is still refused by that
corner): two runs' own pieces end in the sections at the vertex they share, each a hair from the
other's where the contact has not reached the seam yet, and pass their gates apart while the body's
union of them is refused (the 3DBenchy's eaves, round walls whose corners lean, 1.5e-4 apart).  The
stretch is what of the one canal lies within the box its run's edges
stand in, grown by the piece's reach — at the crease's cut end on to the canal's cap, the round a
shallow cut leaves standing past the vertex being the run's — cut square at its ends but the
crease's (a loop comes back past the planes a run is cut at), and gated as any lowering.  Past an
end a face cuts the crease off at, the ball rolls on against each side's smooth surface as the field's `a.smooth` reads it,
crossing a seam onward onto the face beyond wherever its contact does (the kernel's "Past a cut end,
a smooth crease's ball rolls on against the faces its contacts go on into"): Benchy's band, its ramp
cut off by a carrier's cylinder at 2–4° a millimetre short of its knuckle into the bow, the field
reading the knuckle past the cut and the ramp's plane run on reading 0.1 off it.  So too a run a face
cuts off at both its ends, going on across no seam (the kernel's `fillet::rolls_cut`): a wall meeting
it at a few degrees, the run is the whole of its canal, carried on past each end.  And so one that
ends nowhere and crosses no seam, whose ball runs off its face across one (the kernel's
`fillet::rolls_over`): a boss's foot beside a plate's rounded edge, or touching its seam
(`round_lowering::a_root_beside_a_tangent_seam_is_rolled_over_it`, to 1e-5 of the root).  So too
where a line parting a side into pieces of one plane parts the crease in runs (a boss on a plate of two
flush blocks): the kernel reads the pieces as one face, each run is its stretch of the one crease, cut
at the line, and a run is asked whether the crease goes on past the line though no seam lies there
(`round_lowering::a_round_on_a_side_in_pieces_of_one_surface_is_the_round_on_it_whole`).  **Asked for
whole, a run whose own piece is refused is the kernel's rolled ball** where a face of it goes on
tangent into another nearer the edge than the ball touches it (a roof's underside between its rim
and the eaves' round: the ball goes on over the round, `brep::fillet::overrun`), or where a
free-form wall cuts it off.  **Stretches that are all of their crease are its one piece, uncut**
(`assemble::creases`): cut at each run's end and glued again, the round is a face a run, and a ball
rolled beside it that crosses from one to the next rolls on no one face.  **A straight run
whose own piece stands beside a stretch of the whole crease it goes on along is glued to it**
(#1980, `Whole::hands`, `lowering::assemble`): both cut where the kernel says the run's ball leaves
the run's faces (its "A straight run hands its ball on to its crease"), never unioned
(`incremental::a_round_along_a_round_is_one_answer_on_every_run` in the CLI's suite,
`handed_on::a_limb_rounded_along_its_knuckle_is_one_solid_wherever_it_stands`).  **Two stretches of
one whole crease meeting at a cut are glued there, not unioned** (`lowering::assemble`): cut from one
canal at one plane, their contact with a face both lie on crosses it a hair from the section, a
sliver to a union.  **A foot on a patch's rim that is no foot** — the surface's parameters ending
there, the point off the normal by ten tolerances — is past the patch, as a foot run on past the rim
would be (`BodyFaces`' reading of a point beside a face).  The gate of all three is the whole band,
its four walls' rims rounded against the section in four statements, its volume brep-bench's:
`benchy::the_bands_rounded_rims_are_the_references`.  **That refused
too, each run is rolled along itself alone** (`lowering::Rolls::Each`): the ball that touches the
eaves' round past the end of the seams the rim crosses goes on round the whole roof (`apart::beyond`),
which the arrangement refuses where the walls lean, and each run's own ball goes on over that round
as well (`benchy::the_cabins_roof_is_rounded_beside_its_eaves`).  Last, so that a rim is one roll all
round where it can be: some of its runs rolled so and some along themselves meet a hair off, forty
faces more (`round_lowering::a_roofs_rim_beside_its_eaves_is_one_roll_round_it`).  And that refused,
the first reading's refusal is said.  `rolled_on_seams::a_slanted_blocks_rim_rounded_round_its_loop_is_steiners`
and `a_slanted_blocks_half_rim_rounded_to_its_cut_is_steiners` (each to Steiner's formula for the
opening, 1e-7), `round_lowering::a_root_across_a_tangent_seam_is_rolled` (the boss off the seam,
`bullnose_root_at`'s quadrature to 1e-6) and
`round_onto_round::a_round_boss_across_a_convex_round_is_rolled` (off the round's axis, the field
the kernel's point by point). `round_onto_round::a_ball_between_drafted_walls_rolls_on_into_their_rounds`
(the kernel's: each canal `r` along its normal from a centre `r` from the cross, by the cores'
exact distance, to 1e-7) and, slow, `a_drafted_crosss_inside_corners_run_on_into_its_rounds`
(brep-bench's document: twelve faces, one canal a corner). **The gate**: the
pieces' B-rep held to the region's own field (`agreement`, by area; empty only where the field
reads empty), and holding what the field reads just inside each edge (`beside_edges`: a probe of
the boundary built sees nothing of a piece never built), before anything reads them. **What a
probe asks is a side, and no more is read than settles it** (`RegionField::side_bounds`,
`tests/region_signs.rs`): the terms in closed form first, then those read by a search, up to the
first that puts the point outside; and the search for a ball's nearest centre stops at any centre
found nearer than its radius (`SetDistance::distance_under`), which one is nearest changing nothing.
A body's constructions are built together, one to a core, as many as are remembered
(`lowering::ahead`): each reads nothing but its own node and the body it is on; those refused are then
built along their whole creases together, as each asked alone would be, and a refusal is remembered
as a construction is (`Gated::made`).  Their pieces are read off the body so too, each kept for the
region's own lowering to find (`Caches::pieces`), and the whole creases their runs are stretches of
are rolled first, each once (`recipe::creases_rolled`: built at once, runs of one would each roll it).
**It is built to the floor the body is** (`exact::floor`, the rounding of coordinates where the body
stands), so the piece a region is held to is the piece its body takes, found and not rolled again.  Memoised against the region's own terms and the stratum's `Arc`
(`Caches::lowering`; a key over `solid::reads` walks every round of the body), asked once a
recipe: by what the terms say and the numbers they read, each entity told by how many were met
before it and not by its index (`MemoKey::lowered`), so a pass of the elaboration that draws
another round's regions before these lowers none of them again
(`held_still::a_round_is_lowered_once_though_a_later_pass_draws_others_before_it`). The gate's construction — the pieces' B-rep and its mesh — is
remembered against the recipe node up to the order it lists things in (`lowering::gated`,
`canonical`; a rolled one's stratum by identity; `Caches::gated`, the latest few): `std.rounds`' words
state each edge and corner once (#415), but a word that does not — a document's own written
without `symmetric`, a round over faces drawn `in` a plane or riding a frame — makes a region for
each order of the faces it names, and `Corner(a, b, c)` and `Corner(b, a, c)` lower to one
construction, built and meshed once and held to each region's own field. `cad.rs` builds a body's lowered regions in one set as one recipe node, `"lowered"`
(`assemble`: each distinct piece once, a run cut short at a corner's section and **glued** there,
`boolean::glued`; two runs mirrored at a convex corner cut in the plane halving it and glued
there, below; the rest unioned — two runs crossing are a mitre), the first region standing for
the rest; a region lowered to nothing is no operand, nor material a `Through` cutter reads
(a convex edge's fill, `edit_rounds.rs`), in the recipe and in the field alike (#904 B7,
`extruded_fields::a_bore_through_a_chamfered_drum_reads_as_its_closed_form`); a body's face readers go in `"on_late"` /
`"cut_late"`, applied after `bound` (`faces::stratum`, the one split the field and the recipe
share; the native host applies them so too). `sweeps_among` sends a lowered region to the exact path. Kernel rules the stack found and
this needs (ported from #79–#110): edges along a face cut where they cross its edges
(`query::crossings_in`), touches read to second order (`ssi::touch_near`/`touch`,
`trace_beside`/`unseen_beside`), equal crossing cylinders' ellipses split where they cross
(`boolean::crossings_among`), `query::line_cylinder`, `Surface::offset`, a fitted edge read at its
own `tol`; a plane or a cylinder touching a cylinder along a line is one line, judged by the gap
(the half chord is its square root, #218), and a vertex an edge lying in a face makes on that
face's edge is on every face that edge bounds (a meeting of the face beside it may end there). `cad::recipe_about` (the app's exact solid, built about its own origin) writes a
lowered node's pieces, corners and balls about it with the rest: every node writer writes its points
through one `brep::recipe::Writer`, so no key can be left behind. Refused by the kernel, by name
(#218): a meeting that branches where two surfaces touch (`roll`), a fitted canal met tangent by
a cylinder (`runout.sv`'s lug rounded all over: ill-conditioned), and rounds of separate
statements touching along a line (no manifold file describes it). **The oracle** (#218's 8): `gcs-cli tests/fillet_oracle.rs` (OCCT) builds each rounds
example's body less its lowered regions, rounds the same edges by OCCT (`How`: its fillet or
chamfer, `solvent_cad_round`, `Session::round`, each edge the one through a point the pieces give;
a convex body rounded all over by its offsets, `solvent_cad_opened`; a chamfer beside a curved face,
where OCCT's chamfer is ruled between legs along the faces, by a loft through `std.rounds.Flat`'s
sections in closed form, `solvent_cad_loft`) and holds ours to it (volume 1e-9 where both are
analytic, 2e-5 where either fits a B-spline; face kinds alike, OCCT's B-spline standing only for an
analytic face of ours it fits). OCCT's fillet and offsets misread an edge along or ending on a
periodic surface's seam (`rail`, `post`, `frustum`): asked of the same solid with its seams turned
(`seams_turned`). `tests/round_lowering.rs` is the gate (every volume the closed form's to
1e-9, a rolled one #85's quadrature's to 1e-6: `slot.sv`, `pad.sv`, `rail.sv`, `knob.sv`,
`tee.sv`, `bore.sv`, `runout.sv`, `twin.sv`, `post.sv`, `dshaft.sv`, `groove.sv`, `bores.sv`,
`frustum.sv`, `crotch.sv`, `bullnose.sv`, `dome.sv`, `point.sv`).

**Where a run ends on a face all but along it** (#952, a cast bracket's side plate, its lug's
rim and its outline rounded). A face a run ends on is a half-space, read wherever the run's
region is, so four rules keep it to the end it stands at, each in `BodyFaces::end_faces`, which
the field (`conditions::ends`, through `end_sides`) and the lowering (`piece::ends_at`) both read
— and only where every edge of the set is one the lowering carries a section along
(`BodyFaces::carried`): a ball rolled along a traced run is cut by `fillet::end_at`'s own reading,
and the field reads that run's end faces by the same rule (#994, `BodyFaces::cutting`: the faces at
the end besides the run's sides, `fillet::others_at`, but those going on from a side, `1 − |n·m|`
within a billionth, `fillet::goes_on`; then `beyond_end`) — not by `faces::TANGENT`, a millionth on
`|n − m|`, which left a face turned between `1e-6` and `4.5e-5` rad an end in the field and a
seam gone on across in the kernel. A carried run's ends keep the body's reading (`TANGENT`).
What a run ends on is a face, or a plane square to an edge where its run ends on none
(`faces::EndBy`): where an edge a run-out goes along ends on none, and ([0.226], #962) a straight
run's own end where it ends on no face (its faces going on across seams there, or every face there
one it goes across) — a corner's edge read no further than it runs ("Where edges of both turns
meet at a vertex" above).
- **A face whose surface the run itself goes across is no face it ends on** (`ends_at`,
  `goes_across`: some point of the run's edges past the surface on the side that would keep it,
  by more than the boundary's tolerance — exactly for a plane against a line or an arc, at 64
  points otherwise). No side of it holds the run, and kept within the side the run sets out on
  the ring was cut to a lens it could not be glued to its other quarter by ("two pieces joined at a
  section share no face there"): a plate's side meeting a lug's rim at 1.77°, the arc dipping under
  the side's plane for 3.5° and coming back across it, or crossing the rim, its plane cutting the
  arc a second time across the disc. The run ends there square, as at a seam: the field's meeting
  goes on past that end, and the ring stops at its end's meridian.
- **Nor is a plane turning back over the run at a reflex corner of less than a right angle**
  (`ends_at`: the run outside it, and its outward normal along that of one of the run's faces it
  meets in an edge there — one meeting it at the vertex alone makes no corner with it, #996):
  kept off it, the run lost what of its section the plane reaches back over, `s / tan θ` from the corner at
  depth `s` in from its side — at 7.6° the round cut back along 15 of a side's 15.5, its cap meeting
  the next corner's round at its touch in a sliver 6 µm wide. What an end cuts is what lies past
  it, and past such a corner the plane cuts all of the run: it ends square there. At a right angle
  the plane is the square end; past one it cuts nothing alongside, and stays.
- **A run-out goes no further than the edge it runs out along** (`end_faces`'s ends read
  `Some(v)`): where the plane a run ends on at `v` makes a straight edge with one of the run's faces
  going on from `v` the way the run is carried, the faces that edge's run ends on at its far end, on
  the side it runs on — or the plane square to it there where it ends on none — are the run's too,
  but one the run goes across. Carried past a convex turn of 1.13° until its whole section had
  crossed the next side, a run went a hundred millimetres on along it and, past the corner where
  that side turns back in, cut a groove along its plane through the plate's top. The lowering
  carries a run no further for them (`piece::ends_beyond`): each is a cut it is kept within (a
  curved one where it reaches the prism or the ring at all). An edge that ends only where the face
  of the run's it bounds goes on tangent across a seam (`BodyFaces::seam_from`, #994: a floor's edge
  along a drafted side running on round the corner's cone) ends nothing: a seam is no edge, so
  nor is it the end of one, and no plane square to it there is the run's. Square there, a fill
  leaning toward the seam at its foot (a foot drafted against an upright side) was cut off at the
  seam's normal plane all the way up, the field and the piece beyond alike, short of what
  `std.rounds.Fill` says by its stretch on round the cylinder (`tests/seam_aslant.rs`).
- **Two runs mirrored at a convex corner meet in the plane halving it** (`assemble::mitred`):
  where two runs' edges, and no third's, end at one vertex no corner's ball stands at, each
  section reaching over the other's edge, and each run is the other's image in the plane halving
  the turn, each is cut in that plane and **glued** to the other there, not carried on and unioned —
  so long as what else each is kept within, its prism's other end included, is the other's too, or
  holds the section in that plane and every corner of what the other was carried over
  (`carried_over`: its prism past the plane within all it is kept in), so the union is the regions'
  as before. Unioned, a run carried a hundred millimetres along the other lay inside the other's
  piece, its round all but on the other's, and where the other was cut the two caps lay in one
  plane: the union left a tongue of a face 5 µm wide between the rounds.  **A side shorter than its
  two mitres has neither**: the planes halving its corners cross within its section, so its section
  in each is cut by the other and is no longer the neighbour's; both its corners are unioned, and
  the rounds either side of it meet past it (a block 5 wide rounded 3 all round its top, in a
  ridge; `shallow_ends::a_side_shorter_than_its_two_mitres_is_rounded`).
`tests/shallow_ends.rs` is the gate (the half disc's rim and the rim from a crossing, by Pappus;
a plate's rim round a polygon two of whose sides turn 1.13° beside a reflex corner, and one whose
side turns 7.6° back in, by the stack's mitre with each run square at a reflex corner; each to
1e-9 and exported with no sliver). Square at a reflex corner leaves the wedge between the two ends
unrounded; the ball turned about the corner's edge — a ring about that edge through the turn,
glued to both — is what fills it, and waits on a set that says it.

**A seam tangent to the drawing's numbers** (#962: a deck plate's stepped edge, a plate of twelve
lobes and waists, a hook's band). Where two faces meet tangent is one rule, the body's: their
outward normals one there to `faces::TANGENT`, a millionth (`BodyFaces::tangent_at`, `seam`), so no
edge, no end and no corner. The pieces going on from one another across such a seam — a run and a
ring's stretch, or two stretches — are one section there by the same reading
(`assemble::one_section`: their sections through the seam's point, each point of either within a
billionth of the construction's size, and four `TANGENT`s of its distance from that point, of the
other's), not only where their directions agree to a billionth. An author states numbers to five
or six places, and a seam is tangent to those alone: `rounds/step.sv`'s side leaves its lobe a
ten-millionth of a radian off the lobe's tangent, the lobe meets its arc of 5 half a millionth off.
There the body read no end and the assembly no one section, so the pieces were unioned, their caps
a millionth apart, and the Boolean could not classify them ("a piece of `end` (a plane) touches
`near` … along no face of either", naming the round's own construction planes); or two
stretches' caps through one seam, planes whose normals agree to the rounding of the arcs' centres
and not to `1e-12`, were never the one face the glue pairs ("two pieces joined at a section share
no face there"). Each join at a seam carries how far apart its two sections stand
(`Assembly::gaps`; the recipe's join `[i, j, gap]`), the glue reads them that far apart
(`recipe::chained`: eight tolerances and twice the gap) and measures the chain's edges once it is
whole, as at a rolled piece's fitted cap; and `boolean::glued` takes two plane faces as one
surface where each's corners lie within its tolerance of the other's plane. `std.rounds.Grown`
reads a vertex's faces by the same rule (`solid::grown`: two normals one to `TANGENT` are no
corner, so no ball's sector is cut at a seam; [sets.md](sets.md)). **A run ends where its smooth
chain ends** (#994, #962's 127: `BodyFaces::chain_ends`): a run that ends on no face at a seam,
where a face going on tangent from one of its own carries it on — an obround's half circle into its
flat side — goes on along the next edge of its smooth chain (the one edge there of the same turn, no
seam, between faces each its own or going on tangent from one of them there), and on, until the
chain ends on faces. Each of those whose solid the chain is kept out of (`kept_out_of`: a boss's
cylinder it stands outside, a hole's, a cone's or a ball's — the solid `BodyFaces::level` reads its
surface as, the side it is kept on away from the material's within it) is the run's too, on the same
side, read at the seam (`end_faces`' `Some(v)`): a round never goes into another body's material nor
into a hole, so a flush boss the run along the flat ends on, its wall reaching back over the
section where the flat runs tangent into the half circle, keeps the half circle's ring off it too —
in the field (`conditions::ends`, every end side of the region's run) and in the ring's piece,
kept outside that solid where it reaches the ring (`piece::ring_piece`'s seam end, `ends_beyond`),
so the run and the ring are cut alike at the section they are glued at and share its face
(`assemble::across` finds nothing reaching back). A half-space, or a solid the chain is kept
within, stays its own run's end alone: it reaches as far as its surface goes, round the chain and
back across it (a side 2e-6 off the lobe it leaves, whose plane cut the arc before the lobe, "…
reaches 2mm back over the section there"), and nor is a face some edge of the run or of the chain
between goes across (`goes_across`), nor one of the chain's own faces (`smooth`: a chain round a
loop comes back to the lobe the run goes on into the other way, where a side leaves that lobe at a
corner 2e-6 off its tangent — `rim_seams.rs`' nearly tangent corner). Before, the ring was its
region's whole, the boss reaching back over its section, and refused: "`part`'s round or chamfer
`taken`: its round goes on tangent from `outer.flange.s` into `outer.flange.al` across their seam at
[-384.62, -88.74, -131.5]mm, and `outer.boss.disc`, which its run along `outer.flange.s` ends on,
reaches 0.035mm back over the section there: … Move `outer.boss.disc` clear of the seam, or over
it". Now the boss at −339.17 (the fixture's own) and −341 builds, and so does a boss over the half
circle reaching back over the flat's section, a hole cut there, a square boss beside the seam, and a
boss whose wall crosses the rim exactly at the seam: each the plate less, at each depth under the
top, the band its section takes less what of the band the footprint holds, to 1e-9
(`tests/bosses_on_seams.rs`; `rim_seams.rs`' slid boss). **Another body's wall is an end however it
stands** (#994, `BodyFaces::another_body`): a face of a primitive other than every one of the run's
faces' (`FacePath::route`, none a round made) — a boss unioned on, a cutter's wall — that turns back
over the run at a reflex corner of less than a right angle is still the run's end, kept on its side,
where a side of the run's own body there is not (the run ending square, above); and a plane of
another body the smooth chain ends on is the run's beyond a seam as a solid it is kept out of is.
Ending square there, the run went on into the boss's material: a square boss turned 45° on the flat
side lost 96 mm³ to the round, turned 30° 90 mm³. Kept off its wall's plane it takes none; but the
plane is a half-space and goes on past the boss's corners, so where the section reaches past one
(the round of 10 past the 45° boss's side corners 8.74 in from the rim; the 30° boss's nearer
corner) the round is kept off the plane there too and leaves more than the boss does — 0.04 mm³ and
21 mm³ — never less. **Still the definition's, and wrong**: a plane the run's own edge goes across
is no end (`goes_across`), so a square boss over the seam not turned, its wall `x = −387` crossing
the half circle 1.4° off square while the half circle comes back across that plane at its far end,
ends the ring nowhere there but at the meridian through the vertex (`distance(p, crease) <=
distance(p, meeting)`), which leans into the boss: the body less `taken` loses the wedge between
wall and meridian, 1.149 mm³ at R10 — the field and the pieces alike, held to the integral of that
wedge to 1e-9 so it cannot move unseen (`a_wall_the_rings_own_edge_crosses_takes_the_bosss_wedge`);
turned 0.04 so the edge no longer crosses the plane, it is the band model's. What says each of
these rightly is the boss's own solid kept out of, as a cylinder is: an end condition outside a
polyhedron (the greatest of its faces' sides) in the field, and a piece cut by the boss's prism
in the recipe, which neither has yet. **The refusal that remains** (`lowering::back_over_said`)
is for a face reaching back over the section at a seam that the chain gone on across it is not
kept off: a half-space the half circle's own edge crosses (the 45° boss beside the seam: "…
`outer.boss.k3`, which its run along `outer.flange.s` ends on, reaches 2.7mm back over the
section there: … Move `outer.boss.k3` clear of the seam, or over it"), and a solid kept within (a
flat side 1 long ending at a corner on a convex arc of radius √5 of its own plate, whose cylinder
the half circle's section at the seam stands partly outside: "`plate.sm` … reaches 0.46mm back
… Move `plate.sm` clear of the seam, or over it"); and, in words of its own (`back_over_in`), a
face the run's own face runs on tangent into, which no one moves (the tapered band's disc,
`tapered_bands.rs`: "… A smaller round, or a longer `band.a3`, keeps `disc.eo` clear of the
seam", below). The face it names as reaching back is the one on the end's surface nearest the
seam's point — never a face the region rounds, which may lie on that surface and which no run of it
ends on (#996) — and the run's own face the one of the seam's two that face meets in an edge.
`tests/bosses_on_seams.rs` holds each. **A corner too nearly tangent to round** is
refused by name before any piece is built (`piece::nearly_tangent`): where a round's edge ends on a
curved face (a cylinder, a cone or a sphere, of radius `R` at the corner) meeting one of the edge's
own faces at a turn `θ` past `TANGENT` — a corner, no seam — the ball's surface, tangent to the
edge's face, meets the curved face at the corner and again `2R sin θ` on round it, where the face's
plane comes back across that surface. The kernel reads a point within its tolerance of two surfaces
meeting at `θ` as on their meeting as far as `ON_CURVE tol / sin θ` off it (`tolerant::on_meeting`),
so it tells the two meetings apart only where `sin² θ > ON_CURVE tol / R`, `tol` a billionth of the
body's diagonal: short of that its Booleans read one meeting for two ("a cylinder's pieces do not
close", a step's side turned `1e-5` off its lobe of 12, a teardrop whose tangent points are stated
to three places). Said by the two faces, the turn, the bound, the witness, and the remedy: state the
tangency (`a tangent b`, a chain's `-> tangent` joint) rather than coordinates rounded off it, or
make the corner wider than the bound — "`k3` and `k2` meet at a turn of 1e-05 rad at [0,
0.00012, 10]mm: not tangent, so their edge is a corner and no seam a round goes on across, and too
nearly tangent a corner for this kernel to round at 2mm against `k2`'s radius of 12mm …". The
bound is the kernel's: on the step, `2.9e-4` rad; at `3e-4` and `1e-3` the corner is built at
rounds of 2 and 5. A chamfer is refused in the same band by the same words, "too nearly tangent
a corner for this kernel to chamfer at 1.5mm against `k2`'s radius of 12mm …" (#994): its flat
crosses the edge's face, but its piece holds a strip of that face, which the curved face meets at
the corner and again `2R sin θ` on, the two meetings the kernel cannot tell apart — since the
arrangement reads two curves on one surface as crossing within its reach (`query::crossings_in`),
a drum's waist chamfered to lobes `2e-6` to `1e-4` rad off tangent was refused by the kernel's words
("a run cut off at a curved end: a shell of the arrangement is kept on one side of a cylinder"), or
built, as the drum was turned (`piece::nearly_tangent` over every section, `lobe_runs`'s
`a_chamfer_at_a_corner_too_nearly_tangent_is_said_by_its_faces`). A reflex corner of a line into a
concave arc (the step's arc of 8) is built.
Still refused otherwise: the same reflex corner at a round of 0.5 between `3e-4` and `1e-3` ("a
run cut off at a curved end: a shell of the arrangement …"), and a convex corner a few millionths
to a few hundredths of a radian off tangent by #962's item 3's refusals ("a stretch of a circle
its end does not cut off", "a run its curved end does not cut off"). **Not yet** (#994): on a drum
of lobes and waists a corner `1e-3` to `1e-2` rad off tangent — past the bound, short of where
`lobe_runs` builds it — is refused in the kernel's words, round and chamfer alike: a cylinder
crosses a round's torus ring nearly tangent there, and a lens `8e-6` mm across is left past the
seam. `tests/rim_seams.rs` is the gate (the step at every line length down to none and every radius
to past its concave arc's, plates of four, six and twelve alternating arcs, each stated to the
micron, mirrored and turned, round and chamfer, either cap; seams `1e-8` to `5e-7` off tangent;
`step.sv` as drawn, with the stack's mitre at the frame's corners; the boss slid along the rim
through the seam, built either side of the section and refused over it, by its faces; the step's
side turned `2e-6` to `2e-4` off its lobe refused by its faces, round and chamfer, and `5e-7`,
`3e-4` and `1e-3` built; each volume the closed form's to 1e-9, a boss's chord by quadrature, and
the plates grown 1 by Steiner's).

**Where a run's end does not cut its section off** (#962 item 3: a disc's rim chamfered past its
flats, a rim ending on another arc's face, a channel's fill broken by a hole). `std.rounds` says a
run is carried past its edge's end, cut off by the faces it ends on, and read against the meeting
— the faces' surfaces' meeting within those faces (`crease.ends`) — only where its nearest point
of that meeting is on the crease (`distance(p, crease) <= distance(p, meeting)`, the field's
`conditions::Rest`). So the run goes past its end no further than **halfway to where the meeting
comes back** within the faces it ends on: round a circle the meridian halfway across the gap to
where the circle is next within them all (`piece::resumed`: sampled at a 720th of a turn and
bisected, the gap itself where it never is — the crease's other end, so the two ends meet in the
middle and the ring is a whole turn — and nothing where the circle goes on within them at once);
along a line the plane square to it halfway across the chord the face it ends on cuts from the
line, where the line comes back out within them. The piece is turned or carried that far, square
there, and kept within (or outside) each face it ends on, whatever of its section that face
leaves: the set's own extent, not a construction's. Short of it, where every point of the section
has crossed a plane at that end (#218's `first_over`; each comes back within only past the
halfway meridian) or stays a quarter of the way into a curved face's solid, the piece stops there
as before — the same shape. Only where the set's edges are **one run**: in several (a crease a
slot cuts across) each point is read against the ends of the run nearest it (#881), the meeting
is no one curve within one set of faces, and a piece goes on only as far as each end cuts its
whole section off, refused by the old names where it does not (a short slot along the crease, a
round end each: `round_lowering::a_refused_rounds_piece_is_said_at_its_round`). A disc of 75 with four flats 74.5 out (#962's 149), its rim chamfered
1, was refused ("a stretch of a circle its end does not cut off"): the section's inner half never
reaches the flat. Each rim's stretch now turns to the meridian halfway to the next arc, kept
within its two flats, and two stretches carried to one meridian are one section there, glued; a
face both are kept within cuts their caps alike, so it is no face reaching back across a section
the two share (`Assembly::across` reads it of one alone). A disc of 20 whose far side a disc of
100 overhangs by 1, rounded deeper than 1 (#962's 125, "a stretch of a circle its curved end does
not cut off"), turns the smaller rim's ring all round, kept within the larger disc. A straight run
some of whose section's lines pass the curved face it ends on by is still joined to the run along
the same line beyond that face (`across_cuts`) where there is one — now **between the same
surfaces**, not the same faces: a trench under a channel's floor cuts the floor in two faces of
one plane, each named by the channel, and the two runs on either side were never one (#962's 133,
"a run its curved end does not cut off"); and where there is none, the run is carried to the
plane halfway across the chord (`run_piece`'s `halfway`), kept outside the face. A round asked of
one face of a smooth chain (#962's 125, a round of the R90 arc alone) ends square at the tangent
seam: no face ends it there, so the meeting is the arc's whole circle, and the crease is the
nearest of it only over the arc's own meridians — the set itself stops square, as the stretch
does. `tests/curved_ends.rs` is the gate (the disc with one, two and four flats, chamfered just
under, at and over the flat's depth and rounded, with a bore keyed four times, once and not at
all — a key whose arc turns past half round crossed by its side's plane, ending square — mirrored
and turned, either cap; the two discs in common, rounded under and just either side of the
overhang and well over it, mirrored, and chamfered, and in union; a drum of the two standing on a
flange, its foot filled; a pocket's floor-to-wall fill broken by a hole inside, on and beyond its
wall, at the pocket's end with no edge beyond, and across a trench under the floor, square-on and
skewed; #961's D post, its arc's rim rounded to the arc's own radius — the ball's centre on the
axis, so its ring's section never crosses the flat, carried round from both ends to the flat's
middle, a whole turn kept within it: the hemisphere the flat cuts, `224π/3` under the D's prism;
each volume the closed form's to 1e-9, the section left at each depth integrated by
Gauss–Legendre or tanh–sinh, the pocket's against the kernel's body without the fill). Refused by
the kernel yet, said where it stands: the round exactly as deep as the larger disc overhangs (the
round's torus touching that cylinder: "where a traced … meets a plane was not proved: its search
read more boxes than any search may"), and a chamfer past the overhang on some caps and depths,
the smaller disc's whole ring kept within the larger's cylinder unioned with the larger's ring
whose leg lies on that cylinder ("where a bspline … meets a cylinder was not proved").

**A piece cut off at a plane goes clear past it** (#962 item 4: an eye across an arm, its caps
flush with the arm's sides, filled to the arm's top and bottom; a channel's cutter rounded before
it is cut). A run carried past a plane it ends on at a slant was carried only until the last line
of its section crossed it, and a stretch of a ring turned only until the last point of its section
had (`first_over`): the plane then stood through the piece's end, turned from it by however far
the face was off square. A drawing states its numbers to five or six places, so a side is square
to an edge, or through a ring's axis, only to those — #962's 122 has an arm's side through a point
the solve leaves 0.8 µm off its other end's line across 67 mm, a turn of 1.2e-8 — and the piece
was cut along its own end by a plane a hundred-millionth of a millimetre off it, a sliver the
Boolean could not classify ("a run cut off at its end: a piece of `far` (a plane) touches `far` (a
plane) … along no face of either"; turned 1e-7, "a shell of the arrangement is kept on one side of
a plane (`far`) and dropped on another: two of its cells joined round an edge"), or, where the
turn was under a billionth of the run, left square with its cap that far off the face, which the
Boolean joining it to its body could not read ("a piece of the slot's `c0` (a plane) touches
`near` …"). Now a plane that cuts the piece at all — some line of its section crossing it short of the edge's
end or past it, to a part in 10¹² — is gone clear past: at least a thousandth of the section's
width past where it first meets it (`piece::clear_of`; a ring's stretch that far round in turns, no
further than halfway to where a point of its section comes back across it, `over_from`), so the
plane crosses the piece's sides and the cut end is the face's plane itself, exactly, at any slant.
No tolerance stands in for square: the set is cut where the face is. `tests/flush_ends.rs` is the
gate (an eye and a block boss flush with both sides, proud of both, flush with one, and — rounded
along the eye's cylinder or the boss's sides alone — 50 µm and half a millimetre short or proud,
the flush one their closed form's limit; round and chamfer, the eye's axis at the arm's middle and
off it; the eye and the block across the arm at a slant, kept between the sides' planes; a block
flush with the arm's end too; the arm's sides turned 1e-8 to 1e-3 of a radian; a slot open at both
sides, its rim rounded and its floor filled; its cutter rounded first, its ends square or turned
1e-8 to 1e-3, flush or proud; a half-round lug flush with a side, its centre 1e-8 to 0.1 off that
side either way; and #962's 122 as the issue reduced it, against the same drawing with its side
square: each volume the closed form's to 1e-9, each exported with no sliver). Refused by the
kernel yet, said where it stands, and not by the round: a boss's cap flush with a side only to the
drawing's numbers, the two planes crossing within the cap. The body's own union, unrounded, is
refused there — at a turn of 1e-8 it cannot read the two as one face ("a shell of the arrangement
is kept on one side of a plane (`s0`) and dropped on another", or "a piece of the eye's `far` (a
plane) touches the part's `s2` (a plane) … along no face of either"), and from 1e-7 to 1e-3 it
leaves strips of the top and the bottom nanometres to microns wide between the cap and the side,
which the export refuses ("`part` holds 4 faces thinner than the export's 10.000 µm"); a round
over the cap then fills the shelf the strip is ("the solid touches itself along a line").
`flush.rs` moves a face parallel to a plane onto it, not one turned from it: a cap turned from
the side by what the drawing's numbers leave is the next rule it needs. Rounded over its caps (`part.eye`, not `part.eye.eo`), a boss short of a side
meets the top in an edge of its own, filled however narrow the shelf it stands on: the set is not
continuous at flush there, as it is along the boss's sides.

**A face along a run is no face it ends on** (#962 item 4: a boss drawn standing on a part's top,
`from:` the top's height, and running past the part's side; #996 item 2: a flange standing on a
block that ends flush with its side or runs on past it; #996 item 4: a rib whose sloped edge starts
at a flange's end edge, the flange's end rounded into the slope). Where the boss overhangs the
side, its underside lies along the fill along the boss's sides, in the plane of the floor the fill
stands on; a ring's stretch round a disc boss so overhanging meets that underside too, a plane
square to its axis; where the rib's slope starts at the flange's edge, the flange's underside is a
face at each end of the round, in the plane the rounded edge itself lies in, meeting the rib's side
there in a concave edge. A face whose surface holds the run's edge at its end, or one back to back
there with a face of the run, their outward normals opposite (`BodyFaces::tangent_at` turned, the
seam's own test with one sign), meets the run's faces at the vertex alone or along the edge's own
line past it: it stands at no distance along the run, no side of it is the run's (the section of an
edge whose faces it splits lies on both), and it lies beyond the face the run does end on. **Holds
is one rule with one owner** (`BodyFaces::holds_edge`): no point of the edge past the surface either
way by more than the body's `past` (ten times its tolerance), read as `goes_across` reads a run
crossing a face — in closed form for a plane against a line (its two ends, `plane_holds`) or a
circle (its ends and the extremes of `side(centre) + r (a cos t + b sin t)`), the edge sampled at
65 points against any other surface. `BodyFaces::end_faces` reads such a face as no end at all, for
the field (`crease.ends`) and the lowering alike, and a run's piece reads the same rule of the
planes its ends give it (`piece::run_piece` skips a plane `plane_holds` says holds the run, no
other): the run ends on the faces that cross its edge (the part's side, the rib's side), or square
where there are none. Read as an end — kept within its half-space, the side the
run's own edge leaves ambiguous — it cut a convex run whole or along its length:
- a flange's underside rounded where a block under it crosses its corner's arc, the block's top
  beyond its side in the underside's plane, made the ring a piece of nothing ("a run cut off at its
  end: a piece of nothing cut off at a plane"; on a curved end, "… at a curved face", #994 §5);
- a block running on past the flange's side kept the side's run within its top and reached back
  over the corner's seam, refused naming the underside itself as the face its run ends on; a top
  falling from the side's foot cut the run along its length;
- the flange's end rounded into the rib's slope had only the flange's part of its section taken,
  the rib's left whole and touching the flange's material along a line at each end, which the
  export refused as a vertex of both turns where one round stood; an overhanging rib's fill was
  halved, silently. The run now ends square on the rib's side with its section whole: a cap of the
  section's part above the underside on the side's plane, where the flange goes on
  (`r²(cot(θ/2) − (π − θ)/2)` taken over the rib's width, `θ = 146.3°`: 0.105 mm³ of the issue's).

The side a block crosses the corner's rounded side below the flange at makes no corner with it: **a
plane turns back over a face of the run only where it meets that face in an edge** (`ends_at`'s
reflex rule, above), so the ring ends on the block's side, cut off by its plane where its section
reaches over the block. A boss sunk into the top had no such face and was built before.
`tests/flush_ends.rs` (the standing boss; the flange's rim where its bodies end flush or run on
past it, round and chamfer, each the closed form to 1e-9) and `tests/mixed_vertices.rs`
(`a_round_ending_where_a_rib_meets_a_flange_ends_square_on_the_ribs_side`: the slope 10° to 80°
off the end's plane and overhanging 30° and 60°, round and chamfer, R 1, 6 and 12, the rib flush
with the flange's side either way, mirrored, each the prism's closed form to 1e-9 and exported
whole) are the gate.
**No round or chamfer leaves the body touching itself alone** (#996 item 4,
`recipe::touching_alone`): where applying one of a body's late terms leaves it touching itself
along a line (the Boolean holds such a line twice, `Brep::unpinched`; read as the export reads it,
`Brep::self_touching_edges` to its tolerance and each edge's own — two edges one after the other
in one face's loop being that face's two sides, however thin, never a touch: a lune of two edges, as
files hold between tangent rounds, `brep::a_lunes_two_sides_do_not_touch`) that this term made, and no round
or chamfer applied before it made a face at that line, the line is between that one's material and
the body's own, which no reading of separate rounds against each other makes; it is refused there,
by the round's name and the line, before anything — a `--where`, a later Boolean or round, an
export — reads the body. Rounds whose materials meet so (#218, a vertex of both turns rounded in one
statement) are built still and said by the export at the vertex. **Whose line it is is read by
provenance**, never by where surfaces pass: the faces of the line's two edges, by the names the
recipe gives each operand's faces and the Booleans keep (`recipe::NAMED`) — this term's where one of
them is named as no face of the body before it is (a body touching itself already is the statement's
that made it so), an earlier late term's where one is named as a face of that term, or where the
line lies within or on that term's own solid (`Located::solid_place` at its middle): a cut whose
faces alone bound the line pinches what it takes between them, and what it pinches is a fill's
where the line stands in the fill (`conrod::a_rim_beside_a_filled_corner_is_refused_by_name`: a
pocket's rim rounded beside its corners' fills, said by the export). The check is a pass over the
result's edges after each late term, and asks only a line's own faces, and an earlier term's solid
only where they say nothing;
`tests/mixed_vertices.rs`
(`a_round_alone_touching_the_body_along_a_line_is_refused_by_its_name`: a plate's quarter taken by
a late term diagonal to one its own cut took, refused by the round's name and the line; the two
quarters taken by two late terms built, the line held twice) is the gate.


No face of #962's 122's eye lies along a run: its caps are in the side's planes,
square to the fills. **Two faces flush only to the drawing's numbers where a run ends** are named
where they cannot be built (`piece::flush_only`, `Run::flush`, carried into what the failure calls
the round, `cad.rs`): a boss's end drawn flush with a side the solve leaves turned 1e-8 from it
leaves a strip of the boss's underside half a nanometre wide that the body, under its tolerance,
reads as none, while the fill is cut exactly at the side — and the Boolean joining them could not
close the boss's wall half a nanometre past the fill's end: "`part`'s round or chamfer `filled`,
which ends where `arm.s0` and `boss.b0` are flush only to the drawing's numbers, turned 1.0e-8 of a
radian from one another at […]: a plane's pieces do not close". Since #994 the fill's end's corner,
a vertex on the boss's edge within the arrangement's reach of its end, is that end
(`tolerant::at_end`), and the round builds, its volume the closed form's; the naming stands for
what is still refused there. Turned 1e-7 to 1e-4 the body keeps the
strip (4.2 nm to 4.2 µm), which the export warns of with or without the round, and the round builds
beside it; at 1e-3 the strip is 42 µm and nothing is warned of. A boss short of the side by a hair,
rounded over its faces, leaves a strip of the top as wide as the hair between the side and its end's
fill, which is whole however narrow the shelf it stands on: the set's own, and the body's unrounded.
`tests/flush_ends.rs` holds the standing boss proud of one side, of both, flush with one and proud
of the other, flush with both, a hair (1 µm, 50 µm, 0.5 mm) short or proud along its sides alone
(the flush one their limit) and short over all its faces, at the part's corner flush with its side
and its end, round and chamfer; the side turned 1e-8 to 1e-3 either way, flush and 2 proud; and the
disc boss 3 and 5 past the side, its ring turned through `2π − 2 acos(e/ρ)`; each volume the closed
form's to 1e-9, each sliver the export warns of one the body has unrounded. It holds #996's flange
too (`the_issues_flange_is_rimmed_where_its_bodies_end_flush`, `a_flanges_rim_is_…`,
`a_flanges_other_rim_and_its_fills_into_a_flush_box_are_built`): the issue's rib and block flush
with the side, and a box under the plate crossing a corner's arc and ending mid-side, mirrored, over
a corner whole, its side through a corner's seam, ending mid-side at both ends, beside a rib in
either order of the unions, running on 10 past the side level or its top falling 1 from the side's
foot, over one corner and two; its underside's rim rounded 0.5, 1 and 2 and chamfered 1, the plate's
top rim, and the underside filled into the box's sides; each the closed form's to 1e-9 (the rim's
runs its stretches out of every box's plan, each ring's section turned through the arc's angles out
of them by Gauss–Legendre), exported with no sliver.

**A run whose edge runs out into a face flush with one of its own** (#994 item 2b, fixture 117: a
deck standing on a block, its side flush with the block's, its corner arc running tangent into that
side). The fill round the deck's foot runs round the arc to where it meets the flush side, and along
that side there is no edge: the deck's side and the block's are one plane. At that vertex the
block's side goes on tangent from the arc — their normals one there — but it meets the block's top
in a convex edge, so it carries no fill on: a face going on tangent from one of a run's faces ends
nothing only where it meets the other (or a face that one goes on into across a seam, a fill's cap
flush with a side) in an edge of the run's own turn, along which the round goes on, or is a piece of
the surface of the run's own face there (`BodyFaces::carries_on`; an obround's half circle after its
flat side, a floor two cuts leave in two pieces). Otherwise it is a face
the run ends on, and the set is cut off at it, kept within the block: the ring round the arc thins
to nothing at the side, each point of its section at `ρ` from the arc's axis turned through
`π/2 − acos(c/ρ)` (`c` the axis's distance from the side; `c = R` tangent, `c < R` the arc meeting
the side at an angle, which was built before and is the tangent's limit). Read past the arc's end
as no end, the field's fill hung a lip up to the ball's radius past the wall over air, and the gate
refused it ("its exact construction leaves out what the field reads beside its edge"). The deck's
side goes on into the block's across their flush seam (`dck.k3.smooth` holds `base.j3`), so two
readings of that chain are made right with it: its side is read by the face whose patch is nearest
the point, but where that is a point of the chain's rim — an edge to a face it does not hold, the
surface ending there — by the surface going on from the rim's ends: the nearest face of the chain at
either end of that edge whose surface's foot lies on it (`BodyFaces::nearest_face`: over the block's
top beside its rim the wall said within, and a fill ran along the wall's top edge in the air; where
none does, a hole a foot's union cuts in a casting's side, the nearest face's as before) — or, where
the face the rim is to stands between the point and that patch (the point past its surface one way,
the patch going off the rim the other), the nearest of the chain's faces that face bounds too whose
foot lies on it — gone round so only where it bounds that face nearer the point than any face not of
the chain does ([sets.md](sets.md): a clevis's bowed side bounds the eye 36 mm off), that face read
with the pieces of its surface it goes on into (#880: a flange's rim round ends in a face of its own
in the plane of the block's side, and stepped round alone it never led to the block's top, so
0.12 mm stood in the field over the last millimetre of the block's own round,
`rim_rounds::the_field_of_a_run_beside_a_turned_chain_is_the_round_to_its_end`) — and in that
face's plane as a point just past it where the region holds its point outside it, just within where
within (`nearest_face`'s `held`, from the region's own `in` and `not in` terms, `region::general`:
the chain's reading there is its limit from the side the region holds the point on — that face's
own term is nothing on its plane and decides nothing there, so the chain's must, and read from
neither side the gate's probes of a fill's leg along the band's side, which lie in that plane,
disagreed in four of `tests/tapered_bands.rs`' cases; a
band's side on a plate, #994 item 2d, below; a casting's floor its drafted side leans over stands
between nothing); and it is read face by face as one convex solid only where each face's patch lies
within every other's (`BodyFaces::bulging`: the arc's tangent planes carried down through the block
where its side stands flat, so no ball stood within the block's rim beside the deck). The mirrored
case is the block's top rim along the flush side rounded: its run ends on the deck's arc, kept
outside it, and nothing is cut from under the deck's foot — that arc tangent to the run's own face
is no corner, so `piece::nearly_tangent` does not refuse it. `tests/flush_decks.rs` is the gate (the
deck's corner square, an arc of 15, 2 and 1 tangent to the side and one of 15 meeting it at an
angle, its foot filled 2 and 1; the block's rim along the flush side rounded 2 and 1 against each
tangent arc and the square corner; each volume the closed form's to 1e-9 by Gauss–Legendre,
exported with no sliver). Still refused, by its faces: a chamfer at the deck's arc, whose flat's leg
from `b.smooth` is read from its patches (`distance(p, b.smooth)`), the block's side the nearer
beside its rim ("its flat, reaching 1.5mm from `dck.k3`, comes within 1.28mm of `base.j3`, which
`dck.k3` goes on into smoothly").

**What the ball rolled along the edge leaves, and no pocket a chain leaves elsewhere** (#994,
fixture 122's clevis: a band whose far side bows in under an eye standing out past it, the eye
blended into the band's floor by an R20 round, every edge of the floor rounded 1 or 2). A face's
smooth chain runs as far as its seams go — the floor on into the blend, the blend on into the eye —
and where it parts about a face not of it (the blend ended by the bowed side, the eye going on past
it) the material it bounds has a convex corner of its own that no ball within the chain reaches,
however far from the edge being rounded. `Run` and `Fill` read every point within both faces'
sides that no ball covers, within the run's ends and nearest the crease of the faces' meeting — a
straight edge between two planes, the floor's along the band's end 45 mm off, took the blend's end
for its own, and the construction, rightly, did not (the gate never probes there; the comparison
over the whole body found it, 8 to 10 points in 3600). Both now say also `distance(p, rolled) <=
distance(p, centres) + r`, `rolled` the centres of the ball touching both faces (the centres' own
terms and `c distance(<= r)` from each face, its nearest point sought from the nearest centre,
[sets.md](sets.md)): the
point's nearest rolled ball stands no more than a radius further off than its nearest ball of all.
Every point a rolled ball leaves has its nearest centre on that ball's spine (the difference
nothing), whatever the faces' angle, and a pocket elsewhere has the spine across the body
(`lowering`'s recogniser reads the term with the section's radius, `recognise::rolled_by`; the
construction is unchanged). `Corner` and `CornerFill` are not changed: their region is read about
their vertex. `tests/resting_touches.rs` holds the clevis bowed in 1, 3 and 6, rounded 1 and 2, and
a straight band whose eye stands 2 out past its side (the configuration alone: 8 and 10 points wrong
without `rolled`), field and kernel over the whole body. The centres' projection there also never
settled and the set was read as empty ([sets.md](sets.md), `conditions::nearest`). Still not the
kernel's, with nothing refused: where the eye's end lies within the band rather than past its side —
a straight band, the eye's end 5.8 inside it, rounded 2 (5 points of the 1294 read) — the fill
where the floor meets the eye's end and the run along the far side read pockets at the eye's end
whose nearest centre the projection does not find (a local nearest, the chain read through the eye's
cylinder at its end). The clevis bowed out 3 and rounded 1 is the kernel's over the whole body, and
held there (its field had a pad on the eye's end, off the floor bowed out past it, until #1907:
[sets.md](sets.md)). Refused: bowed out 3 and rounded 2, "disagrees with the field" at the far
side's run (23 of 800 probes, beside the eye's end, where the floor is narrower than the ball);
bowed out 1, "its ball, of radius 1mm, rolled against `part.plate.far` comes 0.242mm past
`part.blend.filled.round`" — read against the round's side carried past its patch beyond the eye's
end, where the floor runs on flat for less than a millimetre before the bowed side; whether the
shape has that ball is open.

**A band tapering to nothing on a plate** (#994 item 2d, fixture 142). A band unioned onto a plate's
face (or a disc's) thins to nothing at its ends, its top coming down onto the plate; the fill where
the band's side meets the plate runs along the side's foot and ends on the top, cut off there and
kept outside it (`crease.ends`): its section is clipped by the top progressively until nothing is
left. Where the top meets the plate at an angle (a circular segment, a wedge) that was built. Where
it runs on tangent into the plate (concave arcs off the plate up into a convex crown) the crease's
own line only touches the top's cylinder at the toe, so no chord is cut from it: the meeting comes
back at once and the run ends square at the toe, kept outside the cylinder — `run_piece`'s
`halfway` with the chord nothing (where the line's crossing is none or within the tolerance and it
stands square to the face's normal there, `faces::TANGENT`), which refused it before ("a run its
curved end does not cut off"); about a disc the ring's own `resumed` meridian already did. The
plate's smooth chain goes on tangent into the band's top (`plate.near.smooth` holds the foot arcs
and the crown). Read through its nearest face and face by face besides ([sets.md](sets.md),
`conditions::faces_apart`), no ball centre's reading carries the foot arc's tangent plane at the
crown past its seam, the crown bulging away from the ball — what a reading about the nearest face
with its bulging neighbours did, the foot arc bulging toward the air with the plate, and no centre
stood beside the band. Two readings at the chain's rim were wrong (`BodyFaces::nearest_face`):
beside the band, past the rim where its top meets its side, the top's side was read, within, where
the plate the side rises from is the surface; and in the side's own plane, where the gate probes a
round's leg, the face nearest — the top for a fill's leg, the disc beside the band for the band's
own top edge's — where the region holds its point outside the side (a fill) or within it (the band's
own round) and reads it just past or just within. On a disc the gate's refusal was #994's own, "its
exact construction leaves out what the field reads beside its edge", at a fill over the band's
height. A fill is built where the ball touches the band's side no higher than the seam its foot arc
meets its crown at; a larger one stood in the air over the crown inward of the seam, past where the
arc's cylinder keeps it off, and is refused by the side (#1915, below).
**The band's own top edge rounded is kept over the plate.** `Run`'s point is within both faces'
smooth sides, and the top's (`b.smooth`) goes on tangent into the plate, so without its ends the set
holds the plate's material under the toe; the crease ends at the toe on the plate — which goes on
tangent from the foot arc but meets the band's side in the other turn, so carries nothing on — and
is cut off there by it, `σ · side ≤ 0` for the plate wherever the run is (`crease.ends`, the run on
the plate's outside): nothing below the plate's face. Two readings of `end_faces` gave a cut on
square into the plate instead, field and construction agreeing on it: the side the run is run on was
read a step along the run's tangent, which at a toe the foot arc leaves tangent lies in the plate,
and read within it (now, there, at the curved edge's middle, where it bends away outside); and the
plate was taken as a plane turning back over the run at a reflex corner, `#952`'s rule — which holds
only where a patch of the run's faces reaches in behind the plane, not where they stand wholly on
its outside (`ends_at`'s `back`). A face going on tangent carries a round on only where it meets the
run's other face in an edge of the round's turn, never in the seam it goes on across (`carries_on`).
On the disc the top edge rounded under 0.95 is built, the crown's run whole and each foot arc's ring
kept outside the disc; over it the disc reaches back over the seam where a foot arc goes on into the
crown, the band standing only 0.86 off the disc there: refused by name, as #962 item 2's, but saying
what is true of a face the run's own face runs on into, which no one moves — "the seam stands 0.86mm
off `disc.eo`, nearer than the round's section reaches … A smaller round, or a longer `band.a3`,
keeps `disc.eo` clear of the seam" (`lowering::back_over_in`). At 1 the crown's own gate refused
before the name was reached ("disagrees with the field"): the field read the probe of the round's
leg, in the band's side's plane, by the disc beside the band. `tests/tapered_bands.rs` is the gate
(the tangent band in three proportions filleted 1, 3 and 8 against heights of 11 to 14, one side
and both; on a disc 2, 3 and 8 against 4.9; a segment and a wedge under and over their heights; the
top edge rounded 1 to 8 on the tangent band, the wedge's slope and the segment's arc under and over
their heights, and 0.5 and 0.9 on the disc; each volume the closed form's to 1e-9, exported with no
sliver; 1 and 2 on the disc refused by name).

**A round or a chamfer along one arc of a chain of tangent arcs** (#994 item 5, fixture 125: R5
along one lobe of a drum of convex lobes of 90 joined by concave waists, R3 along its bore's edge).
At the run's ends its wall goes on tangent into the next arc's, which meets the cap in an edge of
the run's own turn: it carries the run on (`BodyFaces::carries_on`), so the run ends on no face
there and no curved end is cut at all. What bounds it is the meeting alone (`distance(p, crease)
<= distance(p, meeting)`, the meeting the whole circle the cap and the arc's cylinder meet in):
past the meridian through the seam a point's nearest point of it is off the crease, so the
stretch ends square in that meridian — through both arcs' axes — and is the ring's sector
exactly, Pappus over the arc's angle, convex or concave, on the rim or on a bore's edge. This is
the abrupt end #962 saw at the waists, and it is the definition's own shape. `tests/lobe_runs.rs`
is the gate (a lobe alone and a waist alone, round 5 and 3 and chamfer 2, either cap, drums of
four and of six arcs stated to the micron, mirrored and turned; the same arcs as a bore's edge;
the whole rim and the whole bore as before; each volume the closed form's to 1e-9, two exported).
The fixture's "a run cut off at a curved end: a piece of nothing cut off at a curved face" was not
reproduced on any such drum, before #994's changes or after, nor on a run along a short arc (a
twentieth of the round's radius to three times it) between two arcs meeting it tangent or at
corners either way, or one of each: a cut at a curved end is asked only where a seam is a corner,
and there it removes a crescent of the run, not nothing. **What a seam a hair off tangent takes
is the definition's**: at a tangent seam the next arc's face carries the run on and ends nothing,
so the stretch keeps the crescent of its ring the next arc's cylinder holds, square at the seam's
meridian; at a corner however slight that face is an end face, and `crease.ends` keeps the run on
its side of it, so the crescent is cut away — which face ends the run flips at the seam, and with
it the volume. Between the body's reading of tangent and the kernel's bound the corner is refused by
name ("too nearly tangent a corner …"); past the bound the jump is the drawing's, a tangency stated
off by more than the kernel reads as one. **Open, a question of the definition**: a round ending at
a convex corner barely off tangent is, by `crease.ends`, carried on along the arc's continuation
for as much as a quarter turn past the seam (a tail a tangent seam does not have), so what it takes
jumps between a tangent seam and a barely creased one; whether `std.rounds`' words should say that
is not settled, and the construction follows the words either way.

**A ball as wide as its cylinder** (brep-bench's fillet/cylinder-rim-to-dome): an offset by a
radius that takes a surface's radius to nothing is what the surface is drawn about, never nothing
(`Surface::offset` → `Offset`: a cylinder's axis, a sphere's centre, a torus's middle circle; `None`
only past it, where no point stands that far off). So a rim rounded to its cylinder's own radius
has its ball's centres on the axis alone, and the top shrinks to a point: the round is a
hemisphere. In the lowering it is a ring like any other, its section's arc centred on the axis,
which `build::revolve` turns into a sphere (`dome.sv`, the cylinder to half its height under the
dome: the closed forms' volume and area to 1e-9, a cylinder, a sphere and a plane), and the field
reads the centres as that axis (`conditions::closed_onto`, [sets.md](sets.md)). `fillet::roll`
meets the two offsets as they are: where one closes onto a curve and meets the other's in a point,
the ball's centre **stands still** there (`fillet::standing`), touching the first face round the
great circle square to the curve and the second at a point; its canal is the half of its sphere
on the point's side, exact, and the piece that hemisphere, the first face's strip down to the
circle and all of the second face inside the loop (`fillet::strip`, the one strip rule a rolled
canal's piece uses too). Cut, it is the dome, square to the axis or not — a top tilted 20° is
touched off the dome's pole, `z = 10 − 5 / cos 20°`, its rim an ellipse the lowering rolls a
ball along (`round_lowering::a_rim_tilted_off_square_rounded_to_its_cylinders_radius_is_a_dome`)
— and upside down it fills a bore's floor into a hemisphere
(`brep::a_cylinders_rim_rounded_to_its_own_radius_is_a_dome`). Past a closing offset the band a
ball needs is the whole of the face on the region's side (`holds_ball`), so a cylinder shorter
than the radius is refused as too small to hold it. Refused by name too: both offsets closing, one
closing onto a point (the ball is that face's sphere), and the centre running along the curve it
closes onto (a stretch of a loop is below); and where only a surface will do — a chamfer's leg, a ball
beyond a seam — an offset that closes is refused as that, not as too wide
(`Surface::offset_surface`: a spill's legs and balls). A cone shrunk past its apex is the same sheet
placed at its own apex, never none.

**A ball standing over a stretch of its loop** (#962, `rounds/onto_round.sv`): a boss rounded
into a frame whose inside edge is already filled to the ball's radius. Against the fill's concave
face a ball of its radius has its centre on the fill's axis alone, so the ball rolling along the
floor beside the boss stops where its centre meets that axis, stands still there — touching the
floor at the fill's seam, the fill round the great circle square to the axis, and the boss at its
foot — and rolls on up the wall from there: one fill all round the boss's foot. Where the boss's
side crosses the fill on a circle about its axis (square to it) the lowering builds a ring's
stretch closed into a quarter ball, as a pocket's corner below; anywhere else the stretch of the
boss's meeting with the fill goes to `fillet::roll`, which stands the ball still (`fillet::dome`).
Every section of a still ball is a plane through its centre holding its foot; the run along the
floor ends in the one holding the ball's touch on the floor's seam, the run up the wall in the one
on the wall's, and the ball rounds from one to the other: the sphere's patch between the circle's
arc and the arcs to the foot, the fill's strip, the boss's, and a cap in each section — exact,
nothing fitted. **Each pair of faces is a region, and each region is the part of that one fill
between the planes square to its crease at the crease's ends** (the plane both faces' normals lie
in at the vertex, exact where the crease is traced), so the pairs divide it where their creases
end, not where the balls do:
- the crease's end in the ball's section (a round boss whose axis meets the fill's, a square
  boss): the dome is the stretch's region, glued to the floor's and the wall's runs at its caps;
- the floor's crease running on past the ball's section (the boss's axis farther from the wall
  than the fill's: the fixture's): the floor's run stops short of it, its ball standing within
  the floor's smooth chain only to where its centre meets what the fill's offset closes onto
  (`piece::stops_short`, a ring's turn or a run's length cut there, its end in the ball's section),
  and the standing ball's piece past the crease's end at the seam is the floor's region's
  (`Rolled::beside`, `fillet::roll_beside`, its cap at the ball's section on the floor between
  the boss's edge with it and the seam): the piece built in two at the plane square to the crease
  there, each part by its faces, the plane's section a face of each (`fillet::dome_split`);
- the floor's crease ending before the ball's section (nearer the wall, on its line too): the
  floor's run ends at its crease's end as ever, its ball standing there, and the stretch's region
  holds that run's canal rolled on over the fill from the crease's end to the standing ball — the
  floor's and the boss's offsets meeting in a circle (a torus's stretch) or a line (a cylinder's)
  — and the dome from its section, one piece (`fillet::dome_short`).
Pieces that share a section are glued there (`assemble`: a standing ball's piece to the runs and
rings ending where its stretch does, its part beside a run to its own and to that run), never
unioned; where the piece is in two, its other end's section is the next run's in part, and those
are unioned. Refused, saying which: both ends' runs stopping short, or both running on (not
built yet); an end on a face cutting across the stretch where a face also goes on from it (below
for one cutting across alone); a ball a hair under the fill's radius (its centre's spindle so short
no section is carried past where the seams cut the rolled run off, `cannot roll on past`, or off the
fill's axis its contact crossing the seam in another section, `seam_aligned`: the rolled canal
between the two runs' last sections, divided as above, is not built yet); the chamfer (`no stretch
of a flat closing to a point is cut off yet`); a ball smaller than the fill that leaves the floor
for it short of the floor's edge's end (`hollow there to a radius of …, it takes the ball over`: a
ball does fit there, so the refusal says it is not built, never that none stands); and a ball wider
than the fill, which never touches its face — what none reaches runs along the fill without end, as
up a pocket's corner — saying both:
`… of radius 2.1, is larger than `…round` can hold, curved round it to a radius of 2`. The convex
twin, a boss across an edge rounded convex, is an ordinary ball rolled against the round's
cylinder (its offset never closes), built where the contacts stand on the seams. A tray's pocket
filled all round its plan corners is the issue's own shape (`part.boss9 round(r: 0.5mm)
part.plate`): the fill's smooth chain is runs and stretches of torus, which the field reads face by
face as it does a pocket's walls ([sets.md](sets.md), `BodyFaces::bulging`).
`tests/round_onto_round.rs` is the gate (round bosses of 3 to 10, their axes from on the wall's
line to 6 off it, rounds of 0.5 to 2, either statement first, the square boss, and the tray with
its boss anywhere along a straight wall at 0.5 and 2: the closed form's volume to 1e-9 — the L,
its fill, the boss beyond them, the floor's ring turned between the balls less what of it lies in
the fill, at each ball the cell of the floor, the wall and the boss less the ball and the fill,
the wall's runs; a flat boss skewed 20°, the field drawing the kernel's boundary point by point;
each refusal above; the convex twin built), each exported to STEP and STL.

**A standing ball's stretch ending where a face cuts across it** (#994, fixture 133: R10 along an
arm's bottom edges where a hub's face crosses its rounded end; a D-shaped post's rim under a
tilted lid, its chord crossing it). The set is carried past that end and kept on the face's side,
read against the faces' meeting only where its nearest point of that meeting is on the crease, as
any run's is (`crease.ends`, above: halfway to where the meeting comes back within the faces it
ends on). Every section of a still ball holds its centre and its foot, so none is cut off whole by
a face the centre stands within: the dome goes on round until the meeting comes back, and
`fillet::dome_cut` builds it where that is the crease's other end — the meeting past the crease
stays out of every face it ends on (a cut end's faces, a tangent end's plane square to the crease).
That is read exactly, as `fillet::reaches` reads an edge's height: the meeting over the gap split
where it meets each of those surfaces (`query::curve_surface`), each one's side the same between,
and read at one point of each piece; within by more than `tolerant::on_meeting` at the faces' turn
(a point of the meeting that far off it is still one of it, the vertex at each end of the gap
among them); a reading not proved is read as coming back (#814). **Not yet** (#994): how far off
a still ball's section, seam or meeting a point may stand and be on it (`fillet::standing_bar`,
one bar for `dome`'s reading of its ends and `dome_cut`'s) is a thousand tolerances scaled by the
point's distance from the origin, not derived from `ON_CURVE` or `on_meeting`. Over the rounds
modules (38, 620 tests) every one of its 619 decisions stands at least 10³ tolerances from it
either way — a vertex in its section, a touch on its seam within 10⁻⁸ of a tolerance, one out of
its section 3·10⁵ off — so `ON_CURVE tol` would decide them alike; but the same bar is written
at six more places of the standing and dome constructions (`standing`, `dome_split`,
`dome_short`, `revolved`), each against its own scale, and deriving it is one change over all of
them, with a case a hair off a section to hold it.
Both ends cut across: the whole loop's dome, the two surfaces' meeting in closed form its loop
(`fillet::hemisphere`, the one `standing` builds), cut off by the faces at both ends (a plane's
half-space, a curved face's solid, `trimmed`). One end where a face goes on tangent from the
curved face, its vertex in the ball's section there: from that section half round to where its
plane crosses the meeting again — the dome's piece between two sections in one plane, which is the
whole loop's on that plane's side (`dome_piece`, the stretch run on along the meeting to there, the
patch's poles kept off the ring's side and the side kept) — cut off by the faces at the cut end. The
face cutting across may cut that section too, so it is the run going on's only in part: such a
piece is unioned with the runs at its ends, not glued (`Rolled::stands` false where a face cuts
across an end of the run, `piece.rs`). Refused, saying which: the meeting coming back
within the faces it ends on elsewhere (a post with a chord each side, its rim two stretches:
halfway there is no section of a ball standing still), the run going on ending apart from the
ball's section, a stretch turning half round or more from it, a face cutting across where another
goes on, and surfaces meeting in no closed curve in closed form. A ball a hair under the
cylinder's radius rolls (its centre round a circle of a thousandth about the axis), and where one
face cuts its run off at both ends (a D's chord) no section carried on round from either is cut off
whole before they meet: its set is the whole loop's canal cut off by that face, as the still ball's
is, but the field's nearest centre on so thin a spine is not read yet (its projection alternates),
so it is refused, saying the face once: "cannot roll on past where `post.flat` cuts it off at both
its ends". `tests/standing_ends.rs` is the
gate: the D under lids of 0° to 30°, its chord short of the axis, past it and a hair off it, the
volume the closed form `∫∫_D (lid − ball)`'s to 1e-9; the chord a cylinder's bite; the arm's end
half inside a hub whose face is square or skewed either way, past the axis or short of it, the
volume the plain part's less `∫∫ (bottom − ball)` over the plan the round keeps (in closed form,
and by quadrature over exact inner integrals); its bottom edges all rounded; the field drawing the
kernel's boundary on each kind; and each refusal.

**A ball as wide as a corner** (#962, `rounds/corner.sv`): a pocket's floor rounded where its
plan corners are arcs of radius `R`, or a boss's top rim, or a round pocket's or a round boss's
— one cylinder, a ball-end cutter's pocket and a dome — round each arc a `Ring`'s stretch or turn,
its ball's centre `R − r` from the arc's axis. Short of the axis the stretch's face is a spindle
torus, on it (to the kernel's tolerance) a sphere — a quarter ball at a right angle, the
corner's turn of one otherwise — the same ring built as ever; what the field had read wrong
there was the centres, through the walls' nearest face alone, and it reads them face by face
now ([sets.md](sets.md), `Reading::bulging`), so the gate holds the ring to them as strictly as
before. A chamfer's leg on the floor ending on the axis is a cone to its apex there.
**A ball wider than the corner is refused, saying so** (`piece::wider`): where the section's
ball centre — or a flat's leg — stands past the axis no turn of it is the set. Where the arc's
face goes on smooth into others, the ball touches the faces either side of the corner and never
the corner's own face, and `std.rounds`' set, whose centres are every ball within both faces at
least `r` off each, holds the corner itself rounded to the ball's radius along that face away
from the edge — up a pocket's corner out of the body without end, down a boss's into what it
stands on, down a drafted shell's until the corner has widened to the ball. Where it is alone (a
whole cylinder, a cone, an arc between creases) no ball of that radius stands on the round's
side of it at all: the centres are none, and the set is everything on that side from the other
face on, along its whole length past the body without end (the field reads a round pocket rounded
6 filled to 200 above its floor). No round of the edge is either, and none is made: the refusal names the
corner's face and says its radius where the round runs (a drafted corner's there, not the drawn
one) against the ball's, or the flat's leg, in the document's unit, to the fewest figures —
three at least — that tell them apart, where the kernel had said a revolution's profile crossed
its axis. `tests/tight_corners.rs` is the gate (the pocket at 4 to 5 − 1e-8 and 5, a trapezoid's
60° and 120° corners, corners of 3, 5, 5 and 8 in one pocket, a boss's rim, the chamfer: each the
closed form's volume by Pappus to 1e-9; refused at 5 + 1e-6, 5.001 and 8, the chamfer at 5.001,
and a drafted boss whose corner of 10 shrinks to 6.47 under a ball of 8). A trapezoid's floor
rounded 4.9999 keeps a hole 0.1 µm across about each corner's axis: built and gated, but its
STL's chords round 120° of so small a circle fall under float32 and are refused as slivers.
**In a pocket that is no rectangle** (#994, fixtures 118 and 124: an L, six sides) the walls'
chain turns both ways at a reflex corner and bulges toward the ball no one way: read through its
nearest face alone, at a convex corner as tight as the ball the steps went from one wall's offset
to the other's and never settled on the axis, and the field read material inside the corner's
ball ("its exact construction leaves out what the field reads beside its edge" at `k1`, whatever
the reflex corner's radius, a ball a hair short of the corner built). It is read face by face
besides, the same points ([sets.md](sets.md), `conditions::faces_apart`). `tests/tight_corners.rs`
holds it: the issue's L with corners of 1 and a reflex corner of 3 or 1, rounded 1 and 0.9; the L
five times the size rounded 5 and 4.9, refused at 5.1 at its first wall as a rectangle is; six
walls turning 56°, 90° and 117° with a reflex corner rounded 5 and 4.9; a chevron, a regular
hexagon and a triangle rounded 5; an L-shaped boss's rim at 4.9 and 5 — each the closed form's
volume by Pappus, a reflex corner's ring turned on the far side of its axis.

**A ball that does not stand within its faces' smooth surfaces** (#962, `piece::stands_within`):
a run or a ring is the set only where its ball, standing against its two faces, is one of the
centres all along the edge — at least `r` inside every face of each face's smooth chain. A wall
rounded alone (`plate.pocket.far round(r: 8mm) plate.pocket.e0`) goes on smooth through the
corners' arcs into the walls beyond, whose offsets stop the centres 8 short of them: 3 short of
the edge's ends, where what no ball reaches is more than the section swept (the field reads
material at x = 24 the prism of the section leaves out). Two walls closer than the ball is wide
(an obround 10 wide rounded 5.0001) are the same seen from the middle of the run. The ball's
centre is read as the field reads the centres: off each face's carried side where the chain
bulges toward the ball (`BodyFaces::bulging`), else off the side of the face whose patch is
nearest — a chain turning both ways, as a drafted shell's outline with a reflex corner does
(fixture 126, whose rim's first run the stricter gate below refused as leaving out what the field
reads before anything named the corner), or one turning back along a face's outline (a block's
top flush with a flange's whose rim is rounded, the block's side meeting the flange's at a reflex
corner: the round's carried side cut off the block's top, and the ball on the block's side was
refused as standing 30 past the flange's round, #996's fifth item). **A face is its surface in
the pieces flush faces leave it** (`BodyFaces::pieces`, as the table reads it, #952): a piece of
the face's own surface is never a face it goes on into, so a flat reaching past the edge between
two pieces lands on its own face (a hole's chamfer under a post over a plate's edge, both
bottoms one plane, refused as coming within 0 of the post's piece, #994's first item; the same
on two pieces of one cylinder: `rim_rounds::a_hole_over_flush_pieces_of_a_plane_is_chamfered_and_rounded_as_one_face`,
`…::a_rim_over_flush_pieces_of_a_cylinder_is_the_rim_over_one_wall`). A straight edge is read at its middle, its ends and
between (its middle first, so the wall across is named, not the arc it ends on), a ring at
sixteen turns of its own. A flat's points each nearest its own face's patch of the chain's
(`distance(p, b.smooth)` reads patches), not its carried side. **The chain is read past the
pieces of each face's own surface** (#994, #996's fifth item: `lowering::own_pieces`, #952):
a face the same surface goes on into across a seam is no other face of the chain, and a flat's
point is measured from the nearest of those pieces. A hole through a post whose foot is flush
with its plate's bottom, the post across the plate's edge, has its bottom rim on `stock.far` and
`post.far`, one plane: its chamfer's flat, reaching past the seam onto the other piece, was
refused as coming "within 0mm of `shell.post.far`" (fixture 101, built by v0.1.26). The same
reading serves `stops_short`'s faces going on and the wider-than-its-arc message.
`tests/flush_rims.rs` is the gate (the post at 40, 45, 50 and 55 against the plate's edge at 50,
the rims chamfered and rounded 1.5, with and without the post's foot filled 2.5 at the plate's
side, each to its closed form to 1e-9; the wall alone in a plate of two halves unioned flush
still refused at 8, naming `pocket.e3`). Refused, saying which face the ball
(or the flat) comes how near, how its face goes on into that one — the faces crossed on the way and
the point of the seam it goes across into it (`piece::reached`, #996's fifth item: `… which
`pocket.e0` goes on into smoothly across the seam at [-30, -15, 18]mm past `pocket.k0` …`) — and — where an arc of the chain tighter than the ball lies between,
meeting the other face — that arc and its radius where the round runs: a pocket rounded wider
than its corners refuses at its first wall so (`… past `pocket.k0`, of radius 5mm where the round
runs and tighter than the ball …`), as well as at each corner's ring. Rounded to the corners'
radius, the centres reach the edge's ends on the arcs' axes and the wall alone is its prism. **A
ball stopped by a face whose offset by its radius closes** — a frame's floor going on into its
inside edge filled to the ball's radius, the ball's centre on the fill's axis — **ends in the ball
standing still there** (`piece::stops_short`): the run or ring ends in that ball's section, and
what lies past it to the crease's end is the standing ball's piece's (`Rolled::beside`, "A ball
standing over a stretch of its loop" above), so it is not refused. Against a plane (the lone
wall's next wall, the obround's far side) the ball stopped touches three faces at once, a corner
ball, and what lies past it to the crease's end is a corner's cell in part, not the standing
ball's: still refused here. A
chain bulging no way is read through its nearest face and face by face besides
([sets.md](sets.md), #994) and left to the gate. **The gate reads each edge near its ends and across
its section** (`lowering::beside_edges`): besides the field just inside the corner a quarter, a half
and three quarters along, it reads a fiftieth from each end, and along the bisector and five ways
from along one face to along the other it finds where the pieces' boundary crosses and asks that the
field read no material a gate's offset past it. A prism's faces are meshed in strips the length of
its edge, so the agreement's probes stood nowhere near the ends, and the wall alone built a prism
the gate never saw was short of the set; it now refuses it even where `stands_within` would not.
`tests/tight_corners.rs` is the gate (the wall alone rounded 4 and 5 and chamfered 5, the closed
forms; rounded and chamfered 8 refused naming `pocket.e3`; the obround 10 wide rounded 4.9999 and 5,
its two half balls, refused at 5.0001 naming `pocket.e2`; a round pocket and a round boss at 4.9 to
5, refused at 5.0001 and 6; a shell 200 × 150 with corners of 25 drafted 2° over 325 — 13.651 at its
rim — rounded 13, 13.6 and 13.7 and chamfered 13 and 13.6, each the closed form's volume (its
sections integrated, the rim's by Pappus) to 1e-9, refused rounded 20 and chamfered 13.7 naming 13.7
and 13.65 where the round runs; fixture 126 refused naming 13.7 against 20). Rounded 13.7, over the
rim's radius, the drafted corner still holds the ball: its centre stands a radius below the top,
where the corner has widened by `r tan 2°`, and short of the axis; `wider` refuses where the centre
itself passes the axis, and says the radius at the rim, where the round runs.

**A ball that takes the whole of a face** (brep-bench's fillet/slab-half-round,
l-block-inside-consumed, hole-waist, sliver-strip, boss-s-curve): the band a ball's contact
bounds on the face it rolls on — the points of the face nearer the other face's surface than the
contact — must be entered by none of the face's other edges (`fillet::holds_ball`), but an edge
*on* the contact, or beyond it, is the face's far boundary reached, not an edge in the band: the
strip runs to it, and the face goes (a slab's top rounded from both edges to half its width, two
rounds tangent along its middle; an L's inside edge filled as wide as both faces beside it, the
quarter cylinder meeting the faces past them square) or what is left goes on beyond the contact (a
strip 0.0002 tall between two rounds of 0.9999). Within ten of the boundary's tolerances, or of
the edge's own where it is wider (a fitted contact of an earlier round), an edge is on the contact
(`fillet::face_consumed`). An edge under the contact's greatest height nowhere is clear of the
band at once; any other is read against the contact (`Band::enters`): a crossing of the level
under the contact's lowest height is inside, found exactly by `curve_surface`, and between the
two each point against the contact's height at the point of it nearest, sampled and refined where
the edge may stand inside. A ball any wider reaches inside the face — past an L's far edge, across a
round's contact — and is refused as larger than the face can hold, as before (rung 3: a ball
rolling against the edge it overflows, or across the face beyond). `tests/brep.rs`'s
`rounds_that_take_the_whole_of_a_face` is the gate (each against its closed form to 1e-9, and each
one wider refused). **The band is the strip the ball's section sweeps** (#962's 7), between the run
and the contact, never every point of the face as near the other's surface: that surface goes on
past the other face and may come back near this one far from the ball. Each section's strip runs on
the face from the contact — its point nearest the ball's centre — to the crease, where the run
crosses the section's plane (`fillet::crease_at`, bisected on the edge's own parameter), and the
distance from the centre rises along it: nought its rate at the contact, and growing while the
section turns from the centre slower than the line from it, as on every face a ball rolls on (its
curvature toward the ball under `1/r`, the strip less than a quarter turn of the corner). So the
strip lies within the crease's distance of its centre, and a point of an edge farther than that
from every station's centre — and than how far a centre and its crease move between two stations —
is none of the band (`holds_ball`'s `far`); past the run's ends, where an end's face cuts the strip
off, the tangent planes' corner (`corner_reach`) stands for the crease. **A point a run's end has
cut away is none of the band**: past the section through a tangent seam, within that cut's reach,
the canal ran on beyond its trim, and its stations' reach there is no strip of the face (#1065: a
pocket's floor rolled round a 150° corner as tight as the ball took the floor's edge with the next
wall as inside the band and refused the floor as too small for the ball;
`tight_corners::a_pocket_floor_rolled_round_obtuse_corners_as_tight_as_its_ball_is_built`, the tray
to its closed form). An edge this let into the
band wrongly would leave the piece crossing it, which the gate refuses. A vane whose side is an arc about a line 20 off a disc's axis, on the disc's crown, was
refused as "larger than `disc.crown` can hold" for a 2 mm ball: the side's cylinder comes within the
ball's radius of the disc's rim across the disc (`brep::a_band_is_the_strip_its_ball_sweeps_not_all_the_face_as_near_the_other`,
on a plate, Pappus; `sphere_rounds::a_vane_whose_sides_are_about_another_axis_rolls_its_balls`).

**An end of several faces, and a face too short for its ball** (#994, fixture 147: a vane's toe
cut by a slope `1e-4` over the crown, its upright face a sliver). A ball rolled along a run ends on
the faces at its vertex, and, past an end face shorter than the section, on every face beyond it
that faces on past the end: each edge an end face makes with the run's faces, no longer than the
section's size (a round's radius, a flat's longer leg: the lowering's `Section::size`, the field's
`region::general::section_size`, the kernel's `end_at`'s `size`), is followed to its other vertex
— walked along edges of any length, an arm's round ending on a hub's side took the hub's far
faces and the arm's own other side for ends, and the fill along a rod's shank the small end's
cylinder 100 mm off, where the dome and the fill have none (`standing_ends`, `conrod`, #994) — and a
face there whose outward normal turns more than a degree from square to the run, off its end
(`brep::fillet::faces_on`), cuts the run off too, kept on its material's side — unless it meets a
side of a convex run at a reflex edge, the body going on past it (the kernel's
[rounds.md](../../rust/cad-kernel/contract/rounds.md), a ball against a lip, #952) —
one walk, the kernel's (`fillet::beyond_end`, from the end faces going on from neither side,
`fillet::goes_on`), which the construction cuts the run by (`fillet::end_at`, the face's edges none
of the ball's band) and the field reads on the body's own boundary (`BodyFaces::end_faces`'s
`beyond_end`, a rolled run's alone; its sides every face on the surfaces of the run's two,
`BodyFaces::same_surface`), so the two cannot disagree on which faces end a run — a face no closed
form reads (a sheet) cutting nothing there yet (`fillet::cuts_off`).  Whether a face cuts across a
standing ball's end is one test too (`fillet::goes_on`; the field's `BodyFaces::cut_across`, which
`lowering::piece::run` reads to tell a dome glued to the runs going on from one carried past and
cut off, `dome_cut`). A vane's side rounded
there on the crown was refused as "larger than `vo0` can hold": the slope's edge with the side
entered the band past an end that read the toe's face alone. A carried run (a line, a coaxial
circle) is still cut by the faces at its vertices and where a run-out along them ends, and goes on
under the slope to its toe's face. A face lying alongside the run (the slope along the toe's own
foot) ends nothing: it is the face beyond the one the ball rolls on, and **the ball must stand on
its face** — at sixteen stations along a carried run or ring its touch lies on the face, within
its tolerance of its far boundary at most, or past an edge to a face of its surface, a seam, or a
face that ends the run (`lowering::piece::held`; one of `BodyFaces::end_faces`', at the run's own
vertices or where a run-out along them or its smooth chain ends: the run's pieces are kept within every one, so each
cuts the touch off — what the field decided, read and not derived again), or some edge of the
face, anywhere, reaches as far off the other face as the touch (`brep::fillet::reaches`), or its
corner at an end of the run does. That last exception is what `held` still asks, of a convex round
and of a fill `stood` lets by; of a fill it was all that was asked, and is no longer enough. A strip
nowhere that wide, its edges with the faces the run ends
on in a corner with the other face lower than the touch too, holds no ball: the round standing
past it all along stands past those corners, beside the corners' own rounds in the air. **A face
standing at a vertex the run ends at, tangent there to neither side (nor in a cusp with it), is such a
corner whether or not it bounds the run**
(#1906, `rib_foot::a_foot_round_a_rib_half_proud_is_held_by_its_edge_its_top_rounded_or_not`): a rib's end
0.5 proud of a barrel under a ball of 2, its top rounded or sharp. The rounds of a rounded top
bound no run whose crease crosses their surfaces again farther on, so the end was read as having no
corner and was built, a wall in the air 1.5 above the rib. What a ball leaves there is held by
the end's top edge from side to side (a section of 0.21 where that wall's was 0.86), and is rolled
against it where the top is sharp (#1931, below); rounded, its edge comes down to the barrel at the run's
ends, and the ball goes on over the rounds there (#1969, below). What no edge holds is refused by
that face, the face it ends at, how far that edge stands off the other face and how far off the ball
touches it, and what to do — the toe's foot rounded at 2 under a face `h` tall is "its ball, of
radius 2mm, is larger than `blade.vane.close1` can hold: `blade.vane.close1` ends at its edge with
`blade.wedge.close2` 0.0001mm off `disc.close2` …, short of where the ball touches it, 2mm off",
where it built pieces touching one another along a line in the air past the toe, or (rolled) named
the vane's side. `holds_ball` says the same of a rolled ball in the same sentence, built once
(`brep::fillet::larger_than_face`).
**A fill stands on the faces it lies along, all along its run** (#1915, `lowering::piece::stood`):
the strip of each face between the crease and where the ball touches it (or the flat meets it), *as
the piece's own ends cut it off*, holds no edge the face ends at with the open beyond it. Past such
an edge the fill stands in the air, its back bare on the face's own plane. A rib's end 0.5 over a
barrel in its middle and 0.7 at its corners held, by the exception above, a foot of 0.55 to 0.69 —
some edge of the end was as high as the touch — and it was built up to 0.69 over the barrel past an
end 0.5 high. What that exception was for is not that the face is as tall somewhere, but that **the
run itself comes to nothing where the touch leaves the face**: a band tapering into arcs, a segment
into its own arc, the fill kept outside what it runs out on, so nothing of the strip is there to
stand past an edge. Read of the strip that is left, there is no exception. It is asked of every
carried fill, a round and a chamfer's flat alike, along a line or about an axis, and read exactly:
each edge is parted where it crosses the touch's height off the other face and each surface the piece
ends on (`query::curve_surface`), and each part read at its middle, so the lowest place is found
wherever it is, in the middle between higher corners or at a corner beside a higher middle; and it is
the edge's lowest that the refusal says. Let off are an edge the faces turn in at, the body beyond
it; a seam, the face going on; a strip past the edge by no more than the kernel's own bar for a
rolled contact (`smooth::on_body`'s); and a convex edge's round or flat, which takes material off and
in the open past its face takes nothing. The kernel asks the same of what it rolls and fits
(`Band::enters`, `smooth::on_body`, and of a fill's flat `fillet::fill_stands`). Not asked: a touch
on a face the side goes on into past a seam (`Run`'s piece beyond it).

**A carried fill stops at no seam it crosses, so it is carried over none that leaves its surface**
(#1957, `piece::leaves`). `seams_beside` reads the seams that run beside an edge and lets off one that
ends at the edge's own end, as the table's rule (the run going on into the next piece). That holds
where the seam leaves the edge square. Where it leans back over the run (a rib's sloping top rounded
into its side, the round coming down to the floor where the side's edge ends), the ball's touch crosses
it short of the run's end, and a piece carried on along the side's plane stood off the round past it:
0.025 mm² bare at 0.2 beside a rib half proud of a barrel, 0.18 on a plate, and within the gate's bar
at its probes. `stood` reads such a seam as it reads an edge, parted exactly, and where the face beyond
it has fallen away from the touch by more than the kernel's slack the run's own construction is refused
(a hollow, rising over the touch, leaves nothing bare: `stands_within` reads the ball there); the ball is
then rolled along the whole crease (`Rolls::Whole`), on over the round, and covers it. A flat has no
such roll and is refused, by the seam and how far off it the flat meets the next face.

Refused by it that was built, each with its back bare where it was measured on the solid: a band
rounded over its seams' height, on a plate and on a disc; a rib whose rounded top's rounds bring its
end down to the barrel, its end's foot at any radius; a vane's side at a toe under a slope, carried
over the slope; the vane of `vane.sv` over a little more than 11, past the disc's rim; a boss's or a
flange's foot over a ledge or an edge nearer than the ball's touch; `bracket.sv` at 3 with its slots at
7.5, over the slots.

**A ball is held by the edge its face ends at** (#1931). Where `held` or `stood` finds a fill's face
too low, the run is asked of the kernel's rolled ball (`Rolls::Each`, `lowering::piece::run`), which
rests on that edge as far as the face is too low and on the face elsewhere (the kernel's
[rounds.md](../../rust/cad-kernel/contract/rounds.md), "A fill is held by the edge its face ends at"); where
that is refused too, or the gate does not find it the field's, what is said is what `held` or `stood`
said. The field holds the ball by the same edge: `Fill` keeps its ball's centre off each face *as far as it
reaches* (`wall_a`, `crease.reach`, [sets.md](sets.md)), and the gate between the two is the one every round
has. A face going on past an end of the run at a convex edge of a side — the side's own top — ends no
ball's run (`fillet::beyond_end`, `SectionSize::ball`), and cuts a flat off as it did. The leaning rib's foot
of 0.4 was this too: its end's face stands at 64° to the barrel, so the ball's touch is higher than its
radius, over the end's top edge, and the kernel held it there where the field did not ("disagrees with the
field").

Two edges hold it at once, one of either face, where both are nearer than it touches them: a low rib on a
plate little wider than it (#1957, `edge_held::a_rib_low_on_a_narrow_plate_is_filleted_between_its_top_and_the_plates_edge`).
The field reads each face as far as it reaches by itself, so a ball off both needed no rule of its own there.

Each run is cut off at the faces it ends on, as every run is: at a rib's upright corner the end's fill and
the side's stop at the two planes, and the ball is not turned about the corner.

**Where a round's own edge runs out while an edge still holds its ball, the round goes on into the next edge's**
(#1969). A round is what its ball leaves in front of the face asked for and off the other, rolling along its edge,
held by each face as far as that reaches and then by the edge the face ends at; the faces its edge ends on cut it
off. Where the ball so held comes to rest on the face beyond that edge before its section has passed the vertex
the run ends at, it goes on, the same ball at that section, rolling against the face beyond and the other face:

- **When:** read at the run's end alone, and only where the face beyond cannot end the run — the crease goes
  out through its surface again farther on, as a rib's top's rounds', or another face ends the run, as a vane's
  toe does. At a sharp upright the ball still rests on the upright as its section passes the vertex, and the run
  ends there as ever.
- **The next edge** is the one the face beyond makes with the other face. Where more than one leaves the end, it is
  the edge of the face the ball touches first: one face, for there the ball comes off the edge.
- **How far:** until nothing of it stands in front of the face asked for, its touch on the other face come back to
  that face's own surface; or to another face the run ends on, which cuts it off.
- **The next edge's own round** does not change where this one ends. Rounded by the same statement, the two meet
  on that surface, one ball's canal on either side; by another statement or none, this one ends there.

`BodyFaces::runs_out` asks the kernel which ends those are (`brep::fillet::runs_out`), and the field reads the
same (`conditions::Rims`, `Rest`, [sets.md](sets.md)): one reading of it, as of the rim. Built by it: a rib's end
half proud of a barrel and 2 proud, upright and leaning, its top rounded; a vane's side over a toe lower than the
ball, flat or arc sided, on a flat disc or a crown. One drawing that built before changes: the leaning rib's end at
0.2, cut off short at 0.162732 where its balls leave 0.161265. A corner the ball has to be turned about (#1878)
would be the same rule with the turn between the two runs, and is not built.

Refused still, as it was: a face across whose edge the ball has gone over *along* the run, and not at its end — a
vane's toe's own foot, lower than the ball rests on the slope from end to end; an end where the ball goes from one
round onto another across their mitre (a block's low sides, its top's edges all rounded: #1878's corner); and what is
listed in the kernel's contract. An edge that lets go past the run's end is built, the ball going back onto the
face's surface run on.

**A chamfer over a face too low for it is refused, and told which leg would fit** (#1969,
`brep::fillet::wider_than_face`). A chamfer states its legs, each measured off the other face, so none is cut down to
the edge a low face ends at: that flat would have neither the leg nor the angle written. The refusal says how
far the face reaches off the other at its lowest under the flat, and that a leg there of no more than that would fit,
in three figures never rounded up (`leg_that_fits`), so the leg read is one that builds; where the edge
comes down to the other face itself, that no leg would, however short. Gates:
`overhangs::a_chamfer_past_a_ribs_end_lower_in_its_middle_is_refused`, which builds the leg it is told,
`overhangs::a_foot_past_a_leaning_ribs_end_is_held_by_its_edge_and_a_flat_refused`,
`rib_foot::a_chamfer_at_an_end_that_comes_to_nothing_says_no_leg_fits`.

**Gate:** `edge_held` (the document's rib, its volumes against an integral of what the balls leave, and a
side whose top's round comes down over the run), `overhangs`
(the solids measured: `bare_back`, no face on the strip's plane looking the
other way), `tapered_bands`, `rib_foot`, `sphere_rounds`, `flush_ends`,
`round_lowering::a_round_a_slot_cuts_ends_on_the_slots_sides`; the kernel's `flats_on_faces`.

Under the arrangement's reach the sliver is
no face: the slope within it of the foot comes down onto it, and the round builds as with none
(`sphere_rounds::a_vanes_side_rounded_runs_out_past_a_sliver_at_its_toe`, rolled and carried alike: under a toe
lower than the touch the slope's edge holds the ball until it is past the toe (#1931) or comes to rest on the
slope, and it goes on over that (#1969); over it the closed form's. An arc side's on the crown, rolled, was built
under any toe, cut off along the slope's own plane, 0.36 to 0.48 mm³ over what the ball leaves;
`a_sliver_at_a_vanes_toe_is_named_as_the_face_too_short_for_the_ball`, from `1e-4` to a quarter
of the ball, on the flat disc and the crown, flat and arc sided;
`a_sliver_under_the_reach_at_a_vanes_toe_is_no_face`;
`brep::an_l_blocks_inside_edge_filled_as_wide_as_its_faces_takes_both`).

**A flat as wide as its cylinder** (brep-bench's chamfer/cylinder-rim-to-point): a chamfer's leg is
a set like the offset it is read from (`fillet::Leg`) — face `k`'s surface met with the other's
offset by the leg, a curve, or, where that offset closes onto a curve (a cylinder's axis) or a point
(a sphere's centre), the point where it crosses face `k`'s surface. There the face shrinks to the
point: every section of the flat ends at it, the flat closes onto it as a cone onto its apex, and
nothing about it is a special case — the flat's contact with that face is a degenerate edge, as a
sphere's pole is, and its strip all of the face inside the loop (`fillet::strip` with no walk, the
rule a standing ball's point of contact uses). Between surfaces turned about one axis with straight
meridians (a plane square to it, cylinders and cones about it) each distance is affine in the radius
and the height, so the flat is the section's triangle turned once, exact (`fillet::coaxial`; a cone,
its apex on the axis where a leg shrinks a face). Otherwise the flat is fitted, its column on the
shrunk face standing still: a rim tilted 20° off square chamfered to its cylinder's radius closes
onto where the axis crosses the top, `250π (1 − 1 / (3 cos 20°))` to 1e-11
(`brep::a_cylinders_rim_chamfered_to_its_own_radius_is_a_cone` — square, unequal legs and a bore's
floor filled to a drill's point — `brep::a_tilted_rim_chamfered_to_its_cylinders_radius_closes_onto_the_axis`;
a hemisphere's base shrunk to its centre, the sphere's offset closing onto a point, a spherical
sector to the fit's bar, `brep::a_hemispheres_rim_chamfered_to_its_radius_is_a_spherical_sector`;
`point.sv` through the ring and the tilted rim through the lowering's run,
`round_lowering::a_rim_chamfered_to_its_cylinders_radius_is_a_cone`,
`round_lowering::a_rim_tilted_off_square_chamfered_to_its_cylinders_radius_closes_onto_the_axis`).
Refused by name: both faces shrinking to points, a shrunk face holding another edge inside the loop
(the flat would take it), a loop winding round the shrunk face's surface, what the offset closes onto
missing that surface or lying in it, a stretch of a loop (no stretch closing to a point is cut off
yet), and a leg past the radius (`None`: no point stands that far in).
**A leg is read from any offset the kernel reads** (`Surface::parallel`, not only `offset`'s closed
forms): a B-spline sheet's, and a spline's or an ellipse's swept along a line, read as the sheet it
is by its signed distance ([brep.md](brep.md)). So an elliptic cylinder's rim is chamfered
(brep-bench's chamfer/elliptic-cylinder-rim and chamfer/elliptic-hole-rim): the floor's one edge
the ellipse itself (`build::ProfileEdge::Exact(Curve::Ellipse)`, a whole turn), its side swept from
it closed round it, the leg on the top the ellipse's parallel curve, the flat fitted. Along a
closed curve each section's area counts at the rate its points' parallel curve runs, `L ∓ 2πs`, and
the solid meets its closed form to 1e-11 — at a leg of 3.5 too, a hair inside the ellipse's least
radius of curvature (3.6), where the side's signed distance is read at the ellipse's nearest point
(`affine::ellipse_foot`; Newton from the point's own angle settled there on another of the
distance's stationary points), and placed aslant far off the origin, and swept 100 up, past the
sheet's straight span (`brep::an_elliptic_cylinders_rim_chamfered_is_its_closed_form`,
`brep::an_elliptic_holes_rim_chamfered_is_a_countersink`). A ball rolls round the same rim whole,
the side closed round the ellipse (`brep::a_ball_rolled_round_an_elliptic_rim_is_its_closed_form`,
brep-bench's fillet/elliptic-cylinder-rim, built before in halves on a lofted sheet). A side swept
from a spline is no closed surface (a spline has no period), so a loop round it is not chamfered
yet: its strip cannot wind round.

**Rounds against a sphere** (#962's 7, `rounds/vane.sv`): a plane meets a sphere in a circle about
the line through the sphere's centre square to the plane, so a vane's flat side filled into a
disc's spherical crown is a `Ring` about that line — no special case: `body.circle` reads the edge's
circle, and the sphere centred on its axis is a circle in the meridian — a torus's stretch kept
within the planes of the vane's other sides, which lie along its axis (a spiric section each).
Where two stretches meet at the vane's corner, each one's cap lies in the plane the other's torus
touches round its contact circle; the Boolean reads the cap's edge against that torus off the
plane's own meeting with it ([brep.md](brep.md)), where on `main` its search was refused at any
radius of ball. A side that is an arc concentric with the crown is a ring about the disc's axis, an
end through the crown's centre a stretch about the line square to it kept between the sides'
cylinders; a side about another axis is rolled (`fillet::roll`), held by the strip its ball sweeps
(above). `tests/sphere_rounds.rs` is the gate, each a drawing of no freedom against its closed form
(the part to 1e-9, the fills' own to 1e-7 where a stretch's cap is fitted; a rolled fill to the
quadrature of its meridians or its sections, 1e-6): the vane at radii 0.5
and 3.9, and with its far end drawn in to x = 70 at 19.5 to 20.5 (and 21 moved out) — at 20, the near end's distance from the disc's axis, the end's fill touches the crown at its
top, and past it runs over it — on crowns of R150 and R806 and dished ones of R797 and R150, off
the axis and skew and mirrored and across it, a side's plane through the axis, with concentric
sides rounded and chamfered, with eccentric sides, trimmed by a wedge whose slant meets the crown
(its stretch about the line square to the slant, the sides' kept by it as a turn
`β − π/2 + asin(d/ρ)`), and a boss on the crown and on a dished pocket's floor, on the axis and off
it. A fill over the crown's top, or a side through the axis, puts an edge through the crown's pole
along the meridian of its seam ([brep.md](brep.md): a half's point at a pole takes the half's own
value of the collapsed parameter; a boss about the axis puts none there, its loops round the pole).
**Faces thinner than the export's tolerance at a vane's corner are the set's own**: the side's fill
meets the corner's upright edge at `z_s = √((R + r)² − x_e² − (s + r)²) − z_c`, the end's at
`z_e = √((R + r)² − (x_e − r)² − s²) − z_c` (`x_e` the end's and `s` the side's distance from the
crown's centre's line), and between them the end's fill's cap goes on beside the vane's side in one
plane, a face of its own, which the end's ball's trace closes onto the edge at `z_e` as a cusp —
0.741 µm across at `z_s` for the issue's vane, which exports saying "`part` holds 2 faces thinner
than the export's 10.000 µm: the first, `far`, 763.758 nm across" (read off the fitted trace). On a
flat disc both reach the edge `r` over it and the tip is a vertex
(`sphere_rounds::a_vane_on_a_flat_disc_leaves_no_sliver`). So at a rib's upright corner on a shaft,
its two fills stopped each by the other's face, and where a rib's foot crosses a shaft's cylinder
onto its cone (#1874): the fills' contacts reach the edge left sharp apart, and the export says the
round leaves the tip (`foot_fillets::a_sliver_a_round_leaves_is_said_as_the_rounds`). Still refused: a flat vane's foot
chamfered onto the crown, its ring of the conic's turn cut by the vane's end plane along its axis,
as "a run cut off at its end: a shell of the arrangement is kept on one side of a sphere (`a`) and
dropped on another", as on `main` (the plane's meeting with the conic's turn stands 3.7e-4 off the
leg's circle there).

**The closing case** (#197, `rust/examples/conrod/`): a forged rod, every round and chamfer a
statement over the faces its solids gave it, built exactly (pockets drawn as prisms, so their walls
are planes and cylinders). What the stratum leaves is a finding, not a bug: rounds of separate
statements each read the body before the other, so a pocket's rim beside its corners' fills, or a
shank face's fill where a flange's run and a side's fill meet, leave material touching along a
line — the field reads it, the late Boolean's `Brep::check` (`topo::NOT_MANIFOLD`) refuses it and
`recipe::body` names it. Kernel rules it found: a traced meeting arriving tangent to a line or
conic crosses it once (`query::tangential`), and a lowered region's chains touching only along a
line stand side by side as two shells (`recipe::beside`, where their union fails and their common
is empty; the common is asked only where the union was refused after it read which operation it is,
`boolean::unioned_or_apart`, since an arrangement refused is refused of both alike, #948:
`kernel_error::a_union_refused_in_its_arrangement_is_not_asked_again_as_a_common` and, in the slow
tier, `round_lowering::two_rounds_meeting_beside_a_touch_are_searched_for_once`). Elaboration of many face-reading regions is linear: `flatten::Walk::region_of` reads a
plain declared name without building the alias table, and
`region::in_general_position`/`folded` key a face-reading region on `reads_own` and the strata
(`faces::cached`'s `Arc`s), never `reads` (which walks the body's every other round). Nor is a
body rounded all over quadratic in its rounds (`rounds/bores.sv`: nine faces, 18 regions, one for
each pair and three that meet, #625; 240 for every pair and three, and 1152, one for each order,
before #415): a
`when` reads only the aliases its condition names (`flatten::resolve::Lazy`, the table's own
rule per key; each answer held to the whole table under debug assertions, on a walk of a few
hundred aliases), and so does each pass over the blocks set aside; a
stratum's key (`faces::cached`) asks only the solids its walk reaches whether they read the body;
and whether a body's boundary is the field's (`solid::has_sweep`, asked before every evaluation, a
remembered one too) is remembered against `reads` (`Caches::swept`).
`tests/conrod.rs` is the gate.

**A body's written terms are built once** (#996): its stock, unions, cuts and commons — the
stratum its rounds read — are combined once for the drawing, and every build that needs them goes
on from them: the body's own, whose late terms (a round's fills and cuts) are combined onto them
with what the last Boolean knew of their faces (`brep::recipe::Stratum`, `boolean::Known`), and
each round's `"lowered"` node, whose rolled runs roll against them.  Within one build the kernel
keeps them by what they are made of (`recipe::Strata`, `StratumKey`: the identities of the terms'
nodes, each set apart, and the floor; `Node::built_among`) — only a body with late terms, a lowered
node's stratum or one a build is asked to offer; any other body is built straight into its own
B-rep; across builds, the stratum the reading of a body's faces made is offered, whether or not a round
reads it yet (the reading that names them comes before the rounds over them)
(`exact::build_stratum(…, offer)`, `recipe::Offered`, kept on its `faces::cached` reading) and taken
by a build only where it is made of the same nodes (`recipe::known_stratum`: the two keys equal).
**A node's identity is what it is made of** (#1068 G5, `recipe::identities`): a digest of its name
and its node's `Debug` text (which writes each number to read back exactly; a given B-rep by its
digest), every node it reads renamed by that node's identity (`Node::relabeled`) — so two recipes
writing a body's terms alike name one stratum whatever ids they give its nodes, and the plan
builds a node written twice once (`plan::Plan`'s memo by identity; `faces::stratum_made` never
builds).  The gate of the identity is `solid_graph::a_nodes_identity_is_what_it_is_made_of`.
Built again for the body and for each round that rolls,
a round on a body of many terms cost the body's Booleans again, and a part's dozen rounds as many
builds of it.  `tests/strata.rs` is the gate
(`the_booleans_a_round_adds_do_not_grow_with_the_body_it_rounds`: counted by
`boolean::combined_so_far`, this thread's, never timed).

**Draft (§6.9, 0.80, #245):** `solid(std.solids.Drafted(f, from:, to:, draft: θ))` ([0.199], #737;
through 0.198 `draft:` beside a prism's labels), or the same set written by hand — recognised by its
lean term, the angle read to a billionth of a degree (`solid/defined.rs`) — is
`SolidDef::Prism::draft` (radians; `None` undrafted): the section at ordinate `h` is `f` moved `|h|
tan θ` into its material from its own plane, the parting plane (an outer loop in, a hole out). Every
evaluator reads it: the facets (`primitive::prism`'s `taper`, `offset` by mitres, a side breaking at
the plane; `drafted_away` refuses a side taken to nothing, at validation, saying the ordinate's
size at which it comes to nothing from the face's own plane, to three figures, and that the sides
lean from it, #765 — read by the section's own rule, `brep::build::drafted_away`, where the face's
sides are lines and arcs, so a corner sliding along an arc never reads the arc's chords as sides,
and saying so too of a corner whose moved sides part, #962; by the facets for a spline), the field
(`ExtrudedField::drafted`: the side's value plus `|w| tan`, times the cosine — exact only where
`PlanarField::draftable`: convex loops of lines and whole circles, any other loop of lines and arcs
read by its sections, `field/sections.rs`) and the exact kernel (the recipe's prism `"draft"`;
`brep::build::drafted`: `offset` the profile — a line moved square, a circle's radius, each corner
where the moved sides meet — and `ruled_by` lofts each side of the plane, `boolean::glued` there;
OCCT refuses it). **A corner's edge is the path the corner moves along** (#962, `build::Moving`):
a line where two lines meet or the sides go on tangent (their tangents within 1e-9, the field's
reading too), and where an arc meets a line or another arc at an angle the conic the side's plane
and the arc's cone (or the two cones) meet in — always planar, for the moved line and circle meet
where `y² = ((c − o)·t)² − 2d((c − o)·n + σr)`, affine in the offset `d`, a parabola, and two moved
circles on the line square to their centres at `x` affine in `d` with `y² = (r₁ − σ₁d)² − x²`
quadratic, an ellipse, parabola or hyperbola — built as the rational quadratic Bézier between the
sections' corners (the parabola polynomial, its middle pole read without crossing two
near-parallel tangents), exact; each arc's side its cone, its ends at whatever angles the moved
corners stand. The rule at every corner is the one two lines keep: where the moved sides' carriers
meet, at a reflex corner as at a convex one (a mitre, the moved line and circle met beyond the
arc's end), so a hole's corners move out along the same conics. Where a corner's moved sides part
(the square comes to nothing) or a side is taken to nothing, the prism is refused, saying how far
from the parting plane it happens (the elaborator's `drafted_away` says the side first, as above).
A corner a hair off tangent is a conic all but straight, its faces read as tangent where their
normals agree to `faces::TANGENT`. The generating class does not read such a tool: its sections are
not blends of its ends (`build::corners_move_straight`, the cutter). `tests/draft_corners.rs` is
the gate: a line meeting a convex arc square, acute and obtuse, meeting a concave arc three ways,
two arcs the same way round and opposite ways, a plate's D-shaped hole, a D, a lens, a vane and a
flat 1e-3 to 1e-7 off tangent, each to the integral of its section's closed-form area over its
height to 1e-9, one side of the parting plane and across it, drafted 0.5°, 3°, 15° and outward,
turned, mirrored and stood on another plane, each conic edge on both its faces to 1e-9, and
`rounds/drafted_vane.sv` and `rounds/dboss.sv` read alike by the field.
Faces keep the prism's names, a side crossing the plane two pieces of one name; a round over such a
face takes the pieces as one (`round(r) X` never rounds their crease), and the field's set distances
read a face in pieces on several surfaces meeting convex surface by surface
(`Reading::convex_pieces`, `conditions`: within, and at least `d` off where also within), else a
projection flips between pieces at the crease. The lowering table's run ends on a cone
(`Surf::Cone`, the recipe's `"kept"` cone a lofted frustum, `kept_by_solid`). A canal across the
parting plane (two pieces each side, `brep::fillet::roll`) is refused, naming the turn (rung 3).
Two straight runs turning there, each face's pieces meeting in a crease, each end square to their own
edge: the way the two edges lean together both pieces reach, and the other way neither does. **With a leg
of the section that way, a slot down to the edge would be left between them, and the round, the fillet or
the chamfer is refused, naming the turn** (`BodyFaces::straight_runs_part`, #1944): a fill in an inside
corner of a draft narrowing from its parting plane, a cut along an outside corner of one widening from
it. The gate's points fell in the slot or beside it by chance, and one 8 mm round was exported with it.
The other two are built, their pieces crossing at the plane.
`round_lowering::a_drafted_corners_runs_that_part_at_the_parting_plane_are_refused` and
`round_lowering::a_drafted_corners_runs_that_cross_at_the_parting_plane_are_built` are the gates.
Refused besides: a drafted side as a set or a carrier, an extruded surface or a tool. `rod.sv` is
drafted 3°; `tests/draft.rs` is the gate.

A place a kernel refusal names is said where the drawing has it: a round against a body is written
about the body's own origin, and `Making::placed` carries the refusal's witness back, in millimetres
as the lengths beside it are (`round_lowering::a_round_wider_than_its_wall_is_refused_by_the_wall`).

**Rounds taken off** (#993, [0.394], `solid::unrounded`, the word `std.rounds`' `sharp`). `walls sharp
rounds` writes, for each round `g` and each two walls `a`, `b` meeting it, two regions: the points
within both walls' sides and past `g`, and the same with every side turned round. Each is kept where
the edges `g` makes with its walls end, held to the side of every further wall meeting `g`, and no
farther from `g` than from `g`'s whole surface between those ends. The last says the corner apart
from the rest of the body, which is on the same sides: where the nearest point of the surface is off
the round's patch the point is no corner's. One of the two regions of a round is empty.

- **Recognised by its terms** (`unrounded::corner`), never by the word: a region written by hand to
  say the same is built the same. The terms are read in any order.
- **One construction a body.** Every such term of a body is built together, by the kernel's
  `taken_out` of the rounds' faces from the body its other terms make (the recipe's
  `Body::taken_out`, applied before what else reads its faces). A corner united to the body as a
  piece of its own would leave each wall in two, and rounds that meet one another have no walls
  between them. So a wall is one face and keeps its name, and the regions list no face of their own.
- **The gate** (`unrounded::gate`): a little either side of the boundary made, and of each round
  taken, what the kernel built and what the terms say of the body agree. Read by the field, a
  distance from a face less the distance from that face's own surface is read past it, as an edge's
  from its meeting is (`conditions::Rest`), so a region is not a sheet of nothing.
- **Refused by name**: a round going on across a seam into a face that is neither a round listed
  nor a wall; a face listed as both; another term of the body reading a round or a wall; what the
  kernel cannot close, in its words; a body a sweep cuts. A face listed as a round with no two walls
  beside it is left, and said (W120).
- **A wall run on past the end of its own surface is said** (N081, `Unrounded::run_on`): a spline is
  carried on along its tangent, which is a choice and no fact of the file. The field reads the same
  extension, its nearest point's tangent plane.

Gate: `sharp.rs`; the kernel's `taken_out`.
