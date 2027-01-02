# Solvent: language changelog

What each draft of the [specification](../solvent-spec.md) changed, newest first. A **[0.n]**
mark in the specification points at the entry here that introduced or amended the rule. Entries
keep the spellings of their day.

**[0.417] A component that says nothing of what it gives, gives nothing** (#2015). `gives (…)` was a
component's to write or not, and one without it was read at any depth. Now an instance has the names its
component gives and its own frame, and any other is E101 where it is read, with what the component does give
(§8.3). **A document that reads a part adds the names it reads to the part's `gives`**, each with its type.
The library and the examples did, and nothing any of them solves to has moved: 1,120 uses of `private` and
the groups made to get round W204 are gone.

- **`private` is retired**, as `centerline` was: nothing was left for it to say. Written, it is E001 and
  names `gives`. Take it out. The word is a name like any other. W204, a path into an instance's
  instance, goes with it.
- **More can be given.** A name made in the copies of a block, each read by its index
  (`pattern.hole[2]`). Geometry or a group made under a `when`, where every instance drawn makes one. What
  a set family makes beside its point, and its formals. A point traced over two numbers, as a
  `surface`, which no type of a formal took before. A number worked out in a block cannot, since it has no
  value outside the block.
- **A solid handed to a component is given whole**: past a formal typed `solid` there is no face to name.
  Hand the component the faces it draws on.
- **A face handed on can be drawn on**: `p in boundary(s.seat.side)`, `s` given as `{ seat: face }`, was
  E101, and so was `s.side` of a formal typed `face`.
- **The library gives what it says.** `std.sets.Ball` its `center` and `r`, `Cylinder` its `about` and `r`, the
  rest alike; `std.panels.Development` its rails, its ends and its home ruling. A band's `flat.seam` and
  `flat.seam_end` are `flat.start` and `flat.end`.
- **A drawing names everything**, given or not. It could not name what was `private`.
- **A dimension that read a number its interface does not declare was left out, and the drawing said to be
  solved.** It is E101: `gear.pitch` reads `pitch`, which `Cone` does not declare.
- **A body made of another alone keeps its marks**: `flat := solid(blank)` left the bend lines stated on
  the blank out of its flat pattern and its STEP.
- W203 is said of a component that gives nothing, makes at most construction geometry, and states relations.

**[0.416] A file's `preview` reads its own components whole** (#2015). A part that gives two faces is
still tested by its bolts, washers and clearances: a statement in the `preview` of the file that defines a
component reads all its body has (§8.3). Nothing outside the file comes to depend on that, since a `use`
leaves the preview out. A component of another file is read there by what it gives, what the preview hands
to a component is read as it would be anywhere, and a statement beside the preview reads no more than before.

**[0.415] A component says what it gives** (#2015). `component Shaft(…) gives (nose: face, seat: Seat)
{ … }`, §8.3: from outside, an instance has those names and its own frame, and any other is E101 where
it is read. `private` could not say this: a group that names private geometry hands it on, so a parent
came to read four and five levels into a part. Each name is given as far as its type goes, however it is
handed on; what it names is held to the component's text whether or not anything draws it. A component
with no such clause is read as before.

**A solid given is given whole.** Past an interface's member typed `solid`, or a name a component gives so,
there is no face to read: `g.body.top`, `top` an edge of a sketch inside the part that made the body, is
E101, and through an interface was read. Give the face as a group's member, typed `face`. `b.faces` and
`boundary(b)` are the solid's own and stay. A formal typed `solid` by itself, handed a solid no component
says it gives, has its faces read as before.

**[0.414] A surface is no solid's set, and what a word is given is held to what it asks.** What the work
on #1954 and #1966 to #1979 changes in the language.

`solid(std.sets.Sphere(c, r: 5mm))` is E040, as `solid({ q | q in … })` of it was; write `std.sets.Ball`. So
is a solid of any set that states a surface, a user's own among them, and of a boundary. **A drawing that
made a solid of a sphere changes that word, and one that put a point on it writes `q in boundary(ball)`.**
This takes back what 0.62 gave (#1954).

A call of a component and a use of a word are judged at what they are given, used or not: a path past what
is drawn, a number for an entity, a kind the body relates nothing of, a number of another dimension. Each
is said once, at the argument, where it was said in the word's own body, several times over, or not at all.
A relation with an operand that names nothing is not stated (#1970).

A body made of a tool with no end is refused whatever the tool cuts; it was built to an arbitrary length
(#1966). A solid whose material has no end, a half-space, the outside of a ball or a union of such, may cut a
body or be kept in `common` with one, by itself or by a copy. Two prisms through everything that cross, kept
in common, end each other; two that run one way are refused (#1968).

A round goes on over the face beyond where its own edge runs out with its ball still held (#1969). A rib's
end whose rounded top comes down to the floor, and a vane's side over a low toe, are built; **a leaning rib's
end that was cut short changes, by what its ball leaves**. A chamfer over a face too low for it is refused as
before, and told which leg would fit.

A condition on the faces of a body a sweep has cut is read as on any other: `a meets b`, `area(a)`, how a
face lies. They were taken to hold, or never read (#1974). A face a sweep's tool of several members cuts is
called by either member's name, and a round or a chamfer of one, which took nothing and said nothing, is
laid on the body the sweep has cut, or says why it takes nothing, W120 (#1979).

A part its mates leave a freedom stands in one place whatever order they are written in: it is turned by the
least turn that meets them all. Where two turns are as near and nothing tells them apart, W126 says that one
was taken (#1976).

Families each over the next are read as far as a chain of sets is; only a family within itself is held to 32.
Sets may be left out of one another 64 deep (#1971). The depth two solids share, which `clear` and
`--interference` report, is read off the exact solids where their facets know it loosely, and where only an
interval is known the report says so (#1967). The distance from a body is signed at an edge by its faces at
the nearest point, so an edge that turns from convex to concave along it, a mitred elbow given by a file, is
read on the right side all along (#1975).

An edge a hole makes in a body whose set has one member, `body := solid({ q | q in block })`, `hole cut body`,
takes a round or a chamfer; it took none, with W120. A set of faces that is refused is said once, where a set
read at `some q in` it said so again.

**[0.413] One word for membership: `p in X`, `X` anything a point is in.** A point was `coincident`
with a line, a circle, an arc, a curve, an axis or a plane and `in` a set, a face or a solid, so a
name was a set of points after one word and not after the other (#1922). `in` now takes all of them,
and a line or an axis in a plane, `l in P`. `coincident` is between two like things: two points, two
lines or axes. What stood in its parentheses of a point and a curve goes with the word:
`p in(t == 0.25) l`, `p in(t in (0, 0.5)) k`, `p in(about: ax) l`, `q in s hint(t: 0.4)`.

Each name is one set, the same after `in`, `every` and `some`. A line is the infinite line; the piece
between two points is `std.sets.Segment(a, b)`. A circle is the whole circle and **an arc only the arc**:
`p in w` holds `p` to the arc as `p coincident(t in (0, 1)) w` did, where `p coincident w` held it to the
whole circle. A point meant on the rest of it is put in the circle, drawn: `k := circle(center:
w.center)`, `k equal w`, `p in k`. `claim p in w` is one claim, which a point on the circle and off the
arc refutes; the contact and the bound of `claim p in(t in (a, b)) w` are one claim too, and were two. In a `claim { … }` block a witness may be in an arc, or in a stretch of a
line or a curve, and no other bound. A traced component's point in an arc is E103 naming the circle:
its rows are equations, and it was on the whole circle.

Refused, each naming what to write (E040): `p coincident l` and the rest of a point and what it is in,
either way round, and `l coincident P`; `p in q` of two points and `l1 in l2`, which are `coincident`;
`P in p`; `p not in l`, a line having no inside; `every q in l` and `some q in l`, `l` a line, naming the
segment. With `P coincident p`, plane first, goes the way to hold a plane on a point drawn in another
by a row: `p in P` draws the point in `P` too. Where the two planes stand as one and either is free to
turn, the point is in both wherever they come to stand; that was E061.

A reading along `std.sets.Segment(a, b)`, or along a set named, is reported by that name. It spoke of
the line the set draws inside as `L1`, added two lines about the segment's own ends and said the set was
not drawn. A set whose own bounds cut its curve elsewhere is E040 under `every` and `some`; those bounds
were stated of the drawing. `some q in std.sets.Segment(a, b): …` of a drawing is read written in place, as
`every` was; it was refused unless the set was named.

`claim every q in std.sets.Segment(a, b): q in body.far` claims a segment on a face, and `every q in l: q
in body.far` of a line names it; `claim l in body.far`, of the piece drawn, is as it was. In a set, `q in
block.near`, a face reached by its path, is on the face, as `q coincident block.near` was and as `q in a`
is of a formal `a: face`; it was read as `q in block.near.side`, the side its material is on, which the
specification and the primer gave the longer spelling to. `q not in block.near` is E040 naming `.side`, and so
is a solid whose own points are put on a face.

`solventc --where p` says how far past an end of a line `p` stands.

`scripts/membership_in_notation.py` rewrites a document, a page or a Rust file's strings.

**[0.412] A body word takes a set.** The three words of `std.solids` were defined over a set, `x cut
B := B and { p | p not in x }`, and only a solid could be `x`. A set the document names may be now:
`rod := { p | p distance(<= 2mm) std.z }`, then `rod cut plate` or `plate and { p | p not in rod }`,
which were E040 at the word's own body and then E101 (#1923). The solid is the one `solid({ p | p in
plate; p not in rod })` builds. The definitions in `std.solids` are unchanged.

A set with no end may cut a body or be kept in `common` with it, and each body ends it. That holds
of a solid of one too: `r := solid(rod)`, then `r cut plate`, was E080. In `union` with a body a set
with no end is refused by its name, E080, whatever bodies it is outside of. The set is no part, so no report or export lists it, and a
face it makes is called by the set, `plate.hole.bore`.

A word a file defines takes a set **written in place** on either side: `Through(face(bore)) cut
plate`, `{ p | p distance(<= 2mm) std.z } cut plate`.  `B and S` and `B or S` take any set `S`, where
one membership of a solid was all they read.  A set written in place has no name, so neither has a
face of it: a message calls it "a face of `plate`", and naming the set names it.

A closed curve given where a set asks for a `face` is the face it bounds, to a solid: `bore` a
circle, `Through(bore) cut plate` and `solid(Through(bore))` are what they are of `face(bore)`, which
were E080, "a swept solid is written over a face, and this is a circle".  So a hole is one line, or
two where its faces are read: `hole := Through(bore)`, `hole cut plate`, then `plate.hole.bore`.

**[0.411] `every` is the one "for all".** What holds all along something that runs was written `over t
{ … }`, and `claim over t { … }` where it is judged, beside `every q in path: …` for a curve's points
(#1924). Each is `every` now:

| through 0.410 | now |
|---|---|
| `over t { A; B }` | `every t: { A; B }` |
| `over t { A }` | `every t: A` |
| `claim over t { … }` | `claim every t: …` |
| `claim over t in (a, b) { … }` | `claim every t in (a, b): …` |

What each states, drives and reports is what it was, but for the word in the report. `over` at the head
of a statement is E001 naming `every`; `param t: Angle over (a, b)`, `trace(m over t)` and
`envelope(… over t in (a, b))` stand.

*Whose name it is.* A bare name, or a name `in` an interval written `(a, b)`, is a thing in scope that
runs: a declared parameter or, claimed, an unknown or a frame's roll. A name `in` anything else is a
new one, a point or a face of it. `some t: …` and `some q in A: …` were told apart so already.

*`seen_from` is gone from the quantifier*, E001. `wankel.sv` said it twice, of the rotor (`arc_rotor
at(seen_from: counter) 0deg`) and again of the claim (`claim over spin seen_from counter in …`), and
the two had to agree. It says which frame a solid is read in and nothing of what runs, so it stands
where the solid is placed, and the claim runs the roll as the solids it names are placed. A claim over
`spin` that named such a solid and left the second out read it standing still, with a W117; it turns.

*A block goes after any `every`*, `every q in path: { A; B }` too, stated or claimed, and says each of
its statements of every point. Not after `every b in S.faces:`, a condition, which `and` joins; nor
after `some`, whose block would say that one same point does all of it, which nothing here reads.
Comparisons of a curve's points are still not read, and say which bound to write.

**[0.410] A stated radius is its own seed.** A circle whose radius is stated, `radius(25) k`, started at
radius 1 unless `hint(r: 25)` said the number again, and where the drawing had a freedom left it landed
elsewhere (#1925). `radius(E)` starts the radius at `E` where no `hint(r: …)` is written, `E` read as a
seed is. A written hint wins. A bound or a claim seeds nothing, but for what a `claim { … }` block
states of a circle of its own. An arc whose centre and start are both placed starts through them as
before, and at the radius stated where either is not. A solve writes no `hint(r: …)` beside a radius
stated, one over an unknown now included, whose own seed records it. The 144 seeds of the examples
and the library that repeated their radius are taken out, by `scripts/stated_radius_seeds.py`. Every
example lands where it did but `sized_conrod.sv`, whose web is driven to a deflection read over a mesh
of the start: the rod's arcs start through their hinted places, and it comes to 6.588 mm where it was
6.590, within the reading's own error. Found by it: a part mated a quarter turn from where it is
seeded (`u.std.x parallel std.y`) never solved where nothing else was left to move it, and now starts
leant toward what it is mated to.

**[0.409] What is said of one instance is said of it alone, and a bound compares like with like.** A solid
joined to, cut from or kept with one instance's from outside its component changed every other instance's
too, or was lost, with nothing said (#1948). In a set, `distance(q, o) <= 30deg` was a ball of 30 mm and is
E103: the two sides of a bound on what is measured are one dimension. **So a plain number beside a
measurement, `distance(q, o) + 3 <= 40mm`, is an error**, and `3mm` is written; one that is a whole side
reads as before. A library's set given what its body does not take is E040 at the argument, used or not, and
limits on a number in a set are E103, used or not. A mistake in a traced body has its own code, where every
one was E103. What follows from a set refused is not said again (#1952).

A chain of sets with no ring is read: over 31 sets deep it was refused as defined in terms of itself
(E003). What limit there is, 2048 deep, is said as one, E103, and so is a set that comes to more than
200,000 statements (#1951).

A member of a set with no end of its own is ended by sets of points too, where they close about it, and a
solid of its own with no end by what it is cut from or kept with. Both were E080 (#1953).

Parts mated through a point placed from one of them start and solve alike, whatever the order of their
statements, and a ring of mates that closes through such points is warned of (W126). A point placed from
two parts at once still keeps to their order (#1955).

A gear's blank names a face two of its members share by each of them, in any order, as any other body does. A
round, a chamfer or a set given the second's name took nothing, and said nothing (#1958).

A round over a low face may be held by the edges of both faces at once, and on past the end of its run where
the edge lets its ball go there. Both were E080 (#1957). One whose ball would stand in another wall behind
the edge was built, and is E080, naming the wall. `distance(c, wall) <= 0mm` of a set bounded by `S.reach` is
the surface, where it was all that is behind it (#1931).

`clear(0mm)` of a ball a hair into a seat of its own radius is decided, and `touches` reads a ring in its
groove and a wall on another of the same curve (#1956).

A body shrunk over an acute inside edge, as the foot of a leaning boss, is built: its distance took the
wrong sign there and the build was refused (#1949). So is one grown whose boss leans a hair off square to
the edge it crosses, or whose face only just meets a blend (#1950).

**[0.408] A relation word stands in a chain.** A word a file defines or imports is written where a
word of the language's is, before a link, `hz (l := line(a, b)) -> (k := line)`, or at a joint, `l ->
turned(theta: 90deg) (k := line)`, with its parameters (#1926). It was E001 at the word and then E103
or E101 at a name beside it. A mistake in its use, a word not imported among them, is said at the
word in the chain. A word used in another word's body, or in a set's, took the outer use's operands
for its own: a report named the wrong ones, and `q in S` was E040 where `S` used a word of one line.

`horizontal l` and `vertical l` of a line are words of `std.place`, as `a horizontal b` of two points
has been since 0.48: `horizontal l := l.p1 level(v) l.p2`. The language has neither, so a file that
writes one says `use std.place (horizontal, vertical)`, which reads each of a line and of two
points; without it the word is E102, naming that line. A drawing keeps its coordinates, its freedom
and its wording, `implied: horizontal l`. `midpoint` stays the language's: its row is twice
`coincident(t == 0.5)`'s, and a drawing with freedom left would settle at another pose.

**[0.407] What a body comes to does not depend on the order it is written in.** A `union` with a body
declared as a set is added to the body the set makes. It was kept within, or cut by, the set's later
members (#1929). **So a boss on `{ q | q in a; q not in c }` now fills `c` where it stands**: to cut the
boss too, write `c cut body`. A face on the boundary of two members answers to either's name, where it had
the first's alone, so a round between two members with flush sides no longer changes with their order
(#1930). A member of an `or` with no end of its own, a prism through everything, is ended by a solid the
whole set is kept within, which was E080 (#1935).

A round filling a concave edge whose face is lower than its ball would touch it is held by the edge that
face ends at, and stops there (#1931). It was refused (0.406). A chamfer there is refused as before, and so is
a round no one edge holds to the end of its run. **So a round on a side that runs out to a toe may be refused
where it was built**, cut along the slope and not as a ball leaves it. `S.reach`, beside `S.ends`, is the set of
points no farther from an edge than its two faces reach, which `std.rounds` says this with.

`a clear(0mm) b` holds of two solids that touch and share nothing. It was undecided, or refuted of two flat
ones (#1936).

Parts mated only to one another start, and solve, alike whatever the order of their statements: the one put
on no other stands. Round a ring of mates with none held nothing says which that is, and the ring is warned
of (W126). Parts mated through a station the drawing places still keep their seeds (#1937).

A set defined in terms of itself, through others or not, is E041 at the set, once, used or not. It was E003
at each use, silence where nothing used it, or the end of the program (#1932). What a set's body gives a
relation is held to what the relation asks for where the set is written, used or not, and a path past
something drawn that names nothing is E101 (#1934). `radius(ring) c`, `ring` a circle, was read as an unknown
and is an error. A solid's set that states a surface names the set with an inside: `std.sets.Ball`, not
`std.sets.Sphere` (#1935).

A body with a tapered boss or hole is grown and shrunk exactly, its cone read on the one nappe it has; a
boss leaning square across an edge, and a plate's leaning hole, are grown and written as STEP (#1933).

**[0.406] A length may carry limits, and more of an assembly can be claimed.** `20mm +/- 0.1mm` and
`25mm +/- (0mm, 0.021mm)` are a number and what it may come to. The drawing is unchanged by its limits;
a claim over measurements or values is judged over all of them, each at its own worst sizes, and says
them. `distance(a, b, along: d)` is a measurement with a sign, which a fit is claimed by. Only linear
drawings are judged so far: anything else is no answer, with the reason, and every other claim says it is
read as drawn only. `20mm +- 0.1mm`, which read as 19.9mm, is an error (#1898).

`claim clear pump`, `claim clear [a, b]`, `claim clear` and `claim over t { clear }` say that no two parts
share material, the check `--interference` makes, stated in the document (#1894). `claim A touches B`,
between faces of two solids, was E040, and says that they bear on each other: one surface, opposite ways,
some area shared, which is reported (#1895).

`-std.x` is an axis turned round, and `-l` a line, in place, wherever one is named, or named by `:=`
(#1897). `std.retaining`, `std.bearings` and the shaft drive use it for an axis that was declared only to
be held opposite another.

A set shrunk and then grown was read as the set moved by the difference, which is another set where it
has a corner. It is the set each offset leaves of the one before: a cone's is built, rounded about its
moved apex, and one that cannot be shown to be a single offset is refused by name (#1920). **So a body,
or a set of its faces, offset one way and then back may be refused where it was built.** `distance(…)`
takes a set in place, which was E001.

The members of a set may be written in any order: a prism through everything written before what ends it
was refused (#1911). A body kept within or outside a cone grown by a distance is bounded by the body
(#1896). A drill through several bodies builds each that can be built (#1912), and may cut a body and one
made of a placed copy or mirror image of it, which was E041 (#1913).

A round or a chamfer filling a concave edge is refused where it would hang in the air past the edge of a
face it stands on, naming the face and how low it ends (#1915). It was built wherever some edge of that
face, anywhere, was high enough. **So a foot's round too large for a low end, or for a flange or a disc
that ends too near, may be refused where it was built**: make the round smaller or the face larger.

A set's body is read where it is written, used or not, in its relation words, arguments and `along:`
directions as in its names, and each mistake is said once (#1917). A part seated on another axis carries
the frames its body holds along its own lines (`std.Turned`) and starts where its seat puts it, whatever
the order of its statements (#1910).

**[0.405] A bound is written one way, whether it drives or is claimed.** `claim a distance(<= 40mm)
c` was E040 and told to be rewritten `claim distance(a, c) <= 40mm`, so a requirement changed its
words when it changed its use. `claim` now goes before any bound: an interval, an ordinate, a word
or a set that comes to one. It moves nothing. It is a theorem where no freedom of the drawing moves
what it reads, consuming (`claim independent`) where only the pose keeps it, and else refuted, each
said with the number read. `claim over t { m distance(>= 3mm) g }`, `t` a declared parameter, takes
the bounds `over t { … }` holds, and reads them along `t` as that does. A word of a file in such a
block, `claim over t { tip off(2mm) ground }`, was E101 at the word's own names and is read. In a
`claim { … }` block a bound is E040, as is one on an angle in a view, claimed or stated.

A `radius` and the `length` of an arc, a spline or a curve take a bound, as a line's length did:
`radius(>= 3mm) k`, `length(<= 60mm) rim`. They were E040. Stated, the drawing is moved along what is
free in it to the nearest pose that meets it.

A claim over measurements is as it was, for arithmetic over several, a strict comparison and an angle
in a view. A comparison stated outside a set, `distance(a, c) <= 40mm`, is E040 as before, and names
the relation: `a distance(<= 40mm) c`.

**[0.404] A name in a set is read whether or not the set is used, and a condition compares only what
is there.** `t := { p | p in nob }` with no `nob` is E101 where it is written, and so is a number no
one defines; nothing was said until something used `t` (#1908). A set in a component nothing makes
is not read, as nothing else there is. `a != skin.nosuch` in a condition was true of every face and
is E101, and so with `==`, `meets`, `in`, `parallel`, `area(…)` and `every`, in a claim and a `when`
too. A path past a solid naming no face of it is W116 there.

A chain given to a word that asks of faces, `loop round(r: 5mm) part.block.b`, is E103 at the use;
it was said at a line of `std.rounds`. `side := loop.r` is E103 saying that it is a line and that
`r` is its name. A set of points asked of as a face, `b meets side`, is told to write `.faces`. What
reads a solid that was refused adds no error of its own.

A `Through` prism may cut a body and that body grown or shrunk (#1904), which ran out of stack, and
goes through the whole of both. A body whose own faces are read to make it is E080 by its name.

**[0.403] A held axis is held in its part's frame, each round is judged by itself, and a module may
rename a group it imports.** `fix(dir == …, origin == …) t` in a component's body, either alone, any
one of their numbers, and a plane's `origin` and axes, are read in the frame the instance stands in, as
a held point and the body's `std` are (#1900). They were the world's, so a part used twice kept its
cross hole only where it was drawn. Nothing changes at the root or in an instance that stands in no
frame.

A round or a chamfer that selects no edge is said though another of its component works (#1901). W120
was judged once per statement of the document, so every one in a component's body was judged together:
one that made an edge hid every dead one, and where all were dead the first alone was said, at the
instance. Each is judged by itself now and said where it is written, once, naming the instances it makes
nothing in; one in a module is said at the document's instance, led by its place there. One in a
`repeat` is said only where no copy of it makes an edge, where the first copy's faces alone were read.

`use big (seal)` and `mine := seal` in a module was E103 in every file importing from it, unless that
file had a `seal` of its own (#1902). It now names `big`'s group from any file, bare or by path. A name
the module lacks is E103 there though the importing file has one; it was read as that file's. A name for
a list holds the list's items, so `repeat x in mine` runs over them, and a renamed group imported bare
may be handed to a `group` formal; both were refused.

**[0.402] A path past a set of faces is refused wherever it is read, and three refusals say what is
wrong.** `skin.r round(r: 5mm) skin.b`, `skin` a set of faces, is E101 at each path, as a relation over
one was (#1890). The round was never made and nothing was said; so with `chamfer`, `sharp`, `shell`, a
`repeat` or `cycle` over one, a list or a group holding one, and a condition asking of one. It is
refused though nothing reads it.

A second name for a chain, `side := loop`, is E103 saying what it names, as for a face (#1892). A set of
the points of a face, `{ a | a in part.block.r }`, run over by a block or a word or read as `.faces`, is
E103 at its definition, saying to write `.faces`; read as points it is as it was. Anything else a word
is given that has no faces nor edges is said at the use, never at a line of the library. A body reached
through another, `bore cut part.block` (E080) or `solid(part.block)` (E101), is refused naming what the
path is and what to write: the body's own name, or the body it is reached through.

A `clear(d)` that the solids' boxes alone settle is not measured, and its report gives the bound: `holds,
at least 19.9988 apart by their boxes` (#1888). It was `measured 20`. No verdict changes; one that fails
or is undecided is measured, and so is every pose of a sweep. Claim nearer the gap to have the distance.

**[0.401] A body bounds the sets it is kept with, and a face is refused a second name in words.**
`solid({ q | q in ring; q not in shaft })` is ended by the ring where `shaft` is a cylinder, a ball or
a cone, as it was where every other term is a half-space, and `q in shaft` alike (#1870). It was E080,
"has no end: bound it all round". A set of these kept with no body is E080 still, as is a drawn face's
or a grown cone's that nothing of its own closes.

`side := part.block.r`, a face, a group of faces or a set of them, and `skin := part.block`, a body
reached through another, are E103 saying what the path names, that `:=` gives it no second name, and
what to write: for faces, `side := { a | a in part.block.r.faces }` (#1876). It said "is not a number
here". An operand of a word that names nothing is said at the use, never at a line of the library, and
a name read by a block's copies once, where it is written, not once a copy.

**[0.400] A name hides the whole of one further out, and a call in a valued frame's block is carried
whole.** The innermost scope to bind a name answers for all of it (#1865): `dims.h` of a `dims` given
only `w` is E103, not the file's `dims.h`, and `Row(one)` whose formal `pins` has one item makes one
copy, however many the file's `pins` holds. It holds of groups, lists, instances, numbers, a block's
items, formals of every type and a word's operands, and of a file's own name over the path of a module
beginning with it (an own `dims` hides `dims.len` of a module `dims`). What a body draws hides the
members of its name and not a number of it. A component's group may take the name of a number of its
file, as a number could; it was E001.

Every plane an instance is handed in the block of a frame with a value, by position, by label or in a
group, and the `std` its body reads, are read as the frames' values carry them, whether or not the
block draws in that plane itself; so are the datums a mate of the instance names (#1866). It holds in
a `repeat` or a `when` of the block, and in a plane of a single such frame. Such an instance was left
at rest, nothing said. Refused there (E080): a `ring` about a plane's axis, and a group with a plane
in it that a definition was given and hands on whole.

**[0.399] A list may have no items** (#1851). `repeat x in pins` over `pins := []` makes no copies,
and `cycle` likewise, however the list is reached: named, a group's member, handed to a `group`
formal, imported, or held by another list's item. It was E103, as no list; and a list whose first item held
only an empty list ran over nothing, unsaid. An empty group `{}` is still no list.

Three refusals are said better, with no change to what is refused. What a valued frame's block
refuses (E080) is said of the statement as written, once: by its name, or by what it is where it has
none, never by an internal key (#1853). An argument that is no number, `Spot(w: rows[0])`, is said
once, at the call: what reads the formal, in the body or from outside, adds nothing (#1854). A
condition written as a value, `hit := k == 3 or k == 4`, is said once, where it is written: a
comparison is a condition and not a value, for a `when`, an `if(…)` or a `claim` (#1855).

**[0.398] Swept shapes certified** (#1738). A claim between solids at the drawn pose is certified also
where one is what a tool sweeps, turned about one axis, slid along one or screwed, or is cut by it. A
sweep on any other motion, or of a tool that is not itself read, says so after `not certified:`. A
claim over a motion, `claim … over t in (a, b)`, is sampled as it was. No verdict and no spelling
changes.

**[0.397] A meshing's `lag` is an angle, and an interval's ends are what the place is** (#61).
`Q coincident(t == 0deg, lag == 3mm) contact` was read as a lag of 3 degrees, and
`p coincident(t in (0, 5mm)) l` as up to five lengths of the line. Both are E103 now, as `t == 5mm`
is ([0.380]), and so is a length for the roll a flank is touched at (`hint(t1: 3mm)`). A plain number
is what it was.

**[0.395] Which way along is the number's sign** (#76). `along: right`, `left`, `up` and `down`,
the same four words in `level(…)`, and `sense:` beside an angle's number said a sign a second time:
`distance(-5, along: left)` ran right, and `angle(-30deg, sense: cw)` turned counter-clockwise. They
are E040, each naming the statement to write. `distance(d, along: right)` is `distance(d, along: u)`,
`left` is `distance(-d, along: u)`, `up` and `down` the same along `v`; `level(up)` is `level(v)` and
`level(right)` is `level(u)`; `angle(30deg, sense: cw)` is `angle(-30deg)`, about an axis too. The
words are free: `up := axis` may stand in `along: up` and `level(up)`. `side:` of a line stays, a
distance from one being a magnitude, and so does `sense:` where no number has a sign:
`arc(sense: cw)`, `perpendicular(sense: cw)`, `l1 angle(l3, l4, sense: cw) l2`.
`port` and `ellipse` are names as any other, and the seed spellings of 0.6 (`hint at (0, 0)`,
`at (0, 0)`) are refused as any clause the language has not.

**[0.394] Rounds are taken off: `walls sharp rounds`** (#993). A word of `std.rounds`. The body the
faces are of, without the rounds listed: the walls either side of each run on until they meet, so the
corner a round took off its edge is given back and what it filled of a foot is taken away. A body a
file gives has its round laid at another radius by the two statements it takes, `walls sharp blend`
and `tip.side round(r: 14mm) tip.nose` over `tip := solid(part)`. What each word means is a set
written in Solvent, and an exact build is made of it for as many rounds as are taken off one body. A
wall whose surface stops where its round began, as a file's spline does, is run on along its tangent,
and that is said every time (N081). A round that goes on into a face not listed, one whose walls do
not meet, and a second term reading the same faces are refused by name.

**[0.393] What the JSON of a sketch read and never wrote is refused** (#76). Three forms from before
the ones in use, each refused by name with what is written now:

- `"construction": true` on an entity, which was read as the class: `"class": ["construction"]`. The
  role `construction` a statement carries, in the `roles` table, is as it was;
- a `placements` table keyed by a constraint's place in the list: a callout's place is in its
  constraint, `"place": [t, r]`;
- a number where a relation's argument is a word, `-1` for a side: `"right"`, and `1` is `"left"`.

No spelling of the language changes.

**[0.392] What a call written in place gives stands still** (#1728). In `some s: p in Station(fold,
wide: 20mm - 5mm * s, s: s).sec at s` the `s` of `wide:` was read once, where the document's own `s`
stands, so the taper was not built and nothing said so; so was a line the parameter moves. Both are
E103, saying to write the law inside `Station` or to name the station, `st := Station(…, s: s)`, and
sweep `st.sec`, which built what was meant and still does. A traced call that reads the number it
runs, where the document has another of the name, is refused alike.

**[0.391] A point stated by its coordinates starts there** (#1723). A point nothing seeds, stated by
both its coordinates in the plane it is drawn in (`p coords(du: 20, dv: 5) P`, `on_u`, `on_v`),
starts at them. It started where it was made and was moved there by the solve, which could carry a
hinted point drawn over it to another root: `twist_drill/wheel.sv` with its round at 2.8 mm solved
with the round's centre on the wrong side of its ends. No spelling changes; a drawing with several
solutions may come to another of them.

**[0.390] A sweep of a sweep is built exactly** (#1548), where the kernel builds each of the two: the
tool of the outer is the solid the inner is built as. So the workspace draws it and a body it cuts,
its volume and size are the solid's, and a STEP file holds it. It was read from its field alone, and a
STEP file of it was refused. A sweep of a body with a sweep among its terms still is.

**[0.389] Beads and gussets pressed into sheet** (#1581). `std.sheet.Bead(blank, rib, depth: 2mm,
punch: 2mm, die: 2mm, of: steel)` presses a rounded rib into flat sheet along the line `rib`, up or
with `down: 1` down, and `std.sheet.Gusset(one.body, one, at: p, depth: 8mm, width: 8mm, punch: 1mm,
die: 1mm, of: steel)` a rib across the inside of the bend `one`, at `p` of its fold, `depth` measured
from the sharp inside corner square to its sloping face. `body` is all of the blank with it pressed
in, and with `bent: 0` the blank as it is. The sheet keeps its own thickness. Each claims what it
needs: whole sheet all round it, and numbers that can be pressed. A bead is straight and on flat
sheet; one that turns, crosses another or runs through a bend is not in the library yet. No syntax
is added.

**[0.388] A spline runs through one line.** `k := spline(through: l, start: u, end: v)`, l a named
line, is the cubic between its two ends, along `u` at the first and `v` at the last, and straight out
of an end given neither: a chain of one link, which could not be written and was refused ("`l` is
not one"). In a plane and in space alike. No spelling changes.

**[0.387] What holds of a curve's points may be claimed** (#1669). `claim every q in path: q
distance(<= 2mm) l` and `claim some q in path: …` ask of the drawing there is what the same
statement without `claim` ([0.350]) moves it to keep. They were refused (E001, E040). The verdict is
of the whole curve and no sample of it: the curve and the bound are enclosed over stretches that
cover it, rounding included. It holds where every stretch keeps the bound; it is refuted by a place
that breaks it, named with what it measures there and how far past its edge; and it is **not
proved**, which is no pass, where neither is shown, with the place and the reason. Lines, arcs,
circles, splines, computed curves and the traces of points held by plain relations are read so. A
curve that states a rate, an envelope, a free curve and a panel's edge laid flat are not yet, and
say so. A bound a curve only just keeps holds to the tolerance a stated one is held to. An
`every` or a `some` written on the line after a claim was taken for one of the claim's, and is read
by itself now.

**[0.386] `cw(a, b, c)` is written `ccw(b, a, c)`** (#76). The two said one thing: `c` to the right
of the ray from `a` to `b` is to its left from `b` to `a`. `cw` is refused where it is written, with
the line to write in the document's own points (`` `cw` is retired (#76): write `ccw(b, a, c)` ``), and
nothing prints or offers it. What a document solves to is unchanged. `sense: cw`, of an arc, an angle
or a quarter turn, stays: there it says which way, and has no other spelling.

**[0.385] A face with a spline in it is carried by a map** (#1717). `sec := prof mapped(o -> a, x ->
b) in n` was refused, E080, where a spline bounds `prof`. The image of a spline under an affine map
is the spline of its control points' images, with the same knots and weights: so it is carried,
weighted or not, by two pairs, mirrored, or by three. A curve is still refused.

An edge drawn against the loop is carried too, a line or an arc as well as a spline: the image's
corners were read as if every edge ran on round it, so a solid of the image was refused ("has no
length"). And a face holding a spline through a chain's corners, or over a point named after it, is
one a block walks: it was refused as "written with both corners and edges".

**[0.384] A circle may be closed out of arcs in a component.** Drawn as arcs that close on
themselves, or as arcs between points held on a circle, it was refused inside a component (E109,
naming some other statement), and drawn at the top level: the last arc's ends say what the others do.
What a declaration builds and the others imply at every pose is no fact too many now. Nor does it
place anything: a corner left free to run round the circle was hidden by it, and is E108 now. A
statement that repeats what others written say is E109 as before, and is the one named. (#1688)

**[0.383] A part's file keeps its own unit** (#61). A bare number in a file a document uses was read
in the document's unit, so a bar drawn 10 wide in millimetres was 10 inches wide in a drawing in
inches, and the file's own `unit` line said nothing. It is read now in the unit of the file it is
written in: its `unit` line, the one in its `preview` where that is the only one, else millimetres.
A number handed across a call is in the caller's. A file of `std` that names no unit takes its
caller's, as before.

A bare number of a file in another unit is refused where it is taken for a length,
`distance(2 * dims.bore)` (E103, naming the number and its line): write its unit, `bore := 10mm`. As
a count, a ratio, a `Scalar` or in a condition it is what it was, and so is any number between files
of one unit. A document whose files are all of one unit reads as it did; a part that relied on a
drawing in inches wants a `unit in` line.

An area is refused as a distance (E103) in a set's body and at an interval's high end too,
`{ q | o distance(<= 3mm * 1mm) q }`, `distance(in: (0mm, 3mm * 1mm))`, as it is in a row.

**[0.382] A strict comparison does not hold of one number.** `claim n > 0` and `claim n < 0` were both
theorems of `n := 0`: a claim's strict comparison was read as its closed one, `>=` and `<=`. Two
sides within 1e-9 of each other are one number, as before, and `<`, `>` and `!=` do not hold of
them, of values or of measurements: `claim n > 0` is refuted there, and `not (teeth < 12)` holds of
12. So `std.keys`' own claim, `d > s.over and d <= s.upto`, which held of a shaft on a row's lower
limit, refuses it: the row below is that shaft's. No spelling changes; a claim whose sides are equal
may change its verdict.

**[0.381] A set that says a prism or a revolution is read as one however it is written** (#744).
Each of these built the word's own solid, and yet a sketch on its faces was refused (E040), and an
envelope of `surface(S, e)` (E061). They are read now as `std.solids.Prism` and
`std.solids.Revolution` are:

- a set over another set: `{ p | p in std.solids.Prism(…) }`, `{ p | p in w }`, a family of one's own
  over a library word, `std.solids.Through` kept to a slab;
- a set written by hand in a component (`solid(k.w)`), and one over a component's set
  (`{ p | p in k.w }`);
- a number the set names itself (`lo := -t`), and both ends said at once
  (`p distance(in: (a, b), along: n) f`);
- ordinates along a world axis square to the section's plane, as `std.solids.Between` says them;
- a turn under a frame that turns about a line (`under: turn`), and one about a component's line
  (`under: k.l`). A component's own face turned about a line, `some t in (a, b): p in k.f at(under:
  ax) t`, was refused outright (E080) and is the revolution it says. The angle may be
  called anything: only `some t` was read.

The gesture that sizes a solid rewrites a set written by hand where it stands. A set known to be a
prism only once the drawing is solved is still refused a sketch, and now says that. No spelling and
no solid changes.

**[0.380] A plain number is asked for, and a unit refused** (#61). What [0.377] did for a coordinate,
for the other numbers that were read with their unit dropped, each now E103:

- a contact's place, pinned or seeded: along a line, an arc or a spline `t` is a plain number, so
  `p coincident(t == 5mm) l` is refused; along a curve it is what the curve runs over, an angle for
  one traced over an angle, and under a motion an angle;
- the interval a trace runs over, `trace(Lap(o, u: 0deg).p over u in (0mm, 9mm))` where `u` is an
  angle, as a parameter's was already;
- a count, `repeat 3mm` and `ring 3deg about o`, and an index, `p[1mm]`;
- an angle for a direction's component, `fix(dir == (1deg, 0, 0)) ax`. A length there is still read.

And a number a word does not read was dropped, `l equal(2) m` being `l equal m` and `l parallel(5mm)
m` being `l parallel m`. It is E040, "`equal` states no number", as `coincident` already said. So was a second number, `a distance(10, 20)
b` being `a distance(10) b`: it is E040 at the second. A bare number is read as before.

**[0.379] A sheet between a line and an arc, and a loft of a square to a circle** (#243). `skin :=
spline(ea, eb)` takes a line or an arc for either item, where it was E103: both edges are written over
the weights of the arc's own cubic, so `skin at s` is the arc at one end, the line at the other, and
between them the curve whose control points run straight from one's to the other's.
`std.stations.Ruled(square, round, s:)` is written over it, so a face of lines is lofted to a face of
arcs, `round` being the circle drawn as four. The weights follow the arc's angle as the solve finds
it. A line pairs with an arc of 180° at most and an arc with an arc of the same angle, under 240°;
the two edges' planes are parallel. What is none of these is E080, saying which; a whole circle is
refused with its cure, as many arcs as the other face has edges. A relation on the curve read of
such a sheet is E040 for now. A loft between faces of lines is what it was, leaning or not.

A point a block holds on a straight rail of a sheet, `q coincident skin.r0`, in the plane the sheet
is read in, is the control point of the curve read there: one point, where a second was drawn.

**[0.378] A sweep may be swept** (#1548). `solid({ p | some t in (a, b): p in x at(under: m) t })` takes
for `x` a solid that is itself such a sweep, or a body with one among its terms: a pin moved along
one way and that along another is the pocket it clears, and an arm's forearm turned about its elbow
and that about its shoulder is all the space the arm reaches. It was E080. No new spelling. Three
sweeps deep at most. It is read from its field, as any sweep no exact build is made of is: its
volume and size are off a mesh and said to be, a claim about it is judged, and a STEP file of it, or
of a body it cuts, is refused by name.

**[0.377] A number given to a coordinate is checked** (#61). A dimension's number was held to what its
slot is, `a distance(15deg) b` being E103, and a coordinate's was not: `fix(y == 15deg) p`, `fix(x ==
5mm * 2mm) p`, `hint((15deg, 0))` and `hint(r: 15deg)` were read as so many millimetres. Each is now
E103, "`y` is Length, and this is Angle". So are the numbers of a place, `hint(at: P, x: …, y: …)`
lengths, `by:` between two points a plain number, `turn:` and `bearing:` angles. A bare number is
read as before, and a direction's components are as long as they like, `fix(dir == (0, 0, 2)) ax`.

A seed that reads an axis's direction (`ax.z * 30mm`) reads a plain number, no longer a length. A
document that put an angle or an area in a coordinate says what it means: `fix(x == phi / 1deg * 1mm)`.

**[0.376] A marched body's drawn points may tie its moved ones** (#1637). A body traced over two
formals was refused, E103, where the relations held one of its points by more than would place it.
Such a point now moves with the ones it is held to: a contact kept on a surface by a normal drawn at
it, square to the sliding there. With it the line of contact of two gears on skew shafts is marched
in phase as a stated rate, as it was on parallel and on meeting ones: `rates/skew_contact.sv`, a
worm and a wheel with flat flanks, and `spiral_bevel/formate_contact.sv`, the pinion of `formate.sv`
from its contact alone. And a marched surface is refused where it folds also when a step of the
march comes down past the fold, which went unnoticed: the surface beyond, the other way round, was
taken for its own. Any other document that solved says what it said.

**[0.375] A point of anything is read at an instant.** `std.origin at(along: std.z) 5mm` is the point
5 mm up from the origin, and so are a plane's origin, a line's end and a point reached through an
instance (`std.top.origin`, `l.p1`, `post.spine.p1`) slid, or read `at(under: m) t`. Each was E040,
"`in` names a plane": only a point declared by name was read as one.

**[0.374] A chain drawn in a component is a path there too.** `std.stations.Along(route, up: std.z)`
on a named chain of lines and arcs was refused ("no such entity: `run`") wherever the chain is drawn
inside a component: used there, handed from there to another, or read from outside as `run.route`.
Each now rides the chain as one drawn in the file is ridden.

**[0.373] A line handed over is itself, whatever it is called.** A line or an axis the drawing names
`right`, `left`, `up`, `down`, `u`, `v` or `n`, given to a component, a set or a relation word that
measures along it (`along: l`, `level(l)`, l its formal), was read there as the direction word: a
distance along a leaning line `up` was held upright, and the drawing reported solved, and
`std.sets.HalfSpace(p, up, d: 0mm)` was refused (E062). It is the line. A component's own line or
axis so named may also be slid along, `x at(along: up) d`, where it was E040. No spelling changes;
a drawing that handed over a line so named may move, to where it says.

**[0.372] A face is carried along a path** (#243). `bar := solid({ p | some s: p in f0 at(under:
along.f) s })`, `f0` a face of the drawing, `along := std.stations.Along(route, up: std.z)` and `param
s` the path's own number, is what `f0` sweeps carried from where it is drawn, as `p in SOLID at(under:
along.f) s` has been of a solid: it was E040. The section stays where it was drawn, on the path or off
it, with its holes, and may itself read `s`. Under a turn or a slide the interval is written in place,
`some t in (a, b)`, as before.

**[0.371] A loft's side is read along any path in one plane, and over a chain** (#1576). A point
goes on the side of a face family, and a plane touches it, in three cases that were refused:

- along a weighted spline, where a plane was E061;
- where the section's frame is carried along its path by a rate, `std.stations.On` and `Minimal`
  round a bend, where both were E040. The path lies in one plane and `up` is square to it: the
  frame then keeps level, and is known at each station;
- on a family run over a named chain, `boundary(pipe.bc.side)`, where every face was E040. A point
  is on the link it starts nearest, and a plane on its point's. `start` and `end` are the chain's
  two ends.

Along a path that twists out of one plane, or with an `up` that leans in it, how far the frame has
turned is integrated from where the family stands, and the side stays refused (E040), saying so.

**A side is the one it is named.** The station drawn for a point on a side could settle facing the
other way, and the point was then on the side across the section, `da` for `bc`, with no word said.
It now faces as the family's own does. It starts at the place on the path nearest the point, so the
point moves out to the side and no longer along it.
**[0.370] The least of a number** (#74). `least L` states that no freedom of the drawing makes the
declared number `L` smaller, near where it is drawn (§9.13): the shortest ladder over a wall is
`param L: Length`, `length(L) ladder`, `least L`. It takes the freedoms `L` depends on, so the drawing
is held where `L` is least and a drag or a claim finds it there. A bound still only rules out: it is
`least` that moves, and the bound is where it stops. A bound may read a number `least` settles, which
was E040 where no equation read it; so may one at every point of a curve, and a limit along a
parameter: `every q in path: ground distance(<= eps, along: std.z) q` and `least eps` is the flattest
path the drawing's free numbers give. Where there is no least the solve fails and says why; where nothing
moves the number, W125.

**[0.369] Limits along a parameter move the drawing's numbers** (#74). `over t { m distance(>= 3mm,
along: std.z) guard }` requires the bound at every instant of `param t: Angle over (…)`, and the
numbers the document leaves free (`param h: Length hint(40mm)`) move, the least that does it, until
it holds. The report says where along `t` it is only just met; one that cannot be met fails the
solve and names the worst place, how far short it is, and what stands against it. It adds no
equation, so the freedoms it leaves are counted as before. A bound outside such a block still only
chooses a root, and `claim over t { … }` still only judges.

**[0.368] A STEP file of several parts gives each by name** (#1610). `use gearbox` where `gearbox.step`
holds an assembly names the set of all its parts, `gearbox`, each where the file stands it, and each
part within it: `gearbox.housing`, through an assembly in the assembly `gearbox.input.gear`, and of
several alike `gearbox.bolt[0]` on, in the file's order, `gearbox.bolt` being the set of those. Loose
solids are parts too, `gearbox[0]` on where the file names none apart. A name is the file's made one
the language can write (`M6 x 20` is `M6_x_20`, `side` is `side_`). `--where gearbox` lists every part
with the file's own name for it, its volume and its centre. Through 0.367 such a file was E072. A file of
one solid is as it was; there is no new notation, and a part's own axes are not yet a frame.

**[0.367] A swept claim over a measurement finds its worst place, and a window passes the start of a
turn** (#74). `claim over t { distance(toe, ground) <= 2mm }` was read at 37 places and said the worst
of those; a hump between two of them was missed, and the claim said to hold. It is now read at those
and wherever the drawing was followed to, and then closed in on about each low point: `refuted at t =
90 deg, read at 206 places and refined`. That is still a reading and no proof. A claim about solids is
judged at 37 poses as before. And where the parameter runs one whole turn a claim's window may pass
its start, `claim over t in (290deg, 410deg)` or `(-70deg, 50deg)`, which was E103; a drawing that
does not come round (a wheel geared two to one) has no answer past the end, and says so.
**[0.366] Solids bounded by cones certified.** A claim between solids is certified also where a bound
of a set is a cone, or a distance from one (`q not in { r | r distance(<= 2mm) { s | s not in cone } }`).
No verdict changes (#61).

**[0.365] A direction word a component also names is refused** (#1580). A component, or a relation
word's body, that names a line or an axis of its own `right`, `left`, `up`, `down`, `u` or `v`, a
formal typed `line` or `axis` included, and then writes that word as `along: right` or
`level(right)`, is E040, as a file doing so already was: the word was read, silently, though the
line was as likely meant. A drawing refused so is mended by renaming the line, `right` to `port_r`
say, and writing the new name where the line was meant and the word where the view's direction was.
What a file calls its own lines still says nothing of the components it uses.

**[0.364] A plane touches the side of a loft** (#1576). `v1 tangent(at: v1.origin)
boundary(body.sec.bc.side)`, beside `v1.origin in boundary(body.sec.bc.side)`, holds `v1` to what the
edge `bc` of a face family's section sweeps, a line, a circle or an arc: it was E040, a point alone
being read there. The point the plane touches at is said to be on the side, in either order, or it is
E040. The section runs along a line, an arc, a spline or a helix; along a weighted spline it is
refused by name (E061) for now. In the workspace, Constrain to plane takes a loft's walls too.

Two faults of a trace over a declared parameter are mended with it, each a wrong place with no word
said:

- A point placed on a spline at `t` was read on the one span the drawing stands on, whatever `t`
  was, so what was held to the trace further along solved to the wrong place.
- A point pinned at the parameter itself, `m coincident(t == t) g`, was read as standing still.

**A drawing with no solution is no longer solved by running off.** A solve could run a point out
until what it missed by was small beside how far out it was: 1.5 mm at 1.65 km, and *solved*. One that
ends far wider than it began is now judged over the size it began at.

**[0.363] A claim over a file's body may be undecided** (#993). `claim volume(<= 4559.24 * 1mm^3) part`,
`part` a body a STEP file gives or a solid made from one, is judged with the gaps between the file's
faces closed, and says beside the number what they can hide: `4559.26 mm^3 ± 0.053 mm^3 <= 4559.24 mm^3:
claimed, undecided within what the gaps between its faces can hide`. Nearer its bound than that it is
neither kept nor refuted, and `--json` gives its `holds` as null; further off it is judged as before.
Through 0.362 the gaps were left open, the number was up to 0.5% off, and it was said to be exact
(`± 0`). A solid drawn in Solvent has faces that meet as nearly as is read, and its claims are
judged as they were.

**[0.362] Features level with one another certified.** A claim between solids is certified also where
two features of one run on into one another: a rib level with the plate it is united to, an arm as
wide as the boss it leaves, a block standing out over another's edge. A turned face that reaches its
axis is proved square to what stands on it. An axis is proved where it stands also where it meets
another line (`a distance(0mm) b`) or runs between points of a frame. No verdict changes (#61).

**[0.361] A line touches a circle on either side, unless one is said.** `l tangent k` is
`|gap| = r`, as a distance from a line is a magnitude: both sides are solutions, and the circle
stays on the one it starts on. It meant `side: left`, unsaid and unwarned. **A drawing that relied
on that**: with the circle started on the left of `l`, nothing changes. Started on the right, it was
drawn across to the left, or came to a negative radius where its centre could not cross; it is now
solved on the right, where it was drawn. To have the left whatever the start, write
`l tangent(side: left) k`, which means what it did. In space the side was read off the drawing once
and kept; it is the start's there too.

**[0.360] A radius the drawing finds is never negative.** A circle through a point, or two that
touch, hold as well at a radius of −r, and a solve could end there and say *solved*: with `k` through
a fixed point and `k tangent j`, 13 of 60 starting radii did, and in 12 one circle stood inside the
other where they were to touch from outside. A radius that comes out negative now has its sign
turned; where the drawing holds so, that is all that changes, and else it is solved on from there.
**A drawing met only by a negative radius no longer solves**: `l tangent(side: left) k` with `k`
about a fixed point on the right of `l` gave a radius of −9mm, and is a conflict that names the
tangency, "the solve meets it only with a radius of -9mm, and no radius is negative".

**[0.359] `square` has one answer.** `P square(up: d) l` stands `P` with its `v` the way `d` runs and
its normal the way `l` does. It held both only as lines, so a plane that started turned over stayed
so. A drawing whose plane had settled facing against its line now faces along it.

**[0.358] Solids of sets and placed copies certified.** A claim between solids is certified also where
one is a set of points bounded by planes and cylinders (`solid({ q | q in Cylinder(ax, r: 5mm) … })`),
or a copy turned about a line or slid along one (`pin at(under: ax) 60deg`). Where a number stands is
proved from the equations that place it alone, so a claim in a drawing of any size may be. No
verdict changes (#61).

**[0.357] A part cut flat and bent.** `std.sheet`: `std.sheet.Bend(blank, fold, left, right, angle:
90deg, r: 3mm, of: steel)` is `blank` bent about the line `fold` between its edges `left` and
`right`, its `body` the whole blank with that bend in it, given to the next bend; with `bent: 0` it
is the blank, the flat pattern. The bends nearest what stays are made first, and one on what another
has bent is made on that bend's `flange`, its line the pattern's, `std.sheet.Carried(fold, one)`, or
drawn there. All past the line goes with it, or as far as `reach`. The part's finished sizes are distances from `near_corner` and
`far_corner`, and the flat length follows. It claims that the strip it bends is whole sheet, that
nothing is torn, and that no flange passes through the part. A library module: no syntax is added
(#1552). W113 is no longer said of a point carried by a motion (`a coincident b at(under: g) 0deg`),
which has no form in the plane. A body holding a bend, a
thread or a loft is mirrored, `body mirrored(side)`, where it was refused.

**[0.356] A plane touches a side over a spline, what a spline sweeps, and a drafted round side**
(#162). `v tangent(at: v.origin) boundary(boss.s.side)`, beside `v.origin in boundary(boss.s.side)`,
holds `v` to the side a spline `s` of a prism's face sweeps, or to what `s` sweeps about an axis:
both were E040, a point alone being read there. The point the plane touches at is said to be on the
face, in either order, or it is E040: off the face no one plane touches it. A drafted prism's side
over a circle or an arc is a cone, which a point is put on, a plane touches and a claim reads, where
it was E040. In the workspace, Constrain to plane takes all three. A drafted side over a spline and
a loft's walls stay as they were.

**[0.355] Curves known by how they run: `std.curves`** (#339). `Bending(from, along, k: k, s: s)` is
the curve that sets off from a point the way a line runs and bends by `k`, a number or a law in its
length `s`; `k: s / A^2` is a clothoid. `Towed(g, along, a: a, u: u)` is a point on a bar whose other
end runs along a path: a tractrix over a line, a trailer's axle over a bend. Both are written in the
language as it was. `Curvature`, one over a length, joins the quantities a formal may be typed by
(§3.3), beside `Area` and `Volume`: `k: 1 / 30mm` had no type to be given as.
**A nested instance handed the running number runs with its caller**: in `cl := Clothoid(…, s: 0mm)`
over `c := Bending(…, k: s / A^2, s: s)`, `trace(cl.c.p over s in …)` runs `cl`'s `s`. **This changes
what such a document means**: `c`'s alone was run, `k` standing at its drawn value, and the clothoid
came out a straight line with nothing said.

**[0.354] The modifier `centerline` is retired** (#76). An axis or a centre path is supporting
geometry, `construction ax := line(a, b)`, and how it is drawn is its drawing's: `style m.ax {
display: inline; dash: 12 3 2 3 }`. The word written before a declaration is refused with that, and
so is a drawing's `.centerline`, whose built-in dash goes with it; `centerline` alone is a name now.
Through 0.353 it was a second role beside `construction`, which nothing in the model read.

**[0.353] A turn runs from the lesser roll to the greater.** `Revolution(f, about: ax, from: 30deg,
to: 10deg)`, and the set it is, `some t in (30deg, 10deg): p in f at(under: ax) t`, are E040, as a
turn with one end at the face was already. Through 0.352 one with both ends off its face was built
between them, whichever stood first. Write the lesser first: the solid is the same. A trace still
runs either way (`trace(P(c).p over u in (90, 10))`), since a curve has a start and an end.

**[0.352] A solid runs over its path's own number.** Under a frame along a path, `param s: Scalar
over (0, 1)` serves `solid({ p | some s: p in tool at(under: al.f) s })` as it serves a face drawn in
the frame. Through 0.351 it was E103, "`s` is no angle", and the number had to be written `(0rad,
1rad)`, which still reads (#880).

**[0.351] A chain is a frame's path.** `route := bend -> tangent line(k1, k2)` and
`std.stations.Along(route, up: std.z)` make a frame that runs along the whole chain, its number from 0
to how many links it has, sliding along the lines and turning round the arcs; a tool cut under it is
built exactly. Two links that meet at an angle are refused by name, with the place. Through 0.350 a
chain given to `Along` was four errors from inside the library. **A line given to `Along` is run
along**: a solid swept under such a frame stood still, and a face drawn in it was refused, the line
taken for a turn's axis (#880).

**[0.350] A bound at every point of a curve, or at some** (#74, part). `every q in path: q
distance(<= 4mm) g` keeps the whole of a drawn curve, or of a trace, within 4 mm of `g`, and `some q
in path: …` one point of it: `q` stands for the curve's points and is no unknown, and the bound is any
that takes a point. It is a bound, so it adds no equation and takes no freedom, and it drives: a
drawing that breaks it is moved, along the freedom its equations leave, to the nearest one found
that keeps it, and the solve fails where none is found. A curve is read at 240 places and closed on
between them, and the report says so. Through 0.349 `every` outside a claim was E001, and `some`
outside a set. `minimizes` over a path is not in this.

**[0.349] A claim about solids certified.** `solventc` says of a claim between two solids how much
nearer than was measured they may come, proved: `claim pin clear(2mm) rod — holds, certified to
0.0011mm, measured 18`. It bounds what the solve leaves and what meshing a round surface leaves, for
solids of extrusions and whole turns, cut and united; what is not proved is said, `not certified: …`,
and one line beneath says that each solid's faces are taken as the kernel built them. A claim over a
sweep is sampled as before. No verdict changes.

**[0.348] A frame riding on a frame the drawing moves.** `in coupler.axes { wheel := frame; wheel
turns(2) coupler.axes.normal }`, `coupler` placed on a linkage a declared parameter moves, turns as
the coupler goes: what is swept, placed or cut in the plane `under: wheel`, or a point carried there
at an instant, is carried by both. **This changes what such a document means**: through 0.347 the
coupler was read as standing still and the wheel's joint alone was read, with no word said. A frame
with no joint in that block rides on the coupler too. A carried point is read `seen_from:` a frame
the drawing moves, E080 through 0.347. An instant read by more than one motion is stated by its
number; one the solve is left to find is E080, as is an envelope in space, a prism's side or a
meshing the solve holds under such a frame. **A solid stood at a frame's value**, `pin at arm`, or
slid along a line, in the block of a frame with a value of its own is E080, as a point there is:
through 0.347 it was built, and took no account of the block's value (#398).

**[0.347] A claim certified.** A claim that holds is a *theorem* by a test in floating point: within
the solve's tolerance, adding no rank. Now `solventc` also says how far out it can be, proved:
`claim theorem: claim P1 distance(50) P2 — certified to 3.5e-15`. The drawing's equations are
enclosed by interval arithmetic about the solved pose, so the claim is out by no more at a pose
where they hold exactly. A claim resting on a spline, a trace or an analysis, or on equations that
depend on one another, says *theorem* as before. `--json` lists them as `claimsCertified`. No
verdict changes.

**[0.346] A traced curve cuts a profile.** `conj := envelope(path over t in (0deg, 360deg), under:
cam_a, seen_from: cam_b)` takes a traced curve for its tool (§6.15.1), a component's point, `path :=
trace(leg.m over u in (0deg, 360deg))`, or a point followed along a declared parameter, `trace(m over
u)`: a four-bar's coupler curve cuts its conjugate, and a contact on that solves a link left unknown.
Through 0.327 it was E080, "a traced curve cannot cut yet" (#70).

**[0.345] A union that fills a cut is said** (#993). A union drawn over its own body's faces
(`p distance(<= 6mm, side: outside) part.low.near`) acts on the body the other terms make, so it is
joined after the cuts, and fills a hole it meets. The order is as it was; the statement is now
warned, W124, naming the cut and the way out: draw it over the faces of a solid the body is made of
(`low.near`, or `bracket.faces` on a body a file gives), and it is cut too. A round's own fill, and a
set that reads the cut's faces, say what they mean and are not warned of. Through 0.344 nothing was
said.

**[0.344] A set said by a block alone.** `solid({ p | repeat a in kept { p in a.side } })` is the points
within every face of `kept`, where through 0.343 it was E040, "states no number for `inside` to bound",
unless a bound stood beside the block too (#993).

**[0.343] The faces of a region over a body's faces.** `raised := solid({ p | p distance(<= 6mm,
side: outside) low.near; p in low.south.side; … })` has faces, each called what the face it lies on
is: `raised.near`, `raised.south`. So its edges are rounded, `round(r: 1mm) raised`, and those of a
body it is put on, `part.raised.near round(r: 3mm) part.raised.north`. Through 0.342 every plane of
it was called `far`, one face, and none was listed: `round(r: 1mm) raised` made nothing and said
nothing, and a round over the whole body rounded only the edges it shares with the body's other faces
(#993).

**[0.342] A roll along a path says its unit.** `solid({ p | some t in (0, 1): p in tool at(under:
along.f) t })`, with `along.f` a frame along a path, is E103 naming what to write, `1rad`; so is
`tool at(under: along.f) 0.5`. Through 0.327 the bare number was read in degrees, as a turn's is, so
the tool stopped a 57th of the way along its path and nothing said so (#880).

**[0.341] A face turned about a line off its plane.** `some t in (a, b): p in sec at(under: ax) t`,
and `std.solids.Revolution(sec, about: ax)`, which is that set, are the solid they say wherever `ax`
stands but square to the face: built exactly, whole or in part. The face stands clear of
the plane through `ax` square to its own, on one side of it, since past it the sweep meets itself,
and one square to `ax` sweeps no volume, each refused saying so. Through 0.340 a line off the face's plane
was refused, E081 or E080. No syntax is added (#49).

**[0.340] A curve claimed on faces of several surfaces** (#1394). `flats := { a | a in body.faces;
a perpendicular std.z }`, `claim every q in score: q in flats`, holds where the curve is on one of the
set's faces, whatever surface each lies on, and refuted says how far off the nearest it comes. Through
0.327 it was E040, "`flats` has no one side", which is what a point's `.side` asks for. Stated,
`score in flats` is E040 still, since a curve is laid in one surface. How far off a curve is said to
come is now the most it comes and not the most at the places looked at: a score 60 mm long over a
hole of 3 mm radius is 3 mm off, wherever along it the hole is.

**[0.339] A file's body stands where it is read.** `in f { part := solid(bracket) }`, `bracket` a
STEP file's, stands the body on `f`'s origin and axes, as `fix((1, 2)) p` there is read in them; so a
component's body reads it in the frame each instance stands in (`Holder() in f`, `Holder()
mirrored(front)`), and a `ring` turns its copies. Through 0.338 every read but one at the world was
E106. A body given to a component as an argument, and a set or a body made of it, stand where they
were made, as they did. A read under a drawn plane, which is no frame, stays E106 (#993).

**[0.338] A joint's `->` stands once, before its words** (#76). `A -> tangent B` and
`A -> round(r: 2mm) B`; the marker after the words, `A tangent -> B` or `A -> tangent -> B`, is
refused at that marker with what to write. The three spellings said one thing.

**[0.337] `-> tangent` between two arcs.** An S-bend is a chain: `line(a, b) -> tangent arc ->
tangent arc(sense: cw) -> tangent line(c, d)`. Between two arcs the word is the tangency at the
point they share, what `a tangent(at: p) b` has said since 0.224 — their centres and the corner on
one line — in a chain, between names (`a -> tangent b`) and half and half, where it was refused.
The walk runs on through it (0.273): `sense:` says whether one arc turns inside the other or beside
it. `a tangent(at: end) b`, at the first arc's own end and with no `->`, holds either way, and the
hint picks (#952).

**[0.336] What is made in a moving frame's block is read as that frame sees it.** `in blank { cut :=
envelope(tool over t in (a, b), under: cutter) }` is what `seen_from: blank` gives: an envelope, a
meshing, a solid placed or swept, and a face swept in a region, as a point drawn there already was.
A tool at rest moves past the block and needs no `under:`. **This changes what such a document
means**: through 0.335 the block was not read, and the shape was the one seen from the world, with no
word said. `seen_from:` stays, and beside a block names the block's frame or one riding on it; another
is E080. A point read `under:` a frame there is the world's, as it was (#398).

**[0.335] A point carried by a frame the drawing moves.** `y := m at(under: coupler.axes) 90deg`,
`coupler` placed on a linkage a declared parameter moves, is a point the solve holds to, as one a
joint carries is: at an instant stated, written over an unknown or solved for, in space or in a view,
and a plane read at one. A number of the drawing solves through it. Through 0.334 it was E080, and is
still where it is seen from a frame that moves. A trace is held to over the relations its point
stands on alone: through 0.334 a frame on the coupler, or a part drawn about the point, could make
the relation E061 (#398).

**[0.334] A point stated at a place on any path starts there.** A point nothing seeds, stated at a
known place on a line, an arc or a spline (`m coincident(t == 0.3) g`), starts at that place, as one
on a traced curve has since 0.278. So a station of `std.stations` starts standing on its guide. A
sketch on the end of a loft along a spline stays where it was drawn, where the solve swung the
station into place and carried the sketch with it; and `OnArc`'s plane has its `u` running out from
the arc's centre, as it says, where through 0.333 it could come to run in, and a section on it half
round. A place bounded, `t in (0.2, 0.4)`, is no one place, and such a point starts where it did.
What a drawing states is unchanged, but where it has several solutions the one found may be another.

**[0.333] A rounded corner turns the way its sides meet.** A round's corner turns the way its two
sides meet there in the solved figure, and a hint chooses the turn only where the statements leave
both open. Through 0.332 the turn was read where the drawing is seeded, so an outline whose
ordinates and dimensions place every corner still wanted a hint at each: with none, a round could
be stated turning the wrong way, and the drawing did not solve (#904).

**[0.332] A joint's value is its movement, and is read** (#398, D). `fix(value == v) f` states how
far the joint has moved: the angle a turn or a screw has turned, a screw's travel being its advance
by that, and the length a slide has gone. `a.value` reads it in any dimension, another joint's value
included, so `fix(value == -0.5 * a.value) b` turns `b` half as far as `a`, the other way, and `a
turns l`, `a spins o` and `a slides l` leave out the number a value replaces. Joints reading one
another are solved together where their values are linear in each other (E103 where they are not, or
settle nothing); a joint stating no value is read where its ratio and advance put it at the roll
asked, so a train may be written as relations between values or by `ratio:`, which stays.

Through 0.331 a value was the instant of the roll the joint stood at, and `a.value` was E103. The two
agree at ratio 1. Elsewhere the statement is now an error naming its replacement, and nothing
changes in silence: `b turns(-0.5) l` with `fix(value == t) b` is E040 (write `b turns l`, `fix(value
== -0.5 * t) b`), and `f slides(12mm) l` with `fix(value == 360deg * x) f` is E040 (write `f slides
l`, `fix(value == 12mm * x) f`).

**[0.331] Retaining rings for shafts and bores to 100 mm** (#904 C10). `std.retaining` holds DIN 471's
rings of normal type for shafts of 8 to 100 mm, `din471_8` to `din471_100`, and DIN 472's for bores of
10 to 100 mm, `din472_10` to `din472_100`, where it held four rows. Each number is one that two
published tables of the standard agree in; bores of 78 and 82 mm, where they do not, are left out. A
row is now the table's own columns, `{d, groove, m, t, band, lug, hole}`, where it stated its eyes' size
and circle, which the standard does not give, and a negative band in a bore: a ring runs outward or
inward as its groove is smaller or larger than `d`. A ring's groove is `m` wide, as the standard cuts
it, where it was as wide as the ring is thick, and the ring stands against its far wall. A document
that wrote a row of its own restates it.

**[0.330] Bearings for shafts of 10 to 100 mm** (#904 C10). `std.bearings` holds ISO 15's deep-groove
ball bearings in five series, `b6800` to `b6820`, `b6900` to `b6920`, `b6000` to `b6020`, `b6200` to
`b6220` and `b6300` to `b6320`, where it held four rows. They are read from Koyo's catalogue
(CAT.203EX), which a second published table agrees with in every row; 6819, which the catalogue does
not list, is left out. A row is now what ISO 15 states, `{d, D, B}`: its `balls` and `dw`, the
maker's and not the standard's, are gone, and a bearing's balls are drawn by a rule from its size. A
document that wrote a row of its own drops the two.

**[0.329] A relation holds to a point followed in space.** `path := trace(m over t)` of a point no
plane holds is a curve in space to every relation: a point on it, at an instant (`y coincident(t ==
90deg) path`) or where the solve finds it, in space or drawn in a plane, a line tangent there, and a
free value of the drawing solved through it. Through 0.328 a relation naming one was E061 (#398).

**[0.328] A relation at an instant of a followed drawing.** A point on a trace at an instant may be
tied to the mechanism besides: `y coincident(t == 90deg) path`, `swung := line(d, y)`, `ground
angle(100deg) swung` solves a number of the drawing so the rocker stands at 100° when `t` is 90°.
Through 0.327 the relations tying `y` were read as moving with `t`, and the drawing was E061, `y`
being a number they leave free. Only the traced point left free is E061 now (#398).

**[0.327] A set of an envelope's points is drawn.** `Sec := { p | p coincident flank }` with a point
on it in a view, `q in Sec`, draws the curve the view cuts from the envelope; with `q` in space it
draws the sheet, and of a meshing the path of contact. It runs past the roll its `over` states, as a
contact does, and `p coincident(t in (a, b)) flank` ends it. Through 0.326 the report said it found a
place on neither a spline nor a curve, and nothing was drawn (#106).

**[0.326] A place bounded on an envelope and a meshing** (#109). `p coincident(t in (a, b)) flank`
and its one-sided forms hold the roll a point meets an envelope at, and the phase it meets a meshing
at, within an interval, and choose the contact by it; a bare `p coincident flank` is held to no
interval, that of its `over` included, as it was. It serves a prism's generated side too, met from any
view. Through 0.325 it was E040. **A roll pinned is in degrees**: `p coincident(t == 10deg) flank`
of an envelope in space was read as 10 radians, where a meshing's phase and every other roll are in
degrees.

**[0.325] A place bounded on a curve in space** (#109). `p coincident(t in (a, b)) k` and its
one-sided forms take a curve traced in space for `k`, a spline through points in space with it, as
they took a curve drawn in a view: the interval, in the curve's own formal, chooses which crossing
the contact takes, alone and in a set's body. A traced surface, whose place is two numbers, is
refused by name (E040). Through 0.324 every traced body was E040, "not bounded yet".

**[0.324] A set whose body makes an arc or an axis is drawn.** `S := { p | t := point in std.front;
k := arc(p, t, f); t coincident l; l tangent(at: t) k }`, the centres of the arcs that touch a line
and end at a point, is drawn as its curve from a point on it, and so is a set placed by an `axis` its
body makes. Through 0.323 the report said the body made one of its own, and nothing was drawn (#106).

**[0.323] A distance from an axis** (#904). `p distance(5mm) std.y` puts a point 5 mm from an axis's
line, measured square to it in space whatever view the point is drawn in: what `distance` already
said of a line across views, now of `std.x`, `std.y`, `std.z`, a frame's axes and any drawn. It is a
magnitude, so it takes no `side:`; it may be bounded (`<= 5mm`), claimed and measured (`claim
distance(p, std.y) <= 5mm`), and it places an axis that nothing else does. A set's body reads it as
a cylinder, so `std.sets.Cylinder(std.y, r: 5mm)` needs no line drawn along the axis. Through 0.322
it was E040, "`distance` does not relate a point to an axis".

**[0.322] A copy in a copy is named by an index of each block.** `hole` in a `repeat 3 as j` within
a `repeat 2 as i` is `hole[i][j]`, the outermost block first: in a reference (`line(p[0][2], p[1][0])`,
`part.far round(r: 1mm) part.hole[1][2]`), in a report, in `--where` and `--solid`, and in an
exported file. A `cycle` and a `ring` give an index as a `repeat` does, a `when` gives none. Through
0.318 such a copy was published by its inner index alone, so `hole[0]` stood for one hole of each
outer copy: a `repeat` over the faces of a body with six holes made three copies for them,
`part.hole[1]` in a round took two, a point was reported by its internal key, and no reference
reached one copy. `hole[1]` for such a name is now **E101**, listing the names, and `part.hole` is
still every copy's. An instance a copy holds is reached with the index of what it repeats,
`row[1].hole[2]`, which was published and could not be written. No report, diagnosis or refusal says
an internal key: a conflict in a copy is `a[0] distance(5) b[0]` where it was `#8.0.a distance(5)
#8.0.b`, and the pieces of a round named `port_rim` are `port_rim.taken[0][1]`. `--solid` takes no key: where
two solids go by one name it is `pad[0] (1)` and `pad[0] (2)`, in the order they are written.

**[0.320] A claim over a set of faces.** `claim every b in bores.faces: radius(b) >= 3mm` says a
condition of every face of a set, a path or a solid, any condition a set of faces asks. It is judged
where the drawing solved, holds or is refuted there, and names the face that refutes it with what it
measures: `refuted by `part.drill.hole` (and 2 faces more), of 9 faces: radius(b) = 2.5 mm`. A plane has
no radius, so over `part.faces` that claim is refuted by one: name the set. Through 0.319 it was E001,
`every` in a claim reading one solid within another alone (#993).

A condition of faces names a copy by its index, `a in part.pin[1]`, `b == part.pin[i + 1].k`, as any
reference does: through 0.319 the `[` was E103. And a path that names no face of its solid is **W116**
wherever a set or a claim of faces reads it, `not (b in part.dril)`, and in a set of points,
`{ p | p in part.edges }`: each was silent, and held of nothing or of everything.

**[0.319] Of every face of a set.** A set of faces' condition may ask of every face of another set, or
of its own: `deck := { a | a in flats.faces; every b in flats.faces: area(b) <= area(a) }`, the largest;
`pilots := { a | a in bores.faces; every b in bores.faces: radius(a) <= radius(b) }`, the smallest holes;
`every b in part.faces: b == a or not (b meets a) or b parallel std.z`, a face all of whose neighbours
run along z. It holds over no face, and passes over a face a Boolean ate. Through 0.318 no condition
compared a face with more than the ones it named (#993).

`.faces` is written wherever faces are meant: `flats` alone is points, those on its faces. So `{ a | a in
flats; a perpendicular std.z }`, a set of points asked how a face lies, is E040 where it is written,
naming `flats.faces`. Through 0.318 it was said only where the set was used, and an unused one passed
in silence.

**[0.318] What a face measures.** A set of faces' condition reads a face's radius and its area:
`bores := { a | a in part.faces; radius(a) == 3mm }`, `lands := { a | a in part.faces; a perpendicular
std.z; area(a) > 100mm^2 }`. The radius is a cylinder's or a sphere's. A face with no one radius is
chosen by no comparison of it, `radius(a) != 3mm` included; `not (radius(a) == 3mm)` holds of it.
Through 0.316 `radius(a)` there was E107 and `area(a)` an unknown function (#993).

**[0.317] A plane touches a prism's round side** (#162). Over a circle or an arc,
`v tangent(at: m) boundary(boss.rim.side)` holds `v` to the side at `m`, as on any cylinder, and
`claim q in boundary(boss.rim.side)` is read; both were E040, where 0.280 let a point alone be put
there. In the workspace, Constrain to plane takes the side. Over a spline it is still a point alone.

**[0.316] Sets of faces.** `top := { a | a in part.faces; a perpendicular std.z }` is the set of the
faces of `part` of which its conditions hold, and is read wherever a path naming faces is: `top
round(r: 1mm) part`, `repeat a in top`, `a not in top`, `q distance(<= 1mm) top`, a `face`
argument, a scenario's `fixed top`. The faces are of a solid, of a path (`part.plate.faces`), or of
another such set, and `part.faces` written alone is all of them. So a face of a body a file gives, which has no name to write, is given one: `wall := { a
| a in part.faces; p in a }`, `plug := solid({ q | q not in wall.side; … })`, where through 0.315 the
whole edit stood in nested blocks. `.side` of a set whose faces lie on several surfaces is E040; a
set no face is in is W116, with the face nearest being in it and the condition it breaks; sets of one
another, or of the faces of a solid made with it, are E003 (#993).

A solid over faces it makes itself (`thin := solid({ q | q in part; q distance(>= 1mm) thin.near
})`) is E041, where it ended the program. A round in a block over faces (`repeat f in part.drill { f
round(r: 1mm) part }`) is no longer said to make nothing (W120) where it makes its edges. A member
`faces` written past a solid, where the solid names no face so, is now this one, where it was a name
that named nothing.

**Retired: a `when` over faces.** `a meets b`, `a parallel l`, `a perpendicular l`, `c in B`, `p in
a` and the identity of two faces are a set's conditions and no `when`'s, which is left to numbers and
to whether two names are one entity. `repeat b in B { when b != a and a meets b { … } }` is
`beside := { b | b in B.faces; b != a; a meets b }`, then `repeat b in beside { … }`, and the old
spelling is E100 naming the new. `std.rounds` and the examples are so written, and every body they
make is the one it was. In a condition, `a.side == a`, which never held, and `p in part`, a point
among a solid's faces, which never did, are E103 (#993).

**[0.315] A spline cuts a profile.** `conj := envelope(cam over t in (0deg, 360deg), under: cam_a,
seen_from: cam_b)` takes a `spline` for its tool, as it takes a line, a circle or a formula curve
(§6.15.1): a cam drawn through its points cuts its follower or its mate, and a contact on the profile
moves the cam's control points. A closed spline is cut with across its seam; past an open one's end
there is no cut; a corner in its knots is E080. A profile now reads up to 127 coordinates, its tool's
and its motion's, where it read 15. Through 0.314 it was E080, "a spline cannot cut a profile in the
plane" (#70).

**[0.314] `std.stations.OnLine` is retired** (#367). `std.stations.On(g, up: …, s: s)` stands on a line as
on any path, and along a straight guide its frame cannot turn, so nothing is integrated and it is the
same station in the same time. A document that writes `OnLine` is told so (E103). It read the same
arguments, so the name is the whole change.

**[0.313] A thing slid along a line, by a length** (#1056). `x at(along: l) d` is `x`, a solid, a
frame or a point, where a slide of the length `d` along the line or axis `l` puts it: `repeat 150 as
i { course := one.body at(along: std.z) 7mm * i }` is a stack of one brick, each course a copy of
the one part, with no frame and so no unknown. It is `at(under: f) τ` of a frame that slides along
`l` (§6.14), its instant said as the length it is, where through 0.312 a frame that `slides(360mm)`
had to be declared and the length written in degrees. A number that is no length is E103; `along:`
beside `under:` or `seen_from:` is E001.

**[0.312] Which side a line touches a round on, at its own end** (#904 B6). `l tangent(at: p1,
side: left) c` is the tangency at `l.p1` and the centre on `l`'s left: `at:` states the equation and
`side:` the orientation, `ccw(l.p1, l.p2, c.center)`, or `cw` for `right`. Alone, `side:` is the
equation it was. A claim may say either and not both. Through 0.301 the two together were E040, and
a drawing wrote the `ccw` itself.

**[0.311] Two lines on one line** (#904 B5). `a coincident b` between two drawn lines holds both
ends of `b` on the endless line through `a`: two equations, whichever way each runs, and the two need
not touch. Two that share an end state the far end's alone. It may be claimed, and between lines of
two views it is said in space. Through 0.301 it was E040, and a drawing said it of each end.

**[0.310] What an instance drew, and a solid, mirrored by name** (#1056). `right := left
mirrored(side)` takes an instance or a solid the body has, and an arc or a circle, beside the point,
the line, the spline and the sheet of [0.238]. An instance's image is the image of what it drew,
what it was given included, so `left := Panel(sill, plate)`, hung between points of the drawing, has
its other hand: `right.nose` and `right.body` are the reflections of `left`'s, with no unknown and
no row. Through 0.309 each was E112. `Panel(sill, plate) mirrored(side)`, a call given an entity, is
E112 still, and its message names the form that works.

**[0.309] A set's numbers and names are read where the set is, in a solid as anywhere** (#744). A
family of sets in a file of its own reads that file's constants (`p distance(>= -wall, along: n)
section`, `wall := 7mm` beside it), and a set made in a component and named from outside it,
`solid(q.w)`, keeps the section, the axis and the numbers it was given there. Until this entry a solid
of a set that says a prism or a revolution read each again where the solid is written: built without
a word from the caller's `wall` or `sec` where there was one, E101 where there was not. And a family
whose numbers are worked from its formals (`-t`, `tan(angle / 2)`) is sketched on and has named
sides as the word saying the same solid has.

**[0.308] The four forms of a spline** (#904 C10). `std.splines` holds the rest of ISO 4156's basic
racks: `FormSpline(std.splines.fillet45, m: 1mm, Z: 19, …)` takes its form first, as a key takes its
size, one of `flat30`, `fillet30`, `fillet37_5` and `fillet45`. `Spline(m: 1mm, Z: 19, …)` is [0.294]'s,
the flat root at 30 degrees, and a call to it is written as it was. The hub's roots, at its major
diameter, are drawn sharp in every form.

**[0.307] Fine threads, and threads with clearance** (#904 C10). `std.threads` holds every size of
ISO 262 from 3 mm to 64, coarse (`m36`) and fine (`m10x1_25`, a point in a pitch written `_`), and with
each its pitch's fundamental deviations from ISO 965-1, `e`, `f` and `g`. `Thread` takes the two its
parts are cut to, `es` for the rod and `EI` for the hole, none unless said: `es: -std.threads.m20.g`
is a rod's of class 6g, with the clearance the class leaves it. It says the diameters to turn and
to bore, `major` and `minor`. The grade, how far below that a part may be, is not drawn.

**[0.306] Shaft seals up to 400 mm, and their bore's chamfer** (#904 C10). `std.seals` holds the
rest of ISO 6194-1's sizes, `seal55x72x8` to `seal400x440x20`. The bore a `LipSeal` cuts is 1.2 mm
deeper than a seal wider than 10 mm, and its mouth is opened by the lead-in chamfer the standard
asks for, at the middle of each of its ranges: 0.85 mm long, or 1.35 for the wider, at 20 degrees. A
housing drawn with [0.298] loses that little more at its bore's mouth.

**[0.305] Keys for shafts up to 500 mm** (#904 C10). `std.keys` holds the rest of DIN 6885-1's
rows, `key14x9` to `key100x50`, for shafts past 44 mm and up to 500. They are read from ISO/R 773,
whose table two published tables of DIN 6885-1 agree with in every row, [0.293]'s included.

**[0.303] A curve on a face** (#1394). `score in plate.body.far` puts a drawn line, arc, circle or
spline on a face of a solid, bounded by the face's edges: a score, a bend line, the outline of a
weld. It lays the curve in the face's plane, adding no row where the plane it is drawn in holds it
there already, and whether it keeps within the edges and off the holes is read on the exact face once
the drawing is solved. One that does not is a drawing broken, said with where the curve leaves the
face and over which. So stated, the curve is a mark on the part and goes with it into STEP and glTF;
one that only happens to lie in a face goes nowhere. A set of faces on one surface is such a face. `claim every q in score: q in plate.body.far`,
or `claim score in plate.body.far`, checks as much, states nothing and marks nothing, and reads a
cylinder's side, a cone's, a sphere's and a torus's too. Before it each was E040, "a point is
drawn on `boundary(plate.body.far.side)`", which is the surface the face lies on, run on for ever. A
point in a bare face still is.

With it, a face is read wherever its solid was made. A side whose edge a component inside drew
(`boundary(box.body.ab.side)`, `box.body` over `sq.f`) was E101 in names nobody wrote; a face of a
mirrored instance read from outside is its image's, where it was the unmirrored body's; and the
straight runs of a face given by corners are sides read by the names they have, `close0` on. A name
indexed twice, `m[0].score[1]`, is copy 1 of what a block inside `m[0]` repeats, where it was E101.
A claim on a face there is none of is E040, listing those there are, and no longer undecided.

**[0.302] §10's `path` is retired** (#338). `path outline: ccw = a -> b ~C~ c`, a named and oriented
traversal of points already declared, was in the specification from 0.1 and parsed by nothing. A
contour is a chain (§6.6): bound to a name, closed by `-> close`, an arc walked clockwise by
`arc(sense: cw)`, and carried from copy to copy by a block's body that ends mid-joint. `rev` is no
keyword, and E011, E012 and E013 are withdrawn. No document changes. Two spellings asked for beside it
are not added, the language having both: a line's direction from the view's `u`, which is
`std.x angle(30deg) ab`, and a step `from:` a line or a point, which is `from: along.axes` with
`along := std.Turned(ab.p1, ab.p2)`.

**[0.301] A hexagon names its outline** (#1375). `std.shapes.Hex` gives its corners `v[i]`, its
edges `e[i]` and its closed outline `loop`, so a nut is `std.solids.Prism(face(hex.loop, holes:
bore), …)`. It is a `ring` of its own and no longer wraps a `Polygon`: what was `hex.p.v[i]` and
`hex.p.e[i]`, which `--lint` reported as W204, is `hex.v[i]` and `hex.e[i]`, and `hex.p` is E101. A
`Polygon`'s outline is the `face` of its edges, `face(poly.e)`, whatever its count.

**[0.300] A part stood by two of its axes.** `std.place` gains `g stands(z, y) p`: `g`'s origin on
`p`, its z along `z` and its y along `y`, so a crank whose bore is its own y is `shaft stands(z:
throw, y: std.y) centre`. Through 0.299 it was `seats` with `turn: -90deg`, a number no design has,
and `0deg` there solved a quarter turn round (#1370). By z and x it is `seats(turn: 0deg, up: …,
east: …)`, as it was. The language gains no form, and every solved position is unchanged.

**[0.299] A clearance below none is a press fit** (#539). `claim bush clear(-0.03mm) eye` says what
`clear(d)` says of any `d`, the distance negative inside the second solid: no point of `bush` is
deeper than 0.03 in `eye`. It is decided by the exact solids. The check of every pair,
`--interference`, leaves out a pair whose claim holds and counts it, over a parameter at every sample.
Through 0.298 a negative clearance was accepted and refuted by any overlap.

**[0.298] Shaft seals** (#904 C10). `std.seals` holds ISO 6194-1's rotary shaft lip seals for shafts
up to 50 mm, `LipSeal(std.seals.seal20x35x7)`, its outer face its datum: `s.seat seats_in st.seat`
stands it in a housing's face and cuts the bore it is pressed in, 0.9 mm deeper than it is wide. It
is drawn as the room it fills, its lip and case the maker's.

**[0.297] How a material fails.** `iron := material(E: 110GPa, nu: 0.26, tension: 200MPa,
compression: 700MPa, fails: mohr)` states the criterion a `safety` of what is made of it is read by:
`vonmises`, which a material that does not say fails by and every material did through 0.296,
`tresca`, both over the `yield`, or `mohr` (Coulomb and Mohr's) over two new properties, `tension`
and `compression`. `safety` is written as it was. A strength the criterion reads and the material
does not state is no answer, and is named; another word is E103.

**[0.296] A component of stress at a point.** `claim stress(d, along: std.z) >= -90MPa` reads the
normal stress a solid bears at the point `d` in a direction: a pressure, a tension positive, with its
error beside it as every output's is. `along:` is always written, and the point is a point (E040).
It is answered over a solid read in its plane or in three dimensions, and has no answer on a sharp
re-entrant edge or on a frame. It is judged, and drives nothing yet.

An edge drawn parallel to the plane its prism's face is drawn in, and off it, is now itself where a
scenario names it: `pinned waist along: std.y` holds the points of the plate's middle line, and not
the wall it runs round, which is what it held through 0.266. An edge in the face's own plane still
names its wall. A force along such a line has no answer yet, where it was spread over the wall. Two
requirements of one point inside a region read in its plane, `deflection(q, along: std.x)` and
`deflection(q, along: std.z)`, are both answered: the second left the region unmeshed.

**[0.295] Screw threads** (#904 C10). `std.threads` holds ISO 68-1's basic profile at ISO 262's
coarse sizes, `m3` to `m30`, and a bicycle's two, `bsa` and `pedal`: `Thread(std.threads.m20, L:
80mm, through: 40mm, hand: 1)`, joined as a key is, `t.seat seats_in st.seat` cutting its groove
round the rod and `t.way grooves bore` the one round the hole, both about one middle and in step.
`hand: -1` is left-handed. Rod and hole have the one profile: no tolerance class, and no clearance.

**[0.294] Involute splines** (#904 C10). `std.splines` holds ISO 4156's side fit spline of 30° and
a flat root: `Spline(m: 1mm, Z: 19, d: 20mm, L: 20mm, through: 32mm, es: 0mm)`, joined as a key is,
`s.seat seats_in st.seat` cutting its teeth in the shaft and `s.way grooves bore` its spaces in the
hub. Both are cut by the standard's basic rack rolled on the pitch circle, so the root fillets are
the ones it leaves; the diameters are its table 2's. `es` is the fundamental deviation the fit
gives the shaft, a number the drawing states: the tolerances are not in the library.

**[0.293] Parallel keys and their keyways** (#904 C10). `std.keys` holds DIN 6885-1's keys for
shafts past 6 mm and up to 44 (`key2x2` to `key12x8`), each row the shafts it is for, its section
and how deep its way is in the shaft and in the hub. `Key(size, d: 20mm, L: 25mm, through: 32mm)`
is the round-ended key and its two ports, joined by the words there are: `k.seat seats_in st.seat`
seats it in the shaft and cuts its way there, `k.way grooves bore` cuts the hub's. A key in a
shaft its row is not for is a claim refuted. The rows past 44 mm are left out until a second
source is read for them.

**[0.292] More sets are drawn from a point on them** (#106). A curve is now followed where the body puts
its point, or a point of its own, on a drawn spline or curve (`{ p | p coincident s }`, a spline
raised by 5mm), where it measures from a set by a foot (2mm off a cone), and where the point is drawn
in a frame with axes of its own. A curve's ends are ends of the set. Through 0.287 each was refused by
name.

**[0.291] A face chosen by a point on it.** `when p in a { … }`, `p` a drawn point and `a` a face a
block runs over, is made where the point is on the face, so a face of a body a file gives, which
has no name to write, is chosen by where it is: `repeat a in part { when p in a { a round(r: 1mm)
part } }`. A point on none of a solid's faces is W122, with how far off the nearest is. A given
body's faces are run over as any solid's, by `parallel`, `perpendicular` and `meets` too; through
0.290 a block over them made nothing and said nothing, so `round(r: 1mm) part` left every edge sharp
in silence (#993). `p in a` of a point was E103, "names no faces", through 0.290. A path past a face
(`p in a.side`, `a not in a.side`) is E103: it names no face, and `in` it never held, `not in` it
always did, with nothing said.

**[0.290] A `when` that measures the drawing.** `when length(wall) > 96in { … }` makes its block
where the condition holds once the drawing is solved: a splice where a rafter is longer than a board.
It is read as a measured count is (0.289): solved without the block, decided, and refused (E107)
where the block itself turns it. 96in measured off a solve is 96in, never more. A condition that also
asks of faces (`a meets b`) may not measure. Through 0.289 a measurement in a `when` was E107
(#1056).

**[0.289] A count that measures the drawing.** `repeat ceil(length(rafter) / 7in) as i { … }` makes
as many copies as the rafter has spacings, where the drawing solves: siding courses up a slope, studs
along a wall whose length nothing states. A `cycle`'s count and a `ring`'s may measure too. The
drawing is solved, the count read, and the block made with it; a count its own copies change is E107.
What stands at the end is written, `floor` for whole spacings only, `ceil` for a last cut piece, `+ 1`
for one at each end, and 96in over 16in is 6 however the solve rounds. Through 0.266 it was E107. And
a claim over measurements reads a formal and a name outside its block, `claim length(rail) <= 96in` in
a component given `rail`, which was E101, "names no geometry here" (#1056).

**[0.288] A marched surface takes as many pieces as hold it** (#379). A body over two formals that
states a rate is marched on 32 pieces of its second formal, doubled to 64 or 128 until the march
agrees with the same march on twice as many, and `solventc` says how many: `bore: a surface traced
in space, marched on 64 pieces from its home at 0 across (0, 3)`. One that 128 do not hold is
refused, its count named, and nothing reads it. Through 0.287 it was 32 whatever the length, so a
front over a whole turn stood twenty times further from its curve than half of it.

**[0.287] A set is drawn from a point on it** (#106). Where `q in S` puts a point on a set, or `l
tangent S` a contact, the curve the set is there is drawn: an ellipse written by its distances, the
circle a view cuts from a sphere, the curve two spheres meet in. Nothing new is written. The curve is
followed from the point by the body's own statements: the piece the point stands on, its parameter
the length from the point, ending where a bound or a turn of the body stops it. Where the way on is
open (branches cross, the curve comes to a point, a surface only touches the view) it is refused with
the place, and a set that is a surface is reported so. Through 0.286 only a set whose body is a
circle's was drawn. A body stating an equality beside a bound, `{ p | p distance(30mm) o; p in near
}`, is stated of a drawn point as written; `q in S` read the equality as a bound, or was E040.

**[0.286] A place bounded on an arc, a spline and a curve** (#109). `p coincident(t in (a, b)) k`
held a point on a line within an interval; it does so on an arc (`t in (0, 1)` the arc and its ends,
where `p coincident k` is its circle), a spline and a curve, alone, in a set's body and for a
tangency's contact on an arc. The bound may have one side: `p coincident(t >= 0) l` is a ray. Through 0.285
`t >= 0` was read and dropped, as was a number in `coincident`'s parentheses, `p coincident(5) l`:
the one is held and the other E040. A broken one is named as written, `bound broken: q coincident(t in (0, 1)) k`.

**[0.285] An arc is a set** (#109). `arc := { p | p coincident c; ccw(b, a, p) }` is the arc of `c` on
one side of the chord, for a point put in it and for a tangency's contact, `l tangent arc`, in any
view. A turn is read in the plane its points are drawn in, a point in space at its foot there; with no
such plane, or two, it is E040. Through 0.266 a point in space was read by its world x and y, so a
tangent to an arc held in the top view alone and failed in the others. `not in` a disc cut by a turn
is E040, as outside any conjunction is: the turn was kept, and half the outside lost.

**[0.284] A set that is a surface is drawn from a point on it** (#106). Where `q in S` puts a point in
space on a surface, or `l tangent S` a contact, the piece of the surface the point stands on is drawn:
a sphere written by its distance, a cylinder by a foot on its axis, a cone cut by a bound. Nothing new
is written. It is whole where it closes or its bounds end it, else as far as the drawing reaches, and
left open where it comes to a point, with the place reported. Before, it was reported as a surface and not
drawn. The reach is measured in space, for curves too: a drawing standing up from the page was
read as having no size.

**[0.283] A function of numbers** (#825). `component inv(a: Angle) := tan(a) * 1rad - a` names an
expression over formals, and `inv(20deg)` is a number wherever one is written: in a value, a
dimension, a seed, a claim, inline in an argument. A call means what its expression written out there
would mean, so its body may read the document's unknowns where a dimension may. It is no instance,
and in no part count. Arguments are given in order or by label and are checked against the formals'
types; the body's other names are its own file's. `std.gears` is a new module of them: `inv`,
`involute_angle(base, r)` and `transverse(phi, beta)`. Through 0.282 a component was a body in
braces or a set, and a formula used twice was written twice or drawn as a component of values.

**[0.281] An instance handed on carries the numbers its body defines** (#1056). A component given an
instance as a `group` reads `post.top` through the formal, where `top := w + h` is `Post`'s own, as
it already read the numbers `Post` was called with; it may hand the group on, name it, or be given
it inside a group written in place, and an interface asking for `top: Length` is met by it. A
number that does not work out is E103 at the argument. Through 0.280 only the caller could read
`p.top`: through the group it was E103, "no such entity", and an interface asking for it "has no
number `top`".

**[0.280] The ends of a turn, a drafted side and a curved one** (#373, #737). A revolution that
stops short of a whole turn has two faces to draw on: `boundary(part.start.side)` is the plane the
face is drawn in and `boundary(part.end.side)` the plane it stops in, either way round. A drafted
prism's flat side is one too, leaning as the solid's does, where the prism stands to one side of its
face's plane; across it the side is two planes under one name, E040. A point is put on a prism's
curved side, `q in boundary(boss.rim.side)`, over a circle, an arc or a spline, and on what a spline
turned about an axis sweeps, at a place on the curve the solve finds: two freedoms are left it. A
plane touching one of those, or a claim of one, is E040. All of them were, as an end of a whole turn
still is, now for the reason that it stops nowhere.

**[0.279] A line stated tangent to a set turns to a tangent near it** (#106). The contact of `l tangent
S` starts where the set, met by the plane `l` is drawn in, runs along `l` as drawn, the nearest it of
such places, and what `S`'s body makes starts there with it. Nothing new is written; a `hint` on the
line says which tangent, as it did. Before, the contact started at the middle of the line, on the set or
not: of 288 starts of a line at an ellipse written by its construction, 103 did not solve and 64 came to
the farther of the two tangents, where now every one solves and 17 do. A drawing whose line stands
between two tangents may come to the other one. A contact with no such plane, or on a set that is no
curve in it, starts at the line's middle still.

**[0.278] Statements in any order.** A statement may stand above anything it reads, in the document,
a component, a block or a traced body (P2, #61). Through 0.277 some were refused or misread unless
what they read came first: a solid or an envelope of a set defined below it, a chain given to a face
family, a traced or rated component whose points stood below the relations over them, a line drawn
over the end another line mints, a face cut by a face below it, a plane square to another's own
axes, `tangent(at: h)` above what puts `h` on the curve, a seed reading a seed written below it, and
a scenario extending one below it, `scenario B: A`; a scenario that extends itself is E041, naming
those it does so through. A point nothing seeds still starts where the implementation puts it, so a
drawing with several solutions may come to another of them; seed the point to choose. One stated at
a place on a traced curve, `m coincident(t == 0.3) g`, starts at that place, so a plane of
`std.stations.Frenet` faces the way its curve runs in any order. Planes that share nothing are placed
apart, so one whose statements disagree at the seeds no longer moves another's start. And two repairs to a solve written
back: a line round a ring's open joint, `line(notch, next.tip) -> round(r: 5mm)`, keeps the corner it
names, which was overwritten with a pose; and a point solved to the origin with no seed is given one.

**[0.277] A face family's set takes a name** (#744). `w := { p | some s: p in Station(g, s: s).f at s }`
and `body := solid(w)` is the family `solid({ … })` is, as a motion's sweep and every other set
already was; through 0.276 the set parsed in `solid(…)` alone. An interval of its own, `some s in (0,
1)`, is E103 naming the declared parameter it runs over.

**[0.276] A free curve in space** (#138). `rope := curve(a, b)` between points no one plane holds is a
curve in space, and `rope minimizes integral(p.z over p)` hangs it between two posts: its integrand
reads the point and the tangent in the drawing's own coordinates, `p.x p.y p.z` and `t.x t.y t.z`, and
the curve finds the plane it hangs in, or lies in none. Points are held to it and lines tangent to it as
to a curve traced in space. A curve drawn in a plane reads no `z`, and one in space no `kappa` (E101).
Held geometry pressed against one of held length, and `touches` over one, are E040. Through 0.275 ends
in space were E060.

**[0.275] An energy reads the curvature** (#136). `strip minimizes integral(kappa^2 over (p, t,
kappa))` is a springy strip bent between its ends, Euler's elastica: a third name in `over` is the
curve's signed curvature. Such a curve also has the direction it points in at each end, held where
the drawing holds it (`strip tangent(at: a) wall`, the ends of a free curve being on it) and
otherwise free to turn, carrying no moment. Geometry pressing it between its ends is E040. Through
0.274 an integrand read the point and the tangent alone, a third name was E001, and `tangent(at: a)`
at a free curve's own end was refused for want of a contact. A canonical name the integral did not
bind (`p.y` in `integral(p.y over q)`) is E101; it was read as the point.

**[0.273] A chain's `-> tangent` runs on** (#373). `a -> tangent b` says the walk leaves `a` in the
direction it enters `b`.  A line and an arc are tangent at a cusp too, where the walk doubles back,
and through 0.272 the hints chose which: with none, seven shipped examples solved doubled back.
Two arcs are joined so too, turning on or turning back.

In a plane and in space alike the joint is one relation with one solution, so no hint is needed to
choose it.  The turbine blade's section is written as one chain of five arcs by it, and the square
lofted to a circle with no hint.

A document whose joint doubles back changes: it is solved the other way, or, where nothing lets it
be, refused as unsolved, the joint named. A side shorter than the two fillets at its ends had a
figure through 0.272, its line running backwards between them; it is met now by rounds that loop,
each through 270°, where the drawing leaves them free to, and **W123** says so at each: the outline
crosses itself there. Write a corner that may double back
`a -> b`, with `a tangent(at: P) b` beside it, which holds either way.

**[0.272] `private` hides a name, never an argument** (#1392). A private instance inside a component
reads what it is given however that is written: a list, a record or a group in place
(`private row := Row(q: [(0mm, 0mm), (3mm, 0mm)])`), where it was **E101** naming a key the source
cannot write. A group whose member names private geometry hands it on, `Tip({o: o})`, as `Tip(o)`
does; read through an untyped group it was **E101** in the body. A private `frame` may be stood in by
an instance reading `std.front`, a private solid's faces walked and rounded
(`repeat e in [box.near, box.far] { e round(r: 2mm) box.bc }`), and two private instances of a
`symmetric` family be one set, each of which was **E101** inside `std` or at the family. And a private instance's arguments
are reached by its name from inside its component alone: `t.row.q` read outside it is **E101**, where
it was accepted if what `q` was given is public, or is geometry `q` names itself.

**[0.271] Parts that own what they are drawn over.** #3DBenchy was one drawing of 900 lines, every
part placed by world coordinates; it is a hull, a cabin and its fittings now, each a module drawn on
its own frame and placed by what it stands on, and a number changed in one moves what it is of.
What a component could not say, it can:

- *A component declares the number its body runs over*: `param v: Scalar over (0, 1)` among its own
  statements, each instance's own (`hull.v`), so a loft stands in the part it makes.  Through 0.270
  it was a syntax error, and a face family stood in the document alone.
- *A sheet is read at a number that is found*: `water := skin at s`, `s` an unknown, the curve
  starting at the sheet where `s`'s seed is and a contact with it on the span it is on.  Before,
  two rails of a sheet read at one unknown were E040, and the curve started at the first item.
- *A body shrunk names its faces by the ones they line* (`std.rounds.Grown(b, d: -2mm)`), so a round
  is written between them, and one walled by splines is built: a hull's inside.
- *A block on one line may end in a reading*, `in lv { sec := side at v }`: the number ran on
  through the brace.
- A part placed by two of its axes inside a component, and a sheet's curve drawn in a component's
  plane, are no longer said to be stated twice (E109, which was wrong).

And a drawing whose parts are tied only by the frames they stand in is solved a part at a time where
it does not come out at once: each part an assembly gained made the others harder to reach.

**[0.270] A point on a loft's face** (#243, #737). `q in boundary(body.sec.bc.side)` holds a point to
what the section's edge `bc` sweeps as a face family runs: it stands on that edge at a station of its
own, whose number the solve finds, so two freedoms are left it, and it follows the section, the guide
and the law. The caps `boundary(body.start.side)` and `boundary(body.end.side)` are planes to sketch
on. A plane touching a side, a claim of one and a family over a chain are still E040, as every face of
a family was. A side of any solid is found through a chain or a hole's loop (`plate.bore.loop.ab`),
where through 0.266 it "names no face". And a place shared along a curve is a number like another:
with `m coincident(t == s) g`, `radius(24mm - 12mm * s) c` reads the same `s`, where it was E040; one
declared another kind of number than a place there is still is. A component whose formal is only such
a place may be called with it left out, which was E108.

**[0.266] A point on a revolution's face.** `q in boundary(ring.section.side)` holds a point to the
surface the edge `section` sweeps about the solid's axis: a cone, a cylinder or a flat over a line, a
torus or a sphere over a circle or an arc. The point keeps two freedoms and follows the profile and
the axis. The relation is `q coincident(about: ax) section`, a point against an edge turned about a
line or an axis, and may be written with no solid. A plane touches the face as it touches a flat one,
`v1 tangent(at: v1.origin) boundary(ring.section.side)`. Through 0.265 a revolution's faces were
E040, "only a prism's faces are sets yet". A partial turn's ends still are.

**[0.263] A tube is one word** (#904 C6). `std.solids.Tube(ax, at: o, r: 14mm, bore: 6mm, from:
-30mm, to: 45mm)` is the points between two radii of a line, cut square at two ordinates along it
from a point: a hub, a sleeve, a length of pipe. `bore:` left out is a bar. It is a set of the
language's own four rows, and through 0.262 a drawing wrote those rows out at each one.

**[0.262] A value ends where its statement does.** `eps := (a + b`, then `- c) / d` on the next
line, is one value: a line's end inside brackets ends no statement, as it never did a claim's or a
relation's. So does a value written on one line with its body, `component c() { w := 3mm }`, end
at the `}`, and a comment inside an expression is no part of it, `(a // the bore` and its next line
among them. Through 0.261 a value ran to the end of its source line: the first was E001 and E103,
the second a body with no closing `}`. A placement after a value, `w := 3mm at (1, 2)`, which was
read and dropped, is E103.

**[0.261] A face drawn is measured** (#312). `integral(EXPR over p in f)` is over a face drawn in a
plane as over a solid's, so `std.measures`' words claim one with no solid made of it: `claim
area(>= 80mm^2) slot`, `claim 2 * 7 * 2.51mm^2 / integral(1 over p in slot) <= 0.45` for how full a
slot is wound, `claim moment(i: I, about: axis) f`, `claim g centroid f`. It is read off its edges,
holes and all, exactly, where the drawing stands, so it is claimed and drives nothing yet, and its
body is of degree two or less in its point; anything else is E040. Through 0.238 only a solid's
faces were (E040, "`slot` is a face").

**[0.260] A distance the drawing finds is never negative.** `param d: Length` with `a distance(d) b`
between two points is `‖a − b‖ − d`, the row §9.2 gives it, whatever else reads `d`. It was solved
squared, `‖a − b‖² − d²`, which `−d` meets as well: a hint below zero, or two points begun together,
could leave `d` at −5mm for points 5 mm apart, a bound `distance(<= d)` then held of nothing, and an
ordinate over the same `d` ran the other way. **A drawing that solved only with a negative length no
longer solves**: with `a` at (0, 0) and `b` at (3, 4), `a distance(d) c`, `b distance(d, along: u)
c` and `c distance(1mm, along: v) b` solved with `d` at −3mm, and is now a conflict that names the
distance, "the solve meets it only at -3mm, and no length is negative". Where a number is to have a
sign, write an ordinate, `distance(d, along: u)`. A drawing that leaves `d` loose may settle at
another of the places that meet it.

**[0.259] A trace that traces nothing says so.** Where a `trace`'s body is had nowhere at the
parameter it starts from — no place of its points was found that meets its relations, or only one
turned against a `ccw` or `cw` it states — that is **W121** at the trace, read where the drawing is
solved. Through 0.258 the curve was drawn from the solve's last guess and nothing was said (#46).

**[0.258] A swept claim reads what the drawing measures.** `claim over t { distance(toe, ground) <=
2mm }` is judged at every sample of `t` and reports the one it fails by most at (`refuted at t = 90
deg, sampling 37 poses: distance(toe, ground) = 3.1 mm`), or where it holds the one with the least
room; over an unknown the drawing is solved again at each sample. Any other statement in the body
that is no claim about solids is E040. Through 0.257 such a comparison was judged nowhere and said
nothing, as a relation written there was, and one with `claim` before it was E103 (#74).

**[0.257] A contact's place tied to an unknown.** `q coincident(t == s + 120deg) path` stands 120
further along the path than `p coincident(t == s) path`: a pin may be a number times a declared
unknown plus a number, `t == 2 * s - 30deg`, the place worked out from the unknown and no equation
added.  Through 0.256 a pin over an unknown was the bare name, and anything else E103 (#75).

**[0.254] A quantifier's name is its own** (#783). `some t in (a, b): …` and `some q in C: …` take a
name nothing in scope has, or `some t` ranges over a declared `param t`; one that a number, a
formal, a drawn entity or the set's own point already has is refused at the name. Through 0.253
the quantifier hid the other silently, so `t` was one thing in its line and another beside it.
In a definition's body it may still hide a constant of the file, as a formal may. A swept
membership keeps its `.side` and its `at(under: m)` where it is printed (both were dropped), a body
swept among a set's other statements is refused naming the solid it is written as, and `p
inside(5mm) S` is refused once, not twice.

**[0.253] A corner between elements declared apart.** `l1 -> l2`, both named, threads the two as a
chain declaring them would: `l1 := line`, `l2 := line`, `l1 -> l2` is `(l1 := line) -> (l2 :=
line)`, three points and one of them shared, wherever in the body the declarations stand.  Chains of
names follow (`a -> b -> c -> close`), and a word at the corner is stated there (`l1 -> tangent k`).
Through 0.252 it was refused, "neither names the point where they meet" (#35).

**[0.252] Two planes, in either order.** A point standing in space that statements put on two
planes (`q coincident P` and `q coincident G`) is drawn in neither: each is a row in space, and
relations over `q` read in space.  Through 0.251 the first statement written drew `q` in its plane
and the other was a row, so swapping two lines changed which plane `q` was drawn in, which words
could be said of it and which callouts showed (#141).  A document that read `q` in a view declares
it there, `q := point in P`, or in both, `in P, G`.  And a point on a curve drawn in a plane is
drawn there however its statements are ordered; one also put on another plane, that plane's
statement first, was refused.

**[0.251] A chain enters an arc at its end like any other** (#528). Where a chain comes in by an
arc's written end, `(l1 := line(a, b)) -> tangent (k := arc(center: c, start: d, end: b)) ->`, each
word of its joints holds at the end the chain meets there, a line beside it that names no point is
threaded onto that end, and a block's open joint leaves the arc at its start. Through 0.250 each
`tangent` was stated at the arc's other end, so the lines were not tangent where they joined, and a
line naming no point was threaded there as well. In a plane the arc is drawn as it is written, so a
named chain through it closes a face (it was E080) and it may be a half turn (it was E060). A
tangency's `at: start|end` is the end written, in a chain's arc too: `k tangent(at: start) l` is at
`k.start`. And an arc is walked one way: a chain that comes in by its end and goes out by its end
names two points at the second joint, and a round beside such an arc is refused whichever joint
says so.

**[0.246] A prism's extent along an axis** (#310). `std.solids.Between(sec, along: std.y, from:
10mm, to: 30mm)` is the prism whose material stands at y from 10 to 30 mm, whichever way the
normal of `sec`'s plane runs: `std.front`'s runs against y, and through 0.238 the same prism was
written with both numbers negated and swapped, `Prism(sec, from: -30mm, to: -10mm)`. It is a set of
the language's own words, and the same set written by hand, from any held point, is recognised as
the prism too: through 0.238 it was read by the field, with no exact export. And an ordinate from a
set's own point along an axis, `p distance(<= 30mm, along: std.y) std.origin`, is measured from the
other point it names: through 0.238 it was measured from the place `p` was seeded at, and the
solid stood wrong by that much with nothing said.

**[0.245] Two spellings fewer.**

- *`flank regular(by: tool) blank`* is written as every infix word is.  Through 0.244 the word took a
  connective of its own, `regular(…) within blank`, which no other word had; it is refused, naming
  this one.
- *`std.stations.scaled` and `scaled_radius` are retired.*  They scaled a section written as
  coordinates; a section drawn once and carried by `mapped` ([0.117]) scales whole, its arcs with it.
- `cycle a in SOLID` is refused saying why: a solid's faces stand in no order.  Through 0.244 it was
  "an open chain".

**[0.244] A formal says which quantity it is.** `component Shaft(t: Torque) { … }`: a formal, an
interface's member and a `param` may be typed by a named quantity (`Mass`, `Force`, `Torque`,
`Power`, `Voltage`, `Pressure`, `Flux`, `Area` and the rest of the spec's table, §3.3), checked as a
`Length` is, so a power handed to a torque is E103 at the call.  Through 0.243 a type was
`Length`, `Angle`, `Scalar` or `Int`, and a torque reached a component only as a member of a
`group`, saying nowhere what was expected.  A quantity is given and never solved for (E040), and
its words are types: an interface of one of these names takes another.

**[0.241] A line seeded at one point is its rows' to stretch** (#1056). A relation over a line whose
two ends start in one place (`a := point hint(at: p)`, set off `p` by a distance) is taken and
solved, the ends started apart where the solve fails from there. Through 0.240 it was refused as
having no length in space (E061), read off the seed; it is now where both ends are held at one place.
And a line the rows hold at one point is never solved, whichever way a `sense:` says it runs.

**[0.240] An envelope is a guide** (#243). `m coincident rim` and `rim tangent(at: m) l`, `rim` a
planar envelope and `m` and `l`'s ends standing in space, draw them in the plane the envelope's tool
is drawn in, as a spline or a traced curve does, so `std.stations.On(rim, …)` stands on one and a
face family runs along it. Through 0.239 a point said to be on an envelope had to be declared in its
plane: in space it was E062.

**[0.239] An element keyword as an operand is a name.** `p distance(r) axis` relates `p` to what is
called `axis` — a formal, `component Cylinder(axis: line, r: Length) := { p | p distance(r) axis }`
— and where nothing is, it is E101 at the word, saying how one is declared.  Through 0.238 a bare
keyword declared an element wherever it stood, so that body measured `p` to an axis nobody wrote
(#107).  A bare keyword still declares as a statement of its own (`line`), as the whole operand of
a prefix word (`horizontal line`, unless a formal of the definition around it is called so), and as
a link a `->` threads (`line -> tangent arc`).  To declare an element inside a relation with no
`->`, write its parentheses: `a equal line()`.

**[0.238] Points in rows, and mirrored by name.** Four things that a drawing of many points wrote
out number by number and name by name, as #3DBenchy did (1,640 lines of it, and 4,463 of its
lettering; 824 and 1,126 now, the same boat):

- *A point is declared where it is held*: `p := fix((0mm, 0mm)) point`, `fix` standing before a
  declaration as `radius(2mm) circle(…)` does; and `fix(q) p` holds a point at a vector by its name,
  a list's item among them, so `repeat q in [(0mm, 0mm), (4mm, 1mm)] { p := fix(q) point }` is a row
  of points.  Through 0.237 the first was a syntax error, and a vector was held number by number,
  `fix((q.x, q.y)) p`.
- *A block's copies stand wherever a list of names does*: `spline(p)` over `p[0]`, `p[1]`, …, a
  sheet over a block's curves, and a member of a block's instances, `spline(a.s)`.  Through 0.237
  only a face's walk took them ([0.113]).
- *A named thing is mirrored*: `starboard := port mirrored(front)`, the image of a point, a line, a
  spline or a sheet in one of the world's datum planes, a point held on the mirror its own image.
  And a component mirrored where it stands in the world may declare planes, axes and splines over
  points in space, sheets among them, reflected with it.  Through 0.237 the word followed a
  component's call alone, and a body with a plane of its own was E112 wherever it stood.
- *How a plane lies from another*, in `std.place`: `P aligned Q`, `P leans(by: 4.5deg) Q`, `P
  faces(turn: 30deg, lean: 4.5deg) Q`, each placing `P`'s axes with no `hint`.

And a body rounded where it meets what a mirrored instance made is rounded at the image: through
0.237 the round, and with it the body, read that solid unmirrored.

**[0.237] A sheet over two curves is ruled.** `wall := spline(top, bottom)`, two splines of one
basis, is the ruled surface between them: its rails `wall.r0` … are lines from one curve's control
points to the other's, and `wall at w` is the curve between at `w` — so a face family over it is a
loft between two sections, as #3DBenchy's band is at its bow.  Through 0.236 a sheet's rails were
cubics, and two items were E103, a curve needing more than three control points.

**[0.236] A family's walls are rounded.** A face family over a face drawn in the document, `hull
:= solid({ p | some v: p in f at v })`, names each wall by the edge of `f` it is swept from, under
the solid (`hull.a`, `hull.transom`), and the words of `std.rounds` reach them: `part.hull.a
round(r: 2mm) part.hull.b` rounds a hull's stem, the ball rolled on the wall's own exact net.
Through 0.235 the round was W116, its path naming no face, and the kernel had no offset of a
family's wall to roll on; Benchy's hull rounded at its stem and transom's corners is now the
kernel's own rounding of it, 38884.290371 mm³.

**[0.235] A spline over curves is a sheet.** `side := spline(keel, w1, w2, sheer) knots [...]`,
each item a spline of one basis (as many control points, the same knots and weights), is the
tensor-product surface over them — its rails `side.r0` … `side.rn` the splines up through the
items' control points — and `sec := side at v` is its curve at `v`, its control points held on
the rails there.  A face family sweeps it: `in lv { a := port at v … f := face(a, b, transom) }`,
`solid({ p | some v: p in f at v })`.  Curves read at one roll off rails over the same control
points share their point there, so two sides meeting at a stem close a face.  Through 0.234 a
spline's items were points, and a curve among them was refused; a loft through waterlines wrote
each rail and each control point of its section by hand (#3DBenchy's hull: 447 lines, 101 now).

**[0.234] A spline over points drawn in planes of their own is a curve in space.** `r :=
spline(w0.k3, w1.k3, w2.k3, w3.k3)`, each control point drawn in a plane of its own — a rail run
up through waterlines, each sketched in its plane at its height — is the curve `Σ Rᵢ(u)·Pᵢ` over
the points' places in space, as a spline over a point standing in space has been since 0.126: a
`path`, its contacts a curve in space's.  Through 0.233 it was a spline of no one plane, and
every contact on it was E062, "no meaning in space"; a rail was drawn over points in space held
coincident with the sketches' (`p := point`, `p coincident w0.k3`).

**[0.233] A line touches a circle in space.** `l tangent k`, a line and a circle or an arc not
drawn in one plane — a circle in space, or one drawn in another view — is the tangency in space:
the line in the round's plane, both its ends, and the centre a radius from it, three equations
and no unknown (the contact is the foot of the perpendicular from the centre).  `side:` names
the side the centre stands on looking down the round's normal, and with none said is read off
the drawing, so a line stays the side it was drawn on.  Through 0.232 the pair was E062, "no
meaning in space", and only `l tangent(at: p) k`, `p` held on the round, held.  A line and a
curve traced in space (a spline over points in space) still need their point of contact named,
and the bare pair is refused saying how: `m coincident g` and `g tangent(at: m) l`, where it said
`tangent` did not relate a line to "a traced".

**[0.232] A fraction of a unit is one literal** (#1056). A whole number over a whole number written
tight, with a unit straight after them, is that fraction of the unit: `3/16"` is three sixteenths
of an inch, `1/2deg` half a degree, and `1' 1/2"` a foot and a half inch. It is one number, so `2 *
3/16"` is three eighths of an inch, `3/16"^2` is 0.1875 in², and a claim over measurements reads
`length(p) / 1" * 3/16"` as the measurement times three sixteenths. `3 / 16"` across a space,
`3/16.5"` over a decimal and `w/16"` over a name stay divisions, and a bare `3/16` is the same
number either way. Through 0.231 `3/16"` was 3 ÷ 16": `w := 3/16"` elaborated and solved, and only a
use of `w` failed (`E103 … this is Length^-1`); a lone fraction of an inch was written `0 3/16"`,
which reads the same now.

**[0.231] A power after a literal of one unit is the unit's** (#905). `10mm^3` is ten cubic
millimetres, `10 * (1mm)^3`, as SI writes `10 mm³` and as a reading prints a figure (`42000
mm^3`), so a figure the report says reads back as itself; the cube of the length is bracketed,
`(10mm)^3`. A bare number's power is the number's and a name's is what the name stands for
(`w^3`, `w := 10mm`, is 1000 mm³). A power after feet and inches (`1' 6"^2`) is no one unit's and
is refused, saying to bracket the length or write a number of one unit. Through 0.230 the power
bound the number with its unit, so `claim volume(<= 10mm^3) t0` judged a bound of 1000 mm³ and was
kept on a body a hundred times larger than the bound written, and `42cm^3` was the cube of 42
centimetres; `42 * 1cm^3`, the spelling the primer taught, reads as it did, and a document that
meant the cube of a length written as a literal (`75mm^2` for (75 mm)²) brackets it now.

**[0.230] A given body: a `use` of a STEP file names the body it gives** (#993). A text a `use`
resolves to that is an ISO 10303-21 exchange file (its first token `ISO-10303-21;`, or any text a
host found as `NAME.step` or `NAME.stp`) is a *given module* (§14.4): never parsed, it contributes
one name, the solid the file gives, by the module's whole path. `use bracket` then `part :=
solid(bracket)` is the body `bracket.step` gives, each face on its own surface, and exports as that
solid. The name is read wherever a solid's is — `solid(bracket)`, `p in bracket` in a set's body,
a body word's tool, a claim, a reading at an instant (`bracket at(under: std.z) 90deg`) — at the
root of a file that `use`s it; what nothing reads makes nothing, one module gives one body, and the
given body is never itself an object, however it is read. It is never extended: `drill cut bracket`
(and `union`, `common`, a word of the document's own, and `bracket and { … }`) is one E080 naming
the body to make and the author's statement over it, `part := solid(bracket)`, then `drill cut
part`. It stands where the file puts it, in the document's own space, its lengths carried to the
document's `unit`; a read in a definition's body, a `ring`, or under `in` of a frame not the
world's is one E106 (placing it so is later work), while a set or body made of it at the root
stands in the world wherever it is read. A file that gives no one solid is E072 at the `use`, once
— the kernel's words with the module's name in front (`` `shell`: #15: the file holds a
shell-based surface model (SHELL_BASED_SURFACE_MODEL) and no solid ``, `` `empty`: line 1, byte 0:
the file does not start `ISO-10303-21;` at the end ``), or `` `twice`: the file gives 2 solids,
and a given body is one solid `` — and nothing is said of what is made of it, while a statement's
own faults still are. `use bracket (x)` is E101 (`` `bracket` defines no `x` ``); a top-level
`bracket` of the file's own beside `use bracket` is E071. Hosts look for `NAME.sv`, then
`NAME.step`, then `NAME.stp`, in each directory nearest first, then the library; the document is
never its own module, and a module file that is there and does not read resolves nothing rather
than a farther one standing in. Through 0.229 `use bracket` beside `bracket.step` was E070 (`` no
module `bracket` ``) and `solid(bracket)` E101 (`` no such entity: `bracket` ``); no document named
a file it did not write, and `foo.sv` saying `use foo` linked itself.

**Where it is refused, and where it stands.** E106 is said at a read in a mirrored instance's
body, once for all closed instances of one binding, in a joint's frame, and in a claim or a formal
under a posed `in`; a `repeat` copies it where it stands, and `part at(under: std.z) 90deg` turns
the body made of it. A body whose stock is the given body, nothing taken or added, is one set with
it: `claim every q in part: q in bracket` holds exactly, `measured 0 (interval [0, 0])`, either
way. A file holding a face whose loops turn against its sense is E072 at the `use` (`` `input`:
#92335: face 965: its outer loop turns against the face's sense (…): the face's normal points
into the material its edges bound it on ``), and every STEP export is read back by the kernel's
reader, one it refuses not written (`` the STEP file does not read back: the kernel's reader
refuses it: … ``). The library's case is `given/bought_block.sv`.

**One membership of a whole solid is its body.** `solid({ p | p in S })`, `S` a solid named whole,
is `solid(S)`: the same faces and names, the same STEP and STL to the byte, for an authored solid
as for a given one; where `S` is made of the set's solid (the cavity of `std.rounds`' `shell`) it
stays a region. Through 0.229 it was a region read off `S`'s faces, exported as one (a circle
p-curve written as a spline, the faces named as one `far`).

**A body kept within a half-space moves no later solid.** A region such a body makes is pushed past
every solid the document declares, never between two, so a set declared after it reads the solid
it names: a ball's cap after `upper := solid({ p | p in part; p distance(>= 10mm, along: n)
std.top })` measures `654.498`, where through 0.229 it measured `2.84677e+06`, and two such sets
over one ball were each E041 *made of itself*. The experiment, the spellings tried, what review
found and why this spelling was taken: [given-bodies.md](given-bodies.md).

**[0.229] Where a round ends, what a face and a round's ball are, and a round over a whole body
walked by its edges** (#994). The CADGenBench fixtures re-run on v0.1.28 found rounds whose exact
construction left out what their words say, a regression where two faces lie on one plane, and
rounds over whole bodies that never finished. `S.ends` ends a run where its words always meant it
to, a reference to a face reads the caps lying on it, `std.rounds`' `Run` and `Fill` say one
bound more, `when a meets b` reads a body its seeds do not build where the drawing solves, and a
round over a whole body walks its edges and says what it runs over. Documents that were refused
or built short of their words now build; one that built by luck, a chamfer at a corner too nearly
tangent, is refused by name.

**A run ends on a face going on tangent that carries no round on.** In `S.ends`, a face going on
tangent from one of an edge's faces where the edge ends was no end of it, the round taken to go on
round it; it now ends nothing only where it meets the edge's other face there (or a face that one
goes on into across a seam, a fill's cap flush with a side) in an edge of the same turn, along
which the round goes on (an obround's half circle after its flat side), or is a piece of the
surface of the edge's own face there (a floor two cuts leave in two pieces) — never in the seam it
goes on across. Any other is a face the run ends on. A deck's corner arc running tangent into its
side, flush with the block it stands on, ends its foot's fill on the block's side — kept within
the block, thinning to nothing — where through 0.228 the fill hung past the wall over air, and the
block's rim rounded along that side ends on the deck's arc, kept outside it. A band whose top
comes down tangent onto the plate it stands on has its fill end square at each toe, kept outside
the top (refused through 0.228, "a run its curved end does not cut off"), and its own top edge
rounded end on the plate at each toe, kept over it, where through 0.228 it was cut on square into
the plate under the toe. And an edge a run-out goes along that ends only where its face goes on
tangent across a seam is no end — a seam is no edge — so a fill leaning toward a seam at its foot
is no longer cut off at the seam's normal plane, and a round whose section crosses a seam aslant
its edge (a foot against a drafted side short of the corner's cone) builds, where through 0.228 it
was refused ("along a seam that is not along its edge"); a chamfer there is refused by name.

**A run ends where its smooth chain ends, and on another body's wall.** In `S.ends`, a run going on
tangent across a seam into the next edge of its chain ended nowhere there; it now ends on each face
the chain ends on further along whose solid the chain is kept out of — a boss's cylinder it stands
outside, a hole's — and on a plane wall of another body there, so a round never goes into another
body's material nor into a hole. A flush boss standing on an obround's flat side short of the seam,
its wall reaching back over the round's section where the flat runs into the half circle, keeps
the half circle's round off it too: through 0.228 that round took its whole section there and the
rim was refused ("Move `outer.boss.disc` clear of the seam, or over it"). A half-space of the run's
own body, a solid it is kept within, a face the chain itself crosses and the chain's own faces stay
the ends of their own runs alone, and where such a face reaches back over the section at the seam
the round is still refused in those words. A wall of another body (a boss unioned on, a cutter's)
turning back over a run at a reflex corner of less than a right angle is now its end, kept on its
side, where a face of the run's own body there is not: through 0.228 the run ended square at the
corner and took the boss's material beside it (96 mm³ at a square boss turned 45°). Its plane goes
on past the boss's corners, so where the section reaches past one the round keeps a little more
than the boss does, never less; and where the run's own edge crosses the wall's plane (a square
boss over the seam, not turned) the words still end the ring at the meridian and take a wedge of
the boss — the boss's solid kept out of, as a cylinder's is, would say both rightly, and is not
written yet.

**An end of several faces.** In `S.ends`, a run rolled along an edge ended on the faces at its
vertex alone. Past an end face shorter than the section, it now ends too on every face reached
along the edges that end face makes with the run's faces, each edge no longer than the section's
size (a round's radius, a flat's longer leg), that faces on past the end — its outward normal
turned more than a degree from square to the run — kept on its material's side; a face lying
alongside the run ends nothing, and an edge longer than the section is followed nowhere. A vane's
toe cut by a slope a hair over the crown leaves an upright face far shorter than the round's ball:
the side's round now ends on the slope beyond it and builds, where through 0.228 it was refused as
larger than the vane's side can hold. A face too short for the ball it would hold (the toe's own
foot rounded with the sides) is refused naming it, the face it ends at and how far off the ball
touches it.

**A face takes in the caps lying on it.** Where a fill (or any round or chamfer the lowering
builds) ends flush on a face of the body, its cap (`part.vs.filled.far`) lies on that face's own
surface with no edge between them, and a reference to the face now reads it with those caps: on a
solid of a body whose reflex uprights are filled, `whole.part.stock.far round(r) whole` rounds the
rim all the way round, the arc where each fill meets the top too. Through 0.228 that arc was left
sharp, silently, unless the caps were named as well. A cap named alone is still itself, a face of
another operand on the same surface keeps its own name, and a face and a cap lying on it are never
paired as two faces that meet.

**A round is what its rolled ball leaves, not a pocket a chain leaves elsewhere.** `std.rounds`'
`Run` and `Fill` also say `distance(p, rolled) <= distance(p, centres) + r`, `rolled` the centres'
own terms and `c distance(<= r) boundary(a.smooth)`, and the same of `b` — the centres of the balls
touching both faces: the point's nearest rolled ball stands no more than a radius further off than
its nearest ball of all. A face's smooth chain parting about a face not of it — a floor going on
into a blend and the blend into an eye, the blend ended by a side the eye stands out past — bounds
a corner no ball reaches, and through 0.228 a round of an edge 45 mm away read it as its own. Every
point a rolled ball leaves keeps the new bound with nothing to spare, so nothing built before
changes: a set stated as another's terms and more, measured less that one, is read from the
other's nearest point.

**A face's smooth side past its patch.** `F.smooth`'s side, read past a piece's patch, is carried
on by the plane tangent to it only across a seam; past any other edge — a crease, or a face cutting
the piece across — it is the piece's own surface's side, as `F.smooth` goes on across seams only.
Pieces of one plane (a face an operand crossing it leaves in two) are that plane's half-space.
Where the point's nearest piece is at the chain's rim, the side is read from the face going on from
the rim's ends whose surface's foot lies on it. So a rim rounded to its cylinder's own radius,
whose ball stands still where a face cuts across the stretch (an arm's rounded end half inside a
hub, a D-shaped post's rim under a tilted lid), builds: its dome carried past that end and cut off
by the face, where through 0.228 it was refused ("no stretch of its dome is carried past and cut
off by a face yet"). A ball a hair under its cylinder's radius cut off at both its ends by one face
is refused naming the face once.

**A section reaching onto another piece of its face's surface stands on that face.** A hole through
a post whose foot is flush with its plate's bottom, the post across the plate's edge, has its rim
on two faces of one plane, one each operand's: its chamfer's flat, reaching past their seam onto
the other piece, was refused through 0.228 as coming within nothing of it, and builds again, as it
did before #962. A chamfer at a corner too nearly tangent for the kernel to tell its two meetings
apart is refused as a round there is, naming the two faces, the turn and the bound ("too nearly
tangent a corner for this kernel to chamfer at 2mm against …"), where it was refused in the
kernel's words or built as the drawing happened to turn.

**A body its seeds do not build is read where the drawing solves.** `when a meets b` read the faces
of a body that builds nothing where the drawing is seeded as every two meeting, so `round(r) X`
over such a body made a copy for every two and three of its faces: a pocket whose corner rounds
leave a straight of 0.05 between them, seeded a hair short so the rounds' ends passed each other,
ran the expansion to `E103: more than 200000 statements` on a plate of three such slots. Such a
body's faces are now read where the drawing solves, as a face held along a direction is (0.204),
and the words expand there as they do seeded where it stands; the short straight is a face like any
other. Where the body is not built where the drawing solves either, the round makes no copy and is
said not built, built on the body, whose own refusal is the root (a straight of none: ``
`pocket_f`'s edge `e1` has no length ``), never a count of statements. A body a sweep cuts is read
nowhere, and its faces still meet.

**A round over a whole body walks its edges, and says so.** A block over a solid's faces whose
`when` asks `v meets y` of a face read before it copies only the faces meeting `y`: `round(r: …) X`
walks a copy for each face, each pair of faces that meets and each three, its edges and corners,
where it walked one for every pair and every three paired with an edge — a body of a hundred faces
took minutes, and one whose boundary cannot say which faces meet passed the expansion's limit.
Nothing it makes changes. The first such block of a statement is said to whoever listens with what
it runs over (`` expanded `round(r: 0.5mm) whole` over 10 faces of `whole`, of which 24 pairs meet
and 16 threes meet each other ``, `solventc --progress`), and an expansion past the limit says it
in its E103 with what to do, "run it over fewer faces at once", rather than only where in
`std.rounds` it had got to. A chain of faces on one plane (a top and the caps its pockets' fills
leave on it) is one condition of a set, so a round on that top no longer costs the cube of the
pockets. An expansion over faces projected, from its first copies, past twice the limit is refused
at once, naming the statement, what it runs over, the projection and how far it got (`` E103:
`repeat a in whole { …` over 22 faces of `whole`, of which 60 pairs meet and 40 threes meet each
other, would make about … ``).

**[0.228] A drafted corner where an arc meets a side at an angle** (#962). `std.solids.Drafted`
of a face whose arc meets a line or another arc at an angle, not tangent, is built: the corner
moves where the moved sides meet, along the conic the side's plane and the arc's cone (or two
cones) meet in, and that conic is the edge between their faces. The rule at every corner is the
one two lines keep — where the moved sides' lines and circles meet, at a reflex corner (a hole's)
as at a convex one. A corner whose moved sides part within the ordinates refuses the solid, saying
how far from the face's plane. Through 0.227 such a face's drafted solid was refused when built
exactly ("… meets … at an angle where one is an arc"), though the field read it.

**[0.227] A circle in space square to an axis of its own.** A circle's `normal:` takes a seed as
well as a name: `circle(center: o, normal: hint(dir: (0, 0, 1)))` stands the circle square to an
axis of its own, seeded along that direction (or `hint(dir: g)`, read off geometry) and free, so
the circle's constraints may turn it — two points held on it settle its turn — and a solve that
turns it writes the seed back where it was said.  The axis is the circle's, declared and drawn
nowhere.  A seed along no direction is E103.  Through 0.226 `normal:` named an axis or a line,
and a circle about a point in space written back by a gesture lost its `normal:`; it is written
now as it was said, by name or by its seed, and an arc's or a circle's points in space by the
points the document wrote.

**[0.226] A round's caps are faces of the body, an edge ends where it ends on no face, every edge**
(#962). A fill (a round or a chamfer at a concave edge) cut off by a face it ends on leaves its
piece's cap there, on that face's surface: those caps are now among the faces a block over the
body runs over (`part.filled.far`, `near`, a ring's stretch's `start` and `end`), so a round over
the filled body (`whole := solid(part)`, `round(r: 1.5mm) whole`) rounds the fill's rim where it
ends on a face, as it rounds that face's own edges; through 0.225 only its `round` (`flat`) was
listed, and the rim stayed sharp. A cut's cap is listed too where the material goes on beyond it
(an upright's round's foot on the plate a boss stands on). A straight edge that ends on no face
— its faces going on across seams there — ends square there in `S.ends`: through 0.225 it did
not end at all, and a corner's ball at its other end rounded on along it past the seam (a
block's corner beside a filled step carried a groove under the step's high end). The general
note on a part where edges of both turns meet at a vertex (a step, a pocket, a boss) is written
as the features' own edges first and every edge on a solid of what they leave; written as one
statement, the export now says the vertex, its faces and the edge to round first; and a round
or a chamfer of such a statement that is not built is said with the two faces of the part it
lies between (where it was said only by the word's internal name), and where a face it reads is
named by the rounds of several statements written bare, says to name them. A smooth face named in
pieces whose chains lie apart is read with the chain of the piece nearest the point. Nothing a
document may write changed.

**[0.225] A round that selects no edge says so, and a face's fault is said at the face** (#962).
A round or a chamfer (either word, either form) over faces that are all the body's but meet in no
edge of it — nowhere, only at a corner, only along a seam where one runs on tangent into the
other, all taken in by the body's other terms, or one face alone — is **W120** at its statement,
naming its operands and why; through 0.224 it made nothing and said nothing. A face with an edge
of no length where the drawing stands (a line whose two points coincide, an arc or a circle of no
round), or whose loops bound no simple region, is said once at the face (E080), naming the edge
and its points, and every solid swept from it and every round over those is a note that it is not
built (N080); through 0.224 it was said at the prism in the kernel's words ("loop 0 has an edge of
no length") and again at a round over it by each of its pieces. Nothing a document may write
changed.

**[0.224] A corner round beside an arc, and two rounds tangent at a point** (#962). A chain's
corner round, `A -> round(r: R) B`, may have an arc the chain declares for either side or both: a
jamb rounded into an arch, `(jamb := line(s, c)) -> (k := round(r: 12)) (arch := arc(center: o,
start: c, end: d))`. The round is the circle of radius `R` tangent to both sides inside the
corner, inside the arc's circle where the walk turns toward its centre and outside where it turns
away; the corner stays a point on the line and on the arc's circle, and the arc runs from the
round's end. A round more than a corner an arc turns toward can hold is said after the solve with
the radius it holds. `a tangent(at: p) b` between two circles or arcs, `p` a point on both, states
that they touch there (their centres and `p` on one line). Through 0.223 a round beside an arc was
refused ("a round rounds the corner where two lines meet, and this is an arc", or at an arc
declared elsewhere "… and `re` is an arc"), and `tangent(at: p)` between two rounds was E040 (no
relation of those kinds). A round beside an arc declared apart from the chain is still refused,
now saying to declare it in the chain; a round beside a circle reads "a corner joins lines and
arcs". Nothing a document wrote before reads differently.

**[0.223] Faces of two solids do not meet** (#961). `a meets b` of faces of two different
solids is E103 at the document's statement that made the block, which is made for neither: an
edge is two faces of one body meeting.  So `wall.far round(r: 2mm) plate.near`, `wall` and
`plate` two solids, is refused — naming the body both are faces of where one is made of both,
`part.wall.far` and `part.plate.near` where both are unioned into `part`, and otherwise saying a
`union` makes them one.  `std.rounds`' `round` and `chamfer` ask `a meets b`, in the order the
faces are written.  Through 0.222 faces of two solids were taken to meet: the round panicked
reading one solid's face list by the other's face number, or, where the number was in range,
read some other face of it.

**[0.222] An integral, and the measure words moved to `std.measures`** (#953). `integral(EXPR
over p in S)` integrates an expression over the point it binds, `S` a solid, a face of one, a beam
or a line one is drawn on, or an instance's bodies, by `S`'s own measure; its body reads the
point through `distance(p, X)` (to a point, a line, an axis or a plane), the signed ordinate
`distance(g, p, along: d)`, and `density(p)`, the density of what the point is in. An equation of
integrals is a statement of the drawing, `LHS == RHS`, either side arithmetic over integrals,
numbers and declared unknowns, its dimensions agreeing; claimed, it may be a bound. A word's body
may state one. A word's number parameter may be
given as a bound, `claim mass(<= 2kg) arm`: each comparison its body states with the parameter
alone on one side becomes that bound. `mass`, `volume`, `area`, `moment`, `centroid` and
`centerofmass` are no longer the language's: they are `std.measures`'s words, each an equation of
integrals, imported by name (`use std.measures (mass)`); `moment` takes its number by label,
`moment(i: I, about: l) F`. A report calls each equation by the word's use that stated it and says
its two sides, `mass(10kg) arm: 10 kg ± 0 kg == 10 kg: driven, held`; a centroid is three lines,
each how far the point stands off the centroid along an axis of the world.
Through 0.221 `integral(…)` and `density(…)` outside an energy were E001, a bound given to a
word's parameter was E103, and a word's body stating anything but relations, declarations, sets
and energies was E100; the six measure words were the
language's own, so a document writing one with no `use` now reads E102, naming the module, and
`moment(I, about: l)` reads E004 (its number is given by label).

**[0.221] Where a body is made, and a face's measures** (#953). `g centroid B` and `g
centerofmass B` put a declared point where a solid's volume (or a face's area) or its mass is
centred, `B` a solid, a face of one (a centroid), or an instance — every body under it that no
other solid is built of, each weighed by its density, so a centre of mass does not depend on how
bodies are grouped; `area(A) F` and `moment(I, about: l) F` measure a face of a solid, its area
and its second moment about a line or an axis. Each is a row of the drawing stated, as `volume`
is, and judged claimed; a stated measure's number may read one declared unknown, which the row
determines. A region keeping solids named whole within a half-space, `solid({ p | p in hull; p
in water })`, is the body in common with it, built exactly, its faces the hull's and the
waterplane's (`immersed.water`), and the half-space's height may be an unknown a measure drives.
A set whose body is a disjunction of memberships of panels and faces of the drawing, `shell := { q
| q in bottom or q in port or q in deck }`, is a closed shell, and `solid({ p | p in shell.side
})` the solid it encloses, its faces its members (`hull.port`); a face in such a disjunction was
E001.
Through 0.220 the four words were E040 (`no such entity`, or a relation of no table), such a
region was read by its field alone and nothing measured it, and a measure's number reading an
unknown was E040. Nothing else a document wrote reads differently.

**[0.220] The mirror in an axis.** `symmetry` takes an axis in its parentheses as well as a
line: `a symmetry(std.x) b` is the half turn about the axis's line, in space wherever the points
are drawn — what the mirror in a line drawn in space already was (§9.2) — and, reading where the
axis is, it places one that nothing else does, as `coincident` does. Through 0.219 it was E040
("`std.x` is an axis, and a line is wanted here"), so a figure symmetric about a world axis drew
a line on the axis to mirror in. A regular tetrahedron is one corner and its half turns about the
three axes, made regular by three edges. Nothing a document wrote before reads differently.

**[0.219] A chain link in parentheses that names nothing, a pie slice, a condition over two lines**
(#952). A chain's link may stand in parentheses without a name, `pk := (line(c0, c1)) -> round(r:
4mm) (line(c1, c2)) -> … close`, the bare link as before; through 0.218 the line was read as a number
and refused as "unknown function `line`" (E103), or "unexpected `:`" past a round. A face whose edge
meets neither neighbour stays E080, but where both neighbours are the one point the two readings are
one loop: `face(rim, o, -> close)`, an arc and its centre, is the pie slice (E080 through 0.218). A
`when`'s condition runs on past a line's end inside a parenthesis, and where a line ends in `and`, `or`
or `not` or the next opens with `and` or `or`; through 0.218 the condition ended at the line, E001
"expected `{`". So `and`, `or` and `not` are no name: `and := 2mm` is E001, saying they join
conditions (a statement opening with a name spelled `or` was refused already). Beside the language, without changing what any document reads: a closed named chain
through an arc said to turn clockwise is the face it lists (it was E080, "meets neither of its
neighbours"); `face(line(a, b), …)` says that a face lists edges declared by name and that a loop drawn
in place is a chain, where it said "expected `,` or `)`"; and **W118** names an arc of a half turn or
more that a face turns into while written counter-clockwise from its start, the end of a slot written
with its ends swapped — `sense: cw` with its ends swapped says the notch is meant. An arc said
`sense: cw` whose ends are a half turn apart is the half clockwise from its start (E060 through
0.218), so a notch of a half turn can be said so. A set's `ends` (§6.21) — where a run of
`std.rounds` and every set over a carried edge stops — no longer takes a face whose surface goes
back across the edge, nor a plane at a reflex corner of less than a right angle turning back over
the run: there the run ends square, as at a seam (a round there was refused or left a sliver
through 0.218, and a round notched back by `s / tan θ` at such a corner now stops square at it). A
run carried past its end along the next side goes no further than that side's edge, and two runs
mirroring one another at a convex corner meet in the plane halving it. A seam between two pieces of
one surface — the coplanar tops of solids unioned — is no seam a round's section spills over.

**[0.218] A claim over measurements, and the customary engineering units** (#940). A `claim`
may compare measurements of the solved drawing — `length`, `radius`, `distance`, `angle` — with
the document's numbers, `claim length(post) <= 96"`: it is judged after the solve, at the pose the
drawing solved to, and holds or is refuted there (§9.7). Through 0.217 such a statement was E040
(`unexpected `length``); a measurement compared with a plain number is E103, of geometry without
the measure E101. `claim radius(10) rim` is still a relation, and a bound on a claimed relation
still E040. The units `lb`, `lbf`, `kip`, `ftlbf`, `inlbf`, `psi`, `ksi`, `psf`, `mph` and `kph`
join the table (§3.3), each its exact SI definition; before, each was a name multiplied by the
number in front of it (`400lbf` was 400 times `lbf`, E101 where nothing named it). Nothing else a
document wrote reads differently.

**[0.217] Ports: a relation word's operands typed, and a part placed through its port**
(`docs/ports-plan.md`, #904). A defined word's operand may be typed by an interface, `s: Seated
seats_in h: Seat := { … }`: a use is held to it as a call is to a typed formal (E103 at the
operand, naming the missing member), and the body reads only what the interface declares (E101
otherwise). Through 0.216 the head was E001 ("a statement relates two things with a word between
them"). A component that hands out a datum of its own in a group (`od := {at: std.top, pocket:
pocket}`) now stands in a frame of its own, which a mate through the port places; through 0.216
such an instance stood in the frame around its call, and the mate conflicted with it. Three
modules arrive in the library: `std.ports` (the interfaces and the mates `seats_in`, `abuts`,
`grooves`, and `Station`), `std.bearings` (ISO 15 rows, `Bearing`, `Held`) and
`std.retaining` (DIN 471/472 rows, `Ring`). Nothing a document wrote before reads
differently.

**[0.216] A declared name ends its line, though a relation shares it** (#904). A line ending in a
joint word continues its chain onto the next (§6.6), so a point a document named `level` closed a
line as a second joint word — `std.origin distance(>= 0mm, along: u) level` took the next line's
first name as its operand, and that line was "more on this line than the statement wanted",
everything it declared "no such entity". A name the document declares, standing bare at the
line's end after another joint's word, is now that joint's right operand, in the parser and the
colouring alike. A word no declaration takes continues its chain as before.

**[0.215] A flank's margin may read an unknown** (#904). `flank regular(m, by: tool) within
blank` held a flank's least area factor to a number, and a number reading an unknown was E040
("a flank's least area factor is held to a number"). It is now an equation like any dimension
written over an unknown (§6.15.3): `regular(least, …)` on two flanks, `least` a formal left out,
holds them to each other, so a setting both read — a face mill's pressure shift — is found where
the two are equally far from their folds. `regular(>= least, …)` is a bound read at the unknown's
value. Nothing a document wrote before reads differently.

**[0.214] A claim over one frame says what it leaves standing** (#904 A11). A claim over a
frame's roll turns the solids placed under that frame and no other (§9.8), so a solid placed at an
instant of another frame's motion stands where it is read through the sweep — a planet's gear
claimed over its sun's frame stood still while the sun turned half a pitch into it, and the claim
was refuted where the train runs clear, saying nothing of why. Such a solid, named by the claim,
is now **W117** at the claim's operand (a copy so placed inside a body the claim names is a
pattern's, drawn still, and says nothing), naming the frame it was read at and how to run frames together: write each one's
value over one declared parameter (`param t: Angle over (a, b)`, `fix(value == t) f` for each),
draw each solid at its frame (`s := x at f`) and claim over `t`, which stands the drawing at every
sample with each joint turned at its ratio. Nothing is judged differently.

**[0.213] Sets written in place as arguments.** A `set` formal takes a set written in place: a
set literal, or a call of a component standing whole as the argument, one inside another's alike —
`Join(std.sets.Segment(a, b), std.sets.Segment(c, d))`, `Grow({ x | x distance(<= 2mm) c }, d:
1mm)` — each the set an anonymous instance of it is, as if named on the line before (§4.1).
Through 0.212 an argument was a reference and never a call, so each was E103: "`A` wants a set,
not `std.sets.Segment(a, b)`", and every set a word was given had a name of its own.

**[0.212] Some points of sets.** `some` binds points of sets as well as an instant of a running
number (§6.21): in a set's body, `some q in A, r in B: p in X` is the points `p` that some point of
each set puts in `X`. Where `X` is the segment between the bound points (`std.sets.Segment(q, r)`,
either end a point of the drawing instead) it is **the join** of their sets — of convex sets their
hull — read where each is the hull of finitely many points (a point, a segment, a convex polygon
drawn as a face, a solid of planes meeting in convex edges, another join) and built exactly as the kernel's hull of them: a tetrahedron is
`{ p | some q in Segment(a, b), r in Segment(c, d): p in Segment(q, r) }`, a pyramid `{ p | some q
in base: p in Segment(apex, q) }`, and joins nest, so brep-bench's square-to-octagon transition is
the join of a square and an octagon each written as one. Where `X` is a ball about one bound point
(`p distance(<= d) q`) it is that point's set grown, `p distance(<= d) A`. Any other relation, a
polygon turning both ways, a set with a curved boundary, and a `some` whose set's point is a drawn
one are refused by name. Through 0.211 `some` read only a running number, and `some q in A: …`
was E001: "`some` reads one instant of a running number: `some t in (a, b): p in X at(under: m)
t`, `some s: p in F at s` or `some h: p in F at(along: n) h`"; a convex polyhedron was written as
the half-spaces behind its faces' planes, which still reads.

**[0.211] A list of names** (#882). A list may name what is drawn (§12.10): `repeat e in
[box.near, box.far] { … }`, or `ends := [box.near, box.far]` walked as `repeat e in ends`, makes a
copy per name, `e` that copy's name for it, as a walk over a solid's faces or a chain's edges names
its own — faces, edges, points alike. A list's items are all values or all names, and an item that
is not the first's kind is E103 saying so; a name that names nothing is E101 at the item. Through
0.210 every item was read as a number, so a face path was E103 as one "not a number here — nothing
in scope gives it one", and a plate's rounds were written out or found by walking every face and
keeping those a `when` named. A list's last item is read as a reference as the others are, where it
was read as an expression.

**[0.210] A round over a round's face** (#879). A face a round of a body made is listed to a
block over the body's faces by the name the body's boundary has for it — a round's `round`, a
chamfer's `flat`: `box.vert.taken.round` (§6.9) — and a name once, however many edges the round
ran along. Through 0.209 it was listed by the name of the set in the word's body (`taken.run`),
which the body's boundary does not have: a round over a *chamfer's* face was made, the two names
being one by chance (`flat`), and a round over a *round's* (`box.near round(r: 1mm) box.vert`) made
nothing and said nothing. Which faces `meets` and how one lies (`parallel`, `perpendicular`) is
read in the layer the round that asks stands in: through 0.209 it was read off the finished body,
where two faces a round parted meet no longer, so a named round over a named round's faces
unmade the first and ended **W116**, naming faces that were there. Nothing else a document
writes changes: rounds of one body that name nothing of each other each read it before either, as
ever, and a round over a rounded body is a round of a solid of it — `part := solid(box)`, then
`part.box.near round(r: 1mm) part.box`, the rim round the corners' arcs as one tangent run
(`rust/examples/rounds/rim.sv`), built exactly now that the rounds' faces are among
`part.box`'s. A round the kernel does not build is said by its body and its label (`` `box`'s
round or chamfer `vert.taken` ``), not by the name of the use that made its solid.

**[0.209] An edge in several runs ends where each run does** (#881). `p in S.ends`, `S` an edge
whose edges are in several runs (a crease a slot through one face cuts across), holds `p` to the
ends of the run nearest it (§ Where an edge ends). Through 0.208 it held `p` within the ends of
every run at once: the runs either side of a slot end on its two square sides, facing each other,
so `std.rounds`' `Run` and `Fill` held nowhere, and the round, built exactly along each run up to
the slot's walls, was refused as disagreeing with the field (a fillet where a foot meets a plate,
with slots in the foot running into the plate's base). Runs ending alike — each on a post's side,
kept outside every post — read as they did.

**[0.208] A face swept up a screw, in place** (#846). `some t in (a, b): p in sec at(under: m)
t`, a face's patch over an interval written in place, is read under a screw or a slide as under a
turn (§6.21): the face where the motion stands it at `a`, carried to `b`, built exactly by the
kernel (as a face family over a declared parameter the statements say a screw carries) and read
point by point by the field, each held to the other. It names no running parameter, so a
component's body may write it, and a part that cuts a helical tooth space or a thread is one
component: through 0.207 it was E080 ("a slide, a screw or a motion of several steps is not read
yet"), and the sweep had to be a face family over a parameter every document drawing the part
declared, handed in. A screw's face lies square to its axis, or in a plane holding it on one side
(a thread drawn through its axis), spanning less than the screw rises a turn where it is carried
more than one; a slide's face is crossed by its direction; anything else is E080 naming why. A
turn's sweep whose interval begins away from nothing (`std.solids.Revolution(sec, about: ax, from:
10deg, to: 90deg)`), read by its field alone through 0.207, is built exactly too. Its faces are
named by the rule a revolution's are: its section's sides by their edges, `start` and `end`.

**[0.207] A planet rides its valued carrier** (#823). A frame declared in a valued frame's `in`
block is drawn there as the rest of the block is (§6.14): it rides on the valued frame no more, its
joint turns about its axis where the relations hold it (a pin the block draws, where the value puts
it), and its own block's planes are those of the outer block as the value carries them; where it
has a value too, `(P in carrier) in planet`. So an epicyclic train scrubbed by one parameter is
drawn as it is built, the planet in its carrier, every joint `fix(value == t)`. Through 0.206 the
frame rode on the valued frame and was E080, and the elaborator read the inner frame as a plane,
saying a stray E105 and naming hidden twins (`#in362`); a plane so carried is now named as the
source reads it, `std.top in carrier`. A statement in two valued frames the inner of which is
declared outside the outer's block is E080, and so is one in the inner frame's block outside the
outer's.

**[0.206] The body words are words of `std.solids`** (#783 P3). A body is a set some of whose
statements are said where it is not declared — the language's primitive: `B or { p | p in x }`
adds a disjunct to its stock (what is in union with it), `B and { p | p not in x }` and `B and { p
| p in x }` a conjunct (what is cut from it, what it keeps in common), so the body is `{ p | p in
stock or p in x₁ …; p not in y₁; …; p in z₁; … }`, its disjunction first — the body rule as it
was, a pocket eating a boss in union with the same body. `cut`, `union` and `common` are defined in
`std.solids` over it (`x cut B := B and { p | p not in x }`), no longer the grammar's reserved
words, and imported bare as any word is: `use std.solids (cut, union, common)`, the names a file
uses; one used and not imported is E102 naming the import, and a file may name a thing `cut`. One
solid within another is claimed as what holds of every point of it, `claim every q in a: q in b`;
`every` is read so, in a claim, and drawn ∀ in the editor; `claim a inside b` is refused naming it.
The examples import the words they use (`scripts/body_words_imported.py`), every report, STEP
assembly and STL of them the old spelling's to the byte.

**[0.205] Sets in the notation of sets** (#783). A set is written with the words mathematics has
for one (§6.21): `p in S` puts a point in a set — its statements at the point as written, a
region's bounds kept — and `p not in S` out of one with an inside; `boundary(S)` is the set's
boundary, defined once for every set (a ball's sphere, a cylinder's skin, the surface a face lies
on, `boundary(a.side)`); `or` joins memberships in a set's body, the union (`{ p | p in a or p in b
}`, De Morgan over what is not in either, so the union of two solids named whole is the body term,
built exactly); and the existential over a running number is a word: `some t in (a, b): p in X
at(under: m, seen_from: g) t` is what `X` occupies at some roll of the interval, `some t: … at(…) t`
at any roll (bounded by what it is cut from), `some s: p in F at s` a face family over a declared
`param s`, and `some h: p in F at(along: n) h` the prism through a face (`not some …` what is not in
it). An interval is `(a, b)`, closed at both ends: `[a, b]` is a list, and `some t in [a, b]` is
refused naming the spelling. `every` is reserved. A face is its patch, `p in a`, and the side of its
surface its material is on, `p in a.side`. A placement in a jointed frame is `n := x at f`, beside
the reading at an instant, `x at(under: m) τ`; and a face not among a solid's, in a `when`, is `w
not in A`. **No number is read as a bound unasked**: through 0.204 `p inside std.sets.Sphere(c, r)`
read the sphere's radius as one and meant the ball; now `p in std.sets.Sphere(c, r)` is on the
sphere, and `std.sets` defines regions — `Ball`, `Cylinder`, `Cone`, `ConeThrough`, `HalfSpace`,
`Rod` — beside the sphere and `Segment`, whose surfaces are their boundaries
(`l tangent boundary(shaft)`, `M in boundary(gc)`, `envelope(boundary(cutter) over t in (a, b),
…)`). The distance from a set is the ordinary one, nothing inside it: `p distance(d) ball` is
outside the ball, and from what is not in it `p distance(d) { q | q not in ball }`. **Retired**, each
refused naming its replacement: `inside` and `outside` (but `claim a inside b` between solids, one
within another, which stays), `coincident` against a set, `S.surface`, `over` in a relation's
parentheses, `side:` on a distance from a set with an inside (a developable sheet, two sides and no
inside, keeps it), `std.sets.Offset` (a set grown is one statement, `{ q | q distance(<= d) S }`;
a solid grown, built exactly, is `std.rounds.Grown` as before), `n := x in f` and `when not w in A`. The examples
are rewritten (`scripts/sets_in_notation.py`), every report, STEP assembly and STL of them the old
spelling's to the byte.

**[0.204] A face along a direction** (#763). A `when` may ask how a face lies against a direction
drawn: `f parallel l`, the face's surface holding `l`'s direction at every point (a plane holding
it, a cylinder about it, a side swept along it), and `f perpendicular l`, the face a plane square to
it — what the relation words say of a plane and an axis, asked rather than stated (§12.9). `l` is an
axis (`std.z`, a frame's own in a body standing in one), a line or a frame's axis. Read where the
drawing solves, as `meets` is (0.202): a block that comes out the other way there is decided again
at that pose, and **E080** where it still does. So
which edges a round or a chamfer takes is picked by a block over the faces, written in Solvent, and
not by an option of the word: `repeat f in A { repeat g in B { when f parallel std.z and g parallel
std.z { f round(r: 3mm) g } } }` rounds the edges along `std.z` alone (`rounds/hub.sv`, a beam into
a post whose arc at the beam's top is left sharp). Through 0.203 `parallel` and `perpendicular` in a
condition were a syntax error, and a part was split in two to leave such an edge unnamed. Nothing
written before is read differently.

**[0.203] An operand named by its whole path** (#760). Through a body, an operand is a step of
its faces' names as the body's scope writes it, whole (§6.21): the `body` of an instance `hub`
unioned into `part` is `hub.body`, its faces `part.hub.body.ab`, … and `part.hub` names every one.
Through 0.202 a step was the operand's name's last segment, so the `body` of every instance was one
step and their faces one name: `spine.body` and `hub.body` unioned into `part` were both
`part.body`, and a round between them could not be written without a wrapper solid for each
(`k_hub := solid(hub.body)`). A copy on the way is an index on the declaration it holds: the `pad`
of an instance `joint` a `repeat` makes is `joint[1].pad` (`part.joint` every copy's faces,
`part.joint[1]` one's), where through 0.202 it was `pad`, every copy's alike. An operand from outside
the body's scope (a solid an instance was given) keeps its own name's last segment, and a word's
solids theirs (`plate.rim.taken`). A face path a block over a solid's faces runs over — a round's,
a chamfer's — that names no face of the solid is said at the statement that wrote it (**W116**), with
the steps the solid's faces are named by where the path leaves them; through 0.202 it made nothing,
silently. And the faces of the closed instances of one binding a body is made of (the `pad`s of
a `repeat`'s copies, each an instance in a frame of its own) are read by a round under these
names too: through 0.202 the reading named them by keys no path writes, so every round over them
made nothing, and said nothing. A face path written through an operand with a dotted name (`frame.foot` for
`blank.foot`) is written whole now (`frame.blank.foot`); reported face names change with it.

**[0.202] Faces meet where the drawing solves** (#761). `a meets b` (§12.9) was decided only where
the drawing is seeded, so a shape whose seed is not its size or its place left a block out: a
circle whose radius only `radius(r)` says starts at a radius of 1, a part placed by `seats` starts
at its frame's origin, and a round between a beam and a post that meet in the drawing as solved
was **E080** ("meet where the drawing solves, but not where it is seeded"), fixed only by seeds
written to say again what the dimensions and the mates do. Now, where a pair read apart at the
seeds meets where the drawing solves, the condition is decided again there — the document
elaborated once more, its solids' faces read at the solved pose — and the block is made. Only a
solve that settles is read so. The seeds, and every solved position, are unchanged; a document
with no such pair elaborates as before, and one with a pair read apart is solved once more while
it is elaborated. E080 stays for a pair still read apart that meets once the drawing solves again.

**[0.201] A countersink** (#765). `std.solids.Countersink(rim: face, angle: Angle)` is the cone
under a circle whose sides meet at the included angle, as a drawing calls one out: `Drafted`'s lean
at `tan(angle / 2)` with the one ordinate `<= 0mm`, so it runs to its point and states no depth
(§6.9). A lean about a whole circle is read about the circle's axis, so the cone is built exactly,
and the same set written by hand alike; its faces are `.near` and the side named by the rim's edge.
The rim is drawn where the sink opens, on a plane lying on the face it is cut from: a draft's sides
lean from the plane its face is drawn in, whatever its ordinates. A drafted prism whose side comes
to nothing within its ordinates is refused as before, now saying how far from that plane it comes
to nothing. Nothing written before is read differently.

**[0.200] A line is a motion** (#748). Wherever a reading names a frame, `under:` or
`seen_from:`, it may name a line or an axis instead: the turn about it, a radian a radian of the
roll (§6.14). Through 0.199 only a face's patch swept into a region solid read a line so (the body
of `std.solids.Revolution`); a point carried to a roll (`X coincident(under: ax, t == τ) x`), a
solid placed at an instant (`tool at(under: ax) θ`), swept or rolled (`solid({ p | p inside(under:
ax, over t in (a, b)) tool })`), an envelope and a meshing refused it (E040, "a motion is read off
a frame"). Each now reads it as it would a frame `f` with `f turns(1) ax`, with no frame declared
and so no unknown added; every reading naming one line reads one turn. Nothing written before is
read differently.

**[0.199] Solids as sets** (#737). A solid is the points of a set and nothing else: `solid(S)` is
the one constructor (§6.9), `solid()` the empty body. The set is named or written in the brackets —
a set literal, `solid({ p | … })`, or a family's call, `solid(std.solids.Prism(sec, from: -30mm, to:
0mm))` — and a `face(…)` may stand in place as such a call's argument
(`std.solids.Through(face(hole))`). The prism, the drafted prism, the revolution and the prism
through a body are words of a new module of the standard library, **`std.solids`** (`use
std.solids`, `rust/lib/std/solids.sv`), written over the language's own words: `Prism(section, from,
to)`, `Drafted(section, from, to, draft)`, `Revolution(section, about, from = 0deg, to = 360deg)`
and `Through(section)`. An implementation recognises a set by its terms, never by a word's name, so
the same set written by hand builds the same solid, exactly — its faces named by one rule (a
section's sides by the edges they are swept from; of two ordinates the greater bounds `near`, the
lesser `far`; a turn short of a whole one capped `start` and `end`), its volume and its exported
bytes alike; a set none of the words is stays a region, read point by point. Two things the language
did not have make the words: **a drawn face is a set** at a region solid's point (§6.21) — `p inside
sec` the prism over it, unbounded along its normal, `p distance(<= d, side: outside) sec` grown in
its plane, `p distance(>= a, along: n) sec` an ordinate along its normal — and **the existential
over a running parameter** in a relation's parentheses, `over t in (a, b)` or `over s` a declared
parameter (`coincident` and `inside`, §6.21): `p coincident(under: m, over t in (a, b)) sec` is what
the face occupies under the motion at some roll, the revolution's body. A set in place in `solid(…)`
whose body is one such statement is the sweep of the same points, so a motion's sweep and a face
family are sets too. Retired, each **E001** at the spelling, its message naming the replacement
written from the document's own arguments (`scripts/solids_as_sets.py` rewrites a document):

| through 0.198 | now |
|---|---|
| `solid(F, depth: d)` | `solid(std.solids.Prism(F, from: -d, to: 0))` |
| `solid(F, from: a, to: b)` | `solid(std.solids.Prism(F, from: a, to: b))` |
| `solid(F, from: a, to: b, draft: θ)` (or `depth:`) | `solid(std.solids.Drafted(F, from: a, to: b, draft: θ))` |
| `solid(F, about: l)`, `sweep: S`, `sense: cw` | `std.solids.Revolution(F, about: l)`, `to: S`, `from: -S, to: 0deg` |
| `solid(F, through: B)` | `solid(std.solids.Through(F))`, cut from `B` |
| `sweep(tool over t in (a, b), under: m, seen_from: g)` | `solid({ p \| p inside(under: m, seen_from: g, over t in (a, b)) tool })` |
| `sweep(tool, through: B, under: m)` | `solid({ p \| p inside(under: m) tool })`, cut from `B` |
| `sweep(I(…).f over s)`, `sweep(sec over s)` | `solid({ p \| p coincident(over s) I(…).f })`, `… sec })` |

A prism through everything and a whole-roll sweep name no body: each is bounded by its context,
every body it — or a copy of it placed at a roll — is cut from or kept in common with, so `pin cut
a` and `pin cut b` take the pin's whole extent from both, and a pattern's copies each reach
through their own (#746; at first the first body it was cut from bounded it alone). One cut from
nothing is E080 at its declaration. A line named `under:` is the turn
about it, so a revolution adds no unknown. **Outside a set of several statements** (a conjunction,
an interval, several numbers) is its complement, where any of them fails — through 0.198 refused as
a choice of root — so a union is `{ p | p outside { q | q outside a; q outside b } }`; and a set of
solids named whole (inside one, outside others, or outside what is outside several) is the body
term over them, `{ p | p inside plate; p outside bore }` the solid `bore cut plate` makes. The body
words keep their meaning, now said as a set. A body of statements breaks its lines inside
brackets too (`solid({ p | …` over several lines). The canonical printer writes the new spellings,
so the workspace's gestures (extrude, revolve, a cut through, a set swept) splice them, adding `use
std.solids`. The developables' `coincident(t in (0, 1))`, a place on a curve, is unchanged.

**[0.198] A body shelled.** `A shell(t: 2mm) B`, a word of `std.rounds` (§6.9), hollows the
body `B`'s faces are of to walls `t` thick, open through the faces of `A`: of its material only what
lies within `t` of one of its faces not among `A`'s is kept, so each wall is its face moved in by
`t`, its inner faces meeting sharp within a convex edge and rounded by `t` within a concave one.
`shell(t: 2mm) X` leaves every face closed, a sealed hollow: what lies within `t` of everything
outside `X`. It is the language's own words — the cavity `{ c | c inside B }` with each kept face's
wall `{ p | p distance(<= t) w }` cut from it, cut from the body — and acts on the body after its
other terms, as a round does. **The stratum** now counts a body standing on a region that reads a
body's faces among that body's readers (the cavity, its walls cut from it), where it had refused
it; no body any earlier document wrote changes. Where the body is a prism of straight edges with
what is cut from it and nothing put on it, the shell is built exactly — the cavity a prism, its
section's edges moved in and arcs about its reflex corners, less each cut grown by the thickness —
and exports to STEP (its section's arcs moved in about their centres, a cup's whole circle too);
where bosses are put on it, or it is turned, by its walls, what lies within the thickness of
what is outside it, built as a body grown is about its faces turned inside out (a boss's foot
rounded within by the thickness). A wall standing on a face left open, or a body neither builds,
is read point by point, and an exact export refuses it by name.
Every solved position is unchanged.

**[0.197] A claim over a declared parameter.** `claim over t in (a, b) { … }` runs along a
`param t: Angle over (…)` the drawing follows, as it runs along an unknown or a frame's roll
(§9.8, #633): the drawing is stood at each sampled value on the branch its march carried, and
the claims read the solids there — a solid drawn in a frame whose value reads `t` (`shown := arm
in swing`, `fix(value == t) swing`) placed at that value — so an arm swinging into a post is
refuted where it was judged only at rest and held.  `claim over t { … }` runs over the whole of
the parameter's interval; a stretch outside it is E103.  A refuted sweep now reports the sample
where the claim fails by most, not the first where it fails.  Before, naming a parameter was
E040.  No solved position changes.

**[0.196] A part's colour.** A drawing's style rule takes `fill: #RGB` or `#RRGGBB` (§13.2):
the colour of the parts its model path names — an object, a scope holding objects, or a solid an
object is made of — and of every other placement of each, since the instances of one part
(one binding, #566) are one colour, as they are in a CAD assembly. It is a part's and not a
sheet's ink, so it stands only in a rule outside every sheet and never on a class; a `fill`
naming no object is an error. The workspace shades each part in its drawing's colour, read from
the `.svd` beside the model with its stem, and `solventc --step-assembly` writes it into the STEP
file (AP214's styled items), from that drawing or the one `--drawing` names; a part no rule
colours takes a palette colour drawn from what the part is, not its numbers, so it holds across an
edit and a reload. No model changes, and every solved position is unchanged.

**[0.195] The standard library in modules.** `std` had grown to seventy-odd names in one flat
namespace — datums, placement words, figures, sets, rounds, panels, station words and joints side
by side — so it is now a root and seven modules under it (§14.4), each a module of its own by its
dotted path, in `rust/lib/std/`: `std.place` (`horizontal`, `vertical`, `offset`, `right_of`,
`coords`, `skew`, `turned`, `square`, `seats`, `raised`, …), `std.shapes` (`CenteredRectangle`,
`Ellipse`, `Polygon`, `Hex`, `hangs`), `std.sets` (`Sphere`, `Cylinder`, `Cone`, `ConeThrough`,
`HalfSpace`, `Offset`, `on_sphere`), `std.rounds` (`round`, `chamfer`, `Rounded`, `Chamfered`,
`Grown` and the sets they are made of), `std.panels` (`Developable`, `Development`),
`std.stations` (`On`, `OnLine`, `Helix`, `Along`, `Ruled`, `Twisted`, `scaled`, …) and
`std.motion` (`turns`, `screws`, `spins`, `slides`, `rolls`, `reciprocal`, `Screw`).  `std`
keeps the standard datums and `std.Turned`.  A file says `use std.sets` and writes
`std.sets.Sphere(c, r: 12mm)`, or `use std.rounds (round)` and writes `round(r: 2mm) block`; `use
std` is still what names `std.front`.  `std.Sphere` is refused (E101) saying it is
`std.sets.Sphere` under `use std.sets`, `use std (horizontal)` (E101) that `use std.place
(horizontal)` imports it, and a word written with nothing imported (E102) names the module under
`std` that defines it.  The Fillet and Chamfer tools write `use std.rounds (round)`.  Every example
and test document says its `use`s so; every solved position is unchanged.

**[0.194] A body grown.** `std.Grown(B, d)` makes `.body`, the points within `d` of the solid `B`,
its edges and corners rounded by `d` (§6.9): a clearance about a part, or a print's gap, is the
part's body grown rather than its sizes written again — radiatorbot's end-wall windows are
`std.Grown(uno.usb_plug, d: gap)` and `std.Grown(uno.jack_plug, d: gap)`. A negative `d` shrinks
`B`, and nothing is `B`. It is a set of the language's own words, `{ p | distance(p, within) <= d }`
over `within := { c | c inside B }`, built exactly where every edge of `B` is convex and its faces
are planes and cylinders meeting at a prism's corners (each face's prism, each edge's wedge and
each corner's sector of the ball glued to the body, nothing intersected); elsewhere it is read
point by point and an exact export says so by name. **The distance from within a body in pieces**
is the distance from the nearest piece (§6.21): within all of its faces at once had held nowhere,
so such a set read no material. A prism drawn far from its plane's origin is read point by point
within a box its own size, where it had been within the disc about that origin. Every solved
position is unchanged.

**[0.193] Lists, and a block over one.** A list is values in order, in brackets — `holes :=
[(-13.97mm, 0mm), (-12.7mm, top_y), (38.1mm, 5.08mm), (38.1mm, 33.02mm)]` — each item a number, a
vector or a group in braces, and `repeat h in holes { … }` makes a copy per item, `h` that copy's
item: a number, or a group of numbers read by member (`h.x`) and handed on whole (§12.10). A list
may be written in place, `repeat d in [2mm, 3mm] { … }`; `cycle h in L` closes; `as i` is the
index as before. A list is a group whose members are its items by place, so it is a member of a
group, imported from a module and read in a definition's body as any group of numbers is. A
pattern off a grid — a board's four mounting holes — was written as copies of its statements or as
a count's arithmetic (`j * (b - a)`) hiding the places; through 0.192 `[` began no value. Every
solved position is unchanged.

**[0.192] Developable panels.** A sheet cut flat and bent to shape — a plywood boat's strake, a
duct adapter, a rectangle to a round — is written as two definitions in `std.sv`: `std.Developable(a,
b)`, the set of points on the ruling between a point of `a` and a point of `b` where one plane
touches both, `b` running through it the way `a` does, and `std.Development(S, s, d)`, the panel's
layer `d` out laid in a plane from the ruling through `s`, an isometry along rulings stated and
nothing else (§6.21). The core recognises the bodies by what they say, a hand-written copy too, and
builds them exactly: the rulings where `det(a′, b′, b − a) = 0`, fans at corners and at ends, a band
come round, and the pattern by integrating the isometry; refusals (rulings that fold, a ruling along
a rail, no ruling of `sense: same`, a band that does not come round, one rail closed and one open)
are **E080**, once at each use. The definitions needed four additions, each general. **A plane
touching a path**, `T tangent(at: m) k`, `k` a line, a circle, an arc or a curve traced in space:
`m` in the plane and the path's tangent there in it (§9.2); `sense:`, how a second path runs
through it, is read between two in a sheet's body. **A contact over an interval**, `p coincident(t
in (0, 1)) line(m, n)`: the incidence and its place bounded, which in a set's body does not make
the set a region (§6.21). **Rates against rates** in a body that states a rate: `rate(x over s)
equal rate(y over s)` and `rate(x over s) angle(rate(y over s), l) k`, through 0.191 refused as
reading two rates or a magnitude (§6.5). **The sides of a sheet**: `q distance(<= d, side:
outside) S` of a sheet is its band along the normal, square at its edges, and `solid(…)` of it is
the sheet, faceted from its rulings (its STEP refused until the ruled walls are written exactly);
`std.Offset(S, d:)` is its layer. `--where` reads a panel's `rulings`, `fans`, `closed` and `area`,
and a pattern's laid rails' lengths, its area and its box. A plane touching a line at a point,
through 0.191 **E040**, now holds it; every other solved position is unchanged. Examples in
`rust/examples/developable/`. (Issue #645.)

**[0.191] A chosen number.** `if(COND, A, B)` is `A` where `COND` holds and `B` where it does
not (§3.3), a value where `when` is a block of statements (§12.9): a number that differs between a
block's copies is one statement, `a distance(if(k == 0, 5mm, 7mm * k)) q`, where it took a `when`
per case or arithmetic over the index (`j * near_dx`). `COND` is a `when`'s, decided at elaboration
from numbers alone: one reading an unknown of the drawing is **E103** where a value is defined and
**W110** in a dimension, as `sin(beta)` is; `in` and `meets` in it are **E103**. Both sides are
worked out and agree in dimension as `+`'s operands do (`if(c, w, 10)`, `w` a length, is **E103**).
In a traced curve's formula the condition reads only the document's numbers; one over a formal is
refused, and chosen where the component is called. `if` is a built-in name, as `sqrt` is: a
definition named `if` is warned as one shadowing a function. `c ? a : b` is not adopted: `:` is
a named argument's in every call, and `?` is no token of the language. Every solved position is
unchanged.

**[0.190] A refuted claim says where.** A claim about two solids that is refuted or undecided says,
under its measurement, the face of each by its path through the operands and where in the world
they meet: `deepest at (…), between a.f and b.g` where their material is common (the centre of the
largest ball both hold, which the thickness is read from), `nearest at (…), between …` where their
boundaries touch or cross, and `nearest between a.f at (…) and b.g at (…)` where they are apart
(§9.8). A claim over a sweep says it at the pose it reports. The JSON carries it as `nearest`
(`a`, `b`, `atA`, `atB`, `deepest`) on the claim and on every valid pose, for a claim that holds
too. Nothing is measured differently. (A request from radiatorbot: `claim uno.tails clear(0.5mm)
frame_part` refuted at −0.71 named no tail and no post.)

**[0.189] An instance's numbers, read from outside it.** `b.n` names a number the body of the
instance `b` defines — a value, an input with a value, a group's member — worked out from what the
call gave it, as `ball.r` names a formal (§8): `shield_z := uno_z + shield.top` reads `Shield`'s
`top` rather than a second copy of its formula. A path reaches through an instance the body writes
(`st.base.top`). Either is read in a definition as well as by a statement, the body writing the call
worked out in dependency order with it: through 0.188 a definition reading even a formal,
`y := b.w + 1mm`, was **E103**, and a body's own number was not read at all (`` `shield.top` is not
a number here — nothing in scope gives it one ``). A definition the call reads that reads the
number back is **E041**; a number the call leaves unable to work out is **E103** where it is read.
A formal a call leaves to its default reads as that default from outside, where it read as an
unknown. Every solved position is unchanged.

**[0.188] A zero ordinate is a number.** `p distance(0mm, along: u) P`, and `p coords(du: 0mm,
dv: 5mm) P` through it, is an ordinate of zero — a dimension, drawn and edited as any other
(§6.7). Through 0.187 a zero written as a literal was **E040**, naming `level`, while a zero a
name or an expression came to (`cx := (x0 + x1) / 2`) was accepted: a component placing a point
by its ordinates read either way, and one written in fear of the refusal branched on each
ordinate being zero. `a level(t) b` is unchanged, the same row with no number, and a step's
literal zero (`step(v: 0mm)`, back onto the axis) is still its level (§6.6). A document that
elaborated still does, and every solved position is unchanged.

**[0.187] Faces that meet.** A `when` may ask whether two faces share a point: `a meets b`,
`a` and `b` faces of one solid a face repeat runs over, holds where they share an edge or a corner
of its boundary as made by the terms that do not read its faces (§12.9). It is decided where the
block is elaborated, so where the drawing is seeded; a pair it reads apart that meets where the
drawing solves is **E080** at the document's statement that made the block. Faces of two solids,
and a face a round made that the faces it reads have not, are taken to meet; a name that is no
face is **E103**. `std`'s `A round(r) B` and `A chamfer(d) B` now pair only faces that meet, and
round a corner only of three that each meet the other two, so a round over a body's faces makes
copies for its edges and corners rather than for every two and three of the faces it lists: a disc
whose web four turned spokes cut was past the expansion's limit of 200000 statements, and builds in
under a second. An expansion past that limit is said once, at the document's statement that
reached it, and nothing of it is built, where before each body the walk was in said it, at the
`use std` line, and every name the rest would have made was then said missing. Every solved
position is unchanged. (Issue #625.)

**[0.186] An orientation word may be a name.** `ccw` and `cw` are calls and nothing else (§9.6),
so a definition may bear either as a name (`cw := ConjugateWheel(…)`, a conjugate wheel) and the
word with no `(` after it is that name wherever it stands (§1.3): `claim cw.body clear(1mm)
ccw.body`, `cw.rim.center coincident hub`, `hub coincident cw.rim.center`. A definition was already
admitted and the name read mid-statement; a statement opening with it was taken for the predicate
missing its brackets (**E001**, then **E040** or **E103** about an orientation), and one reading it
after a constraint word took it for a second joint word. `ccw(a, b, c)` reads as before. (Issue
#616.)

**[0.185] A mate said once.** A relation word's body may read the datums of an instance it is
given, as an operand or an entity parameter (`g.std.origin`, §9.9), and a statement writing the
word reads them from outside as one writing `d.std.origin` would (§8): the instance stands in a
frame of its own, placed by the body's relations — through any word the body uses in turn, an
instance whose body reads no datum **E111** where the word is used, a culprit read as the word
(`d seats(turn: 15deg, up: std.z, east: std.x) b`). Through 0.184 such a use was refused, each of
the body's relations saying it did not know what its operands were (**E040**). The standard library
gains two words: `g seats(turn, up, east) p`, the mate of an instance drawn about its own origin —
its origin on `p`, its z along `up`, its x turned `turn` from `east` about `up` — and `q raised(d,
along) p`, `q` the distance `d` from `p` along `along` on the axis through `p` that runs that way,
the station a part's origin seats on. The language gains no keyword or statement form, and every
solved position is unchanged. (Issue #595.)

**[0.184] A group is a value.** `small := sizes`, where `sizes` names a group (the file's, a
group formal, a nested one or a used module's, `engine.dims.handle`), names the same group: its
members read through either name, either handed to a `group` formal, nothing made. A group may be
written in braces where a `group` formal takes it, `Bar({length: s.length + 2 * o, origin: o})`,
its members read in the caller's scope and an interface typing the formal judging it at the
argument; braces given to a formal that takes no group are **E103**, where before every braced
argument was. A body hands on a group among its file's constants, as it reads its members:
`Disc(sizes)` inside a component, by the file's name for it, unless a formal or a name of the body
hides it; one naming the file's geometry is **E103**, the drawing out of a body's reach as before.
A group read as a number is said to be a group (`` `engine.dims.handle` is a group, and a group is
not a number``) rather than as a member its module lacks. The language gains no word. Every solved
position is unchanged. (Issue #594.)

**[0.183] A claim over values.** `claim` before a comparison of the document's numbers —
`claim handle_stall_torque >= 2Nm`, `claim 2 * ratio > 30 and teeth != 12`, a condition as a
`when` writes one — asserts it of the values it reads (§9.7). A value is worked out before the
solve, so the claim is judged there, a **theorem** or **violated** and never consuming, each
comparison kept within 10⁻⁹ of rounding; in a component's body it is judged once per instance.
One reading an unknown of the drawing, or a value written over one, is **E040**; a name that is
no number **E101**, two dimensions compared **E103**. A statement after `claim` is a condition
where it opens with a number, a bracket, a sign or a function of numbers, or where its first name
is followed by arithmetic or a comparison; every relation claim reads as it did. *Non-normative:*
the reference implementation carries every number a document names out of elaboration under its
absolute name, and says one in the unit it reads in — a power of length and angle in the
document's unit and degrees, a figure with a mass, a time or a current in SI (`torque = 0.0864
N·m` in any document's lengths); `solventc --where ratio` reads one, `--json` gives them as
`values`, and each claim is said with what it reads (`claim torque >= 2Nm — refuted: torque =
0.0864 N·m`), as `valueClaims` under `--json`. (Issue #596.)

**[0.182] A block's word may be a name.** `repeat`, `cycle`, `ring` and `when` open a block only
where a header follows them (§1.3): `ring := Gear(…)` names a ring gear, and a statement starting
with the name is about it where the next token is `.` or a constraint word with no `{` opened on the
line — `ring.std.origin coincident hub`, `ring coincident hub`. A definition was already admitted;
a statement reading it was taken for the block's header and refused with the block's message, at a
column inside the statement (`a \`ring\` names what its copies turn about`). A header always runs on
its line to its `{`, so no block is read otherwise than before. (Issue #598.)

**[0.181] A module's parameter is its drawing's.** A file that declares a parameter that runs
(`param spin: Angle over (0deg, 360deg)`, §6.3) beside the drawing that reads it — a part opened on
its own to scrub its joint — is now a module as it stands (§14.4): `use` leaves the parameter out
with the drawing, as it leaves the drawing and the `preview`, where through 0.180 it was **E040**
at the `use`. A component never saw one, so nothing a module contributes changes; a module's
parameter is named by nothing outside it (`part.spin` names nothing, and `use part (spin)` is
**E101**). A file opened as the document reads its parameters as before. (Issue #593.)

**[0.180] A filled body drives.** A driving `deflection(p, along: d) == v` of a point of a solid
read in three dimensions that is no prism — turned, united, cut — is a row of the drawing, as a
prism's is: the solid is meshed once where the drawing stands, the point naming the node nearest
it, and within the solve its boundary's nodes move with the surfaces its faces lie on — a prism's
caps and sides, a full turn's faces, each a function of the points, radii, planes and axes that make
it, a boolean trimming it and never changing it — while its other nodes follow them. A `mass(m)` or
`volume(v)` stated of such a solid is a row too, its boundary moved the same way. Through 0.179 the
deflection compiled nothing and was judged after the solve, and the measure was **E040**. A face of
a placed copy, a sweep, a round or a region, a drafted prism or a partial turn moves with nothing
yet: the requirement is **E040**, naming the face. An implementation MAY solve such a drive on a
coarse mesh first and finish it on its own; one that cannot afford a drive (a page solving on the
thread it draws on) MAY judge it after the solve, as a claim, and SHOULD say where it is driven. The
engine's connecting rod takes its web's thickness as a formal, `ConRod(pin, bore, wt: Length =
5mm)`, its default the rod it was; `sized_conrod.sv` sizes it by its small end's sag. (Issue #567,
from #510.)

**[0.179] A corner round is a joint.** `A -> round(r: R) B` rounds the corner where the lines `A`
and `B` of a chain meet with an arc of radius `R` tangent to both (§6.6): the arc (named where it
stands, `-> (k := round(r: R))`), its radius, a tangency at each end and the corner kept on both
lines as construction, each line now ending at a point of its own where the arc touches it. The
arc lies inside the corner, on the side the walk turns toward there — counter-clockwise at a left
turn, drawn from its end at a right one — held there by three stated orientations, so no seed and
no `ccw`/`cw` chooses which of the four tangent circles is meant; its points start where the
corner puts them. A trailing round at a `cycle`'s or `ring`'s `}` rounds the corner into the next
copy, and `-> round(…) close` the corner that closes a loop. A round at a straight-through corner,
or at a `repeat`'s brace, is **E040**. The language gains no keyword: `round` is read so only
beside a marker, and a bare `A round(r) B` is still `std`'s round of solids. *Non-normative:* the
reference implementation says a round that does not fit after the solve (`` `k` (r 9mm) runs past
`up`'s far end; it fits up to r 6mm``, two rounds overlapping on one line). The star handle of the
issue is four arms written as their corners: DOF 0, one root. Every solved position is unchanged.
(Issue #576.)

**[0.178] A mirrored placement.** A closed instance's call may end in `mirrored(front)`,
`mirrored(top)` or `mirrored(side)` (§8.2): the instance is its binding reflected in that datum plane
of the frame it stands in. Its body is solved as the preimage, where the same instance unmirrored
stands — the same rows, freedoms and diagnosis — and what it publishes, read from outside, is the
image: each entity its body makes reflected, its datums `b.std.D` the image's (`b.std.x × b.std.y =
−b.std.z`), its solids reflected; every frame stays right-handed. A mirrored instance that is not
closed is **E112**, new, and so for now is one in a `ring` or in another mirrored body, and a body
declaring a plane, an axis, a frame, a curve or a motion. The language gains one trailer and no
keyword or statement form; `mapped(…, mirror: true)`, which mirrors a profile within a drawing (a
loft's handed section), stays. *Non-normative:* the reference implementation derives the image from
the preimage with weights ±1, draws the image, and evaluates a left and a right of one binding once,
the reflection an improper rigid motion of the B-rep and the mesh. The hub motor's `Cover` and
`Revolved` are closed, drawing their frame's datum and axle from their own `std`: the brake-side
cover is `Cover(…) mirrored(front)`, and the left bearing, spacer and locknut are the right ones
mirrored, so `sg: Scalar`, its two `when` blocks, the corpus's only `mapped(…, mirror: true)`, the
`min`/`max` round the tapped holes and the six hand-negated stations go — 961 lines where there
were 964, 311 labelled arguments where there were 329, 14 solids built for its objects where there
were 17, and every solid the same to 5·10⁻¹² mm. Each cover draws its clearance holes, and the ring
its tapped holes, as a ring of its own from the table's numbers, and the assembly claims they meet. (Issue #578, from #523, #562
and #566.)

**[0.177] One figure, many placements.** A closed instance — one whose only geometric input is
the frame it stands in: a definition whose formals are numbers (or groups carrying numbers alone),
each given a constant, its call drawn in that frame or one of its datums — has a **binding**, its
definition and its arguments, and what it makes is a function of its binding read in that frame
(§8.2): two closed instances of one binding are one figure under two placements. An instance
declared in a `ring` stands in its copy's frame, the representative's turned: a relation of its
body may read the standard datums of the frame it stands in (`std.origin`, `std.x`, …), and a
relation word's operand there may too where the application declares nothing, where 0.47–0.176
refused both (**E021**, narrowed, §12.5). A declaration built on such a datum, a datum read by the
ring's own body outside any instance, an argument and every other outside reference are refused as
before. So a pattern of parts is `ring N about C { p := Peg(r: 3mm) }`, one binding under N
placements. The language gains no statement form, keyword or label. *Non-normative:* the reference
implementation evaluates a binding's solids once — exact B-rep and mesh — and places each
instance's by its frame, keyed by provenance; the solve is untouched. The hub motor's magnets
(`Magnet(theta: θ)`) and slot cutters (`Slot()`) are each one instance in their ring, where the
ring held the figure's statements and a `repeat` swept each copy's faces again: two bindings under 95
placements, 243 B-rep nodes built for the assembly before and 97 after, and every solid the same.
Every solved position is unchanged. (Issue #566, from #523 and #562.)

**[0.176] One definition form.** A braced definition is a function of its arguments and of the
frame its instance stands in, and every one is held to it (§8.2): E108, E109, the diagnosis read
through instances (D1–D3) and W207 apply to every drawn instance of every `component Name(…) { … }`,
where 0.162 held only those written `part`. `part` stops being a keyword: `part Name(…) {` is
**E100**, saying to write `component`, and `part` is a name like any other. Set families and
relation words are untouched. The frame an instance stands in is one of its inputs: the rows that
tie what it makes to that frame (a lift, a plane's axes through its origin, a twin's tie) are its
own, and a row placing what another instance made is that one's. A numeric formal the call leaves
unbound may be determined by the instance's own rows, as its output, or left to the parent. The
corpus's 56 `part` definitions are components; the definitions that broke the promise are fixed in
their text: the flows (`rates/`) say their home `initially` from formals, `ngon.sv`'s `Ngon`
exports its turn as `heading`, the hypoid's steps leave the numbers they set (`mn`, `rp`, `pa`, the
face mill's two settings) to the pair's own rows, the spheres and the grinding wheel say each fact
once, and `std.Frenet` holds its plane's `u` along its normal line rather than building the plane
over it. `std.Turn`, `std.Spin` and `std.Slide`, kept beside the joint words since 0.154, are
retired; `std.Rolls` is the word `a rolls(at: p, along: d) b`; `std.Screw(toward, m)` makes its
axis, `s.isa`, running the way a held `toward` does. `std.Along(g, up: u)` and `std.AlongFrenet(g)`
make the frame they hold, `f`, where they were given one; `std.CircleOnSphere(k, s, view)` is the
word `k on_sphere(view: v) s`. A `fix` of a joint's ratio must be a plain number and of its advance
a length (**E103**), the check the retired components made through their typed formals. The Rect
tool's `Rectangle` stands at a corner it is given, its first side level, the corner a point of
the document beside the instance. A circle carried whole by `mapped` holds its centre once. Every
solved position is unchanged. (Issue #562, from #523.)

**[0.175] What a body is made of is the drawing's.** A mass and a volume answer no load, so
neither is a scenario's: `mass(m) B` and `volume(v) B` are relations of the drawing, prefix words
(§9.1, §9.11) over a beam, a line a beam is drawn on, or a solid. Stated, each is a row the solve
holds — a beam's or a member's `ρ A L` (its `A L`), a prism's density times its face's area
through its depth — so it sizes a section's area read over an unknown, places a joint, or moves a
prism's points and radii, its face meshed once and moved with the drawing as a driving
deflection's region is; it reads no support and no load, so a drawing with no scenario at all is
sized by its mass. Claimed, each is judged on the solved drawing: `claim mass(m) B`, and — a claim
alone, since a bound on a mass chooses no root — `claim mass(<= m) B` and `claim mass(>= m) B`,
each value reported with its error beside the scenarios' answers (`mass(arm) is 10kg: driven ==
10kg, held`); a volume in the document's length cubed (`42000mm³`), written `42 * 1cm^3`. A mass of
a material stating no `rho` is **E040**, as is a bound not claimed and a measure of a solid that is
no prism stated. **`mass(B)` is no scenario output now**: through 0.174 a scenario claimed it, read
only where the scenario's supports held the body; `mass(…)` (or `volume(…)`) in a scenario is
refused as it is parsed, naming the drawing's statement, so a document that claimed a mass in a
scenario writes it out of it — `claim mass(B) <= 1kg` in `scenario s { … }` is `claim mass(<= 1kg)
B` beside it. The library's and the corpus's mass claims are moved so. `mass` and `volume` are
operator words, so no relation word may be defined as either. (Issue #510.)

**[0.174] A directed angle about an axis.** `angle` and `perpendicular` take `about: a` (§9.4):
`d1 angle(θ, about: a) d2` is the turn about axis `a`, by the right-hand rule and on the full turn,
from `d1`'s shadow on the plane square to `a` to `d2`'s, and `d1 perpendicular(sense: ccw, about:
a) d2` that turn at a quarter (`cw` the other). The directions are lines or axes, need not be square
to `a`, and the row has one root, where the unsigned `angle` and the bare `perpendicular` in space
hold either way round. `about:` is a label the language already reads as an axis (`solid(…,
about:)`, `std.Turn(f, about:)`), and no keyword is added. In a plane `about:` is the plane's normal,
unsaid: naming it is the plane's own statement, and naming anything else is **E040**, as are a
`perpendicular` with `about:` and no `sense:` and `about:` on any other word. A `sense:` in space
with no `about:` is refused as before, its message now naming `about:`. The V-twin's bank mates its
cylinder's x a quarter turn clockwise about its z from the plane of swing's normal
(`cyl.std.x perpendicular(sense: cw, about: cyl.std.z) pin.plane.normal`), where 0.173 left which
way round its y stood to the seed; every position is unchanged. (Issue #558, from #523.)

**[0.173] Which way an axis runs.** `parallel` takes `sense: same|opposite` (§9.4): the second
direction runs the way the first does, or the other way, where `parallel` alone holds either way
and leaves which to the seed. Between two lines in a plane it is the directed angle at no turn or a
half; between directions in space, the turn carrying the first onto the second, whose size is the
angle between them, so the other way round is no root. `coincident` between a line and an axis, or
two axes, takes the same word. None states a number or draws a callout. And **the rule**: where the
language holds an axis to a direction without a statement saying so, it runs the way that
direction does — a plane built on a drawn line (`plane(u: across, v: up)`) from the line's `p1`
toward its `p2` (§6.7), and a frame's joint (`turns`, `screws`, `slides`, `spins`, §6.14) along
the line, the axis or the view's normal it is held to. Through 0.172 the seeds put them so and the
solve kept whatever sense a start had, so a drawing that solved from its seeds is unchanged; one
whose plane or joint the solve had turned round now comes back. `--lint`'s W207 reads a sense as a
stated root. The engine's detailing drops the eight bounds that pinned those senses by ordinates
with nothing to do with the design (`Valves`, `Pulley`, `StarterRing`), and the V-twin's bank mates
its cylinder's z along the rod the way the rod runs (`cyl.std.z parallel(sense: same) rod`) and its
x in the plane of swing, where 0.172 left which way the z ran to the seed. Which way round its y
stands is still its seed's, one of the two: a sense on a single turn needs a directed angle about
an axis, which space does not have yet. The hypoid layout's rolls, indexes and normal sections had
been solved running against their lines; every point stands where it did, coordinates drawn in
those sections change sign, and the tip relief's section `N` is now built on `to_inner`, the trace
normal run away from `M`, the way its toppings were cut in it. (Issue #535, from #523.)

**[0.172] Solids read in three dimensions; every output's error.** A solid a requirement names,
made of a material and read in no plane (§9.11), is read as the solid it is, in quadratic
tetrahedra: a prism as its face's mesh stacked through its depth, any other solid by refining its
exact boundary. Its supports hold along the world's axes, its loads fall on the faces, points and
volume they name, and it answers all six outputs — `buckling` among them, the least factor on the
loads, and `safety` from von Mises at the nodes — each judged as a frame's is; a load that presses
nothing buckles nothing, a sharp re-entrant edge leaves `safety` unanswered, a support along a
direction off the world's axes and a line naming a part of a body (not the body) have no answer
yet, and each says why. A driving deflection of a point of a prism read so is a row of the drawing,
its face's nodes moved with the drawing and its own stacked over them, refused where a region's
is (**E040**). Every output of a frame, a region or a solid now has its error estimated beside it,
the change from the same reading twice as coarse, said beside the value (`± 0.026mm`). Before,
a requirement on a solid read in no plane had no answer and said nothing; a document that wrote
one now has it answered. No syntax is added. (Issue #510, S3.)

**[0.171] An instance is a frame.** From outside, an instance's datums are `b.std.x`, `b.std.y`,
`b.std.z`, `b.std.front`, …, `b.std.origin` (§5, §8), the spellings its body reads them by, where
0.170 refused the path (no such member). Once the body declaring the instance, or one around it,
writes such a path, the instance stands in a frame of its own: declared beside the call in the
`in`s around it, so it starts where the frame around the call stands and rides it; square, so it
has six freedoms and its body cannot be sheared; and placed by relations on those datums, a mate,
or reported free under the instance's name (`cyl.attitude`, `cyl.origin`). An instance whose `std`
nothing outside reads stands as before, so nothing that elaborated changes. Reading the datums of an
instance whose body reads none is **E111**: it is placed by its arguments. No syntax is added. The
V-twin's bank mates its cylinder by `cyl.std.origin`, `cyl.std.y` and `cyl.std.x`, the frame it
named and its `perpendicular` row gone, its positions unchanged. (Issue #548, from #523.)

**[0.170] Solids read in their plane.** A scenario's line `plane stress B` or `plane strain B`
(§9.11) reads the solid `B` — a prism, its face swept square to its plane with no draft — over
that face, its depth the thickness: plane stress for a thin plate, plane strain for a long prism.
Its supports, loads and requirements fall on the region where they name it (a wall of the prism
is a side of the face, the solid or a cap the whole), and it answers `deflection`, `compliance`,
`mass`, `mode` and `safety` (von Mises at the nodes), each judged as a frame's is; `buckling`, a
load across the plane and a `safety` at a sharp re-entrant edge have no answer and say why. A
driving deflection of a point of such a region is a row of the drawing, its mesh made once where
the drawing stands and moved with it, the region's points and radii its columns. Refused: a target
that is no solid or no such prism (**E040**), a solid read twice in one scenario (**E001**), a
driving row over a region bounded by a spline or a curve, in a plane the solve turns, or left free
(**E040**). `plane` stood at a scenario line's head as a syntax error before; the corpus's
Kirsch, LE1 and FV32 now state the reading they were read in. (Issue #510, S2.)

**[0.169] A frame has the standard datums.** Inside a definition's body whose instance stands in
a frame `f`, `std.*` names `f`'s own datums (§5, §8, §14.4) where 0.167 refused them (**E101**):
`std.x`, `std.y` and `std.z` are `f.u`, `f.v` and `f.normal`, `std.back` is `f.u` reversed,
`std.top`, `std.front`, `std.side` and `std.up` are `plane(u: f.u, v: f.v)`, `(f.u, f.normal)`,
`(f.v, f.normal)` and `(f.normal, back)`, and `std.origin` is a point in that front at its `(0, 0)`,
at `f.origin`. They agree with the frame's coordinates — a point `in f` at `(x, y, z)` stands at
`std.origin + x·std.x + y·std.y + z·std.z` — so a frame at the world's pose has the world's
datums, and a body in a frame moved by a rigid motion is the root's moved by it. They are made once
a frame, when a body standing in it first reads one, stand where the frame does and add no freedom;
reading one names the frame's axes, so a bare frame is placed by relations on `f.u`, `f.v` and
`f.origin` (a mate) or reported free. What the body declares rides the frame as anything under
`in f` does. No syntax is added, and nothing that elaborated changes. The V-twin's cylinder stands
in a frame its bank mates to the rod, reading its own `std.up`, its positions unchanged.
(Issue #542, from #523.)

**[0.168] A frame's deflection drives.** `deflection(p, along: d) == v` in a scenario (§9.11),
`p` a joint of a frame, is a row of the drawing, solved for: the frame's deflection under the
scenario's supports and loads, its rate the adjoint's. A beam's section may now be read over the
drawing's declared unknowns (`param h: Length hint(40mm)`, `Iz: b * h^3 / 12`, any function of
them), which the row sizes; or it places a joint, a length an unknown. An unknown a section reads
is a seeded length or plain number (**E040**), and one no row binds is **E040**; a driving
deflection its frame cannot be read under (left free) or along a direction the solve moves is
**E040** where it is written. Other driving requirements compile nothing yet. Before this, a
section reading an unknown was **E040**; no document wrote one. (Issue #510, S1.)

**[0.167] A definition's standard datums are those of the frame it stands in.** Inside a
definition's body (`component` or `part`), `std.front`, `std.top`, `std.side`, `std.up`, `std.x`,
`std.y`, `std.z`, `std.back` and `std.origin` name the datums of the frame the instance stands in
(§5, §8): the innermost frame of the `in` blocks around its call or of an `in f` trailer on it,
else its parent instance's — at the root, the world. A plane is no frame (`Tooth(…) in top`
changes nothing about what `std` names inside it). The datums of a frame other than the world are
not drawn yet, so a body reading one while its instance stands in such a frame is **E101**, saying
so. The body's file must say `use std`, a module's by its own, and the datums are made whenever
any file read says it. A relation word still reads only its operands. Through 0.166 a body could
not read `std` at all (**E101**, `no such entity: std.front`), so nothing that elaborated changes;
the corpus drops the views it handed its definitions where every call handed the world's — the
engine's block and head lose all six of theirs. (Issue #524, from #523.)

**[0.166] Frames.** `arm := beam(span, post, A: b * h, Iy: …, Iz: …, J: …) of steel`
(§9.11) makes lines of the drawing members of a frame: Euler–Bernoulli beams rigid at their ends,
of the section stated in each member's own axes (z the normal of the plane its line is drawn in,
so `Iz` bends it in that plane) and the material `of` names. `A`, `Iy`, `Iz` and `J` are
required, `Sy` and `Sz` optional (a factor of safety reads them); each a positive power of
length the drawing states (**E103**, **E040** reading an unknown, **E001** twice). A target that
is no line, or a line standing in space, is **E040**. A beam adds nothing to the drawing, and a
scenario names it as a beam (a support or a pressure on one is **E040**). The drawing is the
mesh: members join where their ends meet or an end lies on another, and a point the scenario
names cuts a member there. **A scenario's requirements on a frame are answered and judged**,
never solved for — each output's value in the document's units, a claim kept or refuted — and
where there is none it says why: the supports leave the frame free, or its material states too
little. `beam` is a word only as a definition's call; no document used it as one. (Issue #510,
S0.)

**[0.165] What a solid is made of.** `steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3,
yield: 250MPa)` (§6.9) declares a material, a group whose members are the properties of an
isotropic linear-elastic solid: `E` and `yield` pressures, `nu` a plain number in (−1, 0.5), `rho`
a density, each optional. `arm := solid(sec, depth: 4mm) of steel` says the solid is made of it.
A property of the wrong dimension, out of its range, reading an unknown, given twice or not one a
material has, and a material stating none, are **E103** (twice **E001**) where they are written,
and a **bare number for a dimensioned property is refused** — the document's unit of pressure is
nothing anyone writes. An `of` naming something that is no material is **E103**. A material is
held in SI whatever the document's unit, and its members read as a group's (`steel.E / 1GPa`).
Nothing reads a material yet: it is the first step of design intent as structural performance.
`of` becomes a reserved trailer, as `in` is, and `material` a word only as a definition's call; no
document used either. (Issue #510, P3.)

**[0.164] Load scenarios.** `scenario NAME { … }` (§9.11) states a load case at the top of a
document or in its `preview`: supports (`fixed X`, `pinned X`, `along: d` for a roller), loads
(`load X (fx, fy, fz)`, `load X f along: d`, `pressure F p`, `accelerate B (ax, ay, az)`) and
requirements, an output (`deflection`, `safety`, `mode`, `buckling`, `compliance`, `mass`)
compared with a number the drawing states — a claim (`claim …`), a driving row (`== v`) or a
bound (`<=`, `>=`). Targets are read by the selectors every operand is: points, edges, faces,
solids and face paths (`arm.base`); every number is held to its dimension (**E103**). `scenario B:
A { … }` begins with `A`'s supports and loads; a load combination is written out. A scenario adds
no geometry and no row, so the drawing solves as it does without one; one scenario's requirements
may drive dimensions (**E106** at a second's). Nothing is analysed yet. `scenario` is reserved;
the line words are contextual. No document changes. (Issue #510, P4.)

**[0.163] A perpendicular that says which way.** `l1 perpendicular(sense: ccw) l2` (§9.3, §9.4)
states that `l2` is a quarter turn counter-clockwise of `l1`, as `angle` counts, and `sense: cw`
the other quarter; `perpendicular` with no sense is square either way, as before. It is a
relation and states no number, so it draws no callout. In space it is **E040** at the key.
`std.Turned` states its turn this way, so its `v` is a quarter turn *anticlockwise* of its `u`
from any start: through 0.162 it was square and equal to `u`, which has the mirrored frame as a
second root, and a datum turned a quarter or more in one solve could land on it (`t` from `(14, 23)` to `(7,
24)` about `o = (10, 20)`, and further). A drawing whose `Turned` frames were right-handed is
unchanged. (Issue #497.)

**[0.162] Parts.** `part Name(…) { … }` (§8.2) is a component declared a function of what it is
given. It is held to two rules, judged on each instance's rows with its inputs held:
- its rows place everything it makes, or **E108** at the definition names what they leave free;
- no row is about its operands alone, or **E109** at the row.

A freedom a part leaves is a formal the call leaves unbound, an unknown of the parent. A parent's
statement over a part's outputs is the parent's row and never completes it. A part is solved flat
as a component is. `part` is a word only before a definition's shape, `part Name(…) {`, so the
documents that name a thing `part` are unchanged. No document changes. (Issue #461.)

**[0.161] A stated orientation is held.** `ccw(a, b, c)` and `cw(a, b, c)` written in a
document (§9.6) are checked on the solution and the solve is steered to them, as a bound is
([0.60]): a triangle whose seeds turn the other way has a point carried across the line through
the other two before the solve, everything seeded from it following; a solution that turns the
other way is steered to the root that turns the stated way; and where none is found the solve
fails (`a stated orientation does not hold`) and the diagnosis names the statement. Three points
the drawing puts on one line turn neither way and break it. A point 5 from each of `(0, 0)` and
`(6, 0)` under `ccw(a, b, x)` is `(3, 4)` from any seed; through 0.160 a seed below the line gave
`(3, −4)`, reported solved, and the statement was read only by a plan replaying its closed-form
construction. What the document states is kept apart from the root choices a plan records of its
seeds, and only it is held. Inside a traced body an orientation is read at the anchor, as before
(§6.5.1). A drawing whose solution kept its orientations is unchanged. (Issue #157.)

**[0.160] A definition reads the constants of its file.** A component's or a relation word's
body (§8) reads the numbers its file states at the top and those of the modules the file `use`s,
by the names the file reads them by (`engine.dims.L`, `L` under `use engine.dims (L)`), where it was
**E103** ("outside this component; pass it as an argument"). Only constants: a value that is or
reads an unknown (`param c: Length`) stays out of reach, **E103** saying so; so do a document's
`preview` values and its root instances' numbers, and every number of a file that uses the module.
A formal, or a number of the body, by the same name hides the constant. So a dimension table is
read where it is needed rather than threaded through every call as a `group`. No document changes.
(Issue #461.)

**[0.159] A body drawn in the plane its operand is drawn in.** `in pin.plane { … }` (§6.7) reads
the plane a point is drawn in (`o.plane`, [0.152]) as the frame of an `in` block, through any path
that reaches a point (`in pin.end.plane`, `in l.p1.plane`): a component draws where what it is
handed is drawn, with no plane formal, and the plane is read once that point is drawn, wherever
either is declared. A point standing in space is drawn in no plane, **E040** at the reference.
Through 0.158 any path in an `in` was **E040** ("`o` is a point, and `in` names a plane"). No
document changes. (Issue #461.)

**[0.158] An envelope in space generated under a drive, held.** A relation holds to an envelope
in space (§6.15) generated under a driven frame (§6.14, [0.143]) as to one generated at a constant
rate, the joint standing at the law's value of the roll: with `tube := envelope(skin over t, under:
follower, seen_from: cam)`, `P coincident tube` holds `P` on the tube the follower's ball sweeps as
the cam sees it, and the ball's radius solves through it; its normal, a plane or a line touching it
and its curvature at `P` read the same law. The law is a constant of the relation, read in Taylor
arithmetic, so the rows and their Jacobian are exact through it. A turn about a point of a view
(`std.Spin(cam, about: std.origin, on: std.front)`) is read in such a motion as the turn about the
line through the point square to the view, as a carried point reads it. Through 0.157 such a
relation was **E061** ("a relation held to what is generated under it reads no drive", and a spin
in a view "an envelope in space is generated under turns about lines"); a meshing on a drive still
is. No document changes. (Issue #398 G.)

**[0.157] One copy of a pattern, by its index.** An operand the document wrote in a `repeat`'s or
a `ring`'s body is a step of its body's faces' names with its copy's index, as a reference to the
copy is written (§6.21): the hole the second drill of `repeat 3 { … drill := solid(face(hole),
through: plate) … }` cuts is `plate.drill[1].hole`, so `plate.near chamfer(d: 1mm) plate.drill[1]`
chamfers that hole alone (`drill[i + 1]`, any whole number the scope reads), and `plate.drill`
names every copy's faces, as it did. An edge drawn in the copy is named as the copy names it:
the hole's side is `hole`, not `hole[1]`. A ring's copies' caps, one name through 0.156
(`pegs.peg.near`), are each the copy's (`pegs.peg[3].near`). Through 0.156 every copy's faces had
one step (`plate.drill.hole[1]`) and an index on it was **E101** ("no such entity"). A word's
solids are no copies a document wrote and keep their names (`plate.taken.flat`). Reported face
names of copies change; no document's text does.

**[0.156] A point carried under a drive, held.** A point carried to a roll by a driven frame
(§6.14, [0.143]) is held where the joint stands at the law's value of the roll: `X coincident r0
at(under: follower, seen_from: cam) 30deg` is the follower's roller seen from the cam at 30° into
the turn, and `Z coincident(under: follower, seen_from: cam) r0` with `Z distance(23mm)
std.origin` solves for the instant the follower has risen 3 mm. The law is a constant of the
relation, compiled over the numbers it names as they are stated and read in Taylor arithmetic, so
the rows, their Jacobian and `rate(X over t)` are exact through it; a law naming a number the
drawing does not state is **E080**, now saying so. Through 0.155 the point and its rate were
**E080** ("a relation the solve holds reads no drive"). No document changes. (Issue #398 G.)

**[0.155] A profile in the plane generated under a drive.** A joint driven by its frame's value
(§6.14, [0.143]) carries a tool of the sheet into a planar envelope (§6.15.1) as a constant-rate
joint does, standing at the law's value of the roll: `fix(value == 180deg - abs(180deg - t))
follower` and `envelope(roller over t in (0deg, 180deg), under: follower, seen_from: cam, side:
near)` cut a heart cam's rising half from one law. The law is a constant of the curve, compiled
over the numbers it names as they are stated (one the solve moves is **E080**) and read in Taylor
arithmetic, so the profile is exact to the order it was at a constant rate and `p coincident f`,
`f tangent l` and `f curvature k` hold against it. Where the law turns a corner each profile reads
it on the side its own interval runs over. Through 0.154 the profile was **E080** ("a profile in
the sheet is generated under joints at a constant rate"). `generation/heart_cam.sv` is rewritten
over `param t` with one law in place of its two constant-rate slides, and no solved value moved.
(Issue #398 G.)

**[0.154] A frame's joint is said in words.** `std.sv` states a joint as relation words (§6.14),
the frame the subject and what it moves about or along the object, each of one number given bare
(§9.9, [0.152]): `f turns(r) l` about a line, `r` radians a radian of the roll; `f screws(a) l` a
screw about it, a radian a radian, `a` along it a turn; `f spins(r) o` about the point `o`, square
to the plane it is drawn in (`o.plane`; a point standing in space is **E040**); `f slides(a) l`
along a line, `a` a turn. Through 0.153 they were components called for their effect,
`std.Turn(f, about: l, ratio: r, advance: a)`, `std.Spin(f, about: o, on: P, ratio: r)` and
`std.Slide(f, along: l, advance: a)`, which are kept with the same meaning for one release. A ratio
the solve finds is given a declared unknown (`param k: Scalar` then `f turns(k) l`), where
`std.Turn` left it out. The library's 67 calls are rewritten (`counter spins(-1) centre`,
`rack slides(2 * pi * r1) pitch_line`, `climb screws(pitch) spindle`) and no solved value moved;
a `fix` a word's body states is held where the word is written, so an edit does not write it again
at the root. (Issue #464.)

**[0.153] A line square to a plane.** `perpendicular` relates a drawn line and a plane, written
either way round: `P perpendicular l` turns `P`'s normal along `l` in space, whatever view the line
is drawn in — two rows across the normal over the line's ends' places, as an axis square to a
plane is (`LinePerpendicularPlane`). Through 0.152 only an axis was (`t perpendicular P`), and a
line was **E040** ("`perpendicular` does not relate a plane to a line"). No document changes.

**[0.152] A word's one number bare, and the plane its operand is drawn in.** A relation word of
one parameter may be given it unlabelled, as a constraint word of the language takes its one
number (§9.9): `r above(7mm) q` is `r above(d: 7mm) q`, and passed on bare inside a body (`a
twice(d) b := a above(d * 2) b`) it is the inner word's one parameter; through 0.151 it was
**E004**. A word of two or more keeps its labels (`b offset(dx: 30, dy: 12) a`; given in order,
**E004**), and a bare value given a word of none is **E040**. A point drawn in a plane has that
plane as its member `p.plane` (§6.7), read wherever a plane is, its `normal` included — so a word
about a point drawn in a view reads the view from its operand and stays closed over what it is
given: `f spins(ratio) o := { o coincident f.axis; f.axis parallel o.plane.normal; fix(ratio ==
ratio, advance == 0mm) f }` is `std.Spin` with no `on:`. A point standing in space is drawn in no
plane: its `plane` is **E040**, where the word is written. No document changes. (Issue #463.)

**[0.151] A claim with witnesses of its own.** `claim { … }` declares geometry made only to
state a claim, its **witnesses**, and states relations of them (§9.7): `claim { x := point; x
coincident upper; x coincident lower; x coincident centres }` claims that the runs of a belt meet
on the line of centres. The drawing holds every witness while it solves, so the block restricts
nothing — the document solves, counts and diagnoses as it would without it — and after the solve
the witnesses are solved by the block's relations, the drawing held, and the block judged as
one claim: violated where no witness exists (the parallel runs of equal pulleys, where the drive
still solves), a theorem where one exists for every nearby solution of the drawing, consuming
where one exists only at this pose. A statement outside the block that names a witness is
**E040**; a block holds declarations, relations and `when` blocks, and a condition on the
drawing's numbers is a `when` around it. Through 0.150 the same point was drawing geometry, and
over-constrained or broke the document. No document changes. (Issue #460.)

**[0.150] A frame the drawing moves.** A frame with axes and no joint, placed by relations on
geometry the drawing moves as a declared parameter runs — `coupler := std.Turned(b, c) in
std.front` on a four-bar's coupler — is a motion over that parameter (§6.14): a reading over the
parameter (`sweep(tool over t, under: coupler.axes)`, `envelope(k over t, under: coupler.axes)`,
either's `seen_from:`) and a placement at an instant where the document declares one parameter
(`tool at(under: coupler.axes) 90deg`) carry what they read from where the frame now stands to
where the drawing followed along `t` puts it; through 0.149 such a frame stood still and `under:`
it was refused ("does not move"). The parameter is an angle; a relation the solve holds reads no
march (**E080**), and nothing is held to a profile generated under one. `trace(m over t)` of a
point in space is a curve in space (§6.5), drawn in the workspace (through 0.149 **E060**). No
document changes. (Issue #398, item F.)

**[0.149] Rounds that know of one another.** A defined word's use may be named (§9.9): `rim :=
plate.c0 round(r: 3mm) plate.far`, what its body makes standing under the name, so a round's
faces are `plate.rim.taken.round` (the name alone every face it made) and two named rounds' faces
stay apart, where written bare they share the body's `taken.round`. A round that names another's
faces by that name reads the body as that one leaves it and acts after it (§6.9, the stratum in
layers): `bevel := plate.rim chamfer(d: 4mm) plate.far` and `plate.bevel round(r: 1mm) plate`
round the two edges the chamfer made, in either order of the lines — what `part :=
solid(plate)` then `part.plate.bevel round(r: 1mm) part.plate` said by hand; rounds that name each
other are E041. A face a body's round made is among those `repeat a in X` runs over only where
`X` names that round, and a block over a solid's faces is run again while its solids give them
otherwise, so a round of a body whose operand is rounded reads that operand's rounds' faces
(through 0.148 it read the faces of the first pass, which had none, and made nothing). A face's
`F.smooth` is its surface carried on across every seam where a face of its body goes on from it
tangent (§6.21), and the standard library's `Run`, `Fill`, `Flat` and `FlatFill` stand their ball
and flat against it: a chamfer whose leg runs past the far face of a plate onto its rim's round
rests on the round, where through 0.148 its flat stood on the plane run on into the air and left
a ledge over a gap. Where no face goes on tangent within the section's reach of its edge nothing
changes; where one does the region is read point by point (the lowering table builds the round
or the flat of the face's own surface, and refuses one that reaches across such a seam). No
document changes but those that relied on either reading. (Issue #183, X0's findings 2 and 5.)

**[0.148] A family the same set in any order.** A set family may say, after its formals, that it
is the same set whichever order some of them are given in (§6.21): `component Run(a: face, b:
face, r: Length) symmetric(a, b) := { p | … }`, an item a formal or a tuple that changes places
whole (`symmetric((a, la), (b, lb))`). An instance given what one before it was given, in an order
the family allows, is that instance. The standard library's `Run`, `Fill`, `Corner`, `CornerFill`,
`Flat` and `FlatFill` say so, so `round(r) X` and `chamfer(d) X`, which reach every edge in both
orders of its faces and every corner in six, state each once: a body of nine faces rounded all over
is 240 regions where it was 1152, and the same body. The word is contextual, read only there. No
document changes; one defining such a family of its own may now say so. (Issue #415.)

**[0.147] Parts in frames of their own.** A drawing's `sketch` of a plane shows what is drawn in a
plane lying in it and facing the same way, where it stands (§13.2): a part drawn `in` a frame of
its own (`in f.axes { … }`) is drawn where the frame puts it; through 0.146 a sketch showed what
was drawn in its own plane only. An overall extent `dimensions in VIEW` reads of a solid reaches a
round outline's own edge. The V-twin is written so: each moving part — the crank disc, the
cylinders, the pistons — drawn in its own frame, the frames placed by the kinematics, and the
crank's angle a declared `param t` the drawing is followed along (`crank.theta`, the free
unknown a drag turned, is gone, and with it the table's `theta0`); its sheet shows it `at t =
180deg`, the drawing it showed before, to the number. The model language is unchanged. (Issue
#398, item K.)

**[0.146] The instant shown.** A drawing shows a model over a parameter at an instant of its
march (§13.1): `model m from "four_bar.sv" at t = 90deg` (or `t=90deg`), the value in the model's
units and of the parameter's dimension, stood on the branch the march carries; the same file at two
instants is two snapshots, and an instant the march did not reach, a parameter the model does not
declare or a value of another dimension is refused, saying why. The app's timeline shows the model
it edits at an instant the same way, as view state; no instant is written into model source, and no
seed is written back from one. The model language is unchanged. (Issue #398, item L.)

**[0.145] Faces swept over a declared parameter; frames along a path.** A face family runs over a
declared parameter (§6.9): `param s: Scalar over (a, b)` and `sweep(Station(…).f over s)`, the
station's formal that runs the one the call gives the parameter (`Tube(g, s: u)` over `u`) or else
the one named as it, of the parameter's kind (E103 otherwise); `sweep(Station(…).f over s in (a,
b))` is retired, refused naming the new spelling, and a component's body, which sees no parameter,
holds no face family. A face of the drawing itself is swept as a declared parameter of any kind
runs, `sweep(sec over s)`: a face family whose station is the drawing, drawn where the parameter
stands (its start) and solved again at every other station; a solid swept over a parameter that is
no angle is E103. What a jointed frame with a value draws in its `in` block stands where the value
puts it (§6.14; through 0.144, E080): each plane the block draws in is read as that plane drawn in
the frame (`P in f`), and a relation in the block reads it so, so the drawing at rest is carried
whole — the epic's helix, `in screw { in std.front { … } }` swept over `s`, is written as shown; a
declaration drawn in the valued frame and no plane of it is E080, and a frame declared in the block
still is. A frame's joint held along a path (§6.14), `g coincident f.axis` beside `fix(ratio == 0,
advance == 0mm) f` (`std.Along(f, g, up: …)`), or ratio 1 (`std.AlongFrenet(f, g)`), makes a frame
along the path: its pose where the path's parameter is `u` read off the path after the solve, the
rotation-minimising frame (ratio 0) or the path's own (ratio 1) carried from where the frame is
drawn, its home; a face drawn in it and swept over a declared parameter stands where the frame
does at every station. Any other ratio, an advance, a frame drawn off its path, and a relation the
solve holds reading such a frame are refused (E080). The case library's face families are written
over declared parameters, `lofts/thread.sv`'s thread as the epic's helix, and `twist_drill/`'s
roll over a declared one; no solved value moved. (Issue #398, items B and C.)

**[0.144] Relations held to a followed trace.** `trace(m over t)` (§6.5) is a curve a relation may
hold to — a point on it at an instant, a line tangent to it, a circle osculating it — and a number
of the drawing that does not run with `t` (a declared unknown, an instance's unbound number) may
solve through it; through 0.143 a relation naming it was E061. What moves with `t` must place
every number it moves: where it leaves one free, or holds what such a curve cannot read yet, the
relation is E061, saying why. The case library's mechanisms solved through a traced path
(`stride.sv`, `osculating_stride.sv`, `dwell.sv`, `peaucellier.sv`) and `jansen.sv` are written
over `param t`, to the same numbers. (Issue #398, item A.)

**[0.143] General drives.** A joint's value that reads a declared parameter drives its frame by it
(§6.14): the value is a law, any expression of the parameter (through 0.142 a value over one was
read only by what is drawn in the frame, at the instant the drawing is held at), and every reading
of the frame's motion over the roll — a sweep, a placement, a roll through a body, an envelope in
space — reads the roll as that parameter, the joint at the law's value of it. A value reads one
parameter (E103 otherwise); one over a parameter that is no `Angle` is followed but not read over
the roll (E080); a relation the solve holds reading a drive, and a profile in the plane generated
under one, are E080. A face family's frame is recognised as a constant twist where its value is
affine in the running number as written, no longer where three samples of it are. A value of `t`
alone is the frame undriven, and no existing document changes meaning. (Issue #391, stage 5.)

**[0.142] Relations over a parameter.** A dimension of the document's own relations may read a
declared `param t: Angle over (a, b)` (§6.3; through 0.141, E103), and the relation holds for every
value of it, as every other relation of the drawing does: the drawing is a function of `t`, drawn
at the interval's start. It is followed along `t` by continuation, one branch carried from the
start, to the interval's end or to a singular instant, where the march stops saying whether the
motion turns back there or two branches cross. A drawing not held at the start is not followed:
the freedom left is a free function of `t`. The diagnosis counts the freedom each parameter drives
(`1 DOF over t` for a four-bar's crank) and names what is left beside it a free function of it. A
value reading a parameter is E103 (a value is worked out once). `trace(m over t)`, new, is a point
of the drawing itself as `t` runs (§6.5): a curve of its view, over the parameter's interval or a
stretch of it, ending where the march stops, drawn and held to by nothing (a relation naming it is
E061). A joint's value may read a parameter (§6.14), so what is drawn in the frame is a trajectory.
No existing document changes meaning. (Issue #391, stage 4.)

**[0.141] A joint's value.** A jointed frame has a value, the instant of the roll it stands at
(§6.14): `fix(value == τ) f`, beside its ratio and advance, turns its joint `ratio · τ` and raises
it `advance · τ / 360°` from where it is drawn — linear in `τ`, the ratio and the advance its
slopes — and a frame stating none stands at rest. `τ` is an Angle worked out as a dimension is, so
it may read a face family's running number or name an unknown, never a declared parameter (E103).
`n := x in f`, new, is `x` drawn in `f`, where its value puts it: the reading `x at(under: f) τ`
whose instant is the frame's, making a frame, a solid or a point as `x at τ` does. A frame with a
value rides on none, and what its `in` block would draw is E080, naming `n := base in f`. The
standard library's `Helix`, `OnHelix` and `Twisted` are frames whose value is written over `s`,
their sections drawn in them (`n := base in screw`); their readings at an instant are retired, and
every station is where it was, to the solve's tolerance, as are the two springs' one screw.
(Issue #391, stage 3.)

**[0.140] At an instant and over an interval.** Every reading of a frame's motion is one of two
operations (§6.14). `x at τ` is `x` where the roll `τ` puts it, one verb whatever `x` is: `n :=
base at τ` a frame carried (0.138's `n := base carried(at: τ)`), `s := tool at θ` a solid placed
(`solid(tool, at: θ)`), `X := x at τ` a point held there, new, and `X coincident x at τ` a point
drawn elsewhere held so (`X coincident(at: τ) x`); the frames stand on the `at`, `x at(under: m,
seen_from: g) τ`. `over t in (a, b)` after the operand that runs is the interval of the roll a
reading runs over: `sweep(tool over t in (a, b), under: m)` a solid a motion sweeps (`solid(tool,
under: m, from: a, to: b)`), `sweep(tool, through: body)` one rolled through a body,
`envelope(tool over t in (a, b), …)` and `meshing(f1, f2 over t in (a, b), …)` (their `from:` and
`to:`); `over t` alone reads a declared `param t: Angle over (a, b)`'s interval, the first reading
of one. A face family is `sweep(Station(g).f over s in (a, b))` (§6.9, `solid(…)` through 0.139)
and a traced curve `trace(leg.toe over theta in (a, b))` (§6.5, written bare through 0.139). Every
retired spelling is refused naming its replacement; the corpus is rewritten and no solved value
moved. (Issue #391, stage 2.)

**[0.139] One parameter axis.** `param t: Angle over (a, b)` declares a number that runs over an
interval (§6.3): it states its type (`Length`, `Angle` or `Scalar`), has no value and no seed, and
its ends increase (E103 otherwise). Nothing reads one yet — a dimension reading it is E103. A face
family's running number (§6.9), a traced body's formals (§6.5) and the interval of the roll a
reading states (§6.14, §6.15) are represented as that one notion, with no change in what any
document means and no solved value moved. (Issue #391, stage 1.)

**[0.138] One notion of a moving frame: station words carried by a frame's motion.** A frame that
moves as a number runs is a frame's motion read at a roll (§6.14). `X coincident(at: τ) x` carries a
point to a roll the statement states, by what `x` rides on or the frame `under: m` names — an Angle,
so it may be written over a face family's running number and is read again at every station, or name
an unknown the solve finds; drawn in a plane, the point is held there by two equations; `seen_from:
g` reads it as `g` sees it. It is the reading `t == τ` is, the roll stated rather than the
relation's own unknown, and saying both is an error. `n := base carried(at: τ)` carries a plane
whole, its origin, axes and normal, by what `base` rides on or `under: m`. A frame may turn about
another frame's axis, `std.Turn(f, about: P.normal)`, as about a line. The standard library's
`Helix`, `OnHelix` and `Twisted` are written over frames so (`std.Turn` about `base`'s axes, with
`advance:` a screw; `std.Spin` a turn in a view), and contain no `cos` or `sin` of the running
number and no geometry drawn to hold an axis; their stations are what they were, but the frames of
`lofts/spring.sv`, `lofts/ribbon.sv` and `docs/lofts/l0/spring.sv`'s thread, which through 0.137
could stand turned against their own lines where the solve started them, now run with them. A face
family every relation of whose station reading its running number is a point one frame's motion
carries, at a roll affine in it, is that motion's sweep (§6.9): `lofts/spring.sv`'s wire and
`swept_spring.sv`'s ball are one tube on one screw, and both export exactly. (No measurement in a
motion's numbers, the issue's first stage, is 0.135's E107.) (Issue #366.)

**[0.137] Frames: joints in the solve.** A frame's ratio or advance no `fix` states — `std.Turn`
or `std.Spin` given no `ratio:`, a number pinned to an unknown — is an unknown of the solve, a
column of every relation reading the motion, and a joint nothing holds is freedom the diagnosis
reports. `std.Rolls(at, a, b, along: d)` holds two frames rolling on one another at a point
without slipping along a direction, so a gear pair's ratio follows its pitch radii, or a stated
ratio places the pitch point; `lantern_generation.sv` times its roll so. A profile generated in
the plane is generated over stated numbers. Through 0.136 a joint stating no ratio was E080. (Issue
#383, stage 5.)

**[0.136] Frames: riding.** `in` nests in `in` (§6.14): a declaration in nested blocks rides on
every frame of its path and is drawn in the innermost with axes (an outer one with axes is W115),
and a frame declared in a block rides on the block's frame, its motion its joint after theirs. A
reading at a roll that leaves `under:` out reads what its tool rides on — `X coincident(t == τ)
x`, `envelope(tool, seen_from: G, …)`, `meshing(f1, f2, …)`, `solid(tool, at: θ)`, and over a
riding solid `solid(tool, from: a, to: b)` and `through:` — and what it makes rides on its
observer. `under:` on a tool that rides is refused, as is a tool whose parts ride on different
frames. Through 0.135 an `in` block inside another was refused, and a plane given twice (a block
and a clause, or two blocks) was an error, now a nesting. (Issue #383, stage 4.)

**[0.135] Frames: a motion is a frame's joint.** `motion(…)` is retired (§6.14). A frame's joint
is three members minted where a reference names them — `f.axis`, `f.ratio`, `f.advance` — held
by relations, and the standard library states them: `std.Turn(f, about: l, ratio: r)` (with
`advance: a` a screw), `std.Spin(f, about: o, on: P, ratio: r)` (a turn in a view) and
`std.Slide(f, along: l, advance: a)`. A frame with no joint is the world. A reading names the
frame it is seen from beside `under:`, `seen_from: g` — on `solid`, `envelope`, `meshing`, a
carried `coincident`, `claim over m seen_from g in (…)`, `l reciprocal(seen_from: g) m`,
`std.Screw(isa, m, seen_from: g)` — where 0.134 declared `motion(m, relative_to: g)`. `phase:` is
gone: roll 0 is as drawn, and a phase φ at ratio r is the roll offset φ/r. A ratio or advance is
stated from the document's numbers; a measurement there, allowed in a motion's numbers since
[0.27], is E107. A formal `m: frame` takes a frame, a `frame` formal left out is the instance's
own frame at rest, and a number formal may state a default, `advance: Length = 0mm`. `motion(…)`,
`m: motion`, `relative_to:` and `phase:` are refused naming what they became. (Issue #383, stage
3.)

**[0.134] Frames: the bare frame.** A plane is a frame whose `in` draws flat, and `f := frame`
declares a spatial one bare (§6.7): it owns nothing until the document names its axes `f.u`,
`f.v` or its origin `f.origin`, which are then seven numbers placed by relations, as a plane's
are. A point `in` a frame with axes has three numbers along them (`u`, up, out) — `hint((x, y,
z))`, `hint(at: f, (x, y, z))`, `fix((x, y, z))` — and one in a frame with none is a point in
space. `in (f := frame) { … }` declares the frame in the header. A spatial frame is no set:
`p coincident f`, `f distance(d) g`, `f parallel g` and `p inside f` over one are E040. `frame` is
a declaration only as a definition's whole value, so documents keep the name (`hub_motor`'s
`frame := {…}`, `hypoid_drive`'s `frame := Frame(…)`); 0.15's `frame f(origin: o, …)` is refused
naming `f := frame`, and a formal `f: frame` is the plane's kind. Through 0.133 `frame` was
refused at a statement's start and as a formal's type. (Issue #383, stage 2.)

**[0.133] Cauchy data on a drawn curve.** A body marched over two formals (§6.5, 0.121) may start
its moved point on a curve the drawing has: `initially { p coincident(t == u) k }`, `k` a `curve`
formal given a spline, a curve drawn in a held plane (a formula, a trace, an envelope) or a curve
traced in space, `t` pinned to an expression over the formals. The body's columns are the curve's,
so the march's sensitivities run through them. A cam's pitch curve is marched from its profile
(`rates/pitch.sv`), its undercut the fold; the Wankel bore is read off the apex's envelope
(`rates/bore.sv`). A body traced in space is written over curves now as well as points, lines and
motions, and a `curve` formal of one takes a spline or a curve traced in space. Through 0.132 the
Cauchy data were relations and expressions over the formals and points a motion carries (0.131),
and a curve given to a body traced in space was E103. (Issue #376.)

**[0.132] A dimension that reads the body's own points.** In a body traced in space a dimension
may read a coordinate of a point the body declares (`p.x`), not only the formals, the numbers it
was given and the geometry it is written over (§6.5): a number the body places, held to the
expression by an equation of its own, so a rate row's speed may read where the point is — a front
moving at `1 / n` with `n` read at its own point, the eikonal equation in a graded medium
(`rates/fisheye_fronts.sv`, Maxwell's fish-eye). Over two formals it stands in a rate row or a
relation placing a point the rates do not move, never in `initially` (E103). Through 0.131 such a
text was E103 ("`p.x` is not something this curve can read"). (Issue #378.)

**[0.131] A point a motion carries, in a body that states a rate.** `X coincident(under: m, t ==
τ) x` (§9.3) is a relation without a rate in a body that states one (§6.5), over one formal or
two: a row of the body, held everywhere, or in `initially { … }` a row of the home's alone — so
a marched surface's Cauchy data may be a drawn point turned about an axis by the sampled formal
(`rates/geodesic_circles.sv`'s starting circles, `p coincident(under: spin, t == u) s`) or the
point a planar motion carries (`rates/housing.sv`'s trochoid, the apex `wankel.sv`'s rotor motion
carries). Its rate is the row differentiated along the formal, and its sensitivities to the
motion's axes and to the point it carries are exact. Through 0.130 such a body was E103 ("a body
that states a rate reads no point a motion carries"), and each document wrote its starting curve
as its ordinates. Both documents march the fronts they did, to the march's tolerance. (Issue
#377.)

**[0.130] The rate of a contact; a motion's twist read by rates.** `rate(p over t)` runs over the
slot of the contact holding `p` (§6.5) — a curve's `t`, a traced curve's `u`, a meshing's phase,
the roll of `p coincident(under: m, t == …) q` — where `t` names no formal in scope: the derivative
of the point the contact holds in that slot, every other unknown of the drawing held (a meshing's
lag and places following its rows). It is held `parallel` or `perpendicular` to a line or an axis,
and measured `distance(d, along: l)` (`d` stated or free); a rate along a
`param`, a slot no contact holding the point owns, or one owned by two contacts is refused, naming
it. Every statement at a point a contact holds is the contact's frame there, read by one kernel
whatever the contact: `g tangent(at: m) l` of a spline, a curve, a traced curve or a meshing is that
rate held along the line — the path of contact is `rate(Q over t) parallel l` — and a surface's
normal (`S perpendicular(at: p) l`, a meshing's common normal too), a plane or a line touching it
(`S tangent(at: p) P`, `S tangent(at: p) l`), its section's circle (`S curvature(at: p) k`) and a
curve's centre of curvature (`k curvature(at: p) c`, 0.125) are the same frame's, solving to what
they did. A curve's rate in its view may now be held square to
a line and any contact's measured along one, where its tangent was held only along a line. A motion's
twist has no words of its own: `reciprocal` and `screw` (0.105) leave the core, and the standard
library says them with rates of carried points — `L reciprocal m` (import it, `use std
(reciprocal)`) and `std.Screw(isa, m)`, whose `pitch` is the axis's advance a radian of the roll
(Ball's pitch times how fast the motion turns about it), a component's unknown read as any is. A
claimed word makes what it declares all the same: the `coincident` placing it is stated, the rest
judged. `screw(pitch == …)` is `std.Screw(isa, m, pitch: …)`; a twist is read of any motion, a
relative of a relative too. Through 0.129 the twist was read by two relation words of its own and
a rate ran only along a running formal. Every example solves to the values it did, to
rounding: bit for bit but `phillips.sv`'s screw axis (its last bit), `meshing_problem.sv`
(8e-9 mm, a solve that stops at its iteration limit, through `reciprocal`) and zeros at 4e-22.
(Issue #365.)

**[0.129] An arc walked from its end.** A chain may enter an arc at its end and walk it to its
start, `-> tangent (k3 := arc(center: c2, start: f, end: e)) ->` entered at `e`, or the arc named
there: the same arc, drawn from its end and turning the other way, so a family runs it forward and
L0's S-bend is one chain with its right turn written as a counter-clockwise arc. `k3.start` is
still `f`. An arc two chains walk opposite ways is E080. Through 0.128 a chain entered every link
at its start, and an arc entered at its end was E080 ("does not share the preceding link's
endpoint"); an arc in a plane turned right only said `sense: cw`. (Issue #363, S4.)

**[0.128] An arc's sense.** An arc drawn in a plane may turn clockwise from its start, `arc(center:
c, sense: cw)`, so a chain in a plane turns right at it — L0's S-bend is one chain in `std.top`.
Through 0.127 an arc in a plane ran counter-clockwise from its start always, and a chain entering
each link at its start could only turn left at an arc. (Issue #363, S4.)

**[0.127] Arcs and circles in space.** An arc over a point standing in space is drawn in the plane
through its centre and its ends, the short way round; three points in a line are refused. A circle
over a centre in space takes `normal:`, the axis or line it stands square to, and is drawn in the
plane through its centre square to it. Each is the arc or circle it is in a plane — its radius,
its contacts, a chain's joints, a face swept from it — so a bent pipe needs no plane written, and
a chain drawn in space turns either way at an arc (L0's S-bend is one chain); in a plane's block a
chain still turns left at every arc.
Through 0.126 each was E060. (Issue #363, S6.)

**[0.126] Splines in space.** A spline over a point standing in space is a curve in space:
`Σ Rᵢ(u)·Pᵢ` over its control points where they stand, its parameter over its own domain. Its
contacts are a curve in space's (a point held at a place, `t == u`; the tangent; the centre of
curvature), it is a `path` a family runs along, and `spline(through: …)` over corners in space is
the cubic through them, natural or along the tangents its ends are given — so a loft's smooth rail
may leave its plane. It bounds no face. Through 0.125 a spline over a point in space was E060.
(Issue #363, S3.)

**[0.125] A curve's centre of curvature, and Frenet's frame.** At a point a contact holds on a
curve traced in space, `k curvature(at: p) c` puts the point `c` at the centre of its osculating
circle. The standard library's `Frenet(g, s:)` is the station whose `u` runs toward that centre
and whose `v` is the binormal, refused where the curve has no curvature. Through 0.124 a curve in
space read no curvature (`curvature` was a surface's), and Frenet's frame had no word: the side
the centre is on could not be said, `parallel` being sign-free. (Issue #363, S5.)

**[0.124] Chains across planes.** A line touching an arc or a circle at a point of it, the line
not drawn in the round's plane, is the tangency in space: its direction in the round's plane and
square to the radius there (`TangentCircleAt3`). So a chain's straight between a bend in one plane
and a bend in another touches both, and a bent pipe — the most common sweep — is one chain a
family runs, its frame carried across every joint. A station that states a rate, drawn on a link
past the first, is no longer solved by the drawing, which cannot know the frame carried to it.
Through 0.123 a chain was one plane's: the tangency at a joint across planes was E062. (Issue
#363, S4.)

**[0.123] `On` integrates its frame, and a rate runs over a chain.** `std.On(g, up:, s:)` holds
its plane square to the guide and turns it by `Minimal`'s rate, `up` read at the family's home
alone: over a guide in one plane with `up` its normal the solid is the one it was, and along a
twisted guide (a curve traced in space) the section stays square to it. A station that states a
rate runs over a named chain, its frame carried across each joint, and a station read off its
integration meets its relations, so a law in pieces is read as written. Through 0.122 `On` held
`v` along `up` at every station, which along a twisted guide leaned the section off square to it
with nothing said, and a rate over a chain was refused. (Issue #363, S2 and S4.)

**[0.122] A curve traced in space is a path.** A curve traced in space (§6.5) is given to a
`path` formal: `m coincident(t == s) g` pins its contact's place, the body's own formal, as a
spline's `t` is pinned — to a face family's running number in a station — and `hint(at: m,
along: g)` steps along it. So a station stands on a guide drawn in space, its frame stated by a
rate (`std.Minimal`'s), and a family is swept along it. A surface traced over two formals is no
path (**E103**). Through 0.121 a station could stand only on a guide in one plane or one written
into its own body (`std.Helix`, `std.OnHelix`): a traced curve given to a `path` was E103, `t ==`
on its contact E040, and a step along it E103. `std.On` still held its `v` along `up`, so over
a twisted guide its plane leaned off square to the tangent: there the plane was held square to
the tangent and turned by `Minimal`'s rate (0.123 made that `On`). (Issue #363, S1.)

**[0.121] Two formals marched by the method of lines.** A body traced over two formals may state a
rate along either (§6.5): the first is marched, the second sampled at the Gauss–Lobatto nodes of
32 pieces of its interval, a rate along it the derivative of the quintic through a piece's nodes,
and `initially { … }` the Cauchy data where the first starts, for every value of the second — a
first-order PDE, an ellipse's offset front (`rates/front.sv`). The body's points whose rate along
the first formal a rate row reads are integrated; the rest are placed at every node by the
relations that read them, exactly as many, and only such a relation or a rate row reads a rate
along the second formal, of an integrated point. A rate along an `Angle` formal over two is per
radian. The surface's regularity is checked at every node and step, and a fold — characteristics
crossing, an undercut's kind — is refused where it happens. A contact on the surface reads its
point, tangent plane and normal; its curvature is not yet read. A rate written to the right of
its word, `nl perpendicular rate(p over u)`, parses as the grammar has said since 0.119 (it was
read as a chain's link). Through 0.120 a body over two formals stating a rate was refused.
(Issue #339, D4.)

**[0.120] The B-rep read after the solve leaves the language.** `patch`, `seam`, `vertex`,
`edge(…, along:)` and `face(…, on:)` (§6.16–§6.20) are retired: they added no unknown, no solve row
read them and nothing exported from them, and the one check that needed them, the spiral bevel's,
already made each of its parts in Rust. They are Rust API now — `TrimmedPatch::of_envelope` and
`of_surface`, `EnvelopeSeam::new`, `BoundarySeam::new`, `SurfaceSeam::new`, `BoundaryVertex::new`,
`JunctionVertex::new`, `SpatialEdge::new` and `SpatialFaceBoundary::new` — over the surfaces and
envelopes a drawing names. `patch`, `seam` and `vertex` are no keywords, `edge` no constructor, and
a face takes no `on:`: every face is planar. `surface` (§6.13) and the spatial `envelope` stay,
filed with what the solve holds to, and `surface` says its two meanings, one per kind of solid
it is read from: a revolution's side, a held spatial envelope's source, and a prism's side, a
planar envelope's. The section numbers are kept, so §6.21 onward keep theirs. Through 0.119 each
was declared in the document and read after the solve by a `::named` reader. (Issue #364, settling
#76 item 6.)

**[0.119] Rates along a running formal, in a traced body.** A traced body may state a condition
on a rate along the formal it runs over (§6.5), as a face family's station may since 0.116 (§6.9):
`rate(x over s)`, a point's velocity, is an operand, and stands on either side of a word that reads
a direction — `parallel`, `perpendicular`, a directed `angle`, and alone before `distance(k, along:
l)`, its component along `l` — never as a place or a magnitude; any other word is a syntax error,
and two rates in one relation, or `angle` and `distance` in a face family, are refused. Such a body
is integrated from its home: a drawn instance as it stands on the sheet (its rate rows no rows
there, its coordinates columns of the curve), or, written in place, where `initially { … }` puts
it. Its rate rows and its other relations differentiated fix the rates, a rank checked at every
place reached; a body short of a rate row is refused naming the freedom it leaves, and a march is
refused where its rates lose rank. Through 0.118 every relation of a traced body held at each
place by itself, and a body one row short was a curve that did not exist. (Issue #339, D2.)

**[0.118] A face carried whole, and a mirror.** `sec := prof mapped(from -> a, to -> b) in n`
(§6.8) is the face `prof` carried into the plane `n` by a map: each corner carried as a point is,
each edge rebuilt between the images, the source's corner and edge names kept under the image's,
so its walls are named as the source's are. A line is carried to a line; under the similarity of
two pairs an arc to an arc and a circle to a circle, its radius scaled — and `k mapped(o -> a, x ->
b) disc` says the same of one circle — while under three pairs either is refused, naming it.
`mirror: true` reverses the turn, so the image is walked the other way round and winds as its
source does: a handed pair is one profile and its image. The standard library's `Affine` and
`Similar` are each that one statement, and `Twisted(n, twist:, reach:, s:)` is the one point a
section's frame turns to, where it was a plane of axes. Through 0.117 a section was drawn again
in each station's turned or scaled axes (`std.Twisted`, `scaled`, `scaled_radius`), and a handed
pair was drawn twice or signed by a number threaded through every station (`hub_motor`'s
`sg`). (Issue #357, M2 and M3.)

**[0.117] A point carried by a map.** `q mapped(from -> a, to -> b, third -> c) p` (§9.2) holds
`q` where the affine map taking the three source points to the three targets carries `p`: each
pair a point of the source, `->`, and where it goes, in the parentheses. Two pairs are the
similarity, keeping the turn or, with `mirror: true`, reversing it. Each side is read in its own
plane, so a point drawn in one view is carried into another, and the source points are columns of
the relation, so the map is exact wherever its frame stands. A source frame standing in a line is
refused where it is stated, naming its points. The standard library's `Affine` and `Similar` are
one `mapped` per corner. Through 0.116 the map was written out in coordinates — Cramer's rule over
`x` and `y`, the determinant twice in each quotient — each corner two `offset`s through a hidden
point over a hidden pair of unknowns per side of the target frame (`std.Framed`, `std.Spans`,
retired), and a collinear frame divided by zero. (Issue #357, M1.)

**[0.116] A station may state a rate.** A relation may read the rate of an axis's direction or of a
point along a formal of its body, `rate(x over s) perpendicular y` (or `parallel`), the formal
always named; `initially { … }` says what holds at the drawn station alone (§6.9). A face family
whose station states one integrates it from the drawn station, its home, along the running number,
instead of solving it again at each station. The standard library's `Minimal(n, up:, s:)` is the
rotation-minimising frame of a station. Through 0.115 a station was algebraic at every place:
nothing could be said of how it moves, only where it stands. `rate` and `initially` are reserved.
(Issue #339, D3.)

**[0.115] A flank regular within its blank.** `flank regular(by: tool) within blank` reads the
least **area factor** of a generated flank (§6.15.3) — how much the map from a tool point to the
point it generates scales the tool's area, nothing at a fold — over the part of the flank the tool
cuts in the blank, found by search: a bound (`>= 0` with no number, no undercut; `>= m` a margin),
a verdict that steers nothing, or an equation that solves the setting at which a stated margin
binds. Tool and blank are region solids read by their terms; the flank's source is a face of the
tool, its round ending the face. `SpecKind::Solid` and `SpecKind::Ratio` are the first solid
operand and the first number with no unit. Through 0.114 undercut was read only after the solve:
the sweep's admission refusing a fold (E3), a traced surface's regularity report, and
`hypoid.sv`'s `Balanced`, which balances two osculating radii and bounds nothing. (Issue #345, S3.)

**[0.114] Ease-off.** A meshing's first flank may be eased (§6.15.4): `meshing(…, ease: M,
along: l, profile: κₚ, lengthwise: κₗ)` relieves it along its normal by the parabola `½ κₗ s² +
½ κₚ r²` about `M`, `s` along `l` and `r` across it, each curvature a number per length or affine
in an unknown of the drawing. A conjugate pair so eased touches at a point, the gear lagging by the
turn that closes the relief, and lags stated of points held to the contact solve the curvatures.
Through 0.113 a mismatch was written only into how the pair is cut — a cutter grown or turned, a
modified roll (`spiral_bevel/contact.sv`) — and `std.Offset` moves a set by a constant. (Issue
#345, S2.)

**[0.113] A block walks a face, walks run in step, and two faces drawn apart are lofted.** `repeat e
in f` and `cycle e in f` run over a face's walk (§12.8): its edges in order, a face of corners by
the straight run from each corner to the next. `cycle (ea, eb) in (a, b)` runs several walks in
step, a link of each in every copy, walks of different lengths refused naming both. A face may be
written of a block's copies, `face(side)` for `side[0]`, `side[1]`, … (§6.8), the count the block's.
A number a face family's station gives a relation word or a component may be any expression of the
geometry the station was given, worked out at each station (§6.9). Over these the standard library
says CAD's loft of two sketches, `Ruled(a, b, s:)`, corner to corner by straight rails in written
order — a connector is where a walk starts, and faces of different corner counts are made alike by
naming a point on an edge — a loft to a point, `Apex(a, tip, s:)`, and a section held to its rails,
`Similar(prof, from, to, n, a, b)` (two rails, a similarity) and `Affine(…, third, …, c)` (three, an
affine map). Through 0.112 a block ran over a named chain or a solid's faces, a face listed every
edge it was made of, two faces drawn apart had no loft (since 0.100), and a station's numbers read
the geometry affinely. (Issue #243, L8.)

**[0.112] The common normal and the path of contact at a point.** At a point held to a meshing,
`contact perpendicular(at: q) l` holds a line or an axis along the two flanks' common normal there,
and `contact tangent(at: q) l` along the path of contact: the contact point's derivative along the
phase, in the fixed frame (§6.15.4). Each shares the phase, the lag and the places of the contact
holding `q`, as an envelope's relations at a point share its place ([0.90]), so either reads at any
phase, and a number solves from an angle stated of it. Through 0.111 the normal at a contact was
stated on the generated flank alone, in the pose the pair was drawn at (`pinion_flank
perpendicular(at: M) l`), and the path not at all. (Issue #345, S1.)

**[0.111] A loft through several sections is drawn on rails.** A spline may be written through
the corners of a named open chain of lines, `spline(through: rims, start: l, end: m)` (§6.1): the
cubic through them, a span a link, its ends along the tangents written, or else running straight —
short for its minted control points and ordinary contacts. A face family given several named open
chains runs them in step, link by link (§6.9), so a guide cut at each section and a chain of lines
through each corresponding corner is a ruled loft through several sections, piecewise in the running
number with an edge at each section; the spline through the same corners is the smooth one's rail,
its ends' tangents the loft's end conditions. The standard library's `Across(a, b, c, s:)` is a
station with no guide, the plane through three rails at `s`. Through 0.110 a family ran one chain,
and a smooth rail was drawn by hand, its control points and a corner on it. (Issue #243, L7.)

**[0.110] A screw is constraints.** The standard library's `Helix(base, pitch:, turns:, s:)` is
the frame of the plane `base` turned `360deg · turns · s` about its normal and risen `pitch ·
turns · s` along it (§6.9): `n` is `base` so carried, and a section drawn in it sweeps a twisted
prism; `axial` is the plane through the axis, and a section drawn in it sweeps a thread.
`OnHelix(base, r:, pitch:, turns:, s:)` is the plane square to the helix of radius `r`, for a
coil's wire. Each direction is an ordinate in `base`'s frame, so neither word is held by a seed,
and a negative pitch winds left-handed. Through 0.109 the screw was `Screwed(ax, base, …)`, a
plane through an axis given apart from `base`, turned by a reference line and its `u` and `v`
held by `parallel`, which a seed decided the sign of; `OnHelix` took the same axis. `Screwed` is
retired: `Helix(…).axial` is its plane. (Issue #243, L6.)

**[0.109] A flank stated by its contact.** A meshing's flank may be a surface traced in space
(§6.15.4): the contact element as its member sees it, a point of a component as the phase and a
place along the element run, carried back by the member's turn. Phillips' pair is written so in
`spiral_bevel/phillips_pure.sv` — each flank a line of its plane of action moving along the line of
action, seen from its member — with no rack anywhere, and meshes as the rack-cut pair does: a
point contact along the line of action with no transmission error. Through 0.108 a flank was an
envelope or a source standing still. (Issue #326, R6.)

**[0.108] A surface over two formals.** `S := C(…).p over (phi in (a, b), s in (c, d))` is a
point of a component as two of its formals run: a surface traced in space, held to by a point on it
and, at a point held there, a line in its tangent plane or along its normal, a plane touching it
and a circle osculating its section (§6.5). Its normal and its curvature are exact. `solventc`
says whether it is regular over its domain or where it folds. (Issue #326, R5.)

**[0.107] A curve traced in space.** A traced component whose relations do not read in one plane,
or which is given a motion, is solved in space: §6.5's curve, a point and a tangent held to it in
space. Through 0.106 such a body was refused, a traced component solved in one plane alone
([0.42]). A component may take a motion as a formal, and its body carry a point by it (§9.3).
(Issue #326, R3.)

**[0.106] A point as a moving frame sees it.** `X coincident(under: m, t == τ) x` holds `X` where
the motion `m` carries `x` at the roll `τ` (§9.3): three rows, the roll in degrees and the
relation's own unknown, pinned or left to the solve. Under a motion seen from a turn, at the
negated phase, it is a point of the fixed frame as the turning member sees it — a rolling circle's
point seen by the fixed one is the epicycloid, a follower's contact seen by its cam the cam's
profile. A turn about a point of a view reads as the turn about the line through it square to the
view. Through 0.105 a point was carried by a motion only as an envelope's tool, after the solve or
in one plane. (Issue #326, R4.)

**[0.105] A motion's twist: `reciprocal` and `screw`.** Two relation words read a motion as
the velocity field it is (§9.3). `L reciprocal mesh` says a force along the line `L` does no work
on the motion — its direction square to the velocity of its points — which for the mesh of two
members is the meshing law of a line of action: they move as fast along it. `isa screw mesh` puts
the axis `isa` on the motion's instantaneous screw axis, with the pitch the relation's own unknown
(`pitch == h` pins it, `solventc` reports it). Either reads a turn, a screw or a slide about a fixed
line, or one seen from another, whose twist is constant in the fixed frame; a relative of a
relative is refused. They are the first relations whose operand is a motion. Through 0.104 the
line of action of `spiral_bevel/phillips.sv` was stated point by point, its helix angle worked out
by hand; now its pressure angle is stated and `L reciprocal mesh` solves the rest. (Issue #326, R2.)

**[0.104] A plane is an envelope's source.** `envelope(std.HalfSpace(o, l, d: x), under: m, …)`
is held to by the solve (§6.15.3): the plane square to `l` at `x` along it from `o`, its place two
lengths in it and the roll, its normal `l`'s everywhere. Under a slide along its normal relative
to a turn its envelope is an involute helicoid, so Phillips' spatial involute gearing is two of
them — each member's flank the plane square to the line of action sliding along it at the
members' common speed, seen from the member — meshed point to point along that line with no
transmission error (`spiral_bevel/phillips.sv`). A plane may stand as a formed flank of a meshing
too (§6.15.4). Through 0.103 the solve read cones and cylinders only, and a plane's envelope was
E040. (Issue #326, R1.)

**[0.103] Twist and scale laws.** A twist or a scale of a face family's section is a dimension
reading the running number, and any expression in it is a law (§6.9). The standard library adds
words that take a total and run it linearly: `std.Twisted(n, twist:, s:)`, axes in the station's
plane turned `twist · s` about its origin; `p scaled(du:, dv:, scale:, s:) P`, a point of a
section scaled about the plane's origin; and `scaled_radius(r:, scale:, s:) k`. Any other law is
the same word given another fraction (`s: 3 * s^2 - 2 * s^3`, `s: sin(180 * s)`). Through 0.102
a turn was the section's own construction, a reference line and a turned one
(`docs/lofts/l0/twisted_duct.sv`), and a fraction that was not affine in `s` could not be given:
a component's formal given one became an unknown of the drawing (the station "not held"), and a
relation word's was E103.
A `when` whose condition reads the running number is E040, as one reading an unknown was; it
now says the number is the family's, that a `when` is made once for the whole run, and that
`min`, `max` and `abs` write a law in pieces. (Issue #243, L5.)

**[0.102] Any path, a chain too.** A face family's `path` formal may be given a named open chain
of lines and arcs (§6.9): the station runs over it link by link, link `k` while `s` is in `(k, k +
1)`, a contact pinned to `s` on the chain at the fraction `s − k` of that link's run and every
other reading of `s` the chain's whole number, so a law runs along the chain. Each link's stations
start where the last link's ended, and a wall keeps one name across the links. Through 0.101 a
chain was no value a call could pass. `std.On` stands on an arc too: a line touching an arc or a
circle at a point of it is drawn in the round's plane (§6.21), where through 0.101 the tangency,
its point read in space, was E062. A seed's `along:` steps along any path where through 0.101 it
stepped only along a line, so `std.On` and `std.OnSpline` start their tangent ahead along their
guide and their plane with its `v` along `up`, never on the mirrored branch. (Issue #243, L4.)

**[0.101] A step: one number per run.** `step(u: s) (ab := line)` says where a line's end
stands, one ordinate at a time — `du`, `dv` from its start, `u`, `v` from the frame's origin — and
keeps the ordinate it does not name, so a stepped outline is a chain of runs, each a station or a
radius as the part is dimensioned (§6.6). Absolute and relative are chosen per ordinate, not per
step: `step(u: s, dv: b)`. The frame is the view the line is drawn in, or `from: P`. A step is the
ordinates and levels it names, each number a dimension kept where it is written; a literal zero is
a level. The closing edge takes no step. A corner a step places, with no seed written, starts
where the walk puts it. Through 0.100 such an outline was a point per corner, each placed by two
ordinates and seeded by a `hint` that restated them, and then the lines threading them: the hub
motor's cover was 18 points, 18 lines and about 40 lines of source, now 18 links. `heading(θ)`
and `rev arc`, planned beside it, are not in this draft. (Issue #330, from #309.)

**[0.100] A loft is library words.** `solid(section, along: guide)` and `solid(start_section,
end_section, along: guide)` are retired: they no longer parse, and `along:` in a solid's brackets
says what to write instead (§6.9). A loft or a sweep along a path is a face family (0.97) whose
station stands on its guide through a word of the standard library: `std.OnLine`, `std.OnArc`,
`std.OnSpline`, `std.On` (any `path` whose tangent at a point is read in space: a line, a spline,
a traced curve), `std.Screwed` and `std.OnHelix`, each a plane `n` square to its path at the
running number, its `v` along `up`. The section is the document's own component drawn in that
plane, so what through 0.99 was the constructor's pairing rule (edges joined in written order, a
second section's corners mixed with the first's) is a dimension reading `s`. The reducer, the
elbow, the narrowing bend and the square-to-diamond duct of the case library say so, at the same
volumes (`rust/examples/solid_loft.sv`, `solid_elbow.sv`, `solid_bend.sv`, `solid_twist.sv`).
Pairing two faces drawn apart has no word until the language can walk a face (#243, finding 8).
(Issue #243, L3.)

**[0.99] An empty body.** `pegs := solid()` is a body with nothing in its brackets: its stock is
the first solid in `union` with it (§6.9), so a pattern of solids joins every copy alike,
`repeat 6 as i { peg[i] union pegs }`, where through 0.98 the first copy had to be written apart as
the stock (`pegs := solid(peg[0])` and a `repeat` over the other five). `solid()` was E080 ("a
solid is a face swept … or a body over other solids"); an empty body nothing is in `union` with
still is, at its declaration, naming the statement that would give it material. (Issue #313.)

**[0.98] A design table's figures carry their units.** Three base dimensions join length and angle
for values: **mass**, **time** and **current** (§3.3), and the units derived from them may suffix
a literal (§3.3.1): `745.7W`, `48V`, `255rpm`, `0.85T`, `11.9kPa`. `+`, `-` and a comparison
demand agreement and `*` and `/` derive, as for lengths, so `torque := power / (omega / 1rad)` is
a torque and `torque + power` is an error. No slot takes them: a figure reaches a constraint only
divided by its unit (`torque / 1Nm`). Their numbers are SI with lengths in the document's unit,
so a figure read back over its unit is the same in every document. Through 0.97 a design table's
electrical and mechanical figures were plain numbers with their units in comments, and nothing
checked them. (Issue #311.)

**[0.97] A face that runs: the face family.** `duct := solid(Station(guide, …).f over s in (a,
b))` is the solid a face of an instance sweeps as one of the instance's numbers runs — §6.5's
curve (`Involute(…).p over u in (…)`) one dimension up (§6.9). The instance is written in place
and never drawn; the running formal is left unbound by the call and is **held**, never an
unknown: the station stands at the middle of the interval, is solved there with the drawing, and
is solved again at every other station, each warm from its neighbour. Its body reads as a traced
body's: any expression in `s` (`twist * (3 * s^2 - 2 * s^3)`), and a number of the geometry it
was given (`rim.r`, `a.x`), never of its own. A station inside the interval must be held — solved,
no freedom, no equation lost — and keep the station's topology (no loop crossing itself, no edge
lost or turned over, no hole touching); only an end may lose an edge or the whole section, and is
read as the limit of the stations closing in (an apex). The swept volume may not cross itself.
Caps are `start` and `end`; walls are named by the section's edges under the instance
(`body.sec.ab`). Calling the instance with the running formal bound is **E103**, an interval run
backwards **E080**, and a drawn station (`solid(st.f over s in …)`) a syntax error until it is
written (L10). (Issue #243, L1.)

**[0.96] A free curve is an edge of a face.** `rope := curve(a, b)` runs from `a` to `b`, so it
stands in a face whole, between those two points, as a line or a clamped spline does (§6.8):
`face(rope, deck)`, `face(rope, -> close)` — a hanging rope and its chord swept into a solid.
Through 0.95 a free curve was read as every other curve, with no ends of its own, so naming it
alone was E080 asking for a stretch, and the stretch `rope from a to b`, asking `a` to be held
on the curve, could only be reached by pegging the rope at its own ends. A stretch from a free
curve's own end is now E080 naming the whole curve instead, and a stretch between two points
held on one (`rope from m to n`) is that curve cut, where it had been read as a second free curve
with no energy and so no shape.

**[0.95] A set's body holds of a point of its plane; a call gives every entity, or owns a
point.** A plane's membership stated by a set's body (§6.21) of a point drawn in that plane
already — or twinned there — holds by construction and states no row, so a body meeting a
sphere with a plane, `{ p | p coincident ball; p coincident std.front }`, takes a point of the
front onto the circle the front cuts. Through 0.94 the row was refused as asking nothing
(**E061**), which the same words said of the point directly still are (§6.7). And a call that
leaves out an entity formal is **E103** at the call (a missing point argument, say), as a set or
group formal left out already was (§5): before, it was said only where the body read the formal,
and nowhere for an instance of a set family nothing used, so `std.Sphere(r: 5)` was silently
nothing. The one exception is new: **a point formal drawn in a plane formal**,
`center: point in on`, may be left out, and the instance then owns a point of its own drawn
there (`k.center`), seeded by `center: hint((x, y))` and written back there by a solve — so a set
family's parameters are its formals whether the call gives them or not, and
`Circle(std.front, r: 25)` is a circle with a centre of its own.

**[0.94] Two flanks meshing are a locus.** `contact := meshing(pinion_flank, gear_flank, under:
mesh, from:, to:)` turns the first flank with the pinion — `mesh`'s observer, `mesh :=
motion(gear_turn, relative_to: pinion_turn)` — and the second with the gear, each an envelope in
space the solve holds to or a cone, a cylinder or a revolution's side standing still in its member
(a formed gear's flank), and is where they touch: at each phase of the pinion, the gear turned to
the ratio's roll plus a lag, the transmission error (§6.15.4). `p coincident contact` holds a
point to the path of contact, owning the phase `t`, the lag `lag` (degrees) and a place on each
flank, so a pin states either — `coincident(t == 0deg, lag == 0.01)` — and a number that makes a
flank solves from it. After the solve the contact is traced over the phase, and `solventc` reports
each meshing's contact, transmission error and path (`spiral_bevel/contact.sv`, #283). `meshing`
is an element keyword: `generation/spur_mesh.sv`'s motion called it is `mesh`.

**[0.93] A document naming no unit is in millimetres.** Without a `unit` line a document is
read exactly as under `unit mm` (§3.3.2): a bare number in a `Length` slot is a millimetre, a
suffixed literal converts to it (`a distance(2in) b` is 50.8), and a geometry read in a seed, an
integrand or a measurement is a `Length`. Through 0.92 such a document was in unnamed *drawing
units*: a suffix was **E103** ("this document names no unit") and a geometry read was a bare
number. So `pin.x - 10` is now refused as under `unit mm`, and `pin.x - 10mm` is the spelling;
the dimension tables written to be read through a `use` (`hardware`, the engine's and the
V-twin's) elaborate on their own. The line, where written, is still what a document saves and
prints back, so one without it gains none; glTF and CAD exports scale such a document as
millimetres, and a paste converts it as one.

**[0.92] One vocabulary for a view's directions.** A view is a plane (§6.7), so its own
directions are said as a plane's are: between two points drawn in one view, `along: u` is the
run and `along: v` the rise — the view's `u` and `v` — as against a plane they are that plane's
(§9.2). `right`, `left`, `up` and `down` stay, the same two with the sign said. Through 0.91 the
run and the rise were `along: x` and `along: y`, which named the view's `u` and `v` by the world's
letters and read as the world's where they were not: in `std.front`, `along: y` was world z while
`along: std.y` was world y. `x` and `y` are no longer direction words: a name in scope by either
is a reference like any other, and one naming nothing is **E040** at the key, saying what the word
became. (Issue #268.)

**[0.91] `when` is the one conditional.** A `when`'s condition compares two drawn things by
**identity** — `a != b`, they stand for different things (an entity or a face, through every
formal and binder), `a == b`, the same — and `c in B` asks whether `c` is one of the faces `B`
names, joined with numbers' comparisons by `and`, `or` and `not` (§12.9). So a block over a
solid's faces keeps the copies it wants by a `when` in its body: `repeat b in B { when b != a
{ … } }`. The filter after the face path, `repeat b in B if b != a { … }` (0.69), is retired and
is a syntax error naming the `when`. A number against something drawn is **E103**. A switch is
written `when flag == 1 { … }`, not `repeat flag { … }` over a count of zero or one, and a
conjunction `when a == 1 and b == 1`, not `repeat a * b`: what a `when` makes keeps its name
(`rod1.sm`, `crank.t1.pin`) where the `repeat` named a copy (`rod1.sm[0]`). The engine, the
V-twin and the twist drill are rewritten so.

**[0.90] An envelope in space is held to by the solve.** `flank := envelope(S, under: m, from:,
to:)` over a cone or a cylinder set (`std.Cone`, `std.ConeThrough` with its lean stated,
`std.Cylinder`) — a set is now an envelope's operand, read as what its body states at its point —
or over a revolution's side turned from a line, an arc or a circle, under a motion of turns about
lines, screws, slides and `relative_to:`, is no longer only read after the solve: `p coincident
flank` holds a point to it (owning the place `[u, v, t]`, four rows, net one), and at a point held
there `flank tangent(at: p) l` (a line or an axis in its tangent plane), `flank perpendicular(at:
p) l` (along its normal, the common normal of a mesh), `flank tangent(at: p) P` (a plane touching
it) and `flank curvature(at: p) k` (the osculating circle of its section by `k`'s plane, by
Meusnier from the shape operator, which the moving source's normal gives with no second solve)
(§6.15.3). The source's geometry, its number where that is an unknown (`half: hint(20deg)`), and
the motion's axes are columns, so a cutter's lean solves from a contact stated at the mean point
(`spiral_bevel/mean_point.sv`, #283). `at:` names a point after `perpendicular` and `curvature` as it
does after `tangent`. A hint over an unknown a call leaves unbound with a seed reads it at that
seed, no longer at zero (§6.4): `std.ConeThrough(ax, q, lean: hint(20deg))` places its apex where a
20° lean puts it.

**[0.90] `length` measures one thing; `distance` relates two.** A line's length is `length(d)
l`, the word an arc's, a spline's and a free curve's already were (§9.1), so a word over `g: path`
states `length(L) g` whatever kind `g` is given. `distance(d) l` on a line, the spelling through
0.89, is **E040**, naming `length(d) l`; the infix `a distance(d) b` is unchanged, and so is the
prefix in a chain: `length(d) (l1 := line) -> …`, `cycle N { length(d) line -> angle(a) }`.

**[0.89] A plane's normal is a member.** `P.normal` is the axis along `P.u × P.v` through
`P.origin`, read wherever an axis is: `l parallel P.normal`, `t perpendicular std.front.normal`,
`Q := plane(u: P.normal, v: P.u)`, `hint(dir: P.normal)` (§6.7). It adds no freedom and is never
declared; the plane holds it square to its axes, on the side `u × v` is, and through its origin.
Reading it before the plane's declaration is **E040**. Through 0.88 an axis along a plane's normal
was declared and held `perpendicular` to both of the plane's axes by hand.

**[0.88] A sweep may roll through what it cuts.** `removal := solid(tool, under: m, through:
body)` sweeps `tool` under the motion `m` over the whole roll about 0 during which it meets
`body`'s material — its stock and additions, never its cuts, as a through prism spans them — so a
generating sweep states no roll limit: within the window that clears the blank at both ends, the
cut does not depend on one (§6.9). The roll is found after the solve, conservatively (it may run a
little past where the tool first clears, never short of it), and is one interval for every reader.

**[0.87] Two sets touching at a point have one spelling.** `std.TangentCones(k1, k2, m)` is
retired: its whole body was `k1 tangent(at: m) k2` (§6.21), a second name for a relation the
language already says, and as a component it read as making something when it only states a
relation. Write the word; the hypoid's pitch cones are `gc tangent(at: M) pc`. A call to it is
**E103**, as any name the library does not have.

**[0.86] One spelling for a side grown.** `p inside(d) S` and `p outside(d) S` are retired: a
point at most `d` outside `S`'s surface is `p distance(<= d, side: outside) S`, and at most `d`
inside it `p distance(<= d, side: inside) S` — the bound on the signed distance each always was
(§6.21) — and the set `S` grown by `d`, where a set is passed or used, is `std.Offset(S, d: d)`.
`inside` and `outside` take nothing in their parentheses; a number there does not parse, and an
implementation SHOULD say the two spellings kept. Plain `inside` and `outside` stay the sides.

**[0.85] The body rule's intersection is `common`, and a half-space is `std.HalfSpace`.** `tip
common body` keeps what a body has in common with `tip` (§6.9), the word the Boolean is named by;
through 0.84 it was `bound`, which is also what a dimension that chooses a root is (§9.6), so a
region solid used to keep a body was a bound twice over. `X bound B` is a syntax error naming
`common`, and `bound` stays a word no name or relation word may be. `std.Level(o, along, d)`, the
half-space behind the plane `d` along a line from a point, is `std.HalfSpace(o, along, d)`: its
points are not level with `o`, which is what `a level(t) b` says (§9.2). Entries below keep the
spellings of their day.

**[0.84] A group's shape may be named.** `interface Gear { O: point, M: point, generator: line,
pitch: Length }`, written at the top of a file as a component is, names what a group must hold:
each member written as a formal is, `name: type`, separated by commas or line breaks, its type a
number type, an entity kind, `path`, `set`, `group` or another interface. A formal typed by one
(`gear: Gear`) is a `group` formal (§8.1) the call must give every member to, each of its type —
a number of the member's dimension, an entity of its kind, a set, a group of the nested
interface's shape — whatever else the group or instance given carries; a member missing or of
another type is **E103** at the argument, one private to the instance given **E101**. The formal
is a group of its own holding only what the interface declares: a member it does not is no name
in the body, **E101** where it is read, as is handing it on, and the formal handed on whole holds
no more, to a typed formal or a plain `group` one. So what a component relies on its argument for
is written where the component is, not found by reading its body. Structural, as everything in
the language is: an instance or a group is a `Gear` by having the members, never by saying so. A module exports its interfaces as it
does its components (`spiral.Gear`, or `use spiral (Gear)`). An interface defined twice in a
file, or over a component of the file, is **E071**; a member twice **E001**; a `Side` member
**E103** (a group holds no side); a type naming no interface **E101**; one holding itself
through its members **E003**. The spiral bevel's steps take `gear: Gear` and `trace: Trace`.

**[0.83] A relation word's parameter may be an entity.** A parameter read where an entity
stands in the word's body — an operand, an entity in a relation's parentheses, a declaration's
child — is given a reference where the word is written (`n square(up: std.z) g`) and is that
entity in the body, an alias as an operand is; given a direction word (`level(w: up)`), it is that
word, unless a name where the word is written is spelt so (a formal `up` given on is the formal).
One that names nothing is **E101** at the argument (§9.9). The standard library says with one such
word what a plane square to a line takes three statements to (`P square(up: d) l`), since a
plane's own axes are not held square to one another (§6.7).

**[0.82] A point at a fraction of a line's run or an arc's turn.** `coincident` between a point and
a line or an arc takes the contact's place `t`, as a spline's and a curve's contacts do (§9.2):
`m coincident(t == 0.25) g` is `m = p1 + t·(p2 − p1)`, and on an arc `t` is the fraction of its
turn from `start` to `end`, counter-clockwise, by angle. Pinned, it states the place; seeded
(`hint(t: 0.3)`), it is the contact's own unknown, starting where the point stands; with no `t`
written the statement is the incidence it always was and owns nothing. A line's fraction runs on
past either end, as a point `coincident` a line is on its whole extension (`t == 1.5` is half a
run past `p2`, an external division); an arc is only its turn, so a free fraction is held to
`[0, 1]` and one pinned outside it is **E040**; a circle has no start, so a fraction of one is
**E040**. Pinned to an unknown (`t == s`), one fraction is shared by contacts on any lines and arcs
— one place along every run, which is similar figures — and never with a curve's own parameter.
Across views, and for a point in space, it is the same relation between places in space; in a
traced body (§6.5) the pin may read the swept formal, `t == u * u`. A loft's station stands on its
path so (`docs/lofts`), handed no length and no sweep.

**[0.81] A direction seed may name geometry, and a twin is judged where its planes stand.** A
plane's axis slot is seeded along a direction read off the drawing, as a point is seeded at a
place (§6.4): `plane(u: hint(dir: up, turn: -90deg, about: g), v: hint(dir: up))` starts square
to the line `g`, its `v` along the axis `up`, whatever way `g` runs. A point drawn in two planes
(§6.7) is judged against where they stand once the statements that place them have placed them,
or else where the solve leaves them: a plane only seeded parallel to the other is no
contradiction yet.

**[0.80] A prism's sides drafted from its face's plane.** `solid(f, from: a, to: b, draft: θ)`
(and `depth: d, draft: θ`) tapers each side by `θ` from the plane `f` is drawn in, the parting
plane: the section at ordinate `h` is `f` moved `|h| tan θ` into its material — an outer loop
in, a hole out — so the sides lean away from the plane either side of it, as a forging's or a
casting's come out of the die (§6.9). A straight side stays a plane and a circle's a cone; every
face keeps the name it has undrafted, a side crossing the parting plane two pieces of that one
name. A draft of a right angle or more is **E080**, and one taking a side to nothing within the
prism's ordinates is refused where the solid is evaluated.

**[0.79] Any path, and the tangent at a point of it.** A component takes a formal of type `path`
— a line, an arc, a circle, a spline or a curve — given by position as an entity is, its words
settled by what the call gives it; anything else is **E103** at the argument (§4.1). `g
tangent(at: m) l`, `m` a point a relation already holds on `g`, says `l` runs along `g` there: one
equation. Of a spline or a curve it reads the place of the contact holding `m` on `g` — that
contact's own unknown, never a second — so beside `m coincident(t == s) g` it states the direction
where `g tangent(t == s) l` restated the point; with no such contact it is **E040**. Of a circle
or an arc the radius to `m` is square to `l`, of a line it is `parallel` (§9.2). A line and a
spline or a curve touch whichever is written first. One station word stands over any guide so.

**[0.78] Words choose every root; a document need seed no point.** A bound chooses the root of
the block of the equations it decides, not only of the whole drawing: where a block of the
solve's block-triangular order comes to no root, or to one a bound it decides refuses, the
solver looks for the one the words say — across the bound, the block's mirror across it, and
starts about what the blocks before it placed — and a document whose roots are all said so solves
with no seed at all (§9.6, §15). A skew distance between two lines in space (§9.2, the common
perpendicular) is a magnitude: both sides of the first line are roots, and its side is read off
the seed no more; a bound on a point of either line chooses it, or a pin of the side. The spiral
bevel is one file so, `spiral_bevel/hypoid.sv`, with no `hint` and no `project`.

**[0.77] A side's surface is a set a point is put on, and nothing is a distance.** `S.surface`
(the set with each bound made its equality, §6.21) stands wherever a set is used by a drawn point,
not only in a measurement: `kink coincident tooth.inner.surface` is on the surface of a side
grown across a cone, the offset cone. A distance from a set that a number comes to nothing
(`std.Offset(S, d: 0mm)`, an allowance of none) is the set's own side as a bound and `coincident`
as a point's equality; a zero written so is still **E040**. A bound on measurements may read one
unknown of the drawing in its number, as a region's other terms do (`std.Rounded(a, b, r: 0.3 *
mn)` with the module the solve constructs), and the faces its term makes are named by the set the
region's body used. `std.ConeThrough` holds its apex by the angle between its line and the
generator through its point, its spine from the apex to the point's foot on the line: as long as
the cone is, at any size. A seed's step from a point with no turn (`hint(at: c, along: l, by:
f)`) is the step in space, so a point in space steps along a line square to the plane its `at:`
point is drawn in (§6.4). The spiral bevel's crown tooth and gear space are regions so.

**[0.76] A family's own geometry, and the crown's sets.** What a set family's body makes and
states without reading its point — through what it declares — is the instance's, made once where
the instance is rather than at each use (§6.21): `std.ConeThrough(about, q, lean)`, the cone about
a line through a point, its radius growing `tan(lean)` along the line, owns its apex so. A
distance from a set that is one side of another (`{ q | q outside inner }`) is from that set's
surface, the sides turned round where it is the outside, so `std.Rounded` takes a region's side
of a set as it is written (§6.21). `std.Level(o, along, d)` is the plane `d` along a line from a
point, its inside behind it. A region's tip land is said on the land's two ends — where its
flanks meet its tip, the flanks drawn through them — by a bound between them, which chooses the
root as a drawn section's land does (§9.6).

**[0.75] A component may instantiate itself.** A call back into a component still being
expanded is a recursion, elaborated as any instance is (§8), each level named under the one that
made it (`d.s.s.m`); a `when` over the numbers it is given ends it (§12.9). Only what nothing
ends is refused, **E003**: a call given the numbers its own expansion was given, directly or
through other components, every choice of which comes out the same again, and one nesting past
the implementation's depth. A subdivision is written as itself — Penrose's tiling by Robinson
triangles is two components each calling the other.

**[0.74] A point said on another plane is drawn there.** `gear.M coincident q`, said of a point
its declaration draws in a plane, draws it in `q` too, as `point in p, q` draws it — the statement
that puts a point another component declares into a plane only this one knows. 0.54 to 0.73 held
it on `q` by a row, so a layout drew it in `q` again and tied the two by `project`, which still
reads each operand in its own plane. Said the other way round, `q coincident gear.M` puts the
plane through the point, the row it was (§6.7, §6.21).

**[0.73] A chamfer's flat is its sum of distances.** `std.Chamfered(a, b, la, lb)` is the points
whose distances from `a`'s and `b`'s surfaces, each over the other's leg, sum to one or more, and
nothing else: where both surfaces are flat in section that is the straight flat, and where one is
curved it bows with it — between a cone and a sphere about one axis a parabola's arc turned, never
the straight line between the legs' ends (§6.9). Its bound is written multiplied through by both
legs, so a leg of nothing cuts nothing; a bound on measurements weighing every measurement by
nothing holds everywhere or is **E040** (§6.21). The hypoid's end relief is two such bounds in each
member's blank, and `EndChamfer` is retired.

**[0.72] A block made or not by a condition.** `when COND { … }` makes its body once where
`COND` holds and not at all where it does not, decided at elaboration over the numbers in scope
(§12.9). It repeats nothing, so it has no index and no copy: what it declares is named as if
written beside it (`p_in`, `t.tip`). A condition compares numbers of one dimension — `<`, `<=`,
`>`, `>=`, `==`, `!=` — joined by `and`, `or` and `not` (§3.3); two dimensions are **E103**, and
a condition reading an unknown of the drawing is **E040**, since the block is made before there
is a solve. A switch is no longer a `repeat` over a computed 0 or 1: the hypoid's tip relief is
made `when design.tip_relief > 0mm`, `pinion_relief` no longer `pinion_relief[0]`.

**[0.71] A set formal, and a side is a bound.** A component takes a set as a `set` formal
(`component Rounded(a: set, b: set, r: Length)`), filled by a named set or a set family's
instance; a `group` formal no longer takes a named set, nor a `set` formal a group, each **E103**
at the argument (§4.1, §6.21). `std.Rounded`, `std.Chamfered`, `std.Offset`, `std.TangentCones`
and `std.CircleOnSphere` declare theirs so. A side of a set is a bound on the signed distance
from its surface, so the outside of a set of one side is that side turned round — outside `{ q |
q distance(<= 1mm, side: outside) S }` is beyond `S` grown by 1mm — and a set's surface is its bounds made
equalities, a grown side's the offset surface (§6.21).

**[0.70] A face path is read from its solid, and a member is no name.** A face path names a face
by the route through its solid's operands, segment by segment from the first: `pad.plate.near`
is the near cap `plate` gave `pad`, whatever `plate`'s own absolute name, and a placed copy's
faces stand under the placement's name (`pad.moved.near`); a path never names a face by a suffix
of it (`pad.near` is a cap of `pad`'s own sweep, not every operand's) (§6.21). The members
`S.ends`, `F.surface` and `A.body` are read so only past a set or a solid, and only where the
document declares nothing under that name: an instance's member called `ends`, `surface` or
`body` is itself (§5).

**[0.69] Rounds and chamfers are said in the language.** A region's body may read a solid's faces
(`p inside pad.plate.near`, `distance(p, block.near) <= 1mm`), bound a sum of measurements
(`distance(p, f1) + distance(p, f2) <= 10mm`), measure from a set (`distance(p, crease)`), bound
the material's angle at an edge (`angle(a, b, at: p) <= 180deg`) and stop where an edge ends (`p
inside crease.ends`) (§6.21). `repeat a in X` runs over a solid's faces, `if` keeping some copies
(§12.8), and a relation word's body may make solids (§9.9). A region whose terms share no axis is
read point by point (§6.9). On these the standard library says what a round and a chamfer are —
`A round(r: 2mm) B`, `round(r: 2mm) X`, `A chamfer(d: 1mm) B`, `chamfer(d: 1mm) X`, and in a
region's own body `std.Rounded(a, b, r: …)` and `std.Chamfered(a, b, la: …, lb: …)` — with no
feature of the kernel's own (§6.9).

**[0.68] A face is the face, and `.surface` the surface it lies on.** A face path (`b0.near`,
`body.b0.near`, `pad.boss`) means the face as the solid has it, bounded by its edges, wherever it
is read; `b0.near.surface` is the whole surface it lies on. What is drawn on a face is drawn on
its surface: sketching on a face is `v1.origin coincident b0.near.surface` and `v1 tangent(at:
v1.origin) b0.near.surface`, and a point or a plane the drawing draws on the face itself is
**E040**, pointing at `.surface`. A region's point reads either (§6.21): `p inside b0.near`,
`distance(p, b0.near)` from the face, `distance(p, b0.near.surface)` from its surface. One
meaning, two representations: the solve reads a prism's flat face's surface as rows over the
drawing's unknowns, and a region reads any face off the solid as it stands, after the solve —
so a sketch on a face and a round of it read the same face. This replaces 0.66, where the bare
path was the surface.

**[0.67] A face turns about an axis too.** `about:` takes an `axis` lying in the face's own plane
(`solid(f, about: std.z)` on `std.front`) as well as a line drawn there: a plane's own axes lie
in it, an axis nothing the solve moves is judged where it stands, and one the solve places is
judged where the solid is evaluated (§6.9). Right-handed about the axis's own direction.

**[0.66] A face of a solid is a set.** `b0.near`, `b0.far` and a straight side `b0.ab` (and
through a body, `body.b0.near`) name the surface the face lies on, written over the solid's own
extent and profile. So a point is put on one as on any set, and `v1 tangent(at: v1.origin)
b0.near` is a plane lying on it — sketching on a face (§6.9, §6.21). A tangency's point may be a
path (`at: v1.origin`).

**[0.65] A set's body is read in space wherever its point is drawn.** A set is points in space,
so what its body states is the relation in space even where every operand is drawn in one view
(§6.21): a cone about a line drawn in a view is both its generators there, its angle unsigned,
and a region over one is no longer refused. In one view a body's distance or incidence says what
it says in space; a side or a sense says nothing there and is **E040**. The hypoid's pitch cone is
about the member's axis, with no point held in space to make its angle unsigned.

**[0.64] A point's distance from a set, and offsets.** `p distance(d, side: outside) S` is `p` the
signed distance `d` from the surface of a set `S`, `std.Offset(S, d)` the set `d` outside it, and
`p inside(d) S` / `p outside(d) S` that side of `S` grown by `d` (§6.21; **[0.86]** written
`p distance(<= d, side: outside) S` / `side: inside`). A sphere's or a
cylinder's offset is its number moved; a region solid's cone offset is exact, a cone with its apex
rounded by a ball where it grows (§6.9); a drawn point stands at its foot on the set. A bound may
read an unknown the drawing's rows read (§9.6). The hypoid's blank is its pitch cone grown by
the addendum and the outside grown by the back depth, and the end chamfers put their corners on
the tip as a set.

**[0.63] A region's numbers may be the drawing's.** A region solid's bound may read an unknown of
the drawing — a sphere's radius left for a point stated on it to set, a cone's half its
generator's — and the solid reads it once the drawing is solved (§6.9). The hypoid's blank is
stated so, sized by the layout it stands in.

**[0.62] A region is a solid.** `blank := solid(R)`, `R` a set, is the solid of the points inside
it: a ball, a shell, a cone met with a ball, the hypoid's blank — `{ p | p inside tip; p inside
heel; p outside toe; p outside back }` — built exactly as one revolution of its meridian (§6.9).

**[0.61] Regions.** A set whose body bounds a number is a region, and `p inside S` / `p outside S`
put a point in or out of any set, its one number read as at most or at least what it says: inside a
sphere, a cylinder, a cone, a disc. Regions meet by conjunction, and `outside` says a difference
(§6.21, §9.6).

**[0.60] A bound chooses the root.** A dimension's number may be a bound, `distance(>= d)`,
`distance(<= d)` or `distance(in: (a, b))`, and `p inside P` / `p outside P` say which side of a
plane a point is on. A bound adds no row: it says which of the equations' solutions is meant,
checked on the solution, and a solve is steered to the one where it holds (§9.6).

**[0.59] A free curve touches a line where it chooses.** `rope touches rod` holds the rope to a
line somewhere along it, with nothing along the line holding it: the rope bends there in a corner,
and where the corner stands on the line is the rope's problem's, one more unknown with one more
condition — no force along the line (§9.10). The line's points are the rope's to read as its ends
are, so the line need not be held: drag it and the rope follows. A ring sliding on a rod; a rope of
an integrand of the point alone leaves the line at the angle it met it. Where it already crosses
the line, it presses nothing.

**[0.58] A point drawn in two planes.** `O := point in P, G` draws `O` in both planes, so on the
line where they meet: what a layout draws in two views and ties by `project` is said once, and
each plane's own geometry reads `O` there (§6.7).

**[0.57] A free curve's length is the drawing's first.** With no `length` stated, a free curve's
length is solved for wherever the rest of the drawing determines it — a point placed below the
span that the rope passes, a held deck it touches — and is where the energy is stationary in it
only when nothing else holds it (§9.10). So a span and a sag give the rope the length it needs.
A held line or circle touching a free curve whose length nothing states is what sets that length,
no longer refused; and a length that nothing holds and no stationarity settles is left a freedom
and said (**W114**).

**[0.56] A plane tangent to a set.** `P tangent(at: m) S` says `P` is the set's tangent plane at
`m`, for any set — what a hypoid's pitch plane is to each pitch cone, said without drawing the
cone's axis in a view square to the plane (§6.21). It knows no shape: where the drawing already
says what the set's body says along the plane, the redundancy is the system's rank's to find.

**[0.55] A free curve is the solution of its energy.** `rope := curve(a, b)` is a curve from `a`
to `b` whose shape its energy states (§6.1, §9.10): the solution of that energy's Euler–Lagrange
equation, exact, however sharply it bends — not a spline bent towards it, so it has no control
points to count, space or gauge. It owns one number, its length; with none stated, the length too
is where the energy is stationary. A held point the curve passes is a **peg**, and the curve
drapes over it in a corner. The verdict is the classical one: Legendre's condition, and Jacobi's
(no point conjugate to the start before the end). `spline(a, b)` is no longer a free curve, and an
energy over a spline whose control points are written is refused.

**[0.54] Membership is one rule.** A plane is a set of points, and `in` is membership of it:
`p coincident P`, said of a point standing in space, draws the point in `P` as `p := point in P`
does — two spellings of one statement, the same rows (§6.7). And a set whose body is a circle's,
`{ p | p coincident P; p distance(r) o }` with `o` drawn in `P`, is the circle: drawn, dimensioned
`R`, dragged and swept as `circle(center: o)` with `radius(r)` is (§6.21). The elaborator
recognises the cheap representation; the meaning stays the set's. Sets compose by conjunction —
intersection is two statements in one body — and §6.21 says what union and difference are.

**[0.53] Variational curves.** A curve may be stated by the principle that makes it rather than
by its formula: `rope minimizes integral(p.y over p)` says the curve has the shape that makes
its height, integrated along its length, least — with `length(150mm) rope` beside it, a hanging
rope, the catenary, though nothing says so (§9.10). An energy is a sum of integrals of the point
`p` running along the curve and its unit tangent `t`, weighted by arc length; `maximizes` turns it
over. Like every statement, it says what the curve is, not what to do. **[0.55]** `curve(a, b)` is
a **free curve**: its ends written, its shape the drawing's to find (§6.1). `length(L) s` holds a
spline's whole length, and a free curve's. The diagnosis says what each stationary curve is — a minimum, a maximum, a
saddle — and `std.hangs(L) k` is a hanging rope in one word.

**[0.52] Two gauges that disagree are refused.** A `fix` adds no equation, so two holding one
number at different values, or two orientations choosing opposite roots of one triangle, are a
contradiction no conflict set can show — and applied as read, whichever came last would win,
an outcome hanging on the order of statements. They are **E031** at each statement (§13); holds
that agree are one hold.

**[0.51] Tangencies, differentiated.** `l tangent S` states each row of the set's body again as
its **derivative** along `l`, and what the body makes of its own — a foot point, a lift — moves
with the contact by a tangent unknown of its own, solved with the rest: a set whose body declares
geometry is now tangent to a line (§6.21). Two sets may touch at a point, `S1 tangent(at: m) S2`:
their tangent spaces there are one, two conditions for two surfaces. `std.TangentCones` is that
word.

**[0.50] Predicates, applied.** A relation word and a set are one thing: a body over
**parameters**, given where it is called (`Sphere(c, r: 12mm)`, `above(d: 5mm)`), and **bound
variables**, written where it is defined (`{ p | … }`, `a above(d) b`) and filled where it is used
(`q coincident ball`, `r above(d: 5mm) q`) — applied by one rule (§9.9, §6.21). So a word's body
may hold several statements and declare the geometry they need (`l1 flush(d) l2 := { l1
parallel l2; l2.p1 distance(d) l1 }`), each use making its own; a set may be written where it is
used (`q coincident { p | p distance(5mm) c }`, `l tangent std.Cylinder(ax, r: 8mm)`); a word may
use a set and a set write a word, and a tangency differentiates through both. An operand that names
nothing is said once, where it is written.

**[0.49] Sets.** A shape may be written as the points that satisfy a predicate: `ball := { p |
p distance(12mm) c }`, and a family of them as a component whose body is one, `component
Sphere(center: point, r: Length) := { p | p distance(r) center }` (§6.21). A set adds nothing to
the drawing. `q coincident S` states the body with `q` for its point; `l tangent S` states the
body at a contact on `l` the solve finds, and the body's **linearisation** there along `l` — one
condition for a line touching a surface, derived from the definition rather than written as a
kernel per pair of kinds. `std.Sphere`, `std.Cylinder` and `std.Cone` are sets now; the line a
cylinder or a cone is about is its `.about` (`axis` is an element's word, which a body cannot
name bare), and `std.PointOnCone(p, k)` is retired: write `p coincident k`.

**[0.48] Relation words, and `use M (names)`.** A file may define a relation word at its top
level, as it defines a component: `a horizontal b := a level(up) b`, `flat l := l perpendicular
t`, `a above(d) b := b distance(d, along: up) a` (§9.9). A statement writing the word is its body
with the operands and parameters put in, closed over them as a component's body is, and an error
inside it is reported where the word is written. `use std (horizontal, vertical)` reads the
names listed bare in the file that says it (§14.4) — any name a module defines: a word, a
component, a value or a group — revising 0.30's "nothing is imported bare" to *nothing is
imported bare unless the `use` names it*. There is no prelude. `a horizontal b` and `a vertical
b` between points are `std`'s words now, not the language's: a file writing them says `use std
(horizontal, vertical)`; `horizontal l` of a line is the language's own and needs nothing.

**[0.47] `ring`, solved over one copy.** `ring N about C { … }` (§12.3) is implemented as §12.4
asks: one representative per ring-local entity, the other copies its turns, owning no unknown —
so a 30-tooth gear is one tooth's unknowns, and a regular polygon one vertex's. `C` may be a point
(the turn is in its view) or an axis whose direction is held (the turn is in space, right-handed
about it). The index of a ring is refused wherever its body reads it (**E015**, widened from
hints: a relation that varies with it is not a turn), a copy reached by index from inside is a
non-invariant reference (**E021**), and what a ring cannot turn is **E023**.

**[0.46] An ordinate along any direction, and `level`.** `a distance(d, along: t) b` states
how far `b` stands from `a` along a directed line `t` — `(Y − X)·t̂ − d = 0`, signed from the first
operand to the second along `t`'s own sense — and `t` may be any axis or drawn line, in a view or
in space (`along: std.x`, `along: hinge`). The words a direction was written in before are names
for particular ones: `x`, `y` (and with the sign said, `right`, `left`, `up`, `down`) the axes of
the view both points are drawn in — the run and the rise — and, against a plane, `u`, `v` and `n`
that plane's own axes and its normal, measured from its origin — its frame's: `v` is the plane's
up, square to `u` within it, which its `v` axis need not be, so an axis written outright is read
along itself. Its zero is a relation, **`a
level(t) b`**: the two have the same ordinate along `t`, one row, no number and no callout; the
direction stands in its parentheses as `symmetry`'s line does (`level(up)`, `level(std.z)`,
`p level(u) P`). **`a horizontal b` is `a level(up) b`** and `a vertical b` is `a level(right) b`;
both spellings are read. An ordinate written as a literal zero is **E040**, naming the level it
is; a direction written as a plane (`along: std.top`) is **E040**, since along a plane reads as
within it; and two points of one view along that view's normal are **E061**, the row being
identically nothing. One statement for what 0.45 said seven ways (§9.2, §9.3).

**[0.45] A vector is written `(a, b)` or `(a, b, c)`, and an entity's numbers are its
members.** A point *is* its place, so it is held and seeded whole by a vector — `fix((0, 0)) p`,
`p := point hint((3, 4))` — or by one of its own `x`, `y`, `z` (`fix(x == 3) p`, `hint(y: 7)`).
An axis has two vectors, `dir` (its direction) and `origin` (its point nearest the world origin),
and a plane one, `origin` (where it stands): `fix(dir == (1, 0, 0), origin == (0, 0, 0)) t`,
`back := plane hint(origin: (0, 0, 12))`, and a member of one is `dir.x`, `origin.z`. A vector
held whole is as long as the vector it holds — a point in a plane two, one in space three, `dir`
and `origin` three — so `fix((0, 0)) p` cannot leave a point in space's height free unsaid
(**E105**). `px`, `py`, `pz` and an axis's or a plane's bare `x`, `y`, `z` keys are gone. A vector
may be named, `o := (10mm, 20mm)`, and is read by its members, `o.x`; a member it has not (`o.z`)
is **E103**. A grouped expression, `(w + 2) / 3`, holds no comma and is no vector.

**[0.44] A line lies on an axis** (`l coincident t`, either way round: both ends on it, four rows,
placing the axis). `parallel` between a line and an axis was already the direction relation in
space.

**[0.44] Two shorthands.** `@` is `coincident` and `~` is `hint`: `p @ c` is `p coincident c`, and
`p := point ~((0, 0))` is `p := point hint((0, 0))`. Each is read as the word it stands
for and is that word everywhere the word may stand — an infix `@(t == 0.4)` pins as
`coincident(t == 0.4)` does, and a number inside `~(…)` is a seed (§4.3). Neither is a name. A
solve writes its seeds back inside the clause as written, so `~` stays `~`. The unimplemented path
grammar's arc segment, `a ~C~ b` (§10), loses its delimiter and wants another spelling when it
lands.

**[0.43] A plane's axes pass through its origin, and a bare plane is free.** `P.u` and `P.v` are
lines through `P.origin`, so where a plane's axes stand, the plane stands: `plane(u: std.x, v:
std.z)` is the front plane at the world origin, and a plane may no longer share another's axes
while standing off it — it takes its own, held or `parallel` (§6.7, §6.10). `P := plane` with no
slot written mints both axes, `P.u` and `P.v`, free: seven freedoms, three of place and two of
direction each; a slot left out of `plane(u: r)` is minted alone. **`a coincident b` between two
axes** says they are one line, either way round (four rows), so `u coincident P.u` places a plane
by its axes. An axis's place is held as its direction is, by `px`, `py`, `pz` — the point on it
nearest the world origin: `fix(dir == (1, 0, 0), origin == (0, 0, 0)) x`, which is how
`std`'s axes are held. A plane over two held axes stands where they meet; held axes that miss,
that run alike, or a plane held off its held axes, are **E067**. A drawn line serving as a
plane's axis is the line — parallel to it and through its start, or through the end it shares
with the plane's other line, where the plane then stands. **`P parallel Q`** says two planes face alike, either way round — their
normals parallel, two rows — and nothing of where either stands or how it turns within itself. A
child slot of a plane takes a seed, the direction its own axis starts from: `plane(u: hint(x: 0,
y: 1, z: 0))`.

**[0.42] A point stands in space, and a plane is two axes.** A point drawn in no plane stands in
space, with three coordinates — `hint((1, 2, 3))`, `fix((1, 2, 3)) p` — and a
2D drawing is drawn in a plane: `use std`, then `in std.front { … }`. There is no page.
`std.front` is the plane at the world origin with u = x to the right and v = z up, its viewer at
−y. A plane is `P := plane(u: r1, v: r2)` over two axes, a drawn line serving as the axis from its
`p1` toward its `p2`: right is `u`, out of the plane is `u × v`, and up is out × u, so `v` says
only which plane and which side is up (§6.7). The plane owns where it stands, three unknowns that
`fix(origin == (0, 0, 0)) P` holds, and it floats until a relation places it: `P.origin
coincident p`, `P coincident p`, `Q distance(d) P`. `P.u` and `P.v` are its axes and `P.origin` a
point drawn in it at (0, 0). A point drawn in a plane has that plane's own coordinates, and
`hint(at: P, (3, 4))` seeds a point at a place in them. A plane carries no place on paper:
the `.svd` puts each view on the sheet (`sketch top(m) from m.top at (X, Y)`). Retired, and
refused where written: `plane(origin:, toward:)`, `from:`, `fold:` (an angle, an unknown or
`along l`), `offset:`, `through:`, `attitude: free`, a basis written as `u:`/`v:`/`o:` triples,
`hint(u:, v:, offset:, fold:)` on a plane, `against` with its placed planes and **E083**,
`std.ThreeViews`, and the datum's rotor `.c`, `.s`, `.angle`. The role rule, the held page
placement and every refusal of "the page, which has no place in space" go with them. A circle, an
arc or a spline over a point in space is **E060**, and a face over one **E080**; two planes lying
on one another are permitted and said (**W113**).

**[0.42] An axis is a directed line in space.** `t := axis hint(dir: (0, 0, 1))` declares one:
a direction and a place, with no start, drawn in no view (§3.1). It is placed by the relations
every entity takes — `t parallel s`, `t perpendicular s` and `t angle(θ) s` against an axis or a
line, `p coincident t` for a point on it — and a direction is held by
`fix(dir == (0, 0, 1)) t`. An axis read only as a direction has two freedoms; a relation that
reads where it is gives it two more. An angle in space of 0° or 180° is **E040**, by value: it is
`parallel` read by a cosine that does not move there, and `parallel` with the seed picking the
sense is the regular statement.

**[0.42] Incidence is `coincident`.** `on` is retired: `coincident` relates two points, and a
point or a line to whatever `on` related it to — a line, a circle or arc, a spline, a curve, a
plane, a sphere, a cone, a cylinder — and a circle to a sphere (§9.2). What it means is the kinds
of its operands, as before; one word fewer, and no idea spelled twice. `on(t == 20)` is
`coincident(t == 20)`. (*The sphere, cone and cylinder are sets in 0.49, §6.21.*)

**[0.41] An unknown is declared.** `param` marks one of the document's inputs (§6.3): `param bore:
Length := 50mm` is a value a host may give another, and `param beta: Angle hint(30deg)`, with no
value, is an unknown of the solve — its type stated, its seed its own `hint(…)` — as a component's
unbound formal is. A name nothing declares is **E101** wherever it is read (a dimension, a fold, a
pin), where it was a free variable warned W111: a misspelling is no longer a degree of freedom. A
dimension's number defines nothing (named dimensions, `distance(w := 60)`, are gone: `w := 60`,
then `distance(w)`), and no expression defines a name. A fold over an unknown is seeded by the
unknown (`hint(fold: …)` is refused), a shared place (`t == s`) by `s`'s declaration, and a call
seeds a formal it leaves unbound with `hint(…)` in its place: `Wing(f, beta: hint(15deg))`.
(*The fold is withdrawn in 0.42: an angle between planes is an angle between axes.*)

**[0.40] What a pocket encloses at every pose, and a claim over a motion.** A curve that comes back
to where it started after whole turns (a Wankel bore, the apex's envelope over three) is closed,
and stands alone in a face as a circle does (§6.8). A body cut by a pocketed prism swept over a
whole period of a planar motion keeps what the pocket encloses at every pose — its inner envelope
carried through the prism: a rotor is its blank less its housing turned about it. `claim over
MOTION in (A, B) { … }` judges its claims at the poses of a motion's roll (§9.8).

**[0.39] Two contacts may share their place.** A pin to a name nothing defines — `path tangent(t ==
s) ground`, `path curvature(t == s) osc` — makes the contact's parameter that unknown, and every
contact on the same curve pinned to the same name owns it: a tangency and a curvature stated at one
place are one contact (§6.5, §9.2).

**[0.38] A prism's side generating in its view is a surface of the drawing.** `envelope(side,
under: m, …)` over `side := surface(prism, edge: e)` — a prism's side, which `surface` now names
beside a revolution's — under a motion keeping the prism's view is the planar envelope of `e`
extruded square to the view; it is built with the drawing, and a point drawn in any view is `on` it
by its place in the prism's view (§6.15.2).

**[0.37] Generation by motion in the plane.** `envelope(tool, under: m, from: a, to: b)` over a
tool of the sheet and a planar motion (`motion(about: point, …)` is a turn in a view) is a curve of
the drawing: the profile the tool cuts, which takes point, tangent and curvature contacts with the
tool and the motion's geometry solved for (§6.15.1). A locus supplies `C''` and `C'''` exactly, as
the implicit function's Taylor orders (§6.5), so `e curvature k` is stated against a traced curve.
A numeric formal a drawn instance leaves unbound is a column of its curve; a curve over a whole turn
that comes back is closed, and a contact wraps across its seam. A dimension reads geometry only in
a traced body.

**[0.36] A group's member may be a group in braces.** `design := {bar: {at: o, size: {length:
2cm}}}` nests groups in place (§8.1): `design.bar.size.length` reads the number, and
`design.bar` is a group a call may be given. A brace after a member's `:` opens a group too;
braces are not an argument in a call.

**[0.35] A group is its members in braces.** `dims := {width: 20mm, origin: o}` is a group (§8.1);
`group(…)` is retired. A group's braces hold a list, not a body: like an argument list it may run
across lines, and a brace is a group's exactly when it stands straight after `:=`.

**[0.34] A `fix` states what it holds.** `fix((0, 0)) p` holds a point at the numbers it
states, each pinned with `==` under the field it is, as any pin in a relation's parentheses is;
`fix(x == 0) p` holds one coordinate and leaves the other free, and `fix(r == 25) c` holds a
circle's radius. `ground` is retired, and so are `fix c.r` and a bare `fix p`, which held a number
at its *seed*: the one place a number in a `hint(…)` clause was not a seed (§4.3). A `fix` is still
a gauge, applied rather than solved for (§13), and is applied before the seeds that read geometry,
so a place read off a held point is where it is held (§6.4).

**[0.33] A place is a step from a point.** `hint(at: a, toward: b, by: f, turn: θ)` seeds a
point the fraction `f` (1 if unsaid) of the way from point `a` to point `b`, that step turned `θ`
about `a`; `along: l` in place of `toward:` steps by `f` times line `l`'s run. A midpoint, a
reflection, an extension or a quarter turn is one clause, where it had been coordinate arithmetic
on other seeds. A place drawn in another view than the point it seeds is read where it stands in
space and projected into that point's view, which is what `project` says of the pair (§6.4).

**[0.32] The body rule's union is `union`.** `boss union body` puts material on a body, beside
`cut` and `bound`; it is read by the word, as they are. `on` is a constraint word only, and between
two solids it is refused as any word is over operands it does not relate. 0.18–0.31 spelled the
union `on`, read as the body rule when both operands were solids, which put one word to two uses
whose only difference was the kinds of the names around it.

**[0.31] A swept solid takes features.** `hub on plate`, `bore cut plate` and `tip bound plate`
may name a swept solid as well as a body: the solid is then the body whose stock is its own sweep,
and its name means the whole object wherever it is read — a view, a `through:` extent, another
body's operand. Its faces keep their names (`plate.near`), and a feature's are reached through it
(`plate.hub.near`), as a body's are (§6.9). `body := solid(plate)` remains the way to name the
object and the primitive apart, and is no longer required to put a feature on a sweep.

**[0.30] Nothing is imported bare.** A used module's component, param or group is written with
the module's full path — `engine.parts.Crank(…)`, `hardware.nut14_af`,
`components.dims.vtwin_dims` — and only through a `use` the file wrote itself (§14.4). Two
modules may define one name.

**[0.29] One way to define a name.** `NAME := VALUE` is the only form that puts a name in scope, and
`(NAME := VALUE)` is the value itself, so a name may stand where its value does (§5). `w := 100` is
a param (§6.3); `c := circle(center: o)` a declaration (§6); `t := Tooth(…)` an instance (§8); `dims
:= {…}` a group (§8.1) **[0.35]**; `profile := (ab := line(a, b)) -> line -> close` a chain whose
first link is named in place (§6.6), since `:=` binds looser than `->`; `k := leg.toe over u in (a,
b)` a curve (§6.5); `p := point(x: e, y: e)` a computed point (§6.5). **[0.41]** A dimension's
number no longer defines a name (`a distance(w := 60) b` is gone), and `param` returns as a modifier
marking an input (§6.3). `param w = 100`, `group` before a name, `NAME: Component(…)`, `NAME =
CHAIN`, `curve NAME = …`, `point NAME = (…)` and a name after an element keyword are gone, and a
lone `=` is no token. A `label:` never defines a name: it fills a slot of what is being called or
declared — an argument, a child, a `hint(…)` key, a group's member, a formal. Modifiers stand before
the name (`private construction l := line(…)`); a prefix word's value is its operand, so `l :=
horizontal line(a, b)` names the line. `component Name(…) { … }` and the binders `as i`, `e in
CHAIN`, `over u in (…)` are unchanged.

**[0.28] A face runs along a stretch of a curve, and a loft pairs curved edges by their own
parameter.** `tooth := face(root, flank from p to q, tip)` bounds a face by the stretch of the curve
`flank` between two points held on it by their contacts (`p on flank`), so a traced or formula curve
stands in a loop (§6.8); a lone edge closed by `-> close` is a loop with its chord. A loft pairs a
spline or a stretch of a curve with the edge written in its place at the same fraction of its own
parameter, as it pairs an arc by angle (§6.9).

**[0.27] Equal angles, an arc's length, iteration over a chain, and measurements after the
solve.** `l1 angle(l3, l4) l2` states the angle from `l1` to `l2` equal to the angle from `l3` to
`l4`, with no number, and `length(L) a` an arc's length along itself (§9.3, §9.4). `repeat e in
CHAIN { … }` and `cycle e in CHAIN { … }` make a copy per edge of a named chain (§12.8). A
motion's `ratio:`, `phase:` and `advance:` may measure the solved drawing — `length(l)`,
`radius(c)`, `distance(a, b)`, `angle(l1, l2)` — and a measurement anywhere a number is needed
before the solve is refused (§6.14).

**[0.26] Cones and cylinders, `against` between solved views, and `o:`.** `cone k(axis: l)
hint(half: 30deg)` and `cylinder c(axis: l) hint(r: 10)` are surfaces in space built about a line
already drawn in a view, each owning one number (§3.1): a cone's apex is its axis's start. They
take `angle` (a cone's half-angle) and `radius` (a cylinder's), `p on k` and `p on c`, `c tangent
l` (a line touching a cylinder) and `k1 tangent(M) k2` (two cones with one tangent plane at M),
all in space (§9.2, §9.3). `F against G` with a solved view is a placement where the two faces'
planes turn together — one derived from the other, or both from one, with no fold — and a row
of the solve where the datum's offset is solved; two views that turn apart are E066 (§6.10). A
basis given outright may say where it stands: `u: (…), v: (…), o: (…)` (§6.7). (*`against`, E066
and the written basis are withdrawn in 0.42. The cone and the cylinder are library sets in 0.49
(§6.21), their numbers read by the instance's name; `k1 tangent(M) k2` is `k1 tangent(at: M) k2`
in 0.51.*)

**[0.25] A circle on a sphere, and the midpoint and the mirror in space.** `c on s` puts every
point of a circle (or an arc's circle) drawn in a view on a sphere: the sphere's centre on the
circle's axis and `√(‖S − C‖² + r²) = R` (§9.3). `s tangent c` is refused, since a circle and a
sphere may touch at a point or all the way round. `midpoint` and `symmetry` across views are the
midpoint of a line in space and the half turn about a line in space — on a page, the mirror.
(*The sphere is a library set in 0.49 (§6.21); a circle on one is `std.CircleOnSphere`.*)

**[0.24] A relation across views is a relation in space.** The same words, with no selector:
`gax angle(90deg) pax` between lines drawn in two views is the angle between them in space, and
`gax distance(17.5) pax` their common-perpendicular distance (§9.2). A plane's own datum points
are read by their **role** — beside other datum points they are sheet layout, beside a view's
points they are that view's — so no statement written before this changes meaning. A word with
no meaning in space across views is **E062**; `sense:` and `side:` there are E040. `p on P`,
`l on P` and `p distance(d, along: n) P` relate a point or a line to a plane in space whatever
view it is drawn in. A **sphere** (`s := sphere(center: p) hint(r: …)`, §3.1) takes `radius`, `on`
and `tangent` in space. A solved view's place on the sheet is held silently (§6.7). (*The role
rule and the held place are withdrawn in 0.42: a plane has no place on the sheet. The sphere entity
is withdrawn in 0.49: `std.Sphere` is a set, §6.21.*)

**[0.23] A view may be a workplane solved for.** A plane is fixed unless its brackets name an
unknown (§6.7): `fold: beta` over a name nothing defines solves the fold, `fold: along l` folds
the view square to its parent about a line drawn there, `attitude: free` and `offset: free` are
three and one unknowns, and `through: M` solves the offset that puts `M` in the view. Their
seeds are `hint(fold:, u:, v:, offset:)`, and a seed for a stated quantity is E040. A point drawn
in a view is that view's lift of it, and `project` between views either of which is solved is
the projector rule in space. New codes E064–E066 (§16.1). (*Withdrawn in 0.42, E064 and E066 with
it: a plane is two axes and a place, and is solved for whenever they are.*)

**[0.22] The body rule gains its third side.** `tip bound body` keeps of a body what lies
within `tip`: a solid is its stock, plus everything `on` it, minus everything that `cut`s it,
within everything that `bound`s it (§6.9). Union comes first; difference and intersection commute,
so the `cut` and `bound` sets need no order between them. Like `on` and `cut` it is
Declaration-class and contributes no residual. It replaces the `A − (A − B)` idiom through a
named intermediate, which was the only spelling of an intersection until now.

**[0.21] Explicit datum coordinates.** Signed ordinates use the existing distance operator:
`p distance(u, along: u) f` and `p distance(v, along: v) f`, where `f` is a plane used
as a datum. They are ordinary constraints in the shared solve. Components acquire no implicit
origin, orientation, or geometric result. Plane membership remains independent (`inst := Part(f)
in view`). The standard library has no coordinate-placement component; profiles are expressed
through geometric relationships, with datum ordinates used for design measurements.

**[0.20] Model/presentation split.** `.sv` specifies geometry, constraints, hints, and
assertions. All presentation belongs in [Solvent Drawing (`.svd`)](solvent-drawing.md).
This supersedes earlier presentation clauses and examples, including `class`, `style`,
`view`, `section`, `dimensions`, and callout `at (t, r)` in model source. Components remain
scoped collections of statements and have no default geometric result.

*Draft 0.2 amends 0.1 in seven places, from implementing 0.1 end to end (bmander/geomsolver#2).
Marked **[0.2]** where they appear. In summary: the `=` / `==` seed mark (§4.3) that makes
Invariant H checkable by looking; seeds written inline (§6.4, §11); document state attached to its
statement, which is what makes P2 true rather than merely asserted (§13.1); the identity of a
statement under expansion (§12.7); curve families as a document declaration, promoted out of §17
(§6.5); a reporting duty on an implementation that unrolls a `ring` (§12.3); and `Line` cut back to
a segment whose infinite carrier is what constraints read (§3.1).*
