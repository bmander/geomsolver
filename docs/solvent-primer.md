# Solvent: a primer for agents

Solvent is the language a drawing in this project is written in. You do not place geometry: you
declare entities, state what must be true of them, and the solver finds coordinates satisfying
every statement at once. A sketch is a set of facts, not a sequence of commands, so reordering its
statements never changes its meaning.

**The one rule: a number inside a `hint(…)` clause is a seed, and every other number is not.** A
seed is where the solve starts, and the solver may move it. Every other number is something the
solver must satisfy and never rewrites, so deleting every seed leaves the set of solutions
unchanged. Your job is to state enough true things that exactly one drawing satisfies them, then
check that the diagnosis agrees (1.16).

| form | meaning |
|---|---|
| `p := point hint((30, 10))` | start the point here; the solver may move it |
| `a distance(40) b` | require the distance to be 40 |
| `fix((0, 0)) a` | hold `a`'s own numbers at these values |
| `w := 40` | a value: arithmetic done while elaborating, never an unknown |
| `param a: Length` | an unknown the solve answers for (1.6) |
| `claim vertical rail` | check a consequence without enforcing it (1.11) |

**A point stands in space unless it is drawn `in` a plane.** A 2D drawing says `use std` and puts
its geometry inside `in std.front { … }` (1.12). Values and solids may stand outside the block; a
`param` must.

- Models are `.sv` files: geometry, constraints, hints and claims only. Presentation — `class`,
  `style`, views, sections, callout placement — belongs in a
  [Solvent Drawing (`.svd`)](solvent-drawing.md). A dimension is a constraint in the model; its
  callout is the drawing's.
- This primer is what the implementation accepts, and every quoted report came from `solventc`.
  It describes the language as it is; what changed, and when, is the
  [changelog](solvent-changelog.md)'s.
  [`solvent-spec.md`](../solvent-spec.md) is normative but specifies a construct that does not
  parse yet (`hint` as a statement). Section 1's examples are fragments unless they show a
  report; section 2's are complete.

---

## 1. The language

### 1.1 Lexical

```text
program     ::= statement*
statement   ::= one of the forms in 1.3, ended by a newline or ';'
comment     ::= '//' ... end of line  |  '/*' ... '*/'
identifier  ::= [A-Za-z_][A-Za-z0-9_]*
number      ::= decimal, exponent form allowed; `3 1/2` is a mixed fraction;
                a unit may follow: 80mm  45deg  0.5rad  6"  1' 6 3/16"  3/16"   (1.6)
                and for a design table's values: 745.7W  48V  255rpm  0.85T  27.9Nm
```

A newline ends a statement except inside brackets, after a trailing chain joint (1.7), and at a
`}` closing a block. `@` is shorthand for `coincident` (`p @ q`) and `~` for
`hint` (`p := point ~((0, 0))`); a solve writes seeds back inside `~(…)` as written.

### 1.2 Seeds, constraints and values

| written | kind | meaning |
|---|---|---|
| `hint((0, 0))`, `hint(r: 25)`, `hint(t: 0.4)` | seed | where the solve begins; the solver may move it |
| `distance(80)`, `angle(30deg)`, `t == 0.4`, `fix(r == 25) c` | constraint | must hold; never rewritten |
| `w := 100`, `param w := 100` | value | worked out while elaborating; never an unknown |

**Brackets say what a thing is made of; `hint(…)` says where its solve begins.** Write
`c := circle(center: o) hint(r: 25)`, never `circle(center: o, r: 25)`: the centre is structure,
the radius a guess.

**A held number is stated by `fix`, never by a seed**, and is its own seed: `a := point` beside
`fix((0, 0)) a` needs no `hint`. A `hint` keeps only what no `fix` holds (`hint(y: 7)` beside
`fix(x == 3) a`).

**Seeds** go in the trailing clause, whole or by member, keys in any order:
`p := point hint((0, 0))`, `a := arc(center: c, start: s, end: e) hint(r: 5)`. An omitted
coordinate is 0. An omitted radius starts at the one stated, `radius(E) c` (an arc whose centre and
start are both placed starts through them instead), so `hint(r: E)` beside it only says `E` twice; with
none stated it is computed from the geometry, never 0. A point with no clause
starts off the origin and apart from other unseeded points (one held at a number's place on a traced
curve, or `coords(du: …, dv: …)` from its own plane, starts there), and a solve writes the pose it reached back as its clause. A point its constraints place without a choice (a midpoint, where two lines
cross) needs no seed at all.

**A seed may read other seeds, never solved values**: `hint((k.center.x + k.r, pin.y))`. Naming a
place needs no arithmetic:

- `hint(at: pin)` starts where `pin` starts; `hint(at: k, bearing: 90deg)` on circle `k`'s rim;
- `hint(at: a, toward: b, by: 0.5, turn: 90deg)` steps from `a` the fraction `by` (1 if unsaid) of
  the way to `b`, turned `turn` about `a` (`by: -1` is a reflection); `along: l` in place of
  `toward:` steps by `by` times line `l`'s run, and along an arc, a spline or a traced curve by
  `by` times its rate along its own run where `a` meets it — ahead along it;
- `hint(at: P, (3, 4))`, `P` a plane, is in `P`'s own coordinates (1.12).

A place drawn in another view is read in space and projected into the seeded point's view. A point
in space is seeded `hint((x, y, z))`. A seed may read one written
below it (0.278). A geometry read is a length: write `pin.x - 10mm`, not
`pin.x - 10`. A value may **not** read geometry, since a seed must never change what a document
says. An unbound numeric formal (1.8) reads as 0 in a hint.

### 1.3 Statement forms

**A name is defined one way: `NAME := VALUE`** — a number, an element, a chain, an instance, a
group, a set or a curve. `(NAME := VALUE)` is itself a value, so a chain link is named where it
stands: `(ab := line(a, b)) -> …` (`:=` binds loosest, hence the parentheses). A `label:` never
defines a name; it fills a slot (an argument, a child, a hint key, a group member). A dimension's
number defines no name.

```text
use NAME[.NAME...] [(NAME, ...)]        import a module                              (1.9)
unit NAME                               the unit the document's numbers are in       (1.6)
NAME := EXPR                            a value                                      (1.6)
param NAME[: TYPE] [:= EXPR] [hint(E)]  an input; with no value, an unknown          (1.6)
component NAME(FORMAL: TYPE, ...) := EXPR   a function of numbers, called NAME(E, ...) (1.6)
param NAME: TYPE over (E, E)            a parameter that runs over an interval       (1.6)
NAME := {LABEL: VALUE, ...}             a group: values and geometry as one argument (1.8)
NAME := (E, E[, E])                     a vector, read as NAME.x, NAME.y             (1.4)
NAME := [ITEM, ...]                     a list: numbers, vectors or groups, in order (1.7)
[construction] [NAME :=] KIND[(CHILD | hint(...), ...)] [hint(MEMBER: E, ...)]
     [knots [...]] [weights [E, ...]] [in REF[, REF]]   an entity; every part optional (1.4)
NAME := point(x: XEXPR, y: YEXPR)       a computed point, drawn only as a curve      (1.10)
[NAME :=] axis [hint(dir: (E, E, E))]   a directed line in space                     (1.12)
[NAME :=] plane[(u: R, v: R)]           a plane over two axes or lines               (1.12)
in REF { statement* }                   every declaration in is drawn in REF     (1.12)
NAME := { p | statement* }              a set: the points satisfying the body        (1.13)
NAME := CHAIN                           a chain joined by `->`, named as a traversal (1.7)
NAME := face(EDGE, ..., holes: LOOP)    a planar region                              (1.14)
NAME := solid(SET)                      the points of a set: `{ p | … }` or a call     (1.14)
NAME := solid(std.solids.Prism(FACE, from: E, to: E))   a prism; `Between`, `Drafted`, `Revolution`,
                                        `Through`, `Countersink` likewise, `use std.solids` (1.14)
NAME := solid({ p | some S: p in Comp(ARGS).FACE at S })   a face family: S declared
NAME := solid({ p | some S: p in FACE at(under: M) S })   a face carried along a path: S declared (0.372)
NAME := solid(SOLID)                    a body over a stock                          (1.14)
NAME := solid()                         an empty body: what is in `union` with it (1.14)
NAME := REF at[(under: M, seen_from: G)] E   a frame, a solid or a point read at an instant (1.15)
NAME := REF at F                        the same, drawn in the jointed frame F at its value (1.15)
NAME := solid({ p | some t[ in (E, E)]: p in SOLID at(under: M, seen_from: G) t })
                                        a solid a frame's motion sweeps                (1.15)
REF union REF | REF cut REF | REF common REF  material added to, removed from, shared with a body:
                                        words of std.solids, `use std.solids (cut)` (1.14)
REF or { p | p in REF } | REF and { p | [not] in REF }   the primitive they are (1.14)
NAME := envelope | meshing | surface(...)                                           (1.15)
WORD[(ARGS)] REF | REF WORD[(ARGS)] REF [hint(SLOT: E, ...)]   a constraint          (1.5)
claim CONSTRAINT                        judged, never solved for; a bound too        (1.11)
claim { DECL* CONSTRAINT* }             a claim with witnesses of its own              (1.11)
claim CONDITION                         a comparison of the document's values, judged  (1.11)
claim length(l) <= 96"                  a measurement of the solved drawing compared   (1.11)
claim clear [REF | [REF, ...]]          no two of an assembly's solids share material     (1.11)
claim every b in S.faces: CONDITION     a condition of each face of a set or a solid   (1.11)
claim SOLID.FACE touches SOLID.FACE     two faces bear on each other, over some area   (1.11)
[claim ]every NAME[ in (E, E)]: BODY    at every value of a thing that runs: a declared parameter,
                                        or, claimed, an unknown or a frame's roll      (1.11)
[claim ]every q in CURVE: BODY          of every point of a curve; `claim every q in A: q in B`,
                                        of a solid. BODY is a statement or `{ statement* }` (1.11)
fix((E, E[, E])) REF | fix(MEMBER == E, ...) REF   hold an entity's own numbers      (1.4)
ccw(a, b, c)                            choose a root; adds no equation              (1.5)
K minimizes E | K maximizes E           a free curve's energy                        (1.10)
least L                                 the declared number L as small as can be      (1.11)
[NAME :=] Component(ARGS) [in REF]      an instance                                  (1.8)
component NAME(FORMALS) { statement* }  a definition: a function of its inputs         (1.8)
a WORD(PARAMS) b := RELATION | { ... }  a relation word                              (1.9)
(repeat | cycle) HEAD [as i] { ... }    copies; a `cycle`'s close, `next` and `prev` in scope (1.7)
                                        HEAD: N | a in SEQ | (a, b) in (SEQ, SEQ), in step
                                        SEQ: a named chain, a face's walk, a list, a solid's
                                        faces (1.14; `repeat` alone: they have no order)
ring N about C [as i] { ... }           N copies, each the first turned about C
when COND { ... }                       made once where COND holds, else not at all  (1.7)
LHS <= RHS | LHS >= RHS                 in a set's body: a bound on measurements     (1.14)
NAME := trace(INSTANCE.POINT over FORMAL in (A, B))   a curve                         (1.10)
NAME := trace(Component(ARGS).POINT over FORMAL in (A, B))
preview { statement* }                  added when the file is opened, not used      (1.9)
```

A reference is `name`, `name.field` or `name[expr]` (a copy of a repeated statement; the index may
read any number or binder in scope). They chain: `l.e[2].p1` is `p1` of copy 2 of `e` inside
instance `l`.

### 1.4 Entities

| kind | children | own numbers | ends (for chains) |
|---|---|---|---|
| `point` | — | `x`, `y` in its plane; `x`, `y`, `z` in space | |
| `line` | `p1`, `p2` | | `p1 -> p2` |
| `circle` | `center` | `r` | |
| `arc` | `center`, `start`, `end` | `r` | `start -> end`, counter-clockwise |
| `spline` | control points, all named | | |
| `curve` | its two ends (a free curve) or its instance's arguments | a free curve's length | |
| `axis` | — | `dir`, `origin` | |
| `plane` | `u`, `v` (axes or lines); member `origin` | `origin` | |

**An arc runs counter-clockwise from `start:` to `end:`** (in its plane, seen from in front), so
its two ends written the other way round are the rest of the circle: a slot's end written so
turns into the face rather than bulging out of it, and the drawing solves either way. A face
turned into by a half turn or more of an arc written so is said (W118); where the notch is meant,
say so: `arc(center: c, start: a, end: b, sense: cw)` runs clockwise from `a`.

**An arc placed outright.** An arc is its centre and two ends, one radius between them: five
numbers, two short of its three points' six. So fixing all three points says the radius twice
(*said twice*); fix the centre and the start, and hold the end by **one** coordinate:

```sv part
fix((0, 0)) c
fix((10, 0)) s
fix(x == 0mm) e                       // e at (0, 10): DOF 0, well
k := arc(center: c, start: s, end: e)
```

or fix the centre, state `radius(10mm) k`, and hold each end by one coordinate. Hold an end by the
coordinate the circle *crosses* there, never by one it runs square to: at `(10, 0)` the circle runs
along y, so `fix(x == 10mm)` holds nothing to first order (numeric rank short of structural) and
`fix(y == 0mm)` places it.

**An arc of a half turn** has its ends a diameter apart, through its centre: that is one fact, so
the arc is four numbers, not five. Say the fact and hold four. With both ends held, put the centre
on the chord (in a D-shaped profile the chord is the drawn line):

```sv part
fix((10, 0)) s
fix((-10, 0)) e
k := arc(center: c, start: s, end: e)
construction chord := line(s, e)
c in chord                    // c at (0, 0), from either side: DOF 0, well
```

With the centre and the start held, say the radii run opposite, which leaves the end one root:

```sv part
fix((0, 0)) c
fix((10, 0)) s
k := arc(center: c, start: s, end: e)
construction r0 := line(c, s)
construction r1 := line(c, e)
r0 parallel(sense: opposite) r1       // e at (-10, 0), even seeded beside s: DOF 0, well
```

What else is tried, and what the report says of it:

| held | report | why |
|---|---|---|
| `c`, `s` and `e` | `said twice among: s in k`, `… e in k` | the radius twice, as for any arc |
| `s` and `e` | `DOF 1` | the centre slides along the ends' bisector: the half turn is unsaid |
| `s`, `e` and `c midpoint chord` | `said twice among: c midpoint chord, s in k, e in k` | the arc already puts `c` on the bisector; `midpoint` says it again, `in` only the rest |
| `s`, `e` and `radius(10mm) k` | `DOF 0` with `c.y = 1.90298e-06`; started on the root, `1 motion(s) blocked at second order (a double root) — not DOF` | 10 is the least radius through ends 20 apart: the circles about the ends touch rather than cross, so the centre is found only to the square root of the tolerance. Drop the radius; the chord says it |
| `c`, `s` and `fix(x == -10mm) e` | as the radius: a double root | the circle runs square to x there (above) |
| `c`, `s` and `fix(y == 0mm) e` | `DOF 0`, well | it works, but it is a coordinate (a lint), and has two roots: seeded beside `s` it lands on `s`, a whole turn (`k.length = 62.8319`) |

**Members and vectors.** An entity's numbers are its members. A vector is `(a, b)` or `(a, b, c)`.
A point *is* its place, so it is seeded and held whole by a vector — `hint((3, 4))`,
`fix((0, 0)) p` — or by one of `x`, `y`, `z`; an axis has the vectors `dir` and `origin`, a plane
`origin`, read by member as `dir.x`, `origin.z`: `fix(dir == (0, 0, 1)) t`,
`fix(origin == (0, 0, 12)) back`. A vector may be given by its name, `at := (3mm, 4mm)` and
`fix(at) p`, and a point declared where it is held: `p := fix((3mm, 4mm)) point`. A vector held
whole is as long as what it holds, so
`fix((0, 0)) p` cannot leave a point in space's height free unsaid (E105; `fix(x == 0, y == 0) p`
says so). In a component's body the numbers are those of the frame its instance stands in, an axis's
and a plane's as a point's, so a seated part's held axis goes with the part.
A number is held once: two `fix`es at different values, or `ccw` both ways round of one triangle, are
E031 at both. `o := (10mm, 20mm)` names a vector, read as `o.x` and `o.y`.

**Children** go by position or by label; a label skips earlier slots (`l := line(p2: c)` leaves
`p1` for a chain to thread). A slot may be left out, which mints an anonymous point, or hold a
`hint(…)`, which mints a seeded one (with no `z`: a line in space names declared points):

```sv part
l := line                                  // two points: l.p1, l.p2
c := circle hint(r: 25)                    // an unnamed centre, a seeded radius
a := arc                                   // a.center, a.start, a.end
m := line(hint((0, 0)), hint((60, 20)))    // two points, seeded
alt_a := line(A, hint((15, 5)))            // one named end and one not
```

**The dotted path is the name.** `l.p1` is an ordinary point: it constrains, drags and takes
dimensions. Name a point yourself when several statements mention it. The element's own name is
optional too: `line(p1, p2)` and `arc(center: c)` are complete statements, and if something later
must reference one, the app splices a name in.

**Splines** need declared, named control points: `s := spline(k0, k1, k2, k3)` (`s := spline` alone
is an error). `weights [1, w, w, 1]` makes one rational — document data like `knots`, never solved
for, one positive plain number per control point (else E103). With `w = (1 + sqrt(2)) / 3` and the
inner points where a quarter circle's end tangents meet the cubic's thirds, the curve *is* that
quarter circle (`nurbs.sv`); every contact reads it as it is, and a solid swept from it is exact.

**A spline through points** names them as a chain: `rail := spline(through: rims, start:
l, end: m)` is the cubic through the corners of the named open chain of lines `rims`, one span a
link, so its `t` is `k` at corner `k`; at the first corner it runs along `start:` and at the last
along `end:` (a line or an axis), and an end given neither runs straight out. Only the line's slope
is read, not which way it was drawn: where the curve comes out running against it the report says so,
`cable: arrives at p3 against socket (p3 to q3): …`; move the line or a corner. Its control points
are minted (`rail.k1` …); the chain may be written after it. One named line is a chain of one:
`spline(through: l, start: u, end: v)` is the cubic between its two ends, straight with neither.

**A spline over curves is a sheet**: `side := spline(keel, w1, w2, sheer) knots [0, 0, 0, 0,
0.34, 0.67, 1, 1, 1, 1]`, each item a spline of as many control points over the same knots and
weights (waterlines, each drawn in its plane at its height), is the surface faired through them.
Its rails are `side.r0` …, the splines up through the items' `j`-th control points (curves in
space); `sec := side at v` is the curve of the sheet at `v`, drawn where it is written — in a
level plane that a face family sweeps:

    param v: Scalar over (0, 1)
    lv := plane
    lv aligned std.top                    // use std.place (aligned)
    lv.origin coincident(t == v) port.r0
    in lv {
      a := port at v
      b := starboard at v
      transom := line(b.k0, a.k0)
      f := face(a, b, transom)
    }
    hull := solid({ p | some v: p in f at v })

Its control points are `a.k0` …; two sheets whose curves share a control point (port and
starboard meeting at the stem) share it at `v` as well, so the face closes. The number may be found: `water := skin
at s` in a level a station holds, `s` an unknown (a formal left unbound, `s: Scalar`, the call
saying `s: hint(0.69)`), starts at the sheet where `s`'s seed is, and a contact with it on the span
it is on. Items of other numbers of control points, knots or weights are E103. Over two curves the sheet is ruled, its rails
lines (`spline(top, bottom)`: a loft between two sections), and takes no knots. Its two items may be
edges too, a line or an arc each: `skin := spline(side, quarter)` runs from the line to the arc, both
over the arc's own weights (an arc of 180° at most with a line, two arcs of one angle, in parallel
planes; no relation is put on `skin at s`). A point you hold on a rail that is a line, `q in
skin.r0`, in the plane you read the sheet in, is the curve's end there. The hull's walls are named by `f`'s edges under it,
so a round reaches them as any face's: `part := solid(hull)` and `part.hull.a round(r: 2mm)
part.hull.b` rounds the stem (`use std.rounds (round)`).

A **free curve**, `rope := curve(a, b)`, runs from `a` to `b` with a shape its energy settles
(1.10).

### 1.5 Constraints

**Every constraint is a prefix or infix operator.** The word stands before its one operand or
between its two; everything else — the number, a selector, a third entity — goes in parentheses on
the word:

```sv part
horizontal line1                     // std.place's word: use std.place (horizontal) (1.9)
radius(25) circle1
length(6) line1
fix((0, 0)) p1
fix(r == 25) c                       // held at 25 with no dimension drawn; radius(25) is one
length(40) arc1

point1 level(v) point2
point1 distance(80) point2
point1 symmetry(line1) point2
l1 angle(30) l2
line1 tangent(side: left) circle1
l1 angle(l3, l4) l2
```

One word may name several constraints, told apart by the operands' kinds, by fixity, or by what
stands in the parentheses. **Operand order carries meaning**: `arc tangent line` is a tangency at
the arc's end, `line tangent circle` the ordinary one. A line and a spline or a curve touch
whichever is written first (`l tangent g` is `g tangent l`).

| word | fixity | operands and options |
|---|---|---|
| `in` | infix | a point in what holds it: a line (the infinite line, which a drawn one's ends do not stop), an axis, a circle (the whole circle), an arc (the arc alone), a spline or a curve (the piece drawn), a plane, a set, a face, a solid (1.13); a line or an axis in a plane. In its parentheses, where: at a place, `p in(t == 0.25) l`, over an interval, `p in(t in (0, 1)) line(m, n)`, or in what a line, circle or arc sweeps about an axis, `p in(about: ax) l` |
| `coincident` | infix | two like things: two points, two lines or axes (one endless line) |
| `distance` | infix | two points (length; with `along:`, an **ordinate**: signed from the first to the second along an axis, a line, or the view's own `u`/`v`, `right`/`left`/`up`/`down` with the sign said); a point and a line, or two lines (a magnitude, `side:` picks the side); two concentric circles or arcs; a point and a plane (`along: u`/`v`/`n`); two planes (along the first's normal) |
| `tangent` | infix | line–circle/arc (`at: p1`/`p2` for tangency at that end; `side:` the centre's side, alone or beside `at: p1`; a line and a round in space, or in two views, touch in the round's plane, `side:` looking down its normal, read off the drawing when unsaid); circle/arc–circle/arc (`external: true/false`; where they meet already, `at:` that point, or `at: start`/`end` of an arc written first); arc–line (`at: start`/`end`); spline or curve–line; any path–line `at:` a point a relation holds on the path (below); a line or set to a set (1.13); a plane to a line, circle, arc or curve traced in space `at:` a point held on it — the plane through the point holding the tangent, `T tangent(at: m) k` (1.14, *Developable panels*) |
| `equal` | infix | two lines (length) or two circles/arcs (radius) |
| `curvature` | infix | spline or curve and a circle/arc: the osculating circle there |
| `horizontal`, `vertical` | prefix, infix | a line, `horizontal l`, or two points, `a horizontal b`. Words of `std.place`, not of the language (1.9): `use std.place (horizontal, vertical)` reads each both ways |
| `level(dir)` | infix | two points with the same ordinate along `dir` (an axis, a line, or `u`/`v`), so with no step between them that way: `level(v)` is one height, and `level(u)` one straight above the other; a point and a plane with `u`/`v`. `distance(0, along: …)` is the same row with a number of zero, a dimension |
| `angle` | infix | two lines, directed (below); in space, an axis and a line or axis, unsigned — or, with `about: a`, directed about axis `a` (below). `l1 angle(l3, l4) l2` equates two angles |
| `radius` | prefix | a circle or arc |
| `mass`, `volume` | prefix | **`std.measures`'s** (`use std.measures (mass, volume)`): a beam, a line a beam is drawn on, or a solid — what it is made of (`mass(10kg) arm`, `volume(42 * 1cm^3) web`, `claim mass(<= 1kg) plank`), the drawing's, never a scenario's (see *Frames* below) |
| `area`, `moment` | prefix | **`std.measures`'s**: a face of a solid — its area, `area(A) hull.water`, and its second moment about a line or axis, `moment(i: I, about: centreline) hull.water` (see *Where a body is made* below) |
| `centroid`, `centerofmass` | infix | **`std.measures`'s**: a declared point and a solid (or a face of one, or an instance's bodies): `g centroid hull`, `g centerofmass boat` |
| `length` | prefix | any path: a line (the distance between its ends); an arc (radius × counter-clockwise sweep); a spline or free curve (its whole length). `distance` relates two things and `length` measures one, so `distance(d) l` on a line is refused, naming `length(d) l` |
| `symmetry(line)` | infix | two points; the line may be an axis, `a symmetry(std.x) b`: the half turn about it, in space (0.220) |
| `midpoint` | infix | a point and a line |
| `parallel`, `perpendicular` | infix | two lines; an axis and a line or axis; an axis and a plane; `perpendicular` a line and a plane (the line along its normal, in space); `parallel` two planes. `l1 perpendicular(sense: ccw) l2`: `l2` a quarter turn anticlockwise of `l1` (`cw` the other way), in a plane; in space only about an axis, `perpendicular(sense: ccw, about: a)`. `a parallel(sense: same) b`: the two run alike (`opposite`: apart), lines or axes, in a plane or in space; alone, either way, the seed's. `coincident` between a line and an axis or two axes takes the same `sense:` |
| `project` | infix | two points in two planes: two images of one point in space (1.12) |
| `mapped(from -> a, …)` | infix | `q mapped(from -> a, to -> b, third -> c) p`: `q` where the affine map taking the three sources to the three targets carries `p`; two pairs the similarity, `mirror: true` reversing its turn. Sources in one plane, `q` and targets in one (may differ). Two circles under two pairs: centre carried, radius scaled |
| `fix` | prefix | an entity's own numbers, whole or by member (1.4) |
| `ccw(a, b, c)` | call | `c` left of ray `a → b`, and `ccw(b, a, c)` right of it: a root choice, no equation, held as a bound is (1.11) |

#### Which way: a side is a word, a run or an angle is signed

| written | means |
|---|---|
| `p distance(12) ax` | 12 from line `ax`, **either side**; the seed picks |
| `p distance(12, side: left) ax` | left of `ax`'s direction `p1 → p2`; `right` likewise |
| `l1 distance(6, side: left) l2` | `l2`'s `p1` lies left of `l1` |
| `a distance(60, along: u) b` | `b.x − a.x = 60`, the run along the view's `u`; `along: v` is the rise, along its `v` (world z in `std.front`); the other way is the minus, `distance(-60, along: u)` |
| `a distance(60, along: t) b` | `(b − a)·t̂ = 60` along axis or line `t`, which may be called `up` or `left`; one called `u`, `v` or `n` is E040 there, in a file or in a component, a formal too: name it otherwise |
| `a level(t) b` | no step along `t` between them; `std.place`'s `a horizontal b` is `a level(v) b`, one height, and `a vertical b` is `a level(u) b`, one straight above the other |
| `l1 angle(30) l2` | 30° **counter-clockwise** from `l1`'s direction to `l2`'s, about the plane's normal |
| `d1 angle(30deg, about: a) d2` | 30° about axis `a`, right handed, from `d1`'s shadow on the plane square to `a` to `d2`'s: lines or axes, in space; in a plane `a` may only be `P.normal` (E040) |
| `l1 angle(-30) l2` | 30° clockwise |
| `l1 angle(l3, l4) l2` | angle `l1 → l2` equals angle `l3 → l4` |
| `l1 angle(l3, l4, sense: cw) l2` | it equals the **mirror image** of `l3 → l4` |
| `l1 coincident l2` | both on one endless line, wherever along it and whichever way each runs |
| `length(40) a` | 40 along arc `a`, counter-clockwise from `start` to `end` |
| `l tangent c` | touching, on whichever side of `l` it starts |
| `l tangent(side: left) c` | the circle's centre is left of `l` |
| `l tangent(at: p1, side: left) c` | touching at `l`'s own end, already on `c`, with the centre left of `l`: which of the two tangents, with no `ccw` |
| `p distance(5, along: n) P` | `p` is 5 along plane `P`'s normal, in space |
| `p distance(5) std.y` | 5 from the axis's line, square to it, in space whatever view `p` is in; an axis has no `side:` |

- **A distance from a line is a magnitude**: a negative value is refused and the side is `side:`. A
  component that must work either way takes a `Side` formal (`s: Side`, called `Part(…, s: right)`)
  and writes `side: s`. Where a sign is arithmetic, use a signed ordinate.
- **A distance the drawing finds is a length** too: `a distance(d) b` over a `param d` is never met
  by a negative `d`, whatever `d` starts at. A drawing met only that way does not solve, and says so
  of the distance; where the number is to have a sign, write an ordinate.
- **So is a radius**: no circle solves to a negative one. A drawing met only that way (`side: left` of
  a circle that stands on the right) does not solve, and says so of the relation that needs it.
- **Runs, rises and angles keep their signs**, because components compute them.
- **`angle` is directed**, counter-clockwise positive over the full turn, so it fixes the side as
  well as the tilt; swapping the lines or reversing one changes the reading. An angle equal to
  another angle is one equation with no unknown: a bisector is `ab angle(ad, ac) ad` (2.16).
- **`length(L) a`** measures an arc counter-clockwise in `(0°, 360°]`, so go the long way round by
  going round counter-clockwise; a spline's by quadrature. It may read an unknown.

**Slots a constraint owns** (a contact's curve parameter, always `t`) are normally omitted. Seed one
with `p in s hint(t: 0.4)`, pin one with `p in(t == 0.4) s`: a plain number along a
line, an arc or a spline (`t == 5mm` is E103), what it runs over along a curve. Pinned to an unknown,
contacts on one curve share it: with `param s: Angle hint(318)`, `path tangent(t == s) ground` and
`path curvature(t == s) osc` make the circle osculate the path *where* it touches the ground (a
`hint(t: …)` beside the pin, or a contact on another curve pinned to `s`, is E040). A pin may be a
number times the unknown plus a number: `q in(t == s + 120deg) path` is 120 further along than
`p in(t == s) path`, wherever `s` comes to ([0.257]). A dimension may read `s` too
(`radius(24mm - 12mm * s) c`), the one unknown, where `s` is declared the kind of number the place is:
an `Angle` along a curve traced over an angle, a `Scalar` along a line, an arc or a spline ([0.270]).

**What a name is, as a set of points.** After `in`, `every` and `some` alike, a line is the infinite
line through its two points, a circle the whole circle, an arc only the arc, and the piece of a line
between two points is `std.sets.Segment(a, b)`. A line still has its ends: `length(l)`, a chain and a
face read the piece drawn, and `p in l` may stand past it. To keep a point between them say `p in
std.sets.Segment(a, b)`; to be told, `claim` it, or ask `solventc --where p`, which says how far past
an end of a line it is in the point stands. What holds of every point of a line is asked of a piece:
`every q in l` is E040, naming `std.sets.Segment(a, b)`. The circle an arc is part of is drawn as one:
`k := circle(center: w.center)`, `k equal w`, and `p in k`.

**A point at a fraction of a line or an arc** writes the same `t`: `m in(t == 0.25)
g` is a quarter of the way from `g.p1` to `g.p2`, and on an arc `t` is the fraction of its turn
from `start` to `end` by angle. Without `t` the contact is plain `in`, and owns nothing. A
line's `t` runs on past its ends (`t == 1.5`, an external division); an arc's is held to `[0, 1]`
and a pin outside it is E040, as is any `t` on a circle. One unknown may be the fraction of
several lines and arcs (`m in(t == s) g`, `n in(t == s) h`: similar triangles).
A point in another view or in space reads it in space, so a loft's station needs no length or
sweep passed in.

**A place bounded** says which part of it a point is on: `p in(t in (0, 0.5)) k` is the
first half of the arc `k` (`p in k` its whole, `t in (0, 1)`), `(t in (0.3, 0.7)) s` the middle of a spline, `(t >= 0) l` a ray, a
curve's `t` in its own parameter (`t in (0deg, 90deg)`), a curve traced in space with it, and an
envelope's or a meshing's its roll (1.15). It is a bound (below): no equation, it chooses the root, and where none meets it the solve fails (`bound broken: …`). In a set's body it makes the
set: `{ p | p in k }`, `k` an arc, or `{ p | p in(t in (0, 0.5)) k }`, which a point is `in` and, of an arc, a line touches.

**Tangency trap.** If the contact point is already held on the circle, state the tangency *at* it:
`line tangent(at: p2) circle`, `arc tangent(at: start) line`. `p in circle` plus a bare
`line tangent circle` is rank-deficient at every solution (the diagnosis reports a motion "blocked
at second order").

**A line touching a spline in space** names its point of contact: `m in g` and
`g tangent(at: m) l` (a bare `l tangent g` is refused there, saying so), `m` usually the line's
end.  A line touching a circle in space needs none: `l tangent k` holds.

**The tangent at a point of any path**: `g tangent(at: m) l`, `m` a point a relation already holds
on `g`, says `l` runs along `g` there — one equation. Of a spline or a curve it reads the place of
the contact holding `m` (`m in g`, pinned or not; with none it is E040, naming it), so
`m in(t == s) g` beside it determines the line where `g tangent(t == s) l` would restate the
point; of a circle or an arc the radius to `m` is square to `l`; of a line it is `parallel`. Of a
spline or a curve it is the **rate** of that contact along its place, `rate(m over t) parallel l`:
`t` names the contact's own slot, and the rate is its derivative there with every other
unknown held — never along a `param` (an unknown several contacts may read is refused).

#### Across views, a word means space

When a relation's operands are drawn in different views (1.12), or any stands in space, it relates
their places in space; no selector is needed:

| written across views | means |
|---|---|
| `a coincident b` | the same point in space |
| `a distance(30) b` | the true length |
| `a distance(5) l`, `a distance(5) std.y`, `l1 distance(17.5) l2` | to the infinite line, or the axis; along the common perpendicular |
| `a in l`, `a in c` | on the infinite line; on the circle in its own view |
| `l1 coincident l2` | both on one endless line in space |
| `l1 angle(90deg) l2` | the **unsigned** angle, strictly between 0° and 180° (say `parallel` for 0°); `angle(90deg, about: a)` the turn about `a` |
| `parallel`, `perpendicular`, `equal` | directions, and true lengths |
| `a midpoint l`, `a symmetry(l) b` | the midpoint in space; a half turn about the line — or about an axis, `a symmetry(std.z) b`, wherever the points are drawn |
| `a distance(20, along: std.z) b` | how far apart along the axis, in space |

A word with no meaning in space — `horizontal`, a view's own `along: u` between two points (name
the axis instead, `along: std.x`), `tangent` between drawn figures, the angle-equals-angle form — is **E062** across
views; `side:` there is **E040**, and so is `sense:` unless `about:` names the axis its turn is read
about. Radii mean the same in every view.

### 1.6 Values, unknowns and units

**Expressions**: `+ - * / ^`, parentheses, `pi`, `tau`, and `sqrt abs sin cos tan asin acos atan
atan2 exp ln log floor ceil round min max hypot`. **Trigonometry is in degrees.** A power after
a number with a unit is the unit's, as the report prints a figure: `21400mm^3` is 21 400 mm³ (the
same as `21400 * 1mm^3`), and the cube of a length is bracketed, `(10mm)^3`. A power after feet
and inches is refused: write `(1' 6")^2` or `18in^2`.

**A chosen number**: `if(COND, A, B)` is `A` where `COND` holds and `B` where not, `COND` a
`when`'s comparisons (1.7) — `pitch := if(n > 12, 2mm, 3mm)`, or a copy's own number in one
statement, `a distance(if(k == 0, 5mm, 7mm * k)) q` in `repeat 3 as k`. It is decided before the
solve: a condition reading an unknown is E103. Both sides agree in dimension (`if(c, w, 10)`,
`w` a length, is E103: write `10mm`). In a traced curve's formula it may read only the
document's numbers, not the component's formals — choose at the call, `Lobe(c, a: if(…))`.

**Values.** `w := 60` is worked out while elaborating; a long one runs over several lines inside
brackets, `eps := (a + b` then `- c) / d` (0.262). A value may read others written anywhere in
its body or an enclosing one; one defined in terms of itself is E041. A dimension reads names and
defines none: write `w := 60`, then `a distance(w) b`; its callout reads `w`, and typing over it
edits `w`'s line.

**Limits** (#1898). `w := 20mm +/- 0.1mm` is 20 mm, good to 0.1 mm either way; uneven limits are a
pair, lower first, `bore := 25mm +/- (0mm, 0.021mm)`. The drawing is drawn at 20 mm, exactly as
without them. `+/-` is looser than `+` (`a + 2mm +/- 0.1mm` is all of `a + 2mm`), and only a length
takes limits yet. The number stated may lie outside its limits (a p6 shaft, `25mm +/- (0.022mm,
0.035mm)`). **One written `+/-` is one number**: a name read twice, `a := w + 2mm` and an argument
read twice in a body all vary together, and two written `+/-` vary apart, as does a component's own
in each instance. A `when`, a count, an `if`'s condition, `fix((w, 0mm))` and a claimed dimension
take one number and refuse limits (E103, E040); a hint and a solid's size take the number stated.
Limits say nothing until a claim reads them (1.11).

**Functions of numbers** (0.283). A formula used more than once is a component defined by an
expression, and a call of it is a number, inline wherever one is written:

```sv part
component inv(a: Angle) := tan(a) * 1rad - a      // std.gears has this one
component flank(r: Length) := space_half + inv(alpha) - inv(acos(base / r))
th := flank(24mm)
t := Tooth(o, at: 90deg - flank(26mm))
```

A call means its expression written out there: it may read an unknown where the expression might
(`length(f(2mm)) l`), and makes no instance and no part. Arguments go in order or by label
(`f(1mm, y: 2mm)`) and are checked against the formals' types (E103); formals are numbers only
(E040), with defaults if you like. Any other name in the body is a number of the file the function
is written in, whatever is in scope at the call; one that is neither is E101. It may call other
functions, never itself (E041). Do not write a component of values to reuse a formula.

**Inputs and unknowns.** `param` marks a number the document takes from outside, the one kind a
host may give another value. With no value it is an **unknown** of the drawing, tying together
everything that reads it:

```sv part
param bore: Length := 50mm        // an input with a value; the type is optional
param beta: Angle hint(30deg)     // no value: an unknown, seeded; a solve writes the hint back
stroke := bore * 1.2              // a value
l angle(beta) m                   // reads the unknown
```

An unknown names its type (`Length`, `Angle` or `Scalar`). It may be read by a dimension, a
contact's place (`t == s`, 1.5) or a value over it. The tie must be affine in one unknown (`a`,
`a / 2`, `2 * a + 5`); `a * a`, `sin(a)` and two unknowns in one dimension are errors. **A name
nothing declares is E101**, so a misspelling is never a degree of freedom. `param` stands at the
top of a document (or its `preview`); a component's unknowns are the formals a call leaves unbound
(1.8). To equate two angles, prefer `l1 angle(l3, l4) l2`.

**Quantities.** A figure of a design table is typed by what it is: `component Shaft(t: Torque)`,
`param supply: Voltage := 48V`. The words are `Mass`, `Time`, `Current`, `Frequency`,
`AngularSpeed`, `Speed`, `Force`, `Torque`, `Energy`, `Power`, `Voltage`, `Resistance`, `Pressure`,
`Density`, `Flux`, `FluxDensity`, `Area`, `Volume` and `Curvature` (`1 / 30mm`). A power given for a torque is E103 at the
call; a torque and an energy are one dimension, so either is taken for the other. Write the unit
(`t: 28Nm`): a bare number is in the document's own units, where a torque is kg·mm²/s². A quantity
is given and never an unknown (E040), and it reaches a relation over its unit, `t / 1Nm`.

**Parameters that run.** `param t: Angle over (0deg, 360deg)` declares a number that runs over an
interval: neither a value nor an unknown, so it has no `:=` and no `hint(…)`, and it says what it is
(`Length`, `Angle` or `Scalar`). Its ends are numbers of that type and increase (E103 otherwise). It
is the one notion a face family's running number (`some s:`, a declared `s`, 1.14), a traced body's
formals (1.10) and the roll a reading runs over (`over t in (a, b)`, 1.15) are uses of. **A reading
over the roll reads it**: `envelope(tool over t)`, `some t: p in tool at(under: m) t` and
`meshing(f1, f2 over t)` take a declared `Angle`'s interval for their own, as `over t in (a, b)`
states one in place (a parameter of another type, or a name nothing declares, is E103).

**A component owns the number its body runs over** (0.271): `param v: Scalar over (0, 1)` among its
own statements is each instance's own (`hull.v`), so a loft is drawn where the part it makes is. A
body reads its own parameters and none of its caller's: what it reads from outside is a formal.

**A relation over a parameter holds for every value of it.** A dimension of the document's
own relations may read `t`, and the drawing is then a function of `t`: drawn at the interval's
start, and **followed** from there by continuation, one branch (a linkage's assembly mode) carried
to the end or to a **singular instant**, where the march stops and says whether the motion turns
back there or two branches cross. A four-bar driven round:

```sv
unit mm
use std
param t: Angle over (0deg, 360deg)
in std.front {
  a := point
  d := point
  b := point hint((10, 0))
  c := point hint((40, 25))              // above the ground: the assembly mode carried
  fix((0, 0)) a
  fix((40, 0)) d
  a distance(10) b
  b distance(35) c
  c distance(25) d
  crank := line(a, b)
  line(a, d) angle(t) crank              // the driver: held for every t
  bc := line(b, c)
  m := point
  m midpoint bc
}
coupler := trace(m over t)               // the coupler curve (1.10)
```

`solventc` says what each parameter drives and how far the drawing runs over it:

```text
  6 params, 6 equations, structural rank 6; DOF 0; 1 DOF over t; 3 rigid cluster(s) in the distance graph
  driven by t: L1 angle(t = 0°) crank
  t: followed from 0deg to 360deg
```

A crank that cannot turn round reports `t: followed from 0deg to 129.838deg, singular at t =
129.838deg: no drawing stands past it, the motion turns back`. The drawing must be held at the
start: a freedom left beside a parameter is a free *function* of it (`each DOF left a free function
of t`), and nothing says how it moves, so it is not followed. A value reading a parameter is E103
(a value is worked out once).

**With more than one parameter, each is followed alone**, every other held at its start, and what is
said over one says so: `t: followed from 90deg to 150deg with w held at -90deg`. A five-bar followed
to the end of `t` and to the end of `w` may stand at no place where both have run, and nothing here
reads whether it does. A claim, a limit and an interference check over `t` say the same.

**Dimensions are checked.** Two base dimensions, length and angle. `*` and `/` derive, `+` and `-`
demand agreement, and the result is checked against its slot: `a distance(45deg) b` is an error, and
so are `fix(y == 45deg) p` and `hint((45deg, 0))`, a coordinate and a radius being lengths. A
bare number is dimensionless and a *context* may accept it — `distance(80)` is a length because
the slot says so, `sin(30)` reads degrees — but a context does not speak for a second operand:
`90 / N + ivp` adds a plain number to an angle and is refused; write `90deg / N + ivp`.

```sv part
unit mm                             // the document's unit
phi := 20deg
ivp := tan(phi) * 1rad - phi        // inv φ = tan φ − φ holds only in radians, and says so

a distance(80mm) b
c distance(1' 6 3/16") d            // one literal: spaces separate the parts, as in 3 1/2
```

- **Without a `unit` line** the document is in millimetres, exactly as under `unit mm`: a suffix
  converts (`2in` is 50.8) and a geometry read is a length. The line is only written back where
  the document had one.
- **A part's file is in its own unit** (0.383): its plain numbers are in the unit its `unit` line
  names (one in its `preview` counts where it is the only one), or in millimetres, whatever the
  drawing using it is in. `bore: Length := 10` of a file in millimetres is 10 mm in a drawing in
  inches; `Bar(w: 2)` written there is 2 in, a number being in the unit of the file it is written
  in. A plain number read from a file in another unit is a count or a ratio and never a length:
  `distance(2 * dims.bore)` is refused (E103), naming the number, until one of the two has its
  unit, `bore := 10mm`. `std` files that name no unit take their caller's.
- A name takes its dimension from its value's unit, not its use: `w := 80` used as a length does
  not make `w` a length; `w := 80mm` does, as does a formal declared `Length`.
- `3/16"` is three sixteenths of an inch: a whole number over a whole number, written tight with
  a unit straight after, is one literal (`1/2deg`, `1' 1/2"`). Across a space, `3 / 16"` is the
  division it looks like, three over a length.
- `pi` is dimensionless; `tau` and `turn` are one full turn; radians are written `* 1rad`.
- **A design table's figures carry units too**: mass, time and current are bases beside length
  and angle, and derive the rest — `kg g s ms A mA Hz kHz rpm N kN Nm J W kW V mV kV ohm Pa kPa
  MPa GPa Wb mWb T mT`, and a build in feet and inches has its own: `lb lbf kip ftlbf inlbf psi ksi
  psf mph kph` (#940; a foot-pound is one word, `ftlbf`). They are for values: no slot takes one, so a figure reaches a constraint
  divided by its unit (`torque / 1Nm`). There is no `h` or `min`. `rpm` is an angle over a time:

  ```sv part
  power := 745.7W
  omega := 255rpm
  torque := power / (omega / 1rad)    // a torque: torque / 1Nm is 27.9
  amps := power / (48V * 0.86)        // amps + torque is refused
  freq := 46 / 2 * omega / turn       // 97.8Hz
  claim torque >= 20Nm                // judged before the solve (1.11)
  ```

  `solventc --where torque` reads it back in its unit, `torque = 27.9251 N·m`: a figure in SI,
  a length or an area in the document's unit, an angle in degrees (`255rpm` is `1530 deg/s`),
  whatever the document's lengths are in.
- **There is no string literal**: `"` is the inch mark, and a word argument is bare (`at: start`).
- A value, input, formal or index named after a built-in (`tau`, `pi`, `min`, …) does not shadow
  it and ends up with two values: W112. Rename it.

**Measurements of the solved drawing** — `length(l)`, `radius(c)`, `distance(a, b)`,
`angle(l1, l2)` (0–180°) — are **E107** in a number: the number is needed before there is a solve.
A block's count and a `when`'s condition are the exceptions (1.7, 0.289, 0.290).
A frame's ratio is stated from the document's own numbers (`ratio: -wheel_pitch / pinion_pitch`,
1.15), not measured off the drawing.

### 1.7 Chains and repetition

A chain writes a run of elements and the relations between them on one line.

```text
CHAIN  ::= LINK (JOINT LINK)* ['->' INFIX* 'close']
LINK   ::= PREFIX* DECL | REF
PREFIX ::= a one-operand constraint word         radius(..), length(..)
         | a relation word of one operand, defined in the file or imported (1.9)
                                                 horizontal, vertical
         | step(u: E, dv: E, from: P)            where a line's end stands (below)
JOINT  ::= '->' INFIX*  |  INFIX+               the marker once, before the words
         | '->' ROUND                            a corner rounded (below)
INFIX  ::= tangent | equal | any two-operand constraint word
         | a relation word of two operands, defined in the file or imported (1.9)
ROUND  ::= round(r: E)  |  '(' NAME ':=' round(r: E) ')'
```

**`->` states that two links share a boundary point; nothing else does.** Threading runs left to
right (`p1 -> p2` on a line, `start -> end` counter-clockwise on an arc).

- `->` alone is a plain corner; `-> tangent` is a corner the walk **runs on** through: it leaves one
  link in the direction it enters the next (0.273), between a line and an arc or between two arcs,
  whatever the hints say. A walk that doubles back there, a cusp, is written as a plain corner with
  the tangency beside it, `k1 -> k2` and `k1 tangent(at: P) k2`, which holds either way (of two
  arcs `k1 tangent(at: end) k2` says the same at the first one's end, 0.337).
  A side shorter than the rounds at its ends is met by looping them, each through 270°: true to
  every statement, seldom what is meant, and said (**W123**) at each round the outline crosses at.
- The shared point may be named by either side (or both, agreeing) or by neither, and then the
  chain mints it: `(l1 := line) -> (l2 := line)` is two lines and three points.
- A joint may state several relations, `A -> equal angle(30deg) B`, the marker on either side.
- A word without a marker relates without welding: `(l1 := line(a, b)) perpendicular
  (l2 := line(c, d))` is two separate lines at a right angle.
- **Elements declared elsewhere meet the same way**: `l1 := line`, `l2 := line`, `l1 -> l2` is
  `(l1 := line) -> (l2 := line)`, three points and one shared, wherever the declarations stand;
  `a -> b -> c -> close` seals a loop of names and `l1 -> tangent k` is tangent at the corner. A
  point either declaration names is the corner; two different ones are E040. A side declared in the
  chain may still say where: `(t := line(p3, k.start)) -> tangent k`.
- `-> close` seals the loop back to the first link. Links may be anonymous:
  `line -> tangent arc -> tangent line` is a whole contour with no names, `arc -> tangent
  arc(sense: cw)` turns one way and then the other, and an anonymous link
  may stand in parentheses as a named one does, `(line(a, b)) -> round(r: 4mm) (line(b, c))`
  (0.219).
- **A relation word of your own, or an imported one, stands where the language's do** (0.408):
  `hz (l := line(a, b)) -> sq (k := line)` with `hz l := …` and `a sq b := …` defined in the file,
  `l -> turned(theta: 90deg) (k := line)` under `use std.place (turned)`. A word defined both ways
  goes with the link it stands before, as `vertical` does. `-> tangent` alone finds the corner by
  itself: a word whose body says `a tangent b` says the tangency its body states.
- With no `->`, a bare element keyword is a name (0.239): `p distance(r) axis` relates `p` to the
  formal `axis`, and is E101 where nothing is called so. Write `a equal line()` to declare one there.
- `equal` is polymorphic (length or radius); `a equal b equal c` is two statements.
- `profile := … -> close` names the traversal, which a solid can sweep (1.14); its edges keep
  their own names. Every joint in a named chain carries `->`.

**A corner round is a joint.** `A -> round(r: R) B`, `A` and `B` lines or arcs written meeting
at a corner, rounds that corner with an arc of radius `R` tangent to both — the arc it mints, its
two tangencies and its branch all said by the one word. Name the arc where it stands,
`-> (k := round(r: 2mm))`, to list it in a face or dimension it; unnamed, it is still an edge of a
named chain.

- **The corner stays, as construction.** The point the two lines were written meeting at is the
  *virtual corner*: kept on both lines, dimensioned like any point. Each line now ends at a point
  of its own, where the arc touches it: `A.p2` is `k.start`, `B.p1` is `k.end`. So a `step(…)` before a
  round says where the round starts, not where the corner is: a corner a drawing gives the place of
  is a point, `line(p, corner) -> round(r: R) line(corner, q)`.
- **The walk chooses the branch; no seed does.** The arc lies inside the corner, on the side the
  walk turns toward there — counter-clockwise at a corner it turns left at (convex, for a
  counter-clockwise outline), clockwise at one it turns right at (concave). Of the four circles
  tangent to both lines that is the only root (three stated orientations hold it there).
  The corner turns the way its two sides meet there in the solved figure (0.333): one your
  ordinates or dimensions place needs no hint, and where they leave both turns open a hint chooses.
- **Seeds come from the corner.** The tangency points start `R / tan(θ/2)` from the corner along
  each line, the centre `R / sin(θ/2)` along the bisector, so a rounded outline is written as its
  corners: hold those, dimension them or hint them, and nothing else.
- A trailing `-> round(…)` at a `cycle`'s or a `ring`'s `}` rounds the corner the next copy is
  entered by (a `repeat`'s first copy has none: E040). `-> round(r: R) close` rounds the corner
  that closes a loop.
- **A side may be an arc** (0.224), declared in the chain: `(jamb := line(s, c)) -> (k :=
  round(r: 12)) (arch := arc(center: o, start: c, end: d))`. The round is the one inside the
  corner as before — inside the arc's circle where the walk turns toward its centre, outside where
  it turns away — and the corner `c` stays on the jamb and on the arch's circle; the arch now
  runs from `k.end` (`arch.start`). An arc walks from its `start:`, so one turning clockwise is
  written `sense: cw` with its ends in walking order. `rust/examples/arched_window.sv` is a
  window whose jambs are rounded into an R97.5 arch so.
- A round that does not fit is said by name after the solve: `` `k` (r 9mm) runs past `up`'s far
  end; it fits up to r 6mm``, two rounds whose setbacks overlap on one side, a corner its sides run
  straight through (E040 where it is drawn so), and a round larger than a corner an arc turns
  toward can hold: `` `k` (r 17mm) is more than the corner of `flat` and `bowl` holds: `bowl`
  turns toward it there; it fits up to r 16mm``.

```sv part
in std.front {
  ring 4 about hub {                                  // a star handle's four arms
    tip := point hint((40, 0))
    notch := point hint((7, 7))
    hub distance(10) notch
    hub distance(40) tip
    line(notch, tip) equal line(notch, next.tip)
    (side := line(tip, notch)) -> (fillet := round(r: 3))
      (next_side := line(notch, next.tip)) -> (tip_round := round(r: 4))
  }
}
```

Refused: a round beside an arc declared apart from the chain (declare it in the chain: the round
names its ends), beside a circle or anything else with no ends, its corner named differently by
the two sides (an arc written to be walked from its end among them), a corner named while a side
is declared elsewhere (its end is its own point, the arc's), another word at the round's joint. A bare `A round(r) B`, no marker, is still `std.rounds`'
round of the edges where two solids' faces meet (1.14).

**A step says where a line's end stands, one number per run.** `step(…)` before a line, or before
a chain's link, gives the end's ordinates by label: `du`, `dv` from the line's start, `u`, `v` from
the frame's origin. **What it does not name is kept**, so `step(u: s)` is a run along `u` to the
station `s`, level with where it began, and `step(dv: h)` a rise of `h`. One step may mix them,
`step(u: s, dv: b)`. The frame is the view the line is drawn in (its `in` block), or `from: P`, a
plane. Each number is a dimension, drawn and edited where it is written; a literal zero (`v: 0mm`,
back onto the axis) is a level and states no number. The edge that closes a loop takes no step:
it is whatever the others leave. A turned part's section, every number a radius from the axis or
a height from the base:

```sv
unit mm
use std
in std.front {
  profile := step(u: 32mm) (ab := line) -> step(v: 6mm) (bc := line) ->
             step(u: 15mm) (cd := line) -> step(dv: 10mm) (de := line) ->
             step(u: 8mm) (ef := line) -> step(v: 0mm) (fa := line) -> close
}
```

That is twelve rows for six corners, DOF 0, with no point declared and no `hint` written: **a
corner a step places starts where the walk puts it**, so its seed follows its numbers. The walk
goes on through a fillet — `-> round(r: 5mm) step(u: 60mm) (cd := line)`, or `-> tangent
radius(5mm) (f := arc(sense: cw)) -> tangent step(…) …` for a right turn — the runs either side
ending where it touches them. Steps
`from:` axes turned in the view (`tilted.axes`, 1.12) are walked along them the same way. A step from a
frame not drawn in the view, or over an unknown, leaves its corner where it was minted. A prefix word
goes outside a named link, `step(u: s) (ab := line)`. Refused: no ordinate (E040), `u` with `du`
(E040), an unlabelled number (E004), no frame (E040). `rust/examples/solid_flange.sv` and the hub
motor's cover are written so.

**Repetition.** `repeat N { … }` makes N unrelated copies; `cycle N { … }` makes N copies that
close, with `next` and `prev` in scope. `as i` binds the index; copies are reached as `p[0]`.

**A count may measure the drawing** (0.289), so it follows geometry nothing states a number for:

```sv part
repeat ceil(length(rafter) / 7in) as i {    // siding courses 7in apart up a slope
  c := point hint((i * 6in, i * 3in))
  c in rafter
  eave distance(i * 7in, along: rafter) c
}
```

Write what happens at the end: `floor` for whole spacings only, `ceil` for a last cut piece, `+ 1`
for one at each end. The drawing is solved, the count read, and the copies made, so measure what the
copies do not move: a count that comes out otherwise with them is E107. A count within the solve's
tolerance of a whole number is that number. It names lines, arcs, circles and points in scope, a
component's formals among them, but not a copy by its index (`length(post[2])`): walk a list or a
chain (`repeat e in posts { repeat ceil(length(e) / 7in) … }`).

**A block may end mid-joint.** A trailing joint before `}` threads onto the next copy's first link:
a `cycle` wraps, closing the loop with no `close`; a `repeat` leaves its last joint unstated, so
`repeat N { line -> angle(a) }` is an open polyline. `cycle 4 { (s := line) -> perpendicular equal
}` is a square but for size and pose (2.7).

**A `when` may measure the drawing too** (0.290): `when length(rafter) > 144in { … }` is decided once
the drawing is solved without the block, and is E107 where the block itself turns it.

**A block made or not.** `when COND { … }` makes its body once where the condition holds and not
at all where it does not, decided over the numbers in scope before the solve: comparisons (`<`,
`<=`, `>`, `>=`, `==`, `!=`) of two numbers of one dimension — `relief > 0mm`, never `relief > 0`
(E103) — joined by `and`, `or` and `not`. Two drawn things compare by **identity**: `a != b`
holds where the names stand for different things (a formal is what its call gave), and `c in B`
where `c` is one of the faces `B` names (1.14); `a meets b` where two faces of a solid share an
edge or a corner, read where the drawing solves: a pair read apart where it is seeded that the
solve brings together is read again there, so a circle left to `radius(r)` or a part placed by a
mate rounds as it would seeded where it stands; `f parallel l` where face `f` runs along direction
`l` at every point (a plane holding it, a cylinder about it, a prism's side swept along it) and
`f perpendicular l` where it is a plane square to it — `l` an axis (`std.z`, a frame's own in a
component), a line or a frame's axis — read where the drawing solves too (a fitted face, which its
kind does not say of, is E103) (0.204). A long condition runs onto the next line inside a
parenthesis, or where a line ends in `and`, `or` or `not` or the next opens with `and` or `or`
(0.219): `when d > 0mm` then, indented below, `and n == 2 { … }`.
There is no copy: what the body declares keeps
its own name (`q`, `t.tip`, never `q[0]`), and is undefined where the block is not made. Refused:
an unknown of the drawing in the condition (E040), a number against something drawn (E103), an
index, a trailing joint. `when` is the one conditional of statements: write a switch as `when
flag == 1 { … }`, never `repeat flag { … }`, and two as `when a == 1 and b == 1`; a number that
differs by case is one statement, `if(flag == 1, 3mm, 5mm)` (1.6).

```sv
unit mm
use std

relief := 0.2mm

in std.front {
  a := point
  when relief > 0mm {
    q := point hint((8, 3))
    a distance(10mm) q
  }
}
```

**A ring is a cycle whose copies are turns.** `ring N about C { … }` makes N copies, each the first
(the *representative*) turned `k · 360°/N` about `C`: a point (counter-clockwise in its view, the
body drawn in that view) or an axis whose direction is held (the body in space). Only the
representative is solved for — the copies own no unknowns and their relations are not stated
again — so a regular polygon is one vertex, one radius, one edge (`std.shapes.Polygon`), a gear one
tooth (`gear.sv`), and no `cos`/`sin` places a copy. The ring's own turn is gauged from outside:

```sv
use std
use std.place (horizontal)

in std.front {
  hub := point
  ring 3 about hub {
    tip := point hint((10, 1))
    hub distance(10) tip
    chord := line(tip, next.tip)
  }
  hub horizontal tip[0]
}
```

A copy is an entity like any other: `tip[2]` may be dimensioned, dragged or made an edge, and a
relation on it moves the representative. Refused: reading the index in the body (E015); reaching
from inside to anything the turn would move — outside geometry but the centre, a value, a seed's
place — or to a copy by index rather than `next`/`prev` (E021); a ring in a ring (E022); a plane,
axis or motion declared in it, a point outside its view, or a hold on a copy (E023).

**A copy in a copy has an index of each block** (0.322), the outer one first, whether the blocks are
`repeat`, `cycle` or `ring`; a `when` adds none. One index alone is refused (E101), listing the names:

```sv
unit mm
use std
in std.front {
  repeat 2 as i {
    repeat 3 as j {
      p := point
      fix((20 * i, 10 * j)) p
    }
  }
  diagonal := line(p[0][0], p[1][2])
}
```

**A ring places instances** (0.177). An instance declared in a ring stands in its copy's frame —
the representative's turned `k · 360°/N` about `C` — so its body's relations may read its own
`std.*` (`c right_of(d: 20mm) std.origin`), which the turn carries with each copy; a declaration
built on a datum (`line(std.origin, c)`) is the same line in every copy and stays E021 unless the
datum is the centre. Every copy of a closed instance is one binding (1.8): the hub motor's 46
magnets are one magnet evaluated, its copies placed, and a pattern of them is still a `repeat`
over the copies' solids:

```sv part
in f.o.plane {
  ring poles about f.o {
    m := Magnet(theta: theta)
  }
}
magnets := solid(m[0].body)
repeat poles - 1 as i {
  m[i + 1].body union magnets
}
```

**A named chain in a block is a loop in every copy**: `tri[1]` below is copy 1's outline, a section
like any other (1.14), in a `ring`'s copies as in a `repeat`'s or a `cycle`'s. Name the chain and
sweep `tri[i]`; do not list its edges copy by copy (`face(ab[i], bc[i], ca[i])`). The walls keep
the links' own names, `t0.ab`, with no index:

```sv
unit mm
use std
use std.place (horizontal)
use std.solids
use std.solids (union)
in std.front {
  o := point
  fix((0, 0)) o
  ring 3 about o {
    a := point hint((10, -1))
    b := point hint((10, 1))
    c := point hint((12, 0))
    o distance(10) a
    o distance(10) b
    o distance(12) c
    a distance(2) b
    tri := (ab := line(a, b)) -> (bc := line(b, c)) -> equal
           (ca := line(c, a)) -> close
  }
  o horizontal c[0]
  t0 := solid(std.solids.Prism(tri[0], from: 0mm, to: 2mm))
  repeat 2 as i {
    tooth := solid(std.solids.Prism(tri[i + 1], from: 0mm, to: 2mm))
    tooth union t0
  }
}
```

**Repetition over a chain.** `repeat e in CHAIN { … }` makes one copy per link of a named chain, in
walk order, `e` that copy's edge — an operand, a field (`e.p1`), an argument. The chain may be open
or closed and reached through an instance or group (`refs.pinion.profile`); `cycle e in CHAIN`
closes and is refused on an open chain. A hole at every edge's midpoint, sized by index:

```sv
unit mm
use std
use std.place (horizontal, vertical)
in std.front {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 40))
  d := point hint((0, 40))
  fix((0, 0)) a
  outline := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
  horizontal ab
  vertical bc
  horizontal cd
  vertical da
  length(60) ab
  length(40) bc

  repeat e in outline as i {
    m := point
    m midpoint e
    hole := circle(center: m) hint(r: 3)
    radius(2mm + i * 1mm) hole
  }
}
```

Saved as `holes.sv`, `solventc holes.sv --where 'hole[2]'` reads one copy's (copy 2 is edge `cd`):

```text
holes.sv: solved
  18 params, 18 equations, structural rank 18; DOF 0; 5 components: DOF 0, 0, 0, 0, 0; 2 rigid cluster(s) in the distance graph
  hole[2].center.x = 30
  hole[2].center.y = 40
  hole[2].r = 4
```

**Repetition over a list.** A pattern that stands on no grid is said as the places it is at. A
list is values in order, in brackets — each item a number, a vector or a group in braces — and
`repeat h in LIST { … }` makes a copy per item, `h` that copy's item: a number read as `h`, or a
group of numbers read by member (`h.x`, `h.y`) and handed on whole (`Hole(h)`). The list may be
written in place (`repeat d in [2mm, 3mm] { … }`); `as i` is the index as before, and `cycle h in
LIST` closes. A list may have no items (`pins := []`), and a block over it makes no copies: a part
shared by many walls is given each wall's list, and some have none. A list is a group whose members
are its items by place, so it may be a group's member (`board := {holes: [...]}`, read as
`board.holes`), imported (`use boards (uno_holes)`) and read in a definition's body as the file's
constants are. A list may instead name what is drawn —
`repeat e in [box.near, box.far] { e round(r: 2mm) box.bc }`, or `ends := [box.near, box.far]` and
`repeat e in ends`, makes a copy per face, `e` that copy's face — but not both: its items are all
values or all names. An Uno's four mounting
holes:

```sv
unit mm
use std
use std.place (coords)

top_y := 48.26mm
uno_holes := [(-13.97mm, 0mm), (-12.7mm, top_y), (38.1mm, 5.08mm), (38.1mm, 33.02mm)]

in std.top {
  repeat h in uno_holes {
    c := point
    c coords(du: h.x, dv: h.y) std.top
    hole := radius(1.6mm) circle(center: c)
  }
}
```

Where the item is a vector and the place is the plane's own coordinates, the point is held at it
whole — `repeat q in uno_holes { c := fix(q) point }` — and the row of points then stands by its
name wherever a list of names does, so a curve's or a face's points are written once, as places:

```sv
unit mm
use std

in std.front {
  repeat q in [(0mm, 0mm), (10mm, 0mm), (12mm, 8mm), (6mm, 12mm), (0mm, 8mm)] {
    p := fix(q) point
  }
  crown := spline(p)              // over p[0] … p[4], in order
  f := face(crown, -> close)
}
```

A block's curves make a sheet the same way (`side := spline(waterline)`), and its instances' members
too (`spline(a.s)` for `a[0].s`, `a[1].s`, …). One copy is `p[2]`, one worked out `p[i + 1]`.

Refused: an item that is no value (E103, at the item), a group of labelled members run over as a
list (E103), a body declaration named as the item (E001), a labelled item or a `hint` in a list (a
syntax error). A `ring` runs over no list.

**A face's walk, and walks in step.** `repeat e in f` runs over a face's edges in walk
order — a chain it is made of, the edges it names, or for a face of corners (`face(a, b, c, ->
close)`) the straight run from each corner to the next, `e.p1` the corner it leaves. `cycle (ea,
eb) in (a, b)` runs two walks (chains or faces) together, link `k` of each in copy `k`; the walks
must be as long. And a face may be made of a block's copies, `face(side)` for `side[0]`,
`side[1]`, …, its count the block's, never written:

```sv
unit mm
use std
use std.place (coords)
in std.front {
  cycle 6 as i {
    p := point
    p coords(du: 10mm * cos(60deg * i), dv: 10mm * sin(60deg * i)) std.front
    side := line(p, next.p)
  }
  hex := face(side)
}
```

A block's copies are one statement however many there are, so no seed says where one of them stands.
**What a drag moves is written back where one place in the source draws it, and only there**: a
copy may be dragged, the drawing stays as it was left, and the release says what reading the
document again will not put back, and why (`` `p` is one statement of 6 copies: where it was
dragged is not kept ``). A copy held to what is written comes back with it, and nothing is said.

### 1.8 Components and groups

```sv part
component Rung(a: point, len: Length) gives (b: point, e: line) {
  b := point hint((a.x + len, a.y))   // reached from outside as t0.b, since it is given
  e := line(a, b)
  horizontal e
  a distance(len, along: u) b
}
t0 := Rung(l0, len: 50) in std.front
```

- **Formals** are an entity kind (`point`, `line`, `circle`, `arc`, `plane`, …), a number type
  (`Length`, `Angle`, `Int`, `Scalar`, `Side`, or a quantity: `Torque`, `Force`, `Power`,
  `Pressure`, `Mass`, `Area`, …, 1.6), a `group` or an interface (below), a `set`
  (1.13), or a `path`: a line,
  an arc, a circle, a spline or a curve, whose words are settled by what the call gives it
  (`m in g`, `g tangent(at: m) l`); given anything else, E103 at the argument.  A face
  family's station may also be given a named open chain for a `path`, which it runs over link by
  link (the face family, below).
- **Passing an entity is aliasing**: formal and actual are one entity, so a boundary costs nothing.
  That is the one way to give an entity another name: `O := std.origin` is E103, since `:=` names a
  value or what it declares; so are `side := part.block.r`, a face, and `skin := part.block`, a body
  reached through another. A face's long path is shortened by a set of faces,
  `side := { a | a in part.block.r.faces }`, which a round or a chamfer takes as it takes the path.
- **Entities by position, numbers by label**: `Rung(l0, len: 50)`, never `Rung(l0, 50)`,
  and nothing positional after a label. Either mistake is **E004** at the argument.
- **An unbound numeric formal is an unknown** named under the instance (`c.theta`): a mechanism is
  drawn with its crank free so (2.10). Seed one in its place: `Crank(o, datum, theta: hint(30deg))`.
- **An instance's numbers are read by its name where its component gives them** (below): a numeric
  formal, bound or not, is `inst.formal` — `p distance(ball.r) ball.center` — and travels with an
  instance passed as a `group`. So is a number its body defines: `shield.top` is `Shield`'s
  `top := u.pcb_t + …` worked out from what that call gave it, in a definition
  (`shield_z := uno_z + shield.top`), a dimension or another call, written anywhere in the body;
  a path reaches through an instance the body writes and gives (`st.base.top`, `base` given under an
  interface with a `top`). Those travel with an instance
  passed on too: `Rail(post)` reads `post.top`. Write the formula once, in
  the component, and read it: a copy outside is a second formula to drift.
- **Scope is closed.** A body sees only its formals and its own declarations: geometry and the
  document's unknowns must be passed in. Component definitions and built-in functions remain
  callable. Repetition blocks share the enclosing scope.
- **A body's standard datums are its frame's**: `std.front`, `std.top`, `std.side`, `std.up`,
  `std.x`, `std.y`, `std.z`, `std.back` and `std.origin` in a body name the datums of the frame the
  instance stands in — so a body says `in std.side { … }` itself and is handed no view (1.12).
- **A body reads its file's constants**: the values its file states at the top and those of the
  modules the file `use`s (`engine.dims.L`, or `L` with `use engine.dims (L)`), with nothing passed
  at the call. A number a parent should be able to vary or solve for — a crank's angle, a ratio — is
  a formal; a number the part's design fixes is a constant. A `param` with no value is an unknown,
  never a constant (E103 in a body). The same holds in a relation word's body, and in a body a
  `trace` runs.
- **What an instance makes is read by dotted name where its component `gives` it** (`t0.e`,
  `five.s[0].p1`; below), and by no one outside where it does not. `construction` marks purpose,
  independently: shown in the editor, hidden on sheets unless styled. A `construction` solid is never a part: say it of a cutter, or of the solid
  you cut with where the part of that shape is to be exported too. `private` is gone
  (0.417): nothing was left for it to say.

- **A component may call itself**, directly or through others, when a `when` over the numbers it
  is given ends it (1.7): each level is an instance named under the last (`d.s.s.m`). A call given
  the numbers its own expansion was given never ends and is **E003**, as is nesting past 32 levels
  (`when` and blocks count). Recursion is for what is defined by itself — a subdivision; a run of
  alike copies is a `repeat`.

```sv
component Acute(a: point, b: point, c: point, l: Length, n: Int) {   // Penrose's half rhombs
  when n == 0 {
    line(a, b)
    line(a, c)
  }
  when n > 0 {
    phi := (1 + sqrt(5)) / 2
    p := point hint(at: a, toward: b, by: 1 / phi)
    a distance(l / phi) p
    c distance(l / phi) p
    x := Acute(c, p, b, l: l / phi, n: n - 1)
    y := Obtuse(p, c, a, s: l / phi, n: n - 1)                     // which calls Acute again
  }
}
```

A reusable pattern hiding its layout (`use hardware` provides this; see `solid_flange.sv`):

```sv
component BoltPattern(body: solid, center: point, ref: line,
                      n: Int, pitch_r: Length, hole_r: Length, phase: Angle)
    gives (hole: circle) {
  construction layout := std.shapes.Polygon(center, ref, n: n, r: pitch_r, phase: phase)
  repeat n as i {
    hole := radius(hole_r) circle(center: layout.v[i])
    drill := solid(std.solids.Through(face(hole)))
    drill cut body
  }
}
```

Callers can name `pattern.hole[0]` but not `pattern.layout` or `pattern.drill[0]`. A component may
contribute a `cut` to a body it was handed: the feature owns the void it cuts.

**Groups** bundle values and geometry into one argument, written in braces after `:=`, across lines
if need be, nested by name or in place:

```sv
unit mm
use std
use std.place (horizontal)

sizes := {length: 20mm}
layout := {front: std.front, origin: std.origin}
component Bar(layout: group, dims: group) {
  in layout.front {
    tip := point hint((layout.origin.x + dims.length, layout.origin.y))
    ax := line(layout.origin, tip)
    horizontal ax
  }
  length(dims.length) ax
}
bar := Bar(layout, dims: sizes)

design := {
  bar: {front: std.front, origin: std.origin},
  pin: {length: sizes.length / 2},
}
```

Numeric members keep their units; geometry members alias and add no solver state. An instance may
be passed as a group, exposing its geometry, the numbers its call gave it and those its body
defines (0.281), and so may meet an interface that asks for one. A group formal must be
supplied, and a missing member is an error. A traced component (1.10) needs fixed scalar or entity
formals, so pass members individually there.

A group is a value. `small := sizes` names the same group (`small.length` reads `sizes.length`),
and so does a module's by its path, `hd := engine.dims.handle`. A group may be written where a
group formal takes it, its members read where the call is — `Bar(layout, dims: {length: s.length
+ 2 * o})` — so a group passed once needs no name. And what a body reads it hands on: a component
reads its file's constants (above), and a group of numbers among them is a group argument there
too, `d := Disc(sizes)`. A group naming the file's geometry is the file's drawing, out of the
body's reach; take it as a formal.

**Interfaces** name a group's shape. Written at the top of a file, as a component is, each
member as a formal is, separated by commas or line breaks; a member may be typed by another
interface:

```sv
interface Size { length: Length }
interface Layout {
  origin: point
  size: Size
}
component Bar(layout: Layout) {
  tip := point hint((layout.origin.x + layout.size.length, layout.origin.y))
  layout.origin distance(layout.size.length) tip
}
```

A formal typed by one (`layout: Layout`) is a group formal the call must give **every member, of
its type** — a number of the member's dimension, an entity of its kind, a set, a group of the
nested shape — or **E103** at the argument; whatever else the group or instance carries is
allowed, and nothing says it is a `Layout` but having the members. The formal is a group of its
own **holding only what the interface declares**: `layout.width` is **E101** where it is read, as
is handing it on (`Pin(layout.width)`), and `layout` handed on whole holds no more, whatever the
formal it is handed to. A module exports
its interfaces as it does its components (`spiral.Gear`, `use spiral (Gear)`). The spiral bevel's
steps read one another so (`gear: Gear, trace: Trace` in `spiral_bevel/hypoid.sv`). A member
typed `solid` is the solid whole: `g.body.top`, a face by a path past it, is **E101**. Ask for
the face as a member of its own, typed `face`.

**A component says what it gives** (0.415), after its formals, each name with its type as an
interface's member is written:

```sv
interface Seat { seat: face, axis: line }
component Stud(r: Length, l: Length) gives (body: solid, foot: Seat, l: Length) {
  in std.front {
    o := point
    w := point
    t := point
    c := point
    base := line(o, w)
    side := line(w, t)
    top := line(t, c)
    rise := line(c, o)
  }
  o coincident std.origin
  level(v) base
  level(u) side
  level(v) top
  level(u) rise
  o distance(r) w
  o distance(l) c
  section := face(base, side, top, rise)
  body := solid(std.solids.Revolution(section, about: rise))
  foot := {seat: body.base, axis: rise}
}
```

From outside, an instance has **those names and its own frame (`stud.std`), and no other**:
`stud.section`, `stud.r` and a part of a part are **E101**, and `stud.foot` has `seat` and `axis` and no
more wherever it is handed on. **A component with no `gives` gives nothing but its frame** (0.417).
Each name is one the body defines or one of the formals, and is held to the text whether or not
anything draws the component (E101, E103). Its own body, a report and a drawing read all of it, and so
does the `preview` of the file that defines it (0.416, 1.9): claims about a part's insides go there.
Give the faces, axes and numbers a neighbour joins to, and keep the sketch they came from.

- **A set of faces** is given as a `face`, and a point traced over two numbers as a `surface`.
- **Of a `repeat`**, each copy is given: `gives (hole: circle)`, read `pattern.hole[2]`.
- **Under a `when`**, geometry or a group is given if every instance drawn makes it (E103 at the clause
  where one does not); several cases may each make the name. A number worked out in a block has no value
  outside it (E103): work it out beside the block.
- **A solid is given whole**, past a formal typed `solid` too: `b.faces`, `boundary(b)` and nothing by
  name. A component that rounds an edge or draws on a face takes `face` formals, or a group of them.
- **A set family** says it before its `:=`: `component Rod(about: line, r: Length) gives (about: line,
  r: Length) := { p | … }`. Its boundary and its faces are the set's own.

**Derive, don't restate**: keep a few design inputs and derive the rest, so changing one carries
its dependents (the V-twin derives its cylinder, pockets and grooves from bore, throw and wall).

**Every definition is a function of what it is given** (0.176): its arguments, and the frame its
instance stands in. The elaborator holds every braced definition to it, over each drawn instance:
- its own rows place everything it makes, or **E108** names what they leave free;
- it states nothing about its operands alone, or **E109** names the row. An arc may
  close a ring of them, or join two points held on a circle: what it repeats is no fault (0.384).

The rows that put what it makes in the frame it stands in (a point's lift, a plane's axes) are its
own, and where that frame stands is an input. A freedom it leaves is a formal the call leaves
unbound (`Crank(o, d, theta: hint(30deg))`), which the parent places; a number the call leaves
unbound its own rows may also determine, as an output (`pressure_shift: hint(10deg)`). A flow's
home is its own to say, `initially`, from formals (`std.curves.Bending`). A parent may relate an
instance's outputs (`r distance(10mm) a.tip`), but such a statement is the parent's and never
completes the definition. A fact about the operands alone is a relation word (1.9), never a
definition. Choose a root with `ccw`, a `sense:` (which way an axis runs along a direction)
or a bound (1.11, held by the solve), not with a seed: `solventc --lint` names a definition,
or a figure drawn at the document's root, whose rows have another pose its stated choices admit
(W207, advice). `part Name(…) {`, which made the
promise through 0.175, is refused (E100): write `component`.

```sv
component Crank(o: point, datum: line, theta: Angle) {
  in o.plane {
    tip := point hint((20, 20))
    arm := line(o, tip)
    o distance(30mm) tip
    datum angle(theta) arm
  }
}
```

**One figure, many placements** (0.177). An instance whose only geometric input is the frame it
stands in — its formals numbers (or groups of numbers), each given a constant, its call drawn in
that frame or one of its datums — is **closed**, and its definition and arguments are its
**binding**: what it makes is that binding read in its frame. Two closed instances of one binding
are one figure placed twice, and `solventc` evaluates their solids once and places each by its
frame. A definition given entities (`Crank(o, datum, …)`) is its own binding, as before. To make
a part a pattern places, draw it about its own `std.origin` and give it numbers (1.7's ring, 1.12's
frames):

```sv part
component Magnet(theta: Angle) gives (body: solid) {                 // hub_motor/motor/rotor.sv
  in std.front {
    construction datum := line(std.origin, hint((10mm, 0mm)))
    horizontal datum
    length(10mm) datum
    construction mc := line(std.origin, hint((Rr + 2mm, 0mm)))
    length(Rr + 2mm) mc
    datum angle(theta) mc
    …
    body := solid(std.solids.Prism(face(inner, side_r, outer, side_l), from: -L / 2, to: L / 2))
  }
}
```

**A mirrored placement** (0.178). A closed instance may be placed as its mirror image: the trailer
`mirrored(front)`, `mirrored(top)` or `mirrored(side)` names one of the body's own datum planes, and
the instance is its binding reflected in that plane of the frame it stands in. Draw the part once,
as the right-hand one, and the left is the same call mirrored:

```sv part
left := motor.cover.Cover(boss_to: disc_face, boss_r: disc_r, spoke_phase: 0deg,
                          disc: 1) mirrored(front)          // hub_motor.sv: the brake side
right := motor.cover.Cover(boss_to: fw_to, boss_r: fw_r, spoke_phase: 180deg / spokes, disc: 0)
bearing_l := motor.parts.Revolved(s0: brg_in, s1: brg_out, r0: brg_id / 2,
                                  r1: brg_od / 2) mirrored(front)
```

The body is solved where it stands unmirrored — its rows, freedoms and diagnosis are the same
instance's, and it is named as written (`left.lip_bore`) — and what the instance publishes is the
image: a relation, a claim or a solid outside reads `left.clear[3]` reflected, `left.body` is the
body's solid reflected (every frame stays right-handed), and the drawing shows the image with its
dimensions. A left and a right of one binding are one figure, evaluated once. Write the trailer on
the call's last line. A mirrored instance must be closed (an entity it was given would, reflected,
no longer touch it), and is refused **E112** in a `ring`, in another mirrored body, or where its body
declares a frame or a motion. A plane or an axis of its own, and a sheet, are reflected with it where
it stands in the world (0.238); placed by mates in a frame of its own it may declare neither — draw
in the frame's own datums. `mapped(…, mirror: true)` (1.5) still mirrors one profile within a
drawing, a loft's handed section.

**A named thing mirrored** (0.238, 0.310). A thing already drawn, a point, a line, an arc, a
circle, a spline, a sheet, a solid or an instance, needs no second call:
`starboard := port mirrored(front)` is its image in the world's datum plane, over the images of its
points, with no unknown and no row of its own; both are drawn. A point `fix` holds on the mirror is
its own image, so a hull's two sides share their stem and a level's face closes there:

```sv part
port := spline(waterline)                 // a sheet over a block's curves
starboard := port mirrored(front)
```

**An instance mirrored by name is the image of what it drew** (0.310), what it was given included, so
one given points of the drawing has its other hand, which no call can make:

```sv part
left := Panel(sill, plate)                // hung between two points: no closed instance
right := left mirrored(side)              // its points, lines, arcs, circles, sheets and solids
brace := line(left.nose, right.nose)
```

`right.nose` and `right.body` are the images of `left.nose` and `left.body`, under the same names. A
solid's image is the solid as the whole document leaves it, whatever cuts it and wherever the
statement stands; a feature's image is a feature, and no part of its own. `C(…) mirrored(side)`
places one closed instance as its mirror image; `right := left mirrored(side)` draws a second thing
beside the first. Where a call is refused for what it was given, name the instance and mirror the
name.

What has no image by name (a face, a plane, a curve with a rule of its own) is E112 when it is what
is mirrored, and is not under an image's name: read `left.f` and mirror what is made of it. So are a
mirrored instance's own members, and any image written in a plane's block. A swept body's image is
its build reflected; the image of a sweep itself cuts no other body yet, so mirror the body it is
cut from.

### 1.9 Modules, relation words and previews

```sv part
use engine.dims          // engine/dims.sv beside the document or an ancestor, else the library
use std                  // the datums (1.12) and std.Turned
use std.sets             // std.sets.Sphere, std.sets.Cylinder, std.sets.Cone, … (1.13)
use hardware             // fasteners and fittings, in mm
use bracket              // bracket.step beside the document: the body it gives (1.14)
use std.place (horizontal, vertical)   // and import those two words bare
```

**The standard library** is `std` and the modules under it, each asked for by its own `use` (a
`use std.sets` brings neither `std`'s datums nor any other module; a file naming `std.front` says
`use std` as well):

| module | holds |
|---|---|
| `std` | the datums `std.front`, `std.top`, `std.side`, `std.up`, `std.x`/`y`/`z`/`back`, `std.origin` (1.12), and `std.Turned` |
| `std.place` | words: `horizontal`, `vertical`, `offset`, `right_of`, `left_of`, `above`, `below`, `coords`, `on_u`, `on_v`, `skew`, `turned`, `square`, `aligned`, `leans`, `faces`, `seats`, `stands`, `raised` |
| `std.shapes` | `CenteredRectangle`, `Ellipse`, `Polygon`, `Hex`; the word `hangs` (1.10) |
| `std.sets` | `Sphere`, `Cylinder`, `Cone`, `ConeThrough`, `HalfSpace`, `Offset` (1.13); the word `on_sphere` |
| `std.rounds` | the words `round`, `chamfer`, `shell`, `sharp`; `Rounded`, `Chamfered`, `Grown` and the sets the words make (1.14) |
| `std.panels` | `Developable`, `Development` (1.14) |
| `std.sheet` | a part cut flat and bent along lines: `Stock`, `Bend`, `Carried`; ribs pressed into it: `Bead`, `Gusset` (1.14) |
| `std.solids` | `Prism`, `Between`, `Drafted`, `Revolution`, `Through`, `Countersink`: solids as sets (1.14) |
| `std.stations` | `On`, `OnArc`, `OnSpline`, `Helix`, `OnHelix`, `Minimal`, `Frenet`, `Along`, `AlongFrenet`, `Across`, `Ruled`, `Apex`, `Affine`, `Similar`, `Twisted`; the words `scaled`, `scaled_radius` (1.14) |
| `std.curves` | curves known by how they run: `Bending`, by its curvature along its length; `Towed`, a point on a bar whose other end follows a path (1.10) |
| `std.gears` | functions of numbers (1.6): `inv(a)`, the involute function; `involute_angle(base, r)`; `transverse(phi, beta)`, a helical gear's transverse pressure angle |
| `std.motion` | the words `turns`, `screws`, `spins`, `slides`, `rolls`, `reciprocal`; `Screw` (1.15) |
| `std.ports` | how parts are joined (below): the interfaces `Seat`, `Seated`, `Flat`, `RingSeat`, `Grooved`; the words `seats_in`, `abuts`, `grooves`; `FrameOn`, `Station` |
| `std.bearings` | ISO 15 deep-groove ball bearings with their ports, for bores of 10 to 100 mm: the rows `b6800` to `b6820` (no `b6819`), `b6900` to `b6920`, `b6000` to `b6020`, `b6200` to `b6220`, `b6300` to `b6320`, `Bearing`, `Held` |
| `std.retaining` | DIN 471/472 retaining rings, normal type, with their ports: a row by the size it is for, `din471_8` to `din471_100` on a shaft and `din472_10` to `din472_100` in a bore, `Ring` |
| `std.keys` | DIN 6885-1 parallel keys with their ports, for shafts past 6 mm and up to 500: the rows `key2x2`, `key3x3`, `key4x4`, `key5x5`, `key6x6`, `key8x7`, `key10x8`, `key12x8`, `key14x9`, `key16x10`, `key18x11`, `key20x12`, `key22x14`, `key25x14`, `key28x16`, `key32x18`, `key36x20`, `key40x22`, `key45x25`, `key50x28`, `key56x32`, `key63x32`, `key70x36`, `key80x40`, `key90x45`, `key100x50`, `Key` |
| `std.splines` | ISO 4156 involute splines (side fit) with their ports: `Spline`, 30° flat root; `FormSpline`, its form one of `flat30`, `fillet30`, `fillet37_5`, `fillet45`; `Toothed`, `FormToothed` |
| `std.threads` | screw threads of ISO 68-1's basic profile, either hand, with their ports: `Thread`, ISO 262's sizes `m3` to `m64` and their fine pitches (`m10x1_25`), each with its deviations `e`, `f` and `g`, `bsa`, `pedal` |
| `std.seals` | rotary shaft lip seals (ISO 6194-1, shafts to 400 mm) with their port: `LipSeal`, `seal20x35x7` and the rest |

**The figures of `std.shapes` name their outlines.** A `CenteredRectangle` (corners `a` … `d`, edges
`ab` … `da`) and a `Hex` (corners `v[i]`, edges `e[i]`; 0.301) each give the closed chain `loop`, a
section by itself or in a `face` with holes. A `Polygon` has `v[i]` and `e[i]` too, and its outline,
whatever `n` is, is `face(poly.e)`:

```sv
unit mm
use std
use std.shapes
use std.solids
in std.top {
  o := point
  fix((0, 0)) o
  x := point
  fix((10, 0)) x
  ref := line(o, x)
  bore := radius(3.2mm) circle(center: o)
  hex := std.shapes.Hex(o, ref, af: 11.1mm, phase: 0deg)
}
nut := solid(std.solids.Prism(face(hex.loop, holes: bore), from: 0mm, to: 5.6mm))
```

**Ports: parts that say how they are joined** (0.217, `docs/ports-plan.md`). A word's operand
may be typed by an interface, `s: Seated seats_in h: Seat := { … }`: a use handing it a group
without a member the interface asks is **E103** at the operand, naming the member, and the body
reads only what the interface declares. A part declares its ports as groups of its own geometry —
a bearing's `od := {at: std.top, pocket: pocket}`, the frame it is seated by and the room it takes
— and a part that hands out a datum of its own so stands in a frame of its own, which a mate
through the port places. A joint is then a few words, and a joint of joints a component:

```sv part
right_st := std.ports.Station(bb_line, std.origin, d: case_right + end_wall / 2,
  toward: drive_side, east: std.x, host: shell)          // where it sits, in what
right_bb := std.bearings.Held(std.bearings.b6804, ring: std.retaining.din471_20,
  seat: right_st.seat, on: spindle_j)                     // seated, its ring grooved in
```

`seats_in` puts the part's frame on the seat's and cuts the room it takes from the seat's
`host`; `abuts` puts two faces against each other; `grooves` cuts a ring's groove in what it is
fitted to (`spindle_j := {host: spindle}`). A key is seated in its shaft and its way broached in
the hub by the same words: `k := std.keys.Key(std.keys.key6x6, d: 20mm, L: 25mm, through: 32mm)`,
`k.seat seats_in st.seat`, `k.way grooves bore` (`bore := {host: hub}`). So is a spline: `s := std.splines.Spline(m: 1mm,
Z: 19, d: 20mm, L: 20mm, through: 32mm, es: 0mm)`, `s.seat seats_in st.seat`, `s.way grooves bore`; and
a thread: `t := std.threads.Thread(std.threads.m20, L: 80mm, through: 40mm, hand: 1)`, with
`es: -std.threads.m20.g` for a rod cut 6g,
`t.seat seats_in st.seat`, `t.way grooves bore`; and a shaft seal, `s := std.seals.LipSeal(std.seals.seal20x35x7)`, pressed into
a housing's face by `s.seat seats_in st.seat`. `shaft_drive/drive.sv` places its seven bearings and
rings so.

A component is called by its path, `std.sets.Sphere(c, r: 5)`; a word is only ever bare, `use
std.motion (turns)`. Through spec 0.194 all of it was `std`'s (`std.Sphere`, `use std (round)`);
the old spelling is refused naming the new.

A module is a Solvent document read for its components, relation words and top-level values and
groups; its own drawing is not drawn, and neither is a parameter that runs (`param spin: Angle over
(…)`, 1.6): it is the drawing's, so a part file that declares one to scrub its own joint is used as
it stands, and nothing outside it names the parameter. **A module may be a STEP file instead**
(0.230): where `bracket.step` (or `.stp`) is found for `use bracket`, the module is the body the file
gives, named `bracket`, and each part of an assembly, `bracket.pin` (*A given body*, 1.14). Hosts look for `NAME.sv`, then
`NAME.step`, then `NAME.stp` in each directory, the document's own first, then its ancestors, then
the library. **Nothing is imported bare unless the `use` names it**: a
module's names are written by full path — `engine.parts.Rod(…)`, `engine.dims.D` — or bare where
listed in brackets. Imports are per file, not transitive, with no prelude; a relation word is only
ever bare, so a file using one imports it, and `std.front` needs the file's own `use std`.
Errors: a missing module E070; an import the module lacks E101; a name imported twice, from two
modules, over the file's own, or over a built-in word E071; two components or words of one name in
a file E071; a STEP file that gives no solid E072, at the `use`. A module's own error is
reported at the `use` that brought it in. `engine.sv` is the
worked case: a dimension module, a parts module and one module per part.

**Relation words.** A file defines a word at its top level: operands, parameters in parentheses,
`:=`, and one relation or several in braces with the geometry they need:

```sv
a horizontal b := a level(v) b                   // std.place
horizontal l := l.p1 level(v) l.p2               // std.place: the same word of a line
a above(d) b := b distance(d, along: v) a        // r above(7) q: r stands 7 above q
l1 flush(d) l2 := {                              // parallel, and d apart
  l1 parallel l2
  l2.p1 distance(d) l1
}
a apart(d) b := {                                // what the body declares, each use makes anew
  ab := line(a, b)
  length(d) ab
}
```

A word of one parameter takes it bare or labelled (`above(7)`, `above(d: 7)`); one of two or more
takes them by label (`offset(dx: 30, dy: 12)`; positional is E004, a missing or unknown label
E040, anything given a word of none E040);
a word parameter stands where a selector or direction would (`side: s`, `level(s)`), and one read
where an entity stands is given a reference (`n square(up: std.z) g`), an alias in the body as an
operand is (E101 at the argument where it names nothing). The body reads
only its operands, their members and the parameters (E101 otherwise) — among a point's members the
plane it is drawn in, `o.plane`, so a word about a point in a view needs no plane given (`f.axis
parallel o.plane.normal`; a point in space has none, E040 at the use); it may write other words and
use sets. An unknown word is E102; culprits and errors read as the word (`p horizontal q`), and a
dimension passed as a parameter draws and edits at the argument. An infix word relates its operands
to each other; that both stand on a third thing is said of each (`a in P`).

`std.place`'s words, each a pair of dimensions said as one (import by name):

```sv part
b offset(dx: 30, dy: 12) a       // b 30 right of a and 12 above it
b right_of(d: 30) a              // 30 right of a, level with it; left_of, above, below
p coords(du: 20, dv: 5) P        // 20 along P.u and 5 along P.v from P's origin
p on_u(d: 20) P                  // on P's u axis, 20 out; on_v
l skew(theta: 90deg, e: 20mm) k  // two lines crossed: the angle and the common perpendicular
l turned(theta: 180deg) k        // l the length of k, turned from it
n square(up: std.z) l            // plane n square to line l, facing the way l runs, its v the way up does
n aligned m                      // plane n's axes along plane m's: a level, a wall moved over
n leans(by: 4.5deg) m            // m turned about its own u, right handed: a raked window
n faces(turn: 30deg, lean: 4.5deg) m   // m turned about its v, then leaned about its own u
g seats(turn: 15deg, up: std.z, east: std.x) p   // instance g mated on p (1.12)
g stands(z: throw, y: std.y) p   // the same, by where its z and its y lie (1.12)
q raised(d: 12mm, along: std.z) p                // q 12 up from p, on the axis through it
```

`aligned`, `leans` and `faces` say how a plane lies and leave its place to say: `lift := fix(origin
== (5mm, 0mm, 4mm)) plane` and `lift leans(by: 4.5deg) std.side` hold it wholly, with no `hint`.
`hangs(L: 150mm) rope`, a hanging rope's length and energy (1.10), is `std.shapes`'s.

**Previews.** A component file may end with one `preview { … }` holding sample datums, values and
an instance. Opening the file (directly or via a `.svd`) adds those statements; `use` omits the
whole block, params included; its `unit` is still the file's where the file has no other (1.6).
A preview reads the components of its own file whole, whatever they give (0.416, 1.8).
Imports resolve beside the opened file, then its ancestors,
so a component file opens with the same `use` paths it has in the assembly:

```sv part
preview {
  unit mm
  in (f := frame) {
    cyl := Cylinder(fw: components.dims.fwA)
  }
  fix(dir == (1, 0, 0)) f.u
  fix(dir == (0, 1, 0)) f.v
  fix(origin == (0, 0, 0)) f
}
```

`vtwin/components/cylinder.sv` is the complete example; `vtwin/cylinder.svd` draws its views.

### 1.10 Curves

A traced curve is **a point of a component, followed as one of its numeric formals runs over an
interval**. There is no curve family: an involute, a cycloid and a leg's stride are three
components.

```text
NAME := trace(INSTANCE.POINT over FORMAL in (A, B))          a drawn instance's point
NAME := trace(Component(ARGS).POINT over FORMAL in (A, B))  an instance written in place, never drawn
```

- **Over a drawn instance**, `path := trace(leg.toe over theta in (0, 360))` is where the drawn
  leg's toe goes as `theta` runs, anchored at the drawing's pose. Leave `theta` unbound and the
  crank is the drawing's freedom (2.10).
- **Written in place**, `Involute(base, phase: a0).p over u in (…)` is anchored at the value the
  call gives the swept formal, or the interval's start.
- **Over a declared parameter**, `coupler := trace(m over t)` is where a point of the
  drawing itself goes as the drawing runs over `t` (1.6), over the parameter's interval or a
  stretch of it (`over t in (30deg, 90deg)`), ending where the drawing stops at a singular
  instant. It is a curve of the point's view; a point in space is traced in space, drawn in the
  workspace and in no view, and held to as any curve in space is (`y in(t == 90deg) path`,
  `path tangent(at: y) w`). A relation holds to a view's trace as to any curve, and a number that does not run with `t` solves through it: the
  drawing gives the leg `theta: t`, leaves its rod `h` unbound, and `path tangent ground` solves
  the rod (`stride.sv`, `jansen.sv`, `peaucellier.sv`, `dwell.sv`). What moves with `t` must
  place the traced point: a coordinate of it left free is E061, so declare the number to solve
  instead (`param l: Length`). **A relation at an instant** is stated of a point on the trace
  there: `y in(t == 90deg) path`, `swung := line(d, y)`, `ground angle(100deg) swung`
  solves the ground's length so the rocker stands at 100° when `t` is 90°, and `y in(t ==
  tc) path` over `param tc: Angle` solves the instant instead.

The point is placed one of two ways. **Computed**: `p := point(x: XEXPR, y: YEXPR)` over the
formals; such a component can only be traced (2.8). **By constraints**: any point the body places,
as a person states a curve — "the end of a taut string as it unwinds" (2.9). The body must be
square (as many equations as its own coordinates) and drawn in one plane; follow a tilted datum by
passing a reference line and measuring bearings from it. Contacts with a curve (`in`,
`tangent`, `curvature`) are exact. A whole turn that comes back is closed: a contact wraps across
its seam.

A body may be written over a run as over any other geometry: `g: path` given a line, an arc or a
spline (or `g: arc`, `g: spline`), with a point on it where the formal says, `q in(t == u)
g`. The curve moves with the run. An arc's `t` goes from the start written, whichever way it turns,
and a spline's over its knots (0 to 1 for four points, 0 to 2 for five), as on the sheet. A named
chain is several runs, so trace once over each link. A curve reads at most 16 coordinates, its
formals' and its numbers' together: a spline of seven points and one number.

A locus usually has several solutions. The body selects one by, strongest first: a **signed**
constraint (a point-to-line distance's sign chooses a winding); an orientation predicate `ccw`
(read at the anchor and carried by continuity); a seed. Where no place of its points is found that
meets the body's relations there, turned as it states, the curve traces nothing: **W121**, once
solved.

**In space.** A body whose relations do not read in one plane — ordinates along lines in space, a
point a motion carries — is a curve **in space** (`p in k`, `k tangent(at: p) l`), and a
`path` (`p in(t == 0.3) k` at its formal, a station's guide); over two formals, `S :=
trace(C(…).p over (phi in (a, b), s in (c, d)))`, a **surface** (`p in S`, and at a point
held there `tangent`, `perpendicular` for its normal, `curvature`). Write it in place, seed its
points with numbers over the formals, and give it points, lines, motions and numbers:

```sv part
component Helix(o: point, x: line, y: line, z: line, r: Length, lead: Length, u: Angle) gives (p: point) {
  p := point hint((r * cos(u), r * sin(u), lead * u / 360deg))
  o distance(r * cos(u), along: x) p
  o distance(r * sin(u), along: y) p
  o distance(lead * u / 360deg, along: z) p
}
k := trace(Helix(o, xl, yl, zl, r: 5mm, lead: 3mm).p over u in (0deg, 720deg))
```

**Rates.** A body may say how a point *moves* as the formal runs: `rate(p over s)` is
`p`'s velocity, and it stands where a direction is read — `rate(p over s) parallel tl`,
`perpendicular`, a directed `angle`, and alone before `distance(k, along: l)` for its component
along `l` (`rate(p over s) distance(1, along: tl)` is unit speed, so `s` is arc length). Never
`coincident` and never `length(…) rate(…)`. Such a body is **integrated from its home**: drawn, from
the instance as it stands on the sheet (its rate rows are no rows there, so the sheet holds what
they leave free); written in place, from the call's value of the formal (or the interval's start),
where `initially { … }` in the body says what holds there alone. The relations without a rate plus
the rate rows must fix every rate — in the plane as many rows as the body places numbers; one short
is refused naming the points it leaves free. A component handed the running formal as itself
(`Drag(o, a: a, u: u)`) rates over the caller's; the formal must be a `Scalar` or a `Length`. Any
number over it is handed on the same way: `c := Bending(o, x, k: s / A^2, s: s)`.
A point a motion carries (`X coincident(under: m, t == τ) x`, below) is a relation like any here,
in the body or in `initially`: a starting circle may be a drawn point turned about an
axis, `initially { p coincident(under: spin, t == u) s }` (`rates/geodesic_circles.sv`). A rate as a
turning member sees it is the rate of the point carried back by its turn, `X coincident(under: m,
t == -phi) x` and `rate(X over phi) …` (`rates/helical_contact.sv`; with the shafts skew,
`rates/skew_contact.sv`).

```sv part
component Clothoid(from: point, along: line, A: Length, s: Length) gives (p: point) {
  p := point
  q := point
  k := point
  tl := line(p, q)
  nl := line(p, k)
  length(10mm) tl
  length(10mm) nl
  tl angle(90deg) nl
  rate(p over s) parallel tl
  rate(p over s) distance(1, along: tl)                 // unit speed: s is arc length
  rate(q over s) distance(10mm * s / A^2, along: nl)    // the tangent turns at κ = s/A²
  initially {
    p coincident from                                   // the home: where it starts...
    along angle(0deg) tl                                // ...and which way
  }
}
in std.front {
  o := point
  x := point
  fix((0mm, 0mm)) o
  fix((10mm, 0mm)) x
  datum := line(o, x)
  cl := Clothoid(o, datum, A: 50mm, s: 0mm)
}
spiral := trace(cl.p over s in (-100mm, 100mm))
```

Two such curves are in `std.curves`. **`Bending(from, along, k: k, s: s)`** sets off from `from` the
way `along` runs and bends by the curvature `k`, to the left for a positive one: a number is a
circular arc of radius `1 / k`, a law in `s` any other bend. A clothoid is one whose `k` is linear,
so it has no word of its own. The law reads `s`, so a component of yours states it:

```sv part
component Clothoid(from: point, along: line, A: Length, s: Length) gives (p: point) {
  c := std.curves.Bending(from, along, k: s / A^2, s: s)
  p := point
  p coincident c.p
}
transition := trace(Clothoid(o, straight, A: 50mm, s: 0mm).p over s in (0mm, 80mm))
```

**`Towed(g, along, a: a, u: u)`** is a point on a bar `a` long whose other end is at `u` on the path
`g` (a line, an arc or a spline), the bar setting off the way `along` runs: over a line a tractrix,
over the path of a tractor's hitch the path of its trailer's axle.

Contacts on such a curve are exact (its tangent is the rate itself), and an unknown of the drawing
the body reads is solved through the flow: the hanging chain's pulls `c` and `v`, left unbound,
are found by its far end landing on `b` (`b in(t == 150mm) chain`). A march stops where
its rates cannot be had — `solventc` says how far each curve is integrated, or where it is refused.
The [rates](../rust/examples/rates/) series shows each idiom in a document of its own.

**A speed that reads where the point is.** In a body traced in space a dimension may read
a coordinate of a point the body declares (`p.x`, `p.y`, `p.z`) as well as the formals, the numbers
and the geometry it is written over: `rate(p over s) distance((1 + ((p.x - c.x)^2 + (p.z -
c.z)^2) / R^2) / 2, along: nl)` moves a front at `1/n`, the index `n` read at `p` — the eikonal in a
graded medium ([`fisheye_fronts.sv`](../rust/examples/rates/fisheye_fronts.sv)). The text is a
number the body places, solved and integrated with its points. Over two formals it stands in a rate
row or a relation placing a point the rates do not move, and never in `initially`. A trace in a
plane still reads only its formals and its geometry.

**Over two formals** a body in space is a surface **marched** along the first and sampled
along the second (the method of lines): `front := trace(Front(c, z1, k).p over (d in (0mm, 3mm), u
in (0deg, 180deg)))`. `initially { … }` is the Cauchy data where `d` starts, for every `u`; it may
read a curve the drawing has — `k: curve` given a spline, a curve of a held plane (a
formula, a trace, an envelope) or a curve traced in space:

```sv
component Bore(c: point, z1: point, k: curve, d: Length, u: Angle) {
  za := line(c, z1)
  p := point hint((0, 0, 0))
  m := point hint((0, 0, 0))
  nl := line(p, m)
  length(10mm) nl
  c distance(0mm, along: za) m               // the normal, placed at every node...
  nl perpendicular rate(p over u)            // ...square to the front
  rate(p over d) parallel nl                 // the gauge
  rate(p over d) distance(-1, along: nl)     // the law: unit speed, away from `nl`
  initially {
    p in(t == 3 * u) k               // starts on `k` where its parameter is 3u
  }
}
```

Read only there, and only as `p in(t == …) k`. The second interval is sampled on 32 pieces,
or 64 or 128 where the march wants them, never a number you write; one 128 do not hold is refused,
and `solventc` says how many it took (0.288). A fold — a node's area `|x_d × x_u|` gone to a
hundredth of its home's — is refused where it happens, which is a roller's undercut when the front
is a cam's pitch curve marched from its profile (`rates/pitch.sv`, `rates/bore.sv`).

**The ellipse** is `std.shapes.Ellipse(c: point, a: Length, b: Length, tilt: Angle, u: Angle)`: `e
:= trace(std.shapes.Ellipse(c, a: 40, b: 25, tilt: 0deg).p over u in (0deg, 360deg))` is the rim.
There is no `ellipse` element.

#### Free curves and energies

An energy states a curve by the principle that makes it rather than by a formula:

```sv part
rope := curve(a, b)                   // a free curve: its shape is the drawing's to find
length(150mm) rope
rope minimizes integral(p.y over p)   // ...and it hangs: its height along it least
```

`k minimizes E` says the curve `k` makes `E` stationary. `integral(EXPR over p)` integrates `EXPR`
along `k` by arc length, `p` the point running along it; `over (p, t)` also names the unit tangent
`t`, and `over (p, t, kappa)` the curvature too (0.275), signed, positive turning counter-clockwise.
`EXPR` reads `p.x`, `p.y`, `t.x`, `t.y`, `kappa` and numbers in scope (E101 otherwise; `z` too of a
curve in space, below). An energy is a
sum of such terms times numbers; `maximizes` turns the sign; statements over one curve add up.
The integrand is dimension-checked (`p.y + 1mm`, not `p.y + 1`).

- **What it is**: the solution of the energy's Euler–Lagrange equation from `a` landing on `b`,
  exact to the integration's accuracy. It adds no unknowns but its length, so its ends keep their
  freedom and can be dragged. Only a free curve takes an energy (a spline is E040).
- **Its length**: `length(150mm) rope` holds it. Otherwise the drawing may determine it (a point
  `m in rope` placed by two ordinates hangs the rope through `m`; a held deck `rope
  tangent deck` touches it at its lowest point), or else the energy is stationary in it too (two
  points and an energy with no length is a geodesic). A hanging rope with nothing holding its
  length has none (it only lowers its energy as it lengthens): left free, W114.
- **Contacts**: a relation to free geometry moves that geometry (`rope tangent floor` puts a free
  line on the rope). A point stated on a curve of held length and itself placed, by `fix` or by its
  dimensions, is a **peg**: the rope drapes over it in a corner. A held line or circle pressed
  against a curve of held length is E040.
- **`rope touches rod`**: a corner held somewhere on a line, sliding to where the pull along the
  line balances (a ring on a rod, `ring.sv`). The rod need not be held. At most two lines a curve.
- **The verdict**: minimum, maximum or saddle (Legendre's and Jacobi's conditions). The CLI prints
  `minimum: rope minimizes integral(p.y over p)` (or `unsolved`: a rope too short to reach; or
  `no least`, a conflict: `kappa^3` of a strip with an end free to turn, which always bends farther),
  and the app washes the statement. A rope exactly as long as its chord is the straight segment, `degenerate`.
- **In space** (0.276): between points no one plane holds (`fix((0, 0, 5)) a`, or ends drawn in two
  planes) a free curve is in space, and its energy reads `p.x`, `p.y`, `p.z`, `t.x`, `t.y`, `t.z` in the
  drawing's own coordinates: `cable minimizes integral(p.z over p)` hangs it between two posts
  (`cable.sv`). `m in cable` and `cable tangent(at: m) l` hold a point and a line to it, `at:` an
  end too; a placed point sets the length of one with none stated. It takes no peg and no `touches` (E040)
  and reads no `kappa` (E101); it is no edge of a face and no path for a frame yet.
- **A bent strip** (0.275) is `strip minimizes integral(kappa^2 over (p, t, kappa))` with its length
  stated: the elastica (`strip.sv`). A curve whose energy reads its curvature also has the direction
  it points in at each end. `strip tangent(at: a) wall` clamps the end at `a` along a line; an end
  nothing holds turns until it carries no moment. It bows to the left of the way from `a` to `b`, or
  to the side a point hinted on it stands (`m := point hint((30, -20))`, `m in strip`);
  where both ends are clamped, `curve(b, a)` bows it the other way. A clamp is the only thing that
  may hold it: a peg or a held line pressed against it between its ends, and `touches`, are E040.
- **Area** is `integral((p.x * t.y - p.y * t.x) / 2 over (p, t))`: between `k` and its chord,
  positive counter-clockwise (2.18). A speed (`projectile.sv`), a weight `10mm / p.y`
  (`hyperbolic.sv`) or a refractive index (`fisheye.sv`) are energies too.

### 1.11 Claims and bounds

`claim` before a relation asserts it without enforcing it: `claim vertical rail`. A claim joins no
solve, count or conflict set; the drawing is identical with it deleted. The diagnosis judges it:

- **theorem** — holds, and the document implies it (the CLI prints `claim theorem:`); with
  `certified to 3.5e-15` after it, no further out than that of its own size, proved (0.347);
- **violated** — does not hold (the CLI prints `claim refuted:`);
- **consuming** — holds only where the solve landed (the CLI prints `claim independent:`).

Use claims for what a figure was drawn to show (the altitudes concur; the traced path is straight).
**`every` is the one "for all"** (0.411), and `claim` before it judges where it would drive. A bare
name, or one `in` an interval `(a, b)`, is something already in scope that runs: `every t: …`. A name
`in` a curve, a solid or a set's faces is a new one: `every q in path: …`. After the `:` stands one
statement, or a block of them, `every t: { …; … }`. (`over t { … }` and `claim over t { … }`, the
spellings through 0.410, are E001; `over` after a parameter, a trace or an envelope is as it was.)

A claim may not own or read an unknown. `claim every rotor_turn in (0deg, 1080deg): …` judges at
sampled poses of a frame's motion, reading solids placed under it, and reports the worst; over an
unknown (`claim every reach in (0.1mm, 0.9mm): …`) it solves at each sampled value, and over a
declared `param t: Angle over (…)` (`claim every t: …`, or a stretch, `claim every t in (0deg,
90deg): …`) it stands the drawing at each sampled `t`, a solid drawn in a frame whose value
reads `t` placed there. Where `t` runs one whole turn the stretch may pass its start, `claim every t
in (290deg, 410deg)` or `(-70deg, 50deg)`, a turn at most (0.367): a drawing that does not stand
after a turn where it began has no answer past the end. A refuted sweep says the sample where it
fails by most. A claim over a frame turns only what is placed under that frame, or placed `at(under:
F, seen_from: G)`, whose view the claim then runs in: a solid read at an instant of another frame
stands still (W117). Frames that turn together, a gear train, are claimed over one parameter: `param
t: Angle over (0deg, 12deg)`, `fix(value == t) sun_turn` and `fix(value == -sun_turn.value * Zs /
Zp) planet_turn`, `sun_at := sun.body at sun_turn`, `planet_at := planet.body at planet_turn`, then
`claim every t: sun_at clear(0.005mm) planet_at`.

**A claim over values.** A design table's figures are claimed as a drawing's facts are:
`claim handle_stall_torque >= 2Nm`, `claim 2 * ratio > 30 and teeth != 12` — a comparison of the
document's numbers, written as a `when`'s condition. A value is worked out before the solve, so
it is judged there, a **theorem** or **refuted**, never consuming, within rounding (`claim torque
== 0.0864Nm` holds of `0.006Nm * 16 * 0.9`, and `<`, `>` and `!=` do not); in a component's body,
once per instance. The CLI
says each with what it reads: `claim torque >= 2Nm — refuted: torque = 0.0864 N·m`. It may not
read an unknown, nor a value written over one (E040: a relation claims what the solve gives).

**A claim over measurements** (#940). A comparison may measure the solved drawing —
`length(l)` (a line's, an arc's, a circle's or a curve's), `radius(c)`, `distance(a, b)` (two
points, or a point from a line produced or an axis) and `angle(l1, l2)` (two lines' directions, 0° to 180°),
in space — beside the document's numbers: `claim length(post_line) <= 96"` (a post cut from an 8'
board), `claim distance(a, b) <= 8ft and angle(rafter, joist) >= 20deg`. What it measures is where
the solve put the geometry, so it is judged after the solve, at the pose the drawing solved to:
**holds** or **refuted** (within rounding), never a theorem. The drawing is identical with it
deleted, as with any claim. The CLI says each with what it measured: `claim length(post) <= 96" —
holds: length(post) = 90 in`; `--json` has them as `measuredClaims`. A measurement is a length or
an angle, so `length(post) <= 96` is E103 (`96in`); a name that is no geometry, or geometry without
the measure (a point's length), is E101; an unknown read beside it is E040, as in a claim over
values. In a component's body it is judged once per instance, by the instance's names
(`length(short.post)`). For one measurement against a number write the bound, which can also be
stated; this form is for arithmetic over several (`distance(a, c) + distance(b, c) <= 110mm`), `==`,
`<` and `angle` in a view.

**A claim of a bound** (0.405). A requirement is written one way, whether the drawing is driven to
it or only checked:

```sv part
a distance(<= 40mm) c             // the solve finds a drawing where it holds
claim a distance(<= 40mm) c       // the drawing there is, asked whether it does
```

`claim` goes before any bound of this section: `in: (a, b)`, `along:`, `length(<= 30mm) l`,
`radius(>= 3mm) k`, a word or a set that comes to one, and all along a parameter (`claim every t:
…`, below). It moves nothing and fails no solve. The CLI says each with what it reads: `claim
theorem` where it holds and no freedom of the drawing moves the number, `claim independent` where it
holds only as the drawing happens to stand, and `claim refuted`. In a `claim { … }` block a bound is E040,
but for where on a curve its point is, `m in(t in (0, 0.5)) l`.

`distance(a, b, along: d)` is how far `b` is from `a` along `d`, an axis or a line, and is signed:
`claim distance(second, slot, along: std.front.u) >= 0.05mm`. Write the plane's axis in full.

**A claim over limits** (#1898). A claim whose numbers have limits (`20mm +/- 0.1mm`, 1.6) holds only
if it holds for every size within them; the CLI says the sizes nearest to failing it, and the
value as drawn beside it:

```text
  claim distance(second, slot, along: std.front.u) >= 0.05mm — fails within the limits at 20mm +/- 0.1mm = 19.9mm, 10mm +/- 0.1mm = 10.1mm, 9.8mm +/- 0.1mm = 9.9mm: distance(second, slot, along: std.front.u) = -0.1 mm; as drawn it holds: distance(second, slot, along: std.front.u) = 0.2 mm
```

**Claim what a fit is for.** An interference is not a failure unless a claim says so. A press fit is two
claims, each decided at its own sizes: `claim distance(hole, pin, along: std.front.u) > 0mm` (it
always grips) and `<= 0.035mm` (it is never too tight). Limits that no claim is judged over are
named in the report. Only a linear drawing is judged: distances `along:` an axis, and `radius`.
Anything else says **no answer within the limits** and why — a distance with no `along:`, an
angle, a loop of sizes, a bound, a free point — and never "holds". Relations, claims about solids
and faces, `claim every t: …`, masses and scenarios are read at the drawing alone and say `(as drawn
only)`.

**A claim over a set of faces** (0.320). `claim every b in bores.faces: radius(b) >= 3mm` says a
condition of each face of the set `bores`, or of a solid (`part.faces`) or a path (`part.drill.faces`):
any condition a set of faces asks (`radius`, `area`, `parallel`, `meets`, `in`). It is judged where the
drawing solved. The CLI names the face that refutes it, counts the rest and says what it measures:
`refuted by `part.drill.hole` (and 2 faces more), of 9 faces: radius(b) = 2.5 mm`; `--json` has them as
`faceClaims`. `--no-check` judges one whose faces elaborating the document has read already, and
leaves and counts one that would build the solid (`faceClaimsUnjudged`). The page judges them beside
the claims about solids, in its worker. A plane has no radius, so
`claim every b in part.faces: radius(b) >= 3mm` is refuted by one: claim it of the holes,
`bores := { a | a in part.faces; radius(a) > 0mm }`. Over an empty set it holds, and says so; over a
path that names no face it is W116, and not judged. A copy is named by its index, `b in
part.pin[1]`; the faces of a set have no numbers.

Over a sweep it is judged at every sample: `claim every t: distance(toe, ground) <= 2mm`, or over
an unknown, `claim every reach in (10mm, 40mm): length(rod) >= 30mm`, the drawing solved again at
each. Between samples it closes in on the worst place (0.367): `claim every t: distance(toe, ground)
<= 2mm — refuted at t = 91.3 deg, read at 166 places and refined: distance(toe, ground) = 3.1 mm`,
the place it fails by most at (where it holds, the one with the least room). It is a reading, not a
proof: a hump that begins and ends between two of those places can be missed. A sweep's body holds
these, claims about solids and, over a declared parameter, bounds (0.405); an equation there (`l
parallel m`) is E040, as is a measurement over a frame's roll, which turns solids and no geometry.

**Limits the drawing is moved to meet** (0.369). The same without `claim` drives:

```sv part
param t: Angle over (0deg, 360deg)
param r: Length hint(10mm)          // free: the crank
param l: Length hint(30mm)          // free: the rod
…
every t: s distance(>= 25mm) a    // the slider never nearer than 25mm, all the way round
```

Hinted at 10 and 30 the slider comes to 20mm, so the two numbers move, by the least that does it,
to `r = 7.5mm` and `l = 32.5mm`, and the CLI says `limit just met over t: s distance(>= 25mm) a: at
t = 180deg`. What moves is what is declared as a number and given no value (`param r: Length`), and a point
left free that nothing ties to what `t` moves (a guard's height). A length of the mechanism left out
altogether is neither, and the limit then has no answer. Limits that hold
already move nothing. The body holds bounds alone (`distance(>= …)`, `distance(<= …)`,
`distance(in: (a, b))`, `angle(<= …)`, `p in P`): anything else is E040. `every t in (290deg,
350deg): …` holds them over a stretch, and `every t: { …; … }` is several at once. Two frees and one
place met leave a choice, so another hint gives another answer, and the report says so: `limits are
met by other numbers too`. One not met fails the solve, `limit broken over t: s distance(>= 25mm) a:
20mm at t = 180deg, 5mm short`, with why: no number free to move, or the limits that cannot be met
beside it. Outside an `every t:` a bound only chooses which root is meant (below).

`claim every t: s distance(>= 25mm) a` asks the same of the drawing as it solved, moving nothing:
`claim every t: s distance(>= 25mm) a — refuted at t = 180deg: it reads 20mm, 5mm past its edge`. It
is a reading along `t`, as the limit is, and not a proof.

**A claim with witnesses of its own.** Some claims need geometry to be stated at all: "the two
runs of a belt meet on the line of centres" needs a point on both runs. Declared as ordinary
geometry, that point is part of the drawing — and at equal pulleys, where the runs are parallel,
it cannot exist, so a valid drive no longer solves. Declare it in the claim's block instead:

```sv part
in std.front {
  claim {
    x := point
    x in upper.span
    x in lower.span
    x in centres
  }
}
```

What the block declares is a **witness**: the drawing holds it while it solves, so the drawing
solves, counts and diagnoses exactly as it would with the block deleted. After the solve the
witness is solved by the block's relations, the drawing held where it landed, and the block is
judged as one claim — *theorem* where a witness exists and keeps existing as the drawing moves
(here, at any pair of unequal radii), *refuted* where none exists (equal radii: the drive still
solves), *independent* where one exists only at this pose. Every statement of the block carries
the one verdict. A block declares geometry and states relations of it (a `when` inside is fine);
nothing outside it may name a witness (E040), and its relations are claims, so none may own an
unknown. A precondition is a `when` over the drawing's numbers, `when rb != ra { claim { … } }`:
where it is false the claim is not made at all.

Three claims relate two solids: `claim every q in bore: q in stock` (every point of `bore` in
`stock`; `claim bore inside stock` through 0.205), `claim disc clear(2mm) cyl`, `claim head
fits(0.15mm) trap`. `clear(d)` is at least `d`, so a gap between parallel planes or coaxial
cylinders may be claimed at the very figure drawn. `clear(0mm)` asks no room, only that the two share
no material: two that touch hold it, and two that share a thousandth of a micrometre do not. The report gives the measurement — or, of a
`clear` whose solids' boxes alone stand far enough apart, that bound: `holds, at least 19.9988 apart
by their boxes`, nothing measured (claim more to have the distance) — and one within the faceting
of any other round face is **undecided**. A `clear` that is, is first read again finer
where the two come nearest, and one still undecided says how near the surfaces it was read. One that
does not hold says where to look: the face of each solid by its path, and the point where they come
nearest — or, overlapping, the deepest of their common material:

```text
  claim every q in bore: q in stock — undecided, measured 0 (interval [-0.0006000000000000001, 0.0006000000000000001])
    nearest at (24.9993, 10, 14.9182), between bore.k and stock.far
    unresolved: containment is within curved-faceting uncertainty
  claim bore clear(2mm) stock — refuted, measured -9.999665339174008 (interval [-10.00026533917401, -9.999065339174006])
    deepest at (20, 0, 15), between bore.k and stock.far
```

`claim score in body.far` (or `claim every q in std.sets.Segment(a, b): q in body.far`, of a
segment, an arc, a circle or a spline) says the same of a drawn curve and one face of a solid, flat or round: judged on the exact face, and where it is refuted, the
place it leaves the face and the edge it crosses (*Sketching on a face*). It moves nothing and
is written to no file; without `claim`, `score in body.far` does both.

**`claim ring.back touches shaft.shoulder`** says two faces of two solids bear on each other: they
lie on one surface, face opposite ways and share some area, which the report gives. No clearance says
this: a ring a millimetre off its shoulder is as clear of the shaft as one seated on it.

```text
  claim ring.back touches shaft.shoulder — holds: over 803.493 mm^2, to within 1.4e-05 mm^2
  claim ring.back touches shaft.shoulder — refuted: they stand 1 mm apart, nearest between ring.back at (12.01, 0, 11) and shaft.shoulder at (12.01, 0, 10)
```

- Faces on one surface that lie side by side, share only an edge or a point, or face the same way
  are refuted, and so are two sunk past each other; each is said, with where. Two surfaces are one
  within a millionth of the larger part's size, the film `--interference` takes for contact.
- Each face is read as its body is finished, past every cut and round, in however many pieces, and
  where a copy stands; either may be a set of faces. The claim is of the two faces alone: parts that
  share material elsewhere may still touch here (`clear` says whether they do).
- It reads flat faces, a pin in a bore of its own radius, a cone in its seat, a ball in a seat of its
  radius, a ring in its groove, and a wall on another of the same curve, swept the same way. Two not
  known to be one surface nor shown to stand apart are **undecided**, never held, and it says why.
- It moves nothing, `claim` written or not: place the ring with `seats` or another word of
  `std.place`. A whole solid is E040 (name the face), as are two faces of one solid, and the claim
  within `claim every t: …`. Between a free curve and a line `touches` is a constraint (1.10).

**A claim between solids that holds is certified where it can be** (0.349): `claim pin clear(2mm) rod
— holds, certified to 0.0011mm, measured 18` says that where the drawing's equations hold exactly the
two come nearer than was measured by no more than that, proved. It covers extrusions, whole turns,
sets bounded by planes, cylinders and cones, and placed copies of them (0.358), cut and united, and what such a solid
sweeps about or along one axis (0.398); of anything else the line ends `not certified:` and why, and the
claim holds as it did.

**A clearance below none is a press fit** (0.299): `claim bush clear(-0.03mm) eye` holds where no
point of `bush` is more than 0.03 deep in `eye`, and so where they only touch or stand apart; a bolt
drawn at its major diameter in its tapped hole is `claim bolt clear(-0.6mm) head`. Write the part
that is pressed in first, since it is read of the first solid's points. It is measured on the exact
solids, not on facets. `--interference`, which lists every pair that shares material, leaves out one
whose claim holds and counts it (`1 sharing material, as claimed`); pressed deeper, the claim fails and the pair is
listed. Contact and clearance need no claim: neither is listed.

**That nothing clashes is one claim.** `clear`, written before what it is said of and with no
distance, says that no two of its solids share material:

```sv part
claim clear pump                // every two of the instance's bodies
claim clear [lid, base, pump]   // of the solids and instances listed
claim clear                     // of the whole drawing; in a component, of all of each instance
claim every t: clear            // the same at samples along a declared parameter
```

It is the check `--interference` runs, reported with the claims: refuted, it names each pair that shares
material, how deep and between which faces, deepest first.

```text
  claim clear — refuted, 2 solids, 1 pair (1 near): 1 sharing material
    `part` and `head` overlap 0.924027mm deep (within 0.00228349mm)
      deepest at (11.9619, 15.0007, 8.46147), between filled[1][0].round and head.far
```

Two that touch are clear, as they are by `a clear(0mm) b`, which is stricter of a film of material:
here one no thicker than a millionth of the larger solid, what a solve leaves between two faces it put
together, is contact. A pair with a press
claim of its own, `bush clear(-0.03mm) eye`, is held to that one. A drawing's or an instance's bodies are
those no other solid is made of, so a body is not held clear of its own cutter or stock, nor of
anything `construction`: mark so a part drawn at rest beside its placed copy (`arm_at := arm at
swing`). A solid named in the claim is itself, whichever it is. A solid that does not build, or a
pair not decided, leaves the claim undecided and is named. Over `t`, `t` is a parameter the drawing
declares; over a frame's roll or a free number it is E040.

**A bound** is a dimension's number that adds no row: it says which of the drawing's solutions is
meant, which a seed could only pick by where it started.

```sv part
a distance(>= 0, along: v) p           // p at or above a
p distance(<= 6) q                     // within 6 of q
a distance(in: (1, 9), along: v) p
foot distance(<= 0, along: n) P        // behind plane P along its normal; `>= 0` in front
```

It takes an ordinate, a point–point distance, a distance from a line, a `length` or a `radius` (else
E040); `>=`, `<=`, `in:` only. A point seeded on the wrong side is carried across before the solve, everything seeded
from it following; off the solution the solve looks for a root where it holds, else fails with `a
bound does not hold`. One on a radius or a curve's length moves whatever is free by the least that
meets it. The diagnosis lists violated and *active* bounds. `claim` before one asks it of the drawing
there is (above). It is not the only reader of an unknown, but one `least` settles. Inside a set's body a bound makes a region (1.13).

**The least of a number** (0.370). `least L` states that no freedom of the drawing makes the
declared number `L` smaller, near where it is drawn:

```sv
use std
unit m
param L: Length hint(6m)
least L                                // the shortest ladder that will do: 4.994 m
in std.front {
  corner := fix((0, 0)) point          // where the house meets the ground
  coping := fix((1.2, 2.4)) point      // the top of the garden wall
  foot := point hint((3.6, 0))
  top := point hint((0, 3.6))
  ladder := line(foot, top)
  corner distance(0, along: v) foot
  top distance(0, along: u) corner
  coping in ladder
  length(L) ladder
}
```

It stands at the top of the document, beside the `param` it is of (a number with a value is E040; in
a component or a block, and `claim least L`, E001). It takes the freedoms `L` depends on and no
other, so the drawing is held there: a drag keeps it, and a claim is judged at the least. `solventc`
says `least L: 4.99433m, least near where it is drawn`; hint the drawing toward the least you mean.
A bound still only rules out: it is `least` that moves, and the bound is where it stops (`held at
...` names it). A bound may read `L` with no row beside it, so the least of the largest of several
is `p distance(<= L) q` for each and `least L`. A bound along a curve or a limit in `every t: …`
may read it too: `every q in path: ground distance(>= 0mm, along: std.z) q`, `every q in path:
ground distance(<= L, along: std.z) q` and `least L` is the flattest foot the rods left unbound can
give (`rust/examples/generation/flattest_stride.sv`). Along one, a drawing with
many free numbers may be left `as low as is told`, still falling by less than a bound is held to,
and keeps that freedom. Say what else is wanted of the drawing: the least of one number gives up all
that nothing states, the step a leg takes too. Where there is none the solve fails and says which
way: `it falls without end as b runs off`, `nothing holds L up, it shrinks to nothing`, `the least L
is exactly nothing: state it 0`, or that `L` falls until a traced path would stop short, with where
along it and the two bars that come into one line there. Where the rest settles `L` already, W125. Two in one drawing must
share no freedom. For the greatest of a number there is no word.

**A bound at every point of a curve, or at some** (0.350):

```sv part
every q in path: q distance(<= 4mm) g      // the whole path within 4 of the line g
every q in path: ground distance(in: (0mm, 0.25mm), along: std.z) q   // and level, over the ground
some q in path: q distance(<= 2mm) peg     // it comes within 2 of the peg somewhere
```

`path` is a segment (`std.sets.Segment(a, b)`), an arc, a circle, a spline, a curve or a `trace`; `q` is a new name for its points,
no unknown and not drawn; what follows is any bound above that reads `q` (an equation there is E040:
for a point on the curve write `q := point` and `q in path`). It adds no equation and it
drives: the drawing is moved along whatever freedom it has to the nearest one where the whole curve
keeps the bound, else the solve fails with `a bound does not hold`. So leave something free for it to
move: a rod unbound, a spline's inner points unplaced. The report gives the place nearest to breaking
it, and says the curve was read at 240 places and closed on between them, *sampled and not proved*. One
point of one curve to a statement; `every q in path: { …; … }` says each statement of its block of
every point (0.411), which `some` does not take. Write it outside any `in P { … }` that is not the
curve's own plane. `rust/examples/generation/level_stride.sv` keeps a leg's foot level so.

**The same, claimed** (0.387): `claim` before it asks of the drawing there is and moves nothing.

```sv part
claim every q in path: q distance(<= 60mm) g
claim some q in path: q distance(<= 200mm) peg
```

A claim is proved over the whole curve, not sampled: `solventc` prints `holds, proved all along
`path``, or `refuted: 6.38mm at (20.7mm, 0mm, 6.38mm), 0.381mm past its edge`, or `not proved: …`
with the place and why. *Not proved* is no pass. It is what a curve that states a rate, an envelope,
a free curve or a panel's edge laid flat always gets where nothing refutes it, and a trace with a gap
in it. A claimed bound may read an unknown the drawing settles (`<= eps`), as a stated one may.

**An orientation is held the same way.** `ccw(a, b, x)` adds no row and chooses the root with `x`
left of `a → b` (`ccw(b, a, c)`, right): a point of the triangle seeded on the other side is carried across
the line through the other two before the solve, a solution on the other side is steered to the
root that turns the stated way, and where none is found the solve fails with `a stated orientation
does not hold` (`orientation broken: ccw(a, b, x)`). Three points the drawing puts on one line
turn neither way, so they break it. The turn is read in the plane the three are drawn in, a point in
space at its foot there; none drawn, or two in planes apart, is E040. A point 5 from `a` at `(0, 0)` and from `b` at `(6, 0)` comes
to `(3, 4)` under `ccw(a, b, x)` whatever its seed. Inside a traced body it is read at the anchor
instead, and continuity carries it (1.10).

**Words, not seeds.** A bound chooses the root of each block of the solve's block-triangular order
it decides, so a drawing whose bounds, senses and signed ordinates say every root needs no seed at
all: the solve constructs it a block at a time, searching a block's roots for the one its bounds
allow. Say a side with a bound wherever a seed would have picked it — which side of a plane
(`foot distance(<= 0mm, along: n) std.top`), which hand (`A distance(>= 0, along: v) std.top`), which way along a line
(`A distance(>= 0, along: generator) M`) — and draw a line whose direction matters so that it runs
by construction (to the foot of a point on it, `M level(ax) foot`), not by a bound on its end,
which the solve cannot carry across by moving one point. A skew distance between two lines is a
magnitude, its side such a choice. `spiral_bevel/hypoid.sv` seeds nothing.

**Which way a smooth joint bends is said by what lies between what.** Two arcs meeting smoothly have
the joint and their two centres in line, and in line alone has two roots: the profile running on, and
an arc doubling back from the joint. Say which point is between the others. Two arcs turning the same
way have the smaller's centre between the joint and the larger's; turning opposite ways, the joint
is between the centres:

```sv part
c_small in(t in (0, 1)) line(joint, c_large)    // turning one way
joint in(t in (0, 1)) line(c_one, c_other)      // turning opposite ways
```

`rust/examples/turbine_blade.sv` draws a five-arc airfoil so, in a loft, with no seed: edit its design
table and every station keeps its roots.

### 1.12 Space, axes and planes

**Standard datums.** `use std` gives the axes `std.x` (right), `std.y` (away from the front's
viewer), `std.z` (up) and `std.back` (−x), four planes at the world origin — `std.front` (u along
x, v along z: where a 2D drawing goes), `std.top` (x, y), `std.side` (y, z, seen from +x) and
`std.up` (u up, v left) — and `std.origin`, a point in `std.front` fixed at its origin. Drawing in
another view, relate to that view's own: `std.top.origin`, `std.side.origin`. Passing a
plane as an argument does not imply `in`.

**Points in space.** A point no `in` reaches has three coordinates, seeded `hint((x, y, z))` and
held `fix((x, y, z)) p`; a line between two is a line in space. An arc over points in space is
drawn in the plane through its centre and its ends, the short way round, so a chain of lines and
arcs may bend in any plane with none written; a circle about a point in space takes the axis it
stands square to, `circle(center: o, normal: ax)` — or an axis of its own, seeded along a direction
and free for its constraints to turn, `circle(center: o, normal: hint(dir: (0, 0, 1)))` (with
neither it is E060). In a plane an arc runs
counter-clockwise from its start; `arc(center: c, sense: cw)` runs clockwise, so a chain in a
plane may turn right at it. A chain may also enter an arc at its end and walk it to its start —
threaded with both ends written, `-> tangent (k := arc(center: c, start: f, end: e)) ->` entered
at `e` and tangent there, or the arc named there — and `k.start` is still `f`. A face over a point in space is E080;
a spline over points in space, or over points drawn in planes of their own (a rail up through
waterlines), is a curve in space: its contacts a traced curve's (`m in(t == 0.5) k`, `k tangent(at: m) l`), a `path`, and
`spline(through: rims)` over corners in space the cubic through them (it bounds no face; the
workspace draws it in space, as an axis). In the workspace such points are dragged across the
eye's picture plane; depth stays the constraints'.

- **`p in P` is `in P` said as a relation**: the point is drawn in `P`, and relations over
  it read as `P`'s. `l in P` puts both ends in. A point its declaration draws in another
  plane is drawn in `P` too, as `in Q, P` would draw it: the way to put a point another component
  declares into a plane only this one knows (`gear.M in q`). A point in space put on two
  planes by statements is drawn in neither, each a row, in whichever order they stand: a view's
  words (`horizontal`, `along: u`) want `in P, G` instead. `project` reads each point in its own
  plane.
  A point whose seed has a `z`, that a `fix` holds whole, or that is claimed on the plane, stays
  in space.
- **A point on a curve drawn in a plane is in that plane**: `m in g`, `g` a spline, a traced
  curve or a planar envelope (0.240) drawn in `P` and `m` standing in space, draws `m` in `P` as `m
  in P` would, and `g tangent l` draws a line's free ends there — so a word handed `g` need
  not be handed its plane. None of them has a contact in space, so a point kept there (a `z` seed,
  a `fix`) is E062, saying what keeps it. A circle or an arc keeps its contact in space.
- **A point may be drawn in two planes**: `O := point in P, G` lies on their common line, and each
  plane's geometry reads it as its own (`arc(center: O)` drawn in `G` is `G`'s). It is what two
  views tied by `project` say, said once. The same plane twice is E040, parallel planes E061 —
  judged where the planes stand once placed, or where the solve leaves a plane only seeded.

**An axis** is a directed line in space with no start: a direction, and a place once something
reads it.

```sv part
t := axis hint(dir: (0.8, 0, 0.5))   // the seed is a direction, normalised
t perpendicular std.y
t angle(30deg) std.x                  // unsigned, in space; 0° or 180° is E040: say `parallel`
t angle(30deg, about: std.z) std.x    // or directed: the turn about std.z, one root
p in t                        // a point on it gives it its place
t coincident s                // one line, either way round (four rows)
l coincident t                // a drawn line lying on it (four rows)
fix(dir == (1, 0, 0), origin == (0, 0, 0)) x_axis   // held outright
```

Read only as a direction an axis counts two freedoms; a point or line on it adds the two of its
place. Its `origin` is its point nearest the world origin. Wherever an axis is expected a drawn line
is read as one, from `p1` toward `p2`; the reverse does not hold — a motion's `about:` takes a drawn
line, not an `axis` (a revolution's takes either, 1.14).

**A sign before an axis or a line turns it round**: `-std.x` is the axis along the same line the
other way, and `-l` is `l` from its end to its start. Write it wherever an axis or a direction is asked
for, and name it with `:=`:

```sv part
aft := -std.x                              // a name for the opposite
q in -std.x                                // the line is the same line
std.origin distance(4mm, along: aft) q     // q at (-4, 0, 0)
```

It is a reading of the axis there is: no unknown, no equation, nothing drawn. So write it in place of
an axis declared only to be held `parallel(sense: opposite)` to another. It goes before any name of an
axis or a line: a component's formal, a frame's axis (`-f.u`), a plane's normal (`-P.normal`), an
instance's (`-crank.ax`), a copy a `repeat` runs over (`repeat h in [-std.x, std.y] { … }`). Whatever
reads which way the axis runs turns round with it: `along:`, `up:`, `east:`, `sense: same`, and the
turn of `angle(30deg, about: -std.z)`. Two signs are none. A sign before a point, a circle or a plane
is E040; before a number it is the number's, as ever; and before a direction word (`along: -right`) it is
E001: write the number negative.

**A plane is two axes through its origin**: `P := plane(u: r, v: s)`. Right is `u`, out of the
plane `u × v`, up out × u, so `v` need not be square to `u`: it picks the plane and which side is
up. `P.origin` (drawn in `P`, held at `(0, 0)`) lies on both axes, so where the axes stand the plane
stands; `P.normal` is the axis along `u × v` through `P.origin`, read wherever an axis is (`l
parallel P.normal`, `plane(u: P.normal, v: P.u)`) and adding no freedom; two held axes that do not meet are E067. A point drawn in a plane names it as
`p.plane` (`t perpendicular p.plane`); one standing in space has none (E040). A plane over a
line stands on it, and over two lines sharing an end, at that end. **A slot left out mints a free
axis**: `P := plane` is seven freedoms, `plane(u: std.x)` mints only `P.v`. A minted axis starts as the front's unless seeded,
`plane(v: hint(dir: (0, -1, 0)))` — seed one a relation will turn far. An axis taken from a drawn line
runs along it from its `p1` toward its `p2`: the row says so, not the seed, so `plane(u: across,
v: up)` faces the way its lines say from any start and needs no bound to keep it there (0.173). A seed may read the
direction off geometry: an axis (`hint(dir: up)`), a line from its `p1` to its `p2` in space
(`hint(dir: g)`), a plane's normal (`hint(dir: P.normal)`, or `P.n`), turned about another (`hint(dir: up, turn:
-90deg, about: g)`), so a word standing a plane square to a line it is handed seeds it from that
line: `plane(u: hint(dir: up, turn: -90deg, about: g), v: hint(dir: up))`. A frame of two square axes:

```sv
u := axis
v := axis
u perpendicular v
p := plane
u coincident p.u
v coincident p.v            // DOF 6: p stands where u and v meet, its normal u × v
```

What else places a plane:

- `P.origin coincident p` puts its origin at `p` (three rows; with an axis already through `p`,
  say less: `P.origin in std.front` puts an origin already on `std.y` at the world origin);
- `p in P`, the plane through `p`; `l in P`, `t in P`, a line or axis in
  it; `t parallel P` (one row), `t perpendicular P` (two);
- `p distance(d, along: n) P`, a signed distance along its normal; `P distance(d) Q`, `Q` standing
  `d` along `P`'s normal (one row);
- `P parallel Q`, normals alike either way (two rows; no plane–plane angle yet);
- `fix(origin == (0, 0, 0)) P`, which must lie on its axes (E067).

A plane standing off another takes its own axes (shared ones would pass through the other's
origin). Held outright, as a section or a loft's end needs, or stacked parallel by a distance and
an axis square to both:

```sv part
end := plane
fix(origin == (0mm, 40mm, 0mm)) end
fix(dir == (1, 0, 0)) end.u
fix(dir == (0, 0, 1)) end.v

a := plane(u: std.x, v: std.z)       // the front plane, at the world origin
b := plane hint(origin: (0, -10, 0))
b.u parallel std.x
b.v parallel std.z
a distance(12) b
n := axis hint(dir: (0, -1, 0))      // square to both, through both origins: stops b sliding
n perpendicular a
a.origin in n
b.origin in n                // DOF 0
```

Stacked parts are drawn so. Two planes lying on one another are warned
(W113) where a relation reads points drawn in each; a mate on a part's `std` is not one.
Parts mated round a ring (`a` on `b`, `b` on `c`, `c` on `a`) with none of them held are warned
(W126): nothing says which stands still, so seat one on `std.origin`.
So is a part that may be turned two ways as near, as one whose z runs along a line with its x only
`perpendicular std.z`: a fixed rule takes one, the same in any order, and saying which way its x
runs takes the other.
`solventc --where P` lists `P.x`, `P.y`, `P.z` (where it stands) and `P.u`, `P.v`, `P.n`
(and `P.normal`, where the document reads it).

**A plane is also a view.** A point drawn `in P` has `P`'s own coordinates, so a dimension within
`P` is measured from `P.origin` along `P.u` and `P.v`. `a project b` says two points drawn in two
planes are images of one corner (one equation: their coordinates along the planes' common line
agree; E061 for points in one plane or parallel planes, E065 if the planes come out parallel).
Views carry no place on paper: the `.svd` places each.

- **`in top { … }`** writes membership once for every declaration inside. An instance joins a view
  whole: `t := Tooth(…) in top`. Inside a component, `in std.side { … }` draws in its frame's
  own datums (`engine/block.sv`); `in view { … }` over plane formals lets a part carry views it is
  handed (`engine/conrod.sv`), and `when flag == 1 { … }` over a 0/1 `Int` formal omits a view an
  instance does not show in. A body may instead draw in the plane an operand is
  drawn in, `in pin.plane { … }` (or `in pin.end.plane`, through a member): no view is handed to
  it, and it is drawn wherever what it is mated to is. A point standing in space has no plane
  (E040 at the reference).
- A view's attitude may be an unknown: build it on axes the solve turns (2.13, 2.14). Planes and
  axes are settled before the main solve and still move with it.

**Datums turned within a plane.** `std.Turned(o, t)` is the plane through `o` whose u runs toward
`t`, drawn where `o` and `t` are; ordinates against it are signed:

```sv
unit mm
use std
in std.front {
  o := point hint((10, 5))
  t := point hint((40, 20))
  tilted := std.Turned(o, t)                   // tilted.axes is the plane, tilted.u the line o → t
  tilted.u angle(30deg) std.x                  // unsigned, across: the seed picks the side
  p := point hint(at: tilted.axes, (20, -3))   // seeded in the turned axes
  p distance(20mm, along: u) tilted.axes
  p distance(-3mm, along: v) tilted.axes
}
```

`p` is still drawn in `std.front`; only the measurement is against the turned axes.

**A frame declared bare**: `f := frame` is a spatial frame that owns nothing until its
axes are named. Name `f.u`, `f.v` or `f.origin` and it has them, seven numbers a plane's are, placed
by relations; a point `in f` then has three numbers along them — `x` along `f.u`, `y` up, `z` out
— and without them it is a point in space. `in (f := frame) { … }` declares it in the header. A
frame is no set: `p in f` or `f distance(d) g` over one is E040, and an ordinate from its
origin (`p distance(d, along: u) f`) is not.

```sv
f := frame
fix(dir == (0, 1, 0)) f.u
fix(dir == (0, 0, 1)) f.v                       // up is z, out is x
fix(origin == (10, 20, 30)) f
in f {
  p := point
  fix((1, 2, 3)) p                              // stands at (13, 21, 32)
}
```

**An instance is a frame.** An instance stands in a frame, and its body's `std.*` name that
frame's datums. From outside they are `b.std.x`, `b.std.y`, `b.std.z`, `b.std.front`, …,
`b.std.origin`, the body's spellings, and once anything outside reads one the instance stands in a
frame of its own: square (six freedoms, not a bare frame's seven), starting where the frame around
its call stands and riding it, placed by relations on those datums — a mate:

```sv part
cyl := components.cylinder.Cylinder(fw: z - D / 2)
cyl.std.origin coincident piv
cyl.std.y parallel pin.plane.normal
cyl.std.x perpendicular rod          // its z runs up the rod: DOF 0
```

Left unplaced, the diagnosis names `cyl.attitude` and `cyl.origin`. An instance whose datums
nothing outside reads stands in the frame its call stands in: the innermost frame of the `in`
blocks around the call or of an `in f` trailer on it, else its parent instance's, so at the root
the world. A plane is no frame: `t := Tooth(…) in top` changes nothing `std` names inside it. In a
frame `f`:

| datum | in frame `f` | the world's |
|---|---|---|
| `std.x`, `std.y`, `std.z` | `f.u`, `f.v`, `f.normal` (`f.u × f.v`) | x, y, z |
| `std.back` | `f.u` reversed | −x |
| `std.top`, `std.front`, `std.side` | `plane(u: f.u, v: f.v)`, `(f.u, f.normal)`, `(f.v, f.normal)` | (x, y), (x, z), (y, z) |
| `std.up` | `plane(u: f.normal, v: back)` | (z, −x) |
| `std.origin` | a point in that front at `(0, 0)`, which is `f.origin` | |

A point `in f` at `(x, y, z)` stands at `std.origin + x·std.x + y·std.y + z·std.z`, so a body in a
frame moved by a rigid motion is the root's drawing moved by it (and a closed instance's solids,
1.8, are evaluated once and moved by it; a ring's copy stands in the frame turned, 1.7); the datums add no freedom, and
what the body declares rides `f` (a joint carries it whole). A mirrored instance's datums read from
outside are its image's (1.8): `b.std.x × b.std.y = −b.std.z`, the mirrored axis reversed, so a
mate on them places the mirrored part. A body that reads no datum is placed
by what it is given (`ConRod(crank.pin1, end.bore)`): reading its `b.std` is E111. An axis starts
as the frame's around it, and a relation leaving it either way round takes the nearer: write the
mate so. The body's file says `use std`, a module's by its own; a relation word reads only its
operands, `std` included (E101).

**A mate said once is a relation word over the instance**: a word's body may read the datums of
an instance it is given, as an operand or a parameter (`g.std.origin`), and that use reads them
from outside as a statement writing `d.std.origin` would, so the instance stands in its own
frame. `std` says the common one (`use std.place (seats, raised)`):

```sv part
in std.top {
  hub := point
  fix((40, 0)) hub
}
st := point
st raised(d: 12mm, along: std.z) hub              // a station 12 up from the hub
g := Gear(teeth: 24)
g seats(turn: 15deg, up: std.z, east: std.x) st   // origin on st, z up, x 15° from std.x about z
```

`seats` is the three relations above on `g.std` — `g.std.origin coincident p`, `g.std.z
parallel(sense: same) up`, `east angle(turn, about: up) g.std.x` — and a word of the document's
own may say any other mate the same way. A word over an instance whose body reads no datum is
E111 at the use; a culprit reads as the word (`g seats(turn: 15deg, …) st`).

**A part known by where two of its axes lie** is `stands`: a crank whose length runs along a line
of the drawing and whose bore, its own `y`, runs along the shaft is `crank stands(z: throw, y:
std.y) centre`, not a `seats` with a `turn: -90deg` that is no number of the design. Its x follows,
right handed. By its z and its x it is `seats(turn: 0deg, up: …, east: …)`. The two directions
are to be square: where they are not, `z` is kept and the part's y is `y`'s part square to it.

**A frame from two lines** that meet is `P := plane(u: a, v: b)`: its origin where they cross, its
right along `a`. **A part stood on a line with a heading** is either word above with the line for a
direction: `part seats(turn: 0deg, up: l, east: std.x) p` stands its z along `l`, with its x where
`std.x` falls square to it, and `part stands(z: l, y: b) p` names its y instead.

**A part at a point and a heading in another frame** is `seats` with that frame's datums: its
origin on a point drawn in the frame, its `up` and `east` the frame's. Within a part, those are the
body's own `std`, so a part seated in a part composes the two placements, with no `cos`, no `sin`
and no frame written out. A gearbox's rails, each at a table's point and inward heading in its
base's own top, the base seated a quarter turn round:

```sv part
rails := [{x: 40mm, y: 0mm, a: 180deg}, {x: 0mm, y: 30mm, a: 270deg}]
component Base() {
  repeat r in rails {
    in std.top {
      at := point
      fix((r.x, r.y)) at
    }
    rail := Rail()                                   // its dovetail drawn in its own std.side
    rail seats(turn: r.a, up: std.z, east: std.x) at
  }
}
base := Base()
base seats(turn: 90deg, up: std.z, east: std.x) o   // `o` the point the base stands on
```

A seated part starts where its mate puts it, its place as well as its turn, so a round across
seated parts reads them where they solve. The point it is seated on is read where it starts: where
it is held, or at its seed in the frame it is drawn in once that frame stands; a point standing
in space, held by nothing, is the drawing's to place and seats nothing before the solve.

**Model relationships, not coordinate tables**: a rectangle is perpendicular
sides, a width, a height and a position against a datum, not an ordinate for every corner; the
library deliberately has no coordinate-placement helper. A stepped outline is a chain of runs
(1.7), one number each, and not a table of corners.

### 1.13 Sets and regions

**A set is the points that satisfy a predicate**, written in the notation of sets (0.205):
`near := { p | p distance(<= 20mm) c }`, its point named after the `{`, the statements about it
after the `|`, on one line or several. A set is what its statements say, and nothing more: `{ p |
p distance(<= r) c }` is the ball, `{ p | p distance(r) c }` the sphere. It adds nothing to the
drawing; it means what its uses say:

- `q in S` puts `q` in the set: its statements with `q` for `p`, as written — in a ball, within its
  radius; on a sphere, on it. `q not in S` puts it out of a set with an inside (a region), and a set
  may be written where used: `q in { p | p distance(<= 5mm) c }`. What is
  drawn is a set too (1.5): `p in l`, `p in k`, `p in P`.
- `boundary(S)` is the set's boundary — a ball's sphere, a cylinder's skin, a half-space's plane —
  defined once for every set: `q in boundary(shaft)` puts `q` on the cylinder, `l tangent
  boundary(shaft)` makes `l` touch it: a contact on `l` lies on the surface and `l` runs in its
  tangent plane there, derived from the body. A body may make points of its own (a foot on an
  axis); their motion along the set is solved for too:

  ```sv part
  foot := { p |              // a cylinder of radius 4 about `ax`, by its foot point
    q := point
    q in ax
    g := line(p, q)
    g perpendicular ax
    p distance(4mm) q
  }
  l tangent foot
  ```
- An **arc** is a circle with a side: `arc := { p | p in c; ccw(b, a, p) }`, what of the drawn
  circle `c` stands left of `b → a`, its ends left out. `q in arc` and `l tangent arc` take the root on
  that side, and a solve with none fails (`orientation broken: …`). Not in a solid's set (E040).
- `S1 tangent(at: m) S2`: two sets touch at `m`, one tangent plane there; state `m in S1` and `m in
  S2` beside it (each a `boundary(…)` where the set is a region). `P tangent(at: m) S`, `P` a
  plane: `P` is the set's tangent plane at `m` (a pitch plane touching a pitch cone). Refused over a
  body making points.
- A **family** is a component whose body is a set: `component Ball(center: point, r: Length) :=
  { p | p distance(<= r) center }`; an instance is the set, its formals read by its name. A
  component takes a set as a **`set` formal**, by position. A family the same set in any order of
  some formals says so before `:=`: `component Lens(a: point, b: point, r: Length) symmetric(a, b)
  := { … }`, or `symmetric((a, la), (b, lb))` for formals that change places together; then
  `Lens(q, p, r: 5mm)` is `Lens(p, q, r: 5mm)`. Say it only where the body bears it out.
- A point formal may name the plane formal it is drawn in, `center: point in on`, and a call may
  then leave it out: `k := Circle(std.front, r: 25)` owns its centre, `k.center`, drawn in the
  front (`fix((5, 5)) k.center`); `center: hint((40, 0))` seeds it. Any other entity left out of
  a call is E103.
- Statements in one body are a conjunction (an intersection): `{ p | p in ball; p in
  std.front }` is the circle the front cuts from `ball`, and a point drawn in the front meets the
  plane's statement by being there. A set defined in terms of itself, through others or not (`a`
  what is not in `b`, `b` what is not in `a`), says nothing, and is E041. `or` joins memberships
  in a body, a union: `{ p | p in a or p in b }`; for a drawn point it is a choice of root, not a
  body, and refused. A culprit reads as the use (`l tangent boundary(shaft)`), never the body's rows.
- A set's body is read in space wherever its point is drawn, so `side:` or `sense:` in one is an
  error.
- **A set whose body is a circle's is the circle**: `k := { p | p in std.front; p
  distance(25mm) o }`, `o` drawn in `std.front`, is drawn, dragged, dimensioned and swept exactly as
  `circle(center: o)` with `radius(25mm)`.
- **Any other curve is drawn from a point on it** (0.287): put one there, `q in S`, and the piece of
  the set `q` stands on is drawn, in `q`'s plane or in space, with nothing more to write. So an
  ellipse is its construction with a point on it, and `{ p | p distance(30mm) c; p distance(30mm)
  d }` is the circle two spheres meet in. `ccw(a, b, p)` or a bound beside the equality (`p in near`)
  makes it an arc. The body may put a point on a spline or a traced curve, draw an arc or stand
  an axis (0.324), or measure from a cone, or meet an envelope or a meshing (0.327): `{ p | p
  in(t in (-30deg, 30deg)) flank }` is a generated flank's section in the view `q` is drawn
  in. Without the interval it runs on past the envelope's `over`; one that comes to a cusp there, as
  an involute does at its base circle, is not drawn, so end it short of the cusp.
  A second piece needs a point of its own; `solventc` says where one is, how long
  each curve is, and why a set is not drawn (a place where branches cross).
- **So is a surface** (0.284): with `q` in space, `q in S` draws the sphere, the cylinder or the cone
  `S` is, whole where it closes or a bound ends it (`p distance(<= 40mm) a` beside the equality), else
  as far as the drawing reaches.

**The library's sets** (`use std.sets`) are regions, and draw nothing; each is a centre or a line
and a number or two, which may be left unbound as an unknown (`r: hint(10mm)`; the solve writes it
back):

- `ball := std.sets.Ball(c, r: 12mm)`, within `r` of `c`; its surface `std.sets.Sphere(c, r: 12mm)`,
  the one surface of the library, `boundary(ball)` by another name: `k on_sphere(view: v) s` puts
  circle `k` drawn in `v` on a sphere (a relation word, `use std.sets (on_sphere)`).
- `shaft := std.sets.Cylinder(ax, r: 8mm)`, within `r` of the line or axis (`std.y`); `shaft.about distance(shaft.r)
  l` states a touch directly (the line is `.about`, since `axis` is an element's word).
- `rod := std.sets.Rod(ax, r: 5mm)`: a cylinder cut square at the ends of its axis's segment.
- `gc := std.sets.Cone(gax, half: 60deg)`: apex at the line's start, opening toward its end, the
  points whose generator makes at most `half` with the axis; a point on it, `M in boundary(gc)`,
  lies on that nappe (either generator within the axis's own view, the seed picking).
- Two cones touching at `M` with one tangent plane there: `boundary(gc) tangent(at: M)
  boundary(pc)` (§6.21), `M` on each beside it. The library has no component for it.
- `inner := std.sets.ConeThrough(ax, q, lean: 20deg)`: the cone about `ax` through `q`, its radius
  growing `tan(lean)` along `ax` (negative narrows it); it lies about `ax`. Its apex is the
  instance's (`inner.apex`), made once: a family's body makes once whatever reads nothing of its
  point.
- `top := std.sets.HalfSpace(o, ax, d: 2mm)`: the points at most `d` along `ax` from `o`, behind
  the plane there (its boundary).
- A set grown by `d` is one statement, `{ q | q distance(<= 2mm) S }`, and shrunk by `d` the points
  at least `d` from everything not in it, `{ q | q distance(>= 2mm) { r | r not in S } }`.
  `std.sets.Segment(a, b)`: the points of the line from `a` to `b`, between them.

`sphere_cone_cylinder.sv` shows one of each; 2.14 lays out pitch cones.

**Regions.** A body that bounds a number is a region: `ball := { p | p distance(<= 5) c }`. Regions
meet by conjunction, and `not in` makes a difference: `{ p | p in heel; p not in toe }`. **Not in
a set of several statements** (0.199) — a conjunction, an interval, several numbers — is where any
of them fails: the set's complement, read at a point of its own; so `{ p | p in a or p in b }`, a
union of solids named whole, is the body term, built exactly, and of regions it is read point by
point (shown, meshed, measured; two balls' union is not built exactly yet). Refused: a tangency to
a region (touch its boundary), `not in` a set with no inside (`p not in std.sets.Sphere(…)`: the
ball has an outside, the sphere none). A point in a region is a bound, so a choice of root.

**Distances.** The distance from a set is the ordinary one, nothing inside it: `p distance(4mm)
ball` is 4mm outside the ball, `p distance(<= 2mm) pitch` within 2mm of the cone (the cone grown,
`{ q | q distance(<= 2mm) pitch }`), and from what is not in a set `p distance(<= 2mm) { q | q not in
pitch }` within 2mm of its outside. A distance from a set with no inside (a sphere) has a root
either side, and is refused: measure from the region. `boundary(S)` of a set of one bound is the
bound made an equality: of `{ q | q distance(<= 2mm) pitch }`, the offset surface — a set like any,
so `k in boundary(S)` puts a drawn point on it. A distance that comes to nothing
(`{ q | q distance(<= g) S }` with `g` worked out to nothing) is `S` itself. A drawn point measured from a set gets a foot on its
boundary, found by the solve. A distance from `{ q | q not in S }` is from `S`'s boundary, sides
turned: so `std.rounds.Rounded(beyond, tip, r: 0.3mm)` rounds the corner where a region is outside
`inner` (`beyond := { q | q not in inner }`). A developable sheet has two sides and no inside, so
its band says its side: `{ q | q distance(<= 1.5mm) panel }` (1.14).

**A crown tooth as a region**, and its land: two `ConeThrough` flanks, two half-spaces, the tip's
corners rounded — `tooth := { p | p not in inner; p in outer; p in back; p not in tip; p in
std.rounds.Rounded(beyond, above, r: …); p in std.rounds.Rounded(outer, above, r: …) }` — is a
revolution, and `solid(tooth)` swept under a generating motion cuts a member exactly. A region has
no tip line for `length(>= d) tip`: draw the land's ends on the tip, the flanks through them, and
bound the land between them (`eb distance(<= -0.01mm, along: u) ea`), which picks the root as
the drawn section's bound did. Where the flanks go through points the drawing already places (the
hypoid's pitch points, `spiral_bevel/hypoid.sv`), the land has no root to choose and needs no
bound; a round's radius may read an unknown of the drawing (`r: 0.3 * mn`).

**Retired** (0.205), each refused naming its replacement: `inside` and `outside` (`in`, `not in`),
`coincident` of a point and what it is in (`in`; a set since 0.205, a line, a round, a curve, an axis
or a plane since 0.413), `boundary(S.side)` (`boundary(S)`), `side:` on a distance from a set
with an inside, `std.sets.Offset` (`{ q | q distance(<= d) S }`), and a sphere's or a cone's one number read
as a bound: `p in std.sets.Sphere(c, r)` is on the sphere, and the ball is `std.sets.Ball`.

### 1.14 Faces and solids

**A solid is a term, never a step.** A solid is the points of a set, `solid(S)`, or a stock
**plus everything in `union` with it, minus everything that `cut`s it, within everything it is in
`common` with**. The order lives inside the term, never between statements: `bore cut body` may be
written fifty lines above `body := solid(…)`. **Nothing about a solid is solved for**: it owns no
parameters, numeric extents are worked out at elaboration, and the geometry its set reads is the
drawing, solved as usual. A prism, a draft, a countersink and a revolution are words of `std.solids` (below),
written over the language's own words: `use std.solids` beside `use std`.

#### Faces

A face is a planar region bounded by edges the drawing already has, on the plane they are drawn
in, listed in traversal order, each sharing a point with the next. A circle is a whole loop by
itself (`face(hole)`).

```sv
unit mm
use std
use std.solids
use std.place (horizontal, vertical)

in std.front {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 40))
  d := point hint((0, 40))

  horizontal (ab := line(a, b)) ->
  vertical   (bc := line(b, c)) ->
  horizontal (cd := line(c, d)) ->
  vertical   (da := line(d, a)) -> close

  a distance(60) b
  b distance(40) c
  fix((0, 0)) a

  sec := face(ab, bc, cd, da)
  block := solid(std.solids.Prism(sec, from: -30mm, to: 0mm))
}
```

```text
$ solventc block.sv --where block.volume
block.sv: solved
  6 params, 6 equations, structural rank 6; DOF 0; 2 rigid cluster(s) in the distance graph
  block.volume = 72000
```

The face and solid added nothing to the rectangle's six unknowns and six equations.

- **Inline or named.** `solid(std.solids.Prism(face(ab, bc, cd, da), from: -30mm, to: 0mm))`
  writes the face where one solid uses it. A named chain needs no face: `block :=
  solid(std.solids.Prism(profile, from: -30mm, to: 0mm))`, edges still `ab`; an open chain closes
  with `face(trail, -> close)`.
- **Holes**: `face(barrel, holes: core)` or `holes: first, second` — circles, closed loops or faces
  strictly inside on the same plane. A hole of loose edges is a face first, `h := face(e, f, g, k)`.
  A hole *through a part* is usually better as a solid that `cut`s the body, which names the bore's
  wall.
- **A face closes itself.** A *point* in the list is a corner walked straight through, and
  `-> close` seals the walk back to its first item: `face(a, bc, cd, -> close)` mints the two
  missing runs, which name faces of the solid (`block.close0`, `block.close1`). A gap between two
  *edges* is E080 (edges out of order), and so is an edge between two gaps — but one between two
  gaps to the *same* point is walked the same either way: `face(rim, o, -> close)`, an arc and
  its centre, is the pie slice (0.219).
- **A face lists; it declares nothing.** Its items are edges and points declared by name:
  `face(line(a, b), …)` is E001. A loop drawn in place is a chain, `f := line(a, b) -> line(b, c)
  -> line(c, a) -> close`, or the points themselves, `face(a, b, c, -> close)`.
- **A curve stands in a face as a stretch**, `k from a to b`, between two points held on it by
  contacts; one stretch closed by `-> close` is a loop with its chord. A clamped spline ends at its
  end control points, so it is an ordinary edge, and so is a free curve (`rope := curve(a, b)`) at
  the two points it is written with: `face(rope, deck)` or `face(rope, -> close)` (1.10).

```sv
unit mm
use std
use std.solids
component Par(o: point, u: Length) gives (p: point) {
  p := point(x: o.x + u, y: o.y + u * u / 1mm)
}
in std.front {
  o := point
  fix((0mm, 0mm)) o
  a := point hint(y: 1mm)
  b := point hint(y: 1mm)
  a in k hint(t: -1)
  b in k hint(t: 1)
  fix(x == -1mm) a
  fix(x == 1mm) b
  cap := solid(std.solids.Prism(face(k from a to b, -> close), from: -3mm, to: 0mm))
}
k := trace(Par(o).p over u in (-2mm, 2mm))
```

`4 params, 4 equations; DOF 0`, and `cap` is the parabolic cap, 4/3 mm² × 3 mm = 4 mm³
(`examples/solid_tooth.sv` is an involute tooth so).

#### Solids as sets: `std.solids`

**`solid(S)` is the one constructor** (0.199): the points in the set `S`, named or written in
its brackets — a set literal, `solid({ p | p in ball; … })`, on one line or several, or a call of a family,
`solid(std.solids.Prism(sec, from: -30mm, to: 0mm))`. A `face(…)` may stand in place as such a
call's argument (`std.solids.Through(face(hole))`), and a closed curve, a circle say, is the face it
bounds there (0.412): `std.solids.Through(hole)`. `solid()` is the empty body (Bodies, below). The
words of `std.solids` (`rust/lib/std/solids.sv`) are sets written in the language's own words:

| written | the points |
|---|---|
| `std.solids.Prism(sec, from: -30mm, to: 0mm)` | whose foot on `sec`'s plane lies within it, between the two ordinates along its normal — `from: -d, to: 0mm` the material *behind* the face the view shows |
| `std.solids.Between(sec, along: std.y, from: 10mm, to: 30mm)` | whose foot lies within `sec`, at 10 to 30 mm along `std.y` from the world's origin: a prism said by where it stands (below) |
| `std.solids.Drafted(sec, from: -4mm, to: 4mm, draft: 3deg)` | the prism's, the section at ordinate `h` the face moved `\|h\| tan 3°` into its material |
| `std.solids.Revolution(sec, about: ax)` | the face occupies turned about `ax`, a line or axis, through some angle from `from:` (default `0deg`) to `to:` (default `360deg`) |
| `std.solids.Through(sec)` | whose foot lies within `sec`, unbounded along its normal: a cutter |
| `std.solids.Countersink(face(rim), angle: 90deg)` | behind the face, the section at ordinate `h` the rim moved `\|h\| tan 45°` in, to the cone's point |
| `std.solids.Tube(ax, at: o, r: 14mm, bore: 6mm, from: -30mm, to: 45mm)` | between 6 mm and 14 mm of the line `ax`, from 30 mm behind `o` to 45 mm past it along `ax`: a turned part's hub or sleeve; `bore:` left out is a bar |

- **Prism.** The ordinates are signed and both written; `from: -30mm, to: 0mm` is what was `depth:
  30mm`. Write the face where it is not at an end.
- **Draft.** The sides lean from the face's own plane (the parting plane, ordinate 0), away from it
  on both sides, a hole widening as the outside narrows; lines' sides stay planes and circles'
  become cones. Where an arc meets a side at an angle (not tangent) the corner runs up the curve
  the side's plane and the arc's cone meet in, a conic, built exactly ([0.228]); every corner is
  where the moved sides meet, a reflex one (a hole's) as a convex one, so a D-shaped hole grows
  with its corners mitred, never rounded. `conrod/rod.sv` drafts its eyes and shank,
  `rounds/drafted_vane.sv` a vane whose arc ends meet its sides at an angle, `rounds/dboss.sv` a D-shaped
  boss. **The ordinates do not move the parting plane**: a
  face drawn in `std.top` and drafted `from: 31mm, to: 33mm` has shrunk `31 tan θ` before it starts,
  and a side taken to nothing within the ordinates is E080, saying how far from the face's plane
  it went. To part elsewhere, draw the face there — on a plane lying on the face it opens on
  (*Sketching on a face*, below).
- **Along an axis.** `Prism`'s ordinates run along the face's own normal, and `std.front`'s points
  at the viewer, toward −y: material at y from 10 to 30 mm is `from: -30mm, to: -10mm`.
  `Between(sec, along: std.y, from: 10mm, to: 30mm)` says it in y, and is that prism, its faces the
  same (`near` the cap farther along the face's normal). From another datum, write the set:
  `{ p | some h: p in sec at(along: n) h; o distance(in: (5mm, 25mm), along: std.y) p }`, `o` a
  held point. Along an axis that leans to the face's plane the ends are cut square to the axis,
  and the solid is read by its field.
- **Ended at a plane, not a length.** Leave the ordinates out and say what stops the prism. A
  panel up a slope runs from one drawn point to another, its ends square to the slope whatever way
  its section faces, and no length is worked out:

  ```sv part
  foot := std.sets.HalfSpace(eave, slope, d: 0mm)      // behind the plane through `eave`
  head := std.sets.HalfSpace(ridge, slope, d: 0mm)     // `slope := line(eave, ridge)`
  panel := solid({ p | some h: p in sec at(along: n) h; p in head; p not in foot })
  ```

  Its sides are named by the section's edges and its ends by their sets, `panel.head`. An end may
  still be an ordinate (`p distance(>= 0mm, along: n) sec`), and a `Prism` may be kept within a
  half-space (`{ p | p in std.solids.Prism(sec, from: 0mm, to: 2m); p in head }`).
- **Countersink.** `Countersink(face(rim), angle: 90deg)` is the cone under `rim` whose sides meet
  at the included angle, as a drawing calls one out (`⌵ Ø6 × 90°`): `Drafted`'s set at `tan(angle
  / 2)` with no far ordinate, so it runs to its point and states no depth — cut with the hole, it
  sinks it to wherever the cone meets the hole. Draw `rim` where the sink opens, on a plane lying
  on the face it is cut from; its faces are `near` (the rim's disc) and the side, named by the
  rim's edge. Built exactly about a whole circle; about any other face it is read by the field
  alone.

  ```sv part
  deck := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (3, 2, 33))
  deck.origin in boundary(strap.near.side)
  deck tangent(at: deck.origin) boundary(strap.near.side)
  deck.origin in up                         // the hole's axis
  in deck {
    rim := circle(center: deck.origin) hint(r: 3)
    radius(3mm) rim
  }
  sink := solid(std.solids.Countersink(face(rim), angle: 90deg))
  sink cut strap
  ```
- **Revolution.** Right-handed about the line's own direction; `to: 90deg` a quarter, `from:
  -90deg, to: 0deg` the quarter the other way (what `sense: cw` said). `from:` is the lesser: an
  interval written the other way round holds no roll, and is refused (E040). An axis lies in the plane
  when it is one of the plane's own (`about: std.z` on `std.front`) or the solve puts it there.
  A line off the face's plane turns it too (0.341), a face clear of the plane through the line
  square to its own, on one side of it: past it the sweep meets itself, and a face square to the line
  sweeps no volume (a disc spun in its plane) — each refused, saying so.
  `under: ax`, a line, is the turn about it, so the word adds no unknown: the ring below is `10
  params`, as a revolution always was.
- **Through.** Cut from a body (`pin cut body`), or kept in common with one, it is the prism
  through that body's material both ways, however the drawing moves it — what `through: body` was.
  It is never anything's stock: alone it has no end (E080), but two that cross, kept in common, make a
  body (0.414).
- **Face names** are one rule, `std`'s words and a hand-written set alike: a section's sides by the
  edges they are swept from (`block.ab`); of two ordinates the greater bounds `near` and the lesser
  `far`; a turn short of a whole one is capped `start` where it begins and `end` where it ends.
- **Face family**: a loft, or a sweep along a path, is a face of an instance as a declared
  parameter runs (below).

**A face is a set** where a region solid's point reads it, and the prism through it is the face
slid along its normal: `some h: p in sec at(along: n) h` is the points the face occupies slid some
way along its normal (the word `n`), unbounded along it (`not some h: …` what is not in that); `p
distance(<= d) sec` grows it in its plane by `d`; `p distance(>= a, along: n) sec`
bounds the point's ordinate along the face's normal from the plane it lies in. A drawn point
against a face is E040: draw on a plane.

**The same set written by hand is built the same.** The evaluator recognises a set by what its
statements say, never by a word's name: a section between two stated ordinates along its own
plane's normal is a prism; with the lean term, a drafted one; a face swept by a turn about a line
in its plane over an interval with one end at nothing, a revolution; a section with no ordinate
cut from a body, a through prism. So

```sv part
slab := { p |
  some h: p in sec at(along: n) h
  p distance(>= -30mm, along: n) sec
  p distance(<= 0mm, along: n) sec
}
same := solid(slab)
```

is `block` exactly — its volume, its faces' names and areas, its exact boundary. A set none of them
recognises stays a region (1.13), read point by point: shown, meshed and measured, its exact export
refused in the region's own words where no construction builds it (a sum of distances from three
points is one). A face swept over an interval that does not begin at nothing
(`std.solids.Revolution(sec, about: ax, from: 10deg, to: 90deg)`) is the face carried from where
the interval begins, built exactly (0.208).

**There is a roll at which.** `some t in (a, b): p in sec at(under: m) t` and `some t in (a, b): p
in tool at(under: m) t` say that at some roll `t` of the interval the point is where the face (or
the body) stands under the motion `m` — the interval written in place, or `some s:` over a declared
`param s … over (a, b)`, its interval the parameter's.  An interval is `(a, b)`, closed at both ends:
`[a, b]` is a list. That is the revolution's body above, and a motion's sweep and a face family are
written so (Face families, below; 1.15): a set in `solid(…)` whose body is one such statement is
read as the sweep of the same points. Written by hand, the turn is the line's, or a frame's joint:

```sv part
hand := solid({ p | some t in (0deg, 90deg): p in sec at(under: ax) t })
turn := frame
turn turns(ratio: 1) ax                     // use std.motion (turns)
same := solid({ p | some t in (0deg, 90deg): p in sec at(under: turn) t })
```

is the quarter ring, capped `hand.start` and `hand.end`. Under a screw or a slide it is the same
statement (0.208): the face carried up the screw, built exactly, and — naming no parameter — written
inside a component as anywhere, so a part that cuts its own helical tooth space or thread is one
component:

```sv part
component Space() {
  …
  section := face(sq.loop)                   // in std.top, square to the spindle
  screw := frame
  screw screws(50mm) spindle                 // use std.motion (screws)
  space := solid({ p | some t in (0deg, 90deg): p in section at(under: screw) t })
}
```

A screw's face is square to its axis, or in a plane holding it with the face on one side (a thread
drawn through its axis, less tall than the pitch where it runs more than a turn); a slide's face is
crossed by its direction; a turn's stands on one side of the line, in its plane or off it. Anything else is E080, naming why. The developables' `in(t in (0,
1))` — a contact's place on a curve — is another word, unchanged.

**There are points of sets at which** ([0.212]). `some` binds points of sets as it binds a roll:
`some q in A, r in B: p in X` in a set's body is the points some point of each set puts `p` in.
Where `X` is the segment between them (either end may be a point of the drawing) it is the **join**
of the sets — of convex sets their hull — and a solid of it is built exactly:

```sv part
use std.sets
tetrahedron := solid({ p | some q in std.sets.Segment(a, b), r in std.sets.Segment(c, d):
  p in std.sets.Segment(q, r) })
pyramid := solid({ p | some q in base: p in std.sets.Segment(apex, q) })   // `base` a face
square := { x | some u in std.sets.Segment(s0, s1), v in std.sets.Segment(s2, s3):
  x in std.sets.Segment(u, v) }
loft := solid({ p | some q in square, r in octagon: p in std.sets.Segment(q, r) })   // joins nest
```

Where `X` is a ball about one bound point it is that set grown: `{ p | some q in
std.sets.Segment(a, b): p distance(<= 2mm) q }` is a capsule.  A join is read where each set is the
hull of finitely many points: a point, a segment, a convex polygon drawn as a face, a solid of
planes meeting in convex edges (a box joined to a point over it is a house), another join.  The
join is a word like any: `component Join(A: set, B: set) := { p | some q in A, r in B: p in
std.sets.Segment(q, r) }` makes an octahedron of a square and its axis, a frustum of two squares.
Anything else — another relation, an L-shaped face, a set bounded by a curve — is refused saying
which, and so is a `some` outside the set of a solid (`x in …` of a drawn `x`).  One `some` binds
every point: `some q in A, r in B:`, never one `some` inside another.

**The labels are retired.** `solid(sec, depth: 30mm)` and every label of the old constructor
(`from:`, `to:`, `depth:`, `draft:`, `about:`, `sweep:`, `sense:`, `through:`) are E001, saying the
replacement in the document's own arguments: "a solid is the points of a set, and `solid(…)` takes
no labels (#737): write `solid(std.solids.Prism(sec, from: -30mm, to: 0))`, with `use std.solids`".
`scripts/solids_as_sets.py FILE…` rewrites a document.

A ring, a rectangle turned whole about a line in its plane:

```sv
unit mm
use std
use std.place (horizontal, vertical)
use std.solids

in std.front {
  p0 := point hint((10, 0))
  p1 := point hint((14, 0))
  p2 := point hint((14, 6))
  p3 := point hint((10, 6))

  horizontal (e0 := line(p0, p1)) ->
  vertical   (e1 := line(p1, p2)) ->
  horizontal (e2 := line(p2, p3)) ->
  vertical   (e3 := line(p3, p0)) -> close

  q0 := point
  q1 := point hint((0, 10))
  ax := vertical line(q0, q1)
  fix((0, 0)) q0
  q0 distance(10) q1
  q0 distance(10, along: u) p0
  q0 horizontal p0
  p0 distance(4) p1
  p1 distance(6) p2

  sec := face(e0, e1, e2, e3)
  ring := solid(std.solids.Revolution(sec, about: ax))
}
```

```text
$ solventc ring.sv --where ring.volume
ring.sv: solved
  10 params, 10 equations, structural rank 10; DOF 0; 2 components: DOF 0, 0; 3 rigid cluster(s) in the distance graph
  ring.volume = 1809.56
```

Pappus gives `2π · 12 · 24 = 1809.557`: a static solid's volume is its exact boundary's. With
`to: 90deg` it is `452.389`.

#### Face families: lofts and sweeps along a path

**A face family is a face of an instance as a formal runs.** With `param s: Scalar over (0, 1)`
declared, `body := solid({ p | some s: p in Reducer(guide, std.z, inlet: 24mm, outlet:
12mm, wall: 2mm).sec.profile at s })` — the points where the face `sec.profile` of the instance stands
at some value of `s` — is that face as its formal `s` runs over the parameter's interval
(`solid_loft`, `solid_elbow`, `solid_bend`, `solid_twist`). The formal that runs is the one named
as the parameter, or the one the call gives it (`some s2: p in Tube(hose, std.x, r: r, s:
s2).f at s2`, `paths/cable.sv`). Through 0.198 it was `sweep(Reducer(…).sec.profile over s)`, now E001
naming the set. The set may be named first, `w := { p | … }` and `solid(w)` (0.277). A family
stands in the body that declares its parameter, the document's or a component's (0.271). The instance is written in place, leaves `s` unbound and is never drawn; it is solved
at every station, `s` a number there, so its body may use any expression in `s` and read a number
of the geometry it was given (`rim.r`).

- **Every station must solve** to DOF 0 with the section's shape intact; an end may shrink to a
  point (a pyramid's apex). Caps are `start` and `end`, walls are named by the section's edges
  (`body.sec.ab`).
- **What the call gives stands still.** A number of the call that reads the parameter, `wide: 20mm -
  5mm * s`, is refused (E103), and so is geometry the parameter moves (0.392): write the law inside
  the component, over its own `s`, or name the station, `st := Reducer(…, s: s)`, and sweep a face of
  it, `solid({ p | some s: p in st.sec at s })`.
- **Seed the section where it belongs at the middle of the interval**: the branch the drawn station
  takes is the one every station keeps (`docs/lofts/l0/`). A seed reads the running number there,
  and any number blended over it: `hint((r, 0mm))` where the call gives `r: 10mm - 5mm * s^2`.
- A body reads its frame's `std.z` itself (1.12), so a station whose `up` is always the world's
  needs no formal for it; an `axis` formal is for an `up` the call chooses.

**Where the section stands, and what it is**, are constraints in the component: a station word of
`std` for the plane square to the guide at `s` — `std.stations.On(g, up: up, s: s)` on a line,
an arc, a spline or a traced curve, `std.stations.OnArc` and `std.stations.OnSpline` on one kind,
their `v` held along `up` throughout — then the section drawn `in st.n`, its sizes and turns reading `s`.
`On`'s `v` leans toward `up` where the family is drawn (the middle of its interval) and from there
its frame turns only as the guide makes it: with `up` the normal of the guide's plane its `v` stays
along `up`, and along a guide in space its plane stays square to the guide.

**A law is any expression in `s`.** Draw the section once and carry it whole: `tw :=
std.stations.Twisted(st.n, twist: 90deg, reach: 10mm, s: s)` is the point `tw.t` turned `twist · s`,
then `sec := prof mapped(o -> st.n.origin, x -> tw.t) in st.n` carries every corner and edge of
`prof` into `st.n` by the similarity taking `o` and `x` (the section's frame, `reach` apart) to the
origin and `tw.t`. A `reach` that runs with `s` scales it; the edges keep their names (`sec.ab`), an
arc or a circle its radius scaled (two pairs only), a spline its knots and weights, and `mirror: true` gives a handed pair's other
hand, wound as its source (`lofts/tapered.sv`, `hub_motor/motor/cover.sv`). `Twisted` runs its total
linearly, and given another fraction runs another law (`s: 3 * s^2 - 2 * s^3` eases it). A `when`
cannot read `s` (it is made once); write a law in pieces with `min`, `max` or `abs`.

**A screw.** `std.stations.Helix(std.top, pitch: 4mm, turns: 3, s: s)` is `std.top` carried by the
screw about its normal to `360deg · turns · s` — turned that much and lifted `pitch · turns · s`
(`std.top` drawn in a screw whose value is that roll, 1.15). Draw a thread's section in its
`axial` plane (through the axis, `u` out from it, `v` up it) and an auger's flight in its `n` (the
base carried); `std.stations.OnHelix(std.top, r: 10mm, pitch: 5mm, turns: 4, s: s)`'s `n` stands
square to the helix of radius `r`, for a coil's wire. A negative pitch winds left-handed
(`rust/gcs-core/tests/helix.rs`). A family whose station a motion carries this way is exported as
that motion's sweep, exactly (`lofts/spring.sv` and `swept_spring.sv` are one tube).

**A named open chain of lines and arcs is one path.** `solid({ p | some s: p in Tube at s(route,
std.z, r: 4mm).f })` over `param s: Scalar over (0, 5)` runs the station over `route`'s five links
one after the next, link `k` while `s` is in `(k, k + 1)`; a law in `s` reads the chain's whole `s`,
and the walls keep their names across the links (`docs/lofts/l0/pipe.sv`).

**Several sections** are joined by **rails**, one a corresponding corner — its places in order, one
a section — the station's corner where its rail meets the plane: `rim := point in st.n, front` and
`rim in rail` (or `point in st.n` for a rail of lines in space). Every chain a station is
given runs **in step**, link by link (of as many links), so a guide cut at the sections (`axis :=
line(base, shoulder) -> line(shoulder, top)`) and a chain of lines through each corner (`rims :=
line(r0, r1) -> line(r1, r2)`) is a **ruled** loft, an edge at each section; `spline(through:
rims, start: axis_line, end: axis_line)` is the **smooth** one's rail, square to its end sections
(or tangent to a neighbouring face's edge). With no guide, `std.stations.Across(ra, rb, rc, s: s)`
is the plane through three rails at `s` (`docs/lofts/l0/bottle.sv`,
`rust/gcs-core/tests/sections.rs`). A profile drawn once is **held to its rails** by `sec :=
std.stations.Similar(prof, from, to, st.n, l, r)` — `from` and `to` carried to the station's points
`l` and `r` where two rails cross it, the profile turned and scaled with them — or by
`std.stations.Affine(prof, from, to, third, st.n, a, b, c)` on three (`docs/lofts/l0/two_faces.sv`,
`rust/gcs-core/tests/correspondence.rs`).

**Two faces drawn apart** are lofted by `solid({ p | some s: p in std.stations.Ruled(inlet,
outlet).f at s })`: corner `k` of each walk joined to corner `k` of the other by a straight rail, the
ends the faces themselves. The pairing is the written order — start a walk at another corner to
connect it differently, and name a point on an edge (`m in(t == 0.5) half`, `face(t0, t1,
t2, m, -> close)`) to give a triangle a fourth corner for a square; keep the first three corners out
of line. An edge may be an arc where the faces are parallel: draw a circle as as many arcs as the
other face has sides, `round := face(k0, k1, k2, k3)`, and `Ruled(square, round)` is the square to
round (`rust/examples/lofts/square_to_arcs.sv`); where the faces lean, use `std.panels.Developable`
with its two ends closed. `std.stations.Apex(base, tip).f` lofts a face to a point.

**A frame that does not twist.** Along a path that leaves its plane (a helix), `st :=
std.stations.OnHelix(…)` turns with the path's Frenet frame; `rm := std.stations.Minimal(st.n, up:
base.normal, s: s)` is the plane through the same place square to the path whose axes turn only as
the path makes them, so draw the section `in rm.f`. It states its turn as a **rate**, `rate(f.u over
s) perpendicular f.v`, and what holds where the family is drawn (the middle of the interval) in
`initially { f.u perpendicular up }`; the family integrates it from there both ways
(`rust/gcs-core/tests/rates.rs`). A rate is of an axis or a point, against an axis, a line or a
plane, by `perpendicular` or `parallel`, and names the formal it runs over; give a word that states
one the family's running number as that formal.

**A guide drawn in space** is a curve traced in space handed to a `path` formal: `m in(t ==
s) g` stands the station at the body's own formal `s` and `hint(at: m, along: g)` steps along it;
`std.stations.On(g, up: std.z, s: s)` stands on it as on any path, its frame the rotation-minimising
one (`rust/gcs-core/tests/space_paths.rs`). A surface traced over two formals is no path. **Frenet's
frame**: `std.stations.Frenet(g, s: s)` turns with the curve, `u` toward its centre of curvature (`g
curvature(at: m) c`, a point) and `v` the binormal; it is refused where the curve runs straight.

**Writing a part.** Where a part's axis lies relative to its section decides the statement: the
V-twin piston is a turn of its half-profile; the disc, flywheel and throttle have their axis
through the section, so they are prisms with turned features (a radial set screw) only where the
axis lies in it. **A part's section must be where its turned features are**: a turn about a line in
the section centres what it makes on that plane, so the crank disc is sectioned on its mid-plane.

#### Bodies

Add to the 60 × 40 plate, inside its `in std.front` block:

```sv part
o := point hint((30, 20))
a distance(30, along: u) o
a distance(20, along: v) o
hole := circle(center: o)
radius(5) hole
hole_f := face(hole)

stock := solid(std.solids.Prism(sec, from: -30mm, to: 0mm))
bore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0mm))
body := solid(stock)
bore cut body
```

`body.volume` is `69643.8` (`72000 − π · 5² · 30`), whichever order the last two lines are in.
`cut`, `union` and `common` are words of `std.solids` (0.206), imported by the names a file uses:
`use std.solids (cut)` here, beside `use std`.

**The body words say a set** (0.199): the body is the points inside its stock or anything in
`union` with it, outside everything that `cut`s it and inside everything it is in `common` with —
a formula over sets, not an order of steps. **The words are defined over the primitive** (0.206): a
body's set may be said where the body is not declared, a disjunct of its stock or a conjunct —
`body or { p | p in boss }` is `boss union body`, `body and { p | p not in bore }` `bore cut body`
and `body and { p | p in tip }` `tip common body`. So
`std.solids` defines `x cut B := B and { p | p not in x }`, and a component may say more of a body
it was handed the same way. The same Boolean written as a set builds as the same
body: `solid({ p | p in stock; p not in bore })` is `body` above to the byte, and
`solid({ p | p in stock or p in boss })` is `stock` with `boss` in union. Every
solid in such a set is named whole (`p in stock`), and the faces are named through them as a
body's are (`body.bore.hole`).

**What a word cuts, joins or keeps is any set** (0.412), so a set used for nothing else needs no
`solid(…)` round it:

```sv
unit mm
use std
use std.solids (cut, Prism, Through)
in std.top {
  o := fix((0, 0)) point
  k := radius(20) circle(center: o) hint(r: 20)
  c := fix((12, 0)) point
  bore := radius(3) circle(center: c) hint(r: 3)
}
plate := solid(Prism(k, from: 0mm, to: 5mm))

rod := { p | p distance(<= 2mm) std.z }
rod cut plate             // the plate less the points of `rod`, which is no part
Through(bore) cut plate   // and less a hole through it, its set written where it is used
```

A set with no end, as `rod` is, cuts a body or is kept in `common` with it, ended by the body; in
`union` with one it is E080, `` `rod` has no end ``. A face it makes is called by the set
(`plate.rod…`). One written where it is used, a literal or a call, has no name and nor have its
faces, so name it where something reads them: `hole := Through(bore)`, `hole cut plate`, then
`plate.hole.bore`.

- **A swept solid takes features directly**: `bore cut stock` makes `stock` the body, keeping its
  face names. Write `body := solid(stock)` only when the bare sweep and the part both need names.
- **A cutter through the body**: `std.solids.Through(hole) cut body`, `hole` a circle or a face; or
  `pinhole := std.solids.Through(hole)`, then `pinhole cut body`, where its face is read.
  `Through` only makes the cutter; every body it is cut from bounds it.
- **`tip common body`** keeps only what the body has in common with `tip`. Union comes first;
  `cut` and `common` commute.
- **A union does not put back what a cut takes**, wherever it is written: `hub union part` below
  `hole cut part`, the hub lying wholly in the bore, leaves `part` the bored ring, and the
  statement is told so — `` warning[W119]: `hub` lies wholly in what `hole` cuts from `part`, so
  `part` keeps none of it ``.  A web drawn across the bore with its ends in the wall is lost the
  same way, its ends being the ring's already: `` `part` keeps of `web` only what `ring` gives it
  already, and the rest of `web` lies in what `hole` cuts from `part`, so `part` is as it would
  be without `web` ``.  To fill the bore, cut it in a body of its own and put the hub on that one
  — `bored := solid(ring)`, `hole cut bored`, `part := solid(bored)`, `hub union part` — or cut a
  bore that leaves the hub's place.  A union that adds any material of its own the cuts leave (a
  boss bored through, standing proud of the plate) says nothing, nor one nothing cuts.
- **A set written in the declaration is a body already made**: with `body := solid({ p | p in stock; p
  not in bore })`, or `{ p | p in a; p in b }`, `boss union body` adds the boss to what the set makes, so
  it fills the bore and stands outside `b`, whichever member is written first. What a statement says,
  `bore cut body` or `b common body`, acts on the boss too.
- **Draw what is added over the faces of what the body is made of**, not over the body's own: a set
  read from `low.near`, or from `bracket.faces` on a body a file gives, is joined with the other
  terms and cut like them. One read from `part.low.near` or `part.faces` acts on the body the others
  make, so it is joined **after every cut**, as a round is, and fills what a cut took where they
  meet: `` warning[W124]: `raised` is drawn over `part`'s own faces, so it is joined after `drill`
  is cut, and fills some of what it takes `` (0.345). One that reads the cut's own faces
  (`p not in part.drill.hole.side`) fills it by what it says, and is not warned of. `part.faces` is
  for what is rounded.
- **A pattern of solids.** A solid declared inside a `ring` is one solid a copy, each
  reached by its index (`peg[3]`), as a point of the ring is. To join every copy alike, start from
  an empty body — its first `union` is its stock — or cut each from the body:

  ```sv part
  ring 6 about std.origin {
    …                                     // c on a circle, hole := circle(center: c) …
    peg := solid(std.solids.Prism(face(hole), from: 0mm, to: 10mm))
  }
  pegs := solid()
  repeat 6 as i {
    peg[i] union pegs
  }
  ```

  `peg[i] cut plate` in the same `repeat` cuts each from a body instead. `solid()` with nothing in
  `union` with it is E080. Faces are reached through the copies, `pegs.peg[3].near` one copy's and
  `pegs.peg.near` every copy's.
- **Name intermediates the sets cannot express.** A boss standing in a pocket's floor is not
  `pocket cut body` + `boss union body` — that is stock ∪ boss − pocket, and the pocket eats the
  boss. Name the pocketed shell, then add the boss to it:

  ```sv part
  stock := solid(std.solids.Prism(sec, from: -30mm, to: 0mm))
  pocket := solid(std.solids.Prism(rim_f, from: -10mm, to: 0mm))
  boss := solid(std.solids.Prism(stud_f, from: -10mm, to: -4mm))

  shell := solid(stock)
  pocket cut shell

  body := solid(shell)
  boss union body
  ```

  `shell` is what a history calls "the body as of step 2", named — and it is the set it means:
  `shell := solid({ p | p in stock; p not in pocket })`, then `body := solid({ p |
  p in shell or p in boss })`. A Boolean nested inside another's set, with no
  intermediate named, is read point by point.

**A region is a solid**: `solid(R)`, `R` a set, is the points inside it. A surface has none:
`solid(std.sets.Sphere(c, r: 5))` is **E040**, as `solid({ q | q in std.sets.Sphere(c, r: 5) })` is, and
the ball is `solid(std.sets.Ball(c, r: 5))`.

```sv part
use std.sets                        // std.sets.Ball, std.sets.Cylinder

big := std.sets.Ball(c, r: 5)
small := std.sets.Ball(c, r: 3)
skin := { p | p in big; p not in small }        // a shell
shell := solid(skin)
tube := std.sets.Cylinder(up, r: 2)
can := { p | p in tube; p distance(>= 0mm, along: n) std.top; p in lid }   // capped by two planes
tin := solid(can)
```

Where every bound shares one axis (balls centred on it, cylinders and cones about it, planes square
to it) and closes the material, the solid is a revolution of its meridian, built exactly. Where they
share none it is read point by point: it shows and meshes like any solid, but an exact export
(`--step`) refuses it — unless it is one the lowering table builds: the rounds and chamfers of
`std` along straight edges between planes, round circles where a plane meets a cylinder or a
cone, and at corners of three square faces are built exactly (recognised by what their sets say,
so a round written by hand is built too). Its numbers may be the drawing's: leave a radius unbound and say where
the set's surface is (`heel := std.sets.Ball(apex)`, `M distance(w / 2) { q | q not in heel }`), and
the solid reads the solved radius — how the hypoid's blank is sized (`spiral_bevel/hypoid.sv`'s
`Blank`).

#### A given body

A part you did not draw — bought, cast, or modelled elsewhere — comes as a STEP file, and the
document names it (0.230):

```sv
unit mm
use bracket                 // bracket.step (or bracket.stp) beside the document or an ancestor
part := solid(bracket)      // the points of the body the file gives
```

A `use` whose file is a STEP file (its text starts `ISO-10303-21;`, whatever the file is called)
is a **given module**: never read as Solvent, it gives one name, the solid in the file, named by
the module's whole path (`use vendor.bracket` gives `vendor.bracket`, from
`vendor/bracket.step`). That name is a solid, and a set, wherever a solid's name is read:

| written | what it is |
|---|---|
| `part := solid(bracket)` | the body whose stock is the given body: the one object, exported as the file's solid |
| `part := solid({ p \| p in bracket })` | the same solid, to the byte |
| `solid({ p \| p in bracket; p distance(>= 10mm, along: n) std.top })` | the points of it a set's other terms keep (its upper half, 10869) |
| `drill cut part` | a hole drilled in the body made of it (below) |
| `bracket cut pin` | the given body as a body word's tool: `pin` less the bracket |
| `claim every q in pin: q in part` | a containment claim over it |
| `claim every q in part: q in bracket` | holds exactly, `measured 0 (interval [0, 0])`, either way, while `part` is untouched |
| `moved := bracket at(under: std.z) 90deg` | the block turned a quarter about the world's z |

- **Never extend the given body; name the body you make of it.** `drill cut bracket` is E080 —
  "`bracket` is the body a file gives, and it is never extended: name the body this makes of it,
  `part := solid(bracket)`, then `drill cut part`" — and so are `union`, `common` and `bracket and
  { p | p not in drill }`.
- **What is not read is not there.** `use bracket` alone makes no solid (`--step` says "this
  document has no solid to write"); `part := solid(bracket)` makes one object, `part`, in the
  report, the cut list and an assembly's export. However you read it, the objects are what you
  make of it, never the given body beside them.
- **It stands where you read it** (0.339), as a point's coordinates do: the file's origin and axes
  are the world's at the document's root, and the frame's in `in f { … }` or in a component's
  instance standing in one. An `in std.top { … }` moves nothing.

  ```sv part
  component Holder() {
    part := solid(bracket)                  // on the axes of whatever frame an instance is given
  }
  a := Holder()                             // where the file has it
  b := Holder() in f                        // on f's origin and axes, moving as f does
  left := Holder() mirrored(side)           // the mirror image of a
  in f { c := solid(bracket) }              // as b's
  ring 4 about std.z { d := solid(bracket) }    // four, each turned a quarter more
  ```

  Only its own name is placed so. Given to a component as an argument it stays where the call reads
  it, and a set or a body made of it stays where it was made: `in f { solid(part) }` is `part` where
  it is. Under a drawn plane (`lean := plane(…)`, `in lean { … }`), which has no origin and axes of its
  own, it is E106: read it in a frame. Draw what you add in the same frame, at the file's coordinates.
- **Units are the file's, carried to the document's.** A `unit in` document reading a millimetre
  file gets the same body in inches (`part.volume = 1.32654`, for 21738.05 mm³); a file written in
  inches, metres or feet reads to its size.
- **A file of several parts gives each by name** (0.368). `use gearbox` over an assembly:

  ```sv part
  unit mm
  use gearbox                          // gearbox.step: a housing, two bolts, an input shaft of a gear and a key
  use std.solids (cut)

  case  := solid(gearbox.housing)      // one part, where the file stands it
  gear  := solid(gearbox.input.gear)   // through an assembly within the assembly
  first := solid(gearbox.bolt[0])      // parts of one name, indexed in the file's order
  bolts := solid(gearbox.bolt)         // the set of them
  all   := solid(gearbox)              // the set of everything, as one body

  room  := solid({ p | p distance(<= 2mm) gearbox.input })     // 2 mm round the shaft
  room cut case
  ```

  Loose solids in one file are its parts as well, `box[0]` on. **Ask what there is with `--where
  gearbox`**: a line a part, `gearbox.bolt[1], "M6 x 20" in the file; volume 565.487 about (20, 15,
  10)`, the name to write and the file's own. A character no name holds is `_` (`M6_x_20`), a name
  opening with a digit has `_` before it, and one that is a word or a solid's member `_` after
  (`side_`). The index is the file's order, which another program may write otherwise: check it by the
  place. A name the file has no part by is E101, listing those there are; a set whose parts the
  kernel cannot unite is E072 where it is read, its parts read all the same.
  Read in a frame, the assembly moves whole.
- **A file that gives no solid is said once, at the `use`**, E072 in the reader's words:
  `` `shell`: #15: the file holds a shell-based surface model (SHELL_BASED_SURFACE_MODEL) and no
  solid ``, and for an empty `empty.step` `` `empty`: line 1, byte 0: the file does not start
  `ISO-10303-21;` at the end ``; a face the file turned against its own loops is `` …: its outer loop
  turns against the face's sense (…): the face's normal points into the material its edges bound it
  on ``, refused, not healed. Nothing is said of what is made of it; a statement's own faults still
  are.
- **On free-form faces it is swept along a line.** A file's body with a B-spline face, carried by a slide,
  `tall := solid({ p | some t in (0deg, 2.5deg): p in bracket at(under: lift) t })` after
  `lift slides(360mm) std.z`, is built exactly, and is then cut as any solid. Every face has to look along
  the slide, against it or square to it all over. One that turns over within itself is refused when the
  solid is built: `` a face of `bracket` looks along the slide in one place and against it in another: its
  silhouette crosses the face … ``, with the place; so is a slot the slide would close. The sweep holds the
  body it started as, so make the part of the sweep alone.
- **What you export is read back.** `--step` writes nothing the kernel's reader would refuse at
  your next `use` of it: `the STEP file does not read back: the kernel's reader refuses it: …`.
- **Its faces have no names you can write.** `--where bracket` says each by what it is — its
  surface, where that stands, its area, a point of it and what it meets — never by a number the
  file gave it: `cylinder, radius 6, axis (0, 0, 1) through (20, 15, 0), hollow; area 753.982
  about (20, 15, 10); at …; beside 2 planes`. A claim's witness says `` a face of `bracket` ``. **Choose
  one by a condition it meets**, in a set of the faces of the body you made of it (0.316): a point on
  it, taken off that report, or how it lies.

  ```sv part
  part := solid(bracket)
  p := point
  fix((26mm, 15mm, 10mm)) p                                    // on the hole's wall
  wall := { a | a in part.faces; p in a }                      // the faces p is on: the wall
  wall round(r: 1mm) part                                      // its rims
  ```

  To draw something over a face, and not round it, choose it of the file's body, `a in bracket.faces`:
  what is drawn over `part.faces` is joined after every cut (W124, *Bodies*).

  `round(r: 1mm) part` rounds every edge it has. A point on none of the faces is **W122**, with how
  far off the nearest is; one on an edge is on both its faces. Name the face itself: `p in a.side`
  is E103, for a path past a face names none. A face path over a given body that names nothing
  (`bracket.near.side`) is not refused until the solid is built. `use bracket (x)` is E101, and a
  top-level `bracket` of your own beside `use bracket` E071.

  **To change a body the file gives, say the piece of space that changes**, by the sides of the
  faces round it, and put it on the body or cut it (`rust/examples/given/altered_block.sv`). There
  is no word that deletes a face or moves one (#993). With `ends` the faces square to `std.z`, `top`
  the upper of them and `sides` the four round the block:

  ```sv part
  // the hole filled: outside the wall's side, within the two ends'
  plug := solid({ p | p not in wall.side; repeat a in ends { p in a.side } })
  plug union part
  // the hole 2 mm wider in radius
  wide := solid({ p | p distance(<= 2mm, side: inside) wall; repeat a in ends { p in a.side } })
  wide cut part
  // the hole 2 mm narrower
  sleeve := solid({ p | p not in wall.side; p distance(<= 2mm, side: outside) wall
    repeat a in ends { p in a.side } })
  sleeve union part
  // the top 5 mm higher, the hole running up through it
  rise := solid({ p | p not in top.side; p distance(<= 5mm, side: outside) top
    p in wall.side; repeat a in sides { p in a.side } })
  rise union part
  // the top 5 mm lower
  shave := solid({ p | p in top.side; p distance(<= 5mm, side: inside) top
    repeat a in sides { p in a.side } })
  shave cut part
  ```

  Each is one change on its own. The faces named are the one that changes and those it meets, never
  all the body's, so a corner or a pocket elsewhere is no matter. A piece that runs on without end is
  refused, one cut away too. Three things to watch:

  - **A piece is everywhere on those sides.** Two opposite holes of a pipe, one radius about one
    axis, are on the same side of every face round them, so the plug for one fills both. Add what
    tells them apart, `std.origin distance(>= 0mm, along: std.x) p`.
  - **A rounded corner's side is its small cylinder's**, not the corner's: name only the flat faces
    round the change. A round itself is not taken off so: its piece runs on without end.
  - The new face and the old one it goes on from stay two faces.
- **A document is never its own module.** `bracket.sv` saying `use bracket` reads the
  `bracket.step` beside it. `rust/examples/given/bought_block.sv`, beside `drilled_block.step`,
  is the library's case.

`bracket.step` here is a 40 × 30 × 20 block drilled through along z by a hole of radius 6 about
(20, 15); a second hole of radius 3 is drilled at (8, 8):

```sv
unit mm
use std
use std.solids (cut)
use bracket

part := solid(bracket)

in std.top {
  o := point
  fix((8, 8)) o
  hole := circle(center: o)
  radius(3) hole
}
drill := solid(std.solids.Through(face(hole)))
drill cut part
```

```text
$ solventc drilled.sv --where part
drilled.sv: solved
  1 params, 1 equations, structural rank 1; DOF 0
  part.area = 6048.23
  part.bounds.x0 = 0
  part.bounds.x1 = 40
  part.bounds.y0 = 0
  part.bounds.y1 = 30
  part.bounds.z0 = 0
  part.bounds.z1 = 20
  part.drill.hole.area = 376.991
  part.volume = 21172.6
  part: 7 faces the file gives
    cylinder, radius 6, axis (0, 0, 1) through (20, 15, 0), hollow; area 753.982 about (20, 15, 10); …
    …
```

`24000 − 720π − 180π = 21172.57`. `--step` writes it by the core's kernel, the default; with
nothing cut, `part := solid(bracket)` alone exports the file's solid, the same faces on the same
surfaces.

#### Developable panels

**A sheet cut flat and bent to shape comes off flat only where it is developable**: ruled, with one
tangent plane along each straight ruling. Two words of `std` say it — the panel, a set, and its
pattern, a figure — and the core recognises them and builds both exactly:

```sv part
use std
use std.panels
panel := std.panels.Developable(lower, upper)                     // the set: what the panel is
skin := { q | q distance(<= 2mm, side: outside) panel }    // the sheet, 2 thick: its band
reducer := solid(skin)
flat := std.panels.Development(panel, s, d: 1mm) in blank         // its neutral layer, laid flat
flat.f coincident corner                                   // a figure with three freedoms,
line(flat.f, flat.g) parallel edge                         // placed by relations
```

- **The rulings are solved, not paired.** `Developable(a, b)`'s body puts its point on the ruling
  between `m` on `a` and `n` on `b` where one plane touches both (`T tangent(at: m) a`, `T
  tangent(at: n, sense: same) b`, `p in(t in (0, 1)) line(m, n)`). Rails may be lines,
  arcs, circles, splines (in space too), curves — `std.shapes.Ellipse` drawn in a tilted plane — or
  named chains, closed or open.
- **Why `sense: same`.** Through a tangent of `a` two planes touch `b`: the one `b` runs through the
  way `a` does, and the crossing one, a bow-tie that cuts through itself. The body excludes it; no
  seed decides.
- **Corners and ends fan.** At a chain's corner the plane supports it between its two sides, so a
  rectangle to a round is four planar triangles and four cones about the corners; where one rail
  runs on past the other's end, the end fans (a dory's stem and transom).
- **Sides.** The outside is the side `T`'s normal points to, `a′ × (n − m)`: give the rails the other
  way round to turn it — and to turn the pattern face down. A duct whose lower rim runs
  counter-clockwise seen from above, with the upper rim second, has its outside out.
- **The sheet is the band** `distance(<= t, side: outside)` from the panel, measured along its
  normal, so square at its edges; `solid(…)` of it reports volume, faces (`inside`, `outside`, `a`,
  `b`, `start`, `end`) and bounds; STEP refuses it, once.
- **The pattern.** `std.panels.Development(S, s, d: d) in P` lays the layer `d` out (the sheet's
  middle: half its thickness) in plane `P`, outside up, from the ruling through `s` on `S.a` — a
  band's seam. It draws `flat.a`, `flat.b` (curves of `P`), `flat.f`, `flat.g` (the home ruling's
  ends) and the end rulings `flat.start`, `flat.end` (a band's seam, drawn at both ends of its pattern). It has
  **three freedoms** until relations place it; `--where flat` prints each rail's laid length, the
  pattern's area and its box, and `--where panel` its rulings, fans and whether it closes.
- **Refused, once (E080), where `a` is**: rulings that fold (one rail would run back — a rail with an
  S in it seen along the rulings, where the panel turns flat), a ruling along a rail, no root of
  `sense: same`, a band that does not come round, one rail closed and one open. Choose rails that
  turn one way: a hull's chine and sheer each in a plane and convex in it never fold.

The series is [`rust/examples/developable/`](../rust/examples/developable/), its README in reading
order; `dory_panel.svd` is the cut file.

#### Bent sheet

**A part cut flat and bent along lines** (0.357) is one flat outline with a line across it for each
bend. A `std.sheet.Bend` is given the blank, a line and the two edges the line runs between, and its
`body` is the blank with that bend in it, which the next bend is given:

```sv part
steel := {t: 2mm, k: 0.44}                                      // thick, and its K-factor
blank := solid(std.solids.Prism(face(outline, holes: hole), from: -steel.t, to: 0mm))
one := std.sheet.Bend(blank, right_fold, front, back, angle: 90deg, r: 3mm, of: steel)
two := std.sheet.Bend(one.body, left_fold, back, front, angle: 90deg, r: 3mm, of: steel)
two.near_corner distance(60mm, along: one.out) one.near_corner  // 60 over the flanges
one.far_corner distance(25mm, along: one.out) p2                // the right one 25 high
```

- **The line** is drawn on the blank's upper face, from its edge `left` to its edge `right`. All that
  lies on the right of the line as it runs goes with it: up, or with `down: 1` down. `r` is the inside
  radius. Where the blank has other sheet past the line (a plate beside a tab, two tabs in a row),
  `reach: 30mm` is how far past the line the bend takes it, and it is then no wider than its two edges.
- **Make the bends nearest what stays first.** One on what another has bent is made on that bend's
  `flange`, its line carried there from the pattern, its edges the bend's own:

  ```sv part
  up := std.sheet.Bend(blank, first, back, rim, angle: 90deg, r: 3mm, of: steel)
  second_up := std.sheet.Carried(second, up)
  over_top := std.sheet.Bend(up.body, second_up.it, up.carried_left, up.carried_right,
                             angle: 135deg, r: 3mm, of: steel, down: 1)
  ```

  A line two bends out is carried twice: `third_up := std.sheet.Carried(third, up)`, then
  `std.sheet.Carried(third_up.it, over_top)`. A line may be drawn on the flange instead, `in up.flange
  { … }`, where its place is given by the bent part.
- **The flat pattern** is the same drawing with `bent: 0`, every `body` then the blank, so `--flat`
  writes it. `fold in blank.near` marks a bend's line on it (above): a `body` nothing has been done to
  is the blank, and has what is marked on it.
- **Give the finished sizes and let the flat length follow.** `near_corner` and `far_corner` are the
  bend's outside corner, as far in the flat pattern from what stays, and from what is bent, as it is
  when bent. Leave the outline's length unstated and state the size from the corner. Always write
  `along: one.out`: a plain `distance` holds on either side of a corner, and may settle on the wrong
  one. Past 90° the outside faces meet beyond the part, so the corner there is the bend's farthest
  reach, `r + t` past where the bend begins.
- **What is refused** is a claim that fails, with a figure: a hole or a notch across a bend, or a line
  left in the pattern when its sheet has been bent away (`volume(…) gone`); sheet that would be torn, for
  want of a relief or of `reach`, or by an outer bend made before an inner (`half clear(0.01mm)
  kept`); and a flange that passes through the part, even on the way (`volume(…) clash`). The edges a
  bend runs between are straight. The bend's own numbers are claimed first: `angle` past 0° and up to
  180°, `r` not negative, `down` 0 or 1, and `k` from 0 to 1.
- **A hem closed flat** is `angle: 180deg, r: 0mm`.
- **Not built yet:** a hole through a bend.

**Ribs pressed into the sheet** (0.389) stiffen it. The sheet keeps its thickness, so there is no exact
flat pattern: with `bent: 0` the rib adds nothing, and its line or point shows where it goes.

```sv part
bead := std.sheet.Bead(blank, rib, depth: 2mm, punch: 2mm, die: 2mm, of: steel)
gusset := std.sheet.Gusset(one.body, one, at: mid, depth: 8mm, width: 8mm,
                           punch: 1mm, die: 1mm, of: steel)
```

- **A bead** follows `rib`, a line on the blank's upper face between the centres of its two rounded
  ends. It stands `depth` over the face, up, or with `down: 1` down. `punch` is the radius inside its
  crest and `die` the one at its foot; `depth` is at most `punch + die + of.t`.
- **A gusset** goes across the inside of the bend `one`, at the point `at` of its fold. `depth` is from
  the sharp corner the two inside faces would meet in, square to the sloping face, and `width` is that
  face's. `side: 10deg` leans its sides out. `punch` is the radius inside its long edges, and `die` the
  one at its foot, at most 0.95 of the bend's `r`: a limit of what is built, not of sheet metal.
- **What is refused** is a claim that fails: sheet that does not reach all round the rib
  (`volume(…) missing`, `volume(…) off_sheet`), and numbers that cannot be pressed.
- **Not built yet:** a bead that turns, crosses another or runs through a bend. A gusset's
  hole in the back is left with a sharp rim.

`rust/examples/sheet/` has a bracket, a hook that curls under itself, a step and a hem, a tongue between reliefs, and a half plate
with a flange, an ear and a tab in a window, mirrored: `tab.body mirrored(side)`; and a bead and a
gusset.

#### Materials

A material is declared once and named by the solids made of it:

```sv part
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
in std.top {
  rim := radius(20mm) circle(center: std.top.origin)
  disc := solid(std.solids.Prism(face(rim), from: -5mm, to: 0mm)) of steel
}
```

- **The properties** are `E` (Young's modulus) and `yield` (yield strength), both pressures
  (`Pa`, `kPa`, `MPa`, `GPa`); `nu` (Poisson's ratio), a plain number between -1 and 0.5; and
  `rho` (density), a mass over a volume. Each one is optional. **Write the unit** on each one with
  a dimension: `E: 200000` is E103, because a bare pressure is in the document's units, which no
  one means. There is no single-word unit of density, so write `7850kg / 1m^3` or
  `2.7g / 1cm^3`.
- **How it fails** (0.297) is a word, `fails:`, that a `safety` of anything made of it is judged by:
  `vonmises` (what a material that does not say fails by) and `tresca` read `yield`; `mohr`
  (Coulomb–Mohr) is for what breaks rather than yields, and reads `tension` and `compression`, both
  positive. `safety` is written the same for all three:

  ```sv part
  iron := material(E: 110GPa, nu: 0.26, tension: 200MPa, compression: 700MPa, fails: mohr)
  ```

  Judge cast iron, concrete or stone by `mohr`: von Mises counts a push as harshly as a pull. A
  strength the criterion reads and the material does not state is no answer, and is named. Another
  word is E103.
- **`of`** follows a `solid(…)` declaration, as `in` and `hint` do. It names a material in scope.
  Naming anything else is E103. A material can be passed to a component as a `group` formal
  (`component Plate(m: group, …)`, then `of m`).
- `steel.E` reads as a number with its dimension, the way a group's members do. `steel.E / 1GPa`
  is 200.
- Nothing is solved for a material. A frame's analysis reads one (below); nothing reads a solid's
  yet (#510). `solventc` prints each material and what is made of it: `material steel: E 200GPa,
  nu 0.3, …, of disc`.

#### Sketching on a face

A face of a solid names a **set**: the face, bounded by its edges. Its **`.surface`** is the
surface it lies on. A prism's faces are `b0.near` and `b0.far` (the caps at its higher and lower
extent) and `b0.ab` (the side swept from edge `ab`), reached through a body as `body.b0.near`. A
plane lies on a face by touching its surface at its own origin:

```sv part
b0 := solid(std.solids.Prism(f0, from: -20, to: 0))
v1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (10, 20, 10))
v1.origin in boundary(b0.far.side)
v1 tangent(at: v1.origin) boundary(b0.far.side)
```

Draw on `v1` (`in v1 { … }`) and extrude again; change `from: -20` and everything on `v1` follows.
`v1` keeps four freedoms (where its origin sits, how its axes turn); hold them as anything else.
In the workspace, right-click a face and choose Constrain to plane: it writes these statements,
or picks a plane already lying there, and what is drawn after is drawn in it, in its `in` block.
On a face a revolution sweeps the plane touches it where you clicked. The cut ends of a partial turn,
a loft's ends and walls and a drafted side are held the same way.

A revolution's faces are the sides its edges sweep, `boss.rim`, and a **point** is put on one the
same way (0.266): `q in boundary(ring.section.side)` holds `q` to the torus the circle `section`
sweeps, with two freedoms left, and it follows the ring's sizes. A straight edge sweeps a cone, a
cylinder or a flat; a circle or an arc a torus, or a sphere where its centre is on the axis. The
relation it stands for is `q in(about: spindle) section`, which may be written with no solid
drawn: `about:` a line or an axis in the edge's plane. A plane touches one as it touches a flat face,
by the same two statements. In the workspace, right-click a face, flat or turned, and choose Point
here: it writes the point and its `in`.

A face family's faces — a loft's, a sweep's along a path — are what its section's edges sweep, named
under the instance, and its caps `start` and `end` (0.270):

```sv part
q := point hint((11mm, 20mm, 3mm))
q in boundary(body.sec.bc.side)              // on the wall the section's edge bc sweeps
v1.origin in boundary(body.end.side)         // a sketch plane on the far cap
v1 tangent(at: v1.origin) boundary(body.end.side)
```

`q` stands on the edge at a station of its own, its number one more unknown, begun at the place on
the path nearest `q`: two freedoms are left. The wall runs on past the caps as a prism's side does.
A point on
two walls is on the edge between them. A plane touches a wall at a point said to be on it, by the same
two statements, in either order (0.364):

```sv part
v1.origin in boundary(body.sec.bc.side)
v1 tangent(at: v1.origin) boundary(body.sec.bc.side)
```

This is read along a line, an arc, a spline, weighted or not, or a helix (`std.stations.On`,
`OnArc`, `OnSpline`, `Minimal`, `Helix` and `OnHelix`). `On` and `Minimal` carry their frame along
the path, so a wall of theirs is read where the path lies in one plane and `up` is square to it, or
where the path is straight (0.371). Along any other, how far the frame has turned is integrated
from where the family stands, and the wall is refused (E040): stand the section by `OnHelix` or
`OnSpline` where one fits.

On a family run over a chain, a wall is one name over every link, and a point is on the link it
starts nearest (0.371), so seed it by the link you mean:

```sv part
p := point hint((10mm, 4mm, 0mm))            // beside the first link
p in boundary(pipe.bc.side)
q := point hint((41mm, 35mm, 0mm))           // beside the third
q in boundary(pipe.bc.side)
```

The wall read is that link's, run on past its joints. `pipe.start` and `pipe.end` are the two ends
of the chain. A plane drawn lying flat turns as it is brought to a wall, and may slide along it:
say which way it starts out, `plane(u: hint(dir: (0, 0, 1)), v: hint(dir: (1, 0, 0))) hint(origin:
…)`.

A turn that stops short has two flat ends to sketch on (0.280): `boundary(part.start.side)`, the
face as drawn, and `boundary(part.end.side)`, where it stops, whichever way it turns. So is a
drafted prism's straight side, which leans, where the prism stands to one side of its face's plane.
A prism's side over a circle or an arc, `boundary(boss.rim.side)`, is the cylinder it is: a point
stands on it, a plane touches it by the same two statements and a claim reads it (0.317); drafted,
it is a cone, and the same is read of it (0.356). On its side over a spline, or on what a spline
sweeps about an axis, a point stands at a place on the curve the solve finds, and a plane touches it
at a point said to be there, by the same two statements in either order (0.356). A claim is not read
of one of those yet.

A side is named as the solid names it, through a chain or another component's loop
(`face(outer.loop, holes: bore.loop)` has the sides `plate.ab` and `plate.bore.loop.ab`).

**A line on the face** (0.303) — a score, a bend line, where a rib is welded — is said to be in the
face itself, named bare, its edges and holes counted:

```sv part
score in plate.far                            // a mark on the part: it goes with it
claim score in plate.far                      // checked, and nothing more
```

The first lays a drawn line, arc, circle or spline in the flat face's plane, adding nothing where the
view it is drawn in is that plane already, and marks the part with it: `--step`, `--step-assembly` and
`--gltf` write it beside the solid, named `score`, once for every instance and reflected in a mirrored
one, and `--flat` draws it on the part's outline, on a layer of its own (`MARKS`, or `MARKS_FAR` on
the face turned away). State it on the finished body's face, not the stock's it was cut from. A layout line that only
lies in the face is written nowhere. The second is judged and marks nothing, and reads a cylinder,
cone, sphere or torus too. Either way, off the face is said with where:

```text
  score in plate.far — broken: it leaves the face at (60, 10, 0), over its edge with plate.bc, and comes 20 mm off it
```

A component that repeats its scores, itself repeated, has them by two indices
(`m[0].score[1] in body.far`); a part marked inside its component is marked in every instance. The
sides of a face given by corners are its straight runs in order, `body.close0`, `body.close1`, … —
name the edges and the sides have your names. A set of faces on one surface is a face here:
`wall := { a | a in body.faces; p in a }`, `score in wall`. On one of several surfaces a curve is
claimed, `claim score in flats`, and not stated (0.340). On a body a file gives a line is claimed so
and not yet stated.

A line drawn or held in another plane beside the face is E040, saying how far off; draw it in a view on the
face. Mark a drill centre by a small circle.

Refused (E040): a point in the bare face (write `boundary(….side)`), a curve stated in one that is
not flat (claim it), a `Through` cutter's caps (its ends are known only once the drawing is solved),
an edge with no name, the ends of a whole turn, a side over a spline drafted or one either side of
its face's plane, a wall of a family whose frame twists along its path, a claim of a family's wall,
of a side over a spline or of what one sweeps about an axis; and the faces of a motion's sweep. A
mirrored part's curved side is drawn on inside its component.

#### Rounds and chamfers

`use std.rounds (round, chamfer)`:

```sv part
block := solid(std.solids.Prism(outline, from: -12mm, to: 0mm))
block.near round(r: 2mm) block       // every edge where the near face meets another of block's
block.far chamfer(d: 1mm) block      // the far rim, a flat 1 along each face
round(r: 1.5mm) dish.pocket          // every edge among the pocket's faces
pad.boss round(r: 3mm) pad.plate     // where the boss stands on the plate
```

- `A round(r: …) B` rounds every edge where a face of `A` meets one of `B`: a convex edge loses what
  a rolling ball cannot reach, a concave one is filled, three meet in the ball's corner.
  `round(r: …) X` is every edge among `X`'s faces. `chamfer(d: …)` cuts flat, `d` along each face.
- `A` and `B` are **face paths**: `block` (every face), `block.near` (one), `pad.boss` (every face
  the boss gave), `pad.plate.near`, read from the solid through its operands' names, never by
  suffix. Faces that do not meet make nothing; a face a Boolean ate names nothing.
- **Both faces are one body's** (0.223): an edge is where two faces of one body meet, so
  `wall.far round(r: 2mm) plate.near` of two solids is E103.  Where both are unioned into `part`,
  write them through it — `part.wall.far round(r: 2mm) part.plate.near` — as the refusal says.
- **One copy of a pattern** (0.157): an operand written in a `repeat` or a `ring` is named with
  its copy's index, as `--where` reports it — the hole the second drill cut is
  `flange.drill[1].hole`. `flange.cd chamfer(d: 1mm) flange.drill[1]` chamfers that one hole
  (`drill[i]` in a `repeat`); `flange.drill` is every copy's.  In a `repeat` within a `repeat` a
  copy has an index of each, the outer first (0.322): `flange.drill[i][j]`.
- **An operand is its whole path** (0.203): `hub.body union part` puts the hub's faces under
  `part.hub.body` (`part.hub.body.ab`, …), apart from `spine.body`'s, so `part.spine round(r: 3mm)
  part.hub` rounds where the two meet — no wrapper solid each. An instance a `repeat` makes carries
  its copy's index: `joint.pad union part` in the block's body is `part.joint[0].pad`, …;
  `part.joint` names every copy's. `--where part` lists the names exactly as a round takes them,
  and a path naming no face of its solid is **W116**, with the steps its faces are named by.
- **A round that selects no edge says so** (0.225): a round or a chamfer takes the edges where its
  faces meet, convex and concave alike, so one whose faces meet nowhere (`part.near round(r: 1mm)
  part.far`), only along a tangent seam (a line running on into an arc), only at a corner, whose
  faces the body took in (a block unioned inside it), or that names one face (`round(r: 1mm)
  part.near`) makes nothing — **W120** at the statement, saying which and why. Each statement of a
  component's body is judged by itself, and one in a `repeat` by all its copies: it is said where the
  round is written, naming the instances it makes nothing in. Two
  solids' faces lying flush in one plane stay two faces after a `union`, each its own solid's, with an
  edge between them: give the set both (`{ a | a in part.faces; … }`) where a round is to run along
  what looks like one. A face with an edge
  of no length (two coincident points joined by a line) is said once **at the face**, naming the
  edge and its points; the prism of it and every round over that say only that they are not built
  (N080).
- **Pick edges by the faces they lie between** (0.204): a word takes every edge where its faces
  meet, so the sets of faces it is given choose. Two faces both along a direction meet in lines along
  it, so the edges in plan of a part drawn in plan are
  `sides round(r: 3mm) wall`, `sides := { f | f in hub.bar.faces; f parallel std.z }` and `wall :=
  { g | g in hub.post.faces; g parallel std.z }`, and the arc where the post rises from the bar's top is left sharp
  (`rust/examples/rounds/hub.sv`); `f perpendicular std.z` keeps the faces square to it, and
  `f != hub.bar.near` leaves one out by name. Never split a solid to leave an edge unnamed.
- Each acts on the body after its other terms: a round reads the faces the cuts and unions left,
  and not another round's — unless it names that round, or rounds a solid of the rounded body
  (both below). Two rounds that name nothing of each other each read the body before either,
  whichever line comes first: where their edges meet at a corner each runs to the sharp corner
  and the two cross there, a mitre.
- Where two faces meet tangent there is no edge: a chain of tangent edges (an obround's foot, a
  rounded pocket's rim) is rounded as one run. A run that ends on a face it does not round is
  carried on past its edge's end and cut off by that face, however the face stands. A slot that
  cuts the edge in pieces ends each piece on its walls (0.209: each point is read against the
  piece nearest it), so a fillet stops flush either side of the slot. A face going on tangent
  from the edge's face ends the run unless the round goes on round it (0.229): a deck's corner arc
  running into a side flush with the block it stands on ends its foot's fill on the block's side.
  A run going on across a seam ends where the tangent chain ends, so a boss or a hole there keeps
  the round off it, and a boss's wall turning back over a run ends it. A round along one arc of a
  chain of tangent arcs (one lobe of a drum) ends square in the plane through each seam and both
  arcs' axes.

- **Name a round to compose over it** (0.149): `bevel := plate.rim chamfer(d: 4mm) plate.far` puts
  its faces under the name (`plate.bevel.taken.flat`, `plate.bevel` every face it made), and a
  round that names them reads the body as that one leaves it: `plate.bevel round(r: 1mm) plate`
  rounds the two edges the chamfer made, whichever line comes first. A round's face is
  `taken.round`, a chamfer's `taken.flat`, as `--where` lists them. Two named rounds' faces stay
  apart; written bare, every round's are `taken.round`. Rounds that name each other are E041.
- **Round over a rounded body by rounding a solid of it** (0.210). A box whose upright edges are
  rounded, its top rim then rounded all the way round — along the straight edges and round the
  arcs the first round left, one tangent run:

  ```sv part
  sides := { f | f in box.faces; f parallel std.z }
  round(r: 5mm) sides
  part := solid(box)                       // the box as its rounds leave it
  part.box.near round(r: 1mm) part.box     // the top against every face of it, the rounds' too
  part.box.far chamfer(d: 1mm) part.box
  ```

  `part.box` is every face of the rounded box, the sides and the faces the round made
  (`part.box.taken.round`), so the top is paired with all of them (`rust/examples/rounds/rim.sv`).
  Where an upright is concave (a block with a tab, an L) its fill ends flush on the top in a cap
  of its own name (`part.vs.filled.near`); the top takes in the caps lying on it, so the same
  statement goes round each fill's arc too, and the rim is rounded all the way round. A cap named
  alone (`part.vs.filled.near round(r: 1mm) part.vs.filled.round`) is that arc alone.
  Written on `box` itself (`box.near round(r: 1mm) box`) the rim would read the box before its
  corners were rounded. With the first round named (`vert := f round(r: 5mm) g`), `box.near
  round(r: 1mm) box.vert` rounds the four arcs alone, where the top meets `vert`'s faces.
- **Every edge of a part: "all edges R1.5", "break all edges"** (0.226). `round(r: 1.5mm) part`
  is every edge among the part's faces, and on a plain block, or one with a through hole, that is
  all it takes. A step, a pocket, a slot or a boss, though, makes a vertex where edges of both
  turns meet: a step's floor meets its wall in a concave edge between two convex edges of the
  block's side; a pocket's upright is concave between two convex edges of the top; a boss's
  upright is convex between two concave edges of its foot. The surface is smooth there only where
  that edge, alone in its turn, is rounded first and the others are rounded round it — so write
  the note as the features' own edges first, then every edge on a solid of what they leave:

  ```sv part
  stepped := round(r: 1.5mm) part.step     // the step's floor into its wall
  pocketed := round(r: 1.5mm) part.pocket  // the pocket's uprights and floor
  bossed := round(r: 1.5mm) part.boss      // the boss's uprights and top
  whole := solid(part)                     // the part as those leave it
  round(r: 1.5mm) whole                    // every edge: the side's round goes round the step's fill
  ```

  Name each first statement: written bare, their rounds' faces share one name, and a round over
  them can read one feature's against another's (refused, saying to name them). Where an edge is
  alone in its turn at one end and not at the other — two steps meeting at a corner, the upright
  between their walls over two floor edges each alone at the block's side — the order has a level
  more: at each vertex of both turns its lone edge goes before the other two, so the upright, then
  the floor into each wall, then every edge, each level on a solid of the one before (that one is
  not built yet: the top over the upright reads a chain running on through the fill at its foot).

  Each side's rim then runs round the step's fill as a ring, the top's rim round each upright's
  fill, a boss's foot round each upright's round (`rust/examples/rounds/stock.sv`). Written as one
  `round(r: 1.5mm) part`, every edge reads the sharp part, and at such a vertex the cut and the
  fill touch along a line: the export refuses it naming the vertex, its faces and each edge's
  turn, and the edge to round first. Where one edge of the part cannot be rounded, the whole
  statement is not built, and the refusal names the two faces that edge lies between
  ("where `rod.near` and `rod.rim` meet"); to leave it out, pick the edges by the faces they lie
  between (above). A chamfer of every edge at such a vertex is not said yet.

  A round over a whole body walks its edges and corners (0.229), so it takes as long as its edges,
  not the cube of its faces. `solventc --progress` says what it runs over as it starts — ``
  expanded `round(r: 0.5mm) whole` over 10 faces of `whole`, of which 24 pairs meet and 16 threes
  meet each other `` — and a statement that would pass the expansion's limit is refused at once,
  saying so: `` E103: `repeat a in whole { …` over 22 faces of `whole`, of which 60 pairs meet and
  40 threes meet each other, would make about … `` and "run it over fewer faces at once": a
  feature's faces (`round(r: …) part.pocket`), or two faces' (`A round(r: …) B`).
- **A corner too nearly tangent** — two faces meant tangent but drawn to coordinates rounded off
  it, a few millionths to a few ten-thousandths of a radian apart — is refused by its faces, round
  and chamfer alike: "too nearly tangent a corner for this kernel to chamfer at 2mm against …".
  State the tangency (`a tangent b`, a chain's `-> tangent` joint), or make the corner plainly a
  corner.
- **The ball and the flat follow a face across a seam**: where the far face goes on tangent into
  a rim's round, a chamfer at a boss standing near the rim lands its leg on the round
  (`F.smooth`, a face's surface carried across its tangent seams). Where the leg or the ball
  reaches such a seam beside its edge the round is read point by point, not built exactly.

They are written in Solvent (`rust/lib/std/rounds.sv`), from region bodies you can write yourself
(`rust/examples/rounds/by_hand.sv` rounds one edge in about twenty lines):

| written | means |
|---|---|
| `p in block.near`, `p in block.near.side` | the face itself; the side of the surface it lies on that its material is on |
| `p distance(<= d) block.near` | the material's side grown by `d` |
| `p in block.near.smooth`, `distance(p, block.near.smooth)` | the same of its surface carried on across every tangent seam, the nearest piece's |
| `p distance(<= 1mm) block.near` | within 1 of the face, bounded by its edges |
| `p distance(>= r) boundary(block.near.side)` | at least `r` from the whole surface |
| `distance(p, f1) + distance(p, f2) <= 10mm` | a bound on measurements (an ellipsoid by its foci) |
| `crease := { q \| q in a; q in b }` | the edge where faces `a` and `b` meet |
| `angle(a, b, at: p) <= 180deg` | at a convex edge (the material's angle there) |
| `p in crease.ends` | stopped by the faces the edge ends on (none at a tangent seam the round goes on across; an edge in pieces, the nearest piece's) |
| `meeting := { q \| q in boundary(a.side); q in boundary(b.side); q in crease.ends }` | where the surfaces meet, short of where the edge ends |
| `wall := { q \| q in boundary(a.smooth); q in crease.reach }` | the surface of `a` no farther than `a` reaches beside the edge: short of a convex edge it ends at with nothing beyond, so `c distance(>= r) wall` is, past a low wall's top, the distance from that top edge |
| `repeat a in A { others := { b \| b in B.faces; b != a }`, then `repeat b in others { … } }` | a copy per pair of faces that differ |
| `{ c \| c in A.faces; c in B; c != a }` | the faces of `A` that are among `B`'s, and not `a` |
| `{ b \| b in B.faces; b != a; b meets a }` | those that share an edge or a corner with `a` |
| `top := { a \| a in part.faces; a perpendicular std.z }` | a set of faces: those of `part` each condition holds of (0.316) |
| `top round(r: 1mm) part`, `repeat a in top { … }`, `a not in top` in another set | the set, wherever a path naming faces goes |
| `q in wall.side` | the side of a set's one surface; E040 where its faces lie on several |
| `a parallel std.z` in a set | face `a` runs along `std.z` (`perpendicular`: a plane square to it) |
| `p in a` in a set | the drawn point `p` is on face `a` (0.291) |
| `radius(a) == 3mm`, `area(a) > 100mm^2` in a set | what face `a` measures: the radius of a cylinder or a sphere, any face's area (0.318). A plane, a cone or a torus has no one radius and is chosen by no comparison of it, `!=` included |
| `every b in flats.faces: area(b) <= area(a)` in a set | the condition holds with `b` each face of the set `flats` in turn, `a` among them: here `a` is the largest (0.319). `.faces` is written, `flats` alone being points; a face a Boolean ate is passed over; in `and` and `or` it goes in parentheses |
| `when a meets b { … }` | E100: a `when` asks nothing of faces; name the set and `repeat` over it (0.316) |
| `taken := solid(run)`, `taken cut A.body` | a solid of a set, cut from the body `A`'s faces are of |

`.ends`, `.reach`, `.surface` and `.body` are members only past a set or a solid where nothing declared
takes the name. A drawn point may not read a bare face (draw on `.surface`), though a drawn curve may
(`score in block.near`, Sketching on a face), and a bound on
measurements stands only in a region's body. In a region's own body,
`p in std.rounds.Rounded(wall, top, r: 1.5mm)` and `std.rounds.Chamfered(wall, bottom, la: 1mm,
lb: 1mm)` round or chamfer between two of its bounds, built exactly where the region is a
revolution. `rust/examples/rounds/` and its README walk them.

**A solid grown** (0.194). `window := std.rounds.Grown(uno.usb_plug, d: gap)` is the plug's room
grown by the print's gap all round, a solid of its own (`window.body cut frame_part`), so a
clearance is the part's own body grown, never its sizes written again with `± gap`. Its edges and
corners are rounded by `d`; a negative `d` shrinks the body, and `d: 0mm` is the body. It is the
language's own words: `{ p | distance(p, within) <= d }` over `within := { c | c in B }`. Grown,
it is built exactly where the body's faces are planes and cylinders meeting in convex edges at a
prism's corners — a box, a post, a hex bar, a plate with a bore, a body of several such pieces — or
planes meeting in concave edges — an L, a step, a slot, a pocket — or at a foot: a boss standing
square on a plate, a post standing on it, a bore's floor.  A cone or a sphere, or a face narrower than
the reach is read point by point, and an exact export (`--step`, `--stl`) says so by name.  Shrunk
it is a sealed shell's cavity, built from any solid, spline walls among them, and each of its faces
is called for the one it lines: a well sunk in a hull is `inner := std.rounds.Grown(form.body, d:
-shell)`, `well := solid(inner.body)`, and `well.inner.body.a round(r: 0.6mm)
well.inner.body.transom` rounds it up a corner (0.271).

**A body shelled** (0.198). `use std.rounds (shell)`:

```sv part
tray.top shell(t: 2mm) tray      // hollowed to walls 2 thick, open through the top
shell(t: 1.5mm) float            // sealed: a hollow inside, every face closed
```

- `A shell(t: …) B` keeps of the body `B`'s faces are of only what lies within `t` of one of its
  faces not among `A`'s; `shell(t: …) X` only what lies within `t` of everything outside `X`.
  `A` is one face path: one face, or every face one operand gave (`pan.pocket`).
- Each wall is its face moved in by `t`: where the outside's edge is convex the inner faces meet
  sharp, where it is concave they are rounded by `t`. At an open face's rim the walls run on to it,
  and round it by `t` where the hollow reaches past a wall's edge: a boss standing on an open top
  keeps a quarter round about its foot.
- It acts on the body after its other terms, as a round does: a boss the body carries is shelled
  with it, hollow inside. Add something *inside* the hollow by naming the shelled body first, as
  for a pocket (`inner := solid(tray)`, then `rib union inner`).
- It is the language's own words: the cavity is `{ c | c in B }`, each kept face's wall `{ p |
  p distance(<= t) w }` cut from it, and the cavity cut from the body.
- It is built exactly where `B` is a prism of lines and arcs — any section, an L, a hopper, a
  rounded enclosure, a cup — with what is cut from it (a pocket, a bore: the shell runs round it),
  and where its faces are planes and cylinders meeting at corners of three faces with bosses put
  on it (a plinth, a chimney: a boss open at its top, a turned can). `rust/examples/shells/` walks
  every case. The prism's inner faces are named under the cavity for the
  faces they line (`….cavity.south`), the rounds in reflex corners `round`. A wall standing on a
  face left open (a boss on an open top), a turned or drafted body with a boss, or a face of a cut
  left open is read point by point, and an exact export (`--step`, `--stl`) says so by name.

**Rounds taken off** (0.394). `use std.rounds (sharp)`:

```sv part
walls := { q | q in part.faces; (q in part.block.south or q in part.block.east) }
blend := { q | q in part.faces; on_blend in q }     // the round, told by a point on it
walls sharp blend                                   // the edge sharp again, its walls run on until they meet
tip := solid(part)
tip.part.block.south round(r: 8mm) tip.part.block.east   // and rounded anew
```

- `W sharp R` is the body the faces are of without the rounds `R`, each run back to the edge or the
  foot its two walls make. `R` lists every round taken off and `W` the walls they lie between: a
  round that goes on into a face in neither is refused, naming it.
- It acts on the body after its other terms, as a round does. Round the edge again over a solid of
  the result, as above: a second term reading the same faces of the same body is refused.
- The walls keep their names, and each is one face.
- A wall that is a file's spline ends where its round began. It is run on along its tangent there,
  and a note says so every time (N081): the file does not say how the surface went on.
- Where the walls do not meet past the round the whole word is refused. Nothing is approximated.

#### Reports and refusals

`--where body` lists volume, area, bounding box and each face's area under its document name,
through the operand it came from:

```text
$ build/solventc plate.sv --where body
plate.sv: solved
  9 params, 9 equations, structural rank 9; DOF 0; 3 components: DOF 0, 0, 0; 2 rigid cluster(s) in the distance graph
  body.area = 11585.4
  body.bore.hole.area = 942.478
  body.bounds.x0 = 0
  body.bounds.x1 = 60
  body.bounds.y0 = 0
  body.bounds.y1 = 30
  body.bounds.z0 = 0
  body.bounds.z1 = 40
  body.stock.ab.area = 1800
  body.stock.bc.area = 1200
  body.stock.cd.area = 1800
  body.stock.da.area = 1200
  body.stock.far.area = 2321.46
  body.stock.near.area = 2321.46
  body.volume = 69643.8
```

Each number is the exact solid's, a face's as the whole's, so the faces add to the body. A body that
could not be built exactly, or that is read point by point, is measured by a mesh of it, near and not
exact, and the report ends by saying so: ``note: the volume and the areas of `body` are read off a
mesh of it, near and not exact``. The box is always the mesh's.

A face a Boolean consumed keeps its name with no area. `--stl PATH` writes binary STL, `--step
PATH` an exact B-rep; `--solid NAME` picks which. Views and dimensions of solids are asked for in a
`.svd` ([Solvent Drawing](solvent-drawing.md)); generated dimensions there are readings, not
statements.

| written | reported |
|---|---|
| `face(ab, cd, bc, da)` | E080 — "`ab` and `cd` share no point: a face is a loop, walked in order" |
| `face(a, bc, d, -> close)` | E080 — "`bc` meets neither of its neighbours" |
| `face(ab, hole)` | E080 — "a circle is a whole loop: it stands in a face by itself" |
| `face(a, b)` | E080 — a loop that does not come back closes with `-> close` |
| `solid(sec)` | E080 — "a body is made of solids, and this is a face" |
| `solid(sec, depth: 3mm)` | E001 — "a solid is the points of a set, and `solid(…)` takes no labels (#737): write `solid(std.solids.Prism(sec, from: -3mm, to: 0))`, with `use std.solids`" |
| `sweep(ball over t in (0deg, 90deg), under: turn)` | E001 — "`sweep(…)` is retired (#737): a solid is the points of a set, and what this sweeps is `solid({ p \| some t in (0deg, 90deg): p in ball at(under: turn) t })`" |
| `solid({ p \| p in k })`, `k` an instance | E040 — "`k` is an instance of a component, not a solid: its solid is `k.body`" |
| `solid(std.solids.Revolution(sec, about: std.y))`, face on `std.front` | E081 — "`std.y` runs square to the face's plane, and a face turned about it slides on itself and sweeps no volume" |
| `pin := solid(std.solids.Through(sec))`, cut from nothing | E080 — "`pin` is a prism through everything, which only the bodies it is cut from bound: cut it from one (`pin cut body`), or bound it by two ordinates" |
| `solid(std.solids.Prism(sec, from: 5mm, to: 0mm))` | E080 — "no point is at least `5mm` and at most `0mm` along the section's normal, so the prism's set is empty: write the lesser ordinate `from:`" |
| `x cut y` and `y cut x` | E041 at the second — "`x` would be made of itself" |
| `x coincident y`, two solids | refused: material is added with `union` |

#### Load scenarios

A `scenario` states a load case over the solved drawing: supports, loads and requirements, one
per line. It stands at the top of the document (or in its `preview`), reads the document's names
and numbers, and adds no geometry and no row. A frame's requirements are answered and judged
(below), and so are a solid's read in its plane; a solid read in three dimensions is not analysed
yet (§9.11).

```sv part
scenario lift {
  fixed plate.west                       // a face path; `pinned X` holds without turning
  load tip (0, -500N, 0)                 // a force, world axes; or `load tip 500N along: down`
  deflection(tip, along: down) <= 0.5mm  // a bound
  safety(plate) == 2                     // a driving row: one scenario's may drive
}
scenario overload: lift {                // lift's supports and loads, then these; either first
  pressure plate.near 2MPa
  claim mode(plate, 1) >= 120Hz          // judged, never solved for
}
```

| written | reported |
|---|---|
| `patch := point` inside | syntax — a scenario adds no geometry: draw it in the body |
| `load tip (0, -5N)` | syntax — a load's vector is `(x, y, z)`; in a plane use `along:` |
| `load tip (0, -5mm, 0)` | E103 — a force is a `Length·Mass·Time^-2` (`N`) |
| `pressure tip 1MPa` | E040 — a pressure is on a face |
| `fixed std.front` | E040 — applied to a point, an edge, a face or a solid |
| `claim deflection(tip) <= u` | E040 — `u` is an unknown; a scenario's numbers are stated |
| `== v` in two scenarios | E106 — state the second a claim |
| `scenario a: b` and `scenario b: a` | E041 — it extends itself: let one of them extend no other |
| a scenario in a component | syntax — at the top of a document |

#### Frames

A frame is drawn on the lines its members run along, and analysed under a scenario (§9.11):

```sv part
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
b := 25mm
h := 50mm
in std.front {
  foot := point
  end := point
  fix((0mm, 0mm)) foot
  fix((1000mm, 0mm)) end
  span := line(foot, end)
}
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
arm := beam(span, A: b * h, Iy: h * b^3 / 12, Iz: b * h^3 / 12, J: 0.229 * h * b^3,
            Sy: h * b^2 / 6, Sz: b * h^2 / 6) of steel
scenario tip_load {
  fixed foot
  load end 1kN along: down
  claim deflection(end, along: down) <= 7mm   // solventc: … is 6.4mm: claimed <= 7mm, kept
  claim safety(arm) >= 2
}
```

- **The section** is stated in each member's own axes: x along it, z the normal of the plane its
  line is drawn in. `Iz` is its second moment bending in that plane, `Iy` across it, `A` its area
  and `J` its torsion constant — all four required; `Sy` and `Sz` (section moduli) only where a
  `safety` is asked. Write each from the section's sizes, or as a number of its unit:
  `65104mm^4`. A beam may name
  several lines: `beam(left, top, right, …)`.
- **Joints** are where members' ends meet, or an end lies on another member; a point the scenario
  names on a member (a load's) cuts it there. Every joint is rigid.
- **What is answered**: `deflection(p[, along: d])`, `mode(arm, n)`, `buckling(arm)`,
  `compliance(arm)`, `safety(arm)` (yield over `|N|/A + |My|/Sy + |Mz|/Sz`, or its
  material's `fails:`). `load arm 2kN along:
  down` spreads a force along the beam; `accelerate arm (0m / 1s^2, 0m / 1s^2, -9.81m / 1s^2)` is
  its weight. A claim is judged, never solved for: `solventc` prints its value and `kept` or
  `refuted`.
- **A driving deflection sizes the frame**: `deflection(end, along: down) == 4mm` at a joint is a
  row of the drawing. Declare what it sizes, `param h: Length hint(40mm)`, and read the section
  over it (`Iz: b * h^3 / 12`, any formula); or let it place a joint (`foot distance(len) end`,
  `len` an unknown). `solventc` prints `driven == 4mm, held` and the unknown's value. `along:` is
  an axis or a line the drawing holds.
- **A mass is the drawing's, not a scenario's**: what a body is made of answers no load, so it is
  written beside the scenarios, never in one — with `use std.measures (mass, volume)`,
  `mass(10kg) arm` (or `volume(1200cm^3) arm`) is a row over the beam's members, or a member's
  line, sizing an unknown the area reads (`A: b * h`) or placing a joint, with no support and no
  load; beside a driving deflection it sizes a second unknown, as `weighed_cantilever.sv` finds a
  section's width and depth, and alone it sizes a whole frame (`mass_budget_frame.sv`); over a
  prism it sizes a hole (`lightened_web.sv`) or places a point (`sized_gusset.sv`), and over a
  turned or cut solid moves its faces (0.180). `claim mass(<= 2kg) arm` (`>=`, or a number alone) is judged after the
  solve; a bound is a claim's alone. `solventc` prints each: `mass(10kg) arm: 10 kg ± 0 kg == 10
  kg: driven, held`. A body a file gives, its faces meeting only to the file's tolerance, says after
  the `±` what the gaps can hide, and a claim nearer its bound than that is **undecided**, neither
  kept nor refuted (0.363). Any other driving requirement (`mode(arm, 1) == 30Hz`) is only judged yet. The library
  shows each: `sized_cantilever.sv` (a depth),
  `reach_cantilever.sv` (a length), `shelf_bracket.sv` (two members, a load spread along the arm)
  and `portal_frame.sv` (a tube's diameter, a point on a member, the frame's weight).
- **Where a body is made** (#953): `g centroid hull` puts a declared point at the centroid of a
  solid's volume (or of a face's area), `g centerofmass boat` at a body's centre of mass — of an
  instance, every body under it, each by its density — and `area(A) hull.water` and `moment(i: I,
  about: centreline) hull.water` measure a face. Each is a row stated and judged claimed, as
  `volume` is; a stated number may read an unknown (`area(L * w) hull.water` finds `w`). A hull in
  water is the hull kept within a half-space, built exactly:

  ```sv part
  param T: Length hint(30mm)
  water := std.sets.HalfSpace(keel, std.z, d: T)
  immersed := solid({ p | p in hull; p in water })
  volume(L * B * 40mm) immersed      // finds the waterline T
  g := point hint((100, 0, 20))
  g centroid immersed                // the centre of buoyancy
  claim moment(i: L * B^3 / 12, about: centreline) immersed.water
  ```

  The waterplane is `immersed.water`; a second moment is about a line, so for BM name the
  centreline in the waterplane (its points `T` above the keel). A hull of panels is the solid its
  closed shell encloses — the developable sides and the faces that close them, each drawn:
  `shell := { q | q in bottom or q in port or q in starboard or q in deck or q in bow or q in
  stern }`, `hull := solid({ p | p in shell.side })`, its faces `hull.port` and so on. A shell
  that does not close says the edge it is open at. Its waterline is driven as a box's is, its
  panels held; a panel whose rails the solve moves is E040.
- **An integral, written bare** (0.222): every word above is `std.measures`'s, an equation of
  integrals, and a document may write its own. `integral(EXPR over p in S)` integrates over a
  solid, a face of one, a face drawn (below), a beam or an instance's bodies, its body reading the point only through
  `distance(p, X)` (to a point, a line, an axis or a plane), `distance(g, p, along: std.x)` (the
  signed ordinate) and `density(p)`; either side of `==` is arithmetic over integrals, numbers and
  declared unknowns, and it drives as a measure word does (`claim` it to judge it, `<=`/`>=`
  claimed only). A boat floats where it weighs the water it displaces, one line:

  ```sv part
  integral(density(p) over p in boat) == 1000kg / 1m^3 * integral(1 over p in immersed)
  ```

  An unknown inside a body is refused (move it outside the integral). A word's number given as a
  bound, `claim mass(<= 2kg) arm`, turns its body's `== m` into `<= m`, for any word of a file.
- **A face drawn in a plane** is measured with no solid made of it (0.261), claimed only and
  exactly, off its edges: `claim area(>= 80mm^2) slot`, `claim moment(i: I, about: axis) slot`, and
  how full a slot is wound, `claim 2 * 7 * 2.51mm^2 / integral(1 over p in slot) <= 0.45`. Stated,
  or of a body past degree two in its point, it is E040.
- `pinned` holds a joint's moves, `fixed` its turns too, so a beam pinned at both ends is free to
  twist about its own line — and `solventc` says so (`leaves `arm` free to turn about x …`).

| written | reported |
|---|---|
| `beam(p, A: …)`, `p` a point | E040 — drawn on lines |
| a line standing in space | E040 — a beam is drawn in a plane |
| no `J` | E103 — states `A`, `Iy`, `Iz` and `J` |
| `A: 50mm` | E103 — `A` is Length^2 |
| `fixed arm` | E040 — hold its ends |
| `safety(arm)` with no `Sz` | no answer — reads `Sy` and `Sz` |
| `Iz: b * h^3 / 12`, `h` an unknown nothing drives | E040 — nothing determines it |
| `deflection(end, along: d) == 4mm` on a frame left free | E040 — the frame is free to turn |

#### Solids read in their plane

A prism — a face swept square to its plane, `solid(std.solids.Prism(F, from: a, to: b))`, or the
same set written by hand — is read over its face when a scenario says so: `plane stress plate` for a
thin plate (free across its thickness), `plane strain dam` for a long one (held along its length).
Its depth is the thickness.

```sv part
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
in std.front {
  …
  hole := arc(center: o, start: m, end: s) hint(r: 10mm)
  quarter := face(cut_x, pulled, side, cut_y, hole)
}
plate := solid(std.solids.Prism(quarter, from: -1mm, to: 1mm)) of steel
scenario pull {
  plane stress plate
  pinned plate.cut_x along: std.z            // a wall of the prism is a side of the face
  pinned plate.cut_y along: std.x
  pressure plate.pulled -50MPa               // a tension: a pressure pushes in
  claim safety(plate) >= 1.6                 // yield over the greatest von Mises stress
}
```

- **Where a line falls**: a face path naming a wall of the prism (`plate.cut_x`), or the line it
  was swept from, is that side of the face; the solid, its face or a cap is all of it; a point in
  it is a node of the mesh. A hold across the thickness (`pinned m along: std.y` in the front)
  holds nothing the plane moves, and `fixed` holds what `pinned` does.
- **What is answered**: `deflection(p[, along: d])` (or a side's, the solid's worst),
  `compliance`, `mode(plate, n)`, `safety(plate)` and `stress(p, along: d)` (0.296, below); the
  material states `E` and `nu`.
  `buckling` has no answer (a plate buckles out of its plane), nor does a load across the plane,
  nor a `safety` where a sharp inside corner leaves the stress unbounded: round it.
- **A driving deflection sizes the region**: `deflection(corner, along: down) == 0.5mm` at a
  point of the region is a row. Its mesh is made once, where the drawing stands when it is
  elaborated, and its nodes move with the drawing — so seed the region near where it will be
  solved (a circle's `hint(r: …)` too). Its sides are lines, arcs and circles. The library's
  `sized_plate.sv` finds a plate's depth so, and `drilled_plate.sv` a hole's radius. A prism's
  `mass(…) plate` or `volume(…) plate`, stated of the drawing, is a row over its face the same way,
  its depth through it, whatever reads it and needing no support.
- **The library shows the rest**: `tuning_fork.sv` (modes in the plane), `rounded_bracket.sv` (a
  round that gives a corner's stress an answer), `pressure_pipe.sv` (plane strain, Lamé's closed
  form) and `gravity_wall.sv` (plane strain under its own weight).

| written | reported |
|---|---|
| `plane stress p`, `p` a point | E040 — a solid is read in its plane |
| `plane stress body`, `body` turned or cut | E040 — a prism, its face swept square to its plane |
| `plane stress plate` twice in a scenario | E001 — read in the plane already |
| `plane stretch plate` | syntax — `plane stress` or `plane strain` |
| `claim buckling(plate) >= 1` | no answer — a plate buckles out of its plane |
| `deflection(p, along: d) == v` over a spline's region | E040 — a spline or a curve is not moved yet |

#### Solids read as solids

A solid made of a material that a requirement names, and no `plane …` line reads, is read in
three dimensions: nothing more is written.  A prism is meshed as its face's mesh stacked through
its depth; any other solid (turned, united, cut) by refining its exact boundary.

```sv part
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
in std.front {
  …
  side := (foot := line(a, c)) -> (right := line(c, d)) -> (head := line(d, e)) ->
          (left := line(e, a)) -> close
}
strut := solid(std.solids.Prism(side, from: -10mm, to: 10mm)) of steel
scenario press {
  fixed strut.foot
  pressure strut.head 10MPa
  claim buckling(strut) >= 2.5                 // the least factor on the loads
}
```

- **Where a line falls**: a face path is its faces (a wall, a cap, a turned face); a body names
  its parts' faces from itself, `bar.tail.right`, not `tail.right`; a point in a prism is a node,
  in any other solid the node nearest it.  A support holds along the world's axes, and `fixed`
  holds what `pinned` does.
- **What is answered**: all six — `deflection`, `compliance`, `mode`, `buckling`, `safety`
  (by its material's `fails:`, von Mises unless it says) and `stress`; the material states `E` and `nu`.  Its mass is the drawing's
  (`claim mass(<= 2kg) shaft`), read over its own mesh.  A load that presses
  nothing buckles nothing, and a sharp inside edge leaves `safety` unanswered: round it.
- **One component of stress at a point** (0.296): `claim stress(d, along: std.z) >= -90MPa` is the
  normal stress at `d` in that direction, a tension positive, a compression negative. Both the
  point and `along:` are always written. Ask it away from a point a load or a support stands on,
  where no mesh settles it. `examples/analysis/nafems_le10.sv` asks a thick plate's.
- **A line round a wall** (0.296): an edge drawn parallel to the face's plane and off it is
  itself, so `pinned waist along: std.y` holds a plate at its middle line and lets it tilt there.
  An edge in the face's own plane is the whole wall swept from it.
- **Every answer has its error beside it**, a frame's and a region's too: the change from the
  same reading twice as coarse, `is 6.39152mm ± 0.026mm`.  Where the two agree to rounding it is
  `± 0mm` (a frame's joint under loads a cubic is exact for).
- **A driving deflection sizes a prism**: `deflection(end_low, along: down) == 0.9mm` at a point of
  a prism read so is a row, as a region's is, its face's nodes moved with the drawing and the
  solid's stacked over them.  The library's `sized_plank.sv` finds a plank's width so, bent across
  its own plane, which no reading in that plane can.
- **A driving deflection sizes a filled body** (0.180): a turned, united or cut solid's point is a
  row too, its boundary's nodes moved by the surfaces its faces lie on — a prism's caps and sides,
  a full turn's faces — and the rest following.  `solventc` solves it on a coarse mesh first and
  finishes on the reading's own; the page judges it, as a claim, and says `solventc` drives it.
  `sized_conrod.sv` finds the engine's rod's web thickness so (`ConRod(pin, bore, wt: wt)`, `param
  wt: Length hint(5mm)`).  A face of a round, a sweep, a placed copy, a drafted prism or a partial
  turn moves with nothing yet: E040.  `volume(v) shaft` of a turned shaft sizes it the same way.
- **The library shows the rest**: `pressed_panel.sv` (a pressure on a cap, across the plane),
  `flat_bar_strut.sv` (buckling across the thickness), `cantilever_plate.sv` (modes out of the
  plane: bending, twisting), `turned_shaft.sv` (a turned solid, a round making its stress
  answerable) and `pin_lug.sv` (a cut body, a load on the cutter's face named from the body).

| written | reported |
|---|---|
| `pinned plate.left along: tilted`, off the world's axes | no answer — not read under yet |
| `pressure tail.right p`, `tail` united into `bar` | no answer — name it from the body, `bar.tail.…` |
| `claim buckling(plate) >= 1` under a pull | no answer — the loads press nothing |
| `claim stress(p) <= 1MPa` | syntax — `stress` takes a point and `along:` a direction |
| `claim stress(plate, along: d) <= 1MPa` | E040 — read at a point: `safety(plate)` is the worst |
| `stress(p, along: d)`, `p` on a sharp inside edge | no answer — round the edge |
| `load waist 5N along: d`, `waist` off the face's plane | no answer — not read yet |
| `deflection(p, along: d) == v` in a drafted or rounded solid | E040 — its face … is not moved |
| `deflection(p, along: d) == v` in a turned solid, in the page | judged — `solventc` drives it |

### 1.15 Frames that move, and generated geometry

**A motion is a frame's joint.** A frame declared bare (`f := frame`, 1.12) is a rigid frame in
space; its joint is an axis `f.axis`, a ratio `f.ratio` (radians a radian of the one shared roll)
and an advance `f.advance` (along the axis a turn of the roll), held by relations like anything
else. The standard library states them as relation words, the frame the subject and what it
moves about or along the object (`use std.motion (turns, screws, spins, slides)`):

```sv part
crown := frame
crown turns(1) crown_axis            // turns about a line, a radian a radian of the roll
blank := frame
blank turns(2) blank_axis            // twice the angle
tap := frame
tap screws(1.5mm) hole_axis          // a screw: a turn a turn, 1.5 mm along it
plunge := frame
plunge slides(20mm) spindle          // a translation, 20 mm a turn
wheel := frame
wheel spins(1) o                     // about a point, square to the view it is drawn in
```

Each holds the joint's axis the way what it is held to runs (0.173): a line from `p1` toward `p2`,
an axis its own way, and under `spins` the view's normal, out of it — so `turns(1)` turns right
handed about the line as drawn, and which way a joint goes is never left to a seed.
`spins` reads the view from its point (`o.plane`); a point standing in space has none (E040).
`screws` turns a radian a radian of the roll; a screw at another ratio is its relations written
out, `l coincident f.axis` and `fix(ratio == r, advance == a) f`. The components `std.Turn`,
`std.Spin` and `std.Slide` said the same through 0.153 and are retired (0.176).
Roll 0 is as drawn: a member that must stand turned there is drawn turned.
A motion never moves the sketch, and a frame with no joint stands still: the world. The ratio is
`Scalar`; a measurement of the drawing there is E107.

**A ratio may be the solve's**: given a declared unknown, `param k: Scalar` then `pinion
turns(k) shaft`, it is found by a relation reading the motion. `rolls` says the usual one (`use
std (rolls)`) — two pitch circles rolling at their pitch point without slipping along their
common tangent:

```sv part
wheel_turn turns(1) spindle
param pinion_ratio: Scalar                                          // not stated: found
pinion_turn turns(pinion_ratio) pinion_axis
pinion_turn rolls(at: pitch, along: std.front.normal) wheel_turn    // −R/r, from the radii
```

State the ratio instead and the same relation places the pitch point (`lantern_generation.sv`). A
profile generated in the plane needs its numbers stated; a joint nothing holds is reported free.

**Seen from another frame.** Every reading of a frame's motion — `under:` on a solid, an
envelope, a meshing, a carried point — may say whose view it is in: `under: crown, seen_from:
blank` is the crown as the blank sees it, which is what generates a gear. Left out, the observer is
the world. A component that reads a motion takes the frame (`m: frame`) and, where it needs one,
the observer as a second (`seen_from: frame`); a frame formal a call leaves out is the instance's
own frame at rest, the world.

**A line is a motion.** Where a reading names a frame, `under:` or `seen_from:`, name a line (or an
axis) instead for the turn about it, a radian a radian of the roll — what a frame that `turns(1)`
it would give, with no frame and so no unknown:

```sv part
X coincident(under: ax, t == 90deg) x          // x turned a quarter about ax
placed := tool at(under: ax) 90deg             // the tool turned so
swept := solid({ p | some t in (0deg, 90deg): p in tool at(under: ax) t })
```

**A slide is by a length [0.313].** `x at(along: l) d` is `x`, a solid, a frame or a point, slid the
length `d` along a line or an axis `l`, from where it is drawn. It takes no frame and adds no
unknown, so it is how one part is said many times:

```sv part
repeat 150 as i { course := one.body at(along: std.z) 7mm * i }   // one brick, 150 courses
floor2 := std.top at(along: std.z) 2.7m                           // a plane, to draw in
X := x at(along: rafter) 400mm                                    // a point up a drawn line
```

Each `course[i]` is a use of the one part in a cut list and an assembly. `d` may be negative, and a
number that is no length is E103. `along:` stands alone: `under:` and `seen_from:` read a roll.

**Riding.** Draw a part in the frame that carries it, and readings at a roll need no
`under:`. `in` blocks nest; what is declared in nested blocks rides on every frame of the path and
is drawn in the innermost one with axes (a view, usually), and a frame declared in a block rides
on that block's frame:

```sv part
in (arm := frame) {
  in std.top {
    c := point
    fix((30, 0)) c
  }
  in (planet := frame) {
    in std.top {
      x := point
      fix((40, 0)) x
    }
  }
}
arm spins(1) o
planet spins(-3) c                                  // its axis where it is drawn, at rest
X coincident(t == 60deg) x                          // (10, 17.3205): the arm's turn, then the planet's
```

At rest everything stands as drawn, so a relation naming no roll never sees riding. A reading at a
roll that leaves `under:` out reads what its tool rides on: `envelope(flank over t in (a, b),
seen_from: blank)` with `flank` drawn in the rack, `meshing(f1, f2 over t in (a, b))`, `tool at
30deg`, `solid({ p | some t in (-20deg, 20deg): p in tool at t })` and `solid({ p | some t: p in
tool at(seen_from: blank) t })`. `under:` stays for a tool that rides on nothing; naming it for
one that rides is an error, as is a tool whose ends ride on different frames. What a reading makes
rides on its observer (the profile a rack cuts rides on the blank). **In a moving frame's block the
observer is that frame** (0.336): `in blank { cut := envelope(flank over t in (a, b)) }` is the cut
`seen_from: blank`, for whatever a motion makes there; another observer written there is E080. A point read `under:` a frame is still where the world sees
it: `in blank { y := m at(under: cutter) 30deg }`; add `seen_from: blank` for the blank's view.
`in blank { s := pin at arm }`, at `arm`'s value, is where it is outside the block; where `blank` has
a value of its own it is E080 (0.348).
Two views nested draw in the
inner one, with a warning (W115).

**Two operations on what moves**: every reading of a frame's motion is one of
them. **At an instant**, `x at τ` is `x` where the roll `τ` puts it — one verb for a frame, a solid
and a point — its frames on the `at`, `x at(under: m, seen_from: g) τ`, where `x` rides on none:

```sv part
n := std.front at(under: screw) 140deg          // a frame: the plane carried, origin and axes
indexed := tool at(under: indexing) 90deg       // a solid: one copy at that roll
X := x at(under: screw) 40deg                   // a point: one of its own, held there
P coincident x at(under: screw) 40deg           // ... or a point drawn elsewhere, held there
stacked := brick at(along: std.z) 7mm           // slid by a length: no frame, no roll
```

**Over an interval**, `over t in (a, b)` names the interval of the roll a reading runs over: after
the operand that runs in `envelope(tool over t in (a, b), …)`, what its boundary leaves, and
`meshing(f1, f2 over t in (a, b), …)`, the contact as the first flank's phase runs.  A set says
the roll at which a point is where the tool stands by the quantifier (0.205): `solid({ p | some t
in (-75deg, 75deg): p in tool at(under: turn) t })` is the points the tool occupies at some roll of
the interval — the solid it sweeps (1.14). The quantifier's `t` is a name nothing else in scope has,
or a declared `param` (0.254). `over t` alone names a declared `param t: Angle over (a, b)` (1.6)
and reads its interval.
The same word is a face family's and a traced curve's: `solid({ p | some s: p in Station(g).f at s })` over a declared `s` (1.14), `trace(leg.toe over theta in (0, 360))` (1.10).

**A frame's motion moves a solid**: `tool at(under: indexing) 90deg` is one copy at a constant angle
(`solid_indexed_pattern.sv`); `solid({ p | some t in (-75deg, 75deg): p in tool at(under: turn) t })`
is the union of the tool over the whole interval, a continuous sweep meshed from its material field
(`swept_torus.sv`). With no `over` at all, `space := solid({ p | some t: p in tool at(under: crown, seen_from:
blank) t })` is what the tool occupies at *any* roll, which only the bodies it is cut from bound:
`space cut body` rolls it over the whole roll about 0 during which it meets `body`'s stock and
additions, and those of every other body it is cut from (never their cuts, so it may cut `body`),
found after the solve and clear of them at both ends — a generating cut states no roll limit (`spiral_bevel/hypoid.sv`'s `Generated`). Cut from
nothing it is E080 at its declaration, and a tool always in mesh is E080 asking for a whole period,
`some t in (0deg, 360deg)`. Through 0.198 these were `sweep(tool over t in (a, b), under: m)` and
`sweep(tool, through: body, under: m)`, now E001 naming the set. For an
exact export a swept solid may only be `cut`. Exact exports cover the generating classes
([generating-sweeps](generating-sweeps.md)): revolved tools cutting gears (`lantern_generation.sv`,
`spiral_bevel/`), a wheel carried along a screw (`twist_drill/`), a pocketed prism under a planar
motion (`wankel/`).

**A sweep may be swept (0.378).** What the tool of one motion occupies is a solid, and may be the
tool of another: a pin along one way and that along the other is the pocket it clears, and a forearm
turned about its elbow, and that about the shoulder, is all the space the arm reaches:

```sv
unit mm
use std
use std.solids

shoulder := axis hint(dir: (0, 0, 1))
shoulder parallel(sense: same) std.z
elbow := axis hint(dir: (0, 0, 1))
elbow parallel(sense: same) std.z

in std.top {
  s := fix((0, 0)) point
  e := fix((60, 0)) point
  s in shoulder
  e in elbow
  a := fix((55, -5)) point
  b := fix((105, -5)) point
  c := fix((105, 5)) point
  d := fix((55, 5)) point
}
fore := solid(std.solids.Prism(face(a, b, c, d, -> close), from: 0mm, to: 4mm))
turned := solid({ p | some t in (-60deg, 60deg): p in fore at(under: elbow) t })
reach := solid({ p | some t in (0deg, 90deg): p in turned at(under: shoulder) t })
```

`solventc --where reach` reads its volume and size off a mesh of its field, and says so, and that a
pass of the tool too brief for the outer roll's search to meet is not ruled out; a guard is
held clear of it with `claim guard clear(5mm) reach`. Three sweeps deep at most. It is slow, a minute
or two for this one where `turned` alone is a second. Its exact build is a second's work, so the
workspace draws it, and a body it cuts, and a STEP file holds them. A sweep of a *body* with a sweep
among its terms has no exact build: neither is drawn there, and a STEP file is refused by name.

**Envelopes in the plane are curves the solve sees.** Over a tool of the sheet (a point, line,
circle, arc, spline, formula or traced curve) and a planar motion, `flank := envelope(rack_flank over t in (-25deg,
25deg), under: rack, seen_from: blank)` is the profile the tool cuts in the moving frame.
`in`, `tangent` and `curvature` hold against it, and the tool's and motion's geometry are
its columns, so a conjugate is synthesised, not stated (2.11). `side: near|far` picks where a
circle cuts twice (a cam). **A spline cam** cuts as it is drawn (0.315): `mate := envelope(cam over t
in (0deg, 360deg), under: cam_a, seen_from: cam_b)` over `cam := spline(…)`, up to about sixty
control points, closed across its seam or cutting nothing past its ends. **A linkage's coupler curve**
cuts too (0.346): `path := trace(leg.m over u in (0deg, 360deg))`, or `trace(m over u)` of a linkage drawn
on the sheet, is a tool like any other, and a point held on what it cuts solves a link left unknown. A
point's envelope is its path: `bore := envelope(apex over t in (0deg,
1080deg), under: rotor_turn)` is the epitrochoid, typed nowhere, closed after whole turns and a
face's loop by itself.

**The rotor is a cut**: the largest rotor turning in a bore is the blank less everything the
housing's wall sweeps through — `swept := solid({ p | some t in (0deg, 1080deg): p in housing at(under: housing_turn) t })`, `swept cut rotor` (`common` with a sweep keeps the union's inside, a
different set).

**A solid's side is a `surface`, and the word has two meanings, one per kind of solid.** Over a
revolution, `surface(crown, edge: rack.outer[, from: 180deg, to: 360deg])` is the side one profile
edge sweeps round, `u` along the edge, `v` round (read the domain, never assume [0, 1]): what a
spatial envelope over it reads as its source, held to by the solve (below). Over a prism drawn in
a view it is the side its edge extrudes, a planar envelope's source:

**A prism's side** is named as a revolution's is, `side := surface(rack_tooth, edge: rack_flank)`;
under a motion keeping its view, `envelope(side over t in (a, b), under: rack, seen_from: blank)` is
the planar envelope extruded, and `p in flank` from any view is one equation. Draw the
prism's face `in` a view and name the edge in it.

**An envelope in space is held to by the solve** where its source is a cone, a cylinder or a
plane set (`std.sets.Cone`, `std.sets.ConeThrough` with its lean stated, `std.sets.Cylinder`,
`std.sets.HalfSpace`) or a revolution's side turned
from a line, an arc or a circle, under turns about lines (or about a point of a view, the line
through it square to the view), screws and slides — driven by a law or not — seen from the world
or another frame
(`spiral_bevel/mean_point.sv`):

```sv part
flank := std.sets.Cone(spine, half: hint(20deg))           // the half an unknown
pinion_flank := envelope(boundary(flank) over t in (-30deg, 30deg), under: gear_turn, seen_from: pinion_turn)
M in pinion_flank                             // owns the place [u, v, roll]
pinion_flank perpendicular(at: M) normal              // along its normal at M
pinion_flank tangent(at: M) along                     // a line (or a plane) touching it there
pinion_flank curvature(at: M) profile                 // its section by profile's plane
```

The source's geometry, its number and the motion's axes are columns, so the cone's half solves from
what is stated at `M`. A plane sliding along its own normal relative to a turn sweeps an involute
helicoid: `spiral_bevel/phillips.sv`'s rack, `std.sets.HalfSpace(P, L, d: 0mm)` under
`slide, seen_from: pinion_turn`. The `at:` relations read the place of the `in` holding `M`, which must
be stated: each is that contact's frame at `M` — its normal, a plane or a line square to it, a
section's second order — read by the one kernel a rate of a contact is. **A bare contact is not
held to the roll `over` states**, and may be met past it: end it with `M in(t in (-30deg,
30deg)) pinion_flank`, `t` the roll in degrees, as a pin `t == 10deg` is. A set's envelope is only held to: it has no chart
after the solve.

**A point a frame carries**: `X coincident(under: m, t == τ) x` is `x` as the moving frame sees it,
carried by `m`'s pose at the roll `τ` (degrees; leave it unpinned and the solve finds it) — a
rolling circle's point seen by the fixed one is an epicycloid. **At a stated instant**,
`X coincident x at(under: m) τ`, the roll is the relation's number, an angle — the
same reading as `t == τ`, never both: written over a face family's running number (`at 360deg *
turns * s`) it is read again at every station, and over a `param` it is that unknown. Drawn in a
plane, `X` is held where that plane sees the carried point (two rows). Leave `under:` out where `x`
rides on a frame (`in f { … }`), as for any reading. **A frame carried**: `n := base at τ` —
`at(under: m)` where `base` rides on nothing — is the plane `base` there, origin, axes and normal;
every frame that moves is a frame read at a roll. A frame turns about another's axis as about a
line: `screw screws(pitch) base.normal`.

**A joint's value** is how far it has moved from where it is drawn, `fix(value == 40deg) f`: the
angle a turn or a screw has turned (a screw's travel is its advance by that), the length a slide has
gone, `fix(value == 7mm) f`; with none it stands at rest. It says the whole movement, so the joint's
word leaves its number out — `f turns l`, `f spins o`, `f slides l` — and a value beside a ratio
other than 1, or beside a slide's advance, is E040 saying which to drop and what the value would
then be. `n := x at f` is `x` drawn in `f`, where its value puts it: a frame, a solid or a point as
`x` is. The value is worked out as a dimension is, so it may read a
face family's running number (read again at every station) or name an unknown the solve finds:

```sv part
screw := frame
screw screws(pitch) base.normal
fix(value == 360deg * turns * s) screw
n := base at screw          // `Helix`'s station: base where the screw stands
```

**One joint read by another**: `a.value` is `a`'s value in any dimension, a joint's own included,
so a train is relations between values:

```sv part
a := frame
a turns l
fix(value == 40deg) a
b := frame
b turns m
fix(value == -0.5 * a.value) b                 // half as far, the other way: 20° back
rack := frame
rack slides path
fix(value == r * a.value / 1rad) rack          // a length: the arc rolled off a wheel of radius r
```

Take `a`'s value out and `b` turns `-0.5` times as fast as `a` over the roll, as `ratio: -0.5` says.
Two joints may read each other (`a` at `30deg - b.value / 2`, `b` at `a.value / 2`: 24° and 12°);
values that settle nothing, or that read each other through anything but a linear expression, are
E103. A slide stated outright, or a value reading another's through a sine, has a place and no rate:
`x at f` reads it, `x at(under: f) τ` and a sweep over the roll are E040 — write it over a declared
parameter.

`std.stations.Helix`, `std.stations.OnHelix` and `std.stations.Twisted` are written so. A frame with
a value rides on none, and no frame rides on it but one declared in its block (below). A value over
a declared `param t: … over (a, b)` holds for every `t` (1.6): what is drawn in the frame is a
trajectory.

**Drawn in a frame with a value**: what its `in` block draws stands where the
value puts it. Each plane the block draws in is read as that plane drawn in the frame (`P in f`),
and so is the plane a relation in the block names, so the block is the drawing at rest carried
whole; a face of it is swept as a declared parameter runs with `solid({ p | some s: p in sec at s })` — a face family whose station is the drawing itself (`lofts/thread.sv`'s thread):

```sv part
param s: Scalar over (0, 1)
screw := frame
screw screws(pitch) std.top.normal
fix(value == 360deg * turns * s) screw
in screw {
  in std.front {
    c := point
    c on_u(d: r) std.front                // the front plane as the screw carries it
  }
  sq := std.shapes.CenteredRectangle(c, w: size, h: size) in std.front
  sec := face(sq.loop)
}
thread := solid({ p | some s: p in sec at s })
```

Drawn in the valued frame and no plane of it is E080 (a value carries a plane).

**A train: a planet riding a valued carrier** (0.207). A frame declared in a valued frame's
block is drawn there as the rest of the block is: the pin the carrier's block draws stands where
the carrier's value puts it, the planet's joint turns about it, and what the planet's block draws
is carried by the carrier's value and then turned on the pin by the planet's — the carrier's turn,
then the planet's, as riding at a roll composes them. So an epicyclic train scrubbed by one
parameter is drawn as it is built, every joint driven by it:

```sv part
param t: Angle over (0deg, 360deg)
in (carrier := frame) {
  in std.top {
    pin := point
    pin coords(du: 20mm, dv: 0mm) std.top
  }
  in (planet := frame) {
    in std.top {
      c := point                                  // the planet's centre: on the pin
      c coords(du: 20mm, dv: 0mm) std.top
      rim := circle(center: c)
      radius(5mm) rim
    }
    planet_body := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
  }
}
carrier spins(1) o
planet spins pin                                  // the carrier's pin, where the carrier stands
fix(value == t) carrier
fix(value == -3 * carrier.value) planet           // three times as fast, the other way
```

`planet_body` is written in no plane, and is accepted because the planet is declared in the
carrier's block: a solid there rides on the planet alone. A single valued frame has no such inner
frame to ride on, so a solid written straight in its block is E080. Write it in a plane of the
block, or outside the block; either way it is made of what the block draws, and stands where the
value puts that:

```sv part
in (f := frame) {
  in std.top {
    c := point
    c coords(du: 20mm, dv: 0mm) std.top
    rim := circle(center: c)
    radius(5mm) rim
    b := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))      // in a plane of the block
  }
}
f spins(1) o
fix(value == t) f
b2 := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))         // or outside the block
```

**A component called in the block is carried whole**: every plane it is handed is handed as the
values carry it, whether or not the block draws in that plane itself, and the `std` its body reads
is the world as they carry it. So a part draws in whatever planes it needs, and stands turned with
the rest:

```sv part
component Upright(pl: plane) {
  in pl {
    c := point
    c coords(du: 20mm, dv: 3mm) pl
    rim := circle(center: c)
    radius(5mm) rim
  }
  body := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
}
in (f := frame) {
  in (g := frame) {
    u := Upright(std.front)                       // std.front as g, and then f, carry it
  }
}
f spins(1) o
g spins(1) o
fix(value == 90deg) f
fix(value == t) g
```

It is so in a `repeat` or a `when` of the block, and in a plane of a single frame's block. A `ring`
in the block turns about a point drawn there, not about an axis (E080). What is not a plane and is
drawn outside the block — a point, a line, a face — is read where it stands, so a solid over a face
drawn outside stays where that face is.

Blocks of valued frames nest as deep as a train does, the outer frame's value first; a valued frame
named in another's block but declared outside it turns about an axis the outer one does not carry
(E080). The planet's points are drawn in its own block: the carrier's pin is drawn in the
carrier's plane, so `circle(center: pin)` there is E060 (the pin is already in `std.top in
carrier`) — draw the centre on it, as `c` is. Without riding, the same pose is the rest pose spun
on its pin and the copy carried round: a placed copy may be placed again (`tests/epicyclic.rs`
holds the two to one another, corner for corner):

```sv part
spin := frame
spin spins pin0                                   // the planet's pin, drawn at rest
fix(value == -3 * t) spin
orbit := frame
orbit spins(1) o
fix(value == t) orbit
spun := part at spin                              // `part` drawn at rest, turned on its pin
shown := spun at orbit                            // ... and carried round
```

**A frame along a path**: a joint held along a path rather than about a line, `g
coincident f.axis` with `fix(ratio == 0, advance == 0mm) f`, stands where the path's parameter puts
it — square to the tangent, turned as the path makes it from its home (where it is drawn), the
rotation-minimising frame for ratio 0 and the path's own (toward its centre of curvature) for
ratio 1. `al := std.stations.Along(g, up: std.z, home: 0)` and `std.stations.AlongFrenet(g)` make
the frame, `al.f`, and draw it at its home; a face drawn in `al.f` and swept over a declared `s`
stands at every station where the frame does, `s` the path's own parameter. A solid carried by it is
swept over an angle, a radian for each unit of that parameter: `solid({ p | some t in (0rad, 1rad):
p in tool at(under: al.f) t })` runs a line's, an arc's or a spline's whole length, and a bare `1`
there is refused (E103). Its pose is read off the path after the solve, so a relation the solve
holds reads none (E080).

The path may be a line, or a named open chain of lines and arcs joined along one tangent, its number
running from 0 to how many links it has, and a solid is swept under the frame over the same number:

```sv part
route := bend -> tangent line(k1, k2)             // `bend` an arc ending at `k1`
along := std.stations.Along(route, up: std.z)
param s: Scalar over (0, 2)                       // link `k` while `s` is in `(k, k + 1)`
groove := solid({ p | some s: p in cutter at(under: along.f) s })
```

Two links that meet at an angle are E080 with the place: the frame would stand two ways there.

**A face is carried the same way** (0.372): a section drawn once, square to the path where it starts,
on it or off it, is swept along it without being drawn again in the frame:

```sv
unit mm
use std
use std.stations
use std.place (horizontal)
in std.front {
  route := line(std.origin, hint((30, 0)))
  length(30mm) route
  horizontal route
}
in std.side {
  c := point                                      // where `route` starts
  fix((0, 0)) c
  rim := circle(center: c) hint(r: 4)
  radius(4mm) rim
}
f0 := face(rim)
along := std.stations.Along(route, up: std.z)
param s: Scalar over (0, 1)
bar := solid({ p | some s: p in f0 at(under: along.f) s })
```

Its caps are `start` and `end` and its walls are named by the section's edges (`bar.rim`), as any face
family's; the section may read `s` (`radius(4mm - 1mm * s) rim`). Over a turn or a slide a face's roll
is written in place, `some t in (a, b)`.

**A value over a parameter is a drive**: any expression of it, a cam's law, and the frame
stands at the law's value for every `t`. A reading of its motion over the roll reads the roll as
`t`, so a follower's groove in its cam is the follower's roller swept as the cam sees it:

```sv part
param t: Angle over (0deg, 360deg)
follower := frame
follower slides stem
fix(value == 5mm * (1 - cos(t))) follower          // its rise
roller := r0 at follower                       // where the law puts it at the held `t`
groove := solid({ p | some t: p in ball at(under: follower, seen_from: cam) t })
```

A value reads one parameter. A point carried by a driven frame to a roll is held where the law
puts the joint at that roll, and its rate reads the law's rate; the law reads stated numbers
alone (one the solve finds is E080). The roll may be left to the solve, to find an instant:

```sv part
Z := point hint((9mm, 0mm, -21mm))                 // clear of t = 0, where the lift is at rest
Z coincident(under: follower, seen_from: cam) r0   // the roller as the cam sees it, at a roll
Z distance(23mm) std.origin                        // found where it has risen 3 mm
```

An envelope in space generated under a drive is held to as any envelope in space is, the joint
standing at the law's value of the roll where the source touches it:

```sv part
tube := envelope(skin over t, under: follower, seen_from: cam)
P in tube                                  // the ball's radius solves through P
```

A meshing on a drive reads no drive (E061): draw in the frame instead.

**A frame the drawing moves**: a frame with axes and no joint, placed on geometry that moves as a
declared parameter runs, is read over that parameter as a motion — where the drawing followed along
it puts the frame, carried from where the frame now stands. So a tool on a linkage's coupler is
swept, placed and cuts a profile as one on a joint does:

```sv part
param t: Angle over (0deg, 360deg)
// … a four-bar in std.front, its coupler b–c, a ball and a circle `roller` about a point of it
coupler := std.Turned(b, c) in std.front          // a frame on the coupler
groove := solid({ p | some t: p in ball at(under: coupler.axes) t })   // the tube about its path
cut := envelope(roller over t, under: coupler.axes) // what the roller clears, in the plane
held := ball at(under: coupler.axes) 90deg         // at an instant: the one parameter declared here
y := m at(under: coupler.axes) 90deg               // a point, which the drawing may be solved through
```

The reading must run over the declared parameter (`over t`, an angle); over an interval of the roll
that names none the frame stands still. A point it carries is a point like any other: `fix(z == 17mm)
y` solves the coupler's length, and `y coincident(under: coupler.axes) m` with no instant solves the
instant. The envelope is drawn and swept but held to by nothing.

A frame drawn in its block rides on it, as on a jointed one (0.348), and a point it carries is read
`seen_from:` any other moving frame:

```sv part
in coupler.axes {
  wheel := frame
  wheel turns(2) coupler.axes.normal             // turns on the coupler, as the coupler goes
}
rocking := std.Turned(d, c) in std.front         // a frame on the rocker
tooth := ball at(under: wheel) 90deg             // carried by the wheel and the coupler
q := m at(under: coupler.axes, seen_from: rocking.axes) 90deg  // where the rocker sees m
```

An instant read by several motions so is a number: left to the solve, or written over an unknown, it
is E080. So is what the solve holds of an envelope or a meshing under such a frame.

**A motion's twist is read by rates.** The roll `t` is the slot of the `coincident` holding
`X`, and `rate(X over t)` is how fast `X` runs a radian of it — the twist there. A rate of a contact
is held along a line or square to one, or measured along one:

```sv part
X coincident(under: gear_turn, seen_from: pinion_turn, t == 0deg) x
rate(X over t) parallel l                             // X moves along l
rate(X over t) perpendicular l                        // … or square to it
rate(X over t) distance(v, along: l)                  // its speed along l, a length a radian
```

The standard library says the two things a gear designer reads of a twist this way
(`use std.motion (reciprocal)`): `L reciprocal(seen_from: pinion_turn) gear_turn` — a force along
`L` does no work on the motion, for a mesh the meshing law of a line of action (the members move as
fast along `L`) — and `screw := std.motion.Screw(toward, gear_turn, seen_from: pinion_turn)`, the
instantaneous screw axis `screw.isa`, running the way the held direction `toward` does (`fix(dir ==
(-1, 0, 0)) toward`), and `screw.pitch`, its advance along it a radian of the roll (give `pitch:` to
pin it). Any motion the solve reads, seen from any frame (`spiral_bevel/phillips.sv`); seen from the
world, `seen_from:` names a frame at rest. A `claim L reciprocal(seen_from: g) m` carries its point
all the same and judges the rate.

**Two flanks meshing are a locus** (`spiral_bevel/contact.sv`): tooth contact analysis. The first
flank turns with the pinion and the second with the gear — the reading's observer and source — each an
envelope in space as above or a cone, a cylinder or a revolution's side standing still (a formed
gear's). At each phase of the pinion they touch with the gear turned to the ratio plus a **lag**,
the transmission error:

```sv part
bearing := meshing(pinion_flank, boundary(flank) over t in (-15deg, 15deg), under: gear_turn,
                   seen_from: pinion_turn)
Q in(t == 0deg) bearing                       // where they touch at phase 0
R in(lag == 0.07) bearing                     // the phase the gear lags 0.07° at
```

A point on it owns the phase `t` and the lag (both in degrees) and a place on each flank; pin
either. A flank may also be a surface traced in space (1.10) — the contact element as its member
sees it, `X coincident(under: turn, t == -phi) x` in its body (`spiral_bevel/phillips_pure.sv`). A conjugate pair touches along a line with no lag (the point is then free along it); a
mismatched one at a point. After the solve the contact is traced over its interval from the first
point held to it, and `solventc` reports the transmission error and the path of contact.

At a point held to it, `bearing perpendicular(at: Q) l` holds a line along the two flanks'
common normal. The **path of contact** — where the contact moves in space as the pinion turns, not
the bearing on either flank — is Q's rate along its phase, its lag and places following:
`rate(Q over t) parallel l`, or as the tangent it is, `bearing tangent(at: Q) l`. Both read Q's
phase, lag and places, so they hold at any phase Q is at, and an angle stated of either solves a
number:

```sv part
pq := point hint((10, 48, 0))
path_q := line(Q, pq)
rate(Q over t) parallel path_q
Q distance(10mm) pq
path_q angle(2deg) std.x                              // R's phase, a cutter's number, …
```

At a line contact the path has no direction and a line along it does not hold.

A conjugate pair touches along a line; real pairs are mismatched on purpose. **Ease-off**
relieves the first flank along its normal by a parabola about a point — `lengthwise:` its curvature
along a line, `profile:` across it, each per length — so the pair touches at a point and the gear
lags by the relief:

```sv part
lengthwise := line(M, L)                              // the face mill's circle at M
param kl: Scalar hint(0.001)
bearing := meshing(pinion_flank, boundary(flank) over t in (-15deg, 15deg), under: gear_turn,
                   seen_from: pinion_turn, ease: M, along: lengthwise, profile: 0.002 / 1mm,
                   lengthwise: kl / 1mm)
Q in(t == 0deg) bearing                       // at M: no relief there, no lag
R in(t == 15deg, lag == 0.047) bearing        // the transmission error solves kl
```

The relief runs along the flank's normal as the solve reads its source (for a cone, toward its
axis); a negative curvature relieves the other way. A traced flank is not eased.

**No undercut.** A generated flank folds where the tool's contact runs back on itself.
`regular` reads the flank's least **area factor**, how much it scales the tool's area: 1 rolling
without sliding, 0 at a fold. It is read over the part the tool cuts within the blank. Name the tool
whose face the source is (`by:`), then the blank after `within`. Both are region solids:

```sv part
pinion_flank := envelope(boundary(mill.inner_flank) over t in (-60deg, 60deg), under: gear_turn,
                         seen_from: pinion_turn)
pinion_flank regular(by: gear_tooth.crown) pinion_blank.material   // no fold: >= 0
pinion_flank regular(>= 0.3, by: gear_tooth.crown) pinion_blank.material
pinion_flank regular(0.3, by: gear_tooth.crown) pinion_blank.material  // solves a setting
```

With no number, or a `>=`, it is a check the solve reports broken (`bound broken`) and does not
steer by. A number stated outright is an equation, so a cutter's pressure shift left unknown
solves to where the margin binds. The number may be an unknown (`least`, a formal left out):
two flanks held `regular(least, …)` are held to each other, and the shift solves to where
neither is nearer its fold. The source must be the tool's face itself, not grown by a
backlash, and the blank is read as balls, cylinders, cones and half-spaces.

**The B-rep read after the solve is not Solvent.** Trimmed patches, the seams where faces meet,
their corners, edges and face boundaries add no unknown, no solve row reads them and nothing
exports from them, so the language has no word for them: they are Rust API, made of the surfaces
and envelopes a drawing names (`TrimmedPatch::of_envelope`, `EnvelopeSeam::new`,
`SpatialFaceBoundary::new`, …), as the spiral bevel's checks make them from the faces its built
members leave (`faces::face_source`; [analytic face boundaries](analytic-face-boundaries.md)).

### 1.16 Checking your work

```sh
make solventc                                         # once
build/solventc drawing.sv                             # parse, elaborate, solve, diagnose; --json
build/solventc drawing.sv --where hinge               # where a name landed
build/solventc drawing.sv --stl part.stl --solid body # a solid, for a printer
build/solventc part.sv --png part.png                 # look at it: the workspace's objects
```

**Look at a solid before you trust it.**  `--png PATH` draws what the workspace shows, with no
browser or GPU: each object shaded in its instance's colour, depth-buffered, its creases and
silhouettes inked.  A part file draws its `preview`, about the world's origin.  `--view` is `home`
(the workspace's opening view), a view a sheet names (`front`, `back`, `right`, `left`, `top`,
`bottom`, `isometric`) or `az,el` in degrees; `--size` the longer side in pixels (1200); `--solid NAME` one solid, or every object of one instance; `--hide
a,b` leaves those out, each a name and everything under it, for a cutaway
(`--hide block.casting,head`); `--zoom a,b` fits the picture to those and still draws the rest,
as much as comes into it (`--zoom drive.gearbox`); `--section PLANE` cuts every object by a plane and hatches the cut
— `front`, `top`, … through the origin, a model plane's path, or `y=-12.5mm` square to an axis
and facing the eye; `-PLANE` the other side, `PLANE@5mm` moved along its normal, `PLANE±5mm` a
slab that thick either side — to see a bore, a wall's thickness or a part inside another.  An open box, a belt off its pulleys, a piston not at its stroke —
a picture shows what no number in the report does.

Exit codes: 0 solved, 1 did not parse or elaborate, 2 did not solve, 64 a wrong command line. A successful solve does not
mean the model is fully constrained: read the diagnosis — parameter and equation counts, the
**DOF**, and culprit lines (`over:`, `conflict:`, `implied:`). The status (`diagnosis.status` under
`--json`):

| state | meaning | what to do |
|---|---|---|
| `well` | DOF 0, consistent | check that it is the solution you meant (the branch, not just the count) |
| `under` | DOF > 0 | add a constraint or a gauge, or leave a mechanism's freedom on purpose |
| `over` | a dimension takes part in a consistent redundancy | remove one `over:` line; editing it would be the next conflict |
| `conflict` | statements that cannot all hold | the `conflict:` lines are the *minimal* disagreeing set, a `ccw(…)` among them where the rest closes only the other way round |
| `unsolved` | the solver stopped short, or no root keeps a bound or a `ccw` | check the model and the `bound broken:`/`orientation broken:` lines, then reseed nearer the intended branch |

A redundancy among pure relations (a fourth `perpendicular` round a rectangle) is a theorem, listed
`implied:`, never an error. Where one of the rows a word states is the redundant one, that row is
named, of its word: a point drawn `in P, Q` and set `right_of` one on both is level with it already
(`implied: o level(v) q, of q right_of(d: 30mm) o`), and the distance still places it.

**`--where NAME`** prints the numbers under a name: a point's (`hinge.x`), an instance's
(`--where t0`), a plane's (`--where std.side`), a solid's measurements (`--where body`), or one
number (`--where body.volume`); a line or an arc says its length in space too (`--where post`
gives `post.length`, #940), a point drawn in any plane or frame but the front at the origin
says where it stands in space beside its own numbers (`--where eye` gives `eye.x`, `eye.y` in its
plane and `eye.world.x`, `.y`, `.z`), and a copy of a repeated block is named as a reference writes it,
`c0[1].x`, never by the statement it was made by. A name that is another's is read through: a
group's member naming geometry (`--where arm.ends.foot`, of `ends := {foot: a}`), a group every
member it has, a formal what the call gave it. Under `--json` they are a `positions` table; with no `--where` it
holds every number of the drawing but no solid's measurements, which build the solid and are read
only under a name given. It is quicker than a
`claim` for testing a position. A value the document names is read the same way, in its unit:
`--where ratio` prints `ratio = 16`, `--where torque` `torque = 0.0864 N·m`, `--where dims`
each member of a group; under `--json` they are a `values` table, each with its `value`, `unit`
and `text`.

Two habits: **fix something** (a figure nothing holds is under by three however determined its
shape), and **say the branch** — with a bound or a `ccw` where a side matters, since the solver
otherwise finds the solution nearest its start, so an arc seeded on the wrong side comes out
mirrored.

---

## 2. Examples

Each was run through `solventc`; the DOF and state quoted are what it reported.

### 2.1 One dimensioned line: DOF 0, well

```sv
use std
use std.place (horizontal)

in std.front {
  a := point
  b := point hint((30, 10))

  ab := line(a, b)
  horizontal ab
  a distance(40) b

  fix((0, 0)) a
}
```

`2 params, 2 equations, structural rank 2; DOF 0`: the `fix` takes `a`'s coordinates out of the
solve, and the level and the length settle `b`'s. `b`'s seed is nowhere near the answer and needn't
be: it only says which side of `a` to put `b`.

### 2.2 A rectangle, as a chain: DOF 0, well

```sv
use std
use std.place (horizontal, vertical)

w := 60
h := 40

in std.front {
  p0 := point
  p1 := point hint((w, 0))
  p2 := point hint((w, h))
  p3 := point hint((0, h))

  horizontal (bottom := line(p0, p1)) ->
  vertical   (right := line(p1, p2)) ->
  horizontal (top := line(p2, p3)) ->
  vertical   (left := line(p3, p0)) -> close

  p0 distance(w) p1
  p1 distance(h) p2
  fix((0, 0)) p0
}
```

`w` and `h` are values, never unknowns. The chain states nothing four separate lines would not; it
reads as the outline.

### 2.3 An input: DOF 0, well

```sv
use std
use std.place (horizontal, vertical)

param w := 60

in std.front {
  p0 := point
  p1 := point hint((w, 0))
  p2 := point hint((w, w / 2))
  p3 := point hint((0, w / 2))

  horizontal (bottom := line(p0, p1)) ->
  vertical   (right := line(p1, p2)) ->
  horizontal (top := line(p2, p3)) ->
  vertical   (left := line(p3, p0)) -> close

  p0 distance(w) p1                // states it
  p1 distance(w / 2) p2            // the height follows the width
  fix((0, 0)) p0
}
```

Edit the 60 — in the source, or by typing over the `w` callout — and the height follows; a host may
give the input another value.

### 2.4 An unknown: DOF 1, under, on purpose

```sv
use std
use std.place (horizontal, vertical)

param s: Length         // an unknown: declared, no value...

in std.front {
  a := point
  b := point hint((10, 0))
  c := point hint((0, 9))

  ab := line(a, b)
  ac := line(a, c)
  horizontal ab
  vertical ac
  a distance(s) b         // ...so the two lengths are tied,
  a distance(s) c         // and their value is the solver's
  fix((0, 0)) a
}
```

The lengths must agree, but nothing says what they are, so one freedom remains. Give `s` a value
(`param s := 10`) and it closes. Without the `param` line, `s` is E101.

### 2.5 An arc, tangent to what it joins: DOF 0, well

```sv
use std
use std.place (horizontal, vertical)

in std.front {
  a := point
  b := point hint((30, 0))
  c := point hint((40, 10))
  d := point hint((40, 40))
  o := point hint((30, 10))

  horizontal (run := line(a, b)) -> tangent
  (fillet := arc(center: o)) -> tangent
  vertical (rise := line(c, d))

  radius(10) fillet
  a distance(30) b
  c distance(30) d
  fix((0, 0)) a
}
```

`fillet` names only its centre; the chain threads `b` in as its start and `c` as its end, and each
`tangent` is stated *at* that shared point. `rect_fillets.sv` does this round four corners.

### 2.6 A component, instanced: DOF 0, well

```sv
use std
use std.place (horizontal, vertical)

component Rung(a: point, len: Length) {
  b := point hint((a.x + len, a.y))
  e := line(a, b)
  horizontal e
  a distance(len, along: u) b
}

in std.front {
  l0 := point
  l1 := point hint((0, 20))

  t0 := Rung(l0, len: 50)
  t1 := Rung(l1, len: 50)

  stile := line(l0, l1)
  vertical stile
  l0 distance(20) l1
  fix((0, 0)) l0
}
```

The formals alias the actuals; nothing is added at the boundary. A rung makes its far end, `t0.b`:
given both ends it would only state facts about them, which is a relation word's to do (1.9), E109.

### 2.7 Repetition: DOF 5, under

```sv
use std

n := 6
r := 40

in std.front {
  cycle n as i {
    p := point hint((r, i * 60))
    e := line(p, next.p)
    e equal next.e
  }
  fix((r, 0)) p[0]
}
```

Six equal links: round a loop one `equal` is redundant (all six are listed `implied:`), and nothing
sizes the ring, so five freedoms remain. Under-constrained repetition is normal.

A body ending mid-joint writes a closed contour with no corner names. DOF 1, under:

```sv
use std

in std.front {
  cycle 4 {
    (s := line) -> perpendicular equal
  }
  length(50) s[0]
  fix((0, 0)) s[0].p1
}
```

One dimension sizes it and one `fix` places it, leaving it free to swing about that corner. Round a
closed loop one `perpendicular` and one `equal` are implied; dimension every corner instead
(`-> angle(90)`) and it reads `over`. `square.sv` is this figure; `ngon.sv` the parametric version,
seeded round a circle because only a seed can choose the winding.

### 2.8 A curve from a computed point: DOF 1, under

```sv
use std

component Involute(c: circle, phase: Angle, u: Angle) gives (p: point) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u / 1rad * sin(u + phase)), y: c.center.y + c.r * (sin(u + phase) - u / 1rad * cos(u + phase)))
}

in std.front {
  o := point
  base := circle(center: o) hint(r: 20)

  t := point hint((25, 8))
  t in f
  fix((0, 0)) o
  fix(r == 20) base
}

f := trace(Involute(base, phase: 0).p over u in (0, 90))
```

The remaining freedom is how far along `f` the point `t` sits, which is why a contact slides rather
than breaks when the geometry beneath it moves. Seed it with `t in f hint(t: 30)`, or pin it
with `t in(t == 30) f` (DOF 0).

### 2.9 A curve stated as a locus: DOF 1, under

```sv
use std
use std.place (horizontal)

component Unwind(c: circle, datum: line, phase: Angle, u: Angle) gives (p: point) {
  t := point
  p := point
  rad := line(c.center, t)
  s := line(t, p)
  t in c                                 // the string leaves the circle...
  datum angle(u + phase) rad                     // ...at bearing u from the datum,
  rad perpendicular s                            // square to the radius there,
  p distance(-(c.r * u / 1rad)) rad              // and taut: as long as the arc
}

in std.front {
  o := point
  x := point hint((20, 0))
  base := circle(center: o) hint(r: 20)
  datum := line(o, x)

  g := point hint((25, 8))
  g in f

  fix((0, 0)) o
  fix(r == 20) base
  horizontal datum
  o distance(20) x
}

f := trace(Unwind(base, datum, phase: 0).p over u in (0, 90))
```

The same curve as 2.8 with no formula: the body is the textbook definition. The point-to-line
distance is **signed** here, so the minus sign unwinds the string one way for a positive roll and
the other for a negative one — one component serves both flanks of a tooth — and the directed
`angle` puts `t` at bearing `u + phase` with no `ccw`. A traced body may read the numbers of the
geometry it is written over (`c.r`); a dimension anywhere else reading geometry is **E103** — state
the relation instead (`l equal m`).

### 2.10 A curve of a drawn instance: DOF 1, under

```sv
use std

component Crank(o: point, datum: line, theta: Angle) gives (p: point) {
  p := point hint((20, 10))
  arm := line(o, p)
  o distance(30) p
  datum angle(theta) arm
}

in std.front {
  o := point
  x := point
  datum := line(o, x)
  fix((0, 0)) o
  fix((10, 0)) x

  c := Crank(o, datum)                                  // theta unbound: the crank turns
}

rim := trace(c.p over theta in (0, 360))
```

`c.theta` is the one freedom, and `rim` is where `p` goes over a full turn, anchored at the pose on
the sheet. `rim` comes back where it started, so it is **closed**: a contact wraps across its seam.
Another numeric formal left unbound (`len: Length`) is an unknown `c.len` and a column of the curve,
so `rim tangent ground` can solve the length. `jansen.sv` is the leg at full size, given the crank
angle `t` of a declared parameter and traced over it (1.10).

### 2.11 A profile generated by a motion: DOF 0, well

```sv
use std
use std.motion (spins, slides)

in std.front {
  o := point
  fix((0, 0)) o
  rk0 := point
  rk1 := point hint((30, 10))
  fix((30, 0)) rk0
  fix((30, 10)) rk1
  slide := line(rk0, rk1)
  g := point
  fix((31.5, -3)) g
}
in (rack := frame) {
  in std.front {
    f0 := point hint((30, 5))
    f1 := point hint((39.4, 8.4))
    flank := line(f0, f1)                                 // the rack's flank, riding the rack
    fix((30, 5)) f0
    f0 distance(10) f1
  }
}
blank := frame
blank spins(1) o                                          // the gear blank turns...
rack slides(2 * pi * 30) slide                            // ...as the rack rolls on its pitch circle
cut := envelope(flank over t in (-25deg, 25deg), seen_from: blank)   // rides on the blank
g in cut hint(t: 5)                               // the cut must pass through g
```

The flank is drawn in the rack, so the envelope reads the rack's motion seen from the blank with
no `under:` (`under: rack` over a flank drawn at rest says the same). The flank's slope is left
free, and `g in cut` decides it: the solve turns the rack's flank
until the involute it cuts passes through `g`. Nothing states an involute. A roller (`circle`) cuts
a cam, a formula curve its conjugate tooth.

### 2.12 Three views: DOF 0, well

```sv
// a 60-wide, 40-tall, 30-deep block, three views, one corner tied across them
use std

in std.front {
  Af := point
  fix((0, 0)) Af
  Bf := point hint((60, 40))
  Af distance(60, along: u) Bf
  Af distance(40, along: v) Bf
}
in std.top {
  At := point
  fix((0, 0)) At
  Bt := point
  At distance(30, along: v) Bt
}
in std.side {
  Ar := point
  fix((0, 0)) Ar
  Br := point
}

Bf project Bt          // width agrees front <-> top
Bf project Br          // height agrees front <-> side
Bt project Br          // depth agrees top <-> side
```

The standard planes all stand at the world origin, so the three `A`s are images of one point and
need no projection. `B` in the top and side views is placed by projection plus the one depth
dimension (`--where Br`: `(30, 40)`). `bracket.sv` is the full case, with an auxiliary plane on the
incline's own direction.

### 2.13 Two skew axes at a stated shaft angle and offset: DOF 0, well

```sv
unit mm
use std
use std.place (horizontal)
shaft_angle := 90deg
offset := 17.5mm

in std.front {
  gax := line
  fix((0, 0)) gax.p1
  fix((0, 50)) gax.p2
}

t := axis hint(dir: (0.87, 0, 0.5))
t perpendicular std.y
side := plane(u: t, v: std.y)
side.origin in std.front     // on std.y already, as its axes pass through it
in side {
  pax := line(hint((0, 10)), hint((60, 12)))
  pax.p1 level(u) side
  pax.p2 distance(60, along: u) side
  pax.p1 horizontal pax.p2
}

gax angle(shaft_angle) pax      // the shaft angle, in space
gax distance(offset) pax        // the offset: their common perpendicular, in space
```

`28 params, 28 equations, structural rank 28; DOF 0`, and `--where pax` gives `pax.p1.y = 17.5`,
`pax.p2.y = 17.5`. The axes are in different planes, so `angle` and `distance` are spatial. The side
plane stands on `std.y` and an axis `t` held square to it, so it can only turn about y; the two
statements settle where `t` points (at 90°, along x) and the pinion axis's height. Without the
offset it is DOF 1 (the pinion axis slides along the common perpendicular); at a 60° shaft angle the
plane tilts 30°. `skew_axes.sv` adds a shaft about each axis.

### 2.14 A hypoid's pitch cones: DOF 0, well

```sv
unit mm
use std
use std.sets
use std.place (horizontal)
Ng := 48          // gear teeth
Np := 24          // pinion teeth
module := 4mm
Rg := Ng * module / 2
Rp := Np * module / 2
E := 20mm

// the pitch plane P is the front plane, and M is on it
M := point in std.front
fix((0, 0)) M

// the gear's axial plane, square to P about its vertical axis; the pinion's, solved, through M
G := plane(u: std.z, v: std.y)
fix(origin == (0, 0, 0)) G
qu := axis hint(dir: (0.1618, -0.4935, -0.8546))
qv := axis hint(dir: (0.0918, 0.8698, -0.4847))
qu perpendicular qv
Q := plane(u: qu, v: qv)
M coincident Q.origin

// each axis from its apex, drawn at a length that says nothing about the cone; the pinion's
// drawn level in its plane, which is where the plane's own turn is held
gax := line(hint((110.85, 0)), hint((50.85, 103.9))) in G
pax := line(hint((-84.62, -48)), hint((-4.62, -48))) in Q
gax.p1 in std.front
gax.p1 distance(120) gax.p2
pax.p1 distance(80) pax.p2
horizontal pax

// the pitch cones: the gear's pitch angle, M on both, and the two touching there
gc := std.sets.Cone(gax, half: 60deg)
pc := std.sets.Cone(pax, half: hint(30deg))
M in boundary(gc)
M in boundary(pc)
boundary(gc) tangent(at: M) boundary(pc)

// the two pitch radii at M, and the shafts: square, and E apart
M distance(Rg) gax
M distance(Rp) pax
gax angle(90deg) pax
gax distance(E) pax
```

`44 params, 44 equations, structural rank 44; DOF 0`. The gear's apex on P makes P the gear cone's
tangent plane at M, and `gc tangent(at: M) pc` makes it the pinion's, so the pinion's apex lands
on P unasked. The pinion's plane stands on two axes the solve turns, held square, with its origin
at M; `horizontal pax` fixes its remaining turn. Γ = 60°, γ = 29.564957707°, ε = 10.722102067°.
`hypoid_pitch_cones.sv` is this document in the app; `gcs-core/tests/fixtures/hypoid_pitch_cones.sv`
builds the same pair without naming the cones, and the tests find the two agree to 2e-11.

### 2.15 An arc placed by its length: DOF 0, well

```sv
use std
use std.place (horizontal)

in std.front {
  o := point
  s := point hint((10, 0))
  e := point hint((3, 9))

  a := arc(o, s, e)
  radius(10) a
  length(5 * pi) a        // a quarter of the circumference: the sweep is 90°
  o horizontal s
  fix((0, 0)) o
}
```

`5 params, 5 equations, structural rank 5; DOF 0`, with `e` straight above the centre at `(0, 10)`
from a seed that was not; `length(15 * pi) a` puts it straight below. `belt_wrap.sv` is the useful
version: an open belt as one tangent chain over two pulleys, with `length(wrap) big` in place of a
centre distance.

### 2.16 A bisector, stated as two equal angles: DOF 0, well

```sv
use std
use std.place (horizontal)

in std.front {
  a := point
  b := point hint((40, 0))
  c := point hint((10, 30))
  d := point hint((25, 10))

  ab := line(a, b)
  ac := line(a, c)
  ad := line(a, d)
  horizontal ab
  ab angle(60deg) ac
  a distance(40) b
  a distance(30) c
  a distance(20) d

  ab angle(ad, ac) ad     // the angle from ab to ad is the angle from ad to ac
  fix((0, 0)) a
}
```

`6 params, 6 equations, structural rank 6; DOF 0`, with `d = (17.3205, 10)`: `ad` at 30°. A shared
unknown instead (`param beta: Angle`, `ab angle(beta) ad`, `ad angle(beta) ac`) is `7 params, 7
equations` — an extra unknown only to be equated away. `ab angle(ab, ac, sense: cw) ad` puts `ad`
at −60°. `reflection.sv` states the law of reflection as `incoming angle(m, outgoing) m`, with the
classical proof as a `claim` judged a theorem.

### 2.17 A hanging rope: DOF 2, under, on purpose

```sv
unit mm
use std

in std.front {
  a := point
  b := point hint((100, 0))
  fix((0mm, 0mm)) a
  rope := curve(a, b)
  length(150mm) rope
}
rope minimizes integral(p.y over p)
```

`3 params, 1 equations, structural rank 1; DOF 2` and `minimum: rope minimizes integral(p.y over
p)`: the two freedoms are `b`'s (the third parameter is the length, which `length` holds), and
dragging `b` re-hangs the rope. With `b` held at `(100mm, 0mm)` the rope is
`a cosh((x − 50)/a) + c` with `2a sinh(50/a) = 150` to 1e-9 (`catenary.sv`). `maximizes` stands it
up as an arch, reported a maximum.

### 2.18 Dido's problem: DOF 0, well

```sv
unit mm
use std

in std.front {
  a := point
  b := point
  fix((0mm, 0mm)) a
  fix((100mm, 0mm)) b
  shore := line(a, b)
  strip := curve(a, b)
  length(130mm) strip
}
strip maximizes integral((p.x * t.y - p.y * t.x) / 2 over (p, t))
```

`1 params, 1 equations, structural rank 1; DOF 0` and `maximum: …`: the strip enclosing the most
land against the shore is an arc of a circle, `R sin α = 50`, `2Rα = 130`, to 1e-9 (`dido.sv`).

---

## 3. Working checklist

1. Declare points, seeded roughly where you mean them — near enough to pick the right branch.
2. Declare lines, arcs and circles from them; use a chain for a contour.
3. State relations (levels, tangencies, equalities), then dimensions. Model relationships, not
   coordinate tables.
4. `fix` one point (`fix((0, 0)) a`), and any number that is given rather than solved.
5. Run `solventc`. Aim for `well` and DOF 0 unless freedom is intended.
6. On `conflict`, read the minimal set. On `over`, find the dimension the others imply. On
   `under`, ask what can still move.
7. Prefer a word to an unknown: equal angles are `l1 angle(l3, l4) l2`, an arc's extent is
   `length(L) a`, a ratio left out of a turn is found by what reads the motion. An unknown you do need is declared,
   `param a: Length hint(…)`.
8. In space, draw each thing in the plane that shows it true, relate across planes with ordinary
   words, build a plane the solve turns on axes, and check with `--where PLANE`.
9. Add `claim`s for the consequences the figure was drawn to show.
   A sheet cut flat and bent is `std.panels.Developable(a, b)`, its band `distance(<= t, side:
   outside)` and its pattern `std.panels.Development(panel, s, d: t / 2) in plane`, placed by two
   relations.
10. Build solids from the solved profiles, then write their presentation in a `.svd`.
    A part you are given as a STEP file is `use NAME` and `part := solid(NAME)`: draw only what
    you change, and state it of `part`, never of the given body (1.14, *A given body*).

The worked corpus is `rust/examples/`, each file headed with its purpose. Read `rect_fillets.sv`
first; `gear_trace.sv` is the deepest; `engine.sv` and its `engine/` modules are the largest.

| task | example |
|---|---|
| tangent contours | [rounded rectangle](../rust/examples/rect_fillets.sv) |
| arc-length and equal-angle constraints | [belt wrap](../rust/examples/belt_wrap.sv), [reflection](../rust/examples/reflection.sv) |
| traced mechanisms and curves | [Jansen](../rust/examples/jansen.sv), [Peaucellier](../rust/examples/peaucellier.sv), [gear trace](../rust/examples/gear_trace.sv) |
| curves stated by their rates | the [rates](../rust/examples/rates/) series: a tractrix drawn and written in place, a clothoid transition, a chain shot to its far end, a pursuit refused at the capture, a geodesic on a cone |
| repeated features and components | [flange](../rust/examples/solid_flange.sv) |
| sheets cut flat and bent | the [developable](../rust/examples/developable/) series: a frustum's sector, duct adapters, a mitre template, a rectangle to a round, a dory's strake on its plywood |
| lofts and sweeps along a path | [elbow](../rust/examples/solid_elbow.sv), [reducer](../rust/examples/solid_loft.sv), [bend](../rust/examples/solid_bend.sv), [square to diamond](../rust/examples/solid_twist.sv), and the [lofts](../rust/examples/lofts/) series: a chain as a path, twist and scale laws, threads and springs, several sections on rails, two faces drawn apart, a section held to its rails |
| a reusable solid with a preview | [cylinder component](../rust/examples/vtwin/components/cylinder.sv), [its drawing](../rust/examples/vtwin/cylinder.svd) |
| views and projection | [bracket](../rust/examples/bracket.sv) |
| layouts in space | [skew axes](../rust/examples/skew_axes.sv), [spatial surfaces](../rust/examples/sphere_cone_cylinder.sv), [hypoid pitch cones](../rust/examples/hypoid_pitch_cones.sv), [sundials](../rust/examples/sundial/horizontal.sv) |
| rounds and chamfers | [rounds](../rust/examples/rounds/) |
| motions and generated solids | [indexed pattern](../rust/examples/solid_indexed_pattern.sv), [lantern generation](../rust/examples/lantern_generation.sv) |
| a point's envelope, an inner envelope and a claim over a motion | [Wankel](../rust/examples/wankel/wankel.sv) |
| a modular assembly | [engine](../rust/examples/engine.sv) |
