# What a component gives: plan

**Status: built, all four steps of the [order](#order) ([0.415], [0.416], [0.417], spec §8.3).** What
was decided while building is under [What was settled](#what-was-settled); who may cut a solid it was given is
still [open](#open).

One decision came first: **a component that declares nothing it gives is closed**. The text below is the
case as it was made, before any of it was built.

A component says what it takes: a formal typed by an interface is read only as far as the interface
goes (§8.1). It cannot say what it gives. Everything it makes can be read from outside at any depth,
so a parent comes to depend on a part's insides. `private` does not close this, by rule: a group
that names private geometry hands it on (§13.3, [0.272]). Here a component states what it gives, in
the types it already uses for what it takes, and nothing else of it is a name outside.

## The form

```
interface Spigot { front: face, pilot: face }
interface Seat { seat: face }

component Propshaft(rear: Flange, front: Flange)
    gives (rear_face: Spigot, front_face: Spigot, yoke: solid) {
  …
  rear_face := {front: rear_flange.front, pilot: rear_flange.pilot}
  …
}
```

`gives` takes a list as the formals do, `name: type`, and each type is one an interface's member may
have. Each name is one the body defines, or one of the component's own formals: what a part was
given is often what its neighbour needs of it (a gear's teeth).

## The rules

- **G1. Closed.** From outside, an instance has the names it gives and its own frame, `std`, which
  every mate reads. Any other is E101, as a member an interface does not declare is today. A
  component with no `gives` has its frame alone. This holds at every level: a parent reads its parts
  by what they give.
- **G2. A name is given as far as its type goes.** A group given under an interface is a group of
  that interface's members and no more (`Walk::typed`, as for a formal). An instance handed out so
  does not hand out its insides.
- **G3. A solid given is a solid, and its faces are given by name.** Through `{body: solid}` a
  reader can today read `body.top`, where `top` is an edge of a sketch inside the part. That is a
  name nobody promised. A member or a formal typed `solid` has no faces to read, and a face is a
  member of its own, typed `face`, of a group: `side := body.top` names no face, and `{seat:
  body.top}` does. A point's, line's or plane's own fields (`line.p1`,
  `plane.normal`) are part of its type, and stay.
- **G4. Checked at the definition.** A name given that the body does not define is refused from the
  text, whether or not the component is used. Its type is judged at the first instance and said at
  the definition, as E108 and E109 are. Each name given is made in every instance: one made only
  under a `when` is refused.
- **G5. A file's `preview` reads its own file's components whole.** This is where a unit is
  inspected. A preview is never imported (§14.4), so nothing outside the file can come to depend on
  what it reads. A component of another file is read there by what it gives.

Reports, drawings (`.svd`), exports and the tools see everything, as now.

## What it replaces

- `private` inside a component, and at a document's root, where all it does is hide a name from the
  drawing, which is to see everything. About 1,120 uses. `construction` is a different fact, and
  stays.
- W204 (a path into an instance's instance): such a path is E101.
- The `ends`, `mates` and `is` groups that exist to get round W204.

## What was tried

On a copy of the rear axle (`claude/blissful-einstein-86e7yh` at `5543b789`), with `solventc` built
from `main` at `a3b0e110`.

**What an interface can hold.** `face` already works as a member: it is checked (a point given for
one is E103), `touches` takes it, and a relation word's operand may be typed by it. So the issue's
question of a member type for a face is answered, and no new type is needed.

**The unit's own test is the hard case.** The joined axle reads two names of `Mounts`.
`mounts/mounts.sv`, which tests it, reads 30, up to four levels in:

| reader of `Mounts` | distinct names read | what they are |
|---|---|---|
| `rear_axle.sv` | 2 | the faces the subframe's seats bear on |
| `mounts/mounts.sv` | 30 | bolts, washers, rubber, the wrenches' room |

Giving what the test needs would undo the boundary. So the test was moved into `unit.sv`'s
`preview`, its stand-ins for the neighbours to a module beside it. **It makes the same 75 claims,
and all 75 hold**, in the language as it is. G5 is the only thing it asks for.

**The joints through declared faces.** The propeller shaft's and the half shafts' joints were
rewritten as relation words typed by interfaces of faces, which hold the reader to what is declared:

```
a: Spigot bolts_to b: Spigot := {
  claim a.front touches b.front
  claim a.pilot touches b.pilot
}
shaft.rear_face bolts_to pinion_face
```

| document | claims before | claims after | |
|---|---|---|---|
| `propshaft/propshaft.sv` | 108 | 108 | the same verdicts, its four faces touching |
| `halfshaft/halfshaft.sv` | 116 | 116 | the same verdicts, its two faces touching |

A word reading a member its interface does not declare is E101. (The half shaft was first brought to
today's spelling, a point `in` a line where it said `coincident`, in both copies: the branch is
older than `main`.)

**What the corpus reads.** A count over the text of the library and the examples (394 files):

| | |
|---|---|
| definitions drawn as a named instance | 239 |
| of them, never read from outside | 45 |
| read by one name | 125 |
| read by two or more | 69 |
| reads that index a repeated member (`u.p[i]`) | 12 of 1,734 |
| formals typed `solid` | 27 |
| of them, whose faces the body reads | 0 |

So most definitions need no `gives` or one name in it, and G3 breaks no formal in the corpus. The
count is rough: it does not follow reads through a group, a formal or a relation word.

## The axle in this form

`rear_axle.sv` reads 28 names of its units today, up to five levels deep. In this form:

| component | gives |
|---|---|
| `Differential` | `input: Flange, left: Flange, right: Flange, input_face: Spigot, left_face: Seat, right_face: Seat, left_bush: Seat, right_bush: Seat` |
| `Propshaft` | `rear_face: Spigot, front_face: Spigot, yoke: solid` |
| `HalfShaft` | `plate: Seat, nut: Seat, shoulder: Seat` |
| `WheelEnd` | `nut_seat: Seat, ring: Seat` |
| `Subframe` | `left: Seat, right: Seat` |
| `Mounts` | `left_stop: Seat, right_stop: Seat` |

```
shaft.rear_face bolts_to diff.input_face
left_shaft.plate bears_on diff.left_face
left_shaft.nut bears_on left_wheel.nut_seat
left_shaft.shoulder bears_on left_wheel.ring
diff.left_bush bears_on subframe.left
mounts.left_stop bears_on subframe.left
```

This part is on paper: the joined axle was not run.

## Order

1. **`gives` and G1–G4, for a component that writes it.** Gates: the issue's table with every row
   E101; a name given and not defined, refused in a component nobody draws; a solid's face read
   through `{body: solid}`, refused.
2. **G5.** Gate: a unit inspected in its preview, and the same reads refused from a document that
   uses it.
3. **The corpus**, each component given the names read of it, found by the compiler and not by the
   count above. Gate: `tests/examples_sv.rs`, no solved coordinate moved.
4. **Closed by default**; `private` and W204 retired, `private` an error that names `gives`.

All four go in one release. With 1 alone the language has two ways to hide a name, and has grown.

## What was settled

- **A name under a `when` may be given** where it is geometry or a group, which G4 did not allow. Four
  definitions in the corpus draw one of several cases under one name, and their parents read it. It is
  judged at each instance: one whose conditions make none is E103 at the clause.
- **A repeated name may be given**, which the plan put off. The compiler's count found more than the
  text's twelve reads, and no list type was needed: each copy is of the type given, and is read by its
  index. `{ps: p}`, `p` repeated, is still E103.
- **A number worked out in a block may not be given.** It has no value outside the block even in its own body.
- **A set family gives** by a clause before its `:=`: its formals and what its braces make. Its boundary and
  its faces are the set's own.
- **A face handed to a component has its surface there**, so a formal typed `solid` needs no faces, and has
  none.
- **A relation word's use keeps its name** (`rim := a round(r) b`, §9.9) and what it makes is read as
  before. No document in the corpus reads into one from outside a component.
- **A band's `seam` and `seam_end`** stand where its `start` and `end` do, and are not given.
- **A name of the elaborator's own** is still kept from every reader by the table `private` used.
- **A drawing, a report and the tools name everything**, what was `private` included.

What the corpus came to, counted by the compiler: 331 components give 554 names, 242 of them one
name. 417 documents solve, and no solved coordinate moved. Two documents, `engine.sv` and its parts,
have geometry under new names, since a piston's bosses are drawn by a component for each case.

Closing by default found a fault that step 1 had made common: a dimension that read a number its
interface does not declare was dropped, and the drawing said to be solved. It is E101.

## Open

- **Who may cut a solid it was given** is the host rule of [ports-plan.md](ports-plan.md) (P3, not
  built), and is not settled here.
