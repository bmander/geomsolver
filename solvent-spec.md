# Solvent: A Declarative Language for Constrained Geometry

**Specification, Draft 0.417 — January 2027**

What changed in each draft, newest first, is the
[language changelog](docs/solvent-changelog.md); a **[0.n]** mark in the text below points at
the entry that introduced or amended a rule.

*"Solvent" is a placeholder name; nothing in this document depends on it.*

---

## 1. Overview

Solvent is a declarative language for describing geometry under constraint. A Solvent program does not construct geometry step by step; it declares a set of entities, relations among them, and structural facts (symmetry, connectivity), and delegates the discovery of coordinates to a solver. The language borrows its module discipline from hardware description languages: designs are built from **components**, component bodies are **unordered**, and connection between components is **aliasing** (net formation), not constraint.

### 1.1 Design principles (normative)

These principles are binding on the rest of the specification. Where a detailed rule appears to conflict with a principle, the principle governs and the conflict is a defect in this document.

**P1 — Connection is aliasing; constraint is explicit.**
Passing an entity as an instance argument makes two names refer to *one* entity **[0.13]** (a port once did too; §7). Aliasing has zero solver cost and cannot be violated. A constraint always relates *distinct* entities and always contributes residual equations (or inequalities) to the system.

**P2 — Component bodies are unordered.**
Statements within a component body form a set. Reordering the statements of a body MUST NOT change the meaning of a program. Statements interact only through the entities they name. The only ordered contexts in the language are the interiors of single statements where order is semantic (a chain's links, a face's walk, argument lists).

**[0.278]** So a statement may stand above anything it reads — a set, a chain, a line whose end it is drawn over, a contact it is stated at — in the document, a component's body, a traced body or a block. What the document leaves open is not covered: a point nothing seeds starts where the implementation puts it (one stated at a known place on a path, `m in(t == 0.3) g`, at that place **[0.334]**; one stated by both its coordinates in the plane it is drawn in, `p coords(du: 20, dv: 5) P`, there **[0.391]**), and a drawing with more than one solution, started from such points, may come to another of them when the statements are reordered. Seed the point to choose.

**[0.2]** P2 binds the *document* as well as the program text: every piece of state a document carries MUST be attached to the statement it qualifies, and MUST NOT be keyed by a statement's position in a body or by an entity's index (§13.1). Without that rule P2 is an assertion an implementation can satisfy in the parser and lose in the file format — and it fails silently, which is the worst way for it to fail.

**P3 — Hints are semantically inert.**
Deleting every seed from a program MUST NOT change its solution set. Seeds may change which solution a solver finds, or whether it converges, but never what counts as a solution. Any annotation that changes the solution set (orientation predicates, arc branch selection, tangency side) is a **constraint** and is classified as such by the implementation, regardless of surface syntax.

**[0.2]** The two are told apart by one mark, not by analysis: a number written with `=` is a seed and a solver may rewrite it (**[0.7]** the mark is now the `hint(…)` clause: a number inside one is a seed, §4.3); a number written with `==` is a constraint and a solver MUST NOT (§4.3). This is what makes Invariant H (§11) checkable *syntactically*, as that section already requires.

**P4 — Component boundaries are decomposition structure.**
A component is solvable against the entities it is written over. Implementations SHOULD exploit the component instance tree as a decomposition plan (solve interiors against the formals; solve the inter-component system over them).

**P5 — Symmetry is a claim, not a macro.**
The `ring` construct asserts cyclic symmetry. Its solution set contains exactly the symmetric solutions of the corresponding unrolled system. Implementations SHOULD solve in the fundamental domain, and one that does not MUST say so (§12.3).

### 1.2 Scope of this draft

**[0.1]** This draft specified **planar (2D) geometry only**. The entity vocabulary, constraint library, and group actions are two-dimensional. Section 17 lists the known lifting questions for 3D. This draft also excludes curve entities beyond lines and circles (no involutes, splines, or conics); see §17. **[0.2]** Curves are settled in §6.5 and splines in §6.1; **[0.42]** points, axes and planes stand in space (§6.7).

**[0.18] More precisely: the draft specifies planar geometry *solved*, with solids evaluated over it.** A document may say what object its drawing is of — a face is a region of a plane (§6.8), a solid is a face swept or a term over other solids (§6.9), and a view or a section of one is a picture the sheet asks for (§6.11) — and **nothing past the sketch is ever an unknown**. **[0.42]** The sketch reaches into space: a point may stand there, and a plane and an axis (§3.1, §6.7) are unknowns of the solve, solved with the rest of the sketch before anything below reads them. An extent is an expression (§6.9), and neither a face nor a solid owns a parameter, appears in a residual, or is reached by a constraint. The strata run one way and there is no edge back: the sketch solves, the extents are worked out, the terms are ordered, the outputs are read. So everything §15 says about a solver, and every count in §16.3's ledger, is unchanged by the presence of an object — which is the whole of what makes the addition affordable.

### 1.3 Conformance keywords

MUST, MUST NOT, SHOULD, SHOULD NOT, and MAY are used as in RFC 2119. Text marked *non-normative* is explanatory.

---

## 2. Lexical structure

- **Identifiers:** `[A-Za-z_][A-Za-z0-9_]*`. Component names are conventionally capitalized; this is not enforced.
- **Keywords:** `component`, `param`, `point`, `circle`, `line`, `frame`, `path`, `repeat`, `cycle`, `ring`, **[0.72]** `when`, `about`, `as`, `next`, `prev`, `hint`, `at`, `fix`, `ccw`, `true`, `false`, **[0.2]** `curve`, `over`, `spline` (and `ellipse`, until **[0.15]** made the ellipse a library component — `Ellipse` in `std`, a computed point on a datum traced as a curve, whose contacts are the curve's; and the word is a name since **[0.395]**). **[0.7]** `unit`, `class` and `style` in, `construction` out; every constraint is a prefix or an infix operator (§9.2), so `coincident`, `equal`, `tangent`, `curvature`, `symmetry` and `distance` are the words a statement is written with — it is a class now, and the base sheet is what draws it dashed (§13.2). **[0.4]** In a chain (§6.6) the word `close` is meaningful *contextually*; it is not reserved, and an entity may bear it as a name. **[0.19]** It is read the same way after `->` inside a `face`'s brackets (§6.8), which is the other place the language draws a loop. **[0.8]** `to` is retired: the plain corner is the `->` marker, and threading is stated at the joint rather than inferred from the operands. **[0.5]** A coordinate seed is written `hint at` (§6.4). **[0.7]** Every seed is written in one `hint(…)` clause (§4.3, §6.4); `hint at REF` kept its own form inside a trace block (§6.5.1) until **[0.14]**, when a place became the `at:` and `bearing:` keys of the same clause — `hint(at: REF, bearing: β)` — so `at` after `hint` is refused, and `bearing` is a key and no keyword. **[0.10]** `plane`, `in`, `project` and `fold` in (§6.7); `from` is contextual there as it is in a trace family. **[0.42]** `axis` in; `frame`, `fold`, and `from`, `offset` and `through` as a plane's labels, out — a plane's brackets take `u:` and `v:` and nothing else. **[0.13]** `port` is retired (§7), and a name since **[0.395]**. **[0.18]** `face` and `solid` are element keywords (§6.8, §6.9) and `view` and `section` open a statement (§6.11); `cut` is the body rule's own word and `on` gains a reading over two solids (§9.2), so both join the operator words a name may not be. **[0.32]** `union` is the body rule's too, and joins them; `on` loses its reading over two solids. **[0.42]** `on` is no constraint word: `coincident` says incidence (§9.2). **[0.20]** `view` and `section` leave model source for the drawing (§6.11). The eight labels a solid's brackets take — `from`, `to`, `depth`, `through`, `along`, `about`, `sweep`, `sense` — are **contextual**: they are read as labels inside the brackets that take them and are reserved nowhere, so a `param` or a point may still bear any of them as a name (`face := -(fw + D / 2)` is idiomatic). A declaration's *name*, however, may not be an element keyword, and three shipped examples renamed a line that had been called `face`. **[0.94]** `meshing` is an element keyword (§6.15.4); one shipped example renamed a motion that had been called it. **[0.164]** `scenario` is a keyword (§9.11); the words of a scenario's lines — `fixed`, `pinned`, `load`, `pressure`, `accelerate` and the outputs — are contextual, read so only there. **[0.165]** `of` is a keyword, a solid's trailer as `in` is (§6.9); `material` is contextual, read so only as a definition's call. **[0.166]** `beam` is contextual, read so only as a definition's call (§9.11), and `of` trails it as it does a solid. **[0.170]** At the head of a scenario's line `plane` opens a reading of a solid in its plane, and `stress` and `strain` after it are contextual, read so only there. **[0.182]** `repeat`, `cycle`, `ring` and `when` open a block only where a header follows them: a definition may bear one as a name (`ring := Gear(…)`), and a statement that starts with it is about that name where the next token is `.` or a constraint word with no `{` opened on the line (`ring.std.origin coincident hub`, `ring coincident hub`) — neither of which a block's header, a count, a condition or a walk running on its line to the `{`, begins with. **[0.206]** `cut`, `union` and `common` are words of `std.solids` (§6.9), no longer reserved: a file may name a thing so. `every` is read in a claim, `claim every q in a: q in b` (§9.8), and **[0.411]** at the head of a statement wherever a name follows it (§9.6). **[0.186]** `ccw` and `cw` are calls and nothing else (§9.6): a definition may bear either as a name (`cw := ConjugateWheel(…)`), and the word with no `(` after it is that name wherever it stands — opening a statement (`claim cw.body clear(1mm) ccw.body`, `cw.rim.center coincident hub`) or after a constraint word (`hub coincident cw.rim.center`).
- **Literals:** decimal numbers with optional unit suffix (`10`, `2.5mm`, `30deg`). The constant `tau` (= 2π) and `pi` are predefined.
- **Comments:** `//` to end of line; `/* ... */` nesting not required.
- **Operators and punctuation:** `== + - * / ( ) { } [ ] , : . := -> ~ @`
- **Shorthands [0.44]:** `@` is the word `coincident` and `~` the word `hint`, read as those words wherever they may stand.
- Whitespace and newlines are insignificant except as token separators. Statements are newline- or `;`-terminated; implementations MUST accept either. A line's end inside `(…)` or `[…]` ends no statement, a value's `NAME := EXPR` among them **[0.262]**.

---

## 3. Types and dimensions

### 3.1 Value types

| Type | Meaning | Free DOF when unconstrained |
|---|---|---|
| `Int` | compile-time integer (parameters, counts, indices) | — (elaboration-time) |
| `Scalar` | dimensionless real | 1 |
| `group` | named bundle of numeric values, geometry aliases, or nested groups (§8.1) | 0 of its own |
| `Length` | real with length dimension | 1 |
| `Angle` | real with angle dimension | 1 |
| a quantity: `Torque`, `Power`, … **[0.244]** | real with the dimension of a named quantity (§3.3) | — (given, never an unknown) |
| `Point` | a position in the plane it is drawn in, or **[0.42]** in space where it is drawn in none | 2 in a plane; 3 in space |
| `Line` | segment between two `Point`s; its infinite carrier is what constraints read **[0.2]** | 0 of its own (4 through its ends) |
| `Circle` | center + radius | 3 |
| `Arc` | center + radius, its start and end on that circle | 5 |
| `Axis` | a directed line in space with no start, drawn in no view **[0.42]** | 2 (its direction), and 2 more once a relation reads where it is |
| `Plane` | **[0.42]** a plane in space: its attitude two axes `u`, `v` through its origin **[0.43]**, and where it stands; a **view**, the points drawn in it having its own coordinates (§6.7) | 3 of its own (where it stands), beyond its axes'; a bare `plane` is 7 with the axes it mints **[0.43]** |
| `Path` | directed piecewise boundary curve | 0 (derived object) |
| `Face` | a planar profile (§6.8) | 0 — it owns no parameter |
| `Solid` | a face swept, or a term over other solids **[0.18]** | 0 — it owns no parameter |
| `Surface` | an analytic boundary patch read from a solid (§6.13) | 0 — it owns no parameter |
| `Motion` | a rigid-motion family about solved geometry (§6.14) | 0 — it owns no parameter |
| `Envelope` | the zero-normal-velocity locus of a moving surface (§6.15) | 0 — it owns no parameter |

**`Face`, `Solid`, `Surface`, `Motion` and `Envelope` are evaluated after the solve.** None owns a coordinate, allocates an unknown, or contributes a planar residual; none may be an argument of a planar constraint of §9.3, be dragged, be dimensioned, or be put on a plane with `in`. What each *is* is settled once the drawing has been solved and every extent worked out (§1.2, §6.9). A kind of this stratum therefore adds nothing to §16.3's ledger.

**[0.2] `Line` was a 2-DOF undirected infinite line with a `.dir` field in 0.1.** It is now a segment between two points, and every constraint that reads a line reads the infinite carrier through those points — which is what `parallel`, `perpendicular`, `in` and `angle` mean by a line anyway. **[0.413]** What is asked of the piece drawn — `length`, a chain, a face — reads its ends; as a set of points a line is the infinite line (§6.21), and the piece is `std.sets.Segment(a, b)`.

The change is a concession to cost. A 2-DOF line is a second representation of a line alongside the one every constraint already works in, so it needs its own column layout and its own kernel for roughly fourteen constraint types, and the whole return is that §16.3's ledger comes out differently. Where a drawing wants a line with no ends — a datum, an axis — it says so with a construction segment, or **[0.42]** in space with an `axis` (§6.7), which has none.

### 3.2 Sub-entities

Compound entities expose sub-entities by field access. Sub-entities are ordinary entities and participate in aliasing and constraints.

| Entity | Field | Type |
|---|---|---|
| `Circle` | `.center` | `Point` |
| `Circle` | `.r` | `Length` |
| `Arc` | `.center`, `.start`, `.end` | `Point` |
| `Arc` | `.r` | `Length` |
| `Axis` | `.x`, `.y`, `.z` | its unit direction — seeded by `hint(dir: (…, …, …))` (normalised) and held by `fix(dir == (…, …, …))` **[0.42]** **[0.45]** |
| `Axis` | `.px`, `.py`, `.pz` | `Length` — where it stands: its point nearest the world origin, held by `fix(origin == (…, …, …))` once a relation reads it **[0.43]** **[0.45]** |
| `Plane` | `.u`, `.v` | `Axis` — its axes, through its origin **[0.42]**; minted where the slot is not written (`P.u`, `P.v`) **[0.43]** |
| `Plane` | `.origin` | `Point` — drawn in the plane and held at its `(0, 0)` **[0.42]** |
| `Plane` | `.x`, `.y`, `.z` | `Length` — where it stands in space: read by a seed, seeded by `hint(origin: (…, …, …))` and held by `fix(origin == (…, …, …))` **[0.42]** **[0.45]** |
| `Line` | `.p1`, `.p2` | `Point` **[0.2]** |
| `Face` | its edges | aliased boundaries |
| `Solid` | `.near`, `.far` | a prism's two caps, at the higher and the lower ordinate **[0.18]** |
| `Solid` | `.<edge>` | the side swept from the edge the source called `<edge>` **[0.18]** |
| `Solid` | `.start`, `.end` | a partial revolution's two caps **[0.18]** |
| `Solid` | `.volume`, `.area`, `.bounds.x0`… | what a report measures off it (§16.3) **[0.18]** |

**[0.18] A solid's derived names are *paths*, and a path is not a sub-entity.** A face of a solid carries no coordinates, joins no alias class and is no operand of a relation over entities — but **[0.66]** a face path names a **set**: **[0.68]** the face as the solid has it, bounded by its edges, and `.surface` the surface it lies on (§6.21). A prism's flat face's surface is one the solve reads — a cap the profile's plane at its extent, a straight side the plane through its edge along the profile's normal — so `p in boundary(b0.near.side)` and `v1 tangent(at: v1.origin) boundary(b0.near.side)` read it as any set; a point or a plane drawn on the bounded face itself, **[0.266]** a point is put on a revolution's side too, `q in boundary(ring.section.side)`, and a plane touches it, what the edge sweeps about the axis: a cone, a cylinder or a flat over a line, a torus or a sphere over a circle or an arc, written alone `q in(about: ax) section`; **[0.280]** a partial turn's ends are the planes the face stands in, `boundary(part.start.side)` as drawn and `boundary(part.end.side)` turned; a prism's curved side's surface and what a spline sweeps about an axis are read by a point, at a place on the curve the solve finds, and not by a claim, and **[0.356]** a plane touches one at a point said to be on it; a drafted prism's side over a circle or an arc is a cone, read as a cylinder is; a drafted prism's flat side leans as the solid's does, on one side of the face's plane; a curved side drafted, a through prism's caps (**[0.199]** `std.solids.Through`), an end of a whole turn and what a motion sweeps are not sets the solve reads yet (**E040**). **[0.270]** A face family's are: `q in boundary(body.sec.bc.side)` puts `q` on what the section's edge `bc` sweeps, a line, a circle or an arc, at a station of its own whose number the solve finds, and `boundary(body.start.side)` and `boundary(body.end.side)` are the planes its caps lie in; a claim of one is **E040**. **[0.364]** A plane touches such a side, `v1 tangent(at: p) boundary(body.sec.bc.side)`, at a point `p` said to be on it, `p in boundary(body.sec.bc.side)`, in either order: both are read of the surface the edge sweeps as the family's number and the place along the edge run. With no such statement of `p`, or for anything but a plane, a tangency is **E040**; of a family whose station holds a joint driven by a law it is **E061**. **[0.371]** A station that states a rate is read where its frame is known without integrating it: along a straight guide, or along one in a plane with `initially` said of that plane's normal; else a use of a side is **E040**. Over a named chain a side is one name, and what is put on it is on the link it starts nearest, that link's surface carried past its joints; `start` and `end` are the first link's and the last's. **[0.381]** A prism's and a revolution's faces are read so however the set says it: over another set (`p in w`), by a number of its own, along a world axis square to the section, or turned under a frame that turns about a line. A side is named through a chain or a hole's loop as the solid names it (`plate.bore.loop.ab`). A region's point reads any face, bounded or by its surface, off the solid after the solve. Otherwise the path is what a report writes a number under (`block.side_l.area`) and what a derived picture labels a stroke with. **[0.100]** A face family (a loft or a sweep along a path) has `.start` and `.end` caps and walls named by its section's edges under the instance, hole boundaries included (`duct.sec.ab`, `duct.sec.inner.loop.ab`). Through a body the operand keeps its own name, so a face of `block` inside `body` is `body.block.near` (**[0.203]** its whole path as the body's scope writes it: the `body` of an instance `hub` is `part.hub.body.near`, §6.21) — a path never renames, which is the naming problem every history-based kernel has and this one does not, because a boolean cannot renumber a name. The *sub-entities* a solid does have are the ones its declaration is written over: the face it is swept from, a revolution's axis line (or axis), and the solids of its term. Those are ordinary entities, and deleting one takes the solid with it.

**[0.42] A plane is two axes and a place.** `P := plane(u: r1, v: r2)` aliases two axes (or
drawn lines, each read as the axis from its `p1` toward its `p2`) and owns three numbers of its
own, where it stands. Its attitude is its axes': right is `u`, out of the plane is `u × v`, toward
its viewer, and up is out × u, so `v` need not be square to `u` — it says which plane, and which
side is up. **[0.43]** The axes pass through its origin, so two planes share an axis only where
both stand on it. No plane has a rotor, an angle or a `toward`: 0.6's datum `plane(origin: o,
toward: q)`, its intrinsic unit rotor `(c, s)` and the derived `.angle` are retired, and so is
0.15's reading of a plane with no attitude written as the page's, and 0.15's `frame`, which names
nothing now.

### 3.3 Dimensional analysis and units **[0.7]**

Implementations **MUST** check dimensions in expressions and constraints, and MUST NOT silently coerce `Angle` to `Scalar` or vice versa. Angle arithmetic is mod 2π where the operand is a bearing and signed where it is a turn; see §9.4. *(SHOULD in 0.1–0.6, and never implemented; MUST from 0.7.)*

**Two base dimensions**, because two is what the language has: a **length** and an **angle**. A quantity is a rational power of each — rational, because `sqrt` halves one and `sqrt(area)` is a length.

**[0.98] Three more for values: a mass, a time and a current.** A machine's sizing lives in the same table as its geometry, and its figures check as its lengths do: `torque := power / omega` is a torque because the arithmetic says so, and `torque + power` is an error. The three are enough to derive every unit of §3.3.1. **No slot of a relation is of them** — every slot of §9.3 is a length, an angle or a plain number, **[0.175]** but for `mass(m) B`, whose number is a mass (§9.11); **[0.165]** a material's properties (§6.9) are the one place a pressure and a density are asked for, and there a bare number is refused — so a figure carrying one reaches a constraint only divided by its unit (`torque / 1Nm`), as an angle reaches a length slot only through a function of it. A number of mass, time or current is in kilograms, seconds and amperes, and a length in it in the document's unit (§3.3.2): a watt in a millimetre document is 10⁶ kg·mm²/s³, and `1W / (1kg * (1m)^2 / (1s)^3)` is 1 in every document. A diagnostic names a dimension by its bases' powers and, where an SI unit is that dimension, the unit: `Length^2·Mass·Time^-3 (W)`.

**[0.244] A quantity is a type.** A formal, an interface's member or a `param` MAY be typed by the quantity its number is, and is then checked as a `Length` is (**E103**): `component Shaft(t: Torque) { … }` refuses a power where it is called, whatever its body does with it.

| type | dimension | read in |
|---|---|---|
| `Mass`, `Time`, `Current` | Mass, Time, Current | `kg`, `s`, `A` |
| `Frequency` | Time⁻¹ | `Hz` |
| `AngularSpeed` | Angle·Time⁻¹ | `deg/s` |
| `Speed` | Length·Time⁻¹ | `m/s` |
| `Force` | Length·Mass·Time⁻² | `N` |
| `Torque`, `Energy` | Length²·Mass·Time⁻² | `N·m` |
| `Power` | Length²·Mass·Time⁻³ | `W` |
| `Voltage` | Length²·Mass·Time⁻³·Current⁻¹ | `V` |
| `Resistance` | Length²·Mass·Time⁻³·Current⁻² | `ohm` |
| `Pressure` | Length⁻¹·Mass·Time⁻² | `Pa` |
| `Density` | Length⁻³·Mass | `kg/m^3` |
| `Flux` | Length²·Mass·Time⁻²·Current⁻¹ | `Wb` |
| `FluxDensity` | Mass·Time⁻²·Current⁻¹ | `T` |
| `Area`, `Volume` | Length², Length³ | the document's unit |
| `Curvature` **[0.355]** | Length⁻¹ | the document's unit |

What is checked is the dimension and never the kind: `Torque` and `Energy` name one dimension, so either is taken for the other. A bare number is one of the quantity in the units its arithmetic is done in (above), as in any typed place, so a figure SHOULD carry its unit. A quantity is given and never solved for: a call that leaves such a formal out or seeds it, and a `param` of one with no value, are **E040**. The words are types, so an interface MUST NOT take one for its name (**E001**).

- `*` and `/` **derive**: the exponents add and subtract.
- `+` and `-` **demand agreement**, and so do `min`, `max`, `hypot` and `atan2`'s two arguments.
- **[0.72]** So do a comparison's two sides — `<`, `<=`, `>`, `>=`, `==`, `!=` — which make no number but a condition, read by `when` (§12.9) and **[0.191]** by `if` (below): `relief > 0mm`, never `relief > 0`.
- **[0.191]** So do `if`'s two numbers.
- `^` takes a plain number, and a **dimensioned base takes a whole power**: `x ^ 2.5` where `x` is a length is not a dimension anybody meant, and `sqrt` is how a half is written. **[0.231]** A power written straight after a literal of one unit is the unit's (§3.3.1): `10mm^3` is ten cubic millimetres.
- The dimension an expression comes to is checked against the **slot** it is written in.

**A bare number is dimensionless, and a *context* may take one.** `a distance(80) b` is a length in the document's unit (§3.3.2) because the slot says so, and `sin(30)` reads 30 as degrees because the function does. A context may **not** speak for a second operand: `90 / N + ivp` is a plain number added to an angle, and an implementation MUST report it rather than choose. The asymmetry is the design — a slot and a function say what they want; two operands are not a context, and neither of them is authoritative.

A number an entity owns is a slot like any other, whether a `fix` holds it, a `hint` seeds it or a place in one gives it: a coordinate and a radius are lengths, and `fix(y == 15deg) p` MUST be reported ([0.377]). A direction's components are the exception, being as long as they like, though never an angle ([0.380]). So is every number asked for plainly: a contact's `t` along a line, an arc or a spline, a count and an index take a number with no unit, and a contact's `t` along a curve what the curve runs over. **[0.397]** The ends of an interval of `t` are what `t` is, and a meshing's `lag` and the roll it is touched at are angles. A number written for a word that reads none, or a second for one that reads one, MUST be reported, not dropped.

A **name** is worth a number, and where that number is *used* decides what it is: `w := 80` in a `Length` slot does not make `w` a length, since the same 80 may be a run, a rise or an angle. A unit on the literal (`w := 80mm`) says otherwise, and so does a component formal's declared type (§8) — which is what catches `x := w + phi`.

**[0.16] One namespace for a number's names; [0.41] an unknown is declared.** A number is named one way, `w := 60` — `param w := 60` when it is one of the document's inputs — and a dimension's number reads names and defines none. A name resolves by one rule (§5): a definition declares its name in the body it is written in, and a second definition of a name in one body is **E001**. An **unknown** — a number the solve answers for — is declared too: an input with no value (`param beta: Angle`, §6.3) or a formal no call binds (§8). A name nothing in scope declares is **E101**, wherever it is read; it is never made an unknown of its own accord, which turned a misspelling into a degree of freedom (0.16–0.39 called it a free variable and warned, W111). A value reading an unknown is that unknown scaled (`q := 2 * beta`), carried as the affine form it is.

| function | |
|---|---|
| `sin`, `cos`, `tan` | `Angle → Scalar` |
| `asin`, `acos`, `atan` | `Scalar → Angle` |
| `atan2` | `(D, D) → Angle`, arguments agreeing |
| `sqrt` | `D → D^½` |
| `abs`, `min`, `max`, `hypot` | `D → D`, arguments agreeing |
| `exp`, `ln`, `log` | `Scalar → Scalar` |
| `floor`, `ceil`, `round` | `Scalar → Scalar` |

`floor`, `ceil` and `round` are `Scalar`-only **deliberately**: rounding a dimensioned quantity depends on which unit you round in, and a language that silently picked one would be wrong half the time.

**[0.191] A chosen number.** `if(COND, A, B)` is `A` where `COND` holds and `B` where it does not: `pitch := if(n > 12, 2mm, 3mm)`. `COND` is a `when`'s comparisons of numbers joined by `and`, `or` and `not` (§12.9), decided as a `when`'s is — exactly, at elaboration, over the numbers in scope — so which side is taken is a fact about the program and never about the solve, and a condition reading an unknown of the drawing, or a value written over one, is refused (**E103** where a value is defined, as any value that cannot be worked out; a dimension keeps its last number, **W110**). `in`, `meets`, `parallel` and `perpendicular` ask what a name stands for, and are a `when`'s alone (**E103** here). A side MAY read an unknown, scaled and offset (§3.4). `A` and `B` are both worked out, so a mistake on the side not taken is still reported, and they MUST agree in dimension, as `+`'s operands do: the result is that dimension. It is what a number that differs between the copies of a block is written as (`a distance(if(k == 0, 5mm, 7mm * k)) q`), where a `when` makes statements. A traced curve's formula (§1.10) is compiled once and runs no branch: there a condition MAY read only the document's numbers, not what the curve is evaluated over — its formals and the geometry it reads — and a choice over a formal is made where the component is called.

**[0.406] A length MAY carry limits.** `20mm +/- 0.1mm` may be anything from 19.9mm to 20.1mm, and `25mm +/- (0mm, 0.021mm)` anything from 25mm to 25.021mm: in the parentheses the lower limit, then the upper, the lower below the upper. `+/-` binds looser than `+`, and stands only over a whole dimension or the whole value of a name. The number before it is what the drawing is solved at, and MAY lie outside the limits. **A number with limits is one number**: whatever reads its name, in whatever formula, reads the same one, and a component's own is each instance's. Where one number is wanted — a count, a condition, a fixed coordinate, an interval's end, a claimed dimension — it is refused (**E103**, **E040**); a hint and a solid's size read the number stated. The limits move nothing in the drawing: they are what its claims are judged over (§9.7). `+-` and `±` are refused, naming `+/-`.

#### 3.3.1 The literal

```
80mm     3.5in     45deg     0.5rad     12
1' 6 3/16"     3/16"     1/2deg
```

A number MAY carry a unit. The length units are `mm`, `cm`, `m`, `km`, `in`, `ft`, `thou`; the angle units are `deg`, `rad`, `grad`. `'` and `"` are the foot and inch marks.

**[0.98]** The units of a design table's figures:

| dimension | units |
|---|---|
| mass | `kg`, `g` |
| time | `s`, `ms` |
| current | `A`, `mA` |
| frequency (Time⁻¹) | `Hz`, `kHz` |
| angular speed (Angle·Time⁻¹) | `rpm` |
| force | `N`, `kN` |
| torque, energy | `Nm`, `J` |
| power | `W`, `kW` |
| voltage | `V`, `mV`, `kV` |
| resistance | `ohm` |
| pressure, stress | `Pa`, `kPa`, `MPa`, `GPa` |
| magnetic flux | `Wb`, `mWb` |
| flux density | `T`, `mT` |
| velocity (Length·Time⁻¹) **[0.218]** | `mph`, `kph` |

**[0.218]** The customary engineering units, each its exact SI definition (the international pound
is 0.45359237 kg, a pound-force that pound under 9.80665 m/s²): mass `lb`; force `lbf`, `kip`;
torque `ftlbf`, `inlbf` (one word each, as a suffix is letters only); pressure `psi`, `ksi`,
`psf`. A value in them reads back in SI (`400lbf` is `1779.29 N`), as every figure does.

A unit is a suffix only, so `48V` is a voltage and `V` alone is still a name. There is no `h` and no `min`, which are a height and a function long before they are an hour and a minute. `rpm` is an angle over a time, so `255rpm / 1rad` is the angular speed in rad/s and `255rpm / turn` the revolutions a second, `1Hz` beside it.

**Feet-and-inches is one literal**, and it is a rule the language already had: *a space is what tells the readings apart*, exactly as it does in a mixed fraction, where `3 1/2` is three and a half and `31/2` is a division. So `1' 6"` is one length for the same reason.

**[0.232] A fraction of a unit is one literal** (#1056): a whole number, `/` and a whole number written tight, with a unit straight after them, is that fraction of the unit, as a drawing writes it — `3/16"` is three sixteenths of an inch, `1/2deg` half a degree, and `1' 1/2"` a foot and a half inch. It is one number, so `2 * 3/16"` is three eighths of an inch and `3/16"^2` is 0.1875 square inches (the power being the unit's, below). What is not written so is the division it looks like: `3 / 16"` across a space, `3/16.5"` over a decimal, and `w/16"` over a name are each three (or `w`) over a length, and a bare `3/16` is the same number either way. Through 0.231 `3/16"` was 3 ÷ 16", a `Length⁻¹` that a definition took without complaint and only its use refused, and a lone fraction of an inch was written `0 3/16"`, which reads the same now.

**[0.231] A power after a literal of one unit is the unit's**, as SI writes it and as an implementation reads a figure back (`42000 mm^3`): `42cm^3` is 42 cubic centimetres, `42 * (1cm)^3`, and `65104mm^4` a second moment of 65 104 mm⁴. The power of the whole length is bracketed: `(10mm)^3` is a thousand cubic millimetres. A bare number's power is the number's (`2^3` is 8), and a name's is what the name stands for (`w := 10mm`, then `w^3` is 1000 mm³), since a name is no literal. Feet and inches are two units, so a power after them is no one unit's and an implementation MUST refuse it, saying to bracket the length (`(1' 6")^2`) or to write a number of one unit (`18in^2`). Through 0.230 a power bound the number with its unit, so `42cm^3` was the cube of 42 centimetres and a volume was written `42 * 1cm^3`, which reads the same now.

**The language therefore has no string literal.** A `"` is the inch mark and there is nothing else for one to be; every `Str` argument is written as the word it is (`at: start`), and a raw branch key is written bare (§13.1).

#### 3.3.2 `unit`

```
unit mm
```

`unit` names the document's **length** unit. A bare number in a `Length` slot is that unit, so every existing document keeps working with one added line, and a suffixed literal converts to it.

**[0.93] Without a `unit` line the document is in millimetres**, exactly as if it began `unit mm`: a bare number in a `Length` slot is a millimetre, a suffixed literal converts to millimetres (`a distance(2in) b` is 50.8), and a geometry read is a `Length`. Everything checks as under any unit: `a distance(45deg) b` is an error, and so is `Length + Angle`. What the line adds is only that it is *stated*: an implementation that writes a document back (a printer, a saved file) writes a `unit` line only where the document had one. Through 0.92 a document with no `unit` line was in unnamed *drawing units*, where a suffix was refused and a geometry read was a bare number.

**Storing the document's unit costs an implementation nothing for lengths**, because a well-formed kernel is homogeneous in length: scale every length in a sketch by a constant and no residual, no tolerance and no rank moves. **Angles are the exception, and it is not a choice**: `cos θ` is not homogeneous, and there is no consistent unit it works in other than radians. So an angle is stored in radians and converted at the text seam, which is exactly where it converts anyway; what units remove is not the conversion but the *guess*.

**[0.383] A file's unit is its own.** A bare number is one of the unit of the file it is written in, whatever the unit of the document using that file: the file's `unit` line, or **[0.93]** millimetres. Where the only `unit` line stands in the file's `preview` (§8.5), it is the file's, so a part is the size used that it is opened; a line outside the preview rules over one within it. So a formal's default and a slot of a component's body are in the unit of the component's file, and an argument at a call in the unit of the caller's. A standard library file that names no unit has none of its own: it is definitions that carry no length, and its bare numbers are its caller's.

A dimensionless expression that holds a bare number of a file in another unit **MUST be refused** (E103) where a context takes the whole for a length, or for any power of one: `distance(2 * dims.bore)`, `bore := 10` in a file in millimetres and the document in inches. Nothing says which of the two units was meant. The diagnostic names the bare number and where it is written. The expression is taken as it stands wherever a plain number is asked for (a count, a ratio, a `Scalar`, a condition), and a unit within it that makes it a length by itself settles it: `dims.teeth * 2mm` is one. Two files in the same unit are as one.

Where a document may be copied into another, a paste between documents in different units **SHOULD convert**: a figure is the same figure in either, and two inches is 50.8 millimetres.

#### 3.3.3 `pi` and `tau`

`pi` is the dimensionless mathematical constant. `tau` and `turn` are a full **turn**, which is an `Angle`. They were 3.14159 and 360 side by side with nothing saying why; units settle it, and `tau == 2 * pi * 1rad` now holds dimensionally where it used to be a coincidence of digits.

A conversion written out — `* 180 / pi` — is `* 1rad`, and the `1rad` that remains is not noise: it is the fact that `inv φ = tan φ − φ` **holds only in radians**, which the formula never said and which the check now makes it say.

---

## 4. Program structure

A program is a set of component definitions. One component is designated the **root** (by tool invocation, not by language syntax); the elaborated model is the root's instance tree.

The file tools use the file's top-level statements as an anonymous root. A file containing only
component definitions has an empty root: opening it does not implicitly instantiate its last
definition. An instance statement at file scope supplies the arguments and draws that component.

**[0.21] An instance name is optional.** `Part(args)` contributes the same statements as
`part := Part(args)`, with an independent expansion for each call. Use the named form when
constraints or drawing files need to refer to its members. An unnamed instance's internal keys
MUST NOT be exposed as writable source names. Operator calls such as `ccw(a, b, c)` retain
their existing meaning.


```
component Name(p1: Type1, p2: Type2, ...) {
    <statements>
}
```

### 4.1 Parameters

Parameters are passed by name or position at instantiation. A parameter of entity type (`Point`, `Circle`, `Line`, `Plane`, **[0.42]** `Axis`) is **bound by aliasing** (P1): the formal name and the actual argument denote the same entity. A parameter of value type (`Int`, `Scalar`, `Length`, `Angle`, **[0.244]** a quantity (§3.3), **[0.17]** `Side`) is a compile-time or definitional value; it contributes no unknowns. A `group` formal bundles values and geometry references (§8.1); **[0.84]** one typed by an interface (`gear: Gear`) names the members its argument must have and its body may read (§8.1). **[0.79]** A `path` formal takes a line, an arc, a circle, a spline or a curve — **[0.122]** or a curve traced in space (§6.5), never a surface — bound by aliasing as an entity is; the words its body writes of it are settled by the kind of the actual, and an actual that runs along nothing is **E103** at the argument. **[0.71]** A `set` formal takes a set (§6.21): a named one (`S := { p | … }`) or an instance of a set family (`std.sets.Sphere(c, r: 5mm)`), which is the set — **[0.213]** written by name or in place: a set literal (`Grow({ x | x distance(<= 2mm) c }, d: 1mm)`) or a call of a component standing whole as the argument (`Join(std.sets.Segment(a, b), std.sets.Segment(c, d))`, one inside another's alike) is the set an anonymous instance of it is, as if named on the line before; a set's surface (`boundary(S.side)`) is not one yet. It is given by position, as an entity is, and used in the body by its name wherever a set may stand (`p in s`, `p in s`, `distance(p, s)`). A named set given to a `group` formal and a group given to a `set` formal are each **E103** at the argument; a family's instance is both a set and an instance, so it fills either. A `Side` is one of the words `left` and `right` (§9.2) and is not a number: it may be passed on to another instance and written in a selector, and nothing else.

**[0.17] Which side is a word, and which way along is a sign** **[0.395]**. A distance measured **from a line** — a point to a line, a line to a line — is a **magnitude**: its solution set is *both* sides, and which one a solver finds is the seed's business (P3), as it is in every other sketcher. A negative one is an error (**E040**) wherever the number comes from, including a component's argument, since the kernel cannot tell one side from the other and the minus therefore said nothing a drawing could show. A statement that must pin a side writes the word — `p distance(12, side: left) ax`, left being of the line's own `p1 → p2` — and so does a tangency (`side: left | right`, which was `side: -1`). Where a sign is *arithmetic* rather than a convention — the run and the rise, signed from the first point to the second, and the directed angle of §9.4 — it is a sign and nothing else, because a component computes it from coordinates it is given: `distance(-5mm, along: u)`, `angle(-30deg)`. **[0.395]** The words that said the sign again are gone: `along:` and `level(…)` take `u`, `v`, `n` or a reference, `right`, `left`, `up` and `down` being names a document may give an axis, and `sense:` beside an angle's number is **E040**, as each of those words is where it names nothing, the message saying the statement to write. A component takes a side as a value of the type **`Side`** (`s: Side`, `side: s`), which is a word and not a number: encoded as ±1 it would put the unreadable idiom back one level down, inside every helper.

**Labels are mandatory for numbers and sides.** A positional argument MUST bind an entity,
group or set formal and MUST precede every labelled argument; either violation is **E004**.
An argument MUST NOT be supplied twice. For example, `Bank(crank.pin, plate.pivots.r, z: zB)`
passes the two points it is mated to positionally and a length by label, and `Cylinder(axes, fw:
12mm)` labels the numeric face-wall thickness.

### 4.2 Statement classes

Every statement belongs to exactly one class. The classification is normative because P3 depends on it.

| Class | Statements | Affects solution set? |
|---|---|---|
| **Declaration** | entity declarations, `param`, groups (`{…}`, §8.1), curves (§6.5), instance declarations, **[0.18]** the body rule (`union`, `cut` and **[0.85]** `common` over two solids, §6.9) **[0.32]** | introduces entities/aliases |
| **Constraint** | relations (prefix and infix words, §9.2), `==` equations, **pinned seeds (`==`, §4.3) [0.2]**, orientation predicates, arc-branch and tangency-side decorations, `ring` symmetry, gauge statements | **yes** |
| **Seed** *(was Hint)* | the `hint` statement (§11), **and every seed written inline in a `hint(…)` clause (§4.3, §6.4) [0.2] [0.7]** | **no (P3)** |
| **Structure** | `repeat`/`cycle` blocks, **[0.18]** `view` and `section` (§6.11), which ask for a picture and declare nothing — **[0.20]** in a `.svd` drawing, never in model source | organizational |

### 4.3 Seeds and pins: `hint(…)` and `==` **[0.2]** **[0.7]**

> **A number inside a `hint(…)` clause is a seed. Every other number is not.**

This is the only distinction between the two classes, and it is lexical on purpose. §11 requires an implementation to verify Invariant H *syntactically*; a mark you can see does that, and no analysis of what a number "is really doing" does.

```
p := point hint((0, 0))          // seed: a solve may move it
c := circle(center: o) hint(r: 25)   // seed: a solve may move the radius
a distance(80) b                     // constraint: a solve must not move it
p in s hint(t: 0.37)         // seed: the contact may slide along the curve
p in(t == 0.37) s            // constraint: the contact is pinned there
w := 100                             // neither: a number worked out while elaborating
```

**[0.7] One clause, where 0.2–0.6 had three spellings.** A seed used to be written three ways depending only on what happened to carry it — `hint at (0, 0)` for a point's coordinates, a labelled `r: 25` inside the constructor for any other scalar, `t = 0.37` for a constraint's own unknown. Three spellings for one class of thing, and the middle one was the worst: it put a number the solver will move inside the same brackets as the structure it may not, so `circle c(center: o, r: 25)` read as though the radius were as much a part of what the circle *is* as its centre.

`hint(key: value, …)` says it once, keys in any order, on declarations and on constraints alike. **The brackets after the name are what the thing is made of; the `hint(…)` after them is where the solve begins.** It also mends the headline of this section, which was only ever approximately true: `r: 25` was a seed written with `:`, and `w := 100` is not a seed at all.

The three retired spellings — `point p at (0, 0)`, `point p hint at (0, 0)`, `circle c(center: o, r: 25)` — MUST NOT parse. A document written against 0.2–0.6 does not load; the change is small, mechanical and worth doing once.

The last pair is why the rule is needed at all. A curve contact carries its own parameter, and
whether that parameter is free is not a fact about how it looks — it is a fact about the solution
set. A curve fitted through *m* points whose contacts are unpinned keeps *m* degrees of freedom and
can slide along itself; pin them and it does not. In 0.1 both forms would have been written the
same way and classified by intent.

**Consequences, all normative.**

1. A solver MUST NOT rewrite a `==` number. It MAY rewrite a number inside a `hint(…)` clause, and doing so is how a
   drawing records where it ended up (§13.1).
2. A statement's class is decidable by inspection. An implementation MUST NOT need to consult the
   solution set, the solver, or the geometry to classify one.
3. Deleting every `hint(…)` clause from a program leaves its solution set unchanged (P3). Deleting a
   `==` number generally does not.

**Non-normative.** The mark also settles seed *writeback*, which is what an implementation needs
when the drawing is edited by drawing on it rather than by typing:

> A seed is writable iff it is inside a `hint(…)` clause, is a literal and not an expression,
> and is reached by exactly one instance path.

The first clause is this section. The second keeps a radius written as a component's parameter
(`hint(r: Rr)`) from being overwritten with the number it happened to come to — the author said what it
*is*, not where it starts. The third is §12.7: thirty instances share one statement, and there is
no one pose to record.

---

## 5. Names, scope, and resolution

- The scope of a name is the entire component body in which it is declared (P2). Forward reference is legal and idiomatic.
- **[0.29] A name is defined by `NAME := VALUE` and in no other way** (formals and block binders aside). The value decides what the name is: a number (a value, or under `param` an input, §6.3), an element (§6), a chain joined by `->` (§6.6), an instance (§8), a group (§8.1), a curve (§6.5). `(NAME := VALUE)` is the value, so it may stand where the value may: a chain link, `(ab := line(a, b)) -> …`. **[0.41]** A constraint's number defines no name. `:=` binds loosest. An input with no value, `param beta: Angle`, declares an unknown (§3.3, §6.3). A `label:` fills a slot and defines nothing in the caller's scope. **[0.401]** What is already drawn or made is no value, and `:=` gives it no second name: `side := part.block.r`, a face, and `skin := part.block`, a body reached through another, are **E103** as `O := std.origin` is, and say so once, where they are written. Faces are named by a set of them, `side := { a | a in part.block.r.faces }`. **[0.402]** So is a second name for a chain, `side := loop`. **[0.406]** An axis or a line turned round is a value, `aft := -std.x` (§6.7); `-(-std.x)` is `std.x` and is no second name for it (**E103**).
- Redeclaration of a name within one body is an error (**E001**), whether the two are values, inputs or one of each.
- Instance members are accessed by dotted paths: `t.lead`, `g.hub.origin` — an unknown an instance left unbound included: `t.w` (**[0.41]** a dotted name nothing made is **E101**, as a bare one is). **[0.171]** An instance's **datums** are reached so too, by the spellings its body reads them by: `t.std.x`, `t.std.front`, `t.std.origin`, … name the datums of the frame the instance stands in (§8). No body can declare `std`, so the path names nothing else.
- **Components have closed model scope.** A body reads its formals and its own declarations. It may call visible component definitions and use built-in functions and constants, but cannot capture geometry, parameters or groups from the root, an importing module, or an enclosing component. Pass those dependencies as arguments. **[0.167]** The **standard datums** are the exception, and the one a body names without being handed: inside a definition's body, `std.front`, `std.top`, `std.side`, `std.up`, `std.x`, `std.y`, `std.z`, `std.back` and `std.origin` name the datums of **the frame the instance stands in** (§8), which at the root is the world — so a body draws `in std.side { … }` itself, and whatever places the frame places the body with it. The body's own file must say `use std` (§14.4). **[0.169]** Under a frame other than the world they are **that frame's own** (§8): `std.x`, `std.y` and `std.z` its `f.u`, `f.v` and `f.normal`, `std.back` its `u` reversed, `std.top`, `std.front`, `std.side` and `std.up` the planes over those as the world's are over its axes, and `std.origin` a point in its front at `(0, 0)`, at `f.origin`. A relation word still reads only its operands (§9.9), and a datum there is **E101** — **[0.185]** though of an instance it is given it reads that instance's, `g.std.origin` (§8). **[0.171]** Outside the body, `b.std.D` names the same datum of the instance `b` (§8). *Through 0.166 a body could not read `std` at all, and every definition that drew in a view was handed the view; in 0.167 a body under a frame other than the world was refused them (**E101**).* **[0.160]** A body — a component's, or a relation word's (§9.9) — does read the **constants of the file it is written in**: the file's own top-level values and groups' numbers (a document's outside its `preview`), and those of the modules the file `use`s, by the names the file reads them by (`engine.dims.L`, or `L` under `use engine.dims (L)`). A constant is worked out while elaborating and reads no unknown, so it is part of what the definition is, as a number written in its body is; a formal or a name of the body by the same name hides it, whole **[0.400]**: `dims.h` of a formal `dims` given only `w` is **E103**, though the file's `dims` has an `h`. **[0.184]** A group among them is a group argument there too, handed on whole (§8.1). A value that is or reads an unknown (`param c: Length`) is no constant and is **E103** where a body reads it; the numbers of the root's instances (`ball.r`), and anything of the file that uses the module, are out of reach as before.
- **[0.41]** An undeclared numeric name is **E101**. A component's unknowns are its numeric formals a call leaves unbound, each the instance's own (`t1.w`, `t2.w`); a call may seed one by leaving it unbound with `hint(…)` in its place (`T(a, b, w: hint(60))`). **[0.95]** Only a number may be left out: a call that gives no entity, path, group or set for a formal of that type is **E103** at the call, a set family's instance included, which would otherwise say nothing until something was put on it — but for **a point formal drawn in a plane formal**, `center: point in on`, which the instance then owns: a call that leaves it out makes a point of the instance's own, drawn in the plane it gave `on` (whatever plane the instance stands in), named under the instance (`k.center`) and read and held by that name, as if the body began `center := point in on`; `center: hint((x, y))` seeds it at its place in that plane, and a solve writes it back there. Given a point, the formal is that point, as any entity formal is. So `component Circle(on: plane, center: point in on, r: Length) := { p | p in on; p distance(r) center }` is called `Circle(std.front, o, r: 25)` or `Circle(std.front, r: 25)`, and both are the circle. `in` names a `plane` formal of the same component (**E103** at the call otherwise) and follows only a `point` formal. A reference to a known ambient value without an argument is an error, rather than an implicit capture. Inside a repetition, a name declared by the block belongs to each copy; other names resolve in the enclosing component. `next` and `prev` belong to the lexical cycle, and can be passed to a nested component as arguments.
- Inside `repeat`/`cycle`/`ring` blocks, the index binder (`as i`) and the pseudo-instances `next` / `prev` are in scope (§12).
- There is no shadowing: a block binder that collides with an outer name is an error (**E002**).
- **[0.17] A name that shadows a built-in is said.** The constants and functions of §3.3 (`pi`, `tau`, `turn`, `sin`, `min`, …) are known to every expression before the document is, so a `param`, a formal or a block binder of one of those names does *not* shadow it: a text carrying the name is substituted and reads the declaration, a number worked out reads the built-in, and the two answers differ silently — `tau := 35deg` passed to a `tau: Angle` formal arrived as a full turn. Each declaration — a value, an input, a formal, a block binder — is a warning at the declaration (**W112**), because the drawing is not wrong, the name is. An implementation MUST say it once per declaration, whether or not the component is ever instantiated.

---

## 6. Entity declarations

### 6.1 Free declarations

```
p := point
l := line                      // makes two points: l.p1, l.p2
c := circle                    // makes one:        c.center
a := arc                       // makes three:      a.center, a.start, a.end
```

A bare declaration introduces an entity all of whose coordinates are unknowns.

**[0.7] The children come with it.** A declaration that writes no argument list gets the ones its kind is built from, *unnamed*, and they are reached by dot access: `l.p1` is an ordinary point, and it constrains, drags and is picked like any other. Half the points in a drawing are named only because a line has to be written from something; a name earns its place when something says it twice.

**The dotted path is the name.** An anonymous child has no name in the source, so `l.p1` *is* its name, and everything that identifies an entity by name MUST agree — a constraint written against it, a selection that outlives a re-elaboration, a diagnostic that reports it.

**[0.9] The name itself is optional**, independently of everything after it: `line` alone is a syntactically valid statement — a line with no name, implicit children and no hint — and so are `line(p1, p2)`, `circle hint(r: 25)` and `arc(center: c)` — a line owns no scalar of its own, so its anonymous seeded form puts the seeds in the slots, `line(hint((0, 0)), hint((60, 20)))` (§6.2). The token after the kind keyword decides what the statement says next, so a trailing-clause word (`hint`, `knots`, `class`, `at`, `close`) can no longer be a declaration's name — the same reservation element keywords and operator words carry. A curve keeps requiring a name: its form is `NAME := trace(REF over u in (a, b))` (§6.5), and the name is what the contact constraints address. **Identity is minted on demand.** Internally the statement suffices — an anonymous element parses, elaborates, draws, drags and deletes without ever being named. The moment the *source* must reference it (a constraint applied from a tool, a dimension stated on it), the implementation MUST splice a real name into the declaration — the same bargain §6.4's writeback strikes with an unwritten `hint(…)` clause. No hidden names: a name is what the source calls the thing, and an unnamed thing has none until the source needs one. Chains are in scope (§6.6): `line -> tangent arc -> tangent line` is a fully anonymous open contour, the corner-minting rule naming shared points by the parent's dotted path.

**[0.239] A bare keyword that is an operand is a name** (#107). Where a relation wants an operand and no `->` threads the joint — `p distance(r) axis`, `axis tangent c` — an element keyword with no parentheses and no trailing clause is a reference like any other, as it is before a `.` or `[` (`axis.p1`): it resolves to what is so called, a formal being all that may be, and otherwise is **E101** at the word. An implementation MUST NOT declare an element there. After a prefix word (`radius(5mm) circle`), or with a trailing clause, it is a reference where a formal of the enclosing definition has that name, and a declaration otherwise. A bare keyword declares as a statement of its own, as a definition's value, and as a chain's threaded link (§6.6).

Where an unnamed and unseeded coordinate *starts* is not the language's business (§15). It is worth saying only that the obvious answer is wrong: two implicit endpoints both at the origin is a zero-length line, with no direction for `horizontal l` to bite on and a singular row for any tangency, so an implementation MUST NOT place them coincidently.

A **list** child slot — a spline's control polygon, a curve's arguments — has no arity to conjure children from, so a bare `s := spline` remains **E103**.

**[0.111] A spline through a chain's corners.** `rail := spline(through: rims, start: l, end: m)` is the cubic through the corners of the named open chain of lines `rims` (§6.6), in walk order — the first link's `p1`, then each link's `p2` — **one span a link**, its knots clamped and uniform, so its parameter `t` is `k` at the chain's corner `k`. Its ends are held by tangents: at the first corner along `start:` and at the last along `end:`, each a line or an axis, the curve bent there no more than the tangent asks (its second derivative square to it); an end with neither runs straight out (its second derivative nothing, the natural end). It is short for an ordinary spline and ordinary statements, all the declaration's: its control points minted under it, `rail.k1` … `rail.kn` between the first corner and the last (`n + 2` for `n` corners, the corners' points its first and last), each corner between the ends `coincident(t == k) rail`, and at each end the control point beside the corner a third of the way (over one link, half) from it toward the next control point, or, given a tangent, toward that point's foot on the line through the corner along the tangent — the foot and the lines to it private construction under the spline. The chain is read wherever it is written (P2). `through:` beside control points, `start:` or `end:` with no `through:`, are refused where written; a closed chain, or anything not a named chain of lines, is **E080**/**E103** at the reference. **[0.388]** One named line is a chain of itself alone: `spline(through: l)` is the cubic between its two ends, held along `start:` and `end:` as above and straight with neither. The spline is drawn in a plane like any (§6.7), so are its chain's corners.

**[0.235] A spline over curves is a sheet.** `side := spline(keel, w1, w2, sheer) knots [...]`, each item a spline of as many control points over the same knots and weights, is the tensor-product surface `S(u, v) = Σᵢ Nᵢ(v) cᵢ(u)`: a spline whose control points are curves, as a loftsman's waterlines are faired into a hull, its own knots and weights along `v`. Since its items share one basis along `u`, it is `Σⱼ Mⱼ(u) rⱼ(v)` over its **rails**, `side.r0` … `side.rn`, each the spline (the sheet's knots and weights) over the items' `j`-th control points — a curve in space where those are drawn in planes of their own (**[0.234]**). `sec := side at v` is **the sheet's curve at `v`**: its control points `sec.k0` … `sec.kn` each `coincident(t == v)` its rail, drawn where `sec` is written (in a plane where it is written in one), and `sec` the spline over them with the items' knots and weights. A rail over the same control points as another sheet's is the same curve, so the curves read of the two at one roll, drawn in one plane, share their control point on it: a port side and a starboard side over waterlines meeting at the stem close a face. So a face family sweeps a sheet's sections, `in lv { a := port at v … f := face(a, b, transom) }` and `solid({ p | some v: p in f at v })`. It is short for those splines and relations, all the declaration's, and is read wherever its curves are written (P2). An item that is no spline, or a spline through a chain's corners, and items of other numbers of control points, knots or weights are **E103** at the item; a sheet read at an instant names the number, `side at v`, and nothing that rides (**E103**). **[0.271]** The number may be an unknown, `sec := skin at s`, found by what holds the curve; its seed says where on the sheet the curve starts. **[0.237]** A sheet over two curves is **ruled**: its rails are lines, `side.rj` the line from the first item's `j`-th control point to the second's, so its curve at `v` has each control point `(1 − v) P₀ⱼ + v P₁ⱼ` — a loft between two sections; it takes no knots or weights (**E103**). **[0.379]** The two items may be **edges**, each a line or an arc: `spline(ea, eb)`. Both are the cubics over the weights of the arc's own, `1, c/3, c/3, 1` with `c = 1 + 2 cos h` for an arc turning `2h`: the arc exactly, and the line with its inner control points at `λ` and `1 − λ` of it, `λ = cos h / c`, which is the line; between two lines the sheet's curve is the line between its two rails. The curve at `v` is the cubic over those weights whose control points are on the rails at `v`, in a plane parallel to the two edges'. The weights are the arc's angle's and no unknowns of the drawing. A line is paired with an arc of at most 180°, an arc with an arc of the same angle, under 240°, and wherever an arc is paired the two edges lie in parallel planes; what is not so is **E080** at the curve. A whole circle has no corners to join and is **E103**; a relation of the curve is **E040**. **[0.379]** A point held on a rail that is a line, `q in side.rj` with no argument, drawn in the plane the sheet is read in, **is** the curve's control point there, whatever block holds it: the reading then places no other, and the point is where the plane meets the rail.

**[0.53] A free curve** **[0.55]** is written with the two points it runs between, `rope := curve(a, b)`: the curve runs from `a` to `b` and its shape is the drawing's to find — what an energy over it (§9.10) settles, the solution of that energy's Euler–Lagrange equation. It has no control points: how the implementation solves the equation is its own business (§15), so long as the answer is the curve the statements describe to the accuracy it reports. It owns one number, its **length**, held by `length(L) rope`, or **[0.57]** solved for where the rest of the drawing determines it, or else where the energy is stationary in it. It is drawn in the plane its ends are in, or, **[0.276]** where no one plane holds both, in space. A free curve no energy is stated over has no shape (**E040**). **[0.55]** `spline(a, b)` is a spline of two control points, refused as too short.

### 6.2 Constructor declarations

```
pitch := circle(center)
f0 := plane(u: spoke, v: std.y)   // [0.42]: two axes, the line `spoke` read as one
l := line(hint((0, 0)), hint((60, 20)))   // [0.7]
```

Constructor arguments have two behaviors, by type:

- An argument of **entity type** *aliases* the corresponding sub-entity (P1). `pitch := circle(center)` makes `pitch.center` and `center` one entity.
- **[0.7]** A child slot may hold a **`hint(…)`** instead of a reference: an anonymous point, and where its solve begins. It is the same clause as §4.3's, standing in for a child rather than qualifying the declaration it follows, so one construct means "where this begins" wherever it appears.

**[0.8] Every slot is a name, a seed, or implicit.** A written slot carries a reference or a `hint(…)`; a slot the list leaves out — by a label naming a later one, or by a chain's marker filling only the ends it speaks for (§6.6) — is an **implicit child**, minted exactly as a declaration that writes no list at all mints them, and reached by its dotted path. There is no bare `hint` meaning "anonymous and unseeded", because an empty slot already says it. (Through 0.7 a partial list was **E103** — "all the children, or none" — a rule the `->` marker retired: `(l1 := line) -> (l2 := line)` fills one slot of `l2` and leaves the rest the drawing's own. E103 remains the refusal for *more* children than the kind has slots.)

**[0.2] The value-type rule is reversed from 0.1**, which made a value argument definitional — `pitch := circle(center, R)` introducing `pitch.r == R` as a substitution. That cannot stand beside §4.3, and it is wrong on its own terms: a radius is a coordinate a user drags. Under 0.1's reading, taking hold of a rim and pulling would be an *edit of what the program means* rather than a move within its solution set, and every direct-manipulation gesture on a scalar would be a different kind of event from the same gesture on a point. **[0.7]** A value argument is no longer written there at all; it is §4.3's `hint(…)`.

A computed point, `p := point(x: XEXPR, y: YEXPR)`, is wholly defined by expressions and is drawn only as a curve (§6.5).

A radius that is meant to be *held* says so:

```
c := circle(center: o) hint(r: 25)   // 25 is where it starts
radius(25) c                      // 25 is what it is
fix(r == 25) c                    // 25 is what it is, without a dimension on the drawing
```

### 6.3 Values and inputs: `NAME := EXPR`, `param NAME` **[0.29]** **[0.41]**

```
R := m * N / 2                      // a value
param bore: Length := 50mm          // an input: a value a host may give another
param beta: Angle hint(30deg)       // an input nothing binds: an unknown of the solve
```

A definition whose value is a number introduces a named definitional value. Values are evaluated at elaboration time when all inputs are `Int`/literal, otherwise they are definitional scalars — affine in an unknown when they read one (`q := 2 * beta`).

**[0.41]** `param` before a definition marks one of the document's **inputs**: the numbers it is drawn from, and the one kind a host may give another value. Its type (`Length`, `Angle`, `Scalar`, `Int`, or **[0.244]** a quantity, §3.3) is optional where it has a value, which is then checked against it and carries it (`param w: Length := 60` is a length); a mismatch is **E103**. An input with no value is an **unknown** of the drawing, as a component's unbound formal is: it MUST state its type, which is `Length`, `Angle` or `Scalar` (a count is never an unknown, nor is a quantity) — **E040** otherwise — and its seed is its own `hint(E)`, the one keyless hint clause, which a solve writes back as it writes a point's. A seed on an input with a value is **E040**. `param` stands at the top of a document or its `preview` (a component's inputs are its formals; a block's copies share the document's — both refused where written), and a module's input MUST have a value (**E040**): a module's numbers are read by documents that do not draw it. A value reads an input as it reads any value.

**[0.139] A parameter that runs.** `param t: Angle over (A, B)` declares a **parameter**: a number that runs over the interval from `A` to `B`, neither a value nor an unknown. It MUST state its type, `Length`, `Angle` or `Scalar`, and MUST NOT have a value (`:=`) or a seed (`hint(…)`) — each a syntax error. `A` and `B` are numbers of that type, read over the values in scope as a value is, finite and not reading an unknown, and `A < B` (**E103** otherwise). It stands where an input stands. **[0.181]** A module's is its drawing's, and is not drawn where the module is used (§14.4): so a file that declares one beside the drawing reading it is used as it stands (*through 0.180 it was **E040***). **[0.271]** A component's body MAY declare one among its own statements: it is each instance's own, `hull.v`, and is read in the body that declares it and nowhere else — a component sees none of its caller's, and one written in a block is a syntax error (*through 0.238 a component could declare none*). A parameter contributes no unknown. **[0.142]** A dimension of the document's own relations may read it (through 0.141 nothing did, **E103**), and the relation then **holds for every value of it**, as every other relation of the drawing does: the drawing is a function of the parameter, drawn at the interval's start `A`, where the parameter is held. A value is worked out once and does not run, so a value reading a parameter is **E103**. The drawing is **followed** along the parameter from `A` (continuation): each station solved from where the stations before it carry it, so the branch it stands on at `A` (a linkage's assembly mode) is carried, until `B` or a **singular instant**, where two branches meet — where no drawing stands past it the motion turns back, and where one does two branches cross — and the march stops there, saying which; past it the branch is no longer the drawing's to choose. The drawing must be held at `A`: a freedom left at an instant is a free *function* of the parameter, which nothing says how to move, and it is not followed. The diagnosis counts per parameter the freedom it drives — the rank the relations reading it add to every other's, `1 DOF over t` for a four-bar's crank — and says that what freedom is left beside it is a free function of it. It is the one notion of which a face family's running number (§6.9), the formals a traced body runs over (§6.5) and the interval of a motion's roll a reading states (§6.14, §6.15) are uses — each as it was, its meaning unchanged.

A value or an input is visible throughout the body that declares it and its repetition blocks. A file may read a used module's top-level parameters and groups (§14.4) in its root body, by the module's path (`engine.dims.bore`); a component receives external values through arguments (§8). A value MUST NOT read geometry (`a.x`): a value feeds constraints, and a number read off a seed would make the solution set depend on where a solve began (P3); a *seed* may (§6.4).

**[0.283] A function of numbers.** A component whose definition is an expression is a function, and a call of it is a number:

```
component inv(a: Angle) := tan(a) * 1rad - a
component flank(r: Length) := space_half + inv(ring_alpha) - inv(acos(ring_base / r))
th_in := flank(r_in)
```

**A call means what its expression would mean written out where the call stands**, in parentheses, with each formal the argument given for it. It therefore stands wherever an expression does — a value, a dimension, a seed, a claim, an argument (`Tooth(o, at: half + inv(alpha))`), a repetition's body — reads there what may be read there, an unknown or a running parameter included, and is refused where its expression would be. It draws nothing and is no instance: no part count, tree or path has one, and naming one's member is **E103**.

- Every formal is a number: of a type `Length`, `Angle`, `Scalar`, `Int` or a quantity (§3.3). Any other is **E040**. A function has at least one; with none it is a value, `NAME := EXPR` (**E103**). A formal may have a default. A function may not take a built-in function's name (**E071**).
- Arguments are given in order, by label, or in order and then by label (`plus(1mm, y: 2mm)`): a call is written as a built-in function's is, and there is no entity to tell a number from. Each is of its formal's type, **E103** otherwise; a number with no unit takes the type, as an argument of an instance does.
- Every other name in the body is one of the numbers of the file the function is written in — a top-level value, input or unknown, a group's member, an instance's number — whatever the names in force where it is called. A name that is neither is **E101**, at the definition. A body MAY measure what its file draws (`length(post)`, §9.7), and its calls then stand only in that file's root body, where the measurement could be written: **E103** at any other.
- A function may call others, and MUST NOT reach itself (**E041**).
- A module's function is called by its path (`std.gears.inv(a)`) or imported (`use std.gears (inv)`), as any component is (§14.4).

### 6.4 Seeds written inline **[0.2]**

A declaration MAY carry the starting values of its own scalars, in a trailing `hint(…)` clause:

```
p := point  hint((0, 0))
p := point  hint(y: 12)                     // an omitted scalar is 0
q := point  hint((0, 12, 5))         // [0.42] a point drawn in no plane stands in space
t := point                                  // no clause at all
c := circle(center: o) hint(r: 25)
```

These are seed-class (§4.2, §4.3) and semantically inert (P3). They are the primitive form; §11's `hint` statement remains, for the case it is actually good at.

**[0.410] A stated radius is its own seed.** Where `radius(E)` states a circle's radius, or an arc's,
and no `hint(r: …)` seeds it, the radius starts at `E`: `rim := radius(size) circle(center: o)` says
the number once. `E` is read as a seed is, over the numbers known and the seeds of the unknowns it
names, never over a solved value; where it names an unknown nothing seeds it says nothing here.

- A written `hint(r: …)` wins.
- Only an equation seeds. A bound (`radius(<= E)`, `radius(>= E)`, an interval) and a claim do not say
  what the radius is — but a `claim { … }` block's statement seeds a circle the block declares, which
  is solved by it (§9.7). Of two equations that differ, a conflict, the first seeds.
- **An arc drawn through places starts through them.** Where an arc's centre and its start each have a
  place, the radius nothing seeds is the distance between the two, whatever radius is stated, so that
  the arc passes through its own start. Where either has none (a point nothing seeds), or both are
  one place, it is the radius stated.
- Writeback adds no `hint(r: …)` beside a radius so stated. One stated over an unknown is recorded by
  the unknown's own seed, or, where that is not writable (§4.3), by its clause. A hint the author wrote
  is kept and written back as any seed is.

It changes where a solve begins and nothing else (P3). A length or an angle stated gives no place by
itself, and seeds nothing.

**[0.7] One clause for every seed.** `hint(…)` joins the trailing-clause loop, so it is order-free against `knots` exactly as those two already are against each other. A constraint's own unknown is written the same way — `p in s hint(t: 0.4)` — and the *pin* stays in the argument list, `p in(t == 0.4) s`: `hint` marks what a solve revises, and a pin is precisely what it does not.

Two things that look like seeds and are not, and stay where they are. **`knots [...]`** is document data no solve moves. **A curve instance's values** — `e := trace(Involute(base, phase: 0).p over u in (u0, u1))` — are numbers the family takes, not numbers the solve revises.

**What `hint` marks is that a solve revises the number — not that the number is seed-class.** The two are not the same set, and the difference decides where the word belongs. Seed-class is §4.3's classification: inert under P3, so deleting it changes no solution set. That is true of a coordinate seed *and* of a callout placement (§13.1), which **[0.20]** lives in the `.svd` drawing (§13.1) and needs no `hint` even though it is every bit as inert. What separates them is who writes them. A coordinate seed is an input a solve overwrites, every time, which is the whole of what §6.4's writeback does. A placement is never touched by a solve at all: it is derived by the layout until somebody drags the callout, and from then on it records where that person put it. So a placement is not a guess about anything, and `at` there says what it means.

*Non-normative:* an implementation can therefore read `hint` as the mark of "this is the solver's to answer", which is a narrower and more useful claim than "this is inert". A reader wanting to know what may be deleted without changing the drawing should ask §4.3, which answers for both.

**Why inline is the primitive.** A seed's job is to say where a coordinate starts, and the place a reader looks for that is the declaration of the thing that has the coordinate. It matters more than taste once a drawing is edited by drawing on it: a solve that wants to record where a point ended up rewrites six characters of a declaration that already exists, where under 0.1 it would have to locate that point's `hint` statement among the body's statements, or synthesise one and decide where to put it. The first is a splice; the second is a program transformation, and it is performed on every drag.

`hint` keeps the cases inline cannot express — seeding an entity declared elsewhere, and seeding from an expression over other geometry (`hint t.lead(x: center.x + root.r, y: center.y)`).

**[0.12] A seed may read geometry, and reads its seed.** The text in a `hint(…)` clause — a declaration's or a child slot's (`l := line(hint((p.x + 10, p.y)), …)`) — MAY name another entity's scalar by its dotted path: `p.x`, `p.y`, `k.center.x`, `k.r`, `e.b`. What it reads is that scalar's **own seed**, never a solved value, so the clause stays seed-class: delete it and the solution set is unchanged, as §4.3 requires. The same clause names a place outright **[0.14]**: `hint(at: REF)` — where another point starts — and `hint(at: K, bearing: β)`, the point on circle `K`'s edge at bearing `β` from the x axis of the plane the seeded point is drawn in. **[0.33]** A place may also be a **step** from the point `at:` names: `hint(at: A, toward: B, by: f, turn: θ)` is `A + f·R(θ)(B − A)`, the fraction `f` of the way to point `B` (1 if `by` is unsaid) turned `θ` about `A` (0 if unsaid); `hint(at: A, along: L, by: f, turn: θ)` steps by `f` times line `L`'s run from its `p1` to its `p2` instead; **[0.102]** along any other path — an arc, a circle, a spline, a traced curve — by `f` times its rate along its own run where `A` meets it (at `A`'s foot on it, held within the run): an arc's by its turn, a circle's by a whole turn, counter-clockwise, a spline's and a curve's by its parameter. So `hint(at: a, toward: b, by: 0.5)` is the midpoint, `by: -1` the reflection of `b` through `a`, and `hint(at: o, toward: rim, turn: 90deg)` the rim turned a quarter about `o`. **[0.77]** For a point in space a step with no turn is taken in space, so it may run along a line square to the plane its `at:` point is drawn in. `toward` and `along` are one or the other, neither stands beside `bearing`, and `by`, `turn`, `toward`, `along` and `bearing` each need `at` — each refused at its key. **[0.33]** A place drawn in another view than the point it seeds (§6.7) is read **where it stands in space**, projected into the seeded point's view: a point of the pitch plane named in another view starts at its image there. An implementation settles such seeds once the memberships and the views' seeded poses are known, each after those it reads. An arc's radius left unwritten is its centre to its start, read once the places are settled (or the radius stated, above). `at`, `bearing`, `toward`, `along`, `by` and `turn` are keys beside `x`, `y`, `r` and `t`, and the rule of §4.3 is then lexical with no exception: a seed is what is inside `hint(…)`. A clause naming a place carries no coordinate (`hint(at: p, x: 3)` is an error at the key) **[0.42]** except a plane's: `hint(at: P, (3, 4))` is the place `(3, 4)` in plane `P`'s own coordinates, read in space and seen in the seeded point's plane, which is how a part seeds a point against the plane it is measured in. `bearing` without `at` is an error, and both are refused where they are written, as an unknown key is. (In 0.7–0.13 the place had a grammar of its own, `hint at REF [bearing (β)]`, which MUST NOT parse now; an implementation SHOULD say what the spelling became.) Both forms were a trace block's words (§6.5) and mean the same thing on the sheet. Seeds are settled once every declaration has one, so a seed reading a seed that was itself read from a third comes out right in whatever order the three are written **[0.278]** (through 0.277, only in the order they depend on). Seeds that read each other in a circle have no such order: each keeps a provisional seed, which an implementation MAY warn about and MUST NOT refuse. A read of a scalar the entity has not (`l.r` of a line), or of nothing (`nobody.x`), is **E103**. A geometry read is a `Length` (so it adds to `150mm` and not to `10`), in every document, since every document is in a unit (§3.3.2, **[0.93]**). Inside a component the names resolve as references do — a formal reads as the entity it aliases, a name inside a block's copy as that copy's. A seed written this way is an expression and is never written back by a solve. **[0.81]** The same is true of a **direction**: an axis a plane's slot mints (§6.7) is seeded `hint(dir: REF)` along an axis's own seed (`hint(dir: up)`), a line's from its `p1` to its `p2` where each stands in space (a line drawn in a view is read through that view's pose), or a plane's normal (`hint(dir: P.n)`), and `turn: θ, about: REF` turns it `θ` about a second such direction, counter-clockwise looking down it (both or neither, each refused at its key; a clause naming a direction carries no number but its turn). `plane(u: hint(dir: up, turn: -90deg, about: g), v: hint(dir: up))` is the plane square to `g` with its `v` along `up`, wherever `g` runs: a component standing a plane against its arguments starts it where it will stand. A direction read through a plane the document places is read again once that plane is placed, as a place is; reading something with no direction (a point) is **E103**.

### 6.5 Curves **[0.11]**

A curve is **a point of a component, as one of the component's numeric formals runs over an interval**:

```
NAME := trace(REF over FORMAL in ( A, B ))                    an instance's point
NAME := trace(Component(ARGS).REF over FORMAL in ( A, B ))    an instance written in place
```

`REF` names a point the component places — a declaration of its body or a nested instance's (**[0.355]** and where the call hands a nested instance the running formal as itself, `Inner(…, s: s)`, `outer.inner.p over s` runs the outer one's); a formal the component is written over does not move with the swept formal and is refused (**E103**). `FORMAL` is a numeric formal of that component, `Angle` or `Length` (**E040** otherwise); the interval's ends are expressions over the parameters in scope. A curve declares an entity and takes contacts like any other curve, each owning the curve's parameter — spelled `t`, as a spline's is, whatever the swept formal is called **[0.15]** (0.2–0.14 spelled it `u`, which an implementation SHOULD name when refusing the old key): `p in e hint(t: …)` says `p − C(t) = 0`, two residuals and one new unknown; `e tangent l` holds the line through `C(u)` along `C'(u)`, two residuals against the one unknown; `e curvature k` makes the circle the curve's osculating circle at `u`, three residuals against it. **[0.39]** Each contact owns its own parameter unless it is pinned to a name nothing defines (`e tangent(t == s) l`, `e curvature(t == s) k`, §9.2): then every contact on the curve pinned to that name owns the one unknown, so a line and a circle touching the curve *at the same place* are five residuals against one parameter. Stated instead as two contacts tied through other geometry — the circle tangent to the line — the condition holds to third order in the distance between their two parameters, and the solve is a degenerate root. A tangency needs `C'` and its derivatives in the geometry — second order — and a curvature `C''` and `C'''`: a computed point supplies them exactly from its expressions, and a locus supplies `C'` exactly (the implicit function theorem) and `C''`, `C'''` exactly as the implicit function's Taylor orders — each one more linear solve with the same Jacobian of the body, its rows read in truncated Taylor arithmetic — with their derivatives in the geometry by difference **[0.37]**. A body is read that way only through relations whose kernels an implementation has written in Taylor arithmetic; a curvature stated against a locus with any other relation in its body is an error (**E103**) naming the relation, since a residual by difference would solve to a slightly wrong circle and call it right. There is no separate curve family: 0.2's `curve NAME(FORMALS)(PARAM) = …` and 0.3's `trace POINT where { … }` are retired, and an implementation MUST refuse them with a message naming this form.

**Two ways a component places the point.** A **computed** point, `p := point(x: XEXPR, y: YEXPR)` **[0.13]** (`port p = …` in 0.12), gives the coordinates as expressions over the formals and the params; a component with one is drawn only as a curve, and an instance of it on the sheet is an error (**E103**), since nothing on the sheet holds a point to a formula. Any **other** point is placed by the body's statements — the locus form: `C(u)` is where the constraints put the point, given the formal's value and the geometry the component is written over. Traced, the body MUST determine its own coordinates — as many equations as coordinates of its own — or the curve is an error (**E103**): an under- or over-constrained locus is a curve that does not exist, and it must not elaborate quietly. **[0.119]** A body that states a rate (below) counts its rate rows instead. Drawn, the same component may be closed from outside like any other.

```
component Unwind(c: circle, datum: line, phase: Angle, u: Angle) gives (p: point) {
  t := point
  p := point
  rad := line(c.center, t)
  s := line(t, p)
  t in c                                       // the string leaves the circle...
  datum angle(u + phase) rad                   // ...at bearing u — directed, so this side
  rad perpendicular s                          // perpendicular to the radius there,
  p distance(-(c.r * u / 1rad)) rad            // and taut: let out == arc unwound
}
e := trace(Unwind(base, datum, phase: a0).p over u in (u0, u1))
```

**Over a drawn instance.** `path := trace(leg.toe over theta in (0, 360))` names a point of an instance the drawing holds. The trace is **anchored at the drawing**: the pose the instance stands in on the sheet is where evaluation begins, and the value the instance gave the swept formal is the anchor's parameter. An instance that leaves a numeric formal **unbound** makes it an unknown of the drawing (§3.3), named under the instance (`leg.theta`) so two instances leaving the same formal unbound have two unknowns — and the anchor then follows that unknown wherever the solve puts it. This is the form a mechanism is written in: drawn once with its crank free, and traced from the same statements. **[0.37]** Every other numeric formal a drawn instance leaves unbound is an unknown of the drawing in the same way (`leg.h`), and the curve is written over it as over the entities' coordinates: it is a **column** of the curve, so a contact against the curve may solve for it — a rod's length chosen so the stride touches the ground. Only the unknown itself: a formal given an expression in an unknown (`h: 2 * k`, inside an instance that left `k` unbound) is **E103**, and so is an unknown nothing on the sheet reads, which no solve could allocate.

**Over a declared parameter [0.142].** `coupler := trace(m over t)` names a point of the drawing itself, `t` a parameter the document declares (`param t: Angle over (a, b)`, §6.3): the curve is where the point stands as the drawing runs over `t`, every relation of the drawing holding at every value of it (§6.3), the drawing followed from the interval's start where it is drawn. Written with no interval it runs over the parameter's; `trace(m over t in (A, B))` runs over a stretch of it, `A < B` within it (**E103** otherwise). It is a curve of the point's view; **[0.150]** a point in space is traced in space, a curve in
space as a traced body's is, drawn in the workspace and in no view; it is a curve in space to every relation, held to at an instant or where the solve finds **[0.329]**
(through 0.328 a relation naming it was **E061**, and through 0.149 the trace was **E060**). Where the drawing stops at a singular instant (§6.3) the curve ends there. **[0.144]** A relation may hold to it as to any curve of a view — a point on it at an instant, a line tangent to it, a circle osculating it — and holds at every value of `t`, as every relation does: what moves with `t` (the relations reading it, and every relation joined to them through an unknown of the drawing) places the point at each instant, and a number of the drawing that does not run with `t` — a free value, a declared unknown or an instance's unbound number — may solve through it. **[0.328]** What the relations moving with `t` leave free is no part of the motion: a point on the curve at an instant, tied to a point of the mechanism besides (`swung := line(d, y)`), is placed by the relation holding it there, and the drawing solves through it. **[0.335]** Nor is what hangs on the traced point and does not place it: a frame on the coupler, a part drawn about the point. Where the traced point itself is left free, or what moves holds what such a curve cannot read yet, a relation naming it is **E061**, saying why (through 0.143 every relation naming it was). A curve over a whole turn of an `Angle` parameter that comes back where it started is closed, as a coupler curve is. A name that is neither a component's formal nor a declared parameter, written with no interval, is **E103**.

**Closed curves [0.37].** A curve run over a whole turn of an `Angle` formal (`over theta in (0, 360)`) that comes back where it started — a crank's coupler curve, a cam's profile — is **closed**. A contact on it has no end to stop at: a parameter carried past the seam wraps round onto the interval and stays free, since the seam is only where the interval was written to begin. A curve that does not come back (an involute unwound a whole turn) is open, and a contact on it is held to its ends.

**Over an instance written in place.** `Involute(base, phase: a0).p` binds the arguments as an instance statement would and draws nothing: the curve is the only thing made of it. The anchor is the value it gives the swept formal, or the interval's start when it gives none. **[0.42]** A traced component is solved in one plane, so a relation in space in its body (§9.2) is refused where it is written.

**In space [0.107].** A body whose relations do not read in one plane is solved in space: its points are points in space, its words between them the relations in space (§9.2), and a point a motion carries, `X coincident(under: m, t == −u) x` (§9.3), one of its rows — the motion then given to the component as a formal of its own (`m: motion`). Such a curve is **a curve in space**: written in place, over points, lines, motions and numbers (and **[0.133]** curves, as a marched body's Cauchy data, below), it declares no curve of a plane but an entity held to in space. `p in k` holds a point in space to it (three rows against its place, net two) and `k tangent(at: p) l` a line along its tangent there (two rows). A body given a motion is solved in space whatever its relations; any other is a plane's where it reads as one (the `[0.42]` rule above), and in space only where it does not. Its derivatives are exact — every order the contacts read, along the formal and in every coordinate it is written over, by the Taylor series of the implicit function along any direction and polarisation across directions. Its seeds are numbers over the formals (`hint((r * cos(u), r * sin(u), lead * u / 360deg))`); a geometric seed, an instance drawn on the sheet and an unknown of the drawing given as a number are refused (**E103**): a body traced in space reads the drawing's unknowns through the geometry it is written over. **[0.122]** A curve in space is a **path** (§4.1): a `path` formal takes it, `p in(t == s) k` pins the contact's place — the body's own formal — to `s` as a spline's `t` is pinned (in a face family, to the running number), and a seed's step runs along it, `hint(at: p, along: k, by: f)` being `f` times `∂C/∂u` at the place nearest `p`. A surface is no path (**E103** at the argument). **[0.125]** At a point a contact holds on it, `k curvature(at: p) c`, `c` a point, puts `c` at the curve's **centre of curvature** there (three equations: `C + |C′|²·((C′ × C″) × C′)/|C′ × C″|²`), where a surface's `curvature` is a circle osculating a section; a curve with no curvature at the place (a straight run, an inflection) has no centre, and the equations lose their rank there. Of a surface it is **E040**: a surface has no one centre at a point.

**Over two formals [0.108].** `S := trace(C(ARGS).p over (phi in (A, B), s in (C, D)))` is the same point as two formals run: **a surface** traced in space. `p in S` owns a place `[u, s]` (three rows, net one); at a point a contact holds there, `S tangent(at: p) l` puts a line in its tangent plane (one row), `S perpendicular(at: p) l` along its normal `C_φ × C_s` (two), `S tangent(at: p) P` a plane touching it (two), and `S curvature(at: p) k` the circle osculating its section by `k`'s plane (three, Meusnier, as an envelope's, §6.15.3). A place pinned is `p in(u == a, s == b) S`. A surface is **regular** where its two derivatives are independent; `solventc` says of each body traced in space whether it is regular over its domain or where it folds — of a flank seen from its member, the undercut. A traced surface is held to and read, not yet a face of a solid.

**Over two formals, marched [0.121].** A body traced over two formals may state a rate along either: `S := trace(Front(c, a: 40mm, b: 25mm).p over (d in (0mm, 15mm), u in (-60deg, 60deg)))` is an ellipse's offset front when `Front` says its point moves along its normal at unit speed, square to itself — a first-order PDE. The first formal is **marched**, the second **sampled**, and the surface is the **method of lines**: the second formal's interval is cut into equal pieces — 32, or as many more as hold the march (below) — of six Gauss–Lobatto nodes each, a joint node shared by the two pieces it ends — a whole turn of an `Angle` formal whose two ends meet is closed — the body's points at the nodes are one state integrated along the first formal from its home, a rate along the second is the derivative of the quintic through a piece's nodes (at a joint, the mean of the two pieces'), and between nodes the surface is that quintic. A rate along an `Angle` formal is per radian. **`initially { … }` is the Cauchy data**: what holds where the first formal starts, for every value of the second — **[0.131]** a point a motion carries among it, so a starting circle may be a drawn point turned about an axis by the second formal, `p coincident(under: spin, t == u) s`, and a trochoid the point a planar motion carries. The body's points are split by its rate rows: those whose rate along the first formal a rate row reads are **moved**, integrated; the rest are **placed**, solved at every node and step from where they last stood by the relations that read them, which must be exactly as many as their numbers (the front's normal `nl`, ten long, in its plane and square to `rate(p over u)`). **[0.376]** A point the relations hold by more than would place it is moved with the points it is held to, the relations over them differentiated along the first formal: a contact held to a surface of action by a normal drawn at it (`rates/skew_contact.sv`). So a rate along the second formal is of a moved point and is read by a rate row or by a relation that places a placed point — one over moved points alone would, differentiated along the first, tie every node of a piece together — a relation reads at most one rate along the first, and `initially` places moved points only: otherwise **E103**, naming the point. Rates that leave a freedom are **E103** naming it, as over one formal: the front's law alone leaves each node free to slide along the front, and the **gauge** that pins it — `rate(p over d) parallel nl`, square to itself — is the author's to state. At every node at every step the rates' rank is checked, and so is the surface's **regularity**, `rank [x_d, x_u] = 2`: where a node's area `|x_d × x_u|` falls below a hundredth of what it was at the home the characteristics are crossing — a **fold**, an undercut's kind — and the march is refused there; `solventc` says how far each such surface is marched, or where it folds and at which node. A march is held to the march on twice the pieces, the discretisation's error being amplified as a front focuses: **[0.288]** its pieces are doubled, to 64 and to 128, until along its road no node stands further from the finer march's surface than 2e-7 of the front's size, the front's own focusing taken out, and `solventc` says how many it is marched on. A march that 128 do not hold is refused, the count named, and its surface is read nowhere; the count is no part of the document. Contacts own a place on the surface as on any traced one (§6.5 [0.108]); its point, tangent plane and normal are exact in the place and in the geometry (the variational equations), and its curvature is not yet read (**E103**). **Cauchy data on a drawn curve [0.133].** The moved point may start on a curve the drawing has: `initially { p in(t == u) k }`, `k` a formal `k: curve` given a spline, a curve drawn in a plane — a formula, a trace, an envelope — or a curve traced in space (a `spline` formal takes a spline alone), and `t` pinned to an expression over the formals (`t == 3 * u`) as any place is. At every node the point stands on `k` where its parameter is that number: three rows, the point less the curve's point there, a curve of a plane read in space through its plane's basis, which must be held (**E103** otherwise: `fix` its axes and origin). The body's columns are then the curve's — a spline's control points, a curve's own unknowns, a traced curve's columns — so the surface moves when they do, and the march's sensitivities run through the curve's. Only `initially` of a body over two formals reads such a curve, and only so: a point on it elsewhere in the body, the curve read by any other relation, or a surface given as `k`, is **E103**. A front marched out from a cam's profile by the roller's radius is its pitch curve, and its fold the roller's undercut (`rates/pitch.sv`); the Wankel bore read off the apex's envelope is `rates/bore.sv`.

**Rates [0.119].** A body may state a condition on a **rate** along the formal it runs over: `rate(x over s)` is point `x`'s velocity as `s` runs — a vector of dimension `[x]/[s]`, so dimensionless along an arc length — and it stands where a direction is read: `parallel`, `perpendicular` or a directed `angle` with a line, and `rate(p over s) distance(k, along: l)`, the rate alone before the word, its component along `l`. A rate is never a place (`coincident`): **E103**. **[0.192]** A rate may be **compared**: `rate(x over s) equal rate(y over s)`, equal speeds, as `equal` of two lines is equal lengths, or `rate(x over s) equal l`, a speed a line's length; and `rate(x over s) angle(rate(y over s), l) k`, the angle `x`'s rate makes with `k` the one `y`'s makes with `l`, `l1 angle(l3, l4) l2` with a rate for an operand. Neither is linear in the rate, so its rows are solved by Newton from the rate before, the branch the march carries, and at the home — where a rate standing still has no gradient — from a rate in every coordinate, the root reached being the branch; a relation reading two rates any other way, or a rate along another formal, is **E103** (`length(1) rate(p over s)` still is: a magnitude is written as `equal`). The formal is always named, since a component does not know which of its formals the call runs; a component handed it as itself (`Drag(o, a: a, u: u)`) reads its own rates over the caller's, and one given a number or an expression in it is **E103**. A body that states a rate is **integrated from its home** rather than solved again at each place: its relations without a rate hold everywhere, its **rate rows** together with them differentiated along the formal fix the rates — one linear system, square by count in a plane and, in space, where a `parallel` is two rows of which the body's own rows may imply one, of full rank — and the curve at `u` is that flow integrated from the home, to a tolerance well below "solved" (`ode.rs`). The system's rank is checked at every place the march reaches: where it is lost the curve is refused there, as is a march that will not meet its tolerance in bounded steps, and `solventc` says how far each such curve is integrated. A body short of rate rows is **E103**, naming the points whose rates the rows leave free. **The home is the initial value.** Over a drawn instance it is the instance as it stands on the sheet: its rate rows are no rows there, so the drawing holds the freedom they leave (`drag.p level(u) o`), and the instance's coordinates are columns of the curve, which moves when it does; while the drawing is not yet solved, the curve is the flow from the nearest point to the instance where its body's relations hold. Written in place, the home is the value the call gives the formal, or the interval's start, and what holds there alone is said in the body, **`initially { … }`**: relations that, with the body's others, place the instance at its home, and nowhere else — the block a face family's station says its home with (§6.9 **[0.116]**), its relations hoisted into the body, each marked; a rate in it is **E103**. **[0.131]** A point a motion carries, `X coincident(under: m, t == τ) x` (§9.3), is a relation without a rate like any, in the body or in `initially`: its rate is that row differentiated along the formal, read exactly. On the sheet an `initially` block's relations are ordinary ones, a drawn instance being its own home. A contact owns its place as on any curve, `C′` the rate itself and `C″`, `C‴` the solution's Taylor coefficients, exact, and every derivative in the geometry the flow's sensitivity, carried through the same integration. Over one formal a rate along an `Angle` formal, or of a direction (a line's or an axis's), is not yet read (**E103**); a face family's station reads an axis's (§6.9); over two, below.

**The rate of a contact [0.130].** Outside a traced body, `rate(p over t)` where `t` names no formal in scope runs over **the slot of the contact holding `p`**: a spline's or a curve's parameter `t`, a traced curve's `u`, a meshing's phase `t` (§6.14), the roll `t` of `p coincident(under: m, t == τ) q` (§9.3). It is the **partial derivative** of the point the contact holds in that slot, every other unknown of the drawing held — the contact's own other unknowns (a meshing's lag and places) following its rows, by the implicit function theorem — so the slot is always one contact's: a slot no contact holding `p` owns is **E061**, naming the forms it may take, as is a point held by two contacts owning one (say which with `g tangent(at: p) l`); a `param` or a formal given a number is never a slot, and a rate along a declared unknown is **E040**. The rate is a length a unit of the slot — a radian of an angle's — and it is a row of the drawing, solved with it: held `parallel` or `perpendicular` to a line or an axis (a curve's in its view, to a line drawn there), or measured along one, `rate(X over t) distance(d, along: l)`, `d` stated or an unknown. `g tangent(at: m) l` of a spline, a curve, a traced curve or a meshing is the same statement written as the tangent it is — the path of contact is the meshing's rate along its phase. **Every statement at a point a contact holds is the contact's frame**: a surface's normal, `S perpendicular(at: p) l` (a traced surface's, an envelope's, a meshing's common normal), is the line square to every rate of it; a plane touching it, `S tangent(at: p) P`, the plane along that normal; a line touching it, `S tangent(at: p) l`, a line square to it; its section's circle, `S curvature(at: p) k`, read off its second order by Meusnier; and a traced curve's centre of curvature, `k curvature(at: p) c` of a point (**[0.125]**), off its first rate and its second — one statement, one kernel, whatever the contact, each read exactly as its own words were (§6.14, §6.15). What a contact has no frame for — a curve's normal, an envelope's rate — is **E061**. A rate never adds an unknown: it shares its contact's (§9.2), which may be stated after it. A motion's twist is read so (§9.3): the standard library's `reciprocal` and `Screw` are rates of carried points.

```
component Drag(o: point, a: Length, u: Scalar) gives (p: point) {
  q := point
  p := point hint((0, 30))
  q level(v) o
  o distance(a * u, along: u) q                // the string's end runs along the line
  string := line(p, q)
  length(a) string
  rate(p over u) parallel string               // dragged: p moves only along the string
}
in std.front {
  o := point
  fix((0mm, 0mm)) o
  drag := Drag(o, a: 30mm, u: 0)
  drag.p level(u) o                            // the home: the string square to the line
}
tractrix := trace(drag.p over u in (0, 3))
```

**Requirements.** An implementation MUST differentiate `C` with respect to the swept formal *and* with respect to every coordinate the component reads. `∂C/∂u` is which way a contact may slide; `∂C/∂θ` is how the curve moves when the geometry it is written over moves, and an implementation that computes only the first will solve a contact once and drop it the moment that geometry is dragged. For a computed point both are mechanical from the expressions; for a locus both come from the implicit function theorem at the body's solution. A name a computed point's expressions cannot reach is an error (**E103**), not a free variable: a curve is written over geometry that exists, and a misspelling there would quietly add a degree of freedom to every point on the curve. A dimension in a traced body MAY read a number of the geometry the component is written over (`c.r`, `k.center.x`): it is a column of the curve, and is differentiated with the rest. **[0.132]** In a body traced in space (§6.5 [0.107]) it MAY also read a coordinate of a point the body declares (`p.x`, `p.y`, `p.z`): the dimension is then a number the body places, held to its expression by an equation of the body's own and solved, integrated and differentiated with the body's points — so a rate row's speed may depend on where the point is (`rate(p over s) distance(1 / n, along: nl)`, `n` read at `p`: the eikonal equation in a graded medium). One text is one number, however many relations read it. Over two formals such a number is placed at every node with the points the rates do not move, so it stands in a rate row or in a relation that places such a point; read in `initially`, or by a relation that would place only points the rates move, it is **E103**. A trace in a plane reads only the formals and the geometry (**E103** otherwise). **[0.37] Outside a trace a dimension MUST NOT read geometry** (**E103**): the expression graph has no column for it, and minting a free variable named `k.r` would make a drawn instance of a component state something other than its own trace.

**Branches.** A locus generically has several solutions, and a component states its way onto one — three instruments, in order of strength:

1. **A signed constraint,** wherever the vocabulary can say it. Above, *neither* choice is a branch at all: `angle` is directed (§9.4), so `t` sits at the bearing and not opposite it, and a `distance` from a line whose number runs with the swept formal is read signed in a traced body (on the sheet it is a magnitude, §4.1), so one equation unwinds the string one way for positive roll and the other for negative.
2. **An orientation predicate.** `ccw(a, b, x)` in the body is §9.6's statement doing §9.6's job: it contributes no residual and *selects among the discrete solution components*. Traced, its third point MUST be one the component places. A predicate is read **at the anchor** — the drawn pose, or the value the instance gave the swept formal, chosen where the predicates read unambiguously — and an implementation MUST enforce it there (reflect the placed point across the oriented line and solve again) and MUST NOT re-enforce it elsewhere: away from the anchor, continuity governs, and the component the predicate picks at the anchor is the component the whole curve is on, even where the curve has since wound to where the predicate no longer reads true. A body with predicates needs no seeds at all: an implementation MUST fall back to deterministic restarts, scaled by the geometry the component is written over and by nothing else, when the seeds (or their absence) leave the anchor solve nowhere to start. Drawn, the same predicate records the root choice the drawing is on (§9.6).
3. **A seed.** What neither an equation nor a predicate says, a seed says: the body's seeds are places over the formals, evaluation of an instance written in place starts from them, and away from the anchor continuity governs — an implementation MUST evaluate the curve as one continuation along the parameter, so the branch picked at the anchor is the branch everywhere. A curve over a drawn instance starts from the pose on the sheet and reads no seed. **[0.259]** Where no start comes to a place that meets the body's relations, turned as its predicates state, the curve traces nothing, and a tool SHOULD say so at the trace once the drawing is solved (**W121**).

**Places, not coordinates.** Inside a component that is only ever traced, a seed may be a *place*: `t := point hint(at: c, bearing: u + phase)` is the point at the edge of circle `c` at that bearing from the x axis of the plane it is drawn in, and `p := point hint(at: t)` is wherever `t` starts. Both lower to exactly what the coordinate spelling would, so `hint((xexpr, yexpr))` remains available and means the same thing. On the sheet a seed is a number a solve writes back, which a place named by reference is not, so a drawn instance of a component with a geometric seed is an error (**E103**).

**Bearings are measured in a plane.** A bare bearing was page-fixed, and a body posed against a datum with page-fixed seeds went quietly stale the moment the datum tilted (bmander/geomsolver#10); 0.6 answered with the datum's derived `f.angle`. **[0.42]** A bearing is measured from the x axis of the plane the seeded point is drawn in, so geometry drawn in a part's own plane turns with it and needs no correction; `f.angle` is retired with the rotor (§3.2), and reading it is **E103**, naming the scalars a plane has.

**Why a point of a component and not a family of its own.** 0.2 gave a curve a construct of its own — a family with formals, a parameter and a body — and 0.3 a second body form, and every mechanism was then written twice: once as the drawing and once more inside the family, with the formals passed to themselves (bmander/geomsolver#46). A component already has formals, a body, params and instances, and a curve is one question asked of it. The gear in §18 is the case that makes the difference plain: its flanks are involutes because the document says what an involute is, and nothing in the solver knows the word; the walking leg of `jansen.sv` is drawn once, and its stride is the same leg asked where its toe goes.

### 6.6 Chains **[0.4]**

A chain writes a run of declarations and the constraints *between* them in one ordered breath. Its geometry and constraints elaborate to exactly the statements a person would otherwise write out. **[0.20]** An optional `NAME :=` binds the resulting ordered traversal: an open chain, or a closed loop when the expression ends in `-> close`. Naming the traversal adds no coordinates or equations.

```
horizontal (bottom := line(b1, b2)) -> tangent
(a_br := arc(center: c_br) hint(r: r)) -> tangent
…
vertical (right := line(r1, r2)) -> tangent close
```

```
CHAIN  ::= [NAME ":="] LINK (JOINT LINK)* ["->" INFIX* "close"]
LINK   ::= PREFIX* (DECL | "(" [NAME ":="] DECL ")") | REF       // [0.219] "(" DECL ")" 
PREFIX ::= a constraint name whose spec is one entity slot     // radius, length
         | a relation word of one operand ["(" ARGS ")"]        // [0.408] §9.9: horizontal, vertical
         | "step" "(" STEPARG ("," STEPARG)* ")"                // [0.101] step(u: s, dv: b)
STEPARG ::= ("u" | "v" | "du" | "dv") ":" EXPR | "from" ":" REF
JOINT  ::= "->" INFIX* | INFIX+                                // [0.338] the marker once, before the words
         | "->" ROUND                                            // [0.179] a corner rounded
INFIX  ::= "tangent" | "equal" | a constraint name whose spec is two entity slots
         | a relation word of two operands ["(" ARGS ")"]       // [0.408] §9.9
ROUND  ::= "round" "(" ["r" ":"] EXPR ")" | "(" NAME ":=" "round" "(" ["r" ":"] EXPR ")" ")"
```

**A chain is a value you can name [0.20].**

```solvent
component Box(/* parameters */) gives (profile: path) {
  // Points and dimensions are declared in this scope as usual.
  profile := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
}
boss := Box(/* arguments */)
iboss := solid(std.solids.Prism(boss.profile, from: -8mm, to: 0mm))
```

The binding is an ordinary name in the enclosing scope. A component may expose several named
chains, reached through its instance (`boss.profile`); no name is special and no default is
inferred. The individual declarations remain in that same scope (`boss.ab`), rather than moving
under the traversal. Anonymous links are allowed: `profile := line -> line -> line -> close`.
In a swept loop, anonymous links name their sides `edge0`, `edge1`, … in traversal order,
skipping names already used by explicit links. Source offsets never become public side names.

A named chain MUST traverse lines or arcs and MUST thread every adjacent pair with `->`;
relations without a threaded joint can still form an unnamed chain of statements. Its links use
all the existing prefix, joint, endpoint-aliasing and forward-reference rules. A named expression
MUST finish before a block's closing brace; it cannot end in a joint awaiting the next copy.
Bindings within repeated components and blocks are independent, just like their geometry.

A named closed loop is usable directly wherever a sweep takes its section (§6.9), and is checked
by the ordinary face rules (§6.8). The closure marker records topology, not geometric validity:
planarity is checked during elaboration and the swept profile's geometric validity after solving,
so a poor hint is not rejected as the final shape. An open chain is not a sweep section (**E080**).
A `face` list may name either kind of traversal, expanding its links in place and in order;
`face(trail, -> close)` explicitly closes an open chain using the face's existing closing rule.
Naming a chain never closes an endpoint gap by itself.

**[0.8] Threading is a statement, not an inference.** The `->` marker on a joint says the two links beside it share a boundary point, threaded left-to-right along the traversal below; its absence says they do not. `->` alone is the plain corner — this is what `to` said through 0.7, and `to` is retired into the marker. `-> INFIX` is a corner that also states the relation, at the point just threaded. `INFIX` alone is the relation and no corner: `a_br equal a_tr equal a_tl` says three arcs are the same size and nothing whatever about where they meet, and welding them would be an invention. Because each joint states its own threading, a chain may mix declarations and names freely — `(l1 := line(a, b)) perpendicular (l2 := line(c, d))` declares two separate lines at a right angle, and `(l1 := line(a, k.start)) -> tangent k` extends a fresh contour onto geometry that is already there.

- A **prefix** desugars to that constraint applied to the declaration it stands before: `bottom := horizontal line(b1, b2)` is `bottom := line(b1, b2)` plus `horizontal bottom`. Eligibility is registry-derived — one entity slot and nothing else — so a new unary constraint joins the grammar without the grammar changing.
- **[0.8] A joint may state several relations.** `A -> equal angle(30deg) B` states both between the two links, at the corner the marker threads; each word desugars to a statement of its own, with its own identity and span. **[0.338]** The marker stands once, before the words: `A equal -> B` and `A -> equal -> B` are refused with `-> equal` to write. Words with no marker state their relations and weld nothing. The words need no punctuation because fixity sorts them: a word is read at the joint until one opens the next link — an element keyword, or a prefix word standing before one — so in `-> tangent horizontal line b` the tangency is the corner's and the levelling is the link's. Deleting one relation splices its word out and leaves the rest standing; the whole joint deleted at once falls back to what a single word's deletion would be — the corner stays, or the statement breaks. **[0.20]** A trailing placement is the drawing's (§13.1), refused in model source.
- A **joint** stands between two links and says how they meet. Each joint constrains its two neighbours without changing which links the chain traverses; the optional binding names that traversal. Joint words have no operator precedence. `a equal b equal c` is therefore two statements, not three, and n operands give n−1 — the same rank as any other spanning set over the same elements, stated as a path rather than a star. An INFIX word is the two-argument counterpart of PREFIX, derived from the same registry: it desugars to that constraint over the pair, positionally, and MUST fit both — a word whose slots the pair cannot fill is an error, not a guess.
- **[0.5]** `equal` is **polymorphic**: `equal_length` between lines, `equal_radius` between circles or arcs, and an error between one of each, since no constraint equates a length to a radius. Like `tangent` it is drafting vocabulary rather than a constraint name, so no registry lookup can resolve it — the pair it stands between does. Where a chain declares its elements the keywords settle it as the program is read; where a chain names them it cannot be settled until the names are resolved, since a name may be declared further down the body (P2) or come from a component, so the word travels to elaboration and is settled there. Both report the same error.
- **[0.408] A relation word stands in a chain where a word of the language's of as many operands does** (§9.9), whether the file defines it or a `use` imports it, with its parameters: one of one operand before a link, `hz (l := line(a, b))`, and one of two at a joint, `l -> turned(theta: 90deg) (k := line)`. It desugars as they do, to the word's use over the link or over the pair, a statement of its own said and deleted by itself; what is wrong with it is said at the word in the chain. After a joint's marker or another of its words, and before an element, a word of one operand and a word of two read alike, and which it is is its definition's to say: one defined both ways is the link's own, as every word that opens a link is. A name standing alone past a joint is the next link unless the file defines or imports it as a word and names no element so. Only `tangent` is stated at the corner the marker threads: a word whose body is a tangency states its body's.
- **Threading.** **[0.8]** A link a marker reaches is a line or an arc — an element with an entry and an exit, read left to right (`p1 → p2`; CCW, `start → end`); a kind with no boundary points — a circle — cannot be reached by a marker, though it may stand in a chain no marker touches. At each `->` the shared point may be named by one side, by both in agreement (two different names are an error), or — between two declarations — by nobody: the chain then mints it, the earlier-built side's boundary being an anonymous child with a name (its dotted path, §6.1), which fills the later side's slot. `(l1 := line) -> (l2 := line)` is therefore two lines and three points, one shared. **[0.253]** A link that only *names* an element threads by that element's declaration, wherever in the body it stands (P2): `l1 -> l2` is the corner `(l1 := line) -> (l2 := line)` is — the point one side's declaration names, or with neither, the earlier-built side's own, taking the other side's slot, so `l1.p2` and `l2.p1` are one point — with the same refusals (**E040** where the two name different points, or one has no ends), and `l1 -> tangent l2` is the at-form there (below). An arc whose ends are both named MAY be walked from its end, read off the declarations as **[0.251]** reads a declared one. The two MUST be declared where one body's names reach both; elements of two bodies are welded by `coincident`. *Through 0.252 the declared side had to name the shared point, and two names could not meet.* An end no marker reaches is an implicit child like any other unwritten slot (§6.1).
- `-> close` after the last link seals the loop: the last exit threads to the first entry, and a word beside the marker says how they meet there. A loop is a thread, so a `close` without the marker is an error.
- A statement otherwise ends at its line's end (§2); a line ending in a joint — the marker or a word — continues its chain onto the next. A name the document declares (`level := point`), standing bare at the line's end after another joint's word, is that joint's right operand and ends the line, though the same word is a relation **[0.216]**.

**Every threaded joint is the regular form.** A threaded joint knows the shared point, so `-> tangent` between a line and an arc is tangent *at* the point just threaded — and never the bare tangency over a coincidence, whose Jacobian is rank-deficient at every solution; `-> tangent` between two lines is collinearity (`parallel` over the shared point). **[0.273]** `-> tangent` *runs on*: the walk leaves the first link in the direction it enters the second. A line and an arc are tangent at a cusp too, the walk doubling back along the arc, and there the joint is broken (a cusp was accepted of a line and an arc through 0.272). The joint is therefore the turn from one link's direction at the shared point onto the other's, which is nil where the walk runs on and π at a cusp, so a cusp is no root (§9.3). A joint that MAY double back is written `k1 -> k2` with the infix `k1 tangent(at: P) k2` beside it, which holds either way. **[0.337]** Of two arcs `k1 tangent(at: start|end) k2` says it at the first one's own end: their centres and that point on one line, one arc inside the other or beside it as the drawing's seed says. An **unthreaded** `tangent` is the plain pair (`tangent_line_circle`, `tangent_circle_circle`), which is the correct and well-conditioned statement exactly when the two are separate — the `at:` argument is only ever supplied by a threaded joint. A bare `->` states nothing beyond the corner: the shared point is the whole of it.

**[0.8] A block body may end mid-joint.** Inside a `repeat`, `cycle` or `ring` body (§12), the body's final chain may end in a *threaded* joint — the marker, or the marker with words — standing at the body's `}`: the trailing joint threads the chain onto the **next copy's** first link, and is stated between copy i's last link and copy i+1's first exactly as an in-chain joint would be — the weld a shared point, every worded tangency the regular at-form. Which pairs are stated is the block's kind: `cycle` and `ring` wrap, so every copy states it and the trailing joint is the loop's closure — `cycle N { length(d) line -> angle(a) }` is the dimensioned N-gon, with no `close`, no names and no written points — while `repeat` does not wrap, so the *last* copy's trailing joint is simply not stated and `repeat N { line -> angle(a) }` is an open polyline of N sides and N−1 corners, the natural reading rather than an error. Both boundary links MUST be declarations of kinds with ends (a name-link's boundary is §6.6's ordinary rule: the point must be named where it stands), and at most one of the two boundary slots may name its point — both named are two *different* points across the copy seam, and that coincidence is stated longhand. Where the construct can mean nothing — a `component` body, a trace block, the top level — it is an error, and an unthreaded trailing word still wants its right operand. The joint is one written joint however many copies state it: each stated copy keeps the one statement identity, told apart by the instance path (§12.7). A statement inside a braced body also ends at the body's `}` as at a line break, so the whole of a block may sit on one line.

**[0.179] A corner round is a joint.** `A -> round(r: R) B`, where `A` and `B` are lines the chain joins at a corner, rounds that corner with an arc of radius `R` tangent to both, and is short for statements a person could write: an arc (named where the round is, `-> (k := round(r: R))`, and otherwise anonymous, §6.2), `radius(R) k`, `k tangent(at: A.p2) A` and `k tangent(at: B.p1) B`, and, where a side names the point the two were written meeting at, that point `coincident` both lines. That point is the **virtual corner**: it stays a point of the drawing, dimensioned as any, and neither line ends at it — each declared side's slot there is an implicit child (§6.2), the point the arc touches it at, so `A.p2` is `k.start` and `B.p1` is `k.end`. The corner may be named by either side or both in agreement; named while a side is a reference to a line declared elsewhere it is refused (that side's end is its own point, the arc's), and with no side naming it the round keeps no corner. What the longhand cannot say the round MUST: **the arc lies inside the corner**, on the side the walk `A → B` turns toward there, counter-clockwise from its start at a corner the walk turns left at and drawn from its end at one it turns right at, the names kept as written; its centre is on that side of `A`, of `B` and of its own chord — three stated orientations (§9.6), so of the four circles tangent to both lines the one inside the corner is the only root. **[0.333]** A round's corner turns the way its two sides meet there in the solved figure; a `hint` chooses the turn only where the statements leave both open. *Non-normative:* each tangency point the round mints starts `R / tan(θ/2)` from the corner along its line, the centre `R / sin(θ/2)` along the bisector, `θ` the corner's angle between the corners its lines run to. A round at a corner its lines run straight through or fold back on, as drawn, is **E040**; a joint stating a word beside it is refused where written (a side may be an arc, **[0.224]** below). A trailing round at a `cycle`'s or a `ring`'s `}` rounds the corner the next copy is entered by; a `repeat`'s first copy is entered by nothing, so there it is **E040**. A bare `A round(r) B`, with no marker, is still `std`'s round of solids (§6.9). An implementation SHOULD say a round that does not fit the drawing as solved in the round's own terms: one whose setback runs past its line's far end, with the largest radius the line takes, and two whose setbacks on one line exceed it.

**[0.224] A round's side may be an arc.** Either side of `A -> round(r: R) B`, or both, may be an arc the chain declares; the round then states `k tangent(at: A.end) A` (or `… B.start`) — between two circles or arcs `a tangent(at: p) b`, `p` a point on both, says their centres and `p` are on one line — and the virtual corner `in` the arc, a point on its circle, the arc's slot there an implicit child as a line's is. The round MUST be the circle of radius `R` tangent to both sides inside the corner: its centre on each side's offset by `R` toward the side the walk turns — a line moved square to itself, an arc's circle shrunk by `R` where the walk turns toward its centre (the round inside the circle) and grown where it turns away — and, of the two crossings of the offsets, the one the corner's own crossing becomes as `R` comes to nothing; stated as orientations (§9.6): its centre on the turn's side of its chord and of each line side, and an arc side's centre on the chord's side the round's is when the round is inside its circle and on the other when it is outside. An arc walks from its `start:` (`sense: cw` where it turns clockwise), so an arc written to be walked from its end names the corner twice, refused where written; an arc declared apart from the chain, whose ends the round cannot name, is **E040** at the round. A corner an arc turns toward holds a round only so large — `(ρ + h)/2` beside a line whose turn's side the arc's centre stands `h` off, `(ρ₁ + ρ₂ − D)/2` between two arcs both turning toward it, `(ρᵢ − ρⱼ + D)/2` where only the `i`th does — and an implementation SHOULD say a round larger than that, with that radius, as it says one that runs past a side's far end (an arc's as a line's).

Each desugared statement keeps an identity of its own and a span into the chain's text, so a caret, a diagnosis culprit and a splice land on the word that stated the thing. (§12.7 is many instances from one statement; a chain is several statements from one *line*, each still its own.) Deleting a chain-borne constraint is therefore a splice — a threaded joint steps down to the bare corner `->`, a prefix word goes where it stands, and **[0.8]** an unthreaded joint becomes a statement break, its span grown over a terminal name-link that a break would leave dangling (inside a chain that closes there is no safe break, and the deletion is refused). Deleting a link is refused: no splice takes one link out and leaves a chain behind, so that edit belongs to the source.

**[0.101] A step says where a line's end stands, one number per run.** `step(…)` is a prefix word over a line — in a chain, before its link — whose parameters, by label, are the ordinates of the line's end `p2`: `du` and `dv` from its start `p1`, along the frame's `u` and `v`; `u` and `v` from the frame's origin. Each ordinate is one or the other, never both (`u` and `du` together is **E040**), so one step may put its end at an absolute station and a relative rise, `step(u: s, dv: b)`. **The ordinate a step does not name is kept** — its end level with its start along that axis — so `step(u: s)` is a run along `u` to the station `s`, and `step(dv: h)` a rise of `h`. A step that names neither is **E040**, an unlabelled number **E004**.

```solvent
in std.front {
  profile := step(u: outer_radius) (ab := line) -> step(v: plate_depth) (bc := line) ->
             step(u: hub_radius) (cd := line) -> step(dv: hub_height) (de := line) ->
             step(u: bore_radius) (ef := line) -> step(v: 0mm) (fa := line) -> close
}
```

The **frame** is `from: P`, a plane — its origin and its axes, `P.u` and `P.v` — or, where no `from:` is written, the view the line is drawn in, which an `in` block gives; a step with neither is **E040**. A step is sugar for the relations it names, each its own row: an ordinate per ordinate named, `p1 distance(d, along: u) p2` from the start and `P.origin distance(s, along: u) p2` from the frame's origin, and a level per ordinate kept, `p1 level(v) p2`. An ordinate written as a literal zero is that level, a relation which states no number — the step's own reading of its zero, back onto the axis; **[0.188]** a zero `distance(…, along:)` written out is a dimension like any other (§6.7). Every number is a dimension of the statement: the step keeps one statement identity, is described as written (`step(u: 32mm) ab`), and each number keeps the place it is written at, where its callout reads it and an edit rewrites it. A number may read an unknown.

A closed walk of steps leaves its last edge to close it, as SVG's `z` does: a link with no step, whatever the others leave. Stating every relative step round a loop states the closure twice — two rows of no rank, which the diagnosis names. **The corners start where the walk puts them**: a corner a step places, and the source wrote no seed for, is seeded from its line's start, or from the frame's origin, by the step's numbers, in statement order and twice round, so a closed walk whose first corner its last step places starts there. Nothing is restated in a `hint`, and the seeds follow the numbers. A step measured in a frame other than its line's view, or over an unknown, leaves its corner where it was minted.

*Non-normative:* a chain *declares* its geometry: it is how a contour's elements, their meetings and the levels on its straight runs are written down in the first place. The case library's fillet rectangle is the canonical chain; its longhand form states the same sketch in thirty statements.

### 6.7 Planes and projection **[0.10]** **[0.42]**

A drawing's geometry is drawn in planes, each a plane in space, and **[0.42]** a point drawn in
none stands in space. A multiview drawing is several planes with one object's corners drawn in
each, related by projection: the draughtsman's descriptive geometry, stated as such. A plane is a
place to draw and nothing else; where its picture goes on paper is the drawing's (§6.11).

**A frame** **[0.134]** is the one datum kind, a plane and (§6.14) a motion seen as one thing. A
plane is a frame whose `in` draws flat. **`f := frame`** declares a spatial frame **bare**: it
owns nothing — no axis, no place, no unknown — until the document names what it has. Its axes
`f.u`, `f.v` and its origin `f.origin` are minted where a reference names them (or where `hint(at:
f, …)` or an ordinate `along: u | v | n` against `f` reads them), seven numbers as a plane's are,
placed by ordinary relations (`f.u parallel l`, `f.origin coincident p`, `fix(dir == …) f.u`,
`fix(origin == …) f`). A point `in` a frame with axes has **three** numbers, `x` along `f.u`, `y`
up (`out × u`) and `z` out (`u × v`), standing at `o + x·u + y·up + z·out`, seeded by
`hint((x, y, z))` or `hint(at: f, (x, y, z))` and held by `fix((x, y, z))`; a point in a frame
with none is a point in space, drawn in its parent's coordinates, the world's. **`in (f := frame)
{ … }`** declares the frame in the block's header, `f := frame` then `in f { … }`. A frame takes no
brackets and no seed (`frame(…)`, `frame hint(…)` are refused), and is no set: `p in f`,
`f distance(d) g`, `f parallel g` and `p in f` over a spatial frame are **E040**, which an
ordinate measured from its origin along its axes is not. The word is read as a declaration only
as a definition's whole value, so `frame` stays a name a document may give; 0.15's `frame
f(origin: o, …)` is refused with the spelling it has now, and a formal `f: frame` takes a plane as
well. Through 0.133 the word was refused everywhere.

**A point in space** **[0.42]** is a point no `in` reaches. It has three coordinates in the
world's axes, seeded by `hint((…, …, …))` and held by `fix((…, …, …)) p`; a
`z:` on a point drawn in a plane is **E040** at the key. A line between two points in space is a
line in space. A circle and an arc are drawn in a plane, and over a point in space each
is **E060**, naming the point; a face is **E080** (§6.8). **[0.127]** An arc over a point in
space is drawn in the plane through its centre and its ends — the short way round, less than a
half turn — its points those written, so its radius, its contacts and a chain's joints are an
arc's; three points in a line, which no one plane is through, are **E060**. A circle over a point
in space is drawn in the plane through its centre square to its **normal**, `circle(center: o,
normal: ax)`, `ax` an axis or a line — or **[0.227]** an axis of the circle's own, seeded along a
direction as a plane's `u:` is, `normal: hint(dir: (0, 0, 1))` or `hint(dir: g)` read off
geometry: free, so its constraints may turn the circle, and its seed written back where a solve
turns it; a seed along no direction is **E103**. With none it is **E060**, and a `normal:` of a
circle drawn in a plane is **E040**. **[0.126]** A spline over a point in
space is a **curve in space** (§6.5): the same curve, `Σ Rᵢ(u)·Pᵢ` over its control points where
they stand and its parameter over its own domain, whose contacts are a curve in space's and which
is a `path`; `spline(through: …)` over corners in space is the cubic through them. **[0.234]** So
is a spline over control points drawn in planes of their own — a rail run up through waterlines,
each drawn in its plane at its height — over the points' places in space. It is drawn in
no plane, so it bounds no face (**E080**). A 2D drawing is drawn in a plane — `use
std`, then `in std.front { … }` — and there is no page: `std.front` is a plane like any other,
the one at the world origin with u = x to the right and v = z up, its viewer at −y.

**A plane is a set, and `in` is membership of it** **[0.54]**. `p in P` (either way
round), said of a point standing in space, **draws the point in `P`**: it is `p := point in P`
said as a relation, and the two are one statement with the same rows — the point has `P`'s two
coordinates, and every relation over it reads as one of `P`'s points' (`p distance(25) a`, with
`a` drawn in `P`, is `P`'s own distance). `l in P` draws each end of `l` not yet in `P`
there. **[0.252]** A point standing in space that statements put on **two** planes is drawn in
neither: each statement holds it by a row in space, whichever is written first (P2), and `in P, G`
is what draws it in both. One on a curve drawn in a plane is drawn in that plane, whatever others
it is put on. *Through 0.251 the first statement drew it and the others were rows, so swapping two
lines changed which plane its relations were read in.* **[0.74]** A point its declaration draws in a plane —
its own `in`, or an `in` block around it — said on another, `p in P`, is **drawn there
too**, as `in P, G` draws it (below): `gear.M in q` draws the point another component
declares in a plane only this one knows, and what is drawn in `q` reads it there. *Through 0.405
`P coincident p`, plane first, held it by a row; it is refused naming `p in P` (**[0.413]**).* A point only its instance's `in` puts in a view stands in space to
the component declaring it, which says where it stands whatever view the instance is put in, so
what the component says of it keeps the rule for a point in space. A point whose own
statements say it stands in space stays there and the plane holds it by a row: one seeded with a
height (`hint(z: …)`), one whose three numbers a `fix` holds, the point a tangency differentiates
at (§6.21), a `ring`'s (§12.4), and any under a `claim`. Which representation stands is the
elaborator's; what the drawing means is the statement's either way.

**A point may be drawn in several planes** **[0.58]**. `O := point in P, G` draws `O` in `P` and
in `G`, so on the line where they meet: one freedom along it where both planes stand. Each
plane's geometry reads `O` as its own point — `arc(center: O)` drawn in `G` is centred there,
`line(O, T)` in `G` ends there, `O distance(5) q` with `q` in `G` is `G`'s distance — so what a
descriptive layout draws twice and ties by `project` is one point. **[0.74]** `O in G`,
said of `O` drawn in `P`, is the same statement: `O` drawn in `P` and `G` (above), however many
components apart the two are written. Said of a plane `O` is already drawn in, it asks nothing
(**E061**, as before); under a `claim`, in a `ring` (§12.4) and from a set's body (§6.21) it holds
`O` there by a row, as before. **[0.95]** From a set's body said of a point already drawn in
the plane (or twinned there), it holds by construction and states nothing: the body is a
predicate, true of that point, so `m in { p | p in ball; p in
std.front }` with `m` drawn in the front is `m` on the circle the front cuts from `ball`. `project` relates two planes by definition, so it reads each
operand in its own plane, never by its twin: `m in P` and `O project m`, the layout that
drew `m` again, say what they said. *Non-normative:* an end a line mints and does not name
(`l.p1`) is still held on a second plane by a row. A plane named twice is
**E040**; two planes that are parallel meet on no line, **E061**. **[0.81]** Parallel where
they stand: judged once the statements about planes have placed them, before the solve, and of a
plane they leave only seeded, where the solve leaves it — a station plane seeded as the front and
turned by the solve square to a guide in the front is no contradiction. **[0.413]** Two planes that
stand as one, either of them free to turn or move, hold `O` as one place in space, which is in both
however they come to stand: a plane laid on the front through a point of it. Only a point is drawn in
several planes (a line is, when its ends are; **E040** otherwise). Where a plane is itself built
along a line `O` is on — an end of it, or stated on it — the plane already holds `O`, and the
elaborator states nothing more.

**An axis** (§3.1) is a directed line in space with no start. `t := axis hint(dir: (0, 0, 1))`
seeds its direction, and relations place it: `t parallel s`, `t perpendicular s` and `t angle(θ)
s` against an axis or a line, `p in t` for a point on it, and against a plane `t in
P` (it lies in `P`), `t parallel P` (it runs along `P`) and `t perpendicular P` (it is square to
`P`), the last two either way round. **[0.43]** `t coincident s` between two axes says they are one
line, either way round: four rows, the seed choosing the sense as it does for `parallel`.
**[0.44]** `t coincident l` between a drawn line and an axis says the line lies on it, either
way round: both its ends on the axis's line, four rows, placing the axis as `p in t` does.
`fix(dir == (0, 0, 1)) t` holds its direction, and **[0.43]** `fix(origin == (0, 0, 0)) t`
where it stands — its `origin` **[0.45]** is its point nearest the world origin. An axis read only
as a direction has two freedoms, and one whose place a relation reads has two more. **[0.403]** In a
definition's body both are held in the frame its instance stands in (§13). **A drawn line
is an axis** wherever an axis is asked for, from its `p1` toward its `p2`, as its points stand.
**[0.43]** A plane over a line holds a hidden axis that is the line: parallel to it, and through
its `p1` — or, where the plane's two lines share an end, through that end, the plane's origin
standing there (three rows, not four). So `plane(u: hinge, v: …)` stands on the hinge.
There is no vector arithmetic: a direction is a thing constrained, never a value computed.

**A plane is two axes through a place.**

```
right := plane(u: std.y, v: std.z)        // looked at from +x: y to the right, z up, at the origin
t := axis hint(dir: (0.87, 0, 0.5))
t perpendicular std.y
side := plane(u: t, v: std.y)             // turns about y as the solve turns t
side.origin in std.front          // on std.y already: at the world origin
p := plane                                // [0.43] its axes p.u and p.v minted, free
```

`plane(u: r1, v: r2)` takes two axes or drawn lines and nothing else (**[0.173]** an axis taken from a drawn line runs along it from its `p1` toward its `p2`, which its row states — §9.4 — so a solve from any start keeps the plane facing the way its lines say); a plane's 0.10–0.41 labels
— `origin:`, `toward:`, `from:`, `fold:`, `offset:`, `through:`, `attitude:`, and a basis written
as triples of numbers — are refused where written. Its **basis** is read off the axes'
directions: `û = u/‖u‖`; the normal `n̂` is `u × v` normalised, out of the plane toward its
viewer; and `v̂ = n̂ × û`. So `v` need not be square to `u`: it says which plane, and which side
is up. **[0.43]** The axes pass through the plane's origin: each plane carries two rows, its origin
on each axis, so where the axes stand the plane stands, and `u coincident P.u` places a plane by
an axis. Two planes share an axis only where both pass through it. A slot left unwritten mints an
axis, `P.u` or `P.v`, free and seeded as the front's (u along x, v along z), or from a seed the slot holds (`plane(u: hint(dir: (0, 1, 0)))`, or **[0.81]** read off geometry, `plane(v: hint(dir: up))`, §6.4): a bare `P := plane`
has seven freedoms, three of place and two of direction for each axis. 0.42's planes sharing
axes while standing apart are withdrawn: a plane parallel to another takes its own axes, held or
`parallel` to the other's.

**Where a plane stands** is three unknowns, its origin's place in space, read by a seed as `P.x`,
`P.y`, `P.z`, seeded by `hint(origin: (…, …, …))` and held by `fix(origin == (0, 0, 0)) P` **[0.45]**. A plane
floats along its axes until something places it. `P.origin coincident p` puts its origin at `p`,
all three. `p in P` passes it through `p`, and `Q distance(d) P` stands it `d` off `Q`
(§6.10): each takes the one freedom across the plane and leaves it to slide within itself, which
the rest of the document settles or leaves free. **[0.43]** `P parallel Q` says two planes face alike, either way round — their normals parallel, two rows — and nothing of where either stands or how it turns within itself. **[0.43]** A plane over two axes wholly held
stands where they meet, and adds no row; held axes that do not meet or run alike, and a plane
held where its held axes are not, are **E067**.

Every plane has three members. `P.u` and `P.v` are its axes, axes through its origin. `P.origin`
is a point drawn in `P` and held at its `(0, 0)`, which a component may be handed and a relation
may place. An axis square to `P` is `t perpendicular P`, and **[0.153]** a line drawn in any view
square to it `l perpendicular P`. **[0.89]** A fourth, `P.normal`, is the
axis along `u × v` through its origin: square to both axes, on the side `u × v` is, standing where
the plane stands, and read wherever an axis is (`l parallel P.normal`, `plane(u: P.normal, …)`,
`hint(dir: P.normal)`). It is the plane's, never a freedom of its own, and is not declared: a
reference names it, so a declaration before `P`'s cannot (**E040**). In a seed `P.n` reads the
same direction.

**A point drawn in a plane has the plane's own two coordinates.** The point `(a, b)` drawn in `P`
stands at `o_P + a·û_P + b·v̂_P` in space, its *lift*, which is what a relation in space reads
(§9.2). **[0.152]** The plane it is drawn in is its member `p.plane`, read wherever a plane is
(`t perpendicular p.plane`, `l parallel p.plane.normal`): so what is handed a point drawn in a view
is handed the view (§9.9). A point standing in space is drawn in no plane, and its `plane` is
**E040** where a relation reads it. A plane whose axes' directions and place are all held is
**constant**: its basis is settled at elaboration and a lift over it reads it as constants. Any other plane is solved with
the sketch. *Non-normative:* an implementation places the planes and axes first, solving the
statements about them alone (and about points of planes already placed) round by round, so the
main solve starts where the planes stand rather than where their seeds put them; the geometry
drawn in a plane never places the plane.

**Two planes lying on one another** — turned alike up to a turn within themselves, and standing
in one place — are permitted. Where a relation reads points drawn in each, an implementation
SHOULD say so once, at the later plane's declaration, judged on the solved pose (**W113**: "`B`
lies on `A`, and a relation reads points drawn in each: one plane in space, so the relation is
read in space where one plane would read it on the plane"). A part drawn in its own plane turned
within `std.front` is the common case; a component drawing in the plane its caller hands it never
meets it. A relation that places an instance, between the instance's own `std.origin` or an axis of
its frame and what is drawn outside it, is not such a relation: a mate is read in space, and there
is no form of it in the plane.

**The standard planes** (§14.4). `use std` gives the axes `std.x`, `std.y`, `std.z` and
`std.back` (x reversed), all held; the planes `std.front` (`u: x, v: z`), `std.top` (`u: x, v:
y`, looked at from above), `std.side` (`u: y, v: z`, looked at from +x) and `std.up` (`u: z, v:
back`, the front turned a quarter), each held at the world origin; and `std.origin`, a point drawn
in `std.front` held at its `(0, 0)`. `std.Turned(o, t)` is a frame turned within the plane `o`
and `t` are drawn in: `axes := std.Turned(o, t) in std.front` makes `axes.axes`, the plane through
`o` whose u runs toward `t`, and `axes.u`, the line from `o` to `t`.

**[0.407] Parts mated only to one another.** Of things mated to one another and to nothing held, the one
put on no other stands where it is seeded, and the rest are placed from it, whatever the order of the
statements. A relation puts its first operand on the rest, `a coincident b`, `a parallel b`; one that
measures from one to another, an angle about an axis, an ordinate or `level`, puts the second on the
first. Round a ring of mates, `a` on `b`, `b` on `c` and `c` on `a`, nothing says which stands: the
drawing still solves, where the ring stands is not defined, and it is warned of (**W126**). Holding any
one of them settles it, as by seating it on `std.origin`. **[0.414]** A part its mates leave a freedom
is turned by the least turn that meets them, all of them together, whatever order they are written in.
Where two turns are as near and nothing in the document tells them apart, one is taken by a fixed rule
and it is warned of (**W126**). **[0.409]** A point placed from a part, as by
`raised` or `offset`, and held nowhere by itself, is put on that part and stands in its turn: the part,
the point, then what is put on the point. So a ring of mates that closes through such points is a ring,
and is warned of.

**[0.21] Coordinates relative to a plane.** For a point `p` and plane `f`, `p distance(d, along:
u) f` states how far `p` stands along `f.u` from `f.origin` — **[0.46]** the ordinate `f.origin
distance(d, along: f.u) p`, spelled against the plane (§9.2): drawn in `f`, that is its own
coordinate, `p.x − d = 0`; drawn in another plane or standing in space, **[0.42]** it is read in
space over its lift, `(X_p − o_f)·û_f − d = 0`. `along: v` is the same along `v̂_f`, and **[0.24]**
`along: n` the signed distance along `n̂_f`, in space, of a point not drawn in `f` (one drawn in
it is **E061**: every point of a plane is on it). Each contributes one
length-valued residual, owns no unknown, and accepts a signed length expression, including a free
dimension. **[0.188]** Zero is a number like any other, written as a literal, named, or what an
expression comes to: `p distance(0mm, along: u) f` is a dimension of zero, drawn and edited as
any other is, and `p level(u) f` the same row with no number (0.46–0.187 refused the literal,
**E040**, while a zero a name or an expression came to was accepted). Either ordinate may be stated independently; `claim` has its ordinary
assertion meaning. The operands MUST be a point followed by a plane, and `along: u`, `v` or `n` is
required for this pair. **[0.92]** Between two points of one view the same `u` and `v` are that
view's own, the run and the rise (§9.2): one direction, whichever plane is at hand. An ordinate
read in space is drawn with no callout.

Reading a plane for coordinates MUST NOT assign plane membership to either entity, transform
incoming aliases, hold geometry, or create a component placement phase. Passing `f.origin`, `f.u`
or `f.v` to another component aliases it, including through nested components; a face may
likewise name `f.origin` as a corner.

A seed may read `f.x`, `f.y`, `f.z` and the coordinates of `f.origin`, and place a point in `f`'s
coordinates with `hint(at: f, (…, …))` (§6.4). These read the starting pose, including
geometric seeds already settled. A hint over an unbound numeric formal uses that unknown's own
seed for its provisional value (`lean: hint(20deg)` reads 20°, **[0.90]**), and zero where it has
none; an affine expression retains its constant offset. This substitution
applies only to hints, never to constraints, and traced components retain parameterized hints.
Hints still select starting configurations only. Signed ordinates explicitly exclude reflections
across the axis being measured.

**A point says which plane it is on with `in`.** `a := point in top` is a trailer of the declaration, order-free against `hint` and `knots`, and it applies to **every point the declaration mints or names**: `l := line(a, b) in top` puts `a` and `b` on `top`, `c := circle in right` its centre, `arc` and `spline` likewise. A membership moves nothing; it says whose coordinates the point's numbers are, and **[0.42]** a point with none stands in space. A point put on two different planes by two declarations is **E060**; agreement is not an error. `plane`, `axis` and `curve` have no points of their own to put anywhere, and `in` on them is refused. Inside a `ring` (§12.5) a plane is invariant: a membership referencing one is true of every copy alike.

**`a project b` says two points are images of one point in space.** It is an infix operator over two points (§9.2), each `in` a plane; the two planes are **inferred** from the memberships and are never written — an implementation MUST refuse (**E061**) a point on no plane (one standing in space), two points on one plane (a view relates nothing to itself), and two planes that are parallel (they share no fold line), each at the statement. With `d = (n̂_A × n̂_B)/‖n̂_A × n̂_B‖` the fold line the planes share, `d_A = (û_A·d, v̂_A·d)` its direction in A's own coordinates and `d_B` likewise, the residual between two constant planes is

`d_A · p − d_B · q + d · (o_A − o_B) = 0`

— one equation: two images of one point agree on their coordinate along the fold line their planes share, and on nothing else, each measured from its own plane's origin. **[0.42]** Where the two origins coincide the last term is zero, and a plane moved square to the fold line — along its projectors — leaves the row as it was, carrying everything drawn in it: the free spacing between a drawing's views is a floating plane's origin. Where either plane is solved for, the row is the projector rule in space over the two lifts, `(n̂_A × n̂_B)·(X_A − X_B) = 0`, and two planes that *come out* parallel are **E065** after the solve. `project` is claimable (§9.7): `claim a project b` asks whether two views are consistent. It is not commutative.

**The block form writes the clause once.** `in top { … }` marks every declaration in its body `in top`; **[0.12]** it stands at the top level of a document and inside a *component* body — over a plane the component was handed, or **[0.159]** the plane an operand is drawn in (`in pin.plane { … }`, read once that point is drawn; a point standing in space is **E040** at the reference), which is how a part carries its geometry for each view in one place, its own `project` statements tying them — and not inside a root block, where a header buried in another statement's span would be a splice no deletion could compose; a `repeat`, `cycle` or `ring` inside it marks the declarations of every copy, so a contour drawn as a chain round a cycle is drawn in the view. The statements are ordinary statements of the enclosing body, and an implementation MUST treat them exactly as if each had written the clause itself — they splice, diagnose and delete as themselves, only the header and the closing brace are the block's, and deleting the plane removes exactly those, leaving the statements standing in space. The block stands at the top level of a document or of a component body (inside a root block, the clause says it one declaration at a time); a declaration inside that writes its own `in`, and a kind with no points of its own, are refused where they stand.

**An instance joins a view whole.** `t := Tooth(…) in top` puts every point-bearing declaration the instance's expansion makes — through nested components and blocks — on the plane: the block's rule, over the statements one statement stands for. A plane, an axis or a curve inside is left alone, having no points of its own to put there. A point aliased in through an argument joins through any body declaration that names it, and one already on another plane is E060; an expansion given two planes — a clause of its own under an enclosing `in` — is refused. An instance inside an `in { … }` block takes the block's plane the same way.

*Non-normative:* the front, top and right views of a part are then three planes — `std.front`, `std.top`, `std.side` — with the part's corners drawn `in` each and tied across them by `project`; an auxiliary view standing on an axis along an inclined face (`aux := plane(u: incline, v: std.y)`) shows that face true-size, and its corners can be placed by projection alone. Each is drawn in its own coordinates, and its drawing places it on the sheet (`sketch aux(m) from m.aux at (10mm, 110mm)`). `rust/examples/bracket.sv` and `bracket.svd` are the worked case.

**[0.406] A sign before an axis or a line is its opposite.** `-std.x` is the axis along the same line, turned round, and `-l` is `l` from its end to its start. It MAY stand wherever an axis or a line is named, and `aft := -std.x` names it. It is a reading of the one there is: it adds no unknown and no equation, and is not drawn. Two signs are none. A sign before anything else drawn is **E040**; before a number it is the number's. A plane's own direction written bare has none: `along: -u` is **E001**, and the sign goes on the number, `distance(-3mm, along: u)`.

### 6.8 Faces **[0.18]**

A **planar face** is a region of a plane: an outer loop of existing edges and straight runs between named corners, optionally containing holes. **[0.120]** A face takes no `on:`: every face is planar.

```
sec := face(mouth, side_r, lid, side_l)     // four lines, walked in order
hole_f := face(hole)                        // one circle, which is a loop by itself
bore_f := face(b_mouth, bore_r, b_head, b_axis)
```

A face is a **Declaration** (§4.2). It adds no coordinate, unknown, equation or freedom, and its existing edges keep their own names: naming them is aliasing (P1), not constraint, so deleting an edge deletes the face. A named chain (§6.6) in its list contributes its ordered edges. Its list is a `List` slot like a spline's control polygon, so there is no arity to conjure children from and a bare `f := face` is refused (**E080**, the face's own code saying what a face is, where a bare `s := spline` is §6.1's E103).

**A face has one closed outer loop.** Consecutive edges — and the last with the first — MUST share an endpoint, and sharing is asked of the **points**, which is aliasing and cannot be argued with: two neighbours that share none are **E080** naming both. The loop is walked in the order it is written. A `circle` is a whole loop by itself and MUST stand alone in one (E080); an edge that is neither a line, an arc, a circle, a spline whose knots are clamped (its ends are its first and last control points), **[0.96]** a free curve (§6.1; its ends are the two points it is written with), a stretch of a curve nor a point is E080 at the edge.

**A stretch of a curve [0.28].** A curve (§6.5) has no end points of its own for a walk to meet, so it stands in a face as the stretch between two points: `flank from p to q`, each point held on the curve by a contact (`p in flank`), whose parameter is where the stretch ends. The stretch follows the solve, as the contacts do; it is walked from `p` to `q`, against the curve's own sense where `q` comes first. A curve named without `from … to …` is E080, as is a point not held on it, a stretch from a point to itself, or one curve bounding one face twice. **[0.96]** A free curve (§6.1) is the exception: it runs between the two points it is written with, so it stands in a face whole (`face(rope, deck)`), and a stretch of one from its own end is E080 naming that form; a stretch of one between two points held on it is that curve, cut. The implementation mints the stretch as a curve of its own carrying `.closure` (it is the curve already drawn), and it names a face of whatever is swept from the loop by the curve's name.

```
tooth := face(t.r.e from t.r.lo to t.r.hi, t.crown, t.l.e from t.l.hi to t.l.lo, -> close)
cap := face(k from a to b, -> close)                  // a stretch and its chord
```

**A face closes itself [0.19].** The list is a *walk*, and an item may be a **point** as well as an edge: a point is a corner the walk goes straight to and straight on from. Where two neighbours do not already share an endpoint the implementation MUST mint the straight run between them, from where the walk leaves one to where it enters the next; a run between two items standing at the same point is nothing and is not minted. The gap between the **last** item and the first is minted only where the list ends in the marker **`-> close`** — the chain's own word (§6.6), in the other place the language draws a loop — which MUST be the last thing in the brackets and is refused on any other kind. `-> close` on an already-closed loop, including a lone circle, mints nothing.

```
pist_f := face(crown, pL0, pL1, pL2, pL3, pL4, s0.p, -> close)
quad := face(x0.p, x1.p, x2.p, x3.p, -> close)      // four corners, no line drawn at all
```

A minted run is an ordinary line of the drawing carrying the class **`.closure`**, whose shipped rule is `display: none` (§13.2): it bears no design, nothing drew it, and it exists so that a region has a boundary. It names a face of whatever is swept from the loop, as `close0`, `close1`, … in traversal order, skipping names already used by existing edges in the loop.

Three restrictions keep the shorthand from swallowing a mistake. An interior gap between two **edges** is still E080: a point in a list can mean nothing else, while two edges that do not meet are edges listed out of order. And **an edge MUST meet at least one of its neighbours**, since that is what says which way it is walked — `bad := face(a, bc, d, -> close)` has two readings and states neither, and is E080 naming the edge — **[0.219]** unless both its neighbours are the one point, where the two readings are one loop walked either way: `sector := face(rim, o, -> close)`, an arc and its centre, is the pie slice, a run minted from each of the arc's ends to the corner. A straight loop with fewer than three corners is E080 for the same reason a prism swept nowhere is. A single item is a loop only as a circle, or as an edge with two ends closed by `-> close`, which mints its chord **[0.28]**.

**A face of a block's copies [0.113].** An item of a face's walk that names a declaration of a `repeat`, a `cycle` or a `ring` beside it, read bare (`face(side)`, `side` declared in the block), stands for its copies in order, `side[0]`, `side[1]`, …, as many as the block made: a loop drawn by a block is a face without its count written twice, and a block whose count is a walk's (§12.8) makes a face of that many edges. Each such edge names the face swept from it by its copy, `side[2]`. A name the face's scope finds as it stands is itself. **[0.238]** So it is wherever a list of names stands: a spline's control points and a sheet's curves (`spline(p)`, `spline(waterline)`), and a member of a block's instances, `spline(a.s)` for `a[0].s`, `a[1].s`, ….

**A face carried whole [0.118].** `sec := prof mapped(from -> a, to -> b) in n` is the face `prof` carried into the plane `n` by a map, its pairs written as a point's are (§9.2): its loop walked as a block walks it (§12.8), each corner carried as a point is and each edge rebuilt between the images, in `n`. The image keeps the source's names under its own: a face of corners is `face(sec.k0, sec.k1, …, -> close)`, so the faces swept from it are named `close0`, … as the source's are; a face of edges names each image edge as its source (`sec.ab`, swept as `ab`). A line is carried to a line. Under the similarity of two pairs an arc is carried to an arc about its centre's image and a circle to a circle, its radius scaled by `|b − a| / |to − from|`; under the affine map of three pairs a circle would be an ellipse, and an arc or a circle there is **E080** naming it. **[0.385]** A spline is carried to a spline under either, over its control points' images with its own knots and weights, so a place `t` of the image is the image of that place; a curve is **E080**. An edge's image runs from the image of its start — a line's `p1`, an arc's `start` — the walk's own reading. **The mirror**, `mirror: true`, reverses the turn, so the image is walked the other way round and an arc runs from its end's image: it winds as its source does, and a handed pair is one profile and its image. Three pairs whose targets stand in the opposite turn reflect too, and their image winds as the targets do. A face of holes is not carried yet (**E080**).

**A face may have holes.** After its outer boundary, `holes:` introduces one or more circles, named closed loops or faces, separated by commas. Each entry is a complete inner boundary; an open chain is refused (E080). A face is a loop, so it is a hole as it stands — its outer loop, which is how a hole of loose edges is written (`h := face(e, f, g, k)`, then `face(a, b, c, d, holes: h)`); a face with holes of its own is refused, and so are two faces each the other's hole. The hole's face may be written below the face it is cut from **[0.278]**. All boundaries MUST lie in the same plane. After solving, every hole MUST be simple, nonzero and strictly inside the outer boundary, and holes MUST be mutually disjoint: touching, crossing, overlapping and nested holes are refused. Loop direction does not determine whether it is a hole; `holes:` does. The final `-> close`, when present, closes only the outer boundary.

```solvent
annulus := face(barrel, holes: core)
perforated := face(outline, holes: bolt0, bolt1)
groove := solid(std.solids.Prism(annulus, from: z, to: z + width))
groove cut body
duct := solid(std.solids.Prism(face(outline, holes: inner.profile), from: -length, to: 0mm))
```

A section's holes travel through every solid made of it — **[0.199]** a prism, a drafted or a through prism, a full or partial revolution (§6.9), or a face family. The declaration creates the swept region; applying it to another body remains a separate `cut` or `union` statement. A circular boundary names its wall by the circle’s path relative to the component containing the face (for example `duct.left.bore`). A hole supplied by a named loop qualifies its side names by that loop's path (for example `duct.inner.profile.wall`), relative to the component containing the face. References to repeated holes keep their indexed source paths (for example `duct.bore[0]`), without internal expansion IDs. Boundary names MUST be distinct; sweep cap names remain reserved. The source edges retain their identities, so holes do not require names derived from Boolean-generated topology.

**A face lies in one plane, and does not say so.** Its plane is read off the **memberships** (§6.7) of every point of every edge; those MUST agree, and a dissenting edge is **E080** naming it and both planes. Nothing is written on the face itself. A face bears no points of its own, so an `in` clause on one is refused where it stands — but a face **inside** an `in … { }` block is left *unstamped* rather than refused, exactly as a plane and a curve are: a block stamps the geometry the face is written over, the face is on the plane its edges are on, and refusing it would put a design and the region taken from it in two different blocks.

### 6.9 Solids **[0.18]**

A **solid** is **[0.199]** the points of a set, or a term over other solids.

```
use std.solids
block := solid(std.solids.Prism(sec, from: face, to: back))   // between two ordinates
boss := solid(std.solids.Prism(boss_f, from: -10mm, to: 0mm)) // behind the face the view shows
bore := solid(std.solids.Revolution(bore_f, about: ax))       // a whole turn, a line in its plane
cup := solid(std.solids.Revolution(cup_f, about: std.z))      // or an axis lying in it [0.67]
lug := solid(std.solids.Revolution(lug_f, about: ax, from: -90deg, to: 0deg))
body := solid(block)                              // a body, whose stock is `block`
bore cut body                              //   ... less the bore
boss union body                                //   ... plus the boss
blank := solid(R)                                 // a region: the points inside the set R
```

**A solid is the points of a set** **[0.199]**. `solid(S)` is the one constructor: the points
inside the set `S` (§6.21), and `solid()` the empty body (below). `S` is a set named, or written in
the brackets — a set literal (`solid({ p | p in sec; … })`) or a call of a family whose body is
a set (`solid(std.solids.Prism(sec, from: -30mm, to: 0mm))`); a `face(…)` (§6.8) MAY stand in
place as an argument of such a call (`solid(std.solids.Through(face(hole)))`, or **[0.412]** the closed curve alone, `Through(hole)`, below), owned by the solid
as a face written in place always was. The prism, the drafted prism, the revolution and the
through prism are words of the standard library's module `std.solids` (§14.4,
`rust/lib/std/solids.sv`), written over the language's own words and named under `use std.solids`:

| word | its set |
|---|---|
| `Prism(section: face, from: Length, to: Length)` | `{ p \| p in section; p distance(>= from, along: n) section; p distance(<= to, along: n) section }` |
| **[0.246]** `Between(section: face, along: axis, from: Length, to: Length)` | `some h: p in section at(along: n) h`, `std.origin distance(>= from, along: along) p` and `std.origin distance(<= to, along: along) p`: `Prism`'s solid where `along` is held and square to the section's plane, whichever way its normal runs |
| `Drafted(section: face, from: Length, to: Length, draft: Angle)` | the two ordinates, and `distance(p, beyond) - distance(p, within) >= tan(draft) * distance(p, section)` over `beyond := { q \| q not in section }`, `within := { q \| q in section }` |
| `Revolution(section: face, about: line, from: Angle = 0deg, to: Angle = 360deg)` | `some t in (from, to): p in section at(under: about) t` — a line named `under:` is the turn about it, a radian a radian of the roll |
| `Through(section: face)` | `{ p \| p in section }` |
| **[0.201]** `Countersink(rim: face, angle: Angle)` | `p distance(<= 0mm, along: n) rim`, and `distance(p, beyond) - distance(p, within) >= tan(angle / 2) * distance(p, rim)` over `beyond := { q \| q not in rim }`, `within := { q \| q in rim }` |
| **[0.263]** `Tube(about: line, at: point, r: Length, bore: Length = 0mm, from: Length, to: Length)` | `p distance(<= r) about`, `p distance(>= bore) about`, `at distance(>= from, along: about) p`, `at distance(<= to, along: about) p` |

A face read so is §6.21's set of the face; `over t in (a, b)` is §6.21's existential over a
running parameter. **An implementation recognises a set by its terms, never by a word's name**:
the same set written by hand MUST build as the word's does — the same solid, exactly, its faces
named alike, its volume and its exported bytes the same. *Non-normative:* `solid/defined.rs`
recognises a section between two stated ordinates along its own plane's normal as a prism; with
the lean term, a drafted prism, its angle read to a billionth of a degree; a face's patch swept by
a turn about a line in its plane (a joint that turns and does not advance) over an interval one end
of which is nothing, as a revolution — an end below nothing turning it the other way, a whole turn
exactly one; and a section with no ordinate cut from a body as a through prism of that body.
**[0.201]** A lean about a face that is one whole circle, beside half-spaces square to its axis,
is a region whose terms share that axis — the cone of a countersink — and is built exactly as one
turned about it. A
number a term reads from an unknown of the drawing is no stated ordinate. A set none of these is
remains a region, read point by point (below): shown, meshed and measured, its exact export refused
by the region's own words. **The faces of a solid are named by what bounds them**, one rule for
`std`'s words and a set written by hand: a section's sides by the edges they are swept from; of two
ordinates along its normal the greater bounds `.near` and the lesser `.far` (**[0.201]** one
alone `.near` where it bounds from above, `.far` from below, a lean's side by the edge it leans
from); a turn short of a whole one is capped `.start` where its interval begins and `.end` where it
ends. A line named
`under:` is the turn about it (§6.14 **[0.200]**), so a revolution adds no unknown.

**A given body is a solid** **[0.230]**. The body a file gives, named by its given module's path
(§14.4), is a set as any solid is: `solid(bracket)` is the body whose stock it is, `solid({ p | p in
bracket; … })` the points of it a set's other terms keep, `bracket at(under: std.z) 90deg` it read
at an instant (§6.14), and it is the tool of a body word as any solid is (`bracket cut pin`). A body
whose stock it is, nothing taken from it or added, is one set with it: a containment claim between
the two holds exactly, either way. It is never a body word's body (**E080**, below), and never
itself an object: what the document makes of it is. Its faces are the file's, each on its own
surface, its edges and vertices where the file has them; a document that only names it (`part :=
solid(bracket)`) MUST build to that boundary unchanged, so its exact export is the same solid.

**One membership of a whole solid is its body** **[0.230]**. `solid({ p | p in S })`, `S` a
solid named whole and nothing else in the set, is `solid(S)`: the same solid, its faces named
alike, its exports the same to the byte — for a given body as for any. Where `S` is itself made
of the set's solid (a cavity `{ c | c in B }` cut from `B`, as `std.rounds`' `shell` makes), the
body of `S` would be made of itself, and the set is read as a region.

**A region is a solid** **[0.62]**. `solid(R)`, its one operand a set, is the solid of the points
inside `R` (§6.21): `R`'s body applied to a point, each number it bounds there a bound of the
solid — a distance from a point a ball, from a line or an axis a cylinder, an angle from a line seen from its
start a cone, an ordinate along a plane's normal a half-space. So `solid(std.sets.Ball(c, r: 5))`
is the ball, and `solid({ p | p in tip; p in heel; p not in toe; p not in back })` the
hypoid's blank. Where its bounds share one axis — balls centred on it, cylinders and cones about
it, planes square to it — and enclose material all round, it is one revolution of a region in the
half-plane through that axis, built exactly (planes, cylinders, cones, spheres, tori); **[0.69]**
where they share none it is read point by point (below). That is judged where the solid is
evaluated, on the solved drawing, as a face's loop is: a cylinder alone, or bounds with no point in
common, are refused there. A set whose body states
anything but bounds (a disc's plane) is **E040**. A region solid is a solid like any: `cut`,
`common`, `union`, swept and placed. **[0.63]** A bound's number may read one unknown of the drawing
(`std.sets.Ball(c, r: hint(50mm))` with `q in boundary(…)` of it): the solid reads it as solved, and refuses one
nothing determines. A cone's half is the unsigned angle its row reads, so one solved past a half
turn is the cone it reads as. **[0.64]** A bound offset (`p distance(<= d) S`, §6.21) is the set's surface
grown by `d`, or shrunk where `d` is taken off: a ball's or a cylinder's radius moved, a plane moved
along its normal, and a cone's offset exactly — the cone whose surface stands `d` from it, its apex
further back where it grows, rounded there by the ball of radius `d` about the apex (the points
nearest it), further along where it shrinks.

**A region in general position** **[0.69]**. A region whose bounds share no axis — a ball off a
cylinder's line, two cylinders crossing, a bound on measurements, a face's side (§6.21) — is
read **point by point**: each bound the signed distance from its surface, the region where the
largest is no more than nothing (an intersection). It is a solid like any, judged where it is
evaluated, and its material is bounded by the planes its bounds lie within (a ball's box, a
cylinder's four planes about its line, a cone's four through its apex, a half-space); one bounded
in no direction is refused there, unless it reads a body's faces, which bound nothing a `cut`
needs. *Non-normative:* such a region's surface is the reading's, meshed where it is asked for; an
exact boundary of one is not built yet, and an exact export refuses it in those words.

**Rounds and chamfers** **[0.69]** are words of the standard library over §6.21's sets, not
features of the kernel. `A round(r: 2mm) B` rounds every edge where a face of `A` (a face path,
§6.21) meets a face of `B` by a ball of radius `r`: where the edge is convex the material the
ball rolled along it cannot reach is cut away, where it is concave what the ball cannot reach
outside both faces is filled, read off the solved geometry, never said; **[0.229]** and only what a
ball rolled along that edge leaves — `std.rounds`' `Run` and `Fill` state `distance(p, rolled) <=
distance(p, centres) + r`, `rolled` the centres of the balls touching both faces, so a corner the
faces' smooth surfaces bound far from the edge, which no ball reaches either, is no part of its
round; where three such edges meet at a corner, the ball touching all three. `round(r: 2mm) X` is `X round(r: …) X`, every
edge among `X`'s faces. `A chamfer(d: 1mm) B` cuts every such edge by the flat `d` along each
face, measured from the other face's surface, and `chamfer(d: 1mm) X` every edge among `X`'s.
Faces that do not meet make nothing, so `block.near round(r: 2mm) block` rounds the near rim
alone, its runs mitred where they cross at the corners; **[0.187]** the words pair only faces
that meet (`b meets a`, §12.9), and three at a corner only where each meets the other two. **[0.204]** Which of the edges a word takes is said by the faces it is given, and a set of faces (§6.21) picks them as finely as the edges differ: `sides round(r: 3mm) wall`, `sides := { f | f in A.faces; f parallel std.z }` and `wall` the same of `B`, rounds only the edges along `std.z` — two faces each along a direction meet in lines along it — and no option of the word says it. Each is a relation word whose body makes
solids from sets over the faces (`std.rounds.Run`, `std.rounds.Fill`, `std.rounds.Corner`,
`std.rounds.CornerFill`, `std.rounds.Flat`, `std.rounds.FlatFill`) and joins them to the body the
faces are of (§9.9), so a document may define its own the same way. **[0.148]** Each of those sets
is `symmetric` in its faces (§6.21), so the word, which reaches an edge as a face of `A` meeting one
of `B` and again the other way round, states it once, and a corner once for its six orders. **The
stratum**: a term of a body that reads that body's faces reads the body as its other terms make it —
a round reads the faces as the cut it rounds left them, never its own or another round's — and acts
on the body after them, what it adds and then what it takes; a body whose stock reads its own faces
is refused where it is evaluated. **[0.198]** A solid standing on one that reads a body's faces
reads them too (a shell's cavity, below), so as that body's term it acts in the stratum. **[0.149]** **The stratum in layers**: a round's statement may be
named (`bevel := plate.rim chamfer(d: 4mm) plate.far`, §9.9), its faces then past the body under the
name (`plate.bevel.taken.flat`; the name alone, `plate.bevel`, every face it made). A round that
names another's faces by that name (`plate.bevel round(r: 1mm) plate`) reads the body as that one
leaves it and acts after it: each round stands one layer above the deepest it names, reads the body
as its other terms and every layer beneath it make it, and acts on it after them — rounds of one
layer, as ever, blind to each other. Nothing is ordered by where a statement stands, only by what it
names; rounds that name each other are **E041**. A face a round of the body made is among the faces
`repeat a in X` runs over only where `X` names that round by its name, so `round(r) block` never
rounds its own faces or another round's. **[0.210]** A face a round made is the face its body
has: a round's `round` and a chamfer's `flat` (`plate.rim.taken.round`), named so to a block as
to a report, whatever set the word's body says it by — so a round over a round's face
(`box.near round(r: 1mm) box.vert`, the arc where the top meets the round of an upright edge) is
made as one over a chamfer's is. **[0.226]** A round's piece cut off by a face it ends on, the
material going on beyond, leaves its cap there on that face's surface, a face of the body (a
fill's end on a step's side, `part.filled.far`; an upright's round's foot on a plate), so a round
over the rounded body rounds the edge the cap makes with the round as it rounds the face's own; at a
vertex where edges of both turns meet, the edge alone in its turn rounded first and every edge
then on a solid of what it leaves is the smooth surface every edge rounded means. **[0.229]** Such a
cap lies on the face's own surface with no edge between them, and has grown the face: a reference
to the face reads it with the caps going on from it across a seam on that surface, so
`whole.part.stock.far round(r: 1mm) whole` rounds the rim round each fill's arc too (through 0.228
that arc stayed sharp unless the caps were named); a cap named is itself alone, a face of another
operand on the same surface keeps its own name, and a face and a cap lying on it are never two
faces that meet. And which faces meet (`meets`) and how a face lies (`parallel`,
`perpendicular`) is read in the layer the round that asks stands in, the body that round reads.
**A round over a rounded body** is a round of a solid of it: `part := solid(box)` is `box` as its
rounds leave it, the faces they made among `part.box`'s, and `part.box.near round(r: 1mm)
part.box` rounds the top's whole rim, round the arcs of the rounds that came to it, one tangent
run. **[0.406]** **What fills a concave edge
stands on both faces, all along its run.** **[0.407]** Where a face ends at an edge, with nothing beyond
it, before the ball would touch it, the ball is held by that edge: a round's fill goes from the edge to
the ball's touch on the other face, and nothing of it is past the edge. **[0.409]** Where the faces
on both sides are so low, the ball is held by the two edges at once. Where no edge holds the ball to the
end of the run, where a ball so held would stand in another wall, and for every chamfer that would reach
past such an edge, it is refused (**E080**), naming the face, the edge it ends at and how low that is, or
the wall. **[0.414]** Where the edge a round was asked for on runs out while an edge still holds its ball,
and the ball comes to rest on the face beyond that edge, the round goes on over that face, by the same
ball, until nothing of it stands in front of the face asked for or another face the edge ends on cuts it
off. A chamfer refused over a face too low for it is told the longest leg that fits, or that none does. **[0.149]** **Against the smooth surface**: the ball and
the flat stand against each face's `F.smooth` (§6.21), so where a face goes on tangent into another
— the far face of a plate into its rim's round — a chamfer's leg, or a ball rolled along an edge on
it, follows it across the seam, and what a concave chamfer adds rests on the round rather than on
the plane run on into the air past it; the edge itself is the faces' own. In a region's
own body a round or a chamfer between two of its bounds is one more bound on its point: `p inside
std.rounds.Rounded(wall, top, r: 2mm)`, `p in std.rounds.Chamfered(wall, bottom, la: 1mm, lb:
1mm)` (`la` along the first, `lb` along the second). Where the two are bounds the region states, at
its level and about its axis, the round or the flat is built exactly in the region's revolution (a
torus; a cone between two straight sections, and **[0.73]** between a straight section and a
circle, a sphere's, the conic the sum of distances makes there, turned); elsewhere — a flat between
two circles — it is read point by point. **[0.73]** A chamfer's flat is what its sum of distances
bounds and nothing else: it bows with a curved surface, and no construction substitutes the
straight line between its legs' ends. *Non-normative:* both readings are one
meaning: a round lowered into the revolution is the region the point-by-point reading reads. So
is a round over a body's faces an implementation recognises by its set and builds exactly (a
prism, a ring, a ball's corner), held to that reading.

**A body grown** **[0.194]** is a component of the standard library over §6.21's sets, not a
feature of the kernel: `std.rounds.Grown(B, d: 0.3mm)` makes `.body`, the points within `d` of the
solid `B` — `{ p | distance(p, within) <= d }` over `within := { c | c in B }` — its edges and
corners rounded by `d`; for `d` below nothing, `B` shrunk, the points of `B` at least `-d` from
everything outside it; at nothing, `B`. `B` is left as it is. Within the faces of a body in several
pieces is within the faces of any one of them (§6.21), so a body in pieces grows piece by piece.
*Non-normative:* an implementation builds the body grown exactly where every edge of `B` is convex
and its faces are planes and cylinders meeting at a prism's corners — each face's prism, each
edge's wedge and each corner's sector of the ball glued to `B` — held to the point-by-point
reading; elsewhere it is read point by point, and an exact export refuses it in those words.

**A body shelled** **[0.198]** is a word of the standard library over §6.21's sets, not a feature
of the kernel: `A shell(t: 2mm) B` keeps of the body `B`'s faces are of only what lies within `t` of
one of its faces not among `A`'s, the body hollowed to walls `t` thick and open through `A`'s faces;
`shell(t: 2mm) X` keeps what lies within `t` of everything outside `X`, every face closed. `A` is
one face path. Its body is the cavity `{ c | c in B }` with each kept face's wall `{ p | p
distance(<= t) w }` cut from it, cut from the body — so each wall is its face moved in by `t`, the
inner faces meeting sharp within a convex edge of `B` and rounded by `t` within a concave one, and
the walls run on to an open face's rim, and round it by `t` where the hollow reaches past a wall's
edge (a boss standing on an open top keeps a quarter round about its foot). It acts on the body after its other terms, as a round does
(the stratum, above). *Non-normative:* within a prism the distance from its boundary is the lesser
of its section's distance from the section's edges and the distance along its axis from its caps, so
where `B` is a prism less what is cut from it the cavity is a prism — its section with each kept edge
moved in by `t` (a line along its normal, an arc about its centre), an arc of radius `t` about each
reflex corner, between its kept caps moved in by `t` — less each cut grown by `t`, and an implementation builds it exactly, held to the point-by-point
reading. The walls are what lies within `t` of what is outside `B`, so any other body is built as a
body grown about its faces turned inside out, where that construction builds (planes meeting at
corners of three faces: a boss put on a body, a pocket cut from it); elsewhere, and where a wall
stands on a face left open, it is read point by point, and an exact export refuses it in those
words.

**Rounds taken off** **[0.394]** is a word of the standard library over §6.21's sets, not a feature
of the kernel: `walls sharp rounds` gives the body the faces are of without the rounds `rounds`. For
each round `g` and each two of `walls`, `a` and `b`, that meet it, the body is united with the points
of `a.side` and `b.side` past `g`, and less the points of neither that are in `g.side` — kept between
the ends of `g`'s edges with `a` and `b`, on the walls' side of every further one of `walls` meeting
`g`, and where `distance(p, g) <= distance(p, reach)`, `reach` the points of `boundary(g.side)`
between the same ends. The last keeps the corner apart from the rest of the body, which is on the
same sides. So a round in a convex edge has its corner given back, and one in a foot what it filled
taken away. It acts on the body after its other terms, as a round does (the stratum, above). Where a
wall's surface ends at the round it goes on along its tangent, and an implementation says so. A round
that goes on tangent into a face that is in neither set, walls that do not meet past a round, and
another term of the body reading the same faces are refused by name, never approximated.
*Non-normative:* the rounds taken off a body are built together, by running the faces round them on
until they meet, held to the point-by-point reading beside every face made; so each wall is one face
and keeps its name.

**The brackets are what the thing is made of** (§4.3, §6.2): a set, or the solids of a body. **[0.199]** `solid(…)` takes no labels. Through 0.198 a face was swept by labels of the constructor — `from:`, `to:`, `depth:`, **[0.80]** `draft:`, `through:`, `about:`, `sweep:` and `sense:` (**[0.100]** `along:` retired before them, below) — and each is now **E001** at the label, its message naming the replacement written from the document's own arguments: `solid(sec, depth: 30mm)` is "a solid is the points of a set, and `solid(…)` takes no labels (#737): write `solid(std.solids.Prism(sec, from: -30mm, to: 0))`, with `use std.solids`"; `from:`/`to:` are `Prism`'s (with `draft:`, `Drafted`'s); `about:`, `sweep:` and `sense:` are `Revolution`'s, `sense: cw` its interval below nothing (`from: -90deg, to: 0deg`); `through: B` is `Through(F)`, cut from `B`.

**A face may be written where it is used.** A face formal of a family called in place MAY take an anonymous `face(…)` in place of a face reference. Its boundary follows every rule of §6.8, including points and `-> close`, and resolves names in the solid's enclosing scope. It introduces no public name and owns no unknown; the solid owns the section and any closing lines it generates. A body takes solids. A section used by several solids can retain a named `face` declaration.

```
block := solid(std.solids.Prism(face(mouth, side_r, lid, side_l), from: face, to: back))
```

**A number a word of `std.solids` is given is an expression**, settled by the flattener over the numbers in scope — a value, an input, a formal (§5) — as any dimension's is, and checked against its formal's dimension (`Length` for a prism's ordinates, `Angle` for a turn; **E103** otherwise). A solid allocates no parameter of its own, and a stated number is document data no solve moves.

- **A prism**, `std.solids.Prism(F, from: a, to: b)`, runs from one signed ordinate to another **along the face's own plane normal**. Those signs are arithmetic and not a convention (§9.2 **[0.17]**) — they are ordinates on an axis, and a document writes both. `from: -d, to: 0mm` is the material *behind* the face the view shows (through 0.198 the draughtsman's `depth: d`, a magnitude). A prism whose `from:` stands above its `to:` bounds no point — its set is empty — and is refused where it is written (**E080**); one whose ordinates are equal is swept nowhere (**E080**).
- **[0.80] A drafted prism**, **[0.199]** `std.solids.Drafted(F, from: a, to: b, draft: θ)`, `θ` an `Angle`, is a prism's set with one term more, the lean (above; through 0.198 `draft:` beside a prism's labels). Its sides lean by `θ` from the face's own plane, the **parting plane** (ordinate 0, wherever the prism's ordinates are): the section at ordinate `h` is the face's loops each moved `|h| tan θ` into the face's material, every side along its own normal — a line square to itself, a circle's radius less (a hole's more) — and each corner where the moved sides either side of it meet. So the section shrinks away from the parting plane on both sides of it, as a part comes out of a die split there; a negative `θ` leans the sides the other way. A straight side is a plane and a circle's side a cone. **[0.228]** Each corner moves where the moved sides meet — at a reflex corner as at a convex one, the sides' lines and circles met beyond their ends, never rounded — so where an arc meets a side at an angle the edge between their faces is the conic the side's plane and the arc's cone (or the two cones) meet in; a corner whose moved sides part within the prism's ordinates refuses the solid where it is evaluated, saying how far from the face's plane they part. A side the move takes to nothing, or turns round, within the prism's ordinates refuses the solid where it is evaluated (**[0.201]** saying how far from the face's plane it comes to nothing: the ordinates bound the prism and never move its parting plane, so a face is drafted from elsewhere by being drawn there); `|θ|` of a right angle or more is **E080**. Faces keep the prism's names (`.near`, `.far`, a side per edge, §3.2): a side crossing the parting plane is two pieces under its one name, which a round over that side's faces (§6.21) takes as one face, so the crease between them stays sharp. A drafted side leans off its face's plane, so it is not yet a set to draw on (**E040**; its caps are).
- **A through prism** is written **[0.199]** `tool := solid(std.solids.Through(section))` (through 0.198 `solid(section, through: target)`): the points whose foot on the section's plane lies within it, unbounded along its normal. Unbounded, it is no solid alone, and it names no body: its **targets** are the bodies it is cut from (`tool cut body`) or kept in `common` with, it or a copy of it placed at a roll (a pattern's), and it spans each of them in both directions along the section's own plane normal — `pin cut a` and `pin cut b` take the pin's whole extent from both; one that no body bounds is refused at its declaration (**E080**). The extent is evaluated after the sketch is solved: for each target, recursively collect its stock and additions, ignoring all cuts, project a conservative bound of that material along the normal of the section where that use's placements put it, and pad both ends outside the material at the kernel's tolerance; the tool spans all of them. The target may be a swept solid or a body. Changes to its material geometry or placement change the extent; subtractive tools do not enlarge it. The set itself subtracts nothing: the `cut` does.
- **[0.401] A set with no end kept with a body** is ended by that body: `solid({ q | q in ring; q not in std.sets.Cylinder(std.z, r: 20mm) })` is the ring outside the cylinder, and with `q in` the ring within it. It holds of half-spaces, balls, cylinders and cones, one or several, within them or outside. Such a set kept with no body has no end and is refused (E080), and so is a set of another shape that its own terms do not close. **[0.412]** Cut from a body such a set is ended by the body alike, so `rod cut plate`, `rod` the points within 2 mm of an axis, bores the plate through as `solid({ p | p in plate; p not in rod })` does.
  **[0.406]** So does it of a cone grown or shrunk by a distance (§6.21). The members of a set may be written in any order: a prism through everything, or any set with no end of its own, is ended by whichever other member has one, and where none has it is refused at its declaration (**E080**). **[0.407]** So is a member of an `or` with no end of its own, in any order: `{ q | q in slot or q in block; q in plate }` keeps both within `plate`. An `or` that is kept within nothing with an end is **E080** at the declaration of the member that has none. **[0.409]** A member is ended by whatever its set is kept within that has an end: another solid, or sets of points that close about it, two half-spaces or a ball. A solid whose material has no end is itself a tool with none, ended by what it is cut from or kept with. What nothing ends is refused once. **[0.414]** What a tool with no end cuts ends the cut, and not the tool: a copy or a body made of such a tool is **E080** unless it is itself cut from, or kept within, something that has an end, and the tool is no solid to measure, claim of, draw or export. Two that cross, kept in common, end each other, and a prism and its own copy turned do; two that run one way do not.
- **[0.406] A tool with no end of its own is each body's own affair.** One that cuts several bodies builds each body that has an exact build, though another it cuts has none, and the one without is refused in its own name. It MAY cut a body and another made of a placed copy or a mirror image of that body, which is not a body made of itself (**E041**).
- **[0.88] A rolled sweep** is written **[0.199]** `removal := solid({ p | some t: p in tool at(under: m) t })` — §6.21's existential with no interval, what the tool occupies under the motion `m` (§6.14) at *any* roll — and its **targets** are the bodies it is cut from, `removal cut body` (through 0.198, **[0.140]**, `sweep(tool, through: body, under: m)`), none of which it names: the tool swept over the whole roll about 0 during which it meets the material of them all, as they stand, so one sweep cut from two bodies rolls through each. One cut from nothing is **E080** at its declaration. As for a through prism, the material is the target's stock and additions, ignoring all cuts, so `removal` may cut `body` (placed copies included) without a cycle; using it as the body's stock or a `union` with it is **E041**. The roll is evaluated after the sketch is solved, marching out from 0 each way until the tool, over a whole step of the roll, is proved clear of the material: conservative, so it may run a little past where the tool first clears and never stops short, and at each end the tool is clear of the body. One where the tool does not meet the body at 0, or is not clear of it within two turns either way (a screw or a slide, which carries the tool past any bounded body, goes as far as that), or whose tool or body cannot be read as a static field with a bounded support, is refused where the solid is evaluated, naming why. A generating sweep's roll limit is then no design number: within the window that clears the blank at both ends, the cut does not depend on it. A roll stated outright (a sweep over a whole period, or a negative control) is the existential over an interval, `over t in (0deg, 360deg)`; a tool always in mesh with its target is **E080** asking for one. A placed copy (`removal at(under: index) θ`) moves the sweep whose roll was found against its targets as they stand. **[0.378]** Over an interval stated, the tool may itself be such a sweep, or a body with one among its terms: `solid({ p | some t in (a, b): p in x at(under: m) t })` over `x` is every point `x` occupies at some roll, `x` being what its own tool does; three deep at most, and deeper is **E080**. A rolled sweep's tool is static.
- **[0.97] A face family** is written **[0.199]** `duct := solid({ p | some s: p in
  Station(guide, …).f at s })` (**[0.145]** through 0.198 `sweep(Station(guide, …).f over s)`): the
  points where the face stands at some value of `s` (§6.21's existential), `s` a parameter the
  document declares (`param s: Scalar over (a, b)`, §6.3; through 0.144 the interval was written in
  place, `over s in (a, b)`, which MUST NOT parse and SHOULD be refused naming this spelling): the
  solid the face `f` of an instance of `Station` sweeps as its numeric formal runs over the
  parameter's interval — §6.5's curve one dimension up. The formal that runs is the one the call
  gives the parameter (`Tube(g, s: u)` over `u`), or else the one named as it; it MUST be one of its
  numeric formals of the parameter's kind (**E103**), and the call MUST give it nothing else
  (**E103**). The instance MUST be written in place, and the family stands in the body that declares
  the parameter, the document's or **[0.271]** a component's (**E103** elsewhere). **[0.277]** The
  set may be given a name, as any may: `w := { p | some s: p in Station(guide, …).f at s }` and
  `solid(w)` is the family `solid({ … })` is. **[0.145]** A face of the drawing itself — a station
  drawn in the document and given the parameter, a section drawn in a frame with a value (§6.14) or
  in a frame along a path — is swept as a declared parameter of any kind runs, `solid({ p | some s: p
  in sec at s })`: a face family whose station is the drawing, drawn where the parameter
  stands (its start) and solved again at every other station; a solid swept over a parameter that is
  no angle is **E103** (the roll is an angle; under a frame along a path **[0.352]** a `Scalar` is the
  path's own number, §6.14). The instance is never drawn: no stroke, pane or
  callout of it reaches a page. `s` is **held**, never an unknown of the drawing: the station is
  solved with the drawing at the middle of the interval, and at every other station `s` stands at
  its number and the instance alone is solved again, the drawing held where it stands, each station
  starting from its neighbour, so the branch the drawing chose is the one carried. The instance's
  body reads as a traced body's (§6.5): its numbers MAY be any expression in `s`, and its dimensions
  MAY read a number of the geometry it was given (`rim.r`, `a.x`) as that geometry stands, but not
  its own (**E103**). **[0.113]** A number the station gives a relation word or a component MAY be
  any expression of such numbers (a product, a quotient), worked out at each station; a dimension
  whose unknown's coefficient comes to nothing there is the number it comes to. Every station inside
  the interval MUST be held — solved, with no degree of freedom and no equation lost — and keeps the
  station's topology: a loop crossing itself, an edge lost or turned over and a hole touching its
  section are refused at the station where they happen, as is a swept volume crossing itself (a
  section reaching past its path's centre of curvature). Only an end MAY lose an edge, or the whole
  section to an apex; an end that loses rank is read as the limit of the stations closing in on it
  and is not solved. Correspondence is identity — the edge `ab` at one station is `ab` at every
  other — so the walls are named by the section's edges under the instance (`duct.sec.ab`, a hole's
  `duct.sec.inner.loop.ab`) and the caps `start` and `end`; an end that vanished has no cap.
  *Non-normative:* an implementation builds each wall exactly — the edge's own form along it, the
  station solved at points of each piece of the interval and a polynomial in the running number
  between them, held to a station solved between them — and writes a wall that lies on a plane,
  cylinder, cone or torus as one.
- **[0.100] A loft is a face family over a station word.** What a loft or a sweep along a path
  means is written in the library, never in the constructor. A station word of the standard library
  is a component holding a plane `n` square to its path where its parameter is `s`, its `v` along an
  axis `up`: `On(g, up:, s:)` over a `path` whose tangent at a point it reads in space (a line, a
  spline, a traced curve), at the fraction `s` of a line's run; `OnArc` at the fraction of an arc's
  turn; `OnSpline` at a spline's parameter; and `Helix` and `OnHelix` along a screw (**[0.314]**
  `OnLine`, a line's alone, is retired; 0.110; through 0.109
  `Screwed` and `OnHelix`, each about an axis given apart from its base). The section is the
  document's own component drawn `in st.n`, reading `s` where it runs (a size `inlet + (outlet -
  inlet) * s`, a corner's coordinates, a turn): `duct := solid({ p | some s: p in
  Reducer(guide, std.z, inlet: 24mm, outlet: 12mm).sec at s.profile })`, `param s: Scalar over (0, 1)`.
  Two sections correspond by being one, so no pairing rule is written anywhere. `solid(section,
  along: guide)` and `solid(start_section, end_section, along: guide)` — through 0.99 a section
  carried along a line or an arc, or two joined edge to edge in written order — MUST NOT parse; an
  implementation SHOULD say, at `along:`, what the spelling became. Pairing two faces drawn apart
  has no word yet (0.113: `Ruled`).
- **[0.102] A path is any guide drawn in a plane, a chain among them.** `On` stands on an arc as
  on a line, a spline and a traced curve: a line touching an arc or a circle at a point of it is
  drawn in the round's plane, as one touching a spline is (§6.21). Its frame is held to `up`;
  along a guide in one plane with `up` that plane's normal, that is the rotation-minimising frame.
  **[0.123]** `On`'s frame is the rotation-minimising one, stated as `Minimal`'s rate and
  integrated from the family's home, where `v` leans toward `up` and `u` is square to it: `up` is
  read at the home alone, so along a guide that leaves its plane (a curve traced in space, §6.5)
  the plane stays square to the guide, where an `up` held at every station would lean it. Along a
  guide in one plane with `up` its normal the two frames are one.
  A `path` formal of the station's instance MAY be given a **named open chain** of lines and arcs
  (§6.6): the family runs over it **link by link**, link `k` while the running number is in
  `(k, k + 1)`, so it runs within `(0, n)` for a chain of `n` links. On link `k` a contact pinned
  to `s` on the chain stands at the fraction `s − k` of that link's run (an arc's of its turn);
  every other reading of `s` reads it whole, so a law in `s` runs along the whole chain. The
  stations on a link start where those of the link before end, so the section is carried across
  each joint, and a wall keeps its one name over every link. The running formal of a family over
  a chain MUST be a `Scalar` (**E103**), its interval within `(0, n)` (**E080**) and the chain
  open (**E080**: its ends would meet); past the first link, a contact on anything but a chain it
  runs pinned to `s` is **E103**. **[0.111]** Every `path` formal given a named open chain is run
  so, all **in step**: on link `k` each is given its own link `k`, so the chains MUST have as many
  links (**E080** naming both). **[0.124]** A chain MAY run across planes: a line touching an arc
  drawn in another plane, its ends drawn anywhere, is the tangency in space (§9.2), so a bent pipe
  is one chain. Where the station states a rate (`On` does), a station on a link past the first
  is the one the link before carried across the joint: the drawing does not solve it, and its
  `initially` rows hold at the family's home alone. **[0.127]** An arc over points in space faces
  the plane it is drawn in as its points do (§6.4), so a chain drawn in space turns either way at
  an arc. **[0.128]** In a plane an arc runs counter-clockwise from its start unless it says
  otherwise, `arc(center: c, sense: cw)`: it then runs clockwise — drawn counter-clockwise in its
  plane turned over — so a chain in a plane turns right at it, entering it at its start as every
  link. Its ends a half turn apart are **E060** — **[0.219]** no longer: they are the half turn
  clockwise from its start, as a counter-clockwise arc's are the half counter-clockwise; `sense:` of an arc over points in space, which
  turns as its points stand, is **E040**. **[0.129]** A chain MAY enter an arc at its end — its
  end the point the link before leaves at, or, first, its start the point the link after enters
  at — and walks it from there to its start: the same arc, drawn from its end and turning the
  other way, so a family runs it forward. **[0.251]** In a plane it is drawn as it is written and
  run from there, so it may be a half turn, and a closed chain through it bounds a face. A word at
  a joint holds at the end the chain meets there, and an arc is walked one way: entered at its
  end, it is left at its start. Threaded, both of its ends are written (`-> tangent (k
  := arc(center: c, start: f, end: e)) ->`, entered at `e`); a name still reads the points as
  written (`k.start` is `f`). An arc two chains walk opposite ways is **E080**. A seed's step MAY run along any path, `hint(at: p, along: g, by:
  f)`: `f` times `g`'s rate along its own run where `p` meets it, as along a line it is `f` times
  its run from `p1` to `p2` (§6.4).
- **[0.103] A law is an expression in the running number.** A twist or a scale is a dimension of
  the section reading `s`, and any expression in it is a law (`twist * (3 * s^2 - 2 * s^3)`, `r *
  max(1 - s, 0.5)`). A word of the library takes numbers, not laws, so the standard library's take
  a total and run it linearly from the section as drawn at `s = 0`: `Twisted(n, twist:, s:)`, axes
  `axes` in the plane `n` turned `twist · s` about its origin; and
  through 0.244 `scaled` and `scaled_radius`, a point and a radius of a section written as
  coordinates, retired **[0.245]** for a section carried whole (below). Any other law is the word given
  another fraction (`s: 3 * s^2 - 2 * s^3`) or the section's own expression. No word takes a
  `law:`. **[0.118]** A section is drawn once and carried whole by the map taking its frame to the
  station's (§6.8): `Twisted(n, twist:, reach:, s:)` is the one point that turn needs, `t`, `reach`
  along `n`'s `u` from its origin turned `twist · s` (`sec := prof mapped(o -> n.origin, x -> tw.t)
  in n`); through 0.117 it was a plane of axes `axes`, which a section was drawn on corner by
  corner; **[0.138]** it is the turn of `n` about its origin read at that roll (§6.14), **[0.141]**
  `x` drawn in a turn whose value is `twist * s`, `t := x in turn`. A number given a formal — a
  component's or a relation word's — MAY be any expression in
  the running number, worked out at each station; it binds the formal, and is no unknown of the
  drawing. A `when` is made once, for the whole run (§12.9), so a condition reading the running
  number is **E040**, saying so; `min`, `max` and `abs` write a law in pieces.
- **[0.110] A screw is a motion read at a roll [0.138].** `Helix(base, pitch:, turns:, s:)` is the
  frame of the plane `base` turned `360deg · turns · s` about `base`'s normal through its origin —
  the screw's axis — from `base.u` toward `base.v`, and risen `pitch · turns · s` along that normal:
  `n`, the plane `base` so carried, and `axial`, the plane through the axis whose `u` runs out along
  `n.u` and whose `v` runs up the axis. A section drawn in `axial` sweeps a thread, one drawn in `n`
  a twisted prism. `OnHelix(base, r:, pitch:, turns:, s:)` is the plane `n` square to the helix of
  radius `r` that screw draws, its `u` out from the axis and its `v` up the axis leaned by the
  helix's lead angle, so a section drawn in it sweeps a coil. Neither is held by a seed, and a
  negative pitch winds left-handed. **[0.138]** Both are frames read at a roll (§6.14): `n` is
  `base` carried by a frame's screw (`screw screws(pitch) base.normal`, §6.14) to `360deg
  · turns · s`, `axial` that frame turned a quarter about its `u`, and `OnHelix`'s `n` the frame
  square to the helix where it starts — `base` turned about `base.u` and slid out `r` — carried by
  the same screw; through 0.137 each was points placed by `cos` and `sin` ordinates in
  `base`'s frame. **[0.141]** The screw is a frame whose value is that roll, `fix(value == 360deg
  * turns * s) screw`, and `n` is `base` drawn in it, `n := base in screw` (§6.14); through 0.140
  `n` was the reading `base at(under: screw) 360deg * turns * s`. `Screwed` (through 0.109 the plane
  through an axis given apart from `base`) is retired; `Helix(…).axial` is that plane. **[0.138] A
  face family carried by a motion is that
  motion's sweep**: where every relation of the station that reads its running number is a point the
  one motion carries (§6.14) to a roll affine in it, and the motion is a turn or a screw about one
  axis or a slide along one line, the section at the interval's start carried by that motion over it
  is the solid — so a wire drawn square to a helix and a ball swept along the helix are one tube.
  The recognition is by what is stated, never by a word's name. *Non-normative:* an implementation
  lays each wall on the surface its first edge sweeps under that motion and each rail on its
  corner's path, once they agree with the general walls; where no statement says, it MAY find such a
  motion from the stations.
- **[0.111] A loft through several sections is drawn on rails.** A section's corners correspond
  by rails, one a corner: its places in order, one a section. The station's corners stand where
  their rails meet its plane (`p := point in st.n`, `p in rail`; a rail drawn in a plane,
  the corner drawn in both, `point in st.n, front`). A **ruled** loft's rail is a named open chain
  of lines from section to section, and its guide a chain of as many links, cut at the sections:
  the family runs them in step (§6.9 [0.102]), so the loft is ruled piecewise in the running
  number, section `k` at `s = k`, and its walls meet there at an angle — an edge of the solid, the
  wall one name over its pieces. A **smooth** loft's rail is the spline through the same corners
  (§6.1 [0.111]), its end conditions the spline's tangents there — along the guide (normal to an
  end section), or along a neighbouring face's edge (tangent to it). A loft with **no guide**
  stands its station on its rails: the standard library's `Across(a, b, c, s:)` is the plane
  through the places at `s` on three rails, its `u` from the first toward the second and its `v`
  toward the third. *Non-normative:* where the walls of a family meet at an angle across its
  interval an implementation builds its solid in bands between those sections, each wall a face a
  band.
- **[0.113] Two faces drawn apart, and a section held to its rails.** The standard library's
  `Ruled(a, b, s:)` is CAD's loft of two sketches: walking the faces `a` and `b` in step (§12.8),
  it joins corner `k` of each by a straight rail and stands its section where the plane through
  the first three rails at `s` cuts every rail, so its ends are the faces themselves; `Apex(a,
  tip, s:)` joins `a`'s corners to the point `tip`, the solid ending in an apex. Correspondence is
  the walks' written order and nothing else: a **connector** is where a walk starts
  (`face(b1, b2, b3, b0, -> close)` pairs `a`'s first corner with `b1`), and two faces of
  different corner counts are made alike by **naming a point on an edge** of the shorter walk —
  walks of different lengths are **E080**, naming both. `Similar(prof, from, to, n, a, b)` is the
  face `prof`, drawn once anywhere, carried into the plane `n` by the similarity taking `from` to
  `a` and `to` to `b`; `Affine(prof, from, to, third, n, a, b, c)` by the affine map taking a
  third point to `c` as well. Each corner keeps its place in the frame those points make, read
  off the drawing, so in a station holding `a`, `b` (and `c`) where two (three) rails cross its
  plane, the section follows its rails: two give a similarity, three an affine map. Through
  0.112 two faces drawn apart had no loft, and a section reached its rails corner by corner.
  **[0.379]** `Ruled`'s wall between edge `k` of each is the sheet `spline(ea, eb)` (§6.1), so an
  arc may be a pair with a line or with an arc of the same angle, the two faces parallel: a circle
  drawn as four arcs is lofted to a square, and a whole circle beside a face of several edges is
  **E080**, saying so. **[0.117]** Each corner is one
  `mapped` (§9.2), `q mapped(from -> a, to -> b, third -> c) e.p1`, and two pairs for `Similar`;
  through 0.116 the map was written out in coordinates, each corner two `offset`s through a hidden
  point over hidden spans of the frame (`Framed`, `Spans`, retired). **[0.118]** Each is one
  statement, the face carried whole (§6.8): `f := prof mapped(from -> a, to -> b, third -> c) in
  n`, its walls named by `prof`'s edges.
- **[0.116] A station may state a rate.** A relation MAY read the **rate** of an axis's direction
  or of a point along a formal of the body it is written in, `rate(x over s)`, which always names
  its formal: `rate(f.u over s) perpendicular f.v`. A rate stands where a direction is read — on
  the left of `perpendicular` or `parallel`, against an axis, a line or a plane — and never as a
  place or a magnitude; a word that reads no direction is a syntax error. **[0.119]** A rate is an
  operand, so it may stand on either side, and a directed `angle` and `distance(k, along: l)` read
  one too, a traced body's alone (§6.5): in a face family either is **E040**. Every such relation is linear
  in the rate. In a face family whose running number the formal is given (or a multiple of it), a
  relation over a rate is no row of the drawing: the drawn station is the family's **home**, its
  initial value, solved with the drawing, and every other station is the station **integrated**
  from there along the running number, in both directions — its relations differentiated along
  `s` and its rate relations together determine how it moves, and that MUST hold at every station
  (a station whose rates leave it a freedom is refused, saying how many). What holds at the home
  alone is said in **`initially { … }`**, a block of relations in the station's body that is a row
  of the home's solve and of no other station's; a station with an `initially` and no rate is
  refused. A formal given a number is a drawn instance at its home, where no rate is a row. A
  formal that is an unknown of the drawing is **E040**, and so is a rate of anything but an axis or
  a point, or one held against anything but a direction or a plane. The standard library's
  `Minimal(n, up:, s:)` is the rotation-minimising frame of the station `n`: the plane `f` through
  `n`'s origin square to the path as `n` is, `f.u`'s rate square to `f.v`, and `f.u` square to `up`
  initially; along a guide in one plane with `up` its normal it is `On`'s frame, and along a
  twisted path it turns against the path's Frenet frame at the path's torsion. **[0.125]** `Frenet(g, s:)` is **Frenet's frame**
  of a station on a curve traced in space: the plane square to `g` at `s`, `u` toward the centre
  of curvature (its sense the centre's, no seed's) and `v` the binormal; along a helix it is
  `OnHelix`'s plane. A station where the curve has no curvature is refused there. **[0.123]** A
  station that states a rate MAY run over a chain: on each link after the first its home is where
  the link before ended, the station carried across the joint, its `initially` rows no rows there.
  A station read off its integration meets its relations: only what its rates hold is the
  integration's, so a number over the running number that bends (`max(1 − s, 0.7)`) is read as
  written. *Non-normative:* an implementation integrates
  the station to well under "solved" and builds its walls through the integrated stations.
- **A revolution**, **[0.199]** `std.solids.Revolution(F, about: l, from: a, to: b)`, turns a face about `l`, a line or an axis. **[0.67]** A line lies in the face's plane by membership; an axis where it is one of the plane's own axes (`std.z` on `std.front`), or where the solve puts it. **[0.341]** `l` MAY lie off the face's plane, and the solid is the set above, the face's points at every roll of the interval. The face MUST then stand clear of the plane through `l` square to its own, on one side of it, since past it the sweep meets itself; one that touches or crosses it is refused where the solid is evaluated (**E080**). A face square to `l` sweeps no volume and is refused, **E081** where the drawing holds both and E080 where the solve places either. Through 0.340 `l` was to lie in the face's own plane. The turn is right handed about the line's own `p1 → p2` (an axis's own direction), through some angle of the interval from `a` (by default `0deg`) to `b` (by default `360deg`): `to: 90deg` a quarter, `from: -90deg, to: 0deg` the quarter the other way. The interval's ends are ordinates of the roll, signed as a prism's are, and **[0.353]** `a` MUST NOT be the greater, wherever either stands: no roll is at least the greater and at most the lesser (**E040**). Through 0.198 the turn was `about:` with `sweep:`, a **magnitude**, and **which way** the word `sense: cw | ccw` (§9.2, §9.4), each now **E001** naming the interval. An interval neither end of which is nothing is the same set and no revolution an implementation builds: a region read point by point.
- **A body** names its **stock** in the brackets and takes its features from the **[0.32]** `union`, `cut` and **[0.22]** `common` **[0.85]** statements that name it. A solid whose brackets hold solids and no face is a body. **[0.99]** A solid whose brackets hold nothing, `pegs := solid()`, is an **empty body**: its stock is the first solid in `union` with it, so `B(s)` below is read with `S(s)` empty; which is first is no matter, the union being a set. A pattern then joins every copy alike — `repeat n as i { peg[i] union pegs }` — with none written apart as the stock. An empty body nothing is in `union` with is **E080** at its declaration, whatever cuts it. **[0.31]** A swept solid that a `union`, `cut` or `common` statement names is a body too, whose stock is its own sweep: the name means the sweep with its features wherever it is read, the sweep's faces keep their names (`plate.near`, not `plate.plate.near`), and a feature's are reached through it (`plate.hub.near`). A document wanting the bare sweep and the finished part under two names writes `body := solid(plate)` and puts the features on `body`.

**The body rule, and the whole of it.**

> **A solid is its stock, plus everything in `union` with it, minus everything that `cut`s it, within everything it is in `common` with.**

As a point set, with `union(s)`, `cut(s)` and **[0.22]** `common(s)` the three **sets** of statements naming `s`, and `S(s)` its stock:

```
B(s) = ( S(s) ∪ ⋃ { B(x) : x union s } ) ∖ ⋃ { B(y) : y cut s } ∩ ⋂ { B(z) : z common s }
```

Union first, and none of the three groups is ordered; difference and intersection commute, so the last two need no order between them either. `tip common blank` keeps of the blank what lies within the tip cone, which is what a rim inside a cone is, and what `blank ∖ (blank ∖ tip)` used to spell in two statements and an intermediate. `union`, `cut` and `common` are Declaration-class (§4.2, §9.2): each says what its right operand *is*, contributes no residual, and enters no solve. **[0.85]** Through 0.84 `common` was spelled `bound`, which a document MUST NOT write now: an implementation refuses it naming `common`. A solid that reaches itself through its operands is **E041** — "made of itself" — reported at the body statement that closes the cycle where one does, which then contributes nothing.

**[0.407] A body's own set is made first.** Where `body` is declared as a set, `body := solid({ q | q in a; q in b })`, its statements act on the whole of what that set makes: `boss union body` is `(a ∩ b) ∪ boss`, whichever member is written first, and a boss on `{ q | q in a; q not in c }` fills `c` where it stands. `c cut body`, a statement, cuts the boss too, and so does a member of the set that a statement says again. A tool through everything that is a member of the set MUST NOT also be in `union` with the body (**E041**).

**[0.409] What a document says of one instance's solid is of that instance.** `one.boss union one.body`, written outside the component, changes `one.body` and no other instance's. Instances of one component MAY be evaluated once and placed only where the whole document leaves them made alike.

**[0.407] A face on the boundary of two of a body's members is a face of both**, and is named by either, in whatever order they are written. Where the two are flush over a part of a face, that part is a face of its own. Two names of one face are equal (`==`), and a set of faces holds it once. **[0.409]** So it is of a blank a sweep cuts teeth in. An edge both of whose faces are both members' is an edge of each, and not one where the two meet: a round between them leaves it. An output that gives a face one name gives it the first written member's.

**[0.206] The body words are words of `std.solids`, over a primitive.** A body is a set some of whose statements are said where it is not declared: `B or { p | p in x }` adds the disjunct `p in x` to its stock's (what is in `union` with it), and `B and { p | p not in x }` or `B and { p | p in x }` a conjunct (what is `cut` from it, or kept in `common` with it) — so `B(s)` above is the body's set, its disjunction first, `B(s) = { p | p in S(s) or p in x₁ or …; p not in y₁; …; p in z₁; … }`. **[0.412]** The set is any set: where it says one membership of `x`, `x` is the term as above, and otherwise it is itself what `B` keeps in common (`and`) or has in union (`or`); through 0.411 any but one membership of a solid was **E001**. `cut`, `union` and `common` are defined in `std.solids` over it — `x cut B := B and { p | p not in x }`, `x union B := B or { p | p in x }`, `x common B := B and { p | p in x }` (§9.9) — and are imported bare as any word is, `use std.solids (cut, union)` (§14.4); a file using one it does not import is **E102** naming the import. A contribution whose solid reads the body's own faces (a round's) is read against the body the others make. **[0.412]** `x` is any set of points: a solid, or a set the document names (`rod := { p | p distance(<= 2mm) std.z }`, then `rod cut plate`), whose points are those `solid(rod)` has. It is one solid however many bodies it is a term of, and no part: no report, export or picture lists it. A set with no end may cut a body or be kept in `common` with it, and is ended by each body (below); in `union` with one it is refused by its name (**E080**), whatever else it cuts. A set kept in `common` that is outside solids, `{ p | p not in a; p not in b; … }`, cuts each of them and is kept in `common` as the rest of it. A face the set makes in the body is called by the set: `plate.hole.bore` of `hole := Through(…)`. An operand of a word a file defines MAY be a set written in place, on either side: a set literal, or a call to a component (`std.solids.Through(f) cut plate`). A set written in place has no name, and neither has a face of it: a report calls one a face of the body, and a document that reads one names the set. **[0.412]** A closed curve given to a formal typed `face` of a family of sets is the face it bounds wherever a solid reads that formal itself: `std.solids.Through(bore)` of a circle `bore` makes the solid `std.solids.Through(face(bore))` does, as a body's term, as `solid(…)` of it or in the set of another. Everything else a family reads of the curve is the curve's (its `center`, a point on it). *Through 0.205 the three were the grammar's own words, reserved, and no file could define one; the statements and what they make are unchanged.*

**Extent dependencies are separate from Boolean operands.** A through prism reads only the target's additive material sources for its bounds; it does not read the target's final Boolean result. Therefore `tool := solid(std.solids.Through(section))` together with `tool cut body` is valid and unordered. Genuine material/extent cycles, such as using that tool as the body's stock or adding it in `union` with the same body, are **E041**. A cutter remains a finite named solid with its own reports and faces. Its padded caps are numerical extent boundaries, not design datums.

**`cut` replaces the old Boolean `through` spelling.** `pocket cut body` subtracts the pocket, whether its depth is blind or through the part. `X through B` is refused with a diagnostic directing the author to `X cut B`; `through:` was only an extent label, and is retired with the others (**[0.199]**, above). Exact blind-cut endpoints retain their declared values: this feature does not silently extend cuts that end on internal walls.

**Why a term and not a feature tree.** A feature tree is imperative because it is *stateful*: step *n* acts on the anonymous body as of step *n−1*, and names faces by the order they were made in. Solvent names everything, so the order lives **inside the term**, over names, exactly as it lives inside `h = w / 2`; between statements there is none, which is P2. `bore cut body` says what `body` is and may stand anywhere in the file — above the declaration it qualifies, below it, or in a component beside it — and moving it changes nothing.

A design that wants the other order **names the intermediate**, and then there are two solids because there are two things:

```
recess := solid(pocket)      // the pocket, less the boss standing in it
boss cut recess
body := solid(block)
recess cut body       // block − (pocket − boss), which the flat rule cannot spell
```

**A solid's faces are reached by path, never by index** (§3.2). **[0.199]** One rule names them, for `std.solids`' words and a set written by hand alike (above). A prism's caps are `.far` and `.near`, the lower and the higher of its two ordinates along the normal, so `from: -d, to: 0mm` leaves `.near` the face the view shows; each side is named by the edge it was swept from (**[0.80]** a drafted side crossing its parting plane, in two pieces of that name), in the name the *source* wrote (`block.side_l`). A revolution names its wall by the edge likewise and its caps `.start` and `.end` where the turn is partial. **[0.100]** A face family has `.start` and `.end` caps and walls named by its section's edges under the instance; **[0.236]** a family over a face drawn in the document, `hull := solid({ p | some v: p in f at v })`, names its walls by `f`'s edges under the solid (`hull.a`, `hull.transom`), and `std.rounds`' words reach them as any face (`part.hull.a round(r: 2mm) part.hull.b`). Through a body the operand keeps its own name (`body.block.near`). An implementation MUST NOT name a face by its position in anything: that is §13.1's rule, and a boolean is exactly the operation that would renumber one.

What a report says about a solid (§16.3) is therefore `NAME.volume`, `NAME.area`, `NAME.bounds.{x,y,z}{0,1}`, and `PATH.area` for each of its faces that survived — a bore that ate a cap leaves a name the document still writes and no area behind it, which is a fact and not an error. Those numbers MUST be taken at a faceting the **document** fixes and never at the screen's: a volume that changed with the zoom is a number nobody could quote.

**[0.165] What a solid is made of.** `steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)` declares a **material**, and `arm := solid(std.solids.Prism(sec, from: -4mm, to: 0mm)) of steel` says the solid is made of it. A material is a group (§8.1) whose members are the properties of an isotropic linear-elastic solid, each optional and none given twice (**E001**): `E`, Young's modulus, and `yield`, the yield strength, each a pressure (`Length^-1·Mass·Time^-2`, §3.3); `nu`, Poisson's ratio, a plain number in (−1, 0.5); and `rho`, the density, a mass over a volume. **[0.297]** `tension` and `compression` are the strengths of a material that breaks rather than yields, each a positive pressure, and `fails` is no property but a word, how the material fails (below). A property the language has not got, a value of another dimension, one out of its range, one that reads an unknown of the drawing, and a material stating nothing are each **E103** where they are written. **A bare number is refused for a dimensioned property**: the document's unit of pressure is a kilogram a millimetre-second² in a millimetre document, which nobody means by `200000`, so the property says its unit. The members read as any group's do (`steel.E / 1GPa` is 200), and a material is handed to a component as a group (`Plate(m: group)`, then `of m`). What a material is does not change with the document's unit: an implementation holds it in SI, so the same text in an inch document states the same pascals. `of` is a trailer of a `solid(…)` declaration, once, order-free with the others, and names a material of the scope: a name that is no material is **E103**, a name that is nothing **E101**; on any other kind it is refused where it stands. The material is the solid's the document named — a swept solid made a body by a `cut` keeps it, the sweep that becomes its stock carries none — and nothing is solved for it: no analysis reads a material yet (#510). `material` is a word only as a definition's call, `m := material(…)`; `of` is reserved, a trailer as `in` is.

**[0.297] How a material fails.** `fails:` in a `material(…)` is one of three words, `vonmises`, `tresca` and `mohr`, given once (**E001**); any other is **E103**. It is a word of the language in that place and no name of the scope, so it reads nothing the document declares and is no member to read. A material that does not write it fails by `vonmises`. It says what a `safety` (§9.11) of anything made of the material compares its strengths with, `s1 ≥ s2 ≥ s3` the principal stresses at a point:

| `fails:` | the factor of safety at a point | reads |
|---|---|---|
| `vonmises` | `yield` over the von Mises stress, `√(((s1 − s2)² + (s2 − s3)² + (s3 − s1)²) / 2)` | `yield` |
| `tresca` | `yield / (s1 − s3)` | `yield` |
| `mohr` | `1 / (max(s1, 0) / tension + max(−s3, 0) / compression)`, Coulomb and Mohr's | `tension`, `compression` |

The factor is the least over the points read. `safety` is written the same whatever the material: a criterion is the material's, not the requirement's. A strength its criterion reads and the material does not state leaves the `safety` with no answer, naming it. A frame's member bears a stress along itself alone, its fibre pulled or pushed, so `vonmises` and `tresca` read it alike and `mohr` reads each side by its own strength.

**A solid stands on no plane.** It bears no points, so `in` on one is refused where it stands and an `in … { }` block leaves it alone (§6.8). It is not picked, dragged or dimensioned on the sheet, and it is evaluated after the drawing is solved (§1.2, §3.1).

*Non-normative:* `rust/examples/vtwin/components/cylinder.sv` is the worked case — one section in the plane of swing, the body swept from it, and the bore, the port, the bolt hole and the head's slot four more solids that `cut` it. The part had been written three times, the same body redrawn in two more views as page-aligned rectangles re-tied by `project`, with every depth ordinate related to the section by no statement at all.

### 6.10 Planes stood off **[0.18]** **[0.42]**

**`P distance(d) Q` stands `Q` off `P`**: `Q`'s origin is `d` along `P`'s normal, `(o_Q − o_P)·n̂_P
− d = 0`, signed, positive on `P`'s out side. It is one row, and says nothing of `Q`'s attitude;
over planes whose axes are parallel it is two parallel planes `d` apart, which is what 0.18's
`offset:` said:

```
deck := plane(u: std.x, v: std.y)         // [0.43] at the world origin, where its axes meet
lid := plane hint(origin: (0, 0, 12mm))
lid.u parallel std.x
lid.v parallel std.y
deck distance(12mm) lid
n := axis
n perpendicular deck
deck.origin in n
lid.origin in n
```

The relation takes `lid`'s one freedom across `deck`, and `lid`'s origin could still slide within
`lid`; the axis `n`, square to both and through both origins, stops it. The language adds no sugar
for a stack: a library component says it in one line.

**[0.42] `from:`, `offset:` and `against` are withdrawn.** 0.18 derived a plane `from:` another,
stood off it by a constant `offset:`, and placed a plane written `from: P` alone by a mate between
two faces of solids, `F against G`, refusing a stack that contradicted itself as **E083**. A plane
is now two axes and a place, and a place is stated by relations, so all three are refused where
written and E083 is gone. A contact between parts is stated over floating planes with the
relations of §6.7 and this section, or by a library component over them.

### 6.11 Views and sections **[0.20]**

Views and drawing sections belong in [Solvent Drawing](docs/solvent-drawing.md), not in
model source. A model plane describes geometry. Viewing direction, page placement, and scale
belong to the drawing. Removing a drawing leaves the complete model and solution unchanged.
**[0.42]** A plane carries no place on paper: a drawing's `sketch NAME(m) from m.P at (X, Y)`
draws the geometry drawn in plane `P` in `P`'s own coordinates at that place on the sheet, and a
sketch with no `from` draws `std.front`'s.

### 6.12 Dimensions as output **[0.20]**

A model's dimensional constraints and assertions remain model statements. Selecting and
placing their annotations, or requesting measurements of solved geometry, belongs in `.svd`.
A drawing MUST NOT add model unknowns, equations, or branch choices.

### 6.13 Analytic surfaces

```
flank := surface(crown, edge: rack.outer)
root_transition := surface(crown, edge: rack.outer_round)
```

**[0.120]** A `surface` names a side of an existing solid, and has two meanings, one per kind of
solid it is read from. Over a **revolution** it is the side one profile edge sweeps round, the
analytic patch this section specifies, and what a spatial envelope over it reads as its source,
held to by the solve (§6.15.3). Over a **prism** drawn in a view it is the side its edge extrudes,
whose envelope under a motion keeping the view is a planar envelope the solve holds to
(§6.15.2). Neither is a certification object read only after the solve.

Its arguments are `solid` and
`edge`, in that order; labels may be written as with other constructors. The initial supported
source is an unmodified revolution, with a line, circular arc or circle on its profile's
outer or hole boundary. An unrelated edge, a modified body, or an unsupported source MUST
be refused. This declaration does not create new coordinates or approximate the surface
with a mesh.

The normalized parameter `u` traverses the declared source edge from 0 to 1, and `v` traverses
the declared revolution from 0 to 1, including its sweep angle and sense. Evaluation returns
position and both first partial derivatives in world coordinates. Their cross product follows
the edge and sweep directions; it MUST NOT be interpreted as an automatically outward material
normal. Trim and material orientation remain separate properties.

An optional pair of angular bounds selects a source span:

```
flank := surface(crown, edge: rack.outer, from: 180deg, to: 360deg)
```

Both bounds are required when either is given. They are bound Angles measured from the
source revolution's starting meridian, along its declared sense, and MUST satisfy
`0deg <= from < to <= sweep`, using the source's effective sweep (at most one full turn).
Omitting them retains the whole source sweep. They restrict
the existing `v` domain to `[from / sweep, to / sweep]`; they do not renumber parameters,
reverse tangents, or wrap an excluded point into another part of the surface. A clockwise
revolution still uses positive angles measured along that clockwise sweep. Bounds and
source dimensions may depend on component parameters.

`RevolvedSurface::domain` and browser `surfaceDomain` expose the retained parameter bounds.
Evaluation and finite-incidence projection MUST respect them. Envelopes inherit this source
domain, exposed with their roll interval by `GeneratedEnvelope::domain` / `envelopeDomain`.
This can select a generating semicircle without embedding chart bounds in an external
verifier. It does not alone prove the regularity or connectedness of the resulting envelope.

Surface references follow the current solved source geometry. An evaluated snapshot retains
the state it was read from and MUST be read again after that state changes. A surface may be
passed through a `surface` component formal, or tagged as construction. Its
`solid` and `edge` fields alias its dependencies. Deleting a dependency deletes its dependent
surface; copying a surface carries its defining geometry.

An incidence evaluator may use the continued meridian's line or circle equation for a
line/arc/circle revolution whose meridian stays on one side of its axis. Its oriented residual
is in length units, and its gradient follows the source tangent orientation. Near a regular
interior point this is a signed normal distance; it is not a global minimum-distance claim.
The continued equation alone does not establish incidence with the finite source patch.
Evaluation also returns a point on the finite patch and the Euclidean error to that point.
Only that error, compared with an explicit length tolerance, establishes bounded incidence.
An axis-crossing meridian or a query with no unique normal is refused by this evaluator.

This declaration provides named generating geometry. Motion families and envelopes are
specified below; solids assembled from surface boundaries remain under development.

### 6.14 Rigid motion families: a frame's joint **[0.135]**

```
crown := frame
crown turns(1) crown_axis
blank := frame
blank turns(2) blank_axis
flank := envelope(crown_flank over t in (-35deg, 35deg), under: crown, seen_from: blank)
```

**A motion is a frame's joint.** A frame (§6.7) owns a family of rigid transformations over one
shared angular parameter, the **roll**, once the document names one of its joint's members:
**`f.axis`**, a directed axis in space; **`f.ratio`**, a `Scalar`, radians the frame turns about
the axis a radian of the roll; **`f.advance`**, a `Length`, travelled along the axis a full turn of
the roll. The members are minted where a reference names them (`f.axis`, or a `fix` with a
`ratio` or `advance` slot), and are held by ordinary relations: `l coincident f.axis` lays the
axis on a line, `p in f.axis` passes it through a point, `f.axis parallel n` sets its
direction, `fix(ratio == r, advance == a) f` states the numbers. At roll `t` the frame stands
turned `ratio·t` right handed about its axis and moved `advance·t/2π` along it; a joint with ratio
0 is a slide. Roll 0 is as drawn: a member that must stand turned there is drawn turned. A frame
with no joint stands still: it is the world. A joint does not move the sketch.

**[0.154]** The standard library (§8) states the joint as relation words (§9.9), the frame the
subject and what it moves about or along the object, each of one number given bare
(`use std.motion (turns, screws, spins, slides)`):

**[0.173]** Each holds the joint's axis the way what it is held to runs (`l coincident(sense: same) f.axis`, §9.4): a line from its `p1` toward its `p2`, an axis its own way, and under `spins` the view's normal, out of it. So a positive ratio turns right handed about the line as it is drawn, and a slide runs the way its line does, from any start; through 0.172 the solve kept whichever sense its seed had.

* **`f turns(r) l`** — about the line `l`, `r` radians a radian of the roll, advancing `0mm`.
* **`f screws(a) l`** — a screw about the line `l`, a radian a radian of the roll, advancing `a`
  along it a full turn; a screw at another ratio states its relations (`l coincident f.axis`,
  `fix(ratio == r, advance == a) f`).
* **`f spins(r) o`** — about the point `o`, the axis through `o` square to the plane `o` is drawn
  in (`o.plane`, §6.7), counter-clockwise as that plane is drawn; given a point standing in space,
  **E040**. A turn in a view is how a planar motion is written: what it generates in its view is
  a curve of the drawing (§6.15.1), with `o`'s coordinates among that curve's columns.
* **`f slides(a) l`** — along the directed line `l` by `a` a full turn of the roll, turning not at
  all.

Through 0.153 they were components called for their effect, `std.Turn(f, about: l, ratio: r,
advance: a)`, `std.Spin(f, about: o, on: P, ratio: r)` and `std.Slide(f, along: l, advance: a)`,
kept beside the words until **[0.176]**, which retires them: a definition states nothing about its
operands alone (§8.2).

**How it is read.** Before the solve the joint's kind is read off what holds it — an axis on a
line with a ratio stated 0 is a slide, on a line a turn or a screw, through a point of a view and
square to it a turn in that view — and is otherwise a general joint, which only a reading in space
takes. A measurement of the drawing as its ratio or advance is **E107**. Axis geometry follows the
current solved model, read where it stands in space.

**Joints in the solve [0.137].** A ratio or an advance no `fix` states — a number pinned to an
unknown, `param k: Scalar` then `f turns(k) l` **[0.154]** — is an **unknown** of the solve, as
the axis is: every relation that reads the motion during the solve (a point it carries and its
rate, a point on an envelope in space or on a meshing) reads it as a column, and what is built after the solve reads
it where the solve left it. A profile generated in the plane (§6.15.1) is generated over stated
numbers: one found by the solve is an error there. A joint whose numbers nothing holds is freedom,
reported by the diagnosis like any other. **`a rolls(at: p, along: d) b`** **[0.176]** (through
0.175 the component `std.Rolls(p, a, b, along: d)`) states that `a` and `b` roll on one another at
the point `p` without slipping along the direction `d`: the point of
`a`'s frame there, seen from `b`'s, does not move along `d`. Two pitch circles rolling at their
pitch point turn at `−R/r`, the ratio found from the radii or, stated, placing the pitch point.

**Seen from another frame.** Every reading of a frame's motion — `under:` on a solid (§6.10), an
envelope (§6.15), a meshing (§6.15.4), a point it carries (§6.15.3) — may name
the frame it is seen from: **`under: m, seen_from: g`** is `inverse(g) · m`, `m`'s motion as `g`'s
frame sees it, both at the same roll, its derivative including `g`'s motion. `seen_from:` left
out is the world. This is a relationship between frames, not a sequence of commands that changes
entity coordinates.

**A line is a motion [0.200].** Wherever a reading names a frame — `under:` or `seen_from:`, on a
solid placed, swept or rolled, an envelope, a meshing, a point it carries, a face's patch swept
(§6.21) — it MAY name a line or an axis instead: **the turn about it**, a radian a radian of the
roll, right-handed about the line's own direction. `X coincident(under: ax, t == 90deg) x`, `tool
at(under: ax) 90deg` and `solid({ p | some t in (0deg, 90deg): p in tool at(under: ax) t })` read
as they would under a frame `f` with `f turns(1) ax`; but no frame is declared, so the reading
adds no unknown, and every reading naming the same line reads the one turn. A point, or anything
else that is neither a frame nor a line, is **E040** there.

**A slide along a line, by a length [0.313].** `x at(along: l) d` reads `x` at an instant as `x
at(under: f) τ` does — a solid, a frame or a point, declared by name or held (`X coincident x
at(along: l) d`) — where a slide of the length `d` along `l` puts it, `l` a line or an axis, its
positive way the line's own. `d` is a Length dimension, which MAY be negative and MAY be written
over an unknown where `x` is a frame or a point. It reads as under a frame that slides along `l`,
but no frame is declared, so it adds no unknown of its own, and every reading along the same line
reads the one slide; `x` is slid from where it is drawn, whatever it rides on. `repeat 150 as i {
course := one.body at(along: std.z) 7mm * i }` is one part placed 150 times. A number of another
dimension is **E103**; `along:` beside `under:` or `seen_from:`, whose instant is a roll, is
**E001**; a point, or anything else that is neither a line nor an axis, is refused there as after
`under:`.

**Riding [0.136].** `in` blocks nest: `in (arm := frame) { in (planet := frame) { in std.top { x :=
point } } }`. What is declared in nested blocks **rides** on every frame of its path, and is drawn
in the innermost frame of the path that has axes (a plane, or a frame whose `f.u`, `f.v` or
`f.origin` is named); one with axes further out says nothing of where the declaration is drawn (a
warning, W115). A frame declared in a block rides on the block's frame, and its motion is its joint
after the joints of the frames it rides on: the pose of what rides is the product `J₁(τ)·…·Jₖ(τ)` of
the jointed frames of its path, outermost first, each about its axis where it is drawn. Riding
enters no relation that names no roll: everything is drawn, and related, as it stands at rest. A
reading at a roll that leaves `under:` out reads what its tool rides on: `X coincident(t == τ) x`
with `x` and `X` riding on different frames is `x` carried by `path(X)⁻¹·path(x)` at `τ`;
`envelope(tool over t in (a, b), seen_from: G)`, `meshing(f1, f2 over t in (a, b))` (the second
flank's frames seen from the first's), `tool at θ`, **[0.199]** `solid({ p | some t in (a,
b): p in tool at t })` and `solid({ p | some t: p in tool at(seen_from: G) t })`. `under:` names the frame of a tool
that rides on none; one naming a frame for a tool drawn riding is an error, as is a reading of a
tool whose parts ride on different frames. What a reading makes rides on its observer: the profile a
rack cuts `seen_from: blank` rides on the blank.

**In a block, as its frame sees it [0.336].** What a motion makes in the block of a jointed frame is
read as that frame sees it, as a point drawn there is: `in blank { cut := envelope(tool over t in
(a, b), under: cutter) }` is the envelope `seen_from: blank`, and rides on the blank. So is a
meshing, a solid placed at an instant, one swept over an interval or through a body, and a face
swept in a region. The observer is the innermost block's frame that rides or has a joint; a plane
drawn in between says nothing of who sees. A tool drawn at rest moves past it, by the frame's own
motion run back, and needs no `under:`. `seen_from:` beside a block names the block's frame, which
says it twice, or one that rides on it; any other is **E080**, as is a tool that rides as the block
does, which stands still there, a block whose frame has a value (§6.15), and a meshing whose first
flank does not ride on the block's frame. A frame the drawing moves (§6.15) is no observer by its
block yet: a reading over the parameter there is **E080** where the frame moves, naming
`seen_from:`. A solid slid along a line or stood at a frame's value (`tool at f`) is at no roll, and
is where it is outside the block: `s := pin at arm`, `arm` turned 90° by its value, is the pin a
quarter turn on in the block of a frame stating none, which stands at rest. **[0.348]** In the block
of a frame with a value of its own it is **E080** too, as a point is. A point is not read so: `in blank { y := m at(under: cutter) 30deg
}` is `m` where the world sees it, and `m at(under: cutter, seen_from: blank) 30deg` where the blank
does. `reciprocal` and `Screw` make nothing in a block, and name their observer as before; a claim over a
roll (§9.8) runs it as the solids it names are placed.

**Formals.** A component that reads a motion takes the frame, `m: frame`, and where it needs one
the observer as a second formal, `seen_from: frame`. A `frame` formal a call leaves out is the
instance's own frame at rest, the world. A number formal may state its default, `advance: Length =
0mm`, which a call that leaves it out binds.

Evaluation takes the roll in radians and returns an exact rigid pose and its first derivative per
radian. A sampled source point returns world position and velocity per radian; velocity becomes
velocity per second only after multiplying by an angular speed. Numeric arguments must be finite,
and the solved axis must be nondegenerate.

These constant-ratio families provide relative generating kinematics. They do not yet specify
arbitrary motion laws or an assembly-joint solver.

**Retired spellings.** Through 0.134 a motion was a declaration of its own, `m := motion(about: l,
ratio: r, phase: φ, advance: a)`, `motion(along: l, advance: a)`, `motion(source, relative_to:
observer)`, with `m: motion` formals and its numbers allowed to measure the solved drawing
**[0.27]**. Each is refused naming what it became: `motion(…)` the frame and `turns`, `spins` or
`slides` **[0.154]**; `relative_to:` the reading's `seen_from:`; `phase:` a roll offset (a turn with
phase φ and ratio r read at roll τ is the same turn read at τ + φ/r).

**[0.138] A frame that moves is a frame read at a roll.** `X coincident x at τ` is the point
`x` carried by the pose at the roll `τ` of the frames it rides on (seen from those `X` rides on),
or of the frame `under: m` names where `x` rides on none — `τ` an Angle the statement states:
worked out where it is written (over a face family's running number it is read again at every
station, §6.9), a free name in it an unknown the solve finds, and drawn nowhere. It is the same
reading as `X coincident(t == τ) x` (§9.3), whose roll is the relation's own unknown, pinned or
solved, which a rate runs over; stating both is an error. `seen_from: g` reads it as `g` sees it,
as on any reading. `X` in space is held by three equations; drawn in a plane, at a stated roll, by
two, where that plane sees the carried point. A roll read where nothing rides and no frame is named
is an error. A plane is carried whole: `n := base at τ` (with `under: m` and `seen_from:
g` as on a point) is the plane `base` where the pose carries it — its origin, its `u` and `v` and
its normal the pose's images of `base`'s — and anything drawn in `n` is drawn in the carried frame.
A frame may turn about another frame's axis, `f turns(r) P.normal` or `P.u`, as about a
line. The standard library's station words are frames read so: `std.stations.Helix` is `base`
carried by a screw about `base.normal` (`screws(pitch)`) to `360deg · turns · s`,
`std.stations.OnHelix` the frame square to the helix where it starts carried by the same screw,
`std.stations.Twisted`'s point turned in its plane about its origin (`spins`, §6.9) — **[0.141]**
each drawn in a frame whose value is that roll (`n := base in screw`, below). Every frame that moves
as a number runs is said this way: no frame of the language is written as `cos` and `sin` ordinates
of the number it moves by.

**[0.140] At an instant and over an interval.** Every reading of a frame's motion is one of two
operations on what moves (issue #391, stage 2).

- **`x at τ`, evaluation.** `NAME := x at τ` is `x` where the roll `τ` puts it, and what it makes
  is what `x` is: a **frame** carried whole (above), a **solid** placed at that roll (one copy,
  §6.9), or a **point** of its own held to `x` carried there (`NAME coincident x at τ`, drawn
  where the declaration is). `X coincident x at τ` holds a point drawn elsewhere so. The frames
  stand on the `at`, `x at(under: m, seen_from: g) τ`, as on any reading: `under:` where `x` rides
  on none, `seen_from:` the observer. `τ` is an Angle dimension, read to the end of the statement
  (or its `hint(…)`, `class` or placement).
- **`over t in (a, b)`, the union over an interval.** After the operand that runs, it names the
  parameter and the interval of the roll a reading runs over: `envelope(tool over t in (a, b))`
  what its boundary leaves (§6.15), `meshing(f1, f2 over t in (a, b))` the contact as the first
  flank's phase runs (§6.15.4) — each with `under:` and `seen_from:` beside it. **[0.199]** In a
  relation's parentheses it is the existential (§6.21): `some t in (a, b): p in tool at(under: m, seen_from: g) t` holds where the point is in the tool at some roll of the interval, so `solid({ p
  | some t in (a, b): p in tool at(under: m) t })` is the solid `tool` sweeps (§6.9; through 0.198
  `sweep(tool over t in (a, b), under: m)`), and with no `over` at all, `solid({ p | some t: p in tool at(under:
  m) t })`, the sweep over the roll during which `tool` meets the bodies it is cut from (§6.9;
  through 0.198 `sweep(tool, through: body)`). **`over t`** with no interval names a parameter
  declared beside it (`param t: Angle over (a, b)`, §6.3) and reads its interval: a parameter of
  another type, or a name nothing declares there, is **E103**. The same word is a face family's (`solid({ p | p coincident(over
  s) Station(g).f })`, §6.9) and a traced curve's (`trace(leg.toe over theta in (a, b))`, §6.5).

A sweep and an envelope are unions over the interval, so they read the path alone: the same interval
reparametrised sweeps the same set. A meshing, a rate and a reading at an instant read the roll
itself, so the timing between frames is theirs. The spellings these replace are refused, each naming
its replacement: **[0.199]** `sweep(…)` (**E001**, naming the set it sweeps), `solid(tool, at: θ)`,
`solid(tool, under: m, from: a, to: b)` and `solid(tool, under: m, through: body)` (and over a solid
that rides, `from:`/`to:` and `through:` in a `solid`'s brackets, **E080**), `n := base carried(at:
τ)`, `X coincident(at: τ) x`, an envelope's and a meshing's `from:`/`to:`, `solid(I(…).f over s in
(a, b))` and a curve written bare, `k := leg.toe over theta in (a, b)`.

**[0.141] A joint's value.** A jointed frame has a value, stated beside its other numbers,
`fix(value == v) f` (issue #391, stage 3), and **[0.332]** it is how far the joint has moved from
where it is drawn: the **angle turned** of a joint that turns, a screw included, whose travel is its
advance by that angle (`advance · v / 360°`), and the **length gone** of a slide. Through 0.331 it
was the instant of the roll the joint stood at, turned by the ratio and risen by the advance, so it
was the angle turned only at ratio 1. A frame stating none stands at rest, `0`. `v` is a dimension
of that type (**E103** otherwise), worked out where it is written: over a face family's running number it is read again at
every station (§6.9), and a free name in it is an unknown the solve finds; **[0.142]** over a declared parameter
(`param t: … over (a, b)`, §6.3) it holds for every value of it, so what is drawn in the frame is a
trajectory, followed along `t` (through 0.141, **E103**). It holds no number of the frame's own and
is drawn nowhere.

```
screw := frame
screw screws(pitch) base.normal
fix(value == 360deg * turns * s) screw
n := base at screw// `base` where the screw's value puts it
```

**`NAME := x in f`** is `x` drawn in the jointed frame `f`, where `f`'s value puts it — the
reading `x at(under: f) τ` whose instant is the frame's value rather than the statement's, and it
makes what `x` is, as `x at τ` does: a frame carried whole, a solid placed, a point held. `x` is
carried from where it is drawn, whatever it rides on, and what the reading makes rides on nothing.
A value is a jointed frame's (**E080** otherwise) and is stated once (**E040**). **[0.332]** It
says the whole of the movement, so it is stated beside no other statement of it: beside a ratio
other than 1 or beside a slide's advance it is **E040**, and so is an Angle for a slide, each naming
what to leave out and what the value would then be. The joint's words leave the number out, `f turns
l`, `f spins o`, `f slides l`. A frame with a
value rides on no frame, and no frame rides on it (**E080**, naming `n := base in f`) **[0.207]** but
one declared in its block, which is drawn there (below).
`p := point in P` remains a point's membership: `in` after a kind is the plane it is drawn in.

**[0.332] A joint's value, read** (issue #398, D). `a.value` in a dimension is the value of the
joint `a`: an Angle for one that turns, a Length for a slide, in a joint's own value or in any other
dimension, so one joint follows another by a relation between the two and by no word for it:

```
a := frame
a turns l
fix(value == 40deg) a
b := frame
b turns m
fix(value == -0.5 * a.value) b                 // half as far, the other way
rack := frame
rack slides path
fix(value == r * a.value / 1rad) rack          // the arc rolled off a wheel of radius `r`
```

Joints whose values read one another are a system and no order: `fix(value == 30deg - b.value / 2)
a` with `fix(value == a.value / 2) b` holds `a` at 24° and `b` at 12°. The system is linear in the
values it ties; one that is not, or that settles none of them (`a` at `b`'s value and `b` at `a`'s),
is **E103**. A joint stating no value is read at the roll asked, where its ratio and its advance put
it: `0` where the drawing stands, and as the roll runs `b` above turns `-0.5` times `a`'s own ratio,
which is what `ratio:` says of a train. A joint that moves with the roll in proportion to nothing —
a slide stated outright, a value that reads another's through a sine — has a place and no rate, so
it is read where it stands, `x at f`, and over the roll is **E040**. A value over a declared
parameter reads joints over the same one, stated: one that states none stands at rest and is
**E103**. A frame along a path has no value to read, and an unknown ratio or advance none that is
settled (**E080**).

**[0.145] Drawn in a frame with a value.** What a jointed frame with a value draws in its `in`
block stands where the value puts it (through 0.144, **E080**): each plane the block draws in is
read as that plane drawn in the frame, `P in f`, and so is every reference to it a relation of the
block writes — the block is the drawing at rest, carried whole by the frame's joint at its value,
read again wherever the value is (a station of a family). What it declares rides on nothing more.
A declaration drawn in the valued frame and in no plane of it is **E080** (a value carries a
plane); through 0.206 a frame declared in the block rode on the valued frame and was **E080** too.
So the helix of issue #391 is written as it is drawn:

```
param s: Scalar over (0, 1)
screw := frame
screw screws(pitch) std.top.normal
fix(value == 360deg * turns * s) screw
in screw {
  in std.front {                        // the front plane as the screw carries it
    c := point
    c on_u(d: r) std.front
  }
  sq := std.shapes.CenteredRectangle(c, w: size, h: size) in std.front
  sec := face(sq.loop)
}
thread := solid({ p | some s: p in sec at s })   // §6.9: the drawing's face as `s` runs
```

**[0.207] A frame declared in a valued frame's block** (issue #823) is drawn there as the rest of
the block is, and rides on the valued frame no more: its joint turns about its axis where the
relations hold it — held to what the block draws, where the value puts that — and what its own
block draws is drawn in the planes of that block as the outer frame's value carries them, and
rides on it. Where it has a value too, each such plane is read as drawn in the outer frame and then
in it, `(P in carrier) in planet`: carried, then turned about the carried axis, which is turning
about the axis at rest and then carrying — the outer frame's turn and then the inner's, as riding
at a roll composes them. So an epicyclic train scrubbed by one parameter is drawn as it is built,
each planet in its carrier's block on the carrier's pin:

```
param t: Angle over (0deg, 360deg)
in (carrier := frame) {
  in std.top {
    pin := point
    pin coords(du: 20mm, dv: 0mm) std.top
  }
  in (planet := frame) {
    in std.top {
      c := point
      c coords(du: 20mm, dv: 0mm) std.top
      rim := circle(center: c)
      radius(5mm) rim
    }
    planet_body := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
  }
}
carrier spins(1) o
planet spins pin
fix(value == t) carrier
fix(value == -3 * carrier.value) planet
```

What is not drawn (a solid, a face, an instance making one) declared in the inner frame's block and
in no plane rides on the inner frame alone. A statement drawn in two valued frames the inner of
which is declared outside the outer one's block is **E080**: that frame's axis is not carried by the
outer one; so is one drawn in the inner frame's block outside the outer one's, which its value would
not carry. A plane so carried is named in what is said of it as the source reads it, `std.top in
carrier`.

**[0.400] An instance called in the block is carried whole**, wherever in it: in a `repeat` or a
`when`, in one valued frame's block or in several. Every plane it is handed, by position, by label
or in a group, is read as the frames' values carry it, whether or not the block draws in that plane,
and so is the `std` its body reads (§5) and each datum a relation of the block holds what it makes
to. What is no plane and is drawn outside the block, a point, a line or a face, is read where it
stands. A `ring` in the block turns about a point as it is carried, and about a plane's axis is
**E080**, a ring's axis being held where it stands; so is a group with a plane in it that a definition
was given and hands on whole.

**[0.145] A frame along a path.** A frame's joint may be held **along a path** — a line, an arc, a
spline in a plane or over points in space, a curve traced in space — rather than about a line: `g
coincident f.axis` beside `fix(ratio == ρ, advance == 0mm) f`. The frame then stands where the
path's parameter `u` puts it (a line's and an arc's fraction of its run, a spline's parameter, a
traced curve's formal): square to the path's tangent there, turned as the path makes it from where
the frame is drawn, its **home** — the parameter where its origin stands on the path. `ρ` is how
much of the path's torsion it turns with: 0, the **rotation-minimising** frame, whose axes square to
the tangent turn only as the tangent does (`On`'s and `Minimal`'s, §6.9), and 1, the path's **own
frame**, its `u` toward the centre of curvature (`Frenet`'s); any other is **E080**, as is an
advance. The standard library's `std.stations.Along(g, up: u, home: h)` and
`std.stations.AlongFrenet(g, home: h)` make the frame `f`, state it and draw it at its home. Its
pose is read off the path after the solve, as a motion is (`x ↦ R(u) (x − c(h)) + c(u)`, `R(u)` the
turn from the frame at the home to the one at `u`): a face drawn in it and swept as a declared
parameter runs, `solid({ p | some s: p in sec at s })` (§6.9), stands at every station where the
frame does, `s` the path's parameter, and a frame drawn off its path is refused once the drawing has
solved (**E080**). A relation the solve holds reads no frame along a path (**E080**): draw in it,
and sweep what is drawn. **[0.342]** A solid under such a frame is read at an angle, a radian for
each unit of `u` (`some t in (0rad, 1rad)`, `x at(under: f) 0.5rad`), and a number other than 0
written there with no unit is **E103**; **[0.352]** or it is swept over `u` itself, declared: `param
s: Scalar over (0, 1)` and `solid({ p | some s: p in tool at(under: al.f) s })`. Under any other
motion the roll is an angle (**E103**).

**[0.351] A chain as a frame's path.** A named open chain of lines and arcs (`route := line(a, b) ->
tangent bend`) is such a path too. Its number runs from 0 to how many links it has, link `k` while it
is in `(k, k + 1)` and the fraction of that link past `k`, as a station runs along one (§6.9); a home
is a place on it, one past its ends **E080**. The frame slides along each line and turns about each
arc's axis, the rotation-minimising frame. Links that meet at an angle would stand it two ways where
they meet, and are **E080** naming them and the place, once the drawing has solved; so is a closed
chain, and `AlongFrenet` along a chain, a line having no centre of curvature. A line given to
`std.stations.Along` as its path is run along as any path is, though a line is a turn's axis where a
joint is held about it.

**[0.143] A drive.** A value that reads a declared parameter (`param t: Angle over (a, b)`, §6.3)
*drives* its frame by it: the value is the frame's **law**, any expression of the parameter — a
cam's lift, a dwell, a value linear in `t` — and the frame stands where its joint carries it at the
law's value for every value of the parameter. What is drawn in the frame (`x in f`) stands there at
the instant the drawing is held at, followed along `t` (§6.3). A reading of the frame's motion over
the roll — a solid swept (`solid({ p | some t: p in tool at(under: f, seen_from: g) t })`), placed
(`tool at(under: f) θ`) or rolled through a body, an envelope in space — reads the roll as that
parameter (one clock): at the roll `θ` the joint stands at the law's value of `θ`, not at `θ`
itself, so a value of `t` alone is the frame undriven. A value reads one parameter (**E103** naming
both otherwise), and a frame driven by a parameter of another type than `Angle` is followed but not
read over the roll (**E080**). **[0.156]** A point carried by the frame's motion at a roll (`X
coincident x at(under: f) τ`, or `X coincident(under: f, t == τ) x`) is held where the joint stands
at the law's value of `τ`, seen from another frame as any carried point is, and a rate of it reads
the law's rate: the law is a constant of the relation, read over the numbers it names where they are
stated, so a law naming a number the drawing does not state (an unknown) is **E080**. A roll the
relation owns may be left to the solve, which finds the instant a condition holds through the law
(through 0.155 such a point, and its rate, was **E080**). **[0.158]** An envelope in space generated
under a drive (§6.15) is held to as any envelope in space, the joint standing at the law's value of
the roll where the source touches its envelope; the law reads the numbers it names where they are
stated, as a carried point's (through 0.157, **E061**). A meshing read on a drive is **E061**; draw
in the frame instead. **[0.155]** A profile in the plane generated under it (§6.15.1) is a curve as
any other, its joint standing at the law's value of the roll: the law is a constant of the curve,
read over the numbers it names where they are stated, and a relation holds to the profile as to one
cut at a constant rate (through 0.154, **E080**). At a corner of the law (`abs`, `min`, `max`) each
profile reads it on the side of the corner its own interval runs over, so the two halves of a
uniform rise and fall part where the law turns. A value is a constant twist where it is affine in
what it runs over as it is written — never by how it samples.

```
param t: Angle over (0deg, 360deg)
cam := frame
cam spins(1) o
follower := frame
follower slides stem
fix(value == 5mm * (1 - cos(t))) follower               // the cam's law: its rise
roller := r0 at follower// at its rise where t is held
groove := solid({ p | some t: p in ball at(under: follower, seen_from: cam) t })   // not the cam's
```

**[0.150] A frame the drawing moves.** A frame with axes and no joint, placed by
relations on geometry the drawing moves as a declared parameter runs — a frame on a linkage's
coupler, `coupler := std.Turned(b, c) in std.front` — is a motion over that parameter: read over
the roll it stands where the drawing followed along the parameter (§6.3) puts it, the roll being
the parameter (one clock, as for a drive), and it carries what it reads from where the frame now
stands, `x ↦ R(t) (x − o) + c(t)`, `R(t)` the turn from the frame now to the frame at `t`, `o` its
origin now and `c(t)` its origin at `t`. The frame is read so by a reading over a declared
parameter — `solid({ p | some t: p in tool at(under: coupler.axes) t })`, `envelope(k over t, under:
coupler.axes)`
in the plane (§6.15.1) and in space, `seen_from:` on either — and by a placement at an instant,
`tool at(under: coupler.axes) 90deg`, where the document declares one parameter; anywhere else
such a frame stands still, as through 0.149 every frame with no joint did. Between the stations of
the march the frame is fitted, and a reading past what the march reached (a singular instant) is
refused. A frame with no axes has no pose to move. The parameter is an `Angle` (**E080**
otherwise: the roll is one). **[0.335]** A point such a frame carries is held to as one a joint
carries is: `y := x at(under: coupler.axes) 90deg`, `y coincident(under: coupler.axes, t == 90deg) x`,
at an instant stated, written over an unknown or left to the solve, and a frame read at one
(`n := std.front at(under: coupler.axes) 90deg`); a number of the drawing that does not run may solve
through it, as through a trace (§6.5). An instant stated outside the parameter's interval is
**E080**, as a placement's is, and where what moves is more than such a body reads it is **E061**.
**[0.348]** It is read `seen_from:` another frame that moves, by a joint or by the drawing. **A frame
riding on such a frame** — declared in its `in` block, a joint or none — is carried by it as by a
jointed one (§6.15): a joint turns about its axis where that stands now, and what it carries goes on as
the drawing moves the frame, `C(t)·J(t)`; of several frames the drawing moves, one within another, the
innermost carries, since the drawing already says where it is. What two frames both ride on is no
part of how one sees the other. An instant read by more than one motion is a number stated: left to
the solve, or written over an unknown, it is **E080**; and so is an envelope in space, a prism's side
or a meshing the solve holds under a frame riding so (through 0.347 the frame it rode on was read as
standing still). A
relation held to a profile generated under such a frame is refused naming why — it is read after the
solve, drawn and swept, and a profile under one that leaves its plane is **E080**.

```
param t: Angle over (0deg, 360deg)
in std.front { … the four-bar; m the coupler's midpoint; ball a unit ball about m … }
coupler := std.Turned(b, c) in std.front                 // a frame on the coupler
groove := solid({ p | some t: p in ball at(under: coupler.axes) t })   // the tube about its path
in std.front { roller := circle(center: m); radius(3mm) roller }
cut := envelope(roller over t, under: coupler.axes)      // what the roller clears
```

### 6.15 Generated envelopes

```
flank := envelope(crown_flank over t in (-35deg, 35deg), under: crown, seen_from: blank)
```

An `envelope` is the implicit locus of a named `surface` under a named `motion` where the
moving surface normal has zero component along its relative velocity:

```
F(u, v, roll) = normal(u, v, roll) · velocity(u, v, roll) = 0
```

The source parameters `u` and `v` remain in `[0,1]`. **[0.140]** `over t in (a, b)` after the
surface is required: bound Angles specifying a finite increasing interval of the shared motion
parameter (or `over t`, a declared parameter's, §6.14). They are part of the geometric domain,
not solver seeds. The interval is evaluated in radians;
`F` has units of length per radian. Argument labels `surface:` and `motion:` are accepted,
with `under:` an alias for `motion:`. The `surface` and `motion` fields alias the dependencies.

The declaration does not allocate coordinates or planar solver equations. It is an implicit
surface, potentially with disconnected branches, singularities or no regular envelope.
Evaluation of a trial `[u,v,roll]` returns its transformed position, oriented source normal,
velocity and `F`. A trial with nonzero `F` MUST NOT be reported as a point on the envelope.
The source normal orientation does not designate which side contains solid material.

A local intersection adds two section equations and solves them together with `F = 0`.
Numerical search bounds must lie within the declared domain. Equal bounds hold a parameter
exactly; the remaining free Jacobian columns must have full rank, and every original
residual must meet its tolerance. A search step may be limited to a domain boundary, but a
boundary point that fails an equation MUST NOT be accepted. A converged local intersection
does not establish uniqueness, global regularity, a material side, or solid closure.

Two named analytic boundary patches may supply the section equations. Supporting equations
can guide the iteration, but the result MUST meet the finite-patch incidence tolerance for
each boundary as well. A point on a continued cone or sphere outside its declared edge or
sweep interval MUST NOT be accepted merely because those supporting equations vanish.

`envelope` component formals, forward dependency paths, privacy, semantic tags, and
copy/delete dependencies follow ordinary component rules. A solved evaluator is a snapshot
and must be read again after the source geometry changes. Envelopes are not drawing glyphs
or completed solids. Closed solids assembled from bounded surfaces remain under development; the
patches, seams, corners, edges and face boundaries that check one are Rust API (§6.16–§6.20).

#### 6.15.1 Envelopes in the plane **[0.37]**

```
blank := frame
blank spins(1) o
rack := frame
rack slides(2 * pi * 30) slide
flank := envelope(rack_flank over t in (-25deg, 25deg), under: rack, seen_from: blank)
profile := envelope(roller over t in (0deg, 360deg), under: follower_on_cam, side: near)
```

The same word over a **tool of the sheet** — a point, line, circle, arc, a spline **[0.315]**, a curve
from a computed point, a traced curve **[0.346]**, or a profile itself generated by a point, line, circle or arc — and a planar motion (built from turns about points and slides, either seen from another)
is a **curve of the drawing**, not a spatial envelope: the profile the tool cuts in the moving
frame, as the roll runs over `[from, to]`. It is a curve like any other (§6.5): it is drawn, and
`p in f`, `f tangent l` and `f curvature k` hold against it, each owning the roll at its contact
(`hint(t: …)`, degrees). The tool is drawn where it stands at roll 0. At roll `t` its point `T(s)`
stands at `X(s, t) = M(t)·T(s)`, and the cutting point is where `F(s, t) = X_s × X_t = 0`: the
tool's tangent runs along the velocity of the material under it, which in the plane says the
tool's normal there passes through the instant centre (the law of gearing). A point tool has no
`s`: its envelope is its path.

**What it is written over is solved for.** The tool's coordinates and the motion's — its turns'
centres, its slides' lines — are columns of the curve, so a contact on a generated profile moves
the tool and the motion to suit: a rack's pressure angle chosen so its cut passes a point, a
cam's roller placed so the profile it cuts bends at a stated radius. The joints' ratios and advances
are numbers of the curve; **[0.155]** a joint driven by its frame's value (§6.14) stands at the
law's value of the roll, the law a constant of the curve. A rotation about a line in space, a free curve, and a generated tool
whose own tool is not a point, line, circle or arc are errors here (**E080**).

**A spline cuts [0.315]**, its control points columns of the profile. One that comes back to where it
started, by its control points and knots, is cut with all the way round: its seam is no end. Past an
open one's end there is no tool, so a roll whose cut would stand there cuts nothing. A knot written
three times or more inside its interval is a corner and **E080**: cut with the spline either side of
it, and with the point. A profile reads at most 127 coordinates, its tool's and its motion's
together (sixty control points under one or two motions); more is **E080**. A curve from a computed
point still reads sixteen numbers itself (§6.5).

**A traced curve cuts [0.346]**: a component's point as a number of it runs, `trace(leg.m over u in
(0deg, 360deg))`, or a point of the drawing followed along a declared parameter, `trace(m over u)`. The
profile's columns are the curve's own — the points it is written over, and the numbers left unknown
(`leg.reach`) — so a contact on what a linkage's coupler curve cuts solves the linkage. The path is the
one drawn, on the branch it is drawn on, wherever its linkage stands. A followed point that a relation
could not be held to (§6.5) cannot cut either, and is **E080** saying why.

**Exact orders.** `C`, `C'` and `C''` are exact: the root `s` and the cut are read in truncated
Taylor arithmetic along the roll, each order of `s` one division by `F_s`. A point, line, circle or
arc is exact at every order, so a profile it cuts is exact to `C'''` too — and so a profile that
profile cuts in its turn (a rack-cut tooth cutting its mate) is exact to `C''`, its tool read as
its Taylor series. An implementation MAY take a `C'''` it cannot read exactly, and the gradients
along the columns, by difference: they enter only a Jacobian, never a residual.

**Which cut.** A line cuts once. A circle or arc cuts twice, on the line from its centre through
the instant centre: `side: near` (the default) takes the point nearer the instant centre, `side:
far` the farther; any other word is **E080**. A curve tool may cut in several places: the roots at
`from:` are found over the tool's interval, `side` picks among them by their distance from the
instant centre, and the choice is carried to every other roll by continuity. A root where the
tool stands still (the point a turn is about) is no cut **[0.40]**. A generated profile
over whole turns that comes back is closed (§6.5) **[0.40]**, and stands alone in a face (§6.8).

---


#### 6.15.2 A prism's side generating in its view **[0.38]**

```
side := surface(rack_tooth, edge: rack_flank)
flank := envelope(side over t in (-30deg, 30deg), under: rack, seen_from: blank)
p := point in cut
p in flank
```

`surface(S, edge: e)` names a side of a prism `S` (**[0.199]** `std.solids.Prism`) as it
names a revolution's: `e` a line or arc of the face, the side what `e` sweeps along the view's
normal. A prism's side carries no angular bounds (**E080**). Under a motion that keeps the prism's
view — its turns about points of that view, its slides along lines of it — every section of the
side moves alike, so what it generates is the planar envelope of `e` (§6.15.1) extruded square to
the view: a surface that depends only on geometry the drawing solves. The envelope of such a side
is therefore **built with the drawing**, before any relation: it is the curve `envelope(e, under:
m, …)` would be, standing for the surface. Every point the curve is written over — the edge's and
the motion's — is drawn in one view, and that view is constant (**[0.42]** a plane the solve
places is **E080**).

`p in flank` holds a point drawn in **any** view to the surface: its lift, read into the prism's
view and put on that view's sheet, lies on the curve at the contact's roll — two rows against the
roll it owns (`hint(t: …)`, degrees), the one equation a point on a surface is worth. The rows are
the planar contact's, with the point's place for its coordinates, so the tool's and the motion's
geometry are columns as in §6.15.1. A side under any other motion is the spatial envelope of §6.15,
read after the solve — and held to by it (§6.15.3).

#### 6.15.3 Envelopes in space the solve sees **[0.90]**

```
flank := std.sets.Cone(spine, half: hint(20deg))
pinion_flank := envelope(boundary(flank) over t in (-30deg, 30deg), under: gear_turn, seen_from: pinion_turn)
M in pinion_flank
pinion_flank perpendicular(at: M) normal
pinion_flank tangent(at: M) along
pinion_flank tangent(at: M) P
pinion_flank curvature(at: M) profile
```

An envelope in space is **held to by the solve** where it knows the source before any relation:
a **set** — a cone (`std.sets.Cone`, and `std.sets.ConeThrough` with its lean stated), a cylinder
(`std.sets.Cylinder`) or a plane (`std.sets.HalfSpace`'s face, a distance along a line from a point,
**[0.104]**), the operand of `envelope` read as what its body states at its point (§6.21) —
or a **named side of a revolution** turned from a line, an arc or a circle (`surface(rev, e)`),
under a motion built of turns about lines (a turn about a point of a view is the turn about the
line through it square to the view, **[0.158]**), screws and slides along lines, a joint among them
driven by a law of the roll or not (§6.14), seen from any frame. Its
numbers — the source's axis and edge, a cone's half or a cylinder's radius where that is an
unknown of the drawing (`half: hint(20deg)`), and every axis the motion turns about or slides
along — are columns of every relation holding something to it, so what makes the source solves
from what the envelope is held to: a cutter's lean from a contact a designer states.

- `p in flank`: a point in space, drawn in any view. The relation owns a **place** `[u,
  v, t]` — along the source's meridian, round its axis (on a plane, two lengths along two
  directions in it), and the motion's roll, in degrees **[0.326]** — where the moving
  source is at `p` and `F = 0` (§6.15): four rows against three unknowns, the one equation a point
  on a surface is worth. It starts where the envelope passes nearest `p`.
- `flank tangent(at: p) l`, `l` a line or an axis: `l` runs in the envelope's tangent plane at
  `p`, one row.
- `flank perpendicular(at: p) l`: `l` runs along its normal at `p`, the common normal of a mesh;
  two rows.
- `flank tangent(at: p) P`, `P` a plane: `P`'s normal runs along the envelope's at `p`; two rows.
  Where `P` stands is `p in P`'s to say.
- `flank curvature(at: p) k`, `k` a circle or an arc drawn in a plane through `p`: `k` is the
  **osculating circle of the envelope's section by its plane** at `p` — its centre at `x + (n −
  (n·m)m)/κₙ` (Meusnier), `κₙ` the normal curvature along the section's tangent `m × n` and `m`
  the plane's normal, and its radius the distance from `p`; three rows. The envelope's normal at
  a point is the moving source's there, so its shape operator is read off the source and the
  motion, with no second solve. `p` in `k`'s plane is the drawing's to state.

The four with `at:` read the place of the `coincident` holding `p` on the envelope, as a tangent
at a point of a curve reads its contact's (§9.2, **[0.79]**); one with none is **E040**, naming
the statement it wants. `at:` names a point after `perpendicular` and `curvature` as after
`tangent`. The other operand may be written first: `l tangent(at: p) flank` is the same statement.

A root is local, as a planar contact's is: the place starts where the envelope passes nearest
the point and follows the solve; the roll is not held within the interval `over` states, which bounds the
after-the-solve evaluation, and `p in(t in (a, b)) flank` holds it within one (§6.21,
**[0.326]**); and a place where the source's normal has no direction (a cone's
apex) is degenerate, as a cone whose spine has no length is. A source the solve cannot read — a
sphere, a region, an offset, a lean or a radius that is no number times one unknown plus a
number (`std.sets.ConeThrough`'s `abs(lean)` over an unknown lean) — leaves the envelope evaluated
after the solve where it is a revolution's side, and a relation holding something to it is
refused naming why (**E061**); a set the body reads as no cone, cylinder or plane is **E040**
where it is applied. A set's envelope has no chart after the solve: it is only held to.

A plane's envelope under a slide along its own normal relative to a turn is an **involute
helicoid** (**[0.104]**): the rack of Phillips' spatial involute gearing, each member's flank the
plane square to the line of action sliding along it as fast as the members move along it, seen
from the member (`spiral_bevel/phillips.sv`).

```
pinion_flank := envelope(gear_flank over t in (-60deg, 60deg), under: gear_turn, seen_from: pinion_turn)
pinion_flank regular(by: gear_tooth) pinion_blank          // no undercut
pinion_flank regular(>= 0.3, by: gear_tooth) pinion_blank  // and a margin from it
```

**[0.115]** A generated flank is **regular within its blank**. Where a tool point touches the flank
at the roll `t` that solves `g = 0`, the map from the tool point to the point it generates scales
the tool's area by the **area factor** `A = (g_t − α g_u − β g_v) / g_t`, with `∂X/∂t = α ∂X/∂u +
β ∂X/∂v` on the envelope. `A` is 1 where the two surfaces roll without sliding, nothing where the
flank folds (undercut, the tool point's contact running back on itself), and below nothing past
the fold. `flank regular(by: tool) blank` reads its **least** value over the part of the
flank the tool cuts in the blank: tool points on `tool`'s face whose contacts in the roll interval
lie inside `blank`. The flank is a held envelope of a cone or a cylinder set that is a face of
`tool`. `tool` and `blank` are region solids (`solid(R)`, §6.21), read by their terms as drawn:
the tool's at the source's own point, the blank's at the point generated. The tool's term the
source lies on is the face itself, and a round of that face (`std.rounds.Rounded`) ends the face at
its tangent line. The least value is found by search, so it is the least found, not a bound proved.
With no number the statement is a bound, `>= 0`: no fold. `regular(>= m, …)` is a margin from
one. Both are verdicts with no root to choose, so a solve breaking one is `BOUND_BROKEN` and
nothing is steered across it (§9.6). `regular(m, …)`, the number stated outright, is an equation:
one row that solves a number of the drawing the flank reads (a cutter's pressure angle) at
which the margin binds. **[0.215]** The number may read an unknown (`regular(least, …)`, `least`
a formal left out or an input with no value, §6.3): two flanks held to one unknown are held to
each other, so the settings they read are found where neither is nearer its fold. **[0.245]**
Through 0.244 `within` stood between the word and the blank; it is refused, naming this spelling. A
flank of no set, a source that is no face of `tool`, a face grown off the source, a solid that is no region, or a term the solve cannot read (a blank's measured term) is
**E061**, naming why.
The envelope of the whole source is not enough. It runs past the tool's tip and folds there,
inside the blank, whatever the design, so the tool says where the flank is cut.

#### 6.15.4 The meshing of two flanks **[0.94]**

```
contact := meshing(pinion_flank, gear_flank over t in (-15deg, 15deg), under: gear_turn,
                   seen_from: pinion_turn)
Q in(t == 0deg) contact
R in(t == 10deg, lag == 0.01) contact
```

`meshing` is tooth contact analysis, a locus. Its first flank turns with the reading's observer
(`seen_from:`, the pinion's frame) and its second with its source (`under:`, the gear's): the
motion the pair runs at, which must be seen from a frame that moves (**E080** otherwise). A flank is an envelope in space the solve holds to
(§6.15.3) — **generated** — or what such an envelope reads as its source, a cone, a cylinder or
a plane set or a named side of a revolution, standing still in its member — **formed** — or a
surface traced in space over two formals (§6.5), the flank as its member sees it — **traced**
(**[0.109]**), its place `[u, s]` and its roll held at none; anything
else is
**E080**. At each **phase** of the pinion, its roll, the contact is where the two flanks share a
point and a normal with the gear turned to the ratio's roll plus a **lag**: the transmission error
as a roll of the mesh (the gear's own angle is off by its ratio times it). A conjugate pair touches
with no lag, along a line; a pair that is not touches at a point, the gear behind or ahead.

`p in contact` holds a point to the **path of contact**, in the fixed frame. It owns the
phase `t` and the lag `lag`, in degrees as a curve's parameter over an angle is (§6.5), and a place
`[u, v, t]` on each flank as a point on an envelope owns one (a formed flank's roll held at none):
eight unknowns against ten rows — the point where the pinion's flank is at the phase, the two
flanks' point and normal shared, and each flank's own row — so the point is on a curve in space.
Either number may be pinned: `t == 0deg` says at which phase, and `lag == δ` states the
transmission error there. Both flanks' sources and motions and the mesh's axes are columns, so a
number that makes a flank, or the phase, solves from what is stated. Where the two touch along a
line the rows lose a rank and the point is free along it. A root is local: the place starts where
the flanks pass nearest `p` at its phase, with no lag, and is sought again when the solve comes to
it, the flanks where the relations before it have placed them; a pair a little off conjugate,
which the rows hold weakly along its bearing, is found only from near its contact.

```
n := point hint((0, 58, 0))
common := line(Q, n)
contact perpendicular(at: Q) common
p := point hint((10, 48, 0))
along := line(Q, p)
contact tangent(at: Q) along
along angle(2deg) std.x
```

**[0.112]** At a point held to the contact, a line or an axis `perpendicular` to it runs along the
**common normal** of the two flanks there, and one `tangent` to it along the **path of contact**:
the contact point's derivative along the phase — **[0.130]** its rate, `rate(Q over t) parallel
along`, the same statement (§6.5). Each reads the phase, the lag and the places of the
contact holding its point — at whatever phase that contact is, not only where the pair is drawn —
and states two rows, so a number a flank is made from, or the point's phase where nothing pins it,
solves from an angle stated of either. The path is the motion of the contact in the fixed frame, not
the bearing: a pair whose contact stands still on the gear's flank has a path all the same, the
gear's turn carrying it. Where the flanks touch along a line the path has no direction, and a line
along it does not hold. Either is refused at a point no contact holds on the meshing, naming the
statement it wants (**E040**), and may be written either way round (`along tangent(at: Q)
contact`).

```
contact := meshing(pinion_flank, gear_flank over t in (-15deg, 15deg), under: gear_turn,
                   seen_from: pinion_turn,
                   ease: M, along: lengthwise, profile: 0.002 / 1mm, lengthwise: kl / 1mm)
```

**[0.114]** A meshing's first flank may be **eased**: relieved along its normal by
`½ κₗ s² + ½ κₚ r²`, where `s` is how far its point stands from the point `ease:` along the line
`along:` and `r` how far across it, both in the flank's own member as drawn — a parabola about the
point, its curvature `lengthwise:` along the line and `profile:` across it (on the flank near the
point, its profile). The relief runs along the flank's normal as the solve reads its source
(`∂u × ∂v`: for a cone, toward its axis), so a negative curvature relieves the other way. Each
curvature is a number per length, stated, or a number times one unknown of the drawing and a
number, which then solves from what is stated of the contact (**E080** otherwise, and where
`ease:` names no point or `along:` no line). The four are written together or not at all. A
conjugate pair touches along a line; eased, it touches at the point where the pair is drawn — the
relief and its slope nothing there — and elsewhere at a point, the gear turned by the lag that
closes the relief: so the transmission error and the bearing are the designer's, and a lag stated
of a point held to the contact solves a curvature (lags at two phases, both). A flank traced in space is not eased (**E080**).

After the solve the contact is **traced** over the interval `over` states, walked out phase by phase from the
first point held to it: the lag over the phase is the transmission error, the contact's places the
**path of contact** and, on each flank in its own member, the **bearing**. `solventc` says of each
meshing whether it is a point or a line contact, the transmission error's range and how long the
path of contact is; `--json` gives each phase.

### 6.16–6.20 *(retired)* **[0.120]**

Through 0.119 these sections declared trimmed spatial patches (`patch`), shared spatial seams
(`seam`), spatial vertices (`vertex`), finite spatial edges (`edge(…, along:)`) and spatial face
boundaries (`face(…, on:)`). Each was a certification object: it added no unknown, no solve row
read it, and nothing exported from it. They are no longer words of the language. Each is a Rust
type made of its parts — `patch::TrimmedPatch`, `seam::{EnvelopeSeam, BoundarySeam,
SurfaceSeam}`, `vertex::{BoundaryVertex, JunctionVertex}`, `edge::SpatialEdge` and
`spatial_face::SpatialFaceBoundary` — over the surfaces and envelopes a drawing names (§6.13,
§6.15), and its tolerance and identity rules are the implementation's contract
(`docs/contract/analytic.md`). The section numbers are kept so that §6.21 onward keep theirs.

### 6.21 Sets **[0.49]**

```sv
ball := { p | p distance(<= 12mm) c }

component Cylinder(about: line, r: Length) := { p | p distance(<= r) about }

component Cone(about: line, half: Angle) := { p |
  construction g := line(about.p1, p)
  about angle(<= half) g
}

shaft := std.sets.Cylinder(ax, r: 8mm)
q in ball
l tangent boundary(shaft)
```

**[0.205] Sets in the notation of sets.** A point is put in a set by `p in S`, which states the
set's body at `p` **as written** — a region's bounds kept, a surface's equalities kept — and out of
a set with an inside by `p not in S`; no number of a set is read as a bound unless the set states
it so (`std.sets.Ball(c, r)` is `{ p | p distance(<= r) c }`, its surface `std.sets.Sphere(c, r)`).
`boundary(S)` is the set's boundary: of a set of one bound, that bound made an equality; of a
solid, its surface; of a face's material side `a.side`, the surface the face lies on (a face `a`
named bare is the face itself, `p in a`). A tangency, an envelope and a meshing read a surface,
so they read a region's `boundary(…)`. In a set's body, `p in A or p not in B` is the union of what
each says, read as the outside of where every one fails. **[0.254]** A quantifier's
name is one nothing in scope has, or `some t` ranges over a declared `param t`: it hides nothing
(**E001** at the name). The existential over a running number is
`some t in (a, b): p in X at(under: m, seen_from: g) t` — `X` a solid or a face, read at some
value of the interval written (closed, `(a, b)`: `[a, b]` is a list), of the declared `param t`'s
interval where `t` names one, or at any roll, bounded by what the solid is cut from, where it names
none — and `some h: p in F at(along: n) h`, the face `F` slid along its normal, is the prism
through it (`not some …` what is not in it). The distance from a set is the ordinary one, nothing
inside it: `p distance(d) S` is outside a region at `d`, and the distance from what is not in it is
`p distance(d) { q | q not in S }`; a distance from a set with no inside is refused, having a root
either side, but for a developable sheet's band, which says its side (§6.9). `every t in …: …` is
reserved. **[0.212] Some points of sets.** In a set's body, `some q in A, r in B: p in X` is the
points `p` that some point `q` of the set `A` and some `r` of `B` put in `X` — a projection, each
bound point ranging over its set as the running number of a sweep ranges over its interval. Read
where `X` is the segment between them (`std.sets.Segment(q, r)`, either end a point of the drawing
instead) — **the join** of the sets, of convex sets their hull: `{ p | some q in Segment(a, b), r
in Segment(c, d): p in Segment(q, r) }` is the tetrahedron on `a`, `b`, `c`, `d`, and `{ p | some
q in base: p in Segment(apex, q) }` the pyramid on a face — or where it is a ball about one bound
point (`p distance(<= d) q`), the set grown. A join is read where each set it is of is the hull of
finitely many points — a point, a segment, a convex polygon drawn as a face, a solid of planes
meeting in convex edges, or another join — and
built exactly as their hull; anything else a `some` puts its point in is refused by name, and a
`some` whose set's point is a drawn one rather than a solid's is refused. One `some` binds every
point its relation reads, and runs on past a line break after a binder's `,` or its `:`. **Retired** (each refused naming its replacement): `inside` and `outside` between a point
and a set (`claim a inside b` between solids stays, §9.8), `coincident` against a set
(**[0.413]** and of a point and a line, a circle, an arc, a curve, an axis or a plane, and a line or an
axis and a plane), `S.surface`,
`over` in a relation's parentheses, `side:` on a distance from a set with an inside,
`std.sets.Offset`, `n := x in f` for a placement (`n := x at f`), and `when not w in A` (`when w
not in A`).

**[0.303] A curve on a face.** `c in F`, `c` a drawn line, arc, circle or spline and `F` a flat face
of a solid named bare, or a set of faces on one plane, states that every point of `c` is a point of `F`. It is two things. The curve
lies in the face's plane: that is equations, on a line's ends, a spline's control points, or the
centre and the plane of a circle or an arc, and an implementation MUST leave out those the rest of
the drawing already holds, so that a curve drawn in the plane of the face is not over-constrained by
saying so. And the curve is within the face's edges: that is no equation, and is judged on the exact
face after the solve, as §9.8 says. A face is closed, so a curve along its edge is on it. A curve
drawn in a view that cannot meet the face is **E040**, saying how far off it lies; so is a face that
is not flat, pointing at the claim, and any other kind of curve. A curve so stated is a **mark** on
the solid whose face it names, and an output that writes the solid SHOULD carry it; a curve that is
claimed on a face, or happens to lie in one, is no mark. Where a mark runs is model; how it is drawn
is the drawing's (`.svd`).

A **set** is the points that satisfy its body (a predicate with one bound variable, §9.9): `{ NAME | STATEMENTS }`, a name for the point —
**bound**: it names whatever is put on the set — then one or more statements about it, on the
line or on lines of their own up to the closing brace. Written as a value, `S := { p | … }`, it
reads the names of the body it stands in. Written as a component's definition, `component
Name(FORMALS) := { p | … }`, it is a **family**: an instance is the set, its formals bound as a
call binds them (§4.1) and read by its name as an instance's are (`shaft.r`, `shaft.about`), a
numeric formal left unbound an unknown of the drawing (§6.3). A set with no statement is a syntax
error.

**[0.316] A set of faces.** A set literal whose first statement puts its bound name in `X.faces` is
a set whose members are faces and not points:

```
top  := { a | a in part.faces; a perpendicular std.z }
wall := { a | a in part.faces; p in a }
rest := { a | a in top.faces; a not in wall }
```

`X` is a solid (its every face), a path naming faces of one (`part.plate.faces`, those faces), or a
set of faces (its members); anything else is **E103**. `X.faces` MAY be written wherever a set of
faces may, and is that set; a face a solid itself names `faces` is read first. The statements after
the first are **conditions**, each what is asked of faces (§12.9) with the bound name naming
the face, and a face is a member where every one holds. They are decided where
the drawing stands, and again where it solves — and one no number or name decides is refused at the
set (**E101**, **E103**). The bound name is the set's own, whatever else has it.

**[0.402] A path past a set of faces names nothing**: `skin.r`, `skin` a set of faces, is **E101**
wherever it is written — an operand of a word, an argument, a member of a group or an item of a list,
or what a block, a set or a condition runs over — once at each place, though the set hold a face of
that name. A face in it is named by `repeat a in skin`, or by a set of its own. A set that holds no
face makes no copies. **A set of the points of a face is no set of faces**: `side := { a | a in
part.block.r }`, with no `.faces`, is read as points as any set is, and run over by a block or a word,
or read as `side.faces`, is **E103** at its definition, saying to write `part.block.r.faces`.

**[0.404] A name in a set's body is read where the set is written**, whether or not anything uses
the set: one that names nothing — `t := { p | p in nob }` with no `nob`, or a number no one defines
— is **E101** there, once. What the body binds or declares itself is a name, and so are a formal and
a name declared later in the file; a set in a component is read once for each instance, and not at
all where nothing makes one. **Every name a condition reads names something**: `a != skin.nosuch`
and `a == nob` are **E101** at the set, the claim or the `when` they stand in, and never true or
false of nothing. A path past a solid that names no face of it is **W116** there, as it is in a set
of points. A condition that asks of one face — `b meets side` — where `side` is a set of points is
**E103**.

**[0.406]** So is each relation word, each argument of a call and each `along:` direction of a set's
body that is nothing, in the words a statement of the document's is refused in, and a use of that set
says nothing more. A face compared by `==` or `!=` with a set of the points of faces is **E103**: ask
with `in` or `not in` of the set of `.faces`. A number past a group, an instance or a drawn thing in a
condition, which has no such number, is **E101**.

**[0.407] What a set's body gives a relation is held to what the relation asks for**, where the set is
written and whether or not anything uses it: a thing of the wrong kind, or a number of another
dimension, is refused once, in the words a statement of the document's is. **[0.409]** So is what a set of
a library is given: `std.sets.Ball(ring, r: 3mm)`, `ring` a circle, is **E040** at `ring`. **[0.414]** So is what a
call of a component and a use of a word are given: each is held to what the body asks of it and refused
at the argument, once, used or not — a path past what is drawn, a number for an entity, a kind the body
relates nothing of, a number of another dimension — and a relation with an operand that names nothing is
not stated. A dimension that reads a path past something drawn is told
whether nothing is there (**E101**), what is there is no number (**E103**), or it is a number of the
geometry (**E103**).

**[0.407] Sets make no ring.** A set of points defined in terms of itself, through others or not, `a := {
q | q not in b }` beside `b := { q | q not in a }`, says nothing of any point. It is **E041** at one of
them, naming the others, once, used or not. A set reached twice with no way back to it is no ring.
**[0.409]** A chain of sets with no ring is read however long it is, up to what an implementation allows. An
implementation MAY limit how deep a chain goes and how many statements a set comes to, each set over another
counted as often as it is named; past either it is **E103**, said as a limit, once, and never as a ring. **[0.414]** So is a chain of
families, each over the next, and of sets each left out of the next; only a family applied within itself
is held to the depth a component is.

**[0.409] A bound on what is measured compares like with like.** In a set, the two sides of `distance(q, o)
<= 5mm` are one dimension: `distance(q, o) <= 30deg` is **E103**. A plain number may stand for a whole side,
in the document's unit (§3.3), and not for a term beside a measurement: `distance(q, o) + 3 <= 40mm` is
**E103**.

**[0.414] A surface is no solid's set.** `solid(S)` is `solid({ q | q in S })`, and no number of either
is read as a bound that `S` does not state. A set that states an equality — a sphere, a cylinder's wall,
a cone's, a plane, the library's or the document's own, beside a bound or not — and a `boundary(S)` bound
nothing, and a solid made of one, kept within it or kept out of it, is **E040**, once, naming the set and
the one with an inside: `std.sets.Ball(c, r: 5mm)` for `std.sets.Sphere(c, r: 5mm)`.

**[0.404] A word that asks of faces is given faces.** A chain, or a face drawn, given to one — `loop
round(r: 5mm) part.block.b` — is **E103** at the use, never at a line of the word's own body.

A set of faces is read **wherever a path naming faces is**, as the faces in it: a round's or a
chamfer's operand (also in place after the word, `round(r: 1mm) { a | a in part.faces; p in a }`),
the range of a `repeat`, `a in S` and `a not in S` in a condition, a `face` argument, a scenario's
line, and an operand in a set's body, where a point is in it that is in one of its faces and a
distance from it is to the nearest. Its members keep the solid's order, and a block over it numbers
its copies along the set. `.body` is the body they are
faces of. **`.side` is one surface's**: `p in S.side` and `boundary(S.side)` are read of a set whose
faces lie on one surface, and are **E040** of one whose faces lie on several.

**[0.319]** `X` alone is points, here as in every set: `{ a | a in top }` is the points on the faces
of `top`, and `parallel` or `perpendicular` stated of a set's own point, which asks how a face
lies, is **E040** where the set is written, naming `X.faces`.

A set MAY be written before what it is of. Sets of faces defined in terms of one another, and one of
the faces of a solid made with it, are **E003**; a solid over faces it makes itself is **E041**. A
set no face is in is **W116** at the set, naming the face that breaks the fewest of its conditions
and which — or **W122**, where it asks which faces a drawn point is on and it is on none — and what
is made over it makes nothing and says nothing more; an operand it leaves with no face is **E080**.

**[0.148] A family may say it is the same set in any order of some of its formals**: `component
Run(a: face, b: face, r: Length) symmetric(a, b) := { p | … }`, after the formals and before
`:=`. Each item names a formal, or a tuple of formals that change places together —
`symmetric((a, la), (b, lb))`, each face with the leg along it. There are two items or more,
every item names as many formals as the first, the formals in each place are of one type, and no
formal is named twice; anything else is a syntax error, as is `symmetric` on a component that is
no family. It is a statement about the set, which the body's meaning MUST bear out, and nothing
about how anything is worked out: an instance given what an instance of the same family was given,
in an order the family allows — its entities, faces, sets and groups standing for the same
things, its numbers the same values — **is** that instance, the same set by another name. So
`Run(b, a, r: r)` is `Run(a, b, r: r)`; a family that does not say so is a set per order, and an
instance with a number left unknown is its own. *Non-normative:* an implementation reads such an
instance, stamped with the roles and classes the first was, as a name for the first, and a solid a block's copy makes of it, and what that solid is
said to do to a body, as the first copy's (§12.1, §12.7), so a word reaching an edge both ways
states it once.

**A set adds nothing to the drawing**: no unknown and no equation. What it means is said where it
is used, by two words; **[0.287]** and where a use puts a point on it, the curve it is there is
drawn (below):

- **A set may be written where it is used** **[0.50]**, on the right of `in` or
  `tangent`: `q in { p | p distance(5mm) c }`,
  `l tangent std.sets.Cylinder(ax, r: 8mm)`, `p in std.rounds.Rounded(wall, top, r: 2mm)` — and
  is described as written.
- **What is drawn is a set of points** **[0.413]**, and after `in`, `every` and `some` alike a name is
  one set. A line is the infinite line through its two points and an axis its line; a circle is the
  whole circle; an arc the arc alone, its ends with it; a spline, a curve, a trace and an envelope the
  piece drawn; a plane all of it. The piece of a line between two points is `std.sets.Segment(a, b)`:
  `every q in l` and `some q in l`, `l` a line, are **E040** naming it, no bound being kept all along
  an infinite line. `p in X` holds `p` to `X` by the rows of §9.3, and of an arc by its circle's with
  the bound `t in (0, 1)` on its place. None of a line, a round, a curve, an axis or a plane has an
  inside, so `p not in X` of one is **E040**. `p coincident X`, a point and any of these, is **E040**
  naming `p in X`.
- `q in S` states the body with `q` for the bound point, expanded
  where the statement stands as a component's body is (§14.1). What the body declares privately
  — the cone's generator — is made once for each use. `q` MUST be a point (**E040**). A plane is
  the set its `in` is membership of (§6.7): `q in P` draws `q` in `P`, and **[0.74]**
  where `q`'s declaration draws it in another plane it draws `q` in `P` as well, a twin rather
  than a row holding it there (§6.7 says where a row stays, `q in P` among them).
  **[0.76]** In a family, what the body declares and states that reads nothing of its point —
  directly, or through a declaration that does — is the instance's, made once where the instance
  is and read by its name (`k.apex`): `std.sets.ConeThrough`'s apex, placed by the point it is
  given, is one point however many points are put on the cone.
- `l tangent S` (either way round), `l` a line: a **contact** point standing in space, on `l`,
  is minted for the use and the body is stated at it; and each relation of the body is stated a
  second time as its **derivative** there **[0.51]** — the relation's rate as the contact moves
  along `l`'s direction, the numbers the set was given held. What the body declares of its own —
  a point, or a line not between points it was given — moves with the contact, by a **tangent
  unknown** of its own (its rows, a lift's among them, differentiated too), solved with
  everything else. So `l`'s direction lies in the set's tangent space at the contact: for a
  surface, one condition (the contact's three unknowns against its two rows on `l`, the body's
  rows against the geometry it declares, and the derivatives' against the tangents), the same
  count `distance(r)` from a sphere's centre states, and regular, the contact being an unknown
  of its own rather than a double root of the line's distance. The contact starts where `S`, met by
  the plane `l` is drawn in, runs along `l` as drawn, the nearest `l` of such places, and what the
  body declares starts there with it **[0.279]**; where there is no such plane or no such curve, at
  `l`'s middle. `tangent` to a set from anything but a line or a set is **E040**, and so is a claimed
  tangency.
- **A set whose body is a circle's is the circle** **[0.54]**: `k := { p | p in P; p
  distance(r) o }` — the two statements in either order and either way round, and nothing else —
  with `P` a plane and `o` a point drawn in it, is drawn as `k := circle(center: o)` with `radius(r)
  k`: the circle's entity, rows and topology, its radius drawn `R…` where the body writes the
  number (for a family's instance, where the call gives it, `Round(o, std.front, r: 25)`), dragged,
  dimensioned and swept to a solid as that circle is, `face(k)` included. `q in k` is a
  point on the circle; `l tangent k` still reads the body's rows (above), whatever the set is drawn
  as. Where `P` is no plane or `o` stands off it, the body says something else — a line's points
  at a distance, a sphere cut off its centre — and the set is a set, drawn as nothing
  but from a point on it (below). Whether `o`
  is drawn in `P` is read once every statement has said where its points are, a use of another
  set included (`o in on`, `on := { p | p in P }`). *Non-normative:* which of the
  two a set is drawn as changes its rows and its callout, never the drawing's solutions; an
  implementation that drew it as a set and then found it a circle may keep it a set.
- `S1 tangent(at: m) S2` **[0.51]**, two sets: their **tangent spaces at `m` are one** — every
  direction along `S1` there is along `S2`. Two directions are solved for at `m`, in a chart the
  elaborator picks once (each rises along the world axis the sets' normal there is most along),
  and each body is stated as its derivative along both: two conditions for two surfaces, the
  directions' two unknowns against four rows. `m` on each is said beside it (`m in S1`);
  the word reads each body only at `m`, so a body that declares geometry of its own is **E040**
  here, and the word without `at:` is **E040**. **[0.87]** It is the one spelling: the library
  names no component for it.
- `P tangent(at: m) S` **[0.56]**, a plane and a set: `P` is **`S`'s tangent plane at `m`** —
  `m` on `P`, and the body at `m` stationary along each of `P`'s directions. `m` on `S` is said
  beside it, as for two sets. Anything but a plane before it is **E040**, as is the word without
  `at:`. Where the drawing already says what the body says along `P` — a cone's apex drawn on
  `P` (a cone's body is stationary along its generator), a cylinder's axis parallel to it — one of
  the conditions is the other: the statement is no surplus, and the diagnosis reads the
  dependency as how the tangency is made, said nowhere. *Non-normative:* an implementation finds
  that dependency by rank, not by knowing the shape; a set's library body carries no shape.

**A set is drawn from a point on it** **[0.287]**. No parameterisation of a set is stated, and
there is no way to state one: it is found from the predicate. Where a statement puts a point `q` on
a set — `q in S`, or the contact of `l tangent S` — then with everything else where it stands, the
places `S`'s body allows `q` are the set, read where `q` is drawn: in its plane, or in space. Where
that is a curve it is drawn, by following it from `q`; where it is a surface in space it is drawn too
(**[0.284]**, below):

- **The piece `q` stands on is drawn**, whole. A set may be in several pieces; another that is found
  is reported with a place on it, a point put there draws it, and one not found is not said to be
  absent. Two points on one piece draw it once.
- **The parameter is length along it from `q`**, positive the way that keeps the body's statements
  oriented: in a plane, what a single statement of the point measures falls to the left, so a disc's
  edge runs counter-clockwise; in space, along the cross product of two statements' gradients in the
  order written; and for a body that makes geometry of its own, the way the same determinant gives
  over all it makes. Both move continuously with the drawing's numbers.
- **What the body makes goes with it** **[0.292]**: points of its own, an arc or an axis
  **[0.324]**, places on a drawn spline or curve, the foot a distance from another set is measured by. A place on a curve goes no further than
  the curve does: its ends are ends of the set. The place and the roll a point meets an envelope at,
  and a meshing's **[0.327]**, go with it too, and end nowhere of their own: `{ p | p in flank
  }` runs past the roll `over` states, and `{ p | p in(t in (a, b)) flank }` ends where the
  interval does.
- **It is closed** where following it comes back to `q`. Otherwise it is open, and each end is where
  a bound or a turn (`ccw`) of the body stops it, or it runs on and is drawn as far as the drawing
  reaches.
- **It is refused, never guessed**, where the body leaves the way on open: branches cross, the curve
  comes to a point, or a surface only touches the view `q` is drawn in. The report names the place.
  A body that reads what is not followed yet (a traced surface or a point a motion carries, a plane of its own or an arc
  through points in space) is refused in those words, and what a view cuts from a set as an area is reported so and not drawn.
- Every place drawn satisfies the body itself.

**[0.284] A surface is drawn from a point on it** in the same way: `q in S`, `q` in space and `S` the
points a distance from a centre, is the sphere. The piece `q` stands on is drawn, once however many
points stand on it: whole where it closes or its bounds end it near the drawing, and otherwise as far
as the drawing reaches from `q`. Where it comes to a point, crosses itself or turns too sharply to
follow, it is left open there and the report names the place. Another piece that is found is reported,
as a curve's is. What a surface has no answer to is a parameter: none is given it.

A trace is drawn and reported and states nothing: it adds no unknown, no equation and no name a
statement may read.

A body that states an equality beside its bounds — `{ p | p distance(30mm) o; p in near }`, an arc —
is stated of a drawn point as written, its equality kept (**[0.205]**; through 0.286 `q in S` read
the equality as one more bound, or was **E040** where the body's own numbers were two).

**A set's body is read in space wherever its point is drawn** **[0.65]**. A set is points in space,
so each relation its body states is the relation in space (§9.2) even where every operand is drawn
in one view — not that view's own: `q in boundary(std.sets.Cone(ax, half: 30deg))`, `q` and `ax` both
drawn in the front, puts `q` on either generator there, 30° from the axis in space, where the
view's directed angle (§9.4) would turn one way only. A distance, an incidence and the rest say in
one view what they say in space; `side:` and `sense:` say nothing in space and are **E040**, as
across views. A body stated as its derivative at a point (`S1 tangent(at: m) S2`) is read where
`m` stands in space, whatever view `m` is drawn in.

Every relation a use states is **described as the statement wrote it** (`l tangent shaft`, §9.9),
its placement and classes the statement's; a dimension the body states is drawn as a component
body's is, and its derivative draws nothing. A set named anywhere else a reference stands —
`radius(5) ball`, a face's loop — is **E040**; `coincident` between two sets is **E040**, with
parentheses **E040**; a set whose body uses itself, however indirectly, is
**E003**. A set is handed to a component as a `set` formal **[0.71]** (§4.1) and used there by
the formal's name, as a relation word's operand is (`k on_sphere(view: v) ball`); a `group`
formal refuses a named set.

**Set algebra** **[0.54]**. A body's statements all hold of its point, so **intersection is
conjunction**: `on_both := { p | p in ball; p in shaft }` is the points on both, and
the circle above is a plane met with a sphere. **Union is a choice**: a point on `A` or on `B` is
on one of them, which a root choice says (`ccw`, `branch`, §13) and a body cannot. **Difference
is not expressible** of a locus: a set says what its points satisfy, never what they do not.

**Bounded sets** **[0.285]**. A condition in a body that adds no row bounds where on the set its
point is. An orientation (§9.6) makes an arc of a circle: `arc := { p | p in c; ccw(b, a, p)
}` is what of `c` stands left of the ray from `b` to `a`, its ends not among it. It has no inside,
as its circle has none. A point put in it takes a root on that side, and so does the contact of a
tangency, `l tangent arc`: of the lines through a point tangent to the circle, the one that touches
the arc. Where no root meets the condition the solve fails and names it (§9.6); it is never
dropped. Beside a bound on a number, `{ p | p distance(<= 5) o; ccw(b, a, p) }`, it is one of
several things that hold, so `not in` that set is **E040** of a drawn point, as of any conjunction
(below). A solid's set does not read one yet (**E040**, §6.9): its side is a plane's, `p in P`, or an
ordinate's.

**Regions** **[0.61]**. A set whose body bounds a number (§9.6) is a **region**: `ball := { p | p
distance(<= 5) c }` is the points within 5 of `c`. `q in S` and `q not in S` put a point in or
out of any set: its body applied to `q`, each bound it states kept by `in` and turned round by `not
in`, and every other statement as written. **[0.414]** No number it only states is read as a bound: `q
in std.sets.Ball(c, r: 5)` is within 5 of `c`, `q in std.sets.Sphere(c, r: 5)` is on the sphere, and a
set with no inside, `{ p | p in P; p distance(5) o }` a circle, has no outside for `not in` to be
(**E040**); the disc is `{ p | p in P; p distance(<= 5) o }`. **[0.71]** A side is a bound — on the signed distance from a set's surface,
at most 0 for `inside`, at most `d` for `distance(<= d, side: outside)` (§6.21 below) — so
`outside` a set whose one statement is a side of another turns that side round: outside `{ q | q
outside toe }` is inside `toe`, outside `{ q | q distance(<= 1mm) S }` is beyond 1mm
outside `S`. A region is met by conjunction too, so `blank := { p | p in tip; p inside
heel; p not in toe }` is the three at once, and **`outside` says a difference** for regions: inside
`heel` and outside `toe`. **[0.199]** `outside` a set no one bound of which turns round — a
conjunction, an interval (`in:`), several numbers — is its **complement**, where any of its
statements fails, read at a point of the set's own: so the outside of a conjunction is the union
of its statements' outsides, and `{ p | p in a or p in b }` is `a` and
`b` together (through 0.198 refused as a choice of root, which it still is for a drawn point).
A set of solids each named whole — inside one, inside or outside others, or outside what is
outside several — is the body term over them (§6.9): `{ p | p in plate; p not in bore }` is
`plate` with `bore` cut from it, `{ p | p in a or p in b }` `a` with
`b` in union; any other is read point by point. Refused (**E040**): `inside` a set stating several
numbers; anything but a point inside a set; a tangency to a region, which has no surface to
touch. A point in a region is bound, so the use chooses the root (§9.6) and adds no row
but what the body states besides its number (the disc's plane).

**A point's distance from a set, and offsets** **[0.64]**. A set whose body states one relation of
its point, holding one number, has a **surface**: where that relation holds. The **signed
distance** from it is the distance to the surface, positive on its outside (where the measure
exceeds its number). **[0.205]** The distance from a set is the ordinary one, nothing inside it: from
a region (a set whose body bounds its number) `p distance(d) R` is `p` at `d` outside it, `<=` and
`>=` bound it (§9.6), and `{ q | q distance(<= d) R }` is `R` grown by `d`; from what is not in it,
`p distance(d) { q | q not in R }`, `p` at `d` inside it, and `{ q | q distance(>= d) { r | r not in
R } }` is `R` shrunk by `d`. From a set with no inside (a sphere, a surface) the distance has a root
either side, and is refused: measure from the region it bounds. A plane is no set: its side grown
is an ordinate along its normal, `p distance(<= 2mm, along: n) P`. A developable sheet has two
sides and no inside, and its band says its side, `side: outside` (§6.9). *Through 0.204 the side
was said of a set's surface, `p distance(d, side: outside) S` and `side: inside`, and the set grown
was `std.sets.Offset(S, d)`; both are refused, naming these.* **[0.86]** `in` and `not in` take no
number (`p in(d) S` does not parse). The bound is the general form, the equality and `>=` included;
a set grown is written as the set it is, for where a set is passed or used (`p in tip`, `std.rounds.Rounded(tip, …)`). One meaning, said by what the body measures and
where the point is: a **distance** (a sphere, a cylinder, a level) is the measure less its number,
so the offset moves the number, anywhere; at a region solid's point the bound carries the offset,
and a cone's is exact (§6.9); a **drawn point** has a **foot**, a point on `S` found by the solve,
`p` at `d` from it on the side named and `p − foot` square to `S` there — `S` tangent at the foot
to the sphere about `p` through it, stated as two sets' tangency is. The foot is seeded on the far
side of the surface from `p`, so the two start apart the way they end; it stands where `S` is
smooth (a cone's apex is not). **[0.77]** A distance a number comes to nothing is the set's own
side as a bound and `coincident` as an equality. Refused (**E040**): no `side:`; a distance of zero
written so (`coincident`);
a region, which has no surface — but **[0.76]** a region that is one side of another set, `{ q |
q not in S }` or `{ q | q in S }`, whose surface is `S`'s, measured from with the sides turned
round where it is the outside (so `std.rounds.Rounded(beyond, tip, r)` rounds where a region is
outside a set); a set saying more than one thing of its point (a circle in a plane); an interval; a
bound on a drawn point's distance from a set with no closed form (its foot cannot say which root), a
claim of one, or one inside a body walked for its derivative (a tangency to an offset of a cone).

**[0.406] A set offset more than once** is the set each offset leaves of the one before. Two offsets
are one, by their sum, only where that is the same set: always where they go one way, and of a convex
set grown and then shrunk. A cone shrunk and then grown is the cone about its moved apex, rounded there
by the ball it is grown by; a ball or a cylinder shrunk to nothing stays nothing; any other pair, not
known to be one, is refused by the set's name (**E040**, **E080**) and MUST NOT be read as their sum.
`distance(…)` takes a set, or a call that gives one, written in place.

**A solid's faces in a region's body** **[0.69]**. Where a region solid's point is read (`solid(R)`,
§6.9) a face path (§6.9) is a set: the face as the solid has it after its terms, bounded by its
edges — `pad.plate.near` the face `plate` gave `pad`, `pad.boss` every face `boss` gave it, `block`
every face of `block` — and `boundary(F.side)` the whole surface the face lies on (**[0.68]**, one
meaning wherever it is read). `p in F.side` is within the side of `F`'s surface the material is on
and `p not in F.side` the other side, each grown by `d` in `p distance(<= d) F`, `side:
inside`; `p distance(d) F`, with `<=`, `>=` or `in:` (§9.6), is `p` at that distance from the face, and from its surface
with `boundary(F.side)`; `p in F` is on the face, `p in boundary(F.side)` on its surface. A face a
Boolean ate names nothing: what reads it holds nowhere, and a region over it is no material. The
faces are read off the solid as it stands once the drawing is solved, so a face of any kind is
read so, curved or not. `inside` or `outside` a face's surface (the side is the face's) is
**E040**, and so is a face read of a point the drawing draws: what is drawn on a face is drawn on
its surface (§6.9 [0.68]).

**A drawn face is a set** **[0.199]**. Where a region solid's point is read, a face the drawing
declares (`sec := face(…)`, §6.8, or one written in place as a family's argument) is a set operand
of its own, never a side of material as a solid's face is (above): `p in sec` is the region of
the face's plane within its loops (its holes outside it), read at the point's foot on that plane —
so off the plane it is the prism over the face, unbounded along the normal — and `p not in sec`
the rest; `p distance(<= d) sec` grows that region by `d` in its plane; and `p
distance(>= a, along: n) sec` (or `<=`, `in:`) bounds the point's **ordinate** along the face's
normal from the plane it lies in, a half-space whatever plane the face is drawn in. A distance from
`{ q | q in sec }` or `{ q | q not in sec }` is the distance in the plane from the point's foot
to that region, nothing on its own side, which is how `std.solids.Drafted`'s lean is written (§6.9).
A drawn point read against a face is **E040**: it is held in a face by the plane it is drawn in and
the face's edges (§6.8). *Non-normative:* the reference holds such a term as
`RegionShape::Section`, reads it through `solid::field::section`, and writes an ordinate along the
face as one along its plane once the faces are built.

**There is a roll at which** **[0.199]**. A relation's parentheses MAY hold `over t in (a, b)`, an
interval written in place, or `over s`, a parameter the document declares (§6.3): the relation
holds of its subject where it holds at *some* value of `t` in the interval, `t` bound by the
clause and nowhere else. `in` takes it; its ends are settled as a dimension's
are. At a region solid's point, `some t in (a, b): p in sec at(under: m) t`, `sec` a drawn face,
is what the face occupies under the motion `m` (§6.14; `m` a frame, or a line it turns about,
**[0.200]**) at some roll of the interval — its patch swept — and `some t in (a, b): p in tool at(under: m, seen_from:
g) t` what the solid `tool`
occupies. Where such a set stands in place in `solid(…)` and its body is that one statement, the
solid is the sweep of the same points (§6.9, §6.14): of a solid under a motion over the interval,
over a declared parameter's (`over t`), or — no `over` at all, `some t: p in tool at(under: m) t` — over the
whole roll, bounded by the bodies it is cut from; of a face of an instance written in place, `some s: p
in Station(…).f at s`, a face family; of a face of the drawing, `some s: p in sec at s`, as a declared parameter runs. **[0.208]** A face's patch swept over an interval written in place
under a turn, a screw or a slide at a constant rate is the face as the motion stands it where the
interval begins, carried to where it ends, and built exactly; it names no parameter, so a
component's body may write it (a helical gear's tooth space, a thread). The face lies in a plane
the motion carries each point across: a turn's about a line in it; a screw's square to its axis,
or holding the axis with the face on one side of it — and, carried more than a turn, spanning less
along the axis than the screw rises a turn; a slide's crossed by its direction. Under any other
motion (one of several steps, one driven by a law), or a face lying otherwise, the solid is refused
where it is evaluated, naming why (**E080**). A contact over an interval, `p in(t
in (0, 1)) line(m, n)` (below), bounds a place, not a roll, and is unchanged.

**How a face path names faces** **[0.70]**. Each face of a solid is named by the route through
the solid's operands to the primitive it is a piece of — an operand's own name at each step, a
placed copy (§6.9) by the placement's name, a swept solid's own sweep by no step — then the
face's own name in that primitive (a cap, `near`; a side, its edge's name). A path written past
the solid names every face whose name it begins: `pad` every face, `pad.plate` every face `plate`
gave it, `pad.plate.near` one. It is read from the solid, so an operand an instance made is
reached from the instance's solid by its route (`part.pad.plate.near`), and never by a suffix:
`pad.near` names a cap of `pad`'s own sweep and nothing of its operands'. `repeat a in X` (§12.8)
runs over the same names. **[0.157]** An operand the document wrote in a `repeat`'s or a `ring`'s
body (§12.1) is a step with its copy's index, as a reference to the copy is written: the hole the
second drill of `repeat 3 { … drill := solid(std.solids.Through(face(hole))) … }` cuts is
`plate.drill[1].hole` (an edge drawn in the copy is named as the copy names it, `hole`), so
`plate.drill[1]` names that drill's faces and `plate.drill` every copy's. A word's solids (a
round's, §9.9) are no copies a document wrote, and are named as before. **[0.203]** An operand's
step is its path **as the body's scope writes it**, whole: the `body` of an instance `hub` beside
`part` is the step `hub.body`, so its faces are `part.hub.body.ab`, … and `part.hub` names them
all, apart from the `body` of an instance `spine` (`part.spine`). A copy on the way carries its
index on the declaration the copy holds: the `pad` of an instance `joint` a `repeat` makes is
`joint[1].pad`, so `part.joint` names every copy's faces, `part.joint[1]` one's. An operand from
outside the body's scope (a solid an instance was given) is a step of its own name's last segment,
and a word's solids keep theirs (`rim.taken`, §9.9). A face path a block over faces runs over that
names no face of its solid makes nothing, and is said (**W116**), with the steps the solid's faces
are named by where the path leaves them. **[0.225]** One whose faces are the solid's but meet in no
edge of it where the drawing is solved — nowhere, at a corner alone, along seams alone where one
goes on tangent into the other, all taken in by the body's other terms, or one face alone — makes
nothing too, and is said (**W120**), with why. **[0.403]** Each statement of a component's body is
judged by itself, in each instance, and one in a `repeat` by all its copies: it is said where it is
written, naming the instances it makes nothing in.

**Members** **[0.70]**. `S.ends` (where the edge a set is ends, below), **[0.407]** `S.reach` (how far an edge's
faces reach, below), `boundary(F.side)` (a face's or a
set's whole surface), **[0.149]** `F.smooth` (a face's surface carried on across every seam where a
face of its body goes on from it tangent — the faces named and those, each piece's surface
beside it, a distance from it or a side of it the one of the piece whose patch is nearest;
**[0.229]** a piece's side carried past its patch by the plane tangent to it only across a seam, and
past any other edge — a crease, a face cutting the piece across — its own surface's side, pieces of
one plane that plane's half-space, and at the chain's rim the side of the face going on from the
rim's ends whose surface's foot lies on it) and
`A.body` (the solid a face path is of, §9.9) are no names: each is read
as the member only past a set or a solid, and only where the document declares no name so —
`h.ends`, where the instance `h` declares a set `ends`, is that set, and `cyl.body`, where `cyl`
declares a solid `body`, is that solid. Past a solid the member is read at the end of a path:
an operand called `surface` is reached through its faces (`boundary(pad.side).near`), and `boundary(pad.side)`
is every face's surface.

**A bound on measurements** **[0.69]**. A set's body may state `LHS <= RHS` or `LHS >= RHS` (closed,
as every bound, §9.6: `<`, `>` alone are **E040**), each side a sum of numbers and measurements,
each measurement times a number: `distance(p, f1) + distance(p, f2) <= 10mm` is the ellipsoid of
revolution with foci `f1` and `f2`, `distance(p, a) <= distance(p, b)` the half-space nearer `a`.
Each measurement is a distance from the set's point to a point, a line (produced), an axis, a
plane, a face or its surface (above), or a set (below). It makes the set a region, read point by
point (§6.9), and is read only where a region solid's point is: `inside` keeps it, `outside` turns
it round, and a body of such bounds only is all of them under `inside`. A product of
measurements, a measurement read through a function or a power, a statement reading two points,
and one reading none of a region solid's are **E040**. **[0.73]** A bound whose measurements are
all weighed nothing (`0 * distance(p, a) >= 0`) bounds nothing where it holds and is **E040** where
it holds nowhere. **[0.77]** Its number may read one unknown of the drawing, affinely, as a
region's other terms do (§6.9), read when the region is; its coefficients are numbers stated.
The faces it bounds are named by the set the region's body used (`p in inner_round`).

**The distance from a set** **[0.69]**. A measurement may name a set, `distance(p, crease)`: the
distance from `p` to the set's nearest point. The set is given a point of its own, which its body
is stated of, and is read as what that body says: points on two faces (`crease := { q | q
in a; q in b }`) are the edges they share, on three the corners, on one its
face; and any conjunction of a face's side, a distance from a face's surface, a surface, a
distance from a point and the set's own bounds is read for its nearest point, exactly. `boundary(S.side)`
of a region of one bound is its surface: **[0.71]** each bound made the equality at its number, a
side's the surface it is a side of and a grown side's the offset surface (`{ q | q distance(<= 1mm,
side: outside) S }.surface` is 1mm outside `S`); an interval's two surfaces are no one surface. **[0.77]** Such a
surface is a set wherever one is used, so a drawn point is put on it (`k in boundary(S.side)`).
The set's own
equalities are conditions on its point as its bounds are, each held at its number. A body stating anything else, or a set measured in terms
of itself, is **E040**. `distance(p, E) <= distance(p, M)`, with `E` on faces whose surfaces `M`
is on, is the points nearer the edge than wherever else the surfaces meet: by the edge, and not
past where it ends.

**The material's angle at an edge** **[0.69]**. `angle(a, b, at: p)`, `a` and `b` faces and `p` the
region's point, is the angle the material fills at the point nearest `p` of the edges where `a`
meets `b`: under a half turn where the edge is convex, over one where it is concave. Bounded
(`angle(a, b, at: p) <= 180deg`, §9.6), it says which edges a body's statements are about, and is
read by whether it holds, never by how near it is to failing: so a region stated at a convex edge
holds nowhere at a concave one. It is bounded alone, against a number, and `at:` is the one
labelled argument a measurement takes; faces' surfaces, or no `at:`, are **E040**.

**Where an edge ends** **[0.69]**. `p in S.ends`, `S` a set on two faces (an edge, above), is
the side of each face the edge ends on that the edge runs on, at each end of the run of edges `S`
is: so a region along an edge (a round's run) stops where the edge stops, cut off by the faces it
ends on. A run that closes on itself ends nowhere, and `p in S.ends` holds everywhere. **[0.209]**
Where `S`'s edges are in several runs (a crease a slot cuts across), `p` is held to the ends of
the run nearest it, the run a round beside it is along: the runs either side of a slot end on
its two sides, and within every run's ends at once is within none. **[0.226]** A straight run that
ends on no face — every other face at its end goes on from one of its two across a seam, tangent
or a piece of the same surface — ends on the plane square to it there: a corner's ball rounds the
edge no further than the edge runs. **[0.229]** A face going on tangent from one of the edge's faces
where the edge ends carries the run on, and ends nothing, only where it meets the other face there
(or a face that one goes on into across a seam) in an edge of the same turn, along which the round
goes on (an obround's half circle after its flat side), or is a piece of the surface of the edge's
own face; any other — a deck's arc running tangent into a side flush with the block's, which meets
the block's top in the other turn — is a face the run ends on, never the seam it goes on across, and
an edge a run-out goes along that ends only at such a seam is no end. A run going on across a seam
ends where its smooth chain ends, on each face there whose solid the chain is kept out of (a boss's
cylinder it stands outside, a hole's) and on a plane wall of another body, so a round goes into
neither; a wall of another body turning back over the run at a reflex corner of less than a right
angle is its end too, kept on its side. And past an end face shorter than the section (a round's
radius, a flat's longer leg), a run rolled along its edge ends too on every face reached along the
edges that end face makes with the edge's faces, each no longer than the section, whose outward
normal turns more than a degree from square to the run, off its end, kept on its material's side;
a face lying alongside the run ends nothing.
`outside` is **E040**: past where an edge ends is no region. `edge` and `seam` are element
keywords (§19), so a set may not be called so.

**How far an edge's faces reach** **[0.407]**. `p in S.reach`, `S` a set on two faces as for `.ends`, is
no farther from the edge than those faces reach beside it: short of each convex edge at which one of them,
or a face going on from it tangent, ends with nothing beyond. The edge itself and where its run ends are
no such edge. With a face's surface, `{ q | q in boundary(a.smooth); q in S.reach }` is the wall a ball
beside the edge is held by, so a distance from it is, past the wall's top, the distance from that top
edge.

**A contact over an interval** **[0.192]**. `p in(t in (0, 1)) line(m, n)` holds `p` on
the line and bounds where: its place `t`, the fraction of the way from `m` to `n`, within the
interval — on a line, the segment between its ends. In a set's body it says where on the ruling
the set's point is, and **does not make the set a region**: a region bounds a distance (§9.6), and
this bounds a place. Outside a set's body it is two statements, the incidence and the place
bounded, a root chosen as every bound outside a body chooses one (another slot or word is **E040**).
**[0.286]** So is the contact with an arc, a spline or a curve. An arc's `t` is the fraction of its
turn from its start as written, so `t in (0, 1)` is the arc, its ends with it, where `p in k`
is its circle; a point past an end reads past 0 or 1, by the end it is nearer. A spline's and a
curve's is the place of the contact itself (§9.3), a curve's in its own parameter as a pin of it is,
an angle in degrees; its interval lies between numbers, and a point held on a curve twice, where it
crosses itself, has each place bounded by its own statement. The bound may have one side, `t >= 0` or
`t <= 0.5`: on a line, a ray. **[0.325]** A curve traced in
space (§9.3), a spline through points in space with it, has its place bounded as a curve of a view
has, `t` its formal. **[0.326]** So have an envelope's contact, its `t` the roll it is met at, and
a meshing's, its `t` the phase, both in degrees: a contact is not held to the interval `over`
states (§6.15.3), and this is what holds it to one. A circle has no start and a traced surface's place
is two numbers (**E040**). A number `coincident` has no slot for is **E040**.

**Sheets: developable panels** **[0.192]**. A set whose body draws its point on the ruling between
a point `m` of a path `a` and a point `n` of a path `b`, where one plane `T` touches `a` at `m` and
`b` at `n` (§9.2, `T tangent(at: m) a`), `b` running through `T` the way `a` does (`sense: same`) —
the body `std.panels.Developable(a, b)` states, and any body that says what it says — is a
**sheet**: the developable panel one plane touches along each straight ruling. It is **recognised by
what its body says**, not by its name, and built exactly: the ruling at each place is where `det(a′,
b′, b − a) = 0`, followed along both rails at once from a home, of the two roots there the one of
`sense: same` (the other is the crossing ruling, a bow-tie that cuts through itself). At a
**corner** of a chain the plane *supports* the path, lying between its two one-sided tangents, so
the rulings **fan** from the corner; a rail's **end** is a corner whose other side is open, and
where the regular rulings reach one rail's end before the other's, that end's fan takes the rest.
Two closed rails make a **band**, which must come round to its home ruling once round `a`.
**Refused**, said once at each use (**E080**, naming the place on `a`): rulings that fold — one rail
would run back, as where the panel turns flat along a ruling and the two families of planes touching
both rails cross; a ruling along a rail's tangent; no ruling of `sense: same`; a band that does not
come round; one rail closed and one open. A rail that is no path is **E040** where the panel is
used. **Its sides** are read as its body orients it: its normal is `a′ × (n − m)`, so its `outside`
is the order of the rails, and the other order turns it. `q distance(<= d) S` — the
offset idiom above — is the **band** along the normal from the panel to `d`, measured from a foot on
the panel, so **square at its edges** (past the sheet's edge there is no foot); `side: inside` the
band the other way. `solid(…)` of a band is the sheet: its faces `inside`, `outside`, `a`, `b`,
`start` and `end` (none of the last two on a band that closes), faceted from its rulings, so its
volume, mesh, glTF and STL are read as any solid's; STEP refuses it, once (§6.9), until its ruled
walls are written exactly. `{ q | q distance(<= d, side: outside) S }` is its layer `d` out. A distance from a sheet
other than a band's (no probe, no `side:`, an equality) is **E040**.

**A sheet laid flat** **[0.192]**. `flat := std.panels.Development(S, s, d: d) in P` is the layer
`d` out along the normal of a sheet `S`, laid in the plane `P` the instance is drawn in, **outside
up**, from its **home**: the ruling through `s`, a point on `S.a` (a band's seam). Its body states
an isometry along rulings and nothing else — each ruling as long as its image, each rail as fast as
its image (`rate(f over u) equal rate(mo over u)`, §6.5), `a` meeting each ruling at its image's
angle — and since the strip between two neighbouring rulings of a sheet is planar, those rows lay it
flat congruent; the core integrates them exactly over the panel's running number (the two rails' arc
lengths together, so it does not stall where one rail stands still), and the march of the body's
own rows agrees with it. It makes `flat.a` and `flat.b`, curves of `P` (the laid rails, over `t`
from 0 to 1, the panel's start to its finish), `flat.f` and `flat.g`, the home ruling's ends —
drawn points of `P` — and the end rulings `flat.start` and `flat.end`, a band's `flat.seam` and
`flat.seam_end`. The instance is a figure with **three freedoms** (four coordinates, one length),
placed by relations as any drawn figure; relations read its curves as any curve of the plane. The
other face up is the rails given the other way round. A development of a set that is no sheet is
**E040**; one whose panel cannot be built is **E080** at the development, said once.

*Non-normative:* `std.sets.Sphere`, `std.sets.Cylinder` and `std.sets.Cone` are sets. A set drawn by
tracing its points, other recognised shapes (a line as two planes met), and sets bounded by
inequalities other than an orientation (rays) are not part of this draft (#109): a bound outside a set body chooses a
root (§9.6), and one inside a body makes the set a region (above), but a contact's interval
(**[0.192]**, above). A derivative row has no flat spelling, so a program lifted from a sketch
(`to_program`) keeps a tangency's contact and says nothing of the tangency.

## 7. Ports **[0.13]**

**Retired.** Everything an instance makes is reachable by its dotted name — `inst.p` for a point of the body, `inst.sub.p` for a nested instance's, `inst.s[0].p1` for one inside a block's copy — so a port was a second name for a thing that already had one (bmander/geomsolver#47). Its three forms are written as what they were:

| was | is |
|---|---|
| `port lo: point hint((0, 0))` | `lo := point hint((0, 0))` — a declaration of the body |
| `port hub = c` | nothing; the caller writes `inst.c` |
| `port p = (xexpr, yexpr)` | `p := point(x: xexpr, y: yexpr)` — a computed point (§6.5) |

`port` is a name as any other **[0.395]**. Aliasing is untouched, being a property of argument passing and not of ports (P1): passing one instance's entity to another as an argument still merges the two into one alias class.

*Non-normative:* joints between components are ordinary constraints written at the assembly site, e.g. `gear.hub coincident shaft.j3`. The language deliberately has no "connect with joint" primitive.

---

## 8. Instances

```
t := Tooth(root, tip, slot: tau/N)
```

Instantiation elaborates the named component's body into the current scope with formals bound per §4.1. Instance elaboration is recursive. **[0.75]** A component may instantiate itself, directly or through other components: the call is elaborated as any other, under the instance's own name, so each level is named under the one that made it (`d.s.m`, `d.s.s.m`), and a `when` over the numbers the call gives ends it (§12.9). Elaboration is a function of those numbers, so a call given **the numbers its own expansion was given** — every formal of a number type bound to the same value, or none at all — makes every choice the same again and never ends: **E003**, at the call that closes the cycle. So is one nesting deeper than the implementation elaborates (bounded, since a document is untrusted input); *before [0.75] every such call was E003.*

```solvent
component Half(a: point, b: point, len: Length, n: Int) {
  m := point
  a horizontal m
  a distance(len / 2) m
  when n > 1 {
    s := Half(a, m, len: len / 2, n: n - 1)   // d.s, d.s.s, … and no deeper than n
  }
}
```

*Non-normative:* recursion is for what is *defined* by itself — a subdivision, a fractal, a tree. A run of alike copies is a `repeat`, and stays shallow however long it is; a recursion nests a level per call.

**[0.167] The frame an instance stands in.** An instance stands in the frame its call stands in: the innermost frame of the `in` blocks around the call, or of an `in f` trailer on it, and where there is none, its parent instance's — so an instance at the root stands in the world. A frame here is one the document declares bare, `f := frame` (§6.7), or a reading of one at an instant; **a plane is no frame**: `x := Tooth(…) in top` puts the instance's declarations on `top` (§6.7) and changes nothing about what its body's `std.front` names. The body's standard datums are the frame's (§5): the world's at the root. **[0.169]** Under a frame `f` they are `f`'s own, and they **agree with its coordinates**: a point `in f` at `(x, y, z)` stands at `std.origin + x·std.x + y·std.y + z·std.z` of them, so a frame at the world's attitude and origin has exactly the world's datums. They are made once a frame, when a body standing in it first reads one, stand where the frame stands and add no freedom; reading one names the frame's axes as `f.u` does, so a frame declared bare is placed by relations on `f.u`, `f.v` and `f.origin`, or its freedoms are reported. They stand at the frame's rest pose, and what the body declares rides the frame by the rule for what is declared under `in f` (§6.7), so an instance in a frame with a joint moves whole, and in nested frames an instance stands in the innermost, which rides those outside it. *Non-normative:* the rule is what makes a definition about its own frame — a body solved in a frame moved by a rigid motion is the root's solve moved by that motion, by construction rather than by a check. A frame's axes start as the world's, so a relation that leaves one either way round (`f.u parallel l`) takes the nearer; a mate is written so that the nearer is the one meant.

**[0.171] An instance is a frame.** An instance has its own frame. From outside, its datums are `b.std.x`, `b.std.y`, `b.std.z`, `b.std.back`, `b.std.front`, `b.std.top`, `b.std.side`, `b.std.up` and `b.std.origin` (§5): the datums its body reads as `std.*`. **Once anything outside reads them, the instance stands in that frame** — a frame of its own, declared where the call is, in the `in` blocks around the call and its trailer, so it rides the frame its call stands in (§6.7) — and the frame is placed by relations on those datums:

```solvent
cyl := components.cylinder.Cylinder(fw: z - D / 2)
cyl.std.origin coincident piv
cyl.std.y parallel pin.plane.normal
cyl.std.x perpendicular rod
```

- **Lazy.** Whether an instance stands in a frame of its own is read off the text, whatever order it is written in: the body declaring the instance and every body around it are read for a written path naming the instance and then `.std.` and a datum. An instance whose `std` nothing outside reads stands in the frame around its call, exactly as through 0.170. **[0.185]** A statement written with a relation word reads what the word's body reads of what it is given (§9.9): a body reading `g.std.D` of an operand or an entity parameter `g` reads the datums of the instance the use gives for `g`, through any word the body uses in turn, so `d seats(turn: 15deg, up: std.z, east: std.x) b` places `d` as the three relations of its body written on `d.std` would. *Through 0.184 such a use was refused, its operands said to be of no known kind (**E040**).*
- **Square by construction.** The frame has six freedoms, not a bare frame's seven (§6.7): the instance owns `std.x ⟂ std.y`, so no relation on `std.y` can shear the body. Left unplaced, its freedoms are reported under the instance's own name, `cyl.attitude` and `cyl.origin`.
- **Rides the frame around its call.** Its axes and origin start where that frame stands (at the world's, where there is none), and what the body declares rides it, so a joint outside carries the instance whole (§8 [0.167]).
- **Refused where it would place nothing.** An instance whose body reads no standard datum — nor the body of any definition it calls — is placed by its arguments (`ConRod(crank.pin1, end.bore)`), so reading its `b.std` is **E111**. Read by a relation word's body, it is **E111** where the word is used. A path past `std` that names no datum is refused as any member nothing made is.

*Non-normative:* this is `in (f := frame) { b := … }` with `b.std.*` read as `f`'s datums and `f.u perpendicular f.v` written by the instance — the mate, without the frame's name. A mate that leaves an axis either way round takes the nearer root, as a bare frame's does.

**[0.189] An instance's numbers.** From outside, `b.n` names a number of the instance `b`: a numeric formal — the number the call gave it, else its default, else the unknown it is left as (§5) — or **a number its body defines**, a value (`top := …`), an input with a value, or a group's member (`b.dims.inner`), worked out from what that call gave it. A path reaches through an instance the body writes, `st.base.top`; a `when`'s numbers are its own, and a body's geometry is named by its path as before. It is read as the body's own values are, in a definition, a dimension, a condition or another call's argument, and the body that writes the call is a set (§6.3): a definition above the call reads it, and one the call's arguments read that reads it back is **E041**. A number its call leaves it unable to work out — over an unknown other than by scaling and offsetting it, or reading what its body cannot reach — is **E103** where it is read. **[0.281]** An instance handed on carries them: a component given it as a `group`, or as what an interface asks for, reads `post.top` through the formal, as it reads the numbers its call gave it, and may hand it on in turn; one that does not work out is said at the argument. So a number about an instance is written once, in its component, and read where it is wanted:

```solvent
component Shield(s: ShieldSizes, u: UnoSizes, h: HeaderSizes) {
  top := u.pcb_t + u.socket_h + h.body_h + s.pcb_t   // its top face, up from the Uno's underside
  …
}
shield := Shield(shield_dims, u: uno_dims, h: header_dims)
shield_z := uno_z + shield.top
```

*Through 0.188 only a formal was read so (`ball.r`), and only by statements: a definition reading `ball.r` was **E103**, and a number the body defined had to be worked out again outside it.*

### 8.1 Groups of arguments

```solvent
unit mm
use std

sizes := {length: 20mm}
layout := {frame: axes.axes, ax: axes.u, origin: o}

component Bar(layout: group, dims: group) {
  tip := point hint(at: layout.frame, (dims.length, 0mm))
  ax := line(layout.origin, tip)
  ax parallel layout.ax
  length(dims.length) ax
}

in std.front {
  o := point
  fix((0, 0)) o
  q := point
  fix((30, 40)) q
  axes := std.Turned(o, q)
  bar := Bar(layout, dims: sizes)
}
```

**[0.35]** `NAME := {member: VALUE, …}` bundles named numeric values, entity references, and
nested groups. A brace straight after `:=` opens a group, never a body: its members are separated
by commas and may run across lines, as an argument list's may. **[0.36]** A member's value may
itself be a group in braces, `design := {bar: {at: o, size: {length: 2cm}}}`, to any depth: its
members are the enclosing group's under the member's name (`design.bar.size.length`), and the
member is a group in its own right, which a call may be given (`Bar(design.bar)`). Written in
place or defined by name and referred to (`bar := {…}`, `design := {bar: bar}`), a nested group
is the same group. Members are required to have labels; duplicate members and cyclic definitions are
errors. Numeric members retain their dimensions. A group creates no geometry, solver variable,
or constraint. Geometry members are aliases to existing geometry, including subentities and
members of repeated instances; grouping does not copy or solve them separately.

A `group` formal is required and accepts a group or a component instance. Passing an instance
exposes its geometry by the same dotted paths available at the assembly site: `layout.origin`,
`layout.bank[0].pivot`. Parameters inside the layout instance are local; use an explicit group
for numeric values. Groups may be passed positionally before labels or by label. A component
may forward a group or select a nested group for another call. A missing member is an error,
not an implicit solver unknown. An untyped `group` formal's member types are what the
component's uses determine; there is no nominal record type or new solve boundary.

**[0.184] A group is a value.** `small := sizes`, where `sizes` names a group — the file's, a
group formal, a nested one (`design.bar`) or a used module's (`engine.dims.handle`) — names the
same group: its members, numbers and geometry, read through either name, and either may be handed
to a `group` formal. It is an alias and makes nothing. **A group may be written where a `group`
formal takes it**, as a number's expression may be written where a number is taken:
`Bar({length: s.length + 2 * o, origin: o})` is the group the braces hold, its members read in
the caller's scope, nested in place as any group's may be. A formal typed by an interface judges
it at the argument as it judges a group named (**E103**). Braces given to a formal that takes no
group are **E103**. And **what a body reads, it hands on**: a group among the constants of the
body's file (§5) is a group argument inside the body, `Disc(sizes)` as `sizes.r` is a number
there, under the file's name for it — its own, a used module's by its path, or one its `use`
imports bare — unless a formal or a name of the body hides it. A group read where a number is
wanted is **E103**, said as a group (`` `engine.dims.handle` is a group, and a group is not a
number``). *Through 0.183 a group could be named only by braces after `:=`, a call was given only
a group's name, and a body could read its file's group member by member but not pass it.*

**[0.84] Interfaces.** A group's shape may be named, and a formal typed by the name:

```solvent
interface Size { length: Length }
interface Layout { origin: point, ax: line, size: Size }

component Bar(layout: Layout) {
  tip := point hint(at: layout.ax.p2)
  tip in layout.ax
  layout.origin distance(layout.size.length) tip
}
```

`interface NAME { member: type, … }` stands at the top of a file, as a component does; its
members are separated by commas or line breaks, and each type is one a formal may have but
`Side` (a group holds no side), or another interface, which nests. A formal typed by an
interface is a `group` formal in every respect but two. **The call gives every member, each of
its type**: a number of the member's dimension (a bare number fits, as in any slot, §3.3), an
entity of its kind (`path`: any of a path's kinds), a set, a group or an instance — of the nested
interface's shape where one is named; a member missing or of another type is **E103** at the
argument, one the instance given does not give (§8.3) **E101** there, and the body's reads of a member
missing are not said again. Whatever else the actual carries is allowed. **The formal is a group
of its own, holding only what the interface declares**: `layout.size.width` above is **E101**
where it is written, a reference, a number in a dimension or an argument handed on alike; a
declared member's own fields (`layout.ax.p2`) are its own. The checks are structural: an instance
conforms by having the members, and nothing says which interfaces it is one of.

Handed on whole, the formal is that group and no more: to a formal typed by another interface it
has only the members its own declares, and to an untyped `group` formal the same — a body may pass
on only what it was promised, so the interface is all a reader of the component need know of what
it needs. An interface names no solve boundary and makes nothing.

A module exports its interfaces as it does its components: read by the module's full path
(`spiral.Gear`) or imported bare (`use spiral (Gear)`, §14.4). Two interfaces of one name in one
file, or an interface named as a component of its file, are **E071**; a member declared twice is
**E001**; a type that names no interface where it is written is **E101**; an interface holding
itself through its members, which no group could be, is **E003**. A name that is one of the
language's own types (`Length`, `point`, `group`) is no interface's.

Curves compiled over a component still require fixed scalar or entity formals. A group has no
fixed coordinate layout, so its needed members must be passed individually to a traced component.


---

### 8.2 Every definition is a function of its arguments **[0.162]** **[0.176]**

```solvent
component CommonTangent(a: circle, b: circle) {
  in a.center.plane {
    s := point hint(at: a.center, toward: b.center, by: 0.1, turn: 90deg)
    e := point hint(at: b.center, toward: a.center, by: 0.1, turn: -90deg)
    run := line(s, e)
    s in a
    e in b
    run tangent(at: p1) a
    run tangent(at: p2) b
    ccw(a.center, b.center, s)
    ccw(a.center, b.center, e)
  }
}
```

**[0.176]** A braced definition is a function of its arguments and of the frame its instance stands in. Every one is held to it; there is one definition form, and no keyword marks the promise. `part Name(…) { … }`, which made it in 0.162–0.175, is refused (**E100**, naming `component`); `part` is a name like any other. A set family (§6.21) makes no rows and a relation word (§9.9) states facts about its operands by design, so neither is held to it. Holding a definition to it changes no number: it is instantiated, flattened and solved as before.

A drawn instance — a **part** — has **its own unknowns** and **inputs**:

- Its own unknowns are the numbers of what it makes, the numbers no entity owns that its rows read (a contact's place), and the numbers its body leaves unknown (a formal of an instance inside it left unbound).
- Its inputs are every other column its rows read: what it was given, and the placement of the frame it stands in — an `in` frame, an instance's own frame (§6.7), or the world.
- A numeric formal of its own that the call leaves unbound was given by nothing. Its rows may determine it, as an output of the instance; one they leave free is the instance's **exported freedom**, an unknown of the parent (a crank's angle).

Its **rows** are those its body states, nested instances' included, and the rows that tie what it makes to the frame it stands in: a point's lift into its plane, a plane's axes through its origin, a twin's tie. A row that places what another instance made is that one's, whatever of this one's it reads: the lift of a point another draws in a plane this one made is the other's. A claim, a claim block's witness and a bound state no row. Two rules are held over the structure of those rows, the inputs held, in every drawn instance:

- **Its own rows place what it makes.** A maximum matching of its rows on its own unknowns MUST cover every unknown. One left over is **E108** at the definition, naming what it moves. A parent's statement over an instance's outputs is a row of the parent, so it never completes the instance from outside. A freedom an instance leaves is a formal instead, which the parent binds or leaves unknown; a flow's home (§6.5) is said `initially` in its own body, from formals the parent binds.
- **It states nothing about its operands alone.** A row reading none of its own unknowns or unbound formals, or one past what they take (the matching's over-determined rows), is **E109** at the row. Such a fact belongs where the operands are given, or in a relation word (§9.9). **[0.384]** A row a declaration builds that the others imply at every pose, as the last of a ring of arcs about one centre is, is counted neither here nor as placing anything.

A root among several is chosen by a stated orientation (§9.6) or a bound, never by a seed alone; *non-normative:* the reference implementation's lint (**W207**, advice) names a definition whose rows it finds another pose for that its stated choices admit. Neither rule reads the numbers: an instance singular at its inputs is the diagnosis's to report, on the solved pose. Each fault is said once for its definition, against its first instance. *Non-normative:* an instance is what a solve through boundaries would treat as a child, and what evaluating a definition once per binding of its arguments rests on (`docs/parts-plan.md`); the reference implementation solves it flat.

**[0.177] One figure, many placements.** An instance is **closed** when its only geometric input is the frame it stands in: its definition is no set family, every formal is a number or a group carrying numbers alone, each is given a number known before the solve, and its call is drawn in that frame or one of the frame's datums (`std.front`, …, the plane its `std.origin` is drawn in), or in no plane at all. A closed instance's **binding** is its definition and its arguments, by value. What a closed instance makes is a function of its binding read in the frame it stands in: two closed instances of one binding are one figure, each placed by its own frame. An instance declared in a `ring` stands in its copy's frame (§12.5), so the copies of a ring's instance are one binding under N placements. *Non-normative:* the reference implementation evaluates a binding's solids once — their exact B-rep and their mesh — and places each instance's by the motion carrying one frame onto the other, keyed by the binding and never by what it evaluated to; the solve is untouched, every instance's interior flat in its parent's, and no solved position changes.

**[0.178] A mirrored placement.** A closed instance's call MAY end in the trailer `mirrored(P)`, `P`
one of the words `front`, `top` and `side` — the body's own datum planes, named by word as `sense:
cw` is, since the three differ by a half-turn and only the body's own plane says which hand is
meant in its terms; any other word is a syntax error. The instance is then its binding reflected
in the plane `P` of the frame it stands in, which reverses that frame's axis square to it (`y`, `z`
and `x` respectively), and every frame stays right-handed: no row reads a reflected datum. Its body
is solved as its **preimage**, where the same instance unmirrored stands, so its rows, freedoms and
diagnosis are that instance's and its names are its own. What it publishes is its **image**:

- every entity its body makes, read from outside the instance, is that entity reflected — a point
  drawn in one of the frame's datum planes the same two numbers in that plane's image (the plane
  over the frame's axes, the reversed one reversed), a point drawn in the frame its three numbers
  there with the reversed one negated, a circle's and an arc's radius its own (an arc still runs
  counter-clockwise in its plane's own coordinates), a line and a curve over its points' images;
- `b.std.D` read from outside names the image's datums, so `b.std.x × b.std.y = −b.std.z`;
- every solid it makes is the solid its preimage makes, reflected in that plane.

The image is linear in the preimage's numbers, with weights ±1, wherever the frame stands, so a
mirrored instance placed by mates is held as its preimage would be. A mirrored instance MUST be
closed: one given an entity, a group carrying one or an unknown is **E112**, since what it was
given would, reflected, no longer touch it. In this draft **E112** also refuses a mirrored instance
declared in a `ring` or in another mirrored body, and a body that declares a frame, a curve or a
motion, or — where the instance stands in a frame of its own — a plane or an axis, whose numbers
are the world's and whose image is then no linear function of them. **[0.238]** Where the instance
stands in the world, a plane and an axis at rest that its body declares are reflected with it, their
origins and directions with the reversed number negated, and so is a spline over points in space or
a sheet, over their images. A document that writes no `mirrored` elaborates as before. *Non-normative:* the reference
implementation derives the image's numbers from the preimage's, owning no column, draws the image
and not the preimage, and evaluates a mirrored instance's solids as the binding's — a left and a
right of one binding are one evaluation — reflected by an improper rigid motion: the B-rep's faces'
senses turned and its loops walked the other way round, each surface placed right-handed again, the
mesh's winding turned where it is written.

**[0.238] A named thing mirrored.** `NAME := REF mirrored(P)`, `REF` a point, a line, a spline, a
sheet (§6) or, **[0.310]**, an arc, a circle, a solid or an instance the body has and `P` as above, declares its image in the world's datum plane `P`: a line
between its ends' images, a spline over its control points' images with its knots and weights, a
sheet whose rails are its rails' images — so `NAME at v` is the image of `REF at v`. The image's numbers are its source's with the reversed one negated, so it adds no unknown and no
equation; both are drawn. A point's image is one point however many things are read over it, and a
point a `fix` holds on the mirror is its own image, so a sheet and its image share the points they
meet at. It is **E112** of anything else (a face, a plane, a motion), in a plane's `in` block, and in a body
that stands in a frame of its own or is itself mirrored, whose datums are not the world's.

**[0.310]** A circle's image has its source's radius, and an arc's is the reflection of the arc its
source is, whichever way that runs in the plane the image is drawn in. A solid's image is the set
of its points reflected: the solid as every statement of the document leaves it, a proper B-rep
evaluated from its source and owning nothing. **An instance's image is the image of what it drew**:
for each point, line, arc, circle, spline, sheet and solid its body made, or was given under a
formal's name, `NAME.path` is the image of `REF.path`; what has no image by name has none under
`NAME`. It need not be closed, since what it was given is reflected with it, and it is not an
instance: it has no arguments, no binding and no rows, and a solid of it is a part exactly where its
source's is. An image MAY be mirrored again. It is **E112** of an instance that draws a curve given by a rule, a
surface or an envelope, which this draft does not reflect, and of one that is, or holds, a
mirrored placement ([0.178]), whose names are its preimage's. *Non-normative:* the reference
implementation builds a swept body once and reflects the build, and in this draft refuses at its
export a body cut by the image of a sweep itself.

---

### 8.3 What a component gives **[0.415]**

```solvent
interface Spigot { front: face, pilot: face }

component Propshaft(rear: Flange, front: Flange)
    gives (rear_face: Spigot, yoke: solid, length: Length) {
  …
  rear_face := {front: rear_flange.front, pilot: rear_flange.pilot}
  …
}
```

A component says what it gives after its formals and before its body: `gives (name: type, …)`, each type one an interface's member may have (§8.1), each name one its body defines or one of its formals. It is the other half of a typed formal, which says what a component takes. **[0.417] A component that says nothing gives nothing**: from outside, an instance of it has its own frame alone.

- **From outside, an instance has the names its component gives**, and its own frame, `shaft.std` (§8). Any other is **E101** where it is read: what its body makes, a part of it at any depth, a number its call or its body gives it, in a relation, a definition, a dimension, an argument or a curve. `gives ()` says what no clause says. Each instance on a path is read by what its own component gives.
- **A name is given as far as its type goes.** One given under an interface has that interface's members and no others, and so has it wherever it is handed on: in a group, or to a `group` formal. An instance so given does not give its insides.
- **A solid given is given whole.** Past a name a component gives or an interface's member, typed `solid`, there is no face to read by a path, and `g.body.top` is **E101** whatever the body of the part calls `top`. A face of it is given as a member of a group, typed `face`: `end := {seat: body.top}`, given as a `Seat`. **[0.417]** So it is past a formal typed `solid`, whatever it was handed; a component that draws on a face or rounds an edge takes the faces. The set of its faces (`b.faces`, §6.21), its boundary and the body of an instance (`.body`) are the solid's own. What a point, a line, a circle or a plane has of its own (`l.p1`, `c.center`) is read past it as ever.
- **It is held to its text**, whether or not anything draws the component: a name neither its body nor its formals have is **E101** at the name; a `Side` is **E103**; a name given twice is **E001**. Its types are held to what each instance makes, as an argument's members are to an interface, and a failure is **E103** at the clause, said once however many instances there are.

**[0.416] A file's `preview` (§14.4) reads its own file's components whole**, as their own bodies do: in a relation, a number, a call or a block written there, an instance of a component the file defines has every name its body has. This is where a part is inspected. A component of another file is read there by what it gives, whether the preview draws it or a component of the file does. What the preview hands on is read by what takes it as it would be anywhere. A statement of the file beside the preview reads by what is given, as a document using the file does, which has no part of the preview.

- **[0.417] A name made in the copies of a block** (`ring`, `repeat`, `cycle`) may be given: every copy is of the type, and is read by its index, `pattern.hole[2]`.
- **[0.417] A name made under a `when`** may be given, where it is geometry or a group: every instance has what its component gives, so an instance whose conditions make none is **E103** at the clause, said once. Where each of several cases makes the name, one is always made.
- **[0.417] A set of faces** (§6.21) is given as a `face`, as it stands wherever a face does, and **a point traced over two numbers** (§6.5) as a `surface`.
- **[0.417] A number worked out in a block**, a `when`'s or a repeating one's, has no value outside the block, in the component's own body either, and giving it is **E103**: work it out beside the block.

**[0.417] A set family** (`component Rod(…) gives (about: line, r: Length) := { p | … }`, §6.21) gives by the same clause, before its `:=`: its formals, and what its braces make beside the set's point. The instance is the set, and its boundary, its faces and `.surface` are the set's own and need no giving. A function of numbers is a number, and has no such clause.

The component's own body reads all of it, and so do the report, a drawing (§13.2), an export and an editor. It adds no unknown and no row, and moves nothing.

*Non-normative:* a part that gives only the faces, axes and numbers its neighbours join to may be redrawn inside and break nothing that uses it. A component whose instance is never read needs no clause.

## 9. Constraints

### 9.1 Equational form

```
<expr> == <expr>
```

The reference implementation does not yet parse an equation statement; a relation is written in §9.2's form. Both sides are dimension-checked. The residual is `lhs − rhs` (componentwise for future vector expressions; in this draft `==` applies to scalar-dimensioned expressions and to `Point` via `coincident`, §9.3).

### 9.2 Operator form **[0.7]**

> **Every constraint is written as a prefix or an infix operator.  `name(args…)` is retired.**

Where a constraint needs more than its two operands — a number, a selector, a third entity — those go in parentheses **on the operator**:

```
horizontal line1                    point1 horizontal point2
radius(25) circle1                  point1 distance(1' 3") point2
length(6) line1                     point1 symmetry(line1) point2
length(w / 2) line1                 point1 distance(60, along: u) point2
fix((0, 0)) p1             l1 angle(30) l2
fix(r == 25) c                      line1 tangent(side: left) circle1
```

**The type system already has this shape.** Every constraint a person writes has 1 or 2 entity slots, always first in spec order: 1 for the prefix words (`radius`, `length`, a cone's `angle`, `fix`), 2 for everything else, and 3 for symmetry alone — which the parentheses absorb exactly as proposed. So "two operands, the rest in parentheses" is a *description* of the library rather than a rule imposed on it.

What goes in the parentheses is a short list:

- **the number**, which may be an expression exactly as elsewhere: `distance(80)`, `distance(w / 2)`, `distance(1' 3")` — **[0.41]** it names nothing; a name is `w := 60` (§6.3);
- **a selector** — `side: left`, `at: start`, `external: true`, `along: u`. **[0.17]** A selector's *key* must be one the word has (a slot of the settled kind), and its *value* must be one of the words that slot takes — **[0.46]** `along:` takes a word or a reference to an axis or a line, a name outside its words being a reference (§9.3), and **[0.365]** a word that is also the name of a line or an axis where the statement is written, a formal so typed included, having two readings — both **E040**, at the key. Neither was checked through 0.16, and both failures were silent: a mistyped key was dropped and the statement settled without it, and a word outside the set fell through to whichever reading the implementation tested for last, so `at: banana` meant `end`. An implementation MUST publish each slot's vocabulary in its registry, so that a front end offers what the core accepts rather than keeping a second list;
- **the third entity**, for `symmetry`, and **[0.46]** the direction of `level`, which may be a word of `along:`'s (`level(v)`) and is the way the two points have **no step** between them: `p level(v) q` is one height, `p level(u) q` one straight above the other;
- **[0.117] pairs**, for `mapped`: `from -> a`, a point of the source and where the map takes it, two or three of them;
- **a pin**, `t == 0.4`, for a slot the constraint owns. Its *seed* is the trailing `hint(t: 0.4)` where every seed in the language is (§4.3). **[0.39]** A pin to an unknown — `t == s` over `param s: Angle` (§3.3, §6.3) — does not hold the slot at a number: it makes the slot's unknown **that one**, as a dimension reading it is written in it, and every contact pinned to the same unknown owns it. Inside a component the unknown is a formal the call left unbound (`leg.s`). **[0.41]** A pin to a name nothing declares is **E101**. **[0.257]** A pin that is a number times an unknown plus a number (`t == s + 120deg`, `t == 2 * s - 30deg`) ties the slot to it: its value is worked out from the unknown's, and no equation is added; any other expression over an unknown is **E103** (through 0.256 only the bare name was shared). Only a curve contact's parameter (`t`) can be, and only by contacts on the **same** curve — two curves have two intervals, seams and speeds — so a contact on another curve pinned to the name is **E040**; **[0.82]** a fraction of a line's run or an arc's turn has one interval on every run, so it is shared by contacts on any lines and arcs, and with no curve's parameter, and so is a `fix` pinned to one, since `fix` holds a number. **[0.41]** The shared unknown is seeded where it is declared; a `hint(t: …)` beside a pin to it is a second seed, **E040**. **[0.270]** The unknown is a number the dimensions read as well (`radius(24mm - 12mm * s) c`), one unknown, where it is declared the kind of number a place there is — what a traced curve runs over, else a bare number — and **E040** where it is not.

| word | fixity | operands → constraint |
|---|---|---|
| `in` | infix | **[0.413]** (point, X), the point is one of X's. X a line: the infinite line through its two points; an axis: its line; a circle: the whole circle; an arc: the arc alone, from its start to its end; a spline or a curve: the piece drawn; a plane (§6.7); an envelope (§6.15.2, §6.15.3) or a meshing (§6.15.4); a set, a face or a solid (§6.21). (line \| axis, plane), all of it. In the parentheses, the place: `t == τ`, `t in (a, b)` **[0.192]**, `about: ax` **[0.266]** (§6.21). `not in` takes a set with an inside |
| `coincident` | infix | two like things: (point, point), **[0.311]** (line, line), **[0.44]** (line, axis), **[0.43]** (axis, axis). **[0.413]** A point and what it is in is `in`, and by this word **E040**. **[0.32]** Not (solid, solid): the body rule's union is `union` (§6.9) |
| `cut` | infix | **[0.18]** (solid, solid) — the body rule's other half (§6.9), and no constraint at all |
| `distance` | infix | (p, p); **[0.46]** +`along:` an ordinate — an axis or a line, or **[0.92]** the view's `u`/`v` for the run and the rise (`right`/`left`/`up`/`down` with the sign said); (p, line); **[0.323]** (p, axis), in space whatever view `p` is in, a magnitude with no `side:`; (line, line); (circle, circle); (p, plane) with `along: u`/`v` for signed ordinates from the plane's origin, or **[0.24]** `along: n` for the signed distance along the plane's normal, in space; **[0.42]** (plane, plane), the second's origin along the first's normal (§6.10) |
| `tangent` | infix | (line, circle); +`at:` for a tangency at a named end, **[0.312]** and `side:` beside it for the orientation, `ccw(l.p1, l.p2, c.center)` or `ccw(l.p2, l.p1, c.center)`, no equation; (circle, circle); (arc, line); (spline, line); (curve, line), §6.5 — **six**; **[0.79]** (spline, curve, circle, arc or line; line) +`at: m`, a point held on the first: the tangent there, one equation reading the place of `m`'s contact — three more, and `parallel`; a line and a spline or a curve either way round; **[0.49]** (line, set), a contact on the line in the set and the body's derivative along the line; **[0.51]** (set, set) with the point in the parentheses, `k1 tangent(at: M) k2`, one tangent space there (§6.21); **[0.90]** (envelope in space; line, axis or plane) +`at: m`, a line in its tangent plane or a plane touching it at a point held on it (§6.15.3); **[0.124]** (circle or arc; line) at a point of the round — `at: m`, or the arc's end a chain's joint names — where the line is not drawn in the round's plane: the line's direction in the round's plane and square to the radius there, two equations, so a straight between bends in two planes touches each (§6.9); **[0.192]** (plane; line, circle, arc or curve traced in space) +`at: m`, a point held on the second: the plane through `m` holding the path's tangent there — a line held whole, a round's tangent, a traced curve's rate (two rows each, `m` in the plane and the tangent); at a corner or an end the plane *supports* the path, between its one-sided tangents, which a panel's body reads (§6.21); `sense: same\|opposite`, how a second path runs through a plane a first touches, is read between the two in a sheet's body alone (**E040** of one plane and one path); a curve drawn in a view is **E040** |
| `equal` | infix | (line, line) a length; (circle, circle) a radius |
| `curvature` | infix | (spline, circle), (curve, circle); **[0.90]** (envelope in space, circle or arc) +`at: m`, the osculating circle of its section by the circle's plane (§6.15.3) |
| `horizontal`, `vertical` | prefix, infix | the standard library's relation words (§9.9), **[0.408]** of a line as well as **[0.48]** of a pair of points: `level(v)` and `level(u)` between the line's ends, or the two. `use std.place (horizontal, vertical)` |
| `level` | infix | **[0.46]** (p, p), the direction in the parentheses — an axis, a line, or the view's word; (p, plane) with `u`/`v`, from the plane's origin |
| `angle` | infix | (line, line); **[0.27]** (line, line) with a second pair in the parentheses, `l1 angle(l3, l4) l2` (§9.4); **[0.42]** (axis, axis \| line), (line, axis), the unsigned angle in space; **[0.174]** any of these with `about: a`, the directed turn about axis `a` (§9.4) |
| `radius` | prefix | a circle or an arc |
| ~~`mass`, `volume`~~ **[0.175]**, ~~`area`, `moment`, `centroid`, `centerofmass`~~ **[0.221]** | — | **[0.222]** no words of the language's: `std.measures`'s, each an equation of integrals (§9.12), `use std.measures (mass)`; through 0.221 the language's own (§9.11) |
| `length` | prefix | **[0.90]** a line: the distance between its own ends; **[0.27]** an arc: its length along itself; **[0.53]** a spline: its whole length; a free curve: its own. **[0.90]** `distance` relates two things and `length` measures one: so a word over `g: path` states `g`'s length whatever `g` is given, and `distance(d) l` on a line, the spelling through 0.89, is **E040** naming `length(d) l` |
| `midpoint`, `parallel`, `perpendicular`, `symmetry` | infix | one each; **[0.42]** `parallel` and `perpendicular` also take an axis beside an axis or a line, in space, and (axis, plane) — along the plane, and square to it — either way round; **[0.153]** `perpendicular` takes (line, plane), either way round: the line, drawn in any view, along the plane's normal in space; **[0.43]** `parallel` takes (plane, plane): the two face alike, either way (two rows over their normals; neither's place nor its turn within itself); **[0.90]** `perpendicular` takes (envelope in space, line or axis) +`at: m`, the line along its normal at a point held on it (§6.15.3); **[0.173]** `parallel`, and `coincident` between a line and an axis or two axes, take `sense: same|opposite`, which way the second direction runs (§9.4); **[0.174]** `perpendicular` between two directions takes `sense: ccw|cw` with `about: a`, the quarter turn about axis `a` (§9.4); **[0.220]** `symmetry` takes an axis in its parentheses, `a symmetry(std.x) b`: the half turn about the axis's line, in space wherever the points are drawn, and it places the axis as `coincident` does |
| `regular` | infix | **[0.115]** (envelope in space, solid) +`by:` a solid, written `flank regular(…, by: tool) blank`: the flank's least area factor where the tool cuts it in the blank, a bound or an equation (§6.15.3) |
| `project` | infix | (point, point), each `in` a plane — the two planes are read off the memberships and never written (§6.7) **[0.10]** |
| `mapped` | infix | **[0.117]** (point, point), its **pairs** in the parentheses, each a point of the source, `->`, and where it goes: `q mapped(from -> a, to -> b, third -> c) p` holds `q` where the affine map taking `from`, `to` and `third` to `a`, `b` and `c` carries `p`, `q = a + i·(b − a) + j·(c − a)` with `p = from + i·(to − from) + j·(third − from)`. Two pairs are the similarity keeping the turn (`to` turned a quarter about `from` goes to `b` turned a quarter about `a`), `mirror: true` the one reversing it; three pairs say their turn by where their targets stand. Each side is read in its own plane — `q` and the targets in one, `p` and the sources in one, which may be another (**E062** where either is not) — so a point drawn in one view is carried into another. Three sources standing in a line, or two that are one, are **E061** naming them, where they are held; other than two or three pairs, and `mirror:` with three, are **E040**. **[0.118]** (circle, circle) under two pairs: the circle about the image of the other's centre, its radius scaled by `|b − a| / |to − from|`; under three pairs **E040** (an ellipse). A face carried whole is §6.8. No number: not a dimension |
| `fix` | prefix | the gauge (§13): an entity, and its own numbers pinned whole or by member — `fix((0, 0)) p`, `fix(x == 0) p`, `fix(r == 25) c`, `fix(dir == (0, 0, 1)) t` **[0.34]** **[0.45]** |
| `ccw` | call | three points, all in the parentheses (§9.6) |

The collapses are where the saving is: **`in` is twenty-three constraints, `coincident` eight, `distance` nine, `tangent` six** (in space included, and a set's uses besides, §6.21). `horizontal` and `vertical` are none of them: **[0.408]** each is two relation words of the standard library, of a line and of a pair of points, over `level` (§9.9). `angle` and `radius` keep their own words rather than folding into `distance`, because over two lines a length means a parallel distance and an angle means an angle, and nothing but the number's unit could separate them.

**Operand order carries meaning.** `arc tangent line` is a tangency at the arc's end; `line tangent circle` is the ordinary one. Each named itself before and the order was decoration; as an operator, which side the arc is written on picks the constraint.

**What a word means is the kinds of its operands, and a name does not carry its kind until elaboration** — a name may be declared further down the body (P2) or come from a component. So an implementation MUST settle the word after resolution, and MUST report a pair a word does not relate rather than guessing at one.

**The surface word and the wire name are separate.** An export format's constraint identifier is unaffected by this section; the operator is information beside it.

**`ccw` keeps a call.** Under the general rule it would be `a ccw(c) b`, which reorders three points that are symmetric: the predicate is about the *triangle*, not about a pair with a decoration. The call is a third fixity of the same table — every operand in the parentheses — and not a statement kind of its own. **[0.15]** The gauges and the orientation predicates are entries of the operator table like every other constraint: read by the one relation grammar, so a class, a placement and the chain's lookahead treat them as any other word, and settled by the word alone, since `fix(r == 25) c` names a number and `ccw(a, b, c)` has no operand outside its parentheses. They hold parameters or record a root choice rather than adding an equation, so a `claim` on one is refused (E040): a claim is judged by rank, and they add no row.

**[0.18] The body rule is written in this grammar and is not a constraint.** **[0.206]** Its words are `std.solids`'s, defined over `B and S` and `B or S` (§6.9), the statements they are; what follows is said of those. **[0.32]** `boss union cyl`, `bore cut cyl` and **[0.22]** `tip common cyl` (**[0.85]**; `bound` before) are **Declaration**-class (§4.2): each says what its right operand *is* (§6.9), contributes no residual, and takes no part in a solve, a decomposition or any partition of work. None relates geometry or has a residual to be settled into, so each is read by the word alone. None is in the constraint library of §9.3, and none may be `claim`ed: a claim is judged by rank and these add no row, which is the rule already stated for the gauges. `claim a cut b` and `claim a union b` are refused where they are written, neither being a constraint word. (0.18–0.31 spelled the union `on`, settled by the kinds of its operands; `coincident` between two solids is now refused as any constraint word is over operands it does not relate.)

**[0.24] Across planes, the same word is the relation in space.** A relation's operands are read in the planes their points are drawn in (§6.7). Within one plane it is the 2D relation, and the lift is rigid, so the 2D relation *is* the relation in space. **[0.42]** Where they differ, or where any point stands in space, the word means its relation between the points' lifts: `coincident`, `distance` between two points (the true length), a point and a line (to the infinite line) or two lines (the common perpendicular — a magnitude, **[0.78]** both sides roots, chosen by a bound or the seed), `coincident` a line or a circle, `angle` (unsigned, 0 to 180°), `parallel`, `perpendicular` and `equal` (true lengths), and **[0.25]** `midpoint` (of the line in space) and `symmetry` (the half turn about the line in space, which on the line's own plane is the mirror). No selector says so. `sense:` and `side:` name a turn and a side *in a plane* and are **E040** there (**[0.174]** a turn is named in space once `about:` names the axis it is read about, §9.4); a word that has no meaning in space — `horizontal`, `vertical`, a run or a rise (**[0.46]** a direction named by the view's word, **[0.92]** `u`, `v`, `right`, `up` …: name the axis, `along: std.x`), `tangent` between drawn figures, a curve's contacts — is **E062**. **[0.233]** But a line `tangent` a circle or an arc means its tangency in space: the line in the round's plane, both its ends, and its centre a radius from it — three equations, the contact the foot of the perpendicular from the centre, so it needs no unknown and no point named — and `side:` names the side the centre stands on looking down the round's normal, read off the drawing where it is not said, since which way a round in space faces is no one's choice. A line touching a curve traced in space needs a point of contact, which is an unknown of its own there: the bare pair is refused, saying to hold a point on the curve and write the tangent at it, `m in g` and `g tangent(at: m) l`. **[0.82]** A point at a fraction of a line or an arc (`coincident(t == …)`) is a place in space too: the fraction of the way between the line's ends' places, or of the arc's turn read in the plane it is drawn in. A radius and a ring's width read only radii, which the lift carries unchanged, so they mean the same in any plane; `along: u`/`v`/`n` are measured from a plane in space wherever the point is (§6.7); and `project` relates two planes by definition. A relation over an axis or a plane is in space whatever plane its points are drawn in.

**[0.42] The role rule is withdrawn.** 0.24 read a plane's own datum points — its origin and its `toward` — by what they were related to, because they placed the view on the sheet. A plane has no `toward` and no place on the sheet now; its origin is a point drawn in it like any other.

A chain (§6.6) is the same grammar: a **lone infix statement is a one-joint chain**, and what a chain adds is the corner — which end two links meet at — that an operator between two names cannot know.

### 9.3 Standard constraint library

Residual conventions: points are ℝ²; `×` is the scalar 2D cross product; `∠(u, v)` is the signed angle from `u` to `v` in (−π, π]. In a row in space, capitals (X, A, o_P) are lifts in ℝ³ and `×` the vector cross product; a plane's û, v̂, n̂ are §6.7's.

| Predicate | Residual(s) | Eq. count | Notes |
|---|---|---|---|
| `in(C: Circle, p: Point)` | ‖p − C.center‖ − C.r | 1 | |
| `in(L: Line, p: Point)` | n(L)·p − d(L) | 1 | |
| `coincident(p, q)` | p − q | 2 | for *distinct* entities; see **W100** |
| `distance(p, q) == e` | ‖p − q‖ − e | 1 | |
| `angle(a, b, c) == e` | ∠(a−b, c−b) − e | 1 | signed; see §9.4 |
| `angle(L1, L2) == e` | wrap(∠(dir(L1), dir(L2)) − e) | 1 | directed, mod 2π; see §9.4 |
| `angle(L1, L2) == angle(L3, L4)` **[0.27]** | wrap(∠(dir(L1), dir(L2)) − s·∠(dir(L3), dir(L4))) | 1 | written `l1 angle(l3, l4) l2`; s = −1 under `sense: cw`; §9.4 |
| `length(A: Arc) == e` **[0.27]** | A.r·θ − e | 1 | θ the sweep counter-clockwise from `start` to `end`, in (0, 2π]; a magnitude |
| `parallel(L1, L2)` | sin(L1.dir − L2.dir) | 1 | |
| `parallel(L1, L2, sense: s)` **[0.173]** | wrap(∠(dir(L1), dir(L2)) − θ), θ = 0 under `same` and π under `opposite`; in space two components across â of the turn carrying â onto ±b̂, φ·(â × b̂)/‖â × b̂‖ | 1; 2 in space | written `l1 parallel(sense: same) l2`; the turn's size is the angle between, π where the two run the other way, so that pose is no root; no number, no callout; §9.4 |
| `L -> tangent K` **[0.273]** | atan2(s·r̂·d̂, s·(n̂ × r̂)·d̂), r̂ the arc's radius to the shared end, d̂ the line's direction, n̂ the arc's plane's normal; in space n̂·d̂ beside it | 1; 2 in space | a chain's joint of a line and an arc, either way round; s = 1 where the line runs into the arc's start or out of its end, −1 otherwise; π at a cusp, so that pose is no root; no number, no callout; §6.6 |
| `K1 -> tangent K2` **[0.273]** | atan2(s·((P − c₁) × (P − c₂)), s·((P − c₁)·(P − c₂))) | 1 | a chain's `k1 -> tangent k2`, `P` the end they share; s = 1 where one arc ends there and the other starts, −1 where both start or both end; π at a cusp, so that pose is no root; no number, no callout; §6.6 |
| `perpendicular(L1, L2, sense: s)` **[0.163]** | wrap(∠(dir(L1), dir(L2)) − s·π/2) | 1 | written `l1 perpendicular(sense: ccw) l2`; s = −1 under `cw`; no number, no callout; in a plane, or in space about an axis (**[0.174]**, below); §9.4 |
| `angle(D1, D2, about: A) == e` **[0.174]** | wrap(atan2(â·(d₁ × d₂), d₁ₚ·d₂ₚ) − s·e), dᵢₚ = dᵢ − â(â·dᵢ) | 1 | written `d1 angle(e, about: a) d2`; the turn about â by the right-hand rule, mod 2π, its cut at e + π; `perpendicular(sense: s, about: a)` is it at e = s·π/2, s = −1 under `cw`, no number, no callout; a direction along â reads the half turn; §9.4 |
| `perpendicular(L1, L2)` | cos(L1.dir − L2.dir) | 1 | |
| `tangent(T: Plane, L: Line, at: m)` **[0.192]** | n̂·(M − o_T), n̂·(B − A) | 2 | the plane through `m` holding the line |
| `tangent(T: Plane, C: Circle\|Arc, at: m)` **[0.192]** | n̂·(M − o_T), n̂·(n̂_C × (M − C)) | 2 | the round's tangent at `m`, square to its radius in its own plane |
| `tangent(T: Plane, k, at: m)`, `k` traced in space **[0.192]** | n̂·(M − o_T), n̂·X′/‖X′‖ | 2 | the contact's rate (`rate_held`) and the incidence |
| `supports(T: Plane, into, out, at: j, λ)` **[0.192]** | n̂·(J − o_T), ℓ·n̂·((1 − λ)d̂_in + λd̂_out), λ ∈ [0, 1] | 2 | the plane between a corner's one-sided tangents, ℓ the links' mean length; λ its own unknown; the row a sheet's corner is read by — the recogniser builds a fan exactly, and no statement writes it alone |
| `in(p, L, t)` as a bound **[0.192]** | (p − A)·(B − A)/‖B − A‖² − t | 1 | a contact over an interval, `t in (a, b)` the bound; degree 0 |
| `in(p, k, t)` of an arc, as a bound **[0.286]** | ½ + (φ − φ_mid)/sweep − t | 1 | φ the bearing about the centre, φ_mid the arc's middle, φ − φ_mid in (−π, π]; degree 0 |
| `in(p, s, t)` of a spline or a curve, as a bound **[0.286]** | t_c − t | 1 | t_c the place of the contact stated with it; degree 0 |
| `length(flat.a) == home ruling` **[0.192]** | ‖g − f‖ − ℓ_home | 1 | intrinsic to a development; ℓ_home its panel's home ruling's |
| `tangent(C1, C2)` | ‖c1−c2‖ − (r1 + r2) *or* ‖c1−c2‖ − \|r1 − r2\| | 1 | branch by decoration, §9.5 |
| `tangent(C, L)` | \|dist(C.center, L)\| − C.r; with `side:`, dist(C.center, L) − side·C.r | 1 | `side: left \| right` **[0.17]**; with none said, either side, the start's choice **[0.361]** |
| `equal(e1, e2)` | e1 − e2 | 1 | any matching dimension |
| `midpoint(m, a, b)` | m − (a+b)/2 | 2 | |
| `ccw(a, b, c)` | (b−a) × (c−a) > 0 | 0 | inequality; selects a connected component |
| `in(p, P: Plane)` **[0.24]** | n̂_P·(X − o_P) | 1 | X the point's lift; in space whatever plane `p` is in; `p` drawn in `P` is E061 |
| `distance(p, q, along: t) == e` **[0.46]** | (q − p)·t̂ − e; in one view along its own `u` (`v`) q.x − p.x − e (q.y − p.y); across views (Y − X)·t̂ − e | 1 | t̂ the unit direction of axis or line `t`, signed along it; **[0.92]** `u`, `v` name the points' view's axes |
| `distance(p, t: Axis) == e` **[0.323]** | ‖(X − a) × t̂‖ − e | 1 | X the point's lift, `a` where the axis stands and t̂ its direction; `e ≥ 0`; no `side:`; places the axis, as `coincident(p, t)` does |
| `distance(p, P, along: n) == e` **[0.24]** | n̂_P·(X − o_P) − e | 1 | the ordinate from `P.origin` along `P`'s normal |
| `distance(p, P, along: u) == e` **[0.21]** **[0.42]** | p.x − e; across planes (X − o_P)·û_P − e | 1 | the ordinate from `P.origin` along `P.u`; `along: v` likewise; §6.7 |
| `level(p, q, t)` **[0.46]** | (q − p)·t̂ | 1 | the ordinate's zero, written `p level(t) q`; `p horizontal q` is `p level(v) q` |
| `distance(P, Q) == e` **[0.42]** | (o_Q − o_P)·n̂_P − e | 1 | signed; parallel only where their axes make them so (§6.10) |
| `in(t: Axis, p)` **[0.42]** | two components of (X − A) × d̂ across the axis | 2 | A the axis's place, d̂ its direction |
| `coincident(l: Line, t: Axis)` **[0.44]** | two components of (X − A) × d̂ across the axis, for X each of the line's ends | 4 | A the axis's place, d̂ its direction; a line of no length is still on it; **[0.173]** with `sense:`, the second end's two rows are ‖B − A‖ times `parallel`'s turn from d̂ onto ±(B − A)^ |
| `in(t: Axis, P: Plane)` **[0.42]** | n̂_P·(A − o_P), n̂_P·(A + L·d̂ − o_P) | 2 | the axis lies in `P`: two of its points, L the drawing's extent apart |
| `parallel(t: Axis, P: Plane)`, `perpendicular(t, P)` **[0.42]** | n̂_P·d̂; (n̂_P × d̂) across n̂_P | 1; 2 | along `P`, and square to it |
| `perpendicular(l: Line, P: Plane)` **[0.153]** | ((B − A)^ × n̂_P) across n̂_P | 2 | A, B the line's ends in space, drawn in any view |
| `coincident(t: Axis, s: Axis)` **[0.43]** | two components of (d̂_s × d̂_t) across `t`, scaled by L; two components of (A_s − A_t) × d̂_t across `t` | 4 | one line, either sense; L the drawing's extent; **[0.173]** with `sense:` the first two are L times `parallel`'s turn from d̂_t onto ±d̂_s |
| `parallel(P: Plane, Q: Plane)` **[0.43]** | two components of n̂_Q × n̂_P across n̂_P | 2 | either way round; neither plane's place nor its turn within itself |
| `coincident(l1: Line, l2: Line)` **[0.311]** | n(l1)·p − d(l1), for p each of l2's ends; across views, two components of (X − A) × (B − A) across l1 for each | 2; 4 in space | one endless line, whichever way each runs; two lines that share an end state the other end's row alone |
| `in(L, P: Plane)` **[0.24]** | n̂_P·(A − o_P), n̂_P·(B − o_P) | 2 | A, B the line's two ends, lifted |
| `in(q, S)` **[0.49]** | the rows F of S's body, with q for its point | as many as the body states | §6.21; the geometry the body declares is made once per use |
| `tangent(L, S)` **[0.49]** **[0.51]** | F at a contact X on L (two rows putting X on L), and F_x·ẋ: ẋ the direction B − A in X's columns, a **tangent unknown** in the columns of what the body made, 0 in the set's own | 1 for a surface | the derivative read exactly from each row's form (its Jacobian, and its Hessian along ẋ); the body's own rows (a lift) differentiated too |
| `tangent(S1, S2, at: m)` **[0.51]** | F₁,ₓ·wₖ and F₂,ₓ·wₖ at m, k = 0, 1, with w₀ = e_a + s₀ e_c and w₁ = e_b + s₁ e_c | 2 for two surfaces (four rows over s₀, s₁) | e_c the world axis the sets' normal at m runs most along, chosen once; `m in S1`, `m in S2` beside it |
| `touches(k: free curve, L: Line)` **[0.59]** | inside `k`'s problem (§9.10): its arc ends at o + σ·d̂ on `L`, `H` unbroken there, and (λ⁺ − λ⁻)·d̂ | 0 in the drawing | σ and the place along `k` the problem's own; `L`'s points columns of `k`, as its ends are; written `k touches L` |
| *across views* **[0.24]** | the relation over the lifts X, Y of its points: X − Y (3); ‖X − Y‖² − e² (1); the point–line magnitude (1); the signed common perpendicular (1); two components of (X − A) × (B − A) across the line (2, `coincident` a line); â·b̂ − cos e (1); â·b̂ (1); (â × b̂) across â (2, `parallel`); ‖B − A‖² − ‖D − C‖² (1, `equal`); ‖X − C‖ − r and n·(X − C) (2, `coincident` a circle); **[0.25]** X − (A + B)/2 (3, `midpoint`); Q + P − 2F, F the foot of P on the line (3, `symmetry`) | as listed | §9.2 |
| ~~`reciprocal(L: Line, m: Motion)`~~ **[0.105]**, the standard library's word **[0.130]** | (B − A)·v(A), v(x) = v₀ + ω × x the twist of `m` a radian | 1 | a force along `L` does no work on `m` (Ball); `m` a turn, a screw or a slide about a fixed line, or one relative to another, whose twist is the source's less the observer's; for a mesh the meshing law of a line of action; written `L reciprocal(seen_from: pinion) gear` **[0.135]** |
| ~~`screw(t: Axis, m: Motion)`~~ **[0.105]**, `std.motion.Screw(t, m)` **[0.130]**, `std.motion.Screw(toward, m)` and its own axis `s.isa`, run the way `toward` does **[0.176]** | two components of d̂ across ω̂, scaled by L; two of A − c across ω̂; h − ω·v₀/‖ω‖² | 5 | `t` on `m`'s instantaneous screw axis, through c = ω × v₀/‖ω‖² along ω; h, the pitch, the relation's own unknown, a length a radian, pinned as `pitch == h`; L the motion's first axis as drawn; written `isa screw mesh`; a twist turning nothing has no axis |
| `coincident(X, x, under: m, t)` **[0.106]** | X − Pose_m(t)·x | 3 | `X` is `x` as the moving frame sees it: carried by `m`'s pose at the roll `t`, in degrees, the relation's own unknown (pinned `t == τ`, or solved); X and x lifted; `m` any motion the solve reads, a turn about a point of a view read as the turn about the line through it square to the view; written `X coincident(under: m, t == τ) x` |
| `coincident(X, x, at: τ)` **[0.138]** | X − Pose_m(τ)·x; drawn in a plane, its components along the plane's `u` and `v` | 3; 2 | the same at a roll the statement states, an Angle dimension — read again where a running number is, an unknown where a free name is — owning no unknown; written `X coincident x at(under: m) τ` (§6.14) |
| `parallel(rate(p over t), l)`, `perpendicular(…)` **[0.130]** | r = ∂X/∂t of the contact holding `p`, every other column held: of a curve in its view (r × (B − A))/‖B − A‖ and r·(B − A)/‖B − A‖; in space two components of r across l̂, and r·l̂ | 1 in a view; 2 parallel in space, 1 square | one kernel for every contact (§6.5); the contact's slot shared, its other unknowns columns; `g tangent(at: p) l` the same statement |
| `distance(rate(p over t), d, along: l)` **[0.130]** | r·l̂ − d | 1 | `d` stated or an unknown |
| `perpendicular(S, l, at: p)`, `tangent(S, P, at: p)`, `tangent(S, l, at: p)`, `curvature(S, k, at: p)`, `curvature(k, c, at: p)` **[0.130]** | the contact's frame: l̂ against t̂ and n̂ × t̂; P's normal likewise; l̂·n̂; the circle by Meusnier; c − (X + ‖X′‖²·(b × X′)/‖b‖²), b = X′ × X″ | 2, 2, 1, 3, 3 | the same kernel as a rate's; a traced surface's, an envelope's, a meshing's normal; a traced curve's centre |
| `project(p, q)` **[0.10]** **[0.42]** | d_A·p − d_B·q + d·(o_A − o_B); over a plane solved for, (n̂_A × n̂_B)·(X_A − X_B) | 1 | the planes A, B inferred from `p`, `q`'s memberships; d the fold line they share, §6.7 |

Implementations MAY extend this library. Extensions MUST document residuals and equation counts, and MUST classify each decoration as hint or constraint per P3.

### 9.4 Signed angles

*Not yet spelled:* §9.2's table has no form for an angle at a vertex of three points, and the reference implementation has none.

`angle(a, b, c)` is the signed turn at vertex `b` from axis `b→a` to axis `b→c`, positive counterclockwise, in (−π, π]. Equating it to an expression is a 1-equation constraint. Programs that need the unsigned angle write `abs(angle(...))`; implementations MUST warn (**W102**) that `abs` introduces a branch (two solution families) unless an orientation predicate elsewhere disambiguates.

**[0.395]** The number is signed, and its sign is the only way to say which way: `l1 angle(-30) l2` is 30° clockwise. An implementation MUST draw the figure from the number stated — the arc sweeping the way the label reads.

`angle(L1, L2)` between two lines is likewise directed: `∠(dir(L1), dir(L2))`, the signed turn from `L1`'s direction (p1→p2) to `L2`'s, positive counterclockwise, in (−π, π] as everywhere else in this section. It is NOT a statement mod a half turn — the residual pins which side, so a bearing needs no orientation predicate beside it — and it is therefore sensitive to the order of the two lines and to the endpoint order each was declared with. Equating it to `e` compares the two mod 2π, so `e` may be written on any lap: 270° and −90° state the same thing, and an implementation MUST NOT treat a stated angle outside (−π, π] as an error.

**[0.27]** The number may be another such angle: `l1 angle(l3, l4) l2` states `∠(L1, L2) = ∠(L3, L4)`, both directed, compared mod 2π, and `sense: cw` equates the first with the second's negative — its mirror image. A statement holds at most one number, so two unlabelled items in `angle`'s parentheses are the second pair or an error. It relates turns in a plane and has no reading across views (**E062**).

**[0.163]** `perpendicular` says which way the same way: `l1 perpendicular(sense: ccw) l2` states that `L2`'s direction is a quarter turn counter-clockwise of `L1`'s, the directed angle of a quarter turn (`cw` the other quarter), where `perpendicular` alone is square either way and has both. It states no number, so it is no dimension and is drawn as `perpendicular` is. Two lines in space turn neither way, so a sense there is **E040** at the key. A frame built as a line and a second square to it and as long (`std.Turned`) states its handedness this way: square and equal alone have its mirror image as a second root, as near as the first wherever the two lines start as one.

**[0.173]** `parallel` says which way the second runs: `l1 parallel(sense: same) l2` states that the two directions run alike, `sense: opposite` that they run apart, where `parallel` alone holds either way and leaves which to the seed. Between two lines in a plane it is the directed angle at no turn or a half. Between directions in space — two axes, or an axis and a line — it is the turn carrying the first onto the second, whose size is the angle between them, so the other way round is no root at all; its two rows agree with the unsided ones to first order where the two run as said. `coincident` between a line and an axis, or two axes, takes the same `sense:`: the line or the second axis lies on the first and runs as it says. Each states no number, so none is a dimension, and the statement swapped is the same statement. What the sense is of is a direction: a line's runs from `p1` toward `p2`, an axis's is its own, a plane's normal runs out of it toward its viewer (§6.7). A sense on a relation with no direction to sense (a point on an axis), or a word other than `same` or `opposite`, is **E040** at the key. **The rule:** where the language holds an axis to a line or to another direction without a statement saying so, it holds it the way that direction runs — a plane built on a drawn line (§6.7) and a frame's joint held to a line, an axis or a view's normal (§6.14) — so which way they run is the drawing's, never a seed's.

**[0.174]** A turn is read about an axis named: `d1 angle(e, about: a) d2` states that the turn about `a`, right handed and mod 2π, carrying `D1`'s shadow on the plane square to `a` onto `D2`'s is `e`, signed as in a plane. The directions are lines or axes, drawn in any views or standing in space, and need not be square to `a`: only their shadows are read. `a` is an axis, a line (from its `p1` toward its `p2`) or a plane's normal (`P.normal`). It is one row of degree 0, and one root: where the unsigned `angle` in space holds at a turn either way, this holds at the one it says. `d1 perpendicular(sense: ccw, about: a) d2` is that turn at a quarter (`cw` the other quarter), as the sided `perpendicular` in a plane is the directed angle; it states no number, so it is no dimension and draws no callout. A direction along `a` has no shadow, and there the row reads the half turn, a residual and never a root. Two lines drawn in one plane turn about its normal, so there `about:` names `P.normal` and is the plane's own statement, `about:` unsaid; naming anything else is **E040** at the key — a plane's sense is its normal's. A perpendicular with `about:` and no `sense:`, and `about:` on any word but `angle` and `perpendicular`, are **E040** at the key. The statement swapped is its mirror, so it is held to the order written.

### 9.5 Branch decorations are constraints

Several predicates have discrete solution branches. Branch selection changes the solution set and is therefore constraint-class (P3), written as a selector on the word:

```
c1 tangent(external: true) c2     // external tangency: ‖c1−c2‖ = r1 + r2
c1 tangent(external: false) c2    // internal tangency: ‖c1−c2‖ = |r1 − r2|
```

A selector left unwritten is read off the seed (§9.2): the branch the seeded pose stands on is the one stated, as a side is for a distance from a line. (0.1 wrote the branch as a decoration, `tangent.ext(c1, c2)`, and refused an undecorated `tangent` as **E010**.)

### 9.6 Inequalities

Inequalities contribute no equations; they select among the discrete solution components of the equality system. Solvers MUST verify them on candidate solutions and MUST NOT report a solution violating one. There are two kinds: the orientation predicate (`ccw`), and bounds. **[0.386]** `c` to the right of the ray from `a` to `b` is to the left of the one from `b` to `a`, so it is written `ccw(b, a, c)`; `cw(a, b, c)`, a second spelling of it, is retired, and an implementation MUST refuse it naming the line that replaces it.

**An orientation predicate** **[0.161]** stated in a document is held as a bound is (below): it is read on the seeds first — a triangle whose seeds turn the other way has a point carried across the line through the other two, as if it had been seeded there — then checked on the solution, where a solver looks for the root that turns the stated way, from the seeds and from the solution, and fails the solve where none is found (`a stated orientation does not hold`). A triangle whose three points the solution puts on one line turns neither way and does not hold. **[0.285]** It turns in the plane its points are drawn in, where a point standing in space is read at its foot; three points of which none is drawn, or two are drawn in planes apart, are **E040**. The root choices an implementation records of its own (a construction replayed as its seeds turned) are no statement and are not held. Inside a traced body the predicate is read at the anchor (§6.5.1).

**A bound** **[0.60]** is a dimension whose number says how far the measure may go rather than what it is:

```
a distance(>= 0, along: v) p      // p at or above a
p distance(<= 6) q                // within 6 of q
a distance(in: (1, 9), along: v) p
p in P                        // behind P's normal: p distance(<= 0, along: n) P
p not in P                       // in front of it
```

- **What takes one:** a measure a solve can be steered along — an ordinate (so `inside` and `outside` a plane, the point's ordinate along the plane's normal from its origin), a distance between points, and a point's or a parallel line's distance from a line, or a point's from an axis; **[0.405]** and a size, a circle's or an arc's `radius` and the `length` of an arc, a spline or a curve as of a line. A bound on any other kind is **E040**.
- **Closed:** `>=`, `<=` and `in:` include their edge, where a solution may stand. `>` and `<` are refused.
- **Its number:** zero may be written, as it may in an ordinate's equality **[0.188]** (§6.7). It may read an unknown only where a row of the drawing reads it too (**[0.64]**, a cone's half its side is chosen against), read as it stands: on the seeds its seed, on the solution its solution; one nothing else reads is **E040**, since a bound adds no freedom. **[0.370]** One that `least` settles (§9.13) it may read with no row beside it.
- **Meaning:** outside a set body, a bound **chooses the root**. It adds no row and no freedom, and is drawn as no callout. It does the work a seed did when the seed only picked a side, so it is read on the seeds first: a point whose seed breaks a bound is carried across its edge, to the mirror of its reading, as if it had been seeded there, and everything seeded from it or placed through it follows. The solver then checks it on the solution. Where it still does not hold, the solver looks for the root where it does, from the seeds and from the solution, and fails the solve where none is found (`a bound does not hold`). **[0.78]** A solver that constructs the drawing a block at a time (§15) holds each block to the bounds it decides — every quantity they read is the block's or placed before it — and looks for a block's root there, so the words choose the roots of a drawing with no seed at all. The diagnosis tells which bounds are violated, and which hold with the solution on their edge (*active*).
- **[0.405] Stated or claimed, a bound is written alike.** `claim a distance(<= 40mm) c` asks of the solved drawing what `a distance(<= 40mm) c` holds it to (§9.7), so a requirement is never rewritten to be checked where it drove, or to drive where it was checked. Every bound of this section takes `claim`: an interval, an ordinate, `every` and `some` of a curve, a word that comes to one, and a limit, `claim every t: …`. In a `claim { … }` block, which draws what it asks of by equations, a bound is **E040**.
- **[0.405] A bound on a size** is met as one along a curve is (below): a size has no point to carry across an edge, so where the solution breaks one a solver moves the drawing along the freedom its equations leave, to the nearest pose it finds where every bound holds, and fails the solve where it finds none.
- **A region's land** **[0.76]**. A region draws no tip line for `length(>= d) tip` to stand on: its rounds and faces are worked out, not solved. A tooth whose flanks are drawn through the ends of its tip — a face mill's blade, given by its point width — says its land on those ends, `eb distance(<= -d, along: u) ea` in the tooth's section: on the seeds and on the solution it is the same root choice as the drawn section's, so a start on the root where the flanks cross above the tip (the tooth an edge, its tip no face) is carried to the tooth with its land.
- **Inside a set body** a bound makes the set a region, and `inside`/`outside` put a point in one (§6.21) **[0.61]**. `solid(R)` is a region's solid (§6.9) **[0.62]**. `distance(<= d, side: outside|inside)` grows a side by `d` (§6.21) **[0.64]**, its one spelling **[0.86]**.
- **Along a curve** **[0.350]**. `every q in c: B` is the bound `B` at every point `q` of the curve `c`, and `some q in c: B` at one or more of them, `c` a line, an arc, a circle, a spline, a curve or a trace, and `B` any bound of this section that reads `q`:

```
every q in path: q distance(<= 4mm) g                        // the whole path within 4 of g
every q in path: ground distance(in: (0mm, 0.25mm), along: std.z) q
some q in path: q distance(<= 2mm) peg                       // the path comes within 2 of peg
```

  `q` is a point of the curve and no unknown of the drawing: it is named by the statement alone, takes a name nothing in scope has, and is not drawn. The statement states no equation and takes no freedom, and is met or broken as one: at the place of `c` that comes nearest to breaking `B` for `every`, nearest to holding it for `some`. It is met by what `c` is drawn from: where the solution breaks it, a solver moves the drawing along the freedom its equations leave, to the nearest pose it finds where every bound and orientation holds, and fails the solve where it finds none (`a bound does not hold`). An implementation that reads `c` at some of its places MUST say so beside the verdict, as it does of a claim over an interval (§9.7). **[0.387]** `claim` before either asks the same and moves nothing (§9.7). A relation that is no bound is **E040**, as is a `c` that is no curve and, in an `in P { … }` block, a `c` that is not drawn in `P`; one statement binds one point (**E001**). **[0.411]** `every q in c: { B1; B2 }` is `every q in c: B1` and `every q in c: B2`.
- **[0.411] One word for "for all".** `every` says it whatever is run over, and `claim` before it judges and does not drive. `every NAME: …` and `every NAME in (A, B): …`, the interval in parentheses, run along a thing in scope that runs, and `every NAME in X: …`, `X` a reference, binds a new name to each point, or face, of `X`. After the `:` stands one statement, or `{ … }` holding any number of them, each said as if the quantifier stood before it alone. A block MUST NOT follow a quantifier of a set's faces, whose conditions are joined by `and`, nor `some`, whose statements would have to hold of one same point (**E001**); one quantifier does not hold another of points (**E001**). Through 0.409 what runs was written `over NAME { … }` and `claim over NAME { … }`: `over` opens no statement now, **E001** naming `every`.
- **[0.369] All along a parameter** a bound is a **limit**, and moves the drawing's numbers. `every t: m distance(>= 3mm, along: std.z) guard`, over a declared parameter (`param t: Angle over (a, b)`, §6.3) or an increasing stretch of it, `every t in (a, b): …`, requires each bound of its body at every instant of the stretch. It is `claim every t: …` (§9.8) without the `claim`: that judges what the drawing comes to, and this changes it.
  - **What moves:** the drawing's free numbers, `param h: Length` with no value, and the free coordinates of a point no relation ties to what the parameter moves: the height of a guard. Each is one number however the parameter runs, and everything else follows the parameter, a number the drawing works out (`a distance(h) b` between two points otherwise placed) among it. A drawing left with any other freedom, or that does not move with its free numbers held, is not followed, and the limit has no answer. A limit that holds MUST move nothing. Otherwise the numbers move, the relations of the drawing holding, to the nearest to where they stood that meet every limit, near by least squares over how far a unit of each moves the drawing.
  - **It states no row:** the freedoms left are the drawing's still, and are counted. Where fewer places are met than there are freedoms the answer rests on the hints, and an implementation MUST say so.
  - **Reported:** where each is only just met, by the parameter's value; where it is met with room, the least it comes to. One that is not met fails the solve (`a limit along a parameter does not hold`), and an implementation MUST say the worst place and how far short it is, and which it is: that no number is free to move, or which other limits stand at their edges or past them with it. The numbers are then left where the limits are least short, as far as was found.
  - **It is read, not proved:** at the instants the drawing is followed to, and closed in on between them about each low place, as a swept claim is (§9.8); a place that comes up past another as the numbers move is met too. The nearest found is a local one.
  - **What it holds** is a bound, as above, or a relation word that comes to one. An equation, a claim, a measurement and a declaration in the body are **E040**, and so is a parameter the drawing does not declare. **[0.405]** `claim` before the block asks the same bounds of the drawing as it solved and moves nothing (§9.8). A bound outside such a block still only chooses.
- `inside` between two solids remains the claim of §9.8; which one a statement is follows from its operands. **[0.206]** It is written `claim every q in a: q in b`, what holds of every point of `a`; `claim a inside b` is refused naming that.

### 9.7 Claims **[0.5]**

```
claim <relation>                  // any relation statement of §9.2: claim a distance(5) b
```

A **claim** is a relation stated as *expected to add no rank*: an assertion about the drawing
the rest of the document determines, not part of what determines it. The altitudes of a
triangle concur; the trace of a Peaucellier cell is straight — a claim is how a document says
so out loud and has the statement checked, rather than smuggling the theorem in as one more
constraint and hoping the diagnosis reads the intent.

A claim MUST NOT act. Solvers MUST exclude claims from the equation system, from
decomposition, and from any connectivity used to partition work (a claim spanning two figures
does not join them): the solution set, the degrees of freedom, and every diagnostic class of
the surrounding document are exactly what they would be with the claim deleted. In
particular, a claim never makes a document over-constrained or in conflict.

A claim MUST be judged. At a solution, diagnosis classifies each claim as exactly one of:

* **theorem** — the claim holds and its residual rows add no rank to the system: the document
  already implies it;
* **violated** — the claim does not hold at this solution;
* **consuming** — the claim holds, but its rows add rank: only the pose satisfies it, and
  enforcing it would have removed a freedom. The claim claims too much.

**[0.405]** **A claimed bound** (`claim a distance(<= 40mm) c`, §9.6) has no row to add rank, and is
judged by the number it reads, to the tolerance a stated bound is held to: **violated** where that is
past its edge; a **theorem** where it holds and no freedom of the drawing moves the number; and
**consuming** where it holds and one does. It may read an unknown the drawing binds, as a stated bound
may. A bound along a curve is judged as below, and one along a parameter in §9.8. Through 0.404 a
claimed bound was **E040**, except along a curve.

**[0.387] A claim of a curve's points.** `claim every q in c: B` and `claim some q in c: B`, `c` and `B` as §9.6 has them, ask whether the bound holds along the curve as the drawing has it. Each MUST be reported as one of three:

* **holds**, a theorem: for `every`, shown of every point of `c`; for `some`, shown at a point, which is named;
* **refuted**, violated: for `every`, at a point that breaks `B`, which MUST be named with what is measured there and how far past its edge it is; for `some`, shown of every point of `c`, with the nearest named;
* **not proved**, neither of them: with the place and why.

What is said of every point MUST be shown over the whole of `c`, by an enclosure that covers it: a reading at some of its places may refute an `every` and may not pass one. An implementation MAY judge to the tolerance it holds a stated bound to. A drawing is judged where its solution puts it, in the numbers that solution is held in. `B` may read an unknown the drawing settles, as a stated bound may. Such a claim is written by itself, and not in a `claim { … }` block or a `claim every t: …` (**E040**).

**Certified. [0.347]** Whether a claim holds, and what rank it adds, are read in floating point, to
a tolerance. A theorem MAY besides be **certified to X**: near the drawn pose there is one at which
every equation the claim rests on holds exactly, and at it the claim's residual is at most `X` times
its own size, to the power of length it carries (a residual of angles is its own number). `X` MUST
be proved, rounding included, and rounded up wherever it is shown; an implementation that cannot
prove one MUST say only *theorem*. The numbers a drawing states are taken as the implementation
holds them. Where the drawing has freedoms left, the margin is that of the pose drawn.

A claim MUST NOT introduce unknowns: a relation whose signature carries a solver-owned
parameter (a curve contact's `t`) is an error as a claim (**E040**), since its unknown would
appear in no equation. A claim's dimension may be an expression, but MUST NOT bind a free
variable, for the same reason.

`claim` qualifies a single longhand relation statement; it does not enter chains (§6.6).

**Witnesses.** **[0.151]**

```
claim { <declaration | relation | when-block>* }
```

Some claims cannot be stated without geometry made for them: that the runs of a belt meet on
the line of centres needs a point on both runs. Declared as ordinary geometry that point is part
of the drawing, and where it cannot exist — the runs of equal pulleys are parallel — it makes a
valid document unsolvable: a construction made only to state a theorem restricts the model.

A `claim` block declares such geometry, its **witnesses**, and states relations of them; it is
one claim, that witnesses satisfying every relation of the block exist. A witness MUST NOT act:
the drawing holds it while it solves, and the solution set, the degrees of freedom and every
diagnostic class of the document are exactly what they would be with the block deleted. After
the solve, the witnesses are solved by the block's relations with the rest of the drawing held
at its solution, and the block is judged as one claim, every statement of it under the one
verdict:

* **violated** — no witness satisfies the block at this solution;
* **theorem** — one does, and the document implies that one exists: every motion its equations
  allow is matched by a motion of the witnesses, `rank [J 0; G_p G_w] = rank J + rank G_w` for
  the document's Jacobian `J` and the block's, `G_p` over the document's unknowns and `G_w` over
  the witnesses' (with no witness, the test above);
* **consuming** — one does, but only at this pose.

A block holds declarations, relations of what it declares, and `when` blocks of those (§12.9);
anything else in it is an error. **[0.413]** The one bound among them is where on a curve a point is
(`m in(t in (0, 0.5)) l`, and an arc's own ends, `m in w`). Its relations are claims, under every rule above. A statement
outside a block, a claim of another block included, MUST NOT name its witness (**E040**). A
claim that holds only under a condition on the document's numbers is written inside a `when`
(§12.9): `when rb != ra { claim { … } }` is not made at all where the condition is false.

**Claims over values.** **[0.183]**

```
claim <condition>                 // a comparison of numbers, as a `when`'s: claim torque >= 2Nm
```

A design table's figures (§3.3) are what a design is held to as often as its geometry is: a
gear train's ratio, the torque at a wheel. `claim` before a comparison of the document's numbers
— a condition as §12.9 writes one, comparisons of one dimension joined by `and`, `or` and `not` —
asserts it of the values it reads. A statement after `claim` is a condition, and not a relation,
where it opens with a number, a bracket, a sign or a function of numbers, or where its first name
is followed by arithmetic or a comparison: the place a relation has its word.

A value is worked out before the solve, so the claim is judged there, where it stands — in a
component's body once for each instance, over that instance's numbers — and the trichotomy
collapses: a claim over values is a **theorem** where it holds and **violated** where it does not,
never *consuming*. It holds within rounding: each comparison is kept to 10⁻⁹ of the larger side,
so `claim torque == 0.0864Nm` is a theorem of `torque := 0.006Nm * 16 * 0.9`. Two sides that near
are one number, of which `<`, `>` and `!=` do not hold. **[0.382]** It MUST NOT read an
unknown of the drawing, nor a value written over one (**E040**): what the solve gives is claimed
by a relation. A name that is no number in scope is **E101** and two dimensions compared
**E103**, as in a `when`. It compiles nothing, so it acts no more than any claim does; it is not
made inside a swept claim (`claim every t: …`, §9.8), which judges poses (**E103**).

**[0.218]** **A claim over measurements.** A condition after `claim` may measure the solved
drawing (the measurements of §6.14: `length(l)`, `radius(c)`, `distance(a, b)`, `angle(l1, l2)`, in
space), as no `when` may: `claim length(post) <= 96"`. A statement after `claim` is such a
condition where it opens with a measurement whose call is followed by arithmetic or a comparison
(`claim radius(10) rim` keeps its operand, and is a relation). What it measures is where the solve
put the geometry, so it is judged **after** the solve, at the pose the drawing solved to: it
**holds** or is **refuted** there, within rounding, and is neither a theorem nor consuming — the
document's other claims say what follows from the drawing; this one what the drawing came to. A
measurement is a length or an angle, so it compares with a number of that dimension (**E103**
otherwise, said before the solve); a name that is no geometry, or geometry that has no such
measure (a point's length, an angle between a point and a line), is **E101**; the numbers beside
it are worked out where it stands and MUST NOT read an unknown (**E040**). In a component's body it
is judged once per instance, its names read in that instance. Through 0.217 such a claim was
E040 (`unexpected `length``). **[0.258]** In a swept claim's body it is judged at every sample
(§9.8). **[0.405]** A bound on one measurement is also a relation, and only the relation can be stated
as well as claimed: `claim a distance(<= 96in) b` says what `claim distance(a, b) <= 96in` does. The
comparison is for arithmetic over several, a strict comparison and what has no relation. Stated, a
comparison of measurements is a set's (§6.21) and elsewhere **E040**, which SHOULD name the relation.

**[0.406]** `distance(a, b, along: d)`, `d` an axis or a line or the opposite of one, is how far point
`b` is from point `a` along `d`, with a sign: negative where `b` is behind `a`.

**[0.406]** **A claim over limits.** A claim over values or measurements that reads what the drawing's
limits (§3.3) move **holds** only where it is proved for every size within them: each claim is judged at
its own worst case, the acceptable sizes that bring it nearest to failing. That two parts overlap is no
failure unless a claim says so: of a press fit, `claim` that the pin is the larger, and by no more than
it may be. The report MUST give those sizes, and the value as drawn beside. Where no proof is found
there is **no answer**, with the reason, and never *holds*. A claim of any other kind over such a drawing
— a relation, a bound, a solid, a sweep — is judged at the drawing as stated, and MUST say so.

**[0.320]** **A claim over a set of faces.** `claim every b in X.faces: CONDITION` says that the
condition holds with `b` naming each face of `X`, a solid, a path naming faces of one or a set of
faces (§6.21): `claim every b in bores.faces: radius(b) >= 3mm`. It is `every` of a set's condition
(§12.9), read by the same rules, `.faces` written and the condition any a set asks, and it is a claim
over measurements in the rest: judged **after** the solve, the faces read where the drawing solved, two
numbers within the solve's tolerance of each other being one; it **holds** or is **refuted** there,
and the drawing is the same without it. A processor MUST name a face that refutes it, and say what the
condition measures of that face. A comparison of a radius does not hold of a face that has none, so
`claim every b in part.faces: radius(b) >= 3mm` is refuted by a plane. A face a Boolean ate is not
asked, and of no face at all the claim holds, which MUST be said; a path that names no face of the
solid it goes into is **W116**, here, in a set's `every`, after `in` in a condition of faces and in
the body of a set of points, and the claim is not judged. A condition of faces names a copy as a
reference does, `part.pin[1]` (§12.5). It is not made inside a swept claim (**E103**).

*Non-normative:* the reference implementation says each claim over values with the values it reads
in their units (`claim torque >= 2Nm — refuted: torque = 0.0864 N·m`), and `solventc --where NAME`
reads a value the document names as it reads a position.

### 9.8 Claims about solids **[0.18]**

A claim is a statement judged and never solved (§9.7).  Everything §9.7 says of a claim about the drawing holds of a claim about the **object**, and the reason is one stratum out rather than new: a solid is evaluated after the drawing is solved, so a statement about one compiles no row and can no more act than a `claim a project b` can.

Three words relate two solids.  Each is an operator like any other (§9.2), and each settles to no constraint kind, because a constraint kind is a thing with a kernel.

| written | asks |
|---|---|
| `a clear(d) b` | `a` and `b` are disjoint, and no point of one is nearer than `d` to the other. **[0.407]** `a clear(0mm) b` asks no room: it holds where the two share no material, so two that touch hold it, and is refuted where they share any. **[0.299]** With `d` below zero, `a clear(-0.03mm) b`: no point of `a` is deeper than that in `b` — the same words, the distance negative inside `b` — so the two may share material, as a press fit or a thread drawn at its major diameter does. It is the points of the first in the second: a thin pin through a thick plate has points deep in the plate, and the plate none so deep in the pin. It is decided by the exact solids, and undecided where they are not built |
| **[0.206]** `every q in a: q in b` | every point of `a` is a point of `b` (through 0.205 `a inside b`) |
| `a fits(d) b` | `a` is inside `b`, with no point of it nearer than `d` to `b`'s boundary (a claim, not RAPT's `fits`, which places a shaft in a hole) |

Both operands MUST name solids (**E040** naming the kind that arrived).  `clear` and `fits` take a `Length` in their parentheses and one written without it is **E040**; containment takes none, and is read in a claim only (an `every` stated outside one is refused).

**[0.303] And one relates a curve to a face.** `claim every q in c: q in F`, or `claim c in F`, holds where every point of the drawn line, arc, circle or spline `c` is on the face `F` of a solid (§6.21), bounded by its edges: on a plane, a cylinder, a cone, a sphere or a torus, and undecided on any other surface. **[0.413]** A line `l` is its infinite line after `every` (§6.21), so `claim every q in l: q in F` is **E040** naming `std.sets.Segment(a, b)`, which `c` may be; `claim l in F` is of the piece drawn. Refuted, it MUST say where: the point at which the curve leaves the face, the face beyond the edge it leaves over, and how far off it comes; or, of a curve not in the face's surface, how far off that it lies. The same judgement is made of `c in F` stated, which refuted is a drawing broken and not a finding. A curve is judged at the drawing's one pose: in `claim every t: …` it is **E040**. **[0.340]** `F` MAY be a set of faces on several surfaces (§6.21): claimed, `c` is on it where each rational piece of `c` is on the faces of one of them. Stated, `c` lies on one surface, and such a set is **E040**.

**[0.406] And one is of every two of several solids.** `claim clear X` holds where no two of the solids of `X` share material. `X` is a solid, an instance, or a list of them in brackets, `clear [a, b, pump]`; with no `X` it is the innermost instance the statement stands in, or the whole drawing at its top. An instance or a drawing stands for its parts: the solids no other solid is made of, none of them `construction`; a solid named is itself. It takes no distance (**E001**, naming `a clear(d) b`). Two that touch share nothing, and are clear. A pair of which a clearance below zero is claimed is held to that claim. It is refuted by any other pair that shares material, and an implementation MUST name each such pair, how deep it is and between which faces. It is undecided, never held, where a pair is not decided, a solid is not built or an instant is not reached, and MUST name them. In a swept claim it runs over a declared parameter only (**E040** over a frame's roll or a free number).

**[0.406] And one is of two faces.** `claim A touches B`, where `A` and `B` are faces, or sets of faces, of two solids, holds where some patch of `A` and some patch of `B` lie on one surface, the two solids to opposite sides of it, and share a region of positive area. Faces that share only an edge or a point do not touch. Two surfaces are one within the tolerance by which an assembly's solids are in contact. The report gives the area shared and its accuracy or, refuted, how the faces stand, how far apart and where. Two faces neither known to be one surface nor shown to stand apart **[0.409]**, and faces that cannot be read exactly, are undecided, and the report says why. The statement adds no equation, with or without `claim`. A whole solid, two faces of one solid, an argument, and use within `claim every t: …` are **E040**.

**A verdict is a measurement, not a yes or no**, and it carries its own uncertainty.  An implementation MUST report, for each such claim: what was measured — a distance, negative where the two overlap — and how far the answer could be wrong.  **[0.402]** A `clear(d)` that holds MAY be settled by a bound in place of a distance, where the bound is proved with its own uncertainty taken off and is at least `d`: the report then gives the bound and says it is one, `holds, at least 19.9988 apart by their boxes`, never as a distance measured.  A claim that fails, or is undecided, is always measured.  A claim decided within that margin is reported **undecided**, which is a third answer and not a failure.  Where an implementation evaluates a solid by reducing its round surfaces to flats (§6.9), the margin is the sagitta of that reduction, and a faceted solid lies inside the true one; an implementation that computes exactly reports a margin of zero.  Two claims that fail, one by a hair and one by a hand's breadth, are different drawings, and a reader is owed the difference.  `d` in `clear(d)` and `fits(d)` is asked as *at least* `d`, and a gap drawn at exactly `d` meets it: a measurement is held to `d` less what the solve leaves between two faces it puts together, never more than a thousandth of `d`.  **[0.407]** Contact is no clearance of any `d` over zero. Where contact is found clear by `0mm` from the exact solids, the report MUST give how deep an overlap that reading could have missed.

*Implementation note:* a gap between parallel planes, or between cylinders about parallel axes, is read in closed form where the sagitta leaves the claim open and no other face of either solid could be nearer, so a running fit may be claimed at its nominal figure (`claim rod clear(1/32in) sleeve`).

**[0.349] Certified.**  What is measured is a pair of solved, meshed solids, and *holds* is said of those.  A claim that holds at the drawing's own pose SHOULD also be **certified** where an implementation can prove it: `claim pin clear(2mm) rod — holds, certified to 0.0011mm, measured 18`.  At a pose where the drawing's equations hold exactly (§9.7) the two solids' surfaces then come nearer than was measured by no more than the number given, which MUST be no less than what is left out by the solve and by reducing round surfaces to flats, and MUST be smaller than the room over the spacing asked.  Where any of it is not proved the report MUST say what is not (`not certified: …`) and the verdict stands as it was.  What a certificate takes and does not prove is that each solid has the faces it was built with; a report that prints one MUST say so.  A claim over a sweep is sampled, and is not certified.

*Implementation note:* proved for `clear`, `fits` and containment between solids of extrusions, whole turns and, since [0.358], sets bounded by planes and cylinders, and since [0.366] by cones, cut and united, and copies of them turned about a line or slid along one; since [0.398] what such a solid sweeps, turned about one axis, slid along one or screwed, and what that is cut from.

**[0.190] And where.**  A claim that does not hold SHOULD also say where it was measured: a face of each solid, named by its path through the operands as it is written (§6.8: `uno.high.tails.body.da`, `near_screw[1].post.rim`), and where in the world the two come nearest, or where they overlap, the deepest point of their common material.  A solid built of many is refuted by one of them against one feature of the other, and the measurement alone leaves a reader to find which.

*Implementation note:* the kernel measures interference as **common-material thickness**: the diameter of the largest ball contained in the intersection, reported with a negative sign. **[0.414]** It is read off the exact solids where their facets know it loosely, and where only an interval is known the report says so. Thus two 10 mm cubes overlapping by 5 mm report −5 mm, and identical 10 mm cubes report −10 mm. A bounded spatial search includes its remaining measurement error in the reported uncertainty. This convention applies to disconnected and nonconvex intersections too; disjointness and containment remain required predicates, whatever sign is written for a gap.

The trichotomy of §9.7 does **not** apply here.  *Consuming* asks whether enforcing a claim would take a freedom, and there is no rank to take: a solid claim holds, is refuted, or is undecided.

**A claim over a sweep.**  Every claim in the language is judged at one pose, and a fact about a *cycle* — a disc clearing a cylinder's mouth all the way round, a port open through mid-stroke — is not one of those.

```
claim every crank.theta in (0deg, 360deg): {
  crank.disc clear(1mm) bankA.cyl.body
  bankA.pis.body in bankA.cyl.bore
}
```

`claim every NAME in (A, B): …` judges every claim in its body as the drawing runs along `NAME`, and reports the **worst** pose reached — of a claim refuted, the sample where it fails by most.  It is Structure-class: it says how the claims inside it are judged and asserts nothing itself.

- `NAME` MUST be an **unknown** of the drawing (§3.3, §6.3) — an input with no value, or a formal an instance left unbound — or **[0.40]** a frame with a joint (§6.14), whose roll the claims run along: every solid placed under it (`S at(under: NAME) A`) is read at its angle advanced by the roll, and nothing is solved again.  **[0.214]** A solid placed at an instant of another frame's motion (`S at(under: G) A`, `G` not `NAME`) stands where it is read through the whole sweep, whatever ratios tie the two frames, and a claim naming it is **W117** at the solid (a copy placed so inside a body the claim names is a pattern, drawn still, and is not); frames that turn together — a gear train — are claimed over a declared parameter their values are written over, `fix(value == t) f` for each, each solid drawn at its frame (`S at f`) and the claim over `t`.  **[0.411]** The roll is run as the solids named are placed: of `NAME`'s own motion where any of them is placed under that, and else of it as the frame `G` sees it that they are placed `at(under: NAME, seen_from: G)`. `seen_from` is not written of the quantifier (**E001**); from **[0.135]** through 0.409 it was, `claim over NAME seen_from G in (A, B) { … }`.  **[0.197]** Or `NAME` is a **declared parameter** (`param t: Angle over (a, b)`, §6.3): the drawing is followed along it to each sampled value, as it is shown at an instant, and the claims read the solids there — among them every solid drawn in a frame whose value reads it (`S in f`, §6.14).  `claim every t: …`, with no interval, runs over the parameter's own; an interval MUST be an increasing stretch of it (**E103** otherwise) — **[0.367]** or, of an angle that runs one whole turn, a window of a turn at most that passes its start, written on past its end or from before its start (`(290deg, 410deg)`, `(-70deg, 50deg)`): an instant outside the interval is the same angle within it, where the drawing stands at the end of the turn as it stood at the start; where it does not (a wheel geared two to one), an instant past an end is one the drawing is not had at, and the report says why — and an omitted interval naming no declared parameter is **E103**.  A value or an input with a value is a number the document already fixed and sweeping a constant is not a question; naming one, or naming other geometry, is **E040**.
- `A` and `B` are read in the units the unknown's readers are written in: an interval of an angle is an angle, and one of a length is a length.
- An implementation MUST state that its answer is by **sampling**, and how many poses it took. A pose that did not solve or produced invalid solid geometry cannot certify the claim; the report identifies those failed parameter values, and a sweep with unresolved poses cannot be reported as holding.  A claim that holds at every sample is a claim that held at every sample; a swept claim is honest about that in the way a faceted one is honest about its margin.
- **[0.258]** **What a body holds.** Claims about solids (above), and claims over measurements (§9.7), each with or without `claim` before it: `claim every t: distance(toe, ground) <= 2mm` measures the drawing where it stands at each sample, followed along a declared parameter or solved again with an unknown held there. **[0.367]** An implementation MUST then look between the samples: about each one with less room than those beside it, for the place with the least, which is read as a sample is. It MUST say how many places it read before it did so, and it proves nothing of the places it did not read: a hump begun and ended between two samples may be missed. The claim is refuted by any place that refutes it, reported at the one it fails by most at; where one refutes it and another could not be had, it is refuted; where none does and one could not be had, it has no answer; and where it holds an implementation SHOULD say the sample with the least room. A comparison's room is how far its sides may move before it fails; of a condition of several, each is taken over the most it comes to at any sample, `and` the least and `or` the greatest. A frame's roll turns the solids placed under it and no geometry a claim measures, so over one a claim over measurements is **E040**. Any other statement in the body — a relation (`l parallel m`), which is judged where the drawing solved — is **E040**. Through 0.257 a comparison written without `claim`, and a relation, were judged nowhere and said nothing, and a comparison written with it was E103.
- **[0.405]** **Bounds.** Over a declared parameter a body holds the bounds a limit does (§9.6), each claimed: `claim every t: m distance(>= 3mm, along: std.z) guard` asks of the drawing as it solved what `every t: …` moves it to meet, is read along `t` as that limit is, and moves nothing. It holds, is **violated**, reported at the instant it fails by most at, or has no answer, with why; held, it is read and not proved, and is no theorem. Over anything else, a frame's roll or an unknown, a bound is **E040**: compare its measurement.

*Non-normative:* the two together are what make a drawing's claims a test suite for the *object* rather than for one picture of it at one moment.  The loop an author works in — write, run, read the verdicts — needs the verdicts to be about the thing being made.

### 9.9 Relation words **[0.48]**

```
a horizontal b := a level(v) b
horizontal l := l.p1 level(v) l.p2
flat l := l perpendicular t
a above(d) b := b distance(d, along: v) a
```

A **relation word** is defined at the top level of a file — never inside a body — as a component is: the word between its two operand names (infix) or before its one (prefix), its parameters in parentheses after it, `:=`, and the **one** relation it stands for. A statement writing the word, `p horizontal q`, `r above(d: 7mm) q`, is that relation with the operands and the parameters put in, expanded where the statement stands (§14.1) as a component's body is.

- **Operands are entities**, aliased as a component's entity formals are (P1); their kinds are checked by the relation they reach, where the word is expanded (`p above(d: 1) l` of a line is **E040**, as `l distance(…, along: v) p` would be). A body may read an operand's members (`a.p1`), **[0.185]** and of an instance the datums of its frame (`g.std.origin`, §8), so a mate is a word: `std`'s `g seats(turn, up, east) p` holds `g.std.origin` on `p`, `g.std.z` along `up` and `g.std.x` turned `turn` from `east` about `up`, **[0.152]** and of a point drawn in a plane the plane it is drawn in (`o.plane`, §6.7): a word about a point in a view reads the view from what it is given, so the body stays closed (`f spins(ratio) o := { o in f.axis; f.axis parallel o.plane.normal; fix(ratio == ratio, advance == 0mm) f }`). Given a point standing in space, that is **E040** where the word is written.
- **An operand may be typed by an interface** **[0.217]**: `s: Seated seats_in h: Seat := { … }`, the interface written after the operand's name as a component's group formal writes it (§8.1), by its path where a module defines it (`h: std.ports.Seat`). A use is held to it as a call is to a typed formal: what the operand lacks of what the interface asks is **E103** at the operand, naming the member; and inside the body the operand holds only what the interface declares, so reading another member is **E101**. A type naming no interface is **E101** where it is written. An operand written bare is read as before. A **port** is a group a component declares of its own geometry, typed so (`std.ports`), and **a part that hands out a datum of its own in one stands in a frame of its own** (§8), as one whose `std` something outside reads does: a mate through the port places it (`docs/ports-plan.md`).
- **Parameters are numbers, selector words or entities** **[0.83]**, given **by label** where the word is written, as a call's numbers are (§4.1) — but **[0.152]** a word of **one** parameter may be given it bare, as a constraint word of the language takes its one number (`r above(7mm) q`, as `distance(80)`): a value given by position to a word of two or more is **E004** (`b offset(dx: 30, dy: 12) a` stays labelled, so nothing in order is ambiguous), one given a word of none, a label the word has not and a parameter left out are **E040**. Which a parameter is is how its body reads it: a name read in a dimension, a pin or a seed is a number (written in as the text it was given, read where the word is written); one standing where a selector's word does (`side: s`) is a word; and one standing where an entity does — an operand (`P.v parallel up`), an entity or a direction in a relation's parentheses (`level(s)`, `along: s`), a declaration's child — is an entity, given a reference read where the word is written and aliased in the body as an operand is (`up: std.z`; one that names nothing is **E101** at the argument, and one that is no name **E040**), or a direction word put where it stands (`s: up`) where no name there is spelt so. A name read as a number and as either of the others is **E040**. A parameter only passed whole to another word (`a level_with(e) b := a both(along: e) b`) is what that word reads it as.
- **The body is closed** over its operands and parameters (§5): a reference or a name it reads that is neither — another entity, a value of the file, a datum — is **E101** at the definition. A word whose body states another defined word is that word's expansion in turn, resolved from the file the body is written in; a word reached again while it is being expanded is **E003**.
- **An error inside the expansion is reported where the word is written**: every place in the body is the word's own place in the statement that writes it, and a dimension that is one of the word's parameters is the argument the statement gave it — so its callout shows that argument, and editing the callout edits it.
- A word that is a word of the language's own — an element keyword, a trailing clause, a modifier, a body word, a word opening a statement — or a constraint word of the language **of the same fixity** is **E071**; so is a word defined twice in one file with one fixity. An infix word and a prefix word of one spelling are two words, told apart by where the word stands: `std.place` defines `a horizontal b` of two points and **[0.408]** `horizontal l` of a line, and one import brings both (§14.4).
- A word nothing defines where it is written is **E102**, naming the `use` that would import it where a module defines it.
- **A use may be named** **[0.149]**: `rim := plate.c0 round(r: 3mm) plate.far` (and the prefix
  form, `rim := round(r: 1mm) dish.pocket`) is the use, what its body makes standing under the
  name — a solid it makes is a face's route past the body by it (`plate.rim.taken.round`, the
  name alone every face the use made), so two named uses' faces stay apart where two uses
  written bare share their body's names. The name is the body's like any other: given twice, or
  to a declaration beside it, it is **E001**. Only a word a file defines makes anything a name
  stands for: a word of the language's own named is read as the declaration it would name, and
  refused there.
- The statement keeps its identity: its placement, classes and `claim` are the statement's, and a constraint the body states is **described in the word as written** (`p horizontal q`), not its expansion. A body states its relation alone: a placement or a class in it is a syntax error.

**A body may be several statements** **[0.50]**: `l1 flush(d) l2 := { l1 parallel l2; l2.p1 distance(d) l1 }`, in braces, one per line, for one fact about the operands that takes several rows. It may declare the geometry its relations need (`private ab := line(a, b)`), which each use makes anew, under a name of the use's own, and read only what it declares besides its operands and parameters. Every relation a use makes is the statement's: deleted with it, described as it, a placement on it going to the one relation when it makes one. A body may write other words and use sets (§6.21), a set written in place included (`a orbits(r) o := a in std.sets.Sphere(o, r: r)`). An infix word is a relation **between** its operands — distance, symmetry, flushness; that each stands on a third thing is said of each (`a in P`), not made a word.

**A word and a set are one predicate** **[0.50]**: a body over parameters (in parentheses, given at the call) and bound variables (a word's operands, a set's point, written where the definition shows them and filled at the use), applied by one rule — under a name of the use's own, each bound variable the operand the use wrote, the body closed over what it was given. A component instance is the case with no bound variable, stated where it is written. An operand that names nothing is **E101** once, where it is written, and not again at each place in the body that reads it. *Open, non-normative:* a word as a value (#80). The standard library defines `horizontal` and `vertical` between two points as words (`std.place`, §14.4), and where one point stands from another (`b offset(dx: 30, dy: 12) a`, `b right_of(d: 30) a`, `left_of`, `above`, `below`), where a point stands in a plane's frame (`p coords(du: 20, dv: 5) P`, `p on_u(d: 20) P`, `p on_v(d: 5) P`), two lines crossed (`a skew(theta: 90deg, e: 20mm) b`) and one line turned from another (`a turned(theta: 180deg) b`). **[0.154]** A frame's joint is said so too, the frame the subject: `f turns(r) l`, `f screws(a) l`, `f spins(r) o` and `f slides(a) l` (`std.motion`, §6.14). **[0.83]** `P square(up: d) l` stands plane `P` square to a line or an axis `l`, its `v` along `d` and its `u` square to `d` and to `l` — three statements, since a plane's axes are not held square (§6.7); with `d` square to `l` its normal runs along `l`, and where `d` is not that is no conflict: the normal is `l`'s part square to `d`. Each is two dimensions or a dimension and a level, said as the one fact they are. **[0.53]** A body may state an energy over an operand (§9.10): `hangs(L: 150mm) rope` (`std.shapes`) is a curve that long, hanging.

**A word may make solids** **[0.69]**. A body in braces may hold, beside its relations and their
declarations, blocks (`repeat a in A { … }`, §12.8), instances, sets and body statements, so a word
over faces can make a solid of a set and join it to a body: `taken cut A.body`, where `A.body` is
the solid the face path `A` is a face of. Each use makes them anew, under a name of its own, as a
body's declarations are. That is how the standard library says `round` and `chamfer` (§6.9):

```
A relieved(d) B := {
  repeat a in A {
    others := { b | b in B.faces; b != a }
    repeat b in others {
      groove := { p | p distance(<= d) a; p distance(<= d) b; p in a; p in b }
      relief := solid(groove)
      relief cut A.body
    }
  }
}
block.near relieved(d: 1mm) block.south
```

### 9.10 Energies: `minimizes` and `maximizes` **[0.53]**

```
rope minimizes integral(p.y over p)
strip maximizes integral((p.x * t.y - p.y * t.x) / 2 over (p, t))
rope minimizes 2 * integral(p.y over p) - integral(p.x over p)
```

`k minimizes E` is a statement about the curve `k`, as `horizontal l` is about a line: the word is indicative, never an instruction. Its **energy** `E` is a sum of terms `c * integral(EXPR over p)`, each a constant `c` (1 where none is written) times an integral along `k` of `EXPR`, read at the point `p` running along it — and, written `over (p, t)`, at its unit tangent `t` there, and, **[0.275]** written `over (p, t, kappa)`, at its curvature `kappa`, signed, positive where `k` turns counter-clockwise from `u` to `v` — **weighted by arc length**. `EXPR` reads `p.x`, `p.y`, `t.x`, `t.y` (the point's coordinates in the view `k` is drawn in), `kappa` (one over a length) and numbers in scope; any other name is **E101**. Where the document names a unit the point is a length and `EXPR` is dimension-checked: a power of length, never an angle, every term of one energy the same (**E103**). **[0.57]** Any power, not only a whole one: a speed `sqrt(h - p.y)`, a slowness `1 / sqrt(h - p.y)` or a weight `10mm / p.y` is an energy.

`k minimizes E` states that **`k` has the shape that makes `E` stationary** among every shape from its start to its end of its length: **[0.55]** the solution of `E`'s Euler–Lagrange equation — in arc length `s`, with the tangent at angle `θ`, the Hamiltonian `H = f(p, t) + λ·t` stationary in the direction, `p' = t`, `λ' = −f_p`. `k maximizes E` is `k minimizes -E`. The curve's **ends** are what it hangs between, so they keep the freedom they have: the curve is a function of its ends and its length, and adds no freedom of its own to the drawing (§16.3). Several energy statements over one curve are **one energy**, their terms added: order-free (P2), as a body's operations are. What is solved for is stationarity; that the stationary shape is the extremum the word names is **judged**, as a claim is (§9.7, below).

- **What it is over.** **[0.55]** An energy is over a free curve (§6.1); over anything else it is **E040**.
- **Its length.** Held by `length(L) k`, the length is that. **[0.57]** With none, the rest of the drawing may determine it — with the curve's ends and what the drawing places without the curve held, no motion left changes it: a placed point the curve passes (a span and a sag), a held line it touches — and it is solved for like any unknown. Where nothing does, it is where `E` is stationary in it too — transversality, `H = 0` at the end: two points and an energy with no length is a geodesic of the weight `f`, the straight line between them where that is one. A free point on the curve moves with it and determines nothing. A length nothing holds and for which none is found that settles it — a hanging rope only lowers its energy as it lengthens — is left a freedom of the drawing, no row seeking a length that is not there, and SHOULD be said at the energy (**W114**).
- **A peg presses; a drawing relation yields.** A relation between the curve and other geometry that is still free is satisfied by that geometry: a line drawn tangent to a hanging rope moves onto it. **[0.55]** A held point the curve is stated to pass (`peg in rope`, `peg` held) is a **peg**: the curve's problem passes it, its costate free to jump there — a point force — and its direction with it: the rope drapes over the peg in a corner, the place along the rope where it does solved too. Any other relation whose every operand but the curve is held is **E040**: a held line pressed against the curve meets it at a corner, so no smooth tangency to it is stationary. **[0.59]** That corner is `k touches L`, `L` a line: the curve's problem passes the line at a place on it its own, the costate's jump — the force the line bears — square to the line, so nothing holds it along the line, and `H` unbroken. The place on the line is solved with the place along the curve; the verdict's Hessian takes both. The line's points are the curve's to read, as its ends are: held or not, the curve is a function of where the line is, so a line the drawing leaves free moves (a drag) and the curve with it. Where the curve crosses the line the force is none and the curve as it would be. `touches` over a curve that is not free is **E040**, and an implementation MAY bound how many lines one curve touches (**E040** past it); it holds no length.
- **The solution set is the stationary points (P3).** A stationary curve may be a minimum, a maximum or a saddle, and the seed decides which the solve reaches. The diagnosis MUST say which — **[0.55]** by Legendre's condition (the Hamiltonian's sign in the direction along the curve), Jacobi's (no point conjugate to an arc's start before its end), and, with pegs or a free length, the energy's Hessian in where they are — and SHOULD say it where the statement is written, as a claim's verdict is (§9.7): `minimum`, `maximum`, `saddle`, `degenerate` where the second order cannot tell, or `unsolved` where no stationary shape was found. A `maximizes` answered `maximum` found what it asked for. A non-minimum is reported, not refused.
- A relation word's body may state an energy over its operand: `hangs(L) k := { length(L) k; k minimizes integral(p.y over p) }` (`std.shapes`).

- **[0.275]** **An energy of the curvature.** A curve whose energy reads `kappa` has, besides its ends and its length, the **direction** it points in at each end. `k tangent(at: a) l`, `a` an end of `k`, holds one (an end of a free curve is on it, and no contact need say so). Where the drawing determines a direction it is held; where it does not, the energy is stationary in it, which is no moment there: `m = −∂f/∂κ = 0`. So `strip minimizes integral(kappa^2 over (p, t, kappa))` of a stated length is Euler's elastica, pinned or clamped as its ends are. It is held at its ends alone: geometry the drawing holds, pressing it between them, is **E040**, as is `k touches L`; with no length stated, a held point it passes sets its length.

- **[0.276]** **An energy in space.** Over a free curve in space `EXPR` reads `p.x`, `p.y`, `p.z`, `t.x`, `t.y`, `t.z` in the drawing's own coordinates; a `z` over a curve drawn in a plane, and `kappa` over one in space, are **E101**. All the above holds of it: its shape is a function of its ends and its length, so `rope minimizes integral(p.z over p)` hangs in the upright plane through its ends, which nothing states. Points and lines are held to it as to any curve in space. Held geometry pressing one of held length, and `touches` over one, are **E040**.

*Open, non-normative:* a curve of the curvature held between its ends, a natural end condition (an end free to slide, varied with the curve), and a peg, a corner and the curvature of a free curve in space. **[0.222]** An integral as a statement of its own, over a solid, a face or a beam and reading other geometry, is §9.12; an energy's integral along a curve is not yet one.

### 9.11 Load scenarios **[0.164]**

```
scenario lift {
  fixed arm.base
  load arm.tip (0, -500N, 0)
  deflection(arm.tip, along: down) <= 0.5mm
  safety(arm) == 2
}
scenario overload: lift {
  load arm.tip 1kN along: down
  claim safety(arm) >= 1.25
}
scenario free {
  fixed arm.base
  claim mode(arm, 1) >= 120Hz
}
```

A **scenario** is a load case: the supports a body is held by, the loads it carries, and the **requirements** judged under them — what an analysis of the solved drawing reports, compared with a number. A drawing states as many as it has load cases. A scenario **adds nothing to the drawing**: no entity, no unknown and no row, so the drawing's solve, its DOF ledger (§16.3) and its diagnosis are those of the document with every scenario deleted, and every scenario is read over the one solved drawing — but for **[0.168]** a driving deflection of a frame, **[0.170]** of a region read in its plane, or **[0.172]** of a prism read in three dimensions, which is a row of the drawing (below).

- **Where it stands.** At the top of a document, or in its `preview` (§14.4); in a component, a block (§12) or an `in` body it is a syntax error, since each copy would be a scenario of its own. Its name is a scenario's, apart from the body's names: two scenarios of one name are **E001**, and a scenario's name collides with no geometry.
- **Its body is lines, not statements.** Each line is a support, a load, a requirement or **[0.170]** a reading in the plane (below), and nothing else: a declaration is a syntax error ("a scenario adds no geometry"), and what a load is applied to — a patch, a pad — is drawn in the body and named here. So a scenario is a statement block like `when` (§12.9), reading the enclosing body's names with no prefix of its own, and not a component: it takes no arguments and is never instanced.
- **Supports.** `fixed X` holds `X` from moving and turning, `pinned X` from moving alone; `along: d` holds only the motion along the direction `d` (a roller is `pinned b along: up`).
- **Loads.** `load X (fx, fy, fz)` is a force in the world's axes, and `load X f along: d` one of size `f` along `d`; `pressure F p` pushes into the face `F`; `accelerate B (ax, ay, az)` is a body load, the body's density times the acceleration. A force is a `Length·Mass·Time^-2` (`N`, `kN`), a pressure a `Length^-1·Mass·Time^-2` (`Pa` … `GPa`), an acceleration a `Length·Time^-2` (`9.81m / 1s^2`); anything else is **E103** at the number. A vector of two components is a syntax error — in a plane, a load is written along a direction.
- **What they are applied to** is read by the selectors every operand is (§6.21's faces as sets): a point, an edge (a line, an arc, a circle, a spline, a curve), a face, a solid, or the faces a path past a solid names (`arm.base`, `plate.near`). A plane, an axis or any other datum is **E040**; a pressure on anything but a face **E040**; a name nothing gives **E101**. `along:` names an axis or a line, else **E040**.
- **Requirements** are written over an **output**: `deflection(X)` (a length; `along: d` reads it along a direction), `safety(B)` (the least factor of safety, a plain number), `mode(B, n)` (the `n`th natural frequency, counted from 1, a `Time^-1`), `buckling(B)` (the factor on the loads at which `B` buckles, a plain number), `compliance(B)` (the work the loads do, an energy), **[0.296]** `stress(P, along: d)` (the normal stress at the point `P` in the direction `d`, `d·σ·d`, a pressure, a tension positive: below) and, through 0.174, `mass(B)` (a mass) — **[0.175]** no output now: what a body is made of answers no load, so the drawing states it (`mass(m) B`, below), and `mass(…)` or `volume(…)` in a scenario is refused where it is parsed, naming that statement. Each compares with `<=`, `>=` or `==` a number the drawing states — of the output's dimension (**E103**), never reading an unknown of the solve (**E040**) — and is one of three grades, the three a statement already has:
  - `claim …` is judged after the solve and never solved for (§9.7);
  - `… == v` is a **driving** row, a square row whose value is the output;
  - `… <= v` or `… >= v` is a **bound**, kept by an optimiser across scenarios.

  Until every scenario's requirements are kept together, **one scenario's requirements drive dimensions**: a driving row in a second scenario is **E106**, saying to state it a claim.
- **Extension.** `scenario B: A { … }` begins with `A`'s supports and loads, then its own; its requirements are its own alone, since a requirement is judged under the scenario it is stated in. **[0.278]** The two may be written in either order (P2). A base nothing states is **E101**, and a scenario that extends itself, through others or not, is **E041** naming them. Through 0.277 `A` was written above `B`. A **load combination** is no construct of its own: it is written out, a scenario whose loads are the factored ones, extending the one its supports are stated in.

**[0.166] Frames.** `arm := beam(span, post, A: b * h, Iy: h * b^3 / 12, Iz: b * h^3 / 12, J: 0.229 * h * b^3) of steel` makes the lines it names **members of a frame**, each an Euler–Bernoulli beam rigid at its ends, of the section the labels state and the material `of` names. A section is stated in the beam's own axes: x along the member, z the normal of the plane its line is drawn in, y square to both in that plane — so `Iz` is its second moment bending in its plane, `Iy` across it, `A` its area and `J` its torsion constant, all four required; `Sy` and `Sz`, its elastic section moduli, are optional and read by a factor of safety alone. Each is a power of length — written `65104 * 1mm^4`, or **[0.231]** `65104mm^4`, the power after a literal being its unit's (§3.3.1; through 0.230 that was (65104 mm)⁴) — positive, and a number the drawing states or **[0.168]** one read over its declared unknowns (**E103**), and a label no section has is **E103**, twice **E001**. Each target is a line drawn in a plane (**E040**; a line standing in space has no plane to give its section's z) and `of` names a material (**E103**). `beam` is a word only as a definition's call. A beam **adds nothing to the drawing** — no entity, unknown or row — and is named by a scenario as the beam it is: what a body load (`accelerate arm (0m / 1s^2, 0m / 1s^2, -g)`), a force spread along its members (`load arm 2kN along: down`) and an output (`mode(arm, 1)`, `safety(arm)`) are of — and **[0.175]** what the drawing states it is made of (`mass(10kg) arm`, §9.11); a support or a pressure on one is **E040**.

**The drawing is the mesh.** Members join where their ends meet, or where an end lies on another member, and a point the scenario names that lies on a member cuts it there; a frame is the members joined to one another, and a requirement reads the frame of what it names. A support holds the joints it names (`fixed` their moves and turns, `pinned` their moves, `along: d` the move along a world axis); a force at a point loads its joint. The frame is analysed at the solved drawing in the document's units, its material read back into them: `deflection` a joint's move (the worst of a beam's), `compliance` the loads' work, `mass` its members' `ρ A L` (through 0.174; **[0.175]** the drawing's), `mode` its frequencies, `buckling` the least factor on its loads, and `safety` the yield over the greatest of `|N|/A + |My|/Sy + |Mz|/Sz` along its members. **A requirement is judged, never solved for**: an implementation reports each one's value and whether it keeps what it states — a claim kept or refuted, a driving row or a bound held or not, nothing driving it yet. Where there is no answer — the supports leave the frame free, which is said in the diagnosis's words, or its material does not state what is read of it — it says why. A refuted claim is a report, not an error. Solids are not analysed yet.

**[0.168] A frame's deflection drives.** `deflection(p, along: d) == v` in a scenario, `p` a joint of a frame, is a **row of the drawing**: the frame's deflection under the scenario's supports and loads, solved for, so the drawing's unknowns move until it holds. A section may be read over the drawing's declared unknowns — `param h: Length hint(40mm)`, `Iz: b * h^3 / 12`, any function of them, not only one affine in one — and the row sizes it; or the row places a joint, its length an unknown a dimension reads. The row counts in the DOF ledger as any row does: the cantilever whose depth is an unknown and whose tip's sink is driven leaves no freedom. A load spread along a member moves with it — the force spread evenly is the same force however long the members grow, and a body load grows with the area. An unknown a section reads is a length or a plain number and is seeded (**E040**), and one no row binds is **E040**, nothing determining it. The row is refused where it is written (**E040**) where its frame cannot be read — the supports leave it free — and where a direction it reads, `along:` its own or a load's, is one the solve moves. Every other driving requirement — a solid's, a frame's mode, mass, buckling, compliance or safety — compiles nothing yet, and is judged as before, nothing driving it. A row the source states is carried by the source alone, as a beam is: no document's JSON and no flat program holds it.

**[0.221] Where a body is made, and a face's measures.** (**[0.222]** The words below are `std.measures`'s now, each an equation of integrals, §9.12; `moment` takes its number by label, `moment(i: I, about: l) F`, and a centroid states three equations, each how far the point stands off the centroid along an axis of the world.) `area(A) F` and `moment(I, about: l) F` measure a face `F` of a solid — its area, and its second moment `∫ |(x − a) × d̂|² dA` about the line or axis `l` (in the face's plane, its second moment of area) — and `g centroid B` and `g centerofmass B` put a declared point `g` where a solid's volume (or a face's area) or its mass is centred; `B` may name an instance, which is every body under it that no other solid is built of, each weighed by its own density, so the answer does not depend on how bodies are grouped into components. A number is of its quantity's dimension, an area a length squared and a second moment to the fourth (`3.6e6 * 1mm^4`), and one the drawing states — **[0.221]** or, stated (never claimed, **E040**), affine in one unknown the drawing declares, which the row then determines (`area(L * w) hull.water`). **Stated, each is a row of the drawing** over the body's filled mesh moved by the surfaces its faces lie on, as a filled body's volume is; a point's is three rows, one an ordinate of the world. **Claimed, each is judged on the solved drawing**, over the body's own mesh, the error estimated beside it: `claim area(L * B) hull.water`, `claim f centroid hull.water` (the point within that error of where its measure puts it). Refused where written (**E040**): an area or a moment of no face, a moment about no line, a centre of mass of a face, a point's measure of no solid, a centre of mass of a body of no density. **A body kept within a half-space is the body in common with it**: `solid({ p | p in hull; p in water })`, `water := std.sets.HalfSpace(keel, std.z, d: T)`, is `hull` kept in common with the half-space, built exactly, its faces the hull's and the waterplane's (`immersed.water`); through 0.220 it was read by its field alone and measured by nothing. The half-space's height may be an unknown a measure drives: `volume(V) immersed` finds the waterline `T`. **A closed shell encloses a solid**: a set whose body is a disjunction of memberships of panels (§6.21, a set `std.panels.Developable` says) and faces of the drawing, `shell := { q | q in bottom or q in port or q in deck }`, is the union of those surfaces, and `solid({ p | p in shell.side })` is what it encloses, built exactly to the tolerance its panels are drawn to, its faces named by its members (`hull.port`); through 0.220 a face in such a disjunction was **E001**. A shell that does not close is refused, the edge bounding one face said; its side read anywhere but at a region solid's point is **E040**. A row over a body built of it moves its faces' planes and holds its panels; a panel whose rails the solve moves is **E040** where the row is stated.

**[0.175] What a body is made of is the drawing's.** (**[0.222]** `mass` and `volume` are `std.measures`'s now, §9.12, and a report says each equation's two sides: `mass(10kg) arm: 10 kg ± 0 kg == 10 kg: driven, held`.) A mass and a volume answer no load, so neither is a scenario's: `mass(m) B` and `volume(v) B` are relations of the drawing (prefix words, §9.1), `B` a beam, a line a beam is drawn on, or a solid, and the number a mass (kilograms) or a length cubed, one the drawing states (**E103** of another dimension, **E040** reading an unknown) and more than nothing (**E040**). A volume is written as its number of a unit cubed, `42 * 1cm^3` — or **[0.231]** `42cm^3`, the power after a literal being its unit's (§3.3.1; through 0.230 that was the cube of 42 centimetres). **Stated, it is a row of the drawing**: a beam's or a member's `ρ A L` (its `A L`), a prism's density times its face's area through its depth (that area through its depth) — so the solve sizes a section's area read over the drawing's declared unknowns (it reads only the area, so it determines an unknown the area reads and no other), places a joint, or moves a prism's points and radii until it holds, the prism's face meshed once where the drawing stands when the row is made and its nodes moving with the drawing, its sides lines, arcs and circles and its plane held (**E040** otherwise) — **[0.180]** and any other solid's, its boundary's nodes moving with the surfaces its faces lie on as a driving deflection's do (§9.11, [0.172]; **E040** where a face moves with nothing; through 0.179 a mass or a volume of a solid that is no prism compiled no row, **E040**). It reads no support, no load and of a material only a mass's `rho` (**E040** where none is stated). **Claimed, it is judged on the solved drawing**: `claim mass(m) B` within a hair of `m`, and — a claim alone, since a bound on a mass chooses no root (**E040** stated) — `claim mass(<= m) B` and `claim mass(>= m) B` on their side of it; a frame's members read exactly, a prism through its face, any other solid over a mesh of its own, the error estimated beside each value. An implementation reports each, stated or claimed, beside the scenarios' answers: `mass(arm) is 10kg: driven == 10kg, held`, `mass(plank) is 0.85kg: claimed <= 1kg, kept`. A row the source states is carried by the source alone, as a beam is.

**[0.170] Solids read in their plane.** `plane stress plate` (or `plane strain dam`) in a scenario reads the solid in the plane of the face it is swept from: the solid is a prism, its face swept square to its plane with no draft (**[0.199]** `solid(std.solids.Prism(F, from: a, to: b))` or the same set written by hand; **E040** otherwise, and for a target that is no solid), its depth `|b − a|` the thickness — a thin plate, free across it, in plane stress; a long prism, held along it, in plane strain. A scenario reads a solid so once (**E001**); one extending it reads its base's solids as its base does, unless it reads one again. The face is the analysis's domain, meshed by the implementation to an accuracy of its own (its boundary's nodes on its curves), a point the scenario names in it a node. What a line names falls on the region where it names it: a side of the prism (a face path naming its wall, or the edge it was swept from) is that side of the face; the solid, its face or a cap is the whole region; a point in it is a point of it. A support holds along the plane's axes (`along:` one of them; a hold across the thickness holds nothing the plane moves, and `fixed` holds what `pinned` does, a point of a plate having no turn of its own); a force at a point is a load there, one on a side is spread evenly along it and one on the solid over its area; a pressure on a side pushes into it through the depth; `accelerate` is the material's density times the acceleration. The material states `E` and `nu` (`rho` where a mass, a mode or a body load is read, `yield` for a factor of safety). The region answers `deflection` (a point's move in the plane, a side's or the solid's worst), `compliance`, `mass` (through 0.174), `mode` and `safety` (the yield over the greatest von Mises stress, read at the nodes, with `σz = ν(σx + σy)` in plane strain). It has no `buckling` — a plate buckles out of its plane, which it has no move for — no answer under a load or a pressure across its plane, and no `safety` where a sharp re-entrant edge leaves the stress unbounded; each is said. A driving `deflection(p, along: d) == v`, `p` a point of a region read in its plane, is a **row of the drawing** as a frame's is: the region is meshed once, where the drawing stands when the row is made — seed it near where it will be solved — and within the solve its mesh keeps its elements while its nodes move with the drawing: a node at a point is that point, a node along a side the side's point at its parameter, the nodes inside follow the boundary. So the drawing's points and radii move until the deflection holds, and the row counts in the DOF ledger as any row does. A region the row moves is bounded by lines, arcs and circles (a side that is a spline or a curve is **E040**), and the plane it is drawn in and the directions it reads are held (**E040**), as is a region its supports leave free. A deflection the row is driven to is reported as the row reads it; a claim reads the solved drawing meshed afresh, which agrees to the mesh's discretisation.

**[0.172] Solids read in three dimensions.** A solid a requirement names — made of a material, and read in no plane — is read as the solid it is: its volume is the analysis's domain, meshed by the implementation in quadratic tetrahedra to an accuracy of its own. A prism is meshed as its face's mesh stacked through its depth, its curves' nodes on them and a point the scenario names in it a node; any other solid (turned, united, cut) by refining its exact boundary, its edges kept, a point naming the node nearest it. What a line names falls on the solid where it names it: a face path its faces — a body names its parts' faces by their routes from it (`bar.tail.right`), and a line naming a part of a body rather than the body is said, not read — a prism's edge the wall swept from it, the solid the whole, a point in it a point of it. A support holds along the world's axes (`along:` one of them; along any other direction it has no answer yet), and `fixed` holds what `pinned` does, a point of a solid having no turn of its own; a force at a point is a load there, one on faces is spread evenly over them and one on the solid through its volume; a pressure on faces pushes into them; `accelerate` is the material's density times the acceleration. The material states `E` and `nu` (`rho` where a mass, a mode or a body load is read, `yield` for a factor of safety). The solid answers all six outputs: `deflection` (a point's move, or the worst of faces' or the solid's), `compliance`, `mass` (through 0.174), `mode`, `buckling` (the least factor on the loads at which it buckles, none where they press nothing, which is said) and `safety` (the yield over the greatest von Mises stress, read at the nodes; none where a sharp re-entrant edge leaves the stress unbounded, which is said). A driving `deflection(p, along: d) == v`, `p` a point of a prism read so, is a **row of the drawing** as a region's is: the solid is meshed once, where the drawing stands when the row is made, and within the solve its face's nodes move with the drawing and its own move with them through its depth; it is refused where a region's is (**E040**). **[0.180]** A driving deflection of any other solid — turned, united, cut — is a row too: the solid is meshed once where the drawing stands, the point naming the node nearest it, and within the solve its boundary's nodes move with the surfaces its faces lie on — each face a piece of a prism's cap or side or of a full turn's face, a boolean trimming it without changing it, so a function of the points, radii, planes and axes that make it — and its other nodes follow them. A face of a placed copy, a sweep, a round or a region, a drafted prism or a partial turn moves with nothing yet: the requirement is then **E040**, naming the face. An implementation MAY solve such a drive on a coarse mesh first and finish it on its own; one that cannot afford a drive (a page that solves on the thread it draws on) MAY judge the requirement after the solve, as a claim is, and SHOULD say where it is driven. Through 0.179 a driving deflection of any other solid compiled nothing, and was judged after the solve.

**[0.172] Every output has its error estimated beside it** — a frame's, a region's and a solid's: the change from the same reading made twice as coarse (a frame at half its pieces, a mesh at twice its elements' size), said beside the value (`deflection(end, along: down) is 6.39152mm ± 0.026mm`). Wherever an analysis converges, the coarser reading is at least twice as wrong, and the change bounds the error of the reading it is beside; it is no bound on what the element leaves out (a beam's shear, the stress at a point a load is laid on). Where the two readings agree to rounding it is nothing.

**[0.296] A component of stress at a point.** `stress(P, along: d)` is the normal stress a solid bears at the point `P` in the direction `d`: `d·σ·d`, `d` of unit length, a tension positive and a compression negative. The point and the direction are both always written (a syntax error without `along:`); anything but a point is **E040**. It is read of a solid read in its plane or in three dimensions, at the place the point stands, the elements' stresses averaged at the nodes; in its plane, along a direction across it, it is nothing in plane stress and `ν(σx + σy)` in plane strain. A point standing on a sharp re-entrant edge has no answer, the stress there being unbounded, and is told to round the edge; a point off the edge is read. A frame has none: a member's stress is spread over its section, which a point on its line does not say. `==` is judged, as every output's but a deflection's is; it drives nothing yet.

**[0.296] An edge drawn off its prism's plane is itself.** An edge a line of a scenario names, drawn in the plane its prism's face is drawn in, is the wall swept from it, over the whole depth. One drawn parallel to that plane and off it, running along a wall — a line round a plate at half its thickness — is that line on the wall and no more: a support on it holds the points standing on it, so what it holds may turn about it. A force along such an edge has no answer yet, and says so. A solid read in its plane has no depth to tell the two apart, and reads either as the side. Through 0.266 both were the wall.

This draft analyses frames, solids read in their plane and solids read in three dimensions, each output with its error estimated beside it: the other outputs driving a dimension, and every scenario's requirements kept together, are the subject of later drafts (#510). Presentation of a scenario (a deformed shape, a stress field) belongs in the drawing (`.svd`), never in the model.

---

### 9.12 Integrals **[0.222]**

`integral(EXPR over p in S)` is the integral of `EXPR` over the set `S`, read at its point `p`, by `S`'s own measure: a solid's volume, a face's area (a face of a solid, `hull.water`), a beam's section along its length (a beam, or a line one is drawn on) — or, `S` naming an instance, every solid under it that no other is built of, each once. `p` is bound by the integral and names nothing of the drawing: no rewrite touches it, and a drawing's own `p` is not read inside. **The body reads its point through a distance alone** — `distance(p, X)` to a point, a line or an axis (the line produced) or a plane (unsigned), and `distance(a, b, along: d)`, the signed ordinate of `b` from `a` along `d` (an axis, a line or a plane's normal, made unit), one of `a` and `b` the point — and **`density(p)`**, the density of the material of the body the point is in (§6.9; a body of no `rho` is **E040** where an integral over it reads one, and a face weighs nothing). A distance squared is its square (`distance(p, l)^2`). Every other number of the body is the drawing's constant: an unknown there is **E040** (it belongs outside the integral). Its dimension is the body's times its measure's, a length cubed or squared.

**An equation of integrals is a statement of the drawing**: `LHS == RHS`, each side arithmetic over integrals, numbers and the unknowns the drawing declares, the two of one dimension (**E040**; a bare number stands anywhere). Stated, it is **one row** the solve holds — the bodies its integrals are over meshed where the drawing stands, their boundaries moving with the surfaces their faces lie on as a driving deflection's do (§9.11), and what their bodies read moving with the drawing — so an unknown on either side, or one the bodies' shapes read, is determined by it: `integral(1 over p in immersed) == V` finds a waterline, and `integral(density(p) over p in boat) == 1000kg / 1m^3 * integral(1 over p in immersed)` floats a boat where it weighs the water it displaces. **Claimed**, it is judged on the solved drawing, beside its left the error estimated in it, and may be a bound, `claim integral(…) <= v`; a bound stated chooses no root (**E040**), and a claim reading an unknown nothing determines binds none (**E040**). A body that is a polynomial of degree two or less in its point is read exactly on the implementation's mesh as its moments are; any other to that mesh's quadrature, the error estimated beside it.

**[0.363] A claim over a file's body may be undecided.** The faces of a body a file gives (§14.4) meet only to the file's tolerance, and so do those of a solid made from one: its volume, its area and its moments are known only as nearly as the gaps between its faces allow. A claim of integrals read off such a body closes the gaps, gives beside its left what they can hide, and where its two sides stand nearer than that it is **undecided**: neither kept nor refuted, whichever way the number leans, and a report MUST NOT say it is kept. It is the word a claim about solids has where it cannot be settled (§9.8). An `==` within the gaps is undecided too. A solid the drawing makes is built with faces that meet to within a hundred-thousandth of a millimetre, and gaps that narrow are read as none, so its claims are not undecided so.

**A face drawn [0.261].** `S` may be a face drawn in a plane (§3.2's region, of no solid), by its area, its holes left out: `claim area(>= 80mm^2) slot`, `claim 2 * 7 * 2.51mm^2 / integral(1 over p in slot) <= 0.45`. It is read off its edges exactly, where the drawing stands. An equation over one is claimed, each of its integrals of a body of degree two or less in its point and over solids or faces: stated, of a higher degree, or beside an integral over a beam, it is **E040**.

**The measure words are `std.measures`'s** (§14.4), each an equation of integrals: `volume(v) B` (`∫ 1 dV == v`), `mass(m) B` (`∫ ρ dV == m`), `area(a) F`, `moment(i, about) F` (`∫ r² dA`, `r` how far each point of the face stands off `about`), `g centroid B` and `g centerofmass B` (for each axis of the world, the first moment about `g` along it over the measure, nothing). A file imports them by name, `use std.measures (mass, centroid)`; written with no import, each is **E102**, naming the module. **A word's number may be given as a bound**: `claim mass(<= 2kg) arm` gives `m` its number and turns each comparison the word's body states with `m` alone on one side into that bound — `integral(…) == m` read `integral(…) <= m` — so every relation word of a file may be claimed so; a parameter given a bound that its body compares nothing with is **E040**. A report calls each equation by the word's use that stated it and says its two sides: `mass(10kg) arm: 10 kg ± 0 kg == 10 kg: driven, held`.

Through 0.221 `integral(…)` outside an energy (§9.10) and `density(…)` were **E001**, and the six measure words were the language's own (§9.11).

### 9.13 The least of a number: `least L` **[0.370]**

```
param L: Length hint(6m)
length(L) ladder
least L
```

`least L` states that **no freedom of the drawing makes `L` smaller**. `L` is a number the document declares and gives no value (`param L: Length`, `Angle` or `Scalar`, §6.3). The word is indicative, as `horizontal` is: it says what is so of the drawing.

- **What it holds.** Among the drawings that meet every other statement, equations and bounds alike, this one is where `L` is least of all those near it. To first order: no motion the equations leave, and no bound the drawing stands on forbids, lowers `L`. To second order: `L` rises along every such motion that holds it to first order. A place where `L` is greatest, or least one way and greatest another, does not meet the statement, and a solver MUST NOT report one as solved.
- **Near where it is drawn.** `L` may be least at several places. Each is a solution, as each root of an equation is, and the seeds decide which is reached. A report says so: `least near where it is drawn`. A bound or an orientation says which is meant.
- **What it takes.** It takes the freedoms `L` depends on and no other: a freedom that leaves `L` as it is stays one. The ledger (§16.3) counts them at the statement. The drawing is then held as by any equations: a drag moves only what is left free, and a claim is judged there.
- **Bounds.** A bound still only rules out (§9.6): it adds no equation and moves nothing. It is `least` that moves, and the bound is where it stops. So the least may stand on a bound's edge, and the report names each that holds it there. A bound may read `L` where no equation does (`p distance(<= L) q`), since `least L` settles it: the least number no less than each of several is their largest, at its least.
- **Along a curve, and along a parameter.** So may a bound at every point of a curve, or at some, and a limit along a parameter (§9.6): `every q in path: ground distance(<= eps, along: std.z) q` with `least eps` is the narrowest band the path keeps to. The least then stands on such a bound at as many places as hold it up, and an implementation that reads the curve or the parameter at some of its places judges it at those. A drawing followed over a parameter keeps the numbers so found.
- **Where there is none** the solve fails, and the report names the statement and why: `L` falls without end, with the point that runs off; or nothing holds it up and it shrinks to nothing, the drawing with it; or its least is exactly nothing, every other statement still met there, and is to be stated `0`; or it falls until another length comes to nothing, or a circle to a point, or until a stated orientation would turn over, or a curve a bound is read along would stop short of its interval, its motion at a limit, which is named with where it is. A signed measure is not at an end at nothing: `L` may be least below it. Where the second order of a statement cannot be told surely, the report names that statement, and `least L` is not met; where it cannot tell a least from its neighbours, the report says that. Where `L` is held up along a curve or a parameter and still falls, but more slowly than its bounds are judged, a solver may stop, and MUST then say so in place of calling it least; the drawing keeps the freedom `L` falls by.
- **Where nothing moves `L`** the statement takes nothing, and is warned of (**W125**).
- **Two of them** in one drawing MUST share no freedom. Two that do are refused, naming both: which gives way to the other is the designer's to say.
- **Where it may stand.** It is a statement of the document's own drawing, at its top. `least` of a number with a value, of one that runs (§6.3), or of anything else is **E040**, as is a second `least` of one number. In a component or a block it is **E001**, and so is `claim least L`: what a claim can judge is where the least fell.

## 10. Paths *(retired)* **[0.302]**

Through 0.301 this section specified `path NAME: ccw = a -> b ~C~ c`, a named and oriented traversal of points already declared, its arc segments, and fragments of one composed by their ends into a boundary. No implementation read it. A contour is a chain (§6.6), which declares the edges it walks, and what this section was for is said there:

| through 0.301 | now |
|---|---|
| a named traversal, `path outline: ccw = …` | a chain bound to a name, `outline := line(a, b) -> line -> …` (§6.6) |
| a segment between points already declared | a link given them, `line(a, b)`, or one naming a line or an arc drawn elsewhere (§6.6 **[0.253]**) |
| the way an arc is walked: the path's orientation, or `rev` against it | the arc's own, counter-clockwise from its start or `arc(sense: cw)` (§6.9 **[0.128]**), and a chain MAY enter one at its end (**[0.129]**) |
| an arc segment's ends held to its circle (§10.4) | the arc's own ends, and each corner one point by the threading of `->` (§6.6) |
| fragments composed by their ends (§10.5) | a block's body ending mid-joint, `-> }`, threaded onto the next copy (§6.6) |
| a boundary that closes, E013 where it does not | `-> close` (§6.6), and a face's loop, **E080** where two edges do not meet (§6.8) |

`path` is still the type of a component's formal that takes any edge or curve a point runs along (§4.1 **[0.79]**), and E011, E012 and E013 are withdrawn with the section.

---

## 11. Hints

**[0.2]** A hint is one of the two seed forms; the other, and the primitive, is the inline seed of §6.4. Everything in this section applies to both, and "hint" below should be read as "seed". Use `hint` when inline cannot say it: seeding an entity declared elsewhere, or seeding from an expression over other geometry. The statement form below is not implemented; the reference implementation seeds inline only (§6.4).

```
hint t.lead(x: center.x + root.r, y: center.y)
```

`hint REF(key: EXPR, …)` seeds the entity `REF`'s named scalars at the values of the expressions (evaluated with whatever definitional values and previously seeded values are available; a quantity with no seed of its own reads its provisional one, as an inline seed's does (§6.4 **[0.12]**)).

Normative invariant (**Invariant H**): *for every program P, sol(P) = sol(P minus all seeds).* Implementations MUST maintain a statement classification sufficient to verify Invariant H syntactically — i.e., the seed class is closed under everything the grammar allows in a seed, and nothing in the seed class can generate residuals or alter aliasing.

**[0.2]** §4.3 is how that classification is meant to be maintained: a number inside `hint(…)` is seed-class and every other number is not, so the check is a look at the clause rather than an argument about the statement.

Hints on entities inside a `ring` seed the fundamental-domain representative (§12.4). Hints MAY use block indices in `repeat`/`cycle` (where each instance is a distinct variable) and MUST NOT use them in `ring` (**E015**: there is only one representative to seed). **[0.47]** Nor may anything else in a ring's body: a relation, a count or an argument that varies with the index is not a turn of the representative's, and a quotient solve would state only the representative's (**E015**).

---

## 12. Repetition

Three constructs, three meanings. All take a compile-time `Int` count and an optional index binder. **[0.289] A count may measure the drawing** (§6.14): `repeat ceil(length(rafter) / 7in) as i { ... }`, and a `cycle`'s or a `ring`'s alike. The drawing is solved without the block's copies, the count read there, and the block made with that many; the count MUST come to the same number where the drawing solves with them, and one that does not depends on its own copies and is refused (**E107**). A number within the solve's tolerance of a whole one is that whole one, in the count and under `floor` and `ceil` in it. A count that is a length or an angle, is negative or is no whole number is **E103**; a measurement of a name that is no geometry is **E101**. **[0.72]** A fourth block repeats nothing: `when` makes its body once or not at all (§12.9).

### 12.1 `repeat` — open array

```
repeat N as i { ... }
```

Pure elaboration: N copies of the body, index `i` ∈ 0..N−1 available in expressions and hints. `next`/`prev` are illegal in `repeat` (**E020**); cross-instance references use explicit indexing `name[k]` from outside or arithmetic indexing patterns from inside. **[0.8]** A body ending mid-joint (§6.6) states its trailing joint between consecutive copies and leaves the last copy's unstated — the joint is the block's own statement, so this does not put `next` in the body's scope.

**[0.322] A copy in a copy has an index of each block**, the outermost first: `hole` made in a `repeat 3 as j` within a `repeat 2 as i` is `hole[i][j]`, `hole[0][0]` to `hole[1][2]`, in a reference and wherever a name is published. Each `repeat`, `cycle` and `ring` the name is declared under, up to the instance or the document that holds it, gives one index; a `when` gives none, and an instance has its own (`row[1].hole[2]`). A name written with fewer indices than it has blocks, and at least one, is **E101**, as one with more is, and the refusal MUST list the names; it is never read as one block's index over every copy of the other's. A face path that writes a step with no index still names every copy's (`part.hole`). Inside a copy a name is read from the nearest scope out, so `hole[j]` in the outer block's body is that copy's own.

### 12.2 `cycle` — structural closure, no symmetry

```
cycle N as i { ... }
```

Elaborates N copies; `next` denotes instance (i+1) mod N and `prev` instance (i−1) mod N. Instances are independent variables; nothing forces them to resemble one another. Use for closed chains of unequal links. **[0.8]** A body ending mid-joint (§6.6) states its trailing joint at every pair — the wrap included, so the trailing joint is the loop's closure.

### 12.3 `ring` — cyclic symmetry claim

```
ring N about center as i { ... }
```

**Semantics.** Let g = Rot(center, τ/N), the rotation by τ/N about the point entity named in the `about` clause — counter-clockwise in that point's view — or **[0.47]** about the axis it names, right-handed about the axis's direction, which MUST be held (a free direction makes g a function of an unknown; **E023**). A ring about a point turns points drawn in its view; one about an axis turns points in space (**E023** otherwise). Define the unrolled program U = the same body under `cycle N`. Then:

> sol(`ring`) = { x ∈ sol(U) : instance i+1 of every ring-local entity equals g · (instance i) }.

That is, `ring` ≡ `cycle` + symmetry constraints. `ring` is constraint-class: it restricts the solution set to the C_N-symmetric solutions. This is a normative equivalence — an implementation MAY literally elaborate to `cycle` plus per-instance rotation equalities and MUST get the same solution set as one that solves in the quotient.

**[0.2] An implementation that unrolls MUST report that it did**, per `ring`, wherever it reports the DOF ledger (§16.3). The solution sets match; nothing else does. A `ring` states symmetry so that an implementation can *exploit* it, and an unrolled one gives every bit of that back: measured on a 30-tooth gear, unrolling put the wheel outside the cluster vocabulary entirely (so it fell to a numeric residual), past the size at which a drag can be answered by moving rigid bodies, and past the size at which the numeric rank cross-check runs at all — so the dependency reporting of §16 silently switched off. None of that is visible in the solution set, and all of it is visible to a user. 0.1 let an implementation take the licence in §12.3 and skip the SHOULD in §12.4 without ever saying so; that is the gap this closes.

**The `about` clause is mandatory.** The axis point MUST be an entity invariant under g — which for a rotation means the axis point itself (trivially) — and MUST be declared outside the ring.

### 12.4 Fundamental-domain solving (SHOULD)

Implementations SHOULD solve a `ring` in the quotient: one representative per ring-local entity name; a reference `next.e` inside the body denotes g·(representative of e); `prev.e` denotes g⁻¹·(representative of e); an external reference `name[k].e` denotes gᵏ·(representative of e). Every body constraint is instantiated once over representatives with group-element annotations. Solutions lift by orbit expansion xᵢ = gⁱ·x₀.

*Non-normative:* this is N× fewer unknowns and structurally excludes asymmetric spurious roots and permutation-collapsed roots. It is why one hint seeds one tooth and the gear cannot stack its teeth.

**[0.47]** The reference implementation solves in the quotient: a copy is an entity like any other — named `name[k]`, drawn, an operand of a relation outside the ring, an edge of a face — whose numbers are its representative's turned, a linear function of the representative's and the centre's (`model::Turn`). A copy's relations, holds and claims are the representative's turned and are not stated; its curve is the representative's, turned. The ring's own turn is the representative's freedom, gauged by a statement outside the ring (`hub horizontal tip[0]`). A copy may not be held (**E023**: hold the representative), and a relation reading a turned curve is refused (**E023**) until a contact can be stated through the turn.

### 12.5 Invariance of external references

An entity declared **outside** a ring and referenced **inside** it MUST be invariant under g. Implementations MUST verify this by the following syntactic criterion, and MAY additionally prove invariance semantically:

- the axis point itself: invariant;
- a `Circle` whose `.center` is (an alias of) the axis point: invariant;
- any value-typed entity (`Scalar`, `Length`, `Angle` used as magnitude): invariant;
- **[0.47]** a plane a ring-local point is drawn `in` (a place, not a position), and anything a seed's place reads (a seed is no constraint, §11): not judged;
- **[0.177]** a standard datum of the frame an instance declared in the ring stands in (§8.2), read by a relation of that instance's body or as the operand of a relation word applied there that declares nothing: established. Copy k's instance stands in that frame turned gᵏ, and what it reads there is the representative's read turned. A declaration built on such a datum (`line(std.origin, c)`) makes the same datum in every copy, unturned, and is judged as any outside entity is — invariant only where it is one already, the axis point;
- everything else: **not** established — error **E021** ("entity referenced in ring is not C_N-invariant"). **[0.47]** So is a copy of the ring's own reached by index from inside it (`tip[2]`): it reads the same copy from every turn; a neighbour is `next.tip` or `prev.tip`. An instance inside a ring — drawn, or written in place for a curve — and a relation word or set applied there are judged by what the call wrote: `Edge(u, next.u)` reads a neighbour exactly as `line(u, next.u)` does, and `Edge(u, u[2])` is refused at the argument, not inside the component.

*Non-normative:* E021 is one of the language's best diagnostics; it converts "the solver produced something weird and asymmetric" into a precise compile-time message.

### 12.6 Nesting

Nested `repeat`/`cycle` inside `ring` (and vice versa) is legal. Nested `ring` inside `ring` requires the inner axis to be invariant under the outer generator; implementations MAY reject nested `ring` in this draft (**E022**, "nested ring not supported") and MUST NOT silently mis-solve it. Full nested-group semantics is deferred (§17).

### 12.7 The identity of a statement under expansion **[0.2]**

> **A statement inside a `repeat`, `cycle` or `ring` body is ONE statement, however many things it makes.** What tells its instances apart is the **instance path**, not the statement.

A `cycle` of thirty makes thirty entities from one line of source. That line is the statement: it is what a span points at, what a caret lands on, what a diagnostic names and what an edit rewrites. The thirty are distinguished by the sequence of block indices reached to get to each — outermost first — which an implementation MUST record alongside whatever it records about where an entity came from.

An implementation MUST NOT give each expanded copy a statement identity of its own.

**Why this is normative rather than an implementation detail.** It decides whether the language can be edited at all. Give each copy its own identity and every entity a `cycle` or a component produced names a statement that appears nowhere in the source — so a caret in the text cannot find what it draws, a diagnostic cannot point at the line that caused it, and an edit computed against a span has nothing to splice. It also hides exactly the fact a seed writeback needs (§4.3): a statement reached thirty times has thirty poses and no single one to record, and that is visible only if the thirty agree on which statement they are.

An implementation MAY still need a per-instance key for its own tables. That key is `(statement, path)`, and it is not a statement.

### 12.8 Repetition over a chain's edges **[0.27]**

```
repeat e in CHAIN as i { ... }
cycle e in CHAIN as i { ... }
```

One copy per link of a named chain (§6.6), in traversal order, with `e` a reference to that copy's edge — a constraint operand, a field (`e.p1`), an argument — and `as i` optional as before. The count is the chain's, so the chain MAY be declared later in the body (P2) or reached through an instance or a group. The copies are §12.1's (or §12.2's, with `next`/`prev`) in every other respect, and §12.7 holds. `cycle` over an open chain, and iteration over what is not a named chain or a solid, are errors at the reference (**E103**); a body declaration named as the edge is **E001**.

**Over a face's walk** **[0.113]**: `repeat e in F`, `F` a face (by name, or a `face` formal), makes one copy per edge of its loop in walk order: the links of a chain it is made of, the edges it names, or — for a face of corners (`face(a, b, c, -> close)`) — the straight run from each corner to the next, a line the face owns, drawn once and hidden as its closing lines are, whatever walks it. A face is a loop, so `cycle e in F` closes. A face with holes, a corner with no name, a stretch of a curve, and corners written beside edges are **E080** at the reference.

**Walks in step** **[0.113]**: `cycle (ea, eb) in (a, b) { … }` runs several walks — chains or faces — together, copy `k` naming the link `k` of each, as many names as walks (a syntax error otherwise). The walks MUST have as many links (**E080**, naming what each walk is), and a `cycle` MUST walk only loops. Two faces pair their edges so by their places in the walks: this is the whole of correspondence between sketches drawn apart (§6.9 [0.113]).

**Over a solid's faces** **[0.69]**: `repeat a in X { … }`, `X` a solid or a face path (§6.9), makes one copy per face `X` names, `a` the face (a face path itself, §6.21): a prism's `near`, `far` and a side per edge of its section, a revolution's wall per edge and, where the turn is partial, `start` and `end`, a body's every operand's faces under the operand's name (`pad.plate.near`). The faces are read off what the solid is made of, so one a Boolean ate is listed still and names nothing (§6.21); they are known once the solids are built, so the block is expanded then. **[0.316]** Which faces it runs over is a set of them's to say (§6.21): `others := { b | b in B.faces; b != a }`, `repeat b in others { … }`. A condition written after the face path (`repeat b in B if b != a`) is a syntax error, and one of faces in a `when` in the body is **E100**; *0.69 through 0.89 kept copies by the one, 0.91 through 0.300 by the other.*

### 12.9 `when` — a block made or not by a condition **[0.72]**

```
when COND { ... }
```

The body is made **once** where `COND` holds and **not at all** where it does not. The condition is decided at elaboration, over the numbers in scope where the block stands — the document's values and inputs with a value, a module's numbers by their paths, a component's formals bound by its call, an enclosing block's index — so it is a choice of what the program *is*, never of where the solve goes. It stands where `repeat` does: at the top level of a document, in a component body, and inside another block.

`COND` is comparisons of two numbers, `<`, `<=`, `>`, `>=`, `==` and `!=`, joined by `and`, `or` and `not` (`or` binds loosest, then `and`, then `not`); a parenthesis holds a number or a condition. **[0.219]** A condition runs on past a line's end inside a parenthesis, and where its line ends in `and`, `or` or `not` or the next opens with `and` or `or`, as a chain runs on past a line ending in a joint (§6.6): `when relief > 0mm⏎ and n == 2 { … }`. So `and`, `or` and `not` are reserved: no name may be one (§1.3). A number alone is no condition, and a comparison is no number. Each comparison is between two numbers of one dimension, as `+` is (§3.3): `relief > 0mm`, not `relief > 0`; two dimensions are **E103**. The comparison is exact, with no tolerance, so `<` and `==` are never both true. Every comparison is worked out, so a mistake on a side `and` or `or` could skip is still said.

**[0.91] Identity.** Two names of which one is no number compare by what they stand for: `a == b` holds where both name the same entity, reached through every formal and binder (a formal is what its call gave it), and `a != b` where they do not. These join numbers' comparisons under `and`, `or` and `not` alike, and are decided where the block is elaborated. A number on one side and something drawn on the other is **E103**, as is something drawn under `<`, `<=`, `>` or `>=`; a name that stands for nothing is **E101**. `when` is thereby the language's one conditional of statements: a switch is `when flag == 1 { … }`, never a `repeat` over a count of zero or one, which named what it made as copies. **[0.191]** A number that differs by case is one statement, `if(flag == 1, 3mm, 5mm)` (§3.3).

**[0.316] What is asked of faces is asked in a set of them** (§6.21), never in a `when`: the conditions of the next six paragraphs, and `a == b` where either is a face, are a set's, joined there with comparisons of numbers. A `when` that asks one, as it might through 0.315, is **E100** at its condition, naming the set to write: `repeat a in part { when a meets b { … } }` is `chosen := { a | a in part.faces; a meets b }` and `repeat a in chosen { … }`, the same faces chosen.

**[0.91] Faces by identity.** `a == b` holds where both name one face, reached through every formal and binder, and `a != b` where they do not. `c in B` holds where the face `c` is one of those `B` names, `B` a face path (§6.9) or a set of faces. `in` over what names no faces is **E103**, as is a `c` that is no face.

**[0.414] The faces a sweep has cut are asked as any others are.** A set's condition on them has the body built where the drawing solves, and is read on it; a claim is judged once the body is built, and says how near its fitted faces are held. A body that does not build is refused once, at the condition, with the reason (**E103**), and so is a condition on a face the build has no name for. Naming such a body's faces, or rounding them, builds nothing more.

**[0.187] Faces that meet.** `a meets b` holds where `a` and `b` name faces of one solid (a face repeat's binders, §12.8) that share a point of its boundary — an edge or a corner — as the solid is made by the terms that do not read its faces (§6.21), so a face a Boolean ate meets none. It is decided where the set is elaborated, and so first **where the drawing is seeded** (§4.3); **[0.202]** where a pair the condition read apart there meets where the drawing solves, it is decided again **where the drawing solves** — the document elaborated once more, every solid's faces read at the pose that solve reached — so a block is made for faces that meet in the drawing as solved, whatever the seeds of the shapes they belong to, and no seed is a design number (a circle whose radius only `radius(r)` says, a part placed by a mate, a rectangle in a turned frame). Only a solve that settles is read so: a pose a solve stopped at is no answer. A pair still read apart that meets where the drawing then solves left out a copy that would have made something, and is **E080** at the document's statement that made the block, naming the two faces. **[0.223]** Two faces of different solids are **E103**, said once at the document's statement that made the block, and the block is made for neither: an edge is two faces of one body meeting, so a round or a chamfer between a face of `wall` and a face of `plate` that no `union` makes one is no edge of anything, and where a body is made of both (`wall` and `plate` unioned into `part`) the refusal names them through it (`part.wall.far`, `part.plate.near`), the edge the author meant; through 0.222 they were taken to meet, and the round read one solid's faces by the other's numbers (#961). A face a round of the solid made that the faces it reads do not have is taken to meet. **[0.229]** A body that builds nothing where the drawing is seeded (a short side between two corner rounds seeded with their ends past each other) has no faces that meet there: `meets` is decided for it where the drawing solves, and where the body is not built there either, the statement is said not built, built on that body; a body a sweep cuts, whose boundary is its field's, still has every two faces taken to meet. A name that is no face is **E103**. It is what lets a word over a body's faces in pairs and threes — `std`'s `round` and `chamfer` (§6.9) — make copies only for faces that touch: a body lists every face of every operand, eaten or not, and its threes are as many as the cube of them.

**[0.204] A face along a direction.** `a parallel l` holds where `a` names a face of a solid (a face repeat's binder, §12.8) whose surface has `l`'s direction in its tangent plane at every point of the face — a plane holding the direction, a cylinder about a line along it, a side swept along it — and `a perpendicular l` where the face lies in a plane square to it: what the relation words say of a plane and an axis (§6.7), asked of a face rather than stated. `l` names a direction drawn: an axis (`std.z`, which in a body standing in a frame is the frame's own, §6.7), a line, from its first point to its second, or a frame's axis. A face in pieces holds where every piece does, and a face a Boolean ate holds nowhere. The surface is read by its kind and exactly — a cone, a sphere or a torus holds `parallel` of no direction, and anything but a plane holds `perpendicular` of none — and a face whose kind does not say (a fitted surface, a blend, a face family's wall), or one a round of the solid made that the faces it reads do not have, is **E103** naming it, as is a name that is no face or no direction drawn. Like `meets` it is decided first **where the drawing is seeded**, and, where a block it decides comes out the other way with its faces and its direction read as the drawing solves, decided again **where the drawing solves** (**[0.202]**'s pose, with `meets`'s), so a line held along an axis but seeded leaning, or a part turned into place by a mate, picks its edges as it would seeded where it stands. A block that still comes out the other way where the drawing then solves made a copy that should not have been made, or left out one that should, and is **E080** at the document's statement that made the block, naming each face read the other way; a face that turns without changing what its block decides is said nothing of. It is how the edges a round takes are picked by their direction, in Solvent, from a body's faces: two faces both `parallel` to `l` meet in lines along it, so a part drawn in plan has its edges in plan picked by `parallel std.z`, and the edges round a post rising from a face by `perpendicular std.z` on that face.

**[0.291] A point on a face.** `p in a` holds where `p` names a drawn point and `a` a face of a solid (a face repeat's binder, §12.8), and the point is on the face, its edges among its points; `p not in a` where it is not. It is the notation's own `in` (§6.21), asked rather than stated. Like `a parallel l` it is decided where the drawing stands and again **where the drawing solves**, the point and the face both read there, and is **E080** where it still comes out the other way. It is how a face that has no name to write is chosen — one of a body a file gives (§14.4), which a document knows by where it is and how it lies, and never by the number or the place the file gave it, so a file written again with its faces in another order makes the same drawing. A point on an edge is on both faces it bounds. Where a statement's blocks ask a point of a solid's faces and it is on none of them, nothing is chosen, and it is **W122** at the statement, with how far the nearest face is. A name on the left that is neither a face nor a point drawn is **E103**, and so, on either side of any `in`, is a path that runs on past a face (`p in a.side`, `c in block.near.side`): it names no face.

**[0.318] What a face measures.** In a set of faces' condition `radius(a)` is the radius of the cylinder or the sphere the face `a` lies on and `area(a)` its area, `integral(1 over p in a)`, numbers compared as any two are, with the document's arithmetic and with another face's: `radius(a) == 3mm`, `area(a) > 2 * area(b)`. A face in pieces has a radius where every piece has that one, and the area of them together. Every other face — a plane, a cone, a torus, a fitted surface — has no one radius, and **a comparison that reads the radius of a face with none does not hold, whichever comparison it is**: `radius(a) != 3mm` leaves the planes out as `radius(a) == 3mm` does, and `not (radius(a) == 3mm)`, the condition denied, holds of them. So with either measure of a face a Boolean ate, of which there is nothing. The face is the solid's as made by the terms that do not read its faces, as for `meets`, and is read where the drawing solves, two numbers within the solve's tolerance of each other being one, and is **E080** where it still comes out the other way. What is measured is one face: a solid, or a set of several, is **E103**, as is a number of another dimension, and any other measurement of the drawing, or of what is no face, is **E107**. Anywhere else `radius` measures a circle or an arc (§6.14) and `area` is no measurement.

**[0.319] Of every face of a set.** In a set of faces' condition `every b in X.faces: CONDITION` holds where the condition does with `b` naming each face of `X` in turn: `{ a | a in flats.faces; every b in flats.faces: area(b) <= area(a) }`, the largest of the flats. `X` is what it is in the set's first statement (§6.21), a solid, a path naming faces of one or a set of faces, and `.faces` MUST be written: `X` alone is points (**E103**, saying `X.faces`). `b` is a name of the condition's own, which MUST NOT be the set's bound name, another `every`'s it stands in or a number's (**E103**). `b` runs over the face asked of too, where it is one of them: `b == a or …` leaves it out. It runs over the faces the body has: one a Boolean ate, which `part.faces` still lists, is passed over. Of no face at all it holds. The condition is any a set asks, and reads on to the `;`, the line's end or the `)` it stands in, so one joined to another is written in parentheses. It is decided at once over all of them, and again where the drawing solves (**E080**, naming a face `b` that turned it); a set left empty by it is said with the face that broke it (**W116**).

**A `when` repeats nothing, so it has no index and no copy.** What its body declares is named as if written beside the block — `p_in`, and in a component `t.tip` — never with a copy's index, and is reached from outside by that name; where the condition does not hold, nothing of the body is made, and a name only it declares is undefined (**E101**). The numbers a body defines are its own. A statement inside it is one statement as any is (§12.7), reached once or not at all, so a solve writes its seeds back as at the top level (§4.3). An index binder (`as i`) and a body ending mid-joint (§6.6), which threads onto a next copy there is none of, are syntax errors.

A condition that reads a name nothing in scope gives a number is **E101**; one that reads an unknown of the drawing — an input with no value, a formal no call binds, a value over either — is **E040**: the block is made before there is a solve to give it a number. **[0.290]** A condition over numbers MAY measure the drawing (§6.14), `when length(wall) > 96in { ... }`: it is decided where the drawing solves without the block, as a measured count is read (§12), two numbers within the solve's tolerance of each other being one, and it MUST be decided so where the drawing solves with the block as made (**E107**). A condition of a set of faces MUST NOT measure anything but a face (**E107**).

```
when design.tip_relief > 0mm {
  n := views.FoldedView(p, trace.normal)
  pinion_inner := Topping(tooth.inner, cutter.ax, n.view, …)
  pinion_outer := Topping(tooth.outer, cutter.ax, n.view, …)
  pinion_top := std.sets.HalfSpace(cutter.ax.p1, cutter.ax, d: -design.addendum * normal_module / 2)
  pinion_topping := crown.tooth.Tooth(pinion_inner.cone, pinion_outer.cone, cutter.tooth_base,
    pinion_top, grow: 0mm, …)
}
pinion_relief := Generated(pinion.body, …, reference.pinion_topping.crown, …)   // in a `when` too
```

**[0.75]** A `when` is what ends a recursion (§8): its condition reads the numbers the call gave, and a level where it does not hold makes no further call.

*Non-normative:* a switch used to be written as a `repeat` over a computed 0 or 1 — `repeat min(ceil(relief / 1mm), 1) { … }` — which depended on the unit it divided by, said nothing of its intent, and named what it made as a copy (`tooth_relief[0]`).

### 12.10 Repetition over a list **[0.193]**

```
holes := [(-13.97mm, 0mm), (-12.7mm, top_y), (38.1mm, 5.08mm), (38.1mm, 33.02mm)]
repeat h in holes as i { ... }
cycle h in holes as i { ... }
repeat d in [2mm, 3mm, 5mm] { ... }
repeat e in [box.near, box.far] { ... }
```

A **list** is values in order, in brackets: each item a number, a vector (§6.4) or a group in braces (§8.1). It is a group whose members are its items by place — `holes.0`, `holes.1`, …, labels no source can write — so it is defined, named again, made a member of a group (`board := {holes: [...]}`), read from a module (`use board (holes)`), read by a definition's body among its file's constants and handed to a `group` formal as any group of numbers is (§8.1 [0.184]). Its items are worked out where it is defined, over the numbers in scope there, and read nothing of the drawing's unknowns.

`repeat h in L`, where `L` names a list or is one written in place, makes one copy per item, in order, with `h` that copy's item: a number, read as `h`, or a group of numbers, read by member (`h.x`, `h.y`, `h.d`) and handed on whole (`Hole(h)`). The count is the list's: one with no items, `[]`, makes no copies **[0.399]**. `as i` is optional, as before; `cycle h in L` closes, `next` and `prev` in scope. The copies are §12.1's (or §12.2's) in every other respect, §12.7 holds, and a copy is reached from outside by index (`hole[2]`). What a list says is the places a pattern is at: four mounting holes that stand on no grid are four items, never an index's arithmetic (`j * (b - a)`) that hides what the four are.

An item of a list of values that is not a value is **E103** at the item, and so is a list named past what the name's members are (`repeat h in dims`, a group of labelled members, is iteration over what is not a chain, a face, a solid or a list, §12.8). A labelled item and a `hint` are syntax errors. A body declaration named as the item is **E001**, and an item's name already in scope is **E002**, as an index's is. A `ring` is counted and turned (§12.3), and runs over no list. *Through 0.192 `[` began nothing a value could be, and a pattern off a grid was written as copies of its statements or as a count's arithmetic.*

**[0.211]** A list may instead **name what is drawn** — faces, edges, points, whatever its names stand for: `repeat e in [box.near, box.far] { … }`, or the list defined (`ends := [box.near, box.far]`, a group member as any list is) and walked by its name, makes a copy per name, in order, with `e` that copy's name for it, as a walk over a solid's faces or a chain's edges names its own (§12.8). So the four rounds of a plate's ends to two of its sides are `repeat e in [box.near, box.far] { repeat f in [box.bc, box.da] { e round(r: 2mm) f } }`, not every face walked and kept by a `when`. A list's items are all values or all names: an item that is not the first's kind is **E103** at the item, saying so, and a name that names nothing is **E101** at the item. A defined list's member naming nothing is **E103** as a group member's is (§8.1); a `cycle` over a list of names closes as over any list. *Through 0.210 each name written in place was read as a number, and was E103 as one no number in scope gives; a list of names defined was walked as nothing a block runs over.*

**[0.238]** A vector is held by its name as it is written out: `fix(q) p`, `q` an item of a list or any vector named, is `fix((q.x, q.y)) p`, and `p := fix(q) point` declares the point and holds it (§13). So a row of points is `repeat q in [(0mm, 0mm), (4mm, 1mm), …] { p := fix(q) point }`, and `spline(p)` or `face(p, -> close)` beside it runs over the row (§6.8).

---

## 13. Gauge fixing

Well-posed models are typically invariant under rigid motion; the Jacobian is rank-deficient by design. The language names this freedom rather than letting the solver pick:

```
fix((0, 0)) center            // holds a point: removes 2 DOF
fix(x == 0) p                         // holds one coordinate: removes 1 DOF
fix(r == 25) c                        // holds one of an entity's own numbers: removes 1 DOF
```

**[0.34]** A `fix` names an entity and states each number of its own it holds, pinned with `==`
under the field it is (`x`, `y` of a point, **[0.42]** and `z` of one standing in space; `r` of a
circle or arc; **[0.42]** `x`, `y`, `z` of a plane's
place and of an axis's direction, **[0.43]** and `px`, `py`, `pz` of an axis's place). **[0.403]** A
direction or a place held in a definition's body — an axis's `dir` and `origin`, a plane's `origin`
and its own `P.u` and `P.v` — is held in the frame the axis or the plane was declared in, the one its
instance stands in, as `fix((x, y, z)) p` and the body's `std` are; at the root, and in an instance
that stands in no frame, it is the world's. An axis's place so held, alone or in part, is its point
nearest that frame's origin. *Through 0.402 they were the world's wherever the instance stood.* The values are expressions over the parameters in scope, with units, and MAY
NOT read geometry. A `fix` is a gauge: it takes the numbers out of the solve at the values stated
and adds no equation, so it never takes part in a conflict set. **[0.52]** Two holds of one number
are one gauge where they state one value; where they differ, each statement is **E031** and the
number is not held — no order of statements may decide which wins (P2). Two orientations of one
triangle (§9.6) choosing opposite roots are **E031** alike. It is applied before the seeds
that read geometry (§6.4), which read a held number where it is held and never move one; a seed
for a held number is never read. A `fix` that states no number, writes one as a selector
(`fix(x: 0) p`) or unnamed (`fix(5) c`), or names a field the entity does not have is **E040** /
**E105** at what was written; so is one stating a number twice (`fix((3, 4), (1, 1)) p`,
`fix((3, 4), x == 1) p`), as any relation giving one slot twice is **E040** at the second. Implementations MUST report residual gauge freedom (rank deficiency
whose null space is spanned by rigid motions) with the suggestion to add a `fix` (**W103**), and
MUST distinguish it from genuine under-constraint.

### 13.1 Document state travels on its statement **[0.2]**

A document generally carries more than the program: where an annotation was dragged to, which of several solutions the drawing is on, and whatever else a tool needs to reopen a drawing as its author left it.

> **Every such datum MUST be attached to the statement it qualifies, and MUST NOT be keyed by a statement's position in a body or by an entity's index.**

This is P2 applied to the document rather than to the program text, and it is stated separately because it is the half implementations get wrong. Reordering a body is required to preserve meaning (P2); a body can be reordered by an editor, by a code formatter, or by an implementation's own printer. Two keys make that reordering destructive:

- **position in a list.** An annotation stored as "the 7th constraint's placement" follows the 7th position when the 7th statement moves, so it silently reappears on some other statement's annotation.
- **an entity's index.** A recorded solution branch stored as a triple of point indices goes *inert* when the points are renumbered: the document still carries it, a reader still loads it, and fewer of them apply. Nothing reports anything.

Both failures are silent, and both are invisible to any test that checks only the solution set — which is why 0.1 could assert P2 in the parser and lose it in the file format. Where a datum has no statement to ride on, it MUST name what it qualifies (an entity by name, a solution branch by the names of the points that orient it) rather than by index.

**[0.17] A recorded solution branch is one record of one triangle.** Three points can be named six ways, and a chirality named in two of those orders is the same fact with the sign turned. An implementation MUST therefore record a branch **canonically** — one order of the three points, with the sign read against that order — and MUST normalise a record it reads into that form. Keyed by whichever order each writer happened to use, a document's stated orientation and the same choice as the implementation constructs it are two records that never meet: the stated one matches nothing and decides nothing, and the constructed one, written back out as a statement, names a different triple. Both are silent, which is this section's subject.

**[0.20] Annotation placement is drawing state.** A `.svd` drawing identifies a named
model dimension or measures named geometry. Model source MUST NOT serialize a callout's
placement, and a drawing reference MUST NOT use a statement's position or an entity's internal
index. Missing references MUST be diagnosed. Solver hints and recorded solution branches
remain model state.

**[0.146] The instant shown is drawing state.** A drawing of a model that declares a parameter
(`param t: Angle over (0deg, 360deg)`, §6.5) MAY show it at an instant of its march, on the import:
`model m from "four_bar.sv" at t = 90deg`. The value is read in the model's units and MUST be of
the parameter's dimension and within what the march reached; otherwise the drawing is refused,
saying why. The model is solved where it is drawn and stood at the instant on the branch its march
carries; the same file imported at two instants is two snapshots. An editor's timeline is the
same presentation: model source MUST NOT record an instant, and a seed MUST NOT be written back
from a model shown at one — the seeds say where the drawing starts.

### 13.2 Presentation **[0.20]**

Styles and presentation classes are defined in [Solvent Drawing](docs/solvent-drawing.md).
**[0.196]** A drawing's `fill` names a part's colour: a rule outside every sheet on a model path
colours every object it names, holds or is made from, and every other placement of the same
part (one binding). A viewer of the model and an assembly export MUST show the part in that
colour, and a part no rule colours in a colour chosen from what the part is and not from its
numbers. A model MUST NOT state a colour.
**[0.147]** A drawing's sketch of a plane MUST also show what is drawn in another plane lying in
it and facing the same way, where it stands: a part drawn in a frame of its own is drawn where
the frame puts it. Model source MUST reject presentation statements and clauses. A renderer may assign implicit
roles such as hidden edges or closure lines without adding source-level classes to geometry.
Model serialization and editor reconciliation MUST omit presentation state. An editor MAY
provide an automatic preview for a model without a drawing file.

---

### 13.3 Geometry roles

`construction` is an optional prefix on geometry declarations, named chains, and component
instances:

```solvent
construction layout := Polygon(center, ref, n: n, r: pitch_r, phase: phase)
construction ax := line(a, b)
```

**[0.417]** It says what the geometry is for and nothing of who may read it: a name is read from
outside a component where the component gives it (§8.3). The second prefix, `private`, is retired:
written before a declaration or past its name it is **E001**, naming what says it now, and the word is a
name like any other. A name at a document's root is any reader's, a drawing's among them.

`construction` designates supporting geometry, an axis or a center path among it. It is a role, not
an arbitrary presentation class. Such geometry remains ordinary geometry for constraints and
explicit face/solid construction: the role adds no parameters, residuals, or geometric
relationships. **[0.354]** The second role, `centerline`, is retired: written before a declaration
it is refused with what to write instead, and the word is a name like any other. A role on an
instance applies to geometry created inside its expansion, including unnamed children, but never to
borrowed arguments. Referencing a construction point as a hole's center does not make the hole
construction geometry. A modifier on a chain applies to its named traversal and declared links, not
to links borrowed by reference.

The editor displays supporting geometry. Authored sheets hide construction geometry by default
and expose the `.construction` selector for drawing styles; a centerline's dashes are a rule over
the line by name. A drawing names everything a component makes, given or not (§8.3).
Model source edits preserve these semantic annotations; flat geometry export preserves the role.

## 14. Elaboration semantics

Elaboration lowers a program to the **kernel form** consumed by solvers. The pipeline is normative in effect, not in mechanism.

### 14.1 Phases

1. **Instance expansion.** Recursively inline component bodies for the root's instance tree, freshening names by instance path. `repeat`/`cycle` unroll; **[0.72]** a `when` is decided and its body inlined once or dropped. `ring` either unrolls to `cycle` + symmetry constraints (§12.3) or lowers to quotient form (§12.4); the two MUST be solution-equivalent.
2. **Alias resolution.** Union-find over all names, merging classes for: entity-typed arguments and constructor entity-arguments. Each class gets one representative entity. Type mismatch within a class is an error (**E040**).
3. **Definitional substitution.** Definitional equalities (constructor value-arguments, and values and inputs with a value — `NAME := EXPR`, `param NAME := EXPR`, §6.3) are substituted, METAFONT-style: they are not residuals and consume no solver iterations. A cyclic definitional dependency is an error (**E041**).
4. **Constraint collection.** Predicate statements, `==` equations, symmetry constraints, and gauges are collected into the constraint store.

### 14.2 Kernel form

The kernel is a **bipartite entity/constraint graph, quotiented by group actions**:

```
Kernel := {
  groups:      [ { id, order N, ax: EntityRef } ],
  entities:    [ { id, type, dof, orbit: Fixed | Orbit(group, size N), seed? } ],
  constraints: [ { pred, args: [ (entity, power) ], params, class: Eq|Ineq, span } ],
  gauges:      [ ... ],
}
```

- `orbit: Fixed` marks entities invariant under the relevant group (axis, on-axis circles, scalars).
- Constraint arguments carry a **group power**: `(e, +1)` means "the image of e under the generator" — this is how `t.trail ~root~ next.t.lead` appears with one Tooth's worth of variables.
- `span` is a source location; every kernel object MUST be traceable to source for diagnostics.

*Non-normative:* with all groups trivial this degrades to exactly a SketchGraphs-style bipartite graph, which is the intended interchange representation for external tooling.

### 14.3 Deduplication

The constraint store is a **set**: two constraints identical after alias resolution and definitional substitution (same predicate, same argument classes and powers, same parameters) are one constraint. This makes derived path incidences free when also stated explicitly, and it is the reason redundancy diagnostics (§16) report *semantic* redundancy rather than syntactic repetition.

### 14.4 Modules **[0.12]**

```
use engine.dims
use engine.parts
use std
use std.place (horizontal, vertical)
```

A **module** is a Solvent document read for its components and relation words, or **[0.230]** an exchange file read for the one body it gives (a *given module*, below). `use NAME` at the top level of a document — never inside a body — asks for one; `NAME` is a dotted path, and **what it resolves to is the host's question**: an implementation with a working directory resolves `engine.parts` to `engine/parts.sv` beside the document, one without a filesystem resolves it against whatever library it carries, and both fall through to the other in that order. The core takes text and never opens a file. A module contributes exactly its **component definitions**, its **relation words** (§9.9) and its top-level **values, inputs and groups** (§6.3, §8.1), available at the importing root; its own loose statements — its drawing — are not drawn, so a document that is also a library (`gear.sv`) is a module as it stands. **[0.181]** Its **parameters** (`param spin: Angle over (A, B)`, §6.3) are its drawing's and are not contributed: nothing names `part.spin` from outside, and a `use` listing one is **E101**. A module's own `use`s are followed the same way, each module linked once however many times it is asked for, so a diamond is one copy and a cycle terminates. A module a host cannot resolve is **E070**, at the `use`.

**[0.230] A given module.** A text a `use` resolves to whose first token, after an optional
byte-order mark and white space, is `ISO-10303-21;` is an exchange file (ISO 10303-21, STEP), and
its module is a **given module**, never parsed as Solvent: told by its content, whatever the file is
called — and a text a host found as `NAME.step` or `NAME.stp` is one whatever it holds, so a file
found so that is empty or holds other text is **E072**, never a Solvent module. It contributes
exactly one name, its **given body** — the solid the file gives, named by the module's whole path:
`use bracket` names `bracket`, `use vendor.bracket` names `vendor.bracket` — **[0.368]** and, of a file
of several solids, a name within it for each. It defines nothing else:
a `use` listing a name of it is **E101**, and a file whose own top-level definition is named as the
path's first segment is **E071** at the `use`.

```
unit mm
use bracket                 // bracket.step beside the document, or an ancestor
part := solid(bracket)      // the points of the body the file gives
```

- **A file of several solids gives each by name** **[0.368]**. Where the file holds an assembly, or
  loose solids it relates by none, the module's path names the **set of all of them**, each where the
  file stands it, and each part is a name within it: `gearbox.housing`, and through an assembly within
  the assembly `gearbox.input.gear`, `gearbox.input` being the set of the parts in that one. Parts of
  one name in one assembly are indexed in the file's order, `gearbox.bolt[0]` on, and `gearbox.bolt` is
  the set of them; so are the solids of a product that has more than one, and loose solids no name
  tells apart, `gearbox[0]` on. A name is the file's, each character no name holds written `_`, `_`
  before it where it would open with a digit and `_` after it where it is a word of the language's or a
  solid's member (`side_`); names that so come out alike are of one name; and one that is a path as this
  language writes it, `bolt[0]` or `row[0].pin`, is that path. A path the file has no part by is
  **E101**. Every rule here of a given body is each name's: what is not read is not there, a set is one
  body as `solid({ p | p in a or p in b })` is, and one whose parts make no one body is **E072** where
  it is read, the others read all the same. A file of one solid and no assembly is its one body, as
  before. *From 0.230 through 0.367 a file of several solids, or of an assembly, was E072.*

```
use gearbox                          // gearbox.step: a housing, bolts, and an input shaft
all   := solid(gearbox)              // every part, as one body
gear  := solid(gearbox.input.gear)   // one, where the file stands it
first := solid(gearbox.bolt[0])
```

- **It is a solid and a set.** The name is read anywhere in a file that `use`s the module,
  wherever a solid's name is read: `solid(bracket)` (§6.9), `p in bracket` in a set's body
  (§6.21), the tool of a body word (`bracket cut pin`), a claim (`every q in part: q in bracket`,
  §9.8). Its faces are the file's, each on its own surface; no name a document can write reaches
  one.
- **What is not read is not there, and it is never an object.** A given body nothing reads makes
  nothing: `use bracket` alone has no solid, and `part := solid(bracket)` has one object, `part`,
  its stock the given body. However it is read — a body's stock, a set's membership, a claim, a
  tool — the objects are what the document makes of it, never the given body beside them. A
  module gives one body however many files `use` it.
- **It is never extended.** It is the file's, and stays nameable as given: a body word whose body
  is the given body (`drill cut bracket`, `boss union bracket`, `x common bracket`), or the
  primitive those words are written in said of it (`bracket and { p | p not in drill }`), is
  **E080** at that statement, once, naming the body to make and the author's own statement over it
  (`part := solid(bracket)`, then `drill cut part`; through a definition's formal, `…, and give
  `part` where it is given`).
- **It stands where it is read** **[0.339]**, as a point's coordinates do. The file's origin and axes
  are those of the innermost frame around the read: the frame of an `in f { … }` (or of a datum of
  `f`'s, `in f.top`), else the one the enclosing instance stands in, whose `std.origin`, `std.x`,
  `std.y`, `std.z` they are there, else the world's. A plane of `std`'s (`in std.top { … }`) moves
  nothing. In a `ring` each copy's is the representative's, turned as the copy is; a mirrored
  instance's is reflected with it; and it moves with its frame. Its lengths are read in the file's own
  units and carried to the document's `unit`. Only its own name is so placed: a formal given it reads
  the one the call names, and a set or a body made of it stands where it was made, as every solid
  does. A read under `in` of a drawn plane, which has no origin and axes to stand it by, is **E106** at
  the read. *From 0.230 through 0.338 any read but one at the world was E106.*
- **A file that gives no solid** — one the implementation cannot read, or one holding none — is
  **E072** at the `use`, once: the reader's reason with the module's name in front. Nothing is said of what is made of it — a statement whose
  references resolve to the given body, or to what is made of it — while a statement's own faults
  are said as with a readable file.

*Non-normative:* the reference implementation reads a manifold solid of AP203, AP214 or AP242
advanced B-rep through its kernel's reader and hands the B-rep through untouched, so a document that
only names a file exports the same solid; a shell-based surface model, an assembly that does not say
where each of its parts stands, and a face whose loops turn against its sense are refused. Its report
lists a file's parts, each with the file's own name for it, its volume and the centre of that, by which
one of several alike is told from the next: the order they are indexed in is the file's, which another
program may write otherwise. A part's own axes, as a frame to place by, are not specified in this draft. Every STEP file it writes
is read back by the same reader, and one the reader refuses is not written. Deleting or moving a
given body's faces, and placing it (or part of it) in a frame, are not specified in this draft.

**[0.30] [0.48] Nothing is imported bare unless the `use` names it.** A file reaches a module's component, relation word, param or group by the module's **full path**, as its `use` spells it: `engine.parts.Crank(…)`, `engine.dims.bore`, `components.dims.fwA` — or bare, where its `use` lists the name in brackets:

```
use std
use std.place (horizontal, vertical)
use engine.parts (Crank)
```

A value or group so named is read in the file's root body (components are closed, §5); a component may be called from anywhere in the file, and a relation word written anywhere in it. A module names its *own* definitions bare. Only a module the file itself `use`s may be named — one reached through another module's `use` is that module's business, and naming it is an error that says which `use` to write. So two modules may define one name, and only two definitions in one file are **E071**. A relation word is reached only bare: there is no `a std.place.horizontal b`, so a file writing one imports it.

**[0.403]** What a module's top level names is found in the module: its own names, those its `use`s list, and the paths of the modules it `use`s. A module MAY give an imported group or list a name of its own (`use big (seal)`, `mine := seal`), and a file reads `mine` from it as any group of the module's. A name the module lacks is refused there, whatever the file using it calls its own.

**[0.48] Imports.** Any name a module defines may be listed — a relation word (both fixities of its spelling), a component, a value or input, a group. The full path still works beside the bare name. Imports are **per file and not transitive**, as `use` is: a module's imports are its own, and a file importing from a module that imported a name has not imported it. There is **no prelude**: `use std` alone imports nothing bare, and a file writing `a horizontal b` says `use std.place (horizontal)`. A listed name the module does not define is **E101**, at the name; the same name imported twice, or from two modules, is **E071**; an import of a name the file defines itself at its top level — a component, a word, a value, a group, an instance or a declaration — is **E071**; and an import of a name that is a word of the language's own (a keyword, a constraint word, a built-in function or constant) that is not a relation word of the module's is **E071**, read by its path instead.

The standard datums follow the rule: `std.front` needs the file's own `use std` (with or without names) — **[0.167]** in a definition's body too, where the file is the one the definition is written in, so a module's definitions read them by the module's `use std` and the document says none (**[0.169]** a frame's own as well). A drawn callout of a dimension written `engine.dims.D` shows `D`. A module's own errors — a parse error, a faulty `param`, a faulty relation word or import — are reported to a reader of the document *at the `use` that brought the module in*, with the module's name, line and column in front of the message, since that line is the one the document can edit.

**[0.21] Standard datums.** **[0.42]** `use std` makes the standard axes `std.x`, `std.y`,
`std.z` and `std.back`, the standard planes `std.front`, `std.top`, `std.side` and `std.up`, and
`std.origin` available (§6.7). Every one is held: the axes outright, the planes at the world
origin, and `std.origin` a point drawn in `std.front` at its `(0, 0)`. `std.front` is `u: x, v:
z`, the plane a 2D drawing is drawn in. They are one shared expansion of `std`'s ordinary
`StandardDatums` statements, present whenever the document says `use std`, named or not — **[0.167]** or any module it reads does — so a
workspace can offer the planes as places to draw; being held, they add no freedom. An explicit
root declaration or instance named `std` takes precedence over the standard binding. **[0.169]** A
frame's own datums (§8) are `std`'s ordinary `FrameDatums` statements over the frame, expanded once
a frame when a body standing in it first reads one, and named by no name a source can write: they
are read only as a body's `std`.

**[0.195] The standard library's modules.** `std` is the root of the standard library and holds
the datums above and `std.Turned`; the rest of it is in modules under it, each a module of its own
by its dotted path, asked for by its own `use` and named by that path (`use std.sets`,
`std.sets.Sphere(c, r: 12mm)`) or imported bare (`use std.rounds (round)`):

| module | what it holds |
|---|---|
| `std.place` | where points, lines and planes stand: `horizontal`, `vertical`, `offset`, `right_of`, `left_of`, `above`, `below`, `coords`, `on_u`, `on_v`, `skew`, `turned`, `square`, `aligned`, `leans`, `faces` **[0.238]**, `seats`, `stands` **[0.300]**, `raised` |
| `std.shapes` | figures drawn in a plane: `CenteredRectangle`, `Ellipse`, `Polygon`, `Hex`; and `hangs` |
| `std.sets` | surfaces as sets (§6.21): `Sphere`, `Cylinder`, `Cone`, `ConeThrough`, `HalfSpace`, `Offset`; and `on_sphere` |
| `std.rounds` | rounds and chamfers (§6.9): `round`, `chamfer`, `Run`, `Fill`, `Corner`, `CornerFill`, `Flat`, `FlatFill`, `Rounded`, `Chamfered`, `Grown`, `shell`, `sharp` |
| `std.panels` | developable panels: `Developable`, `Development` |
| `std.sheet` | **[0.357]** a part cut flat from sheet and bent along lines across its outline: `Stock`, `Bend`, `Flange`, `Carried`; **[0.389]** ribs pressed into it: `Bead`, `Gusset`, `Elbow` |
| `std.solids` | **[0.199]** the solids a drawing makes of its faces, each a set (§6.9): `Prism`, `Drafted`, `Revolution`, `Through`; **[0.201]** `Countersink`; **[0.246]** `Between`; **[0.263]** `Tube` |
| `std.stations` | stations of a face family and frames along a path: `On`, `OnArc`, `OnSpline`, `Helix`, `OnHelix`, `Minimal`, `Frenet`, `Along`, `AlongFrenet`, `Across`, `Ruled`, `Apex`, `Affine`, `Similar`, `Twisted` |
| `std.gears` | **[0.283]** the numbers gear work is written in, functions of numbers (§6.3): `inv(a)`, the involute function; `involute_angle(base, r)`; `transverse(phi, beta)` |
| `std.motion` | a frame's joint and its twist (§6.14): `turns`, `screws`, `spins`, `slides`, `rolls`, `reciprocal`, `Screw` |
| `std.ports` | **[0.217]** how parts are joined: the interfaces `Seat`, `Seated`, `Flat`, `RingSeat`, `Grooved`; the mates `seats_in`, `abuts`, `grooves`; `FrameOn`, `Station` |
| `std.bearings` | **[0.217]** deep-groove ball bearings (ISO 15) with their ports: `BearingSize`, the rows `b6901`, `b6903`, `b6804`, `b6805`, `Bearing`; a bearing held by a ring, `Held` |
| `std.retaining` | **[0.217]** retaining rings (DIN 471, 472) with their ports: `RingSize`, the rows `din471_17`, `din471_20`, `din471_25`, `din472_24`, `Ring` (a row's `band` signed: outward on a shaft, inward in a bore) |
| `std.keys` | **[0.293]** parallel keys (DIN 6885-1, high form A) with their ports: `KeySize`, the rows (past `key12x8` **[0.305]**) `key2x2`, `key3x3`, `key4x4`, `key5x5`, `key6x6`, `key8x7`, `key10x8`, `key12x8`, `key14x9`, `key16x10`, `key18x11`, `key20x12`, `key22x14`, `key25x14`, `key28x16`, `key32x18`, `key36x20`, `key40x22`, `key45x25`, `key50x28`, `key56x32`, `key63x32`, `key70x36`, `key80x40`, `key90x45`, `key100x50`, `Key` |
| `std.splines` | **[0.294]** involute splines (ISO 4156, side fit) with their ports: `Spline`, the 30° flat root; **[0.308]** `FormSpline`, of a form `SplineForm`: `flat30`, `fillet30`, `fillet37_5` or `fillet45`; and `Toothed` and `FormToothed`, a bar cut by the standard's basic rack |
| `std.threads` | **[0.295]** screw threads of ISO 68-1's basic profile, right- and left-handed, with their ports: `Thread`; `ThreadSize` and the sizes `m3` to `m64`, their fine pitches (`m10x1_25`) and the deviations `e`, `f` and `g` of each, for `Thread`'s `es` and `EI` **[0.307]**, `bsa`, `pedal`; and `Groove`, a trapezoid carried up a screw |
| `std.seals` | **[0.298]** rotary shaft lip seals (ISO 6194-1) with their port: `LipSeal`, its bore chamfered **[0.306]**; `SealSize` and the sizes for shafts up to 400 mm, `seal20x35x7` and the rest |

`use std.sets` is a `use` as any other: it brings in neither `std` nor its datums for the file to
name — a file naming `std.front` says `use std` as well — and `use std` brings in none of the
modules under it. A name written by its old path, `std.Sphere`, is refused saying where it is now
(`std.sets.Sphere`, under `use std.sets`), and a word nothing the file uses defines, where a module
under `std` does, says which `use` imports it. *Through 0.194 every one of these was `std`'s own,
one flat namespace: `std.Sphere`, `use std (horizontal, round)`.*

A plane argument does not assign membership. `Part(axes, …)` draws its geometry in space unless
something puts it in a plane; `Part(axes, …) in std.front` assigns membership explicitly, as does
calling it inside `in std.front { … }`. A part measured against a turned frame is handed one,
`axes := std.Turned(o, up) in std.front`, which carries its plane (`axes.axes`) and its axis line
(`axes.u`). With the dimension module used, the upright cylinder's preview is:

```solvent
preview {
  unit mm
  in std.front {
    up := point
    fix((0, 40)) up
    axes := std.Turned(std.origin, up)
    cyl := Cylinder(axes, fw: components.dims.fwA)
  }
}
```

The name `cyl` is retained because the part drawing references `cyl.body`; its bore follows the
frame's u axis.

**[0.21] A component file may provide its own preview.** At most one `preview { … }`
block may appear at file scope. Its body contains ordinary model statements, including units,
parameters, datums, instances and constraints:

```solvent
use std

component Part(f: plane, width: Length) {
  // the reusable design
}

preview {
  unit mm
  part := Part(std.front, width: 20mm) in std.front
}
```

When the file is opened as a model, including through a drawing's `model … from`, the preview's
statements join the file's ordinary root body and solve together. A preview adds no namespace,
implicit coordinate system, execution order, or separate solve. **[0.416]** It reads the components
the file defines whole, whatever they say they give (§8.3). When the file is imported with
`use`, the whole preview is omitted: its geometry, values, inputs and unit
statement are not exported. Component definitions and imports remain at file scope; a preview
cannot be nested. Presentation still belongs in `.svd` files. Source editing in a preview MUST
preserve the block and place newly drawn geometry inside it.

Hosts resolving files SHOULD try the model's directory and then its ancestor directories, nearest
first, before falling back to the shared library. Thus opening `components/cylinder.sv` directly
can resolve `use components.dims` from the same project as an assembly beside the `components`
directory. All transitive imports use the same root model. **[0.230]** In each directory hosts
SHOULD try `NAME.sv`, then `NAME.step`, then `NAME.stp` (`NAME` the path, its dots directories),
so a nearer file of either kind wins over a farther one and, in one directory, the Solvent
document wins. The document itself is never among them: `foo.sv` saying `use foo` reads
`foo.step` beside it. The first candidate that is a file is the module; one that is there and
does not read resolves nothing (**E070**, said with its path), never a farther file in its stead.

*Non-normative:* an implementation may parse a module with its spans offset past everything linked before it, so that every span in a linked program is one integer into one virtual text and no consumer learns a second coordinate; a splice on the document then walks the root body alone, which no module span is ever in.

---

## 15. Solver contract

The numerical method is unspecified. Whatever the method, a conforming solver:

- MUST treat alias classes as single variables (no residuals for binding — P1).
- MUST apply definitional substitutions before iteration (§14.1 phase 3).
- MUST use hints as initial values only (Invariant H).
- MUST verify all inequalities and declared path orientations on any reported solution.
- **[0.78]** SHOULD find a root where every bound holds from a start that says nothing (every point unseeded): a document whose words choose all its roots has one solution, wherever it begins.
- MUST NOT report a solution to a `ring` program that is not symmetric (§12.3).
- SHOULD decompose along component boundaries (P4) and solve `ring` in the quotient (§12.4).
- MUST report the diagnostics of §16 with source spans; "solver did not converge" without a structural diagnosis is a nonconforming failure mode when a structural diagnosis is computable (rank analysis at the seed or at the failure point).

---

## 16. Static and solve-time diagnostics

### 16.1 Errors

| Code | Condition |
|---|---|
| E001 | redeclaration within a body; **[0.199]** a label of `solid(…)`, or `sweep(…)`, each retired and refused naming its replacement (§6.9) |
| E002 | a block's index or edge binder over a name already in scope |
| E003 | a component instantiation nothing ends: reached again while it is being expanded, given the numbers it was given there, or nested past the implementation's depth (§8) **[0.75]**; an interface holding itself through its members (§8.1) **[0.84]**; sets of faces defined in terms of one another, or of the faces of a solid made with it (§6.21) **[0.316]** |
| E004 | a positional argument that binds a value parameter, or that follows a labelled one (§4.1) **[0.17]**; **[0.152]** a value given by position to a relation word of two or more parameters (§9.9) |
| E010 | withdrawn: an undecorated `tangent` between circles reads its branch off the seed (§9.5) |
| E011, E012, E013 | withdrawn **[0.302]** with paths (§10): a path's winding, its fragments' composition, and its closing |
| E014 | withdrawn: a hint expression reading an unseeded quantity reads its provisional seed (§6.4, §11) |
| E015 | a `ring`'s index read inside it (**[0.47]** any read, not only a hint) |
| E020 | `next`/`prev` where no `cycle` closes the copies: in a `repeat`, or in no block |
| E021 | external entity referenced in `ring` not provably invariant |
| E022 | nested `ring` (if unsupported) |
| E023 | **[0.47]** what a `ring` cannot turn: a centre neither a point nor an axis held in its direction, a plane, axis or motion declared in it, a point outside its centre's view (or not in space, about an axis), a hold on a turned copy, a relation reading a turned curve |
| E030 | retired **[0.34]**: a `fix` states its numbers (E040 where it does not) |
| E031 | two gauges that disagree: a number held at two values, or a triangle oriented both ways (§13) **[0.52]** |
| E040 | type mismatch within an alias class |
| E041 | cyclic definitional dependency (**[0.18]** a solid made of itself, §6.9; **[0.316]** a solid over faces it makes itself; a plane folded from itself until 0.42; **[0.278]** a scenario extending itself, §9.11; **[0.407]** a set of points defined in terms of itself, §6.21) |
| E050 | inconsistent system (no solution); report a minimal infeasible subset when computable |
| E060 | a point put on two different planes (§6.7) **[0.10]**; **[0.42]** a circle, an arc or a spline over a point standing in space (**[0.126]** a spline there is a curve in space, §6.4; **[0.127]** an arc there is drawn in the plane through its points, a circle in the one square to its `normal:`) |
| E061 | `project` refused: a point on no plane, both on one plane, or parallel planes (§6.7) **[0.10]**; a point drawn in a plane asked whether it is on it, or how far off it along its normal **[0.24]**; two points of one view, or a point with itself, measured where the row is identically nothing **[0.46]** |
| E062 | a word across planes, or over a point in space, with no meaning in space (`horizontal`, a run or rise, `tangent` between drawn figures, a curve's contacts) (§9.2) **[0.24]** **[0.42]** |
| E064 | withdrawn **[0.42]**: was a solved view the model cannot hold (`fold: along`, `through:`) **[0.23]** |
| E065 | a relation in space degenerate at the solve: views a `project` relates that came out parallel, lines whose skew distance is stated that came out parallel (§6.7) **[0.23]** |
| E066 | withdrawn **[0.42]**: was `against` between planes that turn apart **[0.23; narrowed 0.26]** |
| E067 | a plane that cannot stand on its held axes: two wholly held axes that do not meet or run alike, or a plane held where its held axes are not — a plane's axes pass through its origin (§6.7) **[0.43]** |
| E070 | a `use` nothing resolves (§14.4) **[0.12]** |
| E071 | a component or a relation word defined twice in one file (§14.4, §9.9) **[0.12]** **[0.30]**; **[0.48]** a relation word defined over a word of the language's own, and an import of a name twice, from two modules, over the file's own definition, or over a built-in word (§14.4); **[0.84]** an interface defined twice in one file, or over a component of the file (§8.1); **[0.230]** a `use` of a given module whose path's first segment the file defines at its top level (§14.4) |
| E072 | **[0.230]** a `use` of a given module whose file gives no solid: the reader's refusal (a file found as `NAME.step` that is empty or no exchange text, a face whose loops turn against its sense, among them); **[0.368]** a read of a set of a file's parts that make no one body (§14.4) |
| E080 | a face or a solid the model cannot build (§6.8, §6.9) **[0.18]**: a loop that does not close, an edge that is not a line, an arc, a circle or a point, a circle standing *in* a loop rather than being one, **[0.19]** an edge that meets neither neighbour and so is walked two ways, a straight loop with fewer than three corners, edges in two planes, a swept solid written over anything but one face, a body made of what is not a solid, a prism swept nowhere, a feature written into a solid that is a face swept rather than a body; **[0.42]** a face over a point standing in space, and a prism's side generating in a plane the solve places (§6.15.2) |
| E081 | invalid revolution axis (§6.9) **[0.18]** |
| E082 | a face of a body that the body no longer has (§6.9) **[0.18]** |
| E084 | withdrawn **[0.20]**: was a section whose cutting plane is not parallel to the view it is drawn in **[0.18]**, which the drawing refuses (§6.11) |
| E101 | a name nothing in scope declares, or a member a scope cannot reach (§3.3, §5, §13.3) **[0.41]**; **[0.84]** a member an interface does not declare, read through a formal it types, and a type naming no interface (§8.1); **[0.415]** a name of an instance its component does not give, a face by a path past a solid that was given, and a name given that the body does not define (§8.3); **[0.417]** any name of an instance whose component says nothing of what it gives |
| E102 | **[0.48]** a relation word nothing defines where it is written (§9.9), naming the import that would where a module defines it |
| E103 | a shape or a number the model cannot build: more children than the kind has slots (§6.1), an input whose value is not its type (§6.3), a seed reading a scalar that is not there (§6.4), a curve the model cannot trace (§6.5), an extent of the wrong dimension (§6.9), iteration over what is not a named chain (§12.8), **[0.84]** a group or an instance given where an interface asks for a member it lacks or holds of another type, and an interface's `Side` member (§8.1), **[0.415]** and a name a component gives that is of another type, or is made only under a `when`, in a block's copies or `private` (§8.3) |
| E105 | a `fix` of a number the entity does not have (§13) **[0.34]** |
| E106 | a construct the language has and elaboration does not yet: a driving row in a second load scenario (§9.11) **[0.164]**; **[0.339]** a given body read under `in` of a drawn plane, which is no frame (§14.4) |
| E107 | a measurement of the solved drawing where a number is needed before the solve (§6.14) **[0.27]** |
| E108 | a part whose rows leave one of its own unknowns free, so that a parent would have to place it from outside (§8.2) **[0.162]** |
| E109 | a part stating a fact about what it is given rather than about what it makes: a row of none of its own unknowns, or past what they take (§8.2) **[0.162]** |
| E111 | an instance's datums read from outside (`b.std.z`, §8) where its definition's body, and those of the definitions it calls, read no standard datum: it is placed by its arguments, so a relation on its frame would place nothing **[0.171]** |
| E112 | a mirrored instance (`mirrored(front)`, §8.2) the reflection cannot be made of: one that is not closed — given an entity, a group carrying one or an unknown, which reflected would no longer touch its body — and, in this draft, one in a `ring` or in another mirrored body, or one whose body declares a frame, a curve or a motion, or a plane or an axis where it stands in a frame of its own **[0.178]**, **[0.238]**; or a named thing (`a mirrored(front)`) that has no image by name, or is mirrored where the datums are not the world's **[0.238]**, **[0.310]** |

**[0.18]** The reference implementation raises all four (**[0.42]** E083 is gone, with `against`). A negative sweep and a picture asked of the wrong kind are **E040** by the rules those codes already state (a magnitude written with a sign, §9.2 **[0.17]**; a kind mismatch, §14.1), and an unresolved name in any of these statements is **E101**, so no new code is spent on either.

### 16.2 Warnings and lints

| Code | Condition |
|---|---|
| W100 | `coincident(p, q)` where making `p`,`q` one entity would suffice — "consider binding instead of constraining" |
| W101 | withdrawn: frames fully welded by constraints — `Frame` was folded into `Plane` in 0.15, and there is no `weld` |
| W102 | `abs(angle(...))` without a disambiguating orientation predicate |
| W103 | rank deficiency spanned by rigid motions — "add a fix" |
| W104 | under-constrained: report the number of residual DOF and, when computable, a basis of unconstrained motions attributed to source entities |
| W105 | consistent redundancy: constraints dependent on others; report the dependent set with spans |
| W110 | an expression that cannot be computed: the last number stands |
| W112 | a `param`, formal or block binder declared over a built-in name (§3.3, §5) — the built-in is what an expression reads **[0.17]** |
| W113 | two planes lying on one another, with a relation reading points drawn in each: one plane in space, read twice (§6.7) **[0.42]** |
| W114 | a free curve whose length nothing holds and none was found that its energy is stationary in (§9.10) **[0.57]** |
| W116 | a face path a block over a solid's faces runs over (a round's, a chamfer's, §12.8) that names no face of the solid: the block makes nothing **[0.203]**; or a set of faces no face is in (§6.21) **[0.316]**; or such a path read by a condition of faces or a set of points **[0.320]** |
| W117 | a solid a claim over a frame's roll names (§9.8) placed at an instant of another frame's motion: the sweep turns only what is placed under the frame it names, so the solid stands still **[0.214]** |
| W120 | a round or a chamfer (§12.8) whose faces are the solid's but meet in no edge of it where the drawing is solved — nowhere, at a corner alone, along tangent seams alone, all taken in by the body's other terms, or one face alone: it makes nothing **[0.223]**; said of each statement by itself, naming the instances it is dead in **[0.403]** |
| W121 | a trace whose body is had nowhere at its anchor where the drawing is solved (§6.5): no place of its points was found that meets its relations, or only one turned against an orientation it states **[0.259]** |
| W122 | a drawn point a set of faces' `p in a` asks a solid's faces of (§12.9) that is on none of them where the drawing is solved: no face is chosen by it **[0.291]** |
| W123 | an arc run on into from one line and out of to another by more than half a turn, the two lines crossing (§6.6): the outline loops there, a side being shorter than the rounds at its ends **[0.273]** |
| W124 | a union that reads its own body's faces, so is joined after the body's cuts (§6.9), and shares material with one of them whose faces it does not read: it fills what the cut took **[0.345]** |
| W125 | `least L` where nothing moves `L`: the rest of the drawing settles it, and the statement takes nothing (§9.13) **[0.370]** |
| W126 | parts placed only by mates to one another, round a ring, with none of them held and nothing saying which of them stands (§6.7): said once a ring, naming the parts **[0.407]**; a part that two turns as near would put where it stands, with nothing stated that tells them apart (§6.7) **[0.414]** |

### 16.3 DOF ledger

Implementations SHOULD emit, on request, a degrees-of-freedom ledger: per alias class, its free DOF after definitional substitution; per constraint, its equation count; totals per component and for the model; gauge accounting. (§18.3 shows the gear's ledger.)

**[0.17]** They SHOULD also emit, on request, **where each name landed**: the value of every scalar of every entity the source names, keyed by that name and the field (`hinge.x`, `base.r`, **[0.42]** `side.z`, `t.x`). A report that says how many freedoms a drawing has and which statements disagree, and never where anything *is*, leaves its reader to recover coordinates by stating a `claim` and reading whether it is refuted. The names and the numbers are both already in hand; this is a serialisation and imposes no analysis.

---

## 17. Deferred and open issues (non-normative)

1. **3D lift.** **[0.10]** Multiview drawing is settled *without* one — §6.7: a `plane` is a frame with a constant attitude, a point is `in` a view, and `project` is the one equation two images of a point share; nothing three-dimensional is solved for, no true length is measured, and a view's attitude is never an unknown. (**[0.23]**–**[0.42]** revised this: a relation across planes is read in space, and planes, axes and points in space are unknowns of the solve, §6.7, §9.2. The stratification below holds: nothing past the sketch is an unknown.)

   **[0.18] The object is settled too, and on the same terms.** A face is a region of a plane (§6.8), a solid is a face swept or a term over other solids (§6.9), a plane may be stood off another (§6.10), and a view or a section of a solid is a picture the sheet asks for (§6.11) — so a part is written once and every drawing of it is a question, with no depth kept in step by hand. The stratification is what makes it affordable and is the thing to preserve: **nothing three-dimensional is an unknown**, every extent is an expression, and a solid owns no parameter, so the solver contract of §15 and the ledger of §16.3 are untouched.

   What remains open is the lift itself, and it is now a shorter list (**[0.28]** lofts are §6.9's). **Fillets and chamfers**, which need a name for an *edge* rather than for a face: the spelling is reserved, `body.block.side_l.near` — the edge where two named faces of one solid meet, in the path vocabulary §6.9 already uses, so that a boolean cannot renumber one. A **rigid-body mate solver**: joints between two solids in space, at which point something three-dimensional does become an unknown and P4's decomposition question is asked again one stratum out. Still open from before: the arc-branch rule needs a replacement (no global winding in 3D); and from §6.7, a solved-for fold (`fold: along l`) — **[0.23]** answered by `fold:`, and **[0.42]** by planes over axes.

   **[0.18]** One item of the old list is answered by §6.9 rather than deferred: "`ring` generalizes to rotation about a line" is what a revolution (**[0.199]** `std.solids.Revolution`) does for a **sweep**, and it needed no group action to do it, because a revolution is one solid and not *N* congruent copies. `ring` itself is still the cyclic-symmetry question of §12.3 and is untouched by this — the reference implementation goes on refusing the word until it can hold its copies congruent. The two were only ever adjacent.
2. ~~**Curve entities.**~~ **[0.2] Settled — see §6.5.** **[0.11]** A curve is a point of a component as one of its numeric formals runs (0.2's family of two expressions is retired), rather than an entity kind per curve. Involute, cycloid and trochoid are library code, and `tangent` and `curvature` against such a curve are §6.5's. What remains open is the path grammar's slot for a curve segment.
3. **Nested symmetry groups.** Semantics of `ring` in `ring` beyond the reject-or-elaborate rule of §12.6 (planetary sets are the motivating case: carrier symmetry ≠ sun symmetry).
4. **Constraint strengths.** A Cassowary-style required/strong/weak hierarchy for graceful over-constraint. Interacts with P3 (a weak constraint changes the solution set; it is constraint-class) and with diagnostics (W105 becomes resolution, not warning).
5. **Reflection symmetry.** `mirror about <line>` as a second group kind; the kernel's group table already permits it.
6. **Inequality vocabulary.** Beyond orientation: `inside`, `min_distance`, clearance constraints.
7. **Assemblies and motion.** A `mechanism` layer where some constraints are joints with time-varying free coordinates; out of scope for the static solve contract.

---

## 18. Worked example: spur gear with revolute teeth

**[0.2]** The tooth below is drawn with straight `->` flank segments, because 0.1 had no way to say
what an involute is (§17.2). §6.5 now does, and a flank written that way is a curve rather than a
chord across one:

```
component Involute(c: circle, phase: Angle, u: Angle) gives (p: point) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u / 1rad * sin(u + phase)),
             y: c.center.y + c.r * (sin(u + phase) - u / 1rad * cos(u + phase)))
}

component Flank(base: circle, root: circle, tip: circle,
                phase: Angle, u0: Angle, u1: Angle) gives (e: curve, lo: point, hi: point) {
  e := trace(Involute(base, phase: phase).p over u in (u0, u1))
  lo := point
  hi := point
  lo in e hint(t: u0)
  hi in e hint(t: u1)
  lo in root
  hi in tip
}
```

Nothing there says *where* the flank goes. It says the curve is the involute of the base circle at
this bearing, that it begins where it crosses the root circle and ends where it crosses the tip —
and the solver finds the two rolls that satisfy it. There is no closed form for either, which is
the point: the shape of the tooth is a solve, not arithmetic performed in a `param` block.

One caution the geometry imposes and the language cannot: **below the base circle there is no
involute.** A textbook 1.25·m dedendum on a small tooth count puts the root circle inside the base
circle, where `u0` has no real value; a conforming implementation reports that rather than fudging
it.

The 0.1 source is kept below as written, since §18.2 and §18.3 walk through it. None of its spellings parse now: `port` (§7), `on(…)` and `angle(…) == e` as calls (§9.2), `param R = …` (§6.3), a radius as a constructor argument (§4.3), `frame` (§6.7) and `t: Tooth(…)` (§5) are retired, `path` (§10) with them **[0.302]**, and the `hint` statement is specified and not implemented.

### 18.1 Source

```
component Tooth(root: Circle, tip: Circle, slot: Angle) {
  port lead:  Point
  port trail: Point
  point tl, tr

  on(root, lead, trail)
  on(tip,  tl, tr)

  path outline: ccw = lead -> tl ~tip~ tr -> trail

  angle(lead, root.center, trail) == slot / 2
  angle(lead, root.center, tl) == angle(tr, root.center, trail)
  ccw(lead, tl, tr)
}

component Gear(N: Int, m: Length) {
  param R = m * N / 2
  point  center
  circle pitch(center, R)
  circle tip(center, R + m)
  circle root(center, R - 1.25*m)

  frame f0(origin: center, toward: t[0].lead)
  port hub = f0

  ring N about center as i {
    t: Tooth(root, tip, slot: tau/N)
    t.trail ~root~ next.t.lead
    angle(t.trail, center, next.t.lead) == tau/(2*N)
  }

  hint t.lead(x: center.x + root.r, y: center.y)

  fix((0, 0)) center
  t.lead horizontal center
}
```

### 18.2 Elaboration walk-through

- **Aliasing:** `pitch.center`, `tip.center`, `root.center`, `f0.origin`, and `center` form one class. `Tooth`'s formals `root`, `tip` alias the gear's circles (entity-typed arguments). The three circles' radii are definitional (`R`, `R+m`, `R−1.25m` substitute out).
- **Ring lowering:** group G = C_N about `center`. Ring-local free entities: one representative each of `t.lead`, `t.trail`, `t.tl`, `t.tr` (orbit size N). `center` and the circles pass the §12.5 invariance criterion (`Fixed`). The gap constraints reference `(t.lead, +1)`.
- **Paths:** each Tooth contributes `lead → tl ⌒tip tr → trail` (ccw); the ring body contributes `t.trail ⌒root (t.lead,+1)`, inheriting ccw. Composition closes after N teeth and N gaps: one closed ccw boundary. All arcs take the default branch (ccw on their circles) — zero `rev` decorations. (Paths are retired **[0.302]**; §10 says how each part is written.)
- **Deduplication:** the arc-derived incidences `coincident(tip, tl)`, `coincident(tip, tr)`, `coincident(root, trail)`, `coincident(root, (lead,+1))` duplicate the explicit `coincident` constraints (the last after symmetry transport) and merge in the store.

### 18.3 DOF ledger (quotient system)

| Item | DOF / equations |
|---|---|
| `center` | +2 |
| circle radii | 0 (definitional) |
| `t.lead`, `t.trail`, `t.tl`, `t.tr` (representatives) | +8 |
| **Unknowns** | **10** |
| `coincident(root, lead)`, `coincident(root, trail)` | −2 |
| `coincident(tip, tl)`, `coincident(tip, tr)` | −2 |
| tooth span angle `== slot/2` | −1 |
| flank symmetry angle equality | −1 |
| gap angle `== tau/(2N)` | −1 |
| `fix((0, 0)) center` | −2 |
| `t.lead horizontal center` | −1 |
| **Equations** | **10** |
| `ccw(lead, tl, tr)` | 0 (inequality) |

Square system, full rank at the hinted seed; one Newton basin per §12.4, lifted to N teeth by orbit expansion. Expected solution: lead at bearing 0 on the root circle, trail at bearing τ/2N, tip corners inset symmetrically — a gear.

---

## 19. Grammar (EBNF)

```ebnf
program        = { use_decl | component | interface | word_def | preview | scenario
                 | statement } ;
scenario       = "scenario" IDENT [ ":" IDENT ] "{" { scenario_line } "}" ;  (* §9.11 [0.164] *)
scenario_line  = ( "fixed" | "pinned" ) ref [ "along" ":" ref ]
               | "load" ref ( vector3 | expr "along" ":" ref )
               | "accelerate" ref vector3
               | "pressure" ref expr
               | [ "claim" ] output ( "<=" | ">=" | "==" ) expr
               | "plane" ( "stress" | "strain" ) ref ;      (* a solid read in its plane [0.170] *)
vector3        = "(" expr "," expr "," expr ")" ;
output         = ( "deflection" "(" ref [ "," "along" ":" ref ] ")"
                 | "mode" "(" ref "," expr ")"
                 | "stress" "(" ref "," "along" ":" ref ")"  (* [0.296] *)
                 | ( "safety" | "buckling" | "compliance" ) "(" ref ")" ) ;
                                                          (* `mass` an output through 0.174 *)
interface      = "interface" IDENT "{" [ formal { ( "," | NEWLINE ) formal } ] "}" ;
                                                                    (* §8.1 [0.84] *)
preview        = "preview" "{" { statement | scenario } "}" ;       (* at most one, §14.4 *)
use_decl       = "use" IDENT { "." IDENT }
                 [ "(" IDENT { "," IDENT } ")" ] ;          (* a module, and names read bare, §14.4 *)
word_def       = ( IDENT IDENT [ "(" IDENT { "," IDENT } ")" ] IDENT  (* infix, §9.9 [0.48] *)
                 | IDENT [ "(" IDENT { "," IDENT } ")" ] IDENT )      (* prefix *)
                 ":=" ( relation | "{" { statement } "}" ) ;  (* several, §9.9 [0.50]; solids [0.69] *)
component      = "component" IDENT "(" [ formals ] ")"
                 ( [ gives ] "{" { statement } "}"
                 | [ symmetric ] ":=" set_lit                   (* a family of sets, §6.21 [0.49] *)
                 | ":=" expr ) ;                                (* a function of numbers, §6.3 [0.283] *)
gives          = "gives" "(" [ formals ] ")" ;                  (* §8.3 [0.415] *)
symmetric      = "symmetric" "(" sym_item "," sym_item { "," sym_item } ")" ;   (* §6.21 [0.148] *)
sym_item       = IDENT | "(" IDENT { "," IDENT } ")" ;
set_lit        = "{" IDENT "|" statement { ( ";" | NEWLINE ) statement } "}" ;  (* §6.21 [0.49] *)
face_set       = "{" IDENT "|" IDENT "in" ref "." "faces"
                 { ( ";" | NEWLINE ) truth } "}" ;           (* a set of faces, §6.21 [0.316] *)
formals        = formal { "," formal } ;
formal         = IDENT ":" type [ "in" IDENT ] ; (* [0.95] a point formal's plane *)
type           = num_type | "Side"                                   (* §4.1 [0.17] *)
               | "group"                                             (* §8.1 [0.35] *)
               | "set"                                               (* §4.1, §6.21 [0.71] *)
               | ekw | "curve"    (* an entity, in either case: `f: plane`, `p: Point`; `Frame`
                                     was folded into `Plane` in 0.15 *)
               | IDENT { "." IDENT } ;  (* an interface, a group of its shape: §8.1 [0.84] *)

statement      = definition | input | relation | gauge | branch | block | in_block
               | unit_decl | body_rel | claim_over | limits | claim_faces | energy | least | measured | equation | hint ;
measured       = expr ( "<=" | ">=" ) expr ;   (* in a set's body, §6.21 [0.69]: each side a sum of
                                                  numbers and measurements, each times a number *)
equation       = [ "claim" ] expr ( "==" | "<=" | ">=" ) expr ;  (* §9.12 [0.222]: an `integral`
                                                  in it; `<=`, `>=` claimed *)
integral       = "integral" "(" expr "over" IDENT "in" ref ")" ;  (* §9.12 [0.222]: a term of an
                   equation's side; its body reads its point by `distance` and `density` alone *)
density        = "density" "(" IDENT ")" ;                         (* the integral's point *)
measurement    = "distance" "(" ref "," ref [ "," "along" ":" ref ] ")"   (* along: [0.222] *)
               | "angle" "(" ref "," ref "," "at" ":" ref ")" ;  (* the material's angle [0.69] *)
                 (* in a claim `along:` an axis or a line, signed, §9.7 [0.406] *)
energy         = ref ( "minimizes" | "maximizes" ) term { ( "+" | "-" ) term } ; (* §9.10 [0.53] *)
least          = "least" IDENT ;                         (* §9.13 [0.370]: of a declared input *)
term           = [ "-" ] [ NUMBER "*" ] "integral" "(" expr "over"
                 ( IDENT | "(" IDENT "," IDENT [ "," IDENT ] ")" ) ")" ;
in_block       = "in" ref "{" { statement } "}" ;         (* membership, written once: §6.7 *)
unit_decl      = "unit" IDENT ;                                           (* §3.3.2 *)

(* §5 [0.29]: a name is defined by `NAME := VALUE` and in no other way, and what stands after
   `:=` says what the name is.  An element or an instance may also be written with no name. *)
definition     = { role } [ IDENT ":=" ] ( chain | instance )
               | IDENT ":=" ref "mirrored" "(" ( "front" | "top" | "side" ) ")"   (* §8.2 [0.238], [0.310] *)
               | IDENT ":=" ( expr | group | vector | list | curve | set_lit | material | beam ) ;
                 (* a value, a group, a vector, a list (§12.10 [0.193]), a curve, a set (§6.21
                    [0.49]), a material, a frame's members *)
material       = "material" "(" [ member { "," member } ] ")" ;   (* §6.9 [0.165]: members
                                                     `E`, `nu`, `rho`, `yield`; none is E103 *)
beam           = "beam" "(" ref { "," ref } { "," IDENT ":" expr } ")" [ "of" ref ] ;
                 (* §9.11 [0.166]: lines, then `A`, `Iy`, `Iz`, `J` and optionally `Sy`, `Sz` *)
role           = "construction" ;                  (* once, §13.3 *)
input          = "param" IDENT [ ":" num_type ] [ ":=" expr ] [ hint_clause ] ;
                 (* §6.3 [0.41]: with no value an unknown, its type stated, seeded by `hint(E)` *)
num_type       = "Int" | "Scalar" | "Length" | "Angle" | quantity ;
quantity       = "Mass" | "Time" | "Current" | "Frequency" | "AngularSpeed" | "Speed"
               | "Force" | "Torque" | "Energy" | "Power" | "Voltage" | "Resistance"
               | "Pressure" | "Density" | "Flux" | "FluxDensity" | "Area" | "Volume" | "Curvature" ;
                 (* §3.3 [0.244] *)
group          = "{" member { "," member } "}" ;                  (* §8.1 [0.35] [0.36] *)
member         = IDENT ":" ( expr | group | list ) ;
vector         = "(" expr "," expr [ "," expr ] ")" ;      (* [0.45]: members x, y, z *)
list           = "[" [ item { "," item } ] "]" ;           (* §12.10 [0.193]: members 0, 1, … *)
item           = expr | vector | group ;
member_key     = IDENT { "." IDENT } ;                     (* `x`, `dir`, `dir.x` [0.45] *)
chain          = link { joint link } [ "->" { infix } "close" ] ;
(* link, joint and infix follow §6.6: a link is an `element` with any prefix words before it, or
   a named link `(NAME := element)`; a lone element is a one-link chain. *)

(* §3.3.1: a number may carry a unit, and feet-and-inches is ONE literal — a space is what
   tells the readings apart, exactly as it does in a mixed fraction.  [0.231] A power straight
   after a number of one unit is the unit's: `10mm^3` is 10 * (1mm)^3.  [0.232] A whole number
   over a whole number written tight is one literal only with a unit straight after it. *)
number         = digits [ "." digits ] [ ("e"|"E") [ "+"|"-" ] digits ]
                 [ " " digits "/" digits ]                                (* mixed fraction *)
                 [ unit_suffix ]
               | digits "/" digits unit_suffix ;                          (* `3/16"` [0.232] *)
unit_suffix    = "mm" | "cm" | "m" | "km" | "in" | "ft" | "thou"
               | "deg" | "rad" | "grad"
               | "'" [ " " number "\"" ]                                  (* feet, and inches *)
               | "\"" ;

element        = ekw [ "(" ctor_arg { "," ctor_arg } ")" ] { trailer }
               | "point" "(" "x" ":" expr "," "y" ":" expr ")"   (* a computed point, §6.5 [0.13] *)
               | face_decl | solid_decl ;
ekw            = "point" | "line" | "circle" | "arc" | "spline" | "plane" | "axis"  (* axis [0.42] *)
               | "face" | "solid"                                            (* §6.8, §6.9 [0.18] *)
               | "surface" | "envelope" ;                                   (* §6.13–§6.15 *)
(* the trailing clauses are order-free: `hint(…)`, `knots […]`, `in REF`.  A
   place — `hint(at: t)`, `hint(at: c, bearing: …)` — is the same clause with `at:` and
   `bearing:` for keys, §6.4 [0.14] *)
(* §6.1: no list at all is the anonymous form — the kind's children are minted and reached as
   `l.p1`.  A slot is a name, a seed, or implicit; only an overfull list is E103. *)
trailer        = hint_clause
               | "knots" "[" number { "," number } "]"
               | "in" ref { "," ref }        (* membership of a plane, §6.7; several: a point [0.58] *)
               | "of" ref ;                  (* a solid's material, once, §6.9 [0.165] *)
hint_clause    = ( "hint" | "~" ) "(" ( expr | hint_item { "," hint_item } ) ")" ;
                 (* SEEDS, §4.3; `~` [0.44]; one keyless expr seeds an unknown, §6.3 [0.41] *)
hint_item      = member_key ":" ( expr | vector ) | vector  (* `(3, 4)`, `dir: (1, 0, 0)` [0.45] *)
               | "at" ":" ref | "bearing" ":" expr                  (* a place, §6.4 [0.14] *)
               | ( "toward" | "along" ) ":" ref | ( "by" | "turn" ) ":" expr ;   (* a step [0.33] *)
ctor_arg       = [ IDENT ":" ] ( ref | hint_clause )       (* what the thing is made of, §6.2;
                                                              a plane's are `u:` and `v:`, §6.7 *)
               | IDENT ":" expr                            (* a motion's or an envelope's numbers,
                                                              §6.14, §6.15 *)
               ;                     (* [0.199] a solid's `sweep_arg` labels are retired, E001 *)
(* [0.42] a plane's `from:`, `fold:`, `offset:` and a basis of triples are retired *)

(* §6.9 [0.18]–[0.198]: a face was swept by labels in the solid's brackets, `from:`, `to:`,
   `depth:`, `draft:`, `through:`, `about:`, `sweep:`, `sense:`, and a motion's solid was
   `sweep(…)`, §6.14 [0.140].  [0.199] Each is E001 naming its replacement: a solid is the points
   of a set, `solid_decl` below, and its shapes are words of `std.solids`. *)

(* §6.8, §6.9 [0.18].  Both are ordinary elements — `face` and `solid` are element
   keywords — and are written out here for what their one list slot holds. *)
face_decl      = "face" "(" face_arg { "," face_arg } [ "," "->" "close" ] ")" ;
face_arg       = ref | ("edges" | "holes") ":" ref ;  (* §6.8 *)
solid_decl     = "solid" "(" [ solid_term ] ")" ;          (* `solid()`: an empty body [0.99] *)
solid_term     = set_lit | instance                        (* a set in place [0.199]: a literal,
                                                              or a family called, a `face(…)`
                                                              allowed among its arguments *)
               | ref { "," ref } ;                         (* a set named; or a body: its stock,
                                                              then solids *)
body_rel       = ref ( "union" | "cut" | "common" ) ref ; (* the body rule, §6.9 — each its own
                                                     word: `common` [0.85] (`bound` [0.22]),
                                                     `union` [0.32] *)

(* §6.10: `against`, the 0.18 mate, is retired [0.42]. *)

(* §9.8 [0.18]: a claim about the object.  The three words are operators like any other, and a
   sweep says how the claims in its body are judged. *)
solid_claim    = [ "claim" ] ref ( "clear" "(" expr ")" | "fits" "(" expr ")" | "inside" ) ref
               | "claim" "clear" [ ref | "[" ref { "," ref } "]" ]       (* every two, §9.8 [0.406] *)
               | [ "claim" ] ref "touches" ref ;                          (* two faces, §9.8 [0.406] *)
claim_faces    = "claim" "every" IDENT "in" name "." "faces" ":" truth ;    (* §9.7 [0.320] *)
claim_over     = "claim" limits ;       (* §9.8 [0.18]; its body claims, `claim` written or not *)
limits         = "every" ref [ "in" "(" expr "," expr ")" ] ":" said ;    (* §9.6 [0.369] [0.411] *)
said           = statement | "{" { statement } "}" ;    (* what a quantifier holds [0.411]; what of
                                                           it is a bound or a claim is judged after *)

(* [0.20]: solid views, sections, and annotation requests belong to .svd. *)

(* a curve, §6.5 [0.11]: a point of a component as one of its numeric formals runs.  0.2's
   family form and 0.3's `trace … where { … }` are retired and MUST NOT parse. *)
curve          = ( ref | ref "(" [ args ] ")" "." ref )
                 "over" IDENT "in" "(" expr "," expr ")" ;
instance       = ref "(" [ args ] ")" [ "in" ref ]     (* a used module's component by its full
                 [ "mirrored" "(" ( "front" | "top" | "side" ) ")" ] ;
                                                       (* path, §14.4 [0.30]; `in`, §6.7; a
                                                          mirrored placement, §8.2 [0.178] *)
args           = arg { "," arg } ;
arg            = [ IDENT ":" ] ( expr | hint_clause ) ; (* `w: hint(60)` leaves the formal unbound
                                                          and seeds it, §5 [0.41] *)

(* §9.2: every constraint is a prefix or an infix operator; `name(args…)` is retired. *)
relation       = [ "claim" ] ( prefix_form | infix_form | orientation | solid_claim | rate_form )
                 [ hint_clause ] ;  (* §4.3; presentation placement belongs to .svd *)
rate_form      = rate rate_word [ op_args ] ( ref | rate ) (* §6.9 [0.116], §6.5 [0.119] *)
               | ref rate_word [ op_args ] rate            (* §6.5 [0.119]: either side *)
               | rate "distance" op_args ;                 (* alone, its component along `along:`,
                                                              §6.5 [0.119] *)
rate           = "rate" "(" ref "over" IDENT ")" ;
rate_word      = "perpendicular" | "parallel" | "angle" | "distance" ;
                                                           (* a word that reads a direction; two
                                                              rates in one relation are E103, but
                                                              over two formals one may be along
                                                              the second, §6.5 [0.121] *)
prefix_form    = IDENT [ op_args ] ref ;
infix_form     = ref ( IDENT | "@" ) [ op_args ] ref ;   (* `@` is `coincident` [0.44] *)
orientation    = "ccw" "(" ref "," ref "," ref ")" ;      (* §9.2: a call *)
op_args        = "(" op_arg { "," op_arg } ")" ;
op_arg         = expr                                      (* the number it states *)
               | ref                                       (* a third entity: `symmetry` *)
               | IDENT ":" ( IDENT | number )              (* a selector, §9.2 [0.17] *)
               | IDENT "==" expr                           (* a pin, §4.3 *)
               | "over" IDENT [ "in" "(" expr "," expr ")" ] ;   (* there is a roll at which,
                                                              §6.21 [0.199] *)

(* §4.3: a number inside `hint(…)` seeds; `==` inside an argument list pins.  The two are the
   whole of the seed/constraint classification, and they are told apart by the clause alone. *)

gauge          = "fix" "(" pin { "," pin } ")" ref ;       (* §13 [0.34]; before an element it
                                                             holds what it declares [0.238] *)
pin            = vector | ref                              (* the point itself [0.45]; a vector
                                                             named [0.238] *)
               | member_key "==" ( expr | vector ) ;       (* `x`, `r`, `half`, `dir`, `origin`,
                                                             `dir.x`, … [0.45] *)
                 (* the entity's own fields: `z` [0.42]; an axis's place `px`, `py`, `pz` [0.43] *)
branch         = "branch" "(" KEY "," [ "-" ] digits ")" ; (* a recorded root choice, §13.1; KEY is
                                                              the raw text up to the comma *)

hint           = "hint" ref hint_clause ;                  (* §11; unimplemented *)

block          = ( "repeat" | "cycle" ) ( expr | IDENT "in" ( ref | list ) ) [ "as" IDENT ]
                 "{" { statement } "}"                (* IDENT "in" ref: §12.8 [0.27];
                                                         a list's items, §12.10 [0.193] *)
               | "ring"   expr "about" ref [ "as" IDENT ] "{" { statement } "}"
               | "when"   truth "{" { statement } "}"      (* §12.9 [0.72] *)
               | "initially" "{" { relation } "}" ;      (* §6.9 [0.116] *)

truth          = truth "or" conj | conj ;                 (* [0.72] *)
conj           = conj "and" negation | negation ;
negation       = "not" negation | expr cmpop expr | name "in" name | "(" truth ")"
               | "every" IDENT "in" name "." "faces" ":" truth ;         (* in a set of faces, §12.9 [0.319] *)
                 (* `name "in" name` and a comparison of two names: identity, [0.91] *)
name           = IDENT { "." IDENT } ;
cmpop          = "<" | "<=" | ">" | ">=" | "==" | "!=" ;

ref            = "-" ref | "-" "(" ref ")"                 (* an axis or a line turned round, §6.7 [0.406] *)
               | ( IDENT | "next" | "prev" ) { "." IDENT | "[" expr "]" } ;
expr           = sum [ "+/-" tolerance ] ;                 (* a whole dimension or a name's value, §3.3 [0.406] *)
tolerance      = sum | "(" sum "," sum ")" ;               (* the lower limit first *)
sum            = sum addop term | term ;
term           = term mulop factor | factor ;
factor         = NUMBER [ UNIT ] | "tau" | "pi" | ref | call
               | "(" expr ")" | "-" factor ;
call           = IDENT "(" [ args ] ")"                    (* polar, direction, angle, abs, ... *)
               | measurement ;                             (* in a `measured` statement [0.69] *)
addop          = "+" | "-" ;
mulop          = "*" | "/" ;
```

Parsing note: a statement is told by its first tokens. `NAME :=` is a definition, and the token after `:=` settles which: `{` a group, **[0.193]** `[` a list, `over` in the statement a curve, a call an instance, an element keyword or a prefix word a chain, anything else a value (§6.3). `param` opens an input and `in REF {` a block of membership. A constraint word opens a prefix relation, or a call for `ccw`/`cw` (**[0.186]** where `(` follows; otherwise either is a name the document defined). Otherwise a `ref` comes first, and the word after it, read by a lookahead past the dotted path, is a constraint word, `@`, or `cut`, `common` [0.85] (`bound` [0.22]) or `union` [0.32], which relate no geometry and have no residual for the operator machinery to settle them into. **[0.182]** `repeat`, `cycle`, `ring` and `when` open a block unless the next token is `.` or a constraint word with no `{` on the line, when they are a name the document defined (§1.3). **[0.18]** `view`, `section` and `dimensions` open a statement and are therefore not names; **[0.20]** model source refuses them as presentation (§13.2). **[0.69]** A statement opening on a measurement, or comparing two sides by `<=` or `>=` outside every bracket, is a bound on measurements (`measured`).

**[0.2] Note on a number read verbatim.** After the `:=` of a value (0.2–0.6: the `==` after a predicate's closing parenthesis, which §9.2 retired), an implementation MAY take the rest of the logical line verbatim rather than tokenizing it, and hand that text to whatever evaluates dimension expressions. This is not laziness: `3 1/2` is three and a half and `31/2` is a division, and that rule belongs to one tokenizer. Two copies of it are two rules the moment one is edited. An `==` *inside* an argument list is the pin of §4.3 and is lexed normally; the two never meet. **[0.7]** A trailing `hint(…)` ends the verbatim region, since it is a clause of the statement and not part of the number.

---

## 20. Conformance checklist for a first implementation

A minimal conforming implementation provides:

1. Parser for §19; classifier assigning every statement to §4.2 classes **by the `hint(…)` / `==` mark (§4.3)**; Invariant H enforced by construction of the parser.
2. Elaborator: instance expansion **preserving statement identity (§12.7)**, union-find aliasing, definitional substitution, dedup store, `ring` lowering (quotient form or cycle-plus-symmetry — either, per §12.3, **and reported if unrolled**).
3. Invariance check §12.5 (syntactic criterion), gauge analysis (W103), DOF ledger (§16.3).
4. A numeric backend satisfying §15 — Newton on the quotient system seeded by hints is sufficient — with rank-deficiency reporting attributed to source spans.
5. Path assembly and closed-boundary export (the solved gear outline as a polyline+arc sequence).
6. **[0.2]** Document state attached to its statement, never to a list position or an entity index (§13.1).

Deliberately *not* required for v0: 3D, nested rings, constraint strengths, decomposition planning (P4 is a SHOULD). **[0.2]** Curve families (§6.5) are not required either, but they are no longer deferred: an implementation that wants involute or cycloid geometry has a way to say it, and needs no new entity kind to do so.
