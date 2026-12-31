# Tolerances on dimensions

A design for #1898, for the owner to decide on. Nothing here is in the language yet. A prototype
stands in a commit of its own on this branch; [What the prototype showed](#what-the-prototype-showed)
says what it proved wrong.

**Recommendation.** A number carries its limits: `20mm +/- 0.1mm`. The drawing is solved and shown
at 20 mm. A claim holds only if it is proved for every size within the limits. A claim that fails
names the sizes it fails at. Fits such as `H7` are functions in `std`.

**"Worst case" belongs to a claim, not to a fit.** It is the combination of sizes within the limits
that brings that claim nearest to failing, or fails it by most. It does not mean interference: a
press fit is meant to interfere, and two claims on one fit can have opposite worst cases. The
term is easily misread, so the report would not use it.

## The problem

A slot starts 20 mm from the left edge. A second hole is reached by two dimensions, 10 mm and
9.8 mm, so it is 0.2 mm short of the slot. Each dimension is good to ±0.1 mm. The slot can be 0.1 mm
nearer and the hole 0.2 mm farther, which leaves −0.1 mm: the hole breaks into the slot. Today the
three combinations a person thinks to try can all pass.

## Three ways to say it

Each is shown on the slot and on a fit: a 25 mm shaft in a bore, `H7/k6`. H7 at 25 mm is 0 to
+0.021 mm, and k6 is +0.002 to +0.015 mm. The fit is drawn as two diameters laid off from one point.

`distance(a, b, along: u)` in the claims is new in A, B and C. It is how far `b` is from `a` along
`u`, with a sign. The issue's own claim, `distance(second, slot) >= 0.05mm`, has no sign, so it can
never read −0.1 mm.

### A. What exists: a parameter that runs

Each deviation is a `param … over`. One thing is added: a claim over several at once.

```
unit mm
use std
param e1: Length over (-0.1mm, 0.1mm)
param e2: Length over (-0.1mm, 0.1mm)
param e3: Length over (-0.1mm, 0.1mm)
in std.front {
  left := fix((0mm, 0mm)) point
  slot := point
  first := point
  second := point
  left distance(20mm + e1, along: u) slot
  left distance(10mm + e2, along: u) first
  first distance(9.8mm + e3, along: u) second
  left distance(0mm, along: v) slot
  left distance(0mm, along: v) first
  left distance(0mm, along: v) second
}
claim over e1, e2, e3 { distance(second, slot, along: std.front.u) >= 0.05mm }
```

```
unit mm
use std
param b: Length over (0mm, 0.021mm)       // H7
param s: Length over (0.002mm, 0.015mm)   // k6
in std.front {
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(25mm + b, along: u) hole
  foot distance(25mm + s, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}
claim over b, s { distance(pin, hole, along: std.front.u) <= 0.019mm }
claim over b, s { distance(pin, hole, along: std.front.u) >= -0.015mm }
```

Everything but the claims elaborates today. Run as it is, it shows why this is the wrong home:

* **The drawing stands at one end.** The slot is drawn at 19.9 mm, not 20. The nominal appears nowhere.
* **Each deviation is reported as a motion**: "driven by e1", "followed from −0.1mm to 0.1mm".
* **The claim must list every deviation.** One left out is held at its start, and the claim can hold.
* **Its verdict is a sample.** `claim over e1 { … }` says today "holds, read at 165 places and refined".
* **No value may read one**, so `bore := 25mm + b` is refused.

### B. The number carries its limits (recommended)

```
unit mm
use std
in std.front {
  left := fix((0mm, 0mm)) point
  slot := point
  first := point
  second := point
  left distance(20mm +/- 0.1mm, along: u) slot
  left distance(10mm +/- 0.1mm, along: u) first
  first distance(9.8mm +/- 0.1mm, along: u) second
  left distance(0mm, along: v) slot
  left distance(0mm, along: v) first
  left distance(0mm, along: v) second
}
claim distance(second, slot, along: std.front.u) >= 0.05mm
```

```
unit mm
use std
use std.fits
bore := H7(25mm)
shaft := k6(25mm)
in std.front {
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(bore, along: u) hole
  foot distance(shaft, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}
claim distance(pin, hole, along: std.front.u) <= 0.019mm
claim distance(pin, hole, along: std.front.u) >= -0.015mm
```

* Uneven limits are a pair, lower first: `25mm +/- (0mm, 0.021mm)`. `+/- t` means `+/- (-t, t)`.
* `+/-` binds looser than `+` and `-`, so `w + 2mm +/- 0.1mm` is that sum, good to 0.1 mm.
* The source stays ASCII. The editor may draw `+/-` as ±, as it does the notation of sets.
* In `std.fits`, `H7` is a function of numbers (#825): `component H7(d: Length) := d +/- (0mm, it7(d))`.

`+/-` is a syntax error today, so no document changes meaning. `20mm +- 0.1mm` is not an error: it is
quietly 19.9 mm. The change should make it one that suggests `+/-`.

### C. An input in a set

A nominal and the interval it lies in, as membership.

```
unit mm
use std
param a := 20mm in (19.9mm, 20.1mm)
param b := 10mm in (9.9mm, 10.1mm)
param c := 9.8mm in (9.7mm, 9.9mm)
in std.front {
  left := fix((0mm, 0mm)) point
  slot := point
  first := point
  second := point
  left distance(a, along: u) slot
  left distance(b, along: u) first
  first distance(c, along: u) second
  left distance(0mm, along: v) slot
  left distance(0mm, along: v) first
  left distance(0mm, along: v) second
}
claim distance(second, slot, along: std.front.u) >= 0.05mm
```

```
unit mm
use std
param bore := 25mm in (25mm, 25.021mm)
param shaft := 25mm in (25.002mm, 25.015mm)
in std.front {
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(bore, along: u) hole
  foot distance(shaft, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}
claim distance(pin, hole, along: std.front.u) <= 0.019mm
claim distance(pin, hole, along: std.front.u) >= -0.015mm
```

It says most plainly that a tolerance is a set. But changing 20 to 21 means three edits, an input is
not allowed inside a component, and the shaft's line says 25 is in a set it is not in.

**A press fit** is the same document with another shaft and other claims. At 25 mm, p6 is +0.022 to
+0.035 mm. `distance(hole, pin, …)` is how much larger the shaft is than the bore.

```
shaft := p6(25mm)
claim distance(hole, pin, along: std.front.u) > 0mm          // it always grips
claim distance(hole, pin, along: std.front.u) <= 0.035mm     // it is never too tight
```

| claim | nearest to failing at | there |
|---|---|---|
| it always grips | the largest bore, 25.021, and the smallest shaft, 25.022 | 0.001 mm: holds |
| it is never too tight | the smallest bore, 25, and the largest shaft, 25.035 | 0.035 mm: holds |

With the k6 shaft instead, "always grips" fails, at −0.019 mm. The interference is what the first
claim asks for, not a fault.

## What B means

**What is solved and shown.** The stated size, always. Limits never move the drawing, add a freedom
or change a residual.

**What a claim ranges over.** Every combination of every toleranced number the claim can feel, each
anywhere in its interval, independently. There is no list to write and so none to get wrong. The
report also gives the value as drawn.

**What nobody claims is not judged.** A fit with limits and no claim gets no verdict, loose or tight.
The report should say that its limits are read by no claim.

**A claim that an assembly is free of interference** (#1894) is a claim like any other, so it would
be about every size within the limits. An intended press would fail it, unless that pair has a claim
of its own. That claim exists: `claim bush clear(-0.0175mm) eye`, for solids, allows a depth of
0.0175 mm, which is 0.035 mm on the diameter. It says only "never too tight"; a loose bush passes it
too, so "always grips" stays a claim of its own. Until solids are judged over limits, both are "as
drawn only". This matters here: an H7/p6 pair drawn at 25 and 25 only touches, so the assembly would
pass as drawn though every real pair presses.

**What counts as one number.** Each `+/-` written is one number per instance.

* A name passes its number on. Everything that reads `bore` moves together: one feature, one size.
* Two instances of a component each have their own: two parts off the same drawing.
* An argument is one number however often the body reads it. Calls are written out as text today, so
  the build must take care here.

**Where the limits stand.**

| the dimension | meaning |
|---|---|
| drives | the solve uses the stated size, and claims range over the limits |
| is claimed: `claim a distance(5mm +/- 0.1mm) b` | the measurement lies in the interval for every part. The first step refuses it |
| is a value: `w := 20mm +/- 0.1mm` | its readers follow it, and claims over them range over it |
| decides a `when`, a count or an `if` | refused: the parts would not all be one drawing |

**Where there is no answer.** The report says "no answer" and why, and never "holds", where:

* some combination has no drawing, such as a triangle whose long side can outgrow the other two. The
  combination is named. (Whether it *is* impossible, or only unproved, is not told apart.)
* toleranced dimensions close a loop, so most combinations contradict each other;
* a freedom left in the drawing moves what is measured;
* the claim is of a kind not judged over limits yet: solids, sweeps, a relation claimed as a theorem.

Today that last kind is judged as drawn. Over a toleranced drawing the verdict must read "as drawn
only", or it will be taken for the whole.

## Finding the sizes nearest to failing, and when it is a proof

For each number, bound the measurement's derivative over the *whole* box of limits, with outward
rounding. One solve against the transposed Jacobian gives the derivative by every number at once.

1. **The derivative has one sign.** The measurement only rises, or only falls, with that number,
   whatever the others are. The claim is nearest to failing at that end. This is how monotonicity is
   known: by a proof over the box, not by trying points.
2. **The sign is not settled.** Halve the box in that number and bound each half. The
   measurement's extreme lies between the bound and the most extreme drawing found.
3. **The drawing itself must exist and be the same one throughout.** Krawczyk's test, already in
   `diagnose/certified.rs`, proves one pose for every combination in a box. Where it does not close,
   the limits are cut into pieces, and neighbours are proved to agree where they meet.

**What is reported.** One of three:

* "holds for every size within the limits", from the bound alone, with the sizes nearest to failing;
* "fails at bore = 25.021 mm, shaft = 25.002 mm", from a drawing found there;
* "no answer", with the gap, where the claim falls between the bound and the drawings found.

The prototype still prints "at worst" and "refuted". It allows one part in 10⁹ of the drawing's size,
so a claim met exactly, like the fit's, holds.

**Cost**, for judging one claim after the solve (optimised test build, on a busy machine):

| toleranced dimensions | straight stack | chain of slanted arms | trying every corner |
|---|---|---|---|
| 10 | 5 ms | 3 ms, proved | 1,024 solves |
| 50 | 10 ms | **no answer**, up to 154 ms | 10¹⁵ solves |
| 200 | 142 ms | **no answer** | 10⁶⁰ solves |

(The slanted 200 was timed on an earlier build.) A straight stack is linear, so one box settles it.
The slanted chains fail from 20 arms up. The likely cause, not tested, is that plain intervals forget
that neighbouring points move together.
Carrying first-order terms with each interval is the probable cure. Splitting costs up to 2ᵏ boxes
for *k* unsettled signs, so it needs a cap; hitting the cap is "no answer".

## Where each part belongs

| place | what |
|---|---|
| language | `+/-` on a number; `distance(a, b, along: d)` as a measurement |
| solver | the judge, and the wording of its report |
| `std.fits` | `H7`, `k6` and the rest, as tables in functions |
| the sheet (`.svd`) | how limits are drawn: ±, two offsets, two limits, or the class |

**Left out:** statistical tolerances; geometric ones (flatness, position); solids and interference
over limits; where a loose pin sits in its hole; running a mechanism and its tolerances together;
a `least`, or a limit `over t`, over the limits.

## What the prototype showed

It judges one `distance` against a number, for `+/-` written as a whole dimension or a name's value.

| case | result |
|---|---|
| slot, ±0.1 mm | **fails: −0.1 mm** at 19.9, 10.1 and 9.9 (0.2 mm as drawn) |
| slot, ±0.05 mm | holds, proved: never under 0.05 mm |
| fit, bore +0/+0.021, shaft +0.002/+0.015 | both claims hold, proved: −0.015 to +0.019 mm |
| press fit, limits written out | as [above](#b-the-number-carries-its-limits-recommended) |
| 10 mm lever at 85° ± 10°, height `<= 9.98mm` | **fails between the ends**: 10 mm at 90°. The ends, 9.659 and 9.962, both pass |
| the same, `<= 10.001mm` | holds, proved |
| triangle 10, 10, 19.95 ± 0.1 | no answer, naming a base of 20 mm |

A four-bar linkage was solved again at its 16 corners and 40 random choices; none beat the bound.

**What it proved wrong in earlier drafts of this design, and in the texts it started from:**

* **The nominal is not always a possible part.** The bible calls it "one member of the set". A k6
  shaft of 25 mm is at least 25.002 mm. So the nominal passing or failing says nothing by itself.
* **The issue's own claim is a case where the ends do not decide.** Unsigned, the distance is
  0.1 mm or more at all eight corners and 0 between them, where the hole crosses the slot's edge.
  Checking corners would have passed it.
* **The method reaches less than hoped.** One proof over all the limits did not close for a ±10° arm,
  hence the pieces; and curved chains of 50 get no answer.
* **A judge can be wrong quietly.** An early build read `along: v` as `along: u` and said "holds".
  Only solving the combinations again caught it, so that comparison stays in the tests.

## First step

`+/-` on lengths, `distance(a, b, along:)`, and a judge for **linear** cases only: where every
equation the measurement reaches is linear in the unknowns. There an end always decides, and no
splitting or Krawczyk test is needed. Everything else says "no answer". This does the slot, the
fit (limits written out) and any straight stack. Curved cases, angles and `std.fits` come after.

It should be built fresh. The prototype allows one toleranced number per dimension; a real one must
read a dimension's text with a derivative for each.

Its tests:

1. The slot at ±0.1 fails at −0.1 mm with its three values; at ±0.05 it is proved.
2. The fit is proved, with a nominal outside its limits; the press fit's two claims are decided at
   opposite sizes, and a fit with no claim gets no verdict.
3. One name read twice moves as one number; two instances move apart.
4. Two toleranced numbers in one dimension both count.
5. Every corner of small stacks, solved again as plain drawings, agrees with the judge, along `u`
   and along `v`.
6. An unsigned distance, a curved equation, a loop and a free point never "hold".
7. A relation, solid or swept claim over a toleranced drawing says "as drawn only".
8. The drawing is bit for bit the same with its tolerances and without.
9. A stack of 200 is judged.
10. `+/-` survives printing and editing; `+-`, reversed limits and wrong units are refused by name.

## Questions for the owner

1. **Is `20mm +/- 0.1mm` the spelling?** Yes. It keeps the size, the limits and the dimension in one
   place. A needs no new sign but draws the wrong size; C repeats the nominal.
2. **Does a name with limits stand for one number, or for a specification each reader meets
   separately?** One number. `w` means one thing everywhere else, and a part that varies by itself
   can state its limits in its own component. The cost: two holes sized by one `bore` are taken to
   vary together, which misses their mismatch.
3. **May the nominal lie outside its limits?** Yes, or `k6` cannot be written. Solve at the stated
   size, and amend the bible's "one member of the set".
4. **Must every claim hold for every size within the limits, with no way out?** Yes, with the value
   as drawn printed beside it. A claim about the drawn size alone would hide what this is for. This
   forbids nothing about the fit itself: a press that must grip is claimed to grip.

   The bible's "Worst case is the default" needs the definition too, since it can be read as "parts
   must not interfere". Suggested: "**Claims and requirements hold for every acceptable part.** Each
   claim is judged at its own worst case: the combination of acceptable sizes that brings that claim
   nearest to failing. This says nothing of interference, which a press fit intends. A statistical
   claim instead states its distribution and confidence." The rest of the paragraph stands.
5. **Is the signed distance a new measurement, or should `claim a distance(>= 3mm, along: u) b` be
   allowed instead?** The measurement. It can be reported, compared and used in a sum. The bounded
   claim is refused today (E040) and can stay so.
