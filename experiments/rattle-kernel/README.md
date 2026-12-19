# cad-kernel in Rattle: a spike

[`rust/cad-kernel`](../../rust/cad-kernel) built by [Rattle](https://github.com/anthropics/rattle),
a Rust-like language whose compiler proves what it compiles, down to the executable's bytes.  A
proof of concept: how much of the kernel Rattle takes as it stands, what a proof of it costs, and
whether the result computes what the Rust build computes.

Rattle reads `.rs` files as a dialect of Rust and proves them memory-safe with no contract and no
hand-written proof.  That is what the spike asks of the kernel.  Three small crates go further,
in plain Rattle with contracts that say what the functions compute: `exact/`, `signs/` and
`predicates/`, which together are the kernel's four exact predicates — `orient2`, `orient` in
space, `in_circle` and `power` — each proved to return the sign of the real determinant.  The
kernel itself now carries them, as Rust extracted from the proved sources (`util::proved`), and
holds its own exact evaluations to them.  A fourth, `sag/`, asks another kind of question: not
whether the kernel's answer is right but whether less would do, a cubic's chord proved within
its tolerance at every point, and the chords a spline then needs counted beside the chords the
solver drew.  It needed a quarter to a third fewer, and the solver now draws those.

## What was found

| | result |
|---|---|
| The numerical ground: twelve modules of `util` (3,500 lines) | Compile with **no edit**.  **Proved** by an ordinary Bazel build, no hand-written proof.  A driver over them prints what cargo's prints, bit for bit. |
| Their tests | The kernel's own tests of `fmath`, `space` and `interval`, 24 of them, copied as they are: **all pass** in Rattle's test runner, in a proved build. |
| The whole kernel (166,000 lines, 268 files) | Compiles with **33 edit sites** in 12 files, all but one of them one to three lines ([`PORT.md`](PORT.md)).  The result is still Rust, and the kernel's suite passes on it under cargo as before. |
| What it computes | Nineteen solids — primitives, Booleans, a grown and a shelled body — each checked, measured, meshed, written as STEP and read back: every line **the same as cargo's, bit for bit**, in a dev build and at `-O3`. |
| The whole kernel's proof, as one crate | **Not obtained.**  On a 16 GB machine the theorem step is killed for memory, at about 12.5 GiB resident, on twelve threads, four and one.  Rattle's reference also says a crate of 3,000 generated functions takes over half the checker's step limit, and the kernel has some 6,900 functions, its closures not counted: a proved kernel is several crates. |
| The whole kernel's proof, a module at a time | The same step in its trial mode, narrowed to one module: with **9 more edit sites** every function's generated proof checks except **four closures** in three modules.  A trial writes no theorem, so this measures how far the prover gets, and proves nothing. |
| Pieces verified for what they compute | `exact/`: the kernel's `two_sum`, `two_diff`, `fast_two_sum`, a `grow` and an exact product, each proved exact — `x + e` is `a + b` (or `a · b`) in the reals. |
| The exact predicates | All four of the kernel's, as `predicates::orient2`, `orient3`, `in_circle` and `power`: each **proved to return the sign of the real determinant**, or `None` outside a stated range; never a wrong sign. |
| The proved predicates in the kernel | `rust/cad-kernel/src/util/proved/`: the proved sources with their contracts dropped, which cargo compiles.  The kernel's expansions still answer, since the proved predicates cost ten to thirty times as much, and their exact answers are held to the proved ones by a debug assertion, so in every test of the kernel and the solver.  On 15,600,000 cases the filter, the expansions and the proved predicate agree on every one, in the Rattle build and in cargo's alike. |
| A chord's sag | `sag::flat`: **proved** that a cubic piece it passes is within the tolerance of its chord at every rational parameter, decided exactly.  On the 20 polynomial splines of the example documents, chords marched to that bound are **27 to 33% fewer** than the solver drew by halving, all within the tolerance, and 0.1 to 4.5% more than the fewest there could be; marched to the three samples the solver read, up to four in five chords pass the tolerance, by 8.6% at worst. |
| The bound in the solver | `curve::tessellate` marches a polynomial span by the bound, in doubles, and evens its chords: the same 27 to 33% fewer, every one passed by the proved function at the tolerance (`rust/gcs-core/tests/curve.rs`, and `sag/count` over the examples).  The proved function is in the kernel's `util::proved` and costs 11 µs a chord, so it is the suite's check and not the search's test. |
| Speed of the program | Rattle `-O3` and `cargo --release` run the nineteen solids in the same time (0.36 s; ten rounds 3.55 s and 3.57 s). |
| Speed of the build | Rattle compiles the kernel and its own standard library from source in 2.4 s (dev) and 37 s (`-O3`); cargo takes 1 m 29 s and 2 m 58 s.  A proof costs more: see below. |

Nothing in `rust/` is changed.  The edits live in a patch, and the checked-in copy of `util` is the
kernel's own files.

## What is proved, exactly

- `//cad_kernel`, `//driver`, `//suite`: Rattle's theorem for the dialect, that the program is
  safe.  "It may still panic, run forever or print anything" (Rattle's reference).  Overflow and a
  bad index panic, and a panic aborts.  The verdict is about the executable that was linked.
- `//exact`: its contracts.  `two_sum(a, b)` returns the rounded sum and an error term whose real
  values add to `a + b` exactly, both finite, for operands up to 2^1000 in size.  No axiom, no
  `proved = False`.  Breaking the error term's last operation makes the build fail.
- `//signs`, `//predicates`: their contracts, the next section.
- `//whole:cad_kernel` and `//solids`: nothing.  They are built `proved = False`.

## The exact predicates

`predicates::orient2(a, b, c) -> Option<i8>` is the kernel's `util::predicates::orient2` with its
answer proved.  Its contract, as the source states it:

```
ensures sound { (s : ℤ) → result ≡ Some s → specs.SignOf (specs.det a b c) s }
ensures complete { specs.Coords a → specs.Coords b → specs.Coords c → result ≢ None }
```

`det a b c` is `(bx − ax)(cy − ay) − (by − ay)(cx − ax)` over the rationals, on the values the six
doubles stand for; `SignOf q s` says `s` is 1, 0 or −1 as `q` is above, at or below zero.  `Coords`
is the range where an answer is promised: each coordinate finite, and zero or between 2^-400 and
2^400 in size.  Outside it the function may still answer, and an answer is always right.  It has no
`requires`, never panics and always ends (`#[total]`), so code with no proofs can call it.

It is built in two halves, neither of them the kernel's way:

- **The determinant, exactly, in doubles** (`exact/`, `predicates::orient2_terms`).  Each of the
  four differences is two doubles by `two_diff`; each of the eight products of those is two more
  by an exact product, `x = a * b`, `e = a.mul_add(b, -x)`.  Sixteen doubles whose sum is the
  determinant.  The kernel splits its factors (Dekker); Rattle's float library proves the fused
  form, and where both are exact they are the same two doubles.  A product is exact only between
  2^-968 and 2^1000, which is where the range comes from: the proof shows that no difference of
  coordinates in the range, nor its rounding error, is small enough to leave it.
- **The sign of a sum of doubles, in integers** (`signs::sign_of_sum`).  The kernel keeps the sum
  as one of Shewchuk's expansions, whose sign is its last component's; proving that needs his
  theory of nonoverlapping components, which nothing in Rattle's library begins.  Every finite
  double is a whole number below 2^53 of units of 2^(k−1074), so the terms are added by `k` into
  two rows of 2,046 buckets, one for the positive and one for the negative, and one pass up the
  rows carries their difference in base 2.  The sign is the last carry's.  All of it is whole
  numbers, which Rattle's tactics decide.

`orient2` is those two in sequence, and needs no proof of its own: the default tactic closes both
its goals from the halves' contracts.

### In space

`predicates::orient3(a, b, c, d) -> Option<i8>` is the kernel's `util::predicates::orient`, the
same way:

```
ensures sound { (s : ℤ) → result ≡ Some s → specs.SignOf (specs.det3 a b c d) s }
ensures complete {
    specs.Coords3 a → specs.Coords3 b → specs.Coords3 c → specs.Coords3 d → result ≢ None
}
```

`det3 a b c d` is `bx (cy dz − cz dy) + by (cz dx − cx dz) + bz (cx dy − cy dx)` over the
rationals, each of the nine a difference from `a`: the kernel's rows in the kernel's order, so the
sign is the kernel's.  Nothing new is needed below it.  Nine differences are two doubles each; the
determinant is six signed products of three of them; a product of two pairs is eight doubles as
before, and each of the eight times the two doubles of the third factor is four more.  That is
192 doubles whose sum is the determinant, pushed onto a `Vec` by a loop whose invariant is the sum
so far, and `sign_of_sum` reads their sign.

The range is narrower, and the proof says why.  The third multiplication has a product, or a
product's rounding error, as a factor, and an exact product needs that factor to be zero or no
smaller than 2^-484.  With coordinates zero or between 2^-190 and 2^190 in size, a difference and
its error are whole numbers of steps of 2^-242, so a product of two of them, its rounding and its
error are whole numbers of steps of 2^-484: just enough.  2^-191 would not be, and widening the
stated range to 2^200 fails the proof at that step.  `Coords3` is that range; outside it an answer
may still come, and is still right.

### The circle

`predicates::in_circle(a, b, c, d) -> Option<i8>` is the kernel's `util::predicates::in_circle`:
positive when `d` is strictly inside the circle through the counter-clockwise `a`, `b`, `c`, zero
on it, negative outside.

```
ensures sound { (s : ℤ) → result ≡ Some s → specs.SignOf (specs.circle a b c d) s }
ensures complete {
    specs.Coords2 a → specs.Coords2 b → specs.Coords2 c → specs.Coords2 d → result ≢ None
}
```

`circle a b c d` is the kernel's line over the rationals, `la (bx cy − cx by) + lb (cx ay − ax cy)
+ lc (ax by − bx ay)` with every difference taken from `d` and `la = ax² + ay²`.  It has degree
four, and the order of multiplying sets the range.  Three differences and then the fourth would
put a factor on a grid of 2^-726, below what the exact product takes, and hold coordinates to
about 2^±109.  Two and two keeps both factors of the last product on the grid of 2^-484: `la` is
sixteen doubles (two squares, eight each), `bx cy − cx by` sixteen more, and every double of one
times every double of the other is 256 products of two doubles each.  Three such groups are 1,536
doubles whose sum is the determinant, and the range is `orient3`'s: coordinates zero or between
2^-190 and 2^190 in size (`Coords2`).

### The power of a weighted point

`predicates::power(a, b, c, d, e) -> Option<i8>` is the kernel's `util::predicates::power`, the
test a regular (weighted Delaunay) tetrahedralization is built on: 1 when `e` is in conflict with
the positively oriented tetrahedron `abcd` — inside its orthosphere, which for zero weights is
its circumsphere — 0 on it, −1 outside.  A weighted point is `[x, y, z, weight]`.

```
ensures sound { (s : ℤ) → result ≡ Some s → specs.SignOf (specs.conflict a b c d e) s }
ensures complete {
    specs.Coords5 a → specs.Coords5 b → specs.Coords5 c → specs.Coords5 d → specs.Coords5 e
        → result ≢ None
}
```

`conflict` is minus the kernel's `det`, and the specification writes that `det` out as the
kernel does, name for name: the six minors `ab` … `bd` of the x and y columns, the four cofactors
`abc`, `bcd`, `cda`, `dab`, the four lifts `la` … `ld`, and `((ld − wd) abc − (lc − wc) dab) +
((lb − wb) cda − (la − wa) bcd)`, every difference taken from `e`.  The two can be read side by
side.

It has degree five, multiplied three and two.  A cofactor is six products of three differences,
192 doubles; a lift less its weight is three squares and the weight's difference, 26 doubles;
each of the four terms is every double of one times every double of the other.  39,936 doubles
whose sum is the determinant.  The factor on the finest grid is now a part of a triple product,
a whole number of steps of 2^-(3R + 156) for coordinates between 2^-R and 2^R, and the exact
product takes nothing below 2^-484: so `Coords5` is coordinates and weights zero or between
2^-109 and 2^109 in size, about 10^±32.

| crate | code | specification | proof |
|---|---|---|---|
| `exact/` | 107 lines | 58 | 861 |
| `signs/` | 73 | 22 | 467 |
| `predicates/` | 577 | 277 | 1,875 |

No axiom, nothing `proved = False`, nothing left open.  Each of these, tried one at a time, makes
the proved build fail: the operands of `orient2` swapped, the last signs of `sign_of_sum`
exchanged, a term added without its hidden digit, a negation dropped, a wrong factor paired, the
error of a product computed with the wrong sign; and in space a triple given the wrong row, a
triple's negation dropped, a term multiplied twice by the third factor's value and never by its
error, a difference taken the other way round; and for the circle a group given the wrong
factor, a group's negation dropped, the squares multiplied by themselves, a double squared where
two were to be multiplied, a difference taken from the wrong point; and for the power two rows
of a cofactor exchanged, a weight added where it is subtracted, one square put for another, a
minor's columns exchanged, a cofactor multiplied by itself, a difference taken to the wrong
point.

What they cost at `-O3`: about 8 µs a call for `orient2`, 9 µs for `orient3`, 18 µs for
`in_circle` and 190 µs for `power`.  Every call fills and walks the two rows of buckets, and
`power` adds forty thousand doubles into them, where the kernel's filter decides most calls in
a few operations and its expansions the rest in a microsecond or a few.

## In the kernel

The kernel is built by cargo, and a file with contracts is not Rust.  But it is Rust with clauses
added: `extract.py` drops the `requires` and `ensures`, the `#[total]`, the `ghost` imports and
the Rattle tests, and what is left of `exact`, `signs` and `predicates`, line for line, is three
modules of `rust/cad-kernel/src/util/proved/` (526 lines) that rustc compiles as they are.
`extract.py --check` fails when they are not what the sources give; `compare.sh` and CI run it.
`util::proved` names the four predicates, and any caller that wants the proved sign can ask it.

**The kernel's expansions still answer.**  Making the proved predicates the kernel's exact path
was tried and measured (cargo, release): the exact `orient` goes from 0.7 µs to 7.1 µs, the exact
`power` from 5.8 µs to 144 µs, and the regular triangulation of a 40³ lattice, which reaches the
exact path 772,571 times, from 55 µs a point to 1,377 µs, twenty-five times slower.  On wasm,
where the fused step is done in software, it would be worse.  So `util::predicates` is wired the
other way round: its filter, then its expansions, and with debug assertions the sign the
expansions give is held to the proved predicate's wherever that has one (`held`).  The kernel's
and the solver's suites run with debug assertions, so the exact evaluations their tests make are
checked against the proof's answer; a release build pays nothing.  Holding every one was tried
first: both suites passed (1,132 and 3,783 tests), and one test, a triangulation of points on a
sphere and a plane, went from under five seconds to over a minute.  So it is a thread's first 256
exact evaluations and one in 256 after, and each test runs on a thread of its own.

`rust/cad-kernel/tests/proved_predicates.rs` is the gate.  It holds the extracted predicates to
`i128` on integer input, where every product is exact by construction (so rustc's reading of the
code is tested, which the proof does not cover), then the kernel's filtered and exact
evaluations to the proved ones on doubles at and beside degeneracy, and it shows the proved
predicate declining outside its range while the kernel answers.

`predicates/check` asks every case three ways — the filtered predicate, its expansions with no
filter, the proved predicate — and it is one source for two builds.  Under Rattle the kernel's
`util::proved` is the proved crates themselves (`cad_kernel/src/util/proved.rs`), compiled by the
compiler that checked their proofs; under cargo (`reference/`) it is the extracted Rust.  The two
print the same, which `compare.sh` holds (`expected/check.txt`).  At a count of a million, under
cargo: five million triples for `orient2` (any three points; a third nearly on the line of two,
moved by a few doubles; a lattice scaled and shifted off the origin; a lattice scaled by a power
of two, where every step is exact; exponents from −340 to 340), five million quadruples for
`orient3` (a fourth point nearly on the plane of three; exponents from −170 to 170), five million
for `in_circle` (four points nearly on one circle; a smaller lattice, where four on a circle are
common) and 600,000 for `power` (five nearly on one sphere; five weighted to be nearly
orthogonal to one sphere; weighted lattices; wide exponents).  All 15,600,000 agree three ways,
none refused; 371,914 have a determinant of exactly zero, and the filter failed on 4,237,255.

## A chord's sag

The predicates ask whether an answer is right.  This asks whether less would do: the solver
drew a spline as a polyline by halving a span until a chord's middle and quarter points were
within the tolerance of the curve (`curve::tessellate`), and three points are not the chord.
What can be said of all of it?

A span of a polynomial cubic B-spline is a cubic Bézier piece `B` with points `P0 … P3`, and
its chord is `L(u) = (1 − u)P0 + uP3`.  With `F1 = 3P1 − 2P0 − P3` and `F2 = 3P2 − P0 − 2P3`,

```text
B(u) − L(u) = u(1 − u) · ((1 − u) F1 + u F2)
```

and `u(1 − u)` is a quarter at most and the bracket no longer than the longer of `F1` and
`F2`, so the piece is within `tol` of its chord, point for point, wherever `|F1|` and `|F2|`
are at most `4 tol`.  `sag::flat(p0, p1, p2, p3, tol)` decides that, exactly:

```text
ensures exact    { (k : Bool) → result ≡ Some k
                     → (k ≡ true → specs.Net p0 p1 p2 p3 tol) × (specs.Net p0 p1 p2 p3 tol → k ≡ true) }
ensures sound    { result ≡ Some true → specs.Flat p0 p1 p2 p3 tol }
ensures refused  { (k : Bool) → result ≡ Some k → specs.Nonneg tol }
ensures complete { specs.Coords p0 → specs.Coords p1 → specs.Coords p2 → specs.Coords p3
                     → specs.Tol tol → result ≢ None }
```

`Net` is the two inequalities, `|F1|² ≤ 16 tol²` and `|F2|² ≤ 16 tol²`, over the rationals the
doubles are.  `Flat` is what they are for: at every rational `u` from 0 to 1 the squared
distance from the cubic's point to the chord's is at most `tol²`, the cubic written out as its
Bernstein polynomial.  `sound` is `exact` and one lemma (`proofs/Bound.antt`, 71 lines): the
identity above by `ring`, `¼ − u(1 − u) = (u − ½)²`, and
`(1 − u)x² + uy² − ((1 − u)x + uy)² = u(1 − u)(x − y)²`, the last two given to `lin` as
squares.  `exact` is the predicates' way again and simpler: `3b − 2a − c` is kept as the six
doubles `b, b, b, −a, −a, −c` and never added, each square is those six times their negations,
`16 tol²` is `tol` four times, squared, and `signs::sign_of_sum` takes the 248 doubles of
`16 tol² − |F|²`.  Nothing is rounded but products of two of the caller's doubles, so the range
is the exact product's own: coordinates and `tol` zero or between 2^-484 and 2^498 in size,
`tol` not negative, and `None` outside it.

| crate | code | specification | proof |
|---|---|---|---|
| `sag/` | 127 lines | 106 | 470 |

No axiom, nothing `proved = False`, nothing left open.  Each of these, tried one at a time,
makes the proved build fail: the tolerance's side five `tol`s squared, and three; 16 made 15
and 17 in the specification; `F2` taken from the wrong points; one factor of a square wrong;
the answer negated; equality answered false, and a negative sum answered true; a long
`F1` answered true; a negative `tol` let through; a wrong Bernstein coefficient; `Flat`
claimed for `u` up to 2; the chord's ends exchanged.

### The chords it lets a curve be drawn in

`sag/count` is a cargo program over the solver.  It reads every document of `rust/examples`,
solves those that draw a spline, and takes each polynomial spline's spans as Bézier pieces: 20
curves of 36 spans (about a dozen shapes, several drawn in more than one document; 5 rational
splines are left out, and 21 documents that do not parse, link or elaborate alone are not
read).  Each curve is drawn at six scales, from 100 to 100,000 pixels across at the solver's
0.3 of a pixel, and its chords counted seven ways ([`expected/count.txt`](expected/count.txt)):

| chords, all 20 curves | 100 px | 1,000 px | 10,000 px | 100,000 px |
|---|---|---|---|---|
| the solver as it was: halved until three samples pass | 287 | 852 | 2,612 | 8,900 |
| halved until the bound passes | 295 | 865 | 2,613 | 8,906 |
| each span in equal chords, as few as the bound lets | 274 | 835 | 2,610 | 8,231 |
| marched from the left, each chord as long as the bound lets | 210 | 622 | 1,897 | 5,930 |
| the same, by the proved function itself | 210 | 622 | 1,897 | 5,930 |
| **the solver now: marched by the bound and evened** | 210 | 622 | 1,897 | 5,930 |
| marched until three samples fail | 201 | 602 | 1,887 | 5,924 |
| the fewest: marched by the most a chord strays | 201 | 603 | 1,887 | 5,924 |

A stretch of a span is a piece of its own, its four points the cubic's blossom at the
stretch's ends, and "the bound" is `Net` of those.

- **Halving is as tight with samples as with the bound.**  The two counts differ by 3% at
  most, and of the halved chords none strays past the tolerance (the worst reaches it).  On
  a cubic three samples are nearly the whole chord: there is nothing to loosen in the test.
- **The looser polyline is in the search.**  A halved chord is a power of two of its span, so
  it is up to twice as short as it need be.  Marched chords are 27% fewer at every scale but
  the finest, 33% fewer there, and within 0.1 to 4.5% of the fewest.
- **Marching is where a sampled test stops being safe.**  Marched until the three samples fail,
  the chords are as few as can be and 154 of 201, 473 of 602, 544 of 1,887 and 881 of 5,924 of
  them stray past the tolerance, by 8.6% at worst: a search that pushes each chord to the
  edge finds the places three points do not see.  Halving hides this, since it stops well
  short.  A chord the bound passes is within the tolerance wherever it ends, which is what
  lets the search be any search.
- **The proved function upholds what rounded arithmetic marched.**  Marched by the bound in
  doubles to a millionth short of the tolerance, every chord at every scale is passed by the
  proved function at the tolerance (marched to the tolerance itself, 3 of 622 and 349 of 5,930
  are not: they end on the edge, and rounding decides which side).

The proved function is a check on a finished polyline and not the search's own test, as the
proved predicates are a check on the kernel's expansions: asked once of each of the 622 chords
at 1,000 pixels it takes 6.8 ms, 11 µs a chord, and marching by it takes 220 ms, where
marching by the same bound in doubles takes 0.73 ms.

### In the solver

`curve::tessellate` now marches (`rust/gcs-solve/src/curve.rs`, `Bend`;
[curves.md](../../docs/contract/curves.md) has the rule).  A polynomial span's bend is its
second derivative at its two ends, which is all the bound reads, so no point of the curve is
evaluated to place a chord.  Each chord is as long as the bound lets it be, a millionth short
of the tolerance, found as a bracketed root; then the same number of chords are marched again
to the tighter tolerance at which they end where the span does.  Marched once, the last chord
of a span is whatever was left over, a sliver at every knot and on one side of a span that is
the same from both; evened, every chord of a span is bound alike and a symmetric span is drawn
symmetric.  The chords are as many as the plain march's, the row above.  A rational span is no
cubic piece and is halved by its samples, as before.

`sag::flat` is extracted into the kernel beside the predicates (`util::proved::flat`), and two
gates ask it.  In the solver's suite every chord `curve::chords` draws of four shapes at six
scales is passed by it at the tolerance and read at 64 places
(`curve::a_polynomial_splines_chords_are_within_the_tolerance_everywhere`); in the kernel's it
is held to integers, at equality too (`proved_predicates::
a_cubic_the_proved_bound_passes_is_within_its_tolerance_of_its_chord`).  And `sag/count` asks
it of every chord the solver draws of the examples' splines: all 10,056 over the six scales
are passed, and none strays past the tolerance where it is read.

Drawing the 20 curves took 0.46 ms at 1,000 pixels when they were halved and takes 0.69 ms
marched: half as long again for a quarter fewer chords.  At 100 pixels it is twice as long
(0.2 ms and 0.4), at 100,000 the same (4.5 and 4.2).  What is stroked, extruded and meshed
after it is by the chord.

What this does not say.  The theorem is about the cubic whose points are the doubles given;
a stretch's points are computed by rounded arithmetic, so the answer is about a cubic within
rounding of the stretch.  `Flat` is stated at every rational parameter and not at every real
one, which follows by continuity and is not in the proof.  The solver's chords are marched in
doubles: that they are within the tolerance is what the proved function says of each in the
suites, on the shapes and scales those hold, and not a theorem about `tessellate`.  Rational
splines, the kernel's own edges (`mesh::edge_params`, which also bounds a chord's turn and
measures to the chord and not along the parameter) and every surface are as they were.

## The whole kernel through the prover

`whole/sweep.sh` runs the crate's theorem step once per module with `--trial --no-callees --only
MODULE-`; [`whole/sweep.tsv`](whole/sweep.tsv) is every run, with its time and peak memory.  Each
run takes one to five minutes and 10.4 to 13.0 GiB, nearly all of it the crate's contracts, which
every run loads whole.  `swept` (94,000 lines) does not fit even so and is swept as its 55
submodules; `graph` and `recipe` fit on one thread, not on two.

Before any edit for the proof, 8 of the 112 prefixes failed (and the three above were killed).
Five of the eight failed on one pattern, at nine sites: `std::ptr::eq(a,b)` where a closure had
captured the reference it compares.  Rattle proves a pointer made from a local reference and asks
for a proof by hand of any other; its own dialect test that calls `ptr::eq` is built unproved.
Making the pointer outside the closure, one line a site, clears all nine ([`PORT.md`](PORT.md),
section F).

What is left, with no edit tried:

- two closures in `step_check.rs` for which the prover reports its own bug ("the proof generated
  ... doesn't check"); a deeper type limit changes nothing;
- one closure in `swept/degree/isolation/singular.rs` and one in `swept/tube/faces.rs` that
  return something borrowing their environment: "no proof can be generated yet for a call that
  needs a bound between lifetimes which the ... trait doesn't have".

## What the dialect would not take

All 33 compile edits are limits Rattle documents.  By kind:

| limit | sites |
|---|---|
| a constant that depends on a const generic (`Patch::<P>::ANY`) becomes a function | 16 |
| `T: 'static` does not imply `T: Any`: six bounds gain `+ Any` | 6 |
| no unsized `Deref` target or trait argument (`dyn CurveDefinition`, `PartialEq<str>`) | 5 |
| nothing unwinds: `join` cannot fail, and `util::par`'s kept thread pool (raw `dyn` pointers, `catch_unwind`) becomes `std::thread::scope` | 3 |
| every type is dropped at the end of its scope; two fields of a `Box` borrowed at once | 3 |

Only the thread pool is more than mechanical: 93 lines out, 6 in, the same answers in the same
order, threads started for each map where the kernel keeps them.

## What it cost

| | time on this machine (4 cores, 16 GB) |
|---|---|
| Bootstrapping the compiler from source (Rattle releases none) | about 4 hours |
| First proved build: checking Rattle's logic and standard library | about 15 minutes, cached after |
| The twelve modules and the driver, proved | 42 s |
| The whole kernel, unproved, with Bazel | 19 s |
| The whole kernel's proof | does not fit; the sweep in its place is 2 h 35 min of runs |

## Layout

| folder | holds |
|---|---|
| `cad_kernel/` | twelve modules of the kernel's `util`, each file the kernel's own, and `util/proved.rs`, which here is the proved crates |
| `driver/` | a program over them, printing the bits each computes |
| `suite/` | the kernel's own tests of three of them, for Rattle's test runner |
| `whole/` | the whole kernel: its patch, the unproved build, `proved/` asking for the proof, and the sweep |
| `solids/` | nineteen solids through the whole kernel, printing what each measures |
| `exact/` | error-free transformations in plain Rattle, with contracts and proofs; `caller/` calls them from the dialect |
| `signs/` | the exact sign of a sum of doubles, proved; `caller/` likewise |
| `predicates/` | the kernel's four predicates, each proved to be the sign of the real determinant; `check/` holds the kernel's to them, in both builds |
| `sag/` | a cubic piece within a tolerance of its chord, proved at every point; `count/` counts the chords of the solver's splines by it (cargo alone) |
| `extract.py` | writes the four proved crates, their contracts dropped, as the kernel's `util/proved/` |
| `reference/`, `expected/` | the cargo build of the three programs, and what it printed |

## Reproducing

Rattle is bootstrapped from source, which takes hours (its `rattle/README.md`).  With a checkout
whose `rattle/build/rattle` is built, Bazelisk on the path as `bazel`, and `patch`:

```bash
./setup.sh /path/to/rattle
```

```bash
./compare.sh
```

```bash
bazel build //exact/... //signs/... //predicates/... && bazel test //suite:suite_test //signs:signs_test //predicates:predicates_test
```

```bash
bazel-bin/predicates/check/check 1000000
```

```bash
bazel build //sag/... && bazel test //sag:sag_test
```

```bash
cargo run --release --manifest-path sag/count/Cargo.toml -- ../../rust/examples
```

`setup.sh` links the checkout and writes `whole/src` from `rust/cad-kernel/src` and the patch.
`compare.sh` checks the extraction, builds the three programs and holds each one's output to
`expected/`, which `cargo run --release --manifest-path reference/Cargo.toml --bin driver` (or
`solids`, or `check 200000`) printed.  The last command prints `expected/count.txt` as the
examples stood when it was written (`--times` adds what each way of marching took).  The
sweep is `bazel build //whole/proved:cad_kernel`, which fails for memory and leaves the theorem
step's inputs, then `whole/sweep.sh`.

Made against Rattle at `3237c1496` (2026-12-17) and rustc 1.97.0.

## Not done

- No part of the whole kernel beyond `util`'s twelve modules has a theorem.  Splitting the kernel
  into crates the prover can hold (`util`, `geom` and `topo`, the Booleans, `swept`) is the next
  step, and the sweep says which functions would stop it.
- The four closures above are named, not fixed.
- The kernel's exact answers are checked against the proved predicates, not given by them: in a
  release build the expansions answer alone.  What would change that is a proved predicate as
  fast as an expansion, which means proving Shewchuk's expansions themselves.
- That rustc and Rattle read the extracted lines alike is tested, on 3,120,000 cases in both
  builds and against integers in the kernel's suite, and not proved.
- The ranges of `orient3`, `in_circle` and `power` could be wider.  Each is set by the floor the
  exact product asks of a factor, 2^-484, which is safe and not tight; a product proved for
  smaller factors, or one that scales its factors first, would widen them.
- The proved predicates are slow, `power` most of all, because each multiplies its determinant
  out into doubles and never gathers them, as the kernel's expansions do.
- The kernel's own filter is not proved.  Its claim is a bound on rounding error; the float
  library states the relative error of a rounding (`fl_error`, `fl_error_normal`) and has a
  checker of straight-line code against a polynomial (`Tracking`), and neither was tried.
- `sag::flat` is exact where a bound computed in doubles with its rounding accounted for would
  do (the same two tools): the same arithmetic in doubles, unproved, marched these curves seven
  hundred times as fast.
- A stretch's points are not proved to be the stretch's: a `flat` over a piece and two
  parameters, or the blossom proved to within a stated error, would close that.
- `tessellate` itself is not proved, only the bound it marches by: its chords are asked of the
  proved function by the suites.
- The bound is proved for a cubic.  A rational piece, a higher degree and a surface's facet
  need their own.
- `signs` is proved for `x86_64-linux` alone (its first line says so).
- The timings are medians of five on a machine that was not idle.
- The solver and the language (`gcs-solve`, `gcs-core`) were not tried.
