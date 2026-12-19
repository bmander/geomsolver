# cad-kernel in Rattle: a spike

[`rust/cad-kernel`](../../rust/cad-kernel) built by [Rattle](https://github.com/anthropics/rattle),
a Rust-like language whose compiler proves what it compiles, down to the executable's bytes.  A
proof of concept: how much of the kernel Rattle takes as it stands, what a proof of it costs, and
whether the result computes what the Rust build computes.

Rattle reads `.rs` files as a dialect of Rust and proves them memory-safe with no contract and no
hand-written proof.  That is what the spike asks of the kernel.  Three small crates go further,
in plain Rattle with contracts that say what the functions compute: `exact/`, `signs/` and
`predicates/`, which together are the kernel's four exact predicates — `orient2`, `orient` in
space, `in_circle` and `power` — each proved to return the sign of the real determinant.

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
| The exact predicates | All four of the kernel's, as `predicates::orient2`, `orient3`, `in_circle` and `power`: each **proved to return the sign of the real determinant**, or `None` outside a stated range; never a wrong sign.  Against the kernel's own on 5,000,000 cases each (600,000 for `power`), 4,237,364 of which sent the kernel to its exact path: no difference, none refused. |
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

`predicates/check` runs the proved predicates beside the kernel's from the Rust dialect, the
kernel's being the twelve modules of `cad_kernel/`.  On a million triples of each of five families
(any three points; a third nearly on the line of two, moved by a few doubles; a lattice scaled and
shifted off the origin; a lattice scaled by a power of two, where every step is exact; exponents
from −340 to 340) the two agree on every one, 42,265 of them exactly on a line.  The kernel left
its filter 1,130,530 times, so its expansions were held to the proved answer that often.  In space
the same five (a fourth point nearly on the plane of three; exponents from −170 to 170): a million
quadruples of each, every one agreed, 46,628 exactly coplanar, and the kernel left its filter
1,538,762 times.  For the circle the same five again (four points nearly on one circle; a
smaller lattice, where four points on a circle are common): a million quadruples of each, every
one agreed, 275,939 of them with a determinant of exactly zero, and the kernel left its filter
1,339,675 times.  For `power`, six families of five weighted points at a tenth of the count
(any five; five nearly on one sphere; five weighted to be nearly orthogonal to one sphere; a
weighted lattice shifted, and scaled by a power of two; wide exponents): 600,000 in all, every
one agreed, 7,082 exactly zero, and the kernel left its filter 228,397 times.

What it costs at `-O3`: about 8 µs a call for `orient2`, 9 µs for `orient3`, 18 µs for
`in_circle` and 190 µs for `power` (five million of each of the first three in 42 s, 46 s and
92 s, and the 600,000 in 113 s, the kernel's call included).  Every call fills and walks the two
rows of buckets, and `power` adds forty thousand doubles into them, where the kernel's filter
decides most calls in a few operations.  They are a last resort and an oracle, not a
replacement: the use is the kernel's filter in front and these behind it, or these beside the
kernel's in its tests.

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
| `cad_kernel/` | twelve modules of the kernel's `util`, each file the kernel's own |
| `driver/` | a program over them, printing the bits each computes |
| `suite/` | the kernel's own tests of three of them, for Rattle's test runner |
| `whole/` | the whole kernel: its patch, the unproved build, `proved/` asking for the proof, and the sweep |
| `solids/` | nineteen solids through the whole kernel, printing what each measures |
| `exact/` | error-free transformations in plain Rattle, with contracts and proofs; `caller/` calls them from the dialect |
| `signs/` | the exact sign of a sum of doubles, proved; `caller/` likewise |
| `predicates/` | the kernel's four predicates, each proved to be the sign of the real determinant; `check/` holds the kernel's to them |
| `reference/`, `expected/` | the cargo build of both programs, and what it printed |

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

`setup.sh` links the checkout and writes `whole/src` from `rust/cad-kernel/src` and the patch.
`compare.sh` builds both programs and holds each one's output to `expected/`, which
`cargo run --release --manifest-path reference/Cargo.toml --bin driver` (or `solids`) printed.  The
sweep is `bazel build //whole/proved:cad_kernel`, which fails for memory and leaves the theorem
step's inputs, then `whole/sweep.sh`.

Made against Rattle at `3237c1496` (2026-12-17) and rustc 1.97.0.

## Not done

- No part of the whole kernel beyond `util`'s twelve modules has a theorem.  Splitting the kernel
  into crates the prover can hold (`util`, `geom` and `topo`, the Booleans, `swept`) is the next
  step, and the sweep says which functions would stop it.
- The four closures above are named, not fixed.
- The proved predicates are not wired into the kernel: they stand beside it, as its oracle.
- The ranges of `orient3`, `in_circle` and `power` could be wider.  Each is set by the floor the
  exact product asks of a factor, 2^-484, which is safe and not tight; a product proved for
  smaller factors, or one that scales its factors first, would widen them.
- The proved predicates are slow, `power` most of all, because each multiplies its determinant
  out into doubles and never gathers them, as the kernel's expansions do.
- The kernel's own filter is not proved.  Its claim is a bound on rounding error, which needs
  lemmas on relative error that the float library does not state.
- A file with contracts is not Rust, so cargo cannot build these crates.  Whether Rattle can write
  the same code without its clauses was not looked into.
- `signs` is proved for `x86_64-linux` alone (its first line says so).
- The timings are medians of five on a machine that was not idle.
- The solver and the language (`gcs-solve`, `gcs-core`) were not tried.
