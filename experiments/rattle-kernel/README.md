# cad-kernel in Rattle: a spike

[`rust/cad-kernel`](../../rust/cad-kernel) built by [Rattle](https://github.com/anthropics/rattle),
a Rust-like language whose compiler proves what it compiles, down to the executable's bytes.  A
proof of concept: how much of the kernel Rattle takes as it stands, what a proof of it costs, and
whether the result computes what the Rust build computes.

Rattle reads `.rs` files as a dialect of Rust and proves them memory-safe with no contract and no
hand-written proof.  That is what the spike asks of the kernel.  One small piece, `exact/`, goes
further: plain Rattle with contracts that say what the functions compute.

## What was found

| | result |
|---|---|
| The numerical ground: twelve modules of `util` (3,500 lines) | Compile with **no edit**.  **Proved** by an ordinary Bazel build, no hand-written proof.  A driver over them prints what cargo's prints, bit for bit. |
| Their tests | The kernel's own tests of `fmath`, `space` and `interval`, 24 of them, copied as they are: **all pass** in Rattle's test runner, in a proved build. |
| The whole kernel (166,000 lines, 268 files) | Compiles with **33 edit sites** in 12 files, all but one of them one to three lines ([`PORT.md`](PORT.md)).  The result is still Rust, and the kernel's suite passes on it under cargo as before. |
| What it computes | Nineteen solids — primitives, Booleans, a grown and a shelled body — each checked, measured, meshed, written as STEP and read back: every line **the same as cargo's, bit for bit**, in a dev build and at `-O3`. |
| The whole kernel's proof, as one crate | **Not obtained.**  On a 16 GB machine the theorem step is killed for memory, at about 12.5 GiB resident, on twelve threads, four and one.  Rattle's reference also says a crate of 3,000 generated functions takes over half the checker's step limit, and the kernel has some 6,900 functions, its closures not counted: a proved kernel is several crates. |
| The whole kernel's proof, a module at a time | The same step in its trial mode, narrowed to one module: with **9 more edit sites** every function's generated proof checks except **four closures** in three modules.  A trial writes no theorem, so this measures how far the prover gets, and proves nothing. |
| A piece verified for what it computes | `exact/`: the kernel's `two_sum`, `two_diff`, `fast_two_sum` and a `grow`, proved exact — `x + e` is `a + b` in the reals — in 64 lines of code, 38 of specification and 499 of proof. |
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
- `//whole:cad_kernel` and `//solids`: nothing.  They are built `proved = False`.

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
bazel build //exact/... && bazel test //suite:suite_test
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
- `exact/` is not wired into the kernel.  A dialect crate can call its checked entry
  (`two_sum_checked`, which tests the bound at run time); a direct call to `two_sum` from the
  dialect is refused, since nothing there can prove the bound.
- The timings are medians of five on a machine that was not idle.
- The solver and the language (`gcs-solve`, `gcs-core`) were not tried.
