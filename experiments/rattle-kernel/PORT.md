# The whole kernel in Rattle's Rust dialect: every edit

`whole/src` is the kernel's `rust/cad-kernel/src` (166,000 lines, 268 files, edition 2021) with
`whole/whole-kernel.patch` applied (`setup.sh` writes it).  This file lists what the patch changes
and why: each edit is a limit of the dialect that the kernel met.  The twelve modules of `util`
under `cad_kernel/` needed none.

One file is not edited but exchanged, in `cad_kernel/` and in `whole/src` alike, and is no limit
of the dialect: `util/proved.rs`.  In the kernel it is the proved predicates extracted to Rust
(`extract.py`); here it re-exports the proved crates themselves, so that what the kernel's
predicates are held to in a Rattle build is the code whose proofs were checked.  `setup.sh` makes the exchange; the patch does not carry it.

**Totals:** 17 files, 42 edit sites (16 of them one rename and its call sites), 56 lines added and
135 removed, of which 6 and 93 are one rewrite, `util/par.rs`'s thread pool.  Every other edit is
one to three lines.  Sections A to E (33 sites) are what the kernel needed to *compile and run*;
section F (9 sites) is what its generated proofs needed on top.  The patched sources are still
ordinary Rust: `cargo check` passes on them, and the kernel's own suite built by cargo against
them passes as it does on the original (1132 passed, 0 failed, 131 ignored, the fast tier).

"README" below is Rattle's `rattle/tests/dialect/README.md`, "REFERENCE" its
`rattle/docs/REFERENCE.md`.  Line numbers are the patched files'.

## By kind of limit

| Kind of limit | Edit sites | Lines touched |
|---|---|---|
| A. A constant that depends on a const generic | 1 definition + 15 call sites | 16 |
| B. `T: 'static` does not imply `T: Any` | 6 bounds | 6 |
| C. Things with no size (`dyn` as a `Deref` target; `str` as a trait's argument) | 3 (+2 consequences) | 9 |
| D. Nothing unwinds (`join` returns `Result<T, Infallible>`; a pool built on `catch_unwind` and raw `dyn` pointers) | 3 | 2 + the pool (+6 −93) |
| E. Borrow checker: every type is dropped at the end of its scope; two fields of a `Box` | 3 | 4 |
| F. For the proof only: a pointer made from a reference that a closure captured, or that an indexing reaches | 9 | 16 |

## A. A constant that depends on a generic parameter (16 sites, mechanical)

README, Limits: "A constant that depends on a generic parameter, unless it only forwards one ...
`const ZERO: Self` in a generic impl ... ha[s] to be functions."

| file:line | message | change | kind |
|---|---|---|---|
| `enclose.rs:75` | constant depends on a generic parameter (`impl<const P: usize> Patch<P> { const ANY: Patch<P> }`) | `const ANY: Patch<P> = …` → `fn any() -> Patch<P> { … }` (same body) | mechanical |
| `enclose.rs:775, 984, 1022, 1023, 1201, 1203, 1226, 1250, 1349, 1479, 1507, 1525, 1559`; `chained.rs:73`; `swept/envelope/native.rs:121` | (consequence) | `Patch::ANY` → `Patch::any()` (15 uses) | mechanical |

## B. Some `TypeId`s: `T: 'static` does not imply `T: Any` (6 sites, mechanical)

README, Limits: "Some `TypeId`s. `T: 'static` doesn't imply `T: Any`". The definition traits
`CurveDefinition` and `SurfaceDefinition` are `'static`, which in Rust makes every implementor
`Any`; Rattle wants the bound written. Every caller names a concrete type, so the bound did not
spread past `geom/defined.rs`.

| file:line | message | change | kind |
|---|---|---|---|
| `geom/defined.rs:114` | `D` doesn't implement `Any`, since `D` doesn't implement `Spelled` (`downcast_ref::<D>()`) | `Defined::of<D: CurveDefinition>` → `<D: CurveDefinition+Any>` | mechanical |
| `geom/defined.rs:222` | same | `DefinedSurface::of<D: SurfaceDefinition+Any>` | mechanical |
| `geom/defined.rs:224` | same (`Arc::downcast::<D>()`) | `DefinedSurface::shared<D: SurfaceDefinition+Any>` | mechanical |
| `geom/defined.rs:137` | same (consequence: calls `of::<D>`) | `Curve::defined<D: CurveDefinition+Any>` | mechanical |
| `geom/defined.rs:243` | same (consequence) | `Surface::defined<D: SurfaceDefinition+Any>` | mechanical |
| `geom/defined.rs:245` | same (consequence) | `Surface::defined_shared<D: SurfaceDefinition+Any>` | mechanical |

## C. What has no size (3 sites + 2 consequences)

README, "What has no size": "`str`, `[T]` and `dyn A` aren't types here either"; Limits: "An impl
of a trait for `dyn A`, and `str`, a slice or a `dyn` as the argument of a trait such as
`PartialEq`. Write them for a reference or a `Box`."

| file:line | message | change | kind |
|---|---|---|---|
| `geom/defined.rs:118-119` | this has no size (`type Target = dyn CurveDefinition`) | `Deref for Defined`: `Target = Arc<dyn CurveDefinition>`, `deref` returns `&self.0` (one more deref step to reach the `dyn`; method calls still auto-deref through the `Arc`) | mechanical, changes a public `Deref` target |
| `geom/defined.rs:228-229` | same, `DefinedSurface` | `Target = Arc<dyn SurfaceDefinition>` | same |
| `jets.rs:275`, `jets.rs:321` | (consequence) `ArcDyn<…>` doesn't implement `CurveDefinition` / `SurfaceDefinition` | `&**d` → `&***d` | mechanical |
| `topo/provenance.rs:92` | not supported yet: `str`, a slice or a `dyn` as an argument of this trait | removed `impl PartialEq<str> for FaceOrigin` (`impl PartialEq<&str>` and `eq_str` remain; nothing in the crate or its tests used the `str` impl) | removes a public impl |

## D. Nothing unwinds (3 sites)

REFERENCE §"Panics": "Nothing unwinds, no destructor runs, and the process dies". So Rattle's
`JoinHandle::join`/`ScopedJoinHandle::join` return `Result<T, Infallible>` (`library/std/src/
lang/rust/thread.rt`: "It is always `Ok`, since a panic aborts"), and there is no payload to resume.

| file:line | message | change | kind |
|---|---|---|---|
| `nurbs.rs:1975` | `Box<dyn Any + Spelled + Drop + Send>` doesn't implement `FromSized<Infallible>` (`h.join().unwrap_or_else(\|e\| std::panic::resume_unwind(e))`) | `h.join().unwrap()` | mechanical; under Rust a worker's panic is re-raised with `unwrap`'s payload instead of the worker's own (its message is still printed by the worker's hook) |
| `util/bvh.rs:78` | same | `other.join().unwrap();` | same |
| `util/par.rs:109-130` | (earlier session) the kept pool held jobs as `*const (dyn Fn() + Sync)`, `transmute`d a `&dyn Fn` to `'static`, and resumed `catch_unwind` payloads | `mod pool`'s kept thread pool (queue, condvars, `Job`/`Offered`, `work`) replaced by `std::thread::scope` spawning `helpers` threads per map; `Worker` kept unchanged; `run`'s signature unchanged | **structural** (the one sanctioned simplification). Same results (the map's answers are sorted by index); threads are started per map instead of kept, so slower on many small maps; a helper's panic surfaces as the scope's panic rather than the original payload |

## E. Borrow checking (3 sites)

| file:line | message | limit | change | kind |
|---|---|---|---|---|
| `swept/tube.rs:960` | this is moved while it is borrowed (`holes` returned while `Depth {…, holes:&holes}` and `trace::Saved::new(&field)` are live) | README, Settings: `implicit_drop` — every type is dropped, so the end-of-scope drop of `field`/`saved` is a use after the move (Rust's NLL knows they have no drop glue) | `drop(saved); drop(field);` before `Ok((pieces,search,holes))` (a single `drop((traced,saved,field))` was refused too: moving `field` while `saved` borrows it; the closure `traced` needed no drop) | mechanical |
| `swept/degree/isolation/vertex.rs:495` | this is borrowed while it is mutably borrowed (`c.vertex` read inside `for … in c.ends.iter_mut()`) | README, Limits: "Some borrows of two fields of a `Box` … `let value = &mut *boxed;` avoids these" (`c: &mut Box<VertexTransition>`) | `let c = &mut **c;` after the `let … else` | mechanical |
| `swept/degree/isolation/selection.rs:880` (in a `#[cfg(test)]` module, so only a build that keeps tests meets it) | this is borrowed while it is mutably borrowed (`c.lower[c.first]…generator = …`) | the same limit, two fields of a `Box` | `let first = c.first;` before the assignment | mechanical |

## F. For the proof only: where a raw pointer is made (9 sites, mechanical)

The unproved build accepts all of these as written.  The theorem step does not: making a raw
pointer is a statement Rattle proves by rule only in the plain case, a local reference turned into
a pointer.  The kernel compares faces, edges and curves by address in thirteen places with
`std::ptr::eq(a,b)`, whose arguments are references coerced to pointers at the call; nine of them
coerce a reference that the closure *captured* (`|f| std::ptr::eq(f,face)`), which reads the
pointer's place through the closure's own environment, and one of those through an indexing as
well (`m.faces[k]`).  For each the prover says "no rule proves this statement: this makes or
follows a raw pointer ... prove it by hand" and leaves the closure's goal unanswered.  Rattle's own
dialect test that calls `ptr::eq` (`rattle/tests/dialect/tree_model`) is built `proved = False`.

The edit makes the pointer once, outside the closure, from a local reference; the closure then
captures a pointer and compares it.  The comparison is the same one.

| file:line | change |
|---|---|
| `trajectory.rs:870` | `let node: *const Trajectory = node;` before the `find` |
| `boolean.rs:2290` | `{ let at = ec as *const _; !stretches.iter().any(\|&(x,t)\| std::ptr::eq(x,at) && t == e.t) }` |
| `fillet.rs:1137` | `let at = face as *const _;` before the `match`, `std::ptr::eq(f,at)` in it |
| `fillet.rs:4293` | `let face = m.faces[k]; let face = face as *const _;` (the pointer made from the indexing itself, `m.faces[k] as *const _`, was refused too) |
| `swept/general.rs:434` | `let at = e as *const _;` before the `let … else` |
| `swept/trim.rs:759, 856, 891` | `let at = f as *const _;` before the line that compares |
| `swept/trim.rs:1050` | `\|f\| { let at = f as *const _; boxed.is_some_and(…std::ptr::eq(g,at)…) }` |

With these, each of the five modules passes the prover's trial run (`whole/sweep.tsv`); before
them each failed on exactly these closures.

## What is left unproved after every edit

Four functions, all closures, in three modules.  None was edited: each wants a restructuring or a
proof by hand, and the spike stops at naming them.

| function | what the prover says | tried |
|---|---|---|
| `step_check.rs:609`, the closure `spline` of `swept_curve` | "compiler bug: the proof generated for `step_check-swept_curve-closure-14-Fn-call` doesn't check, unless it needs a larger `--max-type-depth`" | `--max-type-depth 256` (the default is 128): the same error |
| `step_check.rs:657`, the closure `elementary` of `surface_matches` | the same, for `…-closure-7-Fn-call` | the same |
| `swept/degree/isolation/singular.rs:440`, the closure `ends` of `Frame::boundaries` | "no proof can be generated yet for a call that needs a bound between lifetimes which the function's trait doesn't have; write the bound in the trait" (it returns an iterator that borrows `self`) | nothing |
| `swept/tube/faces.rs:1968`, a closure of `sheet_net` calling `tube.net_row(side,t)` | the same, "which the caller's trait doesn't have" (`net_row` returns `impl Fn(f64) -> Option<V> + '_`) | nothing |

## What the edits change for a Rust caller

- `impl PartialEq<str> for FaceOrigin` is gone (`PartialEq<&str>` and `eq_str` stay).  Nothing in
  the kernel or its tests used it; the solver's crates were not checked.
- `Defined` and `DefinedSurface` deref to `Arc<dyn …>`, no longer to the `dyn` itself, so a
  caller's `&*d` needs one more `*`.
- A worker's panic in `util::par`, `util::bvh` and `nurbs` is raised again as the joining
  thread's own, without the worker's payload.  Under Rattle a panic aborts, so there is none.
- `util::par` starts its threads for each map where the kernel keeps a pool, so many small maps
  cost more.  The answers are the same, in the same order.
