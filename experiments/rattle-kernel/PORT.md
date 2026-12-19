# The whole kernel in Rattle's Rust dialect: every edit

`whole/src` is the kernel's `rust/cad-kernel/src` (166,000 lines, 268 files, edition 2021) with
`whole/whole-kernel.patch` applied (`setup.sh` writes it).  This file lists what the patch changes
and why: each edit is a limit of the dialect that the kernel met.  The twelve modules of `util`
under `cad_kernel/` needed none.

**Totals:** 12 files, 33 edit sites (16 of them one rename and its call sites), 40 lines added and
127 removed, of which 6 and 93 are one rewrite, `util/par.rs`'s thread pool.  Every other edit is
one to three lines.  The patched sources are still ordinary Rust: `cargo check` passes on them, and
the kernel's own suite built by cargo against them passes as it does on the original (1132 passed,
0 failed, 131 ignored, the fast tier).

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

## What the edits change for a Rust caller

- `impl PartialEq<str> for FaceOrigin` is gone (`PartialEq<&str>` and `eq_str` stay).  Nothing in
  the kernel or its tests used it; the solver's crates were not checked.
- `Defined` and `DefinedSurface` deref to `Arc<dyn …>`, no longer to the `dyn` itself, so a
  caller's `&*d` needs one more `*`.
- A worker's panic in `util::par`, `util::bvh` and `nurbs` is raised again as the joining
  thread's own, without the worker's payload.  Under Rattle a panic aborts, so there is none.
- `util::par` starts its threads for each map where the kernel keeps a pool, so many small maps
  cost more.  The answers are the same, in the same order.
