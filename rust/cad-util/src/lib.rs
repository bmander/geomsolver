//! **The numerical ground of geomsolver's kernel and solver**: what the B-rep kernel (`cad-kernel`)
//! and the constraint solver are computed with — the elementary functions the same bits on every
//! target, vectors and boxes, intervals, roots, dense linear algebra, quadrature, exact expansions
//! and the filtered predicates over them, the cubic B-spline basis, a JSON reader and writer, a
//! seeded generator, a clock, the thread pool and the context a caller passes in, and the one
//! error every layer above refuses by.
//!
//! It was the kernel's `util` module and is its own crate so that a solver can be built on it
//! without the kernel; the kernel re-exports it as `util` and `error`.  Like the kernel, it depends
//! on nothing, reads no environment, and only here is a `static` or a thread-local kept (the
//! context, the meter, the warm starts, the pool's thread marks).  **Its modules are the door the
//! kernel and the solver reach it by, not a stable surface**: a release may move them, and items
//! marked `#[doc(hidden)]` are the kernel's alone.
//!
//! **The hot modules are `#[inline]` throughout** (`fmath`, `space`, `interval`, `expansion`,
//! `predicates`): a function of another crate is inlined only where it is marked so, or under
//! LTO, and the suites build without LTO (`[profile.test]`).  Unmarked, the kernel's sweeps ran
//! their elementary functions as calls and a tumbling torus's test took twice as long; marked, the
//! kernel's whole suite is within 2% of what it was when this was its module.  Inlining changes
//! no bit of an answer.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity)]
pub mod bvh;
pub mod bypass;
pub mod clock;
pub mod context;
pub mod cubic;
pub mod error;
pub mod expansion;
pub mod fmath;
pub mod interval;
pub mod isolate;
pub mod json;
pub mod kept;
pub mod linalg;
pub mod meter;
pub mod part;
pub mod par;
pub mod predicates;
pub mod quadrature;
pub mod rng;
pub mod roots;
pub mod space;
pub mod union_find;
pub mod warm;
