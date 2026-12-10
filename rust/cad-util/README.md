# cad-util

The numerical ground of [cad-kernel](https://crates.io/crates/cad-kernel), a B-rep solid-modelling
kernel, and of [geomsolver](https://github.com/bmander/geomsolver)'s geometric constraint solver:

- elementary functions (`fmath`) that give the same bits on every target, native and WebAssembly;
- vectors and boxes, intervals, certified roots, quadrature, exact expansions and the filtered
  predicates over them;
- dense linear algebra of its own — pivoted QR, complete orthogonal decomposition, SVD, LU,
  symmetric eigenvalues — with no LAPACK or BLAS;
- the cubic B-spline basis (Cox–de Boor over jets, clamped knots, global interpolation);
- a JSON reader and writer, a seeded generator, a clock, a thread pool, and the context a caller
  passes in;
- the one error the kernel refuses by.

It has no dependencies. It was the kernel's `util` module and is its own crate so that the
constraint solver can be built on it without the kernel.

**Status: the kernel's and the solver's ground, not a general-purpose library.** Its modules are
the paths those crates reach it by; a release may move them. It is released from geomsolver
(`rust/cad-util/`) with the kernel.

## Licence

MIT OR Apache-2.0, at your option.
