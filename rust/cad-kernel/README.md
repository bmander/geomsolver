# cad-kernel

A boundary-representation (B-rep) solid-modelling kernel in Rust. It builds solids from exact
analytic and NURBS geometry, combines them with Booleans, meshes them to a stated tolerance and
reads and writes STEP. It has no dependencies but its own numerical ground,
[cad-util](../cad-util), and native and WebAssembly builds produce identical bits.

**Status: extracted, not yet shaped for general use.** The kernel was built inside
[geomsolver](https://github.com/bmander/geomsolver), a geometric constraint solver, to make
fabrication-grade STEP and STL for every solid that solver's language defines. There it is the
default for every export, held to Open CASCADE as an oracle. It now stands as its own crate so it can
be measured against other kernels on [brep-bench](https://github.com/bmander/brep-bench) and become
a common kernel others can build on. It lives in geomsolver (`rust/cad-kernel/`), which releases
it to crates.io; what changes in each release is in [CHANGELOG.md](CHANGELOG.md).

## What it does

- **Geometry:** planes, cylinders, cones, spheres, tori, extrusions and revolutions of curves,
  rational and polynomial B-spline curves and surfaces, traced intersection curves, and the image of
  any of them under an affine map (an ellipsoid, an elliptic cylinder, a sheared torus). Surfaces
  are parameterised as STEP and OCCT do, an image as its preimage is, with closed-form inverses and
  signed distances.
- **Topology:** oriented edge uses with p-curves, seams, degenerate poles, and a validity check.
- **Construction:** spheres, ellipsoids, cones (frustums and cylinders too) and tori by their numbers,
  any solid mapped by an invertible affine map (a shear, a stretch along any axes, a mirror),
  prisms (drafted too), revolutions, canals (a ball swept along a helix), and the convex hull of
  points, a plane face for each facet. Profiles are made of lines, arcs and splines.
- **Sewing:** faces built apart (a B-spline sheet, a planar face, any shell's faces) joined into
  a solid where their boundaries are one curve: poles, vertices and edges merged by tolerant
  topology, each shell turned outward and each void inward.
- **Booleans:** union, cut and common. Intersections between analytic surfaces are closed forms
  wherever one exists, and traced otherwise. A meeting the kernel cannot resolve is refused, never
  read as none.
- **Local edits:** faces deleted, the gap closed by the faces round them run on; and faces
  drafted about a neutral plane (planes and cylinders, parted or not), the faces round them run on
  or trimmed to meet them, sides drafted until they close over a top meeting in a ridge.
- **Offsets:** a solid grown or shrunk by a distance, hollowed to a wall (open at some faces,
  inside or out), and a sheet thickened, with rounded or sharp joins, each built exactly as the
  union of its faces' normal sweeps and the tubes and balls between them.
- **Measures:** exact volume (by Green's theorem over each face) and area.
- **Meshing:** a constrained Delaunay mesh refined until it is within a measured sag of the surface.
- **Output:** STEP AP214 with p-curves and seam curves, stating no tighter an uncertainty than
  the file holds, each lump of a body its own solid and a void a `BREP_WITH_VOIDS`'s shell, and
  STL. Every solid the reader reads is written again, each face on its own surface.
- **Input:** a manifold solid read from an AP203, AP214 or AP242 advanced B-rep
  (`exchange::read`), each face on the file's own surface and each edge on its own curve,
  nothing refitted and nothing healed. A file is read correctly or refused naming the entity at
  fault (`Refusal`); its units and stated uncertainty are read, its tolerances measured. A
  solid a mapped item places is read moved; an assembly's product structure is refused, not read
  yet.
- **One error**, `KernelError`, from the innermost refusal to the door: its kind (`NotManifold`,
  `Open`, `Refused`, `Unproved`, `Stopped`, `Failed`), what it says, a witness where there is one
  (a point, a parameter, the box a search could not settle), what it is about (a face, an edge, an
  entity of a file, a node of the recipe) and the phase it stopped in. A caller can act on all of
  it without parsing the message.
- **Determinism:** the elementary functions are the crate's own (its own `fmath`), so the same input
  gives the same bits on every target.

It is clean-room: Open CASCADE's behaviour and conventions were studied, never its code.

## On brep-bench

It passes 168 of the bench's 192 cases, none wrong: primitives, Booleans, sweeps, lofts, NURBS,
offsets, shells and thickened sheets among them. The rest are refusals, each saying what is
missing — fillets and chamfers where three edges meet or a face is consumed, variable-radius
rounds, solid sweeps along general motions, a near-tangent plane, and offsets of
B-spline faces — or cases with no implementation yet. See the live scoreboard at
https://bmander.github.io/brep-bench/.

## Using it

```toml
[dependencies]
cad-kernel = "0.1"
```

Its public surface is what the crate's root names: the items re-exported there, and the root's
namespaces `region` (regions of the plane), `sweeps`, `exchange` (STEP), `space` and `plane`
(vectors). Import from those paths, which stay put when the modules behind them move. The module
tree itself is hidden from the documentation: geomsolver's solver and this crate's own tests reach
through it, and any release may move it. The surface is listed item by item in
[`api.txt`](api.txt), which CI holds equal to the crate, so a release that changes no line of it is
a patch release. Until 1.0 a minor release may break the surface (a patch release never does), so
pin the minor version you build against.

```rust
use cad_kernel::{combined, disc, prism, square, volume, Op};

// a 10 mm block with a 3 mm hole through it
let block = prism(&square([0., 0., 0.], [0., 0., 1.], 5.), 0., 10.)?;
let pin = prism(&disc([0., 0., -1.], [0., 0., 1.], 3.), 0., 12.)?;
let drilled = combined(&block, &pin, Op::Cut, 0.)?;
assert!((volume(&drilled) - (1000. - 90. * std::f64::consts::PI)).abs() < 1e-6);
```

## Its tests

The suite is in the crate, `tests/`: one test binary of some 870 tests (closed forms held to 1e-9,
Booleans in every order, STEP read and written again, the sweeps), with the fixtures it reads. It
needs nothing but the crate and, for the dense linear algebra's reference, `nalgebra` as a
dev-dependency. Run it optimised: a debug build runs the numerics many times slower.

```sh
CARGO_PROFILE_TEST_OPT_LEVEL=2 cargo test
```

`--features slow` adds the tests of ten seconds to minutes, and a test marked `a tool:` reads a
corpus outside the crate.

## Its contract

The rules the kernel is held to are in the crate too, [`contract/`](contract/README.md), a file a
layer: geometry, topology and tolerance, intersection, Booleans, rounds, offsets and local edits,
meshing, STEP written and STEP read. Each rule is a heading that states it and names the tests
that hold it; the suite fails a rule that names none, and a name that is no test.

## What comes next

- A public API designed for strangers beyond the surface decided now: builders beside the typed
  recipe, which is built in memory and never read from text.
- Edge fillets and chamfers, offsets of B-spline faces, and a sweep of any section along any path.
- Assemblies read from a STEP file's product structure.

## Licence

MIT OR Apache-2.0, at your option. The elementary functions in `util::fmath` follow the
FreeBSD/musl algorithms (permissive licences).
