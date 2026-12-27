# Reading a swept solid from outside (#1804)

A measurement, not for merging. It reads mesh vertices of a built sweep against the moving tool, with
its own motion code: nothing here is the kernel's.

* `dump_tumble.rs`: an example for `rust/cad-kernel/examples/`. `MESH=1` prints a header line `R` (the
  sweep's numbers) and a line `Q face x y z` for each mesh vertex.
* `outside_depth.rs`: `rustc -O outside_depth.rs`, then `MESH=1 dump_tumble 51 52 | outside_depth 2e-5`.
  For each solid, the deepest point inside the sweep and the farthest outside it, by face; past the bar
  is marked `WRONG`.

**For another sweep, replace two things**: the tool's signed distance and the motion, both in the
closure `f(x, t)` (here a torus turned about one axis and seen from a frame turning about another). The
least over the roll is taken at 300 instants, each low one refined: more for a faster motion.

Learned here:

* Read mesh **vertices**, not triangles' middles: a middle stands off the surface by the mesh's sag.
* A fine mesh (4e-5) finds narrow flaps. Right solids read within about 1e-6 between edges.
* A volume does not show a flap: ring 51's is 4.9e-3 deep and its volume right to 2e-6.
* A flap lies beside a fold: the cuspidal edges are the quickest place to look.
