# The nearest-point census (not for merging)

Every solid the kernel's fast suite checks is read: up to so many of each kind of surface and curve a
test, 160 points a surface, on it, near it and away from it, each nearest-point query against a dense
scan refined to the foot. From `rust/`:

    sh census/run.sh DIR        # 12 minutes and a build; the tables are in DIR/table.md

To read another head: `git merge <head>` into this branch, and run it. Three gates of the suite fail
because of this module (it reads the environment, holds statics and stands in no layer).

* **feet**: points asked. **off > x**: answers farther from the point than the scan's best by more
  than x of the surface's (or edge's) size. **scan worse**: answers nearer than the scan's.
* `Surface::inverse` and `Curve::inverse` are asked of the whole surface or curve, `Located::*` of a
  face's or an edge's. `inverse_near` starts beside the foot, and promises no more than the foot there.
* A kind with no miss has none among these points; that is not a proof.
