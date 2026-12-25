import Std

/- Surgery of a pair of inverse folds. The sign sequence, uniqueness of
   the nonlinear continuation and visibility are geometric hypotheses.
   No rounding or global coverage conclusion follows from these lemmas. -/
namespace BranchSurgery
open Lean.Grind
variable {R : Type} [CommRing R]

-- Intersect p + r*v = q + s*w in a regular chart. Use homogeneous
-- coordinates to avoid division until after the open-segment tests.
theorem crossSeed (px py qx qy vx vy wx wy : R) :
    let d := vx*wy-vy*wx
    let r := (qx-px)*wy-(qy-py)*wx
    let s := (qx-px)*vy-(qy-py)*vx
    d*px+r*vx=d*qx+s*wx ∧ d*py+r*vy=d*qy+s*wy := by
  dsimp
  constructor <;> grind

-- The first half of the cut travels from the repeated image to the
-- seam. Its two lifts traverse the same edge with opposite incidence.
-- The second half on the continuation sheet replaces the removed seam.
-- a0,a1 are the two surviving AB pieces, c0,c1 the BC pieces,
-- h the self edge and j the continuation edge. Edge weights are
-- arbitrary, so this also applies one edge indicator at a time.
theorem pairCancellation (a0 a1 c0 c1 h j : R) :
    (a0+a1) + (c0-h-a0) + (j+c1-a1+h) - (c0+j+c1) = 0 := by grind

-- A knot pinch adds opposite uses on B. In the two charts p and q
-- are distinct visits, but their image is one shared topological vertex.
theorem knotBoundary (start p q tip finish : R) :
    (p-start) + (tip-p) + (q-tip) + (finish-q) = finish-start := by grind

-- A moving torus point is centre + R*radial + r*normal.
-- The minor-radius term in its angular velocity has no normal
-- component, even at the angular cut.
theorem torusSpeed (x y z u v w a b c r : R) :
    (a+r*(y*w-z*v))*u + (b+r*(z*u-x*w))*v + (c+r*(x*v-y*u))*w =
      a*u+b*v+c*w := by grind

-- At the triple vertex an incoming and outgoing trim on A cancel,
-- while B gets two disks. At the seam event the new edge replaces
-- the returning edge. At the rank loss it joins the surviving seam.
theorem splitBoundary (x y p q s t : R) :
    ((s-x) + (p-s) + (x-p) = 0) ∧
    ((q-s) + (y-q) + (p-y) + (s-p) = 0) ∧
    ((s-x)+(q-s)+(t-q) = t-x) := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A cut along the last positive sheet can be parameterized by the
-- transverse coordinate all the way up to the rank-loss endpoint.
theorem sectionOrder (x y u v : R) (xy : x < y) (uv : u < v) :
    (1-u)*x+u*y < (1-v)*x+v*y := by
  have h := OrderedRing.mul_pos (show 0 < v-u by grind) (show 0 < y-x by grind)
  grind
-- Fixing the v separation prevents the Newton solve from returning
-- the diagonal at every nonterminal section, for either orientation.
theorem offDiagonal (x y a b s : R) (distinct : x ≠ y) (positive : 0 < s)
    (sectionEq : a-b=s*(x-y)) : a ≠ b := by
  by_cases h : x > y
  · have := OrderedRing.mul_pos positive (show 0 < x-y by grind)
    grind
  · have := OrderedRing.mul_pos positive (show 0 < y-x by grind)
    grind
end BranchSurgery
