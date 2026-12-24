import Std

/- Which cells of the contact index Newton's method leaves at its first
   step from their centre. Everything is projected on the plane across the
   line. The restarts of a cell are read the same way (first.rs), in double
   precision, a patch at either end of the motion with the two unknowns of
   step2 and its own tangents a, b. a, b, w are the first derivatives at the centre times the cell's
   widths, so x, y, z count cells. `solve` gives up where one of them
   passes 5/4. The index compares each numerator below with the
   determinant, so it can leave such a cell out without evaluating it. Its
   numbers are in single precision, for which it allows a margin. A cell
   kept needlessly costs a solve and a cell left out had no root to give. -/
namespace FirstStep
open Lean.Grind
variable {R : Type} [CommRing R]

-- Two unknowns: the step solves r + x a + y b = 0 in the plane. Both
-- numerators are read off without dividing by the determinant.
theorem step2 (ax ay bx yb rx ry x y : R)
    (hx : rx + x*ax + y*bx = 0) (hy : ry + x*ay + y*yb = 0) :
    x*(ax*yb-bx*ay) = -(yb*rx-bx*ry) ∧ y*(ax*yb-bx*ay) = -(ax*ry-ay*rx) := by
  constructor <;> grind

-- Three unknowns: the contact equation v + g·(x,y,z) = 0 is the third row.
-- Its solution is minus the sum of three cross products over the same
-- determinant, the numerators the index and `solve` both form.
theorem step3 (ax bx wx ay yb wy gx gy gz rx ry v x y z : R)
    (hx : rx + x*ax + y*bx + z*wx = 0) (hy : ry + x*ay + y*yb + z*wy = 0)
    (hv : v + x*gx + y*gy + z*gz = 0) :
    x*(ax*(yb*gz-wy*gy) + bx*(wy*gx-ay*gz) + wx*(ay*gy-yb*gx)) =
      -((yb*gz-wy*gy)*rx + (gy*wx-gz*bx)*ry + (bx*wy-wx*yb)*v) := by
  have x' : rx = -(x*ax + y*bx + z*wx) := by grind
  have y' : ry = -(x*ay + y*yb + z*wy) := by grind
  have v' : v = -(x*gx + y*gy + z*gz) := by grind
  rw [x',y',v']
  grind
end FirstStep
