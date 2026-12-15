import Std

/- A minimal whole-edge contact for a relative tumble.

   Relative to the vertical source axis, let (X,Y) be the coordinates
   of a point on the horizontal tool face. The source rotates about Z
   by θ. The observer rotates about X at unit rate with horizontal
   offset B in Y. The source rotation contributes no vertical velocity.
   In the source frame, the vertical component of relative velocity is
       B - X sin θ - Y cos θ.
   This file starts at this scalar equation. It assumes the half-angle
   identities and proves what happens when B=Y, including θ=0. -/
namespace AlignedContact
open Lean.Grind
variable {R : Type} [CommRing R]

def contact (x y b sn cs : R) := b - x * sn - y * cs

theorem factor (x y b sn cs h c : R)
    (sinHalf : sn = 2*h*c) (cosHalf : cs = 1-2*h*h) :
    contact x y b sn cs = (b-y) - 2*h*(x*c-y*h) := by
  unfold contact
  grind

-- At θ=0, the entire edge Y=B is in contact independently of X.
theorem aligned (x y : R) : contact x y y 0 1 = 0 := by
  unfold contact
  grind

-- Away from sin(θ/2)=0 the remaining contact is affine along the
-- edge. No isolated contact in X at a fixed nonzero θ is lost.
theorem offEvent (x y sn cs h c inv : R)
    (sinHalf : sn = 2*h*c) (cosHalf : cs = 1-2*h*h)
    (away : inv*(2*h) = 1) :
    contact x y y sn cs = 0 ↔ x*c-y*h = 0 := by
  rw [factor x y y sn cs h c sinHalf cosHalf]
  constructor <;> intro <;> grind

-- Two endpoint values classify a whole ruling. In particular, a
-- zero at both ends is a single whole-edge event, regardless of how
-- a numerical search along the ruling would subdivide it.
theorem contactAlong (x₀ x₁ y b sn cs u : R) :
    contact ((1-u)*x₀+u*x₁) y b sn cs =
    (1-u)*contact x₀ y b sn cs + u*contact x₁ y b sn cs := by
  unfold contact
  grind

theorem wholeEdge (x₀ x₁ y b sn cs : R) :
    (∀ u : R, contact ((1-u)*x₀+u*x₁) y b sn cs = 0) ↔
    contact x₀ y b sn cs = 0 ∧ contact x₁ y b sn cs = 0 := by
  constructor
  · intro all
    have first := all 0
    have last := all 1
    rw [contactAlong] at first last
    grind
  · rintro ⟨first, last⟩ u
    rw [contactAlong, first, last]
    grind

-- For any straight tool edge, write the normal velocity as A + u B.
-- At a whole-edge event A = B = 0. If the coefficients at a nearby
-- time differ from their linearizations by h² times bounded errors,
-- remove the common factor h before isolating a point on the edge.
theorem divided (h a b e f u inv : R) (away : inv*h = 1) :
    (h*a+h*h*e) + u*(h*b+h*h*f) = 0 ↔ a+u*b+h*(e+u*f) = 0 := by
  have eq : (h*a+h*h*e) + u*(h*b+h*h*f) = h*(a+u*b+h*(e+u*f)) := by grind
  rw [eq]
  constructor <;> intro <;> grind

-- A plane at an end pose already meets a fan along its end rim.
-- At any second meeting a nonzero time h away, its normal speed
-- must equal -h times the second-order remainder coefficient.
-- Thus a branch with bounded remainder can reach the rim only at
-- zero normal speed. The expansion itself is a hypothesis.
theorem leavingRim (h speed err inv : R) (away : inv*h = 1)
    (meeting : h*speed+h*h*err = 0) : speed = -h*err := by
  grind

-- A nonconstant first variation can leave at most one limiting root.
-- Reversing the side changes signs without moving the root.
theorem limitingRoot (a b u inv : R) (unit : inv*b = 1) :
    a+u*b = 0 ↔ u = -a*inv := by
  constructor <;> intro <;> grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A strict lower bound at both ends rules out an interior root.
-- Apply this to either sign of the first variation.
theorem sameSide (a b u m : R) (lo : 0 ≤ u) (hi : u ≤ 1)
    (start : m ≤ a) (finish : m ≤ a+b) : m ≤ a+u*b := by
  have := OrderedRing.mul_le_mul_of_nonneg_left start (show 0 ≤ 1-u by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left finish lo
  grind

end AlignedContact
