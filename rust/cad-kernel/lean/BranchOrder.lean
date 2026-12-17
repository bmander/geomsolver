import Std

/- Two visits on an envelope can coalesce on the source coedge.
   Use a signed time difference, and inspect the rank of the edge
   sheet on the contact curve before deciding how the arcs continue. -/
namespace BranchOrder
open Lean.Grind
variable {R : Type} [CommRing R]
abbrev V (R : Type) := R × R × R
def lin (u v : V R) (a b : R) : V R :=
  (a*u.1+b*v.1,a*u.2.1+b*v.2.1,a*u.2.2+b*v.2.2)
def cross (u v : V R) : V R :=
  (u.2.1*v.2.2-u.2.2*v.2.1,u.2.2*v.1-u.1*v.2.2,u.1*v.2.1-u.2.1*v.1)
def dot (u v : V R) : R := u.1*v.1+u.2.1*v.2.1+u.2.2*v.2.2

-- At smooth contact both coedge tangent and material velocity
-- are tangent to the source. The signed rank test uses their
-- coordinates in that plane and works for either orientation.
theorem rank (u v : V R) (a b c d : R) :
    cross (lin u v a b) (lin u v c d) = lin (cross u v) (cross u v) (a*d-b*c) 0 := by
  unfold cross lin
  simp only [Prod.mk.injEq]
  grind

theorem rank_sign (u v n : V R) (a b c d : R) :
    dot (cross (lin u v a b) (lin u v c d)) n =
      (a*d-b*c) * dot (cross u v) n := by
  rw [rank]
  unfold dot lin
  grind

-- At the rank loss, W = rate * U. The antisymmetric time predictor
-- cancels the entire first variation of position for both visits.
theorem predictor (u rate h : R) :
    u * (-(rate*h)) + (rate*u)*h = u*(rate*h) + (rate*u)*(-h) := by
  grind

-- Eliminating one time variable in the two-contact system leaves
-- the difference of material velocities in its last spatial column.
theorem common_step (x y t delta w v : R) :
    (x + w*(t+delta)) - (y + v*(t+delta)) =
      ((x+w*t) - (y+v*t)) + (w-v)*delta := by
  grind

-- The coedge contact time and the independent return time are
-- graphs over the same material parameter. A transverse change
-- of order cannot be the time-diagonal solution on this bracket.
-- Quantities below are scaled integers, with explicit error margins.
theorem separated (t d lo hi : Int) (split : 0 < lo)
    (a : lo ≤ d) (b : d ≤ hi) :
    t < t+d ∧ t-hi ≤ t-d ∧ t-d < t := by omega

theorem reversed (x y u v err : Int) (left : x < -err) (right : err < y)
    (first : u ≤ x+err) (last : y-err ≤ v) : u < 0 ∧ 0 < v := by omega

-- Under a strict order hypothesis there is only one switch in
-- the bracket. A midpoint test discards half without losing it.
theorem bracket (f : Int → Int) (mono : ∀ i j, i < j → f i < f j)
    (a m b z : Int) (lo : a ≤ z) (hi : z ≤ b) (root : f z = 0) :
    (f m < 0 → m < z ∧ z ≤ b) ∧ (0 < f m → a ≤ z ∧ z < m) := by
  have := mono z m
  have := mono m z
  by_cases h : m = z
  · subst m; omega
  · omega

-- Local cross-cap normal form. On (s,h²,s*h) the two inverse
-- visits h and k are distinct. Cancel their nonzero separation to
-- recover the self-intersection and the opposite time offsets. This
-- is why the cap seed uses twice the time from the singularity.
theorem double_curve (s h k : Int) (sep : h ≠ k) :
    (h*h = k*k ∧ s*h = s*k) ↔ (s = 0 ∧ h = -k) := by
  constructor
  · rintro ⟨sq, eq⟩
    have nz : h-k ≠ 0 := by omega
    have p : (h-k)*(h+k) = 0 := by grind
    have q : s*(h-k) = 0 := by grind
    have := Int.mul_eq_zero.mp p
    have := Int.mul_eq_zero.mp q
    omega
  · rintro ⟨rfl, rfl⟩
    grind

-- Allow bounded perturbations of both divided differences while
-- staying off the time diagonal. Each coordinate error contracts
-- in inverse proportion to the separation.
theorem return_bounds (s h k e : Int) (sep : k < h)
    (p : -(e*(h-k)) ≤ h*h-k*k) (q : h*h-k*k ≤ e*(h-k))
    (u : -(e*(h-k)) ≤ s*h-s*k) (v : s*h-s*k ≤ e*(h-k)) :
    -e ≤ h+k ∧ h+k ≤ e ∧ -e ≤ s ∧ s ≤ e := by
  have pos : 0 < h-k := by omega
  have bound (x : Int) (a : -(e*(h-k)) ≤ x*(h-k))
      (b : x*(h-k) ≤ e*(h-k)) : -e ≤ x ∧ x ≤ e := by
    constructor
    · apply Classical.byContradiction
      intro bad
      have neg : (x+e)*(h-k) < 0 := Int.mul_neg_of_neg_of_pos (by omega) pos
      rw [Int.add_mul] at neg
      omega
    · apply Classical.byContradiction
      intro bad
      have gt : 0 < (x-e)*(h-k) := Int.mul_pos (by omega) pos
      rw [Int.sub_mul] at gt
      omega
  have a : (h+k)*(h-k) = h*h-k*k := by grind
  have b : s*(h-k) = s*h-s*k := by grind
  have := bound (h+k) (a.symm ▸ p) (a.symm ▸ q)
  have := bound s (b.symm ▸ u) (b.symm ▸ v)
  omega

end BranchOrder
