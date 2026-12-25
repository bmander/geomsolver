import Std

/- A sharp edge appears on the envelope when the two outward
   normal speeds have opposite signs. Near a simple rank loss
   use the speeds themselves as coordinates on the (u,t) chart. -/
namespace WallVisit
open Lean.Grind
variable {K : Type} [CommRing K]

-- Differentiate each speed along the zero curve of the other.
-- Gradients (a,b) and (c,d) are in material and time coordinates.
theorem transverse (a b c d : K) :
    a*b+b*(-a)=0 ∧ c*d+d*(-c)=0 ∧
    c*b+d*(-a)= -(a*d-b*c) ∧ a*d+b*(-c)=a*d-b*c := by grind

-- The two incident normals span the plane perpendicular to the
-- material tangent. Zero speed on both makes velocity parallel
-- to the tangent (use the tangent as the third coordinate).
theorem rankLoss (a b c d x y inv : K)
    (independent : (a*d-b*c)*inv=1)
    (first : a*x+b*y=0) (second : c*x+d*y=0) : x=0 ∧ y=0 := by
  have hx : (a*d-b*c)*x=0 := by grind
  have hy : (a*d-b*c)*y=0 := by grind
  grind

-- Split a two-visit chord first along material coordinate and then
-- along time. A and B are any two components of these divided
-- differences. At a double point each component of the chord
-- vanishes. A nonzero time gap forces every such minor to vanish.
-- When both parameters coalesce on a C¹ chart the divided
-- differences tend to E_u and E_t, respectively.
theorem chordMinor (ax ay bx byCoord du dt inv : K)
    (gap : dt*inv=1)
    (x : ax*du+bx*dt=0) (y : ay*du+byCoord*dt=0) :
    ax*byCoord-ay*bx=0 := by
  have h : (ax*byCoord-ay*bx)*dt=0 := by grind
  grind

-- At fixed u project V dt - E_v dv - W ds onto the normal of
-- the second wall. Eliminating dv and ds gives the same scalar
-- correction if the first velocity is replaced by V - W.
theorem relativeColumn (v e w dt dv ds residual : K)
    (row : v*dt-e*dv-w*ds=residual) (material : e=0)
    (stationary : w=0) : (v-w)*dt=residual := by grind

-- For a tangent trim with speed g=0 and g_t invertible, the
-- remaining face speed changes at a rate fixed by the determinant.
-- These are the two slopes seen when both trims are sampled in u.
theorem transverseRates (a b c d r s : K)
    (onFirst : a+b*r=0) (onSecond : c+d*s=0) :
    b*(c+d*r)= -(a*d-b*c) ∧ d*(a+b*s)=a*d-b*c := by grind

-- The chart quadrants g₁>0,g₂<0 and g₁<0,g₂>0 label the
-- two distinct sectors. Each joins one of the first two rays
-- to exactly one of the last two, independently of time reversal.
def adjacent (p q : Bool) : Prop := p ≠ q

theorem uniquePairing (p q : Bool) :
    (adjacent p q ↔ ¬adjacent p (!q)) ∧
    (adjacent p q ↔ adjacent (!p) (!q)) := by
  unfold adjacent
  cases p <;> cases q <;> decide

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A positive linear combination of the two boundary rays lies
-- in a retained quadrant precisely for opposite transverse signs.
theorem quadrant (p q a b : R) (ha : 0<a) (hb : 0<b) :
    (a*p)*(b*q)<0 ↔ p*q<0 := by
  have h := OrderedRing.mul_pos ha hb
  have eq : (a*p)*(b*q) = (a*b)*(p*q) := by grind
  rw [eq]
  constructor
  · intro neg
    by_cases pos : 0 ≤ p*q
    · have := OrderedRing.mul_nonneg (show 0 ≤ a*b by grind) pos
      grind
    grind
  · intro neg
    have := OrderedRing.mul_pos h (show 0 < -(p*q) by grind)
    grind
end WallVisit
