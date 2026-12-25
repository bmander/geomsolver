import Std

/- Two edge walls based on trims of the same face. The independent
   visits coalesce on the vertex orbit. A third edge can split one
   of those walls away from that orbit. -/
namespace OrbitBridge
-- The two boundary incidences of X lie at distinct vertices.
-- A single visit of the wall cannot realize both at once.
theorem distinctOrbits {P T : Type} (place : T → P → P)
    (inj : ∀ t a b, place t a = place t b → a = b)
    (x y : P) (split : x ≠ y) (s t : T)
    (same : place t x = place s y) : t ≠ s := by
  intro eq
  subst s
  exact split (inj _ _ _ same)

open Lean.Grind
variable {R : Type} [CommRing R]

-- At fixed first edge parameter the unknowns are t, v, s.
-- In the linearization write n = Y_v × Y_s. Taking dot
-- products eliminates both columns of Y. Here a and b are
-- X_t and Y_s projected onto n. At a common spatial position
-- a-b is the time difference times the projected secant of
-- the spatial velocity field at that position.
theorem correction (a b c dt dv ds h rate residual : R)
    (edge : c = 0) (motion : b = 0)
    (secant : a-b = h*rate)
    (system : a*dt - c*dv - b*ds = residual) :
    h*rate*dt = residual := by
  rw [← secant]
  grind

-- A differentiated intersection curve at the vertex solves
-- U du - V dv + W (dt - ds) = 0. The common face normal
-- annihilates both edge derivatives. The projection of W is
-- consequently zero if the time difference opens to first order.
theorem contact {K : Type} [Field K]
    (a b w du dv dt ds : K) (x : a = 0) (y : b = 0)
    (meeting : a*du - b*dv + w*(dt-ds) = 0)
    (opens : dt ≠ ds) : w = 0 := by
  have p : w * (dt-ds) = 0 := by grind
  have ne : dt-ds ≠ 0 := by grind
  have := Field.mul_inv_cancel ne
  grind

-- The planar regression fixture has two perpendicular edges.
-- On the independent branch the entire curve can be solved exactly.
theorem complementary {K : Type} [Field K] (u v t s : K)
    (x : u+t = s) (y : -t = v-s) (z : t*t-t = s*s-s)
    (apart : t ≠ s) : u = v ∧ s+t = 1 ∧ t+t = 1-u := by
  have h : (t-s)*(t+s-1) = 0 := by grind
  have ne : t-s ≠ 0 := by grind
  have := Field.mul_inv_cancel ne
  have sum : t+s-1 = 0 := by grind
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- If a point on an independently represented edge is also
-- represented on its face, bound the discrepancy of the two
-- edge witnesses componentwise by actual source discrepancies
-- (after isometries) and the residual of the face-trim solve.
theorem witness (a b x y e f r : R)
    (left : -e ≤ a-x ∧ a-x ≤ e) (right : -f ≤ b-y ∧ b-y ≤ f)
    (solve : -r ≤ x-y ∧ x-y ≤ r) :
    -(e+f+r) ≤ a-b ∧ a-b ≤ e+f+r := by grind

-- The common normal offset can miss a thin wedge. A direction
-- along the sum of the two unit normals makes strict progress
-- against both for any non-antipodal pair. Here c is their dot
-- product and h is the unnormalized offset multiplier.
theorem wedge (c h : R) (apart : -1 < c) (step : 0 < h) :
    -h*(1+c) < 0 ∧ -h*(c+1) < 0 := by
  have := OrderedRing.mul_pos step (show 0 < 1+c by grind)
  grind
-- An inward displacement along one wall can leave the other half
-- space. If its starting clearance is g, a probe of length h stays
-- inside whenever h < g and the projection is at most one.
theorem inward (g h projection : R) (positive : 0 < h)
    (short : h < g) (unit : projection ≤ 1) :
    -g + h*projection < 0 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ h by grind)
    (show 0 ≤ 1-projection by grind)
  grind

end OrbitBridge
