import Std

/- Machchhar (2026), §§6.1–6.2. Jet algebra on smooth charts.
   Implicit differentiation, regularity of the chart and the Morse
   normal form are hypotheses, not proved by polynomial arithmetic. -/
namespace CriticalTime
open Lean.Grind
variable {R : Type} [CommRing R]

-- On f(u,v,T(u,v)) = 0 at fu = fv = 0 and ft ≠ 0,
-- T has zero gradient and ft Hess(T) = -Hess(f).
def det (a b c : R) := a*c - b*b

theorem graph (a b c ft x y z : R)
    (xx : a + ft*x = 0) (xy : b + ft*y = 0) (yy : c + ft*z = 0) :
    det a b c = ft*ft * det x y z ∧ -ft*a = ft*ft*x := by
  unfold det
  grind

-- Complete the square to read the inertia. With zero first pivot
-- the determinant is nonpositive. No equal-curvature assumption.
theorem square (a b c u v : R) :
    a*(a*u*u + 2*b*u*v + c*v*v) =
      (a*u + b*v)^2 + det a b c * v^2 := by
  unfold det
  grind

theorem theta (a b fu fv ft : R) (u : fu = 0) (v : fv = 0) :
    a*fu + b*fv - ft = -ft := by grind

-- In (u,v,r), two trim equations G,H define a curve. Their cross
-- product D is tangent and its last component is the UV determinant.
theorem tangent (a b c d e f : R) :
    a*(b*f-c*e) + b*(c*d-a*f) + c*(a*e-b*d) = 0 ∧
    d*(b*f-c*e) + e*(c*d-a*f) + f*(a*e-b*d) = 0 := by grind

-- D = k d/dr on this curve. Keep the derivative of k until
-- stationarity, even when the pcurve is not affine.
theorem along (k dk fr frr : R) (stationary : fr = 0) :
    k*(dk*fr+k*frr) = k*k*frr := by grind

-- A left-interior tangent (x,y) has inward derivative -fu*y+fv*x.
-- At Fr = 0, h = Frr*(fu*y-fv*x) has the opposite sign from
-- the product of inward and along-boundary second time derivatives.
theorem boundary (fu fv x y frr ft inward tt : R)
    (normal : -fu*y + fv*x + ft*inward = 0)
    (curve : frr + ft*tt = 0) :
    frr*(fu*y-fv*x) = -(ft*ft)*(inward*tt) ∧ -ft*frr = ft*ft*tt := by
  grind

theorem oriented (fu fv x y frr k s : R) :
    (k*k*frr)*(s*(fu*(k*y)-fv*(k*x))) =
      k*k*k*(frr*(fu*(s*y)-fv*(s*x))) := by grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem signScale (a b k : R) (pos : 0 < k) (eq : a = k*b) :
    (0 < a ↔ 0 < b) ∧ (a < 0 ↔ b < 0) := by
  have posImp : 0 < b → 0 < a := fun h => eq ▸ OrderedRing.mul_pos pos h
  have negImp : b < 0 → a < 0 := by
    intro h
    have := OrderedRing.mul_pos pos (show 0 < -b by grind)
    grind
  by_cases h : b = 0
  · grind
  by_cases hp : 0 < b
  · have := posImp hp
    grind
  have := negImp (show b < 0 by grind)
  grind

theorem timeSigns (a b ft : R) (reg : ft ≠ 0) (eq : a = ft*ft*b) :
    (0 < a ↔ 0 < b) ∧ (a < 0 ↔ b < 0) := by
  apply signScale a b (ft*ft) _ eq
  by_cases h : 0 < ft
  · exact OrderedRing.mul_pos h h
  have hn : 0 < -ft := by grind
  have := OrderedRing.mul_pos hn hn
  grind

-- The tests in the Rust classifier can work directly with f. Neither
-- a division by ft nor a normalized normal is needed.
theorem interiorSigns (a b c ft x y z : R) (reg : ft ≠ 0)
    (xx : a + ft*x = 0) (xy : b + ft*y = 0) (yy : c + ft*z = 0) :
    ((0 < det a b c ↔ 0 < det x y z) ∧ (det a b c < 0 ↔ det x y z < 0)) ∧
    ((0 < -ft*a ↔ 0 < x) ∧ (-ft*a < 0 ↔ x < 0)) := by
  obtain ⟨hd,hx⟩ := graph a b c ft x y z xx xy yy
  exact ⟨timeSigns _ _ ft reg hd, timeSigns _ _ ft reg hx⟩

-- Positive means concave: inward and boundary time changes
-- have opposite signs. Negative means convex. k is the determinant
-- of the inverse-foot equations, positive at a strict regular foot.
theorem boundarySigns (fu fv x y frr ft inward tt k : R)
    (reg : ft ≠ 0) (pos : 0 < k)
    (normal : -fu*y + fv*x + ft*inward = 0)
    (curve : frr + ft*tt = 0) :
    let h := (k*k*frr)*(fu*(k*y)-fv*(k*x))
    (0 < h ↔ inward*tt < 0) ∧ (h < 0 ↔ 0 < inward*tt) := by
  have eq := (boundary fu fv x y frr ft inward tt normal curve).1
  have h1 := timeSigns (frr*(fu*y-fv*x)) (-(inward*tt)) ft reg (by grind)
  have h2 := signScale ((k*k*frr)*(fu*(k*y)-fv*(k*x))) (frr*(fu*y-fv*x))
    (k*k*k) (OrderedRing.mul_pos (OrderedRing.mul_pos pos pos) pos) (by grind)
  dsimp
  grind

def form (a b c u v : R) := a*u*u + 2*b*u*v + c*v*v

-- The quadratic form has the first pivot's sign in every nonzero
-- direction. This is the second-order test for an extremum.
theorem definite (a b c u v : R) (pos : 0 < det a b c)
    (dir : u ≠ 0 ∨ v ≠ 0) : 0 < a * form a b c u v := by
  unfold form
  rw [square]
  by_cases z : v = 0
  · have pivot : a ≠ 0 := by
      have := OrderedRing.sq_nonneg (a:=b)
      unfold det at pos
      intro h
      subst a
      grind
    have hu : u ≠ 0 := by grind
    have hu2 := (timeSigns (u*u) 1 u hu (by grind)).1.mpr (by grind)
    have := (timeSigns ((a*u)^2) (u*u) a pivot (by grind)).1.mpr hu2
    subst v
    grind
  have hv := (timeSigns (det a b c * v^2) (det a b c) v z (by grind)).1.mpr pos
  have := OrderedRing.sq_nonneg (a:=a*u+b*v)
  grind

-- An indefinite Hessian admits opposite curvatures even when
-- both diagonal entries vanish (a pure mixed derivative).
theorem saddle (a b c : R) (neg : det a b c < 0) :
    ∃ u v x y, form a b c u v * form a b c x y < 0 := by
  by_cases p : a ≠ 0
  · refine ⟨1,0,-b,a,?_⟩
    apply (timeSigns _ (det a b c) a p ?_).2.mpr neg
    unfold form det
    grind
  by_cases q : c ≠ 0
  · refine ⟨0,1,c,-b,?_⟩
    apply (timeSigns _ (det a b c) c q ?_).2.mpr neg
    unfold form det
    grind
  refine ⟨1,1,1,-1,?_⟩
  have h : a = 0 := by grind
  have k : c = 0 := by grind
  subst a c
  unfold form
  unfold det at neg
  grind

end CriticalTime
