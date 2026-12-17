import Std

/- Local support contractions in the STEP contact-chart evaluator.
   All quantities are univariate components over a commutative ring.
   The scalar s represents a reciprocal nonzero span width. -/
namespace ChartJets
open Lean.Grind
variable {R : Type} [CommRing R]

-- The order-k derivative identity for a B-spline difference step
-- is applied to the common degree k-1 row. Both signed contributions
-- use the same weighted coefficient, including in the second pass.
theorem difference (k s h l r : R) :
    h * (k * ((r-l)*s)) = l * (-(k*h*s)) + r * (k*h*s) := by
  grind

-- One local tensor-product pole contributes scalar multiples
-- of these six products to its position and derivatives. One
-- traversal therefore suffices, independently of the pole value.
abbrev Jet (R : Type) := R × R × R × R × R × R
def term (u v : R × R × R) (p : R) : Jet R :=
  (u.1*v.1*p, u.2.1*v.1*p, u.1*v.2.1*p,
   u.2.2*v.1*p, u.2.1*v.2.1*p, u.1*v.2.2*p)
def plus (x y : Jet R) : Jet R :=
  (x.1+y.1, x.2.1+y.2.1, x.2.2.1+y.2.2.1,
   x.2.2.2.1+y.2.2.2.1, x.2.2.2.2.1+y.2.2.2.2.1, x.2.2.2.2.2+y.2.2.2.2.2)
def along (q : Jet R) (a b : R) : R × R × R :=
  (q.1, a*q.2.1 + b*q.2.2.1,
   a*a*q.2.2.2.1 + 2*a*b*q.2.2.2.2.1 + b*b*q.2.2.2.2.2)

-- Value, first and second derivative along an arbitrary material line
-- agree with the product rule for the two basis functions.
theorem directional (u v : R × R × R) (p a b : R) :
    along (term u v p) a b =
    (u.1*v.1*p, (a*u.2.1*v.1+u.1*b*v.2.1)*p,
     ((a*a*u.2.2)*v.1 + 2*(a*u.2.1)*(b*v.2.1) + u.1*(b*b*v.2.2))*p) := by
  unfold along term
  simp only [Prod.mk.injEq]
  grind

theorem accumulate (x y : Jet R) (a b : R) :
    along (plus x y) a b =
    let s := along x a b
    let t := along y a b
    (s.1+t.1, s.2.1+t.2.1, s.2.2+t.2.2) := by
  unfold along plus
  simp only [Prod.mk.injEq]
  grind

-- Extend the directional identity to an arbitrary finite support.
-- No constraint on the number of active poles or their weights.
def combine (x y : R × R × R) : R × R × R :=
  (x.1+y.1, x.2.1+y.2.1, x.2.2+y.2.2)

theorem support (poles : List (Jet R)) (a b : R) :
    along (poles.foldr plus (0,0,0,0,0,0)) a b =
    (poles.map fun j => along j a b).foldr combine (0,0,0) := by
  induction poles with
  | nil =>
    simp only [List.foldr_nil, List.map_nil, along, Prod.mk.injEq]
    grind
  | cons p ps ih =>
    simp only [List.foldr_cons, List.map_cons, accumulate, ih, combine]

-- H = W P componentwise. Given H_i = W P_i + P W_i and
-- H_ij from the product rule, the scaled tangent A_i and its
-- derivative need no second rational division. The contact normal
-- A_u × A_v carries the common scale W² for nonzero weights.
theorem tangent (w p wi pi wj pj wij pij : R) :
    let hi := w*pi + p*wi
    let hij := w*pij + wi*pj + wj*pi + p*wij
    hi-p*wi = w*pi ∧ (hij-p*wij)-pj*wi = w*pij+wj*pi := by
  grind
end ChartJets
