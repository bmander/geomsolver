import Std

/- Local algebra for position and tangent evaluation on one tensor cell.
   The two basis derivatives are supplied by the knot recurrence. -/
namespace ChartRefinement
open Lean.Grind
variable {R : Type} [CommRing R]

-- Contract position and the two partials together. For a fixed row a
-- pair of inner sums suffices, regardless of how many columns it has.
theorem row (u du v dv w dw p q : R) :
    (u*(v*p+w*q),du*(v*p+w*q),u*(dv*p+dw*q)) =
    (u*v*p+u*w*q,du*v*p+du*w*q,u*dv*p+u*dw*q) := by
  simp only [Prod.mk.injEq]
  grind

-- Pulling the outer basis factor across an arbitrary stencil works
-- independently for each Cartesian component and each derivative.
theorem stencil (u : R) (terms : List R) :
    u * terms.sum = (terms.map (fun t => u*t)).sum := by
  induction terms with
  | nil =>
    simp only [List.sum_nil, List.map_nil]
    grind
  | cons x xs ih =>
    simp only [List.sum_cons, List.map_cons]
    grind

-- Squared area is also the normal-equation determinant. For two
-- nonparallel columns the reciprocal and Gram formulae agree.
theorem area (x y z u v w : R) :
    (y*w-z*v)^2+(z*u-x*w)^2+(x*v-y*u)^2 =
    (x*x+y*y+z*z)*(u*u+v*v+w*w)-(x*u+y*v+z*w)^2 := by
  grind

theorem numerator (x y z u v w p q r : R) :
    let i := y*w-z*v
    let j := z*u-x*w
    let k := x*v-y*u
    p*(v*k-w*j)+q*(w*i-u*k)+r*(u*j-v*i) =
    (u*u+v*v+w*w)*(p*x+q*y+r*z)-(x*u+y*v+z*w)*(p*u+q*v+r*w) := by
  dsimp
  grind

-- Cache the *solution*, not a local Newton step. This identity only
-- applies within one chart, with the same deterministic solve and seed.
theorem reuse {X S P : Type} (solve : X → S → P)
    (x y : X) (a b : S) (coincide : x=y) (same : a=b) :
    solve x a = solve y b := by rw [coincide,same]

-- n = a × b. The reciprocal tangent vectors b × n and n × a
-- annihilate the other column and scale their own by squared area.
theorem reciprocal (x y z u v w i j k : R)
    (hi : i=y*w-z*v) (hj : j=z*u-x*w) (hk : k=x*v-y*u) :
    let d := i*i+j*j+k*k
    (x*(v*k-w*j)+y*(w*i-u*k)+z*(u*j-v*i) = d) ∧
    (u*(v*k-w*j)+v*(w*i-u*k)+w*(u*j-v*i) = 0) ∧
    (u*(j*z-k*y)+v*(k*x-i*z)+w*(i*y-j*x) = d) ∧
    (x*(j*z-k*y)+y*(k*x-i*z)+z*(i*y-j*x) = 0) := by
  subst i; subst j; subst k
  dsimp
  grind

-- Normal equations for a clipped-step solver, *before* clipping.
-- aa, ab, bb are Gram entries, ar and br are residual projections.
theorem normal (aa ab bb ar br h l : R)
    (regular : ∀ t : R, (aa*bb-ab*ab)*t = 0 → t=0)
    (hu : (aa*bb-ab*ab)*h=bb*ar-ab*br)
    (hv : (aa*bb-ab*ab)*l=aa*br-ab*ar) :
    aa*h+ab*l=ar ∧ ab*h+bb*l=br := by
  have p := congrArg (fun t => aa*t) hu
  have q := congrArg (fun t => ab*t) hv
  have m := congrArg (fun t => ab*t) hu
  have n := congrArg (fun t => bb*t) hv
  have a := regular (aa*h+ab*l-ar) (by dsimp at p q; grind)
  have b := regular (ab*h+bb*l-br) (by dsimp at m n; grind)
  grind

-- In the derivative of the homogeneous profile normal x × y, the
-- Cartesian v derivative is parallel to y. Subtracting a multiple
-- of y from the first differentiated column leaves the cross unchanged.
theorem parallelTerm (x y z a b c d : R) :
    ((y-d*b)*c-(z-d*c)*b,(z-d*c)*a-(x-d*a)*c,(x-d*a)*b-(y-d*b)*a)
    = (y*c-z*b,z*a-x*c,x*b-y*a) := by
  simp only [Prod.mk.injEq]
  grind

-- Quadratic Bernstein value and its increment in one homogeneous
-- coordinate. The first-order coefficient is the derivative used by
-- the grid solver. Twice the second-order coefficient gives its rate.
theorem quadratic (p q r v h : R) :
    let f := fun t => (1-t)^2*p + 2*t*(1-t)*q+t^2*r
    f (v+h) = f v + h*2*((1-v)*(q-p)+v*(r-q)) + h*h*(p-2*q+r) := by
  dsimp
  grind

-- Once the two endpoint values are fixed, each span has independent
-- interior rows. Assume the chosen row of the inverse recovers x from
-- the interior contributions. Subtracting the two endpoint columns
-- before applying that row or folding them into its coefficients gives
-- the same x. This does not establish conditioning in binary64.
theorem spanSolve {α : Type} [Add α] [Sub α] (L : α → R)
    (addL : ∀ a b, L (a+b) = L a + L b)
    (subL : ∀ a b, L (a-b) = L a - L b)
    (a b y : α) (x : R) (recovers : L y = x) :
    L (a+y+b) - L a - L b = x ∧ L (a+y+b-a-b) = x := by
  simp only [addL, subL, recovers]
  grind
end ChartRefinement
