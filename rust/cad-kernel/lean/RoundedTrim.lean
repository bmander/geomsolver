import Std

/- The trims of the contact sheets of a ball-offset polyhedron. Work with
   unnormalised support directions. Endpoints on a seam solve the
   same linear equation in both incident charts. -/
namespace RoundedTrim
open Lean.Grind
variable {R : Type} [CommRing R]

-- a,b are the signed normal speeds at the ends of a source seam.
-- Two clippings cannot give different roots on a regular seam.
theorem shared (a b u v : R)
    (left : (1-u)*a+u*b = 0) (right : (1-v)*a+v*b = 0) :
    (a-b)*(u-v) = 0 := by grind

-- Differentiate the seam equation before normalising its direction.
-- This gives the numerator of the station derivative without probing
-- either side of an incidence interval.
theorem seamTangent (a b da db s ds : R)
    (contact : (a-b)*s = a)
    (tangent : (a-b)*ds + (da-db)*s = da) :
    (a-b)^2*ds = a*db - b*da := by
  have := congrArg (fun t => (a-b)*t) tangent
  have := congrArg (fun t => (da-db)*t) contact
  grind

-- The divided rim equation at fixed e and t=e+u starts with
-- D₂(t)-u D₃(t). Translating the expansion of D from e to t adds
-- 3u D₃(e) to D₂. The linear term of the predictor is 2u D₃(e).
theorem rimPredictor (u d₂ d₃ a b c : R) :
    (d₂ + 3*u*d₃ + u^2*a) - u*(d₃ + u*b) + u^2*c =
    d₂ + 2*u*d₃ + u^2*(a-b+c) := by grind

-- Spatial dependence of each coefficient is quadratic, so the
-- symmetric unit difference gives its exact derivative.
theorem spatialDerivative (x a b c : R) :
    (a*(x+1)^2+b*(x+1)+c) - (a*(x-1)^2+b*(x-1)+c) =
    2*(2*a*x+b) := by grind

-- At a common endpoint put x = x₀ + h y and t = t₀ + h s.
-- If the projected distances have the same first variation n, the
-- second row can be divided twice. Retain the first distance divided
-- once. The two systems are equivalent away from the endpoint.
theorem dividedEndpoint (h inv n q r : R) (away : h*inv = 1) :
    (h*n+h^2*q = 0 ∧ h*n+h^2*r = 0) ↔ (n+h*q = 0 ∧ q = r) := by
  have cancel (a : R) (ha : h*a = 0) : a = 0 := by
    calc
      a = (h*inv)*a := by rw [away]; grind
      _ = (h*a)*inv := by grind
      _ = 0 := by rw [ha]; grind
  constructor
  · rintro ⟨left, right⟩
    have x := cancel (n+h*q) (by grind)
    have y := cancel (n+h*r) (by grind)
    have := cancel (q-r) (by grind)
    grind
  · rintro ⟨first, rfl⟩
    have := congrArg (fun x => h*x) first
    grind

-- Bilinear contact on a cylindrical round. A change of pairing
-- away from a corner needs both transverse velocities to vanish.
theorem saddle (a b c d s : R)
    (x : (1-s)*a+s*c = 0) (y : (1-s)*b+s*d = 0) :
    a*d-b*c = 0 := by
  have := congrArg (fun t => t*(d-b)) x
  have := congrArg (fun t => t*(c-a)) y
  grind

-- A scalar velocity at a fixed tool point is a first harmonic of
-- source angle. On each half-angle chart its numerator is quadratic.
theorem halfAngle (h c s k a b : R)
    (cos : (1+h*h)*c = 1-h*h) (sin : (1+h*h)*s = 2*h) :
    (1+h*h)*(k+a*c+b*s) = (k+a)+2*b*h+(k-a)*h*h := by
  calc
    _ = (1+h*h)*k + a*((1+h*h)*c) + b*((1+h*h)*s) := by grind
    _ = _ := by rw [cos, sin]; grind

-- Using the same denominator for both components at both ends
-- gives the quartic event polynomial without introducing a pole.
theorem determinant (a b c d w : R) :
    (w*a)*(w*d)-(w*b)*(w*c) = w^2*(a*d-b*c) := by grind

-- A global cut is equality of distances to two posed core points.
-- The first point is c+r*n. Write y for the second center minus c.
theorem bisector (x y z a b c r : R) (unit : a*a+b*b+c*c=1) :
    (x-r*a)^2 + (y-r*b)^2 + (z-r*c)^2 - r*r =
    x*x+y*y+z*z - 2*r*(x*a+y*b+z*c) := by
  have := congrArg (fun t => r*r*t) unit
  grind


-- On the outward axis the ordinary squared-distance support
-- inequality is stronger by exactly the squared displacement.
theorem outward (x h z : R) :
    (x+z-h)^2 = (x-h)^2 + 2*(x-h)*z + z^2 := by grind

-- A three-way meeting adds one end to AB, AC and BC. If two
-- sides are odd it strictly reduces the number of unmatched pairs,
-- even when the third side is an arc between meetings.
theorem tripleParity (ab ac bc : Nat) (one : ab % 2 = 1) (two : ac % 2 = 1) :
    (ab+1) % 2 + (ac+1) % 2 + (bc+1) % 2 < ab % 2 + ac % 2 + bc % 2 := by
  omega

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- If the posed enclosing balls overlap, centre travel cannot
-- exceed the diameter. A valid time bound therefore yields another
-- one, without assuming that the centre moves along a straight line.
theorem contactWindow (dt tau speed acc travel diameter : R)
    (within : dt ≤ tau) (pos : 0 ≤ dt) (accel : 0 ≤ acc)
    (taylor : 2*speed*dt-acc*dt^2 ≤ 2*travel)
    (overlap : travel ≤ diameter) :
    (2*speed-acc*tau)*dt ≤ 2*diameter := by
  have := OrderedRing.mul_nonneg (OrderedRing.mul_nonneg accel pos)
    (show 0 ≤ tau-dt by grind)
  grind

-- For any generating support direction u=(a,b,c), project the
-- displacement from a competing core point onto u. The omitted
-- transverse squared distance is nonnegative. The original normal
-- n=(i,j,k) may be a combination of several nonorthogonal supports.
theorem projectedSupport (x y z a b c i j k r : R)
    (axis : a*a + b*b + c*c = 1) (normal : i*i + j*j + k*k = 1) :
    r^2 + 2*(r*(i*x+j*y+k*z)) + (a*x+b*y+c*z)^2 ≤
      (x+r*i)^2 + (y+r*j)^2 + (z+r*k)^2 := by
  have := congrArg (fun t => r*r*t) normal
  have := congrArg (fun t => (x*x+y*y+z*z)*t) axis
  have sq (w : R) : 0 ≤ w*w := by
    by_cases h : 0 ≤ w
    · exact OrderedRing.mul_nonneg h h
    have := OrderedRing.mul_nonneg (show 0 ≤ -w by grind) (show 0 ≤ -w by grind)
    grind
  have := sq (a*y-b*x)
  have := sq (b*z-c*y)
  have := sq (c*x-a*z)
  grind

-- On one active support the inverse point travels outward by at least
-- speed*dt. The normal Taylor loss includes the radius times an
-- acceleration bound. No other pose can bury it.
theorem clear (dist radius normal z speed dt loss : R)
    (support : radius^2 + 2*normal + z^2 ≤ dist)
    (remainder : -loss * dt^2 ≤ 2*normal)
    (travel : speed*dt ≤ z) (pos : 0 ≤ speed*dt)
    (guard : loss < speed^2) (later : 0 < dt) :
    radius^2 < dist := by
  have := OrderedRing.mul_nonneg (show 0 ≤ z-speed*dt by grind)
    (show 0 ≤ z+speed*dt by grind)
  have := OrderedRing.mul_pos (show 0 < speed^2-loss by grind)
    (OrderedRing.mul_pos later later)
  grind

-- A straight chord in a convex test pose is hidden throughout if
-- both ends fit with enough slack to pay its deviation from the arc.
theorem chord (a b u sag radius : R) (left : a+sag < radius)
    (right : b+sag < radius) (lo : 0 ≤ u) (hi : u ≤ 1) :
    (1-u)*a + u*b + sag < radius := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-u by grind)
    (show 0 ≤ radius-a-sag by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ radius-b-sag by grind)
  by_cases h : u = 0
  · subst u; grind
  have := OrderedRing.mul_pos (show 0 < u by grind)
    (show 0 < radius-b-sag by grind)
  grind

-- On a rotation chord, average |omega × n|² = spin² - (omega·n)².
-- Here z is the mean axial component, v its centre estimate, and e
-- bounds p*(v-z). A tangent to the square at any trial p keeps the
-- loss affine in n, even when the normal is chosen by a speed cut.
theorem axialSpin (loss spin z v p e : R)
    (mean : loss ≤ spin^2 - z^2) (change : p*(v-z) ≤ e) :
    loss ≤ spin^2 + p^2 + 2*e - 2*p*v := by
  have := OrderedRing.sq_nonneg (a:=z-p)
  grind

-- Complete the square for the tilt g at a fixed normalization k.
-- The linear term includes the projected travel and rotation chord.
theorem tiltMaximum (g best a w : R) (positive : 0 < a)
    (optimum : a*best = w) :
    2*w*g - a*g^2 ≤ 2*w*best - a*best^2 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ a by grind)
    (OrderedRing.sq_nonneg (a:=g-best))
  subst w
  grind

-- Let x,y be projections of the unit endpoint normals. An interior
-- normal is their normalized convex combination, of length d before
-- normalization. The lower bound must be nonnegative.
theorem sectorProjection (x y z gain u d : R)
    (left : gain ≤ x) (right : gain ≤ y) (nonneg : 0 ≤ gain)
    (lo : 0 ≤ u) (hi : u ≤ 1) (pos : 0 < d) (unit : d ≤ 1)
    (projection : d*z = (1-u)*x + u*y) : gain ≤ z := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-u by grind) (show 0 ≤ x-gain by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ y-gain by grind)
  have := OrderedRing.mul_nonneg nonneg (show 0 ≤ 1-d by grind)
  by_cases h : gain ≤ z
  · exact h
  have := OrderedRing.mul_pos pos (show 0 < gain-z by grind)
  grind

-- Repeat for each station and each of the two time coordinates.
-- The interpolated projection can lose the supplied chord error.
theorem sectorChord (x y z a b u margin : R)
    (left : margin < x-a) (right : margin < y-b)
    (lo : 0 ≤ u) (hi : u ≤ 1)
    (sag : (1-u)*x + u*y - ((1-u)*a + u*b) ≤ z) :
    margin < z := by
  have := chord (a-x) (b-y) u 0 (-margin) (by grind) (by grind) lo hi
  grind

-- For the half-angle polynomial, the derivative at a root selects
-- the sign of the square root of the discriminant.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem timeBranch (a b c t : R) (root : a + b*t + c*t^2 = 0) :
    (b+2*c*t)^2 = b^2-4*a*c ∧ t*(b+(b+2*c*t)) = -2*a := by
  grind

-- Normalize the coefficient of the sole outward ray u to one.
-- If all other ray speeds are at most -m, their total coefficient
-- w cannot exceed the ratio of the outward speed to m.
theorem coneWeight (outward m w beta : R) (pos : 0 < m)
    (exposed : 0 ≤ outward - m*w) (ratio : outward ≤ m*beta) :
    w ≤ beta := by
  by_cases h : w ≤ beta
  · exact h
  have := OrderedRing.mul_pos pos (show 0 < w-beta by grind)
  grind

-- Write u+e = a*n with u,n unit, c=u·n and |e|≤beta<1.
-- Its transverse component and the loss 1-c are both controlled.
theorem coneAngle (a c beta : R) (pos : 0 < a) (unit : c ≤ 1)
    (small : beta^2 < 1) (perturb : a^2-2*a*c+1 ≤ beta^2) :
    0 < c ∧ 1-c^2 ≤ beta^2 ∧ 1-c ≤ beta^2 := by
  have sq := OrderedRing.sq_nonneg (a:=a-c)
  have hc : 0 < c := by
    by_cases h : 0 < c
    · exact h
    have := OrderedRing.mul_nonneg (show 0 ≤ a by grind) (show 0 ≤ -c by grind)
    have := OrderedRing.sq_nonneg (a:=a)
    grind
  have := OrderedRing.mul_nonneg (show 0 ≤ c by grind) (show 0 ≤ 1-c by grind)
  grind

-- norm((1-t)n+t*u) ≤ 1-t(1-t)(1-c).
theorem mixedNorm (length h : R)
    (square : length^2 = 1-2*h) : length ≤ 1-h := by
  have := OrderedRing.sq_nonneg (a:=1-length)
  grind

-- For the mixed direction t=min(1,A*dt/g), let x=g*dt,
-- y=A*dt² and z=r*(1-c). The speed test gives 2*z*y < x².
-- The inequality separates the inverse point from the entire offset.
theorem tiltedSupport (x y z t : R) (px : 0 < x) (py : 0 ≤ y)
    (pz : 0 ≤ z) (strong : 2*z*y < x^2) (pt : 0 < t)
    (weight : t*x=y ∨ (t=1 ∧ x ≤ y)) :
    0 < 2*t*x - (1-t)*y - 2*t^2*z := by
  rcases weight with h | ⟨h,g⟩
  · subst y
    have hx : 2*z*t < x := by
      by_cases hl : 2*z*t < x
      · exact hl
      have := OrderedRing.mul_nonneg (show 0 ≤ 2*z*t-x by grind) (show 0 ≤ x by grind)
      grind
    have := OrderedRing.mul_pos pt (show 0 < x-2*z*t by grind)
    have := OrderedRing.mul_pos (OrderedRing.mul_pos pt pt) px
    grind
  · subst t
    have := OrderedRing.mul_nonneg (show 0 ≤ y-x by grind) pz
    by_cases hz : z < x
    · grind
    have := OrderedRing.mul_nonneg (show 0 ≤ z-x by grind) (show 0 ≤ x by grind)
    have := OrderedRing.mul_pos px px
    grind

-- On an interior contact v=0. On a cap v >= 0 so the multiplier
-- is limited by m*h <= 1. A common m lets us check affine bounds
-- at the vertices of the whole feature, including oblique corners.
theorem coneMultiplier (h v b m L : R) (time : 0 < h)
    (velocity : v = 0 ∨ (0 ≤ v ∧ m*h ≤ 1)) (bound : L < b + m*v) :
    h^2*L < h*v + h^2*b := by
  have := OrderedRing.mul_pos (OrderedRing.mul_pos time time)
    (show 0 < b + m*v - L by grind)
  rcases velocity with hv | ⟨hv,limit⟩
  · subst v; grind
  have := OrderedRing.mul_nonneg (OrderedRing.mul_nonneg (show 0 ≤ h by grind) hv)
    (show 0 ≤ 1-m*h by grind)
  grind

-- A per-ray threshold linear in the support direction can be summed
-- with the cone coefficients. For a positive threshold use a lower
-- bound c on cos = n·axis. For a negative one use the unit upper bound.
theorem threshold (L t c cos : R) (unit : cos ≤ 1)
    (choice : (L ≤ 0 ∧ t=L) ∨ (0 ≤ L ∧ 0 < c ∧ c ≤ cos ∧ t*c=L)) :
    L ≤ t*cos := by
  rcases choice with ⟨h,h'⟩ | ⟨h,hc,h',eq⟩
  · have := OrderedRing.mul_nonneg (show 0 ≤ -L by grind) (show 0 ≤ 1-cos by grind)
    grind
  have pos : 0 ≤ t := by
    by_cases hi : 0 ≤ t
    · exact hi
    have := OrderedRing.mul_pos hc (show 0 < -t by grind)
    grind
  have := OrderedRing.mul_nonneg pos (show 0 ≤ cos-c by grind)
  grind

-- For the separating vector p = a*(n+h*g*u), r=a*(1+h*k),
-- p-r*n = a*h*(g*u-k*n). Completing the square in the displacement
-- gives a lower bound 2*p·D - |p-r*n|² on excess squared distance.
-- Let s=|g*u-k*n|² and q=n·D+h*g*u·D. Use the upper bound A on a.
theorem coneClear (h a A s q : R) (pos : 0 < a) (upper : a ≤ A)
    (square : 0 ≤ s) (bound : h^2*A*s < 2*q) :
    0 < 2*a*q - a^2*h^2*s := by
  have := OrderedRing.mul_nonneg
    (OrderedRing.mul_nonneg (OrderedRing.sq_nonneg (a:=h)) square)
    (show 0 ≤ A-a by grind)
  have := OrderedRing.mul_pos pos (show 0 < 2*q-h^2*a*s by grind)
  grind

-- For any two unit supporting directions the square of the norm
-- of n+x*w is 1+2*x*cos+x². This quadratic upper estimate lets
-- each vertex contribute one interval of admissible tilts.
theorem facetTilt (x cos length : R)
    (unit : length^2 = 1 + 2*x*cos + x^2) :
    2*length ≤ 2 + 2*x*cos + x^2 := by
  have := OrderedRing.sq_nonneg (a:=length-1)
  grind

-- At a cap e=t+h, divide out the double root at the generating pose.
-- q = D''(t)/2 + h*tail is the regular extension through h=0.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem rim (h d slope second tail cap inv : R)
    (expansion : cap=d+h*slope+h^2*second+h^3*tail)
    (contact : d=0) (stationary : slope=0) (away : h*inv=1) :
    cap=0 ↔ second + h*tail=0 := by
  have eq : cap=h^2*(second+h*tail) := by rw [expansion, contact, stationary]; grind
  have := congrArg (fun a => a^2 * (second+h*tail)) away
  have := congrArg (fun a => a*inv^2) eq
  constructor
  · intro zero
    have := congrArg (fun a => a*inv^2) zero
    grind
  · intro root
    rw [eq,root]
    grind

-- In transverse cylinder coordinates the velocity (x,y) varies affinely
-- along the axis. The two possible unnormalised normals are ±(-y,x).
-- Keeping the sign and the magnitude gives a contact at every station.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem cylinderRim (x y u v s k : R) :
    ((1-s)*(-k*y)+s*(-k*v))*((1-s)*x+s*u) +
    ((1-s)*(k*x)+s*(k*u))*((1-s)*y+s*v) = 0 := by grind

-- An offset of a curve is stationary at closest station s.
-- At a common centre and normal, the spatial quadratic term k is
-- shared. The mixed term is the dot product with the spine tangent.
-- Eliminate both station rates before comparing the two distances.
-- If both curvatures are positive, the exposed side on A has
-- b*u² ≥ a*v², so its two sectors are separated by u = 0.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem tubeSectors (a b u v s t k : R)
    (first : a*s = u) (second : b*t = v) :
    a*b*((k+b*t^2-2*v*t)-(k+a*s^2-2*u*s)) = b*u^2-a*v^2 := by
  rw [← first, ← second]
  grind

-- Two nested supports differ by w²/2 in half squared distance.
-- At w=0, moving along the spatial intersection gives partials
-- c = ∂x w, a = ∂t w. The two stationary time rates i and j
-- satisfy the equations below with curvature e and mixed term b.
-- Eliminating b gives the same crossing direction on both sheets.
theorem crossingSide (e a b c i j : R) (curvature : 0 < e)
    (low : b + e*i = 0) (high : b + e*j + a*(c+a*j) = 0) :
    0 < c+a*i ↔ 0 < c+a*j := by
  have balance : e*(c+a*i) = (e+a*a)*(c+a*j) := by
    have := congrArg (fun x => a*x) low
    have := congrArg (fun x => a*x) high
    grind
  have square : 0 ≤ a*a := by
    by_cases h : 0 ≤ a
    · exact OrderedRing.mul_nonneg h h
    have := OrderedRing.mul_nonneg (show 0 ≤ -a by grind) (show 0 ≤ -a by grind)
    grind
  have larger : 0 < e+a*a := by grind
  constructor
  · intro h
    apply Classical.byContradiction
    intro hn
    have := OrderedRing.mul_pos curvature h
    have := OrderedRing.mul_nonneg (show 0 ≤ e+a*a by grind) (show 0 ≤ -(c+a*j) by grind)
    grind
  · intro h
    apply Classical.byContradiction
    intro hn
    have := OrderedRing.mul_pos larger h
    have := OrderedRing.mul_nonneg (show 0 ≤ e by grind) (show 0 ≤ -(c+a*i) by grind)
    grind

-- Each signed perpendicular belongs to the convex sector exactly where
-- both boundary inequalities hold. Each inequality is affine in station.
-- The feasible stations on this branch therefore form one interval.
theorem rimSector (a b s : R) (left : 0 ≤ a) (right : 0 ≤ b)
    (lo : 0 ≤ s) (hi : s ≤ 1) : 0 ≤ (1-s)*a+s*b := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-s by grind) left
  have := OrderedRing.mul_nonneg lo right
  grind

-- A pointed sector has a linear functional strictly positive on both
-- nonzero endpoints. Interpolation cannot pass through zero.
theorem rimRegular (a b s : R) (left : 0 < a) (right : 0 < b)
    (lo : 0 ≤ s) (hi : s ≤ 1) : 0 < (1-s)*a+s*b := by
  by_cases endPt : s = 1
  · rw [endPt]; grind
  have := OrderedRing.mul_pos (show 0 < 1-s by grind) left
  have := OrderedRing.mul_nonneg lo (show 0 ≤ b by grind)
  grind

-- Half the second derivative of squared distance to an affine support.
-- The projected residual in each coordinate has constant term x, linear
-- term v and quadratic term a. At a seam the higher rank support adds
-- a coordinate with x=0, hence adds a nonnegative square to this term.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem projectedSquare (x v a h : R) :
    (x+h*v+h^2*a)^2 = x^2 + 2*h*x*v + h^2*(v^2+2*x*a) + h^3*(2*v*a+h*a^2) := by
  grind

-- On the side where the lower rank support is active, the generating
-- contact has zero excess and slope. A negative quadratic coefficient
-- gives an interior witness for every sufficiently small nonzero step.
theorem localBurial (h q tail excess : R)
    (expansion : excess = h^2*q + h^3*tail) (step : 0 < h^2)
    (negative : q < 0) (small : h*tail ≤ 0 ∨ h*tail < -q) :
    excess < 0 := by
  have := OrderedRing.mul_pos step (show 0 < -(q+h*tail) by grind)
  grind

end RoundedTrim
