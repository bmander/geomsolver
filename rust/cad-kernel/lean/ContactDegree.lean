import Std

/- Oriented contact on a regular moving face.
   U,V are its two carried partials, W the material velocity. At
   contact W = aU + bV. The kernel of the space-time differential
   is (-a,-b,1). Cut the positive-flow domain g>0 at g=0.
   Its outward conormal is -dg. The signed image normal is therefore
   (a*g_u + b*g_v - g_t) times the oriented normal U × V.
   This includes the opposite jump across an inward fold.
   These local identities assume regular transverse intersections. -/
namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]
abbrev P (R : Type) := R × R × R
def cross (x y : P R) : P R :=
  (x.2.1*y.2.2-x.2.2*y.2.1, x.2.2*y.1-x.1*y.2.2, x.1*y.2.1-x.2.1*y.1)
def dot (x y : P R) : R := x.1*y.1+x.2.1*y.2.1+x.2.2*y.2.2
def vel (u v : P R) (a b : R) : P R :=
  (a*u.1+b*v.1,a*u.2.1+b*v.2.1,a*u.2.2+b*v.2.2)
theorem jump (u v ray : P R) (a b gu gv gt : R) :
    -gu * dot ray (cross v (vel u v a b)) -
    gv * dot ray (cross (vel u v a b) u) -
    gt * dot ray (cross u v) =
    (a*gu + b*gv - gt)*dot ray (cross u v) := by
  unfold dot cross vel
  grind

-- A positively oriented source edge and the same edge in the
-- opposite direction in its other incident face.
theorem crease (edge w ray : P R) (left right : R) :
    left * dot ray (cross edge w) + right * dot ray (cross w edge) =
    (left-right) * dot ray (cross edge w) := by
  unfold dot cross
  grind

-- In the line equations the spatial rows annihilate the ray. The
-- remaining pivot after eliminating u and v is minus the fold factor.
theorem pivot (a b du dv dt gu gv gt : R) :
    gu*du + gv*dv + gt*dt =
    gu*(du+a*dt) + gv*(dv+b*dt) - (a*gu+b*gv-gt)*dt := by
  grind
-- Eliminate the line distance with the first (cyclically dominant)
-- component. This minor retains the scale and sign of that component.
def px (d u : P R) := d.1*u.2.1 - d.2.1*u.1
def py (d u : P R) := d.1*u.2.2 - d.2.2*u.1
theorem minor (d u v : P R) :
    px d u * py d v - px d v * py d u = d.1 * dot d (cross u v) := by
  unfold px py dot cross
  grind

-- The projected contact Jacobian determines the signed jump without
-- solving for a,b in w = a u + b v near a source degeneracy.
theorem projectedJump (d u v w : P R) (gu gv gt : R) :
    -(gu * (px d v * py d w - px d w * py d v) +
      gv * (px d w * py d u - px d u * py d w) +
      gt * (px d u * py d v - px d v * py d u)) =
    d.1 * (-gu * dot d (cross v w) - gv * dot d (cross w u) -
           gt * dot d (cross u v)) := by
  rw [minor, minor, minor]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Clear the denominator n·ray from the differential of the local
-- graph. The projected axis plus its depth correction is tangent.
theorem lift (axis ray n : P R) :
    dot n (vel axis ray (dot n ray) (-(dot n axis))) = 0 := by
  unfold dot vel
  grind

-- One normal-plane Newton step for an intersection, multiplied by
-- the pivot det(a,b,t). The same step satisfies both chart equations.
theorem correction (a b t : P R) (r s : R) :
    let delta := vel (cross b t) (cross t a) r s
    let det := dot t (cross a b)
    dot a delta = r*det ∧ dot b delta = s*det ∧ dot t delta = 0 := by
  simp only [dot, vel, cross]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- On a coedge with parameter s, the two constraints are contact g
-- and the section plane h. At a cap the variables are u and v instead.
-- The tangent direction (gt,-gs) loses its section pivot exactly at
-- the singularity of the two-constraint corrector.
theorem trimCorrection (gs gt hs ht g h : R) :
    let det := hs*gt - ht*gs
    let ds := h*gt - g*ht
    let dt := g*hs - h*gs
    gs*gt + gt*(-gs) = 0 ∧ hs*gt + ht*(-gs) = det ∧
    gs*ds + gt*dt = g*det ∧ hs*ds + ht*dt = h*det := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At coalescing times on a cap and an incident edge, subtract the
-- common point on the cap and divide by the time separation. If
-- the limiting material velocity lies in the cap tangent span, its
-- normal speed vanishes. For two meeting edges the spanning vectors
-- are the two incident tangents instead.
theorem collapse (u v w : P R) (a b : R) (h : w = vel u v a b) :
    dot (cross u v) w = 0 := by
  rw [h]
  unfold dot cross vel
  grind

-- Differential of the additional scalar equation. The coedge
-- derivatives and the time derivative enter independently.
theorem collapseDerivative (u v w du dv dw : P R) :
    dot (cross du v) w + dot (cross u dv) w + dot (cross u v) dw =
    dot (cross v w) du + dot (cross w u) dv + dot (cross u v) dw := by
  unfold dot cross
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At height h on a cylinder, w is the velocity of the point on
-- the axis. A nonzero radius vector parallel to axis × w is
-- perpendicular to both axis and the velocity at the contact.
theorem cylinderContact (axis w omega : P R) (scale : R) :
    let d := cross axis w
    let radial : P R := (scale*d.1, scale*d.2.1, scale*d.2.2)
    dot axis radial = 0 ∧ dot radial (vel w (cross omega radial) 1 1) = 0 := by
  simp only [dot, vel, cross]
  grind

-- Plane contact is au+bv+c=0. Its other coordinate is the
-- projection -bu+av along the line. No division at a=b=0.
theorem planeContact (a b c s : R) :
    let d := a*a + b*b
    let u := -a*c - b*s
    let v := -b*c + a*s
    a*u + b*v + c*d = 0 ∧ -b*u + a*v = s*d := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At fixed source coordinates both the normal speed and its time
-- derivative separate into a source normal and moment contracted
-- with a time-dependent twist (respectively its derivative).
theorem momentPairing (p n v omega : P R) :
    dot n (vel v (cross omega p) 1 1) =
    dot n v + dot (cross p n) omega := by
  unfold dot vel cross
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At a coalescing edge return, the inverse trajectory in the
-- incident face has velocity (-a,-b,1). Its contact derivative
-- vanishes at a limiting double root. Clear the denominator |n|²
-- when recovering a and b from the surface partials.
theorem returnPivot (u v : P R) (a b gu gv gt : R)
    (h : gu * (-a) + gv * (-b) + gt = 0) :
    let w := vel u v a b
    let n := cross u v
    dot (cross w v) n * gu + dot (cross u w) n * gv = dot n n * gt := by
  have e : gt = a * gu + b * gv := by grind
  rw [e]
  simp only [dot, vel, cross]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At an edge pinch the nonzero edge tangent is parallel to the
-- material velocity. Each face containing the edge is in contact.
-- This local condition alone says nothing about exposure.
theorem pinchContact (u v : P R) (a b rate : R) :
    dot (cross u v) (vel (vel u v a b) (0,0,0) rate 0) = 0 := by
  unfold dot vel cross
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- A and B are the two projected homogeneous derivatives of a
-- rational patch. The correction to A_v is parallel to B. It
-- disappears in the derivative of the unnormalised normal.
theorem profileNormal (a b av bv : P R) (rate : R) :
    vel (cross (vel av b 1 rate) b) (cross a bv) 1 1 =
    vel (cross av b) (cross a bv) 1 1 := by
  simp only [cross,vel, Prod.mk.injEq]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- If two contact visits exchange time order at their shared edge,
-- both normals annihilate the same material velocity. For transverse
-- source faces the cross of the normals is an edge tangent.
theorem simultaneousContact (l r w : P R)
    (hl : dot l w = 0) (hr : dot r w = 0) :
    cross (cross l r) w = (0,0,0) := by
  have identity : cross (cross l r) w = vel r l (dot l w) (-(dot r w)) := by
    simp only [dot,vel,cross,Prod.mk.injEq]
    grind
  rw [identity,hl,hr]
  simp only [vel,Prod.mk.injEq]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Expand two double factors in a local defining function about the
-- first visit. d is the separation of the visit times. The quadratic
-- and cubic coefficients vanish together as d tends to zero for a
-- bounded smooth residual factor with bounded first derivative.
theorem doubleVisitJet (h d a b c : R) :
    h^2 * (h+d)^2 * (a+b*h+c*h^2) =
    (d^2*a)*h^2 + (2*d*a+d^2*b)*h^3 +
      h^4 * (a+(2*d+h)*b+(h+d)^2*c) := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At fixed generatrix distance v, reduce cone contact to one linear
-- equation in the unit radial vector. s and c are the sine and cosine
-- of the semi-angle. w is the velocity at the reference origin.
theorem coneContact (z r w omega : P R) (s c radius v : R)
    (angle : c*c+s*s=1) :
    dot (vel r z c (-s))
      (vel w (cross omega (vel r z (radius+s*v) (c*v))) 1 1)
    = dot r (vel w (cross omega z) c (v+s*radius)) - s*dot z w := by
  have identity :
      dot (vel r z c (-s))
        (vel w (cross omega (vel r z (radius+s*v) (c*v))) 1 1)
      = dot r (vel w (cross omega z) c ((c*c+s*s)*v+s*radius)) - s*dot z w := by
    unfold dot cross vel
    grind
  rw [identity, angle]
  grind

-- Two roots of q·r = d in an orthonormal plane. The two branches
-- have opposite signs of h with h² = |q|² - d².
theorem radialRoots (a b d h : R) (disc : h*h+d*d=a*a+b*b) :
    a*(d*a-h*b)+b*(d*b+h*a) = d*(a*a+b*b) ∧
    (d*a-h*b)^2+(d*b+h*a)^2 = (a*a+b*b)^2 := by
  have normSq : (d*a-h*b)^2+(d*b+h*a)^2 = (h*h+d*d)*(a*a+b*b) := by grind
  rw [normSq, disc]
  grind

-- In a chart with a C1 break at constant u, the two one-sided
-- derivatives of g may differ in u. They give the same tangent
-- component across the break. The jump is along its image.
theorem contactKnot (u v : P R) (gl gr gv : R) :
    vel (vel u v gv (-gl)) (vel u v gv (-gr)) 1 (-1)
      = vel v u (gr-gl) 0 := by
  simp only [vel,Prod.mk.injEq]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Diameter predictor for a translating circle. For u = v/speed
-- and speed * dt = radius, the leading and trailing points have
-- the same image at times t - dt and t + dt. The normal offset
-- may be any function even about t.
theorem diameterVisit (p u : P R) (speed dt radius : R)
    (flight : speed*dt = radius) :
    vel (vel p u 1 radius) (vel u u speed 0) 1 (-dt) =
    vel (vel p u 1 (-radius)) (vel u u speed 0) 1 dt := by
  rw [← flight]
  simp only [vel,Prod.mk.injEq]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- C1 source coedge, with the contact restricted to (s,t).
-- g has a common zero along the join. The one-sided fold factors
-- f need not agree. The derivative of one f along (gt,-gs) is
-- the signed pivot for that side, independently of the other.
theorem oneSidedFold (gs gt fs ft ds dt : R) :
    let dg := gs*ds + gt*dt
    let df := fs*ds + ft*dt
    let pivot := fs*gt - ft*gs
    gt*df - ft*dg = pivot*ds ∧ fs*dg - gs*df = pivot*dt := by
  dsimp
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Coordinates across the seam and along the bisector. For the
-- normal (s,c), advance by h*c across the seam. The depth solved
-- along the ray is -h*s and the total displacement has length h.
theorem wedgeProbe (s c h : R) (circle : c*c+s*s=1) :
    s*(h*c)+c*(-h*s)=0 ∧ (h*c)^2+(-h*s)^2=h^2 := by
  have e : (h*c)^2+(-h*s)^2 = h^2*(c*c+s*s) := by grind
  rw [e,circle]
  grind

-- The two normals of a cusp agree up to a negative scale.
-- At a fixed pose the signed speed vanishes simultaneously.
-- At that root the derivatives along the common edge have
-- opposite scales as well, even for nonconstant scale k.
theorem cuspRoot (g k dg dk : R) (root : g=0) :
    -k*g=0 ∧ -(dk*g+k*dg) = -k*dg := by
  grind
end ContactDegree

namespace ContactDegree

-- Order regular signed jumps from the negative to the positive
-- exterior. The marked jump leaves one layer. If the full cut is
-- balanced, its positive suffix alone determines exposure there.
theorem exteriorSuffix (before after : List Int)
    (balanced : (before ++ [-1] ++ after).sum = 0) :
    before.sum = 1 - after.sum ∧
    (before.sum = 1 ↔ (-after.sum) = 0) := by
  have split (a b : List Int) : (a ++ b).sum = a.sum + b.sum := by
    induction a with
    | nil => simp
    | cons x xs ih => simp [ih, Int.add_assoc]
  rw [split, split] at balanced
  simp at balanced
  omega

end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At a shared material point use a common first order tangent
-- frame. In that frame the local clearance on side i has jet
-- h - speed_i*s + fold_i*s^2/2 in the time shift s.
-- Stationarity eliminates s, without a square root in time.
theorem stationaryHeight (g k s h : R)
    (root : k*s = g) (surface : 2*h - 2*g*s + k*s*s = 0) :
    2*k*h = g*g := by
  grind

-- For two positive folds a^2 and b^2, select the branch with
-- opposite speeds g and f. Solve the linear factor b*g+a*f.
theorem opposedBranch (a b g f : R) (root : b*g + a*f = 0) :
    b*b*(g*g) = a*a*(f*f) := by
  have h : b*g = -(a*f) := by grind
  calc
    _ = (b*g)*(b*g) := by grind
    _ = _ := by rw [h]; grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- The planar displacement of an incident line has zero constant
-- term at the cap. Divide by the time shift before solving in u.
theorem lineReturn (h p q u : R) (root : q*u = -p) :
    h*p + h*q*u = 0 := by
  grind

-- For a quartic displacement with zero constant term the Simpson
-- average of its speed is exactly the displacement divided by h.
-- This identity stays regular even as h tends to zero.
theorem normalSpeed (a b c d y : R) :
    let speed := fun t => a + 2*b*t + 3*c*t*t + 4*d*t*t*t
    let h := 2*y
    h*(speed 0 + 4*speed y + speed h) =
      6*(a*h + b*h*h + c*h*h*h + d*h*h*h*h) := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- In a frame centred on the middle pose, put u = sin h, v = cos h,
-- d = y - h². The signed height at x = 0 is even in h.
-- Eliminate z between the height and its derivative. The first
-- identity supplies d away from the coalescence, the second verifies
-- the derivative without dividing by a small sine.
theorem planeDoubleVisit (h u v d z : R) (height : u*u*d + v*z = 0) :
    v*(2*u*v*d - 2*h*u*u - u*z) =
    (2*u*v*v + u*u*u)*d - 2*h*u*u*v := by
  have hz : v*z = -(u*u*d) := by grind
  calc
    _ = 2*u*v*v*d - 2*h*u*u*v - u*(v*z) := by grind
    _ = _ := by rw [hz]; grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Along a tangent trim the edge derivative and material velocity
-- are both in the face plane. The signed edge normal can vanish
-- while the face normal stays regular.
theorem edgeContactNormal (u v : P R) (a b c d : R) :
    cross (vel u v a b) (vel u v c d) =
    vel (cross u v) (0,0,0) (a*d-b*c) 0 := by
  unfold cross vel
  apply Prod.ext
  · grind
  apply Prod.ext <;> grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A vertex trace cannot change its incident speed order along
-- an exposed regular sector. At equality, straddling zero forces
-- simultaneous contact. For transverse faces this loses edge rank.
theorem vertexSpeedOrder (l r w : P R)
    (straddle : (dot l w ≤ 0 ∧ 0 ≤ dot r w) ∨
                (dot r w ≤ 0 ∧ 0 ≤ dot l w))
    (equal : dot l w - dot r w = 0) :
    cross (cross l r) w = (0,0,0) := by
  apply simultaneousContact <;> grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]
-- The transported plane speed at the earlier contact is g0.
-- The exact profile constraint is g0-c=0. The later contact
-- constraint is g1=0. Subtract the trapezoidal rule from the
-- four-panel Simpson approximation and add c/2. No division by
-- either small contact angle occurs in this identity.
theorem planeReturnBalance (g0 a b d g1 c h height : R) :
    let tangent := g1-g0+c
    let balance := h * (4*(a+d)+2*b-5*(g0+g1)+6*c) - 12*height
    g1 = tangent + (g0-c) ∧
    h*(g0+4*a+2*b+4*d+g1)-12*height =
      balance + 6*h*(g1+(g0-c)) := by
  grind

-- The corrected quadrature has no constant or linear term.
-- With h=4s, its leading contribution is quadratic in h.
theorem planeReturnCancellation (p q r k s : R) :
    let v := fun t => p+q*t+r*t^2+k*t^3
    4*(v s+v (3*s))+2*v (2*s)-5*(v 0+v (4*s)) =
        -32*s^2*(r+6*k*s) := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Two edge records for one parameterized material line need not
-- have the same incident faces. When the positive-flow indicators
-- are exchanged, their total jump is zero for every section.
theorem twinLineCancellation (edge w ray : P R) (l r : R) :
    (l * dot ray (cross edge w) + r * dot ray (cross w edge)) +
    (r * dot ray (cross edge w) + l * dot ray (cross w edge)) = 0 := by
  rw [crease, crease]
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- At an edge pinch the velocity w equals -rate times q'.
-- Simultaneously changing the edge parameter and time along
-- (rate,1) therefore leaves the world point fixed to first order.
-- The scalar Newton equation cancels the linearized normal speed.
theorem pinchCorrection (q w : P R) (rate h g gu gt : R)
    (pinch : vel q w rate 1 = (0,0,0))
    (step : (gt+rate*gu)*h = -g) :
    vel q w (rate*h) h = (0,0,0) ∧ g+gu*(rate*h)+gt*h = 0 := by
  unfold vel at *
  simp only [Prod.mk.injEq] at *
  grind

-- In scaled profile/time coordinates, project onto s=B*v-A*t.
-- The tangent (gt,-gv) projects to the same pivot used when
-- solving the contact equation along the complementary axis.
theorem obliqueContact (A B gv gt ds dr : R) :
    B*gt-A*(-gv) = A*gv+B*gt ∧
    gv*(B*ds+A*dr)+gt*(-A*ds+B*dr) =
      (B*gv-A*gt)*ds+(A*gv+B*gt)*dr := by
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A trim piece can change parity at (x,y) only if its endpoints
-- straddle y and at least one endpoint reaches x. Every ancestor
-- box of the piece must then pass the same half-open ray test.
theorem trimRayNode (x y x₁ y₁ x₂ y₂ lo hi right : R)
    (low : lo ≤ y₁ ∧ lo ≤ y₂) (high : y₁ ≤ hi ∧ y₂ ≤ hi)
    (endpoints : x₁ ≤ right ∧ x₂ ≤ right)
    (straddle : ¬(y < y₁ ↔ y < y₂))
    (reach : ¬(x₁ < x ∧ x₂ < x)) :
    lo ≤ y ∧ y < hi ∧ x ≤ right := by
  grind

-- Filtering by any conservative predicate preserves the number
-- of crossings, hence its parity, including on loops around holes.
theorem trimRayCount {α : Type} (keep hit : α → Bool)
    (safe : ∀ p, hit p = true → keep p = true) (pieces : List α) :
    ((pieces.filter keep).filter hit).length = (pieces.filter hit).length := by
  rw [List.filter_filter]
  have eq : (fun p => hit p && keep p) = hit := by
    funext p
    cases h : hit p with
    | false => simp
    | true => simp [safe p h]
  rw [eq]
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- Two coordinates suffice for a cap (u,v), a swept edge (u,t)
-- or a moving knot (free coordinate,t). Eliminate the zero third
-- column of the projection and the artificial constraint δ₃ = 0.
-- The same pivot detects singularities before any division.
theorem projectedStep (ax bx ay b_y r s : R) :
    let x : P R := (ax, bx, 0)
    let y : P R := (ay, b_y, 0)
    let e : P R := (0, 0, 1)
    let det := ax*b_y - bx*ay
    let du := b_y*r - bx*s
    let dv := ax*s - ay*r
    dot x (cross y e) = det ∧
    vel (cross y e) (cross e x) r s = (du, dv, 0) ∧
    ax*du + bx*dv = det*r ∧ ay*du + b_y*dv = det*s := by
  simp only [dot, cross, vel, Prod.mk.injEq]
  grind

-- The pivot is the oriented area of the tangent pair seen
-- along the section line. Its vanishing means tangency or rank loss.
theorem projectedArea (a b x y : P R) :
    dot x a * dot y b - dot x b * dot y a = dot (cross x y) (cross a b) := by
  unfold dot cross
  grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Project onto any axis perpendicular to the section ray. For each
-- material parameter let a,b bound its endpoint projections from below.
-- The two secant slopes (in normalized time) differ by at most c in
-- the upward direction. This is the only curvature hypothesis.
theorem chordLower (a b c t y l r dl dr : R) (ht : 0 ≤ t) (ht' : t ≤ 1)
    (left : a ≤ l) (right : b ≤ r)
    (toLeft : y = l + t*dl) (toRight : r = y + (1-t)*dr)
    (turn : dr-dl ≤ c) :
    (1-t)*a + t*b - c*t*(1-t) ≤ y := by
  have hl := OrderedRing.mul_le_mul_of_nonneg_left left (show 0 ≤ 1-t by grind)
  have hr := OrderedRing.mul_le_mul_of_nonneg_left right ht
  have ht₂ := OrderedRing.mul_le_mul_of_nonneg_left turn ht
  have ht₃ := OrderedRing.mul_le_mul_of_nonneg_left ht₂ (show 0 ≤ 1-t by grind)
  have h : (1-t)*l + t*r - (dr-dl)*t*(1-t) = y := by
    rw [toRight, toLeft]
    grind
  grind

-- An actual hit must lie in this band. A negative right hand side
-- rejects the full time slab, even if a uniform c/4 pad would keep it.
-- At equality keep the possible double root.
theorem projectedTimeBand (a b c t y : R) (curvature : 0 ≤ c)
    (lower : (1-t)*a + t*b - c*t*(1-t) ≤ y) (hit : y ≤ 0) :
    (2*c*t - (a-b+c))^2 ≤ (a-b+c)^2 - 4*c*a := by
  have h := OrderedRing.mul_le_mul_of_nonneg_left
    (show (1-t)*a + t*b - c*t*(1-t) ≤ 0 by grind) curvature
  grind

theorem excludeTimeSlab (a b c t y : R) (curvature : 0 ≤ c)
    (lower : (1-t)*a + t*b - c*t*(1-t) ≤ y)
    (negative : (a-b+c)^2 < 4*c*a) : 0 < y := by
  by_cases hit : y ≤ 0
  · have band := projectedTimeBand a b c t y curvature lower hit
    have := OrderedRing.sq_nonneg (a:=2*c*t - (a-b+c))
    grind
  · grind
end ContactDegree

namespace ContactDegree
open Lean.Grind
variable {R : Type} [CommRing R]

-- The transverse chart is s=F(v) with this numerator 3 F(v).
def stripCubic (v : R) := 3*v + v*(1-v)*(2*v-1)

theorem stripEnds : stripCubic (0:R) = 0 ∧ stripCubic (1:R) = 3 := by
  unfold stripCubic
  grind

-- At fixed oblique time, solve for the distance r along the first
-- unit direction (a,b). The transverse coordinate runs along (-b,a).
-- The coordinate change neither introduces nor removes a contact pivot.
theorem stripPivot (a b gu gv gt h k r v : R) (frame : a*a+b*b=1) :
    let dr := (gu-h*gt)*a + (gv-k*gt)*b
    let ds := (gv-k*gt)*a - (gu-h*gt)*b
    dr*a - ds*b = gu-h*gt ∧
    dr*b + ds*a = gv-k*gt ∧
    a*(b*r+a*stripCubic v)-b*(a*r-b*stripCubic v) = stripCubic v := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The secant slope of F lies in [2/3, 7/6]. This bounds inverse
-- amplification even for trim stations arbitrarily close to a rail.
theorem stripSecant (x y : R) (lo : 0 ≤ x) (order : x ≤ y) (hi : y ≤ 1) :
    2*(y-x) ≤ stripCubic y - stripCubic x ∧
    2*(stripCubic y - stripCubic x) ≤ 7*(y-x) := by
  have h : 0 ≤ y-x := by grind
  have a := OrderedRing.mul_nonneg lo (show 0 ≤ 1-x by grind)
  have b := OrderedRing.mul_nonneg (show 0 ≤ y by grind) (show 0 ≤ 1-y by grind)
  have d := OrderedRing.sq_nonneg (a:=y-x)
  have e := OrderedRing.sq_nonneg (a:=x+y-1)
  have := OrderedRing.mul_nonneg h (show 0 ≤ 3*x*(1-x)+3*y*(1-y)+(y-x)^2 by grind)
  have := OrderedRing.mul_nonneg h (show 0 ≤ 3*(x+y-1)^2+(y-x)^2 by grind)
  unfold stripCubic
  grind
end ContactDegree
