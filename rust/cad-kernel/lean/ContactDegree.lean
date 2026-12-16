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
