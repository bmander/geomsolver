import Std

/- Local identities for the two circular contact charts. Components are
   expressed in an orthonormal frame at the centre of the source. -/
namespace RoundContact
open Lean.Grind
variable {R : Type} [CommRing R]

-- Rigid spin about the centre of a sphere drops out. This also applies
-- at the centre of the minor circle of a torus.
theorem spin (a b c x y z : R) :
    a*(y*c-z*b) + b*(z*a-x*c) + c*(x*b-y*a) = 0 := by grind

-- Two orthonormal directions perpendicular to the centre velocity give
-- a rational contact circle. Here a,b are their velocity projections.
theorem rationalSection (s a b : R) (e : a = 0) (f : b = 0) :
    (1-s^2)^2 + (2*s)^2 = (1+s^2)^2 ∧ (1-s^2)*a + 2*s*b = 0 := by grind

-- (x,y) is the major radial direction, (c,s) the minor one.
-- (a,b,d) is the centre velocity and (p,q,w) the body spin.
theorem torus (x y c s a b d p q w r : R) :
    c*x*(a-r*w*y) + c*y*(b+r*w*x) + s*(d+r*(p*y-q*x)) =
      c*(a*x+b*y)+s*(d+r*(p*y-q*x)) ∧
    c*(a*x+b*y)+s*(d+r*(p*y-q*x)) =
      (c*a-s*r*q)*x+(c*b+s*r*p)*y+s*d := by grind

-- The signed transverse derivative separates the roots of either
-- circle equation. This is the inverse of ContactDegree.radialRoots.
theorem recover (a b x y d h : R) (unit : x*x+y*y=1)
    (line : a*x+b*y=d) (derivative : a*y-b*x=h) :
    d*d+h*h=a*a+b*b ∧
    d*a-h*b=(a*a+b*b)*x ∧ d*b+h*a=(a*a+b*b)*y := by
  have identity : d*d+h*h=(a*a+b*b)*(x*x+y*y) := by grind
  rw [unit] at identity
  grind

-- Conserving the branch sign along a continuous visit requires the
-- discriminant to stay positive. A zero derivative is a chart boundary.
theorem branchPoint (a b x y d : R) (unit : x*x+y*y=1)
    (line : a*x+b*y=d) (stop : a*y-b*x=0) : d*d=a*a+b*b := by
  have := (recover a b x y d 0 unit line stop).1
  grind
end RoundContact

namespace RoundContact
open Lean.Grind
variable {R : Type} [CommRing R]

-- After dividing the squared derivative by A, the conic is
-- H² = (c+e*s)² + D*s². Use homogeneous parameters (x,y) so
-- evaluating the moving section never takes sqrt of a negative number.
theorem conic (x y D e : R) :
    let c := x*x-D*y*y-e*(2*x*y)
    let s := 2*x*y
    let h := x*x+D*y*y
    (c+e*s)^2 + D*s^2 = h^2 := by
  dsimp
  grind

theorem inverse (c s h D e : R) (onCurve : (c+e*s)^2 + D*s^2 = h^2) :
    let x := c+e*s+h
    (x*x-D*s*s-e*(2*x*s)) = 2*x*c ∧
    x*x+D*s*s = 2*x*h := by
  dsimp
  grind

theorem discriminant (a b d p q c s : R) :
    (a*c-q*s)^2+(b*c+p*s)^2-(s*d)^2 =
    (a*a+b*b)*c^2+2*(b*p-a*q)*c*s+(p*p+q*q-d*d)*s^2 := by grind
end RoundContact

/- Sewing at a singular edge return. The material velocity W runs
   along the edge tangent T. Thus any adjacent normal annihilating T
   also annihilates W, even if the adjoining face is curved. This is
   necessary for incidence. Actual trim membership is a separate check. -/
namespace ReturnSewing
open Lean.Grind
variable {R : Type} [CommRing R]

theorem tangent (a b c x y z k : R) (normal : a*x+b*y+c*z = 0) :
    a*(k*x)+b*(k*y)+c*(k*z) = 0 := by
  have := congrArg (fun t => k*t) normal
  grind

-- Split the neighbouring face's reversed coedge at p. The oriented
-- endpoint contributions cancel with those of the two child panels.
theorem splitBoundary (a b p : R) :
    (p-a)+(b-p) = b-a ∧ (p-a)+(b-p)+(p-b)+(a-p) = 0 := by grind

-- The old vertex is reused, and so splitting a trim and its incident
-- panel together preserves the Euler characteristic of the complex.
theorem euler (v e f : Int) : v-(e+1)+(f+1) = v-e+f := by omega

-- The recovered cap station stays at the same time. Bisecting the
-- free source coordinate retains orientation on both subintervals.
variable {K : Type} [CommRing K] [LE K] [LT K] [Std.IsLinearOrder K]
  [Std.LawfulOrderLT K] [OrderedRing K]
theorem ordered (a b m : K) (order : a < b) (mid : m+m = a+b) :
    a < m ∧ m < b := by grind
end ReturnSewing
