import Std

/- Differential of a contact parameterized by (x,y)=(u,v)-shift(t).
   The scalar contact equation is G=0. Write a,b for shift velocity,
   and i,j,k for the partials of G. The nonzero pivot h has inverse w.
   These identities concern the exact linearization, not root existence
   or the numerical convergence of a corrector. -/
namespace ContactCorrespondence
open Lean.Grind
variable {R : Type} [CommRing R]

theorem tangent (a b i j k w x y : R)
    (regular : w * (k + i*a + j*b) = 1) :
    let t := -w * (i*x + j*y)
    i*(x+a*t) + j*(y+b*t) + k*t = 0 := by
  dsimp only
  have h := congrArg (fun z => z * (i*x + j*y)) regular
  grind

-- Componentwise chain rule. A,B,C are partials of the world map.
theorem push (a b i j w x y A B C : R) :
    let t := -w * (i*x + j*y)
    let D := C + a*A + b*B
    A*(x+a*t) + B*(y+b*t) + C*t =
      (A-w*i*D)*x + (B-w*j*D)*y := by
  dsimp only
  grind

-- Orthogonal projection of the correction onto the two tangent columns.
-- The Gram entries are aa, ab, bb. The two dot products against the
-- target displacement are ar and br.
theorem normal (aa ab bb ar br inv : R)
    (regular : inv * (aa*bb-ab*ab) = 1) :
    let x := inv * (bb*ar-ab*br)
    let y := inv * (aa*br-ab*ar)
    aa*x + ab*y = ar ∧ ab*x + bb*y = br := by
  dsimp only
  have a := congrArg (fun z => z*ar) regular
  have b := congrArg (fun z => z*br) regular
  grind

-- Any other correction has squared error equal to the projected
-- squared error plus the squared length of its change in the tangent plane.
def error (aa ab bb ar br rr x y : R) :=
  rr - 2*(ar*x+br*y) + aa*x*x + 2*ab*x*y + bb*y*y

theorem optimal (aa ab bb ar br rr x y r s : R)
    (normalX : aa*x + ab*y = ar) (normalY : ab*x + bb*y = br) :
    error aa ab bb ar br rr (x+r) (y+s) =
      error aa ab bb ar br rr x y + (aa*r*r + 2*ab*r*s + bb*s*s) := by
  unfold error
  rw [←normalX, ←normalY]
  grind

-- With one coordinate fixed, project the contact residual onto the two
-- remaining partials. Zero a partial to freeze a second coordinate.
theorem boundary (g i j w : R) (regular : w * (i*i+j*j) = 1) :
    g + i*(-w*g*i) + j*(-w*g*j) = 0 := by
  have h := congrArg (fun z => z*g) regular
  grind
end ContactCorrespondence
