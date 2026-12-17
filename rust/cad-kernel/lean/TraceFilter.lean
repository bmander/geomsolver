import Std

/- Excluding contributions from an implicit cylinder/spline cut.
   No claim that a particular component is the desired trace. -/
namespace TraceFilter
open Lean.Grind
variable {R : Type} [CommRing R]

-- In cylinder frame coordinates the angular test uses the direction
-- of the radial point, regardless of periodic lift. The ruling normal
-- can be computed from (x,y) without evaluating an inverse angle.
theorem radial (x y c s r : R)
    (hx : x = r*c) (hy : y = r*s) (unit : c*c+s*s = 1) :
    y*c-x*s = 0 ∧ x*c+y*s = r ∧ x*x+y*y = r*r := by
  rw [hx,hy]
  grind

-- Each component of the angular tangent is proportional to the
-- corresponding combination of the stored frame axes.
theorem tangent (x y c s r i j : R) (hx : x = r*c) (hy : y = r*s) :
    x*j-y*i = r*(c*j-s*i) := by
  rw [hx,hy]
  grind

-- All possible level-set hits in one direction can be treated at
-- once. For a continuous arc with regular crossings, count the
-- changes of side modulo two. This finite sign chain is the input
-- parity contract, not a differentiability claim about the trace.
def changes : Bool → List Bool → Bool
  | _, [] => false
  | a, b::xs => (a ^^ b) ^^ changes b xs

def last : Bool → List Bool → Bool
  | a, [] => a
  | _, b::xs => last b xs

theorem parity (a : Bool) (xs : List Bool) : changes a xs = (a ^^ last a xs) := by
  induction xs generalizing a with
  | nil => simp [changes,last]
  | cons b xs ih =>
    rw [changes,last,ih]
    cases a <;> cases b <;> simp

-- A complete outer cover of the implicit intersection may contain
-- many extraneous components. A universal property transfers to
-- every actual trace hit without deciding which component owns it.
theorem allHits {X B : Type} (hit : X → Prop) (box : B → X → Prop)
    (keep : B → Prop) (good : X → Prop)
    (cover : ∀ x, hit x → ∃ b, keep b ∧ box b x)
    (test : ∀ b, keep b → ∀ x, box b x → good x) :
    ∀ x, hit x → good x := by
  intro x h
  obtain ⟨b,k,hx⟩ := cover x h
  exact test b k x hx

-- If the candidate does not lie on the edge, its jump is zero.
-- If it does, agreement of both oriented flow signs suffices.
theorem noJump (belongs forward backward : Bool)
    (same : forward = backward) :
    (if belongs then (if forward then (1:Int) else 0) -
      (if backward then 1 else 0) else 0) = 0 := by
  subst backward
  simp
end TraceFilter
