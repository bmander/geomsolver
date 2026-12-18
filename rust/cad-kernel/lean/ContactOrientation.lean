import Std

/- Orientation of the projected contact equations. Intervals around
   the three Jacobian rows need not be independent. Choose shears
   using any numerical approximation and bound the transformed rows
   over the entire box. -/
namespace ContactOrientation
open Lean.Grind

variable {R : Type} [CommRing R]

def det (a b c d e f g h i : R) : R :=
  a*(e*i-f*h) + b*(f*g-d*i) + c*(d*h-e*g)

theorem rotate (a b c d e f g h i : R) :
    det a b c d e f g h i = det d e f g h i a b c := by
  unfold det
  grind

theorem shear (a b c d e f g h i s t : R) :
    det a b c (d-s*a) (e-s*b) (f-s*c) (g-t*a) (h-t*b) (i-t*c) =
    det a b c d e f g h i := by
  unfold det
  grind

-- A regular subcover certifies each origin in its own chart.
-- No assumption that one branch label works throughout the parent.
-- At a common wall the two full ordered answers must agree when
-- evaluated at the same origin. This says nothing about matching
-- source identity outside the common domain.
theorem subcover {X B A : Type} (parent : X → Prop)
    (boxes : List B) (inside : B → X → Prop) (answer : X → A)
    (read : B → X → A)
    (cover : ∀ x, parent x → ∃ b ∈ boxes, inside b x)
    (cert : ∀ b ∈ boxes, ∀ x, inside b x → read b x = answer x) :
    ∀ x, parent x → ∃ b ∈ boxes, inside b x ∧
      read b x = answer x ∧ ∀ c ∈ boxes, inside c x → read b x = read c x := by
  intro x hx
  obtain ⟨b,hb,inB⟩ := cover x hx
  have a := cert b hb x inB
  exact ⟨b,hb,inB,a, fun c hc inC => a.trans (cert c hc x inC).symm⟩

end ContactOrientation
