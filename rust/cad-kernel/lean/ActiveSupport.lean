import Std

/- Raw support can include continua or endpoint roots with no
   contribution to the degree. Preserve the raw cover. For a
   material query only, discharge a whole parameter box by proving
   none of its possible roots contributes. -/
namespace ActiveSupport

-- X includes the origin, generator and full preimage. A visit
-- touching two boxes need not be assigned to one by this filter.
theorem complete {X B : Type} (root live isolated : X → Prop)
    (pending : List B) (inside : X → B → Prop)
    (cover : ∀ x, root x → isolated x ∨ ∃ b ∈ pending, inside x b)
    (inactive : ∀ b ∈ pending, ∀ x, inside x b → root x → ¬live x)
    (x : X) (h : root x) : live x ↔ isolated x ∧ live x := by
  constructor
  · intro a
    cases cover x h with
    | inl yes => exact ⟨yes, a⟩
    | inr left =>
      obtain ⟨b,hb,hx⟩ := left
      exact False.elim (inactive b hb x hx h a)
  · exact And.right

-- For any finite list of regular visits and any depth cut,
-- deleting a zero-weight visit preserves the coverage. The
-- assumption on a box must hold even if the ray misses its centre.
theorem coverage {X : Type} (weight : X → Int) (retain cut : X → Bool)
    (zero : ∀ x, retain x = false → weight x = 0) (xs : List X) :
    ((xs.filter retain).map fun x => if cut x then weight x else 0).sum =
      (xs.map fun x => if cut x then weight x else 0).sum := by
  induction xs with
  | nil => rfl
  | cons a xs ih =>
    cases h : retain a with
    | false => simp [h, ih, zero a h]
    | true => simp [h, ih]

-- The signed density of an edge is the difference of its incident
-- forward and reverse face labels. The same equation applies to a
-- crease between adjacent spline spans.
def jump (forward reverse : Bool) : Int :=
  (if forward then 1 else 0) - (if reverse then 1 else 0)

theorem vanishes (f r : Bool) : jump f r = 0 ↔ f = r := by
  cases f <;> cases r <;> decide

end ActiveSupport
