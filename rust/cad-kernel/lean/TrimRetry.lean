import Std

/- A candidate is scored only after interval completion and branch ordering.
   Errors in an optional retry leave the incumbent untouched. -/
namespace TrimRetry

structure Score where
  ends : Nat
  wires : Nat
  deriving DecidableEq

def better (a b : Score) : Prop :=
  a.ends < b.ends ∨ (a.ends = b.ends ∧ a.wires < b.wires)

instance (a b : Score) : Decidable (better a b) := by unfold better; infer_instance

def select (best : Score) : Option Score → Score
  | none => best
  | some trial => if better trial best then trial else best

theorem stable (best trial : Score) (h : ¬ better trial best) :
    select best (some trial) = best := by simp [select,h]

theorem minimum (best : Score) (xs : List (Option Score)) (x : Score)
    (hx : x = best ∨ some x ∈ xs) :
    ¬ better x (xs.foldl select best) := by
  induction xs generalizing best x with
  | nil => simp [better, show x = best from by simpa using hx]
  | cons a xs ih =>
    simp only [List.foldl_cons]
    simp only [List.mem_cons] at hx
    have h := ih (select best a) (select best a) (.inl rfl)
    rcases hx with rfl | hax | hxs
    · cases a with
      | none => exact h
      | some y =>
        by_cases c : better y x <;> simp only [select, c, if_true, if_false] at h ⊢ <;> unfold better at * <;> omega
    · subst a
      by_cases c : better x best <;> simp only [select, c, if_true, if_false] at h ⊢ <;> unfold better at * <;> omega
    · exact ih _ _ (.inr hxs)

theorem closed_absorbs (xs : List (Option Score)) :
    xs.foldl select ⟨0,0⟩ = ⟨0,0⟩ := by
  have h := minimum ⟨0,0⟩ xs ⟨0,0⟩ (.inl rfl)
  generalize xs.foldl select ⟨0,0⟩ = s at *
  cases s
  simp [better] at *
  omega

/- A retry grows the neighborhood of the open arcs through two
   incident stars. Keep every old arc on each expansion. This
   argument is about reachability, not the completeness of sampling. -/
section
variable {Arc : Type} (joins : Arc → Arc → Prop)

def expand (active : Arc → Prop) (x : Arc) : Prop :=
  active x ∨ ∃ a, active a ∧ joins a x

theorem two_rings (openArc : Arc → Prop) (x : Arc) :
    expand joins (expand joins openArc) x ↔
      openArc x ∨ (∃ a, openArc a ∧ joins a x) ∨
      ∃ a b, openArc a ∧ joins a b ∧ joins b x := by
  constructor
  · rintro (h | ⟨b, (hb | ⟨a, ha, hab⟩), hbx⟩)
    · exact h.elim Or.inl (fun h => .inr (.inl h))
    · exact .inr (.inl ⟨b, hb, hbx⟩)
    · exact .inr (.inr ⟨a, b, ha, hab, hbx⟩)
  · rintro (h | h | ⟨a, b, ha, hab, hbx⟩)
    · exact .inl (.inl h)
    · exact .inl (.inr h)
    · exact .inr ⟨b, .inr ⟨a, ha, hab⟩, hbx⟩
end

/- Only accept a local exchange after the merged graph is closed.
   Otherwise run the unchanged retry sequence from the original best. -/
def localFirst (best : Score) (trial : Option Score)
    (remaining : List (Option Score)) : Score :=
  if trial = some ⟨0,0⟩ then ⟨0,0⟩ else remaining.foldl select best

theorem local_preserves_closure (best : Score) (trial : Option Score)
    (remaining : List (Option Score)) (h : remaining.foldl select best = ⟨0,0⟩) :
    localFirst best trial remaining = ⟨0,0⟩ := by
  simp [localFirst,h]

end TrimRetry
