import Std

/- Completing a support cover after a parameter cut. All boxes name
   one generator on its smooth domain. Certificates hold for every
   origin in the current leaf. Nothing is inferred from a sampled hit. -/
namespace SupportRecovery
variable {O X : Type} (root : O → X → Prop)

structure Branch where
  box : X → Prop
  bound : X → Prop
  point : O → X
  existsAt : ∀ o, root o (point o)
  encloses : ∀ o, bound (point o)
  unique : ∀ o x, root o x → box x → x = point o

-- A branch certified on an enlarged domain covers every root of
-- the original fragment, even if its own root lies in a different
-- fragment at some origins.
theorem covers (b : Branch root) (pending : X → Prop)
    (inside : ∀ x, pending x → b.box x)
    (o : O) (x : X) (hp : pending x) (hr : root o x) :
    x = b.point o :=
  b.unique o x hr (inside x hp)

theorem same (a b : Branch root) (inside : ∀ x, a.bound x → b.box x) :
    ∀ o, a.point o = b.point o :=
  fun o => b.unique o _ (a.existsAt o) (inside _ (a.encloses o))

theorem different (a b : Branch root) (sep : ∀ x, a.bound x → ¬ b.bound x) :
    ∀ o, a.point o ≠ b.point o := by
  intro o eq
  have ha := a.encloses o
  rw [eq] at ha
  exact sep _ ha (b.encloses o)

-- Exact accounting: with no remaining obligations, the selected
-- branches enumerate the entire support set, once per preimage.
theorem complete {I : Type} (branches : I → Branch root)
    (covered : ∀ o x, root o x → ∃ i, (branches i).box x)
    (sep : ∀ i j, i ≠ j → ∀ x, (branches i).bound x → ¬ (branches j).bound x)
    (o : O) (x : X) :
    root o x ↔ ∃ i, x = (branches i).point o ∧
      ∀ j, x = (branches j).point o → i = j := by
  constructor
  · intro h
    obtain ⟨i,hi⟩ := covered o x h
    have eq := (branches i).unique o x h hi
    refine ⟨i,eq,?_⟩
    intro j hj
    by_cases e : i = j
    · exact e
    exact False.elim (different root _ _ (sep i j e) o (eq.symm.trans hj))
  · rintro ⟨i,eq,_⟩
    rw [eq]
    exact (branches i).existsAt o
-- A component may be committed separately if each added branch
-- misses all remaining boxes by its new bound. Separation of the
-- initial seeds alone is insufficient after recentering.
theorem detached {I : Type} (new : I → Branch root) (pending : X → Prop)
    (apart : ∀ i x, (new i).bound x → ¬ pending x)
    (o : O) (x : X) (left : pending x) :
    ∀ i, x ≠ (new i).point o := by
  intro i h
  rw [h] at left
  exact apart i _ ((new i).encloses o) left

end SupportRecovery
