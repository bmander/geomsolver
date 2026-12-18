import Std

/- Material certificates from individual poses. A completely
   enclosed depth interval is useful even if the sweep has an
   unknown number of visits there. Assume an oriented source with
   one-sided material at a transverse crossing and no change of
   membership without crossing the boundary. -/
namespace PoseFill
open Lean.Grind

variable {D T O : Type} [CommRing D] [LE D] [LT D] [Std.IsLinearOrder D] [Std.LawfulOrderLT D] [OrderedRing D]

-- Read depth toward the material. For an exit use the opposite order.
-- The lower endpoint may differ on each line. The next possible wall
-- is bounded below by b uniformly, including unresolved supports.
theorem interior (inside wall : O → D → Prop) (r : O → D) (a b : D)
    (enter : ∀ o x, r o < x → ∃ y, r o < y ∧ y < x ∧ inside o y)
    (separate : ∀ o y x, y < x → inside o y → ¬inside o x →
      ∃ z, y ≤ z ∧ z ≤ x ∧ wall o z)
    (bound : ∀ o, r o ≤ a)
    (covered : ∀ o z, wall o z → z ≤ r o ∨ b ≤ z) :
    ∀ o x, a < x → x < b → inside o x := by
  intro o x lo hi
  have h := bound o
  obtain ⟨y,ry,yx,live⟩ := enter o x (by grind)
  apply Classical.byContradiction
  intro absent
  obtain ⟨z,yz,zx,w⟩ := separate o y x yx live absent
  have := covered o z w
  grind

def Filled (inside : T → O → D → Prop) (a b : D) : Prop :=
  ∀ o x, a < x → x < b → ∃ t, inside t o x

-- Require strict overlap. Merely touching at an open endpoint leaves
-- an uncovered slice. The pose can vary with the point.
theorem join (inside : T → O → D → Prop) (a b c d : D)
    (left : Filled inside a b) (right : Filled inside c d)
    (overlap : c < b) : Filled inside a d := by
  intro o x ax xd
  by_cases h : x < b
  · exact left o x ax h
  · exact right o x (by grind) xd

theorem buried (inside : T → O → D → Prop) (boundary : O → D → Prop)
    (material : ∀ t o x, inside t o x → ¬boundary o x)
    (a b l h : D) (core : Filled inside a b)
    (lo : a < l) (hi : h < b) :
    ∀ o x, l ≤ x → x ≤ h → ¬boundary o x := by
  intro o x lx xh
  obtain ⟨t,live⟩ := core o x (by grind) (by grind)
  exact material t o x live

-- Consecutive starts delimit all remaining possible jumps up
-- to the furthest active upper endpoint. Neither endpoint of the
-- closed slab is allowed to touch the open material boundary.
theorem slab (inside : T → O → D → Prop) (boundary : O → D → Prop)
    (material : ∀ t o x, inside t o x → ¬boundary o x)
    (a b start next reach stop : D) (core : Filled inside a b)
    (lo : a < start) (hi : stop < b)
    (shorter : stop = reach ∨ stop = next)
    (o : O) (x l h : D) (hit : l ≤ x ∧ x ≤ h)
    (begun : l ≤ start) (before : start ≤ x ∧ x ≤ next)
    (accounted : l ≤ start → h ≤ reach) :
    ¬boundary o x := by
  have := accounted begun
  exact buried inside boundary material a b start stop core lo hi o x before.1 (by grind)

-- Multiplicity-free bands contribute no finite bound. A prefix
-- known to precede all of them, or a suffix strictly after all of
-- them, can still determine the count at an isolated crossing.
theorem directions (start next first last z : D)
    (range : first ≤ z ∧ z ≤ last)
    (noStart : start < first → next ≤ first) :
    (start < first → next ≤ z) ∧ (last < start → z < start) := by
  grind

theorem oneSide (p q step n : Int) (balance : p + step + q = 0)
    (count : p = n ∨ -q = n+step) : p = n ∧ -q = n+step := by
  omega

theorem positiveSide (p q : Int) (balance : p + q = 0)
    (side : 0 < p ∨ q < 0) : 0 < p ∧ q < 0 := by
  omega

end PoseFill
