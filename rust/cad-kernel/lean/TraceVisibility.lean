import Std

/- Local exposure of a regular, oriented seam. Signed jumps are ordered
   from negative to positive distance. These lemmas assume complete
   events on the part of the ray being used. -/
namespace TraceVisibility

def visible (left : List Int) (jump : Int) : Prop :=
  left.sum > 0 ∧ left.sum + jump = 0

private theorem sum_append (a b : List Int) :
    (a ++ b).sum = a.sum + b.sum := by
  induction a with
  | nil => simp
  | cons x xs ih => simp [ih, Int.add_assoc]

-- At an outward hit, geometry behind the witness is irrelevant.
-- The exit of any disjoint component ahead cancels its entry.
theorem suffix (left right : List Int)
    (closed : (left ++ [-1] ++ right).sum = 0) :
    visible left (-1) ↔ right.sum = 0 := by
  rw [sum_append, sum_append] at closed
  simp [visible] at *
  omega

-- When each ray has a last outward event in the band on a different
-- side, both local masks are determined without the omitted prefixes.
theorem opposite (a b : List Int)
    (ha : (a ++ [-1]).sum = 0) (hb : (b ++ [-1]).sum = 0)
    (i j : Nat) (hi : i < 2) (hj : j < 2) (distinct : i ≠ j) :
    visible a (-1) ∧ visible b (-1) ∧ ((i = 0 ∧ j = 1) ∨ (i = 1 ∧ j = 0)) := by
  rw [sum_append] at ha hb
  simp [visible] at *
  omega

open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Project the normal difference onto the unit direction of the ray.
-- A witness with dot > .999 differs from its unit normal by < .045.
-- A .05 margin therefore keeps the same orientation.
theorem transverse (a b c : R) (margin : 20*a > 1)
    (aligned : 1000*c > 999) (projection : (a-b)*(a-b) ≤ 2*(1-c)) :
    0 < b := by
  apply Classical.byContradiction
  intro h
  have hn : 0 ≤ 20*(a-b) - 1 := by grind
  have hp : 0 ≤ 20*(a-b) + 1 := by grind
  have := OrderedRing.mul_nonneg hn hp
  grind

-- A line hit inside the box at or above the lower cutoff survives
-- each slab, regardless of which way that coordinate is oriented.
theorem slab (o d t l h q : R)
    (low : l ≤ o + d*t) (high : o + d*t ≤ h) (keep : q ≤ t) :
    (0 ≤ d → o + d*q ≤ h) ∧ (d ≤ 0 → l ≤ o + d*q) := by
  constructor
  · intro hd
    have := OrderedRing.mul_nonneg hd (show 0 ≤ t-q by grind)
    grind
  · intro hd
    have := OrderedRing.mul_nonneg (show 0 ≤ -d by grind) (show 0 ≤ t-q by grind)
    grind

-- For unit normals a and b with dot product c, the ray
-- a + b + k(a - b) has these two positive normal components.
theorem skew (c k : R) (lower : -1 < c) (upper : c ≤ 1) (weight : 4*k = 1+c) :
    0 < 1+c+k*(1-c) ∧ 0 < 1+c-k*(1-c) := by
  have p : 0 ≤ k := by grind
  have h₁ := OrderedRing.mul_nonneg p (show 0 ≤ 1-c by grind)
  have h₂ := OrderedRing.mul_nonneg p (show 0 ≤ 1+c by grind)
  grind

-- A mesh stands off its source by at most a sag. A point it puts deeper
-- than that and a radius has the source about it for the whole radius, so
-- a pose that holds it covers whatever a probe within the radius could show.
theorem held (mesh source sag radius reach there : R)
    (stands : source ≤ mesh + sag) (deep : mesh < -(radius + sag))
    (near : reach ≤ radius) (lipschitz : there ≤ source + reach) :
    there < 0 := by grind

-- In the overlap of two swept components, crossing the two outward
-- sheets in succession takes the degree from two to one to zero.
-- Count the distant events backwards starting from the exterior.
def fromOutside : List Int → Int
  | [] => 0
  | h :: t => fromOutside t - h

theorem reverseDepth (events : List Int) :
    fromOutside events = -events.sum := by
  induction events with
  | nil => simp [fromOutside]
  | cons x xs ih =>
    simp only [fromOutside, List.sum_cons, ih]
    omega

theorem doubleExit (left right : List Int)
    (closed : (left ++ [-1,-1] ++ right).sum = 0)
    (clear : fromOutside right = 0) :
    left.sum = 2 ∧ ¬visible left (-1) ∧ visible (left ++ [-1]) (-1) := by
  rw [reverseDepth] at clear
  rw [sum_append, sum_append] at closed
  unfold visible
  rw [sum_append]
  simp at *
  omega

-- A disjoint component contributes zero, but a component still
-- covering the candidate at the end of the scan blocks the exit.
theorem buried (left right : List Int)
    (closed : (left ++ [-1] ++ right).sum = 0)
    (covered : fromOutside right > 0) : ¬visible left (-1) := by
  rw [reverseDepth] at covered
  rw [suffix left right closed]
  omega

-- Membership is a property of the point. So where one complete section has
-- its origin inside, a second through the same origin that also counts a
-- layer over the witness needs no search for what would uncover it.
theorem agreed (inside depth : Int) (same : depth = inside)
    (deep : inside > 0) : depth ≠ 0 := by omega

-- A departure trial treats a failed visibility query as no point.
-- The check may keep or discard its input, but cannot move it.
theorem departure {α : Type} (inside exposed : α → Bool) (trial : Option α) :
    (trial.filter exposed).filter inside =
    (trial.filter inside).filter exposed := by
  cases trial with
  | none => rfl
  | some x =>
    cases hi : inside x <;> cases he : exposed x <;>
      simp [Option.filter, hi, he]

end TraceVisibility
