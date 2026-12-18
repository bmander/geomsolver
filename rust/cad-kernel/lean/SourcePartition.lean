import Std

/- A transverse ray in one surface chart gives an integer winding
   contribution per oriented trim use. Evaluate at a regular point
   off all trims. Validity of the input faces and their local winding
   rule are hypotheses. No bound on the number of extrema is needed
   for cancellation of opposite traversals of the same lift. -/
namespace SourcePartition

variable {E F : Type}

def tally (w : E → Int) : List E → Int
  | [] => 0
  | x :: xs => w x + tally w xs

theorem append (w : E → Int) (xs ys : List E) :
    tally w (xs ++ ys) = tally w xs + tally w ys := by
  induction xs with
  | nil => simp [tally]
  | cons x xs ih => simp [tally, ih, Int.add_assoc]

theorem reorder (w : E → Int) {xs ys : List E} (h : xs.Perm ys) :
    tally w xs = tally w ys := by
  induction h with
  | nil => rfl
  | cons _ _ ih => simp [tally, ih]
  | swap => simp [tally]; omega
  | trans _ _ a b => exact a.trans b

theorem flatten (w : E → Int) (uses : F → List E) (faces : List F) :
    tally w (faces.flatMap uses) = tally (fun f => tally w (uses f)) faces := by
  induction faces with
  | nil => rfl
  | cons f fs ih => simp [List.flatMap_cons, append, ih, tally]

def pairs (mate : E → E) (cuts : List E) := cuts.flatMap (fun e => [e,mate e])

theorem cancel (w : E → Int) (mate : E → E) (cuts : List E)
    (opposite : ∀ e ∈ cuts, w (mate e) = -w e) :
    tally w (pairs mate cuts) = 0 := by
  induction cuts with
  | nil => rfl
  | cons e es ih =>
    have z := ih (fun x hx => opposite x (by simp [hx]))
    have h := opposite e (by simp)
    change tally w (e :: mate e :: pairs mate es) = 0
    simp [tally, h, z]
    omega

-- Re-threading the wires may reorder retained uses but may not
-- drop any, including the complete inner loops of a patch.
theorem winding (w : E → Int) (uses : F → List E) (faces : List F)
    (mate : E → E) (cuts kept : List E)
    (account : (faces.flatMap uses).Perm (kept ++ pairs mate cuts))
    (opposite : ∀ e ∈ cuts, w (mate e) = -w e) :
    tally (fun f => tally w (uses f)) faces = tally w kept := by
  rw [← flatten, reorder w account, append, cancel w mate cuts opposite, Int.add_zero]

-- Count distinct *occurrences* before concluding uniqueness.
def hits (inside : F → Bool) : List F → Int
  | [] => 0
  | f :: fs => (if inside f then 1 else 0) + hits inside fs

theorem hitCount (w : E → Int) (uses : F → List E)
    (inside : F → Bool) (faces : List F)
    (localRule : ∀ f ∈ faces, tally w (uses f) = if inside f then 1 else 0) :
    tally (fun f => tally w (uses f)) faces = hits inside faces := by
  induction faces with
  | nil => rfl
  | cons f fs ih =>
    have h := ih (fun i hi => localRule i (by simp [hi]))
    simp only [tally, hits, localRule f (by simp), h]

theorem hitsNonneg (inside : F → Bool) (fs : List F) : 0 ≤ hits inside fs := by
  induction fs with
  | nil => simp [hits]
  | cons f fs ih => rw [hits]; split <;> omega

theorem none (inside : F → Bool) (fs : List F) (zero : hits inside fs = 0) :
    ∀ f ∈ fs, inside f = false := by
  induction fs with
  | nil => simp
  | cons f fs ih =>
    have := hitsNonneg inside fs
    rw [hits] at zero
    cases h : inside f <;> simp [h] at zero
    · simp [h]
      exact ih zero
    omega

theorem unique (inside : F → Bool) (fs : List F) (one : hits inside fs = 1) :
    ∃ f ∈ fs, inside f = true ∧ ∀ g ∈ fs, inside g = true → g = f := by
  induction fs with
  | nil => simp [hits] at one
  | cons f fs ih =>
    rw [hits] at one
    cases h : inside f <;> simp [h] at one
    · obtain ⟨g,hg,p,q⟩ := ih one
      exact ⟨g, by simp [hg], p, by grind⟩
    · have empty := none inside fs (by omega)
      exact ⟨f, by simp, h, by grind⟩

-- A rectangle's right side has winding one at any interior query
-- because its successive half-open height intervals telescope.
def step (above : E → Bool) (a b : E) : Int :=
  (if above b then 1 else 0) - (if above a then 1 else 0)

theorem split (above : E → Bool) (a b c : E) :
    step above a b + step above b c = step above a c := by
  unfold step
  omega

-- Assemble the cancellation and ownership steps on a regular
-- parameter. The unit-winding premise concerns the parent only.
theorem partition (w : E → Int) (uses : F → List E)
    (inside : F → Bool) (faces : List F) (mate : E → E) (cuts kept : List E)
    (account : (faces.flatMap uses).Perm (kept ++ pairs mate cuts))
    (opposite : ∀ e ∈ cuts, w (mate e) = -w e)
    (localRule : ∀ f ∈ faces, tally w (uses f) = if inside f then 1 else 0)
    (parent : tally w kept = 1) :
    ∃ f ∈ faces, inside f = true ∧ ∀ g ∈ faces, inside g = true → g = f := by
  apply unique
  rw [← hitCount w uses inside faces localRule,
      winding w uses faces mate cuts kept account opposite, parent]

-- Equal lifts of one oriented chart have the same normal and
-- velocity. A convex combination of the two normal speeds can
-- vanish only at a contact already accounted for on the parent.
open Lean.Grind
theorem commonSpeed {R : Type} [CommRing R] (a b t : R) (same : a=b) :
    ((1-t)*a + t*b = 0) ↔ a = 0 := by grind

-- Extend agreement off the trims to their closed images, even
-- at poles or internal cuts. The relation "around" can test any
-- neighborhood basis. The density hypotheses exclude isolated
-- fragments of a trim with no adjacent interior.
def inClosure {X U : Type} (around : X → U → Prop)
    (contains : U → X → Prop) (s : X → Prop) (x : X) : Prop :=
  ∀ u, around x u → ∃ y, contains u y ∧ s y

theorem closure {X U : Type} (around : X → U → Prop)
    (contains : U → X → Prop) (regular parent pieces : X → Prop)
    (dense : ∀ u, (∃ y, contains u y ∧ parent y) →
        ∃ y, contains u y ∧ regular y ∧ parent y)
    (dense' : ∀ u, (∃ y, contains u y ∧ pieces y) →
        ∃ y, contains u y ∧ regular y ∧ pieces y)
    (agree : ∀ y, regular y → (parent y ↔ pieces y)) (x : X) :
    inClosure around contains parent x ↔ inClosure around contains pieces x := by
  constructor
  · intro h u hu
    obtain ⟨y,c,r,p⟩ := dense u (h u hu)
    exact ⟨y,c,(agree y r).mp p⟩
  · intro h u hu
    obtain ⟨y,c,r,p⟩ := dense' u (h u hu)
    exact ⟨y,c,(agree y r).mpr p⟩

-- Transport through the same motion. Equality of occupied
-- interiors in body coordinates gives equality of the time union
-- before taking the final closure. No injectivity in time is needed.
theorem union {X T : Type} (inv : T → X → X) (a b : X → Prop)
    (body : ∀ p, a p ↔ b p) (x : X) :
    (∃ t, a (inv t x)) ↔ (∃ t, b (inv t x)) := by
  exact exists_congr (fun t => body (inv t x))

end SourcePartition
