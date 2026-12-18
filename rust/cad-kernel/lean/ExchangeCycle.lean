import Std

/- Local continuation across a shared origin wall. The endpoints may
   use different transverse directions. Side labels are transported by
   the permutation of the two support identities, never by proximity. -/
namespace ExchangeCycle

-- An order interval on one chart need not be the same order interval
-- on the other. Swapping both names and sectors preserves the visit
-- indexed by its position in the current order.
theorem sectors (slot side swap : Bool) :
    ((slot ^^ side) ^^ swap) = (slot ^^ (side ^^ swap)) := by
  cases slot <;> cases side <;> cases swap <;> decide

-- A list records whether each glued pair reverses names. A labeled
-- loop must transport both names back to their initial slots.
def follow (slot : Bool) : List Bool → Bool
  | [] => slot
  | s :: ss => follow (slot ^^ s) ss

theorem transport (slot : Bool) (xs : List Bool) :
    follow slot xs = (slot ^^ follow false xs) := by
  induction xs generalizing slot with
  | nil => cases slot <;> rfl
  | cons s ss ih =>
    rw [follow, follow, ih (slot ^^ s), ih (false ^^ s)]
    cases slot <;> cases s <;> simp

theorem closes (xs : List Bool) :
    (∀ slot, follow slot xs = slot) ↔ follow false xs = false := by
  constructor
  · exact fun h => h false
  · intro h slot
    rw [transport slot xs, h]
    cases slot <;> rfl

-- An oriented arc is identified by its entering end. Follow the arc
-- to the opposite end, then take its (partial) reciprocal wall link.
variable {E : Type} (other : E → E) (mate : E → Option E)
def step (x : E) : Option E := mate (other x)

variable (flip : ∀ x, other (other x) = x)
  (reciprocal : ∀ x y, mate x = some y → mate y = some x)

include flip reciprocal
theorem backwards (x y : E) (h : step other mate x = some y) :
    step other mate (other y) = some (other x) := by
  unfold step
  rw [flip]
  exact reciprocal _ _ h

-- A chain cannot enter an existing cycle via a different predecessor.
theorem previous (x y z : E) (hx : step other mate x = some z)
    (hy : step other mate y = some z) : x = y := by
  have a := reciprocal _ _ hx
  have b := reciprocal _ _ hy
  rw [a] at b
  have eq := congrArg other (Option.some.inj b)
  simpa only [flip] using eq
omit flip reciprocal

def walk (x : E) : Nat → Option E
  | 0 => some x
  | n+1 => (walk x n).bind (step other mate)

-- A repeated oriented arc closes back at the start, even if links
-- elsewhere in the arrangement are missing.
include flip reciprocal in
theorem repeated (x : E) (i n : Nat) (z : E)
    (a : walk other mate x i = some z)
    (b : walk other mate x (n+i) = some z) :
    walk other mate x n = some x := by
  induction i generalizing z with
  | zero =>
    rw [walk] at a
    rw [← Option.some.inj a] at b
    exact b
  | succ i ih =>
    rw [walk] at a
    rw [Nat.add_succ,walk] at b
    cases h : walk other mate x i with
    | none => simp [h] at a
    | some u =>
      cases k : walk other mate x (n+i) with
      | none => simp [k] at b
      | some v =>
        rw [h] at a
        rw [k] at b
        have eq := previous other mate flip reciprocal u v z a b
        subst v
        exact ih u h k
end ExchangeCycle
