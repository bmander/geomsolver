import Std

/- Trim exchange at common junctions. A port is an incident end at
   a matched vertex. Contract each stretch through unmatched vertices
   into its first-return map on ports. Use a side of the port for
   directed wire traversal. The hypotheses are local, and concern the
   two alternative stretches only. They do not require a whole model
   to have been successfully sewn. -/
namespace TrimExchange

variable {P : Type}

def choose (take : P → Bool) (a b : P → P) (p : P) :=
  if take p then b p else a p

-- Each component of the two-colour graph makes one decision.
-- Therefore the chosen partner at the far end chooses us back.
theorem paired (take : P → Bool) (a b : P → P)
    (left : ∀ p, take p = false → a (a p) = p ∧ take (a p) = false)
    (right : ∀ p, take p = true → b (b p) = p ∧ take (b p) = true)
    (p : P) : choose take a b (choose take a b p) = p := by
  cases e : take p with
  | false => simp [choose, e, (left p e).2, (left p e).1]
  | true => simp [choose, e, (right p e).2, (right p e).1]

-- After identifying a common cyclic star (reverse order AND sides
-- together), following a stretch and turning to the next sector is
-- invertible. No two directed paths consume the same outgoing port.
theorem successor (partner turn back : P → P)
    (pairs : ∀ p, partner (partner p) = p)
    (prev : ∀ p, back (turn p) = p)
    (next : ∀ p, turn (back p) = p) (p : P) :
    partner (back (turn (partner p))) = p ∧
    turn (partner (partner (back p))) = p := by
  simp [prev, next, pairs]

-- Count free ends in a component, including ends of every newly
-- selected internal arc. A component with no alternative is charged
-- its original cost on both sides.
def cost (f : Nat → Nat → Nat) (cs : List (Nat × Nat)) :=
  (cs.map (fun c => f c.1 c.2)).sum

theorem improvement (cs : List (Nat × Nat)) :
    cost min cs + cost (fun a b => a - b) cs = cost (fun a _ => a) cs := by
  induction cs with
  | nil => rfl
  | cons c cs ih =>
    simp only [cost, List.map_cons, List.sum_cons] at *
    omega

-- A covered station belongs to the strict interior of the occupied
-- ray interval even if each endpoint has error at most eps.
theorem interior (lo hi enter leave eps : Int)
    (left : enter ≤ lo + eps) (right : hi - eps ≤ leave)
    (a : lo < -eps) (b : eps < hi) : enter < 0 ∧ 0 < leave := by
  omega

-- A cap return has the same residual at two distinct times. Given
-- the first order remainder bound in units of the time separation,
-- its speed must be within the same bound. Integer scaling here lets
-- a caller use outward-rounded intervals, with positive separation.
theorem return_speed (step velocity err residual : Int)
    (separated : 0 < step) (root : residual = 0)
    (lower : step * (velocity - err) ≤ residual)
    (upper : residual ≤ step * (velocity + err)) :
    -err ≤ velocity ∧ velocity ≤ err := by
  subst residual
  constructor
  · apply Classical.byContradiction
    intro h
    have hn : velocity + err < 0 := by omega
    have := Int.mul_neg_of_pos_of_neg separated hn
    omega
  · apply Classical.byContradiction
    intro h
    have hp : 0 < velocity - err := by omega
    have := Int.mul_pos separated hp
    omega

-- Reversing a fan swaps each port's two incident sectors. Its
-- pre-turn becomes the post-turn in the reversed cyclic order.
theorem reverse_turn (turn prev flip : P → P)
    (back : ∀ p, prev (turn p) = p)
    (swap : ∀ p, flip (flip p) = p) (p : P) :
    flip (prev (flip (flip (turn p)))) = flip p := by
  simp [swap, back]

end TrimExchange
