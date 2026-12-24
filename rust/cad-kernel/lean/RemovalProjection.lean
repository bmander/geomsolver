import GridElimination

/- A deleted knot imposes one homogeneous equation w·p=0 per scalar
   response (GridElimination.telescope). The least-squares residual
   changes in a single direction shared by all responses. -/
namespace RemovalProjection
open Lean.Grind GridElimination
variable {R : Type} [CommRing R]

def dot (a b : Nat → R) (m : Nat) := sum (fun i => a i * b i) m

theorem update (a b d : Nat → R) (c : R) (m : Nat) :
    dot a (fun i => b i - c * d i) m = dot a b m - c * dot a d m := by
  unfold dot
  induction m with
  | zero => simp only [sum]; grind
  | succ m ih => simp only [sum, ih]; grind

-- If H d = w for the Gram matrix H, take c = (w·p)/(w·d).
theorem feasible (w p d : Nat → R) (c : R) (m : Nat)
    (ratio : c * dot w d m = dot w p m) :
    dot w (fun i => p i - c * d i) m = 0 := by
  rw [update,ratio]; grind

theorem predicted (a p d : Nat → R) (c y : R) (m : Nat) :
    dot a (fun i => p i - c * d i) m - y =
    (dot a p m - y) - c * dot a d m := by
  rw [update]; grind

theorem square (e r : Nat → R) (m : Nat) :
    dot (fun i => e i + r i) (fun i => e i + r i) m =
      dot e e m + 2 * dot r e m + dot r r m := by
  unfold dot
  induction m with
  | zero => simp only [sum]; grind
  | succ m ih => simp only [sum,ih]; grind

-- e is the full residual, a is the sampled response to d, r the
-- sampled difference between the candidate and any feasible competitor.
-- The normal equations give r·e=0. H d=w and w·(competitor-candidate)=0
-- give r·a=0. Absorb square roots of sample weights into the rows.
theorem optimal (e a r : Nat → R) (c : R) (m : Nat)
    (normal : dot r e m = 0) (tangent : dot r a m = 0) :
    let s := fun i => e i - c * a i
    dot (fun i => s i + r i) (fun i => s i + r i) m =
      dot s s m + dot r r m := by
  dsimp only
  rw [square,update r,normal,tangent]; grind

end RemovalProjection
