import CurveGuard

/- A surface residual decomposed as a plane plus a tensor remainder.
   On the trim the plane is one scalar polynomial, with the *same*
   parameter in its two UV coordinates. -/
namespace JointFit
open Lean.Grind GraphSew TensorReduction CurveGuard
variable {R : Type} [CommRing R]

def ramp (d : R) : Nat → R
  | 0 => 0
  | n+1 => ramp d n + d

theorem linear (t a d : R) (n i : Nat) :
    eval t (fun j => a + ramp d j) n i =
      a + ramp d i + t*ramp d n := by
  induction n generalizing i with
  | zero => simp only [eval,ramp]; grind
  | succ n ih => rw [eval,ih,ih]; simp only [blend,ramp]; grind

def plane (a b c : R) (i j : Nat) := c + ramp a i + ramp b j

theorem affine (u v a b c : R) (m n : Nat) :
    patch u v (plane a b c) m n = c + u*ramp a m + v*ramp b n := by
  have row (i : Nat) : eval v (plane a b c i) n 0 =
      (c + v*ramp b n) + ramp a i := by
    unfold plane
    rw [linear,ramp]
    grind
  unfold patch
  simp only [row]
  rw [linear,ramp]
  grind

theorem minus (u v : R) (p q : Nat → Nat → R) (m n : Nat) :
    patch u v p m n - patch u v q m n =
    patch u v (fun i j => p i j - q i j) m n := by
  unfold patch
  rw [SeamReduction.difference]
  simp only [SeamReduction.difference]

theorem along (t a b c : R) (x y : Nat → R) (d i : Nat) :
    eval t (fun j => c + x j*a + y j*b) d i =
    c + eval t x d i * a + eval t y d i * b := by
  induction d generalizing i with
  | zero => rfl
  | succ d ih => simp only [eval, ih, blend]; grind

def dot (w p : Nat → R) : Nat → R
  | 0 => 0
  | n+1 => dot w p n + w n*p n

theorem signedUpdate (w p plus neg : Nat → R) (n : Nat) :
    dot w (fun j => p j + (plus j - neg j)) n =
      dot w p n + (dot w plus n - dot w neg n) := by
  induction n with
  | zero => simp only [dot]; grind
  | succ n ih => simp only [dot,ih]; grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A row can evaluate an interior or a boundary point. The same
-- correction variables can be used with different row widths.
theorem slab (w p plus neg : Nat → R) (target width : R) (n : Nat) :
    let rhs := target - dot w p n
    let change := dot w plus n - dot w neg n
    let err := dot w (fun j => p j + (plus j - neg j)) n - target
    (change ≤ width + rhs ∧ -change ≤ width - rhs) ↔
      (-width ≤ err ∧ err ≤ width) := by
  dsimp only
  rw [signedUpdate]
  grind

-- For a point in the clipped rectangle, x and y are its re-scaled
-- pcurve polygons. Their controls need not lie inside the box.
theorem correlated (t a b c low high e : R) (x y : Nat → R)
    (p : Nat → Nat → R) (d m n : Nat)
    (ht : 0 ≤ t ∧ t ≤ 1)
    (hx : 0 ≤ eval t x d 0 ∧ eval t x d 0 ≤ 1)
    (hy : 0 ≤ eval t y d 0 ∧ eval t y d 0 ≤ 1)
    (rem : ∀ i j, i ≤ m → j ≤ n →
      low ≤ p i j - plane a b c i j ∧ p i j - plane a b c i j ≤ high)
    (arc : ∀ i, i ≤ d →
      -e-low ≤ c + x i*ramp a m + y i*ramp b n ∧
       c + x i*ramp a m + y i*ramp b n ≤ e-high) :
    let val := patch (eval t x d 0) (eval t y d 0) p m n
    (0-e) ≤ val ∧ val ≤ e := by
  let u := eval t x d 0
  let v := eval t y d 0
  have h : low ≤ patch u v p m n - patch u v (plane a b c) m n ∧
      patch u v p m n - patch u v (plane a b c) m n ≤ high := by
    rw [minus]
    unfold patch
    apply hull _ _ _ _ _ _ hx.1 hx.2
    intro i _ hi
    apply hull _ _ _ _ _ _ hy.1 hy.2
    intro j _ hj
    exact rem i j (by omega) (by omega)
  rw [affine] at h
  have g := hull t (-e-low) (e-high) (fun i => c+x i*ramp a m+y i*ramp b n)
    d 0 ht.1 ht.2 (by intros; apply arc; omega)
  rw [along] at g
  unfold u v at h
  dsimp only
  grind
end JointFit
