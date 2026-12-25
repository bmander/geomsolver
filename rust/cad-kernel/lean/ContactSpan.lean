import Std

/- The ends of a missing material contact need not be close.
   At either source vertex follow a simple chain of incident
   sectors, starting on the edge wall and ending on the face. -/
namespace ContactSpan
variable {α : Type} [DecidableEq α]

def mark (p x : α) : Int := if p = x then 1 else 0
def flux (a b x : α) := mark a x - mark b x

def walk (a : α) (xs : List α) (b x : α) : Int :=
  match xs with
  | [] => flux a b x
  | h :: t => flux a h x + walk h t b x

theorem telescope (a : α) (xs : List α) (b x : α) :
    walk a xs b x = flux a b x := by
  induction xs generalizing a with
  | nil => rfl
  | cons h t ih =>
    rw [walk, ih]
    unfold flux
    omega

theorem forced (a b u v : α) (xs : List α) (distinct : a ≠ b)
    (balanced : ∀ x, walk a xs b x + flux u v x = 0) :
    u = b ∧ v = a := by
  have p := balanced a
  have q := balanced b
  rw [telescope] at p q
  simp only [mark, flux] at p q
  grind

end ContactSpan

namespace ContactSpan
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- In the orthonormal basis (edge tangent D, N × D, face normal N)
-- write the velocity as (a,b,c). At contact c vanishes. Orient the
-- opposite normal according to coedge use so its speed is h*b + k*c.
-- b is also N · (D × velocity). The outward wall and face normals
-- agree precisely on the positive side of the signed dihedral.
theorem oriented (b c h k : R) (contact : c = 0)
    (regular : b ≠ 0) :
    0 < (h*b+k*c)*b ↔ 0 < h := by
  have sq : 0 < b*b := by
    by_cases p : 0 < b
    · exact OrderedRing.mul_pos p p
    have n : 0 < -b := by grind
    have := OrderedRing.mul_pos n n
    grind
  rw [show (h*b+k*c)*b = h*(b*b) by grind]
  constructor
  · intro a
    by_cases pos : 0 < h
    · exact pos
    have := OrderedRing.mul_nonneg (show 0 ≤ -h by grind) (show 0 ≤ b*b by grind)
    grind
  · intro a
    exact OrderedRing.mul_pos a sq


-- Orient G by the sign of the time derivative. On a rectangle
-- containing two stations u and v, assume the restriction to v
-- increases at least m per unit time. The transverse bound only
-- needs to be evaluated at the original root time t.
def rising (g : R → R) (lo hi m : R) : Prop :=
  ∀ x y, lo ≤ x → x ≤ y → y ≤ hi → m*(y-x) ≤ g y - g x

-- If the transverse variation at t is smaller than m times
-- the available half-width, the next section brackets zero.
theorem bracket (g : R → R) (m k du t r : R)
    (slope : rising g (t-r) (t+r) m)
    (width : 0 ≤ r) (margin : k*du < m*r)
    (edge : -(k*du) ≤ g t ∧ g t ≤ k*du) :
    g (t-r) < 0 ∧ 0 < g (t+r) := by
  have left := slope (t-r) t (by grind) (by grind) (by grind)
  have right := slope t (t+r) (by grind) (by grind) (by grind)
  rw [show t-(t-r) = r by grind] at left
  rw [show t+r-t = r by grind] at right
  grind

-- A zero within that bracket obeys the continuation cone.
theorem cone (g : R → R) (lo hi m k du t s : R) (positive : 0 ≤ m)
    (slope : rising g lo hi m)
    (a : lo ≤ t ∧ t ≤ hi) (b : lo ≤ s ∧ s ≤ hi)
    (edge : -(k*du) ≤ g t ∧ g t ≤ k*du) (root : g s = 0) :
    m*(s-t) ≤ k*du ∧ m*(t-s) ≤ k*du := by
  by_cases h : t ≤ s
  · have p := slope t s a.1 h b.2
    have pos : 0 ≤ m*(s-t) := by
      exact OrderedRing.mul_nonneg (by assumption) (by grind)
    grind
  · have p := slope s t b.1 (by grind) a.2
    have pos : 0 ≤ m*(t-s) := by
      exact OrderedRing.mul_nonneg (by assumption) (by grind)
    grind

theorem uniqueTime (g : R → R) (lo hi m t s : R) (positive : 0 < m)
    (slope : rising g lo hi m)
    (a : lo ≤ t ∧ t ≤ hi) (b : lo ≤ s ∧ s ≤ hi)
    (first : g t = 0) (second : g s = 0) : t = s := by
  have p := cone g lo hi m 0 0 t s (by grind) slope a b (by grind) second
  by_cases h : t < s
  · have := OrderedRing.mul_pos positive (show 0 < s-t by grind)
    grind
  by_cases h' : s < t
  · have := OrderedRing.mul_pos positive (show 0 < t-s by grind)
    grind
  grind

end ContactSpan
