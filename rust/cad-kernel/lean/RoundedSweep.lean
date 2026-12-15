import Std

/- A one-dimensional certificate for pruning time intervals of a rounded
   box sweep. Work in the moving box frame. Sum support over the three
   coordinates, then apply prune with the projected Taylor remainder. -/
namespace RoundedSweep
-- An isometric family carries a radius-r neighbourhood of a set to
-- the same neighbourhood of its sweep. Use the inverse motion on a
-- query, so the box stays axis-aligned. No smoothness is required.
theorem sweptOffset {T P D : Type} [LE D] (core : P → Prop) (roll : T → Prop)
    (move back : T → P → P) (distance : P → P → D) (r : D)
    (iso : ∀ t p x, distance (back t p) x = distance p (move t x)) (p : P) :
    (∃ t, roll t ∧ ∃ x, core x ∧ distance (back t p) x ≤ r) ↔
    (∃ y, (∃ t, roll t ∧ ∃ x, core x ∧ move t x = y) ∧ distance p y ≤ r) := by
  constructor
  · rintro ⟨t, ht, x, hx, h⟩
    rw [iso] at h
    exact ⟨move t x, ⟨t, ht, x, hx, rfl⟩, h⟩
  · rintro ⟨_, ⟨t, ht, x, hx, rfl⟩, h⟩
    rw [← iso] at h
    exact ⟨t, ht, x, hx, h⟩

open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- c is q clamped to [-h,h]. For *any* point x of the core interval
-- the same linear bound applies at a different query position p.
theorem support (h q c p x : R) (lo : -h ≤ x) (hi : x ≤ h)
    (clamp : c = q ∨ (c = h ∧ h ≤ q) ∨ (c = -h ∧ q ≤ -h)) :
    (q-c)^2 + 2*(q-c)*(p-q) ≤ (p-x)^2 := by
  have sign : 0 ≤ (q-c)*(c-x) := by
    rcases clamp with e | ⟨e,hq⟩ | ⟨e,hq⟩
    · subst c; grind
    · exact OrderedRing.mul_nonneg (by grind) (by grind)
    · have := OrderedRing.mul_nonneg (show 0 ≤ c-q by grind) (show 0 ≤ x-c by grind)
      grind
  have := OrderedRing.sq_nonneg (a:=p-x-(q-c))
  grind

-- d is squared core distance at the midpoint, v the derivative there,
-- m bounds the negative quadratic remainder and u bounds |v|.
theorem prune (d v m u t a best gap : R)
    (lo : -a ≤ t) (hi : t ≤ a) (vl : -u ≤ v) (vh : v ≤ u) (mm : 0 ≤ m)
    (bound : d + v*t - m*t^2 ≤ gap) (cut : best ≤ d - u*a - m*a^2) :
    best ≤ gap := by
  have sq := OrderedRing.mul_nonneg (show 0 ≤ a+t by grind) (show 0 ≤ a-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left (show t^2 ≤ a^2 by grind) mm
  have := OrderedRing.mul_nonneg (show 0 ≤ u+v by grind) (show 0 ≤ a+t by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ u-v by grind) (show 0 ≤ a-t by grind)
  grind

end RoundedSweep
