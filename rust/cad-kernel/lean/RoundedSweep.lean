import Std

/- Certificates for pruning time intervals of a moving convex offset.
   Work in the tool frame and bound the projected Taylor remainder. -/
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

-- For an arbitrary convex core, w is the displacement from the closest
-- core point c to the midpoint query. Every core point c-y is behind
-- its supporting plane. This gives the same lower bound at a query
-- shifted by d even if its closest feature has changed.
theorem convexSupport (a b c i j k x y z : R)
    (supporting : 0 ≤ a*x+b*y+c*z) :
    a^2+b^2+c^2 + 2*(a*i+b*j+c*k) ≤
      (a+i+x)^2+(b+j+y)^2+(c+k+z)^2 := by
  have := OrderedRing.sq_nonneg (a:=i+x)
  have := OrderedRing.sq_nonneg (a:=j+y)
  have := OrderedRing.sq_nonneg (a:=k+z)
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

-- p and q bound the excess of a moving vertex over an endpoint
-- support plane at either end of a time interval. The projection can
-- bow out between them by at most m*t*(1-t). This test still works
-- when one end is the supporting pose and its excess is exactly zero.
theorem capInterval (p q m t excess : R)
    (hp : p ≤ 0) (hq : q ≤ 0) (lo : 0 ≤ t) (hi : t ≤ 1)
    (chord : excess ≤ (1-t)*p+t*q+m*t*(1-t))
    (safe : p+q+m ≤ 0) : excess ≤ 0 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ -p by grind) (OrderedRing.sq_nonneg (a:=1-t))
  have := OrderedRing.mul_nonneg (show 0 ≤ -q by grind) (OrderedRing.sq_nonneg (a:=t))
  have w := OrderedRing.mul_nonneg lo (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ -(p+q+m) by grind) w
  grind

-- A round has normal in the positive cone of two or three unit
-- generators. Coefficients for a unit vector sum to at least one
-- by the triangle inequality. If each projection of the inverse
-- displacement clears loss, so does their combination. Here turn is
-- n · R n, so delta + radius * turn is the separation of the offset
-- point from the inset box support plane through its centre.
theorem roundSupport (a b c x y z loss radius turn delta : R)
    (ha : 0 ≤ a) (hb : 0 ≤ b) (hc : 0 ≤ c) (unit : 1 ≤ a+b+c)
    (nonneg : 0 ≤ loss) (hx : loss ≤ x) (hy : loss ≤ y) (hz : loss ≤ z)
    (project : delta = a*x+b*y+c*z) (rotation : radius*(1-turn) ≤ loss) :
    radius ≤ delta + radius*turn := by
  have := OrderedRing.mul_nonneg ha (show 0 ≤ x-loss by grind)
  have := OrderedRing.mul_nonneg hb (show 0 ≤ y-loss by grind)
  have := OrderedRing.mul_nonneg hc (show 0 ≤ z-loss by grind)
  have := OrderedRing.mul_nonneg nonneg (show 0 ≤ a+b+c-1 by grind)
  grind

-- Over each angular strip the slanted trim is deepest where sine
-- is smallest. Testing this depth encloses all generators in the strip.
theorem trimDepth (shallow deep lo s : R)
    (order : shallow ≤ deep) (mono : lo ≤ s) :
    deep + (shallow-deep)*s ≤ deep + (shallow-deep)*lo := by
  have := OrderedRing.mul_nonneg (show 0 ≤ deep-shallow by grind)
    (show 0 ≤ s-lo by grind)
  grind

end RoundedSweep
