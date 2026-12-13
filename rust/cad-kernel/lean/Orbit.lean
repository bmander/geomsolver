import Std

/- Circular fibres of a swept band. All coordinates are in the observer
   frame before undoing the observer rotation. -/
namespace Orbit
open Lean.Grind

section
variable {R : Type} [CommRing R]

-- Rotating the frame adds an angle to β, preserving the orbit.
theorem orbit (x y c s : R) (unit : c^2+s^2 = 1) :
    (c*x+s*y)^2 + (c*y-s*x)^2 = x^2+y^2 := by
  grind

-- Along one observer circle X' = -Y, Y' = X. A radial support
-- has equation r - k X = constant. At stationarity the offset
-- δ from the tool axis obeys this linear equation.
theorem silhouette (x y d r k delta : R) (offset : y = d + delta)
    (tangent : delta*x + k*y*r = 0) :
    delta*(x+k*r) = -k*d*r := by
  grind

-- The time graph is T = θ + (a r + b X + d) / c.
-- Multiplication by c r² clears the denominators.
theorem rate (x y delta z r a b c dr dt speed : R)
    (radial : dr*r = delta*x) (polar : dt*r^2 = -z*x)
    (graph : c*speed = c*dt+a*dr-b*y) :
    c*r^2*speed = -c*z*x+a*delta*x*r-b*y*r^2 := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- At a fixed β inverse spin subtracts t. Each angular lift
-- cuts out a single closed interval, clipped to the roll.
theorem strip (a b l h theta lift t : R) :
    (a ≤ t ∧ t ≤ b ∧ l ≤ theta-t+lift ∧ theta-t+lift ≤ h) ↔
    (a ≤ t ∧ theta-h+lift ≤ t ∧ t ≤ b ∧ t ≤ theta-l+lift) := by
  grind

-- A monotone strip between the clipped time graphs is connected.
-- Given the intermediate value property of the projected strip, its
-- image is precisely the interval between the least and greatest
-- endpoint angles. Each edge stays between its two endpoint values.
theorem image (inStrip : R → Prop) (lo hi : R) (edge : R → Prop)
    (limits : inStrip lo ∧ inStrip hi)
    (iv : ∀ x, lo ≤ x → x ≤ hi → inStrip x)
    (between : ∀ x, inStrip x → ∃ l h, edge l ∧ edge h ∧ l ≤ x ∧ x ≤ h)
    (extrema : ∀ x, edge x → lo ≤ x ∧ x ≤ hi) :
    inStrip lo ∧ inStrip hi ∧ ∀ x, inStrip x ↔ lo ≤ x ∧ x ≤ hi := by
  refine ⟨limits.1,limits.2,?_⟩
  intro x
  constructor
  · intro h
    obtain ⟨l,r,hl,hr,_,_⟩ := between x h
    have := extrema l hl
    have := extrema r hr
    grind
  · rintro ⟨a,b⟩
    exact iv x a b

-- Merging touching or overlapping images does not fill a hole.
theorem merge (a b c d x : R) (order : a ≤ c) (touch : c ≤ b) (far : b ≤ d) :
    (a ≤ x ∧ x ≤ b ∨ c ≤ x ∧ x ≤ d) ↔ (a ≤ x ∧ x ≤ d) := by
  grind
end
end Orbit
