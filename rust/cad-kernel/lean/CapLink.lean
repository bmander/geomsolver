import Std

/- Let E(u,t) be a material edge in motion. At a regular meeting
   with a fixed cap, projection of the intersection tangent onto
   the cap normal gives a du + b dt = 0, where a = n·E_u and
   b = n·E_t. Use increasing distance from the cap as time. -/
namespace CapLink
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem receding (a b du dt : R) (regular : 0 < b)
    (towardsTip : 0 < a*du) (tangent : a*du + b*dt = 0) :
    dt < 0 := by
  by_cases h : dt < 0
  · exact h
  have := OrderedRing.mul_nonneg (show 0 ≤ b by grind) (show 0 ≤ dt by grind)
  grind

/- H is signed cap height along a wall, with u increasing from
   base to tip and s increasing away from the cap time. This
   finite comparison also allows a zero initial derivative in u. -/
theorem ordered (H : R → R → R) (u v s t : R)
    (increase : ∀ x y z, x < y → H x z < H y z)
    (decrease : ∀ x y z, y ≤ z → H x z ≤ H x y)
    (first : H u s = 0) (second : H v t = 0) (order : u < v) :
    s < t := by
  have := increase u v s order
  by_cases h : t ≤ s
  · have := decrease v t s h
    grind
  grind

/- Both walls end at one material vertex. A strictly decreasing
   height along that orbit identifies the same event, even if the
   two walls use opposite source parameter orientations. -/
theorem sharedTip (L M : R → R → R) (u v s t : R)
    (orbit : ∀ r, L u r = M v r)
    (strict : ∀ x y, x < y → L u y < L u x)
    (left : L u s = 0) (right : M v t = 0) :
    s = t := by
  have h : L u t = 0 := by rw [orbit, right]
  by_cases a : s < t
  · have := strict s t a
    grind
  by_cases b : t < s
  · have := strict t s b
    grind
  grind
end CapLink
