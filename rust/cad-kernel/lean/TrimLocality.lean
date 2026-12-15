import Std

/- A nearby edge in space need not be a local boundary in a surface
   chart. Arithmetic for Located::face_place in src/query.rs. -/
namespace TrimLocality
open Lean.Grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- X(h) = S(q + h (uv-q)), w = X'(0), c = p - X(0).
-- If w·c is negative and the secant is close enough to w, the
-- segment in parameter space starts by leaving the closed ball
-- about p through the closest edge. Here a is (X(h)-X(0))/h.
theorem away (cx cy cz wx wy wz ax ay az h : R)
    (back : wx*cx + wy*cy + wz*cz < 0)
    (close : 2*((ax-wx)*cx + (ay-wy)*cy + (az-wz)*cz) ≤ -(wx*cx + wy*cy + wz*cz))
    (step : 0 < h) :
    cx^2 + cy^2 + cz^2 < (cx-h*ax)^2 + (cy-h*ay)^2 + (cz-h*az)^2 := by
  have neg : ax*cx + ay*cy + az*cz < 0 := by grind
  have prod := OrderedRing.mul_pos step (show 0 < -(ax*cx + ay*cy + az*cz) by grind)
  have := OrderedRing.sq_nonneg (a:=h*ax)
  have := OrderedRing.sq_nonneg (a:=h*ay)
  have := OrderedRing.sq_nonneg (a:=h*az)
  grind

-- A sufficient condition for locality. If every point after departure
-- stays in the open ball free of trims, the segment cannot hit any
-- boundary. Apply with X(h) = S(q+h(uv-q)) for 0 < h ≤ 1.
theorem noCrossing {I U : Type} (path : I → U) (dist2 : U → R)
    (boundary : U → Prop) (r2 : R)
    (nearest : ∀ x, boundary x → r2 ≤ dist2 x)
    (inside : ∀ h, dist2 (path h) < r2) : ∀ h, ¬ boundary (path h) := by
  intro h hit
  have := nearest _ hit
  have := inside h
  grind

-- A trim and a polygonal replacement agree in winding when a
-- continuous deformation between them misses the query. S may
-- be non-injective. Even if other parameters map to p, a spatial
-- clearance argument excludes the query parameters themselves.
def sq (x y : R × R × R) : R :=
  (x.1-y.1)^2 + (x.2.1-y.2.1)^2 + (x.2.2-y.2.2)^2

-- Allow both the inverse and the trim to have error. Each is
-- allocated half the clearance, with one strict inequality.
theorem separated (p q e : R × R × R) (r2 : R)
    (gap : r2 ≤ sq p e) (foot : 4 * sq p q ≤ r2) :
    ¬ (4 * sq q e < r2) := by
  unfold sq at *
  have := OrderedRing.sq_nonneg (a:=p.1+e.1-2*q.1)
  have := OrderedRing.sq_nonneg (a:=p.2.1+e.2.1-2*q.2.1)
  have := OrderedRing.sq_nonneg (a:=p.2.2+e.2.2-2*q.2.2)
  grind

theorem clear {U I : Type} (S : U → R × R × R) (uv : U) (p : R × R × R)
    (edge : I → R × R × R) (deform : I → U) (r2 : R)
    (gap : ∀ i, r2 ≤ sq p (edge i)) (foot : 4 * sq p (S uv) ≤ r2)
    (bound : ∀ i, 4 * sq (S (deform i)) (edge i) < r2) :
    ∀ i, deform i ≠ uv := by
  intro i eq
  have h := bound i
  rw [eq] at h
  exact separated p (S uv) (edge i) r2 (gap i) foot h

-- A family where the nearest straight edge gives the wrong side.
-- S(u,v) = (u(1-u)+a*u, v, b*u), trimmed at u=0 and u=2/5.
-- From q=(0,v) to (1,v) the tangent test sees (1+a)*a+b².
-- For a=b it points into the ball, yet the midpoint leaves it.
-- For a=-b the path starts away. Clear denominators by multiplying
-- squared midpoint distances by 16. These bounds cover every drift
-- |a| ≤ b, including both signs in the Rust regression.
theorem folded_midpoint (a b : R) (lo : -b ≤ a) (hi : a ≤ b)
    (small : 16*b ≤ 1) :
    16*(a^2+b^2) < (1-2*a)^2+(2*b)^2 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ b+a by grind) (show 0 ≤ b-a by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ b by grind) (show 0 ≤ 1-16*b by grind)
  grind

theorem folded_tangents (b : R) (pos : 0 < b) (small : 16*b ≤ 1) :
    (1-b)*(-b)+b^2 < 0 ∧ 0 < (1+b)*b+b^2 := by
  have := OrderedRing.mul_pos pos (show 0 < 1-2*b by grind)
  have := OrderedRing.sq_nonneg (a:=b)
  grind

end TrimLocality
