import Std

/- A material rim on one cap is hidden if every point lies strictly
   inside some other pose. The pose is allowed to vary from interval
   to interval. The sign convention for clearance is negative inside. -/
namespace CapCover
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Rigid transport preserves the distance bound. Account for a positive
-- error allowance in the comparison, even on a closed interval endpoint.
theorem ball (value center distance dx dy dz rx ry rz pad : R)
    (lip : value ≤ center + distance)
    (transport : distance ≤ dx + dy + dz + pad)
    (x : dx ≤ rx) (y : dy ≤ ry) (z : dz ≤ rz)
    (strict : center < -(pad + rx + ry + rz)) : value < 0 := by grind

variable {T : Type}
-- Leaf certificates use a single interior ball and a fixed pose.
inductive Cover (clear : T → R → R) (cap : T) : R → R → Prop
  | leaf (a b : R) (pose : T) (different : pose ≠ cap)
      (depth rx ry rz pad : R) (strict : depth < -(pad + rx + ry + rz))
      (bound : ∀ u, a ≤ u → u ≤ b → ∃ distance dx dy dz,
        clear pose u ≤ depth + distance ∧ distance ≤ dx + dy + dz + pad ∧
        dx ≤ rx ∧ dy ≤ ry ∧ dz ≤ rz) :
      Cover clear cap a b
  | split (a m b : R) (left : Cover clear cap a m)
      (right : Cover clear cap m b) : Cover clear cap a b

theorem hidden {clear : T → R → R} {cap : T} {a b : R}
    (cover : Cover clear cap a b) :
    ∀ u, a ≤ u → u ≤ b → ∃ pose, pose ≠ cap ∧ clear pose u < 0 := by
  induction cover with
  | leaf a b t ne d rx ry rz pad inside bound =>
    intro u lo hi
    obtain ⟨s, x, y, z, lip, transport, hx, hy, hz⟩ := bound u lo hi
    exact ⟨t, ne, ball _ d s x y z rx ry rz pad lip transport hx hy hz inside⟩
  | split a m b _ _ l r =>
    intro u lo hi
    by_cases h : u ≤ m
    · exact l u lo h
    · exact r u (by grind) hi

-- One exposed point, including a subdivision cut, vetoes the removal.
theorem retain {clear : T → R → R} {cap : T} {a b u : R}
    (lo : a ≤ u) (hi : u ≤ b)
    (visible : ∀ t, t ≠ cap → 0 ≤ clear t u) : ¬ Cover clear cap a b := by
  intro cover
  obtain ⟨t, ht, inside⟩ := hidden cover u lo hi
  have := visible t ht
  grind

-- Independent guard on the candidate ball. At a leaf, any hypothetical
-- surface point in the ball would have one coordinate in two disjoint
-- intervals. Success requires both children at every UV subdivision.
inductive Separated (hits : R → R → Prop) : R → R → R → R → Prop
  | leaf (a b c d lo hi p q : R) (apart : hi < p ∨ q < lo)
      (enclosed : ∀ u v, a ≤ u → u ≤ b → c ≤ v → v ≤ d → hits u v →
        ∃ x, lo ≤ x ∧ x ≤ hi ∧ p ≤ x ∧ x ≤ q) :
      Separated hits a b c d
  | splitU (a m b c d : R) (left : Separated hits a m c d)
      (right : Separated hits m b c d) : Separated hits a b c d
  | splitV (a b c m d : R) (left : Separated hits a b c m)
      (right : Separated hits a b m d) : Separated hits a b c d

theorem excluded {hits : R → R → Prop} {a b c d : R}
    (boxes : Separated hits a b c d) :
    ∀ u v, a ≤ u → u ≤ b → c ≤ v → v ≤ d → ¬ hits u v := by
  induction boxes with
  | leaf _ _ _ _ _ _ _ _ apart enclosed =>
    intro u v ha hb hc hd hit
    obtain ⟨x, h₁, h₂, h₃, h₄⟩ := enclosed u v ha hb hc hd hit
    grind
  | splitU a m b c d _ _ l r =>
    intro u v ha hb hc hd
    by_cases h : u ≤ m
    · exact l u v ha h hc hd
    · exact r u v (by grind) hb hc hd
  | splitV a b c m d _ _ l r =>
    intro u v ha hb hc hd
    by_cases h : v ≤ m
    · exact l u v ha hb hc h
    · exact r u v ha hb (by grind) hd

end CapCover
