import Std

/- Global exclusion on the inverse orbit.  The signed distance is
   positive outside.  The theorem concerns a fixed spatial point and
   every time in its interval, not the spacing of trace stations.
   See swept/member/runs.rs (clear, least) and degree/visibility.rs. -/
namespace OrbitVisibility
open Lean.Grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A support ball need not use the same nearest feature as the moving
-- point. Bound the chord by convexity, then add the acceleration sag.
theorem support (d center left right radius sag w chord dist target : R)
    (weight : 0 ≤ w) (unit : w ≤ 1)
    (l : left ≤ radius) (r : right ≤ radius)
    (convex : chord ≤ (1-w)*left + w*right)
    (tube : dist ≤ chord + sag)
    (lipschitz : center - dist ≤ d)
    (safe : radius + sag + target ≤ center) : target ≤ d := by
  have wl : 0 ≤ 1-w := by grind
  have hl : 0 ≤ radius-left := by grind
  have hr : 0 ≤ radius-right := by grind
  have := OrderedRing.mul_nonneg wl hl
  have := OrderedRing.mul_nonneg weight hr
  grind

-- At a reentrant corner no single exterior ball may touch both walls.
-- A different ball per closed face suffices. The crossing hypothesis
-- is the intermediate value property of the signed distance, with a
-- boundary point assigned to at least one of the faces.
theorem separate {Face : Type} (a b : R) (d : R → R) (gap : Face → R → R)
    (center radius : Face → R) (sag : R)
    (outside : 0 < d a)
    (crossing : ∀ t, a ≤ t → t ≤ b → 0 < d a → d t ≤ 0 →
      ∃ i u, a ≤ u ∧ u ≤ b ∧ gap i u = 0)
    (tube : ∀ i u, a ≤ u → u ≤ b → center i - (radius i + sag) ≤ gap i u)
    (clear : ∀ i, radius i + sag < center i) :
    ∀ t, a ≤ t → t ≤ b → 0 < d t := by
  intro t lo hi
  by_cases h : d t ≤ 0
  · obtain ⟨i,u,left,right,hit⟩ := crossing t lo hi outside h
    have := tube i u left right
    have := clear i
    grind
  · grind

-- A successful search produces a finite partition. A cache hit may
-- choose a split, but can replace neither child in an exclusion proof.
inductive Partition (ok : R → R → Prop) : R → R → Prop where
  | clear {a b} : ok a b → Partition ok a b
  | split {a b t} : Partition ok a t → Partition ok t b → Partition ok a b

theorem global {ok : R → R → Prop} {a b : R} (d : R → R) (eps : R)
    (localBound : ∀ l r, ok l r → ∀ t, l ≤ t → t ≤ r → -eps ≤ d t)
    (cert : Partition ok a b) : ∀ t, a ≤ t → t ≤ b → -eps ≤ d t := by
  induction cert with
  | clear h => exact localBound _ _ h
  | @split l r mid _ _ left right =>
    intro t lo hi
    by_cases h : t ≤ mid
    · exact left t lo h
    · exact right t (by grind) hi

-- Conversely, one interior visit excludes a neighbourhood on the
-- proposed seam, regardless of its two generating times. Rigid inverse
-- motion preserves the displacement bound rho.
theorem hidden (depth other rho eps : R) (penetration : depth + rho < -eps)
    (lipschitz : other - depth ≤ rho) : other < -eps := by
  grind

-- The two branches of a self-intersection are parameterized by
-- signed time separation. An interior step toward the pinch cannot
-- switch visits or land on the coincident-time solution.
theorem ordered (a b h : R) (before : a < b) (pos : 0 < h) (lt : h < 1) :
    0 < (b-a)*(1-h) ∧ (b-a)*(1-h) < b-a := by
  have d : 0 < b-a := by grind
  have r : 0 < 1-h := by grind
  have := OrderedRing.mul_pos d pos
  exact ⟨OrderedRing.mul_pos d r, by grind⟩

end OrbitVisibility
