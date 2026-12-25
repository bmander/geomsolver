import Std

/- Smooth contact on an isoparametric source edge. G(s,t) is the
   normal velocity. H(s,t) is a fixed linear projection of the swept
   point. The parameter s follows the source, even on a tight turn. -/
namespace SmoothSpan
open Lean.Grind
variable {K : Type} [CommRing K]

theorem projected (gs gt hs ht ds dt : K) (contact : gs*ds + gt*dt = 0) :
    gt * (hs*ds + ht*dt) = (hs*gt - ht*gs)*ds := by grind

theorem rate (gs gt hs ht inv : K) (rank : inv*gt = 1) :
    (hs + ht*(-gs*inv))*gt = hs*gt - ht*gs := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Orient G to increase with time, reverse s if necessary. The
-- interval tests establish the derivative signs on each closed
-- piece. Monotonicity and the intermediate value property are
-- explicit hypotheses here.
def IncreasingOn (f : R → R) (a b : R) :=
  ∀ x y, a ≤ x → x < y → y ≤ b → f x < f y

-- A positive derivative enclosure gives strict order under the
-- mean value property. Apply to signed G in either coordinate,
-- and to H restricted to the contact graph.
theorem orderedPiece (f d : R → R) (a b : R)
    (mean : ∀ x y, a ≤ x → x < y → y ≤ b →
      ∃ z, x < z ∧ z < y ∧ f y - f x = d z * (y-x))
    (positive : ∀ z, a < z → z < b → 0 < d z) :
    IncreasingOn f a b := by
  intro x y l xy r
  obtain ⟨z, xz, zy, h⟩ := mean x y l xy r
  have := OrderedRing.mul_pos (positive z (by grind only) (by grind only))
    (show 0 < y-x by grind only)
  grind only

theorem glue (f : R → R) (a b c : R)
    (left : IncreasingOn f a b) (right : IncreasingOn f b c) :
    IncreasingOn f a c := by
  unfold IncreasingOn at *
  intro x y hx hxy hy
  by_cases h : x < b ∧ b < y
  · have := left x b hx h.1 (by grind)
    have := right b y (by grind) h.2 hy
    grind
  grind

theorem graph (G : R → R → R) (a b lo hi : R)
    (time : ∀ s, a ≤ s → s ≤ b → IncreasingOn (G s) lo hi)
    (edge : ∀ t, lo ≤ t → t ≤ hi → ∀ x y, a ≤ x → x < y → y ≤ b → G y t < G x t)
    (ivt : ∀ s, a ≤ s → s ≤ b → G s lo < 0 → 0 < G s hi →
        ∃ t, lo < t ∧ t < hi ∧ G s t = 0)
    (width : lo < hi) (low : G a lo < 0) (high : 0 < G b hi)
    (s : R) (l : a ≤ s) (r : s ≤ b) :
    ∃ t, lo < t ∧ t < hi ∧ G s t = 0 ∧
      (∀ u, lo ≤ u → u ≤ hi → G s u = 0 → u = t) ∧
      (∀ x u, s < x → x ≤ b → lo ≤ u → u ≤ hi → G x u = 0 → t < u) := by
  have h₁ := edge lo (by grind) (by grind) a s (by grind)
  have h₂ := edge hi (by grind) (by grind) s b l
  have lower : G s lo < 0 := by
    by_cases h : a < s
    · have := h₁ h r
      grind only
    · have e : s = a := by grind only
      exact e.symm ▸ low
  have upper : 0 < G s hi := by
    by_cases h : s < b
    · have := h₂ h (by grind only)
      grind only
    · have e : s = b := by grind only
      exact e.symm ▸ high
  obtain ⟨t, ht, th, z⟩ := ivt s l r lower upper
  have inc := time s l r
  unfold IncreasingOn at inc
  refine ⟨t, ht, th, z, ?_, ?_⟩
  · intro u lu uh zu
    clear time edge ivt h₁ h₂
    by_cases e : t < u
    · have := inc t u (by grind only) e uh
      grind only
    by_cases d : u < t
    · have := inc u t lu d (by grind only)
      grind only
    grind only
  · intro x u sx xb lu uh zu
    have h := edge u lu uh s x l sx xb
    clear time edge ivt h₁ h₂
    by_cases d : u < t
    · have := inc u t lu d (by grind only)
      grind only
    by_cases e : u = t
    · subst u
      grind only
    grind only
end SmoothSpan
