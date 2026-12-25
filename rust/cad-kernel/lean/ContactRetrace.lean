import Std

/- Repeated trims on adjacent generator faces. A single axial coordinate
   identifies matching sections, even for different station sequences.
   All statements concern the represented curves. The mean value and
   interval enclosure hypotheses are explicit. -/
namespace ContactRetrace
open Lean.Grind

variable {K : Type} [CommRing K]

-- Hermite graph over one normalized axial span. The end slopes are
-- with respect to the normalized coordinate. At a common station the
-- endpoint value is independent of the preceding span length.
theorem hermite (p q l r : K) :
    let c := 3*(q-p)-2*l-r
    let d := l+r-2*(q-p)
    p+l+c+d=q ∧ l+2*c+3*d=r := by grind

-- At a clipped end the correspondence is affine between the clipped
-- endpoint coordinates. The same map is used after subdivision.
theorem axial (a b x y : K) :
    (a+(b-a)*y)-(a+(b-a)*x)=(b-a)*(y-x) := by grind

-- One coordinate at a time. A and B are secant slopes enclosed by
-- the derivative boxes of the swept lift and the retained graph.
theorem residual (x y xm ym a b dx s m : K)
    (left : x-xm=a*(s-m)) (right : y-ym=b*(dx*(s-m))) :
    x-y=xm-ym+(a-b*dx)*(s-m) := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem forward (a b x y : R) (width : a < b) (step : x < y) :
    a+(b-a)*x < a+(b-a)*y := by
  have h := OrderedRing.mul_pos (show 0 < b-a by grind) (show 0 < y-x by grind)
  have := axial a b x y
  grind

-- Each span maps between the clamped endpoint coordinates. Strict
-- endpoint order excludes clamping a whole span onto one junction.
theorem confined (lo hi a b s : R) (ha : lo ≤ a) (hb : b ≤ hi)
    (order : a < b) (left : 0 ≤ s) (right : s ≤ 1) :
    lo ≤ a+(b-a)*s ∧ a+(b-a)*s ≤ hi := by
  have h : 0 ≤ b-a := by grind
  have l := OrderedRing.mul_nonneg h left
  have r := OrderedRing.mul_nonneg h (show 0 ≤ 1-s by grind)
  grind

-- Interval evaluation supplies one derivative interval per coordinate.
-- This checks the centered enclosure also for negative offsets.
omit [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem centered (x y xm ym a b dx s m lo hi : R)
    (left : x-xm=a*(s-m)) (right : y-ym=b*(dx*(s-m)))
    (bound : lo ≤ xm-ym+(a-b*dx)*(s-m) ∧ xm-ym+(a-b*dx)*(s-m) ≤ hi) :
    lo ≤ x-y ∧ x-y ≤ hi := by
  rw [residual x y xm ym a b dx s m left right]
  exact bound

def sq (x y z : R) := x*x+y*y+z*z

private theorem square (x : R) : 0 ≤ x*x := by
  by_cases h : 0 ≤ x
  · exact OrderedRing.mul_nonneg h h
  · have hn : 0 ≤ -x := by grind
    have := OrderedRing.mul_nonneg hn hn
    grind

-- Any two of the independently transported lifts are within the full
-- budget if each is within half of it about the SAME reference point.
theorem pair (a b c u v w eps : R)
    (first : 4*sq a b c < eps*eps) (second : 4*sq u v w < eps*eps) :
    sq (a-u) (b-v) (c-w) < eps*eps := by
  have ha := square (a+u)
  have hb := square (b+v)
  have hc := square (c+w)
  unfold sq at *
  grind

-- A cover proves both the pointwise predicate (including the cuts)
-- and strict order of the lifted axis. A folded lift cannot retrace.
inductive Cover (ok : R → Prop) (axis : R → R) : R → R → Prop
  | leaf (a b : R) (inside : ∀ s, a ≤ s → s ≤ b → ok s)
      (rate : ∀ x y, a ≤ x → x < y → y ≤ b →
        ∃ d, 0 < d ∧ axis y-axis x=d*(y-x)) : Cover ok axis a b
  | split (a m b : R) (left : Cover ok axis a m)
      (right : Cover ok axis m b) : Cover ok axis a b

theorem continuousCover {ok : R → Prop} {axis : R → R} {a b : R}
    (h : Cover ok axis a b) :
    (∀ s, a ≤ s → s ≤ b → ok s) ∧
    (∀ x y, a ≤ x → x < y → y ≤ b → axis x < axis y) := by
  induction h with
  | leaf a b inside rate =>
    refine ⟨inside, ?_⟩
    intro x y l xy r
    obtain ⟨d, pos, eq⟩ := rate x y l xy r
    have := OrderedRing.mul_pos pos (show 0 < y-x by grind)
    grind
  | split a m b _ _ l r =>
    constructor
    · intro s ha hb
      by_cases c : s ≤ m
      · exact l.1 s ha c
      · exact r.1 s (by grind) hb
    · intro x y ha xy hb
      by_cases left : y ≤ m
      · exact l.2 x y ha xy left
      by_cases right : m ≤ x
      · exact r.2 x y right xy hb
      have h₁ := l.2 x m ha (by grind) (by grind)
      have h₂ := r.2 m y (by grind) (by grind) hb
      grind

end ContactRetrace
