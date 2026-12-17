import Std

/- One regular exchange of two neighboring visits. The free coordinate
   indexes a family of transverse fibers. Assume continuous branches and
   sound enclosures of their gap and secant slopes on the whole strip.
   Orient the gap to be increasing. -/
namespace DepthExchange
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- q = m - f(m)/d with d a secant slope from m to x.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem newton (x m fx fm d q : R)
    (sec : fx - fm = d*(x-m)) (step : d*(m-q) = fm) :
    fx = d*(x-q) := by grind

-- Strict inclusion of all interval Newton images implies opposite
-- signs at the ends, even with different slopes at the two ends.
theorem bracket (l h a b u v p q : R)
    (ha : a = u*(l-p)) (hb : b = v*(h-q))
    (hu : 0 < u) (hv : 0 < v) (left : l < p) (right : q < h) :
    a < 0 ∧ 0 < b := by
  have := OrderedRing.mul_pos hu (show 0 < p-l by grind)
  have := OrderedRing.mul_pos hv (show 0 < h-q by grind)
  grind

-- A positive secant on every subinterval gives strict order. The
-- hypothesis may also be supplied by the mean value theorem.
theorem increasing (a b u v d : R) (h : a < b)
    (s : 0 < d) (sec : v-u = d*(b-a)) : u < v := by
  have := OrderedRing.mul_pos s (show 0 < b-a by grind)
  grind

-- Every free-coordinate fiber has a unique crossing, and the two
-- complementary open intervals have the two prescribed orders.
theorem graph {S : Type} (f : S → R → R) (l h : R)
    (ends : ∀ s, f s l < 0 ∧ 0 < f s h)
    (ivt : ∀ s, f s l < 0 → 0 < f s h → ∃ x, l < x ∧ x < h ∧ f s x = 0)
    (mono : ∀ s x y, l ≤ x → x < y → y ≤ h → f s x < f s y) :
    ∃ cut : S → R, ∀ s, l < cut s ∧ cut s < h ∧ f s (cut s) = 0 ∧
      ∀ x, l ≤ x → x ≤ h →
        (f s x = 0 ↔ x = cut s) ∧ (f s x < 0 ↔ x < cut s) ∧ (0 < f s x ↔ cut s < x) := by
  have one := fun s => ivt s (ends s).1 (ends s).2
  refine ⟨fun s => Classical.choose (one s), ?_⟩
  intro s
  obtain ⟨hl, hh, hz⟩ := Classical.choose_spec (one s)
  refine ⟨hl, hh, hz, ?_⟩
  intro x hx hy
  have left := mono s x (Classical.choose (one s))
  have right := mono s (Classical.choose (one s)) x
  by_cases low : x < Classical.choose (one s)
  · have neg := left hx low (by grind)
    grind
  by_cases high : Classical.choose (one s) < x
  · have pos := right (by grind) high hy
    grind
  have eq : x = Classical.choose (one s) := by grind
  rw [eq, hz]
  grind

-- Both orderings must have valid nonnegative prefixes. Count the
-- exposed half-sheets incident on the common seam. There are zero
-- (buried) or exactly two. The net jump across the pair is unchanged.
def exposed (a b : Int) : Int := if (a = 0) = (b = 0) then 0 else 1

theorem incidence (n a b : Int) (ha : a = 1 ∨ a = -1)
    (hb : b = 1 ∨ b = -1) (hn : 0 ≤ n) (hl : 0 ≤ n+a) (hr : 0 ≤ n+b)
    (he : 0 ≤ n+a+b) :
    let count := exposed n (n+a) + exposed (n+a) (n+a+b) +
      exposed n (n+b) + exposed (n+b) (n+b+a)
    n+a+b = n+b+a ∧ (count = 0 ∨ count = 2) := by
  unfold exposed
  grind
end DepthExchange

namespace DepthExchange
-- Adjacent strips meet at a common line of origins. At an endpoint
-- of one graph, both support roots lie in the uniqueness boxes of
-- the second graph, possibly with the pair permuted. Equality of
-- the two depths then forces the same endpoint on the second graph.
theorem endpoint {X Q R : Type}
    (inStrip : X → Prop) (root₁ root₂ : X → Q → Prop) (depth : Q → R)
    (a b : X → Q) (x y : X) (p q : Q)
    (inside : inStrip x) (hp : root₁ x p) (hq : root₂ x q)
    (tie : depth p = depth q)
    (first : ∀ t z, inStrip t → root₁ t z → z = a t)
    (second : ∀ t z, inStrip t → root₂ t z → z = b t)
    (unique : ∀ t, inStrip t → depth (a t) = depth (b t) → t = y) :
    x = y ∧ p = a y ∧ q = b y := by
  have h₁ := first x p inside hp
  have h₂ := second x q inside hq
  have same := unique x inside (by rw [← h₁, ← h₂, tie])
  subst y
  exact ⟨rfl, h₁, h₂⟩
end DepthExchange

namespace DepthExchange
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- On a rectangle, one zero on a transverse fiber iff its two ends
-- straddle zero. Include the boundary. Flip signs for decreasing rows.
theorem fiber (f : R → R) (l h : R)
    (mono : ∀ x y, l ≤ x → x < y → y ≤ h → f x < f y)
    (ivt : f l ≤ 0 → 0 ≤ f h → ∃ x, l ≤ x ∧ x ≤ h ∧ f x = 0) :
    (∃ x, l ≤ x ∧ x ≤ h ∧ f x = 0) ↔ f l ≤ 0 ∧ 0 ≤ f h := by
  constructor
  · rintro ⟨x, hl, hh, eq⟩
    constructor
    · by_cases a : l = x
      · rw [a, eq]
        exact Std.le_refl _
      have := mono l x (Std.le_refl _) (Std.lt_of_le_of_ne hl a) hh
      grind
    · by_cases b : x = h
      · rw [← b, eq]
        exact Std.le_refl _
      have := mono x h hl (Std.lt_of_le_of_ne hh b) (Std.le_refl _)
      grind
  · exact fun h => ivt h.1 h.2

-- After reflecting the free axis both boundary functions increase.
-- Fibers carrying a zero form an interval, even when the arc enters
-- and leaves via adjacent sides. Once an endpoint is located, its
-- membership inequality holds on precisely the appropriate side.
theorem window (a b : R → R) (y z t : R)
    (by' : 0 ≤ b y) (az : a z ≤ 0)
    (p : a t ≤ a z) (q : b y ≤ b t) : a t ≤ 0 ∧ 0 ≤ b t := by
  grind

theorem cut (f : R → R) (l h r t : R)
    (mono : ∀ x y, l ≤ x → x < y → y ≤ h → f x < f y)
    (hr : l ≤ r ∧ r ≤ h) (ht : l ≤ t ∧ t ≤ h) (zero : f r = 0) :
    (f t ≤ 0 ↔ t ≤ r) ∧ (0 ≤ f t ↔ r ≤ t) := by
  by_cases a : t < r
  · have := mono t r ht.1 a hr.2
    grind
  by_cases b : r < t
  · have := mono r t hr.1 b ht.2
    grind
  have eq : t = r := by grind
  rw [eq,zero]
  grind
end DepthExchange
