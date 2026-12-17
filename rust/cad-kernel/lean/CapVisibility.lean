import Std

/- Membership is negative inside a component. At a fixed candidate
   point, parameterize time inward from a chosen endpoint. Taylor,
   continuity, the field semantics and compactness are hypotheses. -/
namespace CapVisibility
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- f(h) = f(0) + a h + q h², q is half a second derivative
-- somewhere on the segment. Equality of a to zero is allowed.
theorem minimum (a h q f₀ f : R) (linear : 0 ≤ a) (step : 0 < h)
    (curvature : 0 < q) (expansion : f = f₀ + a*h + q*(h*h)) : f₀ < f := by
  have := OrderedRing.mul_pos curvature (OrderedRing.mul_pos step step)
  have := OrderedRing.mul_nonneg linear (show 0 ≤ h by grind)
  grind

-- A negative one-sided derivative gives a strict interior visit
-- for sufficiently short positive steps. Supply the small-step
-- remainder via differentiability at the endpoint.
theorem enters (a h e f : R) (linear : a < 0) (step : 0 < h)
    (error : e + e ≤ -a) (expansion : f = (a+e)*h) : f < 0 := by
  have := OrderedRing.mul_pos (show 0 < -(a+e) by grind) step
  grind

-- Strict positivity off the generating time gives a boundary
-- point if a common outward segment remains clear. Compactness
-- controls times outside the local derivative neighborhood.
theorem collar {T H : Type} (near : T → Prop) (f : T → H → R)
    (outside : H → Prop) (base gain : T → R) (height : H → R)
    (localStep : ∀ t h, near t → outside h →
      0 ≤ base t ∧ 0 < gain t ∧ 0 < height h ∧ base t + gain t * height h ≤ f t h)
    (away : ∀ t h, ¬ near t → outside h → 0 < f t h) :
    ∀ h, outside h → ∀ t, 0 < f t h := by
  intro h hh t
  by_cases n : near t
  · obtain ⟨a,b,c,d⟩ := localStep t h n hh
    have := OrderedRing.mul_pos b c
    grind
  exact away t h n hh

-- The global decision is independent of how each time minimum
-- was established. At an exchange the equality itself is kept by
-- closure of the exposed side.
theorem exchange {T : Type} (field : R → T → R) (s : T) (root v : R)
    (least : ∀ t, field v s ≤ field v t)
    (zero : field root s = 0)
    (order : ∀ x y, x < y → field x s < field y s) :
    (v < root → ∃ t, field v t < 0) ∧
    (root < v → ∀ t, 0 < field v t) ∧
    (v = root → ∀ t, 0 ≤ field v t) := by
  refine ⟨fun lt => ⟨s,?_⟩, ?_, ?_⟩
  · have := order v root lt
    grind
  · intro lt t
    have := order root v lt
    have := least t
    grind
  · intro eq t
    have := least t
    grind

-- A smooth source point is on the sweep boundary at a transverse
-- change when every neighborhood meets the exposed side. This
-- avoids assuming the two outward normals point in the same direction.
theorem seam {X : Type} (sweep : X → Prop) (p : X) (member : sweep p)
    (openSet : (X → Prop) → Prop) (exposed : X → Prop)
    (approach : ∀ U, openSet U → U p → ∃ q, U q ∧ exposed q)
    (outside : ∀ q, exposed q → ∀ V, openSet V → V q → ∃ x, V x ∧ ¬ sweep x)
    (U : X → Prop) (h : openSet U) (center : U p) :
    (∃ x, U x ∧ sweep x) ∧ (∃ x, U x ∧ ¬ sweep x) := by
  obtain ⟨q,hq,e⟩ := approach U h center
  exact ⟨⟨p,center,member⟩,outside q e U h hq⟩

-- Every boundary witness of a compact union minimizes its component
-- field at zero. A strict interior visit would place it in the
-- interior of the union. Fermat's necessary condition in an open
-- time interval is supplied for differentiable fields.
theorem generators {I T : Type} (f df : I → T → R) (a b : T)
    (attained : ∃ i t, f i t ≤ 0) (outside : ∀ i t, ¬ f i t < 0)
    (fermat : ∀ i t, t ≠ a → t ≠ b → (∀ s, f i t ≤ f i s) → df i t = 0) :
    ∃ i t, f i t = 0 ∧ (t = a ∨ t = b ∨ df i t = 0) := by
  obtain ⟨i,t,h⟩ := attained
  have eq : f i t = 0 := by
    have := outside i t
    grind
  refine ⟨i,t,eq,?_⟩
  by_cases start : t = a
  · exact Or.inl start
  by_cases finish : t = b
  · exact Or.inr (Or.inl finish)
  refine Or.inr (Or.inr (fermat i t start finish ?_))
  intro s
  have := outside i s
  grind

-- A cap graph and a wall with the same angular fiber have
-- identical meridian coordinates by monotonicity on its band.
theorem rimIdentity (f : R → R) (a b u v : R)
    (mono : ∀ x y, a ≤ x → x < y → y ≤ b → f x < f y)
    (hu : a ≤ u ∧ u ≤ b ∧ f u = 0)
    (hv : a ≤ v ∧ v ≤ b ∧ f v = 0) : u = v := by
  by_cases h : u < v
  · have := mono u v hu.1 h hv.2.1
    grind
  by_cases k : v < u
  · have := mono v u hv.1 k hu.2.1
    grind
  grind

-- Two complete cap classifiers refer to a tied boundary by
-- generator identity. In the simple exchange case the definition
-- for one cap is symmetric in the two generating times. A single
-- cycle per pair then identifies the entire curve on both sides.
section
variable {G X : Type}
def tie (visible : X → Prop) (incident : G → X → Prop) (a b : G) (x : X) :=
  visible x ∧ incident a x ∧ incident b x

theorem reciprocal (visible : X → Prop) (incident curve : G → X → Prop)
    (a b : G)
    (ca : ∀ x, curve a x ↔ tie visible incident a b x)
    (cb : ∀ x, curve b x ↔ tie visible incident b a x) :
    ∀ x, curve a x ↔ curve b x := by
  intro x
  rw [ca,cb]
  exact ⟨fun ⟨h,u,v⟩ => ⟨h,v,u⟩,fun ⟨h,v,u⟩ => ⟨h,u,v⟩⟩

-- On the first face keep the side outside the second solid.
-- Projecting the other normal onto the tangent plane changes it by
-- a multiple of the first normal. Cross products with the oriented
-- normals cancel, yielding opposite boundary directions. One
-- coordinate of the vector identity, apply cyclically.
theorem tangent {K : Type} [CommRing K] (a b c d k l : K) :
    a*(d-k*b) - b*(c-k*a) = -(c*(b-l*d) - d*(a-l*c)) := by grind
end

-- Two increasing sign charts of the same speed (possibly scaled by
-- different positive factors) with overlapping meridian domains.
-- If x < y, an intermediate point belongs to both charts.
def agrees (f : R → R) (l h x : R) :=
  l ≤ x ∧ x ≤ h ∧ ∀ z, l ≤ z → z ≤ h →
    (z < x ↔ f z < 0) ∧ (x < z ↔ 0 < f z)

theorem notEarlier (f : R → R) (a b c d x y : R)
    (p : agrees f a b x) (q : agrees f c d y) (overlap : c ≤ b) :
    ¬ x < y := by
  obtain ⟨ax,xb,P⟩ := p
  obtain ⟨cy,yd,Q⟩ := q
  intro lt
  by_cases h : c ≤ x
  · have := (Q x h (by grind)).1.mp lt
    have := (P x ax xb).1
    grind
  · have := (P c (by grind) overlap).2.mp (by grind)
    have := (Q c (by grind) (by grind)).2
    grind

theorem commonRoot (f : R → R) (a b c d x y : R)
    (p : agrees f a b x) (q : agrees f c d y) (ac : a ≤ d) (bc : c ≤ b) :
    x = y := by
  have := notEarlier f a b c d x y p q bc
  have := notEarlier f c d a b y x q p ac
  grind
end CapVisibility
