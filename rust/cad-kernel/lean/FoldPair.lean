import Std

/- A regular fold in projection, with a transverse graph.
   Fix one origin. Solve Y(u,t)=0 for t=T(u) across a closed
   interval. Normalize X by sign so h(u)=±X(u,T(u)) is strictly
   convex. The hypotheses below are the IVT, mean value, and
   implicit differentiation obligations of the enclosure code. -/
namespace FoldPair
open Lean.Grind
variable {R : Type} [CommRing R]

-- Direction (1,s), with s = T'. The signed determinant changes
-- sign with the restricted derivative, up to the fixed Y pivot.
theorem determinant (xu xt yu yt s : R) (along : yu+yt*s = 0) :
    xu*yt-xt*yu = (xu+xt*s)*yt := by grind

-- In cyclic coordinate order, the projection rows eliminate
-- coordinate 0 using the nonzero ray pivot p. Swapping rows negates
-- the determinant. No assumption that a direction is unit length.
theorem projected (a b c d e f p q r : R) :
    (p*b-q*a)*(p*f-r*d) - (p*c-r*a)*(p*e-q*d) =
      p*(p*(b*f-c*e) + q*(c*d-a*f) + r*(a*e-b*d)) := by
  grind

-- Substitute T'' without taking differences of nearby tangents.
theorem curvature (a b c d e f xt yt s q k : R)
    (transverse : d+2*e*s+f*s*s + yt*q = 0)
    (pivot : k*yt = xt) :
    a+2*b*s+c*s*s+xt*q = a+2*b*s+c*s*s-k*(d+2*e*s+f*s*s) := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

def Increasing (f : R → R) (a b : R) :=
  ∀ u v, a ≤ u → u < v → v ≤ b → f u < f v

-- This also applies to h' with h'' uniformly positive.
theorem monotone (f : R → R) (a b : R)
    (secant : ∀ u v, a ≤ u → u < v → v ≤ b →
      ∃ s, 0 < s ∧ f v - f u = s*(v-u)) : Increasing f a b := by
  intro u v ua uv vb
  obtain ⟨s,hs,h⟩ := secant u v ua uv vb
  have := OrderedRing.mul_pos hs (show 0 < v-u by grind)
  grind

-- At each endpoint a mean-value slope D supplies an affine
-- equivalent f(t)=f(m)+D(t-m). The interval Newton image contains
-- the zero of each of these two affine functions. For a decreasing
-- equation negate f and the slopes, leaving both steps unchanged.
theorem bracket (a b m fa fm fb da db xa xb : R)
    (slopeA : 0 < da) (slopeB : 0 < db)
    (eqA : fa = fm + da*(a-m)) (eqB : fb = fm + db*(b-m))
    (zeroA : fm + da*(xa-m) = 0) (zeroB : fm + db*(xb-m) = 0)
    (lo : a < xa) (hi : xb < b) : fa < 0 ∧ 0 < fb := by
  have := OrderedRing.mul_pos slopeA (show 0 < xa-a by grind)
  have := OrderedRing.mul_pos slopeB (show 0 < b-xb by grind)
  grind

-- Works for the transverse solve and again for the critical point.
theorem graph (f : R → R) (a b : R)
    (strict : Increasing f a b)
    (crossing : f a < 0 → 0 < f b → ∃ t, a < t ∧ t < b ∧ f t = 0)
    (left : f a < 0) (right : 0 < f b) :
    ∃ t, a < t ∧ t < b ∧ f t = 0 ∧ ∀ u, a ≤ u → u ≤ b → f u = 0 → u = t := by
  obtain ⟨t,l,r,z⟩ := crossing left right
  refine ⟨t,l,r,z,?_⟩
  intro u ua ub eq
  by_cases lt : u < t
  · have := strict u t ua lt (by grind)
    grind
  by_cases gt : t < u
  · have := strict t u (by grind) gt ub
    grind
  grind

-- Linear order and the indicated mean value identity suffice.
-- The single point at equality has zero first derivative.
theorem sides (h dh : R → R) (a b c : R)
    (left : a < c) (right : c < b) (stationary : dh c = 0)
    (strict : Increasing dh a b)
    (secant : ∀ u v, a ≤ u → u < v → v ≤ b →
      ∃ s, u < s ∧ s < v ∧ h v - h u = dh s * (v-u)) :
    (∀ u v, a ≤ u → u < v → v ≤ c → h v < h u) ∧ Increasing h c b := by
  constructor
  · intro u v ua uv vc
    obtain ⟨s,us,sv,eq⟩ := secant u v ua uv (by grind)
    have ds := strict s c (by grind) (by grind) (by grind)
    have := OrderedRing.mul_pos (show 0 < -dh s by grind) (show 0 < v-u by grind)
    grind
  · intro u v cu uv vb
    obtain ⟨s,us,sv,eq⟩ := secant u v (by grind) uv vb
    have ds := strict c s (by grind) (by grind) (by grind)
    have := OrderedRing.mul_pos (show 0 < dh s by grind) (show 0 < v-u by grind)
    grind

theorem roots (h : R → R) (a b c : R)
    (l : ∀ u v, a ≤ u → u < v → v ≤ c → h v < h u)
    (r : Increasing h c b)
    (posA : 0 < h a) (posB : 0 < h b)
    (ivtL : 0 < h a → h c < 0 → ∃ x, a < x ∧ x < c ∧ h x = 0)
    (ivtR : h c < 0 → 0 < h b → ∃ y, c < y ∧ y < b ∧ h y = 0) :
    (0 < h c → ∀ z, a ≤ z → z ≤ b → h z ≠ 0) ∧
    (h c = 0 → ∀ z, a ≤ z → z ≤ b → (h z = 0 ↔ z = c)) ∧
    (h c < 0 → ∃ x y, a < x ∧ x < c ∧ c < y ∧ y < b ∧
      ∀ z, a ≤ z → z ≤ b → (h z = 0 ↔ z = x ∨ z = y)) := by
  have low : ∀ z, a ≤ z → z ≤ b → z ≠ c → h c < h z := by
    intro z az zb ne
    by_cases lt : z < c
    · exact l z c az lt (by grind)
    · exact r c z (by grind) (by grind) zb
  refine ⟨?_,?_,?_⟩
  · intro pos z az zb
    by_cases eq : z = c
    · grind
    · have := low z az zb eq
      grind
  · intro eq z az zb
    by_cases same : z = c
    · grind
    · have := low z az zb same
      grind
  · intro neg
    obtain ⟨x,ax,xc,hx⟩ := ivtL posA neg
    obtain ⟨y,cy,yb,hy⟩ := ivtR neg posB
    refine ⟨x,y,ax,xc,cy,yb,?_⟩
    intro z az zb
    constructor
    · intro hz
      by_cases lt : z < c
      · left
        by_cases p : z < x
        · have := l z x az p (by grind)
          grind
        by_cases q : x < z
        · have := l x z (by grind) q (by grind)
          grind
        grind
      · right
        by_cases p : z < y
        · have := r z y (by grind) p (by grind)
          grind
        by_cases q : y < z
        · have := r y z (by grind) q zb
          grind
        grind
    · grind

-- Combine the scalar certificates. The physical scan coordinate
-- was sign-normalized before applying this theorem. Depth may be
-- negated too to read the two roots in the opposite direction.
theorem classify (h dh depth : R → R) (a b : R)
    (strict : Increasing dh a b) (transverse : Increasing depth a b)
    (da : dh a < 0) (db : 0 < dh b)
    (ha : 0 < h a) (hb : 0 < h b)
    (critical : dh a < 0 → 0 < dh b → ∃ t, a < t ∧ t < b ∧ dh t = 0)
    (mv : ∀ u v, a ≤ u → u < v → v ≤ b →
      ∃ s, u < s ∧ s < v ∧ h v - h u = dh s * (v-u))
    (ivt : ∀ c, a < c → c < b → h c < 0 →
      (∃ x, a < x ∧ x < c ∧ h x = 0) ∧ (∃ y, c < y ∧ y < b ∧ h y = 0)) :
    ∃ c, a < c ∧ c < b ∧ dh c = 0 ∧
      (0 < h c → ∀ z, a ≤ z → z ≤ b → h z ≠ 0) ∧
      (h c = 0 → ∀ z, a ≤ z → z ≤ b → (h z = 0 ↔ z = c)) ∧
      (h c < 0 → ∃ x y, a < x ∧ x < c ∧ c < y ∧ y < b ∧
        dh x < 0 ∧ 0 < dh y ∧ depth x < depth y ∧
        ∀ z, a ≤ z → z ≤ b → (h z = 0 ↔ z = x ∨ z = y)) := by
  obtain ⟨c,ac,cb,dc,_⟩ := graph dh a b strict critical da db
  obtain ⟨l,r⟩ := sides h dh a b c ac cb dc strict mv
  obtain ⟨empty,single,pair⟩ := roots h a b c l r ha hb
    (fun _ n => (ivt c ac cb n).1) (fun n _ => (ivt c ac cb n).2)
  refine ⟨c,ac,cb,dc,empty,single,?_⟩
  intro neg
  obtain ⟨x,y,ax,xc,cy,yb,only⟩ := pair neg
  have hx := strict x c (by grind) xc (by grind)
  have hy := strict c y (by grind) cy (by grind)
  exact ⟨x,y,ax,xc,cy,yb,by grind,by grind,transverse x y (by grind) (by grind) (by grind),only⟩

-- The suffix at a cut between the roots carries the opposite
-- jump. Translate the whole intermediate interval for a reverse scan.
theorem reverseRange (w : Int) :
    min 0 (-w) = min 0 w - w ∧ max 0 (-w) = max 0 w - w := by omega

-- A pair can change the count only between its two roots. Its
-- polarity matters when the incoming count is exactly one.
theorem excursion (n w : Int) (polarity : w = 1 ∨ w = -1) :
    n + w + (-w) = n ∧
    (0 < n + min 0 w → 0 < n ∧ 0 < n+w) ∧
    (0 < n → n+w = 0 → n = 1 ∧ w = -1) := by omega

-- Fold bands may overlap one another and ordinary visits.
-- At a generic cut the actual position within each pair is arbitrary.
structure Pair where
  first : Int
  between : Bool

def active (p : Pair) := if p.between then p.first else 0

theorem overlapping (ps : List Pair) :
    (ps.map (fun p => min 0 p.first)).sum ≤ (ps.map active).sum ∧
    (ps.map active).sum ≤ (ps.map (fun p => max 0 p.first)).sum ∧
    -(ps.map active).sum ≤
      (ps.map (fun p => max 0 p.first)).sum - (ps.map Pair.first).sum := by
  induction ps with
  | nil => simp
  | cons p ps ih =>
    simp only [List.map_cons, List.sum_cons]
    have h : active p = p.first ∨ active p = 0 := by
      unfold active
      split <;> simp
    omega

-- Combine the ordinary two-sided bounds with active pairs.
-- p and q are the ordinary contributions on either side of the cut.
theorem buried (ps : List Pair) (p q l h : Int)
    (balance : p + q = 0) (left : l ≤ p) (right : q ≤ h)
    (proved : 0 < l + (ps.map (fun s => min 0 s.first)).sum ∨
      0 < -h - (ps.map (fun s => max 0 s.first)).sum + (ps.map Pair.first).sum) :
    0 < p + (ps.map active).sum := by
  have := overlapping ps
  omega

end FoldPair
