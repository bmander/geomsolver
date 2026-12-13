import Std

/- Sweeping along a one-parameter group. The orbit coordinate may
   cover the same point repeatedly, as it does for a pure rotation. -/
namespace Fibre
open Lean.Grind

variable {R X : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def span (a b t : R) := a ≤ t ∧ t ≤ b

-- Pull back the entire solid onto a single orbit, then add the roll.
-- No assumption on convexity, connectedness or freeness of the action.
omit [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem sweep (act : R → X → X) (zero : ∀ x, act 0 x = x)
    (group : ∀ s t x, act s (act t x) = act (s+t) x)
    (solid : X → Prop) (x : X) (a b u : R) :
    (∃ t y, span a b t ∧ solid y ∧ act t y = act u x) ↔
    ∃ t, span a b t ∧ solid (act (u-t) x) := by
  constructor
  · rintro ⟨t, y, ht, hy, eq⟩
    have h := congrArg (act (-t)) eq
    rw [group, group, show -t+t = 0 by grind, zero, show -t+u = u-t by grind] at h
    exact ⟨t, ht, h ▸ hy⟩
  · rintro ⟨t, ht, hy⟩
    exact ⟨t, act (u-t) x, ht, hy, by rw [group, show t+(u-t) = u by grind]⟩

theorem dilate (a b l h u : R) (ab : a ≤ b) (lh : l ≤ h) :
    (∃ t, span a b t ∧ span l h (u-t)) ↔ span (l+a) (h+b) u := by
  unfold span
  constructor
  · grind
  · intro _
    by_cases ha : u-h ≤ a
    · exact ⟨a, by grind⟩
    · exact ⟨u-h, by grind⟩

-- Any family of closed intervals, including periodic lifts.
theorem intervals {I : Type} (p : R → Prop) (l h : I → R)
    (read : ∀ s, p s ↔ ∃ i, span (l i) (h i) s)
    (sorted : ∀ i, l i ≤ h i) (a b u : R) (ab : a ≤ b) :
    (∃ t, span a b t ∧ p (u-t)) ↔ ∃ i, span (l i+a) (h i+b) u := by
  constructor
  · rintro ⟨t, ht, hp⟩
    obtain ⟨i, hi⟩ := (read _).mp hp
    exact ⟨i, (dilate _ _ _ _ _ ab (sorted i)).mp ⟨t, ht, hi⟩⟩
  · rintro ⟨i, hi⟩
    obtain ⟨t, ht, h⟩ := (dilate _ _ _ _ _ ab (sorted i)).mpr hi
    exact ⟨t, ht, (read _).mpr ⟨i,h⟩⟩

-- A gap between two consecutive components closes at exactly its length.
theorem event (l h m n a b : R) (lh : l ≤ h) (hm : h ≤ m)
    (mn : m ≤ n) :
    (∃ u, span (l+a) (h+b) u ∧ span (m+a) (n+b) u) ↔ m-h ≤ b-a := by
  unfold span
  constructor
  · grind
  · intro _
    exact ⟨m+a, by grind⟩

-- In turns, the phase interval [a,b] shifted by integer k must overlap
-- the common roll [l,h]. Test all turns simultaneously.
theorem shifts (l h a b k : R) (lh : l ≤ h) (ab : a ≤ b) :
    (∃ s, span a b s ∧ span l h (s+k)) ↔ span (l-b) (h-a) k := by
  unfold span
  constructor
  · grind
  · intro _
    by_cases ha : l-k ≤ a
    · exact ⟨a, by grind⟩
    · exact ⟨l-k, by grind⟩

omit [CommRing R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem integer (cast : Int → R)
    (lo hi : R) (ceil floor : Int)
    (left : ∀ k, lo ≤ cast k ↔ ceil ≤ k) (right : ∀ k, cast k ≤ hi ↔ k ≤ floor) :
    (∃ k, span lo hi (cast k)) ↔ ceil ≤ floor := by
  constructor
  · rintro ⟨k, h, g⟩
    have := (left k).mp h
    have := (right k).mp g
    omega
  · intro h
    exact ⟨ceil, (left _).mpr (by omega), (right _).mpr h⟩

-- Inverse Rodrigues, after dotting the origin-to-plane displacement,
-- relative point, axis and axis cross relative point with the same
-- normal (o, x, z and v). Sign includes the handedness of the turn.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem plane (o x z v height sign pitch q c s : R) :
    o + c*x + (1-c)*height*z - sign*s*v - pitch*q*z =
    (o+height*z) + (x-height*z)*c + (-sign*v)*s + (-pitch*z)*q := by
  grind

-- A finite roll is covered by its first period, lifted. The floor
-- specification is explicit, so no Archimedean axiom is needed here.
theorem period (l h q k : R) (within : span l h q)
    (floor : k ≤ q-l ∧ q-l < k+1) (nonneg : 0 ≤ k) :
    span l h (q-k) ∧ q-k < l+1 ∧ q-k+k = q := by
  unfold span at *
  grind

-- Combining the interval overlap and integer tests. The clipped roll
-- has already intersected *all* plane bounds, using one common lift.
theorem lifts (cast : Int → R) (l h a b : R) (lh : l ≤ h) (ab : a ≤ b)
    (ceil floor : Int)
    (left : ∀ k, l-b ≤ cast k ↔ ceil ≤ k) (right : ∀ k, cast k ≤ h-a ↔ k ≤ floor) :
    (∃ k s, span a b s ∧ span l h (s+cast k)) ↔ ceil ≤ floor := by
  rw [← integer cast (l-b) (h-a) ceil floor left right]
  exact exists_congr fun k => shifts _ _ _ _ _ lh ab

-- Every feasible pose survives a lower bound on the harmonic part
-- of every supporting plane. An empty intersection rejects the panel.
theorem exclude {I : Type} (harm : I → R → R) (low rate : I → R)
    (panel : R → Prop) (roll : R → Prop) (cast : Int → R)
    (bound : ∀ i s, panel s → low i ≤ harm i s)
    (empty : ¬ ∃ s k, panel s ∧ roll (s+cast k) ∧ ∀ i, low i + rate i * (s+cast k) ≤ 0) :
    ¬ ∃ s k, panel s ∧ roll (s+cast k) ∧ ∀ i, harm i s + rate i * (s+cast k) ≤ 0 := by
  rintro ⟨s,k,h,r,inside⟩
  apply empty
  refine ⟨s,k,h,r,fun i => ?_⟩
  have := bound i s h
  have := inside i
  grind

end Fibre
