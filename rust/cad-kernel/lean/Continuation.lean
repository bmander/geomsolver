import Std

/- Local continuation of A(s,u) = B(v,w). Freeze one parameter s and
   iterate a preconditioned residual in the other three. All bounds are
   in scaled parameter coordinates. No floating point operations. -/
namespace Continuation
open Lean.Grind
attribute [local instance] Semiring.natCast

structure V (R : Type) where
  x : R
  y : R
  z : R

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def larger [DecidableLE R] (a b : R) := if a ≤ b then b else a
variable [DecidableLE R]

def gap (a b : R) := larger (a-b) (b-a)
def dist (u v : V R) :=
  larger (gap u.x v.x) (larger (gap u.y v.y) (gap u.z v.z))

theorem larger_le (a b c : R) : larger a b ≤ c ↔ a ≤ c ∧ b ≤ c := by
  unfold larger
  split <;> grind

theorem gap_le {a b r : R} : gap a b ≤ r ↔ a-b ≤ r ∧ b-a ≤ r :=
  larger_le _ _ _

theorem dist_le {u v : V R} {r : R} : dist u v ≤ r ↔
    gap u.x v.x ≤ r ∧ gap u.y v.y ≤ r ∧ gap u.z v.z ≤ r := by
  simp only [dist, larger_le]

theorem components (u v : V R) :
    gap u.x v.x ≤ dist u v ∧ gap u.y v.y ≤ dist u v ∧ gap u.z v.z ≤ dist u v :=
  dist_le.mp (Std.le_refl _)

theorem gap_pos (a b : R) : 0 ≤ gap a b := by
  have := gap_le.mp (Std.le_refl (gap a b))
  grind

theorem nonneg (u v : V R) : 0 ≤ dist u v := by
  have := (components u v).1
  have := gap_pos u.x v.x
  grind

theorem gap_self (a : R) : gap a a = 0 := by
  have : gap a a ≤ 0 := gap_le.mpr (by grind)
  have := gap_pos a a
  grind

theorem self (a : V R) : dist a a = 0 := by
  have : dist a a ≤ 0 := dist_le.mpr (by simp only [gap_self]; grind)
  have := nonneg a a
  grind

theorem separate {a b : V R} (e : dist a b ≤ 0) : a = b := by
  cases a; cases b
  simp only [dist_le,gap_le] at e
  grind

theorem triangle (a b c : V R) : dist a c ≤ dist a b + dist b c := by
  have h := components a b
  have k := components b c
  simp only [dist_le,gap_le] at h k ⊢
  grind

-- Archimedean property and ordinary sequential completeness of three-space.
-- A factor of two in the limit convention avoids division by two.
def Arch (R : Type) [CommRing R] [LT R] : Prop :=
  ∀ a b : R, 0 < a → ∃ n : Nat, b < (n : R) * a

def Complete (R : Type) [CommRing R] [LE R] [DecidableLE R] [LT R] : Prop :=
  ∀ u : Nat → V R,
    (∀ ε : R, 0 < ε → ∃ N, ∀ m n, N ≤ m → N ≤ n → dist (u m) (u n) < ε) →
    ∃ x, ∀ ε : R, 0 < ε → ∃ N, ∀ n, N ≤ n → 2 * dist (u n) x < ε

omit [DecidableLE R] in
theorem geometric (arch : Arch R) {q : R} (small : q < 1)
    (D ε : R) (pos : 0 < ε) : ∃ n : Nat, q^n*D < ε := by
  obtain ⟨n,hn⟩ := arch ((1-q)*ε) D (OrderedRing.mul_pos (by grind) pos)
  apply Classical.byContradiction
  intro h
  have drop (k : Nat) : q^k*D + (k : R) * ((1-q)*ε) ≤ D := by
    induction k with
    | zero => simp only [Semiring.pow_zero,Semiring.natCast_zero]; grind
    | succ i ih =>
      have hi : ε ≤ q^i*D := by grind
      have := OrderedRing.mul_le_mul_of_nonneg_left hi (show 0 ≤ 1-q by grind)
      rw [Semiring.natCast_succ,Semiring.pow_succ]
      grind
  have := drop n
  have : ε ≤ q^n*D := by grind
  grind

theorem symm (a b : V R) : dist a b = dist b a := by
  have h := components a b
  have k := components b a
  have lo : dist a b ≤ dist b a := by
    simp only [dist_le,gap_le] at k ⊢
    grind
  have hi : dist b a ≤ dist a b := by
    simp only [dist_le,gap_le] at h ⊢
    grind
  grind

def iterate (f : V R → V R) (x : V R) : Nat → V R
  | 0 => x
  | n+1 => f (iterate f x n)

-- One slice. The geometric error estimate works over rationals too.
structure Slice (f : V R → V R) (c : V R) (r q : R) : Prop where
  radius : 0 ≤ r
  factor : 0 ≤ q
  strict : q < 1
  center : dist (f c) c + q*r ≤ r
  contract : ∀ x y, dist x c ≤ r → dist y c ≤ r → dist (f x) (f y) ≤ q*dist x y

namespace Slice
variable {f : V R → V R} {c : V R} {r q : R} (S : Slice f c r q)
include S

theorem stays {x : V R} (inside : dist x c ≤ r) : dist (f x) c ≤ r := by
  have := S.contract x c inside (by rw [self]; exact S.radius)
  have := OrderedRing.mul_le_mul_of_nonneg_left inside S.factor
  have := triangle (f x) (f c) c
  have := S.center
  grind

theorem inside (n : Nat) : dist (iterate f c n) c ≤ r := by
  induction n with
  | zero => rw [iterate,self]; exact S.radius
  | succ n ih => exact S.stays ih

theorem error {x y : V R} (hx : dist x c ≤ r) (hy : dist y c ≤ r) (n : Nat) :
    dist (iterate f x n) (iterate f y n) ≤ q^n * dist x y := by
  have all (z : V R) (hz : dist z c ≤ r) (k : Nat) : dist (iterate f z k) c ≤ r := by
    induction k with
    | zero => exact hz
    | succ k ih => exact S.stays ih
  induction n with
  | zero => rw [iterate,iterate,Semiring.pow_zero]; grind
  | succ n ih =>
    have := S.contract _ _ (all x hx n) (all y hy n)
    have := OrderedRing.mul_le_mul_of_nonneg_left ih S.factor
    rw [iterate,iterate,Semiring.pow_succ]
    grind

-- Peel the same N iterations off both tails, independently of m,n.
theorem tail (N m n : Nat) (hm : N ≤ m) (hn : N ≤ n) :
    dist (iterate f c m) (iterate f c n) ≤ q^N*(r+r) := by
  induction N generalizing m n with
  | zero =>
    have := triangle (iterate f c m) c (iterate f c n)
    have := S.inside m
    have := S.inside n
    have := symm c (iterate f c n)
    rw [Semiring.pow_zero]
    grind
  | succ N ih =>
    cases m with
    | zero => omega
    | succ m =>
      cases n with
      | zero => omega
      | succ n =>
        have := S.contract _ _ (S.inside m) (S.inside n)
        have := OrderedRing.mul_le_mul_of_nonneg_left (ih m n (by omega) (by omega)) S.factor
        rw [iterate,iterate,Semiring.pow_succ]
        grind

theorem root (arch : Arch R) (complete : Complete R) :
    ∃ x, dist x c ≤ r ∧ f x = x := by
  obtain ⟨x,lim⟩ := complete (iterate f c) (by
    intro ε pos
    obtain ⟨N,hN⟩ := geometric arch S.strict (r+r) ε pos
    exact ⟨N,fun m n hm hn => by have := S.tail N m n hm hn; grind⟩)
  have hx : dist x c ≤ r := by
    apply Classical.byContradiction
    intro h
    obtain ⟨N,hN⟩ := lim (dist x c-r) (by grind)
    have := hN N (by omega)
    have := triangle x (iterate f c N) c
    have := symm x (iterate f c N)
    have := S.inside N
    grind
  refine ⟨x,hx,separate ?_⟩
  apply Classical.byContradiction
  intro h
  obtain ⟨N,hN⟩ := lim (dist (f x) x) (by grind)
  have := hN N (by omega)
  have hn := hN (N+1) (by omega)
  rw [iterate] at hn
  have := S.contract _ _ hx (S.inside N)
  have := OrderedRing.mul_le_mul_of_nonneg_right (show q ≤ 1 by have := S.strict; grind)
    (nonneg x (iterate f c N))
  have := symm x (iterate f c N)
  have := triangle (f x) (f (iterate f c N)) x
  grind

-- A posteriori box test. A small residual only means something in the box.
theorem residual {x y : V R} (hx : dist x c ≤ r) (hy : dist y c ≤ r) (fy : f y = y) :
    (1-q)*dist x y ≤ dist x (f x) := by
  have := S.contract _ _ hx hy
  have := triangle x (f x) y
  grind

-- An implementation may use another corrector to propose x. Validate
-- x with an enclosure of the certified map f x. Here z is the computed
-- value of f x, and δ bounds its error including coefficients and input.
theorem enclosure {x y z : V R} {δ e : R}
    (hx : dist x c ≤ r) (hy : dist y c ≤ r) (fy : f y = y)
    (rounding : dist z (f x) ≤ δ) (budget : dist x z + δ ≤ (1-q)*e) :
    dist x y ≤ e := by
  have := S.residual hx hy fy
  have := triangle x z (f x)
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos (show 0 < 1-q by have := S.strict; grind)
    (show 0 < dist x y-e by grind)
  grind

-- With a reserved margin the rounded iteration itself stays inside.
theorem rounded {x z : V R} {δ : R} (hx : dist x c ≤ r)
    (rounding : dist z (f x) ≤ δ) (margin : dist (f c) c + q*r + δ ≤ r) :
    dist z c ≤ r := by
  have := S.contract x c hx (by rw [self]; exact S.radius)
  have := OrderedRing.mul_le_mul_of_nonneg_left hx S.factor
  have := triangle (f x) (f c) c
  have := triangle z (f x) c
  grind

theorem unique {x y : V R} (hx : dist x c ≤ r) (hy : dist y c ≤ r)
    (fx : f x = x) (fy : f y = y) : x = y := by
  have h := S.residual hx hy fy
  rw [fx,self] at h
  apply separate
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos (show 0 < 1-q by have := S.strict; grind)
    (show 0 < dist x y by grind)
  grind

end Slice

-- The columns of the 3 × 3 inverse are absorbed into the corrector T.
-- E bounds the correction at the (possibly inexact) seed. B bounds
-- sensitivity to the free coordinate. S is measured relative to the seed.
structure Window (T : R → V R → V R) (c : V R) (r h q B E : R) : Prop where
  radius : 0 ≤ r
  step : 0 < h
  factor : 0 ≤ q
  strict : q < 1
  speed : 0 ≤ B
  seed : dist (T 0 c) c ≤ E
  budget : E + B*h + q*r ≤ r
  contract : ∀ s, gap s 0 ≤ h → ∀ x y, dist x c ≤ r → dist y c ≤ r →
    dist (T s x) (T s y) ≤ q*dist x y
  drift : ∀ s t, gap s 0 ≤ h → gap t 0 ≤ h → ∀ x, dist x c ≤ r →
    dist (T s x) (T t x) ≤ B*gap s t

-- All zeros in the box are on one graph. Its Lipschitz bound is
-- uniform in s. The finite-iteration error is measured from the seed.
structure BranchOn (insideStep : R → Prop) (T : R → V R → V R) (solves : R → V R → Prop) (c : V R)
    (r q B : R) (curve : R → V R) : Prop where
  inside : ∀ s, insideStep s → dist (curve s) c ≤ r
  graph : ∀ s, insideStep s → ∀ x, dist x c ≤ r → (solves s x ↔ x = curve s)
  motion : ∀ s t, insideStep s → insideStep t →
    (1-q)*dist (curve s) (curve t) ≤ B*gap s t
  accuracy : ∀ s, insideStep s → ∀ n : Nat, dist (iterate (T s) c n) (curve s) ≤ q^n*r

abbrev Branch (T : R → V R → V R) (solves : R → V R → Prop) (c : V R)
    (r h q B : R) := BranchOn (fun s => gap s 0 ≤ h) T solves c r q B

-- The graph argument needs a certified slice at each parameter, whether
-- those slices are centered at the seed or move along a predictor.
theorem fromSlices {I : R → Prop} {T : R → V R → V R} {c : V R} {r q B : R}
    (arch : Arch R) (complete : Complete R)
    (solves : R → V R → Prop) (correct : ∀ s x, T s x = x ↔ solves s x)
    (slices : ∀ s, I s → Slice (T s) c r q)
    (drift : ∀ s t, I s → I t → ∀ x, dist x c ≤ r →
      dist (T s x) (T t x) ≤ B*gap s t) :
    ∃ curve, BranchOn I T solves c r q B curve := by
  have existsOn (s : R) : ∃ x, I s → dist x c ≤ r ∧ T s x = x := by
    by_cases hs : I s
    · obtain ⟨x,hx⟩ := (slices s hs).root arch complete
      exact ⟨x,fun _ => hx⟩
    · exact ⟨c,fun h => False.elim (hs h)⟩
  let u (s : R) := Classical.choose (existsOn s)
  have holds (s : R) (hs : I s) : dist (u s) c ≤ r ∧ T s (u s) = u s :=
    Classical.choose_spec (existsOn s) hs
  refine ⟨u,fun s hs => (holds s hs).1,?_,?_,?_⟩
  · intro s hs x hx
    obtain ⟨hu,fu⟩ := holds s hs
    exact ⟨fun sol => (slices s hs).unique hx hu ((correct s x).mpr sol) fu,
      fun eq => eq.symm ▸ (correct s (u s)).mp fu⟩
  · intro s t hs ht
    obtain ⟨hu,fu⟩ := holds s hs
    obtain ⟨hv,fv⟩ := holds t ht
    have hd := drift s t hs ht (u t) hv
    have hc := (slices s hs).contract _ _ hu hv
    rw [fu] at hc
    rw [fv] at hd
    have := triangle (u s) (T s (u t)) (u t)
    grind
  · intro s hs n
    obtain ⟨hu,fu⟩ := holds s hs
    have stationary : iterate (T s) (u s) n = u s := by
      induction n with
      | zero => rfl
      | succ i ih => rw [iterate,ih,fu]
    have pow : 0 ≤ q^n := by
      clear stationary
      induction n with
      | zero => rw [Semiring.pow_zero]; grind
      | succ i ih => rw [Semiring.pow_succ]; exact OrderedRing.mul_nonneg ih (slices s hs).factor
    have err := (slices s hs).error (x:=c) (by rw [self]; exact (slices s hs).radius) hu n
    rw [stationary,symm c (u s)] at err
    have := OrderedRing.mul_le_mul_of_nonneg_left hu pow
    grind

namespace Window
variable {T : R → V R → V R} {c : V R} {r h q B E : R} (W : Window T c r h q B E)
include W

theorem slice {s : R} (hs : gap s 0 ≤ h) : Slice (T s) c r q := by
  refine ⟨W.radius,W.factor,W.strict,?_,W.contract s hs⟩
  have := W.drift s 0 hs (by rw [gap_self]; have := W.step; grind) c
    (by rw [self]; exact W.radius)
  have := OrderedRing.mul_le_mul_of_nonneg_left hs W.speed
  have := triangle (T s c) (T 0 c) c
  have := W.seed
  have := W.budget
  grind

theorem continuation (arch : Arch R) (complete : Complete R)
    (solves : R → V R → Prop)
    (correct : ∀ s x, T s x = x ↔ solves s x) :
    ∃ curve, Branch T solves c r h q B curve := by
  exact fromSlices arch complete solves correct (fun _ hs => W.slice hs) W.drift

end Window

-- For a chosen r compute the permitted h by a single division
-- when B+C*r > 0. This version also covers a zero denominator.
omit [DecidableLE R] in
theorem step_budget (Q K C B E r h : R) :
    (E + B*h + (Q+K*r+C*h)*r ≤ r) ↔
    (B+C*r)*h ≤ (1-Q-K*r)*r-E := by grind

-- With a derivative defect bounded by Q + K*r + C*h, the budget
-- is a concave quadratic in r. Prove its maximum without division.
omit [DecidableLE R] in
theorem optimal (Q K C h B E r best : R) (curvature : 0 < K)
    (vertex : 2*K*best = 1-Q-C*h) :
    (1-(Q+K*r+C*h))*r - (E+B*h) + K*(r-best)*(r-best) =
      (1-(Q+K*best+C*h))*best - (E+B*h) ∧
    (1-(Q+K*r+C*h))*r ≤ (1-(Q+K*best+C*h))*best := by
  have := congrArg (fun v => v*(r-best)) vertex
  have := OrderedRing.mul_nonneg (show 0 ≤ K by grind)
    (OrderedRing.sq_nonneg (a:=r-best))
  grind

omit [DecidableLE R] in
theorem feasible (Q K C h B E best : R) (curvature : 0 < K)
    (room : 0 < 1-Q-C*h) (vertex : 2*K*best = 1-Q-C*h) :
    0 < best ∧ Q+K*best+C*h < 1 ∧
    (E+B*h+(Q+K*best+C*h)*best ≤ best ↔
      4*K*(E+B*h) ≤ (1-Q-C*h)*(1-Q-C*h)) := by
  have pos : 0 < best := by
    apply Classical.byContradiction
    intro h
    have := OrderedRing.mul_nonneg (show 0 ≤ K by grind) (show 0 ≤ -best by grind)
    grind
  refine ⟨pos,by grind,?_⟩
  have := congrArg (fun v => v*v) vertex
  have := congrArg (fun v => 4*K*best*v) vertex
  constructor
  · intro budget
    have := OrderedRing.mul_le_mul_of_nonneg_left budget (show 0 ≤ 4*K by grind)
    grind
  · intro disc
    apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos (show 0 < 4*K by grind)
      (show 0 < E+B*h+(Q+K*best+C*h)*best-best by grind)
    grind

-- A row of a secant of T = I - P F. For smooth charts on a convex
-- box the entries are enclosed by the corresponding partials of T.
def row (a u v : V R) :=
  a.x*(u.x-v.x) + a.y*(u.y-v.y) + a.z*(u.z-v.z)

def weight (a : V R) := gap a.x 0 + gap a.y 0 + gap a.z 0

theorem scaled {a x y D : R} (bound : gap x y ≤ D) :
    gap (a*(x-y)) 0 ≤ gap a 0 * D := by
  have h := gap_le.mp bound
  have ha := gap_le.mp (Std.le_refl (gap a 0))
  have pd := gap_pos x y
  have := OrderedRing.mul_le_mul_of_nonneg_right ha.1 (show 0 ≤ D by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_right ha.2 (show 0 ≤ D by grind)
  apply gap_le.mpr
  by_cases pos : 0 ≤ a
  · have := OrderedRing.mul_le_mul_of_nonneg_left h.1 pos
    have := OrderedRing.mul_le_mul_of_nonneg_left h.2 pos
    grind
  · have := OrderedRing.mul_le_mul_of_nonneg_left h.1 (show 0 ≤ -a by grind)
    have := OrderedRing.mul_le_mul_of_nonneg_left h.2 (show 0 ≤ -a by grind)
    grind

def RowBound (q : R) (u v : V R) (x y : R) : Prop :=
  ∃ a : V R, x-y = row a u v ∧ weight a ≤ q

-- The Rust window rescales coordinates by a positive diagonal D.
-- A secant row a of I-PJ in chart coordinates becomes a row of
-- I-D⁻¹PJD. The three interval magnitudes b need not be attained
-- simultaneously. The equations below clear the output divisor d.
theorem scaled_row {q d x y : R} {u v a b scale r : V R}
    (pos : 0 < d)
    (secant : d*(x-y) = a.x*scale.x*(u.x-v.x) + a.y*scale.y*(u.y-v.y) +
      a.z*scale.z*(u.z-v.z))
    (rx : d*r.x = a.x*scale.x) (ry : d*r.y = a.y*scale.y) (rz : d*r.z = a.z*scale.z)
    (bx : gap r.x 0 ≤ b.x) (by' : gap r.y 0 ≤ b.y) (bz : gap r.z 0 ≤ b.z)
    (sum : b.x+b.y+b.z ≤ q) : RowBound q u v x y := by
  refine ⟨r, ?_, by unfold weight; grind⟩
  unfold row
  rw [← rx, ← ry, ← rz] at secant
  let w := r.x*(u.x-v.x) + r.y*(u.y-v.y) + r.z*(u.z-v.z)
  change x-y = w
  have eq : d*(x-y) = d*w := by unfold w; grind
  by_cases h : x-y < w
  · have := OrderedRing.mul_pos pos (show 0 < w-(x-y) by grind)
    grind
  · by_cases h' : w < x-y
    · have := OrderedRing.mul_pos pos (show 0 < (x-y)-w by grind)
      grind
    · grind

theorem row_bound {q x y : R} {u v : V R} (H : RowBound q u v x y) :
    gap x y ≤ q*dist u v := by
  obtain ⟨a,eq,h⟩ := H
  obtain ⟨hx,hy,hz⟩ := components u v
  have := gap_le.mp (scaled (a:=a.x) hx)
  have := gap_le.mp (scaled (a:=a.y) hy)
  have := gap_le.mp (scaled (a:=a.z) hz)
  unfold row at eq
  unfold weight at h
  have := OrderedRing.mul_le_mul_of_nonneg_right h (nonneg u v)
  apply gap_le.mpr
  grind

theorem rows {q : R} {u v x y : V R}
    (a : RowBound q u v x.x y.x) (b : RowBound q u v x.y y.y) (c : RowBound q u v x.z y.z) :
    dist x y ≤ q*dist u v :=
  dist_le.mpr ⟨row_bound a,row_bound b,row_bound c⟩

-- A division-free acceptance test. Q bounds the defect at the seed,
-- K and C its variation with dependent and free coordinates. The
-- supplied majorants and patch domain must hold over the full box.
def accept [DecidableLT R] (Q K C B E r h : R) : Bool :=
  decide (0 ≤ Q ∧ 0 ≤ K ∧ 0 ≤ C ∧ 0 ≤ B ∧ 0 ≤ E ∧ 0 ≤ r ∧ 0 < h ∧
    Q+K*r+C*h < 1 ∧ (B+C*r)*h ≤ (1-Q-K*r)*r-E)

theorem checked [DecidableLT R] {T : R → V R → V R} {c : V R}
    {Q K C B E r h : R} (yes : accept Q K C B E r h = true)
    (seed : dist (T 0 c) c ≤ E)
    (secants : ∀ s, gap s 0 ≤ h → ∀ u v, dist u c ≤ r → dist v c ≤ r →
      RowBound (Q+K*r+C*h) u v (T s u).x (T s v).x ∧
      RowBound (Q+K*r+C*h) u v (T s u).y (T s v).y ∧
      RowBound (Q+K*r+C*h) u v (T s u).z (T s v).z)
    (drift : ∀ s t, gap s 0 ≤ h → gap t 0 ≤ h → ∀ x, dist x c ≤ r →
      dist (T s x) (T t x) ≤ B*gap s t) :
    Window T c r h (Q+K*r+C*h) B E := by
  unfold accept at yes
  obtain ⟨pQ,pK,pC,pB,_,pr,ph,strict,budget⟩ := _root_.of_decide_eq_true yes
  have := OrderedRing.mul_nonneg pK pr
  have := OrderedRing.mul_nonneg pC (show 0 ≤ h by grind)
  refine ⟨pr,ph,by grind,strict,pB,seed,(step_budget Q K C B E r h).mpr budget,?_,drift⟩
  intro s hs u v hu hv
  obtain ⟨a,b,c⟩ := secants s hs u v hu hv
  exact rows a b c

-- Exact rational boundary cases. They test the arithmetic, without
-- assuming that the rationals form a complete space.
example : accept (0:Rat) 2 0 1 0 (1/4) (1/8) = true := by decide +kernel
example : accept (0:Rat) 2 0 1 0 (1/4) (1/8+1/1024) = false := by decide +kernel
example : accept (0:Rat) 2 0 1 (1/1024) (1/4) (1/8) = false := by decide +kernel
example : accept (0:Rat) 2 0 0 0 (1/2) (1/8) = false := by decide +kernel
example : accept (0:Rat) 0 0 0 0 1 1000 = true := by decide +kernel

def zero : V R := ⟨0,0,0⟩

-- A moving chart for the step t ∈ [0,1]. The dependent variables are
-- displacements from the chord joining the two proposed endpoints.
namespace Moving

def OnStep (t : R) : Prop := 0 ≤ t ∧ t ≤ 1

-- Both secant slopes of one scalar correction on the chord are in
-- [lo,hi]. At an endpoint the slope on the empty part is arbitrary.
def Rates (f : R → R) (bend : R) : Prop :=
  ∃ lo hi, hi-lo ≤ 4*bend ∧ ∀ t, OnStep t → ∃ a b,
    lo ≤ a ∧ a ≤ hi ∧ lo ≤ b ∧ b ≤ hi ∧
    f t - f 0 = t*a ∧ f 1 - f t = (1-t)*b

-- f(t) = (1-t) f(0) + t f(1) + t(1-t)(a-b).
-- The common linear drift cancels, and 4 t (1-t) ≤ 1.
theorem chord {f : R → R} {t E bend : R} (ht : OnStep t)
    (left : gap (f 0) 0 ≤ E) (right : gap (f 1) 0 ≤ E)
    (rates : Rates f bend) : gap (f t) 0 ≤ E+bend := by
  obtain ⟨lo,hi,width,sec⟩ := rates
  obtain ⟨a,b,al,ah,bl,bh,ha,hb⟩ := sec t ht
  have ht' : 0 ≤ 1-t := by unfold OnStep at ht; grind
  have both := OrderedRing.mul_nonneg ht.1 ht'
  have := OrderedRing.mul_le_mul_of_nonneg_left (show a-b ≤ 4*bend by grind) both
  have := OrderedRing.mul_le_mul_of_nonneg_left (show b-a ≤ 4*bend by grind) both
  have := OrderedRing.mul_nonneg (OrderedRing.sq_nonneg (a:=1-2*t)) (show 0 ≤ bend by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left (gap_le.mp left).1 ht'
  have := OrderedRing.mul_le_mul_of_nonneg_left (gap_le.mp left).2 ht'
  have := OrderedRing.mul_le_mul_of_nonneg_left (gap_le.mp right).1 ht.1
  have := OrderedRing.mul_le_mul_of_nonneg_left (gap_le.mp right).2 ht.1
  have := congrArg (fun v => (1-t)*v) ha
  have := congrArg (fun v => t*v) hb
  apply gap_le.mpr
  grind

-- T(t,z) = z - D⁻¹P F(x + t(y-x) + D z), where D inserts zero on
-- the free axis. Rates apply at z=0. Contraction and the motion bound
-- apply throughout the tube. The motion bound is not spent as radius.
theorem continuation {T : R → V R → V R} {r q B E bend : R}
    (arch : Arch R) (complete : Complete R)
    (solves : R → V R → Prop) (correct : ∀ t z, T t z = z ↔ solves t z)
    (radius : 0 ≤ r) (factor : 0 ≤ q) (strict : q < 1)
    (start : dist (T 0 zero) zero ≤ E) (finish : dist (T 1 zero) zero ≤ E)
    (x : Rates (fun t => (T t zero).x) bend)
    (y : Rates (fun t => (T t zero).y) bend)
    (z : Rates (fun t => (T t zero).z) bend)
    (budget : E+bend+q*r ≤ r)
    (contract : ∀ t, OnStep t → ∀ u v, dist u zero ≤ r → dist v zero ≤ r →
      dist (T t u) (T t v) ≤ q*dist u v)
    (drift : ∀ s t, OnStep s → OnStep t → ∀ u, dist u zero ≤ r →
      dist (T s u) (T t u) ≤ B*gap s t) :
    ∃ curve, BranchOn OnStep T solves zero r q B curve := by
  apply fromSlices arch complete solves correct _ drift
  intro t ht
  refine ⟨radius,factor,strict,?_,contract t ht⟩
  obtain ⟨a,b,c⟩ := dist_le.mp start
  obtain ⟨d,e,g⟩ := dist_le.mp finish
  have center : dist (T t zero) zero ≤ E+bend :=
    dist_le.mpr ⟨chord ht a d x,chord ht b e y,chord ht c g z⟩
  grind

-- Step selection. Write L for an upper bound on the fraction of
-- the radius spent by the last successful chord. The linear forecast
-- m L ≤ 1 is sufficient *under* the scaling model below. At a new
-- location those hypotheses need not hold. Recheck every candidate
-- with the actual intervals before invoking Moving.continuation.
omit [DecidableLE R] in
theorem forecast_budget {m L r E bend q E' bend' q' : R}
    (grow : 1 ≤ m) (radius : 0 ≤ r) (seed : 0 ≤ E)
    (load : E+bend+q*r ≤ L*r) (forecast : m*L ≤ 1)
    (ends : E' ≤ E) (bow : bend' ≤ m*m*bend) (defect : q' ≤ m*q) :
    E'+bend'+q'*(m*r) ≤ m*r := by
  have pm : 0 ≤ m := by grind
  have scaled := OrderedRing.mul_nonneg pm radius
  have := OrderedRing.mul_le_mul_of_nonneg_left load (OrderedRing.mul_nonneg pm pm)
  have := OrderedRing.mul_le_mul_of_nonneg_right forecast scaled
  have := OrderedRing.mul_le_mul_of_nonneg_right defect scaled
  have := OrderedRing.mul_le_mul_of_nonneg_right grow pm
  have := OrderedRing.mul_le_mul_of_nonneg_right (show 1 ≤ m*m by grind) seed
  grind

-- Test the admissible lengths in descending order. "ok" includes the
-- forecast ceiling, the fresh certificate and the tracer's safeguards.
-- Zero denotes exhaustion. Success need not be monotone in length.
def choose (ok : Nat → Bool) : Nat :=
  if ok 4 then 4 else if ok 2 then 2 else if ok 1 then 1 else 0

theorem largest (ok : Nat → Bool) :
    (choose ok = 0 ∨ ok (choose ok) = true) ∧
    ∀ m, (m = 1 ∨ m = 2 ∨ m = 4) → ok m = true → m ≤ choose ok := by
  unfold choose
  split <;> grind

-- Equal endpoint residuals can hide a bow. This quadratic has
-- secants in [-1,1] and value 1/4 halfway through the step.
example : Rates (fun t : Rat => t*(1-t)) (1/2) := by
  refine ⟨-1,1,by decide +kernel,?_⟩
  intro t ht
  refine ⟨1-t,-t,?_⟩
  unfold OnStep at ht
  grind

example : (1/2 : Rat)*(1-1/2) = 1/4 := by decide +kernel

end Moving

-- Actual surface equations. Here x = (u,v,w) and s is the free
-- coordinate, translated so that the initial slice is s = 0.
def sub (a b : V R) : V R := ⟨a.x-b.x,a.y-b.y,a.z-b.z⟩
abbrev Patch (R : Type) := R → R → V R
def meets (A D : Patch R) (s : R) (x : V R) := A s x.x = D x.y x.z
def corrector (A D : Patch R) (P : V R → V R) (s : R) (x : V R) :=
  sub x (P (sub (A s x.x) (D x.y x.z)))

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R] in
theorem residual_root (P : V R → V R) (faithful : ∀ v, P v = zero ↔ v = zero)
    (x a b : V R) : sub x (P (sub a b)) = x ↔ a = b := by
  have cancel (a b : V R) : sub a b = a ↔ b = zero := by
    cases a; cases b
    simp only [sub,zero,V.mk.injEq]
    grind
  have diff (a b : V R) : sub a b = zero ↔ a = b := by
    cases a; cases b
    simp only [sub,zero,V.mk.injEq]
    grind
  rw [cancel,faithful,diff]

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R] in
theorem exact_root (A D : Patch R) (P : V R → V R)
    (faithful : ∀ v, P v = zero ↔ v = zero) (s : R) (x : V R) :
    corrector A D P s x = x ↔ meets A D s x := by
  exact residual_root P faithful x _ _

-- Recenter in chart coordinates. The three dependent parameters
-- follow a chord with displacement z in diagonal units d. The free
-- coordinate also interpolates its endpoints, in either direction.
namespace Moving
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R]

def chart (x y d : V R) (t : R) (z : V R) : V R :=
  ⟨x.x+t*(y.x-x.x)+d.x*z.x, x.y+t*(y.y-x.y)+d.y*z.y, x.z+t*(y.z-x.z)+d.z*z.z⟩

theorem ends (x y d : V R) :
    chart x y d 0 zero = x ∧ chart x y d 1 zero = y := by
  cases x; cases y
  simp only [chart,zero,V.mk.injEq]
  grind

-- P here includes the inverse row scales. Its trivial kernel is
-- sufficient even though the numerical matrix need not invert J exactly.
def step (A D : Patch R) (P : V R → V R) (a b : R) (x y d : V R) (t : R) (z : V R) :=
  let u := chart x y d t z
  sub z (P (sub (A (a+t*(b-a)) u.x) (D u.y u.z)))

theorem root (A D : Patch R) (P : V R → V R) (a b : R) (x y d : V R)
    (faithful : ∀ v, P v = zero ↔ v = zero) (t : R) (z : V R) :
    step A D P a b x y d t z = z ↔ meets A D (a+t*(b-a)) (chart x y d t z) := by
  exact residual_root P faithful z _ _

end Moving

-- The chosen minor of [A_s A_u -D_v -D_w] is the determinant of
-- the three remaining columns a,b,c. Its reciprocal scales the
-- adjugate. This is also a direct witness for exact_root's premise.
section Minor
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R]

def det (a b c : V R) :=
  a.x*(b.y*c.z-b.z*c.y) + a.y*(b.z*c.x-b.x*c.z) + a.z*(b.x*c.y-b.y*c.x)

def inverse (a b c : V R) (d : R) (v : V R) : V R :=
  ⟨d*det v b c,d*det a v c,d*det a b v⟩

def applyCols (a b c u : V R) : V R :=
  ⟨a.x*u.x+b.x*u.y+c.x*u.z, a.y*u.x+b.y*u.y+c.y*u.z, a.z*u.x+b.z*u.y+c.z*u.z⟩

theorem reconstruct (a b c : V R) (d : R) (inv : d*det a b c = 1) (v : V R) :
    applyCols a b c (inverse a b c d v) = v := by
  have hx := congrArg (fun t => t*v.x) inv
  have hy := congrArg (fun t => t*v.y) inv
  have hz := congrArg (fun t => t*v.z) inv
  cases v
  simp only [applyCols,inverse,det,V.mk.injEq] at hx hy hz ⊢
  grind

theorem faithful_minor (a b c : V R) (d : R) (inv : d*det a b c = 1) (v : V R) :
    inverse a b c d v = zero ↔ v = zero := by
  constructor
  · intro h
    have eq := reconstruct a b c d inv v
    rw [h] at eq
    rw [← eq]
    simp only [applyCols,zero,V.mk.injEq]
    grind
  · intro h
    rw [h]
    simp only [inverse,det,zero,V.mk.injEq]
    grind

end Minor

-- Closed interior component discovery (meeting/continuation/discovery.rs).
-- At a minimum of the first parameter, the two one-sided difference
-- quotients have opposite weak signs. Express convergence by the
-- availability of such quotients to every positive accuracy.
namespace Discovery

omit [DecidableLE R] in
theorem stationary {v : R}
    (left : ∀ e : R, 0 < e → ∃ d, d ≤ 0 ∧ v-d < e)
    (right : ∀ e : R, 0 < e → ∃ d, 0 ≤ d ∧ d-v < e) : v = 0 := by
  by_cases h : 0 < v
  · obtain ⟨d,hd⟩ := left v h
    grind
  by_cases k : v < 0
  · obtain ⟨d,hd⟩ := right (-v) (by grind)
    grind
  grind

-- With the first velocity zero, differentiation of A = D on the
-- branch leaves this homogeneous system in the other three velocities.
-- A nonzero tangent forces the retained minor to vanish.
omit [DecidableLE R] in
theorem minor (a b c t : V R) (regular : t ≠ zero)
    (tangent : applyCols a b c t = zero) : det a b c = 0 := by
  have hx : det a b c * t.x = 0 := by
    have h := congrArg (fun v => det v b c) tangent
    simp only [det, applyCols, zero] at h ⊢
    grind
  have hy : det a b c * t.y = 0 := by
    have h := congrArg (fun v => det a v c) tangent
    simp only [det, applyCols, zero] at h ⊢
    grind
  have hz : det a b c * t.z = 0 := by
    have h := congrArg (fun v => det a b v) tangent
    simp only [det, applyCols, zero] at h ⊢
    grind
  by_cases h : det a b c = 0
  · exact h
  have cancel (x : R) (eq : det a b c * x = 0) : x = 0 := by
    have help := congrArg (fun v => det a b c * v) eq
    have sq : 0 < det a b c * det a b c := by
      by_cases pos : 0 < det a b c
      · exact OrderedRing.mul_pos pos pos
      have neg : 0 < -det a b c := by grind
      have := OrderedRing.mul_pos neg neg
      grind
    by_cases pos : 0 < x
    · have := OrderedRing.mul_pos sq pos
      grind
    by_cases neg : x < 0
    · have := OrderedRing.mul_pos sq (show 0 < -x by grind)
      grind
    grind
  have := cancel _ hx
  have := cancel _ hy
  have := cancel _ hz
  cases t
  unfold zero at regular
  grind

-- Isolating one parameter in a projected mean value equation cannot
-- remove a root. The interval implementation encloses all values of
-- the other terms together (rest) and of the reciprocal coefficient.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R] in
theorem isolate {x mid coeff recip rest : R} (inv : recip*coeff = 1)
    (root : rest + coeff*(x-mid) = 0) : x = mid - recip*rest := by
  have := congrArg (fun z => recip*z) root
  have := congrArg (fun z => z*(x-mid)) inv
  grind

-- The dependent box can be asymmetric after clipping against a chart's
-- domain. Extend the iteration by projecting onto the box (coordinate
-- clamping in scaled coordinates). This yields an ordinary Slice on a
-- sufficiently large cube. Its fixed points are all in the original box.
theorem rectangle (arch : Arch R) (complete : Complete R)
    {I : R → Prop} {box : V R → Prop} {T : R → V R → V R}
    {project : V R → V R} {c : V R} {D q B : R}
    (bounded : ∀ x, box x → dist x c ≤ D)
    (into : ∀ x, box (project x)) (fixed : ∀ x, box x → project x = x)
    (shrink : ∀ x y, dist (project x) (project y) ≤ dist x y)
    (factor : 0 ≤ q) (strict : q < 1)
    (image : ∀ s, I s → ∀ x, box x → box (T s x))
    (contract : ∀ s, I s → ∀ x y, box x → box y → dist (T s x) (T s y) ≤ q*dist x y)
    (drift : ∀ s t, I s → I t → ∀ x, box x → dist (T s x) (T t x) ≤ B*gap s t) :
    ∃ curve : R → V R,
      (∀ s, I s → ∀ x, (box x ∧ T s x = x) ↔ x = curve s) ∧
      (∀ s t, I s → I t → (1-q)*dist (curve s) (curve t) ≤ B*gap s t) := by
  obtain ⟨n,h⟩ := arch (1-q) D (by grind)
  have pos : 0 ≤ (n : R) := by
    clear h
    induction n with
    | zero => rw [Semiring.natCast_zero]; grind
    | succ i ih => rw [Semiring.natCast_succ]; grind
  have wide := OrderedRing.mul_nonneg factor pos
  let F := fun s x => T s (project x)
  have slices (s : R) (hs : I s) : Slice (F s) c (n : R) q := by
    refine ⟨pos,factor,strict,?_,?_⟩
    · have bound := bounded _ (image s hs _ (into c))
      unfold F
      grind
    · intro x y _ _
      exact Std.le_trans (contract s hs _ _ (into x) (into y))
        (OrderedRing.mul_le_mul_of_nonneg_left (shrink x y) factor)
  obtain ⟨curve,H⟩ := fromSlices arch complete (fun s x => F s x = x)
    (fun _ _ => Iff.rfl) slices (fun s t hs ht x _ => drift s t hs ht _ (into x))
  refine ⟨curve,?_,H.motion⟩
  intro s hs x
  constructor
  · rintro ⟨hx,eq⟩
    have := bounded x hx
    apply (H.graph s hs x (by grind)).mp
    show T s (project x) = x
    rw [fixed x hx,eq]
  · rintro rfl
    have eq : T s (project (curve s)) = curve s :=
      (H.graph s hs _ (H.inside s hs)).mpr rfl
    have hx := image s hs _ (into (curve s))
    rw [eq] at hx
    rw [fixed _ hx] at eq
    exact ⟨hx,eq⟩

-- Testing the six face normals of the linearized four-generator
-- zonotope. Any direction is sound, including one computed with
-- rounding. Even the two columns used to propose it must contribute
-- to the interval bound.
def project (n x : V R) := n.x*x.x + n.y*x.y + n.z*x.z

def residual (f a b c d : V R) (u v w z : R) : V R :=
  ⟨f.x+a.x*u+b.x*v+c.x*w+d.x*z,
   f.y+a.y*u+b.y*v+c.y*w+d.y*z,
   f.z+a.z*u+b.z*v+c.z*w+d.z*z⟩

-- The columns here are secants on the patch box. Their projections
-- need only be enclosed, not individually computable.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] [DecidableLE R] in
theorem projected_root (n f a b c d : V R) (u v w z : R)
    (hit : residual f a b c d u v w z = zero) :
    project n f + project n a*u + project n b*v + project n c*w + project n d*z = 0 := by
  have eq := congrArg (project n) hit
  simp only [project, residual, zero] at eq ⊢
  grind

theorem support {x r p bound : R} (column : gap p 0 ≤ bound)
    (width : gap x 0 ≤ r) : gap (p*x) 0 ≤ bound*r := by
  have pos : 0 ≤ r := Std.le_trans (gap_pos x 0) width
  have le := OrderedRing.mul_le_mul_of_nonneg_right column pos
  have h := scaled (a := p) width
  rw [show x - 0 = x by grind] at h
  exact Std.le_trans h le

theorem cannot_separate (n f a b c d : V R) (u v w z : R)
    (hit : residual f a b c d u v w z = zero)
    {A B C D U V' W Z : R}
    (ha : gap (project n a) 0 ≤ A) (hu : gap u 0 ≤ U)
    (hb : gap (project n b) 0 ≤ B) (hv : gap v 0 ≤ V')
    (hc : gap (project n c) 0 ≤ C) (hw : gap w 0 ≤ W)
    (hd : gap (project n d) 0 ≤ D) (hz : gap z 0 ≤ Z) :
    gap (project n f) 0 ≤ A*U + B*V' + C*W + D*Z := by
  have eq := projected_root n f a b c d u v w z hit
  have := gap_le.mp (support ha hu)
  have := gap_le.mp (support hb hv)
  have := gap_le.mp (support hc hw)
  have := gap_le.mp (support hd hz)
  apply gap_le.mpr
  grind

-- Eliminate the parameters of a planar partner. For n = x × y,
-- det x y n = n·n. The remaining scalar equation is det x y p = 0.
-- No orthonormality assumption on the stored plane frame is needed.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]
    [OrderedRing R] [DecidableLE R] in
theorem plane_parameters (x y n p : V R) (d u v : R)
    (inv : d*det x y n = 1) :
    applyCols x y n ⟨u,v,0⟩ = p ↔
      det x y p = 0 ∧ u = d*det p y n ∧ v = d*det x p n := by
  constructor
  · rintro rfl
    have := congrArg (fun t => t*u) inv
    have := congrArg (fun t => t*v) inv
    simp only [applyCols,det] at *
    grind
  · rintro ⟨height,rfl,rfl⟩
    have eq := reconstruct x y n d inv p
    unfold inverse at eq
    rw [height,show d*0 = 0 by grind] at eq
    exact eq

-- An exhausted search has a finite cover. A budget stop has no
-- constructor. A graph leaf needs a seed connected to *every* root in
-- the cell, not merely a successful Newton iteration somewhere in it.
inductive Cover {X : Type} (critical seeded : X → Prop) : (X → Prop) → Prop
  | excluded {box} (clear : ∀ x, box x → ¬critical x) : Cover critical seeded box
  | graph {box} (hit : ∀ x, box x → seeded x) : Cover critical seeded box
  | narrow {box sub} (kept : ∀ x, box x → critical x → sub x)
      (child : Cover critical seeded sub) : Cover critical seeded box
  | split {box lo hi} (both : ∀ x, box x → lo x ∨ hi x)
      (l : Cover critical seeded lo) (r : Cover critical seeded hi) :
      Cover critical seeded box

theorem Cover.found {X : Type} {critical seeded box : X → Prop}
    (tree : Cover critical seeded box) (x : X) (inside : box x)
    (key : critical x) : seeded x := by
  induction tree with
  | excluded clear => exact False.elim (clear x inside key)
  | graph hit => exact hit x inside
  | narrow kept _ child => exact child (kept x inside key)
  | split both _ _ l r => exact (both x inside).elim l r

-- A line section of a moving support. The first two rows eliminate
-- the line parameter using one nonzero direction component. In Rust
-- no reciprocal or normalized direction is needed to evaluate them.
section LineSection
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
  [DecidableLE R] in
theorem projection (x y z a b d inv : R) (pivot : inv*d = 1) :
    (d*x-a*z = 0 ∧ d*y-b*z = 0) ↔
      ∃ t, x = a*t ∧ y = b*t ∧ z = d*t := by
  constructor
  · rintro ⟨h,k⟩
    refine ⟨inv*z, ?_, ?_, ?_⟩ <;> grind
  · rintro ⟨t,rfl,rfl,rfl⟩
    grind

-- A spline cut by a cylinder. At any point of positive radius
-- the squared implicit row has the same null directions as the
-- radial residual. No derivative of the sampled trace is required.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
  [DecidableLE R] in
theorem cylinderJet (x y u v r h : R) (onCut : x*x+y*y=r*r) :
    (x+h*u)*(x+h*u)+(y+h*v)*(y+h*v)-r*r =
    h*(2*(x*u+y*v)+h*(u*u+v*v)) := by grind

-- One row of K = m − Y F(m) + (I − Y J(X))(X−m).
-- f is a component of Y F(m). a,b,d are the corresponding
-- components of a mean-value row of Y J. x,y,z are offsets.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
  [DecidableLE R] in
theorem krawczykRow (m f a b d x y z : R)
    (root : f+a*x+b*y+d*z = 0) :
    m+x = m-f+(1-a)*x-b*y-d*z := by grind

-- Scaled to the unit box. In a strict interval inclusion each row's
-- absolute coefficient sum is less than one, regardless of the
-- signed offset. The inequalities below are the two enclosing ends.
omit [DecidableLE R] in
theorem rowFactor {offset row : R} (lo : -1 < offset-row)
    (hi : offset+row < 1) : row < 1 := by grind

-- Apply the rectangle fixed-point proof at a single section. The
-- interval mean-value and row bounds, completeness, the clamping
-- map and equivalence of fixed points to zeros are explicit inputs.
-- A separate numerical root proposal is unnecessary for existence.
theorem sectionRoot (arch : Arch R) (complete : Complete R)
    {box image root : V R → Prop} {T project : V R → V R}
    {c : V R} {D q : R}
    (bounded : ∀ x, box x → dist x c ≤ D)
    (into : ∀ x, box (project x)) (fixed : ∀ x, box x → project x = x)
    (shrink : ∀ x y, dist (project x) (project y) ≤ dist x y)
    (factor : 0 ≤ q) (strict : q < 1)
    (enclosed : ∀ x, box x → image (T x)) (inside : ∀ x, image x → box x)
    (contract : ∀ x y, box x → box y → dist (T x) (T y) ≤ q*dist x y)
    (solves : ∀ x, box x → (T x = x ↔ root x)) :
    ∃ x, image x ∧ root x ∧ ∀ y, box y → root y → y = x := by
  obtain ⟨curve,graph,_⟩ := rectangle arch complete (I := fun _ => True)
    (T := fun _ => T) (B := 0) bounded into fixed shrink factor strict
    (fun _ _ x hx => inside _ (enclosed x hx)) (fun _ _ => contract)
    (fun _ _ _ _ _ _ => by rw [self]; grind)
  have h := graph 0 trivial
  obtain ⟨hx,fx⟩ := (h _).mpr rfl
  have cover := enclosed _ hx
  rw [fx] at cover
  exact ⟨_,cover,(solves _ hx).mp fx,fun y hy ry => (h y).mp ⟨hy,(solves _ hy).mpr ry⟩⟩

-- In parallel sections only the first two residuals change. Write
-- s and t for the projected displacement of the line origin. The
-- preconditioned correction changes by the first two columns of Y.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
  [DecidableLE R] in
theorem parallelRow (x a b c f g h s t : R) :
    x - (a*(f-s) + b*(g-t) + c*h) =
      x - (a*f + b*g + c*h) + a*s + b*t := by grind

omit [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem commonOffset (x y p : V R) : dist (sub x p) (sub y p) = dist x y := by
  have aux (a b k : R) : gap (a-k) (b-k) = gap a b := by
    unfold gap
    congr 1 <;> grind
  simp only [sub, dist, aux]

theorem differentOffsets (x p q : V R) : dist (sub x p) (sub x q) = dist p q := by
  rw [symm p q]
  have aux (a b k : R) : gap (k-a) (k-b) = gap b a := by
    unfold gap
    congr 1 <;> grind
  simp only [sub, dist, aux]

-- With the same preconditioner and parameter box, each row of
-- the image at an intermediate offset is bounded by the hull of
-- the endpoint images. The error e can be any common remainder.
omit [DecidableLE R] in
theorem offsetHull (base a b s t u v e l h w : R)
    (first : l ≤ base+a*s+b*t+e ∧ base+a*s+b*t+e ≤ h)
    (last : l ≤ base+a*u+b*v+e ∧ base+a*u+b*v+e ≤ h)
    (low : 0 ≤ w) (high : w ≤ 1) :
    let z := base+a*((1-w)*s+w*u)+b*((1-w)*t+w*v)+e
    l ≤ z ∧ z ≤ h := by
  have rest : 0 ≤ 1-w := by grind
  have := OrderedRing.mul_le_mul_of_nonneg_left first.1 rest
  have := OrderedRing.mul_le_mul_of_nonneg_left first.2 rest
  have := OrderedRing.mul_le_mul_of_nonneg_left last.1 low
  have := OrderedRing.mul_le_mul_of_nonneg_left last.2 low
  grind

-- A parameter box that serves two lines must span their projected
-- separation in every row. Failing this test calls for a smaller
-- family of lines. It cannot rule out all roots in the box.
omit [DecidableLE R] in
theorem necessarySpan {X : Type} (box : X → Prop) (row : X → R)
    (lo hi a b : R) (bounds : ∀ x, box x → lo ≤ row x ∧ row x ≤ hi)
    (first : ∃ x, box x ∧ row x = a) (last : ∃ y, box y ∧ row y = b) :
    lo - hi ≤ b - a ∧ b - a ≤ hi - lo := by
  obtain ⟨x,hx,rfl⟩ := first
  obtain ⟨y,hy,rfl⟩ := last
  have := bounds x hx
  have := bounds y hy
  grind

-- P may index all origins in a closed rectangle, not just its corners.
-- offset p is minus Y times the projected displacement. The Krawczyk
-- enclosure and its strict contraction bound are uniform on the box.
-- The isolated root is a single graph, with explicit parameter drift.
theorem parallelRoots {P : Type} (arch : Arch R) (complete : Complete R)
    {box image : V R → Prop} {root : P → V R → Prop}
    {T project : V R → V R} (offset : P → V R)
    {c : V R} {D q : R}
    (bounded : ∀ x, box x → dist x c ≤ D)
    (into : ∀ x, box (project x)) (fixed : ∀ x, box x → project x = x)
    (shrink : ∀ x y, dist (project x) (project y) ≤ dist x y)
    (factor : 0 ≤ q) (strict : q < 1)
    (enclosed : ∀ p x, box x → image (sub (T x) (offset p)))
    (inside : ∀ x, image x → box x)
    (contract : ∀ x y, box x → box y → dist (T x) (T y) ≤ q*dist x y)
    (solves : ∀ p x, box x → (sub (T x) (offset p) = x ↔ root p x)) :
    ∃ u : P → V R,
      (∀ p, image (u p) ∧ root p (u p) ∧ ∀ y, box y → root p y → y = u p) ∧
      ∀ p r, (1-q)*dist (u p) (u r) ≤ dist (offset p) (offset r) := by
  have one (p : P) := sectionRoot arch complete bounded into fixed shrink factor strict
    (enclosed p) inside (by
      intro x y hx hy
      rw [commonOffset]
      exact contract x y hx hy) (solves p)
  let u (p : P) := Classical.choose (one p)
  have holds (p : P) : image (u p) ∧ root p (u p) ∧ ∀ y, box y → root p y → y = u p :=
    Classical.choose_spec (one p)
  refine ⟨u,holds,?_⟩
  intro p r
  have hp := inside _ (holds p).1
  have hr := inside _ (holds r).1
  have fp := (solves p _ hp).mpr (holds p).2.1
  have fr := (solves r _ hr).mpr (holds r).2.1
  have bound := triangle (sub (T (u p)) (offset p)) (sub (T (u r)) (offset p))
    (sub (T (u r)) (offset r))
  rw [commonOffset, differentOffsets, fp, fr] at bound
  have := contract _ _ hp hr
  grind

-- At an origin node, solve some parameter boxes uniformly and pass
-- only the pending part to both children. The readout takes one path
-- even when the closed children overlap. Here X includes generator
-- identity, so coincident points need not describe the same root.
inductive OriginTree (P X : Type) where
  | leaf (pending : P → X → Prop)
  | keep (branch : P → X → Prop) (rest : OriginTree P X)
  | fork (upper : P → Bool) (left right : OriginTree P X)

def OriginTree.read {P X : Type} (p : P) (x : X) : OriginTree P X → Prop
  | .leaf pending => pending p x
  | .keep branch rest => branch p x ∨ rest.read p x
  | .fork upper left right => if upper p then right.read p x else left.read p x

inductive Accounts {P X : Type} :
    (P → Prop) → (P → X → Prop) → OriginTree P X → Prop where
  | stop {region roots pending} (retains : ∀ p, region p → ∀ x, roots p x → pending p x) :
      Accounts region roots (.leaf pending)
  | isolate {region roots branch pending rest}
      (cover : ∀ p, region p → ∀ x, roots p x → branch p x ∨ pending p x)
      (child : Accounts region pending rest) :
      Accounts region roots (.keep branch rest)
  | divide {region roots lower higher left right} (upper : P → Bool)
      (low : ∀ p, region p → upper p = false → lower p)
      (high : ∀ p, region p → upper p = true → higher p)
      (a : Accounts lower roots left) (b : Accounts higher roots right) :
      Accounts region roots (.fork upper left right)

theorem Accounts.read_complete {P X : Type} {region roots} {tree : OriginTree P X}
    (audit : Accounts region roots tree) (p : P) (x : X)
    (inside : region p) (isRoot : roots p x) : tree.read p x := by
  induction audit with
  | stop retains => exact retains p inside x isRoot
  | isolate cover _ ih =>
    exact (cover p inside x isRoot).imp_right (ih inside)
  | divide upper low high _ _ l r =>
    simp only [OriginTree.read]
    cases h : upper p with
    | false => simpa using l (low p inside h) isRoot
    | true => simpa using r (high p inside h) isRoot

-- A point query keeps all the inherited branches and revisits
-- only its pending boxes. The new predicate includes residual
-- work at a budget stop, as in Accounts.stop.
def OriginTree.finish {P X : Type} (f : (P → X → Prop) → P → X → Prop) :
    OriginTree P X → OriginTree P X
  | .leaf pending => .leaf (f pending)
  | .keep branch rest => .keep branch (rest.finish f)
  | .fork upper left right => .fork upper (left.finish f) (right.finish f)

theorem OriginTree.read_finish {P X : Type} (tree : OriginTree P X)
    (f : (P → X → Prop) → P → X → Prop) (p : P) (x : X)
    (retains : ∀ pending, pending p x → f pending p x)
    (covered : tree.read p x) : (tree.finish f).read p x := by
  induction tree with
  | leaf pending => exact retains pending covered
  | keep branch rest ih =>
    simp only [finish, read] at *
    exact covered.imp_right ih
  | fork upper left right ihl ihr =>
    simp only [finish, read] at *
    split at covered <;> simp_all

omit [DecidableLE R] in
theorem closedSplit (a m b x : R) (inParent : a ≤ x ∧ x ≤ b) :
    (x < m → a ≤ x ∧ x ≤ m) ∧ (¬ x < m → m ≤ x ∧ x ≤ b) := by grind

-- In one blocking row the image width is the sum of the fixed
-- remainder and translated width. A midpoint split of the origin
-- variable responsible for width d reduces the bound by d/2.
omit [DecidableLE R] in
theorem translatedWidth (l h u v a b : R) (d : 0 < v-u)
    (half : 2*(b-a) = v-u) :
    h+b-(l+a) < h+v-(l+u) := by grind

-- Solve a blocking row backwards. Applying this identity to each
-- displacement in turn preserves every feasible pair, even when
-- a preceding row has already tightened the other displacement.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
  [DecidableLE R] in
theorem recoverDisplacement (x e a b s t inv : R)
    (row : x = e + a*s + b*t) (inverse : inv*a = 1) :
    s = inv*(x-e-b*t) := by
  have := congrArg (fun z => z*s) inverse
  grind

-- Joining two consecutive time slabs leaves the source rectangle
-- unchanged. When every remaining root lies in the smaller hull,
-- searching it is equivalent to searching both original slabs.
omit [DecidableLE R] in
theorem rejoinSlabs (a m b l h : R) (root : R → Prop)
    (lo : a ≤ l) (hi : h ≤ b)
    (retained : ∀ t, root t → ((a ≤ t ∧ t ≤ m) ∨ (m ≤ t ∧ t ≤ b)) →
      l ≤ t ∧ t ≤ h) (t : R) :
    (root t ∧ ((a ≤ t ∧ t ≤ m) ∨ (m ≤ t ∧ t ≤ b))) ↔
    (root t ∧ l ≤ t ∧ t ≤ h) := by grind

-- Continue even when the corrector does not send the parameter box
-- into itself. Only the argument of the next iteration is clamped.
-- The *unclamped* result decides membership in the support domain.
theorem continued (arch : Arch R) (complete : Complete R)
    {I : R → Prop} {box : V R → Prop} {T : R → V R → V R}
    {project : V R → V R} {c : V R} {D q B : R}
    (bounded : ∀ x, box x → dist x c ≤ D)
    (into : ∀ x, box (project x)) (fixed : ∀ x, box x → project x = x)
    (shrink : ∀ x y, dist (project x) (project y) ≤ dist x y)
    (factor : 0 ≤ q) (strict : q < 1)
    (contract : ∀ s, I s → ∀ x y, box x → box y → dist (T s x) (T s y) ≤ q*dist x y)
    (drift : ∀ s t, I s → I t → ∀ x, box x → dist (T s x) (T t x) ≤ B*gap s t) :
    ∃ w : R → V R,
      (∀ s, I s → T s (project (w s)) = w s) ∧
      (∀ s, I s → ∀ x, (box x ∧ T s x = x) ↔ (box (w s) ∧ x = w s)) ∧
      (∀ s t, I s → I t → (1-q)*dist (project (w s)) (project (w t)) ≤ B*gap s t) := by
  obtain ⟨u,hu,motion⟩ := rectangle arch complete (I := I) (T := fun s x => project (T s x))
    bounded into fixed shrink factor strict (B := B) (fun _ _ _ _ => into _)
    (fun s hs x y hx hy => Std.le_trans (shrink _ _) (contract s hs x y hx hy))
    (fun s t hs ht x hx => Std.le_trans (shrink _ _) (drift s t hs ht x hx))
  let w s := T s (u s)
  have clip (s) (hs : I s) : project (w s) = u s := ((hu s hs _).mpr rfl).2
  refine ⟨w,fun s hs => by rw [clip s hs],?_,?_⟩
  · intro s hs x
    constructor
    · rintro ⟨hx,h⟩
      have e := (hu s hs x).mp ⟨hx, by rw [h,fixed _ hx]⟩
      have eq : w s = x := by unfold w; rw [← e,h]
      exact ⟨eq.symm ▸ hx,eq.symm⟩
    · rintro ⟨hx,rfl⟩
      have e := clip s hs
      rw [fixed _ hx] at e
      exact ⟨hx,congrArg (T s) e⟩
  · intro s t hs ht
    rw [clip s hs,clip t ht]
    exact motion s t hs ht

-- Permute the blocking parameter to x, scale the origin offset by
-- its nonzero coefficient there, and hold the other origin axes fixed.
-- Eliminating that offset gives a second corrector for the crossing.
def shiftRow (a : V R) (s b c : R) : V R := ⟨a.x+s,a.y+b*s,a.z+c*s⟩

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R] in
theorem crossing (a w : V R) (s b c edge : R) :
    (w = shiftRow a s b c ∧ w.x = edge) ↔
    (s = edge-a.x ∧ w = shiftRow a (edge-a.x) b c) := by
  unfold shiftRow
  grind

-- In scaled coordinates, if the response in the pivot row were
-- reversed, the positive offset could be no larger than that row's
-- remainder. The reduced row bounds then force all three differences
-- strictly below their own maximum.
theorem crossing_order (u v a d : V R) (s t b c : R)
    (p : u = shiftRow a s b c) (r : v = shiftRow d t b c) (inc : s < t)
    (bx : a.x-d.x < dist u v)
    (strictY : gap a.y d.y + gap b 0 * gap a.x d.x < dist u v)
    (strictZ : gap a.z d.z + gap c 0 * gap a.x d.x < dist u v) :
    u.x < v.x := by
  by_cases h : u.x < v.x
  · exact h
  have step : gap s t ≤ gap a.x d.x := by
    rw [gap_le]
    unfold shiftRow at p r
    have := gap_le.mp (Std.le_refl (gap a.x d.x))
    grind
  have hy := support (p := b) (x := s-t) (Std.le_refl (gap b 0))
    (by rw [gap_le]; have := gap_le.mp step; grind : gap (s-t) 0 ≤ gap a.x d.x)
  have hz := support (p := c) (x := s-t) (Std.le_refl (gap c 0))
    (by rw [gap_le]; have := gap_le.mp step; grind : gap (s-t) 0 ≤ gap a.x d.x)
  have := gap_le.mp hy
  have := gap_le.mp hz
  have := gap_le.mp (Std.le_refl (gap a.y d.y))
  have := gap_le.mp (Std.le_refl (gap a.z d.z))
  unfold shiftRow at p r
  have ux : gap u.x v.x < dist u v := by unfold gap larger; split <;> grind
  have uy : gap u.y v.y < dist u v := by unfold gap larger; split <;> grind
  have uz : gap u.z v.z < dist u v := by unfold gap larger; split <;> grind
  unfold dist larger at ux uy uz
  grind

-- The eliminated row also has a contraction test. Its fixed point
-- determines the unique origin coordinate for the parameter crossing,
-- including when another parameter is already clamped.
def boundaryMap (a : V R) (b c edge : R) :=
  shiftRow a (edge-a.x) b c

theorem crossingGraph (arch : Arch R) (complete : Complete R)
    {I : R → Prop} {box : V R → Prop} {T : R → V R → V R}
    {project : V R → V R} {center : V R} {D q B : R} (b c edge : R)
    (bounded : ∀ x, box x → dist x center ≤ D)
    (into : ∀ x, box (project x)) (fixed : ∀ x, box x → project x = x)
    (shrink : ∀ x y, dist (project x) (project y) ≤ dist x y)
    (factor : 0 ≤ q) (strict : q < 1)
    (contract : ∀ s, I s → ∀ x y, box x → box y →
      dist (boundaryMap (T s x) b c edge) (boundaryMap (T s y) b c edge) ≤ q*dist x y)
    (drift : ∀ s t, I s → I t → ∀ x, box x →
      dist (boundaryMap (T s x) b c edge) (boundaryMap (T t x) b c edge) ≤ B*gap s t) :
    ∃ cut : R → R, ∀ s, I s → ∀ t,
      (∃ w, w = shiftRow (T s (project w)) t b c ∧ w.x = edge) ↔ t = cut s := by
  let G s x := boundaryMap (T s x) b c edge
  obtain ⟨u,hu,_⟩ := rectangle arch complete (I := I) (T := fun s x => project (G s x))
    bounded into fixed shrink factor strict (B := B) (fun _ _ _ _ => into _)
    (fun s hs x y hx hy => Std.le_trans (shrink _ _) (contract s hs x y hx hy))
    (fun s t hs ht x hx => Std.le_trans (shrink _ _) (drift s t hs ht x hx))
  refine ⟨fun s => edge-(T s (u s)).x,?_⟩
  intro s hs t
  constructor
  · rintro ⟨w,eq⟩
    obtain ⟨et,ew⟩ := (crossing _ _ _ _ _ _).mp eq
    have hp : project w = u s := (hu s hs _).mp ⟨into w,congrArg project ew.symm⟩
    rw [et,hp]
  · rintro rfl
    have hp : project (G s (u s)) = u s := ((hu s hs _).mpr rfl).2
    refine ⟨G s (u s),?_⟩
    rw [hp]
    exact (crossing _ _ _ _ _ _).mpr ⟨rfl,rfl⟩

-- After choosing the sign of the row coordinate, crossing_order gives
-- strictly positive motion. The sign of the side inequality then selects
-- which half of the row survives, including its endpoint.
omit [DecidableLE R] in
theorem crossingHalf (w : R → R) (e h t : R)
    (inc : ∀ a b, a < b → w a < w b) (atEdge : w e = h) :
    (h ≤ w t ↔ e ≤ t) ∧ (w t ≤ h ↔ t ≤ e) := by
  have u := inc t e
  have v := inc e t
  clear inc
  by_cases q : e = t
  · subst t
    grind
  have cases : t < e ∨ e < t := by grind
  rcases cases with lt | gt
  · have := u lt
    grind
  · have := v gt
    grind

-- Sweep a single transverse coordinate through a regular origin cell.
-- Each certified inequality is a half line, after orienting its cut.
-- The last entrance and first exit clip the entire continued graph.
omit [DecidableLE R] [CommRing R] [LT R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem crossingWindow {X : Type} (branch : R → X) (root : R → X → Prop)
    (enters exits : R → Prop) (a b : R)
    (graph : ∀ t x, root t x ↔ x = branch t ∧
      (∀ e, enters e → e ≤ t) ∧ (∀ e, exits e → t ≤ e))
    (lastIn : enters a) (firstOut : exits b)
    (latest : ∀ e, enters e → e ≤ a) (earliest : ∀ e, exits e → b ≤ e)
    (t : R) (x : X) :
    root t x ↔ x = branch t ∧ a ≤ t ∧ t ≤ b := by
  rw [graph]
  constructor
  · rintro ⟨p,l,h⟩
    exact ⟨p,l a lastIn,h b firstOut⟩
  · rintro ⟨p,l,h⟩
    exact ⟨p,fun e he => Std.le_trans (latest e he) l,
      fun e he => Std.le_trans h (earliest e he)⟩

-- A strict separation of enclosures selects one active constraint.
-- Coincident corners require a separate analysis.
omit [DecidableLE R] in
theorem winningCut (a b l h : R) (left : a ≤ h) (right : l ≤ b)
    (apart : h < l) : a < b := by grind

-- At a shared parameter cut the two crossing coordinates need not
-- have identical floating enclosures. Containment transfers a witness
-- of the SAME equations on the common side. Uniqueness for the second
-- crossing identifies both the origin coordinate and the parameters.
theorem commonCut {S X : Type} (root : S → X → Prop) (inside : X → Prop)
    (side : X → Prop) (s t : S) (x y : X)
    (project : X → X) (T : S → X → X)
    (fixed : ∀ z, inside z → project z = z)
    (correct : ∀ u z, root u z → inside z → T u z = z)
    (graph : ∀ u, (∃ z, T u (project z) = z ∧ side z) ↔ u = t)
    (unique : ∀ z, T t (project z) = z → z = y)
    (old : root s x) (onSide : side x) (fits : inside x) :
    s = t ∧ x = y := by
  have eq : T s (project x) = x := by rw [fixed x fits, correct s x old fits]
  have hit := (graph s).mp ⟨x,eq,onSide⟩
  rw [hit] at eq
  exact ⟨hit,unique x eq⟩

-- The artificial cut can be removed. Roots on the cut belong to
-- both closed windows but determine a single value in the union.
theorem sewWindows {X : Type} (a m b : R) (l r : R → X)
    (left : a ≤ m) (right : m ≤ b) (same : l m = r m)
    (t : R) (x : X) :
    ((a ≤ t ∧ t ≤ m ∧ x = l t) ∨ (m ≤ t ∧ t ≤ b ∧ x = r t)) ↔
      a ≤ t ∧ t ≤ b ∧ x = (if t ≤ m then l t else r t) := by
  split <;> grind

-- Project the support to scan X and transverse Y. For a third
-- constraint G, the tangent of Y,G constant is dY × dG. Pad a
-- two-parameter support by the unused coordinate G = z.
section Fold
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]
    [OrderedRing R] [DecidableLE R]

def plusV (a b : V R) : V R := ⟨a.x+b.x,a.y+b.y,a.z+b.z⟩

def triple (a b c : V R) :=
  a.x * (b.y*c.z - b.z*c.y) + a.y * (b.z*c.x - b.x*c.z) +
  a.z * (b.x*c.y - b.y*c.x)

-- H = det(dX,dY,dG). On the tangent, the first rate of X is H
-- and its second rate at H=0 is the following augmented determinant.
theorem foldTest (dx dy dg dh : V R)
    (critical : triple dx dy dg = 0) (simple : triple dy dg dh ≠ 0) :
    triple dy dy dg = 0 ∧ triple dg dy dg = 0 ∧
    triple dx dy dg = 0 ∧ triple dh dy dg ≠ 0 := by
  unfold triple at *
  grind

-- Differentiate the polynomial determinant along each parameter.
theorem foldColumn (a b c u v w : V R) :
    triple (plusV a u) (plusV b v) (plusV c w) - triple a b c -
      triple u v c - triple u b w - triple a v w - triple u v w =
    triple u b c + triple a v c + triple a b w := by
  simp only [triple,plusV]
  grind
end Fold

-- Work in a local tangent coordinate with the orientation chosen
-- so that the second rate is positive. The two secant premises follow
-- from the mean-value theorem for X and its rate. They establish a
-- strict minimum and injective arms, even if the root is not sampled.
omit [DecidableLE R] in
theorem foldArms (x rate : R → R) (l m h : R) (turn : rate m = 0)
    (rise : ∀ a b, l ≤ a → a < b → b ≤ h → rate a < rate b)
    (secant : ∀ a b, l ≤ a → a < b → b ≤ h →
      ∃ q, a < q ∧ q < b ∧ x b - x a = (b-a)*rate q)
    (a b : R) (lo : l ≤ a) (lt : a < b) (hi : b ≤ h)
    (inside : l ≤ m ∧ m ≤ h) :
    (b ≤ m → x b < x a) ∧ (m ≤ a → x a < x b) := by
  obtain ⟨q,hq,qb,eq⟩ := secant a b lo lt hi
  have pos : 0 < b-a := by grind
  constructor
  · intro before
    have r := rise q m (by grind) (by grind) inside.2
    have neg : 0 < -rate q := by grind
    have := OrderedRing.mul_pos pos neg
    grind
  · intro after
    have r := rise m q inside.1 (by grind) (by grind)
    have up : 0 < rate q := by grind
    have := OrderedRing.mul_pos pos up
    grind

-- A two-dimensional strip uses an enclosure of the *whole* graph
-- on a transverse interval. A different cut may win outside it.
theorem stripSeam {X : Type} (I : R → Prop) (a b c : R → R)
    (left right : R → R → X) (l h : R)
    (ordered : ∀ y, I y → a y ≤ b y ∧ b y ≤ c y)
    (enclosed : ∀ y, I y → l ≤ b y ∧ b y ≤ h)
    (same : ∀ y, I y → ∀ t, l ≤ t → t ≤ h → t = b y → left y t = right y t)
    (y : R) (hy : I y) (t : R) (u v : X)
    (one : (a y ≤ t ∧ t ≤ b y ∧ u = left y t) ∨
           (b y ≤ t ∧ t ≤ c y ∧ u = right y t))
    (two : (a y ≤ t ∧ t ≤ b y ∧ v = left y t) ∨
           (b y ≤ t ∧ t ≤ c y ∧ v = right y t)) : u = v := by
  obtain ⟨low,high⟩ := enclosed y hy
  obtain ⟨p,q⟩ := ordered y hy
  have join := same y hy _ low high rfl
  have graph := sewWindows _ _ _ _ _ p q join t
  exact ((graph u).mp one).2.2.trans ((graph v).mp two).2.2.symm

-- A point of the nullspace of J is fixed by I - Y J. A norm
-- contraction of the latter excludes singularity even when a direct
-- interval expansion of det J is too wide. No inverse axiom for Y.
theorem projectedRank (J Y : V R → V R) (q : R)
    (strict : q < 1) (atZero : Y zero = zero)
    (shrink : ∀ x, dist (sub x (Y (J x))) zero ≤ q * dist x zero)
    (v : V R) (null : J v = zero) : v = zero := by
  have h := shrink v
  rw [null, atZero] at h
  have e : sub v zero = v := by clear shrink; cases v; simp only [sub,zero,V.mk.injEq]; grind
  rw [e] at h
  apply separate
  apply Classical.byContradiction
  intro bad
  have := OrderedRing.mul_pos (show 0 < 1-q by grind)
    (show 0 < dist v zero by grind)
  grind

-- A regular projection maps a boundary corner to two independent
-- tangent directions. For G = 0, the two parameter cuts can be used
-- as coordinates if the remaining partial is nonzero. Their tangent
-- vectors are scaled to avoid division by that partial.
section Corner
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]
    [OrderedRing R] [DecidableLE R]
theorem cornerArea (a b g : V R) :
    (a.x*g.z-a.z*g.x)*(b.y*g.z-b.z*g.y) -
    (a.y*g.z-a.z*g.y)*(b.x*g.z-b.z*g.x) = g.z*triple a b g := by
  unfold triple
  grind
end Corner

-- At a repeated knot the two charts agree on the point but their
-- normal speeds can differ. Closed intervals keep BOTH limiting
-- contacts. At the knot itself do not interpolate the speeds.
omit [DecidableLE R] in
theorem knotContacts (a k b : R) (l r : R → R) (before : a ≤ k) (after : k ≤ b)
    (t : R) :
    ((a ≤ t ∧ t ≤ k ∧ l t = 0) ∨ (k ≤ t ∧ t ≤ b ∧ r t = 0)) ↔
    (a ≤ t ∧ t < k ∧ l t = 0) ∨ (k < t ∧ t ≤ b ∧ r t = 0) ∨
    (t = k ∧ (l k = 0 ∨ r k = 0)) := by
  grind

end LineSection

end Discovery

theorem parametric (arch : Arch R) (complete : Complete R)
    (A D : Patch R) (P : V R → V R) (faithful : ∀ v, P v = zero ↔ v = zero)
    {c : V R} {r h q B E : R} (W : Window (corrector A D P) c r h q B E) :
    ∃ curve, Branch (corrector A D P) (meets A D) c r h q B curve :=
  W.continuation arch complete _ (exact_root A D P faithful)

-- Branch identity when re-centering in the same parameter chart.
-- The old endpoint's enclosure must be inside the new box. Overlap
-- of the two boxes alone would not suffice.
theorem handoff {x y p c : V R} {r e : R} {solves : V R → Prop}
    (old : solves x) (near : dist x p ≤ e) (fits : e + dist p c ≤ r)
    (next : ∀ z, dist z c ≤ r → (solves z ↔ z = y)) : x = y := by
  have := triangle x p c
  exact (next x (by grind)).mp old

-- Two genuine branches. A(s,u) = (s,u,u-u²-s²), D(v,w) = (v,w,0).
-- The preconditioner is the inverse of the three-column Jacobian at zero.
namespace Paraboloid

def A (s u : R) : V R := ⟨s,u,u-u*u-s*s⟩
def D (v w : R) : V R := ⟨v,w,0⟩
def P (v : V R) : V R := ⟨v.z,-v.x,v.z-v.y⟩
def step (s : R) (x : V R) : V R := ⟨x.x*x.x+s*s,s,x.x*x.x+s*s⟩

section Algebra
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
    [DecidableLE R]

theorem faithful (v : V R) : P v = zero ↔ v = zero := by
  cases v
  simp only [P,zero,V.mk.injEq]
  grind

theorem formula : corrector (R:=R) A D P = step := by
  funext s x
  unfold corrector A D sub P step
  simp only [V.mk.injEq]
  grind

end Algebra

-- No derivative or root oracle. Both secants factor exactly.
theorem box {r h q : R} (hr : 4*r = 1) (hh : 8*h = 1) (hq : 2*q = 1) :
    Window (corrector A D P) zero r h q 1 0 := by
  rw [formula]
  refine ⟨by grind,by grind,by grind,by grind,by grind,?_,?_,?_,?_⟩
  · have h0 : step (0:R) zero = zero := by
      simp only [step,zero,V.mk.injEq]
      grind
    rw [h0,self]; grind
  · have := congrArg (fun v => v*r) hq
    grind
  · intro s _ u v hu hv
    have hu' := gap_le.mp (dist_le.mp hu).1
    have hv' := gap_le.mp (dist_le.mp hv).1
    simp only [zero] at hu' hv'
    have a : RowBound q u v (u.x*u.x+s*s) (v.x*v.x+s*s) := by
      refine ⟨⟨u.x+v.x,0,0⟩,?_,?_⟩
      · simp only [row]; grind
      · simp only [weight,gap_self]
        have : gap (u.x+v.x) 0 ≤ q := gap_le.mpr (by grind)
        grind
    have b : RowBound q u v s s := by
      refine ⟨zero,?_,?_⟩
      · simp only [row,zero]; grind
      · simp only [weight,zero,gap_self]; grind
    exact rows a b a
  · intro s t hs ht x _
    have hs' := gap_le.mp hs
    have ht' := gap_le.mp ht
    have bound : gap (s+t) 0 ≤ 1 := gap_le.mpr (by grind)
    have := gap_le.mp (scaled (a:=s+t) (Std.le_refl (gap s t)))
    have := OrderedRing.mul_le_mul_of_nonneg_right bound (gap_pos s t)
    simp only [dist_le,step]
    have : gap (x.x*x.x+s*s) (x.x*x.x+t*t) ≤ 1*gap s t := gap_le.mpr (by grind)
    grind

theorem example_branch (arch : Arch R) (complete : Complete R)
    {r h q : R} (hr : 4*r = 1) (hh : 8*h = 1) (hq : 2*q = 1) :
    ∃ curve, Branch (corrector A D P) (meets A D) zero r h q 1 curve ∧ curve 0 = zero := by
  obtain ⟨u,branch⟩ := parametric arch complete A D P faithful (box hr hh hq)
  have m : meets (R:=R) A D 0 zero := by
    simp only [meets,A,D,zero,V.mk.injEq]
    grind
  have atZero := branch.graph 0 (by rw [gap_self]; grind) zero (by rw [self]; grind)
  exact ⟨u,branch,(atZero.mp m).symm⟩

-- Reflect in u = 1/2. Even at nonzero s a second *exact* intersection
-- exists. It must be rejected by position, not by residual.
theorem competitor {r s : R} {u : V R} (hr : 4*r = 1)
    (inside : dist u zero ≤ r) (root : meets A D s u) :
    ∃ v, meets A D s v ∧ r < dist v zero ∧ 2*r ≤ dist v u := by
  let v : V R := ⟨1-u.x,u.y,1-u.z⟩
  have hu := gap_le.mp (dist_le.mp inside).1
  have hv := gap_le.mp (components v zero).1
  have sep := gap_le.mp (components v u).1
  simp only [v,zero] at hu hv sep
  refine ⟨v,?_,by simp only [v,zero]; grind,by simp only [v]; grind⟩
  simp only [v,meets,A,D,V.mk.injEq] at root ⊢
  grind

end Paraboloid

end Continuation
