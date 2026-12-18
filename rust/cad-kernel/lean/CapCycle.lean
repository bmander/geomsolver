import Std

/- A closed component of the zero normal-speed set on a periodic
   source band. Each patch uses a local ray chart to check coverage.
   The scalar graph existence, valid periodic trim and oriented ray
   counts are hypotheses. Adjacent pieces share a source fiber. -/
namespace CapCycle
open Lean.Grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Every split covers its parent. Open-right ownership prevents
-- duplicating the common vertex when enumerating the cycle.
theorem split (a b m u : R) (h : a < m) (k : m < b) :
    (a ≤ u ∧ u < b ↔ (a ≤ u ∧ u < m) ∨ (m ≤ u ∧ u < b)) ∧
    ¬ ((a ≤ u ∧ u < m) ∧ (m ≤ u ∧ u < b)) := by grind

-- A list is built in source order by replacing a parent with both
-- children. Partial subtrees with an unresolved interval do not give
-- this certificate. Each accepted leaf discharges its own geometry.
inductive Partition (ok : R → R → Prop) : R → R → List (R × R) → Prop where
  | leaf {a b} (lt : a < b) (pass : ok a b) : Partition ok a b [(a,b)]
  | node {a b m xs ys} (left : a < m) (right : m < b)
      (p : Partition ok a m xs) (q : Partition ok m b ys) :
      Partition ok a b (xs ++ ys)

def owns (u : R) (ab : R × R) := ab.1 ≤ u ∧ u < ab.2

theorem bounded {ok : R → R → Prop} {a b : R} {xs : List (R × R)}
    (p : Partition ok a b xs) {x : R × R} (mem : x ∈ xs) :
    a ≤ x.1 ∧ x.2 ≤ b ∧ ok x.1 x.2 := by
  induction p with
  | leaf lt pass =>
    simp at mem
    subst x
    exact ⟨by grind, by grind, pass⟩
  | node l r _ _ ih jh =>
    rcases List.mem_append.mp mem with i | j
    · have := ih i
      grind
    · have := jh j
      grind

theorem cover {ok : R → R → Prop} {a b : R} {xs : List (R × R)}
    (p : Partition ok a b xs) (u : R) (hu : a ≤ u ∧ u < b) :
    ∃ x ∈ xs, owns u x ∧ ok x.1 x.2 ∧ ∀ y ∈ xs, owns u y → y = x := by
  induction p with
  | leaf lt pass =>
    exact ⟨_, List.mem_singleton_self _, hu, pass, fun y h _ => List.mem_singleton.mp h⟩
  | @node a b m xs ys l r p q ih jh =>
    rcases (split a b m u l r).1.mp hu with i | j
    · obtain ⟨x,hx,h,pass,unique⟩ := ih i
      refine ⟨x, List.mem_append_left _ hx, h, pass, ?_⟩
      intro y hy own
      rcases List.mem_append.mp hy with v | w
      · exact unique y v own
      · have := (bounded q w).1
        unfold owns at own
        grind
    · obtain ⟨x,hx,h,pass,unique⟩ := jh j
      refine ⟨x, List.mem_append_right _ hx, h, pass, ?_⟩
      intro y hy own
      rcases List.mem_append.mp hy with v | w
      · have := (bounded p v).2.1
        unfold owns at own
        grind
      · exact unique y w own

-- The outer padded value covers the exact period. Only roots in
-- the inner strip can be accepted. Distinct turns cannot both fit.
theorem cut (p inner outer a u v : R) (lo : inner ≤ p) (hi : p ≤ outer)
    (hu : a < u ∧ u < a+inner) (hv : a < v ∧ v < a+inner) :
    a+p ≤ a+outer ∧ -p < v-u ∧ v-u < p := by grind

-- The inward normal-speed derivative in the graph direction
-- fixes the cap side throughout each arc. Equality at the two
-- ends follows from the same unique zero, even across a recut.
theorem join {V P R : Type} [OfNat R 0] (g : R → V → R) (x : R → V → P)
    (a b : R) (u v : V)
    (ga : g a u = 0) (gb : g b v = 0)
    (unique : ∀ w z, g a w = 0 → g a z = 0 → w = z)
    (same : ∀ w, g a w = g b w ∧ x a w = x b w) :
    u = v ∧ x a u = x b v := by
  have e := unique v u ((same v).1.trans gb) ga
  subst v
  exact ⟨rfl, (same u).2⟩

-- A projected source zero inside a cap uniqueness box is the
-- region's cap lift. The local graph therefore uses this very
-- zero, independently of the choice of pivot or ray.
theorem transfer {V P R : Type} [OfNat R 0] (proj : V → P) (g : V → R) (inside : V → Prop)
    (lift : P → V) (v : V) (hv : inside v) (zero : g v = 0)
    (sole : ∀ p w, inside w → proj w = p → w = lift p) :
    lift (proj v) = v ∧ g (lift (proj v)) = 0 := by
  rw [←sole (proj v) v hv rfl]
  exact ⟨rfl,zero⟩

-- The source evaluation, including its time and selected equations,
-- repeats after one turn. A translated preimage in the next chart's
-- uniqueness region identifies exactly the same visit. This applies
-- independently to both visits at a regular depth exchange.
theorem recut {R V P : Type} [CommRing R] (p u : R) (v : V) (x : R → V → P)
    (period : ∀ r w, x (r+p) w = x r w)
    (t : R) (w : V) (inside : R → V → Prop)
    (one : ∀ s z, inside s z → x s z = x u v → (s,z) = (t,w))
    (r : R) (turn : r = u ∨ r = u+p ∨ r = u-p)
    (accept : inside r v) :
    r = t ∧ v = w ∧ x t w = x u v := by
  have eq : x r v = x u v := by
    rcases turn with a | b | c
    · rw [a]
    · rw [b,period]
    · have add : r+p = u := by grind
      exact (period r v).symm.trans (congrArg (fun s => x s v) add)
  obtain ⟨a,b⟩ := Prod.mk.inj (one r v accept eq)
  exact ⟨a,b,by rw [←a,←b,eq]⟩

-- The ordered integer counts are converted to the source outward
-- orientation before comparison. A reversed view swaps both sides.
def counts (outward : Bool) (a b : Nat) := if outward then (a,b) else (b,a)
theorem orient (s : Bool) (i j : Nat) : counts (!s) j i = counts s i j := by
  cases s <;> rfl

end CapCycle
