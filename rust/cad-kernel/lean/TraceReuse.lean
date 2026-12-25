import Std

/- A section is a stream of Newton attempts reduced in traversal order.
   This model is conditional on a deterministic solver for a fixed tool,
   motion and index. It makes no claim that all geometric roots were found. -/
namespace TraceReuse

variable {K H S : Type}

/-- A cached failure is different from an unvisited seed. -/
def Sound (solve : K → Option H) (memo : K → Option (Option H)) : Prop :=
  ∀ k h, memo k = some h → solve k = h

-- Inserting a computed result (including none), or forgetting an
-- arbitrary set of entries, preserves the invariant.
theorem put [DecidableEq K] {solve : K → Option H} {memo : K → Option (Option H)}
    (valid : Sound solve memo) (key : K) :
    Sound solve (fun k => if k = key then some (solve key) else memo k) := by
  intro k value h
  by_cases eq : k = key
  · subst k
    simpa using h
  · exact valid k value (by simpa [eq] using h)

theorem evict {solve : K → Option H} {memo : K → Option (Option H)}
    (valid : Sound solve memo) (drop : K → Bool) :
    Sound solve (fun k => if drop k then none else memo k) := by
  intro k value h
  dsimp only at h
  split at h
  · contradiction
  · exact valid k value h

def replay (solve : K → Option H) (memo : K → Option (Option H)) (k : K) :=
  match memo k with
  | none => solve k
  | some h => h

theorem replay_eq {solve : K → Option H} {memo : K → Option (Option H)}
    (valid : Sound solve memo) : replay solve memo = solve := by
  funext k
  unfold replay
  cases h : memo k with
  | none => rfl
  | some v => exact (valid k v h).symm

-- No commutativity or transitivity assumption on the proximity filter.
-- In particular we must replay individual seeds before merging close hits.
theorem ordered_replay {solve : K → Option H} {memo : K → Option (Option H)}
    (valid : Sound solve memo) (keys : List K)
    (push : S → H → S) (initial : S) :
    (keys.filterMap (replay solve memo)).foldl push initial =
      (keys.filterMap solve).foldl push initial := by
  rw [replay_eq valid]

theorem ordered_batches (batches : List (List H)) (push : S → H → S) (s : S) :
    batches.foldl (fun state batch => batch.foldl push state) s =
      batches.flatten.foldl push s := by
  induction batches generalizing s with
  | nil => rfl
  | cons a b ih => simp only [List.foldl_cons, List.flatten_cons, List.foldl_append, ih]

-- The forward probe records attempts in leaf order. The full line consumes
-- just the head of this tape on a matching index. No subset property of
-- floating-point box tests is required, even a stale cursor just loses work.
def merge [DecidableEq K] (solve : K → Option H) :
    List K → List (K × Option H) → List H
  | [], _ => []
  | k :: ks, saved =>
    match saved with
    | [] => (solve k).toList ++ merge solve ks []
    | (i,h) :: tail =>
      if i = k then h.toList ++ merge solve ks tail
      else (solve k).toList ++ merge solve ks saved

theorem merge_eq [DecidableEq K] (solve : K → Option H)
    (full forward : List K) :
    merge solve full (forward.map fun i => (i,solve i)) = full.filterMap solve := by
  induction full generalizing forward with
  | nil => rfl
  | cons k ks ih =>
    cases forward with
    | nil =>
      rw [List.map_nil, merge, show merge solve ks [] = ks.filterMap solve from ih []]
      cases h : solve k <;> simp [h]
    | cons i tail =>
      rw [List.map_cons, merge]
      split
      · subst i
        rw [ih]
        cases h : solve k <;> simp [h]
      · rw [show merge solve ks ((i,solve i) :: tail.map fun j => (j,solve j)) =
              ks.filterMap solve from ih (i :: tail)]
        cases h : solve k <;> simp [h]

-- The stopping test on signed intersections checks every prefix, including
-- the final zero. An empty list is balanced only from depth zero.
def balanced (depth : Int) : List Int → Bool
  | [] => decide (depth = 0)
  | x :: xs => decide (0 ≤ depth + x) && balanced (depth+x) xs

theorem suffix (depth : Int) (xs ys : List Int) :
    balanced depth (xs ++ ys) = true ↔
      (∀ a b : List Int, xs = a ++ b → a ≠ [] → 0 ≤ depth + a.sum) ∧
        balanced (depth + xs.sum) ys = true := by
  induction xs generalizing depth with
  | nil => simp
  | cons x xs ih =>
    simp only [List.cons_append, balanced, Bool.and_eq_true, decide_eq_true_eq, ih,
      List.sum_cons, ← Int.add_assoc]
    constructor
    · rintro ⟨h,⟨safe,finish⟩⟩
      refine ⟨?_,finish⟩
      rintro (_|⟨a,as⟩) b eq ne
      · contradiction
      simp only [List.cons_append, List.cons.injEq] at eq
      rcases eq with ⟨rfl,rfl⟩
      by_cases e : as = []
      · simp [e,h]
      simpa only [List.sum_cons, ← Int.add_assoc] using safe as b rfl e
    · rintro ⟨safe,finish⟩
      refine ⟨by simpa using safe [x] xs rfl (by simp),?_,finish⟩
      intro a b eq _
      simpa only [List.sum_cons, ← Int.add_assoc] using
        safe (x::a) b (by simp [eq]) (by simp)

theorem stopping_rule (events : List Int) :
    balanced 0 events = true ↔
      (∀ a b : List Int, events = a ++ b → a ≠ [] → 0 ≤ a.sum) ∧
        events.sum = 0 := by
  simpa [balanced] using suffix 0 events []

-- A continuation decision can choose a different next seed, step size
-- or even branch on failure. Exact reuse preserves the whole adaptive walk.
def walk (solve : K → Option H) (choose : S → K)
    (advance : S → Option H → S) (s : S) : Nat → S
  | 0 => s
  | n + 1 => walk solve choose advance (advance s (solve (choose s))) n

theorem continuation {solve : K → Option H} {memo : K → Option (Option H)}
    (valid : Sound solve memo) (choose : S → K)
    (advance : S → Option H → S) (s : S) (budget : Nat) :
    walk (replay solve memo) choose advance s budget =
      walk solve choose advance s budget := by rw [replay_eq valid]

end TraceReuse
