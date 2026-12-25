import Std

/- A tensor grid of independent, damped Newton solves. The iterate
   is a station's current parameter. Its fixed data (profile, twist,
   orientation) can be indexed by the station. See trim_kernel/profile.rs
   in the prototype at brep-bench 6aa39812.
   This argument assumes the same local update and tests for sampled
   stations. It makes no assumption of monotonic Newton convergence. -/
namespace ProfileSubset

variable {I J X : Type}

def run (step : I → X → X) (seed : I → X) : Nat → I → X
  | 0 => seed
  | n+1 => fun i => step i (run step seed n i)

theorem restrictRun (f : J → I) (step : I → X → X) (seed : I → X)
    (n : Nat) (j : J) :
    run (step ∘ f) (seed ∘ f) n j = run step seed n (f j) := by
  induction n with
  | zero => rfl
  | succ n ih => simp only [run, Function.comp_apply, ih]

-- A station must have finite data, a small residual step, a bounded
-- coordinate, and the selected sign of the projection derivative.
-- Both signs are tried, but all stations must agree at the same step.
def possible (limit : Nat) (step : I → X → X) (seed : I → X)
    (valid : I → Bool → X → Prop) : Prop :=
  ∃ n, n < limit ∧ ∃ sign, ∀ i, valid i sign (run step seed n i)

theorem reject (f : J → I) (limit : Nat) (step : I → X → X)
    (seed : I → X) (valid : I → Bool → X → Prop)
    (failed : ¬ possible limit (step ∘ f) (seed ∘ f) (valid ∘ f)) :
    ¬ possible limit step seed valid := by
  rintro ⟨n, hn, sign, ok⟩
  apply failed
  refine ⟨n, hn, sign, fun j => ?_⟩
  rw [restrictRun]
  exact ok (f j)

-- Convergence alone on a proper subset cannot publish a surface.
example : possible 1 (fun (_ : Unit) (x : Bool) => x) (fun _ => true)
    (fun _ _ x => x = true) ∧
    ¬ possible 1 (fun (_ : Bool) (x : Bool) => x) id (fun _ _ x => x = true) := by
  refine ⟨⟨0, by decide, true, fun _ => rfl⟩, ?_⟩
  rintro ⟨n, hn, _, ok⟩
  have h : n = 0 := by omega
  subst n
  exact Bool.false_ne_true (ok false)
end ProfileSubset
