import Std

/- A knot obstruction in one fixed parameter chart. Sample index x
   follows an affine line, so the coefficients already include the
   line origin and stride. Apply to any one Cartesian component. -/
namespace ContactComplexity
open Lean.Grind
variable {R : Type} [CommRing R]

def num : Nat → R
  | 0 => 0
  | k+1 => num k + 1

def delta (f : R → R) : Nat → R → R
  | 0, x => f x
  | k+1, x => delta f k (x+1) - delta f k x

def poly : List R → R → R
  | [] => fun _ => 0
  | c::cs => fun x => c + x * poly cs x

theorem product (f : R → R) (c : R) (k : Nat) (x : R) :
    delta (fun y => c+y*f y) (k+1) x =
      x*delta f (k+1) x + (num k+1)*delta f k (x+1) := by
  induction k generalizing x with
  | zero => simp only [delta,num]; grind
  | succ n ih =>
    rw [delta, ih, ih]
    simp only [delta,num]
    grind

theorem annihilate (cs : List R) (x : R) : delta (poly cs) cs.length x = 0 := by
  induction cs generalizing x with
  | nil => rfl
  | cons c cs ih =>
    rw [List.length_cons,poly,product,delta,ih,ih]
    grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

def noise (e : R) : Nat → R
  | 0 => e
  | k+1 => noise e k + noise e k

theorem stability (f g : R → R) (e x : R) (k : Nat)
    (h : ∀ i : Nat, i ≤ k → -e ≤ f (x+num i)-g (x+num i) ∧ f (x+num i)-g (x+num i) ≤ e) :
    -noise e k ≤ delta f k x - delta g k x ∧ delta f k x - delta g k x ≤ noise e k := by
  induction k generalizing x with
  | zero =>
    have a := h 0 (by omega)
    have eq : x+num 0 = x := by rw [num]; grind
    rw [eq] at a
    simp only [noise,delta]
    grind
  | succ k ih =>
    have a := ih x (fun i hi => h i (by omega))
    have b := ih (x+1) (by
      intro i hi
      have p := h (i+1) (by omega)
      have eq : x+1+num i = x+(num (i+1):R) := by rw [num]; grind
      rw [eq]
      exact p)
    rw [noise,delta,delta]
    grind

theorem needsKnot (f : R → R) (e x : R) (cs : List R)
    (bad : delta f cs.length x > noise e cs.length ∨
           delta f cs.length x < -noise e cs.length) :
    ¬ ∀ i : Nat, i ≤ cs.length →
      -e ≤ f (x+num i)-poly cs (x+num i) ∧ f (x+num i)-poly cs (x+num i) ≤ e := by
  intro h
  have a := stability f (poly cs) e x cs.length h
  rw [annihilate] at a
  grind

-- The counter records one knot from each open witness interval.
-- Disjoint left-to-right intervals force distinct knots. The same
-- knot vector serves every transverse row of a tensor spline.
def separated : List (R × R) → Prop
  | [] => True
  | a::tail => (∀ b ∈ tail, a.2 ≤ b.1) ∧ separated tail

theorem packing (cuts : List (R × R)) (knots : List R)
    (disjoint : separated cuts)
    (hit : ∀ a ∈ cuts, ∃ t ∈ knots, a.1 < t ∧ t < a.2) :
    cuts.length ≤ knots.length := by
  classical
  induction cuts generalizing knots with
  | nil => simp
  | cons a tail ih =>
    obtain ⟨t,ht,_,hi⟩ := hit a (by simp)
    rw [separated] at disjoint
    have count := ih (knots.erase t) disjoint.2 (by
      intro b hb
      obtain ⟨s,hs,hlo,hhi⟩ := hit b (by simp [hb])
      have h := disjoint.1 b hb
      have neq : s ≠ t := by grind
      exact ⟨s,(List.mem_erase_of_ne neq).mpr hs,hlo,hhi⟩)
    rw [List.length_erase_of_mem ht] at count
    have pos := List.length_pos_of_mem ht
    simp only [List.length_cons]
    omega

-- In an orthonormal height chart the two horizontal coordinates
-- coincide. The Euclidean displacement is the vertical residual.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem graphResidual (a b c x y z h g : R)
    (unit : a*a + b*b + c*c = 1) :
    (x+a*h-(x+a*g))^2 + (y+b*h-(y+b*g))^2 + (z+c*h-(z+c*g))^2 = (h-g)^2 := by
  have factor := congrArg (fun r => r*(h-g)^2) unit
  grind

end ContactComplexity
