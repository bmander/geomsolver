import Std

/- Transverse coordinates in a section chart. The first coordinate may
   be physical time or a regular projection parameter. -/
namespace TransverseShear
open Lean.Grind
variable {R : Type} [CommRing R]

def shift (g : R → R) (p : R × R) := (p.1, p.2 - g p.1)
def lift (g : R → R) (p : R × R) := (p.1, p.2 + g p.1)

theorem leftInverse (g : R → R) (p : R × R) : lift g (shift g p) = p := by
  unfold lift shift
  apply Prod.ext
  · rfl
  · simp only; grind

theorem rightInverse (g : R → R) (p : R × R) : shift g (lift g p) = p := by
  unfold lift shift
  apply Prod.ext
  · rfl
  · simp only; grind

theorem ridge (g : R → R) (t : R) : shift g (t,g t) = (t,0) := by
  apply Prod.ext
  · rfl
  · simp only [shift]; grind

-- The transverse tangent is unchanged. The longitudinal tangent gains
-- the shear rate times the transverse tangent, preserving every minor.
theorem jacobian (a b c d rate : R) :
    (a + rate*b)*d - (c + rate*d)*b = a*d - c*b := by grind

def blend (a b w : R) := (1-w)*a+w*b

-- Maps an entire trim span when its first coordinate stays in one band.
theorem trim (a b t u v w s : R) :
    blend u v s - (a*blend t w s+b) =
      blend (u-(a*t+b)) (v-(a*w+b)) s := by
  unfold blend
  grind

-- A degree-d trace sampled on an arithmetic progression has vanishing
-- (d+1)st difference. Multiplication by an affine sequence grows the
-- required difference order by one. Use this in the Bernstein recurrence.
def delta (f : Nat → R) (i : Nat) := f (i+1) - f i

def diff (f : Nat → R) : Nat → Nat → R
  | 0 => f
  | n+1 => delta (diff f n)

theorem linearity (f h : Nat → R) (n i : Nat) :
    diff (fun j => f j - h j) n i = diff f n i - diff h n i := by
  induction n generalizing i with
  | zero => rfl
  | succ n ih => simp only [diff,delta,ih]; grind

def count : Nat → R
  | 0 => 1
  | i+1 => count i + 1

theorem affineProduct (x f : Nat → R) (step : R)
    (hx : ∀ i, x (i+1) = x i + step) (n i : Nat) :
    diff (fun j => x j * f j) (n+1) i =
      x i * diff f (n+1) i + count n*step*diff f n (i+1) := by
  induction n generalizing i with
  | zero =>
    simp only [count,diff,delta,hx]
    grind
  | succ n ih =>
    rw [diff, delta, ih, ih]
    simp only [count,diff,delta,hx]
    grind

theorem affineDegree (x f : Nat → R) (step : R)
    (hx : ∀ i, x (i+1) = x i + step) (n : Nat)
    (hf : ∀ i, diff f n i = 0) (i : Nat) :
    diff (fun j => x j * f j) (n+1) i = 0 := by
  rw [affineProduct x f step hx, diff, delta, hf, hf]
  grind

-- De Casteljau evaluation. Every level blends adjacent controls.
def casteljau (w : Nat → R) (p : Nat → R) : Nat → Nat → Nat → R
  | 0 => fun j _ => p j
  | n+1 => fun j i => blend (casteljau w p n j i)
      (casteljau w p n (j+1) i) (w i)

theorem vanishing (w p : Nat → R) (step : R)
    (hw : ∀ i, w (i+1) = w i + step) (n j i : Nat) :
    diff (casteljau w p n j) (n+1) i = 0 := by
  induction n generalizing j i with
  | zero =>
    simp only [diff, delta, casteljau]
    grind
  | succ n ih =>
    let a := casteljau w p n j
    let b := casteljau w p n (j+1)
    have eq : casteljau w p (n+1) j = fun k => a k - w k * (a k - b k) := by
      funext k
      simp only [casteljau, blend, a, b]
      grind
    have sub : ∀ k, diff (fun u => a u - b u) (n+1) k = 0 := by
      intro k
      rw [linearity, ih, ih]
      grind
    rw [eq, linearity, affineDegree w _ step hw _ sub, diff, delta, ih, ih]
    grind

-- On each clipped trapezoid both input coordinates are affine in the
-- longitudinal parameter at fixed transverse fraction. The inner level
-- produces moving controls of degree m. Each outer level adds one.
def outer (w : Nat → R) (p : Nat → Nat → R) : Nat → Nat → Nat → R
  | 0 => p
  | n+1 => fun j i => blend (outer w p n j i) (outer w p n (j+1) i) (w i)

theorem outerDegree (w : Nat → R) (p : Nat → Nat → R) (step : R)
    (hw : ∀ i, w (i+1) = w i + step) (m : Nat)
    (hp : ∀ j i, diff (p j) m i = 0) (n j i : Nat) :
    diff (outer w p n j) (m+n) i = 0 := by
  induction n generalizing j i with
  | zero => exact hp j i
  | succ n ih =>
    let a := outer w p n j
    let b := outer w p n (j+1)
    have eq : outer w p (n+1) j = fun k => a k - w k * (a k - b k) := by
      funext k
      simp only [outer, blend, a, b]
      grind
    have sub : ∀ k, diff (fun u => a u - b u) (m+n) k = 0 := by
      intro k
      rw [linearity, ih, ih]
      grind
    change diff (outer w p (n+1) j) ((m+n)+1) i = 0
    rw [eq, linearity, affineDegree w _ step hw _ sub, diff, delta, ih, ih]
    grind

theorem tensorDegree (u v : Nat → R) (p : Nat → Nat → R) (du dv : R)
    (hu : ∀ i, u (i+1) = u i + du) (hv : ∀ i, v (i+1) = v i + dv)
    (m n i : Nat) :
    diff (outer u (fun j => casteljau v (p j) m 0) n 0) (m+1+n) i = 0 :=
  outerDegree u _ du hu (m+1) (fun j => vanishing v (p j) dv hv m 0) n 0 i

def budget (eps : R) : Nat → R
  | 0 => eps
  | n+1 => budget eps n + budget eps n

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem obstruction (f h : Nat → R) (n : Nat) (eps : R)
    (close : ∀ i, i ≤ n → -eps ≤ f i - h i ∧ f i - h i ≤ eps)
    (poly : diff h n 0 = 0) :
    -budget eps n ≤ diff f n 0 ∧ diff f n 0 ≤ budget eps n := by
  have bound : ∀ m i, i + m ≤ n →
      -budget eps m ≤ diff (fun j => f j-h j) m i ∧
      diff (fun j => f j-h j) m i ≤ budget eps m := by
    intro m
    induction m with
    | zero =>
      intro i hi
      exact close i hi
    | succ m ih =>
      intro i hi
      have l := ih i (by omega)
      have r := ih (i+1) (by omega)
      rw [diff, delta, budget]
      grind
  have b := bound n 0 (by omega)
  rw [linearity,poly] at b
  grind
end TransverseShear
