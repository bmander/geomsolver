import Std

/- Junctions of Bernstein spans, in the coefficient norm used by
   trim_continuity. Index zero is the end touching the other span.
   Factors d!/(d-j)! common to the two jets cancel. A positive common
   reference width h makes the two scales (h/width)^j at order j.
   The result is conditional on correct extraction and the usual spline
   continuity condition. No lower bound on uniform point error is implied. -/
namespace AdaptiveSpans
open Lean.Grind
variable {R : Type} [CommRing R]

def jet (left : Bool) (half : R) (p : Nat → R) : Nat → Nat → R
  | 0 => p
  | j+1 => fun i =>
    let a := jet left half p j i
    let b := jet left half p j (i+1)
    if left then half*(a-b) else half*(b-a)

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem halfBound (a b h e : R) (pos : 0 ≤ h) (two : h+h=1)
    (ha : -e ≤ a ∧ a ≤ e) (hb : -e ≤ b ∧ b ≤ e) :
    -e ≤ h*(a-b) ∧ h*(a-b) ≤ e := by
  have := OrderedRing.mul_le_mul_of_nonneg_left (show -(e+e) ≤ a-b by grind) pos
  have := OrderedRing.mul_le_mul_of_nonneg_left (show a-b ≤ e+e by grind) pos
  have he : h*(e+e) = e := by grind
  grind

-- Only the first j+1 coefficients from the junction are needed.
theorem stable (left : Bool) (p q : Nat → R) (h e : R)
    (pos : 0 ≤ h) (two : h+h=1) (n : Nat)
    (close : ∀ i, i ≤ n → -e ≤ p i - q i ∧ p i - q i ≤ e)
    (j i : Nat) (within : i+j ≤ n) :
    -e ≤ jet left h p j i - jet left h q j i ∧
         jet left h p j i - jet left h q j i ≤ e := by
  induction j generalizing i with
  | zero => exact close i within
  | succ j ih =>
    have a := ih i (by omega)
    have b := ih (i+1) (by omega)
    have ab := halfBound _ _ h e pos two a b
    have ba := halfBound _ _ h e pos two b a
    rw [jet,jet]
    split <;> grind

-- If a replacement has a common j-th derivative, the old jet gap must
-- fit in the sum of the scaled one-sided budgets. Its contrapositive
-- forces a break of multiplicity at least d-j+1 in a degree d spline.
theorem commonJet (p q u v : Nat → R) (h a b l r : R) (j : Nat)
    (pos : 0 ≤ h) (two : h+h=1) (ha : 0 ≤ a) (hb : 0 ≤ b)
    (cl : ∀ i, i ≤ j → -l ≤ p i - u i ∧ p i - u i ≤ l)
    (cr : ∀ i, i ≤ j → -r ≤ q i - v i ∧ q i - v i ≤ r)
    (joined : a * jet true h u j 0 = b * jet false h v j 0) :
    -(a*l+b*r) ≤ a * jet true h p j 0 - b * jet false h q j 0 ∧
    a * jet true h p j 0 - b * jet false h q j 0 ≤ a*l+b*r := by
  have x := stable true p u h l pos two j cl j 0 (by omega)
  have y := stable false q v h r pos two j cr j 0 (by omega)
  have := OrderedRing.mul_le_mul_of_nonneg_left x.1 ha
  have := OrderedRing.mul_le_mul_of_nonneg_left x.2 ha
  have := OrderedRing.mul_le_mul_of_nonneg_left y.1 hb
  have := OrderedRing.mul_le_mul_of_nonneg_left y.2 hb
  grind

theorem multiplicity (d j m : Nat) (order : j ≤ d)
    (blocked : ¬ j ≤ d-m) : d-j+1 ≤ m := by omega

end AdaptiveSpans
