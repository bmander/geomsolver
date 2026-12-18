import Std

/- Exterior scans under uncertainty. On each generic line the degree
   starts and ends at zero. Known isolated visits have exact weight.
   Each additional box receives at most one generic crossing, counted
   only once even if it is covered by more than one box. -/
namespace CoverageBounds
open Lean.Grind

-- Two roots inside a convex parameter box yield a homogeneous system
-- for their difference, by a scalar mean value row for each equation.
-- The interval determinant test covers independent choices of rows.
-- Include the fixed-coordinate equation for a two-variable search.
theorem atMostOne {R : Type} [CommRing R]
    (a b c d e f g h i x y z s : R)
    (u : a*x + b*y + c*z = 0)
    (v : d*x + e*y + f*z = 0)
    (w : g*x + h*y + i*z = 0)
    (unit : s*(a*(e*i-f*h)+b*(f*g-d*i)+c*(d*h-e*g)) = 1) :
    x = 0 ∧ y = 0 ∧ z = 0 := by
  have hx : x = s*((e*i-f*h)*(a*x+b*y+c*z) + (c*h-b*i)*(d*x+e*y+f*z)
      + (b*f-c*e)*(g*x+h*y+i*z)) := by grind
  have hy : y = s*((f*g-d*i)*(a*x+b*y+c*z) + (a*i-c*g)*(d*x+e*y+f*z)
      + (c*d-a*f)*(g*x+h*y+i*z)) := by grind
  have hz : z = s*((d*h-e*g)*(a*x+b*y+c*z) + (b*g-a*h)*(d*x+e*y+f*z)
      + (a*e-b*d)*(g*x+h*y+i*z)) := by grind
  rw [u,v,w] at hx hy hz
  grind


-- Evaluate depth minus a fixed combination of the projection and
-- contact equations. The coefficients need no accuracy guarantee.
-- Each row used here is a secant (a mean-value row), including the
-- depth row. The result encloses only points satisfying all equations.
theorem reduced {R : Type} [CommRing R]
    (x y z u v w a b c d e f g h i p q r s t k depth center : R)
    (row1 : u + a*x + b*y + c*z = 0)
    (row2 : v + d*x + e*y + f*z = 0)
    (row3 : w + g*x + h*y + i*z = 0)
    (secant : depth = center + p*x + q*y + r*z) :
    depth = center - (s*u+t*v+k*w)
      + (p-s*a-t*d-k*g)*x + (q-s*b-t*e-k*h)*y + (r-s*c-t*f-k*i)*z := by
  grind
structure Jump where
  lo : Int
  hi : Int
  used : Bool
  weight : Int
  enclosed : lo ≤ weight ∧ weight ≤ hi

-- Inside a depth band the visit may be on either side of the query.
-- An unknown crossing cannot earn an unconditional positive credit.
theorem partialSum (xs : List Jump) :
    (xs.map (fun j => min 0 j.lo)).sum ≤
      (xs.map (fun j => if j.used then j.weight else 0)).sum ∧
    (xs.map (fun j => if j.used then j.weight else 0)).sum ≤
      (xs.map (fun j => max 0 j.hi)).sum := by
  induction xs with
  | nil => simp
  | cons j xs ih =>
    have h := j.enclosed
    simp only [List.map_cons, List.sum_cons]
    split <;> omega

-- Test the family of cuts after each new band starts. Between
-- consecutive starts the only change is that a live band finishes.
-- Its left lower bound can only increase, as can the lower bound
-- obtained by negating its right upper bound.
theorem finish (l h : Int) :
    min 0 l ≤ l ∧ -(max 0 h) ≤ (0 : Int) := by omega

-- At a cut, all preceding jumps contribute to the left and all
-- following ones to the right. Split the active bands at the actual
-- query depth. Either bound can establish strict material coverage.
theorem buried (p q a b leftLo rightHi activeLo activeHi : Int)
    (hl : leftLo ≤ p) (hr : q ≤ rightHi)
    (ha : activeLo ≤ a) (hb : b ≤ activeHi)
    (balanced : p + a + b + q = 0)
    (cert : 0 < leftLo + activeLo ∨ rightHi + activeHi < 0) :
    0 < p + a ∧ 0 < -(q + b) := by omega

-- When an isolated crossing is the only event in its depth band,
-- intersect the two exterior bounds using the known signed step.
theorem isolated (p q step l h u v n : Int)
    (left : l ≤ p ∧ p ≤ h) (right : u ≤ q ∧ q ≤ v)
    (balanced : p + step + q = 0)
    (lower : max l (-v-step) = n) (upper : min h (-u-step) = n) :
    p = n ∧ -q = n + step := by omega


def total (xs : List Jump) := (xs.map Jump.weight).sum
def leftPart (xs : List Jump) := (xs.map (fun j => if j.used then j.weight else 0)).sum
def rightPart (xs : List Jump) := (xs.map (fun j => if j.used then 0 else j.weight)).sum

private theorem sumBounds (xs : List Jump) :
    (xs.map Jump.lo).sum ≤ total xs ∧ total xs ≤ (xs.map Jump.hi).sum := by
  unfold total
  induction xs with
  | nil => simp
  | cons j xs ih =>
    have h := j.enclosed
    simp only [List.map_cons, List.sum_cons]
    omega

private theorem splitBounds (xs : List Jump) :
    leftPart xs + rightPart xs = total xs ∧
      rightPart xs ≤ (xs.map (fun j => max 0 j.hi)).sum := by
  unfold leftPart rightPart total
  induction xs with
  | nil => simp
  | cons j xs ih =>
    have h := j.enclosed
    simp only [List.map_cons, List.sum_cons]
    split <;> omega

-- The implemented lower bound certifies a whole family of cuts.
-- Every admissible choice of weights and every way the live bands
-- straddle the cut gives strictly positive material there.
theorem interior (past live future : List Jump)
    (balance : total past + total live + total future = 0)
    (cert : 0 < max ((past.map Jump.lo).sum +
                      (live.map (fun j => min 0 j.lo)).sum)
                    (-(future.map Jump.hi).sum -
                      (live.map (fun j => max 0 j.hi)).sum)) :
    0 < total past + leftPart live := by
  have a : (live.map (fun j => min 0 j.lo)).sum ≤ leftPart live := (partialSum live).1
  have b := splitBounds live
  have l := (sumBounds past).1
  have r := (sumBounds future).2
  omega
end CoverageBounds
