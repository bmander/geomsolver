import Std

/- Algebra of changing UV units on an exchange copy of a spline chart.
   The same positive factor is applied to each knot and pcurve pole.
   Assume identical span selection. Repeated knots keep both endpoints
   equal, so a zero-denominator branch can still skip that blend. -/
namespace StepCondition
open Lean.Grind
variable {R : Type} [CommRing R]

theorem sameFraction (a b u t scale : R)
    (weight : (b-a)*t = u-a) :
    (scale*b-scale*a)*t = scale*u-scale*a := by
  have h := congrArg (fun z => scale*z) weight
  grind

inductive Eval (R : Type) where
  | pole (n : Nat)
  | blend (t : R) (a b : Eval R)

def value (p : Nat → R) : Eval R → R
  | .pole i => p i
  | .blend t a b => (1-t)*value p a + t*value p b

-- The pcurve's parameter stays fixed. Each output coordinate scales,
-- so the surface evaluation can reuse every original de Boor fraction.
theorem pcurve (p : Nat → R) (e : Eval R) (scale : R) :
    value (fun i => scale*p i) e = scale*value p e := by
  induction e with
  | pole n => rfl
  | blend t a b ha hb =>
    simp only [value, ha, hb]
    grind

-- Endpoint constraints are linear in the local pole increments.
theorem correction (p d : Nat → R) (e : Eval R) :
    value (fun i => p i+d i) e = value p e + value d e := by
  induction e with
  | pole n => rfl
  | blend t a b ha hb =>
    simp only [value, ha, hb]
    grind

theorem endpoint (p d : Nat → R) (e : Eval R) (v : R)
    (solved : value d e = v - value p e) :
    value (fun i => p i+d i) e = v := by
  rw [correction, solved]
  grind

-- The pole-ball clipping step may change a trim endpoint. Subtract
-- the clip and add a lift of its image. For each scalar endpoint the
-- correction stays feasible if the supplied lift has the same image.
theorem redistribute (d clip lift : Nat → R) (e : Eval R) (v : R)
    (before : value d e = v) (right : value lift e = value clip e) :
    value (fun i => d i - (clip i - lift i)) e = v := by
  have h : value (fun i => d i - (clip i - lift i)) e + value clip e =
      value d e + value lift e := by
    rw [← correction, ← correction]
    have add : (fun i => d i - (clip i - lift i) + clip i) =
        (fun i => d i + lift i) := by
      funext i
      grind
    rw [add]
  grind

end StepCondition
