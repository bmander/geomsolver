import Std

/- The rules `swept/shell.rs` builds a sweep's boundary by. A region is a
   graph over a chart, is divided by cuts that keep the shell closed, and
   is fitted once. Sampled rates and floating point are inputs. -/
namespace ShellFit
open Lean.Grind

section Graph
variable {A B X : Type} [LT B] [Std.Irrefl (α:=B) (· < ·)]

-- Along each line of the projection the contact equation only grows, so
-- a point of the plane has one point of the sheet over it, or none.
theorem graph [LT X] (trichotomy : ∀ x y : X, x < y ∨ x = y ∨ y < x)
    (g : A → X → B) (zero : B) (grows : ∀ a x y, x < y → g a x < g a y)
    (a : A) (x y : X) (hx : g a x = zero) (hy : g a y = zero) : x = y := by
  rcases trichotomy x y with h | h | h
  · have := grows a x y h
    rw [hx,hy] at this
    exact absurd this (Std.Irrefl.irrefl zero)
  · exact h
  · have := grows a y x h
    rw [hx,hy] at this
    exact absurd this (Std.Irrefl.irrefl zero)
end Graph

section Cut
-- A use is an edge and the way it is run.
abbrev Use (E : Type) := E × Bool
variable {E : Type} [DecidableEq E]

def uses (e : E) (way : Bool) (rings : List (List (Use E))) : Nat :=
  rings.flatten.count (e,way)

def closed (rings : List (List (Use E))) :=
  ∀ e, uses e true rings = uses e false rings

-- Dividing the ring a++b along c: one part runs the cut, the other runs
-- it back. Whatever was closed stays closed, wherever the cut lies.
theorem divide (a b c : List (Use E)) (rest : List (List (Use E)))
    (h : closed ((a ++ b) :: rest)) :
    closed ((a ++ c) :: (b ++ c.reverse.map (fun u => (u.1,!u.2))) :: rest) := by
  have back (e : E) (way : Bool) :
      (c.map (fun u => (u.1,!u.2))).count (e,way) = c.count (e,!way) := by
    induction c with
    | nil => rfl
    | cons u c ih =>
      obtain ⟨x,d⟩ := u
      simp only [List.map_cons, List.count_cons, ih]
      cases d <;> cases way <;> simp
  intro e
  have h := h e
  simp only [uses, List.flatten_cons, List.count_append, List.map_reverse,
    List.count_reverse, back] at *
  simp at *
  omega

-- Joining a hole to its outer ring runs the cut both ways in one ring.
theorem bridge (a b hole c : List (Use E)) (rest : List (List (Use E)))
    (h : closed ((a ++ b) :: hole :: rest)) :
    closed ((a ++ c ++ hole ++ c.reverse.map (fun u => (u.1,!u.2)) ++ b) :: rest) := by
  have back (e : E) (way : Bool) :
      (c.map (fun u => (u.1,!u.2))).count (e,way) = c.count (e,!way) := by
    induction c with
    | nil => rfl
    | cons u c ih =>
      obtain ⟨x,d⟩ := u
      simp only [List.map_cons, List.count_cons, ih]
      cases d <;> cases way <;> simp
  intro e
  have h := h e
  simp only [uses, List.flatten_cons, List.count_append, List.map_reverse,
    List.count_reverse, back] at *
  simp at *
  omega

-- A station that ends some use parts its edge for both of its faces, so
-- the two halves are again used once each way.
theorem part (a b x y : List (Use E)) (rest : List (List (Use E))) (e p q : E)
    (h : closed ((a ++ (e,true) :: b) :: (x ++ (e,false) :: y) :: rest)) :
    closed ((a ++ (p,true) :: (q,true) :: b) :: (x ++ (q,false) :: (p,false) :: y) :: rest) := by
  intro z
  have h := h z
  simp only [uses, List.flatten_cons, List.count_append, List.count_cons] at *
  simp at *
  omega
end Cut

section Fit
variable {R : Type} [CommRing R]

-- One blend of de Boor's evaluation is exact on affine functions. Poles
-- run on past an end by the same blend (`widen`) hold the same
-- polynomial, so the surface inside its old bounds is not moved.
theorem blend (p s t u v : R) :
    let f := fun x => p + s*x
    (v-t)*f u + (t-u)*f v = (v-u)*f t := by
  dsimp
  grind

-- After a step h with d*h = -g the residual is the second-order term
-- alone, so a step already small enough needs no further evaluation.
theorem step (g d c h : R) (newton : d*h = -g) : g + d*h + c*h^2 = c*h^2 := by
  grind

-- The cross difference of a net vanishes on sums of a row and a column,
-- so penalising it leaves translated curves, planes included, alone.
theorem twist (a a' b b' : R) : (a'+b') - (a'+b) - (a+b') + (a+b) = 0 := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- An edge within a of the trim, on a sheet within b of the boundary,
-- whose trim is within c of the boundary: never further than a+b+c.
theorem budget (x e s : R) (a b c : R) (h1 : x-e ≤ a) (h2 : e-x ≤ a)
    (h3 : x-s ≤ b+c) (h4 : s-x ≤ b+c) : e-s ≤ a+b+c ∧ s-e ≤ a+b+c := by
  constructor <;> grind

-- Rounding poles moves no point of the spline by more than a pole.
theorem round (t p q p' q' h : R) (lo : 0 ≤ t) (hi : 0 ≤ 1-t)
    (hp : p'-p ≤ h) (hq : q'-q ≤ h) :
    ((1-t)*p'+t*q') - ((1-t)*p+t*q) ≤ h := by
  have := OrderedRing.mul_le_mul_of_nonneg_left hp hi
  have := OrderedRing.mul_le_mul_of_nonneg_left hq lo
  grind
-- Of a hull's points none has a product with d below the least of the
-- corners' products. The nearest point q of a set of gradients is one
-- of up to four corners.
theorem corners (w x y z a b c d m : R) (sum : w+x+y+z = 1)
    (hw : 0 ≤ w) (hx : 0 ≤ x) (hy : 0 ≤ y) (hz : 0 ≤ z)
    (ha : m ≤ a) (hb : m ≤ b) (hc : m ≤ c) (hd : m ≤ d) :
    m ≤ w*a+x*b+y*c+z*d := by
  have := OrderedRing.mul_le_mul_of_nonneg_left ha hw
  have := OrderedRing.mul_le_mul_of_nonneg_left hb hx
  have := OrderedRing.mul_le_mul_of_nonneg_left hc hy
  have := OrderedRing.mul_le_mul_of_nonneg_left hd hz
  have : m = w*m+x*m+y*m+z*m := by grind
  grind

-- A unit direction d has a product with q of at most the length l of q.
theorem shadow (q1 q2 q3 d1 d2 d3 l : R) (pos : 0 ≤ l)
    (length : l*l = q1*q1+q2*q2+q3*q3) (unit : d1*d1+d2*d2+d3*d3 = 1) :
    q1*d1+q2*d2+q3*d3 ≤ l := by
  have square (x : R) : 0 ≤ x*x := by
    have := OrderedRing.sq_nonneg (a:=x)
    grind
  have := square (q1-l*d1)
  have := square (q2-l*d2)
  have := square (q3-l*d3)
  have whole : (q1-l*d1)*(q1-l*d1)+(q2-l*d2)*(q2-l*d2)+(q3-l*d3)*(q3-l*d3)
      = (q1*q1+q2*q2+q3*q3) - 2*(l*(q1*d1+q2*d2+q3*d3))
        + l*l*(d1*d1+d2*d2+d3*d3) := by grind
  rw [unit, ← length] at whole
  apply Classical.byContradiction
  intro no
  have over : 0 < (q1*d1+q2*d2+q3*d3)-l := by grind
  rcases (show 0 < l ∨ 0 = l by grind) with h | h
  · have := OrderedRing.mul_pos h over
    grind
  · have z1 := square q1
    have z2 := square q2
    have z3 := square q3
    have := OrderedRing.mul_pos over over
    have := square (q1*d2-q2*d1)
    have := square (q2*d3-q3*d2)
    have := square (q3*d1-q1*d3)
    have : (q1*d1+q2*d2+q3*d3)*(q1*d1+q2*d2+q3*d3) + (q1*d2-q2*d1)*(q1*d2-q2*d1)
      + (q2*d3-q3*d2)*(q2*d3-q3*d2) + (q3*d1-q1*d3)*(q3*d1-q1*d3)
      = (q1*q1+q2*q2+q3*q3)*(d1*d1+d2*d2+d3*d3) := by grind
    rw [unit, ← length, ← h] at this
    grind

-- So no direction does better by every gradient than q's own, once every
-- gradient g has g*q at least q*q: the test the search for q stops at.
theorem direction (m s l : R) (weak : m ≤ s) (shadow : s ≤ l) : m ≤ l := by
  grind
end Fit
end ShellFit
