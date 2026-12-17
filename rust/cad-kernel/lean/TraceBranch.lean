import Std

/- Matching an implicit intersection to an oriented closed edge.
   The spatial cover is finite. A connected trace meeting the anchor
   cannot cross the resulting closed partition. A continuous angular
   lift, the interval mean-value enclosure and regular edge incidence
   are hypotheses supplied by geometry. -/
namespace TraceBranch

-- A separation of the retained and discarded cells induces a
-- separation of the trace. Connectedness is stated on this cover.
theorem keepComponent {P I : Type} (trace : P → Prop) (box : I → P → Prop)
    (keep : I → Prop)
    (cover : ∀ p, trace p → ∃ i, box i p)
    (closedStep : ∀ i j p, keep i → box i p → box j p → keep j)
    (anchor : ∃ p i, trace p ∧ keep i ∧ box i p)
    (connected : ∀ k : I → Prop,
      (∃ p i, trace p ∧ k i ∧ box i p) →
      (∃ p i, trace p ∧ ¬ k i ∧ box i p) →
      ∃ p i j, trace p ∧ k i ∧ ¬ k j ∧ box i p ∧ box j p) :
    ∀ p, trace p → ∃ i, keep i ∧ box i p := by
  intro p hp
  obtain ⟨i,hi⟩ := cover p hp
  by_cases h : keep i
  · exact ⟨i,h,hi⟩
  · obtain ⟨q,j,l,_,hj,hl,bj,bl⟩ := connected keep anchor ⟨p,i,hp,h,hi⟩
    exact False.elim (hl (closedStep j l q hj bj bl))

-- Equal endpoint positions imply an integral number of turns.
-- Strict half-turn and three-half-turn bounds isolate its sign.
theorem winding (n : Int) (lo : 1 < 2*n) (hi : 2*n < 3) : n = 1 := by
  omega

-- At a regular azimuth, label each intervening arc by its turn
-- index on the cut cylinder. Crossing the cut changes that index by
-- the oriented crossing sign. The final index differs from the
-- initial one by the turn count of the lift.
inductive Lift {I : Type} (sign : I → Int) : Int → List I → Int → Prop where
  | stay (k : Int) : Lift sign k [] k
  | cross (k l : Int) (i : I) (is : List I) :
      Lift sign (k + sign i) is l → Lift sign k (i::is) l

theorem degree {I : Type} {sign : I → Int} {k l : Int} {xs : List I}
    (chain : Lift sign k xs l) : (xs.map sign).sum = l-k := by
  induction chain with
  | stay => simp
  | cross _ _ _ _ _ ih =>
    simp only [List.map_cons,List.sum_cons,ih]
    omega

-- If all preimages have the same point and the edge is simple,
-- there is exactly one crossing and its sign is the winding sign.
theorem oneCrossing {I : Type} [DecidableEq I] (crossings : List I)
    (simple : crossings.Nodup)
    (unique : ∀ i ∈ crossings, ∀ j ∈ crossings, i = j)
    (sign : I → Int) (turn : Int) (nz : turn ≠ 0)
    (k : Int) (chain : Lift sign k crossings (k+turn)) :
    ∃ i, crossings = [i] ∧ sign i = turn := by
  have count : (crossings.map sign).sum = turn := by
    rw [degree chain]
    omega
  match crossings with
  | [] => simp at count
          exact False.elim (nz count.symm)
  | [i] => exact ⟨i,rfl,by simpa using count⟩
  | i::j::xs =>
    have e := unique i (by simp) j (by simp)
    subst j
    simp at simple

open Lean.Grind
variable {R : Type} [CommRing R]

-- Two UV points with identical cylinder-frame x,y. The two
-- mean-value rows can be taken at different intermediate points.
theorem uniqueFoot (a b c d du dv inv : R)
    (hx : a*du + b*dv = 0) (hy : c*du + d*dv = 0)
    (unit : (a*d-b*c)*inv = 1) : du = 0 ∧ dv = 0 := by
  have h : (a*d-b*c)*du = 0 := by grind
  have k : (a*d-b*c)*dv = 0 := by grind
  grind

-- If the incident face uses the defining spline, even an inverse
-- lift displaced within source tolerance has a bounded UV offset.
theorem offset (a b c d du dv dx dy inv : R)
    (hx : dx = a*du + b*dv) (hy : dy = c*du + d*dv)
    (unit : (a*d-b*c)*inv = 1) :
    du = (d*dx-b*dy)*inv ∧ dv = (a*dy-c*dx)*inv := by
  rw [hx,hy]
  grind

-- Adjugate pullback of the positive angular tangent (-y,x).
theorem tangent (x y a b c d : R) :
    let u := -d*y-b*x
    let v := c*y+a*x
    a*u+b*v = -(a*d-b*c)*y ∧ c*u+d*v = (a*d-b*c)*x := by
  dsimp
  grind
end TraceBranch
