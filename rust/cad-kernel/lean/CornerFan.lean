import Std

/- Two wall charts meet along the moving orbit of a material vertex.
   At a crossing of this orbit by an independent contact, one must
   determine which half of *each* wall crossing lies in the edge
   domain. An extrapolation of a neighbouring wall can incorrectly
   reject a valid branch, as the wall stops at the vertex. -/
namespace CornerFan
open Lean.Grind
variable {K : Type} [CommRing K]

-- Project onto the independent normal N and a section direction D.
-- E_u points into the material edge and V is the vertex velocity.
-- a=N·E_u, b=N·V, c=D·E_u, d=D·V. Use D·X'=1.
theorem wallRates (a b c d du dt : K)
    (contact : a*du+b*dt=0) (sectionRow : c*du+d*dt=1) :
    (b*c-a*d)*du=b ∧ (b*c-a*d)*dt= -a := by
  grind

-- For the exposed part of the orbit itself, the time derivative
-- of the height of X minus the independent contact is N·V.
theorem orbitRate (b dx dy dz du dv ds dh : K)
    (row : dh=b-(dx*du+dy*dv+dz*ds))
    (u : dx=0) (v : dy=0) (stationary : dz=0) : dh=b := by
  grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- The interior half is determined without dividing by a small determinant.
theorem inward (det rate du : R) (row : det*du=rate) (positive : 0<det*rate) :
    0<du := by
  rw [← row] at positive
  have h : 0 ≤ det*det := by
    by_cases p : 0 ≤ det
    · exact OrderedRing.mul_nonneg p p
    have := OrderedRing.mul_nonneg (show 0 ≤ -det by grind) (show 0 ≤ -det by grind)
    grind
  by_cases p : du ≤ 0
  · have := OrderedRing.mul_nonneg h (show 0 ≤ -du by grind)
    grind
  grind

-- On the common orbit a strictly decreasing signed separation
-- selects the prefix up to the solved event, including the cut.
theorem orbitPrefix (h : R → R) (a x b r : R)
    (xr : a ≤ x ∧ x ≤ b) (rr : a ≤ r ∧ r ≤ b)
    (cut : h r=0)
    (mono : ∀ s t, a ≤ s → s<t → t ≤ b → h t < h s) :
    0 ≤ h x ↔ x ≤ r := by
  constructor
  · intro hx
    by_cases p : r<x
    · have := mono r x rr.1 p xr.2
      grind
    grind
  · intro le
    by_cases p : x<r
    · have := mono x r xr.1 p rr.2
      grind
    grind
-- A unit normal bisector of two crossing sheets can exit a thin
-- wedge. For clearance H to the third tangent plane and projected
-- closing rate c, any step with c*r < H stays on the same side.
-- This extends to a variable rate if c bounds the secant slope.
theorem localProbe (h c r s : R) (sep : c*r < h)
    (bound : h-s ≤ c*r) : 0<s := by grind

-- Through a G1 join, coedge contact itself may turn in its source
-- parameter. Use D·X as section coordinate instead. A simple root
-- has a unique rate even when du vanishes.
theorem sectionUnique (a b c d u v x y : R)
    (det : a*d-b*c ≠ 0)
    (row₁ : a*u+b*v=0) (row₂ : c*u+d*v=1)
    (row₃ : a*x+b*y=0) (row₄ : c*x+d*y=1) :
    u=x ∧ v=y := by
  have hu : (a*d-b*c)*(u-x)=0 := by grind
  have hv : (a*d-b*c)*(v-y)=0 := by grind
  have cancel : ∀ p q : R, p ≠ 0 → p*q=0 → q=0 := by
    intro p q hp h
    by_cases l : 0 < p
    · by_cases k : 0 < q
      · have := OrderedRing.mul_pos l k
        grind
      by_cases k2 : q < 0
      · have := OrderedRing.mul_pos l (show 0 < -q by grind)
        grind
      grind
    have l2 : 0 < -p := by grind
    by_cases k : 0 < q
    · have := OrderedRing.mul_pos l2 k
      grind
    by_cases k2 : q < 0
    · have := OrderedRing.mul_pos l2 (show 0 < -q by grind)
      grind
    grind
  have := cancel _ _ det hu
  have := cancel _ _ det hv
  grind

-- Two source walls X,W meet the two adjacent faces I,J. A third
-- wall Y cuts across both faces. Internal curves have two uses with
-- opposite directions. The remaining boundary incidences are fixed.
inductive Label where
  | f | x | y | w | l | z | i | j
  deriving DecidableEq, Repr

open Label
def fan : List (List Label) :=
  [[l,z,w,j],[x,l,j,i],[x,f,y],[x,y,i],[i,j,y],[j,w,y],[f,y,w]]

def corners (a : List Label) : List (Label × Label) :=
  a.zip (a.drop 1 ++ a.take 1)

def sides := fan.flatMap corners

def internal : List (Label × Label) :=
  [(w,j),(l,j),(x,i),(j,i),(x,y),(i,y),(j,y),(y,w)]

def incoming : List (Label × Label) :=
  [(l,z),(z,w),(x,l),(x,f),(f,y),(f,y),(w,f)]

def canon (p : Label × Label) : Nat :=
  let idx := fun (v : Label) => [f,x,y,w,l,z,i,j].idxOf v
  8 * min (idx p.1) (idx p.2) + max (idx p.1) (idx p.2)

def insert (x : Nat) : List Nat → List Nat
  | [] => [x]
  | h::t => if x ≤ h then x::h::t else h::insert x t

def sorted (xs : List Nat) := xs.foldr insert []

-- Side order is local to each fan. Global orientability is checked
-- by the network traversal, separately from these incidence counts.
theorem inventory :
    sorted (sides.map canon) =
    sorted ((incoming ++ internal ++ internal).map canon) := by decide +kernel

-- For unit normals A,C the unnormalized probe D=A+C has
-- positive projection onto both unless they are antipodal.
-- The third projection is a separate test.
theorem cone (ac ab bc : R) (acute : -1 < ac)
    (third : 0 < ab+bc) :
    0 < 1+ac ∧ 0 < ac+1 ∧ 0 < ab+bc := by grind
end CornerFan
