import Std

/- Decisions in src/swept/member/certificate.rs. Each integer is one lift
   θ + 2πk. L gets easier as k increases, U gets harder. The section S
   includes both axial planes and both radial walls. -/
namespace Sweep

section Algebra
open Lean.Grind
variable {R : Type} [CommRing R]

-- Relative to a point on a radial line with direction (dr,dz),
-- a tapered screw adds (shift,rise) per radian. Its entire flank
-- lies on one plane in unwrapped coordinates, without a fit.
def wall (dr dz shift rise r z t : R) : R :=
  dz*r - dr*z + (dr*rise-dz*shift)*t

theorem screw (dr dz shift rise u t : R) :
    wall dr dz shift rise (dr*u+shift*t) (dz*u+rise*t) t = 0 := by
  unfold wall
  grind

-- n ⋅ v after multiplying by the positive radius r. Here x,y
-- are local radial Cartesian coordinates. A source spin ω subtracts
-- its velocity (-ωy,ωx,0) from the carried point's velocity.
def rate (a b c r x y vx vy vz : R) : R :=
  a*r*(x*vx+y*vy) + b*r^2*vz + c*(x*vy-y*vx)

theorem spin (a b c r x y vx vy vz w : R) (h : x^2+y^2 = r^2) :
    rate a b c r x y (vx+w*y) (vy-w*x) vz =
    rate a b c r x y vx vy vz - c*w*r^2 := by
  unfold rate
  grind

-- Squared norm of the same numerator. Dividing by r⁴ gives the
-- spatial padding factor squared 1 + c²/r² at positive radius.
theorem gradient (a b c r x y : R)
    (radial : x^2+y^2 = r^2) (unit : a^2+b^2 = 1) :
    (a*r*x-c*y)^2 + (a*r*y+c*x)^2 + (b*r^2)^2 = r^4 + c^2*r^2 := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]
theorem lower_lift (l s i j : R) (hs : s ≤ 0) (h : i ≤ j)
    (hi : l+s*i ≤ 0) : l+s*j ≤ 0 := by
  have := OrderedRing.mul_nonneg (show 0 ≤ -s by grind) (show 0 ≤ j-i by grind)
  grind

theorem upper_lift (l s i j : R) (hs : 0 ≤ s) (h : i ≤ j)
    (hj : l+s*j ≤ 0) : l+s*i ≤ 0 := by
  have := OrderedRing.mul_nonneg hs (show 0 ≤ j-i by grind)
  grind

end Algebra

def contains (s l u l' u' : Bool) : Bool := s && ((l && u) || (l' && u'))
def excludes (s l u' : Bool) : Bool := s || (l && u')

def member (S : Prop) (L U : Int → Prop) : Prop := S ∧ ∃ k, L k ∧ U k

-- At the midpoint pose the inputs are strict upper-bound tests over
-- the whole ball. No monotonicity or accuracy of the split j is needed.
theorem inside {P : Type} (S : P → Prop) (L U : P → Int → Prop) (j : Int)
    (s l u l' u' : Bool)
    (hs : s → ∀ p, S p)
    (hl : l → ∀ p, L p j) (hu : u → ∀ p, U p j)
    (hl' : l' → ∀ p, L p (j+1)) (hu' : u' → ∀ p, U p (j+1))
    (hit : contains s l u l' u') : ∀ p, member (S p) (L p) (U p) := by
  simp only [contains, Bool.and_eq_true, Bool.or_eq_true] at hit
  intro p
  refine ⟨hs hit.1 p, ?_⟩
  rcases hit.2 with ⟨a,b⟩ | ⟨a,b⟩
  · exact ⟨j, hl a p, hu b p⟩
  · exact ⟨j+1, hl' a p, hu' b p⟩

-- P now ranges over all (time, point) pairs in the cell. The two
-- excluded half-lines cover ℤ even across the polar branch cut.
theorem outside {P : Type} (S : P → Prop) (L U : P → Int → Prop) (j : Int)
    (up : ∀ p i k, i ≤ k → L p i → L p k)
    (down : ∀ p i k, i ≤ k → U p k → U p i)
    (s l u' : Bool)
    (hs : s → ∀ p, ¬ S p)
    (hl : l → ∀ p, ¬ L p j) (hu' : u' → ∀ p, ¬ U p (j+1))
    (miss : excludes s l u') : ∀ p, ¬ member (S p) (L p) (U p) := by
  simp only [excludes, Bool.and_eq_true, Bool.or_eq_true] at miss
  rintro p ⟨a,k,b,c⟩
  rcases miss with h | ⟨h,g⟩
  · exact hs h p a
  by_cases e : k ≤ j
  · exact hl h p (up p k j e b)
  · exact hu' g p (down p (j+1) k (by omega) c)

def join : Option Bool → Option Bool → Option Bool
  | some true, _ | _, some true => some true
  | some false, some false => some false
  | _, _ => none

-- A contains the possible times. I means the entire ball is inside the
-- pose and O that it is disjoint. They need not be complements.
def sound {T : Type} (A I O : T → Prop) : Option Bool → Prop
  | some true => ∃ t, A t ∧ I t
  | some false => ∀ t, A t → O t
  | none => True

theorem union {T : Type} (A B I O : T → Prop) (x y : Option Bool)
    (hx : sound A I O x) (hy : sound B I O y) :
    sound (fun t => A t ∨ B t) I O (join x y) := by
  cases x with
  | none => cases y with
    | none => trivial
    | some b => cases b <;> simp_all [join, sound] <;> grind
  | some a => cases a <;> cases y with
    | none => simp_all [join, sound] <;> grind
    | some b => cases b <;> simp_all [join, sound] <;> grind

end Sweep

-- Truth tables consumed by tests/swept_membership/band.rs.
def main : IO Unit := do
  let bit := fun (n k : Nat) => n.testBit k
  for i in [:32] do
    let b := bit i
    IO.println s!"{Sweep.contains (b 0) (b 1) (b 2) (b 3) (b 4)}"
  for i in [:8] do
    let b := bit i
    IO.println s!"{Sweep.excludes (b 0) (b 1) (b 2)}"
  for a in [none, some false, some true] do
    for b in [none, some false, some true] do
      IO.println ((Sweep.join a b).map toString |>.getD "?")
