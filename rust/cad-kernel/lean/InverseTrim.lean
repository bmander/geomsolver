import Std

/- Inverse source trims. The unknown foot is assumed to exist on the
   declared parameter domain, with spatial residual inside its allowance.
   These lemmas contract its possible coordinates without choosing one
   numerical inverse. See SectionIsolation.md for the enclosure contract. -/
namespace InverseTrim
open Lean.Grind

variable {R : Type} [CommRing R]

-- A row of any 2 by 3 preconditioner applied to the displacement from
-- the chart center. du,dv are the unknown displacements. a,b are the
-- projected mean derivatives. e includes the projected source residual.
-- No assumption that the chosen rows are linearly independent.
theorem contract (u v m n a b p e : R)
    (mean : p + e = a*(u-m) + b*(v-n)) :
    u = m + (p+e) + (1-a)*(u-m) - b*(v-n) ∧
    v = n + (p+e) - a*(u-m) + (1-b)*(v-n) := by
  rw [mean]
  grind

-- When the 3D box was padded by the source allowance on each axis,
-- the true foot survives all spatial rejection tests.
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem overlap (lo hi l h edge foot tol : R)
    (he : lo ≤ edge ∧ edge ≤ hi) (hf : l ≤ foot ∧ foot ≤ h)
    (err : -tol ≤ foot-edge ∧ foot-edge ≤ tol) :
    lo-tol ≤ h ∧ l ≤ hi+tol := by grind

-- On the forward half plane let delta be the argument relative to
-- the proposed center. |delta| ≤ |tan delta| there. It suffices to
-- bound the perpendicular component by radius times forward distance.
theorem cone (x y delta r : R) (front : x > 0)
    (sector : -r*x ≤ y ∧ y ≤ r*x)
    (neg : delta < 0 → y ≤ delta*x)
    (pos : delta > 0 → delta*x ≤ y) (hr : 0 ≤ r) :
    -r ≤ delta ∧ delta ≤ r := by
  constructor
  · apply Classical.byContradiction
    intro h
    have h' : delta < 0 := by grind
    have := neg h'
    have := OrderedRing.mul_pos (show 0 < -r-delta by grind) front
    grind
  · apply Classical.byContradiction
    intro h
    have h' : delta > 0 := by grind
    have := pos h'
    have := OrderedRing.mul_pos (show 0 < delta-r by grind) front
    grind

-- A lifted angle strictly less than half a turn from the reference
-- is the unique nearest lift. Every other lift differs by a full turn
-- or more. The reference itself may vary across the arc.
theorem lift (u v ref half : R)
    (near : -half < u-ref ∧ u-ref < half)
    (apart : v-u ≥ half+half ∨ u-v ≥ half+half) :
    (v-ref > half ∨ v-ref < -half) := by grind

-- Union of covers, also for a folded sheet whose inverse is not unique.
theorem together {X : Type} (inLeft inRight possible hold : X → Prop)
    (left : ∀ x, inLeft x → possible x → hold x)
    (right : ∀ x, inRight x → possible x → hold x)
    (x : X) (inside : inLeft x ∨ inRight x) (hx : possible x) : hold x :=
  inside.elim (fun h => left x h hx) (fun h => right x h hx)
end InverseTrim

namespace InverseTrim
-- At an interior crease the two patches use the common tangent
-- in opposite directions. Switching source orientation reverses
-- both the incidence and the positive-flow test. A v cut has the
-- opposite boundary direction to a u cut (increasing free parameter).
def weight (b : Bool) : Int := if b then 1 else 0

theorem creaseJump (left right reversed fixedU : Bool) :
    (if reversed then -1 else 1) * (if fixedU then 1 else -1) *
        (weight (left ^^ reversed) - weight (right ^^ reversed)) =
      (if left == right then (0 : Int) else if left == fixedU then 1 else -1) := by
  cases left <;> cases right <;> cases reversed <;> cases fixedU <;> decide
end InverseTrim

namespace InverseTrim
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- Each update uses an interval bound on a row of the preconditioned
-- mean-value identity. The second coordinate may already use the
-- shrunken first interval. No contraction rate is required for safety.
def Holds (box : R × R) (x : R) := box.1 ≤ x ∧ x ≤ box.2

theorem intersectRow [DecidableLE R] (old image : R × R) (x : R)
    (prev : Holds old x) (step : Holds image x) :
    image.1 ≤ old.2 ∧ old.1 ≤ image.2 ∧
    Holds (if old.1 ≤ image.1 then image.1 else old.1,
           if image.2 ≤ old.2 then image.2 else old.2) x := by
  unfold Holds at *
  split <;> split <;> grind

-- Successive bounds preserve every admissible preimage, including at
-- a singularity. Initial coverage and sound rows are explicit premises.
theorem survives {X : Type} (valid : X → Prop) (boxes : Nat → X → Prop)
    (initial : ∀ x, valid x → boxes 0 x)
    (step : ∀ n x, valid x → boxes n x → boxes (n+1) x)
    (n : Nat) (x : X) (h : valid x) : boxes n x := by
  induction n with
  | zero => exact initial x h
  | succ n ih => exact step n x h ih
end InverseTrim

namespace InverseTrim
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- For a pcurve evaluated inside the original edge interval,
-- intersect its enclosure with the interval of its endpoints.
-- This also recovers a singleton exactly on a parameter boundary.
theorem affineRange (a b t lo hi : R) (ha : lo ≤ a ∧ a ≤ hi)
    (hb : lo ≤ b ∧ b ≤ hi) (ht : 0 ≤ t ∧ t ≤ 1) :
    lo ≤ a + t*(b-a) ∧ a + t*(b-a) ≤ hi := by
  have h : 0 ≤ 1-t := by grind
  have := OrderedRing.mul_nonneg h (show 0 ≤ a-lo by grind)
  have := OrderedRing.mul_nonneg ht.1 (show 0 ≤ b-lo by grind)
  have := OrderedRing.mul_nonneg h (show 0 ≤ hi-a by grind)
  have := OrderedRing.mul_nonneg ht.1 (show 0 ≤ hi-b by grind)
  grind
end InverseTrim

namespace InverseTrim
open Lean.Grind
variable {R : Type} [CommRing R]

-- The difference in squared distances to the two cone generators
-- has the sign of rho*c*(r*c+z*s). Equal distances require a split.
theorem coneFoot (rho r z c s : R) :
    let far := (-rho-r)*c-z*s
    let near := (rho-r)*c-z*s
    far*far-near*near = 4*rho*c*(r*c+z*s) := by
  dsimp
  grind

-- Eliminate the unbounded ruling parameter on an extrusion. x,y,z
-- are the coordinates of the padded target minus the base point.
-- The direction need not be a unit vector.
theorem extrusionProjection (x y z a b c v : R)
    (hx : x = a*v) (hy : y = b*v) (hz : z = c*v) :
    a*x+b*y+c*z = (a*a+b*b+c*c)*v := by
  rw [hx,hy,hz]
  grind
end InverseTrim
