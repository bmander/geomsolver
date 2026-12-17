import Std

/- Transfer of regular clipped visits between two line projections.
   The second search must cover all visits at the reprojected point.
   Existence of a source branch and both enclosure contracts are inputs. -/
namespace ViewTransfer
open Lean.Grind
variable {R : Type} [CommRing R]

-- D is dot(d,d), b is dot(d,o), h is depth. No normalization.
theorem lift (p o d t D b h inv : R) (line : p = o + t*d)
    (depth : h = b + t*D) (nz : D*inv = 1) :
    p = o + d*((h-b)*inv) := by
  rw [line,depth]
  grind

-- Choose the target origin on a coordinate plane k=c. Its projected
-- residual vanishes on the very same point of the moving source.
theorem project (pi pk di dk c inv : R) (nz : dk*inv = 1) :
    let t := (pk-c)*inv
    let oi := pi-di*t
    pk = c + dk*t ∧ pi = oi + di*t ∧ dk*(pi-oi) = di*(pk-c) := by
  dsimp
  grind

-- The third row (a,b,c) is the derivative of the independent contact
-- equation. The three spatial columns are U,V,W. The projected
-- determinant is the pivot times d dotted with the fixed normal
-- a(V × W) + b(W × U) + c(U × V). This also covers fixed parameters.
theorem area (a b c dx dy dz ux uy uz vx vy vz wx wy wz : R) :
    let x := fun u z => dz*u-dx*z
    let y := fun v z => dz*v-dy*z
    let det := a*(x vx vz*y wy wz - x wx wz*y vy vz)
             + b*(x wx wz*y uy uz - x ux uz*y wy wz)
             + c*(x ux uz*y vy vz - x vx vz*y uy uz)
    let dotCross := fun i j k l m n =>
      dx*(j*n-k*m)+dy*(k*l-i*n)+dz*(i*m-j*l)
    det = dz * (a*dotCross vx vy vz wx wy wz +
                 b*dotCross wx wy wz ux uy uz +
                 c*dotCross ux uy uz vx vy vz) := by
  dsimp
  grind

-- A unique surviving candidate suffices only if target selection
-- covers all the source preimages on the common patch. The candidate
-- must be identified per preimage, even on one repeated generator.
theorem identify {P X I : Type} (source : P → X) (target : I → P → X)
    (possible : I → Prop)
    (covered : ∀ p, ∃ i, target i p = source p)
    (overlap : ∀ i p, target i p = source p → possible i)
    (j : I) (sole : ∀ i, possible i → i = j) :
    ∀ p, target j p = source p := by
  intro p
  obtain ⟨i,h⟩ := covered p
  rw [← sole i (overlap i p h)]
  exact h

-- The canonical side counts are independent of ray direction. A
-- reversal exchanges before and after but leaves exposure unchanged.
def sides (positive : Bool) (a b : Nat) := if positive then (a,b) else (b,a)
def exposed (a b : Nat) : Prop := (a = 0 ∧ 0 < b) ∨ (b = 0 ∧ 0 < a)
theorem agreement (p q : Bool) (a b u v : Nat)
    (same : sides p a b = sides q u v) :
    (if p == q then a = u ∧ b = v else a = v ∧ b = u) ∧
    (exposed a b ↔ exposed u v) := by
  cases p <;> cases q <;> simp [sides, exposed] at * <;> grind
end ViewTransfer
