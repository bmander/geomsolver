import Std

/- Isolation of the regular critical points of CriticalTime.lean.
   The enclosure contracts, differentiability on a single chart and
   the fixed-point theorem used by the interval solver are assumptions.
   No claim is made about visibility or the accuracy of a source trim. -/
namespace CriticalIsolation
open Lean.Grind

section
variable {R : Type} [CommRing R]

-- Pull velocity back once per time slab.  For an orthogonal turn A,
-- differentiating AᵀA = I makes AᵀA' skew. These are its three rows.
theorem twist (x y z a b c d e f nx ny nz : R) :
    nx*(a - f*y + e*z) + ny*(b + f*x - d*z) + nz*(c - e*x + d*y) =
    nx*a + ny*b + nz*c + d*(y*nz-z*ny) + e*(z*nx-x*nz) + f*(x*ny-y*nx) := by
  grind

-- At an inverse lift solve G=H=0. Eliminate its two unknown
-- derivatives without dividing by the (possibly singular) UV pivot.
theorem restricted (a b c d e f x y fu fv : R)
    (g : a*x+b*y+c = 0) (h : d*x+e*y+f = 0) :
    (a*e-b*d)*(fu*x+fv*y) = (b*f-c*e)*fu + (c*d-a*f)*fv := by
  grind

-- A plane has affine f and a straight ruling with constant normal
-- has affine F. A stationary zero then occupies the whole chart.
theorem flat (a b c x y : R) (hit : a+b*x+c*y = 0)
    (du : b = 0) (dv : c = 0) : ∀ u v, a+b*u+c*v = 0 := by grind

-- At any zero, the four columns of a mean-value row after left
-- preconditioning imply membership in the Krawczyk image.
theorem row (m f a b c d u v r t : R)
    (root : f+a*u+b*v+c*r+d*t = 0) :
    m+u = m-f+(1-a)*u-b*v-c*r-d*t := by grind

-- Directional normal-speed derivative on a rigid support. A
-- source-independent velocity offset drops out of the velocity
-- derivative but still contributes through the change in normal.
theorem speedDerivative (nx ny nz dx dy dz wx wy wz x y z a b c : R) :
    dx*wx+dy*wy+dz*wz + nx*(b*z-c*y)+ny*(c*x-a*z)+nz*(a*y-b*x) =
    dx*wx+dy*wy+dz*wz + a*(y*nz-z*ny)+b*(z*nx-x*nz)+c*(x*ny-y*nx) := by
  grind
end

-- The two foot coordinates, edge parameter and time can all move together.
-- Cover every possible lift. Missing evidence leaves an open box.
variable {X : Type} {root found pending : X → Prop}

-- Every zero in the box belongs to its interval image. This also
-- applies to an expanded box when a root is on a subdivision plane.
theorem off {box image : X → Prop}
    (retained : ∀ x, box x → root x → image x)
    (disjoint : ∀ x, box x → ¬image x) :
    ∀ x, box x → ¬root x :=
  fun x hx hit => disjoint x hx (retained x hx hit)

-- The same point may be found on either side of a split. Only
-- containment inside the other root's uniqueness domain permits
-- dropping one of the two records.
theorem shared {box core : X → Prop} {x y : X}
    (inside : core x) (subset : ∀ z, core z → box z)
    (hit : root x) (unique : ∀ z, box z → root z → z = y) : x = y :=
  unique x (subset x inside) hit

inductive Cover (root found pending : X → Prop) : (X → Prop) → Prop
  | empty {b} (off : ∀ x, b x → ¬ root x) : Cover root found pending b
  | isolated {b u : X → Prop} (wide : ∀ x, b x → u x)
      (one : ∃ z, u z ∧ root z ∧ found z ∧ ∀ x, u x → root x → x = z) :
      Cover root found pending b
  | unresolved {b} (keep : ∀ x, b x → pending x) : Cover root found pending b
  | contract {b k : X → Prop} (keep : ∀ x, b x → root x → k x)
      (sub : Cover root found pending k) : Cover root found pending b
  | split {b l h : X → Prop} (both : ∀ x, b x → l x ∨ h x)
      (left : Cover root found pending l) (right : Cover root found pending h) :
      Cover root found pending b

-- Local proofs discovered by probing unresolved tiles may enlarge
-- the list of known roots. They need not account for all the roots
-- in a tile, so they leave its pending obligation unchanged.
theorem augment {b more} (cover : Cover root found pending b)
    (keep : ∀ x, found x → more x) : Cover root more pending b := by
  induction cover with
  | empty off => exact .empty off
  | isolated wide one =>
    obtain ⟨z,h,r,f,u⟩ := one
    exact .isolated wide ⟨z,h,r,keep z f,u⟩
  | unresolved retained => exact .unresolved retained
  | contract retained _ ih => exact .contract retained ih
  | split both _ _ left right => exact .split both left right

theorem accounted {b} (cover : Cover root found pending b) (x : X)
    (inside : b x) (hit : root x) : found x ∨ pending x := by
  induction cover with
  | empty off => exact (off x inside hit).elim
  | isolated wide one =>
    obtain ⟨z,_,_,reported,unique⟩ := one
    exact Or.inl ((unique x (wide x inside) hit).symm ▸ reported)
  | unresolved keep => exact Or.inr (keep x inside)
  | contract keep _ ih => exact ih (keep x inside hit)
  | split both _ _ left right => exact (both x inside).elim left right

-- A gap in the time projection is free of these roots only after
-- excluding both the event enclosures and all remaining obligations.
theorem gap {b} (cover : Cover root found pending b) (window : X → Prop)
    (away : ∀ x, found x → ¬window x) (clear : ∀ x, pending x → ¬window x)
    (x : X) (inBox : b x) (inTime : window x) : ¬root x := by
  intro hit
  exact (accounted cover x inBox hit).elim
    (fun h => away x h inTime) (fun h => clear x h inTime)

end CriticalIsolation
