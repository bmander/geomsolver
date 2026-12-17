import Std

/- Instantaneous characteristic of a ruled patch. At a fixed source
   parameter u, a = A(u), b = B(u), da = A'(u), db = B'(u).
   x = a + s b, x_u = da + s db, x_s = b. A rigid motion's
   velocity in body coordinates is v + w × x. The determinant
   vanishes at contact, including at singular source points. -/
namespace RuledContact
open Lean.Grind
abbrev V (R : Type) := R × R × R
variable {R : Type} [CommRing R]

def dot (x y : V R) := x.1*y.1 + x.2.1*y.2.1 + x.2.2*y.2.2
def cross (x y : V R) : V R :=
  (x.2.1*y.2.2 - x.2.2*y.2.1, x.2.2*y.1 - x.1*y.2.2, x.1*y.2.1 - x.2.1*y.1)
def line (x y : V R) (s : R) : V R :=
  (x.1+s*y.1, x.2.1+s*y.2.1, x.2.2+s*y.2.2)
def velocity (v w x : V R) := line v (cross w x) 1

theorem separate (n x v w : V R) :
    dot n (velocity v w x) = dot n v + dot (cross x n) w := by
  unfold dot velocity line cross
  grind

def poly (q l c s : R) := (q*s+l)*s+c

theorem contact (a b da db v w : V R) (s : R) :
    let n := cross da b
    let m := cross db b
    let r := velocity v w a
    let d := cross w b
    dot (cross (line da db s) b) (velocity v w (line a b s)) =
      poly (dot m d) (dot n d + dot m r) (dot n r) s := by
  have nlin : cross (line da db s) b = line (cross da b) (cross db b) s := by
    simp only [cross, line, Prod.mk.injEq]
    grind
  have vlin : velocity v w (line a b s) = line (velocity v w a) (cross w b) s := by
    simp only [velocity, cross, line, Prod.mk.injEq]
    grind
  dsimp only
  rw [nlin,vlin]
  generalize cross da b = n
  generalize cross db b = m
  generalize velocity v w a = r
  generalize cross w b = d
  unfold poly dot line
  grind

theorem extrusion (a b da v w : V R) (s : R) :
    dot (cross (line da (0,0,0) s) b) (velocity v w (line a b s)) =
      dot (cross da b) (cross w b)*s + dot (cross da b) (velocity v w a) := by
  rw [contact]
  unfold poly dot cross
  grind

theorem affine (l c s inv : R) (unit : inv*l = 1) :
    poly 0 l c s = 0 ↔ s = -c*inv := by
  unfold poly
  grind

theorem constant (c s : R) : poly 0 0 c s = 0 ↔ c = 0 := by unfold poly; grind

-- Complete the square, so a double root is visible even without a sign change.
theorem square (q l c s : R) :
    (2*q*s+l)^2 - (l^2-4*q*c) = 4*q*poly q l c s := by
  unfold poly
  grind

-- The stable quadratic formula uses k = -(l ± sqrt(discriminant))/2
-- and recovers the other root by the product identity.
theorem numerator (q l c d k : R) (disc : d^2 = l^2-4*q*c)
    (choice : 2*k = -(l+d)) (inv : R) (unit : inv*4 = 1) :
    k*k+l*k+q*c = 0 := by
  have : 4*(k*k+l*k+q*c) = 0 := by grind
  generalize k*k+l*k+q*c = h at *
  have eq := congrArg (fun x => inv*x) this
  grind

theorem factor (q l c s k : R) (root : k*k+l*k+q*c = 0) :
    k*poly q l c s = (q*s-k)*(k*s-c) := by
  unfold poly
  grind

-- Repeated product rule for Rᵀ(p-c). The inverse-rate loop in
-- trajectory/tumble.rs accumulates these cross terms in-place.
theorem leibniz (r v a j w : R) :
    let v1 := v+w*r
    let a1 := a+w*v
    let j1 := j+w*a
    let a2 := a1+w*v1
    let j2 := j1+w*a1
    let j3 := j2+w*a2
    a2 = a+2*w*v+w^2*r ∧
    j3 = j+3*w*a+3*w^2*v+w^3*r ∧
    w*j+w*j1+w*j2+w*j3 = 4*w*j+6*w^2*a+4*w^3*v+w^4*r := by
  dsimp only
  grind

section Ordered
variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem exclude (q l c s : R) (neg : l^2-4*q*c < 0) : poly q l c s ≠ 0 := by
  have := square q l c s
  have := OrderedRing.sq_nonneg (a:=2*q*s+l)
  grind

-- No branches are lost by using k/q and c/k in place of the
-- two textbook numerators. Division is expressed by unit witnesses.
theorem roots (q l c s k iq ik : R) (root : k*k+l*k+q*c = 0)
    (uq : iq*q = 1) (uk : ik*k = 1) :
    poly q l c s = 0 ↔ s = k*iq ∨ s = c*ik := by
  have f := factor q l c s k root
  generalize poly q l c s = z at *
  have left : q*s-k = 0 ↔ s = k*iq := by grind
  have right : k*s-c = 0 ↔ s = c*ik := by grind
  rw [← left, ← right]
  generalize q*s-k = x at *
  generalize k*s-c = y at *
  have prod : x*y = 0 ↔ x = 0 ∨ y = 0 := by
    have := OrderedRing.mul_pos_iff (a:=x) (b:=y)
    have := OrderedRing.mul_pos_iff (a:=x) (b:= -y)
    grind
  rw [← prod, ← f]
  grind

theorem tangent (q l c s i : R) (disc : l^2-4*q*c = 0)
    (unit : i*(2*q) = 1) : poly q l c s = 0 ↔ s = -l*i := by
  have f := square q l c s
  rw [disc] at f
  have eq : 2*q*s+l = 0 ↔ s = -l*i := by grind
  rw [← eq]
  generalize 2*q*s+l = y at *
  generalize poly q l c s = z at *
  have E := congrArg (fun x => i*x) f
  have H : i*y^2 = 2*z := by grind
  constructor
  · intro h
    apply Classical.byContradiction
    intro hne
    have := OrderedRing.sq_pos hne
    grind
  · intro h
    rw [h] at H
    have : z + z = 0 := by grind
    grind

-- The x-coordinate of the cubic with control values 0,80,120,200.
def advance (t : R) := 240*t - 120*t^2 + 80*t^3
theorem progress (t h : R) (later : 0 ≤ h) :
    180*h ≤ advance (t+h) - advance t := by
  have := OrderedRing.mul_nonneg later (OrderedRing.sq_nonneg (a:=2*t+h-1))
  have := OrderedRing.mul_nonneg later (OrderedRing.sq_nonneg (a:=h))
  unfold advance
  grind

-- If two poses of any shape of pivot radius r meet at x, the
-- separation of the generating parameters is bounded independently
-- of the three rotations.
theorem horizon (x t h r : R) (later : 0 ≤ h)
    (first : x ≤ advance t + r) (last : advance (t+h) - r ≤ x) :
    90*h ≤ r := by
  have := progress t h later
  grind

end Ordered
end RuledContact
