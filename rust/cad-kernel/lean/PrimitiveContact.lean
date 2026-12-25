import Std

/- Contact at a primitive boundary, in the moving body's frame.
   β is the component of the angular velocity about the first tangent
   axis, α its component about the second. -/
namespace PrimitiveContact
open Lean.Grind
variable {R : Type} [CommRing R]

-- In an orthonormal plane frame (e,f,n), spin about e sends f to n
-- and spin about f sends e to -n. A is the speed at the frame origin.
theorem plane (A α β u v : R) :
    A + (β*v - α*u) = (A - α*u) + β*v := by grind

-- A radial translation cannot change the normal component of ω × p.
theorem radial (a b c x y z i j k r : R) :
    x*(b*(k+r*z)-c*(j+r*y)) + y*(c*(i+r*x)-a*(k+r*z)) +
    z*(a*(j+r*y)-b*(i+r*x)) =
    x*(b*k-c*j) + y*(c*i-a*k) + z*(a*j-b*i) := by grind

-- Along a generator the normal speed is affine in the axial parameter.
theorem cylinder (a b c x y z i j k l m n v : R) :
    x*(b*(k+v*n)-c*(j+v*m)) + y*(c*(i+v*l)-a*(k+v*n)) +
    z*(a*(j+v*m)-b*(i+v*l)) =
    x*(b*k-c*j) + y*(c*i-a*k) + z*(a*j-b*i) +
    v*(x*(b*n-c*m)+y*(c*l-a*n)+z*(a*m-b*l)) := by grind

-- Hold (time - slope * u, v) fixed. For a given contact differential
-- this is the pivot of the one-dimensional inverse solve.
theorem shear (gu gv gt slope du dv dx : R) :
    gu*du + gv*dv + gt*(dx+slope*du) =
    (gu+slope*gt)*du + gv*dv + gt*dx := by grind

theorem inverse (t u slope : R) :
    t - slope*u + slope*u = t := by grind

-- A crease solve fixes one coordinate of the first sheet, leaving
-- three unknowns. If the three world-space differential columns
-- form a regular frame, a homogeneous perturbation is trivial.
theorem creaseKernel (a b c d e f g h i u v w : R)
    (regular : ∀ x : R, (a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g))*x=0 → x=0)
    (hx : a*u+b*v+c*w=0) (hy : d*u+e*v+f*w=0) (hz : g*u+h*v+i*w=0) :
    u=0 ∧ v=0 ∧ w=0 := by
  have r := congrArg (fun t => (e*i-f*h)*t) hx
  have s := congrArg (fun t => (c*h-b*i)*t) hy
  have t := congrArg (fun t => (b*f-c*e)*t) hz
  have hu : u=0 := regular _ (by dsimp at r s t; grind)
  have r' := congrArg (fun x => (f*g-d*i)*x) hx
  have s' := congrArg (fun x => (a*i-c*g)*x) hy
  have t' := congrArg (fun x => (c*d-a*f)*x) hz
  have hv : v=0 := regular _ (by dsimp at r' s' t'; grind)
  have r'' := congrArg (fun x => (d*h-e*g)*x) hx
  have s'' := congrArg (fun x => (b*g-a*h)*x) hy
  have t'' := congrArg (fun x => (a*e-b*d)*x) hz
  exact ⟨hu,hv,regular _ (by dsimp at r'' s'' t''; grind)⟩

-- If the two inverse tangents are not collinear, a common C1
-- parameterization through them must stop. Independent one-sided
-- curves avoid imposing this singularity at their common vertex.
theorem corner (a b c d left right : R)
    (regular : ∀ x : R, (a*d-b*c)*x=0 → x=0)
    (hx : a*left=c*right) (hy : b*left=d*right) :
    left=0 ∧ right=0 := by
  constructor
  · apply regular
    calc
      _ = d*(a*left)-c*(b*left) := by grind
      _ = _ := by rw [hx,hy]; grind
  · apply regular
    calc
      _ = a*(d*right)-b*(c*right) := by grind
      _ = _ := by rw [←hx,←hy]; grind

-- For x = u - A(t) the unknown is t. At a stationary shift
-- this reduces to the original time pivot, including on the crease.
theorem aligned (gu gv gt velocity dx dv dt : R) :
    gu*(dx + velocity*dt) + gv*dv + gt*dt =
    gu*dx + gv*dv + (gt + velocity*gu)*dt := by grind

-- One coordinate of the homogeneous tensor sum at a fixed trim point.
-- Each entry is a pole index. Its coefficient includes its rational
-- weight and both basis values. A change outside the active support
-- preserves this sum exactly. The weights and knots remain fixed.
theorem inactivePoles {ι : Type} (indices : List ι) (basis p q : ι → R)
    (locality : ∀ i ∈ indices, basis i = 0 ∨ p i = q i) :
    (indices.map (fun i => basis i * p i)).sum =
    (indices.map (fun i => basis i * q i)).sum := by
  induction indices with
  | nil => rfl
  | cons i rest ih =>
    have tail := ih (fun j hj => locality j (List.mem_cons_of_mem i hj))
    have head : basis i * p i = basis i * q i := by
      rcases locality i (by simp) with hz | he
      · rw [hz]
        grind
      · rw [he]
    simp only [List.map_cons, List.sum_cons, head, tail]

end PrimitiveContact
