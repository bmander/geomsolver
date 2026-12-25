import Std

/- Correct both inverse visits in the same transverse section. Work in
   scaled product coordinates. Removing the longitudinal part of a Jacobian row
   preserves its action on every transverse correction. -/
namespace PairedSection
open Lean.Grind
variable {R : Type} [CommRing R]

structure VisitPair (R : Type) where
  u : R
  v : R
  s : R
  t : R

def dot (a b : VisitPair R) := a.u*b.u + a.v*b.v + a.s*b.s + a.t*b.t

-- The orthogonal projector used in trim_kernel/correction.rs, in the
-- prototype at brep-bench 6aa39812.
def transverse (x n : VisitPair R) : VisitPair R :=
  let k := dot x n
  ⟨x.u-k*n.u, x.v-k*n.v, x.s-k*n.s, x.t-k*n.t⟩

theorem action (x n d : VisitPair R) :
    dot (transverse x n) d = dot x d - dot x n * dot n d := by
  unfold transverse dot
  grind

theorem orthogonal (x n : VisitPair R) (unit : dot n n = 1) :
    dot (transverse x n) n = 0 := by
  rw [action,unit]
  grind

-- The three spatial residual rows can be solved on the projected
-- Jacobian. Reprojection of the correction preserves their action,
-- even if the section loses rank and an exact solve is unavailable.
theorem section_solve (x n d : VisitPair R) (unit : dot n n = 1) :
    dot (transverse d n) n = 0 ∧
    dot x (transverse d n) = dot (transverse x n) d := by
  refine ⟨orthogonal d n unit, ?_⟩
  rw [action]
  unfold transverse dot
  grind

-- At a transverse intersection, the section fixes the remaining
-- freedom along the intersection tangent. Assume the kernel is
-- spanned by that tangent, expressed here by the supplied difference.
theorem unique_clock (speed inverse a b shift : R)
    (transverseSpeed : inverse * speed = 1) (same : a = b)
    (along : a - b = speed * shift) : shift = 0 := by
  have h : speed * shift = 0 := by rw [←along,same]; grind
  have := congrArg (fun x => inverse * x) h
  grind

-- Evaluating the squared distance to a chord at a second parameter
-- changes it by the square of the parameter difference times |v|².
-- Here length2 = v·v, advance = d·v and norm2 = d·d.
theorem nearest (norm2 advance length2 t u : R)
    (stationary : t * length2 = advance) :
    (norm2 - 2*u*advance + u*u*length2) =
    (norm2 - 2*t*advance + t*t*length2) + (u-t)^2*length2 := by
  rw [←stationary]
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- The middle half of the chord remains ordered in either direction
-- after a section correction. Only the longitudinal component matters.
theorem interior (coord length2 error : R)
    (length : 0 < length2) (hsection : 2*coord = length2 + 2*error)
    (lo : -length2 ≤ 4*error) (hi : 4*error ≤ length2) :
    0 < coord ∧ coord < length2 := by grind

end PairedSection
