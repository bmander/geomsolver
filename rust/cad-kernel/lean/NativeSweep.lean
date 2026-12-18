import Std

/- Geometry of closed circular trims on coaxial surfaces of revolution.
   Work in signed axial and radial coordinates of an orthonormal frame.
   Existence and ownership come from the cap and wall certificates. -/
namespace NativeSweep
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem zeroProduct (a b : R) (h : a*b = 0) : a = 0 ∨ b = 0 := by
  by_cases ha : a = 0
  · exact .inl ha
  by_cases hb : b = 0
  · exact .inr hb
  by_cases pa : 0 < a
  · by_cases pb : 0 < b
    · have := OrderedRing.mul_pos pa pb
      grind
    have := OrderedRing.mul_pos pa (show 0 < -b by grind)
    grind
  have na : 0 < -a := by grind
  by_cases pb : 0 < b
  · have := OrderedRing.mul_pos na pb
    grind
  have := OrderedRing.mul_pos na (show 0 < -b by grind)
  grind

-- Unit normal (c,s), velocity (0,w). Both possible cylindrical
-- radii follow from the speed zero, independently of pacing.
theorem axial (major r w s c : R) (motion : w ≠ 0)
    (normal : c*c+s*s=1) (contact : w*s=0) :
    r*s=0 ∧ (major+r*c = major+r ∨ major+r*c = major-r) := by
  have hs := (zeroProduct w s contact).resolve_left motion
  have hc := zeroProduct (c-1) (c+1) (by grind)
  grind

-- Center displacement (x,y), squared radii a and b, d=x²+y².
-- t and q are the signed coefficients along the displacement
-- and its quarter turn. Either sign of q gives a common point.
theorem intersection {K : Type} [CommRing K] (x y a b t q : K)
    (along : 2*t*(x*x+y*y) = (x*x+y*y)+a-b)
    (across : (t*t+q*q)*(x*x+y*y) = a) :
    let u := t*x-q*y
    let v := t*y+q*x
    u*u+v*v=a ∧ (u-x)*(u-x)+(v-y)*(v-y)=b := by
  dsimp
  constructor
  · rw [← across]
    grind
  · calc
      _ = (t*t+q*q)*(x*x+y*y) + (x*x+y*y) - 2*t*(x*x+y*y) := by grind
      _ = b := by rw [along, across]; grind

-- Conversely the parallel projection is fixed and the other
-- projection has only these two possible signs. Scale by d.
theorem exhaustive (x y a b u v t q : R)
    (first : u*u+v*v=a) (second : (u-x)*(u-x)+(v-y)*(v-y)=b)
    (along : 2*t*(x*x+y*y) = (x*x+y*y)+a-b)
    (across : (t*t+q*q)*(x*x+y*y) = a) :
    let d := x*x+y*y
    u*x+v*y=t*d ∧ (v*x-u*y=q*d ∨ v*x-u*y= -q*d) := by
  let d := x*x+y*y
  have dot : u*x+v*y=t*d := by unfold d; grind
  have lagrange : (u*x+v*y)*(u*x+v*y)+(v*x-u*y)*(v*x-u*y)=(u*u+v*v)*d := by
    unfold d
    grind
  rw [dot, first] at lagrange
  have size : (t*t+q*q)*d*d=a*d := by rw [show (t*t+q*q)*d=a from across]
  have h := zeroProduct (v*x-u*y-q*d) (v*x-u*y+q*d) (by grind)
  exact ⟨dot, by grind⟩

-- Match both meridian charts by equal fractions of the arc. A
-- common error bound on endpoint angles holds on the entire face.
theorem interpolate (s a b e : R) (lo : 0 ≤ s) (hi : s ≤ 1)
    (left : -e ≤ a ∧ a ≤ e) (right : -e ≤ b ∧ b ≤ e) :
    -e ≤ (1-s)*a+s*b ∧ (1-s)*a+s*b ≤ e := by
  have t : 0 ≤ 1-s := by grind
  have := OrderedRing.mul_nonneg t (show 0 ≤ e-a by grind)
  have := OrderedRing.mul_nonneg t (show 0 ≤ e+a by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ e-b by grind)
  have := OrderedRing.mul_nonneg lo (show 0 ≤ e+b by grind)
  grind

-- Apply the circular arc-length bound separately in each parameter
-- and triangle inequalities through one shared exact target.
theorem shared (a b gap ea eb u v r m bound : R)
    (left : a ≤ ea + m*u + r*v) (right : b ≤ eb)
    (triangle : gap ≤ a+b) (face : ea + m*u + r*v ≤ bound)
    (edge : eb ≤ bound) : gap ≤ 2*bound := by grind

-- Link of a topological vertex. Distinguish the two ends of a
-- closed edge. Following directed corners consumes each end at
-- most once. Reaching the full incident count rules out a detached
-- second cycle even if every edge individually has paired uses.
theorem coversEnds {E : Type} [DecidableEq E] (walk incident : List E)
    (once : walk.Nodup) (within : walk ⊆ incident)
    (count : walk.length = incident.length) : incident ⊆ walk := by
  induction walk generalizing incident with
  | nil =>
    have empty : incident = [] := List.length_eq_zero_iff.mp count.symm
    rw [empty]
    exact List.Subset.refl _
  | cons a rest ih =>
    obtain ⟨fresh, tail⟩ := List.nodup_cons.mp once
    have used : a ∈ incident := within (by simp)
    have sub : rest ⊆ incident.erase a := by
      intro x hx
      have ne : x ≠ a := by intro h; subst x; contradiction
      exact (List.mem_erase_of_ne ne).mpr (within (by simp [hx]))
    have size : rest.length = (incident.erase a).length := by
      rw [List.length_erase_of_mem used, ← count]
      simp
    have cover := ih (incident.erase a) tail sub size
    intro x hx
    by_cases eq : x = a
    · exact List.mem_cons.mpr (.inl eq)
    exact List.mem_cons.mpr (.inr (cover ((List.mem_erase_of_ne eq).mpr hx)))

-- For translated copies of *any* set, a connected union of orbit
-- intervals can be replaced by a single interval. The material
-- predicate may refer to any point of the translated open interior.
def visit (inside : R → Prop) (a b : R) : Prop :=
  ∃ t, a ≤ t ∧ t ≤ b ∧ inside t

theorem join (inside : R → Prop) (a b c d : R)
    (order : a ≤ c) (overlap : c ≤ b) (reach : b ≤ d) :
    visit inside a d ↔ visit inside a b ∨ visit inside c d := by
  constructor
  · rintro ⟨t,l,h,p⟩
    by_cases left : t ≤ b
    · exact .inl ⟨t,l,left,p⟩
    exact .inr ⟨t,by grind,h,p⟩
  · rintro (⟨t,l,h,p⟩ | ⟨t,l,h,p⟩)
    · exact ⟨t,l,by grind,p⟩
    exact ⟨t,by grind,h,p⟩

-- Translation along a fixed direction adds the component offset
-- to every displacement. Endpoints attained and no overshoot
-- suffice. The IVT step is an explicit hypothesis.
theorem rebase {T : Type} (pose : T → R) (inside : R → Prop)
    (lo hi offset : R)
    (range : ∀ z, (∃ t, pose t = z) ↔ lo ≤ z ∧ z ≤ hi) :
    (∃ t, inside (offset + pose t)) ↔ visit inside (offset+lo) (offset+hi) := by
  constructor
  · rintro ⟨t,p⟩
    have := (range (pose t)).mp ⟨t,rfl⟩
    exact ⟨offset+pose t, by grind, by grind, p⟩
  · rintro ⟨z,l,h,p⟩
    obtain ⟨t,ht⟩ := (range (z-offset)).mpr (by grind)
    exact ⟨t, by rwa [show offset+pose t=z by grind]⟩

-- The highest supporting plane of an axial sweep of meridian
-- disks meets it only at the common radial center. Reflect z for
-- the lowest supporting plane. At equality the disk is tangent.
theorem support (z top center r x : R) (radius : 0 < r)
    (order : center ≤ top) (above : top + r ≤ z)
    (inside : (z-center)*(z-center) + x*x ≤ r*r) :
    z=top+r ∧ x=0 := by
  have prod := OrderedRing.mul_nonneg
    (show 0 ≤ z-center-r by grind) (show 0 ≤ z-center+r by grind)
  have square : 0 ≤ x*x := by
    by_cases h : 0 ≤ x
    · exact OrderedRing.mul_nonneg h h
    have := OrderedRing.mul_nonneg (show 0 ≤ -x by grind) (show 0 ≤ -x by grind)
    grind
  have hx := zeroProduct x x (by grind)
  by_cases h : z=top+r
  · grind
  have := OrderedRing.mul_pos
    (show 0 < z-center-r by grind) (show 0 < z-center+r by grind)
  grind

end NativeSweep
