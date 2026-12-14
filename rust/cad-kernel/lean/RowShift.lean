import Std

/- Compact shears and a polynomial error test for an offset sheet.
   Real arithmetic. The interval verifier supplies inequalities on
   a whole box, with the orientation fixed before squaring. -/
namespace RowShift
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- For |z| ≤ 1 put b = 1-z². 4|z| ≤ 1+4z² and
-- (1+4z²)b⁴ ≤ 1. This controls both z b⁵ and the derivative -10 z b⁴.
theorem bump (x b : R) (hb : 0 ≤ b) (he : b = 1-x^2) :
    4*x*b^4 ≤ 1 ∧ 4*x*b^5 ≤ 1 := by
  have h1 : 4*x ≤ 1+4*x^2 := by
    have := OrderedRing.sq_nonneg (a:=2*x-1)
    grind
  have b2 := OrderedRing.sq_nonneg (a:=b)
  have b3 := OrderedRing.mul_nonneg hb b2
  have b4 := OrderedRing.sq_nonneg (a:=b^2)
  have h2 := OrderedRing.mul_le_mul_of_nonneg_right h1 b4
  have z := OrderedRing.sq_nonneg (a:=1-b)
  have := OrderedRing.mul_nonneg z hb
  have := OrderedRing.mul_nonneg z b2
  have := OrderedRing.mul_nonneg z b3
  have ht : (1+4*x^2)*b^4 = (5-4*b)*b^4 := by
    have hh : (1+4*x^2) = 5-4*b := by grind
    rw [hh]
  have a : 4*x*b^4 ≤ 1 := by grind
  have := OrderedRing.mul_le_mul_of_nonneg_right a hb
  have := OrderedRing.sq_nonneg (a:=x)
  grind

-- With |slope| duration ≤ width, the scaled displacement d/width
-- has magnitude ≤ 1/4. The slope of the azimuth bump has magnitude
-- ≤ 10/4. Hence even the worst opposing product leaves 3/8.
theorem jacobian (d v : R) (hd : 4*d ≤ 1) (ld : -1 ≤ 4*d)
    (hv : 4*v ≤ 10) (lv : -10 ≤ 4*v) :
    3 ≤ 8*(1+d*v) := by
  have := OrderedRing.mul_nonneg (show 0 ≤ 1-4*d by grind) (show 0 ≤ 10-4*v by grind)
  have := OrderedRing.mul_nonneg (show 0 ≤ 1+4*d by grind) (show 0 ≤ 10+4*v by grind)
  grind

-- The across component of the transformed roll tangent vanishes
-- at the centre. The two bump factors there are both one.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem tangent (ex ey slope : R) (h : slope*ex = -ey) :
    ex*slope + ey = 0 := by grind

-- The collar predicate used to omit a box. In the orthonormal
-- meridian frame Sθ = (0,R,0), St = (a,t,b). The normal is
-- (R b,0,-R a), with the same length on either sheet.
theorem collar (big a b rho : R) (radius : 0 < big)
    (inside : (big*b)^2+(-big*a)^2 < (big*rho)^2) :
    a^2+b^2 < rho^2 := by
  by_cases bad : a^2+b^2 < rho^2
  · exact bad
  have := OrderedRing.mul_nonneg (show 0 ≤ big*big by have := OrderedRing.mul_pos radius radius; grind)
    (show 0 ≤ a^2+b^2-rho^2 by grind)
  grind

-- Q is the spline point minus the core, N the signed unnormalised
-- normal. l = Q·Q, H = N·N, D = Q·N. Expanding ||2 D Q - (l+r²)N||²
-- eliminates the square root entirely.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem residual (x y z a b c r : R) :
    let l := x^2+y^2+z^2
    let h := a^2+b^2+c^2
    let d := x*a+y*b+z*c
    (2*d*x-(l+r^2)*a)^2 + (2*d*y-(l+r^2)*b)^2 + (2*d*z-(l+r^2)*c)^2 =
      h*(l+r^2)^2 - 4*r^2*d^2 := by
  dsimp
  grind

-- In an orthonormal basis write the contact normal as s*(u,v,w).
-- This is the target equality used below. Negating r gives the other
-- factor, so both bounds refer directly to the two exact offsets.
omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem offset (x y z u v w r s : R) (unit : u^2+v^2+w^2 = 1) :
    s*((x-r*u)^2+(y-r*v)^2+(z-r*w)^2) =
    s*(x^2+y^2+z^2+r^2)-2*r*(x*(s*u)+y*(s*v)+z*(s*w)) := by
  have := congrArg (fun a => s*r^2*a) unit
  grind

-- e is squared distance to the analytical sheet. The second factor
-- is squared distance to its opposite. A positive lower bound k on
-- that distance squared selects the desired branch.
theorem position (l h d r s e k eps : R)
    (length : s^2 = h) (regular : 0 < h) (radius : 0 < k)
    (target : s*e = s*(l+r^2)-2*r*d)
    (opposite : s*k ≤ s*(l+r^2)+2*r*d) (positive : 0 < s)
    (error : 0 ≤ e)
    (test : h*(l+r^2)^2-4*r^2*d^2 ≤ h*k*eps^2) :
    e ≤ eps^2 := by
  have f : (s*e)*(s*(l+r^2)+2*r*d) = h*(l+r^2)^2-4*r^2*d^2 := by
    rw [target, ← length]
    grind
  have t := OrderedRing.mul_le_mul_of_nonneg_left opposite
    (OrderedRing.mul_nonneg (show 0 ≤ s by grind) error)
  have g : h*k*e ≤ h*k*eps^2 := by grind
  by_cases bad : e ≤ eps^2
  · exact bad
  have := OrderedRing.mul_pos (OrderedRing.mul_pos regular radius) (show 0 < e-eps^2 by grind)
  grind
end RowShift
