import Std

/- A separating projection for the edge/face stage of a Boolean.
   Each rail is a quintic in x ∈ [-1,1]. In t=(1+x)/2 the six
   Bernstein coefficients can be formed directly, without sampling.
   A ruling interpolates two rails, so a strict separator for the
   twelve controls is a separator for the whole station piece. -/
namespace RuledSeparation
open Lean.Grind
variable {R : Type} [CommRing R]

def mix (t x y : R) := x + t*(y-x)
def bez2 (t a b c : R) := mix t (mix t a b) (mix t b c)
def bez3 (t a b c d : R) := mix t (bez2 t a b c) (bez2 t b c d)
def bez4 (t a b c d e : R) := mix t (bez3 t a b c d) (bez3 t b c d e)
def bez5 (t a b c d e f : R) := mix t (bez4 t a b c d e) (bez4 t b c d e f)

set_option maxHeartbeats 3000000 in
theorem quintic (a b c d e f t : R) :
    let x := 2*t-1
    5*(a+x*(b+x*(c+x*(d+x*(e+x*f))))) =
      bez5 t (5*a-5*b+5*c-5*d+5*e-5*f) (5*a-3*b+c+d-3*e+5*f)
        (5*a-b-c+d+e-5*f) (5*a+b-c-d+e+5*f)
        (5*a+3*b+c-d-3*e-5*f) (5*a+5*b+5*c+5*d+5*e+5*f) := by
  unfold bez5 bez4 bez3 bez2 mix
  dsimp only
  grind

-- Expand the domain symmetrically if a rounded station coordinate
-- can fall outside [-1,1]. The kth column gets a factor r^k.
theorem rescale (a b c d e f r x : R) :
    a+r*x*(b+r*x*(c+r*x*(d+r*x*(e+r*x*f)))) =
    a+x*(r*b+x*(r^2*c+x*(r^3*d+x*(r^4*e+x*(r^5*f))))) := by
  grind

theorem project (t a b c d e f x y z : R) :
    x*mix t a d + y*mix t b e + z*mix t c f =
    mix t (x*a+y*b+z*c) (x*d+y*e+z*f) := by
  unfold mix
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

theorem blend {t a b l : R} (lo : 0 ≤ t) (hi : t ≤ 1)
    (ha : l ≤ a) (hb : l ≤ b) : l ≤ mix t a b := by
  have := OrderedRing.mul_le_mul_of_nonneg_left ha (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left hb lo
  unfold mix
  grind

theorem rail {t a b c d e f l : R} (lo : 0 ≤ t) (hi : t ≤ 1)
    (ha : l ≤ a) (hb : l ≤ b) (hc : l ≤ c) (hd : l ≤ d)
    (he : l ≤ e) (hf : l ≤ f) : l ≤ bez5 t a b c d e f := by
  unfold bez5 bez4 bez3 bez2
  repeat' first | apply blend lo hi | assumption

-- Apply rail to both endpoints of the ruling, then blend along u.
-- The opposite upper bound uses the negated projection.
theorem wall {u l a b e pad cap : R} (lo : 0 ≤ u) (hi : u ≤ 1)
    (ha : l ≤ a) (hb : l ≤ b) (edge : e ≤ cap)
    (sep : cap + pad < l) : pad < mix u a b - e := by
  have := blend lo hi ha hb
  grind

-- m is any upper bound for |n|. By the order hypotheses below,
-- r bounds |d|, the distance along a coordinate.
theorem component {d n m r : R} (lo : -r ≤ d) (hi : d ≤ r)
    (nlo : -m ≤ n) (nhi : n ≤ m) : n*d ≤ r*m := by
  have hr : 0 ≤ r := by grind
  by_cases hn : 0 ≤ n
  · have := OrderedRing.mul_le_mul_of_nonneg_left hi hn
    have := OrderedRing.mul_le_mul_of_nonneg_left nhi hr
    grind
  · have := OrderedRing.mul_le_mul_of_nonneg_left lo (show 0 ≤ -n by grind)
    have := OrderedRing.mul_le_mul_of_nonneg_left nlo hr
    grind

-- A gap exceeding the tolerance times the sum of absolute axis
-- components rules out even a coordinate-wise near contact.
theorem gap {x y z r nx ny nz mx my mz : R}
    (a : -r ≤ x ∧ x ≤ r) (b : -r ≤ y ∧ y ≤ r) (c : -r ≤ z ∧ z ≤ r)
    (i : -mx ≤ nx ∧ nx ≤ mx) (j : -my ≤ ny ∧ ny ≤ my) (k : -mz ≤ nz ∧ nz ≤ mz)
    (separated : r*(mx+my+mz) < nx*x+ny*y+nz*z) : False := by
  have := component a.1 a.2 i.1 i.2
  have := component b.1 b.2 j.1 j.2
  have := component c.1 c.2 k.1 k.2
  grind

end RuledSeparation
