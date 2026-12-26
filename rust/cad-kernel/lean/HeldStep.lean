import Std

/- Newton's method on a source that ends. The unknown that ran past the end
   is put back on it, or the source is read there as it is at the end, so the
   next step is taken from the same place but for the unknowns still free.
   Those go on to a limit, each step at most a tenth of the one before, and
   the step out past the end changes with them in proportion. Two steps then
   show that it never turns back, and there is no root to come to: at a root
   the step out would vanish. That the steps shrink on as they began is
   assumed, as in NewtonBasin. A start dropped wrongly costs a start and
   never admits a root. -/
namespace HeldStep
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- What is left to move after a step of size m, summed so far as s, given
-- that each is a tenth of the last: s + m/9 never grows.
theorem tail (s m n bound : R) (shrinks : 10*n ≤ m)
    (sofar : 9*s + m ≤ bound) : 9*(s+n) + n ≤ bound := by grind

-- The step out was o, and in all it changes by no more than a ninth of its
-- last change c, which was at most a tenth of it. It keeps its sign, and
-- most of its size.
theorem out (o c later : R) (last : 10*c ≤ o) (rest : 9*(o-later) ≤ c)
    (pos : 0 < o) : 0 < later ∧ 88*o ≤ 90*later := by
  constructor <;> grind
end HeldStep
