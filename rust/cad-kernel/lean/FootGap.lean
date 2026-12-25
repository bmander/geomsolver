import Std

/- When a face's or an edge's distance from the next point need not be read
   again (query.rs). d is its distance from the last point read, step how far
   the point has moved, off how far an edge may stand off its face's surface,
   and best the nearest distance found so far. -/
namespace FootGap
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- By the triangle inequality through the new foot, d ≤ next + step.
theorem skip (d next step best : R) (tri : d ≤ next + step)
    (far : best < d - step) : best < next := by grind

-- The same through the surface for a point of an edge within off of it.
theorem edge (d next step off best : R) (tri : d ≤ next + off + step)
    (far : best < d - step - off) : best < next := by grind
end FootGap
