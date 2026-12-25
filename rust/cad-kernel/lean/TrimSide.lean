import Std

/- When the crossing of a trim piece with a horizontal line need not be
   bisected further (trim.rs, contains). The piece is monotone in both
   coordinates, so the crossing's abscissa q lies between those of the
   bracket's two ends, l and r, but for the slack `off` the piece was cut
   to. x is the abscissa asked about. -/
namespace TrimSide
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem right (l r q x off room : R) (between : l - off ≤ q ∨ r - off ≤ q)
    (slack : off ≤ room) (hl : x + room < l) (hr : x + room < r) : x < q := by grind

theorem left (l r q x off room : R) (between : q ≤ l + off ∨ q ≤ r + off)
    (slack : off ≤ room) (hl : l < x - room) (hr : r < x - room) : ¬ x < q := by grind
end TrimSide
