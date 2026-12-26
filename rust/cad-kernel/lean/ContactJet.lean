/- Matching first jets across a simple material knot.

   Hold the second chart coordinate fixed. Let w be the eliminated
   variable and g(u,w) the contact equation. The two one-sided time
   or profile rates agree if the contact jet agrees and gw is regular.
   Apply the position identity componentwise. A separate theorem gives
   the control constraint for the first derivatives of unequal spans. -/
namespace ContactJet
open Lean.Grind
variable {R : Type} [CommRing R]

theorem rate (gu gw l r : R)
    (left : gu + gw*l = 0) (right : gu + gw*r = 0)
    (cancel : ∀ x : R, gw*x = 0 → x = 0) : l = r := by
  have := cancel (l-r) (by grind)
  grind

theorem coordinate (gu gw l r pu pw : R)
    (left : gu + gw*l = 0) (right : gu + gw*r = 0)
    (cancel : ∀ x : R, gw*x = 0 → x = 0) :
    pu + pw*l = pu + pw*r := by
  rw [rate gu gw l r left right cancel]

theorem span (a b c d left right : R)
    (l : b-a = left*d) (r : c-b = right*d) :
    (left+right)*b = right*a + left*c := by
  have hl : right*(b-a) = right*(left*d) := congrArg (right * ·) l
  have hr : left*(c-b) = left*(right*d) := congrArg (left * ·) r
  grind

theorem split (a b c left right : R) :
    (left+right)*b = right*a + left*c ↔
    right*(b-a) = left*(c-b) := by grind
end ContactJet
