import Std

/- A and C support the prospective third seam. B is a different visit.
   Outward signed height on B is positive outside that visit. -/
namespace TripleVisibility
open Lean.Grind
variable {R : Type} [CommRing R]

def det (a b c x y z p q r : R) := (b*z-c*y)*p + (c*x-a*z)*q + (a*y-b*x)*r

-- For independent sheets the three cyclic tangents all have the
-- same outward rate against the unused plane. Swapping two reverses it.
theorem cyclic (a b c x y z p q r : R) :
    det a b c x y z p q r = det x y z p q r a b c ∧
    det a b c x y z p q r = -det x y z a b c p q r := by
  unfold det
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Also applies to a material seam with its own tangent, even when
-- the supporting normals coincide. Rate is the derivative of signed
-- height along that tangent. The hypotheses bound both secant errors.
theorem sides (step rate error ahead behind : R)
    (forward : 0 < step) (margin : error < rate)
    (lo : step*(rate-error) ≤ ahead) (hi : behind ≤ step*(error-rate)) :
    0 < ahead ∧ behind < 0 := by
  have h := OrderedRing.mul_pos forward (show 0 < rate-error by grind)
  grind

-- A transverse exit cannot occur twice on a strictly monotone interval.
theorem uniqueCut (height : R → R)
    (rising : ∀ x y, x < y → height x < height y)
    (x y : R) (hx : height x = 0) (hy : height y = 0) : x = y := by
  by_cases h : x < y
  · have h₁ := rising x y h
    rw [hx, hy] at h₁
    grind
  by_cases k : y < x
  · have h₂ := rising y x k
    rw [hx, hy] at h₂
    grind
  clear rising
  grind
end TripleVisibility

namespace TripleVisibility
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- A single inverse visit can refute exposure at a reconstructed
-- station, including when the queried pose is a third, remote visit.
-- Assume signed distance is negative inside, with a known upper
-- error on the reconstructed point at the chosen pose.
theorem buried {T : Type} (distance : T → R) (pose : T)
    (read error : R) (bound : distance pose ≤ read + error)
    (interior : read < -error) : ¬ (∀ t, 0 ≤ distance t) := by
  intro exposed
  have := exposed pose
  grind

-- Each point can have its own covering pose. The conclusion applies
-- exactly to the set of points for which witnesses have been supplied.
theorem covered {P T : Type} (distance : P → T → R)
    (cover : ∀ p, ∃ t, distance p t < 0) :
    ¬ ∃ p, ∀ t, 0 ≤ distance p t := by
  rintro ⟨p,h⟩
  obtain ⟨t,ht⟩ := cover p
  have := h t
  grind
end TripleVisibility
