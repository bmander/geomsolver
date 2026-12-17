import Std

/- A moving oriented triangle abc with a<b<c and new positions A B C.
   Subdivide its product with time into abcC, abBC, aABC. Project
   into space and retain the positively oriented (entering) cells.
   These statements concern oriented chains and regular crossings.
   They do not bound the error of replacing a smooth map by this PL map. -/
namespace SweepCoverage

-- A test cochain evaluated on the three boundaries. Two internal
-- facets cancel by identity. Each side depends only on its edge order.
theorem prism (p q r bottom top i j ab₀ ab₁ ac₀ ac₁ bc₀ bc₁ : Int) :
    p * (bc₀ - ac₀ + i - bottom) -
    q * (bc₁ - j + i - ab₀) +
    r * (top - j + ac₁ - ab₁) =
    r * top - p * bottom + (p - q) * i + (q - r) * j +
    (q * ab₀ - r * ab₁) - (p * ac₀ - r * ac₁) + (p * bc₀ - q * bc₁) := by
  grind

-- Complete signed chain at a point off the boundaries. Side terms
-- telescope on a closed skin. Initial plus entries therefore has
-- the same count as final plus exits.
theorem balance (start finish entries exits : Int)
    (chain : entries - exits = finish - start) :
    start + entries = finish + exits := by omega

-- A point is covered iff initially inside or some interval enters.
-- Multiple returns to an already covered point must survive (no parity).
def count : Bool → List Bool → Nat
  | b, [] => b.toNat
  | b, c :: cs => (if b && c then 0 else b.toNat) + count c cs

theorem covered (b : Bool) (cs : List Bool) :
    0 < count b cs ↔ b = true ∨ true ∈ cs := by
  induction cs generalizing b with
  | nil => cases b <;> simp [count]
  | cons c cs ih =>
    cases b <;> cases c <;> simp [count, ih] <;> omega

-- Read the same count forwards, as the initial solid plus positive
-- crossings. Each bit is the state immediately after a regular event.
def entries : Bool → List Bool → Nat
  | _, [] => 0
  | b, c :: cs => (if !b && c then 1 else 0) + entries c cs

theorem initialPlusEntries (b : Bool) (cs : List Bool) :
    count b cs = b.toNat + entries b cs := by
  induction cs generalizing b with
  | nil => simp [count, entries]
  | cons c cs ih =>
    cases b <;> cases c <;> simp [count, entries, ih] <;> omega

open Lean.Grind
variable {R : Type} [CommRing R]
abbrev V (R : Type) := R × R × R
def dot (a b : V R) := a.1*b.1 + a.2.1*b.2.1 + a.2.2*b.2.2
def cross (a b : V R) : V R :=
  (a.2.1*b.2.2 - a.2.2*b.2.1, a.2.2*b.1 - a.1*b.2.2, a.1*b.2.1 - a.2.1*b.1)
def addMul (a b : V R) (k : R) : V R :=
  (a.1+k*b.1, a.2.1+k*b.2.1, a.2.2+k*b.2.2)

-- Two patches leave a common quadratic seam C. Their difference
-- equals x + (u-v) D, where D is C's divided difference and x is
-- the difference of their inward offsets. A strictly separating
-- functional on the crossed offsets precludes another intersection.
theorem separate (x d n : V R) (gap : R)
    (witness : dot n (cross d x) ≠ 0) :
    addMul x d gap ≠ (0,0,0) := by
  intro eq
  have h : dot n (cross d (addMul x d gap)) = dot n (cross d x) := by
    unfold dot cross addMul
    grind
  rw [eq] at h
  apply witness
  rw [← h]
  unfold dot cross
  grind

-- Moving the middle control point along n changes the partials
-- by multiples of n. The volume variation in that direction is
-- constant along the move, even for a curved panel.
theorem normalFlux (u v n : V R) (a b : R) :
    dot n (cross (addMul u n a) (addMul v n b)) = dot n (cross u v) := by
  unfold addMul dot cross
  grind

end SweepCoverage
