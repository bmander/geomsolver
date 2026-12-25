import Std

/- Independent degree requirements on trim-aligned parameter bands.
   The inputs are sufficient degrees from a local screen. Optimality is
   relative to these requirements, not to all geometric approximations.
   PatchPartition.lean proves the Bellman recurrence for additive costs. -/
namespace TrimDegrees

abbrev Degrees := Nat × Nat

def covers (p q : Degrees) := p.1 ≤ q.1 ∧ p.2 ≤ q.2

def join (p q : Degrees) : Degrees := (max p.1 q.1, max p.2 q.2)

def demand (xs : List Degrees) : Degrees :=
  xs.foldr join (0,0)

theorem join_iff (p q d : Degrees) :
    covers (join p q) d ↔ covers p d ∧ covers q d := by
  simp only [covers, join]
  omega

theorem least (xs : List Degrees) (d : Degrees) :
    covers (demand xs) d ↔ ∀ x ∈ xs, covers x d := by
  induction xs with
  | nil => simp [covers, demand]
  | cons x xs ih =>
    change covers (join x (demand xs)) d ↔ _
    rw [join_iff, ih]
    simp

-- The interior rows do not include the two new seam requirements.
theorem band (rows : List Degrees) (left right d : Degrees) :
    covers (join (demand rows) (join left right)) d ↔
    (∀ x ∈ rows, covers x d) ∧ covers left d ∧ covers right d := by
  rw [join_iff, least, join_iff]

-- Cost for a C0 degree pair on a full rectangular knot grid.
def references (m n : Nat) (d : Degrees) := (m*d.1+1)*(n*d.2+1)
theorem cheapest (rows : List Degrees) (left right d : Degrees) (m n : Nat)
    (inside : ∀ x ∈ rows, covers x d) (a : covers left d) (b : covers right d) :
    references m n (join (demand rows) (join left right)) ≤ references m n d := by
  have h := (band rows left right d).mpr ⟨inside,a,b⟩
  exact Nat.mul_le_mul (Nat.add_le_add_right (Nat.mul_le_mul_left m h.1) 1)
                       (Nat.add_le_add_right (Nat.mul_le_mul_left n h.2) 1)

open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
    [Std.LawfulOrderLT R] [OrderedRing R]

-- Both panels are independently compared to the same original trace.
-- No equality of their degrees or control grids is required.
theorem seamGap (parent first second e f : R)
    (a : -e ≤ first-parent ∧ first-parent ≤ e)
    (b : -f ≤ second-parent ∧ second-parent ≤ f) :
    -(e+f) ≤ first-second ∧ first-second ≤ e+f := by grind

-- Exact cost proxy, scaled by eight. An occupied control costs eight
-- units and an unused reference one. Keep the end rows at full price.
def scaled (height width used : Nat) (d : Degrees) :=
  (height*width + 7*used)*d.1*d.2 + 8*(height*d.1 + width*d.2 + 1)

theorem charge (height width used : Nat) (d : Degrees)
    (within : used ≤ height*width) :
    scaled height width used d + 7*(height*width-used)*d.1*d.2 =
      8*references height width d := by
  have add : height*width-used+used=height*width := by omega
  have mul := congrArg (fun z => 7*z*d.1*d.2) add
  unfold scaled references
  grind

theorem cost_mono (height width used : Nat) (p q : Degrees) (h : covers p q) :
    (scaled height width used p+7)/8 ≤ (scaled height width used q+7)/8 := by
  have a := Nat.mul_le_mul_left (height*width+7*used) h.1
  have b := Nat.mul_le_mul a h.2
  have c := Nat.mul_le_mul_left height h.1
  have e := Nat.mul_le_mul_left width h.2
  unfold scaled
  omega

-- Rust uses a floor discount on unoccupied cells. This is exactly
-- rounding the scaled charge up, including a partially discounted unit.
def price (h w used : Nat) (d : Degrees) :=
  references h w d - ((h*w-used)*d.1*d.2*7)/8

theorem price_eq (h w used : Nat) (d : Degrees) (within : used ≤ h*w) :
    price h w used d = (scaled h w used d+7)/8 := by
  have a := charge h w used d within
  have b : (h*w-used)*d.1*d.2*7 = 7*(h*w-used)*d.1*d.2 := by
    rw [Nat.mul_comm _ 7, ← Nat.mul_assoc, ← Nat.mul_assoc]
  unfold price
  rw [b]
  omega

theorem cheapestTrimmed (rows : List Degrees) (left right d : Degrees)
    (h w used : Nat) (within : used ≤ h*w)
    (inside : ∀ x ∈ rows, covers x d) (a : covers left d) (b : covers right d) :
    price h w used (join (demand rows) (join left right)) ≤ price h w used d := by
  rw [price_eq _ _ _ _ within, price_eq _ _ _ _ within]
  exact cost_mono _ _ _ _ _ ((band _ _ _ _).mpr ⟨inside,a,b⟩)

end TrimDegrees
