import Std

/- A projected moving vertex is a graph over one coordinate h of
   the origin plane. Solve h(u,t) = h first, with u increasing into
   each edge from its identified endpoint. All statements below
   apply to every h, assuming the interval inclusions supply that
   lift and the source endpoints agree by vertex identity. -/
namespace VertexTransition
open Lean.Grind

-- At a vertex, label each incident face by its signed flow.
-- The difference across an outgoing edge telescopes around one
-- closed link, including dormant edges between equal labels.
def jumps (start : Int) : List Int → Int → List Int
  | [], last => [last - start]
  | b :: rest, last => (last - b) :: jumps start rest b

theorem link (start last : Int) (xs : List Int) :
    (jumps start xs last).sum = last - start := by
  induction xs generalizing last with
  | nil => simp [jumps]
  | cons b xs ih => simp [jumps, ih]; omega

theorem closed (start : Int) (xs : List Int) :
    (jumps start xs start).sum = 0 := by rw [link]; omega

-- If the incoming and outgoing parts meet on opposite sides,
-- a balanced pair induces the same oriented jump on each side.
theorem handoff (a b parity : Int) (closedPair : a+b = 0) :
    parity*a = (-parity)*b := by grind

-- Fixed-h derivative of the transverse projection X and depth Z,
-- with h_t and dX/du divisions cleared.
theorem slopes {K : Type} [CommRing K]
    (hu ht xu xt zu zt dt dx dz : K)
    (fixed : hu+ht*dt = 0) (axis : dx = xu+xt*dt) (depth : dz = zu+zt*dt) :
    ht*dx = ht*xu-xt*hu ∧ ht*dz = ht*zu-zt*hu := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Orient a transverse coordinate into the part. The two parts
-- can be oriented independently. Existence comes from continuity,
-- uniqueness from a strict derivative of the lifted projection.
theorem half (f : R → R) (a b x : R) (far : x < f b)
    (inc : ∀ u v, a ≤ u → u < v → v ≤ b → f u < f v)
    (iv : f a ≤ x → x < f b → ∃ u, a ≤ u ∧ u ≤ b ∧ f u = x) :
    f a ≤ x ↔ ∃ u, (a ≤ u ∧ u ≤ b ∧ f u = x) ∧
      ∀ v, a ≤ v → v ≤ b → f v = x → v = u := by
  constructor
  · intro h
    obtain ⟨u,l,r,e⟩ := iv h far
    refine ⟨u,⟨l,r,e⟩,?_⟩
    intro v p q d
    by_cases k : v < u
    · have := inc v u p k r
      grind
    by_cases j : u < v
    · have := inc u v l j q
      grind
    grind
  · rintro ⟨u,⟨l,r,e⟩,_⟩
    by_cases h : a < u
    · have := inc a u (by grind) h r
      grind
    grind

-- Shared vertex identity is essential at equality. These are the
-- predicates of the closed parts, not two separate material visits.
theorem partition (seam x : R) :
    (x ≤ seam ∨ seam ≤ x) ∧ ((x ≤ seam ∧ seam ≤ x) ↔ x = seam) := by grind

-- At fixed h both parts have the same depth z at the vertex.
-- The mean value theorem places their two secant slopes in the
-- respective derivative bounds. Disjoint slope intervals order
-- the visits on the entire open side, even arbitrarily near zero.
theorem pairOrder (z a b u : R) (ordered : a < b) (side : 0 < u) :
    z+a*u < z+b*u ∧ z+b*(-u) < z+a*(-u) := by
  have := OrderedRing.mul_pos (show 0 < b-a by grind) side
  grind

theorem pairBalance (before jump : Int) :
    before+jump+(-jump) = before := by omega

-- Opposite walls can be sewn by vertex identity and uniqueness
-- of the time at which that vertex reaches the shared wall.
theorem sharedTime (f : R → R) (a b wall : R)
    (monotone : ∀ s t, (s = a ∨ s = b) → (t = a ∨ t = b) → s < t → f s < f t)
    (left : f a = wall) (right : f b = wall) : a = b := by
  by_cases ab : a < b
  · have := monotone a b (by simp) (by simp) ab
    grind
  by_cases ba : b < a
  · have := monotone b a (by simp) (by simp) ba
    grind
  grind

-- On the far edge orient the free coordinate toward increasing
-- transverse projection and the transverse coordinate into the
-- branch. The lowest far projection suffices on every fiber.
theorem farWall (f : R → R) (lo hi wall : R)
    (inc : ∀ a b, lo ≤ a → a < b → b ≤ hi → f a < f b)
    (beyond : wall < f lo) (x h : R) (band : x ≤ wall)
    (inside : lo ≤ h ∧ h ≤ hi) : x < f h := by
  by_cases e : lo = h
  · grind
  have := inc lo h (by grind) (by grind) inside.2
  grind

end VertexTransition
