import Std

/- A regular graph of zero normal speed on a smooth source face.
   Fix its outward normal n at the candidate. Test whether a second
   moving boundary point can equal X + h n for any h ≥ 0.
   Secant coefficients, Taylor's identity, sign enclosures, source
   orientation and boundary crossing by continuous paths are inputs. -/
namespace WallVisibility
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

-- For averaged X_u, X_v, X_t along the parameter segment, project
-- on the dual to X_u (or X_v) annihilating n and the other column.
-- This works even at dt = 0. No division by that increment is needed.
theorem secant (d b du dt rate : R) (regular : d ≠ 0)
    (projected : d*du + b*dt = 0) (ratio : d*rate = -b) :
    du = rate*dt := by
  have : d*(du-rate*dt) = 0 := by grind
  by_cases e : du = rate*dt
  · exact e
  by_cases pos : 0 < d
  · by_cases up : 0 < du-rate*dt
    · have := OrderedRing.mul_pos pos up
      grind
    · have := OrderedRing.mul_pos pos (show 0 < rate*dt-du by grind)
      grind
  · have neg : 0 < -d := by grind
    by_cases up : 0 < du-rate*dt
    · have := OrderedRing.mul_pos neg up
      grind
    · have := OrderedRing.mul_pos neg (show 0 < rate*dt-du by grind)
      grind

-- Contract the normal Hessian with (du,dv,dt) using those ratios.
def form {R : Type} [CommRing R] (a b c e f g x y z : R) :=
  a*x*x + 2*b*x*y + c*y*y + 2*e*x*z + 2*f*y*z + g*z*z

theorem scale {R : Type} [CommRing R] (a b c e f g x y du dv dt : R)
    (u : du = x*dt) (v : dv = y*dt) :
    form a b c e f g du dv dt = form a b c e f g x y 1 * (dt*dt) := by
  unfold form
  grind

-- The linear normal term vanishes at contact. Negative curvature
-- leaves only the original incidence at height zero.
theorem diagonal (norm h q dt du dv x y : R) (n : 0 < norm)
    (side : 0 ≤ h) (neg : q < 0)
    (u : du = x*dt) (v : dv = y*dt)
    (taylor : 2*norm*h = q*(dt*dt)) :
    dt = 0 ∧ du = 0 ∧ dv = 0 ∧ h = 0 := by
  have nn : 0 ≤ norm*h := OrderedRing.mul_nonneg (by grind) side
  have ht : dt = 0 := by
    by_cases bad : dt = 0
    · exact bad
    have sq : 0 < dt*dt := by
      by_cases pos : 0 < dt
      · exact OrderedRing.mul_pos pos pos
      · have m : 0 < -dt := by grind
        have := OrderedRing.mul_pos m m
        grind
    have := OrderedRing.mul_pos (show 0 < -q by grind) sq
    grind
  by_cases pos : 0 < h
  · have := OrderedRing.mul_pos n pos
    grind
  · grind

-- The collar starts outside at the generating time. Occupancy at
-- another time forces a moving boundary preimage somewhere between.
-- Excluding all such preimages excludes the entire positive collar.
theorem exterior {T X H : Type} (point : H → X) (pos : H → Prop)
    (inside boundary : T → X → Prop) (t : T)
    (start : ∀ h, pos h → ¬ inside t (point h))
    (crossing : ∀ p s, ¬ inside t p → inside s p → ∃ r, boundary r p)
    (clear : ∀ h, pos h → ∀ r, ¬ boundary r (point h)) :
    ∀ h, pos h → ¬ ∃ s, inside s (point h) := by
  rintro h hp ⟨s, hs⟩
  obtain ⟨r, hr⟩ := crossing _ s (start h hp) hs
  exact clear h hp r hr

-- For a compact moving solid the closed sweep lies in the union
-- of the closed positions. A regular source point belongs to the
-- regularized sweep as a limit of interior points at its own time.
-- Every neighborhood hits the positive normal segment.
theorem boundaryPoint {T X H : Type} (p : X) (point : H → X) (pos : H → Prop)
    (inside boundary : T → X → Prop) (sweep : X → Prop) (t : T)
    (present : sweep p)
    (compactCover : ∀ x, sweep x → ∃ s, inside s x ∨ boundary s x)
    (start : ∀ h, pos h → ¬ inside t (point h))
    (crossing : ∀ x s, ¬ inside t x → inside s x → ∃ r, boundary r x)
    (clear : ∀ h, pos h → ∀ r, ¬ boundary r (point h))
    (U : X → Prop) (center : U p) (near : ∃ h, pos h ∧ U (point h)) :
    (∃ x, U x ∧ sweep x) ∧ (∃ y, U y ∧ ¬ sweep y) := by
  obtain ⟨h, hp, hu⟩ := near
  refine ⟨⟨p,center,present⟩,point h,hu,?_⟩
  intro member
  obtain ⟨s,hs⟩ := compactCover _ member
  rcases hs with hin | hon
  · exact exterior point pos inside boundary t start crossing clear h hp ⟨s,hin⟩
  · exact clear h hp s hon

-- The orientation of the time strip induces opposite boundary
-- directions on its two rims. The cap uses the outward face sense.
theorem rim (rate reversed last : Bool) (below : Bool)
    (side : below = ((rate ^^ reversed) ^^ last)) :
    (rate ^^ last) = !((!below) ^^ reversed) := by
  cases rate <;> cases reversed <;> cases last <;> simp_all
-- The four signed corners suffice to detect an omitted interior
-- tile even if both rims are complete. At any point, their prefix
-- sum equals the indicator of the half-open rectangle.
section
variable {A : Type} [CommRing A] [LE A] [LT A] [Std.IsLinearOrder A] [Std.LawfulOrderLT A]
  [OrderedRing A] [DecidableLE A] [DecidableLT A]
def step (l x : A) : Int := if l ≤ x then 1 else 0
def corner (x y u t : A) : Int := step u x * step t y
theorem rectangle (a b c d x y : A) (u : a < b) (t : c < d) :
    corner x y a c - corner x y a d - corner x y b c + corner x y b d =
    if a ≤ x ∧ x < b ∧ c ≤ y ∧ y < d then (1 : Int) else 0 := by
  unfold corner step
  grind

-- Balance means that testing the signed corner map against any
-- integer weight agrees with the parent. Equality at every key in
-- the Rust map is sufficient. Choose the lower-left quadrant as
-- weight to obtain exact multiplicity at each parameter pair.
structure Tile (A : Type) [LT A] where
  a : A
  b : A
  c : A
  d : A
  u : a < b
  t : c < d

def Tile.delta (w : A → A → Int) (r : Tile A) :=
  w r.a r.c - w r.a r.d - w r.b r.c + w r.b r.d

def Tile.hits (x y : A) (r : Tile A) : Int :=
  if r.a ≤ x ∧ x < r.b ∧ r.c ≤ y ∧ y < r.d then 1 else 0

theorem multiplicity (parent : Tile A) (tiles : List (Tile A))
    (balance : ∀ w, (tiles.map (Tile.delta w)).sum = Tile.delta w parent)
    (x y : A) :
    (tiles.map (Tile.hits x y)).sum = Tile.hits x y parent := by
  have prefixSum : Tile.hits x y = Tile.delta (corner x y) := by
    funext r
    exact (rectangle r.a r.b r.c r.d x y r.u r.t).symm
  rw [prefixSum]
  exact balance _
end

-- A common refinement of two independently selected rim partitions
-- keeps the same unique zero and one owner from each partition.
theorem common {U A B : Type} (p : U → A → Prop) (q : U → B → Prop) (u : U)
    (a : ∃ i, p u i ∧ ∀ k, p u k → k = i)
    (b : ∃ j, q u j ∧ ∀ k, q u k → k = j) :
    ∃ ij : A × B, (p u ij.1 ∧ q u ij.2) ∧
      ∀ kl : A × B, p u kl.1 → q u kl.2 → kl = ij := by
  obtain ⟨i,hi,ua⟩ := a
  obtain ⟨j,hj,ub⟩ := b
  exact ⟨(i,j), ⟨hi,hj⟩, fun ⟨k,l⟩ hk hl => Prod.ext (ua k hk) (ub l hl)⟩

end WallVisibility
