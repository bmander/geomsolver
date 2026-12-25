import Std

/- Local identities for completing terminal crossings.
   The hypotheses refer to the selected material visits. Finding them
   and testing their visibility are separate numerical obligations. -/
namespace TerminalCrossing
open Lean.Grind
variable {K : Type} [CommRing K]

-- N and M are unit normals with inner product c. A transverse
-- displacement N-M reverses the relative height in the bisector
-- direction N+M. These are the two linearized section equations.
theorem wedge (c x y h : K) (one : (1+c)*x + (1-c)*h = 0)
    (two : (1+c)*y - (1-c)*h = 0) :
    (1+c)*(y-x) = 2*(1-c)*h := by grind

-- With the two sheet parameters of the Whitney umbrella
-- X(u,t) = (u, u*t, t²), equal images at distinct times have u=0
-- and opposite t. Thus equal steps in time separate the sections
-- quadratically. The Rust code checks the section and both visits
-- on the actual moving edge as well.
theorem quadratic (t h : K) : (t+h)^2-t^2 = h*(2*t+h) := by grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem increasing (s t : R) (a : 0 ≤ s) (b : s < t) : s*s < t*t := by
  have := OrderedRing.mul_pos (show 0 < t-s by grind) (show 0 < t+s by grind)
  grind

theorem umbrella (u v s t : R) (p : u=v) (q : u*s=v*t)
    (r : s*s=t*t) (distinct : s ≠ t) : u=0 ∧ s = -t := by
  have inj : ∀ a b : R, a ≠ 0 → a*b=0 → b=0 := by
    intro a b ha h
    by_cases x : 0 < a <;> by_cases y : 0 < b
    · have := OrderedRing.mul_pos x y
      grind
    · by_cases z : b=0
      · exact z
      have := OrderedRing.mul_pos x (show 0 < -b by grind)
      grind
    · have := OrderedRing.mul_pos (show 0 < -a by grind) y
      grind
    · by_cases z : b=0
      · exact z
      have := OrderedRing.mul_pos (show 0 < -a by grind) (show 0 < -b by grind)
      grind
  have ne : s-t ≠ 0 := by grind
  have hz := inj (s-t) (s+t) ne (by grind)
  exact ⟨inj _ _ ne (by grind), by grind⟩

-- The two offset sections see opposite winners even with bounded
-- errors in the measured heights. The hypotheses are expressed after
-- multiplication by the positive common bisector pivot.
theorem witnessOrder (c h a b e f : R) (pivot : 0 < 1+c)
    (left : (1+c)*a + (1-c)*h = e)
    (right : (1+c)*b - (1-c)*h = f)
    (margin : e-f < 2*(1-c)*h) : a < b := by
  by_cases ok : a < b
  · exact ok
  have := OrderedRing.mul_nonneg (show 0 ≤ 1+c by grind) (show 0 ≤ a-b by grind)
  grind

-- The discontinuity in the selected visit is detected by the sign
-- of q · (x-y), where q,x,y are unit normals. Equidistant values
-- are deliberately excluded. This equivalence works for either order.
theorem nearer (a b c x y z u v w : R)
    (one : x*x+y*y+z*z=1) (two : u*u+v*v+w*w=1) :
    (a-x)^2 + (b-y)^2 + (c-z)^2 < (a-u)^2 + (b-v)^2 + (c-w)^2 ↔
    0 < a*(x-u)+b*(y-v)+c*(z-w) := by
  have h : ((a-u)^2+(b-v)^2+(c-w)^2) - ((a-x)^2+(b-y)^2+(c-z)^2)
      = 2*(a*(x-u)+b*(y-v)+c*(z-w)) := by grind
  grind

-- If the third sheet's signed separation admits a strictly negative
-- secant bound across a bracket, two triple roots there are impossible.
theorem singleSwitch (p : R → R) (l r a b : R)
    (secant : ∀ x y, l ≤ x → x < y → y ≤ r →
        ∃ m, m < 0 ∧ p y-p x=m*(y-x))
    (left : l ≤ a ∧ a ≤ r) (right : l ≤ b ∧ b ≤ r)
    (ha : p a = 0) (hb : p b = 0) : a = b := by
  have unique : ∀ x y, l ≤ x → x < y → y ≤ r → p x ≠ p y := by
    intro x y lx xy yr
    obtain ⟨m,neg,eq⟩ := secant x y lx xy yr
    have := OrderedRing.mul_pos (show 0 < -m by grind) (show 0 < y-x by grind)
    grind
  by_cases ord : a < b
  · exact (unique a b left.1 ord right.2 (by grind)).elim
  by_cases rev : b < a
  · exact (unique b a right.1 rev left.2 (by grind)).elim
  grind

-- Three visits A,B,C generate three directed pairs. At the cap A
-- and B can have equal times but different generator identities.
-- In the interior two visits can have the same face but distinct times.
-- Follow the second sector of each arm to the first of the next.
theorem cycle {α : Type} (a b c : α) :
    let arms := [(a,b), (b,c), (c,a)]
    arms.map Prod.snd = (arms.drop 1 ++ arms.take 1).map Prod.fst := by rfl
end TerminalCrossing
