import Std

/- Visibility on one connected open cell of line origins. X only contains
   points in that cell. I names individual visits, including separate visits
   of one generator. The geometry must supply the complete clipped list and
   the hypotheses below. No sampling or floating point assumptions. -/
namespace SectionCell

variable {X I R : Type} [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]

-- Intermediate value property of the difference, stated without subtraction.
-- Every pair is either coincident throughout the cell or nowhere equal.
structure Stable (f g : X → R) : Prop where
  crossing : ∀ x y, f x < g x → g y < f y → ∃ z, f z = g z
  persistent : ∀ z, f z = g z → ∀ x, f x = g x

theorem Stable.lt {f g : X → R} (h : Stable f g) (x y : X) :
    f x < g x ↔ f y < g y := by
  have forward : ∀ a b, f a < g a → f b < g b := by
    intro a b ha
    have ne : ∀ z, f z ≠ g z := by
      intro z eq
      rw [h.persistent z eq a, Std.lt_iff_le_and_not_ge] at ha
      exact ha.2 ha.1
    have : ¬ g b < f b := by
      intro hb
      obtain ⟨z, eq⟩ := h.crossing a b ha hb
      exact ne z eq
    exact Std.lt_of_le_of_ne (Std.not_lt.mp this) (ne b)
  exact ⟨forward x y, forward y x⟩

variable [DecidableLT R] [OfNat R 0]

-- A positive score is an entrance. Zero is excluded on regular active sheets.
-- Compute degree on the two *open* sides of a whole coincident group.
def sides (depth score : I → X → R) (visits : List I) (pivot : I) (x : X) :
    Int × Int :=
  let jump := fun i => if 0 < score i x then (1 : Int) else -1
  ((visits.map fun i => if depth i x < depth pivot x then jump i else 0).sum,
   (visits.map fun i => if depth pivot x < depth i x then 0 else jump i).sum)

def exposed (s : Int × Int) : Prop :=
  (s.1 = 0 ∧ 0 < s.2) ∨ (0 < s.1 ∧ s.2 = 0)

variable (depth score : I → X → R)
    (order : ∀ i j, Stable (depth i) (depth j))
    (orientation : ∀ i a b, 0 < score i a → score i b < 0 → ∃ z, score i z = 0)
    (regular : ∀ i x, score i x ≠ 0)

include order orientation regular

theorem transport (visits : List I) (pivot : I) (x y : X) :
    sides depth score visits pivot x = sides depth score visits pivot y := by
  have sign (i : I) : 0 < score i x ↔ 0 < score i y := by
    have h : Stable (fun _ => 0) (score i) := by
      constructor
      · intro a b ha hb
        obtain ⟨z, eq⟩ := orientation i a b ha hb
        exact ⟨z, eq.symm⟩
      · intro z eq
        exact (regular i z eq.symm).elim
    exact h.lt x y
  simp only [sides]
  congr 1
  · apply congrArg List.sum
    apply congrArg (fun f => visits.map f)
    funext i
    simp only [(order i pivot).lt x y, sign i]
  · apply congrArg List.sum
    apply congrArg (fun f => visits.map f)
    funext i
    simp only [(order pivot i).lt x y, sign i]

theorem selection (visits : List I) (pivot : I) (x y : X) :
    exposed (sides depth score visits pivot x) ↔ exposed (sides depth score visits pivot y) := by
  rw [transport depth score order orientation regular visits pivot x y]

end SectionCell

namespace SectionCell
-- Two intervals [0, b] and [a, 3]. Both sides of b are covered when
-- a ≤ b < 3, even at a tie. Dropping the second balanced pair would
-- falsely expose b. These examples compute the two open-side degrees.
private def atExit (a b : Int) (ids : List Nat) :=
  sides (fun i (_ : Unit) => [0, b, a, 3].getD i 0)
    (fun i _ => if i % 2 = 0 then 1 else -1) ids 1 ()

example : atExit 2 1 [0,1,2,3] = (1,0) := by decide
example : atExit 1 2 [0,1,2,3] = (2,1) := by decide
example : atExit 1 1 [0,1,2,3] = (1,1) := by decide
example : atExit 1 1 [0,2,1,3] = (1,1) := by decide
example : atExit 1 2 [0,1] = (1,0) := by decide
end SectionCell

namespace SectionCell
open Lean.Grind

-- At face contact the time column is a linear combination of the
-- two source tangent columns in the projection. The determinant is
-- minus projected area times the (unsigned-source) fold factor.
-- This avoids dividing by a small surface metric in the interval test.
theorem facePivot {R : Type} [CommRing R]
    (xu xv yu yv a b gu gv gt : R) :
    let xt := a*xu + b*xv
    let yt := a*yu + b*yv
    xu*(yv*gt-yt*gv) + xv*(yt*gu-yu*gt) + xt*(yu*gv-yv*gu) =
      -(xu*yv-xv*yu)*(a*gu+b*gv-gt) := by
  dsimp
  grind

-- In cyclic coordinates with pivot k last, the two projection
-- covectors cross to d_k * d. Hence the sign of d_k times the
-- determinant above is positive on entry, for either ray direction.
theorem rayArea {R : Type} [CommRing R]
    (dx dy dk ax ay ak bx by_ bk : R) :
    (dk*ax-dx*ak)*(dk*by_-dy*bk) - (dk*bx-dx*bk)*(dk*ay-dy*ak) =
    dk*(dx*(ay*bk-ak*by_) + dy*(ak*bx-ax*bk) + dk*(ax*by_-ay*bx)) := by
  grind

variable {X I R : Type} [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R]
    [DecidableLT R] [OfNat R 0]

private theorem sumAppend (a b : List Int) : (a ++ b).sum = a.sum + b.sum := by
  induction a with
  | nil => simp
  | cons x xs ih => simp [ih, Int.add_assoc]

private theorem identicalSum (l : List I) (f g : I → Int)
    (h : ∀ i ∈ l, f i = g i) : (l.map f).sum = (l.map g).sum :=
  congrArg List.sum (List.map_congr_left h)

-- The implementation sorts the disjoint depth ranges once, then
-- scans the list. Its accumulator on either side agrees with the
-- unordered definition for every pivot of a strictly ordered stack.
theorem scan (depth score : I → X → R) (x : X) (p : I) (left right : List I)
    (earlier : ∀ i ∈ left, depth i x < depth p x)
    (later : ∀ i ∈ right, depth p x < depth i x) :
    let jump := fun i => if 0 < score i x then (1 : Int) else -1
    let before := (left.map jump).sum
    sides depth score (left ++ p :: right) p x = (before, before + jump p) := by
  let j := fun i => if 0 < score i x then (1 : Int) else -1
  let l := fun i => if depth i x < depth p x then j i else 0
  let r := fun i => if depth p x < depth i x then 0 else j i
  have ll := identicalSum left l j (by intro i hi; simp [l, earlier i hi])
  have lr := identicalSum left r j (by
    intro i hi
    have h := (Std.lt_iff_le_and_not_ge.mp (earlier i hi)).1
    simp [r, Std.not_lt.mpr h])
  have rl := identicalSum right l (fun _ => 0) (by
    intro i hi
    have h := (Std.lt_iff_le_and_not_ge.mp (later i hi)).1
    simp [l, Std.not_lt.mpr h])
  have rr := identicalSum right r (fun _ => 0) (by intro i hi; simp [r, later i hi])
  have self : ¬ depth p x < depth p x := Std.not_lt.mpr (Std.le_refl _)
  change (((left ++ p :: right).map l).sum, ((left ++ p :: right).map r).sum) =
    ((left.map j).sum, (left.map j).sum + j p)
  have zeros : (right.map (fun _ => (0 : Int))).sum = 0 := by
    clear rl rr later
    induction right <;> simp_all
  simp only [List.map_append, List.map_cons, sumAppend, List.sum_cons, ll, lr, rl, rr, zeros]
  simp [l, r, self]
end SectionCell

namespace SectionCell
-- For an arc wholly ahead of the query box, every crossing of the
-- witness ordinate toggles the endpoint side. Subdivision at any
-- finite sequence of interior sides cancels in pairs, so extrema and
-- the choice of coedge direction do not affect crossing parity.
def toggles (a : Bool) : List Bool → Bool
  | [] => false
  | b :: bs => (a ^^ b) ^^ toggles b bs

theorem arcParity (a b : Bool) (cuts : List Bool) :
    toggles a (cuts ++ [b]) = (a ^^ b) := by
  induction cuts generalizing a with
  | nil => simp [toggles]
  | cons c cs ih =>
    simp only [List.cons_append, toggles, ih]
    cases a <;> cases b <;> cases c <;> decide

theorem reverseArc (a b : Bool) (cuts : List Bool) :
    toggles a (cuts ++ [b]) = toggles b (cuts.reverse ++ [a]) := by
  rw [arcParity, arcParity]
  cases a <;> cases b <;> decide
end SectionCell
