import Std

/- Transfer of regular clipped visits between two line projections.
   The second search must cover all visits at the reprojected point.
   Existence of a source branch and both enclosure contracts are inputs. -/
namespace ViewTransfer
open Lean.Grind
variable {R : Type} [CommRing R]

-- D is dot(d,d), b is dot(d,o), h is depth. No normalization.
theorem lift (p o d t D b h inv : R) (line : p = o + t*d)
    (depth : h = b + t*D) (nz : D*inv = 1) :
    p = o + d*((h-b)*inv) := by
  rw [line,depth]
  grind

-- Choose the target origin on a coordinate plane k=c. Its projected
-- residual vanishes on the very same point of the moving source.
theorem project (pi pk di dk c inv : R) (nz : dk*inv = 1) :
    let t := (pk-c)*inv
    let oi := pi-di*t
    pk = c + dk*t ∧ pi = oi + di*t ∧ dk*(pi-oi) = di*(pk-c) := by
  dsimp
  grind

-- The third row (a,b,c) is the derivative of the independent contact
-- equation. The three spatial columns are U,V,W. The projected
-- determinant is the pivot times d dotted with the fixed normal
-- a(V × W) + b(W × U) + c(U × V). This also covers fixed parameters.
theorem area (a b c dx dy dz ux uy uz vx vy vz wx wy wz : R) :
    let x := fun u z => dz*u-dx*z
    let y := fun v z => dz*v-dy*z
    let det := a*(x vx vz*y wy wz - x wx wz*y vy vz)
             + b*(x wx wz*y uy uz - x ux uz*y wy wz)
             + c*(x ux uz*y vy vz - x vx vz*y uy uz)
    let dotCross := fun i j k l m n =>
      dx*(j*n-k*m)+dy*(k*l-i*n)+dz*(i*m-j*l)
    det = dz * (a*dotCross vx vy vz wx wy wz +
                 b*dotCross wx wy wz ux uy uz +
                 c*dotCross ux uy uz vx vy vz) := by
  dsimp
  grind

-- A unique surviving candidate suffices only if target selection
-- covers all the source preimages on the common patch. The candidate
-- must be identified per preimage, even on one repeated generator.
theorem identify {P X I : Type} (source : P → X) (target : I → P → X)
    (possible : I → Prop)
    (covered : ∀ p, ∃ i, target i p = source p)
    (overlap : ∀ i p, target i p = source p → possible i)
    (j : I) (sole : ∀ i, possible i → i = j) :
    ∀ p, target j p = source p := by
  intro p
  obtain ⟨i,h⟩ := covered p
  rw [← sole i (overlap i p h)]
  exact h

-- The canonical side counts are independent of ray direction. A
-- reversal exchanges before and after but leaves exposure unchanged.
def sides (positive : Bool) (a b : Nat) := if positive then (a,b) else (b,a)
def exposed (a b : Nat) : Prop := (a = 0 ∧ 0 < b) ∨ (b = 0 ∧ 0 < a)
theorem agreement (p q : Bool) (a b u v : Nat)
    (same : sides p a b = sides q u v) :
    (if p == q then a = u ∧ b = v else a = v ∧ b = u) ∧
    (exposed a b ↔ exposed u v) := by
  cases p <;> cases q <;> simp [sides, exposed] at * <;> grind

-- Work pointwise on a target rectangle. A strict depth comparison
-- places the entire support to one side, even if its multiplicity
-- and signs are unknown. Touching bounds have no such implication.
theorem separated {D : Type} [LE D] [LT D]
    [Trans (@LE.le D _) (@LT.lt D _) (@LT.lt D _)]
    [Trans (@LT.lt D _) (@LE.le D _) (@LT.lt D _)] (x lo hi y a b : D)
    (hx : lo ≤ x ∧ x ≤ hi) (hy : a ≤ y ∧ y ≤ b) :
    (hi < a → x < y) ∧ (b < lo → y < x) := by
  exact ⟨fun h => trans (trans hx.2 h) hy.1, fun h => trans (trans hy.2 h) hx.1⟩

-- Signed crossings from either exterior. The two lists describe the
-- actual visits on one line. Their internal orders can vary with the
-- origin. Only one of the two lists needs a complete enumeration.
def fromLeft (xs : List Int) (step : Int) := (xs.sum, xs.sum + step)
def fromRight (ys : List Int) (step : Int) := (-ys.sum - step, -ys.sum)

private theorem permSum {xs ys : List Int} (h : xs.Perm ys) : xs.sum = ys.sum := by
  induction h with
  | nil => rfl
  | cons _ _ ih => simp [ih]
  | swap a b t => simp [Int.add_left_comm]
  | trans _ _ a b => exact a.trans b

theorem localScan (left right seen : List Int) (step : Int)
    (balance : left.sum + step + right.sum = 0) :
    (seen.Perm left → fromLeft seen step = (left.sum, -right.sum)) ∧
    (seen.Perm right → fromRight seen step = (left.sum, -right.sum)) := by
  constructor
  · intro h
    simp only [fromLeft, permSum h, Prod.mk.injEq]
    exact ⟨trivial, by omega⟩
  · intro h
    simp only [fromRight, permSum h, Prod.mk.injEq]
    exact ⟨by omega, trivial⟩


-- A sector contributes the signed jumps of its incident sheets, in
-- order. At a tied seam supply the group's net jump once. Retain
-- both counts and the identity of every exposed sheet.
variable {I : Type}
def visible (start : Int) : List (I × Int) → List (I × Int × Int)
  | [] => []
  | (i, w)::xs =>
    let rest := visible (start+w) xs
    if (start == 0) != (start+w == 0) then (i, start, start+w)::rest else rest

def net (xs : List (I × Int)) := (xs.map Prod.snd).sum

private theorem appendVisible (xs ys : List (I × Int)) (n : Int) :
    visible n (xs ++ ys) = visible n xs ++ visible (n + net xs) ys := by
  induction xs generalizing n with
  | nil => simp [visible, net]
  | cons x xs ih =>
    obtain ⟨i,w⟩ := x
    simp only [List.cons_append, visible, ih, net, List.map_cons, List.sum_cons, Int.add_assoc]
    split <;> simp

-- A buried switch, birth/death or order exchange can be passed in
-- either sector if the two blocks are hidden and their totals agree.
-- The net contribution to the suffix need not be zero.
theorem buried (pre a b post : List (I × Int)) (n : Int)
    (ha : visible (n + net pre) a = [])
    (hb : visible (n + net pre) b = [])
    (same : net a = net b) :
    visible n (pre ++ (a ++ post)) = visible n (pre ++ (b ++ post)) := by
  rw [appendVisible, appendVisible a, appendVisible pre, appendVisible b, ha, hb, same]

-- At each point of a common wall, one root lies inside the other's
-- uniqueness box in the same chart. Both solve the same source
-- equations. The two target visits then agree at the projected point
-- even when the outer target rectangles have different boundaries.
theorem wall {X Y : Type} (solve inside : X → Prop)
    (a b : X) (project : X → Y) (u v : Y → X)
    (root : solve a) (contained : inside a)
    (unique : ∀ x, solve x → inside x → x = b)
    (left : u (project a) = a) (right : v (project b) = b) :
    a = b ∧ u (project a) = v (project a) := by
  have h := unique a root contained
  exact ⟨h, by rw [left, h, right]⟩
end ViewTransfer
