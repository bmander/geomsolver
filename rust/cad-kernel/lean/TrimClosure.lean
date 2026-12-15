import Std

namespace TrimClosure

-- Two incoming ends, two outgoing ends. Number the occupied twin
-- false and the remaining exit true. Continuing straight back along
-- the same cut is forbidden. A permutation forces the other turn.
theorem junction (next : Bool → Bool) (distinct : next false ≠ next true)
    (noReturn : next false ≠ false) :
    next false = true ∧ next true = false := by
  cases h : next false <;> cases g : next true <;> simp_all

-- Count uses of a nondegenerate edge in the two orientations.
-- A closed shell uses a retained edge once each way. A deleted
-- internal edge has no uses.
def closed (p n : Nat) : Prop := (p = 0 ∧ n = 0) ∨ (p = 1 ∧ n = 1)

-- The contributions from the other cells are fixed. A single use
-- by the remaining cell has three possible states. Thus paired
-- neighbours force its omission and an unmatched neighbour forces
-- both its presence and its orientation.
theorem last (p n a b : Nat) (single : a+b ≤ 1) :
    closed (p+a) (n+b) ↔
    p ≤ 1 ∧ n ≤ 1 ∧ a = n-p ∧ b = p-n := by
  unfold closed
  omega

-- If an edge with a single excess use is repaired by removing
-- one cell while retaining the pair, that use is determined.
theorem excess (p n a b : Nat) (three : p+n = 3) (one : a+b = 1)
    (sub : a ≤ p ∧ b ≤ n) :
    closed (p-a) (n-b) ↔ p = 1+a ∧ n = 1+b := by
  unfold closed
  omega

-- Peel(F,c) deletes a cell whose edge is used only once in F.
-- Every closed subcollection of F has zero or two uses there.
-- Deleting c consequently preserves *every* possible closed subset.
-- Sets are predicates so repeated visits to a seam count separately
-- in the input degree, even when the owning cell is the same.
variable {Cell Edge : Type}

def subset (S F : Cell → Prop) := ∀ c, S c → F c

def manifold (uses : (Cell → Prop) → Edge → Nat) (S : Cell → Prop) :=
  ∀ e, uses S e = 0 ∨ uses S e = 2

-- The Rust incidence table stores a list of owners per edge, one
-- entry per half-edge, so the same cell may occur more than once.
open Classical in
noncomputable def count (F : Cell → Prop) : List Cell → Nat
  | [] => 0
  | i :: rest => (if F i then 1 else 0) + count F rest

theorem count_mono (X Y : Cell → Prop) (sub : subset X Y) (owners : List Cell) :
    count X owners ≤ count Y owners := by
  induction owners with
  | nil => simp [count]
  | cons i rest ih =>
    simp only [count]
    by_cases h : X i
    · simp [h, sub i h, ih]
    · simp [h]
      split <;> omega

theorem count_incident (X : Cell → Prop) (i : Cell) (owners : List Cell)
    (mem : i ∈ owners) (live : X i) : 0 < count X owners := by
  induction owners with
  | nil => simp at mem
  | cons j rest ih =>
    simp only [count]
    rcases List.mem_cons.mp mem with eq | tail
    · subst j
      simp [live]
      omega
    · have := ih tail
      omega

theorem peel (uses : (Cell → Prop) → Edge → Nat)
    (S F : Cell → Prop) (c : Cell) (e : Edge)
    (mono : ∀ X Y, subset X Y → uses X e ≤ uses Y e)
    (incident : S c → 0 < uses S e)
    (one : uses F e = 1) (keep : subset S F) (ok : manifold uses S) :
    subset S (fun x => F x ∧ x ≠ c) := by
  intro x hx
  refine ⟨keep x hx, ?_⟩
  intro eq
  subst x
  have := mono S F keep
  have := incident hx
  have := ok e
  omega

-- A worklist may take a free edge in any order. If the terminal
-- collection itself satisfies the counts, it is the greatest such
-- subcollection of the original selection, and is independent of order.
noncomputable def degree (owners : Edge → List Cell) (F : Cell → Prop) (e : Edge) :=
  count F (owners e)

inductive Steps (owners : Edge → List Cell) :
    (Cell → Prop) → (Cell → Prop) → Prop where
  | done (F) : Steps owners F F
  | drop (F G) (c : Cell) (e : Edge)
      (one : degree owners F e = 1)
      (incident : c ∈ owners e ∧ F c)
      (rest : Steps owners (fun x => F x ∧ x ≠ c) G) : Steps owners F G

theorem greatest (owners : Edge → List Cell)
    (F G : Cell → Prop) (steps : Steps owners F G) (ok : manifold (degree owners) G) :
    subset G F ∧ manifold (degree owners) G ∧
    ∀ S, subset S F → manifold (degree owners) S → subset S G := by
  induction steps with
  | done => exact ⟨fun _ h => h, ok, fun _ h _ => h⟩
  | drop F G c e one inc _ ih =>
    obtain ⟨sub, valid, all⟩ := ih ok
    refine ⟨fun x hx => (sub x hx).1, valid, ?_⟩
    intro S smaller closedS
    exact all S (peel (degree owners) S F c e
      (fun X Y h => count_mono X Y h (owners e))
      (count_incident S c (owners e) inc.1) one smaller closedS) closedS

theorem independent (owners : Edge → List Cell) (F G H : Cell → Prop)
    (first : Steps owners F G) (second : Steps owners F H)
    (left : manifold (degree owners) G) (right : manifold (degree owners) H) :
    G = H := by
  obtain ⟨gf, _, gtop⟩ := greatest owners F G first left
  obtain ⟨hf, _, htop⟩ := greatest owners F H second right
  funext c
  exact propext ⟨htop G gf left c, gtop H hf right c⟩

-- With two surviving uses the neighbour's orientation is forced.
-- a,b are the original half-edge directions and x,y the face flips.
theorem across (a b x y : Bool) :
    (a ^^ x) ≠ (b ^^ y) ↔ y = ((a == b) ^^ x) := by
  cases a <;> cases b <;> cases x <;> cases y <;> decide

-- Given a fixed support, every reachable cell has the same flip
-- in every valid orientation, even when there are several paths.
-- A conflicting propagated value therefore means this selection
-- admits no orientation extending the supports.
inductive Linked (adj : Cell → Cell → Bool → Bool → Prop) (root : Cell) :
    Cell → Prop where
  | here : Linked adj root root
  | next {i j a b} : Linked adj root i → adj i j a b → Linked adj root j

def oriented (adj : Cell → Cell → Bool → Bool → Prop) (flip : Cell → Bool) :=
  ∀ i j a b, adj i j a b → (a ^^ flip i) ≠ (b ^^ flip j)

theorem anchored (adj : Cell → Cell → Bool → Bool → Prop)
    (f g : Cell → Bool) (root j : Cell) (path : Linked adj root j)
    (fixed : f root = g root) (left : oriented adj f) (right : oriented adj g) :
    f j = g j := by
  induction path with
  | here => exact fixed
  | @next i j a b _ use ih =>
    rw [(across a b (f i) (f j)).mp (left i j a b use),
        (across a b (g i) (g j)).mp (right i j a b use), ih]

-- Reversing the parameter retains the same set of poses, including
-- for an asymmetric roll. Apply pointwise to membership in the tool.
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

theorem reverse (held : R → Prop) (a b : R) :
    (∃ t, a ≤ t ∧ t ≤ b ∧ held t) ↔ (∃ s, -b ≤ s ∧ s ≤ -a ∧ held (-s)) := by
  constructor
  · rintro ⟨t, lo, hi, h⟩
    exact ⟨-t, by grind, by grind, by rw [show - -t = t by grind]; exact h⟩
  · rintro ⟨s, lo, hi, h⟩
    exact ⟨-s, by grind, by grind, h⟩

theorem screw {K : Type} [CommRing K] (rate advance t : K) :
    (-rate)*(-t) = rate*t ∧ (-advance)*(-t) = advance*t := by grind

end TrimClosure
