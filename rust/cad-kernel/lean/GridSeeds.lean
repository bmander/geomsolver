import Std

/- Necessary conditions for a grid segment to supply a seed to a face
   intersection. The argument uses boxes of whole spans, so the image
   of the segment may curve away from the chord of its endpoints. -/
namespace GridSeeds
open Lean.Grind

variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

structure Span (R : Type) where
  lo : R
  hi : R

def Inside (s : Span R) (x : R) := s.lo ≤ x ∧ x ≤ s.hi

/-- Evaluating a grid line on a clamped net sends each parameter
    between its two ticks into the interval between their images. -/
def clamp [DecidableLE R] (s : Span R) (t : R) :=
  if t ≤ s.lo then s.lo else if s.hi ≤ t then s.hi else t

theorem clamped_between [DecidableLE R] {s : Span R} {a b x : R}
    (ordered : s.lo ≤ s.hi) (h : a ≤ x ∧ x ≤ b) :
    clamp s a ≤ clamp s x ∧ clamp s x ≤ clamp s b := by
  unfold clamp
  grind

/-- The two partition points in a sorted list of n + 1 ticks. A tick on
    either boundary belongs to the closed span, including repeated ticks. -/
structure Cuts (t : Nat → R) (n : Nat) (s : Span R) where
  l : Nat
  h : Nat
  left : ∀ i, i ≤ n → (l ≤ i ↔ s.lo ≤ t i)
  right : ∀ i, i ≤ n → (i < h ↔ t i ≤ s.hi)

abbrev Point (R : Type) := Fin 3 → R
abbrev Box (R : Type) := Fin 3 → Span R

def Contains (b : Box R) (p : Point R) := ∀ k, Inside (b k) (p k)

def Overlap (a b : Box R) (pad : R) :=
  ∀ k, (a k).lo - pad ≤ (b k).hi ∧ (b k).lo ≤ (a k).hi + pad

theorem padded {a b : Box R} {p q : Point R} {pad : R}
    (hp : Contains a p) (hq : Contains b q)
    (near : ∀ k, p k - q k ≤ pad ∧ q k - p k ≤ pad) : Overlap a b pad := by
  intro k
  have ha := hp k
  have hb := hq k
  have hn := near k
  unfold Inside at ha hb
  grind

/-- Orient either way along the grid. Vary t on segment i and hold w
    fixed at tick j. The parameter and spatial tests used by seed_segments
    must keep the segment, even when a span lies strictly between ticks. -/
theorem keep {n i j : Nat} {u v : Span R} {t w : Nat → R}
    (along : Cuts t n u) (fixed : Cuts w n v) (hi : i < n) (hj : j ≤ n)
    {x : R} (between : t i ≤ x ∧ x ≤ t (i+1)) (hu : Inside u x)
    (hv : Inside v (w j)) {a b shared : Box R} {p q : Point R} {pad : R}
    (hp : Contains a p) (hq : Contains b q) (hs : Contains shared p)
    (near : ∀ k, p k - q k ≤ pad ∧ q k - p k ≤ pad) :
    Overlap a shared 0 ∧ Overlap a b pad ∧
    fixed.l ≤ j ∧ j < fixed.h ∧ along.l - 1 ≤ i ∧ i < min along.h n := by
  have low := (along.left (i+1) hi).mpr (Std.le_trans hu.1 between.2)
  have high := (along.right i (by omega)).mpr (Std.le_trans between.1 hu.2)
  exact ⟨padded hp hs (by intro k; grind), padded hp hq near,
    (fixed.left j hj).mpr hv.1, (fixed.right j hj).mpr hv.2, by omega, by omega⟩

end GridSeeds
