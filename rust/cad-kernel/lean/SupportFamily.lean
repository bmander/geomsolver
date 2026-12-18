import Std

/- A chart crosses only artificial cuts. For each origin tile,
   contraction keeps EVERY root of the same parameter box. Strict
   inclusion supplies existence and uniqueness in the contraction.
   The contracted boxes can differ even at a shared wall. -/
namespace SupportFamily
open Lean.Grind

-- Each equation gives a mean-value row at a root. Premultiply
-- by any fixed row, and isolate one coordinate if its coefficient
-- has an inverse. Use a zero third row for two unknowns.
theorem isolateRow {R : Type} [CommRing R]
    (x y z u v w a b c d e f g h i p q r inv : R)
    (eq1 : u + a*x + b*y + c*z = 0)
    (eq2 : v + d*x + e*y + f*z = 0)
    (eq3 : w + g*x + h*y + i*z = 0)
    (unit : inv*(p*a+q*d+r*g) = 1) :
    x = inv*(-(p*u+q*v+r*w) - (p*b+q*e+r*h)*y - (p*c+q*f+r*i)*z) := by
  grind

variable {O X I : Type} (root : O → X → Prop) (box : X → Prop)

-- Contract repeatedly, keeping the same completeness obligation.
theorem contract (o : O) (current image next : X → Prop)
    (covered : ∀ x, root o x → box x → current x)
    (enclosed : ∀ x, root o x → current x → image x)
    (kept : ∀ x, current x → image x → next x) :
    ∀ x, root o x → box x → next x :=
  fun x h b => kept x (covered x h b) (enclosed x h (covered x h b))

-- A unique child root accounts for all roots in the original box.
theorem localRoot (o : O) (current : X → Prop) (y : X)
    (covered : ∀ x, root o x → box x → current x)
    (nested : ∀ x, current x → box x)
    (live : root o y ∧ current y)
    (sole : ∀ x, root o x → current x → x = y) :
    (root o y ∧ box y) ∧ ∀ x, root o x → box x → x = y :=
  ⟨⟨live.1,nested y live.2⟩,fun x h b => sole x h (covered x h b)⟩

-- The child witnesses glue pointwise by uniqueness on the common
-- box. The hull need only enclose their images, not isolate a root.
theorem family (tile : I → O → Prop) (point : I → O → X) (hull : X → Prop)
    (cover : ∀ o, ∃ i, tile i o)
    (localCert : ∀ i o, tile i o →
      (root o (point i o) ∧ box (point i o)) ∧
      ∀ x, root o x → box x → x = point i o)
    (enclosed : ∀ i o, tile i o → hull (point i o)) :
    ∀ o, ∃ y, root o y ∧ box y ∧ hull y ∧
      (∀ x, root o x → box x → x = y) ∧ ∀ j, tile j o → point j o = y := by
  intro o
  obtain ⟨i,h⟩ := cover o
  obtain ⟨⟨r,b⟩,uniq⟩ := localCert i o h
  refine ⟨point i o,r,b,enclosed i o h,uniq,?_⟩
  intro j hj
  exact ((localCert j o hj).2 _ r b).symm

end SupportFamily
