import Std

/- Derivative enclosures for local continuation. Scalars below are
   coordinates or fixed linear projections (e.g. a row of P). As in
   Continuation.lean we use ordered rings and clear the divisions. -/
namespace DerivativeBounds
open Lean.Grind
variable {R : Type} [CommRing R] [LE R] [LT R] [Std.IsLinearOrder R]
  [Std.LawfulOrderLT R] [OrderedRing R]

def Between (l h x : R) := l ≤ x ∧ x ≤ h

-- De Boor and blossom restriction use repeated convex blends. This
-- closure allows any depth, in either direction of a tensor product.
inductive Hull (poles : R → Prop) : R → Prop where
  | pole {x} : poles x → Hull poles x
  | mix {x y t} : Hull poles x → Hull poles y → Between 0 1 t →
      Hull poles ((1-t)*x+t*y)

theorem hull {l h x : R} {poles : R → Prop}
    (enclosed : ∀ z, poles z → Between l h z) (a : Hull poles x) :
    Between l h x := by
  induction a with
  | pole hp => exact enclosed _ hp
  | @mix x y t _ _ ht hx hy =>
    unfold Between at *
    have p : 0 ≤ 1-t := by grind
    have := OrderedRing.mul_le_mul_of_nonneg_left hx.1 p
    have := OrderedRing.mul_le_mul_of_nonneg_left hx.2 p
    have := OrderedRing.mul_le_mul_of_nonneg_left hy.1 ht.1
    have := OrderedRing.mul_le_mul_of_nonneg_left hy.2 ht.1
    grind

-- One induction step of Cox–de Boor differentiation on an open span.
-- A side is a lower basis N on a knot interval of width w. u is the
-- distance from its outer end, a,b the next lower bases divided by
-- their knot widths (b is shared by the two sides). Orient inward,
-- so the right side has opposite derivative. At degree one the lower
-- basis is constant. An empty side and its shared term contribute zero.
def Side (p w u a b n dn scaled rate : R) : Prop :=
  (w = 0 ∧ b = 0 ∧ scaled = 0 ∧ rate = 0) ∨
  (0 < w ∧ w*scaled = n ∧ w*rate = n+u*dn ∧
    ((p = 1 ∧ dn = 0) ∨ (n = u*a+(w-u)*b ∧ dn = (p-1)*(a-b))))

theorem side_rate {p w u a b n dn scaled rate : R}
    (e : Side p w u a b n dn scaled rate) : rate = p*scaled-(p-1)*b := by
  rcases e with ⟨_,_,_,_⟩ | ⟨hw,hs,hr,rec⟩
  · grind
  · have eq : w*(rate-(p*scaled-(p-1)*b)) = 0 := by
      rcases rec with h | h <;> grind
    by_cases h : rate < p*scaled-(p-1)*b
    · have := OrderedRing.mul_pos hw (show 0 < p*scaled-(p-1)*b-rate by grind)
      grind
    · by_cases h2 : p*scaled-(p-1)*b < rate
      · have := OrderedRing.mul_pos hw (show 0 < rate-(p*scaled-(p-1)*b) by grind)
        grind
      · grind

theorem basis_rate {p wl wr u v a b c l dl r dr left right f g : R}
    (lo : Side p wl u a b l dl left f)
    (hi : Side p wr v c b r dr right g) :
    f-g = p*left-p*right := by
  rw [side_rate lo,side_rate hi]
  grind

-- On a nonempty knot span the basis derivative is the difference
-- of consecutive scaled degree-(p-1) basis weights. An edge joins the
-- current pole to its successor and carries one such weight.
structure Edge (R : Type) where
  next : R
  weight : R
  scale : R

def mass : List (Edge R) → R
  | [] => 0
  | e::es => e.weight + mass es

-- left is the previous scaled weight, zero at the first pole.
def derivative (pole left : R) : List (Edge R) → R
  | [] => pole*left
  | e::es => pole*(left-e.weight*e.scale) + derivative e.next (e.weight*e.scale) es

def differences (pole : R) : List (Edge R) → R
  | [] => 0
  | e::es => e.weight*(e.scale*(e.next-pole)) + differences e.next es

omit [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R] in
theorem telescope (pole left : R) (es : List (Edge R)) :
    derivative pole left es = pole*left + differences pole es := by
  induction es generalizing pole left with
  | nil => simp only [derivative,differences]; grind
  | cons e es ih =>
    rw [derivative,differences,ih]
    grind

-- scale = degree / (knot[i+degree+1] - knot[i+1]).
-- Zero-width terms have zero weight and are omitted algebraically.
def Bounded (degree l h pole : R) : List (Edge R) → Prop
  | [] => True
  | e::es =>
    0 ≤ e.weight ∧ (e.weight = 0 ∨ ∃ width : R, 0 < width ∧ width*e.scale = degree ∧
      Between (width*l) (width*h) (degree*(e.next-pole))) ∧
    Bounded degree l h e.next es

theorem divide {l h x d : R} (pos : 0 < d) (b : Between (d*l) (d*h) (d*x)) :
    Between l h x := by
  unfold Between at *
  constructor
  · apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos pos (show 0 < l-x by grind)
    grind
  · apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos pos (show 0 < x-h by grind)
    grind

theorem weighted {degree l h pole : R} {es : List (Edge R)}
    (b : Bounded degree l h pole es) :
    Between (mass es*l) (mass es*h) (differences pole es) := by
  induction es generalizing pole with
  | nil => simp only [Between,mass,differences]; grind
  | cons e es ih =>
    obtain ⟨w,edge,rest⟩ := b
    have tail := ih rest
    rw [mass,differences]
    unfold Between at tail ⊢
    rcases edge with empty | ⟨d,pos,ratio,bd⟩
    · rw [empty]; grind
    · rw [← ratio,show d*e.scale*(e.next-pole) = d*(e.scale*(e.next-pole)) by grind] at bd
      have range := divide pos bd
      have := OrderedRing.mul_le_mul_of_nonneg_left range.1 w
      have := OrderedRing.mul_le_mul_of_nonneg_left range.2 w
      grind

-- Apply to each active row of a control net. The transverse blends
-- (including restriction to a smaller cell) preserve the same bounds.
theorem net {degree l h x : R}
    (rows : Hull (fun z => ∃ pole es, Bounded degree l h pole es ∧
      mass es = 1 ∧ derivative pole 0 es = z) x) : Between l h x := by
  apply hull _ rows
  rintro z ⟨pole,es,hb,unit,eq⟩
  have b := weighted hb
  rw [unit] at b
  rw [telescope] at eq
  unfold Between at *
  grind

-- Direct secants on a restricted Bézier span. No derivative or
-- mean-value hypothesis is needed here. Only indices i through i+n
-- are read, and s,t are in the span's unit coordinates.
def bezier (p : Nat → R) (s : R) : Nat → Nat → R
  | 0, i => p i
  | n+1, i => (1-s)*bezier p s n i + s*bezier p s n (i+1)

theorem blend {l h x y t : R} (hx : Between l h x) (hy : Between l h y)
    (ht : Between 0 1 t) : Between l h ((1-t)*x+t*y) :=
  hull (poles := Between l h) (fun _ h => h) (.mix (.pole hx) (.pole hy) ht)

theorem edge_hull {p : Nat → R} {s l h : R} (unit : Between 0 1 s) (n i : Nat)
    (bounds : ∀ j, i ≤ j → j ≤ i+n → Between l h (p (j+1)-p j)) :
    Between l h (bezier p s n (i+1) - bezier p s n i) := by
  induction n generalizing i with
  | zero => exact bounds i (by omega) (by omega)
  | succ n ih =>
    have h0 := ih i (fun j hj hk => bounds j hj (by omega))
    have h1 := ih (i+1) (fun j hj hk => bounds j (by omega) (by omega))
    have both := blend h0 h1 unit
    rw [bezier,bezier]
    unfold Between at both ⊢
    grind

attribute [local instance] Semiring.natCast

theorem bezier_secant {p : Nat → R} {s t l h : R}
    (hs : Between 0 1 s) (ht : Between 0 1 t) (order : s ≤ t) (n i : Nat)
    (bounds : ∀ j, i ≤ j → j < i+n → Between l h (p (j+1)-p j)) :
    Between ((t-s)*(n:R)*l) ((t-s)*(n:R)*h) (bezier p t n i - bezier p s n i) := by
  induction n generalizing i with
  | zero => simp only [Between,bezier]; grind
  | succ n ih =>
    have h0 := ih i (fun j hj hk => bounds j hj (by omega))
    have h1 := ih (i+1) (fun j hj hk => bounds j (by omega) (by omega))
    have both := blend h0 h1 ht
    have diff := edge_hull (p:=p) (l:=l) (h:=h) hs n i
      (fun j hj hk => bounds j hj (by omega))
    have := OrderedRing.mul_le_mul_of_nonneg_left diff.1 (show 0 ≤ t-s by grind)
    have := OrderedRing.mul_le_mul_of_nonneg_left diff.2 (show 0 ≤ t-s by grind)
    rw [bezier,bezier]
    unfold Between at both ⊢
    grind

-- Positive homogeneous weights. For A = W X the derivative solves
-- W X' = A' - X W'. This applies after recentering the poles too.
theorem rational (w dw x dx da l h : R) (pos : 0 < w) (jet : da = dw*x+w*dx)
    (bd : Between (w*l) (w*h) (da-x*dw)) : Between l h dx := by
  apply divide pos
  rw [show w*dx = da-x*dw by grind]
  exact bd

-- x,y rotate with a unit sine/cosine pair. Enclose the projected
-- velocity by the length of its two harmonic coefficients.
theorem harmonic (a b s c m : R) (unit : s*s+c*c = 1)
    (pos : 0 ≤ m) (size : a*a+b*b ≤ m*m) :
    Between (-m) m (a*c+b*s) := by
  have := OrderedRing.sq_nonneg (a:=a*s-b*c)
  have := congrArg (fun t => (a*a+b*b)*t) unit
  unfold Between
  constructor
  · apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos (show 0 < -(a*c+b*s)-m by grind)
      (show 0 < -(a*c+b*s)+m by grind)
    grind
  · apply Classical.byContradiction
    intro bad
    have := OrderedRing.mul_pos (show 0 < a*c+b*s-m by grind)
      (show 0 < a*c+b*s+m by grind)
    grind

-- Screw sweep of a profile (x,y,z) at unit angular rate and axial
-- lead k per radian. The rate of its projection on (a,b,d) is
-- a*(-x*s-y*c)+b*(x*c-y*s)+d*k. The profile parameter rate uses
-- the rotated profile tangent instead. A torus has y=0 and k=0.
theorem turn (x y a b d k s c m : R) (unit : s*s+c*c = 1)
    (pos : 0 ≤ m) (size : (a*a+b*b)*(x*x+y*y) ≤ m*m) :
    Between (d*k-m) (d*k+m) (a*(-x*s-y*c)+b*(x*c-y*s)+d*k) := by
  have := harmonic (b*x-a*y) (-a*x-b*y) s c m unit pos (by grind)
  unfold Between at *
  grind

theorem profile (dx dy dz a b d s c m : R) (unit : s*s+c*c = 1)
    (pos : 0 ≤ m) (size : (a*a+b*b)*(dx*dx+dy*dy) ≤ m*m) :
    Between (d*dz-m) (d*dz+m) (a*(dx*c-dy*s)+b*(dx*s+dy*c)+d*dz) := by
  have := harmonic (a*dx+b*dy) (b*dx-a*dy) s c m unit pos (by grind)
  unfold Between at *
  grind

-- Squared-norm bounds for the two cross products forming n_j.
-- Apply cross_size to (S_θj,S_t) and (S_θ,S_tj), then normal_size
-- to their sum. All bounds can vary from box to box.
theorem cross_size (a b c x y z u v : R)
    (left : a*a+b*b+c*c ≤ u) (right : x*x+y*y+z*z ≤ v) :
    (b*z-c*y)*(b*z-c*y) + (c*x-a*z)*(c*x-a*z) + (a*y-b*x)*(a*y-b*x) ≤ u*v := by
  have := OrderedRing.sq_nonneg (a:=x)
  have := OrderedRing.sq_nonneg (a:=y)
  have := OrderedRing.sq_nonneg (a:=z)
  have := OrderedRing.sq_nonneg (a:=a)
  have := OrderedRing.sq_nonneg (a:=b)
  have := OrderedRing.sq_nonneg (a:=c)
  have := OrderedRing.mul_le_mul_of_nonneg_right left (show 0 ≤ x*x+y*y+z*z by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left right (show 0 ≤ u by grind)
  have := OrderedRing.sq_nonneg (a:=a*x+b*y+c*z)
  grind

theorem normal_size (a b c x y z u v m : R)
    (left : a*a+b*b+c*c ≤ u) (right : x*x+y*y+z*z ≤ v) (budget : 2*(u+v) ≤ m*m) :
    (a+x)*(a+x)+(b+y)*(b+y)+(c+z)*(c+z) ≤ m*m := by
  have := OrderedRing.sq_nonneg (a:=a-x)
  have := OrderedRing.sq_nonneg (a:=b-y)
  have := OrderedRing.sq_nonneg (a:=c-z)
  grind

-- The regular offset chart in swept/tube.rs. Write n = S_θ × S_t,
-- N = n / area. For either parameter, dn is a sum of two crosses
-- of spine derivatives. Removing the projection on N can only
-- decrease its norm. Use one coordinate at a time by permutation.
theorem projected (a b c x y z m : R)
    (unit : a*a+b*b+c*c = 1) (size : x*x+y*y+z*z ≤ m*m) :
    (x-a*(a*x+b*y+c*z))*(x-a*(a*x+b*y+c*z)) ≤ m*m := by
  let t := a*x+b*y+c*z
  have := congrArg (fun r => r*t*t) unit
  have := OrderedRing.sq_nonneg (a:=y-b*t)
  have := OrderedRing.sq_nonneg (a:=z-c*t)
  have := OrderedRing.sq_nonneg (a:=t)
  unfold t at *
  grind

-- If |dn| ≤ area_min * rate then |dN| ≤ rate. The area floor is
-- essential, this conclusion does not apply to a pinch.
theorem tube (a b c x y z area floor rate dn ds l h k pad : R)
    (unit : a*a+b*b+c*c = 1) (regular : 0 < floor) (lower : floor ≤ area)
    (size : x*x+y*y+z*z ≤ (floor*rate)*(floor*rate)) (pos : 0 ≤ rate)
    (normal : area*dn = x-a*(a*x+b*y+c*z))
    (spine : Between l h ds) (radius : Between (-pad) pad (k*rate)) :
    Between (l-pad) (h+pad) (ds+k*dn) := by
  have sq := projected a b c x y z (floor*rate) unit size
  rw [← normal] at sq
  have := OrderedRing.mul_le_mul_of_nonneg_right lower pos
  have := OrderedRing.mul_nonneg (show 0 ≤ floor by grind) pos
  have bound : Between (area*(-rate)) (area*rate) (area*dn) := by
    unfold Between
    constructor
    · apply Classical.byContradiction
      intro bad
      have := OrderedRing.mul_pos (show 0 < -area*dn-floor*rate by grind)
        (show 0 < -area*dn+floor*rate by grind)
      grind
    · apply Classical.byContradiction
      intro bad
      have := OrderedRing.mul_pos (show 0 < area*dn-floor*rate by grind)
        (show 0 < area*dn+floor*rate by grind)
      grind
  have dr := divide (show 0 < area by grind) bound
  unfold Between at *
  by_cases sign : 0 ≤ k
  · have := OrderedRing.mul_le_mul_of_nonneg_left dr.1 sign
    have := OrderedRing.mul_le_mul_of_nonneg_left dr.2 sign
    grind
  · have := OrderedRing.mul_le_mul_of_nonneg_left dr.1 (show 0 ≤ -k by grind)
    have := OrderedRing.mul_le_mul_of_nonneg_left dr.2 (show 0 ≤ -k by grind)
    grind

end DerivativeBounds
