import Std

/- Two ruled patches sharing an edge trajectory P(t).
   For A = P(t) + x D(t) and B = P(s) + y E(s), put h = s-t.
   The common trajectory is a whole component of the intersection.
   Divide it out before solving for the second branch. -/
namespace RuledBranch
open Lean.Grind

abbrev V (R : Type) := R × R × R
variable {R : Type} [CommRing R]

def dot (a b : V R) : R := a.1*b.1 + a.2.1*b.2.1 + a.2.2*b.2.2
def cross (a b : V R) : V R :=
  (a.2.1*b.2.2 - a.2.2*b.2.1, a.2.2*b.1 - a.1*b.2.2, a.1*b.2.1 - a.2.1*b.1)
def mul (k : R) (a : V R) : V R := (k*a.1,k*a.2.1,k*a.2.2)
def plus (a b : V R) : V R := (a.1+b.1,a.2.1+b.2.1,a.2.2+b.2.2)
def minus (a b : V R) : V R := plus a (mul (-1) b)

theorem linear (a b n : V R) (x y : R) :
    dot (minus (mul x a) (mul y b)) n = x * dot a n - y * dot b n := by
  unfold minus plus mul dot
  grind

theorem normal (a b : V R) : dot a (cross a b) = 0 ∧ dot b (cross a b) = 0 := by
  unfold dot cross
  grind

-- The numerator of the scalar equation has the diagonal factor h.
theorem factor (a b w diff : V R) (h : R) (secant : diff = mul h w) :
    dot diff (cross a b) = h * dot w (cross a b) := by
  rw [secant]
  unfold dot mul cross
  grind

-- The same fan at t and t+h has *two* diagonal factors, even across
-- polynomial pieces. W and E are the secants of its origin and ruling.
theorem selfFactor (d e w : V R) (h : R) :
    dot (mul h w) (cross d (plus d (mul h e))) = h^2 * dot w (cross d e) := by
  unfold dot cross plus mul
  grind

-- At an exit on the moving vertex (the second fraction is zero),
-- the self-intersection is also on every neighbouring fan sharing
-- that vertex. It supplies both the anchor and the signed time gap.
theorem exitOnRail (d e v w : V R) (x h ih : R)
    (away : ih*h = 1) (exit : mul x d = mul h w) :
    dot w (cross d e) = 0 ∧ dot w (cross d v) = 0 := by
  have on (a : V R) : dot w (cross d a) = 0 := by
    have eq := factor d a w (mul x d) h exit
    have zero : dot (mul x d) (cross d a) = x * dot d (cross d a) := by
      unfold dot mul
      grind
    rw [zero, (normal d a).1] at eq
    grind
  exact ⟨on e, on v⟩

-- At fixed nonzero time separation the derivative of the incidence
-- determinant is just the relative velocity of the material points
-- projected on the common normal. Here diff = Q(s) - P(t) and
-- dv = Q'(s) - P'(t). A nonzero result gives a regular time chart.
theorem gapSlope (d e dd de diff dv : V R) (x y : R)
    (hit : diff = minus (mul x d) (mul y e)) :
    dot dv (cross d e) + dot diff (plus (cross dd e) (cross d de)) =
      dot (minus dv (minus (mul x dd) (mul y de))) (cross d e) := by
  rw [hit]
  unfold minus plus mul dot cross
  grind

-- Away from incidence use signed distance to the second line,
-- projected on the unit common normal n. At the closest pair the
-- residual is k*n. Its dot with the rate dn of the unit normal
-- vanishes. The rates of the two line fractions also cancel.
theorem distanceRate (d e n dn relative : V R) (dx dy k : R)
    (unitRate : dot n dn = 0) (first : dot d n = 0) (second : dot e n = 0) :
    dot (plus relative (minus (mul dy e) (mul dx d))) n + dot (mul k n) dn =
      dot relative n := by
  have add (a b : V R) : dot (plus a b) n = dot a n + dot b n := by
    unfold dot plus
    grind
  have scale : dot (mul k n) dn = k * dot n dn := by
    unfold dot mul
    grind
  rw [add, linear, first, second, scale, unitRate]
  grind

-- Recover both line parameters without solving a nearly singular
-- surface / surface Newton system. The residual is normal to the lines.
set_option maxHeartbeats 1000000 in
theorem resolution (a b w : V R) :
    let n := cross a b
    plus (minus (mul (dot (cross w b) n) a) (mul (dot (cross w a) n) b))
      (mul (dot w n) n) = mul (dot n n) w := by
  dsimp only [minus, plus, mul, dot, cross]
  apply Prod.ext
  · grind
  · apply Prod.ext <;> grind

-- Invertibility of the squared normal excludes parallel rulings.
-- At h = 0 both parameters return to the shared corner.
theorem reconstruct (a b w : V R) (h inv : R)
    (unit : inv * dot (cross a b) (cross a b) = 1)
    (root : dot w (cross a b) = 0) :
    let n := cross a b
    minus (mul (h*inv*dot (cross w b) n) a)
          (mul (h*inv*dot (cross w a) n) b) = mul h w := by
  have r := resolution a b w
  dsimp only at r ⊢
  rw [root] at r
  generalize dot (cross w b) (cross a b) = x at *
  generalize dot (cross w a) (cross a b) = y at *
  generalize dot (cross a b) (cross a b) = m at *
  simp only [minus, plus, mul, Prod.mk.injEq] at r ⊢
  grind

-- Exact equivalence away from the diagonal. The numerical solver
-- uses the right side, checking the reconstructed points afterwards.
theorem offDiagonal (a b w diff : V R) (h ih inv : R)
    (secant : diff = mul h w) (away : ih*h = 1)
    (unit : inv * dot (cross a b) (cross a b) = 1) :
    (∃ x y, minus (mul x a) (mul y b) = diff) ↔ dot w (cross a b) = 0 := by
  constructor
  · rintro ⟨x,y,eq⟩
    have e := factor a b w diff h secant
    rw [← eq, linear, (normal a b).1, (normal a b).2] at e
    grind
  · intro root
    rw [secant]
    exact ⟨_, _, reconstruct a b w h inv unit root⟩

-- The scalar residual has an exact distance interpretation. The
-- squared separation of the two reconstructed points times |n|²
-- equals h² times the squared residual, even before convergence.
theorem separation (a b w : V R) (h inv : R)
    (unit : inv * dot (cross a b) (cross a b) = 1) :
    let n := cross a b
    let err := minus (mul h w)
      (minus (mul (h*inv*dot (cross w b) n) a)
             (mul (h*inv*dot (cross w a) n) b))
    dot err err * dot n n = (h * dot w n)^2 := by
  have r := resolution a b w
  dsimp only at r ⊢
  generalize dot (cross w b) (cross a b) = x at *
  generalize dot (cross w a) (cross a b) = y at *
  generalize cross a b = n at *
  generalize dot w n = z at *
  have e : minus (mul h w) (minus (mul (h*inv*x) a) (mul (h*inv*y) b)) =
      mul (h*inv*z) n := by
    generalize dot n n = m at *
    simp only [minus, plus, mul, Prod.mk.injEq] at r ⊢
    grind
  rw [e]
  have scaled (k : R) : dot (mul k n) (mul k n) = k^2 * dot n n := by
    unfold dot mul
    grind
  rw [scaled]
  grind

-- On a straight ruling D, remove the tangential component of the
-- velocity. This projection commutes with affine interpolation in u.
def across (d v : V R) (inv : R) := minus v (mul (inv * dot v d) d)

theorem affineAcross (d v w : V R) (inv u : R) :
    across d (plus v (mul u (minus w v))) inv =
      plus (across d v inv) (mul u (minus (across d w inv) (across d v inv))) := by
  simp only [across, minus, plus, mul, dot, Prod.mk.injEq]
  grind

-- If a + u b vanishes and b has invertible squared length, this is
-- the only possible u. The converse requires checking the residual.
theorem pinchCandidate (a b : V R) (u inv : R)
    (unit : inv * dot b b = 1) (zero : plus a (mul u b) = (0,0,0)) :
    u = -dot a b * inv := by
  have eq : dot (plus a (mul u b)) b = dot a b + u * dot b b := by
    unfold dot plus mul
    grind
  rw [zero] at eq
  have z : dot ((0,0,0) : V R) b = 0 := by unfold dot; grind
  rw [z] at eq
  grind

-- A line meets a plane at an affine combination of its endpoints.
-- At a rim both signed distances vanish. Their common time factor
-- cancels, and the reduced distances give the limiting parameter.
theorem linePlane (a b n : V R) (u : R) :
    dot (plus (mul (1-u) a) (mul u b)) n =
      (1-u)*dot a n + u*dot b n := by
  unfold dot plus mul
  grind

theorem planeParameter (a b inv u : R) (unit : inv * (a-b) = 1) :
    (1-u)*a + u*b = 0 ↔ u = a*inv := by
  constructor
  · intro zero
    have h : a = u * (a-b) := by grind
    calc
      u = u * (inv * (a-b)) := by rw [unit]; grind
      _ = (u * (a-b)) * inv := by grind
      _ = a * inv := by rw [← h]
  · intro eq
    rw [eq]
    have : a * (inv * (a-b)) = a := by rw [unit]; grind
    grind

-- For a cut between strips c-1 and c, a crossing (i,j) is separated
-- exactly when i < c ≤ j. Moving c left to a pinch preserves *all*
-- separations iff we stay above every formerly separated left index.
theorem moveCut (crosses : Nat → Nat → Prop) (c pinch : Nat)
    (earlier : pinch ≤ c) :
    (∀ i j, crosses i j → i < c → c ≤ j → i < pinch ∧ pinch ≤ j) ↔
    (∀ i j, crosses i j → i < c → c ≤ j → i+1 ≤ pinch) := by
  constructor
  · intro h i j hx hi hj
    exact (h i j hx hi hj).1
  · intro h i j hx hi hj
    exact ⟨h i j hx hi hj, Nat.le_trans earlier hj⟩

-- After eliminating the line parameter, w is the velocity normal
-- to the ruling. A step along w and a compensating step on the line
-- solve both normal equations for the linearized closest point.
theorem eliminatedStep (d v r w : V R) (k h : R)
    (projection : w = minus v (mul k d))
    (normalD : dot w d = 0) (foot : dot r d = 0)
    (timeStep : h * dot w w = dot r w) :
    let e := minus r (mul h w)
    dot e d = 0 ∧ dot e v = 0 := by
  have residual (n : V R) : dot (minus r (mul h w)) n = dot r n - h * dot w n := by
    unfold minus plus mul dot
    grind
  have expand (e : V R) : dot e w = dot e v - k * dot e d := by
    rw [projection]
    unfold minus plus mul dot
    grind
  have ed : dot (minus r (mul h w)) d = 0 := by rw [residual, foot, normalD]; grind
  have ew : dot (minus r (mul h w)) w = 0 := by rw [residual, timeStep]; grind
  rw [expand, ed] at ew
  exact ⟨ed, by grind⟩

-- An affine ruling is determined by its ends. Between two times the
-- end displacements a,b contribute with the SAME weights at v. The
-- remaining difference (v-u) d along the first ruling drops out.
theorem ruledSecant (p d a b n : V R) (u v : R)
    (meet : plus p (mul u d) =
      plus (plus p a) (mul v (plus d (minus b a)))) :
    (1-v) * dot a (cross n d) + v * dot b (cross n d) = 0 := by
  have eq : minus (mul (u-v) d) (plus (mul (1-v) a) (mul v b)) =
      minus p p := by
    unfold minus plus mul at *
    simp only [Prod.mk.injEq] at *
    grind
  have orth : dot d (cross n d) = 0 := (normal n d).2
  have h := congrArg (fun x => dot x (cross n d)) eq
  generalize cross n d = w at *
  unfold minus plus mul dot at *
  grind

-- On a single polynomial piece use the midpoint m and squared
-- half-separation z. One Horner step on even and odd parts evaluates
-- both sides without subtraction or division by a small h.
theorem splitHorner (c m z h e o : R) (square : z = h*h) :
    c + (m+h)*(e+h*o) = (c+m*e+z*o) + h*(e+m*o) ∧
    c + (m-h)*(e-h*o) = (c+m*e+z*o) - h*(e+m*o) := by
  rw [square]
  grind

-- Restrict a proposed compact cubic to a certified leaf. The
-- blossom uses first differences to keep interval boxes small.
def polar (p q r w a b c : R) :=
  p + (a+b+c)*(q-p) + (a*b+b*c+c*a)*((r-q)-(q-p)) +
    a*b*c*(((w-r)-(r-q))-((r-q)-(q-p)))

def bezier (p q r w t : R) :=
  (1-t)^3*p + 3*t*(1-t)^2*q + 3*t^2*(1-t)*r + t^3*w

set_option maxHeartbeats 2000000 in
theorem restrictCubic (p q r w s t u : R) :
    bezier (polar p q r w s s s) (polar p q r w t s s)
      (polar p q r w t t s) (polar p q r w t t t) u =
    bezier p q r w ((1-u)*s + u*t) := by
  unfold polar bezier
  grind

-- When the residual vanishes, projecting onto one nonzero
-- component gives the same fraction as the vector reconstruction.
theorem minorRatio (a b x i : R) (projection : a = x*b) (unit : b*i = 1) :
    a*i = x := by grind

-- For two station pieces keep the split of one reference polynomial.
-- The two residuals are evaluated in their own local coordinates.
-- Only these small corrections need division by h, after leaving the
-- common pinch piece.
theorem residualPair (p q left right h ih half : R)
    (away : h*ih = 1) (two : 2*half = 1) :
    let even := p + (left+right)*half
    let oddPart := q + (right-left)*half*ih
    even - h*oddPart = (p-h*q)+left ∧
    even + h*oddPart = (p+h*q)+right := by
  dsimp only
  grind

-- After substituting m = station ± h the moving partner of
-- the fixed ruling is exactly two half-gaps away.
theorem stationEvent (s h : R) :
    (s+h)-h = s ∧ (s+h)+h = s+2*h ∧
    (s-h)+h = s ∧ (s-h)-h = s-2*h := by
  grind

-- For h²=z the two new terms in the kth coefficient of h*h
-- (k positive) each multiply the unknown by h[0].
theorem sqrtStep (h inv known z k : R)
    (unit : inv*(2*h) = 1) (coefficient : z = h*k + known + k*h) :
    k = (z-known)*inv := by
  grind

-- P(m ± h) = p ± h q and D(m ± h) = d ± h e. The fractions
-- on the two rulings are r ± h w. Their spatial midpoint has no
-- first-order term, even when the original Jacobian loses rank.
def center (p d e : V R) (r z w : R) := plus (plus p (mul r d)) (mul (z*w) e)
def odd (q d e : V R) (r w : R) := plus (plus q (mul r e)) (mul w d)

theorem splitRuling (p q d e : V R) (r w z h : R) (square : z = h*h) :
    plus (plus p (mul h q)) (mul (r+h*w) (plus d (mul h e))) =
      plus (center p d e r z w) (mul h (odd q d e r w)) := by
  rw [square]
  simp only [center, odd, plus, mul, Prod.mk.injEq]
  grind

-- The equation for the second component is regular at z = 0
-- whenever its own derivative is invertible. Equality on the
-- diagonal alone provides no evidence of a second component.
theorem dividedFold (p q d e : V R) (r w z h ih half : R)
    (square : z = h*h) (away : ih*h = 1) (two : 2*half = 1) :
    (plus (plus p (mul h q)) (mul (r+h*w) (plus d (mul h e))) =
     plus (plus p (mul (-h) q)) (mul (r+(-h)*w) (plus d (mul (-h) e)))) ↔
    odd q d e r w = (0,0,0) := by
  rw [splitRuling p q d e r w z h square,
      splitRuling p q d e r w z (-h) (by grind)]
  generalize center p d e r z w = x
  generalize odd q d e r w = y
  have coord (a b : R) : (a + h*b = a + -h*b) ↔ b = 0 := by
    constructor
    · intro eq
      have z : 2*h*b = 0 := by grind
      calc
        b = half * ih * (2*h*b) := by grind
        _ = 0 := by rw [z]; grind
    · intro eq; rw [eq]; grind
  obtain ⟨x₁, x₂, x₃⟩ := x
  obtain ⟨y₁, y₂, y₃⟩ := y
  simp only [plus, mul, Prod.mk.injEq, coord]

-- The bracket in Rust seeks just one scalar root. Its witnesses
-- recover both fractions without surface inversions.
theorem foldRoot (q d e : V R) (inv : R)
    (unit : inv * dot (cross d e) (cross d e) = 1)
    (root : dot q (cross d e) = 0) :
    let n := cross d e
    let r := inv * dot (cross q d) n
    let w := inv * dot (cross e q) n
    odd q d e r w = (0,0,0) := by
  have swap : dot (cross e q) (cross d e) = -dot (cross q e) (cross d e) := by
    unfold cross dot
    grind
  have eq := reconstruct d e q 1 inv unit root
  dsimp only at eq ⊢
  rw [swap]
  generalize dot (cross q d) (cross d e) = y at *
  generalize dot (cross q e) (cross d e) = x at *
  simp only [odd, minus, plus, mul, Prod.mk.injEq] at eq ⊢
  grind

-- A point on the rim translated by any amount along its line
-- gives exactly the same perpendicular residual.
theorem rimDistance (x p d : V R) (u : R) :
    cross (minus x (plus p (mul u d))) d = cross (minus x p) d := by
  simp only [minus, plus, mul, cross, Prod.mk.injEq]
  grind

-- A syntactic degree bound for the *one-variable* test at fixed z.
-- Products may cancel, so this need not be the least degree.
inductive Degree : Nat → (R → R) → Prop
  | const (c : R) (n : Nat) : Degree n (fun _ => c)
  | time : Degree 1 (fun x => x)
  | widen {n k f} : Degree n f → n ≤ k → Degree k f
  | add {n f g} : Degree n f → Degree n g → Degree n (fun x => f x + g x)
  | sub {n f g} : Degree n f → Degree n g → Degree n (fun x => f x - g x)
  | prod {n k f g} : Degree n f → Degree k g → Degree (n+k) (fun x => f x * g x)

-- Starting with the two leading coefficients gives a linear even
-- part and a constant odd part. Four more steps give degrees 5 and 4.
theorem splitDegree {n : Nat} {a b : R → R} (c z : R)
    (even : Degree (n+1) a) (oddPart : Degree n b) :
    Degree (n+2) (fun m => c + m*a m + z*b m) ∧
    Degree (n+1) (fun m => a m + m*b m) := by
  constructor
  · exact .add (.add (.const c _) ((Degree.time.prod even).widen (by omega)))
      (((Degree.const z 0).prod oddPart).widen (by omega))
  · exact .add even ((Degree.time.prod oddPart).widen (by omega))

def vectorDegree (n : Nat) (v : R → V R) :=
  Degree n (fun m => (v m).1) ∧ Degree n (fun m => (v m).2.1) ∧ Degree n (fun m => (v m).2.2)

theorem gapDegree {q d e : R → V R}
    (a : vectorDegree 4 q) (b : vectorDegree 5 d) (c : vectorDegree 4 e) :
    Degree 13 (fun m => dot (q m) (cross (d m) (e m))) := by
  obtain ⟨qx, qy, qz⟩ := a
  obtain ⟨dx, dy, dz⟩ := b
  obtain ⟨ex, ey, ez⟩ := c
  exact .add (.add (qx.prod ((dy.prod ez).sub (dz.prod ey)))
    (qy.prod ((dz.prod ex).sub (dx.prod ez)))) (qz.prod ((dx.prod ey).sub (dy.prod ex)))

-- The same recurrence as the six stored coefficients, here in
-- increasing order. The tail is the value before the next step.
def evaluate (t : R) : List R → R
  | [] => 0
  | c :: cs => c + t * evaluate t cs

def parts (m z : R) : List R → R × R
  | [] => (0, 0)
  | c :: cs =>
    let (a, b) := parts m z cs
    (c + m*a + z*b, a + m*b)

theorem evaluatePair (cs : List R) (m h : R) :
    let (a, b) := parts m (h*h) cs
    evaluate (m+h) cs = a + h*b ∧ evaluate (m-h) cs = a - h*b := by
  induction cs with
  | nil => simp [parts, evaluate]; grind
  | cons c cs ih =>
    simp only [parts, evaluate] at ih ⊢
    generalize parts m (h*h) cs = v at *
    obtain ⟨a,b⟩ := v
    exact ⟨by rw [ih.1]; exact (splitHorner c m (h*h) h a b rfl).1,
           by rw [ih.2]; exact (splitHorner c m (h*h) h a b rfl).2⟩

theorem quinticDegree (a b c d e f z : R) :
    Degree 5 (fun m => (parts m z [a,b,c,d,e,f]).1) ∧
    Degree 4 (fun m => (parts m z [a,b,c,d,e,f]).2) := by
  have base : Degree 1 (fun m => (parts m z [e,f]).1) ∧
      Degree 0 (fun m => (parts m z [e,f]).2) := by
    have eq (m : R) : parts m z [e,f] = (e+m*f, f) := by
      simp only [parts, Prod.mk.injEq]
      grind
    simp only [eq]
    exact ⟨.add (.const e 1) (Degree.time.prod (.const f 0)), .const f 0⟩
  have q := splitDegree d z base.1 base.2
  have t := splitDegree c z q.1 q.2
  have s := splitDegree b z t.1 t.2
  exact splitDegree a z s.1 s.2

-- An interval Newton enclosure for a scalar implicit root. The real
-- secant slope is in the derivative interval. The same equation for
-- two roots proves uniqueness when that interval excludes zero.
theorem implicitImage (m x g d i : R)
    (secant : 0 = g + d*(x-m)) (unit : i*d = 1) : x = m-i*g := by
  grind

-- Changing just the kth Taylor coefficient in the ring of jets
-- modulo t^(k+1) adds a square-zero element h (k ≥ 1). The same
-- derivative works for every such perturbation. The product case
-- is exactly the first-order convolution used in Rust's gap().
theorem lastCoefficientChange {n : Nat} {f : R → R} (poly : Degree n f) :
    ∃ df : R → R, ∀ m h, h*h = 0 → f (m+h) = f m + h*df m := by
  induction poly with
  | const c n => exact ⟨fun _ => 0, by intros; grind⟩
  | time => exact ⟨fun _ => 1, by intros; grind⟩
  | widen _ _ ih => exact ih
  | add _ _ ia ib =>
    obtain ⟨da, ha⟩ := ia
    obtain ⟨db, hb⟩ := ib
    refine ⟨fun x => da x + db x, ?_⟩
    intro m h zero
    simp only [ha m h zero, hb m h zero]
    grind
  | sub _ _ ia ib =>
    obtain ⟨da, ha⟩ := ia
    obtain ⟨db, hb⟩ := ib
    refine ⟨fun x => da x - db x, ?_⟩
    intro m h zero
    simp only [ha m h zero, hb m h zero]
    grind
  | @prod _ _ a b _ _ ia ib =>
    obtain ⟨da, ha⟩ := ia
    obtain ⟨db, hb⟩ := ib
    refine ⟨fun x => da x*b x + a x*db x, ?_⟩
    intro m h zero
    simp only [ha m h zero, hb m h zero]
    grind

-- Coefficients are derivatives divided by factorials. At any order
-- k > 0, only the highest unknown coefficient of the implicit
-- function is new. It enters with the same multiplier G_m.
theorem coefficientStep (slope inv lower high : R)
    (unit : inv*slope = 1)
    (coefficient : lower + slope*high = 0) : high = -inv*lower := by
  grind

-- For a power series quotient x = a/b, the known terms in the
-- convolution other than b_0*x_k have sum s.
theorem quotientStep (a s b i x : R) (unit : i*b = 1)
    (convolution : a = b*x + s) : x = (a-s)*i := by
  grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- A mean-value bound on dm/dh in (-1,1) orders both station
-- times. Checking the endpoint events suffices on such a span.
theorem orderedTimes (a b ma mb d : R) (before : a < b)
    (secant : mb-ma = d*(b-a)) (lo : -1 < d) (hi : d < 1) :
    mb-b < ma-a ∧ ma+a < mb+b := by
  have pos : 0 < b-a := by grind
  have := OrderedRing.mul_pos (show 0 < 1-d by grind) pos
  have := OrderedRing.mul_pos (show 0 < 1+d by grind) pos
  grind

-- One knot is shared by both one-sided fits. The spline's local
-- Bézier coordinate also identifies a point within each exact event
-- interval, even when an event is stored at a rounded knot.
theorem spanParameter (a b t : R) (ab : a ≤ b)
    (lo : 0 ≤ t) (hi : t ≤ 1) :
    a ≤ a+t*(b-a) ∧ a+t*(b-a) ≤ b := by
  have := OrderedRing.mul_le_mul_of_nonneg_left (show 0 ≤ b-a by grind) lo
  have := OrderedRing.mul_le_mul_of_nonneg_left (show 0 ≤ b-a by grind)
    (show 0 ≤ 1-t by grind)
  grind

-- A derivative control vector is a positive multiple of the
-- difference of consecutive poles. De Boor blends preserve a common
-- positive lower bound on their projections onto the endpoint chord.
theorem chordBlend (a b chord : V R) (t m : R)
    (lo : 0 ≤ t) (hi : t ≤ 1) (ha : m ≤ dot a chord) (hb : m ≤ dot b chord) :
    m ≤ dot (plus (mul (1-t) a) (mul t b)) chord := by
  have eq : dot (plus (mul (1-t) a) (mul t b)) chord =
      (1-t) * dot a chord + t * dot b chord := by
    unfold dot plus mul
    grind
  have := OrderedRing.mul_le_mul_of_nonneg_left ha (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left hb lo
  grind

-- At the closest point p of an affine velocity segment, a feasible
-- displacement h along d has nonnegative first variation. This covers
-- an interior projection (dot p d = 0) and either clamped endpoint.
theorem minimumAcross (p d : V R) (h : R) (forward : 0 ≤ h * dot p d) :
    dot p p ≤ dot (plus p (mul h d)) (plus p (mul h d)) := by
  have nonneg (x : R) : 0 ≤ x*x := by
    by_cases hx : 0 ≤ x
    · have := OrderedRing.mul_le_mul_of_nonneg_left hx hx
      grind
    · have h : 0 ≤ -x := by grind
      have := OrderedRing.mul_le_mul_of_nonneg_left h h
      grind
  have square (v : V R) : 0 ≤ dot v v := by
    unfold dot
    have := nonneg v.1
    have := nonneg v.2.1
    have := nonneg v.2.2
    grind
  have expand : dot (plus p (mul h d)) (plus p (mul h d)) =
      dot p p + 2 * (h * dot p d) + dot (mul h d) (mul h d) := by
    unfold dot plus mul
    grind
  rw [expand]
  have := square (mul h d)
  grind

-- A scalar mean-value witness per polynomial interval: the length
-- and projected velocity. Contributions add across shared endpoints.
def rise (steps : List (R × R)) : R :=
  steps.foldr (fun e acc => e.1 * e.2 + acc) 0

theorem rising (steps : List (R × R)) (nonempty : steps ≠ [])
    (positive : ∀ e ∈ steps, 0 < e.1 ∧ 0 < e.2) : 0 < rise steps := by
  induction steps with
  | nil => contradiction
  | cons e es ih =>
    have he := positive e (by simp)
    have prod := OrderedRing.mul_pos he.1 he.2
    have eq : rise (e::es) = e.1 * e.2 + rise es := rfl
    by_cases empty : es = []
    · rw [eq, empty, show rise ([] : List (R × R)) = 0 from rfl]
      grind
    · have tail := ih empty (fun f mem => positive f (by simp [mem]))
      grind

-- Nonnegative projected end displacements, at least one strict.
-- Only the zero-displacement endpoint can meet another ruling.
theorem onlyPole (a b v : R) (lo : 0 ≤ v) (hi : v ≤ 1)
    (ha : 0 ≤ a) (hb : 0 ≤ b) (strict : 0 < a ∨ 0 < b)
    (meet : (1-v)*a + v*b = 0) :
    (v = 0 ∧ a = 0) ∨ (v = 1 ∧ b = 0) := by
  have := OrderedRing.mul_le_mul_of_nonneg_left ha (show 0 ≤ 1-v by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left hb lo
  have zero : (1-v)*a = 0 ∧ v*b = 0 := by grind
  by_cases hv : v = 0
  · left; grind
  by_cases hw : v = 1
  · right; grind
  rcases strict with h | h
  · have := OrderedRing.mul_pos (show 0 < 1-v by grind) h
    grind
  · have := OrderedRing.mul_pos (show 0 < v by grind) h
    grind

-- Kept independent of the choice of projection and the number of
-- pieces. A stationary rail has no contributions, hence zero rise.
theorem orderedFan (p d a b n : V R) (u v : R)
    (lo : 0 ≤ v) (hi : v ≤ 1)
    (meet : plus p (mul u d) =
      plus (plus p a) (mul v (plus d (minus b a))))
    (as bs : List (R × R))
    (da : dot a (cross n d) = rise as)
    (db : dot b (cross n d) = rise bs)
    (pa : ∀ e ∈ as, 0 < e.1 ∧ 0 < e.2)
    (pb : ∀ e ∈ bs, 0 < e.1 ∧ 0 < e.2)
    (moving : as ≠ [] ∨ bs ≠ []) :
    (v = 0 ∧ as = []) ∨ (v = 1 ∧ bs = []) := by
  have gap := ruledSecant p d a b n u v meet
  rw [da, db] at gap
  have ha := fun h => rising as h pa
  have hb := fun h => rising bs h pb
  have nil : rise ([] : List (R × R)) = 0 := rfl
  have positive : 0 < rise as ∨ 0 < rise bs := moving.imp ha hb
  have left : 0 ≤ rise as := by by_cases h : as = [] <;> grind
  have right : 0 ≤ rise bs := by by_cases h : bs = [] <;> grind
  have := onlyPole _ _ v lo hi left right positive gap
  grind

-- The scalar Hermite remainder on [a,b] is
-- (x-a)^2 (b-x)^2 times a fourth derivative divided by 4!.
-- Its maximum factor is the fourth power of half the span.
theorem hermiteFactor (a x b : R) (l : a ≤ x) (r : x ≤ b) :
    16 * ((x-a)^2 * (b-x)^2) ≤ (b-a)^4 := by
  have nonneg : 0 ≤ (x-a)*(b-x) := by
    have := OrderedRing.mul_le_mul_of_nonneg_left
      (show 0 ≤ b-x by grind) (show 0 ≤ x-a by grind)
    grind
  have square (t : R) : 0 ≤ t*t := by
    by_cases h : 0 ≤ t
    · have := OrderedRing.mul_le_mul_of_nonneg_left h h
      grind
    · have pos : 0 ≤ -t := by grind
      have := OrderedRing.mul_le_mul_of_nonneg_left pos pos
      grind
  have gap : 4*((x-a)*(b-x)) ≤ (b-a)^2 := by
    have := square (2*x-a-b)
    grind
  have p := OrderedRing.mul_le_mul_of_nonneg_left gap
    (show 0 ≤ 4*((x-a)*(b-x)) by grind)
  have q := OrderedRing.mul_le_mul_of_nonneg_left gap
    (show 0 ≤ (b-a)^2 by have := square (b-a); grind)
  grind

-- If all four control points lie within a common coordinate error,
-- de Casteljau preserves that enclosure through all three levels.
theorem controlError (a b t e : R) (l : 0 ≤ t) (r : t ≤ 1)
    (pa : -e ≤ a ∧ a ≤ e) (pb : -e ≤ b ∧ b ≤ e) :
    -e ≤ (1-t)*a+t*b ∧ (1-t)*a+t*b ≤ e := by
  have := OrderedRing.mul_le_mul_of_nonneg_left pa.1 (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left pa.2 (show 0 ≤ 1-t by grind)
  have := OrderedRing.mul_le_mul_of_nonneg_left pb.1 l
  have := OrderedRing.mul_le_mul_of_nonneg_left pb.2 l
  grind

-- Apply to the diagonal function P'·(D×E), or its negation. The
-- derivative enclosure gives positive secants by the mean value
-- theorem. The calculus hypotheses are explicit, as in newtonBracket.
theorem simpleContact (f : R → R) (l r : R)
    (signs : f l < 0 ∧ 0 < f r)
    (ivt : f l < 0 → 0 < f r → ∃ x, l < x ∧ x < r ∧ f x = 0)
    (slope : ∀ x y, l < x → x < y → y < r →
      ∃ d, 0 < d ∧ f y - f x = d * (y - x)) :
    ∃ x, l < x ∧ x < r ∧ f x = 0 ∧
      ∀ y, l < y → y < r → f y = 0 → y = x := by
  obtain ⟨x, lx, xr, zero⟩ := ivt signs.1 signs.2
  refine ⟨x,lx,xr,zero,?_⟩
  intro y ly yr other
  have pos (s t : R) (ls : l < s) (st : s < t) (tr : t < r) : 0 < f t - f s := by
    obtain ⟨d, hd, eq⟩ := slope s t ls st tr
    rw [eq]
    exact OrderedRing.mul_pos hd (by grind)
  by_cases xy : x < y
  · have := pos x y lx xy yr
    grind
  by_cases yx : y < x
  · have := pos y x ly yx xr
    grind
  grind

-- Strict interval Newton inclusion implies a sign change. Negate
-- G for a decreasing function. dl and dr are the two secant slopes
-- from m to the boundary, enclosed by G_m by the mean value theorem.
theorem newtonBracket (f : R → R) (l m r dl dr il ir : R)
    (sl : f l = f m + dl*(l-m)) (sr : f r = f m + dr*(r-m))
    (pl : 0 < dl) (pr : 0 < dr) (ul : il*dl = 1) (ur : ir*dr = 1)
    (left : l < m-il*f m) (right : m-ir*f m < r)
    (ivt : f l < 0 → 0 < f r → ∃ x, l < x ∧ x < r ∧ f x = 0) :
    ∃ x, l < x ∧ x < r ∧ f x = 0 := by
  have lo := OrderedRing.mul_pos pl (show 0 < m-il*f m-l by grind)
  have hi := OrderedRing.mul_pos pr (show 0 < r-(m-ir*f m) by grind)
  have eqL : dl*(m-il*f m-l) = -f l := by grind
  have eqR : dr*(r-(m-ir*f m)) = f r := by grind
  rw [eqL] at lo
  rw [eqR] at hi
  apply ivt <;> grind

-- Combine the scalar Hermite remainder formula and the displacement
-- of the stored cubic from the ideal one. Scale by 16 to avoid division.
theorem cubicError (a x b f p h k M e : R)
    (l : a ≤ x) (r : x ≤ b) (pos : 0 ≤ M)
    (derivative : -M ≤ k ∧ k ≤ M)
    (remainder : f-h = k*((x-a)^2 * (b-x)^2))
    (storage : -e ≤ h-p ∧ h-p ≤ e) :
    -(16*e + M*(b-a)^4) ≤ 16*(f-p) ∧
    16*(f-p) ≤ 16*e + M*(b-a)^4 := by
  have prod : 0 ≤ (x-a)*(b-x) := by
    have := OrderedRing.mul_le_mul_of_nonneg_left
      (show 0 ≤ b-x by grind) (show 0 ≤ x-a by grind)
    grind
  have factor : 0 ≤ (x-a)^2 * (b-x)^2 := by
    have := OrderedRing.mul_le_mul_of_nonneg_left prod prod
    grind
  have := OrderedRing.mul_le_mul_of_nonneg_left (hermiteFactor a x b l r) pos
  have := OrderedRing.mul_le_mul_of_nonneg_left derivative.1 factor
  have := OrderedRing.mul_le_mul_of_nonneg_left derivative.2 factor
  grind

end RuledBranch
