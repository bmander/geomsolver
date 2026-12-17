import Std

/- Adsul, Machchhar & Sohoni, arXiv:1305.7351, §§5–6.
   Algebra on a regular contact jet, followed by conditional interval
   statements. Differentiability, a valid signed-distance tube, coverage
   of the candidate set and numerical error bounds are hypotheses.
   The outward normal in f has unit length. -/
namespace ContactTheta
open Lean.Grind

variable {R : Type} [CommRing R]

-- w = a Sᵤ + b Sᵥ. This derivative acts along (a,b,-1), the
-- null direction of the sweep differential (ContactDegree.pivot).
def theta (a b fu fv ft : R) := a*fu + b*fv - ft

-- The kernel uses g = area * orientation * f, where orientation = ±1.
-- At f = 0 all derivatives of the scale drop out.
theorem unnormalized (a b area orientation f fu fv ft su sv st : R)
    (unit : orientation * orientation = 1) (contact : f = 0) :
    orientation * theta a b (su*f + area*orientation*fu)
      (sv*f + area*orientation*fv) (st*f + area*orientation*ft) =
    area * theta a b fu fv ft := by
  unfold theta
  grind

-- Ordinary chain rule under a material coordinate change. No need to
-- invert the change of basis once the velocity coordinates are known.
theorem reparam (a b fu fv ft ux uy vx vy : R) :
    theta a b (ux*fu + vx*fv) (uy*fu + vy*fv) ft =
    theta (ux*a + uy*b) (vx*a + vy*b) fu fv ft := by
  unfold theta
  grind

-- At contact a time change multiplies the invariant by speed squared.
theorem retime (a b f fu fv ft speed accel : R) (contact : f = 0) :
    theta (a*speed) (b*speed) (fu*speed) (fv*speed)
      (ft*speed*speed + f*accel) = speed*speed*theta a b fu fv ft := by
  unfold theta
  grind

-- Theorem 39 in body coordinates. uu,uv,vv are normal components
-- of Sᵢⱼ. ru,rv are normal components of ω × Sᵢ. Differentiating
-- N·Sᵢ = 0 gives fu,fv below. Twice differentiating the inverse
-- trajectory and subtracting the normal acceleration of its foot
-- gives the signed-distance second derivative on the right.
theorem inverseJet (a b uu uv vv ru rv ft : R) :
    theta a b (ru - a*uu - b*uv) (rv - a*uv - b*vv) ft =
    (a*ru + b*rv - ft) - (a*a*uu + 2*a*b*uv + b*b*vv) := by
  unfold theta
  grind

-- A regular contact surface loses rank exactly where the null
-- direction is tangent to f=0. At a singular trim point tangent
-- also to the fold curve the derivative of theta vanishes there.
theorem singular (a b fu fv ft : R) :
    theta a b fu fv ft = 0 ↔ fu*a + fv*b + ft*(-1) = 0 := by
  unfold theta
  grind

-- Definition 43 using the unnormalized tangent ∇f × ∇θ of a
-- regular fold curve. The scalar triple product reduces to the
-- directional derivative of theta times a positive squared norm.
theorem singularTrim (a b fu fv ft tu tv tt : R)
    (fold : theta a b fu fv ft = 0) :
    let x := fv*tt-ft*tv
    let y := ft*tu-fu*tt
    let z := fu*tv-fv*tu
    (b*z+y)*fu + (-x-a*z)*fv + (a*y-b*x)*ft =
      (fu*fu+fv*fv+ft*ft)*theta a b tu tv tt := by
  unfold theta at *
  grind

-- §5.3. At u=2t-π let c=cos v. l*c=-1 and fᵤ=-c.
-- The sphere-to-orbit distance provides a second derivation of
-- the sign. In a frame centered at time t let x=cos(2h), y=sin(2h).
theorem orbitRate (c l : R) (velocity : l*c = -1) :
    theta l 0 (-c) 0 (2*c) = 1-2*c := by
  unfold theta
  grind

theorem orbitDistance (c s x y : R) (sphere : c*c + s*s = 1)
    (angle : x*x + y*y = 1) :
    (1-2*c-x)*(1-2*c-x) + y*y + 4*s*s - 4 = 2*(1-2*c)*(1-x) := by
  grind

-- The same translation at a sphere/cylinder join, normal −X,
-- cylinder axis Y. Put k = sin² h and y = −sin h cos h. The two
-- squared residuals have different linear coefficients in k.
theorem smoothJoin (r k y : R) (angle : y*y = k*(1-k)) :
    ((k-r)*(k-r) - r*r = k*(k-2*r)) ∧
    ((k-r)*(k-r) + y*y - r*r = k*(1-2*r)) := by
  constructor <;> grind

variable [LE R] [LT R] [Std.IsLinearOrder R] [Std.LawfulOrderLT R] [OrderedRing R]

-- Turn a cubic remainder into a uniform loss for simpleSlabs.
-- If |2λ(h) − q h²| ≤ M |h|³, the lower bound below holds with
-- k = |h|. A slab width r with M*r < inf q then suffices for
-- the quadratic part of the test.
theorem slabLoss (q M h k r distance : R)
    (bound : 0 ≤ M) (width : k ≤ r)
    (cubic : q*h*h - M*k*h*h ≤ 2*distance) :
    (q-M*r)*h*h ≤ 2*distance := by
  have delta : 0 ≤ r-k := by grind
  have sq : 0 ≤ h*h := by
    by_cases pos : 0 ≤ h
    · exact OrderedRing.mul_nonneg pos pos
    · have neg : 0 ≤ -h := by grind
      have := OrderedRing.mul_nonneg neg neg
      grind
  have := OrderedRing.mul_nonneg (OrderedRing.mul_nonneg bound delta) sq
  grind

-- A constructive, sufficient version of Theorem 33. h is the time
-- relative to the generating visit. r is the outward displacement.
-- Slabs may vary with p, e.g. only forward steps at the initial cap.
-- Uniform Taylor control is required for ALL admitted steps, not
-- only samples. The outward-ray bound supplies actual exterior points
-- even at the generating time. An input with no such tube must defer
-- to global trimming.
def exposed (allowed : R → Prop) (reach : R) (d : R → R → R) : Prop :=
  d 0 0 = 0 ∧ ∀ h, allowed h → 0 ≤ d h 0 ∧
    ∀ r, 0 < r → r ≤ reach → 0 < d h r

theorem simpleSlabs {P : Type} (rate : P → R) (radius loss reach : R)
    (posRad : 0 < radius) (posReach : 0 < reach)
    (allowed : P → R → Prop) (d : P → R → R → R)
    (origin : ∀ p, d p 0 0 = 0)
    (margin : ∀ p, loss < rate p)
    (width : ∀ p h, allowed p h → -radius ≤ h ∧ h ≤ radius)
    (tube : ∀ p h, allowed p h → -radius ≤ h → h ≤ radius → (rate p - loss)*h*h ≤ 2*d p h 0)
    (outward : ∀ p h r, allowed p h → 0 < r → r ≤ reach → d p h 0 < d p h r) :
    0 < radius ∧ 0 < reach ∧ ∀ p, exposed (allowed p) reach (d p) := by
  refine ⟨posRad, posReach, ?_⟩
  intro p
  refine ⟨origin p, ?_⟩
  intro h ok
  have nonneg : 0 ≤ d p h 0 := by
    by_cases hz : h = 0
    · rw [hz, origin]; grind
    · obtain ⟨lo, hi⟩ := width p h ok
      have sign : 0 < rate p - loss := by have := margin p; grind
      have sq : 0 < h*h := by
        by_cases pos : 0 < h
        · exact OrderedRing.mul_pos pos pos
        · have neg : 0 < -h := by grind
          have := OrderedRing.mul_pos neg neg
          grind
      have := OrderedRing.mul_pos sign sq
      have := tube p h ok lo hi
      grind
  refine ⟨nonneg, ?_⟩
  intro r hr small
  have := outward p h r ok hr small
  grind

-- Quantitative form of Proposition 42. A nonzero contact residual,
-- source uncertainty and Taylor error must all fit in the margin.
theorem hidden (q h error distance eps : R)
    (tube : 2*distance ≤ q*h*h + error)
    (margin : q*h*h + error < -2*eps) : distance < -eps := by
  grind

-- The implementation proposes h from -theta*h² = 16*eps. The
-- residual budget is conditional. It checks actual burial instead
-- of assuming a remainder bound for an arbitrary trimmed surface.
theorem predicted (q h error distance eps : R)
    (step : -q*h*h = 16*eps) (budget : error < 14*eps)
    (tube : 2*distance ≤ q*h*h + error) : distance < -eps :=
  hidden q h error distance eps tube (by grind)

-- Negative theta excludes every candidate separation radius
-- provided the upper Taylor bound holds on sufficiently short
-- admissible steps. In particular a negative contact cannot be
-- made simple by making the uniform time partition finer.
theorem noSeparation (q loss : R) (distance : R → R)
    (neg : q + loss < 0)
    (localTube : ∀ radius : R, 0 < radius →
      ∃ h, 0 < h ∧ h < radius ∧ 2*distance h ≤ (q+loss)*h*h) :
    ∀ radius : R, 0 < radius → ∃ h, 0 < h ∧ h < radius ∧ distance h < 0 := by
  intro radius pos
  obtain ⟨h, hh, hr, bound⟩ := localTube radius pos
  have sign : 0 < -(q+loss) := by grind
  have := OrderedRing.mul_pos (OrderedRing.mul_pos sign hh) hh
  exact ⟨h, hh, hr, by grind⟩

-- Necessary fold test for a collapsing pair of visits. At each
-- positive tolerance there is a second root with that Taylor accuracy
-- relative to h². This follows from a sequence of nonzero roots tending
-- to zero and a Peano remainder, supplied here as a single hypothesis.
-- This does not locate the roots or establish the converse.
theorem meetsFold (q : R) (distance : R → R)
    (visits : ∀ loss : R, 0 < loss → ∃ h, distance h = 0 ∧
      (q-loss)*h*h < 2*distance h ∧ 2*distance h < (q+loss)*h*h) :
    q = 0 := by
  by_cases pos : 0 < q
  · obtain ⟨h, root, lo, _⟩ := visits q pos
    grind
  by_cases neg : q < 0
  · obtain ⟨h, root, _, hi⟩ := visits (-q) (by grind)
    grind
  grind

-- A finite witness excludes the whole error ball around a station.
-- A Taylor approximation alone does not establish either hypothesis.
theorem witness (measured actual error radius eps : R)
    (accuracy : actual ≤ measured + error + radius)
    (confirmed : measured < -(eps + error + radius)) : actual < -eps := by
  grind

end ContactTheta

/- Finite counterpart of Ju et al. (2025), Theorem 4.1. Each list is
   the complete temporal occupancy between successive transitions
   at ONE spatial point. A section is a list of such spatial cells.
   Geometric identification of the flips and completeness are inputs. -/
namespace SweepWinding

def entries : Bool → List Bool → Nat
  | _, [] => 0
  | prev, b :: rest => (if b && !prev then 1 else 0) + entries b rest

theorem empty (visits : List Bool) :
    entries false visits = 0 ↔ true ∉ visits := by
  induction visits with
  | nil => simp [entries]
  | cons b rest ih => cases b <;> simp [entries, ih]

-- A regular crossing can fill one time cell in a common refinement
-- of two occupancy lists. Pad the time domain with false at either cap.
-- Filling an isolated cell starts a visit, filling a gap merges two,
-- and moving an endpoint changes no count. Read backwards for a removal.
def fillJump (left right : Bool) : Int :=
  if left && right then -1 else if left || right then 0 else 1

theorem fill (before after : List Bool) (prev left right : Bool) :
    (entries prev (before ++ left :: false :: right :: after) : Int) +
      fillJump left right =
    (entries prev (before ++ left :: true :: right :: after) : Int) := by
  induction before generalizing prev with
  | nil =>
    cases prev <;> cases left <;> cases right <;> simp [entries, fillJump] <;> omega
  | cons b rest ih =>
    simp only [List.cons_append, entries]
    have := ih b
    omega

-- From the exterior, accumulate the signed changes in the number of
-- occupied time intervals. Inward folds are required even when the
-- two adjacent cells have nonzero counts.
inductive Walk : List Bool → List Int → List Bool → Prop where
  | same (x) : Walk x [] x
  | add {before after z : List Bool} {l r : Bool} {ds : List Int} :
      Walk (before ++ l :: true :: r :: after) ds z →
      Walk (before ++ l :: false :: r :: after) (fillJump l r :: ds) z
  | remove {before after z : List Bool} {l r : Bool} {ds : List Int} :
      Walk (before ++ l :: false :: r :: after) ds z →
      Walk (before ++ l :: true :: r :: after) (-fillJump l r :: ds) z

theorem depth {x z : List Bool} {ds : List Int} (w : Walk x ds z) :
    (entries false x : Int) + ds.sum = (entries false z : Int) := by
  induction w with
  | same => simp
  | @add before after _ l r _ _ ih =>
    have := fill before after false l r
    rw [List.sum_cons]
    omega
  | @remove before after _ l r _ _ ih =>
    have := fill before after false l r
    rw [List.sum_cons]
    omega

theorem exterior {x z : List Bool} {ds : List Int} (outside : true ∉ x)
    (w : Walk x ds z) : ds.sum = 0 ↔ true ∉ z := by
  have := depth w
  rw [(empty x).mpr outside] at this
  simp at this
  rw [this]
  simp [empty]

end SweepWinding
