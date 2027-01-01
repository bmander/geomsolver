//! `Constraint`: a kind and its arguments, its kernel and its rows.

use super::*;

#[derive(Clone, Debug)]
pub struct Constraint {
    /// Document-stable identity, assigned by `Sketch::add` (0 until then).
    pub id: u32,
    pub kind: CKind,
    pub args: Vec<Arg>,
    /// Soft constraints (drag targets) do not count toward convergence.
    pub soft: bool,
    /// Stated by the document, or **implied by what an entity is** and then whose it is
    /// (`Origin::Intrinsic`, #831): an arc's ends at its radius, a plane's axes through its
    /// place.  An intrinsic row is a cache of its owner's `Sketch::rows_of`, made there alone and
    /// never read back as a fact.
    pub origin: crate::model::Origin,
    /// A `claim` (Solvent §9.7): stated as *expected to add no rank*.  A claim is no equation —
    /// the solve, the decomposition and the drag walk all leave it out, so it can never move the
    /// geometry or weld two figures — and the diagnosis alone judges it, against the drawing the
    /// rest of the document made: a theorem when it holds and adds no rank, `violated` when it
    /// does not hold, `consuming` when enforcing it would have taken a freedom.  It travels like
    /// any flag: through `graft`, the document and the JSON.
    pub claim: bool,
    /// The unknown this constraint's number is written in terms of, when its dimension names a
    /// free variable — see `expr::Free`.  At most one, which is why it lives here and not on the
    /// argument: one appended column, one `(m, c)` pair, one twin kernel.  Derived state, written
    /// only by `expr::evaluate`, so `Constraint::new` and every rebuild leave it empty.
    pub free: Option<Free>,
    /// The classes the statement carries (§13.2) — a dimension's callout is drawn in them over
    /// `.dimension`, and `display: none` on one leaves the callout out of the layout altogether.
    /// Presentation: nothing that solves, diagnoses or decomposes reads it, and `same_constraint`
    /// does not compare it.
    pub class: crate::vocab::Classes,
    /// Its dimension **as the statement wrote it**, where that is not the text the number is
    /// worked out from: `l1 distance(w) r2` under `w := 100` reaches the sketch as `100`,
    /// since the flattener settles a `param` to its number, and the callout draws `w`.  Set by
    /// the elaborator where the statement is the document's own text — at the root, or in a
    /// component body written in this file, whose formula over its formals is true of every
    /// instance, one that is a formal alone as the call gives it (`program::relations::written`,
    /// #143); a module's body and a block's copies draw the
    /// number.  Presentation, like `class`: nothing that solves reads it, and writing a number
    /// (`set_num`, `expr::set_dimension`) drops it.
    pub written: Option<String>,
    /// A dimension **another copy of its block already states**: `repeat n { radius(hole_r)
    /// circle hole … }` is one statement, and six holes are drawn with one callout and not six.
    /// Set by the elaborator (`program::relations::repeated`) on every copy after the first
    /// that draws the same label; the full callout layout leaves it out, and asking for it by id
    /// (editing that one) still draws it.  Presentation, like `class`.
    pub repeated: bool,
    /// A dimension **a part's own file draws** (§14.4): stated in a module with a `preview`, or
    /// reached through an instance written in one — `components.cylinder`'s bore, in the
    /// assembly that uses it.  The number is the part's, edited where the part is open, and a
    /// document drawing every dimension of every part it imports is a thicket that says nothing
    /// about the document.  A module with no drawing of its own is vocabulary (`std.shapes.Hex`,
    /// `hardware.BoltPattern`), whose dimensions are drawn where the document uses it.  So is the
    /// number of a **named set's** body, in each use of the set (§6.21, #108): `ball`'s radius is
    /// `ball`'s, and a point put on it states none.  Set by the
    /// elaborator (`program::elaborate`'s `finish`); the full callout layout leaves it out, as it
    /// does a repeated copy, and asking for it by id still draws it.  Presentation, like `class`.
    pub elsewhere: bool,
    /// **Stated as its derivative** (§6.21): this row's rate as a tangency's use moves along the
    /// set — the index of its `Sketch::duals` entry, which says what moves each column it reads.
    /// What `l tangent S` makes of each row of a set's body, at the contact on `l`.  `None` for
    /// every constraint stated as itself.  Not presentation: it picks the kernel
    /// (`kernels::dual_kernel`) and appends a tangent column per column and the line's ends to
    /// the columns, as `free` appends its column.
    pub along: Option<usize>,
    /// Its number is a **bound** (§9.6): `distance(>= d)`, `distance(<= d)`, `distance(in: (d,
    /// hi))`.  A bound is no equation — like a claim it compiles no row, so `acts()` leaves it
    /// out — and outside a set body it chooses a branch: read on the solution (`reading`), and
    /// the solve steered to the root where it holds (`solve::steer`).  Travels like `claim`.
    pub bound: Option<Bound>,
    /// Its bound is a **limit all along a declared parameter** (§9.6, #74), stated in an `over`
    /// block: it chooses no root, and the drawing's free numbers move until it holds
    /// (`solve::ranged`).  Only beside a `bound`.
    pub over: Option<Stretch>,
    /// Stated **initially** (#339 D3): `initially { … }` in a station that states a rate holds
    /// at the family's home alone — the drawn station, its initial value — and is no row of any
    /// other station, which the family integrates from there (`solid::rated`).  The drawing
    /// solves it like any row.  Travels like `claim`.
    pub initially: bool,
    /// A row of a station a chain's later leg carries (#363 S4, `Sketch::carried`): no row of
    /// the drawing, whose solve could not hold that station's frame, but one of the leg's part
    /// once its family frees it.
    pub carried: bool,
    /// The `claim { … }` block it was written in (§9.7, #460), by the block's index among the
    /// document's: a relation the claim makes of its **witnesses**, the geometry the block
    /// declares.  Always a claim as well, so it compiles no row of the drawing; the diagnosis
    /// solves the block's witnesses by the block's rows, the drawing held, and judges the block
    /// as one claim (`diagnose::witnessed`).  Travels like `claim`.
    pub witness: Option<u32>,
    /// A bound read **along a curve** (§9.6, #74): at every point of it, or at some.  `None` for
    /// a bound of the drawing's own points.  Travels like `bound`.
    pub ranged: Option<Ranged>,
}

/// **The points of a curve a bound is read at** (#74), `every q in path: q distance(<= 2mm) l`:
/// `point` an operand of the bound that is no unknown, put where the bound is read along `on`
/// (`solve::ranged`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ranged {
    pub point: EntRef,
    pub on: EntRef,
    /// whether the bound holds at every point of the curve, or at some
    pub every: bool,
}

impl Constraint {
    /// **The constraint over a renumbering** (`graft`): every entity it names through `map`, and
    /// `None` where one did not come along — a constraint comes along exactly when all its
    /// entities did, and a derivative with its dual (§6.21, `dual`).  A parameter it holds is
    /// the source's name for one, so `param` says what the copy holds instead (`owned_arg`).
    /// Every flag that is document state travels; what the copy's own sketch decides is left
    /// for it to give: its id (`Sketch::add_quiet`), its free variable (`expr::evaluate`).
    pub fn remapped(&self, map: &crate::model::Remap, param: &dyn Fn(u32) -> Arg,
                    dual: &dyn Fn(usize) -> Option<usize>) -> Option<Constraint> {
        let Constraint { id: _, kind, args, soft, origin: _, claim, free: _, class, written,
                         repeated, elsewhere, along, bound, over, initially, carried: _,
                         witness, ranged } = self;
        // an intrinsic row is its owner's, derived again where the copy lands (`derive_all`)
        debug_assert!(!self.is_intrinsic(), "an intrinsic row is derived where a copy lands");
        if self.is_intrinsic() {
            return None;
        }
        let args = args.iter().map(|a| match a {
            Arg::Ent(e) => map(*e).map(Arg::Ent),
            Arg::Param(p) => Some(param(*p)),
            other => Some(other.clone()),
        }).collect::<Option<Vec<_>>>()?;
        Some(Constraint {
            id: 0,
            kind: *kind,
            args,
            soft: *soft,
            origin: crate::model::Origin::Stated,
            claim: *claim,
            free: None,
            class: class.clone(),
            written: written.clone(),
            repeated: *repeated,
            elsewhere: *elsewhere,
            along: match along {
                Some(d) => Some(dual(*d)?),
                None => None,
            },
            bound: bound.clone(),
            over: over.clone(),
            initially: *initially,
            // as the walk has never carried `Sketch::carried`, the parameters such a row holds
            // (`solid::family::part_of` frees both on its own copy)
            carried: false,
            witness: *witness,
            ranged: match ranged {
                Some(r) => Some(Ranged { point: map(r.point)?, on: map(r.on)?, every: r.every }),
                None => None,
            },
        })
    }
}

/// `+1` and `−1` as the words a statement writes them with — the one place the two meet, read by
/// the constructor that infers a tangency's side from the geometry and by the document reader's
/// refusal of a number where a word stands (issue #48, item 4; #76).
pub fn side_word(sign: i64) -> &'static str {
    if sign < 0 {
        "right"
    } else {
        "left"
    }
}

impl Constraint {
    /// Whether it is implied by what an entity is rather than stated (`Origin::Intrinsic`).
    pub fn is_intrinsic(&self) -> bool {
        self.origin != crate::model::Origin::Stated
    }

    /// Whether this constraint *acts* on the drawing — the one predicate behind "everything that
    /// must be satisfied".  A soft one is a transient the solve may miss; a claim is a question
    /// about the drawing rather than part of it, and neither is something a consumer asking for
    /// the constraints that determine the figure wants back.
    pub fn acts(&self) -> bool {
        !self.soft && self.states_rows()
    }

    /// Whether it states rows at all: a claim (§9.7) is judged and a bound (§9.6) read, never
    /// solved for, so neither compiles one, nor does a row a chain's later leg carries (#363 S4)
    /// — the question every seam that compiles, counts or welds rows asks, where `acts` also
    /// leaves out the soft rows a drag does compile.
    pub fn states_rows(&self) -> bool {
        !self.claim && self.bound.is_none() && !self.carried
    }

    /// Whether it is a bound a solve can be steered across by carrying one point
    /// (`CKind::steers`), and not one met by moving the drawing (`moves`); a claimed one steers
    /// nothing.
    pub fn steers(&self) -> bool {
        self.bound.is_some() && !self.claim && self.ranged.is_none() && self.over.is_none()
            && self.kind.steers()
    }

    /// Whether it is a bound met by moving the drawing along what its rows leave free
    /// (`solve::ranged`): one along a curve, a limit along a parameter, or one on a size
    /// (`CKind::sizes`).
    pub fn moves(&self) -> bool {
        self.bound.is_some() && !self.claim
            && (self.ranged.is_some() || self.over.is_some() || self.kind.sizes())
    }

    /// What `reading` can come to: a magnitude's at least zero (a distance between points, a
    /// point's from a line read either side), an unsigned angle's within half a turn, a signed
    /// measure's anything.
    pub fn reading_range(&self) -> (f64, f64) {
        match self.kind {
            CKind::Angle3 => (0.0, std::f64::consts::PI),
            k if k.magnitude() && self.side().is_none() => (0.0, f64::INFINITY),
            _ => (f64::NEG_INFINITY, f64::INFINITY),
        }
    }

    /// The number the drawing reads where this constraint's stands: the one that would make its
    /// row hold now, as the statement measures it (its word's sign, `side:`, `along:`) — what a
    /// bound is checked against (§9.6).  Found along the number from the one stated by secant
    /// steps, exact in one for the kinds whose residual is affine in it (an ordinate, a distance
    /// from a line) and a few for a point–point distance's squared form.  `None` for a kind
    /// outside `CKind::boundable`.
    ///
    /// One read along a curve reads where it comes nearest to breaking, or to holding (#74).
    pub fn reading(&self, sk: &Sketch) -> Option<f64> {
        if !self.kind.boundable() {
            return None;
        }
        if self.ranged.is_some() {
            // read nowhere — a trace that does not close — it is no number, and is broken
            return Some(crate::solve::ranged::nearest(sk, self).map_or(f64::NAN, |p| p.reading));
        }
        let at = self.kind.dimension_slot()?;
        // a number reading an unknown (`distance(<= 2 * m)`, `m` free) is read at the unknown's
        // value: the row as a plain one at that number, so stepping the number moves the residual
        let plain = self.free.is_some().then(|| Constraint { free: None, ..self.clone() });
        let this = plain.as_ref().unwrap_or(self);
        let v = this.local_values(sk);
        // the unsigned angle in space is read by its cosine (`cos3 - cos θ`), which is even and
        // periodic in θ: read straight off it, never searched along it
        if self.kind == CKind::Angle3 {
            let d = self.args[at].num();
            return Some((this.residual(sk, &v)[0] + d.dcos()).clamp(-1.0, 1.0).dacos());
        }
        let mut c = this.clone();
        let mut residual = |d: f64| {
            c.args[at] = Arg::Num(d);
            c.residual(sk, &v)[0]
        };
        let d = self.args[at].num();
        let (mut d0, mut d1) = (d, d + d.abs().max(1.0));
        let (mut r0, mut r1) = (residual(d0), residual(d1));
        for _ in 0..40 {
            if r1 == r0 || r1 == 0.0 || !r1.is_finite() {
                break;
            }
            let d2 = d1 - r1 * (d1 - d0) / (r1 - r0);
            (d0, r0) = (d1, r1);
            d1 = d2;
            r1 = residual(d1);
            if (d1 - d0).abs() <= 1e-15 * d1.abs().max(1.0) {
                break;
            }
        }
        // a magnitude's row in its square holds at the number's negative too, and is found there
        // from a stated number below nothing
        Some(if self.reading_range().0 == 0.0 { d1.abs() } else { d1 })
    }

    /// A constraint of `kind` over the arguments given, **and the defaults for any the caller
    /// stopped short of**.
    ///
    /// One rule, in the one place every builder goes through: a slot appended to a type — a
    /// selector saying which side a magnitude is on (issue #48, item 4) — is a slot no existing
    /// caller knew to fill, and its default is what the type already meant without it.  A caller
    /// that gives *more* than the type has is a mistake, and still one.
    pub fn new(kind: CKind, args: Vec<Arg>) -> Constraint {
        let spec = kind.spec();
        debug_assert!(args.len() <= spec.len(), "{:?} arity", kind);
        let mut args = args;
        for i in args.len()..spec.len() {
            args.push(kind.default_arg(i));
        }
        Constraint {
            id: 0,
            kind,
            args,
            soft: false,
            origin: crate::model::Origin::Stated,
            claim: false,
            free: None,
            class: Default::default(),
            written: None,
            repeated: false,
            elsewhere: false,
            along: None,
            bound: None,
            over: None,
            initially: false,
            carried: false,
            witness: None,
            ranged: None,
        }
    }

    pub fn coincident(p: EntRef, q: EntRef) -> Constraint {
        Constraint::new(CKind::Coincident, vec![Arg::Ent(p), Arg::Ent(q)])
    }

    pub fn distance(p: EntRef, q: EntRef, d: f64) -> Constraint {
        Constraint::new(CKind::Distance, vec![Arg::Ent(p), Arg::Ent(q), Arg::Num(d)])
    }

    pub fn one_line(kind: CKind, line: EntRef) -> Constraint {
        Constraint::new(kind, vec![Arg::Ent(line)])
    }

    pub fn two_line(kind: CKind, l1: EntRef, l2: EntRef) -> Constraint {
        Constraint::new(kind, vec![Arg::Ent(l1), Arg::Ent(l2)])
    }

    pub fn point_on_circle(p: EntRef, circle: EntRef) -> Constraint {
        Constraint::new(CKind::PointOnCircle, vec![Arg::Ent(p), Arg::Ent(circle)])
    }

    pub fn radius(circle: EntRef, r: f64) -> Constraint {
        Constraint::new(CKind::Radius, vec![Arg::Ent(circle), Arg::Num(r)])
    }

    pub fn drag_target(p: EntRef, tx: f64, ty: f64, weight: f64) -> Constraint {
        let mut c = Constraint::new(
            CKind::DragTarget,
            vec![Arg::Ent(p), Arg::Num(tx), Arg::Num(ty), Arg::Num(weight)],
        );
        c.soft = true;
        c
    }

    /// The soft target of a drag of a point in space, seen by the eye at bearing `az` and
    /// elevation `el` at (`tx`, `ty`) on its picture plane.
    /// `depth` is how far along the eye's line of sight (`right × up`) the point is held, weakly.
    pub fn drag_seen(p: EntRef, tx: f64, ty: f64, weight: f64, (az, el): (f64, f64), depth: f64)
        -> Constraint {
        let mut c = Constraint::new(
            CKind::DragSeen,
            vec![Arg::Ent(p), Arg::Num(tx), Arg::Num(ty), Arg::Num(weight), Arg::Num(az),
                 Arg::Num(el), Arg::Num(depth)],
        );
        c.soft = true;
        c
    }

    /// `TangentLineCircle` as a tool states it: with `side` `None`, on the side the circle is drawn
    /// on (`on_drawn_side`), so the solver keeps it there.
    pub fn tangent_line_circle(
        sk: &Sketch,
        line: EntRef,
        circle: EntRef,
        side: Option<i64>,
    ) -> Constraint {
        let word = side.map_or(String::new(), |s| side_word(s).to_string());
        Constraint::new(CKind::TangentLineCircle, vec![Arg::Ent(line), Arg::Ent(circle),
                                                       Arg::Str(word)])
            .on_drawn_side(sk)
    }

    /// The word for the side of the line a tangency's round stands on as the drawing stands: in a
    /// plane by the page, in space looking down the round's normal.  `None` for any other kind.
    pub fn drawn_side(&self, sk: &Sketch) -> Option<&'static str> {
        use crate::space::{cross, dot, sub};
        let (line, c) = match self.kind {
            CKind::TangentLineCircle | CKind::TangentLineCircle3 => {
                (self.args[0].ent().i(), sk.round_center(self.args[1].ent()))
            }
            _ => return None,
        };
        let gap = if self.kind == CKind::TangentLineCircle {
            let (x, y) = sk.point_xy(c);
            crate::model::signed_point_to_line(sk, x, y, line)
        } else {
            let at = |p: u32| sk.world_point(p as usize);
            let (a, b) = (at(sk.lines[line].p1), at(sk.lines[line].p2));
            dot(cross(sub(b, a), sub(sk.world_point(c), a)), sk.basis(sk.plane_of(c)?).normal())
        };
        Some(side_word(if gap < 0.0 { -1 } else { 1 }))
    }

    /// A tangency that names no side said on the one it is drawn on (`drawn_side`), as a tool
    /// states it; a statement that names none stays a magnitude (`CKind::magnitude_kernel`).
    pub fn on_drawn_side(mut self, sk: &Sketch) -> Constraint {
        if self.side().is_none() {
            if let Some(w) = self.drawn_side(sk) {
                self.args[2] = Arg::Str(w.to_string());
            }
        }
        self
    }

    /// `TangentCircleCircle` with the sense read off the current geometry when `external` is
    /// `None`: whichever of |c1−c2| = r1+r2 (outside) and |c1−c2| = |r1−r2| (inside) the circles
    /// are already nearer to, so the solver keeps the arrangement the user drew.
    pub fn tangent_circle_circle(
        sk: &Sketch,
        c1: EntRef,
        c2: EntRef,
        external: Option<bool>,
    ) -> Constraint {
        let e = external.unwrap_or_else(|| {
            let (ax, ay) = sk.point_xy(sk.round_center(c1));
            let (bx, by) = sk.point_xy(sk.round_center(c2));
            let d = (ax - bx).dhypot(ay - by);
            let (r1, r2) = (sk.radius_value(c1).abs(), sk.radius_value(c2).abs());
            (d - (r1 + r2)).abs() <= (d - (r1 - r2).abs()).abs()
        });
        Constraint::new(
            CKind::TangentCircleCircle,
            vec![Arg::Ent(c1), Arg::Ent(c2), Arg::Bool(e)],
        )
    }

    /// A point on a curve, starting at the curve parameter nearest where the point already is.
    pub fn point_on_spline(sk: &Sketch, p: EntRef, spline: EntRef) -> Constraint {
        Constraint::contact(sk, CKind::PointOnSpline, Arg::Ent(p), Arg::Ent(spline))
    }

    /// A line tangent to a curve, starting where the curve already comes nearest that line.
    pub fn spline_tangent_line(sk: &Sketch, spline: EntRef, line: EntRef) -> Constraint {
        Constraint::contact(sk, CKind::SplineTangentLine, Arg::Ent(spline), Arg::Ent(line))
    }

    /// A circle that osculates a curve — the curve's own radius there — starting at the place
    /// the circle's centre is already nearest.
    pub fn spline_curvature(sk: &Sketch, spline: EntRef, circle: EntRef) -> Constraint {
        Constraint::contact(sk, CKind::SplineCurvature, Arg::Ent(spline), Arg::Ent(circle))
    }

    /// Two points as images of one point in space — the planes read off their memberships,
    /// through the same seam the document readers use (`constraints::seed_omitted`), so a Rust
    /// caller and a document are refused by one rule.
    pub fn project(sk: &Sketch, a: EntRef, b: EntRef) -> Result<Constraint, String> {
        let mut args = vec![Arg::Ent(a), Arg::Ent(b), Arg::Num(0.0), Arg::Num(0.0)];
        seed_omitted(sk, CKind::Project, &mut args, |i| i >= 2)?;
        Ok(Constraint::new(CKind::Project, args))
    }

    /// A relation in space over drawn entities: the number where the kind states one, and what
    /// the core reads off the geometry (a skew distance's side) filled in and checked through
    /// `constraints::seed_omitted`, the one rule a document and a Rust caller are refused by.  The
    /// hidden points are minted when the constraint is added.
    pub fn in_space(sk: &Sketch, kind: CKind, ents: &[EntRef], value: Option<f64>)
        -> Result<Constraint, String>
    {
        let spec = kind.spec();
        let mut ents = ents.iter();
        let mut args: Vec<Arg> = Vec::with_capacity(spec.len());
        for (i, (_, k)) in spec.iter().enumerate() {
            args.push(match k {
                k if k.is_entity() => Arg::Ent(*ents.next().ok_or("too few operands")?),
                k if k.is_dimension() => Arg::Num(value.ok_or("this relation states a number")?),
                _ => kind.default_arg(i),
            });
        }
        seed_omitted(sk, kind, &mut args, |i| kind.infers_arg(i))?;
        Ok(Constraint::new(kind, args))
    }

    /// An ordinate (`docs/ordinate-plan.md`): how far `q` stands from `p` along `t` — an axis,
    /// a line, or a plane standing for its normal.  Its form is read when it is added.
    pub fn ordinate(p: EntRef, q: EntRef, t: EntRef, d: f64) -> Constraint {
        Constraint::new(CKind::Ordinate, vec![Arg::Ent(p), Arg::Ent(q), Arg::Ent(t), Arg::Num(d)])
    }

    /// The two level along `t`: the ordinate's zero.
    pub fn level(p: EntRef, q: EntRef, t: EntRef) -> Constraint {
        Constraint::new(CKind::Level, vec![Arg::Ent(p), Arg::Ent(q), Arg::Ent(t)])
    }

    /// A two-entity curve contact whose parameter starts where the geometry puts it.
    fn contact(sk: &Sketch, kind: CKind, a: Arg, b: Arg) -> Constraint {
        let mut args = vec![a, b, Arg::Num(0.0)];
        args[2] = Arg::Num(seed_param(sk, kind, &args, 2));
        Constraint::new(kind, args)
    }

    pub fn kernel_id(&self) -> usize {
        self.kernel() as usize
    }

    /// Whether every reading of its rows is a solve or a mesh of its own: an analysis's output or an
    /// integral over a body, a free curve's energy or a contact with one, a contact with a surface
    /// marched out from its start.  What a search over many starts leaves alone.
    pub fn solves(&self, sk: &Sketch) -> bool {
        use kernels::KernelKey as Key;
        matches!(self.kernel_key(sk), Key::Interior { .. } | Key::Stationary(_))
            || self.entities().iter().any(|e| match e.kind {
                EntKind::Curve => matches!(sk.curve_defs[sk.curves[e.i()].def as usize].body,
                    crate::model::CurveBody::Extremal(_)),
                EntKind::Traced => sk.traced[e.i()].body.marched(),
                _ => false,
            })
    }

    /// Which kernel evaluates this constraint, when the sketch is at hand.
    ///
    /// The static one (`kernel_id`) for every type but those whose kernel is built from the
    /// sketch.  A curve contact's belongs to the curve's *definition* — different families read
    /// different numbers of coordinates, so they cannot share a block — a spline's length to its
    /// control-point count, and a derivative to its row's kernel.  `System` builds one kernel per
    /// key present (`system::build_kernel`) and orders its blocks by key, so the derived order
    /// keeps every static block ahead of every built one.
    pub fn kernel_key(&self, sk: &Sketch) -> kernels::KernelKey {
        use kernels::KernelKey as Key;
        // a derivative's kernel is its row's kernel's twin (§6.21)
        if self.along.is_some() {
            return Key::Dual(self.kernel_id());
        }
        if self.kind == CKind::SplineLength {
            let n = sk.splines[self.args[0].ent().i()].ctrl.len();
            return Key::SplineLength { n, free: self.free.is_some() };
        }
        // a touch compiles no row (`rows_in`), and is keyed with its curve's energy
        if matches!(self.kind, CKind::Stationary | CKind::CurveTouchesLine) {
            return Key::Stationary(self.id);
        }
        if self.kind == CKind::Least {
            return Key::Least(self.id);
        }
        // a rate's is its source's (#365)
        if let Some(src) = self.rate_source() {
            return self.rate_key(sk, src);
        }
        // an envelope contact's kernel is its block's widths' (#283)
        if let Some(c) = self.kind.envelope_contact() {
            let parts = self.envelope_parts(sk);
            let (n_par, n_const) = parts.map_or((0, 0), |p| (p.width(c), p.n_const()));
            return Key::Envelope { fk: c as u8, n_par, n_const };
        }
        if let Some(c) = self.kind.meshing_contact() {
            let parts = self.meshing_parts(sk);
            let (n_par, n_const) = parts.map_or((0, 0), |p| (p.width(sk, c.lead()), p.n_const(sk)));
            return Key::Meshing { contact: c as u8, n_par, n_const };
        }
        // a contact with a traced body, at its block's widths (#326)
        if let Some(c) = self.kind.traced_contact() {
            let t = self.traced_of().and_then(|e| sk.traced.get(e.i()));
            let (n_par, n_const) = t.map_or((0, 0), |t| {
                (c.lead() + crate::traced::PLACE + t.body.n_theta(), crate::traced::consts_of(sk, t).len())
            });
            return Key::Traced { contact: c as u8, n_par, n_const };
        }
        // a deflection, a mass or a volume driven, at its frame's or its region's widths (#510)
        if self.kind.interior() {
            let (n_par, n_const) = self.interior_parts(sk).map_or((0, 0), |(r, _)| r.widths());
            return Key::Interior { n_par, n_const };
        }
        // a flank's regularity within a blank, at its block's widths (#345) — a margin reading an
        // unknown its last column (#904)
        if self.kind == CKind::RegularWithin {
            let parts = self.regular_parts(sk);
            let free = usize::from(self.free.is_some());
            let (n_par, n_const) = parts.map_or((0, 0), |p| (p.width() + free, p.n_const()));
            return Key::Regular { n_par, n_const };
        }
        // a motion's twist read, at its block's widths (#326) — a stated roll's free variable
        // its last column (#366)
        if let Some(r) = self.motion_reading() {
            let parts = self.motion_parts(sk);
            let free = usize::from(self.free.is_some());
            let (n_par, n_const) = parts.map_or((0, 0), |p| {
                (r.lead() + p.width() + free, r.lead_consts() + p.encode().len())
            });
            return Key::Motion { reading: r as u8, n_par, n_const };
        }
        match (self.kind.family_kernel(), self.curve_of()) {
            (Some(fk), Some(e)) => Key::Family { def: sk.curves[e.i()].def as usize, fk: fk as u8 },
            _ => Key::Static(self.kernel_id()),
        }
    }

    /// A rate's kernel (#365): the one kernel every rate of a contact runs, at its word's rows
    /// and its block's widths (`contact_rate::kernel`).
    fn rate_key(&self, sk: &Sketch, src: RateSource) -> kernels::KernelKey {
        kernels::KernelKey::Rate {
            word: self.rate_word() as u8,
            form: src.form() as u8,
            n_par: self.params(sk).len(),
            n_const: self.consts(sk).len(),
        }
    }

    /// What a rate of a contact holds its frame to (#365): its word, `along` a distance's.
    pub fn rate_word(&self) -> crate::contact_rate::Word {
        use crate::contact_rate::Word;
        match (self.kind, self.args.get(5)) {
            (CKind::RateDistance, _) => Word::Along,
            (_, Some(Arg::Str(w))) => Word::of(w).unwrap_or(Word::Parallel),
            _ => Word::Parallel,
        }
    }

    /// Which of the contact's slots a rate runs over: a traced surface's second formal, `s`, is
    /// its second; every other is its first.
    pub fn rate_slot(&self) -> usize {
        let i = if self.kind == CKind::RateDistance { 5 } else { 4 };
        match self.args.get(i) {
            Some(Arg::Str(w)) if w == "s" => 1,
            _ => 0,
        }
    }

    /// What a rate of a contact reads its rate off (#365): what the contact holding its point is
    /// on.  `None` for every other kind.
    pub fn rate_source(&self) -> Option<RateSource> {
        if !matches!(self.kind, CKind::Rate | CKind::RateDistance) {
            return None;
        }
        let Some(Arg::Ent(on)) = self.args.first() else { return None };
        RateSource::of(on.kind)
    }

    /// The contact holding a rate's point on what the rate names, whose slot it runs over (#365).
    pub fn rate_contact<'s>(&self, sk: &'s Sketch) -> Option<&'s Constraint> {
        self.rate_source()?;
        let (Arg::Ent(on), Arg::Ent(at)) = (&self.args[0], &self.args[2]) else { return None };
        sk.constraints.iter().find(|c| matches!(c.holds_on(), Some((a, e, _)) if a == at.i() && e == *on))
    }

    /// The kernel itself (`kernel_key`, built where it must be).
    pub fn kernel_in(&self, sk: &Sketch) -> Kernel {
        crate::system::build_kernel(sk, self.kernel_key(sk))
    }

    /// Rows this constraint compiles to, when the sketch is at hand: `n_residuals` for every kind
    /// whose rows are a fact about it; an energy's — its curve's length stationary, one row on its
    /// first statement where nothing holds the length — and a peg's, none (`variational.rs`).
    pub fn rows_in(&self, sk: &Sketch) -> usize {
        match self.kind {
            CKind::Stationary => crate::variational::rows(sk, self.id),
            CKind::Least => crate::least::rows(sk, self.id),
            // a held point a free curve passes is its problem's, not a row of the drawing's
            CKind::PointOnCurve if sk.is_peg(self.id) => 0,
            // the foot of an axis whose place nothing says (`Sketch::rows_by` asks it of many)
            CKind::AxisFoot => sk.axis_placed(self.args[0].ent().i()) as usize,
            // a round in space whose plane the drawing lost has no columns to read
            _ if self.round_unplaced(sk) => 0,
            _ => self.n_residuals(),
        }
    }

    /// The envelope a contact with one is on (#283) — the spec's `Envelope` slot.
    pub fn envelope_of(&self) -> Option<EntRef> {
        if let Some(e) = self.rate_on(EntKind::Envelope) {
            return Some(e);
        }
        let (e, _) = self.kind.contact_on(SpecKind::Envelope)?;
        match self.args.get(e)? {
            Arg::Ent(e) if e.kind == EntKind::Envelope => Some(*e),
            _ => None,
        }
    }

    /// What a rate names, where it is of kind `kind` (#365).
    fn rate_on(&self, kind: EntKind) -> Option<EntRef> {
        self.rate_source()?;
        match self.args.first()? {
            Arg::Ent(e) if e.kind == kind => Some(*e),
            _ => None,
        }
    }

    /// The meshing a point on one is held to (#283) — the spec's `Meshing` slot, or a rate's.
    pub fn meshing_of(&self) -> Option<EntRef> {
        if let Some(e) = self.rate_on(EntKind::Meshing) {
            return Some(e);
        }
        let (e, _) = self.kind.contact_on(SpecKind::Meshing)?;
        match self.args.get(e)? {
            Arg::Ent(e) if e.kind == EntKind::Meshing => Some(*e),
            _ => None,
        }
    }

    /// What a point on a meshing reads of it (`envelope::meshing::Parts`), where the solve can
    /// read it.
    pub fn meshing_parts(&self, sk: &Sketch) -> Option<crate::envelope::meshing::Parts> {
        crate::envelope::meshing::Parts::of(sk, self.meshing_of()?.i()).ok()
    }

    /// The traced body a contact with one is on (#326) — the spec's `Traced` slot, or a rate's.
    pub fn traced_of(&self) -> Option<EntRef> {
        if let Some(e) = self.rate_on(EntKind::Traced) {
            return Some(e);
        }
        let i = self.kind.spec().iter().position(|&(_, k)| k == SpecKind::Traced)?;
        match self.args.get(i)? {
            Arg::Ent(e) if e.kind == EntKind::Traced => Some(*e),
            _ => None,
        }
    }

    /// The motion a point is carried by (#326) — the spec's `Motion` slot, or a rate's.
    pub fn motion_of(&self) -> Option<EntRef> {
        if let Some(e) = self.rate_on(EntKind::Motion) {
            return Some(e);
        }
        let i = self.kind.spec().iter().position(|&(_, k)| k == SpecKind::Motion)?;
        match self.args.get(i)? {
            Arg::Ent(e) if e.kind == EntKind::Motion => Some(*e),
            _ => None,
        }
    }

    /// What a relation reading a motion reads of it (`envelope::held::Moving`), where the solve can
    /// read it (#326) — a driven joint's law with it (#398 G).
    pub fn motion_parts(&self, sk: &Sketch) -> Option<crate::envelope::held::Moving> {
        crate::envelope::held::Moving::driven(sk, self.motion_of()?.i()).ok()
    }

    /// What a flank's regularity within a blank reads (#345, `envelope::regular::Parts`): the
    /// envelope, the tool whose face its source is and the blank, where the solve can read them.
    pub fn regular_parts(&self, sk: &Sketch) -> Option<crate::envelope::regular::Parts> {
        self.regular_reading(sk).ok()
    }

    /// `regular_parts`, or why the solve cannot read them.
    pub fn regular_reading(&self, sk: &Sketch) -> Result<crate::envelope::regular::Parts, String> {
        let ent = |i: usize, kind: EntKind| match self.args.get(i) {
            Some(Arg::Ent(e)) if e.kind == kind => Ok(e.i()),
            _ => Err(format!("a flank's regularity names {}", kind.a())),
        };
        let flank = ent(0, EntKind::Envelope)?;
        let (blank, tool) = (ent(1, EntKind::Solid)?, ent(2, EntKind::Solid)?);
        crate::envelope::regular::Parts::of(sk, flank, tool, blank)
    }

    /// **What a row over a structure reads** (#510): the one held on `Sketch::meshed` where there
    /// is one (`meshed_key`), so every compile through a solve reads one topology, else the row
    /// made where the drawing stands (`made_row`) — or why the solve cannot read it.
    pub fn interior_row(&self, sk: &Sketch) -> Result<InteriorRow, String> {
        if let Some(r) = self.meshed_key(sk).and_then(|key| sk.meshed.get(&key)) {
            return Ok(InteriorRow::Meshed(r.clone()));
        }
        self.made_row(sk)
    }

    /// `interior_row` made where the drawing stands, whatever mesh the sketch holds: what
    /// elaboration holds — a deflection's (`deflection_made`) or a mass's or a volume's
    /// (`measure_made`), a filled body's deflection at its coarsest level (`bodies::COARSEST`).
    pub fn made_row(&self, sk: &Sketch) -> Result<InteriorRow, String> {
        self.made_row_at(sk, crate::bodies::COARSEST)
    }

    /// **The row a sketch holds** (`Sketch::meshed`): `made_row_at` over the bodies built where the
    /// drawing stands (`Sketch::unremembered`), so it is made of the drawing's parameters alone.
    pub fn held_row(&self, sk: &Sketch, coarser: f64) -> Result<InteriorRow, String> {
        self.made_row_at(&sk.unremembered(), coarser)
    }

    /// `made_row`, a filled body's mesh `coarser` times a reading's size (#567):
    /// what `Sketch::remesh` makes again at the level the row it holds was made at, and
    /// `Sketch::refine` at the next finer.  Any other row's mesh is at a reading's own size.
    pub fn made_row_at(&self, sk: &Sketch, coarser: f64) -> Result<InteriorRow, String> {
        match self.kind {
            CKind::Deflection => self.deflection_made(sk, coarser),
            CKind::Integral => crate::measured::row(sk, self.measured(sk)?.0),
            _ => Err("it reads no structure".into()),
        }
    }

    /// **What a deflection driven reads** (#510 S1, S2, S3): the frame its point is a joint of
    /// (`beams::Row`), or else the region read in its plane its point is in (`prisms::Row`), or
    /// else the solid read in three dimensions it is a point of (`bodies::row`, a `prisms::Row`
    /// over the face's mesh stacked), under its scenario — or why the solve cannot read it.
    fn deflection_made(&self, sk: &Sketch, coarser: f64) -> Result<InteriorRow, String> {
        let (sc, at, along) = self.frame_read(sk)?;
        let of = crate::model::Applied::Ent(EntRef::point(at));
        if crate::beams::of_frame(sk, sc, &of) {
            return crate::beams::Row::of(sk, sc, at, along).map(InteriorRow::Frame);
        }
        if crate::prisms::of_region(sk, sc, &of) {
            return crate::prisms::Row::of(sk, sc, at, along)
                .map(|r| InteriorRow::Meshed(r.into()));
        }
        if crate::bodies::of_body(sk, sc, &of) {
            return crate::bodies::row(sk, sc, at, along, coarser)
                .map(|r| InteriorRow::Meshed(r.into()));
        }
        crate::beams::Row::of(sk, sc, at, along).map(InteriorRow::Frame)
    }

    /// **The unknowns an equation driven reads** (§6.25), each bound to a column the solve
    /// moves: its sides' last columns.  None for any other row.
    pub fn integral_unknowns(&self, sk: &Sketch) -> Vec<u32> {
        match (self.kind, self.measured(sk)) {
            (CKind::Integral, Ok((_, m))) => crate::measured::unknown_columns(sk, m),
            _ => Vec::new(),
        }
    }

    /// What an equation driven names: the drawing's statement of it, and its index.
    fn measured<'s>(&self, sk: &'s Sketch) -> Result<(usize, &'s crate::model::Measured), String> {
        let Some(Arg::Int(k)) = self.args.first() else {
            return Err("a measure driven names what the drawing states of it".into());
        };
        usize::try_from(*k).ok().and_then(|k| Some((k, sk.measured.get(k)?)))
            .ok_or_else(|| "it names no equation the drawing states".into())
    }

    /// The unknowns a frame's sections are read over, without its structure (#510 S1); a region's
    /// point is no joint, so it reads none.  A mass's or a volume's, those its members' areas are
    /// read over (`beams::measured_unknowns`); a prism's, none.
    pub fn frame_unknowns(&self, sk: &Sketch) -> Result<Vec<String>, String> {
        if self.kind != CKind::Deflection {
            // an equation's: what its beams' sections read, and the unknowns its sides read
            // (§6.25)
            let m = self.measured(sk)?.1;
            let mut out = Vec::new();
            for i in &m.integrals {
                if let crate::model::Domain::Of(of) = &i.over {
                    out.extend(crate::beams::measured_unknowns(sk, of)?);
                }
            }
            for n in &m.unknowns {
                if !out.contains(n) {
                    out.push(n.clone());
                }
            }
            return Ok(out);
        }
        let (sc, at, _) = self.frame_read(sk)?;
        crate::beams::row_unknowns(sk, sc, at)
    }

    /// **Where a row's mesh is held** (`Sketch::meshed`): a deflection's by its scenario's index,
    /// its point and its direction, a mass's or a volume's by its statement's index on
    /// `Sketch::measured`.  `None` for any other row, and one naming nothing the drawing holds.
    pub fn meshed_key(&self, sk: &Sketch) -> Option<MeshedKey> {
        match self.kind {
            CKind::Deflection => {
                let (_, at, along) = self.frame_read(sk).ok()?;
                let Some(Arg::Int(k)) = self.args.get(2) else { return None };
                Some(MeshedKey::Deflection { scenario: usize::try_from(*k).ok()?, at, along })
            }
            CKind::Integral => Some(MeshedKey::Measure(self.measured(sk).ok()?.0)),
            _ => None,
        }
    }

    /// What a deflection driven names: its scenario, its point and its direction.
    fn frame_read<'s>(&self, sk: &'s Sketch)
        -> Result<(&'s crate::model::Scenario, usize, EntRef), String>
    {
        let (Some(Arg::Ent(at)), Some(Arg::Ent(along)), Some(Arg::Int(k))) =
            (self.args.first(), self.args.get(1), self.args.get(2))
        else {
            return Err("a deflection driven names a point, a direction and a scenario".into());
        };
        let sc = usize::try_from(*k).ok().and_then(|k| sk.scenarios.get(k))
            .ok_or("it is read under no scenario the drawing holds")?;
        if at.kind != EntKind::Point || at.i() >= sk.points.len() {
            return Err("a deflection driven is of a point".into());
        }
        Ok((sc, at.i(), *along))
    }

    /// `interior_row` and the columns it reads — a frame's every joint's lift, then every
    /// unknown its sections are read over, where the solve can read them all (the lifts minted and
    /// the unknowns bound); a region's points' numbers and radii.  A mass's or a volume's alike.
    pub fn interior_parts(&self, sk: &Sketch) -> Option<(InteriorRow, Vec<u32>)> {
        let row = match self.interior_row(sk).ok()? {
            InteriorRow::Meshed(r) => {
                let cols = r.columns.clone();
                return Some((InteriorRow::Meshed(r), cols));
            }
            InteriorRow::Frame(r) => r,
        };
        let mut cols = Vec::with_capacity(3 * row.points.len() + row.unknowns.len());
        for &p in &row.points {
            cols.extend(sk.lifted_cols(p)?);
        }
        for n in &row.unknowns {
            let q = *sk.free_vars.get(n)?;
            if sk.params[q as usize].fixed {
                return None;
            }
            cols.push(q);
        }
        Some((InteriorRow::Frame(row), cols))
    }

    /// What a contact reads of its envelope (`envelope::held::Parts`), where the solve can read it.
    pub fn envelope_parts(&self, sk: &Sketch) -> Option<crate::envelope::held::Parts> {
        crate::envelope::held::Parts::of(sk, self.envelope_of()?.i()).ok()
    }

    /// The curve a per-definition kernel is over — the spec's `Curve` slot, wherever it stands,
    /// or a rate's.
    pub fn curve_of(&self) -> Option<EntRef> {
        if let Some(e) = self.rate_on(EntKind::Curve) {
            return Some(e);
        }
        let (e, _) = self.kind.contact_on(SpecKind::Curve)?;
        Some(self.args[e].ent())
    }

    /// Which kernel evaluates this constraint: its type's, or the free-variable twin when the
    /// number it states is an unknown rather than a constant.
    pub(crate) fn kernel(&self) -> K {
        let free = self.free.is_some();
        // an ordinate is read by the kernel its operands give it (`OrdinateForm`), and its zero
        // by the same at no distance — but along a view's own axis by the line kernel that
        // levels a pair of points
        if let Some(form) = self.form() {
            use OrdinateForm as F;
            return match (self.kind, form, free) {
                (CKind::Level, F::PageU, _) => K::Vertical,
                (CKind::Level, F::PageV, _) => K::Horizontal,
                (_, F::CoordU | F::CoordV, false) => K::Radius,
                (_, F::CoordU | F::CoordV, true) => K::RadiusFree,
                (_, F::PageU, false) => K::OrdinateU,
                (_, F::PageU, true) => K::OrdinateUFree,
                (_, F::PageV, false) => K::OrdinateV,
                (_, F::PageV, true) => K::OrdinateVFree,
                (_, F::InView, false) => K::OrdinateLine,
                (_, F::InView, true) => K::OrdinateLineFree,
                (_, F::Space, false) => K::OrdinateSpace,
                (_, F::Space, true) => K::OrdinateSpaceFree,
                (_, F::FrameU, false) => K::OrdinateFrameU,
                (_, F::FrameU, true) => K::OrdinateFrameUFree,
                (_, F::FrameV, false) => K::OrdinateFrameV,
                (_, F::FrameV, true) => K::OrdinateFrameVFree,
                (_, F::FrameN, false) => K::OrdinateFrameN,
                (_, F::FrameN, true) => K::OrdinateFrameNFree,
            };
        }
        if self.side().is_some() {
            match self.kind {
                // a perpendicular that says which way is a directed angle of a quarter turn: one
                // root, and a gradient where the two lines start as one, which the square's dot
                // has not (#497); a parallel that says which way the second runs is one at no
                // turn or a half (#535)
                CKind::Perpendicular | CKind::Parallel => return K::Angle,
                // in space the turn onto it, whose only root is the one said (#535)
                CKind::Parallel3 => return K::Parallel3Sensed,
                CKind::AxisCoincident => return K::AxisCoincidentSensed,
                CKind::LineOnAxis => return K::LineOnAxisSensed,
                _ => {}
            }
        } else if let Some(k) = self.kind.magnitude_kernel(free) {
            // a side left unsaid is the magnitude form: both sides are solutions, and where the
            // solve lands among them is the seed's business (§9.2)
            return k;
        }
        match free {
            true => self.kind.free_kernel().expect("a dimension has a free kernel"),
            false => self.kind.kernel(),
        }
    }

    /// The number a *cluster* has to place this dimension at: what it states, signed.
    ///
    /// The cluster vocabulary is signed where the language is not: a PL edge places a point at
    /// `n·p − c = v`, so it needs to know which side of the line to put it on.  Where the
    /// statement pins a side, that is the answer; where it does not, both sides are solutions and
    /// the one the drawing is *on* is the answer, because a plan moves a figure that already
    /// satisfies its constraints rather than choosing among their solutions (§9.2).  Every other
    /// type states its own number and reads it straight.
    pub fn signed_gap(&self, sk: &Sketch) -> f64 {
        let d = self.dimensions().first().map_or(0.0, |&(i, _, _)| self.args[i].num());
        // a side with no number to sign — which way a direction runs (#535) — signs nothing
        if self.kind.side_slot().is_none() || self.dimensions().is_empty() {
            return d;
        }
        if let Some(s) = self.side() {
            return s * d;
        }
        // the same reading each kernel takes: a point against its line, and for a pair of lines
        // the second's first endpoint against the first
        let (p, line) = match self.kind {
            CKind::PointLineDistance => (self.args[0].ent().i(), self.args[1].ent().i()),
            _ => (sk.lines[self.args[1].ent().i()].p1 as usize, self.args[0].ent().i()),
        };
        let (px, py) = sk.point_xy(p);
        let now = crate::model::signed_point_to_line(sk, px, py, line);
        if now < 0.0 {
            -d
        } else {
            d
        }
    }

    /// An ordinate's form (`OrdinateForm`), or `None` for every other kind.
    pub fn form(&self) -> Option<OrdinateForm> {
        let i = self.kind.form_slot()?;
        Some(match self.args.get(i) {
            Some(Arg::Int(f)) => OrdinateForm::from_int(*f),
            _ => OrdinateForm::Space,
        })
    }

    /// Whether this statement reads its points where they stand in space — a relation in space,
    /// or an ordinate whose form is one — so `Sketch::add` mints their lifts.
    pub fn reads_space(&self) -> bool {
        self.kind.spatial() || self.form().is_some_and(|f| f.in_space())
            || self.rate_source().is_some_and(|s| !s.planar())
    }

    /// Which way a quarter turn or the second pair of an equal angle goes: `sense: cw` is −1, and
    /// with no sense written it turns the way the language counts, counter-clockwise (§9.4).
    pub fn sense(&self) -> f64 {
        self.side().unwrap_or(1.0)
    }

    /// Which side the statement named, as the sign the signed kernel wants: `None` where it named
    /// none, and where the type has no side to name.
    pub fn side(&self) -> Option<f64> {
        let (i, table) = self.kind.side_words()?;
        let Arg::Str(w) = &self.args[i] else { return None };
        table.iter().find(|(n, _)| n == w).map(|(_, s)| *s)
    }

    /// Whether a carried point's roll is **stated** (#366, `at: τ`): its slot holds the text the
    /// statement wrote, worked out as a dimension is, not an unknown of the relation's own (`t ==
    /// τ`, a number there the seed of one).
    pub fn stated_roll(&self) -> bool {
        self.kind.roll_slot().is_some_and(|i| matches!(self.args.get(i), Some(Arg::Expr(_))))
    }

    /// What argument `i` is read as: its slot's kind, but an angle for a carried point's roll
    /// stated (#366), which stands in the slot of the unknown it is not.
    pub fn arg_kind(&self, i: usize) -> SpecKind {
        match self.kind.roll_slot() == Some(i) && self.stated_roll() {
            true => SpecKind::Angle,
            false => self.kind.spec()[i].1,
        }
    }

    /// What a relation reading a motion's pose reads (#326, #366): a point carried to a roll it
    /// owns, or to one it states, in space or where the plane its point is drawn in sees it.
    pub fn motion_reading(&self) -> Option<crate::envelope::screw::Reading> {
        use crate::envelope::screw::Reading;
        Some(match self.kind {
            CKind::CarriedPoint if self.stated_roll() => Reading::At,
            CKind::CarriedPoint => Reading::Carried,
            CKind::CarriedPointIn => Reading::AtIn,
            _ => return None,
        })
    }

    pub fn n_residuals(&self) -> usize {
        // a rate's: one row where it is held square, or of a curve in its view; two along a line
        // in space (#365)
        if let Some(src) = self.rate_source() {
            return self.rate_word().rows(src.planar());
        }
        // a curve's kernel belongs to its definition, so its row count is a fact about the kind
        match self.kind.family_kernel() {
            Some(fk) => fk.n_res(),
            None if self.kind == CKind::SplineLength => 1,
            // its curve's, which only the sketch can say: `rows_in`
            None if matches!(self.kind, CKind::Stationary | CKind::Least) => 0,
            // its curve's problem's: never a row of the drawing's
            None if self.kind == CKind::CurveTouchesLine => 0,
            None => match self.kind.envelope_contact() {
                // an envelope contact's: a fact about the contact it states (#283)
                Some(c) => c.rows(),
                None if self.kind.meshing_contact().is_some() => {
                    self.kind.meshing_contact().map_or(0, |c| c.rows())
                }
                None if self.kind.traced_contact().is_some() => {
                    self.kind.traced_contact().map_or(0, |c| c.rows())
                }
                None if self.kind.reads_motion() => {
                    self.motion_reading().map_or(0, |r| r.rows())
                }
                // a flank's least area factor (#345)
                None if self.kind == CKind::RegularWithin => 1,
                // a frame's deflection (#510 S1), a mass or a volume
                None if self.kind.interior() => 1,
                None => kernels::kernel(self.kernel()).n_res,
            },
        }
    }

    pub fn spec(&self) -> Spec {
        self.kind.spec()
    }

    pub fn type_name(&self) -> &'static str {
        self.kind.name()
    }

    /// Entities this constraint references directly, in spec order.
    pub fn entities(&self) -> Vec<EntRef> {
        self.kind
            .spec()
            .iter()
            .zip(&self.args)
            .filter(|((_, k), _)| k.is_entity())
            .map(|(_, a)| a.ent())
            .collect()
    }

    /// A rate at a point already on its curve (#251, #365): the slot holding its place, the point
    /// and what it is on — the contact holding that point there owns the place (`Sketch::add`),
    /// and the rate shares its first unknown.
    pub fn tangent_at(&self) -> Option<(&'static [usize], usize, EntRef)> {
        let slots: &'static [usize] = match self.kind {
            // a rate's slot is the contact's first unknown, the one it runs over (#365)
            CKind::Rate => &[3],
            CKind::RateDistance => &[4],
            // a place bounded is the contact's it is stated beside (#109)
            CKind::CurvePlace => {
                let [Arg::Ent(at), Arg::Ent(on), ..] = &self.args[..] else { return None };
                return Some((&[2], at.i(), *on));
            }
            _ => return None,
        };
        match (&self.args[0], &self.args[2]) {
            (Arg::Ent(on), Arg::Ent(at)) => Some((slots, at.i(), *on)),
            _ => None,
        }
    }

    /// Of a contact's place `held`, the unknowns this statement's slots read (`tangent_at`), in
    /// their order: a rate's from the first, a bounded place's its `t`, which on an envelope in
    /// space, whose place is `[u, v, t]`, is the last (#109).
    pub fn reads_place<'a>(&self, held: &'a [u32]) -> &'a [u32] {
        let envelope = self.kind == CKind::CurvePlace && self.args[1].ent().kind == EntKind::Envelope;
        &held[if envelope { 2 } else { 0 }.min(held.len())..]
    }

    /// A contact holding a point on a spline, a curve, an envelope or a meshing — the point, what
    /// it is on and its place, once allocated: what a tangent at that point reads its place from
    /// (#251).
    pub fn holds_on(&self) -> Option<(usize, EntRef, Vec<u32>)> {
        if !self.states_rows() {
            return None;
        }
        match (self.kind, &self.args[..]) {
            (CKind::PointOnSpline | CKind::PointOnCurve, [Arg::Ent(at), Arg::Ent(on), Arg::Param(p), ..]) => {
                Some((at.i(), *on, vec![*p]))
            }
            (CKind::PointOnEnvelope, [Arg::Ent(at), Arg::Ent(on), Arg::Param(u), Arg::Param(v), Arg::Param(t)]) => {
                Some((at.i(), *on, vec![*u, *v, *t]))
            }
            (CKind::PointOnMeshing, [Arg::Ent(at), Arg::Ent(on), place @ ..]) => {
                let place: Option<Vec<u32>> = place.iter().map(|a| match a {
                    Arg::Param(p) => Some(*p),
                    _ => None,
                }).collect();
                Some((at.i(), *on, place?))
            }
            (CKind::PointOnTraced, [Arg::Ent(at), Arg::Ent(on), Arg::Param(u), Arg::Param(s)]) => {
                Some((at.i(), *on, vec![*u, *s]))
            }
            // and a point a motion carries, its roll (#365)
            (CKind::CarriedPoint, [Arg::Ent(at), _, Arg::Ent(on), Arg::Param(t)]) => {
                Some((at.i(), *on, vec![*t]))
            }
            _ => None,
        }
    }

    /// `holds_on`, and a point held from any view to the surface a curve is extruded into
    /// (`CKind::PointOnExtrusion`), whose place a bound reads and no tangent does (#109).
    pub fn placed_on(&self) -> Option<(usize, EntRef, Vec<u32>)> {
        match (self.kind, &self.args[..]) {
            (CKind::PointOnExtrusion, [Arg::Ent(at), Arg::Ent(on), Arg::Param(p), ..])
                if self.states_rows() => Some((at.i(), *on, vec![*p])),
            _ => self.holds_on(),
        }
    }

    /// Whether this constraint owns the Param `p` — `aux_params` asked of one index, building
    /// nothing.
    pub fn owns(&self, p: u32) -> bool {
        let spec = self.kind.spec();
        spec.iter().zip(&self.args).any(|((_, k), a)| k.is_param() && *a == Arg::Param(p))
    }

    /// The Params this constraint owns — empty until `Sketch::add` has allocated them.
    pub fn aux_params(&self) -> Vec<u32> {
        self.kind
            .param_slots()
            .iter()
            .filter_map(|&(i, _)| match self.args[i] {
                Arg::Param(p) => Some(p),
                _ => None,
            })
            .collect()
    }

    /// The (index, name, kind) of this constraint's dimension values.
    /// Every dimension slot, by index, name and kind — a kind has at most one
    /// (`CKind::dimension_slot`).
    pub fn dimensions(&self) -> Vec<(usize, &'static str, SpecKind)> {
        self.kind
            .spec()
            .iter()
            .enumerate()
            .filter(|(_, (_, k))| k.is_dimension())
            .map(|(i, (n, k))| (i, *n, *k))
            .collect()
    }

    pub fn arg_index(&self, name: &str) -> Option<usize> {
        self.kind.spec().iter().position(|(n, _)| *n == name)
    }

    pub fn get_num(&self, name: &str) -> Option<f64> {
        self.arg_index(name).map(|i| self.args[i].num())
    }

    /// Set a numeric-ish argument by name — a dimension, a flag, a count.  `false` if there is no
    /// such argument or it is not one a number can express, rather than overwriting a string
    /// argument with `NaN`.  A dimension written as an expression becomes this plain number:
    /// whoever sets a number means the number, not the formula it replaces.
    ///
    /// This is the write on the constraint alone, and dropping an expression is a change to the
    /// *document*: the unknown it read is retired only when nothing else reads it.
    /// `Sketch::set_constraint_num` is the path that settles that, and is what a caller holding a
    /// sketch should use; this one is for a constraint that has no document behind it yet, or an
    /// argument no expression can reach (a soft drag target's own number).
    pub fn set_num(&mut self, name: &str, v: f64) -> bool {
        let Some(i) = self.arg_index(name) else { return false };
        self.args[i] = match self.args[i] {
            Arg::Int(_) => Arg::Int(v as i64),
            Arg::Bool(_) => Arg::Bool(v != 0.0),
            Arg::Num(_) | Arg::Expr(_) => Arg::Num(v),
            _ => return false,
        };
        // no expression left to read a name, so no unknown to be written in terms of: a binding
        // that outlived its text would have this constraint compiled against a column it no
        // longer has anything to say about
        self.free = None;
        self.written = None;
        true
    }

    /// The expression text behind a dimension argument, if it was written as one.
    pub fn expr_text(&self, name: &str) -> Option<&str> {
        match self.arg_index(name).map(|i| &self.args[i]) {
            Some(Arg::Expr(e)) => Some(&e.text),
            _ => None,
        }
    }

    /// Set a string argument by name (an arc tangency's end).  `false` if there is no such
    /// argument or it is not a string.
    pub fn set_str(&mut self, name: &str, v: &str) -> bool {
        let Some(i) = self.arg_index(name) else { return false };
        if !matches!(self.args[i], Arg::Str(_)) {
            return false;
        }
        self.args[i] = Arg::Str(v.to_string());
        true
    }

    /// Move a drag target's target point.  No other kind has one, and several are shorter than
    /// three arguments, so the kind is checked rather than the write being attempted blind.
    pub fn set_target(&mut self, tx: f64, ty: f64) -> bool {
        if !matches!(self.kind, CKind::DragTarget | CKind::DragSeen) {
            return false;
        }
        self.args[1] = Arg::Num(tx);
        self.args[2] = Arg::Num(ty);
        true
    }

    pub fn local_values(&self, sk: &Sketch) -> Vec<f64> {
        self.params(sk).iter().map(|&i| sk.params[i as usize].value).collect()
    }

    /// Current residual norm — convenience for reporting and tests.
    pub fn error(&self, sk: &Sketch) -> f64 {
        let v = self.local_values(sk);
        let (r, _) = self.eval(sk, &v);
        crate::linalg::norm(&r)
    }

    pub fn residual(&self, sk: &Sketch, v: &[f64]) -> Vec<f64> {
        // the residual alone: a finite difference asks for it once a column, and a Jacobian can
        // cost many residuals (a path of contact's, #345)
        let k = self.kernel_in(sk);
        let mut r = vec![0.0; k.n_res];
        (k.res)(1, v, &self.consts(sk), &mut r);
        r
    }

    /// n_res x n_par, row-major.
    pub fn jacobian(&self, sk: &Sketch, v: &[f64]) -> Vec<f64> {
        self.eval(sk, v).1
    }

    /// The residual and Jacobian at `v`, by the kernel this row runs: its own, or its
    /// derivative's (§6.21).
    fn eval(&self, sk: &Sketch, v: &[f64]) -> (Vec<f64>, Vec<f64>) {
        kernels::eval_with(&self.kernel_in(sk), v, &self.consts(sk))
    }
}

/// **What a deflection driven reads** (#510 S1, S2, S3): a frame's row, or a mesh's — a
/// region's, or a solid's stacked over its face's — each the interior's kernel at its own widths.
/// A mass or a volume driven reads one too, measuring its structure (`interior::Reads`).
#[derive(Clone, Debug, PartialEq)]
pub enum InteriorRow {
    Frame(crate::beams::Row),
    Meshed(std::sync::Arc<crate::prisms::Row>),
}

impl InteriorRow {
    /// Its constants, stating `stated`: a deflection's `[J₀]`; nothing for an equation's.
    pub fn consts(&self, stated: &[f64]) -> Vec<f64> {
        match self {
            InteriorRow::Frame(r) => r.structure.consts(stated, &r.drive),
            InteriorRow::Meshed(r) => r.structure.consts(stated, &r.drive),
        }
    }

    /// Its widths, `(n_par, n_const)` — its unknowns' columns last (§6.25).
    pub fn widths(&self) -> (usize, usize) {
        match self {
            InteriorRow::Frame(r) => r.structure.widths(&r.drive),
            InteriorRow::Meshed(r) => r.structure.widths(&r.drive),
        }
    }

    /// Whether its structure gives a displacement where the drawing stands, or why not.
    pub fn check(&self) -> Result<(), String> {
        match self {
            InteriorRow::Frame(r) => r.check(),
            InteriorRow::Meshed(r) => r.check(),
        }
    }

    /// The points whose lifts it reads: a frame's joints; none of a region's or a solid's, whose
    /// points are read in their face's plane.
    pub fn lifted(&self) -> Vec<usize> {
        match self {
            InteriorRow::Frame(r) => r.points.clone(),
            InteriorRow::Meshed(_) => Vec::new(),
        }
    }
}

// Object file schema.
crate::record!(Constraint { id, kind, args, soft, origin, claim, free, class, written, repeated, elsewhere,
    along, bound, over, initially, carried, witness, ranged });
crate::record!(Ranged { point, on, every });
