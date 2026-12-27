//! Compiled curve definitions, solved sampling and the model-side trace cache.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;

thread_local! {
    /// Scratch the model-side locus paths run in — a pick, a paint and a bounds query each
    /// evaluate every trace curve they touch, and building a fresh scratch per question would
    /// be an allocation per hover.
    static MODEL_LOCUS: std::cell::RefCell<crate::locus::Scratch> =
        std::cell::RefCell::new(crate::locus::Scratch::new());
}

/// How many steps a user-written curve is sampled at for measuring, picking and bounding.  A
/// B-spline is refined adaptively against its own basis; a curve written in the language has no
/// basis to refine against, so it is sampled evenly and finely enough that a pick test does not
/// lie about what the drawing shows.
pub const CURVE_STEPS: usize = 128;

/// A curve, compiled: **a point of a component, as one of the component's numeric formals
/// runs** (Solvent §6.5).  `C(u)` is where the component's own statements put the point, given
/// the formal's value `u` and the geometry the component is written over.
///
/// This is what makes an involute — or a cycloid, or a walking leg's stride — *library code*
/// rather than another entity kind with another pair of kernels: a component is written once,
/// drawn or not, and a curve is one of its points asked over an interval.  A definition names
/// the entities the component is written over, the numbers it takes besides the swept one, and
/// the swept formal; the body is compiled against one variable table, which is the swept formal
/// followed by every scalar the entity formals contribute, in `entity_params` order, then the
/// other numbers.  That order is the kernel's column order, so a tape's gradient *is* the
/// Jacobian row.  One definition serves every instance of the component asked for the same
/// point over the same formal.
#[derive(Clone, Debug)]
pub struct CurveDef {
    /// `CurveDef::key` — never a spelling.
    pub name: String,
    pub component: String,
    /// The point, by its name under the instance: `toe`, `sub.pt`.
    pub port: String,
    /// The entity formals, in order: what an instance must supply, and of what kind.
    pub formals: Vec<(String, EntKind)>,
    /// The numeric formals a drawn instance left unbound, in order: unknowns of the drawing
    /// (`leg.h`), so **columns** of the curve, after the entities' scalars — a rod's length a
    /// contact may solve for.  Part of the key: an instance giving every number shares no
    /// definition with one leaving a number free, since their kernels differ in width.
    pub columns: Vec<String>,
    /// The numeric formals other than the swept one and the columns, in order: constants.
    pub values: Vec<String>,
    /// The swept formal — what the curve runs on.
    pub param: String,
    /// Whether the swept formal is an `Angle`, so a whole turn of it may close the curve
    /// (`Sketch::curve_closed`).
    pub turns: bool,
    /// The variable table the body was compiled over: `param` first, then one name per scalar
    /// the formals contribute, then the columns, then the value parameters.  Kept so a definition can be re-read
    /// and printed.
    pub vars: Vec<String>,
    pub body: CurveBody,
    /// For a trace: each inner unknown's owner — the entity's name under the instance and
    /// which of its own scalars — which is where a **drawn** instance's pose is read off, so
    /// the trace's home is the pose on the sheet rather than the component's seeds.  Empty for
    /// a formula.
    pub pose_of: Vec<(String, usize)>,
    /// Whether the drawn instance's pose is the curve's **initial value** (#339 D2): a body
    /// that states a rate, drawn, integrated from where it stands on the sheet — so the pose's
    /// coordinates are columns of the curve, after `columns` (`entity_params`).
    pub home: bool,
}

impl CurveDef {
    /// What a definition drawn at its home is keyed by past its `key` (#339 D2): its variable
    /// table has the pose's columns, which one written in place has not.
    pub const HOME: &'static str = "@home";

    /// What one definition is keyed by: the component, the point, the swept formal, and the
    /// numeric formals that are columns.
    pub fn key(component: &str, point: &str, swept: &str, columns: &[String]) -> String {
        if columns.is_empty() {
            format!("{component}.{point}/{swept}")
        } else {
            format!("{component}.{point}/{swept}+{}", columns.join(","))
        }
    }

    /// Its name under another component's name, or with other columns: its new `key`, and what
    /// its name says past the old one (`HOME`, the runs it is written over) as it was.
    pub fn renamed(&self, component: &str, columns: &[String]) -> String {
        let old = CurveDef::key(&self.component, &self.port, &self.param, &self.columns);
        let past = self.name.strip_prefix(old.as_str()).unwrap_or_default();
        CurveDef::key(component, &self.port, &self.param, columns) + past
    }
}

/// How a family says where `C(u)` is: as two expressions, or as the constraints that force it.
/// The second is the Wikipedia sentence — "the curve traced by the end of a taut string as it
/// unwinds" — with the working left to the solver; see `locus`.
#[derive(Clone, Debug)]
pub enum CurveBody {
    Exprs { x: crate::tape::Tape, y: crate::tape::Tape },
    Trace(crate::locus::Locus),
    /// A tool carried by a planar motion, and the envelope it cuts (`generate.rs`).
    Envelope(crate::generate::Generated),
    /// A free curve (`rope := curve(a, b)`, #144): the solution of its energy's Euler–Lagrange
    /// equation, from its first end to its second, of its own length (`extremal.rs`).
    Extremal(Extremal),
    /// A point of the drawing itself as a declared parameter runs (`trace(m over t)`, #391 S4):
    /// the curve's one argument, wherever the drawing followed along the definition's `param`
    /// stands (`follow.rs`).  Drawn from the march; held to (#398 A) through the locus the
    /// drawing's moving part is lowered to (`followed::lower`), `None` until it is lowered or
    /// where it cannot be, which nothing is held to.
    Followed(Option<crate::locus::Locus>),
    /// A rail of a developable panel laid flat (`flat.a`, #645): the panel built between its
    /// rails and laid in the curve's plane from its home ruling, its ends the curve's arguments
    /// (`developable.rs`).
    Developed(super::Developed),
}

impl CurveBody {
    /// The locus a contact reads: a trace's block, or the one a followed drawing is lowered to.
    pub fn locus(&self) -> Option<&crate::locus::Locus> {
        match self {
            CurveBody::Trace(l) | CurveBody::Followed(Some(l)) => Some(l),
            _ => None,
        }
    }

    /// Whether a contact on it is read on a branch carried from one evaluation to the next, and
    /// found again from the curve's own start at each compile (`locus::forget`,
    /// `generate::forget`): so while a solve runs it may be another than the one the drawing shows
    /// where the solve ends (`System::retraced`).
    pub fn carries_a_branch(&self) -> bool {
        self.locus().is_some() || matches!(self, CurveBody::Envelope(_))
    }
}

/// A free curve's definition: its energy's Lagrangian — `None` until an energy is stated — how many
/// pegs its curves pass, which sets its contacts' constant widths, and how many lines they touch,
/// which sets their columns.
#[derive(Clone, Debug)]
pub struct Extremal {
    pub lag: Option<crate::extremal::Lagrangian>,
    pub pegs: usize,
    pub slides: usize,
}

impl Extremal {
    /// A contact's constants on this definition: the Lagrangian, then the pegs and how many
    /// slides (`extremal::write`).
    pub fn n_const(&self) -> usize {
        self.lag.as_ref().map_or(5 + 2 * self.pegs, |l| crate::extremal::width(l, self.pegs))
    }
}

/// A free curve's definition under `name` (`variational::key_of`): over its two ends, swept in
/// `u` from 0 to 1, its columns the ends, its length and each touched line's two points.
pub fn extremal_def(name: String, lag: Option<crate::extremal::Lagrangian>, pegs: usize, slides: usize) -> CurveDef {
    let turns: &[&str] = if lag.as_ref().is_some_and(|l| l.bends()) { &["a.turn", "b.turn"] } else { &[] };
    CurveDef {
        name,
        component: String::new(),
        port: String::new(),
        formals: vec![("a".into(), EntKind::Point), ("b".into(), EntKind::Point)],
        columns: Vec::new(),
        values: Vec::new(),
        param: "u".into(),
        turns: false,
        vars: ["u", "a.x", "a.y", "b.x", "b.y", "length"]
            .iter()
            .chain(turns)
            .map(|v| v.to_string())
            .chain((0..slides).flat_map(|k| ["p1.x", "p1.y", "p2.x", "p2.y"].map(|c| format!("line{k}.{c}"))))
            .collect(),
        body: CurveBody::Extremal(Extremal { lag, pegs, slides }),
        pose_of: Vec::new(),
        home: false,
    }
}

/// One curve, drawn: a definition, the entities it is written over, and the numbers it was
/// given.  It holds no parameters of its own — it *is* its expressions — so it moves exactly
/// when its arguments do.
#[derive(Clone, Debug)]
pub struct CurveE {
    pub def: u32,
    pub args: Vec<EntRef>,
    /// The drawing's unknowns standing in the definition's `columns`, by name (`leg.h`) —
    /// looked up in `free_vars` when read, as `Home::Free` is, since they are allocated after
    /// the curve is built.
    pub unknowns: Vec<String>,
    pub values: Vec<f64>,
    /// What *this* curve runs over (#391 S1): its definition's swept formal — or, for an envelope
    /// in the plane, the shared roll (named as its `over` names it) — and the interval it is drawn
    /// over, the piece of an involute between two circles rather than the whole spiral.
    pub over: super::Running,
    /// The parameter value a trace is anchored at — the one place a block's orientation
    /// predicates are read (§6.5).  `Sketch::curve_home` reads it.
    pub home: Home,
    /// Where the anchor pose is read from, for a curve of a **drawn** instance: per inner unknown
    /// of the block, the entity on the sheet and which of its own scalars (`CurveDef::pose_of`,
    /// resolved).  Empty for an instance written in place, whose seeds start the trace.
    pub pose: Vec<(EntRef, usize)>,
    pub class: Classes,
    /// A face's stretch of another curve (`flank from p to q`, §6.8): minted by the face, the
    /// curve `of` over the parameters where `from` and `to` are held on it by their contacts, so
    /// the interval follows the solve.  `None` for a curve the document wrote.
    pub trim: Option<Trim>,
    /// The curve stands for a surface: what its tool sweeps extruded square to its view — a
    /// prism's side generating under a motion that keeps the view (`flank :=
    /// envelope(surface(prism, edge: e), under: m, …)`, §6.15, issue #70).  A point in space is
    /// `coincident` with it by its place in the view (`CKind::PointOnExtrusion`).
    pub extrusion: bool,
    /// A free curve's length (`curve(a, b)`, #144): the one number it owns, a column of its
    /// contacts after its ends.  `None` for every other curve.
    pub length: Option<u32>,
    /// The directions a free curve leaves its start in and comes to its end in, radians, where its
    /// energy reads its curvature (#136): its own numbers too, after its length, allocated by
    /// `Sketch::settle_variational` once it does.
    pub turns: Option<[u32; 2]>,
    /// The held points a free curve passes — its pegs, in its problem — as
    /// `Sketch::settle_variational` last read them.
    pub pegs: Vec<u32>,
    /// The lines it touches where it chooses (`rope touches floor`, #149) — its slides, whose
    /// points are its columns after its length.
    pub slides: Vec<u32>,
}

/// Where a trimmed curve runs: along curve `of`, from point `from` to point `to`, each held on
/// it by a `PointOnCurve` whose parameter is the end of the stretch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trim {
    pub of: u32,
    pub from: u32,
    pub to: u32,
}

/// Where a curve's trace is anchored in the parameter: a number the instance gave the swept
/// formal (or the interval's start, when it gave none), or the drawing's own unknown — a drawn
/// instance that left the formal unbound made it one (`leg.theta`), and the anchor is wherever
/// it stands.  Kept as the unknown's *name*, looked up in `free_vars` when read, since the
/// unknown is allocated after the curve is built and moves with every solve.
#[derive(Clone, Debug, PartialEq)]
pub enum Home {
    At(f64),
    Free(String),
}

/// A pose is whole or it is nothing: a list with a hole in it is not the pose the block's
/// `n_q` unknowns want, and the seeds stand in.  The one statement of the rule `cold_start`
/// relies on (`p.len() == v.n_q`), for the three seams that assemble one.
pub fn whole<T>(v: Vec<T>, n: usize) -> Vec<T> {
    if v.len() == n { v } else { Vec::new() }
}

impl Trim {
    /// A trim follows its curve and both its points, or goes with them.
    pub fn remapped(&self, map: &Remap) -> Option<Trim> {
        let Trim { of, from, to } = *self;
        Some(Trim {
            of: renumbered(map, EntKind::Curve, of)?,
            from: renumbered(map, EntKind::Point, from)?,
            to: renumbered(map, EntKind::Point, to)?,
        })
    }
}

impl CurveE {
    /// A curve's references through `map` (`graft`): every argument and its trim, or none of it.
    /// Its home pose follows the entities it is read from and is whole or nothing (`whole`): a
    /// pose with a hole in it is no pose, and the seeds stand in.  Its pegs and slides are its
    /// energy's, settled again where it lands (`settle_variational`); its definition and its
    /// length are its sketch's own numbering, and left for the caller to give it.
    pub fn remapped(&self, map: &Remap) -> Option<CurveE> {
        let CurveE { def, args, unknowns, values, over, home, pose, class, trim, extrusion, length, turns,
                     pegs: _, slides: _ } = self;
        let kept: Vec<_> = pose.iter().filter_map(|&(e, j)| map(e).map(|r| (r, j))).collect();
        Some(CurveE {
            def: *def,
            args: renumbered_all(map, args)?,
            unknowns: unknowns.clone(),
            values: values.clone(),
            over: over.clone(),
            home: home.clone(),
            pose: whole(kept, pose.len()),
            class: class.clone(),
            trim: match trim {
                Some(t) => Some(t.remapped(map)?),
                None => None,
            },
            extrusion: *extrusion,
            length: *length,
            turns: *turns,
            pegs: Vec::new(),
            slides: Vec::new(),
        })
    }
}

impl Sketch {
    /// The variable vector a curve's tapes are evaluated at: the parameter, then every scalar
    /// its arguments contribute in `entity_params` order, then the numbers it was given.
    ///
    /// That order is the kernel's column order too, which is what lets a tape's gradient *be* a
    /// row of the Jacobian rather than something a kernel has to rearrange.  The unknowns a drawn
    /// instance left among its numbers are columns, so `entity_params` reads them with the
    /// arguments' scalars; the instance's own values come last precisely because they are not
    /// columns: they are constants of this curve, and the gradient in them is computed and
    /// ignored.
    pub fn curve_vars(&self, i: usize, u: f64) -> Vec<f64> {
        let mut v = Vec::with_capacity(8);
        v.push(u);
        for p in self.entity_params(EntRef::new(EntKind::Curve, i)) {
            v.push(self.params[p as usize].value);
        }
        v.extend(self.curves[i].values.iter().copied());
        v
    }

    /// Where a curve is at `u` — a ring's turned copy where its representative is, turned.
    pub fn curve_point(&self, i: usize, u: f64) -> (f64, f64) {
        if let Some((r, t)) = self.curve_turn(i) {
            return self.turn_in_view(&t)(self.curve_point(r, u));
        }
        let d = &self.curve_defs[self.curves[i].def as usize];
        let x = self.curve_vars(i, u);
        match &d.body {
            CurveBody::Exprs { x: tx, y: ty } => {
                let mut s = crate::tape::Scratch::new();
                (tx.eval(&x, &mut s).v, ty.eval(&x, &mut s).v)
            }
            // a followed point a relation holds to is read where its contacts read it, off the
            // locus anchored where the drawing stands (#398 A): a solve asking where its curve
            // closes, or where a contact starts, never marches the drawing it is solving
            CurveBody::Trace(l) | CurveBody::Followed(Some(l)) => MODEL_LOCUS.with(|s| {
                let s = &mut *s.borrow_mut();
                let pose = self.curve_pose(i);
                let anchor = crate::locus::Anchor { u: self.curve_home(i), pose: pose.as_deref() };
                let v = crate::locus::eval_flat(&l.flat, &x, anchor, s);
                (v.x, v.y)
            }),
            CurveBody::Envelope(g) => match self.generated_flat(i, &g.flat) {
                Ok(None) => crate::generate::point(&g.flat, &x, self.curve_home(i)),
                Ok(Some(flat)) => crate::generate::point(&flat, &x, self.curve_home(i)),
                Err(_) => (f64::NAN, f64::NAN),
            },
            CurveBody::Followed(None) => self.followed_points(i, &[u]).pop().unwrap_or_default(),
            CurveBody::Extremal(_) => self
                .curve_shape(i)
                .and_then(|(lag, sh)| crate::extremal::shoot::position(&lag, &sh, u))
                .map_or((f64::NAN, f64::NAN), |p| (p[0], p[1])),
            CurveBody::Developed(_) => self.developed_consts(i)
                .and_then(|k| crate::developable::point(&k, u, &x[1..]))
                .map_or((f64::NAN, f64::NAN), |p| (p[0], p[1])),
        }
    }

    /// `curve_point` where the curve has one: `None` where a trace's linkage does not close, or a
    /// formula has no value.  `s` is one curve's, read at many places one beside another.
    pub fn curve_reaches(&self, i: usize, u: f64, s: &mut crate::locus::Scratch)
        -> Option<(f64, f64)> {
        if let Some((r, t)) = self.curve_turn(i) {
            return self.curve_reaches(r, u, s).map(self.turn_in_view(&t));
        }
        let at = match &self.curve_defs[self.curves[i].def as usize].body {
            CurveBody::Trace(l) | CurveBody::Followed(Some(l)) => {
                let pose = self.curve_pose(i);
                let anchor = crate::locus::Anchor { u: self.curve_home(i), pose: pose.as_deref() };
                let v = crate::locus::eval_beside(&l.flat, &self.curve_vars(i, u), anchor, s);
                v.ok.then_some((v.x, v.y))?
            }
            _ => self.curve_point(i, u),
        };
        (at.0.is_finite() && at.1.is_finite()).then_some(at)
    }

    /// **A generated profile's encoding as it is read** (#398 F): with the tables of the frames
    /// the drawing moves it is cut under attached (`generate::with_tables`), each read off the
    /// march in the curve's plane from where the frame now stands (`Ride::planar`) and remembered
    /// against those rides (`Caches::generated`) — and with the traced curve it is cut by anchored where
    /// it now stands (#70, `tool_anchor`).  `None` where it has neither, so it is read as written, and
    /// why a frame cannot be read in the curve's plane.
    pub fn generated_flat(&self, i: usize, flat: &[f64])
        -> Result<Option<std::rc::Rc<Vec<f64>>>, String> {
        if let Some(anchor) = self.tool_anchor(i) {
            let tabled = self.tabled_flat(i, flat)?;
            let mut out = tabled.as_deref().map_or_else(|| flat.to_vec(), Vec::clone);
            crate::generate::posed(&mut out, &anchor);
            return Ok(Some(std::rc::Rc::new(out)));
        }
        self.tabled_flat(i, flat)
    }

    /// `generated_flat`'s tables alone.
    fn tabled_flat(&self, i: usize, flat: &[f64])
        -> Result<Option<std::rc::Rc<Vec<f64>>>, String> {
        let mut motions = crate::generate::tabled(flat);
        if motions.is_empty() {
            return Ok(None);
        }
        motions.sort_unstable();
        motions.dedup();
        let rides = motions.iter().map(|&m| crate::motion::ride_of(self, m))
            .collect::<Result<Vec<_>, _>>()?;
        let basis = self.curve_view(i).map_or_else(crate::plane::Basis::page, |v| self.basis(v));
        let plane: [f64; 9] = std::array::from_fn(|k| [basis.o, basis.u, basis.v][k / 3][k % 3]);
        if let Some((was, p, attached)) = self.caches.generated.borrow().get(&i) {
            if *p == plane && was.len() == rides.len()
                && was.iter().zip(&rides).all(|(a, b)| a.same(b)) {
                return Ok(Some(attached.clone()));
            }
        }
        let tables = motions.iter().zip(&rides).map(|(&m, r)| r.planar(&basis).map(|t| (m, t)))
            .collect::<Result<Vec<_>, _>>()?;
        let attached = std::rc::Rc::new(crate::generate::with_tables(flat, &tables));
        self.caches.generated.borrow_mut().insert(i, (rides, plane, attached.clone()));
        Ok(Some(attached))
    }

    /// Whether curve `i` is a point of the drawing traced over a declared parameter
    /// (`trace(m over t)`, #391 S4).
    pub fn curve_followed(&self, i: usize) -> bool {
        matches!(self.curve_defs[self.curves[i].def as usize].body, CurveBody::Followed(_))
    }

    /// Whether curve `i` is a profile still to be generated: what cuts it is read only once the drawing's
    /// rows are stated (#70).
    pub fn curve_ungenerated(&self, i: usize) -> bool {
        matches!(&self.curve_defs[self.curves[i].def as usize].body,
                 CurveBody::Envelope(g) if g.flat.is_empty())
    }

    /// Whether curve `i` is a point followed along a parameter, or a profile one cuts: what a relation
    /// holds to of it is no part of the march it is followed by.
    pub fn curve_through_followed(&self, i: usize) -> bool {
        self.curve_followed(i)
            || matches!(self.curve_defs[self.curves[i].def as usize].body, CurveBody::Envelope(_))
                && self.curves[i].args.first()
                    .is_some_and(|e| e.kind == EntKind::Curve && self.curve_followed(e.i()))
    }

    /// Whether curve `i` is a free curve (`curve(a, b)`).
    pub fn curve_extremal(&self, i: usize) -> bool {
        matches!(self.curve_defs[self.curves[i].def as usize].body, CurveBody::Extremal(_))
    }

    /// The curve traced in space free curve `i` is read as, where its ends stand in space and in no
    /// one plane (#138): its body its energy (`traced::Body::hung`), its one argument the curve.
    pub fn hung(&self, i: usize) -> Option<usize> {
        let of = EntRef::new(EntKind::Curve, i);
        self.traced.iter().position(|t| t.body.is_hung() && t.args == [of])
    }

    /// The traced body a point followed in space is held to through (#398 F), once a relation
    /// names it (`followed::lower`).
    pub fn followed_body(&self, i: usize) -> Option<usize> {
        self.traced.iter().position(|t| t.followed() == Some(i))
    }

    /// The free curve traced curve `e` reads, where it is one in space.
    pub fn hung_curve(&self, e: EntRef) -> Option<usize> {
        let t = (e.kind == EntKind::Traced).then(|| self.traced.get(e.i())).flatten()?;
        t.body.is_hung().then(|| t.args[0].i())
    }

    /// The columns of free curve `i` in space as the drawing stands: its ends and its length.
    pub fn hung_columns(&self, i: usize) -> [f64; crate::extremal::space::OUTER] {
        let c = &self.curves[i];
        let [a, b] = [0, 1].map(|k| self.lifted(c.args[k].i()));
        let len = c.length.map_or(f64::NAN, |l| self.params[l as usize].value);
        [a[0], a[1], a[2], b[0], b[1], b[2], len]
    }

    /// The problem of free curve `i` in space, as its contacts' constants carry it.
    pub fn hung_consts(&self, i: usize) -> Option<Vec<f64>> {
        let mut k = Vec::new();
        self.extremal_lagrangian(i)?.write(&mut k);
        Some(k)
    }

    /// The shape of free curve `i` in space where its ends and its length are now, with its
    /// Lagrangian and the columns it was read at.
    pub fn hung_shape(&self, i: usize) -> Option<(crate::extremal::Lagrangian,
        [f64; crate::extremal::space::OUTER], crate::extremal::space::Hung)> {
        let o = self.hung_columns(i);
        let (lag, s) = crate::extremal::space::shape_for(&self.hung_consts(i)?, &o)?;
        Some((lag, o, s))
    }

    /// A free curve's energy's Lagrangian, once one is stated.
    pub fn extremal_lagrangian(&self, i: usize) -> Option<&crate::extremal::Lagrangian> {
        match &self.curve_defs[self.curves[i].def as usize].body {
            CurveBody::Extremal(x) => x.lag.as_ref(),
            _ => None,
        }
    }

    /// A free curve's problem as its contacts' constants carry it (`extremal::write`): its
    /// Lagrangian, where its pegs are, and how many lines it touches.
    pub fn extremal_consts(&self, i: usize) -> Option<Vec<f64>> {
        let lag = self.extremal_lagrangian(i)?;
        let pegs: Vec<[f64; 2]> = self.curves[i].pegs.iter().map(|&p| self.point_xy(p as usize).into()).collect();
        let mut k = Vec::new();
        crate::extremal::write(lag, &pegs, self.curves[i].slides.len(), &mut k);
        Some(k)
    }

    /// A free curve's ends as its problem reads them, from its columns now.
    pub fn extremal_ends(&self, i: usize) -> crate::extremal::Ends {
        let v = self.curve_vars(i, 0.0);
        match self.curves[i].turns {
            Some(_) => crate::extremal::Ends::bent(&v[1..]),
            None => crate::extremal::Ends::of(&v[1..], self.curves[i].slides.len()),
        }
    }

    /// A free curve's shape where its ends and length are now, through its pegs — the one solve
    /// its contacts and its drawing share (`extremal::shape_for`) — with its Lagrangian.  A
    /// face's stretch of one is the curve it was cut from, so it has that curve's shape.
    pub fn curve_shape(&self, i: usize) -> Option<(crate::extremal::Lagrangian, crate::extremal::Shape)> {
        if let Some(t) = self.curves[i].trim {
            return self.curve_shape(t.of as usize);
        }
        // one in space has its shape there (`extremal::space`)
        if self.extremal_lagrangian(i)?.spatial() {
            return None;
        }
        let k = self.extremal_consts(i)?;
        crate::extremal::shape_for(&k, &self.extremal_ends(i))
    }

    /// The two points a curve runs between, first to second, where it has them: a face's stretch
    /// runs between the points it was trimmed to, and a free curve (`rope := curve(a, b)`)
    /// between the two it was declared over.  Every other curve runs on past where any point is.
    pub fn curve_ends(&self, i: usize) -> Option<(u32, u32)> {
        let cv = self.curves.get(i)?;
        match (cv.trim, &cv.args[..]) {
            (Some(t), _) => Some((t.from, t.to)),
            (None, [a, b]) if self.curve_extremal(i) => Some((a.idx, b.idx)),
            _ => None,
        }
    }

    /// The interval a curve is drawn over: the one written, or for a trim the parameters of its
    /// two points' contacts, from `from` to `to` — decreasing where the stretch runs against
    /// the curve's own sense.
    pub fn curve_domain(&self, i: usize) -> (f64, f64) {
        let cv = &self.curves[i];
        match cv.trim {
            Some(t) => match (self.contact_param(t.from, t.of), self.contact_param(t.to, t.of)) {
                (Some(a), Some(b)) => (a, b),
                _ => cv.over.pair(),
            },
            None => cv.over.pair(),
        }
    }

    /// Where along curve `curve` point `p` is held: the parameter of the first acting
    /// `PointOnCurve` between them.
    pub fn contact_param(&self, p: u32, curve: u32) -> Option<f64> {
        use crate::constraints::{Arg, CKind};
        self.constraints.iter().filter(|c| c.kind == CKind::PointOnCurve && c.acts()).find_map(|c| {
            match c.args.as_slice() {
                [Arg::Ent(a), Arg::Ent(k), Arg::Param(t), ..]
                    if a.kind == EntKind::Point && a.idx == p && k.kind == EntKind::Curve && k.idx == curve =>
                    Some(self.params[*t as usize].value),
                _ => None,
            }
        })
    }

    /// Whether curve `i` is run over whole turns of an angle, untrimmed: one that is not is open.
    pub fn curve_turns_whole(&self, i: usize) -> bool {
        let cv = &self.curves[i];
        let (a, b) = cv.over.pair();
        let turns = (b - a).abs() / 360.0;
        cv.trim.is_none() && self.curve_defs[cv.def as usize].turns
            && turns >= 1.0 - 1e-12 && (turns - turns.round()).abs() <= 1e-12
    }

    /// Whether a curve is **closed**: run over whole turns of an angle (`over theta in (0,
    /// 360)`, a Wankel bore's three) and back where it started — a crank's coupler curve, a cam's
    /// profile.  A contact
    /// on one wraps round rather than stopping at the seam (`curve::clamp_contacts`), since the
    /// seam is where the interval was written to start, not an end of anything.  Read off the
    /// curve at both ends of the turn — two evaluations, asked only of a contact past an end: a
    /// body linear in its angle (an involute's string) comes back somewhere else and is open.
    pub fn curve_closed(&self, i: usize) -> bool {
        if !self.curve_turns_whole(i) {
            return false;
        }
        let (a, b) = self.curves[i].over.pair();
        let (p, q) = (self.curve_point(i, a), self.curve_point(i, b));
        let size = 1.0 + p.0.abs().max(p.1.abs()).max(q.0.abs()).max(q.1.abs());
        size.is_finite() && (p.0 - q.0).dhypot(p.1 - q.1) <= 1e-9 * size
    }

    /// The view a curve is drawn in: its tool's (a generated profile's, and every point it is
    /// written over shares it) — a curve's own where the tool is a curve, as a flank cut by a bore
    /// is — `None` on the page.
    pub fn curve_view(&self, i: usize) -> Option<usize> {
        let e = *self.curves[i].args.first()?;
        // a free curve is drawn where both its ends are: between two planes it is in space (#138)
        if let ([a, b], true) = (&self.curves[i].args[..], self.curve_extremal(i)) {
            return self.plane_of(a.i()).filter(|_| self.plane_of(a.i()) == self.plane_of(b.i()));
        }
        let p = match e.kind {
            EntKind::Point => e.i(),
            EntKind::Line => self.lines[e.i()].p1 as usize,
            EntKind::Spline => *self.splines[e.i()].ctrl.first()? as usize,
            EntKind::Circle | EntKind::Arc => self.round_center(e),
            EntKind::Curve => return self.curve_view(e.i()),
            _ => return None,
        };
        self.plane_of(p)
    }

    /// What a point in space on an extrusion reads of the curve's plane
    /// (`kernels::EXTRUSION_FRAME`): its basis in space, `u`, `v` and `o`.
    pub fn extrusion_frame(&self, i: usize) -> [f64; crate::kernels::EXTRUSION_FRAME] {
        let b = match self.curve_view(i) {
            Some(v) => self.basis(v),
            None => crate::plane::Basis::page(),
        };
        let mut k = [0.0; crate::kernels::EXTRUSION_FRAME];
        k[..3].copy_from_slice(&b.u);
        k[3..6].copy_from_slice(&b.v);
        k[6..].copy_from_slice(&b.o);
        k
    }

    /// The parameter a curve's trace is anchored at — the drawing's unknown where the swept
    /// formal is one, else the number the instance gave.  An unknown no dimension has read yet
    /// is not allocated, and the interval's start stands in until it is.  A point followed along a
    /// declared parameter is anchored where the drawing stands, the instant the parameter is held
    /// at (#398 A): its pose is the drawing there, at every station of a march.
    pub fn curve_home(&self, i: usize) -> f64 {
        let cv = &self.curves[i];
        if self.curve_followed(i) {
            let name = &self.curve_defs[cv.def as usize].param;
            if let Some(h) = self.held.get(name) {
                return self.params[h.param as usize].value;
            }
        }
        match &cv.home {
            Home::At(u) => *u,
            Home::Free(n) => self
                .free_vars
                .get(n)
                .map(|&p| self.params[p as usize].value)
                .unwrap_or(cv.over.from),
        }
    }

    /// Where the body followed curve `i` is held through in space is anchored: its parameter where
    /// the drawing stands (`curve_home`), and the second number it runs over, where it is a face
    /// family's side (`CurveDef::vars` of one not lowered), as it is held.
    pub fn followed_home(&self, i: usize) -> [f64; 2] {
        let across = self.followed_across(i).and_then(|n| self.held.get(n));
        [self.curve_home(i), across.map_or(0.0, |h| self.params[h.param as usize].value)]
    }

    /// The second number followed curve `i` runs over, where it is a surface: the place along its
    /// station's edge of a face family's side (#1576).
    pub fn followed_across(&self, i: usize) -> Option<&str> {
        let def = &self.curve_defs[self.curves[i].def as usize];
        matches!(def.body, CurveBody::Followed(None)).then(|| def.vars.first())?
            .map(String::as_str)
    }

    /// The parameter at which a curve's polyline comes nearest by some measure — where a fresh
    /// contact starts: nearest a point for a contact, nearest a line for a tangency.  Over the
    /// drawn polyline, which is what a person points at, and to its resolution; the solve does
    /// the rest.  NaN where the curve draws nothing: no place to start, which the caller says
    /// (`Sketch::seed_extremals` seeds a free curve's once its energy has given it a shape).
    pub fn curve_nearest_by(&self, i: usize, dist: impl Fn(f64, f64) -> f64) -> f64 {
        let (a, b) = self.curve_domain(i);
        // evenly in the parameter: a free curve's drawn polyline has its corners besides
        let poly = if self.curve_extremal(i) {
            let mut p = self.curve_sweep(i, a.min(b), a.max(b), CURVE_STEPS);
            if a > b {
                p.reverse();
            }
            p
        } else {
            self.curve_polyline(i)
        };
        let n = poly.len().saturating_sub(1).max(1);
        poly.iter()
            .enumerate()
            .map(|(k, &(px, py))| (dist(px, py), k))
            .min_by(|p, q| p.0.total_cmp(&q.0))
            .map(|(_, k)| a + (b - a) * k as f64 / n as f64)
            // a curve with no shape to draw (a free curve before its energy) has no nearest point
            .unwrap_or(f64::NAN)
    }

    /// The pose a curve's trace is anchored at, read off the sheet — `None` for a curve whose
    /// instance is not drawn, or whose pose is not whole.
    pub fn curve_pose(&self, i: usize) -> Option<Vec<f64>> {
        let cv = &self.curves[i];
        if cv.pose.is_empty() {
            return None;
        }
        cv.pose
            .iter()
            .map(|&(e, j)| self.own_param(e, j).map(|p| self.params[p as usize].value))
            .collect()
    }

    /// Whether a relation of the drawing is held to a curve read on a branch: a trace or an
    /// envelope of the sheet (`CurveBody::carries_a_branch`), or a followed point's body in space.
    pub(crate) fn holds_to_a_branch(&self) -> bool {
        self.constraints.iter().filter(|c| c.states_rows()).flat_map(|c| &c.args).any(|a| {
            let crate::constraints::Arg::Ent(e) = a else { return false };
            match e.kind {
                EntKind::Curve => {
                    self.curve_defs[self.curves[e.i()].def as usize].body.carries_a_branch()
                }
                EntKind::Traced => !self.traced[e.i()].pose.is_empty(),
                _ => false,
            }
        })
    }

    /// **Where traced curve `i` is anchored as the drawing stands**: its home and its tail — the pose
    /// its home solve starts from, or for a body that states a rate, which runs from its pose, its
    /// columns, the interval its march reaches over (#339 D2).  What a contact on it carries and what a
    /// profile it cuts does (#70).  `None` for a curve that is not a block's.
    pub(crate) fn trace_anchor(&self, i: usize) -> Option<crate::generate::TraceAnchor> {
        let cv = &self.curves[i];
        let l = self.curve_defs[cv.def as usize].body.locus()?;
        let home = self.curve_home(i);
        let mut tail = vec![0.0; l.n_q()];
        let mut has_pose = false;
        if l.states_rate() {
            tail[..2].copy_from_slice(&cv.over.span());
        } else if let Some(pose) = self.curve_pose(i) {
            has_pose = true;
            tail = pose;
        }
        Some(crate::generate::TraceAnchor { home, has_pose, tail })
    }

    /// Where the traced curve profile `i` is cut by is anchored (`trace_anchor`): `None` for any other
    /// curve.
    pub(crate) fn tool_anchor(&self, i: usize) -> Option<crate::generate::TraceAnchor> {
        let cv = &self.curves[i];
        let CurveBody::Envelope(g) = &self.curve_defs[cv.def as usize].body else { return None };
        let tool = cv.args.first().filter(|e| e.kind == EntKind::Curve)?;
        (g.tool() == Some(crate::generate::Tool::Traced)).then(|| self.trace_anchor(tool.i())).flatten()
    }

    /// Why curve `i`'s traced body has no home where the drawing stands (#46, `locus::homeless`):
    /// `None` where it has one, and for every other curve.
    pub fn curve_homeless(&self, i: usize) -> Option<crate::locus::Homeless> {
        let CurveBody::Trace(l) = &self.curve_defs[self.curves[i].def as usize].body else {
            return None;
        };
        let (home, pose) = (self.curve_home(i), self.curve_pose(i));
        let anchor = crate::locus::Anchor { u: home, pose: pose.as_deref() };
        MODEL_LOCUS.with(|s| crate::locus::homeless(&l.flat, &self.curve_vars(i, home), anchor,
                                                    &mut s.borrow_mut()))
    }

    /// What curve `i` runs over, by its own parameter's name.
    pub(crate) fn curve_over(&self, i: usize) -> crate::model::Running {
        let mut over = self.curves[i].over.clone();
        over.name = self.curve_defs[self.curves[i].def as usize].param.clone();
        over
    }

    /// **Why curve `i` is not all there** (#1636): it is a component's trace, stated over its interval,
    /// and its body stops short of an end of it.  A trace of the drawing goes as far as the drawing
    /// does, and the report of its parameter says where that is.
    pub fn curve_short(&self, i: usize) -> Option<String> {
        if self.curve_followed(self.curve_turn(i).map_or(i, |(r, _)| r)) {
            return None;
        }
        let (a, b) = self.curve_domain(i);
        let stop = [a, b].into_iter().find_map(|u| self.curve_halt(i, u))?;
        Some(stop.text(&self.curve_over(i), self.units))
    }

    /// Where traced curve `i` stops short of its place `u`, and why (`locus::halt`): `None` where it
    /// comes there, and for a curve that is no block in its plane.
    pub(crate) fn curve_halt(&self, i: usize, u: f64) -> Option<crate::follow::Singular> {
        if let Some((r, _)) = self.curve_turn(i) {
            return self.curve_halt(r, u);
        }
        let l = self.curve_defs[self.curves[i].def as usize].body.locus()?;
        let pose = self.curve_pose(i);
        let anchor = crate::locus::Anchor { u: self.curve_home(i), pose: pose.as_deref() };
        MODEL_LOCUS.with(|s| crate::locus::halt(&l.flat, &self.curve_vars(i, u), anchor,
                                                &mut s.borrow_mut()))
    }

    /// The curve as a polyline, for measuring and for drawing.  Uniform in the parameter: a
    /// user-written curve has no basis to refine against, so evenly is the only honest default,
    /// and `CURVE_STEPS` is chosen fine enough that a pick test does not lie.  A trace family is
    /// one march across the domain, each sample warm-started from the last — which is also what
    /// carries its branch along the curve.
    pub fn curve_polyline(&self, i: usize) -> Vec<(f64, f64)> {
        if let Some((r, t)) = self.curve_turn(i) {
            return self.curve_polyline(r).into_iter().map(self.turn_in_view(&t)).collect();
        }
        let (a, b) = self.curve_domain(i);
        // what the polyline is a function of: the curve's variables at the interval's start
        // (the parameter first, then every coordinate it reads), the interval, the anchor, its
        // definition, a free curve's pegs and the anchor pose — the same reading `curve_point`
        // and `sweep` take.  A point followed along a parameter stands where the whole drawing
        // puts it (#391 S4), and is drawn from its march: the drawing at home, wherever it is
        // shown standing (#398 L)
        let followed = self.curve_followed(i);
        let mut key: Vec<f64> = if followed {
            let home = self.standing.as_ref().map_or_else(|| self.get_x(), |s| s.home.clone());
            [a].into_iter().chain(home).collect()
        } else {
            self.curve_vars(i, a)
        };
        // and the definition, which a free curve's energy settles after it is built
        let anchor = if followed { 0.0 } else { self.curve_home(i) };
        key.extend([b, anchor, self.curves[i].def as f64]);
        key.extend(self.curves[i].pegs.iter().flat_map(|&p| {
            let (x, y) = self.point_xy(p as usize);
            [x, y]
        }));
        if !followed {
            key.extend(self.curve_pose(i).unwrap_or_default());
        }
        // and where the traced curve a profile is cut by is anchored (#70)
        key.extend(self.tool_anchor(i).into_iter().flat_map(|a| std::iter::once(a.home).chain(a.tail)));
        // a laid rail is a function of its panel's rails besides (#645)
        key.extend(self.developed_consts(i).unwrap_or_default());
        if let Some((k, poly)) = self.caches.polyline.borrow().get(&i) {
            if *k == key {
                return poly.clone();
            }
        }
        // a trim may run against its curve's sense: swept the curve's way, then read backwards
        let poly = if a <= b { self.curve_polyline_uncached(i, a, b) } else {
            let mut p = self.curve_polyline_uncached(i, b, a);
            p.reverse();
            p
        };
        self.caches.polyline.borrow_mut().insert(i, (key, poly.clone()));
        poly
    }

    /// The curve over its interval as chords no further than `tol` from it, with each sample's
    /// parameter: the chords doubled until each one's quarter, middle and three-quarter samples lie
    /// within `tol` of it (a cubic stretch centred on an inflection has its middle on its chord, so
    /// the quarters are asked too). A user-written curve has no basis to refine against, so uniform
    /// is the honest start. At the cap, `1 << 14` chords, the finest sampling is returned as it is.
    /// Runs from the interval's first end to its second; empty for a curve with no shape to
    /// sweep (a free curve whose energy found none).
    pub fn curve_polyline_within(&self, i: usize, tol: f64) -> Vec<(f64, (f64, f64))> {
        let (a, b) = self.curve_domain(i);
        let (lo, hi) = (a.min(b), a.max(b));
        let off = |p: (f64, f64), q: (f64, f64), m: (f64, f64)| {
            let (dx, dy) = (q.0 - p.0, q.1 - p.1);
            let l = dx.dhypot(dy);
            if l > 0.0 { ((m.0 - p.0) * dy - (m.1 - p.1) * dx).abs() / l } else { (m.0 - p.0).dhypot(m.1 - p.1) }
        };
        let mut n = CURVE_STEPS;
        let (samples, count) = loop {
            let fine = self.curve_sweep(i, lo, hi, 4 * n);
            if fine.len() <= 4 * n { return Vec::new() }
            let worst = (0..n).flat_map(|k| (1..4).map(move |j| (k, j)))
                .map(|(k, j)| off(fine[4 * k], fine[4 * k + 4], fine[4 * k + j]))
                .fold(0.0, f64::max);
            if worst <= tol { break (fine.into_iter().step_by(4).collect::<Vec<_>>(), n) }
            if 4 * n >= 1 << 14 { break (fine, 4 * n) }
            n *= 2;
        };
        let mut out: Vec<(f64, (f64, f64))> = samples.into_iter().enumerate()
            .map(|(k, p)| (lo + (hi - lo) * k as f64 / count as f64, p)).collect();
        if a > b { out.reverse(); }
        out
    }

    /// `n` chords of the curve over `[a, b]`, the same walk the polyline takes.
    pub(crate) fn curve_sweep(&self, i: usize, a: f64, b: f64, n: usize) -> Vec<(f64, f64)> {
        if let Some((r, t)) = self.curve_turn(i) {
            return self.curve_sweep(r, a, b, n).into_iter().map(self.turn_in_view(&t)).collect();
        }
        let d = &self.curve_defs[self.curves[i].def as usize];
        match &d.body {
            CurveBody::Exprs { x: tx, y: ty } => {
                let mut s = crate::tape::Scratch::new();
                (0..=n).map(|k| {
                    let x = self.curve_vars(i, a + (b - a) * k as f64 / n as f64);
                    (tx.eval(&x, &mut s).v, ty.eval(&x, &mut s).v)
                }).collect()
            }
            CurveBody::Trace(l) => MODEL_LOCUS.with(|s| {
                let pose = self.curve_pose(i);
                let anchor = crate::locus::Anchor { u: self.curve_home(i), pose: pose.as_deref() };
                crate::locus::sweep(&l.flat, &self.curve_vars(i, a), a, b, n, anchor, &mut s.borrow_mut())
            }),
            CurveBody::Envelope(g) => {
                let attached = match self.generated_flat(i, &g.flat) {
                    Ok(attached) => attached,
                    Err(_) => return Vec::new(),
                };
                let flat = attached.as_deref().map_or(&g.flat[..], |v| &v[..]);
                crate::generate::sweep(flat, &self.curve_vars(i, a), self.curve_home(i), a, b, n)
            }
            CurveBody::Extremal(_) => match self.curve_shape(i) {
                Some((lag, sh)) => crate::extremal::points(&lag, &sh, a, b, n),
                None => Vec::new(),
            },
            CurveBody::Followed(_) => {
                let at: Vec<f64> = (0..=n).map(|k| a + (b - a) * k as f64 / n as f64).collect();
                self.followed_points(i, &at)
            }
            CurveBody::Developed(_) => {
                let Some(k) = self.developed_consts(i) else { return Vec::new() };
                let theta = &self.curve_vars(i, a)[1..];
                (0..=n).filter_map(|j| {
                    crate::developable::point(&k, a + (b - a) * j as f64 / n as f64, theta)
                }).map(|p| (p[0], p[1])).collect()
            }
        }
    }

    /// Where the point a followed curve traces stands at each of `at` (#391 S4): the drawing
    /// followed along its parameter (`follow::followed`, remembered) and stood at each, on the
    /// branch the march carried — an instant past a singular one the march stopped at reads as
    /// that one, so the curve ends there.  Empty where the drawing is not followed, and for a
    /// point in space, which is traced in space (#398 F, `followed_world`) and no view draws.
    pub(crate) fn followed_points(&self, i: usize, at: &[f64]) -> Vec<(f64, f64)> {
        let Some(p) = self.followed_point(i).filter(|&p| self.plane_of(p).is_some()) else {
            return Vec::new();
        };
        let followed = crate::follow::followed(self, &self.curve_defs[self.curves[i].def as usize]
            .param);
        self.followed_at(&followed, at, |sk| sk.point_xy(p))
    }

    /// **A point in space traced over a parameter, in space** (#398 F): where the drawing followed
    /// along the parameter puts the point at `CURVE_STEPS` instants over the curve's stretch, in
    /// the world — remembered against the march and the stretch (`Caches::traced3`), as a view's
    /// trace is (`curve_polyline`).  Empty where curve `i` traces no point in space, or the
    /// drawing is not followed.
    pub fn followed_world(&self, i: usize) -> Vec<[f64; 3]> {
        let Some(p) = self.followed_point(i).filter(|&p| self.plane_of(p).is_none()) else {
            return Vec::new();
        };
        let (a, b) = self.curve_domain(i);
        let followed = crate::follow::followed(self, &self.curve_defs[self.curves[i].def as usize]
            .param);
        if let Some((march, span, pts)) = self.caches.traced3.borrow().get(&i) {
            if std::rc::Rc::ptr_eq(march, &followed) && *span == [a, b] {
                return pts.clone();
            }
        }
        let at: Vec<f64> = (0..=CURVE_STEPS)
            .map(|k| a + (b - a) * k as f64 / CURVE_STEPS as f64).collect();
        let out = self.followed_at(&followed, &at, |sk| sk.world_point(p));
        self.caches.traced3.borrow_mut().insert(i, (followed, [a, b], out.clone()));
        out
    }

    /// The point followed curve `i` traces.
    fn followed_point(&self, i: usize) -> Option<usize> {
        let p = self.curves[i].args.first()?;
        (p.kind == EntKind::Point && self.curve_followed(i)).then(|| p.i())
    }

    /// The march `followed` stood at each of `at` (clamped to what it reached) and read there by
    /// `read`, or nothing where it is not followed or does not stand somewhere.
    fn followed_at<T>(&self, followed: &Result<crate::follow::Followed, String>, at: &[f64],
                      read: impl Fn(&Sketch) -> T) -> Vec<T> {
        let Ok(f) = followed.as_ref() else { return Vec::new() };
        let mut sk = self.clone();
        let mut out = Vec::with_capacity(at.len());
        for &u in at {
            if f.put(&mut sk, u.clamp(f.over.from, f.reached())).is_err() {
                return Vec::new();
            }
            out.push(read(&sk));
        }
        out
    }

    fn curve_polyline_uncached(&self, i: usize, a: f64, b: f64) -> Vec<(f64, f64)> {
        let mut poly = self.curve_sweep(i, a, b, CURVE_STEPS);
        // a free curve's corners, at its pegs and slides, drawn where they are rather than cut
        // across between two samples
        if let (CurveBody::Extremal(_), Some((lag, sh))) =
            (&self.curve_defs[self.curves[i].def as usize].body, self.curve_shape(i))
        {
            if poly.len() == CURVE_STEPS + 1 && b > a {
                for s in sh.places[1..sh.places.len() - 1].iter().rev() {
                    let u = s / sh.ends.len;
                    if u > a && u < b {
                        let k = (((u - a) / (b - a) * CURVE_STEPS as f64).floor() as usize + 1).min(CURVE_STEPS);
                        if let Some(p) = crate::extremal::shoot::position(&lag, &sh, u) {
                            poly.insert(k, (p[0], p[1]));
                        }
                    }
                }
            }
        }
        poly
    }
}

// Object file schema.
crate::choice!(CurveBody { Exprs { x, y }, Trace(a0), Envelope(a0), Extremal(a0), Followed(a0), Developed(a0)
    });
crate::record!(CurveDef { name, component, port, formals, columns, values, param, turns, vars, body, pose_of,
    home });
crate::record!(CurveE { def, args, unknowns, values, over, home, pose, class, trim, extrusion, length, turns, pegs,
    slides });
crate::record!(Extremal { lag, pegs, slides });
crate::choice!(Home { At(a0), Free(a0) });
crate::record!(Trim { of, from, to });
