//! **Variational curves** (#121, #144): `rope minimizes integral(…)` over a free curve
//! `rope := curve(a, b)`.
//!
//! The curve is the solution of its energy's Euler–Lagrange equation (`extremal.rs`): a function
//! of its ends and its length, its shape solved inside it, so it adds no unknown to the drawing.
//! This module is what the drawing knows of it:
//!
//! - **The energy**: every `minimizes`/`maximizes` statement over one curve is one energy, its
//!   terms summed into the curve's definition (`CurveBody::Extremal`), compiled once per text.
//! - **What presses it**: a held point the curve is stated to pass (`peg coincident rope`, the
//!   point held) is part of its problem — a peg, a corner there — and its row is absorbed (it
//!   compiles none).  Against a curve of held length, held is having no freedom left, by a `fix`
//!   or by the dimensions placing it (`Sketch::placed`, #130).  A held line the curve is stated to
//!   touch (`rope touches floor`, #149) is part of it too — a slide, a corner on the line where the curve chooses, no force along the
//!   line.  A row reading the curve and geometry still free is the drawing's, read through the
//!   curve's contract like any curve's: a free line tangent to a hanging rope moves onto it.  A
//!   row whose every other operand is held and is neither is refused where the curve's length is
//!   held: a held line pushed against the rope meets it at a corner, so no smooth tangency to it
//!   is a minimiser (`touches` says so).  Where nothing holds the length, it is what sets it.
//! - **Its length**: the curve's own unknown (`CurveE::length`).  Held by a `length` row it is
//!   that; determined by the rest of the drawing — a placed point the curve passes, a held line
//!   it touches — it is solved for (`own_held`); left free by everything, it is wherever the
//!   energy is stationary in it — transversality, `H = 0` at the end — which its problem finds with
//!   its shape (`extremal::Ends::free`), and the energy's first statement carries the row that
//!   says so.
//! - **Its directions**, of a curve whose energy reads its curvature (#136, `extremal/bend.rs`): two
//!   more numbers of its own (`CurveE::turns`), each held where the drawing determines it, by
//!   the same question as its length, else where the energy is stationary in it — no moment.
//! - **In space** (#138): a curve between points no one plane holds is read as a curve traced in
//!   space (`Sketch::hung`), its shape `extremal::space`'s over its ends' lifts and its length.  What
//!   reads it is a traced curve's contact; its length is settled as any other's.
//! - **The verdict**: minimum, maximum, saddle or degenerate (`extremal::verdict`), or none found.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::constraints::{Arg, CKind, Constraint};
use crate::expr::Ast;
use crate::extremal::{bend, space, Ends};
use crate::kernels::Kernel;
use crate::model::{EntKind, EntRef, Sketch};
use std::collections::BTreeMap;

/// What an integrand may read: the point, the unit tangent there, and the signed curvature,
/// positive where the curve turns counter-clockwise — and of a curve in space each one's `z` (#138).
pub const BOUND: [&str; 7] = ["p.x", "p.y", "t.x", "t.y", CURVATURE, "p.z", "t.z"];
/// The curvature, under the name an integrand is stated in (#136).
pub const CURVATURE: &str = "kappa";

/// `text` over `p.x`, `p.y`, `t.x`, `t.y` (`flatten::values::settle_integrand`) checked: it
/// compiles, and the power of length it carries (`power`), none under zero.
/// `space`: over a curve in space, which alone has a `z` and has no signed curvature.
pub fn integrand(text: &str, units: crate::units::Units, space: bool) -> Result<u32, String> {
    crate::extremal::Lagrangian::over(&[(1.0, text)], false, units, space)?;
    Ok(power(&crate::expr::parse_in(text, units)?.body)?.round().max(0.0) as u32)
}

/// Why an integrand reads what its curve does not have, where it does: a `z` of one drawn in a
/// plane, the signed curvature of one in space (#138).
pub fn unbound(text: &str, units: crate::units::Units, space: bool) -> Option<&'static str> {
    let reads = crate::expr::parse_in(text, units).ok()?.body.deps();
    let any = |names: &[&str]| names.iter().any(|n| reads.contains(*n));
    match space {
        true => any(&[CURVATURE]).then_some(crate::extremal::flow::NO_KAPPA),
        false => any(&["p.z", "t.z"]).then_some(crate::extremal::flow::NO_Z),
    }
}

/// The power of length an integrand carries — `p.y` is one, a length's integrand none.  The point is a length and the integrand is
/// dimension-checked, refused where it mixes dimensions or is an angle; any power of length is
/// an energy (a speed `sqrt(h - p.y)`, a slowness `1 / sqrt(h - p.y)`, a hyperbolic weight
/// `1 / p.y`, a curvature's square), and the row's tolerance takes the nearest whole one, none
/// under zero.
fn power(body: &Ast) -> Result<f64, String> {
    let length = |v: f64| crate::expr::Aff::of_dim(v, crate::units::Dim::LENGTH);
    let env: BTreeMap<String, crate::expr::Aff> = BOUND
        .iter()
        .zip([length(1.3), length(0.7), crate::expr::Aff::num(0.6), crate::expr::Aff::num(0.8),
              crate::expr::Aff::of_dim(0.9, crate::units::Dim::SCALAR.div(crate::units::Dim::LENGTH)),
              length(0.4), crate::expr::Aff::num(0.5)])
        .map(|(k, v)| (k.to_string(), v))
        .collect();
    let a = crate::expr::eval(body, &env).map_err(String::from)?;
    if !a.dim.ang.is_zero() {
        return Err("an integrand is a length or a power of one, never an angle".into());
    }
    if !a.dim.is_length_power() {
        return Err(format!("an integrand is a length or a power of one, never {}", a.dim.name()));
    }
    Ok(a.dim.len.value())
}

/// Whether an energy constraint is a `maximizes`'s term.
pub fn maximizes(c: &Constraint) -> bool {
    matches!(c.args[4], Arg::Bool(true))
}

/// The most lines one free curve touches (`touches`): their points are its columns, four a line,
/// after `u`, its ends and its length, and a kernel reads at most `tape::MAX_VARS` of them.
pub const MAX_SLIDES: usize = (crate::tape::MAX_VARS - 6) / 4;

/// The definition key an energy's Lagrangian is shared under: its terms as written, signed, and
/// how many pegs its curves pass and lines they touch (which set its contacts' constant widths) —
/// and the unit it was compiled in, since a length in its text (`(1in)^2`) is a number of that: one
/// a paste brings from a document in another is no definition of this one's (#132).
fn key_of(terms: &[(f64, String)], maximize: bool, pegs: usize, slides: usize,
          units: crate::units::Units, space: bool) -> String {
    let t: Vec<String> = terms.iter().map(|(c, s)| format!("{c}*({s})")).collect();
    let way = if maximize { "max" } else { "min" };
    let way = if space { format!("{way}3") } else { way.to_string() };
    format!("extremal:{way}:{pegs}:{slides}:{}:{}", units.name(), t.join("+"))
}

/// One free curve's energy, as `Sketch::settle_variational` last read it.
#[derive(Clone, Debug, Default)]
pub struct Energy {
    pub curve: usize,
    /// The energy's statements' constraints; the lowest carries the transversality row.
    pub members: Vec<u32>,
    pub maximize: bool,
    /// The held points it passes, by a `fix` or placed by the drawing: the rows that state each,
    /// and the point.
    pub pegs: Vec<(u32, u32)>,
    /// The held lines it touches (`touches`, #149): the rows that state each, and the line.
    pub slides: Vec<(u32, u32)>,
    /// The pegs' places along the curve (their contacts' own unknowns): the curve's problem says
    /// where they are, so while it has the peg they are no column of the drawing's
    /// (`Sketch::free_indices`) — kept out of the solve, never marked held, so nothing a copy or
    /// a save reads changes.
    pub held: Vec<u32>,
    /// Nothing in the drawing holds its length: it is where the energy is stationary in it, found
    /// with the curve's shape (`extremal::Ends::free`), and the energy's first statement carries
    /// the row that says so.
    pub free_len: bool,
    /// That length, where the energy has one (`stationary_length`, at the pose it was settled at).
    pub stationary: Option<f64>,
    /// Nothing holds its length and no length makes the energy stationary (a hanging rope only
    /// lowers its energy as it lengthens): no row is stated for it, since one would send the
    /// solve after a length that is not there, and the length is left a freedom (W114).
    pub unsettled: bool,
    /// The number a row holding its length states, if one does.
    pub stated: Option<f64>,
    /// Its integrand reads the curvature (#136), so its ends' directions are its own numbers
    /// (`CurveE::turns`): which of them the drawing leaves free, each where the energy is
    /// stationary in it — no moment there — and the power of length the integrand carries.
    pub bends: bool,
    pub free_turns: [bool; 2],
    pub power: f64,
    /// Its curve stands in space (#138): the traced curve it is read as (`Sketch::hung`).
    pub hung: Option<u32>,
}

impl Energy {
    pub fn leader(&self) -> Option<u32> {
        self.members.iter().min().copied()
    }

    /// What the drawing leaves it to choose: its directions at its start and its end, and its
    /// length (`extremal::chosen`).
    fn choices(&self) -> [bool; 3] {
        [self.free_turns[0], self.free_turns[1], self.free_len]
    }
}

impl Sketch {
    /// Bring every free curve's energy into step with the constraints — at the seams where the
    /// expressions are (`add`, `remove`, `graft`, a document read, the end of elaboration): its
    /// definition compiled from its terms, its pegs, whether its length is free.  Returns what is
    /// refused, by constraint id: an energy over anything but a free curve, a held row pressing
    /// one that is not a peg, a touch of anything but a held line by a free curve.
    pub fn settle_variational(&mut self) -> Vec<(u32, String)> {
        self.settle_energies(true)
    }

    /// `settle_variational` where a row or an entity was added and nothing refused is asked: of a
    /// drawing with no free curve, and none a moment ago, there is nothing to bring into step, and
    /// no row is read to say so (#1986).
    pub(crate) fn keep_variational(&mut self) {
        self.settle_energies(false);
    }

    fn settle_energies(&mut self, said: bool) -> Vec<(u32, String)> {
        // a face's stretch of a free curve is no free curve of its own: it is the one it was cut
        // from, read there (`Sketch::curve_shape`)
        let free: Vec<usize> = (0..self.curves.len())
            .filter(|&i| self.curve_extremal(i) && self.curves[i].trim.is_none())
            .collect();
        if !said && free.is_empty() && self.variational.is_empty() {
            return Vec::new();
        }
        let mut faults = Vec::new();
        let mut energies: BTreeMap<usize, Energy> =
            free.iter().map(|&i| {
                let hung = self.hung(i).map(|t| t as u32);
                (i, Energy { curve: i, free_len: true, hung, ..Energy::default() })
            }).collect();
        let mut terms: BTreeMap<usize, Vec<(f64, String)>> = BTreeMap::new();
        for c in &self.constraints {
            if c.kind != CKind::Stationary || c.claim {
                continue;
            }
            let e = c.args[0].ent();
            let Some(en) = (e.kind == EntKind::Curve).then(|| energies.get_mut(&e.i())).flatten() else {
                faults.push((c.id, "an energy states the shape of a free curve, `curve(a, b)`".into()));
                continue;
            };
            let Arg::Str(text) = &c.args[2] else { continue };
            en.members.push(c.id);
            en.maximize = maximizes(c);
            if let Ok(p) = crate::expr::parse_in(text, self.units) {
                en.bends |= p.body.deps().contains(CURVATURE);
                en.power = power(&p.body).unwrap_or(0.0);
            }
            terms.entry(e.i()).or_default().push((c.args[1].num(), text.clone()));
        }
        // what reads each free curve: its length, a peg, the drawing — or a held row pressing it
        let mut pressing = Vec::new();
        // what presses a curve that bends anywhere but at its ends
        let mut bent = Vec::new();
        // the rows whose other geometry no `fix` holds whole, which the drawing may place: each
        // with its curve and that geometry's columns
        let mut open: Vec<(u32, usize, CKind, Vec<u32>)> = Vec::new();
        for c in &self.constraints {
            if !c.acts() || c.kind == CKind::Stationary {
                continue;
            }
            let Some(e) = c.args.iter().find_map(|a| match a {
                Arg::Ent(e) if e.kind == EntKind::Curve && energies.contains_key(&e.i()) => Some(*e),
                Arg::Ent(e) => self.hung_curve(*e).map(|i| EntRef::new(EntKind::Curve, i)),
                _ => None,
            }) else {
                if c.kind == CKind::CurveTouchesLine {
                    let why = "only a free curve, `curve(a, b)`, is pressed onto a line where it chooses";
                    faults.push((c.id, why.into()));
                }
                continue;
            };
            let own = self.entity_params(e);
            let aux = c.aux_params();
            let others: Vec<u32> = c
                .params_on(self, None)
                .into_iter()
                .filter(|p| !own.contains(p) && !aux.contains(p) && !self.params[*p as usize].fixed)
                .collect();
            let others_held = others.is_empty();
            let en = energies.get_mut(&e.i()).expect("a free curve");
            // the direction a curve that bends is held in at an end is its own number's to take
            let at_end = c.tangent_at().is_some_and(|(_, at, on)| self.free_curve_end(on, at).is_some());
            if (en.bends || en.hung.is_some()) && at_end {
                continue;
            }
            if (en.bends || en.hung.is_some()) && !matches!(c.kind, CKind::CurveLength) {
                match (c.kind, others_held) {
                    (CKind::CurveTouchesLine, _) => bent.push((c.id, None)),
                    (_, true) => bent.push((c.id, Some(e.i()))),
                    _ => open.push((c.id, e.i(), c.kind, others)),
                }
                continue;
            }
            match c.kind {
                CKind::CurveLength if others_held => {
                    en.free_len = false;
                    en.stated = Some(c.args[1].num());
                }
                CKind::CurveLength => {}
                CKind::PointOnCurve if others_held => {
                    if let Arg::Ent(p) = c.args[0] {
                        en.pegs.push((c.id, p.idx));
                    }
                }
                // a line held or not: its points are the curve's columns, so the curve moves with
                // it — up to what one kernel's columns hold
                CKind::CurveTouchesLine if en.slides.len() < MAX_SLIDES => {
                    en.slides.push((c.id, c.args[1].ent().idx))
                }
                CKind::CurveTouchesLine => faults.push((
                    c.id,
                    format!("a free curve touches at most {MAX_SLIDES} lines where it chooses"),
                )),
                _ if others_held => pressing.push((c.id, e.i())),
                _ => open.push((c.id, e.i(), c.kind, others)),
            }
        }
        // against a curve of held length, geometry the rest of the drawing leaves no freedom
        // presses it as geometry a `fix` holds does (#130).  One whose length nothing states is
        // left to what the drawing determines of it: a point placed on it sets the length
        // (`own_held`)
        open.retain(|(_, i, ..)| !energies[i].free_len);
        // held geometry the curve passes sets a length nothing else holds, and presses no other
        bent.retain(|(_, i): &(u32, Option<usize>)| i.is_none_or(|i| !energies[&i].free_len));
        if !open.is_empty() {
            let placed = self.placed();
            for (cid, i, kind, others) in open {
                if !others.iter().all(|p| placed.contains(p)) {
                    continue;
                }
                if energies[&i].bends || energies[&i].hung.is_some() {
                    bent.push((cid, Some(i)));
                    continue;
                }
                match (kind, &self.constraint(cid).expect("a row read above").args[0]) {
                    (CKind::PointOnCurve, Arg::Ent(p)) => {
                        energies.get_mut(&i).expect("a free curve").pegs.push((cid, p.idx))
                    }
                    _ => pressing.push((cid, i)),
                }
            }
        }
        faults.extend(bent.into_iter().map(|(cid, i)| (cid, match i.and_then(|i| energies[&i].hung) {
            Some(_) => "a free curve in space whose length is held is held at its two ends alone: held \
                geometry it passes between them would press it there, and nothing states that force",
            None => "a curve whose energy reads its curvature is held at its two ends alone: held geometry \
             it passes or touches between them would press it there, and nothing states that force",
        }.to_string())));
        // a held line or circle against a curve of held length presses it into a corner; against
        // one whose length nothing holds, it is what may set the length (`own_held`)
        for (cid, i) in pressing {
            if !energies[&i].free_len {
                faults.push((
                    cid,
                    "a held line or circle pushed against a free curve of held length meets it at a \
                     corner, so it cannot be tangent there; a held point the curve passes is a peg, \
                     and a held line it touches where it chooses is `curve touches line`"
                        .into(),
                ));
            }
        }
        // each curve's definition, compiled once per energy as written
        for (&i, en) in &energies {
            let ts = terms.get(&i).cloned().unwrap_or_default();
            let key = key_of(&ts, en.maximize, en.pegs.len(), en.slides.len(), self.units,
                             en.hung.is_some());
            let def = match self.curve_defs.iter().position(|d| d.name == key) {
                Some(d) => d,
                None => {
                    let lag = if ts.is_empty() {
                        None
                    } else {
                        let refs: Vec<(f64, &str)> = ts.iter().map(|(c, s)| (*c, s.as_str())).collect();
                        crate::extremal::Lagrangian::over(&refs, en.maximize, self.units,
                                                           en.hung.is_some()).ok()
                    };
                    self.curve_defs.push(crate::model::extremal_def(key, lag, en.pegs.len(), en.slides.len()));
                    self.curve_defs.len() - 1
                }
            };
            self.curves[i].def = def as u32;
            self.curves[i].pegs = en.pegs.iter().map(|&(_, p)| p).collect();
            self.curves[i].slides = en.slides.iter().map(|&(_, l)| l).collect();
            let bends = self.extremal_lagrangian(i).is_some_and(|l| l.bends());
            match (bends, self.curves[i].turns) {
                (true, None) => {
                    let ends = self.extremal_ends(i);
                    let name = self.params[self.curves[i].length.expect("a free curve's") as usize].name.clone();
                    let name = name.trim_end_matches(".length").to_string();
                    let t = crate::extremal::bend::directions(&ends, 1.0);
                    let turns = [("a", t[0]), ("b", t[1])].map(|(n, v)| {
                        self.param_scaled(v, false, &format!("{name}.{n}.turn"), ends.len) as u32
                    });
                    self.curves[i].turns = Some(turns);
                }
                (false, Some(t)) => {
                    self.curves[i].turns = None;
                    t.iter().for_each(|&p| self.params[p as usize].fixed = true);
                }
                _ => {}
            }
        }
        for en in energies.values_mut() {
            en.held = en
                .pegs
                .iter()
                .filter_map(|&(cid, _)| self.constraint(cid)?.family_contact().map(|(_, t)| t))
                .collect();
        }
        self.variational = energies.into_values().collect();
        self.settle_hung();
        self.settle_free_lengths();
        self.settle_hung();
        faults
    }

    /// The curves in space read by their contacts as their problems now stand, whether each finds
    /// its length among them.
    fn settle_hung(&mut self) {
        for k in 0..self.variational.len() {
            let (i, hung) = (self.variational[k].curve, self.variational[k].hung);
            if let Some(t) = hung {
                self.traced[t as usize].body = crate::traced::Body::hung(self.hung_consts(i));
            }
        }
    }

    /// The parameters the drawing places without its free curves: those no motion its rows leave
    /// moves, no row reading a free curve among them — a point pinned by its dimensions as one
    /// pinned by a `fix`.  Asked where those rows put it, solved for by themselves: a seed may
    /// stand where they are singular.  None where it cannot be asked (`NUMERIC_MAX`).
    fn placed(&self) -> std::collections::BTreeSet<u32> {
        let mut apart = self.clone();
        let lengths: Vec<u32> = (0..self.curves.len())
            .filter(|&i| self.curve_extremal(i))
            .filter_map(|i| self.curves[i].length)
            .collect();
        apart.variational.clear();
        apart.constraints.retain(|c| {
            c.kind != CKind::Stationary && !c.params_on(self, None).iter().any(|p| lengths.contains(p))
        });
        // what those rows do not read is no question of theirs: a contact's place along a curve that
        // had no shape when it was stated is no number yet
        let mut read = vec![false; apart.params.len()];
        for c in apart.constraints.iter().filter(|c| c.states_rows()) {
            for p in c.params_on(&apart, None) {
                read[p as usize] = true;
            }
        }
        for d in apart.derived() {
            if read[d.param as usize] {
                d.terms.iter().for_each(|&(b, _)| read[b as usize] = true);
            }
        }
        for (p, read) in apart.params.iter_mut().zip(&read) {
            p.fixed |= !read;
        }
        crate::solve::solve(&mut apart, crate::solve::SolveOpts::default());
        let mut sys = crate::system::System::new(&apart);
        if sys.n_free > crate::diagnose::NUMERIC_MAX {
            return Default::default();
        }
        let z = sys.z0(&apart);
        let jac = sys.conditioned(&z);
        if z.iter().chain(&jac.as_mat().data).any(|v| !v.is_finite()) {
            return Default::default();
        }
        let still = still(jac.as_mat()).unwrap_or_default();
        (0..self.params.len() as u32)
            .filter(|&p| {
                usize::try_from(sys.col_of[p as usize])
                    .is_ok_and(|c| still.get(c).copied().unwrap_or(false))
            })
            .collect()
    }

    /// Whether each length no row holds is free: where the drawing determines it — a point placed
    /// below the span that the rope passes, a held deck it touches — it is solved for like any
    /// unknown, and only where the drawing leaves it free is it where the energy is stationary in
    /// it (`own_held`) — if the energy has such a length at all (`unsettled` where not).
    /// Judged with no transversality row stated, at a pose where every such curve has a shape.
    fn settle_free_lengths(&mut self) {
        let cand: Vec<usize> =
            (0..self.variational.len()).filter(|&k| self.variational[k].free_len && !self.variational[k].members.is_empty()).collect();
        let bent: Vec<usize> = (0..self.variational.len())
            .filter(|&k| self.curves[self.variational[k].curve].turns.is_some()).collect();
        if cand.is_empty() && bent.is_empty() {
            return;
        }
        for &k in &cand {
            self.variational[k].free_len = false;
            let i = self.variational[k].curve;
            // a length seeded before the ends were placed may not reach: the build's seed again
            if let (Some(l), Some(path)) = (self.curves[i].length, self.chord_through(i)) {
                let len = &mut self.params[l as usize].value;
                if !(*len > path * (1.0 + 1e-9)) {
                    *len = crate::extremal::shoot::EASY * path;
                }
            }
        }
        self.settle_hung();
        // one that bends has no shape in directions read off ends since placed elsewhere
        for &k in &bent {
            let (i, stated) = (self.variational[k].curve, self.variational[k].stated);
            // each direction a line holds, along it: a tangency's slope is flat square to its line
            for (e, p) in self.curves[i].turns.into_iter().flatten().enumerate() {
                if let Some(v) = self.held_turn(i, e, self.params[p as usize].value) {
                    self.params[p as usize].value = v;
                }
            }
            if self.curve_shape(i).is_some() {
                continue;
            }
            if let (Some(l), Some(path)) = (self.curves[i].length, self.chord_through(i)) {
                let len = &mut self.params[l as usize];
                if !(len.fixed || len.value > path * (1.0 + 1e-9)) {
                    len.value = stated.filter(|d| *d > path).unwrap_or(crate::extremal::shoot::EASY * path);
                }
            }
            self.start_turns(i, [false; 2]);
        }
        // and its contacts' places where it now passes, so each reads what it will
        self.seed_free_contacts();
        // the directions of the curves that bend first, their lengths free to give; then, each
        // free one's row stated (no moment there), the lengths
        let ask = |sk: &Sketch, of: &[usize]| -> Vec<Vec<bool>> {
            if of.is_empty() {
                return Vec::new();
            }
            let own: Vec<(usize, Vec<u32>)> = of.iter().map(|&k| {
                let i = sk.variational[k].curve;
                let c = &sk.curves[i];
                (i, c.turns.into_iter().flatten().chain(c.length).collect())
            }).collect();
            sk.own_held(&own).unwrap_or_else(|| own.iter().map(|(_, o)| vec![false; o.len()]).collect())
        };
        let held = ask(self, &bent);
        for (&k, h) in bent.iter().zip(&held) {
            self.variational[k].free_turns = [!h[0], !h[1]];
        }
        let held = ask(self, &cand);
        for (&k, h) in cand.iter().zip(&held) {
            if h.last() == Some(&true) {
                continue;
            }
            self.variational[k].free_len = true;
            let len = self.stationary_length(self.variational[k].curve);
            let e = &mut self.variational[k];
            (e.free_len, e.stationary, e.unsettled) = (len.is_some(), len, len.is_none());
        }
    }

    /// For each free curve of `curves`, whether the drawing determines each of its own numbers
    /// asked of — its length, and the directions of one that bends: at the present
    /// pose, with every row but the length's stationarity, hold what the rows reading no free curve
    /// determine and the curve's own ends (its inputs, the drawing's to move), and ask whether any
    /// motion left changes the number.  A point on the curve that is itself free moves with it and
    /// holds nothing; a point the drawing places holds it.  A rank question, since what a structural
    /// count sees cannot tell a deck's slide along itself from a freedom of the length.  `None`
    /// where it cannot be asked (no shape at the pose, or past `NUMERIC_MAX` unknowns): every such
    /// length is then free, as it was.
    fn own_held(&self, curves: &[(usize, Vec<u32>)]) -> Option<Vec<Vec<bool>>> {
        let mut sys = crate::system::System::new(self);
        let n = sys.n_free;
        if n > crate::diagnose::NUMERIC_MAX {
            return None;
        }
        let z = sys.z0(self);
        let jac = sys.conditioned(&z);
        if z.iter().chain(&jac.as_mat().data).any(|v| !v.is_finite()) {
            return None;
        }
        let col = |p: u32| -> Option<usize> { usize::try_from(sys.col_of[p as usize]).ok() };
        // the rows reading no free curve, and the columns they determine
        let lengths: Vec<usize> = (0..self.curves.len())
            .filter(|&i| self.curve_extremal(i))
            .flat_map(|i| self.curves[i].length.into_iter()
                .chain(self.curves[i].turns.into_iter().flatten()))
            .filter_map(col)
            .collect();
        let (adj, _) = sys.structure();
        let apart: Vec<usize> = (0..adj.len()).filter(|&r| !adj[r].iter().any(|c| lengths.contains(c))).collect();
        let determined = still(jac.select_rows(&apart).as_mat())?;
        curves
            .iter()
            .map(|(i, own)| {
                let i = *i;
                let own: Vec<Option<usize>> = own.iter().map(|&p| col(p)).collect();
                let mut held = determined.clone();
                // its inputs: its ends, and the points of the lines it touches
                for p in self.entity_params(EntRef::new(EntKind::Curve, i)) {
                    if let Some(c) = col(p) {
                        held[c] = true;
                    }
                }
                own.iter().flatten().for_each(|&c| held[c] = false);
                let keep: Vec<usize> = (0..n).filter(|&c| !held[c]).collect();
                let m = jac.as_mat();
                let mut sub = crate::linalg::Mat::zeros(m.rows, keep.len());
                for r in 0..m.rows {
                    for (k, &c) in keep.iter().enumerate() {
                        sub.data[r * keep.len() + k] = m.data[r * m.cols + c];
                    }
                }
                let still = still(&sub)?;
                let place = |c: usize| keep.iter().position(|&k| k == c).expect("asked of, so kept");
                // one a `fix` holds is no column
                Some(own.iter().map(|c| c.is_none_or(|c| still[place(c)])).collect())
            })
            .collect()
    }

    /// The path a free curve must at least cover: from its start through its pegs to its end.
    fn chord_through(&self, i: usize) -> Option<f64> {
        if self.hung(i).is_some() {
            let o = self.hung_columns(i);
            let d = crate::space::distance([o[0], o[1], o[2]], [o[3], o[4], o[5]]);
            return (d > 0.0).then_some(d);
        }
        let v = self.curve_vars(i, 0.0);
        let mut path = vec![(v[1], v[2])];
        path.extend(self.curves[i].pegs.iter().map(|&p| self.point_xy(p as usize)));
        path.push((v[3], v[4]));
        let chord: f64 = path.windows(2).map(|w| (w[1].0 - w[0].0).dhypot(w[1].1 - w[0].1)).sum();
        (chord > 0.0).then_some(chord)
    }

    /// Seed what was seeded before the free curves had a shape — elaboration's last word on them,
    /// once each energy is known (`program::variational::settle`):
    ///
    /// - a length a row states, at its number;
    /// - a length nothing holds, where the energy is stationary in it (`stationary_length`);
    /// - a length the drawing determines (`own_held`), a gentle sag over the path, for the
    ///   solve to find;
    /// - a contact's place along a free curve that had no place to start (the curve had no shape
    ///   when the contact was stated: `curve_nearest_by` said NaN), where the curve now passes
    ///   nearest.
    ///
    /// Returns the curves whose length is free and settles nowhere: no length makes their energy
    /// stationary (a hanging rope only lowers its energy as it lengthens).
    pub fn seed_extremals(&mut self) -> Vec<usize> {
        let mut unsettled = Vec::new();
        for k in 0..self.variational.len() {
            let e = &self.variational[k];
            let (i, stated) = (e.curve, e.stated);
            let Some(l) = self.curves[i].length else { continue };
            // its length where a row says, else where the energy is stationary in it, else — the
            // drawing determining it — a gentle sag over the path, for the solve to find; the
            // seed it was built with read its ends before they were placed
            match stated {
                Some(d) if d > 0.0 => self.params[l as usize].value = d,
                _ if e.members.is_empty() => {}
                _ if e.free_len => {
                    if let Some(len) = e.stationary {
                        self.params[l as usize].value = len;
                    }
                }
                _ if e.unsettled => unsettled.push(i),
                _ => {
                    if let Some(path) = self.chord_through(i) {
                        self.params[l as usize].value = crate::extremal::shoot::EASY * path;
                    }
                }
            }
        }
        self.seed_turns();
        self.seed_free_contacts();
        unsettled
    }

    /// The directions of each curve that bends: its arc's, and from there where those nothing holds
    /// carry no moment.
    fn seed_turns(&mut self) {
        for k in 0..self.variational.len() {
            let (i, free) = (self.variational[k].curve, self.variational[k].free_turns);
            self.start_turns(i, free);
            let (Some(turns), Some(lag)) = (self.curves[i].turns, self.extremal_lagrangian(i)) else {
                continue;
            };
            let ends = self.extremal_ends(i);
            let found = crate::extremal::bounded(lag, || bend::relaxed(lag, &ends, free));
            let Some((at, _)) = found else { continue };
            for (p, v) in turns.into_iter().zip(at.turns.into_iter().flatten()) {
                self.params[p as usize].value = v;
            }
        }
    }

    /// Which side of its chord a point drawn on free curve `i` stands, 1 its left: the side the
    /// curve bows to, which its energy alone may not tell.
    fn bows_to(&self, i: usize, ends: &Ends) -> Option<f64> {
        let d = [ends.b[0] - ends.a[0], ends.b[1] - ends.a[1]];
        let size = d[0] * d[0] + d[1] * d[1];
        self.constraints.iter().filter_map(|c| c.holds_on()).find_map(|(at, on, _)| {
            let p = self.point_xy(at);
            let off = d[0] * (p.1 - ends.a[1]) - d[1] * (p.0 - ends.a[0]);
            (on == EntRef::new(EntKind::Curve, i) && off.abs() > 1e-6 * size).then(|| off.signum())
        })
    }

    /// The directions free curve `i`'s arc leaves its ends in, and at each that is not `free`
    /// the one a line holds it in.
    fn start_turns(&mut self, i: usize, free: [bool; 2]) {
        let (Some(turns), Some(lag)) = (self.curves[i].turns, self.extremal_lagrangian(i)) else {
            return;
        };
        let ends = self.extremal_ends(i);
        let (chord, arc) = (ends.chord().1, bend::bowed(lag, &ends, self.bows_to(i, &ends)));
        let at: [f64; 2] = std::array::from_fn(|k| {
            // on along the line rather than back; square to it, to the arc's side
            let near = chord + 1e-3 * (arc[k] - chord);
            let held = if free[k] { None } else { self.held_turn(i, k, near) };
            held.unwrap_or(arc[k])
        });
        for (p, v) in turns.into_iter().zip(at) {
            self.params[p as usize].value = v;
        }
    }

    /// A contact's place along a free curve that had no place to start (the curve had no shape
    /// when the contact was stated: `curve_nearest_by` said NaN), where the curve now passes
    /// nearest.
    fn seed_free_contacts(&mut self) {
        let reseed: Vec<(usize, u32)> = (0..self.constraints.len())
            .filter_map(|j| {
                let (e, t) = self.constraints[j].family_contact()?;
                (self.curve_extremal(e.i()) && !self.params[t as usize].value.is_finite()).then_some((j, t))
            })
            .collect();
        // and along one in space, whose contacts hold two numbers of place (#138)
        let hung: Vec<(usize, usize, u32)> = self.constraints.iter().enumerate()
            .filter_map(|(j, c)| {
                let (tr, first) = c.kind.contact_on(crate::constraints::SpecKind::Traced)?;
                self.hung_curve(c.args[tr].ent())?;
                Some((j, first, c))
            })
            .flat_map(|(j, first, c)| (first..first + 2).filter_map(move |s| match c.args.get(s) {
                Some(Arg::Param(p)) => Some((j, s, *p)),
                _ => None,
            }))
            .filter(|&(.., p)| !self.params[p as usize].value.is_finite())
            .collect();
        for (j, slot, p) in hung {
            let c = &self.constraints[j];
            self.params[p as usize].value = crate::constraints::seed_param(self, c.kind, &c.args, slot);
        }
        for (j, t) in reseed {
            let c = &self.constraints[j];
            let (_, slot) = c.kind.contact_on(crate::constraints::SpecKind::Curve).expect("a curve contact");
            self.params[t as usize].value = crate::constraints::seed_param(self, c.kind, &c.args, slot);
        }
    }

    /// The direction a line holds free curve `i` in at its end `k` (0 its start), whichever way
    /// along the line is nearer `near`.
    fn held_turn(&self, i: usize, k: usize, near: f64) -> Option<f64> {
        use crate::contact_rate::Word;
        let half = std::f64::consts::PI;
        self.constraints.iter().filter(|c| c.states_rows()).find_map(|c| {
            let (_, at, on) = c.tangent_at()?;
            let end = on == EntRef::new(EntKind::Curve, i) && self.free_curve_end(on, at) == Some(k as f64);
            let (true, Arg::Ent(l)) = (end, &c.args[1]) else { return None };
            let square = match c.rate_word() {
                Word::Parallel => 0.0,
                Word::Square => 0.5 * half,
                _ => return None,
            };
            let l = (l.kind == EntKind::Line).then(|| &self.lines[l.i()])?;
            let (p, q) = (self.point_xy(l.p1 as usize), self.point_xy(l.p2 as usize));
            let along = (q.1 - p.1).datan2(q.0 - p.0) + square;
            Some(along - ((along - near) / half).round() * half)
        })
    }

    /// The length at which free curve `i`'s energy is stationary in it (`H = 0` at its end): what
    /// its own problem finds (`extremal::Ends::free`), and of one that bends bracketed over the
    /// lengths past its chord (`extremal::shoot::bracketed`).
    fn stationary_length(&self, i: usize) -> Option<f64> {
        if self.hung(i).is_some() {
            return self.hung_shape(i).map(|(_, o, s)| s.len(&o));
        }
        let at = self.extremal_ends(i);
        let Some(own) = at.turns else { return self.curve_shape(i).map(|(_, sh)| sh.len()) };
        let lag = self.extremal_lagrangian(i)?;
        let free = self.energy_of(i).map_or([false; 2], |e| e.free_turns);
        let chord = self.chord_through(i)?;
        crate::extremal::bounded(lag, || crate::extremal::shoot::bracketed(chord, |len| {
            let ends = Ends { len, ..at.clone() };
            let arc = bend::least(lag, &ends);
            let turns = Some(std::array::from_fn(|i| if free[i] { arc[i] } else { own[i] }));
            let (e, b) = bend::relaxed(lag, &Ends { turns, ..ends }, free)?;
            Some(bend::at(lag, &e, &b, 1.0, false)?.point.h)
        }))
    }

    /// The places of the pegs some free curve's problem has absorbed (`Energy::held`).
    pub fn pegged_places(&self) -> std::collections::BTreeSet<u32> {
        self.variational.iter().flat_map(|e| e.held.iter().copied()).collect()
    }

    /// The energy over free curve `i`, if one is stated.
    pub fn energy_of(&self, i: usize) -> Option<&Energy> {
        self.variational.iter().find(|e| e.curve == i && !e.members.is_empty())
    }

    /// Whether a peg stands where the drawing places it rather than where a `fix` holds it: where
    /// it is is a constant of its curve's problem, read off the pose.
    pub fn pegs_placed(&self) -> bool {
        let moves = |p: u32| {
            self.entity_params(EntRef::new(EntKind::Point, p as usize))
                .iter()
                .any(|&q| !self.params[q as usize].fixed)
        };
        self.variational.iter().any(|e| e.pegs.iter().any(|&(_, p)| moves(p)))
    }

    /// Whether constraint `cid` is a peg some free curve's problem has absorbed.
    pub fn is_peg(&self, cid: u32) -> bool {
        self.variational.iter().any(|e| e.pegs.iter().any(|&(c, _)| c == cid))
    }
}

/// Which columns no motion the rows of `m` leave moves.
fn still(m: &crate::linalg::Mat) -> Option<Vec<bool>> {
    /// A null vector's component below this is no motion of the column.
    const STILL: f64 = 1e-7;
    let rn = crate::linalg::rank_and_nullspace_with(m, crate::linalg::Tol::Abs(crate::system::RANK_TOL));
    let null = rn.converged.then(|| rn.null())?;
    Some((0..m.cols).map(|c| (0..null.cols).all(|k| null.data[c * null.cols + k].abs() <= STILL)).collect())
}

/* -- the length's stationarity ------------------------------------------------------------ */

/// The energy constraint `cid`'s rows, where it leads its energy: one, the length its problem finds, where
/// its curve's length nothing holds, and one, no moment, at each end of a curve that bends which
/// nothing holds the direction of; none otherwise.
pub fn rows(sk: &Sketch, cid: u32) -> usize {
    let Some(c) = sk.constraint(cid) else { return 0 };
    let e = c.args[0].ent();
    if e.kind != EntKind::Curve || sk.extremal_lagrangian(e.i()).is_none() {
        return 0;
    }
    match sk.energy_of(e.i()) {
        Some(en) if en.leader() == Some(cid) => en.choices().iter().filter(|c| **c).count(),
        _ => 0,
    }
}

/// Its columns: the curve's, `a`, `b`, the length.
pub fn columns(sk: &Sketch, cid: u32) -> Vec<u32> {
    sk.constraint(cid).map(|c| sk.entity_params(c.args[0].ent())).unwrap_or_default()
}

/// Its constants: the curve's problem — of one that bends, after which rows it states and the
/// power of length its integrand carries (`extremal::chosen`).
pub fn pack(sk: &Sketch, cid: u32) -> Vec<f64> {
    let Some(i) = sk.constraint(cid).map(|c| c.args[0].ent().i()) else { return Vec::new() };
    if sk.hung(i).is_some() {
        return sk.hung_consts(i).unwrap_or_default();
    }
    let mut k = sk.extremal_consts(i).unwrap_or_default();
    if let Some(e) = sk.energy_of(i).filter(|e| e.bends) {
        let head = e.choices().map(|c| if c { 1.0 } else { 0.0 });
        k.splice(0..0, head.into_iter().chain([e.power]));
    }
    k
}

/// Its kernel: the length over `[a, b, L, lines…]` less the one its problem finds.
pub fn kernel(sk: &Sketch, cid: u32) -> Kernel {
    let curve = sk.constraint(cid).map(|c| c.args[0].ent().i());
    if let Some(k) = curve.filter(|&i| sk.hung(i).is_some()).and_then(|i| sk.hung_consts(i)) {
        return Kernel { name: "transversal3", n_res: 1, n_par: space::OUTER, n_const: k.len(), degree: 1,
                        res: space::transversal_res, jac: space::transversal_jac, const_jac: None,
                        form: None };
    }
    let n_const = match curve.map(|i| &sk.curve_defs[sk.curves[i].def as usize].body) {
        Some(crate::model::CurveBody::Extremal(x)) => x.n_const(),
        _ => 0,
    };
    if curve.and_then(|i| sk.energy_of(i)).is_some_and(|e| e.bends) {
        use crate::extremal::{chosen_jac as jac, chosen_res as res};
        let n_res = rows(sk, cid);
        let (res, jac): (crate::kernels::KernelFn, crate::kernels::KernelFn) = match n_res {
            1 => (res::<1>, jac::<1>),
            2 => (res::<2>, jac::<2>),
            _ => (res::<3>, jac::<3>),
        };
        return Kernel { name: "chosen", n_res, n_par: bend::OUTER, n_const: 4 + n_const, degree: 0,
                        res, jac, const_jac: None, form: None };
    }
    Kernel {
        name: "transversal",
        n_res: 1,
        n_par: curve.map_or(5, |i| sk.entity_params(EntRef::new(EntKind::Curve, i)).len()),
        n_const,
        degree: 1,
        res: crate::extremal::transversal_res,
        jac: crate::extremal::transversal_jac,
        const_jac: None,
        form: None,
    }
}

/* -- the verdict -------------------------------------------------------------------------- */

/// What a stationary curve is, by the second order (`extremal::verdict`) — or that none was
/// found, where the curve's problem has no solution from where it starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Extremum {
    Minimum,
    Maximum,
    Saddle,
    /// A motion the second order cannot see either way: no verdict.
    Degenerate,
    /// No stationary shape was found.
    Unsolved,
    /// Proven that no shape makes the energy least (`without_least`), or, of a `maximizes`, greatest.
    NoLeast,
    NoGreatest,
}

impl Extremum {
    pub fn name(self) -> &'static str {
        match self {
            Extremum::Minimum => "minimum",
            Extremum::Maximum => "maximum",
            Extremum::Saddle => "saddle",
            Extremum::Degenerate => "degenerate",
            Extremum::Unsolved => "unsolved",
            Extremum::NoLeast => "no least",
            Extremum::NoGreatest => "no greatest",
        }
    }

    /// The same verdict read for the energy's negation — what a `maximizes` asked about.
    fn turned(self) -> Extremum {
        match self {
            Extremum::Minimum => Extremum::Maximum,
            Extremum::Maximum => Extremum::Minimum,
            Extremum::NoLeast => Extremum::NoGreatest,
            other => other,
        }
    }
}

/// Every energy statement's verdict, by constraint, as each asked it: a `maximizes` that found a
/// maximum is answered `maximum`.
pub fn extrema(sk: &Sketch) -> Vec<(u32, Extremum)> {
    let mut out = Vec::new();
    for e in &sk.variational {
        if e.members.is_empty() {
            continue;
        }
        let v = match (e.hung, sk.curve_shape(e.curve)) {
            (Some(_), _) => sk.hung_shape(e.curve)
                .map_or(Extremum::Unsolved, |(lag, _, s)| space::verdict(&lag, &s)),
            (_, Some((lag, sh))) => crate::extremal::verdict(&lag, &sh, e.free_len, e.free_turns),
            _ if endless(sk, e) => Extremum::NoLeast,
            _ => Extremum::Unsolved,
        };
        // the Lagrangian is negated for a `maximizes`, so its minimum is the energy's maximum
        let v = if e.maximize { v.turned() } else { v };
        out.extend(e.members.iter().map(|&m| (m, v)));
    }
    out
}

/// **The energies proven to have no least**, each by its statements' constraints: one that only rises
/// with the curvature, or only falls, wherever the curve is and whichever way it goes
/// (`Lagrangian::one_way`), of a curve with an end the drawing lets turn.  Whatever shape is tried, its
/// last stretch bent a little farther the lower way has less: that is lower in the length bent, and
/// all it moves the end by in its square, so the rest makes that good for less.
pub fn without_least(sk: &Sketch) -> Vec<Vec<u32>> {
    let stated = sk.variational.iter().filter(|e| !e.members.is_empty() && endless(sk, e));
    stated.map(|e| e.members.clone()).collect()
}

fn endless(sk: &Sketch, e: &Energy) -> bool {
    e.bends && e.free_turns.contains(&true)
        && sk.extremal_lagrangian(e.curve).is_some_and(|lag| lag.one_way())
}

/// What energy constraint `cid`'s statement asked for: a minimum, or — `maximizes` — a maximum.
pub fn asked(sk: &Sketch, cid: u32) -> Extremum {
    match sk.constraint(cid).is_some_and(maximizes) {
        true => Extremum::Maximum,
        false => Extremum::Minimum,
    }
}

// Object file schema.
crate::record!(Energy { curve, members, maximize, pegs, slides, held, free_len, stationary, unsettled, stated,
    bends, free_turns, power, hung });
