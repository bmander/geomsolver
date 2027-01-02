//! Turned copies: what a `ring` is solved as (Solvent §12.3–12.4, issue #96).
//!
//! A ring's copies are entities like any other — drawn, picked, named `tip[2]`, read by a face
//! — but only the representative's (copy 0's) numbers are unknowns.  Copy `k`'s are the
//! representative's turned `k` steps of `τ/n` about the ring's centre: a **derived** parameter,
//! a fixed linear combination of parameters that are not (the representative's and the
//! centre's), so a free centre is no harder than a held one.  `System` solves the free columns
//! and folds a derived parameter's Jacobian into its bases by the chain rule (`Sketch::derived`);
//! nothing else in the sketch owns a column for it, and `settle_turns` writes its value wherever
//! a parameter vector is written.
//!
//! A turn about a **point** is in that point's view (or on the page), counter-clockwise in the
//! view's own coordinates; one about an **axis** is in space, right-handed about its direction,
//! which must be held — a free direction makes the turn nonlinear in it.  A curve owns no
//! parameter: a turned curve is evaluated as its representative and turned (`curve_point`).

use crate::fmath::Det;
use super::*;

/// Copy `copy` is the representative `rep` turned `k` steps of `τ/n` about `about`, a point or
/// an axis.  Of the same kind; points, circles, arcs and curves are recorded (the others own no
/// number a turn moves).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turn {
    pub copy: EntRef,
    pub rep: EntRef,
    pub about: EntRef,
    pub k: u32,
    pub n: u32,
}

/// **An image** (#578): copy `copy` is `rep`, an entity of a mirrored instance's body, reflected
/// in a plane of the frame the instance stands in.  Every number an entity owns is local — a
/// point drawn in a plane its two there, one in a spatial frame its three along the frame's axes
/// — so the image is the same numbers, some negated, in the image of what the representative is
/// drawn in: a point in the image of its plane (or in the same frame, its mirrored number
/// negated), a circle's or an arc's radius its own, an image datum's axis its direction reversed
/// or not and its place its own, an image plane standing where its representative does.  Linear
/// with weights ±1 wherever the frame stands, so a free frame is no harder than a held one.
/// Points, circles, arcs, axes and planes are recorded; lines, splines and curves are made of
/// points, which are reflected themselves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mirror {
    pub copy: EntRef,
    pub rep: EntRef,
    /// Which of the copy's numbers (`Sketch::mirrored_params`, in that order) are the
    /// representative's negated: bit `k` for the `k`-th.
    pub negated: u8,
    /// Whether the representative is one of the frame's datums the body draws over (a held
    /// point, `std.origin`) rather than something it made: drawn as itself still, and as its image
    /// only in what the body draws.  Both are held, so nothing is derived, and one image (an image
    /// datum's origin) may stand for several.
    pub datum: bool,
    /// Whether the representative is drawn too: a frame's datum, whose image is only what the
    /// images are drawn in, and what `starboard := port mirrored(front)` is the image of
    /// ([0.238]).  A mirrored instance's preimage is not.
    pub beside: bool,
    /// Whether the copy is its representative turned round where it stands (#1897), `-std.x`: a
    /// reading of the axis or the line there is and no figure, so never drawn.  An axis's
    /// direction is its representative's negated and its place its own; a line runs over the same
    /// two points the other way, and owns nothing.
    pub opposite: bool,
}

impl Turn {
    /// A ring's turn, where its copy, its representative and its centre all came along; a copy
    /// whose representative or centre did not stands free where it is.
    pub fn remapped(&self, map: &Remap) -> Option<Turn> {
        let Turn { copy, rep, about, k, n } = *self;
        Some(Turn { copy: map(copy)?, rep: map(rep)?, about: map(about)?, k, n })
    }
}

impl Mirror {
    /// A mirrored instance's image, where the image and its representative both came (#578).
    pub fn remapped(&self, map: &Remap) -> Option<Mirror> {
        let Mirror { copy, rep, negated, datum, beside, opposite } = *self;
        Some(Mirror { copy: map(copy)?, rep: map(rep)?, negated, datum, beside, opposite })
    }
}

/// What mirrored bodies' preimages are drawn as (`Sketch::images`, #578): each entity a body made
/// as its image, and each datum point bodies draw over as its images, one in each body's image of
/// the plane it is drawn in.
#[derive(Clone, Debug, Default)]
pub struct Images {
    pub of: std::collections::BTreeMap<EntRef, EntRef>,
    pub datums: std::collections::BTreeMap<EntRef, Vec<EntRef>>,
}

/// A derived parameter: its value is `Σ w·x[base] + plus`, over parameters that are not derived.
#[derive(Clone, Debug, PartialEq)]
pub struct Derivation {
    pub param: u32,
    pub terms: Vec<(u32, f64)>,
    pub plus: f64,
}

/// **A contact's place tied to an unknown** (`t == s + 120`, #75): `m` times the shared unknown
/// `of`, plus `c`.  Not an equation beside the contact's: the place is worked out, as a ring's
/// copy is, so the drawing counts one unknown for however many places are tied to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tie {
    pub param: u32,
    pub of: u32,
    pub m: f64,
    pub c: f64,
}

impl Tie {
    fn derivation(&self) -> Derivation {
        Derivation { param: self.param, terms: vec![(self.of, self.m)], plus: self.c }
    }
}

impl Derivation {
    /// Its value over a parameter vector — the one sum `System` and `settle_derivation` both take,
    /// so the two agree to the bit.
    pub fn value(&self, x: &[f64]) -> f64 {
        let mut v = 0.0;
        for &(b, w) in &self.terms {
            v += w * x[b as usize];
        }
        v + self.plus
    }
}

impl Turn {
    /// (cos, sin) of the turn — the core's own trigonometry, so every platform's bits agree.
    pub fn cos_sin(&self) -> (f64, f64) {
        let th = std::f64::consts::TAU * self.k as f64 / self.n as f64;
        let (s, c) = th.dsin_cos();
        (c, s)
    }
}

impl Sketch {
    /// Record a turn.  A turned arc's own rows — its ends on its circle — are the images of the
    /// representative's, so it has none (`Owner::Arc`): every reader of the constraints, the
    /// solve's and the plan's alike, sees the representative's alone.
    pub fn turn(&mut self, t: Turn) {
        let copy = t.copy;
        self.turns.push(t);
        if copy.kind == EntKind::Arc {
            self.derive(super::Owner::Arc(copy.idx));
        }
    }

    /// The turn copy `e` is, if it is one.
    pub fn turn_of(&self, e: EntRef) -> Option<&Turn> {
        self.turns.iter().find(|t| t.copy == e)
    }

    /// Record an image (#578).  Its rows are its representative's reflected, so an image arc has
    /// none of its own, as a turned arc has none, and an image axis none (its direction's length,
    /// its foot): the representative's hold for it (`Owner::Arc`, `Owner::Axis`).
    pub fn mirror(&mut self, m: Mirror) {
        let copy = m.copy;
        self.mirrors.push(m);
        match copy.kind {
            EntKind::Arc => self.derive(super::Owner::Arc(copy.idx)),
            EntKind::Axis => self.derive(super::Owner::Axis(copy.idx)),
            _ => {}
        }
    }

    /// **An image datum's axis reversed** (#578): axis `of`'s direction negated, standing where it
    /// does — no number of its own, and no row (`mirror`).
    pub fn image_axis(&mut self, of: usize, name: &str) -> usize {
        let d = self.axes[of].d.map(|p| -self.params[p as usize].value);
        let a = self.axis(d, name);
        let (copy, rep) = (EntRef::new(EntKind::Axis, a), EntRef::new(EntKind::Axis, of));
        self.mirror(Mirror { copy, rep, negated: 0b111, datum: false, beside: true,
                             opposite: false });
        a
    }

    /// **`copy` is `rep` turned round** (#1897): an axis the other way along the same line, or a
    /// line over the same two points from its end to its start.  Held where it is held, and no
    /// number and no row its own (`mirror`).
    pub fn oppose(&mut self, copy: EntRef, rep: EntRef) {
        let held: Vec<(u32, u32)> =
            self.mirrored_params(copy).into_iter().zip(self.mirrored_params(rep)).collect();
        for (c, r) in held {
            self.params[c as usize].fixed = self.params[r as usize].fixed;
        }
        let negated = if copy.kind == EntKind::Axis { 0b111 } else { 0 };
        self.mirror(Mirror { copy, rep, negated, datum: false, beside: true, opposite: true });
        self.settle_opposites();
    }

    /// What `e` is the opposite of (`oppose`), where it is one.
    pub fn opposite_of(&self, e: EntRef) -> Option<EntRef> {
        self.mirrors.iter().find(|m| m.opposite && m.copy == e).map(|m| m.rep)
    }

    /// Each opposite standing as what it is the opposite of stands now: while the drawing is
    /// built, where a direction may be read before every derived number is settled
    /// (`settle_turns`).
    pub fn settle_opposites(&mut self) {
        for k in 0..self.mirrors.len() {
            let m = self.mirrors[k];
            if !m.opposite || m.copy.kind != EntKind::Axis {
                continue;
            }
            let (copy, rep) = (self.mirrored_params(m.copy), self.mirrored_params(m.rep));
            for (k, (c, r)) in copy.into_iter().zip(rep).enumerate() {
                let v = self.params[r as usize].value;
                self.params[c as usize].value = if m.negated >> k & 1 == 1 { -v } else { v };
            }
        }
    }

    /// **An image datum plane** (#578): the plane over axes `u` and `v` standing where plane `at`
    /// does — the datum it is the image of, or where none is made the frame — its place `at`'s,
    /// derived, its origin drawn in it at `(0, 0)`, and no row: what a point of a mirrored body's
    /// drawn in one of its frame's datums is drawn in, imaged.
    pub fn image_plane(&mut self, u: usize, v: usize, at: usize, name: &str) -> usize {
        self.reflected_plane([u, v], at, 0, true, name)
    }

    /// The image of plane `at` whose axes' images are `[u, v]`: its place `at`'s, `negated` where
    /// it is reflected — `at` drawn too where `beside` says, else only its image.
    pub fn reflected_plane(&mut self, [u, v]: [usize; 2], at: usize, negated: u8, beside: bool,
                           name: &str) -> usize {
        let o = self.frames[at].chart.as_ref()
            .map_or([0.0; 3], |c| c.o.map(|q| self.params[q as usize].value));
        let op = self.plane_place(o, name);
        let origin = self.point(0.0, 0.0, true, &format!("{name}.origin"));
        let pi = self.chart_plane(u, v, op, origin);
        self.mirror(Mirror { copy: EntRef::frame(pi), rep: EntRef::frame(at), negated,
                             datum: false, beside, opposite: false });
        pi
    }

    /// **Axis `of` reflected in the world** ([0.238]): its direction and its place with the
    /// mirrored number of each negated, `m` the world's axis square to the mirror.
    pub fn reflected_axis(&mut self, of: usize, m: usize, beside: bool, name: &str) -> usize {
        let AxisE { d, a, ref class } = self.axes[of];
        let class = class.clone();
        let mut dir = d.map(|p| self.params[p as usize].value);
        dir[m] = -dir[m];
        let k = self.axis(dir, name);
        self.axes[k].class = class;
        for (p, q) in self.axes[k].a.into_iter().zip(a) {
            self.params[p as usize].fixed = self.params[q as usize].fixed;
        }
        let (copy, rep) = (EntRef::new(EntKind::Axis, k), EntRef::new(EntKind::Axis, of));
        self.mirror(Mirror { copy, rep, negated: 1 << m | 1 << (m + 3), datum: false, beside,
                             opposite: false });
        k
    }

    /// The image `e` is, if it is one.
    pub fn mirror_of_entity(&self, e: EntRef) -> Option<&Mirror> {
        self.mirrors.iter().find(|m| m.copy == e)
    }

    /// **What each preimage is drawn as** (#578): its image, by the preimage — the entities a
    /// mirrored body made — and the frame's datums its body draws over (a point, an axis, a
    /// plane), each drawn as itself, and as its image in what each mirrored body draws.
    pub fn images(&self) -> Images {
        let mut out = Images::default();
        for m in self.mirrors.iter().filter(|m| !m.opposite) {
            let datum = matches!(m.copy.kind, EntKind::Axis | EntKind::Frame);
            match m.datum || m.beside {
                // drawn itself, wherever it is read: its image is another figure
                true if !m.datum && !datum => {}
                true => out.datums.entry(m.rep).or_default().push(m.copy),
                false => {
                    out.of.insert(m.rep, m.copy);
                }
            }
        }
        out
    }

    /// Constraint `c` as it is drawn (#578): where it reads a mirrored body's preimage, each such
    /// entity read as its image, and a datum point it reads as the datum's image in the plane its
    /// images are drawn in — a constraint of the body's own; `None` for any other, drawn as it is.
    pub fn drawn_constraint(&self, c: &crate::constraints::Constraint, images: &Images)
        -> Option<crate::constraints::Constraint> {
        use crate::constraints::Arg;
        let reads = |a: &Arg| matches!(a, Arg::Ent(e) if images.of.contains_key(e));
        if images.of.is_empty() || !c.args.iter().any(reads) {
            return None;
        }
        // the planes its images are drawn in, read off their points
        let plane = |e: EntRef| match e.kind {
            EntKind::Point => self.points[e.i()].plane,
            EntKind::Frame => Some(e.idx),
            _ => self.children(e).first().and_then(|p| self.points[p.i()].plane),
        };
        let planes: Vec<Option<u32>> = c.args.iter().filter_map(|a| match a {
            Arg::Ent(e) => images.of.get(e).map(|&i| plane(i)),
            _ => None,
        }).collect();
        let mut drawn = c.clone();
        for a in &mut drawn.args {
            let Arg::Ent(e) = a else { continue };
            if let Some(&i) = images.of.get(e) {
                *e = i;
            } else if let Some(copies) = images.datums.get(e) {
                let at = copies.iter().find(|&&k| planes.contains(&plane(k)));
                if let Some(&k) = at.or(copies.first()) {
                    *e = k;
                }
            }
        }
        Some(drawn)
    }

    /// What a mirrored instance leaves undrawn (#578): every preimage, the image datums — a
    /// plane, an axis reversed — and those planes' origins, standing where the frame's own do.
    pub fn unseen_of_mirrors(&self) -> std::collections::BTreeSet<EntRef> {
        let mut out = std::collections::BTreeSet::new();
        let opposites: std::collections::BTreeSet<EntRef> =
            self.mirrors.iter().filter(|m| m.opposite).map(|m| m.copy).collect();
        for m in &self.mirrors {
            // an opposite is what it is read of, drawn as that (#1897), and so is its image
            if m.opposite || opposites.contains(&m.rep) {
                out.insert(m.copy);
            }
            // an image datum's representative is the frame's own, which is drawn, as is a datum's
            // the body draws over; what a body made is drawn as its image, and what an image is
            // named beside is drawn with it
            let hidden = match m.beside {
                true if matches!(m.copy.kind, EntKind::Axis | EntKind::Frame) => m.copy,
                true => continue,
                false if m.datum => continue,
                false => m.rep,
            };
            out.insert(hidden);
            if let Some(c) = (hidden.kind == EntKind::Frame)
                .then(|| self.frames[hidden.i()].chart.as_ref()).flatten() {
                out.insert(EntRef::point(c.origin as usize));
            }
        }
        out
    }

    /// The numbers an image's derivation pairs, in order: a point's two or three, a circle's or an
    /// arc's radius, an axis's direction then its place, a plane's place.
    pub fn mirrored_params(&self, e: EntRef) -> Vec<u32> {
        match e.kind {
            EntKind::Point => self.point_all_params(e.i()),
            EntKind::Circle | EntKind::Arc => vec![self.round_radius(e) as u32],
            EntKind::Axis => {
                let a = &self.axes[e.i()];
                a.d.iter().chain(&a.a).copied().collect()
            }
            EntKind::Frame => {
                self.frames[e.i()].chart.as_ref().map_or_else(Vec::new, |c| c.o.to_vec())
            }
            _ => Vec::new(),
        }
    }

    /// The rotation of a turn about an axis, from the axis's held direction: Rodrigues' formula,
    /// row-major.
    fn axis_rotation(&self, t: &Turn) -> [[f64; 3]; 3] {
        let d = self.axes[t.about.i()].d.map(|p| self.params[p as usize].value);
        let d = crate::space::normalised(d).unwrap_or([0.0, 0.0, 1.0]);
        let (c, s) = t.cos_sin();
        let k = 1.0 - c;
        [
            [c + d[0] * d[0] * k, d[0] * d[1] * k - d[2] * s, d[0] * d[2] * k + d[1] * s],
            [d[1] * d[0] * k + d[2] * s, c + d[1] * d[1] * k, d[1] * d[2] * k - d[0] * s],
            [d[2] * d[0] * k - d[1] * s, d[2] * d[1] * k + d[0] * s, c + d[2] * d[2] * k],
        ]
    }

    /// Every derived parameter, in turn order: a turned point's coordinates over the
    /// representative's and the centre's, a turned circle's or arc's radius over the
    /// representative's.  A turn whose entities do not fit it (a point in space about a point,
    /// a planar point about an axis) derives nothing — elaboration refuses those (E023).
    pub fn derived(&self) -> Vec<Derivation> {
        let mut out = Vec::new();
        for t in &self.turns {
            match t.copy.kind {
                EntKind::Point => {
                    let (p, q) = (&self.points[t.copy.i()], &self.points[t.rep.i()]);
                    match t.about.kind {
                        EntKind::Point if p.z.is_none() && q.z.is_none() => {
                            let o = &self.points[t.about.i()];
                            let (c, s) = t.cos_sin();
                            out.push(Derivation {
                                param: p.x,
                                terms: vec![(q.x, c), (q.y, -s), (o.x, 1.0 - c), (o.y, s)],
                                plus: 0.0,
                            });
                            out.push(Derivation {
                                param: p.y,
                                terms: vec![(q.x, s), (q.y, c), (o.x, -s), (o.y, 1.0 - c)],
                                plus: 0.0,
                            });
                        }
                        EntKind::Axis => {
                            let (Some(pz), Some(qz)) = (p.z, q.z) else { continue };
                            let r = self.axis_rotation(t);
                            let a = self.axes[t.about.i()].a;
                            let (copy, rep) = ([p.x, p.y, pz], [q.x, q.y, qz]);
                            for i in 0..3 {
                                let mut terms = Vec::with_capacity(6);
                                for j in 0..3 {
                                    terms.push((rep[j], r[i][j]));
                                }
                                for j in 0..3 {
                                    let w = if i == j { 1.0 - r[i][j] } else { -r[i][j] };
                                    terms.push((a[j], w));
                                }
                                out.push(Derivation { param: copy[i], terms, plus: 0.0 });
                            }
                        }
                        _ => {}
                    }
                }
                EntKind::Circle | EntKind::Arc => out.push(Derivation {
                    param: self.round_radius(t.copy) as u32,
                    terms: vec![(self.round_radius(t.rep) as u32, 1.0)],
                    plus: 0.0,
                }),
                _ => {}
            }
        }
        // a contact's place tied to an unknown (#75), which nothing derives
        out.extend(self.ties.iter().map(Tie::derivation));
        // with no image and nothing carried rigidly, no base is derived
        if self.mirrors.is_empty() && self.rigid.is_empty() {
            return out;
        }
        // a datum's image is held where it is, as the datum is
        for m in self.mirrors.iter().filter(|m| !m.datum) {
            let (copy, rep) = (self.mirrored_params(m.copy), self.mirrored_params(m.rep));
            if copy.len() != rep.len() {
                continue;
            }
            for (k, (c, r)) in copy.into_iter().zip(rep).enumerate() {
                let w = if m.negated >> k & 1 == 1 { -1.0 } else { 1.0 };
                out.push(Derivation { param: c, terms: vec![(r, w)], plus: 0.0 });
            }
        }
        // a number a frame carries rigidly while it is placed (#904 A5)
        out.extend(self.rigid.iter().cloned());
        // an image of a ring's copy, or a turn about an image: a base is never derived, so each
        // derived base is read as what it is derived from (an image is of no image) — where one is
        let mut at = vec![usize::MAX; self.params.len()];
        for (k, d) in out.iter().enumerate() {
            at[d.param as usize] = k;
        }
        let derived = |d: &Derivation| d.terms.iter().any(|&(b, _)| at[b as usize] != usize::MAX);
        for k in 0..out.len() {
            if !derived(&out[k]) {
                continue;
            }
            let mut done = Vec::with_capacity(out[k].terms.len());
            let mut pending: Vec<(u32, f64, u32)> =
                out[k].terms.iter().map(|&(b, w)| (b, w, 0)).collect();
            while let Some((b, w, depth)) = pending.pop() {
                match at[b as usize] {
                    j if j != usize::MAX && depth < 4 => {
                        pending.extend(out[j].terms.iter().map(|&(c, v)| (c, w * v, depth + 1)));
                    }
                    _ => done.push((b, w)),
                }
            }
            done.reverse();
            out[k].terms = done;
        }
        out
    }

    /// Whether no parameter is worked out from another.
    fn derives_nothing(&self) -> bool {
        self.turns.is_empty() && self.mirrors.is_empty() && self.rigid.is_empty()
            && self.ties.is_empty()
    }

    /// The unknown the place `p` is worked out from, and the `(m, c)` it is worked out by: `p`
    /// itself, 1 and 0, where it is tied to none.
    pub fn tied_to(&self, p: u32) -> (u32, f64, f64) {
        self.ties.iter().find(|t| t.param == p).map_or((p, 1.0, 0.0), |t| (t.of, t.m, t.c))
    }

    /// Whether each parameter is derived, by index — empty for a sketch with no ring, no image
    /// and nothing carried rigidly, which every reader takes as "none is".
    pub fn derived_mask(&self) -> Vec<bool> {
        if self.derives_nothing() {
            return Vec::new();
        }
        let mut m = vec![false; self.params.len()];
        for d in self.derived() {
            m[d.param as usize] = true;
        }
        m
    }

    /// What each derived parameter is worked out from.
    pub fn derived_from(&self) -> BTreeMap<u32, Vec<u32>> {
        self.derived().into_iter()
            .map(|d| (d.param, d.terms.iter().map(|t| t.0).collect())).collect()
    }

    /// Write every derived parameter's value from its bases — after anything writes the
    /// parameter vector (`set_x`), and after a build.
    pub fn settle_turns(&mut self) {
        if self.derives_nothing() {
            return;
        }
        for d in self.derived() {
            self.settle_derivation(&d);
        }
    }

    /// Write one derived parameter's value from its bases (`worked_out`).
    pub fn settle_derivation(&mut self, d: &Derivation) {
        self.params[d.param as usize].value = self.worked_out(d);
    }

    /// What one derived parameter comes to: a base is never derived, so it is read off the
    /// parameters as they stand, by the sum `Derivation::value` takes.
    pub(crate) fn worked_out(&self, d: &Derivation) -> f64 {
        let mut v = 0.0;
        for &(b, w) in &d.terms {
            v += w * self.params[b as usize].value;
        }
        v + d.plus
    }

    /// The turn of a turned curve's view, about its centre's place in that view: worked out once
    /// and applied to every sample.
    pub fn turn_in_view(&self, t: &Turn) -> impl Fn((f64, f64)) -> (f64, f64) {
        let (ox, oy) = self.point_xy(t.about.i());
        let (c, s) = t.cos_sin();
        move |(x, y)| {
            let (dx, dy) = (x - ox, y - oy);
            (ox + c * dx - s * dy, oy + s * dx + c * dy)
        }
    }

    /// The turn a curve is, with the curve it is a turn of — `None` for a curve of its own.
    pub fn curve_turn(&self, i: usize) -> Option<(usize, Turn)> {
        let t = *self.turn_of(EntRef::new(EntKind::Curve, i))?;
        (t.about.kind == EntKind::Point).then_some((t.rep.i(), t))
    }
}

// Object file schema.
crate::record!(Derivation { param, terms, plus });
crate::record!(Tie { param, of, m, c });
crate::record!(Mirror { copy, rep, negated, datum, beside, opposite });
crate::record!(Turn { copy, rep, about, k, n });
