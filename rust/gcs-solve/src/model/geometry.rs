//! Solved planar and world geometry, drawing bounds and point access.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;

pub type Box2 = (f64, f64, f64, f64); // (xmin, ymin, xmax, ymax)

/// Grow a box to take in a point.
pub fn grow(b: &mut Box2, p: (f64, f64)) {
    b.0 = b.0.min(p.0);
    b.1 = b.1.min(p.1);
    b.2 = b.2.max(p.0);
    b.3 = b.3.max(p.1);
}

impl Sketch {
    /// Which plane a point is an image on, if it says.
    pub fn plane_of(&self, point: usize) -> Option<usize> {
        self.points[point].plane.map(|p| p as usize)
    }

    /// The frame a point is drawn in: the plane it is an image on, or the frame in space whose
    /// chart it stands in (a placed instance's, #383), which `plane_of` does not say.
    pub fn frame_drawn_in(&self, point: usize) -> Option<usize> {
        self.plane_of(point).or(self.points[point].chart.map(|f| f as usize))
    }

    /// The spline drawn over points in space that traced curve `t` is, if it is one.
    pub fn spline_traced_as(&self, t: usize) -> Option<usize> {
        self.spline_traced.iter().find(|(_, &c)| c as usize == t).map(|(&s, _)| s as usize)
    }

    /// Point `p` as drawn in `plane`: itself where it is drawn there, else its twin there, or
    /// the point a twin is of and its other twins (`Sketch::twins`, §6.7).
    pub fn twin_in(&self, p: usize, plane: usize) -> Option<usize> {
        self.twin_group(p).into_iter().find(|&q| self.plane_of(q) == Some(plane))
    }

    /// Point `p` and its twins (§6.7): the point drawn in several planes and each of its twins,
    /// whichever of them `p` is — or `p` alone.
    pub fn twin_group(&self, p: usize) -> Vec<usize> {
        self.twins.iter().find(|(&q, ts)| q == p || ts.contains(&p))
            .map(|(&q, ts)| std::iter::once(q).chain(ts.iter().copied()).collect())
            .unwrap_or_else(|| vec![p])
    }

    /// Whether `a` and `b` are one point: the same, or images of one point drawn in two planes
    /// (`Sketch::twins`, §6.7).
    pub fn twinned(&self, a: usize, b: usize) -> bool {
        a == b || self.twins.iter().any(|(&q, ts)| {
            (q == a || ts.contains(&a)) && (q == b || ts.contains(&b))
        })
    }

    /// Point `t`, drawn in a further plane, made `p`'s twin (§6.7): recorded, and tied to it by
    /// its rows (`Owner::Twin`) — `t` on `p`'s plane, the two on one line square to the fold the
    /// planes meet on (`Project`), so `t` is where `p` stands on the fold, and `p` on `t`'s plane
    /// where nothing else holds it there.  The one place a tie is made, by the elaborator, a
    /// document reader and `graft` alike, once the drawing's relations are in.  Planes fixed
    /// parallel make no fold line, and no row (the elaborator says so, E061).
    pub fn tie_twin(&mut self, p: usize, t: usize) {
        let ts = self.twins.entry(p).or_default();
        if !ts.contains(&t) {
            ts.push(t);
        }
        self.derive(super::Owner::Twin(p as u32, t as u32));
    }

    /// Each point with twins held on each twin's plane (§6.7), but where the plane already holds
    /// it: a plane built along a line (`Chart::along`) holds the line's ends and any point stated
    /// on it, and a row saying so again would be a dependency the structural count cannot see
    /// (#88).  Every twin's rows derived again, as the relations now stand: a second asking adds
    /// nothing.
    pub fn hold_twins(&mut self) {
        let pairs: Vec<(usize, usize)> = self.twins.iter()
            .flat_map(|(&p, ts)| ts.iter().map(move |&t| (p, t)))
            .collect();
        for (p, t) in pairs {
            self.derive(super::Owner::Twin(p as u32, t as u32));
        }
    }

    /// Entity `e` made over point `to` where it was made over `from` — a reader drawn in a plane
    /// taking the twin drawn there (§6.7).
    pub fn replace_point(&mut self, e: EntRef, from: usize, to: usize) {
        let (from, to) = (from as u32, to as u32);
        let swap = |x: &mut u32| if *x == from { *x = to };
        match e.kind {
            EntKind::Line => {
                let l = &mut self.lines[e.i()];
                swap(&mut l.p1);
                swap(&mut l.p2);
            }
            EntKind::Circle => swap(&mut self.circles[e.i()].center),
            EntKind::Arc => {
                let a = &mut self.arcs[e.i()];
                swap(&mut a.center);
                swap(&mut a.start);
                swap(&mut a.end);
            }
            EntKind::Spline => self.splines[e.i()].ctrl.iter_mut().for_each(swap),
            _ => {}
        }
    }

    /// Put a point on a plane, or take it off (`None`).  A membership and not a constraint:
    /// nothing moves, and only `Project` reads it.
    pub fn set_plane(&mut self, point: usize, plane: Option<usize>) {
        debug_assert!(plane.map_or(true, |p| p < self.frames.len()));
        self.points[point].plane = plane.map(|p| p as u32);
    }

    // -- accessors ----------------------------------------------------------

    pub fn point_xy(&self, i: usize) -> (f64, f64) {
        let p = &self.points[i];
        (self.params[p.x as usize].value, self.params[p.y as usize].value)
    }

    pub fn line_dir(&self, i: usize) -> (f64, f64) {
        let l = &self.lines[i];
        let (ax, ay) = self.point_xy(l.p1 as usize);
        let (bx, by) = self.point_xy(l.p2 as usize);
        (bx - ax, by - ay)
    }

    pub fn line_length(&self, i: usize) -> f64 {
        let (dx, dy) = self.line_dir(i);
        dx.dhypot(dy)
    }

    /// Centre point index of a circle or an arc.
    pub fn round_center(&self, e: EntRef) -> usize {
        match e.kind {
            EntKind::Circle => self.circles[e.i()].center as usize,
            EntKind::Arc => self.arcs[e.i()].center as usize,
            _ => panic!("not a round entity"),
        }
    }

    pub fn radius_value(&self, e: EntRef) -> f64 {
        self.params[self.round_radius(e)].value
    }

    /// Where point `i` stands in space: a point in space's own three coordinates, and a point
    /// drawn in a plane lifted off it.
    pub fn world_point(&self, i: usize) -> [f64;3] {
        if let Some(z) = self.points[i].z {
            let (x, y) = self.point_xy(i);
            let z = self.params[z as usize].value;
            // drawn in a spatial frame: along its u, up and out (#383)
            if let Some(f) = self.points[i].chart {
                return self.chart_lift(f as usize, [x, y, z]);
            }
            return [x, y, z];
        }
        self.world_in(self.plane_of(i), self.point_xy(i))
    }

    /// Where the point at `p` in spatial frame `f`'s three coordinates stands: `o + x·u + y·up +
    /// z·out`, its basis read as a plane's.
    pub fn chart_lift(&self, f: usize, p: [f64;3]) -> [f64;3] {
        let b = self.basis(f);
        let n = b.normal();
        let at = b.lift(p[0], p[1]);
        std::array::from_fn(|k| at[k] + p[2] * n[k])
    }

    /// The inverse of `chart_lift`: what point `w` in space measures along frame `f`'s u, up and
    /// out from its origin.
    pub fn chart_coords(&self, f: usize, w: [f64;3]) -> [f64;3] {
        let b = self.basis(f);
        let (x, y) = b.view_coords(w);
        [x, y, crate::space::dot(crate::space::sub(w, b.o), b.normal())]
    }

    /// Where a point of plane `view`'s coordinates stands in space — `None` a 2D sketch's,
    /// read on the front plane — and the inverse of `on_view_sheet`.
    pub fn world_in(&self, view: Option<usize>, p: (f64, f64)) -> [f64;3] {
        match view {
            None => crate::plane::Basis::page().lift(p.0, p.1),
            Some(v) => self.basis(v).lift(p.0, p.1),
        }
    }

    /// A direction in space as `view`'s coordinates read it: the linear part of `on_view_sheet`.
    pub fn page_vector_in(&self, view: Option<usize>, d: [f64;3]) -> (f64, f64) {
        let (a, b) = (self.on_view_sheet(d, view), self.on_view_sheet([0.;3], view));
        (a.0 - b.0, a.1 - b.1)
    }

    /// Where a point in space lands in plane `view`'s coordinates (a 2D sketch's where `None`),
    /// read by its shadow along the normal — `world_in`'s inverse.
    pub fn on_view_sheet(&self, w: [f64;3], view: Option<usize>) -> (f64, f64) {
        match view {
            None => crate::plane::Basis::page().view_coords(w),
            Some(v) => self.basis(v).view_coords(w),
        }
    }

    // -- geometry -----------------------------------------------------------

    pub fn arc_angles(&self, i: usize) -> (f64, f64) {
        let a = &self.arcs[i];
        let (cx, cy) = self.point_xy(a.center as usize);
        let (sx, sy) = self.point_xy(a.start as usize);
        let (ex, ey) = self.point_xy(a.end as usize);
        let a0 = (sy - cy).datan2(sx - cx);
        let mut a1 = (ey - cy).datan2(ex - cx);
        if a1 <= a0 {
            a1 += 2.0 * std::f64::consts::PI;
        }
        (a0, a1)
    }

    /// An arc's length along itself: its radius times that sweep.  What `length(L) a` states
    /// (the kernel reads the sweep the same way) and what `length(a)` measures.
    pub fn arc_length(&self, i: usize) -> f64 {
        let (a0, a1) = self.arc_angles(i);
        self.params[self.arcs[i].radius as usize].value.abs() * (a1 - a0)
    }

    /// The points that bound the drawn sweep: its two ends, plus every quarter-turn direction the
    /// sweep passes through.
    pub fn arc_extremes(&self, i: usize) -> Vec<(f64, f64)> {
        self.arc_extremes_turned(i, 0.0)
    }

    /// The points that bound the drawn sweep once its plane is turned by `turn`: its ends and the
    /// quarter turns of the frame it is turned into, each in the arc's own coordinates.
    pub fn arc_extremes_turned(&self, i: usize, turn: f64) -> Vec<(f64, f64)> {
        let a = &self.arcs[i];
        let (cx, cy) = self.point_xy(a.center as usize);
        let r = self.params[a.radius as usize].value.abs();
        let (a0, a1) = self.arc_angles(i);
        let at = |th: f64| (cx + r * th.dcos(), cy + r * th.dsin());
        let mut out = vec![at(a0), at(a1)];
        let quarter = std::f64::consts::FRAC_PI_2;
        let mut k = ((a0 + turn) / quarter).ceil();
        while k * quarter - turn < a1 {
            out.push(at(k * quarter - turn));
            k += 1.0;
        }
        out
    }

    pub fn bounds(&self, e: EntRef) -> Box2 {
        match e.kind {
            // a face is where its edges are; a solid is not on the sheet at all, and what is
            // *drawn* of it is a derived view, which is geometry of its own
            EntKind::Face => {
                let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                for c in self.faces[e.i()].edges.clone() {
                    let q = self.bounds(c);
                    b = (b.0.min(q.0), b.1.min(q.1), b.2.max(q.2), b.3.max(q.3));
                }
                b
            }
            // an axis is in space, on no sheet, with nothing drawn of it
            EntKind::Solid | EntKind::Surface | EntKind::Motion | EntKind::Envelope | EntKind::Meshing | EntKind::Traced
            | EntKind::Axis => {
                (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY)
            }
            EntKind::Curve => {
                let mut b = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
                for (x, y) in self.curve_polyline(e.i()) {
                    b = (b.0.min(x), b.1.min(y), b.2.max(x), b.3.max(y));
                }
                b
            }
            EntKind::Point => {
                let (x, y) = self.point_xy(e.i());
                (x, y, x, y)
            }
            EntKind::Line => {
                let l = &self.lines[e.i()];
                let (ax, ay) = self.point_xy(l.p1 as usize);
                let (bx, by) = self.point_xy(l.p2 as usize);
                (ax.min(bx), ay.min(by), ax.max(bx), ay.max(by))
            }
            EntKind::Circle => {
                let c = &self.circles[e.i()];
                let (cx, cy) = self.point_xy(c.center as usize);
                let r = self.params[c.radius as usize].value.abs();
                (cx - r, cy - r, cx + r, cy + r)
            }
            // a plane is drawn in its own coordinates, at its origin
            EntKind::Frame => (0.0, 0.0, 0.0, 0.0),
            EntKind::Arc | EntKind::Spline => {
                let pts = if e.kind == EntKind::Arc {
                    self.arc_extremes(e.i())
                } else {
                    crate::curve::sample(self, e.i(), 16)
                };
                let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                for (x, y) in pts {
                    b.0 = b.0.min(x);
                    b.1 = b.1.min(y);
                    b.2 = b.2.max(x);
                    b.3 = b.3.max(y);
                }
                b
            }
        }
    }

    /// (xmin, ymin, xmax, ymax) over all points.  Points only, deliberately: `extent()` is built
    /// on this, and `extent()` scales the solver's residual tolerances, the violated-constraint
    /// threshold, the witness perturbation and the drag continuation step.
    pub fn bbox(&self) -> Box2 {
        if self.points.is_empty() {
            return (0.0, 0.0, 1.0, 1.0);
        }
        let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for i in 0..self.points.len() {
            let (x, y) = self.point_xy(i);
            b.0 = b.0.min(x);
            b.1 = b.1.min(y);
            b.2 = b.2.max(x);
            b.3 = b.3.max(y);
        }
        b
    }

    /// Everything with something to draw: `primitives()` and the curves after it.
    ///
    /// A curve is written *over* the other kinds and so is built and grafted last, which is why
    /// `primitives()` stops short of it — but a consumer that means "draw the drawing" wants
    /// both, and this is where that is said.  Written once because it was already being patched
    /// up locally by everything that needed it.  A plane's normal (`plane_normal`) is not in it:
    /// a name the document reads, with nothing of its own to show.
    pub fn drawn(&self) -> Vec<EntRef> {
        let mut v = self.primitives();
        let normals: Vec<u32> = self.frames.iter().filter_map(|p| p.chart.as_ref()?.normal).collect();
        v.retain(|e| e.kind != EntKind::Axis || !normals.contains(&(e.i() as u32)));
        // a face family's station is written in place and never drawn (#243 L1), nor what a
        // round over points in space is drawn over (#363 S6)
        let undrawn = self.undrawn();
        v.retain(|e| !undrawn.contains(e));
        // a mirrored instance is drawn as its image (#578): its preimage, solved, is not, nor
        // the datums its image is drawn in, which stand where its frame's do
        if !self.mirrors.is_empty() {
            let unseen = self.unseen_of_mirrors();
            v.retain(|e| !unseen.contains(e));
        }
        v.extend((0..self.curves.len()).map(|i| EntRef::new(EntKind::Curve, i)));
        v
    }

    /// What is drawn and shown (#435, #678): `drawn`, less what the outline has taken out and
    /// the kinds turned off — what the workspace strokes, picks and frames.
    pub fn seen(&self) -> Vec<EntRef> {
        let mut v = self.drawn();
        if self.hides_any() {
            v.retain(|&e| self.shown(e));
        }
        v
    }

    /// Whether an entity is shown: not hidden by the outline (#435), and of a kind shown or shown
    /// whatever its kind (#678).  A solid is `EntRef::solid(i)`.
    pub fn shown(&self, e: EntRef) -> bool {
        !self.hidden.contains(&e) && self.kind_shown(e)
    }

    /// Hide exactly these entities and solids, showing everything else (#435) — the whole of
    /// the view state, set at once, so a front end re-applies it to a fresh drawing in one call.
    pub fn set_hidden(&mut self, ents: impl IntoIterator<Item = EntRef>,
                      solids: impl IntoIterator<Item = usize>) {
        self.hidden = ents.into_iter().chain(solids.into_iter().map(EntRef::solid)).collect();
    }

    /// Draw these of the face families' stations (`stations`), and none other — the whole of the
    /// view state, set at once, as `set_hidden` sets the outline's.
    pub fn open_stations(&mut self, ents: impl IntoIterator<Item = EntRef>) {
        self.opened = ents.into_iter().collect();
    }

    /// **What is solved and never drawn** — no stroke, no pane, no callout, no pick: a face
    /// family's stations (#243 L1), and what an arc or a circle over points in space is drawn over
    /// (`Sketch::round_owned`, #363 S6), which stands for what the document wrote, and the point a
    /// bound along a curve is read of (#74), which stands anywhere on it.
    pub fn undrawn(&self) -> std::collections::BTreeSet<EntRef> {
        let mut out = self.stations();
        out.extend(self.round_owned());
        out.extend(self.carried_owned());
        // with its twins, where the bound reads it in another plane
        out.extend(self.constraints.iter().filter_map(|c| c.ranged)
            .flat_map(|r| self.twin_group(r.point.i())).map(EntRef::point));
        out.extend(self.swept_owned());
        out
    }

    /// **The surface a face family's side is read as** (#1576), and the point it is traced by with
    /// the radius that places it on a circle (`#swept#`, a name no source spells): the solid's face
    /// is what is drawn there.
    pub fn swept_owned(&self) -> std::collections::BTreeSet<EntRef> {
        let mut out = std::collections::BTreeSet::new();
        for i in (0..self.curves.len()).filter(|&i| self.followed_across(i).is_some()) {
            out.insert(EntRef::new(EntKind::Curve, i));
            out.extend(self.curves[i].args.iter().copied());
            out.extend(self.followed_body(i).map(|t| EntRef::new(EntKind::Traced, t)));
        }
        if out.is_empty() {
            return out;
        }
        let ours = |p: u32| self.point_label(p as usize).contains("#swept#");
        out.extend((0..self.points.len()).filter(|&p| ours(p as u32)).map(EntRef::point));
        out.extend((0..self.lines.len()).filter(|&l| ours(self.lines[l].p2)).map(EntRef::line));
        out
    }

    /// **What a point carried by a frame the drawing moves is written over** (#398 F): the twin
    /// the frame holds, its trace as it was written and as it is held to, each point on it, and
    /// each place it stands on its way through several frames (`#carried{n}`, a name no source
    /// spells) — minted by the elaboration, declared nowhere and drawn nowhere.
    pub fn carried_owned(&self) -> std::collections::BTreeSet<EntRef> {
        let mut out = std::collections::BTreeSet::new();
        for (i, t) in self.traced.iter().enumerate() {
            if t.held().is_some() {
                out.insert(EntRef::new(EntKind::Traced, i));
                out.extend(t.args.iter().copied());
            }
        }
        if out.is_empty() {
            return out;
        }
        for c in self.constraints.iter().filter(|c| c.kind == crate::constraints::CKind::PointOnTraced) {
            if out.contains(&c.args[1].ent()) {
                out.insert(c.args[0].ent());
            }
        }
        out.extend((0..self.points.len()).filter(|&p| self.point_label(p).starts_with("#carried"))
            .map(EntRef::point));
        out
    }

    /// Every entity made for a face family's station (#243 L1): written in place, solved with the
    /// drawing at the middle of its interval and never drawn — no stroke, no pane and no callout.
    /// What the station reads of the drawing — the corners a loft joins, a section carried from
    /// where it is drawn — is the drawing's, and drawn.  A front end shows one it has opened
    /// (`opened`).
    pub fn stations(&self) -> std::collections::BTreeSet<EntRef> {
        let mut out = self.families_own();
        out.retain(|e| !self.opened.contains(e));
        out
    }

    /// Every entity made for a face family's station, drawn or not.
    pub fn families_own(&self) -> std::collections::BTreeSet<EntRef> {
        self.solids.iter().flat_map(|s| match &s.def {
            crate::model::SolidDef::Family { own, .. } => own.as_slice(),
            _ => &[],
        }).copied().collect()
    }

    /// Bounds of the drawn primitives — what a "fit the view" wants.
    ///
    /// **Curves are not in it, and that is a cost decision.**  A curve's `bounds` is its
    /// polyline, which for a traced family is a damped-Newton march per point; this runs inside
    /// `callout::layout`, so it is paid on every repaint.  Measured on `gear_trace` (24 traced
    /// curves) that is 11 ms a call against 1 µs — four orders of magnitude, per frame, to
    /// square up a box.  A caller that needs the curves in its box and is already sweeping them
    /// (the SVG export sizes a page from the polylines it is about to draw) grows this by what
    /// it swept; one that is not should not start.  A face family's station is not drawn, so it
    /// is not in it either (#243 L1).
    pub fn drawn_bounds(&self) -> Box2 {
        let undrawn = self.undrawn();
        let mut v = self.primitives();
        v.retain(|e| !undrawn.contains(e));
        self.bounds_of(&v).unwrap_or_else(|| self.bbox())
    }

    /// The box round a given set of entities, or `None` when the set draws nothing.  The fold
    /// `drawn_bounds` and the SVG export's page both want, so neither writes it out.
    pub fn bounds_of(&self, ents: &[EntRef]) -> Option<Box2> {
        let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &e in ents {
            let x = self.bounds(e);
            b.0 = b.0.min(x.0);
            b.1 = b.1.min(x.1);
            b.2 = b.2.max(x.2);
            b.3 = b.3.max(x.3);
        }
        b.0.is_finite().then_some(b)
    }

    /// Characteristic length of the sketch (tolerances, drag weights).
    pub fn extent(&self) -> f64 {
        let (x0, y0, x1, y1) = self.bbox();
        (x1 - x0).max(y1 - y0).max(1.0)
    }

    pub fn nearest_point(&self, x: f64, y: f64) -> (Option<usize>, f64) {
        let mut best = None;
        let mut bd = f64::INFINITY;
        for i in 0..self.points.len() {
            let (px, py) = self.point_xy(i);
            let d = (px - x).dhypot(py - y);
            if d < bd {
                best = Some(i);
                bd = d;
            }
        }
        (best, bd)
    }
}
