//! Geometry construction and constraint mutation, preserving parameter and identity order.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;
use crate::constraints::Arg;

/// The CCW arc through three points.
#[derive(Clone, Copy, Debug)]
pub struct ThreePointArc {
    pub cx: f64,
    pub cy: f64,
    pub r: f64,
    pub a0: f64,
    pub a1: f64,
    /// True when the sweep runs from the *second* given point to the first.
    pub swapped: bool,
}

/// Arc from (ax, ay) to (bx, by) passing through (cx, cy) — the circumcircle of the three, plus
/// the sweep direction that actually contains the third point.  `None` if they are collinear
/// (the test is on the sine of the angle, so it is scale-free).
pub fn three_point_arc(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    cx: f64,
    cy: f64,
    tol: f64,
) -> Option<ThreePointArc> {
    let (ux, uy) = (bx - ax, by - ay);
    let (vx, vy) = (cx - ax, cy - ay);
    let cross = ux * vy - uy * vx;
    if cross.abs() <= tol * ux.dhypot(uy) * vx.dhypot(vy) {
        return None;
    }
    let d = 2.0 * cross;
    let (u2, v2) = (ux * ux + uy * uy, vx * vx + vy * vy);
    let ox = ax + (vy * u2 - uy * v2) / d;
    let oy = ay + (ux * v2 - vx * u2) / d;
    let r = (ax - ox).dhypot(ay - oy);
    let ta = (ay - oy).datan2(ax - ox);
    let tb = (by - oy).datan2(bx - ox);
    let tau = 2.0 * std::f64::consts::PI;
    let sweep = |th: f64| ((th - ta) % tau + tau) % tau;
    let to_b = sweep(tb);
    let to_c = sweep((cy - oy).datan2(cx - ox));
    Some(if to_c < to_b {
        ThreePointArc { cx: ox, cy: oy, r, a0: ta, a1: ta + to_b, swapped: false }
    } else {
        ThreePointArc { cx: ox, cy: oy, r, a0: tb, a1: tb + (tau - to_b), swapped: true }
    })
}

/// Whether row `c` stays among those of a part that are `kept`, and if so whether it is carried
/// there (`Sketch::keep_rows`), by which axes are `placed`.
fn kept_as(c: &Constraint, kept: bool, placed: &[bool]) -> Option<bool> {
    if c.kind == crate::constraints::CKind::AxisFoot && !placed[c.args[0].ent().i()] {
        return None;
    }
    (kept || c.axes_placed_by().next().is_some()).then_some(c.carried || !kept)
}

impl Sketch {
    // -- construction -------------------------------------------------------

    pub fn param(&mut self, value: f64, fixed: bool, name: &str) -> usize {
        self.param_scaled(value, fixed, name, 1.0)
    }

    /// A parameter that is not a length: `scale` is the world length one unit of it is worth.
    pub fn param_scaled(&mut self, value: f64, fixed: bool, name: &str, scale: f64) -> usize {
        self.params.push(Param { value, fixed, name: name.to_string(), scale });
        self.params.len() - 1
    }

    pub fn point(&mut self, x: f64, y: f64, fixed: bool, name: &str) -> usize {
        let px = self.param(x, fixed, &format!("{name}.x"));
        let py = self.param(y, fixed, &format!("{name}.y"));
        self.points.push(PointE { x: px as u32, y: py as u32, z: None, plane: None, chart: None });
        self.points.len() - 1
    }

    /// A **point in space**: three coordinates, in no plane.
    pub fn point3(&mut self, at: [f64; 3], fixed: bool, name: &str) -> usize {
        let p = self.point(at[0], at[1], fixed, name);
        self.give_place(p, at[2]);
        p
    }

    /// Make charted frame `f` spatial (#383): a point drawn in it has three numbers, and its
    /// origin, drawn in it, is held at `(0, 0, 0)`.
    pub fn spatial_chart(&mut self, f: usize) {
        self.frames[f].planar = false;
        let origin = self.frames[f].origin as usize;
        self.points[origin].plane = None;
        self.points[origin].chart = Some(f as u32);
        self.give_place(origin, 0.0);
        let z = self.points[origin].z.expect("given its place") as usize;
        self.params[z].fixed = true;
    }

    /// **Frame `f` places an instance rigidly** (#548, `Chart::square`): its `u` held square to
    /// its `v`, so it has the six freedoms of a rigid placement and not a bare frame's seven —
    /// what an instance read as a frame owns, so a datum along `v` cannot shear the body.
    pub fn square_chart(&mut self, f: usize) {
        self.frames[f].square = true;
        self.derive(super::Owner::Frame(f as u32));
    }

    /// **Frame `f` seeded where frame `g` stands** (#548): its axes along `g`'s and its place
    /// `g`'s, a number a hold has written left as it is — the start of a frame that rides `g`.
    pub fn seed_at_frame(&mut self, f: usize, g: usize) {
        let (Some(cf), Some(cg)) = (self.frames[f].chart.clone(), self.frames[g].chart.clone())
        else {
            return;
        };
        let dir = |sk: &Sketch, ax: u32| sk.axes[ax as usize].d;
        let pairs = [(dir(self, cf.u), dir(self, cg.u)), (dir(self, cf.v), dir(self, cg.v)),
                     (cf.o, cg.o)];
        for (to, from) in pairs.into_iter().flat_map(|(to, from)| to.into_iter().zip(from)) {
            if !self.params[to as usize].fixed {
                self.params[to as usize].value = self.params[from as usize].value;
            }
        }
        let o = cf.o.map(|q| self.params[q as usize].value);
        for ax in [cf.u, cf.v] {
            if !self.axes[ax as usize].a.iter().any(|&q| self.params[q as usize].fixed) {
                self.stand_axis_through(ax as usize, o);
            }
        }
    }

    /// Draw point `p` in spatial frame `f`'s chart (#383): its three numbers, `x` along `f.u`, `y`
    /// up and `z` out, the third given with every point in space's (`give_place`).  A membership
    /// and not a constraint: nothing moves, and its lift reads the chart (`lift_point`).  A point a
    /// moving frame holds (`draw_held`) is drawn so in a plane's chart too.
    pub fn draw_in_chart(&mut self, p: usize, f: usize) {
        debug_assert!(self.frames[f].chart.is_some());
        self.points[p].chart = Some(f as u32);
    }

    /// **A point frame `f` holds** (#398 F), minted at `at` along its u, up and out, lifted: what a
    /// frame the drawing moves carries of a point it is tied to.  The frame need not be spatial:
    /// its three axes are read as a plane's normal is.
    pub fn draw_held(&mut self, at: [f64; 3], f: usize, name: &str) -> usize {
        let p = self.point3(at, false, name);
        self.draw_in_chart(p, f);
        self.lift_point(p);
        p
    }

    /// **Point `e` in space put on the circle about `c` through `s`** (#363 S6): moved along the
    /// ray from `c` to where it stands, as the arc tool's end is put on its radius before the arc
    /// over points in space is written — so the solve that follows moves none of the three.
    /// False, and nothing moved, where `e` is not a point in space — in no plane and no chart,
    /// its three numbers its place in the world — or stands on `c`.
    pub fn onto_radius(&mut self, c: usize, s: usize, e: usize) -> bool {
        use crate::space::{add, distance, normalised, scale, sub};
        let p = &self.points[e];
        let (Some(z), None, None) = (p.z, p.plane, p.chart) else { return false };
        let at = self.world_point(c);
        let Some(ray) = normalised(sub(self.world_point(e), at)) else { return false };
        let to = add(at, scale(ray, distance(self.world_point(s), at)));
        let p = &self.points[e];
        for (param, v) in [p.x, p.y, z].into_iter().zip(to) {
            self.params[param as usize].value = v;
        }
        true
    }

    /// Put point `p`, in no plane, in space at height `z`: its third coordinate — what the
    /// elaborator does to a point no `in` reached once every membership is in.
    pub fn give_place(&mut self, p: usize, z: f64) {
        if self.points[p].z.is_some() || self.points[p].plane.is_some() {
            return;
        }
        let fixed = self.params[self.points[p].x as usize].fixed;
        let name = self.point_label(p).to_string();
        let pz = self.param(z, fixed, &format!("{name}.z"));
        self.points[p].z = Some(pz as u32);
    }

    pub fn line(&mut self, p1: usize, p2: usize) -> usize {
        self.lines.push(LineE { p1: p1 as u32, p2: p2 as u32, class: Classes::default() });
        self.lines.len() - 1
    }

    pub fn line_xy(&mut self, x1: f64, y1: f64, x2: f64, y2: f64, name: &str) -> usize {
        let a = self.point(x1, y1, false, &format!("{name}.p1"));
        let b = self.point(x2, y2, false, &format!("{name}.p2"));
        self.line(a, b)
    }

    pub fn circle(&mut self, center: usize, radius: f64, name: &str) -> usize {
        let r = self.param(radius, false, &format!("{name}.r"));
        self.circles.push(CircleE {
            center: center as u32,
            radius: r as u32,
            class: Classes::default(),
            round: None,
        });
        self.circles.len() - 1
    }

    /// An axis: its direction `d` (normalised here, so a seed need not be a unit vector) and the
    /// point on it nearest the origin, `a`, which is no freedom of the drawing's until something
    /// says where the axis is (`placed_axes`).  Its unit row and its foot row are its own
    /// (`Owner::Axis`).
    pub fn axis(&mut self, d: [f64; 3], name: &str) -> usize {
        self.origin_param();
        // normalised only when it is not unit already, so a direction read back is the bits
        // that were written
        let n = crate::space::norm(d);
        let d = if n <= 0.0 {
            [0.0, 0.0, 1.0]
        } else if (n - 1.0).abs() > 1e-12 {
            d.map(|x| x / n)
        } else {
            d
        };
        // a direction is worth the drawing's size: its error moves a far point that much
        let scale = self.extent().max(1.0);
        let dp = ["x", "y", "z"].map(|k| self.param_scaled(0.0, false, &format!("{name}.{k}"), scale) as u32);
        for k in 0..3 {
            self.params[dp[k] as usize].value = d[k];
        }
        let ap = ["px", "py", "pz"].map(|k| self.param(0.0, false, &format!("{name}.{k}")) as u32);
        self.axes.push(AxisE { d: dp, a: ap, class: Classes::default() });
        let ri = self.axes.len() - 1;
        self.derive(super::Owner::Axis(ri as u32));
        ri
    }

    /// **A circle's gauge taken again where it stands** (#363 S6): each axis a circle about a
    /// point in space holds its plane's turn by (`round_gauges`) that has come within 45° of the
    /// circle's normal is turned onto the plane's `v` as it now stands, made square to its `u` —
    /// so the row it gauges by still holds, exactly, and the turn is held a quarter turn from
    /// where the row would lose its rank.  A fixed axis can serve no normal it lies along, and
    /// none serves every normal (a field of tangents on the sphere vanishes somewhere), so the
    /// gauge follows the normal instead, taken where each solve ends (`System::solve`); within
    /// one the rows stay consistent where it is passed — `u ⟂ n` then says `u ⟂ e` — so a solve
    /// never fails on it.  Whether any was turned.
    pub fn retake_round_gauges(&mut self) -> bool {
        use crate::space::{cross, dot, norm, sub};
        let mut turned = false;
        for (g, [u, v]) in self.round_gauges() {
            if g.max(u).max(v) as usize >= self.axes.len() {
                continue;
            }
            let read = |a: u32| self.axes[a as usize].d.map(|p| self.params[p as usize].value);
            let (du, dv, dg) = (read(u), read(v), read(g));
            let n = cross(du, dv);
            let (nn, nu, ng) = (norm(n), norm(du), norm(dg));
            if nn <= 0.0 || nu <= 0.0 || ng <= 0.0
                || dot(n, dg).abs() <= std::f64::consts::FRAC_1_SQRT_2 * nn * ng
            {
                continue;
            }
            let uh = du.map(|x| x / nu);
            let e = sub(dv, uh.map(|x| x * dot(dv, uh)));
            let ne = norm(e);
            if ne <= 0.0 {
                continue;
            }
            for (k, p) in self.axes[g as usize].d.into_iter().enumerate() {
                self.params[p as usize].value = e[k] / ne;
            }
            turned = true;
        }
        turned
    }

    /// **The axes whose place is the drawing's to say**: those a relation reads the place of
    /// (`Constraint::axes_placed_by`), and those a `fix` holds in any of its three numbers.  An
    /// axis read only as a direction has a place no equation mentions, which counted would be two
    /// freedoms of a drawing that has none: it is no unknown (`free_mask`), and its foot row, the
    /// place held to the foot of the perpendicular from the origin, compiles none
    /// (`Constraint::rows_in`).  Read off the drawing each time it is asked, so a relation added
    /// or removed has nothing to keep in step.
    pub fn placed_axes(&self) -> Vec<bool> {
        let held = |r: &AxisE| r.a.iter().any(|&q| self.params[q as usize].fixed);
        let mut placed: Vec<bool> = self.axes.iter().map(held).collect();
        for r in self.constraints.iter().flat_map(|c| c.axes_placed_by()) {
            if let Some(p) = placed.get_mut(r) {
                *p = true;
            }
        }
        // where a copy stands is worked out from where its representative does
        let copies: Vec<(usize, usize)> = self.turns.iter().map(|t| (t.copy, t.rep))
            .chain(self.mirrors.iter().map(|m| (m.copy, m.rep)))
            .filter(|(c, _)| c.kind == EntKind::Axis)
            .map(|(c, r)| (c.i(), r.i()))
            .collect();
        while let Some(&(_, rep)) = copies.iter().find(|&&(c, r)| placed[c] && !placed[r]) {
            placed[rep] = true;
        }
        placed
    }

    /// Whether axis `i`'s place is the drawing's to say (`placed_axes`).
    pub fn axis_placed(&self, i: usize) -> bool {
        // (one a row places, by what is remembered of the rows; one a copy stands by may be placed
        // by its copy's, which is asked of the whole drawing, #1986)
        let mut placed = self.axes[i].a.iter().any(|&q| self.params[q as usize].fixed)
            || self.caches.owned.borrow_mut().places(&self.constraints, i);
        let copied = || self.turns.iter().map(|t| (t.copy, t.rep))
            .chain(self.mirrors.iter().map(|m| (m.copy, m.rep)))
            .any(|(c, r)| c.kind == EntKind::Axis && r.i() == i);
        if !placed && copied() {
            placed = self.placed_axes()[i];
        }
        debug_assert!(self.constraints.len() > super::intrinsic::CHECKED
            || placed == self.placed_axes()[i]);
        placed
    }

    /// The numbers of the places no one says (`placed_axes`): neither unknowns nor held, so what
    /// holds or frees a part of the drawing leaves them as they are.
    pub fn idle_places(&self) -> std::collections::BTreeSet<u32> {
        let unplaced = self.axes.iter().zip(self.placed_axes()).filter(|(_, placed)| !placed);
        unplaced.flat_map(|(r, _)| r.a).collect()
    }

    /// Whether where axis `i` stands is a number and no unknown: held whole, or said by nothing.
    pub fn axis_stands_still(&self, i: usize) -> bool {
        self.axes[i].a.iter().all(|&q| self.params[q as usize].fixed) || !self.axis_placed(i)
    }

    /// A fixed Param holding 0, shared by every axis: the kernels that read a line's direction as
    /// `B − A` read an axis's as the segment `(0, d)`, so an axis needs no kernels of its own for
    /// `parallel`, `perpendicular` and `angle`.
    pub fn origin_param(&mut self) -> u32 {
        if let Some(z) = self.zero {
            return z;
        }
        let z = self.param(0.0, true, "zero") as u32;
        self.zero = Some(z);
        z
    }

    /// An arc, its ends on it its own rows (`Owner::Arc`).
    pub fn arc(&mut self, center: usize, start: usize, end: usize, name: &str) -> usize {
        let (cx, cy) = self.point_xy(center);
        let (sx, sy) = self.point_xy(start);
        let r = (sx - cx).dhypot(sy - cy);
        let rp = self.param(r, false, &format!("{name}.r"));
        self.arcs.push(ArcE {
            center: center as u32,
            start: start as u32,
            end: end as u32,
            radius: rp as u32,
            class: Classes::default(),
            round: None,
        });
        let ai = self.arcs.len() - 1;
        self.derive(super::Owner::Arc(ai as u32));
        self.keep_variational();
        ai
    }

    /// Arc from `start` to `end` bulging through `through` — the three-point construction.
    /// Creates the centre point; `None` if the three are collinear.
    pub fn arc_through(
        &mut self,
        start: usize,
        end: usize,
        through: (f64, f64),
        name: &str,
    ) -> Option<usize> {
        let (ax, ay) = self.point_xy(start);
        let (bx, by) = self.point_xy(end);
        let g = three_point_arc(ax, ay, bx, by, through.0, through.1, 1e-9)?;
        let centre = self.point(g.cx, g.cy, false, &format!("{name}.c"));
        let (a, b) = if g.swapped { (end, start) } else { (start, end) };
        Some(self.arc(centre, a, b, name))
    }

    /// A plane over two axes — right along `u`'s, out along `u × v` — standing at `o`, three
    /// Params of its own, and its origin, a point drawn in it and held at `(0, 0)`, minted here.
    /// What the plane is, `Sketch::basis` reads off the axes and `o`; its axes through its place
    /// are its own rows (`Owner::Frame`).
    pub fn plane(&mut self, u: usize, v: usize, o: [f64; 3], name: &str) -> usize {
        let op = self.plane_place(o, name);
        let origin = self.point(0.0, 0.0, true, &format!("{name}.origin"));
        self.push_plane(u, v, op, origin)
    }

    /// A plane whose origin is a point already made — what a document reader and the rebuild
    /// walk build, the point having come with the others.  It is put in the plane and held at
    /// `(0, 0)`.
    pub fn plane_over(&mut self, u: usize, v: usize, o: [f64; 3], origin: usize, name: &str) -> usize {
        let op = self.plane_place(o, name);
        self.hold_origin(origin);
        self.push_plane(u, v, op, origin)
    }

    /// A plane's origin point held at `(0, 0)` of the plane it is about to be drawn in.
    fn hold_origin(&mut self, origin: usize) {
        for p in self.point_params(origin) {
            self.params[p as usize].value = 0.0;
            self.params[p as usize].fixed = true;
        }
    }

    /// An axis as a document or another sketch carries it: its direction and which of the three
    /// are held.  Where it stands is put back by `place_restored`, once the planes over it are.
    pub fn axis_restored(&mut self, d: [f64; 3], held: [bool; 3], class: Classes) -> usize {
        let ri = self.axis(d, "");
        for k in 0..3 {
            let dp = self.axes[ri].d[k] as usize;
            self.params[dp].fixed = held[k];
        }
        self.axes[ri].class = class;
        ri
    }

    /// Where axis `r` stands, as a document or another sketch carries it, put back after the
    /// planes over it are built (a plane stands an axis it is first to place through its own
    /// origin): its numbers, and which of them are held.
    pub fn place_restored(&mut self, r: usize, a: [f64; 3], held: [bool; 3]) {
        for k in 0..3 {
            let q = self.axes[r].a[k] as usize;
            self.params[q].value = a[k];
            self.params[q].fixed = held[k];
        }
    }

    /// **A plane standing where frame `f` does** (#542, `Place::Of`), over axes `u`, `v`: its
    /// place is `f`'s own three Params, so it adds no unknown, and its origin, a point already
    /// made, is put in it and held at `(0, 0)`.  An axis already through that place — `f`'s `u`,
    /// `v` or normal, or one of a plane standing there — is placed by no row of its own; any
    /// other is held through it as `push_plane` holds a plane's axes.  What a frame's standard
    /// datums are.
    pub fn plane_at(&mut self, u: usize, v: usize, f: usize, origin: usize) -> usize {
        let op = self.frames[f].o;
        self.hold_origin(origin);
        let pi = self.chart_plane(u, v, op, origin);
        self.frames[pi].place = super::Place::Of(f as u32);
        self.stand_axes(pi);
        pi
    }

    /// A plane as a document or another sketch carries it: over axes `u`, `v`, standing at `o`
    /// with which of its three numbers are held, its origin a point already made.
    pub fn plane_restored(&mut self, u: usize, v: usize, o: [f64; 3], held: [bool; 3], origin: usize,
                          class: Classes) -> usize {
        let pi = self.plane_over(u, v, o, origin, "");
        for k in 0..3 {
            let q = self.frames[pi].o[k] as usize;
            self.params[q].fixed = held[k];
        }
        self.frames[pi].class = class;
        pi
    }

    /// A datum as a document or another sketch carries it (#542): over axes `u`, `v`, standing
    /// where frame `f` does, its origin a point already made.
    pub fn datum_restored(&mut self, u: usize, v: usize, f: usize, origin: usize, class: Classes)
        -> usize {
        let pi = self.plane_at(u, v, f, origin);
        self.frames[pi].class = class;
        pi
    }

    /// The three Params of where a plane stands, `name.x` … `name.z`.
    pub(super) fn plane_place(&mut self, o: [f64; 3], name: &str) -> [u32; 3] {
        [0, 1, 2].map(|k| self.param(o[k], false, &format!("{name}.{}", ["x", "y", "z"][k])) as u32)
    }

    /// A plane over axes `u`, `v`, standing at `op`, its origin drawn in it.
    /// Its axes pass through its origin: its `PlaneAxis` rows, which read (and so place) both.
    fn push_plane(&mut self, u: usize, v: usize, op: [u32; 3], origin: usize) -> usize {
        let pi = self.chart_plane(u, v, op, origin);
        self.stand_axes(pi);
        pi
    }

    /// The plane over axes `u`, `v` standing at `op`, its origin drawn in it, and no row.
    pub(super) fn chart_plane(&mut self, u: usize, v: usize, op: [u32; 3], origin: usize) -> usize {
        let pi = self.frames.len();
        self.points[origin].plane = Some(pi as u32);
        self.frames.push(FrameE::charted(Chart { u: u as u32, v: v as u32, o: op, origin: origin as u32,
                                                 normal: None, planar: true,
                                                 place: super::Place::Own, square: false,
                                                 along: [None; 2], stands_at: None }));
        pi
    }

    /// Plane `pi`'s axes held through its place, its `PlaneAxis` rows (`Owner::Frame`) — each
    /// stood there first where `pi` is the first to place it.
    fn stand_axes(&mut self, pi: usize) {
        let o = self.frames[pi].o.map(|q| self.params[q as usize].value);
        let reads = self.rows_of(super::Owner::Frame(pi as u32));
        for c in reads.iter().filter(|c| c.kind == crate::constraints::CKind::PlaneAxis) {
            let ax = c.args[1].ent().i();
            if !self.axis_placed(ax) {
                self.stand_axis_through(ax, o);
            }
        }
        self.derive(super::Owner::Frame(pi as u32));
    }

    /// **Plane `pi`'s normal, `P.normal`**: an axis along `u × v` through its origin, minted the
    /// first time it is asked for, under `name`.  Held so by three rows of its own — square to `u`
    /// (`Perpendicular3`), a quarter turn on from `v` about `u` (`PerpendicularAbout`, `ccw`),
    /// which holds it square to `v` on `u × v`'s side, and through the origin (`PlaneAxis`) — and
    /// seeded along `u × v` (`seed_normals`).  Three unknowns and three rows for its direction,
    /// the unit row among them, and its place's two against `PlaneAxis`'s two: no freedom of its
    /// own, and no root against `u × v` (#629), so a solve cannot turn it over and leave its
    /// plane mirrored.
    pub fn plane_normal(&mut self, pi: usize, name: &str) -> usize {
        if let Some(n) = self.frames[pi].normal {
            return n as usize;
        }
        let n = self.axis(self.basis(pi).normal(), name);
        self.stand_normal(pi, n);
        n
    }

    /// **Frame `pi`'s normal, where it has one to mint** (#469): `plane_normal`'s of a frame with
    /// axes, `None` of one that owns none — a frame no chart was read of, `u × v` of nothing.
    pub fn frame_normal(&mut self, pi: usize, name: &str) -> Option<usize> {
        self.frames[pi].chart.is_some().then(|| self.plane_normal(pi, name))
    }

    /// Axis `n` made plane `pi`'s normal: its rows, and it seeded so (`plane_normal`).  What a
    /// document reader calls with an axis already made.
    pub fn stand_normal(&mut self, pi: usize, n: usize) {
        self.frames[pi].normal = Some(n as u32);
        self.derive(super::Owner::Normal(pi as u32));
        self.seed_normal(pi);
    }

    /// Every plane's normal turned along `u × v` as its axes now stand, and stood through where
    /// it stands — after anything that moves a plane's seed, since a normal left against `u × v`
    /// would start the solve at its rows' cut.
    pub fn seed_normals(&mut self) {
        for pi in 0..self.frames.len() {
            self.seed_normal(pi);
        }
    }

    /// `seed_normals` of one frame.
    pub fn seed_normal(&mut self, pi: usize) {
        let Some(n) = self.frames[pi].chart.as_ref().and_then(|c| c.normal).map(|n| n as usize) else {
            return;
        };
        let b = self.basis(pi);
        for (k, x) in b.normal().into_iter().enumerate() {
            let q = self.axes[n].d[k] as usize;
            if !self.params[q].fixed {
                self.params[q].value = x;
            }
        }
        // a place a `fix` holds stays where it is held
        let held = self.axes[n].a.iter().any(|&q| self.params[q as usize].fixed);
        if !held {
            self.stand_axis_through(n, b.o);
        }
    }

    /// **Every point a motion carries to a stated roll seeded where the motion carries it**
    /// (#366, a `CarriedPoint` at a stated roll): in space at `Pose(τ)·x`, drawn in a plane at its
    /// shadow there.
    /// The rows are linear in the point, so the solve would find it from anywhere; but a plane
    /// drawn over carried points is turned along its lines before the solve (`views::align`), and
    /// a frame carried past a quarter turn would stand its axes against its lines from where it
    /// was seeded.  Whether any point moved; the caller puts the hidden points back and places
    /// the planes again.
    pub fn seed_carried(&mut self) -> bool {
        use crate::expr;
        let mut moved = false;
        // a roll written over a face family's running number is worked out at the station the
        // sketch holds, before the document's expressions are (`expr::evaluate`), as they will be
        self.refresh_held();
        let held = self.held_numbers();
        let stated = |a: &Arg| -> f64 {
            let Arg::Expr(e) = a else { return a.num() };
            expr::parse_in(&e.text, self.units).ok()
                .and_then(|p| expr::eval(&p.body, &held).ok())
                .and_then(|v| v.number())
                .map_or(e.value, |v| expr::to_arg_units(crate::constraints::SpecKind::Angle, v))
        };
        for ci in 0..self.constraints.len() {
            let c = &self.constraints[ci];
            if !c.kind.reads_motion() || !c.stated_roll() || !c.states_rows() {
                continue;
            }
            let (Arg::Ent(x), Arg::Ent(of), Arg::Ent(m)) = (&c.args[0], &c.args[1], &c.args[2])
            else { continue };
            let roll = match c.free {
                Some(f) => f.m * self.params[f.param as usize].value + f.c,
                None => stated(&c.args[3]),
            };
            let Ok(family) = crate::motion::Family::read(self, m.i()) else { continue };
            let Ok(pose) = family.at(roll) else { continue };
            let to = pose.point(self.world_point(of.i()));
            let p = &self.points[x.i()];
            let seeds = match (p.z, p.plane) {
                (Some(z), _) => vec![(p.x, to[0]), (p.y, to[1]), (z, to[2])],
                (None, Some(pl)) => {
                    let (a, b) = self.basis(pl as usize).view_coords(to);
                    vec![(p.x, a), (p.y, b)]
                }
                _ => continue,
            };
            for (q, v) in seeds {
                let q = &mut self.params[q as usize];
                if !q.fixed && v.is_finite() && (q.value - v).abs() > 1e-12 * (1.0 + v.abs()) {
                    q.value = v;
                    moved = true;
                }
            }
        }
        moved
    }

    /// The plane axis `r` is the normal of, where it is one.
    pub fn normal_of(&self, r: usize) -> Option<usize> {
        self.frames.iter().position(|p| p.chart.as_ref().is_some_and(|c| c.normal == Some(r as u32)))
    }

    /// Stand axis `r`'s line through `x`, its direction kept: its place is the foot of the
    /// perpendicular from the world origin to that line.
    pub fn stand_axis_through(&mut self, r: usize, x: [f64; 3]) {
        let d = self.axes[r].d.map(|p| self.params[p as usize].value);
        let Some(d) = crate::space::normalised(d) else { return };
        let foot = crate::space::sub(x, crate::space::scale(d, crate::space::dot(x, d)));
        for k in 0..3 {
            let q = self.axes[r].a[k] as usize;
            self.params[q].value = foot[k];
        }
    }

    /// A plane fixed where `b` stands — its axes and its origin held — for a caller that has a
    /// basis in hand rather than a document: a test, a drawing's measuring plane.
    pub fn fixed_plane(&mut self, b: crate::plane::Basis, name: &str) -> usize {
        let axes = [(b.u, "u"), (b.v, "v")].map(|(d, k)| {
            let r = self.axis(d, &format!("{name}.{k}"));
            for &p in &self.axes[r].d {
                self.params[p as usize].fixed = true;
            }
            r
        });
        let pi = self.plane(axes[0], axes[1], b.o, name);
        for &p in &self.frames[pi].o {
            self.params[p as usize].fixed = true;
        }
        // its axes, stood through where it stands, held there
        for r in axes {
            for p in self.axes[r].a {
                self.params[p as usize].fixed = true;
            }
        }
        pi
    }

    /// Stand plane `i` at `o`, its axes turned no way and moved with it, so they still pass
    /// through its origin — for a caller that holds a sketch and moves a part rigidly, never for
    /// a solve.
    pub fn set_plane_origin(&mut self, i: usize, o: [f64; 3]) {
        for k in 0..3 {
            let p = self.frames[i].o[k] as usize;
            self.params[p].value = o[k];
        }
        let (u, v) = (self.frames[i].u as usize, self.frames[i].v as usize);
        self.stand_axis_through(u, o);
        self.stand_axis_through(v, o);
    }

    /// A cubic B-spline over `ctrl`, with the clamped uniform knot vector.  `None` if there are
    /// too few control points for a cubic — the curve would have no span to live on.
    pub fn spline(&mut self, ctrl: &[usize]) -> Option<usize> {
        self.spline_with(ctrl, None)
    }

    /// A cubic B-spline with a knot vector of its own — a repeated interior knot is a corner.
    /// `None` if the knots are not ones this control polygon can be drawn with.
    pub fn spline_with(&mut self, ctrl: &[usize], knots: Option<Vec<f64>>) -> Option<usize> {
        self.spline_weighted(ctrl, knots, None)
    }

    /// A rational cubic B-spline: a weight per control point (`curve::weigh`), `None` or all 1
    /// being the polynomial curve, which is stored without them.  `None` where the knots or the
    /// weights are not ones this control polygon can be drawn with.
    pub fn spline_weighted(
        &mut self,
        ctrl: &[usize],
        knots: Option<Vec<f64>>,
        weights: Option<Vec<f64>>,
    ) -> Option<usize> {
        if ctrl.iter().any(|&c| c >= self.points.len()) {
            return None;
        }
        let knots = knots.unwrap_or_else(|| crate::curve::clamped_uniform(ctrl.len()));
        if !crate::curve::knots_valid(&knots, ctrl.len()) {
            return None;
        }
        if weights.as_ref().is_some_and(|w| !crate::curve::weights_valid(w, ctrl.len())) {
            return None;
        }
        self.splines.push(SplineE {
            ctrl: ctrl.iter().map(|&c| c as u32).collect(),
            knots,
            weights: weights.filter(|w| w.iter().any(|&x| x != 1.0)),
            beside: None,
            class: Classes::default(),
        });
        Some(self.splines.len() - 1)
    }

    /// A cubic B-spline that passes through `pts`, in order.  The control points are computed,
    /// not clicked — the same bargain `arc_through` strikes: the third click of a three-point
    /// arc is construction input, not a sketch point.  `None` if there are too few points for a
    /// cubic, or they give no parameterisation.
    pub fn spline_through(&mut self, pts: &[(f64, f64)]) -> Option<usize> {
        self.spline_through_held(pts, &[])
    }

    /// The same, holding the curve to the places that came from a Point rather than from empty
    /// space: each becomes a `PointOnSpline` whose parameter is *pinned* at the value the fit
    /// chose for it.
    ///
    /// The pin is what makes the answer determinate.  A contact whose parameter is free says
    /// only "the curve passes through here somewhere along its length", so a curve through m
    /// points keeps m degrees of freedom — it can slide along itself and still meet every one of
    /// them.  The fit already worked out where along, so that is knowledge and not an unknown,
    /// and a curve fitted to fully constrained points comes out fully constrained.
    pub fn spline_through_held(
        &mut self,
        pts: &[(f64, f64)],
        hold: &[Option<usize>],
    ) -> Option<usize> {
        // a short `hold` holds nothing further: the two lists are one-to-one as far as it goes
        if hold.len() > pts.len() || hold.iter().flatten().any(|&p| p >= self.points.len()) {
            return None;
        }
        let (ctrl, knots, at) = crate::curve::interpolating_ctrl(pts)?;
        let ids: Vec<usize> = ctrl
            .iter()
            .enumerate()
            .map(|(i, &(x, y))| self.point(x, y, false, &format!("k{i}")))
            .collect();
        let s = self.spline_with(&ids, Some(knots))?;
        for (i, held) in hold.iter().enumerate() {
            let Some(p) = *held else { continue };
            // pinned: the fit worked out where along the curve this point sits, so that is
            // knowledge and not something to solve for
            let c = Constraint::new(
                crate::constraints::CKind::PointOnSpline,
                vec![
                    Arg::Ent(EntRef::point(p)),
                    Arg::Ent(EntRef::spline(s)),
                    Arg::Seed { value: at[i], pinned: true },
                ],
            );
            self.add(c);
        }
        Some(s)
    }

    /// Four lines round the corners `a` and (x1, y1), sharing corner points, with three
    /// perpendicular constraints.  Three, not four: the fourth follows, so adding it would make
    /// every rectangle over-constrained by one equation.  What is left is the 5 DOF a rectangle
    /// has — position, rotation, width, height.
    pub fn rectangle(&mut self, a: usize, x1: f64, y1: f64, name: &str) -> Vec<usize> {
        let (x0, y0) = self.point_xy(a);
        let corners = [
            a,
            self.point(x1, y0, false, &format!("{name}.b")),
            self.point(x1, y1, false, &format!("{name}.c")),
            self.point(x0, y1, false, &format!("{name}.d")),
        ];
        let lines: Vec<usize> =
            (0..4).map(|i| self.line(corners[i], corners[(i + 1) % 4])).collect();
        for i in 0..3 {
            let c = Constraint::two_line(
                crate::constraints::CKind::Perpendicular,
                EntRef::line(lines[i]),
                EntRef::line(lines[i + 1]),
            );
            self.add(c);
        }
        lines
    }

    pub fn rectangle_xy(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, name: &str) -> Vec<usize> {
        let a = self.point(x0, y0, false, &format!("{name}.a"));
        self.rectangle(a, x1, y1, name)
    }

    /// Append a constraint, assigning it a fresh document-stable id.
    ///
    /// This is also where a constraint's own hidden unknowns become real Params: a `Param` slot
    /// arrives holding the seed number (from `constraints::seed_param`, from a document, or from
    /// the caller) and leaves holding the index of the Param that now carries it.  Doing it here
    /// and only here means a constraint is a number on the way in — which is what a document
    /// stores and what `graft` copies — and an index everywhere the solver looks at it.
    pub fn add(&mut self, c: Constraint) -> u32 {
        let expr = crate::expr::has_expr(&c.args);
        let id = self.add_quiet(c);
        if expr {
            crate::expr::evaluate(self);   // its text may read names, or define one others read
        }
        // an energy, or a row an energy's curve may be held by (#121)
        self.keep_variational();
        id
    }

    /// `add` without the expression pass, for a caller adding a whole document one constraint at
    /// a time and evaluating once at the end — `graft`, the rebuild walk behind deletion,
    /// copying, pasting and the part a drag works on.  Evaluating per add would parse every
    /// expression in the document again for each one that carries text, and would make a
    /// dimension whose definition has not been grafted yet briefly a free variable — allocating
    /// an unknown the next pass immediately retires.
    pub fn add_quiet(&mut self, mut c: Constraint) -> u32 {
        c.kind = self.settled_kind(&c);
        // an ordinate's form is its operands' (`constraints::ordinate_form`), read here and only
        // here, so whatever a caller handed in — a document, a paste, a binding's record — the
        // kernel is the one the points and the direction give it now
        if let Some(i) = c.kind.form_slot() {
            if let (Arg::Ent(p), Arg::Ent(q), Arg::Ent(t)) = (&c.args[0], &c.args[1], &c.args[2]) {
                let word = crate::constraints::ordinate_word(c.kind, &c.args);
                let f = crate::constraints::ordinate_form(self, p.i(), q.i(), *t, word);
                c.args[i] = Arg::Int(f as i64);
            }
        }
        if c.id == 0 {
            self.next_cid += 1;
            c.id = self.next_cid;
        } else {
            self.next_cid = self.next_cid.max(c.id);
        }
        let id = c.id;
        // a relation in space reads the hidden points its drawn operands lift to, so they are
        // minted here — after the id, so a constraint that arrived carrying one keeps it — and
        // the statement takes the twin its plane can feed; a point on no view has no lift, and
        // `constraints::validate` is where that is refused
        for p in c.lifted_points(self) {
            self.lift_point(p);
        }
        // and a derivative reads its line's ends there too, and a tangent column for every
        // column its use moves by one (§6.21)
        if let Some(d) = c.along {
            if let super::Toward::Line(l) = self.duals[d].toward {
                for p in self.line_ends(l) {
                    self.lift_point(p);
                }
            }
            let cols = c.row_params(self);
            self.mint_tangents(d, &cols);
        }
        // **the tangent at a point reads the place of the contact holding that point** (#251): one
        // unknown, the contact's, whatever this statement arrived carrying — a seed, a pin, a
        // name — so a copy or a document read back shares it again
        if let Some((slots, at, on)) = c.tangent_at() {
            let place = match c.kind {
                // stated beside its own contact, the last added: a point where a curve crosses
                // itself is held on it twice, each place bounded apart (#109)
                crate::constraints::CKind::CurvePlace => self.places_holding(at, on).last(),
                _ => self.holding(at, on),
            };
            if let Some(place) = place {
                for (&t, &p) in slots.iter().zip(c.reads_place(&place)) {
                    c.args[t] = Arg::Param(p);
                }
            } else if let Some(u) = self.free_curve_end(on, at) {
                c.args[slots[0]] = Arg::Seed { value: u, pinned: true };
            }
        }
        for (i, name) in c.kind.param_slots() {
            if matches!(c.args[i], Arg::Param(_)) {
                continue;   // already allocated (a constraint moved between sketches)
            }
            // a carried point's roll the statement states is no unknown of its own (#366)
            if c.kind.roll_slot() == Some(i) && matches!(c.args[i], Arg::Expr(_)) {
                continue;
            }
            // a contact pinned to a face family's running number owns its parameter, held
            let held = match &c.args[i] {
                Arg::Shared { name, .. } => self.held.get(name).copied(),
                _ => None,
            };
            if let Some(h) = held {
                c.args[i] = Arg::Param(h.param);
                continue;
            }
            if let &Arg::Shared { ref name, seed, m, c: plus } = &c.args[i] {
                // one unknown a name, the first contact's to seed and every later one's to own; a
                // retired one is seeded as a new one is, since it may have been a number
                let v = seed.unwrap_or_else(|| {
                    (crate::constraints::seed_param(self, c.kind, &c.args, i) - plus) / m
                });
                // a number the dimensions read already is the place itself, on the place's scale
                let first = !self.places().contains_key(name.as_str());
                let (p, fresh) = crate::expr::free_param(self, name, v);
                if fresh || first {
                    let scale = crate::constraints::param_scale(self, c.kind, &c.args, i);
                    self.params[p as usize].scale = scale;
                }
                // tied to it by a number, the place is a parameter of its own, derived from it
                let p = if (m, plus) == (1.0, 0.0) {
                    p
                } else {
                    let scale = crate::constraints::param_scale(self, c.kind, &c.args, i);
                    let at = m * self.params[p as usize].value + plus;
                    let param = self.param_scaled(at, false, &format!("c{id}.t"), scale) as u32;
                    self.ties.push(super::Tie { param, of: p, m, c: plus });
                    param
                };
                c.args[i] = Arg::Param(p);
                continue;
            }
            let (v, pinned) = match c.args[i] {
                Arg::Seed { value, pinned } => (value, pinned),
                ref a => (a.num(), false),
            };
            let scale = crate::constraints::param_scale(self, c.kind, &c.args, i);
            let p = self.param_scaled(v, pinned, &format!("c{id}.{name}"), scale);
            c.args[i] = Arg::Param(p as u32);
        }
        // and a contact arriving after a tangent at its point gives that tangent its place
        let holds = c.holds_on();
        self.constraints.push(c);
        if let Some((at, on, place)) = holds {
            self.share_place(at, on, place);
        }
        // the private geometry's own row, moving as the use does
        self.twin_new_intrinsic(self.constraints.len() - 1);
        id
    }

    /// The twin of `c`'s kind its planes can feed, decided before anything is minted for it: a
    /// projection where either plane moves in the solve reads both images' lifts and both planes'
    /// axes, and over two fixed planes only the two drawn points (`CKind::attitude_twin`).
    pub(crate) fn settled_kind(&self, c: &Constraint) -> crate::constraints::CKind {
        let reads = c.attitudes_read(self);
        match reads.is_empty() {
            true => c.kind,
            false => c.kind.attitude_twin(reads.iter().any(|&v| !self.plane_fixed(v))),
        }
    }

    /// The place the contact holding point `at` on curve (or envelope) `on` owns: the first such
    /// contact's unknowns, where one is in the sketch.
    pub fn holding(&self, at: usize, on: EntRef) -> Option<Vec<u32>> {
        self.constraints.iter().find_map(|c| c.holds_on().filter(|h| h.0 == at && h.1 == on))
            .map(|h| h.2)
    }

    /// The place of every contact holding point `at` on `on`, in the order they were added
    /// (`Constraint::placed_on`).
    pub fn places_holding(&self, at: usize, on: EntRef) -> impl Iterator<Item = Vec<u32>> + '_ {
        self.constraints.iter().filter_map(move |c| match c.placed_on() {
            Some((a, e, p)) if a == at && e == on => Some(p),
            _ => None,
        })
    }

    /// Where along free curve `on` point `at` is, where it is one of its two ends: on the curve
    /// because it runs from there, with no contact to say so.
    pub fn free_curve_end(&self, on: EntRef, at: usize) -> Option<f64> {
        let i = match on.kind {
            EntKind::Curve if self.curve_extremal(on.i()) => on.i(),
            _ => self.hung_curve(on)?,
        };
        self.curves[i].args.iter().position(|e| e.i() == at).map(|k| k as f64)
    }

    /// Every tangent at point `at` of curve `on` reads place `place` (#251): one stated before
    /// the contact holding its point took unknowns of its own, retired here once nothing owns
    /// them.
    fn share_place(&mut self, at: usize, on: EntRef, place: Vec<u32>) {
        // a second contact holding the point there leaves the tangent with the first's
        if self.holding(at, on).as_ref() != Some(&place) {
            return;
        }
        let mut retired = Vec::new();
        for c in self.constraints.iter_mut() {
            let Some((slots, a, e)) = c.tangent_at() else { continue };
            if a != at || e != on {
                continue;
            }
            let place = c.reads_place(&place).to_vec();
            for (&t, &p) in slots.iter().zip(&place) {
                if let Arg::Param(q) = c.args[t] {
                    if q != p {
                        retired.push(q);
                    }
                }
                c.args[t] = Arg::Param(p);
            }
        }
        for q in retired {
            if !self.constraints.iter().any(|c| c.owns(q)) {
                self.params[q as usize].fixed = true;
            }
        }
    }

    /// Drop a constraint.  Its own unknowns stay in the parameter vector — every index above
    /// them names something — but are retired to `fixed`, since a free parameter no equation
    /// mentions is a degree of freedom the sketch does not actually have, and diagnosis would
    /// report it.  The rebuild walk (`graft::without`) is the path that reclaims the slots.
    pub fn remove(&mut self, id: u32) {
        let (mut expr, own) = self.constraint(id)
            .map_or((false, Vec::new()), |c| (crate::expr::has_expr(&c.args), c.aux_params()));
        let dual = self.constraint(id).and_then(|c| c.along);
        self.constraints.retain(|c| c.id != id);
        // a shared unknown stays free while another contact still owns it — one shared by name
        // (`t == s`) or a contact's place read by a tangent at its point (#251)
        for p in own {
            if self.constraints.iter().any(|c| c.owns(p)) {
                continue;
            }
            // one the document names, or a place tied to it, was its reader: `evaluate` retires
            // the name once nothing reads it
            let tied = self.tied_to(p).0 != p;
            self.ties.retain(|t| t.param != p);
            let named = self.unknown_name(p).is_some();
            if !named {
                self.params[p as usize].fixed = true;
            }
            expr |= tied || named;
        }
        if let Some(d) = dual {
            self.retire_tangents(d);
        }
        self.placements.remove(&id);
        if expr {
            // it may have been the last reader of an unknown the document names
            crate::expr::evaluate(self);
        }
        self.keep_variational();
    }

    pub fn constraint(&self, id: u32) -> Option<&Constraint> {
        self.constraints.iter().find(|c| c.id == id)
    }

    /// Set a numeric argument on one constraint — a dimension, a flag, a count — and bring the
    /// document's expressions back into step when the write replaced one.  Whoever sets a number
    /// means the number, so the expression goes; but it may have defined a name others read, or
    /// have been the last reader of a free variable, and neither can be left as it was.
    ///
    /// `false` when there is no such constraint or no such argument, exactly as `set_num`.
    pub fn set_constraint_num(&mut self, id: u32, name: &str, v: f64) -> bool {
        let Some(c) = self.constraint_mut(id) else { return false };
        let was = c.arg_index(name).is_some_and(|i| matches!(c.args[i], Arg::Expr(_)));
        if !c.set_num(name, v) {
            return false;
        }
        if was {
            crate::expr::evaluate(self);
        }
        true
    }

    pub fn constraint_mut(&mut self, id: u32) -> Option<&mut Constraint> {
        self.constraints.iter_mut().find(|c| c.id == id)
    }

    pub fn index_of(&self, id: u32) -> Option<usize> {
        self.constraints.iter().position(|c| c.id == id)
    }

    /// **Only the rows `keep` takes kept**: what is asked of a part of the drawing's statements.  A
    /// row dropped which says where an axis stands (`Constraint::axes_placed_by`) is carried
    /// instead, stating nothing, so an axis the part leaves loose is seen loose (`placed_axes`);
    /// and the foot of an axis with no place goes, so what the part holds after this gives it none.
    pub fn keep_rows(&mut self, mut keep: impl FnMut(&Constraint) -> bool) {
        let placed = self.placed_axes();
        self.constraints.retain_mut(|c| match kept_as(c, keep(c), &placed) {
            Some(carried) => { c.carried = carried; true }
            None => false,
        });
    }

    /// **Exactly the rows `ids` kept, in that order**: the one bulk edit of a drawing's statements
    /// that may put them in another.  Where each stands is read again (`Owned`, which knows a row
    /// taken out and not two exchanged).
    pub fn order_rows(&mut self, ids: &[u32]) {
        let mut by_id: BTreeMap<u32, Constraint> =
            self.constraints.drain(..).map(|c| (c.id, c)).collect();
        self.constraints.extend(ids.iter().filter_map(|id| by_id.remove(id)));
        *self.caches.owned.get_mut() = Default::default();
    }

    /// The rows `keep_rows` would leave, this drawing left as it is.
    pub fn kept_rows(&self, mut keep: impl FnMut(&Constraint) -> bool) -> Vec<Constraint> {
        let placed = self.placed_axes();
        self.constraints.iter().filter_map(|c| {
            let carried = kept_as(c, keep(c), &placed)?;
            Some(Constraint { carried, ..c.clone() })
        }).collect()
    }

    /// `Constraint::rows_in` of any of the drawing's constraints, the axes' places read once.
    pub fn rows_by(&self) -> impl Fn(&Constraint) -> usize + '_ {
        let placed = self.placed_axes();
        move |c| match c.kind {
            crate::constraints::CKind::AxisFoot => placed[c.args[0].ent().i()] as usize,
            _ => c.rows_in(self),
        }
    }

    pub fn n_residuals(&self) -> usize {
        let rows = self.rows_by();
        self.constraints.iter().filter(|c| c.states_rows()).map(rows).sum()
    }

    /// Constraints the user added (excludes intrinsic and soft/transient ones).
    pub fn user_constraints(&self) -> Vec<&Constraint> {
        self.constraints.iter().filter(|c| !(c.is_intrinsic() || c.soft)).collect()
    }

    /// Everything that must be satisfied: excludes soft ones such as drag targets, and claims,
    /// which are judged rather than satisfied.  This is the named half of the rule the solve
    /// seams spell out inline — a caller that only wants the list asks here, so a consumer added
    /// later inherits both exclusions instead of having to remember them.
    pub fn hard_constraints(&self) -> Vec<&Constraint> {
        let placed = self.placed_axes();
        let idle = |c: &Constraint| c.kind == crate::constraints::CKind::AxisFoot
            && !placed[c.args[0].ent().i()];
        self.constraints.iter().filter(|c| c.acts() && !idle(c)).collect()
    }

    pub fn hard_ids(&self) -> Vec<u32> {
        self.hard_constraints().into_iter().map(|c| c.id).collect()
    }
}
