//! **The parts cut from sheet, and the outline each is cut along** (#1393, `solventc --flat`):
//! which of a document's parts are flat, read off each one's exact B-rep, and for each its outline
//! in its own plane, exact — the outer contours and the holes told apart — as a DXF file
//! (`dxf::write`).
//!
//! **A flat part** is bounded by two parallel plane faces and by faces square to them alone: a
//! prism of its outline, one thickness through.  Any other part is refused by the face that is not
//! so.  Where more than one pair of faces will do (a plain board has three), the outline is that of
//! the pair nearest together, so the thickness is the least; a hole or a notch leaves only the pair
//! it goes through.
//!
//! **The outline** is the seen face's boundary: every plane face on that side together, an edge
//! between two of them none of it, and an edge a flush neighbour split joined again.  A line, a
//! circle's arc, an ellipse's and a spline are what they are; a curve with no closed form (a trace,
//! a point's path) is the spline within a millionth of a millimetre of it the STEP export writes.
//! It is seen from outside the part with the part's own `top` nearest, else its `front`, else its
//! `right` — the way its component draws it, whichever way it stands in the assembly — and turned,
//! never over, so its box lies along the axes, its length along x, its corner at the origin.
//!
//! **What a part is, how many and what it is called are the cut list's** (`stock::rows`).  The
//! cut list joins parts called alike with one box and one volume, which two different outlines can
//! share, so its row is parted here by outline: two are one file only where one laid on the other,
//! turned over or not, is the same curves.
//!
//! **What is marked on the part goes with it** (#1394, `Sketch::marks_on`): a curve stated to lie
//! on its seen face is on a layer of its own (`MARKS`), and one on the face turned away on another
//! (`MARKS_FAR`), where it lies as seen through the part, so no mark is written as if it were on
//! the face in view.  A mark is of what the part is: two parts marked apart are two files, and a
//! part turned over has its marks on the other face.  A mark on neither, on the cut edge, no
//! drawing of the outline holds, and it is said (`Cut::unwritten`).

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::brep::geom::{Curve, Frame, Surface, V};
use crate::brep::topo::{Brep, Coedge, EdgeCurve, VertexId};
use crate::dxf::{cross, distance, dot, sub, Along, Layer, Path, Seg, P};
use crate::json::{object, Json};
use crate::model::Sketch;
use crate::solid::Exact;
use crate::space;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// The layers a part is written on: what frees it from the sheet, and what is cut out of it.
pub const OUTER: &str = "OUTER";
pub const INNER: &str = "INNER";

/// The layers of what is marked on it: on the face seen, and on the one turned away.
pub const MARKS: &str = "MARKS";
pub const MARKS_FAR: &str = "MARKS_FAR";

/// How far a face may stand from where a flat part's would, across the part (mm): the bar the
/// kernel's exported curves are held to.
const LEVEL: f64 = crate::brep::step::FIT;

/// A flat part's outline, in the document's unit.
#[derive(Clone, Debug)]
pub struct Outline {
    /// Where it was read, in millimetres about the solid's own origin (`solid::Exact::origin`):
    /// the corner of its box on the seen face, `x` along its length, `z` toward the eye.  What
    /// else lies on that face is carried into the file by it.
    pub frame: Frame,
    /// Its length, width and thickness.
    pub size: [f64; 3],
    /// The outer contours, counter-clockwise — one, but for a part in several pieces.
    pub outer: Vec<Path>,
    /// The holes, clockwise.
    pub inner: Vec<Path>,
    /// What is marked on the seen face, each curve a path of its own.
    pub near: Vec<Path>,
    /// What is marked on the face turned away, where it lies as seen through the part.
    pub far: Vec<Path>,
    /// The most a spline stands from the curve it was fitted to (mm); 0 where all is exact.
    pub fitted: f64,
}

/// One flat part, and the file it is written in.
#[derive(Clone, Debug)]
pub struct Flat {
    /// What the cut list calls it.
    pub name: String,
    /// Its file's name.
    pub file: String,
    pub outline: Outline,
    /// Each object that is this part, by the name a reader writes.
    pub objects: Vec<String>,
    /// Those of them that are it turned over.
    pub turned: Vec<String>,
}

/// Objects that are no flat part, one part all, and why.
#[derive(Clone, Debug, PartialEq)]
pub struct Refused {
    pub name: String,
    pub objects: Vec<String>,
    pub why: String,
}

/// The flat parts of a document and the parts that are not.
#[derive(Clone, Debug)]
pub struct Cut {
    pub parts: Vec<Flat>,
    pub refused: Vec<Refused>,
    /// The curves marked on a part that no file has, each said why.
    pub unwritten: Vec<String>,
}

/// **The flat parts among `objects`**, in the cut list's order, each with its outline; or the
/// first object that would not evaluate, or mark that is not on its face, said why.
pub fn read(sk: &Sketch, objects: &[usize]) -> Result<Cut, String> {
    let mut cut = Cut { parts: Vec::new(), refused: Vec::new(),
        unwritten: crate::brep::export::unmarked(sk, objects) };
    for row in crate::stock::rows(sk, objects)? {
        let name = &row.stock.name;
        let from = cut.parts.len();
        // each instance's marks are its own, so where one has any each is read by itself
        let groups = row.solids.iter().flat_map(|solids| {
            let marked = solids.iter().any(|&i| sk.marks_on(i).next().is_some());
            solids.chunks(if marked { 1 } else { solids.len().max(1) })
        });
        for solids in groups {
            // drawn as an unmirrored one of them stands, where there is one
            let mirrored = |i: usize| sk.solids[i].binding.as_ref().is_some_and(|b| b.mirror.is_some());
            let rep = solids.iter().copied().find(|&i| !mirrored(i)).unwrap_or(solids[0]);
            let base = sk.binding_pose(rep).unwrap_or_else(crate::plane::Basis::world);
            let exact = sk.exact_solid(rep);
            let outline = exact.as_ref().map_err(String::clone)
                .and_then(|x| outline(x, &Frame::new([0.0; 3], base.normal(), base.u), sk.units.name()));
            let outline = match outline {
                Ok(mut o) => {
                    let x = exact.as_ref().expect("an outline is of a solid");
                    let edge = o.mark(x, crate::solid::on_face::marks(sk, rep, x.mm)?)?;
                    cut.unwritten.extend(edge.into_iter().map(|m| format!("`{m}` is not written: it \
                        lies on the edge `{}` is cut along, and on neither of its flat faces",
                        sk.solid_name(rep))));
                    o
                }
                Err(why) => {
                    let objects = solids.iter().map(|&i| sk.solid_name(i)).collect();
                    cut.refused.push(Refused { name: name.clone(), objects, why });
                    continue;
                }
            };
            let (at, over) = match cut.parts[from..].iter().enumerate()
                .find_map(|(k, p)| laid(&outline, &p.outline).map(|over| (from + k, over))) {
                Some(found) => found,
                None => {
                    cut.parts.push(Flat { name: name.clone(), file: String::new(), outline,
                        objects: Vec::new(), turned: Vec::new() });
                    (cut.parts.len() - 1, false)
                }
            };
            let part = &mut cut.parts[at];
            // one that is its own mirror image is never turned over
            let handed = (over || solids.iter().any(|&i| mirrored(i) != mirrored(rep)))
                && !carried(&part.outline, &part.outline, true);
            for &i in solids {
                let called = sk.solid_name(i);
                if handed && over != (mirrored(i) != mirrored(rep)) { part.turned.push(called.clone()); }
                part.objects.push(called);
            }
        }
    }
    name_files(&mut cut.parts);
    Ok(cut)
}

// ---- which faces are flat, and which are square to them -------------------------------------

/// A face's surface as a reader calls it.
fn called(s: &Surface) -> &'static str {
    match s {
        Surface::Cone(..) => "a cone",
        Surface::Cylinder(..) => "a cylinder",
        Surface::Sphere(..) => "a sphere",
        Surface::Torus(..) => "a torus",
        _ => "a curved face",
    }
}

/// Whether every straight line of `s` along `n` stays on it, `slack` the sine two directions
/// are one within: a wall square to a plane face whose normal is `n`.
fn runs_along(s: &Surface, n: V, slack: f64) -> bool {
    let along = |d: V| space::norm(space::cross(d, n)) <= slack * space::norm(d);
    match s {
        Surface::Plane(f) => space::dot(f.z, n).abs() <= slack,
        Surface::Cylinder(f, _) | Surface::Extrusion(f, _) => along(f.z),
        Surface::Affine(m) => matches!(m.of, Surface::Cylinder(..) | Surface::Extrusion(..))
            && along(m.map.vector(m.of.frame().z)),
        // a net ruled that way: every row of poles the first moved along `n`
        Surface::BSpline(_, net) => {
            let w = |i: usize, j: usize| net.weights.as_ref().map_or(1.0, |w| w[i][j]);
            let rows = net.poles.len();
            let columns = net.poles[0].len();
            let moved = |a: (usize, usize), b: (usize, usize)| {
                let d = space::sub(net.poles[a.0][a.1], net.poles[b.0][b.1]);
                space::norm(space::cross(d, n)) <= LEVEL && w(a.0, a.1) == w(b.0, b.1)
            };
            (0..rows).all(|i| (0..columns).all(|j| moved((i, j), (0, j))))
                || (0..rows).all(|i| (0..columns).all(|j| moved((i, j), (i, 0))))
        }
        _ => false,
    }
}

/// The outward normal of a plane face; `None` for any other.
fn flat_normal(b: &Brep, f: usize) -> Option<(V, f64)> {
    let face = &b.faces()[f];
    let Surface::Plane(p) = &face.surface else { return None };
    let n = space::scale(space::unit(space::cross(p.x, p.y)), if face.reversed { -1.0 } else { 1.0 });
    Some((n, space::dot(n, p.o)))
}

/// How the solid stands between its plane faces square to `n`.
struct Between {
    n: V,
    /// How far apart the outermost two are (mm).
    thickness: f64,
    /// The faces on the side `n` points to.
    seen: Vec<usize>,
    /// The faces on the other.
    unseen: Vec<usize>,
    /// The first face that keeps it from being a flat part, said, and how many there are.
    wrong: Option<(String, usize)>,
}

fn between(b: &Brep, n: V, slack: f64, length: &dyn Fn(f64) -> String) -> Option<Between> {
    // each plane face square to `n`: which way it faces and where along `n` it is
    let level = |f: usize| flat_normal(b, f)
        .filter(|(m, _)| space::norm(space::cross(*m, n)) <= slack)
        .map(|(m, at)| if space::dot(m, n) > 0.0 { (true, at) } else { (false, -at) });
    let levels: Vec<Option<(bool, f64)>> = (0..b.faces().len()).map(level).collect();
    let facing = |up: bool| levels.iter().flatten().filter(move |l| l.0 == up).map(|l| l.1);
    let (top, bottom) = (facing(true).fold(f64::NEG_INFINITY, f64::max), facing(false).fold(f64::INFINITY, f64::min));
    if !(top - bottom > LEVEL && (top - bottom).is_finite()) { return None }
    let mut out = Between { n, thickness: top - bottom, seen: vec![], unseen: vec![], wrong: None };
    for (f, l) in levels.iter().enumerate() {
        let face = &b.faces()[f];
        let why = match *l {
            Some((up, at)) => {
                let off = if up { top - at } else { at - bottom };
                if off <= LEVEL {
                    if up { out.seen.push(f) } else { out.unseen.push(f) }
                    continue;
                }
                format!("lies {} below the flat face it is parallel to, so the part is not one thickness \
                    through", length(off))
            }
            None if runs_along(&face.surface, n, slack) => continue,
            None => match flat_normal(b, f) {
                Some((m, _)) => format!("leans {}° from square to the flat faces",
                    crate::json::fmt_g(space::dot(m, n).abs().min(1.0).dasin().to_degrees(), 3)),
                None => format!("is {} not square to the flat faces", called(&face.surface)),
            },
        };
        match &mut out.wrong {
            Some((_, more)) => *more += 1,
            None => {
                let path = face.name.joined();
                let face = if crate::vocab::public_path(&path).is_empty() { format!("face {f}") }
                    else { crate::vocab::face_quoted(&path) };
                out.wrong = Some((format!("{face} {why}"), 1));
            }
        }
    }
    Some(out)
}

/// The side a flat part is seen from: of `n` and its opposite, the one nearest the eye of `base`'s
/// top view, else of its front view (looking along its `y`), else of its right.
fn toward_the_eye(n: V, base: &Frame) -> V {
    let [x, y, z] = base.dir_local(n);
    let sign = [z, -y, x].into_iter().find(|c| c.abs() > 1e-6).unwrap_or(1.0);
    if sign > 0.0 { n } else { space::scale(n, -1.0) }
}

/// **A solid's outline, where it is a flat part** (see the module), drawn as `base`, its
/// component's axes, sees it; else why it is none, in the document's `unit`.
pub fn outline(x: &Exact, base: &Frame, unit: &str) -> Result<Outline, String> {
    let b = &x.brep;
    if b.faces().is_empty() { return Err("it holds no material".into()) }
    let (lo, hi) = b.bounds();
    let size = space::distance(lo, hi);
    // two directions are one where they part by no more than `LEVEL` over the whole part
    let slack = (LEVEL / size).max(1e-9);
    let length = |mm: f64| format!("{}{unit}",
        crate::expr::reading(crate::constraints::SpecKind::Length, mm / x.mm));
    let mut ways: Vec<Between> = Vec::new();
    let mut tried: Vec<V> = Vec::new();
    for f in 0..b.faces().len() {
        let Some((n, _)) = flat_normal(b, f) else { continue };
        if tried.iter().any(|&m| space::norm(space::cross(m, n)) <= slack) { continue }
        tried.push(n);
        ways.extend(between(b, toward_the_eye(n, base), slack, &length));
    }
    let mut best: Option<&Between> = None;
    for w in ways.iter().filter(|w| w.wrong.is_none()) {
        if best.is_none_or(|o| w.thickness < o.thickness * (1.0 - 1e-9)) { best = Some(w); }
    }
    let Some(way) = best else {
        // said of the pair a reader would call its flat faces: the largest
        let area = |w: &Between| w.seen.iter().chain(&w.unseen)
            .map(|&f| crate::brep::props::area(b, &b.faces()[f])).sum::<f64>();
        let mut most: Option<(f64, &Between)> = None;
        for w in &ways {
            let a = area(w);
            if most.is_none_or(|(m, _)| a > m * (1.0 + 1e-9)) { most = Some((a, w)); }
        }
        return Err(match most.and_then(|(_, w)| w.wrong.as_ref()) {
            Some((why, 1)) => why.clone(),
            Some((why, k)) => format!("{why} (and {} more like it)", crate::boundary::count(k - 1, "face")),
            None => "it has no two parallel flat faces".into(),
        });
    };
    lay_out(x, way, base)
}

// ---- the outline ----------------------------------------------------------------------------

fn lay_out(x: &Exact, way: &Between, base: &Frame) -> Result<Outline, String> {
    let b = &x.brep;
    let n = way.n;
    // drawn first as the eye sees it: up the part's own `z`, or for one seen from the top its `y`
    let up = if space::norm(space::cross(base.z, n)) > 1e-6 { base.z } else { base.y };
    let o = b.faces()[way.seen[0]].surface.frame().o;
    let mut frame = Frame::new(o, n, space::cross(up, n));
    let read = Reader { b, frame, mm: x.mm };
    let (lo, hi) = b.bounds();
    let tol = (1e-9 * space::distance(lo, hi)).max(0.1 * LEVEL) / x.mm;
    let mut fitted = 0.0f64;
    let mut paths = Vec::new();
    for l in loops(b, &way.seen)? {
        let segs = l.iter().map(|c| read.seg(c, &mut fitted)).collect::<Result<Vec<_>, _>>()?;
        paths.push(Path { segs: joined(segs, tol), closed: true });
    }
    // then turned so its least box square to an edge lies along the axes, its length along x
    let reach = |d: P| paths.iter().map(|p| p.reach(d))
        .fold([f64::INFINITY, f64::NEG_INFINITY], |o, r| [o[0].min(r[0]), o[1].max(r[1])]);
    let span = |d: P| { let r = reach(d); r[1] - r[0] };
    let quarter = |d: P| [-d[1], d[0]];
    let mut dirs: Vec<P> = vec![[1.0, 0.0]];
    for s in paths.iter().flat_map(|p| &p.segs).filter(|s| s.on == Along::Line) {
        let (d, l) = (sub(s.b, s.a), distance(s.a, s.b));
        let d = [d[0] / l, d[1] / l];
        if dirs.iter().all(|e| cross(*e, d).abs().min(dot(*e, d).abs()) > 1e-9) { dirs.push(d); }
    }
    let mut best = (f64::INFINITY, [1.0, 0.0]);
    for d in dirs {
        let area = span(d) * span(quarter(d));
        if area < best.0 * (1.0 - 1e-9) { best = (area, d); }
    }
    let mut u = best.1;
    if span(quarter(u)) > span(u) * (1.0 + 1e-9) { u = quarter(u); }
    if u[0] < -1e-9 || (u[0] <= 1e-9 && u[1] < 0.0) { u = [-u[0], -u[1]]; }
    let v = quarter(u);
    let (rx, ry) = (reach(u), reach(v));
    let by = |p: P, way: bool| if way { [dot(p, u), dot(p, v)] }
        else { [dot(p, u) - rx[0], dot(p, v) - ry[0]] };
    let (outer, inner): (Vec<Path>, Vec<Path>) =
        paths.iter().map(|p| p.moved(&by, false)).partition(|p| p.area() > 0.0);
    let corner: P = std::array::from_fn(|k| rx[0] * u[k] + ry[0] * v[k]);
    frame = Frame::new(frame.at([corner[0] * x.mm, corner[1] * x.mm, 0.0]), n, frame.dir([u[0], u[1], 0.0]));
    let size = [rx[1] - rx[0], ry[1] - ry[0], way.thickness / x.mm];
    Ok(Outline { frame, size, outer, inner, near: Vec::new(), far: Vec::new(), fitted })
}

impl Outline {
    /// Puts `marks`, curves on the faces of `x` whose outline this is, in millimetres of the world
    /// (`solid::on_face::marks`), on the flat face each lies on; and gives back the names of those
    /// on neither.
    fn mark(&mut self, x: &Exact, marks: Vec<(String, Curve, [f64; 2])>) -> Result<Vec<String>, String> {
        let frame = Frame { o: space::add(self.frame.o, space::scale(x.origin, x.mm)), ..self.frame };
        let read = Reader { b: &x.brep, frame, mm: x.mm };
        let deep = self.size[2] * x.mm;
        // how far off its face a mark may be read (`on_face`), against the part
        let slack = LEVEL.max(1e-6 * space::norm(self.size) * x.mm);
        let mut edge = Vec::new();
        for (name, curve, t) in marks {
            // (a curve in a face square to these, or in one of them: its ends and middles tell)
            let at = |level: f64| (0..=8).all(|k| {
                let p = curve.point(t[0] + (t[1] - t[0]) * k as f64 / 8.0);
                (frame.local(p)[2] - level).abs() <= slack
            });
            let onto = if at(0.0) { &mut self.near } else if at(-deep) { &mut self.far }
                else { edge.push(name); continue };
            let [a, b] = t.map(|t| curve.point(t));
            let closed = space::distance(a, b) <= slack && !matches!(curve, Curve::Line { .. });
            let (a, b) = (read.at(a), read.at(if closed { a } else { b }));
            let on = read.along(&curve, t, closed, &mut self.fitted)?;
            onto.push(Path { segs: vec![Seg { a, b, on }], closed });
        }
        Ok(edge)
    }
}

/// The boundary of `faces` together, as loops of edge uses with the material on their left: an
/// edge two of them share bounds nothing.  A loop is parted wherever it comes back to a vertex, so
/// a hole touching the outer contour at a point is a hole still.
fn loops<'a>(b: &'a Brep, faces: &[usize]) -> Result<Vec<Vec<&'a Coedge>>, String> {
    let uses: Vec<&Coedge> = faces.iter().flat_map(|&f| b.faces()[f].loops.iter().flatten())
        .filter(|c| !matches!(b.edges()[c.edge.index()].curve, EdgeCurve::Degenerate)).collect();
    let mut count: BTreeMap<_, usize> = BTreeMap::new();
    for c in &uses { *count.entry(c.edge).or_default() += 1; }
    let uses: Vec<&Coedge> = uses.into_iter().filter(|c| count[&c.edge] == 1).collect();
    let ends = |c: &Coedge| {
        let [a, z] = b.edges()[c.edge.index()].v;
        if c.reversed { (z, a) } else { (a, z) }
    };
    let mut leaving: BTreeMap<VertexId, Vec<usize>> = BTreeMap::new();
    for (i, c) in uses.iter().enumerate().rev() { leaving.entry(ends(c).0).or_default().push(i); }
    let mut used = vec![false; uses.len()];
    let mut out = Vec::new();
    for first in 0..uses.len() {
        if used[first] { continue }
        let mut walk: Vec<&Coedge> = Vec::new();
        let mut at = ends(uses[first]).0;
        loop {
            let next = leaving.get_mut(&at).and_then(Vec::pop)
                .ok_or("its flat face's boundary does not close")?;
            used[next] = true;
            walk.push(uses[next]);
            at = ends(uses[next]).1;
            if let Some(k) = walk.iter().position(|c| ends(c).0 == at) { out.push(walk.split_off(k)); }
            if walk.is_empty() { break }
        }
    }
    Ok(out)
}

/// What reads an edge of the seen face in the plane of `frame`, in the document's unit.
struct Reader<'a> {
    b: &'a Brep,
    frame: Frame,
    mm: f64,
}

impl Reader<'_> {
    fn at(&self, p: V) -> P {
        let l = self.frame.local(p);
        [l[0] / self.mm, l[1] / self.mm]
    }

    fn way(&self, d: V) -> P {
        let l = self.frame.dir_local(d);
        [l[0], l[1]]
    }

    fn seg(&self, c: &Coedge, fitted: &mut f64) -> Result<Seg, String> {
        let e = &self.b.edges()[c.edge.index()];
        let [a, b] = e.v.map(|v| self.at(self.b.vertices()[v.index()].p));
        let EdgeCurve::Curve(curve) = &e.curve else { unreachable!("a pole bounds no plane face") };
        let on = self.along(curve, e.t, e.closed(), fitted)?;
        let s = Seg { a, b, on };
        Ok(if c.reversed { s.reversed() } else { s })
    }

    /// `curve` over `t` in the plane, what it is, `closed` where it ends where it begins.
    fn along(&self, curve: &Curve, t: [f64; 2], closed: bool, fitted: &mut f64) -> Result<Along, String> {
        let turn = t[1] - t[0];
        Ok(match curve {
            Curve::Line { .. } => Along::Line,
            Curve::Circle(f, r) => {
                let ccw = cross(self.way(f.x), self.way(f.y)).signum();
                Along::Arc { centre: self.at(f.o), radius: r / self.mm, turn: ccw * whole(turn, closed) }
            }
            &Curve::Ellipse(ref f, ea, eb) => {
                // about its longer axis, counter-clockwise: `cos t p + sin t q`, `|p| ≥ |q|`
                let (mut p, mut q, mut from) = (self.way(f.x), self.way(f.y), t[0]);
                let (mut long, mut short) = (ea, eb);
                if eb > ea {
                    (p, q) = (q, [-p[0], -p[1]]);
                    (long, short) = (eb, ea);
                    from -= TAU / 4.0;
                }
                let ccw = cross(p, q).signum();
                let turn = ccw * whole(turn, closed);
                let centre = self.at(f.o);
                if long - short <= 1e-12 * long {
                    Along::Arc { centre, radius: long / self.mm, turn }
                } else {
                    let major = p.map(|x| x * long / self.mm);
                    Along::Ellipse { centre, major, ratio: short / long, from: ccw * from, turn }
                }
            }
            _ => {
                let (spline, miss) = match curve {
                    Curve::BSpline(s) => (s.segment(t), 0.0),
                    _ => crate::brep::step::fitted_spline(curve, t, "an outline's")
                        .map_err(|why| why.to_string())?,
                };
                *fitted = fitted.max(miss);
                let poles = spline.poles.iter().map(|&p| { let q = self.at(p); [q[0], q[1], 0.0] }).collect();
                Along::Spline(Box::new(spline.with_poles(poles)))
            }
        })
    }
}

/// A turn, a whole one exactly where its edge closes on itself.
fn whole(turn: f64, closed: bool) -> f64 {
    if closed { TAU.copysign(turn) } else { turn }
}

/// `a` and `b`, one after the other, as one piece, where they are one line or lie one way round
/// one circle or one ellipse, within `tol`.
fn one(a: &Seg, b: &Seg, tol: f64) -> Option<Seg> {
    let turns = |s: f64, t: f64| (s > 0.0 && t > 0.0) || (s < 0.0 && t < 0.0);
    let whole = |t: f64| if t.abs() > TAU - 1e-9 { TAU.copysign(t) } else { t };
    let on = match (&a.on, &b.on) {
        (Along::Line, Along::Line) => {
            let (p, q, d) = (sub(a.b, a.a), sub(b.b, b.a), sub(b.b, a.a));
            let off = cross(d, p).abs() / d[0].dhypot(d[1]);
            if !(dot(p, q) > 0.0 && off <= tol) { return None }
            Along::Line
        }
        (&Along::Arc { centre, radius, turn }, &Along::Arc { centre: c, radius: r, turn: t }) => {
            if !(turns(turn, t) && distance(centre, c) <= tol && (radius - r).abs() <= tol) { return None }
            Along::Arc { centre, radius, turn: whole(turn + t) }
        }
        (&Along::Ellipse { centre, major, ratio, from, turn },
         &Along::Ellipse { centre: c, major: m, ratio: r, turn: t, .. }) => {
            let long = major[0].dhypot(major[1]);
            let same = distance(major, m).min(distance(major, [-m[0], -m[1]])) <= tol
                && ((ratio - r) * long).abs() <= tol;
            if !(turns(turn, t) && distance(centre, c) <= tol && same) { return None }
            Along::Ellipse { centre, major, ratio, from, turn: whole(turn + t) }
        }
        _ => return None,
    };
    Some(Seg { a: a.a, b: b.b, on })
}

/// A closed loop's pieces with every one a neighbour split joined again.
fn joined(segs: Vec<Seg>, tol: f64) -> Vec<Seg> {
    let n = segs.len();
    // begun at a corner, where it has one, so no piece is left split at the loop's own start
    let start = (0..n).find(|&i| one(&segs[(i + n - 1) % n], &segs[i], tol).is_none()).unwrap_or(0);
    let mut out: Vec<Seg> = Vec::new();
    for i in 0..n {
        let s = &segs[(start + i) % n];
        match out.last().and_then(|l| one(l, s, tol)) {
            Some(both) => *out.last_mut().expect("a piece before it") = both,
            None => out.push(s.clone()),
        }
    }
    out
}

// ---- which outlines are one -----------------------------------------------------------------

/// Whether `a` laid on `b` is `b` (`false`), or is once turned over (`true`); `None` where they
/// are two parts.
fn laid(a: &Outline, b: &Outline) -> Option<bool> {
    [false, true].into_iter().find(|&over| carried(a, b, over))
}

/// The points of an outline a motion carrying it onto another carries onto the other's: its
/// corners, a whole circle's centre and a whole ellipse's ends, and those of what is marked on it.
fn points(o: &Outline) -> Vec<P> {
    let open = o.near.iter().chain(&o.far).filter(|p| !p.closed).flat_map(|p| p.segs.last())
        .map(|s| s.b);
    o.outer.iter().chain(&o.inner).chain(&o.near).chain(&o.far).flat_map(|p| &p.segs).flat_map(|s| match s.on {
        Along::Arc { centre, turn, .. } if turn.abs() >= TAU => vec![centre],
        Along::Ellipse { centre: c, major: m, turn, .. } if turn.abs() >= TAU =>
            vec![[c[0] + m[0], c[1] + m[1]], [c[0] - m[0], c[1] - m[1]]],
        _ => vec![s.a],
    }).chain(open).collect()
}

/// Whether some motion of the plane, turning it over where `over`, carries `a` onto `b`, within
/// the millionth of its length the cut list tells two boxes apart by.  Two marks of `a` as far
/// apart as any from its first are laid on each two of `b` that far apart in turn.
fn carried(a: &Outline, b: &Outline, over: bool) -> bool {
    let tol = 1e-6 * a.size[0];
    if (0..3).any(|k| (a.size[k] - b.size[k]).abs() > tol)
        || a.outer.len() != b.outer.len() || a.inner.len() != b.inner.len() { return false }
    // (turned over, what was marked on the one face is on the other)
    let marked = if over { [(&a.near, &b.far), (&a.far, &b.near)] } else { [(&a.near, &b.near), (&a.far, &b.far)] };
    if marked.iter().any(|(p, q)| p.len() != q.len()) { return false }
    let (ma, mb) = (points(a), points(b));
    if ma.len() != mb.len() { return false }
    let p0 = ma[0];
    let p1 = ma.iter().copied().fold(p0, |m, p| if distance(p, p0) > distance(m, p0) { p } else { m });
    let far = distance(p0, p1);
    let fits = |q0: P, turn: P| {
        // `turn` as a complex number, times the point about `p0` (its conjugate where turned over)
        let by = |p: P, way: bool| {
            let d = if way { p } else { sub(p, p0) };
            let d = if over { [d[0], -d[1]] } else { d };
            let r = [turn[0] * d[0] - turn[1] * d[1], turn[0] * d[1] + turn[1] * d[0]];
            if way { r } else { [r[0] + q0[0], r[1] + q0[1]] }
        };
        [(&a.outer, &b.outer), (&a.inner, &b.inner)].into_iter().all(|(from, onto)| {
            let mut left: Vec<&Path> = onto.iter().collect();
            from.iter().all(|p| {
                let m = p.moved(&by, over);
                let m = if over { m.reversed() } else { m };
                left.iter().position(|q| same_path(&m, q, tol)).map(|k| left.swap_remove(k)).is_some()
            })
        }) && marked.into_iter().all(|(from, onto)| {
            // (a mark is one drawn either way along it)
            let mut left: Vec<&Path> = onto.iter().collect();
            from.iter().all(|p| {
                let m = p.moved(&by, over);
                let back = m.reversed();
                left.iter().position(|q| m.closed == q.closed && (same_path(&m, q, tol) || same_path(&back, q, tol)))
                    .map(|k| left.swap_remove(k)).is_some()
            })
        })
    };
    if far <= tol { return mb.iter().any(|&q| fits(q, [1.0, 0.0])) }
    let d = sub(p1, p0);
    let d = if over { [d[0], -d[1]] } else { d };
    mb.iter().any(|&q0| mb.iter().any(|&q1| {
        if (distance(q0, q1) - far).abs() > 2.0 * tol { return false }
        // the unit complex number carrying `d` along `q1 − q0`
        let e = sub(q1, q0);
        let t = [dot(d, e), cross(d, e)];
        let l = t[0].dhypot(t[1]);
        fits(q0, [t[0] / l, t[1] / l])
    }))
}

/// Whether two closed paths are one, wherever each begins.
fn same_path(a: &Path, b: &Path, tol: f64) -> bool {
    let n = a.segs.len();
    n == b.segs.len() && (0..n).any(|k| (0..n).all(|i| same_seg(&a.segs[i], &b.segs[(i + k) % n], tol)))
}

fn same_seg(a: &Seg, b: &Seg, tol: f64) -> bool {
    let near = |p: P, q: P| distance(p, q) <= 4.0 * tol;
    let through = |at: &[f64]| near(a.a, b.a) && near(a.b, b.b) && at.iter().all(|&s| near(a.point(s), b.point(s)));
    match (&a.on, &b.on) {
        (Along::Line, Along::Line) => through(&[]),
        (Along::Arc { centre, radius, turn }, Along::Arc { centre: c, radius: r, turn: t }) =>
            if turn.abs() >= TAU && t.abs() >= TAU {
                near(*centre, *c) && (radius - r).abs() <= tol
            } else { through(&[0.5]) },
        (Along::Ellipse { centre, major, ratio, turn, .. },
         Along::Ellipse { centre: c, major: m, ratio: r, turn: t, .. }) =>
            if turn.abs() >= TAU && t.abs() >= TAU {
                near(*centre, *c) && (near(*major, *m) || near(*major, [-m[0], -m[1]]))
                    && ((ratio - r) * major[0].dhypot(major[1])).abs() <= tol
            } else { through(&[0.25, 0.5, 0.75]) },
        // (one curve written on other poles is not told to be one: two files, both right)
        (Along::Spline(s), Along::Spline(t)) => s.degree == t.degree && s.poles.len() == t.poles.len()
            && s.poles.iter().zip(&t.poles).all(|(p, q)| near([p[0], p[1]], [q[0], q[1]]))
            && through(&[0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875]),
        _ => false,
    }
}

// ---- the files ------------------------------------------------------------------------------

/// A name as a file's on any system: letters, digits, `_`, `-` and the dots of a path kept, a
/// copy's index after a dash (`post[1].body` is `post-1.body`), a device's name never.
fn stem(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_alphanumeric() || matches!(c, '_' | '-') || (c == '.' && !out.is_empty() && !out.ends_with('.')) {
            out.push(c);
        } else if c != ']' && c != '.' && !out.is_empty() && !out.ends_with('-') {
            out.push('-');
        }
    }
    let out = out.trim_end_matches(['.', '-']);
    let first = out.split('.').next().unwrap_or("").to_lowercase();
    let device = matches!(first.as_str(), "con" | "prn" | "aux" | "nul")
        || (first.len() == 4 && (first.starts_with("com") || first.starts_with("lpt"))
            && first.as_bytes()[3].is_ascii_digit());
    if out.is_empty() || device { format!("part-{out}").trim_end_matches('-').to_string() } else { out.to_string() }
}

/// Each part's file: its name in the cut list, or, where two would be one file (told apart by no
/// case, as some systems tell none), each by its first object's, and past that by a number.
fn name_files(parts: &mut [Flat]) {
    let fold = |s: &str| s.to_lowercase();
    let mut count: BTreeMap<String, usize> = BTreeMap::new();
    for p in parts.iter() { *count.entry(fold(&stem(&p.name))).or_default() += 1; }
    // those that keep their own first, so none of them gives way to another's object
    let mut taken: BTreeSet<String> = BTreeSet::new();
    for own in [true, false] {
        for p in parts.iter_mut() {
            let name = stem(&p.name);
            if (count[&fold(&name)] == 1) != own { continue }
            let name = if own { name } else { stem(&p.objects[0]) };
            let mut file = name.clone();
            let mut k = 2;
            while !taken.insert(fold(&file)) { file = format!("{name}-{k}"); k += 1; }
            p.file = file + ".dxf";
        }
    }
}

impl Flat {
    /// The part's file: its outer contours on one layer and its holes on another, and what is
    /// marked on each face on one of its own where anything is, in the document's unit.
    pub fn dxf(&self, sk: &Sketch) -> Result<String, String> {
        let layer = |name: &str, colour, paths: &[Path]| Layer { name: name.into(), colour, paths: paths.to_vec() };
        let o = &self.outline;
        let mut layers = vec![layer(OUTER, 7, &o.outer), layer(INNER, 1, &o.inner)];
        layers.extend([(MARKS, 5, &o.near), (MARKS_FAR, 3, &o.far)].into_iter()
            .filter(|(.., paths)| !paths.is_empty()).map(|(name, colour, paths)| layer(name, colour, paths)));
        crate::dxf::write(sk.units.name(), &layers)
    }
}

impl Refused {
    /// The refusal as a reader is told it.
    pub fn said(&self) -> String {
        let names: Vec<String> = self.objects.iter().map(|n| format!("`{n}`")).collect();
        let is = if names.len() == 1 { "is no flat part" } else { "are no flat parts" };
        format!("{} {is}: {}", crate::vocab::all_of(&names), self.why)
    }
}

/// **The flat parts as a reader is told them**: a heading, then a line a part — how many, what the
/// cut list calls it, its length, width and thickness, its file, and the objects that are it.
pub fn text(sk: &Sketch, cut: &Cut, dir: &str) -> Vec<String> {
    let count: usize = cut.parts.iter().map(|p| p.objects.len()).sum();
    let mut out = vec![format!("flat parts in {dir}: {}, {} (length × width × thickness, {})",
        crate::boundary::count(cut.parts.len(), "file"), crate::boundary::count(count, "object"),
        sk.units.name())];
    let fig = |v: f64| crate::expr::reading(crate::constraints::SpecKind::Length, v);
    for p in &cut.parts {
        let [l, w, t] = p.outline.size.map(fig);
        let turned = if p.turned.is_empty() { String::new() }
            else { format!("; turned over: {}", p.turned.join(", ")) };
        let near = if p.outline.fitted > 0.0 { "; a curve with no closed form is a spline within 1e-6 mm of it" }
            else { "" };
        // (its faces are flat only the long way through: a plate drilled in its edge, or a bar)
        let deep = if p.outline.size[2] > p.outline.size[1] * (1.0 + 1e-6) { "; thicker than it is wide" }
            else { "" };
        let marks = [(MARKS, &p.outline.near), (MARKS_FAR, &p.outline.far)].into_iter()
            .filter(|(_, m)| !m.is_empty())
            .map(|(layer, m)| format!("; {} on {layer}", crate::boundary::count(m.len(), "mark")))
            .collect::<String>();
        out.push(format!("  {} × {}: {l} × {w} × {t} — {} — {}{turned}{marks}{deep}{near}",
            p.objects.len(), p.name, p.file, p.objects.join(", ")));
    }
    out
}

/// **The flat parts as JSON**: per part its `name`, `count`, `length`, `width`, `thickness`,
/// `unit` and `objects`, as the cut list has them, with its `file`, those `turned` over and how
/// many `marks` are on the face seen and `marksFar` on the other; each part `refused`, its
/// `objects` and `why`; and why each mark `unwritten` is.
pub fn json(sk: &Sketch, cut: &Cut) -> Json {
    let names = |v: &[String]| Json::Arr(v.iter().map(|o| o.as_str().into()).collect());
    object([
        ("parts", Json::Arr(cut.parts.iter().map(|p| object([
            ("name", p.name.as_str().into()),
            ("count", Json::Int(p.objects.len() as i64)),
            ("length", Json::Num(p.outline.size[0])),
            ("width", Json::Num(p.outline.size[1])),
            ("thickness", Json::Num(p.outline.size[2])),
            ("unit", sk.units.name().into()),
            ("file", p.file.as_str().into()),
            ("objects", names(&p.objects)),
            ("turned", names(&p.turned)),
            ("marks", Json::Int(p.outline.near.len() as i64)),
            ("marksFar", Json::Int(p.outline.far.len() as i64)),
        ])).collect())),
        ("refused", Json::Arr(cut.refused.iter().map(|r| object([
            ("name", r.name.as_str().into()),
            ("objects", names(&r.objects)),
            ("why", r.why.as_str().into()),
        ])).collect())),
        ("unwritten", names(&cut.unwritten)),
    ])
}
