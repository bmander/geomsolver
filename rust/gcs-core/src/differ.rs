//! **What differs between two models** (#1056, `solventc --diff old.step new.step`): the bodies
//! moved, reshaped and renamed, the missing and the extra, by name and by place.  The files are
//! read as assemblies (`cad_kernel::step_read::assembly`), so a part used twice is two bodies, and
//! a file of one solid is one.
//!
//! Two bodies are **the same where they stand** when they are one set of points, told by their
//! volumes, their centres of mass, and each one's vertices and edges' middles lying on the other's
//! boundary: never by their faces' order or their seams, which another writer splits elsewhere.
//! One is **the other moved** when some rigid motion makes them the same, a reflection being none:
//! the motion is found from the points themselves, and is the one that turns it least, so a body
//! that is its own image under a turn is never said to have been turned by it.  Everything is in
//! millimetres and held to `WITHIN`.

use std::collections::{BTreeMap, BTreeSet};

use crate::brep::geom::Rigid;
use crate::brep::query::{Located, Place};
use crate::brep::step_read::{Assembly, Refusal};
use crate::brep::{props, step_read};
use crate::constraints::SpecKind;
use crate::json::{object, Json};
use crate::linalg::{sym_eigen, Mat};
use crate::space::{add, cross, dot, norm, normalised, scale, sub};

type V = [f64; 3];

/// How far apart two bodies' boundaries may stand and be one (mm): a micron, over what any file's
/// curves are fitted to and under anything a drawing says.
const WITHIN: f64 = 1e-3;

/// How near two principal moments are to be one, as a fraction of the largest.
const ROUND: f64 = 1e-6;

/// A body of one of the two models: its name there, its centre of mass and its volume.
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub name: String,
    pub at: V,
    pub volume: f64,
}

/// A body in both models, not the same in both: as it was, and as it is.
#[derive(Clone, Debug, PartialEq)]
pub struct Pair {
    pub was: Body,
    pub is: Body,
}

/// What two models differ by.  Bodies are paired by name first and place second: `renamed` stand
/// where they stood under another name, `moved` keep their name and shape (with the angle turned,
/// in degrees), `reshaped` keep their name only.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Difference {
    pub same: usize,
    pub moved: Vec<(Pair, f64)>,
    pub reshaped: Vec<Pair>,
    pub renamed: Vec<Pair>,
    pub missing: Vec<Body>,
    pub extra: Vec<Body>,
}

impl Difference {
    /// Whether nothing differs, names included.
    pub fn none(&self) -> bool {
        self.moved.is_empty() && self.reshaped.is_empty() && self.renamed.is_empty()
            && self.missing.is_empty() && self.extra.is_empty()
    }
}

/// A part as a diff reads it, in its own coordinates.
struct Part<'a> {
    solid: Located<'a>,
    /// Its vertices, then its edges' middles.
    points: Vec<V>,
    vertices: usize,
    volume: f64,
    centre: V,
    /// How far its points stand from its centre.
    reach: f64,
    /// How far its centre may be off for its boundary's being `WITHIN` off.
    slack: f64,
    /// The one axis it could be a body of revolution about: its two other principal moments equal.
    axis: Option<V>,
}

impl<'a> Part<'a> {
    fn new(b: &'a crate::brep::topo::Brep) -> Part<'a> {
        let mut points: Vec<V> = b.vertices().iter().map(|v| v.p).collect();
        let vertices = points.len();
        points.extend(b.edges().iter().map(|e| e.point(0.5 * (e.t[0] + e.t[1]), b.vertices())));
        let (lo, hi) = b.bounds();
        let mid = scale(add(lo, hi), 0.5);
        let h = b.size().max(WITHIN);
        let m = props::moments(b, mid, h, [true; 10]);
        let t: V = std::array::from_fn(|k| m[k + 1] / m[0]);
        let centre = add(mid, scale(t, h));
        let area: f64 = b.faces().iter().map(|f| props::area(b, f)).sum();
        // the second moments about its centre, over the volume, in h²
        let mut second = Mat::zeros(3, 3);
        for (k, (i, j)) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)].into_iter().enumerate() {
            let v = m[k + 4] / m[0] - t[i] * t[j];
            second.set(i, j, v);
            second.set(j, i, v);
        }
        let (e, axes) = sym_eigen(&second);
        let alike = |a: f64, b: f64| (a - b).abs() <= ROUND * e[2];
        let lone = match (alike(e[0], e[1]), alike(e[1], e[2])) {
            (true, false) => Some(2),
            (false, true) => Some(0),
            _ => None,
        };
        let axis = lone.map(|k| std::array::from_fn(|i| axes.at(i, k)));
        let reach = points.iter().map(|&p| norm(sub(p, centre))).fold(0., f64::max);
        let slack = WITHIN * (1. + area * h / m[0].abs());
        Part { solid: Located::new(b, WITHIN), points, vertices, volume: m[0], centre, reach, slack, axis }
    }

    /// How far its volume may be off for its boundary's being `WITHIN` off.
    fn bulk(&self) -> f64 { self.slack * self.volume.abs() / self.reach.max(WITHIN) }

    fn holds(&self, p: V) -> bool { self.solid.solid_place(p) == Place::On }
}

/// A body of a model: its part, and the motion standing it.
struct Stood {
    part: usize,
    motion: Rigid,
    body: Body,
}

struct Model<'a> {
    parts: Vec<Part<'a>>,
    bodies: Vec<Stood>,
}

impl<'a> Model<'a> {
    fn new(a: &'a Assembly) -> Model<'a> {
        let parts = crate::par::indices(a.parts.len(), |k| Part::new(&a.parts[k].brep));
        let bodies = a.components.iter().map(|c| {
            let p = &parts[c.part];
            Stood { part: c.part, motion: c.motion,
                    body: Body { name: c.name.clone(), at: c.motion.point(p.centre), volume: p.volume } }
        }).collect();
        Model { parts, bodies }
    }
}

/// Whether `b` is `a` moved by `m`, both in their parts' own coordinates.
fn superposed(a: &Part, b: &Part, m: &Rigid) -> bool {
    let back = m.inverse();
    (a.volume - b.volume).abs() <= a.bulk().min(b.bulk())
        && norm(sub(m.point(a.centre), b.centre)) <= a.slack.max(b.slack)
        && a.points.iter().all(|&p| b.holds(m.point(p)))
        && b.points.iter().all(|&p| a.holds(back.point(p)))
}

/// The angle `m` turns by, in degrees.
fn turned(m: &Rigid) -> f64 {
    let r = &m.r;
    let s = norm([r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]]);
    crate::fmath::atan2(s, r[0][0] + r[1][1] + r[2][2] - 1.).to_degrees()
}

/// The frame of `x` and, square to it, as much of `y` as is, as a turn's rows; none where `y` lies
/// along `x`.
fn squared(x: V, y: V) -> Option<[V; 3]> {
    let x = normalised(x)?;
    let off = sub(y, scale(x, dot(x, y)));
    if norm(off) <= 1e-3 * norm(y) { return None }
    let y = normalised(off)?;
    Some([x, y, cross(x, y)])
}

/// The motion taking the point `p` to `q` and the frame `f` onto `g`.
fn onto(p: V, f: &[V; 3], q: V, g: &[V; 3]) -> Rigid {
    let mut m = Rigid { r: std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| g[k][i] * f[k][j]).sum())), t: [0.; 3] };
    m.t = sub(q, m.point(p));
    m
}

/// Every motion that could take `a` onto `b` by where their vertices stand: two of `a`'s not in
/// line with its centre, taken onto each two of `b`'s as far from the centre and from one another.
fn by_vertices(a: &Part, b: &Part) -> Vec<Rigid> {
    let of = |p: &Part| -> Vec<V> { p.points[..p.vertices].iter().map(|&v| sub(v, p.centre)).collect() };
    let (va, vb) = (of(a), of(b));
    let near = a.slack.max(b.slack) + WITHIN;
    let at = |r: f64| -> Vec<V> { vb.iter().copied().filter(|v| (norm(*v) - r).abs() <= near).collect() };
    // the two whose distances the fewest of `b`'s share
    let mut rare: Vec<(usize, usize)> = va.iter().enumerate().map(|(k, v)| (at(norm(*v)).len(), k)).collect();
    rare.sort();
    for (n, &(_, i)) in rare.iter().enumerate() {
        for &(_, j) in &rare[n + 1..] {
            let Some(f) = squared(va[i], va[j]) else { continue };
            let apart = norm(sub(va[i], va[j]));
            let seconds = at(norm(va[j]));
            return at(norm(va[i])).into_iter().flat_map(|p| seconds.iter().map(move |&q| (p, q)))
                .filter(|&(p, q)| (norm(sub(p, q)) - apart).abs() <= 2. * near)
                .filter_map(|(p, q)| Some(onto(a.centre, &f, b.centre, &squared(p, q)?))).collect();
        }
    }
    Vec::new()
}

/// The least turns taking the axis `x` through `p` onto the axis `y` through `q`, either way about:
/// for bodies of revolution, whose turn about their own axis is no turn.
fn by_axes(p: V, x: V, q: V, y: V) -> Vec<Rigid> {
    let mut out = Vec::new();
    for y in [y, scale(y, -1.)] {
        let k = cross(x, y);
        let m = match normalised(k) {
            Some(about) if norm(k) > 1e-12 => Rigid::turn([0.; 3], about, crate::fmath::atan2(norm(k), dot(x, y))),
            _ if dot(x, y) > 0. => Rigid::identity(),
            _ => {
                let side = if x[0].abs() < 0.9 { [1., 0., 0.] } else { [0., 1., 0.] };
                let Some(about) = normalised(cross(x, side)) else { continue };
                Rigid::turn([0.; 3], about, std::f64::consts::PI)
            }
        };
        out.push(Rigid { t: sub(q, m.point(p)), ..m });
    }
    out
}

/// The two models, and what has been asked of their parts.
struct Two<'a> {
    old: Model<'a>,
    new: Model<'a>,
    /// Whether an old part is a new one as drawn, neither moved.
    alike: BTreeMap<(usize, usize), bool>,
}

impl Two<'_> {
    fn alike(&mut self, a: usize, b: usize) -> bool {
        let (old, new) = (&self.old, &self.new);
        *self.alike.entry((a, b)).or_insert_with(|| superposed(&old.parts[a], &new.parts[b], &Rigid::identity()))
    }

    /// Whether old body `i` and new body `j` are the same where they stand.
    fn same(&mut self, i: usize, j: usize) -> bool {
        let (a, b) = (&self.old.bodies[i], &self.new.bodies[j]);
        let (pa, pb) = (&self.old.parts[a.part], &self.new.parts[b.part]);
        if norm(sub(a.body.at, b.body.at)) > pa.slack.max(pb.slack) { return false }
        let m = a.motion.then(&b.motion.inverse());
        let still = (0..3).all(|k| {
            let p = add(pa.centre, scale([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]][k], pa.reach));
            norm(sub(m.point(p), p)) <= WITHIN
        });
        if still && self.alike(a.part, b.part) { return true }
        superposed(&self.old.parts[self.old.bodies[i].part], &self.new.parts[self.new.bodies[j].part], &m)
    }

    /// The angle old body `i` was turned by to be new body `j`, the least of the motions making
    /// them the same; none where no motion does.
    fn moved(&mut self, i: usize, j: usize) -> Option<f64> {
        let (a, b) = (&self.old.bodies[i], &self.new.bodies[j]);
        let (pa, pb) = (&self.old.parts[a.part], &self.new.parts[b.part]);
        if (pa.volume - pb.volume).abs() > pa.bulk().min(pb.bulk()) { return None }
        // a motion between the parts, and the turn it is of the body as it stands
        let turn = |m: &Rigid| turned(&a.motion.inverse().then(m).then(&b.motion));
        let slid = { let m = a.motion.then(&b.motion.inverse()); Rigid { t: add(m.t, sub(pb.centre, m.point(pa.centre))), ..m } };
        let mut tried = vec![(0., slid)];
        tried.extend(by_vertices(pa, pb).into_iter().map(|m| (turn(&m), m)));
        if let (Some(x), Some(y)) = (pa.axis, pb.axis) {
            // read as the bodies stand, where the turn is the least, and taken back to their parts
            let stood = by_axes(a.body.at, a.motion.vector(x), b.body.at, b.motion.vector(y));
            tried.extend(stood.into_iter().map(|m| (turned(&m), a.motion.then(&m).then(&b.motion.inverse()))));
        }
        tried.push((turn(&Rigid::identity()), Rigid::identity()));
        tried.sort_by(|x, y| x.0.total_cmp(&y.0));
        tried.iter().find(|(_, m)| superposed(pa, pb, m)).map(|t| t.0)
    }

    fn pair(&self, i: usize, j: usize) -> Pair {
        Pair { was: self.old.bodies[i].body.clone(), is: self.new.bodies[j].body.clone() }
    }
}

/// What `new` differs from `old` by.
pub fn compared(old: &Assembly, new: &Assembly) -> Difference {
    let mut two = Two { old: Model::new(old), new: Model::new(new), alike: BTreeMap::new() };
    let mut out = Difference::default();
    let mut left: BTreeSet<usize> = (0..two.old.bodies.len()).collect();
    let mut right: BTreeSet<usize> = (0..two.new.bodies.len()).collect();
    let named = |m: &Model, of: &BTreeSet<usize>| {
        let mut by: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for &k in of { by.entry(m.bodies[k].body.name.clone()).or_default().push(k); }
        by
    };
    // the same name in the same place
    let by = named(&two.new, &right);
    for i in left.clone() {
        let Some(js) = by.get(&two.old.bodies[i].body.name) else { continue };
        if let Some(&j) = js.iter().find(|j| right.contains(j) && two.same(i, **j)) {
            left.remove(&i); right.remove(&j);
            out.same += 1;
        }
    }
    // the same place under names the other model has not
    let (olds, news) = (named(&two.old, &left), named(&two.new, &right));
    let place = |two: &mut Two, left: &mut BTreeSet<usize>, right: &mut BTreeSet<usize>, out: &mut Difference, fresh: bool| {
        for i in left.clone() {
            if fresh && news.contains_key(&two.old.bodies[i].body.name) { continue }
            let to = right.iter().copied().find(|&j| !(fresh && olds.contains_key(&two.new.bodies[j].body.name)) && two.same(i, j));
            if let Some(j) = to {
                left.remove(&i); right.remove(&j);
                out.renamed.push(two.pair(i, j));
            }
        }
    };
    place(&mut two, &mut left, &mut right, &mut out, true);
    // the same name elsewhere, the nearest of its shape first
    let by = named(&two.new, &right);
    for reshaped in [false, true] {
        for i in left.clone() {
            let Some(js) = by.get(&two.old.bodies[i].body.name) else { continue };
            let from = two.old.bodies[i].body.at;
            let mut js: Vec<usize> = js.iter().copied().filter(|j| right.contains(j)).collect();
            js.sort_by(|&x, &y| norm(sub(two.new.bodies[x].body.at, from)).total_cmp(&norm(sub(two.new.bodies[y].body.at, from))));
            let found = if reshaped { js.first().map(|&j| (j, None)) }
                else { js.iter().find_map(|&j| two.moved(i, j).map(|t| (j, Some(t)))) };
            let Some((j, turn)) = found else { continue };
            left.remove(&i); right.remove(&j);
            let pair = two.pair(i, j);
            match turn { Some(t) => out.moved.push((pair, t)), None => out.reshaped.push(pair) }
        }
    }
    // whatever still stands where another stood
    place(&mut two, &mut left, &mut right, &mut out, false);
    out.missing = left.iter().map(|&i| two.old.bodies[i].body.clone()).collect();
    out.extra = right.iter().map(|&j| two.new.bodies[j].body.clone()).collect();
    out
}

/// A STEP file's text as the assembly a diff reads.
pub fn read(text: &str) -> Result<Assembly, Refusal> { step_read::assembly(text) }

fn length(v: f64) -> String { crate::expr::reading(SpecKind::Length, if v.abs() < 0.5 * WITHIN { 0. } else { v }) }
fn point(p: V) -> String { format!("({}, {}, {})", length(p[0]), length(p[1]), length(p[2])) }
fn volume(v: f64) -> String { crate::expr::reading(SpecKind::Scalar, v) }

/// **The difference in lines**, its first how many of each, then a line for each body; every length
/// in millimetres.  What each file holds beside its solids was not compared, and is said.
pub fn text(d: &Difference, old: &Assembly, new: &Assembly) -> Vec<String> {
    let mut out = vec![if d.none() { format!("no difference: {} the same", if d.same == 1 { "1 body".into() } else { format!("{} bodies", d.same) }) } else {
        let mut said = vec![format!("{} the same", d.same)];
        for (n, what) in [(d.moved.len(), "moved"), (d.reshaped.len(), "reshaped"), (d.renamed.len(), "renamed"),
                          (d.missing.len(), "missing"), (d.extra.len(), "extra")] {
            if n > 0 { said.push(format!("{n} {what}")); }
        }
        format!("bodies: {} (mm)", said.join(", "))
    }];
    for (p, turn) in &d.moved {
        let by = sub(p.is.at, p.was.at);
        let mut how = Vec::new();
        if norm(by) > WITHIN { how.push(format!("by {}", point(by))); }
        // the turn a micron at the body's reach would not show is no turn: what is left is said
        if *turn > 1e-6 || how.is_empty() { how.push(format!("turned {}°", crate::expr::reading(SpecKind::Scalar, *turn))); }
        out.push(format!("  moved {}: {}", p.was.name, how.join(", ")));
    }
    for p in &d.reshaped {
        let by = sub(p.is.at, p.was.at);
        let to = if norm(by) > WITHIN { format!(", its centre moved by {}", point(by)) } else { String::new() };
        out.push(format!("  reshaped {}: volume {} mm³, was {}{to}", p.was.name, volume(p.is.volume), volume(p.was.volume)));
    }
    for p in &d.renamed { out.push(format!("  renamed {}: now {}, at {}", p.was.name, p.is.name, point(p.is.at))); }
    for (what, bodies) in [("missing", &d.missing), ("extra", &d.extra)] {
        for b in bodies { out.push(format!("  {what} {}: at {}, volume {} mm³", b.name, point(b.at), volume(b.volume))); }
    }
    for (which, a) in [("old", old), ("new", new)] {
        for b in &a.beside { out.push(format!("  not compared: the {which} file's #{} ({}), {}", b.entity, b.kind, b.what)); }
    }
    out
}

/// **The difference as JSON**: how many are the same, and each list of `text`'s, a body its `name`,
/// its centre of mass `at` and its `volume`; `beside`, what each file holds that was not compared.
pub fn json(d: &Difference, old: &Assembly, new: &Assembly) -> Json {
    let body = |b: &Body| object([("name", b.name.as_str().into()), ("at", Json::Arr(b.at.iter().map(|&x| Json::Num(x)).collect())),
                                  ("volume", Json::Num(b.volume))]);
    let beside = |a: &Assembly| Json::Arr(a.beside.iter().map(|b| object([
        ("entity", Json::Int(b.entity as i64)), ("kind", b.kind.as_str().into()), ("what", b.what.into()),
    ])).collect());
    let bodies = |of: &[Body]| Json::Arr(of.iter().map(body).collect());
    let pairs = |of: &[Pair]| Json::Arr(of.iter().map(|p| object([("was", body(&p.was)), ("is", body(&p.is))])).collect());
    object([
        ("unit", "mm".into()),
        ("same", Json::Int(d.same as i64)),
        ("moved", Json::Arr(d.moved.iter().map(|(p, turn)| object([
            ("was", body(&p.was)), ("is", body(&p.is)), ("turned", Json::Num(*turn)),
        ])).collect())),
        ("reshaped", pairs(&d.reshaped)),
        ("renamed", pairs(&d.renamed)),
        ("missing", bodies(&d.missing)),
        ("extra", bodies(&d.extra)),
        ("beside", object([("old", beside(old)), ("new", beside(new))])),
    ])
}
