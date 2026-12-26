//! **A given body's faces, each by what it is** (#993 stage 3): a file's faces have no names, so a
//! reader is told what each *is* — its surface and the numbers that place it, how much of it there
//! is, a point well inside it and what it meets — which is what a condition choosing it is
//! written from.  Never the file's own number or order: another kernel's file of the same solid
//! numbers its faces otherwise, and reports the same.
use crate::fmath::Det;
use crate::constraints::SpecKind;
use crate::json::{object, Json};
use crate::model::{EntKind, Sketch};
use crate::brep::geom::Surface;
use crate::brep::topo::Brep;
use std::collections::{BTreeMap, BTreeSet};

type V = [f64; 3];

/// One face, its lengths in the document's unit and its points the world's.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceRead {
    /// What its surface is: `plane`, `cylinder`, `cone`, `sphere`, `torus`, or another kind's word.
    pub surface: &'static str,
    /// The surface's numbers, each by its name: a radius, a length.
    pub sizes: Vec<(&'static str, f64)>,
    /// Which way it runs: a plane's outward normal, a cone's axis from its apex into it, any other
    /// axis said one way round whichever way the file runs it.
    pub along: Option<V>,
    /// Where it stands: a sphere's or a torus's centre, a cone's apex, and of an axis or a plane
    /// the point nearest the world's origin — none of them the file's choice of an origin.
    pub at: Option<V>,
    /// Whether the material is outside it (a bore, a pocket's round), where that can be asked.
    pub hollow: Option<bool>,
    pub area: f64,
    /// Its area's middle, which may be off it (a bore's is on its axis).
    pub about: V,
    /// A point of it, well inside its edges: any one, and another file of the solid may give another.
    pub through: Option<V>,
    /// The faces it meets along an edge, counted by their surfaces.
    pub beside: BTreeMap<&'static str, usize>,
}

/// What a reader calls a surface.
fn word(s: &Surface) -> &'static str {
    match s.kind() {
        "bspline" => "spline surface",
        "affine" => "stretched surface",
        "offset" => "offset surface",
        "tube" => "pipe",
        kind => kind,
    }
}

/// `v` with each part a rounding error of nothing made nothing, and no `-0`.
fn clean(v: V, size: f64) -> V {
    v.map(|x| if x.abs() <= 1e-9 * size { 0.0 } else { x })
}

/// `d` run the one way an axis is said: its last part that is not nothing positive (up, then away,
/// then right).
fn one_way(d: V) -> V {
    let d = clean(d, 1.0);
    match d.iter().rev().find(|x| **x != 0.0) {
        Some(x) if *x < 0.0 => clean(d.map(|x| -x), 1.0),
        _ => d,
    }
}

fn dot(a: V, b: V) -> f64 { (0..3).map(|k| a[k] * b[k]).sum() }

/// Each of the faces `given` of `b`, by what it is.
/// `mm` of its millimetres make a unit and it stands about `origin`.
fn read(b: &Brep, mm: f64, origin: V, given: &[usize]) -> Vec<FaceRead> {
    let size = b.size() / mm;
    let world = |p: V| -> V { std::array::from_fn(|k| origin[k] + p[k] / mm) };
    let points = crate::brep::query::face_points(b, given).unwrap_or_else(|_| vec![None; given.len()]);
    // its area and its area's middle, about the body's own, exactly (`props::face_moments`)
    let (lo, hi) = b.bounds();
    let mid: V = std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0);
    let weighed = crate::par::indices(given.len(), |k| {
        let first: [bool; 10] = std::array::from_fn(|i| i < 4);
        let m = crate::brep::props::face_moments(b, &b.faces()[given[k]], mid, b.size(), first);
        (m[0] / (mm * mm), std::array::from_fn(|i| mid[i] + b.size() * m[i + 1] / m[0]))
    });
    given.iter().zip(points).zip(weighed).map(|((&fi, through), (area, about))| {
        let face = &b.faces()[fi];
        // the foot of the world's origin on the line through `o` along `d`
        let foot = |o: V, d: V| { let (o, t) = (world(o), dot(world(o), d)); std::array::from_fn(|k| o[k] - t * d[k]) };
        let mut hollow = Some(face.reversed);
        let (sizes, along, at): (Vec<(&'static str, f64)>, Option<V>, Option<V>) = match &face.surface {
            Surface::Plane(f) => {
                hollow = None;
                let n = f.z.map(|x| if face.reversed { -x } else { x });
                let d = dot(world(f.o), n);
                (vec![], Some(clean(n, 1.0)), Some(n.map(|x| d * x)))
            }
            Surface::Cylinder(f, r) => (vec![("radius", r / mm)], Some(one_way(f.z)), Some(foot(f.o, f.z))),
            Surface::Cone(f, r, a) => {
                // from the apex toward the nappe the face is on, read at a point of it
                let apex: V = std::array::from_fn(|k| f.o[k] - r / a.dtan() * f.z[k]);
                let ahead = through.map_or(a.signum(), |p| dot(std::array::from_fn(|k| p[k] - apex[k]), f.z));
                (vec![("half angle", a.abs().to_degrees())],
                 Some(clean(if ahead < 0.0 { f.z.map(|x| -x) } else { f.z }, 1.0)), Some(world(apex)))
            }
            Surface::Sphere(f, r) => (vec![("radius", r / mm)], None, Some(world(f.o))),
            Surface::Torus(f, big, r) => (vec![("ring radius", big / mm), ("radius", r.abs() / mm)],
                                          Some(one_way(f.z)), Some(world(f.o))),
            Surface::Extrusion(f, _) => { hollow = None; (vec![], Some(one_way(f.z)), None) }
            Surface::Revolution(f, _) => { hollow = None; (vec![], Some(one_way(f.z)), Some(foot(f.o, f.z))) }
            _ => { hollow = None; (vec![], None, None) }
        };
        let mut met: BTreeSet<usize> = BTreeSet::new();
        for c in face.loops.iter().flatten() {
            met.extend(b.edge_uses(c.edge).iter().map(|u| u.face.index()).filter(|&g| g != fi));
        }
        let mut beside: BTreeMap<&'static str, usize> = BTreeMap::new();
        for g in met { *beside.entry(word(&b.faces()[g].surface)).or_default() += 1; }
        FaceRead { surface: word(&face.surface), sizes, along, at: at.map(|p| clean(p, 1.0 + size)), hollow, area, about: clean(world(about), 1.0 + size),
                   through: through.map(|p| clean(world(p), 1.0 + size)), beside }
    }).collect()
}

/// **The faces a file gave of each solid `asked` takes a name of** (#993 stage 3), by the name the
/// document calls the solid: the given body's own, or what is left of them in a body made of one.
/// In an order that is theirs — by surface, then size, then place — and no file's.  A solid with
/// no such face, or none built, is not listed (`solids_refused_where` says why of the last).
pub fn given_faces(sk: &Sketch, map: &crate::program::SourceMap, asked: &dyn Fn(&str) -> bool)
    -> Vec<(String, Vec<FaceRead>)> {
    let mut out = Vec::new();
    for (&e, names) in &map.names {
        if e.kind != EntKind::Solid { continue; }
        let Some(n) = names.iter().find(|n| super::asked_by(n, asked)) else { continue };
        let Ok(x) = sk.exact_solid(e.i()) else { continue };
        let b = &x.brep;
        let given: Vec<usize> = (0..b.faces().len())
            .filter(|&f| b.faces()[f].name.face.rsplit('.').next()
                .is_some_and(|last| last.starts_with(crate::model::GIVEN_FACE))).collect();
        if given.is_empty() { continue; }
        let mut faces = read(b, x.mm, x.origin, &given);
        // by what is said of it, so two faces a hair apart stand as their text does
        faces.sort_by_cached_key(|f| (f.surface, f.sizes.iter().map(|s| Key(s.1)).collect::<Vec<_>>(),
            f.at.into_iter().chain(f.along).chain([f.about]).flatten().map(Key).collect::<Vec<_>>()));
        out.push((crate::program::public_path(n), faces));
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// A number ordered as it is read, to the digits a reader is shown.
struct Key(f64);
impl Key { fn read(&self) -> f64 { number(self.0).parse().unwrap_or(self.0) } }
impl PartialEq for Key { fn eq(&self, o: &Key) -> bool { self.cmp(o).is_eq() } }
impl Eq for Key {}
impl PartialOrd for Key { fn partial_cmp(&self, o: &Key) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Key { fn cmp(&self, o: &Key) -> std::cmp::Ordering { self.read().total_cmp(&o.read()) } }

fn number(v: f64) -> String { crate::expr::reading(SpecKind::Scalar, v) }
fn triple(p: V) -> String { format!("({}, {}, {})", number(p[0]), number(p[1]), number(p[2])) }

/// One face in a line: `cylinder, radius 6, axis (0, 0, 1) through (20, 15, 0), hollow; area
/// 753.982 about (20, 15, 10); at (26, 15, 10); beside 2 planes`.
pub fn face_text(f: &FaceRead) -> String {
    let mut s = f.surface.to_string();
    for (name, v) in &f.sizes {
        s += &format!(", {name} {}{}", number(*v), if *name == "half angle" { "°" } else { "" });
    }
    match (f.surface, f.along, f.at) {
        ("plane", Some(n), Some(p)) => s += &format!(", facing {} through {}", triple(n), triple(p)),
        ("cone", Some(d), Some(p)) => s += &format!(", opening {} from {}", triple(d), triple(p)),
        ("torus", Some(d), Some(p)) => s += &format!(", axis {}, centre {}", triple(d), triple(p)),
        (_, Some(d), Some(p)) => s += &format!(", axis {} through {}", triple(d), triple(p)),
        (_, Some(d), None) => s += &format!(", along {}", triple(d)),
        (_, None, Some(p)) => s += &format!(", centre {}", triple(p)),
        _ => {}
    }
    if f.hollow == Some(true) { s += ", hollow"; }
    s += &format!("; area {} about {}", number(f.area), triple(f.about));
    if let Some(p) = f.through { s += &format!("; at {}", triple(p)); }
    if !f.beside.is_empty() {
        let said: Vec<String> = f.beside.iter()
            .map(|(k, n)| format!("{n} {k}{}", if *n == 1 { "" } else if k.ends_with('s') { "es" } else { "s" })).collect();
        s += &format!("; beside {}", said.join(", "));
    }
    s
}

pub fn given_faces_json(of: &[(String, Vec<FaceRead>)]) -> Json {
    let point = |p: V| Json::Arr(p.iter().map(|x| Json::Num(*x)).collect());
    Json::Obj(of.iter().map(|(n, faces)| (n.clone(), Json::Arr(faces.iter().map(|f| {
        let mut o = object([("surface", Json::Str(f.surface.into())), ("area", Json::Num(f.area)),
            ("about", point(f.about)),
            ("beside", Json::Obj(f.beside.iter().map(|(k, n)| (k.to_string(), Json::Num(*n as f64))).collect()))]);
        for (name, v) in &f.sizes { o.set(&name.replace(' ', "_"), Json::Num(*v)); }
        for (name, p) in [("along", f.along), ("place", f.at), ("at", f.through)] {
            if let Some(p) = p { o.set(name, point(p)); }
        }
        if let Some(h) = f.hollow { o.set("hollow", Json::Bool(h)); }
        o
    }).collect()))).collect())
}
