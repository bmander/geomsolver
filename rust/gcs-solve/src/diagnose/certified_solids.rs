//! **A claim between two solids, proved** (spec §9.8 [0.349], #61): how much nearer the two may
//! come than was measured, at the pose the drawing's equations hold at exactly.
//!
//! `clear` and `fits` ask a distance between two boundaries, and a containment that their faces do
//! not meet.  What is measured is out by three things, and each is bounded here:
//!
//! * **the mesh**: how far a point of either solid's exact faces stands from the triangles measured
//!   (`facets::strays`), and the triangles' own gap, in intervals (`apart::gap`);
//! * **the pose**: every number a face is made of stands in the box `certified` proves the solution
//!   in, and `Body::moves` carries those boxes to the faces;
//! * **the build**: how far the kernel's faces stand off the surfaces the drawing gives them, read at
//!   the mesh's points.
//!
//! **The pose carried to a face.**  A solid of extrusions and turns, cut and united, is bounded by
//! pieces of its primitives' sides and caps (`Sheet`).  Let every number run straight from where it is
//! drawn to where it is proved to be, and each side carry its points along: a line's by its two ends,
//! a round's by its centre and radius, lifted by the plane or turned about the axis they are drawn by
//! (`Sheet::by`, the most any of them moves).  A point of a face is carried so until it meets the
//! face's edge, and then runs along with the edge; at the edge's end, with the corner.  It never leaves
//! the face, so no point of the solid's boundary goes farther than the fastest of these does:
//!
//! * a **corner of a profile** is a point of the drawing, and its edge moves as it does — whatever the
//!   angle of the two sides there, a line running tangent into an arc with the rest;
//! * an edge where **two sheets cross** moves no faster than `√2 b / √(1 − |c|)`, `b` the faster sheet's
//!   speed and `c` the cosine between their normals, enclosed over the whole edge;
//! * a **vertex** where three cross moves by `b Σ|nᵢ × nⱼ| / |det|`, and one where a profile's corner runs
//!   through another sheet by `w + (b + w) / |t · n|`, `t` along the corner's edge.
//!
//! An arc runs between two points of the drawing about a centre: on the way it is the arc through both
//! about the centre's foot on their bisector, so that a profile is closed all the way, and at the end
//! its own.
//!
//! **Two faces that run on into one another** — level, on one plane or one cylinder, or a flat touching
//! a round — have an edge that may lie anywhere along both, and none is read: the boundary there is the
//! one's or the other's.  A place of one that the edge runs over is the other's from there on, and goes
//! no farther than the faster sheet over the cosine between their normals (`Body::facing`).
//!
//! **A swept shape** (`swept`) has a face of its tool where the roll begins or ends, and what a face or
//! an edge of the tool leaves on the way.
//!
//! **What is taken and not proved**: that each solid has the faces, the edges and the corners the
//! kernel built it with, and stands beside or within the other as was judged.  Two faces folded back on
//! one another, four sheets that cross at a point, and every face that is no side or cap of
//! an extrusion or a full turn, no bound of a set and nothing a tool of these sweeps leave the claim
//! as it was judged, and are named.

use crate::fmath::Det;
use super::certified::Boxes;
use super::*;
use crate::brep::apart;
use crate::brep::enclose::Enclosed;
use crate::brep::facets::{self, Stray, Strays};
use crate::brep::mesh::Mesh;
use crate::brep::geom::Surface;
use crate::brep::topo::EdgeCurve;
use crate::interval::{Iv, Num};
use crate::model::{MotionDef, EntKind, EntRef, RegionShape, RegionTerm, SolidDef, SolidRequirement,
                   TermNumber};
use crate::plane::Basis;
use crate::solid::faces::{faces_reached, BodyFaces};
use crate::space::{distance, norm, sub};
use std::rc::Rc;

mod swept;
use swept::{Of, Touch};

type V = [f64; 3];
type I3 = [Iv; 3];

/// The finest mesh asked for, of the body's size.
const FINEST: f64 = 1e-5;
/// The widest turn between a mesh's neighbouring facets (radians).
const ANGULAR: f64 = 0.35;
/// How far, of the body's size, its boundary may be moved and still be read where it is drawn: the
/// margin every normal is read over.
const MARGIN: f64 = 1e-7;
/// Two sheets cross where the cosine between their normals is proved under this.
const CROSS: f64 = 1.0 - 1e-6;
/// Of its length, how far a line turned about an axis may lean and be square to it or along it.
const FLAT: f64 = 1e-9;
/// Two faces run on into one another where the cosine between their outward normals is proved over
/// this wherever they meet: within 0.8°.
const SMOOTH: f64 = 1.0 - 1e-4;
/// Halvings of a stretch of an edge before its normals are given up.
const HALVED: usize = 10;

/// A sum of a few products rounded to nearest, over what it would be exactly.
fn up(x: f64) -> f64 {
    x * (1.0 + 1e-12)
}

/// How far a unit vector turns along a direction of length `long` that moves by `by`.
fn turned(by: f64, long: f64) -> f64 {
    if by == 0.0 { 0.0 } else if 2.0 * by < long { 2.0 * by / long } else { f64::INFINITY }
}

/// A plane a profile is drawn in, and how far its origin, its axes and its normal move.
#[derive(Clone, Copy)]
struct Plane {
    at: Basis,
    o: f64,
    u: f64,
    v: f64,
}

impl Plane {
    /// How far a point no farther than `reach` from the origin along any of its axes is moved that
    /// is moved by `by` in the plane.
    fn lifted(&self, by: f64, reach: f64) -> f64 {
        up(self.o + 2.0 * reach * (self.u + self.v) + by)
    }
}

/// An axis a profile is turned about, a point of it and its direction, and how far each moves.
#[derive(Clone, Copy)]
struct Axis {
    a: V,
    d: V,
    by: [f64; 2],
}

impl Axis {
    /// How far a point within `reach` of the axis's own is moved that its profile moves by `by` and
    /// that is carried about the axis.
    fn carried(&self, by: f64, reach: f64) -> f64 {
        let [a, d] = self.by;
        let reach = reach + by + a;
        let along = by + a + reach * d;
        let out = by + a + along + reach * d;
        up(a + along + out + 2.0 * reach * d)
    }
}

/// A point of a profile and how far it moves in the plane.
#[derive(Clone, Copy)]
struct Corner {
    id: u32,
    at: [f64; 2],
    by: f64,
}

/// A profile's side: a line between two corners, or a circle — an arc's too, between its two.
#[derive(Clone)]
enum Side {
    Line([Corner; 2]),
    Round { c: [f64; 2], r: f64, by: [f64; 2], ends: Option<[Corner; 2]> },
}

impl Side {
    fn corners(&self) -> &[Corner] {
        match self {
            Side::Line(e) => e,
            Side::Round { ends, .. } => ends.as_ref().map_or(&[], |e| e),
        }
    }

    /// How far a point of it moves, carried along.
    fn by(&self) -> f64 {
        match self {
            Side::Line([a, b]) => a.by.max(b.by),
            Side::Round { by, .. } => up(by[0] + by[1]),
        }
    }

    /// The farthest of its points from the plane's origin.
    fn reach(&self) -> f64 {
        let n = |p: [f64; 2]| p[0].dhypot(p[1]);
        match self {
            Side::Line([a, b]) => n(a.at).max(n(b.at)),
            Side::Round { c, r, .. } => n(*c) + r,
        }
    }
}

/// What tells one sheet from another: a cap by its plane and its ordinate, a side by the profile's
/// edge and what it is swept by, a bound of a set by what it is measured from and its number.
#[derive(Clone, Copy, PartialEq)]
enum Key {
    Cap(Option<u32>, f64),
    Side { plane: Option<u32>, about: Option<EntRef>, edge: EntRef },
    Bound { on: EntRef, from: Option<u32>, at: f64, free: Option<u32> },
    Cone { axis: u32, angle: f64, free: Option<u32>, off: Off },
    /// What a sweep's tool touches with on the way: one face of it, or the two about an edge.
    Swept { solid: usize, by: [usize; 2] },
}

/// How far off a cone a bound stands, as drawn, and the unknown that sets it, with how many times.
#[derive(Clone, Copy, PartialEq)]
struct Off {
    at: f64,
    free: Option<(u32, f64)>,
}

/// A surface a bound of a set gives: a plane by its unit normal and a point of it, a cylinder by
/// its axis and radius, or what stands `off` a cone by its axis, from the apex, and its half angle;
/// and how far each moves.
#[derive(Clone, Copy)]
enum Bound {
    Flat { o: V, n: V, by: [f64; 2] },
    Tube { axis: Axis, r: f64, by: f64 },
    Cone { axis: Axis, angle: f64, by: f64, off: [f64; 2] },
}

/// **A surface the drawing gives a face**: a cap of an extrusion, a side of one, a side of a full
/// turn, where a bound of a set is met, or what a sweep's tool touches with (`touch`); and the most
/// any point it carries moves, and the sweep it is a face of, where it is one's.
#[derive(Clone)]
struct Sheet {
    key: Key,
    plane: Plane,
    /// None: a cap.
    side: Option<Side>,
    axis: Option<Axis>,
    bound: Option<Bound>,
    touch: Option<Rc<Touch>>,
    copy: Option<Rc<Copied>>,
    by: f64,
    reach: f64,
    of: Option<Of>,
}

/// **Where a placed copy stands of its source**: the rigid map `x ↦ r x + t` as drawn, each
/// placement on the way by its motion and how far along; and how far, at most, a point of the copy is
/// moved by the axes it is placed by (`by`), and a direction turned (`turn`).
#[derive(Clone)]
struct Copied {
    on: Vec<(u32, u64)>,
    r: [V; 3],
    t: V,
    by: f64,
    turn: f64,
}

impl Copied {
    fn placed(&self, p: V) -> V {
        std::array::from_fn(|k| crate::space::dot(self.r[k], p) + self.t[k])
    }

    fn home(&self, p: V) -> V {
        self.back(p, 0.0)
    }

    /// Where of its source `p` is, the copy moved by no more than `by`.
    fn back<T: Num>(&self, p: [T; 3], by: f64) -> [T; 3] {
        let q = less(p, near3(self.t, by));
        std::array::from_fn(|k| {
            q[0] * T::of(self.r[0][k]) + q[1] * T::of(self.r[1][k]) + q[2] * T::of(self.r[2][k])
        })
    }

    /// A direction of its source as the copy has it.
    fn along<T: Num>(&self, n: [T; 3]) -> [T; 3] {
        std::array::from_fn(|k| {
            let r = self.r[k];
            n[0] * T::of(r[0]) + n[1] * T::of(r[1]) + n[2] * T::of(r[2]) + near(0.0, self.turn)
        })
    }
}

/// `x`, or anything within `by` of it.
fn near<T: Num>(x: f64, by: f64) -> T {
    T::from_iv(Iv::new(x - by, x + by))
}

fn near3<T: Num>(x: V, by: f64) -> [T; 3] {
    x.map(|x| near(x, by))
}

fn dot3<T: Num>(a: [T; 3], b: [T; 3]) -> T {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3<T: Num>(a: [T; 3], b: [T; 3]) -> [T; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn less<T: Num>(a: [T; 3], b: [T; 3]) -> [T; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a x + b y`.
fn mixed<T: Num>(a: [T; 3], x: T, b: [T; 3], y: T) -> [T; 3] {
    [a[0] * x + b[0] * y, a[1] * x + b[1] * y, a[2] * x + b[2] * y]
}

/// `√(Σ a²)`, a square no less than nought.
fn root<T: Num>(a: &[T]) -> T {
    let square = |x: T| T::from_iv(Iv(x.iv().0.and_then(|x| x.square().ok())));
    let sum = a.iter().map(|&x| square(x)).reduce(|s, x| s + x).unwrap_or(T::of(0.0));
    // (a sum from nought is rounded outward to under it, where no root is)
    let i = sum.iv();
    let sum = if i.0.is_some() && i.lo() < 0.0 { T::from_iv(Iv::new(0.0, i.hi())) } else { sum };
    sum.sqrt()
}

/// A place as an axis reads it: how far along, how far out, and which way out.
fn meridian<T: Num>(axis: &Axis, p: [T; 3]) -> (T, T, [T; 3]) {
    let d = near3::<T>(axis.d, axis.by[1]);
    let r = less(p, near3(axis.a, axis.by[0]));
    let t = dot3(r, d);
    let w = [r[0] - d[0] * t, r[1] - d[1] * t, r[2] - d[2] * t];
    let rho = root(&w);
    // a unit vector wherever the place is, the axis's own included, where it is any
    let unit = |w: T| {
        let i = w.iv();
        if i.0.is_none() || i.lo() > 1.0 || i.hi() < -1.0 {
            T::from_iv(Iv::new(-1.0, 1.0))
        } else if i.lo() < -1.0 || i.hi() > 1.0 {
            T::from_iv(Iv::new(i.lo().max(-1.0), i.hi().min(1.0)))
        } else {
            w
        }
    };
    (t, rho, w.map(|w| unit(w / rho)))
}

/// **What a sheet is all over**, where it is a plane or a round cylinder: a point of it or of its
/// axis, its normal or its axis's direction, how far that direction turns, and a cylinder's radius.
/// A place on it moves by the sheet's own `by`.
#[derive(Clone, Copy)]
struct Shape {
    a: V,
    d: V,
    turn: f64,
    r: Option<f64>,
    by: f64,
}

/// **The least cosine between the two shapes' normals at any place both run through**, within
/// `reach` of both points they are given by: a plane's its own, a cylinder's outward, each turned
/// where `out` is negative.  A cylinder's normal at a place of a plane is told by how far its axis
/// stands off it, and one's at a place of another by the triangle of their radii and the distance
/// between their axes; so it holds wherever along the two they meet, flush or touching.
fn facing(s: &Shape, t: &Shape, out: f64, reach: f64) -> f64 {
    let way = |s: &Shape| near3::<Iv>(s.d, s.turn);
    let part = less(near3::<Iv>(s.a, s.by), near3::<Iv>(t.a, t.by));
    let run = Iv::new(-reach, reach);
    let round = |s: &Shape, r: f64| Iv::new(r - s.by, r + s.by);
    let c = match (s.r, t.r) {
        (None, None) => dot3(way(s), way(t)),
        (Some(r), None) => {
            -(dot3(part, way(t)) + run * dot3(way(s), way(t))) / round(s, r)
        }
        (None, Some(_)) => return facing(t, s, out, reach),
        (Some(r), Some(q)) => {
            let (d, e) = (way(s), way(t));
            // how far the one axis leans off the other, and the two axes' distance
            let lean = size(root(&cross3(d, e)));
            let apart = root(&cross3(part, d)) + Iv::new(-1.0, 1.0) * Iv::point(2.0 * (reach + q + t.by) * lean);
            let (r, q) = (round(s, r), round(t, q));
            (r * r + q * q - apart * apart) / (Iv::point(2.0) * r * q)
        }
    };
    let c = if out < 0.0 { -c } else { c };
    if c.0.is_some() { c.lo() } else { -1.0 }
}

impl Sheet {
    /// Whether it is the one surface `o` is: of one bound of the drawing, in one copy.
    fn same(&self, o: &Sheet) -> bool {
        self.key == o.key && self.beside(o)
    }

    /// Whether both stand in one copy, or in none.
    fn beside(&self, o: &Sheet) -> bool {
        self.copy.as_ref().map(|c| &c.on) == o.copy.as_ref().map(|c| &c.on)
    }

    /// The plane's axes and normal, wherever they are moved to.
    fn axes<T: Num>(&self) -> [[T; 3]; 3] {
        let p = &self.plane;
        [near3(p.at.u, p.u), near3(p.at.v, p.v), near3(p.at.normal(), up(p.u + p.v))]
    }

    /// A place of the plane, lifted.
    fn lift<T: Num>(&self, at: [f64; 2], by: f64) -> [T; 3] {
        let [u, v, _] = self.axes::<T>();
        let o = near3::<T>(self.plane.at.o, self.plane.o);
        let w = mixed(u, near(at[0], by), v, near(at[1], by));
        [o[0] + w[0], o[1] + w[1], o[2] + w[2]]
    }

    /// **How far `p` stands off it, and its unit normal there**: over floats where it is drawn, over
    /// intervals wherever `p` is in the box and the sheet has been moved to.
    fn read<T: Num>(&self, p: [T; 3]) -> (T, [T; 3]) {
        let Some(c) = &self.copy else { return self.source(p) };
        let (off, n) = self.source(c.back(p, c.by));
        (off, c.along(n))
    }

    /// `read`, of a copy's source where it stands.
    fn source<T: Num>(&self, p: [T; 3]) -> (T, [T; 3]) {
        if let Some(t) = &self.touch {
            return t.read(p);
        }
        match &self.bound {
            Some(Bound::Flat { o, n, by }) => {
                let n = near3(*n, by[1]);
                return (dot3(less(p, near3(*o, by[0])), n), n);
            }
            Some(Bound::Tube { axis, r, by }) => {
                let (_, rho, out) = meridian(axis, p);
                return (rho - near(*r, *by), out);
            }
            Some(Bound::Cone { axis, angle, by, off }) => {
                let (t, rho, out) = meridian(axis, p);
                let (s, c) = near::<T>(*angle, *by).sin_cos();
                let n = mixed(out, c, near3(axis.d, axis.by[1]), -s);
                return (rho * c - t * s - near(off[0], off[1]), n);
            }
            None => {}
        }
        let [u, v, n] = self.axes::<T>();
        let Some(side) = &self.side else {
            let Key::Cap(_, h) = self.key else { unreachable!("a side has a profile") };
            return (dot3(less(p, near3(self.plane.at.o, self.plane.o)), n) - T::of(h), n);
        };
        // the place and the profile in one half-plane: the plane's own axes, or along and out from
        // the axis turned about
        let ((x, y), (ex, ey)) = match &self.axis {
            None => {
                let q = less(p, near3(self.plane.at.o, self.plane.o));
                ((dot3(q, u), dot3(q, v)), (u, v))
            }
            Some(a) => {
                let (t, rho, out) = meridian(a, p);
                ((t, rho), (near3(a.d, a.by[1]), out))
            }
        };
        let read = |at: [f64; 2], by: f64| match &self.axis {
            None => (near::<T>(at[0], by), near::<T>(at[1], by)),
            Some(a) => {
                let (t, rho, _) = meridian(a, self.lift::<T>(at, by));
                (t, rho)
            }
        };
        match side {
            Side::Line([a, b]) => {
                let ((ax, ay), (bx, by)) = (read(a.at, a.by), read(b.at, b.by));
                let (dx, dy) = (bx - ax, by - ay);
                let long = root(&[dx, dy]);
                let (mx, my) = (-(dy / long), dx / long);
                ((x - ax) * mx + (y - ay) * my, mixed(ex, mx, ey, my))
            }
            Side::Round { c, r, by, .. } => {
                let (cx, cy) = read(*c, by[0]);
                let (dx, dy) = (x - cx, y - cy);
                let out = root(&[dx, dy]);
                (out - near(*r, by[1]), mixed(ex, dx / out, ey, dy / out))
            }
        }
    }

    /// What it is all over, where that is a plane or a cylinder.
    fn shape(&self) -> Option<Shape> {
        let by = self.by;
        let flat = |a: V, d: V, turn: f64| Shape { a, d, turn: up(turn), r: None, by };
        let p = &self.plane;
        let tilt = up(p.u + p.v);
        let it = match (&self.bound, &self.side, &self.axis) {
            (Some(Bound::Flat { o, n, by }), ..) => flat(*o, *n, by[1]),
            (Some(Bound::Tube { axis, r, .. }), ..) => Shape { r: Some(*r), ..flat(axis.a, axis.d, axis.by[1]) },
            (Some(Bound::Cone { .. }), ..) => return None,
            (None, None, _) => {
                let Key::Cap(_, h) = self.key else { return None };
                let n = p.at.normal();
                flat(std::array::from_fn(|k| p.at.o[k] + h * n[k]), n, tilt)
            }
            (None, Some(Side::Line([a, b])), about) => {
                let (at, to) = (p.at.lift(a.at[0], a.at[1]), p.at.lift(b.at[0], b.at[1]));
                let long = distance(at, to);
                let own = turned(up(a.by + b.by), long);
                match about {
                    None => {
                        let way: V = std::array::from_fn(|k| (to[k] - at[k]) / long);
                        flat(at, cross3(way, p.at.normal()), tilt + own)
                    }
                    Some(x) => {
                        let ((t, r, _), (s, q, _)) = (meridian::<f64>(x, at), meridian::<f64>(x, to));
                        let turn = x.by[1] + tilt + own;
                        if (t - s).abs() <= FLAT * long {
                            flat(std::array::from_fn(|k| x.a[k] + t * x.d[k]), x.d, turn + (t - s).abs() / long)
                        } else if (r - q).abs() <= FLAT * long {
                            let lean = (r - q).abs();
                            Shape { r: Some(r), by: up(by + lean), ..flat(x.a, x.d, turn + lean / long) }
                        } else {
                            return None;
                        }
                    }
                }
            }
            (None, Some(Side::Round { c, r, .. }), None) => {
                Shape { r: Some(*r), ..flat(p.at.lift(c[0], c[1]), p.at.normal(), tilt) }
            }
            _ => return None,
        };
        Some(match &self.copy {
            None => it,
            Some(c) => Shape { a: c.placed(it.a), d: c.along(it.d), turn: up(it.turn + c.turn), ..it },
        })
    }

    /// The way the edge through its corner `c` runs at `p`, and how far the corner's edge moves.
    fn corner(&self, c: &Corner, p: I3) -> ([Iv; 3], f64) {
        let by = self.plane.lifted(c.by, self.reach);
        let p = self.copy.as_ref().map_or(p, |m| m.back(p, m.by));
        let (along, by) = match &self.axis {
            None => (self.axes()[2], by),
            Some(a) => {
                let (_, _, out) = meridian(a, p);
                (cross3(near3(a.d, a.by[1]), out), a.carried(by, 2.0 * self.reach))
            }
        };
        self.copy.as_ref().map_or((along, by), |m| (m.along(along), up(by + m.by)))
    }

    /// How far `p` stands from the edge its corner `c` sweeps, where they are drawn.
    fn off_corner(&self, c: &Corner, p: V) -> f64 {
        let p = self.copy.as_ref().map_or(p, |m| m.home(p));
        match &self.axis {
            None => {
                let q = sub(p, self.plane.at.o);
                (crate::space::dot(q, self.plane.at.u) - c.at[0])
                    .dhypot(crate::space::dot(q, self.plane.at.v) - c.at[1])
            }
            Some(a) => {
                let ((t, r, _), (s, q, _)) =
                    (meridian::<f64>(a, p), meridian::<f64>(a, self.plane.at.lift(c.at[0], c.at[1])));
                (t - s).dhypot(r - q)
            }
        }
    }
}

/// The most two intervals' product with each other is from nought.
fn size(a: Iv) -> f64 {
    a.hi().max(-a.lo())
}

/// The least `a` is from nought.
fn least(a: Iv) -> f64 {
    a.lo().max(-a.hi()).max(0.0)
}

/// A body read: its faces, and how far any point of its boundary is moved.
struct Body {
    faces: std::sync::Arc<BodyFaces>,
    sheets: Vec<Sheet>,
    by: f64,
    size: f64,
}

/// A body's mesh, how far its faces stand off it (millimetres), and how far the mesh's points stand
/// off the drawing's surfaces (model units).
struct Meshed {
    mesh: Mesh,
    strays: Strays,
    off: f64,
}

/// What is read of the drawing's solids once, whichever claims read them.
struct Reader<'a, 'b> {
    sk: &'a Sketch,
    boxes: &'a mut Boxes<'b>,
    bodies: BTreeMap<usize, Result<Rc<Body>, String>>,
    meshes: BTreeMap<(usize, i32), Result<Rc<Meshed>, String>>,
}

impl Reader<'_, '_> {
    /// Parameter `p` where it is drawn, and how far off it is proved to stand.
    fn stands(&mut self, p: u32) -> Result<(f64, f64), String> {
        let param = &self.sk.params[p as usize];
        if param.fixed {
            return Ok((param.value, 0.0));
        }
        let at = self.boxes.stands(p as usize)
            .map_err(|open| format!("where the solve leaves it is not proved, for {}", open.why()))?;
        Ok((param.value, up((at.hi() - param.value).max(param.value - at.lo()))))
    }

    /// Three parameters, and how far the place or direction they are is off.
    fn stands3(&mut self, q: [u32; 3]) -> Result<(V, f64), String> {
        let (mut at, mut by) = ([0.0; 3], 0.0f64);
        for k in 0..3 {
            let (x, d) = self.stands(q[k])?;
            at[k] = x;
            by += d;
        }
        Ok((at, up(by)))
    }

    fn plane(&mut self, plane: Option<u32>) -> Result<Plane, String> {
        let Some(p) = plane else {
            return Ok(Plane { at: Basis::page(), o: 0.0, u: 0.0, v: 0.0 });
        };
        let at = self.sk.basis(p as usize);
        let still = Plane { at, o: 0.0, u: 0.0, v: 0.0 };
        let Some(chart) = &self.sk.frames[p as usize].chart else { return Ok(still) };
        if self.sk.plane_fixed(p as usize) {
            return Ok(still);
        }
        let (o, du, dv) = (chart.o, self.sk.axes[chart.u as usize].d, self.sk.axes[chart.v as usize].d);
        let ((_, o), (du, bu), (dv, bv)) = (self.stands3(o)?, self.stands3(du)?, self.stands3(dv)?);
        let u = turned(bu, norm(du));
        // `v` is `dv` with its part along `u` taken off
        let part = crate::space::dot(dv, at.u);
        let square = norm(std::array::from_fn(|k| dv[k] - part * at.u[k]));
        let v = turned(up(2.0 * bv + 2.0 * (norm(dv) + bv) * u), square);
        Ok(Plane { at, o, u, v })
    }

    fn corner(&mut self, q: u32) -> Result<Corner, String> {
        let pt = &self.sk.points[q as usize];
        if pt.z.is_some() {
            return Err("its profile runs through a point in space".into());
        }
        let ((x, bx), (y, by)) = (self.stands(pt.x)?, self.stands(pt.y)?);
        Ok(Corner { id: q, at: [x, y], by: up(bx + by) })
    }

    fn side(&mut self, e: EntRef) -> Result<Side, String> {
        Ok(match e.kind {
            EntKind::Line => {
                let l = &self.sk.lines[e.i()];
                Side::Line([self.corner(l.p1)?, self.corner(l.p2)?])
            }
            EntKind::Circle => {
                let (c, r) = (self.sk.circles[e.i()].center, self.sk.circles[e.i()].radius);
                let (c, (r, by)) = (self.corner(c)?, self.stands(r)?);
                Side::Round { c: c.at, r, by: [c.by, by], ends: None }
            }
            EntKind::Arc => {
                let a = &self.sk.arcs[e.i()];
                let (c, p, q) = (a.center, a.start, a.end);
                let (c, p, q) = (self.corner(c)?, self.corner(p)?, self.corner(q)?);
                // the centre's foot on the ends' bisector, and how far it moves
                let chord = [q.at[0] - p.at[0], q.at[1] - p.at[1]];
                let long = chord[0].dhypot(chord[1]);
                let along = chord.map(|x| x / long);
                let from = [0, 1].map(|k| c.at[k] - 0.5 * (p.at[k] + q.at[k]));
                let g = from[0] * along[0] + from[1] * along[1];
                let foot = [0, 1].map(|k| c.at[k] - g * along[k]);
                let turn = turned(p.by + q.by, long);
                let ends = p.by.max(q.by);
                let slid = c.by + ends + (from[0].dhypot(from[1]) + c.by + ends) * turn;
                let by = up(c.by + slid + (g.abs() + slid) * turn);
                let r = (p.at[0] - foot[0]).dhypot(p.at[1] - foot[1]);
                Side::Round { c: foot, r, by: [by, up(by + p.by)], ends: Some([p, q]) }
            }
            kind => return Err(format!("it is swept from {}", kind.a())),
        })
    }

    /// The axis solid `name` is turned about, its profile drawn in `plane`.
    fn axis(&mut self, axis: EntRef, plane: &Plane) -> Result<Axis, String> {
        Ok(match axis.kind {
            EntKind::Line => {
                let l = &self.sk.lines[axis.i()];
                let (a, b) = (self.corner(l.p1)?, self.corner(l.p2)?);
                let n = |c: &Corner| c.at[0].dhypot(c.at[1]);
                let (ba, bb) = (plane.lifted(a.by, n(&a)), plane.lifted(b.by, n(&b)));
                let [a, b] = [a, b].map(|c| plane.at.lift(c.at[0], c.at[1]));
                let long = distance(a, b);
                Axis { a, d: sub(b, a).map(|x| x / long), by: [ba, turned(ba + bb, long)] }
            }
            EntKind::Axis => {
                let x = &self.sk.axes[axis.i()];
                let (a, d) = (x.a, x.d);
                // (a standing axis's point is its own, whatever its foot is kept at)
                let still = self.sk.axis_stands_still(axis.i());
                let (a, ba) = if still {
                    (a.map(|q| self.sk.params[q as usize].value), 0.0)
                } else {
                    self.stands3(a)?
                };
                let (d, bd) = self.stands3(d)?;
                let long = norm(d);
                Axis { a, d: d.map(|x| x / long), by: [ba, turned(bd, long)] }
            }
            _ => return Err("it is turned about no line and no axis".into()),
        })
    }

    /// **The surface face `face` of primitive `p` is given by the drawing**, for a body no point of
    /// which is farther than `reach` from the plane's origin: or what else the primitive is.
    fn sheet(&mut self, p: usize, face: &str, far: &dyn Fn(V) -> f64) -> Result<Sheet, String> {
        let solid = &self.sk.solids[p];
        let (f, about) = match &solid.def {
            SolidDef::Prism { draft: Some(_), .. } => return Err("it is drafted".into()),
            SolidDef::Prism { face: f, from, to, .. } => {
                let ends = [from.value.max(to.value), from.value.min(to.value)];
                if let Some(k) = ["near", "far"].iter().position(|&c| c == face) {
                    let plane = self.sk.faces[*f as usize].plane;
                    let at = self.plane(plane)?;
                    let reach = far(at.at.o);
                    return Ok(Sheet { key: Key::Cap(plane, ends[k]), plane: at, side: None,
                                      axis: None, bound: None, touch: None, copy: None,
                                      by: at.lifted(0.0, reach), reach, of: None });
                }
                (*f, None)
            }
            SolidDef::Through { face: f } if !solid.caps().contains(&face) => (*f, None),
            SolidDef::Revolve { sweep, .. } if sweep.value.abs() < std::f64::consts::TAU - 1e-9 => {
                return Err("it is less than a whole turn".into());
            }
            SolidDef::Revolve { face: f, axis, .. } => (*f, Some(*axis)),
            _ => return Err("it is no extrusion and no turn".into()),
        };
        let named = &self.sk.faces[f as usize];
        let edge = named.boundaries()
            .find_map(|(es, ns)| es.iter().zip(ns).find(|(_, n)| *n == face).map(|(e, _)| *e))
            .ok_or("its profile has no side of that name")?;
        let drawn = named.plane;
        let plane = self.plane(drawn)?;
        let axis = about.map(|a| self.axis(a, &plane)).transpose()?;
        let side = self.side(edge)?;
        let reach = far(plane.at.o).max(side.reach());
        let by = plane.lifted(side.by(), reach);
        // (from the axis's point, by way of the plane's origin)
        let by = axis.map_or(by, |a| a.carried(by, reach + distance(a.a, plane.at.o)));
        let reach = axis.map_or(reach, |a| reach + distance(a.a, plane.at.o));
        Ok(Sheet { key: Key::Side { plane: drawn, about, edge }, plane, side: Some(side), axis,
                   bound: None, touch: None, copy: None, by, reach, of: None })
    }

    /// Where point `q` of the drawing stands in space, and how far it moves.
    fn place(&mut self, q: u32) -> Result<(V, f64), String> {
        let pt = &self.sk.points[q as usize];
        if let Some(z) = pt.z {
            let (c, by) = self.stands3([pt.x, pt.y, z])?;
            // along the frame's three axes, where it is drawn in one
            return Ok(match pt.chart {
                None => (c, by),
                Some(f) => (self.sk.world_point(q as usize), self.plane(Some(f))?.lifted(by, norm(c))),
            });
        }
        let plane = self.plane(self.sk.plane_of(q as usize).map(|p| p as u32))?;
        let c = self.corner(q)?;
        Ok((plane.at.lift(c.at[0], c.at[1]), plane.lifted(c.by, c.at[0].dhypot(c.at[1]))))
    }

    /// A line of the drawing from its first end, or an axis: where it stands, its unit direction,
    /// and how far each moves.
    fn line(&mut self, l: EntRef) -> Result<Axis, String> {
        if l.kind != EntKind::Line {
            return self.axis(l, &Plane { at: Basis::page(), o: 0.0, u: 0.0, v: 0.0 });
        }
        let (p, q) = (self.sk.lines[l.i()].p1, self.sk.lines[l.i()].p2);
        let ((a, ba), (b, bb)) = (self.place(p)?, self.place(q)?);
        let long = distance(a, b);
        Ok(Axis { a, d: sub(b, a).map(|x| x / long), by: [ba, turned(ba + bb, long)] })
    }

    /// The axis motion `m` turns about or slides along, a joint of stated numbers, and how far it
    /// moves: or what else the motion is.
    fn joint(&mut self, m: u32) -> Result<Axis, String> {
        let node = &self.sk.motions[m as usize];
        if node.numbers.is_some() {
            return Err("a joint whose numbers the solve finds".into());
        }
        Ok(match node.def {
            MotionDef::Rotation { axis, .. } | MotionDef::Translation { axis, .. } => {
                self.line(EntRef::line(axis as usize))?
            }
            MotionDef::Joint { axis, .. } => {
                let page = Plane { at: Basis::page(), o: 0.0, u: 0.0, v: 0.0 };
                self.axis(EntRef { kind: EntKind::Axis, idx: axis }, &page)?
            }
            MotionDef::Turn { centre, .. } => {
                let p = self.plane(self.sk.plane_of(centre as usize).map(|p| p as u32))?;
                let (a, b) = self.place(centre)?;
                Axis { a, d: p.at.normal(), by: [b, up(p.u + p.v)] }
            }
            _ => return Err("a motion that is no one joint's".into()),
        })
    }

    /// **The placements `on`, the outermost first, as one map** (`Copied`), of a body no point of
    /// which is farther than `far` from a place: none where there are none.
    fn copied(&mut self, on: &[(u32, f64)], far: &dyn Fn(V) -> f64)
        -> Result<Option<Rc<Copied>>, String>
    {
        if on.is_empty() {
            return Ok(None);
        }
        let (mut r, mut t) = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0; 3]);
        let (mut by, mut turn) = (0.0f64, 0.0f64);
        for &(m, at) in on {
            let axis = self.joint(m).map_err(|why| format!("it is a placed copy on {why}"))?;
            let pose = crate::motion::Family::read(self.sk, m as usize)?.at(at)?;
            // a turn by one angle about an axis moved: what the axis's place moves twice over, and
            // what its direction does times how far off it the point is; and the slide's own
            let slid = crate::space::dot(sub(pose.point(axis.a), axis.a), axis.d).abs();
            let here: V = std::array::from_fn(|k| crate::space::dot(r[k], axis.a) + t[k]);
            by += up(2.0 * axis.by[0] + 5.0 * axis.by[1] * (far(here) + slid));
            turn += 5.0 * axis.by[1];
            // this one is applied before those outside it
            let (zero, cols) = (pose.point([0.0; 3]), [0, 1, 2].map(|k| {
                pose.vector(std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 }))
            }));
            let moved: V = std::array::from_fn(|k| crate::space::dot(r[k], zero) + t[k]);
            let turned = std::array::from_fn(|i| std::array::from_fn(|k| crate::space::dot(r[i], cols[k])));
            (r, t) = (turned, moved);
        }
        // the map's own rounding, a few in the last place of what it is made of
        let size = far([0.0; 3]) + norm(t);
        let ulps = 64.0 * f64::EPSILON * on.len() as f64;
        let on = on.iter().map(|&(m, at)| (m, at.to_bits())).collect();
        Ok(Some(Rc::new(Copied { on, r, t, by: up(by + ulps * size), turn: up(turn + ulps) })))
    }

    /// **The surface face `f` of a body lies on, of those the bounds of set solid `p` give**: the one
    /// bound that is met all over the face's own surface.  Read by where it stands and never by the
    /// face's name, and refused where two are met there, for the two may move apart.
    fn bound(&mut self, p: usize, faces: &BodyFaces, f: usize, copy: Option<&Copied>,
             far: &dyn Fn(V) -> f64) -> Result<Sheet, String>
    {
        let SolidDef::Region { terms, .. } = &self.sk.solids[p].def else { unreachable!("a set's") };
        let (b, mm, o) = faces.brep();
        let (lo, hi) = faces.bounds();
        let size = distance(lo, hi);
        // places of the face's surface that no other plane and no other cylinder holds together
        let on: Vec<V> = match &b.faces()[f].surface {
            Surface::Plane(at) => {
                let far = size * mm;
                [[0.0, 0.0], [far, 0.0], [0.0, far]].map(|[u, v]| {
                    std::array::from_fn(|k| at.o[k] + u * at.x[k] + v * at.y[k])
                }).to_vec()
            }
            Surface::Cylinder(at, r) => (0..7).map(|k| {
                let (s, c) = (k as f64).dsin_cos();
                let up = if k % 2 == 0 { 0.0 } else { size * mm };
                std::array::from_fn(|i| at.o[i] + r * (c * at.x[i] + s * at.y[i]) + up * at.z[i])
            }).collect(),
            // two rings of it, on the face's own side of the apex
            Surface::Cone(at, r, a) => {
                let (sa, ca) = a.dsin_cos();
                let e = *faces.edges_of(f).first().ok_or("it is a cone with no edge")?;
                let p = faces.middle(e);
                let p: V = std::array::from_fn(|k| (p[k] - o[k]) * mm - at.o[k]);
                let side = (r + crate::space::dot(p, at.z) * sa / ca).signum();
                (0..8).map(|k| {
                    let (s, c) = (k as f64).dsin_cos();
                    let q = side * size * mm * if k % 2 == 0 { 0.5 } else { 1.0 };
                    let v = (q - r) / sa * ca;
                    std::array::from_fn(|i| at.o[i] + q * (c * at.x[i] + s * at.y[i]) + v * at.z[i])
                }).collect()
            }
            _ => return Err("it is no plane, no cylinder and no cone of a set".into()),
        };
        let on: Vec<V> = on.into_iter().map(|q| std::array::from_fn(|k| q[k] / mm + o[k]))
            .map(|q| copy.map_or(q, |c| c.home(q))).collect();
        let mut met: Vec<Sheet> = Vec::new();
        for t in terms {
            if let RegionShape::Cone { axis } = t.shape {
                // (offset one way and then back, it may be no one cone moved, #1920)
                t.value(self.sk)?;
                if let Some(s) = self.met_cone(axis, t, &on, size, far)? {
                    if !met.iter().any(|x| x.key == s.key) {
                        met.push(s);
                    }
                }
                continue;
            }
            if !matches!(t.shape, RegionShape::Plane { .. } | RegionShape::Cylinder { .. }) {
                continue;
            }
            let free = t.lo.free.as_ref().and_then(|(n, _)| self.sk.free_vars.get(n).copied());
            for (at, m, free) in std::iter::once((t.lo.value(self.sk)?, t.lo.free.as_ref().map_or(0.0, |f| f.1), free))
                .chain(t.hi.map(|h| (h, 0.0, None)))
            {
                if let Some(s) = self.met(&t.shape, at, free.map(|q| (q, m)), &on, size, far)? {
                    if t.grow.is_some() {
                        return Err("it is grown or shrunk from its set".into());
                    }
                    if !met.iter().any(|x| x.key == s.key) {
                        met.push(s);
                    }
                }
            }
        }
        match met.len() {
            1 => Ok(met.pop().expect("one")),
            0 => Err("no plane, no cylinder and no cone of its set is met there".into()),
            _ => Err("two bounds of its set are met there".into()),
        }
    }

    /// The cone bound `t` stands on, about line `axis` from its start, as far off it as it is grown
    /// by, if it holds every place of `on` as drawn.
    fn met_cone(&mut self, axis: u32, t: &RegionTerm, on: &[V], size: f64, far: &dyn Fn(V) -> f64)
        -> Result<Option<Sheet>, String>
    {
        let page = Plane { at: Basis::page(), o: 0.0, u: 0.0, v: 0.0 };
        let l = EntRef::line(axis as usize);
        let (at, grown) = t.value(self.sk)?;
        // the unknown a number reads, and how many times
        let read = |n: &TermNumber| {
            n.free.as_ref().and_then(|(name, m)| self.sk.free_vars.get(name).map(|&q| (q, *m)))
        };
        let free = read(&t.lo);
        let off = Off { at: grown, free: t.grow.as_ref().and_then(read) };
        let made = |about: Axis, by: f64, slid: f64, moved: f64, reach: f64| Sheet {
            key: Key::Cone { axis, angle: at, free: free.map(|f| f.0), off }, plane: page, side: None,
            axis: None, bound: Some(Bound::Cone { axis: about, angle: at, by, off: [off.at, slid] }),
            touch: None, copy: None, by: moved, reach, of: None,
        };
        let Some((a, d)) = crate::solid::region::line_of(self.sk, l) else { return Ok(None) };
        let still = made(Axis { a, d, by: [0.0; 2] }, 0.0, 0.0, 0.0, 0.0);
        if !on.iter().all(|&p| still.read::<f64>(p).0.abs() <= MARGIN * size) {
            return Ok(None);
        }
        let mut moved = |free: Option<(u32, f64)>| {
            free.map_or(Ok(0.0), |(q, m)| self.stands(q).map(|(_, by)| up(by * m.abs())))
        };
        let (by, slid) = (moved(free)?, moved(off.free)?);
        let about = self.line(l)?;
        // a place of it slid along its normal, and turned about the apex by as much as the angle opens
        let reach = far(about.a) + off.at.abs();
        let all = about.carried(up(reach * by + slid), reach);
        Ok(Some(made(about, by, slid, all, reach)))
    }

    /// The surface where `shape`'s measure is `at`, `free` the unknown its number reads and how many
    /// times, if it holds every place of `on` as drawn.
    fn met(&mut self, shape: &RegionShape, at: f64, free: Option<(u32, f64)>, on: &[V], size: f64,
           far: &dyn Fn(V) -> f64) -> Result<Option<Sheet>, String>
    {
        let held = |s: &Sheet| on.iter().all(|&p| s.read::<f64>(p).0.abs() <= MARGIN * size);
        let page = Plane { at: Basis::page(), o: 0.0, u: 0.0, v: 0.0 };
        let sheet = |key, bound, by, reach| {
            Sheet { key, plane: page, side: None, axis: None, bound: Some(bound), touch: None, copy: None,
                    by, reach, of: None }
        };
        // as drawn first, so that nothing is asked of a bound the face is not on
        let id = free.map(|(q, _)| q);
        let still = match *shape {
            RegionShape::Cylinder { about } => {
                let Some((a, d)) = crate::solid::region::line_of(self.sk, about) else { return Ok(None) };
                let axis = Axis { a, d, by: [0.0; 2] };
                sheet(Key::Bound { on: about, from: None, at, free: id },
                      Bound::Tube { axis, r: at, by: 0.0 }, 0.0, 0.0)
            }
            RegionShape::Plane { along, from, sign } => {
                let Some(n) = shape.normal(self.sk) else { return Ok(None) };
                let q = self.sk.world_point(from as usize);
                let o = std::array::from_fn(|k| q[k] + sign * at * n[k]);
                sheet(Key::Bound { on: along, from: Some(from), at: sign * at, free: id },
                      Bound::Flat { o, n, by: [0.0; 2] }, 0.0, 0.0)
            }
            _ => return Ok(None),
        };
        if !held(&still) {
            return Ok(None);
        }
        let off = free.map_or(Ok(0.0), |(q, m)| self.stands(q).map(|(_, by)| up(by * m.abs())))?;
        Ok(Some(match (shape, still.bound) {
            (&RegionShape::Cylinder { about }, _) => {
                let axis = self.line(about)?;
                let reach = far(axis.a);
                sheet(still.key, Bound::Tube { axis, r: at, by: off }, axis.carried(off, reach), reach)
            }
            (&RegionShape::Plane { along, from, .. }, Some(Bound::Flat { o, .. })) => {
                let (n, turn) = match along.kind {
                    EntKind::Frame => {
                        let p = self.plane(Some(along.idx))?;
                        (p.at.normal(), up(p.u + p.v))
                    }
                    _ => {
                        let l = self.line(along)?;
                        (l.d, l.by[1])
                    }
                };
                let slid = up(self.place(from)?.1 + off + at.abs() * turn);
                let reach = far(o);
                sheet(still.key, Bound::Flat { o, n, by: [slid, turn] },
                      up(slid + 2.0 * reach * turn), reach)
            }
            _ => unreachable!("a plane or a cylinder"),
        }))
    }

    fn body(&mut self, i: usize) -> Result<Rc<Body>, String> {
        if let Some(b) = self.bodies.get(&i) {
            return b.clone();
        }
        let read = self.read(i).map(Rc::new).map_err(|why| {
            format!("of `{}`, {}", self.sk.solid_name(i), crate::vocab::public_words(&why))
        });
        self.bodies.insert(i, read.clone());
        read
    }

    fn read(&mut self, i: usize) -> Result<Body, String> {
        let faces = BodyFaces::whole(self.sk, i)?;
        let (lo, hi) = faces.bounds();
        let far = |o: V| {
            norm(std::array::from_fn(|k| (hi[k] - o[k]).abs().max((o[k] - lo[k]).abs()))) * 1.01
        };
        let size = distance(lo, hi);
        // a sweep's faces have no names, so they are read by where they stand, and any other's of a
        // body with one is asked whether it stands there
        let sweeps = swept::sweeps(self.sk, i);
        let places = if sweeps.is_empty() { Vec::new() } else { swept::places(&faces, size)? };
        let holds = |s: &Sheet, at: &(V, V)| {
            let (off, n) = s.read::<f64>(at.0);
            off.abs() <= MARGIN * size && crate::space::dot(n, at.1).abs() > SMOOTH
        };
        let sheets = (0..faces.paths().len()).map(|f| {
            let path = &faces.paths()[f];
            let place = places.get(f).copied().flatten();
            // two operands of one name: the one the face stands on, the first where both do
            let mut read: Result<Sheet, String> = Err(match self.sk.solids[i].def {
                SolidDef::Mirrored { .. } => "it is a mirror image's".into(),
                _ => format!("no extrusion, turn or set is reached by `{}`", path.route.join(".")),
            });
            for (n, (p, on)) in faces_reached(self.sk, i, &path.route).into_iter().enumerate() {
                if matches!(self.sk.solids[p].def, SolidDef::Swept { .. }) {
                    continue;
                }
                let one = self.reached(p, &on, &faces, f, &far).and_then(|s| match &place {
                    Some(at) if !holds(&s, at) => Err("it does not stand where its name puts it".into()),
                    _ => Ok(s),
                });
                if n == 0 || one.is_ok() {
                    read = one;
                }
                if read.is_ok() {
                    break;
                }
            }
            if read.is_ok() || sweeps.is_empty() {
                return read.map_err(|why| format!("the face {}: {why}", faces.said(f)));
            }
            let mut why = Err(String::new());
            for (p, on) in &sweeps {
                let name = || format!("a face `{}` sweeps", self.sk.solid_name(*p));
                if matches!(faces.brep().0.faces()[f].surface, Surface::BSpline(..)) {
                    return Err(format!("{}: it is built as a spline, near the sweep and not on it", name()));
                }
                let Some(at) = place else {
                    return Err(format!("{}: no place of it is found", name()));
                };
                let named = name();
                let one = self.copied(on, &far).and_then(|copy| self.swept(*p, copy, at, size, &far));
                match one {
                    Ok(s) => return Ok(s),
                    Err(m) => why = why.or(Err(format!("{named}: {m}"))),
                }
            }
            why
        }).collect::<Result<Vec<_>, _>>()?;
        let mut body = Body { faces, sheets, by: 0.0, size };
        body.by = body.moves()?;
        if !(body.by <= MARGIN * body.size) {
            return Err("where the solve leaves its numbers is proved too loosely".into());
        }
        Ok(body)
    }

    /// The sheet face `f` of `faces` stands on, of primitive `p` placed by `on`.
    fn reached(&mut self, p: usize, on: &[(u32, f64)], faces: &BodyFaces, f: usize,
               far: &dyn Fn(V) -> f64) -> Result<Sheet, String>
    {
        let copy = self.copied(on, far)?;
        // the source's faces reach as far from a point as the copy's do from its image
        let far = |q: V| far(copy.as_ref().map_or(q, |c| c.placed(q)));
        let sheet = match self.sk.solids[p].def {
            SolidDef::Region { .. } => self.bound(p, faces, f, copy.as_deref(), &far)?,
            _ => self.sheet(p, &faces.paths()[f].face, &far)?,
        };
        let by = copy.as_ref().map_or(sheet.by, |c| up(sheet.by + c.by));
        Ok(Sheet { copy, by, ..sheet })
    }

    /// Body `i` meshed to `2^bar` millimetres.
    fn meshed(&mut self, i: usize, bar: i32) -> Result<Rc<Meshed>, String> {
        if let Some(m) = self.meshes.get(&(i, bar)) {
            return m.clone();
        }
        let body = self.body(i)?;
        let read = body.meshed(2f64.dpowi(bar)).map(Rc::new)
            .map_err(|why| format!("of `{}`, {why}", self.sk.solid_name(i)));
        self.meshes.insert((i, bar), read.clone());
        read
    }
}

impl Body {
    /// `e` over the stretch `t`, in model units, with everything within `by` of it.
    fn along(&self, e: usize, t: [f64; 2], by: f64) -> Option<I3> {
        let (b, mm, o) = self.faces.brep();
        let edge = &b.edges()[e];
        let EdgeCurve::Curve(c) = &edge.curve else { return None };
        let p = c.enclose([t]);
        let by = by + edge.tol() / mm;
        p.proved.then(|| std::array::from_fn(|k| {
            p.at[k] / Iv::point(mm) + Iv::point(o[k]) + Iv::new(-by, by)
        }))
    }

    /// The corner of a profile that sweeps edge `e`, where the two sheets it is between are sides
    /// that share one there.
    fn corner(&self, e: usize, [f, g]: [usize; 2]) -> Option<Corner> {
        let (s, t) = (&self.sheets[f], &self.sheets[g]);
        let (Key::Side { plane, about, .. }, Key::Side { plane: p, about: a, .. }) = (s.key, t.key) else {
            return None;
        };
        if plane != p || about != a || !s.beside(t) {
            return None;
        }
        let shared = t.side.as_ref()?.corners();
        let middle = self.faces.middle(e as u32);
        s.side.as_ref()?.corners().iter().filter(|c| shared.iter().any(|d| d.id == c.id))
            .find(|c| s.off_corner(c, middle) <= MARGIN * self.size).copied()
    }

    /// The least cosine between the outward normals of faces `f` and `g`, which meet at `p`, at any
    /// place their sheets both run through; none where either is no plane or cylinder.
    fn facing(&self, f: usize, g: usize, p: V) -> Option<f64> {
        self.faced(f, g, p).map(|c| c[0])
    }

    /// `facing`, and the same of the two turned to face one another.
    fn faced(&self, f: usize, g: usize, p: V) -> Option<[f64; 2]> {
        let (s, t) = (&self.sheets[f], &self.sheets[g]);
        let (a, b) = (s.shape()?, t.shape()?);
        // which way each shape's normal there is against its face's outward one, both read as drawn
        let out = |f: usize, s: &Shape| {
            let n = match s.r {
                None => s.d,
                Some(_) => {
                    let q = sub(p, s.a);
                    let along = crate::space::dot(q, s.d);
                    std::array::from_fn(|k| q[k] - along * s.d[k])
                }
            };
            crate::space::dot(n, self.faces.normal(f, p))
        };
        let reach = up(4.0 * self.size + distance(a.a, p).max(distance(b.a, p)));
        let way = out(f, &a) * out(g, &b);
        Some([way, -way].map(|w| facing(&a, &b, w, reach)))
    }

    /// The normal of the surface face `f` lies on, over the box `p`, either way.
    fn normal(&self, f: usize, p: I3) -> I3 {
        if self.sheets[f].touch.is_some() {
            return self.outward(f, p).unwrap_or([Iv(None); 3]);
        }
        self.sheets[f].read(p).1
    }

    /// The sweep both `f` and `g` are faces of, where one is.
    fn one_sweep(&self, f: usize, g: usize) -> Option<&Of> {
        let (s, t) = (self.sheets[f].of.as_ref()?, self.sheets[g].of.as_ref()?);
        s.same(t).then_some(s)
    }

    /// Face `f` as a reader knows it: by its name, or by the sweep it is one of.
    fn said(&self, f: usize) -> String {
        self.sheets[f].of.as_ref().map_or_else(|| self.faces.said(f), |of| format!("`{}`", of.name))
    }

    /// The most the edge where sheets `f` and `g` cross moves over the stretch `t` of `e`.
    fn crossing(&self, e: usize, [f, g]: [usize; 2], t: [f64; 2], halvings: usize) -> Option<f64> {
        let by = self.sheets[f].by.max(self.sheets[g].by);
        let c = self.along(e, t, MARGIN * self.size).map(|p| {
            size(dot3(self.normal(f, p), self.normal(g, p)))
        });
        if let Some(c) = c.filter(|&c| c < CROSS) {
            return Some(up(by * 2f64.sqrt() / (1.0 - c).sqrt()));
        }
        let m = 0.5 * (t[0] + t[1]);
        if halvings == 0 {
            return None;
        }
        let half = |t| self.crossing(e, [f, g], t, halvings - 1);
        Some(half([t[0], m])?.max(half([m, t[1]])?))
    }

    /// **The most any point of the boundary moves** (the module's), or what leaves it unbounded.
    fn moves(&self) -> Result<f64, String> {
        let (b, mm, o) = self.faces.brep();
        let said = |f: usize| self.said(f);
        let mut most = self.sheets.iter().map(|s| s.by).fold(0.0, f64::max);
        if !most.is_finite() {
            return Err("where the solve leaves its numbers is proved too loosely".into());
        }
        if most == 0.0 {
            return Ok(0.0);
        }
        // each vertex's sheets, a face of each, and the profiles' corners whose edges end there
        let mut at: Vec<(Vec<usize>, Vec<(usize, Corner)>)> = vec![Default::default(); b.vertices().len()];
        for (e, edge) in b.edges().iter().enumerate() {
            let mut of: Vec<usize> = Vec::new();
            let middle = self.faces.middle(e as u32);
            for &f in self.faces.faces_of(e as u32) {
                if !of.iter().any(|&g| self.one_sheet(g, f, middle)) {
                    of.push(f);
                }
            }
            for v in edge.v {
                let sheets = &mut at[v.index()].0;
                let here = std::array::from_fn(|k| b.vertices()[v.index()].p[k] / mm + o[k]);
                for &f in self.faces.faces_of(e as u32) {
                    if !sheets.iter().any(|&g| self.one_sheet(g, f, here)) {
                        sheets.push(f);
                    }
                }
            }
            let [f, g] = match of[..] {
                [f, g] => [f, g],
                [] | [_] => continue,
                _ => return Err(format!("more than two faces meet along an edge of {}", said(of[0]))),
            };
            if let Some(c) = self.corner(e, [f, g]) {
                let anywhere = [Iv::point(0.0); 3];
                most = most.max(self.sheets[f].corner(&c, anywhere).1);
                for v in edge.v {
                    let lines = &mut at[v.index()].1;
                    let same = |&(h, d): &(usize, Corner)| d.id == c.id
                        && self.sheets[h].beside(&self.sheets[f])
                        && match (self.sheets[h].key, self.sheets[f].key) {
                            (Key::Side { plane, about, .. }, Key::Side { plane: p, about: a, .. }) => {
                                (plane, about) == (p, a)
                            }
                            _ => false,
                        };
                    if !lines.iter().any(same) {
                        lines.push((f, c));
                    }
                }
                continue;
            }
            // two faces of one sweep, whose boundary there is one reading's
            let one = self.one_sweep(f, g).and_then(|of| self.turning(e, [f, g], of, edge.t, HALVED));
            if let Some(by) = one {
                most = most.max(by);
                continue;
            }
            let faster = self.sheets[f].by.max(self.sheets[g].by);
            // a place of one that the edge runs over is the other's from there on
            let on = self.facing(f, g, self.faces.middle(e as u32)).filter(|&c| c > 0.5)
                .map(|c| up(faster / c));
            most = most.max(on.or_else(|| self.crossing(e, [f, g], edge.t, HALVED)).ok_or_else(|| {
                match self.one_sweep(f, g) {
                    Some(_) => format!("two faces {} sweeps are not proved to cross where they meet", said(f)),
                    None => format!("the faces {} and {} are not proved to cross where they meet",
                                    said(f), said(g)),
                }
            })?);
        }
        for (v, (sheets, corners)) in at.iter().enumerate() {
            if sheets.len() < 3 {
                continue;
            }
            let vertex = &b.vertices()[v];
            let by = MARGIN * self.size + vertex.tol() / mm;
            let p: I3 = std::array::from_fn(|k| {
                Iv::point(vertex.p[k]) / Iv::point(mm) + Iv::point(o[k]) + Iv::new(-by, by)
            });
            let fast = sheets.iter().map(|&f| self.sheets[f].by).fold(0.0, f64::max);
            let here: V = std::array::from_fn(|k| vertex.p[k] / mm + o[k]);
            // all of one sweep: its own reading's there
            let whole = sheets.iter().all(|&f| self.one_sweep(sheets[0], f).is_some());
            if let Some(of) = self.sheets[sheets[0]].of.as_ref().filter(|_| whole) {
                if let Some(s) = self.slope(sheets, p) {
                    most = most.max(up(of.by / s));
                    continue;
                }
            }
            let normal = |f: usize| self.normal(f, p);
            let unread = || {
                let mut named: Vec<String> = sheets.iter().map(|&f| said(f)).collect();
                named.dedup();
                if let [one] = &named[..] {
                    return format!("a corner between faces {one} sweeps is not proved to stay one");
                }
                format!("the corner between {} is not proved to stay one",
                        named.join(" and "))
            };
            // the faces that run on into one another there, together, or lie in one plane and face
            // one another — a block standing on another and over its edge: of each such, any
            let mut runs: Vec<Vec<usize>> = Vec::new();
            for &f in sheets {
                let with = |r: &Vec<usize>| r.iter().any(|&g| {
                    self.one_sweep(f, g).and_then(|_| self.beside([f, g], p)).is_some_and(|c| c > SMOOTH)
                        || self.faced(f, g, here).is_some_and(|c| c[0].max(c[1]) > SMOOTH)
                });
                let (on, off): (Vec<_>, Vec<_>) = runs.into_iter().partition(with);
                runs = off;
                runs.push(on.into_iter().flatten().chain([f]).collect());
            }
            let joined = runs.iter().any(|r| r.len() > 1);
            let through = match &corners[..] {
                [(f, c)] => {
                    let line = &self.sheets[*f];
                    let (along, w) = line.corner(c, p);
                    let Key::Side { plane, about, .. } = line.key else { unreachable!("a corner's side") };
                    // the sheets the edge ends on: not the sides about it, nor its own cap, which
                    // moves along with it
                    let across: Vec<usize> = sheets.iter().copied().filter(|&g| {
                        let s = &self.sheets[g];
                        !s.beside(line) || match s.key {
                            Key::Cap(p, _) => about.is_some() || p != plane,
                            Key::Bound { .. } | Key::Cone { .. } | Key::Swept { .. } => true,
                            Key::Side { plane: p, about: a, .. } => (p, a) != (plane, about)
                                || !s.side.as_ref().is_some_and(|s| s.corners().iter().any(|d| d.id == c.id)),
                        }
                    }).collect();
                    // nor one that runs on from a side of its own, which it lies in
                    let own = |r: &&Vec<usize>| r.iter().any(|g| !across.contains(g));
                    let ends: Vec<&Vec<usize>> = runs.iter().filter(|r| !own(r)).collect();
                    match ends[..] {
                        [] => Some(w),
                        [r] => Some(r.iter().map(|&g| {
                            w + (fast + w) / least(dot3(along, normal(g)))
                        }).fold(0.0, f64::max)),
                        _ => None,
                    }
                }
                _ => None,
            };
            // else by the sheets alone, whichever of each run stands for it: from one of a run to the
            // next, what crosses both goes on nearly as it went, so they must cross it well
            let moved = through.filter(|m| m.is_finite()).or_else(|| {
                let (slack, least_cross) = if joined { (2.0, 0.1) } else { (1.0, 0.0) };
                let mut worst = 0.0f64;
                match &runs[..] {
                    [_] => worst = fast,
                    [a, b] => for (&f, &g) in a.iter().flat_map(|f| b.iter().map(move |g| (f, g))) {
                        let cross = least(root(&cross3(normal(f), normal(g))));
                        if cross <= least_cross {
                            return None;
                        }
                        worst = worst.max(fast * 2.0 / cross);
                    },
                    [a, b, c] => for &f in a {
                        for (&g, &h) in b.iter().flat_map(|g| c.iter().map(move |h| (g, h))) {
                            let n = [normal(f), normal(g), normal(h)];
                            let pairs = [cross3(n[1], n[2]), cross3(n[2], n[0]), cross3(n[0], n[1])];
                            let sum: f64 = pairs.iter().map(|x| root(x).hi()).sum();
                            let det = least(dot3(n[0], pairs[0]));
                            if det <= least_cross {
                                return None;
                            }
                            worst = worst.max(fast * sum / det);
                        }
                    },
                    _ => return None,
                }
                Some(slack * worst)
            });
            most = most.max(up(moved.filter(|m| m.is_finite()).ok_or_else(unread)?));
        }
        Ok(most)
    }

    fn meshed(&self, bar: f64) -> Result<Meshed, String> {
        let (b, mm, o) = self.faces.brep();
        let (mesh, strays) = facets::strays(b, bar, ANGULAR).map_err(|e| e.to_string())?;
        if let Stray::Open(kind) = strays.most() {
            return Err(format!("how far a mesh stands off a {kind} is not proved"));
        }
        let mut off = 0.0f64;
        for (t, &f) in mesh.tris.iter().zip(&mesh.of) {
            for &v in t {
                let p = std::array::from_fn(|k| mesh.pts[v as usize][k] / mm + o[k]);
                let d = self.sheets[f as usize].read::<f64>(p).0.abs();
                if !(d <= MARGIN * self.size) {
                    return Err(match &self.sheets[f as usize].of {
                        None => format!("the face {} is not where its profile puts it",
                                        self.faces.said(f as usize)),
                        Some(of) => format!("a face `{}` sweeps is not built where the sweep puts it", of.name),
                    });
                }
                off = off.max(d);
            }
        }
        Ok(Meshed { mesh, strays, off })
    }
}

/// How near the faces of `a` and `b` are proved to come (model units), and how much of what was
/// taken off their meshes' gap was theirs, meshed to `2^bar` millimetres.
fn proved(r: &mut Reader, a: usize, b: usize, bar: i32) -> Result<(f64, f64), String> {
    let (x, y) = (r.body(a)?, r.body(b)?);
    let (m, n) = (r.meshed(a, bar)?, r.meshed(b, bar)?);
    let ((_, mm, o), (_, ml, q)) = (x.faces.brep(), y.faces.brep());
    if mm != ml {
        return Err("the two are built in different units".into());
    }
    // the second about the first's origin
    let by: V = std::array::from_fn(|k| (q[k] - o[k]) * mm);
    let mut moved = n.mesh.clone();
    moved.pts.iter_mut().for_each(|p| (0..3).for_each(|k| p[k] += by[k]));
    let far = moved.pts.iter().chain(&m.mesh.pts).chain([&by]).flatten().fold(0.0f64, |s, x| s.max(x.abs()));
    let most = |s: &Strays| s.most().proved().expect("a body with a stray open is not meshed");
    let gap = Iv::point(apart::gap(&m.mesh, &moved));
    let err = (Iv::point(most(&m.strays)) + Iv::point(most(&n.strays)) + Iv::point(8.0 * f64::EPSILON * far))
        / Iv::point(mm)
        + Iv::point(up(x.by + y.by + m.off + n.off));
    let lower = gap / Iv::point(mm) - err;
    if lower.bounds().is_none() {
        return Err("their gap is past what a number holds".into());
    }
    Ok((lower.lo(), err.hi()))
}

/// **A length nothing exceeds, as a report says it** (§9.8, #61): two figures, rounded up, so what
/// is printed is proved too, and none finer than the doubles the drawing's numbers are.
pub fn proved_length_text(by: f64) -> String {
    let by = by.max(1e-16);
    let power = by.dlog10().floor() as i32 - 1;
    // the figures as a whole number, one more where rounding left them under it
    let mut n = (by / 10f64.dpowi(power)).ceil() as i64;
    let text = |n: i64| format!("{n}e{power}");
    while text(n).parse::<f64>().is_ok_and(|v| v < by) {
        n += 1;
    }
    let v: f64 = text(n).parse().unwrap_or(by);
    if (1e-6..1e6).contains(&v) { format!("{v}") } else { format!("{v:e}") }
}

/// Whether claim `v` of `sk`, which holds, is proved, and to what: how much nearer than was
/// measured the two solids may come.
fn certify(r: &mut Reader, c: &crate::model::SolidClaim, e: &crate::clear::GeometricEvidence)
    -> Result<f64, String>
{
    let asked = match c.requirement() {
        q if q.pressed().is_some() => {
            return Err("a clearance under none is read off points of the two".into());
        }
        SolidRequirement::Inside => 0.0,
        SolidRequirement::Clear { gap } | SolidRequirement::Fits { gap } => gap.value(),
    };
    let measured = e.measured().ok_or("nothing was measured")?;
    // two that touch have no room to prove, and none is asked (#1936)
    if let (true, Some(to)) = (asked == 0.0, e.touching()) {
        return Err(format!("no room is left to prove, the two touching: they share nothing to within {}{}",
            proved_length_text(to), r.sk.units.name()));
    }
    let (a, b) = (c.solids().0 as usize, c.solids().1 as usize);
    let (x, y) = (r.body(a)?, r.body(b)?);
    let room = measured - asked;
    let mm = x.faces.brep().1;
    // as near as was measured or nearer, and nearer than the room, and no nearer than is worth it
    let large = x.size.max(y.size) * mm;
    let finest = (large * FINEST).dlog2().floor() as i32;
    let asks = e.tolerance().unwrap_or(0.0) * 0.5 * mm;
    let asks = if asks > large * FINEST { asks.min(large * 1e-3) } else { large * 1e-4 };
    let bar = asks.min(room.max(0.0) * mm / 8.0);
    let bar = if bar > 0.0 { (bar.dlog2().floor() as i32).max(finest) } else { finest };
    let mut err = f64::INFINITY;
    for bar in std::iter::once(bar).chain((bar > finest).then_some(finest)) {
        let (lower, off) = proved(r, a, b, bar)?;
        if lower > 0.0 && lower >= asked {
            return Ok(off.max(up(measured - lower)));
        }
        err = off.max(measured - lower);
    }
    let unit = r.sk.units.name();
    Err(format!("what is left over what is asked, {}{unit}, is within the {}{unit} it is proved to",
                if room > 1e-12 * x.size { proved_length_text(room) } else { "0".into() },
                proved_length_text(err)))
}

/// Every claim about solids at the drawing's own pose that holds, proved or said why not
/// (`SolidVerdict::certified`): no verdict is changed.
pub(super) fn certify_all(sk: &Sketch, boxes: &mut Boxes, verdicts: &mut [SolidVerdict]) {
    // (with no evaluator of solids no claim holds, so there is none to prove)
    if !crate::solid::EVALUATES {
        return;
    }
    let mut r = Reader { sk, boxes, bodies: BTreeMap::new(), meshes: BTreeMap::new() };
    for (v, c) in verdicts.iter_mut().zip(&sk.solid_claims) {
        if v.outcome() != SolidOutcome::Holds {
            continue;
        }
        let Some(Ok(e)) = v.poses().first().map(SolidPose::evaluation) else { continue };
        let proving = || crate::progress::Work::proof(describe_solid_claim(sk, c), c.stmt());
        let read = crate::progress::during(proving, || certify(&mut r, c, e));
        v.certify(read);
    }
}
