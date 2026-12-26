//! **A frame along a path** (#398 C): a jointed frame whose joint is held along a path (`g
//! coincident f.axis`, `std.stations.Along`) stands where the path's parameter puts it, its pose at
//! `u` read off the path after the solve — the frame square to the path's tangent there, turned as
//! the path makes it from where the frame is drawn, its **home**.  The motion is the kernel's frame
//! carried along a curve (`brep::trajectory::Along`), by how much of the path's torsion the frame
//! turns with (the joint's ratio): **0, the rotation-minimising frame** (`std.stations.On`'s and
//! `std.stations.Minimal`'s), its axes square to the tangent turning only as the tangent does; **1,
//! the path's own frame** (`std.stations.Frenet`'s), turning with the torsion besides.
//!
//! The path is read here, the kernel's curve (`brep::trajectory::Guide`): its point and first three
//! derivatives in its own parameter (the third only for the path's own frame's rate) — a line's
//! fraction of its run, an arc's of its turn, a spline's knot parameter (in a plane, or over points
//! in space), a traced curve's formal (`crate::path`, the one reader, #645) — and bounds on its
//! first two derivatives, rigorous where they have one — a line, an arc, a polynomial spline's
//! hodographs — so its enclosures over a stretch (for `MotionBounds` and the speed bound) fail
//! closed for any other path, as a law does for a function it carries no enclosure of.
//!
//! A **named chain** of lines and arcs is a path too (#880), its number running from 0 to how many
//! links it has: its frame is the links' slides and turns, each taken up where the one before it
//! leaves the frame (`Chained`).
use crate::brep::trajectory::{Along, Extremes, Guide as Curve, Motion, Path as Carried, Piece, Pose,
                              Screw, Stretch, Trajectory};
use crate::brep::KernelError;
use crate::model::{Rail, Sketch};
use crate::path::Path;
use crate::space::{cross, norm, sub};
use std::f64::consts::TAU;

type V = [f64; 3];

impl Curve for Path {
    fn domain(&self) -> [f64; 2] {
        let (lo, hi) = Path::domain(self);
        [lo, hi]
    }
    fn jet(&self, u: f64, third: bool) -> Result<[V; 4], KernelError> {
        Path::jet(self, u, third).map_err(KernelError::failed)
    }
    fn derivative_bounds(&self) -> Option<[f64; 2]> {
        Path::derivative_bounds(self)
    }
}

/// A frame along a path as it is read: along one path, integrated or read off its derivatives, or
/// along a chain of lines and arcs, the slides and the turns it is.
#[derive(Debug)]
pub(crate) enum Guide {
    Curve(Box<Along<Path>>),
    Chain(Box<Chained>),
}

impl Carried for Guide {
    fn at(&self, u: f64) -> Result<Motion, KernelError> {
        match self {
            Guide::Curve(a) => a.at(u),
            Guide::Chain(c) => c.at(u),
        }
    }
    fn pose(&self, u: f64) -> Result<Pose, KernelError> {
        match self {
            Guide::Curve(a) => a.pose(u),
            Guide::Chain(c) => c.pose(u),
        }
    }
    fn stretch(&self, a: f64, b: f64) -> Option<Stretch> {
        match self {
            Guide::Curve(c) => c.stretch(a, b),
            Guide::Chain(c) => c.stretch(a, b),
        }
    }
}

/// How far two links of a chain a frame runs along may lean from one tangent where they meet, as a
/// sine: past it the frame would stand two ways at the joint.
pub const LEAN: f64 = 1e-8;

/// **A frame along a path, read** (`MotionDef::Guided`): the frame `frame` along the path `guide`
/// (one path, or a named chain's links), the path's own (`frenet`) or the rotation-minimising one,
/// its home where the frame's origin stands on the path.  Along a chain only the
/// rotation-minimising frame, and only where each link meets the next along one tangent.
pub(crate) fn read(sk: &Sketch, name: &str, guide: &Rail, frame: u32, frenet: bool)
    -> Result<Guide, String> {
    if guide.closed {
        return Err(format!("`{name}` rides along a closed chain, and what it sweeps along it would \
                            meet itself where it ends: ride along an open one"));
    }
    let path = guide.path(sk).map_err(|m| format!("`{name}`: {m}"))?;
    if let (Path::Chain { .. }, Some(&k)) = (&path, path.corners(LEAN).first()) {
        // (to a millionth of a unit: the solver's rounding is no place)
        let at = path.point(k).map(|x| crate::vocab::num((x * 1e6).round() / 1e6 + 0.0));
        return Err(format!("`{name}` rides along a chain whose links {k} and {} meet at an angle, \
                            at ({}, {}, {}): the frame would stand two ways there — join them \
                            along one tangent, `-> tangent`, or round the corner, `-> round(r)`",
                           k + 1.0, at[0], at[1], at[2]));
    }
    let chart = sk.frames.get(frame as usize).and_then(|f| f.chart.as_ref())
        .ok_or_else(|| format!("`{name}` has no origin to stand on its path"))?;
    let o: V = chart.o.map(|q| sk.params[q as usize].value);
    let home = path.nearest(o)?;
    let gap = norm(sub(path.jet(home, false)?[0], o));
    if gap > 1e-6 * (1.0 + norm(o)) {
        return Err(format!("`{name}` is not drawn on its path: its origin stands {} from it \
                            — draw it at its home there, `std.stations.Along(g, up: …)`",
                           crate::vocab::num(gap)));
    }
    match &path {
        Path::Chain { .. } if frenet => Err(format!("`{name}` rides along a chain as the path's \
            own frame, and a chain's links share none where they meet — a line has no centre of \
            curvature: ride along it with the rotation-minimising frame, \
            `std.stations.Along(g, up: …)`")),
        Path::Chain { links, .. } => Chained::read(links, home, name).map(|c| Guide::Chain(Box::new(c))),
        _ => Ok(Guide::Curve(Box::new(Along::from(path, home, frenet, format!("`{name}`"))?))),
    }
}

/// The constant twist a frame is carried by along `path` as its parameter runs, a line's a slide
/// and an arc's or a circle's a turn about its axis, moving nothing at 0; `None` along any other.
fn twist(path: &Path) -> Option<Screw> {
    match *path {
        Path::Line { a, d } => Some(Screw { origin: a, axis: crate::space::normalised(d)?, ratio: 0.0,
                                            advance: norm(d) * TAU }),
        Path::Arc { c, u, v, sweep, .. } => {
            Some(Screw { origin: c, axis: cross(u, v), ratio: sweep, advance: 0.0 })
        }
        Path::Circle { c, u, v, .. } => {
            Some(Screw { origin: c, axis: cross(u, v), ratio: TAU, advance: 0.0 })
        }
        _ => None,
    }
}

/// `s` run the other way.
fn undone(s: Screw) -> Screw {
    Screw { ratio: -s.ratio, advance: -s.advance, ..s }
}

/// **A frame along a chain of lines and arcs** (#880): the slide along each line and the turn about
/// each arc's axis, link `k` over `(k, k + 1)`, each taken up where the one before it leaves the
/// frame, from the home, where the frame stands as it is drawn.  Lines and arcs turn with no
/// torsion, and a chain's links meet along one tangent, so this is the rotation-minimising frame
/// itself and nothing is integrated.
#[derive(Debug)]
pub(crate) struct Chained {
    name: String,
    /// The home's place on the chain, and the point there.
    home: f64,
    origin: V,
    /// Each link's twist by its own number, and where the frame stands taken up by it: the pose at
    /// `u` on link `k` is `at` and then the twist at `u`.
    links: Vec<(Screw, Pose)>,
    /// The links as one path of pieces.
    path: Trajectory,
}

impl Chained {
    fn read(links: &[Path], home: f64, name: &str) -> Result<Chained, String> {
        let n = links.len();
        let twists = links.iter().map(twist).collect::<Option<Vec<_>>>()
            .ok_or_else(|| format!("`{name}`: a link of its chain has no length"))?;
        let at = (home.floor() as usize).min(n - 1);
        let mut taken = vec![twists[at].pose(0.0); n];
        taken[at] = twists[at].pose(-home);
        for k in at + 1..n {
            let left = taken[k - 1].then(twists[k - 1].pose(k as f64));
            taken[k] = left.then(twists[k].pose(-(k as f64)));
        }
        for k in (0..at).rev() {
            let entered = taken[k + 1].then(twists[k + 1].pose(k as f64 + 1.0));
            taken[k] = entered.then(twists[k].pose(-(k as f64 + 1.0)));
        }
        let origin = links[at].point(home - at as f64);
        let links: Vec<(Screw, Pose)> = twists.into_iter().zip(taken).collect();
        let size = links.iter().map(|(s, _)| norm(s.origin)).fold(norm(origin), f64::max);
        let path = pieces(&links, false, size).map_err(|m| format!("`{name}`: {m}"))?;
        Ok(Chained { name: name.into(), home, origin, links, path })
    }

    fn within(&self, u: f64) -> Result<f64, KernelError> {
        let n = self.links.len() as f64;
        if !(u >= -1e-12 * n && u <= n * (1.0 + 1e-12)) {
            return Err(KernelError::failed(format!("`{}` runs along its path over (0, {n}), and {u} \
                                                    is past it", self.name)));
        }
        Ok(u.clamp(0.0, n))
    }
}

/// The links as one path of pieces, undone where `back`: the frame's `at · twist(u)` undone is the
/// twist run the other way about its axis as the frame sees it, taken up where `at` undone stands.
fn pieces(links: &[(Screw, Pose)], back: bool, size: f64) -> Result<Trajectory, String> {
    let all = links.iter().enumerate().map(|(k, &(s, at))| {
        let (twist, at) = if back {
            let to = at.inverse();
            (Screw { origin: to.point(s.origin), axis: to.vector(s.axis), ..undone(s) }, to)
        } else {
            (s, at)
        };
        Piece { over: [k as f64, k as f64 + 1.0], path: Trajectory::Placed { twist, at } }
    }).collect();
    Trajectory::pieces(all, 1e-9 * (1.0 + size), 1.0 + size).map_err(|e| e.msg)
}

impl Carried for Chained {
    fn at(&self, u: f64) -> Result<Motion, KernelError> {
        self.path.at(self.within(u)?)
    }

    fn pose(&self, u: f64) -> Result<Pose, KernelError> {
        self.path.pose(self.within(u)?)
    }

    /// Read from samples a step `w` apart, every point within `|C′| w / 2` of one and every entry
    /// of the turn within `|ω| w / 2` of one's, `|C′|` and `|ω|` the most any link reached takes.
    fn stretch(&self, a: f64, b: f64) -> Option<Stretch> {
        if !(a <= b) {
            return None;
        }
        let n = self.links.len();
        let (a, b) = (a.clamp(0.0, n as f64), b.clamp(0.0, n as f64));
        let (first, last) = ((a.floor() as usize).min(n - 1), (b.floor() as usize).min(n - 1));
        let (mut speed, mut spin) = (0.0f64, 0.0f64);
        for (s, at) in &self.links[first..=last] {
            // how fast the path runs there: the frame's home point under the link's twist
            speed = speed.max(norm(s.velocity(at.point(self.origin))));
            spin = spin.max(s.ratio.abs());
        }
        let w = (b - a) / SAMPLES as f64;
        let mut seen = Extremes::new();
        for j in 0..=SAMPLES {
            let p = self.path.pose(if j == SAMPLES { b } else { a + w * j as f64 }).ok()?;
            seen.turn(&p.r);
            seen.point(p.point(self.origin));
        }
        let out = 1.0 + 1e-12;
        seen.enclosed(speed * out * w / 2.0, spin * out * w / 2.0, speed * out, spin * out, self.origin)
    }
}

/// How many steps a chain's stretch is enclosed from (`Chained::stretch`).
const SAMPLES: usize = 64;

/// **What a sweep under a frame along a path is carried along** (#880 K1), where the path is made
/// of lines and arcs: along a line the slide, along an arc or a circle the turn about its axis, and
/// along a chain the slides and turns of its links — undone where `back`, with the roll that stands
/// it where `guide` stands over `roll`.  A slide or a turn moves nothing at 0 and the frame nothing
/// at its home, so the roll is read from the home; a chain's pieces are read at its own number, and
/// one link of it alone is that link's twist.  A circle has no torsion, so its own frame and the
/// rotation-minimising one turn alike.  `None` along any other path, and where the roll runs past
/// the path's ends, where the frame stands nowhere and its reading says so.
pub(super) fn carried(guide: &Guide, back: bool, roll: [f64; 2]) -> Option<(Trajectory, [f64; 2])> {
    let within = |n: f64| roll.iter().all(|&t| (-1e-12..=n * (1.0 + 1e-12)).contains(&t));
    let from = |s: Screw, home: f64| {
        (Trajectory::Twist(if back { undone(s) } else { s }), roll.map(|t| t - home))
    };
    match guide {
        Guide::Curve(along) => {
            let path = along.guide();
            let s = twist(path).filter(|_| within(1.0))?;
            // its home, the point the frame carries to the path's start
            let start = along.pose(0.0).ok()?;
            let home = path.nearest(start.inverse().point(path.start())).ok()?;
            Some(from(s, home))
        }
        Guide::Chain(c) => {
            let n = c.links.len();
            if !within(n as f64) {
                return None;
            }
            let roll = roll.map(|t| t.clamp(0.0, n as f64));
            let at = (c.home.floor() as usize).min(n - 1);
            if roll[0].min(roll[1]) >= at as f64 && roll[0].max(roll[1]) <= at as f64 + 1.0 {
                return Some(from(c.links[at].0, c.home));
            }
            let size = c.links.iter().map(|(s, _)| norm(s.origin)).fold(norm(c.origin), f64::max);
            Some((pieces(&c.links, back, size).ok()?, roll))
        }
    }
}
