//! Strict separation of finite edge and wall pieces for arrangement.
//! See lean/RuledSeparation.lean. Candidate axes are guesses only.
//! The decision uses outward enclosures of every projected control.
use super::{Curve, Meets, Surface, Tol};
use crate::enclose::{Enclosed, I3};
use crate::family::{Rail, Rim, Run, Sheet};
use crate::geom::{Box3, V};
use crate::util::interval::Iv;
use crate::util::space::{cross, sub};
use std::sync::OnceLock;

type RailNet = [I3; 6];

// Five times the Bernstein controls on [0,1] for a quintic in x=2t-1.
const ROWS: [[f64; 6]; 6] = [
    [5., -5., 5., -5., 5., -5.],
    [5., -3., 1., 1., -3., 5.],
    [5., -1., -1., 1., 1., -5.],
    [5., 1., -1., -1., 1., 5.],
    [5., 3., 1., -1., -3., -5.],
    [5., 5., 5., 5., 5., 5.],
];

fn rail_net(sheet: &Sheet, j: usize, u: f64) -> RailNet {
    let c = sheet.coefficients(j);
    // The polynomial domain is [-1,1] in exact arithmetic. Cover
    // the rounded midpoint and half-width used by Stations::weights_to
    // as well. Substitute x = radius * (2t-1) in the power basis.
    let [a, b] = sheet.stations.spans[j];
    let x = (Iv::new(a, b) - Iv::point((a + b) / 2.)) / Iv::point((b - a) / 2.);
    let radius = Iv::point(x.mag().max(1.));
    let mut scale = Iv::point(1.);
    let power: [I3; 6] = std::array::from_fn(|k| {
        let row = std::array::from_fn(|i| {
            let (a, b) = (c[i][k], c[3 + i][k]);
            let value = if u == 0. {
                a
            } else if u == 1. {
                b
            } else {
                a + (b - a).times(u)
            };
            value * scale
        });
        scale = scale * radius;
        row
    });
    ROWS.map(|row| {
        std::array::from_fn(|i| {
            (0..6).fold(Iv::point(0.), |sum, k| sum + power[k][i].times(row[k])) / Iv::point(5.)
        })
    })
}

struct Hull {
    poles: Vec<I3>,
    bounds: I3,
}
impl Hull {
    fn new(poles: Vec<I3>) -> Self {
        let bounds =
            std::array::from_fn(|k| poles.iter().skip(1).fold(poles[0][k], |a, p| a.hull(p[k])));
        Self { poles, bounds }
    }
    fn at(&self, i: usize) -> V {
        self.poles[i].map(Iv::mid)
    }
    fn project(&self, n: V) -> Iv {
        let dot = |p: I3| p[0].times(n[0]) + p[1].times(n[1]) + p[2].times(n[2]);
        self.poles
            .iter()
            .skip(1)
            .fold(dot(self.poles[0]), |a, p| a.hull(dot(*p)))
    }
}

fn line(sheet: &Sheet) -> bool {
    matches!(sheet.run, Run::Line) && !sheet.closed && !sheet.is_ring()
}
fn edge_hulls(curve: &Curve, t: [f64; 2]) -> Option<Vec<Hull>> {
    if !(t[0] < t[1] && t.iter().all(|x| x.is_finite())) {
        return None;
    }
    if let Some(r) = curve.defined::<Rim>() {
        let [a, b] = r.sheet.span();
        if !line(&r.sheet) || !(a <= r.s && r.s <= b) {
            return None;
        }
        let poles = t.map(|u| r.sheet.enclose([[u, u], [r.s, r.s]]).at);
        return Some(vec![Hull::new(poles.into())]);
    }
    let r = curve.defined::<Rail>()?;
    let [a, b] = r.sheet.span();
    if !line(&r.sheet) || !(a <= t[0] && t[1] <= b && r.u.is_finite()) {
        return None;
    }
    // Keeping whole incident pieces (including both sides at a join)
    // can only make the separation test more conservative.
    let spans = &r.sheet.stations.spans;
    let first = spans.partition_point(|s| s[1] < t[0]);
    let end = spans.partition_point(|s| s[0] <= t[1]);
    (first < end).then(|| {
        (first..end)
            .map(|j| Hull::new(rail_net(&r.sheet, j, r.u).into()))
            .collect()
    })
}
fn wall_hulls(surface: &Surface) -> Option<Vec<Hull>> {
    let sheet = surface.defined::<Sheet>()?;
    if !line(sheet) {
        return None;
    }
    Some(
        (0..sheet.stations.spans.len())
            .map(|j| {
                let mut poles = Vec::with_capacity(12);
                poles.extend(rail_net(sheet, j, 0.));
                poles.extend(rail_net(sheet, j, 1.));
                Hull::new(poles)
            })
            .collect(),
    )
}

fn apart(a: Iv, b: Iv, pad: f64) -> bool {
    (a - b).lo() > pad || (b - a).lo() > pad
}
fn separate(edge: &Hull, wall: &Hull, pad: f64) -> bool {
    if (0..3).any(|k| apart(edge.bounds[k], wall.bounds[k], pad)) {
        return true;
    }
    let along = sub(edge.at(edge.poles.len() - 1), edge.at(0));
    let across = sub(wall.at(6), wall.at(0));
    let travel = sub(wall.at(5), wall.at(0));
    let normal = cross(across, travel);
    // Chord and ruling give a useful normal even for a skew pair.
    // Further axes handle coplanar and nearly parallel pieces.
    [
        cross(along, across),
        normal,
        cross(along, travel),
        cross(normal, along),
        cross(normal, across),
        cross(normal, travel),
    ]
    .into_iter()
    .any(|axis| {
        let [x, y, z] = axis.map(|x| Iv::point(x.abs()));
        let slack = (x + y + z).times(pad).hi();
        slack.is_finite() && apart(edge.project(axis), wall.project(axis), slack)
    })
}

// Instances belong to a single arrangement. The hull covers the
// original wall. The search may read a restriction of that wall.
pub(crate) struct Edge<'a> {
    curve: &'a Curve,
    span: [f64; 2],
    hulls: OnceLock<Option<Vec<Hull>>>,
    clips: OnceLock<Vec<I3>>,
}
pub(crate) struct Face<'a> {
    surface: &'a Surface,
    hulls: OnceLock<Option<Vec<Hull>>>,
}
impl<'a> Face<'a> {
    pub(crate) fn new(surface: &'a Surface) -> Self {
        Self {
            surface,
            hulls: OnceLock::new(),
        }
    }
}
impl<'a> Edge<'a> {
    pub(crate) fn new(curve: &'a Curve, span: [f64; 2]) -> Self {
        Self {
            curve,
            span,
            hulls: OnceLock::new(),
            clips: OnceLock::new(),
        }
    }
    fn clear(&self, face: &Face<'_>, pad: f64) -> bool {
        if !(pad.is_finite() && pad >= 0.) || face.surface.defined::<Sheet>().is_none() {
            return false;
        }
        let Some(edges) = self.hulls.get_or_init(|| edge_hulls(self.curve, self.span)) else {
            return false;
        };
        let Some(walls) = face.hulls.get_or_init(|| wall_hulls(face.surface)) else {
            return false;
        };
        edges
            .iter()
            .all(|e| walls.iter().all(|w| separate(e, w, pad)))
    }
    pub(crate) fn misses(&self, face: &Face<'_>, tol: Tol, grow: f64) -> bool {
        self.clear(face, (Iv::point(grow) + Iv::point(tol.on_curve())).hi())
    }
    pub(crate) fn within(
        &self,
        t: [f64; 2],
        surface: &Surface,
        tol: Tol,
        bx: Box3,
        grow: f64,
    ) -> Meets {
        if t != self.span {
            return super::curve_surface_within(self.curve, t, surface, tol, bx, grow);
        }
        super::within(self.curve, t, surface, tol, bx, grow, Some(&self.clips))
    }
}

/// Whether projections prove the entire finite edge farther than
/// `pad` from every ruling. False includes all inconclusive inputs.
pub fn separated(curve: &Curve, t: [f64; 2], surface: &Surface, pad: f64) -> bool {
    Edge::new(curve, t).clear(&Face::new(surface), pad)
}
