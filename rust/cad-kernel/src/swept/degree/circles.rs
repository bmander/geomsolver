//! Trims of a closed motion that are whole circles, looked for from the tool.
//!
//! A trace that stops leaves an end loose, and about loose ends what is
//! missing is found. A circle that was not found leaves none. The lines of the
//! first search miss one where a sheet lies along them: no two neighbours come
//! to both sides of a sharp ridge with one side square to the axis.
//!
//! But where a sheet can end on the tool is known at any instant: an edge at
//! its vertices, and at the contacts of its two faces. What is seen of those,
//! and how each goes round, is for the tracing.
use super::*;
use Generator::{Edge, Face};

/// The instants looked at, each a trace that the others need not find.
const INSTANTS: usize = 4;
/// The parts of an edge that a contact is looked for in.
const PARTS: usize = 32;

impl Envelope<'_> {
    pub(in crate::swept::degree) fn circles(&self) -> Vec<[Hit; 2]> {
        if !self.turns() {
            return vec![];
        }
        let [from, to] = self.span;
        let at = |k: usize| from + (to - from) * (k as f64 + 0.5) / INSTANTS as f64;
        let of = |k: usize| {
            let Ok(m) = self.path.at(at(k)) else { return vec![] };
            let mut out = self.vertex_starts(at(k), m);
            out.extend((0..self.edges.len()).flat_map(|i| self.contact_starts(i, at(k), m)));
            out
        };
        crate::util::par::indices(INSTANTS, of).into_iter().flatten().collect()
    }

    /// The edges that sweep a sheet on to one vertex, two and two.
    fn vertex_starts(&self, t: f64, m: Motion) -> Vec<[Hit; 2]> {
        let mut at: Vec<Vec<Hit>> = vec![vec![]; self.tool.vertices().len()];
        for (i, &id) in self.edges.iter().enumerate() {
            let e = self.tool.edge(id);
            if e.v[0] == e.v[1] || !matches!(e.curve, EdgeCurve::Curve(_)) {
                continue;
            }
            for k in 0..2 {
                let p = self.tool.vertex(e.v[k]).p;
                at[e.v[k].index()].extend(self.rim_witness(i, e.t[k], t, m, p));
            }
        }
        let pairs = |hits: Vec<Hit>| {
            let two = (0..hits.len()).flat_map(|b| (0..b).map(move |a| [a, b]));
            two.map(|p| p.map(|k| hits[k])).collect::<Vec<_>>()
        };
        at.into_iter().flat_map(pairs).collect()
    }

    /// Where the contacts of the two faces of an edge come to it.
    fn contact_starts(&self, i: usize, t: f64, m: Motion) -> Vec<[Hit; 2]> {
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else { return vec![] };
        let place = |k: usize| e.t[0] + (e.t[1] - e.t[0]) * k as f64 / PARTS as f64;
        let mut out = vec![];
        for side in self.tool.edge_uses(id) {
            let j = side.face.index();
            let f = self.tool.face(side.face);
            let pcurve = &f.loops[side.lp][side.at].pcurve;
            let place_on = |u: f64| pcurve.at(u, e, &f.surface, self.tool.vertices());
            let normal = |u: f64| f.surface.normal(place_on(u));
            let speed = |u: f64| Some(dot(normal(u)?, Twist::body(m).velocity(c.point(u))));
            let read: Vec<Option<f64>> = (0..=PARTS).map(|k| speed(place(k))).collect();
            for k in 0..PARTS {
                let (Some(x), Some(y)) = (read[k], read[k + 1]) else { continue };
                if (x > 0.) == (y > 0.) {
                    continue;
                }
                let u = place(k) + (place(k + 1) - place(k)) * x / (x - y);
                let Some(n) = normal(u) else { continue };
                let n = scale(m.vector(n), if f.reversed { -1. } else { 1. });
                let point = m.point(c.point(u));
                let args = [u, 0., t];
                let edge = Hit { generator: Edge(i), args, normal: n, point, distance: 0. };
                let [a, b] = place_on(u);
                out.push([edge, Hit { generator: Face(j), args: [a, b, t], ..edge }]);
            }
        }
        out
    }
}
