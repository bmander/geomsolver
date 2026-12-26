//! Classify parameters against the face's own trim curves, including
//! holes. Bracket each ordinate crossing on one monotone piece, then
//! refine on the original pcurve when its abscissa is in doubt.
use super::*;
use crate::topo::Coedge;
use crate::util::bvh::{Bounds, Bvh};

struct Piece<'a> {
    side: &'a Coedge,
    span: [f64; 2],
    ends: [Uv; 2],
}

pub(in crate::swept) struct Domain<'a> {
    pub lo: Uv,
    pub hi: Uv,
    arcs: Vec<Piece<'a>>,
    crossings: Option<Bvh<2>>,
}

fn at(b: &Brep, i: usize, c: &Coedge, t: f64) -> Uv {
    c.pcurve
        .at(t, b.edge(c.edge), &b.faces()[i].surface, b.vertices())
}

impl<'a> Domain<'a> {
    pub fn new(b: &'a Brep, i: usize) -> Self {
        let mut d = Self {
            lo: [f64::INFINITY; 2],
            hi: [f64::NEG_INFINITY; 2],
            arcs: Vec::new(),
            crossings: None,
        };
        for wire in &b.faces()[i].loops {
            let mut endpoints = Vec::new();
            for c in wire {
                let first = d.arcs.len();
                let e = b.edge(c.edge);
                let mut breaks = vec![e.t[0]];
                if let EdgeCurve::Curve(curve) = &e.curve {
                    breaks.extend(curve.breaks(e.t));
                }
                breaks.push(e.t[1]);
                let mut t = e.t[0];
                let surface = &b.faces()[i].surface;
                let eval = |t| {
                    c.pcurve
                        .at_and_derivative_from(t, e, surface, b.vertices(), None)
                };
                let (mut p, mut dp) = eval(t);
                for w in breaks.windows(2) {
                    let n = if matches!(c.pcurve, crate::topo::Pcurve::Line { .. }) {
                        1
                    } else {
                        16
                    };
                    for k in 1..=n {
                        let v = if k == n {
                            w[1]
                        } else {
                            w[0] + (w[1] - w[0]) * k as f64 / n as f64
                        };
                        let (q, dq) = eval(v);
                        // A coordinate can attain its maximum arbitrarily
                        // close to an end, with the midpoint still between
                        // the two endpoint values. Isolate sign changes of
                        // each derivative before using endpoint bounds.
                        let mut cuts = [v; 2];
                        for axis in 0..2 {
                            let a = dp[axis];
                            let z = dq[axis];
                            if a * z < 0.
                                && (v - t) * (a.abs() + z.abs()) > 1e-13 * (1. + q[axis].abs())
                            {
                                let (mut l, mut r) = (t, v);
                                for _ in 0..44 {
                                    let m = (l + r) * 0.5;
                                    if m == l || m == r {
                                        break;
                                    }
                                    let slope =
                                        c.pcurve.derivative(m, e, surface, b.vertices())[axis];
                                    if (slope > 0.) == (a > 0.) {
                                        l = m
                                    } else {
                                        r = m
                                    }
                                }
                                cuts[axis] = (l + r) * 0.5;
                            }
                        }
                        cuts.sort_by(f64::total_cmp);
                        for u in cuts {
                            if u > t && u < v {
                                let x = at(b, i, c, u);
                                d.split(
                                    b,
                                    i,
                                    Piece {
                                        side: c,
                                        span: [t, u],
                                        ends: [p, x],
                                    },
                                    0,
                                );
                                t = u;
                                p = x;
                            }
                        }
                        d.split(
                            b,
                            i,
                            Piece {
                                side: c,
                                span: [t, v],
                                ends: [p, q],
                            },
                            0,
                        );
                        t = v;
                        p = q;
                        dp = dq;
                    }
                }
                let mut pair = [(first, 0), (d.arcs.len() - 1, 1)];
                if c.reversed {
                    pair.swap(0, 1);
                }
                endpoints.push(pair);
            }
            d.close_roundoff(&endpoints);
        }
        // Index exactly the endpoint tests below, *after* both sides of
        // each shared vertex have been reconciled. This is a broad phase
        // for the parity test, independent of the shape of the pcurve.
        // A single BVH leaf would cost more than scanning the pieces.
        if d.arcs.len() > 8
            && d.arcs
                .iter()
                .all(|p| p.ends.iter().flatten().all(|x| x.is_finite()))
        {
            d.crossings = Some(Bvh::new(d.arcs.iter().map(|p| {
                let [a, z] = p.ends;
                Bounds {
                    lo: [a[0].min(z[0]), a[1].min(z[1])],
                    hi: [a[0].max(z[0]), a[1].max(z[1])],
                }
            })));
        }
        d
    }

    // A ray crossing a shared ordinate must see the very same
    // vertex from both sides. Even sin(2π) and sin(0) can otherwise
    // differ enough to classify the centre of a disk as exterior.
    // Reconcile roundoff only between consecutive coedges, preserving
    // the two distinct parameter values across a periodic cut.
    fn close_roundoff(&mut self, endpoints: &[[(usize, usize); 2]]) {
        for (j, pair) in endpoints.iter().enumerate() {
            let (i, a) = pair[1];
            let (k, b) = endpoints[(j + 1) % endpoints.len()][0];
            let p = self.arcs[i].ends[a];
            let q = self.arcs[k].ends[b];
            if (0..2).all(|axis| {
                let scale = self.lo[axis].abs().max(self.hi[axis].abs());
                (p[axis] - q[axis]).abs() <= 128. * f64::EPSILON * scale
            }) {
                self.arcs[i].ends[a] = q;
            }
        }
    }

    fn split(&mut self, b: &Brep, i: usize, p: Piece<'a>, depth: usize) {
        let [l, r] = p.span;
        let [a, z] = p.ends;
        let t = (l + r) * 0.5;
        let m = at(b, i, p.side, t);
        if depth < 18
            && (0..2).any(|k| {
                (m[k] - a[k].max(z[k])).max(a[k].min(z[k]) - m[k]) > 1e-11 * (1. + m[k].abs())
            })
        {
            self.split(
                b,
                i,
                Piece {
                    side: p.side,
                    span: [l, t],
                    ends: [a, m],
                },
                depth + 1,
            );
            self.split(
                b,
                i,
                Piece {
                    side: p.side,
                    span: [t, r],
                    ends: [m, z],
                },
                depth + 1,
            );
            return;
        }
        for k in 0..2 {
            self.lo[k] = self.lo[k].min(a[k]).min(z[k]).min(m[k]);
            self.hi[k] = self.hi[k].max(a[k]).max(z[k]).max(m[k]);
        }
        self.arcs.push(p)
    }
    /// Whether a point not in the domain is plainly out of it, and not by
    /// rounding: nor is any corner of a small box about it.
    pub fn beyond(&self, b: &Brep, i: usize, uv: Uv) -> bool {
        let room = [0, 1].map(|k| 1e-7 * (self.hi[k] - self.lo[k]));
        (0..2).any(|k| uv[k] < self.lo[k] - room[k] || uv[k] > self.hi[k] + room[k])
            || (0..4).all(|j| {
                let side = |k: usize| if j >> k & 1 == 0 { -room[k] } else { room[k] };
                !self.contains(b, i, [uv[0] + side(0), uv[1] + side(1)])
            })
    }
    pub fn contains(&self, b: &Brep, i: usize, [x, y]: Uv) -> bool {
        let mut inside = false;
        let room = 1e-8 * (self.hi[0] - self.lo[0]);
        let mut visit = |p: &Piece| {
            let [a, z] = p.ends;
            if (a[1] > y) == (z[1] > y) || a[0].max(z[0]) < x {
                return;
            }
            if a[0].min(z[0]) > x {
                inside = !inside;
                return;
            }
            let [mut l, mut r] = p.span;
            let mut q = a;
            // The piece is monotone, so the crossing lies between the
            // abscissas of the bracket's ends. It is not followed down
            // once x is plainly outside them. See lean/TrimSide.lean.
            let mut ends = [a[0], z[0]];
            for _ in 0..42 {
                let m = 0.5 * (l + r);
                q = at(b, i, p.side, m);
                if (q[1] > y) == (a[1] > y) {
                    l = m;
                    ends[0] = q[0]
                } else {
                    r = m;
                    ends[1] = q[0]
                }
                if ends[0].min(ends[1]) > x + room || ends[0].max(ends[1]) < x - room {
                    break;
                }
            }
            if q[0] > x {
                inside = !inside
            }
        };
        if let Some(tree) = &self.crossings {
            // (a.y > y) XOR (z.y > y) is precisely min <= y < max.
            // Equality at the rightmost x still requires the original
            // curve test. Order is immaterial for parity.
            tree.query(
                |r| r.lo[1] <= y && y < r.hi[1] && x <= r.hi[0],
                |j| visit(&self.arcs[j]),
            );
        } else {
            self.arcs.iter().for_each(visit);
        }
        inside
    }
}

#[test]
fn indexed_parity_matches_scan_at_trim_vertices() {
    use crate::build;
    let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
    let mut profile = disc(5.);
    profile.loops.extend(disc(2.).loops);
    let b = build::prism(&profile, -1., 1.).unwrap();
    let mut checked = 0;
    for (i, face) in b.faces().iter().enumerate() {
        if face.loops.len() != 2 {
            continue;
        }
        let mut d = Domain::new(&b, i);
        let mut queries = Vec::new();
        for arc in &d.arcs {
            for [x, y] in arc.ends {
                for u in [x.next_down(), x, x.next_up(), d.lo[0]] {
                    for v in [y.next_down(), y, y.next_up()] {
                        queries.push([u, v]);
                    }
                }
            }
        }
        let tree = d.crossings.take().expect("indexed cap");
        let scan: Vec<_> = queries.iter().map(|&uv| d.contains(&b, i, uv)).collect();
        d.crossings = Some(tree);
        for (uv, expected) in queries.into_iter().zip(scan) {
            assert_eq!(d.contains(&b, i, uv), expected, "face {i}, {uv:?}");
        }
        checked += 1;
    }
    assert_eq!(checked, 2);
}
