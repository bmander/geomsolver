//! An independent check of the tumbling Benchy's swept shell, by sampling.
//! cargo run --release --example swept_check -- \
//!     BOAT.json SHELL.(json|step) [SCALE] [CHECKS] [FACE] [SEED]
//! SCALE multiplies the sample counts (1 by default). CHECKS is any of the letters
//! d (distance self test), b (boundary), e (envelope), m (membership), v (volume), l (loops).
//! FACE, the index or the name of a face of the shell, keeps b to that face, 4000 SCALE points;
//! "" is every face. SEED, a whole number, 0 by default, draws other samples.
//!
//! For a point p let phi(p) be the least over t in [0, 1] of the signed distance from the point
//! carried back by the motion to the boat, negative inside. p is in the sweep iff phi(p) <= 0.
//!
//! * b: phi at points of every face, edge and vertex of the shell. phi > 0 is exactly the
//!   distance from p to the swept solid. phi < 0 says p is at least |phi| inside it, a LOWER bound
//!   on the error, so there a point outside is sought within h = 1e-3 mm of p: the ball between
//!   them then holds points of both sides, and so a true boundary point.
//! * e: the converse. Points of the boat's own faces and edges are carried to the poses where they
//!   graze (and to both ends); those no other pose covers are on the true boundary, found with no
//!   use of the shell, and their distance to it is read.
//! * m: membership by phi against membership in the shell, at points through the box and at
//!   offsets of 5e-3 and 2e-2 mm from the shell.
//! * v: the volume by a jittered grid of points tested by phi alone.
//! * l: where a loop of a face crosses itself, read at eight points of every span of its curves.
//!   phi cannot see this: a sliver covered the wrong way round still lies on the boundary. The
//!   width is the most the sides of the thinner part cut off stand apart, in mm: no less than
//!   what is covered wrongly, and more where that part holds a spike.
//!
//! What this does not prove: it samples. A defect smaller than the spacing of the samples can be
//! missed. The least over t is certified by a speed bound (read from differences of the path, with
//! a margin) down to steps of 7.9e-7 in t; within a step it is a golden section from each local
//! minimum of the samples. A dip between two samples is missed by at most the way the carried
//! point goes in half a step, which is printed. phi errs upwards by that, never below the truth.
//!
//! Found of the shells built at e42a7f57 (1664 faces) and 57210b4 (1699): within 4e-4 mm wherever
//! sampled but on the first of the two faces called `Face(780)`, the stern (1641 of the one, 1676
//! of the other). There the shell runs flat over dimples left between the passes of the
//! lettering, up to 5.0e-3 mm deep in the one and 4.1e-3 in the other (at
//! [194.2330, 107.8119, 84.4610] and [200.1600, 108.0925, 83.2542]).
//! Of the shell built at 9fc4bb926 (1839 faces): nothing above 1e-3 mm, the most 2.8e-4, by b, e
//! and m at SCALE 1, SEED 3, and by 50 points on every face but a sliver of 2e-5 mm^2.
//!
//! A sliver, a fold or a wavy edge can mislead this checker too: an outlier is read again by a
//! plain scan and by the kernel's query, and is no finding until they agree.
//!
//! Nothing of `src/swept` is used but the reader of the JSON. The pose is written here again and
//! compared with `Trajectory`. The signed distance is this file's: a triangle tree gives a coarse
//! value and seeds, Newton feet on the exact surfaces and edge curves the fine one. The kernel
//! gives the evaluators of surfaces and curves and the mesh, which is checked closed, and
//! whose sag is measured, not taken as stated.
use cad_kernel::{
    geom::Curve,
    mesh,
    swept::dump,
    topo::{Brep, Coedge, EdgeCurve},
    trajectory::Trajectory,
    util::{par, space::*},
    Located, Surface,
};
use std::{collections::BTreeMap, f64::consts::*, sync::OnceLock, time::Instant};

type P = [f64; 3];
const O: P = [0., 0., 15.];
const C: [P; 4] = [[0., 0., 15.], [80., 0., 15.], [120., 80., 75.], [200., 80., 75.]];
const CLAIM: f64 = 1e-3;
/// Below this coarse distance the exact one is read.
const NEAR: f64 = 0.15;
/// The finest step in t of the certified search: the steps are thirds of 1/64, and end at 7.9e-7.
const STEP: f64 = 1e-6;

// ---- the motion, from its description ----------------------------------------------------------

#[derive(Clone, Copy)]
struct At {
    r: [P; 3],
    c: P,
}

/// Turns by 360 t about x, then 180 t about y, then 90 t about z, through O carried to c(t).
fn at(t: f64) -> At {
    let ((sx, cx), (sy, cy), (sz, cz)) =
        ((TAU * t).sin_cos(), (PI * t).sin_cos(), (FRAC_PI_2 * t).sin_cos());
    // Rz Ry Rx, by rows
    let r = [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ];
    let s = 1. - t;
    let w = [s * s * s, 3. * s * s * t, 3. * s * t * t, t * t * t];
    At { r, c: std::array::from_fn(|k| (0..4).map(|i| w[i] * C[i][k]).sum()) }
}
impl At {
    fn turn(&self, v: P) -> P {
        self.r.map(|r| dot(r, v))
    }
    fn go(&self, p: P) -> P {
        add(self.turn(sub(p, O)), self.c)
    }
    fn back(&self, p: P) -> P {
        let d = sub(p, self.c);
        std::array::from_fn(|k| O[k] + (0..3).map(|i| self.r[i][k] * d[i]).sum::<f64>())
    }
}

// ---- a box tree --------------------------------------------------------------------------------

struct Node {
    lo: P,
    hi: P,
    /// A leaf's items [a, b), or its two children.
    a: u32,
    b: u32,
    leaf: bool,
}
struct Tree {
    nodes: Vec<Node>,
    items: Vec<u32>,
}
impl Tree {
    fn new(boxes: &[(P, P)]) -> Tree {
        let mut t = Tree { nodes: vec![], items: (0..boxes.len() as u32).collect() };
        t.split(boxes, 0, boxes.len());
        t
    }
    fn split(&mut self, boxes: &[(P, P)], a: usize, b: usize) -> u32 {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        let (mut cl, mut ch) = (lo, hi);
        for &i in &self.items[a..b] {
            let (l, h) = boxes[i as usize];
            for k in 0..3 {
                lo[k] = lo[k].min(l[k]);
                hi[k] = hi[k].max(h[k]);
                cl[k] = cl[k].min(l[k] + h[k]);
                ch[k] = ch[k].max(l[k] + h[k]);
            }
        }
        let me = self.nodes.len();
        self.nodes.push(Node { lo, hi, a: a as u32, b: b as u32, leaf: true });
        if b - a > 4 {
            let k = (0..3).max_by(|&i, &j| (ch[i] - cl[i]).total_cmp(&(ch[j] - cl[j]))).unwrap();
            let mid = (a + b) / 2;
            let key = |i: &u32| boxes[*i as usize].0[k] + boxes[*i as usize].1[k];
            self.items[a..b].select_nth_unstable_by(mid - a, |i, j| key(i).total_cmp(&key(j)));
            let l = self.split(boxes, a, mid);
            let r = self.split(boxes, mid, b);
            let n = &mut self.nodes[me];
            (n.a, n.b, n.leaf) = (l, r, false);
        }
        me as u32
    }
    fn gap(&self, n: u32, p: P) -> f64 {
        let n = &self.nodes[n as usize];
        (0..3).map(|k| (n.lo[k] - p[k]).max(p[k] - n.hi[k]).max(0.).powi(2)).sum()
    }
    /// The item of least squared distance, below `most`.
    fn nearest(&self, p: P, mut most: f64, d2: impl Fn(u32) -> f64) -> Option<(u32, f64)> {
        let mut found = None;
        let mut stack = vec![(self.gap(0, p), 0u32)];
        while let Some((g, n)) = stack.pop() {
            if g >= most {
                continue;
            }
            let n = &self.nodes[n as usize];
            if n.leaf {
                for &i in &self.items[n.a as usize..n.b as usize] {
                    let d = d2(i);
                    if d < most {
                        most = d;
                        found = Some((i, d));
                    }
                }
            } else {
                let (a, b) = ((self.gap(n.a, p), n.a), (self.gap(n.b, p), n.b));
                stack.extend(if a.0 < b.0 { [b, a] } else { [a, b] });
            }
        }
        found
    }
    fn within(&self, p: P, r: f64, mut see: impl FnMut(u32)) {
        let mut stack = vec![0u32];
        while let Some(n) = stack.pop() {
            if self.gap(n, p) > r * r {
                continue;
            }
            let n = &self.nodes[n as usize];
            if n.leaf {
                self.items[n.a as usize..n.b as usize].iter().for_each(|&i| see(i));
            } else {
                stack.extend([n.a, n.b]);
            }
        }
    }
    /// Items whose boxes a ray from p along d meets.
    fn along(&self, p: P, d: P, mut see: impl FnMut(u32)) {
        let mut stack = vec![0u32];
        while let Some(n) = stack.pop() {
            let n = &self.nodes[n as usize];
            let (mut a, mut b) = (0f64, f64::MAX);
            for k in 0..3 {
                let (s, e) = ((n.lo[k] - 1e-9 - p[k]) / d[k], (n.hi[k] + 1e-9 - p[k]) / d[k]);
                a = a.max(s.min(e));
                b = b.min(s.max(e));
            }
            if a > b {
                continue;
            }
            if n.leaf {
                self.items[n.a as usize..n.b as usize].iter().for_each(|&i| see(i));
            } else {
                stack.extend([n.a, n.b]);
            }
        }
    }
}

/// The nearest point of a triangle by its weights, and the part it is on: 0 inside, 1 to 3 the
/// side from corner i - 1, 4 to 6 the corner i - 4. (Ericson's regions.)
fn on_triangle(p: P, [a, b, c]: [P; 3]) -> (P, u8) {
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0. && d2 <= 0. {
        return (a, 4);
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0. && d4 <= d3 {
        return (b, 5);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        return (add(a, scale(ab, d1 / (d1 - d3))), 1);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0. && d5 <= d6 {
        return (c, 6);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        return (add(a, scale(ac, d2 / (d2 - d6))), 3);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && d4 - d3 >= 0. && d5 - d6 >= 0. {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (add(b, scale(sub(c, b), w)), 2);
    }
    let s = 1. / (va + vb + vc);
    (add(a, add(scale(ab, vb * s), scale(ac, vc * s))), 0)
}

fn on_segment(p: P, a: P, b: P) -> (f64, f64) {
    let d = sub(b, a);
    let w = (dot(sub(p, a), d) / dot(d, d).max(1e-300)).clamp(0., 1.);
    (w, distance_squared(p, add(a, scale(d, w))))
}

// ---- the signed distance to a B-rep ------------------------------------------------------------

struct Seg {
    edge: u32,
    t: [f64; 2],
    p: [P; 2],
}
/// A face's corner at a vertex: the tangents in and out along its loop and its outward normal.
struct Corner {
    face: u32,
    into: P,
    out: P,
    n: P,
}
struct Solid {
    b: Brep,
    sag: f64,
    /// Each face's own sag, by the same measure.
    sags: Vec<f64>,
    pts: Vec<P>,
    tris: Vec<[u32; 3]>,
    of: Vec<u32>,
    /// Each triangle's normal, its sides' and its corners' pseudonormals.
    normals: Vec<[P; 7]>,
    seeds: Vec<[f64; 2]>,
    tree: Tree,
    segs: Vec<Seg>,
    lines: Tree,
    corners: Vec<Vec<Corner>>,
    /// Each edge's uses: the face, against the edge, and the use's place.
    uses: Vec<Vec<(u32, bool, [usize; 2])>>,
    range: Vec<Option<[[f64; 2]; 2]>>,
}
#[derive(Clone, Copy, Debug)]
struct Hit {
    d: f64,
    foot: P,
    /// ('f', face), ('e', edge) or ('v', vertex).
    on: (char, u32),
    n: P,
}

fn normal(s: &Surface, uv: [f64; 2], reversed: bool) -> P {
    let (_, u, v) = s.d1(uv);
    let n = normalised(cross(u, v)).unwrap_or([0.; 3]);
    if reversed { scale(n, -1.) } else { n }
}

impl Solid {
    fn new(b: Brep, bar: f64) -> Result<Solid, String> {
        let m = match mesh::mesh(&b, bar, 0.15) {
            Ok(m) => m,
            Err(e) => {
                println!("  the mesher refuses the whole: {e}");
                by_faces(&b, bar)
            }
        };
        let tri = |i: usize| m.tris[i].map(|k| m.pts[k as usize]);
        let area: Vec<P> = (0..m.tris.len())
            .map(tri)
            .map(|[a, b, c]| cross(sub(b, a), sub(c, a)))
            .collect();
        let flat: Vec<P> = area.iter().map(|&n| normalised(n).unwrap_or([0.; 3])).collect();
        // closed: every side is used once each way
        let mut sides: BTreeMap<(u32, u32), Vec<u32>> = BTreeMap::new();
        let mut round = vec![[0.; 3]; m.pts.len()];
        for (i, t) in m.tris.iter().enumerate() {
            for k in 0..3 {
                let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                sides.entry((a, b)).or_default().push(i as u32);
                let [p, q, r] = [a, b, c].map(|j| m.pts[j as usize]);
                let (x, y) = (sub(q, p), sub(r, p));
                let w = norm(cross(x, y)).atan2(dot(x, y));
                round[a as usize] = add(round[a as usize], scale(flat[i], w));
            }
        }
        let open = sides
            .iter()
            .filter(|(&(a, b), v)| v.len() != sides.get(&(b, a)).map_or(0, |w| w.len()))
            .count();
        let normals = (0..m.tris.len())
            .map(|i| {
                let t = m.tris[i];
                let side = |k: usize| {
                    let of = sides.get(&(t[(k + 1) % 3], t[k]));
                    of.into_iter().flatten().fold(flat[i], |n, &j| add(n, flat[j as usize]))
                };
                let c = |k: usize| round[t[k] as usize];
                [flat[i], side(0), side(1), side(2), c(0), c(1), c(2)]
            })
            .collect();
        // each triangle's middle on its surface, a seed for the feet
        let read = par::indices(m.tris.len(), |i| {
            let [a, b1, c] = tri(i);
            let mid = scale(add(a, add(b1, c)), 1. / 3.);
            let s = &b.faces()[m.of[i] as usize].surface;
            let uv = s.inverse(mid);
            (uv, distance(s.point(uv), mid))
        });
        let boxes: Vec<(P, P)> = (0..m.tris.len()).map(|i| hull(&tri(i))).collect();
        let mut segs = vec![];
        for (e, edge) in b.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &edge.curve else { continue };
            let mut ts = vec![edge.t[0]];
            let mut cuts = c.breaks(edge.t);
            cuts.push(edge.t[1]);
            for hi in cuts {
                let lo = *ts.last().unwrap();
                halve(&|t| c.point(t), [lo, hi], [c.point(lo), c.point(hi)], bar / 4., 0, &mut ts);
            }
            for w in ts.windows(2).filter(|w| w[1] > w[0]) {
                segs.push(Seg {
                    edge: e as u32,
                    t: [w[0], w[1]],
                    p: [c.point(w[0]), c.point(w[1])],
                });
            }
        }
        let lines = Tree::new(&segs.iter().map(|s| hull(&s.p)).collect::<Vec<_>>());
        let mut uses = vec![vec![]; b.edges().len()];
        let mut corners: Vec<Vec<Corner>> = (0..b.vertices().len()).map(|_| vec![]).collect();
        for (fi, f) in b.faces().iter().enumerate() {
            for (li, l) in f.loops.iter().enumerate() {
                for (ci, c) in l.iter().enumerate() {
                    uses[c.edge.index()].push((fi as u32, c.reversed, [li, ci]));
                }
                let real: Vec<_> = l
                    .iter()
                    .filter(|c| matches!(b.edge(c.edge).curve, EdgeCurve::Curve(_)))
                    .collect();
                for k in 0..real.len() {
                    let (c, d) = (real[k], real[(k + 1) % real.len()]);
                    let (ec, ed) = (b.edge(c.edge), b.edge(d.edge));
                    let way = |c: &cad_kernel::Coedge, end: bool| {
                        let e = b.edge(c.edge);
                        let EdgeCurve::Curve(g) = &e.curve else { unreachable!() };
                        // a chord a little way in, so a vanishing derivative does no harm
                        let i = (end != c.reversed) as usize;
                        let t = e.t[i] + (e.t[1 - i] - e.t[i]) * 1e-4;
                        let v = sub(g.point(e.t[i]), g.point(t));
                        normalised(if end { v } else { scale(v, -1.) }).unwrap_or([0.; 3])
                    };
                    let v = ec.v[!c.reversed as usize];
                    let t = ec.t[!c.reversed as usize];
                    let uv = c.pcurve.at(t, ec, &f.surface, b.vertices());
                    let n = normal(&f.surface, uv, f.reversed);
                    if v != ed.v[d.reversed as usize] {
                        continue; // across a pole
                    }
                    let (into, out) = (way(c, true), way(d, false));
                    corners[v.index()].push(Corner { face: fi as u32, into, out, n });
                }
            }
        }
        let volume: f64 =
            (0..m.tris.len()).map(tri).map(|[a, b, c]| dot(a, cross(b, c)) / 6.).sum();
        println!(
            "  {} faces {} edges, {} triangles, sag stated {:.1e}, \
             {} turned, {open} open sides, area {:.2}, volume {volume:.2}",
            b.faces().len(),
            b.edges().len(),
            m.tris.len(),
            m.sag,
            m.turned,
            area.iter().map(|&a| norm(a) / 2.).sum::<f64>()
        );
        let range = b.faces().iter().map(|f| cad_kernel::query::domain(&f.surface)).collect();
        let sag = m.sag.max(bar);
        let mut s = Solid {
            sag,
            sags: vec![],
            normals,
            seeds: read.iter().map(|r| r.0).collect(),
            tree: Tree::new(&boxes),
            pts: m.pts,
            tris: m.tris,
            of: m.of,
            segs,
            lines,
            corners,
            uses,
            range,
            b,
        };
        let off: Vec<f64> = read.iter().map(|r| r.1).collect();
        s.reseed(off);
        s.measure();
        s.sides();
        Ok(s)
    }

    /// The mesher's sag is not all its own: a wavy edge can pass the few points it tests of a
    /// chord. So the edges' own points are held to the triangles of the faces they bound, and the
    /// sag is the furthest found, with a margin.
    fn measure(&mut self) {
        let most = 0.1;
        let far = par::indices(self.segs.len(), |i| {
            let (p, e) = (self.segs[i].p[0], self.segs[i].edge as usize);
            let one = |f: u32| {
                let d2 = |i: u32| {
                    if self.of[i as usize] != f {
                        return f64::MAX;
                    }
                    distance_squared(p, on_triangle(p, self.tri(i)).0)
                };
                self.tree.nearest(p, most * most, d2).map_or(most, |x| x.1.sqrt())
            };
            self.uses[e].iter().map(|u| (one(u.0), e, u.0)).fold((0., 0, 0), |a, b| {
                if b.0 > a.0 { b } else { a }
            })
        });
        let over = far.iter().filter(|x| x.0 > 1.01 * self.sag).map(|x| (x.1, x.2));
        let over: std::collections::BTreeSet<_> = over.collect();
        let worst = far.iter().copied().max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        println!(
            "  the mesh leaves edges by {:.2e} at most, edge {} on face {}; by more than its sag \
             at {} uses",
            worst.0, worst.1, worst.2, over.len()
        );
        self.sags = vec![self.sag; self.b.faces().len()];
        for &(d, _, f) in &far {
            self.sags[f as usize] = self.sags[f as usize].max(1.1 * d);
        }
        self.sag = self.sag.max(1.1 * worst.0);
    }

    /// An inverse can land on another layer of a folded sheet. Seeds off their triangles by more
    /// than the sag are found again from the good ones of their face, the nearest first.
    fn reseed(&mut self, mut off: Vec<f64>) {
        let most = 3. * self.sag;
        let mids: Vec<P> = (0..self.tris.len() as u32)
            .map(|i| self.tri(i))
            .map(|[a, b, c]| scale(add(a, add(b, c)), 1. / 3.))
            .collect();
        let mut by: Vec<Vec<usize>> = vec![vec![]; self.b.faces().len()];
        (0..off.len()).for_each(|i| by[self.of[i] as usize].push(i));
        let bad = off.iter().filter(|&&d| d > most).count();
        for _ in 0..4 {
            let left: Vec<usize> = (0..off.len()).filter(|&i| off[i] > most).collect();
            if left.is_empty() {
                break;
            }
            let found = par::indices(left.len(), |k| {
                let (i, f) = (left[k], self.of[left[k]]);
                let mut good: Vec<(f64, [f64; 2])> = by[f as usize]
                    .iter()
                    .filter(|&&j| off[j] <= most)
                    .map(|&j| (distance_squared(mids[i], mids[j]), self.seeds[j]))
                    .collect();
                if let Some(d) = self.range[f as usize].filter(|_| good.is_empty()) {
                    let s = &self.b.faces()[f as usize].surface;
                    for a in 0..=40 {
                        for b in 0..=40 {
                            let w = [a as f64 / 40., b as f64 / 40.];
                            let uv = [0, 1].map(|k| d[k][0] + (d[k][1] - d[k][0]) * w[k]);
                            good.push((distance_squared(mids[i], s.point(uv)), uv));
                        }
                    }
                }
                good.sort_by(|a, b| a.0.total_cmp(&b.0));
                let feet = good.iter().take(8).map(|g| {
                    let (uv, x) = self.foot(f, mids[i], g.1);
                    (distance(x, mids[i]), uv)
                });
                feet.min_by(|a, b| a.0.total_cmp(&b.0))
            });
            for (i, x) in left.into_iter().zip(found) {
                if let Some((d, uv)) = x.filter(|x| x.0 < off[i]) {
                    (off[i], self.seeds[i]) = (d, uv);
                }
            }
        }
        let still = off.iter().filter(|&&d| d > most).count();
        let far = off.iter().fold(0f64, |m, &d| m.max(d));
        println!("  {bad} seeds on another layer, {still} still; the furthest {far:.1e} off");
    }

    /// Says how many edge uses have their face on the left, as the trims are read below.
    fn sides(&self) {
        let (mut good, mut bad) = (0, vec![]);
        for (e, uses) in self.uses.iter().enumerate() {
            let edge = &self.b.edges()[e];
            if matches!(edge.curve, EdgeCurve::Degenerate) {
                continue;
            }
            for &(f, rev, at) in uses {
                if uses.iter().filter(|u| u.0 == f).count() > 1 {
                    continue;
                }
                let (x, side) = self.left(e, 0.5 * (edge.t[0] + edge.t[1]), f, rev, at);
                let h = 10. * self.sag;
                let near = |p: P| {
                    let mut d = f64::MAX;
                    self.tree.within(p, h, |i| {
                        if self.of[i as usize] == f {
                            d = d.min(distance(p, on_triangle(p, self.tri(i)).0))
                        }
                    });
                    d
                };
                let (l, r) = (near(add(x, scale(side, h))), near(sub(x, scale(side, h))));
                if l < r { good += 1 } else if r < l { bad.push((e, f)) }
            }
        }
        let some = &bad[..bad.len().min(8)];
        println!("  {good} edge uses with their face on the left, {} not {some:?}", bad.len());
    }
    /// A point of an edge and the way into a face there: its normal crossed with the loop's way.
    fn left(&self, e: usize, t: f64, f: u32, rev: bool, [l, c]: [usize; 2]) -> (P, P) {
        let (edge, face) = (&self.b.edges()[e], &self.b.faces()[f as usize]);
        let EdgeCurve::Curve(g) = &edge.curve else { unreachable!() };
        let (x, d) = g.d1(t);
        let uv = face.loops[l][c].pcurve.at(t, edge, &face.surface, self.b.vertices());
        let n = normal(&face.surface, uv, face.reversed);
        let s = cross(n, if rev { scale(d, -1.) } else { d });
        (x, normalised(s).unwrap_or([0.; 3]))
    }

    fn tri(&self, i: u32) -> [P; 3] {
        self.tris[i as usize].map(|k| self.pts[k as usize])
    }
    /// The signed distance to the mesh.
    fn coarse(&self, p: P) -> f64 {
        let d2 = |i: u32| distance_squared(p, on_triangle(p, self.tri(i)).0);
        let (i, _) = self.tree.nearest(p, f64::MAX, d2).unwrap();
        let (q, part) = on_triangle(p, self.tri(i));
        let v = sub(p, q);
        let s = dot(v, self.normals[i as usize][part as usize]);
        if s < 0. { -norm(v) } else { norm(v) }
    }
    /// The foot of p on a face's surface by Newton from a seed.
    fn foot(&self, f: u32, p: P, mut uv: [f64; 2]) -> ([f64; 2], P) {
        let s = &self.b.faces()[f as usize].surface;
        let range = self.range[f as usize];
        let per = s.periods();
        let (mut x, mut su, mut sv) = s.d1(uv);
        for _ in 0..40 {
            let r = sub(p, x);
            let (a, b, c) = (dot(su, su), dot(su, sv), dot(sv, sv));
            let (g, h) = (dot(su, r), dot(sv, r));
            let det = a * c - b * b;
            if det <= 1e-14 * a * c || det == 0. {
                break;
            }
            let (du, dv) = ((g * c - h * b) / det, (h * a - g * b) / det);
            let from = uv;
            uv = [uv[0] + du, uv[1] + dv];
            if let Some(d) = range {
                for k in 0..2 {
                    if per[k].is_none() {
                        uv[k] = uv[k].clamp(d[k][0], d[k][1]);
                    }
                }
            }
            // backtrack where the step does not come nearer
            let far = dot(r, r);
            let mut try_at = s.d1(uv);
            let mut n = 0;
            while distance_squared(p, try_at.0) > far * (1. + 1e-12) + 1e-24 && n < 6 {
                uv = [0.5 * (uv[0] + from[0]), 0.5 * (uv[1] + from[1])];
                try_at = s.d1(uv);
                n += 1;
            }
            let moved = distance(x, try_at.0);
            (x, su, sv) = try_at;
            if moved < 1e-11 {
                break;
            }
        }
        (uv, x)
    }
    /// The foot of p on an edge, from the nearest of its segments.
    fn edge_foot(&self, seg: u32, p: P) -> (f64, P) {
        let s = &self.segs[seg as usize];
        let edge = &self.b.edges()[s.edge as usize];
        let EdgeCurve::Curve(c) = &edge.curve else { unreachable!() };
        let w = on_segment(p, s.p[0], s.p[1]).0;
        let mut t = s.t[0] + (s.t[1] - s.t[0]) * w;
        let (mut x, mut d) = c.d1(t);
        for _ in 0..40 {
            let from = t;
            t = (t + dot(sub(p, x), d) / dot(d, d).max(1e-300)).clamp(edge.t[0], edge.t[1]);
            let far = distance_squared(p, x);
            let mut y = c.d1(t);
            let mut n = 0;
            while distance_squared(p, y.0) > far * (1. + 1e-12) + 1e-24 && n < 6 {
                t = 0.5 * (t + from);
                y = c.d1(t);
                n += 1;
            }
            let moved = distance(x, y.0);
            (x, d) = y;
            if moved < 1e-11 {
                break;
            }
        }
        (t, x)
    }
    /// The nearest segment of each edge within r of p.
    fn edges_near(&self, p: P, r: f64) -> BTreeMap<u32, (f64, u32)> {
        let mut near: BTreeMap<u32, (f64, u32)> = BTreeMap::new();
        self.lines.within(p, r, |i| {
            let s = &self.segs[i as usize];
            let d = on_segment(p, s.p[0], s.p[1]).1;
            if d <= r * r {
                let e = near.entry(s.edge).or_insert((d, i));
                if d < e.0 {
                    *e = (d, i)
                }
            }
        });
        near
    }
    /// The vertex at an end of an edge, where t is one.
    fn end(&self, e: u32, t: f64) -> Option<usize> {
        let edge = &self.b.edges()[e as usize];
        let w = 1e-9 * (edge.t[1] - edge.t[0]);
        if t - edge.t[0] <= w {
            Some(edge.v[0].index())
        } else if edge.t[1] - t <= w {
            Some(edge.v[1].index())
        } else {
            None
        }
    }
    /// Whether a point of a face's surface is within its trims.
    fn trimmed(&self, f: u32, x: P) -> bool {
        let mut best: Option<(f64, u32, f64)> = None;
        for (&e, &(_, seg)) in &self.edges_near(x, 4. * self.sag) {
            let n = self.uses[e as usize].iter().filter(|u| u.0 == f).count();
            if n != 1 {
                continue; // another face's, or a seam
            }
            let (t, y) = self.edge_foot(seg, x);
            let d = distance(x, y);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, e, t));
            }
        }
        let Some((_, e, t)) = best else {
            let mut held = false;
            self.tree.within(x, 3. * self.sag, |i| {
                held |= self.of[i as usize] == f
                    && distance(x, on_triangle(x, self.tri(i)).0) <= 3. * self.sag
            });
            return held;
        };
        if let Some(v) = self.end(e, t) {
            let d = sub(x, self.b.vertices()[v].p);
            if let Some(c) = self.corners[v].iter().find(|c| c.face == f) {
                let on = [c.into, c.out].map(|w| dot(d, cross(c.n, w)) >= 0.);
                let convex = dot(cross(c.into, c.out), c.n) >= 0.;
                return if convex { on[0] && on[1] } else { on[0] || on[1] };
            }
        }
        let u = self.uses[e as usize].iter().find(|u| u.0 == f).unwrap();
        let (y, side) = self.left(e as usize, t, f, u.1, u.2);
        dot(sub(x, y), side) >= 0.
    }
    /// The exact signed distance: the least over the feet on the faces, edges and vertices whose
    /// triangles come within the coarse distance and the sag.
    fn exact(&self, p: P, coarse: f64) -> Hit {
        let h = self.feet(p, coarse.abs() + 3. * self.sag, false);
        match h {
            Some(h) if (h.d.abs() - coarse.abs()).abs() <= 3. * self.sag => h,
            // a foot was missed from the nearest seeds: try them all
            _ => self.feet(p, coarse.abs() + 6. * self.sag, true).or(h).unwrap_or(Hit {
                d: coarse,
                foot: p,
                on: ('?', 0),
                n: [0.; 3],
            }),
        }
    }
    fn feet(&self, p: P, r: f64, all: bool) -> Option<Hit> {
        let mut seeds: Vec<(u32, f64, u32)> = vec![];
        self.tree.within(p, r, |i| {
            let d = distance(p, on_triangle(p, self.tri(i)).0);
            if d <= r {
                let f = self.of[i as usize];
                match seeds.iter_mut().find(|s| s.0 == f && !all) {
                    Some(s) if d < s.1 => *s = (f, d, i),
                    Some(_) => {}
                    None => seeds.push((f, d, i)),
                }
            }
        });
        let mut best: Option<Hit> = None;
        let mut offer = |far: f64, make: &mut dyn FnMut() -> Option<Hit>| {
            if best.is_none_or(|b| far < b.d.abs()) {
                if let Some(h) = make() {
                    best = Some(h)
                }
            }
        };
        let signed = |x: P, n: P| {
            let v = sub(p, x);
            if dot(v, n) < 0. { -norm(v) } else { norm(v) }
        };
        seeds.sort_by(|a, b| a.1.total_cmp(&b.1));
        for &(f, _, i) in &seeds {
            let (uv, x) = self.foot(f, p, self.seeds[i as usize]);
            offer(distance(p, x), &mut || {
                let face = &self.b.faces()[f as usize];
                let n = normal(&face.surface, uv, face.reversed);
                self.trimmed(f, x).then(|| Hit { d: signed(x, n), foot: x, on: ('f', f), n })
            });
        }
        for (e, (_, seg)) in self.edges_near(p, r) {
            let (t, x) = self.edge_foot(seg, p);
            offer(distance(p, x), &mut || {
                if let Some(v) = self.end(e, t) {
                    let n = self.corners[v].iter().fold([0.; 3], |n, c| {
                        let (a, b) = (c.out, scale(c.into, -1.));
                        let w = dot(cross(a, b), c.n).atan2(dot(a, b)).rem_euclid(TAU);
                        add(n, scale(c.n, w))
                    });
                    return Some(Hit { d: signed(x, n), foot: x, on: ('v', v as u32), n });
                }
                let edge = &self.b.edges()[e as usize];
                let n = self.uses[e as usize].iter().fold([0.; 3], |n, &(f, _, [l, c])| {
                    let face = &self.b.faces()[f as usize];
                    let pc = &face.loops[l][c].pcurve;
                    let uv = pc.at(t, edge, &face.surface, self.b.vertices());
                    add(n, normal(&face.surface, uv, face.reversed))
                });
                Some(Hit { d: signed(x, n), foot: x, on: ('e', e), n })
            });
        }
        best
    }
    fn signed(&self, p: P) -> f64 {
        let d = self.coarse(p);
        if d.abs() < NEAR { self.exact(p, d).d } else { d }
    }
    /// The greatest sag of the faces the mesh has within r of p.
    fn sag_near(&self, p: P, r: f64) -> f64 {
        let mut most = 0f64;
        self.tree.within(p, r, |i| {
            if distance(p, on_triangle(p, self.tri(i)).0) <= r {
                most = most.max(self.sags[self.of[i as usize] as usize]);
            }
        });
        most
    }
    /// Membership by the parity of the crossings with the mesh, of the greater part of three rays.
    fn within(&self, p: P) -> bool {
        let ways = [[0.5377, 0.6343, 0.5556], [-0.7071, 0.1234, 0.6963], [0.2113, -0.8641, -0.457]];
        ways.iter().filter(|&&d| self.parity(p, d)).count() >= 2
    }
    fn parity(&self, p: P, d: P) -> bool {
        let mut n = 0;
        self.tree.along(p, d, |i| {
            let [a, b, c] = self.tri(i);
            let (u, v) = (sub(b, a), sub(c, a));
            let h = cross(d, v);
            let det = dot(u, h);
            let s = sub(p, a);
            let q = cross(s, u);
            let (x, y, t) = (dot(s, h) / det, dot(d, q) / det, dot(v, q) / det);
            n += (x >= 0. && y >= 0. && x + y <= 1. && t > 0.) as u32;
        });
        n % 2 == 1
    }
    /// A random point of a triangle put on its surface: its face, normal and place.
    fn sample(&self, i: usize, g: &mut Rng) -> (u32, P, P) {
        let (f, x, n, _) = self.sample_uv(i, g);
        (f, x, n)
    }
    fn sample_uv(&self, i: usize, g: &mut Rng) -> (u32, P, P, [f64; 2]) {
        let [a, b, c] = self.tri(i as u32);
        let (mut u, mut v) = (g.next(), g.next());
        if u + v > 1. {
            (u, v) = (1. - u, 1. - v)
        }
        let q = add(a, add(scale(sub(b, a), u), scale(sub(c, a), v)));
        let f = self.of[i];
        let (uv, x) = self.foot(f, q, self.seeds[i]);
        let face = &self.b.faces()[f as usize];
        (f, x, normal(&face.surface, uv, face.reversed), uv)
    }
    /// Triangles drawn by area: `n` over the solid, and at least `least` on each face.
    fn draw(&self, n: usize, least: usize, g: &mut Rng) -> Vec<usize> {
        let mut by: Vec<Vec<(usize, f64)>> = vec![vec![]; self.b.faces().len()];
        let mut total = 0.;
        for i in 0..self.tris.len() {
            let [a, b, c] = self.tri(i as u32);
            let w = norm(cross(sub(b, a), sub(c, a))) / 2.;
            let l = &mut by[self.of[i] as usize];
            l.push((i, l.last().map_or(0., |x| x.1) + w));
            total += w;
        }
        let mut out = vec![];
        for l in by.iter().filter(|l| !l.is_empty()) {
            let w = l.last().unwrap().1;
            let k = ((n as f64 * w / total + g.next()) as usize).max(least);
            for _ in 0..k {
                let x = g.next() * w;
                out.push(l[l.partition_point(|y| y.1 < x).min(l.len() - 1)].0);
            }
        }
        out
    }
}

/// The mesh made a face at a time, its points joined where they are the same to the bit, for a
/// B-rep the mesher refuses whole. A face refused alone is tiled (`tiled`).
fn by_faces(b: &Brep, bar: f64) -> mesh::Mesh {
    let parts = par::indices(b.faces().len(), |i| {
        let one = b.sub(&[cad_kernel::FaceId::new(i)]);
        mesh::mesh(&one, bar, 0.15).map_err(|_| tiled(b, i, bar))
    });
    let mut m = mesh::Mesh::default();
    let mut ids: BTreeMap<[u64; 3], u32> = BTreeMap::new();
    for (i, part) in parts.into_iter().enumerate() {
        let part = part.unwrap_or_else(|t| {
            println!("  face {i} {} refused alone: tiled here", b.faces()[i].name.joined());
            t
        });
        m.sag = m.sag.max(part.sag);
        m.turned += part.turned;
        for t in &part.tris {
            let t = t.map(|k| {
                let p = part.pts[k as usize];
                *ids.entry(p.map(f64::to_bits)).or_insert_with(|| {
                    m.pts.push(p);
                    m.pts.len() as u32 - 1
                })
            });
            if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                m.tris.push(t);
                m.of.push(i as u32);
            }
        }
    }
    m
}

/// The sides of a face's loops in its parameters.
fn trims(b: &Brep, i: usize) -> Vec<[[f64; 2]; 2]> {
    let f = &b.faces()[i];
    let mut sides = vec![];
    for c in f.loops.iter().flatten() {
        let e = b.edge(c.edge);
        let n = 400;
        let at = |k: usize| {
            let t = e.t[0] + (e.t[1] - e.t[0]) * k as f64 / n as f64;
            c.pcurve.at(t, e, &f.surface, b.vertices())
        };
        let pts: Vec<_> = (0..=n).map(at).collect();
        sides.extend(pts.windows(2).map(|w| if c.reversed { [w[1], w[0]] } else { [w[0], w[1]] }));
    }
    sides
}
/// Whether loops wind about a point of the parameters.
fn winds(sides: &[[[f64; 2]; 2]], q: [f64; 2]) -> bool {
    let mut n = 0;
    for [a, b] in sides {
        if (a[1] <= q[1]) != (b[1] <= q[1]) {
            let x = a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if x > q[0] {
                n += if b[1] > a[1] { 1 } else { -1 }
            }
        }
    }
    n != 0
}

/// Whether they do about it or its like a period or two away: a foot on a cylinder or a torus is
/// found in whichever turn its seed was, and the trims may be written in another.
fn winds_in_turns(s: &Surface, sides: &[[[f64; 2]; 2]], q: [f64; 2]) -> bool {
    let turns = |p: f64| (-2..=2).map(|k| k as f64 * p).collect();
    let shifts = s.periods().map(|p| p.map_or(vec![0.], turns));
    shifts[0].iter().any(|u| shifts[1].iter().any(|v| winds(sides, [q[0] + u, q[1] + v])))
}

/// A face tiled by the squares of a quadtree of its parameters whose middles its loops wind
/// about: split to 0.1 mm everywhere and to `bar` along the loops. Its rim is ragged by `bar`.
fn tiled(b: &Brep, i: usize, bar: f64) -> mesh::Mesh {
    let f = &b.faces()[i];
    let sides = trims(b, i);
    let by = |k: usize, g: fn(f64, f64) -> f64| sides.iter().map(|s| s[0][k]).reduce(g).unwrap();
    let (lo, hi) = ([by(0, f64::min), by(1, f64::min)], [by(0, f64::max), by(1, f64::max)]);
    let mut m = mesh::Mesh::default();
    let all: Vec<usize> = (0..sides.len()).collect();
    let mut open = vec![(lo, [hi[0] - lo[0], hi[1] - lo[1]], all)];
    while let Some((o, w, near)) = open.pop() {
        let mid = [o[0] + w[0] / 2., o[1] + w[1] / 2.];
        let near: Vec<usize> = near
            .into_iter()
            .filter(|&k| {
                let [a, b] = sides[k];
                (0..2).all(|j| a[j].min(b[j]) <= o[j] + w[j] && a[j].max(b[j]) >= o[j])
            })
            .collect();
        let (x, su, sv) = f.surface.d1(mid);
        let long = [w[0] * norm(su), w[1] * norm(sv)];
        let most = if near.is_empty() { 0.1 } else { bar };
        if near.is_empty() && !winds(&sides, mid) {
            continue;
        }
        if long[0].max(long[1]) > most {
            let k = (long[1] > long[0]) as usize;
            let (mut w, mut p) = (w, o);
            w[k] /= 2.;
            p[k] += w[k];
            open.push((o, w, near.clone()));
            open.push((p, w, near));
            continue;
        }
        if !winds(&sides, mid) {
            continue;
        }
        let c = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
        let c = c.map(|c| f.surface.point([o[0] + c[0] * w[0], o[1] + c[1] * w[1]]));
        m.sag = m.sag.max(distance(x, scale(add(c[0], c[2]), 0.5)));
        let n = m.pts.len() as u32;
        m.pts.extend(c);
        for t in [[n, n + 1, n + 2], [n, n + 2, n + 3]] {
            m.tris.push(if f.reversed { [t[0], t[2], t[1]] } else { t });
        }
    }
    m
}

/// The corners of a box about the sweep.
fn shell_box() -> [P; 8] {
    std::array::from_fn(|i| {
        let pick = |k: usize, a: f64, b: f64| if i >> k & 1 == 0 { a } else { b };
        [pick(0, -40., 240.), pick(1, -40., 120.), pick(2, -20., 120.)]
    })
}
fn hull(p: &[P]) -> (P, P) {
    let by = |f: fn(f64, f64) -> f64, k: usize| p.iter().map(|q| q[k]).reduce(f).unwrap();
    ([0, 1, 2].map(|k| by(f64::min, k)), [0, 1, 2].map(|k| by(f64::max, k)))
}
fn halve(
    c: &dyn Fn(f64) -> P,
    [a, b]: [f64; 2],
    [p, q]: [P; 2],
    bar: f64,
    depth: usize,
    out: &mut Vec<f64>,
) {
    let far = |w: f64| on_segment(c(a + (b - a) * w), p, q).1.sqrt();
    if depth < 2 || depth < 16 && (far(0.5) > bar || far(0.23) > bar || far(0.81) > bar) {
        let m = 0.5 * (a + b);
        let x = c(m);
        halve(c, [a, m], [p, x], bar, depth + 1, out);
        halve(c, [m, b], [x, q], bar, depth + 1, out);
    } else {
        out.push(b)
    }
}

// ---- the least over the motion -----------------------------------------------------------------

struct Sweep<'a> {
    boat: &'a Solid,
    /// The poses at the ends of the path's bins.
    grid: Vec<At>,
}
#[derive(Clone, Copy)]
struct Span {
    t: f64,
    w: f64,
    f: f64,
}
impl Sweep<'_> {
    const BINS: usize = 256;
    fn new(boat: &Solid) -> Sweep<'_> {
        Sweep { boat, grid: (0..=Self::BINS).map(|i| at(i as f64 / Self::BINS as f64)).collect() }
    }
    fn read(&self, p: P, t: f64) -> f64 {
        self.boat.signed(at(t).back(p))
    }
    /// The least signed distance over t and where. Where only its side of `enough` is asked, a
    /// value below that ends the search and spans that cannot go below it are left.
    fn phi(&self, p: P, enough: f64) -> (f64, f64) {
        // the carried point's speed in each bin, from its chords, with a margin
        let q: Vec<P> = self.grid.iter().map(|m| m.back(p)).collect();
        let v: Vec<f64> =
            q.windows(2).map(|w| distance(w[0], w[1]) * Self::BINS as f64).collect();
        let speed = |a: f64, b: f64| {
            let k = |t: f64| (t * Self::BINS as f64) as usize;
            let (i, j) = (k(a.max(0.)).saturating_sub(1), (k(b) + 1).min(Self::BINS - 1));
            v[i..=j].iter().fold(0f64, |m, &x| m.max(x)) * 1.05
        };
        let floor = |best: f64| if enough > f64::MIN { best.min(enough) } else { best };
        let mut best = (f64::MAX, 0.);
        let see = |t: f64, best: &mut (f64, f64)| {
            let f = self.read(p, t);
            if f < best.0 {
                *best = (f, t)
            }
            f
        };
        for t in [0., 1.] {
            see(t, &mut best);
        }
        let n = 64;
        let w = 1. / n as f64;
        let mut open: Vec<Span> = (0..n)
            .map(|i| (i as f64 + 0.5) * w)
            .map(|t| Span { t, w, f: see(t, &mut best) })
            .collect();
        let least = |s: &Span| s.f - speed(s.t - s.w / 2., s.t + s.w / 2.) * s.w / 2.;
        // breadth first, so the best is good before the finest steps
        while open[0].w > STEP {
            let mut next = vec![];
            for s in open {
                if best.0 < enough {
                    return best;
                }
                if least(&s) > floor(best.0) {
                    continue;
                }
                let w = s.w / 3.;
                for (t, f) in [(s.t - w, None), (s.t, Some(s.f)), (s.t + w, None)] {
                    next.push(Span { t, w, f: f.unwrap_or_else(|| see(t, &mut best)) });
                }
            }
            open = next;
            if open.is_empty() {
                return best;
            }
        }
        let w = open[0].w;
        for i in 0..open.len() {
            let s = open[i];
            let beside = |j: usize| open.get(j).filter(|o| (o.t - s.t).abs() < 1.5 * w);
            let low = |o: Option<&Span>| o.is_none_or(|o| o.f >= s.f);
            let lowest = low(beside(i.wrapping_sub(1))) && low(beside(i + 1));
            if least(&s) - w > floor(best.0) || !lowest {
                continue;
            }
            // golden section
            let g = 0.5 * (5f64.sqrt() - 1.);
            let (mut a, mut b) = ((s.t - w).max(0.), (s.t + w).min(1.));
            let (mut x, mut y) = (b - g * (b - a), a + g * (b - a));
            let (mut fx, mut fy) = (see(x, &mut best), see(y, &mut best));
            while b - a > 2e-9 && best.0 >= enough {
                if fx <= fy {
                    (b, y, fy) = (y, x, fx);
                    x = b - g * (b - a);
                    fx = see(x, &mut best);
                } else {
                    (a, x, fx) = (x, y, fy);
                    y = a + g * (b - a);
                    fy = see(y, &mut best);
                }
            }
        }
        best
    }
}

/// How near p a true boundary point is proved to be: phi itself where p is outside; where it is
/// not, the least of a few radii at which a point outside is found, the ball about p then holding
/// points of both sides. `None` where none is found within 0.3 mm.
fn proved(sweep: &Sweep, p: P, phi: f64, n: P) -> Option<f64> {
    if phi > 0. {
        return Some(phi);
    }
    let mut ways = vec![n];
    for i in 0..27 {
        let d = [i % 3, i / 3 % 3, i / 9].map(|x| x as f64 - 1.);
        ways.extend(normalised(d));
    }
    // and evenly about the ball, for the narrow outside of a sharp groove
    for i in 0..400 {
        let z = (2. * i as f64 + 1.) / 400. - 1.;
        let (s, c) = (i as f64 * PI * (3. - 5f64.sqrt())).sin_cos();
        let w = (1. - z * z).sqrt();
        ways.push([w * c, w * s, z]);
    }
    ways.retain(|&d| norm(d) > 0.5);
    [CLAIM, 2e-3, 5e-3, 2e-2, 0.1, 0.3]
        .into_iter()
        .filter(|&r| r > -phi)
        .find(|&r| ways.iter().any(|&d| sweep.phi(add(p, scale(d, r)), 0.).0 > 0.))
}

/// A second reading of phi with none of the search above: the mesh's distance at 100001 even
/// steps, and the kernel's own query of the boat at the best of them and about it.
fn again(sweep: &Sweep, p: P) -> [f64; 2] {
    let n = 100_000;
    let d = par::indices(n + 1, |i| sweep.boat.coarse(at(i as f64 / n as f64).back(p)));
    let i = (0..=n).min_by(|&i, &j| d[i].total_cmp(&d[j])).unwrap();
    let boat = Located::new(&sweep.boat.b, 1e-7);
    let read = (0..=200).filter_map(|k| {
        let t = (i as f64 + (k as f64 - 100.) / 50.) / n as f64;
        boat.signed_near(at(t.clamp(0., 1.)).back(p), 1.)
    });
    [d[i], read.fold(f64::MAX, f64::min)]
}
/// The worst few outliers read again, side by side.
fn recheck(sweep: &Sweep, mut worst: Vec<(P, f64)>) {
    worst.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
    for (p, d) in worst.into_iter().take(12) {
        let [scan, kernel] = again(sweep, p);
        println!("    read again {p:.6?}: phi {d:.3e}, mesh scan {scan:.3e}, kernel {kernel:.3e}");
    }
}

// ---- the checks --------------------------------------------------------------------------------

/// What SEED was given as.
static SEED: OnceLock<u64> = OnceLock::new();
struct Rng(u64);
impl Rng {
    fn of(a: u64, b: u64) -> Rng {
        let (a, b) = (a.wrapping_mul(0x9e37_79b9_7f4a_7c15), b.wrapping_mul(0xd1b5_4a32_d192_ed03));
        let seed = SEED.get().map_or(0, |s| s.wrapping_mul(0x94d0_49bb_1331_11eb));
        let mut r = Rng(a ^ b ^ seed);
        r.next();
        r
    }
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn spread(name: &str, mut x: Vec<f64>) {
    if x.is_empty() {
        return println!("  {name}: none");
    }
    x.sort_by(f64::total_cmp);
    let q = |w: f64| x[((x.len() - 1) as f64 * w).round() as usize];
    println!(
        "  {name}: {} samples, median {:.2e}, 99% {:.2e}, 99.9% {:.2e}, max {:.2e}, \
         {} above {CLAIM:.0e}",
        x.len(),
        q(0.5),
        q(0.99),
        q(0.999),
        q(1.),
        x.iter().filter(|&&d| d > CLAIM).count()
    );
}
fn first<T>(what: &str, rows: &[T], say: impl Fn(&T) -> String) {
    println!("  {}: {}", what, rows.len());
    for r in rows.iter().take(150) {
        println!("    {}", say(r));
    }
}

fn read(file: &str) -> Result<Brep, String> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
    if file.ends_with(".json") {
        return dump::read(&text).map_err(|e| format!("{e:?}"));
    }
    let mut all = cad_kernel::step_read::read(&text).map_err(|e| format!("{e:?}"))?;
    if all.len() != 1 {
        return Err(format!("{file} holds {} solids", all.len()));
    }
    Ok(all.remove(0).brep)
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [boat, shell, ..] = &args[..] else {
        return Err("expected BOAT.json SHELL.(json|step) [SCALE] [CHECKS]".into());
    };
    let size: f64 = args.get(2).map_or(Ok(1.), |s| s.parse()).map_err(|_| "SCALE is a number")?;
    let checks = args.get(3).map_or("dbemvl", |s| s.as_str());
    if let Some(s) = args.get(5) {
        let _ = SEED.set(s.parse().map_err(|_| "SEED is a whole number")?);
    }
    let has = |c: char| checks.contains(c);
    let many = |n: usize| (n as f64 * size) as usize;
    let start = Instant::now();
    let path =
        Trajectory::bezier_tumble(O, C, [TAU, PI, FRAC_PI_2]).map_err(|e| format!("{e:?}"))?;
    let mut off = 0f64;
    for i in 0..=1000 {
        let t = i as f64 / 1000.;
        let m = path.pose(t).map_err(|e| format!("{e:?}"))?;
        for p in [[30., 0., 0.], [-30., 15., 48.], [0., -15., 20.]] {
            off = off.max(distance(m.point(p), at(t).go(p)));
            off = off.max(distance(at(t).back(at(t).go(p)), p));
        }
    }
    println!("pose: Trajectory's and this file's differ by {off:.1e}");
    println!("boat");
    let boat = Solid::new(read(boat)?, 5e-4)?;
    let sweep = Sweep::new(&boat);
    let w = (0..).map(|k| 1. / 64. / 3f64.powi(k)).find(|&w| w <= STEP).unwrap();
    let fast = (0..Sweep::BINS)
        .flat_map(|i| shell_box().map(|p| (i, p)))
        .map(|(i, p)| distance(sweep.grid[i].back(p), sweep.grid[i + 1].back(p)))
        .fold(0f64, f64::max)
        * Sweep::BINS as f64;
    let miss = fast * w / 2.;
    println!("phi misses no dip by more than {miss:.1e}, half a step at {fast:.0} mm a unit");
    if has('d') {
        self_test(&boat, many(40_000))?;
    }
    println!("shell ({:.0?})", start.elapsed());
    let shell = Solid::new(read(shell)?, 1e-3)?;
    if has('b') {
        println!("boundary: phi on the shell ({:.0?})", start.elapsed());
        match args.get(4).filter(|f| !f.is_empty()) {
            Some(f) => one_face(&shell, &sweep, many(4000), f)?,
            None => boundary(&shell, &sweep, many(40_000)),
        }
    }
    if has('e') {
        println!("envelope: true boundary points against the shell ({:.0?})", start.elapsed());
        envelope(&shell, &sweep, many(40_000));
    }
    if has('m') {
        println!("membership ({:.0?})", start.elapsed());
        membership(&shell, &sweep, many(40_000));
    }
    if has('v') {
        println!("volume ({:.0?})", start.elapsed());
        volume(&shell, &sweep, (90. * size.cbrt()) as usize);
    }
    if has('l') {
        println!("loops ({:.0?})", start.elapsed());
        loops(&shell.b);
    }
    println!("done ({:.0?})", start.elapsed());
    Ok(())
}

/// The signed distance to the boat against its own faces offset, and against a finer mesh.
fn self_test(boat: &Solid, n: usize) -> Result<(), String> {
    println!("distance self test");
    let fine = Solid::new(boat.b.clone(), 1.5e-4)?;
    let picks = boat.draw(n, 20, &mut Rng::of(1, 0));
    let rows = par::indices(picks.len(), |i| {
        let mut g = Rng::of(2, i as u64);
        let (f, x, m) = boat.sample(picks[i], &mut g);
        let on = boat.signed(x);
        let h = 2e-4 * (2. * g.next() - 1.);
        let off = (boat.signed(add(x, scale(m, h))) - h).abs();
        // anywhere near, against the finer mesh
        let r: P = std::array::from_fn(|_| 0.1 * (2. * g.next() - 1.));
        let y = add(x, r);
        let far = (boat.signed(y) - fine.coarse(y)).abs();
        (f, x, h, on.abs(), off, far, boat.trimmed(f, x))
    });
    // (a chord of a sliver can stand on its surface outside its trims)
    let all = rows.len();
    let rows: Vec<_> = rows.into_iter().filter(|r| r.6).collect();
    println!("  {} of {all} points drawn fell outside the trims", all - rows.len());
    spread("points of the faces, |d|", rows.iter().map(|r| r.3).collect());
    spread("offsets h up to 2e-4 along the normal, |d - h|", rows.iter().map(|r| r.4).collect());
    spread("points up to 0.17 off, |d - finer mesh's|", rows.iter().map(|r| r.5).collect());
    // an offset past an edge nearer than it has another foot, which is no error
    let bad: Vec<_> = rows.iter().filter(|r| r.3 > 1e-6 || r.4 > 1e-6).collect();
    first("worse than 1e-6", &bad, |r| {
        let name = boat.b.faces()[r.0 as usize].name.joined();
        let e = boat.edges_near(r.1, 0.05).values().map(|x| x.0.sqrt()).fold(f64::MAX, f64::min);
        format!("{name} {:.5?} h {:.1e}: {:.1e} {:.1e}, edge {e:.1e} off", r.1, r.2, r.3, r.4)
    });
    Ok(())
}

/// phi over the faces of one index or name, evenly by area, and the outliers a cluster at a time.
fn one_face(shell: &Solid, sweep: &Sweep, n: usize, which: &str) -> Result<(), String> {
    let name = |f: usize| shell.b.faces()[f].name.joined();
    let faces: Vec<usize> = (0..shell.b.faces().len())
        .filter(|&f| f.to_string() == which || name(f) == which)
        .collect();
    if faces.is_empty() {
        return Err(format!("no face {which}"));
    }
    for f in faces {
        let tris = (0..shell.tris.len()).filter(|&i| shell.of[i] as usize == f);
        let tris: Vec<usize> = tris.collect();
        let mut sum = vec![];
        for &i in &tris {
            let [a, b, c] = shell.tri(i as u32);
            let w = norm(cross(sub(b, a), sub(c, a)));
            sum.push(sum.last().copied().unwrap_or(0.) + w);
        }
        let Some(&all) = sum.last() else { continue };
        let sides = trims(&shell.b, f);
        let surface = &shell.b.faces()[f].surface;
        let rows = par::indices(n, |i| {
            let mut g = Rng::of(12, i as u64);
            let x = g.next() * all;
            let k = tris[sum.partition_point(|&y| y < x).min(tris.len() - 1)];
            let (_, x, _, uv) = shell.sample_uv(k, &mut g);
            let kept = winds_in_turns(surface, &sides, uv) && shell.trimmed(f as u32, x);
            (x, uv, kept, sweep.phi(x, f64::MIN))
        });
        let mut rows: Vec<_> = rows.into_iter().filter(|r| r.2).collect();
        println!("  face {f} {}", name(f));
        spread("|phi|", rows.iter().map(|r| r.3 .0.abs()).collect());
        rows.retain(|r| r.3 .0.abs() > CLAIM);
        rows.sort_by(|a, b| b.3 .0.abs().total_cmp(&a.3 .0.abs()));
        let mut seen: Vec<P> = vec![];
        rows.retain(|r| {
            let new = seen.iter().all(|&q| distance(q, r.0) > 0.15);
            if new { seen.push(r.0) }
            new
        });
        first("places above 1e-3, the worst of each 0.15 mm", &rows, |r| {
            format!("{:.6?} uv {:.6?} t {:.7} phi {:.3e}", r.0, r.1, r.3 .1, r.3 .0)
        });
        recheck(sweep, rows.iter().map(|r| (r.0, r.3 .0)).collect());
    }
    Ok(())
}

fn boundary(shell: &Solid, sweep: &Sweep, n: usize) {
    let picks = shell.draw(n, n / 1000, &mut Rng::of(3, 0));
    let name = |f: u32| shell.b.faces()[f as usize].name.joined();
    let sides = par::indices(shell.b.faces().len(), |f| trims(&shell.b, f));
    let faces = par::indices(picks.len(), |i| {
        let (f, x, m, uv) = shell.sample_uv(picks[i], &mut Rng::of(4, i as u64));
        // held to the trims in space, and by its own parameters: a foot can run on to another
        // layer of a folded surface, past the trims and yet near the face
        let surface = &shell.b.faces()[f as usize].surface;
        let kept = shell.trimmed(f, x) && winds_in_turns(surface, &sides[f as usize], uv);
        let (d, t) = sweep.phi(x, f64::MIN);
        (f, x, d, t, kept, if kept { proved(sweep, x, d, m) } else { None })
    });
    let out = faces.iter().filter(|r| !r.4).count();
    println!("  {out} of the points drawn fell outside the trims");
    let faces: Vec<_> = faces.into_iter().filter(|r| r.4).collect();
    let mut seen = vec![0; shell.b.faces().len()];
    faces.iter().for_each(|r| seen[r.0 as usize] += 1);
    let few = (0..seen.len()).filter(|&f| seen[f] < 3).collect::<Vec<_>>();
    println!("  faces with fewer than 3 points: {few:?}");
    spread("faces, |phi|", faces.iter().map(|r| r.2.abs()).collect());
    spread("faces, phi > 0 (outside)", faces.iter().map(|r| r.2).filter(|&d| d > 0.).collect());
    spread("faces, phi < 0 (inside)", faces.iter().map(|r| -r.2).filter(|&d| d > 0.).collect());
    let mean = faces.iter().map(|r| r.2).sum::<f64>() / faces.len() as f64;
    println!("  mean signed phi {mean:.2e}");
    let bad: Vec<_> = faces.iter().filter(|r| r.2.abs() > CLAIM).collect();
    first("face points with |phi| above 1e-3", &bad, |r| {
        // the sweep's own point nearest p, and how far the shell is from it
        let m = at(r.3);
        let q = m.back(r.1);
        let y = m.go(sweep.boat.exact(q, sweep.boat.coarse(q)).foot);
        let (d, back) = (sweep.phi(y, f64::MIN).0, shell.exact(y, shell.coarse(y)).d);
        format!(
            "{} [{}] {:.6?} phi {:.3e} at t {:.7}; the nearest swept point has phi {d:.0e} and \
             stands {back:.2e} from the shell",
            name(r.0), r.0, r.1, r.2, r.3
        )
    });
    recheck(sweep, bad.iter().map(|r| (r.1, r.2)).collect());
    // and some at random, the kernel's reading being an upper bound of phi as this file's is
    let some = faces.iter().step_by(faces.len() / 40 + 1);
    let over = some.map(|r| (r.2 - again(sweep, r.1)[1], r.1));
    let over = over.max_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
    println!("  of 40 at random the kernel reads {:.1e} lower at most, at {:.6?}", over.0, over.1);
    let mut worst: BTreeMap<u32, (usize, f64)> = BTreeMap::new();
    for r in &bad {
        let w = worst.entry(r.0).or_default();
        *w = (w.0 + 1, if r.2.abs() > w.1.abs() { r.2 } else { w.1 });
    }
    for (f, (k, d)) in &worst {
        println!("    face {f} {}: {k} of {} points, worst {d:.3e}", name(*f), seen[*f as usize]);
    }
    let open: Vec<_> = faces.iter().filter(|r| r.5.is_none_or(|h| h > CLAIM)).collect();
    first("face points with no true boundary proved within 1e-3", &open, |r| {
        format!("{} [{}] {:.6?} phi {:.2e}, proved within {:?}", name(r.0), r.0, r.1, r.2, r.5)
    });
    let outward = |x: P| {
        let n = shell.feet(x, 3. * shell.sag, false).and_then(|h| normalised(h.n));
        n.unwrap_or([0.; 3])
    };
    let k = (n / shell.b.edges().len()).max(5);
    let edges = par::indices(shell.b.edges().len() * k, |i| {
        let e = &shell.b.edges()[i / k];
        let w = Rng::of(5, i as u64).next();
        let x = e.point(e.t[0] + (e.t[1] - e.t[0]) * w, shell.b.vertices());
        let phi = sweep.phi(x, f64::MIN);
        (i / k, x, phi, proved(sweep, x, phi.0, outward(x)))
    });
    let points = par::indices(shell.b.vertices().len(), |i| {
        let x = shell.b.vertices()[i].p;
        let phi = sweep.phi(x, f64::MIN);
        (i, x, phi, proved(sweep, x, phi.0, outward(x)))
    });
    for (what, rows) in [("edges", edges), ("vertices", points)] {
        spread(&format!("{what}, |phi|"), rows.iter().map(|r| r.2 .0.abs()).collect());
        let bad: Vec<_> = rows.iter().filter(|r| r.3.is_none_or(|h| h > CLAIM)).collect();
        first(&format!("{what} with no true boundary proved within 1e-3"), &bad, |r| {
            let mut on: Vec<String> = vec![];
            if what == "edges" {
                on = shell.uses[r.0].iter().map(|u| name(u.0)).collect();
            }
            format!("{} {:.6?} phi {:.3e} at t {:.7}, {:?} {on:?}", r.0, r.1, r.2 .0, r.2 .1, r.3)
        });
        let far = rows.iter().filter(|r| r.2 .0.abs() > CLAIM);
        recheck(sweep, far.map(|r| (r.1, r.2 .0)).collect());
    }
}

/// Points of the true boundary found from the boat and the motion, and how far the shell is.
fn envelope(shell: &Solid, sweep: &Sweep, n: usize) {
    let boat = sweep.boat;
    let picks = boat.draw(n, 10, &mut Rng::of(6, 0));
    let ends: Vec<usize> = (0..boat.segs.len()).collect();
    // the speed of a boat's point along a direction of the boat, by a central difference
    let rate = |x: P, m: P, t: f64| {
        let h = 1e-6;
        dot(sub(at(t + h).go(x), at(t - h).go(x)), at(t).turn(m)) / (2. * h)
    };
    let edge_points = n;
    let found = par::indices(picks.len() + edge_points, |i| {
        let mut g = Rng::of(7, i as u64);
        let mut out = vec![];
        let mut keep = |x: P, t: f64, on: (char, u32)| {
            let y = at(t).go(x);
            if sweep.phi(y, -1e-6).0 >= -1e-6 {
                let d = shell.coarse(y);
                out.push((y, t, on, if d.abs() < NEAR { shell.exact(y, d).d } else { d }));
            }
        };
        if i < picks.len() {
            let (f, x, m) = boat.sample(picks[i], &mut g);
            if !boat.trimmed(f, x) {
                return out;
            }
            keep(x, 0., ('f', f));
            keep(x, 1., ('f', f));
            let k = 400;
            let mut a = (0., rate(x, m, 0.));
            for j in 1..=k {
                let b = (j as f64 / k as f64, rate(x, m, j as f64 / k as f64));
                if a.1 * b.1 <= 0. {
                    let (mut lo, mut hi) = (a.0, b.0);
                    for _ in 0..45 {
                        let c = 0.5 * (lo + hi);
                        if rate(x, m, c) * a.1 > 0. { lo = c } else { hi = c }
                    }
                    keep(x, 0.5 * (lo + hi), ('f', f));
                }
                a = b;
            }
        } else {
            // an edge's point at a pose where one of its faces leaves and the other enters
            let s = &boat.segs[ends[(g.next() * ends.len() as f64) as usize]];
            let edge = &boat.b.edges()[s.edge as usize];
            let u = s.t[0] + (s.t[1] - s.t[0]) * g.next();
            let x = edge.point(u, boat.b.vertices());
            let ns: Vec<P> = boat.uses[s.edge as usize]
                .iter()
                .map(|&(f, _, [l, c])| {
                    let face = &boat.b.faces()[f as usize];
                    let pc = &face.loops[l][c].pcurve;
                    let uv = pc.at(u, edge, &face.surface, boat.b.vertices());
                    normal(&face.surface, uv, face.reversed)
                })
                .collect();
            for _ in 0..12 {
                let t = g.next();
                let v = ns.iter().map(|&m| rate(x, m, t));
                let (lo, hi) = v.fold((f64::MAX, f64::MIN), |(l, h), v| (l.min(v), h.max(v)));
                if lo <= 0. && hi >= 0. {
                    keep(x, t, ('e', s.edge));
                }
            }
        }
        out
    });
    let rows: Vec<_> = found.into_iter().flatten().collect();
    let part = |c: char| rows.iter().filter(move |r| r.2 .0 == c).map(|r| r.3.abs()).collect();
    spread("from the boat's faces, distance to the shell", part('f'));
    spread("from the boat's edges, distance to the shell", part('e'));
    let mut hit = vec![false; shell.b.faces().len()];
    for r in &rows {
        if let Some(h) = shell.feet(r.0, CLAIM + 3. * shell.sag, false) {
            if h.on.0 == 'f' {
                hit[h.on.1 as usize] = true
            }
        }
    }
    println!("  {} of {} shell faces met", hit.iter().filter(|&&h| h).count(), hit.len());
    let bad: Vec<_> = rows.iter().filter(|r| r.3.abs() > CLAIM).collect();
    first("true boundary points more than 1e-3 from the shell", &bad, |r| {
        let (d, t) = sweep.phi(r.0, f64::MIN);
        format!("{:?} t {:.7} {:.6?} shell {:.3e}, phi {d:.1e} at {t:.6}", r.2, r.1, r.0, r.3)
    });
}

fn membership(shell: &Solid, sweep: &Sweep, n: usize) {
    let (lo, hi) = hull(&shell.pts);
    let picks = shell.draw(n, 4, &mut Rng::of(8, 0));
    let rows = par::indices(n + 4 * picks.len(), |i| {
        let mut g = Rng::of(9, i as u64);
        let p = if i < n {
            std::array::from_fn(|k| lo[k] - 1. + (hi[k] - lo[k] + 2.) * g.next())
        } else {
            let j = i - n;
            let (_, x, m) = shell.sample(picks[j / 4], &mut Rng::of(10, (j / 4) as u64));
            add(x, scale(m, [5e-3, -5e-3, 2e-2, -2e-2][j % 4]))
        };
        let c = shell.coarse(p);
        let d = if c.abs() < NEAR { shell.exact(p, c).d } else { c };
        // past the sag of the faces by p the rays say which side, a sign read at a sliver's edge
        // being weak
        let clear = d.abs() > 1.2 * shell.sag_near(p, d.abs() + shell.sag);
        let odd = clear && shell.within(p) != (d < 0.);
        (p, if odd { -d } else { d }, sweep.phi(p, 0.), odd, i < n)
    });
    for (what, wide) in [("through the box", true), ("near the shell", false)] {
        let of: Vec<_> = rows.iter().filter(|r| r.4 == wide).collect();
        let clear = of.iter().filter(|r| r.1.abs() > 2e-3).count();
        let into = of.iter().filter(|r| r.1 < 0.).count();
        println!("  {what}: {} points, {clear} further than 2e-3, {into} inside", of.len());
        let bad: Vec<_> =
            of.iter().filter(|r| r.1.abs() > 2e-3 && (r.1 < 0.) != (r.2 .0 < 0.)).collect();
        first("they disagree at", &bad, |r| {
            let (d, t) = sweep.phi(r.0, f64::MIN);
            format!("{:.6?} shell {:.3e}, phi {d:.3e} at t {t:.7}", r.0, r.1)
        });
    }
    let odd = rows.iter().filter(|r| r.3).count();
    println!("  the sign at the nearest feature was put right by the rays at {odd} points");
    for r in rows.iter().filter(|r| r.3).take(20) {
        println!("    {:.6?} {:.3e} now, phi {:.3e}", r.0, r.1, sweep.phi(r.0, f64::MIN).0);
    }
}

fn volume(shell: &Solid, sweep: &Sweep, n: usize) {
    let (lo, hi) = hull(&shell.pts);
    let (lo, hi) = (lo.map(|x| x - 0.5), hi.map(|x| x + 0.5));
    let side = [0, 1, 2].map(|k| hi[k] - lo[k]);
    let cell = (side[0] * side[1] * side[2]).cbrt() / n as f64;
    let m = side.map(|s| (s / cell).ceil() as usize);
    let step: P = std::array::from_fn(|k| side[k] / m[k] as f64);
    // two points a cell: their difference gives the error of the mean
    let runs = par::indices(m[0] * m[1], |i| {
        let mut g = Rng::of(11, i as u64);
        let (mut sum, mut var) = (0., 0.);
        for k in 0..m[2] {
            let at = [i % m[0], i / m[0], k];
            let x = [0, 1].map(|_| {
                let p = std::array::from_fn(|j| lo[j] + step[j] * (at[j] as f64 + g.next()));
                (sweep.phi(p, 0.).0 < 0.) as u8 as f64
            });
            sum += 0.5 * (x[0] + x[1]);
            var += 0.25 * (x[0] - x[1]).powi(2);
        }
        (sum, var)
    });
    let c = step[0] * step[1] * step[2];
    let v = c * runs.iter().map(|r| r.0).sum::<f64>();
    let e = c * runs.iter().map(|r| r.1).sum::<f64>().sqrt();
    println!("  by phi alone {v:.1} +- {e:.1} (one sigma), {} points", 2 * m[0] * m[1] * m[2]);
}

/// The places where a loop crosses itself, wider than 1e-6 mm, the widest first.
fn loops(b: &Brep) {
    let rows = par::indices(b.faces().len(), |i| {
        let f = &b.faces()[i];
        f.loops.iter().flat_map(|l| crossed(b, i, l)).collect::<Vec<_>>()
    });
    let mut rows: Vec<_> = rows.into_iter().flatten().collect();
    rows.sort_by(|a, b| b.0.total_cmp(&a.0));
    let past = rows.iter().filter(|r| r.0 > r.1).count();
    println!("  {} places wider than 1e-6, {past} than the tolerance of their edges", rows.len());
    for (width, tol, face, edges, x) in rows {
        let name = format!("{:?}", b.faces()[face].name);
        let name = name.split("face: ").last().unwrap().trim_end_matches(" }").to_string();
        println!(
            "    {name} [{face}] edges {edges:?} width {width:.2e} (tolerance {tol:.1e}) {x:.6?}"
        );
    }
}
/// A loop's crossings: the width, the edges' tolerance, the face, the edges and the place.
fn crossed(b: &Brep, i: usize, l: &[Coedge]) -> Vec<(f64, f64, usize, [usize; 2], P)> {
    let s = &b.faces()[i].surface;
    let mut at: Vec<([f64; 2], usize)> = vec![];
    for u in l {
        let e = &b.edges()[u.edge.index()];
        let mut ts = e.t.to_vec();
        if let EdgeCurve::Curve(Curve::BSpline(c)) = &e.curve {
            ts.extend(c.knots.iter().filter(|&&k| k > e.t[0] && k < e.t[1]));
        }
        ts.sort_by(f64::total_cmp);
        ts.dedup();
        let n = 8.max(60 / (ts.len() - 1));
        let on = |w: &[f64]| {
            let (a, z) = (w[0], w[1]);
            (0..n).map(move |k| a + (z - a) * k as f64 / n as f64)
        };
        let mut t: Vec<f64> = ts.windows(2).flat_map(on).chain([e.t[1]]).collect();
        if u.reversed {
            t.reverse();
        }
        t.pop();
        at.extend(t.iter().map(|&t| (u.pcurve.at(t, e, s, b.vertices()), u.edge.index())));
    }
    let n = at.len();
    let world: Vec<P> = at.iter().map(|x| s.point(x.0)).collect();
    let side = |i: usize| (at[i].0, at[(i + 1) % n].0);
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let span = |i: usize, k: usize| {
        let (p, q) = side(i);
        (p[k].min(q[k]), p[k].max(q[k]))
    };
    // how far the way out along the part cut off stands from the way back
    let width = |x: P, part: Vec<usize>| {
        let every = part.len().div_ceil(2000);
        let way = part.into_iter().step_by(every).map(|k| world[k]);
        let line: Vec<P> = [x].into_iter().chain(way).chain([x]).collect();
        let far = |k: &usize| distance(x, line[*k]);
        let z = (0..line.len()).max_by(|a, b| far(a).total_cmp(&far(b))).unwrap();
        let off = |p: &P| {
            let near = |w: &[P]| on_segment(*p, w[0], w[1]).1;
            line[z..].windows(2).map(near).fold(f64::MAX, f64::min).sqrt()
        };
        line[..=z].iter().map(off).filter(|d| *d < 1e9).fold(0., f64::max)
    };
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| span(i, 0).0.total_cmp(&span(j, 0).0));
    let (mut open, mut out): (Vec<usize>, Vec<_>) = (vec![], vec![]);
    for &a in &order {
        open.retain(|&j| span(j, 0).1 >= span(a, 0).0);
        for &c in &open {
            let (i0, j0) = (a.min(c), a.max(c));
            let ((p, q), (v, w)) = (side(i0), side(j0));
            let beside = j0 == i0 + 1 || i0 == 0 && j0 == n - 1;
            let apart = span(a, 1).0 > span(c, 1).1 || span(c, 1).0 > span(a, 1).1;
            let one = |a, b, c, d| (turn(a, b, c) > 0.) == (turn(a, b, d) > 0.);
            if beside || apart || one(p, q, v, w) || one(v, w, p, q) {
                continue;
            }
            let k = turn(v, w, p) / (turn(v, w, p) - turn(v, w, q));
            let x = s.point([p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1])]);
            let wide = width(x, (i0 + 1..=j0).collect())
                .min(width(x, (j0 + 1..n).chain(0..=i0).collect()));
            let edges = [at[i0].1, at[j0].1];
            let tol = edges.map(|e| b.edges()[e].tol()).into_iter().fold(0., f64::max);
            if wide > 1e-6 {
                out.push((wide, tol, i, edges, x));
            }
        }
        open.push(a);
    }
    out
}
