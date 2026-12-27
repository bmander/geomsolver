//! Whether the motion covers a finished sheet somewhere.
//!
//! The tracer starts from lines a unit apart, and a sheet that dives under
//! another between them, by a few micrometres over a millimetre or two, is
//! drawn whole: its trims close without the ones about the dip. A sheet is
//! therefore read inside its trims too. A point of it that some pose of the
//! tool holds is under the boundary, and between it and a neighbour that
//! none holds runs a trim that was missed.
use super::piece::{ways, within, Arcs, At, Material, Ring};
use super::solve::{align, Leaf};
use super::source::Source;
use crate::{
    query::Located,
    swept::{degree::Missed, member::Depth},
    util::space::*,
    topo::EdgeCurve,
    V,
};

/// How far apart a sheet is read, as a part of the tool's size.
const APART: f64 = 0.02;

/// How many readings at least and at most along either side of a chart.
const COUNT: [f64; 2] = [4., 24.];

/// How many steps from a covered reading to the next, and how near the place
/// the sheet comes clear at is found.
const OUT: usize = 8;
const CLOSE: f64 = 0.02;

/// A leaf's rings, as they were traced and in its chart, and their box there.
struct Outline {
    flat: Vec<Vec<At>>,
    rings: Vec<Vec<[f64; 2]>>,
    domain: [[f64; 2]; 2],
}

impl Outline {
    fn of(m: &Material, arcs: &Arcs, leaf: &Leaf) -> Outline {
        let flat: Vec<_> = leaf.piece.rings.iter().map(|r| m.flatten(arcs, r)).collect();
        let mut loops: Vec<Vec<V>> = flat.iter().map(|f| f.iter().map(|a| a.args).collect()).collect();
        align(m, &mut loops);
        let rings: Vec<Vec<[f64; 2]>> = loops
            .iter()
            .zip(&flat)
            .map(|(l, f)| l.iter().zip(f).map(|(x, a)| leaf.plane(*x, a.world)).collect())
            .collect();
        let mut domain = [[f64::MAX, f64::MIN]; 2];
        for p in rings.iter().flatten() {
            for k in 0..2 {
                domain[k] = [domain[k][0].min(p[k]), domain[k][1].max(p[k])];
            }
        }
        Outline { flat, rings, domain }
    }
    fn holds(&self, ab: [f64; 2]) -> bool {
        self.rings.iter().filter(|r| within(ab, r)).count() % 2 == 1
    }

    /// Whether a point lies between a trim and the chord of two stations of
    /// it, so that the ring does not tell its side.
    fn by_a_trim(&self, p: V) -> bool {
        self.flat.iter().any(|r| {
            let n = r.len();
            let at = |i: usize| r[i % n].world;
            let way = |i: usize| normalised(sub(at(i + 1), at(i)));
            (0..n).any(|i| {
                let along = sub(at(i + 1), at(i));
                let f = (dot(sub(p, at(i)), along) / dot(along, along).max(1e-300)).clamp(0., 1.);
                let off = distance(add(at(i), scale(along, f)), p);
                // An arc is off its chord by an eighth of its turn. At a
                // corner the turn is none of the arc's.
                let turn = [i + n - 1, i + 1].iter().filter_map(|&k| Some(norm(sub(way(k)?, way(i)?)))).fold(0., f64::max);
                off < norm(along) * (0.25 * turn).min(0.05)
            })
        })
    }
}

/// Where a leaf is covered by more than `deep`, each with the places about it
/// where the leaf comes clear.
pub fn covered(m: &Material, arcs: &Arcs, leaf: &Leaf, source: &Located, deep: f64) -> Vec<Missed> {
    let outline = Outline::of(m, arcs, leaf);
    let Outline { flat, domain, .. } = &outline;
    let middle = domain.map(|[a, b]| 0.5 * (a + b));
    let tangents = leaf.tangents(middle);
    let step = APART * m.src.tool.size();
    let n = [0, 1].map(|k| {
        let length = norm(tangents[k]) * (domain[k][1] - domain[k][0]);
        (length / step).ceil().clamp(COUNT[0], COUNT[1]) as usize
    });
    let at = |i: usize, j: usize| {
        let f = [(i as f64 + 0.5) / n[0] as f64, (j as f64 + 0.5) / n[1] as f64];
        [0, 1].map(|k| domain[k][0] + f[k] * (domain[k][1] - domain[k][0]))
    };
    let mut depth = Depth::default();
    let mut read = |ab: [f64; 2]| {
        if !outline.holds(ab) {
            return None;
        }
        let p = leaf.point(ab);
        let near = flat.iter().flatten().min_by(|a, b| distance(a.world, p).total_cmp(&distance(b.world, p)))?;
        let found = depth.cover(source, m.src.path, [0., 1.], p, deep, near.args[2].clamp(0., 1.));
        Some((p, matches!(found, Ok(Some(_))) && !outline.by_a_trim(p)))
    };
    let mut out = vec![];
    for i in 0..n[0] {
        for j in 0..n[1] {
            let x = at(i, j);
            let Some((p, true)) = read(x) else { continue };
            let [a, b] = leaf.tangents(x);
            let Some(normal) = normalised(cross(a, b)) else { continue };
            // Out from there on the sheet, each way as far as the next
            // reading, and to where it first comes clear.
            let room = [0, 1].map(|k| (domain[k][1] - domain[k][0]) / n[k] as f64);
            let mut clear = vec![];
            for w in 0..8 {
                let (sin, cos) = (0.25 * std::f64::consts::PI * w as f64).sin_cos();
                let on = |f: f64| [x[0] + f * cos * room[0], x[1] + f * sin * room[1]];
                let Some(k) = (1..=OUT).find(|&k| !matches!(read(on(k as f64 / OUT as f64)), Some((_, true)))) else { continue };
                let [mut under, mut over] = [k - 1, k].map(|k| k as f64 / OUT as f64);
                if read(on(over)).is_none() {
                    continue;
                }
                while distance(leaf.point(on(under)), leaf.point(on(over))) > CLOSE {
                    let f = 0.5 * (under + over);
                    match read(on(f)) {
                        Some((_, true)) => under = f,
                        _ => over = f,
                    }
                }
                clear.push([under, over].map(|f| leaf.point(on(f))));
            }
            out.push(Missed { under: p, clear, normal });
        }
    }
    out
}

/// Where the motion covers a generator's sheet with no trim on the way there
/// from its rings. A region that lacks a trim cannot be divided, and has no
/// leaf to be read.
pub fn astray(m: &Material, arcs: &Arcs, rings: &[Ring], source: &Located, deep: f64) -> Vec<Missed> {
    let ways = ways(m, arcs, rings);
    let of = |way: &Vec<V>| {
        let mut depth = Depth::default();
        let from = m.jet(*way.first()?)?.0;
        let mut clear: Option<V> = None;
        for &x in way.iter().skip(1).filter(|x| (0. ..=1.).contains(&x[2])) {
            let (p, d, ..) = m.jet(x)?;
            match depth.cover(source, m.src.path, [0., 1.], p, deep, x[2]) {
                // On the other side of a trim it is covered from the start.
                Ok(Some(_)) => return Some(Missed { under: p, clear: vec![[p, clear?]], normal: normalised(m.outward(&d))? }),
                Ok(None) if distance(from, p) > 5. * CLOSE => clear = Some(p),
                Ok(None) => {}
                Err(_) => return None,
            }
        }
        None
    };
    crate::util::par::indices(ways.len(), |i| of(&ways[i])).into_iter().flatten().collect()
}

/// Whether a leaf comes within `reach` of a point, inside its trims or by
/// them.
fn comes_to(m: &Material, arcs: &Arcs, leaf: &Leaf, p: V, reach: f64) -> bool {
    let o = Outline::of(m, arcs, leaf);
    // By a trim, which bends away from the chord of two stations by less
    // than a part of it.
    let by = o.flat.iter().any(|r| {
        (0..r.len()).any(|i| {
            let (a, b) = (r[i].world, r[(i + 1) % r.len()].world);
            let along = sub(b, a);
            let f = (dot(sub(p, a), along) / dot(along, along).max(1e-300)).clamp(0., 1.);
            distance(add(a, scale(along, f)), p) < reach + 0.05 * norm(along)
        })
    });
    if by {
        return true;
    }
    const N: usize = 24;
    let place = |k: usize, i: usize| o.domain[k][0] + (i as f64 + 0.5) / N as f64 * (o.domain[k][1] - o.domain[k][0]);
    let off = |ab: [f64; 2]| distance(leaf.point(ab), p);
    let foot = |mut x: [f64; 2]| {
        for _ in 0..20 {
            let [a, b] = leaf.tangents(x);
            let w = sub(p, leaf.point(x));
            let (aa, ab, bb) = (dot(a, a), dot(a, b), dot(b, b));
            let det = aa * bb - ab * ab;
            if !(det > 1e-12 * aa * bb) {
                break;
            }
            let step = [(dot(w, a) * bb - dot(w, b) * ab) / det, (dot(w, b) * aa - dot(w, a) * ab) / det];
            x = [0, 1].map(|k| (x[k] + step[k]).clamp(o.domain[k][0], o.domain[k][1]));
        }
        x
    };
    // From the nearest place inside, and from the nearest on the trims.
    let inside = (0..N * N).map(|i| [place(0, i / N), place(1, i % N)]).filter(|x| o.holds(*x));
    let nearest = |all: &mut dyn Iterator<Item = [f64; 2]>| all.min_by(|a, b| off(*a).total_cmp(&off(*b)));
    [nearest(&mut inside.into_iter()), nearest(&mut o.rings.iter().flatten().copied())]
        .into_iter()
        .flatten()
        .map(foot)
        .any(|x| off(x) < reach && o.holds(x))
}

/// Corners the tool starts or stops with that stand out of every sheet.
///
/// A corner that comes out through a sheet by a few hundredths leaves a trim
/// about it too small for the tracer's lines and for `covered`. But where a
/// ball just outside the corner is in no pose of the tool, the boundary runs
/// between the two, and a sheet has to come there. Each edge from such a
/// corner goes under at the trim that was missed.
pub fn bare(src: &Source, leaves: &[(&Leaf, Arcs)], source: &Located, deep: f64) -> Vec<Missed> {
    let tool = src.tool;
    let near = 2. * deep;
    let mut depth = Depth::default();
    let mut out = vec![];
    for t in [0., 1.] {
        let Ok(pose) = src.path.at(t) else { continue };
        for (i, v) in tool.vertices().iter().enumerate() {
            // Its edges, each from the corner on.
            let edges: Vec<_> = tool
                .edges()
                .iter()
                .filter_map(|e| {
                    let EdgeCurve::Curve(c) = &e.curve else { return None };
                    let end = (0..2).find(|&k| e.v[k].index() == i)?;
                    let (from, to) = (e.t[end], e.t[1 - end]);
                    Some(move |f: f64| c.d1(from + f * (to - from)).0)
                })
                .collect();
            let ahead = edges.iter().filter_map(|e| normalised(sub(e(0.01), v.p)));
            let Some(way) = normalised(ahead.fold([0.; 3], sub)).map(|w| pose.vector(w)) else { continue };
            let p = pose.point(v.p);
            let clear = |depth: &mut Depth, x: V| depth.clears(source, src.path, [0., 1.], x, 0.25 * near, t);
            if !clear(&mut depth, add(p, scale(way, near))) {
                continue;
            }
            let met = |(leaf, arcs): &(&Leaf, Arcs)| comes_to(&Material::new(src, leaf.piece.generator), arcs, leaf, p, 2. * near);
            if leaves.iter().any(met) {
                continue;
            }
            const STEPS: usize = 64;
            for e in &edges {
                let at = |k: usize| pose.point(e(k as f64 / STEPS as f64));
                let mut under = |k: &usize| matches!(depth.cover(source, src.path, [0., 1.], at(*k), deep, t), Ok(Some(_)));
                if let Some(k) = (1..=STEPS).find(&mut under) {
                    out.push(Missed { under: at(k), clear: vec![[at(k), at(k - 1)]], normal: way });
                }
            }
        }
    }
    out
}
