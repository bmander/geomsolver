//! Sew the fitted faces along one curve per stretch of trim.
//!
//! Each stretch is one cubic spline in seven coordinates: the point in
//! space and the two chart points of the faces it separates. The three
//! curves so share a parameter, and its error bounds all their gaps.
use super::{piece::*, refine, widen};
use super::solve::{align, creases, Leaf, Sheet};
use super::source::Source;
use super::spline::{Band, Basis, Rows};
use super::tensor::{firm, least};
use crate::{
    geom::{Curve, Frame, Surface},
    nurbs::{BSpline, Net},
    swept::degree::Seam,
    topo::{Brep, Coedge, Editor, EdgeCurve, Face, Pcurve},
    util::space::*,
    KernelError, V,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
};

type Wide = [f64; 7];

/// A use of one stretch by a face, with its chart points in the
/// stretch's own direction.
struct Side {
    face: usize,
    ring: usize,
    place: usize,
    reversed: bool,
    /// The side of the stretch's stations it lies on.
    side: usize,
    chart: Vec<[f64; 2]>,
}

/// The clamped cubic through 'data' on breaks added where it misses by
/// 'tol'. A chart point misses by its image under the tangents of its
/// surface, as a grazing chart stretches some directions many times.
fn spline(data: &[Wide], tangents: &[[[V; 2]; 2]], on: &[bool], tol: f64) -> (Basis, Vec<Wide>, f64) {
    let gap = |a: &Wide, b: &Wide| (0..7).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt();
    let mut s = vec![0.];
    for w in data.windows(2) {
        s.push(s[s.len() - 1] + gap(&w[0], &w[1]).max(1e-9));
    }
    // Points between the stations fix every span.
    let n = data.len();
    let between = if n < 4 { 7 } else { 5 };
    let (mut xs, mut ys, mut near) = (vec![], vec![], vec![]);
    // A corner of either chart, where a trim meets a source knot, is not
    // interpolated over.
    let turn = |i: usize| {
        let (h, l) = (s[i] - s[i - 1], s[i + 1] - s[i]);
        (0..7).map(|k| (data[i][k] - data[i - 1][k]) * (data[i + 1][k] - data[i][k])).sum::<f64>() / (h * l)
    };
    let corner: Vec<bool> = (0..n).map(|i| i > 0 && i + 1 < n && (on[i] || turn(i) < 0.9)).collect();
    for i in 0..n - 1 {
        let mut lo = i;
        while i - lo < 2 && lo > 0 && !corner[lo] {
            lo -= 1;
        }
        let mut hi = i + 1;
        while hi - i < 3 && hi + 1 < n && !corner[hi] {
            hi += 1;
        }
        let count = (hi - lo + 1).min(4);
        let a = i.saturating_sub(1).clamp(lo, hi + 1 - count);
        for j in 0..between {
            let x = s[i] + (s[i + 1] - s[i]) * j as f64 / between as f64;
            let mut y = [0.; 7];
            for p in a..a + count {
                let w: f64 = (a..a + count).filter(|q| *q != p).map(|q| (x - s[q]) / (s[p] - s[q])).product();
                (0..7).for_each(|k| y[k] += w * data[p][k]);
            }
            xs.push(x);
            near.push([i, i + 1]);
            ys.push(if j == 0 { data[i] } else { y });
        }
    }
    xs.push(s[n - 1]);
    near.push([n - 2, n - 1]);
    ys.push(data[n - 1]);
    let corners: Vec<f64> = (0..n).filter(|&i| corner[i]).map(|i| s[i]).collect();
    let mut creases: Vec<f64> = (1..n - 1).filter(|&i| on[i] && turn(i) < 0.999).map(|i| s[i]).collect();
    let mut breaks = vec![0.];
    breaks.extend(&creases);
    breaks.push(s[n - 1]);
    loop {
        let basis = Basis::new(3, &breaks, &creases);
        let rows = Rows::new(&basis, &xs);
        let m = basis.len();
        let mut band = Band::new(m, 4);
        let mut rhs = vec![0.; 7 * m];
        for (i, y) in ys.iter().enumerate() {
            let (first, row) = rows.row(i);
            let w = if i == 0 || i + 1 == ys.len() { 1e8 } else { 1. };
            band.add_row(first, row, w);
            for (j, b) in row.iter().enumerate() {
                (0..7).for_each(|k| rhs[7 * (first + j) + k] += w * b * (y[k] - ys[0][k]));
            }
        }
        band.smooth(1e-22);
        band.factor().solve::<7>(&mut rhs);
        let mut poles: Vec<Wide> = rhs.chunks(7).map(|p| std::array::from_fn(|k| p[k] + ys[0][k])).collect();
        poles[0] = ys[0];
        poles[m - 1] = ys[ys.len() - 1];
        let spans = breaks.len() - 1;
        let mut worst = vec![(0f64, 0usize); spans];
        for (i, y) in ys.iter().enumerate() {
            let (first, row) = rows.row(i);
            let mut e = [0.; 7];
            (0..7).for_each(|k| e[k] = row.iter().enumerate().map(|(j, b)| b * poles[first + j][k]).sum::<f64>() - y[k]);
            let world = [e[0], e[1], e[2]];
            let firm = near[i].iter().flat_map(|&j| tangents[j]).filter(|d| norm(d[0]) > 0.).map(firm).fold(1., f64::max);
            let e = near[i].iter().flat_map(|&j| tangents[j].iter().zip([3, 5])).map(|(d, k)| {
                norm(sub(add(scale(d[0], e[k]), scale(d[1], e[k + 1])), world))
            });
            let e = firm * e.fold(norm(world), f64::max);
            let k = breaks[1..spans].partition_point(|b| *b <= xs[i]);
            worst[k] = (worst[k].0.max(e), worst[k].1 + 1);
        }
        let mut next = vec![breaks[0]];
        for k in 0..spans {
            if worst[k].0 > tol && worst[k].1 > 4 {
                next.push(0.5 * (breaks[k] + breaks[k + 1]));
            }
            next.push(breaks[k + 1]);
        }
        if next.len() == breaks.len() {
            // Only a corner that no smooth spans can turn becomes a break.
            let turned = creases.len();
            for k in (0..spans).filter(|&k| worst[k].0 > tol) {
                let (a, b) = (breaks[k.max(1) - 1], breaks[(k + 2).min(spans)]);
                let mid = 0.5 * (breaks[k] + breaks[k + 1]);
                let c = corners.iter().filter(|c| **c >= a && **c <= b && !creases.contains(c));
                if let Some(&c) = c.min_by(|x, y| (*x - mid).abs().total_cmp(&(*y - mid).abs())) {
                    creases.push(c);
                }
            }
            if creases.len() > turned {
                // The spans halved toward the corner are not kept: one that ends
                // just beside it can hold no point that fixes its controls.
                breaks = vec![0.];
                breaks.extend(&creases);
                breaks.push(s[n - 1]);
                breaks.sort_by(f64::total_cmp);
                continue;
            }
            return (basis, poles, worst.iter().map(|w| w.0).fold(0., f64::max));
        }
        breaks = next;
    }
}

/// Disjoint sets, each known by the least of its members.
pub struct Union(pub Vec<usize>);
impl Union {
    pub fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    pub fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        self.0[a.max(b)] = a.min(b);
    }
}

/// What is written of a coordinate: whole billionths. That moves nothing
/// by more than a millionth of what a sheet is held to, and a file of it is
/// a quarter smaller than one of every bit.
fn short(x: f64) -> f64 {
    (x * 1e9).round() / 1e9 + 0.
}

fn all(knots: &[f64]) -> Vec<f64> {
    knots.iter().map(|&x| short(x)).collect()
}

pub fn brep(
    src: &Source,
    traced: &[Vec<Seam>],
    solved: Vec<(Vec<Leaf>, Vec<Vec<Seam>>, f64)>,
    tol: f64,
) -> Result<Brep, KernelError> {
    // Number the cuts of every region together.
    let mut lines: Vec<&[Seam]> = traced.iter().map(|a| &a[..]).collect();
    let mut faces: Vec<(&Leaf, usize)> = vec![];
    let mut local = vec![];
    for (leaves, cuts, _) in &solved {
        let shift = lines.len() - traced.len();
        let arcs = std::rc::Rc::new(Arcs { traced, cuts: cuts.clone() });
        local.extend(leaves.iter().map(|_| arcs.clone()));
        lines.extend(cuts.iter().map(|c| &c[..]));
        faces.extend(leaves.iter().map(|l| (l, shift)));
    }
    let global = |arc: usize, shift: usize| if arc < traced.len() { arc } else { arc + shift };
    // Every station that ends some use ends a stretch on both sides.
    let mut breaks: Vec<BTreeSet<usize>> = lines.iter().map(|l| BTreeSet::from([0, l.len() - 1])).collect();
    for (leaf, shift) in &faces {
        for u in leaf.piece.rings.iter().flatten() {
            breaks[global(u.arc, *shift)].extend([u.lo, u.hi]);
        }
    }
    let mut parted = false;
    // Toward a pinch or a fold a trim's chart point runs far in little
    // space. There a trim is parted into stretches in geometric progression,
    // each short beside the least rate of its sheets over it.
    let (key, mut union, stretches, lengths) = loop {
        let mut key: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (a, b) in breaks.iter().enumerate() {
            for &s in b {
                let n = key.len();
                key.insert((a, s), n);
            }
        }
        let mut union = Union((0..key.len()).collect());
        let mut stretches: BTreeMap<(usize, usize, usize), Vec<Side>> = BTreeMap::new();
        let mut lengths = vec![];
        for (f, (leaf, shift)) in faces.iter().enumerate() {
            let m = Material::new(src, leaf.piece.generator);
            let arcs = &local[f];
            let runs: Vec<Vec<Vec<V>>> = leaf.piece.rings.iter().map(|r| m.runs(arcs, r)).collect();
            let mut loops: Vec<Vec<V>> = runs.iter().map(|r| r.iter().flat_map(|r| r[..r.len() - 1].to_vec()).collect()).collect();
            let before: Vec<V> = loops.iter().map(|l| l[0]).collect();
            align(&m, &mut loops);
            let mut counts = vec![];
            for (k, ring) in leaf.piece.rings.iter().enumerate() {
                let move_ = sub(loops[k][0], before[k]);
                // Stretches in ring order, each with its chart points.
                let mut parts: Vec<((usize, usize, usize), bool, Vec<[f64; 2]>, usize)> = vec![];
                for (u, run) in ring.iter().zip(&runs[k]) {
                    let a = global(u.arc, *shift);
                    let mut cut: Vec<usize> = breaks[a].range(u.lo..=u.hi).copied().collect();
                    if u.reversed {
                        cut.reverse();
                    }
                    for w in cut.windows(2) {
                        let at = |s: usize| if u.reversed { u.hi - s } else { s - u.lo };
                        let step = |i: usize| if u.reversed { w[0] - i } else { w[0] + i };
                        let points = run[at(w[0])..=at(w[1])].iter().enumerate().map(|(i, x)| leaf.plane(add(*x, move_), lines[a][step(i)].point)).collect();
                        parts.push(((a, w[0].min(w[1]), w[0].max(w[1])), u.reversed, points, u.side));
                    }
                }
                let n = parts.len();
                for i in 0..n {
                    let j = (i + 1) % n;
                    let end = |p: &((usize, usize, usize), bool, Vec<[f64; 2]>, usize), last: bool| key[&(p.0 .0, if p.1 != last { p.0 .2 } else { p.0 .1 })];
                    union.join(end(&parts[i], true), end(&parts[j], false));
                    // One chart point at the corner.
                    let (p, q) = (parts[i].2[parts[i].2.len() - 1], parts[j].2[0]);
                    let mid = [0, 1].map(|k| 0.5 * (p[k] + q[k]));
                    *parts[i].2.last_mut().unwrap() = mid;
                    parts[j].2[0] = mid;
                }
                for (place, (key, reversed, mut chart, side)) in parts.into_iter().enumerate() {
                    if reversed {
                        chart.reverse();
                    }
                    stretches.entry(key).or_default().push(Side { face: f, ring: k, place, reversed, side, chart });
                }
                counts.push(n);
            }
            lengths.push(counts);
        }
        if parted {
            break (key, union, stretches, lengths);
        }
        let mut more = false;
        for (&(a, lo, hi), sides) in &stretches {
            let line = &lines[a][lo..=hi];
            if hi - lo < 2 {
                continue;
            }
            let rate: Vec<f64> = (0..line.len())
                .map(|j| {
                    sides.iter().fold(f64::MAX, |m, s| {
                        m.min(least(faces[s.face].0.tangents(s.chart[j])))
                    })
                })
                .collect();
            let most = rate.iter().fold(0., |a: f64, b| a.max(*b));
            let mut s = vec![0.];
            for j in 1..line.len() {
                let chart = sides.iter().map(|s| (s.chart[j][0] - s.chart[j - 1][0]).hypot(s.chart[j][1] - s.chart[j - 1][1])).fold(0., f64::max);
                s.push(s[j - 1] + chart.max(distance(line[j].point, line[j - 1].point)));
            }
            let mut open = vec![(0, line.len() - 1)];
            while let Some((i, k)) = open.pop() {
                let length = s[k] - s[i];
                let m = (i..=k).min_by(|&x, &y| rate[x].total_cmp(&rate[y])).unwrap();
                if k - i < 12 || rate[m] > 0.1 * most || length < 40. * (rate[m] / most + 1e-3) {
                    continue;
                }
                // A quarter of the way from the worst station to the far end.
                let far = if s[m] - s[i] > s[k] - s[m] { i } else { k };
                let at = s[m] + 0.25 * (s[far] - s[m]);
                let j = (i + 6..=k - 6).min_by(|&x, &y| (s[x] - at).abs().total_cmp(&(s[y] - at).abs())).unwrap();
                breaks[a].insert(lo + j);
                more = true;
                open.extend([(i, j), (j, k)]);
            }
        }
        if !more {
            break (key, union, stretches, lengths);
        }
        parted = true;
    };
    // Vertices are the classes of stretch ends that some ring joins.
    let mut sum: BTreeMap<usize, (V, f64)> = BTreeMap::new();
    for (&(a, s), &k) in &key {
        let e = sum.entry(union.root(k)).or_insert(([0.; 3], 0.));
        *e = (add(e.0, lines[a][s].point), e.1 + 1.);
    }
    let mean: BTreeMap<usize, V> = sum.iter().map(|(k, (p, n))| (*k, scale(*p, 1. / n))).collect();
    let mut spread: f64 = 0.;
    for (&(a, s), &k) in &key {
        spread = spread.max(distance(mean[&union.root(k)], lines[a][s].point));
    }
    let mut b = Editor::new();
    let vertex: BTreeMap<usize, _> = mean.iter().map(|(k, p)| (*k, b.vertex(p.map(short)))).collect();
    let keys: Vec<_> = stretches.keys().copied().collect();
    let curves = crate::util::par::indices(keys.len(), |i| {
        let (a, lo, hi) = keys[i];
        let s = &stretches[&keys[i]];
        // Cuts may leave a stretch too few stations for a cubic.
        let mut line = lines[a][lo..=hi].to_vec();
        let mut charts = [0, 1].map(|k| s.get(k).map_or(vec![[0.; 2]; line.len()], |s| s.chart.clone()));
        // A cut follows its level only to where it meets a trim. Turning
        // hard there, its last stations can be far apart.
        let cut = line.iter().all(|z| z.sides[0].generator == z.sides[1].generator && z.sides[0].args == z.sides[1].args);
        let strays = |i: usize| {
            s.iter().zip(&charts).any(|(s, c)| {
                let mid = |k: usize| 0.5 * (c[i][k] + c[i + 1][k]);
                let chord = scale(add(line[i].point, line[i + 1].point), 0.5);
                distance(faces[s.face].0.point([mid(0), mid(1)]), chord) > 0.5 * tol
            })
        };
        if line.len() < 6 || cut && (0..line.len() - 1).any(strays) {
            line = refine::arc(src, &line, 0.2 * tol, 6);
            for (chart, s) in charts.iter_mut().zip(s) {
                let leaf = faces[s.face].0;
                let at = |z: &Seam| leaf.plane(z.sides[s.side].args, z.point);
                let (from, first, last) = (at(&line[0]), chart[0], chart[chart.len() - 1]);
                *chart = line.iter().map(|z| [0, 1].map(|k| first[k] + at(z)[k] - from[k])).collect();
                *chart.last_mut().unwrap() = last;
            }
        }
        let mut data: Vec<Wide> = line
            .iter()
            .zip(charts[0].iter().zip(&charts[1]))
            .map(|(z, (c, d))| [z.point[0], z.point[1], z.point[2], c[0], c[1], d[0], d[1]])
            .collect();
        let count = data.len();
        for (j, station) in [(0, lo), (count - 1, hi)] {
            let mut k = key[&(a, station)];
            while union.0[k] != k {
                k = union.0[k];
            }
            data[j][..3].copy_from_slice(&mean[&k]);
        }
        let tangents: Vec<[[V; 2]; 2]> = (0..count)
            .map(|j| [0, 1].map(|k| s.get(k).map_or([[0.; 3]; 2], |s| faces[s.face].0.tangents(charts[k][j]))))
            .collect();
        // Stations on a knot of either source, where the trim turns.
        let knots = [0, 1].map(|k| creases(&Material::new(src, lines[a][lo].sides[k].generator)));
        let at = |j: usize, k: usize, i: usize, c: f64, e: f64| line.get(j).is_some_and(|z| (c - z.sides[k].args[i]).abs() < e);
        let on_knot: Vec<bool> = (0..line.len())
            .map(|j| {
                (0..2).any(|k| {
                    (0..2).any(|i| {
                        // Not where it runs along the knot, to rounding.
                        knots[k][i].iter().any(|&c| at(j, k, i, c, 2e-7) && j > 0 && !at(j - 1, k, i, c, 2e-5) && !at(j + 1, k, i, c, 2e-5))
                    })
                })
            })
            .collect();
        // Where a sheet turns back within less than its fit's error its own
        // coordinates run far in no distance. The edge keeps midway between
        // the two sheets there.
        let mut wide = (vec![data[0]], vec![tangents[0]], vec![on_knot[0]]);
        for j in 1..count {
            let (p, q) = (data[j - 1], data[j]);
            let mix = |f: f64| -> Wide { std::array::from_fn(|k| p[k] + f * (q[k] - p[k])) };
            let world = |x: &Wide| -> V { [x[0], x[1], x[2]] };
            let on = |x: &Wide| -> Vec<V> { s.iter().take(2).enumerate().map(|(k, s)| faces[s.face].0.point([x[3 + 2 * k], x[4 + 2 * k]])).collect() };
            let m = mix(0.5);
            let step = |i: usize| (0..7).map(|k| (data[i][k] - data[i - 1][k]).powi(2)).sum::<f64>().sqrt();
            let sudden = step(j) > 4. * step((j - 1).max(1)).min(step((j + 1).min(count - 1)));
            if s.len() == 2 && distance(world(&p), world(&q)) < 5e-3 && (sudden || on(&m).iter().any(|&x| distance(x, world(&m)) > 4e-4)) {
                for f in [0.25, 0.5, 0.75] {
                    let mut x = mix(f);
                    let two = on(&x);
                    for c in 0..3 {
                        x[c] = 0.5 * (two[0][c] + two[1][c]);
                    }
                    wide.0.push(x);
                    wide.1.push([0, 1].map(|k| faces[s[k].face].0.tangents([x[3 + 2 * k], x[4 + 2 * k]])));
                    wide.2.push(false);
                }
            }
            wide.0.push(q);
            wide.1.push(tangents[j]);
            wide.2.push(on_knot[j]);
        }
        spline(&wide.0, &wide.1, &wide.2, tol / 6.)
    });
    let mut loops: Vec<Vec<Vec<Option<Coedge>>>> = lengths.iter().map(|c| c.iter().map(|&n| vec![None; n]).collect()).collect();
    let (mut controls, mut worst, mut odd) = (0, 0f64, 0);
    for (k, (basis, poles, miss)) in keys.iter().zip(&curves) {
        controls += poles.len();
        worst = worst.max(*miss);
        let sides = &stretches[k];
        odd += usize::from(sides.len() != 2 || sides[0].reversed == sides[1].reversed);
        let part = |f: &dyn Fn(&Wide) -> V| Curve::BSpline(Arc::new(BSpline::of(3, all(&basis.knots), poles.iter().map(|p| f(p).map(short)).collect(), None, false)));
        let ends = [k.1, k.2].map(|s| vertex[&union.root(key[&(k.0, s)])]);
        let span = [basis.knots[0], basis.knots[basis.knots.len() - 1]].map(short);
        let e = b.edge(EdgeCurve::Curve(part(&|p| [p[0], p[1], p[2]])), span, ends);
        for (i, s) in sides.iter().enumerate() {
            let leaf = faces[s.face].0;
            let unit = match leaf.sheet {
                Sheet::Fitted(_) => [1.; 2],
                Sheet::Moved(_) => [leaf.size[0], leaf.size[1]],
            };
            let i = 3 + 2 * i.min(1);
            let pcurve = part(&|p| [p[i] / unit[0], p[i + 1] / unit[1], 0.]);
            loops[s.face][s.ring][s.place] = Some(Coedge { edge: e, reversed: s.reversed, pcurve: Pcurve::Curve(Arc::new(pcurve)) });
        }
    }
    if odd > 0 {
        return Err(KernelError::failed(format!("{odd} trims of the sweep are not used once each way")));
    }
    crate::timing().then(|| eprintln!("{} stretches, {controls} controls, miss {worst:.1e}, vertices spread {spread:.1e}", keys.len()));
    for ((leaf, _), rings) in faces.iter().zip(loops) {
        // Signed area of the traced rings, which leave the region on
        // their right about the outward normal.
        let mut rings: Vec<(f64, Vec<Coedge>)> = rings
            .into_iter()
            .map(|r| {
                let r: Vec<Coedge> = r.into_iter().map(|c| c.unwrap()).collect();
                let mut p = vec![];
                for c in &r {
                    let Pcurve::Curve(q) = &c.pcurve else { unreachable!() };
                    let Curve::BSpline(q) = &**q else { unreachable!() };
                    let mut line: Vec<[f64; 2]> = q.poles.iter().map(|p| [p[0], p[1]]).collect();
                    if c.reversed {
                        line.reverse();
                    }
                    p.extend(line);
                }
                (area(&p), r)
            })
            .collect();
        rings.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
        if rings[1..].iter().any(|r| (r.0 > 0.) == (rings[0].0 > 0.)) {
            return Err(KernelError::failed(format!("a hole of {:?} turns with its outer ring", leaf.piece.generator)));
        }
        let reversed = rings[0].0 > 0.;
        let surface = match &leaf.sheet {
            Sheet::Moved(s) => widen::surface(s, [leaf.size[0], leaf.size[1]]),
            Sheet::Fitted(f) => {
                let [u, v] = &f.bases;
                let poles = f.poles.chunks(v.len()).map(|r| r.iter().map(|p| p.map(short)).collect()).collect();
                let frame = Frame { o: [0.; 3], x: [1., 0., 0.], y: [0., 1., 0.], z: [0., 0., 1.] };
                let net = Net::of(u.degree, v.degree, all(&u.knots), all(&v.knots), poles, None);
                Surface::BSpline(frame, Arc::new(widen::net(&net, [1.; 2])))
            }
        };
        let loops = rings.into_iter().map(|r| crate::topo::reverse_loop(r.1)).collect();
        b.face(Face { surface, reversed, loops, name: format!("{:?}", leaf.piece.generator).into() });
    }
    b.check_topology()?;
    b.measure_tolerances();
    Ok(b.as_brep().clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A trim of a tumbling boat: where it stands, and in the charts of its two
    /// sheets. The first of them turns at a knot of its source, station 14.
    #[rustfmt::skip]
    const TRIM: [Wide; 41] = [
        [171.812516, 91.339484, 60.655298, -0.372075, 22.317790, 0.596495, -5.199585],
        [171.811940, 91.339584, 60.655440, -0.371365, 22.318330, 0.596536, -5.200136],
        [171.811364, 91.339684, 60.655583, -0.370655, 22.318870, 0.596578, -5.200687],
        [171.810449, 91.339845, 60.655810, -0.369528, 22.319726, 0.596643, -5.201564],
        [171.809533, 91.340005, 60.656037, -0.368402, 22.320582, 0.596709, -5.202441],
        [171.808617, 91.340164, 60.656264, -0.367275, 22.321437, 0.596774, -5.203318],
        [171.807700, 91.340322, 60.656490, -0.366148, 22.322293, 0.596840, -5.204194],
        [171.804036, 91.340961, 60.657398, -0.361654, 22.325695, 0.597102, -5.207703],
        [171.793725, 91.342766, 60.659958, -0.349079, 22.335162, 0.597839, -5.217583],
        [171.783416, 91.344581, 60.662521, -0.336610, 22.344468, 0.598575, -5.227470],
        [171.762807, 91.348236, 60.667661, -0.311976, 22.362628, 0.600043, -5.247263],
        [171.752506, 91.350077, 60.670238, -0.299803, 22.371491, 0.600776, -5.257170],
        [171.742208, 91.351928, 60.672819, -0.287722, 22.380218, 0.601507, -5.267083],
        [171.731913, 91.353787, 60.675404, -0.275730, 22.388813, 0.602238, -5.277002],
        [171.721621, 91.355655, 60.677994, -0.263824, 22.397280, 0.602967, -5.286928],
        [171.720296, 91.355897, 60.678328, -0.263783, 22.396118, 0.603060, -5.288206],
        [171.718971, 91.356138, 60.678662, -0.263743, 22.394956, 0.603154, -5.289484],
        [171.717646, 91.356379, 60.678996, -0.263704, 22.393794, 0.603248, -5.290763],
        [171.716321, 91.356620, 60.679329, -0.263664, 22.392632, 0.603342, -5.292041],
        [171.713672, 91.357103, 60.679997, -0.263584, 22.390308, 0.603529, -5.294598],
        [171.711022, 91.357586, 60.680665, -0.263504, 22.387985, 0.603717, -5.297155],
        [171.705723, 91.358551, 60.682001, -0.263344, 22.383338, 0.604091, -5.302269],
        [171.700425, 91.359518, 60.683338, -0.263183, 22.378692, 0.604466, -5.307385],
        [171.689828, 91.361452, 60.686013, -0.262861, 22.369400, 0.605215, -5.317617],
        [171.679233, 91.363389, 60.688690, -0.262538, 22.360110, 0.605964, -5.327853],
        [171.658045, 91.367270, 60.694050, -0.261887, 22.341536, 0.607459, -5.348331],
        [171.636861, 91.371159, 60.699419, -0.261231, 22.322970, 0.608953, -5.368821],
        [171.577234, 91.382161, 60.714583, -0.259355, 22.270735, 0.613147, -5.426571],
        [171.517640, 91.393239, 60.729818, -0.257434, 22.218565, 0.617324, -5.484410],
        [171.398550, 91.415634, 60.760500, -0.253446, 22.114439, 0.625628, -5.600358],
        [171.279601, 91.438368, 60.791477, -0.249246, 22.010632, 0.633862, -5.716677],
        [171.160802, 91.461467, 60.822761, -0.244807, 21.907195, 0.642022, -5.833382],
        [170.994756, 91.494479, 60.867098, -0.238130, 21.763116, 0.653317, -5.997454],
        [170.911865, 91.511307, 60.889513, -0.234558, 21.691454, 0.658905, -6.079801],
        [170.870455, 91.519808, 60.900786, -0.232707, 21.655730, 0.661683, -6.121056],
        [170.849759, 91.524081, 60.906438, -0.231764, 21.637897, 0.663068, -6.141705],
        [170.829069, 91.528369, 60.912102, -0.230809, 21.620084, 0.664450, -6.162367],
        [170.818727, 91.530519, 60.914938, -0.230327, 21.611186, 0.665140, -6.172703],
        [170.808386, 91.532673, 60.917777, -0.229842, 21.602292, 0.665830, -6.183043],
        [170.807634, 91.532830, 60.917983, -0.229807, 21.601646, 0.665880, -6.183795],
        [170.806882, 91.532987, 60.918190, -0.229771, 21.600999, 0.665930, -6.184547],
    ];
    /// How its two sheets run before the corner, and after it.
    const RUN: [[[V; 2]; 2]; 2] = [
        [[[-1.5867, 0.1265, 0.5093], [1.0160, 0.0413, -0.4097]], [[-6.1558, -6.4341, -1.4252], [0.5848, -0.6610, -0.3656]]],
        [[[-3.6262, 7.2868, -3.5921], [1.0160, 0.0420, -0.4098]], [[-6.1562, -6.4349, -1.4259], [0.5848, -0.6607, -0.3657]]],
    ];

    /// A span halved toward a corner can end just beside it, and the one left
    /// between them holds no station. The curve is on its stations all the same.
    #[test]
    fn a_curve_keeps_to_its_stations_beside_a_corner() {
        let tangents: Vec<_> = (0..TRIM.len()).map(|i| RUN[usize::from(i > 14)]).collect();
        let (basis, poles, miss) = spline(&TRIM, &tangents, &[false; TRIM.len()], 1e-3 / 6.);
        let end = basis.knots[basis.knots.len() - 1];
        let mut worst = 0f64;
        for i in 0..=20_000 {
            let rows = Rows::new(&basis, &[end * i as f64 / 20_000.]);
            let (first, row) = rows.row(0);
            let p: V = std::array::from_fn(|k| row.iter().enumerate().map(|(j, b)| b * poles[first + j][k]).sum());
            // The stations are no further off a chord of theirs than this.
            let off = TRIM.windows(2).map(|w| {
                let [a, b]: [V; 2] = [&w[0], &w[1]].map(|x| [x[0], x[1], x[2]]);
                let d = sub(b, a);
                let f = (dot(sub(p, a), d) / dot(d, d)).clamp(0., 1.);
                distance(p, add(a, scale(d, f)))
            });
            worst = worst.max(off.fold(f64::MAX, f64::min));
        }
        assert!(miss < 1e-3 && worst < 1e-3, "misses {miss:e} at the stations and {worst:e} between");
    }
}
