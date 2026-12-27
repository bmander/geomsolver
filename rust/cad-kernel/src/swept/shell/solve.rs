//! Fit every bounding region, dividing the ones no single chart holds.
use super::assemble::Union;
use super::chart::{self, Chart, View};
use super::kept;
use super::piece::*;
use super::region::{Region, Station};
use super::source::Source;
use super::tensor::{self, Fit};
use crate::{
    geom::{Curve, Rigid, Surface},
    swept::degree::{Generator, Seam},
    util::space::*,
    V,
};
use std::sync::{atomic::Ordering, OnceLock};

/// The surface under a face, in its chart's two coordinates.
pub enum Sheet {
    Fitted(Fit),
    /// A cap's own surface, moved.
    Moved(Surface),
}

/// A face in its linear chart.
pub struct Leaf {
    pub piece: Piece,
    pub sheet: Sheet,
    pub size: V,
    pub origin: V,
    pub rows: [V; 3],
    /// The axes of the plane it is seen on, where its chart is a view.
    pub view: Option<[V; 2]>,
}

impl Leaf {
    /// The chart point of source arguments at a world point.
    pub fn plane(&self, x: V, world: V) -> [f64; 2] {
        if let Some(axes) = self.view {
            return axes.map(|a| dot(a, world));
        }
        let y = [0, 1, 2].map(|k| (x[k] - self.origin[k]) * self.size[k]);
        [dot(self.rows[0], y), dot(self.rows[1], y)]
    }
    pub fn point(&self, [a, b]: [f64; 2]) -> V {
        match &self.sheet {
            Sheet::Fitted(f) => f.eval([a, b]),
            Sheet::Moved(s) => s.d1([a / self.size[0], b / self.size[1]]).0,
        }
    }
    /// A box about what the sheet reaches over a part of its chart beyond
    /// the part's boundary.
    pub fn within(&self, domain: [[f64; 2]; 2]) -> [V; 2] {
        let f = match &self.sheet {
            Sheet::Fitted(f) => f,
            Sheet::Moved(s) => {
                let own = [0, 1].map(|k| domain[k].map(|x| x / self.size[k]));
                let (lo, hi) = s.bounds_over(|| own);
                return [lo, hi];
            }
        };
        let of = |pick: fn(f64, f64) -> f64, from: f64| {
            f.poles.iter().fold([from; 3], |b, p| [0, 1, 2].map(|k| pick(b[k], p[k])))
        };
        [of(f64::min, f64::MAX), of(f64::max, f64::MIN)]
    }
    /// The surface's tangents along the chart's coordinates.
    pub fn tangents(&self, [a, b]: [f64; 2]) -> [V; 2] {
        match &self.sheet {
            Sheet::Fitted(f) => f.tangents([a, b]),
            Sheet::Moved(s) => {
                let d = s.d1([a / self.size[0], b / self.size[1]]);
                [scale(d.1, 1. / self.size[0]), scale(d.2, 1. / self.size[1])]
            }
        }
    }
}

/// The rings of one region on one sheet of its periods.
pub fn align(m: &Material, loops: &mut [Vec<V>]) {
    let shifts = shifts(m, loops);
    for (l, s) in loops.iter_mut().zip(shifts) {
        l.iter_mut().for_each(|x| *x = sub(*x, s));
    }
}

/// A cap keeps its source surface where the region lies in one sheet of
/// that surface's own domain.
fn cap(m: &Material, piece: &Piece, loops: &[Vec<V>]) -> Option<Leaf> {
    if let Generator::Slid(i) = m.generator {
        return Some(kept::sheet(m, i, piece, loops));
    }
    let (Generator::Start(i) | Generator::End(i)) = m.generator else { return None };
    let own = &m.src.tool.faces()[i].surface;
    let mut origin = [0.; 3];
    if let Surface::BSpline(_, n) = own {
        let ends = [[n.uknots[n.du], n.uknots[n.uknots.len() - 1 - n.du]], [n.vknots[n.dv], n.vknots[n.vknots.len() - 1 - n.dv]]];
        for k in 0..2 {
            let x = || loops.iter().flatten().map(|x| x[k]);
            let (lo, hi) = (x().fold(f64::MAX, f64::min), x().fold(f64::MIN, f64::max));
            let slack = 1e-7 * (ends[k][1] - ends[k][0]);
            origin[k] = m.period[k].map_or(0., |p| p * ((lo + slack - ends[k][0]) / p).floor());
            if lo - origin[k] < ends[k][0] - slack || hi - origin[k] > ends[k][1] + slack {
                return None;
            }
        }
    }
    let at = m.src.path.at(f64::from(u8::from(matches!(m.generator, Generator::End(_))))).ok()?;
    let x = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| at.vector(e));
    let r = [0, 1, 2].map(|i| [x[0][i], x[1][i], x[2][i]]);
    let sheet = Sheet::Moved(own.moved(&Rigid { r, t: at.point([0.; 3]) }));
    let size = m.size(&loops.concat());
    Some(Leaf { piece: piece.clone(), sheet, size, origin, rows: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], view: None })
}

/// Positive for a boundary about the region, negative for a hole and
/// zero where no projection tells.
fn winding(m: &Material, flat: &[At]) -> f64 {
    let args: Vec<V> = flat.iter().map(|a| a.args).collect();
    let loops = [args];
    let charts = chart::candidates(m, &loops);
    let size = m.size(&loops[0]);
    let jets: Vec<Option<(V, [V; 3], f64, V)>> = flat
        .iter()
        .zip(chart::slopes(m, &loops[0], size))
        .map(|(a, s)| s.and_then(|_| m.jet(a.args)))
        .collect();
    // A better chart weighs more.
    let mut sum = 0.;
    for (margin, c) in &charts {
        let p: Vec<V> = loops[0].iter().map(|&x| c.plane(x)).collect();
        let n = p.len();
        let area: f64 = (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[i][1] * p[(i + 1) % n][0]).sum();
        let mut hand = 0;
        for (a, j) in flat.iter().zip(&jets) {
            let Some((_, t, _, grad)) = *j else { continue };
            let grad = [0, 1, 2].map(|k| grad[k] / c.size[k]);
            let d = [0, 1].map(|k| {
                let r = -dot(grad, c.back[k]) / dot(grad, c.back[2]);
                (0..3).fold([0.; 3], |s, i| add(s, scale(t[i], (c.back[k][i] + r * c.back[2][i]) / c.size[i])))
            });
            hand += if dot(cross(d[0], d[1]), a.normal) > 0. { 1 } else { -1 };
        }
        // Material lies to the right of the traced direction.
        sum += margin.max(1e-6) * if (area > 0.) == (hand > 0) { -1. } else { 1. };
    }
    // Projections that barely hold the ring say nothing of its side.
    if sum < -0.05 {
        -1.
    } else if sum > 0.05 {
        1.
    } else {
        spanned(m, flat)
    }
}

/// The same for a ring no projection holds: a narrow one along a sheet that
/// turns more than half round. The least surface that spans it follows the
/// sheet, and is read against the sheet's own gradient.
fn spanned(m: &Material, flat: &[At]) -> f64 {
    const MOST: usize = 96;
    let step = flat.len().div_ceil(MOST).max(1);
    let ring: Vec<&At> = flat.iter().step_by(step).collect();
    let n = ring.len();
    if n < 3 {
        return 0.;
    }
    let size = m.size(&flat.iter().map(|a| a.args).collect::<Vec<_>>());
    let x: Vec<V> = ring.iter().map(|a| [0, 1, 2].map(|k| a.args[k] * size[k])).collect();
    let twice = |i: usize, j: usize, k: usize| cross(sub(x[j], x[i]), sub(x[k], x[i]));
    // The least area over the stretch from i to j, and the corner that has it.
    let mut least = vec![(0., 0); n * n];
    for gap in 2..n {
        for i in 0..n - gap {
            let j = i + gap;
            let of = |k: usize| least[i * n + k].0 + least[k * n + j].0 + norm(twice(i, k, j));
            let best = (i + 1..j).map(|k| (of(k), k)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
            least[i * n + j] = best;
        }
    }
    let gradient = |y: V| m.jet([0, 1, 2].map(|k| y[k] / size[k])).and_then(|j| normalised([0, 1, 2].map(|k| j.3[k] / size[k])));
    let (mut area, mut todo) = (0., vec![(0, n - 1)]);
    while let Some((i, j)) = todo.pop() {
        if j - i < 2 {
            continue;
        }
        let k = least[i * n + j].1;
        let middle = scale(add(add(x[i], x[k]), x[j]), 1. / 3.);
        area += gradient(middle).map_or(0., |g| dot(g, twice(i, k, j)));
        todo.extend([(i, k), (k, j)]);
    }
    let slopes = chart::slopes(m, &ring.iter().map(|a| a.args).collect::<Vec<_>>(), size);
    let told = slopes.iter().flatten().count() as f64;
    let hand: f64 = ring
        .iter()
        .zip(slopes)
        .filter_map(|(a, g)| {
            let (_, t, ..) = m.jet(a.args)?;
            let g = g?;
            let (e, _) = across(g);
            let image = [e, cross(g, e)].map(|e| (0..3).fold([0.; 3], |s, k| add(s, scale(t[k], e[k] / size[k]))));
            Some(dot(cross(image[0], image[1]), a.normal).signum())
        })
        .sum();
    // It says nothing where it leaves the sheet, or the sheet folds.
    if area.abs() < 0.5 * least[n - 1].0 || hand.abs() < 0.5 * told {
        return 0.;
    }
    -(area * hand).signum()
}

/// Whether a ring runs the right way round by its crossings. The solid is a
/// union: where two of its sheets cross, each is kept where it is outside the
/// other. Its sign is the answer, and its size the length that says so.
fn crossed(traced: &[Vec<Seam>], ring: &Ring) -> f64 {
    let of = |u: &Use| {
        let line = &traced[u.arc][u.lo..=u.hi];
        if line[0].kind != crate::swept::degree::SeamKind::Crossing {
            return 0.;
        }
        let one = |w: &[Seam]| {
            let ahead = sub(w[1].point, w[0].point);
            let [n, other] = [u.side, 1 - u.side].map(|k| add(w[0].sides[k].normal, w[1].sides[k].normal));
            0.25 * dot(cross(ahead, n), other)
        };
        line.windows(2).map(one).sum::<f64>() * if u.reversed { -1. } else { 1. }
    };
    ring.iter().map(of).sum()
}

/// Whether a ring of a face runs the right way round by the caps it meets,
/// as 'crossed' tells it: what the face sweeps is after the start and before
/// the end.
fn capped(m: &Material, traced: &[Vec<Seam>], ring: &Ring) -> f64 {
    let Generator::Face(_) = m.generator else { return 0. };
    let of = |u: &Use| {
        let line = &traced[u.arc][u.lo..=u.hi];
        let later = match line[0].sides[1 - u.side].generator {
            Generator::Start(_) => 1.,
            Generator::End(_) => -1.,
            _ => return 0.,
        };
        let one = |w: &[Seam]| {
            let ahead = sub(w[1].point, w[0].point);
            let [a, b] = [0, 1].map(|k| &w[k].sides[u.side]);
            let mut next = b.args;
            m.near(&mut next, a.args);
            let Some((_, d, _, g)) = m.jet(a.args) else { return 0. };
            // Along the sheet and across the seam, to where time goes on.
            let x = cross(g, sub(next, a.args));
            let into = (0..3).fold([0.; 3], |s, k| add(s, scale(d[k], x[k] * x[2].signum())));
            let into = normalised(into).unwrap_or_default();
            later * dot(into, cross(ahead, a.normal))
        };
        line.windows(2).map(one).sum::<f64>() * if u.reversed { -1. } else { 1. }
    };
    ring.iter().map(of).sum()
}

/// Whether a ring of an edge runs the right way round by the normals of the
/// contacts on it: the area it has about them, to the right. A ring that goes
/// round a closed edge has none, and says nothing.
fn ridden(m: &Material, arcs: &Arcs, ring: &Ring) -> f64 {
    let f = m.flatten(arcs, ring);
    if winds(m, &f).is_some() {
        return 0.;
    }
    let along: f64 = ring
        .iter()
        .flat_map(|u| arcs.get(u.arc)[u.lo..=u.hi].iter().map(|z| &z.sides[u.side]))
        .filter_map(|h| Some(dot(m.outward(&m.jet(h.args)?.1), h.normal).signum()))
        .sum();
    -area(&f.iter().map(|a| [a.args[0], a.args[2]]).collect::<Vec<_>>()) * along.signum()
}

/// Whether the region at a ring that goes round a sheet begins there, with
/// what it holds at greater values of the other coordinate. The rings that go
/// round begin a region and end it by turns. None where that coordinate goes
/// round too, or a pole bounds the sheet as well.
fn begins(m: &Material, axis: usize, ring: &[At], all: Vec<Vec<At>>) -> Option<bool> {
    if m.period[1 - axis].is_some() {
        return None;
    }
    let level = |f: &[At]| f.iter().map(|a| a.args[1 - axis]).sum::<f64>() / f.len() as f64;
    let round: Vec<f64> = all
        .iter()
        .filter(|f| winds(m, f).is_some_and(|w| w.0 == axis))
        .map(|f| level(f))
        .collect();
    let own = level(ring);
    (round.len() % 2 == 0).then(|| round.iter().filter(|l| **l < own).count() % 2 == 0)
}

/// Orient every connected shell so its regions lie to the right of
/// their rings, by the vote of its contact regions.
pub fn orient(src: &Source, traced: &[Vec<Seam>], wires: &mut [(Generator, Ring)]) {
    let mut shells = Union((0..wires.len()).collect());
    let mut first = vec![usize::MAX; traced.len()];
    for w in 0..wires.len() {
        for u in &wires[w].1 {
            if first[u.arc] == usize::MAX {
                first[u.arc] = w;
            } else {
                shells.join(first[u.arc], w);
            }
        }
    }
    let shell: Vec<usize> = (0..wires.len()).map(|i| shells.root(i)).collect();
    let arcs = Arcs { traced, cuts: vec![] };
    let materials = crate::util::par::indices(wires.len(), |i| Material::new(src, wires[i].0));
    // Each ring in the chart that sees it best, for what may lie within it.
    let flat = |c: &Chart, x: V| {
        let p = c.plane(x);
        [p[0], p[1]]
    };
    let views: Vec<OnceLock<Option<(Chart, Vec<[f64; 2]>)>>> = wires.iter().map(|_| OnceLock::new()).collect();
    let votes = crate::util::par::indices(wires.len(), |i| {
        let (g, r) = &wires[i];
        let m = &materials[i];
        let f = m.flatten(&arcs, r);
        if let Generator::Start(k) | Generator::End(k) | Generator::Slid(k) = g {
            // The region is to the right of the ring about the normal.
            let against = match g {
                Generator::Slid(_) => {
                    let (u, h) = (&r[0], &traced[r[0].arc][0]);
                    let n = h.sides[u.side].normal;
                    m.jet(h.sides[u.side].args).is_some_and(|j| dot(cross(j.1[0], j.1[1]), n) < 0.)
                }
                _ => src.tool.faces()[*k].reversed,
            };
            if let Some((axis, turns)) = winds(m, &f) {
                let same = wires.iter().filter(|w| w.0 == *g).map(|w| m.flatten(&arcs, &w.1));
                let above = begins(m, axis, &f, same.collect());
                // Ahead along u the greater v is to the left, and ahead along
                // v the greater u to the right.
                let right = (turns > 0.) ^ (axis == 0) ^ against;
                return above.map_or(0., |a| if a == right { 1. } else { -1. }) * f.len() as f64;
            }
            let own = |r: &Ring| m.flatten(&arcs, r).iter().map(|a| [a.args[0], a.args[1]]).collect::<Vec<_>>();
            let ring = own(r);
            let about = wires.iter().enumerate().filter(|(j, (h, o))| {
                *j != i && h == g && {
                    let o = own(o);
                    2 * ring.iter().filter(|p| within(**p, &o)).count() > ring.len()
                }
            });
            // A hole runs the other way than what it is in, and a ring in a hole
            // as that does again. It says little beside a ring that is in none,
            // but a shell can have no other: a closed edge from the cap's hole on.
            let weight = match about.count() {
                0 => 1.,
                n if n % 2 == 1 => -1e-6,
                _ => 1e-6,
            };
            let flip = if against { 1. } else { -1. };
            return area(&ring).signum() * flip * f.len() as f64 * weight;
        }
        if m.plane().is_some() {
            return 0.;
        }
        // Only a ring within another of its generator can be a hole.
        let hole = wires.iter().enumerate().any(|(j, (h, o))| {
            j != i && h == g && {
                let view = views[j].get_or_init(|| {
                    let o: Vec<V> = m.flatten(&arcs, o).iter().map(|a| a.args).collect();
                    let charts = chart::candidates(&materials[j], &[o.clone()]);
                    let (_, c) = charts.into_iter().max_by(|a, b| a.0.total_cmp(&b.0))?;
                    let ring = o.iter().map(|&x| flat(&c, x)).collect();
                    Some((c, ring))
                });
                view.as_ref().is_none_or(|(c, ring)| {
                    2 * f.iter().filter(|a| within(flat(c, a.args), ring)).count() > f.len()
                })
            }
        });
        winding(m, &f) * f.len() as f64 * if hole { 1e-6 } else { 1. }
    });
    let mut sum = vec![0.; wires.len()];
    for (i, v) in votes.iter().enumerate() {
        sum[shell[i]] += v;
    }
    // A shell of edges' sheets alone has no face to say it. Its contacts do.
    for i in (0..wires.len()).filter(|&i| matches!(wires[i].0, Generator::Edge(_))) {
        if (0..wires.len()).all(|j| shell[j] != shell[i] || votes[j] == 0.) {
            sum[shell[i]] += ridden(&materials[i], &arcs, &wires[i].1);
        }
    }
    // Where a shell has a crossing, that says it outright.
    let mut said = vec![[0f64; 2]; wires.len()];
    for (i, (_, r)) in wires.iter().enumerate() {
        let s = crossed(traced, r);
        said[shell[i]][0] += s;
        said[shell[i]][1] += s.abs();
    }
    // And one that has none may yet meet a cap.
    let crosses: Vec<bool> = said.iter().map(|s| s[1] > 0.).collect();
    for (i, (_, r)) in wires.iter().enumerate().filter(|(i, _)| !crosses[shell[*i]]) {
        let s = capped(&materials[i], traced, r);
        said[shell[i]][0] += s;
        said[shell[i]][1] += s.abs();
    }
    let sure: Vec<bool> = said.iter().map(|[s, all]| s.abs() > 0.5 * all.max(1e-3)).collect();
    for k in (0..wires.len()).filter(|&k| sure[k]) {
        sum[k] = said[k][0];
    }
    for (i, (_, r)) in wires.iter_mut().enumerate() {
        if sum[shell[i]] < 0. {
            r.reverse();
            r.iter_mut().for_each(|u| u.reversed = !u.reversed);
        }
    }
    // A small shell's rings may all be holes. The contact surface about
    // each reaches a ring of a shell already oriented.
    let mut order: Vec<usize> = (0..wires.len()).filter(|&i| shell[i] == i).collect();
    let count = |k: usize| shell.iter().filter(|s| **s == k).count();
    order.sort_by_key(|&k| (!sure[k], std::cmp::Reverse(count(k))));
    for pass in 0..2 {
        for n in 1..order.len() {
            if sure[order[n]] {
                continue;
            }
            let own: Vec<usize> = (0..wires.len()).filter(|&i| shell[i] == order[n] && matches!(wires[i].0, Generator::Face(_))).collect();
            let found = crate::util::par::indices(own.len(), |k| {
                let i = own[k];
                let m = Material::new(src, wires[i].0);
                let near: Vec<usize> = (0..wires.len()).filter(|&j| j == i || wires[j].0 == wires[i].0).collect();
                if near.len() == 1 {
                    return None;
                }
                let flat: Vec<Vec<At>> = near.iter().map(|&j| m.flatten(&arcs, &wires[j].1)).collect();
                let h = near.iter().position(|&j| j == i).unwrap();
                // (one that goes round its sheet is met on either side of it)
                let (outer, (j, inside)) = if winds(&m, &flat[h]).is_some() {
                    [false, true].into_iter().find_map(|o| Some((o, meets(&m, &flat, h, !o, |_, _| true)?)))?
                } else {
                    let outer = Some(winding(&m, &flat[h])).filter(|w| *w != 0.)? > 0.;
                    (outer, meets(&m, &flat, h, !outer, |_, _| true)?)
                };
                let known = order.iter().position(|&k| k == shell[near[j]]).unwrap() < if pass == 0 { n } else { order.len() };
                (known && shell[near[j]] != order[n]).then_some((outer, inside))
            });
            let found = found.into_iter().flatten().next();
            if let Some((outer, inside)) = found {
                if outer == inside {
                    for k in (0..wires.len()).filter(|&k| shell[k] == order[n]) {
                        wires[k].1.reverse();
                        wires[k].1.iter_mut().for_each(|u| u.reversed = !u.reversed);
                    }
                }
            }
        }
    }
}

/// Pairs of uses that take the same stretch of one arc.
fn doubled(rings: &[Ring]) -> Vec<[usize; 2]> {
    let u: Vec<Use> = rings.iter().flatten().copied().collect();
    let mut out = vec![];
    for i in 0..u.len() {
        for j in 0..i {
            if u[j].arc == u[i].arc && u[j].lo < u[i].hi && u[i].lo < u[j].hi {
                out.push([j, i]);
            }
        }
    }
    out
}

/// How many cuts part the worst such pair of a ring: one, and one more for
/// each pinch where the two come together.
fn tied(arcs: &Arcs, ring: &Ring) -> usize {
    let one = |[i, j]: [usize; 2]| {
        let (u, v) = (ring[i], ring[j]);
        let line = arcs.get(u.arc);
        let ends = [(0, u.lo.max(v.lo)), (line.len() - 1, u.hi.min(v.hi))];
        let pinch = |k: usize| distance(line[k].sides[0].args, line[k].sides[1].args) < 1e-9;
        1 + ends.iter().filter(|(k, reach)| k == reach && pinch(*k)).count()
    };
    doubled(std::slice::from_ref(ring)).into_iter().map(one).max().unwrap_or(0)
}

fn twice(rings: &[Ring]) -> bool {
    !doubled(rings).is_empty()
}

/// Lines where the region is only continuous.
pub fn creases(m: &Material) -> [Vec<f64>; 2] {
    let list = |knots: &[f64], degree: usize, smooth: usize| -> Vec<f64> {
        let d = crate::nurbs::distinct(knots);
        d.iter().filter(|(_, k)| *k <= degree && k + smooth >= degree && degree > smooth).map(|x| x.0).collect()
    };
    let bs = |c: &Curve, smooth| match c {
        Curve::BSpline(b) => list(&b.knots, b.degree, smooth),
        _ => vec![],
    };
    match m.generator {
        Generator::Edge(i) => [bs(edge_curve(m.src.tool, i), 0), vec![]],
        Generator::Face(i) => match &m.src.tool.faces()[i].surface {
            // Contact is one order less smooth than its source.
            Surface::BSpline(_, n) => {
                let seam = |mut l: Vec<f64>, k: usize, knots: &[f64]| {
                    let Some(p) = m.period[k] else { return l };
                    l.push(knots[0]);
                    (-2..=2).flat_map(|i| l.iter().map(|x| x + i as f64 * p).collect::<Vec<_>>()).collect()
                };
                [seam(list(&n.uknots, n.du, 1), 0, &n.uknots), seam(list(&n.vknots, n.dv, 1), 1, &n.vknots)]
            }
            Surface::Extrusion(_, c) => [bs(c, 1), vec![]],
            _ => [vec![], vec![]],
        },
        Generator::Start(i) | Generator::End(i) => match &m.src.tool.faces()[i].surface {
            Surface::BSpline(_, n) => [list(&n.uknots, n.du, 0), list(&n.vknots, n.dv, 0)],
            Surface::Extrusion(_, c) => [bs(c, 0), vec![]],
            _ => [vec![], vec![]],
        },
        _ => [vec![], vec![]],
    }
}

/// Which rings are holes. A long ring about a fold may have no projection
/// that holds it. Then what lies on its inner side says: where a curve runs
/// within from it to a boundary or from one to it, the two bound one region.
fn holes(m: &Material, arcs: &Arcs, rings: &[Ring]) -> Vec<bool> {
    let flat: Vec<Vec<At>> = rings.iter().map(|r| m.flatten(arcs, r)).collect();
    let sides: Vec<f64> = flat.iter().map(|f| winding(m, f)).collect();
    // One that winds a period bounds a region with its like, and is no hole.
    let round: Vec<bool> = flat.iter().map(|f| winds(m, f).is_some()).collect();
    // The rings that are known to bound a region with an outer one, or are
    // one: a ring that is surely a hole tells it to the next.
    let mut known: Vec<bool> = (0..rings.len()).map(|i| sides[i] > 0. || round[i]).collect();
    let unsure = |known: &[bool]| (0..rings.len()).any(|i| sides[i] == 0. && !known[i]);
    while let Some(i) = (0..rings.len()).filter(|&i| unsure(&known) && !known[i]).find(|&i| {
        let from = |k: usize| known[k] && meets(m, &flat, k, true, |j, inside| inside && j == i).is_some();
        known.contains(&true) && (meets(m, &flat, i, true, |j, inside| inside && known[j]).is_some() || (0..rings.len()).any(from))
    }) {
        known[i] = true;
    }
    (0..rings.len()).map(|i| !round[i] && if sides[i] == 0. { known[i] } else { sides[i] < 0. }).collect()
}

/// Group a generator's wires into connected regions.
pub fn pieces(src: &Source, traced: &[Vec<Seam>], generator: Generator, rings: Vec<Ring>) -> Option<Vec<Piece>> {
    let m = Material::new(src, generator);
    let arcs = Arcs { traced, cuts: vec![] };
    if m.plane().is_some() {
        return Some(nested(&m, &arcs, rings).0);
    }
    let holes = holes(&m, &arcs, &rings);
    group(&m, &arcs, rings, &holes)
}

/// How a region is tried.
enum Trial {
    Leaf(Leaf),
    /// Its sheet folds at a trim and no view of it is simple. Whether one
    /// direction sees it all.
    Folds(bool),
    Fails,
}

fn attempt(m: &Material, arcs: &Arcs, piece: &Piece, tol: f64, depth: usize) -> Trial {
    if twice(&piece.rings) {
        return Trial::Fails;
    }
    let flat: Vec<Vec<At>> = piece.rings.iter().map(|r| m.flatten(arcs, r)).collect();
    if flat.iter().any(|f| winds(m, f).is_some()) {
        return Trial::Fails;
    }
    let mut loops: Vec<Vec<V>> = flat.iter().map(|r| r.iter().map(|a| a.args).collect()).collect();
    align(m, &mut loops);
    if let Some(leaf) = cap(m, piece, &loops) {
        return Trial::Leaf(leaf);
    }
    // Where the sheet folds its arguments say little of its place. It is
    // seen from outside instead.
    let size = m.size(&loops.concat());
    let rates: Vec<f64> = flat.iter().zip(&loops).flat_map(|(f, l)| leasts(m, size, f, l)).collect();
    let least = rates.iter().fold(f64::MAX, |a: f64, b| a.min(*b));
    let mut seen = false;
    if least < 0.05 {
        // At the pinch itself the sheet has no normal.
        let stations: Vec<(V, V)> = loops.iter().flatten().copied().zip(flat.iter().flatten().map(|a| a.normal)).zip(&rates).filter(|s| *s.1 > PINCH).map(|s| s.0).collect();
        let view = View::best(m, &stations);
        if let Some((_, v)) = view.filter(|v| v.0 > 0.2) {
            seen = true;
            let at = |(&x, a): (&V, &At)| Station { ab: v.plane(a.world), r: v.state(x), world: a.world };
            let loops = loops.iter().zip(&flat).map(|(l, f)| l.iter().zip(f).map(at).collect()).collect();
            let r = Region::new(&v, loops, [vec![], vec![]]);
            // A sheet may be pleated by less than any of this resolves. No
            // division rids it of that, but a large enough view does.
            let cap = if least < 1e-3 { 1000 } else { 500 };
            if let Some(fit) = r.fit(tol, cap).map(|x| finer(&r, x, tol)) {
                return Trial::Leaf(Leaf {
                    piece: piece.clone(),
                    sheet: Sheet::Fitted(fit),
                    size,
                    origin: [0.; 3],
                    rows: [[0.; 3]; 3],
                    view: Some([v.axes[0], v.axes[1]]),
                });
            }
        }
        if depth > if least < 1e-3 { DEPTH - DEEP } else { DEPTH - FOLDS } {
            return Trial::Folds(seen);
        }
    }
    // Its arguments have a whole side for a point that stands still.
    let still = flat.iter().flatten().any(|a| a.still);
    let leaf = if still { None } else { charted(m, piece, &flat, &loops, tol, depth) };
    match leaf {
        Some(leaf) => Trial::Leaf(leaf),
        None if least < 0.05 => Trial::Folds(seen),
        None => Trial::Fails,
    }
}

/// A small net nearer its sheet, while that still leaves it small.
fn finer(r: &Region, x: Fit, tol: f64) -> Fit {
    let n = x.bases[0].len() * x.bases[1].len();
    if n > 400 {
        return x;
    }
    // Spans as thin as that follow noise beside a crease.
    let sound = |f: &Fit| f.bases.iter().all(|b| b.knots.windows(2).all(|w| w[1] == w[0] || w[1] - w[0] > 2e-3));
    r.fit(0.15 * tol, (4 * n).min(3000)).filter(sound).unwrap_or(x)
}

/// How near a tool of ordinary size is fitted.
const ORDINARY: f64 = 3e-4;

/// A leaf in the linear chart of the source's arguments that needs the
/// fewest controls.
fn charted(m: &Material, piece: &Piece, flat: &[Vec<At>], loops: &[Vec<V>], tol: f64, depth: usize) -> Option<Leaf> {
    let broken = creases(m);
    // A grazing projection needs many controls. Divide instead, while
    // divisions remain.
    let least: f64 = 0.05;
    let mut charts = chart::candidates(m, loops);
    if depth > 2 {
        charts.retain(|c| c.0 >= least);
    }
    let regions: Vec<Region> = charts
        .iter()
        .map(|(_, c)| {
            let loops = loops
                .iter()
                .zip(flat)
                .map(|(l, f)| {
                    let at = |(&x, a): (&V, &At)| {
                        let [a0, b, r] = c.plane(x);
                        Station { ab: [a0, b], r: [r, 0., 0.], world: a.world }
                    };
                    l.iter().zip(f).map(at).collect()
                })
                .collect();
            let mut creases = [vec![], vec![]];
            let loops: Vec<Vec<Station>> = loops;
            for k in 0..2 {
                for axis in 0..2 {
                    // Only a coordinate that is u or v alone.
                    let row = c.rows[k];
                    if (0..3).all(|j| j == axis || row[j] == 0.) {
                        creases[k] = broken[axis].iter().map(|&x| (x - c.origin[axis]) * c.size[axis] * row[axis]).collect();
                        creases[k].sort_by(f64::total_cmp);
                        // A trim that runs along a crease lies on both sides
                        // of it by what a trace is off.
                        let along = || loops.iter().flatten().map(|s| s.ab[k]);
                        let (lo, hi) = (along().fold(f64::MAX, f64::min), along().fold(f64::MIN, f64::max));
                        creases[k].retain(|c| *c > lo + 1e-3 && *c < hi - 1e-3);
                    }
                }
            }
            Region::new(c, loops, creases)
        })
        .collect();
    // Many small nets are read faster than a large one. A fit ten times
    // nearer takes some three times the controls, as the root of it for cubics,
    // and a region is not divided for being held nearer.
    let nearer = (ORDINARY / tol).max(1.).sqrt();
    let cap = if depth > 3 { ((1200. * nearer) as usize).min(8000) } else { 8000 };
    let most = (cap / 2).min(2500);
    // One cubic each way: no net has fewer controls.
    const LEAST: usize = 16;
    let mut best: Option<(usize, usize)> = None;
    for (k, r) in regions.iter().enumerate() {
        if best.is_some_and(|b| b.0 == LEAST) {
            break;
        }
        let got = r.trial(10. * tol, best.map_or(most, |b| b.0));
        if let Some(n) = got.filter(|n| best.is_none_or(|b| *n < b.0)) {
            best = Some((n, k));
        }
    }
    // Fibres can mislead where the net itself fits. That takes long to find
    // out, so it is left until few divisions remain.
    let k = best.map(|b| b.1).or_else(|| (0..regions.len()).find(|&k| depth < 3 && regions[k].fit(10. * tol, most).is_some()))?;
    // A strip narrower than the trial can tell is one cubic to it in any chart,
    // and in one that lies askew to it the fit still needs a net all over.
    let tied = best.is_some_and(|b| b.0 == LEAST);
    let alike = |i: &usize| tied && regions[*i].trial(10. * tol, LEAST).is_some();
    let (k, fit) = std::iter::once(k)
        .chain((k + 1..regions.len()).filter(alike))
        .find_map(|k| Some((k, regions[k].fit(tol, cap)?)))?;
    let fit = finer(&regions[k], fit, tol);
    let c: &Chart = &charts[k].1;
    Some(Leaf { piece: piece.clone(), sheet: Sheet::Fitted(fit), size: c.size, origin: c.origin, rows: c.rows, view: None })
}

/// Whether a part has next to no area for its length, by its arguments or
/// in space.
fn thin(m: &Material, arcs: &Arcs, size: V, piece: &Piece, least: f64) -> bool {
    let rings: Vec<Vec<At>> = piece.rings.iter().map(|r| m.flatten(arcs, r)).collect();
    let wide = |at: &dyn Fn(&At) -> V| {
        let (mut twice, mut round) = ([0.; 3], 0.);
        for r in &rings {
            let x: Vec<V> = r.iter().map(at).collect();
            for i in 0..x.len() {
                let (p, q) = (sub(x[i], x[0]), sub(x[(i + 1) % x.len()], x[0]));
                twice = add(twice, cross(p, q));
                round += distance(p, q);
            }
        }
        norm(twice) / round
    };
    wide(&|a| [0, 1, 2].map(|k| a.args[k] * size[k])).min(wide(&|a| a.world)) < least
}

/// Whether a cut leaves a ring nearly along it. The curves drawn through
/// the two could cross there.
fn grazes(m: &Material, arcs: &Arcs, piece: &Piece, new: usize) -> bool {
    piece.rings.iter().any(|r| {
        let f = m.flatten(arcs, r);
        let n = f.len();
        (0..n).any(|i| {
            let (a, b) = (f[(i + n - 1) % n].used, f[i].used);
            if a == b || (r[a].arc >= new) == (r[b].arc >= new) {
                return false;
            }
            // Both sides as far from the corner, while they are short of it.
            let go = |way: usize| {
                (1..n.min(400)).map(|k| f[(i + k * way) % n].world).take_while(|p| distance(*p, f[i].world) < 0.02).last()
            };
            let (Some(p), Some(q)) = (go(n - 1), go(1)) else { return false };
            let (p, q) = (sub(p, f[i].world), sub(q, f[i].world));
            matches!((normalised(p), normalised(q)), (Some(p), Some(q)) if distance(p, q) < 0.03)
        })
    })
}

/// Whether two short lines on one sheet cross: they are nearest within both,
/// and lie on one another there.
fn over(a: [V; 2], b: [V; 2]) -> Option<V> {
    let (d, e, w) = (sub(a[1], a[0]), sub(b[1], b[0]), sub(a[0], b[0]));
    if (0..3).any(|k| a[0][k].min(a[1][k]) > b[0][k].max(b[1][k]) + norm(d) || b[0][k].min(b[1][k]) > a[0][k].max(a[1][k]) + norm(d)) {
        return None;
    }
    let (dd, ee, de, dw, ew) = (dot(d, d), dot(e, e), dot(d, e), dot(d, w), dot(e, w));
    let det = dd * ee - de * de;
    if !(det > 1e-12 * dd * ee) {
        return None;
    }
    let (s, t) = ((de * ew - ee * dw) / det, (dd * ew - de * dw) / det);
    let within = |x: f64| x > 1e-9 && x < 1. - 1e-9;
    let gap = norm(add(w, sub(scale(d, s), scale(e, t))));
    (within(s) && within(t) && gap < 0.05 * dd.min(ee).sqrt()).then(|| add(a[0], scale(d, s)))
}

/// Whether a cut runs nearer than 'least' to the rest of its ring, past what
/// the corners at its ends explain, or to another ring of its part, or
/// crosses either. Levels are only found to meet a trim between two of its
/// stations, and two that meet it twice there are not.
fn crowds(m: &Material, arcs: &Arcs, size: V, piece: &Piece, new: usize, least: f64) -> bool {
    let apart = if least > 1e-4 { 0.03 } else { 1e-3 };
    let flat: Vec<Vec<At>> = piece.rings.iter().map(|r| m.flatten(arcs, r)).collect();
    let scaled = |f: &[At]| -> Vec<V> { f.iter().map(|a| [0, 1, 2].map(|k| a.args[k] * size[k])).collect() };
    let turns = |k: usize| m.period[k].map_or(vec![0.], |p| (-2..=2).map(|i| i as f64 * p * size[k]).collect());
    piece.rings.iter().enumerate().any(|(which, r)| {
        let f = &flat[which];
        let n = f.len();
        let x = scaled(f);
        if !r.iter().any(|u| u.arc >= new) {
            return false;
        }
        // The lines of the other rings, wherever they come round to this one.
        let mut others: Vec<[V; 2]> = vec![];
        for q in (0..flat.len()).filter(|&q| q != which) {
            let y = scaled(&flat[q]);
            for a in turns(0) {
                for b in turns(1) {
                    let at = |i: usize| add(y[i % y.len()], [a, b, 0.]);
                    others.extend((0..y.len()).map(|i| [at(i), at(i + 1)]));
                }
            }
        }
        let next = |p: V, [q, w]: [V; 2], least: f64| {
            (0..3).all(|k| p[k] > q[k].min(w[k]) - least && p[k] < q[k].max(w[k]) + least) && segment_distance(p, q, w) < least
        };
        (0..r.len()).filter(|&u| r[u].arc >= new).any(|u| {
            let own: Vec<usize> = (0..n).filter(|&i| f[i].used == u).collect();
            let (Some(&a), Some(&b)) = (own.first(), own.last()) else { return false };
            let ends = [x[a], x[(b + 1) % n]];
            own.iter().any(|&i| {
                let j = (i + 1) % n;
                // (at its ends it leaves the ring, to rounding)
                let met = |p: V| distance(p, ends[0]).min(distance(p, ends[1])) > 1e-5;
                if (0..n).any(|k| f[k].used != u && over([x[i], x[j]], [x[k], x[(k + 1) % n]]).is_some_and(met)) {
                    return true;
                }
                if others.iter().any(|&o| over([x[i], x[j]], o).is_some()) {
                    return true;
                }
                // (between its stations too, where they are far apart)
                [0., 0.5].iter().any(|&t| {
                    let p = add(x[i], scale(sub(x[(i + 1) % n], x[i]), t));
                    if others.iter().any(|&o| next(p, o, least)) {
                        return true;
                    }
                    let far = distance(p, ends[0]).min(distance(p, ends[1]));
                    let least = least.min(apart * far);
                    far > 0. && (0..n).filter(|&j| f[j].used != u).any(|j| next(p, [x[j], x[(j + 1) % n]], least))
                })
            })
        })
    })
}

/// Below this rate a sheet has no normal to speak of.
const PINCH: f64 = 1e-4;

/// The least rate of the bounding sheet by its own scaled arguments, and its
/// normal by the order of these.
fn rate(m: &Material, size: V, x: V) -> Option<(f64, V)> {
    let (_, t, _, grad) = m.jet(x)?;
    let n = normalised([0, 1, 2].map(|k| grad[k] / size[k]))?;
    let (a, _) = across(n);
    let image = [a, cross(n, a)].map(|e| (0..3).fold([0.; 3], |v, k| add(v, scale(t[k], e[k] / size[k]))));
    Some((tensor::least(image), cross(image[0], image[1])))
}

/// Whether a cut runs over a pleat: the sheet lies the other way up on a part
/// of it.
fn turns_over(m: &Material, size: V, cut: &[Seam]) -> bool {
    let mut up = [false; 2];
    for z in cut {
        let h = &z.sides[0];
        if let Some((_, n)) = rate(m, size, h.args).filter(|r| r.0 > 1e-3) {
            up[usize::from(dot(n, h.normal) > 0.)] = true;
        }
    }
    up[0] && up[1]
}

/// The least rate of the sheet at each station of a ring. Between two where
/// the sheet turns over it is next to nothing.
fn leasts(m: &Material, size: V, ring: &[At], args: &[V]) -> Vec<f64> {
    let all: Vec<(f64, V)> = args.iter().map(|&x| rate(m, size, x).unwrap_or((0., [0.; 3]))).collect();
    let mut out: Vec<f64> = all.iter().map(|x| x.0).collect();
    let side = |i: usize| dot(all[i].1, ring[i].normal) > 0.;
    for i in 0..ring.len() {
        let j = (i + 1) % ring.len();
        if side(i) != side(j) || dot(ring[i].normal, ring[j].normal) < 0. {
            out[i] = out[i].min(2. * PINCH);
            out[j] = out[j].min(2. * PINCH);
        }
    }
    out
}

fn ring_start(rings: &[Ring], used: usize) -> usize {
    let mut start = 0;
    for r in rings {
        if used < start + r.len() {
            break;
        }
        start += r.len();
    }
    start
}

/// Fit a region, dividing until every part has one chart.
pub fn solve(m: &Material, arcs: &mut Arcs, piece: Piece, tol: f64, depth: usize) -> Result<Vec<Leaf>, String> {
    let got = attempt(m, arcs, &piece, tol, depth);
    let folds = match got {
        Trial::Leaf(leaf) => return Ok(vec![leaf]),
        Trial::Folds(seen) => Some(seen),
        Trial::Fails => None,
    };
    let base = arcs.cuts.len();
    match divide(m, arcs, &piece, tol, depth, folds) {
        Err(_) if folds.is_some() => {
            arcs.cuts.truncate(base);
            if depth > DEPTH - DEEP {
                solve(m, arcs, piece, tol, DEPTH - DEEP)
            } else {
                divide(m, arcs, &piece, tol, depth, None)
            }
        }
        r => r,
    }
}

/// How often a region may be divided, and how often to part a fold.
pub const DEPTH: usize = 11;
const FOLDS: usize = 4;
/// The same for one that all but closes up.
const DEEP: usize = 5;
/// The most divisions a region is given in all. One that its divisions do not
/// help would be halved and tried again at every depth.
const MOST: usize = 400;

fn divide(m: &Material, arcs: &mut Arcs, piece: &Piece, tol: f64, depth: usize, folds: Option<bool>) -> Result<Vec<Leaf>, String> {
    let folded = folds.is_some();
    let name = format!("{:?}", piece.generator);
    if depth == 0 {
        return Err(format!("{name}: no chart at the last division"));
    }
    if m.divisions.fetch_add(1, Ordering::Relaxed) >= MOST {
        return Err(format!("{name}: no charts in {MOST} divisions"));
    }
    let flat: Vec<At> = m.flats(arcs, &piece.rings).concat();
    let args: Vec<V> = flat.iter().map(|a| a.args).collect();
    let size = m.size(&args);
    let grads: Vec<V> = args
        .iter()
        .map(|&x| m.jet(x).and_then(|j| normalised([0, 1, 2].map(|k| j.3[k] / size[k]))).unwrap_or_default())
        .collect();
    // The stations where the sheet folds.
    let spot = |i: usize| [0, 1, 2].map(|k| args[i][k] * size[k]);
    let rates: Vec<f64> = if folded {
        let mut i = 0;
        piece
            .rings
            .iter()
            .flat_map(|r| {
                let f = m.flatten(arcs, r);
                i += f.len();
                leasts(m, size, &f, &args[i - f.len()..i])
            })
            .collect()
    } else {
        vec![1.; args.len()]
    };
    let bent: Vec<bool> = rates.iter().map(|r| *r < 0.1).collect();
    let all = bent.iter().filter(|b| **b).count() as f64;
    let q = std::f64::consts::FRAC_1_SQRT_2;
    let normals = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [q, 0., q], [q, 0., -q], [0., q, q], [0., q, -q], [q, q, 0.], [q, -q, 0.]];
    // Rank levels by how well one projection holds each side of the
    // rings, then trace the best that divides the region.
    let mut order = vec![];
    let pairs = doubled(&piece.rings);
    let worst = piece.rings.iter().map(|r| tied(arcs, r)).max().unwrap_or(0);
    // The stations of each use, over all the rings.
    let mut start = 0;
    let owner: Vec<usize> = piece
        .rings
        .iter()
        .flat_map(|r| {
            let base = start;
            start += r.len();
            m.flatten(arcs, r).iter().map(|a| base + a.used).collect::<Vec<_>>()
        })
        .collect();
    let mut levels: Vec<(V, f64, f64)> = vec![];
    let wound = piece.rings.iter().find_map(|r| winds(m, &m.flatten(arcs, r)));
    for (axis, n) in normals.into_iter().enumerate() {
        if wound.is_some_and(|(k, _)| k != axis) {
            continue;
        }
        let h = args.iter().map(|x| (0..3).map(|k| n[k] * x[k] * size[k]).sum::<f64>());
        let (lo, hi) = h.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
        if hi - lo > 1e-6 {
            levels.extend((1..24).map(|i| i as f64 / 24. + 0.0037).map(|f| (n, lo + f * (hi - lo), f)));
        }
    }
    // Where two folds lie close together there is a pleat between them.
    let pleats: Vec<usize> = if folded && matches!(piece.generator, Generator::Face(_)) {
        // (each ring from a station off the folds: one that starts at a fold
        // has it at both its ends)
        let mut round = vec![];
        let mut start = 0;
        for r in &piece.rings {
            let n = m.flatten(arcs, r).len();
            let off = (0..n).find(|i| rates[start + i] > 2. * PINCH).unwrap_or(0);
            round.extend((0..n).map(|i| start + (i + off) % n));
            start += n;
        }
        let low = |i: usize| rates[round[i]] <= 2. * PINCH;
        let over: Vec<usize> = (1..round.len()).filter(|&i| low(i - 1) && low(i)).collect();
        over.windows(2)
            .filter(|w| w[1] > w[0] + 1)
            .map(|w| [round[w[0]], round[w[1]]])
            .filter(|w| distance(flat[w[0]].world, flat[w[1]].world) < 0.01)
            .flatten()
            .collect()
    } else {
        vec![]
    };
    // About a pinch the sheet's normal turns half round. It is parted
    // through the pinch itself.
    if folded {
        let least = (0..args.len()).min_by(|&i, &j| rates[i].total_cmp(&rates[j])).unwrap();
        let worst = pleats.first().copied().unwrap_or(least);
        for (axis, n) in normals.into_iter().enumerate() {
            if wound.is_none_or(|(k, _)| k == axis) {
                let c = (0..3).map(|k| n[k] * args[worst][k] * size[k]).sum();
                levels.push((n, c, 0.5));
                // Or a small neighbourhood of it is cut off.
                let l = args.iter().map(|x| ((0..3).map(|k| n[k] * x[k] * size[k]).sum::<f64>() - c).abs()).fold(0., f64::max);
                for f in [0.01, 0.03, 0.1, 0.2] {
                    levels.extend([(n, c + f * l, 0.5), (n, c - f * l, 0.5)]);
                }
            }
        }
    }
    // Where both uses of a stretch start at one point, a level through
    // that point and between them.
    for p in pairs.iter().filter(|_| wound.is_none()) {
        let line = |o: usize| -> Vec<V> {
            let mut v: Vec<V> = owner.iter().zip(&args).filter(|(u, _)| **u == o).map(|(_, x)| [0, 1, 2].map(|k| x[k] * size[k])).collect();
            // Close with the first station of the next use.
            if let Some(i) = owner.iter().rposition(|u| *u == o) {
                let j = if i + 1 < args.len() && (owner[i + 1] == o + 1) { i + 1 } else { owner.iter().position(|u| *u == ring_start(&piece.rings, o)).unwrap() };
                v.push([0, 1, 2].map(|k| args[j][k] * size[k]));
            }
            v
        };
        let (x, y) = (line(p[0]), line(p[1]));
        for (x, y) in [(x.clone(), { let mut y = y.clone(); y.reverse(); y }), ({ let mut x = x; x.reverse(); x }, y)] {
            if norm(sub(x[0], y[0])) < 1e-6 && x.len() > 1 && y.len() > 1 {
                for part in [1, 2, 4] {
                    let (i, j) = (((x.len() - 1) / part).max(1), ((y.len() - 1) / part).max(1));
                    let toward = |v: &[V], i: usize| normalised(sub(v[i], v[0]));
                    if let (Some(a), Some(b)) = (toward(&x, i), toward(&y, j)) {
                        // Midway between them, or a little nearer either.
                        let (d, m) = (sub(a, b), add(a, b));
                        for f in [0., 0.1, -0.1] {
                            let lean = f * dot(d, d) / dot(m, m).max(1e-6);
                            if let Some(n) = normalised(add(d, scale(m, lean))) {
                                levels.push((n, dot(n, x[0]), 0.5));
                            }
                        }
                    }
                }
            }
        }
    }
    for (n, c, f) in levels {
        let h: Vec<f64> = args.iter().map(|x| (0..3).map(|k| n[k] * x[k] * size[k]).sum()).collect();
        let pick = |up: bool| -> Vec<V> {
            h.iter().zip(&grads).filter(|(h, _)| (**h > c) == up).map(|x| *x.1).collect()
        };
        let (a, b) = (pick(false), pick(true));
        if a.len().min(b.len()) < 3 {
            continue;
        }
        if folded {
            // Parted from the rest, and seen along one direction.
            let mut bad = 0.;
            let mut seen: f64 = 0.4;
            for up in [false, true] {
                let side = || (0..h.len()).filter(|&i| (h[i] > c) == up);
                let count = side().count() as f64;
                let k = side().filter(|&i| bent[i]).count() as f64;
                bad += 2. * k * (count - k) / count;
                if k > 0. {
                    let w: Vec<V> = side().filter(|&i| rates[i] > PINCH).filter_map(|i| normalised(flat[i].normal)).collect();
                    seen = seen.min(chart::margin(&w));
                }
            }
            let count = h.len() as f64;
            let gain = 1. - bad / (2. * all * (count - all) / count).max(1e-9);
            let score = if folds == Some(true) {
                // All of it can be seen, so what matters is how small
                // the part about the pinch is.
                let i = (0..h.len()).min_by(|&i, &j| rates[i].total_cmp(&rates[j])).unwrap();
                let far = |up: bool| (0..h.len()).filter(|&j| (h[j] > c) == up).map(|j| distance(spot(j), spot(i))).fold(0., f64::max);
                let (own, other) = (far(h[i] > c), far(h[i] <= c));
                gain - own / own.max(other)
            } else {
                gain + 3. * seen
            };
            order.push((score, n, c));
            continue;
        }
        let (x, y) = (chart::margin(&a).min(0.4), chart::margin(&b).min(0.4));
        // A stretch used twice must first come apart.
        let apart = pairs
            .iter()
            .filter(|p| {
                let at = |u: usize| {
                    let all: Vec<bool> = owner.iter().zip(&h).filter(|(o, h)| **o == u && (**h - c).abs() > 1e-7).map(|(_, h)| *h > c).collect();
                    let up = all.iter().filter(|x| **x).count();
                    (up == 0 || up == all.len()).then_some(up > 0)
                };
                matches!((at(p[0]), at(p[1])), (Some(a), Some(b)) if a != b)
            })
            .count();
        order.push((10. * apart as f64 + x.min(y) + 0.1 * x.max(y) + 0.1 * f.min(1. - f), n, c));
    }
    order.sort_by(|a, b| b.0.total_cmp(&a.0));
    let base = arcs.cuts.len();
    let mut found = None;
    // A cut beside a trim leaves a sliver. That is the last resort.
    // Nor is any level left untried before giving up.
    let widths = if folded { vec![5e-3] } else { vec![3e-3, 1e-3, 3e-4, 1e-4, 1e-3, 1e-4] };
    let pleat = !pleats.is_empty();
    // A pleat runs on inside, where no trim tells how far. The cut has to
    // clear it, so the new cuts themselves are read. (A trim or an older cut
    // that ends at a fold has no pleat there, and may part from the rest.)
    let pleated = |arcs: &Arcs, r: &Ring| {
        let f = m.flatten(arcs, r);
        let a: Vec<V> = f.iter().map(|a| a.args).collect();
        let on = |x: &At| {
            r[x.used].arc >= arcs.traced.len() + base || pleats.iter().any(|&p| distance(flat[p].world, x.world) < 0.01)
        };
        leasts(m, size, &f, &a).iter().zip(&f).any(|(rate, x)| *rate < 1e-3 && on(x))
    };
    let mut clear: Option<(f64, _, _)> = None;
    let most = if pleat { 200 } else { 40 };
    let ranks = |k: usize| if k < 4 { 0..most.min(order.len()) } else { most.min(order.len())..order.len() };
    // A pleat less deep than anything here resolves has no trim. It is drawn
    // over where a part holds the whole of it, and not where a cut runs through.
    let whole = matches!(piece.generator, Generator::Face(_));
    let first = order[ranks(0)].iter().filter(|_| whole && !pleat).map(|o| (o, widths[0], true));
    let then = widths.iter().enumerate().flat_map(|(k, w)| order[ranks(k)].iter().map(move |o| (o, *w, false)));
    for (&(_, n, c), least, whole) in first.chain(then) {
        arcs.cuts.truncate(base);
        let Some(rings) = piece.divide(m, arcs, size, n, c) else { continue };
        // A level that also clips a notch of a trim leaves a sliver there.
        let length = |c: &Vec<Seam>| c.windows(2).map(|w| distance(w[0].point, w[1].point)).sum::<f64>();
        if arcs.cuts[base..].iter().any(|c| length(c) < 2. * least || whole && turns_over(m, size, c)) {
            continue;
        }
        let left = |r: &Ring| doubled(std::slice::from_ref(r)).len();
        // (one that winds a period is opened first)
        if wound.is_none()
            && !pairs.is_empty()
            && rings.iter().map(left).sum::<usize>() >= pairs.len()
            && rings.iter().any(|r| tied(arcs, r) >= worst)
        {
            continue;
        }
        let parts = if m.plane().is_some() {
            let (parts, clear) = nested(m, arcs, rings);
            if !clear {
                continue;
            }
            parts
        } else {
            let holes = holes(m, arcs, &rings);
            let Some(parts) = group(m, arcs, rings, &holes) else { continue };
            parts
        };
        if parts.len() < 2 {
            continue;
        }
        // Of the cuts that clear a pleat, the one that leaves it the least part.
        let cost = if pleat {
            let round = |p: &Piece| {
                let f: Vec<At> = p.rings.iter().flat_map(|r| m.flatten(arcs, r)).collect();
                (0..f.len()).map(|i| distance(f[i].world, f[(i + 1) % f.len()].world)).sum::<f64>()
            };
            let own: Vec<f64> = parts.iter().filter(|p| p.rings.iter().any(|r| pleated(arcs, r))).map(round).collect();
            1e3 * own.len().saturating_sub(1) as f64 + own.iter().fold(0., |a: f64, b| a.max(*b))
        } else {
            0.
        };
        if clear.as_ref().is_some_and(|c| cost >= c.0) {
            continue;
        }
        if parts.iter().any(|p| thin(m, arcs, size, p, least)) {
            continue;
        }
        let new = arcs.traced.len() + base;
        if parts.iter().any(|p| crowds(m, arcs, size, p, new, least)) {
            continue;
        }
        if least > 1e-4 && parts.iter().any(|p| grazes(m, arcs, p, new)) {
            continue;
        }
        if pleat {
            clear = Some((cost, parts, arcs.cuts[base..].to_vec()));
            continue;
        }
        found = Some(parts);
        break;
    }
    if let Some((_, x, cuts)) = clear {
        arcs.cuts.truncate(base);
        arcs.cuts.extend(cuts);
        found = Some(x);
    }
    let Some(parts) = found else {
        arcs.cuts.truncate(base);
        return Err(format!("{name}: no level divides the region"));
    };
    let mut out = vec![];
    for p in parts {
        out.extend(solve(m, arcs, p, tol, depth - 1)?);
    }
    Ok(out)
}
