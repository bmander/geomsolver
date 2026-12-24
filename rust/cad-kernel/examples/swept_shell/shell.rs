//! Fit every bounding region, dividing the ones no single chart holds.
use super::chart::{self, Chart, View};
use super::piece::*;
use super::region::{Region, Station};
use super::source::Source;
use super::tensor::{self, Fit};
use cad_kernel::{
    geom::{Curve, Rigid, Surface},
    swept::degree::{Generator, Seam},
    util::space::*,
    V,
};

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
    pub error: f64,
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
    /// The surface's tangents along the chart's coordinates.
    pub fn point(&self, [a, b]: [f64; 2]) -> V {
        match &self.sheet {
            Sheet::Fitted(f) => f.eval([a, b]),
            Sheet::Moved(s) => s.d1([a / self.size[0], b / self.size[1]]).0,
        }
    }
    pub fn tangents(&self, [a, b]: [f64; 2]) -> [V; 2] {
        match &self.sheet {
            Sheet::Fitted(f) => f.tangents([a, b]),
            Sheet::Moved(s) => {
                let d = s.d1([a / self.size[0], b / self.size[1]]);
                [scale(d.1, 1. / self.size[0]), scale(d.2, 1. / self.size[1])]
            }
        }
    }
    pub fn controls(&self) -> usize {
        match &self.sheet {
            Sheet::Fitted(f) => f.active.iter().filter(|a| **a).count(),
            Sheet::Moved(Surface::BSpline(_, n)) => n.poles.len() * n.poles[0].len(),
            Sheet::Moved(_) => 1,
        }
    }
}

/// The rings of one region on one sheet of its periods.
pub fn align(m: &Material, loops: &mut [Vec<V>]) {
    let first = loops[0].clone();
    for l in &mut loops[1..] {
        let mid = |l: &[V], k: usize| l.iter().map(|x| x[k]).sum::<f64>() / l.len() as f64;
        for k in 0..2 {
            if let Some(p) = m.period[k] {
                let s = p * ((mid(l, k) - mid(&first, k)) / p).round();
                l.iter_mut().for_each(|x| x[k] -= s);
            }
        }
    }
}

/// A cap keeps its source surface where the region lies in one sheet of
/// that surface's own domain.
fn cap(m: &Material, piece: &Piece, loops: &[Vec<V>]) -> Option<Leaf> {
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
    Some(Leaf { piece: piece.clone(), sheet, error: 0., size, origin, rows: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], view: None })
}

macro_rules! say {
    ($($x:tt)*) => { if std::env::var_os("SHELL_DEBUG").is_some() { eprintln!($($x)*) } };
}

/// Positive for a boundary about the region, negative for a hole and
/// zero where no projection tells.
fn winding(m: &Material, flat: &[At]) -> f64 {
    let args: Vec<V> = flat.iter().map(|a| a.args).collect();
    let loops = [args];
    let charts = chart::candidates(m, &loops);
    let jets: Vec<Option<(V, [V; 3], f64, V)>> = flat.iter().map(|a| m.jet(a.args)).collect();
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
    if std::env::var_os("WIND").is_some() {
        let v: Vec<_> = charts.iter().map(|(margin, c)| {
            let p: Vec<V> = loops[0].iter().map(|&x| c.plane(x)).collect();
            let n = p.len();
            let area: f64 = (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[i][1] * p[(i + 1) % n][0]).sum();
            (*margin, area)
        }).collect();
        say!("winding {:?} {sum} {v:.3?}", m.generator);
    }
    // Projections that barely hold the ring say nothing of its side.
    if sum < -0.05 {
        -1.
    } else if sum > 0.05 {
        1.
    } else {
        0.
    }
}

/// Orient every connected shell so its regions lie to the right of
/// their rings, by the vote of its contact regions. Returns the shell
/// of each ring.
pub fn orient(src: &Source, traced: &[Vec<Seam>], wires: &mut [(Generator, Ring)]) -> Vec<usize> {
    let mut shell: Vec<usize> = (0..wires.len()).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut first = vec![usize::MAX; traced.len()];
    for w in 0..wires.len() {
        for u in &wires[w].1 {
            if first[u.arc] == usize::MAX {
                first[u.arc] = w;
            } else {
                let (a, b) = (root(&mut shell, first[u.arc]), root(&mut shell, w));
                shell[a.max(b)] = a.min(b);
            }
        }
    }
    for i in 0..wires.len() {
        shell[i] = root(&mut shell, i);
    }
    let arcs = Arcs { traced, cuts: vec![] };
    let votes = cad_kernel::util::par::indices(wires.len(), |i| {
        let (g, r) = &wires[i];
        let m = Material::new(src, *g);
        let f = m.flatten(&arcs, r);
        if let Generator::Start(k) | Generator::End(k) = g {
            let own = |r: &Ring| m.flatten(&arcs, r).iter().map(|a| [a.args[0], a.args[1]]).collect::<Vec<_>>();
            let ring = own(r);
            let hole = wires.iter().enumerate().any(|(j, (h, o))| {
                j != i && h == g && {
                    let o = own(o);
                    2 * ring.iter().filter(|p| within(**p, &o)).count() > ring.len()
                }
            });
            // The region is to the right of the ring about the normal.
            let flip = if src.tool.faces()[*k].reversed { 1. } else { -1. };
            return area(&ring).signum() * flip * f.len() as f64 * if hole { 1e-6 } else { 1. };
        }
        if m.plane().is_some() {
            return 0.;
        }
        // Only a ring within another of its generator can be a hole.
        let hole = wires.iter().enumerate().any(|(j, (h, o))| {
            j != i && h == g && {
                let o: Vec<V> = m.flatten(&arcs, o).iter().map(|a| a.args).collect();
                let charts = chart::candidates(&m, &[o.clone()]);
                let best = charts.iter().max_by(|a, b| a.0.total_cmp(&b.0));
                best.is_none_or(|(_, c)| {
                    let flat = |x: V| {
                        let p = c.plane(x);
                        [p[0], p[1]]
                    };
                    let ring: Vec<[f64; 2]> = o.iter().map(|&x| flat(x)).collect();
                    2 * f.iter().filter(|a| within(flat(a.args), &ring)).count() > f.len()
                })
            }
        });
        winding(&m, &f) * f.len() as f64 * if hole { 1e-6 } else { 1. }
    });
    let mut sum = vec![0.; wires.len()];
    for (i, v) in votes.iter().enumerate() {
        sum[shell[i]] += v;
    }
    for i in 0..wires.len() {
        if sum[shell[i]].abs() < 1. {
            say!("shell {} has no vote", shell[i]);
        }
        if votes[i] * sum[shell[i]] < 0. {
            let v: Vec<_> = (0..wires.len()).filter(|&j| shell[j] == shell[i] && votes[j] != 0. && votes[i].abs() > 1.).take(12).map(|j| (j, wires[j].0, votes[j])).collect();
            say!("vote {i} {:?} {} of {} in {v:?}", wires[i].0, votes[i], sum[shell[i]]);
        }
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
    order.sort_by_key(|&k| std::cmp::Reverse(count(k)));
    for pass in 0..2 {
        for n in 1..order.len() {
            let found = (0..wires.len()).filter(|&i| shell[i] == order[n] && matches!(wires[i].0, Generator::Face(_))).find_map(|i| {
                let m = Material::new(src, wires[i].0);
                let near: Vec<usize> = (0..wires.len()).filter(|&j| j == i || wires[j].0 == wires[i].0).collect();
                let flat: Vec<Vec<At>> = near.iter().map(|&j| m.flatten(&arcs, &wires[j].1)).collect();
                let h = near.iter().position(|&j| j == i).unwrap();
                let outer = Some(winding(&m, &flat[h])).filter(|w| *w != 0.)? > 0.;
                let (j, inside) = meets(&m, &flat, h, !outer, |_| true)?;
                let known = order.iter().position(|&k| k == shell[near[j]]).unwrap() < if pass == 0 { n } else { order.len() };
                (known && shell[near[j]] != order[n]).then_some((outer, inside, i, near[j]))
            });
            if let Some((outer, inside, i, j)) = found {
                if outer == inside {
                    say!("shell {} of {} rings turns: ring {i} of {:?} within {j}: {inside}", order[n], count(order[n]), wires[i].0);
                    for k in (0..wires.len()).filter(|&k| shell[k] == order[n]) {
                        wires[k].1.reverse();
                        wires[k].1.iter_mut().for_each(|u| u.reversed = !u.reversed);
                    }
                }
            }
        }
    }
    shell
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
fn twice(rings: &[Ring]) -> bool {
    !doubled(rings).is_empty()
}

/// Lines where the region is only continuous.
pub fn creases(m: &Material) -> [Vec<f64>; 2] {
    let list = |knots: &[f64], degree: usize, smooth: usize| -> Vec<f64> {
        let d = cad_kernel::nurbs::distinct(knots);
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

/// Group a generator's wires into connected regions.
pub fn pieces(src: &Source, traced: &[Vec<Seam>], generator: Generator, rings: Vec<Ring>) -> Option<Vec<Piece>> {
    let m = Material::new(src, generator);
    let arcs = Arcs { traced, cuts: vec![] };
    if m.plane().is_some() {
        return Some(nested(&m, &arcs, rings));
    }
    let holes: Vec<bool> = rings.iter().map(|r| winding(&m, &m.flatten(&arcs, r)) < 0.).collect();
    if holes.iter().any(|h| *h) {
        let len = |r: &Ring| m.flatten(&arcs, r).len();
        say!("{generator:?} holes {holes:?} stations {:?}", rings.iter().map(len).collect::<Vec<_>>());
    }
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
        say!("  least rate {least:.1e}, view margin {:?}", view.as_ref().map(|v| v.0));
        if let Some((_, v)) = view.filter(|v| v.0 > 0.2) {
            seen = true;
            let at = |(&x, a): (&V, &At)| Station { ab: v.plane(a.world), r: v.state(x), world: a.world };
            let loops = loops.iter().zip(&flat).map(|(l, f)| l.iter().zip(f).map(at).collect()).collect();
            let r = Region { map: &v, loops, creases: [vec![], vec![]] };
            // A sheet may be pleated by less than any of this resolves. No
            // division rids it of that, but a large enough view does.
            let cap = if least < 1e-3 { 2000 } else { 700 };
            if let Some((fit, error)) = r.fit(tol, cap).map(|x| finer(&r, x, tol)) {
                say!("  viewed {}x{}", fit.bases[0].len(), fit.bases[1].len());
                return Trial::Leaf(Leaf {
                    piece: piece.clone(),
                    sheet: Sheet::Fitted(fit),
                    error,
                    size,
                    origin: [0.; 3],
                    rows: [[0.; 3]; 3],
                    view: Some([v.axes[0], v.axes[1]]),
                });
            }
            say!("  no view fits, {} stations at {:.3?}", stations.len(), flat[0][0].world);
        }
        if depth > if least < 1e-3 { DEPTH - DEEP } else { DEPTH - FOLDS } {
            return Trial::Folds(seen);
        }
        say!("  charted with its fold {least:.1e}: {:?} at {:.3?}, {} stations", piece.generator, flat[0][0].world, flat.concat().len());
    }
    match charted(m, piece, &flat, &loops, tol, depth) {
        Some(leaf) => Trial::Leaf(leaf),
        None if least < 0.05 => Trial::Folds(seen),
        None => Trial::Fails,
    }
}

/// A small net nearer its sheet, while that still leaves it small.
fn finer(r: &Region, x: (Fit, f64), tol: f64) -> (Fit, f64) {
    let n = x.0.bases[0].len() * x.0.bases[1].len();
    if n > 400 {
        return x;
    }
    // Spans as thin as that follow noise beside a crease.
    let sound = |f: &Fit| f.bases.iter().all(|b| b.knots.windows(2).all(|w| w[1] == w[0] || w[1] - w[0] > 2e-3));
    r.fit(0.15 * tol, (4 * n).min(3000)).filter(|y| sound(&y.0)).unwrap_or(x)
}

/// A leaf in the linear chart of the source's arguments that needs the
/// fewest controls.
fn charted(m: &Material, piece: &Piece, flat: &[Vec<At>], loops: &[Vec<V>], tol: f64, depth: usize) -> Option<Leaf> {
    let broken = creases(m);
    // A grazing projection needs many controls. Divide instead, while
    // divisions remain.
    let least: f64 = std::env::var("MARGIN").map_or(0.05, |x| x.parse().unwrap());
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
            Region { map: c, loops, creases }
        })
        .collect();
    let mut best: Option<(usize, usize)> = None;
    for (k, r) in regions.iter().enumerate() {
        let clock = std::time::Instant::now();
        let got = r.trial(10. * tol, best.map_or(2500, |b| b.0));
        say!("TRIAL {k} of {} margin {:.3} gives {got:?} in {:.4} best {best:?}", regions.len(), charts[k].0, clock.elapsed().as_secs_f64());
        if let Some(n) = got {
            if best.is_none_or(|b| n < b.0) {
                best = Some((n, k));
            }
        }
    }
    let Some((n, k)) = best else {
        let count: usize = loops.iter().map(|l| l.len()).sum();
        say!("  no fit: {} charts, margins {:.3?}, {count} stations, rings {}, first {:.3?}", charts.len(), charts.iter().map(|c| c.0).collect::<Vec<_>>(), loops.len(), loops[0][0]);
        return None;
    };
    // Many small nets are read faster than a large one. A fit ten times
    // nearer takes some three times the controls.
    let cap = if depth > 3 { 1200 } else { 8000 };
    if n > cap / 2 {
        say!("  a net of {n} and more is divided");
        return None;
    }
    let Some((fit, error)) = regions[k].fit(tol, cap).map(|x| finer(&regions[k], x, tol)) else {
        say!("  chart {k} fails its full fit");
        return None;
    };
    say!("  leaf {}x{}", fit.bases[0].len(), fit.bases[1].len());
    let c: &Chart = &charts[k].1;
    Some(Leaf { piece: piece.clone(), sheet: Sheet::Fitted(fit), error, size: c.size, origin: c.origin, rows: c.rows, view: None })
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

/// Below this rate a sheet has no normal to speak of.
const PINCH: f64 = 1e-4;

/// The least rate of the bounding sheet by its own scaled arguments, at
/// each station of a ring. Between two where the sheet turns over it is
/// next to nothing.
fn leasts(m: &Material, size: V, ring: &[At], args: &[V]) -> Vec<f64> {
    let at = |x: V| -> Option<(f64, V)> {
        let (_, t, _, grad) = m.jet(x)?;
        let n = normalised([0, 1, 2].map(|k| grad[k] / size[k]))?;
        let (a, _) = across(n);
        let image = [a, cross(n, a)].map(|e| (0..3).fold([0.; 3], |v, k| add(v, scale(t[k], e[k] / size[k]))));
        Some((tensor::least(image), cross(image[0], image[1])))
    };
    let all: Vec<(f64, V)> = args.iter().map(|&x| at(x).unwrap_or((0., [0.; 3]))).collect();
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
    let clock = std::time::Instant::now();
    let got = attempt(m, arcs, &piece, tol, depth);
    say!("SPENT {} {:?} depth {depth} {:?}", match &got { Trial::Leaf(l) if l.view.is_some() => "view", Trial::Leaf(_) => "leaf", Trial::Folds(_) => "folds", Trial::Fails => "fails" }, clock.elapsed().as_secs_f64(), piece.generator);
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

fn divide(m: &Material, arcs: &mut Arcs, piece: &Piece, tol: f64, depth: usize, folds: Option<bool>) -> Result<Vec<Leaf>, String> {
    let folded = folds.is_some();
    let name = format!("{:?}", piece.generator);
    for r in &piece.rings {
        let f = m.flatten(arcs, r);
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for a in &f {
            for k in 0..3 {
                lo[k] = lo[k].min(a.args[k]);
                hi[k] = hi[k].max(a.args[k]);
            }
        }
        say!("{name} ring {} from {:.3?} to {:.3?} box {lo:.3?} {hi:.3?}", f.len(), f[0].args, f[f.len() - 1].args);
    }
    if depth == 0 {
        if std::env::var_os("CORE").is_some() {
            for a in piece.rings.iter().flat_map(|r| m.flatten(arcs, r)) {
                let j = m.jet(a.args).unwrap();
                println!("core {:.6?} {:.5?} {:.3?} u{}", a.args, j.3, a.world, a.used);
            }
            // Newton for a critical point of the constraint.
            let jet = |x: V| m.jet(x).map(|j| (j.2, j.3));
            for start in piece.rings.iter().flat_map(|r| m.flatten(arcs, r)).step_by(40) {
                let mut x = start.args;
                for _ in 0..40 {
                    let Some((_, g)) = jet(x) else { break };
                    let mut a = [[0.; 3]; 3];
                    for k in 0..3 {
                        let mut y = x;
                        y[k] += 1e-5;
                        let Some((_, h)) = jet(y) else { break };
                        a[k] = scale(sub(h, g), 1e5);
                    }
                    let det = dot(a[0], cross(a[1], a[2]));
                    let s = [dot(g, cross(a[1], a[2])) / det, dot(a[0], cross(g, a[2])) / det, dot(a[0], cross(a[1], g)) / det];
                    let l = norm(s).max(0.3) / 0.3;
                    x = sub(x, scale(s, 1. / l));
                }
                println!("critical from {:.3?} at {x:.5?} {:.5?}", start.args, jet(x));
            }
        }
        return Err(format!("{name}: no chart at the last division"));
    }
    let flat: Vec<At> = piece.rings.iter().flat_map(|r| m.flatten(arcs, r)).collect();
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
    let mut levels: Vec<(usize, V, f64, f64)> = vec![];
    let wound = piece.rings.iter().find_map(|r| winds(m, &m.flatten(arcs, r)));
    for (axis, n) in normals.into_iter().enumerate() {
        if wound.is_some_and(|(k, _)| k != axis) {
            continue;
        }
        let h = args.iter().map(|x| (0..3).map(|k| n[k] * x[k] * size[k]).sum::<f64>());
        let (lo, hi) = h.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
        if hi - lo > 1e-6 {
            levels.extend((1..24).map(|i| i as f64 / 24. + 0.0037).map(|f| (axis, n, lo + f * (hi - lo), f)));
        }
    }
    // About a pinch the sheet's normal turns half round. It is parted
    // through the pinch itself.
    if folded {
        let worst = (0..args.len()).min_by(|&i, &j| rates[i].total_cmp(&rates[j])).unwrap();
        say!("{name} pinched {:.1e} at {:.4?} {:.5?}", rates[worst], flat[worst].world, args[worst]);
        if std::env::var("RATES").is_ok_and(|d| d.parse() == Ok(depth)) {
            for i in 0..args.len() {
                say!("rate {i} {:.2e} use {} arc {} {:.4?} {:.5?} normal {:.3?}", rates[i], flat[i].used, piece.rings[0].get(flat[i].used).map_or(0, |u| u.arc), flat[i].world, args[i], flat[i].normal);
            }
        }
        for (axis, n) in normals.into_iter().enumerate() {
            if wound.is_none_or(|(k, _)| k == axis) {
                let c = (0..3).map(|k| n[k] * args[worst][k] * size[k]).sum();
                levels.push((axis, n, c, 0.5));
                // Or a small neighbourhood of it is cut off.
                let l = args.iter().map(|x| ((0..3).map(|k| n[k] * x[k] * size[k]).sum::<f64>() - c).abs()).fold(0., f64::max);
                for f in [0.01, 0.03, 0.1, 0.2] {
                    levels.extend([(axis, n, c + f * l, 0.5), (axis, n, c - f * l, 0.5)]);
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
                        if let Some(n) = normalised(sub(a, b)) {
                            levels.push((normals.len(), n, dot(n, x[0]), 0.5));
                        }
                    }
                }
            }
        }
    }
    for (axis, way, c, f) in levels {
        let n = way;
        let h: Vec<f64> = args.iter().map(|x| (0..3).map(|k| n[k] * x[k] * size[k]).sum()).collect();
        {
            let pick = |up: bool| -> Vec<V> {
                let all: Vec<V> = h.iter().zip(&grads).filter(|(h, _)| (**h > c) == up).map(|x| *x.1).collect();
                let k = all.len().div_ceil(160).max(1);
                all.into_iter().step_by(k).collect()
            };
            let (a, b) = (pick(false), pick(true));
            if a.len().min(b.len()) < 3 {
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
            if folded {
                // Parted from the rest, and seen along one direction.
                let mut bad = 0.;
                let mut seen: f64 = 0.4;
                for up in [false, true] {
                    let side = || (0..h.len()).filter(|&i| (h[i] > c) == up);
                    let n = side().count() as f64;
                    let k = side().filter(|&i| bent[i]).count() as f64;
                    bad += 2. * k * (n - k) / n;
                    if k > 0. {
                        let w: Vec<V> = side().filter(|&i| rates[i] > PINCH).filter_map(|i| normalised(flat[i].normal)).step_by((n as usize / 160).max(1)).collect();
                        seen = seen.min(chart::margin(&w));
                    }
                }
                let n = h.len() as f64;
                let gain = 1. - bad / (2. * all * (n - all) / n).max(1e-9);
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
                order.push((score, axis, way, c, f));
                continue;
            }
            order.push((10. * apart as f64 + x.min(y) + 0.1 * x.max(y) + 0.1 * f.min(1. - f), axis, n, c, f));
        }
    }
    order.sort_by(|a, b| b.0.total_cmp(&a.0));
    let base = arcs.cuts.len();
    let mut found = None;
    // A cut beside a trim leaves a sliver. That is the last resort.
    let widths = if folded { vec![5e-3] } else { vec![3e-3, 1e-4] };
    // A pleat runs on inside, where no trim tells how far. The cut has to
    // clear it, so the cuts themselves are read.
    let pleated = |f: &[At]| {
        let a: Vec<V> = f.iter().map(|a| a.args).collect();
        leasts(m, size, f, &a).iter().any(|r| *r < 1e-3)
    };
    let over: Vec<usize> = (1..flat.len()).filter(|&i| rates[i - 1] <= 2. * PINCH && rates[i] <= 2. * PINCH).collect();
    let pleat = folded
        && matches!(piece.generator, Generator::Face(_))
        && over.windows(2).any(|w| w[1] > w[0] + 1 && distance(flat[w[0]].world, flat[w[1]].world) < 0.01);
    let mut clear: Option<(f64, _, _)> = None;
    let most = if pleat { 200 } else { 40 };
    for (&(score, axis, n, c, f), least) in widths.iter().flat_map(|w| order.iter().take(most).map(move |o| (o, *w))) {
        arcs.cuts.truncate(base);
        let Some(rings) = piece.divide(m, arcs, size, n, c) else { continue };
        if !pairs.is_empty() && rings.iter().map(|r| doubled(std::slice::from_ref(r)).len()).sum::<usize>() >= pairs.len() {
            continue;
        }
        let parts = if m.plane().is_some() {
            nested(m, arcs, rings)
        } else {
            let holes: Vec<bool> = rings.iter().map(|r| winding(m, &m.flatten(arcs, r)) < 0.).collect();
            let Some(parts) = group(m, arcs, rings, &holes) else { continue };
            parts
        };
        if parts.len() < 2 || parts.iter().any(|p| thin(m, arcs, size, p, least)) {
            continue;
        }
        if pleat {
            let round = |p: &Piece| {
                let f: Vec<At> = p.rings.iter().flat_map(|r| m.flatten(arcs, r)).collect();
                (0..f.len()).map(|i| distance(f[i].world, f[(i + 1) % f.len()].world)).sum::<f64>()
            };
            let own: Vec<f64> = parts.iter().filter(|p| p.rings.iter().any(|r| pleated(&m.flatten(arcs, r)))).map(round).collect();
            let cost = 1e3 * own.len().saturating_sub(1) as f64 + own.iter().fold(0., |a: f64, b| a.max(*b));
            if clear.as_ref().is_none_or(|c| cost < c.0) {
                clear = Some((cost, (score, axis, f, parts), arcs.cuts[base..].to_vec()));
            }
            continue;
        }
        found = Some((score, axis, f, parts));
        break;
    }
    if let Some((cost, x, cuts)) = clear {
        say!("{name} clear of its pleat at {cost:.3}");
        arcs.cuts.truncate(base);
        arcs.cuts.extend(cuts);
        found = Some(x);
    }
    let Some((score, axis, f, parts)) = found else {
        arcs.cuts.truncate(base);
        return Err(format!("{name}: no level divides the region"));
    };
    let sizes: Vec<usize> = parts.iter().map(|p| p.rings.iter().map(|r| m.flatten(arcs, r).len()).sum()).collect();
    say!("{name} divided across {axis} at {f:.2} into {sizes:?} score {score:.3} depth {depth}");
    let mut out = vec![];
    for p in parts {
        out.extend(solve(m, arcs, p, tol, depth - 1)?);
    }
    Ok(out)
}
