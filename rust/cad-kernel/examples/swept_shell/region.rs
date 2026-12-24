//! Fit one trimmed region of a moving surface in a fixed chart.
use super::spline::*;
use super::tensor::{self, Data, Fit};
use std::collections::VecDeque;
type V = [f64; 3];

macro_rules! say {
    ($($x:tt)*) => { if std::env::var_os("SHELL_DEBUG").is_some() { eprintln!($($x)*) } };
}

/// A surface over a plane chart. Its state is what an implicit equation
/// leaves to be found: the eliminated coordinate of a linear chart, or all
/// three scaled source coordinates of a world view.
pub trait Map: Sync {
    /// World point, state and its two partials, continued from a nearby
    /// state.
    fn at(&self, ab: [f64; 2], seed: V) -> Option<(V, V, [V; 2])>;
}

#[derive(Clone, Copy, Debug)]
pub struct Station {
    pub ab: [f64; 2],
    pub r: V,
    pub world: V,
}

#[derive(Clone, Copy)]
struct Node {
    world: V,
    r: V,
    slope: [V; 2],
}

pub struct Region<'a> {
    pub map: &'a dyn Map,
    /// Closed polygons, in either direction (even-odd).
    pub loops: Vec<Vec<Station>>,
    pub creases: [Vec<f64>; 2],
}

struct Grid {
    xs: [Vec<f64>; 2],
    nodes: Vec<Option<Node>>,
    inside: Vec<bool>,
}

fn dist(a: V, b: V) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

impl Region<'_> {
    /// The box of the loops, with what a trim bulges past its stations:
    /// the vertex of the parabola through each three of them.
    pub fn domain(&self) -> [[f64; 2]; 2] {
        let mut d = [[f64::MAX, f64::MIN]; 2];
        for s in self.loops.iter().flatten() {
            for k in 0..2 {
                d[k][0] = d[k][0].min(s.ab[k]);
                d[k][1] = d[k][1].max(s.ab[k]);
            }
        }
        let mut wide = d;
        for lp in &self.loops {
            let n = lp.len();
            for i in 0..n {
                let [p, q, r] = [lp[i].ab, lp[(i + 1) % n].ab, lp[(i + 2) % n].ab];
                let chord = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
                let (h, l) = (chord(p, q), chord(q, r));
                if h.min(l) < 1e-9 {
                    continue;
                }
                for k in 0..2 {
                    let (a, b) = ((q[k] - p[k]) / h, (r[k] - q[k]) / l);
                    // Only a turn, not a corner, has its vertex near.
                    if a * b >= 0. {
                        continue;
                    }
                    let bend = (b - a) / (h + l);
                    let slope = (a * l + b * h) / (h + l);
                    let y = q[k] - slope * slope / (4. * bend);
                    wide[k][0] = wide[k][0].min(y);
                    wide[k][1] = wide[k][1].max(y);
                }
            }
        }
        for k in 0..2 {
            let most = 0.01 * (d[k][1] - d[k][0]);
            for (i, way) in [(0, -1.), (1, 1.)] {
                let past = way * (wide[k][i] - d[k][i]);
                let edge = self.creases[k].iter().any(|c| (0. ..=2. * past).contains(&(way * (c - d[k][i]))));
                if past > 0. && !edge {
                    d[k][i] += way * past.min(most);
                }
            }
        }
        d
    }
    /// Even-odd intervals of the line where coordinate k equals c.
    fn scan(&self, k: usize, c: f64) -> Vec<f64> {
        let mut cuts = vec![];
        for lp in &self.loops {
            for (i, q) in lp.iter().enumerate() {
                let p = &lp[(i + lp.len() - 1) % lp.len()];
                let (x, y) = (p.ab[k] - c, q.ab[k] - c);
                if (x > 0.) != (y > 0.) {
                    cuts.push(p.ab[1 - k] + (q.ab[1 - k] - p.ab[1 - k]) * x / (x - y));
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts
    }
    fn walk(&self, from: [f64; 2], node: Node, to: [f64; 2]) -> Option<Node> {
        // Continue the same root. A poor prediction shortens the step.
        let mut parts = 1;
        'retry: while parts <= 64 {
            let mut p = from;
            let mut n = node;
            for i in 1..=parts {
                let f = i as f64 / parts as f64;
                let q = [0, 1].map(|k| from[k] + (to[k] - from[k]) * f);
                let step = [q[0] - p[0], q[1] - p[1]];
                let along = |s: [V; 2]| -> V { std::array::from_fn(|k| s[0][k] * step[0] + s[1][k] * step[1]) };
                let change = along(n.slope);
                let Some((world, r, slope)) = self.map.at(q, std::array::from_fn(|k| n.r[k] + change[k])) else {
                    parts *= 4;
                    continue 'retry;
                };
                let next = along(slope);
                let miss = dist(r, std::array::from_fn(|k| n.r[k] + 0.5 * (change[k] + next[k])));
                let length = step[0].hypot(step[1]);
                if miss > 0.25 * length && parts < 64 {
                    parts *= 4;
                    continue 'retry;
                }
                n = Node { world, r, slope };
                p = q;
            }
            return Some(n);
        }
        None
    }

    fn fill(&self, xs: [Vec<f64>; 2], old: Option<&Grid>) -> Option<Grid> {
        let [na, nb] = [xs[0].len(), xs[1].len()];
        let mut inside = vec![false; na * nb];
        for (i, &a) in xs[0].iter().enumerate() {
            for w in self.scan(0, a).chunks_exact(2) {
                let l = xs[1].partition_point(|&b| b < w[0]);
                let r = xs[1].partition_point(|&b| b <= w[1]);
                if l < r {
                    inside[i * nb + l..i * nb + r].fill(true);
                }
            }
        }
        let mut wanted = inside.clone();
        for i in 0..na {
            for j in 0..nb {
                if inside[i * nb + j] {
                    for x in i.saturating_sub(1)..(i + 2).min(na) {
                        for y in j.saturating_sub(1)..(j + 2).min(nb) {
                            wanted[x * nb + y] = true;
                        }
                    }
                }
            }
        }
        let mut nodes: Vec<Option<Node>> = vec![None; na * nb];
        if let Some(old) = old {
            let find = |k: usize| -> Vec<Option<usize>> {
                xs[k].iter().map(|x| old.xs[k].binary_search_by(|y| y.total_cmp(x)).ok()).collect()
            };
            let (ia, ib) = (find(0), find(1));
            for (i, a) in ia.iter().enumerate() {
                for (j, b) in ib.iter().enumerate() {
                    if let (Some(a), Some(b)) = (a, b) {
                        nodes[i * nb + j] = old.nodes[a * old.xs[1].len() + b];
                    }
                }
            }
        }
        let mut queue: VecDeque<usize> = VecDeque::new();
        for (i, n) in nodes.iter().enumerate() {
            if n.is_some() {
                queue.push_back(i);
            }
        }
        let cell = |k: usize, x: f64| xs[k].partition_point(|&y| y <= x).clamp(1, xs[k].len() - 1) - 1;
        // Start at the traced boundary, nearest corner first.
        let mut starts = vec![];
        for s in self.loops.iter().flatten() {
            let (i, j) = (cell(0, s.ab[0]), cell(1, s.ab[1]));
            for (x, y) in [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)] {
                let id = x * nb + y;
                wanted[id] = true;
                if nodes[id].is_none() {
                    starts.push(((xs[0][x] - s.ab[0]).hypot(xs[1][y] - s.ab[1]), id, *s));
                }
            }
        }
        starts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut tries = vec![0u8; na * nb];
        for (_, id, s) in starts {
            if nodes[id].is_some() || tries[id] >= 2 {
                continue;
            }
            tries[id] += 1;
            let Some((world, r, slope)) = self.map.at(s.ab, s.r) else { continue };
            if dist(r, s.r) > 1e-3 {
                continue;
            }
            nodes[id] = self.walk(s.ab, Node { world, r, slope }, [xs[0][id / nb], xs[1][id % nb]]);
            if nodes[id].is_some() {
                queue.push_back(id);
            }
        }
        while let Some(id) = queue.pop_front() {
            let (i, j) = (id / nb, id % nb);
            let from = nodes[id].unwrap();
            let mut visit = |x: usize, y: usize| {
                let k = x * nb + y;
                if wanted[k] && nodes[k].is_none() && tries[k] < 6 {
                    tries[k] += 1;
                    nodes[k] = self.walk([xs[0][i], xs[1][j]], from, [xs[0][x], xs[1][y]]);
                    if nodes[k].is_some() {
                        queue.push_back(k);
                    }
                }
            };
            if i > 0 {
                visit(i - 1, j)
            }
            if j > 0 {
                visit(i, j - 1)
            }
            if i + 1 < na {
                visit(i + 1, j)
            }
            if j + 1 < nb {
                visit(i, j + 1)
            }
        }
        // A hole inside the trim is a fold of this projection.
        if (0..na * nb).any(|k| inside[k] && nodes[k].is_none()) {
            return None;
        }
        for k in 0..na * nb {
            if !wanted[k] {
                nodes[k] = None;
            }
        }
        Some(Grid { xs, nodes, inside })
    }

    fn grid(&self, count: usize) -> Option<Grid> {
        let d = self.domain();
        let xs = [0, 1].map(|k| {
            let [lo, hi] = d[k];
            let mut at = vec![lo];
            at.extend(self.creases[k].iter().copied().filter(|&c| c > lo && c < hi));
            at.push(hi);
            let mut x = vec![];
            for w in at.windows(2) {
                let m = ((w[1] - w[0]) / (hi - lo) * count as f64).ceil().max(3.) as usize;
                x.extend((0..m).map(|i| w[0] + (w[1] - w[0]) * i as f64 / m as f64));
            }
            x.push(hi);
            x
        });
        self.fill(xs, None)
    }

    fn insert(&self, grid: &Grid, add: [&[[f64; 2]]; 2]) -> Option<Grid> {
        let mut changed = false;
        let xs = [0, 1].map(|k| {
            let x = &grid.xs[k];
            let least = (x[x.len() - 1] - x[0]) * 1e-5;
            let mut out = vec![x[0]];
            for w in x.windows(2) {
                if w[1] - w[0] > least && add[k].iter().any(|s| s[0] < w[1] && s[1] > w[0]) {
                    out.push(0.5 * (w[0] + w[1]));
                    changed = true;
                }
                out.push(w[1]);
            }
            out
        });
        if !changed {
            return None;
        }
        self.fill(xs, Some(grid))
    }

    fn knots(&self, grid: &mut Grid, degrees: &[usize], tol: f64, limit: usize) -> Option<[(usize, Vec<f64>); 2]> {
        let d = self.domain();
        for _ in 0..9 {
            let [na, nb] = [grid.xs[0].len(), grid.xs[1].len()];
            let mut chosen: [Option<(usize, Vec<f64>)>; 2] = [None, None];
            let mut sparse: [Option<Vec<[f64; 2]>>; 2] = [None, None];
            for k in 0..2 {
                let at = |f: usize, i: usize| {
                    let id = if k == 0 { i * nb + f } else { f * nb + i };
                    grid.nodes[id].map(|n| n.world)
                };
                let f = Fibres { xs: &grid.xs[k], count: if k == 0 { nb } else { na }, at: &at };
                for &p in degrees {
                    let size = |b: &[f64]| {
                        let c = b[1..b.len() - 1].iter().filter(|x| self.creases[k].contains(x)).count();
                        b.len() - 1 + p + c * (p - 1)
                    };
                    match place(&f, p, &self.creases[k], d[k], tol, limit) {
                        Some(Knots::Fit(b)) => {
                            if chosen[k].as_ref().is_none_or(|(q, c)| {
                                let old = c.len() - 1 + q + c[1..c.len() - 1].iter().filter(|x| self.creases[k].contains(x)).count() * (q - 1);
                                size(&b) < old
                            }) {
                                chosen[k] = Some((p, b))
                            }
                        }
                        Some(Knots::Sparse(s)) => {
                            sparse[k].get_or_insert(s);
                        }
                        None => {}
                    }
                }
            }
            // More samples only where no degree has a supported fit.
            let need = [0, 1].map(|k| if chosen[k].is_none() { sparse[k].clone().unwrap_or_default() } else { vec![] });
            if need.iter().all(|n| n.is_empty()) {
                return Some([chosen[0].take()?, chosen[1].take()?]);
            }
            if na.max(nb) > 4 * limit {
                return None;
            }
            *grid = self.insert(grid, [&need[0], &need[1]])?;
        }
        None
    }

    /// Controls of a coarse fit, to rank charts by what they need.
    #[allow(dead_code)]
    pub fn trial(&self, tol: f64, cap: usize) -> Option<usize> {
        // The fibres of either way alone tell the knots that way.
        if let Some([(p, a), (q, b)]) = self.grid(16).and_then(|mut g| self.knots(&mut g, &[3, 5], 0.5 * tol, (cap / 4).min(60))) {
            let n = [(p, a, 0), (q, b, 1)].map(|(p, a, k)| Basis::new(p, &a, &self.creases[k]).len());
            return (n[0] * n[1] <= cap).then_some(n[0] * n[1]);
        }
        if cap < 240 {
            return None;
        }
        self.fit(tol, cap).map(|(f, _)| f.active.iter().filter(|x| **x).count())
    }

    /// Sample lines for a net: at least 'per' per span, and more lines
    /// than controls. Old lines are kept where they still serve.
    fn lines(&self, breaks: &[f64], degree: usize, creases: &[f64]) -> Vec<f64> {
        let spans = breaks.len() - 1;
        let c = breaks[1..spans].iter().filter(|x| creases.contains(x)).count();
        let controls = spans + degree + c * (degree - 1);
        let per = (2 * controls + 4).div_ceil(spans).max(3);
        let mut x: Vec<f64> = breaks
            .windows(2)
            .flat_map(|w| (0..per).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / per as f64))
            .collect();
        x.push(breaks[spans]);
        x
    }

    pub fn fit(&self, tol: f64, cap: usize) -> Option<(Fit, f64)> {
        let mut grid = self.grid(16)?;
        let mut points: Vec<([f64; 2], V)> = self.loops.iter().flatten().map(|s| (s.ab, s.world)).collect();
        let d = self.domain();
        // No more spans one way than leave room for four controls the other.
        let most = (cap / 4).min(60);
        let (degrees, mut breaks) = match self.knots(&mut grid, &[3, 5], 0.5 * tol, most) {
            Some([(p, a), (q, b)]) => ([p, q], [a, b]),
            None if most < 60 => return None,
            None => ([3, 3], [0, 1].map(|k| {
                let mut x = vec![d[k][0]];
                x.extend(self.creases[k].iter().copied().filter(|&c| c > d[k][0] && c < d[k][1]));
                x.push(d[k][1]);
                x
            })),
        };
        for round in 0..24 {
            let xs = [0, 1].map(|k| self.lines(&breaks[k], degrees[k], &self.creases[k]));
            let bases = [0, 1].map(|k| Basis::new(degrees[k], &breaks[k], &self.creases[k]));
            if bases[0].len() * bases[1].len() > cap {
                say!("  net too large {}x{} {:.2?}", bases[0].len(), bases[1].len(), breaks);
                return None;
            }
            grid = self.fill(xs, Some(&grid))?;
            let values: Vec<_> = grid.nodes.iter().map(|n| n.map(|n| n.world)).collect();
            let data = Data { xs: [&grid.xs[0], &grid.xs[1]], grid: &values, scattered: &points, weight: 1. };
            let fit = tensor::fit(bases, &data);
            let nb = grid.xs[1].len();
            let na = grid.xs[0].len();
            // Per knot span, the variation of the residual either way.
            let span = |k: usize, x: f64| breaks[k][1..breaks[k].len() - 1].partition_point(|&b| b <= x);
            let cells = breaks[1].len() - 1;
            let mut cell: Vec<(f64, [f64; 2])> = vec![(0., [0.; 2]); (breaks[0].len() - 1) * cells];
            let mut res: Vec<Option<V>> = vec![None; na * nb];
            for (i, n) in grid.nodes.iter().enumerate() {
                if let Some(n) = n {
                    let p = fit.eval([grid.xs[0][i / nb], grid.xs[1][i % nb]]);
                    res[i] = Some([p[0] - n.world[0], p[1] - n.world[1], p[2] - n.world[2]]);
                }
            }
            let mut on_grid: f64 = 0.;
            for i in 0..na {
                for j in 0..nb {
                    let Some(r) = res[i * nb + j] else { continue };
                    let c = &mut cell[span(0, grid.xs[0][i]) * cells + span(1, grid.xs[1][j])];
                    if grid.inside[i * nb + j] {
                        c.0 = c.0.max(dist(r, [0.; 3]));
                        on_grid = on_grid.max(c.0);
                    }
                    if i + 1 < na {
                        if let Some(q) = res[(i + 1) * nb + j] {
                            c.1[0] = c.1[0].max(dist(r, q));
                        }
                    }
                    if j + 1 < nb {
                        if let Some(q) = res[i * nb + j + 1] {
                            c.1[1] = c.1[1].max(dist(r, q));
                        }
                    }
                }
            }
            if std::env::var("LOOK").is_ok_and(|v| v.parse() == Ok(self.loops.iter().map(|l| l.len()).sum::<usize>())) && round == 3 {
                for l in &self.loops { for p in l { println!("loop {:.5} {:.5} {:.4?}", p.ab[0], p.ab[1], p.r); } }
                for (i, r) in res.iter().enumerate() {
                    if let Some(r) = r {
                        println!("node {:.5} {:.5} {} {:.2e} {:.4?}", grid.xs[0][i / nb], grid.xs[1][i % nb], grid.inside[i], dist(*r, [0.; 3]), grid.nodes[i].unwrap().r);
                    }
                }
            }
            let mut on_trim: f64 = 0.;
            let firmly = |x: [f64; 2], e: f64| if e * tensor::FIRMEST > tol { e * tensor::firm(fit.tangents(x)) } else { e };
            for (x, p) in &points {
                let e = firmly(*x, dist(fit.eval(*x), *p));
                on_trim = on_trim.max(e);
                let c = &mut cell[span(0, x[0]) * cells + span(1, x[1])];
                c.0 = c.0.max(e);
            }
            let mut worst = on_grid.max(on_trim);
            let mut between: f64 = 0.;
            if worst <= tol {
                // Independent positions, on the scan lines between samples.
                for k in 0..2 {
                    let other = &grid.xs[1 - k];
                    for w in grid.xs[k].windows(2) {
                        let c = 0.5 * (w[0] + w[1]);
                        for s in self.scan(k, c).chunks_exact(2) {
                            let mut at = vec![0.5 * (s[0] + s[1])];
                            at.extend(other.windows(2).map(|w| 0.5 * (w[0] + w[1])).filter(|x| *x > s[0] && *x < s[1]));
                            for y in at {
                                let x = if k == 0 { [c, y] } else { [y, c] };
                                let Some(p) = self.probe(&grid, x) else {
                                    say!("  probe lost at {x:?}");
                                    return None;
                                };
                                let e = dist(p, fit.eval(x));
                                between = between.max(e);
                                if e > tol {
                                    let c = &mut cell[span(0, x[0]) * cells + span(1, x[1])];
                                    c.0 = c.0.max(e);
                                    points.push((x, p));
                                }
                            }
                        }
                    }
                }
                // And along the trim, between its stations.
                for lp in &self.loops {
                    let n = lp.len();
                    for i in 0..n {
                        let at = |j: usize| lp[(i + j + n - 1) % n].ab;
                        let [a, b, c, e] = [at(0), at(1), at(2), at(3)];
                        if (c[0] - b[0]).hypot(c[1] - b[1]) < 1e-3 {
                            continue;
                        }
                        let x = [0, 1].map(|k| (9. * (b[k] + c[k]) - a[k] - e[k]) / 16.);
                        let x = [0, 1].map(|k| x[k].clamp(d[k][0], d[k][1]));
                        let s = &lp[i];
                        let Some(p) = self.map.at(s.ab, s.r).and_then(|(world, r, slope)| self.walk(s.ab, Node { world, r, slope }, x)) else { continue };
                        let miss = firmly(x, dist(p.world, fit.eval(x)));
                        between = between.max(miss);
                        if miss > tol {
                            let c = &mut cell[span(0, x[0]) * cells + span(1, x[1])];
                            c.0 = c.0.max(miss);
                            points.push((x, p.world));
                        }
                    }
                }
                worst = worst.max(between);
            }
            say!(
                "  round {round} grid {na}x{nb} net {}x{} deg {}x{} grid {on_grid:.2e} trim {on_trim:.2e} between {between:.2e}",
                fit.bases[0].len(), fit.bases[1].len(), degrees[0], degrees[1]
            );
            if worst <= tol {
                return Some((fit, worst));
            }
            // Split a bad cell only across the direction whose own fibres
            // miss. Where neither misses, follow the residual.
            let own = [0, 1].map(|k| {
                let at = |f: usize, i: usize| {
                    let id = if k == 0 { i * nb + f } else { f * nb + i };
                    grid.nodes[id].map(|n| n.world)
                };
                let f = Fibres { xs: &grid.xs[k], count: if k == 0 { nb } else { na }, at: &at };
                residuals(&f, &fit.bases[k], &breaks[k]).0
            });
            let mut split = [vec![false; breaks[0].len() - 1], vec![false; cells]];
            for (i, (e, [va, vb])) in cell.iter().enumerate() {
                if *e > tol {
                    let (a, b) = (i / cells, i % cells);
                    let (x, y) = (own[0][a], own[1][b]);
                    let small = x.max(y) < 0.2 * tol;
                    if if small { *va >= 0.4 * vb } else { x >= 0.2 * y } {
                        split[0][a] = true;
                    }
                    if if small { *vb >= 0.4 * va } else { y >= 0.2 * x } {
                        split[1][b] = true;
                    }
                }
            }
            for k in 0..2 {
                let old = std::mem::take(&mut breaks[k]);
                for (s, w) in old.windows(2).enumerate() {
                    breaks[k].push(w[0]);
                    if split[k][s] {
                        breaks[k].push(0.5 * (w[0] + w[1]));
                    }
                }
                breaks[k].push(old[old.len() - 1]);
            }
        }
        None
    }

    fn probe(&self, grid: &Grid, x: [f64; 2]) -> Option<V> {
        let nb = grid.xs[1].len();
        let [i, j] = [0, 1].map(|k| grid.xs[k].partition_point(|&y| y <= x[k]).clamp(1, grid.xs[k].len() - 1) - 1);
        for (a, b) in [(i, j), (i + 1, j + 1), (i + 1, j), (i, j + 1)] {
            if let Some(n) = grid.nodes[a * nb + b] {
                if let Some(n) = self.walk([grid.xs[0][a], grid.xs[1][b]], n, x) {
                    return Some(n.world);
                }
            }
        }
        let s = self.loops.iter().flatten().min_by(|p, q| {
            let d = |s: &Station| (s.ab[0] - x[0]).hypot(s.ab[1] - x[1]);
            d(p).total_cmp(&d(q))
        })?;
        let (world, r, slope) = self.map.at(s.ab, s.r)?;
        self.walk(s.ab, Node { world, r, slope }, x).map(|n| n.world)
    }
}
