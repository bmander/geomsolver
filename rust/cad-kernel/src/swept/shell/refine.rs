//! Stations of a trim arc dense enough for one interpolating curve.
//!
//! A new station starts on the cubic through its neighbours and is
//! brought back to both generators by the least change that meets both
//! constraints and the common point. On a tangential seam the normals
//! coincide and the least change is still unique.
use super::piece::Material;
use super::source::Source;
use crate::{
    geom::Surface,
    swept::degree::{Seam, SeamKind},
    util::{
        linalg::{min_norm_solve, Mat},
        space::*,
    },
    V,
};

struct Arc<'a> {
    sides: [Material<'a>; 2],
    size: [V; 2],
    /// A cut runs inside one generator, held to its own constraint.
    cut: bool,
    /// A cap and the contact of the same face share their arguments, and
    /// their common tangent leaves the joint system one rank short. This
    /// is the contact's side. So do the end and the beginning of a sheet that
    /// goes round, but for their times.
    rim: Option<usize>,
    /// The distance that counts as met.
    close: f64,
    /// A smooth join lies on the end of one source surface: its side, the
    /// coordinate and its value there. Nothing else places it sideways.
    end: Option<(usize, usize, f64)>,
    /// A face's contact with its own edge: the side of the face.
    own: Option<usize>,
    /// How far apart its two sides are where it was traced.
    held: f64,
}

impl Arc<'_> {
    /// 'tensor::firm' for a sheet read by its generator's own arguments.
    fn firm(&self, s: usize, x: V) -> f64 {
        let Some((_, t, _, grad)) = self.sides[s].jet(x) else { return 1. };
        let Some(n) = normalised([0, 1, 2].map(|k| grad[k] / self.size[s][k])) else { return 1. };
        let least = (0..3).min_by(|&a, &b| n[a].abs().total_cmp(&n[b].abs())).unwrap();
        let mut e = [0.; 3];
        e[least] = 1.;
        let Some(p) = normalised(cross(n, e)) else { return 1. };
        let image = |e: V| (0..3).fold([0.; 3], |v, k| add(v, scale(t[k], e[k] / self.size[s][k])));
        super::tensor::firm([image(p), image(cross(n, p))])
    }
    /// Whether a new station of a crossing keeps the two visits of a traced
    /// one apart. A generator crosses itself with the visits either way
    /// round, which are close beside a pinch. Two that share a vertex of the
    /// tool also meet all along that vertex's path, at one time.
    fn keeps_visits(&self, a: &Seam, b: &Seam) -> bool {
        use crate::swept::degree::Generator::{Edge, Face};
        let moves = a.sides.iter().all(|h| matches!(h.generator, Edge(_) | Face(_)));
        if self.cut || a.kind != SeamKind::Crossing || !moves {
            return true;
        }
        if a.sides[0].generator != a.sides[1].generator {
            let apart = |z: &Seam| z.sides[0].args[2] - z.sides[1].args[2];
            let (a, b) = (apart(a), apart(b));
            return a.abs() < 1e-9 || a.signum() * b > 0.02 * a.abs();
        }
        let (a, b) = (self.apart(a), self.apart(b));
        // At the pinch itself they are one. Anywhere else a sheet meets
        // itself in every point, and that says nothing.
        norm(a) < 1e-9 || dot(a, b) > 0.02 * dot(a, a)
    }
    /// How far apart the two visits of a sheet that crosses itself are.
    fn apart(&self, z: &Seam) -> V {
        [0, 1, 2].map(|k| (z.sides[0].args[k] - z.sides[1].args[k]) * self.size[0][k])
    }
    /// Which of two stations is not the pinch, where the other one is.
    fn pinch(&self, ends: [&Seam; 2]) -> Option<usize> {
        let a = ends[0];
        if self.cut || a.kind != SeamKind::Crossing || a.sides[0].generator != a.sides[1].generator {
            return None;
        }
        match ends.map(|q| norm(self.apart(q)) < 1e-9) {
            [true, false] => Some(1),
            [false, true] => Some(0),
            _ => None,
        }
    }
    /// Part the visits of a new station, a part `f` of the way from `a` to
    /// `b`, where one of these is the pinch the visits run together in: they
    /// do so as the root of what is left.
    fn part(&self, z: &mut Seam, ends: [&Seam; 2], f: f64) {
        let Some(k) = self.pinch(ends) else { return };
        let (far, left) = (ends[k], if k == 1 { f } else { 1. - f });
        let [p, q] = z.sides.map(|h| h.args);
        let d = scale(sub(far.sides[0].args, far.sides[1].args), 0.5 * left.sqrt());
        let mid = scale(add(p, q), 0.5);
        z.sides[0].args = add(mid, d);
        z.sides[1].args = sub(mid, d);
    }
    /// A contact on the edge of its own face. The edge's sheet and the
    /// face's are tangent there, so meeting in one point leaves it loose
    /// sideways by the root of what the edge is off its face. The same
    /// time on both sides holds it.
    fn contact(&self, z: &mut Seam, s: usize, from: V, along: V) -> Option<f64> {
        let e = 1 - s;
        let size = [self.size[e][0], self.size[s][0], self.size[s][1], self.size[e][2]];
        z.sides[s].args[2] = z.sides[e].args[2];
        for _ in 0..12 {
            let ([p, q], [d, f], g, grad) = {
                let (a, b) = (self.sides[e].jet(z.sides[e].args)?, self.sides[s].jet(z.sides[s].args)?);
                ([a.0, b.0], [a.1, b.1], b.2, b.3)
            };
            let l = norm([0, 1, 2].map(|k| grad[k] / size[k + 1])).max(1e-12);
            let mut rows = Vec::with_capacity(20);
            for k in 0..3 {
                rows.extend([d[0][k] / size[0], -f[0][k] / size[1], -f[1][k] / size[2], (d[2][k] - f[2][k]) / size[3]]);
            }
            rows.extend([0., grad[0] / size[1] / l, grad[1] / size[2] / l, grad[2] / size[3] / l]);
            rows.extend([dot(along, d[0]) / size[0], 0., 0., dot(along, d[2]) / size[3]]);
            let w = sub(p, q);
            let r = [w[0], w[1], w[2], g / l, dot(along, sub(p, from))];
            let (x, rank) = min_norm_solve(&Mat::from_vec(5, 4, rows), &r, 1e-12);
            if rank != 4 || !x.iter().all(|x| x.is_finite()) {
                return None;
            }
            z.point = scale(add(p, q), 0.5);
            z.sides.iter_mut().for_each(|h| h.point = z.point);
            if x.iter().all(|x| x.abs() < 1e-10) {
                return Some((norm(w) - self.held).max(0.));
            }
            z.sides[e].args[0] -= x[0] / size[0];
            z.sides[s].args[0] -= x[1] / size[1];
            z.sides[s].args[1] -= x[2] / size[2];
            z.sides[e].args[2] -= x[3] / size[3];
            z.sides[s].args[2] = z.sides[e].args[2];
        }
        None
    }
    /// Rows of the six equations in the six scaled unknowns: the common
    /// point, both constraints and the position along the arc.
    fn correct(&self, z: &mut Seam) -> Option<f64> {
        let along = z.tangent;
        let from = z.point;
        if self.cut {
            for _ in 0..12 {
                let x = z.sides[0].args;
                let (point, _, g, grad) = self.sides[0].jet(x)?;
                let grad = [0, 1, 2].map(|k| grad[k] / self.size[0][k]);
                let step = g / dot(grad, grad);
                if !(step * norm(grad)).is_finite() {
                    return None;
                }
                for s in 0..2 {
                    z.sides[s].args = [0, 1, 2].map(|k| x[k] - step * grad[k] / self.size[0][k]);
                    z.sides[s].point = point;
                }
                z.point = point;
                if (step * norm(grad)).abs() < 1e-9 {
                    return Some(0.);
                }
            }
            return None;
        }
        if let Some((s, k, c)) = self.end {
            let mut x = z.sides[s].args;
            x[k] = c;
            for _ in 0..12 {
                let (point, d, ..) = self.sides[s].jet(x)?;
                let step = dot(along, sub(point, from)) / dot(along, d[1 - k]);
                if !step.is_finite() {
                    return None;
                }
                x[1 - k] -= step;
                if step.abs() * norm(d[1 - k]) < 1e-10 {
                    break;
                }
            }
            let (point, ..) = self.sides[s].jet(x)?;
            let mut y = z.sides[1 - s].args;
            let mut gap = f64::MAX;
            for _ in 0..12 {
                let (q, d, ..) = self.sides[1 - s].jet(y)?;
                let w = sub(point, q);
                gap = norm(w);
                let (aa, ab, bb) = (dot(d[0], d[0]), dot(d[0], d[1]), dot(d[1], d[1]));
                let (a, b) = (dot(w, d[0]), dot(w, d[1]));
                let det = aa * bb - ab * ab;
                let step = [(a * bb - b * ab) / det, (b * aa - a * ab) / det];
                if !step.iter().all(|s| s.is_finite()) {
                    return None;
                }
                y = [y[0] + step[0], y[1] + step[1], y[2]];
                if norm(add(scale(d[0], step[0]), scale(d[1], step[1]))) < 1e-10 {
                    break;
                }
            }
            z.sides[s].args = x;
            z.sides[1 - s].args = y;
            z.point = point;
            z.sides.iter_mut().for_each(|h| h.point = point);
            return Some(gap);
        }
        if let Some(s) = self.own {
            return self.contact(z, s, from, along);
        }
        if let Some(s) = self.rim {
            let own = z.sides[1 - s].args;
            let mut x = own;
            for _ in 0..12 {
                let (point, d, g, grad) = self.sides[s].jet(x)?;
                let h = dot(along, sub(point, from));
                let (a, b) = (dot(along, d[0]), dot(along, d[1]));
                let det = grad[0] * b - grad[1] * a;
                let step = [(g * b - h * grad[1]) / det, (h * grad[0] - g * a) / det];
                if !step.iter().all(|s| s.is_finite()) {
                    return None;
                }
                x = [x[0] - step[0], x[1] - step[1], x[2]];
                z.point = point;
                for s in 0..2 {
                    z.sides[s].args = [x[0], x[1], z.sides[s].args[2]];
                    z.sides[s].point = point;
                }
                if norm(add(scale(d[0], step[0]), scale(d[1], step[1]))) < 1e-9 {
                    return Some(0.);
                }
            }
            return None;
        }
        let mut best = f64::MAX;
        for step in 0..12 {
            let j = [self.sides[0].jet(z.sides[0].args)?, self.sides[1].jet(z.sides[1].args)?];
            let mut a = [[0.; 6]; 6];
            let mut r = [0.; 6];
            for i in 0..3 {
                r[i] = j[0].0[i] - j[1].0[i];
                for k in 0..3 {
                    a[i][k] = j[0].1[k][i] / self.size[0][k];
                    a[i][3 + k] = -j[1].1[k][i] / self.size[1][k];
                }
            }
            for s in 0..2 {
                let g: V = [0, 1, 2].map(|k| j[s].3[k] / self.size[s][k]);
                let l = norm(g).max(1e-12);
                r[3 + s] = j[s].2 / l;
                for k in 0..3 {
                    a[3 + s][3 * s + k] = g[k] / l;
                }
            }
            let mid = scale(add(j[0].0, j[1].0), 0.5);
            r[5] = dot(along, sub(mid, from));
            for k in 0..3 {
                a[5][k] = 0.5 * dot(along, j[0].1[k]) / self.size[0][k];
                a[5][3 + k] = 0.5 * dot(along, j[1].1[k]) / self.size[1][k];
            }
            let miss = r.iter().fold(0f64, |m, x| m.max(x.abs()));
            z.point = mid;
            best = miss;
            // Rounding moves a tangential seam sideways, so stop early.
            if miss < self.close || step == 11 {
                break;
            }
            let x = least(&a, &r)?;
            for s in 0..2 {
                for k in 0..3 {
                    z.sides[s].args[k] -= x[3 * s + k] / self.size[s][k];
                }
            }
        }
        for s in 0..2 {
            z.sides[s].point = z.point;
        }
        Some(best)
    }
}

impl Arc<'_> {
    /// Move a rim's guess across the chord to the nearest change of the
    /// contact's sign, within 'reach' of it in space.
    fn bracket(&self, z: &mut Seam, reach: f64) -> Option<()> {
        let s = self.rim?;
        let x = z.sides[1 - s].args;
        let (_, d, ..) = self.sides[s].jet(x)?;
        let (a, b) = (dot(z.tangent, d[0]), dot(z.tangent, d[1]));
        let way = add(scale(d[0], -b), scale(d[1], a));
        let way = [-b / norm(way), a / norm(way)];
        let at = |w: f64| [x[0] + w * way[0], x[1] + w * way[1], x[2]];
        let sign = |w: f64| self.sides[s].jet(at(w)).map(|j| j.2 > 0.);
        let here = sign(0.)?;
        for i in 1..=48 {
            let w = reach * i as f64 / 48.;
            for w in [w, -w] {
                if sign(w)? != here {
                    let (mut near, mut far) = (w * (i - 1) as f64 / i as f64, w);
                    for _ in 0..30 {
                        let mid = 0.5 * (near + far);
                        *(if sign(mid)? == here { &mut near } else { &mut far }) = mid;
                    }
                    let args = at(far);
                    z.point = self.sides[s].jet(args)?.0;
                    z.sides.iter_mut().for_each(|h| h.args = [args[0], args[1], h.args[2]]);
                    return Some(());
                }
            }
        }
        None
    }
}

impl Arc<'_> {
    /// Stations where the arc between two others crosses a knot at which
    /// its arguments turn a corner.
    fn crossings(&self, a: &Seam, b: &Seam, knots: &[[Vec<f64>; 2]; 2]) -> Vec<(f64, Seam)> {
        let mut found = vec![];
        for s in 0..2 {
            for k in 0..2 {
                let (x, y) = (a.sides[s].args[k], b.sides[s].args[k]);
                let near = 1e-9 * (y - x).abs().max(1e-6);
                for &c in &knots[s][k] {
                    if (c - x).min(y - c).max((x - c).min(c - y)) <= near {
                        continue;
                    }
                    let middle = |a: &Seam, b: &Seam| {
                        let mix = |p: V, q: V| scale(add(p, q), 0.5);
                        let mut z = *a;
                        z.point = mix(a.point, b.point);
                        z.tangent = normalised(sub(b.point, a.point))?;
                        for i in 0..2 {
                            z.sides[i].args = mix(a.sides[i].args, b.sides[i].args);
                            z.sides[i].normal = normalised(mix(a.sides[i].normal, b.sides[i].normal))?;
                        }
                        (self.correct(&mut z)? < 5. * self.close).then_some(z)
                    };
                    let (mut lo, mut hi) = (*a, *b);
                    while distance(lo.point, hi.point) > 1e-7 {
                        let Some(z) = middle(&lo, &hi) else { break };
                        let last = distance(lo.point, hi.point);
                        *(if (z.sides[s].args[k] < c) == (x < c) { &mut lo } else { &mut hi }) = z;
                        if distance(lo.point, hi.point) > 0.9 * last {
                            break;
                        }
                    }
                    if distance(lo.point, hi.point) < 1e-5 {
                        // Beside the knot, where the contact has one slope.
                        found.push((distance(a.point, lo.point), lo));
                    }
                }
            }
        }
        found
    }
}

impl Arc<'_> {
    /// Stations up to where the two visits of a crossing change their order
    /// between two others, from either side. An edge and a face that share a
    /// vertex do so where the face's contact passes it: the crossing goes
    /// through, and meets the vertex's own path there, on which the visits are
    /// one. No station between the two keeps the order of both, so the step is
    /// halved down to nothing first.
    fn swapped(&self, a: &Seam, b: &Seam) -> Vec<Seam> {
        const LEFT: f64 = 2e-4;
        let one = a.sides[0].generator == a.sides[1].generator;
        if self.cut || a.kind != SeamKind::Crossing || one {
            return vec![];
        }
        let apart = |z: &Seam| z.sides[0].args[2] - z.sides[1].args[2];
        let (mut before, mut after) = (vec![*a], vec![*b]);
        if apart(a).abs().min(apart(b).abs()) < 1e-9 || apart(a) * apart(b) > 0. {
            return vec![];
        }
        for _ in 0..40 {
            let (p, q) = (before[before.len() - 1], after[after.len() - 1]);
            let gap = distance(p.point, q.point);
            if gap < LEFT {
                break;
            }
            // Midway, or beside it, where that falls on the vertex's path.
            let next = [0.5, 0.35, 0.65].into_iter().find_map(|f| {
                let mix = |x: V, y: V| add(scale(x, 1. - f), scale(y, f));
                let mut z = p;
                z.point = mix(p.point, q.point);
                z.tangent = normalised(sub(q.point, p.point))?;
                for k in 0..2 {
                    z.sides[k].args = mix(p.sides[k].args, q.sides[k].args);
                    z.sides[k].normal = normalised(mix(p.sides[k].normal, q.sides[k].normal))?;
                }
                let guess = z.point;
                let e = self.correct(&mut z)?;
                let near = e < 5. * self.close && distance(z.point, guess) < 0.3 * gap;
                (near && apart(&z).abs() > 1e-9).then_some(z)
            });
            match next {
                Some(z) if apart(&z) * apart(a) > 0. => before.push(z),
                Some(z) => after.push(z),
                None => return vec![],
            }
        }
        before.into_iter().skip(1).chain(after.into_iter().skip(1).rev()).collect()
    }
}

/// The least x with A x = r, damped at rounding.
fn least(a: &[[f64; 6]; 6], r: &[f64; 6]) -> Option<[f64; 6]> {
    let mut m = [[0.; 7]; 6];
    let mut trace = 0.;
    for i in 0..6 {
        for j in 0..6 {
            m[i][j] = (0..6).map(|k| a[i][k] * a[j][k]).sum();
        }
        trace += m[i][i];
        m[i][6] = r[i];
    }
    for (i, row) in m.iter_mut().enumerate() {
        row[i] += 1e-11 * trace;
    }
    // Symmetric positive definite: no pivoting.
    for i in 0..6 {
        if !(m[i][i] > 0.) {
            return None;
        }
        for j in i + 1..6 {
            let f = m[j][i] / m[i][i];
            for k in i..7 {
                m[j][k] -= f * m[i][k];
            }
        }
    }
    let mut y = [0.; 6];
    for i in (0..6).rev() {
        y[i] = (m[i][6] - (i + 1..6).map(|k| m[i][k] * y[k]).sum::<f64>()) / m[i][i];
    }
    Some([0, 1, 2, 3, 4, 5].map(|k| (0..6).map(|i| a[i][k] * y[i]).sum()))
}

/// How far off its station a cubic's guess may be, of the step, for the chord's
/// not to be asked for as well. Over a long step beside two very short ones the
/// cubic can go past the end of the line, and where that turns back beside itself
/// what is solved from there is on its way out, and not between the two.
const TRUSTED: f64 = 0.05;

/// Refine until the cubic through the stations predicts every new
/// station within 'tol', and there are 'least' of them.
pub fn arc(src: &Source, line: &[Seam], tol: f64, least: usize) -> Vec<Seam> {
    let sides = line[0].sides.map(|h| Material::new(src, h.generator));
    let mut out = line.to_vec();
    use crate::swept::degree::Generator::*;
    // Where two source faces join smoothly nothing holds their edge
    // sideways, and its close stations carry rounding.
    let cap = |s: usize| matches!(line[0].sides[s].generator, Start(_) | End(_));
    let soft = cap(0) && cap(1) && line.iter().all(|z| norm(cross(z.sides[0].normal, z.sides[1].normal)) < 1e-3);
    if soft {
        let last = out[out.len() - 1];
        let mut thin = vec![out[0]];
        for z in &out[1..out.len() - 1] {
            if distance(z.point, thin[thin.len() - 1].point).min(distance(z.point, last.point)) > 0.02 {
                thin.push(*z);
            }
        }
        thin.push(last);
        out = thin;
    }
    // Unwrap the periods, so that neighbours can be interpolated.
    for i in 1..out.len() {
        for s in 0..2 {
            let to = out[i - 1].sides[s].args;
            sides[s].near(&mut out[i].sides[s].args, to);
        }
    }
    let size = [0, 1].map(|s| sides[s].size(&out.iter().map(|z| z.sides[s].args).collect::<Vec<_>>()));
    let rim = match [line[0].sides[0].generator, line[0].sides[1].generator] {
        [Start(i) | End(i), Face(j)] if i == j => Some(1),
        [Face(j), Start(i) | End(i)] if i == j => Some(0),
        // A sheet of a closed motion, where its end meets its beginning.
        [a, b] if a == b && line.iter().all(|z| z.sides[0].args[2] == 0. && z.sides[1].args[2] == 1.) => Some(1),
        _ => None,
    };
    let apart = |z: &Seam| (0..2).fold(0f64, |m, k| m.max((z.sides[0].args[k] - z.sides[1].args[k]).abs()));
    let rim = rim.filter(|_| line.iter().all(|z| apart(z) < 1e-6));
    let close = if soft { 5e-5 } else { 2e-8 };
    let end = soft
        .then(|| {
            (0..2).flat_map(|s| (0..2).map(move |k| (s, k))).find_map(|(s, k)| {
                let (Start(i) | End(i)) = line[0].sides[s].generator else { return None };
                let Surface::BSpline(_, n) = &src.tool.faces()[i].surface else { return None };
                let knots = if k == 0 { &n.uknots } else { &n.vknots };
                let near = |c: &f64| line.iter().all(|z| (z.sides[s].args[k] - c).abs() < 1e-3);
                [knots[0], knots[knots.len() - 1]].into_iter().find(near).map(|c| (s, k, c))
            })
        })
        .flatten();
    let own = match line[0].sides.map(|h| h.generator) {
        _ if line.iter().any(|z| z.kind != SeamKind::Tangent) => None,
        [Edge(_), Face(_)] => Some(1),
        [Face(_), Edge(_)] => Some(0),
        _ => None,
    };
    let mut arc = Arc { sides, size, rim, end, own, held: 0., close, cut: line.iter().all(|z| z.sides[0].generator == z.sides[1].generator && z.sides[0].args == z.sides[1].args) };
    if arc.end.is_some() {
        let mut held = out.clone();
        let fits = (1..out.len() - 1).all(|i| {
            let z = &mut held[i];
            z.tangent = normalised(sub(out[i + 1].point, out[i - 1].point)).unwrap_or(z.tangent);
            arc.correct(z).is_some_and(|gap| gap < arc.close) && distance(z.point, out[i].point) < 0.02
        });
        if fits && out.len() > 2 {
            out = held;
        } else {
            arc.end = None;
        }
    }
    let mut start: f64 = 0.;
    for z in &out {
        for s in 0..2 {
            if let Some((p, ..)) = arc.sides[s].jet(z.sides[s].args) {
                start = start.max(distance(p, z.point));
            }
        }
    }
    arc.held = 3. * start;
    let knots = [0, 1].map(|s| super::solve::creases(&arc.sides[s]));
    let mut split = vec![out[0]];
    for w in out.windows(2) {
        let mut on = arc.crossings(&w[0], &w[1], &knots);
        on.sort_by(|a, b| a.0.total_cmp(&b.0));
        let far = |a: &Seam, b: &Seam| distance(a.point, b.point) > 1e-3;
        for (_, z) in on {
            if far(&z, &split[split.len() - 1]) && far(&z, &w[1]) {
                split.push(z);
            }
        }
        split.push(w[1]);
    }
    let mut out = split[..1].to_vec();
    for w in split.windows(2) {
        out.extend(arc.swapped(&w[0], &w[1]));
        out.push(w[1]);
    }
    let mut open = vec![true; out.len() - 1];
    for pass in 0..16 {
        if !open.iter().any(|o| *o) {
            break;
        }
        let mut s = vec![0.];
        for w in out.windows(2) {
            s.push(s[s.len() - 1] + distance(w[1].point, w[0].point).max(1e-12));
        }
        let n = out.len();
        let mut next = vec![out[0]];
        let mut fresh = vec![];
        for i in 0..n - 1 {
            // Two sheets that nearly touch meet in a line no nearer than this
            // sideways. Stations as close as that would only zigzag.
            let across = |z: &Seam| norm(cross(z.sides[0].normal, z.sides[1].normal)).max(1e-12);
            // At a pinch they do touch, and part as the root of the way on.
            let ends = [&out[i], &out[i + 1]];
            let loose = match (line[0].kind, arc.pinch(ends)) {
                (SeamKind::Crossing, None) => 32. * arc.close / across(ends[0]).min(across(ends[1])),
                (SeamKind::Crossing, Some(k)) => 32. * arc.close / (0.5f64.sqrt() * across(ends[k])),
                _ => 0.,
            };
            if open[i] && s[i + 1] - s[i] > loose && s[i + 1] - s[i] > if pass > 8 && arc.rim.is_none() { 3e-4 } else if n < least { 1e-6 } else { 2e-4 } {
                // The cubic, then the chord, then nearer either station.
                // A turn the trace cut across lies up to the chord away.
                let gap = s[i + 1] - s[i];
                let mut done = None;
                let mut doubted: Option<(f64, Seam)> = None;
                for (f, count, far) in [(0.5, 4, 0.3), (0.5, 2, 0.3), (0.2, 4, 0.3), (0.8, 4, 0.3), (0.2, 2, 0.3), (0.8, 2, 0.3), (0.5, 2, 1.5), (0.2, 2, 1.5), (0.8, 2, 1.5)] {
                    let count = n.min(count);
                    let a = if count == 2 { i } else { i.saturating_sub(1).min(n - count) };
                    let w = crate::family::weights(&s[a..a + count], s[i] + f * gap);
                    let mix = |f: &dyn Fn(&Seam) -> V| (0..count).fold([0.; 3], |v, p| add(v, scale(f(&out[a + p]), w[p])));
                    let mut z = out[i];
                    z.point = mix(&|q| q.point);
                    z.tangent = normalised(sub(out[i + 1].point, out[i].point)).unwrap_or(z.tangent);
                    for k in 0..2 {
                        z.sides[k].args = mix(&|q| q.sides[k].args);
                        z.sides[k].normal = normalised(mix(&|q| q.sides[k].normal)).unwrap_or(z.sides[k].normal);
                    }
                    arc.part(&mut z, [&out[i], &out[i + 1]], f);
                    let guess = z;
                    if far > 1. && arc.bracket(&mut z, far * gap).is_none() {
                        z = guess;
                    }
                    let e = arc.correct(&mut z).unwrap_or(f64::INFINITY);
                    let mut moved = distance(z.point, guess.point);
                    let keeps = out[i..i + 2].iter().all(|a| arc.keeps_visits(a, &z));
                    if e > 5. * arc.close || moved > far * gap.min(1.) || !keeps {
                        // (the chord has no better one)
                        if doubted.is_some() { break } else { continue }
                    }
                    for k in 0..2 {
                        // The coordinates must also keep up with the point.
                        let d = [0, 1, 2].map(|i| z.sides[k].args[i] - guess.sides[k].args[i]);
                        let Some((_, t, ..)) = arc.sides[k].jet(z.sides[k].args) else { continue };
                        let image = (0..3).fold([0.; 3], |v, i| add(v, scale(t[i], d[i])));
                        moved = moved.max(distance(image, sub(z.point, guess.point)));
                    }
                    let firm = (0..2).map(|k| arc.firm(k, z.sides[k].args)).fold(1., f64::max);
                    match doubted {
                        None if count == 4 && f == 0.5 && moved > TRUSTED * gap => {
                            doubted = Some((moved, z));
                            continue;
                        }
                        Some((off, _)) if off <= moved => break,
                        _ => doubted = None,
                    }
                    done = Some((z, firm * moved > tol || count == 2 || f != 0.5));
                    break;
                }
                if let Some((z, more)) = done.or(doubted.map(|(_, z)| (z, true))) {
                    next.push(z);
                    fresh.extend([more, more]);
                    next.push(out[i + 1]);
                    continue;
                }
            }
            fresh.push(false);
            next.push(out[i + 1]);
        }
        out = next;
        open = fresh;
        // A cubic over uneven steps strays, so none is long beside its
        // neighbour.
        let step: Vec<f64> = out.windows(2).map(|w| distance(w[0].point, w[1].point)).collect();
        for i in 0..step.len() {
            let beside = step[i.max(1) - 1].min(step[(i + 1).min(step.len() - 1)]);
            open[i] |= step[i] > 4. * beside.max(5e-3);
        }
        if out.len() < least {
            open.fill(true);
        }
    }
    for _ in 0..2 {
        past_cusp(&mut out);
        out.reverse();
    }
    out
}

/// A contact can be solved to end just before a cusp of its own and run
/// back over its end. What lies between is below anything the sheets can
/// tell, and the trim starts where it goes on for good.
fn past_cusp(line: &mut Vec<Seam>) {
    const NEAR: f64 = 2e-3;
    let from = line[0].point;
    let Some(far) = line.iter().position(|z| distance(z.point, from) > NEAR) else { return };
    let Some(way) = normalised(sub(line[far].point, from)) else { return };
    let ahead = |z: &Seam| dot(sub(z.point, from), way);
    if line[1..far].iter().all(|z| ahead(z) > -1e-5) {
        return;
    }
    let least = (1..far).min_by(|&a, &b| ahead(&line[a]).total_cmp(&ahead(&line[b]))).unwrap();
    let on = (least..=far).find(|&k| ahead(&line[k]) > 0.1 * NEAR).unwrap();
    line.drain(1..on);
}
