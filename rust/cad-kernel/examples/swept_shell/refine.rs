//! Stations of a trim arc dense enough for one interpolating curve.
//!
//! A new station starts on the cubic through its neighbours and is
//! brought back to both generators by the least change that meets both
//! constraints and the common point. On a tangential seam the normals
//! coincide and the least change is still unique.
use super::piece::Material;
use super::source::Source;
use cad_kernel::{swept::degree::Seam, util::space::*, V};

struct Arc<'a> {
    sides: [Material<'a>; 2],
    size: [V; 2],
    /// A cut runs inside one generator, held to its own constraint.
    cut: bool,
    /// A cap and the contact of the same face share their arguments, and
    /// their common tangent leaves the joint system one rank short. This
    /// is the contact's side.
    rim: Option<usize>,
}

impl Arc<'_> {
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
                    z.sides[s].args = x;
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
            if miss < 2e-8 || step == 11 {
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

/// Value at x of the cubic through up to four nodes.
fn weights(s: &[f64], x: f64) -> Vec<f64> {
    (0..s.len())
        .map(|p| (0..s.len()).filter(|q| *q != p).map(|q| (x - s[q]) / (s[p] - s[q])).product())
        .collect()
}

/// Refine until the cubic through the stations predicts every new
/// station within 'tol', and there are 'least' of them. Also returns the largest residual kept, and
/// the largest residual of a traced station.
pub fn arc(src: &Source, line: &[Seam], tol: f64, least: usize) -> (Vec<Seam>, f64, f64) {
    let sides = line[0].sides.map(|h| Material::new(src, h.generator));
    let mut out = line.to_vec();
    // Unwrap the periods, so that neighbours can be interpolated.
    for i in 1..out.len() {
        for s in 0..2 {
            let to = out[i - 1].sides[s].args;
            sides[s].near(&mut out[i].sides[s].args, to);
        }
    }
    let size = [0, 1].map(|s| sides[s].size(&out.iter().map(|z| z.sides[s].args).collect::<Vec<_>>()));
    use cad_kernel::swept::degree::Generator::*;
    let rim = match [line[0].sides[0].generator, line[0].sides[1].generator] {
        [Start(i) | End(i), Face(j)] if i == j => Some(1),
        [Face(j), Start(i) | End(i)] if i == j => Some(0),
        _ => None,
    };
    let rim = rim.filter(|_| line.iter().all(|z| distance(z.sides[0].args, z.sides[1].args) < 1e-6));
    let arc = Arc { sides, size, rim, cut: line.iter().all(|z| z.sides[0].generator == z.sides[1].generator && z.sides[0].args == z.sides[1].args) };
    let mut start: f64 = 0.;
    for z in &out {
        for s in 0..2 {
            if let Some((p, ..)) = arc.sides[s].jet(z.sides[s].args) {
                start = start.max(distance(p, z.point));
            }
        }
    }
    let mut kept: f64 = 0.;
    let mut open = vec![true; out.len() - 1];
    for _ in 0..9 {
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
            if open[i] && s[i + 1] - s[i] > if n < least { 1e-6 } else { 2e-4 } {
                // The cubic, then the chord, then nearer either station.
                let gap = s[i + 1] - s[i];
                let mut done = None;
                for (f, count) in [(0.5, 4), (0.5, 2), (0.2, 4), (0.8, 4), (0.2, 2), (0.8, 2)] {
                    let count = n.min(count);
                    let a = if count == 2 { i } else { i.saturating_sub(1).min(n - count) };
                    let w = weights(&s[a..a + count], s[i] + f * gap);
                    let mix = |f: &dyn Fn(&Seam) -> V| (0..count).fold([0.; 3], |v, p| add(v, scale(f(&out[a + p]), w[p])));
                    let mut z = out[i];
                    z.point = mix(&|q| q.point);
                    z.tangent = normalised(sub(out[i + 1].point, out[i].point)).unwrap_or(z.tangent);
                    for k in 0..2 {
                        z.sides[k].args = mix(&|q| q.sides[k].args);
                        z.sides[k].normal = normalised(mix(&|q| q.sides[k].normal)).unwrap_or(z.sides[k].normal);
                    }
                    let guess = z;
                    let Some(e) = arc.correct(&mut z) else { continue };
                    let mut moved = distance(z.point, guess.point);
                    if e > 1e-7 || moved > 0.3 * gap.min(1.) {
                        continue;
                    }
                    for k in 0..2 {
                        // The coordinates must also vary smoothly.
                        let d = [0, 1, 2].map(|i| (z.sides[k].args[i] - guess.sides[k].args[i]) * arc.size[k][i]);
                        moved = moved.max(0.2 * norm(d));
                    }
                    done = Some((z, e, moved > tol || count == 2 || f != 0.5));
                    break;
                }
                if let Some((z, e, more)) = done {
                    kept = kept.max(e);
                    next.push(z);
                    fresh.extend([more, more]);
                    next.push(out[i + 1]);
                    continue;
                }
                kept = kept.max(gap);
            }
            fresh.push(false);
            next.push(out[i + 1]);
        }
        out = next;
        open = fresh;
        if out.len() < least {
            open.fill(true);
        }
    }
    (out, kept, start)
}
