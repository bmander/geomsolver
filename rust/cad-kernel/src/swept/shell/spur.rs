//! Folds the trace stepped over.
//!
//! Where a trim passes the end of a contact's crossing with itself, its
//! arguments on that contact jump between two sheets at one point of
//! space. The region there is bounded by the crossing, from that triple
//! point to the pinch where its two sheets meet. The ring takes it out
//! on one sheet and back on the other.
use super::piece::Material;
use super::source::Source;
use crate::{
    swept::degree::{Generator, Hit, Seam, SeamKind},
    util::space::*,
    V,
};

/// Newton's method with differenced columns, for a few unknowns of unit
/// scale.
fn newton<const N: usize>(mut x: [f64; N], f: impl Fn(&[f64; N]) -> Option<[f64; N]>) -> Option<[f64; N]> {
    for round in 0..30 {
        let r = f(&x)?;
        let mut a = [[0.; N]; N];
        for k in 0..N {
            let h = 1e-6;
            let (mut p, mut q) = (x, x);
            p[k] += h;
            q[k] -= h;
            let (p, q) = (f(&p)?, f(&q)?);
            for i in 0..N {
                a[i][k] = (p[i] - q[i]) / (2. * h);
            }
        }
        let mut b = r;
        for i in 0..N {
            let j = (i..N).max_by(|&j, &k| a[j][i].abs().total_cmp(&a[k][i].abs()))?;
            a.swap(i, j);
            b.swap(i, j);
            if !(a[i][i].abs() > 1e-13) {
                return None;
            }
            for j in i + 1..N {
                let l = a[j][i] / a[i][i];
                for k in i..N {
                    a[j][k] -= l * a[i][k];
                }
                b[j] -= l * b[i];
            }
        }
        for i in (0..N).rev() {
            for k in i + 1..N {
                b[i] -= a[i][k] * b[k];
            }
            b[i] /= a[i][i];
        }
        let step = b.iter().fold(0f64, |m, s| m.max(s.abs()));
        let damp = (0.2 / step).min(1.);
        (0..N).for_each(|k| x[k] -= damp * b[k]);
        // Small divisors leave some rounding.
        if step < 1e-8 || (round > 8 && step < 1e-6) {
            return Some(x);
        }
    }
    None
}

pub struct Spur {
    pub first: Vec<Seam>,
    pub second: Vec<Seam>,
    /// From the triple point to the pinch, its sides the sheets of
    /// 'first' and of 'second'.
    pub crossing: Vec<Seam>,
}

/// The scaled length of a step.
fn stride(size: V, a: V, b: V) -> f64 {
    norm([0, 1, 2].map(|c| (b[c] - a[c]) * size[c]))
}

/// The fold that side 's' of an arc steps over, if any.
pub fn find(src: &Source, line: &[Seam], s: usize) -> Option<Spur> {
    let Generator::Face(_) = line[0].sides[s].generator else { return None };
    let m = [Material::new(src, line[0].sides[s].generator), Material::new(src, line[0].sides[1 - s].generator)];
    let mut line = line.to_vec();
    for i in 1..line.len() {
        for k in 0..2 {
            let to = line[i - 1].sides[k].args;
            m[usize::from(k != s)].near(&mut line[i].sides[k].args, to);
        }
    }
    let size = [s, 1 - s].map(|k| m[usize::from(k != s)].size(&line.iter().map(|z| z.sides[k].args).collect::<Vec<_>>()));
    let mut along = vec![0.];
    for w in line.windows(2) {
        along.push(along[along.len() - 1] + distance(w[0].point, w[1].point).max(1e-12));
    }
    // Where the arguments run on differently from either side.
    let reach = |k: usize, i: [usize; 3], f: f64| {
        let x = along[k - 1] + f * (along[k] - along[k - 1]);
        i.iter().fold([0.; 3], |v, &p| {
            let w: f64 = i.iter().filter(|q| **q != p).map(|&q| (x - along[q]) / (along[p] - along[q])).product();
            add(v, scale(line[p].sides[s].args, w))
        })
    };
    let both = |k: usize, f: f64| (reach(k, [k - 3, k - 2, k - 1], f), reach(k, [k, k + 1, k + 2], f));
    let apart = |k: usize| stride(size[0], both(k, 0.5).0, both(k, 0.5).1);
    let candidates: Vec<usize> = (3..line.len().saturating_sub(2)).filter(|&k| apart(k) > 0.03 && apart(k) > 0.25 * (along[k] - along[k - 1])).collect();
    candidates.into_iter().find_map(|k| [0.5, 0.1, 0.3, 0.7, 0.9].into_iter().find_map(|f| cut(&m, &line, s, k, size, both(k, f))))
}

/// Split an arc between stations 'k - 1' and 'k' at a triple point near
/// two sheets of side 's'.
fn cut(m: &[Material; 2], line: &[Seam], s: usize, k: usize, size: [V; 2], (from, to): (V, V)) -> Option<Spur> {
    let jump = stride(size[0], from, to);
    let origin = [from, to, scale(add(line[k - 1].sides[1 - s].args, line[k].sides[1 - s].args), 0.5)];
    let args = |x: &[f64], i: usize| [0, 1, 2].map(|c| origin[i][c] + x[3 * i + c] / size[usize::from(i == 2)][c]);
    let grade = |m: &Material, x: V, size: V| {
        let j = m.jet(x)?;
        let l = norm([0, 1, 2].map(|c| j.3[c] / size[c])).max(1e-12);
        Some((j.0, j.2 / l))
    };
    let scales = [0, 1].map(|i| {
        let j = m[i].jet(origin[2 * i]).map_or([1.; 3], |j| j.3);
        norm([0, 1, 2].map(|c| j[c] / size[i][c])).max(1e-12)
    });
    let triple = newton([0.; 9], |x| {
        let p = [m[0].jet(args(x, 0))?, m[0].jet(args(x, 1))?, m[1].jet(args(x, 2))?];
        // Over the sheets' distance, which keeps them apart.
        let r = stride(size[0], args(x, 0), args(x, 1)) / jump;
        let (a, b) = (scale(sub(p[0].0, p[1].0), 1. / r), sub(p[0].0, p[2].0));
        let (g, h) = (p[0].2 / scales[0], p[1].2 / scales[0]);
        Some([a[0], a[1], a[2], b[0], b[1], b[2], g + h, (g - h) / r, p[2].2 / scales[1]])
    })?;
    let at = [args(&triple, 0), args(&triple, 1), args(&triple, 2)];
    // A surface goes on beyond its face, and there a neighbour that is of the
    // same surface has it for a second sheet.
    let on = |m: &Material, x: V| match m.generator {
        Generator::Face(i) => m.src.on(i, x),
        _ => true,
    };
    if !(on(&m[0], at[0]) && on(&m[0], at[1]) && on(&m[1], at[2])) {
        return None;
    }
    // Where the face crosses itself, its other visit is no sheet of the fold.
    if m[0].generator == m[1].generator {
        let other = |x: V| {
            let mut y = at[2];
            m[0].near(&mut y, x);
            stride(size[0], x, y) > 0.25 * jump
        };
        if !(other(at[0]) && other(at[1])) {
            return None;
        }
    }
    let own = |x: V| [0, 1, 2].map(|c| x[c] * size[0][c]);
    let back = |y: V| [0, 1, 2].map(|c| y[c] / size[0][c]);
    let world = m[0].jet(at[0])?.0;
    let step = distance(line[k - 1].point, line[k].point);
    if [k - 1, k].iter().any(|&i| distance(line[i].point, world) > step) {
        return None;
    }
    let (p, q) = (own(at[0]), own(at[1]));
    let full = 0.5 * distance(p, q);
    let far = |i: usize, x: V| stride(size[0], at[i], x) > 0.5 * jump;
    if full < 0.25 * jump || far(0, from) || far(1, to) {
        return None;
    }
    let seam = |sides: [(usize, V); 2], kind| {
        let hit = |(i, args): (usize, V)| -> Option<Hit> {
            // Visits that would meet before the motion starts, or after it
            // stops, never do: the sheet ends at its cap.
            if !(-1e-9..=1. + 1e-9).contains(&args[2]) {
                return None;
            }
            let (point, d, ..) = m[i].jet(args)?;
            Some(Hit { generator: m[i].generator, args, normal: normalised(m[i].outward(&d))?, point, distance: 0. })
        };
        let sides = [hit(sides[0])?, hit(sides[1])?];
        let point = scale(add(sides[0].point, sides[1].point), 0.5);
        Some(Seam { kind, sides, point, tangent: [0.; 3] })
    };
    // Half the gap of the sheets is the crossing's parameter. The
    // differences over it stay regular to the pinch.
    let mut kept = vec![(scale(add(p, q), 0.5), unit(sub(q, p)))];
    let count = 48;
    let mut crossing = vec![seam([(0, at[0]), (0, at[1])], SeamKind::Crossing)?];
    // The next pair by the differences of the last: a crease the sheets
    // run up to is then never stepped over.
    let next = |kept: &[(V, V)], end: usize| {
        let weights: &[f64] = [&[1.][..], &[2., -1.], &[3., -3., 1.]][end - 1];
        let (mut c, mut d) = ([0.; 3], [0.; 3]);
        for (w, x) in weights.iter().zip(kept.iter().rev()) {
            c = add(c, scale(x.0, *w));
            d = add(d, scale(x.1, *w));
        }
        (c, unit(d))
    };
    for i in 1..=count {
        let r = full * (1. - i as f64 / count as f64);
        let (mid, way) = next(&kept, kept.len().min(3));
        if i == count {
            // The pinch is the limit, where the pair has no direction.
            crossing.push(seam([(0, back(mid)), (0, back(mid))], SeamKind::Crossing)?);
            break;
        }
        let (e, f) = across(way);
        let pair = |x: &[f64; 5]| {
            let c = add(mid, [x[0], x[1], x[2]]);
            (c, unit(add(way, add(scale(e, x[3]), scale(f, x[4])))))
        };
        let x = newton([0.; 5], |x| {
            let (c, d) = pair(x);
            let (a, ga) = grade(&m[0], back(sub(c, scale(d, r))), size[0])?;
            let (b, gb) = grade(&m[0], back(add(c, scale(d, r))), size[0])?;
            let w = scale(sub(b, a), 0.5 / r);
            Some([w[0], w[1], w[2], 0.5 * (ga + gb), 0.5 * (gb - ga) / r])
        });
        let (c, d) = pair(&x?);
        kept.push((c, d));
        crossing.push(seam([(0, back(sub(c, scale(d, r)))), (0, back(add(c, scale(d, r))))], SeamKind::Crossing)?);
    }
    let corner = |i: usize| {
        let mut z = seam([(0, at[i]), (1, at[2])], line[k].kind)?;
        if s == 1 {
            z.sides.swap(0, 1);
        }
        Some(z)
    };
    let mut first = line[..k].to_vec();
    first.push(corner(0)?);
    let mut second = vec![corner(1)?];
    second.extend_from_slice(&line[k..]);
    for part in [&mut first, &mut second, &mut crossing] {
        for i in 0..part.len() {
            let (a, b) = (part[i.max(1) - 1].point, part[(i + 1).min(part.len() - 1)].point);
            part[i].tangent = normalised(sub(b, a)).unwrap_or(part[i].tangent);
        }
    }
    Some(Spur { first, second, crossing })
}
