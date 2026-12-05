//! The closed forms the rounds tests hold their volumes to: the Rust fillet stack's (#79–#110) —
//! a round's ring, run and section beside a cylinder, Steiner's rounded box, a mitre, the rolled
//! ball's quadrature (#85) and a chamfer's flat swept along its edge — and, in the meridian
//! (`meridian`), the knob's neck and the knob rounded whole.  Worked out here from planes,
//! cylinders and cones written out by hand, never asked of the core, so a test and the thing it
//! tests share no implementation.  `round_lowering`, `rounds`, `rounds_examples` and the two
//! exploration files X1 (`fillet_meridian`) and X2 (`fillet_definition`) read them from here.
use std::f64::consts::PI;

pub type V = [f64; 3];

pub fn add(a: V, b: V) -> V { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub fn scale(a: V, k: f64) -> V { [a[0] * k, a[1] * k, a[2] * k] }
pub fn dot(a: V, b: V) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
pub fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn norm(a: V) -> f64 { dot(a, a).sqrt() }
pub fn unit(a: V) -> V { scale(a, 1.0 / norm(a)) }

/// A 3 × 3 system `rows · x = rhs`, by Cramer's rule; none where it is singular.
pub fn solve3(rows: [V; 3], rhs: V) -> Option<V> {
    let det = dot(rows[0], cross(rows[1], rows[2]));
    if det.abs() < 1e-12 {
        return None;
    }
    let col = |k: usize| {
        let mut m = rows;
        for (i, row) in m.iter_mut().enumerate() {
            row[k] = rhs[i];
        }
        dot(m[0], cross(m[1], m[2])) / det
    };
    Some([col(0), col(1), col(2)])
}

// -- closed forms ------------------------------------------------------------------------------

/// The area of a disc of radius `r` between flats at `y = ±h`:
/// `2(h√(r² − h²) + r² asin(h/r))`.
pub fn disc_band(r: f64, h: f64) -> f64 {
    2.0 * (h * (r * r - h * h).sqrt() + r * r * (h / r).asin())
}

/// The stack's Steiner volume of a box `l × w × h` rounded all over: the inset box grown by a
/// ball.
pub fn rounded_box([l, w, h]: [f64; 3], r: f64) -> f64 {
    let (a, b, c) = (l - 2.0 * r, w - 2.0 * r, h - 2.0 * r);
    a * b * c + 2.0 * r * (a * b + b * c + a * c) + PI * r * r * (a + b + c)
        + 4.0 * PI * r * r * r / 3.0
}

/// The stack's mitre: a convex polygon's prism with one cap's rim rounded alone loses `∫δ` along
/// its perimeter less `∫δ²` at each corner (`cots` the sum of `cot(θ/2)` over its angles).
pub fn mitred(perimeter: f64, cots: f64, r: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r * perimeter - (5.0 / 3.0 - PI / 2.0) * r * r * r * cots
}

/// The stack's ring a ball of radius `r` fills where a cylinder of radius `big` stands on a
/// plane (Pappus).
pub fn root_ring(big: f64, r: f64) -> f64 {
    let moment = r * r * (big + r / 2.0) - PI * r * r / 4.0 * (big + r - 4.0 * r / (3.0 * PI));
    2.0 * PI * moment
}

/// A round section's area beside a square corner, `(1 − π/4)r²`: a straight run's section, the
/// one `root_ring` turns.
pub fn square_run(r: f64) -> f64 { (1.0 - PI / 4.0) * r * r }

/// How many of a B-rep's faces lie on each kind of surface.
pub fn kinds(b: &cad_kernel::topo::Brep) -> std::collections::BTreeMap<&'static str, usize> {
    let mut out = std::collections::BTreeMap::new();
    for f in b.faces() {
        *out.entry(f.surface.kind()).or_default() += 1;
    }
    out
}

/// The least positive root of `a t² + b t + c` (infinite where there is none).
fn first_root(a: f64, b: f64, c: f64) -> f64 {
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return f64::INFINITY;
    }
    [(-b - disc.sqrt()) / (2.0 * a), (-b + disc.sqrt()) / (2.0 * a)].into_iter()
        .filter(|&t| t > 1e-12).fold(f64::INFINITY, f64::min)
}

/// Where a ray from `o` along `w` first meets the cylinder of `radius` about the coordinate axis
/// `axis` through `at`.
fn ray_cylinder(o: V, w: V, at: V, axis: usize, radius: f64) -> f64 {
    let o = sub(o, at);
    let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
    let (a, b) = (w[i] * w[i] + w[j] * w[j], 2.0 * (o[i] * w[i] + o[j] * w[j]));
    first_root(a, b, o[i] * o[i] + o[j] * o[j] - radius * radius)
}

/// The stack's `rolled` (#85): a ball of radius `r` rolled round a closed spine `c(φ)`, by
/// quadrature over its sections square to the spine, swept with the spine's curvature.
fn rolled(c: &dyn Fn(f64) -> V, toward: [&dyn Fn(V) -> V; 2], hit: [&dyn Fn(V, V) -> f64; 2],
          r: f64) -> f64 {
    rolled_within(c, toward, hit, r, None)
}

/// `rolled`, kept within the half-space `n · x ≤ k` (`within`): the material a run carried on
/// past its edge's end leaves, cut off by the face it ends on (#110).  Each section's reach along
/// a direction is cut where the plane crosses it, exactly, so only the quadrature's own error is
/// left; the sections stand at the middles of their steps, never on a plane a section lies in.
fn rolled_within(c: &dyn Fn(f64) -> V, toward: [&dyn Fn(V) -> V; 2],
                 hit: [&dyn Fn(V, V) -> f64; 2], r: f64, within: Option<(V, f64)>) -> f64 {
    rolled_over(c, [0.0, 2.0 * PI], toward, hit, r, within.as_slice(), &[])
}

/// `rolled_within` along the stretch `span` of an open spine `c(φ)`, kept within every half-space
/// `n · x ≤ k` of `within` and every upright cylinder (about `(x, y)`, of a radius) of `drums`: a
/// run carried on past both its ends and cut off by the faces there.
pub fn rolled_over(c: &dyn Fn(f64) -> V, span: [f64; 2], toward: [&dyn Fn(V) -> V; 2],
                 hit: [&dyn Fn(V, V) -> f64; 2], r: f64, within: &[(V, f64)], drums: &[([f64; 2], f64)]) -> f64 {
    let (n_phi, n_psi) = (720, 96);
    let gauss = gauss_legendre(n_psi);
    let h = 1e-4;
    let mut total = 0.0;
    let step = (span[1] - span[0]) / n_phi as f64;
    for k in 0..n_phi {
        let phi = span[0] + step * (k as f64 + 0.5);
        let p = c(phi);
        let (pa, pb) = (c(phi - h), c(phi + h));
        let d1 = scale(sub(pb, pa), 1.0 / (2.0 * h));
        let d2 = scale(sub(add(pb, pa), scale(p, 2.0)), 1.0 / (h * h));
        let speed = dot(d1, d1).sqrt();
        let t = scale(d1, 1.0 / speed);
        let kn = scale(sub(d2, scale(t, dot(d2, t))), 1.0 / (speed * speed));
        let (ea, eb) = (toward[0](p), toward[1](p));
        let span = dot(ea, eb).clamp(-1.0, 1.0).acos();
        let side = unit(sub(eb, scale(ea, dot(ea, eb))));
        let dir = |psi: f64| [0, 1, 2].map(|i| ea[i] * psi.cos() + side[i] * psi.sin());
        let switch = {
            let gap = |psi: f64| hit[0](p, dir(psi)) - hit[1](p, dir(psi));
            let (mut lo, mut hi) = (0.0, span);
            for _ in 0..80 {
                let m = 0.5 * (lo + hi);
                if (gap(m) < 0.0) == (gap(lo) < 0.0) { lo = m } else { hi = m }
            }
            0.5 * (lo + hi)
        };
        let mut area = 0.0;
        for (a, b) in [(0.0, switch), (switch, span)] {
            for &(x, w) in &gauss {
                let psi = a + 0.5 * (b - a) * (x + 1.0);
                let d = dir(psi);
                let (mut lo, mut hi) = (r, hit[0](p, d).min(hit[1](p, d)));
                for &(n, k) in within {
                    let (along, room) = (dot(n, d), k - dot(n, p));
                    if along.abs() < 1e-15 {
                        if room < 0.0 {
                            hi = lo;
                        }
                    } else if along > 0.0 {
                        hi = hi.min(room / along);
                    } else {
                        lo = lo.max(room / along);
                    }
                }
                for &([cx, cy], radius) in drums {
                    let (ox, oy) = (p[0] - cx, p[1] - cy);
                    let (a, b, c) = (d[0] * d[0] + d[1] * d[1], 2.0 * (ox * d[0] + oy * d[1]), ox * ox + oy * oy - radius * radius);
                    let disc = b * b - 4.0 * a * c;
                    if a < 1e-300 || disc < 0.0 {
                        if c > 0.0 { hi = lo; }
                        continue;
                    }
                    lo = lo.max((-b - disc.sqrt()) / (2.0 * a));
                    hi = hi.min((-b + disc.sqrt()) / (2.0 * a));
                }
                if hi <= lo {
                    continue;
                }
                let q = dot(d, kn);
                let swept = |rho: f64| rho * rho / 2.0 - q * rho.powi(3) / 3.0;
                area += w * 0.5 * (b - a) * (swept(hi) - swept(lo));
            }
        }
        total += area * speed * step;
    }
    total
}

/// The stack's tee crotch: the main pipe of radius `big` about x, a branch of radius `small`
/// about z standing on it, the ball of radius `r` rolled round where they meet.
pub fn tee_crotch(big: f64, small: f64, r: f64) -> f64 {
    let (rb, rs) = (big + r, small + r);
    rolled(
        &|phi: f64| {
            let (s, co) = phi.sin_cos();
            [rs * co, rs * s, (rb * rb - rs * rs * s * s).sqrt()]
        },
        [&|p: V| unit([0.0, -p[1], -p[2]]), &|p: V| unit([-p[0], -p[1], 0.0])],
        [&|o, w| ray_cylinder(o, w, [0.0; 3], 0, big),
            &|o, w| ray_cylinder(o, w, [0.0; 3], 2, small)],
        r,
    )
}

/// The stack's bore rim: a bore of radius `small` about z drilled into a solid pipe of radius
/// `big` about x, its rim rolled off.
pub fn bore_rim(big: f64, small: f64, r: f64) -> f64 {
    rolled(
        &|phi: f64| {
            let (s, co) = phi.sin_cos();
            let (rb, rs) = (big - r, small + r);
            [rs * co, rs * s, (rb * rb - rs * rs * s * s).sqrt()]
        },
        [&|p: V| unit([0.0, p[1], p[2]]), &|p: V| unit([-p[0], -p[1], 0.0])],
        [&|o, w| ray_cylinder(o, w, [0.0; 3], 0, big),
            &|o, w| ray_cylinder(o, w, [0.0; 3], 2, small)],
        r,
    )
}

/// The stack's root of a boss of radius `big` about `(cx, cy)` standing through the plane
/// `z = h0 − s x`, the whole way round.
pub fn sloped_root(big: f64, at: [f64; 2], slope: [f64; 2], r: f64) -> f64 {
    sloped(big, at, slope, r, ROOT, None)
}

/// Which round `sloped` rolls: a boss's root, the ball outside the material (concave), or a
/// hole's rim, the ball within it (convex).
pub const ROOT: f64 = 1.0;

/// The round where a cylinder of radius `radius` about `(cx, cy)`, square to `z`, meets the
/// plane `z = h0 − s x`, the material below it — a boss's root (`ROOT`) or a hole's rim (`RIM`)
/// — kept within `n · x ≤ k`: carried on past the face it ends on and cut off there
/// (`x0/runout.sv`'s boss and vent).
pub fn sloped(radius: f64, at: [f64; 2], slope: [f64; 2], r: f64, side: f64,
                     within: Option<(V, f64)>) -> f64 {
    sloped_clipped(radius, at, slope, r, side, within.as_slice(), &[])
}

/// `sloped` kept within every half-space of `within` and every upright cylinder of `drums`: a run
/// that ends at a corner of two faces, or runs out onto a curved face (#218's 7).
pub fn sloped_clipped(radius: f64, [cx, cy]: [f64; 2], [h0, s]: [f64; 2], r: f64, side: f64,
                     within: &[(V, f64)], drums: &[([f64; 2], f64)]) -> f64 {
    let n = unit([s, 0.0, 1.0]);
    let lift = side * r / n[2];
    rolled_over(
        &|phi: f64| {
            let (sn, co) = phi.sin_cos();
            let x = cx + (radius + r) * co;
            [x, cy + (radius + r) * sn, h0 - s * x + lift]
        },
        [0.0, 2.0 * PI],
        [&|_: V| scale(n, -side), &|p: V| unit([cx - p[0], cy - p[1], 0.0])],
        [&|o: V, w: V| {
            let d = dot(w, n);
            if side * d < 0.0 { -(dot(o, n) - h0 * n[2]) / d } else { f64::INFINITY }
        },
            &|o, w| ray_cylinder(o, w, [cx, cy, 0.0], 2, radius)],
        r,
        within,
        drums,
    )
}

/// Gauss–Legendre's nodes and weights on (−1, 1).
pub fn gauss_legendre(n: usize) -> Vec<(f64, f64)> {
    (0..n).map(|i| {
        let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut dp = 0.0;
        for _ in 0..100 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
                p0 = p1;
                p1 = p2;
            }
            dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let dx = p1 / dp;
            x -= dx;
            if dx.abs() < 1e-16 { break; }
        }
        (x, 2.0 / ((1.0 - x * x) * dp * dp))
    }).collect()
}

/// `∫ g` over `[a, z]` by the Gauss–Legendre `rule` (`gauss_legendre`) on `n` equal stretches.
pub fn composite(rule: &[(f64, f64)], a: f64, z: f64, n: usize, g: &dyn Fn(f64) -> f64) -> f64 {
    (0..n).map(|j| {
        let (lo, hi) = (a + (z - a) * j as f64 / n as f64, a + (z - a) * (j + 1) as f64 / n as f64);
        rule.iter().map(|&(x, w)| 0.5 * (hi - lo) * w * g(0.5 * (lo + hi) + 0.5 * (hi - lo) * x)).sum::<f64>()
    }).sum()
}

/// **What two infinite rods share**: radii `r` and `s`, axes leaning `theta` apart with a gap `e`
/// along their common normal. At the height `t` along that normal their sections are strips
/// `2 √(r² − t²)` and `2 √(s² − (t − e)²)` wide crossing at the lean, a parallelogram of their
/// product over `sin θ`; integrated over the heights both reach by composite Gauss–Legendre after
/// `t = c + h sin φ`, which makes the square root smooth at either end, whichever strip ends there.
pub fn rods_shared(r: f64, s: f64, theta: f64, e: f64) -> f64 {
    let (lo, hi) = ((-r).max(e - s), r.min(e + s));
    if !(hi > lo) { return 0.0 }
    let (c, h) = ((lo + hi) / 2.0, (hi - lo) / 2.0);
    let strip = |t: f64| (r * r - t * t).max(0.0).sqrt() * (s * s - (t - e) * (t - e)).max(0.0).sqrt();
    4.0 / theta.sin() * composite(&gauss_legendre(8), -PI / 2.0, PI / 2.0, 400, &|phi| strip(c + h * phi.sin()) * h * phi.cos())
}

/// **A fill against a sphere, turned about the line square to its face** (#962): a face's plane
/// `h = 0` meets a sphere of radius `big` whose centre stands at height `c` on a line square to
/// the plane (`h` along it, `ρ` from it), and the fill's section in a half-plane through that line
/// lies on `h > 0` between the sphere and `curve` — `(ρ, h, dh/dt)` over `span`, from where it
/// leaves the plane to where it lands on the sphere: a ball's arc, or a chamfer's flat. Turned
/// about the line, a point at `(ρ, h)` keeps the turns `[lo, hi]` its other faces leave it, each
/// `k + asin(a / ρ)` for `(k, a)` read at its height — a plane parallel to the line `a` from it, a
/// cylinder about a line parallel to the plane a root in `h`. Each slice of the section at a
/// height is turned in closed form; the slices are summed by Gauss–Legendre's rule along `curve`.
/// The fill lies outside the sphere (`outside`) or within it.
pub fn crown_section(big: f64, outside: bool, c: f64, curve: &dyn Fn(f64) -> (f64, f64, f64), span: [f64; 2],
                     lo: &dyn Fn(f64) -> (f64, f64), hi: &dyn Fn(f64) -> (f64, f64)) -> f64 {
    let sigma = if outside { 1.0 } else { -1.0 };
    // ∫ ρ θ dρ for θ = k + asin(a / ρ)
    let turned = |rho: f64, (k, a): (f64, f64)| {
        0.5 * rho * rho * (k + (a / rho).asin()) + 0.5 * a * (rho * rho - a * a).sqrt()
    };
    let g = |rho: f64, h: f64| turned(rho, hi(h)) - turned(rho, lo(h));
    let gauss = gauss_legendre(64);
    let [t0, t1] = span;
    gauss.iter().map(|&(x, w)| {
        let t = t0 + 0.5 * (t1 - t0) * (1.0 + x);
        let (rho, h, dh) = curve(t);
        let sphere = (big * big - (h - c).powi(2)).sqrt();
        w * sigma * (g(rho, h) - g(sphere, h)) * dh
    }).sum::<f64>() * 0.5 * (t1 - t0)
}

/// `crown_section`'s ball of radius `r` rolled between the plane and the sphere: its arc from the
/// plane (`φ = 0`) to the sphere, `ρ = ρ₀ ∓ r sin φ`, `h = r(1 − cos φ)`.
pub fn crown_ball(big: f64, outside: bool, c: f64, r: f64, lo: &dyn Fn(f64) -> (f64, f64),
                  hi: &dyn Fn(f64) -> (f64, f64)) -> f64 {
    let sigma = if outside { 1.0 } else { -1.0 };
    let rb = big + sigma * r;
    let rho0 = (rb * rb - (r - c).powi(2)).sqrt();
    let end = (rho0 / rb).atan2(sigma * (r - c) / rb);
    let arc = |phi: f64| { let (s, co) = phi.sin_cos(); (rho0 - sigma * r * s, r - r * co, r * s) };
    crown_section(big, outside, c, &arc, [0.0, end], lo, hi)
}

/// The moment `∫∫ ρ dA` about z of a section in a half-plane through z, by Green's theorem round
/// its boundary: `pieces`, each `(ρ, z, dz/dt)` over its span, end to end round the loop.
pub fn moment(pieces: &[(&dyn Fn(f64) -> (f64, f64, f64), [f64; 2])]) -> f64 {
    let gauss = gauss_legendre(64);
    pieces.iter().map(|(f, [t0, t1])| gauss.iter().map(|&(x, w)| {
        let (rho, _, dz) = f(t0 + 0.5 * (t1 - t0) * (1.0 + x));
        w * 0.5 * rho * rho * dz
    }).sum::<f64>() * 0.5 * (t1 - t0)).sum::<f64>().abs()
}
