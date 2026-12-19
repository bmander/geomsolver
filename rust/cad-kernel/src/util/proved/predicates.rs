//! The orientation of three points in the plane and of four in space, a point against the circle
//! of three, and a weighted point against the orthosphere of four, exact, after `cad-kernel`'s
//! `util::predicates`: its `orient2`, `orient`, `in_circle` and `power`.
//!
//! Generated from `experiments/rattle-kernel/predicates/src/lib.rt` by `extract.py`, which
//! drops the contracts and leaves the code as it is.  Do not edit: change the source, prove
//! it, and extract again.
#![allow(dead_code, clippy::all)]

use super::{exact, signs};

/// The eight doubles of `(x + xe)(y + ye)`: each of its four products and its error.
/// `None` unless each product is exact.
pub fn expand(
    x: f64,
    xe: f64,
    y: f64,
    ye: f64,
) -> Option<(f64, f64, f64, f64, f64, f64, f64, f64)>
{
    let (p0, p1) = exact::two_product_checked(x, y)?;
    let (p2, p3) = exact::two_product_checked(x, ye)?;
    let (p4, p5) = exact::two_product_checked(xe, y)?;
    let (p6, p7) = exact::two_product_checked(xe, ye)?;
    Some((p0, p1, p2, p3, p4, p5, p6, p7))
}

/// Sixteen doubles whose exact sum is the determinant (b − a) × (c − a)
///   = (bx − ax)(cy − ay) − (by − ay)(cx − ax).
/// `None` when a coordinate or an intermediate is outside the range where every step is exact;
/// never when each coordinate is finite and zero or between `2^-400` and `2^400` in size.
pub fn orient2_terms(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 16]>
{
    let (dx1, ex1) = exact::two_diff_checked(b[0], a[0])?;
    let (dy2, ey2) = exact::two_diff_checked(c[1], a[1])?;
    let (dy1, ey1) = exact::two_diff_checked(b[1], a[1])?;
    let (dx2, ex2) = exact::two_diff_checked(c[0], a[0])?;
    let p = expand(dx1, ex1, dy2, ey2)?;
    let q = expand(-dy1, -ey1, dx2, ex2)?;
    Some([
        p.0, p.1, p.2, p.3, p.4, p.5, p.6, p.7, q.0, q.1, q.2, q.3, q.4, q.5, q.6, q.7,
    ])
}

/// The sign of (b − a) × (c − a): 1 when `a`, `b`, `c` turn counter-clockwise, −1 clockwise, 0
/// when they lie on a line.  Exact: the sign of the real determinant, whatever the doubles round
/// to.  `None` under `orient2_terms`'s conditions, so never for coordinates that are finite and
/// zero or between `2^-400` and `2^400` in size.
pub fn orient2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<i8>
{
    let terms = orient2_terms(a, b, c)?;
    signs::sign_of_sum(&terms)
}

// ---- three dimensions

/// The coordinates of `q − p`, each as a difference and its error: `None` unless each is exact.
fn diffs(p: [f64; 3], q: [f64; 3]) -> Option<(f64, f64, f64, f64, f64, f64)>
{
    let (px, py, pz) = (p[0], p[1], p[2]);
    let (qx, qy, qz) = (q[0], q[1], q[2]);
    let (x, xe) = exact::two_diff_checked(qx, px)?;
    let (y, ye) = exact::two_diff_checked(qy, py)?;
    let (z, ze) = exact::two_diff_checked(qz, pz)?;
    Some((x, xe, y, ye, z, ze))
}

/// `expand` as an array: the eight doubles of `(x + xe)(y + ye)`.
fn pair(x: f64, xe: f64, y: f64, ye: f64) -> Option<[f64; 8]>
{
    let (p0, p1) = exact::two_product_checked(x, y)?;
    let (p2, p3) = exact::two_product_checked(x, ye)?;
    let (p4, p5) = exact::two_product_checked(xe, y)?;
    let (p6, p7) = exact::two_product_checked(xe, ye)?;
    Some([p0, p1, p2, p3, p4, p5, p6, p7])
}

/// Pushes onto `out` each term's products with `z` and with `ze`, each as the rounded product and
/// its error: `false`, with `out` part done, unless each product is exact.
fn scale_onto(out: &mut Vec<f64>, terms: &[f64], z: f64, ze: f64) -> bool
{
    for &t in terms {
        let Some((p, e)) = exact::two_product_checked(t, z) else {
            return false;
        };
        out.push(p);
        out.push(e);
        let Some((p, e)) = exact::two_product_checked(t, ze) else {
            return false;
        };
        out.push(p);
        out.push(e);
    }
    true
}

/// Pushes onto `out` the 32 doubles of `(x + xe)(y + ye)(z + ze)`.
fn triple(out: &mut Vec<f64>, x: f64, xe: f64, y: f64, ye: f64, z: f64, ze: f64) -> bool
{
    let Some(r) = pair(x, xe, y, ye) else {
        return false;
    };
    scale_onto(out, &r, z, ze)
}

/// 192 doubles whose exact sum is det[b − a; c − a; d − a]: six triple products of the
/// differences, each with the sign of its term carried by its first factor.
/// `None` when a coordinate or an intermediate is outside the range where every step is exact;
/// never when each coordinate is finite and zero or between `2^-190` and `2^190` in size.
pub fn orient3_terms(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> Option<Vec<f64>>
{
    let u = diffs(a, b)?;
    let v = diffs(a, c)?;
    let w = diffs(a, d)?;
    let mut out = Vec::new();
    // bx (cy dz − cz dy) + by (cz dx − cx dz) + bz (cx dy − cy dx)
    if !triple(&mut out, u.0, u.1, v.2, v.3, w.4, w.5) {
        return None;
    }
    if !triple(&mut out, -u.0, -u.1, v.4, v.5, w.2, w.3) {
        return None;
    }
    if !triple(&mut out, u.2, u.3, v.4, v.5, w.0, w.1) {
        return None;
    }
    if !triple(&mut out, -u.2, -u.3, v.0, v.1, w.4, w.5) {
        return None;
    }
    if !triple(&mut out, u.4, u.5, v.0, v.1, w.2, w.3) {
        return None;
    }
    if !triple(&mut out, -u.4, -u.5, v.2, v.3, w.0, w.1) {
        return None;
    }
    Some(out)
}

/// The sign of det[b − a; c − a; d − a]: positive when `d` lies on the side of the plane `abc`
/// that (b − a) × (c − a) points to.  Exact.  `None` outside the range where every step is exact,
/// so never for coordinates that are finite and zero or between `2^-190` and `2^190` in size.
pub fn orient3(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> Option<i8>
{
    let terms = orient3_terms(a, b, c, d)?;
    signs::sign_of_sum(&terms)
}

// ---- the circle

/// The coordinates of `q − p` in the plane, each as a difference and its error: `None` unless each
/// is exact.
fn diffs2(p: [f64; 2], q: [f64; 2]) -> Option<(f64, f64, f64, f64)>
{
    let (px, py) = (p[0], p[1]);
    let (qx, qy) = (q[0], q[1]);
    let (x, xe) = exact::two_diff_checked(qx, px)?;
    let (y, ye) = exact::two_diff_checked(qy, py)?;
    Some((x, xe, y, ye))
}

/// Pushes onto `out` the eight doubles of `(x + xe)(y + ye)`: `false`, with `out` part done,
/// unless each product is exact.
fn pair_onto(out: &mut Vec<f64>, x: f64, xe: f64, y: f64, ye: f64) -> bool
{
    let Some((p0, p1)) = exact::two_product_checked(x, y) else {
        return false;
    };
    let Some((p2, p3)) = exact::two_product_checked(x, ye) else {
        return false;
    };
    let Some((p4, p5)) = exact::two_product_checked(xe, y) else {
        return false;
    };
    let Some((p6, p7)) = exact::two_product_checked(xe, ye) else {
        return false;
    };
    out.push(p0);
    out.push(p1);
    out.push(p2);
    out.push(p3);
    out.push(p4);
    out.push(p5);
    out.push(p6);
    out.push(p7);
    true
}

/// Pushes onto `out` the product of `x` with each of `ys`, as the rounded product and its error:
/// `false`, with `out` part done, unless each product is exact.
fn scale_by(out: &mut Vec<f64>, ys: &[f64], x: f64) -> bool
{
    for &y in ys {
        let Some((p, e)) = exact::two_product_checked(x, y) else {
            return false;
        };
        out.push(p);
        out.push(e);
    }
    true
}

/// Pushes onto `out` the product of each of `xs` with each of `ys`, two doubles a product: their
/// sum is the sum of `xs` times the sum of `ys`.
fn product_onto(out: &mut Vec<f64>, xs: &[f64], ys: &[f64]) -> bool
{
    for &x in xs {
        if !scale_by(out, ys, x) {
            return false;
        }
    }
    true
}

/// Pushes onto `out` the 512 doubles of `((x + xe)² + (y + ye)²) ((u + ue)(v + ve) + (w + we)(z +
/// ze))`: two lists of sixteen pieces, multiplied out.
fn group(
    out: &mut Vec<f64>,
    x: f64, xe: f64, y: f64, ye: f64,
    u: f64, ue: f64, v: f64, ve: f64, w: f64, we: f64, z: f64, ze: f64,
) -> bool
{
    let mut lift = Vec::new();
    if !pair_onto(&mut lift, x, xe, x, xe) {
        return false;
    }
    if !pair_onto(&mut lift, y, ye, y, ye) {
        return false;
    }
    let mut cross = Vec::new();
    if !pair_onto(&mut cross, u, ue, v, ve) {
        return false;
    }
    if !pair_onto(&mut cross, w, we, z, ze) {
        return false;
    }
    product_onto(out, &lift, &cross)
}

/// 1,536 doubles whose exact sum is the in-circle determinant, with the differences taken from
/// `d`: three groups `|p − d|² ((q − d) × (r − d))`, each the product of two lists of sixteen.
/// `None` when a coordinate or an intermediate is outside the range where every step is exact;
/// never when each coordinate is finite and zero or between `2^-190` and `2^190` in size.
pub fn in_circle_terms(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Option<Vec<f64>>
{
    let u = diffs2(d, a)?;
    let v = diffs2(d, b)?;
    let w = diffs2(d, c)?;
    let mut out = Vec::new();
    // la (bx cy − cx by) + lb (cx ay − ax cy) + lc (ax by − bx ay)
    if !group(&mut out, u.0, u.1, u.2, u.3, v.0, v.1, w.2, w.3, -w.0, -w.1, v.2, v.3) {
        return None;
    }
    if !group(&mut out, v.0, v.1, v.2, v.3, w.0, w.1, u.2, u.3, -u.0, -u.1, w.2, w.3) {
        return None;
    }
    if !group(&mut out, w.0, w.1, w.2, w.3, u.0, u.1, v.2, v.3, -v.0, -v.1, u.2, u.3) {
        return None;
    }
    Some(out)
}

/// Positive when `d` is strictly inside the circle through the counter-clockwise `a`, `b`, `c`,
/// zero on it, negative outside.  Exact.  `None` outside the range where every step is exact, so
/// never for coordinates that are finite and zero or between `2^-190` and `2^190` in size.
pub fn in_circle(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Option<i8>
{
    let terms = in_circle_terms(a, b, c, d)?;
    signs::sign_of_sum(&terms)
}

// ---- the power of a weighted point

/// The coordinates and the weight of `q − p`, each as a difference and its error: `None` unless
/// each is exact.
fn diffs4(p: [f64; 4], q: [f64; 4]) -> Option<(f64, f64, f64, f64, f64, f64, f64, f64)>
{
    let (px, py, pz, pw) = (p[0], p[1], p[2], p[3]);
    let (qx, qy, qz, qw) = (q[0], q[1], q[2], q[3]);
    let (x, xe) = exact::two_diff_checked(qx, px)?;
    let (y, ye) = exact::two_diff_checked(qy, py)?;
    let (z, ze) = exact::two_diff_checked(qz, pz)?;
    let (w, we) = exact::two_diff_checked(qw, pw)?;
    Some((x, xe, y, ye, z, ze, w, we))
}

/// Pushes onto `out` the doubles of `(|l|² + w + we) det[p; q; r]`, with `l`, `p`, `q`, `r` the
/// differences of `diffs4` (their weights unread but `l`'s, which comes negated as `w`, `we`): a
/// list of 26 pieces, the lift, times a list of 192, the cofactor, two doubles a product.
fn term(
    out: &mut Vec<f64>,
    l: (f64, f64, f64, f64, f64, f64, f64, f64),
    w: f64,
    we: f64,
    p: (f64, f64, f64, f64, f64, f64, f64, f64),
    q: (f64, f64, f64, f64, f64, f64, f64, f64),
    r: (f64, f64, f64, f64, f64, f64, f64, f64),
) -> bool
{
    let mut lift = Vec::new();
    if !pair_onto(&mut lift, l.0, l.1, l.0, l.1) {
        return false;
    }
    if !pair_onto(&mut lift, l.2, l.3, l.2, l.3) {
        return false;
    }
    if !pair_onto(&mut lift, l.4, l.5, l.4, l.5) {
        return false;
    }
    lift.push(w);
    lift.push(we);
    // pz (qx ry − rx qy) − qz (px ry − rx py) + rz (px qy − qx py)
    let mut cof = Vec::new();
    if !triple(&mut cof, p.4, p.5, q.0, q.1, r.2, r.3) {
        return false;
    }
    if !triple(&mut cof, -p.4, -p.5, r.0, r.1, q.2, q.3) {
        return false;
    }
    if !triple(&mut cof, -q.4, -q.5, p.0, p.1, r.2, r.3) {
        return false;
    }
    if !triple(&mut cof, q.4, q.5, r.0, r.1, p.2, p.3) {
        return false;
    }
    if !triple(&mut cof, r.4, r.5, p.0, p.1, q.2, q.3) {
        return false;
    }
    if !triple(&mut cof, -r.4, -r.5, q.0, q.1, p.2, p.3) {
        return false;
    }
    product_onto(out, &cof, &lift)
}

/// 39,936 doubles whose exact sum is minus the kernel's `power` determinant, with every difference
/// taken from `e`: four terms, each a lift less its weight times a cofactor.
/// `None` when a coordinate, a weight or an intermediate is outside the range where every step is
/// exact; never when each is finite and zero or between `2^-109` and `2^109` in size.
pub fn power_terms(a: [f64; 4], b: [f64; 4], c: [f64; 4], d: [f64; 4], e: [f64; 4])
    -> Option<Vec<f64>>
{
    let u = diffs4(e, a)?;
    let v = diffs4(e, b)?;
    let w = diffs4(e, c)?;
    let x = diffs4(e, d)?;
    let mut out = Vec::new();
    // −det = (ld − wd)(−abc) + (lc − wc) dab + (lb − wb)(−cda) + (la − wa) bcd: each cofactor's
    // rows ordered to carry its sign, −abc = det[b; a; c] and −cda = det[d; c; a]
    if !term(&mut out, x, -x.6, -x.7, v, u, w) {
        return None;
    }
    if !term(&mut out, w, -w.6, -w.7, x, u, v) {
        return None;
    }
    if !term(&mut out, v, -v.6, -v.7, x, w, u) {
        return None;
    }
    if !term(&mut out, u, -u.6, -u.7, v, w, x) {
        return None;
    }
    Some(out)
}

/// Whether `e` is in conflict with the positively oriented tetrahedron `abcd` of weighted points
/// (x, y, z, weight): 1 when its power with respect to the tetrahedron's orthosphere is negative
/// (inside the sphere, for zero weights), 0 on it, −1 outside.  Exact.  `None` outside the range
/// where every step is exact, so never for coordinates and weights that are finite and zero or
/// between `2^-109` and `2^109` in size.
pub fn power(a: [f64; 4], b: [f64; 4], c: [f64; 4], d: [f64; 4], e: [f64; 4]) -> Option<i8>
{
    let terms = power_terms(a, b, c, d, e)?;
    signs::sign_of_sum(&terms)
}
