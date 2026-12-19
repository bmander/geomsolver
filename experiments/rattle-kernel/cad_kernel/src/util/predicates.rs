//! Exact orientation and power tests, filtered: the determinant is evaluated in floating point
//! with a bound on its rounding error proportional to its permanent (the same expression over
//! absolute values), and only a value inside that bound is re-evaluated exactly in expansions.
//! The orientation bound is Shewchuk's `o3derrboundA`; the power test's is his insphere bound
//! doubled for the weight difference in each lifted coordinate.
//!
//! What an exact evaluation has to answer is stated and proved in `proved`: the sign of the real
//! determinant.  The expansions answer here, at a tenth to a thirtieth of its cost, and with
//! debug assertions their answers are held to the proved one (`held`).
use super::expansion::Expansion;
use super::proved;

type P = [f64;3];

const EPS: f64 = f64::EPSILON*0.5; // 2^-53
const ORIENT_BOUND: f64 = (7.+56.*EPS)*EPS;
const POWER_BOUND: f64 = (32.+512.*EPS)*EPS;

thread_local! {
    static EXACT_CALLS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// Exact evaluations made so far on this thread, for a caller measuring how often the filter
/// fails: per thread, so tests running beside each other do not count each other's calls.
pub fn exact_calls() -> u64 { EXACT_CALLS.with(|c| c.get()) }

fn count_exact() { EXACT_CALLS.with(|c| c.set(c.get()+1)); }

fn sign(v: f64) -> i8 { if v > 0. { 1 } else if v < 0. { -1 } else { 0 } }

/// How many of a thread's first exact evaluations are held to the proved predicate with debug
/// assertions, and one in how many after: every one would make a triangulation of a lattice,
/// which asks hundreds of thousands, some twenty-five times slower.
const HELD: u64 = 256;

/// The expansions' sign.  With debug assertions it is held to the proved predicate's, wherever
/// that has an answer (it has none outside its range), for a thread's first `HELD` exact
/// evaluations and every `HELD`th after.
fn held(expanded: i8,proved: impl Fn() -> Option<i8>) -> i8 {
    if cfg!(debug_assertions) {
        let nth = exact_calls();
        if nth <= HELD || nth.is_multiple_of(HELD) {
            if let Some(sign) = proved() {
                assert!(sign == expanded,
                    "an exact predicate's sign is {expanded} and the proved one's is {sign}");
            }
        }
    }
    expanded
}

/// The sign of `det[b − a; c − a; d − a]`: positive when `d` lies on the side of the plane
/// `abc` that `(b − a) × (c − a)` points to.
pub fn orient(a: P,b: P,c: P,d: P) -> i8 {
    let [bx,by,bz] = [b[0]-a[0],b[1]-a[1],b[2]-a[2]];
    let [cx,cy,cz] = [c[0]-a[0],c[1]-a[1],c[2]-a[2]];
    let [dx,dy,dz] = [d[0]-a[0],d[1]-a[1],d[2]-a[2]];
    let (m0,m1,m2) = (cy*dz-cz*dy,cz*dx-cx*dz,cx*dy-cy*dx);
    let det = bx*m0+by*m1+bz*m2;
    let permanent = bx.abs()*((cy*dz).abs()+(cz*dy).abs())+by.abs()*((cz*dx).abs()+(cx*dz).abs())
        +bz.abs()*((cx*dy).abs()+(cy*dx).abs());
    let bound = ORIENT_BOUND*permanent;
    if det > bound || -det > bound { return sign(det); }
    orient_exact(a,b,c,d)
}

pub fn orient_exact(a: P,b: P,c: P,d: P) -> i8 {
    count_exact();
    let row = |p: P| [0,1,2].map(|k| Expansion::diff(p[k],a[k]));
    held(det3(&row(b),&row(c),&row(d)).sign(),|| proved::orient3(a,b,c,d))
}

fn det3(r0: &[Expansion;3],r1: &[Expansion;3],r2: &[Expansion;3]) -> Expansion {
    let m0 = r1[1].mul(&r2[2]).sub(&r1[2].mul(&r2[1]));
    let m1 = r1[2].mul(&r2[0]).sub(&r1[0].mul(&r2[2]));
    let m2 = r1[0].mul(&r2[1]).sub(&r1[1].mul(&r2[0]));
    r0[0].mul(&m0).add(&r0[1].mul(&m1)).add(&r0[2].mul(&m2))
}

/// A point with a weight: its power at `x` is `|x − p|² − w`.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Weighted { pub p: P,pub w: f64 }

/// Whether `e` is in conflict with the positively oriented tetrahedron `abcd`: +1 when its
/// power with respect to the tetrahedron's orthosphere is negative (inside, for zero weights),
/// 0 on it, −1 outside. The sign of the lifted determinant with rows
/// `(p − e, |p − e|² − (w − w_e))`, which is negative for a point inside.
pub fn power(a: Weighted,b: Weighted,c: Weighted,d: Weighted,e: Weighted) -> i8 {
    // Shewchuk's insphere layout: six 2×2 minors of the x, y columns shared by the four 3×3
    // cofactors of the lifted column.
    let (ax,ay,az) = (a.p[0]-e.p[0],a.p[1]-e.p[1],a.p[2]-e.p[2]);
    let (bx,by,bz) = (b.p[0]-e.p[0],b.p[1]-e.p[1],b.p[2]-e.p[2]);
    let (cx,cy,cz) = (c.p[0]-e.p[0],c.p[1]-e.p[1],c.p[2]-e.p[2]);
    let (dx,dy,dz) = (d.p[0]-e.p[0],d.p[1]-e.p[1],d.p[2]-e.p[2]);
    let (ab,bc,cd) = (ax*by-bx*ay,bx*cy-cx*by,cx*dy-dx*cy);
    let (da,ac,bd) = (dx*ay-ax*dy,ax*cy-cx*ay,bx*dy-dx*by);
    let abc = az*bc-bz*ac+cz*ab;
    let bcd = bz*cd-cz*bd+dz*bc;
    let cda = cz*da+dz*ac+az*cd;
    let dab = dz*ab+az*bd+bz*da;
    let (wa,wb,wc,wd) = (a.w-e.w,b.w-e.w,c.w-e.w,d.w-e.w);
    let (la,lb,lc,ld) = (ax*ax+ay*ay+az*az,bx*bx+by*by+bz*bz,cx*cx+cy*cy+cz*cz,dx*dx+dy*dy+dz*dz);
    let det = ((ld-wd)*abc-(lc-wc)*dab)+((lb-wb)*cda-(la-wa)*bcd);
    let m = |p: f64,q: f64,r: f64,s: f64| (p*q).abs()+(r*s).abs();
    let (abm,bcm,cdm) = (m(ax,by,bx,ay),m(bx,cy,cx,by),m(cx,dy,dx,cy));
    let (dam,acm,bdm) = (m(dx,ay,ax,dy),m(ax,cy,cx,ay),m(bx,dy,dx,by));
    let permanent = (cdm*bz.abs()+bdm*cz.abs()+bcm*dz.abs())*(la+wa.abs())
        +(dam*cz.abs()+acm*dz.abs()+cdm*az.abs())*(lb+wb.abs())
        +(abm*dz.abs()+bdm*az.abs()+dam*bz.abs())*(lc+wc.abs())
        +(bcm*az.abs()+acm*bz.abs()+abm*cz.abs())*(ld+wd.abs());
    let bound = POWER_BOUND*permanent;
    if det > bound || -det > bound { return -sign(det); }
    power_exact(a,b,c,d,e)
}

pub fn power_exact(a: Weighted,b: Weighted,c: Weighted,d: Weighted,e: Weighted) -> i8 {
    count_exact();
    let rows: Vec<([Expansion;3],Expansion)> = [a,b,c,d].iter().map(|q| {
        let x = [0,1,2].map(|k| Expansion::diff(q.p[k],e.p[k]));
        let lift = x[0].mul(&x[0]).add(&x[1].mul(&x[1])).add(&x[2].mul(&x[2]))
            .sub(&Expansion::diff(q.w,e.w));
        (x,lift)
    }).collect();
    let mut det = Expansion::default();
    for i in 0..4 {
        let r: Vec<&[Expansion;3]> = (0..4).filter(|&j| j != i).map(|j| &rows[j].0).collect();
        let term = rows[i].1.mul(&det3(r[0],r[1],r[2]));
        det = if i % 2 == 0 { det.sub(&term) } else { det.add(&term) };
    }
    let q = |x: Weighted| [x.p[0],x.p[1],x.p[2],x.w];
    held(-det.sign(),|| proved::power(q(a),q(b),q(c),q(d),q(e)))
}

/* -- in the plane (#510 S2) -------------------------------------------------------------------- */

type Q = [f64;2];

const ORIENT2_BOUND: f64 = (3.+16.*EPS)*EPS;
const IN_CIRCLE_BOUND: f64 = (10.+96.*EPS)*EPS;

/// The sign of `(b − a) × (c − a)`: positive when `a`, `b`, `c` turn counter-clockwise.
pub fn orient2(a: Q,b: Q,c: Q) -> i8 {
    let (l,r) = ((b[0]-a[0])*(c[1]-a[1]),(b[1]-a[1])*(c[0]-a[0]));
    let det = l-r;
    let bound = ORIENT2_BOUND*(l.abs()+r.abs());
    if det > bound || -det > bound { return sign(det); }
    orient2_exact(a,b,c)
}

/// `orient2` with no filter.
pub fn orient2_exact(a: Q,b: Q,c: Q) -> i8 {
    count_exact();
    let sign = Expansion::diff(b[0],a[0]).mul(&Expansion::diff(c[1],a[1]))
        .sub(&Expansion::diff(b[1],a[1]).mul(&Expansion::diff(c[0],a[0]))).sign();
    held(sign,|| proved::orient2(a,b,c))
}

/// Positive when `d` is strictly inside the circle through the counter-clockwise `a`, `b`, `c`,
/// zero on it, negative outside: Shewchuk's incircle, filtered.
pub fn in_circle(a: Q,b: Q,c: Q,d: Q) -> i8 {
    let (ax,ay,bx,by,cx,cy) = (a[0]-d[0],a[1]-d[1],b[0]-d[0],b[1]-d[1],c[0]-d[0],c[1]-d[1]);
    let (la,lb,lc) = (ax*ax+ay*ay,bx*bx+by*by,cx*cx+cy*cy);
    let det = la*(bx*cy-cx*by)+lb*(cx*ay-ax*cy)+lc*(ax*by-bx*ay);
    let permanent = la*((bx*cy).abs()+(cx*by).abs())+lb*((cx*ay).abs()+(ax*cy).abs())
        +lc*((ax*by).abs()+(bx*ay).abs());
    let bound = IN_CIRCLE_BOUND*permanent;
    if det > bound || -det > bound { return sign(det); }
    in_circle_exact(a,b,c,d)
}

/// `in_circle` with no filter.
pub fn in_circle_exact(a: Q,b: Q,c: Q,d: Q) -> i8 {
    count_exact();
    let e = |x: f64,y: f64| Expansion::diff(x,y);
    let (ax,ay,bx,by,cx,cy) = (e(a[0],d[0]),e(a[1],d[1]),e(b[0],d[0]),e(b[1],d[1]),e(c[0],d[0]),
                               e(c[1],d[1]));
    let sq = |x: &Expansion,y: &Expansion| x.mul(x).add(&y.mul(y));
    let cr = |x1: &Expansion,y1: &Expansion,x2: &Expansion,y2: &Expansion|
        x1.mul(y2).sub(&x2.mul(y1));
    let sign = sq(&ax,&ay).mul(&cr(&bx,&by,&cx,&cy)).add(&sq(&bx,&by).mul(&cr(&cx,&cy,&ax,&ay)))
        .add(&sq(&cx,&cy).mul(&cr(&ax,&ay,&bx,&by))).sign();
    held(sign,|| proved::in_circle(a,b,c,d))
}
