//! **A sheet's inverse of a point on it is that point's parameters, and a net's offset at a pole
//! is the offset of its pole** (contract/geometry.md, `geom::net_inverse`, `Surface::Offset`;
//! #993 stage 1): a rational net had no index of its spans, and its foot was the first Newton's
//! method settled from a pole's Greville point — a foot on the domain's edge among them, a whole
//! turn of a turned skew line read 0.3 mm off a point lying on it. Held on rational nets of whole
//! turns — a skew line's (a hyperboloid), a sphere's meridian's (two rows of poles) — at points
//! spread over them, by the seam and the poles, read cold; and a ball's net offset is the ball.
use cad_kernel::geom::{Curve, Frame, Surface, V};
use cad_kernel::nurbs::{BSpline, Net};
use cad_kernel::step_read::geometry::turned;
use cad_kernel::util::space::{add, cross, distance, norm, scale, unit};
use cad_kernel::util::warm::fresh;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};
use std::sync::Arc;

/// A curve turned once about the world's `z` as its rational net.
fn turned_net(c: BSpline) -> Arc<Net> { Arc::new(turned(&Frame::WORLD, &Curve::BSpline(Arc::new(c)), [0., TAU], 0.).unwrap()) }

/// A skew line, `(3, 0, 0) + t (0, 1, 2)` over `t ∈ [−4, 4]`, turned: a hyperboloid of one sheet.
fn hyperboloid() -> Arc<Net> {
    turned_net(BSpline::new(1, vec![0., 0., 1., 1.], vec![[3., -4., -8.], [3., 4., 8.]]).unwrap())
}

/// The half circle of radius `r` from the south pole to the north, two rational quarters, turned:
/// a ball's net, its first and last rows of poles each one point.
fn ball(r: f64) -> Arc<Net> {
    let poles = vec![[0., 0., -r], [r, 0., -r], [r, 0., 0.], [r, 0., r], [0., 0., r]];
    turned_net(BSpline::rational(2, vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.], poles, vec![1., FRAC_1_SQRT_2, 1., FRAC_1_SQRT_2, 1.]).unwrap())
}

/// The parameters points are read at: a grid across the domain, its ends and the seam's sides a
/// hair in, by the poles too.
fn spread(n: &Net) -> Vec<[f64; 2]> {
    let [[u0, u1], [v0, v1]] = n.domain();
    let at = |a: f64, z: f64| -> Vec<f64> {
        let w = z - a;
        let mut out: Vec<f64> = (0..=12).map(|k| a + w * k as f64 / 12.).collect();
        out.extend([1e-9, 1e-6, 1e-3, 0.0371, 0.5137, 0.9629, 1. - 1e-3, 1. - 1e-6, 1. - 1e-9].map(|f| a + w * f));
        out
    };
    at(u0, u1).iter().flat_map(|&u| at(v0, v1).into_iter().map(move |v| [u, v])).collect()
}

/// **A point on a rational net is read back to itself**: `Surface::inverse` of each point spread
/// over the sheet, read in an order that leaves no warm start near it, is a foot within 1e-9 of it.
#[test]
fn a_point_on_a_rational_net_is_read_back_to_itself() {
    for (name, n) in [("hyperboloid", hyperboloid()), ("ball", ball(5.))] {
        let s = Surface::BSpline(Frame::WORLD, n.clone());
        let uvs = spread(&n);
        let mut worst = (0f64, [0.; 2]);
        // each point read after one far across the sheet, so the last foot is no start near it
        for (k, &uv) in uvs.iter().enumerate() {
            let far = uvs[(k + uvs.len() / 2) % uvs.len()];
            let _ = s.inverse(n.point(far[0], far[1]));
            let p = n.point(uv[0], uv[1]);
            let back = s.inverse(p);
            let off = distance(n.point(back[0], back[1]), p);
            if off > worst.0 { worst = (off, uv); }
        }
        eprintln!("{name}: {} points, the farthest read {:e} off at {:?}", uvs.len(), worst.0, worst.1);
        assert!(worst.0 <= 1e-9, "{name}: a point at {:?} on it read {:e} off", worst.1, worst.0);
    }
}

/// **A ball's net offset is the ball of the radius grown**: `S + d N` at every point of it, its
/// poles too — where the normal is the limit of the normals along the rows approaching it — stands
/// `r + d` from the centre, along the ball's own normal there.
#[test]
fn a_balls_net_offset_is_a_ball() {
    let (r, d) = (5., 1.5);
    let n = ball(r);
    let s = Surface::Offset(Frame::WORLD, n.clone(), d);
    let [[u0, u1], [v0, v1]] = n.domain();
    let mut worst = 0f64;
    for i in 0..=16 {
        for j in 0..=16 {
            let uv = [u0 + (u1 - u0) * i as f64 / 16., v0 + (v1 - v0) * j as f64 / 16.];
            let q = s.point(uv);
            let p = n.point(uv[0], uv[1]);
            let out: V = std::array::from_fn(|k| p[k] * (r + d) / r);
            worst = worst.max(distance(q, out));
            assert!((norm(q) - (r + d)).abs() <= 1e-9, "{uv:?}: {q:?} stands {} from the centre", norm(q));
        }
    }
    assert!(worst <= 1e-9, "an offset point {worst:e} off the ball's");
    // the poles themselves: the south pole grown to (0, 0, −(r + d)), the north to (0, 0, r + d)
    for (v, z) in [(v0, -(r + d)), (v1, r + d)] {
        for u in [u0, 0.3 * PI, u1] {
            let (q, _, qv) = s.d1([u, v]);
            assert!(distance(q, [0., 0., z]) <= 1e-9, "the pole at v = {v}, u = {u}: {q:?}");
            // its rate along the meridian the ball's grown with it (carried to the pole, O(h²))
            let (_, _, pv) = n.d1(u, v);
            let grown: V = std::array::from_fn(|k| pv[k] * (r + d) / r);
            assert!(distance(qv, grown) <= 1e-6 * norm(grown), "the pole's rate at u = {u}: {qv:?}, the ball's grown {grown:?}");
        }
    }
}

/// **A point's foot on a sheet, sought near a hint, is the same whatever was sought before**
/// (`Surface::inverse_near`; benchy's face #27487, #993 stage 1). A sheet folded back on itself, its
/// two layers 2e-4 apart — as a fitted sheet's crumpled corner comes back within 1e-4 of its own
/// point — and a point lying on the lower layer, sought from a hint on the upper: Newton's method
/// settles on the upper, 2e-4 off, and the whole sheet is searched. That search started from the
/// last foot the thread found and kept it where it lay within a thousandth of the point's size of
/// the sheet, so the point read 2e-4 off on the upper layer after a point there was asked and on
/// itself otherwise: benchy's corner vertex, read on itself by one edge's walk and 9.5e-5 off by
/// the next's, broke its loop in parameters. It reads on itself both ways.
#[test]
fn a_points_foot_near_a_hint_does_not_depend_on_what_was_asked_before() {
    // a U turn in `v` (x out to 2 and back at a height of 2e-4), carried along `y` in `u`
    let h = 2e-4;
    let row = |y: f64| vec![[0., y, 0.], [2., y, 0.], [2.5, y, 0.5 * h], [2., y, h], [0., y, h]];
    let n = Arc::new(Net::of(1,2,vec![0., 0., 1., 1.],vec![0., 0., 0., 0.4, 0.6, 1., 1., 1.],vec![row(0.), row(1.)],None));
    n.check().unwrap();
    let s = Surface::BSpline(Frame::WORLD, n.clone());
    // the point on the lower layer, the hint above it on the upper
    let (below, above) = ([0.5, 0.1], [0.5, 0.9]);
    let (p, q) = (n.point(below[0], below[1]), n.point(above[0], above[1]));
    assert!(distance(p, q) > 0.5 * h && distance(p, q) < 1.5 * h, "the layers stand {:e} apart", distance(p, q));
    // sought after the upper layer's own point, its foot the thread's last, and again after the
    // lower's
    let up = n.point(0.5, 0.92);
    let read = s.inverse(up);
    assert!(distance(n.point(read[0], read[1]), up) <= 1e-12, "the upper layer's point read off it");
    let warm = s.inverse_near(p, above);
    let _ = s.inverse(n.point(0.5, 0.08));
    let after = s.inverse_near(p, above);
    for (when, uv) in [("after a point on the upper layer", warm), ("after a point on the lower", after)] {
        let off = distance(n.point(uv[0], uv[1]), p);
        assert!(off <= 1e-12, "{when}: the point read {off:e} off, at {uv:?}");
    }
}

/// **A foot from a hint is not held at a knot where the sheet's rate stops** (`geom::net_newton`;
/// #1161). A sheet run on past its last row from that row again — its next pole the row itself,
/// as benchy's well wall was, straight on along its tangent — stands still in `u` along the knot:
/// its rate there is nothing on the run-on's side. Newton's method from a hint on the run-on,
/// for a point whose foot lies just short of the knot, walked down to the knot and stood there,
/// where the gap is square to no rate the run-on has, and gave it as the foot 0.01 off the true one:
/// a meeting's point pulled onto that foot slid along the meeting, and the curve fitted through
/// it folded back on itself. It goes on across the knot to the foot.
#[test]
fn a_foot_from_a_hint_is_not_held_where_the_sheet_stands_still() {
    // `x` runs to 3 at the knot, then on from the row repeated
    let row = |x: f64| vec![[x, 0., 0.], [x, 1., 0.]];
    let rows = [0., 1., 2., 3., 3., 3.5, 4.].map(row).to_vec();
    let k = 0.977861293688;
    let knots = vec![0., 0., 0., 0., k, k, k, 2., 2., 2., 2.];
    let n = Arc::new(Net::of(3, 1, knots, vec![0., 0., 1., 1.], rows, None));
    n.check().unwrap();
    let s = Surface::BSpline(Frame::WORLD, n.clone());
    // the run-on's rate at the knot is nothing, the span's before it some 3
    let (_, before, _) = n.d1(k - 1e-9, 0.5);
    let (_, after, _) = n.d1(k, 0.5);
    assert!(norm(before) > 2.9 && norm(after) < 1e-6, "rates {} and {}", norm(before), norm(after));
    // (from along the run-on, and from a hair past the knot, where Newton's method comes to rest)
    let hints = [(2.99, 1.5), (2.97, 1.9), (2.999, 1.2), (2.99, k + 1e-12), (2.9, k + 1e-12), (2.99, k + 1e-9)];
    for (x, hint) in hints {
        let p = [x, 0.4, 0.02];
        let uv = s.foot_from(p, [hint, 0.6]).expect("a foot");
        let foot = n.point(uv[0], uv[1]);
        assert!(distance(foot, [x, 0.4, 0.]) <= 1e-9, "the foot of {p:?} from u = {hint} read at {uv:?}, {foot:?}");
    }
}

/// **An offset's foot from a hint is not held where its sheet stands still** (#1161): a point's
/// foot on a sheet's offset is its foot on the sheet's continuation (`continued_foot`), found by
/// Newton's method from a hint as the sheet's own is, and was held at the knot past which the
/// sheet runs on from its last row of poles given again, its rate there nothing, as the sheet's
/// own was (`a_foot_from_a_hint_is_not_held_where_the_sheet_stands_still`): 0.01 off the true foot,
/// for a point 0.6 off the sheet just short of the knot — where the well walls of #3DBenchy's bow
/// stand still, their offsets carrying the ball of the round down the walls' crease. It goes on
/// across the knot to the foot.
#[test]
fn an_offsets_foot_from_a_hint_is_not_held_where_the_sheet_stands_still() {
    let row = |x: f64| vec![[x, 0., 0.], [x, 1., 0.]];
    let rows = [0., 1., 2., 3., 3., 3.5, 4.].map(row).to_vec();
    let k = 0.977861293688;
    let knots = vec![0., 0., 0., 0., k, k, k, 2., 2., 2., 2.];
    let n = Arc::new(Net::of(3, 1, knots, vec![0., 0., 1., 1.], rows, None));
    let d = 0.6;
    let s = Surface::Offset(Frame::WORLD, n.clone(), d);
    let hints = [(2.99, 1.5), (2.97, 1.9), (2.999, 1.2), (2.99, k + 1e-12), (2.9, k + 1e-12), (2.99, k + 1e-9)];
    for (x, hint) in hints {
        let p = [x, 0.4, 0.62];
        let uv = s.foot_from(p, [hint, 0.6]).expect("a foot");
        let foot = n.point(uv[0], uv[1]);
        assert!(distance(foot, [x, 0.4, 0.]) <= 1e-9, "the foot of {p:?} from u = {hint} read at {uv:?}, {foot:?}");
    }
}

/// **A point's distance from an offset is read from its foot on the offset's own side**
/// (`Surface::Offset`'s `implicit`, #1161): a point on the offset stands `d` off the sheet along
/// its normal. Its foot is sought first from the thread's last foot on the sheet, kept where it
/// stands `d` off — and it was kept `d` off on either side, so a point on the offset beside a second
/// layer of the sheet a hair farther, the point standing on that layer's other side, read `2d` off
/// its own offset after a point near that layer was read. #3DBenchy's well walls run on past the
/// stem, each round under the other's: a ball's centre on both walls' offsets read 1.2 off one of
/// them from a foot along the run-on, the march of the two offsets' meeting stepped onto a second
/// branch 1.4 away, and the round down the bow's crease rolled off its own meeting. A sheet
/// spiralling in `u` (a layer at `z = 0`, round over a layer at 2.4 and back under it to one at
/// 1.202, each turn two rational quarters, carried along `y`), and points 0.6 above its first
/// layer, each read after a point 0.5 under its third: on the offset, 0 off.
#[test]
fn a_points_distance_from_an_offset_is_read_on_the_offsets_side() {
    let (d, top, third) = (0.6, 2.4, 1.202);
    let (r1, r2) = (top / 2., (top - third) / 2.);
    let w = FRAC_1_SQRT_2;
    let profile: [([f64; 2], f64); 15] = [
        ([0., 0.], 1.), ([1., 0.], 1.), ([2., 0.], 1.),
        ([2. + r1, 0.], w), ([2. + r1, r1], 1.), ([2. + r1, top], w), ([2., top], 1.),
        ([1., top], 1.), ([0., top], 1.),
        ([-r2, top], w), ([-r2, top - r2], 1.), ([-r2, third], w), ([0., third], 1.),
        ([1., third], 1.), ([2., third], 1.),
    ];
    let rows = profile.iter().map(|&([x, z], _)| vec![[x, 0., z], [x, 1., z]]).collect();
    let weights = profile.iter().map(|&(_, w)| vec![w, w]).collect();
    let knots = vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 5., 5., 6., 6., 7., 7., 7.];
    let n = Arc::new(Net::of(2, 1, knots, vec![0., 0., 1., 1.], rows, Some(weights)));
    n.check().unwrap();
    let s = Surface::Offset(Frame::WORLD, n.clone(), d);
    // (the first layer's normal and the third's both up: the point stands on the third's other side)
    for x in [0.3, 0.8, 1., 1.4, 1.7] {
        let _ = s.implicit([x, 0.5, third + 0.5]);
        let p = [x, 0.5, d];
        let off = s.implicit(p);
        assert!(off.abs() <= 1e-9, "the point {p:?} on the offset read {off:e} off it");
    }
}

/// **A sheet's point is `d1`'s and `d2`'s, to the bit** (`Net::point`, which reads no rate): each
/// way of any degree, in a clamped Bézier span or among many, weighted or not, inside the domain, on
/// a knot, at its corners and past its edge, where each reads the edge's.
#[test]
fn a_nets_point_is_its_rates_own_to_the_bit() {
    let mut rng = cad_kernel::util::rng::Rng::new(7);
    let mut draw = || rng.next();
    let knots = |p: usize,spans: usize| -> Vec<f64> {
        let mut k = vec![0.;p+1];
        k.extend((1..spans).map(|i| i as f64/spans as f64));
        k.extend(vec![1.;p+1]);
        k
    };
    for (du,dv,spans) in [(1,1,1),(3,3,1),(3,2,7),(2,3,4),(3,5,3),(7,1,2),(11,3,2)] {
        for weighted in [false,true] {
            let (nu,nv) = (du+spans,dv+spans);
            let poles: Vec<Vec<[f64;3]>> = (0..nu).map(|i| (0..nv).map(|j|
                [40.*i as f64/nu as f64+draw(),30.*j as f64/nv as f64+draw(),5.*draw()]).collect()).collect();
            let weights = weighted.then(|| (0..nu).map(|_| (0..nv).map(|_| 0.5+draw()).collect()).collect());
            let net = Net::of(du,dv,knots(du,spans),knots(dv,spans),poles,weights);
            let mut at = vec![[0.,0.],[1.,1.],[0.,1.],[1./spans as f64,0.3],[-0.2,0.4],[0.6,1.7]];
            at.extend((0..40).map(|_| [draw(),draw()]));
            for [u,v] in at {
                let point = net.point(u,v).map(f64::to_bits);
                assert_eq!(point,net.d1(u,v).0.map(f64::to_bits),"degrees {du}, {dv} at {u}, {v}");
                assert_eq!(point,net.d2(u,v)[0].map(f64::to_bits),"degrees {du}, {dv} at {u}, {v}");
            }
        }
    }
}

/// **A foot on a sheet's continuation is a foot, or none is given** (`geom::continued_foot`):
/// Newton's method from a start across a tight bend can go round without settling, and where it
/// stood when its steps ran out was given as the foot. A ball's centre on the offset of #3DBenchy's
/// well's wall, sought from a foot at the wall's top, was given one past the wall's bottom edge from
/// which it stood 0.6023 off, 0.6014 of it along the normal; that was within the slack a thread's
/// last foot is believed by, so the centre was moved 0.024 along the crease, and the round's spine
/// folded back on itself. A wall bending into its floor, its offset past its bend's own radius and
/// short of it: from every start up the wall, each foot given has the point along the normal there.
#[test]
fn a_foot_on_a_sheets_continuation_is_one_or_none() {
    let dot = |a: V, b: V| a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    let along = |a: V, b: V| dot(a, b).abs()/norm(b);
    for (size, d) in [(0.7, 0.6), (0.5, 0.4), (0.7, 0.4), (0.7, -0.6)] {
        let row = |x: f64, y: f64| vec![[x, y, size], [x, y, 0.], [x, y+size, 0.]];
        let n = Arc::new(Net::of(3, 2, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![0., 0., 0., 1., 1., 1.],
            vec![row(0., 0.), row(1., 0.2), row(2., 0.2), row(3., 0.)], None));
        n.check().unwrap();
        let s = Surface::Offset(Frame::WORLD, n, d);
        let mut given = 0;
        for i in 1..10 { for j in 0..=40 { for k in 0..=20 {
            let (u, at, from) = (0.1*i as f64, 0.025*j as f64, 0.05*k as f64);
            let p = s.point([u, at]);
            let Some(foot) = s.foot_from(p, [u, from]) else { continue };
            given += 1;
            let (o, ou, ov) = s.d1(foot);
            let e = [p[0]-o[0], p[1]-o[1], p[2]-o[2]];
            let aside = along(e, ou).max(along(e, ov));
            assert!(aside <= 1e-6, "size {size}, {d} off: {p:?} from {from} was given {foot:?}, {aside:e} aside of it");
        } } }
        assert!(given > 7000, "size {size}, {d} off: {given} feet of 7749");
    }
}

/// **A point on a sheet beside a corner it all but folds at is read there** (`geom::net_search`,
/// `Stood`; #1104). At a corner where the sheet's two rates run along one line, Newton's method comes
/// to the foot and does not settle: the gap, `7e-11`, is near the coordinates' rounding, a hair of
/// which turns the next step, and the gap from square. From every start it was thrown away
/// so, and the first foot settled on inside the domain taken, a local one: a point on a tapered
/// worm's fitted wall read 10.7 off it, and one by this sheet's corner 1.8 off.
#[test]
fn a_point_beside_a_corner_the_sheet_folds_at_is_read_there() {
    let corner = [44., 7., -4.];
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let rows = vec![
        vec![[40.5, 6., -4.], [41., 11., 2.], [44., 9., -4.]],
        vec![[42., 7., -4.], [45.5, 7.5, -5.], [50., 6., -5.]],
        vec![corner, [47., 7., -4.], [50.5, 7.5, -3.5]],
    ];
    let n = Arc::new(Net::of(2, 2, knots.clone(), knots, rows, None));
    n.check().unwrap();
    let s = Surface::BSpline(Frame::WORLD, n.clone());
    for (across, along) in [(1e-5, 1e-5), (4e-6, 1e-5)] {
        let uv = [1. - across, along];
        let (on, su, sv) = n.d1(uv[0], uv[1]);
        let m = [su[1]*sv[2]-su[2]*sv[1], su[2]*sv[0]-su[0]*sv[2], su[0]*sv[1]-su[1]*sv[0]];
        // (off the sheet by what a fitted wall's meeting is, past what its foot may read as on it)
        let p: V = std::array::from_fn(|i| on[i] + 7e-11*m[i]/norm(m));
        // after a point far off, the thread's last foot no start near
        let _ = s.inverse([corner[0], corner[1] + 100., corner[2]]);
        let read = s.inverse(p);
        let off = distance(n.point(read[0], read[1]), p);
        assert!(off <= 1e-9, "the point at {uv:?} read {off:e} off, at {read:?}");
    }
}

/// Pseudo-random numbers in `[−1, 1)`, the same every run.
fn numbers(seed: u64) -> impl FnMut() -> f64 {
    let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
    move || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        (x >> 11) as f64 / (1u64 << 53) as f64 * 2. - 1.
    }
}

/// A sheet 20 by 12 of 8 × 5 poles, each off its place by up to `amp` (twice that in height):
/// rational, its weights in `[½, 3⁄2]`, and its edge `u = 1` shut to a point where asked.
pub(crate) fn crumpled(seed: u64, amp: f64, rational: bool, shut: bool) -> Net {
    let mut r = numbers(seed);
    let mut rows: Vec<Vec<V>> = (0..8).map(|i| (0..5).map(|j| {
        [20.*i as f64/7. + amp*r(), 3.*j as f64 + amp*r(), 2.*amp*r()]
    }).collect()).collect();
    if shut { rows[7] = vec![rows[7][2]; 5]; }
    let weights = rational
        .then(|| (0..8).map(|_| (0..5).map(|_| 1. + 0.5*r()).collect()).collect());
    let u = vec![0., 0., 0., 0., 0.2, 0.4, 0.6, 0.8, 1., 1., 1., 1.];
    Net::of(3, 2, u, vec![0., 0., 0., 1./3., 2./3., 1., 1., 1.], rows, weights)
}

/// **A sheet's foot is the nearest of its feet** (`geom::proved`): of points up to a third of a
/// sheet's size off it, none is nearer a place of a grid over the sheet than its foot by more
/// than a billionth of the sheet's size — sheets crumpled and folded over themselves, rational
/// ones, and ones with an edge shut to a point. The first foot settled on inside the domain was
/// taken, one on another fold: a third of the points by a folded sheet, a fifth of its size off at
/// the worst.
#[test]
fn a_sheets_foot_is_the_nearest_of_its_feet() {
    for (name, amp, rational, shut) in [
        ("crumpled", 2., false, false), ("folded", 6., false, false),
        ("rational", 2., true, false), ("shut", 2., true, true),
    ] {
        let (mut read, mut wrong, mut worst) = (0, 0, 0f64);
        for seed in 1..=12 {
            let n = Arc::new(crumpled(seed, amp, rational, shut));
            n.check().unwrap();
            let s = Surface::BSpline(Frame::WORLD, n.clone());
            let size = size(&n);
            let places: Vec<V> = (0..=80).flat_map(|i| (0..=40).map(move |j| (i, j)))
                .map(|(i, j)| n.point(i as f64/80., j as f64/40.)).collect();
            let mut r = numbers(seed + 100);
            for k in 0..60 {
                let on = n.point(0.5 + 0.5*r(), 0.5 + 0.5*r());
                let off = size*[0.02, 0.1, 0.3][k % 3];
                let p: V = std::array::from_fn(|i| on[i] + off*r());
                let uv = s.inverse(p);
                let d = distance(n.point(uv[0], uv[1]), p);
                let near = places.iter().map(|&q| distance(p, q)).fold(f64::INFINITY, f64::min);
                read += 1;
                if d > near + SLACK*size { wrong += 1; }
                worst = worst.max((d - near)/size);
            }
        }
        assert_eq!(wrong, 0,
            "{name}: {wrong} of {read} feet not the nearest, by {worst:.3} of the sheet's size");
    }
}

/// **A foot walked on from the last is the nearest too** (`geom::told`): a point carried a small step
/// at a time over a sheet and off it, each foot sought from the one before, none nearer a place of a
/// grid than its foot is. Most are told so at once, by what the sheet keeps of its spans, and none is
/// told so wrongly where another fold comes nearer along the way.
#[test]
fn a_walked_foot_is_the_nearest() {
    for (name, amp, rational, shut) in [
        ("crumpled", 2., false, false), ("folded", 6., false, false), ("shut", 2., true, true),
    ] {
        for seed in 1..=6 {
            let n = Arc::new(crumpled(seed, amp, rational, shut));
            let s = Surface::BSpline(Frame::WORLD, n.clone());
            let size = size(&n);
            let places: Vec<V> = (0..=80).flat_map(|i| (0..=40).map(move |j| (i, j)))
                .map(|(i, j)| n.point(i as f64/80., j as f64/40.)).collect();
            for k in 0..200 {
                let t = k as f64/199.;
                let on = n.point(0.05 + 0.9*t, 0.5 + 0.45*(9.*t).sin());
                let p = add(on, scale([(7.*t).cos(), (5.*t).sin(), 1.], 0.04*size));
                let uv = s.inverse(p);
                let d = distance(n.point(uv[0], uv[1]), p);
                let near = places.iter().map(|&q| distance(p, q)).fold(f64::INFINITY, f64::min);
                assert!(d <= near + SLACK*size, "{name} {seed} at {t}: a foot {d} off, a place {near}");
            }
        }
    }
}

/// **A foot is the same whatever its sheet has kept** (`geom::told`): a sheet of more spans than it
/// keeps the bounds of, asked along a walk with nothing kept yet, and again on a copy asked first all
/// over itself, its room gone, gives the same feet bit for bit. Which thread takes the last of the
/// room is chance.
#[test]
fn a_foot_is_the_same_whatever_was_kept_of_its_sheet() {
    const N: usize = 185;
    let knots: Vec<f64> = [0.; 3].into_iter().chain((0..=N).map(|i| i as f64/N as f64)).chain([1.; 3]).collect();
    let mut r = numbers(5);
    let rows: Vec<Vec<V>> = (0..N + 3)
        .map(|i| (0..N + 3).map(|j| [i as f64, j as f64, 0.3*r()]).collect())
        .collect();
    let sheet = || Arc::new(Net::of(3, 3, knots.clone(), knots.clone(), rows.clone(), None));
    let walk = |n: &Arc<Net>| {
        let s = Surface::BSpline(Frame::WORLD, n.clone());
        fresh(|| (0..300).map(|k| {
            let t = k as f64/299.;
            let on = n.point(0.02 + 0.96*t, 0.5 + 0.4*(6.*t).sin());
            s.inverse([on[0], on[1], on[2] + 0.5]).map(f64::to_bits)
        }).collect::<Vec<_>>())
    };
    let full = sheet();
    let s = Surface::BSpline(Frame::WORLD, full.clone());
    for i in 0..N { for j in 0..N {
        let on = full.point((i as f64 + 0.5)/N as f64, (j as f64 + 0.5)/N as f64);
        let _ = s.inverse([on[0], on[1], on[2] + 0.5]);
    } }
    assert!(walk(&sheet()) == walk(&full), "the feet read on a sheet asked before are not a new one's");
}

/// **A foot is proved nearest where every place is as near, and where the point is no place near**
/// (`geom::proved`): a ball's middle, as far from all of its net; a point a million radii off; and
/// one of no number, which has no foot, answered all the same.
#[test]
fn a_foot_is_proved_where_every_place_is_as_near() {
    let n = ball(5.);
    let s = Surface::BSpline(Frame::WORLD, n.clone());
    for (p, far) in [([0., 0., 0.], 5.), ([1e-9, 0., -1e-9], 5.), ([3e6, 4e6, 0.], 5e6 - 5.)] {
        let uv = s.inverse(p);
        let d = distance(n.point(uv[0], uv[1]), p);
        assert!((d - far).abs() <= 1e-6, "{p:?} read {d} off");
    }
    let _ = s.inverse([f64::NAN, 0., 0.]);
}

/// How near the nearest a sheet's foot is proved to stand, as a part of the sheet's size.
const SLACK: f64 = 1e-9;

/// The diagonal of the box of `n`'s poles: the size its feet's slack is a part of (`SLACK`).
fn size(n: &Net) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for q in n.poles.iter().flatten() { for k in 0..3 {
        lo[k] = lo[k].min(q[k]);
        hi[k] = hi[k].max(q[k]);
    } }
    distance(lo, hi)
}

/// **A rational canal's foot on its collapsed edge is found from beside it** (`geom::proved`):
/// `net_inverse/lip_round.net`, the Benchy hull's lip round at `well_foot` 1.3 mm, 68 × 3 poles,
/// its edge `u = 1` a point (its degrees and counts, then the bits of its knots, and of each pole
/// and its weight). A point 20.531 from that edge was read 21.290 off, at a foot inside the domain,
/// and the hull refused by it (#1519); of 1,000 points about it, none is read farther than a grid
/// of the sheet's places by the slack.
#[test]
fn a_canals_foot_on_its_collapsed_edge_is_found() {
    let text = include_str!("net_inverse/lip_round.net");
    let mut lines = text.lines();
    let c: Vec<usize> = lines.next().unwrap().split(' ').map(|x| x.parse().unwrap()).collect();
    let x: Vec<f64> = lines.next().unwrap().split_whitespace()
        .map(|x| f64::from_bits(u64::from_str_radix(x, 16).unwrap())).collect();
    let (nu, nv) = (c[2] + c[0] + 1, c[3] + c[1] + 1);
    let rows: Vec<&[f64]> = x[nu + nv..].chunks(4*c[3]).collect();
    let poles = rows.iter().map(|r| r.chunks(4).map(|q| [q[0], q[1], q[2]]).collect()).collect();
    let weights = rows.iter().map(|r| r.chunks(4).map(|q| q[3]).collect()).collect();
    let (us, vs) = (x[..nu].to_vec(), x[nu..nu + nv].to_vec());
    let n = Arc::new(Net::of(c[0], c[1], us, vs, poles, Some(weights)));
    let s = Surface::BSpline(Frame::WORLD, n.clone());
    let slack = SLACK*size(&n);
    let read = |p: V| { let uv = s.inverse(p); distance(n.point(uv[0], uv[1]), p) };
    let d = read([50.68548311526185, 12.780496850444072, 11.183099204664956]);
    assert!(d <= 20.530922, "read {d} off, 20.530921 the nearest");
    let places: Vec<V> = (0..=400).flat_map(|i| (0..=20).map(move |j| (i, j)))
        .map(|(i, j)| n.point(i as f64/400., j as f64/20.)).collect();
    let mut r = numbers(14);
    for _ in 0..1000 {
        let p = [67.5 + 10.*r(), 10.*r(), 13. + 10.*r()];
        let near = places.iter().map(|&q| distance(p, q)).fold(f64::INFINITY, f64::min);
        let d = read(p);
        assert!(d <= near + slack, "{p:?} read {d} off, a place {near}");
    }
}

/// **A foot along a sheet's edge is not its corner** (`geom::proved`): points far off a ruled wall,
/// half a ball and a cone, each read at a corner of the domain — on the cone's seam, the other side
/// of it — with a nearer place along the edge, given beside it.
#[test]
fn a_foot_along_an_edge_is_not_the_corner() {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let wall = Net::of(1, 3, vec![0., 0., 1., 1.], vec![0., 0., 0., 0., 1., 1., 1., 1.],
        [-1., 1.].map(|k| vec![[0., 5.*k, 0.], [0., 8.*k, 7.], [0., 7.*k, 14.], [0., 6.*k, 20.]])
            .to_vec(), None);
    let half = Net::of(2, 2, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.5],
        vec![0., 0., 0., 0.5, 0.5, 0.5],
        [[5., 0.], [5., 5.], [0., 5.], [-5., 5.], [-5., 0.]]
            .map(|[x, y]| vec![[0., 0., -5.], [x, y, -5.], [x, y, 0.]]).to_vec(),
        Some((0..5).map(|i| if i % 2 == 0 { [1., s, 1.] } else { [s, 0.5, s] }.to_vec())
            .collect()));
    let round = [[5., 0.], [5., 5.], [0., 5.], [-5., 5.], [-5., 0.], [-5., -5.], [0., -5.],
        [5., -5.], [5., 0.]];
    let cone = Net::of(2, 1, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.],
        vec![0., 0., 1., 1.],
        round.map(|[x, y]| vec![[x, y, 0.], [0., 0., 10.]]).to_vec(),
        Some((0..9).map(|i| vec![if i % 2 == 0 { 1. } else { s }; 2]).collect()));
    for (n, p, at) in [
        (wall, [-135.90223153363434, -120.8225693343474, -31.169677584507284],
            [0., 0.12595708029610772]),
        (half, [34.73909174847415, -67.9705443357492, -47.40280118705998],
            [0., 0.2037487030029297]),
        (cone, [169.648668408798, 60.27431801485669, -95.22537181799484],
            [0.056879792894635885, 0.]),
    ] {
        n.check().unwrap();
        let near = distance(n.point(at[0], at[1]), p);
        let slack = SLACK*size(&n);
        let uv = Surface::BSpline(Frame::WORLD, Arc::new(n.clone())).inverse(p);
        let d = distance(n.point(uv[0], uv[1]), p);
        assert!(d <= near + slack, "{p:?} read {d} off at {uv:?}, {near} at {at:?}");
    }
}

/// **A point on a sheet is read there** (`geom::proved`): 21 points of ten sheets of the kernel's
/// own solids and the library's drawings, on them or a hair off, each read from no start and one
/// after another. A foot within a thousandth of the sheet's size of the nearest was once near
/// enough, and each was read at another part of its sheet, up to 0.0115 off one 11.6 across that
/// it lies on. `net_inverse/on_sheets.f64` is all little-endian `f64`: how many sheets; each
/// sheet's degrees, counts of poles and whether it is rational, its knots, its poles by rows and
/// their weights; how many points; and each one's sheet, itself, and how far a place found by
/// searching the whole sheet stands from it.
#[test]
fn a_point_on_a_sheet_is_read_there() {
    let bytes = include_bytes!("net_inverse/on_sheets.f64");
    let mut x = bytes.chunks_exact(8).map(|b| f64::from_le_bytes(b.try_into().unwrap()));
    let mut take = |n: usize| -> Vec<f64> { (0..n).map(|_| x.next().unwrap()).collect() };
    let sheets: Vec<(Arc<Net>, Surface)> = (0..take(1)[0] as usize).map(|_| {
        let c: Vec<usize> = take(5).iter().map(|&c| c as usize).collect();
        let (us, vs) = (take(c[2] + c[0] + 1), take(c[3] + c[1] + 1));
        let rows = take(3*c[2]*c[3]);
        let poles = rows.chunks(3*c[3]).map(|r| r.chunks(3).map(|q| [q[0], q[1], q[2]]).collect());
        let poles: Vec<Vec<V>> = poles.collect();
        let weights = (c[4] == 1)
            .then(|| take(c[2]*c[3]).chunks(c[3]).map(|r| r.to_vec()).collect());
        let n = Arc::new(Net::of(c[0], c[1], us, vs, poles, weights));
        n.check().unwrap();
        (n.clone(), Surface::BSpline(Frame::WORLD, n))
    }).collect();
    let points = take(1)[0] as usize;
    let points = take(5*points);
    for cold in [true, false] {
        for q in points.chunks(5) {
            let ((n, s), p, near) = (&sheets[q[0] as usize], [q[1], q[2], q[3]], q[4]);
            let uv = if cold { fresh(|| s.inverse(p)) } else { s.inverse(p) };
            let d = distance(n.point(uv[0], uv[1]), p);
            assert!(d <= near + SLACK*size(n),
                "{p:?} read {d} off, {near} from the sheet, cold {cold}");
        }
    }
}

/// **A foot beside a line the sheet's two rates run together along is proved in a moment**
/// (`geom::proved`'s `across`): the sheet hardly moves over a curve of its parameters there, every
/// place of it as near the point to 1e-8, and each foot took 50,000 patches, a tenth of a second
/// (a Boolean of the fuzzed tumbles asked them by the million). A wall of one of those, 0.13 across,
/// and points 1.4e-7 off it on the way along its edge: 400 feet, forty seconds' work so, and each
/// the nearest of those Newton's method comes to from about it.
#[test]
fn a_foot_beside_rates_run_together_is_proved_in_a_moment() {
    let mut lines = include_str!("net_inverse/run_together.net").lines()
        .map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect::<Vec<f64>>());
    let mut next = || lines.next().unwrap();
    let (u, v, shape) = (next(), next(), next());
    let rows = (0..shape[0] as usize).map(|_| (0..shape[1] as usize).map(|_| {
        let p = next();
        [p[0], p[1], p[2]]
    }).collect()).collect();
    let n = Arc::new(Net::of(5, 5, u, v, rows, None));
    n.check().unwrap();
    let points: Vec<V> = lines.map(|p| [p[0], p[1], p[2]]).collect();
    let (s, size, [[u0, u1], [v0, v1]]) = (Surface::BSpline(Frame::WORLD, n.clone()), size(&n), n.domain());
    let began = std::time::Instant::now();
    let feet: Vec<_> = (0..400).map(|k| s.inverse(points[7*k%points.len()])).collect();
    let took = began.elapsed().as_secs_f64();
    assert!(took < 10., "400 feet took {took} s");
    for (k, &p) in points.iter().enumerate().take(3) {
        let d = distance(s.point(s.inverse(p)), p);
        for i in 0..=40 { for j in 0..=40 {
            let from = [u0+(u1-u0)*i as f64/40., v0+(v1-v0)*j as f64/40.];
            let Some(f) = s.foot_from(p, from) else { continue };
            if f[0] < u0 || f[0] > u1 || f[1] < v0 || f[1] > v1 { continue }
            let near = distance(s.point(f), p);
            assert!(d <= near+1e-9*size, "point {k}: {d} at its foot, {near} at {f:?}");
        } }
    }
    assert_eq!(feet.len(), 400);
}

/// How many Bézier patches the feet of `points` took, asked one after another, each foot the
/// nearest of those Newton's method comes to from a grid of `grid` places.
fn patches(n: &Arc<Net>, points: &[V], grid: usize) -> u64 {
    let (s, c) = (Surface::BSpline(Frame::WORLD, n.clone()), cad_kernel::util::context::Context::new());
    let feet: Vec<_> = c.run(|| fresh(|| points.iter().map(|&p| s.inverse(p)).collect()));
    let [[u0, u1], [v0, v1]] = n.domain();
    for (&p, uv) in points.iter().zip(feet) {
        let d = distance(s.point(uv), p);
        for i in 0..=grid { for j in 0..=grid {
            let from = [u0+(u1-u0)*i as f64/grid as f64, v0+(v1-v0)*j as f64/grid as f64];
            let Some(f) = s.foot_from(p, from) else { continue };
            if f[0] < u0 || f[0] > u1 || f[1] < v0 || f[1] > v1 { continue }
            let near = distance(s.point(f), p);
            assert!(d <= near+1e-9*size(n), "{p:?}: {d} at its foot, {near} at {f:?}");
        } }
    }
    c.counts().patches()
}

/// The clamped cubic net of `m` spans each way over the unit square, its poles at `at`.
fn over_square(m: usize, at: impl Fn(f64, f64) -> V) -> Arc<Net> {
    let mut k = vec![0.; 4];
    k.extend((1..m).map(|i| i as f64/m as f64));
    k.extend([1.; 4]);
    let place = |i: usize| (k[i+1]+k[i+2]+k[i+3])/3.;
    let poles = (0..m+3).map(|i| (0..m+3).map(|j| at(place(i), place(j))).collect()).collect();
    let n = Net::of(3, 3, k.clone(), k.clone(), poles, None);
    n.check().unwrap();
    Arc::new(n)
}

/// **The spans a foot passes over are passed over by their poles** (`geom::proved`'s `past`): a
/// point far out over a trough of 10,000 spans stands nearly as near all along it, and the boxes
/// of hundreds of spans come nearer than its foot. Each was written by its Bézier points to be
/// cleared by a plane, most of a dense sheet's proof.
#[test]
fn a_far_points_foot_on_a_net_of_many_spans_reads_few_of_them() {
    let n = over_square(100, |u, v| [4.*u-2., 2.5*(1.2*(2.*v-1.)).sin(), -2.5*(1.2*(2.*v-1.)).cos()]);
    let points: Vec<V> = (0..40).map(|k| [0.05*k as f64-1., 0.01*k as f64, 0.3]).collect();
    let read = patches(&n, &points, 6);
    assert!(read <= 8*points.len() as u64, "{read} patches for {} feet", points.len());
}

/// **A foot a hair across a knot is proved by its span's neighbour whole** (`geom::proved`'s
/// `convex`, its plane taken at the patch's least): beside a sheet whose rates lean toward one
/// another the least of the next span is not at the place of it nearest the foot, the plane there
/// fell under nought along the knot, and the neighbour was halved some twenty times over.
#[test]
fn a_foot_a_hair_across_a_knot_halves_its_neighbour_little() {
    let n = over_square(2, |u, v| [20.*u+9.*v, 14.*v, 0.8*u*u-0.6*u*v+0.5*v*v]);
    let points: Vec<V> = (0..40).map(|k| {
        let [x, su, sv] = { let (x, su, sv) = n.d1(0.5+2e-7*(1+k%7) as f64, 0.1+0.02*k as f64); [x, su, sv] };
        let c = cad_kernel::util::space::cross(su, sv);
        std::array::from_fn(|i| x[i]+1e-4*c[i]/norm(c))
    }).collect();
    let read = patches(&n, &points, 6);
    assert!(read <= 12*points.len() as u64, "{read} patches for {} feet", points.len());
}

/// **Of two layers of one sheet a hair apart, a point on one has its foot on it**: a sheet doubled
/// back on itself, its layers from 3e-8 to 3e-6 of its size apart, each asked right after the other,
/// so the last foot found stands on the wrong one. The nearest is the nearest to a billionth of the
/// size, with no foot let by for lying within a millionth of it.
#[test]
fn of_two_layers_a_hair_apart_the_points_own_is_read() {
    for gap in [3e-7, 3e-6, 3e-5] {
        let row = |y: f64| vec![[0., y, 0.], [10., y, 0.], [10., y, gap], [0., y, gap]];
        let poles: Vec<Vec<V>> = (0..4).map(|i| (0..4).map(|j| row(10.*j as f64/3.)[i]).collect()).collect();
        let k = vec![0., 0., 0., 0., 1., 1., 1., 1.];
        let n = Arc::new(Net::of(3, 3, k.clone(), k, poles, None));
        n.check().unwrap();
        let s = Surface::BSpline(Frame::WORLD, n);
        for i in 1..=8 { for j in 1..=9 { for u in [0.02*i as f64, 1.-0.02*i as f64] {
            let p = s.point([u, 0.1*j as f64]);
            let foot = s.inverse(p);
            let d = distance(s.point(foot), p);
            assert!(d <= 1.5e-8, "layers {gap:e} apart: {p:?} read {d:e} off, at {foot:?} for {u}");
        } } }
    }
}

/// **A point on a sheet's offset is read there, though another part of the sheet is nearer**
/// (`geom::proved::standing`): of points a twentieth of its size off crumpled and folded sheets, each
/// along the normal at a place of its own, on both sides, none is read off the offset by more than a
/// billionth of the size, asked cold; the sheet's nearest foot is another for some in seven.
#[test]
fn a_point_on_an_offset_is_read_there() {
    let (mut off, mut elsewhere, mut asked) = (Vec::new(), 0, 0);
    for k in 0..16u64 {
        let n = Arc::new(crumpled(100+k, if k%2 == 0 { 2. } else { 6. }, k%4 > 1, false));
        n.check().unwrap();
        let (size, mut rng) = (size(&n), numbers(k+1));
        let d = if k%3 == 0 { -0.05 } else { 0.05 }*size;
        let s = Surface::Offset(Frame::WORLD, n.clone(), d);
        let [[u0, u1], [v0, v1]] = n.domain();
        for _ in 0..60 {
            let at = [0.5*(u0+u1+(u1-u0)*rng()), 0.5*(v0+v1+(v1-v0)*rng())];
            let p = s.point(at);
            if !p.iter().all(|x| x.is_finite()) { continue }
            asked += 1;
            let sheet = Surface::BSpline(Frame::WORLD, n.clone());
            if distance(sheet.point(sheet.inverse(p)), p) < d.abs()-1e-6*size { elsewhere += 1 }
            // (each asked with no foot before it: a net of its own)
            let fresh = Surface::Offset(Frame::WORLD, Arc::new((*n).clone()), d);
            let miss = distance(fresh.point(fresh.inverse(p)), p);
            if miss > 1e-9*size { off.push(format!("sheet {k}, {at:?}: {:e} of its size off", miss/size)) }
        }
    }
    assert!(elsewhere > asked/10, "{elsewhere} of {asked} nearer another part");
    assert!(off.is_empty(), "{} of {asked}: {:#?}", off.len(), &off[..off.len().min(6)]);
}

/// **The foot a march is led by is kept for a point a hair off the offset it follows**
/// (`geom::offset_foot`): of points on the offsets of crumpled sheets, a twentieth of their size off,
/// one a hundred-thousandth of the size off beside each, asked next, is read beside it, and not on
/// another part of the sheet it stands nearer the distance off (brep-bench's `integration/benchy`,
/// its hull's rounds led onto another part of it).
#[test]
fn a_point_a_hair_off_an_offset_is_read_beside_the_last() {
    let (mut led, mut asked) = (Vec::new(), 0);
    for k in 0..16u64 {
        let n = Arc::new(crumpled(100+k, if k%2 == 0 { 2. } else { 6. }, k%4 > 1, false));
        let (size, mut rng) = (size(&n), numbers(k+1));
        let d = if k%3 == 0 { -0.05 } else { 0.05 }*size;
        let s = Surface::Offset(Frame::WORLD, n.clone(), d);
        let [[u0, u1], [v0, v1]] = n.domain();
        for i in 0..60 {
            let at = [0.5*(u0+u1+0.9*(u1-u0)*rng()), 0.5*(v0+v1+0.9*(v1-v0)*rng())];
            let (p, [_, su, sv, ..]) = (s.point(at), n.d2(at[0], at[1]));
            let first = s.inverse(p);
            if !p.iter().all(|x| x.is_finite()) || distance(s.point(first), p) > 1e-9*size { continue }
            asked += 1;
            let hair = scale(unit(cross(su, sv)), if i%2 == 0 { 1e-5 } else { -1e-5 }*size);
            let foot = n.point(first[0], first[1]);
            let next = s.inverse(add(p, hair));
            let gone = distance(n.point(next[0], next[1]), foot);
            if gone > 1e-2*size { led.push(format!("sheet {k}, {at:?}: {:e} of its size away", gone/size)) }
        }
    }
    assert!(asked > 800, "{asked}");
    assert!(led.is_empty(), "{} of {asked}: {:#?}", led.len(), &led[..led.len().min(6)]);
}

/// **What a ball of points proves is what each is told alone** (`geom::proved::stands_nowhere`):
/// marches a thousandth of the size long beside the offsets of crumpled sheets, each point a hair off
/// the offset on one side or the other, read the feet they read with no ball to go by (each asked of
/// a sheet of its own, after the point its last foot is of); and, of the sheets that do not fold over
/// themselves, by a fifth of the patches.
#[test]
fn a_march_beside_an_offset_is_read_by_its_balls_as_point_by_point() {
    let (mut apart, mut asked, mut marched, mut alone) = (Vec::new(), 0, 0, 0);
    for k in 0..16u64 {
        let n = Arc::new(crumpled(100+k, if k%2 == 0 { 2. } else { 6. }, k%4 > 1, false));
        let (size, mut rng) = (size(&n), numbers(k+1));
        let d = if k%3 == 0 { -0.05 } else { 0.05 }*size;
        let s = Surface::Offset(Frame::WORLD, n.clone(), d);
        let [[u0, u1], [v0, v1]] = n.domain();
        for _ in 0..4 {
            let at = [0.5*(u0+u1+0.8*(u1-u0)*rng()), 0.5*(v0+v1+0.8*(v1-v0)*rng())];
            let (first, [_, su, sv, ..]) = (s.point(at), n.d2(at[0], at[1]));
            if !first.iter().all(|x| x.is_finite()) || distance(s.point(s.inverse(first)), first) > 1e-9*size { continue }
            let (way, up) = (unit(su), unit(cross(su, sv)));
            let points: Vec<V> = (0..40).map(|i| {
                let off = if i%2 == 0 { 1e-5 } else { -1e-5 }*size;
                add(add(first, scale(way, 2.5e-5*size*i as f64)), scale(up, off))
            }).collect();
            let c = cad_kernel::util::context::Context::new();
            let feet: Vec<_> = c.run(|| fresh(|| { s.inverse(first); points.iter().map(|&p| s.inverse(p)).collect() }));
            if k%2 == 0 { marched += c.counts().patches() }
            for (i, (&p, foot)) in points.iter().zip(&feet).enumerate() {
                let own = Surface::Offset(Frame::WORLD, Arc::new((*n).clone()), d);
                let c = cad_kernel::util::context::Context::new();
                let told = c.run(|| fresh(|| { own.inverse(if i == 0 { first } else { s.point(feet[i-1]) }); own.inverse(p) }));
                if k%2 == 0 { alone += c.counts().patches() }
                asked += 1;
                let gone = distance(s.point(*foot), s.point(told));
                if gone > 1e-9*size { apart.push(format!("sheet {k}, {i}: {:e} of its size", gone/size)) }
            }
        }
    }
    assert!(asked > 1500, "{asked}");
    assert!(apart.is_empty(), "{} of {asked}: {:#?}", apart.len(), &apart[..apart.len().min(6)]);
    assert!(5*marched < alone, "{marched} patches of the marches, {alone} asked alone");
}
