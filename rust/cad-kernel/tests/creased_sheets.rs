//! **A sheet's distance at a crease is the point's from the crease** (contract/geometry.md,
//! `Surface::implicit`, `Surface::Offset`; brep-bench's benchy, whose well wall's sheet has a knot
//! of multiplicity three followed by its pole row given again, the sheet only G0 there): a point
//! in the fan between the two sides' normals has its foot on the crease, and the distance read
//! along either side's normal there falls short of the point's by `1 − cos` of its angle off that
//! normal — which side Newton's method stopped on being its start's, a warm start read a ball's
//! centre on the round's offset as 8.4e-5 off it and the round's canal missed its fit by 0.24.
//! Held on two walls creased by `TURN` (the crease plain, and stilled: its pole given again), read
//! along a sweep round the crease and back, so each point's foot is sought from either side's.
use cad_kernel::enclose::Patch;
use cad_kernel::geom::{Box3, DefinedSurface, Frame, Rigid, Surface, SurfaceDefinition, V};
use cad_kernel::nurbs::Net;
use cad_kernel::util::interval::Iv;
use cad_kernel::util::space::{norm, sub};
use cad_kernel::KernelError;
use std::sync::Arc;

/// The angle the wall turns through at its crease.
const TURN: f64 = 0.05;

/// The crease's knot.
const K: f64 = 0.977861293688;

/// A wall straight up from a path along `x` to `(15, 0)` and on from there turned by `TURN`
/// toward `+y`, the crease a knot of multiplicity three — with the crease's pole given again past
/// it when `stilled` (benchy's), its rate there nothing.
pub(crate) fn wall(stilled: bool) -> Net {
    let (c, s) = (TURN.cos(), TURN.sin());
    let on = |l: f64| [15. + l * c, l * s];
    let path: Vec<[f64; 2]> = if stilled {
        vec![[0., 0.], [5., 0.], [10., 0.], [15., 0.], [15., 0.], on(5.), on(10.)]
    } else {
        vec![[0., 0.], [5., 0.], [10., 0.], [15., 0.], on(5. / 3.), on(10. / 3.), on(5.)]
    };
    Net::of(3, 1, vec![0., 0., 0., 0., K, K, K, 2., 2., 2., 2.], vec![0., 0., 1., 1.],
        path.iter().map(|p| vec![[p[0], p[1], -1.], [p[0], p[1], 6.]]).collect(), None)
}

/// A point at `rho` from the crease at height 2, at `phi` from the first side's normal `−y`
/// toward the second's, and its distance from the wall on the normals' side: along the first
/// side's normal before the fan, along the second's past it, and from the crease within it.
fn round_the_crease(rho: f64, phi: f64) -> (V, f64) {
    let p = [15. + rho * phi.sin(), -rho * phi.cos(), 2.];
    let d = if phi < 0. { rho * phi.cos() } else if phi > TURN { rho * (phi - TURN).cos() } else { rho };
    (p, d)
}

#[test]
fn a_sheets_distance_in_a_creases_fan_is_the_points_from_the_crease() {
    for stilled in [false, true] {
        let net = Arc::new(wall(stilled));
        for (s, off) in [(Surface::BSpline(Frame::WORLD, net.clone()), 0.), (Surface::Offset(Frame::WORLD, net.clone(), 0.3), 0.3)] {
            let mut worst: f64 = 0.;
            for rho in [0.5, 1.3, 2.] {
                // round the crease and back, by steps a march would take
                let sweep: Vec<f64> = (0..=40).chain((0..40).rev()).map(|i| -2. * TURN + 5. * TURN * i as f64 / 40.).collect();
                for phi in sweep {
                    let (p, d) = round_the_crease(rho, phi);
                    let (value, g) = s.side(p);
                    worst = worst.max((value - (d - off)).abs());
                    // the gradient a unit, and within the fan the way from the crease
                    assert!((norm(g) - 1.).abs() < 1e-12, "stilled {stilled}: gradient {g:?}");
                    if 0. < phi && phi < TURN {
                        let from = sub(p, [15., 0., 2.]);
                        let way = [from[0] / rho, from[1] / rho, 0.];
                        assert!(norm(sub(g, way)) < 1e-9, "stilled {stilled}, phi {phi}: gradient {g:?}, want {way:?}");
                    }
                    assert!((s.implicit(p) - value).abs() < 1e-12, "implicit and side read alike");
                }
            }
            assert!(worst < 1e-10, "stilled {stilled}, offset {off}: the distance {worst:e} off the point's");
        }
    }
}


/// The square `[0, 1]²` of the plane z = 0, its foot of a point past an edge held a rounding inside
/// that edge, as Newton's method holds one there (1e-14 on benchy's rim round's canal).
#[derive(Clone, Debug, PartialEq)]
struct Held;

impl SurfaceDefinition for Held {
    fn kind(&self) -> &'static str { "held square" }
    fn d1(&self, [u, v]: [f64; 2]) -> (V, V, V) { ([u, v, 0.], [1., 0., 0.], [0., 1., 0.]) }
    fn enclose(&self, [u, v]: [[f64; 2]; 2]) -> Patch<2> {
        let iv = |x: [f64; 2]| Iv::new(x[0].min(x[1]), x[0].max(x[1]));
        let (p, o, l) = (Iv::point, Iv::point(0.), Iv::point(1.));
        Patch { at: [iv(u), iv(v), p(0.)], d: [[l, o, o], [o, l, o]], proved: true }
    }
    fn domain(&self) -> [[f64; 2]; 2] { [[0., 1.]; 2] }
    fn periods(&self) -> [Option<f64>; 2] { [None; 2] }
    fn breaks(&self, _: usize, _: [f64; 2]) -> Vec<f64> { vec![] }
    fn bounds(&self, [u, v]: [[f64; 2]; 2]) -> Box3 { ([u[0], v[0], 0.], [u[1], v[1], 0.]) }
    fn feature(&self) -> f64 { 1. }
    fn reach(&self) -> f64 { 1. }
    fn newton(&self, p: V, _: [f64; 2]) -> [f64; 2] { self.inverse(p) }
    fn inverse(&self, p: V) -> [f64; 2] {
        let held = |x: f64| if x <= 0. { 1e-14 } else if x >= 1. { 1. - 1e-14 } else { x };
        [held(p[0]), held(p[1])]
    }
    fn moved(&self, _: &Rigid) -> DefinedSurface { DefinedSurface::new(Held) }
    fn reflected(&self, _: &Frame, _: &Rigid) -> Result<(Surface, bool), KernelError> {
        Err(KernelError::failed("a held square is not reflected"))
    }
}

/// **A foot a rounding inside a patch's edge is on the edge**: a point past the edge reads its
/// distance along the normal there, as the patch's extension stands — not its distance to the
/// foot, as a crease's is read. Read so, a point a step past a round's canal on its extension stood
/// that step off it, and a march projected back onto its start.
#[test]
fn a_foot_held_a_rounding_inside_an_edge_is_on_the_edge() {
    let s = Surface::Defined(Frame::WORLD, DefinedSurface::new(Held));
    for h in [1e-6, 0.01, 0.2] {
        for (x, y) in [(-h, 0.5), (1. + h, 0.5), (0.5, -h), (0.5, 1. + h)] {
            for z in [0., 0.1, -0.05] {
                let p = [x, y, z];
                let (value, g) = s.side(p);
                assert!((value - z).abs() < 1e-12 && norm(sub(g, [0., 0., 1.])) < 1e-9,
                    "{p:?}: {value:e} along {g:?}, the extension's {z}");
                assert!((s.implicit(p) - z).abs() < 1e-12, "{p:?}: {:e}", s.implicit(p));
            }
        }
    }
}

/// A wall along `x` to the origin, then a span 1e-4 long turned up `+y` between two triple knots,
/// then one folding back down through `(PAST, 0)`, a millionth past the first crease: the sheet
/// comes back past its crease, as a canal pieced where its run turns does.
fn folded() -> Net {
    const H: f64 = 1e-4;
    let path = [[-1., 0.], [-2. / 3., 0.], [-1. / 3., 0.], [0., 0.], [0., H / 3.], [0., 2. * H / 3.], [0., H],
        [2. * PAST / 3., H / 3.], [4. * PAST / 3., -H / 3.], [2. * PAST, -H]];
    Net::of(3, 1, vec![0., 0., 0., 0., 1., 1., 1., 1.001, 1.001, 1.001, 2., 2., 2., 2.], vec![0., 0., 1., 1.],
        path.iter().map(|p| vec![[p[0], p[1], -1.], [p[0], p[1], 1.]]).collect(), None)
}

/// How far past the first crease the fold comes back through the plane `y = 0`.
const PAST: f64 = 1e-6;

/// **A warm foot held on a crease is weighed against the search**: Newton's method from a foot
/// along the wall stops on the crease, neither side leading nearer, a millionth off a point the
/// sheet comes back through; the point's foot is that one, on the sheet, whatever was asked before.
#[test]
fn a_foot_held_on_a_crease_is_weighed_against_the_sheet_beyond() {
    let s = Surface::BSpline(Frame::WORLD, Arc::new(folded()));
    let p = [PAST, 0., 0.3];
    for before in [[-0.5, 0., 0.], [-0.01, 0., 0.5], [-0.9, 0., -0.5]] {
        cad_kernel::util::warm::forget();
        s.inverse(before);
        let uv = s.inverse(p);
        assert!(norm(sub(s.point(uv), p)) < 1e-12, "from {before:?}: {uv:?}, {:e} off", norm(sub(s.point(uv), p)));
    }
}

/// **A sheet's foot is its own, though it stands where another sheet stood**: a thread keeps its
/// last feet by the sheet they are on, and a sheet made after one is dropped is commonly given the
/// same place in memory. Each of these is a bent sheet set along `x` from the last, asked the foot
/// of one point and dropped; kept by its address, the second answered with the first's parameters.
#[test]
fn a_sheet_made_where_one_was_dropped_answers_with_its_own_foot() {
    let p = [0.4, 0.5, 0.3];
    for k in 0..32 {
        let along = 0.01 * k as f64;
        let pole = |i: usize, j: usize| [along + 0.5 * i as f64, j as f64, 0.1 * (i % 2) as f64];
        let net = Net::of(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.],
            (0..3).map(|i| (0..2).map(|j| pole(i, j)).collect()).collect(), None);
        let s = Surface::BSpline(Frame::WORLD, Arc::new(net));
        let (x, along_u, _) = s.d1(s.inverse(p));
        let off = cad_kernel::util::space::dot(sub(p, x), along_u);
        assert!(off.abs() < 1e-6, "sheet {k}: the point it answers with stands {off:e} along it from the foot");
    }
}
