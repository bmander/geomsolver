//! **Where a meeting turns a corner on a sheet's crease** (#1280, `creased::corners`): the solid
//! under a roof `z = −s |x|`, one B-spline sheet with a knot of its own along the ridge, cut by a
//! plane tilted along that ridge, which meets it in a vee whose tip is on the ridge. Each arm's march
//! ran a few tenths of a micrometre past the ridge onto the other slope and ended there, the two in
//! no one vertex; the cut was refused, "two of its cells joined round an edge", or built with an
//! edge's end off its face. The tip is where the crease crosses the plane, found once, and both arms
//! end there.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,face,prism,sheet,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// The planar face round the corners `ps`.
fn polygon(ps: [V;4],normal: V) -> Profile {
    Profile {names:vec![],origin:ps[0],normal,loops:vec![(0..4).map(|i| ProfileEdge::Line {a:ps[i],b:ps[(i+1)%4]}).collect()]}
}

/// The solid from `z = floor` up to the net of `poles`, a row of them for each `x`, over a rectangle.
fn under([du,dv]: [usize;2],[ku,kv]: [&[f64];2],poles: &[Vec<V>],floor: f64) -> Brep {
    let (n,m) = (poles.len()-1,poles[0].len()-1);
    let down = |p: V| [p[0],p[1],floor];
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let wall = |row: Vec<V>,degree: usize,knots: &[f64],normal: V| {
        let (p,q) = (row[0],row[row.len()-1]);
        let top = ProfileEdge::Spline(Arc::new(BSpline::new(degree,knots.to_vec(),row).unwrap()));
        face(&Profile {names:vec![],origin:down(p),normal,loops:vec![vec![line(down(p),down(q)),line(down(q),q),top,line(p,down(p))]]}).unwrap()
    };
    let along = |j: usize| poles.iter().map(|r| r[j]).collect::<Vec<V>>();
    let faces = [sheet(Net::of(du,dv,ku.to_vec(),kv.to_vec(),poles.to_vec(),None)).unwrap(),
        wall(along(0),du,ku,[0.,-1.,0.]),wall(along(m),du,ku,[0.,1.,0.]),
        wall(poles[0].clone(),dv,kv,[-1.,0.,0.]),wall(poles[n].clone(),dv,kv,[1.,0.,0.]),
        face(&polygon([poles[0][0],poles[0][m],poles[n][m],poles[n][0]].map(down),[0.,0.,-1.])).unwrap()];
    sewn(&faces,tolerance(4.)).unwrap()
}

/// The solid over `[-1, 1]²` from `z = −3` up to the roof `z = −s |x|`, linear or quadratic across.
fn under_roof(s: f64,degree: usize) -> Brep {
    let (knots,xs): (&[f64],&[f64]) = if degree == 1 { (&[-1.,-1.,0.,1.,1.],&[-1.,0.,1.]) }
        else { (&[-1.,-1.,-1.,0.,0.,1.,1.,1.],&[-1.,-0.5,0.,0.5,1.]) };
    let poles: Vec<Vec<V>> = xs.iter().map(|&x| [-1.,1.].map(|y| [x,y,-s*x.abs()]).to_vec()).collect();
    under([degree,1],[knots,&[-1.,-1.,1.,1.]],&poles,-3.)
}

/// What lies under the plane `z = t (y − o)` down to `z = −2`, past the roof all round.
fn under_plane(t: f64,o: f64) -> Brep {
    let z = |y: f64| t*(y-o);
    prism(&polygon([[-1.5,-1.4,-2.],[-1.5,1.6,-2.],[-1.5,1.6,z(1.6)],[-1.5,-1.4,z(-1.4)]],[1.,0.,0.]),0.,3.2).unwrap()
}

/// `a` and `b` in common and united at `tol`: each built and sound, and its volume `common`'s, or
/// what that leaves of the two, to `off`.
fn combine(of: &str,a: &Brep,b: &Brep,common: f64,tol: f64,off: f64) {
    for (op,want) in [(Op::Common,common),(Op::Union,volume(a)+volume(b)-common)] {
        let r = combined(a,b,op,tol).unwrap_or_else(|e| panic!("{of}, {op:?} at {tol:e}: {e}"));
        r.check(tol).unwrap_or_else(|e| panic!("{of}, {op:?} at {tol:e}: {e}"));
        let v = volume(&r);
        assert!((v-want).abs() < off,"{of}, {op:?} at {tol:e}: {v}, not {want}");
    }
}

/// What the roof's solid and the plane's hold in common, `∫ 2 + min(−s |x|, t (y − o))` over the
/// square: under the roof alone `8 − 2s`, less over each `y < o` what of it stands over the plane,
/// `g = t (o − y)` down from the ridge — `g²/s`, or `2g − s` where the plane is under the eaves.
fn in_common(s: f64,t: f64,o: f64) -> f64 {
    let g = t*(o+1.);
    let over = if g <= s { g*g*g/(3.*s) } else { s*s/3.+(g*g-s*s)-s*(g-s) };
    8.-2.*s-over/t
}

/// **A plane tilted along a creased sheet's ridge cuts it in two arms meeting on the ridge**, and the
/// two solids combine, whatever the slopes, wherever the tip stands along the ridge, the sheet linear
/// or quadratic across: `(s, t, o) = (1, 1/5, 0)` holds `6 − 1/75` in common.
#[test]
fn a_plane_cutting_a_vee_across_a_creased_sheets_ridge_combines_with_it() {
    assert!((in_common(1.,0.2,0.)-(6.-1./75.)).abs() < 1e-14);
    for s in [0.5,1.,2.] {
        for degree in [1,2] {
            let roof = under_roof(s,degree);
            assert!((volume(&roof)-(12.-2.*s)).abs() < 1e-9);
            for t in [0.1,0.2,0.4] { for o in [0.,0.3] {
                combine(&format!("slopes {s} and {t}, from {o}, degree {degree}"),&under_plane(t,o),&roof,in_common(s,t,o),1e-7,1e-6);
            } }
        }
    }
}

/// **At every tolerance, and shallow**: the plane at 1/50 against a roof down to 1/20, where a seed
/// within the tolerance of both surfaces stands fifty tolerances off their meeting beside its tip,
/// and was a curve of its own there.
#[test]
fn a_vee_across_a_shallow_ridge_combines_at_every_tolerance() {
    for (s,t,o) in [(0.09,0.02,0.),(2.,0.02,0.),(0.05,0.2,0.3),(0.5,0.02,0.3),(1.,0.2,0.)] {
        let (roof,plane) = (under_roof(s,1),under_plane(t,o));
        for tol in [1e-8,1e-7,1e-6,1e-5,1e-4] { combine(&format!("slopes {s} and {t}, from {o}"),&plane,&roof,in_common(s,t,o),tol,1e-5) }
    }
}

/// **A ridge through a round wall**: a drum `r` across standing on the ridge, its wall meeting the
/// roof in two arcs with a corner at each end of the ridge across it. From `z = −5/2` they hold
/// `5/2 π r² − s ∫ |x| = 5/2 π r² − 4 s r³ / 3`.
#[test]
fn a_drum_through_a_creased_sheets_ridge_turns_a_corner_at_each_side() {
    for (y,r) in [(0.,0.5),(0.2,0.3),(-0.1,0.6)] { for s in [0.1,1.] {
        let drum = prism(&disc([0.,y,-2.5],[0.,0.,1.],r),0.,4.).unwrap();
        combine(&format!("a drum of {r} at {y} through a ridge of {s}"),&drum,&under_roof(s,1),2.5*PI*r*r-4.*s*r*r*r/3.,1e-7,1e-6);
    } }
}

/// **Two creased sheets crossing where their ridges do**: `z = −|x|` and `z = −|y|` meet along the
/// square's diagonals, four legs leaving the one point both are creased at. In common, over a floor
/// at `z = −2`, `∫ 2 − max(|x|, |y|) = 8 − 8/3`.
#[test]
fn two_ridges_crossing_are_one_corner_of_four_legs() {
    let across = [-1.3,1.2].map(|x| [-1.4,0.,1.5].map(|y: f64| [x,y,-y.abs()]).to_vec());
    let other = under([1,1],[&[-1.,-1.,1.,1.],&[-1.4,-1.4,0.,1.5,1.5]],&across,-2.);
    for tol in [1e-7,1e-6,1e-5] { combine("two ridges crossing",&other,&under_roof(1.,1),8.-8./3.,tol,1e-5) }
}

/// **A sheet creased both ways** (`z = −|x|/2 − 7|y|/10`) and a plane through its peak or across its
/// ridges: a corner on each ridge the plane crosses. The volumes are the two solids' own, in common
/// and united, summing to theirs.
#[test]
fn a_plane_across_a_peak_of_two_ridges_turns_a_corner_on_each() {
    let at = [-1f64,0.,1.];
    let poles: Vec<Vec<V>> = at.iter().map(|&x| at.iter().map(|&y| [x,y,-0.5*x.abs()-0.7*y.abs()]).collect()).collect();
    let knots: &[f64] = &[-1.,-1.,0.,1.,1.];
    let tent = under([1,1],[knots,knots],&poles,-3.);
    for t in [0.05,0.3] { for o in [-0.6,-0.2,0.,0.25,0.5] {
        let plane = under_plane(t,o);
        // (over each `y`, `∫ min(−|x|/2 − c, h) dx` by the same reading as `in_common`'s, `c = 7|y|/10`,
        // and over `y` by Simpson's rule between its breaks, cubic pieces at most)
        let row = |y: f64| {
            let g = -0.7*y.abs()-t*(y-o);
            let over = if g <= 0. { 0. } else if g <= 0.5 { g*g/0.5 } else { 2.*g-0.5 };
            4.-0.5-1.4*y.abs()-over
        };
        let roots = [t*o/(t+0.7),t*o/(t-0.7),(t*o-0.5)/(t+0.7),(t*o-0.5)/(t-0.7)];
        let mut breaks: Vec<f64> = [-1.,0.,1.].into_iter().chain(roots.into_iter().filter(|y| y.abs() < 1.)).collect();
        breaks.sort_by(f64::total_cmp);
        let common: f64 = breaks.windows(2).map(|w| (w[1]-w[0])/6.*(row(w[0])+4.*row(0.5*(w[0]+w[1]))+row(w[1]))).sum();
        combine(&format!("a tent cut at {t} from {o}"),&plane,&tent,common,1e-7,1e-6);
    } }
}

/// **A point beside a curve's corner has its foot on the arm it is nearest, or on the corner**
/// (`BSpline::beside_corners`): a vee down from the origin, its tip a knot of its own, read against
/// each arm's own line, all round the tip and close to it.
#[test]
fn a_foot_beside_a_curves_corner_is_on_the_nearest_arm() {
    use cad_kernel::geom::Curve;
    let vee = |degree: usize,s: f64| {
        let (knots,xs): (&[f64],&[f64]) = if degree == 1 { (&[-1.,-1.,0.,1.,1.],&[-1.,0.,1.]) }
            else { (&[-1.,-1.,-1.,0.,0.,1.,1.,1.],&[-1.,-0.5,0.,0.5,1.]) };
        Curve::BSpline(Arc::new(BSpline::new(degree,knots.to_vec(),xs.iter().map(|&x| [x,0.,-s*x.abs()]).collect()).unwrap()))
    };
    for degree in [1,2] { for s in [0.3,1.,2.] {
        let c = vee(degree,s);
        for r in [1e-4,2e-3,0.01,0.03,0.05,0.2] { for k in 0..72 {
            let (y,x) = (TAU*k as f64/72.).sin_cos();
            let p = [r*x,0.,r*y];
            // (each arm's line, its foot held short of the tip)
            let least = [-1.,1.].map(|w: f64| {
                let at = ((w*p[0]-s*p[2])/(1.+s*s)).clamp(0.,1.);
                (p[0]-w*at).hypot(p[2]+s*at)
            }).into_iter().fold(f64::INFINITY,f64::min);
            let q = c.point(c.inverse(p));
            let d = (p[0]-q[0]).hypot(p[2]-q[2]);
            assert!((d-least).abs() < 1e-12,"degree {degree}, slope {s}, {p:?}: {d} off its foot, {least} off the curve");
        } }
    } }
}
