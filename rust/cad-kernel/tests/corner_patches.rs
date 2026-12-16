//! **A corner where three rolled runs meet between curved faces** (#1154 item 4): a box whose top
//! is a shallow bicubic sheet, its three edges at a corner each rolled by a ball of 3 (`roll`), the
//! corner closed by the ball touching all three faces (`corner_at`): the cell the three sections
//! through its centre cut from the corner, less the ball. Each run is cut off at its section there
//! (`Corner::trimmed`), and the four meet in the sections alone.
//!
//! Apart from the kernel: the ball's centre `(r, r, z)`, `r` below the sheet along its normal,
//! found by Newton's method on the sheet's own polynomials; its touches; and the ball's triangle
//! between them, bounded by great circles (each section passes through the centre), of area `r² E`
//! and cone `r³ E / 3`, `E` its spherical excess (Van Oosterom and Strackee's). The patch's area
//! is held to `r² E`, the piece's volume to the cell's (cut from the body by the three section
//! planes) less `r³ E / 3`, each to 1e-9; and the canals meet the patch along its arcs, each
//! point on both and their normals one.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,kept};
use cad_kernel::geom::tolerance;
use cad_kernel::nurbs::Net;
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;

const R: f64 = 3.;

fn sub(a: [f64;3],b: [f64;3]) -> [f64;3] { [a[0]-b[0],a[1]-b[1],a[2]-b[2]] }
fn dot(a: [f64;3],b: [f64;3]) -> f64 { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
fn cross(a: [f64;3],b: [f64;3]) -> [f64;3] { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
fn norm(a: [f64;3]) -> f64 { dot(a,a).sqrt() }
fn unit(a: [f64;3]) -> [f64;3] { let n = norm(a); [a[0]/n,a[1]/n,a[2]/n] }

/// The sheet: a bicubic patch over x in [−10, 50] and y in [−10, 40], its poles evenly spaced in
/// both, so `x` and `y` run linearly in its parameters, its heights about 20 a few apart.
fn sheet() -> Net {
    let h = |i: usize,j: usize| 20.+[0.,1.5,-1.,0.5][i]+[0.,-1.,1.5,0.][j]+0.2*(i*j) as f64;
    let poles = (0..4).map(|i| (0..4).map(|j| [-10.+20.*i as f64,-10.+50./3.*j as f64,h(i,j)]).collect()).collect();
    let k = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    Net::of(3,3,k.clone(),k,poles,None)
}

/// The box 40 × 30 under the sheet, its faces named.
fn body(net: &Net) -> Brep {
    let bx = block([0.,0.,0.],[40.,30.,30.]).unwrap();
    let cells = cad_kernel::split(&bx,&cad_kernel::sheet(net.clone()).unwrap(),tolerance(bx.size())).unwrap();
    let mut b = cells.into_iter().find(|c| c.bounds().0[2] < 1.).unwrap();
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The sheet's point at `(x, y)`'s parameters and its upward unit normal there, by differences of
/// its own polynomials.
fn on_sheet(net: &Net,[u,v]: [f64;2]) -> ([f64;3],[f64;3]) {
    let h = 1e-6;
    let du = sub(net.point(u+h,v),net.point(u-h,v));
    let dv = sub(net.point(u,v+h),net.point(u,v-h));
    let n = unit(cross(du,dv));
    (net.point(u,v),if n[2] < 0. { n.map(|x| -x) } else { n })
}

/// The ball's centre and its touch on the sheet: `(r, r, z)`, `r` below the sheet along its normal.
fn centre(net: &Net) -> ([f64;3],[f64;3]) {
    let mut uv = [(R+10.)/60.,(R+10.)/50.];
    let at = |uv: [f64;2]| { let (p,n) = on_sheet(net,uv); [p[0]-R*n[0]-R,p[1]-R*n[1]-R] };
    for _ in 0..50 {
        let f = at(uv);
        let h = 1e-7;
        let fu = at([uv[0]+h,uv[1]]).iter().zip(&f).map(|(a,b)| (a-b)/h).collect::<Vec<_>>();
        let fv = at([uv[0],uv[1]+h]).iter().zip(&f).map(|(a,b)| (a-b)/h).collect::<Vec<_>>();
        let det = fu[0]*fv[1]-fu[1]*fv[0];
        uv = [uv[0]-(f[0]*fv[1]-f[1]*fv[0])/det,uv[1]-(fu[0]*f[1]-fu[1]*f[0])/det];
    }
    let (p,n) = on_sheet(net,uv);
    ([p[0]-R*n[0],p[1]-R*n[1],p[2]-R*n[2]],p)
}

#[test]
fn a_corner_of_three_rolled_runs_under_a_sheet_is_the_balls_triangle() {
    let net = sheet();
    let b = body(&net);
    let tol = tolerance(b.size());
    let top = |x: f64,y: f64| net.point((x+10.)/60.,(y+10.)/50.)[2];
    let corner = cad_kernel::corner_at(&b,[0.,0.,top(0.,0.)],R,tol).unwrap();
    // the centre and the touches, apart from the kernel
    let (c,on_top) = centre(&net);
    assert!(norm(sub(corner.centre,c)) < 1e-9,"{:?} against {c:?}",corner.centre);
    let touches = [[0.,c[1],c[2]],[c[0],0.,c[2]],on_top];
    let [a,bb,cc] = touches.map(|t| unit(sub(t,c)));
    let excess = 2.*dot(a,cross(bb,cc)).abs().atan2(1.+dot(a,bb)+dot(bb,cc)+dot(cc,a));
    // the patch, of area `r² E`
    let patch = corner.piece.faces().iter().find(|f| f.surface.kind() == "sphere").unwrap();
    let want = R*R*excess;
    assert!((area(&corner.piece,patch)-want).abs() < 1e-9*want,"the patch {} against {want}",area(&corner.piece,patch));
    // the piece: the cell less the ball's cone over its triangle
    let mut cell = b.clone();
    for &(_,o,n) in &corner.sections { cell = kept(&cell,o,n.map(|x| -x),0.).unwrap(); }
    let want = volume(&cell)-R.powi(3)*excess/3.;
    assert!((volume(&corner.piece)-want).abs() < 1e-9*want,"the piece {} against {want}",volume(&corner.piece));
    // the runs, cut off at the corner's sections, and the corner: one piece, meeting in sections
    let mut all = corner.piece.clone();
    let mut sum = volume(&corner.piece);
    let mut canals = Vec::new();
    for at in [[0.,15.,top(0.,15.)],[20.,0.,top(20.,0.)],[0.,0.,10.]] {
        let run = cad_kernel::roll(&b,at,R,tol).unwrap();
        let cut = corner.trimmed(&run).unwrap();
        assert!(volume(&cut) < volume(&run.piece));
        sum += volume(&cut);
        all = combined(&all,&cut,Op::Union,0.).unwrap();
        canals.extend(run.piece.faces().iter().filter(|f| matches!(f.surface.kind(),"bspline" | "cylinder")).map(|f| f.surface.clone()));
    }
    assert!((volume(&all)-sum).abs() < 1e-9*sum,"{} against {sum}",volume(&all));
    let rounded = combined(&b,&all,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    assert!((volume(&b)-volume(&rounded)-sum).abs() < 1e-9*sum);
    // along each of the patch's arcs, a canal through its points, its normal the ball's (the
    // upright run's a cylinder, between planes)
    for (p,q) in [(a,bb),(bb,cc),(cc,a)] {
        for s in [0.25,0.5,0.75] {
            let w = unit([p[0]+s*(q[0]-p[0]),p[1]+s*(q[1]-p[1]),p[2]+s*(q[2]-p[2])]);
            let x = [c[0]+R*w[0],c[1]+R*w[1],c[2]+R*w[2]];
            let (off,turn) = canals.iter().map(|k| {
                let uv = k.inverse(x);
                (norm(sub(k.point(uv),x)),norm(cross(k.normal(uv).unwrap(),w)))
            }).min_by(|x,y| x.0.total_cmp(&y.0)).unwrap();
            assert!(off < 1e-7 && turn < 1e-6,"a canal {off:e} off the patch's arc, turned {turn:e} from it");
        }
    }
}

/// The same corner turned inside out: the box under the sheet cut from a block round it, a cavity
/// whose three edges at the corner are concave, and the corner filled by the ball's triangle, the
/// same piece as the box's. The runs along the sheet, cut off at the corner, meet it in their
/// sections; the upright run, ending on the sheet, is a concave run ending on a face no closed form
/// bounds, still refused (#1154 item 1).
#[test]
fn a_concave_corner_of_three_rolled_runs_over_a_sheet_is_the_balls_triangle() {
    let net = sheet();
    let inner = body(&net);
    let mut b = combined(&block([-5.,-5.,-5.],[45.,35.,35.]).unwrap(),&inner,Op::Cut,0.).unwrap();
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    let tol = tolerance(b.size());
    let top = |x: f64,y: f64| net.point((x+10.)/60.,(y+10.)/50.)[2];
    let corner = cad_kernel::corner_at(&b,[0.,0.,top(0.,0.)],R,tol).unwrap();
    let (c,on_top) = centre(&net);
    assert!(norm(sub(corner.centre,c)) < 1e-9,"{:?} against {c:?}",corner.centre);
    let [a,bb,cc] = [[0.,c[1],c[2]],[c[0],0.,c[2]],on_top].map(|t| unit(sub(t,c)));
    let excess = 2.*dot(a,cross(bb,cc)).abs().atan2(1.+dot(a,bb)+dot(bb,cc)+dot(cc,a));
    let patch = corner.piece.faces().iter().find(|f| f.surface.kind() == "sphere").unwrap();
    assert!((area(&corner.piece,patch)-R*R*excess).abs() < 1e-9*R*R*excess);
    let mut all = corner.piece.clone();
    let mut sum = volume(&corner.piece);
    for at in [[0.,15.,top(0.,15.)],[20.,0.,top(20.,0.)]] {
        let run = cad_kernel::roll(&b,at,R,tol).unwrap();
        assert!(run.concave);
        let cut = corner.trimmed(&run).unwrap();
        sum += volume(&cut);
        all = combined(&all,&cut,Op::Union,0.).unwrap();
    }
    assert!((volume(&all)-sum).abs() < 1e-9*sum,"{} against {sum}",volume(&all));
    let filled = combined(&b,&all,Op::Union,0.).unwrap();
    filled.check(1e-7).unwrap();
    assert!((volume(&filled)-volume(&b)-sum).abs() < 1e-9*sum);
    let why = cad_kernel::roll(&b,[0.,0.,10.],R,tol).err().unwrap();
    assert!(why.to_string().contains("cuts nothing off yet"),"{why}");
    // the same corner as the box's: the cell less the ball, inside out
    let convex = cad_kernel::corner_at(&inner,[0.,0.,top(0.,0.)],R,tolerance(inner.size())).unwrap();
    assert!((volume(&corner.piece)-volume(&convex.piece)).abs() < 1e-9*volume(&convex.piece));
}
