//! The kernel's offsets (`brep::offset`, cad-kernel/contract/offsets.md): a solid grown or
//! shrunk by a distance, hollowed to a wall, a sheet thickened — each built exactly as the union of
//! the pieces its points are nearest (each face's normal sweep, each crease's tube or kite, each
//! corner's ball or parallelepiped), held to its closed form to 1e-9.  And the two Boolean and
//! mesher faults the brep-bench run found (#elliptic-hole, #horn-torus): a closed rational spline
//! cut square to its sweep, a torus whose chart pinches at the middle of its box.
use gcs_core::brep::build::{cone,kept,prism,torus,Profile,ProfileEdge};
use gcs_core::brep::geom::V;
use gcs_core::brep::nurbs::BSpline;
use gcs_core::brep::offset::{grown,sheet_of,thickened,Join};
use gcs_core::brep::props::volume;
use gcs_core::brep::query::{Located,Place};
use gcs_core::brep::topo::Brep;
use std::f64::consts::PI;
use std::sync::Arc;

fn close(what: &str,a: f64,b: f64) { assert!((a-b).abs() <= 1e-9*b.abs().max(1.),"{what}: {a} against {b} ({:e})",(a-b)/b); }

/// The faces of `b` the points `on` lie inside, one each.
pub(crate) fn faces_through(b: &Brep,on: &[V]) -> Vec<usize> {
    let located = Located::new(b,1e-9*b.size());
    on.iter().map(|&p| (0..b.faces().len()).find(|&fi| {
        let q = b.faces()[fi].surface.point(located.uv(fi,p));
        (0..3).all(|k| (q[k]-p[k]).abs() <= 1e-9) && located.face_place(fi,p) == Place::In
    }).unwrap_or_else(|| panic!("no face through {p:?}"))).collect()
}

/// The cone of its apex at the origin opening to radius 3 at height 6 (its frame at the apex, its
/// radius there nothing), cut by the plane `z = 2 + 0.3 x` and kept above it; its side lifted out
/// and thickened by a half inward, onto the cone moved inward, whose radius at its origin is less
/// than nothing.  Its volume `∫∫ (t − t² κ / 2) dA`, `κ = cos α / ρ` across the generators and
/// none along them, `dA = ρ du dv`: `t sin α v²/2 − t² cos α v/2` across each generator, from where
/// it meets the plane, `v = 2 / (cos α − 0.3 sin α cos u)`, to the rim, `6 / cos α`.
pub(crate) fn apex_cone_thickened_inward() -> (Brep,f64) {
    let pointed = cone([0.;3],[0.,0.,1.],0.,3.,6.).unwrap();
    let n = [-0.3f64,0.,1.];
    let l = (n[0]*n[0]+n[2]*n[2]).sqrt();
    let cut = kept(&pointed,[0.,0.,2.],n.map(|x| x/l),0.).unwrap();
    let sides: Vec<usize> = (0..cut.faces().len()).filter(|&f| cut.faces()[f].surface.kind() == "cone").collect();
    let sheet = sheet_of(&cut,&sides).unwrap();
    assert!(sheet.faces().iter().all(|f| !f.reversed));
    let t = 0.5;
    let solid = thickened(&sheet,[-t,0.],Join::Round).unwrap();
    let alpha = 0.5f64.atan();
    let (sa,ca) = alpha.sin_cos();
    let g = |v: f64| t*sa*v*v/2.-t*t*ca*v/2.;
    (solid,turn(|u| g(6./ca)-g(2./(ca-0.3*sa*u.cos()))))
}

/// The frustum `ρ = R₀ + m z` over `0 ≤ z ≤ 6` (`m = −1/3`, from 3 down to 1), cut by the plane
/// `z = 3 + x tan β` and kept below it.
pub(crate) fn cut_cone(beta: f64) -> Brep {
    let frustum = cone([0.;3],[0.,0.,1.],3.,1.,6.).unwrap();
    kept(&frustum,[0.,0.,3.],[beta.sin(),0.,-beta.cos()],0.).unwrap()
}

/// The trapezoid rule over a turn, exact to rounding for a smooth periodic integrand at this many
/// points.
fn turn(f: impl Fn(f64) -> f64) -> f64 {
    let n = 4096;
    (0..n).map(|k| f(2.*PI*k as f64/n as f64)).sum::<f64>()*2.*PI/n as f64
}

/// `cut_cone(π/6)` grown by 1 (`a_cone_cut_aslant_grown_is_steiners`): its moved side on a cone
/// stood back along its axis, its edges carried along the normal.
pub(crate) fn cone_cut_aslant_grown() -> Brep { grown(&cut_cone(PI/6.),1.,Join::Round).unwrap() }

/// The torus's faces of `cut_torus(2, 12°, 0.4)` lifted out and thickened outward by a half
/// (`a_torus_cut_aslant_shrunk_and_its_face_thickened`).
pub(crate) fn torus_face_cut_aslant_thickened() -> Brep {
    let ring = cut_torus(2.,12f64.to_radians(),0.4);
    let tori: Vec<usize> = (0..ring.faces().len()).filter(|&f| ring.faces()[f].surface.kind() == "torus").collect();
    thickened(&sheet_of(&ring,&tori).unwrap(),[0.,0.5],Join::Round).unwrap()
}

/// `cut_trough`'s side lifted out and thickened by 1 toward its focus
/// (`a_spline_extrusion_cut_aslant_is_thickened`).
pub(crate) fn spline_extrusion_cut_aslant_thickened() -> Brep {
    let cut = cut_trough();
    let side = sheet_of(&cut,&faces_through(&cut,&[[0.,1.,0.]])).unwrap();
    thickened(&side,toward_focus(&side,1.),Join::Round).unwrap()
}

/// The torus about `z` of middle radius 5 and tube `r` kept below the plane `z = c + x tan β`,
/// which cuts every meridian circle (a ring, two spiric curves round it).
pub(crate) fn cut_torus(r: f64,beta: f64,c: f64) -> Brep {
    kept(&torus([0.;3],[0.,0.,1.],5.,r).unwrap(),[0.,0.,c],[beta.sin(),0.,-beta.cos()],0.).unwrap()
}

/// The parabolic trough's profile, `z = x²/8` over `|x| ≤ 4` as a quadratic Bézier closed by the
/// line `z = 2`, swept 10 along `y`, cut by the plane `y = 6 + 0.3 x + 0.2 z` and kept short of it:
/// its curved side a spline swept along a line (`Surface::Extrusion`), bounded at the cut by no
/// parameter line of it.
pub(crate) fn cut_trough() -> Brep {
    let parabola = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[-4.,0.,2.],[0.,0.,-2.],[4.,0.,2.]]).unwrap();
    let section = Profile {origin:[0.;3],normal:[0.,1.,0.],names:Vec::new(),
        loops:vec![vec![ProfileEdge::Spline(Arc::new(parabola)),ProfileEdge::Line {a:[4.,0.,2.],b:[-4.,0.,2.]}]]};
    let trough = prism(&section,0.,10.).unwrap();
    let n = [0.3f64,-1.,0.2];
    let l = (n[0]*n[0]+n[1]*n[1]+n[2]*n[2]).sqrt();
    kept(&trough,[0.,6.,0.],n.map(|x| x/l),0.).unwrap()
}

/// A spline swept along a line, cut aslant so its boundary is no parameter line of it: its offset
/// keeps its parameters (`Surface::normal_moved`, the sweep read as its sheet), so the face lifted
/// out as a sheet and thickened by 1 toward its focus is the face moved on the sheet's exact
/// offset, its edges carried along the normal, walled by the normals along them — its volume
/// `∫ (t − t² κ / 2) dA`, the sheet's curvature `κ = (1/4) / (1 + x²/16)^{3/2}` across it and none
/// along it, `dA = √(1 + x²/16) (6 + 0.3 x + 0.2 x²/8) dx`, by Gauss's rule, independently of the
/// solid.  Thickened past its least radius of curvature, 4 at the vertex, it folds and is refused.
#[test]
fn a_spline_extrusion_cut_aslant_is_thickened() {
    let cut = cut_trough();
    let side = sheet_of(&cut,&faces_through(&cut,&[[0.,1.,0.]])).unwrap();
    assert_eq!(side.faces()[0].surface.kind(),"extrusion");
    let th = 1.;
    let t = thickened(&side,toward_focus(&side,th),Join::Round).unwrap();
    t.check(1e-7).unwrap();
    let want = crate::swept_slid::gauss(&|x| {
        let g = 1.+x*x/16.;
        (th-th*th*0.25/g.powf(1.5)/2.)*g.sqrt()*(6.+0.3*x+0.2*x*x/8.)
    },-4.,4.,16);
    close("volume",volume(&t),want);
    let e = thickened(&side,toward_focus(&side,5.),Join::Round).unwrap_err();
    assert!(e.msg.contains("folds"),"{e}");
}

/// `[0, h]` or `[−h, 0]`: a sheet's single face thickened by `h` toward the side `+z` its middle
/// faces, the focus of each sheet here.
fn toward_focus(sheet: &Brep,h: f64) -> [f64;2] {
    let f = &sheet.faces()[0];
    if (f.surface.normal([0.5,0.5]).unwrap()[2] > 0.) != f.reversed { [0.,h] } else { [-h,0.] }
}

/// The paraboloid `z = (x² + y²)/8` over the square `|x|, |y| ≤ a`, a biquadratic Bézier sheet
/// (exact: each middle pole where the parabola's end tangents meet, `−a²/8`), thickened by `h`
/// toward its focus.
pub(crate) fn thickened_dish(a: f64,h: f64) -> Brep {
    use gcs_core::brep::nurbs::Net;
    let z = a*a/8.;
    let xs = [(-a,z),(0.,-z),(a,z)];
    let net = Net {du:2,dv:2,uknots:vec![0.,0.,0.,1.,1.,1.],vknots:vec![0.,0.,0.,1.,1.,1.],weights:None,
        poles:xs.iter().map(|&(x,zx)| xs.iter().map(|&(y,zy)| [x,y,zx+zy]).collect()).collect()};
    let dish = gcs_core::brep::build::sheet(net).unwrap();
    thickened(&dish,toward_focus(&dish,h),Join::Round).unwrap()
}

/// A sheet curved both ways, the paraboloid `z = (x² + y²)/8` over the square `|x|, |y| ≤ 3` (a
/// biquadratic Bézier, exact), thickened by 1 toward its focus: its sides are no planes, each the
/// ruled wall of the sheet's normals along a parabola (a `Blend` between the edge and its
/// carried copy), and its volume is Steiner's, `∫ (t − t² (κ₁ + κ₂)/2 + t³ κ₁κ₂/3) dA` over the
/// sheet — here integrated by Gauss's rule over the square, independently of the solid.
#[test]
fn a_sheet_curved_both_ways_is_thickened_to_steiners_volume() {
    let (a,th) = (3f64,1f64);
    let t = thickened_dish(a,th);
    t.check(1e-7).unwrap();
    let mut kinds: Vec<&str> = t.faces().iter().map(|f| f.surface.kind()).collect();
    kinds.sort();
    assert_eq!(kinds,["blend","blend","blend","blend","bspline","offset"]);
    // Gauss–Legendre on 16 panels of 8 points each way
    let panels = 16;
    let h = a/panels as f64;
    let nodes: Vec<(f64,f64)> = (0..panels).flat_map(|k| gcs_core::integral::GAUSS8.map(|(x,w)| (-a+h*(2*k+1) as f64+h*x,h*w))).collect();
    let mut steiner = 0.;
    for &(x,wx) in &nodes { for &(y,wy) in &nodes {
        // `z = f(x, y)`: `f_x = x/4`, `f_xx = f_yy = 1/4`, `f_xy = 0`
        let (fx,fy) = (x/4.,y/4.);
        let w = (1.+fx*fx+fy*fy).sqrt();
        let mean2 = 0.25*((1.+fy*fy)+(1.+fx*fx))/w.powi(3);
        let gauss = 1./16./w.powi(4);
        steiner += wx*wy*w*(th-th*th*mean2/2.+th.powi(3)*gauss/3.);
    } }
    close("volume",volume(&t),steiner);
}
