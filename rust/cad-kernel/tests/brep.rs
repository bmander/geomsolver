//! The Rust B-rep kernel's primitives (docs/rust-kernel-plan.md, rung 1), held to arithmetic:
//! every prism and revolution a valid closed boundary, and its volume — read off its loops by
//! Green's theorem, nothing meshed — the closed form to rounding.
use cad_kernel::build::{prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{Frame,Rigid,V};
use cad_kernel::props::volume;
use std::f64::consts::{PI,TAU};

fn line(a: V,b: V) -> ProfileEdge { ProfileEdge::Line {a,b} }
/// An arc in the plane with normal `n`, turning about it from `a0` to `a1`, angles from `x`.
fn arc(c: V,r: f64,n: V,x: V,span: Option<[f64;2]>) -> ProfileEdge {
    ProfileEdge::Arc {frame:Frame::new(c,n,x),r,span}
}
pub(crate) fn poly(pts: &[V]) -> Vec<ProfileEdge> { (0..pts.len()).map(|i| line(pts[i],pts[(i+1)%pts.len()])).collect() }

fn close(a: f64,b: f64) { assert!((a-b).abs() <= 1e-11*b.abs().max(1.),"{a} against {b} ({:e})",(a-b)/b); }

/// brep-bench's boolean/unequal-lens-aslant: the meeting passes within 0.0011 of the
/// smaller ball's south pole. Its parameters turn sharply there, but its measures are the
/// same two spherical caps however the balls' charts are placed.
#[test]
fn an_unequal_lens_near_a_pole_measures_its_spherical_caps() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::sphere;
    let (r,s) = (5.511f64,3.317f64);
    let centre = [4.231,3.467,2.653];
    let d = cad_kernel::util::space::norm(centre);
    let x = (d*d+r*r-s*s)/(2.*d);
    let (h,k) = (r-x,s-(d-x));
    let v = PI*(h*h*(3.*r-h)+k*k*(3.*s-k))/3.;
    let area = 2.*PI*(r*h+s*k);
    for axis in [[0.,0.,1.],[1.,0.,0.],[0.3,0.2,1.]] {
        let a = sphere([0.;3],axis,r).unwrap();
        let b = sphere(centre,axis,s).unwrap();
        let lens = combined(&a,&b,Op::Common,0.).unwrap();
        lens.check(1e-8).unwrap();
        close(volume(&lens),v);
        close(total_area(&lens),area);
    }
}

const XY: V = [0.,0.,1.];
/// The plane of x and z, seen from +y: an angle about it turns x toward −z.
const XZ: V = [0.,1.,0.];

#[test]
fn a_rectangle_swept_is_its_area_times_its_depth() {
    let p = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&[[0.,0.,0.],[3.,0.,0.],[3.,2.,0.],[0.,2.,0.]])]};
    let b = prism(&p,-1.5,2.5).unwrap();
    b.check(1e-9).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(6,12,8));
    close(volume(&b),24.);
    // either way round, and written clockwise
    let q = Profile {loops:vec![poly(&[[0.,0.,0.],[0.,2.,0.],[3.,2.,0.],[3.,0.,0.]])],..p.clone()};
    close(volume(&prism(&q,2.5,-1.5).unwrap()),24.);
}

#[test]
fn a_bored_and_rounded_plate_is_its_area_times_its_depth() {
    // a slot: two sides and two half-circle ends, with a round hole and a square one
    let (w,r) = (6.,1.5);
    let mut outer = vec![line([0.,-r,0.],[w,-r,0.]),line([w,r,0.],[0.,r,0.])];
    outer.push(arc([w,0.,0.],r,XY,[1.,0.,0.],Some([-PI/2.,PI/2.])));
    outer.push(arc([0.,0.,0.],r,XY,[1.,0.,0.],Some([PI/2.,3.*PI/2.])));
    let hole = vec![arc([0.,0.,0.],0.5,XY,[1.,0.,0.],None)];
    let square = poly(&[[3.,-0.5,0.],[4.,-0.5,0.],[4.,0.5,0.],[3.,0.5,0.]]);
    let p = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![outer,hole,square]};
    let b = prism(&p,0.,2.).unwrap();
    b.check(1e-9).unwrap();
    close(volume(&b),2.*(w*2.*r+PI*r*r-PI*0.25-1.));
}

#[test]
fn a_circle_swept_is_a_cylinder_seamed_once() {
    let p = Profile {names:vec![],origin:[1.,2.,3.],normal:[1.,1.,1.],loops:vec![vec![arc([1.,2.,3.],2.,[1.,1.,1.],[1.,-1.,0.],None)]]};
    let b = prism(&p,0.,5.).unwrap();
    b.check(1e-9).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(3,3,2));
    close(volume(&b),PI*4.*5.);
}

#[test]
fn turned_whole_profiles_are_their_solids_of_revolution() {
    let turn = |loops: Vec<Vec<ProfileEdge>>,angle: f64| {
        let b = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops},[0.;3],[0.,0.,1.],angle).unwrap();
        b.check(1e-9).unwrap();
        b
    };
    let (r,h,r0) = (2.,3.,0.5);
    // a cylinder, from a rectangle against the axis
    let b = turn(vec![poly(&[[0.,0.,0.],[r,0.,0.],[r,0.,h],[0.,0.,h]])],TAU);
    assert_eq!(b.faces().len(),3);
    close(volume(&b),PI*r*r*h);
    // a tube, from one off it
    close(volume(&turn(vec![poly(&[[r0,0.,0.],[r,0.,0.],[r,0.,h],[r0,0.,h]])],TAU)),PI*(r*r-r0*r0)*h);
    // a cone, and a truncated one
    close(volume(&turn(vec![poly(&[[0.,0.,0.],[r,0.,0.],[0.,0.,h]])],TAU)),PI*r*r*h/3.);
    close(volume(&turn(vec![poly(&[[0.,0.,0.],[r,0.,0.],[r0,0.,h],[0.,0.,h]])],TAU)),PI*h*(r*r+r*r0+r0*r0)/3.);
    // an upside-down cone, its apex below
    close(volume(&turn(vec![poly(&[[0.,0.,0.],[r,0.,h],[0.,0.,h]])],TAU)),PI*r*r*h/3.);
    // a ball: a half-circle against the axis
    let ball = turn(vec![vec![arc([0.,0.,1.],r,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),line([0.,0.,1.-r],[0.,0.,1.+r])]],TAU);
    assert_eq!(ball.faces().len(),1);
    close(volume(&ball),4./3.*PI*r*r*r);
    // a torus: a circle off the axis
    let torus = turn(vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]],TAU);
    assert_eq!((torus.faces().len(),torus.edges().len()),(1,2));
    close(volume(&torus),2.*PI*PI*3.*1.);
    // a turned rounded ring: a rectangle whose outer corners are quarter-rounds
    let (a,b0,c,rr) = (1.,4.,2.,0.5);
    let ring = vec![line([a,0.,0.],[b0-rr,0.,0.]),arc([b0-rr,0.,rr],rr,XZ,[1.,0.,0.],Some([0.,PI/2.])),
        line([b0,0.,rr],[b0,0.,c-rr]),arc([b0-rr,0.,c-rr],rr,XZ,[1.,0.,0.],Some([-PI/2.,0.])),
        line([b0-rr,0.,c],[a,0.,c]),line([a,0.,c],[a,0.,0.])];
    // Pappus: 2π times the moment about the axis — the rectangle's, less each corner cut off,
    // whose centroid sits (10 − 3π)/(12 − 3π) of the radius in from the sharp corner
    let quarter = (1.-PI/4.)*rr*rr;
    let corner = quarter*(b0-rr*(10.-3.*PI)/(12.-3.*PI));
    close(volume(&turn(vec![ring],TAU)),TAU*((b0*b0-a*a)/2.*c-2.*corner));
}

#[test]
fn a_partial_turn_is_its_share_of_the_whole_with_two_caps() {
    let (r,h,r0) = (2.,3.,0.5);
    let tube = vec![poly(&[[r0,0.,0.],[r,0.,0.],[r,0.,h],[r0,0.,h]])];
    let solid = vec![poly(&[[0.,0.,0.],[r,0.,0.],[r,0.,h],[0.,0.,h]])];
    for (loops,whole) in [(tube,PI*(r*r-r0*r0)*h),(solid,PI*r*r*h)] {
        for angle in [PI/2.,-PI/3.,5.] {
            let b = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:loops.clone()},[0.;3],[0.,0.,1.],angle).unwrap();
            b.check(1e-9).unwrap();
            close(volume(&b),whole*angle.abs()/TAU);
        }
    }
    // a quarter of a ball and of a torus
    let ball = vec![arc([0.,0.,0.],r,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),line([0.,0.,-r],[0.,0.,r])];
    let b = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![ball]},[0.;3],[0.,0.,1.],PI/2.).unwrap();
    b.check(1e-9).unwrap();
    close(volume(&b),PI*r*r*r/3.);
    let torus = vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]];
    let b = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:torus},[0.;3],[0.,0.,1.],PI/2.).unwrap();
    b.check(1e-9).unwrap();
    close(volume(&b),PI*PI*3./2.);
}

/// The sphere, the cone and the torus by their numbers: each valid, of the faces its revolution
/// has, its volume and area the closed forms', wherever it stands and however its axis leans.
#[test]
fn the_sphere_the_cone_and_the_torus_are_their_closed_forms() {
    use cad_kernel::build::{cone,sphere,torus};
    use cad_kernel::topo::Brep;
    let area = |b: &Brep| b.faces().iter().map(|f| cad_kernel::props::area(b,f)).sum::<f64>();
    let shape = |b: &Brep| (b.faces().len(),b.edges().len(),b.vertices().len());
    for (o,axis) in [([0.;3],XY),([1.,-2.,3.],[0.3,-0.4,0.8])] {
        let r = 2.5;
        let b = sphere(o,axis,r).unwrap();
        b.check(1e-9).unwrap();
        // its seam and a degenerate edge at each pole
        assert_eq!(shape(&b),(1,3,2));
        close(volume(&b),4./3.*PI*r*r*r);
        close(area(&b),4.*PI*r*r);
        // a frustum, a cone either way up, and a cylinder; each base and top a disc, the side
        // its slant height times the mean circumference
        let h = 3.;
        for (r0,r1,faces) in [(2.,0.5,3),(2.,0.,2),(0.,2.,2),(1.5,1.5,3)] {
            let b = cone(o,axis,r0,r1,h).unwrap();
            b.check(1e-9).unwrap();
            assert_eq!(b.faces().len(),faces,"r0 {r0}, r1 {r1}");
            close(volume(&b),PI*h*(r0*r0+r0*r1+r1*r1)/3.);
            close(area(&b),PI*(r0+r1)*(h*h+(r0-r1)*(r0-r1)).sqrt()+PI*(r0*r0+r1*r1));
        }
        let (big,small) = (4.,1.25);
        let b = torus(o,axis,big,small).unwrap();
        b.check(1e-9).unwrap();
        assert_eq!((b.faces().len(),b.edges().len()),(1,2));
        close(volume(&b),2.*PI*PI*big*small*small);
        close(area(&b),4.*PI*PI*big*small);
    }
    // each stands where it was put: its box the closed form's
    let (lo,hi) = sphere([1.,2.,3.],XY,2.).unwrap().bounds();
    for k in 0..3 { assert!((lo[k]-([1.,2.,3.][k]-2.)).abs() < 1e-9 && (hi[k]-([1.,2.,3.][k]+2.)).abs() < 1e-9); }
    let (lo,hi) = torus([0.;3],XY,4.,1.).unwrap().bounds();
    assert!((lo[0]+5.).abs() < 1e-9 && (hi[0]-5.).abs() < 1e-9 && (lo[2]+1.).abs() < 1e-9 && (hi[2]-1.).abs() < 1e-9);
    let (lo,hi) = cone([0.;3],[0.,0.,-1.],2.,0.,3.).unwrap().bounds();
    assert!((lo[2]+3.).abs() < 1e-9 && hi[2].abs() < 1e-9,"a cone runs along its axis: {lo:?} {hi:?}");
    // what is no such solid is refused, never built
    assert!(sphere([0.;3],XY,0.).is_err());
    assert!(sphere([0.;3],[0.;3],1.).is_err());
    assert!(sphere([0.;3],XY,f64::NAN).is_err());
    assert!(cone([0.;3],XY,0.,0.,1.).is_err());
    assert!(cone([0.;3],XY,1.,-0.5,1.).is_err());
    assert!(cone([0.;3],XY,1.,0.5,0.).is_err());
    assert!(torus([0.;3],XY,1.,1.).is_err());
    assert!(torus([0.;3],XY,1.,2.).is_err());
    assert!(torus([0.;3],XY,3.,0.).is_err());
}

/// **A cone bounded by a NURBS surface with a pole** (brep-bench's geometry/nurbs-cone): its side
/// a rational 9 × 2 net — the base circle as nine rational quadratic poles, its second row nine
/// copies of the apex — sewn to the disc closing its base (`sew::sewn`). The row at the apex is a
/// degenerate edge, the net's first and last iso-u rails its seam, the circle the edge the two
/// faces share; its volume and area the closed forms, whichever way the disc was built facing and
/// in whichever order the faces were given.
#[test]
fn a_nurbs_cone_is_its_side_sewn_to_its_base() {
    use cad_kernel::build::{disc,face,sheet};
    use cad_kernel::sew::sewn;
    use cad_kernel::topo::EdgeCurve;
    let (r,h) = (5.,10.);
    let side = sheet(rational_tube([r,0.],[0.,h],0.,1.)).unwrap();
    for n in [[0.,0.,-1.],XY] {
        let base = face(&disc([0.;3],n,r)).unwrap();
        for pieces in [vec![side.clone(),base.clone()],vec![base,side.clone()]] {
            let b = sewn(&pieces,1e-7).unwrap();
            assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(2,3,2));
            assert_eq!(b.edges().iter().filter(|e| matches!(e.curve,EdgeCurve::Degenerate)).count(),1);
            sewn_holds(&b,PI*r*r*h/3.,PI*r*r+PI*r*(r*r+h*h).sqrt());
        }
    }
}

/// A sewn solid valid, its volume and area the closed forms, meshed to within its volume and
/// written as STEP that reads back as it.
fn sewn_holds(b: &cad_kernel::topo::Brep,v: f64,area: f64) {
    b.check(1e-9).unwrap();
    close(volume(b),v);
    close(total_area(b),area);
    let m = cad_kernel::mesh::mesh(b,1e-3*b.size(),0.1).unwrap();
    assert!((mesh_volume(&m)/v-1.).abs() < 1e-2);
    let text = cad_kernel::step::write(b,"sewn",1e-7,cad_kernel::step::Fit::Exact).unwrap();
    cad_kernel::step_check::verify(&text,&cad_kernel::step_check::Solid::of(b)).unwrap();
}

/// The six faces of the box `lo`–`hi` apart, each a plane face facing along its axis's `+`
/// whichever side it bounds; the top (`z = hi`) in two halves where `halved`.
fn box_faces(lo: V,hi: V,halved: bool) -> Vec<cad_kernel::topo::Brep> {
    use cad_kernel::build::face;
    let rect = |n: V,pts: [V;4]| face(&Profile {names:vec![],origin:pts[0],normal:n,loops:vec![poly(&pts)]}).unwrap();
    let [x0,y0,z0] = lo;
    let [x1,y1,z1] = hi;
    let mid = 0.5*(x0+x1);
    let mut faces = vec![
        rect(XY,[[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0]]),
        rect([1.,0.,0.],[[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]]),
        rect([1.,0.,0.],[[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]]),
        rect(XZ,[[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]]),
        rect(XZ,[[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1]]),
    ];
    if halved {
        faces.push(rect(XY,[[x0,y0,z1],[mid,y0,z1],[mid,y1,z1],[x0,y1,z1]]));
        faces.push(rect(XY,[[mid,y0,z1],[x1,y0,z1],[x1,y1,z1],[mid,y1,z1]]));
    } else {
        faces.push(rect(XY,[[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]]));
    }
    faces
}

/// Faces sewn as tolerant topology has them (`sew::sewn`): a box's faces each built facing any way
/// turned outward; its top in two halves cutting the sides' top edges where they meet; a box
/// inside it a void, turned inward; faces a hair apart (well within the tolerance) one boundary.
/// What is no solid is refused by what it is: a face missing leaves an edge bounding one face
/// (`Open`), a third face along an edge no manifold.
#[test]
fn faces_sewn_are_a_solid_by_tolerant_topology() {
    use cad_kernel::sew::sewn;
    use cad_kernel::Kind;
    let b = sewn(&box_faces([0.;3],[3.,2.,1.],false),1e-7).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(6,12,8));
    close(volume(&b),6.);
    // the top in two: each long side's top edge cut where they meet
    let b = sewn(&box_faces([0.;3],[3.,2.,1.],true),1e-7).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(7,15,10));
    close(volume(&b),6.);
    // a void
    let mut faces = box_faces([-2.;3],[2.;3],false);
    faces.extend(box_faces([-1.;3],[1.;3],true));
    let b = sewn(&faces,1e-7).unwrap();
    close(volume(&b),56.);
    // a hair apart
    let mut faces = box_faces([0.;3],[1.;3],false);
    faces[0] = faces[0].moved(&Rigid {t:[0.,0.,3e-8],..Rigid::identity()});
    let b = sewn(&faces,1e-7).unwrap();
    assert!((volume(&b)-1.).abs() < 1e-6);
    // refused
    let mut faces = box_faces([0.;3],[1.;3],false);
    faces.pop();
    assert_eq!(sewn(&faces,1e-7).unwrap_err().kind,Kind::Open);
    // two boxes touching along an edge: four faces along it
    let mut faces = box_faces([0.;3],[1.;3],false);
    faces.extend(box_faces([1.,1.,0.],[2.,2.,1.],false));
    assert_eq!(sewn(&faces,1e-7).unwrap_err().kind,Kind::NotManifold);
}

/// The side of the tube about z from `z0` to `z1` as a rational 9 × 2 net, of radius `r[0]` at
/// `z0` and `r[1]` at `z1` (a cone where one is 0): its circle the nine-pole rational quadratic
/// (`nurbs::arc`) begun at the angle `start`, over `[0, 1]`, and reparametrised by `c` (each
/// quarter's weights `(1, w, 1)` made `(1, w c, c²)` and scaled to meet the next: the same circle,
/// run at another pace unless `c` is 1).
fn rational_tube(r: [f64;2],[z0,z1]: [f64;2],start: f64,c: f64) -> cad_kernel::nurbs::Net {
    let ring = |r: f64,z: f64| cad_kernel::nurbs::arc(&Frame::new([0.,0.,z],XY,[start.cos(),start.sin(),0.]),r,[0.,TAU]);
    let (low,high) = (ring(r[0],z0),ring(r[1],z1));
    let weights = low.weights.as_ref().unwrap().iter().enumerate().map(|(i,&w)| { let w = w*c.powi(i as i32); vec![w,w] }).collect();
    cad_kernel::nurbs::Net::of(2,1,low.knots.iter().map(|k| k/TAU).collect(),vec![0.,0.,1.,1.],low.poles.iter().zip(&high.poles).map(|(&a,&b)| vec![a,b]).collect(),Some(weights))
}

/// **Two stretches of a sheet fitted either side of a cut are sewn along it as one row** (#942 F3,
/// `sew::sewn_open`, no sweep in it): a wavy bicubic net cut at the middle of its `v` as a ring's
/// tube is cut where its contact changes shape, each stretch a billionth of the net's `v` clear of
/// the cut (as the ring road fits them, its rows nowhere on the cut), the one split in two along
/// `u` and the other in three at other places. Each stretch's row is the other's edge lying along
/// it — by construction one row, the cut's, whatever the two rows' parameters read. Sewn, it is
/// one sheet: every edge on the row cut at the other's corners and paired, nothing on it left
/// free, and no edge farther off its faces than the two rows stand apart. (Rows told apart by
/// their parameters' values — the half turn's two stretches, rows 6.3e-9 of the roll apart —
/// sewed nothing, and each stretch's row, lying along the next stretch's sheet, was searched for
/// where it met it, and not proved.)
#[test]
fn two_stretches_of_a_sheet_fitted_either_side_of_a_cut_are_sewn_along_it_as_one_row() {
    use cad_kernel::build::grid_sheet;
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    use cad_kernel::sew::{parts,sewn_open};
    let (rows,cols) = (7,9);
    let pts: Vec<V> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let (x,y) = (-4.+8.*i as f64/(rows-1) as f64,-4.+8.*j as f64/(cols-1) as f64);
        [x,y,0.5*(0.6*x).sin()*(0.4*y+0.2).cos()]
    })).collect();
    let net = interpolate_net(&pts,rows,cols,Parametrization::ChordLength).unwrap();
    let [[a,z],[c,d]] = net.domain();
    let m = 0.5*(c+d);
    let eps = 1e-9*(d-c);
    let at = |f: f64| a+(z-a)*f;
    let below = grid_sheet(&net.segment([a,z],[c,m-eps]),&[a,at(0.4),z],&[c,m-eps],&["l".into(),"r".into()],
        [false,false]).unwrap();
    let above = grid_sheet(&net.segment([a,z],[m+eps,d]),&[a,at(0.3),at(0.7),z],&[m+eps,d],
        &["l".into(),"m".into(),"r".into()],[false,false]).unwrap();
    let tol = 1e-7;
    // the cut's row: the one row there is
    let across = |uv: [f64;2]| ((uv[1]-m).abs() <= 1e-6*(d-c)).then_some(0);
    let sewn = sewn_open(&[below,above],tol,&across).unwrap();
    assert_eq!(sewn.faces().len(),5);
    assert_eq!(parts(&sewn).len(),1,"one sheet");
    let uses = sewn.uses();
    let on_row = |i: usize| {
        let u = uses[i][0];
        let (f,e) = (&sewn[u.face],&sewn.edges()[i]);
        across(f.loops[u.lp][u.at].pcurve.at(0.5*(e.t[0]+e.t[1]),e,&f.surface,sewn.vertices())).is_some()
    };
    let row: Vec<usize> = (0..sewn.edges().len()).filter(|&i| on_row(i)).collect();
    // the row cut at both stretches' corners (at 0.3, 0.4 and 0.7): four edges, each bounding two
    assert_eq!(row.len(),4,"the row in four");
    // and each no farther off its faces than the two rows stand apart (twice, for the curve's fit)
    let apart = (0..=64).map(|k| at(k as f64/64.))
        .map(|u| cad_kernel::util::space::distance(net.point(u,m-eps),net.point(u,m+eps))).fold(0.,f64::max);
    assert!(apart > 0. && apart < tol);
    for &i in &row {
        assert_eq!(uses[i].len(),2,"row edge {i} bounds {} faces",uses[i].len());
        assert!(sewn.edges()[i].tol() <= 2.*apart,"row edge {i} stands {:e} off a face it bounds, the rows {apart:e} apart",
            sewn.edges()[i].tol());
    }
}

/// **Curved faces sewn across curves parametrised apart** (`sew::sewn`): a column of three tubes
/// end to end — a rational net whose circle begins at 0, one begun a quarter turn on and run at
/// another pace, the analytic cylinder a prism's side begun at 2 rad — capped by discs whose
/// circles begin at 1 rad and 3 rad, one built facing in. At each joint the two circles' vertices
/// stand apart, so each closed circle is cut at the other's and the halves paired; where both
/// faces are nets, the dropped half takes the kept curve inverted onto a net, where a net meets the
/// cylinder, inverted onto the cylinder across its seam. The measures are the closed forms, and
/// every edge lies on the faces it bounds; in either order of the pieces, which changes which
/// net's curve is kept.
#[test]
fn curved_faces_sewn_across_curves_parametrised_apart() {
    use cad_kernel::build::{face,sheet};
    use cad_kernel::sew::sewn;
    let (r,h) = (2.,1.5);
    let circle = |z: f64,n: V,start: f64| face(&Profile {names:vec![],origin:[0.,0.,z],normal:n,
        loops:vec![vec![arc([0.,0.,z],r,n,[start.cos(),start.sin(),0.],None)]]}).unwrap();
    // the prism's side alone, its caps left out
    let prism_side = {
        let p = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![arc([0.;3],r,XY,[2_f64.cos(),2_f64.sin(),0.],None)]]},
            2.*h,3.*h).unwrap();
        p.sub(&[cad_kernel::FaceId(0)])
    };
    let pieces = vec![
        circle(0.,XY,1.),
        sheet(rational_tube([r,r],[0.,h],0.,1.)).unwrap(),
        sheet(rational_tube([r,r],[h,2.*h],PI/2.,1.5)).unwrap(),
        prism_side,
        circle(3.*h,XY,3.),
    ];
    for pieces in [pieces.clone(),pieces.into_iter().rev().collect()] {
        let b = sewn(&pieces,1e-7).unwrap();
        // four circles each in two halves, three seams; two vertices a level
        assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(5,11,8));
        // the uses that take the kept curve inverted: the later net's two halves at its joint with
        // the first's, and the cylinder's two at its joint with a net (each disc's on its plane)
        use cad_kernel::geom::Surface;
        let inverted = |f: &cad_kernel::topo::Face| f.loops[0].iter()
            .filter(|c| matches!(c.pcurve,cad_kernel::topo::Pcurve::Inverse {..})).count();
        let curved: Vec<(bool,usize)> = b.faces().iter().filter(|f| !matches!(f.surface,Surface::Plane(_)))
            .map(|f| (matches!(f.surface,Surface::BSpline(..)),inverted(f))).collect();
        let nets: Vec<usize> = curved.iter().filter(|c| c.0).map(|c| c.1).collect();
        assert_eq!(nets,[0,2],"the first net given keeps its curve");
        assert!(curved.iter().any(|&c| c == (false,2)));
        let worst = b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
        assert!(worst < 1e-9,"an edge {worst:e} off a face it bounds");
        sewn_holds(&b,PI*r*r*3.*h,2.*PI*r*3.*h+2.*PI*r*r);
    }
}

/// **A plane through a torus's axis meets it in its meridian either side** (#996): two circles of
/// the tube's radius about the points `±|big|` across the axis, in closed form — apart on a ring
/// torus, touching on the axis on a horn, crossing at the poles on a spindle, where each runs on
/// across the axis into the lemon — each point of them on the plane and on the torus as its
/// parameters reach it (a spindle's lemon is its circle drawn across the axis, `Surface::inverse`'s
/// `across`), and every point of the torus in the plane on one of them. A plane leaning off the
/// axis, or beside it, is not one.
#[test]
fn a_plane_through_a_toruss_axis_meets_it_in_its_meridians() {
    use cad_kernel::geom::Surface;
    use cad_kernel::ssi::{intersect,Ssi};
    use cad_kernel::util::space::{add,cross,distance,scale,unit};
    let axis = [0.2,-0.3,0.93];
    let frame = Frame::new([1.,2.,-1.],axis,[1.,0.,0.]);
    let across = unit(cross(axis,[0.,1.,0.]));
    let through = Surface::Plane(Frame::new([1.,2.,-1.],across,axis));
    let on = |s: &Surface,p: V| distance(s.point(s.inverse(p)),p);
    for (big,minor) in [(3.,1.),(-3.,1.),(2.,2.),(1.8,2.),(-1.8,2.),(0.5,4.)] {
        let torus = Surface::Torus(frame,big,minor);
        let Ssi::Curves(cs) = intersect(&through,&torus,1e-9) else { panic!("{big}, {minor}: traced") };
        assert_eq!(cs.len(),2,"{big}, {minor}: {cs:?}");
        for c in &cs {
            for t in (0..64).map(|i| i as f64*TAU/64.) {
                let p = c.point(t);
                assert!(through.implicit(p).abs() < 1e-9 && on(&torus,p) < 1e-9,"{big}, {minor}: {c:?} at {t}");
            }
        }
        // the torus's own points in the plane: the meridians at its azimuths either side
        for (u,v) in (0..8).flat_map(|i| (0..16).map(move |j| (i as f64*TAU/8.,j as f64*TAU/16.))) {
            let p = torus.point([u,v]);
            if through.implicit(p).abs() > 1e-12 { continue }
            assert!(cs.iter().any(|c| distance(c.point(c.inverse(p)),p) < 1e-9),"{big}, {minor}: {p:?} on none");
        }
    }
    let torus = Surface::Torus(frame,1.8,2.);
    let leaning = Surface::Plane(Frame::new([1.,2.,-1.],unit(add(across,scale(axis,0.1))),axis));
    let beside = Surface::Plane(Frame::new(add([1.,2.,-1.],scale(across,0.5)),across,axis));
    for plane in [leaning,beside] {
        assert!(!matches!(intersect(&plane,&torus,1e-9),Ssi::Curves(cs) if cs.len() == 2
            && cs.iter().all(|c| matches!(c,cad_kernel::geom::Curve::Circle(_,r) if *r == 2.))),"{plane:?}");
    }
}

/// The sphere as an operand: the hemisphere a block keeps of it, its poles off the cutting plane.
#[test]
fn a_sphere_cut_by_a_plane_is_its_half() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::{sphere,square};
    let r = 5.;
    let ball = sphere([0.;3],[0.3,0.2,1.],r).unwrap();
    let above = prism(&square([0.;3],XY,10.),0.,10.).unwrap();
    let half = combined(&ball,&above,Op::Common,0.).unwrap();
    half.check(1e-9).unwrap();
    close(volume(&half),2./3.*PI*r*r*r);
}

#[test]
fn a_moved_solid_is_the_same_solid() {
    let p = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]]};
    let b = revolve(&p,[0.;3],[0.,0.,1.],TAU).unwrap();
    let m = Rigid::turn([1.,2.,3.],[1.,-2.,0.5],0.7).then(&Rigid {r:Rigid::identity().r,t:[5.,-1.,2.]});
    let moved = b.moved(&m);
    moved.check(1e-9).unwrap();
    close(volume(&moved),volume(&b));
}

#[test]
fn points_are_placed_in_on_or_out_of_each_primitive() {
    use cad_kernel::query::{Located,Place::*};
    let block = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&[[0.,0.,0.],[3.,0.,0.],[3.,2.,0.],[0.,2.,0.]]),
        vec![arc([1.,1.,0.],0.5,XY,[1.,0.,0.],None)]]},0.,1.).unwrap();
    let torus = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]]},
        [0.;3],[0.,0.,1.],TAU).unwrap();
    let ball = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([0.,0.,0.],2.,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),
        line([0.,0.,-2.],[0.,0.,2.])]]},[0.;3],[0.,0.,1.],PI/2.).unwrap();
    let cases: [(&cad_kernel::topo::Brep,V,_);14] = [
        (&block,[2.,1.,0.5],In),(&block,[1.,1.,0.5],Out),(&block,[1.5,1.,0.5],On),(&block,[3.,1.,0.5],On),
        (&block,[2.,1.,1.],On),(&block,[4.,1.,0.5],Out),(&block,[2.,1.,1.0001],Out),
        (&torus,[3.,0.,1.],In),(&torus,[0.,0.,1.],Out),(&torus,[0.,4.,1.],On),(&torus,[-3.,0.,2.5],Out),
        (&ball,[0.5,0.5,0.],In),(&ball,[-0.5,0.5,0.],Out),(&ball,[0.,0.,1.],On),
    ];
    for (b,p,want) in cases {
        let at = Located::new(b,1e-9);
        assert_eq!(at.solid_place(p),want,"{p:?}");
    }
}

/// **A point is placed right however a face's boundary bends beside it** (#699 E). A cylinder cut
/// aslant has an ellipse round its wall, a sine in the wall's parameters. Its boundary was drawn in
/// chords, each taken where its middle stood on the edge, and a chord across the sine's turn from one
/// bend to the other has its middle there and nowhere else: with the slant half a right angle round
/// from the wall's seam the wall was drawn 0.03 of its radius off its edge, and a point between the two
/// was read out of the solid it was in. Points about the cut, by the half-space in closed form.
#[test]
fn a_point_is_placed_right_beside_an_edge_that_bends_both_ways() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::query::{Located,Place};
    let bar = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![arc([0.;3],1.,XY,[1.,0.,0.],None)]]},-3.,3.).unwrap();
    for way in [0.,PI/8.,PI/4.,1.,3.*PI/4.,2.] {
        // everything under the plane z = x along `way`
        let under = cad_kernel::build::block([-9.,-9.,-9.],[9.,9.,0.]).unwrap()
            .moved(&Rigid::turn([0.;3],[0.,1.,0.],-PI/4.).then(&Rigid::turn([0.;3],XY,way)));
        let cut = combined(&bar,&under,Op::Common,0.).unwrap();
        let at = Located::new(&cut,1e-9);
        let wrong: Vec<V> = (0..720).flat_map(|k| [-0.02,-1e-3,1e-3,0.02].map(|h| {
            let a = TAU*(k as f64+0.5)/720.;
            [0.999*a.cos(),0.999*a.sin(),0.999*(a-way).cos()+h]
        })).enumerate().filter(|&(i,p)| at.solid_place(p) != if i%4 < 2 { Place::In } else { Place::Out }).map(|x| x.1).collect();
        assert!(wrong.is_empty(),"slanted {way:.3} round from the seam: {} of 2880 read on the wrong side, {:?} the first",
            wrong.len(),wrong[0]);
    }
}

/// **A small ball by a slant-cut bar's edge is combined with the bar to its closed form** (#699 E): the
/// bar's wall drawn off its edge (`a_point_is_placed_right_beside_an_edge_that_bends_both_ways`), a ball
/// standing between the two was read out of the bar it was in, or in the one it was out of, and nothing
/// said: buried whole, it was left out of a cut and of a common and counted over in a union; standing
/// through the wall, its half within was, or its half without was cut from where there was nothing.
#[test]
fn a_small_ball_beside_a_slant_cut_bars_edge_is_combined_right() {
    use cad_kernel::boolean::{combined,Op};
    let bar = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![arc([0.;3],1.,XY,[1.,0.,0.],None)]]},-3.,3.).unwrap();
    // everything under the plane z = x tan 30° along the way PI/4 round from the wall's seam
    let (way,tilt) = (PI/4.,PI/6.);
    let under = cad_kernel::build::block([-9.,-9.,-9.],[9.,9.,0.]).unwrap()
        .moved(&Rigid::turn([0.;3],[0.,1.,0.],-tilt).then(&Rigid::turn([0.;3],XY,way)));
    let cut = combined(&bar,&under,Op::Common,0.).unwrap();
    let whole = volume(&cut);
    let mut wrong = Vec::new();
    // each ball `deep` within the wall at an angle round it, 0.012 under the slant, square to it
    for (at,deep,r) in [(1.833,0.,0.004),(2.007,0.,0.004),(5.847,0.,0.004),(5.149,0.004,0.002)] {
        let c = [(1.-deep)*f64::cos(at),(1.-deep)*f64::sin(at),(1.-deep)*f64::cos(at-way)*tilt.tan()-0.012/tilt.cos()];
        let ball = cad_kernel::build::sphere(c,XY,r).unwrap();
        let of = volume(&ball);
        // what of the ball is in the bar uncut: the slant passes it by
        let within = if deep > 0. { of } else { volume(&combined(&bar,&ball,Op::Common,0.).unwrap()) };
        assert!(within > 0.49*of);
        for (op,right) in [(Op::Cut,whole-within),(Op::Union,whole+of-within),(Op::Common,within)] {
            match combined(&cut,&ball,op,0.) {
                Ok(b) if (volume(&b)-right).abs() < 1e-3*of => {}
                Ok(b) => wrong.push(format!("{op:?} at {at}: {:+.3} of the ball",(volume(&b)-right)/of)),
                Err(why) => wrong.push(format!("{op:?} at {at}: {why}")),
            }
        }
    }
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// **No sheet passes through a cell of its own split** (`swept::sector::split_by`, #699 E): a sheet
/// ending inside the block parts nothing of it, and the cell it is left in is refused by name; run on out
/// of the block, it parts the two halves.
#[test]
fn a_sheet_left_inside_a_cell_of_its_split_is_refused() {
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    let block = cad_kernel::build::block([0.;3],[4.,4.,2.]).unwrap();
    let level = |lo: f64,hi: f64| {
        let points: Vec<V> = (0..16).map(|k| [lo+(hi-lo)*(k/4) as f64/3.,lo+(hi-lo)*(k%4) as f64/3.,1.]).collect();
        let sheet = cad_kernel::build::sheet(interpolate_net(&points,4,4,Parametrization::ChordLength).unwrap()).unwrap();
        let bounds = sheet.bounds();
        (sheet,bounds)
    };
    let split = |sheet| cad_kernel::swept::sector::split_by(vec![block.clone()],&[sheet],1e-3);
    let (halves,_) = split(level(-1.,5.)).unwrap();
    assert_eq!(halves.len(),2);
    for h in &halves { close(volume(h),16.); }
    let why = split(level(1.,3.)).err().expect("a sheet inside the block parts nothing").msg;
    assert!(why.contains("passes through a cell of its own split"),"{why}");
}

#[test]
fn surfaces_meet_in_curves_on_both() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::ssi::{intersect,Ssi};
    let f = |o: V,z: V,x: V| Frame::new(o,z,x);
    let (x,y,z) = ([1.,0.,0.],[0.,1.,0.],[0.,0.,1.]);
    let tilted = [0.3,-0.2,0.93];
    let cases: Vec<(Surface,Surface,usize)> = vec![
        (Surface::Plane(f([0.,0.,1.],z,x)),Surface::Plane(f([0.,2.,0.],tilted,x)),1),
        (Surface::Plane(f([0.,0.,1.],z,x)),Surface::Cylinder(f([0.,0.,-3.],z,x),2.),1),
        (Surface::Plane(f([0.,0.,1.],tilted,x)),Surface::Cylinder(f([0.,0.,-3.],z,x),2.),1),
        (Surface::Plane(f([0.,1.,0.],y,x)),Surface::Cylinder(f([0.,0.,-3.],z,x),2.),2),
        (Surface::Plane(f([0.,0.,1.],z,x)),Surface::Cone(f([0.,0.,-3.],z,x),2.,0.3),1),
        // a plane through a cone's axis: the lines through its apex (its meridian either side)
        (Surface::Plane(f([0.,0.,4.],y,x)),Surface::Cone(f([0.,0.,-3.],z,x),2.,0.3),2),
        (Surface::Plane(f([0.,0.,1.],z,x)),Surface::Sphere(f([0.,0.,0.],z,x),2.),1),
        (Surface::Plane(f([0.5,0.,1.],tilted,x)),Surface::Sphere(f([0.,0.,0.],z,x),2.),1),
        (Surface::Plane(f([0.,0.,0.5],z,x)),Surface::Torus(f([0.,0.,0.],z,x),3.,1.),2),
        (Surface::Cylinder(f([0.,0.,0.],z,x),2.),Surface::Sphere(f([0.,0.,1.],z,x),3.),2),
        (Surface::Cylinder(f([0.,0.,0.],z,x),2.),Surface::Cone(f([0.,0.,1.],scale3(z,-1.),x),1.,0.4),1),
        (Surface::Cone(f([0.,0.,0.],z,x),1.,0.4),Surface::Torus(f([0.,0.,2.],z,x),2.5,1.),2),
        (Surface::Torus(f([0.,0.,0.],z,x),3.,1.),Surface::Torus(f([0.,0.,1.],z,x),3.5,1.),2),
        (Surface::Sphere(f([0.,0.,0.],z,x),2.),Surface::Sphere(f([1.,1.,1.],z,x),2.5),1),
        (Surface::Cylinder(f([0.,0.,0.],z,x),2.),Surface::Cylinder(f([1.,1.,5.],z,y),1.5),2),
        // one radius, axes crossing (square and slanted, the second's origin off the crossing)
        (Surface::Cylinder(f([0.,0.,0.],z,x),2.),Surface::Cylinder(f([3.,0.,1.],x,y),2.),2),
        (Surface::Cylinder(f([1.,2.,0.],z,x),2.),Surface::Cylinder(f([1.,2.,1.],tilted,y),2.),2),
    ];
    for (a,b,n) in cases {
        let Ssi::Curves(cs) = intersect(&a,&b,1e-9) else { panic!("{a:?} {b:?}") };
        assert_eq!(cs.len(),n,"{a:?} {b:?}: {cs:?}");
        for c in cs {
            let ts: Vec<f64> = if matches!(c,Curve::Line {..}) { (-5..=5).map(|i| i as f64).collect() } else { (0..16).map(|i| i as f64*TAU/16.).collect() };
            for t in ts {
                let p = c.point(t);
                assert!(a.implicit(p).abs() < 1e-9 && b.implicit(p).abs() < 1e-9,"{a:?} {b:?} {c:?} at {t}: {} {}",a.implicit(p),b.implicit(p));
            }
        }
    }
    // a plane through a cone's apex leaning to its axis by its half-angle touches it along one
    // generator, its meeting that line (#721 X6: a swept face at an end pose against the cone its
    // contact line turns into); on the cone's one nappe, from the apex on
    let (sa,ca) = 0.4f64.sin_cos();
    let cone = Surface::Cone(f([0.,0.,0.],z,x),1.,0.4);
    let touching = Surface::Plane(f([0.,0.,-ca/sa],[ca,0.,-sa],y));
    let Ssi::Curves(cs) = intersect(&cone,&touching,1e-9) else { panic!("a plane touching a cone: traced") };
    let [c] = &cs[..] else { panic!("{cs:?}: one line") };
    for t in (0..=10).map(|i| -1./sa+0.5*i as f64) {
        let p = c.point(t);
        assert!(cone.implicit(p).abs() < 1e-9 && touching.implicit(p).abs() < 1e-9,"{c:?} at {t}");
    }
    // a plane and a hyperboloid of one sheet (the swept solid's line turned about an axis, #721
    // X6), its meridian `ρ² = 4 + z²/4` a rational quadratic over `z ∈ [−3, 3]`: a plane holding two
    // of its rulings meets it in them, a plane through its axis in its meridian either side, a plane
    // within its throat in a hyperbola's two branches held to those heights (one past it meets it
    // only beyond them: nothing), a plane across it in an ellipse, all closed forms on both surfaces
    let (t,k) = (2f64,0.5f64);
    let tau = (3.*k/t).asinh();
    let meridian = cad_kernel::nurbs::BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],
        vec![[t*tau.cosh(),0.,-3.],[t/tau.cosh(),0.,0.],[t*tau.cosh(),0.,3.]],vec![1.,tau.cosh(),1.]).unwrap();
    let hyperboloid = Surface::Revolution(f([0.;3],z,x),std::sync::Arc::new(Curve::BSpline(std::sync::Arc::new(meridian))));
    let on = |p: V| p[0]*p[0]+p[1]*p[1]-k*k*p[2]*p[2]-t*t;
    for (plane,n,lines) in [(Surface::Plane(f([2.,0.,0.],x,y)),2,true),(Surface::Plane(f([0.;3],y,x)),2,false),
        (Surface::Plane(f([1.5,0.,0.],x,y)),2,false),(Surface::Plane(f([3.,0.,0.],x,y)),0,false),
        (Surface::Plane(f([0.,0.,1.],tilted,x)),1,false)] {
        let Ssi::Curves(cs) = intersect(&plane,&hyperboloid,1e-9) else { panic!("{plane:?} and a hyperboloid: traced") };
        assert_eq!(cs.len(),n,"{plane:?}: {cs:?}");
        for c in cs {
            assert_eq!(matches!(c,Curve::Line {..}),lines,"{plane:?}: {c:?}");
            let span = match &c { Curve::BSpline(b) => b.domain(),Curve::Line {..} => [-3.,3.],_ => [0.,TAU] };
            for i in 0..=16 {
                let p = c.point(span[0]+(span[1]-span[0])*i as f64/16.);
                assert!(plane.implicit(p).abs() < 1e-9 && on(p).abs() < 1e-9,"{plane:?} {c:?}: {p:?}");
                if !lines { assert!(p[2].abs() <= 3.+1e-6,"{plane:?}: {p:?} past the heights") }
            }
        }
    }
    // perpendicular cylinders of one radius with axes passing apart (one loop, turning back at a
    // neck) are traced; of two radii, the lesser right through the other, they meet in two loops,
    // the graph over the lesser's angle, every point on both (#994, `ssi::crossed_cylinders`)
    assert_eq!(intersect(&Surface::Cylinder(f([0.,0.,0.],z,x),2.),&Surface::Cylinder(f([0.,0.5,0.],x,y),2.),1e-9),Ssi::Traced);
    let (big,small) = (Surface::Cylinder(f([0.,0.,0.],z,x),2.),Surface::Cylinder(f([0.,0.,0.],x,y),1.));
    let Ssi::Curves(loops) = intersect(&big,&small,1e-9) else { panic!("crossed cylinders of two radii: traced") };
    assert_eq!(loops.len(),2);
    for c in &loops {
        let Curve::Traced(t) = c else { panic!("{c:?}") };
        assert!(t.closed && t.pts.iter().all(|&p| big.implicit(p).abs() < 1e-12 && small.implicit(p).abs() < 1e-12));
    }
    // the same surface, written from another frame
    assert_eq!(intersect(&Surface::Cylinder(f([0.,0.,0.],z,x),2.),&Surface::Cylinder(f([0.,0.,7.],scale3(z,-1.),y),2.),1e-9),Ssi::Same);
    assert_eq!(intersect(&Surface::Plane(f([1.,2.,3.],z,x)),&Surface::Plane(f([5.,-2.,3.],scale3(z,-1.),y)),1e-9),Ssi::Same);
}

/// **A spline extruded and a surface the same all along it meet in closed form** (#644): a plane
/// along the extrusion and a cylinder about a line along it in lines along it through where the
/// spline crosses them, a cone about such a line in the spline carried onto it — a quintic over
/// the spline's own parameter, refined only where it must be — each on both surfaces; a plane across
/// it at a slant in the spline carried along it onto the plane, its poles carried; a cylinder across
/// the extrusion is traced as before.
#[test]
fn an_extruded_spline_meets_surfaces_along_it_in_closed_form() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::nurbs::BSpline;
    use cad_kernel::ssi::{intersect,Ssi};
    use std::sync::Arc;
    let f = |o: V,z: V,x: V| Frame::new(o,z,x);
    let (x,y,z) = ([1.,0.,0.],[0.,1.,0.],[0.,0.,1.]);
    // a cubic of two spans in z = 0, from (-3, 0.5) to (3, 0.5), bowing up then down
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[-3.,0.5,0.],[-1.5,1.,0.],[0.,0.6,0.],[1.5,0.,0.],[3.,0.5,0.]]).unwrap();
    let swept = Surface::Extrusion(f([0.,0.,0.],z,x),Arc::new(Curve::BSpline(Arc::new(spline.clone()))));
    let lines = [
        // the radius 2 about the axis, crossed once each side
        (Surface::Cylinder(f([0.,0.,-4.],z,x),2.),2),
        // about a parallel axis, its axis written the other way
        (Surface::Cylinder(f([1.,0.,7.],scale3(z,-1.),y),1.),2),
        // y = 0.6 along the extrusion: the bow crosses it twice
        (Surface::Plane(f([0.,0.6,0.],y,x)),2),
        (Surface::Plane(f([0.,0.,0.],[0.6,0.8,0.],z)),1),
    ];
    for (other,n) in lines {
        for (a,b) in [(&swept,&other),(&other,&swept)] {
            let Ssi::Curves(cs) = intersect(a,b,1e-9) else { panic!("{other:?}: traced") };
            assert_eq!(cs.len(),n,"{other:?}: {cs:?}");
            for c in cs {
                let Curve::Line {d,..} = c else { panic!("{other:?}: {c:?}") };
                assert_eq!(d,z);
                for t in (-5..=5).map(|i| i as f64) {
                    let p = c.point(t);
                    assert!(a.implicit(p).abs() < 1e-9 && b.implicit(p).abs() < 1e-9,"{other:?} at {t}: {} {}",a.implicit(p),b.implicit(p));
                }
            }
        }
    }
    // a cone about the axis either way up, and about a parallel axis: the spline, standing off the
    // axis as a gear's flank does, carried onto it
    let spline = BSpline::new(3,spline.knots.clone(),spline.poles.iter().map(|p| [p[0],p[1]+5.,p[2]]).collect()).unwrap();
    let swept = Surface::Extrusion(f([0.,0.,0.],z,x),Arc::new(Curve::BSpline(Arc::new(spline.clone()))));
    let cones = [Surface::Cone(f([0.,0.,1.],z,x),1.,0.4),Surface::Cone(f([0.,0.,1.],scale3(z,-1.),x),2.5,-0.7),
        Surface::Cone(f([0.5,-0.5,0.],z,y),0.5,0.9)];
    for cone in cones {
        let Ssi::Curves(cs) = intersect(&cone,&swept,1e-9) else { panic!("{cone:?}: traced") };
        let [Curve::BSpline(b)] = &cs[..] else { panic!("{cone:?}: {cs:?}") };
        // (a cubic took 250 to 330, a trace thousands)
        assert!(b.degree == 5 && b.poles.len() < 80,"{cone:?}: {} poles",b.poles.len());
        let [t0,t1] = spline.domain();
        for k in 0..=200 {
            let t = t0+(t1-t0)*k as f64/200.;
            let p = b.point(t);
            assert!(cone.implicit(p).abs() < 1e-9 && swept.implicit(p).abs() < 1e-9,"{cone:?} at {t}: {} {}",cone.implicit(p),swept.implicit(p));
            // over the spline's own parameter: the spline's point carried along the extrusion
            let q = spline.point(t);
            assert!((p[0]-q[0]).abs() < 1e-9 && (p[1]-q[1]).abs() < 1e-9,"{cone:?} at {t}: {p:?} over {q:?}");
        }
    }
    // across the extrusion: a cylinder traced; a plane at a slant met in the spline carried along
    // the extrusion onto it, exactly (affine: its poles carried, over the spline's own parameter)
    let tilted = [0.3,-0.2,0.93];
    assert_eq!(intersect(&swept,&Surface::Cylinder(f([0.,0.,0.],tilted,x),2.),1e-9),Ssi::Traced);
    let slant = Surface::Plane(f([0.,0.,0.],[0.,0.6,0.8],x));
    for (a,b) in [(&swept,&slant),(&slant,&swept)] {
        let Ssi::Curves(cs) = intersect(a,b,1e-9) else { panic!("the slanted plane: traced") };
        let [Curve::BSpline(c)] = &cs[..] else { panic!("the slanted plane: {cs:?}") };
        assert_eq!(c.knots,spline.knots);
        let [t0,t1] = spline.domain();
        for k in 0..=200 {
            let t = t0+(t1-t0)*k as f64/200.;
            let (p,q) = (c.point(t),spline.point(t));
            assert!(slant.implicit(p).abs() < 1e-9 && swept.implicit(p).abs() < 1e-9,"the slanted plane at {t}: {} {}",slant.implicit(p),swept.implicit(p));
            assert!((p[0]-q[0]).abs() < 1e-9 && (p[1]-q[1]).abs() < 1e-9,"the slanted plane at {t}: {p:?} over {q:?}");
        }
    }
    // along it but touching the bow at its top (a tool's side in the pocket it cut), or crossing it
    // twice between two of the samples crossings are read at: traced, where a touch is read
    let top = (0..=100_000).map(|k| spline.point(k as f64/1e5)[1]).fold(f64::MIN,f64::max);
    for below in [0.,1e-4] {
        assert_eq!(intersect(&swept,&Surface::Plane(f([0.,top-below,0.],y,x)),1e-9),Ssi::Traced,"{below}");
    }
}

fn scale3(a: V,s: f64) -> V { [a[0]*s,a[1]*s,a[2]*s] }

pub(crate) fn block(lo: V,hi: V) -> cad_kernel::topo::Brep {
    let p = Profile {names:vec![],origin:[0.,0.,0.],normal:XY,loops:vec![poly(&[[lo[0],lo[1],0.],[hi[0],lo[1],0.],[hi[0],hi[1],0.],[lo[0],hi[1],0.]])]};
    prism(&p,lo[2],hi[2]).unwrap()
}
/// An upright rod of radius `r` about `(c[0], c[1])`, over the heights `z`.
pub(crate) fn rod(c: V,r: f64,z: [f64;2]) -> cad_kernel::topo::Brep {
    prism(&Profile {names:vec![],origin:[0.,0.,0.],normal:XY,loops:vec![vec![arc([c[0],c[1],0.],r,XY,[1.,0.,0.],None)]]},z[0],z[1]).unwrap()
}
fn ball(c: V,r: f64) -> cad_kernel::topo::Brep {
    let p = Profile {names:vec![],origin:c,normal:XZ,loops:vec![vec![arc(c,r,XZ,[1.,0.,0.],Some([-PI/2.,PI/2.])),
        line([c[0],c[1],c[2]-r],[c[0],c[1],c[2]+r])]]};
    revolve(&p,c,[0.,0.,1.],TAU).unwrap()
}

#[test]
fn booleans_of_boxes_crossing_in_general_position() {
    use cad_kernel::boolean::{boolean,Op};
    let a = block([0.,0.,0.],[2.,2.,2.]);
    let b = block([1.,0.5,1.5],[3.,2.5,3.5]);
    let shared = 1.*1.5*0.5;
    for (op,want) in [(Op::Union,16.-shared),(Op::Cut,8.-shared),(Op::Common,shared)] {
        let r = boolean(&a,&b,op,1e-9).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        r.check(1e-8).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        close(volume(&r),want);
    }
}

/// **A Boolean's work is where its solids meet** (#589): a face of one clear of the other's box is
/// carried whole, kept or dropped without being read (`boolean::Arranged::clear`), and a run of
/// Booleans on one solid hands each step's knowledge of the faces it carried to the next
/// (`boolean::combined_known`), so a face no operand comes near is boxed and checked once. The
/// solids are what the same Booleans make one at a time, whole and checked.
#[test]
fn a_run_of_cuts_hands_its_far_faces_on() {
    use cad_kernel::boolean::{boolean,combined,combined_known,Op};
    // a solid far from the other, every face of each clear of it
    let a = block([0.,0.,0.],[2.,2.,2.]);
    let far = block([10.,10.,10.],[11.,12.,13.]);
    for (op,want,faces) in [(Op::Union,14.,12),(Op::Cut,8.,6),(Op::Common,0.,0)] {
        let r = boolean(&a,&far,op,1e-9).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        assert_eq!(r.faces().len(),faces,"{op:?}");
        if faces > 0 { r.check(1e-8).unwrap_or_else(|e| panic!("{op:?}: {e}")); }
        close(volume(&r),want);
    }
    // a bar notched 24 times across its top, each notch 2 × 10 × 1, each Boolean meeting two of the
    // bar's faces and carrying the rest whole
    let bar = block([0.,0.,0.],[100.,10.,2.]);
    let notch = |k: usize| block([4.*k as f64+1.,-1.,1.],[4.*k as f64+3.,11.,3.]);
    let (mut one,mut run,mut known) = (bar.clone(),bar.clone(),None);
    for k in 0..24 {
        one = combined(&one,&notch(k),Op::Cut,0.).unwrap_or_else(|e| panic!("notch {k}: {e}"));
        let (r,handed) = combined_known(&run,known.as_ref(),&notch(k),Op::Cut,0.)
            .unwrap_or_else(|e| panic!("notch {k}: {e}"));
        (run,known) = (r,Some(handed));
    }
    // each checked whole: what the run left unchecked was checked before
    run.check(1e-8).unwrap();
    close(volume(&one),2000.-24.*20.);
    close(volume(&run),volume(&one));
    assert_eq!((run.faces().len(),run.edges().len()),(one.faces().len(),one.edges().len()));
    // the bar's bottom, ends, front and back, its top in the 25 pieces between the notches, and
    // each notch's floor and walls
    assert_eq!(run.faces().len(),5+25+24*3);
}

#[test]
fn a_pocket_and_a_bore() {
    use cad_kernel::boolean::{boolean,Op};
    let a = block([0.,0.,0.],[4.,4.,4.]);
    // a pocket from above
    let r = boolean(&a,&block([1.,1.,2.],[3.,3.,6.]),Op::Cut,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),64.-8.);
    // a bore straight through, and the rod it would leave
    let bore = rod([2.,2.,0.],1.,[-1.,5.]);
    let r = boolean(&a,&bore,Op::Cut,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),64.-4.*PI);
    let r = boolean(&a,&bore,Op::Union,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),64.+2.*PI);
    let r = boolean(&a,&bore,Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),4.*PI);
    // a ball half sunk in the top
    let r = boolean(&a,&ball([2.,2.,4.],1.5),Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    close(volume(&r),2./3.*PI*1.5f64.powi(3));
}

#[test]
fn booleans_of_faces_on_one_surface() {
    use cad_kernel::boolean::{boolean,Op};
    let a = block([0.,0.,0.],[4.,4.,4.]);
    let cases: Vec<(&str,cad_kernel::topo::Brep,Op,f64)> = vec![
        // a pocket flush with the top, and one flush with a side as well
        ("flush pocket",block([1.,1.,2.],[3.,3.,4.]),Op::Cut,64.-8.),
        ("corner notch",block([2.,2.,2.],[4.,4.,4.]),Op::Cut,64.-8.),
        // a boss standing on the top, and one flush with a side
        ("boss",block([1.,1.,4.],[3.,3.,6.]),Op::Union,64.+8.),
        ("side-flush boss",block([2.,0.,4.],[4.,2.,6.]),Op::Union,64.+8.),
        // two blocks sharing a face whole
        ("stacked",block([0.,0.,4.],[4.,4.,6.]),Op::Union,64.+32.),
        // a bore flush through both faces, and a blind one flush with the top
        ("flush bore",rod([2.,2.,0.],1.,[0.,4.]),Op::Cut,64.-4.*PI),
        ("blind bore",rod([2.,2.,0.],1.,[1.,4.]),Op::Cut,64.-3.*PI),
        ("flush rod",rod([2.,2.,0.],1.,[0.,4.]),Op::Common,4.*PI),
        ("overlapping",block([2.,1.,0.],[6.,3.,4.]),Op::Union,64.+8.*4.-2.*2.*4.),
    ];
    for (what,b,op,want) in cases {
        let r = boolean(&a,&b,op,1e-9).unwrap_or_else(|e| panic!("{what}: {e}"));
        r.check(1e-8).unwrap_or_else(|e| panic!("{what}: {e}"));
        let v = volume(&r);
        assert!((v-want).abs() <= 1e-10*want,"{what}: {v} against {want}");
    }
}

#[test]
fn a_boss_tangent_to_a_face_inside_it() {
    // a round boss in a block, flush with its top and bottom or not, touching its side along a
    // line through that face's middle (#597): every middle of the side's spans is on the boss
    use cad_kernel::boolean::{boolean,Op};
    use cad_kernel::mesh::mesh;
    let a = block([-20.,-20.,0.],[20.,20.,10.]);
    for (z,depth) in [([0.,10.],10.),([2.,8.],6.)] {
        let boss = rod([-16.,0.,0.],4.,z);
        let bossed = 16.*PI*depth;
        for (op,want) in [(Op::Union,16000.),(Op::Cut,16000.-bossed),(Op::Common,bossed)] {
            let what = format!("{op:?} of a boss {z:?}");
            let r = boolean(&a,&boss,op,1e-9).unwrap_or_else(|e| panic!("{what}: {e}"));
            r.check(1e-8).unwrap_or_else(|e| panic!("{what}: {e}"));
            let v = volume(&r);
            assert!((v-want).abs() <= 1e-10*want,"{what}: {v} against {want}");
            mesh(&r,1e-2,0.1).unwrap_or_else(|e| panic!("{what}: meshed: {e}"));
        }
    }
}

/// `∫_a^b f` by Simpson's rule on `n` (even) steps.
pub(crate) fn simpson(a: f64,b: f64,n: usize,f: impl Fn(f64) -> f64) -> f64 {
    let h = (b-a)/n as f64;
    (0..=n).map(|i| f(a+h*i as f64)*if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. }).sum::<f64>()*h/3.
}

#[test]
fn traced_intersections_cross_bores_and_a_pierced_ball() {
    use cad_kernel::boolean::{boolean,Op};
    use cad_kernel::build::prism;
    // a horizontal rod along x, radius r, through (y, z) = (2, 2)
    let across = |r: f64| prism(&Profile {names:vec![],origin:[0.;3],normal:[1.,0.,0.],loops:vec![vec![arc([0.,2.,2.],r,[1.,0.,0.],[0.,1.,0.],None)]]},-1.,5.).unwrap();
    let (big,small) = (1.5,1.);
    // the two rods' common volume, perpendicular axes crossing: 8 ∫₀ʳ √(r² − t²) √(R² − t²) dt
    // (substituting t = r sin θ keeps the integrand smooth to its ends)
    let common = 8.*simpson(0.,PI/2.,2000,|th: f64| {
        let t = small*th.sin();
        (small*small-t*t).max(0.).sqrt()*(big*big-t*t).max(0.).sqrt()*small*th.cos()
    });
    let r = boolean(&rod([2.,2.,0.],big,[-1.,5.]),&across(small),Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    assert!((volume(&r)-common).abs() <= 1e-8*common,"{} against {common}",volume(&r));
    // a block bored down and across
    let a = block([0.,0.,0.],[4.,4.,4.]);
    let down = boolean(&a,&rod([2.,2.,0.],big,[-1.,5.]),Op::Cut,1e-9).unwrap();
    let both = boolean(&down,&across(small),Op::Cut,1e-9).unwrap();
    both.check(1e-8).unwrap();
    let want = 64.-PI*big*big*4.-(PI*small*small*4.-common);
    assert!((volume(&both)-want).abs() <= 1e-8*want,"{} against {want}",volume(&both));
    // a ball of radius 3 pierced by a bore of radius 1 off its centre by 1.5 (clear of its poles)
    let pierced = boolean(&ball([0.,0.,0.],3.),&rod([1.5,0.,0.],1.,[-4.,4.]),Op::Cut,1e-9).unwrap();
    pierced.check(1e-8).unwrap();
    // the part of the bore inside the ball: over the bore's disk, the chord 2√(9 − ρ²) of the ball
    let inside = simpson(0.,1.,400,|s: f64| simpson(0.,TAU,400,|th: f64| {
        let (x,y) = (1.5+s*th.cos(),s*th.sin());
        2.*(9.-x*x-y*y).max(0.).sqrt()*s
    }));
    let want = 4./3.*PI*27.-inside;
    assert!((volume(&pierced)-want).abs() <= 1e-7*want,"{} against {want}",volume(&pierced));
}

/// Two rods of one radius whose axes cross meet in two ellipses, in closed form: in common they are
/// the bicylinder, `16r³ / (3 sin θ)` for axes at θ, and a block's corner cut by both is the
/// corner less their two volumes plus that common part.
#[test]
fn rods_of_one_radius_crossing_meet_in_ellipses() {
    use cad_kernel::boolean::{boolean,Op};
    let r = 1.5;
    let upright = rod([0.;3],r,[-4.,4.]);
    for th in [PI/2.,PI/3.,1.1] {
        let d = [th.sin(),0.,th.cos()];
        let slanted = prism(&Profile {names:vec![],origin:[0.;3],normal:d,
            loops:vec![vec![arc([0.;3],r,d,[0.,1.,0.],None)]]},-9.,9.).unwrap();
        let both = boolean(&upright,&slanted,Op::Common,1e-9).unwrap_or_else(|e| panic!("{th}: {e}"));
        both.check(1e-8).unwrap();
        close(volume(&both),16.*r*r*r/(3.*th.sin()));
    }
    // the two rods a square corner's fillet runs round, their axes a radius in from both faces,
    // crossing there: united, they are their sum less the whole bicylinder
    let along_x = prism(&Profile {names:vec![],origin:[0.;3],normal:[1.,0.,0.],
        loops:vec![vec![arc([0.,r,-r],r,[1.,0.,0.],[0.,1.,0.],None)]]},-1.,6.).unwrap();
    let along_y = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,1.,0.],
        loops:vec![vec![arc([r,0.,-r],r,[0.,1.,0.],[1.,0.,0.],None)]]},-1.,6.).unwrap();
    let u = boolean(&along_x,&along_y,Op::Union,1e-9).unwrap();
    u.check(1e-8).unwrap();
    close(volume(&u),2.*PI*r*r*7.-16.*r*r*r/3.);
}

/// A line meets a cylinder in closed form: a chord's two roots, one touch where it is tangent (the
/// two roots standing off by no more than the tolerance — sampled, that double root lands the
/// square root of the tolerance away), the surface itself along the axis.
#[test]
fn a_line_meets_a_cylinder_in_closed_form() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::query::{curve_surface,Meets};
    let cyl = Surface::Cylinder(Frame::new([1.,2.,0.],[0.,0.,1.],[1.,0.,0.]),1.5);
    let slant = scale3([1.,0.,0.3],1./1.09f64.sqrt());
    // tangent: through the foot (1, 3.5, 2) square to the radius there, slanted along the axis
    let touch = Curve::Line {p:[1.,3.5,2.],d:slant};
    let Meets::At(roots) = curve_surface(&touch,[-4.,4.],&cyl,1e-9) else { panic!("along") };
    assert_eq!(roots.len(),1,"{roots:?}");
    assert!(roots[0].0.abs() <= 1e-15 && roots[0].1,"{roots:?}");
    // a chord at 0.9 from the axis: ±1.2 across it
    let chord = Curve::Line {p:[1.,2.9,2.],d:slant};
    let Meets::At(roots) = curve_surface(&chord,[-9.,9.],&cyl,1e-9) else { panic!("along") };
    let want = 1.2*1.09f64.sqrt();
    assert_eq!(roots.len(),2);
    assert!((roots[0].0+want).abs() <= 1e-12 && (roots[1].0-want).abs() <= 1e-12,"{roots:?}");
    // clipped to the stretch asked, missing, and lying along the surface
    let Meets::At(roots) = curve_surface(&chord,[0.,9.],&cyl,1e-9) else { panic!("along") };
    assert_eq!(roots.len(),1);
    assert!(matches!(curve_surface(&Curve::Line {p:[1.,3.6,0.],d:slant},[-9.,9.],&cyl,1e-9),Meets::At(r) if r.is_empty()));
    assert!(matches!(curve_surface(&Curve::Line {p:[2.5,2.,0.],d:[0.,0.,1.]},[-9.,9.],&cyl,1e-9),Meets::Along));
}

/// A line meets a sphere in closed form, as it does a cylinder: a chord's two roots, and one touch
/// exactly at the foot where it is tangent — sampled, a touch is placed only to the square root of
/// the rounding, and a cube's edge touching its midsphere (below) lost the circles meeting there.
#[test]
fn a_line_meets_a_sphere_in_closed_form() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::query::{curve_surface,Meets};
    let ball = Surface::Sphere(Frame::new([1.,2.,3.],[0.,0.,1.],[1.,0.,0.]),2.);
    // tangent at (1, 4, 3), its middle: sampled, an odd number of times, it is level either side
    let touch = Curve::Line {p:[-4.,4.,3.],d:[1.,0.,0.]};
    let Meets::At(roots) = curve_surface(&touch,[0.,10.],&ball,1e-9) else { panic!("along") };
    assert_eq!(roots,vec![(5.,true)]);
    // a chord at 1.2 from the centre: ±1.6 either side of its foot, the line's speed 2
    let chord = Curve::Line {p:[1.,3.2,3.],d:[0.,0.,2.]};
    let Meets::At(roots) = curve_surface(&chord,[-9.,9.],&ball,1e-9) else { panic!("along") };
    assert_eq!(roots.len(),2);
    assert!((roots[0].0+0.8).abs() <= 1e-12 && (roots[1].0-0.8).abs() <= 1e-12 && !roots[0].1,"{roots:?}");
    assert!(matches!(curve_surface(&Curve::Line {p:[1.,4.1,3.],d:[1.,0.,0.]},[-9.,9.],&ball,1e-9),Meets::At(r) if r.is_empty()));
}

/// **A line square to a torus's axis meets the circles at its height** in closed form: at the
/// bottom of the tube the torus is the one circle there, every meeting a touch — and a line tangent
/// to that circle (a slide's bottom edge ending on the corner a sweep before it turned at, a bull-nose
/// run round a triangle and back) its quartic's quadruple root, which no isolation proves; at the
/// middle of the tube, the two circles' chords, four crossings.
#[test]
fn a_level_line_meets_a_torus_at_the_circles_of_its_height() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::query::{curve_surface,Meets};
    let ring = Surface::Torus(Frame::new([1.,2.,3.],[0.,0.,1.],[1.,0.,0.]),2.5,1.5);
    // tangent to the bottom circle at (1, 4.5, 1.5), and that stretch ending there
    let touch = Curve::Line {p:[-4.,4.5,1.5],d:[1.,0.,0.]};
    let Meets::At(roots) = curve_surface(&touch,[0.,10.],&ring,1e-9) else { panic!("along") };
    assert_eq!(roots,vec![(5.,true)]);
    let Meets::At(roots) = curve_surface(&touch,[0.,5.],&ring,1e-9) else { panic!("along") };
    assert_eq!(roots.len(),1,"{roots:?}");
    assert!((roots[0].0-5.).abs() <= 1e-12,"{roots:?}");
    // a chord of the bottom circle 2 off its centre: touches 1.5 either side
    let chord = Curve::Line {p:[-4.,4.,1.5],d:[1.,0.,0.]};
    assert_eq!(curve_surface(&chord,[0.,10.],&ring,1e-9),Meets::At(vec![(3.5,true),(6.5,true)]));
    // through the axis at the tube's middle: the circles of radius 1 and 4
    let across = Curve::Line {p:[-4.,2.,3.],d:[1.,0.,0.]};
    let Meets::At(roots) = curve_surface(&across,[0.,10.],&ring,1e-9) else { panic!("along") };
    let at: Vec<f64> = roots.iter().map(|r| r.0).collect();
    assert!(roots.iter().all(|r| !r.1) && at.len() == 4 && [1.,4.,6.,9.].iter().zip(&at).all(|(w,t)| (w-t).abs() <= 1e-12),"{roots:?}");
    // just under the bottom by more than the tolerance: nothing
    assert!(matches!(curve_surface(&Curve::Line {p:[-4.,2.,1.4],d:[1.,0.,0.]},[0.,10.],&ring,1e-9),Meets::At(r) if r.is_empty()));
}

/// **A cube trimmed by its midsphere** (brep-bench's tangent/midsphere-common): the ball about a
/// cube's centre through the middles of its edges touches each of the twelve there, and each touch
/// is a vertex of the common — six discs, each inscribed in a face, and eight three-sided patches
/// of the sphere, two of each meeting at a point at every edge's middle. With the touches lost,
/// the sphere's pieces were a hole touching an outer cycle at no vertex, put in no piece.
#[test]
fn a_cube_trimmed_by_its_midsphere_is_pinched_at_each_edges_middle() {
    use cad_kernel::boolean::{boolean,Op};
    use std::f64::consts::SQRT_2;
    let r = boolean(&block([-5.;3],[5.;3]),&ball([0.;3],5.*SQRT_2),Op::Common,1e-9).unwrap();
    r.check(1e-8).unwrap();
    assert_eq!((r.faces().len(),r.edges().len(),r.vertices().len()),(14,24,12));
    // the ball less six caps of height 5√2 − 5, and its sphere less the caps with the six discs
    close(volume(&r),PI*(1250.-2000.*SQRT_2/3.));
    let area: f64 = r.faces().iter().map(|f| cad_kernel::props::area(&r,f)).sum();
    close(area,PI*(300.*SQRT_2-250.));
}

/// **And so by a ball a few tolerances more or less than it** (#711), whichever way the two lie: each
/// edge is found touching the ball, its middle off the ball by as much, and on the ball's face where
/// its foot there is. Two of the touches lie on the ball's own seam, and read at the edge's own point
/// were outside the face, and lost: the circles either side met at no vertex.
#[test]
fn a_cube_trimmed_by_nearly_its_midsphere_is_pinched_as_by_it() {
    use cad_kernel::boolean::{boolean,Op};
    use cad_kernel::geom::Rigid;
    use std::f64::consts::SQRT_2;
    let turns = [Rigid::turn([0.;3],[0.,0.,1.],0.),Rigid::turn([0.3,-0.2,0.5],[0.4,0.7,-0.3],1.1)];
    let cube = block([-5.;3],[5.;3]);
    for tol in [1e-9,cad_kernel::geom::tolerance(cube.size())] {
        for k in [1.,2.,5.,-1.,-2.,-5.] {
            for (i,turn) in turns.iter().enumerate() {
                let (a,b) = (cube.moved(turn),ball([0.;3],5.*SQRT_2+k*tol).moved(turn));
                let r = boolean(&a,&b,Op::Common,tol).unwrap_or_else(|e| panic!("{k} of {tol}, turn {i}: {e}"));
                r.check(tol).unwrap_or_else(|e| panic!("{k} of {tol}, turn {i}: {e}"));
                assert_eq!((r.faces().len(),r.edges().len(),r.vertices().len()),(14,24,12),"{k} of {tol}, turn {i}");
                assert!((volume(&r)-PI*(1250.-2000.*SQRT_2/3.)).abs() < 1e-3,"{k} of {tol}, turn {i}: {}",volume(&r));
            }
        }
    }
}

/// **An edge traced to a touch carries how far the touch stands off** (#711): a torus whose inner
/// equator touches the four edges round a cube's top, its tube a few tolerances over or under. The
/// sides' meetings with it end on those edges, off the torus by as much, and said nothing of it: the
/// solid was built, and failed its own check.
#[test]
fn a_meeting_ending_at_a_touch_off_its_surface_says_how_far() {
    use cad_kernel::boolean::{boolean,Op};
    let cube = block([-5.;3],[5.;3]);
    let tol = cad_kernel::geom::tolerance(cube.size());
    let exact = PI*PI*2.*7.*4.;
    for k in [-5.,-2.,-1.,0.,1.,5.] {
        let ring = cad_kernel::build::torus([0.,0.,5.],[0.,0.,1.],7.,2.+k*tol).unwrap();
        let [whole,shared] = [Op::Union,Op::Common].map(|op| {
            let r = boolean(&cube,&ring,op,tol).unwrap_or_else(|e| panic!("{k}, {op:?}: {e}"));
            r.check(tol).unwrap_or_else(|e| panic!("{k}, {op:?}: {e}"));
            volume(&r)
        });
        assert!((whole+shared-1000.-exact).abs() < 1e-3,"{k}: {whole} and {shared}");
    }
}

/// A block on the square |x|, |y| ≤ 12 under a barrel vault (brep-bench's nurbs/groin-vault): its
/// section across y at x = −12 — floor, sides and the rational quadratic arc through (y, z) =
/// (−12, 10), (0, 26), (12, 10), weighing 1, 3/5, 1, the arc of radius 15 about (0, 1) — swept
/// along x; turned a quarter turn about z where `turned`. The arc is raised to a quartic, which is
/// the same curve and is not read as its circle (#718): the vaults are sheets, and what they meet
/// in is traced (`circular_arcs::a_groin_vault_of_rational_arcs_is_two_cylinders` has it exact).
fn barrel_vault(turned: bool) -> cad_kernel::topo::Brep {
    use cad_kernel::nurbs::BSpline;
    let at = |y: f64,z: f64| [-12.,y,z];
    let arch = BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![at(-12.,10.),at(0.,26.),at(12.,10.)],vec![1.,0.6,1.]).unwrap().elevated(2).unwrap();
    let section = Profile {origin:at(0.,0.),normal:[1.,0.,0.],loops:vec![vec![
        ProfileEdge::Line {a:at(-12.,0.),b:at(12.,0.)},
        ProfileEdge::Line {a:at(12.,0.),b:at(12.,10.)},
        ProfileEdge::Spline(std::sync::Arc::new(arch)),
        ProfileEdge::Line {a:at(-12.,10.),b:at(-12.,0.)},
    ]],names:Vec::new()};
    let b = prism(&section,0.,24.).unwrap();
    assert_eq!(b.faces().iter().filter(|f| f.surface.kind() == "extrusion").count(),1);
    if turned { b.moved(&Rigid::turn([0.;3],[0.,0.,1.],PI/2.)) } else { b }
}

/// **A march stepping across a touch ends there** (`ssi::trace_beside`): two barrel vaults crossed
/// at right angles meet in two arches crossing at the crown, where the two are tangent, and a step
/// of the meeting's length scale lands either side of the little disc where they stand nearer
/// parallel than a trace follows. `∇a × ∇b` turns about across such a step; marched on, the two
/// arches were one curve each through the crown, met there at no vertex, and one of them, its
/// middle within 1e-6 of the touch, was dropped as touching. Ended there, the meeting is the four
/// half-arches from the corners, each ending at the crown.
#[test]
fn a_trace_stepping_across_a_touch_ends_there() {
    use cad_kernel::geom::Curve;
    let vault = |turned: bool| barrel_vault(turned).faces().iter().find(|f| f.surface.kind() == "extrusion").unwrap().surface.clone();
    let (a,b) = (vault(false),vault(true));
    let corners: Vec<V> = [[-12.,12.],[12.,12.],[-12.,-12.],[12.,-12.]].iter().map(|&[x,y]| [x,y,10.]).collect();
    let curves = cad_kernel::ssi::trace(&a,&b,&corners,[-12.;3],[12.,12.,17.],1e-9).unwrap();
    assert_eq!(curves.len(),4);
    for c in &curves {
        let [t0,t1] = match c { Curve::BSpline(s) => s.domain(),other => span(other) };
        let ends = [c.point(t0),c.point(t1)];
        let at_crown = ends.iter().filter(|p| cad_kernel::util::space::distance(**p,[0.,0.,16.]) <= 1e-9).count();
        let at_corner = ends.iter().filter(|p| corners.iter().any(|q| cad_kernel::util::space::distance(**p,*q) <= 1e-9)).count();
        assert_eq!((at_crown,at_corner),(1,1),"{ends:?}");
    }
}

/// **A groin vault** (brep-bench's nurbs/groin-vault): the common of two barrel-vaulted blocks, the
/// second the first turned a quarter turn, keeps the lower vault over every point of the square —
/// four pieces of vault meeting along the diagonals' arches, whose four halves end at the crown,
/// where the two vaults touch — on the floor and four sides 24 × 10, each a block's flat side in
/// the plane of the other's arched one. Its volume and area are the closed forms', to the traced
/// arches' fit.
#[test]
fn a_groin_vault_is_four_vaults_meeting_at_the_crown() {
    use cad_kernel::boolean::{combined,Op};
    let r = combined(&barrel_vault(false),&barrel_vault(true),Op::Common,0.).unwrap();
    r.check(1e-8).unwrap();
    assert_eq!((r.faces().len(),r.edges().len(),r.vertices().len()),(9,16,9));
    assert!(r.vertices().iter().any(|v| cad_kernel::util::space::distance(v.p,[0.,0.,16.]) <= 1e-9));
    // 24²·10 + 8∫₀¹² x(√(225 − x²) − 9) dx, and 24² + 4·24·10 + 8∫₀¹² 15x / √(225 − x²) dx
    let (v,a) = (volume(&r),r.faces().iter().map(|f| cad_kernel::props::area(&r,f)).sum::<f64>());
    assert!((v-7632.).abs() <= 1e-9*7632. && (a-2256.).abs() <= 1e-9*2256.,"volume {v}, area {a}");
}

/// A traced curve's parameter span: a fit's domain, or a trace's steps.
fn span(c: &cad_kernel::geom::Curve) -> [f64;2] {
    use cad_kernel::geom::Curve;
    match c {
        Curve::BSpline(b) => b.domain(),
        Curve::Traced(t) => [0.,(t.pts.len()-1) as f64],
        other => panic!("a {} where a trace was expected",other.kind()),
    }
}

#[test]
fn a_trace_leaving_a_sheet_ends_where_its_edge_crosses() {
    use cad_kernel::geom::Surface;
    // a curved sheet over [0, 10] × [0, 10], cut by the plane x = 4: the meeting runs from the sheet's
    // edge at v = 0 to its edge at v = 1, each crossing a seed; traced from one, it ends at both
    let f = |u: f64,v: f64| [10.*u,10.*v,(2.*u).sin()+v*v];
    let (net,_) = cad_kernel::nurbs::fit_net(&f,3,3,16,16,1e-10).unwrap();
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(net.clone()));
    let plane = Surface::Plane(Frame::about([4.,0.,0.],[1.,0.,0.]));
    let tol = 1e-9;
    let ends = [net.point(0.4,0.),net.point(0.4,1.)];
    for seeds in [vec![ends[0]],vec![ends[0],ends[1]],vec![ends[1],f(0.4,0.5)]] {
        let curves = cad_kernel::ssi::trace(&plane,&sheet,&seeds,[-1.;3],[11.;3],tol).unwrap();
        assert_eq!(curves.len(),1);
        let c = &curves[0];
        let span = span(c);
        let (a,z) = (c.point(span[0]),c.point(span[1]));
        // its ends the crossings, either way round: a seed exactly, else where the last step,
        // halved, still lands on the sheet (within the march's slack)
        let at = |p: V,q: V| (0..3).map(|k| (p[k]-q[k]).abs()).fold(0.,f64::max);
        let (a,z) = if at(a,ends[0]) <= at(z,ends[0]) { (a,z) } else { (z,a) };
        for (p,q) in [(a,ends[0]),(z,ends[1])] {
            let bar = if seeds.contains(&q) { tol } else { 16.*tol };
            assert!(at(p,q) <= bar,"{seeds:?}: end {p:?} off {q:?} by {:e}",at(p,q));
        }
        // and on both surfaces all the way, its ends too (a fit through points crowded at an end
        // hooks off between them)
        for k in 0..=1000 {
            let p = c.point(span[0]+(span[1]-span[0])*k as f64/1000.);
            assert!(plane.implicit(p).abs() <= 16.*tol && sheet.implicit(p).abs() <= 16.*tol,"{seeds:?}: {k}: {p:?}");
        }
    }
}

/// **A trace is fitted through one seed a place**: two seeds a hair apart on a meeting — a crossing
/// seeded again by another face's edge, 4e-14 off it on a ring groove's floor — are one vertex.
/// Each seed is placed along the trace only to its search's width (1e-8 of a step), and two placed
/// apart were both interpolated: a hair apart in space beside gaps a tenth of a millimetre long, the
/// cubic magnified their rounding into a swing out along the curve and back, on both surfaces all
/// the way (0.17 mm past the groove's corner, where its face's boundary then ran through its own
/// points). So a second seed within the tolerance of one leaves the fit as the one alone makes it,
/// and the fit runs one way along the meeting, read in every span of it however short.
#[test]
fn a_trace_is_fitted_through_one_seed_a_place() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::util::space::distance;
    // the sheet and the plane of `a_trace_leaving_a_sheet_ends_where_its_edge_crosses`: the
    // meeting runs from the sheet's edge at v = 0 to its edge at v = 1, y = 10 v along it
    let f = |u: f64,v: f64| [10.*u,10.*v,(2.*u).sin()+v*v];
    let (net,_) = cad_kernel::nurbs::fit_net(&f,3,3,16,16,1e-10).unwrap();
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),
        std::sync::Arc::new(net.clone()));
    let plane = Surface::Plane(Frame::about([4.,0.,0.],[1.,0.,0.]));
    let tol = 1e-6;
    let fit = |seeds: &[V]| {
        let curves = cad_kernel::ssi::trace(&plane,&sheet,seeds,[-1.;3],[11.;3],tol).unwrap();
        assert_eq!(curves.len(),1);
        let Curve::BSpline(b) = &curves[0] else { panic!("a fit, not a {}",curves[0].kind()) };
        (**b).clone()
    };
    for v in [0.3,0.5,0.8] {
        let alone = fit(&[net.point(0.4,v)]);
        for hair in [4e-15,1e-12,1e-10,1e-9,1e-8,5e-8] {
            let b = fit(&[net.point(0.4,v),net.point(0.4,v-hair)]);
            // the same fit, to the rounding a sheet's foot is found to from where the last was
            let same = b.poles.iter().zip(&alone.poles).all(|(p,q)| distance(*p,*q) <= 1e-9);
            let (n,m) = (b.knots.len(),alone.knots.len());
            assert!(n == m && same,"{v} {hair:e}: the second seed moved the fit: {n} knots against {m}");
            let ps: Vec<V> = b.knots.windows(2).filter(|w| w[1] > w[0])
                .flat_map(|w| (0..32).map(move |k| w[0]+(w[1]-w[0])*k as f64/32.))
                .chain([b.domain()[1]]).map(|t| b.point(t)).collect();
            for p in &ps {
                let off = plane.implicit(*p).abs().max(sheet.implicit(*p).abs());
                assert!(off <= 16.*tol,"{v} {hair:e}: {p:?} is {off:e} off");
            }
            // one way along it: y never turns back by more than the tolerance
            let rising = ps[ps.len()-1][1] > ps[0][1];
            let mut reach = ps[0][1];
            for p in &ps {
                let back = if rising { reach-p[1] } else { p[1]-reach };
                assert!(back <= tol,"{v} {hair:e}: the fit turns back {back:e} at {p:?}");
                reach = if rising { reach.max(p[1]) } else { reach.min(p[1]) };
            }
        }
    }
}

/// **A trace is fitted piece by piece between the lines its surfaces' curvature jumps across**
/// (`ssi::fitted`), where one smooth cubic is left off them: a wall swept straight along a straight
/// stretch going on, one tangent, into a parabola of radius a half, met by a bowed sheet.  The
/// meeting's curvature jumps where it crosses the join, and a cubic of two continuous derivatives
/// follows that only by halving without end — a well's transom's was left 7.7e-6 off over two
/// fifths of its length.  Fitted, it stands on both surfaces between its points, a knot of it on the
/// join (to the last bits, where a halving stands within the last halving of it).
#[test]
fn a_trace_across_a_curvature_jump_is_fitted_in_pieces() {
    use cad_kernel::geom::{Curve,Surface};
    use std::sync::Arc;
    // y = 0 up to x = 2, then y = (x − 2)², its knot at the join of multiplicity three
    let profile = cad_kernel::nurbs::BSpline::new(3,vec![0.,0.,0.,0.,2.,2.,2.,5.,5.,5.,5.],
        vec![[0.,0.,0.],[2./3.,0.,0.],[4./3.,0.,0.],[2.,0.,0.],[3.,0.,0.],[4.,3.,0.],[5.,9.,0.]]).unwrap();
    let wall = Surface::Extrusion(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(Curve::BSpline(Arc::new(profile))));
    let f = |u: f64,v: f64| [30.*u-1.,30.*v-2.,1.+(2.*u).sin()+v*v+u*v];
    let (net,_) = cad_kernel::nurbs::fit_net(&f,3,3,16,16,1e-11).unwrap();
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net.clone()));
    let tol = 1e-8;
    let curves = cad_kernel::ssi::trace(&wall,&sheet,&[net.point(1./30.,2./30.)],[-1.,-2.,-10.],[31.,28.,10.],tol).unwrap();
    assert_eq!(curves.len(),1);
    let Curve::BSpline(b) = &curves[0] else { panic!("a fit, not a {}",curves[0].kind()) };
    let mut worst = 0f64;
    for w in b.knots.windows(2).filter(|w| w[1] > w[0]) { for k in 0..=16 {
        let p = b.point(w[0]+(w[1]-w[0])*k as f64/16.);
        worst = worst.max(wall.implicit(p).abs()).max(sheet.implicit(p).abs());
    } }
    let join = b.knots.iter().map(|&t| (b.point(t)[0]-2.).abs()).fold(f64::INFINITY,f64::min);
    assert!(worst <= 4.*tol,"the fit is {worst:e} off a surface");
    assert!(join <= 1e-10,"no knot stands on the join: {join:e}");
}

/// **An offset sheet's curvature jumps at a simple knot of its cubic sheet** (`Surface::curvature_seams`,
/// #880): the offset reads the sheet's normal, one derivative less smooth than the sheet, so a sheet
/// of two continuous derivatives has an offset whose curvature jumps wherever its third does. A sheet
/// `z = 4 (x − 2)³` past `x = 2` and flat before it, moved 1 down and cut by a plane leaning across
/// the knot: the trace is fitted either side of the crossing, and stands on both surfaces between its
/// points. Fitted as one smooth cubic it was left 1.1e-5 off beside the knot at a tolerance of 1e-8,
/// as the Benchy's well was ten tolerances off at such a knot, and its edge said nothing of it.
#[test]
fn an_offset_sheets_trace_is_fitted_either_side_of_a_simple_knot() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::util::space::distance;
    use std::sync::Arc;
    // z = 0 up to x = 2, then 4 (x − 2)³, its knot at 2 simple; straight along y
    let profile = [[0.,0.],[2./3.,0.],[7./3.,0.],[4.,0.],[5.,108.]];
    let poles = profile.iter().map(|&[x,z]| vec![[x,0.,z],[x,8.,z]]).collect();
    let net = cad_kernel::nurbs::Net::of(3,1,vec![0.,0.,0.,0.,2.,5.,5.,5.,5.],vec![0.,0.,1.,1.],poles,None);
    net.check().unwrap();
    for x in [0.5,2.,3.,4.5] {
        let z = if x > 2. { 4.*(x-2.0f64).powi(3) } else { 0. };
        assert!(distance(net.point(x,0.5),[x,4.,z]) < 1e-11,"the sheet is the one said at {x}");
    }
    let moved = Surface::Offset(Frame::WORLD,Arc::new(net),-1.);
    let plane = Surface::Plane(Frame::about([2.,4.,-1.],[0.6,-0.8,0.3]));
    let tol = 1e-8;
    let curves = cad_kernel::ssi::trace(&moved,&plane,&[[0.3,2.725,-1.]],[-1.,-1.,-2.],[6.,9.,9.],tol).unwrap();
    assert_eq!(curves.len(),1);
    let Curve::BSpline(b) = &curves[0] else { panic!("a fit, not a {}",curves[0].kind()) };
    let mut worst = 0f64;
    for w in b.knots.windows(2).filter(|w| w[1] > w[0]) { for k in 0..=16 {
        let p = b.point(w[0]+(w[1]-w[0])*k as f64/16.);
        worst = worst.max(moved.implicit(p).abs()).max(plane.implicit(p).abs());
    } }
    let join = b.knots.iter().map(|&t| (b.point(t)[0]-2.).abs()).fold(f64::INFINITY,f64::min);
    assert!(worst <= 4.*tol,"the fit is {worst:e} off a surface");
    // (the crossing halved to `PARAM_SLACK` of a step of the trace, not to its last bits)
    assert!(join <= 1e-9,"no knot stands on the crossing: {join:e}");
}

/// **A trace is read on both its surfaces where they all but touch** (#880): a point a millionth off
/// a plane and a ball they meet at five hundred-thousandths of a right angle, and off two cylinders
/// that cross as shallowly, their normals one way there and against one another on the first pair.
/// The two ways onto the surfaces are one to rounding there, and the point was given back as it was.
#[test]
fn a_point_is_carried_onto_two_surfaces_that_all_but_touch() {
    use cad_kernel::geom::{Frame,Surface,Traced};
    let sine = 5e-5_f64;
    let lean = (1.-sine*sine).sqrt();
    let plane = Surface::Plane(Frame::WORLD);
    let ball = Surface::Sphere(Frame::new([0.,0.,lean],[0.,0.,1.],[1.,0.,0.]),1.);
    let half = (1.-sine*sine/4.).sqrt();
    let drum = |z: f64| Surface::Cylinder(Frame::new([sine/2.*z,0.,-half],[0.,1.,0.],[1.,0.,0.]),1.);
    for (what,a,b,at) in [("a plane and a ball",plane,ball,[sine,0.,0.]),("two cylinders",drum(1.),drum(-1.),[0.,0.,0.])] {
        let t = Traced::new(a.clone(),b.clone(),vec![at,[at[0],1e-6,at[2]]],false);
        let p = t.project([at[0],at[1],at[2]+1e-6]);
        for s in [&a,&b] {
            let off = cad_kernel::space::distance(s.point(s.inverse(p)),p);
            assert!(off < 1e-10,"{what}: {off:e} off the {}",s.kind());
        }
    }
}

/// **A trace no cubic follows is given as itself, not as its nearest miss** (`ssi::fitted`, #880):
/// the offset 1 above a sheet `z = 4 (x − 2)³`, cut by a plane, runs into its fold a twentieth past
/// the knot at `x = 2`, where its curvature is without bound. At a tolerance of 1e-9 the fit there was
/// left 1.4e-7 off, and given with nothing said. What is given stands on both at every
/// place read.
#[test]
fn a_trace_no_cubic_follows_is_given_as_itself() {
    use cad_kernel::geom::{curve_domain,Surface};
    use std::sync::Arc;
    let profile = [[0.,0.],[2./3.,0.],[7./3.,0.],[4.,0.],[5.,108.]];
    let poles = profile.iter().map(|&[x,z]| vec![[x,0.,z],[x,8.,z]]).collect();
    let net = cad_kernel::nurbs::Net::of(3,1,vec![0.,0.,0.,0.,2.,5.,5.,5.,5.],vec![0.,0.,1.,1.],poles,None);
    let moved = Surface::Offset(Frame::WORLD,Arc::new(net),1.);
    let plane = Surface::Plane(Frame::about([2.,4.,1.],[0.6,-0.8,0.3]));
    let tol = 1e-9;
    let curves = cad_kernel::ssi::trace(&moved,&plane,&[[1.1,3.325,1.]],[-1.,-1.,-2.],[6.,9.,9.],tol).unwrap();
    assert!(!curves.is_empty());
    for c in &curves {
        let [a,b] = curve_domain(c).unwrap();
        let worst = (0..=4096).map(|k| {
            let p = c.point(a+(b-a)*k as f64/4096.);
            moved.implicit(p).abs().max(plane.implicit(p).abs())
        }).fold(0.,f64::max);
        assert!(worst <= 4.*tol,"a {} given {worst:e} off a surface",c.kind());
    }
}

/// **Two knots crossed within a step are each a break** (`ssi::pieces_between_seams`, #880): the sheet's
/// profile has simple knots at 2 and 2.001, its third derivative jumping at each, and the trace crosses
/// both between two of its points. The offset's meeting with a plane is fitted, on both surfaces between
/// its points, a knot at each crossing; the second passed over, no fit held and the trace was kept.
#[test]
fn two_knots_an_offsets_trace_crosses_in_one_step_are_each_a_break() {
    use cad_kernel::geom::{Curve,Surface};
    use std::sync::Arc;
    let knots = vec![0.,0.,0.,0.,2.,2.001,5.,5.,5.,5.];
    let poles = (0..6).zip([0.,0.,0.,0.05,6.,60.]).map(|(i,z)| {
        let x = (knots[i+1]+knots[i+2]+knots[i+3])/3.;
        vec![[x,0.,z],[x,8.,z]]
    }).collect();
    let net = cad_kernel::nurbs::Net::of(3,1,knots,vec![0.,0.,1.,1.],poles,None);
    net.check().unwrap();
    let start = net.point(1.,0.4);
    let moved = Surface::Offset(Frame::WORLD,Arc::new(net),-1.);
    let plane = Surface::Plane(Frame::about([start[0],start[1],start[2]-1.],[0.4,-0.9,0.02]));
    let tol = 1e-8;
    let curves = cad_kernel::ssi::trace(&moved,&plane,&[[start[0],start[1],start[2]-1.]],[-1.,-1.,-9.],[6.,9.,120.],tol).unwrap();
    assert_eq!(curves.len(),1);
    let Curve::BSpline(b) = &curves[0] else { panic!("a fit, not a {}",curves[0].kind()) };
    let worst = b.knots.windows(2).filter(|w| w[1] > w[0]).flat_map(|w| (0..=16).map(move |k| w[0]+(w[1]-w[0])*k as f64/16.))
        .map(|t| b.point(t)).map(|p| moved.implicit(p).abs().max(plane.implicit(p).abs())).fold(0.,f64::max);
    assert!(worst <= 4.*tol,"the fit is {worst:e} off a surface");
    for x in [2.,2.001] {
        let on = b.knots.iter().map(|&t| (moved.inverse(b.point(t))[0]-x).abs()).fold(f64::INFINITY,f64::min);
        assert!(on <= 1e-8,"no knot stands on the crossing at {x}: {on:e}");
    }
}

/// **A trace of an offset is read on the layer its points are on** (`Traced::feet`, #880): a trough
/// `z = x²` moved 2 into its hollow, four times its least radius, folds over itself, and past its double
/// point the sheet's nearest foot is the other side's. The trace of the layer from `x = 0.7`, cut by a
/// plane across it, passes its own points and stays on that layer between them, whatever the thread read
/// before; read from the nearest foot it left them, by 1.7.
#[test]
fn a_trace_of_a_folded_offset_stays_on_its_layer() {
    use cad_kernel::geom::{Curve,Surface,Traced};
    use cad_kernel::util::space::distance;
    use std::sync::Arc;
    // z = x² over [−2, 2], straight along y
    let poles = [[-2.,4.],[0.,-4.],[2.,4.]].iter().map(|&[x,z]| vec![[x,0.,z],[x,8.,z]]).collect();
    let net = cad_kernel::nurbs::Net::of(2,1,vec![-2.,-2.,-2.,2.,2.,2.],vec![0.,0.,1.,1.],poles,None);
    let moved = Surface::Offset(Frame::WORLD,Arc::new(net),2.);
    let plane = Surface::Plane(Frame::about([0.,4.,2.],[0.3,-1.,0.]));
    // the layer in closed form: `(x, x²)` moved 2 along the sheet's normal, `(−2x, 1)` over its length
    let on = |x: f64| -> [f64;3] { let l = (1.+4.*x*x).sqrt(); let q = x-4.*x/l; [q,4.+0.3*q,x*x+2./l] };
    let pts: Vec<[f64;3]> = (0..=10).map(|k| on(0.7+0.05*k as f64)).collect();
    let c = Curve::Traced(Arc::new(Traced::new(moved.clone(),plane,pts.clone(),false)));
    let Curve::Traced(t) = &c else { unreachable!() };
    for (k,&p) in pts.iter().enumerate() {
        // (the thread's last foot on the sheet left on the other side)
        moved.inverse_near(on(-0.9),[-0.9,0.5]);
        let q = c.point(t.parameter_of(k));
        assert!(distance(q,p) < 1e-10,"at point {k} the trace is {:e} off it",distance(q,p));
    }
    for k in 0..200 {
        let q = c.point(t.parameter_at_index(10.*(k as f64+0.5)/200.));
        // (the layer's nearest place, its parameter halved between its samples)
        let near = (0..=5000).map(|j| distance(on(0.7+1e-4*j as f64),q)).fold(f64::INFINITY,f64::min);
        assert!(near < 2e-4,"{near:e} off its layer at {k}: {q:?}");
    }
}

/// **A trace keeps a sharp turn at its end** (#684 E): a sheet whose ridge turns at a radius of
/// 0.009 mm, cut by a plane in a V 3 mm long whose apex (of radius 0.003 mm, turning 143°) stands
/// 0.03 mm from where it leaves the sheet's edge, while the march's step `h0`, read off the sheet's
/// size, is 0.2 mm: the steps round the apex crowd that end, and are kept where they carry the
/// turn. Dropped by their distance alone, a chord was left across the apex. Traced from either
/// end the curve is one, through the apex, and on both surfaces.
#[test]
fn a_trace_keeps_a_sharp_turn_at_its_end() {
    use cad_kernel::geom::Surface;
    // z = y − y0 + s (√((x − cx)² + ε²) − ε), its x laid out by a sinh so the net's poles crowd
    // at the ridge: x − cx = ε sinh w
    let (s,eps,cx,y0): (f64,f64,f64,f64) = (3.,0.009,0.99,39.96);
    let a = ((1.-cx)/eps).asinh()+(cx/eps).asinh();
    let uc = (cx/eps).asinh()/a;
    let f = |u: f64,v: f64| {
        let (w,y) = (a*(u-uc),30.+10.*v);
        [cx+eps*w.sinh(),y,y-y0+s*eps*(w.cosh()-1.)]
    };
    let (net,_) = cad_kernel::nurbs::fit_net(&f,3,3,16,4,1e-10).unwrap();
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(net.clone()));
    let plane = Surface::Plane(Frame::about([0.;3],[0.,0.,1.]));
    let tol = 1e-6;
    // where it leaves: the edge x = 1 just past the apex, and the edge x = 0 down the far leg
    let q = |x: f64| s*(((x-cx)*(x-cx)+eps*eps).sqrt()-eps);
    let ends = [[1.,y0-q(1.),0.],[0.,y0-q(0.),0.]];
    let apex = [cx,y0,0.];
    for seeds in [vec![ends[1]],vec![ends[0]],vec![ends[1],ends[0]]] {
        let curves = cad_kernel::ssi::trace(&plane,&sheet,&seeds,[-1.,29.,-5.],[2.,41.,5.],tol).unwrap();
        assert_eq!(curves.len(),1,"{seeds:?}");
        let c = &curves[0];
        let span = span(c);
        let near = cad_kernel::util::space::distance(c.point(c.inverse(apex)),apex);
        assert!(near <= 16.*tol,"{seeds:?}: the curve passes {near:e} from the apex");
        for k in 0..=4000 {
            let p = c.point(span[0]+(span[1]-span[0])*k as f64/4000.);
            let off = plane.implicit(p).abs().max(sheet.implicit(p).abs());
            assert!(off <= tol,"{seeds:?}: {k}: {p:?} off by {off:e}");
        }
    }
}

/// How many of a mesh's sides are not used once each way: none, where it is closed.
pub(crate) fn open_sides(m: &cad_kernel::Mesh) -> usize {
    let mut uses = std::collections::BTreeMap::new();
    for t in &m.tris {
        for k in 0..3 { *uses.entry((t[k],t[(k+1)%3])).or_insert(0) += 1; }
    }
    uses.iter().filter(|(&(p,q),&n)| n != 1 || uses.get(&(q,p)) != Some(&1)).count()
}

/// The volume a mesh encloses: the signed tetrahedra from the origin to each triangle.
pub(crate) fn mesh_volume(m: &cad_kernel::mesh::Mesh) -> f64 {
    m.tris.iter().map(|t| {
        let [a,b,c] = t.map(|i| m.pts[i as usize]);
        (a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]))/6.
    }).sum()
}

/// A B-spline of degree three over `knots`' interior (clamped at 0 and 1) through `poles`.
fn cubic(poles: &[V],interior: &[f64]) -> std::sync::Arc<cad_kernel::geom::BSpline> {
    let mut knots = vec![0.;4];
    knots.extend(interior);
    knots.extend([1.;4]);
    std::sync::Arc::new(cad_kernel::geom::BSpline::new(3,knots,poles.to_vec()).unwrap())
}

/// A box handed over as a native kernel's JSON (`brep::json`, phase 1): its top a cubic B-spline
/// face on a domain away from 0, one of its pcurves a kernel's gap off its neighbours (closed in the
/// parameters by `props`, or the flux would be off by the gap times `G` there), its bottom written
/// reversed and its uses out of walking order — read, checked, and its volume `a·b·c` wherever it is.
#[test]
fn a_box_read_from_json_is_its_closed_form() {
    let (a,b,c,o) = (3.,2.,1.5,[1000.,-2000.,500.]);
    let at = |x: f64,y: f64,z: f64| [o[0]+x,o[1]+y,o[2]+z];
    let corners: Vec<V> = (0..8).map(|k| at(if k&1 == 0 { 0. } else { a },if k&2 == 0 { 0. } else { b },if k&4 == 0 { 0. } else { c })).collect();
    let sub = |p: V,q: V| [p[0]-q[0],p[1]-q[1],p[2]-q[2]];
    let dot = |p: V,q: V| p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
    let edges: Vec<[usize;2]> = (0..8).flat_map(|i| [1,2,4].into_iter().filter(move |&m| i&m == 0).map(move |m| [i,i|m])).collect();
    let v3 = |p: V| format!("[{},{},{}]",p[0],p[1],p[2]);
    let mut json = format!("{{\"vertices\":[{}],\"edges\":[",corners.iter().map(|&p| format!("{{\"p\":{},\"tol\":0}}",v3(p))).collect::<Vec<_>>().join(","));
    json += &edges.iter().map(|&[i,j]| {
        let d = sub(corners[j],corners[i]);
        let len = dot(d,d).sqrt();
        format!("{{\"v\":[{i},{j}],\"t\":[0,{len}],\"tol\":0,\"curve\":{{\"kind\":\"line\",\"p\":{},\"d\":{}}}}}",v3(corners[i]),v3([d[0]/len,d[1]/len,d[2]/len]))
    }).collect::<Vec<_>>().join(",");
    json += "],\"faces\":[";
    // each face: its corners, its parameters (an affine map of a point), its surface, and whether
    // it is written reversed; the loop runs counter-clockwise in the parameters as written
    let plane = |q: V,x: V,y: V,z: V| format!("{{\"kind\":\"plane\",\"frame\":{{\"o\":{},\"x\":{},\"y\":{},\"z\":{}}}}}",v3(q),v3(x),v3(y),v3(z));
    // the top: x in u over [2, 5] with a knot at 3, from 300 times the box's width before it (so the
    // face is a strip at the end of its surface's chart, far from where `G` starts), y in v over
    // [−1, 1] with one at ½, its poles at the Greville abscissae so the cubic net is exactly the
    // plane, linearly parameterised
    let (uk,vk) = ([2.,2.,2.,2.,3.,5.,5.,5.,5.],[-1.,-1.,-1.,-1.,0.5,1.,1.,1.,1.]);
    let greville = |k: &[f64],i: usize| (k[i+1]+k[i+2]+k[i+3])/3.;
    let poles = (0..5).map(|i| format!("[{}]",(0..5).map(|j| v3(at(-300.*a+301.*a*(greville(&uk,i)-2.)/3.,b*(greville(&vk,j)+1.)/2.,c))).collect::<Vec<_>>().join(","))).collect::<Vec<_>>().join(",");
    let top = format!("{{\"kind\":\"bspline\",\"du\":3,\"dv\":3,\"uknots\":{uk:?},\"vknots\":{vk:?},\"poles\":[{poles}]}}");
    let top_uv = move |p: V| [2.+3.*(p[0]-o[0]+300.*a)/(301.*a),-1.+2.*(p[1]-o[1])/b];
    type Uv = Box<dyn Fn(V) -> [f64;2]>;
    let frame_uv = |r: V,x: V,y: V| -> Uv { Box::new(move |p: V| { let q = [p[0]-r[0],p[1]-r[1],p[2]-r[2]]; [q[0]*x[0]+q[1]*x[1]+q[2]*x[2],q[0]*y[0]+q[1]*y[1]+q[2]*y[2]] }) };
    let faces: Vec<(Vec<usize>,Uv,String,bool)> = vec![
        // the bottom, its frame facing in and the face written reversed
        (vec![0,1,2,3],frame_uv(o,[1.,0.,0.],[0.,1.,0.]),plane(o,[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]),true),
        (vec![4,5,6,7],Box::new(top_uv),top,false),
        (vec![0,1,4,5],frame_uv(o,[1.,0.,0.],[0.,0.,1.]),plane(o,[1.,0.,0.],[0.,0.,1.],[0.,-1.,0.]),false),
        (vec![2,3,6,7],frame_uv(at(0.,b,0.),[0.,0.,1.],[1.,0.,0.]),plane(at(0.,b,0.),[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]),false),
        (vec![0,2,4,6],frame_uv(o,[0.,0.,1.],[0.,1.,0.]),plane(o,[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]),false),
        (vec![1,3,5,7],frame_uv(at(a,0.,0.),[0.,1.,0.],[0.,0.,1.]),plane(at(a,0.,0.),[0.,1.,0.],[0.,0.,1.],[1.,0.,0.]),false),
    ];
    json += &faces.iter().enumerate().map(|(fi,(ks,uv,surface,reversed))| {
        // counter-clockwise about the centre in the parameters
        let mid = ks.iter().fold([0.,0.],|m,&k| { let p = uv(corners[k]); [m[0]+p[0]/4.,m[1]+p[1]/4.] });
        let mut ring = ks.clone();
        ring.sort_by(|&i,&j| { let (p,q) = (uv(corners[i]),uv(corners[j])); (p[1]-mid[1]).atan2(p[0]-mid[0]).total_cmp(&(q[1]-mid[1]).atan2(q[0]-mid[0])) });
        let mut uses: Vec<String> = (0..4).map(|n| {
            let (p,q) = (ring[n],ring[(n+1)%4]);
            let e = edges.iter().position(|&[i,j]| (i,j) == (p,q) || (i,j) == (q,p)).unwrap();
            let [i,j] = edges[e];
            let (mut s,t) = (uv(corners[i]),uv(corners[j]));
            // a kernel's gap: the top's first pcurve 1e-7 off its neighbours in v
            if fi == 1 && n == 0 { s[1] += 1e-7; }
            let len = dot(sub(corners[j],corners[i]),sub(corners[j],corners[i])).sqrt();
            format!("{{\"edge\":{e},\"reversed\":{},\"pcurve\":{{\"kind\":\"line\",\"p\":[{},{},0],\"d\":[{},{},0]}}}}",(i,j) == (q,p),s[0],s[1],(t[0]-s[0])/len,(t[1]-s[1])/len)
        }).collect();
        uses.swap(1,3);
        format!("{{\"reversed\":{reversed},\"surface\":{surface},\"loops\":[{{\"outer\":true,\"uses\":[{}]}}]}}",uses.join(","))
    }).collect::<Vec<_>>().join(",");
    json += "]}";
    let brep = cad_kernel::json::read(&json).unwrap();
    brep.check(1e-9).unwrap();
    assert!(brep.edges().iter().all(|e| e.tol() < 2e-7),"{:?}",brep.edges().iter().map(|e| e.tol()).collect::<Vec<_>>());
    // within what the gap itself moves the boundary (its length times it, times the distance from
    // the origin), where unclosed it would be off by the gap times the strip's distance along the chart
    let near = |v: f64| assert!((v-a*b*c).abs() < 1e-4,"{v} against {}",a*b*c);
    near(volume(&brep));
    // and wherever it stands
    near(volume(&brep.moved(&Rigid {t:[-3000.,700.,40.],..Rigid::identity()})));
}

/// A net cut to a box is the same surface there: the same point at the same parameters, for a box
/// that cuts across spans and one that starts at the domain's own start.
#[test]
fn a_net_segmented_is_the_same_surface() {
    use cad_kernel::nurbs::Net;
    let (uknots,vknots) = (vec![0.,0.,0.,0.,0.3,0.45,1.,1.,1.,1.],vec![-1.,-1.,-1.,0.2,0.5,2.,2.,2.]);
    let poles: Vec<Vec<V>> = (0..6).map(|i| (0..5).map(|j| {
        let (x,y) = (i as f64,j as f64);
        [x+0.3*(x*y).sin(),y-0.2*x*x,0.1*x*y+(x+2.*y).cos()]
    }).collect()).collect();
    let net = Net::of(3,2,uknots,vknots,poles,None);
    for (bu,bv) in [([0.1,0.7],[-0.5,1.2]),([0.,0.4],[0.5,2.]),([0.3,0.45],[-1.,0.2])] {
        let cut = net.segment(bu,bv);
        assert_eq!(cut.domain(),[bu,bv]);
        for i in 0..=6 { for j in 0..=6 {
            let (u,v) = (bu[0]+(bu[1]-bu[0])*i as f64/6.,bv[0]+(bv[1]-bv[0])*j as f64/6.);
            let (a,b) = (net.d1(u,v),cut.d1(u,v));
            for (p,q) in [(a.0,b.0),(a.1,b.1),(a.2,b.2)] {
                assert!((0..3).all(|c| (p[c]-q[c]).abs() <= 1e-11),"{bu:?} {bv:?} at ({u}, {v}): {p:?} against {q:?}");
            }
        } }
        assert!(cut.poles.len() <= net.poles.len()+3 && cut.poles[0].len() <= net.poles[0].len()+2);
    }
}

/// A curve cut to a stretch is the same curve there (`BSpline::segment`): the same point and
/// derivative at the same parameter, for a stretch across spans, one at the domain's start, and
/// a rational curve's.
#[test]
fn a_curve_segmented_is_the_same_curve() {
    use cad_kernel::nurbs::BSpline;
    let knots = vec![0.,0.,0.,0.,0.3,0.45,0.7,1.,1.,1.,1.];
    let poles: Vec<V> = (0..7).map(|i| { let x = i as f64; [x+0.3*x.sin(),-0.2*x*x,(2.*x).cos()] }).collect();
    let plain = BSpline::new(3,knots.clone(),poles.clone()).unwrap();
    let weights: Vec<f64> = (0..7).map(|i| 1.+0.4*(i as f64).sin().abs()).collect();
    let rational = BSpline::rational(3,knots,poles,weights).unwrap();
    for b in [&plain,&rational] {
        for d in [[0.1,0.7],[0.,0.4],[0.3,0.45],[0.52,1.]] {
            let cut = b.segment(d);
            assert_eq!(cut.domain(),d);
            assert_eq!(cut.is_rational(),b.is_rational());
            for i in 0..=12 {
                let t = d[0]+(d[1]-d[0])*i as f64/12.;
                let (x,y) = (b.d1(t),cut.d1(t));
                for (p,q) in [(x.0,y.0),(x.1,y.1)] {
                    assert!((0..3).all(|c| (p[c]-q[c]).abs() <= 1e-10),"{d:?} at {t}: {p:?} against {q:?}");
                }
            }
            assert!(cut.poles.len() <= b.poles.len()+3);
        }
    }
}

/// **A curve cut a rounding off a knot is cut at that knot**: put in beside it, the cut would close
/// a span of no length at the curve's end, its poles one point and its rate there none, where the
/// search for a point's foot stands still. Cut a few units in the last place either side of a knot,
/// at either end, the curve leaves its ends at the rate it had there, and a point of it a little way
/// in is found.
#[test]
fn a_curve_cut_a_rounding_off_a_knot_is_cut_there() {
    use cad_kernel::nurbs::{distinct,BSpline};
    let poles: Vec<V> = (0..7).map(|i| { let x = i as f64; [x+0.3*x.sin(),-0.2*x*x,(2.*x).cos()] }).collect();
    let b = BSpline::new(3,vec![0.,0.,0.,0.,0.3,0.45,0.7,1.,1.,1.,1.],poles).unwrap();
    let beside = |x: f64,n: i64| f64::from_bits((x.to_bits() as i64+n) as u64);
    for n in [-3,-1,1,3] {
        for d in [[beside(0.3,n),1.],[0.,beside(0.7,n)],[beside(0.3,n),beside(0.7,-n)]] {
            let cut = b.segment(d);
            assert_eq!(cut.domain(),d);
            let ks = distinct(&cut.knots);
            assert!(ks.windows(2).all(|w| w[1].0-w[0].0 > 1e-9),"{d:?} leaves a span of no length: {ks:?}");
            for (t,step) in [(d[0],1e-3),(d[1],-1e-3)] {
                let (rate,want) = (cut.d1(t).1,b.d1(t).1);
                assert!((0..3).all(|c| (rate[c]-want[c]).abs() <= 1e-9),"{d:?} at {t}: the rate {rate:?}, not {want:?}");
                let p = b.point(t+step);
                let foot = cad_kernel::geom::Curve::BSpline(std::sync::Arc::new(cut.clone())).inverse(p);
                assert!((foot-t-step).abs() <= 1e-9,"{d:?}: the point at {} read at {foot}",t+step);
            }
        }
    }
}

/// A net carried on past its domain (`Net::extended`) is its own polynomials continued: a net cut
/// short within its end span and carried back out to where it was cut is the uncut net there, at
/// either end and along either parameter — over the cut's domain the same surface as the cut.
#[test]
fn a_net_extended_is_its_own_polynomials_carried_on() {
    use cad_kernel::nurbs::Net;
    let (uknots,vknots) = (vec![0.,0.,0.,0.,0.3,0.45,1.,1.,1.,1.],vec![-1.,-1.,-1.,0.2,0.5,2.,2.,2.]);
    let poles: Vec<Vec<V>> = (0..6).map(|i| (0..5).map(|j| {
        let (x,y) = (i as f64,j as f64);
        [x+0.3*(x*y).sin(),y-0.2*x*x,0.1*x*y+(x+2.*y).cos()]
    }).collect()).collect();
    let net = Net::of(3,2,uknots,vknots,poles,None);
    let agree = |a: &Net,b: &Net,[u0,u1]: [f64;2],[v0,v1]: [f64;2],what: &str| {
        for i in 0..=8 { for j in 0..=8 {
            let (u,v) = (u0+(u1-u0)*i as f64/8.,v0+(v1-v0)*j as f64/8.);
            let (p,q) = (a.d1(u,v),b.d1(u,v));
            for (x,y) in [(p.0,q.0),(p.1,q.1),(p.2,q.2)] {
                assert!((0..3).all(|c| (x[c]-y[c]).abs() <= 1e-9*(1.+x[c].abs())),"{what} at ({u}, {v}): {x:?} against {y:?}");
            }
        } }
    };
    // (the cut's box, the parameter, the end, how far: the cut ends within the uncut net's end span)
    for (bu,bv,k,high,by) in [([0.,0.8],[-1.,2.],0,true,0.2),([0.1,1.],[-1.,2.],0,false,0.1),
        ([0.,1.],[-1.,1.5],1,true,0.5),([0.,1.],[-0.5,2.],1,false,0.5)] {
        let cut = net.segment(bu,bv);
        let wider = cut.extended(k,high,by).unwrap();
        wider.check().unwrap();
        let what = format!("{bu:?} × {bv:?} carried {by} along {k} past its {}",if high { "end" } else { "start" });
        let [[w0,w1],[x0,x1]] = wider.domain();
        let grown = if k == 0 { ([w0,w1],[x0,x1]) == (if high { [bu[0],bu[1]+by] } else { [bu[0]-by,bu[1]] },bv) }
            else { ([w0,w1],[x0,x1]) == (bu,if high { [bv[0],bv[1]+by] } else { [bv[0]-by,bv[1]] }) };
        assert!(grown,"{what}: domain {:?}",wider.domain());
        agree(&cut,&wider,bu,bv,&what);
        let beyond = match (k,high) { (0,true) => [bu[1],bu[1]+by],(0,false) => [bu[0]-by,bu[0]],(_,true) => [bv[1],bv[1]+by],_ => [bv[0]-by,bv[0]] };
        if k == 0 { agree(&net,&wider,beyond,bv,&what) } else { agree(&net,&wider,bu,beyond,&what) }
    }
    // a rational net is not carried on
    assert!(net.with_weights(Some(vec![vec![1.;5];6])).extended(0,true,0.1).is_none());
}

/// **A sector through the axis patterned is its whole** (`brep::pattern`): a disc's slice a pitch
/// wide, its two sides meeting along the axis, turned into its copies — what the sides share is
/// left out with them, and the caps' pieces close into whole discs, no vertex at their middle — is
/// the disc: three faces, its volume.
#[test]
fn a_disc_sliced_through_its_axis_patterned_is_the_disc() {
    use cad_kernel::pattern::pattern;
    use cad_kernel::util::space::{add,scale};
    let disc_prism = prism(&cad_kernel::build::disc([0.,0.,-6.],[0.,0.,1.],32.),0.,12.).unwrap();
    for n in [3,7,30] {
        let (from,pitch,r) = (2.7,TAU/n as f64,40.);
        let dir = |a: f64| [a.cos(),a.sin(),0.];
        let o = [0.,0.,-7.];
        let frame = cad_kernel::geom::Frame::new(o,[0.,0.,1.],dir(from));
        let wedge = Profile {origin:o,normal:[0.,0.,1.],names:vec![],loops:vec![vec![
            ProfileEdge::Line {a:o,b:add(o,scale(dir(from),r))},ProfileEdge::Arc {frame,r,span:Some([0.,pitch])},
            ProfileEdge::Line {a:add(o,scale(dir(from+pitch),r)),b:o}]]};
        let slice = cad_kernel::boolean::combined(&disc_prism,&prism(&wedge,0.,14.).unwrap(),cad_kernel::boolean::Op::Common,1e-9).unwrap();
        let built = pattern(&slice,[0.;3],[0.,0.,1.],n,1e-9).unwrap_or_else(|e| panic!("{n} copies: {e}"));
        built.solid.check(1e-9).unwrap_or_else(|e| panic!("{n} copies: {e}"));
        assert_eq!(built.solid.faces().len(),3,"{n} copies: two discs and a cylinder");
        close(volume(&built.solid),PI*32.*32.*12.);
    }
}

#[test]
fn interior_samples_are_inside_and_no_deeper_than_they_are() {
    use cad_kernel::query::interior;
    // a block with a ball cut from it: every sample is in the block and out of the ball, and its
    // depth is no more than its distance from either
    let (lo,hi) = ([0.,0.,0.],[10.,6.,4.]);
    let (c,r) = ([5.,3.,2.],1.5);
    let solid = cad_kernel::boolean::boolean(&block(lo,hi),&ball(c,r),cad_kernel::boolean::Op::Cut,1e-9).unwrap();
    let samples = interior(&solid,8).unwrap();
    assert_eq!(samples.len(),8);
    for (p,d) in &samples {
        let to_box = (0..3).map(|k| (p[k]-lo[k]).min(hi[k]-p[k])).fold(f64::INFINITY,f64::min);
        let to_ball = ((p[0]-c[0]).powi(2)+(p[1]-c[1]).powi(2)+(p[2]-c[2]).powi(2)).sqrt()-r;
        assert!(to_box > 0. && to_ball > 0.,"{p:?} outside");
        assert!(*d <= to_box.min(to_ball)+1e-12 && *d > 0.,"{p:?} said {d} deep, {to_box} and {to_ball} from the walls");
    }
    // the deepest is nearly as deep as the deepest point of the solid: a corner region 2 from the walls
    assert!(samples[0].1 > 1.2,"{samples:?}");
}

/// **A cell thinner than its first mesh's sag is sampled on a finer one** (#904 A1/A2): a tube whose
/// wall is 4 µm thick, 17 mm across its box, is meshed first to a sag of 2.7 µm, which no point of
/// the wall clears; read again ten times finer, its samples lie in the wall no deeper than they
/// are. Before, it had none, as the tip relief a hypoid's flank keeps at its
/// mill had none (`hypoid_mill_sheet::the_pinion_at_the_found_mill_is_built_by_sectors`).
#[test]
fn a_cell_thinner_than_its_first_mesh_is_sampled_on_a_finer_one() {
    use cad_kernel::query::interior;
    let (c,r,wall,z) = ([0.,0.,0.],5.,0.004,[0.,10.]);
    let tube = cad_kernel::boolean::boolean(&rod(c,r+wall,z),&rod(c,r,[z[0]-1.,z[1]+1.]),cad_kernel::boolean::Op::Cut,1e-9)
        .unwrap();
    let samples = interior(&tube,4).unwrap();
    assert!(!samples.is_empty());
    for (p,d) in &samples {
        let radius = (p[0]*p[0]+p[1]*p[1]).sqrt();
        let to_walls = (radius-r).min(r+wall-radius).min(p[2]-z[0]).min(z[1]-p[2]);
        assert!(to_walls > 0.,"{p:?} outside the wall");
        assert!(*d > 0. && *d <= to_walls+1e-12,"{p:?} said {d} deep, {to_walls} from the walls");
    }
}

/// **How thick a cell is where it is thickest** (#904 A1): a block's least side, a wedge's largest
/// ball, and a thin wall's own 4 µm. Never more than it is, and within a twentieth of it.
#[test]
fn a_solids_thickness_is_its_largest_balls() {
    use cad_kernel::query::thickest;
    let near = |b: &cad_kernel::topo::Brep,sag: f64,t: f64| {
        let read = thickest(b,sag).unwrap();
        assert!(read <= t+1e-9 && read > 0.95*t,"{read} against {t}");
    };
    near(&block([0.,0.,0.],[10.,6.,4.]),1e-3,4.);
    // a corner cut from a block by a plane: legs 0.1 and 0.02 across, 5 long, the ball its section's
    // inscribed circle, of the legs less the hypotenuse
    let (a,b,l) = (0.1_f64,0.02_f64,5.);
    let corners = [[0.,0.,0.],[a,0.,0.],[0.,b,0.]];
    let section = vec![line(corners[0],corners[1]),line(corners[1],corners[2]),line(corners[2],corners[0])];
    let wedge = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![section],names:Vec::new()},0.,l).unwrap();
    near(&wedge,1e-4,a+b-a.hypot(b));
    let wall = cad_kernel::boolean::boolean(&rod([0.;3],5.004,[0.,10.]),&rod([0.;3],5.,[-1.,11.]),cad_kernel::boolean::Op::Cut,1e-9).unwrap();
    near(&wall,1e-4,0.004);
}

#[test]
fn a_grid_interpolated_passes_through_it_and_makes_a_sheet() {
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    // a saddle sampled unevenly: rows bunched toward one end
    let (rows,cols) = (9,7);
    let pts: Vec<V> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let (x,y) = ((i as f64/8.).powf(1.5)*10.,j as f64*1.5);
        [x,y,0.05*(x*x-y*y)]
    })).collect();
    for kind in [Parametrization::Even,Parametrization::ChordLength,Parametrization::Centripetal] {
        let net = interpolate_net(&pts,rows,cols,kind).unwrap();
        assert_eq!((net.du,net.dv),(3,3));
        // through every grid point at the parameters it was given: found again by the surface's inverse
        let s = cad_kernel::geom::Surface::BSpline(cad_kernel::geom::Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(net.clone()));
        for &p in &pts {
            let q = s.point(s.inverse(p));
            assert!(cad_kernel::util::space::distance(p,q) < 1e-9,"{kind:?}: {p:?} against {q:?}");
        }
        // the sheet's boundary is the grid's: its corners the grid's corners
        let b = cad_kernel::build::sheet(net).unwrap();
        assert_eq!(b.faces().len(),1);
        for (k,&c) in [0,(rows-1)*cols,rows*cols-1,cols-1].iter().enumerate() {
            assert!(cad_kernel::util::space::distance(b.vertices()[k].p,pts[c]) < 1e-12);
        }
        // each use's pcurve and its edge agree along it
        let f = &b.faces()[0];
        for c in &f.loops[0] {
            let e = &b.edges()[c.edge.index()];
            for t in [0.,0.3,0.7,1.] {
                let x = e.t[0]+(e.t[1]-e.t[0])*t;
                let uv = c.pcurve.at(x,e,&f.surface,b.vertices());
                assert!(cad_kernel::util::space::distance(f.surface.point(uv),e.point(x,b.vertices())) < 1e-12);
            }
        }
    }
}

/// A grid creased along a row (`nurbs::interpolate_creased`, #684 O): a floor 6 wide (z = 0) bent
/// up a right angle into a wall (x = 6), rows across the bend and columns along y, creased at the
/// bend's row. The net passes through every point at its `net_parameters`, its knot at the crease
/// stands three times over, and each side is its own stretch's fit: the floor lies in its plane and
/// the wall in its own to rounding, where one smooth fit through the bend rings out of both. Cut at
/// the crease (`build::grid_sheet`), the two faces share its row as an edge.
#[test]
fn a_grid_creased_along_a_row_is_its_stretches_fits_joined_there() {
    use cad_kernel::nurbs::{interpolate_creased,interpolate_net,net_parameters,Parametrization};
    let (rows,cols,crease) = (11,5,6);
    let pts: Vec<V> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let y = j as f64*2.;
        if i <= crease { [i as f64,y,0.] } else { [6.,y,(i-crease) as f64] }
    })).collect();
    let kind = Parametrization::ChordLength;
    let net = interpolate_creased(&pts,rows,cols,kind,&[crease]).unwrap();
    let (tu,tv) = net_parameters(&pts,rows,cols,kind).unwrap();
    assert_eq!(net.uknots.iter().filter(|&&k| k == tu[crease]).count(),3);
    for i in 0..rows { for j in 0..cols {
        assert!(cad_kernel::util::space::distance(net.point(tu[i],tv[j]),pts[i*cols+j]) < 1e-12,"row {i}, column {j}");
    } }
    // each side in its own plane, read between the rows and the columns
    let off = |net: &cad_kernel::nurbs::Net| (0..=200).flat_map(|a| (0..=20).map(move |b| (a,b))).map(|(a,b)| {
        let (u,v) = (a as f64/200.,b as f64/20.);
        let p = net.point(u,v);
        if u <= tu[crease] { p[2].abs() } else { (p[0]-6.).abs() }
    }).fold(0_f64,f64::max);
    assert!(off(&net) < 1e-12,"{}",off(&net));
    assert!(off(&interpolate_net(&pts,rows,cols,kind).unwrap()) > 1e-2);
    let sheet = cad_kernel::build::grid_sheet(&net,&[0.,tu[crease],1.],&[0.,1.],&["floor".into(),"wall".into()],[false,false]).unwrap();
    assert_eq!((sheet.faces().len(),sheet.edges().len(),sheet.vertices().len()),(2,7,6));
}

/// A net closed round an axis is cut into a ring of faces (`build::grid_sheet`, #684 N): a cylinder of
/// radius 3 sampled once round, its last column its first, cut in two along it and in four round
/// it. Neighbours share their edges and corners and the last round closes on the first's, so only
/// the rims' edges are used once; each use's pcurve lies on its edge; and a block split by it
/// leaves the cylinder's core, π r² h, and the rest.
#[test]
fn a_net_closed_round_an_axis_is_a_ring_of_faces() {
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    let (rows,cols) = (7,37);
    let pts: Vec<V> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let a = TAU*(j%(cols-1)) as f64/(cols-1) as f64;
        [3.*a.cos(),3.*a.sin(),-5.+10.*i as f64/(rows-1) as f64]
    })).collect();
    let net = interpolate_net(&pts,rows,cols,Parametrization::ChordLength).unwrap();
    let [[a,z],[c,d]] = net.domain();
    let vs: Vec<f64> = (0..=4).map(|k| c+(d-c)*k as f64/4.).collect();
    let sheet = cad_kernel::build::grid_sheet(&net,&[a,(a+z)/2.,z],&vs,&["low".into(),"high".into()],[false,true]).unwrap();
    assert_eq!((sheet.faces().len(),sheet.edges().len(),sheet.vertices().len()),(8,20,12));
    assert_eq!(sheet.faces().iter().filter(|f| f.name == "high").count(),4);
    let mut uses = vec![0;sheet.edges().len()];
    for f in sheet.faces() {
        for c in &f.loops[0] {
            uses[c.edge.index()] += 1;
            let e = &sheet.edges()[c.edge.index()];
            for t in [0.,0.3,0.7,1.] {
                let x = e.t[0]+(e.t[1]-e.t[0])*t;
                let uv = c.pcurve.at(x,e,&f.surface,sheet.vertices());
                assert!(cad_kernel::util::space::distance(f.surface.point(uv),e.point(x,sheet.vertices())) < 1e-9);
            }
        }
    }
    assert_eq!((uses.iter().filter(|&&n| n == 1).count(),uses.iter().filter(|&&n| n == 2).count()),(8,12));
    let block = prism(&cad_kernel::build::square([0.;3],[0.,0.,1.],4.),-2.,2.).unwrap();
    let mut cells: Vec<f64> = cad_kernel::boolean::split(&block,&sheet,1e-6).unwrap().iter().map(volume).collect();
    cells.sort_by(f64::total_cmp);
    let core = PI*9.*4.;
    assert_eq!(cells.len(),2,"{cells:?}");
    assert!((cells[0]-core).abs() < 1e-5*core && (cells[1]-(256.-core)).abs() < 1e-5*core,"{cells:?} against {core}");
}

/// The standard biquadratic NURBS sphere of radius 5 about the origin, a 9 × 5 rational net closed
/// round onto two poles, cut by `build::grid_sheet` two round and two up.
pub(crate) fn nurbs_ball() -> cad_kernel::topo::Brep {
    use cad_kernel::nurbs::Net;
    let (r,h) = (5.,std::f64::consts::FRAC_1_SQRT_2);
    let circle = [[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.],[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.]];
    let circle_w = [1.,h,1.,h,1.,h,1.,h,1.];
    let meridian = [[0.,-r],[r,-r],[r,0.],[r,r],[0.,r]];
    let meridian_w = [1.,h,1.,h,1.];
    let net = Net::of(2,2,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],vec![0.,0.,0.,0.5,0.5,1.,1.,1.],circle.iter().map(|c| meridian.iter().map(|m| [m[0]*c[0],m[0]*c[1],m[1]]).collect()).collect(),Some(circle_w.iter().map(|wi| meridian_w.iter().map(|wj| wi*wj).collect()).collect()));
    cad_kernel::build::grid_sheet(&net,&[0.,0.5,1.],&[0.,0.5,1.],&["east".into(),"west".into()],[true,false]).unwrap()
}

/// **A net whose first and last rows of poles each collapse to a point is a ball**
/// (brep-bench's geometry/nurbs-sphere): the standard biquadratic NURBS sphere, a 9 × 5 rational
/// net, cut by `build::grid_sheet` two round and two up. Each collapsed row is a pole — one vertex
/// and a degenerate edge in each face it bounds, as a sphere's are — so the sheet is a closed
/// boundary `check` holds: the ball, `500π/3` and `100π`.
#[test]
fn a_net_closed_round_onto_two_poles_is_a_ball() {
    use cad_kernel::topo::EdgeCurve;
    let ball = nurbs_ball();
    ball.check(1e-9).unwrap();
    assert_eq!(ball.edges().iter().filter(|e| matches!(e.curve,EdgeCurve::Degenerate)).count(),4,"each face ends at a pole");
    assert_eq!(ball.vertices().len(),4,"a vertex at each pole, two round the equator");
    close(volume(&ball),500.*PI/3.);
    close(total_area(&ball),100.*PI);
}

/// **A torus cut along its own seam** (brep-bench's shell/half-torus-open-ends): the plane through
/// the axis that holds the torus's seam meets it in two circles, one of them that seam. The
/// arrangement traces both, and drops the one along the seam as the edge it is (#735 A2) — which
/// the plane must still be cut by: that edge is laid across the plane where it lies inside it. Kept
/// either side, half the torus, `π²Rr²` and `2π²Rr + 2πr²`, its two section discs and one face of
/// the torus.
#[test]
fn a_torus_cut_along_its_seam_is_half_of_it() {
    use cad_kernel::build::{kept,torus};
    let (big,r) = (6.,2.);
    let whole = torus([0.;3],[0.,0.,1.],big,r).unwrap();
    for n in [[0.,1.,0.],[0.,-1.,0.]] {
        let half = kept(&whole,[0.;3],n,0.).unwrap();
        half.check(1e-9).unwrap();
        assert_eq!(face_kinds(&half),["plane","plane","torus"]);
        assert!((volume(&half)-PI*PI*big*r*r).abs() <= 1e-9*PI*PI*big*r*r,"{}",volume(&half));
        let area = 2.*PI*PI*big*r+2.*PI*r*r;
        assert!((total_area(&half)-area).abs() <= 1e-9*area,"{}",total_area(&half));
    }
}

/// A net closed the other way, along its rows, is cut into a tube of faces (`build::grid_sheet`,
/// #684 W): the same cylinder, its rows now once round, the last its first, as a sheet along a
/// characteristic that closes on itself is, and its columns up it; cut four round and in two up it.
/// Each face's edges are its neighbours' and the last round closes on the first's, so only the
/// rims' edges are used once; each use's pcurve lies on its edge; and the block it splits leaves
/// the core, π r² h, and the rest.
#[test]
fn a_net_closed_along_its_rows_is_a_tube_of_faces() {
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    let (rows,cols) = (37,7);
    let pts: Vec<V> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let a = TAU*(i%(rows-1)) as f64/(rows-1) as f64;
        [3.*a.cos(),3.*a.sin(),-5.+10.*j as f64/(cols-1) as f64]
    })).collect();
    let net = interpolate_net(&pts,rows,cols,Parametrization::ChordLength).unwrap();
    let [[a,z],[c,d]] = net.domain();
    let us: Vec<f64> = (0..=4).map(|k| a+(z-a)*k as f64/4.).collect();
    let names: Vec<String> = (0..4).map(|k| format!("quarter {k}")).collect();
    let sheet = cad_kernel::build::grid_sheet(&net,&us,&[c,(c+d)/2.,d],&names,[true,false]).unwrap();
    assert_eq!((sheet.faces().len(),sheet.edges().len(),sheet.vertices().len()),(8,20,12));
    assert!(cad_kernel::build::grid_sheet(&net,&[a,z],&[c,d],&names[..1],[true,false]).is_err(),"one face round is refused");
    let mut uses = vec![0;sheet.edges().len()];
    for f in sheet.faces() {
        for c in &f.loops[0] {
            uses[c.edge.index()] += 1;
            let e = &sheet.edges()[c.edge.index()];
            for t in [0.,0.3,0.7,1.] {
                let x = e.t[0]+(e.t[1]-e.t[0])*t;
                let uv = c.pcurve.at(x,e,&f.surface,sheet.vertices());
                assert!(cad_kernel::util::space::distance(f.surface.point(uv),e.point(x,sheet.vertices())) < 1e-9);
            }
        }
    }
    assert_eq!((uses.iter().filter(|&&n| n == 1).count(),uses.iter().filter(|&&n| n == 2).count()),(8,12));
    let block = prism(&cad_kernel::build::square([0.;3],[0.,0.,1.],4.),-2.,2.).unwrap();
    let mut cells: Vec<f64> = cad_kernel::boolean::split(&block,&sheet,1e-6).unwrap().iter().map(volume).collect();
    cells.sort_by(f64::total_cmp);
    let core = PI*9.*4.;
    assert_eq!(cells.len(),2,"{cells:?}");
    assert!((cells[0]-core).abs() < 1e-5*core && (cells[1]-(256.-core)).abs() < 1e-5*core,"{cells:?} against {core}");
}

/// **A tube is one cylinder's faces round it, open at its ends** (`build::tube`, #684 X): four faces
/// of the one cylinder, each a quarter of it between two lines along it, so only the eight arcs at
/// its ends are used once; each use's pcurve lies on its edge; and the block it splits leaves the
/// core, π r² h, to rounding, and the rest. Two faces round at least.
#[test]
fn a_tube_is_one_cylinders_faces_open_at_its_ends() {
    let tube = cad_kernel::build::tube([1.,0.5,-5.],[0.,0.,1.],3.,10.,4).unwrap();
    assert_eq!((tube.faces().len(),tube.edges().len(),tube.vertices().len()),(4,12,8));
    assert!(tube.faces().iter().all(|f| matches!(f.surface,cad_kernel::geom::Surface::Cylinder(_,r) if r == 3.)));
    assert!(cad_kernel::build::tube([0.;3],[0.,0.,1.],3.,10.,1).is_err(),"one face round is refused");
    let mut uses = vec![0;tube.edges().len()];
    for f in tube.faces() {
        for c in &f.loops[0] {
            uses[c.edge.index()] += 1;
            let e = &tube.edges()[c.edge.index()];
            for t in [0.,0.3,0.7,1.] {
                let x = e.t[0]+(e.t[1]-e.t[0])*t;
                let uv = c.pcurve.at(x,e,&f.surface,tube.vertices());
                assert!(cad_kernel::util::space::distance(f.surface.point(uv),e.point(x,tube.vertices())) < 1e-9);
            }
        }
    }
    assert_eq!((uses.iter().filter(|&&n| n == 1).count(),uses.iter().filter(|&&n| n == 2).count()),(8,4));
    let block = prism(&cad_kernel::build::square([0.;3],[0.,0.,1.],4.5),-2.,2.).unwrap();
    let mut cells: Vec<f64> = cad_kernel::boolean::split(&block,&tube,1e-6).unwrap().iter().map(volume).collect();
    cells.sort_by(f64::total_cmp);
    let core = PI*9.*4.;
    assert_eq!(cells.len(),2,"{cells:?}");
    assert!((cells[0]-core).abs() < 1e-12*core && (cells[1]-(324.-core)).abs() < 1e-12*core,"{cells:?} against {core}");
}

/// An interpolation of many points (solved in its band, past the dense solve's size) passes through
/// every one, at its own parameter.
#[test]
fn a_long_interpolation_passes_through_its_points() {
    let pts: Vec<[f64;3]> = (0..300).map(|k| { let a = k as f64*0.05; [10.*a.cos(),10.*a.sin(),0.3*a] }).collect();
    let mut t = vec![0.];
    for w in pts.windows(2) { t.push(t.last().unwrap()+cad_kernel::util::space::distance(w[0],w[1])); }
    let s = cad_kernel::nurbs::interpolate(&pts,&t,3).unwrap();
    let worst = pts.iter().zip(&t).map(|(p,&u)| cad_kernel::util::space::distance(s.point(u),*p)).fold(0.,f64::max);
    assert!(worst < 1e-9,"{worst}");
}

/// A meeting that runs off a sheet's patch ends at the patch's edge: past it the sheet's signed
/// distance runs on along its tangent extension, and a trace read by that alone went back and forth
/// at the edge a hundred thousand times.
#[test]
fn a_trace_off_a_sheets_patch_ends_at_its_edge() {
    use cad_kernel::geom::Surface;
    // a flat sheet over the unit square, and a ball centred on its edge x = 1
    let points: Vec<V> = (0..6).flat_map(|i| (0..6).map(move |j| [i as f64/5.,j as f64/5.,0.])).collect();
    let net = cad_kernel::nurbs::interpolate_net(&points,6,6,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let sheet = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),std::sync::Arc::new(net));
    let ball = Surface::Sphere(Frame::about([1.,0.5,0.],[0.,0.,1.]),0.3);
    let started = std::time::Instant::now();
    let curves = cad_kernel::ssi::trace(&ball,&sheet,&[[0.7,0.5,0.]],[-1.;3],[2.;3],1e-9).unwrap();
    assert!(started.elapsed().as_secs_f64() < 5.,"{:?}",started.elapsed());
    assert_eq!(curves.len(),1);
    // the half circle on the patch, its ends at x = 1 (within a step's halving at the edge)
    let c = &curves[0];
    let [t0,t1] = span(c);
    let ends = [c.point(t0),c.point(t1)];
    for e in ends { assert!((e[0]-1.).abs() < 1e-3 && e[0] <= 1.+1e-6,"{ends:?}"); }
}

/// A ball about the axis through `c` along the unit `axis`, its profile in the plane square to
/// `normal` (square to the axis): the seam where that plane cuts it.
fn ball_about(c: V,r: f64,axis: V,normal: V) -> cad_kernel::topo::Brep {
    use cad_kernel::util::space::{add,cross};
    let pole = |s: f64| add(c,scale3(axis,s));
    let p = Profile {names:vec![],origin:c,normal,loops:vec![vec![arc(c,r,normal,cross(axis,normal),Some([-PI/2.,PI/2.])),
        line(pole(-r),pole(r))]]};
    revolve(&p,c,axis,TAU).unwrap()
}

/// A torus about z through the origin, of major radius `big` and tube radius `r`.
fn torus(big: f64,r: f64) -> cad_kernel::topo::Brep {
    let p = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([big,0.,0.],r,XZ,[1.,0.,0.],None)]]};
    revolve(&p,[0.;3],[0.,0.,1.],TAU).unwrap()
}

/// The volume a ball about `c` of radius `r` shares with the torus about z of radii `big`, `tube`:
/// over the ball's disk seen from above, the overlap of the two vertical chords.
fn ball_in_torus(c: V,r: f64,big: f64,tube: f64) -> f64 {
    simpson(0.,1.,800,|s: f64| simpson(0.,TAU,800,|th: f64| {
        // s² spaced radially, so the integrand is smooth at the disk's rim
        let d = r*(1.-(1.-s)*(1.-s));
        let (x,y) = (c[0]+d*th.cos(),c[1]+d*th.sin());
        let ball = (r*r-d*d).max(0.).sqrt();
        let rho = x.hypot(y);
        let ring = (tube*tube-(rho-big)*(rho-big)).max(0.).sqrt();
        let chord = ((c[2]+ball).min(ring)-(c[2]-ball).max(-ring)).max(0.);
        chord*d*r*2.*(1.-s)
    }))
}

#[test]
fn a_closed_intersection_crossing_no_edge_is_found_whichever_way_a_seam_runs() {
    // issue #58: a small ball pressed into a torus meets it in one closed curve. About y its seam
    // misses that curve, so no edge of either crosses the other's face; about z it crosses it.
    use cad_kernel::boolean::{boolean,Op};
    let (big,tube) = (3.,1.);
    let ring = torus(big,tube);
    let whole = 2.*PI*PI*big*tube*tube;
    close(volume(&ring),whole);
    let at = 3./2f64.sqrt();
    let r = 0.2;
    let sphere = 4./3.*PI*r*r*r;
    for (what,z,inside) in [("a shallow pocket",1.1,None),("half sunk",0.9,None),("disjoint",1.3,Some(0.)),
        ("contained",0.5,Some(sphere))] {
        let c = [at,at,z];
        let shared = inside.unwrap_or_else(|| ball_in_torus(c,r,big,tube));
        for (seam,axis,normal) in [("about y",[0.,1.,0.],XY),("about z",[0.,0.,1.],XZ),("about x",[1.,0.,0.],XY)] {
            let ball = ball_about(c,r,axis,normal);
            for (op,want) in [(Op::Cut,whole-shared),(Op::Common,shared),(Op::Union,whole+sphere-shared)] {
                let out = boolean(&ring,&ball,op,1e-9).unwrap_or_else(|e| panic!("{what}, {seam}, {op:?}: {e}"));
                out.check(1e-8).unwrap_or_else(|e| panic!("{what}, {seam}, {op:?}: {e}"));
                let v = volume(&out);
                // the reference is a quadrature over a kinked integrand: good to ~1e-7 of the ball
                assert!((v-want).abs() <= 1e-6*sphere,"{what}, {seam}, {op:?}: {v} against {want} ({:e} of the ball)",(v-want)/sphere);
            }
        }
    }
}

#[test]
fn one_closed_intersection_found_does_not_hide_another() {
    // a ball about a point of a torus's core circle, the tube through it: two loops, where the tube
    // goes in and where it comes out. Traced from a point on one, the search finds the other.
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::ssi::{trace,unseen};
    let tol = 1e-9;
    let ring = Surface::Torus(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),3.,1.);
    let ball = Surface::Sphere(Frame::new([3.,0.,0.],[0.,0.,1.],[1.,0.,0.]),1.5);
    let (lo,hi) = ([-5.;3],[5.;3]);
    let whole = [[0.,TAU],[0.,TAU]];
    // along the top of the tube, 1.5 from the ball's centre
    let u = ((19.-2.25)/18f64).acos();
    let first = trace(&ring,&ball,&[[3.*u.cos(),3.*u.sin(),1.]],lo,hi,tol).unwrap();
    assert_eq!(first.len(),1);
    assert!(matches!(&first[0],Curve::Traced(t) if t.closed));
    let other = unseen(&ring,whole,&ball,&first,lo,hi,tol).unwrap().expect("the second loop");
    assert!(other[1] < -0.5 && ring.implicit(other).abs() <= 1e-8 && ball.implicit(other).abs() <= 1e-8,"{other:?}");
    let mut both = first.clone();
    both.extend(trace(&ring,&ball,&[other],lo,hi,tol).unwrap());
    assert_eq!(unseen(&ring,whole,&ball,&both,lo,hi,tol).unwrap(),None);
    // from the ball's side too
    assert!(unseen(&ball,[[0.,TAU],[-PI/2.,PI/2.]],&ring,&first,lo,hi,tol).unwrap().is_some_and(|p| p[1] < -0.5));
    // and nothing where the two are clear of each other
    let clear = Surface::Sphere(Frame::new([3.,0.,1.5],[0.,0.,1.],[1.,0.,0.]),0.4);
    assert_eq!(unseen(&ring,whole,&clear,&[],lo,hi,tol).unwrap(),None);
    assert_eq!(unseen(&clear,[[0.,TAU],[-PI/2.,PI/2.]],&ring,&[],lo,hi,tol).unwrap(),None);
}

#[test]
fn a_ball_resting_on_a_torus_touches_it_alone_and_one_sunk_in_is_not_missed() {
    // resting on the top of the tube the two touch at one point, read to second order wherever
    // the ball's seam runs: the meeting there is that point alone, and the ring is unchanged
    use cad_kernel::boolean::{boolean,Op};
    let ring = torus(3.,1.);
    let at = 3./2f64.sqrt();
    for (seam,axis,normal) in [("about y",[0.,1.,0.],XY),("about z",[0.,0.,1.],XZ)] {
        let ball = ball_about([at,at,1.2],0.2,axis,normal);
        let out = boolean(&ring,&ball,Op::Cut,1e-9).unwrap_or_else(|e| panic!("{seam}: {e}"));
        out.check(1e-8).unwrap();
        close(volume(&out),volume(&ring));
        // sunk a thousandth in, they cross in a small circle — no touch, though nearly one: traced,
        // never read as a point alone, the ring less a lens no larger than the ball's cap that deep
        let sunk = ball_about([at,at,1.199],0.2,axis,normal);
        let out = boolean(&ring,&sunk,Op::Cut,1e-9).unwrap_or_else(|e| panic!("{seam}: {e}"));
        let (lens,cap) = (volume(&ring)-volume(&out),PI*1e-6*(3.*0.2-1e-3)/3.);
        assert!(lens > 0.1*cap && lens < cap,"{seam}: {lens} against a cap of {cap}");
    }
}

/// Every point of a mesh of `b` (each on its surface) within `b.bounds()`, and the box `want` to
/// rounding where it is known (issue #59: a box short of its solid's extremes made a `through:`
/// cutter stop short of the stock).
fn boxed(b: &cad_kernel::topo::Brep,want: Option<(V,V)>) {
    let (lo,hi) = b.bounds();
    assert!(lo.iter().chain(&hi).all(|x| x.is_finite()),"{lo:?} {hi:?}");
    let slack = 1e-12*(1.+cad_kernel::util::space::distance(lo,hi));
    let m = cad_kernel::mesh::mesh(b,1e-3*b.size(),0.1).unwrap();
    for p in &m.pts {
        assert!((0..3).all(|k| p[k] >= lo[k]-slack && p[k] <= hi[k]+slack),"{p:?} outside {lo:?} {hi:?}");
    }
    // each face's own box, what a Boolean culls by and a ray is clipped to, holds its triangles, and
    // each edge's its curve (#63)
    let located = cad_kernel::query::Located::new(b,0.);
    for (t,&fi) in m.tris.iter().zip(&m.of) {
        let (lo,hi) = located.face_box(fi as usize);
        for p in t.map(|i| m.pts[i as usize]) {
            assert!((0..3).all(|k| p[k] >= lo[k]-slack && p[k] <= hi[k]+slack),
                "{p:?} of face {fi} (a {}) outside its box {lo:?} {hi:?}",b.faces()[fi as usize].surface.kind());
        }
    }
    for (i,e) in b.edges().iter().enumerate() {
        for j in 0..=512 {
            let p = e.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/512.,b.vertices());
            assert!(located.edge_gap(i as u32,p) <= slack,"{p:?} of edge {i} outside its box");
        }
    }
    if let Some((a,z)) = want {
        for k in 0..3 {
            assert!((lo[k]-a[k]).abs() <= slack && (hi[k]-z[k]).abs() <= slack,"{lo:?} {hi:?} against {a:?} {z:?}");
        }
    }
}

#[test]
fn curve_boxes_hold_every_point_and_reach_the_extremes() {
    use cad_kernel::geom::Curve;
    let n = [0.3,-0.5,0.8];
    let len = (0.09f64+0.25+0.64).sqrt();
    for k in 0..37 {
        let phase = TAU*k as f64/37.+PI/16.;
        let x = [phase.cos(),phase.sin(),0.];
        let f = Frame::new([1.,-2.,3.],n,x);
        for c in [Curve::Circle(f,10.),Curve::Ellipse(f,10.,4.)] {
            // the whole curve: in each coordinate the centre ± the amplitude, closed form
            let (lo,hi) = c.bounds([0.,TAU]);
            if let Curve::Circle(..) = c {
                for i in 0..3 {
                    let half = 10.*(1.-(n[i]/len).powi(2)).sqrt();
                    assert!((hi[i]-(f.o[i]+half)).abs() < 1e-12 && (lo[i]-(f.o[i]-half)).abs() < 1e-12,"{phase}: {lo:?} {hi:?}");
                }
            }
            // and arcs of it, starting anywhere and running any distance up to and past a turn
            for span in [[0.3,1.1],[-2.,0.5],[phase,phase+4.],[5.,12.]] {
                let (lo,hi) = c.bounds(span);
                let (mut a,mut z) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
                for j in 0..=4096 {
                    let p = c.point(span[0]+(span[1]-span[0])*j as f64/4096.);
                    for i in 0..3 { a[i] = a[i].min(p[i]); z[i] = z[i].max(p[i]); }
                }
                for i in 0..3 {
                    assert!(lo[i] <= a[i]+1e-12 && hi[i] >= z[i]-1e-12,"{span:?}: {lo:?} {hi:?} misses {a:?} {z:?}");
                    // no looser than the sampling's own shortfall
                    assert!(a[i]-lo[i] < 1e-5 && hi[i]-z[i] < 1e-5,"{span:?}: {lo:?} {hi:?} against {a:?} {z:?}");
                }
            }
        }
    }
    // a B-spline's stretch: within its poles' hull, so never short of a point
    let s = cubic(&[[10.,0.,0.],[12.,8.,1.],[9.,13.,-2.],[6.,14.,0.],[0.,10.,3.]],&[0.4]);
    let c = Curve::BSpline(s);
    for span in [[0.,1.],[0.1,0.35],[0.3,0.9]] {
        let (lo,hi) = c.bounds(span);
        for j in 0..=4096 {
            let p = c.point(span[0]+(span[1]-span[0])*j as f64/4096.);
            assert!((0..3).all(|i| p[i] >= lo[i]-1e-12 && p[i] <= hi[i]+1e-12),"{span:?}: {p:?} outside {lo:?} {hi:?}");
        }
    }
}

#[test]
fn a_cylinder_is_boxed_by_its_rim_whichever_way_its_circle_starts() {
    // the issue's stock: its circle's frame turned by phases between any samples' (11.25° among
    // them), the solid the same, its box the same
    for k in 0..=64 {
        let phase = TAU*k as f64/64.+if k == 64 { PI/16. } else { 0. };
        let rim = arc([0.;3],10.,XY,[phase.cos(),phase.sin(),0.],None);
        let b = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![rim]]},0.,2.).unwrap();
        boxed(&b,Some(([-10.,-10.,0.],[10.,10.,2.])));
    }
    // standing on a slant: each cap's centre ± its radius across the axis in each coordinate
    let n = [1.,1.,1.];
    let b = prism(&Profile {names:vec![],origin:[1.,2.,3.],normal:n,loops:vec![vec![arc([1.,2.,3.],2.,n,[1.,-1.,0.],None)]]},0.,5.).unwrap();
    let (across,up) = (2.*(2f64/3.).sqrt(),5./3f64.sqrt());
    boxed(&b,Some(([1.-across,2.-across,3.-across],[1.+up+across,2.+up+across,3.+up+across])));
}

#[test]
fn balls_tori_and_turns_are_boxed_by_their_closed_forms() {
    boxed(&ball([1.,2.,3.],4.),Some(([-3.,-2.,-1.],[5.,6.,7.])));
    boxed(&ball_about([1.,2.,3.],4.,[0.6,0.,0.8],[0.,1.,0.]),Some(([-3.,-2.,-1.],[5.,6.,7.])));
    boxed(&torus(5.,1.5),Some(([-6.5,-6.5,-1.5],[6.5,6.5,1.5])));
    // turned off its axes: R across the axis in each coordinate, and r every way
    let m = Rigid::turn([0.;3],[1.,-2.,0.5],0.7);
    let a = m.vector([0.,0.,1.]);
    let half: V = std::array::from_fn(|k| 5.*(1.-a[k]*a[k]).sqrt()+1.5);
    boxed(&torus(5.,1.5).moved(&m),Some((half.map(|h| -h),half)));
    // a tube turned through one radian, then back by 0.3: it runs from −0.3 to 0.7 about z, its
    // greatest x (4, at no turn) inside its face and on none of its edges
    let p = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![arc([3.,0.,1.],1.,XZ,[1.,0.,0.],None)]]};
    let back = Rigid::turn([0.;3],[0.,0.,1.],-0.3);
    let tube = revolve(&p,[0.;3],[0.,0.,1.],1.).unwrap().moved(&back);
    boxed(&tube,Some(([2.*0.7f64.cos(),-4.*0.3f64.sin(),0.],[4.,4.*0.7f64.sin(),2.])));
    // a spline turned the same way: a surface of revolution, its box held to its mesh
    let s = cubic(&[[2.,0.,0.],[5.,0.,1.],[3.,0.,2.],[2.,0.,3.]],&[]);
    let p = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![ProfileEdge::Spline(s),line([2.,0.,3.],[2.,0.,0.])]]};
    let turned = revolve(&p,[0.;3],[0.,0.,1.],1.).unwrap().moved(&back);
    assert!(turned.faces().iter().any(|f| f.surface.kind() == "revolution"));
    boxed(&turned,None);
}

/// **A face's box holds it, whatever its kind** (#63): a net closed on its poles, a patch bulging
/// off its four edges, a spline swept and leaning, screwed less than a turn, a turn and three, and
/// with a taper, a circle carried round a helix, a cone and a drafted wall — the ones whose edges,
/// read at points a stride apart, say least of where they reach.
#[test]
fn every_kind_of_face_is_boxed_whole() {
    use cad_kernel::build::{canal,cone,disc,drafted,screwed,sheet,tapered};
    boxed(&nurbs_ball(),Some(([-5.;3],[5.;3])));
    let bulge = |u: f64,v: f64| [6.*u,4.*v,9.*u*(1.-u)*v*(1.-v)];
    let (net,_) = cad_kernel::nurbs::fit_net(&bulge,2,2,2,2,1e-10).unwrap();
    let lean = Rigid::turn([1.,0.,0.],[1.,2.,-0.5],0.9);
    let patch = sheet(net).unwrap();
    for b in [patch.moved(&lean),patch] {
        let m = cad_kernel::mesh::mesh(&b,1e-3,0.1).unwrap();
        let (lo,hi) = cad_kernel::query::Located::new(&b,0.).face_box(0);
        assert!(m.pts.iter().all(|p| (0..3).all(|k| p[k] >= lo[k]-1e-12 && p[k] <= hi[k]+1e-12)),"the patch: {lo:?} {hi:?}");
    }
    let lobe = cubic(&[[4.,0.,0.],[6.,0.,1.],[5.,0.,2.],[4.,0.,3.]],&[]);
    let lobed = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![vec![ProfileEdge::Spline(lobe),line([4.,0.,3.],[4.,0.,0.])]]};
    for angle in [1.,TAU,3.*TAU] {
        let thread = screwed(&lobed,[0.;3],[0.,0.,1.],angle,4.*angle/TAU).unwrap();
        boxed(&thread,None);
        boxed(&thread.moved(&lean),None);
    }
    let tooth = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![poly(&[[4.,0.,0.],[5.2,0.,0.5],[4.05,0.,1.]])]};
    boxed(&tapered(&tooth,[0.;3],[0.,0.,1.],2.*TAU,8.,0.05).unwrap(),None);
    boxed(&canal([5.,0.,0.],1.,[0.;3],[0.,0.,1.],2.5*TAU,8.,"").unwrap().moved(&lean),None);
    boxed(&cone([1.,2.,3.],[0.2,0.3,1.],4.,1.,5.).unwrap(),None);
    boxed(&drafted(&disc([0.;3],[0.,0.,1.],3.),0.,4.,0.1).unwrap().moved(&lean),None);
}

#[test]
fn a_cut_along_a_traced_edge_is_boxed() {
    use cad_kernel::boolean::{boolean,Op};
    let lobe = cubic(&[[10.,0.,0.],[12.,8.,0.],[9.,13.,0.],[6.,14.,0.],[0.,10.,0.]],&[0.4]);
    let plate = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![line([0.,0.,0.],[10.,0.,0.]),ProfileEdge::Spline(lobe),line([0.,10.,0.],[0.,0.,0.])]]};
    let b = prism(&plate,0.,3.).unwrap();
    boxed(&b,None);
    // a ball through it meets the spline's extrusion in traced curves
    let r = boolean(&b,&ball([10.,8.,1.5],2.5),Op::Cut,1e-9).unwrap();
    r.check(1e-8).unwrap();
    assert!(r.edges().iter().any(|e| matches!(&e.curve,cad_kernel::topo::EdgeCurve::Curve(c) if c.kind() == "traced")));
    boxed(&r,None);
}

/// `b`'s proved box, held to its mesh and to being no smaller than its `bounds`.
fn proved(b: &cad_kernel::topo::Brep) -> [V;2] {
    let (lo,hi) = b.proved_bounds().expect("a proved box");
    let (l,h) = b.bounds();
    let m = cad_kernel::mesh::mesh(b,0.05,0.2).unwrap();
    for k in 0..3 {
        assert!(lo[k] <= l[k] && h[k] <= hi[k],"{lo:?} {hi:?} short of {l:?} {h:?}");
        for p in &m.pts { assert!(lo[k] <= p[k] && p[k] <= hi[k],"{p:?} outside {lo:?} {hi:?}"); }
    }
    [lo,hi]
}

/// **A box a verdict rests on is proved, or not given** (geomsolver #1888): no wider than the
/// tolerance on a whole ball, torus or cone; the whole surface's where a face is a piece of it; a
/// traced edge's by its proved enclosure, where `bounds` reads its sag; and none of what is no solid.
#[test]
fn a_proved_box_holds_the_solid_or_is_not_given() {
    use cad_kernel::boolean::{boolean,Op};
    use cad_kernel::build::{cone,sphere,torus};
    let near = |b: &cad_kernel::topo::Brep| {
        let ([lo,hi],(l,h)) = (proved(b),b.bounds());
        for k in 0..3 { assert!(l[k]-lo[k] < 1e-6 && hi[k]-h[k] < 1e-6,"{lo:?} {hi:?} against {l:?} {h:?}"); }
    };
    for (o,axis) in [([0.;3],XY),([1.,-2.,3.],[0.3,-0.4,0.8])] {
        near(&sphere(o,axis,2.5).unwrap());
        near(&torus(o,axis,4.,1.25).unwrap());
        near(&cone(o,axis,2.,0.5,3.).unwrap());
    }
    // half a ball is boxed as the ball: no reading of how far its face runs is taken for a proof
    let slab = prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&[[-9.,-9.,0.],[9.,-9.,0.],[9.,9.,0.],[-9.,9.,0.]])]},0.,9.).unwrap();
    let half = boolean(&ball([0.;3],2.),&slab,Op::Cut,1e-9).unwrap();
    let [_,hi] = proved(&half);
    assert!((hi[2]-2.).abs() < 1e-6,"{hi:?}");
    // two bores crossing meet in traced curves
    let across = seamed_cylinder(1.,-9.,9.,0.).moved(&Rigid::turn([0.;3],[1.,0.,0.],PI/2.));
    let crossed = boolean(&seamed_cylinder(3.,-5.,5.,0.),&across,Op::Cut,1e-9).unwrap();
    assert!(crossed.edges().iter().any(|e| matches!(&e.curve,cad_kernel::topo::EdgeCurve::Curve(c) if c.kind() == "traced")));
    proved(&crossed);
    // two bars crossing a ten-millionth apart in radius all but touch, and a trace there is measured
    let bar = |r: f64| seamed_cylinder(r,-5.,5.,0.);
    let near = boolean(&bar(3.),&bar(3.-1e-7).moved(&Rigid::turn([0.;3],[1.,0.,0.],PI/2.)),Op::Common,1e-9).unwrap();
    assert!(near.proved_bounds().is_none());
    // the least of it a traced edge's own: a ball's cap taken by a cylinder off its axis
    let cap = boolean(&ball([0.;3],3.),&seamed_cylinder(1.5,-9.,9.,0.).moved(&Rigid {t:[0.7,0.,0.],..Rigid::identity()}),Op::Common,1e-9).unwrap();
    assert!(cap.edges().iter().any(|e| matches!(&e.curve,cad_kernel::topo::EdgeCurve::Curve(c) if c.kind() == "traced")));
    proved(&cap);
    // and a boundary of nothing has no box
    assert!(cad_kernel::topo::Brep::editor().finish().proved_bounds().is_none());
}

/// A cylinder of radius `r` from `z0` to `z1` about z, its profile in the half-plane at angle `at`
/// from x: its seam, and its circles' vertices, stand there.
fn seamed_cylinder(r: f64,z0: f64,z1: f64,at: f64) -> cad_kernel::topo::Brep {
    let (c,s) = (at.cos(),at.sin());
    let p = |x: f64,z: f64| [x*c,x*s,z];
    let q = Profile {names:vec![],origin:[0.;3],normal:[-s,c,0.],loops:vec![poly(&[p(0.,z0),p(r,z0),p(r,z1),p(0.,z1)])]};
    revolve(&q,[0.;3],[0.,0.,1.],TAU).unwrap()
}

/// Two cylinders on one axis standing end to end, each seamed at its own angle, united: their
/// shared end circle is one curve that each solid's edges cut at different vertices, and the
/// Boolean cuts each edge at the other's vertices so the two become one.
#[test]
fn coaxial_cylinders_seamed_apart_unite_end_to_end() {
    use cad_kernel::boolean::{boolean,Op};
    let (a,b) = (seamed_cylinder(5.,0.,6.,0.),seamed_cylinder(5.,-3.,0.,0.7));
    let u = boolean(&a,&b,Op::Union,1e-9).unwrap();
    u.check(1e-8).unwrap();
    close(volume(&u),PI*25.*9.);
    // a narrower one on the wider one's end, seamed apart too: the circles differ, the planes agree
    let c = seamed_cylinder(3.,-3.,0.,2.1);
    let v = boolean(&a,&c,Op::Union,1e-9).unwrap();
    v.check(1e-8).unwrap();
    close(volume(&v),PI*25.*6.+PI*9.*3.);
}

/// A cone turned from a profile whose apex is on the axis only to rounding (across it, here) is
/// placed at its apex with radius zero, never the negative a file's reader refuses.
#[test]
fn a_cone_turned_from_an_apex_on_its_axis_has_radius_zero_there() {
    use cad_kernel::geom::Surface;
    // walked either way round and turned either way, the cone is placed at either end of its line
    for pts in [[[-1e-11,0.,3.],[2.,0.,0.],[0.,0.,0.]],[[0.,0.,0.],[2.,0.,0.],[-1e-11,0.,3.]]] {
        for axis in [[0.,0.,1.],[0.,0.,-1.]] {
            let q = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:vec![poly(&pts)]};
            let b = revolve(&q,[0.;3],axis,TAU).unwrap();
            let radii: Vec<f64> = b.faces().iter().filter_map(|f| match f.surface { Surface::Cone(_,r,_) => Some(r),_ => None }).collect();
            assert!(!radii.is_empty() && radii.iter().all(|&r| r >= 0.),"{radii:?}");
        }
    }
}

/// A narrow parabolic strip with skew parameter lines. A facet almost
/// edge-on to the sheet can hide a chord more than ten bars off it.
#[test]
fn a_skew_sheet_holds_its_chords_to_the_sag() {
    let bar = 0.001;
    let strip = |u: f64,v: f64| [u+v,0.001*v,(u+v)*(u+v)];
    let (net,_) = cad_kernel::nurbs::fit_net(&strip,2,2,2,2,1e-10).unwrap();
    let face = cad_kernel::build::sheet(net).unwrap();
    let m = cad_kernel::mesh::mesh(&face,bar,0.1).unwrap();
    assert!(!m.tris.is_empty() && m.sag <= bar);
    for t in &m.tris {
        for k in 0..3 {
            let (a,b) = (m.pts[t[k] as usize],m.pts[t[(k+1)%3] as usize]);
            // For z = x² the chord is parallel to the tangent plane at
            // its middle x. Measure the gap along the exact unit normal.
            let x = 0.5*(a[0]+b[0]);
            let gap = (0.5*(a[2]+b[2])-x*x).abs()/(1.+4.*x*x).sqrt();
            assert!(gap <= bar,"chord {a:?} to {b:?} misses by {gap}");
        }
    }
}

/// A face thinner than its edges' chords sag — a circle's arc, cut by a coarse bar and turn into
/// two chords whose middles sag 0.35 inside it, and a corner of the other side 0.2 inside it there —
/// has sampled loops that cross: the mesher splits the stretches that cross until its loops close a
/// triangulation, as a display mesh of the drill's end face needed.
#[test]
fn a_face_thinner_than_its_chords_sag_still_meshes() {
    let r: f64 = 5.;
    let at = |a: f64,d: f64| [d*a.cos(),d*a.sin(),0.];
    let (p1,p2,corner) = (at(-0.3,r),at(1.2,r),at(0.075,4.8));
    let p = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![
        arc([0.;3],r,XY,[1.,0.,0.],Some([-0.3,1.2])),line(p2,corner),line(corner,p1),
    ]]};
    let b = prism(&p,0.,1.).unwrap();
    b.check(1e-9).unwrap();
    let m = cad_kernel::mesh::mesh(&b,0.5,0.8).unwrap();
    assert!(m.tris.len() > 4);
}

/// A face thinner than its edges' chords sag whose sampled loop does not cross but folds onto
/// itself: a circle's segment 28 µm deep — where a boss's end cap pokes out of a cylinder about
/// another axis, a frame's housing at its dropout (#904 A9) — its arc one chord at a display's bar,
/// the very chord its line is. The two sides lie on one another and close no triangulation; the
/// mesher splits sides that touch, as sides that cross, until its loops bound an area.
#[test]
fn a_segment_thinner_than_its_arcs_chord_sags_still_meshes() {
    let (r,depth): (f64,f64) = (24.,0.028);
    let half = (1.-depth/r).acos();
    // the segment's area, its depth of one: the mesh's volume no more, and no less than the
    // triangle its arc's middle and its line's ends make
    let area = r*r*(2.*half-(2.*half).sin())/2.;
    // in a leaning plane off the origin, turned every way about its centre: the line's parameters
    // and the arc's chord's round apart either way, a hair, where the triangulation's corners make
    // them one (the bicycle's cap, its segment a quarter turn along)
    let c = [-421.21656051571483,-40.,53.66083310852717];
    let n = [-0.9866618416234001,0.,0.16278332311487143];
    let (x,y) = ([0.,1.,0.],[-0.16278332311487143,0.,-0.9866618416234001]);
    let along = |a: f64| [0,1,2].map(|i| a.cos()*x[i]+a.sin()*y[i]);
    for k in 0..24 {
        let turn = PI/2.+TAU*k as f64/24.;
        let at = |a: f64| [0,1,2].map(|i| c[i]+r*along(turn+a)[i]);
        let p = Profile {names:vec![],origin:c,normal:n,loops:vec![vec![
            arc(c,r,n,along(turn),Some([-half,half])),line(at(half),at(-half)),
        ]]};
        let b = prism(&p,0.,1.).unwrap();
        b.check(1e-9).unwrap();
        for (bar,angular) in [(0.05,0.2),(0.5,0.8),(1e-3,0.01)] {
            let m = cad_kernel::mesh::mesh(&b,bar,angular)
                .unwrap_or_else(|e| panic!("turned {turn}, at bar {bar}: {e}"));
            assert_eq!(m.turned,0,"turned {turn}, at bar {bar}");
            let v = mesh_volume(&m);
            assert!(v > 0.7*area && v <= area*(1.+1e-6),"turned {turn}, at bar {bar}: {v} against {area}");
        }
    }
}

#[test]
fn curves_cross_in_closed_form() {
    use cad_kernel::geom::Curve;
    use cad_kernel::query::curve_curve;
    let near = |got: Vec<(f64,V)>,want: &[(f64,V)]| {
        assert_eq!(got.len(),want.len(),"{got:?} against {want:?}");
        for ((t,p),(u,q)) in got.iter().zip(want) {
            assert!((t-u).abs() < 1e-12 && (0..3).all(|k| (p[k]-q[k]).abs() < 1e-12),"{got:?} against {want:?}");
        }
    };
    let x = Curve::Line {p:[0.,0.,0.],d:[1.,0.,0.]};
    near(curve_curve(&x,[0.,10.],&Curve::Line {p:[5.,-5.,0.],d:[0.,1.,0.]},[0.,10.],1e-9).unwrap(),&[(5.,[5.,0.,0.])]);
    // skew, and crossing beyond the other's stretch
    near(curve_curve(&x,[0.,10.],&Curve::Line {p:[5.,-5.,1.],d:[0.,1.,0.]},[0.,10.],1e-9).unwrap(),&[]);
    near(curve_curve(&x,[0.,10.],&Curve::Line {p:[5.,1.,0.],d:[0.,1.,0.]},[0.,10.],1e-9).unwrap(),&[]);
    let circle = Curve::Circle(Frame::new([0.;3],XY,[1.,0.,0.]),2.);
    // a line through the circle's plane, and one in it
    near(curve_curve(&Curve::Line {p:[2.,0.,-5.],d:XY},[0.,10.],&circle,[0.,TAU],1e-9).unwrap(),&[(5.,[2.,0.,0.])]);
    let s3 = 3f64.sqrt();
    near(curve_curve(&Curve::Line {p:[-5.,1.,0.],d:[1.,0.,0.]},[0.,10.],&circle,[0.,TAU],1e-9).unwrap(),
        &[(5.-s3,[-s3,1.,0.]),(5.+s3,[s3,1.,0.])]);
    // two circles in one plane, and in planes square to one another; a half circle has one of two
    let beside = Curve::Circle(Frame::new([2.,0.,0.],XY,[1.,0.,0.]),2.);
    let got = curve_curve(&circle,[0.,TAU],&beside,[0.,TAU],1e-9).unwrap();
    let mut pts: Vec<V> = got.iter().map(|g| g.1).collect();
    pts.sort_by(|a,b| a[1].total_cmp(&b[1]));
    assert!((pts[0][0]-1.).abs() < 1e-12 && (pts[0][1]+s3).abs() < 1e-12 && (pts[1][1]-s3).abs() < 1e-12,"{got:?}");
    let upright = Curve::Circle(Frame::new([0.;3],[1.,0.,0.],[0.,1.,0.]),2.);
    assert_eq!(curve_curve(&circle,[0.,TAU],&upright,[0.,TAU],1e-9).unwrap().len(),2);
    near(curve_curve(&circle,[0.,PI],&upright,[0.,TAU],1e-9).unwrap(),&[(PI/2.,[0.,2.,0.])]);
    // a tangency is one touch, where it is: not two crossings the square root of a rounding apart
    // either side of it (a fillet's ball touching the circle it rolls on)
    near(curve_curve(&circle,[0.,TAU],&Curve::Circle(Frame::new([3.,0.,0.],XY,[1.,0.,0.]),1.),[0.,TAU],1e-9).unwrap(),
        &[(0.,[2.,0.,0.])]);
    let r = 6.0f64;
    let tilt = Curve::Circle(Frame::new([0.;3],XY,[1.,0.,0.]),r);
    let touching = Curve::Circle(Frame::new([r+2.,1e-12,0.],XY,[1.,0.,0.]),2.);
    let got = curve_curve(&tilt,[-1.,1.],&touching,[0.,TAU],1e-9).unwrap();
    assert!(got.len() == 1 && (got[0].1[0]-r).abs() < 1e-9 && got[0].1[1].abs() < 1e-9,"{got:?}");
    // no closed form for any other curve
    assert!(curve_curve(&Curve::Ellipse(Frame::new([0.;3],XY,[1.,0.,0.]),2.,1.),[0.,TAU],&x,[0.,10.],1e-9).is_none());
}

#[test]
fn a_point_on_a_seam_is_in_its_face() {
    use cad_kernel::query::{Located,Place};
    let b = rod([0.;3],2.,[0.,4.]);
    let located = Located::new(&b,1e-9);
    let wall = b.faces().iter().position(|f| f.surface.kind() == "cylinder").unwrap();
    // the seam runs up the wall at its first parameter, here +x: no boundary of the face
    assert_eq!(located.face_place(wall,[2.,0.,2.]),Place::In);
    assert_eq!(located.face_place(wall,[0.,2.,2.]),Place::In);
    assert_eq!(located.face_place(wall,[2.,0.,4.]),Place::On);
}

/// A fillet's section in the meridian of the line along z: the corner at radius 8, the ball of
/// radius 3 touching the plane `z = 0` and the cylinder of radius 8.
fn wedge_section(origin: V) -> Profile {
    let at = |p: V| [p[0]+origin[0],p[1]+origin[1],p[2]+origin[2]];
    let (e,tp,tw,c) = (at([8.,0.,0.]),at([11.,0.,0.]),at([8.,0.,3.]),at([11.,0.,3.]));
    // seen from +y an angle turns x toward −z: the plane's touch at π/2, the wall's at π
    Profile {names:vec![],origin:e,normal:XZ,loops:vec![vec![line(e,tp),arc(c,3.,XZ,[1.,0.,0.],Some([PI/2.,PI])),line(tw,e)]]}
}

#[test]
fn a_section_with_cusps_meshes_at_every_bar() {
    // a line meeting an arc tangent to it is a cusp, where a thin face's boundary runs past the
    // corners of the triangle the mesh starts in
    let b = prism(&wedge_section([0.;3]),0.,40.).unwrap();
    b.check(1e-9).unwrap();
    close(volume(&b),(1.-PI/4.)*9.*40.);
    for k in 0..12 {
        let bar = 1e-1/2f64.powi(k);
        cad_kernel::mesh::mesh(&b,bar,TAU/64.).unwrap_or_else(|e| panic!("at bar {bar}: {e}"));
    }
}

#[test]
fn a_ring_on_a_coincident_wall_joins_it() {
    use cad_kernel::boolean::Op;
    use cad_kernel::boolean::combined;
    // a rod standing on a block, and the ring a ball rolled round its foot fills: one side of the
    // ring lies on the rod's wall and is seamed elsewhere, its contact circle crossing the rod's seam
    let ring = revolve(&wedge_section([0.;3]),[0.;3],XY,TAU).unwrap();
    ring.check(1e-9).unwrap();
    let foot = combined(&block([-30.,-30.,-10.],[30.,30.,0.]),&rod([0.;3],8.,[0.,20.]),Op::Union,0.).unwrap();
    let whole = combined(&foot,&ring,Op::Union,0.).unwrap();
    let moment = 9.*(8.+1.5)-PI*9./4.*(8.+3.-4.*3./(3.*PI));
    close(volume(&ring),TAU*moment);
    close(volume(&whole),36000.+PI*64.*20.+TAU*moment);
}

#[test]
fn a_surface_offset_moves_its_signed_distance_by_the_offset() {
    use cad_kernel::geom::{Curve,Offset,Surface};
    let f = Frame::new([1.,-2.,0.5],[0.3,0.4,1.],[1.,0.,0.]);
    let surfaces = [Surface::Plane(f),Surface::Cylinder(f,4.),Surface::Cone(f,3.,0.4),Surface::Sphere(f,5.),
        Surface::Torus(f,6.,2.)];
    let points = [[0.,0.,0.],[3.,1.,-2.],[-4.,6.,3.],[7.,-1.,4.]];
    for s in &surfaces {
        for d in [-1.5,0.25,2.] {
            let o = s.offset(d,1e-9).and_then(Offset::surface).unwrap_or_else(|| panic!("a {} offset by {d}",s.kind()));
            for p in points { close(o.implicit(p),s.implicit(p)-d); }
        }
    }
    // offset inward by its radius a surface closes onto what it is drawn about: a cylinder its
    // axis, a sphere its centre, a torus's tube the circle at its middle; past that, nothing
    let Some(Offset::Curve(Curve::Line {p,d})) = Surface::Cylinder(f,4.).offset(-4.,1e-9) else { panic!("an axis") };
    assert!(p == f.o && d == f.z);
    assert!(matches!(Surface::Sphere(f,5.).offset(-5.+1e-12,1e-9),Some(Offset::Point(c)) if c == f.o));
    assert!(matches!(Surface::Torus(f,6.,2.).offset(-2.,1e-9),Some(Offset::Curve(Curve::Circle(g,big))) if g == f && big == 6.));
    assert!(Surface::Cylinder(f,4.).offset(-4.1,1e-9).is_none());
    assert!(Surface::Torus(f,6.,2.).offset(-3.,1e-9).is_none());
    // a cone shrunk past its apex is the same sheet placed at its own apex, its radius nothing there
    let cone = Surface::Cone(f,3.,0.4);
    let Some(Offset::Surface(o @ Surface::Cone(_,0.,_))) = cone.offset(-5.,1e-9) else { panic!("a cone of its own apex") };
    for p in points { close(o.implicit(p),cone.implicit(p)+5.); }
}

/// The main pipe of a tee, radius 10 along x with its seam along +z, and its branch, radius 6
/// along z; and the upper loop where they meet.
fn tee_loop() -> (cad_kernel::geom::Surface,cad_kernel::geom::Curve) {
    use cad_kernel::geom::Surface;
    use cad_kernel::ssi::trace;
    let main = Surface::Cylinder(Frame::new([0.;3],[1.,0.,0.],[0.,0.,1.]),10.);
    let stem = Surface::Cylinder(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),6.);
    let seed = [0.,6.,8.];
    let mut loops = trace(&main,&stem,&[seed],[-20.;3],[20.;3],1e-9).unwrap();
    loops.sort_by(|a,b| a.point(a.inverse(seed)).iter().zip(seed).map(|(x,y)| (x-y).abs()).sum::<f64>()
        .total_cmp(&b.point(b.inverse(seed)).iter().zip(seed).map(|(x,y)| (x-y).abs()).sum::<f64>()));
    (main,loops.swap_remove(0))
}

#[test]
fn a_traced_edge_lying_in_a_cylinder_crosses_its_seam() {
    use cad_kernel::geom::Curve;
    use cad_kernel::query::crossings_in;
    let (main,crotch) = tee_loop();
    let period = crotch.period().expect("a closed loop");
    // the main pipe's seam, where the loop crosses it at x = ±6
    let seam = Curve::Line {p:[0.,0.,10.],d:[1.,0.,0.]};
    let mut found = crossings_in(&main,&crotch,[0.,period],&seam,[-30.,30.],1e-9).expect("proved").expect("a line carries its crossings");
    found.sort_by(|a,b| a.1[0].total_cmp(&b.1[0]));
    assert_eq!(found.len(),2,"{found:?}");
    for ((_,q),x) in found.iter().zip([-6.,6.]) {
        for (k,want) in [x,0.,10.].into_iter().enumerate() { assert!((q[k]-want).abs() <= 1e-7,"{q:?}"); }
    }
    // and read from the line's side, the same two
    assert_eq!(crossings_in(&main,&seam,[-30.,30.],&crotch,[0.,period],1e-9).unwrap().unwrap().len(),2);
}

/// A rolled fillet's canal touches each operand along a whole contact edge: the union traces the
/// canal against the pipes away from that contact, where their gradients are parallel, and reads
/// the pair as meeting only there.
#[test]
fn a_canal_touching_its_operands_along_an_edge_is_unioned_with_them() {
    use cad_kernel::boolean::{boolean,Op};
    let main = prism(&Profile {names:vec![],origin:[0.;3],normal:[1.,0.,0.],
        loops:vec![vec![arc([0.,0.,0.],10.,[1.,0.,0.],[0.,0.,1.],None)]]},-30.,30.).unwrap();
    let tee = boolean(&main,&rod([0.,0.,0.],6.,[0.,25.]),Op::Union,1e-9).unwrap();
    let rolled = cad_kernel::fillet::roll(&tee,[6.,0.,10.],2.,1e-9).unwrap();
    assert!(rolled.concave);
    rolled.piece.check(1e-6).unwrap();
    let whole = boolean(&tee,&rolled.piece,Op::Union,1e-9).unwrap();
    whole.check(1e-6).unwrap();
    let (got,want) = (volume(&whole),volume(&tee)+volume(&rolled.piece));
    assert!((got-want).abs() <= 1e-9*want,"{got} against {want}");
    // the pipes' faces it rounds are kept, cut back to the contacts: nothing is left of the edge
    assert!(whole.faces().len() > tee.faces().len());
}

/// **A rod grooved by a ball's helix is measured along its traced meetings in milliseconds** (#798,
/// brep-bench's swept/ball-thread-groove): a rod of radius 5 and height 20 cut by the canal of a
/// ball of radius 1 whose centre runs six turns of the helix of radius 5 rising 4 a turn, from
/// z = −2. The canal meets each end disc in a traced curve of a thousand stretches, inverted onto
/// the disc and the canal; read a stretch at a time, three projections onto the pipe at each of ten
/// nodes of each, its volume took 13 s and its faces' areas 26. Read across planes over spans of
/// its points (`props`'s `along_trace`), each node one crossing and its rate read there, it is
/// exact as the trace is: the volume is the same wherever the solid stands (read by the stretches'
/// central differences it moved by 2e-10 of itself), and the two end discs, one the other's image
/// under the half turn about the x axis through z = 10 that keeps the helix, have one area.
#[test]
fn a_rod_grooved_by_a_balls_helix_is_measured_along_its_traced_meetings() {
    use cad_kernel::affine::Affine;
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::{canal,disc};
    use cad_kernel::geom::Curve;
    use cad_kernel::props::area;
    use cad_kernel::topo::EdgeCurve;
    let up = [0.,0.,1.];
    let rod = prism(&disc([0.;3],up,5.),0.,20.).unwrap();
    let swept = canal([5.,0.,-2.],1.,[0.;3],up,6.*TAU,24.,"groove").unwrap();
    let cut = combined(&rod,&swept,Op::Cut,0.).unwrap();
    cut.check(1e-6).unwrap();
    let traced = cut.edges().iter().filter(|e| matches!(&e.curve,EdgeCurve::Curve(Curve::Traced(_)))).count();
    assert_eq!((cut.faces().len(),traced),(10,2));
    let started = std::time::Instant::now();
    let v = volume(&cut);
    let areas: Vec<f64> = cut.faces().iter().map(|f| area(&cut,f)).collect();
    let took = started.elapsed();
    assert!(took.as_secs_f64() < 5.,"measured in {took:?}");
    // (0.3.0 read 1343.0088854196 and 0.4.0 1343.0088857561, by B-spline meetings and stretches)
    assert!((v-1343.0088855).abs() < 1e-6,"{v}");
    for shift in [[30.,-20.,10.],[-7.,3.,-40.]] {
        let moved = cut.mapped(&Affine::new([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],shift).unwrap());
        let w = volume(&moved);
        assert!((w-v).abs() <= 1e-11*v,"{w} moved by {shift:?}, against {v} ({:e})",(w-v)/v);
    }
    // the end discs: planar, each holding one traced meeting
    let ends: Vec<f64> = cut.faces().iter().zip(&areas).filter(|(f,_)| f.surface.kind() == "plane"
        && f.loops.iter().flatten().any(|c| matches!(&cut.edges()[c.edge.index()].curve,EdgeCurve::Curve(Curve::Traced(_)))))
        .map(|(_,&a)| a).collect();
    assert_eq!(ends.len(),2);
    assert!((ends[0]-ends[1]).abs() <= 1e-11*ends[0],"{ends:?}");
    eprintln!("volume {v:.10}, area {:.10}, ends {ends:?} ({:e}), in {took:?}",areas.iter().sum::<f64>(),ends[0]-ends[1]);
}

/// **A cylinder's rim rounded into a dome** (brep-bench's fillet/cylinder-rim-to-dome): a ball as
/// wide as the cylinder has its centre on the axis, the cylinder offset by its radius being the
/// axis itself, so the top shrinks to a point and the round is a hemisphere. The piece is that
/// hemisphere over the circle where it touches the side, a strip of the side and the whole top;
/// cut, the solid is the cylinder to half its height under the dome — `π5²·5 + (2/3)π5³` and
/// `π5² + 2π·5·5 + 2π5²` — of three faces, its top the dome's pole. Its top tilted off square,
/// the ball still stands on the axis and the dome touches the top at a point off its pole. Upside
/// down, the same ball fills a bore's floor (a concave rim) into a hemisphere; a cylinder shorter
/// than the ball's radius cannot hold it.
#[test]
fn a_cylinders_rim_rounded_to_its_own_radius_is_a_dome() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::disc;
    use cad_kernel::fillet::roll;
    // as the bench builds it: the disc swept up, the rim picked by a point on it
    let mut section = disc([0.;3],[0.,0.,1.],5.);
    section.names = vec![vec!["side".into()]];
    let cylinder = prism(&section,0.,10.).unwrap();
    let round = roll(&cylinder,[0.,5.,10.],5.,1e-9*cylinder.size()).unwrap();
    assert!(!round.concave);
    round.piece.check(1e-9).unwrap();
    close(volume(&round.piece),PI*25.*5.-2./3.*PI*125.);
    let domed = combined(&cylinder,&round.piece,Op::Cut,0.).unwrap();
    domed.check(1e-9).unwrap();
    close(volume(&domed),625.*PI/3.);
    close(total_area(&domed),125.*PI);
    assert_eq!(face_kinds(&domed),["cylinder","plane","sphere"]);
    // a bore 5 in radius and 8 deep into a block, its floor's rim filled to the bore's radius
    let bored = combined(&block([-10.,-10.,0.],[10.,10.,12.]),&rod([0.;3],5.,[4.,12.]),Op::Cut,0.).unwrap();
    let fill = roll(&bored,[5.,0.,4.],5.,1e-9*bored.size()).unwrap();
    assert!(fill.concave);
    let filled = combined(&bored,&fill.piece,Op::Union,0.).unwrap();
    filled.check(1e-9).unwrap();
    close(volume(&filled),20.*20.*12.-PI*25.*3.-2./3.*PI*125.);
    // a top tilted 20° off square: the ball's centre is on the axis 5 under the top along its
    // normal, `z = 10 − 5 / cos 20°`; the dome touches the tilted top at one point off its pole,
    // the whole top cut away, and the cylinder stands to the dome's circle under it
    let tilt = 20f64.to_radians();
    let above = block([-20.,-20.,10.],[20.,20.,40.]).moved(&Rigid::turn([0.,0.,10.],[0.,1.,0.],tilt));
    let slanted = combined(&prism(&disc([0.;3],[0.,0.,1.],5.),0.,14.).unwrap(),&above,Op::Cut,0.).unwrap();
    let round = roll(&slanted,[0.,5.,10.],5.,1e-9*slanted.size()).unwrap();
    let domed = combined(&slanted,&round.piece,Op::Cut,0.).unwrap();
    domed.check(1e-9).unwrap();
    let z = 10.-5./tilt.cos();
    close(volume(&domed),PI*25.*z+2./3.*PI*125.);
    close(total_area(&domed),PI*25.+TAU*5.*z+TAU*25.);
    assert_eq!(domed.faces().len(),3);
    // the ball reaches past a cylinder 4 high
    let short = prism(&disc([0.;3],[0.,0.,1.],5.),0.,4.).unwrap();
    let why = roll(&short,[0.,5.,4.],5.,1e-9*short.size()).unwrap_err();
    assert!(why.msg.contains("larger than"),"{why}");
}

/// `b` with the edges through `ats` rounded to `r` in turn by `fillet::roll`: each piece cut off a
/// convex edge, filled in at a concave one.
fn rounded(b: &cad_kernel::topo::Brep,ats: &[V],r: f64) -> Result<cad_kernel::topo::Brep,String> {
    use cad_kernel::boolean::{combined,Op};
    ats.iter().try_fold(b.clone(),|b,&at| {
        let round = cad_kernel::fillet::roll(&b,at,r,cad_kernel::geom::tolerance(b.size()))?;
        round.piece.check(1e-8)?;
        combined(&b,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).map_err(|e| e.to_string())
    })
}

/// A round refused as larger than its face can hold.
fn too_large(round: Result<cad_kernel::topo::Brep,String>) {
    let why = round.unwrap_err();
    assert!(why.contains("larger than"),"{why}");
}

/// A box to `hi` whose face's two edges through `ats`, along x, are rounded to `r`: its section
/// in y and z the rectangle less two square runs, `L (WH − 2(1 − π/4)r²)`, and its area two of
/// those and its length times the section's perimeter, `24 − 4r + πr` on a face 2 tall.
fn both_edges_rounded(hi: V,ats: [V;2],r: f64) -> cad_kernel::topo::Brep {
    use crate::common::{close,rounds::square_run};
    let b = rounded(&named_box(hi),&ats,r).unwrap();
    b.check(1e-8).unwrap();
    let [l,w,h] = hi;
    let section = w*h-2.*square_run(r);
    close(volume(&b),l*section);
    close(total_area(&b),2.*section+l*(2.*(w+h)-4.*r+PI*r));
    b
}

/// **Rounds that take the whole of a face** (brep-bench's fillet/slab-half-round): a ball whose
/// contact lands on another edge of the face it rolls on reaches the face's far boundary, and its
/// strip is all of the face to that edge. A slab's top rounded 2 from both long edges, half its
/// width, goes: the two rounds tangent along its middle, a half-cylinder, `160 + 20π` and
/// `152 + 24π`. Wider than half the top, the second ball reaches inside the first round's contact
/// and is refused as larger than the face can hold.
#[test]
fn a_slabs_top_rounded_from_both_edges_to_half_its_width_is_a_half_cylinder() {
    let both = both_edges_rounded([10.,4.,6.],[[5.,0.,6.],[5.,4.,6.]],2.);
    assert_eq!(face_kinds(&both),["cylinder","cylinder","plane","plane","plane","plane","plane"]);
    too_large(rounded(&named_box([10.,4.,6.]),&[[5.,0.,6.],[5.,4.,6.]],2.1));
}

/// **A round as wide as both faces beside it** (brep-bench's fillet/l-block-inside-consumed): an
/// L's inside edge filled 7, the ball touching both faces at their far edges, takes both: a quarter
/// cylinder meeting the faces past them square, `10 (100 − 49π/4)` and `460 + 21π/2`. A ball of
/// 7.5 would touch past them, and is refused by the face it overflows: where that face ends, 7
/// off the other, against the ball's touch 7.5 off it (#994).
#[test]
fn an_l_blocks_inside_edge_filled_as_wide_as_its_faces_takes_both() {
    use crate::common::close;
    let names = ["bottom","end","floor","wall","top","back"].map(String::from).to_vec();
    let l = Profile {names:vec![names],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,0.,3.],[3.,0.,3.],[3.,0.,10.],[0.,0.,10.]])]};
    let l = prism(&l,-10.,0.).unwrap();
    let filled = rounded(&l,&[[3.,5.,3.]],7.).unwrap();
    filled.check(1e-8).unwrap();
    close(volume(&filled),10.*(100.-49.*PI/4.));
    close(total_area(&filled),460.+21.*PI/2.);
    assert!(filled.faces().iter().all(|f| f.name != "floor" && f.name != "wall"),"the faces it fills are gone");
    // (said by the face too short for it, where it ends, and how far off the ball touches it, #994)
    let why = rounded(&l,&[[3.,5.,3.]],7.5).unwrap_err();
    assert!(why.contains("of radius 7.5, is larger than `floor` can hold: `floor` ends at its edge with `end` 7 off `wall`")
        || why.contains("of radius 7.5, is larger than `wall` can hold: `wall` ends at its edge with `top` 7 off `floor`"),"{why}");
    assert!(why.contains("short of where the ball touches it, 7.5 off"),"{why}");
}

/// **A hole's rims rounded to meet at its waist** (brep-bench's fillet/hole-waist): a plate 2 thick
/// bored 3 in radius, both rims rounded 1, half its thickness. The second ball's contact lands on
/// the first's, the hole's wall goes, and its surface is the inner half of a torus:
/// `800 − π (100/3 − 4π)` and `960 − 36π + 8π²`.
#[test]
fn a_holes_rims_rounded_to_half_the_plates_thickness_meet_at_its_waist() {
    use crate::common::close;
    use cad_kernel::boolean::{combined,Op};
    let plate = combined(&block([-10.,-10.,0.],[10.,10.,2.]),&rod([0.;3],3.,[-1.,3.]),Op::Cut,0.).unwrap();
    let waisted = rounded(&plate,&[[0.,3.,2.],[0.,3.,0.]],1.).unwrap();
    waisted.check(1e-8).unwrap();
    close(volume(&waisted),800.-PI*(100./3.-4.*PI));
    close(total_area(&waisted),960.-36.*PI+8.*PI*PI);
    assert!(waisted.faces().iter().all(|f| f.surface.kind() != "cylinder"),"the hole's wall is gone");
    assert_eq!(face_kinds(&waisted).iter().filter(|&&k| k == "torus").count(),2,"each rim's round turned, exact");
}

/// **A boss whose root and rim rounds meet** (brep-bench's fillet/boss-s-curve): a boss 5 in radius
/// and 4 tall on a plate, its rim (convex) and its root (concave) both rounded 2, so its side goes
/// and its profile is an S. Each round is between a plane and a cylinder about one axis, so its
/// section is turned about it, a torus face — not a canal fitted round the circle, which left two
/// nets of hundreds of poles to cut, join and measure — `6400 + 100π + (8π/3)(10 − 3π)` and
/// `3840 − 40π + 20π²`.
#[test]
fn a_bosss_rim_and_root_rounded_to_meet_are_two_tori() {
    use crate::common::close;
    use cad_kernel::boolean::{combined,Op};
    let plate = block([-20.,-20.,0.],[20.,20.,4.]);
    let part = combined(&plate,&rod([0.;3],5.,[4.,8.]),Op::Union,0.).unwrap();
    let round = cad_kernel::fillet::roll(&part,[0.,5.,8.],2.,cad_kernel::geom::tolerance(part.size())).unwrap();
    close(round.reach,2.*2f64.sqrt());
    let s = round.spine.point(0.3);
    close(s[0].hypot(s[1]),3.);
    close(s[2],6.);
    let boss = rounded(&part,&[[0.,5.,8.],[0.,5.,4.]],2.).unwrap();
    boss.check(1e-8).unwrap();
    close(volume(&boss),6400.+100.*PI+8.*PI/3.*(10.-3.*PI));
    close(total_area(&boss),3840.-40.*PI+20.*PI*PI);
    assert_eq!(face_kinds(&boss),["plane","plane","plane","plane","plane","plane","plane","torus","torus"]);
}

/// **A sliver left between two rounds** (brep-bench's fillet/sliver-strip): a plate's face 2 tall
/// rounded 0.9999 from both edges keeps a strip 0.0002 tall between them, the second ball's band
/// read against its contact's own height and not past it. Rounds of 1.0001 overlap, and the second
/// is refused.
#[test]
fn a_face_rounded_from_both_edges_short_of_its_middle_keeps_a_sliver() {
    let ats = [[10.,10.,0.],[10.,10.,2.]];
    let strip = both_edges_rounded([20.,10.,2.],ats,0.9999);
    assert_eq!(face_kinds(&strip).iter().filter(|&&k| k == "plane").count(),6,"the strip is kept");
    too_large(rounded(&named_box([20.,10.,2.]),&ats,1.0001));
}

/// **A cylinder's rim chamfered to a point** (brep-bench's chamfer/cylinder-rim-to-point): legs of
/// 5 on a cylinder of radius 5, its own radius. The leg across the top is where the top meets the
/// side offset by 5 — the axis, not a surface — so the top shrinks to the point (0, 0, 10) and every
/// section of the flat ends there (`fillet::Leg::At`). Between a plane square to a cylinder's axis
/// the flat is the section's triangle turned, exact: a cone of half-angle 45° with its apex on the
/// axis. Cut, the solid is the cylinder to half its height under that cone — `500π/3` and
/// `75π + 25√2π` — of three faces, the top gone into the apex.
#[test]
fn a_cylinders_rim_chamfered_to_its_own_radius_is_a_cone() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::disc;
    use cad_kernel::fillet::flat_along;
    // as the bench builds it: the disc swept up, the rim picked by a point on it
    let mut section = disc([0.;3],[0.,0.,1.],5.);
    section.names = vec![vec!["side".into()]];
    let cylinder = prism(&section,0.,10.).unwrap();
    let tol = cad_kernel::geom::tolerance(cylinder.size());
    let piece = flat_along(&cylinder,[0.,5.,10.],[5.,5.],None,tol).unwrap();
    piece.check(1e-9).unwrap();
    close(volume(&piece),PI*25.*5.-PI*25.*5./3.);
    let pointed = combined(&cylinder,&piece,Op::Cut,0.).unwrap();
    pointed.check(1e-9).unwrap();
    close(volume(&pointed),500.*PI/3.);
    close(total_area(&pointed),75.*PI+25.*2f64.sqrt()*PI);
    assert_eq!(face_kinds(&pointed),["cone","cylinder","plane"]);
    // the legs unequal, 5 across the top and 2 down the side: the top still shrinks to its centre,
    // the cone steeper, `π5²·8 + π5²·2/3`
    let piece = flat_along(&cylinder,[0.,5.,10.],[5.,2.],Some([0.,0.,10.]),tol).unwrap();
    let steep = combined(&cylinder,&piece,Op::Cut,0.).unwrap();
    steep.check(1e-9).unwrap();
    close(volume(&steep),PI*25.*8.+PI*25.*2./3.);
    // a bore 5 in radius and 8 deep into a block, its floor's rim filled the same: a drill's point,
    // the cone of the bore's radius standing 5 on its floor filled in under it
    let bored = combined(&block([-10.,-10.,0.],[10.,10.,12.]),&rod([0.;3],5.,[4.,12.]),Op::Cut,0.).unwrap();
    let tol = cad_kernel::geom::tolerance(bored.size());
    let fill = flat_along(&bored,[5.,0.,4.],[5.,5.],None,tol).unwrap();
    let drilled = combined(&bored,&fill,Op::Union,0.).unwrap();
    drilled.check(1e-9).unwrap();
    close(volume(&drilled),20.*20.*12.-PI*25.*8.+PI*25.*5.*2./3.);
}

/// The top tilted 20° off square (a plane through (0, 0, 10) about the y axis), its rim an ellipse
/// chamfered 5 on both faces: the leg across the top still shrinks it to where the axis crosses
/// it, but no cone of revolution holds the flat — the points whose distance `ρ` from the axis is
/// their distance `d` below the top — so it is fitted as a net whose column on the top stands
/// still at that point, a degenerate edge as a sphere's pole is, the whole top the flat's. The
/// solid under it is `∫(10 − (ρ + x sin α) / cos α) dA` over the disc, `250π (1 − 1 / (3 cos α))`.
/// A top holding another edge inside the loop (a bore down its middle) is refused, the flat
/// taking it; and a stretch of a rim closing to a point is not cut off yet.
#[test]
fn a_tilted_rim_chamfered_to_its_cylinders_radius_closes_onto_the_axis() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::disc;
    use cad_kernel::fillet::flat_along;
    let tilt = 20f64.to_radians();
    let above = block([-20.,-20.,10.],[20.,20.,40.]).moved(&Rigid::turn([0.,0.,10.],[0.,1.,0.],tilt));
    let slanted = combined(&prism(&disc([0.;3],[0.,0.,1.],5.),0.,14.).unwrap(),&above,Op::Cut,0.).unwrap();
    let tol = cad_kernel::geom::tolerance(slanted.size());
    let piece = flat_along(&slanted,[0.,5.,10.],[5.,5.],None,tol).unwrap();
    piece.check(1e-8).unwrap();
    assert!(piece.edges().iter().any(|e| matches!(e.curve,cad_kernel::topo::EdgeCurve::Degenerate)));
    let pointed = combined(&slanted,&piece,Op::Cut,0.).unwrap();
    pointed.check(1e-8).unwrap();
    let want = 250.*PI*(1.-1./(3.*tilt.cos()));
    close(volume(&pointed),want);
    assert_eq!(pointed.faces().len(),3);
    // a bore of radius 1 down the top's middle: the top holds its rim inside the loop
    let holed = combined(&prism(&disc([0.;3],[0.,0.,1.],5.),0.,10.).unwrap(),&rod([0.;3],1.,[6.,11.]),Op::Cut,0.).unwrap();
    let why = flat_along(&holed,[0.,5.,10.],[5.,5.],None,tol).unwrap_err();
    assert!(why.msg.contains("holds another edge"),"{why}");
    // a leg past the radius: no point of the top stands that far in from the side
    let cylinder = prism(&disc([0.;3],[0.,0.,1.],5.),0.,10.).unwrap();
    let why = flat_along(&cylinder,[0.,5.,10.],[6.,6.],None,tol).unwrap_err();
    assert!(why.msg.contains("wider than"),"{why}");
}

/// A hemisphere of radius 5 on its base, the rim chamfered 5 across the base and 3 up the sphere:
/// the sphere offset in by 5 closes onto its centre, which lies on the base, so the base shrinks to
/// the centre (`fillet::Leg::At` from a point). The flat, `(5 − R)/5 + z/3 = 1`, is the cone
/// `ρ = 4z/3` from the centre to the circle at z = 3 — no surface turned about an axis with straight
/// meridians holds a sphere's distance, so it is fitted, standing still at the centre — and what is
/// left is the spherical sector of half-angle `acos(3/5)`, `(2π/3)·5³·(1 − 3/5) = 100π/3`, to the
/// fit's bar.
#[test]
fn a_hemispheres_rim_chamfered_to_its_radius_is_a_spherical_sector() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::flat_along;
    let ball = cad_kernel::build::sphere([0.;3],[0.,0.,1.],5.).unwrap();
    let dome = combined(&ball,&block([-10.,-10.,-10.],[10.,10.,0.]),Op::Cut,0.).unwrap();
    let tol = cad_kernel::geom::tolerance(dome.size());
    let piece = flat_along(&dome,[5.,0.,0.],[5.,3.],Some([0.,0.,0.]),tol).unwrap();
    piece.check(1e-8).unwrap();
    let sector = combined(&dome,&piece,Op::Cut,0.).unwrap();
    sector.check(1e-8).unwrap();
    // (the flat fitted within the bar, a billionth of the boundary)
    crate::common::close(volume(&sector),100.*PI/3.);
    assert_eq!(sector.faces().len(),2);
}

/// The ellipse of semi-axes `a` and `b` swept from its plane through `f` along `f.z` to `h`, its
/// side named `side`: the floor's one edge the ellipse itself (`ProfileEdge::Exact`), so its side
/// is closed round it.
fn elliptic_cylinder(f: Frame,a: f64,b: f64,h: f64) -> cad_kernel::topo::Brep {
    use cad_kernel::geom::Curve;
    let floor = Profile {origin:f.o,normal:f.z,loops:vec![vec![ProfileEdge::Exact(Curve::Ellipse(f,a,b))]],
        names:vec![vec!["side".into()]]};
    prism(&floor,0.,h).unwrap()
}

/// The perimeter of the ellipse of semi-axes `a` and `b`, `∫ √(a² sin² t + b² cos² t) dt`: the
/// trapezoid rule over a whole period, exact to rounding for a smooth periodic integrand.
pub(crate) fn ellipse_perimeter(a: f64,b: f64) -> f64 {
    let n = 4096;
    (0..n).map(|k| { let t = TAU*k as f64/n as f64; (a*t.sin()).hypot(b*t.cos()) }).sum::<f64>()*TAU/n as f64
}

/// **An elliptic cylinder's rim chamfered** (brep-bench's chamfer/elliptic-cylinder-rim): the
/// ellipse of semi-axes 10 and 6 swept 8 up, its top rim chamfered `d` on both faces. The leg on
/// the top is where it meets the side offset `d` in — a swept ellipse's offset, read as the sheet
/// of its rational spline carried along the sweep (`Surface::parallel`), its foot by its signed
/// distance — the ellipse's inner parallel curve; the leg down the side where it meets the top's
/// plane moved down `d`. Along a closed curve a section's area counts at the rate its points'
/// parallel curve runs, `L − 2πs` at `s` in from the side, so the solid is `πab·h − (d²L/2 −
/// πd³/3)` and its area `2πab + hL − 2dL + πd² + √2·d(L − πd)`, `L` the perimeter: within the
/// flat's fit at the case's 2, at 3.5 (the parallel curve a hair inside the ellipse's least radius
/// of curvature, 3.6: the side's foot read by the ellipse's nearest point, where Newton from the
/// point's own angle settled on another), and placed aslant far off the origin. Swept 100 up, the
/// top's leg stands past the sheet's straight span, read on the line it runs on.
#[test]
fn an_elliptic_cylinders_rim_chamfered_is_its_closed_form() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::flat_along;
    let (a,b) = (10.,6.);
    let l = ellipse_perimeter(a,b);
    // the case's perimeter, 40 E(0.64)
    crate::common::close(l,51.053997726796254);
    let near = |x: f64,want: f64,bar: f64| assert!((x-want).abs() <= bar*want,"{x} against {want} ({:e})",(x-want)/want);
    for (f,h,d,bar) in [(Frame::WORLD,8.,2.,1e-11),(Frame::WORLD,8.,3.5,1e-11),(Frame::WORLD,100.,2.,1e-10),
                        (Frame::new([500.,-300.,250.],[1.,2.,3.],[0.,3.,-2.]),8.,2.,1e-10)] {
        let cylinder = elliptic_cylinder(f,a,b,h);
        let tol = cad_kernel::geom::tolerance(cylinder.size());
        let piece = flat_along(&cylinder,f.at([0.,b,h]),[d,d],None,tol).unwrap();
        piece.check(1e-8).unwrap();
        let cut = combined(&cylinder,&piece,Op::Cut,0.).unwrap();
        cut.check(1e-8).unwrap();
        assert_eq!(face_kinds(&cut),["bspline","extrusion","plane","plane"]);
        near(volume(&cut),PI*a*b*h-(d*d*l/2.-PI*d*d*d/3.),bar);
        near(total_area(&cut),2.*PI*a*b+h*l-2.*d*l+PI*d*d+2f64.sqrt()*d*(l-PI*d),bar);
    }
    // the case's own numbers
    let cylinder = elliptic_cylinder(Frame::WORLD,a,b,8.);
    let piece = flat_along(&cylinder,[0.,b,8.],[2.,2.],None,cad_kernel::geom::tolerance(cylinder.size())).unwrap();
    let cut = combined(&cylinder,&piece,Op::Cut,0.).unwrap();
    crate::common::close(volume(&cut),1414.234058679081);
    crate::common::close(total_area(&cut),720.4044601968868);
}

/// **An elliptic hole's rim chamfered** (brep-bench's chamfer/elliptic-hole-rim): a plate 30 by
/// 20 by 4 drilled through on the ellipse of semi-axes 6 and 3, the rim on its top chamfered 1 on
/// both faces — a countersink of slope 45°, its leg on the top the ellipse's outer parallel curve,
/// where the top meets the hole's wall offset 1 out. Round a hole each section's area counts at the
/// rate its parallel curve runs, `L + 2πs`: `2400 − 72π − (d²L/2 + πd³/3)` and `1600 − 36π + 4L −
/// 2dL − πd² + √2·d(L + πd)`, `d = 1`.
#[test]
fn an_elliptic_holes_rim_chamfered_is_a_countersink() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::flat_along;
    let (a,b,d) = (6.,3.,1.);
    let below = Frame {o:[0.,0.,-1.],..Frame::WORLD};
    let drilled = combined(&block([-15.,-10.,0.],[15.,10.,4.]),&elliptic_cylinder(below,a,b,6.),Op::Cut,0.).unwrap();
    let tol = cad_kernel::geom::tolerance(drilled.size());
    let piece = flat_along(&drilled,[0.,b,4.],[d,d],None,tol).unwrap();
    let sunk = combined(&drilled,&piece,Op::Cut,0.).unwrap();
    sunk.check(1e-8).unwrap();
    let l = ellipse_perimeter(a,b);
    crate::common::close(volume(&sunk),2400.-72.*PI-(d*d*l/2.+PI*d*d*d/3.));
    crate::common::close(total_area(&sunk),1600.-36.*PI+4.*l-2.*d*l-PI*d*d+2f64.sqrt()*d*(l+PI*d));
    crate::common::close(volume(&sunk),2158.2254590595167);
}

/// The bean of brep-bench's spline-boss cases: the periodic uniform cubic on eight poles in order
/// round it, (−10, −5), (0, −7), (10, −5), (12, 4), (4, 7), (0, 3), (−4, 7), (−12, 4), written as a
/// B-spline on eleven poles (the first three again after the eight) over the knots 0, 1, …, 14, so
/// its domain [3, 11] runs once round, starting at (0, −19/3).
fn bean() -> cad_kernel::nurbs::BSpline {
    const POLES: [[f64;2];8] = [[-10.,-5.],[0.,-7.],[10.,-5.],[12.,4.],[4.,7.],[0.,3.],[-4.,7.],[-12.,4.]];
    let poles = (0..11).map(|i| { let [x,y] = POLES[i%8]; [x,y,0.] }).collect();
    cad_kernel::nurbs::BSpline::new(3,(0..15).map(f64::from).collect(),poles).unwrap()
}

/// The ellipse of semi-axes `a` and `b` about the origin in the plane z = 0, as other kernels write
/// it: a closed rational quadratic B-spline, four quarters each on the corner of the box round it,
/// weighted √2/2.
pub(crate) fn ellipse_spline(a: f64,b: f64) -> cad_kernel::nurbs::BSpline {
    let at = |x: f64,y: f64| [a*x,b*y,0.];
    let poles = vec![at(1.,0.),at(1.,1.),at(0.,1.),at(-1.,1.),at(-1.,0.),at(-1.,-1.),at(0.,-1.),at(1.,-1.),at(1.,0.)];
    let h = std::f64::consts::FRAC_1_SQRT_2;
    cad_kernel::nurbs::BSpline::rational(2,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],poles,
        vec![1.,h,1.,h,1.,h,1.,h,1.]).unwrap()
}

/// The prism `h` up from z = 0 on a closed spline lying there, the loop's one edge, its side named
/// `side`.
pub(crate) fn spline_prism(c: cad_kernel::nurbs::BSpline,h: f64) -> cad_kernel::topo::Brep {
    let floor = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(std::sync::Arc::new(c))]],
        names:vec![vec!["side".into()]]};
    prism(&floor,0.,h).unwrap()
}

/// **A spline closed on itself with no corner is read round** (`BSpline::looped`, `periodic`):
/// the same points at the same parameters, clamped, its period the domain's width
/// (`Curve::period`), a parameter a whole turn on reading the same point and the same tangent; a
/// stretch across its seam (`segment`) and three turns laid end to end (`unrolled`) are splines not
/// read round with the same points at the same parameters, a rational one's too; its knots across
/// the seam (`breaks`) are its own a turn on, the seam among them; and what is read off its knots and
/// poles over such a stretch is read moved back onto its domain or on its own spline
/// (`BSpline::on_domain`): its box (`enclose`) holds it, and a plane's crossings in it
/// (`query::spline_plane`) are each one a dense walk's sign changes finds. A loop whose ends meet at a
/// corner is not read round: its vertex stands there. A prism on a closed spline that is its loop
/// alone has its side closed round it (`Surface::periods`).
#[test]
fn a_spline_closed_with_no_corner_is_read_round() {
    use cad_kernel::enclose::Enclosed;
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::nurbs::BSpline;
    use cad_kernel::query::{curve_surface,Meets};
    let near = |p: V,q: V,bar: f64| assert!(cad_kernel::util::space::distance(p,q) <= bar,"{p:?} against {q:?}");
    let bar = 1e-11;
    for written in [bean(),ellipse_spline(10.,6.)] {
        let round = written.looped().expect("it closes with no corner");
        assert!(round.periodic && !written.periodic);
        let ([lo,hi],w) = (round.domain(),round.width());
        assert_eq!([lo,hi],written.domain());
        let curve = Curve::BSpline(std::sync::Arc::new(round.clone()));
        assert_eq!(curve.period(),Some(w));
        for k in 0..=64 {
            let t = lo+w*k as f64/64.;
            let (p,d) = round.d1(t);
            near(p,written.point(t),bar);
            for turns in [-2.,1.,3.] {
                let (q,e) = round.d1(t+turns*w);
                near(q,p,bar);
                near(e,d,1e-9*cad_kernel::util::space::norm(d));
            }
        }
        for span in [[hi-0.3*w,hi+0.4*w],[lo-0.2*w,lo+0.1*w],[hi+0.1*w,hi+0.9*w]] {
            let piece = round.segment(span);
            assert!(!piece.periodic);
            assert_eq!(piece.domain(),span);
            for k in 0..=32 { let t = span[0]+(span[1]-span[0])*k as f64/32.; near(piece.point(t),round.point(t),bar); }
            // (its knots a turn on, the seam among them where the stretch crosses one)
            let breaks = round.breaks(span);
            assert!(round.knots.iter().filter(|&&k| k >= lo && k < hi).flat_map(|&k| (-3..=3).map(move |n| k+n as f64*w))
                .filter(|&x| x > span[0] && x < span[1]).all(|x| breaks.contains(&x)),"{span:?}: {breaks:?}");
            // read off its knots and poles over the stretch: its box holds it, and the plane x = 1
            // crosses it in it once for each sign change a dense walk finds
            let patch = round.enclose([span]);
            let at = |k: usize| span[0]+(span[1]-span[0])*k as f64/2048.;
            for k in 0..=2048 {
                let q = round.point(at(k));
                assert!((0..3).all(|i| patch.at[i].lo() <= q[i]+1e-12 && q[i]-1e-12 <= patch.at[i].hi()),"{span:?}: {q:?}");
            }
            let plane = Surface::Plane(Frame::new([1.,0.,0.],[1.,0.,0.],[0.,1.,0.]));
            let Meets::At(roots) = curve_surface(&curve,span,&plane,1e-9) else { panic!("{span:?}: no crossings read") };
            let changes = (0..2048).filter(|&k| (round.point(at(k))[0]-1.)*(round.point(at(k+1))[0]-1.) < 0.).count();
            assert_eq!(roots.len(),changes,"{span:?}: {roots:?}");
            for (t,_) in roots { assert!(t >= span[0] && t <= span[1] && (round.point(t)[0]-1.).abs() <= 1e-9,"{span:?}: {t}"); }
        }
        let three = round.unrolled([lo-w,hi+w]);
        assert!(!three.periodic);
        assert_eq!(three.domain(),[lo-w,hi+w]);
        for k in 0..=96 { let t = lo-w+3.*w*k as f64/96.; near(three.point(t),round.point(t),bar); }
        // the prism's side is closed round it
        let side = spline_prism(written,5.).faces().iter().map(|f| f.surface.clone())
            .find(|s| matches!(s,Surface::Extrusion(..))).expect("a swept side");
        assert_eq!(side.periods(),[Some(w),None]);
    }
    // a square's outline written as one closed spline of degree 1 has corners: not read round
    let square = BSpline::new(1,vec![0.,0.,1.,2.,3.,4.,4.],vec![[0.,0.,0.],[1.,0.,0.],[1.,1.,0.],[0.,1.,0.],[0.,0.,0.]]).unwrap();
    assert!(square.looped().is_none());
}

/// **A bean's rim chamfered** (brep-bench's chamfer/spline-boss-rim): the prism 6 up on the bean
/// (`bean`), its top rim chamfered 1 on both faces, the flat run whole round the spline read round,
/// its strip on the side seamed at the spline's seam. As round an ellipse, each section's area
/// counts at the rate its parallel curve runs, `L − 2πs` at `s` in from the side, so the solid is
/// `6A − (d²L/2 − πd³/3)` and its area `2A + 6L − 2dL + πd² + √2·d(L − πd)`, `A = 6463/30` the
/// bean's area and `L` its length. The flat's legs are only once continuous at the spline's knots
/// (a cubic's curvature turns at a rate that jumps there, and the parallel curve's speed follows the
/// curvature), so it is fitted fine there alone (`nurbs::fit_net_refined`). And the ellipse written
/// as a rational spline, swept and chamfered as `an_elliptic_cylinders_rim_chamfered_is_its_closed_form`
/// chamfers the exact one, is the same solid.
#[test]
fn a_beans_rim_chamfered_is_its_closed_form() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::flat_along;
    let (area,d) = (6463./30.,1.);
    // the bean's length: its speed, a polynomial's root within each span, integrated span by span
    let c = bean();
    let gauss = crate::common::rounds::gauss_legendre(64);
    let l: f64 = (3..11).map(|k| gauss.iter().map(|&(x,wt)| wt*cad_kernel::util::space::norm(c.d1(k as f64+0.5+0.5*x).1)).sum::<f64>()*0.5).sum();
    crate::common::close(l,56.673090177080546);
    let boss = spline_prism(c.clone(),6.);
    crate::common::close(volume(&boss),6.*area);
    let at = { let [x,y,_] = c.point(4.); [x,y,6.] };
    let piece = flat_along(&boss,at,[d,d],None,cad_kernel::geom::tolerance(boss.size())).unwrap();
    piece.check(1e-8).unwrap();
    let cut = combined(&boss,&piece,Op::Cut,0.).unwrap();
    cut.check(1e-8).unwrap();
    crate::common::close(volume(&cut),6.*area-(d*d*l/2.-PI*d*d*d/3.));
    crate::common::close(total_area(&cut),2.*area+6.*l-2.*d*l+PI*d*d+2f64.sqrt()*d*(l-PI*d));
    // the ellipse as a rational spline, its case's numbers
    let cylinder = spline_prism(ellipse_spline(10.,6.),8.);
    let piece = flat_along(&cylinder,[0.,6.,8.],[2.,2.],None,cad_kernel::geom::tolerance(cylinder.size())).unwrap();
    let cut = combined(&cylinder,&piece,Op::Cut,0.).unwrap();
    cut.check(1e-8).unwrap();
    crate::common::close(volume(&cut),1414.234058679081);
    crate::common::close(total_area(&cut),720.4044601968868);
}

/// **A ball rolled whole round an ellipse written as a spline**: the ellipse of semi-axes 10 and 6
/// as other kernels write it, a closed rational spline, swept 8 up and its top rim rounded to 2 —
/// the round of `a_ball_rolled_round_an_elliptic_rim_is_its_closed_form`, whole, where before a
/// spline's side had no period and the rim was rounded half by half.
#[test]
fn a_ball_rolled_round_an_ellipse_written_as_a_spline_is_its_closed_form() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::roll;
    let (r,l) = (2.,ellipse_perimeter(10.,6.));
    let cylinder = spline_prism(ellipse_spline(10.,6.),8.);
    let round = roll(&cylinder,[0.,6.,8.],r,cad_kernel::geom::tolerance_over(cylinder.size(),1e-5)).unwrap();
    let rounded = combined(&cylinder,&round.piece,Op::Cut,1e-5).unwrap();
    rounded.check(1e-5).unwrap();
    let q = PI/4.;
    crate::common::close(volume(&rounded),480.*PI-((1.-q)*r*r*l-2.*PI*(5./6.-q)*r*r*r));
    crate::common::close(total_area(&rounded),120.*PI+8.*l+(PI/2.-2.)*r*l+(3.-PI)*PI*r*r);
}

/// **A ball rolled round an elliptic rim** (brep-bench's fillet/elliptic-cylinder-rim): the
/// ellipse of semi-axes 10 and 6 swept 8 up, its top rim rounded to 2 — the ball's centre where
/// the top's plane moved down 2 meets the side's offset 2 in (the swept ellipse's, as a sheet's),
/// the loop whole round the side, which is closed round the ellipse. Each section's area counts at
/// the rate its parallel curve runs: `480π − [(1 − π/4)r²L − 2π(5/6 − π/4)r³]` and `120π + 8L +
/// (π/2 − 2)rL + (3 − π)πr²`.
#[test]
fn a_ball_rolled_round_an_elliptic_rim_is_its_closed_form() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::fillet::roll;
    let (r,l) = (2.,ellipse_perimeter(10.,6.));
    let cylinder = elliptic_cylinder(Frame::WORLD,10.,6.,8.);
    let round = roll(&cylinder,[0.,6.,8.],r,cad_kernel::geom::tolerance(cylinder.size())).unwrap();
    assert!(!round.concave);
    // (the Boolean with the canal tangent to both faces read to the bench's floor, 1e-5 mm)
    let rounded = combined(&cylinder,&round.piece,Op::Cut,1e-5).unwrap();
    rounded.check(1e-5).unwrap();
    let q = PI/4.;
    crate::common::close(volume(&rounded),480.*PI-((1.-q)*r*r*l-2.*PI*(5./6.-q)*r*r*r));
    crate::common::close(total_area(&rounded),120.*PI+8.*l+(PI/2.-2.)*r*l+(3.-PI)*PI*r*r);
}

/// **An ellipse's foot is its nearest point** (`Curve::inverse`), inside it near its evolute too,
/// where Newton from the point's own angle settled on another of the distance's stationary points;
/// and a swept ellipse's offset (`Surface::parallel`, the sheet of its spline carried along the
/// sweep) stands its distance off at every height, its foot at the point's own height however far
/// up the sweep, past the sheet's straight span.
#[test]
fn an_ellipses_foot_is_its_nearest_point() {
    use cad_kernel::geom::{Curve,Offset,Surface};
    use cad_kernel::util::rng::Rng;
    let f = Frame::new([1.,-2.,3.],[0.3,0.2,1.],[1.,0.,0.]);
    let (a,b) = (10.,6.);
    let ellipse = Curve::Ellipse(f,a,b);
    let mut rng = Rng::new(7);
    for k in 0..400 {
        // half the points inside, near the evolute's cusps on the major axis
        let q = if k%2 == 0 { f.at([rng.uniform(4.,9.9)*if k%4 == 0 { 1. } else { -1. },rng.uniform(-1.,1.),0.]) }
            else { f.at([rng.uniform(-14.,14.),rng.uniform(-10.,10.),rng.uniform(-1.,1.)]) };
        let got = cad_kernel::util::space::distance(ellipse.point(ellipse.inverse(q)),q);
        let best = (0..20000).map(|i| ellipse.point(TAU*i as f64/20000.)).map(|p| cad_kernel::util::space::distance(p,q))
            .fold(f64::INFINITY,f64::min);
        assert!(got <= best+1e-9,"{q:?}: its foot {got} off, a sample {best}");
    }
    let side = Surface::Extrusion(Frame::WORLD,std::sync::Arc::new(Curve::Ellipse(Frame::WORLD,a,b)));
    let Some(Offset::Surface(inner)) = side.parallel(-2.,1e-9) else { panic!("a swept ellipse has an offset") };
    for z in [0.,8.,100.,3000.,-500.] {
        // 3 below the side's top: 1 inside the offset 2 in
        let q = [0.,3.,z];
        assert!((inner.implicit(q)+1.).abs() <= 1e-12,"{z}: {}",inner.implicit(q));
        let foot = inner.point(inner.inverse(q));
        assert!(cad_kernel::util::space::distance(foot,[0.,4.,z]) <= 1e-9*(1.+z.abs()),"{z}: its foot {foot:?}");
    }
}

/// The area of every face of `b`.
pub(crate) fn total_area(b: &cad_kernel::topo::Brep) -> f64 { b.faces().iter().map(|f| cad_kernel::props::area(b,f)).sum() }

/// The kinds of `b`'s faces' surfaces, sorted.
fn face_kinds(b: &cad_kernel::topo::Brep) -> Vec<&'static str> {
    let mut kinds: Vec<&'static str> = b.faces().iter().map(|f| f.surface.kind()).collect();
    kinds.sort();
    kinds
}

/// A box from the origin to `hi`, its four sides named (a prism's sides come first, in the walk's
/// order), as a chamfer reads faces of one name as pieces of one face.
pub(crate) fn named_box(hi: V) -> cad_kernel::topo::Brep {
    let names = ["front","right","back","left"];
    let mut b = block([0.;3],hi);
    b.rename_faces(|i,n| if let Some(&s) = names.get(i.index()) { *n = s.into() });
    b
}

/// `b` with the piece `fillet::flat_along` cuts along its edge through `at` taken off by `op` (cut
/// at a convex edge, filled at a concave one), `legs[0]` on the face `on_a` stands beside.
fn chamfered(b: &cad_kernel::topo::Brep,at: V,legs: [f64;2],on_a: Option<V>,op: cad_kernel::boolean::Op)
    -> cad_kernel::topo::Brep {
    let tol = cad_kernel::geom::tolerance(b.size());
    let piece = cad_kernel::fillet::flat_along(b,at,legs,on_a,tol).unwrap();
    piece.check(1e-8).unwrap();
    cad_kernel::boolean::combined(b,&piece,op,0.).unwrap()
}

/// **A box's top edges chamfered unequally** (brep-bench's chamfer/box-top-asymmetric): each of the
/// four 1 across the top and 2 down the side, one after another. Between two planes the flat is a
/// plane, exactly: fitted as a B-spline face, each edge after the first ran out onto the flat
/// before it, which cut nothing off. Each chamfer is cut off by the plane of the one before, the
/// two meeting on the line from the box's corner at z = 4 to the top's: ten planes, the closed
/// forms' volume 3428/3 and area 584 + 56√5.
#[test]
fn a_box_top_chamfered_unequally_is_ten_planes() {
    use cad_kernel::boolean::Op;
    let (l,w,h) = (20.,10.,6.);
    let top = [l/2.,w/2.,h];
    let mut b = named_box([l,w,h]);
    for at in [[l/2.,0.,h],[l,w/2.,h],[l/2.,w,h],[0.,w/2.,h]] { b = chamfered(&b,at,[1.,2.],Some(top),Op::Cut); }
    b.check(1e-8).unwrap();
    assert_eq!((b.faces().len(),b.edges().len(),b.vertices().len()),(10,20,12));
    assert!(b.faces().iter().all(|f| f.surface.kind() == "plane"),"{:?}",b.faces().iter().map(|f| f.surface.kind()).collect::<Vec<_>>());
    close(volume(&b),3428./3.);
    let area: f64 = b.faces().iter().map(|f| cad_kernel::props::area(&b,f)).sum();
    close(area,584.+56.*5f64.sqrt());
    // four faces meet at each corner of the box at z = 4
    for q in [[0.,0.,4.],[l,0.,4.],[l,w,4.],[0.,w,4.]] {
        assert!(b.vertices().iter().any(|v| cad_kernel::util::space::distance(v.p,q) <= 1e-9),"no vertex at {q:?}");
    }
}

/// Two chamfers meeting in a ridge (brep-bench's chamfer/block-ridge), and one filling a concave
/// edge wider than both faces beside it (chamfer/l-block-inside-consumed): their flats planes.
#[test]
fn chamfers_between_planes_are_planes() {
    use cad_kernel::boolean::Op;
    // a block 10 by 4 by 6, its top's two long edges chamfered 2: the top goes, a ridge at z = 4
    let b = named_box([10.,4.,6.]);
    let b = chamfered(&chamfered(&b,[5.,0.,6.],[2.,2.],None,Op::Cut),[5.,4.,6.],[2.,2.],None,Op::Cut);
    b.check(1e-8).unwrap();
    assert!(b.faces().iter().all(|f| f.surface.kind() == "plane"));
    close(volume(&b),10.*4.*6.-2.*10.*2.);
    // an L in (x, z) along y, its inside edge at x = z = 3 chamfered 7 on both faces, filled
    let names = ["bottom","end","floor","wall","top","back"].map(String::from).to_vec();
    let l = Profile {names:vec![names],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,0.,3.],[3.,0.,3.],[3.,0.,10.],[0.,0.,10.]])]};
    let filled = chamfered(&prism(&l,-10.,0.).unwrap(),[3.,5.,3.],[7.,7.],None,Op::Union);
    filled.check(1e-8).unwrap();
    assert!(filled.faces().iter().all(|f| f.surface.kind() == "plane"));
    close(volume(&filled),10.*(51.+49./2.));
}

/// **A round between two planes is a cylinder** (brep-bench's fillet/box-one-edge): the ball's
/// centre runs along a line, every section the same, so the piece is the prism on one section cut
/// off at each end — not a canal fitted along the edge, a net of thousands of poles the Boolean
/// after it cut. A cube's edge rounded 2 (convex, cut): `1000 − 10(1 − π/4)r²` and
/// `600 − 20r + 5πr − 2(1 − π/4)r²`; an L's inside edge rounded 2 (concave, filled):
/// `10(51 + (1 − π/4)r²)` and `502 − 20r + 5πr + 2(1 − π/4)r²`. Its spine and contacts are the
/// lines the ball's centre and touches run along.
#[test]
fn rounds_between_planes_are_cylinders() {
    let r = 2.;
    let corner = (1.-PI/4.)*r*r;
    let cube = block([0.;3],[10.;3]);
    let round = cad_kernel::fillet::roll(&cube,[10.,10.,5.],r,cad_kernel::geom::tolerance(cube.size())).unwrap();
    assert!(!round.concave);
    for u in [0.,1.] {
        let s = round.spine.point(u);
        close(s[0],8.);
        close(s[1],8.);
    }
    close(cad_kernel::util::space::distance(round.contacts[0].point(0.5),round.spine.point(0.5)),r);
    let rounded_cube = rounded(&cube,&[[10.,10.,5.]],r).unwrap();
    rounded_cube.check(1e-8).unwrap();
    assert_eq!(face_kinds(&rounded_cube),["cylinder","plane","plane","plane","plane","plane","plane"]);
    close(volume(&rounded_cube),1000.-10.*corner);
    close(total_area(&rounded_cube),600.-20.*r+5.*PI*r-2.*corner);
    // an L in (x, z) along y, 10 long, its inside edge at x = z = 3
    let l = Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[10.,0.,0.],[10.,0.,3.],[3.,0.,3.],[3.,0.,10.],[0.,0.,10.]])]};
    let filled = rounded(&prism(&l,-10.,0.).unwrap(),&[[3.,5.,3.]],r).unwrap();
    filled.check(1e-8).unwrap();
    let kinds = face_kinds(&filled);
    assert_eq!(kinds[0],"cylinder");
    assert!(kinds[1..].iter().all(|&k| k == "plane"));
    close(volume(&filled),10.*(51.+corner));
    close(total_area(&filled),502.-20.*r+5.*PI*r+2.*corner);
    // a cube notched at a corner, the notch's three inside edges rounded 3 (brep-bench's
    // fillet/notched-cube-inside-corner): each run cut at the corner's centre and filled, then the
    // corner's cell — runs whose spines go either way along their edges — `7216 − 51.75π` and
    // `2274 + 29.25π`
    use cad_kernel::boolean::{combined,Op};
    let r = 3.;
    let centre = [13.;3];
    // (each face its own name: faces of one name are read as pieces of one face)
    let mut notched = combined(&block([0.;3],[20.;3]),&block([10.;3],[20.;3]),Op::Cut,0.).unwrap();
    notched.rename_faces(|i,n| *n = format!("face {i}").into());
    let tol = cad_kernel::geom::tolerance(notched.size());
    let mut solid = notched.clone();
    for k in 0..3 {
        let mut at = [10.;3];
        at[k] = 15.;
        let round = cad_kernel::fillet::roll(&notched,at,r,tol).unwrap();
        assert!(round.concave);
        round.piece.check(1e-8).unwrap();
        assert!(round.piece.faces().iter().any(|f| f.surface.kind() == "cylinder"));
        let mut along = [0.;3];
        along[k] = 1.;
        let run = cad_kernel::build::cut_before(&round.piece,centre,along,2.*r,0.).unwrap();
        solid = combined(&solid,&run,Op::Union,0.).unwrap();
    }
    let cell = cad_kernel::fillet::corner([10.;3],centre,r,[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],tol).unwrap();
    let solid = combined(&solid,&cell,Op::Union,0.).unwrap();
    solid.check(1e-8).unwrap();
    close(volume(&solid),7216.-51.75*PI);
    close(total_area(&solid),2274.+29.25*PI);
}

/// Two solids ending in one face, material either side of it, are joined there: the face goes,
/// its edges are shared by the faces beside them, nothing is intersected.
#[test]
fn solids_sharing_a_face_are_glued_along_it() {
    use cad_kernel::boolean::glued;
    let square = vec![poly(&[[1.,0.,0.],[2.,0.,0.],[2.,0.,1.],[1.,0.,1.]])];
    let p = Profile {names:vec![],origin:[0.;3],normal:XZ,loops:square};
    // a quarter turn about z, from the square on into +y, and a prism behind it into −y
    let turned = revolve(&p,[0.;3],[0.,0.,1.],PI/2.).unwrap();
    let straight = prism(&p,-3.,0.).unwrap();
    for (a,b) in [(&turned,&straight),(&straight,&turned)] {
        let g = glued(a,b,1e-9).expect("they share the square");
        g.check(1e-9).unwrap();
        close(volume(&g),3.+PI*(4.-1.)/4.);
        assert_eq!(g.faces().len(),a.faces().len()+b.faces().len()-2);
    }
    // two solids that only touch share no face
    assert!(glued(&straight,&block([5.,5.,5.],[6.,6.,6.]),1e-9).is_none());
}

/// Two solids sharing a face whose edges each holds in pieces of its own, cut at different points,
/// are glued in either order (#424): one side runs whole where the other is in two, and both in two
/// where they are cut apart; each is cut where the other is, its pieces shared.
#[test]
fn solids_sharing_a_face_cut_differently_are_glued_either_way() {
    use cad_kernel::boolean::glued;
    let at = |pts: &[[f64;2]],z: [f64;2]| {
        let pts: Vec<V> = pts.iter().map(|&[x,y]| [x,y,0.]).collect();
        prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&pts)]},z[0],z[1]).unwrap()
    };
    // below, the square's near side in two at x = 0.5; above, at x = 0.3, and its left side in two
    let below = at(&[[0.,0.],[0.5,0.],[1.,0.],[1.,1.],[0.,1.]],[0.,1.]);
    let above = at(&[[0.,0.],[0.3,0.],[1.,0.],[1.,1.],[0.,1.],[0.,0.6]],[1.,2.]);
    for (a,b) in [(&below,&above),(&above,&below)] {
        let g = glued(a,b,1e-9).expect("they share the square");
        g.check(1e-9).unwrap();
        close(volume(&g),2.);
        assert_eq!(g.faces().len(),a.faces().len()+b.faces().len()-2);
        // the square's sides, five edges below and six above, in seven pieces between them (the
        // near side in three, the left in two), each used by a face either side
        assert_eq!(g.edges().len(),a.edges().len()+b.edges().len()-5-6+7);
    }
}

/// Where two faces touch at a point of both their boundaries and their meeting runs into neither
/// beyond it, they meet there alone: a quarter torus whose start touches a block's side at its
/// inner equator (the plane there crosses the torus in two branches, off both faces) is their
/// union, as it was before the second-order reading refused it as nearly touching; and where one
/// branch runs into both, it is traced up to the touch.
#[test]
fn a_quarter_torus_touching_a_block_at_a_corner_meets_it_there_alone() {
    use cad_kernel::boolean::{boolean,Op};
    // the torus about z, its tube of radius 1 about the circle of radius 3, from the x axis on
    // into +y; the block below y = 0 with its side x = 2 at the inner equator
    let tube = vec![vec![arc([3.,0.,0.],1.,XZ,[1.,0.,0.],None)]];
    let quarter = revolve(&Profile {names:vec![],origin:[0.;3],normal:XZ,loops:tube},[0.;3],[0.,0.,1.],PI/2.).unwrap();
    let b = boolean(&block([-1.,-3.,-1.],[2.,0.,1.]),&quarter,Op::Union,1e-9).unwrap();
    b.check(1e-8).unwrap();
    close(volume(&b),18.+1.5*PI*PI);
    // the block run on past y = 0: the torus cuts into it through that point, along a branch into
    // both faces — traced up to the touch and ended there (#218's 1). What they share: at each
    // distance ρ from the axis the tube's section turned from where it leaves x ≤ 2 to where it
    // leaves y ≤ 1, `asin(1/ρ) − acos(2/ρ)`, over ρ in (2, √5), by quadrature (ρ = 2 + (√5 − 2) u²)
    let crossed = boolean(&block([-1.,-3.,-1.],[2.,1.,1.]),&quarter,Op::Union,1e-9).unwrap();
    crossed.check(1e-8).unwrap();
    let (lo,hi) = (2f64,5f64.sqrt());
    let n = 20_000;
    let g = |u: f64| {
        let rho = lo+(hi-lo)*u*u;
        let turn = ((1./rho).min(1.).asin()-(2./rho).min(1.).acos()).max(0.);
        turn*rho*2.*(1.-(rho-3.)*(rho-3.)).max(0.).sqrt()*2.*(hi-lo)*u
    };
    let shared = simpson(0.,1.,n,g);
    assert!((volume(&crossed)-(24.+1.5*PI*PI-shared)).abs() <= 1e-9*24.,"{} against {}",volume(&crossed),24.+1.5*PI*PI-shared);
}

/// A corner where a fillet rounds all three edges: the cell between the vertex and the ball's
/// centre less the ball — `r³ − πr³/6` on a square corner; on a slanted one, the cell fanned into
/// tetrahedra from the centre, less the ball within it (its solid angle times `r³/3`).
#[test]
fn a_spherical_corner_is_its_cell_less_the_ball() {
    use cad_kernel::fillet::corner;
    use cad_kernel::util::space::{add,cross,dot,norm,scale,sub};
    let unit = |a: V| scale(a,1./norm(a));
    let r = 1.5;
    let square = corner([0.;3],[r;3],r,[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],1e-9).unwrap();
    square.check(1e-9).unwrap();
    assert_eq!(square.faces().len(),7);
    close(volume(&square),r*r*r-PI*r*r*r/6.);
    // a slanted corner: the ball's centre a radius from each face
    let m = [[1.,0.,0.],unit([0.4,1.,0.]),unit([0.2,-0.3,1.])];
    let p: V = [2.,-1.,0.5];
    let rows = m.map(|mi| (mi,dot(mi,p)+r));
    // Cramer's rule for (c · m_i) = (p · m_i) + r
    let det = |a: V,b: V,c: V| dot(a,cross(b,c));
    let d = det(rows[0].0,rows[1].0,rows[2].0);
    let (mx,my,mz) = ([m[0][0],m[1][0],m[2][0]],[m[0][1],m[1][1],m[2][1]],[m[0][2],m[1][2],m[2][2]]);
    let b = [rows[0].1,rows[1].1,rows[2].1];
    let c = [det(b,my,mz)/d,det(mx,b,mz)/d,det(mx,my,b)/d];
    let slanted = corner(p,c,r,m,1e-9).unwrap();
    slanted.check(1e-9).unwrap();
    let along = sub(c,p);
    let edge = |i: usize,j: usize| { let e = unit(cross(m[i],m[j])); if dot(e,along) < 0. { scale(e,-1.) } else { e } };
    let foot = |i: usize,j: usize| { let e = edge(i,j); add(p,scale(e,dot(along,e))) };
    let touch = |i: usize| sub(c,scale(m[i],r));
    let tet = |a: V,b: V,q: V| det(sub(a,c),sub(b,c),sub(q,c)).abs()/6.;
    let mut cell = 0.;
    for (i,j,k) in [(0,1,2),(1,2,0),(2,0,1)] {
        cell += tet(p,foot(i,j),touch(i))+tet(p,touch(i),foot(i,k));
    }
    let omega = 2.*(det(m[0],m[1],m[2]).abs()/(1.+dot(m[0],m[1])+dot(m[1],m[2])+dot(m[2],m[0]))).atan();
    close(volume(&slanted),cell-omega*r*r*r/3.);
}

/// **A strip across a tangent seam, glued into the body it lies on** (#422): a plate of 30 whose
/// top's rim is rounded 3 — the top going on tangent into a torus at 27 — and a sector of a strip
/// lying on both, from 25 out over the seam onto the torus to 30° round its tube, 1 tall over the
/// top and a radian round.  Their union's faces meet the plate's where the strip's do, across the
/// plate's tangent edge: a valid boundary, the plate's volume and the strip's.
#[test]
fn a_strip_across_a_tangent_seam_unions_into_its_body() {
    use cad_kernel::boolean::{combined,Op};
    let o = [0.;3];
    let (big,r) = (27.,3.);
    // in the plane of x and z: an arc's angles turn x toward −z, so the tube's top is −π/2
    let plate = Profile {names:vec![],origin:o,normal:XZ,loops:vec![vec![
        line([0.,0.,0.],[30.,0.,0.]),line([30.,0.,0.],[30.,0.,17.]),
        arc([big,0.,17.],r,XZ,[1.,0.,0.],Some([-PI/2.,0.])),line([big,0.,20.],[0.,0.,20.]),line([0.,0.,20.],[0.,0.,0.])]]};
    let plate = revolve(&plate,o,[0.,0.,1.],TAU).unwrap();
    plate.check(1e-9).unwrap();
    let a = PI/6.;
    let foot = [big+r*a.sin(),0.,17.+r*a.cos()];
    let strip = Profile {names:vec![],origin:o,normal:XZ,loops:vec![vec![
        line([25.,0.,20.],[big,0.,20.]),arc([big,0.,17.],r,XZ,[1.,0.,0.],Some([-PI/2.,-PI/2.+a])),
        line(foot,[foot[0],0.,21.]),line([foot[0],0.,21.],[25.,0.,21.]),line([25.,0.,21.],[25.,0.,20.])]]};
    let strip = revolve(&strip,o,[0.,0.,1.],1.).unwrap();
    strip.check(1e-9).unwrap();
    let union = combined(&plate,&strip,Op::Union,0.).unwrap();
    union.check(1e-7).unwrap();
    let want = volume(&plate)+volume(&strip);
    assert!((volume(&union)-want).abs() <= 1e-9*want,"{} against {want}",volume(&union));
}

/// **Touching is not open** (`Brep::check`): two blocks meeting along one edge leave it used twice
/// each way, material touching itself along a line (`Kind::NotManifold`, what the body's stratum
/// reads as rounds of separate statements meeting) — the faces of their arrangement's complex, one
/// edge of four faces (#735 A1), which a Boolean's result gives an edge for each wedge; a block
/// missing a face leaves its edges used once one way only, a boundary the kernel left open
/// (`Kind::Open`), never a meeting.
#[test]
fn an_edge_used_twice_each_way_touches_and_one_used_once_is_open() {
    use cad_kernel::boolean::{arrangement,boolean,Op};
    use cad_kernel::Kind;
    let block = |x: f64,y: f64| {
        let p = Profile {names:vec![],origin:[0.;3],normal:XY,
            loops:vec![poly(&[[x,y,0.],[x+1.,y,0.],[x+1.,y+1.,0.],[x,y+1.,0.]])]};
        prism(&p,0.,1.).unwrap()
    };
    let touching = arrangement(&[&block(0.,0.),&block(1.,1.)],1e-9).unwrap().b;
    let e = touching.check(1e-9).unwrap_err();
    assert_eq!(e.kind,Kind::NotManifold,"{e}");
    // the Boolean's union holds the touch as two edges along one line, a valid boundary
    let united = boolean(&block(0.,0.),&block(1.,1.),Op::Union,1e-9).unwrap();
    united.check(1e-9).unwrap();
    assert_eq!(united.self_touching(1e-9).len(),1);
    let b0 = block(0.,0.);
    let last = b0.faces().len()-1;
    let open = b0.filter_faces(|i,_| i.index() != last);
    let e = open.check(1e-9).unwrap_err();
    assert_eq!(e.kind,Kind::Open,"{e}");
    assert!(e.msg.starts_with("not closed: "),"{e}");
}

/// A cubic's Bernstein evaluation agrees with the same curve degree-elevated to a quartic,
/// which uses the general B-spline recurrence. Weights are elevated in homogeneous space.
#[test]
fn a_cubic_bezier_and_its_quartic_have_the_same_two_derivatives() {
    use cad_kernel::nurbs::BSpline;
    let poles = [[-1.,2.,0.],[3.,-4.,2.],[0.5,1.,-3.],[2.,3.,1.]];
    for [a,b] in [[0.,1.],[-3.,2.],[1e6,1e6+0.125]] {
        for weights in [None,Some(vec![1.,0.4,2.,1.3])] {
            let knots = |degree: usize| [vec![a;degree+1],vec![b;degree+1]].concat();
            let cubic = BSpline::of(3,knots(3),poles.to_vec(),weights.clone(),false);
            let h: Vec<[f64;4]> = poles.iter().enumerate().map(|(i,p)| {
                let w = weights.as_ref().map_or(1.,|ws| ws[i]);
                [p[0]*w,p[1]*w,p[2]*w,w]
            }).collect();
            let q: Vec<[f64;4]> = (0..5).map(|i| {
                if i == 0 { h[0] } else if i == 4 { h[3] } else {
                    let t = i as f64/4.;
                    std::array::from_fn(|k| t*h[i-1][k]+(1.-t)*h[i][k])
                }
            }).collect();
            let quartic = BSpline::of(4,knots(4),q.iter().map(|p| [p[0]/p[3],p[1]/p[3],p[2]/p[3]]).collect(),weights.as_ref().map(|_| q.iter().map(|p| p[3]).collect()),false);
            // Include the ends, points a rounding away from them, and clamping outside.
            for t in [a-1.,a,a.next_up(),a+(b-a)*0.13,a+(b-a)*0.5,b.next_down(),b,b+1.] {
                let (p,d,dd) = cubic.d2(t);
                let (q,e,ee) = quartic.d2(t);
                for (x,y) in [(p,q),(d,e),(dd,ee)] { for k in 0..3 {
                    assert!((x[k]-y[k]).abs() < 2e-11*(1.+y[k].abs()),"at {t}: {x:?} != {y:?}");
                } }
                assert_eq!(cubic.point(t),p);
                assert_eq!(cubic.d1(t),(p,d));
            }
        }
    }
    // Four poles without clamping are not a Bezier segment.
    let s = BSpline::new(3,vec![-3.,-2.,-1.,0.,1.,2.,3.,4.],poles.to_vec()).unwrap();
    for k in 0..3 { close(s.point(0.)[k],(poles[0][k]+4.*poles[1][k]+poles[2][k])/6.); }
}

/// Two polynomial patches bound a unit-square column whose bottom and top both follow
/// z = 3x(1-x). Their boxes overlap even when the columns stand apart. Subdivision may prove
/// separation, but must keep crossings and coincident faces for the ordinary Boolean reader.
#[test]
fn spline_columns_with_overlapping_boxes_keep_their_meetings() {
    use cad_kernel::{boolean::{combined,Op},build::{face,sheet},nurbs::{BSpline,Net},sew::sewn};
    let column = |lo: f64,hi: f64| {
        let x = [0.,0.5,1.];
        let z = [0.,1.5,0.];
        let patch = |du,dv,poles| sheet(Net::of(du,dv,[vec![0.;du+1],vec![1.;du+1]].concat(),[vec![0.;dv+1],vec![1.;dv+1]].concat(),poles,None)).unwrap();
        let mut faces = Vec::new();
        for h in [lo,hi] {
            faces.push(patch(2,1,(0..3).map(|i| vec![[x[i],0.,z[i]+h],[x[i],1.,z[i]+h]]).collect()));
        }
        // The four walls are planes, bounded by the same parabolic edges as the sheets.
        for y in [0.,1.] {
            let curve = |h: f64,reverse: bool| {
                let mut p: Vec<V> = (0..3).map(|i| [x[i],y,z[i]+h]).collect();
                if reverse { p.reverse() }
                ProfileEdge::Spline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],p).unwrap()))
            };
            faces.push(face(&Profile {names:vec![],origin:[0.,y,lo],normal:XZ,loops:vec![vec![
                curve(hi,false),line([1.,y,hi],[1.,y,lo]),curve(lo,true),line([0.,y,lo],[0.,y,hi])]]}).unwrap());
        }
        for x in [0.,1.] {
            faces.push(face(&Profile {names:vec![],origin:[x,0.,lo],normal:[1.,0.,0.],
                loops:vec![poly(&[[x,0.,lo],[x,1.,lo],[x,1.,hi],[x,0.,hi]])]}).unwrap());
        }
        sewn(&faces,1e-8).unwrap()
    };
    let a = column(0.,0.2);
    close(volume(&a),0.2);
    for (lo,expected) in [(0.5,0.4),(0.1,0.3)] {
        let b = column(lo,lo+0.2);
        for (a,b) in [(&a,&b),(&b,&a)] {
            let union = combined(a,b,Op::Union,0.).unwrap();
            union.check(1e-7).unwrap();
            assert!((volume(&union)-expected).abs() < 1e-9);
        }
    }
    // Coincident spline supports are one sheet (`ssi::same`, one net): two columns sharing a sheet
    // are one column, the sheet between them gone. An unresolved enclosure must not discard that
    // meeting and report two separate solids.
    let touching = column(0.2,0.4);
    for (x,y) in [(&a,&touching),(&touching,&a)] {
        let union = combined(x,y,Op::Union,0.).unwrap();
        union.check(1e-7).unwrap();
        assert!((volume(&union)-0.4).abs() < 1e-9,"{}",volume(&union));
        assert_eq!(union.faces().len(),10);
    }
    let b = column(0.1,0.3);
    for op in [Op::Common,Op::Cut] {
        let part = combined(&a,&b,op,0.).unwrap();
        part.check(1e-7).unwrap();
        assert!((volume(&part)-0.1).abs() < 1e-9);
    }
    // The volumes above hold whether or not a pair is proved apart, so the proof is read itself:
    // the separated columns' sheets are proved apart, every two of them, within its budget; no
    // sheet is from one it coincides with, one it crosses, or one nearer than the padding.
    use cad_kernel::{boolean::separated_nets,geom::Surface};
    let nets = |b: &cad_kernel::topo::Brep| -> Vec<std::sync::Arc<Net>> {
        b.faces().iter().filter_map(|f| match &f.surface { Surface::BSpline(_,n) => Some(n.clone()),_ => None }).collect()
    };
    let (below,above) = (nets(&a),nets(&column(0.5,0.7)));
    assert_eq!((below.len(),above.len()),(2,2));
    for s in &below { for t in &above {
        assert!(separated_nets(s,t,4e-7) && separated_nets(t,s,4e-7),"sheets 0.3 apart or more, not proved so");
        assert!(!separated_nets(s,t,1.),"sheets proved farther apart than they are");
    } }
    // `a`'s top sheet is `touching`'s bottom one
    assert!(!separated_nets(&below[1],&nets(&touching)[0],4e-7));
    // the same parabola hung the other way up crosses `a`'s top sheet where 6x(1-x) = 0.7
    let hung = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],[0.,-1.5,0.].iter().enumerate().map(|(i,z)| vec![[0.5*i as f64,0.,z+0.9],[0.5*i as f64,1.,z+0.9]]).collect(),None);
    assert!(!separated_nets(&below[1],&hung,4e-7) && !separated_nets(&hung,&below[1],4e-7));
}

/// **A ball in a paraboloid cup that fits its bottom** (brep-bench's tangent/ball-in-a-paraboloid-cup):
/// the solid paraboloid `x² + y² ≤ 10z`, `z ≤ 5`, its meridian the quadratic Bézier it is, and the
/// ball of radius 5 about `(0, 0, 5)`, its poles on the axis: its curvature at its bottom pole is
/// the cup's at its vertex, so every meridian of the ball runs within the fourth power of the way
/// from that pole of the cup's side (10⁻⁷ a tenth of a unit out). The ball's seam meets the cup's
/// face only at its end, the pole, read in closed form (`query::conic_revolution`) where the
/// general reading saw a whole patch nearly coincide and gave up. Union, common and cut, the cup's
/// seam in the ball's half plane and a quarter turn from it, are their closed forms.
#[test]
fn a_ball_in_a_paraboloid_cup_that_fits_its_bottom() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::sphere;
    use cad_kernel::nurbs::BSpline;
    use cad_kernel::props::area;
    use std::sync::Arc;
    let rim = 50f64.sqrt();
    let ball = sphere([0.,0.,5.],[0.,0.,1.],5.).unwrap();
    for (seam,x,normal) in [("beside the ball's",[1.,0.,0.],[0.,-1.,0.]),("a quarter turn from it",[0.,1.,0.],[1.,0.,0.])] {
        let at = |r: f64,z: f64| [r*x[0],r*x[1],z];
        let bezier = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![at(0.,0.),at(rim/2.,0.),at(rim,5.)]).unwrap();
        let section = Profile {names:vec![],origin:[0.;3],normal,loops:vec![vec![ProfileEdge::Spline(Arc::new(bezier)),
            line(at(rim,5.),at(0.,5.)),line(at(0.,5.),at(0.,0.))]]};
        let cup = revolve(&section,[0.;3],[0.,0.,1.],TAU).unwrap();
        close(volume(&cup),125.*PI);
        for (op,want) in [(Op::Union,625.*PI/3.),(Op::Common,250.*PI/3.),(Op::Cut,125.*PI/3.)] {
            let out = combined(&cup,&ball,op,0.).unwrap_or_else(|e| panic!("the cup's seam {seam}, {op:?}: {e}"));
            out.check(1e-8).unwrap_or_else(|e| panic!("the cup's seam {seam}, {op:?}: {e}"));
            assert!((volume(&out)-want).abs() <= 1e-9*want,"the cup's seam {seam}, {op:?}: {} against {want}",volume(&out));
            if op == Op::Union {
                let a: f64 = out.faces().iter().map(|f| area(&out,f)).sum();
                let side = 50.*PI/3.*(3.*3f64.sqrt()-1.);
                assert!((a-(side+75.*PI)).abs() <= 1e-9*a,"the cup's seam {seam}: area {a} against {}",side+75.*PI);
            }
        }
    }
}

/// **An edge lying in a plane a surface touches round a circle meets it there** (#962's 7): the
/// edge meets the surface only where it meets the plane's meeting with it, so where the search for
/// that root cannot settle it — a double root, the surface touching the plane — the edge is read
/// against the circle in the plane. Two fills at a vane's corner on a spherical crown (R806 about
/// (0, 0, −797)), each a torus's stretch: the one along the vane's side `y = 2` cut by the plane
/// of its end `x = 20` (a spiric section), the one along the end, which touches that plane round
/// its contact circle, kept between `y = ±2`. Each the closed form's (its cut fitted, to 1e-7),
/// and unioned — touching along the vane's upright edge alone — their sum; on `main` refused,
/// the cap's edge against the end's torus read more boxes than any search may.
#[test]
fn a_cap_in_a_plane_a_torus_touches_round_a_circle_meets_it_on_that_circle() {
    use cad_kernel::boolean::{combined,Op};
    use crate::common::rounds::crown_ball;
    let (big,zc,r) = (650_000f64.sqrt(),-797.,2.);
    // a fill's section in its meridian: the corner `k` on the face's plane and the crown, the ball
    // about `b` touching the plane at `p` and the crown at `s`, in the plane with normal `n`
    // through the crown's centre, `x` along the face's plane's normal from it, `up` along z
    // (`h` the face's plane along `x`, the ball on its `side`; angles in the plane from `x`
    // toward z, which is `n × x`)
    let section = |n: V,x: V,h: f64,side: f64| {
        let at = |u: f64,v: f64| -> V { [x[0]*u,x[1]*u,x[2]*u+v+zc] };
        let rho = |u: f64,rad: f64| (rad*rad-u*u).sqrt();
        let (bu,bv) = (h+side*r,rho(h+side*r,big+r));
        let (k,p,s,b,c) = (at(h,rho(h,big)),at(h,bv),at(bu*big/(big+r),bv*big/(big+r)),at(bu,bv),at(0.,0.));
        let angle = |o: V,q: V| { let w = cad_kernel::util::space::sub(q,o); cad_kernel::util::space::dot(w,[0.,0.,1.]).atan2(cad_kernel::util::space::dot(w,x)) };
        let short = |a0: f64,a1: f64| { let d = (a1-a0+PI).rem_euclid(TAU)-PI; [a0.min(a0+d),a0.max(a0+d)] };
        vec![line(k,p),arc(b,r,n,x,Some(short(angle(b,p),angle(b,s)))),arc(c,big,n,x,Some(short(angle(c,s),angle(c,k))))]
    };
    let turned = |edges: Vec<ProfileEdge>,n: V,axis: V,lo: V,hi: V| {
        let ring = revolve(&Profile {names:vec![],origin:[0.,0.,zc],normal:n,loops:vec![edges]},[0.,0.,zc],axis,TAU).unwrap();
        combined(&ring,&block(lo,hi),Op::Common,0.).unwrap()
    };
    // along the side y = 2: its meridian the plane x = 0, the ball on y > 2
    let side = turned(section([1.,0.,0.],[0.,1.,0.],2.,1.),[1.,0.,0.],[0.,1.,0.],[20.,-10.,-5.],[90.,10.,20.]);
    // along the end x = 20: its meridian the plane y = 0, the ball on x < 20
    let end = turned(section([0.,-1.,0.],[1.,0.,0.],20.,-1.),[0.,-1.,0.],[1.,0.,0.],[-5.,-2.,-5.],[30.,2.,20.]);
    let want = [crown_ball(big,true,-2.,r,&|_| (0.,20.),&|_| (0.,90.)),crown_ball(big,true,20.,r,&|_| (0.,-2.),&|_| (0.,2.))];
    for (b,want) in [(&side,want[0]),(&end,want[1])] {
        b.check(1e-8).unwrap();
        assert!((volume(b)-want).abs() <= 1e-7*want,"{} against {want}",volume(b));
    }
    let both = combined(&side,&end,Op::Union,0.).unwrap();
    both.check(1e-8).unwrap();
    crate::common::close(volume(&both),volume(&side)+volume(&end));
}

/// **The band a ball holds is the strip it sweeps** (#962's 7): a vane standing on a plate, its
/// sides arcs of 75 and 79 about (−20, 0) over ±5°, its outer foot filled by a ball of 2 — a ring
/// of the corner's section turned over the 10°, Pappus. The outer side's cylinder comes back round
/// to within 1 of the plate's far edge, 160 away across the plate: no point of the strip the ball
/// sweeps, though nearer that cylinder than the ball's contact on the plate. On `main` the ball
/// was refused as larger than the plate's top can hold.
#[test]
fn a_band_is_the_strip_its_ball_sweeps_not_all_the_face_as_near_the_other() {
    use cad_kernel::boolean::{combined,Op};
    let r = 2.;
    let k = [-20.,0.,0.];
    let at = |rad: f64,deg: f64| -> V { let a = f64::to_radians(deg); [k[0]+rad*a.cos(),rad*a.sin(),0.] };
    let half = 5f64.to_radians();
    // (each arc framed from its far side, so its seam is not on the vane)
    let outline = vec![arc(k,75.,XY,[-1.,0.,0.],Some([PI-half,PI+half])),line(at(75.,5.),at(79.,5.)),
        arc(k,79.,XY,[-1.,0.,0.],Some([PI-half,PI+half])),line(at(79.,-5.),at(75.,-5.))];
    let names = vec![["inner","end1","outer","end0"].map(String::from).to_vec()];
    let vane = prism(&Profile {names,origin:[0.;3],normal:XY,loops:vec![outline]},0.,20.).unwrap();
    let part = combined(&block([-100.,-100.,-10.],[100.,100.,0.]),&vane,Op::Union,0.).unwrap();
    let round = cad_kernel::fillet::roll(&part,at(79.,0.),r,cad_kernel::geom::tolerance(part.size())).unwrap();
    round.piece.check(1e-8).unwrap();
    // (its canal fitted within the bar, a ten-millionth of the boundary)
    let fill = 2.*half*(1.-PI/4.)*r*r*(79.+r*(10.-3.*PI)/(12.-3.*PI));
    assert!((volume(&round.piece)-fill).abs() <= 1e-7*fill,"{} against {fill}",volume(&round.piece));
    let b = rounded(&part,&[at(79.,0.)],r).unwrap();
    b.check(1e-8).unwrap();
    crate::common::close(volume(&b),volume(&part)+volume(&round.piece));
}
/// **A round's piece knows its canal's contacts by construction** (`fillet::canal_given`,
/// `Brep::given`): the canal touches each face it rounds along its contact and nowhere else, so the
/// piece gives the Booleans after it each contact as the canal's whole meeting with that face's
/// surface — here a vane's cylindrical side and the plate's plane — and the body that takes the
/// piece hands them on. Each given curve lies on both its surfaces, to the canal's fit.
#[test]
fn a_rounds_piece_gives_its_canals_contacts() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::geom::Surface;
    let k = [-20.,0.,0.];
    let at = |rad: f64,deg: f64| -> V { let a = f64::to_radians(deg); [k[0]+rad*a.cos(),rad*a.sin(),0.] };
    let half = 5f64.to_radians();
    let outline = vec![arc(k,75.,XY,[-1.,0.,0.],Some([PI-half,PI+half])),line(at(75.,5.),at(79.,5.)),
        arc(k,79.,XY,[-1.,0.,0.],Some([PI-half,PI+half])),line(at(79.,-5.),at(75.,-5.))];
    let names = vec![["inner","end1","outer","end0"].map(String::from).to_vec()];
    let vane = prism(&Profile {names,origin:[0.;3],normal:XY,loops:vec![outline]},0.,20.).unwrap();
    let part = combined(&block([-100.,-100.,-10.],[100.,100.,0.]),&vane,Op::Union,0.).unwrap();
    let tol = cad_kernel::geom::tolerance(part.size());
    let round = cad_kernel::fillet::roll(&part,at(79.,0.),2.,tol).unwrap();
    let given = round.piece.given();
    assert_eq!(given.len(),2,"{} meetings given",given.len());
    let kinds: Vec<&str> = given.iter().map(|g| g.surfaces[1].kind()).collect();
    assert!(kinds.contains(&"plane") && kinds.contains(&"cylinder"),"{kinds:?}");
    for g in given {
        assert!(matches!(g.surfaces[0],Surface::BSpline(..)),"the canal first");
        let [c] = &g.curves[..] else { panic!("{} curves",g.curves.len()) };
        for i in 0..=32 {
            let p = c.point(i as f64/32.);
            for s in &g.surfaces {
                let off = s.implicit(p).abs();
                assert!(off <= tol,"a contact {off:e} off the {}",s.kind());
            }
        }
    }
    let b = combined(&part,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap();
    assert!(given.iter().all(|g| b.given().contains(g)),"the rounded body hands its round's contacts on");
}

/// **A cut through a pole along the seam's meridian** (#962's 7): a ball, its poles on z and its
/// seam the meridian toward +x, unioned with a slab whose face `y = 0` holds both poles — the seam's
/// meridian and the one opposite it, through the north pole. Each piece of the sphere the slab's
/// face bounds runs along that meridian into the pole and out along the other; at the pole the
/// sphere's inverse reads `u` as it likes, and read there as 2π where the half arriving runs at π,
/// the piece was drawn back across itself and taken for a hole ("a sphere has a hole in no
/// piece"); a half's point at a pole now takes the half's own value there. The slab either side
/// of the plane, and across the axis at `x = 0` as before: the ball, the slab, less what they share
/// (the slab's columns `√(25 − x² − y²) + 1` high inside the ball, across `y` in closed form).
#[test]
fn a_cut_through_a_pole_along_the_seams_meridian_parts_the_sphere() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::build::sphere;
    let r = 5f64;
    let ball = sphere([0.;3],[0.,0.,1.],r).unwrap();
    let gauss = crate::common::rounds::gauss_legendre(64);
    // what of the slab x in [x0, x1], y in [y0, y1], z in [−1, 6] lies in the ball
    let shared = |[x0,x1]: [f64;2],[y0,y1]: [f64;2]| gauss.iter().map(|&(t,w)| {
        let x = x0+0.5*(x1-x0)*(1.+t);
        let a2 = r*r-x*x;
        let f = |y: f64| 0.5*(y*(a2-y*y).sqrt()+a2*(y/a2.sqrt()).asin());
        w*(f(y1)-f(y0)+(y1-y0))
    }).sum::<f64>()*0.5*(x1-x0);
    for (lo,hi) in [([-2.,0.,-1.],[2.,1.,6.]),([-2.,-1.,-1.],[2.,0.,6.]),([0.,-1.,-1.],[1.,1.,6.])] {
        let both = combined(&ball,&block(lo,hi),Op::Union,0.).unwrap_or_else(|e| panic!("{lo:?}: {e}"));
        both.check(1e-9).unwrap();
        let slab = (hi[0]-lo[0])*(hi[1]-lo[1])*7.;
        crate::common::close(volume(&both),4.*PI*r.powi(3)/3.+slab-shared([lo[0],hi[0]],[lo[1],hi[1]]));
    }
}

/// **A face's measures cut where its uses cross its net's knot lines** (#880 T1f,
/// `props::crossings`), with no sweep: the plane `z = 1` read through a net linear in each way,
/// `S(u, v) = (x(u), v, 1)`, its `u` knots three hundred crowded toward the middle (as the tube
/// road's graded nets crowd toward a pinch) and `x` bent at every one of them, and the face over the
/// triangle `v ≤ u` — its diagonal's pcurve one long line across every knot line, its edge's curve
/// the chord (the measures are read in the face's parameters, through its pcurves). `G`, gathered
/// along `u`, is then linear between knots and bent at each, so a rule read over the diagonal
/// whole misses (uncut, both read 1.2e-10 off, settled in 25 s); cut at each crossing, its area
/// and its flux are the closed form's, `x(1) − ∫₀¹ x(u) du`, the trapezoids of `x` summed exactly
/// (4e-16 off, in a second).
#[test]
fn a_faces_measures_are_cut_at_its_nets_knot_lines() {
    use cad_kernel::geom::Curve;
    use cad_kernel::nurbs::{BSpline,Net};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,Pcurve};
    use std::sync::Arc;
    let n = 150;
    let mut ks: Vec<f64> = (0..=2*n).map(|k| { let s = (k as f64-n as f64)/n as f64; 0.5+0.5*s*s.abs().powi(2) }).collect();
    ks[0] = 0.;
    ks[2*n] = 1.;
    // (a zigzag of a third of the knots' spacing on a parabola: `x` rising, its rate jumping by
    // the rate itself at every knot)
    let x: Vec<f64> = ks.iter().enumerate().map(|(k,&u)| {
        let gap = if k == 0 { ks[1]-ks[0] } else if k == 2*n { ks[k]-ks[k-1] } else { (ks[k+1]-ks[k]).min(ks[k]-ks[k-1]) };
        u+0.5*u*u+if k % 2 == 0 { gap/3. } else { -gap/3. }
    }).collect();
    let mut uknots = vec![0.];
    uknots.extend(ks.iter().copied());
    uknots.push(1.);
    let net = Net::of(1,1,uknots,vec![0.,0.,1.,1.],x.iter().map(|&xi| vec![[xi,0.,1.],[xi,1.,1.]]).collect(),None);
    net.check().unwrap();
    let surface = cad_kernel::geom::Surface::BSpline(cad_kernel::geom::Frame::WORLD,Arc::new(net));
    let line = |p: [f64;3],q: [f64;3]| BSpline::of(1,vec![0.,0.,1.,1.],vec![p,q],None,false);
    let mut ed = Brep::editor();
    let (o,r,t) = (ed.vertex([x[0],0.,1.]),ed.vertex([x[2*n],0.,1.]),ed.vertex([x[2*n],1.,1.]));
    // (each edge with its curve, its ends and its pcurve, `[0, 1]` both)
    let mut uses = Vec::new();
    for (v,(p,q),(pp,qq),reversed) in [([o,r],([x[0],0.,1.],[x[2*n],0.,1.]),([0.,0.,0.],[1.,0.,0.]),false),
        ([r,t],([x[2*n],0.,1.],[x[2*n],1.,1.]),([1.,0.,0.],[1.,1.,0.]),false),
        ([o,t],([x[0],0.,1.],[x[2*n],1.,1.]),([0.,0.,0.],[1.,1.,0.]),true)] {
        let edge = ed.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(line(p,q)))),[0.,1.],v);
        uses.push(Coedge {edge,reversed,pcurve:Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(line(pp,qq)))))});
    }
    ed.face(Face {surface,reversed:false,loops:vec![uses],name:"triangle".into()});
    let b = ed.finish();
    let integral: f64 = (0..2*n).map(|k| 0.5*(x[k]+x[k+1])*(ks[k+1]-ks[k])).sum();
    let want = x[2*n]-integral;
    let measured = |b: &Brep| (cad_kernel::props::area(b,&b.faces()[0]),
        cad_kernel::props::terms(b,0).iter().flatten().map(|t| t.0+t.1).sum::<f64>());
    let (area,flux) = measured(&b);
    assert!((area/want-1.).abs() <= 1e-12,"the area {area}, the closed form's {want}: {:e} apart",area-want);
    assert!((flux/want-1.).abs() <= 1e-12,"the flux {flux}, the closed form's {want}: {:e} apart",flux-want);
    // the hypotenuse straight in space instead, the plane's meeting with the upright plane through
    // it, traced, and inverted onto the net (`Pcurve::Inverse`): its preimage crosses every knot
    // line too, and the face is the triangle, half of `x(1) − x(0)`. A traced use is read by its
    // distance along its chord in space (`along_trace`), where `G dv` follows the surface rather
    // than its parameters, so it takes no cut: uncut, 0 and 4e-16 off
    let (p,q) = (b.vertices()[o.index()].p,b.vertices()[t.index()].p);
    let d = [(q[0]-p[0])/(q[0]-p[0]).hypot(q[1]-p[1]),(q[1]-p[1])/(q[0]-p[0]).hypot(q[1]-p[1]),0.];
    let upright = cad_kernel::geom::Surface::Plane(cad_kernel::geom::Frame {o:p,x:d,y:[0.,0.,1.],z:[d[1],-d[0],0.]});
    let pts: Vec<[f64;3]> = (0..=64).map(|k| { let f = k as f64/64.; [p[0]+(q[0]-p[0])*f,p[1]+(q[1]-p[1])*f,1.] }).collect();
    let traced = cad_kernel::geom::Traced::new(b.faces()[0].surface.clone(),upright,pts,false);
    let mut f0 = b.faces()[0].clone();
    f0.loops[0][2].pcurve = Pcurve::Inverse {a:[0.,0.],b:[1.,1.]};
    let mut ed = b.edit();
    ed.replace_edge(EdgeId(2),EdgeCurve::Curve(Curve::Traced(Arc::new(traced))),[0.,64.],[o,t]);
    ed.set_face(FaceId(0),f0);
    let b = ed.finish();
    let want = 0.5*(x[2*n]-x[0]);
    let (area,flux) = measured(&b);
    assert!((area/want-1.).abs() <= 1e-12,"along the trace, the area {area}, the closed form's {want}: {:e} apart",area-want);
    assert!((flux/want-1.).abs() <= 1e-12,"along the trace, the flux {flux}, the closed form's {want}: {:e} apart",flux-want);
}

/// What the cell gates build their faces from: a clamped cubic knot vector over `[a, b]` of `n` spans,
/// graded (`grade` of 0 uniform, toward 1 crowded at the middle), a net's poles from the polar forms
/// of `1`, `t` and `t²` at each pole's knots (so a polynomial of degree 2 in each parameter is the
/// net exactly), and a face of loops of curves in the parameters, each its own edge.
pub(crate) mod cells {
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::nurbs::{BSpline,Net};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
    use std::sync::Arc;
    pub fn knots(a: f64,b: f64,n: usize,grade: f64) -> Vec<f64> {
        let mut k = vec![a;3];
        k.extend((0..=n).map(|i| { let s = 2.*i as f64/n as f64-1.; if i == n { b } else { a+(b-a)*(0.5+0.5*((1.-grade)*s+grade*s*s.abs())) } }));
        k.extend([b;3]);
        k
    }
    /// The polar forms of `t` and `t²` at pole `i`'s knots.
    pub fn polar(k: &[f64],i: usize) -> (f64,f64) {
        let t = &k[i+1..=i+3];
        ((t[0]+t[1]+t[2])/3.,(t[0]*t[1]+t[0]*t[2]+t[1]*t[2])/3.)
    }
    /// The net of `f(t, t², s, s²)` (each coordinate bilinear in `(1, t, t²)` and `(1, s, s²)`), its
    /// weights all `w` where given.
    pub fn net(ku: Vec<f64>,kv: Vec<f64>,f: impl Fn(f64,f64,f64,f64) -> [f64;3],w: Option<f64>) -> Net {
        let (nu,nv) = (ku.len()-4,kv.len()-4);
        let poles = (0..nu).map(|i| { let (t,tt) = polar(&ku,i); (0..nv).map(|j| { let (s,ss) = polar(&kv,j); f(t,tt,s,ss) }).collect() }).collect();
        let net = Net::of(3,3,ku,kv,poles,w.map(|w| vec![vec![w;nv];nu]));
        net.check().unwrap();
        net
    }
    pub fn line(p: [f64;2],q: [f64;2]) -> Curve {
        Curve::BSpline(Arc::new(BSpline::of(1,vec![0.,0.,1.,1.],vec![[p[0],p[1],0.],[q[0],q[1],0.]],None,false)))
    }
    pub fn circle(c: [f64;2],r: f64) -> Curve { Curve::Circle(Frame {o:[c[0],c[1],0.],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,1.]},r) }
    /// A face of `surface` bounded by `loops`, each a list of curves in its parameters (a circle's
    /// over `[0, 2π]`, a line's over `[0, 1]`), run forward or reversed; a curve of nought length in
    /// space (`degenerate`) is a pole's edge.
    pub fn face(surface: Surface,loops: Vec<Vec<(Curve,bool,bool)>>) -> Brep {
        let mut b = Brep::editor();
        let mut ls = Vec::new();
        for l in loops {
            let mut uses = Vec::new();
            for (c,reversed,degenerate) in l {
                let t = if matches!(c,Curve::Circle(..)) { [0.,std::f64::consts::TAU] } else { [0.,1.] };
                let (p,q) = (c.point(t[0]),c.point(t[1]));
                let v = [b.vertex(p),b.vertex(q)];
                let pcurve = match &c { Curve::BSpline(_) if degenerate => Pcurve::Line {a:[p[0],p[1]],b:[q[0],q[1]]},_ => Pcurve::Curve(Arc::new(c.clone())) };
                let edge = b.edge(if degenerate { EdgeCurve::Degenerate } else { EdgeCurve::Curve(c) },t,v);
                uses.push(Coedge {edge,reversed,pcurve});
            }
            ls.push(uses);
        }
        b.face(Face {surface,reversed:false,loops:ls,name:"cells".into()});
        b.finish()
    }
    pub fn surface(net: Net) -> Surface { Surface::BSpline(Frame::WORLD,Arc::new(net)) }
    /// The area and the flux of `b`'s face, and the integrand's reads its area took (counted
    /// under a context of its own, `Counts::reads`).
    pub fn measured(b: &Brep) -> (f64,f64,u64) {
        let counted = cad_kernel::Context::new();
        let area = counted.run(|| cad_kernel::props::area(b,&b.faces()[0]));
        let reads = counted.counts().reads();
        (area,cad_kernel::props::terms(b,0).iter().flatten().map(|t| t.0+t.1).sum(),reads)
    }
}

/// **A face an edge of which is one point of space along a bent curve is measured whole** (#1729):
/// the sheet `(w, u w, 1)`, `w = 1 − u − v²`, is one point all along `u = 1 − v²`, and the face
/// between that curve, `u = 0` and `v = ½` covers `∬ 2 v w du dv = (¾)³/6 = 9/128` of its plane: its
/// area, and at the height one its flux. The curve closes the loop in the parameters as a straight one
/// does, and left out of the integrals round it (it was no line) both read short.
#[test]
fn a_point_edge_drawn_by_a_curve_is_measured() {
    use cad_kernel::geom::Curve;
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
    use std::sync::Arc;
    let surface = cells::surface(cells::net(vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![0.,0.,0.,0.,1.,1.,1.,1.],
        |u,uu,_,vv| [1.-u-vv,u-uu-u*vv,1.],None));
    let bent = cad_kernel::nurbs::BSpline::new(2,vec![0.5,0.5,0.5,1.,1.,1.],vec![[0.75,0.5,0.],[0.5,0.75,0.],[0.,1.,0.]]).unwrap();
    assert!((bent.d2(0.7).0[0]-0.51).abs() < 1e-15,"the curve is u = 1 − v²");
    let mut b = Brep::editor();
    let v = [[0.,0.5],[0.75,0.5],[0.,1.]].map(|q| b.vertex(surface.point(q)));
    let mut side = |p: [f64;2],q: [f64;2],v: [cad_kernel::VertexId;2]| {
        // (the face's own point along the side, a cubic of its parameter at most: four points give it)
        let at = |x: f64| surface.point([p[0]+(q[0]-p[0])*x,p[1]+(q[1]-p[1])*x]);
        let [a,m,n,z] = [0.,1./3.,2./3.,1.].map(at);
        let pole = |k: [f64;4]| std::array::from_fn(|i| k[0]*a[i]+k[1]*m[i]+k[2]*n[i]+k[3]*z[i]);
        let poles = vec![a,pole([-5./6.,3.,-1.5,1./3.]),pole([1./3.,-1.5,3.,-5./6.]),z];
        let c = cad_kernel::nurbs::BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles).unwrap();
        Coedge {edge:b.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(c))),[0.,1.],v),reversed:false,pcurve:Pcurve::Line {a:p,b:q}}
    };
    let (low,left) = (side([0.,0.5],[0.75,0.5],[v[0],v[1]]),side([0.,1.],[0.,0.5],[v[2],v[0]]));
    let point = b.edge(EdgeCurve::Degenerate,[0.5,1.],[v[1],v[2]]);
    let bent = Coedge {edge:point,reversed:false,pcurve:Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(bent))))};
    b.face(Face {surface,reversed:false,loops:vec![vec![low,bent,left]],name:"lens".into()});
    let (area,flux,_) = cells::measured(&b.finish());
    // (the area's integrand is a length, bent where the sheet collapses, along the curve itself: its
    // rule reads 3.6e-9 short there)
    assert!((area-9./128.).abs() < 1e-8,"area {area}");
    assert!((flux.abs()-9./128.).abs() < 1e-13,"flux {flux}");
}

/// **A face's area and flux on a net read cell by cell** (#880): Green's theorem taken from the
/// left knot line of each stretch's strip, the strips' columns gathered once along `v`
/// (`props::Cells`), against closed forms, each to 1e-12 of itself — the rules' own accuracy, as
/// the knot lines' gate holds them.  The paraboloid `z = (x² + y²)/2` on a graded cubic net over
/// `[−1, 1]²`, an annulus of it (a circle with a circle's hole): area `(2π/3)((1 + R²)^{3/2} − (1 +
/// r²)^{3/2})`, flux `−π (R⁴ − r⁴)/4` (`X·(S_u × S_v) = −(x² + y²)/2`) — the polynomial net's flux
/// by its table, a rational one's (the same net, its weights all 2) cell by cell too.
#[test]
fn a_nets_face_is_read_cell_by_cell() {
    use std::f64::consts::PI;
    let paraboloid = |n: usize,m: usize,w: Option<f64>| cells::net(cells::knots(-1.,1.,n,0.4),cells::knots(-1.,1.,m,0.3),
        |t,_,s,_| [t,s,0.],w);
    let paraboloid = move |n: usize,m: usize,w: Option<f64>| {
        let mut net = paraboloid(n,m,w);
        let (ku,kv) = (net.uknots.clone(),net.vknots.clone());
        for (i,row) in net.poles.iter_mut().enumerate() {
            for (j,p) in row.iter_mut().enumerate() { p[2] = (cells::polar(&ku,i).1+cells::polar(&kv,j).1)/2. }
        }
        net
    };
    let (big,small) = (0.9,0.35);
    let annulus = |net: cad_kernel::nurbs::Net| cells::face(cells::surface(net),
        vec![vec![(cells::circle([0.,0.],big),false,false)],vec![(cells::circle([0.,0.],small),true,false)]]);
    let area = 2.*PI/3.*((1.+big*big).powf(1.5)-(1.+small*small).powf(1.5));
    let flux = -PI*(big.powi(4)-small.powi(4))/4.;
    for w in [None,Some(2.)] {
        let (a,f,_) = cells::measured(&annulus(paraboloid(64,48,w)));
        assert!((a/area-1.).abs() <= 1e-12,"weights {w:?}: the area {a}, the closed form's {area}: {:e} apart",a-area);
        assert!((f/flux-1.).abs() <= 1e-12,"weights {w:?}: the flux {f}, the closed form's {flux}: {:e} apart",f-flux);
    }
    // the cost: the knots doubled each way under the same face, the reads grow as the cells the
    // face covers (twice as many each way), not as their square
    let reads: Vec<u64> = [(32,24),(64,24),(64,48)].iter().map(|&(n,m)| cells::measured(&annulus(paraboloid(n,m,None))).2).collect();
    assert!(reads[1] as f64 <= 2.*reads[0] as f64 && reads[2] as f64 <= 2.*reads[1] as f64,
        "the reads {reads:?}, the knots doubled in u then in v: more than twice as many each time");
    // and a sheet folded inside its cells, `(x, y) = (u², v)` on a net whose knots stand a third of a
    // span off the fold `u = 0`, `|S_u × S_v| = 2|u|` kinked there across the face: the reads still
    // grow as the cells (the crossed forward member's face trimmed at its cuspidal edge, which read
    // 1.23e9 times while a cell's rules refined without bound, is held by the probe, not here: this
    // fold does not draw that refinement out)
    let folded = |n: usize,m: usize| {
        let h = 2./n as f64;
        let net = cells::net(cells::knots(-1.+h/3.,1.+h/3.,n,0.),cells::knots(-1.,1.,m,0.),|_,tt,s,_| [tt,s,0.],None);
        let p = [[-0.5,-0.6],[0.7,-0.6],[0.7,0.5],[-0.5,0.5]];
        cells::face(cells::surface(net),vec![(0..4).map(|i| (cells::line(p[i],p[(i+1)%4]),false,false)).collect()])
    };
    let reads: Vec<u64> = [(32,24),(64,24),(64,48)].iter().map(|&(n,m)| cells::measured(&folded(n,m)).2).collect();
    assert!(reads[1] as f64 <= 2.*reads[0] as f64 && reads[2] as f64 <= 2.*reads[1] as f64,
        "the folded sheet's reads {reads:?}, the knots doubled in u then in v: more than twice as many each time");
}

/// **A net's area read on every core is one thread's, to the bit** (`props::Cells`): a strip's
/// whole cells along `v` are read side by side where they are many, each as one thread reads it,
/// and the integrand's reads the workers made are counted as the caller's (`Counts::reads`, under
/// the context they run under).  The
/// annulus of the paraboloid read here and on a worker of `par::indices` (one thread there,
/// `par::threads`) gives the same area and flux to the bit, and the same reads; a rational net's
/// too.  Each node across a column is read off its basis kept from the column's first node along
/// (`Net::basis`, `Net::d1_by`), `Surface::d1`'s very bits, and a polynomial net's area off its
/// rates alone (`Net::rates_by`): the face's measures are the ones every node read afresh gave.
#[test]
fn a_nets_area_read_on_every_core_is_one_threads() {
    let paraboloid = |n: usize,m: usize,w: Option<f64>| {
        let mut net = cells::net(cells::knots(-1.,1.,n,0.4),cells::knots(-1.,1.,m,0.3),|t,_,s,_| [t,s,0.],w);
        let (ku,kv) = (net.uknots.clone(),net.vknots.clone());
        for (i,row) in net.poles.iter_mut().enumerate() {
            for (j,p) in row.iter_mut().enumerate() { p[2] = (cells::polar(&ku,i).1+cells::polar(&kv,j).1)/2. }
        }
        net
    };
    for w in [None,Some(2.)] {
        let b = cells::face(cells::surface(paraboloid(96,64,w)),
            vec![vec![(cells::circle([0.,0.],0.9),false,false)],vec![(cells::circle([0.,0.],0.35),true,false)]]);
        let here = cells::measured(&b);
        let there = cad_kernel::util::par::indices(2,|_| cells::measured(&b)).remove(0);
        assert_eq!((here.0.to_bits(),here.1.to_bits()),(there.0.to_bits(),there.1.to_bits()),
            "weights {w:?}: the area and flux {:?} on every core, {:?} on one thread",(here.0,here.1),(there.0,there.1));
        assert_eq!(here.2,there.2,"weights {w:?}: {} reads on every core, {} on one thread",here.2,there.2);
    }
}

/// **A polygon with a hole on a net, its sides along knot lines** (#880): `z = x²/2` on a cubic
/// net of uniform knots (`1/64`s of `[−1, 1]`), a pentagon two of whose sides lie on a `u` and a
/// `v` knot line, a square hole likewise; the area `∬ √(1 + x²)` and the flux `∬ −x²/2` read round
/// the polygon's sides in closed form (`∮ Φ(x) dy`, `Φ′` the integrand), to 1e-12 of themselves.
/// And a pole's edge: the triangle `(u, v(1 − u))` of the plane `z = x/3 + y/4 + 1/2`, its side
/// `u = 1` a row of poles in one point, read along `v` like any other use — its `G` from the last
/// strip's knot is not nought — area `√(1 + 1/9 + 1/16)/2`, flux `1/4`; and a triangle inside
/// one cell of the net, no knot line crossed, its area `√(1 + 1/9 + 1/16) ∬ (1 − u)`.
#[test]
fn a_polygon_on_a_net_is_read_cell_by_cell() {
    let net = |w: Option<f64>| cells::net(cells::knots(-1.,1.,128,0.),cells::knots(-1.,1.,96,0.),|t,tt,s,_| [t,s,tt/2.],w);
    let outer = [[-0.75,-0.5],[0.5,-0.5],[0.875,0.2],[0.5,0.75],[-0.75,0.75]];
    let hole = [[-0.25,0.],[0.25,0.],[0.25,0.3],[-0.25,0.3]];
    let poly = |p: &[[f64;2]],reversed: bool| -> Vec<(cad_kernel::geom::Curve,bool,bool)> {
        let mut l: Vec<_> = (0..p.len()).map(|k| (cells::line(p[k],p[(k+1)%p.len()]),reversed,false)).collect();
        if reversed { l.reverse() }
        l
    };
    // `∮ Φ(x) dy` round a polygon, side by side, `∫Φ` its antiderivative
    let around = |p: &[[f64;2]],phi: &dyn Fn(f64) -> f64,int: &dyn Fn(f64) -> f64| -> f64 {
        (0..p.len()).map(|k| { let (a,b) = (p[k],p[(k+1)%p.len()]);
            if a[0] == b[0] { phi(a[0])*(b[1]-a[1]) } else { (b[1]-a[1])/(b[0]-a[0])*(int(b[0])-int(a[0])) } }).sum()
    };
    let phi = |x: f64| (x*(1.+x*x).sqrt()+x.asinh())/2.;
    let int_phi = |x: f64| ((1.+x*x).powf(1.5)/3.+x*x.asinh()-(1.+x*x).sqrt())/2.;
    let area = around(&outer,&phi,&int_phi)-around(&hole,&phi,&int_phi);
    let flux = around(&outer,&|x| -x.powi(3)/6.,&|x| -x.powi(4)/24.)-around(&hole,&|x| -x.powi(3)/6.,&|x| -x.powi(4)/24.);
    for w in [None,Some(2.)] {
        let (a,f,_) = cells::measured(&cells::face(cells::surface(net(w)),vec![poly(&outer,false),poly(&hole,true)]));
        assert!((a/area-1.).abs() <= 1e-12,"weights {w:?}: the area {a}, the closed form's {area}: {:e} apart",a-area);
        assert!((f/flux-1.).abs() <= 1e-12,"weights {w:?}: the flux {f}, the closed form's {flux}: {:e} apart",f-flux);
    }
    // the triangle with its pole: `x = u`, `y = v (1 − u)`, bilinear, so `v t` at each pole's
    // knots the product of its polar forms
    let plane = |w: Option<f64>| cells::net(cells::knots(0.,1.,40,0.2),cells::knots(0.,1.,24,0.),
        |t,_,s,_| { let y = s*(1.-t); [t,y,t/3.+y/4.+0.5] },w);
    let tilt = (1.+1./9.+1./16f64).sqrt();
    for w in [None,Some(2.)] {
        let tri = cells::face(cells::surface(plane(w)),vec![vec![(cells::line([0.,0.],[1.,0.]),false,false),
            (cells::line([1.,0.],[1.,1.]),false,true),(cells::line([1.,1.],[0.,1.]),false,false),(cells::line([0.,1.],[0.,0.]),false,false)]]);
        let (a,f,_) = cells::measured(&tri);
        assert!((a/(tilt/2.)-1.).abs() <= 1e-12,"weights {w:?}: the pole's triangle's area {a}, the closed form's {}",tilt/2.);
        assert!((f/0.25-1.).abs() <= 1e-12,"weights {w:?}: the pole's triangle's flux {f}, the closed form's 0.25");
        // inside one cell (`u` in the strip from 0.5, `v` in the 13th span of 24)
        let k = cells::knots(0.,1.,40,0.2)[23];
        let (h,v0) = (1e-3,12.2/24.);
        let p = [[k+h,v0],[k+3.*h,v0],[k+h,v0+0.02]];
        let one = cells::face(cells::surface(plane(w)),vec![(0..3).map(|i| (cells::line(p[i],p[(i+1)%3]),false,false)).collect()]);
        let want = tilt*(2.*h*0.02/2.)*(1.-(p[0][0]+p[1][0]+p[2][0])/3.);
        let (a,_,_) = cells::measured(&one);
        assert!((a/want-1.).abs() <= 1e-12,"weights {w:?}: inside one cell, the area {a}, the closed form's {want}");
    }
}

/// **A net's face reaching the net's fold is measured by edges standing off it** (#880): the
/// tangents of the twisted cubic `c = (v, v², v³)`, `S = c + u c′`, one polynomial patch over `u` in
/// `[−0.37, 1]`, folded along `u = 0` where `S_u` and `S_v` are both `c′`; the triangle of its
/// parameters with a corner on the fold at `(0, 1/2)` and a side `u = 1`. `S·(S_u × S_v) = 2 u v³`,
/// so its flux is 2/15. Each edge the cubic the side makes, set 1e-7 off the sheet and inverted onto
/// it, as a file's are: beside the fold its feet stand `e / κ` off along the fold's way, which
/// gathering from the face's middle weighed whole.
#[test]
fn a_nets_face_reaching_its_fold_is_measured_by_edges_off_it() {
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
    use std::sync::Arc;
    let at = |u: f64,v: f64| [v+u,v*v+2.*u*v,v.powi(3)+3.*u*v*v];
    // (its poles: linear in `u`, and in `v` the cubic through four of its points)
    let (u0,u1) = (-0.37,1.);
    let third = [0.,1./3.,2./3.,1.];
    let row = |u: f64| cad_kernel::nurbs::interpolate(&third.map(|v| at(u,v)),&third,3).unwrap().poles.clone();
    let net = cad_kernel::nurbs::Net::of(1,3,vec![u0,u0,u1,u1],vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![row(u0),row(u1)],None);
    net.check().unwrap();
    let off = 1e-7;
    let p = [[0.,0.5],[1.,0.],[1.,1.]];
    for way in [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.],[0.,0.,-1.]] {
        let mut b = Brep::editor();
        let uses = (0..3).map(|k| {
            let (q,r) = (p[k],p[(k+1)%3]);
            let pts = third.map(|t| { let x = at(q[0]+t*(r[0]-q[0]),q[1]+t*(r[1]-q[1])); std::array::from_fn(|i| x[i]+off*way[i]) });
            let c = Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&third,3).unwrap()));
            let v = [b.vertex(pts[0]),b.vertex(pts[3])];
            let edge = b.edge(EdgeCurve::Curve(c),[0.,1.],v);
            Coedge {edge,reversed:false,pcurve:Pcurve::Inverse {a:q,b:r}}
        }).collect();
        b.face(Face {surface:Surface::BSpline(Frame::WORLD,Arc::new(net.clone())),reversed:false,loops:vec![uses],name:"fold".into()});
        let (_,flux,_) = cells::measured(&b.finish());
        assert!((flux-2./15.).abs() <= 10.*off,"edges off along {way:?}: the flux {flux}, the closed form's 2/15: {:e} apart",flux-2./15.);
    }
}

/// **A net's face reaching its fold at two places is measured from a line through both** (#880):
/// the twisted cubic's tangents again, `γ(v) + (u − 2v) γ'(v)`, so that the fold is the line `u = 2v`,
/// and a face on one side of it with two corners on it, at `v = 1/5` and `4/5`, their `u` 1.2 apart —
/// a line `u` constant through either stands that far from the other.  The flux is
/// `∬ 2 (u − 2v) v³`, the edges 1e-7 off the sheet as above.
#[test]
fn a_nets_face_reaching_two_folds_is_measured_from_a_line_through_both() {
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
    use std::sync::Arc;
    // (`w` the way along the tangent from the fold: `u = 2v + w`)
    let at = |w: f64,v: f64| [v+w,v*v+2.*w*v,v.powi(3)+3.*w*v*v];
    let (u0,u1) = (-0.37,3.1);
    let third = [0.,1./3.,2./3.,1.];
    let row = |u: f64| cad_kernel::nurbs::interpolate(&third.map(|v| at(u-2.*v,v)),&third,3).unwrap().poles.clone();
    let net = cad_kernel::nurbs::Net::of(1,3,vec![u0,u0,u1,u1],vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![row(u0),row(u1)],None);
    net.check().unwrap();
    let off = 1e-7;
    let p = [[0.,0.2],[1.,0.],[1.,1.],[0.,0.8],[0.6,0.5]];
    // `∬ 2 w v³ = ∮ w² v³ dv`, a quintic along a side: three Gauss nodes
    let gauss = [(0.5-0.15f64.sqrt(),5./18.),(0.5,4./9.),(0.5+0.15f64.sqrt(),5./18.)];
    let want: f64 = (0..p.len()).map(|k| { let (q,r) = (p[k],p[(k+1)%p.len()]);
        gauss.iter().map(|(t,c)| { let (w,v) = (q[0]+t*(r[0]-q[0]),q[1]+t*(r[1]-q[1])); c*w*w*v.powi(3)*(r[1]-q[1]) }).sum::<f64>() }).sum();
    for way in [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.],[0.,0.,-1.]] {
        let mut b = Brep::editor();
        let corners = p.map(|q| { let x = at(q[0],q[1]); b.vertex(std::array::from_fn(|i| x[i]+off*way[i])) });
        let uses = (0..p.len()).map(|k| {
            let n = (k+1)%p.len();
            let (q,r) = (p[k],p[n]);
            let pts = third.map(|t| { let x = at(q[0]+t*(r[0]-q[0]),q[1]+t*(r[1]-q[1])); std::array::from_fn(|i| x[i]+off*way[i]) });
            let c = Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&third,3).unwrap()));
            let edge = b.edge(EdgeCurve::Curve(c),[0.,1.],[corners[k],corners[n]]);
            Coedge {edge,reversed:false,pcurve:Pcurve::Inverse {a:[q[0]+2.*q[1],q[1]],b:[r[0]+2.*r[1],r[1]]}}
        }).collect();
        b.face(Face {surface:Surface::BSpline(Frame::WORLD,Arc::new(net.clone())),reversed:false,loops:vec![uses],name:"fold".into()});
        let (_,flux,_) = cells::measured(&b.finish());
        eprintln!("{way:?}: {:e}",flux-want);
        assert!((flux-want).abs() <= 10.*off,"edges off along {way:?}: the flux {flux}, the closed form's {want}: {:e} apart",flux-want);
    }
}

/// **A net creased at its knots read cell by cell** (#880): `z = x²/2 + |x|/2` on a cubic net of
/// uniform knots (`1/64`s of `[−1, 1]`), the knot `x = 0` of multiplicity three, the net joined in
/// value only there (`S_u` jumps across it); the pentagon with its square hole of
/// `a_polygon_on_a_net_is_read_cell_by_cell` across the crease. Each cell's rule reads its own
/// span's side of a knot line (its nodes inside it), so `Cells` reads a creased net as it reads a
/// smooth one; area `∬ √(1 + (x ± 1/2)²)` and flux `∬ −x²/2` in closed form, round the polygon's
/// sides (`Φ` the area integrand's antiderivative in `x`, continuous across the crease), to 1e-12
/// of themselves — the polynomial net's flux by its table, the rational one's (weights 2) cell by
/// cell.
#[test]
fn a_creased_net_is_read_cell_by_cell() {
    let c = 0.5;
    let mut ku = cells::knots(-1.,1.,128,0.);
    let zero = ku.iter().position(|&k| k == 0.).unwrap();
    ku.splice(zero..zero,[0.,0.]);
    let kv = cells::knots(-1.,1.,96,0.);
    let net = |w: Option<f64>| {
        let (nu,nv) = (ku.len()-4,kv.len()-4);
        // (each pole's knots on one side of the crease: its window's sum says which)
        let poles = (0..nu).map(|i| { let (t,tt) = cells::polar(&ku,i); let side = (ku[i+1]+ku[i+2]+ku[i+3]).signum();
            (0..nv).map(|j| [t,cells::polar(&kv,j).0,tt/2.+c*side*t]).collect() }).collect();
        let net = cad_kernel::nurbs::Net::of(3,3,ku.clone(),kv.clone(),poles,w.map(|w| vec![vec![w;nv];nu]));
        net.check().unwrap();
        net
    };
    let outer = [[-0.75,-0.5],[0.5,-0.5],[0.875,0.2],[0.5,0.75],[-0.75,0.75]];
    let hole = [[-0.25,0.],[0.25,0.],[0.25,0.3],[-0.25,0.3]];
    let poly = |p: &[[f64;2]],reversed: bool| -> Vec<(cad_kernel::geom::Curve,bool,bool)> {
        let mut l: Vec<_> = (0..p.len()).map(|k| (cells::line(p[k],p[(k+1)%p.len()]),reversed,false)).collect();
        if reversed { l.reverse() }
        l
    };
    let around = |p: &[[f64;2]],phi: &dyn Fn(f64) -> f64,int: &dyn Fn(f64) -> f64| -> f64 {
        (0..p.len()).map(|k| { let (a,b) = (p[k],p[(k+1)%p.len()]);
            if a[0] == b[0] { phi(a[0])*(b[1]-a[1]) } else { (b[1]-a[1])/(b[0]-a[0])*(int(b[0])-int(a[0])) } }).sum()
    };
    let f1 = |x: f64| (x*(1.+x*x).sqrt()+x.asinh())/2.;
    let i1 = |x: f64| ((1.+x*x).powf(1.5)/3.+x*x.asinh()-(1.+x*x).sqrt())/2.;
    let sgn = |x: f64| if x < 0. { -1. } else { 1. };
    let phi = |x: f64| f1(x+c*sgn(x))-f1(c)*sgn(x);
    let int_phi = |x: f64| i1(x+c*sgn(x))-f1(c)*x.abs();
    let area = around(&outer,&phi,&int_phi)-around(&hole,&phi,&int_phi);
    let flux = around(&outer,&|x| -x.powi(3)/6.,&|x| -x.powi(4)/24.)-around(&hole,&|x| -x.powi(3)/6.,&|x| -x.powi(4)/24.);
    for w in [None,Some(2.)] {
        let (a,f,_) = cells::measured(&cells::face(cells::surface(net(w)),vec![poly(&outer,false),poly(&hole,true)]));
        assert!((a/area-1.).abs() <= 1e-12,"weights {w:?}: the creased area {a}, the closed form's {area}: {:e} apart",a-area);
        assert!((f/flux-1.).abs() <= 1e-12,"weights {w:?}: the creased flux {f}, the closed form's {flux}: {:e} apart",f-flux);
    }
}

/// **A torus as a rational net, read across its seams** (#880): the circle as a rational quadratic,
/// its knots put in to 40 spans, the torus its revolution (`R = 2`, `r = 0.6`), the face its whole
/// chart — its loop the domain's sides, each seam used once either way; the area `4π² R r` and the
/// flux `3 · 2π² R r²` (the volume's), both cell by cell, to 1e-12 of themselves.
#[test]
fn a_rational_torus_is_read_cell_by_cell_across_its_seams() {
    use cad_kernel::nurbs::Net;
    use std::f64::consts::PI;
    let mut c = ellipse_spline(1.,1.);
    for k in 0..40 { if k % 10 != 0 { c = c.with_knot(k as f64/40.+0.003*((k*7)%5) as f64) } }
    let (big,r) = (2.,0.6);
    let w = c.weights.clone().unwrap();
    let n = c.poles.len();
    let net = Net::of(2,2,c.knots.clone(),c.knots.clone(),(0..n).map(|i| (0..n).map(|j| { let x = big+r*c.poles[j][0]; [x*c.poles[i][0],x*c.poles[i][1],r*c.poles[j][1]] }).collect()).collect(),Some((0..n).map(|i| (0..n).map(|j| w[i]*w[j]).collect()).collect()));
    net.check().unwrap();
    let b = cells::face(cells::surface(net),vec![vec![(cells::line([0.,0.],[1.,0.]),false,false),(cells::line([1.,0.],[1.,1.]),false,false),
        (cells::line([1.,1.],[0.,1.]),false,false),(cells::line([0.,1.],[0.,0.]),false,false)]]);
    let (a,f,_) = cells::measured(&b);
    let (area,flux) = (4.*PI*PI*big*r,6.*PI*PI*big*r*r);
    assert!((a/area-1.).abs() <= 1e-12,"the torus's area {a}, the closed form's {area}: {:e} apart",a-area);
    assert!((f.abs()/flux-1.).abs() <= 1e-12,"the torus's flux {f}, the closed form's {flux}: {:e} apart",f.abs()-flux);
}

/// **A face's two sides are no touch** (`Brep::self_touching_edges`, #993 stage 2): two edges
/// between the same vertices whose middles stand within their tolerance are material meeting
/// along a line where each bounds faces of its own, and a face's two sides where one face's loop
/// runs along one and back along the other — a lune of two edges, however thin, as files hold
/// between tangent rounds (CADGenBench 246's, 248's and 250's, the export refused once as touching
/// itself, after minutes).
#[test]
fn a_lunes_two_sides_do_not_touch() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve};
    let usage = |e: u32,reversed: bool| Coedge {edge:EdgeId(e),reversed,pcurve:Pcurve::Line {a:[0.;2],b:[10.,0.]}};
    let face = |loops: Vec<Vec<Coedge>>| Face {surface:Surface::Plane(Frame::WORLD),reversed:false,loops,name:Default::default()};
    let build = |faces: Vec<Face>| {
        let mut ed = Brep::editor();
        let (v0,v1) = (ed.vertex([0.,0.,1e-6]),ed.vertex([10.,0.,1e-6]));
        ed.edge(EdgeCurve::Curve(Curve::Line {p:[0.,0.,1e-6],d:[1.,0.,0.]}),[0.,10.],[v0,v1]);
        ed.edge(EdgeCurve::Curve(Curve::Line {p:[0.,0.,1e-6],d:[1.,0.,0.]}),[0.,10.],[v0,v1]);
        for f in faces { ed.face(f); }
        ed.measure_tolerances();
        ed.finish()
    };
    // one face between them, along the one and back along the other
    let lune = build(vec![face(vec![vec![usage(0,false),usage(1,true)]]),
        face(vec![vec![usage(0,true)]]),face(vec![vec![usage(1,false)]])]);
    assert!(lune.self_touching_edges(1e-9).is_empty());
    // each the edge of faces of its own: material meets along the line
    let touching = build(vec![face(vec![vec![usage(0,false)]]),face(vec![vec![usage(0,true)]]),
        face(vec![vec![usage(1,false)]]),face(vec![vec![usage(1,true)]])]);
    assert_eq!(touching.self_touching_edges(1e-9),vec![[EdgeId(0),EdgeId(1)]]);
}

/// **A face thinner than its edges' tolerance turns no way** (`Brep::turned`, its `sliver`): a
/// loop whose every point lies within twice the widest tolerance of another of its uses is
/// oriented by nothing its parameters say — CADGenBench 242's face #75264, a spline's strip some
/// 1e-5 mm wide, its feet wandering along its narrow way, read turning one way from the file and
/// the other from the same edges written again — while a loop as wide as its parameters say
/// turning against its face's sense is refused.
#[test]
fn a_face_thinner_than_its_tolerance_turns_no_way() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,Pcurve,VertexId};
    let triangle = |h: f64| {
        let p = [[0.,0.,1e-6],[10.,0.,1e-6],[5.,h,1e-6]];
        let mut ed = Brep::editor();
        for &pt in &p { ed.vertex(pt); }
        for k in 0..3 {
            let (a,b) = (p[k],p[(k+1)%3]);
            ed.edge(EdgeCurve::Curve(Curve::Line {p:a,d:[b[0]-a[0],b[1]-a[1],b[2]-a[2]]}),[0.,1.],[VertexId::new(k),VertexId::new((k+1)%3)]);
        }
        // (in its parameters a triangle five square units in area, counter-clockwise, on a face
        // whose sense asks the other turn)
        let uv = [[0.,0.],[10.,0.],[5.,1.]];
        let l = (0..3).map(|k| Coedge {edge:EdgeId::new(k),reversed:false,pcurve:Pcurve::Line {a:uv[k],b:uv[(k+1)%3]}}).collect();
        ed.face(Face {surface:Surface::Plane(Frame::WORLD),reversed:true,loops:vec![l],name:Default::default()});
        ed.measure_tolerances();
        ed.finish()
    };
    assert_eq!(triangle(1e-7).turned(FaceId(0),0,1e-9),None);
    assert!(triangle(1.).turned(FaceId(0),0,1e-9).is_some_and(|a| (a-5.).abs() <= 1e-12));
}

/// **A crescent whose sides' ends stand apart at a vertex still meshes** (`mesh`'s crossings, #993
/// stage 2): a file's vertex gathers points its tolerance apart, so a face's two sides, each one
/// chord at the bar, can end 3 µm apart at it — CADGenBench 248's plane crescent between two arcs,
/// whose loop the mesh lays as two corners (each use's last sample the next one's first) and which
/// closed no triangulation, so neither the body's volume nor its mesh was had. The crossings read
/// the corners where the mesh lays them, find the two chords between the same two corners, and
/// split them, as they split chords that cross.
#[test]
fn a_crescent_whose_ends_stand_apart_at_a_vertex_meshes() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve,VertexId};
    // its first side ends at (10, 0), its second starts 3 µm off it, at the vertex's tolerance
    let (a,z,w) = ([0.;3],[10.,0.,0.],[10.,0.003,0.]);
    let mut ed = Brep::editor();
    let v0 = ed.vertex(a);
    let v1 = ed.vertex([10.,0.0015,0.]);
    let mut side = |p: V,q: V,v: [VertexId;2]| ed.edge(EdgeCurve::Curve(Curve::Line {p,d:[q[0]-p[0],q[1]-p[1],q[2]-p[2]]}),[0.,1.],v);
    let e0 = side(a,z,[v0,v1]);
    let e1 = side(w,a,[v1,v0]);
    let l = vec![Coedge {edge:e0,reversed:false,pcurve:Pcurve::Line {a:[0.;2],b:[10.,0.]}},
        Coedge {edge:e1,reversed:false,pcurve:Pcurve::Line {a:[10.,0.003],b:[0.;2]}}];
    ed.face(Face {surface:Surface::Plane(Frame::WORLD),reversed:false,loops:vec![l],name:Default::default()});
    ed.measure_tolerances();
    let b = ed.finish();
    let m = cad_kernel::mesh::mesh(&b,0.01,0.2).unwrap_or_else(|e| panic!("{e}"));
    assert!(m.tris.len() >= 2 && m.turned == 0,"{} triangles, {} turned",m.tris.len(),m.turned);
}

/// **A screw's pose is the slide to its axis, the turn and the slide back, read in one step**: the
/// closed form `Screw::at` reads (`x ↦ R x + (o − R o)`, its rate `Ṙ x − Ṙ o`, the advance after)
/// is that composition, point for point and rate for rate, to the rounding (`Motion::rotation`
/// normalises its axis again) — and the tumbles' motion, one twist seen from another, reads as the
/// two composed, to the bit.
#[test]
fn a_screws_pose_in_closed_form_is_its_composition() {
    use cad_kernel::trajectory::{Motion,Screw,Trajectory};
    let axis = cad_kernel::util::space::unit([0.3,-0.5,0.8]);
    let screws = [Screw {origin:[1.,-2.,0.5],axis,ratio:0.7,advance:0.},Screw {origin:[0.,0.7,0.7],axis:[0.,0.,1.],ratio:-1.,advance:2.5}];
    let probes = [[0.,0.,0.],[1.,2.,3.],[-4.,0.5,2.]];
    for s in &screws {
        for t in [-1.7,-0.3,0.,0.9,1.7] {
            let m = s.at(t).unwrap();
            let slide = Motion::translation(s.axis.map(|v| v*s.advance/TAU*t),s.axis.map(|v| v*s.advance/TAU)).unwrap();
            let composed = Motion::translation(s.origin.map(|v| -v),[0.;3]).unwrap()
                .then(Motion::rotation(s.axis,s.ratio*t,s.ratio).unwrap()).then(Motion::translation(s.origin,[0.;3]).unwrap()).then(slide);
            let near = |a: V,b: V| (0..3).all(|k| (a[k]-b[k]).abs() <= 1e-14*(1.+b[k].abs()));
            for p in probes {
                assert!(near(m.point(p),composed.point(p)),"the screw {s:?} at {t}: its point");
                assert!(near(m.velocity(p),composed.velocity(p)),"the screw {s:?} at {t}: its velocity");
            }
        }
    }
    let path = Trajectory::Relative {source:Box::new(Trajectory::Twist(screws[0])),observer:Box::new(Trajectory::Twist(screws[1]))};
    for t in [-1.2,0.4] {
        let (m,w) = (path.at(t).unwrap(),screws[0].at(t).unwrap().then(screws[1].at(t).unwrap().inverse()));
        for p in probes { assert_eq!(m.point(p),w.point(p)); assert_eq!(m.velocity(p),w.velocity(p)); }
    }
}

/// **A tree grown on threads answers as one grown on one** (`util::bvh`): over 50 000 boxes — past
/// the count whose first levels are grown on threads of their own — every box a query box meets is
/// visited, and no other, and the nearest found is the nearest, as a scan of them all reads them.
#[test]
fn a_large_tree_answers_as_a_scan_of_its_boxes() {
    use cad_kernel::util::bvh::{Bounds,Bvh};
    let mut seed = 0x2545_f491_4f6c_dd1du64;
    let mut draw = || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; (seed >> 11) as f64/(1u64 << 53) as f64 };
    let boxes: Vec<Bounds<3>> = (0..50_000).map(|_| {
        let lo: V = [draw()*10.,draw()*10.,draw()*10.];
        let size = 0.05*draw();
        Bounds {lo,hi:lo.map(|x| x+size)}
    }).collect();
    let tree = Bvh::new(boxes.iter().copied());
    for _ in 0..50 {
        let lo: V = [draw()*10.,draw()*10.,draw()*10.];
        let q = Bounds {lo,hi:lo.map(|x| x+0.4*draw())};
        let mut found = Vec::new();
        tree.query_box(q,|i| found.push(i));
        found.sort();
        let scanned: Vec<usize> = (0..boxes.len()).filter(|&i| boxes[i].overlaps(q)).collect();
        assert_eq!(found,scanned,"the boxes a query box meets");
        let p: V = [draw()*10.,draw()*10.,draw()*10.];
        let gap = |b: Bounds<3>| (0..3).map(|k| (b.lo[k]-p[k]).max(p[k]-b.hi[k]).max(0.).powi(2)).sum::<f64>();
        let best = std::cell::Cell::new(f64::INFINITY);
        tree.query_nearest(gap,|| best.get(),|i| best.set(best.get().min(gap(boxes[i]))));
        assert_eq!(best.get(),boxes.iter().map(|&b| gap(b)).fold(f64::INFINITY,f64::min),"the nearest box");
    }
}

/// **A large sheet's feet are its nearest points, read warm or cold** (`geom::net_search`): over a
/// gently waved net of 160 × 160 cubic poles — its spans indexed on every core, its poles in a tree
/// of their own (`query::net_poles`) — a point's foot read on a thread of its own, and read on one
/// thread after the points before it (a warm foot near the sheet kept without its boxes searched),
/// is the nearest point a fine grid over the sheet finds, to a hair: points on the sheet along a
/// line, above it and past its edges.
#[test]
fn a_large_sheets_feet_are_its_nearest_points_warm_or_cold() {
    use cad_kernel::geom::Surface;
    use cad_kernel::nurbs::Net;
    let n = 160;
    let mut knots = vec![0.;4];
    knots.extend((1..n-3).map(|i| i as f64/(n-3) as f64));
    knots.extend([1.;4]);
    let at = |x: f64,y: f64| -> V { [x,y,0.05*(3.*x).sin()*(2.*y).cos()] };
    let poles: Vec<Vec<V>> = (0..n).map(|i| (0..n).map(|j| at(4.*i as f64/(n-1) as f64,3.*j as f64/(n-1) as f64)).collect()).collect();
    let net = Net::of(3,3,knots.clone(),knots,poles,None);
    net.check().unwrap();
    let s = Surface::BSpline(Frame::WORLD,std::sync::Arc::new(net));
    let mut probes: Vec<V> = (0..40).map(|k| { let t = k as f64/39.; let q = s.point([0.1+0.8*t,0.2+0.6*t]); [q[0],q[1],q[2]+1e-9] }).collect();
    probes.extend([[2.,1.5,1.],[1.,2.,-0.7],[3.5,0.5,2.],[-1.,1.5,0.3],[5.,-1.,0.2],[2.,4.,-0.1]]);
    let cold: Vec<[f64;2]> = probes.iter().map(|&p| { let s = s.clone(); std::thread::spawn(move || s.inverse(p)).join().unwrap() }).collect();
    let warm: Vec<[f64;2]> = { let (s,probes) = (s.clone(),probes.clone()); std::thread::spawn(move || probes.iter().map(|&p| s.inverse(p)).collect()).join().unwrap() };
    let m = 400;
    let grid: Vec<V> = (0..=m).flat_map(|i| (0..=m).map(move |j| [i as f64/m as f64,j as f64/m as f64])).map(|uv| s.point(uv)).collect();
    let dist = |a: V,b: V| ((a[0]-b[0]).powi(2)+(a[1]-b[1]).powi(2)+(a[2]-b[2]).powi(2)).sqrt();
    for (k,&p) in probes.iter().enumerate() {
        let nearest = grid.iter().map(|&q| dist(q,p)).fold(f64::INFINITY,f64::min);
        for (how,uv) in [("cold",cold[k]),("warm",warm[k])] {
            let d = dist(s.point(uv),p);
            assert!(d <= nearest+1e-12,"probe {k} {p:?} read {how}: its foot {uv:?} stands {d:e} off, the grid's nearest {nearest:e}");
        }
    }
}

/// **A face on a large net has its flux estimated within its bound, and a shell is turned by it**
/// (`props::fluxes_bounded`, `sew::orient`): a block whose top is borne by a net of degree one
/// over 201 × 201 poles — the plane itself, read through 40 000 spans — or by a rational one of
/// 25 × 25, has that face's flux
/// estimated on the grid, within the bound it gives of the flux read exactly (`props::fluxes`),
/// every other face's exact; and the block sewn turned inside out comes out with its volume, the
/// estimate deciding the way round.
#[test]
fn a_large_nets_flux_is_estimated_within_its_bound() {
    for (n,rational) in [(200,false),(24,true)] { a_flux_is_estimated(n,rational) }
}

/// The block's top borne by a net of `n` spans each way, its weights uneven where `rational`.
fn a_flux_is_estimated(n: usize,rational: bool) {
    use cad_kernel::geom::Surface;
    use cad_kernel::nurbs::Net;
    let (lo,hi) = ([0.,0.,0.],[3.,2.,1.]);
    let b = cad_kernel::build::block(lo,hi).unwrap();
    // the top: the face all of whose vertices stand at the block's height
    let top = (0..b.faces().len()).find(|&f| b.faces()[f].loops.iter().flatten().all(|c| {
        let e = &b.edges()[c.edge.index()];
        e.v.iter().all(|&v| (b.vertices()[v.index()].p[2]-hi[2]).abs() < 1e-12)
    })).expect("a top face");
    let Surface::Plane(frame) = b.faces()[top].surface.clone() else { panic!("a planar top") };
    let uv: Vec<V> = b.faces()[top].loops.iter().flatten().flat_map(|c| b.edges()[c.edge.index()].v).map(|v| frame.local(b.vertices()[v.index()].p)).collect();
    let (u0,u1) = uv.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,z),q| (a.min(q[0]),z.max(q[0])));
    let (v0,v1) = uv.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,z),q| (a.min(q[1]),z.max(q[1])));
    let knots = |a: f64,z: f64| { let mut k = vec![a]; k.extend((0..=n).map(|i| a+(z-a)*i as f64/n as f64)); k.push(z); k };
    let poles: Vec<Vec<V>> = (0..=n).map(|i| (0..=n).map(|j| frame.at([u0+(u1-u0)*i as f64/n as f64,v0+(v1-v0)*j as f64/n as f64,0.])).collect()).collect();
    let weights = rational.then(|| (0..=n).map(|i| (0..=n).map(|j| 1.+0.1*((i*7+j*3)%5) as f64).collect()).collect());
    let net = Net::of(1,1,knots(u0,u1),knots(v0,v1),poles,weights);
    net.check().unwrap();
    let mut top_face = b.faces()[top].clone();
    top_face.surface = Surface::BSpline(Frame::WORLD,std::sync::Arc::new(net));
    let mut ed = b.edit();
    ed.set_face(cad_kernel::FaceId::new(top),top_face);
    let b = ed.finish();
    let exact = cad_kernel::props::fluxes(&b);
    let bounded = cad_kernel::props::fluxes_bounded(&b);
    for (f,(&x,&(e,bound))) in exact.iter().zip(&bounded).enumerate() {
        if f == top {
            assert!(bound > 0.,"the top's flux is estimated");
            assert!((e-x).abs() <= bound,"the top's flux {e} is {x} within {bound}");
            assert!(bound < 0.05*x.abs(),"its bound {bound} is a small part of it {x}");
        } else {
            assert_eq!((e,bound),(x,0.),"face {f} is read exactly");
        }
    }
    // every face turned: sewn, the block is turned back by its estimated volume
    let mut ed = b.clone().edit();
    for fi in 0..b.faces().len() {
        let mut f = b.faces()[fi].clone();
        f.reversed = !f.reversed;
        for l in &mut f.loops { *l = cad_kernel::topo::reverse_loop(std::mem::take(l)) }
        ed.set_face(cad_kernel::FaceId::new(fi),f);
    }
    let b = ed.finish();
    assert!(volume(&b) < 0.,"turned inside out");
    let sewn = cad_kernel::sew::sewn(&[b],1e-9).unwrap();
    assert!((volume(&sewn)-6.).abs() < 1e-9,"sewn, the block's volume: {}",volume(&sewn));
}

/// **A ridge nearly flat rounded by a ball wide enough** (brep-bench's fillet/nearly-flat-ridge): a
/// prism 6 deep whose roof is two faces tilted 0.5° up to a ridge, meeting at 179°, the ridge rounded
/// 180 — the round 0.0069 off the edge, its ball's centre read to within 6e-7, so it is rounded as
/// any other: `6(40 + 16 tan α − r²(tan α − α))`. A crease of a ten-millionth of a degree rounded 1
/// stands off its edge by less than its centre is read to, and is refused.
#[test]
fn a_nearly_flat_ridge_is_rounded_by_a_ball_wide_enough() {
    let roof = |tilt: f64| {
        let ridge = 5.+4.*tilt.to_radians().tan();
        let mut floor = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],
            loops:vec![poly(&[[0.,0.,0.],[8.,0.,0.],[8.,5.,0.],[4.,ridge,0.],[0.,5.,0.]])]};
        floor.names = vec![["front","right","right roof","left roof","left"].map(String::from).to_vec()];
        (prism(&floor,0.,6.).unwrap(),ridge)
    };
    let (block,ridge) = roof(0.5);
    let r = 180.;
    let a = 0.5f64.to_radians();
    let round = cad_kernel::fillet::roll(&block,[4.,ridge,3.],r,cad_kernel::geom::tolerance(block.size())).unwrap();
    use cad_kernel::boolean::{combined,Op};
    let out = combined(&block,&round.piece,Op::Cut,0.).unwrap();
    out.check(1e-8).unwrap();
    let section = 40.+16.*a.tan()-r*r*(a.tan()-a);
    close(volume(&out),6.*section);
    close(total_area(&out),2.*section+6.*(18.+8./a.cos()-2.*r*a.tan()+2.*r*a));
    let (block,ridge) = roof(1e-7);
    let e = cad_kernel::fillet::roll(&block,[4.,ridge,3.],1.,cad_kernel::geom::tolerance(block.size())).unwrap_err();
    assert!(e.msg.contains("too nearly flat"),"{e}");
}
