//! The kernel's offsets (`brep::offset`, contract/offsets.md): a solid grown or
//! shrunk by a distance, hollowed to a wall, a sheet thickened — each built exactly as the union of
//! the pieces its points are nearest (each face's normal sweep, each crease's tube or kite, each
//! corner's ball or parallelepiped), held to its closed form to 1e-9.  And the two Boolean and
//! mesher faults the brep-bench run found (#elliptic-hole, #horn-torus): a closed rational spline
//! cut square to its sweep, a torus whose chart pinches at the middle of its box.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{cone,disc,hull,kept,prism,sphere,torus,Profile,ProfileEdge};
use cad_kernel::geom::{Frame,Surface,V};
use cad_kernel::nurbs::BSpline;
use cad_kernel::offset::{grown,hollow,normal_sweep,sheet_of,shelled,shrunk,thickened,Join,Side};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;
use std::f64::consts::{FRAC_1_SQRT_2,PI};
use std::sync::Arc;
use crate::brep::{block,mesh_volume,open_sides,poly,simpson,total_area};
use crate::rounds_together::rounded_box;
use cad_kernel::util::space::{add,cross,dot,norm,scale,sub,unit};

fn close(what: &str,a: f64,b: f64) { assert!((a-b).abs() <= 1e-9*b.abs().max(1.),"{what}: {a} against {b} ({:e})",(a-b)/b); }

fn l_block() -> Brep {
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],
        loops:vec![poly(&[[0.,0.,0.],[20.,0.,0.],[20.,5.,0.],[5.,5.,0.],[5.,15.,0.],[0.,15.,0.]])]};
    prism(&section,0.,8.).unwrap()
}

/// The faces of `b` the points `on` lie inside, one each.
pub(crate) fn faces_through(b: &Brep,on: &[V]) -> Vec<usize> {
    let located = Located::new(b,1e-9*b.size());
    on.iter().map(|&p| (0..b.faces().len()).find(|&fi| {
        let q = b.faces()[fi].surface.point(located.uv(fi,p));
        (0..3).all(|k| (q[k]-p[k]).abs() <= 1e-9) && located.face_place(fi,p) == Place::In
    }).unwrap_or_else(|| panic!("no face through {p:?}"))).collect()
}

/// Steiner's formula for the box `a × b × c` grown by `d`: its faces' slabs, its edges' quarter
/// cylinders, its corners' eighths of a ball.
fn steiner_box(a: f64,b: f64,c: f64,d: f64) -> f64 {
    a*b*c+2.*(a*b+b*c+c*a)*d+PI*(a+b+c)*d*d+4.*PI*d*d*d/3.
}

#[test]
fn a_box_grown_is_steiners_volume_and_sharp_its_moved_faces_box() {
    let b = block([0.,0.,0.],[10.,8.,6.]);
    let g = grown(&b,1.,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    close("grown",volume(&g),steiner_box(10.,8.,6.,1.));
    close("its area",total_area(&g),2.*(80.+48.+60.)+2.*PI*24.+4.*PI);
    let s = grown(&b,1.,Join::Sharp).unwrap();
    close("grown sharp",volume(&s),12.*10.*8.);
    let k = shrunk(&b,1.,Join::Round).unwrap();
    close("shrunk",volume(&k),8.*6.*4.);
}

#[test]
fn an_l_grown_rounds_its_convex_edges_and_shrunk_its_concave_one() {
    let (a,p,t,d) = (150.,70.,8.,1.);
    let k = 5.*PI/4.-1.;
    close("grown",volume(&grown(&l_block(),d,Join::Round).unwrap()),
        t*(a+p*d+k*d*d)+2.*(a*d+PI*p*d*d/4.+2.*k*d*d*d/3.));
    let k = 5.-PI/4.;
    close("shrunk",volume(&shrunk(&l_block(),d,Join::Round).unwrap()),(t-2.*d)*(a-p*d+k*d*d));
    close("grown sharp",volume(&grown(&l_block(),d,Join::Sharp).unwrap()),(22.*7.+7.*10.)*10.);
}

/// The tetrahedron's corners' balls make one whole ball, its edges' cylinders turn through
/// π − acos(1/3) each.
#[test]
fn a_tetrahedron_grown_rounds_its_oblique_edges_and_corners() {
    let t = hull(&[[3.,3.,3.],[3.,-3.,-3.],[-3.,3.,-3.],[-3.,-3.,3.]]).unwrap();
    let e = 6.*2f64.sqrt();
    let want = 72.+72.*3f64.sqrt()+3.*e*(PI-(1f64/3.).acos())+4.*PI/3.;
    close("grown",volume(&grown(&t,1.,Join::Round).unwrap()),want);
}

/// Grown past its hole a torus is an apple: the tube's disc cut at the axis, turned.  Shrunk, the
/// tube narrows about the same middle circle.
#[test]
fn a_torus_grown_past_its_hole_is_an_apple_and_shrunk_a_thinner_torus() {
    let (big,s): (f64,f64) = (4.,5.);
    let c = (s*s-big*big).sqrt();
    let phi = (big/s).acos();
    let apple = grown(&torus([0.,0.,0.],[0.,0.,1.],big,2.).unwrap(),3.,Join::Round).unwrap();
    close("apple",volume(&apple),2.*PI*(PI*big*s*s+2.*c*c*c/3.-big*(s*s*phi-big*c)));
    let thin = shrunk(&torus([0.,0.,0.],[0.,0.,1.],10.,3.).unwrap(),1.5,Join::Round).unwrap();
    close("shrunk",volume(&thin),2.*PI*PI*10.*1.5*1.5);
}

/// A groove narrower than twice the growth is filled; a flange thinner than twice the shrinking
/// is taken away — the moved faces cross, and the union decides.
#[test]
fn a_groove_grown_shut_and_a_flange_shrunk_away() {
    let a: f64 = 0.8;
    let m = |s: f64| 20.*a-10.*(a*(1.-a*a).sqrt()+a.asin())+s*a*a*a/3.;
    let drum = prism(&disc([0.,0.,0.],[0.,0.,1.],10.),0.,10.).unwrap();
    let o = [0.,0.,4.2];
    let ring = Profile {origin:o,normal:[0.,0.,1.],names:Vec::new(),loops:vec![
        vec![ProfileEdge::Arc {frame:Frame::about(o,[0.,0.,1.]),r:12.,span:None}],
        vec![ProfileEdge::Arc {frame:Frame::about(o,[0.,0.,1.]),r:7.,span:None}]]};
    let grooved = combined(&drum,&prism(&ring,0.,1.6).unwrap(),Op::Cut,0.).unwrap();
    close("grooved, grown",volume(&grown(&grooved,1.,Join::Round).unwrap()),2.*PI*(705.+5.*PI+2./3.-m(1.)));
    let drum = prism(&disc([0.,0.,0.],[0.,0.,1.],8.),0.,6.).unwrap();
    let flange = prism(&disc([0.,0.,2.2],[0.,0.,1.],11.),0.,1.6).unwrap();
    let flanged = combined(&drum,&flange,Op::Union,0.).unwrap();
    let m = 16.*a-8.*(a*(1.-a*a).sqrt()+a.asin())-a*a*a/3.;
    close("flanged, shrunk",volume(&shrunk(&flanged,1.,Join::Round).unwrap()),PI*49.*4.+2.*PI*m);
}

/// A cone's apex grown is a cap of a ball: a corner of no crease.
#[test]
fn a_cone_grown_caps_its_apex_with_a_ball() {
    let (r,h,l,d) = (3.,4.,5.,1.);
    let beta = (4f64/3.).atan();
    let want = PI*r*r*h/3.+PI*(r*r+r*l)*d+PI*(h+r*(PI-beta))*d*d+4.*PI*d*d*d/3.;
    close("grown",volume(&grown(&cone([0.,0.,0.],[0.,0.,1.],r,0.,h).unwrap(),d,Join::Round).unwrap()),want);
}

/// A box drawn `w × h` and drafted 2° down to `depth`, grown by 1 and by 5 (#1065: CTC-02's cavity
/// opening refused with "a piece of a cylinder touches `near` … along no face of either").  The
/// straight edge's tube was seamed by `Frame::about`'s x axis, a thousandth of a radian off the
/// face it leaves; the face moved along its normal is tangent to the tube there, so that seam
/// lay within tolerance of it.  The tube is seamed into the material now, away from both faces.
/// Steiner's formula for a convex polytope: its volume, its area by `d`, each edge's length by
/// its turn by `d²/2`, and the corners' whole ball.
#[test]
fn a_drafted_box_grown_is_steiners() {
    let (w,h,depth,draft) = (350.,420.,100.,2f64.to_radians());
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,-1.],
        loops:vec![poly(&[[0.,0.,0.],[0.,h,0.],[w,h,0.],[w,0.,0.]])]};
    let b = cad_kernel::build::drafted(&section,0.,depth,draft).unwrap();
    let (s,c) = (draft.sin(),draft.cos());
    let (wb,hb) = (w-2.*depth*draft.tan(),h-2.*depth*draft.tan());
    let v = depth/6.*(w*h+wb*hb+(w+wb)*(h+hb));
    let area = w*h+wb*hb+(w+wb+h+hb)*depth/c;
    // the walls' normals (c,0,−s) and (0,c,−s) turn by their angle along each slanted edge
    let slant = (depth*depth+2.*(depth*draft.tan()).powi(2)).sqrt();
    let turns = 2.*(w+h)*(PI/2.+draft)+2.*(wb+hb)*(PI/2.-draft)+4.*slant*(s*s).acos();
    for d in [1.,5.] {
        let g = grown(&b,d,Join::Round).unwrap();
        g.check(1e-7).unwrap();
        close("grown",volume(&g),v+area*d+turns*d*d/2.+4.*PI*d*d*d/3.);
    }
}

/// The cylinder of radius `r` from `z = −h` up to the plane `z = x tan α` (brep-bench's
/// offset/cylinder-cut-at-thirty-degrees-grown and slant-cut-cylinder-grown).
fn cut_cylinder(r: f64,h: f64,alpha: f64) -> Brep {
    let cylinder = prism(&disc([0.,0.,-h],[0.,0.,1.],r),0.,2.*h).unwrap();
    kept(&cylinder,[0.,0.,0.],[alpha.sin(),0.,-alpha.cos()],0.).unwrap()
}

/// Steiner's formula for that convex body grown by `d`: its volume and area.  Its integrated mean
/// curvature is the side's `π h`, the bottom circle's right angle along it, `π² r / 2`, and half
/// the ellipse's turning angle along it, `J / 2`, with
/// `J = ∫ acos(−sin α cos φ) r √(1 + tan² α sin² φ) dφ` over a turn, which has no elementary form:
/// the trapezoid rule, exact to rounding for a smooth periodic integrand at this many points.
fn steiner_cut_cylinder(r: f64,h: f64,alpha: f64,d: f64) -> (f64,f64) {
    let j = turn(|phi| (-alpha.sin()*phi.cos()).acos()*r*(1.+(alpha.tan()*phi.sin()).powi(2)).sqrt());
    let (v0,s0) = (PI*r*r*h,2.*PI*r*h+PI*r*r+PI*r*r/alpha.cos());
    let m = PI*h+PI*PI*r/2.+j/2.;
    (v0+s0*d+m*d*d+4.*PI*d*d*d/3.,s0+2.*m*d+4.*PI*d*d)
}

/// A cylinder cut aslant has a face no parameter lines bound: its side meets the slanted top in an
/// ellipse.  The side's move along its normal is a stretch square to the axis, so its sweep is the
/// face carried between its moved copies, walled by the ruled sheet the ellipse sweeps along the
/// normals (exactly `60π (1 + d / 2r)` at d = 1); the top's is its face carried along its normal;
/// and the ellipse's own tube is the ball carried along it.  Grown, each is Steiner's formula.
/// Grown past the ellipse's least radius of curvature (`b² / a`, 2.12 at 45°) its tube would fold,
/// and the crease is joined by the sector of it its faces' normals span (`offset::sectors`), clear
/// of the fold; its side's wall, ruled along the normals from the ellipse, stands on the top's
/// plane along the ellipse and two rulings, which the plane meets in closed form
/// (`ssi::rail_in_plane`; traced, the ellipse's ends missed its vertices at 4).  Still Steiner's.
#[test]
fn a_cylinder_cut_aslant_grown_is_steiners() {
    let thirty = cut_cylinder(3.,10.,PI/6.);
    let side = faces_through(&thirty,&[[-3.,0.,-5.]])[0];
    close("the side swept",volume(&normal_sweep(&thirty,side,[0.,1.]).unwrap()),70.*PI);
    for (alpha,d) in [(PI/6.,1.),(PI/4.,2.),(PI/4.,2.5),(PI/4.,4.)] {
        let g = grown(&cut_cylinder(3.,10.,alpha),d,Join::Round).unwrap();
        g.check(1e-7).unwrap();
        let (v,a) = steiner_cut_cylinder(3.,10.,alpha,d);
        close(&format!("grown by {d} at {alpha}: its volume"),volume(&g),v);
        close(&format!("grown by {d} at {alpha}: its area"),total_area(&g),a);
    }
}

/// A round swept past its radius turns inside out: its piece stops at the centre of its section's
/// circle (a point past it is nearer the far side), so one offset step takes a round of any radius.
/// A puck of radius 6 and height 10, both rims rounded to 2, shrunk by 3 is the cylinder of
/// radius 3 from 3 to 7 (brep-bench's offset/rounded-puck-shrunk-past-its-rounds); a post on a
/// plate filleted at its foot to 2 and grown by 3 is the sharp post and plate grown by 3, the
/// fillet's moved face gone and the moved faces meeting in a sharp concave edge
/// (offset/filleted-post-grown-past-its-fillet); and a plate drilled through by a hole of radius 3
/// grown by 3, the rim's tube a horn torus touching the axis, fills the hole
/// (offset/drilled-plate-grown-by-its-hole).
#[test]
fn rounds_offset_past_their_radius_in_one_step() {
    use cad_kernel::fillet::roll;
    use cad_kernel::geom::tolerance;
    let up = [0.,0.,1.];
    let rounded = |part: &Brep,at: V,r: f64| {
        let round = roll(part,at,r,tolerance(part.size())).unwrap();
        combined(part,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap()
    };
    let cylinder = prism(&disc([0.;3],up,6.),0.,10.).unwrap();
    let puck = rounded(&rounded(&cylinder,[0.,6.,10.],2.),[0.,6.,0.],2.);
    let s = shrunk(&puck,3.,Join::Round).unwrap();
    s.check(1e-7).unwrap();
    close("the puck shrunk",volume(&s),36.*PI);
    let plate = prism(&disc([0.,0.,-4.],up,8.),0.,4.).unwrap();
    let post = prism(&disc([0.;3],up,3.),0.,8.).unwrap();
    let part = combined(&plate,&post,Op::Union,0.).unwrap();
    let g = grown(&rounded(&part,[0.,3.,0.],2.),3.,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    let d = 3f64;
    let plate_grown = 256.*PI+192.*PI*d+(4.*PI+8.*PI*PI)*d*d+4.*PI*d*d*d/3.;
    let want = plate_grown+PI*(3.+d)*(3.+d)*(8.-d)+9.*PI*d+(PI*PI*d*d/2.)*(3.+4.*d/(3.*PI));
    close("the post grown",volume(&g),want);
    let drilled = combined(&block([-10.,-10.,0.],[10.,10.,4.]),&prism(&disc([0.,0.,-1.],up,3.),0.,6.).unwrap(),Op::Cut,0.).unwrap();
    let g = grown(&drilled,3.,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    let (a,c,rho) = (20f64,4f64,3f64);
    let v0 = a*a*c+2.*(a*a+2.*a*c)*d+PI*(2.*a+c)*d*d+4.*PI*d*d*d/3.;
    close("the plate grown",volume(&g),v0-4.*PI*(d*rho*rho/2.-rho/2.*d*d*(rho/d).asin()+d*d*d/3.));
}

/// **A rounded corner swept past its ball's centre stops there** (`offset::coned_sweep`,
/// brep-bench's offset/rounded-block-shrunk): a corner's patch of ball lies between three rounds'
/// arcs, no lines of its sphere's own parameters, so its piece is the patch's cone from the centre.
/// A block with every edge rounded to 1.5, shrunk by less than that, a hair less, as much, a hair
/// more and past it, is its core grown by what is left of the round, or the core shrunk by the
/// rest, sharp; and a hollow so rounded, in a block grown by as much, closes on the same solids.
#[test]
fn a_rounded_blocks_corners_are_swept_past_their_centres() {
    use cad_kernel::geom::tolerance;
    use cad_kernel::rounds::rounded;
    let (size,r) = ([10.,8.,6.],1.5);
    let want = |d: f64| rounded_box(size[0]-2.*d,size[1]-2.*d,size[2]-2.*d,(r-d).max(0.));
    let solid = block([0.;3],size);
    let edges: Vec<usize> = (0..solid.edges().len()).collect();
    let round = rounded(&solid,&edges,r,tolerance(solid.size())).unwrap();
    let outer = block([-9.;3],[19.;3]);
    let around = combined(&outer,&round,Op::Cut,0.).unwrap();
    for d in [1.,1.499,1.5-1e-5,1.5-1e-6,1.5-1e-7,1.5-1e-8,1.5,1.5+1e-8,1.5+1e-7,1.5+1e-6,1.6,2.,2.9] {
        let (v,a) = want(d);
        let s = shrunk(&round,d,Join::Round).unwrap_or_else(|e| panic!("shrunk by {d}: {e}"));
        s.check(1e-7).unwrap();
        // (a distance within a hair of the round's radius is taken to be it)
        let bar = if (d-r).abs() < 1e-6 { 5e-7 } else { 1e-9 };
        assert!((volume(&s)-v).abs() <= bar*v,"the block shrunk by {d}: {} against {v}",volume(&s));
        assert!((total_area(&s)-a).abs() <= 1e-6*a,"shrunk by {d}: area {} against {a}",total_area(&s));
        if d >= r { assert_eq!(s.faces().len(),6,"shrunk by {d}"); }
        let g = grown(&around,d,Join::Round).unwrap_or_else(|e| panic!("the hollow grown by {d}: {e}"));
        g.check(1e-7).unwrap();
        let grown = steiner_box(28.,28.,28.,d)-v;
        assert!((volume(&g)-grown).abs() <= bar*grown,"the hollow block grown by {d}: {} against {grown}",volume(&g));
    }
    // a wall as thick as the round to a hair
    let v0 = volume(&round);
    for t in [r-1e-7,r,r+1e-7] {
        let near = |what: &str,b: Result<Brep,cad_kernel::KernelError>,v: f64| {
            let b = b.unwrap_or_else(|e| panic!("{what} at {t}: {e}"));
            b.check(1e-7).unwrap();
            assert!((volume(&b)-v).abs() <= 5e-7*v,"{what} at {t}: {} against {v}",volume(&b));
        };
        near("the hollow",hollow(&round,&[],t,Join::Round),want(r).0);
        near("the shell",shelled(&round,&[],t,Side::In,Join::Round),v0-want(r).0);
    }
}

/// The ellipse x²/25 + y²/9 ≤ 1, a closed rational spline, swept up 10: its side, the spline
/// swept along a line (`Surface::Extrusion`), has no offset in closed form, but its normal stands
/// square to the sweep and alike all along each line of it, so its sweep is the face family of
/// the rectangle a line of it sweeps along its normal (`offset::extruded_sweep`), closed on itself
/// round the ellipse (`build::family::ring`).  Grown by 1 (Steiner's: the side's mean curvature `π h`
/// and the rims' right angles, `π P / 2`) and shrunk by 1 (the ellipse's inner parallel, its
/// area `π a b − P + π`, swept over 8), within its least radius of curvature 1.8; shrunk past it
/// the sweep would fold, and it is refused.
#[test]
fn an_elliptic_cylinder_grown_and_shrunk() {
    let section = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(Arc::new(crate::brep::ellipse_spline(5.,3.)))]],names:Vec::new()};
    let solid = prism(&section,0.,10.).unwrap();
    // the ellipse's perimeter, by the trapezoid rule (exact to rounding for a periodic integrand)
    let n = 4096;
    let p = (0..n).map(|k| { let t = 2.*PI*k as f64/n as f64; (25.*t.sin().powi(2)+9.*t.cos().powi(2)).sqrt() }).sum::<f64>()*2.*PI/n as f64;
    let (v0,s0,m) = (150.*PI,30.*PI+10.*p,10.*PI+PI*p/2.);
    let g = grown(&solid,1.,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    close("grown",volume(&g),v0+s0+m+4.*PI/3.);
    let s = shrunk(&solid,1.,Join::Round).unwrap();
    s.check(1e-7).unwrap();
    close("shrunk",volume(&s),(15.*PI-p+PI)*8.);
    // its side swept alone past its least radius of curvature b²/a = 1.8 folds, and is refused;
    // shrunk past it, the swallowtail is trimmed
    // (`an_elliptic_cylinder_shrunk_past_its_curvature_is_trimmed_where_its_offset_crosses_itself`)
    let side = solid.faces().iter().position(|f| !matches!(f.surface,cad_kernel::geom::Surface::Plane(_))).unwrap();
    let e = normal_sweep(&solid,side,[-2.5,0.]).unwrap_err();
    assert!(e.msg.contains("folds"),"{e}");
}

/// A ball drawn as one rational biquadratic net with a pole at each end, its four patches spline
/// faces, has no offset in closed form as a spline — but the net lies on a sphere, which its
/// equation vanishing on a grid of each span proves (`offset::sphere_of`), so each face is put on
/// the sphere, its edges its own, and grown as a ball's: the ball of radius 7.  A net on no
/// sphere is left a spline, and refused (`a_spline_sheet_is_not_thickened`).
#[test]
fn a_spline_ball_grown_is_a_ball() {
    use cad_kernel::build::grid_sheet;
    use cad_kernel::nurbs::Net;
    let circle = [[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.],[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.]];
    let meridian = [[0.,-5.],[5.,-5.],[5.,0.],[5.,5.],[0.,5.]];
    let (cw,mw) = ([1.,FRAC_1_SQRT_2,1.,FRAC_1_SQRT_2,1.,FRAC_1_SQRT_2,1.,FRAC_1_SQRT_2,1.],[1.,FRAC_1_SQRT_2,1.,FRAC_1_SQRT_2,1.]);
    let net = Net::of(2,2,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],vec![0.,0.,0.,0.5,0.5,1.,1.,1.],circle.iter().map(|c| meridian.iter().map(|m| [m[0]*c[0],m[0]*c[1],m[1]]).collect()).collect(),Some(cw.iter().map(|a| mw.iter().map(|b| a*b).collect()).collect()));
    let ball = grid_sheet(&net,&[0.,0.5,1.],&[0.,0.5,1.],&["east".into(),"west".into()],[true,false]).unwrap();
    let g = grown(&ball,2.,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    close("grown",volume(&g),4.*PI*343./3.);
}

/// **An ellipsoid's offset** (brep-bench's `offset/oblate-spheroid-grown`,
/// `shell/oblate-spheroid-hollowed`, `shell/prolate-spheroid-hollowed` and the box with a
/// spheroidal cavity grown and shrunk): a ball stretched is an affine image, whose offset has no
/// closed form, so its face is put on the image's exact net (`fit::on_nets`) and swept on that
/// sheet's exact offset, its poles the net's collapsed rows.  A convex body's volume grown by `d` is
/// Steiner's `V + S d + M d² + 4π d³/3` and its area that polynomial's derivative, `M` the integral
/// of its mean curvature; shrunk, the same at `−d` within its least radius of curvature (3/2 for
/// both spheroids, at the oblate's equator and the prolate's poles).
#[test]
fn an_ellipsoid_is_grown_shrunk_and_hollowed_on_its_exact_offset() {
    use cad_kernel::build::ellipsoid;
    let r3 = 3f64.sqrt();
    let ln = (2.+r3).ln();
    // the oblate spheroid of semi-axes 6, 6, 3 and the prolate one of 3, 3, 6, about z: each with
    // its volume, area and integral of mean curvature
    let oblate = (ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],[6.,6.,3.]).unwrap(),144.*PI,72.*PI+12.*r3*PI*ln,6.*PI+8.*r3*PI*PI/3.);
    let prolate = (ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],[3.,3.,6.]).unwrap(),72.*PI,18.*PI+8.*r3*PI*PI,12.*PI+2.*r3*PI*ln);
    let steiner = |(v,s,m): (f64,f64,f64),d: f64| (v+s*d+m*d*d+4.*PI*d*d*d/3.,s+2.*m*d+4.*PI*d*d);
    let d = 1.;
    for (name,(body,v,s,m)) in [("oblate",&oblate),("prolate",&prolate)] {
        let (gv,ga) = steiner((*v,*s,*m),d);
        let g = grown(body,d,Join::Round).unwrap_or_else(|e| panic!("the {name} spheroid grown: {e}"));
        g.check(1e-7).unwrap();
        assert_eq!(g.faces().iter().map(|f| f.surface.kind()).collect::<Vec<_>>(),["offset"],"the {name} spheroid grown");
        close(&format!("the {name} spheroid grown"),volume(&g),gv);
        close("its area",total_area(&g),ga);
        let (sv,sa) = steiner((*v,*s,*m),-d);
        let h = shelled(body,&[],d,Side::In,Join::Round).unwrap_or_else(|e| panic!("the {name} spheroid hollowed: {e}"));
        h.check(1e-7).unwrap();
        close(&format!("the {name} spheroid hollowed"),volume(&h),v-sv);
        close("its area",total_area(&h),s+sa);
        let m = cad_kernel::mesh::mesh(&h,1e-3,0.1).unwrap();
        assert!((mesh_volume(&m)-volume(&h)).abs() < 1e-2*volume(&h),"meshed volume {}",mesh_volume(&m));
    }
    // a cube of 20 with the oblate spheroid its cavity: grown, the cube grows and the cavity
    // shrinks; shrunk, the cube shrinks and the cavity grows
    let (_,v,s,m) = oblate;
    let hollow = combined(&block([-10.;3],[10.;3]),&oblate.0,Op::Cut,0.).unwrap();
    let g = grown(&hollow,d,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    let (sv,sa) = steiner((v,s,m),-d);
    close("the hollow cube grown",volume(&g),steiner_box(20.,20.,20.,d)-sv);
    close("its area",total_area(&g),6.*400.+6.*PI*20.*d+4.*PI*d*d+sa);
    let k = shrunk(&hollow,d,Join::Round).unwrap();
    k.check(1e-7).unwrap();
    let (gv,ga) = steiner((v,s,m),d);
    close("the hollow cube shrunk",volume(&k),18f64.powi(3)-gv);
    close("its area",total_area(&k),6.*324.+ga);
}

/// **A spheroid's cavity is read on its surface beside its poles, and meshes closed**
/// (brep-bench's `shell/prolate-spheroid-hollowed` and `shell/oblate-spheroid-hollowed`): the
/// cavity's offset of the stretched ball's net, read from 1e-14 to 1e-3 of its parameters from
/// either pole, stands `d` along the spheroid's own normal from the net's point, to rounding — read
/// about the origin, the net's `S_u` there was a cancellation of the pole's coordinates, and the
/// prolate's cavity stood half a millimetre off its surface at 1e-12 and a micrometre off at
/// 1e-10 — and each hollowed spheroid meshed at the bench runner's sag (a ten-thousandth of its
/// size, or 1/200 of its thickness) is closed, every side of it used once each way: the cavities'
/// meshes folded at their poles, where the mesher refined toward a corner whose normal was a pole's
/// rounding.
#[test]
fn a_spheroids_cavity_is_read_on_its_surface_beside_its_poles_and_meshes_closed() {
    use cad_kernel::build::ellipsoid;
    use cad_kernel::geom::Surface;
    for (name,[a,c]) in [("prolate",[3.,6.]),("oblate",[6.,3.])] {
        let body = ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],[a,a,c]).unwrap();
        let h = shelled(&body,&[],1.,Side::In,Join::Round).unwrap();
        let (cavity,net,d) = h.faces().iter().find_map(|f| match &f.surface {
            Surface::Offset(_,n,d) => Some((&f.surface,n.clone(),*d)),
            _ => None,
        }).unwrap_or_else(|| panic!("the {name} spheroid's cavity is no offset"));
        // its poles, the ends of `v`, each a collapsed row of the net
        let [[u0,u1],[v0,v1]] = net.domain();
        for (end,into) in [(v0,1.),(v1,-1.)] {
            for e in [1e-14,1e-12,1e-10,1e-8,1e-6,1e-3] {
                for k in 0..7 {
                    let uv = [u0+(u1-u0)*(k as f64+0.3)/7.,end+into*e*(v1-v0)];
                    let s = net.d2_continued(uv[0],uv[1])[0];
                    let g = [s[0]/(a*a),s[1]/(a*a),s[2]/(c*c)];
                    let l = (g[0]*g[0]+g[1]*g[1]+g[2]*g[2]).sqrt();
                    let o = cavity.point(uv);
                    let off = |sign: f64| (0..3).map(|i| (o[i]-s[i]-sign*d*g[i]/l).powi(2)).sum::<f64>().sqrt();
                    let miss = off(1.).min(off(-1.));
                    assert!(miss <= 1e-11,"the {name} spheroid's cavity {e:e} from its pole at u {}: {miss:e} off",uv[0]);
                }
            }
        }
        let (v,area) = (volume(&h),total_area(&h));
        let m = cad_kernel::mesh::mesh(&h,(1e-4*h.size()).min(5e-3*v/area),0.1).unwrap();
        let open = open_sides(&m);
        assert_eq!(open,0,"the {name} spheroid hollowed: {open} sides of its mesh not used once each way");
    }
}

/// A ball cut by a plane leaning off its axis: the circle the plane cuts is no parallel of the
/// sphere's, and its face's sweep is the face scaled about the centre, walled by a cone's stretch.
#[test]
fn a_ball_cut_aslant_grown_is_steiners() {
    let (r,h,d) = (5f64,2f64,1f64);
    let n = { let n = [0.6f64.sin(),0.3,0.6f64.cos()]; let l = (n[0]*n[0]+n[1]*n[1]+n[2]*n[2]).sqrt(); n.map(|x| x/l) };
    let cut = kept(&sphere([0.;3],[0.,0.,1.],r).unwrap(),n.map(|x| x*h),n.map(|x| -x),0.).unwrap();
    let g = grown(&cut,d,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    // the ball less its cap past the plane, the circle of radius ρ turning by acos(h / r)
    let (c,rho) = (r-h,(r*r-h*h).sqrt());
    let (v0,s0) = (4.*PI*r*r*r/3.-PI*c*c*(3.*r-c)/3.,4.*PI*r*r-2.*PI*r*c+PI*rho*rho);
    let m = 4.*PI*r-2.*PI*c+(h/r).acos()*PI*rho;
    close("grown",volume(&g),v0+s0*d+m*d*d+4.*PI*d*d*d/3.);
    close("its area",total_area(&g),s0+2.*m*d+4.*PI*d*d);
}

/// **A surface moved along its normal keeps its parameters** (`Surface::normal_moved`): its point
/// at `(u, v)` is the surface's there moved `d` along its unit normal, and its normal there the
/// same — for a plane, a cylinder, a cone (one with its radius at its origin and one placed at
/// its apex opening against its axis, moved either way, its moved origin past the moved apex), a
/// sphere, a torus, a B-spline sheet and a spline swept along a line; an ellipse swept along a line
/// has none.
#[test]
fn a_surface_moved_along_its_normal_keeps_its_parameters() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::nurbs::Net;
    let f = Frame::new([0.3,-0.2,0.5],[0.,0.6,0.8],[1.,0.,0.]);
    let dish = Net::of(2,2,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,0.,1.,1.,1.],[(-3.,1.125),(0.,-1.125),(3.,1.125)].iter().map(|&(x,zx)| [(-3.,1.125),(0.,-1.125),(3.,1.125)].iter().map(|&(y,zy)| [x,y,zx+zy]).collect()).collect(),None);
    let parabola = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[-4.,0.,2.],[0.,1.,-2.],[4.,0.,2.]]).unwrap();
    // a meridian in the half-plane of the frame's `x`, clear of its axis
    let meridian = Curve::BSpline(Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],[[4.,0.],[7.,2.],[4.,5.]].map(|[x,z]| f.at([x,0.,z])).to_vec()).unwrap()));
    let oval = Curve::Ellipse(Frame::new(f.at([8.,0.,1.]),f.y,f.x),3.,2.);
    let (at,across) = ([0.3,2.,4.5],[0.2,0.5,0.8]);
    let surfaces: Vec<(Surface,Vec<f64>)> = vec![
        (Surface::Plane(f),vec![-1.,0.,2.]),
        (Surface::Cylinder(f,2.),vec![-1.,0.,2.]),
        (Surface::Cone(f,1.5,0.4),vec![0.,1.,2.]),
        (Surface::Cone(f,0.,-0.5),vec![-3.,-2.,-1.]),
        (Surface::Sphere(f,3.),vec![-1.,0.,1.]),
        (Surface::Torus(f,5.,2.),vec![0.5,2.,4.]),
        (Surface::BSpline(f,Arc::new(dish)),across.to_vec()),
        (Surface::Extrusion(f,Arc::new(Curve::BSpline(Arc::new(parabola)))),vec![-1.,0.,2.]),
        (Surface::Extrusion(f,Arc::new(Curve::Ellipse(f,3.,2.))),vec![-1.,0.,2.]),
        (Surface::Revolution(f,Arc::new(meridian)),across.to_vec()),
        (Surface::Revolution(f,Arc::new(oval)),at.to_vec()),
    ];
    for (s,vs) in &surfaces {
        let us: &[f64] = match s {
            Surface::BSpline(..) => &across,
            Surface::Extrusion(_,c) if matches!(**c,Curve::BSpline(_)) => &across,
            _ => &at,
        };
        for d in [0.7,-0.4] {
            let moved = s.normal_moved(d).unwrap_or_else(|| panic!("a {} moved by {d}",s.kind()));
            for &u in us { for &v in vs {
                let n = s.normal([u,v]).unwrap();
                let (want,got) = (cad_kernel::util::space::add(s.point([u,v]),n.map(|x| x*d)),moved.point([u,v]));
                assert!(cad_kernel::util::space::distance(want,got) <= 1e-10,"a {} moved by {d} at {u}, {v}: {got:?} against {want:?}",s.kind());
                let m = moved.normal([u,v]).unwrap();
                assert!(cad_kernel::util::space::distance(m,n) <= 1e-9,"a {} moved by {d} at {u}, {v}: its normal {m:?} against {n:?}",s.kind());
            } }
            // moved on and back it is the face it was
            assert!(matches!(s,Surface::BSpline(..) | Surface::Extrusion(..)) || moved.normal_moved(-d).is_some_and(|b| b.kind() == s.kind()));
        }
    }
}

/// **An ellipsoid's face cut aslant is thickened onto its own offset, its cut's edge ending where
/// its corner is** (#1030): the cut's highest point stands at the end of the sheet its face is
/// carried on, a hair past it by rounding, where the offset is read on the sheet's continuation and
/// the sheet was held at its edge, so the edge stepped from one place to the offset of another and
/// the solid came back with it six units off its corner. Its volume `∫∫∫ (S_u + h N_u) × (S_v +
/// h N_v) · N`, from the ellipsoid's own partials.
#[test]
fn an_ellipsoid_cut_aslant_is_thickened() {
    let ax = [5.,4.,6.];
    let (h,tilt) = (6.,0.3f64);
    let whole = cad_kernel::build::ellipsoid([0.,0.,3.],[0.,0.,1.],[1.,0.,0.],ax).unwrap();
    let b = kept(&whole,[0.,0.,h],[tilt.sin(),0.,-tilt.cos()],0.).unwrap();
    let side = (0..b.faces().len()).find(|&f| b.faces()[f].surface.kind() != "plane").unwrap();
    let sheet = sheet_of(&b,&[side]).unwrap();
    let gauss = |a: f64,b: f64,f: &dyn Fn(f64) -> f64| {
        let (w,rule) = ((b-a)/8.,crate::common::rounds::gauss_legendre(16));
        (0..8).map(|k| rule.iter().map(|&(x,g)| g*f(a+w*(k as f64+0.5*(x+1.)))).sum::<f64>()).sum::<f64>()*0.5*w
    };
    let det = |u: f64,v: f64,s: f64| {
        let ([su,cu],[sv,cv]) = ([u.sin(),u.cos()],[v.sin(),v.cos()]);
        let (p,pu,pv) = ([cv*cu,cv*su,sv],[-cv*su,cv*cu,0.],[-sv*cu,-sv*su,cv]);
        let by = |x: V,a: V| [x[0]*a[0],x[1]*a[1],x[2]*a[2]];
        let g = by(p,ax.map(|a| 1./a));
        let (l,n) = (norm(g),unit(g));
        let turned = |x: V| { let k = by(x,ax.map(|a| 1./a)); scale(sub(k,scale(n,dot(n,k))),1./l) };
        dot(cross(add(by(pu,ax),scale(turned(pu),s)),add(by(pv,ax),scale(turned(pv),s))),n)
    };
    for [a,z] in [[0.,0.5],[-0.5,0.]] {
        let want = 2.*PI/256.*(0..256).map(|k| {
            let u = 2.*PI*k as f64/256.;
            // the cut's height up the meridian, bisected
            let above = |v: f64| 3.+6.*v.sin()-h-5.*v.cos()*u.cos()*tilt.tan();
            let (mut lo,mut end) = (-0.5*PI,0.5*PI);
            for _ in 0..60 { let m = 0.5*(lo+end); if above(m) < 0. { lo = m } else { end = m } }
            gauss(-0.5*PI,end,&|v| gauss(a,z,&|s| det(u,v,s)))
        }).sum::<f64>();
        let thick = thickened(&sheet,[a,z],Join::Round).unwrap();
        thick.check(1e-7).unwrap();
        close(&format!("thickened over {a}, {z}"),volume(&thick),want);
    }
}

/// **A foot is the sheet's own whatever was asked before it** (#1030): the foot of each point of the
/// ellipsoid's cut, asked after each other's, is on the sheet, at the point, its normal out of the
/// ellipsoid. A rational sheet's end spans carried on come round again to the points it holds, and
/// from a foot across the pole a search settled there, the normal turned over: which points gave
/// one stood on the order they were asked in.
#[test]
fn a_foot_is_the_sheets_own_whatever_was_asked_before_it() {
    let whole = cad_kernel::build::ellipsoid([0.,0.,3.],[0.,0.,1.],[1.,0.,0.],[5.,4.,6.]).unwrap();
    let tilt = 0.3f64;
    let b = kept(&whole,[0.,0.,6.],[tilt.sin(),0.,-tilt.cos()],0.).unwrap();
    let b = cad_kernel::fit::on_nets(&b);
    let sheet = b.faces().iter().find_map(|f| if let Surface::BSpline(fr,n) = &f.surface { Some((*fr,n.clone())) } else { None });
    let (fr,net) = sheet.expect("the ellipsoid's face is its net");
    let domain = net.domain();
    let on = |i: usize,j: usize| net.point(2.*PI*i as f64/12.,domain[1][0]+(domain[1][1]-domain[1][0])*(j as f64+1.)/5.);
    let points: Vec<V> = (0..12).flat_map(|i| (0..5).map(move |j| (i,j))).map(|(i,j)| on(i,j)).collect();
    for d in [0.,0.5,-0.5] {
        let moved = Surface::Offset(fr,net.clone(),d);
        // the ellipsoid's outward normal
        let out = |p: V| unit([p[0]/25.,p[1]/16.,(p[2]-3.)/36.]);
        let side = { let (_,u,v) = net.d1(1.,0.); dot(cross(u,v),out(net.point(1.,0.))).signum() };
        for &a in &points { for &p in &points {
            let stand = |p: V| add(p,scale(out(p),side*d));
            moved.inverse(stand(a));
            let uv = moved.inverse(stand(p));
            let (_,u,v) = net.d1(uv[0],uv[1]);
            assert!((0..2).all(|k| uv[k] > domain[k][0]-1e-6 && uv[k] < domain[k][1]+1e-6),"{p:?} after {a:?}, {d} off: {uv:?}");
            assert!(norm(sub(net.point(uv[0],uv[1]),p)) < 1e-8,"{p:?} after {a:?}, {d} off: {uv:?}");
            assert!(side*dot(cross(u,v),out(p)) > 0.,"{p:?} after {a:?}, {d} off: turned over");
        } }
    }
}

/// **A sheet is not searched for a point it does not hold** (`geom::offset_jet`): a march along the
/// offset within a quarter round run on past its end, round its circle, where no span of the sheet
/// stands, reads no patch of it.
#[test]
fn a_foot_past_a_rational_sheets_end_does_not_search_the_sheet() {
    use cad_kernel::nurbs::Net;
    let row = [([12.,2.],1.),([12.,4.],FRAC_1_SQRT_2),([10.,4.],1.)];
    let poles = row.iter().map(|&([x,y],_)| vec![[x,y,0.],[x,y,3.]]).collect();
    let weights = row.iter().map(|&(_,w)| vec![w,w]).collect();
    let net = Arc::new(Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],poles,Some(weights)));
    net.check().unwrap();
    let (x,u,v) = net.d1(0.5,0.5);
    let inward = 0.5*dot(cross(u,v),sub([10.,2.,1.5],x)).signum();
    let moved = Surface::Offset(Frame::WORLD,net,inward);
    let c = cad_kernel::util::context::Context::new();
    moved.inverse(moved.point([0.99,0.5]));
    c.run(|| {
        for k in 0..200 {
            let u = 1.+0.002*k as f64;
            let p = moved.point([u,0.5]);
            let foot = moved.inverse(p);
            assert!((foot[0]-u).abs() < 1e-9 && norm(sub(moved.point(foot),p)) < 1e-9,"{u}: {foot:?}");
        }
    });
    assert_eq!(c.counts().patches(),0,"patches read for the sheet's own foot");
}

/// **A foot on a rational sheet's continuation is kept where the sheet elsewhere is as near**
/// (`geom::offset_jet`): a wall `y = 3.75`, a slant and a quarter round of radius 2, whose last span
/// carried on goes on round its circle and back down across the wall. The offset half a unit outside
/// it, followed round as a march follows it, crosses the wall's own offset 60 degrees on: every foot
/// stays on the round, there too, where the wall is nearer by a hair. (Given the wall's, the
/// 3DBenchy hull's well foot rounded 1.3 was refused, its contact read 0.1 off its seam.)
#[test]
fn a_foot_on_a_sheets_continuation_is_kept_across_the_sheet() {
    use cad_kernel::nurbs::Net;
    let row = [([4.,3.75],1.),([6.5,3.75],1.),([9.,3.75],1.),([10.5,2.875],1.),([12.,2.],1.),([12.,4.],FRAC_1_SQRT_2),([10.,4.],1.)];
    let poles = row.iter().map(|&([x,y],_)| vec![[x,y,0.],[x,y,3.]]).collect();
    let weights = row.iter().map(|&(_,w)| vec![w,w]).collect();
    let net = Arc::new(Net::of(2,1,vec![0.,0.,0.,1.,1.,2.,2.,3.,3.,3.],vec![0.,0.,1.,1.],poles,Some(weights)));
    net.check().unwrap();
    let (x,u,v) = net.d1(2.5,0.5);
    let d = 0.5*dot(cross(u,v),sub(x,[10.,2.,1.5])).signum();
    let moved = Surface::Offset(Frame::WORLD,net,d);
    let mut crossed = 0;
    for k in 0..=2000 {
        let a = -0.2+1.5*k as f64/2000.;
        let p = [10.-2.5*a.sin(),2.+2.5*a.cos(),1.5];
        // how far within the wall's own offset it still is, the wall nearer than the round
        let within = p[1]-3.25;
        crossed += (within > 0. && within < 5e-3) as usize;
        let uv = moved.inverse(p);
        assert!(uv[0] > 2. && norm(sub(moved.point(uv),p)) < 1e-7,"{a} round, {within} within the wall's offset: {uv:?}");
    }
    assert!(crossed > 1,"{crossed} points by the crossing");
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

/// A cone's face moved inward past where its frame's radius is nothing (`apex_cone_thickened_inward`):
/// thickened, its volume is its closed form.
#[test]
fn a_cone_placed_at_its_apex_is_thickened_inward() {
    let (solid,want) = apex_cone_thickened_inward();
    solid.check(1e-7).unwrap();
    close("volume",volume(&solid),want);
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

/// Steiner's formula for `cut_cone(β)` grown by `d`: its volume and area.  Over the polar angle
/// `φ`, the generator meets the plane at height `z_t(φ) = (c + R₀ T cos φ)/(1 − m T cos φ)`
/// (`T = tan β`), radius `ρ_t = R₀ + m z_t`.  Its volume by the divergence of `(0, 0, z)`: the
/// side's `−m (R₀ z_t²/2 + m z_t³/3)` and the top's `c ρ_t²/2 + T cos φ ρ_t³/3`, each over a turn;
/// its area the base's, the side's `√(1 + m²) (R₀ z_t + m z_t²/2)` and the top's ellipse's; its
/// integrated mean curvature the side's `z_t / 2` (its curvature `cos α / ρ`), the base circle's
/// angle between its faces' normals, `acos(m / √(1 + m²))`, along half of it, and the ellipse's
/// angle `acos(n_side · n_top)` along half of it — a convex body's.
fn steiner_cut_cone(beta: f64,d: f64) -> (f64,f64) {
    let (r0,m,c,t) = (3f64,-1f64/3.,3f64,beta.tan());
    let w = (1.+m*m).sqrt();
    let zt = |p: f64| (c+r0*t*p.cos())/(1.-m*t*p.cos());
    let dzt = |p: f64| {
        let (n,dn,dd) = (c+r0*t*p.cos(),-r0*t*p.sin(),m*t*p.sin());
        let den = 1.-m*t*p.cos();
        (dn*den-n*dd)/(den*den)
    };
    let v0 = turn(|p| { let (z,rho) = (zt(p),r0+m*zt(p)); -m*(r0*z*z/2.+m*z*z*z/3.)+c*rho*rho/2.+t*p.cos()*rho.powi(3)/3. });
    let s0 = PI*r0*r0+turn(|p| { let (z,rho) = (zt(p),r0+m*zt(p)); w*(r0*z+m*z*z/2.)+rho*rho/2./beta.cos() });
    let top = [-beta.sin(),0.,beta.cos()];
    let crease = turn(|p| {
        let (z,dz) = (zt(p),dzt(p));
        let (rho,drho) = (r0+m*z,m*dz);
        let e = [drho*p.cos()-rho*p.sin(),drho*p.sin()+rho*p.cos(),dz];
        let n = [p.cos()/w,p.sin()/w,-m/w];
        (n[0]*top[0]+n[1]*top[1]+n[2]*top[2]).acos()*(e[0]*e[0]+e[1]*e[1]+e[2]*e[2]).sqrt()
    });
    let mean = turn(|p| zt(p)/2.)+PI*r0*(m/w).acos()+crease/2.;
    (v0+s0*d+mean*d*d+4.*PI*d*d*d/3.,s0+2.*mean*d+4.*PI*d*d)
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

/// A frustum cut aslant: its side meets the slanted top in an ellipse no parameter line of the
/// cone is, and a cone's move along its normal is no map of space, so its side's sweep is the face
/// on its cone moved along the normal with its parameters kept (`Surface::normal_moved`, the
/// cone's origin stood back along its axis), its edges carried along the normal
/// (`parallel::Parallel`), walled by the ruled sheet of the normals along the ellipse.  Grown, it is
/// Steiner's formula, a convex body's.
#[test]
fn a_cone_cut_aslant_grown_is_steiners() {
    for (beta,d) in [(PI/6.,1.),(PI/5.,0.5)] {
        let cut = cut_cone(beta);
        close(&format!("cut at {beta}: its volume"),volume(&cut),steiner_cut_cone(beta,0.).0);
        let g = grown(&cut,d,Join::Round).unwrap();
        g.check(1e-7).unwrap();
        let (v,a) = steiner_cut_cone(beta,d);
        close(&format!("grown by {d} at {beta}: its volume"),volume(&g),v);
        close(&format!("grown by {d} at {beta}: its area"),total_area(&g),a);
    }
}

/// The torus about `z` of middle radius 5 and tube `r` kept below the plane `z = c + x tan β`,
/// which cuts every meridian circle (a ring, two spiric curves round it).
pub(crate) fn cut_torus(r: f64,beta: f64,c: f64) -> Brep {
    kept(&torus([0.;3],[0.,0.,1.],5.,r).unwrap(),[0.,0.,c],[beta.sin(),0.,-beta.cos()],0.).unwrap()
}

/// The ring `cut_torus(r, β, c)`'s volume, area and integrated mean curvature, in closed form over
/// its meridians.  At `u` the line `z = c + ρ k` (`k = T cos u`) leaves below it the arc
/// `v − φ ∈ [π − asin s, 2π + asin s]` of the meridian `ρ = R + r cos v`, `z = r sin v`
/// (`φ = atan k`, `s = (R k + c)/(r √(1 + k²))`).  Its volume by the divergence of `(0, 0, z)`:
/// the torus's `r² (R (v/2 − sin 2v/4) + r sin³ v/3)` across the arc and the plane's between its
/// two curves, `c (ρ_o² − ρ_i²)/2 + T cos u (ρ_o³ − ρ_i³)/3`; its area the torus's
/// `r (R v + r sin v)` across the arc and the plane's `(ρ_o² − ρ_i²)/2 / cos β`; its mean curvature
/// the torus's `(R v + 2 r sin v)/2` across the arc and, along each curve, half the angle between
/// its faces' normals, `|E'| = √(ρ² + r² v'²)`.
fn cut_torus_measures(r: f64,beta: f64,c: f64) -> (f64,f64,f64) {
    let (big,t) = (5f64,beta.tan());
    let arc = |u: f64| cut_torus_arc(r,beta,c,u);
    let across = |g: &dyn Fn(f64) -> f64,u: f64| { let [a,b] = arc(u).0; g(b)-g(a) };
    let rho = |v: f64| big+r*v.cos();
    let plane = |u: f64| { let [i,o] = arc(u).0.map(rho); (i,o) };
    let v0 = turn(|u| across(&|v| r*r*(big*(v/2.-(2.*v).sin()/4.)+r*v.sin().powi(3)/3.),u))
        +turn(|u| { let (i,o) = plane(u); c*(o*o-i*i)/2.+t*u.cos()*(o.powi(3)-i.powi(3))/3. });
    let s0 = turn(|u| across(&|v| r*(big*v+r*v.sin()),u))+turn(|u| { let (i,o) = plane(u); (o*o-i*i)/2./beta.cos() });
    let top = [-beta.sin(),0.,beta.cos()];
    let crease = |u: f64,v: f64,dv: f64| {
        let n = [v.cos()*u.cos(),v.cos()*u.sin(),v.sin()];
        (n[0]*top[0]+n[1]*top[1]+n[2]*top[2]).acos()*(rho(v)*rho(v)+r*r*dv*dv).sqrt()
    };
    let mean = turn(|u| across(&|v| (big*v+2.*r*v.sin())/2.,u))
        +turn(|u| { let (v,dv) = arc(u); (crease(u,v[0],dv[0])+crease(u,v[1],dv[1]))/2. });
    (v0,s0,mean)
}

/// A torus cut aslant by a plane through every meridian is a ring bounded by two spiric curves,
/// no parameter line of the torus: its face's sweep is the face on the torus of the tube grown or
/// shrunk, its edges carried along the normal (`parallel::Parallel`), walled by the ruled sheets of
/// the normals along the curves.  Shrunk, it is the ring of the tube shrunk under the plane moved
/// in, the eroded meet being the meet of the eroded sets; the torus's face lifted out as a sheet
/// and thickened by `t` either way is `∫∫ ∫ (1 + h/r)(1 + h cos v/ρ) dh dA` over its arcs, in closed
/// form, `t r (R v + r sin v) ± t²/2 (R v + 2 r sin v) + t³/3 sin v` across each.  (Grown, it is
/// `a_torus_cut_aslant_grown_is_steiners`.)
#[test]
fn a_torus_cut_aslant_shrunk_and_its_face_thickened() {
    let (r,beta,c) = (2.,12f64.to_radians(),0.4);
    let ring = cut_torus(r,beta,c);
    close("the ring's volume",volume(&ring),cut_torus_measures(r,beta,c).0);
    let d = 0.5;
    let s = shrunk(&ring,d,Join::Round).unwrap();
    s.check(1e-7).unwrap();
    close("shrunk: its volume",volume(&s),cut_torus_measures(r-d,beta,c-d/beta.cos()).0);
    let tori: Vec<usize> = (0..ring.faces().len()).filter(|&f| ring.faces()[f].surface.kind() == "torus").collect();
    let sheet = sheet_of(&ring,&tori).unwrap();
    assert!(sheet.faces().iter().all(|f| !f.reversed));
    for t in [0.5f64,-0.5] {
        let th = thickened(&sheet,if t > 0. { [0.,t] } else { [t,0.] },Join::Round).unwrap();
        th.check(1e-7).unwrap();
        let big = 5f64;
        let want = cut_torus_turn(r,beta,c,&|v| t.abs()*r*(big*v+r*v.sin())+t*t.abs()/2.*(big*v+2.*r*v.sin())+t*t*t.abs()/3.*v.sin());
        close(&format!("thickened by {t}"),volume(&th),want);
    }
}

/// **A torus cut aslant, grown, is Steiner's** (#1034): the ring `cut_torus(2, 12°, 0.4)` grown
/// by a half, well within its reach (its inner equator's concave radius, 3), is its tube formula
/// `V + S d + M d² + (4π/3) χ d³` — its Euler characteristic `χ` nought, a ring's, so no ball's
/// worth at its corners — and its area `S + 2 M d`, `V`, `S` and `M` in closed form over its
/// meridians (`cut_torus_measures`).  Its edges are the plane's spiric curves, traced: the ball's
/// tube along each is a face family read over the trace, which `offset::swept_tube` refused while
/// a trace's pace stepped at every one of its points (#1030 dropped this gate for that), and builds
/// now that it runs on smoothly through them.
#[test]
fn a_torus_cut_aslant_grown_is_steiners() {
    let (r,beta,c) = (2.,12f64.to_radians(),0.4);
    let (v,s,m) = cut_torus_measures(r,beta,c);
    let d = 0.5;
    let g = grown(&cut_torus(r,beta,c),d,Join::Round).unwrap();
    g.check(1e-7).unwrap();
    close("grown: its volume",volume(&g),v+s*d+m*d*d);
    close("grown: its area",total_area(&g),s+2.*m*d);
}

/// The arc `cut_torus(r, β, c)` keeps of its meridian at `u`, `[v_a, v_b]` (`cut_torus_measures`),
/// and its ends' rates in `u`.
fn cut_torus_arc(r: f64,beta: f64,c: f64,u: f64) -> ([f64;2],[f64;2]) {
    let (big,t) = (5f64,beta.tan());
    let (k,dk) = (t*u.cos(),-t*u.sin());
    let q = 1.+k*k;
    let s = (big*k+c)/(r*q.sqrt());
    assert!(s.abs() < 1.,"the plane misses the meridian at {u}");
    let ds = dk*(big-c*k)/(r*q.powf(1.5))/(1.-s*s).sqrt();
    let (phi,dphi) = (k.atan(),dk/q);
    ([phi+PI-s.asin(),phi+2.*PI+s.asin()],[dphi-ds,dphi+ds])
}

/// `∫ (g(v_b) − g(v_a)) du` over the arcs `cut_torus(r, β, c)` keeps of its meridians.
fn cut_torus_turn(r: f64,beta: f64,c: f64,g: &dyn Fn(f64) -> f64) -> f64 {
    turn(|u| { let [a,b] = cut_torus_arc(r,beta,c,u).0; g(b)-g(a) })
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

#[test]
fn a_box_shelled_open_at_its_top_inward_outward_and_sharp() {
    let b = block([0.,0.,0.],[10.,8.,6.]);
    let top = faces_through(&b,&[[5.,4.,6.]]);
    close("inward",volume(&shelled(&b,&top,1.,Side::In,Join::Round).unwrap()),480.-8.*6.*5.);
    close("closed",volume(&shelled(&b,&[],1.,Side::In,Join::Round).unwrap()),480.-8.*6.*4.);
    close("walls meeting",volume(&shelled(&b,&top,4.,Side::In,Join::Round).unwrap()),480.);
    close("outward, sharp",volume(&shelled(&b,&top,1.,Side::Out,Join::Sharp).unwrap()),12.*10.*7.-480.);
    // outward: the box grown, cut off at the top's plane, less the box
    close("outward",volume(&shelled(&b,&top,1.,Side::Out,Join::Round).unwrap()),296.+47.*PI/3.);
}

/// The L of brep-bench's shell cases: (0, 0), (20, 0), (20, 20), (15, 20), (15, 5), (0, 5), 20 deep;
/// and its step, the face y = 5.
fn stepped_l() -> (Brep,Vec<usize>) {
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],
        loops:vec![poly(&[[0.,0.,0.],[20.,0.,0.],[20.,20.,0.],[15.,20.,0.],[15.,5.,0.],[0.,5.,0.]])]};
    let l = prism(&section,0.,20.).unwrap();
    let step = faces_through(&l,&[[7.5,5.,10.]]);
    (l,step)
}

/// An outward shell ends where its opening is, not across the opening's whole plane (brep-bench's
/// shell/l-block-open-at-its-step-outward-sharp): an L open at its step keeps the tall leg's walls
/// past the step's plane, and the riser's wall stands on the opening's edge.  Cut off at the whole
/// plane, the leg's walls went with it (904 for 1868).
#[test]
fn an_l_shelled_outward_open_at_its_step_keeps_the_walls_past_its_plane() {
    let (l,step) = stepped_l();
    // sharp: the moved faces' outline (−1, −1), (21, −1), (21, 21), (14, 21), (14, 5), (−1, 5),
    // 244 in area, from z = −1 to 21, less the L
    let sharp = shelled(&l,&step,1.,Side::Out,Join::Sharp).unwrap();
    close("sharp",volume(&sharp),22.*244.-3500.);
    close("sharp's area",total_area(&sharp),1670.+2094.+50.);
    // rounded: its walls' slabs (65 round the sides, 20 deep; the L's 175 above and below), the
    // quarter cylinders along the 65 of convex edges round the top and the bottom, the four convex
    // corners' quarter cylinders up the sides and eighths of a ball top and bottom; what the
    // step's own rounds keep on the L's side of its plane lies within these
    let round = shelled(&l,&step,1.,Side::Out,Join::Round).unwrap();
    close("round",volume(&round),1650.+323.*PI/6.);
}

/// A block whose top slopes, open at it: its walls meet the opening aslant.  Rounded, the wall that
/// runs past the plane is cut off at it and the one that falls short of it is met by the top's own
/// round: the block grown by 1 kept behind the top's plane, less the block.  Sharp, each moved wall
/// would have to be carried on to the plane, and is refused.
#[test]
fn a_shell_meeting_its_opening_aslant_is_cut_off_rounded_and_refused_sharp() {
    // the section in x and z: (0, 0), (10, 0), (10, 6), (0, 4), 8 deep along y
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,1.,0.],
        loops:vec![poly(&[[0.,0.,0.],[0.,0.,4.],[10.,0.,6.],[10.,0.,0.]])]};
    let b = prism(&section,0.,8.).unwrap();
    let top = faces_through(&b,&[[5.,4.,5.]]);
    // the section's area kept behind the top's line, grown by r: the section, the slabs of its
    // other three sides (the left one less what runs past the line), the bottom corners' quarter
    // discs and the right top corner's sector up to the line, atan 0.2 wide: 50 + 20r + c r²;
    // along y the slices, 8 of them at r = 1 and the ends' at r = √(1 − y²)
    let c = PI/2.+0.2f64.atan()/2.-0.1;
    let want = 8.*(70.+c)+2.*(50.+20.*PI/4.+c*2./3.)-8.*50.;
    close("round",volume(&shelled(&b,&top,1.,Side::Out,Join::Round).unwrap()),want);
    let refused = shelled(&b,&top,1.,Side::Out,Join::Sharp).unwrap_err();
    assert!(refused.msg.contains("aslant"),"{refused}");
}

/// A rounded plate's corners swept in past their axis: what lies past it is its neighbours'.
#[test]
fn a_rounded_tray_shelled_past_its_rounds() {
    use std::f64::consts::FRAC_PI_2;
    let (lo,hi,r) = ([0.,0.],[20.,14.],2.);
    let corners = [([hi[0]-r,lo[1]+r],-FRAC_PI_2),([hi[0]-r,hi[1]-r],0.),([lo[0]+r,hi[1]-r],FRAC_PI_2),([lo[0]+r,lo[1]+r],PI)];
    let mut edges = Vec::new();
    for k in 0..4 {
        let (c,a) = corners[k];
        edges.push(ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],[0.,0.,1.],[1.,0.,0.]),r,span:Some([a,a+FRAC_PI_2])});
        let (n,b) = corners[(k+1)%4];
        edges.push(ProfileEdge::Line {a:[c[0]+r*(a+FRAC_PI_2).cos(),c[1]+r*(a+FRAC_PI_2).sin(),0.],b:[n[0]+r*b.cos(),n[1]+r*b.sin(),0.]});
    }
    let plate = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()},0.,10.).unwrap();
    let top = faces_through(&plate,&[[10.,7.,10.]]);
    close("rounds consumed",volume(&shelled(&plate,&top,3.,Side::In,Join::Round).unwrap()),1856.+40.*PI);
}

/// A moved wall runs on across a face left open until it meets it: inside a ball's cap the cavity
/// is the inner ball, which the opening never reaches.
#[test]
fn a_wall_runs_on_to_its_opening() {
    let cap = kept(&sphere([0.,0.,0.],[0.,0.,1.],5.).unwrap(),[0.,0.,4.5],[0.,0.,-1.],0.).unwrap();
    let flat = faces_through(&cap,&[[0.5,0.5,4.5]]);
    close("sealed",volume(&shelled(&cap,&flat,1.,Side::In,Join::Round).unwrap()),641.*PI/8.);
}

/// **A wall that turns runs on only to meet itself** (`offset::open_sides`): a tank's inner cylinder
/// runs on under its open flat, which it never reaches, from one side of it to the other; a round
/// between an open face and a kept one stops at its edge, and what is within the wall of it past
/// there is the tube about the edge (`offset::rims`), where carried on round it stood a pipe in
/// the cavity: a block with every edge rounded, open at its top; one rounded edge, open on either
/// side of it; a slot's two flats, its ends the rounds; and the round meeting the open face at a
/// slant as smoothly.
#[test]
fn a_round_beside_an_opening_is_not_carried_round() {
    use cad_kernel::geom::tolerance;
    use cad_kernel::rounds::rounded;
    let opened = |b: &Brep,on: &[V],t: f64| {
        let open = faces_through(b,on);
        assert_eq!(open.len(),on.len());
        let h = hollow(b,&open,t,Join::Round).unwrap_or_else(|e| panic!("open at {on:?} by {t}: {e}"));
        h.check(1e-7).unwrap();
        let s = shelled(b,&open,t,Side::In,Join::Round).unwrap();
        s.check(1e-7).unwrap();
        close("the shell and its hollow",volume(&s)+volume(&h),volume(b));
        volume(&h)
    };
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]};
    let arc = |c: [f64;2],r: f64,a: f64,z: f64| ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],[0.,0.,1.],[1.,0.,0.]),r,span:Some([a,z])};
    let raised = |edges| prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()},0.,8.).unwrap();
    // every edge rounded to `r`: the core, and over it to the top a slab `t` deep whose sides run
    // in by the quarter circles about the opening's edges
    let (b,r) = (block([0.;3],[10.,8.,6.]),1.5);
    let round = rounded(&b,&(0..b.edges().len()).collect::<Vec<_>>(),r,tolerance(b.size())).unwrap();
    for t in [0.5,1.,r-1e-7,r] {
        let v = rounded_box(10.-2.*t,8.-2.*t,6.-2.*t,(r-t).max(0.)).0+35.*t-6.*PI*t*t+8.*t*t*t/3.;
        let got = opened(&round,&[[5.,4.,6.]],t);
        assert!((got-v).abs() <= if (r-t).abs() < 1e-6 && t != r { 5e-7 } else { 1e-9 }*v,"open at its top by {t}: {got} against {v}");
    }
    let one = raised(vec![line([0.,0.],[10.,0.]),line([10.,0.],[10.,6.]),line([10.,6.],[3.,6.]),arc([3.,3.],3.,PI/2.,PI),line([0.,3.],[0.,0.])]);
    close("one round, open above it",opened(&one,&[[6.,6.,4.]],1.),6.*(34.+0.75*PI));
    close("one round, open beside it",opened(&one,&[[0.,1.,4.]],1.),6.*(30.+0.75*PI));
    let slot = raised(vec![line([-4.,-3.],[4.,-3.]),arc([4.,0.],3.,-PI/2.,PI/2.),line([4.,3.],[-4.,3.]),arc([-4.,0.],3.,PI/2.,1.5*PI)]);
    close("a slot, its flats open",opened(&slot,&[[0.,3.,4.],[0.,-3.,4.]],1.),6.*(48.+3.*PI));
    // the round turned short of the top by `lean`, against its limit: nearer it, as the lean closes
    let slant = |lean: f64| {
        let (x,y) = (3.*lean.sin(),3.*lean.cos());
        opened(&raised(vec![line([-9.,-4.],[3.,-4.]),line([3.,-4.],[3.,0.]),arc([0.,0.],3.,0.,PI/2.-lean),line([x,y],[-9.,y]),line([-9.,y],[-9.,-4.])]),&[[-3.,y,4.]],1.)
    };
    let smooth = slant(0.);
    for lean in [1e-3,1e-2] { assert!((slant(lean)-smooth).abs() <= 20.*lean,"at a slant of {lean}: {} against {smooth}",slant(lean)); }
    // a tank's flat, above its inner cylinder
    let a = 0.9f64.acos();
    let tank = raised(vec![arc([0.,0.],5.,PI/2.+a,2.5*PI-a),line([5.*a.sin(),4.5],[-5.*a.sin(),4.5])]);
    close("a tank sealed under its flat",opened(&tank,&[[0.,4.5,4.]],1.),6.*16.*PI);
}

/// Sheets lifted off solids, thickened: an open box out of its cube with rounded and sharp
/// edges, and a bend thickened past its own radius, whose moved bend turns inside out.
#[test]
fn sheets_thickened() {
    let cube = block([0.,0.,0.],[10.,10.,10.]);
    let walls = faces_through(&cube,&[[5.,5.,0.],[0.,5.,5.],[10.,5.,5.],[5.,0.,5.],[5.,10.,5.]]);
    let tray = sheet_of(&cube,&walls).unwrap();
    close("rounded",volume(&thickened(&tray,[0.,1.],Join::Round).unwrap()),5.*100.+8.*PI*10./4.+4.*PI/6.);
    close("sharp",volume(&thickened(&tray,[0.,1.],Join::Sharp).unwrap()),12.*12.*11.-1000.);
    close("inward",volume(&thickened(&tray,[-1.,0.],Join::Round).unwrap()),1000.-8.*8.*9.);
    let bend = Frame::new([0.,0.,2.],[0.,1.,0.],[1.,0.,0.]);
    let section = Profile {origin:[0.;3],normal:[0.,1.,0.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a:[-10.,0.,0.],b:[0.,0.,0.]},
        ProfileEdge::Arc {frame:bend,r:2.,span:Some([0.,std::f64::consts::FRAC_PI_2])},
        ProfileEdge::Line {a:[2.,0.,2.],b:[2.,0.,12.]},ProfileEdge::Line {a:[2.,0.,12.],b:[-10.,0.,12.]},
        ProfileEdge::Line {a:[-10.,0.,12.],b:[-10.,0.,0.]}]]};
    let solid = prism(&section,0.,8.).unwrap();
    let flange = sheet_of(&solid,&faces_through(&solid,&[[-5.,4.,0.],[2f64.sqrt(),4.,2.-2f64.sqrt()],[2.,4.,7.]])).unwrap();
    let (l,r,t,w) = (10.,2.,3.,8.);
    close("past its bend",volume(&thickened(&flange,[-t,0.],Join::Round).unwrap()),w*(2.*l*t-(t-r)*(t-r)+PI*r*r/4.));
    let hemi = kept(&sphere([0.,0.,0.],[0.,0.,1.],5.).unwrap(),[0.,0.,0.],[0.,0.,1.],0.).unwrap();
    let dome = sheet_of(&hemi,&faces_through(&hemi,&[[3.,0.,4.]])).unwrap();
    close("to its centre",volume(&thickened(&dome,[-5.,0.],Join::Round).unwrap()),2.*PI*125./3.);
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
    use cad_kernel::nurbs::Net;
    let z = a*a/8.;
    let xs = [(-a,z),(0.,-z),(a,z)];
    let net = Net::of(2,2,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,0.,1.,1.,1.],xs.iter().map(|&(x,zx)| xs.iter().map(|&(y,zy)| [x,y,zx+zy]).collect()).collect(),None);
    let dish = cad_kernel::build::sheet(net).unwrap();
    thickened(&dish,toward_focus(&dish,h),Join::Round).unwrap()
}

/// A spline sheet with no offset in closed form, the parabolic trough (brep-bench's
/// thicken/parabolic-trough: `z = x²/8` as a quadratic Bézier swept 10 along `y`), thickened by 1
/// toward its focus on its exact offset (`Surface::Offset`), not a fitted one: its moved face on
/// the sheet's offset, its edges the sheet's carried along its normal (`parallel::Parallel`), its ends
/// the plane strips between the parabola and its offset curve, its sides the normals' strips. Its
/// volume `h (t L − t² θ / 2)`, `L` the parabola's length and `θ` the turn of its tangent, and its
/// area the four faces' closed forms; thickened past its least radius of curvature, 4 at the
/// vertex, the sweep folds, and it is refused.
#[test]
fn a_spline_sheet_is_thickened_on_its_exact_offset() {
    let trough = parabolic_trough();
    let t = thickened(&trough,toward_focus(&trough,1.),Join::Round).unwrap();
    t.check(1e-7).unwrap();
    let mut kinds: Vec<&str> = t.faces().iter().map(|f| f.surface.kind()).collect();
    kinds.sort();
    assert_eq!(kinds,["bspline","offset","plane","plane","plane","plane"]);
    let (l,theta) = (4.*2f64.sqrt()+4.*1f64.asinh(),PI/2.);
    close("volume",volume(&t),10.*(l-theta/2.));
    close("area",total_area(&t),10.*(2.*l-theta)+2.*(l-theta/2.)+20.);
    let m = cad_kernel::mesh::mesh(&t,1e-3,0.1).unwrap();
    assert!((mesh_volume(&m)-volume(&t)).abs() < 1e-2*volume(&t),"meshed volume {}",mesh_volume(&m));
    let e = thickened(&trough,toward_focus(&trough,5.),Join::Round).unwrap_err();
    assert!(e.msg.contains("folds"),"{e}");
}

fn parabolic_trough() -> Brep {
    use cad_kernel::nurbs::Net;
    let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],vec![vec![[-4.,0.,2.],[-4.,10.,2.]],vec![[0.,0.,-2.],[0.,10.,-2.]],vec![[4.,0.,2.],[4.,10.,2.]]],None);
    cad_kernel::build::sheet(net).unwrap()
}

/// The curved parallel rims of the public parabolic trough are fitted to the requested STEP
/// tolerance (#2017). The default fit already writes a valid solid, but its rims are farther off.
#[test]
fn a_step_offset_fits_its_parallel_rims_to_the_requested_tolerance() {
    use cad_kernel::geom::Curve;
    use cad_kernel::topo::EdgeCurve;
    use cad_kernel::step::{Fit,write_stating};
    let sheet = parabolic_trough();
    let trough = thickened(&sheet,toward_focus(&sheet,1.),Join::Round).unwrap();
    let tol = 1e-6;
    let (step,stated,_) = write_stating(&trough,"trough",tol,Fit::stated(tol)).unwrap();
    assert!(stated <= tol,"the file states {stated:e} mm for a request of {tol:e}");
    let read = cad_kernel::step_read::read(&step).unwrap().remove(0).brep;
    read.check(tol).unwrap();
    let placed = cad_kernel::query::Located::new(&read,tol);
    let mut curved = 0;
    for edge in trough.edges() {
        let EdgeCurve::Curve(Curve::Defined(d)) = &edge.curve else { continue };
        let halfway = edge.point((edge.t[0]+edge.t[1])/2.,trough.vertices());
        // The two curved rims have their middles on x = 0.
        if d.kind() != "parallel" || halfway[0].abs() > tol { continue }
        curved += 1;
        let best = (0..read.edges().len() as u32).min_by(|&a,&b| placed.nearest(a,halfway).1.total_cmp(&placed.nearest(b,halfway).1)).unwrap();
        for k in 0..97 {
            let t = edge.t[0]+(edge.t[1]-edge.t[0])*(k as f64+0.37)/97.;
            let miss = placed.nearest(best,edge.point(t,trough.vertices())).1;
            assert!(miss <= tol/2.,"parallel rim {curved} at {t}: {miss:e} mm off");
        }
    }
    assert_eq!(curved,2);
}

/// **A turned profile moved is fitted to the requested tolerance**, as the edges on it are (#2017): a
/// vase shrunk, its side turned from its spline's parallel, states the tolerance asked.
#[test]
fn a_step_offset_fits_a_turned_profile_to_the_requested_tolerance() {
    use cad_kernel::build::{revolve,Profile,ProfileEdge};
    use cad_kernel::step::{write_stating,Fit};
    let side = cad_kernel::nurbs::BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],
        vec![[4.,0.,0.],[6.,0.,3.],[3.,0.,7.],[4.,0.,10.]]).unwrap();
    let line = |a,b| ProfileEdge::Line {a,b};
    let vase = revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![ProfileEdge::Spline(std::sync::Arc::new(side)),
        line([4.,0.,10.],[0.,0.,10.]),line([0.,0.,10.],[0.;3]),line([0.;3],[4.,0.,0.])]]},[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let inner = cad_kernel::shrunk(&vase,0.3,Join::Round).unwrap();
    let want = cad_kernel::props::volume(&inner);
    for tol in [1e-7,1e-6,1e-5] {
        let (step,stated,_) = write_stating(&inner,"vase",tol,Fit::stated(tol)).unwrap();
        assert!(stated <= tol,"the file states {stated:e} mm for a request of {tol:e}");
        let read = cad_kernel::step_read::read(&step).unwrap().remove(0).brep;
        read.check(tol).unwrap();
        // (no farther off than the tolerance over the side's area)
        assert!((cad_kernel::props::volume(&read)-want).abs() <= 400.*tol);
    }
}

/// A lens `y = ±(4 − x²/4)`, 6 deep, its two walls spline sheets meeting along two sharp edges:
/// what a lofted hull is made of, with a closed form.
fn lens() -> Brep {
    use cad_kernel::nurbs::Net;
    let wall = |s: f64| Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],
        [[-4.,0.],[0.,8.*s],[4.,0.]].map(|[x,y]| vec![[x,y,0.],[x,y,6.]]).to_vec(),None);
    let cap = |z: f64| {
        let arc = |s: f64| { let p = [[-4.*s,0.,z],[0.,-8.*s,z],[4.*s,0.,z]]; ProfileEdge::Spline(Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],p.to_vec()).unwrap())) };
        cad_kernel::build::face(&Profile {origin:[0.,0.,z],normal:[0.,0.,1.],loops:vec![vec![arc(1.),arc(-1.)]],names:Vec::new()}).unwrap()
    };
    let b = cad_kernel::sew::sewn(&[cad_kernel::build::sheet(wall(1.)).unwrap(),cad_kernel::build::sheet(wall(-1.)).unwrap(),cap(0.),cap(6.)],1e-7).unwrap();
    close("the lens",volume(&b),6.*2.*(32.-32./3.));
    b
}

/// The section of the lens at least `d` within its walls: twice the area under its upper wall's
/// parallel curve, between where that crosses the middle line.
fn lens_within(d: f64) -> f64 {
    let w = |t: f64| (1.+t*t/4.).sqrt();
    let y = |t: f64| 4.-t*t/4.-d/w(t);
    let (mut a,mut z) = (0.,4.);
    for _ in 0..80 { let m = 0.5*(a+z); if y(m) > 0. { a = m } else { z = m } }
    4.*simpson(0.,a,2000,|t| y(t)*(1.-d/(2.*w(t).powi(3))))
}

/// **A sheet's face within a solid is swept as a slab run on past its edges**: a solid walled by
/// spline sheets meeting along sharp edges is shrunk to the solid between their moved copies, and
/// hollowed through a cap left open — its faces the ones it had, under their names. The faces'
/// sweeps started on the edges the walls share, which no Boolean settled.
#[test]
fn a_solid_of_sheets_is_shrunk_and_hollowed() {
    let b = lens();
    for d in [0.25,1.] {
        let k = shrunk(&b,d,Join::Round).unwrap();
        k.check(1e-7).unwrap();
        assert_eq!(k.faces().len(),4,"shrunk by {d}");
        close("shrunk",volume(&k),lens_within(d)*(6.-2.*d));
    }
    let top = faces_through(&b,&[[0.,0.,6.]]);
    let h = hollow(&b,&top,1.,Join::Round).unwrap();
    h.check(1e-7).unwrap();
    close("hollowed",volume(&h),lens_within(1.)*5.);
    close("its shell",volume(&combined(&b,&h,Op::Cut,0.).unwrap()),volume(&b)-lens_within(1.)*5.);
    // written for a refused Boolean's replay (`swept::dump`) and read back, its offsets among it
    let text = cad_kernel::swept::dump::write(&h).unwrap();
    let back = cad_kernel::swept::dump::read(&text).unwrap();
    assert_eq!(cad_kernel::swept::dump::write(&back).unwrap(),text);
    assert_eq!(volume(&back).to_bits(),volume(&h).to_bits());
}

/// A frustum 8 high, square, half 5 at its foot and `top` at its head, its faces the foot, the
/// head and four walls: those `sheet` marks spline sheets of degree 1, the others planes.
pub(crate) fn frustum(top: f64,sheet: [bool;4]) -> Brep {
    use cad_kernel::nurbs::Net;
    let ring = |h: f64,z: f64| [[-h,-h,z],[h,-h,z],[h,h,z],[-h,h,z]];
    let (low,high) = (ring(5.,0.),ring(top,8.));
    let flat = |q: [V;4]| {
        let n = cross(sub(q[1],q[0]),sub(q[2],q[0]));
        cad_kernel::build::face(&Profile {origin:q[0],normal:n,loops:vec![poly(&q)],names:Vec::new()}).unwrap()
    };
    let mut faces = vec![flat([low[3],low[2],low[1],low[0]]),flat(high)];
    for k in 0..4 {
        let [a,b,c,d] = [low[k],low[(k+1)%4],high[(k+1)%4],high[k]];
        faces.push(if sheet[k] {
            cad_kernel::build::sheet(Net::of(1,1,vec![0.,0.,1.,1.],vec![0.,0.,1.,1.],vec![vec![a,d],vec![b,c]],None)).unwrap()
        } else { flat([a,b,c,d]) });
    }
    cad_kernel::sew::sewn(&faces,1e-7).unwrap()
}

/// **A slab ends where its wall leans in over an open face** (`offset::leans_over`): a frustum
/// narrowing to its open head, hollowed and shelled, is the same solid whether its walls are
/// planes, sheets, or the one beside the other: past the head's edge a wall keeps what lies within
/// its thickness of that edge, and no more. Upright and leaning out, the walls agree as well.
#[test]
fn a_sheets_slab_ends_at_an_open_face_it_leans_in_over() {
    for top in [3.,4.,5.,6.5] {
        let made = |sheet: [bool;4]| {
            let b = frustum(top,sheet);
            let open = faces_through(&b,&[[0.,0.,8.]]);
            let h = hollow(&b,&open,1.,Join::Round).unwrap();
            h.check(1e-7).unwrap();
            let s = shelled(&b,&open,1.,Side::In,Join::Round).unwrap();
            s.check(1e-7).unwrap();
            close("the frustum",volume(&h)+volume(&s),volume(&b));
            volume(&h)
        };
        let flat = made([false;4]);
        for sheet in [[true;4],[true,false,true,false],[true,false,false,false]] {
            let got = made(sheet);
            assert!((got/flat-1.).abs() < 1e-7,"{top} at its head, sheets {sheet:?}: {got} against {flat}");
        }
    }
}

/// **A solid is the same bits on one core as on many** (`Arrangement::meetings`): a frustum of four
/// sheets for walls with each wall's slab — its sheet run on past its edges and swept from outside
/// to one within, as `hollow` lays it — cut from it in turn, and the slabs united in turn. Every
/// solid on the way, built as on a machine of 1, 2, 3, 4 and 8 cores (`par::as_if`) and on a worker of
/// `par::indices` (one thread there, as in the page), has the same points to the bit.
/// One thread traced the meetings as they were laid, each search from where the last one ended,
/// and many traced them ahead from no start: points up to 1.6e-14 apart.
#[test]
fn a_solid_is_the_same_bits_on_one_core_as_on_many() {
    use cad_kernel::geom::Surface;
    for (top,by,op) in [(4.,[0.2,0.3],Op::Cut),(3.,[0.11,0.17],Op::Union),(5.,[0.2,0.3],Op::Union)] {
        let b = frustum(top,[true;4]);
        let slabs: Vec<Brep> = b.faces().iter().filter_map(|f| {
            let Surface::BSpline(_,n) = &f.surface else { return None };
            let n = [(0,false),(0,true),(1,false),(1,true)].iter().fold((**n).clone(),|n,&(k,high)| n.run_on(k,high,by[k]).unwrap());
            Some(normal_sweep(&cad_kernel::build::sheet(n).unwrap(),0,if f.reversed { [-0.25,1.] } else { [-1.,0.25] }).unwrap())
        }).collect();
        assert_eq!(slabs.len(),4);
        let made = || {
            let (first,rest) = if op == Op::Cut { (&b,&slabs[..]) } else { (&slabs[0],&slabs[1..]) };
            let mut out = vec![first.clone()];
            for s in rest { out.push(combined(out.last().unwrap(),s,op,0.).unwrap()); }
            out
        };
        let points = |b: &Brep| -> Vec<V> {
            b.edges().iter().flat_map(|e| (0..=8).map(move |k| e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,b.vertices()))).collect()
        };
        let bits = |p: &[V]| p.iter().flatten().map(|x| x.to_bits()).collect::<Vec<u64>>();
        use cad_kernel::util::par::{as_if,indices};
        let one = as_if(1,made);
        let mut others: Vec<(String,Vec<Brep>)> = [2,3,4,8].map(|n| (format!("{n} cores"),as_if(n,made))).to_vec();
        others.push(("a worker".into(),as_if(4,|| indices(2,|_| made()).remove(0))));
        for (on,there) in &others { for (k,(x,y)) in one.iter().zip(there).enumerate() {
            let (p,q) = (points(x),points(y));
            let apart = p.iter().zip(&q).map(|(a,b)| cad_kernel::util::space::distance(*a,*b)).fold(0.,f64::max);
            assert!(bits(&p) == bits(&q),"{top} at its head, slab {k}, on {on}: {apart:e} apart, of {} faces and {}",x.faces().len(),y.faces().len());
        } }
    }
}

/// **A round that ends on a wall offset from a sheet is cut off at it** (`Surface::sheet_net`): the
/// lens cut across at `x = 3` and shrunk by 1, the crease of its floor and its flat end rounded.
/// The crease ends on the two sheets' offsets, which lean across it, and the round's piece is the
/// ball's section swept between them: what it takes is the closed form over the walls' parallel
/// curves.  The piece's caps lie on the walls it ends on, one surface with them (`ssi::same`).
#[test]
fn a_round_ending_on_a_sheets_offset_is_cut_off_at_it() {
    let (d,r) = (1.,0.6);
    let cut = combined(&lens(),&block([-5.,-5.,-1.],[3.,5.,7.]),Op::Common,0.).unwrap();
    let k = shrunk(&cut,d,Join::Round).unwrap();
    k.check(1e-7).unwrap();
    let tol = cad_kernel::geom::tolerance(k.size());
    let round = cad_kernel::fillet::roll(&k,[2.,0.,1.],r,tol).unwrap();
    assert!(!round.concave);
    round.piece.check(1e-6).unwrap();
    let got = combined(&k,&round.piece,Op::Cut,tol).unwrap();
    got.check(1e-6).unwrap();
    assert_eq!(got.faces().len(),k.faces().len()+1,"the round is one face more");
    // the wall's half-breadth `x` along, over the parallel curve
    let breadth = |x: f64| {
        let w = |t: f64| (1.+t*t/4.).sqrt();
        let (mut a,mut b) = (0.,4.);
        for _ in 0..80 { let t = 0.5*(a+b); if t-d*t/(2.*w(t)) < x { a = t } else { b = t } }
        4.-a*a/4.-d/w(a)
    };
    // over the ball's turn, where the section's height is smooth
    let took = simpson(0.,0.5*PI,400,|q| 2.*breadth(2.-r+r*q.sin())*(r-r*q.cos())*r*q.cos());
    let is = volume(&k)-volume(&got);
    assert!((is/took-1.).abs() < 1e-6,"the round took {is}, its section between the walls {took}");
}

/// A plane cutting a rational spline's sweep square to it meets it in the spline carried along
/// the sweep — its weights kept — and that meeting, closed on one point with no other on it, is
/// one edge round: an elliptic bore cut through a plate, which was the plate untouched.
#[test]
fn an_elliptic_bore_cuts_through_its_plate() {
    let plate = block([-12.,-8.,0.],[12.,8.,8.]);
    let at = |x: f64,y: f64| [6.*x,3.*y,-1.];
    let poles = vec![at(1.,0.),at(1.,1.),at(0.,1.),at(-1.,1.),at(-1.,0.),at(-1.,-1.),at(0.,-1.),at(1.,-1.),at(1.,0.)];
    let h = FRAC_1_SQRT_2;
    let knots = vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.];
    let rim = BSpline::rational(2,knots,poles,vec![1.,h,1.,h,1.,h,1.,h,1.]).unwrap();
    let section = Profile {origin:[0.,0.,-1.],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(Arc::new(rim))]],names:Vec::new()};
    let bored = combined(&plate,&prism(&section,0.,10.).unwrap(),Op::Cut,0.).unwrap();
    bored.check(1e-7).unwrap();
    close("bored",volume(&bored),3072.-144.*PI);
}

/// A horn torus's chart pinches at the middle of its box, where every `u` is one point: its
/// parameters scaled by their speed there would shrink `u` to nothing everywhere, and its mesh was
/// slivers across the whole turn (an area of 6.3e6 against 987).  Meshed, its facets bound its
/// volume and cover its area within the sag's share.
#[test]
fn a_horn_torus_meshes_within_its_sag() {
    let centre = [5.,0.,0.];
    let section = Profile {origin:centre,normal:[0.,-1.,0.],names:Vec::new(),
        loops:vec![vec![ProfileEdge::Arc {frame:Frame::new(centre,[0.,-1.,0.],[1.,0.,0.]),r:5.,span:None}]]};
    let horn = cad_kernel::build::revolve(&section,[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let m = cad_kernel::mesh::mesh(&horn,1e-2,0.1).unwrap();
    let a: f64 = m.tris.iter().map(|t| {
        let [p,q,r] = t.map(|i| m.pts[i as usize]);
        0.5*cad_kernel::util::space::norm(cross(sub(q,p),sub(r,p)))
    }).sum();
    let v = mesh_volume(&m);
    assert!((a-100.*PI*PI).abs() < 1e-2*100.*PI*PI,"meshed area {a} against {}",100.*PI*PI);
    assert!((v-250.*PI*PI).abs() < 1e-2*250.*PI*PI,"meshed volume {v} against {}",250.*PI*PI);
}

/// Two cylinders tangent inside at one point (brep-bench's tangent/tangent-tee-union): their
/// meeting is two closed fitted splines through that point, each with more points on it, and
/// each is split as a closed curve — its last stretch running round to its first — not dropped
/// past its last point, which left one use of the main's seam unmatched.
#[test]
fn a_tee_tangent_at_a_point_unites() {
    let main = prism(&cad_kernel::build::disc([-15.,0.,0.],[1.,0.,0.],5.),0.,30.).unwrap();
    let branch = prism(&cad_kernel::build::disc([0.,-15.,2.],[0.,1.,0.],3.),0.,30.).unwrap();
    let tee = combined(&main,&branch,Op::Union,0.).unwrap();
    tee.check(1e-7).unwrap();
    let l = (6f64.sqrt()/2.).asinh();
    assert!((volume(&tee)-(1020.*PI-96.*15f64.sqrt()+128.*l)).abs() < 1e-6*2964.68,"{}",volume(&tee));
}

/// Edges chamfered one after another, each run carried on past its ends until its section is
/// wholly past one cut there (brep-bench's chamfer/cube-all-edges-mitred and the octahedron's):
/// where two chamfers before it mitre at its end, each point of its section beyond one of the two
/// was taken for past, and the cube kept 13/30 of a corner too much at each of its last four edges
/// (809.73 against 808).  A leg is measured from the other face's plane: on the octahedron, the
/// line z = 2 of the face x + y + z = 10 stands 4/√3 off its neighbour's.
#[test]
fn edges_chamfered_one_after_another_mitre_at_their_corners() {
    use cad_kernel::fillet::flat_along;
    use cad_kernel::geom::tolerance;
    let chamfered = |mut b: Brep,edges: &[V],leg: f64| -> Brep {
        for &at in edges {
            b.rename_faces(|i,n| *n = format!("face {i}").into());
            let flat = flat_along(&b,at,[leg,leg],None,tolerance(b.size())).unwrap();
            b = combined(&b,&flat,Op::Cut,0.).unwrap();
        }
        b
    };
    let mut cube_edges = Vec::new();
    for axis in 0..3 { for a in [0.,10.] { for c in [0.,10.] {
        let mut at = [0.;3];
        (at[axis],at[(axis+1)%3],at[(axis+2)%3]) = (5.,a,c);
        cube_edges.push(at);
    } } }
    let cube = chamfered(block([0.;3],[10.;3]),&cube_edges,2.);
    cube.check(1e-7).unwrap();
    assert_eq!(cube.faces().len(),18);
    close("cube",volume(&cube),1000.-6.*10.*4.+6.*8.);
    let octahedron = hull(&[[10.,0.,0.],[-10.,0.,0.],[0.,10.,0.],[0.,-10.,0.],[0.,0.,10.],[0.,0.,-10.]]).unwrap();
    let mut edges = Vec::new();
    for (i,j) in [(0,1),(1,2),(2,0)] { for si in [-1.,1.] { for sj in [-1.,1.] {
        let mut at = [0.;3];
        (at[i],at[j]) = (si*5.,sj*5.);
        edges.push(at);
    } } }
    let octahedron = chamfered(octahedron,&edges,4./3f64.sqrt());
    assert_eq!(octahedron.faces().len(),20);
    close("octahedron",volume(&octahedron),4000./3.-8.*(52.-8.));
}

/// Face `fi`'s outward normal at the first vertex of its loops.
fn outward_at_a_vertex(b: &Brep,fi: usize) -> V {
    let f = &b.faces()[fi];
    let v = b.vertices()[b.edges()[f.loops[0][0].edge.index()].v[0].index()].p;
    f.outward(v).unwrap()
}

/// **An offset's faces keep the names of the faces they were moved from** (`offset::owned_pieces`):
/// each face's sweep is called what the face is and a join nothing, so a block shrunk has each face
/// called for the one it is moved in from (facing the same way), and a block grown its six planes so
/// and its tubes and balls unnamed.  Every face of a block shrunk was called `far` (its sweep's
/// prism's cap), and every plane of one grown `near`.
#[test]
fn an_offsets_faces_are_named_for_the_faces_they_were_moved_from() {
    let mut b = block([0.,0.,0.],[10.,8.,6.]);
    b.rename_faces(|k,n| *n = format!("f{k}").into());
    let source = |name: &str| -> usize { name.strip_prefix('f').and_then(|k| k.parse().ok()).unwrap_or_else(|| panic!("{name:?}")) };
    let s = shrunk(&b,1.,Join::Round).unwrap();
    assert_eq!(s.faces().len(),6);
    for fi in 0..s.faces().len() {
        let k = source(&s.faces()[fi].name.joined());
        let (n,m) = (outward_at_a_vertex(&s,fi),outward_at_a_vertex(&b,k));
        assert!((0..3).map(|i| n[i]*m[i]).sum::<f64>() > 1.-1e-9,"`{}` faces {n:?}, its face {m:?}",s.faces()[fi].name);
    }
    let g = grown(&b,1.,Join::Round).unwrap();
    let mut planes = std::collections::BTreeSet::new();
    for f in g.faces() {
        match f.surface {
            cad_kernel::geom::Surface::Plane(_) => { planes.insert(source(&f.name.joined())); }
            _ => assert!(f.name.is_empty(),"a join called {:?}",f.name),
        }
    }
    assert_eq!(planes.len(),6);
}

/// **The hollow a wall leaves** (`offset::hollow`): a block 10 × 8 × 6 open at its top within a wall
/// 1 thick leaves the box 8 × 6 × 5 running out through the top; sealed, the block shrunk, 8 × 6 × 4;
/// the shell `shelled` keeps and the hollow are the block between them; a wall as thick as half the
/// block leaves nothing, a B-rep with no faces.  The faces are found again by a point well inside
/// each (`query::face_points`, `query::faces_through`), in their order.
#[test]
fn a_hollow_is_the_solid_less_its_wall() {
    let b = block([0.,0.,0.],[10.,8.,6.]);
    let top = faces_through(&b,&[[5.,4.,6.]]);
    let open = hollow(&b,&top,1.,Join::Round).unwrap();
    close("open at its top",volume(&open),8.*6.*5.);
    close("sealed",volume(&hollow(&b,&[],1.,Join::Round).unwrap()),8.*6.*4.);
    let wall = shelled(&b,&top,1.,Side::In,Join::Round).unwrap();
    close("the shell and its hollow",volume(&wall)+volume(&open),480.);
    assert!(hollow(&b,&[],3.,Join::Round).unwrap().faces().is_empty());
    let points: Vec<V> = cad_kernel::query::face_points(&b,&(0..b.faces().len()).collect::<Vec<_>>()).unwrap().into_iter().map(Option::unwrap).collect();
    assert_eq!(cad_kernel::query::faces_through(&b,&points).unwrap(),(0..b.faces().len()).collect::<Vec<_>>());
}

/// **An elliptic cylinder shrunk past its curvature** (brep-bench's
/// `offset/elliptic-cylinder-shrunk-past-its-curvature`): x²/25 + y²/9 ≤ 1 from z = 0 to 10,
/// shrunk by 2.5, past its least radius of curvature b²/a = 1.8.  Its side's offset swallowtails
/// about each end of the long axis and is trimmed where it crosses itself, on the axis at
/// `x* = (a² − b²) cos t* / a`, `t*` where the normal from the ellipse meets the axis 2.5 off
/// (`a² sin² t* + b² cos² t* = (d a / b)²`); so the section is bounded by the offset over
/// `t* ≤ |t| ≤ π − t*`, meeting itself in a sharp edge at each end.  Its area and length, held to
/// Simpson's rule over that stretch: `p' = (1 − d κ) c'`, so the offset's length is
/// `∫ (w − d a b / w²) dt` and its area `½ ∮ (1 − d κ)(x c'_y − y c'_x) dt` (`w = |c'|`,
/// `κ = a b / w³`).  The ellipse read exactly (`Curve::Ellipse`) and as a rational spline alike.
#[test]
fn an_elliptic_cylinder_shrunk_past_its_curvature_is_trimmed_where_its_offset_crosses_itself() {
    use cad_kernel::geom::Curve;
    use crate::brep::ellipse_spline;
    let (a,b,d,h): (f64,f64,f64,f64) = (5.,3.,2.5,10.);
    let ts = (((d*a/b).powi(2)-b*b)/(a*a-b*b)).sqrt().asin();
    // the offset at `t`, its rate `w`, its curvature `κ`, and `c'` itself
    let at = |t: f64| {
        let (s,c) = t.sin_cos();
        let w = (a*a*s*s+b*b*c*c).sqrt();
        ([a*c-d*b*c/w,b*s-d*a*s/w],w,a*b/(w*w*w),[-a*s,b*c])
    };
    let area = 2.*simpson(ts,PI-ts,20000,|t| { let (p,_,k,dc) = at(t); (1.-d*k)*(p[0]*dc[1]-p[1]*dc[0])/2. });
    let length = 2.*simpson(ts,PI-ts,20000,|t| { let (_,w,k,_) = at(t); (1.-d*k)*w });
    let (v,s) = (area*(h-2.*d),2.*area+length*(h-2.*d));
    let section = |edge: ProfileEdge| Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![edge]],names:Vec::new()};
    let exact = section(ProfileEdge::Exact(Curve::Ellipse(Frame::WORLD,a,b)));
    let spline = section(ProfileEdge::Spline(Arc::new(ellipse_spline(a,b))));
    for (what,section) in [("exact",exact),("spline",spline)] {
        let shrunk = shrunk(&prism(&section,0.,h).unwrap(),d,Join::Round).unwrap();
        shrunk.check(1e-7).unwrap();
        close(&format!("{what}'s volume"),volume(&shrunk),v);
        close(&format!("{what}'s area"),total_area(&shrunk),s);
    }
}
