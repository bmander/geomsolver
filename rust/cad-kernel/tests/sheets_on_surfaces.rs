//! **A sheet lying on another surface is that surface** (`ssi::same`; brep-bench's
//! nurbs/flat-bspline-slabs-united, nurbs/drum-in-a-nurbs-sleeve and
//! boolean/thread-crest-on-the-shank-across-its-runout, each refused as two surfaces "nearly
//! touching" or touching "along no face of either"). Two flat nets in one plane, however each is
//! parameterised (`nets_in_one_plane`); a net on a cylinder or a ball, read as the polynomial
//! `W² F(S)` that vanishes on it, bounded over each span by its Chebyshev points
//! (`net_on_quadric`); and a section carried round or along a cylinder's axis, a line along the
//! axis at its radius screwed about it, read as that cylinder (`sheet_cylinder`). Each is held to `same` and to what is not the surface
//! (the radius or the plane a few tolerances off, the line leaning), and the bench's solids to
//! their volumes either way round.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,face,grid_sheet,kept,prism,revolve,screwed,sheet,tube,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Carry,Curve,Frame,Surface,V};
use cad_kernel::blend::Blend;
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::sew::sewn;
use cad_kernel::ssi::same;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{cross,sub};
use std::f64::consts::{FRAC_1_SQRT_2,PI,TAU};
use std::sync::Arc;

const TOL: f64 = 1e-9;

/// The polygon through `pts`, in their plane.
fn polygon(pts: &[V]) -> Profile {
    let (a,b,c) = (pts[0],pts[1],pts[2]);
    let n = cross(sub(b,a),sub(c,a));
    let edges = (0..pts.len()).map(|i| ProfileEdge::Line {a:pts[i],b:pts[(i+1)%pts.len()]}).collect();
    Profile {names:vec![],origin:a,normal:n,loops:vec![edges]}
}

/// The Bézier patch of degree `xs.len() − 1` both ways on the grid `xs` by `ys` at height `z`.
fn flat(xs: &[f64],ys: &[f64],z: f64) -> Net {
    let clamped = |n: usize| [vec![0.;n],vec![1.;n]].concat();
    Net::of(xs.len()-1,ys.len()-1,clamped(xs.len()),clamped(ys.len()),xs.iter().map(|&x| ys.iter().map(|&y| [x,y,z]).collect()).collect(),None)
}

/// A rational quadratic net of a quarter turn about z by a quarter turn of the meridian `(ρ, z)`
/// poles `meridian` (weights 1, √2/2, 1 each way), scaled by `r` about `c`.
fn turned(meridian: [[f64;2];3],c: V,r: f64) -> Net {
    let round = [[1.,0.],[1.,1.],[0.,1.]];
    let w = [1.,FRAC_1_SQRT_2,1.];
    Net::of(2,2,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,0.,1.,1.,1.],(0..3).map(|i| (0..3).map(|j| [c[0]+r*round[i][0]*meridian[j][0],c[1]+r*round[i][1]*meridian[j][0],c[2]+r*meridian[j][1]]).collect()).collect(),Some((0..3).map(|i| (0..3).map(|j| w[i]*if meridian[j] == [1.,1.] { FRAC_1_SQRT_2 } else { 1. }).collect()).collect()))
}

fn sheet_of(n: Net) -> Surface { Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(n)) }

#[test]
fn flat_nets_in_one_plane_are_one_surface() {
    let a = sheet_of(flat(&[0.,2.,7.,10.],&[0.,4.,5.,10.],4.));
    let b = sheet_of(flat(&[5.,12.,15.],&[3.,4.,13.],4.));
    assert!(same(&a,&b,TOL) && same(&b,&a,TOL));
    assert!(!same(&a,&sheet_of(flat(&[5.,12.,15.],&[3.,4.,13.],4.+5.*TOL)),TOL));
    // a net bent out of its plane by its middle poles alone
    let mut bent = flat(&[5.,12.,15.],&[3.,4.,13.],4.);
    bent.poles[1][1][2] += 1e-3;
    assert!(!same(&a,&sheet_of(bent),TOL));
}

/// Two offsets of one sheet as far off it are one surface, one of them off the sheet run on; another
/// distance off, the other way off, or off another sheet they are not.
#[test]
fn offsets_of_one_sheet_are_one_surface() {
    let mut bent = flat(&[0.,4.,10.],&[0.,3.,10.],4.);
    bent.poles[1][1][2] += 3.;
    let off = |n: &Net,d: f64| Surface::Offset(Frame::about([0.;3],[0.,0.,1.]),Arc::new(n.clone()),d);
    let on = bent.run_on(0,true,2.).unwrap();
    assert!(same(&off(&bent,-2.),&off(&bent,-2.),TOL));
    assert!(same(&off(&bent,-2.),&off(&on,-2.),TOL) && same(&off(&on,-2.),&off(&bent,-2.),TOL));
    assert!(!same(&off(&bent,-2.),&off(&bent,-2.+5.*TOL),TOL));
    assert!(!same(&off(&bent,-2.),&off(&bent,2.),TOL));
    let mut other = bent.clone();
    other.poles[1][1][2] += 1e-3;
    assert!(!same(&off(&bent,-2.),&off(&other,-2.),TOL));
}

#[test]
fn a_net_on_a_cylinder_or_a_ball_is_that_surface() {
    let (c,r) = ([1.,-2.,3.],2.5);
    // the cylinder's quarter: its meridian a line along z, every pole's ρ one
    let wall = turned([[1.,0.],[1.,0.5],[1.,1.]],c,r);
    let cylinder = |r: f64| Surface::Cylinder(Frame::about(c,[0.,0.,1.]),r);
    assert!(same(&cylinder(r),&sheet_of(wall.clone()),TOL) && same(&sheet_of(wall.clone()),&cylinder(r),TOL));
    assert!(!same(&cylinder(r+5.*TOL),&sheet_of(wall),TOL));
    // the ball's octant: its meridian a quarter circle
    let octant = turned([[1.,0.],[1.,1.],[0.,1.]],c,r);
    let ball = |r: f64| Surface::Sphere(Frame::about(c,[0.,0.,1.]),r);
    assert!(same(&ball(r),&sheet_of(octant.clone()),TOL));
    assert!(!same(&ball(r+5.*TOL),&sheet_of(octant.clone()),TOL));
    assert!(!same(&cylinder(r),&sheet_of(octant),TOL));
}

#[test]
fn a_line_screwed_about_a_cylinders_axis_at_its_radius_is_the_cylinder() {
    let axis = Frame::about([0.;3],[0.,0.,1.]);
    let carry = Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:3.*TAU,advance:3.};
    let crest = |p: V,d: V| Surface::Defined(axis,cad_kernel::geom::DefinedSurface::new(Blend::of(Curve::Line {p,d},[0.,0.2],Curve::Line {p,d},[0.,0.2],carry,false)));
    let cylinder = Surface::Cylinder(axis,4.);
    assert!(same(&cylinder,&crest([4.,0.,1.],[0.,0.,1.]),TOL));
    // two crests on one cylinder, started a quarter turn apart, are one with each other
    assert!(same(&crest([4.,0.,1.],[0.,0.,1.]),&crest([0.,4.,3.],[0.,0.,1.]),TOL));
    assert!(!same(&cylinder,&crest([4.+5.*TOL,0.,1.],[0.,0.,1.]),TOL));
    assert!(!same(&cylinder,&crest([4.,0.,1.],[1e-6,0.,1.]),TOL));
    let off = Carry::Screw {center:[1e-3,0.,0.],axis:[0.,0.,1.],angle:TAU,advance:1.};
    let skew = Surface::Defined(axis,cad_kernel::geom::DefinedSurface::new(Blend::of(Curve::Line {p:[4.,0.,1.],d:[0.,0.,1.]},[0.,0.2],Curve::Line {p:[4.,0.,1.],d:[0.,0.,1.]},[0.,0.2],off,false)));
    assert!(!same(&cylinder,&skew,TOL));
}

/// The box from `lo` to `hi`, its face at `z = 4` the sheet of `net`, sewn shut.
fn slab(lo: V,hi: V,net: Net) -> Brep {
    let ([x0,y0,z0],[x1,y1,z1]) = (lo,hi);
    let other = if z0 == 4. { z1 } else { z0 };
    let mut faces = vec![
        face(&polygon(&[[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]])).unwrap(),
        face(&polygon(&[[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]])).unwrap(),
        face(&polygon(&[[x1,y1,z0],[x0,y1,z0],[x0,y1,z1],[x1,y1,z1]])).unwrap(),
        face(&polygon(&[[x0,y1,z0],[x0,y0,z0],[x0,y0,z1],[x0,y1,z1]])).unwrap(),
    ];
    let mut cap = vec![[x0,y0,other],[x1,y0,other],[x1,y1,other],[x0,y1,other]];
    if other < 4. { cap.reverse(); }
    faces.push(face(&polygon(&cap)).unwrap());
    faces.push(sheet(net).unwrap());
    sewn(&faces,tolerance(30.)).unwrap()
}

/// brep-bench's flat slabs, each touching the other along its flat sheet: their union is the two.
#[test]
fn flat_spline_slabs_united() {
    let a = slab([0.,0.,0.],[10.,10.,4.],flat(&[0.,2.,7.,10.],&[0.,4.,5.,10.],4.));
    let b = slab([5.,3.,4.],[15.,13.,7.],flat(&[5.,12.,15.],&[3.,4.,13.],4.));
    for (x,y) in [(&a,&b),(&b,&a)] {
        let out = combined(x,y,Op::Union,0.).unwrap();
        out.check(1e-8).unwrap();
        assert!((volume(&out)-700.).abs() <= 1e-9*700.,"{}",volume(&out));
    }
}

/// brep-bench's drum in a sleeve whose bore is a rational circle carried along the axis, exactly
/// the drum's cylinder: their union is the drum with a ring round its middle, `394 π`.
#[test]
fn a_drum_in_a_spline_sleeve() {
    let h = FRAC_1_SQRT_2;
    let bore = [[0.,5.],[-5.,5.],[-5.,0.],[-5.,-5.],[0.,-5.],[5.,-5.],[5.,0.],[5.,5.],[0.,5.]];
    let w = [1.,h,1.,h,1.,h,1.,h,1.];
    let net = Net::of(2,1,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],vec![0.,0.,1.,1.],bore.iter().map(|&[x,y]| vec![[x,y,2.],[x,y,8.]]).collect(),Some(w.iter().map(|&x| vec![x,x]).collect()));
    let names = vec!["bore".to_string(),"bore".to_string()];
    let inner = grid_sheet(&net,&[0.,0.5,1.],&[0.,1.],&names,[true,false]).unwrap();
    let up = [0.,0.,1.];
    let outer = tube([0.,0.,2.],up,7.,6.,2).unwrap();
    let end = |z: f64,normal: V,j: usize| face(&Profile {origin:[0.,0.,z],normal,names:vec![],loops:vec![
        vec![ProfileEdge::Arc {frame:Frame::about([0.,0.,z],up),r:7.,span:None}],
        vec![ProfileEdge::Spline(Arc::new(net.column(j)))]]}).unwrap();
    let sleeve = sewn(&[inner,outer,end(2.,[0.,0.,-1.],0),end(8.,up,1)],tolerance(14.)).unwrap();
    let drum = prism(&disc([0.;3],up,5.),0.,10.).unwrap();
    for (x,y) in [(&drum,&sleeve),(&sleeve,&drum)] {
        let out = combined(x,y,Op::Union,0.).unwrap();
        out.check(1e-8).unwrap();
        assert!((volume(&out)-394.*PI).abs() <= 1e-9*394.*PI,"{}",volume(&out));
    }
}

/// brep-bench's thread crest on its shank over the turn below the runout: the union within 1e-8
/// of the bench's volume (the ridge's level slices, integrated).
#[test]
fn a_thread_crest_on_the_shank_across_its_runout() {
    let (pitch,major) = (1.25,4.);
    let minor = major-5./16.*3f64.sqrt()*pitch;
    let outline: Vec<V> = [[0.,0.],[major,0.],[major,7.5],[minor,10.625],[minor,18.125],[0.,18.125]].iter().map(|&[r,z]| [r,0.,z]).collect();
    let shank = revolve(&polygon(&outline),[0.;3],[0.,0.,1.],TAU).unwrap();
    let w = |r: f64| pitch/8.+(major-r)*2./3f64.sqrt();
    let (base,z) = (minor-0.1*pitch,6.25-pitch);
    let section = polygon(&[[base,0.,z-w(base)/2.],[major,0.,z-w(major)/2.],[major,0.,z+w(major)/2.],[base,0.,z+w(base)/2.]]);
    let turns = (15.625-6.25+2.*pitch)/pitch;
    let ridge = screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,pitch*turns).unwrap();
    let ridge = kept(&ridge,[0.,0.,6.25],[0.,0.,1.],0.).unwrap();
    let ridge = kept(&ridge,[0.,0.,15.625],[0.,0.,-1.],0.).unwrap();
    let out = combined(&shank,&ridge,Op::Union,0.).unwrap();
    out.check(1e-8).unwrap();
    let v = volume(&out);
    assert!((v-810.7468447355443).abs() <= 1e-8*v,"{v}");
}

/// **A sheet that is a cylinder meets as its cylinder does** (`ssi::sheet_cylinder`): brep-bench's
/// M6 shank, its thread run out over a cone and cut by a 45° point, the thread's root — its section's
/// side along the axis screwed about it — met by the point's cone in a circle, exactly, where a
/// trace of the sheet's own ended past the band's rails nowhere they cross. Its volume the bench's
/// closed form (the shank turned, and the ridge by level slices).
#[test]
fn a_threaded_shank_run_out_and_pointed() {
    let (pitch,length,major,top,runout) = (1.,16.,3.,0.5,2.5);
    let minor = major-5./16.*3f64.sqrt()*pitch;
    let tip = minor-0.2;
    let turned = |outline: &[[f64;2]]| {
        let points: Vec<V> = outline.iter().map(|&[r,z]| [r,0.,z]).collect();
        revolve(&polygon(&points),[0.;3],[0.,0.,1.],TAU).unwrap()
    };
    let shank = turned(&[[0.,0.],[major,0.],[major,top],[minor,top+runout],[minor,length-(minor-tip)],[tip,length],[0.,length]]);
    let w = |r: f64| pitch/8.+(major-r)*2./3f64.sqrt();
    let (base,z) = (minor-0.1*pitch,top-pitch);
    let section = polygon(&[[base,0.,z-w(base)/2.],[major,0.,z-w(major)/2.],[major,0.,z+w(major)/2.],[base,0.,z+w(base)/2.]]);
    let turns = (length-top+2.*pitch)/pitch;
    let ridge = screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,pitch*turns).unwrap();
    let ridge = kept(&ridge,[0.,0.,top],[0.,0.,1.],0.).unwrap();
    let point = turned(&[[0.,top-1.],[major+1.,top-1.],[major+1.,length-(major+1.-tip)],[tip,length],[0.,length]]);
    let ridge = combined(&ridge,&point,Op::Common,0.).unwrap();
    let out = combined(&shank,&ridge,Op::Union,0.).unwrap();
    out.check(1e-8).unwrap();
    let v = volume(&out);
    assert!((v-373.25454719322471).abs() <= 1e-9*v,"{v}");
}
