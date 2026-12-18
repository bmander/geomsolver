//! **Meetings pinched at a pole, an apex or a crossing of their own** (brep-bench's
//! singular/viviani-*-through-the-balls-poles, singular/cone-along-a-cylinders-wall-*,
//! singular/ball-pole-on-a-frustums-rim-united-turned, tangent/equal-tori-side-by-side-* and
//! singular/cone-apex-on-a-torus-top-circle-common, found bug-bashing the kernel: each refused or
//! read as nothing). Each is a meeting with a point where it is not a simple curve: Viviani's
//! curve through a ball's two poles, a cone's apex on a cylinder's wall or on a torus's top circle,
//! a ball's pole on a frustum's rim, two equal tori crossing where their meeting's branches cross.
//! Every Boolean is its closed form, or a quadrature's where it has none, at several bearings of
//! the pinch against the operands' seams.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{cone,disc,prism,sphere,torus};
use cad_kernel::geom::V;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};

/// `a op b`, valid to the tolerance the Boolean is made to and of the volume `want` to `rel` of it.
fn holds(a: &Brep,b: &Brep,op: Op,want: f64,rel: f64,what: &str) {
    let r = combined(a,b,op,0.).unwrap_or_else(|m| panic!("{what}: {m}"));
    r.check(cad_kernel::tolerance(a.size().max(b.size()))).unwrap_or_else(|m| panic!("{what}: {m}"));
    let v = volume(&r);
    assert!((v-want).abs() <= rel*want,"{what}: {v} against {want}");
}

/// A rod of radius `r` upright from `z0`, `h` long, its axis through `(x, y)`.
fn rod(x: f64,y: f64,z0: f64,r: f64,h: f64) -> Brep {
    prism(&disc([x,y,z0],[0.,0.,1.],r),0.,h).unwrap()
}

/// Viviani's window: a ball of radius 10 at the origin, its poles upright, and a rod of radius 5
/// through its centre and its two poles, at four bearings from the ball's seam. The march crosses
/// each pole, where the ball's longitude turns half round in a step: a way out of the node at the
/// pole is read by the metric at its chord's middle (`pieces_of_face`), not the pole's, where the
/// longitude has no rate and every way out read as the same.
#[test]
fn viviani_through_a_balls_poles() {
    let r = 10f64;
    let ball = sphere([0.;3],[0.,0.,1.],r).unwrap();
    let (vb,vr) = (4./3.*PI*r.powi(3),PI*25.*24.);
    // the common part, 2(3π − 4)R³/9
    let common = 2.*(3.*PI-4.)*r.powi(3)/9.;
    for (x,y) in [(0.,5.),(0.,-5.),(5.,0.),(-5.,0.)] {
        let rod = rod(x,y,-12.,5.,24.);
        let what = format!("the rod at ({x}, {y})");
        holds(&ball,&rod,Op::Common,common,1e-9,&format!("{what}, common"));
        holds(&ball,&rod,Op::Cut,vb-common,1e-9,&format!("{what}, cut"));
        holds(&ball,&rod,Op::Union,vb+vr-common,1e-9,&format!("{what}, union"));
    }
}

/// A cone of base radius 5 and height 10 stood on a rod's floor with its axis on the rod's wall,
/// its apex on the rim of the rod's top, at four bearings from the rod's seam. The cone's wall and
/// the rod's meet in a loop from rim to rim through the apex, where the march, stepping past it,
/// hooked back onto the other nappe: it now ends there (`ssi::apex_ahead`), its stalled points
/// dropped.
#[test]
fn a_cone_along_a_rods_wall() {
    let rod = rod(0.,0.,0.,10.,10.);
    let (vr,vc) = (PI*100.*10.,PI*25.*10./3.);
    // the common part, by quadrature to 1e-15
    let common = 120.4389549151182;
    for t in [180f64,270.,45.,90.] {
        let t = t.to_radians();
        let spike = cone([10.*t.cos(),10.*t.sin(),0.],[0.,0.,1.],5.,0.,10.).unwrap();
        let what = format!("the cone at {:.0}°",t.to_degrees());
        holds(&rod,&spike,Op::Common,common,1e-9,&format!("{what}, common"));
        holds(&rod,&spike,Op::Cut,vr-common,1e-9,&format!("{what}, cut"));
        holds(&rod,&spike,Op::Union,vr+vc-common,1e-9,&format!("{what}, union"));
    }
}

/// A cone stood inside a rod of radius 1, its axis along the rod's a unit off it, so its apex lies
/// on the rod's wall partway up: of base radius 2 and height 2 on the rod's floor, its meeting with
/// the wall a loop from the apex round to it, which the march from the apex goes round whole and
/// ends at it again, the other way the same loop; of base radius 3 and height 4 below the rod's
/// floor, the meeting two branches from the apex down to the floor, each a curve of its own, not
/// one fitted round the corner at the apex. Each at four bearings, every Boolean, the common part by
/// quadrature over the lens of the two circles at each height to 1e-25.
#[test]
fn a_cone_inside_a_rod_its_apex_on_the_wall() {
    let rod = rod(0.,0.,-1.,1.,4.);
    let vr = PI*4.;
    for (z0,r,h,common) in [(0.,2.,2.,2.727629751624030921369731211),(-3.,3.,4.,1.76891782485309392130928882525)] {
        let vc = PI*r*r*h/3.;
        for t in [0f64,90.,200.,315.] {
            let t = t.to_radians();
            let spike = cone([t.cos(),t.sin(),z0],[0.,0.,1.],r,0.,h).unwrap();
            let what = format!("the cone of radius {r} at {:.0}°",t.to_degrees());
            holds(&rod,&spike,Op::Common,common,1e-9,&format!("{what}, common"));
            holds(&rod,&spike,Op::Cut,vr-common,1e-9,&format!("{what}, cut"));
            holds(&rod,&spike,Op::Union,vr+vc-common,1e-9,&format!("{what}, union"));
        }
    }
}

/// A ball of radius 10, its poles upright, centred on the rim of a frustum's top (radius 30 at the
/// foot, 10 at the top, 10 high), so its upper pole stands right over the rim and its lower one
/// right under it, at four bearings from the ball's seam.
#[test]
fn a_balls_pole_on_a_frustums_rim() {
    let frustum = cone([0.;3],[0.,0.,1.],30.,10.,10.).unwrap();
    let union = 15748.214227926823;
    for (x,y) in [(10.,0.),(0.,-10.),(0.,10.),(-10.,0.)] {
        let ball = sphere([x,y,0.],[0.,0.,1.],10.).unwrap();
        holds(&frustum,&ball,Op::Union,union,1e-9,&format!("the ball at ({x}, {y})"));
    }
}

/// Two tori of major radius 10 and minor 2, their centres 6 apart: their meeting is two loops
/// crossing where the tubes cross square, read as a touch while Newton still converged there
/// (`ssi::touch_near`). The common part by quadrature to 1e-10.
#[test]
fn equal_tori_side_by_side() {
    let first = torus([0.;3],[0.,0.,1.],10.,2.).unwrap();
    let whole = 2.*PI*PI*10.*4.;
    let common = 153.3096352426;
    for (x,y) in [(6.,0.),(0.,6.),(-6.,0.)] {
        let second = torus([x,y,0.],[0.,0.,1.],10.,2.).unwrap();
        let what = format!("the second at ({x}, {y})");
        holds(&first,&second,Op::Common,common,1e-9,&format!("{what}, common"));
        holds(&first,&second,Op::Cut,whole-common,1e-9,&format!("{what}, cut"));
        holds(&first,&second,Op::Union,2.*whole-common,1e-9,&format!("{what}, union"));
    }
}

/// A cone of base radius 10 and height 20 lying level, its apex on a torus's top circle (major
/// radius 30, minor 10) and its axis along the radius there, at bearings round the torus. The
/// meeting is one loop from the apex back to it, a traced curve with no period, its vertex at both
/// ends (`closed_domain`); the pole edge closing the torus's piece is laid by its single use.
/// The common part to 1e-8, two other kernels agreeing to 3e-10.
#[test]
fn a_cone_apex_on_a_torus_top_circle() {
    let ring = torus([0.;3],[0.,0.,1.],30.,10.).unwrap();
    let common = 15.5100223455;
    for k in 0..12 {
        let t = PI/2.+k as f64*TAU/12.+0.05*(k%3) as f64;
        let way: V = [t.cos(),t.sin(),0.];
        let spike = cone([10.*way[0],10.*way[1],10.],way,10.,0.,20.).unwrap();
        holds(&ring,&spike,Op::Common,common,1e-8,&format!("the cone at {:.1}°",t.to_degrees()));
    }
}
