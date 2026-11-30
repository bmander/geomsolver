//! **A cone stood on its apex, touching another solid there alone** (brep-bench's
//! tangent/wide-cone-tip-on-a-block-aslant and tangent/cone-tip-on-a-ball-aslant, from
//! brep-conformance's cones touching at their apex: refused with "a shell of the arrangement is
//! kept on one side of a plane and dropped on another"). The apex is a seed (the cone's seam
//! crosses the other face there), and the cone's gradient there is no normal: marched from it
//! along the cross of the two gradients, the trace left both surfaces and came back as a loop of
//! six points, an edge through the block. Where the other surface's tangent plane at the apex
//! leaves every generator of the nappe to one side, leaning off it by more than `ssi::SHALLOW`,
//! the two meet in the apex alone (`ssi::apex_alone`): nothing is traced from it, and the search
//! for meetings no edge crosses knows it as a point met. Every Boolean either way round at many
//! leans and bearings, on a block's top, a ball's and a rod's side: the union the two whole, the
//! cut the first, the common part nothing; and where the lean lays two generators into the
//! block's top, the cone met along them (`plane_through_apex`), its union and common part adding
//! up to the two.
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{block,cone,disc,prism,sphere};
use gcs_core::brep::geom::V;
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;

fn unit(v: V) -> V { let n = (v[0]*v[0]+v[1]*v[1]+v[2]*v[2]).sqrt(); [v[0]/n,v[1]/n,v[2]/n] }

/// The cone on its apex at the origin, of base radius `r` at `h` along `axis`.
fn tip(axis: V,r: f64,h: f64) -> Brep { cone([0.;3],unit(axis),0.,r,h).unwrap() }

/// Every Boolean of `a` and `b`, touching at a point alone, either way round: valid, the union both
/// whole, the cut the first whole, the common part empty or refused as nothing (never a solid).
fn touching(a: &Brep,b: &Brep,what: &str) {
    let (va,vb) = (volume(a),volume(b));
    for (x,y,vx,vy) in [(a,b,va,vb),(b,a,vb,va)] {
        let union = combined(x,y,Op::Union,0.).unwrap_or_else(|m| panic!("{what}, union: {m}"));
        union.check(1e-8).unwrap_or_else(|m| panic!("{what}, union: {m}"));
        let v = volume(&union);
        assert!((v-vx-vy).abs() <= 1e-12*(vx+vy),"{what}, union: {v} against {}",vx+vy);
        let cut = combined(x,y,Op::Cut,0.).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
        cut.check(1e-8).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
        assert!((volume(&cut)-vx).abs() <= 1e-12*vx,"{what}, cut: {} against {vx}",volume(&cut));
        if let Ok(common) = combined(x,y,Op::Common,0.) {
            assert!(volume(&common).abs() <= 1e-12*vx,"{what}, common: {}",volume(&common));
        }
    }
}

/// brep-bench's two cases themselves.
#[test]
fn the_benchs_cones_on_their_apex() {
    let stock = block([-10.,-10.,-4.],[10.,10.,0.]).unwrap();
    touching(&tip([1.,0.3,3.],3.,3.),&stock,"the wide cone on the block");
    let ball = sphere([0.,0.,-2.],[0.,0.,1.],2.).unwrap();
    touching(&tip([1.,-0.3,6.],5.,8.),&ball,"the cone on the ball");
}

/// Cones of half-angles 20°, 45° and 60° leaning a third of the way to their side's lying flat,
/// and two thirds, at eight bearings, on a block's top and a ball's.
#[test]
fn cones_on_their_apex_at_leans_and_bearings() {
    let stock = block([-10.,-10.,-4.],[10.,10.,0.]).unwrap();
    let ball = sphere([0.,0.,-3.],[0.,0.,1.],3.).unwrap();
    for half in [20f64,45.,60.] {
        // the most a cone may lean, its side then lying in the plane
        let most = 90.-half;
        for part in [1./3.,2./3.] {
            let lean = (most*part).to_radians();
            for k in 0..8 {
                let bearing = k as f64*std::f64::consts::TAU/8.+0.1;
                let axis = [lean.sin()*bearing.cos(),lean.sin()*bearing.sin(),lean.cos()];
                let cone = tip(axis,3.*half.to_radians().tan(),3.);
                let what = format!("half-angle {half}°, lean {:.1}°, bearing {bearing:.2}",lean.to_degrees());
                touching(&cone,&stock,&format!("{what}, on the block"));
                touching(&cone,&ball,&format!("{what}, on the ball"));
            }
        }
    }
}

/// A cone on its apex on a rod's side, upright and leaning along the rod and across it.
#[test]
fn a_cone_on_its_apex_on_a_rods_side() {
    let rod = prism(&disc([-10.,0.,-2.],[1.,0.,0.],2.),0.,20.).unwrap();
    for axis in [[0.,0.,1.],[0.3,0.,1.],[0.,0.3,1.],[0.3,-0.2,1.]] {
        touching(&tip(axis,1.5,3.),&rod,&format!("axis {axis:?}"));
    }
}

/// A cone leaning past its side's lying flat, so two generators lie in the block's top and the
/// cone dips into it: met along them, the union and the common part adding up to the two.
#[test]
fn a_cone_leaning_into_the_block_is_met_along_two_generators() {
    let stock = block([-10.,-10.,-4.],[10.,10.,0.]).unwrap();
    for (axis,r) in [([1.,0.3,1.],3.),([1.,-0.2,0.5],2.)] {
        let cone = tip(axis,r,3.);
        let (va,vb) = (volume(&cone),volume(&stock));
        let union = combined(&cone,&stock,Op::Union,0.).unwrap();
        union.check(1e-8).unwrap();
        let common = combined(&cone,&stock,Op::Common,0.).unwrap();
        common.check(1e-8).unwrap();
        let (vu,vc) = (volume(&union),volume(&common));
        assert!(vc > 0.,"{axis:?}: no common part");
        assert!((vu+vc-va-vb).abs() <= 1e-10*(va+vb),"{axis:?}: union {vu} and common {vc} against {}",va+vb);
    }
}
