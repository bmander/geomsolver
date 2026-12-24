//! **A boss, a rod or a bore on a lobe whose neighbours are tangent to it but for the rounding of
//! the points they are drawn through** (#976, fixtures 141 and 146 of #961 item 3): drawn from
//! coordinates kept to five decimals, a lobe's arc and the blend beside it cross at their joint at
//! about a microradian and again micrometres on. A cylinder on the lobe's own circle then touched
//! the blend's there a hair off the joint's edge, and that line, laid as a second edge, left the
//! two faces round it no order: "faces … (a cylinder and a cylinder) coincide along it".
use cad_kernel::boolean::{combined_written,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};

use crate::brep::rod;

const XY: V = [0.,0.,1.];

fn ang(d: [f64;2]) -> f64 { d[1].atan2(d[0]) }
fn arc(c: [f64;2],r: f64,a0: f64,a1: f64) -> ProfileEdge {
    ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],XY,[1.,0.,0.]),r,span:Some([a0,a1])}
}

/// `n` lobes of radius `r` on a pitch circle `p`, joined by blends drawn through the points where a
/// blend of `rho` would be tangent to them, each blend's centre slid out by `slid`: arcs joined at
/// those points and crossing there at about `slid` over their size, not tangent.
fn lobed(n: usize,p: f64,r: f64,rho: f64,slid: f64,height: f64) -> (Brep,Vec<[f64;2]>) {
    let half = PI/n as f64;
    let q = p*half.cos()+((r+rho).powi(2)-(p*half.sin()).powi(2)).sqrt();
    let at = |q: f64,t: f64| [q*t.cos(),q*t.sin()];
    let c: Vec<[f64;2]> = (0..n).map(|i| at(p,2.*half*i as f64)).collect();
    let b: Vec<[f64;2]> = (0..n).map(|i| at(q,2.*half*i as f64+half)).collect();
    let moved: Vec<[f64;2]> = (0..n).map(|i| at(q+slid,2.*half*i as f64+half)).collect();
    let to = |a: [f64;2],b: [f64;2]| [b[0]-a[0],b[1]-a[1]];
    let mut edges = Vec::new();
    for i in 0..n {
        let j = (i+1)%n;
        let a0 = ang(to(c[i],b[(i+n-1)%n]));
        let mut a1 = ang(to(c[i],b[i]));
        while a1 <= a0 { a1 += TAU }
        edges.push(arc(c[i],r,a0,a1));
        let joint = |k: usize| { let d = to(c[k],b[i]); let l = d[0].hypot(d[1]); [c[k][0]+r*d[0]/l,c[k][1]+r*d[1]/l] };
        let (e,s) = (to(moved[i],joint(i)),to(moved[i],joint(j)));
        let (mut lo,hi) = (ang(s),ang(e));
        while lo >= hi { lo -= TAU }
        while lo < hi-TAU { lo += TAU }
        edges.push(arc(moved[i],e[0].hypot(e[1]),lo,hi));
    }
    (prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![edges]},0.,height).unwrap(),c)
}

/// **What stands on a lobe is united with the plate or cut from it, however far the blends are drawn
/// from tangent to it, to three micrometres** (`boolean`'s `Arrangement::seamed`): the joint's edge
/// is where the boss's cylinder touches the blend's. Every stand, flush with either side of the
/// plate, inside its thickness or through it, the blends sunk into the lobes or stood off them:
/// closed, to its closed form.
#[test]
fn a_boss_on_a_lobe_its_blends_miss_being_tangent_to_builds() {
    let stands: [([f64;2],Op);7] = [([0.,16.],Op::Union),([2.,16.],Op::Union),([5.,16.],Op::Union),([6.,16.],Op::Union),
        ([-1.,16.],Op::Union),([2.,16.],Op::Cut),([-1.,16.],Op::Cut)];
    for (n,p,r,rho) in [(12,40.,8.,5.),(4,25.,7.,12.),(6,30.,8.,8.)] {
        for slid in [0.,1e-7,1e-6,5e-6,1e-5,1e-4,3e-4,1e-3,3e-3].into_iter().flat_map(|x| [x,-x]) {
            let (plate,c) = lobed(n,p,r,rho,slid,6.);
            let v0 = volume(&plate);
            for (z,op) in stands {
                let rod = rod([c[1][0],c[1][1],0.],r,z);
                let said = format!("{n} lobes, the blends slid {slid:e}, a rod over {z:?}, {op:?}");
                let out = combined_written(&plate,None,&rod,op,0.).unwrap_or_else(|e| panic!("{said}: {e}")).0;
                let tol = tolerance(plate.size().max(rod.size()));
                out.check(10.*tol).unwrap_or_else(|e| panic!("{said}: {e}"));
                let inside = (z[1].min(6.)-z[0].max(0f64)).max(0.);
                let want = if op == Op::Union { v0+PI*r*r*(z[1]-z[0]-inside) } else { v0-PI*r*r*inside };
                // (either wall read on the other's surface where the two are one, `ON_CURVE` tolerances)
                let within = cad_kernel::tolerant::ON_CURVE*tol*TAU*r*(z[1]-z[0]);
                assert!((volume(&out)-want).abs() <= within,"{said}: {} against {want}, within {within:e}",volume(&out));
            }
        }
    }
}
