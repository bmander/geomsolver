//! **A face's edge is drawn as it runs, however many waves it has** (#993): a rim whose every sixteenth
//! stands on one line, its waves between them, is not that line. Drawn as one, a point beside a wave was
//! read on the wrong side of the face, and a tool in the open beside the wall came back as material.
use super::side_by_side::{body,V};
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::nurbs::{interpolate,interpolate_net,Parametrization};
use cad_kernel::props::volume;
use std::f64::consts::PI;
use std::sync::Arc;

#[test]
fn a_tool_beside_a_wavy_wall_is_cut_as_the_wall_stands() {
    // a block 8 by 5 by 1, its front `waves` half-waves of 0.5 and up, their phase leaning with the height
    for waves in [15,16,32] {
        let n = 8*waves;
        let y = |x: f64,z: f64| { let down = 1.-z; 0.5*(PI*waves as f64*x/8.+0.3*down).sin()*(1.+0.3*down*down) };
        let net: Vec<V> = (0..=n).flat_map(|i| (0..5).map(move |j| {
            let (x,z) = (8.*i as f64/n as f64,j as f64/4.);
            [x,y(x,z),z]
        })).collect();
        let net = interpolate_net(&net,n+1,5,Parametrization::Even).unwrap();
        let wall = Surface::BSpline(Frame::about([0.;3],[0.,-1.,0.]),Arc::new(net));
        let along = |m: usize,at: &dyn Fn(f64) -> V| {
            let ts: Vec<f64> = (0..=m).map(|i| i as f64/m as f64).collect();
            Curve::BSpline(Arc::new(interpolate(&ts.iter().map(|&t| at(t)).collect::<Vec<_>>(),&ts,3).unwrap()))
        };
        let row = |v: f64| along(n,&|u| wall.point([u,v]));
        let side = |u: f64| along(16,&|v| wall.point([u,v]));
        let points = [wall.point([0.,0.]),wall.point([1.,0.]),[8.,5.,0.],[0.,5.,0.],
            wall.point([0.,1.]),wall.point([1.,1.]),[8.,5.,1.],[0.,5.,1.]];
        let loops: [(&str,&[(usize,usize)]);6] = [("foot",&[(3,0),(2,0),(1,0),(0,0)]),("top",&[(4,0),(5,0),(6,0),(7,0)]),
            ("wall",&[(0,0),(1,0),(5,0),(4,0)]),("right",&[(1,0),(2,0),(6,0),(5,0)]),
            ("back",&[(2,0),(3,0),(7,0),(6,0)]),("left",&[(3,0),(0,0),(4,0),(7,0)])];
        let curves = [((0,1,0),row(0.)),((4,5,0),row(1.)),((0,4,0),side(0.)),((1,5,0),side(1.))];
        let b = body(&points,&loops,&curves,&[("wall",wall.clone())]);
        let tol = tolerance(b.size());
        b.check(tol).unwrap();
        // blocks a tenth of a wave across at each wave's middle, clear of the wall, wholly in the
        // material or wholly out of it, inside the height and through either end
        let w = 0.8/waves as f64;
        for (lo,hi) in [(0.3,0.6),(-0.5,0.4),(0.6,1.5)] { for i in (1..waves).step_by(6) { for near in [-0.3,0.1,0.4] {
            let x = 8.*(i as f64+0.5)/waves as f64;
            let at = (0..81).map(|k| y(x-w+w*(k%9) as f64/4.,(lo+(hi-lo)*(k/9) as f64/8.).clamp(0.,1.)));
            let (least,most) = at.fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),q| (a.min(q),b.max(q)));
            let want = if most < near-0.01 { 0.1*w*(f64::min(hi,1.)-f64::max(lo,0.)) }
                else if least > near+0.06 { 0. } else { continue };
            let tool = cad_kernel::block([x-w,near,lo],[x+w,near+0.05,hi]).unwrap();
            let what = format!("{waves} waves, a tool at x {x}, y {near}, z {lo} to {hi}");
            for (op,want) in [(Op::Common,want),(Op::Cut,volume(&b)-want)] {
                let c = boolean(&b,&tool,op,tol).unwrap_or_else(|e| panic!("{what}, {op:?}: {e}"));
                assert!((volume(&c)-want).abs() < 1e-7,"{what}, {op:?}: {} for {want}",volume(&c));
            }
        } } }
    }
}
