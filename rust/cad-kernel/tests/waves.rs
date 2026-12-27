//! **A face's edge is drawn as it runs, however many waves it has** (#1672): a rim whose every sixteenth
//! stands on one line, its waves between them, is not that line. Drawn as one, a point beside a wave was
//! read on the wrong side of the face, and a tool in the open beside the wall came back as material.
use super::side_by_side::{body,V};
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface};
use cad_kernel::nurbs::{interpolate,interpolate_net,Parametrization};
use cad_kernel::props::volume;
use std::f64::consts::PI;
use std::sync::Arc;

/// The front of `wavy` at `x` and `z`.
fn front(waves: usize,x: f64,z: f64) -> f64 { let down = 1.-z; 0.5*(PI*waves as f64*x/8.+0.3*down).sin()*(1.+0.3*down*down) }

/// A block 8 by 5 by 1, its front `waves` half-waves of 0.5 and up, their phase leaning with the height.
fn wavy(waves: usize) -> cad_kernel::topo::Brep {
    let n = 8*waves;
    let net: Vec<V> = (0..=n).flat_map(|i| (0..5).map(move |j| {
        let (x,z) = (8.*i as f64/n as f64,j as f64/4.);
        [x,front(waves,x,z),z]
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
    body(&points,&loops,&curves,&[("wall",wall.clone())])
}

#[test]
fn a_tool_beside_a_wavy_wall_is_cut_as_the_wall_stands() {
    for waves in [8,15,16,17,32,64] {
        let (y,b) = (|x: f64,z: f64| front(waves,x,z),wavy(waves));
        let tol = tolerance(b.size());
        b.check(tol).unwrap();
        // blocks a tenth of a wave across at each wave's middle, clear of the wall, wholly in the
        // material or wholly out of it, inside the height and through either end
        let w = 0.8/waves as f64;
        for (lo,hi) in [(0.3,0.6),(-0.5,0.4),(0.6,1.5)] { for i in (1..waves).step_by((waves/3).max(6)) { for near in [-0.3,0.1,0.4] {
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

/// **No chord of a mesh passes over a wave of its edge** (`Curve::marks`): a prism over whole waves,
/// a point's path of a slide and two turns, its every sixteenth on one line and running along it,
/// is meshed to the bar asked of it, not as the block under that line.
#[test]
fn a_wavy_edge_is_meshed_as_it_runs() {
    use cad_kernel::build::{prism,Profile,ProfileEdge};
    use cad_kernel::trochoid::{Term,Trochoid};
    for waves in [3,4,16,64] {
        // x = t, y = 0.2 (cos ωt − 1): on y = 0, and along it, at every whole wave
        let (long,w) = (8.,2.*PI*waves as f64/8.);
        let turn = |w: f64| Term {a:[0.,0.1],b:[0.;2],w};
        let terms = vec![Term {a:[0.,-0.2],b:[1.,0.],w:0.},turn(w),turn(-w)];
        let wave = Trochoid::of(Frame::WORLD,terms,[0.,long],[0.;2]).curve();
        let line = |a: V,b: V| ProfileEdge::Line {a,b};
        let p = Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![vec![ProfileEdge::Exact(wave),
            line([long,0.,0.],[long,3.,0.]),line([long,3.,0.],[0.,3.,0.]),line([0.,3.,0.],[0.;3])]]};
        let b = prism(&p,0.,1.).unwrap();
        let bar = 1e-3;
        let m = cad_kernel::mesh::mesh(&b,bar,0.5).unwrap();
        // the level faces' triangles, their corners all at one height, cover the profile twice
        let got: f64 = m.tris.iter().map(|t| t.map(|i| m.pts[i as usize])).filter(|t| t[0][2] == t[1][2] && t[1][2] == t[2][2])
            .map(|[a,b,c]| ((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])).abs()/4.).sum();
        let want = long*3.+0.2*long;
        // (the wall's length at most, the bar deep)
        assert!((got-want).abs() < 2.*bar*long,"{waves} waves: {got} for {want}, {} triangles",m.tris.len());
    }
}

/// **A pcurve is written as its edge runs** (`step::write`): a quarter of a round under a top of whole
/// waves, 16 and 32 of them to its rim, the rim on its round a curve of the round's parameters, on one
/// level at its every sixteenth and running along it there, is read back the body it was.
#[test]
fn a_wavy_rim_is_written_as_it_runs() {
    use cad_kernel::topo::Pcurve;
    use cad_kernel::trochoid::{Term,Trochoid};
    use cad_kernel::{step,step_read};
    for waves in [3,4,16,32] {
        // the rim at u, a quarter turn at radius 2, over the chord from (0, 0) to its ends
        let (n,w) = (16*waves,2.*PI*waves as f64);
        let rim = |u: f64| { let a = u*PI/2.; [2.*a.cos(),2.*a.sin(),1.+0.1*((w*u).cos()-1.)] };
        let at = |u: f64,v: f64| { let (p,q) = (rim(u),[1.-u,u,1.]); std::array::from_fn(|k| (1.-v)*p[k]+v*q[k]) };
        let net: Vec<V> = (0..=n).flat_map(|i| [0.,1.].map(|v| at(i as f64/n as f64,v))).collect();
        let net = interpolate_net(&net,n+1,2,Parametrization::Even).unwrap();
        let top = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(net));
        let ts: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
        let along = |at: &dyn Fn(f64) -> V| Curve::BSpline(Arc::new(interpolate(&ts.iter().map(|&t| at(t)).collect::<Vec<_>>(),&ts,3).unwrap()));
        let points = [[1.,0.,0.],[2.,0.,0.],[0.,2.,0.],[0.,1.,0.],[1.,0.,1.],[2.,0.,1.],[0.,2.,1.],[0.,1.,1.]];
        let loops: [(&str,&[(usize,usize)]);6] = [("foot",&[(3,0),(2,0),(1,0),(0,0)]),("top",&[(4,0),(5,0),(6,0),(7,0)]),
            ("start",&[(0,0),(1,0),(5,0),(4,0)]),("round",&[(1,0),(2,0),(6,0),(5,0)]),
            ("end",&[(2,0),(3,0),(7,0),(6,0)]),("flat",&[(3,0),(0,0),(4,0),(7,0)])];
        let curves = [((1,2,0),along(&|u| { let p = rim(u); [p[0],p[1],0.] })),((5,6,0),along(&rim))];
        let b = body(&points,&loops,&curves,&[("top",top),("round",Surface::Cylinder(Frame::WORLD,2.))]);
        // the rim on its round: the angle running evenly, the height the wave
        let turn = |w: f64| Term {a:[0.,0.05],b:[0.;2],w};
        let terms = vec![Term {a:[0.,0.9],b:[PI/2.,0.],w:0.},turn(w),turn(-w)];
        let wave = Arc::new(Trochoid::of(Frame::WORLD,terms,[0.,1.],[0.;2]).curve());
        let on = b.faces()[3].loops[0].iter().map(|c| c.edge).find(|e| b.faces()[1].loops[0].iter().any(|d| d.edge == *e)).unwrap();
        let mut ed = b.edit();
        ed.map_coedges(|f,_,_,c| if f.index() == 3 && c.edge == on { c.pcurve = Pcurve::Curve(wave.clone()) });
        ed.measure_tolerances();
        let b = ed.finish();
        let tol = tolerance(b.size());
        b.check(tol).unwrap();
        let text = step::write(&b,"round",tol,step::Fit::Within(1e-4)).unwrap();
        assert!(text.contains("PCURVE("),"{waves} waves: no pcurve written");
        // (no curve in the file has fewer poles than its waves need: a line through the sixteenths did)
        let curves: Vec<usize> = text.lines().filter(|l| l.contains("B_SPLINE_CURVE_WITH_KNOTS(")).map(|l| l.split("),").next().unwrap().matches('#').count()-1).collect();
        assert!(curves.len() >= 3 && curves.iter().all(|&n| n > 2*waves),"{waves} waves: curves of {curves:?} poles");
        let back = step_read::read(&text).unwrap_or_else(|e| panic!("{waves} waves: {e:?}"));
        assert!((volume(&back[0].brep)-volume(&b)).abs() < 1e-3,"{waves} waves: {} for {}",volume(&back[0].brep),volume(&b));
    }
}
