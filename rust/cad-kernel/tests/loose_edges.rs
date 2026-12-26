//! **A cut across an edge a file left loose meets it where the edge itself crosses** (#993,
//! contract/booleans.md): an edge standing off its two faces is crossed in one place, and the faces'
//! own meetings with the tool end in two others, as far off as the edge was measured. They were no one
//! corner, and every cut across such an edge was refused (CADGenBench 207, 209, 211, 238, 246, 248).
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::geom::{tolerance,Curve,Frame,Rigid,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve,EdgeId,FaceId,Pcurve};
use crate::loose_slivers::block_with_a_lune;
use std::sync::Arc;

/// A block 10 by 10 by 1 whose edge along `y = 0, z = 1` is bowed by `(dy, dz)` at its middle, off
/// one or both of its faces: all else is exact.
fn bowed(dy: f64,dz: f64) -> Brep {
    let b = cad_kernel::block([0.;3],[10.,10.,1.]).unwrap();
    let at = |v: cad_kernel::VertexId| b.vertices()[v.index()].p;
    let e = (0..b.edges().len()).find(|&i| b.edges()[i].v.iter().all(|&v| at(v)[1] == 0. && at(v)[2] == 1.)).unwrap();
    let edge = b.edges()[e].clone();
    let (p,q) = (at(edge.v[0]),at(edge.v[1]));
    let ts = [0.,0.25,0.5,0.75,1.];
    let pts = ts.map(|t| [p[0]+t*(q[0]-p[0]),4.*t*(1.-t)*dy,1.+4.*t*(1.-t)*dz]);
    let curve = Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()));
    let mut ed = b.clone().edit();
    ed.replace_edge(EdgeId::new(e),EdgeCurve::Curve(curve),[0.,1.],edge.v);
    for (i,f) in b.faces().iter().enumerate() {
        let mut f = f.clone();
        for c in f.loops.iter_mut().flatten().filter(|c| c.edge.index() == e) {
            let ends = edge.v.map(|v| f.surface.inverse(at(v)));
            c.pcurve = Pcurve::Inverse {a:ends[0],b:ends[1]};
        }
        ed.set_face(FaceId::new(i),f);
    }
    ed.measure_tolerances();
    ed.finish()
}

/// `b` split by `tool`: both parts check, add up to it, and the part within is `within` to what the
/// gap along the edge (`off`, over its ten millimetres) holds. No edge is said looser than the body's
/// loosest over `sine`, what the tool leans on the block's faces by.
fn splits(what: &str,b: &Brep,tool: &Brep,sine: f64,within: Option<f64>,off: f64) {
    // (the cut's own curve, a fit over at most ten millimetres, is within the tolerance)
    splits_to(what,b,tool,sine,within,off,10.*tolerance(b.size()));
}

/// `splits`, the two parts adding up to the body within `bar`.
fn splits_to(what: &str,b: &Brep,tool: &Brep,sine: f64,within: Option<f64>,off: f64,bar: f64) {
    let tol = tolerance(b.size());
    b.check(tol).unwrap();
    let loosest = |b: &Brep| b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
    let part = |op| {
        let c = boolean(b,tool,op,tol).unwrap_or_else(|e| panic!("{what}, {op:?}: {e}"));
        c.check(tol).unwrap_or_else(|e| panic!("{what}, {op:?}: {e}"));
        assert!(loosest(&c) <= loosest(b)/sine+2.*tol,"{what}, {op:?}: {} past {}",loosest(&c),loosest(b));
        volume(&c)
    };
    let (common,cut) = (part(Op::Common),part(Op::Cut));
    assert!((common+cut-volume(b)).abs() < bar,"{what}: {common} and {cut} of {}",volume(b));
    if let Some(v) = within { assert!((common-v).abs() < 10.*off,"{what}: {common}, not {v}"); }
}

#[test]
fn a_block_with_a_loose_edge_is_cut_across_it() {
    let bodies = [("a lune",block_with_a_lune(),0.015),("out",bowed(-0.01,0.01),0.015),("in",bowed(0.01,-0.01),0.015),
        ("aside",bowed(0.01,0.01),0.015),("off one face",bowed(0.,0.01),0.01)];
    // a notch in the edge's middle, one at its end, and right across the block
    let tools = [([4.,-1.,0.5],[6.,1.,2.],1.),([-1.,-1.,0.5],[1.,1.,2.],0.5),([-1.,-1.,-1.],[5.,11.,2.],50.)];
    for (what,b,off) in &bodies {
        for (lo,hi,v) in tools { splits(&format!("{what} by {lo:?}"),b,&cad_kernel::block(lo,hi).unwrap(),1.,Some(v),*off); }
    }
}

/// A tool whose side leans `degrees` off the block's top, through the middle of the loose edge.
fn leaning(degrees: f64) -> Brep {
    let m = Rigid::turn([0.;3],[0.,1.,0.],(90.-degrees).to_radians());
    cad_kernel::block([0.,-20.,-30.],[30.,20.,30.]).unwrap().moved(&Rigid {t:[5.,0.,1.],..m})
}

#[test]
fn a_leaning_tool_reaches_a_loose_edge_by_the_sine_it_leans_at() {
    for degrees in [60f64,30.,13.,7.,-13.,-30.] {
        for (what,b,off) in [("out",bowed(-0.01,0.01),0.015),("in",bowed(0.01,-0.01),0.015),("off one face",bowed(0.,0.01),0.01)] {
            splits(&format!("{what} at {degrees}°"),&b,&leaning(degrees),degrees.to_radians().sin().abs(),None,off);
        }
    }
}

#[test]
fn a_loose_edge_cut_nearly_along_itself_is_refused_by_name() {
    // (two degrees: a sine of 0.035, the gap 29 times over along the top)
    let b = bowed(-0.01,0.01);
    let e = boolean(&b,&leaning(2.),Op::Cut,tolerance(b.size())).unwrap_err().to_string();
    assert!(e.contains("off its faces is crossed at 2.0"),"{e}");
}

/// `b`'s top a dome's net over it, `h` high in its middle, flat round its sides.
fn domed(b: &Brep,h: f64) -> Brep {
    let n = 11;
    let dome = |x: f64,y: f64| 1.+h*x*(10.-x)*y*(10.-y)/625.;
    let points: Vec<[f64;3]> = (0..n).flat_map(|i| (0..n).map(move |j| (i as f64,j as f64))).map(|(x,y)| [x,y,dome(x,y)]).collect();
    let net = cad_kernel::nurbs::interpolate_net(&points,n,n,cad_kernel::nurbs::Parametrization::Even).unwrap();
    let sheet = Surface::BSpline(Frame::about([0.;3],[0.,0.,1.]),Arc::new(net));
    let mut ed = b.clone().edit();
    let mut f = b.faces()[top(b)].clone();
    f.reversed ^= (f.surface.gradient([5.,5.,1.])[2] > 0.) != (sheet.gradient([5.,5.,dome(5.,5.)])[2] > 0.);
    for c in f.loops.iter_mut().flatten() {
        let ends = b.edges()[c.edge.index()].v.map(|v| sheet.inverse(b.vertices()[v.index()].p));
        c.pcurve = Pcurve::Inverse {a:ends[0],b:ends[1]};
    }
    f.surface = sheet;
    ed.set_face(FaceId::new(top(b)),f);
    ed.measure_tolerances();
    ed.finish()
}

/// The face whose corners all stand at `z = 1`.
fn top(b: &Brep) -> usize {
    b.faces().iter().position(|f| f.loops[0].iter().all(|c| b.edges()[c.edge.index()].v.iter().all(|&v| b.vertices()[v.index()].p[2] == 1.))).unwrap()
}

#[test]
fn a_loose_edge_of_a_sheet_is_cut_past_the_sheets_side() {
    // (the sheet ends at its side, a gap short of the edge, and its meeting with the tool ends there)
    let b = domed(&bowed(-0.01,0.01),0.5);
    for degrees in [90f64,60.,20.] {
        splits(&format!("a dome at {degrees}°"),&b,&leaning(degrees),degrees.to_radians().sin(),None,0.015);
    }
}

#[test]
fn a_pcurve_running_ahead_of_its_edge_is_cut_where_the_edge_is() {
    // the edge itself exact, its curve on the top 0.01 ahead of it in its middle
    let exact = bowed(0.,0.);
    let mut ed = exact.clone().edit();
    let mut f = exact.faces()[top(&exact)].clone();
    for c in f.loops.iter_mut().flatten() {
        let (Pcurve::Inverse {a,b},EdgeCurve::Curve(Curve::BSpline(_))) = (&c.pcurve,&exact.edges()[c.edge.index()].curve) else { continue };
        let ts = [0.,0.25,0.5,0.75,1.];
        let pts = ts.map(|t| { let s = t+0.004*t*(1.-t); [a[0]+s*(b[0]-a[0]),a[1]+s*(b[1]-a[1]),0.] });
        c.pcurve = Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap()))));
    }
    ed.set_face(FaceId::new(top(&exact)),f);
    ed.measure_tolerances();
    let b = ed.finish();
    for degrees in [90f64,30.] {
        splits(&format!("ahead at {degrees}°"),&b,&leaning(degrees),degrees.to_radians().sin(),None,0.01);
    }
}

/// Half a ball of radius 5 on the flat, its rim `gap` out off the ball.
fn half_ball(gap: f64) -> Brep {
    let whole = cad_kernel::build::sphere([0.;3],[0.,0.,1.],5.).unwrap();
    let half = boolean(&whole,&cad_kernel::block([-9.,-9.,0.],[9.,9.,9.]).unwrap(),Op::Common,tolerance(whole.size())).unwrap();
    let mut ed = half.clone().edit();
    for (i,e) in half.edges().iter().enumerate() {
        let EdgeCurve::Curve(Curve::Circle(frame,r)) = &e.curve else { continue };
        if e.v.iter().any(|v| half.vertices()[v.index()].p[2].abs() > 1e-9) { continue }
        ed.replace_edge(EdgeId::new(i),EdgeCurve::Curve(Curve::Circle(frame.clone(),r+gap)),e.t,e.v);
    }
    ed.measure_tolerances();
    ed.finish()
}

#[test]
fn a_half_ball_with_a_loose_rim_is_cut_through_and_beside_its_pole() {
    // (leaning, the tool meets the ball at an angle that turns over the gap itself; beside the pole, its
    // cut's edge is as loose as the rim at one end and passes the pole at the other)
    for gap in [1e-5,0.01,0.1] {
        let b = half_ball(gap);
        for degrees in [90f64,75.,60.] {
            for height in [5.,4.9] {
                let turn = Rigid::turn([0.;3],[0.,1.,0.],(90.-degrees).to_radians());
                let tool = cad_kernel::block([0.,-20.,-20.],[20.,20.,20.]).unwrap().moved(&Rigid {t:[0.,0.,height],..turn});
                // (four lines end within the gap of each of the rim's two corners, five from the middle)
                splits_to(&format!("a rim {gap} off at {degrees}° and {height}"),&b,&tool,degrees.to_radians().sin(),None,gap,10.*tolerance(b.size())+2.*4.*gap*gap*5./3.);
            }
        }
    }
}
