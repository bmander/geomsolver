//! **A run along a sheet that ends just past the run's end** (#1159 item 2): a slab's front wall is
//! a sheet whose net stops a little past where a wall leaning back across the slab cuts the top
//! front rim off. The ball rolls on past that wall farther than the net reaches, so the offsets
//! its centre runs between are the sheets carried on past their edges by their own polynomials.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::tolerance;
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

const L: f64 = 20.;
const W: f64 = 8.;
const H: f64 = 5.;

/// The plane through `o` spanned by `a` and `b` as a bicubic, its poles evenly spaced along each.
fn plane(o: [f64;3],a: [f64;3],b: [f64;3]) -> Net {
    let at = |i: usize,j: usize| { let (s,t) = (i as f64/3.,j as f64/3.); [0,1,2].map(|k| o[k]+s*a[k]+t*b[k]) };
    let poles = (0..4).map(|i| (0..4).map(|j| at(i,j)).collect()).collect();
    let k = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    Net::of(3,3,k.clone(),k,poles,None)
}

/// The larger of the two parts `net` cuts `body` into.
fn cut(body: &Brep,net: Net) -> Brep {
    let cells = cad_kernel::split(body,&cad_kernel::sheet(net).unwrap(),tolerance(body.size())).unwrap();
    cells.into_iter().max_by(|a,b| volume(a).total_cmp(&volume(b))).unwrap()
}

/// The plane `y = 0` as a bicubic over `x` from −1 to `L + reach` and `z` from −1 to `H + 1`, `z`
/// affine in its `v` and `x` a cubic in its `u` that comes to its end slowing, 0.06 a unit of `u`,
/// and turning back: carried on by its polynomials past the edge, it goes on along `x` some 2e-5
/// and folds back over itself.
fn front(reach: f64) -> Net {
    let end = L+reach;
    let xs = [-1.,6.,end-0.02,end];
    let poles = xs.iter().map(|&x| (0..4).map(|j| [x,0.,-1.+(H+2.)*j as f64/3.]).collect()).collect();
    let k = vec![0.,0.,0.,0.,1.,1.,1.,1.];
    Net::of(3,3,k.clone(),k,poles,None)
}

/// The slab from `x = 0` to the wall `x = L + y tan α`, its top `z = H` and its front `y = 0` each
/// a sheet: the top's the plane there as a bicubic reaching well past the slab, the front's
/// `front`.
fn slab(alpha: f64,reach: f64) -> Brep {
    let t = alpha.to_radians().tan();
    let corners = [[0.,-1.,0.],[L-t,-1.,0.],[L+W*t,W,0.],[0.,W,0.]];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect();
    let block = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,H+1.).unwrap();
    let topped = cut(&block,plane([-2.,-2.,H],[L+W+4.,0.,0.],[0.,W+4.,0.]));
    let mut body = cut(&topped,front(reach));
    // (each face its own name: faces of one name are read as pieces of one face)
    body.rename_faces(|i,n| *n = format!("face {i}").into());
    body
}

/// **A rim cut off past the edge of the sheet it runs along**: the wall leaning back 30° from
/// square, the ball's centre must roll on some `r tan α` past the rim's end before the section clears
/// it, past the 0.3 the net reaches. The round removes the corner's section `S = (1 − π/4) r²`
/// from `x = 0` to the wall at each of its points: `S (L + tan α ȳ)`, `ȳ = r (10 − 3π) / (3 (4 − π))`
/// its middle's depth behind the front.
#[test]
fn a_rim_rolled_past_the_edge_of_its_sheet_is_its_closed_form() {
    let r = 1.;
    for alpha in [30.,-30.] {
        let body = slab(alpha,0.3);
        let tol = tolerance(body.size());
        let round = cad_kernel::fillet::roll(&body,[L/2.,0.,H],r,tol).unwrap();
        let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        let s = (1.-PI/4.)*r*r;
        let depth = r*(10.-3.*PI)/(3.*(4.-PI));
        let removed = s*(L+alpha.to_radians().tan()*depth);
        let (before,after) = (volume(&body),volume(&rounded));
        assert!(((before-after)-removed).abs() <= 1e-9*before,"leaning {alpha}°: removed {} against {removed}",before-after);
    }
}

/// **A sheet run on along its tangents** (`Net::run_on`): over its own domain the sheet it was,
/// and past the edge it was run on at, each way and at each end, the edge's point carried on along
/// the sheet's rate across it there.
#[test]
fn a_sheet_run_on_is_its_tangent_extension() {
    let bump = [[0.,1.,-0.5,0.5],[0.8,-0.6,1.2,0.],[-0.4,1.,0.2,0.9],[0.3,-0.2,0.6,-0.7]];
    let poles = (0..4).map(|i| (0..4).map(|j| [2.*i as f64,3.*j as f64,bump[i][j]]).collect()).collect();
    let k = vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.];
    let poles: Vec<Vec<[f64;3]>> = [poles,vec![vec![[8.,0.,0.3],[8.,3.,-0.2],[8.,6.,0.4],[8.,9.,0.1]]]].concat();
    let net = Net::of(3,3,k,vec![0.,0.,0.,0.,1.,1.,1.,1.],poles,None);
    let close = |a: [f64;3],b: [f64;3]| cad_kernel::space::distance(a,b) <= 1e-12*(1.+cad_kernel::space::norm(a));
    for k in [0,1] {
        for high in [false,true] {
            let on = net.run_on(k,high,0.7).unwrap();
            let [lo,hi] = on.domain()[k];
            assert!(((hi-lo)-1.7).abs() <= 1e-12,"{k} {high}: {:?}",on.domain());
            for i in 0..=8 {
                for j in 0..=8 {
                    let uv = [i as f64/8.,j as f64/8.];
                    assert!(close(on.point(uv[0],uv[1]),net.point(uv[0],uv[1])),"{k} {high}: at {uv:?}");
                }
            }
            let edge = if high { 1. } else { 0. };
            for j in 0..=8 {
                let w = j as f64/8.;
                for s in [0.1,0.4,0.7] {
                    let s = if high { s } else { -s };
                    let (at,past) = if k == 0 { ([edge,w],[edge+s,w]) } else { ([w,edge],[w,edge+s]) };
                    let (x,su,sv) = net.d1(at[0],at[1]);
                    let d = if k == 0 { su } else { sv };
                    let want = [0,1,2].map(|c| x[c]+s*d[c]);
                    assert!(close(on.point(past[0],past[1]),want),"{k} {high}: at {past:?}");
                }
            }
        }
    }
}
