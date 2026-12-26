//! **`Brep::check` reads a use where its curves say it could leave its edge, and a face where its
//! sheet could fold** (#880, #993): two bodies built by hand, each wrong in a way the edge's eighths
//! cannot show, beside the same body right.
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,EdgeId,Editor,Face,Pcurve,VertexId};
use std::sync::Arc;

type V = [f64;3];

fn line(a: V,b: V) -> Curve {
    Curve::BSpline(Arc::new(BSpline::new(1,vec![0.,0.,1.,1.],vec![a,b]).unwrap()))
}

/// One Bézier span over `knots`, its poles the blossoms of `f` read at the Greville corners: the
/// polynomial of degree `n` through `n + 1` values of it, solved for its Bernstein coefficients.
fn bezier(n: usize,[a,b]: [f64;2],f: impl Fn(f64) -> Vec<f64>) -> Vec<Vec<f64>> {
    let choose = |n: usize,k: usize| (0..k).fold(1.,|c,i| c*(n-i) as f64/(i+1) as f64);
    let at: Vec<f64> = (0..=n).map(|k| k as f64/n as f64).collect();
    let mut m: Vec<Vec<f64>> = at.iter().map(|&s| {
        let mut row: Vec<f64> = (0..=n).map(|k| choose(n,k)*s.powi(k as i32)*(1.-s).powi((n-k) as i32)).collect();
        row.extend(f(a+(b-a)*s)); row }).collect();
    for i in 0..=n {
        let p = (i..=n).max_by(|&x,&y| m[x][i].abs().total_cmp(&m[y][i].abs())).unwrap();
        m.swap(i,p);
        let d = m[i][i];
        m[i].iter_mut().for_each(|x| *x /= d);
        for j in (0..=n).filter(|&j| j != i) { let k = m[j][i]; let r = m[i].clone(); m[j].iter_mut().zip(&r).for_each(|(x,y)| *x -= k*y); }
    }
    m.into_iter().map(|r| r[n+1..].to_vec()).collect()
}
fn clamped(n: usize,[a,b]: [f64;2]) -> Vec<f64> { let mut k = vec![a;n+1]; k.extend(vec![b;n+1]); k }
fn spline(n: usize,t: [f64;2],f: impl Fn(f64) -> V) -> Curve {
    let poles = bezier(n,t,|x| f(x).to_vec()).into_iter().map(|p| [p[0],p[1],p[2]]).collect();
    Curve::BSpline(Arc::new(BSpline::new(n,clamped(n,t),poles).unwrap()))
}

/// How far the seam's two leaves stand from `u = 0` at the height `v`.
fn s(v: f64) -> f64 { 1.-v*v }
/// **A sheet with a swallowtail at each end of a seam**: `(3u⁴ − 2s²u², 4s²u − 4u³, v)`, `s = 1 − v²`,
/// folded along `u = ±s/√3`, its two leaves crossing at `u = ±s` along the curve `(s⁴, 0, v)`.
fn swallowed(u: f64,v: f64) -> V { let w = s(v)*s(v); [3.*u.powi(4)-2.*w*u*u,4.*w*u-4.*u.powi(3),v] }

/// **The wedge behind the swallowtailed sheet**, between `v = ±1`, `y ≥ 0` and `x ≤ y + 16`, the
/// sheet's face from `u = −2` to the crossing. `leaf` is the leaf the crossing's pcurve is laid on:
/// −1 the face's own; +1 the one past both folds, the same curve in space, with which the face's
/// region holds the tongue between the leaves too.
fn wedge(leaf: f64) -> Brep {
    let across: Vec<Vec<V>> = {
        // (degree 4 along `u`, then each coefficient of degree 4 along `v`)
        let rows = bezier(4,[-2.,2.],|u| bezier(4,[-1.,1.],|v| swallowed(u,v).to_vec()).concat());
        rows.into_iter().map(|r| r.chunks(3).map(|p| [p[0],p[1],p[2]]).collect()).collect()
    };
    let sheet = Surface::BSpline(Frame::WORLD,Arc::new(Net::of(4,4,clamped(4,[-2.,2.]),clamped(4,[-1.,1.]),across,None)));
    let mut b = Editor::new();
    let ends = [-1.,1.];
    let o = ends.map(|z| b.vertex([0.,0.,z]));
    let a = ends.map(|z| b.vertex([16.,0.,z]));
    let c = ends.map(|z| b.vertex([48.,32.,z]));
    let mut edge = |k: Curve,t: [f64;2],v: [VertexId;2]| b.edge(EdgeCurve::Curve(k),t,v);
    let seam = edge(spline(8,[-1.,1.],|v| [s(v).powi(4),0.,v]),[-1.,1.],o);
    let back = edge(spline(4,[-1.,1.],|v| swallowed(-2.,v)),[-1.,1.],c);
    let up = edge(line([16.,0.,-1.],[16.,0.,1.]),[0.,1.],a);
    let rims = [0,1].map(|k| edge(spline(4,[-2.,0.],|u| swallowed(u,ends[k])),[-2.,0.],[c[k],o[k]]));
    let floor = [0,1].map(|k| edge(line([0.,0.,ends[k]],[16.,0.,ends[k]]),[0.,1.],[o[k],a[k]]));
    let slant = [0,1].map(|k| edge(line([16.,0.,ends[k]],[48.,32.,ends[k]]),[0.,1.],[a[k],c[k]]));
    let straight = |b: &Editor,name: &str,frame: Frame,uses: &[(EdgeId,bool)]| -> Face {
        let surface = Surface::Plane(frame);
        let l = uses.iter().map(|&(e,reversed)| {
            let [p,q] = b.edges()[e.index()].v.map(|v| surface.inverse(b.vertices()[v.index()].p));
            Coedge {edge:e,reversed,pcurve:Pcurve::Inverse {a:p,b:q}}
        }).collect();
        Face {surface,reversed:false,loops:vec![l],name:name.into()}
    };
    let faces = [
        straight(&b,"floor",Frame::new([0.;3],[0.,-1.,0.],[1.,0.,0.]),&[(floor[0],false),(up,false),(floor[1],true),(seam,true)]),
        straight(&b,"slant",Frame::new([16.,0.,0.],[1.,-1.,0.],[0.,0.,1.]),&[(slant[0],false),(back,false),(slant[1],true),(up,true)]),
        straight(&b,"foot",Frame::new([0.,0.,-1.],[0.,0.,-1.],[1.,0.,0.]),&[(rims[0],true),(slant[0],true),(floor[0],true)]),
        straight(&b,"head",Frame::new([0.,0.,1.],[0.,0.,1.],[1.,0.,0.]),&[(rims[1],false),(floor[1],false),(slant[1],false)]),
    ];
    for f in faces { b.face(f); }
    let own = |edge: EdgeId,reversed: bool,pcurve: Pcurve| Coedge {edge,reversed,pcurve};
    b.face(Face {surface:sheet,reversed:false,name:"sheet".into(),loops:vec![vec![
        own(rims[0],false,Pcurve::Line {a:[-2.,-1.],b:[0.,-1.]}),
        own(seam,false,Pcurve::Curve(Arc::new(spline(2,[-1.,1.],|v| [leaf*s(v),v,0.])))),
        own(rims[1],true,Pcurve::Line {a:[-2.,1.],b:[0.,1.]}),
        own(back,true,Pcurve::Line {a:[-2.,-1.],b:[-2.,1.]}),
    ]]});
    b.finish()
}

fn simpson(a: f64,b: f64,n: usize,f: impl Fn(f64) -> f64) -> f64 {
    let h = (b-a)/n as f64;
    (0..=n).map(|i| f(a+h*i as f64)*if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. }).sum::<f64>()*h/3.
}

/// The wedge's volume from its definition: each level's area by Green's theorem round the sheet's
/// curve there and the two straight walls, summed over the height.
fn wedge_volume() -> f64 {
    simpson(-1.,1.,200,|v| {
        let w = s(v)*s(v);
        let round = simpson(-2.,-s(v),200,|u| {
            let ([x,y,_],dx,dy) = (swallowed(u,v),12.*u.powi(3)-4.*w*u,4.*w-12.*u*u);
            0.5*(x*dy-y*dx)
        });
        let top = swallowed(-2.,v);
        0.5*16.*top[1]+round
    })
}

/// **A face whose region holds its sheet's folds is refused** (#880): the wedge with its seam on the
/// sheet's own leaf is checked and encloses its volume; with the same seam laid on the leaf past
/// both folds — each point of it on the sheet and on the edge, both its corners the very same
/// parameters, its loop turning the same way — the face holds the tongue between the leaves, its
/// volume is off by 0.78, and the check says where the sheet folds.
#[test]
fn a_face_holding_a_fold_of_its_sheet_is_refused() {
    let (right,wrong) = (wedge(-1.),wedge(1.));
    let known = wedge_volume();
    right.check(1e-9).unwrap();
    let v = cad_kernel::props::volume(&right);
    assert!((v-known).abs() < 1e-7*known,"{v} against {known}");
    let off = cad_kernel::props::volume(&wrong)-known;
    assert!(off.abs() > 0.5,"the wrong leaf's volume is {off} off");
    let why = wrong.check(1e-9).expect_err("a face holding two folds passes the check").to_string();
    assert!(why.contains("folds back"),"{why}");
}

/// **An edge is read between the places it was fitted through** (#993): a vault's prism, and the
/// same with one rim's curve put through the same places at every eighth and 1e-5 off between
/// them, as two cutters fitted apart leave a rim they share. The wrong one states no gap, and is
/// refused; once measured it states the gap and is held to it.
#[test]
fn an_edge_is_read_between_its_eighths() {
    use cad_kernel::build::{prism,Profile,ProfileEdge};
    let arch = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[4.,0.,0.],[2.,3.,0.],[0.,0.,0.]]).unwrap();
    let section = Profile {origin:[0.;3],normal:[0.,0.,1.],names:Vec::new(),
        loops:vec![vec![ProfileEdge::Line {a:[0.;3],b:[4.,0.,0.]},ProfileEdge::Spline(Arc::new(arch))]]};
    let vault = prism(&section,0.,2.).unwrap();
    vault.check(1e-9).unwrap();
    let rim = (0..vault.edges().len()).find(|&i| matches!(&vault.edges()[i].curve,EdgeCurve::Curve(c @ Curve::BSpline(_))
        if c.point(vault.edges()[i].t[0])[2] > 1.)).expect("the vault's upper rim");
    let e = &vault.edges()[rim];
    let EdgeCurve::Curve(c) = &e.curve else { unreachable!() };
    let at = |k: usize| e.t[0]+(e.t[1]-e.t[0])*k as f64/16.;
    let (mut knots,mut poles) = (vec![e.t[0]],vec![c.point(at(0))]);
    for k in 0..8 {
        let [p,m,q] = [0,1,2].map(|j| c.point(at(2*k+j)));
        // (the span's middle pole, its curve's middle 1e-5 off the arch)
        poles.push([0,1,2].map(|i| 2.*m[i]-0.5*(p[i]+q[i])+if i == 1 { 2e-5 } else { 0. }));
        poles.push(q);
        knots.extend([at(2*k);2]);
    }
    knots.extend([e.t[1];3]);
    let strayed = Curve::BSpline(Arc::new(BSpline::new(2,knots,poles).unwrap()));
    for k in 0..=8 { assert!(cad_kernel::space::distance(strayed.point(at(2*k)),c.point(at(2*k))) < 1e-14) }
    let mut b = Editor::from_brep(vault.clone());
    b.set_edge_curve(EdgeId::new(rim),EdgeCurve::Curve(strayed));
    let why = b.check(1e-9).expect_err("an edge 1e-5 off its face passes the check").to_string();
    assert!(why.contains("off it"),"{why}");
    b.measure_tolerances();
    let stated = b.edges()[rim].tol();
    assert!((stated-1e-5).abs() < 1e-6,"{stated:e} stated");
    b.check(1e-9).unwrap();
}

/// **Two edges of one face that cross are refused** (#993): a crescent's prism, between an arch and a
/// curve running back under it, and the same with the curve weaving over the arch by 1e-4 and back:
/// each cap's edges lie on its plane and meet at its corners, its loop turns the right way, and the
/// caps bound nothing. Refused naming two edges and where; with the weave a tenth of what is asked
/// for, the two are one line to it, and nothing is said.
#[test]
fn a_face_whose_edges_cross_is_refused() {
    use cad_kernel::build::{prism,Profile,ProfileEdge};
    let arch = |x: f64| 0.75*x*(4.-x);
    // under the arch by a tenth of its rise, but for a weave about x = 2
    let back = |weave: f64| {
        let mut knots = vec![0.;4];
        let mut poles = vec![[0.;3]];
        let n = 16;
        let y = |x: f64| { let w = (1.-(x-2.)*(x-2.)).max(0.); arch(x)-0.1*x*(4.-x)*(1.-w.powi(3))+w.powi(3)*weave };
        for k in 0..n {
            let (a,b) = (4.*k as f64/n as f64,4.*(k+1) as f64/n as f64);
            let slope = |x: f64| (y(x+1e-6)-y(x-1e-6))/2e-6;
            let h = (b-a)/3.;
            poles.extend([[a+h,y(a)+h*slope(a),0.],[b-h,y(b)-h*slope(b),0.],[b,y(b),0.]]);
            knots.extend([b;3]);
        }
        knots.push(4.);
        BSpline::new(3,knots,poles).unwrap()
    };
    let over = BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![[4.,0.,0.],[2.,6.,0.],[0.,0.,0.]]).unwrap();
    let body = |weave: f64| {
        let section = Profile {origin:[0.;3],normal:[0.,0.,1.],names:Vec::new(),
            loops:vec![vec![ProfileEdge::Spline(Arc::new(back(weave))),ProfileEdge::Spline(Arc::new(over.clone()))]]};
        prism(&section,0.,2.).unwrap()
    };
    body(-1e-2).check(1e-9).unwrap();
    let woven = body(1e-4);
    let why = woven.check(1e-9).expect_err("a face whose edges cross passes the check").to_string();
    assert!(why.contains("cross near"),"{why}");
    woven.check(1e-3).unwrap();
}
