//! **Every side a mesh splits is split for both its triangles** (#904, `mesh::split_shared_diagonals`).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::{build,mesh};

/// **A lens thinner than the bar closes**: its two caps, a ball's each, are both triangulated
/// through the samples of the one circle they share, so they draw the same diagonals, several of
/// them sides of one triangle.  Splitting the first handed another side to the triangle's new half,
/// and that side, still listed on the old one, was then split for its other triangle alone: 34 to
/// 206 sides of these lenses stood open, and 20 of the crossed tori's cut beside one vertex, on
/// B-reps that `check`.
#[test]
fn a_lens_thinner_than_the_bar_is_meshed_closed() {
    for h in [5e-5,1e-3] {
        let ball = |z: f64| build::sphere([0.,0.,z],[1.,0.,0.],1.).unwrap();
        let lens = combined(&ball(0.),&ball(2.-2.*h),Op::Common,1e-7).unwrap();
        lens.check(1e-7).unwrap();
        for angular in [0.05,0.1,0.3] {
            let m = mesh::mesh(&lens,1.1*h,angular).unwrap();
            let open = crate::brep::open_sides(&m);
            assert!(open == 0,"{h:e} thick each way, at {angular}: {open} sides of {} triangles not used once each way",m.tris.len());
        }
    }
}

/// **Some of a solid's faces meshed are the whole mesh's of those faces**, triangle for triangle,
/// and nothing else is.
#[test]
fn faces_meshed_alone_are_the_whole_meshs() {
    let rod = build::prism(&build::disc([1.,2.,3.],[0.,0.,1.],5.),0.,12.).unwrap();
    let whole = mesh::mesh(&rod,1e-3,0.1).unwrap();
    for f in 0..rod.faces().len() {
        let one = mesh::mesh_faces(&rod,1e-3,0.1,&|k| k == f).unwrap();
        let of = |m: &mesh::Mesh| -> Vec<[[f64;3];3]> {
            m.tris.iter().zip(&m.of).filter(|x| *x.1 == f as u32).map(|x| x.0.map(|i| m.pts[i as usize])).collect()
        };
        assert!(!one.tris.is_empty() && of(&one).len() == one.tris.len());
        assert_eq!(of(&one),of(&whole));
    }
}

/// **A pattern's sector is sampled again where its mesh asks it, both its sides alike** (#904 A1):
/// a quarter of a frame whose top bulges between its straight sides, drawn by a net bent half across
/// itself, so a
/// straight side of the frame, one chord, runs bent across the net and the side of the triangulation
/// between its ends stands half a unit off it. A whole solid's edge is halved there; a sector's was
/// left as it was, since its two sides must be sampled alike, and the mesh was given with facets
/// facing down, over the frame's edge (a hypoid pinion of twelve teeth, one a tooth, refused). Asked
/// from the far side as from the near, the halves are both sides', and the mesh closes.
#[test]
fn a_sectors_sides_are_halved_together() {
    use cad_kernel::{build::{Profile,ProfileEdge},geom::{Frame,Surface},nurbs,pattern::pattern,topo::{Coedge,Editor,Face,FaceId,Pcurve}};
    let corners = [[1.,0.,0.],[3.,0.,0.],[0.,3.,0.],[0.,1.,0.]];
    let quarter = Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],
        loops:vec![(0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect()]};
    let flat = build::prism(&quarter,0.,1.).unwrap();
    let bend = |x: f64| -0.5*(0.5*std::f64::consts::PI*(x-2.)).cos();
    for along in [0,1] {
        // the net's points: straight across one way, bent the other, and bulging between the sides
        let at = |i: usize| -1.+0.05*i as f64;
        let points: Vec<[f64;3]> = (0..101).flat_map(|i| (0..101).map(move |j| (at(i),at(j)))).map(|(u,v)| {
            let (x,y) = if along == 0 { (u+bend(v),v) } else { (u,v+bend(u)) };
            [x,y,1.+0.2*x*y*(x+y-1.)*(3.-x-y)]
        }).collect();
        let net = nurbs::interpolate_net(&points,101,101,nurbs::Parametrization::Even).unwrap();
        let top = flat.faces().iter().position(|f| f.outward([1.,1.,1.]).is_some_and(|n| n[2] > 0.5)).unwrap();
        let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(net));
        let mut e = Editor::from_brep(flat.clone());
        let loops = flat.faces()[top].loops.iter().map(|l| l.iter().map(|c| {
            let edge = &flat[c.edge];
            let [a,b] = edge.t.map(|t| sheet.inverse(edge.point(t,flat.vertices())));
            Coedge {pcurve:Pcurve::Inverse {a,b},..c.clone()}
        }).collect()).collect();
        e.set_face(FaceId::new(top),Face {surface:sheet,reversed:false,loops,name:flat.faces()[top].name.clone()});
        e.measure_tolerances();
        let sector = e.finish();
        sector.check(1e-5).unwrap();
        let built = pattern(&sector,[0.;3],[0.,0.,1.],4,1e-5).unwrap();
        for m in [mesh::mesh(&sector,1e-2,0.3).unwrap(),built.mesh(1e-2,0.3).unwrap()] {
            assert_eq!((m.turned,crate::brep::open_sides(&m)),(0,0),"bent along {along}: {} triangles",m.tris.len());
        }
        // its top's facets, none lapping another, cover the frame seen from above
        let m = built.mesh(1e-2,0.3).unwrap();
        let up: f64 = m.tris.iter().map(|t| t.map(|v| m.pts[v as usize])).filter(|t| t.iter().all(|p| p[2] > 0.99))
            .map(|[a,b,c]| 0.5*((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])).abs()).sum();
        assert!((up-16.).abs() < 1e-6,"bent along {along}: the top's facets are {up} against 16");
    }
}

/// **A sheet folded over a hair at a corner is not refined into the fold** (#1846): the chart
/// `(u + v, −(u − v)²)` folds along `u = v`, and one corner of the face stands a few thousandths past it.
/// A facet about that corner is turned right over however small it is cut, and was cut again each
/// time, down to thousandths of the bar: far from the origin, single precision wrote its points as
/// one another, and the written mesh had sides two and three triangles ran along the same way (30 of
/// them here, of 420 triangles). No facet shorter than a tenth of the bar is cut for its turn alone.
#[test]
fn a_sheet_folded_over_at_a_corner_is_not_refined_into_the_fold() {
    use cad_kernel::{geom::{BSpline,Curve,Frame,Surface},nurbs::Net,topo::{Coedge,EdgeCurve,Editor,Face,Pcurve}};
    let from = [201.,107.,84.];
    for past in [0.002,0.005,0.01] {
        // the chart's poles (its polar form) over u and v in [-1, 1]
        let knots = vec![-1.,-1.,-1.,1.,1.,1.];
        let blossom = |i: usize| [[-1.,-1.],[-1.,1.],[1.,1.]][i];
        let poles = (0..3).map(|i| (0..3).map(|j| {
            let ([a,b],[c,d]) = (blossom(i),blossom(j));
            let (u,v) = (0.5*(a+b),0.5*(c+d));
            [from[0]+u+v,from[1]-(a*b-2.*u*v+c*d),from[2]]
        }).collect()).collect();
        let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),std::sync::Arc::new(Net::of(2,2,knots.clone(),knots,poles,None)));
        let corners = [[-past/2.,past/2.],[0.1,-0.9],[0.9,-0.9],[0.9,-0.1]];
        let mut e = Editor::new();
        let vs = corners.map(|c| e.vertex(sheet.point(c)));
        let edges: Vec<Coedge> = (0..4).map(|k| {
            let (a,z) = (corners[k],corners[(k+1)%4]);
            // the side's image, a parabola: its middle pole from its middle
            let [p,m,q] = [0.,0.5,1.].map(|x| sheet.point([a[0]+(z[0]-a[0])*x,a[1]+(z[1]-a[1])*x]));
            let mid = [0,1,2].map(|i| 2.*m[i]-0.5*(p[i]+q[i]));
            let c = Curve::BSpline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![p,mid,q]).unwrap()));
            Coedge {edge:e.edge(EdgeCurve::Curve(c),[0.,1.],[vs[k],vs[(k+1)%4]]),reversed:false,pcurve:Pcurve::Line {a,b:z}}
        }).collect();
        e.face(Face {surface:sheet,reversed:false,loops:vec![edges],name:Default::default()});
        let m = mesh::mesh(&e.finish(),0.03,0.1).unwrap();
        // no side, as single precision writes it, is run the same way by two triangles
        let written = |i: u32| m.pts[i as usize].map(|x| (x as f32).to_bits());
        let mut uses = std::collections::BTreeMap::new();
        for t in &m.tris {
            let t = t.map(written);
            if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] { continue }
            for k in 0..3 { *uses.entry((t[k],t[(k+1)%3])).or_insert(0) += 1; }
        }
        let shared = uses.values().filter(|&&n| n > 1).count();
        assert_eq!(shared,0,"{past} past the fold: {} triangles",m.tris.len());
    }
}
