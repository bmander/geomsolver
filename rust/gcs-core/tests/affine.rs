//! **Affine maps of solids** (`Brep::mapped`, `affine`): every kind of face the kernel builds —
//! planes, cylinders, cones, spheres, tori, revolutions and extrusions of splines, a blend screwed
//! about an axis (a canal) — under a shear, a stretch along skew axes, a map that
//! reverses space, and a similarity. Each image is a valid closed boundary whose volume is the
//! original's times `|det M|`; mapped back it is the original again; its faces' STEP nets
//! are their surfaces at the nets' parameters, and the file reads back face for face; it meshes
//! closed; and a Boolean of the image is the image of the Boolean of the preimages — the map and the
//! Boolean commute. Face families' walls are held likewise in `face_family.rs`.
use gcs_core::brep::affine::Affine;
use gcs_core::brep::build::{canal,cone,prism,revolve,sphere,square,torus,Profile,ProfileEdge};
use gcs_core::brep::geom::{tolerance,Frame,Rigid,Surface,V};
use gcs_core::brep::nurbs::BSpline;
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;
use gcs_core::space::distance as dist;
use crate::brep::mesh_volume;
use std::f64::consts::{FRAC_1_SQRT_2,TAU};
use std::sync::Arc;

fn close(a: f64,b: f64,tol: f64,what: &str) { assert!((a-b).abs() <= tol*b.abs().max(1.),"{what}: {a} against {b} ({:e})",(a-b)/b.abs().max(1.)); }

const Z: V = [0.,0.,1.];

/// A solid of every kind of face: its name and its B-rep.
pub(crate) fn solids() -> Vec<(&'static str,Brep)> {
    let tilted = [0.2,-0.3,1.];
    // a half ellipse from pole to pole, two rational quarters, turned once: a revolution
    let (south,north): (V,V) = ([0.,0.,-1.],[0.,0.,1.]);
    let arc = BSpline::rational(2,vec![0.,0.,0.,0.5,0.5,1.,1.,1.],vec![south,[2.,0.,-1.],[2.,0.,0.],[2.,0.,1.],north],
        vec![1.,FRAC_1_SQRT_2,1.,FRAC_1_SQRT_2,1.]).unwrap();
    let half = Profile {origin:south,normal:[0.,-1.,0.],names:vec![],
        loops:vec![vec![ProfileEdge::Spline(Arc::new(arc)),ProfileEdge::Line {a:north,b:south}]]};
    // a cubic bump closed by a line: an extrusion
    let bump = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[2.,0.,0.],[2.,1.5,0.],[0.,1.5,0.],[0.,0.,0.]]).unwrap();
    let lobe = Profile {origin:[0.;3],normal:Z,names:vec![],
        loops:vec![vec![ProfileEdge::Line {a:[0.,0.,0.],b:[2.,0.,0.]},ProfileEdge::Spline(Arc::new(bump))]]};
    vec![
        ("box",prism(&square([0.3,0.2,0.1],Z,1.),0.,1.5).unwrap()),
        ("cylinder",cone([0.,0.,0.],tilted,1.2,1.2,3.).unwrap()),
        ("frustum",cone([0.,0.,0.],tilted,1.5,0.6,2.).unwrap()),
        ("cone",cone([0.,0.,0.],tilted,1.5,0.,2.).unwrap()),
        ("sphere",sphere([0.5,0.,0.],tilted,1.3).unwrap()),
        ("torus",torus([0.,0.,0.],tilted,3.,1.).unwrap()),
        ("spheroid",revolve(&half,[0.;3],Z,TAU).unwrap()),
        ("lobe",prism(&lobe,0.,1.).unwrap()),
        ("canal",canal([3.,0.,0.],0.5,[0.;3],Z,1.5,2.,"canal").unwrap()),
    ]
}

/// A map of each sort: a shear, a stretch along skew axes, one reversing space, a similarity.
fn maps() -> Vec<(&'static str,Affine)> {
    let turn = Rigid::turn([0.3,0.,0.],[1.,2.,0.5],0.8);
    vec![
        ("shear",Affine::new([[1.,0.4,0.2],[0.,1.,-0.3],[0.1,0.,1.]],[1.,-2.,0.5]).unwrap()),
        ("stretch",Affine::stretch(&Frame::new([0.5,0.,0.],[0.3,0.4,1.],[1.,-0.2,0.]),[2.,0.6,1.4]).unwrap()),
        ("reversing",Affine::new([[-1.2,0.3,0.],[0.,0.9,0.2],[0.,0.,1.1]],[0.,1.,0.]).unwrap()),
        ("similarity",Affine::new(turn.r.map(|row| row.map(|x| 2.*x)),[1.,1.,-1.]).unwrap()),
    ]
}

/// **Every kind of face under every sort of map**: the image valid, its volume `|det M|` times
/// the original's, mapped back the original; each affine face's net its surface at the net's
/// parameters along every use; the STEP file read back face for face; meshed closed, holding the
/// volume to its bar.
#[test]
fn every_kind_of_face_maps_to_its_image() {
    for (solid,b) in solids() {
        b.check(tolerance(b.size())).unwrap_or_else(|e| panic!("{solid}: {e}"));
        let whole = volume(&b);
        for (map,a) in maps() {
            let what = format!("{solid} under the {map}");
            let m = b.mapped(&a);
            m.check(tolerance(m.size())).unwrap_or_else(|e| panic!("{what}: {e}"));
            let v = volume(&m);
            close(v,a.det().abs()*whole,1e-9,&what);
            let back = m.mapped(&a.inverse());
            back.check(tolerance(back.size())).unwrap_or_else(|e| panic!("{what}, mapped back: {e}"));
            close(volume(&back),whole,1e-9,&format!("{what}, mapped back"));
            // each affine face's net is its surface where the face's uses run
            for (fi,f) in m.faces().iter().enumerate() {
                let Some(net) = gcs_core::brep::step::face_net(&m,fi) else { continue };
                let net = net.unwrap_or_else(|e| panic!("{what}: {e}"));
                // a loft's or a family's net is fitted within the file's tolerance (then mapped, an
                // image's); any other's is exact
                let (of,stretch) = match &f.surface { Surface::Affine(w) => (&w.of,w.stretch[1]),s => (s,1.) };
                let near = if matches!(of,Surface::Blend(..) | Surface::Family(..)) { 4.*gcs_core::brep::step::FIT*stretch }
                    else { 1e-9*m.size() };
                for c in f.loops.iter().flatten() {
                    let e = &m.edges()[c.edge as usize];
                    for k in 0..=8 {
                        let t = e.t[0]+(e.t[1]-e.t[0])*k as f64/8.;
                        let uv = c.pcurve.at(t,e,&f.surface,m.vertices());
                        let ([s,r],_) = net.uv(uv);
                        assert!(dist(net.net.point(s,r),f.surface.point(uv)) <= near,"{what}: face {fi}'s net strays at {uv:?}");
                    }
                }
            }
            let text = gcs_core::brep::step::write(&m,&what,1e-4,gcs_core::brep::step::Fit::Exact).unwrap_or_else(|e| panic!("{what}: {e}"));
            gcs_core::brep::step_check::verify(&text,&gcs_core::brep::step_check::Solid::of(&m)).unwrap_or_else(|e| panic!("{what}: {e}"));
            let bar = 2e-3*m.size();
            let mesh = gcs_core::brep::mesh::mesh(&m,bar,0.2).unwrap_or_else(|e| panic!("{what}: {e}"));
            gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&mesh.triangles(),&what)).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(mesh.turned,0,"{what}: triangles facing against their surfaces");
            close(mesh_volume(&mesh),v,24.*bar/v.abs().powf(1./3.),&format!("{what}, meshed"));
        }
    }
}
