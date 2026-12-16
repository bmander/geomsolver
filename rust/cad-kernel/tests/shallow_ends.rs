//! **A run ending at a shallow crease, and a spline swept along a line run on past its ends** (#1154
//! item 3): a slab's front wall is a spline swept along `z`, and past its end a plane wall goes on
//! out of its line by a few degrees; the top rims of both are rounded, each cut off where the other
//! wall meets it. Written with a straight spline, each round takes off what the same slab with a
//! plane front takes; the swept spline runs on past its curve's ends along its tangents, as its
//! signed distance always read it; and one run on so is the surface it was.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline,Curve,Frame,Surface,V};
use cad_kernel::props::volume;
use std::sync::Arc;

const L: f64 = 60.;

/// The slab under `z = 5`: its front from `(0, 0)` to `(L, 0)` — a line, or a cubic along it with
/// its poles `bow` off at a third of the way (0: the line, written as a spline) — then a plane wall
/// turning `bend` degrees in from the front's line, `L` long, and back square to `x = 0`.
fn slab(bend: f64,front: Option<f64>) -> cad_kernel::topo::Brep {
    let a = bend.to_radians();
    let e = [L+L*a.cos(),L*a.sin(),0.];
    let front = match front {
        None => ProfileEdge::Line {a:[0.,0.,0.],b:[L,0.,0.]},
        Some(bow) => ProfileEdge::Spline(Arc::new(BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],
            vec![[0.,0.,0.],[L/3.,bow,0.],[2.*L/3.,0.,0.],[L,0.,0.]]).unwrap())),
    };
    let back = [e[0],e[1]+8.,0.];
    let edges = vec![front,ProfileEdge::Line {a:[L,0.,0.],b:e},ProfileEdge::Line {a:e,b:back},
        ProfileEdge::Line {a:back,b:[0.,8.,0.]},ProfileEdge::Line {a:[0.,8.,0.],b:[0.,0.,0.]}];
    let mut b = prism(&Profile {origin:[0.,0.,0.],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,5.).unwrap();
    // (each face its own name: faces of one name are read as pieces of one face)
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// What rounding the rim through `at` to radius 1 takes off the slab.
fn taken(b: &cad_kernel::topo::Brep,at: V) -> f64 {
    let round = cad_kernel::fillet::roll(b,at,1.,tolerance(b.size())).unwrap();
    let rounded = combined(b,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    volume(b)-volume(&rounded)
}

/// **A rim ending where a wall goes on out of its line by a few degrees**: the ball rolls on past
/// the vertex until its section is past the wall's plane — some twenty radii at three degrees —
/// over the swept spline run on along its tangent, and takes off what the plane front's round
/// does; and the plane wall's rim, ending on the spline, likewise.
#[test]
fn a_rim_ending_at_a_shallow_crease_rounds_as_its_plane_does() {
    for bend in [90.,10.,3.] {
        let (plane,spline) = (slab(bend,None),slab(bend,Some(0.)));
        let a = bend.to_radians();
        for at in [[L/2.,0.,5.],[L+L/2.*a.cos(),L/2.*a.sin(),5.]] {
            let (exact,swept) = (taken(&plane,at),taken(&spline,at));
            assert!((exact-swept).abs() <= 1e-7*exact,"bent {bend}° at {at:?}: {swept} taken off, the plane's {exact}");
        }
    }
}

/// **A rim on a curved spline wall ending at a shallow crease** is rounded, the ball carried on
/// past the vertex along the wall's tangent there: it takes off what the straight wall's round
/// does and the corner's section, `(1 − π/4) r²`, along the length the bow adds to the rim — to
/// the little the rim's turning moves the section's middle (Pappus).
#[test]
fn a_curved_rim_ending_at_a_shallow_crease_is_rounded() {
    let corner = 1.-std::f64::consts::PI/4.;
    let curve = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[0.,0.,0.],[L/3.,-1.,0.],[2.*L/3.,0.,0.],[L,0.,0.]]).unwrap();
    let length: f64 = (0..4096).map(|k| cad_kernel::util::space::distance(curve.point(k as f64/4096.),curve.point((k+1) as f64/4096.))).sum();
    for bend in [10.,3.] {
        let (straight,bowed) = (taken(&slab(bend,Some(0.)),[L/2.,0.,5.]),taken(&slab(bend,Some(-1.)),[L/2.,0.,5.]));
        let added = bowed-straight;
        assert!((added-corner*(length-L)).abs() <= 1e-5,"bent {bend}°: {added} more taken off, the length adding {}",corner*(length-L));
    }
}

/// **An extrusion of a spline runs on past its curve's ends along its tangents**: its point there,
/// its parameters read back, and its signed distance agree, and its offset sheet stands its
/// distance off there too.
#[test]
fn a_swept_spline_runs_on_along_its_tangents() {
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[-3.,0.5,0.],[-1.5,1.,0.],[0.,0.6,0.],[1.5,0.,0.],[3.,0.5,0.]]).unwrap();
    let frame = Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]);
    let swept = Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(spline.clone()))));
    let tangent = |t: f64| { let e = if t < 0. { 0. } else { 1. }; let (x,d) = spline.d1(e); [x[0]+d[0]*(t-e),x[1]+d[1]*(t-e)] };
    for t in [-0.4,-0.1,1.05,1.3] {
        let [x,y] = tangent(t);
        let p = swept.point([t,2.]);
        assert!(cad_kernel::util::space::distance(p,[x,y,2.]) <= 1e-12,"at {t}: {p:?}");
        let uv = swept.inverse(p);
        assert!((uv[0]-t).abs() <= 1e-9 && (uv[1]-2.).abs() <= 1e-9,"at {t}: {uv:?}");
        // a point off it, square to the tangent: its signed distance and the offset's
        let (_,d) = spline.d1(if t < 0. { 0. } else { 1. });
        let n = cad_kernel::util::space::unit([d[1],-d[0],0.]);
        let q = cad_kernel::util::space::add(p,cad_kernel::util::space::scale(n,0.3));
        assert!((swept.implicit(q).abs()-0.3).abs() <= 1e-9,"at {t}: {}",swept.implicit(q));
        let off = swept.parallel(0.3*swept.implicit(q).signum(),1e-9).and_then(|o| o.surface()).unwrap();
        assert!(off.implicit(q).abs() <= 1e-9,"at {t}: the offset {}",off.implicit(q));
    }
}

/// **A spline run on past its ends is the curve it was**: swept along one line, the two are one
/// surface (a face's strip carried on past its edge is the face's surface), and a spline that is
/// not the same over the domain they share is not.
#[test]
fn a_spline_run_on_is_the_same_surface() {
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[-3.,0.5,0.],[-1.5,1.,0.],[0.,0.6,0.],[1.5,0.,0.],[3.,0.5,0.]]).unwrap();
    let on = spline.run_on(4.);
    assert_eq!(on.domain()[1]-on.domain()[0] > 1.,true);
    for t in [0.,0.2,0.5,0.9,1.] {
        assert!(cad_kernel::util::space::distance(on.point(t),spline.point(t)) <= 1e-12,"at {t}");
    }
    let frame = Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]);
    let swept = |b: BSpline| Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(b))));
    assert!(cad_kernel::ssi::same(&swept(spline.clone()),&swept(on.clone()),1e-9));
    assert!(cad_kernel::ssi::same(&swept(on),&swept(spline.clone()),1e-9));
    let mut bent = spline.clone();
    bent.poles[2][1] += 0.01;
    assert!(!cad_kernel::ssi::same(&swept(bent.run_on(4.)),&swept(spline),1e-9));
}
