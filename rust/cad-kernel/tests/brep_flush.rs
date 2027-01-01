//! **An end flush with a face is on it, and a sliver is said wherever it stands** (#836): a body's
//! Boolean moves an operand's planar face standing within `flush::FLUSH` of its tolerances of a
//! parallel plane of the solid onto that plane, exactly, where the face's walls run along its
//! normal (`flush::flushed`), so no strip is left between them; and what the B-rep holds thinner
//! than a bar — a face somewhere, an edge — is found by its boundary, not by where it stands
//! (`sliver::slivers`).
use cad_kernel::boolean::{combined,combined_written,Op};
use cad_kernel::build::{prism,revolve,Profile,ProfileEdge};
use cad_kernel::flush::{flushed,FLUSH};
use cad_kernel::sliver::{slivers,Thin};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};

const XY: V = [0.,0.,1.];

fn poly(pts: &[V]) -> Vec<ProfileEdge> {
    (0..pts.len()).map(|i| ProfileEdge::Line {a:pts[i],b:pts[(i+1)%pts.len()]}).collect()
}
fn block(lo: V,hi: V) -> Brep {
    let p = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&[[lo[0],lo[1],0.],[hi[0],lo[1],0.],[hi[0],hi[1],0.],[lo[0],hi[1],0.]])]};
    prism(&p,lo[2],hi[2]).unwrap()
}
fn rod(c: V,r: f64,z: [f64;2]) -> Brep {
    let arc = ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],XY,[1.,0.,0.]),r,span:None};
    prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![vec![arc]]},z[0],z[1]).unwrap()
}
fn close(a: f64,b: f64,within: f64) { assert!((a-b).abs() <= within,"{a} against {b}"); }

/// A 4 mm block with a slot 3 × 0.4 cut up into it from below to z = 2: its ceiling the plane an
/// end cut up across it may stand all but flush with.
fn slotted() -> Brep { combined(&block([0.,0.,0.],[4.,4.,4.]),&block([0.5,1.8,-1.],[3.5,2.2,2.]),Op::Cut,0.).unwrap() }

/// **An end within reach of a plane of the solid is moved onto it, exactly** (#836): a bore and a
/// pocket cut up across the slot to its ceiling give or take a few nanometres — inside a thousand
/// of the Boolean's tolerances, a part in a million of the solid's size — have their ends moved
/// onto the ceiling, their walls (a cylinder, planes) stretched or shortened to them, every corner
/// on it, and the operand still a closed boundary of the volume it now holds; the cut is
/// the cut of an end exactly on the ceiling. An end already on it, or farther than the reach, is
/// left.
#[test]
fn an_end_within_reach_of_a_face_is_moved_onto_it() {
    let solid = slotted();
    let tol = tolerance(solid.size());
    let reach = FLUSH*tol;
    let end = |k: usize,z: f64| if k == 0 { rod([2.,2.,0.],0.5,[-1.,z]) } else { block([1.5,0.5,-1.],[2.5,3.5,z]) };
    for k in 0..2 {
        let flush_end = end(k,2.);
        let want = combined(&solid,&flush_end,Op::Cut,0.).unwrap();
        assert!(flushed(&solid,&flush_end,tol).is_none(),"an end on the ceiling already stays");
        for off in [1e-8,-1e-8,0.5*reach,-0.5*reach] {
            let operand = &end(k,2.+off);
            let moved = flushed(&solid,operand,tol).unwrap_or_else(|| panic!("{k}: an end {off:e} off the ceiling is moved"));
            moved.check(1e-9).unwrap();
            // every corner that stood at the end stands on the ceiling
            for v in moved.vertices() { assert!(v.p[2] == -1. || (v.p[2]-2.).abs() <= 1e-15,"{k} {off:e}: {:?}",v.p); }
            close(volume(&moved),volume(&flush_end),1e-12);
            let cut = combined(&solid,&moved,Op::Cut,0.).unwrap();
            cut.check(1e-8).unwrap();
            assert_eq!((cut.faces().len(),cut.edges().len()),(want.faces().len(),want.edges().len()),"{k} {off:e}");
            close(volume(&cut),volume(&want),1e-12);
            // the body's Boolean of the operand as drawn reads it at its own tolerance
            let written = combined_written(&solid,None,operand,Op::Cut,0.).unwrap().0;
            assert_eq!(written.faces().len(),want.faces().len(),"{k} {off:e}");
            close(volume(&written),volume(&want),1e-12);
        }
        // drawn apart by more than the reach: as drawn
        assert!(flushed(&solid,&end(k,2.+2.*reach),tol).is_none());
        assert!(flushed(&solid,&end(k,2.+1e-3),tol).is_none());
    }
}

/// **An end whose walls lean stays where it is**: a cone's flat end within reach of the ceiling is
/// not moved — moving it would move the circle it meets the cone in along the cone, not along the
/// end's normal — and the sliver it leaves is the export's to say (`slivers`).
#[test]
fn an_end_whose_walls_lean_is_left_where_it_is() {
    let solid = slotted();
    let tol = tolerance(solid.size());
    let top = 2.+1e-8;
    let p = Profile {names:vec![],origin:[2.,2.,0.],normal:[0.,1.,0.],loops:vec![poly(&[[2.,2.,-1.],[2.4,2.,-1.],[2.6,2.,top],[2.,2.,top]])]};
    let cone = revolve(&p,[2.,2.,0.],XY,TAU).unwrap();
    assert!(flushed(&solid,&cone,tol).is_none());
}

/// **A sliver is found by the boundary, wherever it stands** (#836): a bore cut up across the slot
/// to 1 µm over its ceiling leaves its wall a band 1 µm tall where it crosses the slot — no edge of
/// it short, its rims far apart along its boundary — which a bar of 10 µm finds
/// and one of 0.5 µm does not, the same a kilometre out as at the origin. A plain block, a disc
/// 2 mm thick and a wedge with a 1° corner — thin near its tip, as every corner is — hold none;
/// the same disc 5 µm thick is a sliver all
/// round its rim.
#[test]
fn a_sliver_is_found_by_its_boundary_wherever_it_stands() {
    use cad_kernel::geom::Rigid;
    let stepped = combined(&slotted(),&rod([2.,2.,0.],0.5,[-1.,2.001]),Op::Cut,0.).unwrap();
    stepped.check(1e-8).unwrap();
    for at in [0.,1e6] {
        let b = stepped.moved(&Rigid {t:[at,0.,at],..Rigid::identity()});
        let found = slivers(&b,0.01);
        assert!(!found.is_empty());
        for s in &found {
            let Thin::Face(f) = s.thin else { panic!("{s:?}: the bore's wall is thin") };
            assert!(matches!(b.faces()[f].surface,cad_kernel::geom::Surface::Cylinder(..)),"{s:?}");
        }
        let s = &found[0];
        close(s.size,1e-3,1e-9);
        // on the wall, midway up the band, beside the slot's ceiling and the bore's end
        close(((s.at[0]-at-2.).powi(2)+(s.at[1]-2.).powi(2)).sqrt(),0.5,1e-9);
        close(s.at[2]-at,2.0005,1e-6);
        assert_eq!(s.beside.len(),2,"{s:?}");
        assert!(slivers(&b,5e-4).is_empty());
    }
    assert!(slivers(&block([0.;3],[4.,4.,4.]),0.01).is_empty());
    assert!(slivers(&rod([0.;3],5.,[0.,2.]),0.01).is_empty());
    let wedge = |h: f64| {
        let tip = 1f64.to_radians()/2.;
        let p = Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![poly(&[[0.,0.,0.],[10.,-10.*tip.tan(),0.],[10.,10.*tip.tan(),0.]])]};
        prism(&p,0.,h).unwrap()
    };
    assert!(slivers(&wedge(1.),0.01).is_empty(),"{:?}",slivers(&wedge(1.),0.01));
    let thin = slivers(&rod([0.;3],5.,[0.,0.005]),0.01);
    assert_eq!(thin.len(),1,"{thin:?}");
    assert!(matches!(thin[0].thin,Thin::Face(_)));
    close(thin[0].size,0.005,1e-9);
    // a whole turn's volume: the disc is no less a solid for being thin
    close(volume(&rod([0.;3],5.,[0.,0.005])),PI*25.*0.005,1e-12);
}

/// A 2 mm plate between two loops of a drawing, each one curve or several.
fn plate(outer: Vec<ProfileEdge>,hole: Vec<ProfileEdge>) -> Brep {
    prism(&Profile {names:vec![],origin:[0.;3],normal:XY,loops:vec![outer,hole]},0.,2.).unwrap()
}
fn round(c: V,r: f64) -> Vec<ProfileEdge> { vec![ProfileEdge::Arc {frame:Frame::new(c,XY,[1.,0.,0.]),r,span:None}] }

/// The two faces of `b` thinner than 10 µm, its ends, and each as thin as `across`; none to a bar a
/// hundredth under it, both to one a hundredth over.
fn thin_ends(b: &Brep,across: f64,why: &str) {
    for (bar,n) in [(0.01,2),(across*1.01,2),(across*0.99,0)] {
        let found = slivers(b,bar);
        assert_eq!(found.len(),n,"{why}, to {bar}: {found:?}");
        for s in &found {
            let Thin::Face(f) = s.thin else { panic!("{why}: {s:?}") };
            assert_eq!(b.faces()[f].surface.kind(),"plane","{why}: {s:?}");
            close(s.size,across,1e-8);
        }
    }
}

/// **A face is as thin at one place of a curve as at another** (#1885): a hole 5 µm from the rim is
/// 5 µm from it wherever round the rim it stands, whatever the rim's size, and is said so. Read off
/// sixteen chords a turn it was found where it stood at a chord's end and missed at 11.25°, half a
/// chord round.
#[test]
fn a_hole_near_the_rim_is_as_thin_at_any_angle() {
    for r in [10.,0.5,2000.] {
        let hole = 0.3*r;
        for turn in [0.,3.,11.25,33.75,45.,101.7,191.25,300.] {
            let (s,c) = f64::to_radians(turn).sin_cos();
            let d = r-hole-0.005;
            thin_ends(&plate(round([0.;3],r),round([d*c,d*s,0.],hole)),0.005,&format!("radius {r} at {turn}°"));
        }
    }
}

/// **A face wider than the bar is not thin for its curve's size** (#1885): a corner of a box 0.19 mm
/// inside a 10 mm disc's rim, at the middle of what was a chord, read 640 nm from it; and one of the
/// same drawing at a rim of 2 m.
#[test]
fn a_corner_clear_of_the_rim_is_not_thin() {
    let square = |x: f64,y: f64| poly(&[[-x,-y,0.],[x,-y,0.],[x,y,0.],[-x,y,0.]]);
    assert!(slivers(&plate(round([0.;3],10.),square(5.45,8.155)),0.01).is_empty());
    assert!(slivers(&plate(round([0.;3],2000.),square(1090.,1631.)),0.01).is_empty());
    // the corner itself 5 µm in, at the same angle
    let (s,c) = f64::to_radians(56.25).sin_cos();
    thin_ends(&plate(round([0.;3],10.),square(9.995*c,9.995*s)),0.005,"a corner by the rim");
}

/// **Whatever the curve** (#1885): a small round hole 5 µm in along the normal from a place of an
/// ellipse 40 by 24 and of a closed spline — half-way between two of the sixteenths of its turn or
/// span, at its flattest or its sharpest — is 5 µm from it, and one 60 µm in is not thin.
#[test]
fn a_hole_near_an_ellipse_or_a_spline_is_as_thin_as_it_is() {
    use cad_kernel::geom::Curve;
    let ellipse = Curve::Ellipse(Frame::new([0.;3],XY,[1.,0.,0.]),20.,12.);
    let poles: Vec<V> = (0..11).map(|k| {
        let (s,c) = (TAU*(k%8) as f64/8.).sin_cos();
        let r = if k%2 == 0 { 20. } else { 14. };
        [r*c,r*s,0.]
    }).collect();
    let spline = std::sync::Arc::new(cad_kernel::nurbs::BSpline::new(3,(-3..12).map(|k| k as f64).collect(),poles).unwrap());
    // (clamped, as a profile holds it: its span its whole domain)
    let pts: Vec<V> = (0..=64).map(|k| Curve::BSpline(spline.clone()).point(k as f64/8.)).collect();
    let at: Vec<f64> = (0..=64).map(|k| k as f64/64.).collect();
    let closed = std::sync::Arc::new(cad_kernel::nurbs::interpolate(&pts,&at,3).unwrap());
    for (curve,edge,turn) in [(ellipse.clone(),ProfileEdge::Exact(ellipse),TAU),(Curve::BSpline(closed.clone()),ProfileEdge::Spline(closed),1.)] {
        for k in [0.5,1.,2.25,4.5,7.31,12.5] {
            let t = turn*k/16.;
            let (p,d) = curve.d1(t);
            let l = (d[0]*d[0]+d[1]*d[1]).sqrt();
            for (gap,thin) in [(0.005,true),(0.06,false)] {
                let hole = round([p[0]-d[1]/l*(0.5+gap),p[1]+d[0]/l*(0.5+gap),0.],0.5);
                let b = plate(vec![edge.clone()],hole);
                let why = format!("{} at {k} sixteenths, {gap}",curve.kind());
                if thin { thin_ends(&b,gap,&why) } else { assert!(slivers(&b,0.01).is_empty(),"{why}: {:?}",slivers(&b,0.01)) }
            }
        }
    }
}

/// **An edge is as long as its curve** (#1885): a pin 10.02 µm round, its sixteen chords 9.96 µm,
/// holds no edge shorter than 10 µm; one 9.98 µm round holds two, each said that long.
#[test]
fn an_edge_is_as_long_as_its_curve() {
    let pin = |round: f64| rod([0.;3],round/TAU,[0.,2.]);
    assert!(slivers(&pin(0.01002),0.01).is_empty(),"{:?}",slivers(&pin(0.01002),0.01));
    let found = slivers(&pin(0.00998),0.01);
    assert_eq!(found.len(),2,"{found:?}");
    for s in found { assert!(matches!(s.thin,Thin::Edge(_))); close(s.size,0.00998,1e-12); }
}
