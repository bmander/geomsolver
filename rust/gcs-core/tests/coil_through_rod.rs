//! **A section carried by a screw or a slide, searched for meetings no edge crosses** (brep-bench's
//! `sweep/coil-united-with-a-leaning-rod`, from brep-conformance's helical sweeps: refused with "a
//! blend has a hole in no piece", and with that read right, built wrong — the rod's wall met the
//! coil's tube only where the meeting crossed the tube's seam). A meeting that crosses no edge of
//! either face is found by `ssi::unseen`, which halves one surface's parameters and reads each
//! cell against the other's signed distance; it walked only analytic surfaces, so a coil's tube
//! passing through a rod, met in loops that cross neither the tube's seam nor its ends, was met
//! in none of them. A section carried by a screw or a slide has its derivatives bounded in closed
//! form (`ssi::derivative_bounds`, `blend_bounds`: the section's rates turned, and the turn's
//! rate at most its angle times the length it turns), so it is walked against an analytic
//! surface's distance. The bounds are held to the sheets' own derivatives at many points, the
//! search to finding the loops the trace from the seam misses, and the coil and rod to every
//! Boolean either way round agreeing with each other and with what OCCT and springrep, built
//! independently, agree on.
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{carried,disc,prism,screwed,Profile,ProfileEdge};
use gcs_core::brep::geom::{Carry,Frame,Surface,V};
use gcs_core::brep::nurbs::BSpline;
use gcs_core::brep::props::{area,volume};
use gcs_core::brep::ssi::{derivative_bounds,unseen};
use gcs_core::brep::topo::Brep;
use std::f64::consts::TAU;
use std::sync::Arc;

fn norm(v: V) -> f64 { (v[0]*v[0]+v[1]*v[1]+v[2]*v[2]).sqrt() }
fn unit(v: V) -> V { let n = norm(v); [v[0]/n,v[1]/n,v[2]/n] }
fn sub(a: V,b: V) -> V { [a[0]-b[0],a[1]-b[1],a[2]-b[2]] }
fn scale(a: V,s: f64) -> V { [a[0]*s,a[1]*s,a[2]*s] }

/// How far `p` stands off `s`: from its foot there.
fn off(s: &Surface,p: V) -> f64 { norm(sub(s.point(s.inverse(p)),p)) }

/// brep-bench's coil: the disc of radius 0.5 about `(7, 0, 0.75)` in the plane `y = 0`, screwed
/// two turns right-handed about the z axis, rising 2.5 a turn.
fn coil() -> Brep { screwed(&disc([7.,0.,0.75],[0.,1.,0.],0.5),[0.;3],[0.,0.,1.],2.*TAU,5.).unwrap() }

/// brep-bench's rod: radius 2, from `(2.5, −6.5, 0.5)` 15 along `(−1, 2.5, 1)`, leaning across the
/// coil and through its turns.
fn rod() -> Brep { prism(&disc([2.5,-6.5,0.5],unit([-1.,2.5,1.]),2.),0.,15.).unwrap() }

/// The carried sheets of a solid: its faces' `Blend`s.
fn sheets(b: &Brep) -> Vec<Surface> { b.faces.iter().map(|f| f.surface.clone()).filter(|s| matches!(s,Surface::Blend(..))).collect() }

/// `derivative_bounds` over the strip `[v0, v1]` holds `S_u`, `S_v` (from `d1`) and the second
/// derivatives (central differences of `d1`, to their own rounding) at a grid of points of it.
fn bounds_hold(s: &Surface,[v0,v1]: [f64;2],what: &str) {
    let [mu,mv,muu,muv,mvv] = derivative_bounds(s,[v0,v1]).unwrap_or_else(|| panic!("{what}: no bounds"));
    let h = 1e-5;
    let rate = |uv: [f64;2],k: usize| { let (_,su,sv) = s.d1(uv); [su,sv][k] };
    let second = |uv: [f64;2],k: usize,along: usize| {
        let (mut a,mut z) = (uv,uv);
        a[along] -= h;
        z[along] += h;
        scale(sub(rate(z,k),rate(a,k)),0.5/h)
    };
    let slack = |bound: f64| bound*(1.+1e-6)+1e-6;
    for i in 0..=24 {
        for j in 0..=12 {
            let uv = [i as f64/24.,v0+(v1-v0)*j as f64/12.];
            let (_,su,sv) = s.d1(uv);
            assert!(norm(su) <= slack(mu),"{what}: |S_u| {} past {mu} at {uv:?}",norm(su));
            assert!(norm(sv) <= slack(mv),"{what}: |S_v| {} past {mv} at {uv:?}",norm(sv));
            // (second derivatives read inside the strip, where the differences stay on it)
            if j == 0 || j == 12 { continue }
            let (suu,suv,svv) = (second(uv,0,0),second(uv,0,1),second(uv,1,1));
            assert!(norm(suu) <= slack(muu),"{what}: |S_uu| {} past {muu} at {uv:?}",norm(suu));
            assert!(norm(suv) <= slack(muv),"{what}: |S_uv| {} past {muv} at {uv:?}",norm(suv));
            assert!(norm(svv) <= slack(mvv),"{what}: |S_vv| {} past {mvv} at {uv:?}",norm(svv));
        }
    }
}

/// The bounds of a coil's tube, of a section of lines, an arc and a spline slid aslant, and of the
/// same section screwed: over the whole sheet and over strips of it.
#[test]
fn a_carried_sections_derivatives_keep_within_their_bounds() {
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[4.,3.,0.],[3.,4.5,0.],[1.,4.,0.],[0.,3.,0.]]).unwrap();
    let section = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![
        line([0.,0.,0.],[4.,0.,0.]),
        ProfileEdge::Arc {frame:Frame::new([4.,1.5,0.],[0.,0.,1.],[1.,0.,0.]),r:1.5,span:Some([-TAU/4.,TAU/4.])},
        ProfileEdge::Spline(Arc::new(spline)),line([0.,3.,0.],[0.,0.,0.])]]};
    let solids = [
        ("the coil",coil()),
        ("the section slid aslant",carried(&section,Carry::Line {delta:[1.5,-2.,6.]}).unwrap()),
        ("the section screwed",carried(&section,Carry::Screw {center:[-2.,0.,0.],axis:[0.,0.,1.],angle:1.3,advance:4.}).unwrap()),
    ];
    for (what,solid) in &solids {
        let sheets = sheets(solid);
        assert!(!sheets.is_empty(),"{what}: no carried sheet");
        for s in &sheets {
            for strip in [[0.,1.],[0.,0.25],[0.4,0.45],[0.9,1.]] { bounds_hold(s,strip,what) }
        }
    }
}

/// The coil's tube and the rod's wall meet in loops the trace from the tube's seam does not reach:
/// the search over the tube finds a point of the meeting, on both, where none is known; and once
/// every loop is known, finds none.
#[test]
fn the_search_walks_a_coils_tube() {
    let (c,r) = (coil(),rod());
    let tube = sheets(&c).into_iter().next().unwrap();
    let wall = r.faces.iter().map(|f| f.surface.clone()).find(|s| matches!(s,Surface::Cylinder(..))).unwrap();
    let (lo,hi) = ([-10.;3],[10.;3]);
    let tol = 1e-9;
    let mut known = Vec::new();
    while let Some(p) = unseen(&tube,[[0.,1.],[0.,1.]],&wall,&known,lo,hi,tol).unwrap() {
        assert!(off(&tube,p) <= 1e-7 && off(&wall,p) <= 1e-7,"{p:?} off the surfaces");
        let more = gcs_core::brep::ssi::trace(&tube,&wall,&[p],lo,hi,tol).unwrap();
        assert!(!more.is_empty(),"nothing traced from {p:?}");
        known.extend(more);
        assert!(known.len() <= 8,"more loops than the rod and the tube meet in");
    }
    // the rod passes two turns of the tube, in and out of each
    assert!(known.len() >= 2,"{} loops",known.len());
}

/// brep-bench's case and every Boolean of the coil and the rod either way round: valid, the union
/// and the common part adding up to the two, the cut and the common part to the first; the union
/// within 1e-8 of OCCT's and springrep's (which agree to 1.7e-10 in volume and 2.6e-11 in area).
#[test]
fn a_coil_united_with_a_leaning_rod() {
    let (a,b) = (coil(),rod());
    let (va,vb) = (volume(&a),volume(&b));
    let run = |x: &Brep,y: &Brep,op: Op| {
        let out = combined(x,y,op,0.).unwrap_or_else(|m| panic!("{op:?}: {m}"));
        out.check(1e-8).unwrap_or_else(|m| panic!("{op:?}: {m}"));
        out
    };
    let union = run(&a,&b,Op::Union);
    let v = volume(&union);
    assert!((v-255.25976710721136).abs() <= 1e-8*v,"{v}");
    let s: f64 = union.faces.iter().map(|f| area(&union,f)).sum();
    assert!((s-477.0248206533736).abs() <= 1e-8*s,"{s}");
    let common = volume(&run(&a,&b,Op::Common));
    assert!((v+common-va-vb).abs() <= 1e-9*v,"union {v} and common {common} against {}",va+vb);
    for (x,y,vx) in [(&a,&b,va),(&b,&a,vb)] {
        let cut = volume(&run(x,y,Op::Cut));
        assert!((cut+common-vx).abs() <= 1e-9*vx,"cut {cut} and common {common} against {vx}");
        assert!((volume(&run(x,y,Op::Union))-v).abs() <= 1e-9*v);
        assert!((volume(&run(x,y,Op::Common))-common).abs() <= 1e-9*v);
    }
}
