//! **A helical rack's tooth hobbing a gear is built by the general road** (`brep::swept::general`):
//! a straight tooth leaned about its radial line, carried along the rack while the blank turns
//! under it, its candidates the strips of its sharp edges and the walls of its flanks, trimmed by
//! membership within the blank's reach and cut from it. The tooth is no thread, so no generating
//! road takes it.
//!
//! The oracle is the tooth's transverse section unleaned: a slice of the blank across its axis is
//! cut by the slice of the leaned tooth, which is the transverse section moved along the rack by
//! the lean — the same gap, turned by the roll that moves it — so where the roll carries every
//! slice through the whole of its mesh the leaned tooth takes the volume the straight one does, and
//! the straight one is built by the planar road in a fraction of a second. Under fourteen teeth the
//! flank's wall folds back through itself (its undercut), its fold a cuspidal edge a few thousandths
//! from the crease the tip's strip cuts it along.
use cad_kernel::build::{Profile,ProfileEdge};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::{add,cross,norm,scale,unit};

type V = [f64;3];
use std::f64::consts::{PI,TAU};

/// The polygon through `p`, its normal by its turning.
fn polygon(p: &[[f64;3]]) -> Profile {
    let n = p.len();
    let normal = (0..n).fold([0.;3],|s,k| add(s,cross(p[k],p[(k+1)%n])));
    let edges = (0..n).map(|k| ProfileEdge::Line {a:p[k],b:p[(k+1)%n]}).collect();
    Profile {origin:p[0],normal:unit(normal),loops:vec![edges],names:Vec::new()}
}

/// A gear of `z` teeth of module one, its blank six wide along `y`, and the rack's tooth leaned
/// `lean` degrees about the radial line through `(0, 3, 0)` (none: the transverse section, the
/// oracle's), its section widened by the lean so the transverse one is the same for any lean; the
/// rack runs along `z` at the pitch radius's speed as the blank turns about `y`.
fn rack(z: f64,lean: Option<f64>) -> (Brep,Brep,Trajectory) {
    let blank = cad_kernel::build::prism(&cad_kernel::build::disc([0.;3],[0.,1.,0.],z+2.),0.,6.).unwrap();
    let c = lean.unwrap_or(15.).to_radians().cos();
    let (tip,root) = (0.842856/(c*c),3.026666/(c*c));
    let leaned = |p: [f64;3]| match lean {
        None => p,
        Some(b) => {
            let (s,c) = b.to_radians().sin_cos();
            [p[0],3.+(p[1]-3.)*c-p[2]*s,(p[1]-3.)*s+p[2]*c]
        }
    };
    // (the section in the normal plane, `c` narrower than the transverse one)
    let w = if lean.is_some() { c } else { 1. };
    let corners = [[z-2.,-4.,-tip*w],[z-2.,-4.,tip*w],[z+4.,-4.,root*w],[z+4.,-4.,-root*w]];
    let tooth = cad_kernel::build::prism(&polygon(&corners.map(leaned)),0.,14.).unwrap();
    let along = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:-TAU*z});
    let turn = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:1.,advance:0.});
    (blank,tooth,Trajectory::Relative {source:Box::new(along),observer:Box::new(turn)})
}

/// The roll: sixty degrees either way, every slice through the whole of its mesh.
const ROLL: [f64;2] = [-PI/3.,PI/3.];

/// The gear the tooth cuts.
fn cut(z: f64,lean: Option<f64>) -> Brep {
    let (blank,tooth,path) = rack(z,lean);
    let tol = cad_kernel::geom::tolerance(blank.size());
    let built = cad_kernel::sweeps::cut_from(&blank,&tooth,&path,ROLL,0.01,tol).unwrap_or_else(|u| panic!("{z} teeth: {u:?}"));
    built.check(tol).unwrap();
    built
}

/// The leaned tooth's gear takes the straight one's volume, to a ten-billionth of it.
fn agrees(z: f64) {
    let (leaned,straight) = (cad_kernel::props::volume(&cut(z,Some(15.))),cad_kernel::props::volume(&cut(z,None)));
    assert!((leaned-straight).abs() <= 1e-10*straight,"{z} teeth: {leaned} against {straight}");
}

/// **Twenty teeth**: no undercut, each flank's wall a single sheet over the blank.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 10 s: a helical rack hobbing twenty teeth")]
fn a_helical_rack_hobbing_twenty_teeth_takes_its_transverse_sections_volume() { agrees(20.) }

/// **Fourteen teeth**: the flank's wall folds back past its rail within the blank, its fold a few
/// thousandths from the tip's crease; a plane's section of the wall is a closed form there
/// (`ssi::wall_plane`), and each face's normal is read on its own stretch of the wall
/// (`Located::outward`), where a foot on the whole wall settled on the layer folded back across it.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 16 s: a helical rack hobbing fourteen teeth")]
fn a_helical_rack_hobbing_fourteen_teeth_takes_its_transverse_sections_volume() { agrees(14.) }

/// **Eight teeth**: the undercut deep, the fold well inside the blank.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 10 s: a helical rack hobbing eight teeth")]
fn a_helical_rack_hobbing_eight_teeth_takes_its_transverse_sections_volume() { agrees(8.) }

/// **A plane meets a flank's wall in closed form, from rail to rail through its fold** (`ssi`'s
/// plane and line-run wall, the fast gate): every wall the fourteen-tooth rack's tooth bears is met
/// by planes across the blank — its faces, and the reach's end a twentieth past it, which crosses
/// the flank's wall where it folds — each curve given running over the wall's own parameter `s`,
/// its point there on the plane and on the wall's chord between its rails at `s`, each end of it on
/// a rail or at the wall's end. (Read so, nothing is asked of the wall's inverse, whose foot beside
/// a fold may fall on the layer folded back.) Marched, the meeting turned ever faster toward the
/// cusp the plane's section has on the fold and stopped 1.3e-3 short of the rail, the reach's end
/// left open in the trim.
#[test]
fn a_plane_meets_a_flanks_wall_from_rail_to_rail_through_its_fold() {
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::ssi::Ssi;
    use cad_kernel::util::space::{distance,dot,sub};
    let (blank,tooth,path) = rack(14.,Some(15.));
    let tol = cad_kernel::geom::tolerance(blank.size());
    // (the walls the build reads: those between the ends of the reach it trims within, the blank's
    // width and a twentieth past it either way — the tooth's ends, past them, bear none)
    let pose = path.pose(ROLL[0]).unwrap();
    let level = cad_kernel::swept::general::Within::Level {o:[0.;3],z:[0.,1.,0.],span:[-0.05072,6.05072],
        at:cad_kernel::geom::Rigid {r:pose.r,t:pose.p}};
    let (candidates,_,culled) = cad_kernel::swept::general::candidates_within(&tooth,&path,ROLL,tol,Some(level)).unwrap();
    assert!(culled,"the tooth's ends read as part of the contact");
    let (mut walls,mut curves) = (0,0);
    for f in candidates.iter().flat_map(|c| c.faces().iter()) {
        let Some(w) = f.surface.defined_shared::<cad_kernel::family::Sheet>() else { continue };
        let (a_rail,b_rail) = (cad_kernel::family::Rail::curve(w.clone(),0.),cad_kernel::family::Rail::curve(w.clone(),1.));
        let [s0,s1] = w.span();
        walls += 1;
        for h in [-0.05072,0.,3.,6.] {
            let plane = Surface::Plane(Frame::new([0.,h,0.],[0.,1.,0.],[1.,0.,0.]));
            let Ssi::Curves(met) = cad_kernel::ssi::intersect(&plane,&f.surface,tol) else { panic!("a wall met by tracing") };
            for c in &met {
                curves += 1;
                let Curve::BSpline(spline) = c else { panic!("a {} met",c.kind()) };
                let [a,b] = spline.domain();
                // (the point at `s` on the chord there: its foot on the chord's line within it)
                let on_chord = |s: f64| -> (f64,f64,V) {
                    let (p,pa,pb) = (c.point(s),a_rail.point(s),b_rail.point(s));
                    let ab = sub(pb,pa);
                    let u = dot(sub(p,pa),ab)/dot(ab,ab);
                    (distance(p,add(pa,scale(ab,u.clamp(0.,1.)))),u,p)
                };
                for k in 0..=64 {
                    let (off,_,p) = on_chord(a+(b-a)*k as f64/64.);
                    assert!((p[1]-h).abs() <= tol && off <= tol,"{off:e} off the wall's chord or off the plane at {h}, at {p:?}");
                }
                for s in [a,b] {
                    let (_,u,p) = on_chord(s);
                    assert!(u.abs().min((u-1.).abs())*norm(sub(b_rail.point(s),a_rail.point(s))) <= tol
                        || (s-s0).abs().min((s-s1).abs()) <= 1e-9,"an end at u {u}, s {s} within the wall, at {p:?}");
                }
            }
        }
    }
    assert!(walls > 0 && curves > 0,"{walls} walls, {curves} curves");
}
