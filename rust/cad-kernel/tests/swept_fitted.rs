//! Explicit and automatically selected fits for different tools.
//! Check against set volumes and against paths that can count their readings.
use cad_kernel::{build,geom,props,sweeps::{fitted,fitted_cut},swept::member::{Solid,Swept}};
use cad_kernel::trajectory::{Trajectory,Screw,Path,Motion,Piece};
use std::f64::consts::{TAU,PI};
use std::sync::{Arc,atomic::{AtomicUsize,Ordering}};

fn slide() -> Trajectory {
    Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:2.*TAU})
}

fn ball() -> cad_kernel::topo::Brep {
    build::sphere([0.;3],[0.,0.,1.],1.).unwrap()
}

fn volume(b: &cad_kernel::topo::Brep,want: f64,relative: f64) {
    b.check(geom::tolerance(b.size())).unwrap();
    assert_eq!(b.shells().len(),1);
    let v = props::volume(b);
    assert!((v/want-1.).abs() < relative,"volume {v}, expected {want}");
}

#[test]
fn a_capsule_and_its_groove_have_the_expected_volumes() {
    let tool = ball();
    let v = 4.*PI/3.+2.*PI;
    let b = fitted(&tool,&slide(),[1.,0.],0.2,1e-8).unwrap();
    volume(&b,v,0.004);
    let block = build::block([-2.,-2.,-2.],[4.,2.,0.]).unwrap();
    let cut = fitted_cut(&block,&tool,&slide(),[0.,1.],0.2,1e-8).unwrap();
    volume(&cut,48.-v/2.,0.004);
}

#[test]
fn a_box_and_a_freeform_tool_can_use_the_same_sections() {
    let cube = build::block([-1.;3],[1.;3]).unwrap();
    volume(&fitted(&cube,&slide(),[0.,1.],0.2,1e-8).unwrap(),16.,0.01);
    let tool = build::ellipsoid([0.;3],[0.,0.,1.],[1.,0.,0.],[1.,0.8,0.6]).unwrap();
    let v = (4./3.+2.)*PI*0.8*0.6;
    volume(&fitted(&tool,&slide(),[0.,1.],0.2,1e-8).unwrap(),v,0.01);
}

#[test]
fn a_short_piece_between_two_slides_is_retained() {
    // Stand still at both ends, travelling the full length in the middle.
    let hold = |x| Trajectory::Placed {twist:Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:0.},
        at:slide().pose(x).unwrap()};
    let path = Trajectory::pieces(vec![
        Piece {over:[-100.,0.],path:hold(0.)},
        Piece {over:[0.,1.],path:slide()},
        Piece {over:[1.,100.],path:hold(1.)},
    ],1e-8,4.).unwrap();
    volume(&fitted(&ball(),&path,[-100.,100.],0.2,1e-8).unwrap(),4.*PI/3.+2.*PI,0.004);
}

#[test]
fn invalid_domains_are_refused() {
    for roll in [[0.,0.],[0.,f64::NAN],[f64::NEG_INFINITY,0.]] {
        assert!(fitted(&ball(),&slide(),roll,0.2,1e-8).is_err());
    }
    for d in [0.,1e-10,f64::NAN,f64::INFINITY] {
        assert!(fitted(&ball(),&slide(),[0.,1.],d,1e-8).is_err());
    }
}

#[derive(Debug)]
struct Counted(AtomicUsize);
impl Path for Counted {
    fn at(&self,t: f64) -> Result<Motion,cad_kernel::KernelError> {
        self.0.fetch_add(1,Ordering::Relaxed);
        slide().at(t)
    }
}

#[test]
fn sampled_speed_reuses_only_the_same_motion_and_interval() {
    let c = Arc::new(Counted(AtomicUsize::new(0)));
    let path = Trajectory::General(c.clone());
    let other = Arc::new(Counted(AtomicUsize::new(0)));
    let replacement = Trajectory::General(other.clone());
    let solid = Solid::new(&ball(),0.01,1.).unwrap();
    let mut swept = Swept::new(&solid,&path,[0.,1.]).sampled();
    assert!(swept.member([1.,0.,0.]).unwrap());
    let calls = c.0.load(Ordering::Relaxed);
    assert!(calls >= 4097);
    assert!(swept.member([1.,0.5,0.]).unwrap());
    assert!(c.0.load(Ordering::Relaxed)-calls < 10);
    swept.path = &replacement;
    assert!(swept.member([1.,0.,0.]).unwrap());
    assert!(other.0.load(Ordering::Relaxed) >= 4097);
    swept.path = &path;
    swept.roll = [2.,3.];
    assert!(!swept.member([1.,0.,0.]).unwrap());
    assert!(c.0.load(Ordering::Relaxed) >= 2*calls);
}

#[test]
fn two_turns_carry_a_ring_and_a_box() {
    let (ring,path,roll,tol) = crate::common::bench::tumbling_torus();
    let cube = build::block([2.4,-0.6,1.4],[3.6,0.6,2.6]).unwrap();
    // Independent volumes from swept_rings and swept_general.
    // This is a section fit, so allow the error of the chosen spacing.
    volume(&fitted(&ring,&path,roll,0.18,tol).unwrap(),25.2750727653,0.002);
    volume(&fitted(&cube,&path,roll,0.14,tol).unwrap(),11.0993197554,0.002);
}

#[test]
fn automatic_selection_respects_resolution_and_budget() {
    use cad_kernel::{sweeps,Unbuilt,swept::closed::closed_within,util::meter::{Budget,Stage}};
    let (tool,path,roll,tol) = crate::common::bench::tumbling_torus();
    // The same geometry at modelling precision would need billions
    // of sections. It must still build by the core circle's offset.
    let precise = sweeps::ring(&tool,&path,roll,0.002,tol).unwrap();
    assert_eq!(precise.faces().len(),8);
    assert!((props::volume(&precise)-25.2750727653).abs() < 1e-6);
    let fitted = sweeps::ring(&tool,&path,roll,0.002,0.15).unwrap();
    assert!(fitted.faces().len() > precise.faces().len());
    volume(&fitted,25.2750727653,0.002);
    // The hole is too small for this grid. Decline the trial, then
    // build by the accurate offset even with a loose input tolerance.
    let fallback = sweeps::ring(&tool,&path,roll,0.002,0.26).unwrap();
    assert_eq!(fallback.faces().len(),precise.faces().len());
    assert!((props::volume(&fallback)-props::volume(&precise)).abs() < 1e-6);
    // A caller's explicit stop must propagate through the selector.
    let budget = Budget::UNLIMITED.with(Stage::Judge,0);
    assert!(matches!(closed_within(&tool,&path,roll,0.002,0.15,budget),
        Err(Unbuilt::Budget {stage: Stage::Judge,..})));
}

#[allow(dead_code)]
#[path = "../examples/spiroid_face_gear.rs"]
mod gear;

// Independent quadrature of the set in the spiroid case. At fixed
// radius and height, alpha is the position angle after the gear turn.
// The rack inequalities give an interval for thirty times the original
// azimuth. The tip cone reaches the circle in a single connected arc,
// so the union is given by the two extreme interval endpoints.
fn gear_volume(n: usize) -> f64 {
    let angles: Vec<_> = (0..8*n).map(|i| {
        let a = (i as f64+0.5)*PI/(16*n) as f64;
        (a,a.sin_cos())
    }).collect();
    let mut total = 0.;
    for i in 0..n {
        let r = 40.+12.*(i as f64+0.5)/n as f64;
        let height = 8.7-1.4*(r-40.)/12.;
        for j in 0..n {
            let z = -15.+height*(j as f64+0.5)/n as f64;
            let (mut lo,mut hi) = (f64::INFINITY,f64::NEG_INFINITY);
            for &(a,(s,c)) in &angles {
                let (x,y) = (r*c,r*s-30.);
                let u = (y*y+z*z).sqrt()-6.-x*5f64.to_radians().tan();
                if u.abs() > 2.5 { continue }
                let centre = x-z.atan2(y)+30.*a;
                let half = PI/2.-u*20f64.to_radians().tan();
                lo = lo.min(centre-half);
                hi = hi.max(centre+half);
            }
            total += r*height*(TAU-(hi-lo).clamp(0.,TAU));
        }
    }
    total*12./(n*n) as f64
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, thirty turns of the worm")]
fn a_full_gear_cut_agrees_with_polar_integration() {
    let want = gear_volume(160);
    assert!((gear_volume(80)-want).abs() < 5.);
    volume(&gear::build(1.1).unwrap(),want,0.002);
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, checked cut over thirty turns")]
fn automatic_gear_cut_agrees_with_polar_integration() {
    let (ring,tool,path,roll) = gear::inputs().unwrap();
    let cut = cad_kernel::sweeps::cut_from(&ring,&tool,&path,roll,0.01,0.9).unwrap();
    // A loose envelope tolerance must still keep the periodic contact
    // faces and the blank's original planes, cones and cylinders.
    // Four time-split walls per tooth now carry their joints as
    // internal knots. The additional flank cut on each tooth is a
    // genuine intersection and remains a separate face.
    assert_eq!(cut.faces().len(),185);
    let mut joined = [0;5];
    for (f,source) in cut.faces().iter().zip(cut.history()) {
        if let cad_kernel::topo::FaceSource::Generated {parents} = source {
            let geom::Surface::BSpline(_,net) = &f.surface else { panic!("expected a joined contact sheet") };
            let knots = cad_kernel::nurbs::distinct(&net.vknots);
            assert_eq!(knots.iter().filter(|(_,m)| *m == net.dv).count(),parents.len()-1);
            joined[parents.len()] += 1;
        }
    }
    assert_eq!(joined,[0,0,90,0,30]);
    assert!(cut.faces().iter().any(|f| matches!(f.surface,cad_kernel::geom::Surface::Cylinder(..))));
    // Independently repeat the membership test on the joined faces.
    let solid = Solid::new(&tool,0.01,1.).unwrap();
    cad_kernel::swept::closed::judge(&cut,&Swept::new(&solid,&path,roll),&ring,Some(&ring),&[],geom::tolerance(ring.size())).unwrap();
    volume(&cut,gear_volume(160),0.002);
}

mod rounded_boxes {
    use super::*;
    use cad_kernel::{rounds,space::{norm,sub},sweeps,step,query::{Located,Place}};

    const CENTER: [f64;3] = [3.,0.,2.];

    fn tool(half: [f64;3],r: f64) -> cad_kernel::Brep {
        let block = build::block(sub(CENTER,half),cad_kernel::space::add(CENTER,half)).unwrap();
        let edges = (0..block.edges().len()).collect::<Vec<_>>();
        rounds::rounded(&block,&edges,r,geom::tolerance(block.size())).unwrap()
    }

    fn tumble(rate: f64,tilt: f64) -> Trajectory {
        let (s,c) = tilt.to_radians().sin_cos();
        let spin = |origin,axis,ratio| Box::new(Trajectory::Twist(Screw {origin,axis,ratio,advance:0.}));
        Trajectory::Relative {
            source:spin([2.,0.,0.],[0.,0.,1.],rate),
            observer:spin([0.,0.5,0.5],[c,0.,s],1.),
        }
    }

    #[test]
    fn analytic_panels_share_seams_through_changes_of_incidence() {
        let cube=tool([0.6;3],0.18);
        for (rate,tilt) in [(0.25,0.),(-0.25,15.),(0.5,-10.)] {
            let a=75_f64.to_radians();
            let e=sweeps::RoundedEnvelope::new(&cube,&tumble(rate,tilt),[a,-a],1e-8).unwrap();
            let panels=e.panels().unwrap();
            assert!(!panels.is_empty());
            for panel in &panels {
                let [l,h]=panel.time;
                let t=(l+h)/2.;
                let s=e.panel_section(panel,t).unwrap();
                for (k,&face) in panel.neighbors.iter().enumerate() {
                    let mut other=panels.iter().filter(|p|p.face==face && p.neighbors.contains(&panel.face) &&
                        p.time[0]<=t && t<=p.time[1]);
                    let peer=other.next().unwrap();
                    let j=peer.neighbors.iter().position(|&i|i==panel.face).unwrap();
                    let x=s.at([k as f64,0.]).unwrap();
                    let y=e.panel_section(peer,t).unwrap().at([j as f64,0.]).unwrap();
                    assert!(norm(sub(x.point,y.point))<1e-11 && norm(sub(x.normal,y.normal))<1e-11);
                }
            }
            for i in 0..80 {
                let t=a*((i as f64+0.5)/40.-1.);
                let sections=e.sections(t).unwrap();
                let active=panels.iter().filter(|p|p.time[0]<t && t<p.time[1]).collect::<Vec<_>>();
                assert_eq!(active.len(),sections.len());
                for p in active {
                    let q=e.panel_section(p,t).unwrap().at([0.5,0.]).unwrap();
                    assert!(sections.iter().any(|s|s.face()==q.face &&
                        norm(sub(s.at([0.5,0.]).unwrap().point,q.point))<1e-11));
                }
            }
        }
    }

    #[test]
    fn two_pose_trim_can_remove_the_middle_of_one_round() {
        use sweeps::Visibility;
        let cube=tool([0.6;3],0.18);
        let path=tumble(0.25,0.);
        let a=75_f64.to_radians();
        let e=sweeps::RoundedEnvelope::new(&cube,&path,[-a,a],1e-8).unwrap();
        let t=(-15_f64).to_radians();
        assert!(e.trim_sections(t,0).is_none());
        let profiles=e.trim_sections(t,512).unwrap();
        let mut split=false;
        for p in profiles{
            let mut end=0.;
            for c in &p.intervals{
                assert_eq!(c.range[0],end);
                end=c.range[1];
                let q=p.section.at([(c.range[0]+end)/2.,0.]).unwrap();
                match c.visibility {
                    Visibility::Exposed=>assert!(e.gap(q.point).unwrap()>= -1e-8),
                    Visibility::Buried{at}=>{
                        let x=sub(path.at(at).unwrap().inverse().point(q.point),CENTER);
                        assert!(norm(x.map(|v|(v.abs()-0.42).max(0.)))<0.18);
                    }
                    Visibility::Unresolved=>{}
                }
            }
            assert_eq!(end,1.);
            for c in &p.crossings{
                let [x,y]=c.contacts;
                assert!((x.time-y.time).abs()>1e-5);
                assert!(norm(sub(x.point,y.point))<1e-10);
                assert!(norm(sub(x.point,p.section.at([c.parameter,0.]).unwrap().point))<1e-12);
            }
            if p.crossings.len()==2 {
                let mid=(p.crossings[0].parameter+p.crossings[1].parameter)/2.;
                assert!(e.gap(p.section.at([mid,0.]).unwrap().point).unwrap()< -1e-8);
                assert_eq!(p.intervals.first().unwrap().visibility,Visibility::Exposed);
                assert_eq!(p.intervals.last().unwrap().visibility,Visibility::Exposed);
                split=true;
            }
        }
        assert!(split);
    }


    #[test]
    fn sharp_and_rounded_polyhedra_sew_analytical_faces_at_oblique_angles() {
        use cad_kernel::geom::Surface;
        use cad_kernel::space::{dot,scale,unit,cross};
        let spin=|origin,axis,ratio|Box::new(Trajectory::Twist(Screw{origin,axis,ratio,advance:0.}));
        let path=Trajectory::Relative{
            source:spin([2.,-80.,0.],[0.,0.,1.],0.8),
            observer:spin([0.,80.,-80.],[1.,0.,0.],1.),
        };
        let tilted=Trajectory::Relative{
            source:spin([2.,0.,0.],[0.,0.,1.],0.08),
            observer:spin([-7.,-10.,16.],[0.5_f64.sqrt(),-0.5_f64.sqrt(),0.],1.),
        };
        for (sides,draft,radius) in [(3,0.,0.08),(5,0.035,0.08),(6,0.,0.08),(7,0.,0.08),(8,0.,0.08),
                                     (5,0.035,0.),(8,0.,0.),(4,0.035,0.08),(7,0.035,0.08)] {
            // The skew profile travels through 30 degrees. Disjoint
            // enclosing balls restrict the competing poses to a short arc.
            let skew=sides==6 || sides==4 || (sides==7 && draft>0.);
            let (path,h)=if skew {(&tilted,15_f64.to_radians())} else {(&path,0.002)};
            let points=(0..sides).map(|j|{
                let a=j as f64*TAU/sides as f64+if skew {0.38} else {0.15};
                if skew {[3.+0.76*a.cos()+0.13*a.sin(),0.52*a.sin(),0.]}
                else {[3.+0.6*a.cos(),0.6*a.sin(),0.]}
            }).collect::<Vec<_>>();
            let section=build::Profile{origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![crate::brep::poly(&points)]};
            let block=build::drafted(&section,1.4,2.6,draft).unwrap();
            let edges=(0..block.edges().len()).collect::<Vec<_>>();
            let tool=if radius==0. {block} else {
                rounds::rounded(&block,&edges,radius,geom::tolerance(block.size())).unwrap()
            };
            let centers=if radius==0. {
                tool.vertices().iter().map(|v|v.p).collect::<Vec<_>>()
            } else {
                tool.faces().iter().filter_map(|f|match f.surface {
                    Surface::Sphere(s,_)=>Some(s.o),_=>None,
                }).collect()
            };
            let eps=geom::tolerance(tool.size());
            let roll=if sides%2==0 { [h,-h] } else { [-h,h] };
            let body=sweeps::sweep(&tool,path,roll,eps).unwrap().built().unwrap();
            body.check(eps).unwrap();
            assert_eq!(body.shells().len(),1);
            let mut moving=0;
            for f in body.faces() {
                match f.surface {
                    Surface::Plane(..)|Surface::Cylinder(..)|Surface::Sphere(..)=>continue,
                    Surface::Defined(..)=>moving+=1,
                    _=>panic!("unexpected surface {}",f.surface.kind()),
                }
                for u in [0.13,0.5,0.87] {
                    for t in [-h,-0.15*h,h] {
                        let (p,du,dv)=f.surface.d1([u,t]);
                        let n=scale(unit(cross(du,dv)),if f.reversed {-1.} else {1.});
                        let pose=path.at(t).unwrap();
                        let q=pose.inverse().point(p);
                        assert!(dot(n,pose.velocity(q)).abs()<1e-8);
                        // Independent support function for the offset hull.
                        // Every moving point must be exactly one radius
                        // outside its furthest inset corner along n.
                        let gap=centers.iter().map(|&c|dot(sub(p,pose.point(c)),n)-radius)
                            .fold(f64::INFINITY,f64::min);
                        assert!(gap.abs()<1e-10,"{sides} sides, gap {gap}");
                    }
                }
            }
            assert_eq!(moving,if radius==0. { sides+2 } else { 2*(sides+2) });
            if sides==5 {
                let data=step::write(&body,"swept frustum",eps,step::Fit::Exact).unwrap();
                assert_eq!(data.matches("B_SPLINE_SURFACE_WITH_KNOTS(").count(),moving);
            }
        }
    }

    #[test]
    fn two_pose_trims_on_rounded_prisms_are_exposed_and_sewn() {
        // The hexagon also has a cut between two moving contacts.
        for (sides,phase,expected) in [(5,0.15,(3,0)),(6,0.35,(5,1))] {
            let r = 0.18;
            let half = PI/sides as f64;
            let points = (0..sides).map(|i| {
                let a = phase + 2.*half*i as f64;
                [3.+0.7*a.cos(),0.7*a.sin(),0.]
            }).collect::<Vec<_>>();
            let section = build::Profile {
                origin:[0.;3], normal:[0.,0.,1.], names:vec![], loops:vec![crate::brep::poly(&points)],
            };
            let block = build::drafted(&section,1.4,2.6,0.).unwrap();
            let edges = (0..block.edges().len()).collect::<Vec<_>>();
            let tool = rounds::rounded(&block,&edges,r,geom::tolerance(block.size())).unwrap();
            let eps = geom::tolerance(tool.size());
            let path = tumble(0.25,0.);
            let a = 25_f64.to_radians();
            let b = sweeps::sweep(&tool,&path,[-a,a],eps).unwrap().built().unwrap();
            b.check(eps).unwrap();
            assert_eq!(b.shells().len(),1);

            // Independent distance to the inset prism. Fold the polar angle
            // into one sector and clamp the foot to its finite side segment.
            let gap = |[x,y,z]:[f64;3]| {
                let rho = (x-3.).hypot(y);
                let theta = (y.atan2(x-3.)-phase).rem_euclid(2.*half)-half;
                let apothem = 0.7*half.cos()-r;
                let d = (rho*theta.cos()-apothem).max(0.);
                let s = (rho*theta.sin().abs()-apothem*half.tan()).max(0.);
                d.hypot(s).hypot(((z-2.).abs()-(0.6-r)).max(0.))-r
            };
            let poses = (0..=256).map(|i| path.at(a*(i as f64/128.-1.)).unwrap().inverse()).collect::<Vec<_>>();
            let mut distinct = 0;
            let mut moving = 0;
            for id in b.edge_ids() {
                let e = &b[id];
                let t = (e.t[0]+e.t[1])*0.5;
                let x = e.point(t,b.vertices());
                for pose in &poses {
                    assert!(gap(pose.point(x))>=-2.*eps);
                }
                let [left,right] = b.edge_uses(id) else { panic!("open trim") };
                let times = [left,right].map(|u| {
                    let f = &b[u.face];
                    let uv = f.loops[u.lp][u.at].pcurve.at(t,e,&f.surface,b.vertices());
                    assert!(norm(sub(x,f.surface.d1(uv).0))<eps);
                    if matches!(f.surface,geom::Surface::Defined(..)) {
                        assert!(gap(path.at(uv[1]).unwrap().inverse().point(x)).abs()<eps);
                        uv[1]
                    } else {
                        // A posed primitive carries source UVs. Determine
                        // which cap owns it directly from the prism.
                        let [l,h] = [-a,a].map(|t| gap(path.at(t).unwrap().inverse().point(x)).abs());
                        assert!(l.min(h)<eps && l.max(h)>eps);
                        if l<h { -a } else { a }
                    }
                });
                if (times[0]-times[1]).abs()>1e-5 {
                    distinct+=1;
                    if times.iter().all(|t| t.abs()<a-1e-5) { moving+=1; }
                }
            }
            assert_eq!((distinct,moving),expected);
            step::write(&b,"trimmed prism",eps,step::Fit::Exact).unwrap();
        }
    }

    #[test]
    fn oblique_cylinders_close_at_rim_events_and_across_long_rolls() {
        // Include both signs of the transverse velocity on one
        // cylinder, folds on a short roll and a triangular prism
        // whose contact approaches a seam at a cap.
        check_polyhedral_rolls(&[
            (4,0.01,0.18,50_f64,0.25,0.,0.5,0.5,62,23),
            (4,0.01,0.18,150.,0.25,0.,0.5,0.5,64,24),
            (5,0.,0.18,150.,0.25,0.,0.5,0.5,67,23),
            (5,0.035,0.08,150.,0.25,-2.,2.,-2.,60,18),
            (4,-0.035,0.24,20.,0.5,0.,0.5,0.5,63,17),
            (5,0.,0.18,8.,0.5,0.,0.5,0.5,65,18),
            (3,0.,0.12,150.,0.25,0.,0.5,0.5,47,18),
            (3,0.,0.12,50.,0.25,0.,0.5,0.5,42,12),
            (4,-0.035,0.24,20.,0.25,0.,0.5,0.5,61,17),
            (4,0.01,0.18,2.,0.25,-3.,0.,0.,57,15),
            // Different supports have the same position and normal at a tip.
            (4,-0.035,0.24,50.,0.25,-2.,2.,-2.,53,15),
            // Simultaneous rim and source crossings, with two cylindrical
            // caps or moving corners sharing a four-way tangent vertex.
            (4,0.01,0.18,8.,0.08,0.,0.,0.,65,17),
            (4,0.01,0.18,20.,0.08,0.,0.,0.,67,23),
            (4,-0.035,0.24,150.,0.08,0.,0.,0.,57,23),
            // Two triples share a face pair. The short reversed motion
            // has a third pose just inside the end of a source seam.
            (4,0.01,0.18,150.,0.5,0.,0.5,0.5,66,25),
            (4,0.01,0.18,8.,-0.25,0.,-1.,-2.,57,15),
            (5,0.,0.18,50.,0.08,0.,0.,0.,71,16),
            // A very shallow competing pose on a seam and an
            // intersection requiring a bounded angular chart.
            (6,0.,0.18,50.,0.08,0.,0.,0.,81,18),
            (6,0.,0.18,150.,0.5,0.,0.5,0.5,86,31),
            // A straight UV chord crosses a curved trim near a meeting.
            (4,-0.035,0.24,20.,0.08,0.,0.,0.,69,19),
            // Short corner trim whose tangent turns near its last seam.
            (10,0.015,0.095,4.,0.35,0.,0.4,0.7,116,31),
        ],false);
    }

    #[test]
    fn finite_cylinder_clearance_covers_short_and_reversed_rolls() {
        check_polyhedral_rolls(&[
            (5,0.,0.18,8.,0.25,0.,0.5,0.5,60,14),
            (5,0.,0.18,2.,0.25,0.,0.5,0.5,60,14),
            (5,0.,0.18,2.,0.5,0.,0.5,0.5,60,14),
            (5,0.,0.18,50.,-0.25,0.,-1.,-2.,60,14),
            (3,0.,0.12,2.,0.5,0.,0.5,0.5,40,10),
            (3,0.,0.12,50.,-0.25,0.,-1.,-2.,40,10),
            (6,0.,0.18,50.,-0.25,0.,-1.,-2.,70,16),
            (6,0.,0.18,20.,-0.25,0.,-1.,-2.,70,16),
            (5,0.035,0.08,2.,0.25,0.,0.5,0.5,60,14),
            (5,0.035,0.08,2.,0.5,0.,0.5,0.5,60,14),
            (5,0.035,0.08,50.,-0.25,0.,-1.,-2.,60,14),
        ],false);
    }

    #[test]
    fn cylinder_charts_are_bounded_on_the_exposed_sector() {
        check_polyhedral_rolls(&[
            (3,0.,0.12,150.,-0.25,0.,-1.,-2.,47,13),
            (6,0.,0.18,150.,0.25,-3.,0.,0.,76,24),
            (4,-0.035,0.24,50.,0.25,-3.,0.,0.,53,15),
            (5,0.035,0.08,2.,0.25,-3.,0.,0.,67,17),
        ],false);
    }

    #[test]
    fn a_buried_region_is_a_hole_in_its_contact_or_end_face() {
        check_polyhedral_rolls(&[
            (4,0.01,0.18,20.,0.5,0.,0.5,0.5,65,19),
            (5,0.,0.18,150.,0.5,0.,0.5,0.5,67,24),
            (4,-0.035,0.24,8.,-0.25,0.,-1.,-2.,59,15),
            (5,0.035,0.08,150.,0.5,0.,0.5,0.5,69,26),
        ],true);
    }

    fn check_polyhedral_rolls(
        cases:&[(usize,f64,f64,f64,f64,f64,f64,f64,usize,usize)],
        expect_hole:bool,
    ) {
        for &(sides,draft,r,degrees,rate,off,y,z,faces,contacts) in cases {
            let half = PI/sides as f64;
            let phase = match sides {4=>half,6=>0.35,10=>0.26,_=>0.15};
            let radius = if sides==4 {0.6*2_f64.sqrt()} else {0.7};
            let points = (0..sides).map(|i| {
                let angle = phase + 2.*half*i as f64;
                [3.+radius*angle.cos(),radius*angle.sin(),0.]
            }).collect::<Vec<_>>();
            let section = build::Profile {
                origin:[0.;3], normal:[0.,0.,1.], names:vec![], loops:vec![crate::brep::poly(&points)],
            };
            let block = build::drafted(&section,1.4,2.6,draft).unwrap();
            let edges = (0..block.edges().len()).collect::<Vec<_>>();
            let tool = rounds::rounded(&block,&edges,r,geom::tolerance(block.size())).unwrap();
            let eps = geom::tolerance(tool.size());
            let spin = |origin,axis,ratio| Box::new(Trajectory::Twist(Screw {origin,axis,ratio,advance:0.}));
            let path = Trajectory::Relative {
                source:spin([2.,off,0.],[0.,0.,1.],rate),
                observer:spin([0.,y,z],[1.,0.,0.],1.),
            };
            let a = degrees.to_radians()/2.;
            let b = sweeps::sweep(&tool,&path,[a,-a],eps).unwrap().built().unwrap();
            b.check(eps).unwrap();
            assert_eq!(b.shells().len(),1);
            assert_eq!(b.faces().len(),faces);
            assert_eq!(b.faces().iter().filter(|f|matches!(f.surface,geom::Surface::Defined(..))).count(),contacts);
            let holes:usize = b.faces().iter().map(|f| f.loops.len()-1).sum();
            assert_eq!(holes,usize::from(expect_hole),"{sides} sides, {degrees} degrees");
            assert_eq!(b.vertices().len()+b.faces().len(),b.edges().len()+2+holes);

            // Independent distance to the drafted inset prism. In a
            // single angular sector the closest section is interior,
            // on a side or at its end. Clamp each candidate in height.
            let m = draft.tan();
            let w = half.tan();
            let c = radius*half.cos()-r/draft.cos();
            let gap = |[x,y,z]:[f64;3]| {
                let rho = (x-3.).hypot(y);
                let theta = (y.atan2(x-3.)-phase).rem_euclid(2.*half)-half;
                let p = rho*theta.cos()-c;
                let q = rho*theta.sin().abs()-w*c;
                let candidates = [z,(z-m*p)/(1.+m*m),(z-m*(p+w*q))/(1.+m*m*(1.+w*w))];
                candidates.into_iter().map(|t| {
                    let h = t.clamp(1.4+r,2.6-r);
                    (p+m*h).max(0.).hypot((q+w*m*h).max(0.)).hypot(h-z)-r
                }).fold(f64::INFINITY,f64::min)
            };
            let poses = (0..=256).map(|i| path.at(a*(i as f64/128.-1.)).unwrap().inverse()).collect::<Vec<_>>();
            for id in b.edge_ids() {
                let e = &b[id];
                let [left,right] = b.edge_uses(id) else {panic!("open edge")};
                // Sample just inside each continuation interval. Evaluating
                // only the stored knot itself misses singular correctors.
                if let cad_kernel::EdgeCurve::Curve(c) = &e.curve {
                    if c.kind()=="rounded contact boundary" {
                        let mut knots = c.breaks(e.t);
                        knots.insert(0,e.t[0]);
                        knots.push(e.t[1]);
                        for w in knots.windows(2) {
                            for (a,z) in [(w[0],w[1]),(w[1],w[0])] {
                                assert!(norm(sub(c.point(a),c.point(a+(z-a)*1e-10)))<1e-8);
                            }
                        }
                    }
                }
                for u in [0.13,0.5,0.87] {
                    let t = e.t[0]+(e.t[1]-e.t[0])*u;
                    let p = e.point(t,b.vertices());
                    for pose in &poses {
                        assert!(gap(pose.point(p))>=-2.*eps);
                    }
                    for co in [left,right] {
                        let face = &b[co.face];
                        let uv = face.loops[co.lp][co.at].pcurve.at(t,e,&face.surface,b.vertices());
                        assert!(norm(sub(face.surface.d1(uv).0,p))<eps);
                    }
                }
            }
            step::write(&b,"analytical roll",eps,step::Fit::Exact).unwrap();
        }
    }

    #[test]
    fn diagonal_motion_sews_native_contact_faces_at_working_precision() {
        use cad_kernel::space::dot;
        let cube=tool([0.6;3],0.18);
        let eps=geom::tolerance(cube.size());
        let spin=|origin,axis,ratio|Box::new(Trajectory::Twist(Screw{origin,axis,ratio,advance:0.}));
        let path=Trajectory::Relative{
            source:spin([2.,-20.,0.],[0.,0.,1.],0.8),
            observer:spin([0.,20.,-20.],[1.,0.,0.],1.),
        };
        let roll=[-0.02,0.02];
        let e=sweeps::RoundedEnvelope::new(&cube,&path,roll,1e-8).unwrap();
        let body=sweeps::sweep(&cube,&path,roll,eps).unwrap().built().unwrap();
        body.check(eps).unwrap();
        assert_eq!(body.shells().len(),1);
        assert_eq!((body.vertices().len(),body.edges().len(),body.faces().len()),(48,96,50));
        assert!(body.faces().iter().all(|f|!matches!(f.surface,geom::Surface::BSpline(..))));
        let panels=e.panels().unwrap();
        let mut native=0;
        for face in body.faces() {
            let geom::Surface::Defined(..)=face.surface else{continue};
            let p=&panels[native];
            native+=1;
            for t in [-0.02,-0.003,0.01,0.02]{
                let section=e.panel_section(p,t).unwrap();
                for u in [0.,0.17,0.5,0.96,1.]{
                    let q=section.at([u,0.]).unwrap();
                    let (x,du,dv)=face.surface.d1([u,t]);
                    assert!(norm(sub(q.point,x))<1e-11);
                    assert!(dot(q.normal,du).abs()<1e-10 && dot(q.normal,dv).abs()<1e-10);
                    assert!(e.gap(q.point).unwrap().abs()<1e-8);
                }
            }
        }
        assert_eq!(native,12);
        let data=step::write(&body,"native rounded sweep",eps,step::Fit::Exact).unwrap();
        assert_eq!(data.matches("B_SPLINE_SURFACE_WITH_KNOTS(").count(),12);
    }

    #[test]
    fn rounded_sections_are_tangent_on_their_original_faces() {
        use cad_kernel::space::{dot,unit};
        let mut kinds = [0;3];
        let mut hidden = 0;
        let mut exposed = 0;
        for (half,r,rate,tilt) in [
            ([0.6;3],0.18,0.25,0.),
            ([0.4,0.45,0.5],0.08,-0.5,15.),
            ([0.6;3],0.3,1.25,-35.),
        ] {
            let body = tool(half,r);
            let path = tumble(rate,tilt);
            let e = sweeps::RoundedEnvelope::new(&body,&path,[1.25,-1.25],1e-5).unwrap();
            assert!(e.sections(1.3).is_none());
            assert!(e.gap([f64::NAN;3]).is_none());
            for i in -12..=12 {
                let t = i as f64/10.;
                let pose = path.at(t).unwrap();
                let sections = e.sections(t).unwrap();
                assert!(!sections.is_empty());
                for s in sections {
                    let surf = &body.faces()[s.face()].surface;
                    kinds[match surf {
                        geom::Surface::Plane(..) => 0,
                        geom::Surface::Cylinder(..) => 1,
                        geom::Surface::Sphere(..) => 2,
                        _ => unreachable!(),
                    }]+=1;
                    for u in [0.,0.23,0.5,0.79,1.] {
                        let q = s.at([u,0.4]).unwrap();
                        let x = sub(q.source,CENTER);
                        let d = [0,1,2].map(|j| x[j]-x[j].clamp(r-half[j],half[j]-r));
                        assert!((norm(d)-r).abs()<1e-12);
                        assert!(norm(sub(pose.vector(unit(d)),q.normal))<1e-12);
                        assert!(norm(sub(pose.point(q.source),q.point))<1e-12);
                        assert!(norm(sub(surf.point(surf.inverse(q.source)),q.source))<1e-12);
                        assert!(dot(q.normal,pose.velocity(q.source)).abs()<1e-12);
                        if u==0.5 && rate==0.25 {
                            let gap = e.gap(q.point).unwrap();
                            assert!(gap<=1e-5);
                            if gap < -1e-5 { hidden+=1; } else { exposed+=1; }
                        }
                    }
                }
            }
        }
        assert!(kinds.iter().all(|&n|n>0));
        assert!(hidden>0 && exposed>0);
    }

    #[test]
    fn a_contact_can_lie_across_a_change_of_nearest_feature() {
        let body = tool([0.6;3],0.18);
        let path = tumble(0.25,0.);
        let a = 75_f64.to_radians();
        // Five points from the previous STEP model. The closest cached
        // pose has negative curvature or sends Newton across a seam.
        for error in [1e-5,1e-8] {
            let e = sweeps::RoundedEnvelope::new(&body,&path,[-a,a],error).unwrap();
            for p in [
                [3.5355385827001906,0.8360406048885156,1.4257906338318598],
                [2.392368641797471,0.9849737158285482,2.44692115868966],
                [3.3180898541766957,2.581846215692912,0.7885399762536123],
                [3.575471592137249,-0.8852747235053245,2.162841272976074],
                [3.5819860846295684,-1.2406780247333182,1.673653312767144],
            ] {
                let q = e.contact_near(p).unwrap();
                assert!(q.time.abs()<a);
                let v = path.at(q.time).unwrap().velocity(q.source);
                assert!(cad_kernel::space::dot(q.normal,v).abs()<1e-11);
                assert!((norm(sub(p,q.point))-e.gap(p).unwrap().abs()).abs()<=error);
                assert!(e.gap(q.point).unwrap().abs()<=error);
            }
        }
    }

    #[test]
    fn a_stationary_edge_center_gives_a_whole_arc() {
        let body = tool([0.6;3],0.18);
        // At the midpoint of a z-parallel edge, the velocity is
        // purely axial. Either side admits only a single normal.
        let path = Trajectory::Twist(Screw {origin:CENTER,axis:[1.,0.,0.],ratio:1.,advance:0.});
        let e = sweeps::RoundedEnvelope::new(&body,&path,[-1.,1.],1e-5).unwrap();
        let sections = e.sections(0.).unwrap();
        let arc = sections.iter().find(|s|{
            let p = s.at([0.5,0.]).unwrap();
            matches!(body.faces()[p.face].surface,geom::Surface::Cylinder(..)) &&
                p.normal[0]>0.5 && p.normal[1]>0.5 && p.normal[2].abs()<1e-12
        }).unwrap();
        for u in [0.,0.25,0.75,1.] {
            let p = arc.at([u,0.]).unwrap();
            assert!((p.source[2]-CENTER[2]).abs()<1e-12);
            assert!(p.normal[2].abs()<1e-12);
        }
    }

    #[test]
    fn stationary_faces_and_axis_parallel_slide() {
        let body = tool([0.6;3],0.18);
        for (advance,whole) in [(0.,26),(1.,8)] {
            let path = Trajectory::Twist(Screw {origin:CENTER,axis:[0.,0.,1.],ratio:0.,advance});
            let e = sweeps::RoundedEnvelope::new(&body,&path,[0.,1.],1e-5).unwrap();
            let sections = e.sections(0.5).unwrap();
            assert_eq!(sections.iter().filter(|s|s.whole_face()).count(),whole);
            for s in sections {
                assert!(s.at([1.1,0.]).is_none());
                let p = s.at([0.5,0.5]).unwrap();
                assert!((norm(p.normal)-1.).abs()<1e-12);
                assert!((advance*p.normal[2]).abs()<1e-12);
            }
            assert!(e.gap(CENTER).is_none());
        }
    }

    #[test]
    fn continued_contacts_close_the_long_tumble_at_working_precision() {
        use cad_kernel::geom::Surface;
        let cube = tool([0.6;3],0.18);
        let path = tumble(0.25,0.);
        let a = 75_f64.to_radians();
        let eps = geom::tolerance(cube.size());
        let envelope = sweeps::RoundedEnvelope::new(&cube,&path,[-a,a],eps).unwrap();
        for (roll,tol) in [([-a,a],eps),([a,-a],0.006)] {
            let b = sweeps::sweep(&cube,&path,roll,tol).unwrap().built().unwrap();
            b.check(eps).unwrap();
            assert!(b.size()>0. && b.size().is_finite());
            assert_eq!(b.shells().len(),1);
            assert_eq!((b.vertices().len(),b.edges().len(),b.faces().len()),(74,136,64));
            let mut counts = [0;4];
            for f in b.faces() {
                counts[match f.surface {
                    Surface::Plane(..)=>0,
                    Surface::Cylinder(..)=>1,
                    Surface::Sphere(..)=>2,
                    Surface::Defined(..)=>3,
                    _=>panic!("fitted panel"),
                }]+=1;
            }
            assert_eq!(counts,[7,19,14,24]);
            if tol!=eps { continue }
            let mut self_meetings = 0;
            let mut double = 0;
            for id in b.edge_ids() {
                let e = &b[id];
                let [l,h] = e.t;
                let [left,right] = b.edge_uses(id) else { panic!("open trim") };
                let uses = [left,right].map(|u| (&b[u.face],&b[u.face].loops[u.lp][u.at]));
                assert_ne!(uses[0].1.reversed,uses[1].1.reversed);
                if left.face==right.face { self_meetings+=1 }
                for f in [0.,1e-6,0.13,0.5,0.71,1.-1e-6,1.] {
                    let t = l+(h-l)*f;
                    let x = e.point(t,b.vertices());
                    assert!(envelope.gap(x).unwrap().abs()<2.*eps);
                    let normals = uses.map(|(face,c)| {
                        let uv = c.pcurve.at(t,e,&face.surface,b.vertices());
                        let (p,du,dv) = face.surface.d1(uv);
                        assert!(norm(sub(x,p))<eps);
                        cad_kernel::space::unit(cad_kernel::space::cross(du,dv))
                    });
                    if f==0.5 && cad_kernel::space::dot(normals[0],normals[1]).abs()<1.-1e-12 {
                        double+=1;
                    }
                }
            }
            assert_eq!((self_meetings,double),(2,16));
            let mesh = cad_kernel::mesh(&b,0.002,0.16).unwrap();
            assert_eq!(mesh.turned,0);
            assert!(mesh.sag<=0.002);
            // Check points from the trimmed interiors too. Mesh
            // vertices are read from the exact supports, not from
            // an implicit surface mesher or the STEP approximation.
            for &p in mesh.pts.iter().step_by(17) {
                assert!(envelope.gap(p).unwrap().abs()<2.*eps);
            }
            let file = step::write(&b,"continued contacts",eps,step::Fit::Exact).unwrap();
            assert_eq!(file.matches("ADVANCED_FACE(").count(),66);
            assert_eq!(file.matches("SEAM_CURVE(").count(),0);
            assert_eq!(file.matches("B_SPLINE_SURFACE_WITH_KNOTS(").count(),26);
        }
    }

    #[test]
    fn continued_contacts_are_not_tied_to_one_tumble() {
        for (radius,half_roll,tilt) in [(0.20,75_f64,0.),(0.18,70.,0.),(0.18,75.,1.)] {
            let cube=tool([0.6;3],radius);
            let path=tumble(0.25,tilt);
            let a=half_roll.to_radians();
            let eps=geom::tolerance(cube.size());
            let b=sweeps::sweep(&cube,&path,[-a,a],eps).unwrap().built().unwrap();
            b.check(eps).unwrap();
            assert_eq!(b.shells().len(),1);
            assert_eq!(b.vertices().len()+b.faces().len(),b.edges().len()+2);
            assert!(b.faces().iter().any(|f|matches!(f.surface,geom::Surface::Defined(..))));
            assert!(b.faces().iter().all(|f|!matches!(f.surface,geom::Surface::BSpline(..))));
        }
    }

    #[test]
    fn full_edge_blend_uses_the_graph_and_obeys_precision_and_budget() {
        use cad_kernel::{Unbuilt,swept::closed::closed_within,util::meter::{Budget,Stage}};
        // At radius 0.1 the inset has unit side and the motion still needs the checked fit.
        let cube = tool([0.6;3],0.1);
        let path = tumble(0.25,0.);
        let a = 75_f64.to_radians();
        let b = sweeps::sweep(&cube,&path,[a,-a],0.006).unwrap().built().unwrap();
        use geom::Surface;
        let mut counts = [0;4];
        let mut flats = Vec::new();
        let mut joins = Vec::new();
        for face in b.faces() {
            let (i,f) = match face.surface {
                Surface::Plane(f) => (0,f),
                Surface::Cylinder(f,r) | Surface::Sphere(f,r) => {
                    assert!((r-0.1).abs()<1e-12);
                    (if matches!(face.surface,Surface::Sphere(..)) {2} else {1},f)
                }
                Surface::BSpline(..) => { counts[3]+=1; continue }
                _ => panic!("unexpected cap support"),
            };
            counts[i]+=1;
            if i==0 { flats.push(props::area(&b,face)); }
            // A longitudinal cylinder has a quarter-circle at its
            // shoulder and a rational conic on the fitted side.
            if i==1 && face.loops[0].iter().any(|c| matches!(
                b.edges()[c.edge.index()].curve,
                cad_kernel::topo::EdgeCurve::Curve(geom::Curve::BSpline(..))
            )) {
                joins.push(props::area(&b,face));
            }
            // Each primitive belongs to one posed end. In the tool
            // frame its axis or centre is on the original inset box.
            assert!([-a,a].iter().any(|&t| {
                let back = path.at(t).unwrap().inverse();
                let mut q = sub(back.point(f.o),CENTER).map(f64::abs);
                q.sort_by(f64::total_cmp);
                let h = if i==0 {0.6} else {0.5};
                norm(sub(q,[0.5,0.5,h]))<1e-10
            }));
        }
        assert_eq!(counts,[6,10,8,10]);
        assert_eq!((b.vertices().len(),b.edges().len()),(32,64));
        // Three complete flats at the start. At the far end one
        // flank is partly hidden. Integrating the oblique trim over
        // a quarter turn gives r * (d_max*pi/2 - (d_max-d_min)).
        flats.sort_by(f64::total_cmp);
        joins.sort_by(f64::total_cmp);
        let short = flats[0];
        assert!(short>0. && short<1.0);
        assert!(flats[1..].iter().all(|a|(a-1.0).abs()<1e-12));
        assert_eq!(joins.len(),2);
        let full = 0.1*PI/2.;
        assert!((joins[1]-full).abs()<1e-10);
        assert!((joins[0]-full+0.1*(1.0-short)).abs()<1e-10);
        b.check(geom::tolerance(b.size())).unwrap();
        let step = step::write(&b,"rounded box",geom::tolerance(b.size()),step::Fit::Exact).unwrap();
        for (entity,n) in [("PLANE(",6),("CYLINDRICAL_SURFACE(",10),("SPHERICAL_SURFACE(",8)] {
            assert_eq!(step.matches(entity).count(),n);
        }

        // Independent uniform pose samples give an upper bound on the
        // minimum gap. Between samples the inverse point moves by at
        // most |p-B| + |rate| (|p-B| + |B-A|) per radian.
        let poses = (0..=4096).map(|i| path.at(a*(i as f64/2048.-1.)).unwrap().inverse()).collect::<Vec<_>>();
        let exact = sweeps::RoundedEnvelope::new(&cube,&path,[-a,a],1e-5).unwrap();
        let mut interior = 0;
        for f in b.faces() {
            if !matches!(f.surface,Surface::BSpline(..)) { continue }
            for uv in [[0.06,0.53],[0.375,0.7],[0.68,0.31],[0.983,0.143]] {
                let p = f.surface.point(uv);
                let q = exact.contact_near(p).unwrap();
                assert!(norm(sub(q.point,p))<0.006);
                if q.time.abs()<a {
                    interior+=1;
                    let velocity = path.at(q.time).unwrap().velocity(q.source);
                    assert!(cad_kernel::space::dot(velocity,q.normal).abs()<1e-11);
                }
                let min = poses.iter().map(|m| {
                    let q = sub(m.point(p),CENTER);
                    norm(q.map(|x| (x.abs()-0.5).max(0.)))-0.1
                }).fold(f64::INFINITY,f64::min);
                let r = norm(sub(p,[0.,0.5,0.5]));
                let speed = r+0.25*(r+4.5_f64.sqrt());
                assert!(min<=0.006 && min-speed*a/4096. >= -0.006,"{uv:?} gap {min}");
            }
        }
        assert!(interior>0);
        // The native solver declines this motion. Do not quietly
        // replace a working-precision request with this fit.
        assert!(sweeps::sweep(&cube,&path,[-a,a],geom::tolerance(cube.size())).unwrap().built().is_err());
        let budget = Budget::UNLIMITED.with(Stage::Membership,0);
        assert!(matches!(closed_within(&cube,&path,[-a,a],0.002,0.006,budget),
            Err(Unbuilt::Budget {stage:Stage::Membership,..})));
    }

    #[test]
    fn visible_flanks_follow_the_motion_and_round_radius() {
        // These rolls resolve the rim births analytically. The long
        // roll needs a bounded chart on the trimmed angular interval.
        let path = tumble(0.25,0.);
        for (degrees,r,planes,cylinders,moving) in [(1_f64,0.15,8,20,15),(75.,0.096,7,19,24),(75.,0.16,7,19,24)] {
            let a = degrees.to_radians();
            let cube = tool([0.6;3],r);
            let b = sweeps::sweep(&cube,&path,[-a,a],0.006).unwrap().built().unwrap();
            let eps = geom::tolerance(cube.size());
            let env = sweeps::RoundedEnvelope::new(&cube,&path,[-a,a],eps).unwrap();
            assert_eq!(b.shells().len(),1);
            assert_eq!(b.faces().iter().filter(|f|matches!(f.surface,geom::Surface::Defined(..))).count(),moving);
            assert!(b.faces().iter().all(|f|!matches!(f.surface,geom::Surface::BSpline(..))));
            for e in b.edges() {
                for j in 0..=12 {
                    let t = e.t[0]+(e.t[1]-e.t[0])*(j as f64/12.);
                    assert!(env.gap(e.point(t,b.vertices())).unwrap().abs()<eps);
                }
            }
            step::write(&b,"clipped box",eps,step::Fit::Exact).unwrap();
            let count = |kind: &str| b.faces().iter().filter(|f| f.surface.kind()==kind).count();
            assert_eq!((count("plane"),count("cylinder")),(planes,cylinders));
            b.check(geom::tolerance(b.size())).unwrap();
        }
    }

    #[test]
    fn different_radii_scales_and_rolls_keep_the_posed_centres() {
        for (half,r,rate,tilt,lo,hi) in [
            ([0.6;3],0.048,-0.25,0.,-35.,35.),
            ([0.4,0.45,0.5],0.18,0.5,5.,-20.,50.),
            ([0.6;3],0.36,0.125,-10.,0.,5.),
        ] {
            let path = tumble(rate,tilt);
            let [a,b] = [lo,hi].map(f64::to_radians);
            let body = sweeps::sweep(&tool(half,r),&path,[a,b],0.006).unwrap().built().unwrap();
            let located = Located::new(&body,geom::tolerance(body.size()));
            for t in [a,(a+b)/2.,b] {
                assert_eq!(located.solid_place(path.at(t).unwrap().point(CENTER)),Place::In);
            }
        }
    }

    #[test]
    fn overlapping_ends_leave_a_through_hole() {
        let path = tumble(0.25,0.);
        let b = sweeps::sweep(&tool([0.6;3],0.24),&path,[-PI,PI],0.006).unwrap().built().unwrap();
        assert_eq!(b.vertices().len()+b.faces().len(),b.edges().len());
        let loc = Located::new(&b,geom::tolerance(b.size()));
        assert_eq!(loc.solid_place([3.,0.5,0.5]),Place::Out);
        assert_eq!(loc.solid_place(CENTER),Place::In);
    }
}
