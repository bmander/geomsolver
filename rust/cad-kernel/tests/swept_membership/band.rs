//! Compare the Rust decisions to Lean, and the geometric bounds to
//! independent evaluations of the generating rack section.
#[path = "../../examples/support/worm.rs"]
mod worm;
#[path = "../../src/swept/member/certificate.rs"]
mod certificate;

use cad_kernel::swept::member::{Solid,Swept};
use std::f64::consts::{TAU,FRAC_PI_2};
use worm::Worm;

#[test]
fn decisions_agree_with_lean() {
    let mut table = include_str!("verdicts.txt").lines();
    for i in 0..32 {
        let bit = |k: u32| (i >> k) & 1 == 1;
        let hit = certificate::contains(bit(0),[bit(1),bit(2)],[bit(3),bit(4)]);
        assert_eq!(table.next().unwrap(),hit.to_string());
    }
    for i in 0..8 {
        let miss = certificate::excludes(i & 1 != 0,i & 2 != 0,i & 4 != 0);
        assert_eq!(table.next().unwrap(),miss.to_string());
    }
    for a in [None,Some(false),Some(true)] {
        for b in [None,Some(false),Some(true)] {
            let v = certificate::join(a,b).map_or("?".into(),|x| x.to_string());
            assert_eq!(table.next().unwrap(),v);
        }
    }
    assert_eq!(table.next(),None);
}

#[test]
fn tapered_thread_in_mesh() {
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let motion = w.motion();
    let sweep = Swept::new(&solid,&motion,[0.,TAU]);
    // A vertex of the coarse section fit. Even the initial pose
    // covers a ball here. The start cap, in contrast, is exposed.
    let p = [33.624677800294,27.561770511552,-0.229277414130];
    assert_eq!(sweep.band_clearance(p,0.23).unwrap(),Some(true));
    let cap = |x| [x,22.805623829904,7.185444558572];
    assert_eq!(sweep.band_clearance(cap(30.),0.).unwrap(),None);
    assert_eq!(sweep.band_clearance(cap(29.999),0.0005).unwrap(),Some(false));
    assert!(sweep.member(cap(30.001)).unwrap());
    assert!(!sweep.member(cap(29.999)).unwrap());
}

/// Independent of carrier recognition, evaluate the original rack
/// after undoing both rotations. Positive means outside.
fn rack(w: &Worm,[x,y,z]: [f64;3],t: f64) -> f64 {
    let (s,c) = (w.ratio*t).sin_cos();
    let (a,b,h) = (x*c-y*s,x*s+y*c-w.offset,z-w.radius);
    let u = b.hypot(h)-w.radius-a*w.taper.tan();
    let phase = a/w.rise-h.atan2(b)+t;
    let flank = (phase-TAU*(phase/TAU).round()).abs()+u*w.pressure.tan()/w.rise-FRAC_PI_2;
    (w.axial[0]-a).max(a-w.axial[1]).max(u.abs()-w.depth).max(flank)
}

#[test]
fn moving_balls_across_turns() {
    for (w,k) in [(Worm::default(),1.),(Worm {rise:1.4,taper:0.,ratio:-0.05,..Worm::default()},2.),
        (Worm {axial:[11.,24.],offset:21.,taper:0.04,pressure:0.24,ratio:0.03,..Worm::default()},0.5)] {
        let tool = w.tool().unwrap();
        let solid = Solid::new(&tool,0.025,k).unwrap();
        let motion = w.motion().scaled(1./k);
        let sweep = Swept::new(&solid,&motion,[TAU,0.]);
        let mut counts = [0;2];
        for i in 0..240 {
            let x = w.axial[0]-1.+(w.axial[1]-w.axial[0]+2.)*(i%13) as f64/12.;
            let (s,c) = (i as f64*2.4).sin_cos();
            let r = w.radius+x*w.taper.tan()+w.depth*((i%9) as f64/2.-2.);
            let p = [x,w.offset+r*c,w.radius+r*s];
            let ball = 0.04;
            let Some(hit) = sweep.band_clearance(p.map(|v| v/k),ball/k).unwrap() else { continue };
            counts[usize::from(hit)] += 1;
            // The centre and all six poles must admit a common pose
            // for a hit. For exclusion no pole may be covered at any time.
            let mut witness = false;
            for j in 0..=512 {
                let t = TAU*j as f64/512.;
                let mut all = true;
                for d in 0..7 {
                    let mut q = p;
                    if d < 6 { q[d/2] += if d%2 == 0 { ball } else { -ball }; }
                    let inside = rack(&w,q,t) <= 0.;
                    assert!(hit || !inside,"excluded {q:?} at {t}");
                    all &= inside;
                }
                if all { witness = true; break }
            }
            assert_eq!(hit,witness,"at {p:?}");
        }
        assert!(counts[0] > 20 && counts[1] > 20,"{counts:?}");
    }
}

#[test]
fn axial_slide_and_polar_seam() {
    use cad_kernel::trajectory::{Screw,Trajectory};
    use std::f64::consts::PI;
    let w = Worm::default();
    let solid = Solid::new(&w.tool().unwrap(),0.02,1.).unwrap();
    let slide = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:TAU});
    let sweep = Swept::new(&solid,&slide,[0.,0.125]);
    let x = 11.*PI;
    let radius = w.radius+x*w.taper.tan();
    for h in [-1e-6,1e-6] {
        let p = |r| [x,w.offset+r,w.radius+h];
        assert_eq!(sweep.band_clearance(p(-radius),0.1).unwrap(),Some(true));
        // Opposite the thread each flank holds on a different turn.
        assert_eq!(sweep.band_clearance(p(radius),0.1).unwrap(),Some(false));
        assert_eq!(sweep.band_clearance(p(0.),0.1).unwrap(),Some(false));
        assert_eq!(sweep.band_clearance(p(-radius),radius).unwrap(),None);
    }
    let other = cad_kernel::build::block([-1.;3],[1.;3]).unwrap();
    let box_solid = Solid::new(&other,0.02,1.).unwrap();
    let box_sweep = Swept::new(&box_solid,&slide,[0.,1.]);
    assert_eq!(box_sweep.band_clearance([0.;3],0.).unwrap(),None);
    assert!(box_sweep.member([0.;3]).unwrap());
}

#[test]
fn global_trim_checks_own_and_remote_poses_against_the_rack() {
    use cad_kernel::{Located,tolerance,sweeps::{GlobalTrim,sweep_surface,Visibility}};
    for w in [Worm::default(),
        Worm {axial:[12.,21.],offset:23.,rise:1.25,ratio:0.075,taper:0.043,..Worm::default()},
        Worm {axial:[12.,21.],offset:23.,rise:1.25,ratio:-0.042,taper:0.043,..Worm::default()}] {
        let tool = w.tool().unwrap();
        let located = Located::new(&tool,tolerance(tool.size()));
        let motion = w.motion();
        let roll = [0.,TAU];
        let trim = GlobalTrim::new(&tool,roll).unwrap();
        let mut counts = [0;4];
        for (i,face) in tool.faces().iter().enumerate() {
            let [lo,hi] = located.parameter_box(i);
            let domain = [0,1].map(|k| [lo[k],hi[k]]);
            let sweep = sweep_surface(&face.surface,&motion,domain,roll,4096).unwrap();
            for sheet in &sweep.sheets {
                let uv = sheet.domain().map(|[a,b]| (a+b)*0.5);
                let Some((q,side)) = trim.at(i,sheet,uv).unwrap() else { continue };
                let [u,v,t] = q.uvt;
                if !located.holds_parameters(i,[u,v]) { continue }
                assert!(rack(&w,q.point,t).abs() < 1e-10);
                let gap = if face.reversed { -q.gap_acceleration } else { q.gap_acceleration };
                match side {
                    Visibility::Exposed => {
                        counts[0] += 1;
                        assert!(gap > 0.);
                        for j in 0..=256 {
                            assert!(rack(&w,q.point,TAU*j as f64/256.) >= -1e-11);
                        }
                    }
                    Visibility::Buried {at} => {
                        counts[1] += 1;
                        assert!((0.0..=TAU).contains(&at) && rack(&w,q.point,at) < 0.);
                        if gap > 0. && (at-t).abs() > 0.1 { counts[2] += 1 }
                    }
                    Visibility::Unresolved => counts[3] += 1,
                }
            }
        }
        assert!(counts[0] > 20 && counts[1] > 20 && counts[3] < 10,"{counts:?}");
        if w.ratio == Worm::default().ratio { assert!(counts[2] > 10,"{counts:?}") }
    }
}

#[test]
fn global_trim_partitions_a_thread_flank_across_a_remote_cut() {
    use cad_kernel::{Located,tolerance,sweeps::{GlobalTrim,sweep_surface,Visibility}};
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let located = Located::new(&tool,tolerance(tool.size()));
    let trim = GlobalTrim::new(&tool,[0.,TAU]).unwrap();
    let i = 9;
    let [lo,hi] = located.parameter_box(i);
    let sweep = sweep_surface(&tool.faces()[i].surface,&w.motion(),[0,1].map(|k| [lo[k],hi[k]]),[0.,TAU],4096).unwrap();
    // Both ends are locally exposed. The earlier part of the turn
    // covers only the lower end of this line on a single time graph.
    let line = [[0.88;2],[0.218,0.247]];
    let sheet = sweep.sheets.iter().find(|s| s.parameters() == [0,1] &&
        s.cell()[2][0] <= 5.81 && s.cell()[2][1] >= 5.91 &&
        s.domain().iter().zip(line).all(|(&[l,h],[a,b])| l <= a && b <= h)).unwrap();
    let coarse = trim.partition(i,sheet,line,1).unwrap();
    assert_eq!(coarse[0].visibility,Visibility::Unresolved);
    let mut cells = trim.partition(i,sheet,line,1024).unwrap();
    cells.sort_by(|a,b| a.domain[1][0].total_cmp(&b.domain[1][0]));
    let mut last = line[1][0];
    let mut widths = [0.;3];
    for cell in &cells {
        let [a,b] = cell.domain[1];
        assert_eq!(a,last);
        last = b;
        let k = match cell.visibility {
            Visibility::Exposed => 0,Visibility::Buried {..} => 1,Visibility::Unresolved => 2,
        };
        widths[k] += b-a;
        for v in [a,0.5*(a+b),b] {
            let uv = [line[0][0],v];
            let (q,side) = trim.at(i,sheet,uv).unwrap().unwrap();
            assert!(located.holds_parameters(i,uv));
            match cell.visibility {
                Visibility::Buried {at} => assert!(rack(&w,q.point,at) < 0. && at < q.uvt[2]-1.),
                Visibility::Exposed => assert_eq!(side,Visibility::Exposed),
                Visibility::Unresolved => {}
            }
        }
    }
    assert_eq!(last,line[1][1]);
    assert!(widths[0] > 0.001 && widths[1] > 0.027 && widths[2] < 1e-6,"{widths:?}");
}
