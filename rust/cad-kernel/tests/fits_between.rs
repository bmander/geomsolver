//! **A fit is measured where whole turns do not hide** (#904, `nurbs::BESIDE`). A curve fitted
//! through even samples and measured halfway between them, or at their quarters, is blind to a
//! helix whose every sample and every measure stands at one angle: a thread of sixteen turns was
//! written to STEP as a straight line of nine poles for each of its edges, said to miss by
//! nothing, and the file read as another solid or as none. Held here for whole and near-whole
//! counts of turns: the fits themselves, and a coil read back from its file.
use cad_kernel::build::{screwed,Profile,ProfileEdge};
use cad_kernel::geom::V;
use cad_kernel::nurbs::{fit_curve,fit_net};
use cad_kernel::props::volume;
use cad_kernel::step::{write,Fit};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::distance;
use std::f64::consts::TAU;

const RISE: f64 = 2.5;

/// The unit square about radius 10 and height 0 carried `turns` turns up a right-handed screw
/// about the z axis.
fn coil(turns: f64) -> Brep {
    let p: [V;4] = [[9.5,0.,-0.5],[9.5,0.,0.5],[10.5,0.,0.5],[10.5,0.,-0.5]];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:p[k],b:p[(k+1)%4]}).collect();
    let section = Profile {origin:p[0],normal:[0.,1.,0.],loops:vec![edges],names:Vec::new()};
    screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,RISE*turns).unwrap()
}

/// The coil's volume by Pappus: a unit section whose centroid goes round at radius 10.
fn wound(turns: f64) -> f64 { TAU*10.*turns }

/// The counts a fit's first samples, eight spans or four, take for no turn or a slow one, and the
/// counts beside them.
const COUNTS: [f64;10] = [8.,15.99,16.,16.01,16.5,24.,31.98,32.,40.,48.];

#[test]
fn a_helix_is_fitted_between_its_samples() {
    for turns in (1..=64).map(f64::from).chain(COUNTS) {
        let helix = |f: f64| { let a = TAU*turns*f; [10.*a.cos(),10.*a.sin(),RISE*turns*f] };
        let (fit,miss) = fit_curve(&helix,3,8,1e-4).unwrap();
        let off = (0..997).map(|k| { let f = (k as f64+0.5)/997.; distance(fit.point(f),helix(f)) }).fold(0.,f64::max);
        assert!(miss <= 1e-4 && off <= 1.1e-4,"{turns} turns: {off:e} off, said {miss:e}, in {} poles",fit.poles.len());
    }
}

/// A wall wound along either of its parameters.
#[test]
fn a_wound_wall_is_fitted_between_its_samples() {
    for turns in COUNTS {
        for along in [0,1] {
            let wall = |u: f64,v: f64| { let (t,w) = if along == 0 { (u,v) } else { (v,u) };
                let a = TAU*turns*t; [(9.+w)*a.cos(),(9.+w)*a.sin(),RISE*turns*t] };
            let (net,miss) = fit_net(&wall,3,3,8,8,1e-1).unwrap();
            let off = (0..997).map(|k| { let t = (k as f64+0.5)/997.; let uv = if along == 0 { [t,0.4] } else { [0.4,t] };
                distance(net.point(uv[0],uv[1]),wall(uv[0],uv[1])) }).fold(0.,f64::max);
            assert!(miss <= 1e-1 && off <= 1.1e-1,"{turns} turns along {along}: {off:e} off, said {miss:e}");
        }
    }
}

#[test]
fn a_coil_of_whole_turns_reads_back_from_its_file() {
    let mut wrong = Vec::new();
    for turns in [16.,16.01,40.] {
        let b = coil(turns);
        let v = volume(&b);
        assert!((v-wound(turns)).abs() < 1e-8*v,"{turns} turns: {v}");
        let text = write(&b,"coil",1e-7,Fit::Exact).unwrap_or_else(|e| panic!("{turns} turns: {e}"));
        // (past what the greatest cubic holds: refused, where it is a quintic now; read, it is long)
        if turns == 40. { continue }
        match crate::step_roundtrip::stages(&text) {
            Err((by,r,_)) => wrong.push(format!("{turns} turns: refused by {by:?}: {r}")),
            Ok(read) => { let w = volume(&read[0].brep); if (w-v).abs() > 1e-8*v { wrong.push(format!("{turns} turns: {w} read for {v}")) } }
        }
    }
    assert!(wrong.is_empty(),"{}",wrong.join("\n"));
}

/// **A ring's sheet** (`tube::faces::sheet_net`), its ring carried up a screw: read along the roll
/// at sixteen spans first, so 32 turns stand at one angle at every sample and every middle.
#[test]
fn a_wound_rings_sheet_is_fitted_between_its_samples() {
    use cad_kernel::build::torus;
    use cad_kernel::swept::rings::Ring;
    use cad_kernel::swept::tube::{faces::sheet_net,Tube};
    use cad_kernel::trajectory::{Screw,Trajectory};
    let tool = torus([10.,0.,0.],[0.,0.6,0.8],2.,0.5).unwrap();
    let ring = Ring::read(&tool).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:8.});
    for turns in [16.,31.99,32.] {
        let roll = [0.,TAU*turns];
        let tube = Tube::new(&ring,&path,roll).unwrap();
        let net = sheet_net(&tube,1.,(0.,TAU),1e-2,&[]).unwrap();
        let off = (0..997).map(|k| { let v = (k as f64+0.5)/997.;
            distance(net.point(0.3,v),tube.point(1.,TAU*0.3,roll[1]*v).unwrap().x) }).fold(0.,f64::max);
        eprintln!("{turns} turns: {off:e} off on {} × {} poles",net.poles.len(),net.poles[0].len());
        assert!(off <= 1.1e-2,"{turns} turns: {off:e} off on {} × {} poles",net.poles.len(),net.poles[0].len());
    }
}

/// **A wobble of a few bars** is lost as a wide winding is, and its miss is as small as it is: a
/// ring carried straight on while it orbits, unturned (a screw seen from a turn as fast about a line
/// beside its axis), on a circle 1.5 to 6 bars in radius. The middles read nothing of it, which
/// tells it from a fit's own error (`nurbs::wound`).
#[test]
fn a_rings_small_wobble_is_not_lost() {
    use cad_kernel::build::torus;
    use cad_kernel::swept::rings::Ring;
    use cad_kernel::swept::tube::{faces::sheet_net,Tube};
    use cad_kernel::trajectory::{Screw,Trajectory};
    let bar = 1e-2;
    let tool = torus([0.;3],[0.,0.6,0.8],2.,0.5).unwrap();
    let ring = Ring::read(&tool).unwrap();
    let roll = [0.,TAU*32.];
    for bars in [1.5,3.,6.] {
        let turn = |x: f64,advance: f64| Box::new(Trajectory::Twist(Screw {origin:[x,0.,0.],axis:[0.,0.,1.],ratio:1.,advance}));
        let path = Trajectory::Relative {source:turn(0.,8.),observer:turn(bars*bar,0.)};
        let tube = Tube::new(&ring,&path,roll).unwrap();
        let net = sheet_net(&tube,1.,(0.,TAU),bar,&[]).unwrap();
        let off = (0..997).map(|k| { let v = (k as f64+0.5)/997.;
            distance(net.point(0.3,v),tube.point(1.,TAU*0.3,roll[1]*v).unwrap().x) }).fold(0.,f64::max);
        eprintln!("a wobble of {bars} bars: {:.3} bars off on {} × {} poles",off/bar,net.poles.len(),net.poles[0].len());
        assert!(off <= 1.1*bar,"a wobble of {bars} bars: {:.3} bars off on {} × {} poles",off/bar,net.poles.len(),net.poles[0].len());
    }
}
