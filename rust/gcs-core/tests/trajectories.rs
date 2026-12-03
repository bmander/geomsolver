//! **The trajectory a sweep is carried along, the kernel's** (#721 F2): a rigid motion as
//! `brep::trajectory::Trajectory` keeps its structure — a constant twist exactly, one motion seen
//! from another, a path taken at a pace, a path of pieces, and any other motion evaluated — and the
//! solver's `motion::Family` lowers to it (`Family::trajectory`). Held here: every motion of the
//! sweeps', the generation's, the mechanisms' and the paths' examples lowers to a trajectory whose
//! pose and rate are the family's at every time sampled, and whose constant twist is the one the
//! family reads where it reads one; and each kind of the structure is met. (The trajectory's own
//! properties are the kernel's suite's, `cad-kernel/tests/trajectories.rs`, #1077.)
use gcs_core::brep::trajectory::{Motion,Pace,Path,Trajectory};
use gcs_core::brep::KernelError;
use gcs_core::motion::Family;

type V = [f64;3];

/// The points a pose is probed at: about the drawings' sizes, off every axis.
const PROBES: [V;3] = [[0.;3],[31.,-17.,8.],[-5.,44.,-23.]];

fn agree(a: V,b: V,what: &str) {
    let size = 1.+b.iter().map(|x| x.abs()).fold(0.,f64::max);
    for k in 0..3 { assert!((a[k]-b[k]).abs() <= 1e-9*size,"{what}: {a:?} against {b:?}") }
}

fn same_motion(a: Motion,b: Motion,what: &str) {
    for p in PROBES {
        agree(a.point(p),b.point(p),&format!("{what}, a point"));
        agree(a.vector(p),b.vector(p),&format!("{what}, a direction"));
        agree(a.velocity(p),b.velocity(p),&format!("{what}, a velocity"));
    }
}

/// Each kind of the trajectory's structure counted in `met`, as they nest.
fn kinds(t: &Trajectory,met: &mut std::collections::BTreeMap<&'static str,usize>) {
    let mut count = |k| *met.entry(k).or_default() += 1;
    match t {
        Trajectory::Twist(_) => count("twist"),
        Trajectory::Relative {source,observer} => { count("relative"); kinds(source,met); kinds(observer,met) }
        Trajectory::Paced {path,..} => { count("paced"); kinds(path,met) }
        Trajectory::Pieces(p) => { count("pieces"); for p in p.pieces() { kinds(&p.path,met) } }
        Trajectory::General(_) => count("general"),
        Trajectory::Placed {..} => count("placed"),
    }
}

#[test]
fn a_motion_lowers_to_the_kernels_trajectory() {
    let mut met = std::collections::BTreeMap::<&str,usize>::new();
    let (mut read,mut twists) = (0,0);
    for name in fixtures::example_names() {
        if !["solid_sweeps/","generation/","mechanisms/","paths/"].iter().any(|d| name.starts_with(d)) { continue }
        let Some(e) = fixtures::example(&name) else { continue };
        // a frame along a path is read where the solve draws it on its path
        let mut sk = e.sketch.clone();
        if (0..sk.motions.len()).any(|i| Family::read(&sk,i).is_err()) {
            gcs_core::solve::solve(&mut sk,gcs_core::solve::SolveOpts::default());
        }
        for i in 0..sk.motions.len() {
            let Ok(family) = Family::read(&sk,i) else { continue };
            let lowered = family.trajectory().unwrap_or_else(|m| panic!("{name}: `{}` does not lower: {m}",family.name));
            kinds(&lowered,&mut met);
            assert_eq!(lowered.screw(),family.twist(),"{name}: `{}`'s constant twist",family.name);
            for t in [-2.1,-0.4,0.,0.3,1.,2.7,5.9] {
                let (Ok(want),got) = (family.at(t),lowered.at(t)) else { continue };
                let got = got.unwrap_or_else(|m| panic!("{name}: `{}` at {t}: {m}",family.name));
                same_motion(got,want,&format!("{name}: `{}` at {t}",family.name));
                // a constant twist's pose is `pose_at`'s to the bit (`Screw::at` reads its unit axis
                // as it is): the walk's witnesses and reaches stood where they stood before the move
                if lowered.screw().is_some() {
                    let pose = family.pose_at(t).unwrap();
                    for p in PROBES { assert_eq!(got.point(p),pose.point(p),"{name}: `{}` at {t}, a point by `pose_at`",family.name) }
                    twists += 1;
                }
                read += 1;
            }
        }
    }
    eprintln!("{read} poses; kinds met {met:?}");
    for kind in ["twist","relative","paced","general"] { assert!(met.contains_key(kind),"no {kind} met: {met:?}") }
    assert!(read > 200 && twists > 50,"{read} poses, {twists} of a constant twist");
}

/// A pace that rises and comes back over `[0, 2]`: `3 t (2 − t)`, its greatest 3 at 1.
#[derive(Debug)]
pub(crate) struct Arch;

impl Pace for Arch {
    fn jet(&self,t: f64) -> Result<[f64;2],KernelError> { Ok([3.*t*(2.-t),6.-6.*t]) }
    fn range(&self,[a,b]: [f64;2]) -> Result<[f64;2],KernelError> {
        let f = |t: f64| 3.*t*(2.-t);
        let top = if a <= 1. && 1. <= b { 3. } else { f(a).max(f(b)) };
        Ok([f(a).min(f(b)),top])
    }
}

/// A slide along `x` evaluated only, as a frame along a path is.
#[derive(Debug)]
pub(crate) struct Evaluated;

impl Path for Evaluated {
    fn at(&self,t: f64) -> Result<Motion,KernelError> { Ok(Motion::translation([2.*t,0.,0.],[2.,0.,0.]).unwrap()) }
}
