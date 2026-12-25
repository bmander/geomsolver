//! **Swept sheets exact** (`docs/exact-sheets-plan.md`, S1): the two runs a face family's wall is
//! read by where the tool is curved, each against its definition. A carried run is its curve posed
//! where the motion has the tool, to the stations' quintics; a contact run's every point is a point
//! of the tool's surface posed where it touches, `n · v = 0` under the motion's own twist, to the
//! rounding; both run in `s` as their points do, and their enclosures hold them.
use cad_kernel::enclose::Enclosed;
use cad_kernel::family::{pose_numbers,seed_points,solved,Across,Run,Sheet,CONTACT_SEEDS};
use cad_kernel::geom::{Curve,Frame,Surface,SurfaceDefinition};
use cad_kernel::nurbs::BSpline;
use cad_kernel::trajectory::{Screw,Trajectory,Twist};
use cad_kernel::util::interval::Iv;
use cad_kernel::util::rng::Rng;
use cad_kernel::KernelError;
use std::sync::Arc;

type V = [f64;3];

fn sub(a: V,b: V) -> V { [a[0]-b[0],a[1]-b[1],a[2]-b[2]] }
fn dot(a: V,b: V) -> f64 { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
fn cross(a: V,b: V) -> V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
fn norm(a: V) -> f64 { dot(a,a).sqrt() }

/// A worm's motion seen from its gear: a turn about the line through (0, 30, 6) along x, and a
/// thirtieth of it about z, the other way (brep-bench's tapered thread in mesh).
fn in_mesh() -> Trajectory {
    let worm = Trajectory::Twist(Screw {origin:[0.,30.,6.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
}

/// `x` of the tool where the motion has it at `s`.
fn posed(path: &Trajectory,s: f64,x: V) -> V { path.pose(s).unwrap().point(x) }

/// `x` of the world carried back into the tool at `s`.
fn unposed(path: &Trajectory,s: f64,x: V) -> V {
    let p = path.pose(s).unwrap();
    let d = sub(x,p.p);
    // the rotation's transpose
    std::array::from_fn(|i| (0..3).map(|k| p.r[k][i]*d[k]).sum())
}

/// A curve of a tool: a spline climbing about the worm's axis, as a thread's edge does.
fn edge() -> Curve {
    let poles: Vec<V> = (0..8).map(|k| { let a = 0.6*k as f64; [30.+1.2*k as f64,30.+(7.+0.1*k as f64)*a.cos(),6.+(7.+0.1*k as f64)*a.sin()] }).collect();
    let knots = vec![0.,0.,0.,0.,0.2,0.4,0.6,0.8,1.,1.,1.,1.];
    Curve::BSpline(Arc::new(BSpline::of(3,knots,poles,None,false)))
}

/// The wall's point and its partials at `(u, s)`.
fn read(w: &Sheet,uv: [f64;2]) -> (V,V,V) { SurfaceDefinition::d1(w,uv) }

/// The pose's numbers at `s`.
fn pose(path: &Trajectory,s: f64) -> Vec<f64> { let p = path.pose(s).unwrap(); pose_numbers(p.r,p.p).to_vec() }

/// The run's sheet over `[0, roll]` of `in_mesh`, its numbers read by `numbers`.
fn sheet(run: Run,roll: f64,numbers: &dyn Fn(f64) -> Result<Vec<f64>,KernelError>) -> Sheet {
    solved(&[run],&|s| Ok::<_,KernelError>(vec![numbers(s)?]),[0.,roll],1e-11,&[],4).unwrap().remove(0)
}

/// The nearest-point search on a rail must use its own station grid,
/// including after moving a wall whose two end grids have been read.
#[test]
fn rails_keep_their_own_starts_and_read_only_the_rates_asked_for() {
    use cad_kernel::{family::Rail,geom::Rigid};
    let wall = Arc::new(sheet(Run::Line,5.,&|s| Ok(vec![s,s.sin(),0.,5.-s,s.cos(),2.])));
    let shift = Rigid {t:[10.,-2.,3.],..Rigid::identity()};
    for u in [0.,1.,0.3,0.] {
        let rail = Rail::curve(wall.clone(),u);
        for s in [0.,0.3,1.8,3.9,5.] {
            let (p,_,d) = read(&wall,[u,s]);
            assert_eq!(rail.point(s),p);
            assert_eq!(rail.d1(s),(p,d));
            assert!((rail.inverse(p)-s).abs() < 1e-10);
        }
        let moved = rail.moved(&shift);
        for s in [0.4,2.2,4.7] {
            assert!((moved.inverse(shift.point(rail.point(s)))-s).abs() < 1e-10);
        }
    }
}

/// **A carried run is its curve posed** where the motion has the tool, to the stations' quintics,
/// and its rate in `s` is its points' — over a roll of a turn and a half.
#[test]
fn a_carried_run_is_its_curve_posed() {
    let path = in_mesh();
    let c = edge();
    let w = sheet(Run::Carried(c.clone()),9.,&|s| Ok([pose(&path,s),vec![0.,1.]].concat()));
    let mut rng = Rng::new(1);
    let mut worst = (0f64,0f64);
    for _ in 0..400 {
        let (u,s) = (rng.uniform(0.,1.),rng.uniform(0.,9.));
        let (x,du,ds) = read(&w,[u,s]);
        worst.0 = worst.0.max(norm(sub(x,posed(&path,s,c.point(u)))));
        let h = 1e-6;
        let fd = sub(posed(&path,s+h,c.point(u)),posed(&path,s-h,c.point(u))).map(|x| x/(2.*h));
        worst.1 = worst.1.max(norm(sub(ds,fd))/norm(fd).max(1.));
        let fu = sub(posed(&path,s,c.point(u+h)),posed(&path,s,c.point(u-h))).map(|x| x/(2.*h));
        assert!(norm(sub(du,fu)) <= 1e-6*norm(fu).max(1.),"∂/∂u at ({u}, {s}): {du:?} against {fu:?}");
    }
    assert!(worst.0 <= 1e-9,"a carried run stands {:e} off its curve posed",worst.0);
    assert!(worst.1 <= 1e-6,"a carried run's rate in s stands {:e} off its points'",worst.1);
}

/// A strip of a cylinder about the tool's own z axis: along its angle, across its height.
fn strip() -> Across {
    let side = |v: f64| {
        let pts: Vec<V> = (0..=8).map(|k| [-2.+0.5*k as f64,v,0.]).collect();
        let ts: Vec<f64> = pts.iter().map(|p| p[0]).collect();
        (cad_kernel::nurbs::interpolate(&pts,&ts,3).unwrap(),[-2.,2.])
    };
    let frame = Frame::new([35.,30.,6.],[0.,0.,1.],[1.,0.,0.]);
    Across {surface:Surface::Cylinder(frame,4.),along:0,sides:[side(-3.),side(3.)]}
}

/// A contact run's numbers at `s`: the pose, the body twist, the section across the whole strip,
/// and its seeds, each root marched to from the last — the first from where the contact on the
/// strip's first side stands over the roll (about −0.5: the cylinder's other contact, half a turn
/// round, is as near `a = 0` at some instants, and a seed taken there jumps from one to the other).
fn contact_numbers(path: &Trajectory,across: &Across,seeds: usize,s: f64) -> Result<Vec<f64>,KernelError> {
    let w = Twist::body(path.at(s)?);
    let (mut a,mut t) = (-0.5,0.);
    let mut found = Vec::new();
    for u in seed_points(seeds) {
        // (marched to each line in steps of a sixty-fourth across, so no step leaves the root's
        // basin for its twin's)
        while t < u { t = (t+1./64.).min(u); a = across.root(t,w.omega,w.v0,a); }
        a = across.root(u,w.omega,w.v0,a);
        found.push(a);
    }
    let p = pose(path,s);
    let out = cad_kernel::family::contact_numbers(across,std::array::from_fn(|k| p[k]),w.omega,w.v0,[0.,1.],&found);
    Ok(out)
}

/// A contact's wall over one unit of the roll, on no net: the strip's in mesh.
pub(crate) fn contact_wall() -> Sheet {
    let (path,across) = (in_mesh(),strip());
    sheet(Run::Contact(Arc::new(across.clone())),1.,&|s| contact_numbers(&path,&across,9,s))
}

/// **A contact run's every point touches**: posed back into the tool where the motion has it, it
/// lies on the tool's surface and its normal stands square to the motion's own velocity there, to
/// the rounding — the root polished on its line, not the seeds' polynomial — and its rates in `u`
/// and in `s` are its points'.
#[test]
fn a_contact_run_touches_to_its_rounding() {
    let path = in_mesh();
    let across = strip();
    let surface = across.surface.clone();
    let w = sheet(Run::Contact(Arc::new(across.clone())),1.,&|s| contact_numbers(&path,&across,9,s));
    let mut rng = Rng::new(2);
    let (mut off,mut slip,mut rate) = (0f64,0f64,0f64);
    for _ in 0..300 {
        let (u,s) = (rng.uniform(0.,1.),rng.uniform(0.,1.));
        let (x,du,ds) = read(&w,[u,s]);
        let q = unposed(&path,s,x);
        let uv = surface.inverse(q);
        let (p,su,sv) = surface.d1(uv);
        off = off.max(norm(sub(p,q)));
        let n = cross(su,sv);
        let v = Twist::body(path.at(s).unwrap()).velocity(q);
        slip = slip.max(dot(n,v).abs()/(norm(n)*norm(v)));
        let h = 1e-6;
        let fs = sub(read(&w,[u,s+h]).0,read(&w,[u,s-h]).0).map(|x| x/(2.*h));
        let fu = sub(read(&w,[u+h,s]).0,read(&w,[u-h,s]).0).map(|x| x/(2.*h));
        rate = rate.max(norm(sub(ds,fs))/norm(fs).max(1.)).max(norm(sub(du,fu))/norm(fu).max(1.));
    }
    assert!(off <= 1e-9,"a contact run stands {off:e} off its tool posed");
    assert!(slip <= 1e-9,"a contact run's points slip: n · v at {slip:e} of |n| |v|");
    assert!(rate <= 1e-6,"a contact run's rates stand {rate:e} off its points'");
    // (its seeds held loosely, its points polished: the run is the same whatever its seeds' count)
    let coarse = sheet(Run::Contact(Arc::new(across.clone())),1.,&|s| contact_numbers(&path,&across,5,s));
    for k in 0..=20 {
        let (u,s) = (k as f64/20.,0.37);
        let d = norm(sub(read(&coarse,[u,s]).0,read(&w,[u,s]).0));
        assert!(d <= 1e-9,"two contact runs of one strip part by {d:e} at ({u}, {s})");
    }
    assert!(w.nodes[0].len() == CONTACT_SEEDS+9);
}

/// **A posed run's enclosure holds it**: over random boxes of `(u, s)`, every sample's point lies in
/// the enclosure of its box and its rates too, the enclosure proved.
#[test]
fn a_posed_run_is_held_by_its_enclosure() {
    let path = in_mesh();
    let across = strip();
    let carried = sheet(Run::Carried(edge()),3.,&|s| Ok([pose(&path,s),vec![0.,1.]].concat()));
    // (as many seeds as hold the root within a millionth of the strip's way: 33 here, the miss
    // falling from 3e-2 of it at 9 seeds to 2e-6 at 33)
    let contact = sheet(Run::Contact(Arc::new(across.clone())),1.,&|s| contact_numbers(&path,&across,33,s));
    let mut rng = Rng::new(3);
    let holds = |iv: Iv,x: f64| iv.lo()-1e-9*(1.+x.abs()) <= x && x <= iv.hi()+1e-9*(1.+x.abs());
    for (what,w,roll) in [("carried",&carried,3.),("contact",&contact,1.)] {
        for _ in 0..60 {
            // (boxes from the whole sheet down to a 1/256 of it a side, as a search halves them)
            let size = 0.5f64.powi(rng.uniform(0.,8.) as i32);
            let (u0,s0) = (rng.uniform(0.,1.-size),rng.uniform(0.,roll*(1.-size)));
            let (u1,s1) = (u0+size,s0+roll*size);
            let e = Enclosed::enclose(w,[[u0,u1],[s0,s1]]);
            assert!(e.proved,"a {what} run's enclosure over a box {size} of the sheet a side: not proved");
            let mut spread = [(f64::INFINITY,f64::NEG_INFINITY);3];
            for i in 0..=4 {
                for j in 0..=4 {
                    let (u,s) = (u0+(u1-u0)*i as f64/4.,s0+(s1-s0)*j as f64/4.);
                    let (x,du,ds) = read(&w,[u,s]);
                    assert!((0..3).all(|k| holds(e.at[k],x[k])),"a {what} run at ({u}, {s}), {x:?}, outside {:?}",e.at);
                    assert!((0..3).all(|k| holds(e.d[0][k],du[k]) && holds(e.d[1][k],ds[k])),"a {what} run's rates at ({u}, {s}) outside");
                    for k in 0..3 { spread[k] = (spread[k].0.min(x[k]),spread[k].1.max(x[k])) }
                }
            }
            // (and near it: what a certified search prunes by)
            let width = (0..3).map(|k| e.at[k].hi()-e.at[k].lo()).fold(0.,f64::max);
            let seen = (0..3).map(|k| spread[k].1-spread[k].0).fold(0.,f64::max);
            // (its points over the box seen at 25 of them, so the ratio overstates it)
            let most = if size <= 1./64. { 1.5 } else { 4. };
            assert!(width <= most*seen+1e-6,"a {what} run's enclosure {width:e} wide about points {seen:e} apart, over a box {size} \
                of the sheet a side");
            // (its box over the stretch holds it too)
            let (lo,hi) = SurfaceDefinition::bounds(w,[[u0,u1],[s0,s1]]);
            let x = read(&w,[0.5*(u0+u1),0.5*(s0+s1)]).0;
            assert!((0..3).all(|k| lo[k]-1e-9 <= x[k] && x[k] <= hi[k]+1e-9),"a {what} run's box misses its point");
        }
    }
}


/// **A contact's wall is enclosed with a proof** (#814): over boxes from a millionth of the wall to
/// a quarter, its enclosure is proved — the root enclosed from the contact's own equation, no measured
/// miss of a series — holds the wall's points and both its rates, and is no more than half as wide
/// again as what the wall spans over it.
#[test]
fn a_contacts_wall_is_enclosed_with_a_proof() {
    let w = contact_wall();
    let mut rng = Rng::new(814);
    for size in [1e-6,1e-3,1e-2,3e-2,0.1,0.25] {
        let (mut proved,mut loose) = (0,0f64);
        for _ in 0..60 {
            let (u,s) = (rng.uniform(0.,1.-size),rng.uniform(0.,1.-size));
            let e = Enclosed::<2>::enclose(&w,[[u,u+size],[s,s+size]]);
            proved += e.proved as usize;
            let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
            for i in 0..=4 { for j in 0..=4 {
                let uv = [u+size*i as f64/4.,s+size*j as f64/4.];
                let (x,du,ds) = read(&w,uv);
                for (k,(iv,v)) in e.at.iter().chain(e.d.iter().flatten()).zip(x.iter().chain(&du).chain(&ds)).enumerate() {
                    let by = 1e-9*(1.+v.abs());
                    assert!(iv.lo()-by <= *v && *v <= iv.hi()+by,"box {size} at {uv:?}, {k}: {v} outside {iv:?}");
                }
                for k in 0..3 { lo[k] = lo[k].min(x[k]); hi[k] = hi[k].max(x[k]); }
            } }
            let across = |f: &dyn Fn(usize) -> f64| (0..3).map(f).fold(0f64,f64::max);
            loose = loose.max(across(&|k| e.at[k].hi()-e.at[k].lo())/across(&|k| hi[k]-lo[k]));
        }
        assert_eq!(proved,60,"boxes of {size} proved");
        assert!(loose < 1.5,"boxes of {size}: {loose} times the span");
    }
}

/// **A line across a contact's wall is read with a proof** (#814): forty lines through its points,
/// square to it or at a slant, each search counted proved and its crossing at the point — over a
/// wall of 9 seeds, whose series' miss kept some of them refused and the rest measured, and of 129,
/// as a sweep's roads seed theirs.
#[test]
fn a_line_across_a_contacts_wall_is_read_with_a_proof() {
    use cad_kernel::geom::{Curve,DefinedSurface};
    use cad_kernel::query::{curve_surface,Meets};
    use cad_kernel::util::meter::{within,Budget,Meter};
    let (path,across) = (in_mesh(),strip());
    for seeds in [9,129] {
        let w = sheet(Run::Contact(Arc::new(across.clone())),1.,&|s| contact_numbers(&path,&across,seeds,s));
        let wall = Surface::Defined(Frame::WORLD,DefinedSurface::new(w.clone()));
        let m = Meter::new(Budget::UNLIMITED);
        let mut rng = Rng::new(815);
        within(&m,|| for _ in 0..40 {
            let uv = [rng.uniform(0.05,0.95),rng.uniform(0.05,0.95)];
            let (x,du,ds) = read(&w,uv);
            let n = cross(du,ds);
            let slant = rng.uniform(-0.5,0.5);
            let d: V = std::array::from_fn(|k| n[k]/norm(n)+slant*du[k]/norm(du));
            let l = norm(d);
            let d = d.map(|x| x/l);
            let line = Curve::Line {p:sub(x,d),d};
            let Meets::At(at) = curve_surface(&line,[0.,2.],&wall,1e-7) else { panic!("{seeds} seeds, {uv:?}: no reading") };
            let off = at.iter().map(|r| (r.0-1.).abs()).fold(1.,f64::min);
            assert!(off <= 1e-7,"{seeds} seeds, {uv:?}: the crossing {off:e} off its point");
        });
        assert_eq!(m.crossings("line","family"),[40,0],"{seeds} seeds, proved and measured");
    }
}
