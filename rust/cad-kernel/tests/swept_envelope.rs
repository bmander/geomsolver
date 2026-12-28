//! Contact geometry measured independently of the interval subdivision.
use cad_kernel::{Frame,Rigid,Screw,Surface,Trajectory,V};
use cad_kernel::sweeps::{ContactSheet,sweep_surface};
use cad_kernel::util::space::{distance,dot,norm,scale,sub};
use std::f64::consts::{TAU,PI};

#[path = "../examples/support/worm.rs"]
mod worm;

fn plane(r: f64) -> Surface {
    Surface::Plane(Frame::new([r,0.,0.],[1.,0.,0.],[0.,1.,0.]))
}

fn spin() -> Trajectory {
    Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.})
}

fn drifting() -> Trajectory {
    let observer = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:TAU});
    Trajectory::Relative {source:Box::new(spin()),observer:Box::new(observer)}
}

fn check_derivatives(sheet: &ContactSheet,x: [f64;2]) {
    let at = |x| sheet.at(x).unwrap().unwrap();
    let q = at(x);
    if let Some([lo,hi]) = sheet.area_range() {
        assert!(lo <= q.area_ratio && q.area_ratio <= hi,"{lo} {:?} {hi}",q.area_ratio);
    }
    for i in 0..2 {
        let h = 1e-5*(sheet.domain()[i][1]-sheet.domain()[i][0]);
        let sample = |step| { let mut p = x; p[i] += step; at(p).point };
        let d = scale(sub(sample(h),sample(-h)),0.5/h);
        assert!(distance(d,q.derivatives[i]) < 2e-6*(1.+norm(d)),"{q:?}, difference {d:?}");
        assert!(dot(q.normal,q.derivatives[i]).abs() < 1e-9*(1.+norm(d)));
    }
}

#[test]
fn a_turning_plane_gives_a_native_cylinder_and_detects_collapse() {
    // S=(r,u,v). Contact is u=0 for every t, so no function t(u,v)
    // could represent this surface.
    let domain = [[-1.,1.],[-2.,2.]];
    let roll = [0.,TAU];
    for r in [0.,2.] {
        let sweep = sweep_surface(&plane(r),&spin(),domain,roll,64).unwrap();
        assert!(sweep.unresolved.is_empty());
        assert_eq!(sweep.sheets.len(),1);
        let sheet = &sweep.sheets[0];
        assert_eq!(sheet.parameters(),[1,2]);
        let q = sheet.at([1.,PI/2.]).unwrap().unwrap();
        assert!(distance(q.point,[0.,r,1.]) < 1e-12);
        assert!((q.area_ratio+r).abs() < 1e-12);
        let [lo,hi] = sheet.area_range().unwrap();
        assert!(lo <= q.area_ratio && q.area_ratio <= hi);
        assert!((q.gap_acceleration+r).abs() < 1e-12);
        assert_eq!(sheet.locally_buried(false),r > 0.);
        assert!(!sheet.locally_buried(true));
        if r == 0. { continue }
        assert!(hi < 0.);
        check_derivatives(sheet,[0.4,0.9]);
        let patch = sheet.patch([[-1.,1.],[0.5,1.1]]).unwrap();
        assert!(matches!(patch,Surface::Defined(..)));
        let x = [0.3,0.8];
        let p = patch.point(x);
        let y = patch.inverse(p);
        assert!((x[0]-y[0]).abs()+(x[1]-y[1]).abs() < 1e-10);
        let m = Rigid::turn([4.,1.,2.],[0.,1.,0.],0.72);
        let moved = patch.moved(&m);
        assert!(distance(moved.point(x),m.point(p)) < 1e-12);
        let Surface::Defined(_,d) = moved else { panic!() };
        let box2 = d.enclose(d.domain());
        assert!(box2.proved && box2.bounded());
        for i in 0..=10 {
            let (p,a,b) = d.d1([0.2*i as f64-1.,0.5+0.06*i as f64]);
            for (v,range) in [(p,box2.at),(a,box2.d[0]),(b,box2.d[1])] {
                assert!(range.into_iter().zip(v).all(|(l,x)| l.lo() <= x && x <= l.hi()));
            }
        }
    }
}

fn roots(sheets: &[ContactSheet],uvt: V) -> usize {
    let mut found = 0;
    for sheet in sheets {
        let key = sheet.parameters().map(|k| uvt[k]);
        if let Some(p) = sheet.at(key).unwrap() {
            if distance(uvt,p.uvt) < 1e-9 { found += 1 }
        }
    }
    found
}

#[test]
fn a_translating_observer_gives_every_winding_of_the_contact_time() {
    // g=-u-cos(t). For |u| < 1 two roots per revolution.
    let face = plane(2.);
    let path = drifting();
    let uv = [[-0.1,0.1],[-1.,1.]];
    let roll = [2.*TAU,0.];
    let all = sweep_surface(&face,&path,uv,roll,512).unwrap();
    assert!(all.unresolved.is_empty());
    let forward = sweep_surface(&face,&path,uv,[0.,2.*TAU],512).unwrap();
    assert_eq!(all.sheets,forward.sheets);
    for u in [-0.08f64,0.03,0.09] {
        let t = (-u).acos();
        for z in [t,TAU-t,TAU+t,2.*TAU-t] {
            assert_eq!(roots(&all.sheets,[u,0.29,z]),1);
        }
    }
    let one = sweep_surface(&face,&path,uv,[1.3,1.9],32).unwrap();
    let sheet = &one.sheets[0];
    assert_eq!(sheet.parameters(),[0,1]);
    check_derivatives(sheet,[0.06,0.25]);
    assert!(sheet.at([0.2,0.]).unwrap().is_none());
    assert!(sheet.patch(uv).is_ok());
    // At the upper time bound the root leaves this rectangle.
    let part = sweep_surface(&face,&path,uv,[1.1,PI/2.],32).unwrap();
    let clipped = &part.sheets[0];
    assert_eq!(clipped.parameters(),[0,1]);
    assert!(clipped.at([-0.05,0.]).unwrap().is_some());
    assert!(clipped.at([0.05,0.]).unwrap().is_none());
    assert!(clipped.patch(uv).is_err());
}

#[test]
fn a_limited_search_keeps_singular_boxes_and_rejects_invalid_inputs() {
    let plane = Surface::Plane(Frame::about([0.;3],[0.,0.,1.]));
    let uv = [[0.,1.];2];
    let all = sweep_surface(&plane,&spin(),uv,[0.,1.],1).unwrap();
    assert!(all.sheets.is_empty());
    assert!(!all.unresolved.is_empty());
    assert!(sweep_surface(&plane,&spin(),uv,[0.,1.],0).is_err());
    assert!(sweep_surface(&plane,&spin(),uv,[0.,f64::NAN],32).is_err());
    let slide = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:TAU});
    let none = sweep_surface(&plane,&slide,uv,[0.,1.],4).unwrap();
    assert!(none.sheets.is_empty() && none.unresolved.is_empty());
}

#[test]
fn every_worm_face_covers_the_closed_form_contact_times() {
    use cad_kernel::{Located,tolerance,swept::generating::Chart};
    for w in [worm::Worm::default(),
        worm::Worm {axial:[12.,21.],offset:23.,rise:1.25,ratio:0.075,taper:0.043,..Default::default()},
        worm::Worm {axial:[12.,21.],offset:23.,rise:1.25,ratio:-0.042,taper:0.043,..Default::default()}] {
        let tool = w.tool().unwrap();
        let located = Located::new(&tool,tolerance(tool.size()));
        let path = w.motion();
        let roll = [0.,TAU];
        let times = Chart::new(&path,roll).unwrap();
        let mut samples = 0;
        let mut partials = [0;3];
        let mut patch = false;
        for (i,face) in tool.faces().iter().enumerate() {
            let [lo,hi] = located.parameter_box(i);
            let domain = [0,1].map(|k| [lo[k],hi[k]]);
            let sweep = sweep_surface(&face.surface,&path,domain,roll,4096).unwrap();
            assert!(sweep.unresolved.is_empty(),"face {i}: {} unresolved",sweep.unresolved.len());
            // Independent trigonometric solve at fixed source parameters.
            // The charts may instead solve for a source coordinate.
            for a in [0.13,0.37,0.74,0.91] { for b in [0.17,0.31,0.61,0.87] {
                let uv = [0,1].map(|k| lo[k]+[a,b][k]*(hi[k]-lo[k]));
                if !located.holds_parameters(i,uv) { continue }
                let p = face.surface.point(uv);
                let n = face.surface.normal(uv).unwrap();
                for t in times.at_point_normal(p,n,roll,1e-10).unwrap() {
                    let q = [uv[0],uv[1],t.root.time];
                    assert_eq!(roots(&sweep.sheets,q),1,"face {i}, {q:?}");
                    samples += 1;
                }
            } }
            // (each chart at its middle and eight places round it: how the domain is cut turns on its
            // last digits, and one chart's middle alone can stand on the face or off it by them)
            let places = [0.5,0.2,0.8].map(|a| [0.5,0.2,0.8].map(|b| [a,b]));
            for (sheet,at) in sweep.sheets.iter().flat_map(|s| places.iter().flatten().map(move |at| (s,at))) {
                let x = [0,1].map(|k| { let [a,b] = sheet.domain()[k]; a+at[k]*(b-a) });
                let Some(q) = sheet.at(x).unwrap() else { continue };
                let [u,v,t] = q.uvt;
                if !located.holds_parameters(i,[u,v]) { continue }
                let m = path.at(t).unwrap();
                let p = face.surface.point([u,v]);
                assert!(distance(m.point(p),q.point) < 1e-10);
                assert!(dot(m.velocity(p),q.normal).abs() < 1e-10);
                let pivot = 3-sheet.parameters().iter().sum::<usize>();
                if partials[pivot] < 3 { check_derivatives(sheet,x); partials[pivot] += 1 }
                if !patch && matches!(face.surface,Surface::Defined(..)) {
                    let inner = [0,1].map(|k| { let [a,b] = sheet.domain()[k]; [x[k]-0.02*(b-a),x[k]+0.02*(b-a)] });
                    if let Ok(s) = sheet.patch(inner) {
                        assert!(matches!(s,Surface::Defined(..)));
                        assert!(distance(s.point(x),q.point) < 1e-10);
                        patch = true;
                    }
                }
            }
        }
        assert!(samples > 100 && partials[2] > 0,"{samples} {partials:?}");
        // Reversing the observer can leave both flanks entirely
        // clear of contact. The two forward cases require all charts.
        if w.ratio > 0. { assert!(patch && partials.iter().all(|&n| n > 0),"{partials:?}") }
    }
}

#[test]
fn global_trim_separates_the_inner_and_outer_walls_of_a_turning_block() {
    use cad_kernel::sweeps::{GlobalTrim,Visibility};
    let tool = cad_kernel::build::block([2.,-2.,-1.],[4.,2.,1.]).unwrap();
    let roll = [0.,0.5];
    let trim = GlobalTrim::new(&tool,[0.5,0.]).unwrap();
    let mut checked = 0;
    for (i,f) in tool.faces().iter().enumerate() {
        let Surface::Plane(frame) = f.surface else { unreachable!() };
        if frame.z[0].abs() < 0.99 { continue }
        let r = frame.o[0];
        let centre = frame.local([r,0.,0.]);
        let uv = [0,1].map(|k| [centre[k]-0.25,centre[k]+0.25]);
        let sweep = sweep_surface(&f.surface,&spin(),uv,roll,16).unwrap();
        assert_eq!(sweep.sheets.len(),1);
        let s = &sweep.sheets[0];
        let centre = s.domain().map(|[l,h]| (l+h)*0.5);
        let (q,side) = trim.at(i,s,centre).unwrap().unwrap();
        let region = centre.map(|x| [x-0.001,x+0.001]);
        let cells = trim.partition(i,s,region,4).unwrap();
        assert_eq!(cells.len(),1);
        if r == 2. {
            assert_eq!(side,Visibility::Exposed);
            assert_eq!(cells[0].visibility,Visibility::Exposed);
            // A repeated contact one turn later precludes strict exposure.
            let again = GlobalTrim::new(&tool,[0.,TAU+0.5]).unwrap();
            assert_eq!(again.at(i,s,centre).unwrap().unwrap().1,Visibility::Unresolved);
        } else {
            for result in [side,cells[0].visibility] {
                let Visibility::Buried {at} = result else { panic!("{result:?}") };
                let [x,y,z] = spin().at(at).unwrap().inverse().point(q.point);
                assert!(2. < x && x < 4. && y.abs() < 2. && z.abs() < 1.);
            }
        }
        assert!(trim.at(100,s,centre).is_err());
        assert!(trim.partition(i,s,region,0).is_err());
        assert!(GlobalTrim::new(&tool,[0.,0.1]).unwrap().at(i,s,centre).is_err());
        checked += 1;
    }
    assert_eq!(checked,2);
    assert!(GlobalTrim::new(&tool,[0.,f64::NAN]).is_err());
}

/// `F″` at every contact of `surface` (its normal outward) over a grid of `n` a way and the roll read
/// `n` times: where `n · v` changes sign along `v` between two of the grid's, the contact found
/// between, and the least of `F″` there.
fn least_second_rate(surface: &Surface,path: &Trajectory,domain: [[f64;2];2],roll: [f64;2],n: usize) -> f64 {
    use cad_kernel::swept::smooth::second_rate;
    use cad_kernel::trajectory::Twist;
    use cad_kernel::util::space::cross;
    let along = |[a,b]: [f64;2],i: usize| a+(b-a)*i as f64/n as f64;
    let mut least = f64::INFINITY;
    for k in 0..=n {
        let t = along(roll,k);
        let at = |t: f64| Twist::body(path.at(t).unwrap());
        let h = 1e-5;
        let (w,x,y) = (at(t),at(t+h),at(t-h));
        let dw = Twist {omega:scale(sub(x.omega,y.omega),0.5/h),v0:scale(sub(x.v0,y.v0),0.5/h)};
        let g = |uv: [f64;2]| { let (p,a,b) = surface.d1(uv); dot(cross(a,b),w.velocity(p)) };
        for i in 0..=n { for j in 0..n {
            let (u,mut lo,mut hi) = (along(domain[0],i),along(domain[1],j),along(domain[1],j+1));
            let below = g([u,lo]) < 0.;
            if below == (g([u,hi]) < 0.) { continue }
            for _ in 0..50 { let m = 0.5*(lo+hi); if (g([u,m]) < 0.) == below { lo = m } else { hi = m } }
            least = least.min(second_rate(surface,[u,0.5*(lo+hi)],&w,&dw).unwrap().0);
        } }
    }
    least
}

/// **No fold is proved, and a fold is shown** (#1119 §2, `unfolded::folds`): a ring slid along a line
/// leaning from its axis, its sheet folding past the lean where its hole's near side turns under —
/// and a ring turned about a line it stands off, seen from another turn. At each the answer is the
/// least `F″` over a dense reading of the contact: no fold where that is above nought, and where it
/// is less a contact whose `F″` is, read again there. Asked with one box it answers neither.
#[test]
fn a_sweep_is_proved_to_have_no_fold_or_shown_one() {
    use cad_kernel::swept::envelope::unfolded::{folds,Folds};
    let ring = Surface::Torus(Frame::WORLD,3.,1.);
    let whole = [[0.,TAU],[0.,TAU]];
    let slide = |lean: f64| Trajectory::Twist(Screw {origin:[0.;3],axis:[lean.sin(),0.,lean.cos()],ratio:0.,advance:TAU});
    let turn = |origin,axis,ratio| Box::new(Trajectory::Twist(Screw {origin,axis,ratio,advance:0.}));
    let seen = |off: f64| Trajectory::Relative {source:turn([off,0.,0.],[0.,1.,0.],1.),observer:turn([0.,20.,0.],[0.,0.6,0.8],0.3)};
    let (mut none,mut past) = (0,0);
    let cases: Vec<(String,Trajectory)> = [5f64,20.,35.,45.,60.,80.].map(|d| (format!("slid at {d}°"),slide(d.to_radians()))).into_iter()
        .chain([30.,12.,2.].map(|off| (format!("turned {off} off"),seen(off)))).collect();
    for (name,path) in cases {
        let least = least_second_rate(&ring,&path,whole,[0.,0.5],60);
        assert!(least.abs() > 1e-3,"{name}: the premise, {least} too near a fold's birth to say");
        let found = folds(&ring,&path,whole,[0.,0.5],false,200_000).unwrap();
        eprintln!("{name}: the least {least:.4}, {}",match &found { Folds::None => "no fold".into(),Folds::Past {uvt,rate} => format!("past a fold at {uvt:?}, {rate:.4}"),Folds::Undecided(left) => format!("{} boxes undecided",left.len()) });
        match found {
            Folds::None => { assert!(least > 0.,"{name}: proved of no fold, and `F″` is {least}"); none += 1 }
            Folds::Past {uvt:[u,v,t],rate} => {
                assert!(least < 0. && rate < 0.,"{name}: shown a fold, and `F″` is {least} at the least");
                let w = cad_kernel::trajectory::Twist::body(path.at(t).unwrap());
                let (p,a,b) = ring.d1([u,v]);
                assert!(dot(cad_kernel::util::space::cross(a,b),w.velocity(p)).abs() <= 1e-9*norm(a)*norm(b)*norm(w.velocity(p)),"{name}: no contact there");
                past += 1
            }
            Folds::Undecided(left) => panic!("{name}: {} boxes undecided, the first {:?}",left.len(),left[0]),
        }
        // (the tool on the ring's other side, all the space but it: its contact is past a fold
        // wherever the ring's is short of one)
        assert!(matches!(folds(&ring,&path,whole,[0.,0.5],true,200_000).unwrap(),Folds::Past {rate,..} if rate < 0.),"{name}: turned inside out");
        assert!(matches!(folds(&ring,&path,whole,[0.,0.5],false,1).unwrap(),Folds::Undecided(_) | Folds::Past {..}),"{name}: proved by one box");
    }
    assert!(none >= 3 && past >= 3,"{none} proved of no fold, {past} shown one");
    // a plane sliding in itself: `n · v` and `F″` nought all over it, never said to have no fold
    let flat = Surface::Plane(Frame::WORLD);
    let still = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:TAU});
    assert!(matches!(folds(&flat,&still,[[-1.,1.],[-1.,1.]],[0.,1.],false,64).unwrap(),Folds::Undecided(_)));
}
