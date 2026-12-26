//! **The contact's road within the blank's reach about the motion's axis** (`brep::swept::closed`'s
//! clipped road, docs/contract/generating.md): cut from a blank under a screw, the tool clipped about
//! the axis a little past the blank, its candidates read with the clip's faces left out, the sweep
//! trimmed within a cylinder about the axis and cut from the blank — the same cut, held here to the
//! volume and area brep-bench's kernels agree on. And the meeting that region's side has with every
//! sheet the screw carries (`ssi::carried_round`): the sheet's paths of the section's crossings of
//! the cylinder, in closed form.
use cad_kernel::build::{disc,prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Carry,Curve,Frame,Surface};
use cad_kernel::blend::Blend;
use cad_kernel::nurbs::BSpline;
use cad_kernel::ssi::{intersect,Ssi};
use cad_kernel::graph::cut_from;
use cad_kernel::trajectory::{Screw,Trajectory};
use std::sync::Arc;

type V = [f64;3];

/// The section of brep-bench's `swept/spline-bar-screwed-through-rod`, in (x, z), in order round
/// the loop.
const CONTROL: [[f64;2];7] = [[3.5,0.],[4.5,-1.5],[8.,-1.5],[12.,-1.],[12.,1.],[8.,1.5],[4.5,1.5]];

/// That section in the plane y = 0 as the closed uniform cubic B-spline it is, its poles read from
/// `first` round the loop — the first three repeated after the last, on uniform knots — so its seam
/// stands where the span from pole `first` begins.
fn section(first: usize) -> BSpline {
    let poles: Vec<V> = (0..CONTROL.len()+3).map(|k| { let [x,z] = CONTROL[(k+first)%CONTROL.len()]; [x,0.,z] }).collect();
    let knots = (0..poles.len()+4).map(|k| k as f64).collect();
    BSpline::new(3,knots,poles).unwrap()
}

/// How far `p` stands from the z axis.
fn off_axis(p: V) -> f64 { p[0].hypot(p[1]) }

/// The bar screwed through the rod, as brep-bench draws it (its seam at the span from its first pole,
/// beside the rod, where its contact runs): built by the road within the rod's reach, to the volume
/// and area three kernels agree on to 1e-9 — the bar clipped about the axis, so its far end, out to 12
/// from the axis, is never swept.
#[test]
fn a_bar_screwed_through_a_rod_is_cut_within_the_rods_reach() {
    let up = [0.,0.,1.];
    let rod = prism(&disc([0.;3],up,5.),0.,20.).unwrap();
    let section = Profile {origin:[0.;3],normal:[0.,1.,0.],loops:vec![vec![ProfileEdge::Spline(Arc::new(section(0)))]],names:Vec::new()};
    let bar = prism(&section,-8.,8.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:up,ratio:1.,advance:6.});
    let tol = tolerance(rod.size().max(bar.size()));
    let cut = cut_from(&rod,&bar,&path,[-90f64.to_radians(),1350f64.to_radians()],0.01,tol)
        .unwrap_or_else(|why| panic!("the bar's sweep not cut from the rod: {why:?}"));
    cut.check(tol).unwrap();
    let volume = cad_kernel::props::volume(&cut);
    let area: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    // (brep-bench's values, the mean of three kernels agreeing to 1e-9 and 3e-10)
    let (v,a) = (1335.319592427,810.568231802);
    assert!(((volume-v)/v).abs() <= 1e-8,"volume {volume}, not {v}");
    assert!(((area-a)/a).abs() <= 1e-8,"area {area}, not {a}");
}

/// The section carried a turn and a half up a screw about z: a cylinder about z meets the sheet in
/// the paths of the section's two crossings of it, each point on the cylinder to the last few bits —
/// and as many paths as the section crosses the cylinder, counted on 4096 samples of it.
#[test]
fn a_cylinder_about_the_screw_meets_a_carried_section_in_its_paths() {
    let curve = Curve::BSpline(Arc::new(section(0)));
    let carry = Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:3.*std::f64::consts::PI,advance:9.};
    let sheet = Blend::of(curve.clone(),[3.,10.],curve.clone(),[3.,10.],carry,true);
    let sheet = Surface::Defined(Frame::about([0.;3],[0.,0.,1.]),cad_kernel::geom::DefinedSurface::new(sheet));
    for r in [4.,5.,7.25,11.] {
        let cylinder = Surface::Cylinder(Frame::about([0.;3],[0.,0.,1.]),r);
        let Ssi::Curves(paths) = intersect(&cylinder,&sheet,1e-9) else { panic!("radius {r}: no paths read") };
        let crossings = (0..4096).filter(|&k| {
            let at = |k: usize| off_axis(curve.point(3.+7.*(k%4096) as f64/4096.))-r;
            (at(k) < 0.) != (at(k+1) < 0.)
        }).count();
        assert_eq!(paths.len(),crossings,"radius {r}");
        for c in &paths {
            assert!(c.defined::<cad_kernel::blend::Iso>().is_some(),"radius {r}: a {} for a path",c.kind());
            for k in 0..=16 {
                let p = c.point(k as f64/16.);
                assert!((off_axis(p)-r).abs() <= 1e-12*(1.+r),"radius {r}: {p:?} off the cylinder by {:e}",off_axis(p)-r);
            }
        }
    }
}

/// **A ring's ends lean to hug a blank whose face is a cone** (`trim::Reach::Turned`'s `lean`, a
/// face gear's): each end the cone through its height on the axis rising `lean` per unit out — the
/// region's heights its lower end's least and upper end's greatest over its radii, a point held
/// within its radii and between its ends where it stands, and its solid the section between them
/// turned about the axis, its volume `∫ 2πρ (h₁(ρ) − h₀(ρ)) dρ` (and a sector's its share of that).
#[test]
fn a_rings_leaning_ends_bound_what_it_holds_and_its_solid() {
    use cad_kernel::swept::trim::Reach;
    let (span,lean) = ([-1.,3.],[0.2,-0.3]);
    let ring = Reach::Turned {o:[0.;3],z:[0.,0.,1.],inner:2.,r:5.,span,lean};
    let h = ring.heights().unwrap();
    assert!((h[0]-(-0.6)).abs() <= 1e-15 && (h[1]-2.4).abs() <= 1e-15,"{h:?}");
    // (at four out: the lower end at −0.2, the upper at 1.8)
    for (at,held) in [([4.,-0.19],true),([4.,-0.21],false),([4.,1.79],true),([4.,1.81],false),([1.9,0.],false),([5.1,0.],false)] {
        assert_eq!(ring.holds(at[1],at[0]),Some(held),"{at:?}");
    }
    let whole = 2.*std::f64::consts::PI*((2.*25.-125./6.)-(2.*4.-8./6.));
    let v = cad_kernel::props::volume(&ring.solid().unwrap());
    assert!((v-whole).abs() <= 1e-10*whole,"{v} against {whole}");
    let pitch = std::f64::consts::PI/3.;
    let sector = Reach::Sector {o:[0.;3],z:[0.,0.,1.],x:[1.,0.,0.],inner:2.,r:5.,span,lean,from:0.3,pitch};
    let v = cad_kernel::props::volume(&sector.solid().unwrap());
    assert!((v-whole/6.).abs() <= 1e-10*whole,"{v} against {}",whole/6.);
}

/// **A point of a swept section has its foot on it where the section runs along its own sweep**
/// (#993): a section leaving the axis' side the way the screw carries it there, so the sheet's two
/// rates are one along that side, and the walk to a foot runs down a narrow valley to it. Every point
/// of the sheet beside the corner, sought from hints a twentieth of the way out to six times it, is
/// found within 1e-11; the walk was held on the sheet's edge where the distance stands still to the
/// first order, 3.9e-6 off, and the bar above has an edge there.
#[test]
fn a_foot_is_found_where_a_section_runs_along_its_sweep() {
    use std::f64::consts::PI;
    let (r,angle,advance) = (4.,1.5*PI,9.);
    let along = [0.,angle*r,advance].map(|x| x/(angle*r).hypot(advance));
    let at = |t: f64,out: f64| -> V { [r+out,along[1]*t,along[2]*t] };
    let bend = Curve::BSpline(Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],vec![at(0.,0.),at(2.,0.),at(4.,3.)]).unwrap()));
    let carry = Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle,advance};
    let sheet = Blend::of(bend.clone(),[0.,1.],bend,[0.,1.],carry,false);
    let sheet = Surface::Defined(Frame::about([0.;3],[0.,0.,1.]),cad_kernel::geom::DefinedSurface::new(sheet));
    let mut most = (0.,[0.;2]);
    for i in 1..14 { for j in 0..16 { for (e,s) in [(0.,1.),(1.,-1.)] {
        let (u,w) = (0.5f64.powi(i),if j == 0 { 0. } else { 0.5f64.powi(j) });
        let p = sheet.point([u,e+s*w]);
        for (x,y) in [0.05,0.2,0.4,2.,6.].into_iter().flat_map(|x| [0.05,0.3,0.65,1.3,4.].map(|y| (x,y))) {
            let q = sheet.inverse_near(p,[(u*x).min(1.),e+s*(w*y).min(1.)]);
            let off = cad_kernel::space::distance(sheet.point(q),p);
            if off > most.0 { most = (off,[u,e+s*w]) }
        }
    } } }
    assert!(most.0 <= 1e-11,"{:e} off the sheet's point at {:?}",most.0,most.1);
}
