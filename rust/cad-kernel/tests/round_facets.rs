//! **A face bent both ways is meshed near the count its sag needs** (#1907,
//! `contract/meshing.md`).
use cad_kernel::build::{self,Profile,ProfileEdge};
use cad_kernel::geom::Frame;
use cad_kernel::topo::Brep;
use cad_kernel::mesh;

/// A disc of radius 30 and height 40, its top edge rounded at 4: the issue's part.
fn rounded_disc() -> Brep {
    let line = |a: [f64;3],b: [f64;3]| ProfileEdge::Line {a,b};
    // the section in the plane y = 0, the round's quarter about (26, 0, 36)
    let frame = Frame::new([26.,0.,36.],[0.,-1.,0.],[1.,0.,0.]);
    let round = ProfileEdge::Arc {frame,r:4.,span:Some([0.,0.25*std::f64::consts::TAU])};
    let section = Profile {origin:[0.;3],normal:[0.,-1.,0.],names:vec![],loops:vec![vec![
        line([0.;3],[30.,0.,0.]),line([30.,0.,0.],[30.,0.,36.]),round,line([26.,0.,40.],[0.,0.,40.]),line([0.,0.,40.],[0.;3])]]};
    build::revolve(&section,[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// The fewest facets that keep within `bar` of a convex piece of a surface of revolution, for small
/// bars: a facet inscribed in it covers no more than `2.598 bar` of `∫ √(κ₁κ₂) dA`, the equilateral
/// one in the metric the curvatures make. A meridian of radius `r` about a centre `out` from the
/// axis, from the angle `a` to `b` off the equator.
fn fewest(r: f64,out: f64,[a,b]: [f64;2],bar: f64) -> f64 {
    let n = 2000;
    let h = (b-a)/n as f64;
    let whole: f64 = (0..n).map(|i| {
        let c = (a+(i as f64+0.5)*h).cos();
        (c*r*(out+r*c)).max(0.).sqrt()*h
    }).sum();
    std::f64::consts::TAU*whole/(0.75*3_f64.sqrt()*2.*bar)
}

/// **A round's facets are within twice the fewest its sag allows**, and it sags no more than it was
/// asked and closes: a quarter turn about the edge of a disc, 4.3 times the fewest before a face's
/// facets were drawn out along its lesser curvature and laid at the size the sag allows.
#[test]
fn a_rounds_facets_are_near_the_fewest_its_sag_allows() {
    let disc = rounded_disc();
    for bar in [5e-3,5e-4] {
        let m = mesh::mesh(&disc,bar,std::f64::consts::TAU/64.).unwrap();
        let round = m.of.iter().filter(|&&f| disc.faces()[f as usize].surface.kind() == "torus").count() as f64;
        let least = fewest(4.,26.,[0.,0.25*std::f64::consts::TAU],bar);
        assert!(round < 2.*least,"at {bar}: {round} facets, where {least:.0} would do");
        assert!(m.sag <= bar && m.turned == 0,"at {bar}: a sag of {}, {} turned",m.sag,m.turned);
        assert_eq!(crate::brep::open_sides(&m),0,"at {bar}");
    }
}

/// **A ball's facets too**, which bends alike both ways: the lattice alone, no lean.
#[test]
fn a_balls_facets_are_near_the_fewest_its_sag_allows() {
    let ball = build::sphere([0.;3],[0.,0.,1.],10.).unwrap();
    for bar in [5e-3,5e-4] {
        let m = mesh::mesh(&ball,bar,std::f64::consts::TAU/64.).unwrap();
        let least = fewest(10.,0.,[-0.25*std::f64::consts::TAU,0.25*std::f64::consts::TAU],bar);
        let count = m.tris.len() as f64;
        assert!(count < 2.*least,"at {bar}: {count} facets, where {least:.0} would do");
        assert!(m.sag <= bar && m.turned == 0,"at {bar}: a sag of {}, {} turned",m.sag,m.turned);
        assert_eq!(crate::brep::open_sides(&m),0,"at {bar}");
    }
}

/// **A facet beside a pole is within the bar in space**, not only along its parameters' straight
/// lines, which run outside it there: a ball's surface over points all across each facet. It was up to a twentieth past the bar.
#[test]
fn a_facet_beside_a_pole_is_within_its_bar_in_space() {
    let r = 10.;
    let ball = build::sphere([0.;3],[0.,0.,1.],r).unwrap();
    for bar in [2e-2,1e-2,7e-3,5e-3] {
        let m = mesh::mesh(&ball,bar,std::f64::consts::TAU/64.).unwrap();
        let worst = m.tris.iter().map(|t| {
            let [a,b,c] = t.map(|i| m.pts[i as usize]);
            let deep = |w: [f64;3]| -> f64 {
                r-(0..3).map(|k| a[k]*w[0]+b[k]*w[1]+c[k]*w[2]).map(|x| x*x).sum::<f64>().sqrt()
            };
            (0..=12).flat_map(|i| (0..=12-i).map(move |j| (i as f64/12.,j as f64/12.)))
                .map(|(x,y)| deep([1.-x-y,x,y])).fold(0.,f64::max)
        }).fold(0.,f64::max);
        assert!(worst < 1.01*bar,"at {bar}: {} of the bar",worst/bar);
    }
}
