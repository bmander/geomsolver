//! **A thread countersunk** (brep-bench's parts/threaded-nut-countersunk: an M6 nut, its internal
//! thread screwed from its trapezoid and both ends of its bore countersunk at 120°, run past 120 s
//! by 0.36.0). The countersink's cone leans 30° off square to the axis, as the thread's flanks do,
//! so one flank's every ruling runs along the cone's generators: the quadratic its meeting with the
//! cone is read from (`ssi`'s `screwed_line_cone`) has no square term but its rounding, and one
//! root at infinity whose sign that rounding chose. Read larger first, the finite root changed
//! branch at every other sample and the meeting came back as some 36,000 pieces, each read against
//! every edge of both solids; and stepped by the cone's radius at its frame (the apex, a
//! countersink revolved from a triangle), one piece was 2.4 million chords. The other flank met the
//! cone's mirror through the apex as well as the cone, and the sheet's side, searched for cold at
//! each point of the meeting traced a ruling past it. And the bore's seam, a line along the screw's
//! axis, was searched against the crest's and the root's sheets, lines along the axis screwed —
//! cylinders it meets nowhere — over the thread's seven turns, half a second each (`query`'s
//! `screwed_line_helices`, held here to the general search).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,kept,prism,revolve,screwed,Profile,ProfileEdge};
use cad_kernel::geom::{Curve,Surface,V};
use cad_kernel::props::{area,volume};
use cad_kernel::ssi::{intersect,Ssi};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,unit};
use std::f64::consts::{PI,TAU};

const HEIGHT: f64 = 5.2;
const PITCH: f64 = 1.;
const BORE: f64 = 3.;
const SINK: f64 = 3.24;

/// The polygon through `points`, facing as they wind.
fn polygon(points: &[V]) -> Profile {
    let n = points.len();
    let normal = (0..n).fold([0.;3],|s,k| add(s,cross(points[k],points[(k+1)%n])));
    let edges = (0..n).map(|k| ProfileEdge::Line {a:points[k],b:points[(k+1)%n]}).collect();
    Profile {origin:points[0],normal:unit(normal),loops:vec![edges],names:Vec::new()}
}

/// The M6 thread's ridge, screwed `turns` turns from the trapezoid centred on z = −1 at the
/// half-plane y = 0, x > 0: its crest at the minor radius, its base 0.1 past the bore.
fn ridge(turns: f64) -> Brep {
    let minor = BORE-5./16.*3f64.sqrt()*PITCH;
    let base = BORE+0.1*PITCH;
    let w = |r: f64| PITCH/4.+(r-minor)*2./3f64.sqrt();
    let z = -PITCH;
    let section = polygon(&[[base,0.,z-w(base)/2.],[minor,0.,z-w(minor)/2.],[minor,0.,z+w(minor)/2.],[base,0.,z+w(base)/2.]]);
    screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,PITCH*turns).unwrap()
}

/// The 120° countersink at the face z = `face`, opening away from the nut (`out`, ±1): the cone of
/// radius `SINK` at the face, its apex on the axis, reaching 1 past the face.
fn countersink(face: f64,out: f64) -> Brep {
    let t = (PI/3.).tan();
    let at = |r: f64,z: f64| -> V { [r,0.,face+out*z] };
    let mut section = vec![at(0.,1.),at(SINK+t,1.),at(0.,-SINK/t)];
    if out < 0. { section.reverse() }
    revolve(&polygon(&section),[0.;3],[0.,0.,1.],TAU).unwrap()
}

/// The faces of `b` on its swept sheets.
fn sheets(b: &Brep) -> Vec<Surface> {
    b.faces().iter().filter(|f| f.surface.kind() == "blend").map(|f| f.surface.clone()).collect()
}

/// **The nut is built to the bench's measures, in a fraction of a second**: its volume the bench's
/// closed form by level slices, its area where OCCT and springrep agree to 1.8e-9.
#[test]
fn a_threaded_nut_countersunk_at_both_ends_is_its_bench_measures() {
    let clock = std::time::Instant::now();
    let rc = 10./3f64.sqrt();
    let hexagon: Vec<V> = (0..6).map(|i| { let a = PI/3.*i as f64; [rc*a.cos(),rc*a.sin(),0.] }).collect();
    let body = prism(&polygon(&hexagon),0.,HEIGHT).unwrap();
    let drill = prism(&disc([0.,0.,-1.],[0.,0.,1.],BORE),0.,HEIGHT+2.).unwrap();
    let mut nut = combined(&body,&drill,Op::Cut,0.).unwrap();
    let thread = ridge((HEIGHT+2.*PITCH)/PITCH);
    let thread = kept(&thread,[0.,0.,0.],[0.,0.,1.],0.).unwrap();
    let thread = kept(&thread,[0.,0.,HEIGHT],[0.,0.,-1.],0.).unwrap();
    nut = combined(&nut,&thread,Op::Union,0.).unwrap();
    for (face,out) in [(HEIGHT,1.),(0.,-1.)] { nut = combined(&nut,&countersink(face,out),Op::Cut,0.).unwrap() }
    let took = clock.elapsed();
    nut.check(1e-8).unwrap();
    let v = volume(&nut);
    let a: f64 = nut.faces().iter().map(|f| area(&nut,f)).sum();
    assert!((v/327.53313959836415-1.).abs() <= 1e-9,"volume {v}");
    assert!((a/437.90037535048634-1.).abs() <= 1e-9,"area {a}");
    assert_eq!(nut.faces().len(),19);
    eprintln!("the countersunk nut built in {took:?}");
}

/// **A flank along a countersink's generators meets it in one curve, on the cone, and no sheet meets
/// the cone's mirror**: of the thread's four sheets against each countersink's cone, the flank whose
/// rulings run along its generators meets it in one traced curve of a few thousand points, and every
/// meeting, traced, ruling or circle, stands on the cone and on its own nappe (the quadratic is the
/// double cone's: the flank's ruling lying on the mirror through the apex came back whole), within a
/// hair of the sheet's sides.
#[test]
fn a_flank_along_a_countersinks_generators_meets_it_in_one_curve_on_the_cone() {
    let thread = ridge(7.2);
    for (face,out) in [(HEIGHT,1.),(0.,-1.)] {
        let sink = countersink(face,out);
        let cone = sink.faces().iter().find(|f| f.surface.kind() == "cone").unwrap().surface.clone();
        let apex = face-out*SINK/(PI/3.).tan();
        let on = |p: V| {
            assert!(cone.implicit(p).abs() <= 1e-9,"{p:?} stands {} off the cone",cone.implicit(p));
            assert!(out*(p[2]-apex) >= -1e-9,"{p:?} on the cone's mirror through its apex");
        };
        let (mut traced,mut points) = (0,0);
        for sheet in sheets(&thread) {
            let Ssi::Curves(curves) = intersect(&sheet,&cone,1e-9) else { panic!("a sheet against the cone in closed form") };
            for c in &curves {
                match c {
                    Curve::Traced(t) => {
                        traced += 1;
                        points += t.pts.len();
                        for &p in &t.pts {
                            on(p);
                            let [u,_] = sheet.inverse(p);
                            assert!((-0.02..=1.02).contains(&u) || sheet.implicit(p).abs() <= 1e-9,"{p:?} at u = {u}, past the sheet's side");
                        }
                    }
                    Curve::Line {..} | Curve::Circle(..) => on(c.point(0.)),
                    c => panic!("the sheet meets the cone in a {}",c.kind()),
                }
            }
        }
        assert_eq!(traced,1,"the cone's meeting with the flank along its generators, in {traced} traced pieces");
        assert!(points <= 20_000,"{points} points traced");
    }
}

/// **A line along a screw's axis against a screwed line's sheet in closed form, held to the
/// general search** (`query`'s `screwed_line_helices`, #777 M1: a closed form kept as a fast path is
/// held to the general method): lines along the axis at radii across the thread's, the bore's
/// among them, meet each of its sheets — flanks, crest, root — at the same points by the helices
/// at their radius as by the three-unknown search, and the closed form is the faster, said.
#[test]
fn a_line_along_a_screws_axis_meets_a_screwed_lines_sheet_in_closed_form() {
    use cad_kernel::query::{curve_surface,curve_surface_searched,Meets};
    let thread = ridge(2.);
    let mut rng = cad_kernel::util::rng::Rng::new(11);
    let (mut fast,mut general,mut met) = (std::time::Duration::ZERO,std::time::Duration::ZERO,0);
    for sheet in sheets(&thread) {
        for k in 0..12 {
            let r = if k == 0 { BORE } else { rng.uniform(2.,3.4) };
            let th = rng.uniform(0.,TAU);
            let line = Curve::Line {p:[r*th.cos(),r*th.sin(),0.],d:[0.,0.,1.]};
            let clock = std::time::Instant::now();
            let Meets::At(one) = curve_surface(&line,[-2.,2.],&sheet,1e-7) else { panic!("along") };
            fast += clock.elapsed();
            let clock = std::time::Instant::now();
            let Meets::At(two) = curve_surface_searched(&line,[-2.,2.],&sheet,1e-7) else { panic!("the search gave up") };
            general += clock.elapsed();
            assert_eq!(one.len(),two.len(),"at radius {r}, angle {th}: {one:?} against {two:?}");
            for (x,y) in one.iter().zip(&two) {
                assert!((x.0-y.0).abs() <= 1e-6 && x.1 == y.1,"at radius {r}, angle {th}: {one:?} against {two:?}");
                assert!(sheet.implicit(line.point(x.0)).abs() <= 1e-7,"at radius {r}: {} off the sheet",x.0);
            }
            met += one.len();
        }
    }
    assert!(met > 20,"{met} crossings");
    eprintln!("a thread's sheets against 48 lines along its axis: in closed form {fast:?}, by the general search {general:?}");
}

/// **A thread of a whole number of turns a span is written on its helices** (#904): its edges'
/// first fit has eight spans, so over sixteen turns every site and every span's middle stands at
/// one angle, and the file held a straight line for each helix, nine poles that measured no miss
/// at all. The file of sixteen turns is read back to the solid; one of thirty-two, whose helices no
/// cubic of the most spans holds within the file's bar, is written, on quintics.
#[test]
fn a_thread_of_whole_turns_a_span_reads_back_to_itself() {
    let minor = 10.-5./16.*3f64.sqrt()*2.5;
    let (past,w) = (10.2,|r: f64| 2.5/4.+(r-minor)*2./3f64.sqrt());
    for turns in [16.,32.] {
        let z = -2.5*turns/2.;
        let section = polygon(&[[0.,minor,z-w(minor)/2.],[0.,past,z-w(past)/2.],[0.,past,z+w(past)/2.],[0.,minor,z+w(minor)/2.]]);
        let groove = screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,2.5*turns).unwrap();
        let rod = prism(&disc([0.,0.,0.],[0.,0.,1.],10.),-30.,30.).unwrap();
        let cut = combined(&rod,&groove,Op::Cut,0.).unwrap();
        let text = cad_kernel::step::write(&cut,"thread",1e-7,cad_kernel::step::Fit::Exact).unwrap();
        if turns == 32. { assert!(text.contains("B_SPLINE_CURVE_WITH_KNOTS('',5,")); continue }
        let read = crate::step_roundtrip::stages(&text).unwrap_or_else(|(by,r,_)| panic!("refused by {by:?}: {r}"));
        let (was,now) = (volume(&cut),volume(&read[0].brep));
        assert!((now-was).abs() < 1e-8*was,"read back {now} mm³, written {was}");
    }
}

/// `nurbs::fit_curve` keeps no line for a helix, whatever its turns a span: held between the sites.
#[test]
fn a_helix_is_fitted_between_its_samples() {
    for turns in 1..=48 {
        let helix = |f: f64| { let a = TAU*turns as f64*f; [10.*a.cos(),10.*a.sin(),2.5*turns as f64*f] };
        let (fit,miss) = cad_kernel::nurbs::fit_curve(&helix,3,8,1e-5).unwrap();
        let off = (0..997).map(|k| { let f = (k as f64+0.5)/997.; cad_kernel::util::space::distance(fit.point(f),helix(f)) }).fold(0.,f64::max);
        assert!(miss <= 1e-5 && off <= 1.1e-5,"{turns} turns: {off:e} off, said {miss:e}, in {} poles",fit.poles.len());
    }
}
