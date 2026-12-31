//! **A traced meeting as a smooth curve** (#1034): two surfaces meeting in no closed form are
//! traced, and the trace read as the meeting itself — its rates the meeting's tangent and
//! curvature in closed form, its pace running on through its points, its enclosure proved. Each
//! is held here to a meeting whose curve has a closed form apart from the kernel: two crossed
//! cylinders (the lesser's angle gives the point) and a torus cut by a plane through every
//! meridian (a spiric curve, the meridian's angle gives the point).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::geom::Curve;
use cad_kernel::props::volume;
use cad_kernel::util::meter::{self as meter,Budget,Meter};
use std::f64::consts::PI;
const SLANT: f64 = 12.*PI/180.;
const RISE: f64 = 0.4;

/// **A Boolean through a traced meeting is proved** (#1034): the torus cut aslant
/// (`brep_offset::cut_torus`), its edges the plane's spiric curves, kept on one side of the plane
/// `y = 0` its own symmetry plane: every traced edge's crossing with the block's faces is proved —
/// none read through a measured enclosure, as each was before — and the half kept is half the
/// ring's volume.
#[test]
fn a_boolean_through_a_traced_meeting_is_proved() {
    let ring = crate::brep_offset::cut_torus(2.,SLANT,RISE);
    let half = crate::brep::block([-10.,-10.,-10.],[10.,0.,10.]);
    let m = Meter::new(Budget::UNLIMITED);
    let kept = meter::within(&m,|| combined(&ring,&half,Op::Common,1e-9)).unwrap();
    kept.check(1e-7).unwrap();
    let [proved,measured] = m.crossings("traced","plane");
    assert!(proved > 0 && measured == 0,"traced × plane: {proved} proved, {measured} measured\n{}",m.report());
    assert_eq!(m.measured(),0,"a search measured\n{}",m.report());
    let (whole,part) = (volume(&ring),volume(&kept));
    assert!((part-whole/2.).abs() < 1e-9*whole,"half the ring: {part} of {whole}");
}

/// **A wall ruled between traced rails is written as a smooth net** (#1034): the torus's face cut
/// aslant, lifted out and thickened (`brep_offset::torus_face_cut_aslant_thickened`), is walled by
/// the ruled sheets of the normals along its spiric edges, each a loft between a trace and the trace
/// carried along the normal. Each is written as a net fitted smooth across the traces' points within
/// the file's `FIT` — no knot of the degree's multiplicity anywhere inside it — where, while the
/// trace's pace stepped at every point, the net broke at each (`nurbs::fit_net_broken`, gone).
#[test]
fn a_wall_between_traced_rails_is_a_smooth_net() {
    use cad_kernel::step::{blend_net,FIT};
    let walled = crate::brep_offset::torus_face_cut_aslant_thickened();
    let mut walls = 0;
    for f in walled.faces() {
        let Some(b) = f.surface.defined::<cad_kernel::blend::Blend>() else { continue };
        assert!(matches!(b.a,Curve::Traced(_)),"a wall's rail: {}",b.a.kind());
        let (net,miss) = blend_net(b).unwrap();
        assert!(miss <= FIT,"a wall fitted {miss:e} off");
        assert!(net.kinks(0).is_empty() && net.kinks(1).is_empty(),"a wall's net breaks at {:?}",net.kinks(0));
        walls += 1;
    }
    assert!(walls >= 2,"{walls} walls");
}

/// Each kind of sheet (`enclosures::surfaces`: no closed form bounds how fast its normals turn) met
/// by a plane aslant through its middle and by a cylinder about a line through it, traced.
fn on_sheets() -> Vec<(String,Curve)> {
    use cad_kernel::geom::{Frame,Surface,Traced};
    use cad_kernel::util::space::{add,cross,norm,normalised,scale};
    let mut out = Vec::new();
    for (what,s,[du,dv]) in crate::enclosures::surfaces() {
        if matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) { continue }
        let (p,su,sv) = s.d1([du[0]+0.43*(du[1]-du[0]),dv[0]+0.56*(dv[1]-dv[0])]);
        let n = normalised(cross(su,sv)).unwrap();
        let across = normalised(add(add(su,scale(sv,0.6*norm(su)/norm(sv))),scale(n,0.4*norm(su)))).unwrap();
        let way = normalised(cross(across,n)).unwrap();
        let plane = Surface::Plane(Frame::new(p,across,way));
        let r = 0.7;
        let cylinder = Surface::Cylinder(Frame::new(add(p,scale(across,r)),cross(way,across),across),r);
        for (with,t) in [("plane",plane),("cylinder",cylinder)] {
            let at = |h: f64| std::array::from_fn(|k| p[k]+h);
            let curves = cad_kernel::ssi::trace(&s,&t,&[p],at(-3.),at(3.),1e-9).unwrap_or_else(|e| panic!("{what} by a {with}: {e:?}"));
            for c in curves {
                // (one the tracer fits a spline to — an open one, ended at the sheet's edges — traced
                // through points of it)
                let c = match (&c,cad_kernel::geom::curve_domain(&c)) {
                    (Curve::Traced(_),_) => c,
                    (_,Some([lo,hi])) => {
                        let probe = Traced::new(s.clone(),t.clone(),vec![],false);
                        let points = (0..=48).map(|k| probe.project(c.point(lo+(hi-lo)*k as f64/48.))).collect();
                        Curve::Traced(std::sync::Arc::new(Traced::new(s.clone(),t.clone(),points,false)))
                    }
                    _ => continue,
                };
                out.push((format!("{what} by a {with}"),c));
            }
        }
    }
    out
}

/// **A trace on a sheet is proved as any other is** (#1034, `enclose::sheets`): over random
/// stretches of a trace on each kind of sheet — a point, a piece between two of its points, several,
/// the whole — its enclosure says it is proved and holds the curve's point and rate at seventeen
/// places across. Each was read by the trace's own error bound, measured, and so was every search
/// through it.
#[test]
fn a_trace_on_a_sheet_is_proved() {
    use cad_kernel::enclose::Enclosed;
    let mut rng = cad_kernel::util::rng::Rng::new(1034);
    let (mut poor,mut kinds) = (Vec::new(),std::collections::BTreeSet::new());
    for (what,c) in on_sheets() {
        let Curve::Traced(tr) = &c else { unreachable!() };
        let end = (tr.pts.len()-1) as f64;
        let (mut proved,mut wide) = (0,0f64);
        let n = 120;
        for j in 0..n {
            let len = end*[0.,1e-4,0.01,0.1,0.5,1.][j%6]*rng.uniform(0.,1.);
            let a = rng.uniform(0.,end-len);
            let b = a+len;
            let e = c.enclose([[a,b]]);
            proved += (e.proved && e.bounded()) as usize;
            if !e.proved && poor.len() < 40 { poor.push(format!("{what}: [{a}, {b}]")) }
            if j%6 == 2 { wide = wide.max((0..3).map(|i| e.at[i].hi()-e.at[i].lo()).fold(0.,f64::max)/(len*c.speed()).max(1e-9)) }
            for k in 0..=16 {
                let t = a+(b-a)*k as f64/16.;
                let (p,d) = c.d1(t);
                let held = (0..3).all(|i| e.at[i].lo() <= p[i] && p[i] <= e.at[i].hi() && e.d[0][i].lo() <= d[i] && d[i] <= e.d[0][i].hi());
                assert!(held || !e.proved,"{what} over [{a}, {b}] at {t}: {p:?} {d:?} outside {e:?}");
            }
        }
        println!("{what}: {} stretches{}, {proved} of {n} proved, a hundredth's box {wide:.2} of its length",tr.pts.len()-1,if tr.closed { " closed" } else { "" });
        if proved < n { poor.push(format!("{what}: {proved} of {n}")) }
        kinds.insert(what);
    }
    assert!(poor.is_empty(),"measured: {poor:#?}");
    assert!(kinds.len() >= 20,"traced: {kinds:?}");
}

/// **A piece a rounding or two long is proved** (#1034): a search halves a bracket about a point of
/// a trace down to the parameter's own last digit, where the chord between the piece's ends is lost
/// in the rounding of the points. Read about random points of the spiric edges of a torus cut
/// aslant, one to eight steps of the parameter across, each such piece was read measured.
#[test]
fn a_piece_of_a_trace_a_rounding_long_is_proved() {
    use cad_kernel::enclose::Enclosed;
    use cad_kernel::topo::EdgeCurve;
    let ring = crate::brep_offset::cut_torus(2.,SLANT,RISE);
    let mut rng = cad_kernel::util::rng::Rng::new(1034);
    let mut traces = 0;
    for e in ring.edges() {
        let EdgeCurve::Curve(c @ Curve::Traced(tr)) = &e.curve else { continue };
        traces += 1;
        for j in 0..200 {
            let a = rng.uniform(0.5,(tr.pts.len()-1) as f64-0.5);
            let b = (0..1+j%8).fold(a,|t,_| t.next_up());
            let e = c.enclose([[a,b]]);
            assert!(e.proved && e.bounded(),"over [{a}, {b}]: measured");
            for t in [a,b] {
                let (p,d) = c.d1(t);
                assert!((0..3).all(|i| e.at[i].lo() <= p[i] && p[i] <= e.at[i].hi() && e.d[0][i].lo() <= d[i] && d[i] <= e.d[0][i].hi()),"at {t}: {p:?} {d:?} outside {e:?}");
            }
        }
    }
    assert!(traces > 0);
}

/// **A Boolean through a sheet's traced meeting is proved** (#1034, `enclose::sheets`): an elliptic
/// column written as other kernels write one, its side a rational spline swept along a line, bored
/// across by a cylinder — the bore's two mouths traced on that side — and halved by the plane
/// that holds its axis and the column's, across both mouths: each mouth's crossings with the block
/// are proved, none measured, and the half is half the volume.
#[test]
fn a_boolean_through_a_sheets_traced_meeting_is_proved() {
    use cad_kernel::geom::Rigid;
    use cad_kernel::topo::EdgeCurve;
    let column = crate::brep::spline_prism(crate::brep::ellipse_spline(3.,2.),4.);
    let bore = crate::brep::rod([0.;3],0.8,[-5.,5.]).moved(&Rigid::turn([0.;3],[0.,1.,0.],PI/2.)).moved(&Rigid {t:[0.,0.,2.],..Rigid::identity()});
    let bored = combined(&column,&bore,Op::Cut,1e-9).unwrap();
    assert!(bored.edges().iter().any(|e| matches!(e.curve,EdgeCurve::Curve(Curve::Traced(_)))),"no traced mouth");
    let half = crate::brep::block([-10.,-10.,-10.],[10.,0.,10.]);
    let m = Meter::new(Budget::UNLIMITED);
    let kept = meter::within(&m,|| combined(&bored,&half,Op::Common,1e-9)).unwrap();
    kept.check(1e-7).unwrap();
    let [proved,measured] = m.crossings("traced","plane");
    assert!(proved > 0 && measured == 0,"traced × plane: {proved} proved, {measured} measured\n{}",m.report());
    assert_eq!(m.measured(),0,"a search measured\n{}",m.report());
    let (whole,part) = (volume(&bored),volume(&kept));
    assert!((part-whole/2.).abs() < 1e-8*whole,"half the column: {part} of {whole}");
}

/// **A traced curve's point is the same asked again, in any order, as the first time** (`warm::traced`):
/// over a trace on each kind of sheet, each point and rate read there and back are bit for bit those a
/// new thread reads, which keeps no answer yet: a reading kept is the answer itself.
#[test]
fn a_traced_curves_point_is_the_same_asked_again() {
    use cad_kernel::util::warm::fresh;
    for (what,c) in on_sheets() {
        let [lo,hi] = cad_kernel::geom::curve_domain(&c).unwrap();
        let read = |k: usize| {
            let t = lo+(hi-lo)*(k as f64+0.5)/5.;
            let (p,d) = (fresh(|| c.point(t)),fresh(|| c.d1(t)));
            [p,d.0,d.1].map(|v| v.map(f64::to_bits))
        };
        // (what the trace and its sheets keep of themselves read first, whoever asks after)
        for k in 0..5 { let _ = read(k); }
        for k in (0..5).chain((0..5).rev()) {
            let new = std::thread::scope(|s| s.spawn(|| read(k)).join().unwrap());
            assert!(read(k) == new,"{what}, place {k}");
        }
    }
}
