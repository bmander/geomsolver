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
