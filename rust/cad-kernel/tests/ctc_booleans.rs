//! **The Booleans NIST's CTC parts needed** (#1065): what brep-bench's rebuild of the five CTC test
//! parts in the kernel ran into, each held here to what does not depend on the kernel — a sector's
//! measure the sum of its pieces'.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,revolve,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{FRAC_PI_2,PI};

/// CTC-05's hub (radius 152.4) run down through the crown, the cylinder of radius 203.2 along x,
/// the round of 6.35 where their sides meet rolled round the whole loop and filled in.
fn crowned_hub() -> Brep {
    let hub = prism(&disc([0.,0.,-50.8],[0.,0.,1.],152.4),0.,139.7).unwrap();
    let crown = prism(&disc([-269.24,0.,-146.05],[1.,0.,0.],203.2),0.,538.48).unwrap();
    let both = combined(&hub,&crown,Op::Union,0.).unwrap();
    let round = roll(&both,[152.4,0.,57.15],6.35,tolerance(both.size())).unwrap();
    combined(&both,&round.piece,Op::Union,0.).unwrap()
}

/// The band about z between the radii 149.86 and 158.75 and the heights 50.8 and 60.96, less the
/// disc of radius 6.35 about its outer upper corner — the section of CTC-05's round of the hub into
/// the bar's flat — turned from `a0` to `a1` (degrees).
fn band(a0: f64,a1: f64) -> Brep {
    let a = a0.to_radians();
    let x = [a.cos(),a.sin(),0.];
    let n = [-a.sin(),a.cos(),0.];
    let at = |[rho,z]: [f64;2]| -> V { [x[0]*rho,x[1]*rho,z] };
    let ([r0,r1],[z0,z1],f) = ([149.86,158.75],[50.8,60.96],6.35);
    let edges = vec![
        ProfileEdge::Line {a:at([r0,z0]),b:at([r1,z0])},
        ProfileEdge::Line {a:at([r1,z0]),b:at([r1,z1-f])},
        ProfileEdge::Arc {frame:Frame::new(at([r1,z1]),n,x),r:f,span:Some([FRAC_PI_2,PI])},
        ProfileEdge::Line {a:at([r1-f,z1]),b:at([r0,z1])},
        ProfileEdge::Line {a:at([r0,z1]),b:at([r0,z0])},
    ];
    revolve(&Profile {origin:[0.;3],normal:n,loops:vec![edges],names:vec![]},[0.;3],[0.,0.,1.],(a1-a0).to_radians()).unwrap()
}

/// The volume the crowned hub keeps of the band turned from `a0` to `a1`.
fn kept(hub: &Brep,a0: f64,a1: f64) -> f64 { volume(&combined(&band(a0,a1),hub,Op::Common,0.).unwrap()) }

/// **A band in common with a rolled round** (#1065's fourth item, CTC-05's round of the hub into
/// the bar's flat): the band's torus and the rolled canal both touch the hub, so where their
/// contacts cross the two touch, and their meeting is read from its ridges.  Each ridge point's
/// crossings were isolated with the fold's curvature read by a second difference a millionth of
/// the reach wide, over the canal's distance read through a numerical foot: its rounding swamped
/// the curvature, and the search parted each stretch down to its width — over twenty degrees of
/// the band it ran for longer than anyone waited.  It finishes, and the sector's volume is its two
/// halves' about its middle, to what the canal is fitted within (`fillet::roll` fits it within a
/// ten-millionth of the part's size: where the band's torus touches it, each Boolean lays the
/// touch within that).
#[test]
fn a_band_in_common_with_a_rolled_round_finishes() {
    let hub = crowned_hub();
    let whole = kept(&hub,-20.,20.);
    let halves = kept(&hub,-20.,0.)+kept(&hub,0.,20.);
    assert!((whole-halves).abs() <= 1e-7*whole,"{whole} against {halves}");
    // (the crown falls away either side of the bar's middle, so the band keeps less than its share
    // of a turn: what the crown leaves the band over the sector, between 0 and its whole)
    assert!(whole > 5000. && whole < 6000.,"{whole}");
}

/// **Either half turn** (#1065's fourth item): the hub and the bar are their own images in the plane
/// `y = 0`, so the band keeps as much on one side of it as on the other. The band's torus and the
/// rolled canal cross where both touch the hub; on one side the march from beside that touch landed
/// its first step behind where it set out, walked back over it and was called closed, its branch
/// left 3e-4 short of the touch: the band was cut nowhere there, and the half turn refused as "a shell of
/// the arrangement is kept on one side of a plane and dropped on another".
#[test]
fn either_half_of_a_band_in_common_with_a_rolled_round_is_built() {
    let hub = crowned_hub();
    let [one,other] = [kept(&hub,0.,180.),kept(&hub,-180.,0.)];
    assert!((one-other).abs() <= 1e-7*one,"{one} against {other}");
}

/// **The whole turn** (the slow tier): the band in common with the crowned hub all the way round,
/// its two halves' sum.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, a whole band against a rolled canal")]
fn a_whole_band_in_common_with_a_rolled_round_finishes() {
    let hub = crowned_hub();
    let whole = kept(&hub,0.,360.);
    let halves = kept(&hub,-180.,0.)+kept(&hub,0.,180.);
    assert!((whole-halves).abs() <= 1e-7*whole,"{whole} against {halves}");
}

/// **Two sectors in common with a rolled round at once** (#1065's fifth item, CTC-05's round into
/// the flat about each end of the bar): the two bands, 80° each about either end, united into one
/// operand and kept within the crowned hub in one Boolean.  Their tori are one surface, so the
/// meeting of each with the canal is seeded at the other's touch too, a point on both surfaces past
/// the face's box; read as a point of the meeting that no branch held, it refused the pair as
/// ill-conditioned.  The two kept at once are the two kept apart.
#[test]
fn two_sectors_in_common_with_a_rolled_round_at_once_are_the_two_apart() {
    let hub = crowned_hub();
    let both = combined(&band(-40.,40.),&band(140.,220.),Op::Union,0.).unwrap();
    let together = volume(&combined(&both,&hub,Op::Common,0.).unwrap());
    let apart = kept(&hub,-40.,40.)+kept(&hub,140.,220.);
    assert!((together-apart).abs() <= 1e-9*apart,"{together} against {apart}");
}
