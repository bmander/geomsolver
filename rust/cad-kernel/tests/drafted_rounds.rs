//! **A ball rolled onto a drafted curve's face** (#1097): `build::drafted` makes the side of a curve
//! closing with no corner the ruled face between its exact parallels, a `Blend`; that face is a
//! draft, and the offset of a draft is a draft — every section the curve's parallel still, at the
//! same angle — so the ball's centre runs on it exactly (`Surface::parallel`), a plane square to
//! the pull cuts it in its section there (`ssi::intersect`), and a drafted pad is filled into the
//! face it stands on and rounded at its rim. Held to closed forms: the round's section is the same
//! all round — the corner between the plane and the draft less the ball's sector — carried along
//! the edge square to it, so its volume is its area times the path of its centroid (`P + 2π x̄`,
//! `P` the edge's perimeter and `x̄` the centroid's distance out from it), and each face's area
//! likewise.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{drafted,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Curve,Frame,Rigid,Surface};
use cad_kernel::props::volume;
use cad_kernel::ssi::{intersect,Ssi};
use cad_kernel::topo::{Brep,EdgeCurve};
use std::f64::consts::{PI,TAU};

use crate::brep::{block,ellipse_perimeter,total_area};

/// The draft, and how far the plate's top stands from the pad's profile.
const DRAFT: f64 = 3.;
const RISE: f64 = 30.;

/// The frame of a pad's profile `rise` over the plate, looking down into it.
fn frame_at(rise: f64) -> Frame { Frame::new([0.,0.,rise],[0.,0.,-1.],[1.,0.,0.]) }
fn frame() -> Frame { frame_at(RISE) }

/// A pad on a plate 200 × 160 × 20, its top at `z = 0`: the curve `edge` at `z = rise`, run from
/// `from` to `to` along its normal, down into the plate, drafted 3° out all round.
fn padded_from(edge: ProfileEdge,rise: f64,[from,to]: [f64;2]) -> Brep {
    let plate = block([-100.,-80.,-20.],[100.,80.,0.]);
    let frame = frame_at(rise);
    let pad = Profile {origin:frame.o,normal:frame.z,loops:vec![vec![edge]],names:vec![vec!["side".into()]]};
    let pad = drafted(&pad,from,to,-DRAFT.to_radians()).unwrap_or_else(|e| panic!("{e}"));
    let b = combined(&pad,&plate,Op::Union,0.).unwrap_or_else(|e| panic!("{e}"));
    b.check(tolerance(b.size())).unwrap_or_else(|e| panic!("{e}"));
    b
}

/// The pad of the issue: its profile 30 over the plate, run 35 down.
fn padded(edge: ProfileEdge) -> Brep { padded_from(edge,RISE,[0.,35.]) }

/// The ellipse of semi-axes `a` and `b` in the profile `rise` over the plate, as itself or as its
/// rational spline.
fn ellipse_at(rise: f64,a: f64,b: f64,as_spline: bool) -> ProfileEdge {
    let frame = frame_at(rise);
    if as_spline { ProfileEdge::Spline(std::sync::Arc::new(cad_kernel::nurbs::ellipse_arc(&frame,a,b,[0.,TAU]))) }
    else { ProfileEdge::Exact(Curve::Ellipse(frame,a,b)) }
}
fn ellipse(a: f64,b: f64,as_spline: bool) -> ProfileEdge { ellipse_at(RISE,a,b,as_spline) }

/// How far out of its profile a pad's foot stands on the plate, the profile `rise` over it.
fn out_at(rise: f64) -> f64 { rise*DRAFT.to_radians().tan() }
fn out() -> f64 { out_at(RISE) }

/// **What a ball of radius `r` rolled between a plane and the draft fills, or cuts**, round an
/// edge of perimeter `p`: its volume, the canal's area, and the strips of the plane and of the
/// draft it covers. In the section square to the edge (`x` out from it across the pull, `z` along
/// the pull) the two faces leave the edge `α = π/2 + θ` apart; the ball touches each `l = r /
/// tan(α/2)` from the edge, its arc turning `β = π − α`. At the pad's foot (`way` 1) the plane
/// runs out along `(1, 0)` and the draft up along `(−sin θ, cos θ)`, the centre at `(l, r)`; at
/// its rim (`way` −1) the section is that one turned half round, the plane running in and the
/// draft down and out. A section's point `x` out runs `p + 2π x` round (the edge's parallel
/// there), so each measure is the section's times `p` and its first moment times `2π`.
fn section(p: f64,r: f64,way: f64) -> (f64,f64,f64,f64) {
    let theta = DRAFT.to_radians();
    let alpha = PI/2.+theta;
    let (beta,l) = (PI-alpha,r/(alpha/2.).tan());
    // the kite between the edge, the contacts and the centre, less the ball's sector
    let (kite,sector) = (r*l,r*r*beta/2.);
    let x_kite = (3.*l-l*theta.sin())/6.;
    let x_sector = l-4.*r*(beta/2.).sin()/(3.*beta)*l/l.hypot(r);
    let (area,moment) = (kite-sector,kite*x_kite-sector*x_sector);
    let canal = r*beta*(p+way*TAU*l)+way*TAU*r*r*(theta.sin()-1.);
    (area*p+way*TAU*moment,canal,l*p+way*PI*l*l,l*p-way*PI*l*l*theta.sin())
}

fn close(what: &str,got: f64,want: f64,bar: f64) {
    assert!((got-want).abs() <= bar*want.abs(),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

/// `b`'s edge at `at` rounded `r`, filled in at a foot and cut off at a rim: valid, the sharp
/// body's volume and area changed by the section's closed forms round an edge of perimeter `p`,
/// and the round tangent to both its faces all along (`turn_across`).
fn rounded_at(b: &Brep,at: [f64;3],r: f64,p: f64) -> Brep {
    let tol = tolerance(b.size());
    let round = roll(b,at,r,tol).unwrap_or_else(|e| panic!("{e}"));
    assert!(round.trims.is_empty());
    let way = if round.concave { 1. } else { -1. };
    let out = combined(b,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap_or_else(|e| panic!("{e}"));
    out.check(tolerance(out.size())).unwrap_or_else(|e| panic!("{e}"));
    let (v,canal,plane,side) = section(p,r,way);
    close("the rounded volume",volume(&out),volume(b)+way*v,1e-9);
    close("the rounded area",total_area(&out),total_area(b)+canal-plane-side,1e-9);
    assert_eq!(out.faces.iter().filter(|f| f.surface.kind() == "bspline").count(),1);
    let turn = turn_across(&out,"bspline");
    assert!(turn <= 1e-6,"the round of {r} turns {turn:e} from a face it touches");
    out
}

/// The greatest sine of the angle between the canal's normal and its neighbour's along every edge
/// the canal (the one face of `kind`) shares with another face, read at 65 points of each.
fn turn_across(b: &Brep,kind: &str) -> f64 {
    let canal = b.faces.iter().position(|f| f.surface.kind() == kind).expect("the canal");
    let mut worst = 0f64;
    let mut edges = 0;
    for c in b.faces[canal].loops.iter().flatten() {
        let Some(other) = b.faces.iter().enumerate().find(|(i,f)| *i != canal && f.loops.iter().flatten().any(|d| d.edge == c.edge))
            else { continue };
        let e = &b.edges[c.edge as usize];
        if !matches!(e.curve,EdgeCurve::Curve(_)) { continue }
        edges += 1;
        for k in 0..=64 {
            let p = e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/64.,&b.vertices);
            let (n,m) = (b.faces[canal].surface.gradient(p),other.1.surface.gradient(p));
            let cross = [n[1]*m[2]-n[2]*m[1],n[2]*m[0]-n[0]*m[2],n[0]*m[1]-n[1]*m[0]];
            worst = worst.max(cross.iter().map(|x| x*x).sum::<f64>().sqrt());
        }
    }
    assert!(edges >= 2,"the canal meets {edges} faces");
    worst
}

/// **The offset of a draft is a draft**: the drafted ellipse's side moved `e` along its normal is
/// a blend again, its point at each `(u, v)` the side's moved `e` along its normal there, the
/// side's distance `e` and its own nothing, and its normal the side's — in and out; and an offset
/// in past the centre of the curve's sharpest bend (`b² / a`) is none.
#[test]
fn a_drafts_offset_is_the_draft_of_its_curves_parallel() {
    for as_spline in [false,true] {
        let pad = Profile {origin:frame().o,normal:frame().z,loops:vec![vec![ellipse(60.,40.,as_spline)]],names:vec![]};
        let pad = drafted(&pad,0.,35.,-DRAFT.to_radians()).unwrap();
        let side = &pad.faces.iter().find(|f| f.surface.kind() == "blend").expect("the drafted side").surface;
        assert!(side.has_parallel());
        for e in [5.,-5.,10.,-10.] {
            let off = side.parallel(e,1e-7).and_then(|o| o.surface()).expect("a draft's offset");
            assert_eq!(off.kind(),"blend");
            let mut worst = [0f64;4];
            for i in 0..=48 { for j in 0..=8 {
                let uv = [i as f64/48.,j as f64/8.];
                let (p,n,q) = (side.point(uv),side.normal(uv).unwrap(),off.point(uv));
                let g = off.gradient(q);
                worst[0] = worst[0].max((0..3).map(|k| (q[k]-p[k]-e*n[k]).abs()).fold(0.,f64::max));
                worst[1] = worst[1].max((side.implicit(q)-e).abs());
                worst[2] = worst[2].max(off.implicit(q).abs());
                worst[3] = worst[3].max((0..3).map(|k| (g[k]-n[k]).abs()).fold(0.,f64::max));
            } }
            assert!(worst.iter().all(|&w| w <= 1e-11),"moved {e}: its point, the side's distance, its own and its normal off {worst:?}");
        }
        // (inward is against the side's normal: the ellipse bends tightest at 40² / 60)
        assert!(side.parallel(-30.,1e-7).is_none(),"an offset past the curve's bend");
    }
}

/// **A plane square to the pull cuts a draft in its section there**: the curve's exact parallel,
/// closed, on both — so the pad's foot on its plate is that curve and no trace.
#[test]
fn a_plane_square_to_the_pull_cuts_a_draft_in_its_section() {
    let b = padded(ellipse(60.,40.,false));
    let side = &b.faces.iter().find(|f| f.surface.kind() == "blend").expect("the drafted side").surface;
    let top = Surface::Plane(Frame::new([7.,-3.,0.],[0.,0.,1.],[0.,1.,0.]));
    let Ssi::Curves(cut) = intersect(side,&top,1e-7) else { panic!("a draft's section was traced") };
    let [c] = &cut[..] else { panic!("{} curves",cut.len()) };
    let period = c.period().expect("a closed section");
    // (three turns of it, each the same curve)
    for k in 0..=96 {
        let p = c.point(3.*period*k as f64/96.);
        assert!(side.implicit(p).abs() <= 1e-11 && p[2].abs() <= 1e-11,"{p:?} off the draft {:e}",side.implicit(p));
        let q = c.point(period*k as f64/96.-period);
        let again = c.point(period*k as f64/96.);
        assert!((0..3).all(|i| (q[i]-again[i]).abs() <= 1e-11),"a turn on, {q:?} against {again:?}");
    }
    // its length the ellipse's parallel's, `out` from it
    let n = 4096;
    let length: f64 = (0..n).map(|k| { let (p,q) = (c.point(period*k as f64/n as f64),c.point(period*(k+1) as f64/n as f64));
        (0..3).map(|i| (p[i]-q[i]).powi(2)).sum::<f64>().sqrt() }).sum();
    close("the section's length",length,ellipse_perimeter(60.,40.)+TAU*out(),1e-6);
    // a plane leaning to the pull, and one past the face, have no such section
    let leaning = Surface::Plane(Frame::new([0.;3],[0.02,0.,1.],[0.,1.,0.]));
    assert!(matches!(intersect(side,&leaning,1e-7),Ssi::Traced));
    // the foot of the pad on its plate is the section
    let kinds: Vec<&str> = b.edges.iter().map(|e| match &e.curve { EdgeCurve::Curve(c) => c.kind(),_ => "none" }).collect();
    assert!(kinds.contains(&"parallel") && !kinds.contains(&"traced"),"{kinds:?}");
}

/// **A closed curve's parallel is enclosed on the turn its foot is written over**: the pad's foot,
/// read over a short stretch within its turn, whole turns before and after it, and across the
/// turn's end, is held by its enclosure — every sample inside — and held as closely on every turn:
/// a box a few times the stretch's own length, shrinking with it, and not the curve's grown by the
/// distance (which a foot read off its sheet's domain left it with, and no search of an edge
/// against a face settles on).
#[test]
fn a_closed_parallel_is_enclosed_on_the_turn_its_foot_is_written_over() {
    use cad_kernel::enclose::Enclosed;
    let b = padded(ellipse(60.,40.,false));
    let foot = b.edges.iter().find_map(|e| match &e.curve { EdgeCurve::Curve(c) if c.kind() == "parallel" => Some(c.clone()),_ => None })
        .expect("the pad's foot");
    let period = foot.period().expect("a closed foot");
    for w in [period/512.,period/8192.,period/131072.] {
        // (the last two stretches lie across the turn's end)
        for from in [0.,0.3*period,0.71*period,period-w/2.,period-w/8.] {
            for turn in [-2.,-1.,0.,1.,3.] {
                let t = [turn*period+from,turn*period+from+w];
                let e = foot.enclose([t]);
                let start = foot.point(t[0]);
                let mut chord: f64 = 0.;
                for k in 0..=16 {
                    let p = foot.point(t[0]+w*f64::from(k)/16.);
                    assert!((0..3).all(|i| e.at[i].lo()-1e-9 <= p[i] && p[i] <= e.at[i].hi()+1e-9),"{p:?} is outside its enclosure over {t:?}");
                    chord = chord.max((0..3).map(|i| (p[i]-start[i]).powi(2)).sum::<f64>().sqrt());
                }
                let width = (0..3).map(|i| e.at[i].hi()-e.at[i].lo()).fold(0.,f64::max);
                assert!(width <= 6.*chord,"over {t:?} the enclosure is {width} wide, the stretch {chord} long");
            }
        }
    }
}

/// **The issue's pad**: the ellipse of semi-axes 60 and 40 drafted 3° onto its plate, its foot
/// filled to 5 and to 10 — a valid solid, the fill's volume and area its closed forms, and the
/// fill tangent to the plate and to the pad along the whole of each contact.
#[test]
fn a_drafted_pad_is_filled_into_its_plate() {
    let b = padded(ellipse(60.,40.,false));
    let p = ellipse_perimeter(60.,40.)+TAU*out();
    let at = [60.+out(),0.,0.];
    rounded_at(&b,at,5.,p);
    rounded_at(&b,at,10.,p);
}

/// The same pad, its ellipse given as its rational spline: filled the same.
#[test]
fn a_pad_drafted_from_its_spline_is_filled_the_same() {
    rounded_at(&padded(ellipse(60.,40.,true)),[60.+out(),0.,0.],5.,ellipse_perimeter(60.,40.)+TAU*out());
}

/// **A lone edge closed on itself is rolled in a call of rounds**: the pad's foot asked of
/// `rounds::rounded` by its edge — one edge, its one vertex both its ends — is the filled solid.
#[test]
fn a_closed_foot_is_rounded_by_its_edge() {
    let b = padded(ellipse(60.,40.,false));
    let foot = b.edges.iter().position(|e| matches!(&e.curve,EdgeCurve::Curve(c) if c.kind() == "parallel")).expect("the pad's foot");
    assert_eq!(b.edges[foot].v[0],b.edges[foot].v[1]);
    let asked = cad_kernel::rounds::rounded(&b,&[foot],5.,tolerance(b.size())).unwrap_or_else(|e| panic!("{e}"));
    asked.check(tolerance(asked.size())).unwrap_or_else(|e| panic!("{e}"));
    let (v,canal,plane,side) = section(ellipse_perimeter(60.,40.)+TAU*out(),5.,1.);
    close("the foot rounded by its edge",volume(&asked),volume(&b)+v,1e-9);
    close("its area",total_area(&asked),total_area(&b)+canal-plane-side,1e-9);
}

/// **A drafted circle through the same path** — the circle as its rational spline, its side a
/// blend of parallels — filleted to its plate is the solid the cone's torus fill is, to 1e-9.
#[test]
fn a_drafted_circles_fill_is_the_cones_torus() {
    let (radius,r) = (40.,5.);
    let at = [radius+out(),0.,0.];
    let p = TAU*(radius+out());
    let spline = padded(ProfileEdge::Spline(std::sync::Arc::new(cad_kernel::nurbs::ellipse_arc(&frame(),radius,radius,[0.,TAU]))));
    let cone = padded(ProfileEdge::Arc {frame:frame(),r:radius,span:None});
    assert!(spline.faces.iter().any(|f| f.surface.kind() == "blend") && cone.faces.iter().any(|f| f.surface.kind() == "cone"));
    let ruled = rounded_at(&spline,at,r,p);
    let turned = combined(&cone,&roll(&cone,at,r,tolerance(cone.size())).unwrap().piece,Op::Union,0.).unwrap();
    assert!(turned.faces.iter().any(|f| f.surface.kind() == "torus"));
    close("the fill's volume against the torus's",volume(&ruled),volume(&turned),1e-9);
    close("the fill's area against the torus's",total_area(&ruled),total_area(&turned),1e-9);
}

/// **The pad's rim**, convex: the ball rolls inside, on the draft's offset in and the top's
/// offset down, and the round is cut off — the section's closed forms the other way round.
#[test]
fn a_drafted_pads_rim_is_rounded() {
    let b = padded(ellipse(60.,40.,false));
    rounded_at(&b,[60.,0.,RISE],3.,ellipse_perimeter(60.,40.));
}

/// **A pad across its parting plane, moved**: its profile 10 over the plate, drafted both ways
/// from it, the lower side's top section the curve itself (no parallel) — read as a draft still
/// once the body is turned and moved, where that section's poles stand off the sheet's by the
/// rounding of the move — its foot filled to the unmoved body's closed forms.
#[test]
fn a_pad_across_its_parting_plane_is_filled_wherever_it_stands() {
    let b = padded_from(ellipse_at(10.,60.,40.,false),10.,[-10.,25.]);
    assert_eq!(b.faces.iter().filter(|f| f.surface.kind() == "blend").count(),2);
    let p = ellipse_perimeter(60.,40.)+TAU*out_at(10.);
    let at = [60.+out_at(10.),0.,0.];
    let m = Rigid::turn([3.,-2.,5.],crate::common::unit([1.,2.,3.]),0.7);
    rounded_at(&b.moved(&m),m.point(at),5.,p);
}

/// **A bean's foot**: a periodic cubic with a hollow in its side (brep-bench's spline boss, four
/// times its size), drafted and filled — the draft of any curve closing with no corner, its
/// parallel's rate jumping at every knot.
#[test]
fn a_drafted_beans_foot_is_filled() {
    const POLES: [[f64;2];8] = [[-10.,-5.],[0.,-7.],[10.,-5.],[12.,4.],[4.,7.],[0.,3.],[-4.,7.],[-12.,4.]];
    // (the profile looks down: its `y` is the world's `−y`)
    let poles = (0..11).map(|i| { let [x,y] = POLES[i%8]; frame().at([4.*x,4.*y,0.]) }).collect();
    let bean = cad_kernel::nurbs::BSpline::new(3,(0..15).map(f64::from).collect(),poles).unwrap();
    let length: f64 = (3..11).map(|k| crate::brep::simpson(f64::from(k),f64::from(k+1),256,|t| {
        let d = bean.d2(t).1;
        (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt()
    })).sum();
    let start = bean.point(3.);
    let b = padded(ProfileEdge::Spline(std::sync::Arc::new(bean)));
    // the foot under the curve's start, `out` from it along the plate (the curve runs along `x` there)
    let at = [start[0],start[1]+out()*start[1].signum(),0.];
    rounded_at(&b,at,4.,length+TAU*out());
}

/// **A ball a drafted face cannot hold is refused, saying which**: at the rim a ball whose
/// centre's parallel would pass the centre of the ellipse's sharpest bend (`40² / 60`), the
/// draft's offset folding there; and at the foot of a pad parted 10 over its plate a ball touching
/// the draft past its end at the parting plane.
#[test]
fn a_ball_a_drafted_face_cannot_hold_is_refused() {
    let b = padded(ellipse(60.,40.,false));
    let why = roll(&b,[60.,0.,RISE],30.,tolerance(b.size())).unwrap_err();
    assert!(why.msg.contains("larger than one of them can hold"),"{why}");
    let parted = padded_from(ellipse_at(10.,60.,40.,false),10.,[-10.,25.]);
    let why = roll(&parted,[60.+out_at(10.),0.,0.],12.,tolerance(parted.size())).unwrap_err();
    assert!(why.msg.contains("past the face's own end"),"{why}");
}
