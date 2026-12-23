//! **Where a surface is a double cone**: a cone's apex, and a spindle torus's poles, where its
//! lemon and its outer sheet meet on the axis — the tips of a lemon, at the corners of the
//! Meissner bodies, and the cones of the normals a grown Meissner body's corners and edges sweep.
//! Each found by brep-bench's Meissner cases built at other sizes, turns and placings: the
//! lemons' tips on each other and on the planes of their wedges, the tip cones about one apex,
//! and the tip cones and the edges' wedges tangent along a generator, each refused as nearly
//! touching or untraced at one placing in six or so and built at the rest. And each read one way
//! (#1172): a march ends at a lemon's tip as at a cone's apex, and two double cones at one point are
//! apart where, and only where, the closed form lays no generator they cross along.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,cone,revolve,sphere};
use cad_kernel::geom::{curve_domain,Curve,Frame,Rigid,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::query::{curve_surface,Meets};
use cad_kernel::ssi::{cones_apart,intersect,trace,Ssi};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use cad_kernel::{Profile,ProfileEdge};
use std::f64::consts::{PI,TAU};
use crate::brep::rod;
use crate::common::{cut_whole,simpson,touching,united};

/// `v` turned by `angle` about `axis`.
fn turned(v: V,axis: V,angle: f64) -> V { Rigid::turn([0.;3],axis,angle).vector(v) }

/// The `k`th of a few turns and places, a direction and the axis's partner by it.
fn placed(k: usize) -> (V,V) {
    let k = k as f64;
    (turned([0.,0.,1.],[0.3*k,1.,0.2*k-0.5],0.7*k),[0.3*k-1.,0.5,-0.2*k])
}

/// The lemon with its tips at `x` and `y`, each leaving at `beta` to the line between them: the
/// arc through both about the centre `R = h / tan β` off the line's middle on `side`'s side (`h`
/// half the tips' distance), bulging the other way, turned about the line — a spindle torus's
/// inner sheet, of `R` and `r = h / sin β`.
fn lemon(x: V,y: V,side: V,beta: f64) -> Brep {
    let along = unit(sub(y,x));
    let mid = scale(add(x,y),0.5);
    let h = 0.5*distance(x,y);
    let toward = unit(sub(side,scale(along,dot(side,along))));
    let (big,r) = (h/beta.tan(),h/beta.sin());
    let normal = unit(cross(along,toward));
    let arc = ProfileEdge::Arc {frame:Frame::new(add(mid,scale(toward,big)),normal,scale(toward,-1.)),r,span:Some([-beta,beta])};
    let section = Profile {origin:x,normal,loops:vec![vec![ProfileEdge::Line {a:x,b:y},arc]],names:Vec::new()};
    revolve(&section,x,along,TAU).unwrap()
}

/// The area of the unit sphere within `a` of one direction and within `b` of another `g` from it.
fn lens(a: f64,b: f64,g: f64) -> f64 {
    2.*PI-2.*a.cos()*((b.cos()-a.cos()*g.cos())/(a.sin()*g.sin())).acos()
        -2.*b.cos()*((a.cos()-b.cos()*g.cos())/(b.sin()*g.sin())).acos()
        -2.*((g.cos()-a.cos()*b.cos())/(a.sin()*b.sin())).acos()
}

/// **Two cones with one apex touching along a generator meet along it as well**: two of 60° about
/// axes 60° apart, the one's sheet touching the other's other sheet (the corner of a grown
/// Meissner body where three rounded edges end, its tip cones' common part), at eight turns —
/// their common part, and the ball about the apex in it, `R³/3` the lens of their caps.
#[test]
fn two_cones_at_one_apex_touching_along_a_generator() {
    let (r,h,alpha) = (1.5,3.,PI/3.);
    for k in 0..8 {
        let (a,o) = placed(k);
        let b = turned(a,cross(a,[0.3,0.5,0.8]),PI/3.);
        let solid = |axis: V| cone(o,axis,0.,h*alpha.tan(),h).unwrap();
        let both = combined(&solid(a),&solid(b),Op::Common,0.).unwrap_or_else(|m| panic!("{k}: {m}"));
        both.check(1e-8).unwrap_or_else(|m| panic!("{k}: {m}"));
        let within = combined(&both,&sphere(o,[0.,0.,1.],r).unwrap(),Op::Common,0.).unwrap_or_else(|m| panic!("{k}, ball: {m}"));
        let (v,want) = (volume(&within),r.powi(3)/3.*lens(alpha,alpha,PI/3.));
        assert!((v/want-1.).abs() <= 1e-9,"{k}: {v} against {want}");
    }
}

/// **A lemon's tip on a plane leaning off it is a point met alone**: a lemon of 30° stood on its
/// tip on a block's top, its axis leaning by 0° to 55° (35.26° is the Meissner body's, a lemon's tip
/// on the plane of its neighbour's wedge) at four bearings.
#[test]
fn a_lemons_tip_on_a_block_touches_it_there_alone() {
    let stock = block([-12.,-12.,-4.],[12.,12.,0.]).unwrap();
    for lean in [0f64,20.,35.26,55.] {
        for k in 0..4 {
            let bearing = k as f64*TAU/4.+0.3;
            let l = lean.to_radians();
            let axis = [l.sin()*bearing.cos(),l.sin()*bearing.sin(),l.cos()];
            let tip = lemon([0.;3],scale(axis,10.),[bearing.cos()+0.2,0.7,0.1],PI/6.);
            touching(&tip,&stock,&format!("lean {lean}°, bearing {bearing:.2}"));
        }
    }
}

/// Two lemons with one tip at `o`, along `a` and the direction `apart` from it, of half-angles
/// `alpha` and `beta` there.
fn tip_to_tip(k: usize,alpha: f64,beta: f64,apart: f64) -> (Brep,Brep) {
    let (a,o) = placed(k);
    let b = turned(a,cross(a,[0.3,0.5,0.8]),apart.to_radians());
    let side = cross(a,b);
    (lemon(o,add(o,scale(a,10.)),side,alpha.to_radians()),lemon(o,add(o,scale(b,8.)),scale(side,-1.),beta.to_radians()))
}

/// **Two lemons tip to tip whose tangent cones touch along a generator meet at the tip alone**: two
/// of 30° about axes 60° apart, the Meissner body's corner (their outer sheets crossing there, which
/// no face of theirs holds), every Boolean either way round, and their union at two more placings.
#[test]
fn two_lemons_tip_to_tip_at_a_meissner_corner_touch_there_alone() {
    let (one,two) = tip_to_tip(0,30.,30.,60.);
    touching(&one,&two,"placing 0");
    for k in [3,6] {
        let (one,two) = tip_to_tip(k,30.,30.,60.);
        united(&one,&two,&format!("placing {k}"));
    }
}

/// Two lemons tip to tip of other half-angles touching along a generator, and of axes farther apart
/// than their half-angles, their sheets clear but the one's lemon and the other's outer sheet,
/// which touch.
#[test]
fn two_lemons_tip_to_tip_apart_touch_there_alone() {
    for (alpha,beta,apart) in [(20.,40.,60.),(30.,30.,90.),(30.,30.,120.)] {
        for k in [1,5] {
            let (one,two) = tip_to_tip(k,alpha,beta,apart);
            united(&one,&two,&format!("{alpha}° and {beta}° tips {apart}° apart, placing {k}"));
        }
    }
}

/// A sector of the cone of 60° with apex `p` about the unit `axis`, `h` high, turned by `turn` from
/// the meridian holding the unit generator `g`.
fn sector(p: V,axis: V,g: V,h: f64,turn: f64) -> Brep {
    let (top,rim) = (add(p,scale(axis,h)),add(p,scale(g,h/dot(g,axis))));
    let edges = vec![ProfileEdge::Line {a:p,b:top},ProfileEdge::Line {a:top,b:rim},ProfileEdge::Line {a:rim,b:p}];
    let section = Profile {origin:p,normal:unit(cross(axis,g)),loops:vec![edges],names:Vec::new()};
    revolve(&section,p,axis,turn).unwrap()
}

/// **A touch on an edge two faces touch along has no branch along it**: the cones a grown Meissner
/// body's rounded edge's tip and its sharp edge's wedge sweep — of 60° about a regular
/// tetrahedron's edges from a corner `c`, the one from the corner `w` toward `c`, the other from `x`
/// away from it — tangent along the generator through `w` and `x`, each a sector from the meridian
/// holding it, so both faces' edges lie along it; each turned either way, at six placings: their
/// union the two whole, the first cut by the second the union less the second.
#[test]
fn two_cones_tangent_along_a_generator_both_faces_end_on() {
    let (s,r3) = (10.,3f64.sqrt());
    for k in 0..6 {
        let axis = [0.3*k as f64,1.,0.2*(k as f64)-0.5];
        let place = |p: V| add(turned(p,axis,0.9*k as f64),[k as f64,-1.,2.]);
        let (c,x,w) = (place([0.;3]),place([s/2.,s*r3/2.,0.]),place([s/2.,s*r3/6.,s*(2f64/3.).sqrt()]));
        let g = unit(sub(x,w));
        for (ta,tb) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
            let (a,b) = (sector(w,unit(sub(c,w)),g,2.*s,2.*ta),sector(x,unit(sub(x,c)),g,s,2.*tb));
            let what = format!("placing {k}, turns {ta} and {tb}");
            united(&a,&b,&what);
            cut_whole(&a,&b,&what,1e-10);
        }
    }
}

/// **A line along a generator of a cone is read by its sheets**: along the cone's other sheet, past
/// its apex, it meets the cone nowhere (the wedge's edge a grown Meissner body's corner was cut
/// with, refused once its search had read more boxes than any may, the quadratic of both sheets
/// nought all along it) or at the apex, at an end of its stretch; along its own sheet it lies in
/// it.
#[test]
fn a_line_along_a_cones_generator_is_read_by_its_sheets() {
    let f = Frame {o:[0.015132391515856639,-0.10763366684428957,0.18068111624077932],x:[0.6452809090192676,0.46865369727171524,0.6033044509108308],
        y:[-0.6186710069851218,-0.1427149403069067,0.7725792068967502],z:[0.4481726604460418,-0.8717775850793296,0.19785122840652125]};
    let cone = Surface::Cone(f,0.,PI/3.);
    // as the grown Meissner body's corner met it
    let line = Curve::Line {p:[-2.549032173769168,-0.009304647191412288,-1.854503418204487],d:[0.7829159900108219,-0.03002278512485751,0.6214025949082619]};
    let met = curve_surface(&line,[2.9968950749414613,3.0000000000000004],&cone,1.0906830420498679e-8);
    assert!(matches!(&met,Meets::At(r) if r.is_empty()),"as found: {met:?}");
    // from the apex along a generator of the other sheet, and back along the own sheet
    let d = f.dir([(PI/3.).sin()*0.6f64.cos(),(PI/3.).sin()*0.6f64.sin(),-(PI/3.).cos()]);
    let line = Curve::Line {p:f.o,d};
    let cases: [([f64;2],&str,&dyn Fn(&Meets) -> bool);3] = [
        ([0.5,3.],"nowhere",&|m| matches!(m,Meets::At(r) if r.is_empty())),
        ([0.,3.],"at the apex",&|m| matches!(m,Meets::At(r) if r.len() == 1 && r[0].0.abs() <= 1e-9)),
        ([-3.,-0.5],"along it",&|m| matches!(m,Meets::Along)),
    ];
    for (t,want,holds) in cases {
        let met = curve_surface(&line,t,&cone,1e-9);
        assert!(holds(&met),"{t:?}: {met:?}, not {want}");
    }
}

/// **A march along a lemon ends at its tips**: the meeting of a lemon with a plane through its axis,
/// marched from a point of it a third of the way up (`trace`, past the closed form `intersect` reads
/// it by), is the meridian's arc from tip to tip, its ends the tips themselves, of tips from 10° to
/// 75° at three placings and six turns of the plane. Read without the tips, the march stepped across
/// one onto the arc on the axis's other side: it stopped 5e-7 short of a narrow tip, went round both
/// arcs as one closed curve through a wide one, and between them hooked back in a curve whose fit
/// ran as far as 1e11 off.
#[test]
fn a_march_along_a_lemon_ends_at_its_tips() {
    let h = 5.;
    for beta in [10f64,30.,35.26,60.,75.] {
        let beta = beta.to_radians();
        let (big,r) = (h/beta.tan(),h/beta.sin());
        for k in 0..3 {
            let (a,o) = placed(k);
            let f = Frame::about(o,a);
            let lemon = Surface::Torus(f,-big,r);
            for j in 0..6 {
                let what = format!("tip {:.0}°, placing {k}, turn {j}",beta.to_degrees());
                let u = j as f64*TAU/6.+0.05;
                let w = add(scale(f.x,u.cos()),scale(f.y,u.sin()));
                let normal = unit(cross(a,w));
                // the arc's centre, across the axis from it
                let centre = sub(o,scale(w,big));
                let seed = add(add(centre,scale(w,(r*r-1.5*1.5).sqrt())),scale(a,1.5));
                let met = trace(&lemon,&Surface::Plane(Frame::about(o,normal)),&[seed],sub(o,[8.;3]),add(o,[8.;3]),1e-8)
                    .unwrap_or_else(|e| panic!("{what}: {e:?}"));
                assert_eq!(met.len(),1,"{what}");
                let [t0,t1] = curve_domain(&met[0]).unwrap();
                let ends = [met[0].point(t0),met[0].point(t1)];
                for tip in [add(o,scale(a,h)),sub(o,scale(a,h))] {
                    assert!(ends.iter().any(|&e| distance(e,tip) <= 1e-12),"{what}: ends {ends:?}, not {tip:?}");
                }
                for i in 0..=500 {
                    let p = met[0].point(t0+(t1-t0)*i as f64/500.);
                    let off = (distance(p,centre)-r).abs().max(dot(sub(p,o),normal).abs()).max(-dot(sub(p,o),w));
                    assert!(off <= 1e-8,"{what}: {off:e} off the arc at {p:?}");
                }
            }
        }
    }
}

/// **A lemon along a rod's wall**: a lemon of 30° tips 10 long with its axis on the wall of a rod of
/// radius 4, so its meeting with the wall runs through both tips — both within the rod's height, and
/// the upper on the rod's top rim with the lower under its floor — at three bearings from
/// the rod's seam, as `pinch_points::a_cone_along_a_rods_wall` stands a cone. The common part is the
/// lens of the two circles at each height. Marched past a tip, five of the nine were refused ("a shell of the
/// arrangement is kept on one side of a cylinder and dropped on another").
#[test]
fn a_lemon_along_a_rods_wall() {
    let (h,wide,beta) = (5.,4.,PI/6.);
    let (big,r) = (h/beta.tan(),h/beta.sin());
    let across = |z: f64| {
        let rho = (r*r-z*z).sqrt()-big;
        if rho > 1e-9 { crate::common::lens(rho,wide,wide) } else { 0. }
    };
    for (z0,z1) in [(-8f64,8f64),(0.,5.),(-3.,5.)] {
        let rod = rod([0.;3],wide,[z0,z1]);
        let want = simpson(&across,z0.max(-h),z1.min(h),1e-11);
        for t in [0f64,0.7,3.6] {
            let foot = [wide*t.cos(),wide*t.sin(),0.];
            let lemon = lemon(add(foot,[0.,0.,-h]),add(foot,[0.,0.,h]),[1.,0.2,0.],beta);
            let (vr,vl) = (volume(&rod),volume(&lemon));
            for (op,v) in [(Op::Common,want),(Op::Cut,vr-want),(Op::Union,vr+vl-want)] {
                let what = format!("the rod from {z0} to {z1}, the lemon at {t}, {op:?}");
                let got = combined(&rod,&lemon,op,0.).unwrap_or_else(|m| panic!("{what}: {m}"));
                got.check(1e-7).unwrap_or_else(|m| panic!("{what}: {m}"));
                assert!((volume(&got)-v).abs() <= 1e-9*v,"{what}: {} against {v}",volume(&got));
            }
        }
    }
}

/// **Two double cones are apart where the closed form lays no generator they cross along, and only
/// there** (`cones_apart` against `cones_at_one_apex`, asked through `intersect`): pairs of
/// half-angles, their axes turned through `|α − β|` and `α + β`, where sheets touch, and through the
/// same angles of the one's other sheet, by nothing and by 1e-6 to 0.1 either side. Two cones cross
/// strictly between the two angles and nowhere else; a generator is one they cross along where their
/// normals part on it, and one they touch along at the angles themselves.
#[test]
fn two_cones_are_apart_where_they_cross_along_no_generator() {
    let (mut apart,mut crossing,mut touching) = (0,0,0);
    for (alpha,beta) in [(30f64,30f64),(20.,40.),(40.,20.),(35.26,60.),(50.,55.),(10.,75.)] {
        let (alpha,beta) = (alpha.to_radians(),beta.to_radians());
        let (low,high) = ((alpha-beta).abs(),alpha+beta);
        // (the lesser angle between the axes' lines, about which the other sheets are `π −` it)
        let line = |t: f64| t.min(PI-t);
        for at in [low,high,PI-low,PI-high] {
            for off in [0.,1e-6,1e-4,1e-3,0.01,0.1] {
                for theta in [at-off,at+off] {
                    // axes along one line are the meridians' reading, no lines of this one's
                    if line(theta) < 1e-9 { continue }
                    let k = (apart+crossing)%4;
                    let (a,o) = placed(k);
                    let b = turned(a,cross(a,[0.3,0.5,0.8]),theta);
                    let (f,g) = (Frame::about(o,a),Frame::about(o,b));
                    let (x,y) = (Surface::Cone(f,0.,alpha),Surface::Cone(g,0.,beta));
                    let what = format!("{:.2}° and {:.2}°, axes {theta} apart ({off:e} off {at})",alpha.to_degrees(),beta.to_degrees());
                    let Ssi::Curves(lines) = intersect(&x,&y,1e-9) else { panic!("{what}: no closed form") };
                    let crossed = lines.iter().filter(|c| {
                        let Curve::Line {p,d} = c else { panic!("{what}: {c:?}") };
                        // each cone's normal on the generator, off its axis by the generator's lean
                        let normal = |axis: V| { let d = unit(*d); unit(sub(axis,scale(d,dot(axis,d)))) };
                        assert!(distance(*p,o) <= 1e-9,"{what}: a line from {p:?}");
                        // (parallel to rounding where they touch; two cones all but one, their axes
                        // 1e-6 apart, cross at no more than that)
                        norm(cross(normal(a),normal(b))) > 1e-7
                    }).count();
                    let cross_there = [theta,PI-theta].iter().any(|&t| t > low+1e-9 && t < high-1e-9);
                    assert_eq!(crossed > 0,cross_there,"{what}: {crossed} of {} crossed",lines.len());
                    assert_eq!(cones_apart((&f,alpha),(&g,beta)),!cross_there,"{what}");
                    assert_eq!(cones_apart((&g,beta),(&f,alpha)),!cross_there,"{what}, the other way round");
                    if cross_there { crossing += 1 } else { apart += 1 }
                    touching += usize::from(lines.len() > crossed);
                }
            }
        }
    }
    assert!(apart > 50 && crossing > 50 && touching > 20,"{apart} apart, {crossing} crossing, {touching} touching");
    // about one line: one cone where the half-angles are alike, and else apart
    let (a,o) = placed(1);
    let (f,g) = (Frame::about(o,a),Frame::about(o,scale(a,-1.)));
    for other in [&f,&g] {
        assert!(!cones_apart((&f,0.5),(other,0.5)));
        assert!(cones_apart((&f,0.5),(other,0.6)));
    }
}

/// **Two lemons tip to tip whose sheets cross there meet along the crossing**: the one's tip partly in
/// the other's, about axes nearer than their half-angles' sum — by 2°, where a crossing within a
/// degree of a touch was once read as one, and by more — and at and past the least angle they cross
/// at. The common part is `∫ min(ρ₁, ρ₂)³ / 3` over the directions from the tip, `ρ = 2r sin(β − ψ)`
/// a lemon's reach at `ψ` to its axis, by quadrature to 1e-14. Read as apart, the lemons 58° apart
/// had no common part, and those 20.5° apart the whole of the second.
#[test]
fn two_lemons_tip_to_tip_crossing_have_their_common_part() {
    for (alpha,beta,apart,want) in [(30.,30.,58.,9.8733404418e-6),(20.,40.,40.,0.235077019692193),
        (20.,40.,22.,3.34321700788765),(20.,40.,20.,4.06798622734333)] {
        for k in [0,3] {
            let (one,two) = tip_to_tip(k,alpha,beta,apart);
            let what = format!("{alpha}° and {beta}° tips {apart}° apart, placing {k}");
            let both = combined(&one,&two,Op::Common,0.).unwrap_or_else(|m| panic!("{what}: {m}"));
            both.check(1e-7).unwrap_or_else(|m| panic!("{what}: {m}"));
            let v = volume(&both);
            assert!((v-want).abs() <= 1e-9*want.max(10.),"{what}: {v} against {want}");
        }
    }
}
