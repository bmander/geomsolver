//! **Where a surface is a double cone**: a cone's apex, and a spindle torus's poles, where its
//! lemon and its outer sheet meet on the axis — the tips of a lemon, at the corners of the
//! Meissner bodies, and the cones of the normals a grown Meissner body's corners and edges sweep.
//! Each found by brep-bench's Meissner cases built at other sizes, turns and placings: the
//! lemons' tips on each other and on the planes of their wedges, the tip cones about one apex,
//! and the tip cones and the edges' wedges tangent along a generator, each refused as nearly
//! touching or untraced at one placing in six or so and built at the rest.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,cone,revolve,sphere};
use cad_kernel::geom::{Curve,Frame,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::query::{curve_surface,Meets};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,distance,dot,scale,sub,unit};
use cad_kernel::{Profile,ProfileEdge};
use std::f64::consts::{PI,TAU};

/// `v` turned by `angle` about `axis`.
fn turned(v: V,axis: V,angle: f64) -> V {
    let k = unit(axis);
    let (s,c) = angle.sin_cos();
    add(add(scale(v,c),scale(cross(k,v),s)),scale(k,dot(k,v)*(1.-c)))
}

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

/// The union of `a` and `b`, which touch at a point or along a line alone: valid, the two whole.
fn united(a: &Brep,b: &Brep,what: &str) {
    let union = combined(a,b,Op::Union,0.).unwrap_or_else(|m| panic!("{what}, union: {m}"));
    union.check(1e-8).unwrap_or_else(|m| panic!("{what}, union: {m}"));
    let (v,want) = (volume(&union),volume(a)+volume(b));
    assert!((v-want).abs() <= 1e-12*want,"{what}, union: {v} against {want}");
}

/// Every Boolean of `a` and `b`, touching at a point alone, either way round: the union both whole,
/// the cut the first whole, the common part empty or refused as nothing (never a solid).
fn touching(a: &Brep,b: &Brep,what: &str) {
    for (x,y) in [(a,b),(b,a)] {
        united(x,y,what);
        let cut = combined(x,y,Op::Cut,0.).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
        cut.check(1e-8).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
        let vx = volume(x);
        assert!((volume(&cut)-vx).abs() <= 1e-12*vx,"{what}, cut: {} against {vx}",volume(&cut));
        if let Ok(common) = combined(x,y,Op::Common,0.) {
            assert!(volume(&common).abs() <= 1e-12*vx,"{what}, common: {}",volume(&common));
        }
    }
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
            let cut = combined(&a,&b,Op::Cut,0.).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
            cut.check(1e-8).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
            let va = volume(&a);
            assert!((volume(&cut)-va).abs() <= 1e-10*va,"{what}, cut: {} against {va}",volume(&cut));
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
    for (t,want) in [([0.5,3.],"nowhere"),([0.,3.],"at the apex"),([-3.,-0.5],"along it")] {
        let met = curve_surface(&line,t,&cone,1e-9);
        let ok = match &met {
            Meets::At(r) if want == "nowhere" => r.is_empty(),
            Meets::At(r) if want == "at the apex" => r.len() == 1 && r[0].0.abs() <= 1e-9,
            Meets::Along => want == "along it",
            _ => false,
        };
        assert!(ok,"{t:?}: {met:?}, not {want}");
    }
}
