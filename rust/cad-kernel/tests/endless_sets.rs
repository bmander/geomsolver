//! **A set with no end is ended past the material it is kept with** (#1870, `Node::Endless`): a
//! cylinder, a cone or all of space over the box of the nodes named, so a body in common with it,
//! or less it, meets the set's own surface and none of its ends — held to volumes by hand, the set
//! standing in the middle of the material, aslant of it and far from it.
//!
//! **A cone grown is its own such set** (#1896, `Endless::ConeGrown`): a cone further back, rounded
//! by the ball about the first apex; held to the points no further than that from the cone, the
//! distance measured to its generator and never read of the two surfaces it is built on.
use cad_kernel::props::volume;
use cad_kernel::recipe::plan::{Mode,Plan};
use cad_kernel::recipe::{Body,Edge,Endless,Kept,Named,Node,Recipe,Section,Stroke,Use};
use std::f64::consts::PI;

/// The block 20 along x and y about the z axis, from the ground to 10 up.
fn block() -> Node {
    let p = [[-10.,-10.,0.],[10.,-10.,0.],[10.,10.,0.],[-10.,10.,0.]];
    let line = |i: usize| Edge {name:format!("s{i}"),shape:Stroke::Line {start:p[i],end:p[(i+1)%4]}};
    let profile = Section {origin:[0.;3],normal:[0.,0.,1.],loops:vec![(0..4).map(line).collect()]};
    Node::Prism {profile,from:0.,to:10.,draft:None}
}

/// The block cut by, or in common with, node `tool` over it: its volume, built node by node and by
/// its plan, each a valid solid.
fn left(tool: Node,common: bool) -> f64 { left_of(tool,common,0.) }

/// `left`, each solid valid to a part in 10⁹ of its size or of `across`: where its edges are curves
/// fitted, they are to the working tolerance of what was combined, the set run past the block too.
fn left_of(tool: Node,common: bool,across: f64) -> f64 {
    let named = |id: i64,name: &str,node: Node| Named {id,name:name.into(),node,said:None};
    let of = |v: bool| if v { vec![2] } else { vec![] };
    let r = Recipe {root:3,nodes:vec![named(1,"stock",block()),named(2,"set",tool),
        named(3,"body",Node::Body(Body {stock:1,cut:of(!common),bound:of(common),..Default::default()}))]};
    let [a,b] = [r.build().unwrap(),Plan::new(&r,Mode::Plain).built().unwrap()].map(|b| {
        b.check(1e-9*b.size().max(across)).unwrap();
        volume(&b)
    });
    assert!((a-b).abs() <= 1e-9*a,"{a} against {b}");
    a
}

fn endless(set: Endless) -> Node { Node::Endless {set,uses:vec![Use {sources:vec![1],matrix:None,reach:None}],face:"set".into()} }

/// **A box ends a tool as material does** (#1953, `Use::reach`): what of a prism through everything, a
/// half-space and a cylinder is kept between two planes, which no node has an end for, each run past
/// the box said and no further; beside material, both; and read through a matrix as material is.
#[test]
fn a_box_ends_a_set_as_material_does() {
    let reach = |lo,hi| Use {reach:Some((lo,hi)),..Default::default()};
    let alone = |node: Node| Recipe {root:1,nodes:vec![Named {id:1,name:"set".into(),node,said:None}]}.build();
    let Node::Prism {profile,..} = block() else { unreachable!("a prism") };
    let through = |uses| Node::Through {profile:profile.clone(),uses};
    let span = |b: &cad_kernel::topo::Brep| { let (lo,hi) = b.bounds(); [lo[2],hi[2]] };
    let (lo,hi) = ([-10.,-10.,3.],[10.,10.,7.]);
    let pad = (400f64+400.+16.).sqrt()*4e-5;
    let b = alone(through(vec![reach(lo,hi)])).unwrap();
    b.check(1e-9*b.size()).unwrap();
    let [from,to] = span(&b);
    assert!((from-(3.-pad)).abs() < 1e-9 && (to-(7.+pad)).abs() < 1e-9,"{from} to {to}");
    // turned over and put 100 up, the box is from -7+100 to -3+100 where the profile's own plane stands
    let over = [1.,0.,0.,0., 0.,-1.,0.,0., 0.,0.,-1.,100.];
    let b = alone(through(vec![Use {matrix:Some(over),..reach([-10.,-10.,93.],[10.,10.,97.])}])).unwrap();
    let [from,to] = span(&b);
    assert!((from-(3.-pad)).abs() < 1e-9 && (to-(7.+pad)).abs() < 1e-9,"{from} to {to}");
    // the block from 0 to 10, and a box past it
    let uses = vec![Use {sources:vec![1],..Default::default()},reach([-10.,-10.,12.],[10.,10.,14.])];
    let named = |id: i64,name: &str,node: Node| Named {id,name:name.into(),node,said:None};
    let b = Recipe {root:2,nodes:vec![named(1,"stock",block()),named(2,"set",through(uses))]}.build().unwrap();
    let [from,to] = span(&b);
    assert!(from < 0. && from > -1e-2 && to > 14. && to < 14.01,"{from} to {to}");
    // and the sets a body is kept in common with
    let half = Node::Half {origin:[0.,0.,5.],keep:[0.,0.,-1.],uses:vec![reach([-10.,-10.,0.],[10.,10.,10.])],face:"low".into()};
    assert!((left(half,true)-2000.).abs() < 1e-6);
    let rod = Node::Endless {set:Endless::Cylinder {origin:[0.;3],axis:[0.,0.,1.],radius:4.},
        uses:vec![reach([-10.,-10.,0.],[10.,10.,10.])],face:"rod".into()};
    assert!((left(rod,true)-160.*PI).abs() < 1e-6);
    assert!(alone(through(vec![])).is_err() && alone(through(vec![Use::default()])).is_err());
}

/// **Material read from where it stands before a copy moves it** (#1913): the body is the block's copy
/// far off, turned, and what ends the tool is the block itself and the motion undone.  A cylinder and
/// a half-space reach the copy, which the block's own box is nowhere near.
#[test]
fn a_set_ended_by_material_a_motion_puts_elsewhere_reaches_it() {
    // (x,y,z) goes to (5000+z,y,-x), and back
    let there = [0.,0.,1.,5000., 0.,1.,0.,0., -1.,0.,0.,300.];
    let back = [0.,0.,-1.,300., 0.,1.,0.,0., 1.,0.,0.,-5000.];
    let uses = |m| vec![Use {sources:vec![1],matrix:m,reach:None}];
    let line = |m| Node::Endless {uses:uses(m),face:"set".into(),
        set:Endless::Cylinder {origin:[0.,0.,300.],axis:[1.,0.,0.],radius:4.}};
    let half = |m| Node::Half {origin:[5003.,0.,0.],keep:[-1.,0.,0.],uses:uses(m),face:"set".into()};
    let kept = |tool: Node| {
        let named = |id: i64,name: &str,node: Node| Named {id,name:name.into(),node,said:None};
        let r = Recipe {root:4,nodes:vec![named(1,"block",block()),named(2,"copy",Node::Placed {source:1,matrix:there}),
            named(3,"set",tool),named(4,"body",Node::Body(Body {stock:2,bound:vec![3],..Default::default()}))]};
        r.build().map(|b| { b.check(1e-9*b.size()).unwrap(); volume(&b) })
    };
    let whole = { let r = Recipe {root:1,nodes:vec![Named {id:1,name:"block".into(),node:block(),said:None}]}; r.build().unwrap() };
    let (lo,hi) = whole.bounds();
    let [wide,deep,high] = [0,1,2].map(|k| hi[k]-lo[k]);
    let near = |got: f64,want: f64| assert!((got-want).abs() <= 1e-6*want,"{got} against {want}");
    near(kept(line(Some(back))).unwrap(),PI*16.*high);
    near(kept(half(Some(back))).unwrap(),wide*deep*(3.-lo[2]));
    // (and ended by the block where it stands, the cylinder is nowhere near the copy)
    assert!(kept(line(None)).map_or(true,|v| v < 1.));
}

#[test]
fn a_set_with_no_end_reaches_past_its_material() {
    let near = |got: f64,want: f64| assert!((got-want).abs() <= 1e-9*want,"{got} against {want}");
    let upright = |z: f64| Endless::Cylinder {origin:[0.,0.,z],axis:[0.,0.,1.],radius:4.};
    // where on its line a cylinder is said to stand is nothing to it
    for z in [5.,-1e4] {
        near(left(endless(upright(z)),true),PI*160.);
        near(left(endless(upright(z)),false),4000.-PI*160.);
    }
    // aslant in the plane of y: a section of `π r² / cos` level, ten high
    let (s,c) = (0.6,0.8);
    let aslant = Endless::Cylinder {origin:[0.,0.,5.],axis:[s,0.,c],radius:3.};
    near(left(endless(aslant),true),PI*9./c*10.);
    // a cone up from the ground, one from far under it, and one that opens away from the block
    let cone = |z: f64,up: f64,half: f64| Endless::Cone {apex:[0.,0.,z],axis:[0.,0.,up],half};
    near(left(endless(cone(0.,1.,PI/4.)),true),PI*1000./3.);
    near(left(endless(cone(0.,1.,PI/4.)),false),4000.-PI*1000./3.);
    let (z,k) = (-1000f64,0.005f64);
    near(left(endless(cone(z,1.,k.atan())),true),PI*k*k*((10.-z).powi(3)+z.powi(3))/3.);
    near(left(endless(cone(-1.,-1.,PI/3.)),false),4000.);
    near(left(endless(Endless::Space),true),4000.);
}

/// All of space less a cylinder, as a region kept within nothing is written.
#[test]
fn space_less_a_cylinder_leaves_what_is_outside_it() {
    let piece = |set: Endless,keep: bool| Kept {node:endless(set),keep,face:None};
    let through = Endless::Cylinder {origin:[0.;3],axis:[0.,0.,1.],radius:4.};
    let v = left(Node::Region(vec![piece(Endless::Space,true),piece(through,false)]),true);
    assert!((v-(4000.-PI*160.)).abs() <= 1e-9*v,"{v}");
}

/// How far `(rho, z)`, off and along the axis from the apex, lies from the cone of half angle `half`
/// about it: below nothing within, its distance from the generator, a ray, either way.
fn from_cone(half: f64,rho: f64,z: f64) -> f64 {
    let (s,c) = half.sin_cos();
    let along = (rho*s+z*c).max(0.);
    let off = (rho-along*s).hypot(z-along*c);
    if rho*c < z*s { -off } else { off }
}

/// What the block holds of the cone from height `z0` up, `half` off the vertical, grown by `by`, each
/// level's disc within the block: the ball's cap up to the circle where the two touch, and the cone
/// from it.
fn upright_volume(z0: f64,half: f64,by: f64) -> f64 {
    let (s,c,t) = (half.sin(),half.cos(),half.tan());
    let touch = z0-by*s;
    let clip = |z: f64| z.clamp(0.,10.);
    let ball = |z: f64| by*by*z-(z-z0).powi(3)/3.;
    let cone = |z: f64| t*t*(z-z0+by/s).powi(3)/3.;
    assert!((from_cone(half,by*c,-by*s)-by).abs() < 1e-12);
    assert!(from_cone(half,10.,10.-z0) >= by,"its top level's disc is within the block");
    PI*(ball(clip(touch))-ball(clip(z0-by))+cone(10.)-cone(clip(touch)))
}

/// Upright in the block, held to closed forms: the apex within the block, on its face, under it with
/// the ball showing and not, the circle the two surfaces touch along on the block's face, and grown by
/// next to nothing and by more than the block.
#[test]
fn a_cone_grown_is_a_cone_further_back_rounded_by_a_ball() {
    let quarter = PI/4.;
    let of = |z0: f64,half: f64,by: f64| Endless::ConeGrown {apex:[0.,0.,z0],axis:[0.,0.,1.],half,by};
    for (what,z0,half,by) in [
        ("within",3.,quarter,1.),("within, its ball through the face",0.5,0.6,1.),
        ("on the face",0.,0.6,1.5),("under it, the ball showing",-0.5,0.6,0.8),
        ("under it, the cone alone",-3.,0.5,2.),("over it, opening away",11.,quarter,3.),
        ("the circle on the face",0.5,PI/6.,1.),
        ("the ball touching the face",1.,0.6,1.),
        ("by a thousandth",2.,quarter,1e-3),("by a millionth",2.,quarter,1e-6),
        ("past the block's size",59.,quarter,50.),("near square",9.5,1.5,0.1),("narrow",4.,0.01,2.)] {
        let want = upright_volume(z0,half,by);
        let (within,without) = (left(endless(of(z0,half,by)),true),left(endless(of(z0,half,by)),false));
        let near = |got: f64,want: f64| assert!((got-want).abs() <= 1e-9*4000.,"{what}: {got} against {want}");
        near(within,want);
        near(without,4000.-want);
    }
}

/// Aslant and off the middle, held to the block's upright lines, each cut where the distance from the
/// cone is the growth: convex, so the least of it along a line parts the two.
#[test]
fn a_cone_grown_aslant_holds_the_points_within_reach_of_the_cone() {
    let (apex,axis,half) = ([2.,-3.,6.],[0.6,0.,-0.8],0.7);
    for by in [0.5,2.,7.] {
        let from = |x: f64,y: f64,z: f64| {
            let q = [x-apex[0],y-apex[1],z-apex[2]];
            let along: f64 = (0..3).map(|k| q[k]*axis[k]).sum();
            let rho = (0..3).map(|k| (q[k]-along*axis[k]).powi(2)).sum::<f64>().sqrt();
            from_cone(half,rho,along)-by
        };
        let n = 300;
        let mut want = 0.;
        for i in 0..n { for j in 0..n {
            let at = |k: usize| -10.+20.*(k as f64+0.5)/n as f64;
            let f = |z: f64| from(at(i),at(j),z);
            let (mut a,mut b) = (0.,10.);
            for _ in 0..60 {
                let (p,q) = (a+(b-a)/3.,b-(b-a)/3.);
                if f(p) < f(q) { b = q } else { a = p }
            }
            let low = 0.5*(a+b);
            if f(low) >= 0. { continue }
            let end = |mut out: f64| {
                if f(out) <= 0. { return out }
                let mut within = low;
                for _ in 0..40 { let m = 0.5*(out+within); if f(m) > 0. { out = m } else { within = m } }
                within
            };
            want += (end(10.)-end(0.))*(20./n as f64).powi(2);
        }}
        let set = Endless::ConeGrown {apex,axis,half,by};
        let run = Recipe {root:2,nodes:[(1,block()),(2,endless(set))].map(|(id,node)|
            Named {id,name:"set".into(),node,said:None}).to_vec()};
        let across = run.build().unwrap().size();
        let got = left_of(endless(set),true,across);
        assert!((got-want).abs() <= 2e-4*want,"grown {by}: {got} against {want}");
        assert!((left_of(endless(set),false,across)-(4000.-got)).abs() <= 1e-9*4000.);
    }
}

/// A cone grown by nothing is no cone grown, and one no narrower than square is none either.
#[test]
fn a_cone_grown_by_no_length_is_refused() {
    let built = |half: f64,by: f64| {
        let nodes = vec![Named {id:1,name:"stock".into(),node:block(),said:None},
            Named {id:2,name:"set".into(),said:None,
                   node:endless(Endless::ConeGrown {apex:[0.;3],axis:[0.,0.,1.],half,by})}];
        Recipe {root:2,nodes}.build().map(|_| ()).map_err(|e| e.to_string())
    };
    assert!(built(0.5,1.).is_ok());
    for by in [0.,-1.,f64::NAN] { assert!(built(0.5,by).unwrap_err().contains("grown by no length")) }
    assert!(built(PI/2.,1.).unwrap_err().contains("no narrower than square"));
}
