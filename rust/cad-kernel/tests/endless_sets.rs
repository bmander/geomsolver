//! **A set with no end is ended past the material it is kept with** (#1870, `Node::Endless`): a
//! cylinder, a cone or all of space over the box of the nodes named, so a body in common with it,
//! or less it, meets the set's own surface and none of its ends — held to volumes by hand, the set
//! standing in the middle of the material, aslant of it and far from it.
use cad_kernel::props::volume;
use cad_kernel::recipe::plan::{Mode,Plan};
use cad_kernel::recipe::{Body,Edge,Endless,Kept,Named,Node,Recipe,Section,Stroke};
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
fn left(tool: Node,common: bool) -> f64 {
    let named = |id: i64,name: &str,node: Node| Named {id,name:name.into(),node,said:None};
    let of = |v: bool| if v { vec![2] } else { vec![] };
    let r = Recipe {root:3,nodes:vec![named(1,"stock",block()),named(2,"set",tool),
        named(3,"body",Node::Body(Body {stock:1,cut:of(!common),bound:of(common),..Default::default()}))]};
    let [a,b] = [r.build().unwrap(),Plan::new(&r,Mode::Plain).built().unwrap()].map(|b| {
        b.check(1e-9*b.size()).unwrap();
        volume(&b)
    });
    assert!((a-b).abs() <= 1e-9*a,"{a} against {b}");
    a
}

fn endless(set: Endless) -> Node { Node::Endless {set,sources:vec![1],face:"set".into()} }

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
