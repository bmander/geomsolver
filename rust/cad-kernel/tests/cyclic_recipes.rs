//! **A recipe some node of which is built from itself is refused by that node** (#1891,
//! `plan::cyclic`): no order builds it, and the plan, which walks down from the root, would walk it
//! without end. The refusal names a solid of the cycle, however long the cycle is and whatever
//! closes it, and a cycle the root is not built of is no refusal of the root.
use cad_kernel::props::volume;
use cad_kernel::recipe::plan::{Mode,Plan};
use cad_kernel::recipe::{Body,Edge,Lowered,Named,Node,Recipe,Section,Stroke,Use};
use cad_kernel::About;

/// A square `half` either side of the z axis, in the plane of the ground.
fn square(half: f64) -> Section {
    let p = [[-half,-half,0.],[half,-half,0.],[half,half,0.],[-half,half,0.]];
    let line = |i: usize| Edge {name:format!("s{i}"),shape:Stroke::Line {start:p[i],end:p[(i+1)%4]}};
    Section {origin:[0.;3],normal:[0.,0.,1.],loops:vec![(0..4).map(line).collect()]}
}

fn block() -> Node { Node::Prism {profile:square(10.),from:0.,to:10.,draft:None} }
fn drill(sources: Vec<i64>) -> Node { Node::Through {profile:square(1.),uses:vec![Use {sources,matrix:None,reach:None}]} }
fn placed(source: i64) -> Node { Node::Placed {source,matrix:[1.,0.,0.,5.,0.,1.,0.,0.,0.,0.,1.,0.]} }
fn cut(stock: i64,by: i64) -> Body { Body {stock,cut:vec![by],..Default::default()} }
fn named(id: i64,name: &str,node: Node) -> Named { Named {id,name:name.into(),node,said:None} }

/// `r` refused under either plan about node `of`, in words starting with `says`.
fn refused(r: &Recipe,of: i64,says: &str) {
    for mode in [Mode::Planned,Mode::Plain] {
        let why = Plan::new(r,mode).built().expect_err("a node built from itself");
        assert_eq!(why.node,of,"{why}");
        assert!(why.to_string().starts_with(says),"{why}");
    }
    let why = r.build().expect_err("a node built from itself");
    assert!(why.msg.starts_with(says) && why.about == [About::Node(of)],"{why:?}");
}

/// The recipe of the issue: a drill through everything ended by a fill rolled on the body it cuts.
#[test]
fn a_drill_ended_by_a_round_of_what_it_cuts_is_refused_by_name() {
    let fill = Node::Lowered(Lowered {pieces:vec![],corners:vec![],rolled:vec![],joins:vec![],gaps:vec![],stratum:Some(cut(1,3)),beyond:vec![]});
    let r = Recipe {root:4,nodes:vec![named(1,"block",block()),named(2,"fill",fill),named(3,"drill",drill(vec![1,2])),
        named(4,"part",Node::Body(Body {on_late:vec![2],..cut(1,3)}))]};
    let why = r.build().expect_err("a cycle").msg;
    assert!(why.contains("built from itself") && why.contains("`drill`") && why.contains("`fill`"),"{why}");
    assert!(!why.contains("`part`"),"what reads the cycle is none of it: {why}");
}

#[test]
fn a_cycle_of_any_kind_and_length_is_refused_by_the_name_of_a_solid_in_it() {
    // a node of itself; a placement of a placement of it; and a body ended by its own drill
    refused(&Recipe {root:1,nodes:vec![named(1,"twin",placed(1))]},1,"`twin`: recipe: it is built from itself");
    refused(&Recipe {root:2,nodes:vec![named(1,"one",placed(2)),named(2,"two",placed(1))]},2,
        "`two`: recipe: it is built from itself, through `one`");
    refused(&Recipe {root:3,nodes:vec![named(1,"block",block()),named(2,"drill",drill(vec![3])),
        named(3,"part",Node::Body(cut(1,2)))]},3,"`part`: recipe: it is built from itself, through `drill`");
    // a node of no name says nothing: the one that has a name does
    refused(&Recipe {root:2,nodes:vec![named(1,"one",placed(2)),named(2,"",placed(1))]},1,"`one`: recipe: ");
    // and one longer than any stack
    let n = 20_000;
    let nodes = (0..n).map(|i| named(i,&format!("n{i}"),placed((i+1)%n))).collect();
    refused(&Recipe {root:0,nodes},0,"`n0`: recipe: it is built from itself, through `n1`, `n2`, `n3`, `n4` and 19995 more");
}

/// A node read by two is no cycle, nor is one the root is not built of; and nodes listed after their
/// readers are built all the same.
#[test]
fn what_only_looks_like_a_cycle_is_built() {
    let r = Recipe {root:5,nodes:vec![named(5,"part",Node::Body(Body {on:vec![2],..cut(1,3)})),named(3,"drill",drill(vec![1,2])),
        named(2,"beside",placed(1)),named(1,"block",block()),named(7,"stray",placed(7))]};
    for mode in [Mode::Planned,Mode::Plain] {
        let v = volume(&Plan::new(&r,mode).built().unwrap());
        assert!((v-(25.*20.-4.)*10.).abs() < 1e-9*v,"{v}");
    }
}
