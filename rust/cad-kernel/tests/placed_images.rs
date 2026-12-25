//! **A placement that reflects gives the solid's image** (#1056, `recipe::Node::Placed`): a B-rep
//! of its own hand, valid and of its source's volume, each vertex its source's reflected, whether
//! the recipe is built node by node or by its plan, and wherever in a body it stands.
use cad_kernel::geom::Rigid;
use cad_kernel::props::volume;
use cad_kernel::recipe::plan::{Mode,Plan};
use cad_kernel::recipe::{Body,Edge,Named,Node,Recipe,Section,Stroke};

/// The reflection in the plane `x = 1`, row-major.
const ACROSS: [f64;12] = [-1.,0.,0.,2., 0.,1.,0.,0., 0.,0.,1.,0.];

fn wedge(at: f64) -> Node {
    let p = [[at,0.,0.],[at+7.,1.,0.],[at+2.,5.,0.]];
    let line = |i: usize| Edge {name:format!("e{i}"),shape:Stroke::Line {start:p[i],end:p[(i+1)%3]}};
    let profile = Section {origin:[0.;3],normal:[0.,0.,1.],loops:vec![(0..3).map(line).collect()]};
    Node::Prism {profile,from:0.,to:3.,draft:None}
}

fn named(id: i64,name: &str,node: Node) -> Named { Named {id,name:name.into(),node,said:None} }

#[test]
fn a_reflecting_placement_is_the_solids_image() {
    let m = Rigid::from_rows(&ACROSS);
    assert!(m.reflects() && !m.then(&m).reflects() && !Rigid::identity().reflects());
    let source = Recipe {root:1,nodes:vec![named(1,"a",wedge(4.))]}.build().unwrap();
    let image = Recipe {root:2,nodes:vec![named(1,"a",wedge(4.)),
        named(2,"b",Node::Placed {source:1,matrix:ACROSS})]};
    // area (7·5 − 1·2)/2 = 16.5, three deep
    for b in [image.build().unwrap(),Plan::new(&image,Mode::Plain).built().unwrap()] {
        b.check(1e-9*b.size()).unwrap();
        assert!((volume(&b)-49.5).abs() < 1e-9,"{}",volume(&b));
        for (v,w) in source.vertices().iter().zip(b.vertices()) {
            let r = m.point(v.p);
            assert!((0..3).all(|k| (r[k]-w.p[k]).abs() < 1e-12),"{r:?} against {:?}",w.p);
        }
    }
}

/// A body bounded by the image: what a cut asks of the placement is asked of the source whole,
/// since a region's solids are not carried through a reflection.
#[test]
fn a_body_is_cut_by_an_image() {
    let block = |lo: f64,hi: f64| {
        let p = [[lo,-10.,-5.],[hi,-10.,-5.],[hi,10.,-5.],[lo,10.,-5.]];
        let line = |i: usize| Edge {name:format!("s{i}"),shape:Stroke::Line {start:p[i],end:p[(i+1)%4]}};
        let profile = Section {origin:[0.,0.,-5.],normal:[0.,0.,1.],loops:vec![(0..4).map(line).collect()]};
        Node::Prism {profile,from:0.,to:10.,draft:None}
    };
    // the wedge spans x 4..11, its image −9..−2
    for (lo,hi,left) in [(-20.,20.,8000.-49.5),(0.,20.,4000.)] {
        let r = Recipe {root:4,nodes:vec![named(1,"stock",block(lo,hi)),named(2,"a",wedge(4.)),
            named(3,"b",Node::Placed {source:2,matrix:ACROSS}),
            named(4,"body",Node::Body(Body {stock:1,cut:vec![3],..Default::default()}))]};
        let b = Plan::new(&r,Mode::Plain).built().unwrap();
        b.check(1e-9*b.size()).unwrap();
        assert!((volume(&b)-left).abs() < 1e-6,"{} against {left}",volume(&b));
    }
}
