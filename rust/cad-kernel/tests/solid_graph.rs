//! **One solid graph, built by what its root needs** (#1068, `brep::recipe::plan`, `brep::graph`):
//! a sweep a node of the recipe (`Node::Swept`, G1), built whole by its own road (the door) where
//! it is asked whole, and where a body cuts it only where the body reaches, by the first rule whose
//! precondition holds (G2). Each rule held to the plan with no rule applied (`Mode::Plain`: every
//! sweep built whole, then the Boolean) as sets — volume, area and membership at sampled points —
//! on a case that reaches it; the plan deterministic; a refusal the value of the node it stopped
//! at, with its witness. The Rust frontend's handles write the same graph (G3), and a drawing's
//! closed sweeps are `Swept` nodes of its body's graph (G4), each class `dispatch::sweep` admits a
//! sweep to the rule it is built by.
use cad_kernel::boolean::Op;
use cad_kernel::graph::combined;
use cad_kernel::build::{disc,prism,revolve,torus};
use cad_kernel::geom::tolerance;
use cad_kernel::graph::Solid;
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::recipe::plan::{self,By,Mode,Plan,Rule};
use cad_kernel::recipe::{Named,Node,Recipe,Swept};
use cad_kernel::swept::door;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use std::collections::BTreeSet;
use std::f64::consts::TAU;

type V = [f64;3];

use crate::brep::{block,total_area as area};

use crate::swept_rings::polygon;
use crate::swept_through::slide;

/// A case: a blank, a tool, its motion and roll, built at the tolerance of their size.
struct Case { name: &'static str,blank: Brep,tool: Brep,path: Trajectory,roll: [f64;2] }

impl Case {
    fn tol(&self) -> f64 { tolerance(self.blank.size().max(self.tool.size())) }
    /// The graph `blank − sweep(tool)`, its sweep at the door's bar.
    fn recipe(&self) -> Recipe { plan::cut_recipe(&self.blank,&self.tool,&self.path,self.roll,None,self.tol()) }
    /// The graph built in `mode`, and the rules it took.
    fn built(&self,mode: Mode) -> (Brep,Vec<plan::Taken>) {
        let recipe = self.recipe();
        let mut p = Plan::new(&recipe,mode).unnamed();
        let b = p.built().unwrap_or_else(|r| panic!("`{}` ({mode:?}): {r}",self.name));
        (b,p.taken().to_vec())
    }
}

/// brep-bench's `swept/drum-pushed-through-plate`: a drum slid straight up wholly through a plate.
fn drum_pushed_through() -> Case {
    Case {name:"drum pushed through a plate",blank:block([0.,-5.,0.],[20.,5.,4.]),
        tool:prism(&disc([6.,0.,-5.],[1.,0.,0.],2.),0.,8.).unwrap(),path:slide([6.,0.,-5.],[0.,0.,16.]),roll:[0.,TAU]}
}

/// brep-bench's `swept/end-mill-slid-across-block`: a flat mill slid along x across a block.
fn end_mill_slid() -> Case {
    Case {name:"end mill slid across a block",blank:block([0.,-5.,0.],[20.,5.,10.]),
        tool:prism(&disc([-5.,0.,7.],[0.,0.,1.],2.),0.,8.).unwrap(),path:slide([-5.,0.,7.],[30.,0.,0.]),roll:[0.,TAU]}
}

/// brep-bench's `swept/v-wheel-slid-across-block`: a V wheel (two cones) slid along x across a block.
fn v_wheel_slid() -> Case {
    let half = 3.*30f64.to_radians().tan();
    let triangle = polygon(&[[-8.,0.,8.],[-8.,half,11.],[-8.,-half,11.]]);
    Case {name:"V wheel slid across a block",blank:block([0.,-5.,0.],[20.,5.,10.]),
        tool:revolve(&triangle,[-8.,0.,14.],[0.,1.,0.],TAU).unwrap(),path:slide([-8.,0.,14.],[36.,0.,0.]),roll:[0.,TAU]}
}

/// brep-bench's `swept/bar-swung-partway-into-ring-sector`: a box turned about z partway into a
/// ring sector.
fn bar_swung_partway() -> Case {
    let section = polygon(&[[8.,0.,-1.],[12.,0.,-1.],[12.,0.,1.],[8.,0.,1.]]);
    Case {name:"bar swung partway into a ring sector",blank:revolve(&section,[0.;3],[0.,0.,1.],TAU/6.).unwrap(),
        tool:block([10.,-0.5,-0.6],[11.,0.5,0.6]),
        path:Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.}),
        roll:[-140f64.to_radians(),30f64.to_radians()]}
}

/// brep-bench's `swept/torus-screwed-through-rod`: a ring set along a helix and screwed through a
/// rod, a tool the closed class reads no candidate for: the contact's road's.
fn torus_screwed() -> Case {
    let h = (TAU*5.5/30.).atan();
    Case {name:"torus screwed through a rod",blank:prism(&disc([0.;3],[0.,0.,1.],5.),0.,20.).unwrap(),
        tool:torus([11.5,0.,0.],[0.,h.cos(),-h.sin()],6.,2.).unwrap(),
        path:Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:30.}),
        roll:[-108f64.to_radians(),348f64.to_radians()]}
}

/// A ring leaning 60° to a slide, past its fold (`swept_slid`'s), slid wholly through a plate: a
/// tool whose sheet folds, the arrangement's refusal, and the plate less its shadow along the slide.
fn ring_slid_through() -> Case {
    let (s,c) = 60f64.to_radians().sin_cos();
    Case {name:"ring slid through a plate past its fold",blank:block([-6.,-6.,0.],[6.,6.,1.]),
        tool:torus([0.,0.,-6.],[s,0.,c],3.,1.).unwrap(),path:slide([0.,0.,-6.],[0.,0.,12.]),roll:[0.,TAU]}
}

/// brep-bench's `swept/coil-spring-pushed-aslant-through-plate`, a half turn of its wire: a canal
/// surface, which the arrangement reads no candidate for, pushed aslant wholly through a plate.
fn wire_pushed_through() -> Case {
    let push = [3.,1.,18.];
    Case {name:"wire pushed aslant through a plate",blank:block([-15.,-15.,0.],[15.,15.,4.]),
        tool:cad_kernel::build::canal([2.,0.,-12.],0.4,[0.;3],[0.,0.,1.],TAU/2.,0.75,"wire").unwrap(),
        path:slide([2.,0.,-12.],push),roll:[0.,TAU]}
}

/// brep-bench's `swept/pin-swung-through-ring-sector`: a pin about an axis square to the turn,
/// swung through a ring sector.
fn pin_swung_through() -> Case { swung_through("pin swung through a ring sector",prism(&disc([6.,0.,0.],[1.,0.,0.],0.5),0.,5.).unwrap()) }

/// A tapered pin beside the turn's axis, swung through the same sector: its end rims' rings beside a
/// cone the arrangement reads no meeting for, so it is the contact's road's, trimmed to the sector's
/// reach.
fn taper_swung_through() -> Case {
    swung_through("tapered pin swung through a ring sector",cad_kernel::build::cone([6.,0.7,0.],[1.,0.,0.],0.5,0.4,5.).unwrap())
}

/// `tool` turned 280° about z through a ring sector.
fn swung_through(name: &'static str,tool: Brep) -> Case {
    let section = polygon(&[[8.,0.,-1.],[12.,0.,-1.],[12.,0.,1.],[8.,0.,1.]]);
    Case {name,blank:revolve(&section,[0.;3],[0.,0.,1.],TAU/6.).unwrap(),tool,
        path:Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.}),
        roll:[-140f64.to_radians(),140f64.to_radians()]}
}

/// A ball-end mill plunged into a plate, run along a slot and drawn out (`swept_closed`'s): a
/// toolpath of moves, each its own piece.
fn ball_end_mill_run() -> Case {
    let tip = [20.,20.,5.];
    let (path,roll) = crate::swept_closed::moves(&[tip,[20.,20.,-2.],[30.,20.,-2.],[30.,20.,5.]]);
    Case {name:"ball-end mill run along a slot",blank:block([0.,0.,-10.],[50.,40.,0.]),
        tool:crate::swept_closed::ball_end_mill(tip,3.,30.),path,roll}
}

/// **Two solids are one set**: their volumes and areas agree to `rel`, and of 2000 points drawn in
/// the box both stand in (a fixed sequence), none on either boundary is read in one and out of
/// the other.
fn same_set(a: &Brep,b: &Brep,rel: f64,what: &str) {
    let (va,vb) = (volume(a),volume(b));
    assert!((va-vb).abs() <= rel*vb.abs().max(1.),"{what}: volume {va} against {vb}");
    let (aa,ab) = (area(a),area(b));
    assert!((aa-ab).abs() <= rel*ab.abs().max(1.),"{what}: area {aa} against {ab}");
    let ((l1,h1),(l2,h2)) = (a.bounds(),b.bounds());
    let (lo,hi): (V,V) = (std::array::from_fn(|k| l1[k].min(l2[k])),std::array::from_fn(|k| h1[k].max(h2[k])));
    let tol = tolerance(a.size().max(b.size()));
    let (la,lb) = (Located::new(a,tol),Located::new(b,tol));
    let mut rng = cad_kernel::util::rng::Rng::new(1068);
    let (mut read,mut inside) = (0,0);
    for _ in 0..2000 {
        let p: V = std::array::from_fn(|k| rng.uniform(lo[k],hi[k]));
        let (x,y) = (la.solid_place(p),lb.solid_place(p));
        if x == Place::On || y == Place::On { continue }
        assert_eq!(x,y,"{what}: {p:?} read {x:?} in one and {y:?} in the other");
        read += 1;
        if x == Place::In { inside += 1 }
    }
    assert!(read > 1500 && inside > 0,"{what}: {read} points read, {inside} inside");
}

/// The rules a plan took, and whether it built the sweep whole by its own road.
fn rules(taken: &[plan::Taken]) -> (BTreeSet<Rule>,bool) {
    let by = plan::answered(taken);
    (by.keys().filter_map(|b| match b { By::Rule(r) => Some(*r),By::Own => None }).collect(),
        taken.iter().any(|t| t.by == By::Own && !t.within && matches!(t.node,2)))
}

/// **A given solid stands by the motion its node says** (#993 stage 5): turned and moved, it is the
/// solid its B-rep moved so is, and told apart from the one left where it was given.
#[test]
fn a_given_solid_stands_by_its_motion() {
    use cad_kernel::geom::Rigid;
    let given = cad_kernel::recipe::Given::of(std::sync::Arc::new(block([0.,0.,0.],[40.,30.,20.])));
    let turned = cad_kernel::recipe::Given {by:Rigid::turn([5.,0.,0.],[0.,0.,1.],TAU/4.),..given.clone()};
    let built = |g: &cad_kernel::recipe::Given| {
        let leaf = Named {id:0,name:"given".into(),said:None,node:Node::Given(g.clone())};
        Plan::new(&Recipe {root:0,nodes:vec![leaf]},Mode::Planned).unnamed().built().unwrap_or_else(|r| panic!("{r}"))
    };
    let (at_home,stood) = (built(&given),built(&turned));
    assert_eq!(format!("{at_home:?}"),format!("{:?}",given.brep));
    stood.check(1e-9).unwrap();
    assert!((volume(&stood)-24000.).abs() < 1e-6);
    // a quarter turn about (5, 0): x from 5-30 to 5, y from -5 to 35
    let (lo,hi) = stood.bounds();
    for (got,want) in lo.iter().chain(&hi).zip([-25.,-5.,0.,5.,35.,20.]) { assert!((got-want).abs() < 1e-9,"{lo:?} {hi:?}") }
    assert_ne!(format!("{given:?}"),format!("{turned:?}"),"the two are two nodes");
}

/// **A `Swept` node asked whole is its door's solid** (G1): the recipe whose root is the sweep of
/// a leaf tool is built by the door, to the bit (`swept::door::whole`, the old `sweep`).
#[test]
fn a_swept_node_asked_whole_is_its_doors_solid() {
    let c = bar_swung_partway();
    let tol = c.tol();
    let leaf = Named {id:0,name:"tool".into(),said:None,node:Node::Given(cad_kernel::recipe::Given::of(
        std::sync::Arc::new(c.tool.clone())))};
    let swept = Named {id:1,name:"swept".into(),said:None,node:Node::Swept(Swept {tool:0,path:c.path.clone(),roll:c.roll,bar:None,tol})};
    let recipe = Recipe {root:1,nodes:vec![leaf,swept]};
    for mode in [Mode::Planned,Mode::Plain] {
        let built = Plan::new(&recipe,mode).unnamed().built().unwrap_or_else(|r| panic!("{r}"));
        let door = door::whole(&c.tool,&c.path,c.roll,tol).unwrap();
        assert_eq!(format!("{built:?}"),format!("{door:?}"),"{mode:?}: the sweep asked whole is the door's solid");
    }
}

/// **A body cutting a `Swept` node, with no rule, is the sweep then the Boolean** (G1, the plain
/// plan): built whole by its door, then cut from the blank by `boolean::combined`, to the bit.
#[test]
fn a_body_cutting_a_sweep_with_no_rule_is_the_sweep_then_the_boolean() {
    let c = drum_pushed_through();
    let tol = c.tol();
    let (plain,taken) = c.built(Mode::Plain);
    let whole = door::whole(&c.tool,&c.path,c.roll,tol).unwrap();
    let apart = combined(&c.blank,&whole,Op::Cut,tol).unwrap();
    assert_eq!(format!("{plain:?}"),format!("{apart:?}"));
    assert!(rules(&taken).0.is_empty(),"no rule in the plain plan: {taken:?}");
}

/// Each case built planned and built plain: the planned taking `rule`, and the two one set.
fn held(cases: Vec<(Case,Rule)>) {
    for (c,rule) in cases {
        let clock = std::time::Instant::now();
        let (planned,taken) = c.built(Mode::Planned);
        let at = clock.elapsed();
        let (plain,_) = c.built(Mode::Plain);
        eprintln!("{}: {:?}, planned {at:?}, plain {:?}",c.name,plan::answered(&taken),clock.elapsed()-at);
        assert!(rules(&taken).0.contains(&rule),"`{}` takes the {rule:?} rule: {taken:?}",c.name);
        same_set(&planned,&plain,1e-9,c.name);
    }
}

/// **The arrangement and the reach trim are held to the plain plan as sets, on cases that reach
/// them** (G2): the one arrangement where a drum, a V wheel and a mill slide and a box and a pin turn
/// into their blanks, and the reach trim where a tapered pin is swung through a ring sector; each
/// built planned and built plain, and the two one set.
#[test]
fn the_arrangement_and_the_reach_trim_are_held_to_the_plain_plan_as_sets() {
    held(vec![(drum_pushed_through(),Rule::Arrangement),(v_wheel_slid(),Rule::Arrangement),
        (end_mill_slid(),Rule::Arrangement),(bar_swung_partway(),Rule::Arrangement),
        (pin_swung_through(),Rule::Arrangement),(taper_swung_through(),Rule::ReachTrim)]);
}

/// **The shadow and the toolpath's pieces are held to the plain plan as sets** (G2): half a turn of
/// the coil spring's wire pushed aslant wholly through a plate (its shadow, 0.5 s against the plain
/// plan's 7 s), and a ball-end mill plunged, run along a slot and drawn out (piece by piece, 0.03 s
/// against 74 s: the plain plan sweeps the whole toolpath).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 80 s: the plain plan's whole toolpath and wire")]
fn the_shadow_and_the_pieces_are_held_to_the_plain_plan_as_sets() {
    held(vec![(wire_pushed_through(),Rule::Shadow),(ball_end_mill_run(),Rule::Pieces)]);
}

/// **The clip is held to the plain plan as sets** (G2): a ring screwed through a rod, a tool the
/// arrangement reads no candidate for (1.5 s against the plain plan's 4 s).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 10 s: a ring screwed through a rod, planned and plain")]
fn the_clip_is_held_to_the_plain_plan_as_sets() {
    held(vec![(torus_screwed(),Rule::Clip)]);
}

/// **A ring past its fold slid through a plate is no shadow's** (the shadow's precondition): the
/// ring's contact seen along the slide turns at cusps — the hole of its shadow, the points of the
/// ellipse 3 by 1.5 more than 1 from it, a swallowtail's — which the shadow's fitted pieces did not
/// hold (it took 8.4e-3 too much). Its sheet folds, so the shadow declines and the reach trim
/// builds it, one set with the plain plan; and the plate keeps 144 less the shadow, the ellipse's
/// outer parallel at 1 less that hole, worked apart from the build (Steiner's `π a b + P + π`, the
/// hole by quadrature): 114.943021.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 13 s: a folded ring's contact road, planned and plain")]
fn a_ring_past_its_fold_is_no_shadows() {
    let c = ring_slid_through();
    let (planned,taken) = c.built(Mode::Planned);
    assert!(!rules(&taken).0.contains(&Rule::Shadow),"{taken:?}");
    let (plain,_) = c.built(Mode::Plain);
    same_set(&planned,&plain,1e-9,c.name);
    let v = volume(&planned);
    assert!((v-114.943021).abs() <= 1e-6*v,"{v} against 114.943021");
}

/// **The plan is deterministic**: the same graph built twice is the same B-rep, to the bit, and takes
/// the same rules in the same order.
#[test]
fn the_plan_is_deterministic() {
    for c in [bar_swung_partway(),drum_pushed_through()] {
        let (a,ta) = c.built(Mode::Planned);
        let (b,tb) = c.built(Mode::Planned);
        assert_eq!(format!("{a:?}"),format!("{b:?}"),"{}",c.name);
        assert_eq!(format!("{ta:?}"),format!("{tb:?}"),"{}",c.name);
    }
}

/// **A refusal is the value of the node it stopped at, with its witness**: a tool sweeping past
/// the budget the plan is given refuses at the sweep (node 2), named as its writer called it.
#[test]
fn a_refusal_names_its_node() {
    let c = bar_swung_partway();
    let recipe = c.recipe();
    let mut tiny = cad_kernel::swept::closed::BUDGET;
    tiny.0.iter_mut().for_each(|x| *x = 1);
    let r = Plan::new(&recipe,Mode::Planned).unnamed().budget(tiny).built().expect_err("refused past its budget");
    assert_eq!(r.node,2,"{r}");
    assert!(r.called.contains("swept"),"{r}");
    assert!(matches!(r.why,plan::Why::Swept(cad_kernel::swept::closed::Unbuilt::Budget {..})),"{r:?}");
}

/// **The Rust frontend writes the graph** (G3): `graph::sweep` returns a handle and nothing is
/// built until the root is; `graph::combined` over a B-rep and a handle is the root, planned —
/// the same solid as the graph written by hand, and as the handles' own `cut`. A B-rep enters as a
/// leaf; one node read twice is lowered once.
#[test]
fn the_rust_frontend_writes_the_same_graph() {
    let c = bar_swung_partway();
    let tol = c.tol();
    let swept = cad_kernel::graph::sweep(&c.tool,&c.path,c.roll,tol).unwrap();
    let by_call = combined(&c.blank,&swept,Op::Cut,tol).unwrap();
    let (by_hand,_) = c.built(Mode::Planned);
    assert_eq!(format!("{by_call:?}"),format!("{by_hand:?}"));
    let blank = Solid::from(c.blank.clone());
    let by_handle = blank.cut(&swept,tol).built().unwrap();
    assert_eq!(format!("{by_handle:?}"),format!("{by_hand:?}"));
    // one node read twice, lowered once: the blank less the sweep, then less it again
    let twice = blank.cut(&swept,tol).cut(&swept,tol);
    let recipe = twice.recipe().unwrap();
    assert_eq!(recipe.nodes.iter().filter(|n| matches!(n.node,Node::Swept(_))).count(),1);
    same_set(&twice.built().unwrap(),&by_hand,1e-9,"cut twice");
}

/// **A node's identity is what it is made of** (G5, `recipe::identities`): the graph `blank −
/// sweep` written with its nodes numbered otherwise names its root, its sweep and its body's
/// stratum alike (`StratumKey`), and a number of the sweep changed names them otherwise. Within one
/// graph, two nodes written alike are one: the handles' blank written twice, each read by its own
/// cut, is built once by the plan, and the two cuts' sweep once.
#[test]
fn a_nodes_identity_is_what_it_is_made_of() {
    use cad_kernel::recipe::{identities,Strata};
    let c = bar_swung_partway();
    let recipe = c.recipe();
    // the same graph, its ids moved by 10 and the tool written first
    let moved = Recipe {root:recipe.root+10,nodes:[1usize,0,2,3].iter().map(|&k| {
        let n = &recipe.nodes[k];
        Named {id:n.id+10,name:n.name.clone(),said:None,node:n.node.relabeled(&|x| x+10)}
    }).collect()};
    let (a,b) = (identities(&recipe),identities(&moved));
    for id in 0..4 { assert_eq!(a[&id],b[&(id+10)],"node {id}") }
    let Node::Body(body) = &recipe.nodes[3].node else { panic!("a body") };
    let Node::Body(body10) = &moved.nodes[3].node else { panic!("a body") };
    assert_eq!(Strata::of(&recipe).key(body,0.),Strata::of(&moved).key(body10,0.));
    assert_ne!(Strata::of(&recipe).key(body,0.),Strata::of(&recipe).key(body,1e-9),"the floor is part of it");
    // a number of the sweep changed: another sweep, another body
    let other = plan::cut_recipe(&c.blank,&c.tool,&c.path,[c.roll[0],c.roll[1]+1e-12],None,c.tol());
    let o = identities(&other);
    assert_eq!(o[&0],a[&0],"the same blank");
    assert_ne!(o[&2],a[&2],"another sweep");
    assert_ne!(o[&3],a[&3],"another body");
    // one graph writing the blank twice: built once
    let tol = c.tol();
    let swept = cad_kernel::graph::sweep(&c.tool,&c.path,c.roll,tol).unwrap();
    let (first,second) = (Solid::from(c.blank.clone()),Solid::from(c.blank.clone()));
    let both = first.cut(&swept,tol).union(&second.cut(&swept,tol),tol);
    let recipe = both.recipe().unwrap();
    assert_eq!(recipe.nodes.iter().filter(|n| matches!(n.node,Node::Given(_))).count(),3,"two blanks and a tool written");
    let mut p = Plan::new(&recipe,Mode::Planned).unnamed();
    let built = p.built().unwrap();
    let ids = identities(&recipe);
    let givens: Vec<i64> = recipe.nodes.iter().filter(|n| matches!(n.node,Node::Given(_))).map(|n| n.id).collect();
    assert_eq!(givens.iter().map(|g| ids[g]).collect::<BTreeSet<_>>().len(),2,"the blanks one node");
    let cuts: Vec<i64> = recipe.nodes.iter().filter(|n| matches!(&n.node,Node::Body(b) if !b.cut.is_empty())).map(|n| n.id).collect();
    assert_eq!(cuts.len(),2);
    assert_eq!(ids[&cuts[0]],ids[&cuts[1]],"the two cuts one node");
    assert_eq!(p.taken().iter().filter(|t| cuts.contains(&t.node)).count(),1,"built once: {:?}",p.taken());
    let (by_hand,_) = c.built(Mode::Planned);
    same_set(&built,&by_hand,1e-9,"the cut united with itself");
}
