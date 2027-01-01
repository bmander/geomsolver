//! **A body's operands standing clear of one another are applied in one Boolean** (#1916,
//! contract/booleans.md, "Operands standing clear of one another are applied at once"): a plate's
//! holes, pockets, dimples and bosses, built as a recipe's body and one step at a time, are the
//! same B-rep to the bit — vertices, edges, faces, names, sources and their order — and the body's
//! Booleans, counted, do not grow with them.  What may not be taken together (holes that touch, run
//! into one another or into an edge, a cut leaving a plug, a tapered hole in a curved wall) is built one
//! after another as it was.
use cad_kernel::boolean::{combined_written,Known,Op};
use cad_kernel::build::{ball_section,block,cone,disc,prism,revolve,square};
use cad_kernel::geom::{Frame,Rigid,V};
use cad_kernel::recipe::plan::{Mode,Plan};
use cad_kernel::recipe::{Body,Given,Named,Node,Recipe};
use cad_kernel::topo::Brep;
use cad_kernel::Context;
use std::sync::Arc;

fn called(mut b: Brep,name: &str) -> Brep {
    b.rename_faces(|i,n| *n = format!("{name} {i}").into());
    b
}

/// The plate the operands are laid on: `x` by 80, 10 thick, its corner at the origin.
fn plate(x: f64) -> Brep { called(block([0.;3],[x,80.,10.]).unwrap(),"plate") }

/// `n` copies of `one` a pitch of 20 apart from `x = 10`, on the line `y = 20`.
fn row(n: usize,one: &Brep) -> Vec<Brep> { at(&(0..n).map(|k| [10.+20.*k as f64,20.,0.]).collect::<Vec<_>>(),one) }

fn at(places: &[V],one: &Brep) -> Vec<Brep> {
    places.iter().enumerate().map(|(k,&t)| called(one.moved(&Rigid {t,..Rigid::identity()}),&format!("tool {k}"))).collect()
}

fn drill(from: f64,to: f64) -> Brep { prism(&disc([0.;3],[0.,0.,1.],6.),from,to).unwrap() }

/// `stock` with `on` united and `cut` taken from it, by a recipe's body; and its Booleans, counted.
fn body(stock: &Brep,on: &[Brep],cut: &[Brep]) -> (Result<Brep,String>,u64) {
    let nodes: Vec<Named> = std::iter::once(stock).chain(on).chain(cut).enumerate()
        .map(|(i,b)| Named {id:i as i64,name:String::new(),node:Node::Given(Given::of(Arc::new(b.clone()))),said:None}).collect();
    let (a,b) = (1+on.len() as i64,nodes.len() as i64);
    let made = Named {id:b,name:String::new(),node:Node::Body(Body {stock:0,on:(1..a).collect(),cut:(a..b).collect(),..Body::default()}),said:None};
    let recipe = Recipe {nodes:nodes.into_iter().chain([made]).collect(),root:b};
    let counted = Context::new();
    let built = counted.run(|| Plan::new(&recipe,Mode::Planned).unnamed().built());
    (built.map_err(|e| e.to_string()),counted.counts().combined())
}

/// The same, a step for each.
fn in_turn(stock: &Brep,on: &[Brep],cut: &[Brep]) -> Result<Brep,String> {
    let (mut b,mut known): (Brep,Option<Known>) = (stock.clone(),None);
    for (o,op) in on.iter().map(|o| (o,Op::Union)).chain(cut.iter().map(|o| (o,Op::Cut))) {
        let (r,k) = combined_written(&b,known.as_ref(),o,op,0.).map_err(|e| e.to_string())?;
        (b,known) = (r,Some(k));
    }
    Ok(b)
}

/// The body is what its steps in turn make, to the bit, in `booleans` Booleans.
fn same(what: &str,stock: &Brep,on: &[Brep],cut: &[Brep],booleans: u64) -> Brep {
    let (built,counted) = body(stock,on,cut);
    let built = built.unwrap_or_else(|e| panic!("{what}: {e}"));
    let turned = in_turn(stock,on,cut).unwrap_or_else(|e| panic!("{what}, in turn: {e}"));
    // (`Debug` of a float is the shortest that reads back as it, so two that print alike are one)
    let tables = |b: &Brep| {
        let mut all: Vec<String> = b.vertices().iter().map(|v| format!("{v:?}")).collect();
        all.extend(b.edges().iter().map(|e| format!("{e:?}")));
        all.extend(b.faces().iter().map(|f| format!("{f:?}")));
        all.extend(b.history().iter().map(|h| format!("{h:?}")));
        all.push(format!("{:?} {:?}",b.shells(),b.lumps()));
        all
    };
    let (a,b) = (tables(&built),tables(&turned));
    for (x,y) in a.iter().zip(&b) { assert_eq!(x,y,"{what}: the body at once, and one step at a time"); }
    assert_eq!(a.len(),b.len(),"{what}");
    assert_eq!(counted,booleans,"{what}: its Booleans");
    built
}

/// Eight holes or forty, one Boolean: what a hole costs does not grow with the holes before it.
#[test]
fn a_row_of_holes_is_one_boolean_however_many() {
    for n in [8,40] {
        let b = same("a row of holes",&plate(20.*n as f64),&[],&row(n,&drill(-1.,11.)),1);
        assert_eq!(b.faces().len(),6+n);
    }
}

#[test]
fn holes_blind_flush_and_in_a_grid_are_as_cut_in_turn() {
    let p = plate(160.);
    let grid: Vec<V> = (0..32).map(|k| [10.+20.*(k%8) as f64,10.+20.*(k/8) as f64,0.]).collect();
    same("a grid",&p,&[],&at(&grid,&drill(-1.,11.)),1);
    same("blind holes, their floors in one plane",&p,&[],&row(8,&drill(4.,11.)),1);
    same("holes ending on the plate's faces",&p,&[],&row(8,&drill(0.,10.)),1);
    same("voids, meeting nothing",&p,&[],&row(8,&drill(2.,8.)),1);
    let mixed: Vec<Brep> = row(8,&drill(-1.,11.)).into_iter().enumerate()
        .map(|(k,b)| if k%2 == 0 { b } else { called(drill(3.+k as f64/8.,11.).moved(&Rigid {t:[10.+20.*k as f64,20.,0.],..Rigid::identity()}),&format!("tool {k}")) }).collect();
    same("through and blind",&p,&[],&mixed,1);
    // from both faces on one axis, a web left between: one cylinder, two holes
    let web = [at(&grid[..8],&drill(-1.,2.)),at(&grid[..8],&drill(8.,11.))].concat();
    same("both ends of one axis",&p,&[],&web,1);
}

/// Walls of several pockets on one plane, each a pocket's own: the plate's top meets each in the
/// line of that pocket's plane, and not of the first's.
#[test]
fn pockets_and_dimples_are_as_cut_in_turn() {
    let p = plate(160.);
    let pocket = prism(&square([0.;3],[0.,0.,1.],5.),4.,11.).unwrap();
    same("pockets in line",&p,&[],&row(8,&pocket),1);
    // (each turned a quarter further: its walls the same planes in other frames)
    let turned: Vec<Brep> = (0..8).map(|k| {
        let (c,s) = [(1.,0.),(0.,1.),(-1.,0.),(0.,-1.)][k%4];
        called(pocket.moved(&Rigid {r:[[c,-s,0.],[s,c,0.],[0.,0.,1.]],t:[10.+20.*k as f64,20.,0.]}),&format!("tool {k}"))
    }).collect();
    same("pockets turned",&p,&[],&turned,1);
    let sunk = cone([0.,0.,11.],[0.,0.,-1.],7.,1.,5.).unwrap();
    same("countersinks",&p,&[],&row(8,&sunk),1);
    let f = Frame::new([0.,0.,12.],[0.,-1.,0.],[1.,0.,0.]);
    let ball = revolve(&ball_section(&f,6.),f.o,[0.,0.,1.],std::f64::consts::TAU).unwrap();
    same("dimples",&p,&[],&row(8,&ball),1);
}

/// The first boss makes the plate taller, to another tolerance: it is alone, and the rest are one.
#[test]
fn bosses_are_as_united_in_turn() {
    let p = plate(160.);
    let foot = row(8,&drill(10.,15.));
    let b = same("bosses standing on the top",&p,&foot,&[],2);
    same("bosses let into it",&p,&row(8,&drill(5.,15.)),&[],2);
    same("bosses, each drilled",&p,&foot,&row(8,&prism(&disc([0.;3],[0.,0.,1.],2.),-1.,16.).unwrap()),3);
    // the tops of the bosses, each its own face of one plane, their holes ending in them
    assert_eq!(b.faces().len(),6+16);
    same("holes in the bosses' tops",&b,&[],&row(8,&prism(&disc([0.;3],[0.,0.,1.],2.),12.,16.).unwrap()),1);
}

/// What has a part in another, or in an edge, goes in turn, and its neighbours with it no further
/// than they must.
#[test]
fn what_does_not_stand_clear_goes_in_turn() {
    let p = plate(160.);
    let along = |pitch: f64| at(&(0..8).map(|k| [10.+pitch*k as f64,20.,0.]).collect::<Vec<_>>(),&drill(-1.,11.));
    same("holes running into one another",&p,&[],&along(8.),8);
    let touching = along(12.);
    let (built,_) = body(&p,&[],&touching);
    assert_eq!(built.map(|b| b.faces().len()),in_turn(&p,&[],&touching).map(|b| b.faces().len()),"holes that touch");
    let notches = at(&(0..8).map(|k| [10.+20.*k as f64,0.,0.]).collect::<Vec<_>>(),&drill(-1.,11.));
    same("notches in an edge",&p,&[],&notches,8);
    // one across the edge among seven that are not: three together, it, and four
    let mut one = row(8,&drill(-1.,11.));
    one[3] = notches[3].clone();
    same("a notch among holes",&p,&[],&one,3);
    // (tried together once, and then each in turn: the plate's top is left in two faces by the first)
    let ring = cad_kernel::boolean::combined(&drill(-1.,11.),&prism(&disc([0.;3],[0.,0.,1.],3.),-2.,12.).unwrap(),Op::Cut,0.).unwrap();
    same("a cut leaving a plug",&p,&[],&row(8,&ring),9);
}

/// A hole through a curved wall is one of a run where the two walls meet in a closed form, as two
/// cylinders do; a tapered hole's meeting is traced from the faces' boxes, and each goes in turn.
#[test]
fn holes_in_a_rods_wall_are_as_cut_in_turn() {
    let rod = called(prism(&disc([0.;3],[0.,0.,1.],30.),0.,160.).unwrap(),"rod");
    let places: Vec<V> = (0..6).map(|k| [0.,0.,20.+20.*k as f64]).collect();
    // (off the rod's seam, on its other side)
    same("square to it",&rod,&[],&at(&places,&prism(&disc([-40.,0.,0.],[1.,0.,0.],4.),0.,25.).unwrap()),1);
    same("aslant",&rod,&[],&at(&places,&prism(&disc([-40.,0.,0.],[0.96,0.,0.28],4.),0.,25.).unwrap()),1);
    same("tapered",&rod,&[],&at(&places,&cone([-40.,0.,0.],[1.,0.,0.],5.,2.,25.).unwrap()),6);
}

/// Where a step refuses, the body does, in that step's words.
#[test]
fn a_step_refused_is_refused_as_it_was() {
    let p = plate(160.);
    let mut tools = row(8,&drill(-1.,11.));
    let last = tools[5].faces().len()-1;
    tools[5] = tools[5].filter_faces(|i,_| i.index() != last);
    let (built,_) = body(&p,&[],&tools);
    let (built,turned) = (built.unwrap_err(),in_turn(&p,&[],&tools).unwrap_err());
    assert!(built.contains(&turned),"{built}\nin turn: {turned}");
}
