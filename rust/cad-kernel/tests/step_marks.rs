//! **A part's marks in its STEP file** (`step::Mark`, `step::write_marked`): curves written beside
//! the solid as curves of its shape, which the file is held to, and which no reader takes for the
//! solid's boundary.
use cad_kernel::geom::{Curve,Frame};
use cad_kernel::nurbs::BSpline;
use cad_kernel::step::{self,Assembly,Fit,Mark,Product,Usage};
use cad_kernel::step_check::{verify_assembly,verify_marks,Marked,Structure};
use cad_kernel::topo::Brep;

/// A block 60 × 40 × 3, its top at z = 0.
fn block() -> Brep { cad_kernel::build::block([0.,0.,-3.],[60.,40.,0.]).unwrap() }

fn line(name: &str,length: f64) -> Mark { Mark {name:name.into(),curve:Curve::Line {p:[10.,10.,0.],d:[1.,0.,0.]},span:[0.,length]} }

/// A line, a whole circle, a quarter of one and a spline on the block's top.
fn marks() -> Vec<Mark> {
    let ring = Frame {o:[30.,20.,0.],..Frame::WORLD};
    let bend = BSpline::of(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[5.,5.,0.],[15.,25.,0.],[30.,5.,0.],[45.,25.,0.]],None,false);
    vec![line("it's scored",40.),
        Mark {name:"ring".into(),curve:Curve::Circle(ring,4.),span:[0.,std::f64::consts::TAU]},
        Mark {name:"quarter".into(),curve:Curve::Circle(ring,6.),span:[0.5,0.5+std::f64::consts::FRAC_PI_2]},
        Mark {name:"bend".into(),curve:Curve::BSpline(bend.into()),span:[0.,1.]}]
}

#[test]
fn a_parts_marks_are_written_as_curves_of_its_shape() {
    let (b,marks) = (block(),marks());
    let (text,..) = step::write_marked(&b,&marks,"plate",None,1e-4,Fit::Exact).unwrap();
    verify_marks(&text,&Marked::of(&marks)).unwrap();
    for said in ["TRIMMED_CURVE('it''s scored'","CIRCLE('ring'","TRIMMED_CURVE('quarter'","TRIMMED_CURVE('bend'"] { assert!(text.contains(said),"no {said}") }
    // the solid is read back as it is without them, which leave the rest of the file alone
    let bare = step::write_marked(&b,&[],"plate",None,1e-4,Fit::Exact).unwrap().0;
    assert_eq!(bare,step::write(&b,"plate",1e-4,Fit::Exact).unwrap());
    assert!(!bare.contains("GEOMETRIC_CURVE_SET"));
    let faces = |t: &str| t.matches("ADVANCED_FACE(").count();
    assert_eq!(faces(&text),faces(&bare));
    assert_eq!(cad_kernel::step_read::read(&text).unwrap().len(),1);
}

#[test]
fn a_file_is_held_to_its_marks() {
    let marks = marks();
    let (text,..) = step::write_marked(&block(),&marks,"plate",None,1e-4,Fit::Exact).unwrap();
    let held = Marked::of(&marks);
    // one short, one moved, one renamed, one trimmed elsewhere, and none
    assert!(verify_marks(&text,&held[..3]).is_err());
    assert!(verify_marks(&text,&[]).is_err());
    let but = |change: &dyn Fn(&mut Vec<Mark>)| { let mut m = marks.clone(); change(&mut m); verify_marks(&text,&Marked::of(&m)) };
    assert!(but(&|_| {}).is_ok());
    assert!(but(&|m| m[1].curve = Curve::Circle(Frame::WORLD,4.)).is_err());
    assert!(but(&|m| m[0].name = "scored".into()).is_err());
    assert!(but(&|m| m[0].span = [0.,41.]).is_err());
}

#[test]
fn an_assemblys_parts_are_held_to_their_own() {
    let product = |name: &str,solid,marks| Product {name:name.into(),solid,colour:None,marks};
    let used = |child,name: &str| Usage {parent:0,child,name:name.into(),placement:Frame::WORLD};
    let a = |first,second| Assembly {products:vec![product("kit",None,vec![]),product("one",Some(block()),first),product("two",Some(block()),second)],
        uses:vec![used(1,"one"),used(2,"two")]};
    let kit = a(vec![line("score",40.)],vec![]);
    let text = step::write_assembly(&kit,"kit",1e-4,Fit::Exact).unwrap();
    verify_assembly(&text,&Structure::of(&kit)).unwrap();
    // the mark on the other part is another assembly
    assert!(verify_assembly(&text,&Structure::of(&a(vec![],vec![line("score",40.)]))).is_err());
    // and an assembly itself has no face to mark
    let mut marked = a(vec![],vec![]);
    marked.products[0].marks = vec![line("score",40.)];
    assert!(step::write_assembly(&marked,"kit",1e-4,Fit::Exact).is_err());
}

#[test]
fn a_mark_a_file_would_only_fit_is_refused() {
    let none = Mark {span:[1.,1.],..line("point",1.)};
    let why = step::write_marked(&block(),&[none],"plate",None,1e-4,Fit::Exact).unwrap_err().to_string();
    assert!(why.contains("the mark `point`"),"{why}");
}
