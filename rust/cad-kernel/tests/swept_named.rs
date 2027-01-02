//! **A prism's sheet is the faces its sides made** (#212, #904 C9; `swept::extruded`): the sheet a
//! rack's tooth cuts, straight (`sheet`) or leaned (`screwed`), comes cut where its section's
//! envelope passes from one side to the next, each stretch named by the side it is of.
use cad_kernel::build::Seg;
use cad_kernel::geom::{Curve,Frame};
use cad_kernel::swept::extruded::{screwed,sheet,Screwed};
use cad_kernel::swept::planar_cut::PlanarStep;
use cad_kernel::swept::sheet::{Fitted,Say};
use std::f64::consts::PI;

type V = [f64;3];

/// The gear a module 1 rack cuts here: 18 teeth, the tooth reaching 1 mm inside the pitch circle.
const TEETH: f64 = 18.;
const DEPTH: f64 = 1.;

/// The sheet of a rack's tooth leaned `beta` about the radius, a trapezoid whose sides are, in
/// order, its tip, a flank, its back and the other flank; each face of it named by its side's number.
fn cut(beta: f64) -> Fitted {
    let (sn,cs) = beta.sin_cos();
    let normal = Frame {o:[0.;3],x:[1.,0.,0.],y:[0.,cs,sn],z:[0.,-sn,cs]};
    let world = Frame {o:[0.;3],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,1.]};
    let rp = TEETH/(2.*cs);
    let across = |x: f64| PI/4.+(x-rp)*20f64.to_radians().tan();
    let (tip,back) = (rp-DEPTH,rp+2.);
    let corners: Vec<V> = [[tip,across(tip)],[tip,-across(tip)],[back,-across(back)],[back,across(back)]].iter()
        .map(|p| normal.at([p[0],p[1],0.])).collect();
    let walk: Vec<Seg> = (0..4).map(|k| {
        let (a,b) = (corners[k],corners[(k+1)%4]);
        let d: V = std::array::from_fn(|i| b[i]-a[i]);
        let l = (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt();
        Seg {curve:Curve::Line {p:a,d:d.map(|x| x/l)},t:[0.,l],source:0}
    }).collect();
    let program = [PlanarStep::Slide {direction:[0.,1.],advance:2.*PI*rp},PlanarStep::Turn {centre:[0.,0.],ratio:1.},PlanarStep::Relative];
    let near = |p: V| (p[0].hypot(p[1])-rp-0.8).max(p[2].abs()-2.);
    let say = Say {stage:&|_| {},mark:&|_| {}};
    // (a cutter's tag of a prism's side: its loop, from one, over its step)
    let side = |tag: u32,_: [f64;2]| cad_kernel::topo::FaceOrigin::from(if tag >> 31 == 1 { String::new() } else { format!("side {}",tag & 0xffff) });
    if beta == 0. {
        sheet("space",&[walk],&[vec![true;4]],[-4.,4.],world,&program,[-60.,60.],&near,None,&[],&side,&say)
    } else {
        let read = Screwed::read(&[walk],normal.z,[-8.,8.],world,&program).expect("a rack's screw");
        screwed("space",&read,[-60.,60.],&near,None,&side,&say)
    }.unwrap_or_else(|why| panic!("{}",why.message))
}

#[test]
fn a_racks_sheet_is_the_faces_its_sides_made() {
    for beta in [0.,15f64.to_radians()] {
        let fitted = cut(beta);
        let b = &fitted.faces;
        assert_eq!(fitted.sheet.bands.len(),b.faces().len());
        // each side's one face, and nothing of the back, which cuts nothing
        let mut names: Vec<String> = b.faces().iter().map(|f| f.name.to_string()).filter(|n| !n.is_empty()).collect();
        names.sort();
        assert_eq!(names,["side 0","side 1","side 3"],"{beta}: its faces");
        // each face's points where its side cuts: the tip's at the root circle, a flank's outside it
        let root = TEETH/(2.*beta.cos())-DEPTH;
        for f in b.faces() {
            let radii: Vec<f64> = f.loops.iter().flatten().flat_map(|c| b.edges()[c.edge.index()].v)
                .map(|v| { let p = b.vertices()[v.index()].p; p[0].hypot(p[1]) }).collect();
            let far = radii.iter().fold(0.,|m: f64,r| m.max(*r));
            let near = radii.iter().fold(f64::INFINITY,|m: f64,r| m.min(*r));
            assert!(near > root-1e-3,"{beta}: `{}` cut inside the root circle, to {near}",f.name);
            match f.name.to_string().as_str() {
                "side 0" => assert!(far < root+1e-3,"{beta}: the tip cut out to {far}, the root {root}"),
                "side 1" | "side 3" => assert!(far > root+1.,"{beta}: a flank only out to {far}, the root {root}"),
                _ => {}
            }
        }
    }
}
