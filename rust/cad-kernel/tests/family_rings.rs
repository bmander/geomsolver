//! **A face family whose last section is its first**: a ring, closed with no caps between them; and a
//! bend of a half turn or a whole one, the torus or the cylinder a lesser one is.
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,scale};
use std::f64::consts::{FRAC_PI_2,PI,TAU};
use std::sync::Arc;

type V = [f64;3];

/// A stretch of a path in the plane: a straight of a length, or a turn to the left of an angle at a
/// radius.
#[derive(Clone,Copy)]
enum Way { On(f64),Left(f64,f64) }

/// How many pieces a turn is read in.
const PIECES: usize = 40;

/// The path from the origin along the first axis: its pieces' stations, and at each where it is and
/// which way it runs.
fn path(ways: &[Way]) -> (Arc<Stations>,Vec<(V,V)>) {
    let (mut spans,mut at,mut places) = (Vec::new(),Vec::new(),Vec::new());
    let (mut p,mut heading) = ([0.;3],0.);
    for (k,&way) in ways.iter().enumerate() {
        let along = |f: f64| -> (V,f64) { match way {
            Way::On(l) => (add(p,scale(ahead(heading),f*l)),heading),
            Way::Left(r,turn) => {
                let c = add(p,scale(ahead(heading+FRAC_PI_2),r));
                (add(c,scale(ahead(heading+f*turn-FRAC_PI_2),r)),heading+f*turn)
            }
        } };
        let n = if matches!(way,Way::On(_)) { 1 } else { PIECES };
        for j in 0..n {
            let [a,b] = [j,j+1].map(|j| j as f64/n as f64);
            let nodes = NODES.map(|t| a+(b-a)*(t+1.)/2.);
            for f in nodes { let (q,h) = along(f); places.push((q,ahead(h))); }
            spans.push([k as f64+a,k as f64+b]);
            at.push(nodes.map(|f| k as f64+f));
        }
        (p,heading) = along(1.);
    }
    (Arc::new(Stations::new(spans,at).unwrap()),places)
}

fn ahead(heading: f64) -> V { [heading.cos(),heading.sin(),0.] }

/// A round tube of radius `r`, its seam turned `turned` by the path's end.
fn round(st: &Arc<Stations>,places: &[(V,V)],r: f64,turned: f64) -> Vec<Wall> {
    let last = places.len() as f64-1.;
    let nodes = places.iter().enumerate().map(|(k,&(p,t))| {
        let (out,up) = (cross(t,[0.,0.,1.]),[0.,0.,1.]);
        let a = turned*k as f64/last;
        let x = add(scale(out,r*a.cos()),scale(up,r*a.sin()));
        [p,x,cross(t,x)].concat().into_iter().chain([TAU]).collect()
    }).collect();
    vec![Wall {sheet:Arc::new(Sheet::new(Run::Round,st.clone(),nodes,true).unwrap()),name:"wall".into()}]
}

/// A tube of a square's section, `h` its half side.
fn square(st: &Arc<Stations>,places: &[(V,V)],h: f64) -> Vec<Wall> {
    let corner = |(p,t): (V,V),k: usize| {
        let [x,z] = [[-h,-h],[h,-h],[h,h],[-h,h]][k%4];
        add(add(p,scale(cross(t,[0.,0.,1.]),x)),[0.,0.,z])
    };
    (0..4).map(|k| {
        let nodes = places.iter().map(|&at| [corner(at,k),corner(at,k+1)].concat()).collect();
        Wall {sheet:Arc::new(Sheet::new(Run::Line,st.clone(),nodes,false).unwrap()),name:["under","outer","over","inner"][k].into()}
    }).collect()
}

/// `b`'s faces, each its name and what it lies on.
fn kinds(b: &Brep) -> Vec<String> {
    let mut k: Vec<String> = b.faces().iter().map(|f| format!("{} {}",f.name,f.surface.kind())).collect();
    k.sort();
    k
}

/// `b` a sound solid of the volume and the area given.
fn holds(b: &Brep,v: f64,a: f64) {
    b.check(1e-9*b.size()).unwrap();
    let (w,c) = (volume(b),b.faces().iter().map(|f| area(b,f)).sum::<f64>());
    assert!((w-v).abs() <= 1e-9*v && (c-a).abs() <= 1e-9*a,"volume {w} against {v}, area {c} against {a}");
}

const U: [Way;3] = [Way::On(20.),Way::Left(25.,PI),Way::On(30.)];
const TRACK: [Way;4] = [Way::On(20.),Way::Left(25.,PI),Way::On(20.),Way::Left(25.,PI)];

#[test]
fn a_half_turn_in_one_bend_is_a_torus() {
    let (st,places) = path(&U);
    let long = 50.+25.*PI;
    let b = cad_kernel::family(&[round(&st,&places,4.,0.)],0.,None).unwrap();
    assert_eq!(kinds(&b),["end plane","start plane","wall cylinder","wall cylinder","wall torus"]);
    holds(&b,16.*PI*long,8.*PI*long+32.*PI);
    // the square's top and bottom turn within their own planes and are one face each
    let b = cad_kernel::family(&[square(&st,&places,3.)],0.,None).unwrap();
    assert_eq!(kinds(&b),["end plane","inner cylinder","inner plane","inner plane","outer cylinder","outer plane","outer plane",
        "over plane","start plane","under plane"]);
    holds(&b,36.*long,24.*long+72.);
}

#[test]
fn a_family_that_comes_back_to_its_first_section_has_no_caps() {
    let (st,places) = path(&TRACK);
    let long = 40.+50.*PI;
    let b = cad_kernel::family(&[round(&st,&places,4.,0.)],0.,None).unwrap();
    assert_eq!(kinds(&b),["wall cylinder","wall cylinder","wall torus","wall torus"]);
    holds(&b,16.*PI*long,8.*PI*long);
    let b = cad_kernel::family(&[square(&st,&places,3.)],0.,None).unwrap();
    assert!(b.faces().iter().all(|f| !["start","end"].contains(&&*f.name.to_string())),"{:?}",kinds(&b));
    holds(&b,36.*long,24.*long);
    // hollow
    let bore: Vec<Wall> = round(&st,&places,2.,0.).into_iter().map(|w| Wall {name:"bore".into(),..w}).collect();
    let b = cad_kernel::family(&[round(&st,&places,4.,0.),bore],0.,None).unwrap();
    assert_eq!(b.faces().len(),8,"{:?}",kinds(&b));
    holds(&b,12.*PI*long,12.*PI*long);
    // a circle, bending all the way
    let (st,places) = path(&[Way::Left(25.,TAU)]);
    let b = cad_kernel::family(&[square(&st,&places,3.)],0.,None).unwrap();
    assert!(b.faces().iter().all(|f| !["start","end"].contains(&&*f.name.to_string())),"{:?}",kinds(&b));
    holds(&b,36.*50.*PI,24.*50.*PI);
}

#[test]
fn a_section_that_comes_back_turned_is_refused_by_name() {
    let (st,places) = path(&TRACK);
    let said = cad_kernel::family(&[round(&st,&places,4.,FRAC_PI_2)],0.,None).unwrap_err().to_string();
    assert!(said.contains("turned round on itself"),"{said}");
}
