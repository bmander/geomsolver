//! **Ten cases of brep-bench its runner had no program for**, each built through the crate's public
//! root alone, as a program of the runner is, and held to the closed forms the case states: its
//! volume and area to 1e-6 (the bench's own pass), its boundary checked, its pieces counted, and the
//! same solid read back from the STEP file it is written as, which is what the bench measures.
//! These are this crate's own checks, no score of the bench's.  The cases are
//! https://github.com/bmander/brep-bench's `cases/<category>/<name>.md`.
use cad_kernel::exchange::{read,write,Fit};
use cad_kernel::sweeps::cut_from;
use cad_kernel::space::{add,cross,scale,sub,unit};
use cad_kernel::{area,block,combined,coons,disc,face,family,prism,revolve,sewn,sheet,sphere,tolerance,volume};
use cad_kernel::{Affine,BSpline,Brep,Frame,Op,Piece,Pose,Profile,ProfileEdge,Run,Screw,Sheet,Stations,Trajectory,Wall,NODES,V};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

type Built = Result<Brep,Box<dyn std::error::Error>>;

const UP: V = [0.,0.,1.];

/// Built closed, in `lumps` pieces, of the volume and area stated, and read back from its STEP file
/// the same; of `faces` faces where no wall or floor of it is parted by a tool's seam or by one
/// tool's floor over another's.
fn holds(built: Built,want: [f64;2],lumps: usize,faces: Option<usize>) {
    let b = built.unwrap();
    let total = |b: &Brep| -> f64 { b.faces().iter().map(|f| area(b,f)).sum() };
    let close = |what: &str,b: &Brep| for (name,got,want) in [("volume",volume(b),want[0]),("area",total(b),want[1])] {
        assert!((got-want).abs() <= 1e-6*want,"{what}: {name} {got} against {want}");
    };
    let tol = tolerance(b.size());
    b.check(tol).unwrap();
    close("built",&b);
    assert_eq!(b.connected_shells().len(),lumps,"the pieces");
    if let Some(faces) = faces { assert_eq!(b.faces().len(),faces,"the faces"); }
    let text = write(&b,"case",tol,Fit::Exact).unwrap();
    let given = read(&text).map_err(|r| r.msg).unwrap();
    assert_eq!(given.iter().map(|g| g.brep.connected_shells().len()).sum::<usize>(),lumps,"the pieces read back");
    let sum = |f: &dyn Fn(&Brep) -> f64| -> f64 { given.iter().map(|g| f(&g.brep)).sum() };
    for (name,got,want) in [("volume",sum(&|b| volume(b)),want[0]),("area",sum(&total),want[1])] {
        assert!((got-want).abs() <= 1e-6*want,"read back: {name} {got} against {want}");
    }
}

/// The closed polygon through `points`, its normal by Newell's rule.
fn polygon(points: &[V]) -> Profile {
    let n = points.len();
    let normal = (0..n).fold([0.;3],|s,k| add(s,cross(points[k],points[(k+1)%n])));
    let edges = (0..n).map(|k| ProfileEdge::Line {a:points[k],b:points[(k+1)%n]}).collect();
    Profile {origin:points[0],normal:unit(normal),loops:vec![edges],names:Vec::new()}
}

/// `boolean/ring-of-holes-freeing-its-core`: six overlapping holes round a disc, each its own cut,
/// the last parting the ring from the star in its middle.
#[test]
fn six_holes_round_a_disc_free_its_core() {
    let build = || -> Built {
        let mut b = prism(&disc([0.;3],UP,30.),0.,5.)?;
        for k in 0..6 {
            let (s,c) = (k as f64*PI/3.).sin_cos();
            b = combined(&b,&prism(&disc([16.*c,16.*s,-1.],UP,10.),0.,7.)?,Op::Cut,0.)?;
        }
        Ok(b)
    };
    let beta = 0.8f64.acos();
    holds(build(),[1500.*PI+6000.*beta-2880.,1500.*PI+1200.*beta-1152.],2,None);
}

/// `cnc/t-slot-round-a-corner`: a T-slot mill run in at one side of a plate, square round a corner
/// and out at another: its program one path of two slides, cut from the plate.
#[test]
fn a_t_slot_is_milled_round_a_square_corner() {
    let build = || -> Built {
        let tip = [-15.,50.,-12.];
        let at = |x: f64,z: f64| [tip[0]+x,tip[1],tip[2]+z];
        let half = polygon(&[at(0.,0.),at(8.,0.),at(8.,5.),at(4.,5.),at(4.,30.),at(0.,30.)]);
        let mill = revolve(&half,tip,UP,TAU)?;
        // the roll the tip's way along the path: 75 along +x to the corner, then 65 along −y
        let still = [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]];
        let slide = |over: [f64;2],axis: V,carried: V| Piece {over,path:Trajectory::Placed {
            twist:Screw {origin:[0.;3],axis,ratio:0.,advance:TAU},at:Pose {r:still,p:sub(carried,scale(axis,over[0]))}}};
        let plate = block([0.,0.,-20.],[100.,80.,0.])?;
        let tol = tolerance(plate.size());
        let path = Trajectory::pieces(vec![slide([0.,75.],[1.,0.,0.],[0.;3]),slide([75.,140.],[0.,-1.,0.],[75.,0.,0.])],tol,plate.size())?;
        // (the mill meshed to a hundredth of its neck's radius for the sweep's membership)
        Ok(cut_from(&plate,&mill,&path,[0.,140.],0.04,tol).map_err(|why| format!("{why:?}"))?)
    };
    holds(build(),[145472.-108.*PI,27096.+58.*PI],1,None);
}

/// `feature/hole-aslant-across-a-step`: a hole leaning 30° whose mouth lies on both treads of a
/// step and the riser between them.
#[test]
fn a_hole_leans_across_a_step() {
    let build = || -> Built {
        let step = polygon(&[[0.,0.,0.],[0.,0.,20.],[20.,0.,20.],[20.,0.,10.],[40.,0.,10.],[40.,0.,0.]]);
        let step = prism(&step,0.,30.)?;
        let along = [0.5,0.,0.75f64.sqrt()];
        let from = sub([20.,15.,14.],scale(along,30.));
        Ok(combined(&step,&prism(&disc(from,along,5.),0.,60.)?,Op::Cut,0.)?)
    };
    let (a,b,r) = (0.6f64.asin(),0.4f64.asin(),21f64.sqrt());
    let d = 25.*(a+b)+2.*r+12.;
    let k = 2./3f64.sqrt();
    // the step's eight faces, its riser in two, and the hole's wall
    holds(build(),[18000.-k*(375.*PI-150.*a+100.*b+36.*r-472./3.),
        4800.-k*(50.*PI-d)-2.*d+10.*k*(15.*PI-6.*a+4.*b+2.*r-8.)],1,Some(10));
}

/// `feature/post-up-to-a-gabled-ceiling`: a round post up to both slopes of a ceiling, across its
/// ridge.  The post is raised into the frame above the ceiling, short of its top, so the union ends
/// it on the slopes.
#[test]
fn a_post_ends_on_both_slopes_of_a_gable() {
    let build = || -> Built {
        let mut section = polygon(&[[0.,0.,0.],[0.,0.,30.],[36.,0.,30.],[36.,0.,0.]]);
        let opening = polygon(&[[4.,0.,4.],[32.,0.,4.],[32.,0.,20.],[20.,0.,25.],[4.,0.,13.]]);
        section.loops.extend(opening.loops);
        let frame = prism(&section,0.,20.)?;
        Ok(combined(&frame,&prism(&disc([18.,10.,2.],UP,4.),0.,26.)?,Op::Union,0.)?)
    };
    let r3 = 3f64.sqrt();
    // the frame's eleven faces and the post's side
    holds(build(),[12360.+2920.*PI/9.-28.*r3,5596.+1144.*PI/9.-58.*r3/3.],1,Some(12));
}

/// `feature/vent-aslant-into-a-void`: a vent leaning 30° from a block's top into a round void sealed
/// in it and no further.  The vent's tool ends at the void's middle, inside it.
#[test]
fn a_vent_opens_a_sealed_void() {
    let build = || -> Built {
        let cube = block([-20.;3],[20.;3])?;
        let hollow = combined(&cube,&sphere([0.;3],UP,13.)?,Op::Cut,0.)?;
        let along = [0.5,0.,0.75f64.sqrt()];
        Ok(combined(&hollow,&prism(&disc([0.;3],along,5.),0.,30.)?,Op::Cut,0.)?)
    };
    let r3 = 3f64.sqrt();
    // one boundary, not an outer one and an inner one
    holds(build(),[64000.-7850.*PI/3.-1000.*PI/r3,9600.+530.*PI+350.*PI/r3],1,Some(8));
}

/// `fill/tetrahedron-halved-by-a-coons-patch`: the half of a regular tetrahedron below the Coons
/// patch of four of its edges, which is tangent to a flat face at two of its corners.
#[test]
fn a_coons_patch_halves_a_tetrahedron() {
    let build = || -> Built {
        let [a,b,c,d] = [[10.,10.,10.],[10.,-10.,-10.],[-10.,10.,-10.],[-10.,-10.,10.]];
        let line = |p: V,q: V| BSpline::new(1,vec![0.,0.,1.,1.],vec![p,q]);
        // counter-clockwise from above, so the patch faces up, out of the half below it
        let edges = [line(a,c)?,line(c,d)?,line(d,b)?,line(b,a)?];
        let patch = sheet(coons(edges.each_ref())?)?;
        Ok(sewn(&[patch,face(&polygon(&[a,b,c]))?,face(&polygon(&[b,d,c]))?],tolerance(20.))?)
    };
    let r3 = 3f64.sqrt();
    let i = r3/3.+2./3.*(2.+r3).ln()-PI/18.;
    holds(build(),[4000./3.,400.*r3+400.*i],1,Some(3));
}

/// A family's stations: each span's six at the Gauss–Lobatto nodes, which a degree-five polynomial
/// runs through, and so a straight run exactly.
fn stations(spans: Vec<[f64;2]>) -> Result<Arc<Stations>,cad_kernel::KernelError> {
    let at = spans.iter().map(|&[a,b]| NODES.map(|t| (a+b)/2.+t*(b-a)/2.)).collect();
    Ok(Arc::new(Stations::new(spans,at)?))
}

/// The walls between neighbours of `corner(k, s)`, one of `n` round a section.
fn sides(st: &Arc<Stations>,n: usize,corner: &dyn Fn(usize,f64) -> V) -> Result<Vec<Wall>,cad_kernel::KernelError> {
    (0..n).map(|k| {
        let nodes = st.at.iter().flatten().map(|&s| [corner(k,s),corner((k+1)%n,s)].concat()).collect();
        Ok(Wall {sheet:Arc::new(Sheet::new(Run::Line,st.clone(),nodes,false)?),name:"side".into()})
    }).collect()
}

/// `loft/square-joined-a-corner-on`: a square lofted to the same square above it, each corner joined
/// by a line to the next one round, its walls saddles.
#[test]
fn a_square_is_lofted_a_corner_on() {
    let build = || -> Built {
        let square = [[10.,-10.],[10.,10.],[-10.,10.],[-10.,-10.]];
        let corner = |k: usize,t: f64| {
            let (a,b) = (square[k],square[(k+1)%4]);
            [a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),20.*t]
        };
        Ok(family(&[sides(&stations(vec![[0.,1.]])?,4,&corner)?],0.,None)?)
    };
    let (r2,r3) = (2f64.sqrt(),3f64.sqrt());
    let j = 2./3.*((1.+5.*r2)/3.+2.*(1.+r2).ln()+5./(3.*r3)*((r2+r3)*(1.+r3)/r2).ln()-PI/4.);
    holds(build(),[16000./3.,800.+400.*j],1,Some(6));
}

/// `loft/three-rectangles-with-a-round-hole`: a ruled loft through three rectangles, a round hole in
/// each, one family in two spans creased at the section between them.
#[test]
fn a_loft_through_three_rectangles_keeps_its_round_hole() {
    let build = || -> Built {
        // z, half the rectangle each way, the hole's radius
        let at = |z: f64| {
            let (a,b) = if z <= 12. { ([0.,20.,20.,10.],[12.,15.,11.,5.]) } else { ([12.,15.,11.,5.],[36.,22.,21.,12.]) };
            let t = (z-a[0])/(b[0]-a[0]);
            [1,2,3].map(|i| a[i]+t*(b[i]-a[i]))
        };
        let st = stations(vec![[0.,12.],[12.,36.]])?;
        // (a station at the joint is both spans' end, and the section there is one)
        let corner = |k: usize,z: f64| {
            let ([x,y,_],[i,j]) = (at(z),[[1.,-1.],[1.,1.],[-1.,1.],[-1.,-1.]][k]);
            [i*x,j*y,z]
        };
        // the hole's circle a turn clockwise, the material on its left: its middle, its radius
        // vectors at the start and a quarter on, and its sweep
        let circle = st.at.iter().flatten().map(|&z| { let r = at(z)[2]; vec![0.,0.,z,r,0.,0.,0.,r,0.,-TAU] }).collect();
        let hole = Wall {sheet:Arc::new(Sheet::new(Run::Round,st.clone(),circle,true)?),name:"hole".into()};
        Ok(family(&[sides(&st,4,&corner)?,vec![hole]],0.,None)?)
    };
    holds(build(),[42176.-2532.*PI,8828.+376.*PI],1,Some(12));
}

/// `primitives/extruded-l-aslant`: an L with a window extruded along a direction not square to it:
/// the upright prism sheared.
#[test]
fn an_l_with_a_window_is_extruded_aslant() {
    let build = || -> Built {
        let flat = |p: [f64;2]| [p[0],p[1],0.];
        let mut l = polygon(&[[0.,0.],[24.,0.],[24.,8.],[6.,8.],[6.,20.],[0.,20.]].map(flat));
        l.loops.extend(polygon(&[[12.,2.],[12.,6.],[20.,6.],[20.,2.]].map(flat)).loops);
        let shear = Affine::new([[1.,0.,5./12.],[0.,1.,9./12.],[0.,0.,1.]],[0.;3])?;
        Ok(prism(&l,0.,12.)?.mapped(&shear))
    };
    holds(build(),[2784.,2048.],1,Some(12));
}

/// `shell/d-shaped-cup-with-a-thicker-back`: a D-shaped cup, its round wall, back and floor each of
/// its own thickness: the outside less its cavity, as the case's set has it (`shelled` takes one
/// thickness for every wall).
#[test]
fn a_d_shaped_cup_has_three_thicknesses() {
    // the disc of radius `r` about the z axis kept where x ≥ `x`, at the height `z`
    let d = |r: f64,x: f64,z: f64| {
        let y = (r*r-x*x).sqrt();
        let a = y.atan2(-x);
        let frame = Frame::new([0.,0.,z],UP,[1.,0.,0.]);
        let half = PI-a;
        Profile {origin:[0.,0.,z],normal:UP,names:Vec::new(),loops:vec![vec![
            ProfileEdge::Arc {frame,r,span:Some([-half,half])},
            ProfileEdge::Line {a:[x,y,z],b:[x,-y,z]},
        ]]}
    };
    let build = || -> Built {
        Ok(combined(&prism(&d(20.,-12.,0.),0.,30.)?,&prism(&d(17.,-8.,5.),0.,30.)?,Op::Cut,0.)?)
    };
    let (p,q) = (PI-0.6f64.acos(),PI-(8f64/17.).acos());
    let outside = 400.*p+192.;
    holds(build(),[30.*outside-25.*(289.*q+120.),2.*outside+30.*(40.*p+32.)+25.*(34.*q+30.)],1,Some(7));
}
