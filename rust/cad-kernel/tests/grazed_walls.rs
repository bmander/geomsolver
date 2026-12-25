//! **A wall grazed by a plane or another wall mid-way round, off tangent by a drawing's rounding**
//! (#976, fixture 146 of #961 item 3): a plate with an obround pocket, clipped flat, and an obround
//! groove beside it, each tangent to a wall of another, the whole turned so that its points, kept to a
//! few decimals, miss being tangent by up to the last of them. The two then cross in two lines some
//! micrometres apart, stand a hair off one another, or touch, and the arrangement read the lines at
//! one tolerance and the walls' rims' crossings, on the same surfaces, at eight: a rim touching the
//! plane once between the two lines' ends. "Faces 4 and 8 (a plane and a cylinder) coincide along
//! it", "a shell of the arrangement is kept on one side of a plane and dropped on another".
use cad_kernel::boolean::{combined_written,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{PI,TAU};

type P = [f64;2];

/// A drawing turned by `turn` about the plate's middle, its points kept to `decimals`; and, where
/// `solved`, its arcs as a solve leaves them (`settled`), what the kernel is given of a document.
struct Drawn { turn: f64,decimals: i32,solved: bool }

impl Drawn {
    fn at(&self,p: P) -> P {
        let (s,c) = self.turn.sin_cos();
        let (x,y) = (p[0]-50.,p[1]-30.);
        let to = 10f64.powi(self.decimals);
        [50.+c*x-s*y,30.+s*x+c*y].map(|v| (v*to).round()/to)
    }
    fn polygon(&self,p: [P;4],z: [f64;2]) -> Brep {
        let q = p.map(|p| self.at(p));
        lifted((0..4).map(|i| line(q[i],q[(i+1)%4])).collect(),z)
    }
    /// The obround of radius 6 from `a` to `b`.
    fn obround(&self,a: P,b: P,z: [f64;2]) -> Brep {
        let d = [b[0]-a[0],b[1]-a[1]];
        let l = d[0].hypot(d[1]);
        let k = [-6.*d[1]/l,6.*d[0]/l];
        let q = [[a[0]-k[0],a[1]-k[1]],[b[0]-k[0],b[1]-k[1]],[b[0]+k[0],b[1]+k[1]],[a[0]+k[0],a[1]+k[1]]].map(|p| self.at(p));
        let end = |c: P,q: [P;2]| if self.solved { settled(self.at(c),q,6.) } else { (self.at(c),q) };
        let (ca,[q3,q0]) = end(a,[q[3],q[0]]);
        let (cb,[q1,q2]) = end(b,[q[1],q[2]]);
        lifted(vec![arc(ca,q3,q0),line(q0,q1),arc(cb,q1,q2),line(q2,q3)],z)
    }
}

/// An arc's centre and ends as a drawing's solve leaves them, its ends written to a few decimals and
/// its radius `r`: the least move of the seven numbers together that stands both ends at one radius
/// from the centre (`|q − c| = r`, two rows, their least-norm Newton steps). So the ends move with the
/// radius, by up to half the last decimal, and the straight sides they bound with them.
fn settled(mut c: P,mut q: [P;2],mut r: f64) -> (P,[P;2]) {
    for _ in 0..4 {
        let d = q.map(|q| [q[0]-c[0],q[1]-c[1]]);
        let l = d.map(|d| d[0].hypot(d[1]));
        let u = [0,1].map(|i| [d[i][0]/l[i],d[i][1]/l[i]]);
        let e = [r-l[0],r-l[1]];
        // the rows' gram matrix: an end's own two numbers, the centre's and the radius
        let (on,off) = (3.,u[0][0]*u[1][0]+u[0][1]*u[1][1]+1.);
        let det = on*on-off*off;
        let w = [(on*e[0]-off*e[1])/det,(on*e[1]-off*e[0])/det];
        for i in 0..2 { for k in 0..2 {
            q[i][k] += w[i]*u[i][k];
            c[k] -= w[i]*u[i][k];
        } }
        r -= w[0]+w[1];
    }
    (c,q)
}

fn line(a: P,b: P) -> ProfileEdge { ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]} }

/// The arc from `a` round to `b` about `c`, its centre moved along their chord to stand as far from
/// the one as from the other.
fn arc(c: P,a: P,b: P) -> ProfileEdge {
    let d = [b[0]-a[0],b[1]-a[1]];
    let off = ((c[0]-0.5*(a[0]+b[0]))*d[0]+(c[1]-0.5*(a[1]+b[1]))*d[1])/(d[0]*d[0]+d[1]*d[1]);
    let c = [c[0]-off*d[0],c[1]-off*d[1]];
    let at = |p: P| (p[1]-c[1]).atan2(p[0]-c[0]);
    let (from,to) = (at(a),at(b));
    ProfileEdge::Arc {frame:Frame::new([c[0],c[1],0.],[0.,0.,1.],[1.,0.,0.]),r:(a[0]-c[0]).hypot(a[1]-c[1]),
        span:Some([from,if to > from { to } else { to+TAU }])}
}

fn lifted(edges: Vec<ProfileEdge>,z: [f64;2]) -> Brep {
    let normal: V = [0.,0.,1.];
    prism(&Profile {names:vec![],origin:[0.;3],normal,loops:vec![edges]},z[0],z[1]).unwrap()
}

/// `a op b`, sound, and holding with the other half of `a` what `a` holds; or why it is refused. (The
/// halves of one step are two selections from one arrangement, so refused together or not at all.)
fn step(of: &str,a: &Brep,b: &Brep,op: Op) -> Result<Brep,String> {
    let build = |op: Op| {
        let r = combined_written(a,None,b,op,0.).map_err(|e| format!("{of}, {op:?}: {e}"))?.0;
        r.check(10.*tolerance(a.size().max(b.size()))).unwrap_or_else(|e| panic!("{of}, {op:?}: {e}"));
        Ok::<Brep,String>(r)
    };
    let kept = build(op)?;
    let rest = build(if op == Op::Common { Op::Cut } else { Op::Common })?;
    let (v,whole) = (volume(&kept)+volume(&rest),volume(a));
    assert!((v-whole).abs() < 1e-9*whole,"{of}: {v} in its halves, {whole} whole");
    Ok(kept)
}

/// The plate with its pocket, clipped flat `off` its end's centre, and its groove from `g[0]` to
/// `g[1]`: its volume.
fn plate(of: &str,d: &Drawn,off: f64,g: [P;2]) -> Result<f64,String> {
    let of = &format!("{of} at {:.0} degrees to {} decimals{}",d.turn.to_degrees(),d.decimals,if d.solved { ", solved" } else { "" });
    let whole = d.polygon([[0.,0.],[100.,0.],[100.,60.],[0.,60.]],[0.,20.]);
    let x = 30.+off;
    let clip = d.polygon([[x,-20.],[120.,-20.],[120.,80.],[x,80.]],[-5.,25.]);
    let pocket = step(&format!("{of}, clipped"),&d.obround([30.,30.],[60.,30.],[10.,21.]),&clip,Op::Common)?;
    let part = step(&format!("{of}, pocketed"),&whole,&pocket,Op::Cut)?;
    Ok(volume(&step(&format!("{of}, grooved"),&part,&d.obround(g[0],g[1],[16.,21.]),Op::Cut)?))
}

/// **The drawings of `c5.py`** (#976's generator): the groove's end on the pocket's end's own circle and
/// the clip tangent to both (`coax`), the groove's end tangent to the pocket's (`tan`) or to its side
/// (`tan2`), its side tangent to the pocket's end where the clip cuts it off (`side`).
/// Every turn is cut right but those `refused`, where the rounding leaves the drawing itself a
/// feature some tens of tolerances wide at the tangency (a strip of a wall 1.9 micrometres wide, two
/// walls crossing four micrometres deep): those are refused, or cut right.
fn every_turn(decimals: i32,solved: bool,refused: &[(&str,i32)]) {
    let half = 18.*PI;
    let pocket = |cut: f64| 120000.-10.*(360.+half+cut);
    let docs = [("coax",-6.,[[30.,30.],[30.,-20.]],pocket(half)-4.*(360.+half-half-36.-0.5*half)),
        ("tan",-6.,[[18.,30.],[-20.,30.]],pocket(half)-4.*(216.+half)),
        ("side",0.,[[24.,80.],[24.,-20.]],pocket(0.)-4.*720.),
        ("tan2",0.,[[30.,42.],[30.,90.]],pocket(0.)-4.*(216.+half))];
    for (name,off,g,want) in docs { for turn in (3..45).step_by(3) {
        let v = match plate(name,&Drawn {turn:(turn as f64).to_radians(),decimals,solved},off,g) {
            Ok(v) => v,
            Err(why) => { assert!(refused.contains(&(name,turn)),"{why}"); continue }
        };
        // (every wall moved by half the last decimal in each coordinate: about 8000 mm² of them)
        let within = 8e3*0.5f64.sqrt()*10f64.powi(-decimals)+1e-6;
        assert!((v-want).abs() < within,"{name} at {turn} degrees to {decimals} decimals: {v}, not {want}");
    } }
}

#[test]
fn a_wall_grazed_as_a_drawing_to_four_decimals_leaves_it_is_cut() { every_turn(4,false,&[]); every_turn(4,true,&[]) }
#[test]
fn a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut() { every_turn(5,false,&[("coax",9)]); every_turn(5,true,&[]) }
#[test]
fn a_wall_grazed_as_a_drawing_to_six_decimals_leaves_it_is_cut() { every_turn(6,false,&[]); every_turn(6,true,&[]) }
#[test]
fn a_wall_grazed_as_a_drawing_to_seven_decimals_leaves_it_is_cut() { every_turn(7,false,&[]); every_turn(7,true,&[]) }

/// **The issue's own four documents**, at their turns and to five decimals.
#[test]
fn the_four_drawings_of_the_issue_are_cut() {
    for (name,turn,off,g,want) in [("coax",17,-6.,[[30.,30.],[30.,-20.]],114086.12),("tan",30,-6.,[[18.,30.],[-20.,30.]],114178.83),
        ("side",30,0.,[[24.,80.],[24.,-20.]],112954.51),("tan2",30,0.,[[30.,42.],[30.,90.]],114744.32)] {
        let v = plate(name,&Drawn {turn:(turn as f64).to_radians(),decimals:5,solved:true},off,g).unwrap_or_else(|e| panic!("{e}"));
        assert!((v-want).abs() < 0.03,"{name} at {turn} degrees: {v}, not {want}");
    }
}

/// **The groove's end tangent to the pocket's, at every whole degree**: their two cylinders cross in two
/// lines, the clipped pocket's two corners a hair from one each, and each line is its corner's edge.
#[test]
fn two_walls_crossing_at_two_corners_meet_at_both() {
    let want = 120000.-10.*(360.+36.*PI)-4.*(216.+18.*PI);
    for decimals in 4..=5 { for solved in [false,true] { for turn in 1..90 {
        let v = plate("tan",&Drawn {turn:(turn as f64).to_radians(),decimals,solved},-6.,[[18.,30.],[-20.,30.]]).unwrap_or_else(|e| panic!("{e}"));
        let within = 8e3*0.5f64.sqrt()*10f64.powi(-decimals);
        assert!((v-want).abs() < within,"{turn} degrees to {decimals} decimals: {v}, not {want}");
    } } }
}
