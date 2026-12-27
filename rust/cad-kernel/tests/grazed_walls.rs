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
/// Each of `turns` is cut right but those `refused`, where the rounding leaves the drawing itself a
/// feature some tens of tolerances wide at the tangency (two edges some micrometres apart, one at
/// one end and two at the other). **The list only shrinks**: a turn not on it is refused no more,
/// and one on it that is cut is taken off.
fn turned(turns: impl Iterator<Item=i32>+Clone,decimals: i32,solved: bool,refused: &[(&str,&[i32])]) {
    let half = 18.*PI;
    let pocket = |cut: f64| 120000.-10.*(360.+half+cut);
    let docs = [("coax",-6.,[[30.,30.],[30.,-20.]],pocket(half)-4.*(360.+half-half-36.-0.5*half)),
        ("tan",-6.,[[18.,30.],[-20.,30.]],pocket(half)-4.*(216.+half)),
        ("side",0.,[[24.,80.],[24.,-20.]],pocket(0.)-4.*720.),
        ("tan2",0.,[[30.,42.],[30.,90.]],pocket(0.)-4.*(216.+half))];
    let listed = |name: &str,turn: i32| refused.iter().any(|&(n,t)| n == name && t.contains(&turn));
    let mut wrong: Vec<String> = Vec::new();
    for (name,off,g,want) in docs { for turn in turns.clone() {
        let v = match plate(name,&Drawn {turn:(turn as f64).to_radians(),decimals,solved},off,g) {
            Ok(v) => v,
            Err(why) => { if !listed(name,turn) { wrong.push(why) } continue }
        };
        if listed(name,turn) { wrong.push(format!("{name} at {turn} degrees to {decimals} decimals is cut: take it off the list")) }
        // (every wall moved by half the last decimal in each coordinate: about 8000 mm² of them)
        let within = 8e3*0.5f64.sqrt()*10f64.powi(-decimals)+1e-6;
        assert!((v-want).abs() < within,"{name} at {turn} degrees to {decimals} decimals: {v}, not {want}");
    } }
    assert!(wrong.is_empty(),"{}",wrong.join("\n"));
}

/// Every third turn of an eighth.
fn every_turn(decimals: i32,solved: bool) { turned((3..45).step_by(3),decimals,solved,&[]) }

#[test]
fn a_wall_grazed_as_a_drawing_to_four_decimals_leaves_it_is_cut() { every_turn(4,false); every_turn(4,true) }
/// **At five decimals, every whole degree** (a corner is some micrometres off its tangency there, about
/// as far as a vertex reaches): the turns still refused, by name.
#[test]
fn a_wall_grazed_as_a_drawing_to_five_decimals_leaves_it_is_cut() {
    turned(1..90,5,false,&[("coax",&[9,38,52]),("tan2",&[57,71,77])]);
    turned(1..90,5,true,&[("coax",&[31,38,52]),("side",&[31,59])]);
}
#[test]
fn a_wall_grazed_as_a_drawing_to_six_decimals_leaves_it_is_cut() { every_turn(6,false); every_turn(6,true) }
#[test]
fn a_wall_grazed_as_a_drawing_to_seven_decimals_leaves_it_is_cut() { every_turn(7,false); every_turn(7,true) }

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

/// **Two corners farther apart than a vertex reaches stay two, whatever one was measured off**: two
/// wedges side by side whose feet meet in one corner, there merged from a hair farther apart than the
/// next step reaches, and whose backs stand a hair farther apart still (what two runs of a rim's
/// chamfer leave either side of a flat, their inner corners on one meridian, geomsolver's
/// `curved_ends::a_keyed_bore_and_flats_are_rimmed_together`). Joined to a body far off, the backs'
/// corners end edges measured as far off as the feet were merged from, farther than they stand apart:
/// taken for one by that, the wedges' ends closed up and the solid lost their sliver.
#[test]
fn two_corners_a_merged_ones_gap_apart_stay_two() {
    let q = [[-100.,-60.],[-90.,-60.],[-90.,60.],[-100.,60.]];
    let far = lifted((0..4).map(|i| line(q[i],q[(i+1)%4])).collect(),[0.,10.]);
    let tol = tolerance(200.);
    let (foot,back) = (0.5*1.03*8.*tol,0.5*1.07*8.*tol);
    let wedge = |s: f64| {
        let q = [[74.,s*foot],[75.,s*back],[75.,s*8.],[74.,s*8.]];
        let n = if s > 0. { [0,1,2,3] } else { [0,3,2,1] };
        let block = lifted((0..4).map(|i| line(q[n[i]],q[n[(i+1)%4]])).collect(),[0.,1.]);
        // under the plane rising from the foot to the back's top
        let c = [[74.,-9.,0.],[76.,-9.,0.],[76.,-9.,2.]];
        let edges = (0..3).map(|i| ProfileEdge::Line {a:c[i],b:c[(i+1)%3]}).collect();
        let under = prism(&Profile {names:vec![],origin:c[0],normal:[0.,1.,0.],loops:vec![edges]},0.,18.).unwrap();
        combined_written(&block,None,&under,Op::Common,0.).unwrap().0
    };
    let (a,b) = (wedge(-1.),wedge(1.));
    let two = combined_written(&a,None,&b,Op::Union,1.05*tol).unwrap().0;
    let all = combined_written(&two,None,&far,Op::Union,tol).unwrap_or_else(|e| panic!("{e}")).0;
    let want = volume(&a)+volume(&b)+volume(&far);
    assert!((volume(&all)-want).abs() < 1e-9*want,"{} of {want}",volume(&all));
    assert_eq!(all.vertices().len(),two.vertices().len()+far.vertices().len());
}

/// **A pocket's corner off the groove's wall that its clip is one plane with, in the drawings where it
/// stands past the reach the two are read as one at**: the corner cuts the wall's foot, is one corner
/// with the wall's own, and the edge between is one edge, not two a micrometre apart.
#[test]
fn a_corner_on_a_plane_two_solids_share_is_one_corner() {
    let want = 120000.-10.*(360.+18.*PI)-4.*720.;
    for turn in [7,32,58,83] {
        let v = plate("side",&Drawn {turn:(turn as f64).to_radians(),decimals:5,solved:true},0.,[[24.,80.],[24.,-20.]]).unwrap_or_else(|e| panic!("{e}"));
        assert!((v-want).abs() < 0.03,"{turn} degrees: {v}, not {want}");
    }
}

/// **The pocket's other corner, whose upright edge the groove's floor crosses just past its own rim**: the
/// edge lies on the plane the floor ends on, measured farther off it than a vertex reaches, so the two
/// meet on the rim. Passed by, the floor's rim ran on uncut and two walls lay on one plane beside it.
#[test]
fn an_edge_on_a_shared_plane_crosses_a_face_ending_there_on_its_rim() {
    let want = 120000.-10.*(360.+18.*PI)-4.*720.;
    for turn in [5,19,22,68,71,85] {
        let v = plate("side",&Drawn {turn:(turn as f64).to_radians(),decimals:5,solved:false},0.,[[24.,80.],[24.,-20.]]).unwrap_or_else(|e| panic!("{e}"));
        assert!((v-want).abs() < 0.03,"{turn} degrees: {v}, not {want}");
    }
}

/// **A corner two solids place a micrometre or two apart on the same three walls is one corner**, though no
/// wall of theirs is one plane: a groove's round end all but tangent to a pocket's side, both cut by the
/// pocket's flat end and the groove's floor; and the edges up from it, along the side and along the round, one.
#[test]
fn a_corner_on_the_same_three_walls_is_one_corner() {
    let want = 120000.-10.*(360.+18.*PI)-4.*(216.+18.*PI);
    for (solved,turns) in [(false,&[5,61][..]),(true,&[19,32,58])] { for &turn in turns {
        let v = plate("tan2",&Drawn {turn:(turn as f64).to_radians(),decimals:5,solved},0.,[[30.,42.],[30.,90.]]).unwrap_or_else(|e| panic!("{e}"));
        assert!((v-want).abs() < 0.03,"{turn} degrees: {v}, not {want}");
    } }
}

/// **A line crossing a round wall in and out again is at two corners, however near**: a floor, a flat side
/// cutting just into a round one, and that. The same three walls at one corner, placed apart, have one; and
/// where the side is all but tangent to the round one the three do not say.
#[test]
fn a_line_in_and_out_of_a_round_wall_is_at_two_corners() {
    use cad_kernel::geom::Surface;
    use cad_kernel::ssi::cross_once;
    let floor = Surface::Plane(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]));
    let round = Surface::Cylinder(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),1e-3);
    for chord in [1e-3,1e-4,5e-5] {
        let y = (1e-6-0.25*chord*chord as f64).sqrt();
        let side = Surface::Plane(Frame::new([0.,y,0.],[0.,1.,0.],[1.,0.,0.]));
        let (p,q) = ([-0.5*chord,y,0.],[0.5*chord,y,0.]);
        for three in [[&floor,&side,&round],[&round,&floor,&side],[&side,&floor,&round]] {
            assert_eq!(cross_once(three,p,q),Some(false),"{chord}");
            assert_eq!(cross_once(three,p,[p[0]+1e-7,p[1]-1e-7,1e-7]),Some(true),"{chord}");
        }
    }
    let grazing = Surface::Plane(Frame::new([0.,1e-3,0.],[0.,1.,0.],[1.,0.,0.]));
    assert_eq!(cross_once([&floor,&grazing,&round],[-1e-6,1e-3,0.],[1e-6,1e-3,0.]),None);
}

/// **A circle's two halves are two edges, though they stand between the same two corners on the same two
/// surfaces**, one of them a plane two solids share: a disc on a disc, each rim in halves, on one another
/// and one within the other.
#[test]
fn a_circles_two_halves_on_a_shared_plane_stay_two() {
    let disc = |r: f64,z: [f64;2]| lifted(vec![arc([0.,0.],[r,0.],[-r,0.]),arc([0.,0.],[-r,0.],[r,0.])],z);
    for (r,ops) in [(5.,[Op::Union,Op::Cut]),(3.,[Op::Union,Op::Cut])] { for op in ops {
        let (below,on) = (disc(5.,[0.,2.]),disc(r,[2.,3.]));
        let got = volume(&combined_written(&below,None,&on,op,0.).unwrap_or_else(|e| panic!("{r} {op:?}: {e}")).0);
        let want = 50.*PI+if op == Op::Union { PI*r*r } else { 0. };
        assert!((got-want).abs() < 1e-9*want,"{r} {op:?}: {got}, not {want}");
    } }
}
