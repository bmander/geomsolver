//! **Two spheres nearly one** (#1956): of one radius or nearly, their centres a hair apart. They meet in
//! a circle square to the line of their centres however near those are, in closed form, until they are one
//! surface; and what a ball and its seat share is a film each side of it.
use cad_kernel::boolean::{combined,common,Op,SHARED};
use cad_kernel::build::{block,sphere};
use cad_kernel::geom::{tolerance,Surface,V};
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,Coedge,EdgeCurve,Editor,FaceId,Pcurve};
use cad_kernel::util::space::{add,cross,distance,dot,norm,scale,sub,unit};

const Z: V = [0.,0.,1.];
const R: f64 = 8.;

/// A block's top hollowed by half the ball about the origin.
fn seat() -> Brep { seat_about(Z) }

/// `seat`, its own ball's axis `axis`.
fn seat_about(axis: V) -> Brep {
    combined(&block([-20.,-20.,-20.],[20.,20.,0.]).unwrap(),&sphere([0.;3],axis,R).unwrap(),Op::Cut,0.).unwrap()
}

/// How deep a ball moved by `d` and grown by `dr` is in the seat.
fn deep(d: V,dr: f64) -> f64 {
    // the farthest it goes past the ball it was, over the lower half of directions
    let low = d[0].hypot(d[1]);
    dr+if d[2] <= 0. { dot(d,d).sqrt() } else { low }
}

/// **Two of one centre and two radii are two surfaces that meet nowhere**, known at once: they were
/// searched for a meeting to the search's limit, and refused.
#[test]
fn two_spheres_of_one_centre_do_not_meet() {
    let (ball,t) = (sphere([0.;3],Z,R).unwrap(),tolerance(2.*R));
    for dr in [20.,100.,1e4] {
        let inner = sphere([0.;3],[1.,2.,3.],R-dr*t).unwrap();
        let c = combined(&ball,&inner,Op::Common,0.).unwrap();
        let want = 4./3.*std::f64::consts::PI*(R-dr*t).powi(3);
        assert!((volume(&c)-want).abs() < 1e-9*want,"{dr}: {} not {want}",volume(&c));
        let shell = combined(&ball,&inner,Op::Cut,0.).unwrap();
        assert_eq!(shell.faces().len(),2,"{dr}");
    }
}

/// **A ball a hair into its seat shares a film with it, and one within reach of it nothing**: from the
/// kernel's tolerance under to a hundredth over, along the ball's axis, square to it, across it, through
/// its seam, and the radii one or as little apart. No offset between the one reading and the other is
/// left without an answer.
#[test]
fn a_ball_a_hair_into_its_seat_is_read_at_every_offset() {
    let (seat,t) = (seat(),tolerance(seat().size()));
    let ways: [(V,V);8] = [([0.,0.,-1.],Z),([0.,0.,1.],Z),([1.,0.,0.],Z),([0.,-1.,0.],[1.,2.,3.]),([0.,0.,-1.],[1.,0.,0.]),
        ([1.,0.,-1.],[1.,2.,3.]),([0.48,0.64,-0.6],Z),([0.3,-0.9,0.2],Z)];
    let mut wrong = vec![];
    for (way,axis) in ways {
        for dr in [0.,-2.,2.] {
            for k in [0.,0.5,1.,2.,4.,6.3,8.,10.,12.,13.,15.8,25.,100.,1e3,1e4,1e5] {
                let d = unit(way).map(|x| x*k*t);
                let ball = sphere(d,axis,R+dr*t).unwrap();
                let deep = deep(d,dr*t)/t;
                match common(&seat,&ball) {
                    Ok(c) if c.faces().is_empty() && deep > SHARED => wrong.push(format!("{way:?} {k} {dr}: {deep} deep and nothing shared")),
                    Ok(c) if !c.faces().is_empty() && deep <= 1. => wrong.push(format!("{way:?} {k} {dr}: {deep} deep and {} faces",c.faces().len())),
                    Ok(_) => {}
                    Err(e) => wrong.push(format!("{way:?} {k} {dr}: {e}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{} {wrong:#?}",wrong.len());
}

/// The film is the one the two spheres leave: of one radius `d` apart along the axis, `π R² d` in the
/// half ball under the top.
#[test]
fn the_film_a_sunk_ball_shares_is_its_depth_by_the_seats_shadow() {
    let (seat,t) = (seat(),tolerance(seat().size()));
    for k in [16.,40.,100.,1e3,1e4] {
        let c = combined(&seat,&sphere([0.,0.,-k*t],Z,R).unwrap(),Op::Common,0.).unwrap();
        let want = std::f64::consts::PI*R*R*k*t;
        assert!((volume(&c)-want).abs() < 1e-3*want+2.*t,"{k}: {} not {want}",volume(&c));
    }
}

/// **A plane a few tolerances beside a ball's pole cuts it in two**: the circle it leaves is taken onto
/// the pole, and ends there.
#[test]
fn a_plane_beside_a_balls_pole_cuts_it() {
    let ball = sphere([0.;3],Z,R).unwrap();
    for k in [0.,0.5,1.,2.,3.,4.,6.,10.,30.] {
        let x = k*tolerance(40.);
        let half = block([x,-20.,-20.],[20.,20.,20.]).unwrap();
        for op in [Op::Common,Op::Cut] {
            combined(&ball,&half,op,0.).unwrap_or_else(|e| panic!("{k} {op:?}: {e}"));
        }
    }
}

/// The film a ball moved by `d` and grown by `dr` shares with the seat, to first order in them: its volume,
/// and its area on either ball. Over the lower half of directions `n` the ball stands `n·d + dr` past the
/// seat's, which round a parallel is in closed form.
fn film(d: V,dr: f64) -> (f64,f64) {
    const N: usize = 20_000;
    let (mut volume,mut area) = (0.,0.);
    for i in 0..N {
        let z = -1.+(i as f64+0.5)/N as f64;
        let (x,b) = (d[0].hypot(d[1])*(1.-z*z).sqrt(),d[2]*z+dr);
        // (half the turn over which `x cos φ + b` is more than nought)
        let half = if b >= x { std::f64::consts::PI } else if b <= -x { 0. } else { (-b/x).acos() };
        volume += 2.*(x*half.sin()+b*half)*R*R/N as f64;
        area += 2.*half*R*R/N as f64;
    }
    (volume,area)
}

/// What is wrong with the poles of `c`, `op` of the seat (its ball's axis `axes[0]`) and the ball `d` off it,
/// `dr` larger (its axis `axes[1]`): **a pole on the result's boundary stands at an edge of its own there,
/// and one off it at none**. Which it is, is read from where the point stands to the other ball and the top,
/// three tolerances `t` clear of both.
fn poles_wrong(c: &Brep,axes: [V;2],d: V,dr: f64,op: Op,t: f64) -> Vec<String> {
    let (balls,mut wrong) = ([([0.;3],R),(d,R+dr)],vec![]);
    for k in 0..2 {
        for side in [1.,-1.] {
            let ((o,r),(other,far)) = (balls[k],balls[1-k]);
            let p = add(o,scale(unit(axes[k]),side*r));
            let past = distance(p,other)-far;
            if past.abs() < 3.*t || p[2].abs() < 3.*t { continue }
            let (outside,low) = (past > 0.,p[2] < 0.);
            let there = match (op,k) {
                // the film: in the moved ball and out of the seat's, under the top
                (Op::Common,0) => low && !outside,
                (Op::Common,_) | (Op::Cut,_) => low && outside,
                (Op::Union,0) => low && outside,
                (Op::Union,_) => !low || !outside,
            };
            let edges = c.faces().iter().filter(|f| matches!(&f.surface,Surface::Sphere(s,_) if s.o == o)).flat_map(|f| f.loops.iter().flatten())
                .filter(|u| { let e = &c.edges()[u.edge.index()]; matches!(e.curve,EdgeCurve::Degenerate) && distance(c.vertices()[e.v[0].index()].p,p) < 1e-6 }).count();
            if there != (edges > 0) { wrong.push(format!("ball {k}'s pole {p:?} is {}on the boundary, {edges} edges there",if there { "" } else { "not " })) }
        }
    }
    wrong
}

/// What is wrong with the areas of `c`'s two spheres, each measured from its mesh, against `film`'s.
fn areas_wrong(c: &Brep,d: V,dr: f64,op: Op) -> Vec<String> {
    let mesh = match cad_kernel::mesh::mesh(c,0.02,0.2) { Ok(m) => m,Err(e) => return vec![format!("no mesh: {e}")] };
    let mut areas = [0.;2];
    for (tri,&f) in mesh.tris.iter().zip(&mesh.of) {
        let Surface::Sphere(s,_) = &c.faces()[f as usize].surface else { continue };
        let p = tri.map(|i| mesh.pts[i as usize]);
        areas[(s.o == d) as usize] += 0.5*norm(cross(sub(p[1],p[0]),sub(p[2],p[0])));
    }
    let (half,film) = (2.*std::f64::consts::PI*R*R,film(d,dr).1);
    let want = match op { Op::Common => [film,film],Op::Cut => [half-film,film],Op::Union => [half-film,2.*half-film] };
    // (a mesh to a fiftieth of a sag is short of its sphere by a five-hundredth)
    if (0..2).all(|k| (areas[k]-want[k]).abs() < 0.1+4e-3*want[k]) { vec![] } else { vec![format!("its spheres {areas:?}, not {want:?}")] }
}

/// The seat's volume (`Cut`), the film's (`Common`) or the two's (`Union`), by `film`.
fn wanted(d: V,dr: f64,op: Op) -> f64 {
    let (film,pi) = (film(d,dr).0,std::f64::consts::PI);
    let seat = 32_000.-2./3.*pi*R.powi(3);
    match op { Op::Common => film,Op::Cut => seat-film,Op::Union => seat+4./3.*pi*(R+dr).powi(3)-film }
}

/// **A ball sunk sideways into its seat has its seam and its pole at every depth** (#1978), from where the
/// two balls are no longer one surface to a hundredth: along the seam, square to it and across, the radii one
/// or a hair apart, what they share, the seat cut and the two together. The seat's seam crosses the sunk ball
/// `k/√2` tolerances from its end at the rim, and runs along it there: between 16 tolerances and 90 that was
/// read as a touch at the end, where the circle the balls meet in does not pass. The circle had no vertex on
/// the seam, and the face beside it was closed round its pole with no seam and no edge there, half or twice
/// its area.
#[test]
fn a_ball_sunk_sideways_has_its_seam_and_its_pole_at_every_depth() {
    let (seat,t) = (seat(),tolerance(seat().size()));
    let mut wrong = vec![];
    for way in [[0.,1.,-1.],[0.,-1.,-1.],[1.,0.,-1.],[-1.,0.,-1.],[1.,1.,-1.],[0.48,0.64,-0.6]] {
        for dr in [0.,-3.] {
            for k in [13.,15.,17.,23.,40.,64.,80.,90.,95.,130.,1e3,1e4] {
                for op in [Op::Common,Op::Cut,Op::Union] {
                    let (d,dr) = (unit(way).map(|x| x*k*t),dr*t);
                    let ball = sphere(d,Z,R+dr).unwrap();
                    let bad = match combined(&seat,&ball,op,0.) {
                        Ok(c) => {
                            let mut bad = poles_wrong(&c,[Z,Z],d,dr,op,t);
                            bad.extend(areas_wrong(&c,d,dr,op));
                            let (v,want) = (volume(&c),wanted(d,dr,op));
                            // (second order in the depth, and what the walls' rims are measured to)
                            if (v-want).abs() > 2e-5+300.*dot(d,d)+1e-8*want { bad.push(format!("volume {v}, not {want}")) }
                            bad
                        }
                        Err(e) => vec![e.to_string()],
                    };
                    if !bad.is_empty() { wrong.push(format!("{way:?} {k} {dr:.1e} {op:?}: {}",bad.join("; "))) }
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{} wrong: {wrong:#?}",wrong.len());
}

/// **And whichever way each ball's axis lies** (#1978): through the seam or the pole and beside them, the
/// ball's axis its seat's or not. The ball sunk along its own axis, a hair aslant, has the circle the two
/// meet in end within a tolerance of its pole, where no gap was recorded and its loop had no edge along the
/// pole. Held to its poles and its areas: a face beside a pole is measured wrongly, whatever holds it (#1977).
#[test]
fn a_sunk_ball_has_its_poles_whichever_way_it_lies() {
    let t = tolerance(seat().size());
    let (x,tilted,hair) = ([1.,0.,0.],[1.,2.,3.],[1e-6,0.,1.]);
    let cases: [(V,V,V,&[f64]);9] = [
        (Z,x,[1.,0.,-1e-3],&[17.,40.,80.,95.,130.,1e3]),
        (x,x,[1.,0.,-1e-3],&[17.,40.,80.,95.,130.,1e3]),
        (Z,x,[1.,0.,0.],&[17.,40.,80.,95.,130.,1e3]),
        (x,Z,[-1.,0.,0.],&[13.,17.,40.,80.,95.,130.]),
        // (at 80 the cut is refused, as it was: two cells of the top joined round an edge)
        (hair,Z,[-1.,0.,0.],&[13.,17.,40.,95.,130.]),
        (tilted,Z,[-1.,0.,0.],&[13.,17.,40.,80.,95.,130.]),
        (tilted,tilted,[1.,1.,-1.],&[17.,23.,40.]),
        (tilted,Z,[1.,0.,-1.],&[17.,23.,40.,80.,95.]),
        (Z,tilted,[1.,0.,-1.],&[17.,23.,40.,80.,95.]),
    ];
    let mut wrong = vec![];
    for (a,b,way,ks) in cases {
        let seat = seat_about(a);
        for &k in ks {
            for dr in [0.,-3.] {
                for op in [Op::Common,Op::Cut,Op::Union] {
                    let (d,dr) = (unit(way).map(|x| x*k*t),dr*t);
                    let bad = match combined(&seat,&sphere(d,b,R+dr).unwrap(),op,0.) {
                        Ok(c) => [poles_wrong(&c,[a,b],d,dr,op,t),areas_wrong(&c,d,dr,op)].concat(),
                        Err(e) => vec![e.to_string()],
                    };
                    if !bad.is_empty() { wrong.push(format!("{a:?} {b:?} {way:?} {k} {dr:.1e} {op:?}: {}",bad.join("; "))) }
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{} wrong: {wrong:#?}",wrong.len());
}

/// **A face closed round a pole its loop does not reach is refused** (#1978): half a ball's, its seam and its
/// pole's edge left out and its rim read from nought round to nought again. That loop closes, every point of
/// it on its edge, and was passed; its pcurve leaps a whole turn on the way.
#[test]
fn a_rim_leaping_a_period_is_refused() {
    let t = tolerance(40.);
    let half = combined(&block([-20.,-20.,-20.],[20.,20.,0.]).unwrap(),&sphere([0.;3],Z,R).unwrap(),Op::Common,0.).unwrap();
    half.check(t).unwrap();
    let fi = half.faces().iter().position(|f| matches!(f.surface,Surface::Sphere(..))).unwrap();
    let rim = half.faces()[fi].loops[0].iter().find(|u| {
        let e = &half.edges()[u.edge.index()];
        matches!(e.curve,EdgeCurve::Curve(_)) && e.point(0.5*(e.t[0]+e.t[1]),half.vertices())[2].abs() < 1e-9
    }).unwrap();
    let mut bad = Editor::from_brep(half.clone());
    bad.set_face_loops(FaceId::new(fi),vec![vec![Coedge {pcurve:Pcurve::Inverse {a:[0.;2],b:[0.;2]},..rim.clone()}]]);
    let e = bad.check(t).unwrap_err().to_string();
    assert!(e.contains("leaps a period of its sphere"),"{e}");
}
