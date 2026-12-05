//! **The contact's road over a smooth tool** (`brep::swept::smooth`): a tapered worm's thread — its
//! flanks screws of a line along a cone, its crest and root cones, each parted every half turn —
//! turned about its axis while the face gear it hobs turns under it, the spiroid's mesh.
use cad_kernel::build::{kept,tapered,Profile,ProfileEdge};
use cad_kernel::swept::smooth::{fraction,Held,Lives,Piece,Smooth,Tie,STATIONS};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory,Twist};
use cad_kernel::util::space::{cross,distance,sub,unit};
use std::f64::consts::{FRAC_PI_2,TAU};

type V = [f64;3];

fn polygon(pts: &[V]) -> Profile {
    let n = unit(cross(sub(pts[1],pts[0]),sub(pts[2],pts[0])));
    Profile {origin:pts[0],normal:n,loops:vec![pts.iter().enumerate().map(|(i,&p)| ProfileEdge::Line {a:p,b:pts[(i+1)%pts.len()]}).collect()],names:Vec::new()}
}

/// The spiroid's worm: a trapezoidal section (20° flanks) screwed along the 5° cone about the line
/// through `(0, 30, 6)` along `x`, a turn a radian of rise, cut off at `x = 0` and `x = 52`.
fn thread() -> Brep { thread_over(-3.5,55.5) }

/// The same worm screwed from its section at the turn `s0` (where it stands at `x = s0`) to `s1`:
/// each of its faces parted every half turn from `s0`.
fn thread_over(s0: f64,s1: f64) -> Brep {
    let (t5,t20) = (5f64.to_radians().tan(),20f64.to_radians().tan());
    let corner = |r0: f64,x: f64| { let (x,r) = (x+s0,r0+(x+s0)*t5); [x,30.+r*f64::cos(s0),6.+r*f64::sin(s0)] };
    let (xa,xb) = (FRAC_PI_2+2.5*t20,FRAC_PI_2-2.5*t20);
    let p = polygon(&[corner(3.5,-xa),corner(8.5,-xb),corner(8.5,xb),corner(3.5,xa)]);
    let b = tapered(&p,[0.,30.,6.],[1.,0.,0.],s1-s0,s1-s0,5f64.to_radians()).unwrap();
    let c = kept(&b,[0.,0.,0.],[1.,0.,0.],0.).unwrap();
    kept(&c,[52.,0.,0.],[-1.,0.,0.],0.).unwrap()
}

/// The worm turning about its axis seen from the gear turning a thirtieth as fast about `z`.
fn path() -> Trajectory {
    let worm = Trajectory::Twist(Screw {origin:[0.,30.,6.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
}

const TOL: f64 = 1e-7;

/// **The contact at an instant is closed paths of curves and stretches**: the worm read as four
/// smooth groups of eighteen or nineteen faces (two flanks, crest and root, each parted every half
/// turn) and its two end planes, its sharp edges as chains between two groups; every curve's
/// points on its group with `n · v` nought there, each end a root of its group's `g` on a chain;
/// each root the end of one curve and one stretch — the face whose contact passes its parting a
/// hair from the crest, in contact there only in the corner, read from its root on the boundary
/// (`contacts::face_contact`), where the grid saw no crossing of it within the face.
#[test]
fn a_smooth_tools_contact_at_an_instant_is_curves_and_stretches_root_to_root() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let mut sizes: Vec<usize> = read.groups.iter().map(|g| g.faces.len()).collect();
    sizes.sort();
    assert_eq!(sizes,[1,1,18,18,19,19]);
    let w = Twist::body(path().at(1.).unwrap());
    let pieces = read.contact(&w,24,64).unwrap();
    let (mut curves,mut stretches) = (0,0);
    for p in &pieces {
        match p {
            Piece::Curve {group,points,uv,..} => {
                curves += 1;
                let s = &tool.faces[read.groups[*group].faces[0]].surface;
                for (&q,&u) in points.iter().zip(uv) {
                    assert!(distance(s.point(u),q) <= 1e-6,"a curve's point off its group's surface");
                    let g = s.normal_velocity(u,&w).unwrap();
                    assert!(g.abs() <= 1e-6,"n · v {g:e} on a contact curve");
                }
            }
            Piece::Stretch {..} => stretches += 1,
        }
    }
    let state = read.held(&pieces,&w).unwrap();
    let mut ends = vec![0usize;state.roots.len()];
    for p in &state.pieces {
        let ties: Vec<Tie> = match p { Held::Curve {ends,..} => ends.map(Tie::Root).to_vec(),Held::Stretch {ends,..} => ends.to_vec() };
        for t in ties { if let Tie::Root(k) = t { ends[k] += 1 } }
    }
    assert!(curves > 60 && stretches > 60,"{curves} curves, {stretches} stretches");
    assert!(ends.iter().all(|&n| n == 2),"a root ending other than two pieces");
    // (each held point at its fraction of the way)
    for p in &state.pieces {
        let Held::Curve {group,ends,uv} = p else { continue };
        let s = &tool.faces[read.groups[*group].faces[0]].surface;
        let (a,b) = (read.chain_at(state.roots[ends[0]].chain,state.roots[ends[0]].x),read.chain_at(state.roots[ends[1]].chain,state.roots[ends[1]].x));
        for (i,&u) in uv.iter().enumerate() {
            assert!((fraction(s.point(u),a,b)-(i+1) as f64/(uv.len()+1) as f64).abs() <= 1e-12);
        }
    }
}

/// **The contact a period on is the contact carried one turn along the worm**: tracked over the
/// worm's turn (`Lives`), each piece away from the worm's ends lives the period and becomes the
/// piece a turn on along its group or chain, its roots two half-turn edges along — the next turn's, the motion having come back to
/// itself turned a thirtieth about the gear's axis (a stretch of an end's edge from tip to tip, its
/// own) — and every piece's life runs on through those
/// it becomes: alive at every station from one period behind to two ahead where it is the
/// middle's.
#[test]
fn a_smooth_tools_contact_comes_back_a_turn_along_after_a_period() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let lives = Lives::read(&read,&path(),1.,TAU,24).unwrap();
    let carried = lives.next.iter().filter(|x| x.is_some()).count();
    assert!(carried*2 >= lives.next.len(),"{carried} of {} pieces carried a period on",lives.next.len());
    let first = &lives.ahead.states[0];
    let mut middle = 0;
    for (p,q) in lives.next.iter().enumerate() {
        let Some(q) = *q else { continue };
        let kind = |p: usize| match &first.pieces[p] { Held::Curve {group,..} => (0,*group),Held::Stretch {chain,..} => (1,*chain) };
        assert_eq!(kind(p),kind(q),"a piece carried onto another kind");
        // (a stretch of an end's edge from tip to tip is its own, the end standing still on the worm;
        // any other's roots a turn along their chains, two of their half-turn edges)
        let ties = |p: usize| -> Vec<Tie> { match &first.pieces[p] { Held::Curve {ends,..} => ends.map(Tie::Root).to_vec(),Held::Stretch {ends,..} => ends.to_vec() } };
        let roots = |p: usize| -> Vec<f64> { ties(p).into_iter().filter_map(|t| match t { Tie::Root(k) => Some(first.roots[k].x),_ => None }).collect() };
        if roots(p).is_empty() { assert_eq!(p,q,"a stretch from tip to tip carried onto another"); continue }
        for (a,b) in roots(p).into_iter().zip(roots(q)) {
            let along = (a-b).abs();
            assert!((along-2.).abs() < 0.5,"piece {p}'s root carried {along} edges along its chain, to piece {q}'s");
        }
        if lives.before[p].is_some() && lives.next[q].is_some() {
            middle += 1;
            let n = STATIONS as i64;
            assert!((-n..=2*n).all(|m| lives.member(p,m).is_some()),"piece {p} lost within three periods");
        }
    }
    assert!(middle > 30,"{middle} pieces in the middle");
}

/// **The spiroid's face gear is hobbed whole, however its worm's faces are parted** (#1068, the
/// smooth road and its latent plug through `sweeps::cut_from`): the ring between radii 40 and 52
/// whose face is a cone falling 1.4 across it, cut by the worm turning 30 times as the gear turns
/// once, built and judged — its 30 tooth spaces, 365 faces — with the worm screwed from its section
/// at two turns a radian and more apart, each face of it parted every half turn from there, so its
/// pieces of contact, their walls and the crossings between them are fitted differently: the same
/// solid, its volume within 1e-10 of the other's, and within 1e-7 of cadrs's (19123.820876361762,
/// brep-bench's `swept/spiroid-face-gear-hobbed-by-its-worm`, which no third kernel has built).
/// The first was refused before a crossing's end was read along the way it runs
/// (`general::ended_at_corners`), its march 1.3e-5 short of its walls' shared corner.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 100 s: the spiroid hobbed whole twice")]
fn the_spiroids_face_gear_is_hobbed_whole_however_its_worms_faces_are_parted() {
    use cad_kernel::build::revolve;
    let quad = polygon(&[[40.,0.,-9.],[52.,0.,-9.],[52.,0.,-1.7],[40.,0.,-0.3]]);
    let ring = revolve(&quad,[0.;3],[0.,0.,1.],TAU).unwrap();
    let tol = cad_kernel::geom::tolerance(ring.size());
    let mut volumes = Vec::new();
    for (s0,s1) in [(-3.5,55.5),(-TAU/2.-FRAC_PI_2-1.,52.+TAU/2.+FRAC_PI_2+1.)] {
        let cut = cad_kernel::sweeps::cut_from(&ring,&thread_over(s0,s1),&path(),[0.,60.*std::f64::consts::PI],0.01,tol)
            .unwrap_or_else(|e| panic!("the worm screwed from {s0}: {e:?}"));
        assert_eq!(cut.faces.len(),365,"the worm screwed from {s0}");
        volumes.push(cad_kernel::props::volume(&cut));
    }
    assert!((volumes[0]-volumes[1]).abs() <= 1e-10*volumes[0],"{volumes:?}");
    assert!((volumes[0]/19123.820876361762-1.).abs() <= 1e-7,"{volumes:?}");
}
