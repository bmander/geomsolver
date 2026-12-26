//! **The contact's road over a smooth tool** (`brep::swept::smooth`): a tapered worm's thread — its
//! flanks screws of a line along a cone, its crest and root cones, each parted every half turn —
//! turned about its axis while the face gear it hobs turns under it, the spiroid's mesh.
use crate::swept_rings::polygon;
use cad_kernel::build::{kept,tapered};
use cad_kernel::swept::smooth::{fraction,Held,Lives,Piece,Smooth,Tie,STATIONS};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory,Twist};
use cad_kernel::util::space::distance;
use std::f64::consts::{FRAC_PI_2,TAU};

type V = [f64;3];

/// The spiroid's worm (`tapered::spiroid_worm`), screwed from the turn −3.5 to 55.5.
fn thread() -> Brep { crate::tapered::spiroid_worm(-3.5,55.5,true) }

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
                let s = &tool.faces()[read.groups[*group].faces[0]].surface;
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
        let s = &tool.faces()[read.groups[*group].faces[0]].surface;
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
    let (mut middle,mut whole) = (0,0);
    for (p,q) in lives.next.iter().enumerate() {
        let Some(q) = *q else { continue };
        let kind = |p: usize| match &first.pieces[p] { Held::Curve {group,..} => (0,*group),Held::Stretch {chain,..} => (1,*chain) };
        assert_eq!(kind(p),kind(q),"a piece carried onto another kind");
        // (a stretch of an end's edge from tip to tip is its own, the end standing still on the worm;
        // any other's roots a turn along their chains, two of their half-turn edges — a piece coming
        // from the worm's end, where its root stands on the end's own edge or it ends at the chain's
        // tip, comes that far short of a turn from that tip, two edges and the one the end cuts
        // short at the most, and no root of it is anywhere else)
        let ties = |p: usize| -> Vec<Tie> { match &first.pieces[p] { Held::Curve {ends,..} => ends.map(Tie::Root).to_vec(),Held::Stretch {ends,..} => ends.to_vec() } };
        let tip = |t: &Tie| matches!(t,Tie::Tip {..});
        if ties(p).iter().all(tip) { assert_eq!(p,q,"a stretch from tip to tip carried onto another"); continue }
        // (a piece carried onto one held from the other end, its ends in the other order)
        let mut to = ties(q);
        if lives.turned[p] { to.reverse() }
        // how far a root stands from the nearer end of its chain
        let short = |k: usize| { let r = &first.roots[k]; r.x.min(read.chains[r.chain].edges.len() as f64-r.x) };
        for (a,b) in ties(p).into_iter().zip(to) {
            match (a,b) {
                (Tie::Root(a),Tie::Root(b)) if first.roots[a].chain == first.roots[b].chain => {
                    let along = (first.roots[a].x-first.roots[b].x).abs();
                    assert!((along-2.).abs() < 0.5,"piece {p}'s root carried {along} edges along its chain, to piece {q}'s");
                    whole += 1;
                }
                (Tie::Root(k),Tie::Tip {..}) | (Tie::Tip {..},Tie::Root(k)) => {
                    assert!(short(k) < 3.,"piece {p}'s end at a tip carried onto piece {q}'s root {} edges from it",short(k));
                }
                (Tie::Root(a),Tie::Root(b)) => {
                    // (over a vertex of the worm onto its group's next edge: both beside it)
                    assert_eq!(first.roots[a].group,first.roots[b].group,"piece {p}'s root carried onto another group's");
                    assert!(short(a).min(short(b)) < 1. && short(a).max(short(b)) < 3.,"piece {p}'s root {} and piece {q}'s {} from their vertex",short(a),short(b));
                }
                (a,b) => assert_eq!(a,b,"piece {p}'s end at a tip carried onto another tip"),
            }
        }
        if lives.before[p].is_some() && lives.next[q].is_some() {
            middle += 1;
            let n = STATIONS as i64;
            assert!((-n..=2*n).all(|m| lives.member(p,m).is_some()),"piece {p} lost within three periods");
        }
    }
    assert!(middle > 30,"{middle} pieces in the middle");
    assert!(whole > 60,"{whole} ends carried a turn along their chains");
}

/// **A life runs on through a period's end in the order it was held, walked back where the period
/// carries it onto a piece held from the other end** (`Lives::turned`, `Lives::walked`): each end
/// of a piece a period on stands where the end it carries it onto does, that piece's ends swapped
/// where it is turned — a curve the reading held the other way, or a stretch of a chain whose two
/// roots passed through each other on the way, shrunk to a point and grown again the other way,
/// which a period's end once let go, the run it was in no longer followed (#1068's fuzz: the worm
/// of an eighth more taper, its stretches on the crest's edge refused).
#[test]
fn a_life_runs_on_through_a_periods_end_walked_back_where_it_comes_back_turned() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let lives = Lives::read(&read,&path(),1.,TAU,24).unwrap();
    let (first,last) = (&lives.ahead.states[0],lives.ahead.states.last().unwrap());
    let ends = |state: &cad_kernel::swept::smooth::State,p: usize| -> [V;2] {
        let ties: [Tie;2] = match &state.pieces[p] { Held::Curve {ends,..} => ends.map(Tie::Root),Held::Stretch {ends,..} => *ends };
        let chain = |t: Tie| match (t,&state.pieces[p]) { (Tie::Root(k),_) => state.roots[k].chain,(Tie::Tip {chain,..},_) => chain };
        ties.map(|t| read.chain_at(chain(t),read.tie_x(state,t)))
    };
    let mut stretches = 0;
    for (p,q) in lives.next.iter().enumerate() {
        let Some(q) = *q else { continue };
        let (mut a,b) = (ends(last,p),ends(first,q));
        if lives.turned[p] { a.swap(0,1) }
        assert!(distance(a[0],b[0]).max(distance(a[1],b[1])) <= 1e-6*tool.size(),"piece {p} carried onto {q} out of its order");
        assert_eq!(lives.walked(p,STATIONS as i64),lives.turned[p]);
        if let (true,Held::Stretch {ends:[Tie::Root(e0),Tie::Root(e1)],..}) = (lives.turned[p],&first.pieces[p]) {
            // (the stretch's roots in the other order along its chain a period on)
            stretches += 1;
            let along = |s: &cad_kernel::swept::smooth::State| s.roots[*e1].x-s.roots[*e0].x;
            assert!(along(first)*along(last) < 0.,"stretch {p} carried turned, its roots in their order");
        }
    }
    assert!(stretches >= 1,"no stretch whose roots passed through each other");
}

/// **A stretch of a chain is walked by its length** (`Smooth::arc`, `Smooth::at_arc`): the length
/// from the chain's start read back to its number, and a step of the length the same distance
/// along the chain either side of each vertex — where the speed of the edges' own fractions jumps
/// from one half turn of the worm's crest to the next, and a sheet walked by them would kink
/// across the roll as the vertex passes along the stretch (#1068's fuzz: a worm screwed from
/// another turn, its crest's stretch never fitted).
#[test]
fn a_stretch_is_walked_by_its_length_smooth_across_its_chains_vertices() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    for c in 0..read.chains.len() {
        let n = read.chains[c].edges.len();
        if n < 2 { continue }
        for k in 0..=8*n {
            let x = k as f64/8.;
            assert!((read.at_arc(c,read.arc(c,x))-x).abs() <= 1e-10,"chain {c} at {x}");
        }
        let h = 1e-3*read.lengths[c][n]/n as f64;
        for v in 1..n {
            let s = read.lengths[c][v];
            let step = |a: f64,b: f64| distance(read.chain_at(c,read.at_arc(c,a)),read.chain_at(c,read.at_arc(c,b)));
            let (before,after) = (step(s-h,s),step(s,s+h));
            assert!((before/h-1.).abs() <= 1e-6 && (after/h-1.).abs() <= 1e-6,"chain {c}'s vertex {v}: steps {before:e}, {after:e} of {h:e}");
        }
    }
}

/// **A root is sought no farther than half way to its group's neighbours on its chain**
/// (`Smooth::root_between`): one that ran off the chain or met another is lost rather than taken
/// for its neighbour, which a period's tracking once did, the neighbour then lost with it as two
/// roots met (#1068's fuzz: the worm of an eighth more taper, its crest's stretch lost at the
/// worm's end).
#[test]
fn a_root_is_sought_no_farther_than_half_way_to_its_neighbours() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let w = Twist::body(path().at(1.).unwrap());
    let mut checked = 0;
    for c in 0..read.chains.len() {
        let roots = read.roots(c,&w,64);
        for g in read.chains[c].groups {
            let xs: Vec<f64> = roots.iter().filter(|r| r.0 == g).map(|r| r.1.number()).collect();
            for k in 1..xs.len() {
                let (a,b) = (xs[k-1],xs[k]);
                if b-a > 0.9 { continue }
                let mid = 0.5*(a+b);
                // (from beyond the half way to `b`, sought within `a`'s half: none; unbounded, `b`)
                let from = mid+0.25*(b-a);
                assert_eq!(read.root_between(c,g,from,&w,[f64::NEG_INFINITY,mid]),None,"chain {c} group {g}: from {from}");
                let near = read.root_near(c,g,from,&w).unwrap();
                assert!((near-b).abs() <= 1e-9,"chain {c} group {g}: {near} for {b}");
                assert!((read.root_between(c,g,a+0.1*(b-a),&w,[f64::NEG_INFINITY,mid]).unwrap()-a).abs() <= 1e-9);
                checked += 1;
            }
        }
    }
    assert!(checked >= 4,"{checked} pairs of near roots");
}

/// **A sweep the smooth road read with its blank and refused is refused by what it read, not by
/// what its tool is** (`recipe::plan`'s arrangement declining, the node's own road then refusing
/// without a blank): the spiroid's worm on 8° of taper, cut from its ring through
/// `sweeps::cut_from`, never `Curved` or `Folded` — before, every refusal on the road read so,
/// at the tool's first curved face, whatever the road had read.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about a minute: two roads refusing a spiroid's worm")]
fn a_sweep_the_smooth_road_refused_is_refused_by_what_it_read() {
    use cad_kernel::build::revolve;
    let worm = worm_on(8.);
    let ring = revolve(&polygon(&[[40.,0.,-9.],[52.,0.,-9.],[52.,0.,-1.7],[40.,0.,-0.3]]),[0.;3],[0.,0.,1.],TAU).unwrap();
    let tol = cad_kernel::geom::tolerance(ring.size());
    match cad_kernel::sweeps::cut_from(&ring,&worm,&path(),[0.,60.*std::f64::consts::PI],0.01,tol) {
        Ok(cut) => assert!(cad_kernel::props::volume(&cut) < cad_kernel::props::volume(&ring)),
        Err(e) => assert!(!matches!(e,cad_kernel::swept::closed::Unbuilt::Curved {..} | cad_kernel::swept::closed::Unbuilt::Folded {..}),"{e:?}"),
    }
}

/// **A fold is followed to where it leaves its contact curve** (#1119, `Smooth::clipped`): the
/// spiroid's worm on half its taper, a flank's curve folded from its first end, its fold running
/// off its other as the roll comes to 3.4690675. At instants from a hundredth to a millionth of a
/// radian short of it the curve is clipped at its fold: the point on the contact, on the group's own
/// faces, `F″` nought there within a billionth of its terms, each no farther from that end than the
/// one before, and no held point past its fold (`F″` read as nought to a billionth of its terms, the
/// fold stood at that end from here to 1.3e-5 of a radian past it, #1104). The fold was sought
/// by the fraction of the way between the curve's ends, met twice beside an end, and lost from a
/// fraction of 0.994 on ("the fold of a contact curve not followed").
#[test]
fn a_fold_is_followed_to_where_it_leaves_its_curve() {
    use cad_kernel::swept::smooth::{foot,Folding,Followed};
    use cad_kernel::util::space::norm;
    let tool = worm_on(2.5);
    let read = Smooth::read(&tool,TOL).unwrap();
    let path = path();
    let leaves = 3.4690675462;
    let twist = |s: f64| Twist::body(path.at(s).unwrap());
    // (the twist's rate by a sixth-order difference: to the rounding, where `F″` is read near nought)
    let rate = |s: f64| {
        let h = 1e-2;
        let near: Vec<(f64,Twist)> = [(1.,0.75),(2.,-0.15),(3.,1./60.)].iter()
            .flat_map(|&(k,c)| [(c/h,twist(s+k*h)),(-c/h,twist(s-k*h))]).collect();
        let sum = |of: &dyn Fn(&Twist) -> V| -> V { std::array::from_fn(|i| near.iter().map(|(c,t)| c*of(t)[i]).sum()) };
        Twist {omega:sum(&|t| t.omega),v0:sum(&|t| t.v0)}
    };
    let from = leaves-1e-2;
    let state = read.held(&read.contact(&twist(from),24,64).unwrap(),&twist(from)).unwrap();
    // (the curves the thread's other turns fold, their folds leaving at instants of their own, beside)
    let shorts = [1e-2,3e-3,1e-3,1e-4,3e-5,2e-5,1e-6];
    let mut left: Vec<Vec<f64>> = vec![Vec::new();state.pieces.len()];
    for short in shorts {
        let (w,dw) = (twist(leaves-short),rate(leaves-short));
        for q in 0..state.pieces.len() {
            if !matches!(state.pieces[q],Held::Curve {..}) { continue }
            let Ok(f) = read.followed(&state,q,&w) else { continue };
            let Followed::Curve {group,ends:whole,..} = f.clone() else { unreachable!() };
            let Folding::Folded(end) = read.folding(&f,&w,&dw).unwrap() else { continue };
            let clipped = read.clipped(f,end,&w,&dw).unwrap_or_else(|e| panic!("piece {q}, {short:e} short: {e:?}"));
            let Followed::Curve {ends,uv,..} = clipped else { unreachable!() };
            let s = &tool.faces()[read.groups[group].faces[0]].surface;
            let (u,off) = foot(s,ends[end],uv[if end == 0 { 0 } else { uv.len()-1 }]);
            let x = s.point(u);
            let terms = norm(w.omega)*norm(w.velocity(x))+norm(w.omega).powi(2)*norm(x)+norm(dw.omega)*norm(x)+norm(dw.v0);
            assert!(off <= 1e-10 && s.normal_velocity(u,&w).unwrap().abs() <= 1e-9*norm(w.velocity(x)),"piece {q}, {short:e} short: off the contact");
            let nought = 1e-9*terms;
            let f = read.second_rate(group,u,&w,&dw).unwrap();
            assert!(f.abs() <= nought,"piece {q}, {short:e} short: F″ {f:e} at its fold, of terms {terms:e}");
            assert!(read.on_group(group,x) && distance(ends[1-end],whole[1-end]) == 0.);
            assert!(uv.iter().all(|&u| read.second_rate(group,u,&w,&dw).unwrap() >= -nought),"piece {q}, {short:e} short: a held point past its fold");
            left[q].push(distance(ends[0],ends[1])/distance(whole[0],whole[1]));
        }
    }
    let leaving: Vec<&Vec<f64>> = left.iter().filter(|x| x.last().is_some_and(|&x| x < 1e-5)).collect();
    let [leaving] = leaving[..] else { panic!("{left:?}") };
    assert!(leaving.len() == shorts.len() && leaving[0] > 1e-4 && leaving.windows(2).all(|x| x[1] <= x[0]),"{leaving:?}");
}

/// **A root goes over the tool's vertex onto its group's next edge** (`Smooth::advance`, #1104): over
/// a period of the spiroid's worm's turn a flank's contact, one curve on the flank, comes with its
/// end along the crest's edge to the worm's end face and goes on along the edge that face cuts the
/// flank by. At every step a held root is on another chain than the one before it is the same
/// group's, at the same corner of the tool — as near it as a root moves in a step — and `n · v` is
/// nought at it; the curve it ends goes on, and no stretch of the chain it left still ends at it.
/// A root run off its chain's end was lost before, its curve and its stretch with it.
#[test]
fn a_root_goes_over_a_vertex_of_the_tool_onto_its_groups_next_edge() {
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let lives = Lives::read(&read,&path(),1.,TAU,24).unwrap();
    let mut passed = 0;
    for period in [&lives.ahead,&lives.behind] {
        for j in 1..period.states.len() {
            let (a,b) = (&period.states[j-1],&period.states[j]);
            let w = Twist::body(path().at(period.at[j]).unwrap());
            for (k,(r,q)) in a.roots.iter().zip(&b.roots).enumerate() {
                if r.chain == q.chain { continue }
                assert_eq!(r.group,q.group,"a root handed to another group");
                assert!(read.chains[q.chain].groups.contains(&q.group));
                let end = |x: f64,c: usize| x.min(read.chains[c].edges.len() as f64-x);
                assert!(end(r.x,r.chain) <= 0.5 && end(q.x,q.chain) <= 0.5,"root {k} from {r:?} to {q:?}");
                assert!(distance(read.chain_at(r.chain,r.x),read.chain_at(q.chain,q.x)) <= 0.1*tool.size(),"root {k} from {r:?} to {q:?}");
                let (g,v) = (read.chain_g(q.chain,q.group,q.x,&w).unwrap(),w.velocity(read.chain_at(q.chain,q.x)));
                assert!(g.abs() <= 1e-9*cad_kernel::util::space::norm(v),"root {k}: n · v {g:e}");
                for (p,piece) in b.pieces.iter().enumerate().filter(|x| b.alive[x.0]) {
                    let Held::Stretch {chain,ends} = piece else { continue };
                    assert!(*chain == q.chain || !ends.contains(&Tie::Root(k)),"stretch {p} of chain {chain} ended at a root of chain {}",q.chain);
                }
                if b.pieces.iter().zip(&b.alive).any(|(x,&on)| on && matches!(x,Held::Curve {ends,..} if ends.contains(&k))) { passed += 1 }
            }
        }
    }
    assert!(passed >= 4,"{passed} curves carried over a vertex");
}

/// **A piece is followed through the very instant its root stands on a vertex of the tool**
/// (`Smooth::passed`, #1104): each step of the period a root goes over a vertex in is halved to the
/// roll's rounding on the chain the root is read on, and the piece it ends read at every instant
/// halved to, the last with the root on the vertex to the rounding, where `n · v` changes sign on
/// neither chain. A band of a run's walls ends at that instant, and the root was lost there (the
/// ring from radius 38: "a root of the contact lost between two stations").
#[test]
fn a_piece_is_followed_through_the_instant_its_root_is_on_a_vertex() {
    use cad_kernel::swept::smooth::Followed;
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let path = path();
    let lives = Lives::read(&read,&path,1.,TAU,24).unwrap();
    let mut passed = 0;
    for period in [&lives.ahead,&lives.behind] {
        for j in 1..period.states.len() {
            let (a,b) = (&period.states[j-1],&period.states[j]);
            for (q,piece) in a.pieces.iter().enumerate().filter(|x| a.alive[x.0] && b.alive[x.0]) {
                let Held::Curve {ends,..} = piece else { continue };
                for (e,&k) in ends.iter().enumerate() {
                    if a.roots[k].chain == b.roots[k].chain { continue }
                    // (followed from the nearer station, as a wall's rows are)
                    let near = |s: f64| if (s-period.at[j-1]).abs() <= (period.at[j]-s).abs() { a } else { b };
                    let chain = |s: f64| match read.followed(near(s),q,&Twist::body(path.at(s).unwrap())) {
                        Ok(Followed::Curve {on,..}) => on[e].0,
                        other => panic!("piece {q} at {s}, its root {k} between {:?} and {:?}: {other:?}",a.roots[k],b.roots[k]),
                    };
                    let (mut x,mut y) = (period.at[j-1],period.at[j]);
                    let from = chain(x);
                    assert_ne!(from,chain(y));
                    loop {
                        let m = 0.5*(x+y);
                        if m == x || m == y { break }
                        if chain(m) == from { x = m } else { y = m }
                    }
                    passed += 1;
                }
            }
        }
    }
    assert!(passed >= 4,"{passed} roots over a vertex");
}

/// **A contact curve is followed at any instant between two stations** (`Smooth::threaded`, #1104):
/// on the worm offset 29 mm, each curve alive at the stations either side of an instant read there
/// from the nearer, an eighth, a quarter, near two fifths and half of the way along, its points
/// evenly along it. One point of seven was lost at some of them, its search from where it stood
/// creeping until its steps ran out, and the cut refused by the first sheet read at one.
#[test]
fn a_contact_curve_is_followed_at_any_instant_between_two_stations() {
    use cad_kernel::swept::smooth::Followed;
    let case = Spiroid {taper:5.,alpha:20.,off:29.,h:6.,ring:[40.,52.],phase:0.,teeth:30.};
    let ([_,worm],path) = (case.solids(),case.path());
    let read = Smooth::read(&worm,TOL).unwrap();
    let lives = Lives::read(&read,&path,1.,TAU,24).unwrap();
    let mut lost = Vec::new();
    let mut followed = 0;
    for period in [&lives.ahead,&lives.behind] {
        for j in 1..period.states.len() {
            let (a,b) = (&period.states[j-1],&period.states[j]);
            for f in [0.125,0.145898033750315,0.25,0.381966011250105,0.5,0.618033988749895,0.75,0.875] {
                let s = period.at[j-1]+f*(period.at[j]-period.at[j-1]);
                let w = Twist::body(path.at(s).unwrap());
                let near = if f <= 0.5 { a } else { b };
                for (q,piece) in near.pieces.iter().enumerate().filter(|x| a.alive[x.0] && b.alive[x.0]) {
                    let Held::Curve {..} = piece else { continue };
                    match read.followed(near,q,&w) {
                        Ok(Followed::Curve {..}) => followed += 1,
                        other => lost.push(format!("piece {q} at {s}: {other:?}")),
                    }
                }
            }
        }
    }
    assert!(lost.is_empty(),"{} lost, {followed} followed: {:#?}",lost.len(),&lost[..lost.len().min(6)]);
}

/// **A piece with any point within the reach is read as reaching it** (`Smooth::reaching`, #1104):
/// at every other station of a period, each piece read against the ring between radii 42 and 50 at
/// a thousand points of it, one of them within: the piece is near the ring. A stretch was read at
/// nine points, two and a half millimetres apart and more, and a corner of one within the ring
/// between two of them ended its run's walls there, open within the blank.
#[test]
fn a_piece_with_any_point_within_the_reach_is_read_as_reaching_it() {
    use cad_kernel::swept::trim::Reach;
    let tool = thread();
    let read = Smooth::read(&tool,TOL).unwrap();
    let path = path();
    let lives = Lives::read(&read,&path,1.,TAU,24).unwrap();
    // (the ring thinned to slices, so a piece stands within one by a corner of it as often)
    let slices: Vec<Reach> = (0..16).map(|i| Reach::Turned {o:[0.;3],z:[0.,0.,1.],inner:42.+0.5*i as f64,r:42.5+0.5*i as f64,span:[-9.,-0.3],lean:[0.;2]}).collect();
    let mut within = 0;
    for j in (0..STATIONS).step_by(2) {
        let (state,pose) = (&lives.ahead.states[j],path.pose(lives.ahead.at[j]).unwrap());
        for q in (0..state.pieces.len()).filter(|&q| state.alive[q]) {
            let points: Vec<(f64,f64)> = read.piece_points(state,q,1000).iter().map(|&x| pose.point(x)).map(|x| (x[2],x[0].hypot(x[1]))).collect();
            for reach in &slices {
                if !points.iter().any(|&(z,r)| reach.holds(z,r) == Some(true)) { continue }
                within += 1;
                assert!(read.reaching(state,q,&pose,reach).is_some(),"piece {q} at station {j}, a point of it within the ring, read as not near it");
            }
        }
    }
    assert!(within > 200,"{within} readings of pieces within");
}

/// The spiroid's worm (`tapered::spiroid_worm`, its section turned a radian past half a turn before
/// its end) on a taper of `degrees`, cut off at x = 0 and 52.
fn worm_on(degrees: f64) -> Brep {
    let taper = degrees.to_radians();
    let (s0,s1) = (-TAU/2.-FRAC_PI_2-1.,52.+TAU/2.+FRAC_PI_2+1.);
    let t20 = 20f64.to_radians().tan();
    let corner = |r0: f64,x: f64| { let (x,r) = (x+s0,r0+(x+s0)*taper.tan()); [x,30.+r*f64::cos(s0),6.+r*f64::sin(s0)] };
    let (xa,xb) = (FRAC_PI_2+2.5*t20,FRAC_PI_2-2.5*t20);
    let section = polygon(&[corner(3.5,-xa),corner(8.5,-xb),corner(8.5,xb),corner(3.5,xa)]);
    let worm = tapered(&section,[0.,30.,6.],[1.,0.,0.],s1-s0,s1-s0,taper).unwrap();
    kept(&kept(&worm,[0.,0.,0.],[1.,0.,0.],0.).unwrap(),[52.,0.,0.],[-1.,0.,0.],0.).unwrap()
}

/// **The spiroid's face gear is hobbed whole, however its worm's faces are parted** (#1068, the
/// smooth road and its latent plug through `sweeps::cut_from`): the ring between radii 40 and 52
/// whose face is a cone falling 1.4 across it, cut by the worm turning 30 times as the gear turns
/// once, built and judged — its 30 tooth spaces, 185 faces — with the worm screwed from its section
/// at four turns, a radian and more apart, each face of it parted every half turn from there, so
/// its pieces of contact, their walls and the crossings between them are fitted differently: the
/// same solid, each volume within 1e-10 of the first's, and within 1e-7 of cadrs's
/// (19123.820876361762, brep-bench's `swept/spiroid-face-gear-hobbed-by-its-worm`, which no third
/// kernel has built). The first was refused before a crossing's end was read along the way it runs
/// (`general::ended_at_corners`), its march 1.3e-5 short of its walls' shared corner; the third
/// before a stretch of the crest's edge was walked by its length (`Smooth::arc`), the vertex
/// between two half turns of the edge passing along it across the roll; the fourth before a wall's
/// two sides leaving its corner along one another were one vertex at two places of its outline
/// (`boolean::nodes_apart`, #1104), 9.5e-5 apart in its parameters.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 160 s: the spiroid hobbed whole four times")]
fn the_spiroids_face_gear_is_hobbed_whole_however_its_worms_faces_are_parted() {
    use cad_kernel::build::revolve;
    let quad = polygon(&[[40.,0.,-9.],[52.,0.,-9.],[52.,0.,-1.7],[40.,0.,-0.3]]);
    let ring = revolve(&quad,[0.;3],[0.,0.,1.],TAU).unwrap();
    let tol = cad_kernel::geom::tolerance(ring.size());
    let mut volumes = Vec::new();
    for (s0,s1) in [(-3.5,55.5),(-TAU/2.-FRAC_PI_2-1.,52.+TAU/2.+FRAC_PI_2+1.),(-TAU/2.-FRAC_PI_2-2.9,52.+TAU/2.+FRAC_PI_2+1.),
        (-TAU/2.-FRAC_PI_2-5.4,52.+TAU/2.+FRAC_PI_2+1.)] {
        let cut = cad_kernel::sweeps::cut_from(&ring,&crate::tapered::spiroid_worm(s0,s1,true),&path(),[0.,60.*std::f64::consts::PI],0.01,tol)
            .unwrap_or_else(|e| panic!("the worm screwed from {s0}: {e:?}"));
        assert_eq!(cut.faces().len(),185,"the worm screwed from {s0}");
        volumes.push(cad_kernel::props::volume(&cut));
    }
    assert!(volumes.iter().all(|v| (v-volumes[0]).abs() <= 1e-10*volumes[0]),"{volumes:?}");
    assert!((volumes[0]/19123.820876361762-1.).abs() <= 1e-7,"{volumes:?}");
}

/// A spiroid's face gear by its numbers (#1104's fuzz): the worm's taper and pressure angle in
/// degrees and its height, the offset of the axes, the ring's radii, the turn its thread
/// starts at, and how many turns of the worm the ring takes.
#[derive(Clone,Copy,Debug)]
struct Spiroid { taper: f64,alpha: f64,off: f64,h: f64,ring: [f64;2],phase: f64,teeth: f64 }

impl Spiroid {
    /// The ring's top at radius `rho`.
    fn top(&self,rho: f64) -> f64 { -0.3-1.4*(rho-self.ring[0])/(self.ring[1]-self.ring[0]) }

    /// The ring and the worm, screwed past both its ends and cut off at them.
    fn solids(&self) -> [Brep;2] {
        let (tt,ta) = (self.taper.to_radians().tan(),self.alpha.to_radians().tan());
        let (s0,s1) = (-TAU/2.-FRAC_PI_2-1.-self.phase,52.+TAU/2.+FRAC_PI_2+1.);
        let at = [0.,self.off,self.h];
        let corner = |u: f64,side: f64| {
            let x = s0+side*(FRAC_PI_2-u*ta);
            let r = 6.+x*tt+u;
            [x,self.off+r*f64::cos(s0),self.h+r*f64::sin(s0)]
        };
        let section = polygon(&[corner(-2.5,-1.),corner(2.5,-1.),corner(2.5,1.),corner(-2.5,1.)]);
        let worm = tapered(&section,at,[1.,0.,0.],s1-s0,s1-s0,self.taper.to_radians()).unwrap();
        let worm = kept(&kept(&worm,[0.;3],[1.,0.,0.],0.).unwrap(),[52.,0.,0.],[-1.,0.,0.],0.).unwrap();
        let [ri,ro] = self.ring;
        let ring = polygon(&[[ri,0.,-9.],[ro,0.,-9.],[ro,0.,self.top(ro)],[ri,0.,self.top(ri)]]);
        [cad_kernel::build::revolve(&ring,[0.;3],[0.,0.,1.],TAU).unwrap(),worm]
    }

    /// The worm turning `teeth` times as the ring turns once.
    fn path(&self) -> Trajectory {
        let worm = Trajectory::Twist(Screw {origin:[0.,self.off,self.h],axis:[1.,0.,0.],ratio:1.,advance:0.});
        let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./self.teeth,advance:0.});
        Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
    }

    /// **The definition**: whether some turn of the worm holds the ring's point `q` in its thread —
    /// between the worm's ends, within 2.5 of the pitch cone, and within the rack's trapezoid of the
    /// thread's middle. The turn is stepped by the worst of the three's violation over a bound on
    /// its rate, so no turn that holds it is stepped over.
    fn removes(&self,q: V) -> bool {
        const CAP: f64 = 0.5;
        let (tt,ta) = (self.taper.to_radians().tan(),self.alpha.to_radians().tan());
        let (rho,a) = (q[0].hypot(q[1]),q[1].atan2(q[0]));
        let v = rho/self.teeth;
        let band = v*(1.+tt);
        let mut t = 0.;
        while t <= self.teeth*TAU {
            let (sin,cos) = (a+t/self.teeth).sin_cos();
            let (x,dy,dz) = (rho*cos,rho*sin-self.off,q[2]-self.h);
            let r = dy.hypot(dz);
            let u = r-(6.+x*tt);
            let (mut e,mut rate) = (-x,v);
            for (f,k) in [(x-52.,v),(u-2.5,band),(-2.5-u,band)] { if f > e { (e,rate) = (f,k) } }
            if e <= 0. {
                let mut xi = (x-dz.atan2(dy)+t).rem_euclid(TAU);
                if xi >= TAU/2. { xi -= TAU }
                e = xi.abs()-(FRAC_PI_2-u*ta);
                if e <= 0. { return true }
                rate = 1.+v+v/(r-v*CAP).max(1e-3)+ta*band;
            }
            t += (e/rate).min(CAP).max(1e-12);
        }
        false
    }
}

/// **Spiroids off the nominal's numbers are hobbed as they are defined** (#1104), each refused
/// before: a taper of 2.5°, a wall begun 1.3e-5 of a radian off the instant its fold leaves, its
/// face's loop open there; one of 6.5°, a contact root over the worm's end
/// within the reach, its piece lost there; the ring between radii 42 and 50 and a worm of its own
/// taper, angle, offset, height and turn, their walls ended within the ring at a corner of a stretch
/// the points read of it missed; and 27 teeth and an offset of 32, their teeth cut to points within
/// the ring where one space runs into the next, no space's walls a shell of their own
/// (`generated::Across`). Each a sound solid, its volume the build's own to 1e-8 and, read by
/// the definition at 4000 points spread through the ring, no point of them on the other side of it
/// from the definition but within a thousandth of the boundary.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, minutes: six spiroids hobbed whole")]
fn spiroids_off_the_nominal_are_hobbed_as_they_are_defined() {
    hobbed_as_defined(&[
        (Spiroid {taper:2.5,..NOMINAL},22891.1766872731),
        (Spiroid {taper:6.5,..NOMINAL},16427.5300124808),
        (Spiroid {ring:[42.,50.],..NOMINAL},12771.6070615062),
        (Spiroid {teeth:27.,..NOMINAL},17278.0543205161),
        (Spiroid {off:32.,..NOMINAL},18312.4719959750),
        (Spiroid {taper:4.387,alpha:20.133,off:31.968,h:6.785,phase:2.311,..NOMINAL},21665.8249743665),
    ])
}

/// **Spiroids whose contact touches the worm's crest edge are hobbed as they are defined** (#1104,
/// `smooth::tangency`): once a turn a contact curve of the flank touches the edge from the flank's
/// side, parted there in two and the stretch along the edge with it, each refused before ("a piece
/// of the contact within the blank's reach is not followed over its life") — 33 teeth, and two
/// worms of their own numbers; and a fourth with no such touch within its ring, a contact closed on
/// itself there, carried round no path and in no window of one.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, minutes: four spiroids hobbed whole")]
fn spiroids_whose_contact_touches_an_edge_are_hobbed_as_they_are_defined() {
    hobbed_as_defined(&[
        (Spiroid {teeth:33.,..NOMINAL},20057.2350251365),
        (Spiroid {taper:5.768,alpha:21.019,off:29.897,h:5.861,phase:0.51,teeth:33.,..NOMINAL},18319.6638360659),
        (Spiroid {taper:6.158,alpha:22.105,off:31.271,h:5.872,phase:1.573,teeth:27.,..NOMINAL},14262.0427624119),
        (Spiroid {taper:4.814,alpha:16.674,off:30.641,h:6.21,phase:3.494,teeth:36.,..NOMINAL},19961.5911141928),
    ])
}

/// **A contact curve touching an edge of its faces is one event** (#1104, `Smooth::events`): on the
/// spiroid of 33 teeth one is met in a period, two curves of a flank and two stretches of its edge
/// on one side of it and a curve and a stretch on the other. The two walls touch along the two
/// roots' curve (`Smooth::touch`): from the first root at the instant handed over, back to the one
/// place both are born at and out to the second, every point read on it a root of the flank's `g`,
/// and the flank in contact between them.
#[test]
fn a_contact_curve_touching_an_edge_is_an_event_with_its_walls_touch() {
    let case = Spiroid {teeth:33.,..NOMINAL};
    let ([_,worm],path) = (case.solids(),case.path());
    let mut read = Smooth::read(&worm,TOL).unwrap();
    read.over = true;
    let lives = Lives::read(&read,&path,1.,TAU,24).unwrap();
    let events = read.events(&lives,&path).unwrap();
    assert_eq!(events.len(),1,"the contact curves found touching an edge");
    for e in &events {
        let at = |m: i64| lives.s0+lives.t*m as f64/STATIONS as f64;
        let ([r1,r2],far) = (e.roots(&lives).unwrap(),at(e.handed[0]));
        let none = at(e.handed[0]+if e.ends_split { 2 } else { -2 });
        let (curve,places) = read.touch(&path,(e.chain,e.group),[r1,r2],[none,far],TOL).unwrap();
        let g = |s: f64,x: f64| read.chain_g(e.chain,e.group,x,&Twist::body(path.at(s).unwrap())).unwrap();
        let most = (r2-r1)*0.5;
        let between = g(far,r1+most);
        for (i,&(s,x)) in places.iter().enumerate() {
            assert!(g(s,x).abs() <= 1e-6*between.abs(),"point {i} of the touch no root: {:e} of {between:e}",g(s,x));
            let there = path.pose(s).unwrap().point(read.chain_at(e.chain,x));
            let psi = 2.*i as f64/(places.len()-1) as f64-1.;
            let cad_kernel::geom::Curve::BSpline(b) = &curve else { panic!("the touch no spline") };
            assert!(distance(b.point(psi),there) <= TOL,"point {i} of the touch {:e} off its curve",distance(b.point(psi),there));
        }
        let gaps: Vec<f64> = (0..=places.len()/2).map(|i| places[places.len()-1-i].1-places[i].1).collect();
        assert!(gaps.windows(2).all(|w| w[1] < w[0]) && gaps[gaps.len()-1] == 0.,"the two roots do not come together: {gaps:?}");
        assert!((0..places.len()/2).all(|i| { let (s,x) = places[i]; let y = places[places.len()-1-i].1; g(s,0.5*(x+y))*between > 0. }),"the flank not in contact between the roots");
    }
}

/// The spiroid of `path` and `thread`, by its numbers.
const NOMINAL: Spiroid = Spiroid {taper:5.,alpha:20.,off:30.,h:6.,ring:[40.,52.],phase:0.,teeth:30.};

/// Each spiroid hobbed whole: a sound solid of the volume beside it, and as `Spiroid::removes`
/// defines it at 4000 points.
fn hobbed_as_defined(cases: &[(Spiroid,f64)]) {
    for &(case,volume) in cases {
        let [ring,worm] = case.solids();
        let tol = cad_kernel::geom::tolerance(ring.size());
        let cut = cad_kernel::sweeps::cut_from(&ring,&worm,&case.path(),[0.,case.teeth*TAU],0.01,tol).unwrap_or_else(|e| panic!("{case:?}: {e:?}"));
        cut.check(tol).unwrap_or_else(|e| panic!("{case:?}: {e}"));
        // no wall of two bands joined carries a span of no length, their knots a rounding apart
        for f in cut.faces() {
            let cad_kernel::geom::Surface::BSpline(_,n) = &f.surface else { continue };
            for k in [&n.uknots,&n.vknots] {
                assert!(k.windows(2).all(|w| w[0] == w[1] || w[1]-w[0] > 1e-12),"{case:?}: {} has knots a rounding apart",f.name);
            }
        }
        let built = cad_kernel::props::volume(&cut);
        assert!((built/volume-1.).abs() <= 1e-8,"{case:?}: {built}");
        let located = cad_kernel::query::Located::new(&cut,tol);
        let kept = |q: V| q[2] <= case.top(q[0].hypot(q[1])) && !case.removes(q);
        // (the points a lattice's of three irrational steps)
        let [ri,ro] = case.ring;
        for i in 1..=4000 {
            let f = |step: f64| (i as f64*step).fract();
            let (rho,a) = ((ri*ri+f(0.8191725133961645)*(ro*ro-ri*ri)).sqrt(),TAU*f(0.6710436067037893));
            let q = [rho*a.cos(),rho*a.sin(),-9.+8.7*f(0.5497004779019703)];
            let is = kept(q);
            if (located.solid_place(q) == cad_kernel::query::Place::In) == is { continue }
            let beside = (0..3).any(|k| [-1e-3,1e-3].iter().any(|&d| { let mut x = q; x[k] += d; kept(x) != is }));
            assert!(beside,"{case:?}: {q:?} {} by the definition",if is { "kept" } else { "removed" });
        }
    }
}
