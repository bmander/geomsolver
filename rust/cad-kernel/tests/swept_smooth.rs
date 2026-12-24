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
        // (a piece carried onto one held from the other end, its roots in the other order)
        let mut to = roots(q);
        if lives.turned[p] { to.reverse() }
        for (a,b) in roots(p).into_iter().zip(to) {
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
/// without a blank): the spiroid's worm on an eighth more taper, cut from its ring through
/// `sweeps::cut_from`, never `Curved` or `Folded` — before, every refusal on the road read so,
/// at the tool's first curved face, whatever the road had read.
#[test]
fn a_sweep_the_smooth_road_refused_is_refused_by_what_it_read() {
    use cad_kernel::build::revolve;
    let worm = worm_on(6.5);
    let ring = revolve(&polygon(&[[40.,0.,-9.],[52.,0.,-9.],[52.,0.,-1.7],[40.,0.,-0.3]]),[0.;3],[0.,0.,1.],TAU).unwrap();
    let tol = cad_kernel::geom::tolerance(ring.size());
    match cad_kernel::sweeps::cut_from(&ring,&worm,&path(),[0.,60.*std::f64::consts::PI],0.01,tol) {
        Ok(cut) => assert!(cad_kernel::props::volume(&cut) < cad_kernel::props::volume(&ring)),
        Err(e) => assert!(!matches!(e,cad_kernel::swept::closed::Unbuilt::Curved {..} | cad_kernel::swept::closed::Unbuilt::Folded {..}),"{e:?}"),
    }
}

/// **A fold is followed to where it leaves its contact curve** (#1119, `Smooth::clipped`): the
/// spiroid's worm on half its taper, a flank's curve folded from its first end, its fold running
/// off its other as the roll comes to 3.46908. At instants from a hundredth to a millionth of a
/// radian short of it the curve is clipped at its fold: the point on the contact, on the group's own
/// faces, `F″` nought there within a billionth of its terms (what the road reads as nought: from
/// some 1.2e-5 short the root has left and the curve stands shrunk to the end it left at), each no
/// farther from that end than the one before, and no held point past its fold. The fold was sought
/// by the fraction of the way between the curve's ends, met twice beside an end, and lost from a
/// fraction of 0.994 on ("the fold of a contact curve not followed").
#[test]
fn a_fold_is_followed_to_where_it_leaves_its_curve() {
    use cad_kernel::swept::smooth::{foot,Folding,Followed};
    use cad_kernel::util::space::norm;
    let tool = worm_on(2.5);
    let read = Smooth::read(&tool,TOL).unwrap();
    let path = path();
    let leaves = 3.4690802743367;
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
