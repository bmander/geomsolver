//! **A ball rolled on a face family's wall** (`fit::on_nets`): a wall over a line or a whole
//! spline has no offset of its own read, but it is its own net exactly (`family::own_net`), so a
//! ball rolls on it as on that sheet, and the solid it rounds is put on the same nets, so the
//! round's sides and the solid's walls are one surface.
//!
//! Held to the same boat built the other way, as brep-bench's Benchy builds its hull: its two sides
//! and its transom B-spline sheets over the very nets, capped by planes and sewn.  The two solids
//! are one, and rounded at the stem and a corner of the transom they stay one.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{face,sheet,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::geom::tolerance;
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::distance;
use std::sync::Arc;

type V = [f64;3];

/// The waterlines' heights, half-breadths at the transom, and lengths: `(z, a, b)`.
const AT: [(f64,f64,f64);4] = [(0.,5.,20.),(7.,8.,24.),(14.,7.,28.),(20.,6.,30.)];

/// A cubic's clamped knots over `[0, 1]`.
const CUBIC: [f64;8] = [0.,0.,0.,0.,1.,1.,1.,1.];

/// The side `y` (port 1, starboard −1) of waterline `i`'s control points, from the transom's
/// corner to the stem.
fn poles(i: usize,y: f64) -> [V;4] {
    let (z,a,b) = AT[i];
    [[0.,y*a,z],[b/3.,y*a,z],[2.*b/3.,y*a,z],[b,0.,z]]
}

/// The side `y`'s rails: each control point up through the waterlines, a cubic.
fn rails(y: f64) -> Vec<BSpline> {
    (0..4).map(|j| BSpline::new(3,CUBIC.to_vec(),(0..4).map(|i| poles(i,y)[j]).collect()).unwrap()).collect()
}

/// The side `y`'s wall, its edge walked from the transom to the stem, or back: at each node its
/// rails' points there, then the span of the edge's parameter.
fn side(y: f64,back: bool) -> Arc<Sheet> {
    let at = vec![NODES.map(|t| (t+1.)/2.)];
    let nodes = at[0].iter().map(|&s| {
        let mut n: Vec<f64> = rails(y).iter().flat_map(|r| r.point(s)).collect();
        n.extend(if back { [1.,0.] } else { [0.,1.] });
        n
    }).collect();
    let run = Run::Spline {degree:3,knots:CUBIC.to_vec(),weights:None};
    Arc::new(Sheet::new(run,Arc::new(Stations::new(vec![[0.,1.]],at).unwrap()),nodes,false).unwrap())
}

/// The transom's wall, the line from the starboard corner to the port one.
fn transom() -> Arc<Sheet> {
    let at = vec![NODES.map(|t| (t+1.)/2.)];
    let nodes = at[0].iter().map(|&s| [rails(-1.)[0].point(s),rails(1.)[0].point(s)].concat()).collect();
    Arc::new(Sheet::new(Run::Line,Arc::new(Stations::new(vec![[0.,1.]],at).unwrap()),nodes,false).unwrap())
}

/// The boat as a face family: the port side to the stem, the starboard side back, the transom.
fn family() -> Brep {
    let wall = |sheet: Arc<Sheet>,name: &str| Wall {sheet,name:name.into()};
    cad_kernel::family(&[vec![wall(side(1.,false),"port"),wall(side(-1.,true),"starboard"),wall(transom(),"transom")]],0.,None)
        .unwrap()
}

/// The boat as brep-bench builds Benchy's hull: each side the sheet over its net, the transom the
/// sheet between the sides' first rows, capped by the planes of the first and last waterlines, and
/// each face named on its own (a round refuses to turn between pieces of one face).
fn sewn() -> Brep {
    let net = |y: f64| (0..4).map(|j| (0..4).map(|i| poles(i,y)[j]).collect()).collect::<Vec<Vec<V>>>();
    let (port,starboard) = (net(1.),net(-1.));
    let mut faces = vec![sheet(Net::of(3,3,CUBIC.to_vec(),CUBIC.to_vec(),port.clone(),None)).unwrap(),
                         sheet(Net::of(3,3,CUBIC.to_vec(),CUBIC.to_vec(),starboard.clone(),None)).unwrap(),
                         sheet(Net::of(1,3,vec![0.,0.,1.,1.],CUBIC.to_vec(),vec![starboard[0].clone(),port[0].clone()],None)).unwrap()];
    for i in [0,3] {
        let rim = |y: f64| ProfileEdge::Spline(Arc::new(BSpline::new(3,CUBIC.to_vec(),poles(i,y).to_vec()).unwrap()));
        let stern = ProfileEdge::Line {a:poles(i,1.)[0],b:poles(i,-1.)[0]};
        faces.push(face(&Profile {origin:[0.,0.,AT[i].0],normal:[0.,0.,1.],loops:vec![vec![rim(1.),stern,rim(-1.)]],names:Vec::new()})
            .unwrap());
    }
    let mut b = cad_kernel::sewn(&faces,tolerance(60.)).unwrap();
    b.rename_faces(|f,name| *name = format!("face {}",f.index()).into());
    b
}

/// The edge of `b` whose middle is nearest `p`.
fn edge_at(b: &Brep,p: V) -> usize {
    let middle = |e: usize| { let ed = &b.edges()[e]; ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()) };
    (0..b.edges().len()).min_by(|&e,&f| distance(middle(e),p).total_cmp(&distance(middle(f),p))).unwrap()
}

/// `b` with the edges through `at` rounded to `r` in turn, as brep-bench's Benchy rounds its hull:
/// each ball rolled against the solid and its piece cut away (or filled).
fn rolled(b: &Brep,at: &[V],r: f64) -> Brep {
    at.iter().fold(b.clone(),|solid,&p| {
        let round = roll(&solid,p,r,tolerance(solid.size())).unwrap();
        combined(&solid,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap()
    })
}

/// **A face family is the boat its nets sew**, and **rounded on its walls it is that boat
/// rounded**: the stem and the transom's port corner, rounded to 2 — each ball rolled on
/// the walls' own nets, its piece cut from the family — take what they take of the sewn sheets;
/// and `rounded`, given the edges, takes the same.
#[test]
fn a_family_rounded_on_its_walls_is_its_nets_rounded() {
    let (fam,net) = (family(),sewn());
    let (vf,vn) = (volume(&fam),volume(&net));
    assert!((vf-vn).abs() <= 1e-10*vn,"the family {vf} against its nets sewn {vn}");
    let stem = rails(1.)[3].point(0.4);
    let corners = [stem,rails(1.)[0].point(0.4)];
    let (rf,rn) = (rolled(&fam,&corners,2.),rolled(&net,&corners,2.));
    let (vf,vn) = (volume(&rf),volume(&rn));
    assert!(vn < volume(&net)-1.,"the rounds take something: {vn}");
    assert!((vf-vn).abs() <= 1e-9*vn,"the family rounded {vf} against its nets rounded {vn}");
    assert_eq!(rf.faces().len(),rn.faces().len());
    let edges: Vec<usize> = corners.iter().map(|&p| edge_at(&fam,p)).collect();
    let given = volume(&cad_kernel::rounded(&fam,&edges,2.,tolerance(fam.size())).unwrap());
    assert!((given-vn).abs() <= 1e-9*vn,"the edges rounded as given: {given} against {vn}");
}


/// **The two sides' rounds meet at the stem whatever their radius** (contract/booleans.md,
/// `Arrangement::flat_roots`): each side rounded where it stands on the keel's plane, both rolled on
/// the boat as it was, the port's piece cut and then the starboard's or the other way about, is one
/// solid of one volume, and rounded larger it is smaller. Each piece's rim leaves the corner both
/// end at along the other's side.
#[test]
fn the_rounds_of_a_boats_two_sides_meet_at_its_stem_at_any_radius() {
    let b = sewn();
    let rim = |y: f64| BSpline::new(3,CUBIC.to_vec(),poles(0,y).to_vec()).unwrap().point(0.5);
    let mut last = volume(&b);
    for r in [0.5,0.8,1.,1.1,1.2,1.3,1.5] {
        let [p,s] = [1.,-1.].map(|y| roll(&b,rim(y),r,tolerance(b.size())).unwrap().piece);
        let cut = |first: &Brep,then: &Brep| {
            let out = combined(&b,first,Op::Cut,0.).and_then(|c| combined(&c,then,Op::Cut,0.)).unwrap_or_else(|e| panic!("at {r}: {e}"));
            out.check(1e-7).unwrap();
            volume(&out)
        };
        let (v,w) = (cut(&p,&s),cut(&s,&p));
        assert!((v-w).abs() <= 1e-9*v,"at {r}: {v}, the other way about {w}");
        assert!(v < last,"at {r}: {v}, and smaller rounds {last}");
        last = v;
    }
}

/// **A round running into an earlier round's end rolls on its circles** (`fillet::smooth`,
/// `Ball::offset`): the transom's foot rounded to 2, then the corner above it to 1, whose ball goes
/// on over the first round's canal, a rational sheet, past where its patch ends. Read there along its
/// tangents the canal leaves its circles, and the second round was refused. On the boat as a family
/// and as its nets sewn, one solid of one volume.
#[test]
fn a_round_goes_on_into_an_earlier_rounds_canal() {
    let took = [family(),sewn()].map(|b| {
        let tol = tolerance(b.size());
        let cut = |s: &Brep,p: V,r: f64| {
            let out = combined(s,&roll(s,p,r,tol).unwrap_or_else(|e| panic!("to {r}: {e}")).piece,Op::Cut,0.).unwrap();
            out.check(1e-6).unwrap();
            out
        };
        let foot = cut(&b,[0.;3],2.);
        [volume(&b)-volume(&foot),volume(&foot)-volume(&cut(&foot,rails(1.)[0].point(0.4),1.))]
    });
    let [[f0,c0],[f1,c1]] = took;
    assert!(f0 > 1. && c0 > 1.,"the rounds take something: {f0}, {c0}");
    assert!((f0-f1).abs() <= 1e-6*f0 && (c0-c1).abs() <= 1e-6*c0,"the family's {f0}, {c0}, its nets' {f1}, {c1}");
}

/// **A solid's nets are read once and kept in it** (`fit::on_nets`, `util::kept`'s way): asked
/// again, the family on its nets is the one read the first time, the same solid, and so is its
/// copy's, a copy being the same boundary; a solid changed in place (its faces renamed) forgets what
/// it kept, and its copy does not; and one moved, reflected or stretched is another boundary, on its
/// own nets where it stands.
#[test]
fn a_familys_nets_are_read_once_and_kept_in_it() {
    use cad_kernel::fit::on_nets;
    let mut b = family();
    let first = on_nets(&b);
    assert!(!std::ptr::eq(&*first,&b),"the family is put on its nets");
    let kept: *const Brep = &*first;
    assert!(std::ptr::eq(&*on_nets(&b),kept),"asked again, the nets read the first time");
    let copy = b.clone();
    assert!(std::ptr::eq(&*on_nets(&copy),kept),"a copy's are its");
    drop(first);
    b.rename_faces(|_,o| o.face = format!("{}'",o.face));
    let renamed = on_nets(&b);
    assert!(renamed.faces().iter().all(|f| f.name.face.ends_with('\'')),"changed in place, it reads them again");
    assert!(std::ptr::eq(&*on_nets(&copy),kept),"and its copy keeps what it had");
    // (each asked after the copy it is made of has read its nets)
    use cad_kernel::affine::Affine;
    use cad_kernel::geom::Rigid;
    let t = [0.,0.,100.];
    let up = Rigid {t,..Rigid::identity()};
    let twice = Affine {m:[[1.,0.,0.],[0.,1.,0.],[0.,0.,2.]],t};
    // (a family's walls are not reflected: a bowed prism's are)
    let over = Rigid {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,-1.]],t};
    let bowed = bowed();
    on_nets(&bowed);
    for (what,other) in [("moved",copy.moved(&up)),("stretched",copy.mapped(&twice)),("reflected",bowed.reflected(&over).unwrap())] {
        let ((lo,hi),(want_lo,want_hi)) = (on_nets(&other).bounds(),other.bounds());
        for k in 0..3 {
            assert!((lo[k]-want_lo[k]).abs() < 1e-6 && (hi[k]-want_hi[k]).abs() < 1e-6,"{what}: on its nets {lo:?} to {hi:?}, itself {want_lo:?} to {want_hi:?}");
        }
    }
}

/// **A wall read past its patch is its own net run on along its tangents**: past the stem, a point
/// out along the wall's rate across its edge stands on it, and one a millimetre off that line along
/// the edge's normal a millimetre off, less what the run on turns by there (its rates turn along the
/// edge); on the edge itself the wall's own reading holds.
#[test]
fn a_wall_read_past_its_patch_is_its_net_run_on() {
    use cad_kernel::geom::{DefinedSurface,Frame,Surface};
    use cad_kernel::util::space::{add,cross,scale,unit};
    let port = side(1.,false);
    let net = cad_kernel::step::family_net(&port).unwrap().0;
    let wall = Surface::Defined(Frame::WORLD,DefinedSurface::of_shared(port.clone()));
    for s in [0.2,0.5,0.9] {
        let (x,su,sv) = net.d1(1.,s);
        let (out,n) = (unit(su),unit(cross(su,sv)));
        for past in [0.,1.,4.] {
            let on = add(x,scale(out,past));
            assert!(wall.implicit(on).abs() <= 1e-9,"{past} past the stem at {s}: {:e} off the wall",wall.implicit(on));
            let off = wall.implicit(add(on,n)).abs();
            assert!(off <= 1.+1e-9 && off > 0.99,"{past} past the stem at {s}: {off} off along the normal");
        }
    }
}

/// **A round's piece knows its contact with a sheet too** (`fillet::canal_given`), where the
/// contact lies on the sheet all along: a prism one of whose walls stands on a spline, that wall cut
/// off by a leaning plane, the ball rolled up the edge between them.  The piece gives each contact as
/// the canal's whole meeting with its side, on both to the canal's fit, so no Boolean after it
/// searches the wall against a canal it touches all along: a well's transom, so swept, was searched
/// a hundredth of a millimetre at a time.
#[test]
fn a_rounds_piece_gives_its_contact_with_a_sheet() {
    use cad_kernel::build::prism;
    use cad_kernel::geom::Rigid;
    let wall = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[0.,0.,0.],[8.,-2.,0.],[20.,1.,0.],[32.,-2.,0.],[40.,0.,0.]]).unwrap();
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let outline = vec![ProfileEdge::Spline(Arc::new(wall)),line([40.,0.,0.],[40.,20.,0.]),line([40.,20.,0.],[0.,20.,0.]),line([0.,20.,0.],[0.,0.,0.])];
    let body = prism(&Profile {names:vec![["bowed","end","back","start"].map(String::from).to_vec()],origin:[0.;3],normal:[0.,0.,1.],loops:vec![outline]},0.,15.).unwrap();
    // what stands past a plane through (25, 0, 0), leaning a tenth of a radian
    let (s,c) = 0.1f64.sin_cos();
    let past = prism(&Profile {names:Vec::new(),origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![line([0.,-50.,0.],[60.,-50.,0.]),
        line([60.,-50.,0.],[60.,50.,0.]),line([60.,50.,0.],[0.,50.,0.]),line([0.,50.,0.],[0.,-50.,0.])]]},-30.,30.).unwrap()
        .moved(&Rigid {r:[[c,0.,s],[0.,1.,0.],[-s,0.,c]],t:[25.,0.,0.]});
    let b = combined(&body,&past,Op::Cut,0.).unwrap();
    let tol = tolerance(b.size());
    let edge = b.edges().iter().map(|e| e.point(0.5*(e.t[0]+e.t[1]),b.vertices()))
        .find(|p| (p[2]-7.5).abs() < 1. && p[0] > 20. && p[1] < 5.).expect("the edge up the bowed wall");
    let round = roll(&b,edge,2.,tol).unwrap();
    let given = round.piece.given();
    let mut kinds: Vec<&str> = given.iter().map(|g| g.surfaces[1].kind()).collect();
    kinds.sort_unstable();
    assert_eq!(kinds,["extrusion","plane"]);
    for g in given {
        let [c] = &g.curves[..] else { panic!("{} curves",g.curves.len()) };
        for i in 0..=64 {
            let p = c.point(i as f64/64.);
            for s in &g.surfaces { assert!(s.implicit(p).abs() <= tol,"a contact {:e} off the {}",s.implicit(p),s.kind()) }
        }
    }
    let rounded = combined(&b,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap();
    assert!(volume(&rounded) < volume(&b));
}

/// `bowed`'s bow, bending out and back from `(20, 0)` to `(50, −6)`.
fn bow() -> BSpline {
    BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[20.,0.,0.],[26.,0.,0.],[35.,-3.,0.],[44.,-6.,0.],[50.,-6.,0.]]).unwrap()
}

/// A bowed wall going on tangent into a flat one, under one top: its outline from the flat wall
/// along a spline that leaves it level, cut off square at both ends.
fn bowed() -> Brep {
    use cad_kernel::build::prism;
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let outline = vec![line([0.,0.,0.],[20.,0.,0.]),ProfileEdge::Spline(Arc::new(bow())),line([50.,-6.,0.],[60.,-6.,0.]),
        line([60.,-6.,0.],[60.,25.,0.]),line([60.,25.,0.],[0.,25.,0.]),line([0.,25.,0.],[0.,0.,0.])];
    let names = vec![["flat","bowed","on","end","back","start"].map(String::from).to_vec()];
    prism(&Profile {names,origin:[0.;3],normal:[0.,0.,1.],loops:vec![outline]},0.,15.).unwrap()
}

/// `bowed` under a top rising along it, one in five: the ball's contact with a wall crosses the
/// walls' seams in other sections than the crease's, so the rim's crease is one canal.
fn risen() -> Brep {
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let under = cad_kernel::build::prism(&Profile {names:vec![["foot","fore","top","aft"].map(String::from).to_vec()],origin:[0.;3],normal:[0.,-1.,0.],
        loops:vec![vec![line([-5.,0.,-5.],[65.,0.,-5.]),line([65.,0.,-5.],[65.,0.,14.]),line([65.,0.,14.],[-5.,0.,0.]),line([-5.,0.,0.],[-5.,0.,-5.])]]},-30.,10.).unwrap();
    combined(&bowed(),&under,Op::Common,0.).unwrap()
}

/// **What a boundary keeps of itself is the same whatever its thread was asked before**
/// (`Brep::kept_of`, `util::warm`): the ball rolled whole along the rim of `sewn`'s port side, a
/// sheet, which every run of that rim shares and the first asked rolls. On a thread that has just
/// searched the sheets — its last feet the next search's starts — and on a fresh one it is the same
/// to the last bit. Rolled from the starts its thread kept, a boat's STEP differed from run to run
/// in the last digits of 24 000 of its lines, as its threads came free.
#[test]
fn a_kept_roll_is_the_same_whatever_its_thread_was_asked_before() {
    use cad_kernel::recipe::{node,Body,Lowered,Node,Rolled,Whole};
    let b = sewn();
    let at = BSpline::new(3,CUBIC.to_vec(),poles(3,1.).to_vec()).unwrap().point(0.5);
    let run = Node::Lowered(Lowered {pieces:Vec::new(),corners:Vec::new(),
        rolled:vec![Rolled {at,radius:0.5,flat:None,cuts:Vec::new(),kept:Vec::new(),wedge:Vec::new(),beside:false,
            whole:Some(Whole {within:[[-100.;3],[100.;3]],cuts:Vec::new()})}],
        joins:Vec::new(),gaps:Vec::new(),stratum:Some(Body {stock:0,..Body::default()}),beyond:Vec::new()});
    let made = |feet: &[V]| -> Vec<[u64;3]> {
        // (a boundary with nothing kept of it, its sheets the same ones)
        let mut own = b.clone();
        own.rename_faces(|_,_| ());
        std::thread::scope(|s| s.spawn(|| {
            for f in own.faces() { for &p in feet { f.surface.inverse(p); } }
            let piece = node(&run,&std::iter::once((0,own.clone())).collect()).unwrap_or_else(|e| panic!("{e}"));
            let nets = piece.faces().iter().filter_map(|f| if let cad_kernel::geom::Surface::BSpline(_,n) = &f.surface { Some(n.clone()) } else { None });
            nets.flat_map(|n| n.poles.iter().flatten().map(|p| p.map(f64::to_bits)).collect::<Vec<_>>())
                .chain(piece.vertices().iter().map(|v| v.p.map(f64::to_bits))).collect()
        }).join().unwrap())
    };
    let cold = made(&[]);
    assert!(!cold.is_empty());
    // (feet on the rim, down the wall from it, and off it: from one 0.5 under the stem's the roll was
    // another)
    let rim = BSpline::new(3,CUBIC.to_vec(),poles(3,1.).to_vec()).unwrap();
    for t in [0.,0.5,1.] {
        let q = rim.point(t);
        for foot in [[q[0],q[1],q[2]],[q[0],q[1],q[2]-0.5],[q[0],q[1]-0.5,q[2]-0.5]] {
            assert!(made(&[foot]) == cold,"after {foot:?}");
        }
    }
}

/// **A smooth crease's piece knows its contact with each sheet it runs along** (`smooth::roll_on`):
/// the rim of two flat walls and a bowed one between, tangent to both, one canal.  It gives its contact with the
/// top, with each flat wall and with the bowed one, a spline swept straight, each on both surfaces to
/// the canal's fit: a gunwale's rim round a hull's sheets was refused where a Boolean looked for the
/// one it had not been given.
#[test]
fn a_smooth_creases_piece_gives_its_contact_with_a_sheet() {
    let b = risen();
    let tol = tolerance(b.size());
    let round = roll(&b,[10.,0.,3.],2.,tol).unwrap();
    let given = round.piece.given();
    let mut kinds: Vec<&str> = given.iter().map(|g| g.surfaces[1].kind()).collect();
    kinds.sort_unstable();
    assert_eq!(kinds,["extrusion","plane","plane","plane"]);
    for g in given { for c in &g.curves { for i in 0..=64 {
        let [t0,t1] = cad_kernel::geom::curve_domain(c).expect("a contact runs between two ends");
        let p = c.point(t0+(t1-t0)*i as f64/64.);
        for s in &g.surfaces { assert!(s.implicit(p).abs() <= tol,"a contact {:e} off the {}",s.implicit(p),s.kind()) }
    } } }
    let rounded = combined(&b,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-6).unwrap();
    // each length of the rim loses the corner beyond the ball, of the angle its faces stand at there:
    // `r² (cot θ/2 − (π − θ)/2)`, the rim climbing one in five over the bow's own way
    let took = volume(&b)-volume(&rounded);
    let taken = |[x,y]: [f64;2]| {
        let (way,rise) = (x.hypot(y),0.2*x);
        let turned = (-0.2*y/way/1.04f64.sqrt()).acos();
        4.*((0.5*(std::f64::consts::PI-turned)).tan().recip()-0.5*turned)*way.hypot(rise)
    };
    let along = bow();
    let at = |i: usize| along.point(i as f64/256.);
    let rim = taken([30.,0.])+(0..256).map(|i| { let (p,q) = (at(i),at(i+1)); taken([q[0]-p[0],q[1]-p[1]]) }).sum::<f64>();
    assert!((took/rim-1.).abs() < 0.01,"the rim took {took}, its sections {rim}");
}

/// **A round's piece gives where its canal crosses a face's surface past the face**
/// (`fillet::past`): a top going on tangent into an arc that climbs, and that into a wall, rounded
/// along one side aslant them. The ball leaves the top where the arc begins and climbs through its plane, so
/// the canal meets that plane along the contact and, from its end, along where the ball crosses it;
/// and the wall's plane so, below. Given the contact alone as the whole of the meeting, a body
/// ending on that plane was met with the round along the contact and nowhere past it, and refused.
#[test]
fn a_smooth_creases_piece_gives_where_its_canal_crosses_a_side_past_it() {
    use cad_kernel::geom::Frame;
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    // the side view, in the plane `y = 0`, its normal the way `−y`
    let arc = ProfileEdge::Arc {frame:Frame::new([20.,0.,15.],[0.,-1.,0.],[1.,0.,0.]),r:5.,span:Some([-std::f64::consts::FRAC_PI_2,0.])};
    let names = vec![["foot","fore","brow","wall","rise","top","aft"].map(String::from).to_vec()];
    let climbs = cad_kernel::build::prism(&Profile {names,origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![
        line([0.,0.,0.],[40.,0.,0.]),line([40.,0.,0.],[40.,0.,25.]),line([40.,0.,25.],[25.,0.,25.]),line([25.,0.,25.],[25.,0.,15.]),
        arc,line([20.,0.,10.],[0.,0.,10.]),line([0.,0.,10.],[0.,0.,0.])]]},-20.,20.).unwrap();
    // its side aslant them, so the crease's canal is one along all three faces
    let aslant = cad_kernel::build::prism(&Profile {names:Vec::new(),origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![
        line([-5.,-4.5,0.],[45.,10.5,0.]),line([45.,10.5,0.],[45.,15.,0.]),line([45.,15.,0.],[-5.,15.,0.]),line([-5.,15.,0.],[-5.,-4.5,0.])]]},-1.,26.).unwrap();
    let climbs = combined(&climbs,&aslant,Op::Common,0.).unwrap();
    let tol = tolerance(climbs.size());
    let round = roll(&climbs,[10.,0.,10.],1.,tol).unwrap();
    // the canal's crossing of the top's plane, on both: the stretch on it past the contact
    let top = round.piece.given().iter().find(|g| (g.surfaces[1].implicit([3.,3.,10.]).abs() < 1e-9) && g.surfaces[1].kind() == "plane")
        .expect("the canal's meeting with the top");
    assert!(top.curves.len() > 1,"the contact alone");
    let mut farthest = 0f64;
    for c in &top.curves { for i in 0..=64 {
        let [t0,t1] = cad_kernel::geom::curve_domain(c).unwrap();
        let p = c.point(t0+(t1-t0)*i as f64/64.);
        farthest = farthest.max(p[0]);
        for s in &top.surfaces { assert!(s.implicit(p).abs() <= tol,"{p:?} is {:e} off the {}",s.implicit(p),s.kind()) }
    } }
    assert!(farthest > 21.,"it ends at {farthest}, by the seam at 20");
    let rounded = combined(&climbs,&round.piece,Op::Cut,0.).unwrap();
    // cut in two along that plane, the round's two parts are the whole of it
    let slab = |z: [f64;2]| cad_kernel::build::block([-5.,-25.,z[0]],[45.,25.,z[1]]).unwrap();
    let parts = [[-5.,10.],[10.,30.]].map(|z| volume(&combined(&rounded,&slab(z),Op::Common,0.).unwrap()));
    assert!((parts[0]+parts[1]-volume(&rounded)).abs() < 1e-5,"{parts:?} of {}",volume(&rounded));
}

/// **A boundary written is read back with what is known of it** (`swept::dump`): a round's piece,
/// the meetings it gives with it, and a solid whose shell is certified; and a trace carried onto its
/// surfaces with another's parameters (two pipes crossing, moved) keeps them, so its edges run as
/// they did.
#[test]
fn a_boundary_is_read_back_with_its_meetings_its_shell_and_its_traces_parameters() {
    use cad_kernel::build::{disc,prism};
    use cad_kernel::swept::dump::{read,write};
    let pipe = |o: V,n: V,r: f64| prism(&disc(o,cad_kernel::util::space::unit(n),r),-20.,20.).unwrap();
    let b = bowed();
    let piece = roll(&b,[10.,0.,15.],2.,tolerance(b.size())).unwrap().piece;
    let pipes = combined(&pipe([0.;3],[0.,0.,1.],5.),&pipe([0.,1.,0.],[1.,0.,0.2],3.),Op::Union,0.).unwrap();
    let rounded = combined(&b,&piece,Op::Cut,0.).unwrap();
    assert!(!rounded.shells().is_empty() && !piece.given().is_empty());
    for x in [&piece,&rounded,&pipes,&pipes.moved(&cad_kernel::geom::Rigid {t:[1.,2.,3.],..cad_kernel::geom::Rigid::identity()})] {
        let text = write(x).unwrap();
        let back = read(&text).unwrap();
        assert_eq!(write(&back).unwrap(),text);
        assert_eq!(back.given(),x.given());
        assert_eq!(back.shells().len(),x.shells().len());
        assert_eq!(volume(&back).to_bits(),volume(x).to_bits());
    }
}

/// **A face is no nearer than its tiles' boxes say** (`Located::patch_gap`), and they say more than
/// its one box: about the boat, every face stands as far from a point as the nearest tile's box or
/// farther, read against samples of the face; and a point within the port side's box, across the
/// boat from it, is millimetres from every tile of it.
#[test]
fn a_face_is_no_nearer_than_its_tiles_boxes_say() {
    use cad_kernel::query::Located;
    let b = family();
    let l = Located::new(&b,tolerance(b.size()));
    let (lo,hi) = b.bounds();
    let mut within = 0;
    for fi in 0..b.faces().len() {
        let [low,high] = l.parameter_box(fi);
        let at: Vec<V> = (0..=24).flat_map(|i| (0..=24).map(move |j| [i,j]))
            .map(|ij| std::array::from_fn(|k| low[k]+(high[k]-low[k])*ij[k] as f64/24.))
            .filter(|&uv| l.holds_parameters(fi,uv)).map(|uv| b.faces()[fi].surface.point(uv)).collect();
        assert!(!at.is_empty());
        for n in 0..7usize.pow(3) {
            let p: V = std::array::from_fn(|k| { let i = n/7usize.pow(k as u32)%7; lo[k]+(hi[k]-lo[k])*(i as f64/3.-0.5) });
            let gap = l.patch_gap(fi,p);
            let least = at.iter().map(|&q| distance(p,q)).fold(f64::INFINITY,f64::min);
            assert!(gap <= least,"face {fi} {least} from {p:?}, its tiles {gap}");
            assert!(gap >= l.face_gap(fi,p));
            within += (l.face_gap(fi,p) == 0. && gap > 1.) as usize;
        }
    }
    assert!(within > 0,"no point in a face's box is told from the face");
}

/// A D lofted from a plane to one 12 above: an arc about a centre that moves, its radius falling
/// from 10 to 8 and its sweep running from 2.6 to `to`, closed by the chord between its ends.
fn lofted_d(to: f64) -> (Arc<Sheet>,Brep) {
    let at = vec![NODES.map(|t| (t+1.)/2.)];
    let arc = |s: f64| -> [f64;10] {
        let (r,a,z) = (10.-2.*s,-1.3+0.2*s,12.*s);
        [1.5*s,s*s,z,r*a.cos(),r*a.sin(),0.,-r*a.sin(),r*a.cos(),0.,2.6+(to-2.6)*s]
    };
    let ends = |s: f64| -> [V;2] {
        let n = arc(s);
        [0.,n[9]].map(|t: f64| std::array::from_fn(|k| n[k]+t.cos()*n[3+k]+t.sin()*n[6+k]))
    };
    let stations = Arc::new(Stations::new(vec![[0.,1.]],at.clone()).unwrap());
    let round = at[0].iter().map(|&s| arc(s).to_vec()).collect();
    let chord = at[0].iter().map(|&s| { let [a,z] = ends(s); [z,a].concat() }).collect();
    let round = Arc::new(Sheet::new(Run::Round,stations.clone(),round,false).unwrap());
    let chord = Arc::new(Sheet::new(Run::Line,stations,chord,false).unwrap());
    let wall = |sheet: &Arc<Sheet>,name: &str| Wall {sheet:sheet.clone(),name:name.into()};
    let b = cad_kernel::family(&[vec![wall(&round,"arc"),wall(&chord,"chord")]],0.,None).unwrap();
    (round,b)
}

/// **A ball rolls on a loft's wall over an arc** (#243): the wall is put on one rational net of its
/// own (`family::round_net`), its sweep one number along the family or running with it. No closed
/// form is of the round, so what it must satisfy is read: every ball along it stands the radius
/// from the wall as the family has it, and the radius within the plane it meets; and the solid
/// rounded checks.
#[test]
fn a_ball_rolls_on_a_lofts_wall_over_an_arc() {
    use cad_kernel::geom::{DefinedSurface,Surface};
    const R: f64 = 0.7;
    for to in [2.6,2.2] {
        let (wall,b) = lofted_d(to);
        let round = Surface::Defined(cad_kernel::geom::Frame::WORLD,DefinedSurface::new((*wall).clone()));
        // the least distance from the wall found by looking, never less than its distance
        let off = |p: V| {
            let span = |k: usize| if k == 0 { [0.,1.] } else { [0.7,1.] };
            let at = |i: usize,j: usize| [i as f64/40.,0.7+0.3*j as f64/40.];
            let (mut best,mut uv) = (0..=40).flat_map(|i| (0..=40).map(move |j| (i,j)))
                .map(|(i,j)| (distance(round.point(at(i,j)),p),at(i,j))).min_by(|a,b| a.0.total_cmp(&b.0)).unwrap();
            let mut h = [1./40.,0.3/40.];
            while h[0] > 1e-10 {
                let next = (-1..=1).flat_map(|i| (-1..=1).map(move |j| [i,j])).map(|step: [i32;2]| {
                    let next: [f64;2] = std::array::from_fn(|k| (uv[k]+f64::from(step[k])*h[k]).clamp(span(k)[0],span(k)[1]));
                    (distance(round.point(next),p),next)
                }).min_by(|a,b| a.0.total_cmp(&b.0)).unwrap();
                if next.0 < best { (best,uv) = next } else { h = h.map(|x| x/2.) }
            }
            best
        };
        let tol = tolerance(b.size());
        let rim = roll(&b,round.point([0.5,1.]),R,tol).unwrap();
        assert!(!rim.concave);
        let [a,z] = rim.spine.domain();
        let (mut read,mut worst) = (0,0f64);
        for i in 0..=60 {
            let c = rim.spine.point(a+(z-a)*f64::from(i)/60.);
            // (short of the ends, where the spine is carried on past the wall)
            let x = [c[0]-1.5,c[1]-1.];
            let turn = x[1].atan2(x[0])+1.1;
            if !(0.15..to-0.15).contains(&turn) { continue }
            read += 1;
            worst = worst.max((off(c)-R).abs()).max((12.-c[2]-R).abs());
        }
        assert!(read > 30 && worst < 1e-7,"sweep to {to}: {read} balls, {worst:e} off the radius");
        let after = combined(&b,&rim.piece,Op::Cut,0.).unwrap();
        after.check(10.*tol).unwrap();
        assert!(volume(&after) < volume(&b));
    }
}
