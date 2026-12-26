//! Sweeps of constant twist (docs/generating-sweeps.md): a tool carried by a screw, or by either
//! of its limits, a turn about one axis and a slide along one line (#684). Each moves every point
//! of the tool the same way, relative to the tool, at every time. So whether a tool point is on the
//! swept boundary does not depend on the time. The points that are form the tool's
//! **characteristic**, a curve fixed on the tool, and the boundary is that curve carried by the
//! motion, S(s, t) = M(t)·c(s), whose normal is the tool's there. On a revolved face, the
//! characteristic's ring at meridian station u is A cos θ + B sin θ + C = 0
//! (`RevolvedSurface::contact_coefficients`): two roots, or none. On a prism's side, the
//! characteristic's point on each ruling is the one root of a contact linear along it (#684 M,
//! `Ruled`), or under a slide the whole ruling at each point of its silhouette (`Line`), as on a
//! side each of whose rulings the motion moves alike, where its contact is nought (#684 AF); on a
//! prism's cap, a line, the contact being linear across its plane (#684 AE); and on a flat face
//! the motion keeps in its own plane, the whole face, read as the line across it from where it
//! stands least across the motion's sections to where it stands most (`Flat`, #684 O). Nothing is
//! traced.
//! The sheet is read along its **section**: square to the axis for a screw and a slide, which
//! carry one such plane to the next, and a half-plane through the axis for a turn, which carries
//! one round to the next (`Screw::station`); a turn's sheet is its section revolved, a slide's its
//! section extruded.
//!
//! `Characteristic::walk` finds the stretch of it that reaches the blank by walking one root
//! from ring to ring and across the faces of the tool's profile, and round a convex corner's fan
//! where the faces' roots part at it (`Piece::Corner`, #684 E): the corner's circle, its stations
//! the normals between its faces' (a prism's corner, its ruling; a cap's rim or a drafted crease,
//! its line, stepped onto partway along a side, #684 AE, AG). Where each piece meets the next is
//! read once from the pieces, before any pass (`Junctions`), and each step goes on along its piece
//! or across a junction (`Walker::step`): at a piece's end, or at a corner partway along a face of
//! revolution's meridian where the face goes no further at the walk's point (`Walker::partway`,
//! #721 F1d). Where both faces' roots meet the corner at one point, or
//! a fan it runs round stands at one point, every normal of the fan is in contact there: it steps
//! straight across, the fan standing there in no steps, and the sheet is creased along that
//! point's path, a mark on the node there (`Node::sharp`, `Characteristic::sharp`, #684 V). Where
//! it comes round to where it began without leaving the blank, the characteristic closes on
//! itself, a tool's passed wholly through the blank: the stretch is the whole loop, begun again at
//! a crease (`Characteristic::closed`, #684 W). Where a face of revolution meets the tool's axis at
//! an angle, an apex (a cone to a point), every normal of the cone round the apex is the tool's: the
//! walk runs down one root of the rings beside it to the apex and back up the other
//! (`Junction::Apex`), the sheet creased along the apex's path (`Crease::Apex`, #721 G5). Where a
//! prism's corner's, rim's or crease's root runs to an end of its ruling, a vertex of the prism
//! every edge of which is a fan the walk reads, every normal of the cone between the faces meeting
//! there is the tool's, and those square to the motion lie on one arc of it from this fan's normal
//! there to another fan's: the walk goes on round the vertex along that fan from the station whose
//! root is the vertex (`Junction::Vertex`), the sheet creased along the vertex's path
//! (`Crease::Vertex`, #721 G1). Under a slide along the tool's own axis every ring touches nowhere or all round, and
//! the characteristic is the ring of greatest radius alone, closed, its sheet the cylinder it sweeps
//! (`along_axis`, #684 X); under a turn about an axis the tool's own meets, the ring whose normals
//! pass through where they meet touches all round and sweeps a zone of the sphere there, and the
//! walk turns onto it half round and off onto the branch that leaves the zone, the other branch
//! trimmed (`rounds`, `Walker::sides`, `Walker::under`, #684 X). It asks
//! the class's rows of that stretch as it goes: regular (S1), one stretch and one root a ring (S2),
//! no fold (S3), and no crossing within a lead (S4). The sheet is built from the same walk
//! (`helical`). Like the generating class's checks, these are **sampled**: rings
//! `rows` apart along each face, and each point's path through the blank at a degree's turn.
//!
//! The walk is the kernel's (#721 F2b): it reads the tool as a `Tool` and the motion as a
//! `Trajectory` (`Sweep`), and refuses by the class's `Row` with a witness, which the solver says
//! in its admission's words.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::surface::RevolvedSurface;
use super::tool::{ExtrudedSurface,Material,PatchEdge,Tool,ToolSurface};
use crate::contact::{self as envelope,RingFrame,RingRoots,Sinusoid};
use crate::trajectory::{twist_of,Error,Motion,Screw,Trajectory};
use crate::util::roots::{brent,Least};
use crate::util::space::{add,sub,dot,cross,norm,scale,distance,unit};
use std::sync::Arc;

type V = [f64;3];

/// The row of the class a walk fails (docs/generating-sweeps.md), which the solver says in its
/// the admission's words: the motion no constant twist (M1), no point reaching the blank (E0), the
/// characteristic irregular there (S1), in more than one stretch or two points a ring (S2), along
/// the motion's path, where its sweep folds (S3), its section crossing itself (S4), the tool not
/// passing wholly through the blank (E1), or the tool no tool the class walks (T1).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Row { Motion,Reach,Regular,Once,Edgewise,Lead,Clearance,Tool,
    /// The generating class's own (`admission`): T2, M2, E2, E3, E4 and T3.
    Corner,Stationary,Single,Fold,Crossing,Sections }

/// A row of the class that fails, what was seen and where: in the sweep's frame, at a time the
/// tool point is in the blank.
pub(crate) type Failure = (Row,String,Option<V>);

/// Why a motion has no characteristic fixed on the tool: it is no constant twist.
pub const NO_TWIST: &str = "the motion is no screw, turn or slide";

/// What the walk sweeps: the tool, the trajectory it is carried along, and whether its roll carries
/// a turn round a whole turn or more, read once round (#684 N).
#[derive(Clone,Copy)]
pub struct Sweep<'a> { pub tool: &'a Tool,pub path: &'a Trajectory,pub whole: bool }

impl Sweep<'_> {
    fn patches(&self) -> &[ToolSurface] { &self.tool.faces }
    fn edges(&self) -> &[PatchEdge] { &self.tool.edges }
    fn creases(&self) -> &[[usize;2]] { &self.tool.creases }
    fn corner(&self,edge: &PatchEdge) -> Option<(V,[V;2])> { self.tool.corner(edge) }
    fn motion(&self) -> &Trajectory { self.path }
    fn source_material(&self) -> &dyn Material { self.tool.material() }
    fn whole(&self) -> bool { self.whole }
}

/// How many rings past the last that reaches the blank the walk goes on each side: the sheet's
/// margin, which carries its edge out of the blank.
const MARGIN: usize = 3;
/// The least sine of the half angle between a ring's two roots for a characteristic to be
/// regular there: below it the roots are about to meet, where the curve turns back on the ring.
const LEAST_SPREAD: f64 = 1e-3;
/// How far apart, in turns of the screw, a point's path through the blank is read: a slide's, in
/// the same number of steps across the stretch of the roll that passes the blank's heights.
const PATH_STEP: f64 = 1./360.;
/// How many times finer than `PATH_STEP` a path is read where the blank says how far off it stands
/// (`Ask::clear`) and stands nearer than that.
const FINER: usize = 64;
/// How far within the blank's surface a path that only touches it may read: less than any point is
/// asked to be within the blank by (`Sampling`'s margin), and more than rounding.
pub(crate) const TOUCHING: f64 = 1e-7;
/// How many times the blank is read, at most, in proving a pass's rings clear between them
/// (`Walker::met_between`).
const MOST_READS: usize = 1<<20;
/// How far apart, in radians, two faces' normals turn where they meet for the join to be a corner,
/// with a fan between them: below it the profile is smooth there (a circle's own ends, a tangent
/// drawn to within the solve's tolerance).
const LEAST_TURN: f64 = 1e-6;

/// One root of one ring: where it is on the tool, its unit normal (the face's, as its parameters
/// orient it), the sine of its spread from the other root, and when its path first enters the blank.
#[derive(Clone,Copy,Debug)]
struct Root { position: V,normal: V,spread: f64,reach: Option<f64> }

/// Why a characteristic closed on itself with no crease is refused (#684 W): its sheet's first and
/// last rows, one curve, would meet where the sheet is smooth, and the class closes a sheet along
/// the characteristic only where it is creased, its fit joined there by a knot standing three times.
const SMOOTH_LOOP: &str = "where its sheet would close on itself smoothly, which the class closes only at a sharp edge (not built)";
/// Why one under a whole turn is refused (#684 W): its sheet would close round the turn as well.
const WHOLE_LOOP: &str = "which the class does not split a blank by (not built)";

/// Why the walk ends where a revolution's face meets the tool's axis at an angle and it does not turn
/// there: it turns at an apex at a face's end, from one root of the apex's ring to the other (#721
/// G5), and ends at one it meets elsewhere (a station short of the end, an end another face meets),
/// or whose ring has no two roots, its point's path an edge of the sweep it does not build.
const APEX: &str = "meets the tool's axis at an apex of its profile where it does not turn back along the face, and the sweep \
    has a sharp edge along the apex's path (not built)";

/// Why the walk ends where a revolution's face meets the tool's axis square to it, at a pole (a disc's
/// centre): the ring there is a point, and the characteristic would run on across the axis, onto
/// the other root of the rings beside it, which the walk does not step to (#684 X: under a turn
/// about an axis the tool's meets, every ring's two roots lie in the plane of the two axes, and a
/// face's characteristic runs through its pole).
const POLE: &str = "meets the tool's axis at a pole of its profile, where its characteristic runs on across the axis to \
    the other root of each ring beside it, which the walk does not cross to (not built)";

/// Whether revolved face `s` meets its axis at station `u`: its ring there no circle, or one of no
/// radius to `tolerance`.
fn at_axis(s: &RevolvedSurface,u: f64,tolerance: f64) -> bool { s.ring(u).map_or(true,|r| r.radius <= tolerance) }

/// Whether revolved face `s` meets its axis at station `u` at an apex (`at_axis`), its normal beside
/// it (a millionth of the meridian in) not along the axis (where it is, at a smooth pole, no normal
/// but the axis's is the tool's).
fn apex(s: &RevolvedSurface,u: f64,tolerance: f64) -> bool {
    if !at_axis(s,u,tolerance) { return false }
    let beside = if u > 0.5 { u-1e-6 } else { u+1e-6 };
    let Some(n) = s.at(beside,0.).ok().and_then(|p| envelope::contact(p,Motion::identity()).ok()).map(|c| c.normal) else { return false };
    dot(n,s.axis_direction()).abs() < 1.-1e-9
}

/// A face's ring at one station: its roots, or why it has none to give.
#[derive(Clone,Debug)]
enum Ring { Roots(Vec<Root>),Degenerate(Unrooted) }

/// Why a ring has no roots to give. The walk reads one by its kind: a revolution's ring in contact
/// all round where it joins a flat smoothly is that flat's line's ends (#684 O); any other ends the
/// walk, which says it (`Unrooted::says`).
#[derive(Clone,Debug)]
enum Unrooted {
    /// Every point of it is in contact.
    AllRound,
    /// It meets the tool's axis at an apex of the profile (`APEX`).
    Apex,
    /// It meets the tool's axis at a pole of the profile (`POLE`).
    Pole,
    /// Its two roots are one.
    DoublePoint,
    /// It is a prism's ruling in contact all along it (S1 `rulings` says where that is in the blank).
    Ruling,
    /// It is a prism's ruling read off its side.
    OffSide,
    /// It is a flat face's line where there is none across it, and why (`Flat::line`).
    Unread(String),
    /// Its contact equation could not be read, as `envelope` says.
    Envelope(Error),
}

impl Unrooted {
    /// Why the walk ends at the ring, as a message says it after the piece's name.
    fn says(&self) -> String {
        match self {
            Unrooted::AllRound => "is in contact all round a ring".into(),
            Unrooted::Apex => APEX.into(),
            Unrooted::Pole => POLE.into(),
            Unrooted::DoublePoint => "has a double point on a ring".into(),
            Unrooted::Ruling => "is in contact all along a ruling".into(),
            Unrooted::OffSide => "is read off its side".into(),
            Unrooted::Unread(why) => why.clone(),
            Unrooted::Envelope(e) => format!("{e:?}"),
        }
    }
}

/// A point of the walk: the face, the station on it, and the station the step to it began at on
/// the same face (the station of the edge it crossed onto this face from, after a crossing), and
/// the first time its path enters the blank, if it does. `sharp` is the fan of a convex corner, a
/// rim or a crease that stands at its point where the characteristic passes it (#684 V): the sweep
/// has a sharp edge along that point's path, and the sheet is creased at the node. The mark moves
/// with its node wherever the walk's nodes are dropped or begun again.
#[derive(Clone,Copy,Debug)]
pub struct Node { pub patch: usize,pub u: f64,pub from: f64,pub position: V,pub normal: V,pub reach: Option<f64>,sharp: Option<usize>,
    /// Why the sheet is creased at it where no fan stands, where it is (`Crease`).
    crease: Option<Crease> }

/// Why the sheet is creased at a node where no fan stands, the sweep with a sharp edge along that
/// point's path: two faces meeting at a concave corner, their roots at one point there and their
/// normals apart (#721 F1d); an apex of the profile on the tool's axis that the walk turns at, down
/// one root of its face's rings and back up the other (#721 G5); or a vertex of the prism the walk
/// goes round, from one fan's root there onto another's (#721 G1).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
enum Crease { Concave,Apex,Vertex }

/// The stretch of a screw sweep's characteristic that reaches the blank, with `MARGIN` rings of
/// it beyond each end. The parameter `s` runs from 0 to `nodes.len() - 1`: whole values are the
/// walk's nodes, and between two the station runs linearly on the later node's face.
#[derive(Clone,Debug)]
pub struct Characteristic {
    pub screw: Screw,
    pub nodes: Vec<Node>,
    /// The first and last nodes that reach the blank (of a closed characteristic, its first and last).
    pub reach: [usize;2],
    /// The least sine between the characteristic's tangent and the screw's velocity in the reach.
    pub least_factor: f64,
    /// How many rings were sampled, over every face.
    pub samples: usize,
    /// Whether the motion is a turn carried round a whole turn or more, read as one whole turn: its
    /// sheet is its section revolved all the way round, closing on itself (#684 N).
    pub whole: bool,
    /// Whether the characteristic closes on itself within the blank's reach, as a tool's does that is
    /// passed wholly through the blank (#684 W): its last node is its first, at a crease, and `reach`
    /// is all of them. Its sheet is a tube, closing on itself along the characteristic.
    pub closed: bool,
    /// Its other stretches, where it parts at concave corners (#721 F1d): each ends at such a corner
    /// or past the blank, and their sheets are trimmed against each other's where the body's cells
    /// are judged.
    pub others: Vec<Characteristic>,
    /// Whether it ends at a concave corner at its first node and at its last: its sheet's edge
    /// there lies in the blank, within the next stretch's sweep (#721 F1d).
    pub concave: [bool;2],
    pieces: Vec<Piece>,
    tool: Arc<dyn Material>,
    motion: Motion,
    tolerance: f64,
}

/// What the walk is asked with: the rings a face is sampled at, the bars, the roll, and how far
/// along the screw's axis the blank reaches (in the sweep's frame), where a path is read.
pub struct Ask<'a> {
    pub rows: usize,
    pub root_tolerance: f64,
    pub least_factor: f64,
    pub roll: [f64;2],
    pub heights: Option<[f64;2]>,
    /// How far from the screw's axis the blank reaches, where known: a point farther never enters.
    pub radius: Option<f64>,
    pub inside: &'a (dyn Fn(V) -> bool+Sync),
    /// How far off the blank a whole segment stands, proven (`dispatch::Blank::clear`), where the
    /// blank says.
    pub clear: &'a (dyn Fn(V,V) -> Option<f64>+Sync),
    /// Whether the tool's caps are walked: a prism standing alone or placed, its profile one loop,
    /// whose cap may reach the blank (#684 AE; the solver's admission reads which).
    pub caps: bool,
}

/// What every pass of the walk reads: the sweep, the pieces and where each joins the next, the
/// ask, the screw and the twist the rings are solved under, the tool's material, its size and the
/// roots' tolerance.
struct Walker<'a> { contacts: &'a Sweep<'a>,pieces: Vec<Piece>,junctions: Junctions,ask: &'a Ask<'a>,screw: Screw,
    motion: Motion,tool: &'a dyn Material,scale: f64,tolerance: f64 }

/// One pass of the walk: the stations each face was sampled at, its rings there, the stretch
/// walked through the blank (face, ring, root), in order along the characteristic, and the steps
/// it took straight across a convex corner whose fan stands at one point (`Step::Sharp`): the two
/// roots either side and the fan, which the nodes read as that fan standing there (#684 V).
/// Where the characteristic closes on itself (`closed`, #684 W), `order` is the loop, its last root
/// its first.
/// `sides` are which way the boundary goes on from each end of each ring in contact all round (#684 X).
struct Pass { stations: Vec<Vec<f64>>,rings: Vec<Vec<Ring>>,order: Vec<(usize,usize,usize)>,sharp: Vec<([(usize,usize,usize);2],Crossed)>,
    closed: bool,sides: Sides,
    /// Whether the stretch walked ends at a concave corner at its first root and at its last.
    concave: [bool;2],
    /// The characteristic's other stretches where it parts at concave corners (#721 F1d): each its
    /// order and the steps it took straight across a fan.
    others: Vec<Stretch> }

/// A stretch of the characteristic walked: its roots in order, the steps it took straight across a
/// fan standing at one point, and whether it ends at a concave corner at its first root and at its
/// last.
type Stretch = (Vec<(usize,usize,usize)>,Vec<([(usize,usize,usize);2],Crossed)>,[bool;2]);

impl Pass {
    fn root(&self,x: (usize,usize,usize)) -> &Root { root(&self.rings,x) }
    fn samples(&self) -> usize { self.rings.iter().map(Vec::len).sum() }
}

impl Walker<'_> {
    /// Which way from each end of each ring in contact all round under a turn the boundary goes on
    /// (#684 X), by the ring's piece and its end: the way along the piece it is a ring of. The ring
    /// sweeps a zone of the sphere about the pole, which the turn keeps; read in a half-plane through
    /// the turn's axis, each branch through an end goes on one way (`arm`, read where it has moved
    /// off the end, `moved`), and the boundary's is the one that leaves the zone's angles from the
    /// axis (`Round::lean`): from its highest end the one that rises more for its change of distance
    /// from the pole, from its lowest the one that falls more. The other runs back within them, under
    /// the zone, and the ring trims it.
    fn sides(&self,stations: &[Vec<f64>],rings: &[Vec<Ring>]) -> Sides {
        let mut sides = Sides::new();
        for (r,piece) in self.pieces.iter().enumerate() {
            let Piece::Round(round @ Round {of:Some(_),..}) = piece else { continue };
            for end in 0..2 {
                let leaning: Vec<(isize,f64)> = [-1,1].into_iter().filter_map(|dir| {
                    let start = arm(stations,rings,round,end,dir)?;
                    Some((dir,round.lean(self.moved(stations,rings,start,round.at(end as f64).0)?,end)))
                }).collect();
                if let [(a,x),(b,y)] = leaning[..] { sides.insert((r,end),if (x < y) == (end == 0) { a } else { b }); }
            }
        }
        sides
    }

    /// Where the walk from `start` first stands off `q`: a branch through an end of a ring in contact
    /// all round, which stands there along a corner's fan until it runs onto a face.
    fn moved(&self,stations: &[Vec<f64>],rings: &[Vec<Ring>],(mut at,mut dir): ((usize,usize,usize),isize),q: V) -> Option<V> {
        for _ in 0..4*self.ask.rows {
            let p = root(rings,at).position;
            if distance(p,q) > 1e-6*self.scale { return Some(p) }
            match self.step(stations,rings,at,dir,&Arms::new()) {
                Step::Next(next,d) | Step::Sharp(next,d,_) => { at = next; dir = d }
                Step::End(_) | Step::Concave => return None,
            }
        }
        None
    }

    /// From each end of each ring in contact all round, the root the walk steps onto the way `sides`
    /// says and the way on; and each branch the other way, which the ring trims, with the ring: walked
    /// from that end until it comes to an end of such a ring (once off its own), ends, or runs `MARGIN`
    /// rings past the blank.
    fn arms(&self,stations: &[Vec<f64>],rings: &[Vec<Ring>],sides: &Sides) -> (Arms,Vec<(usize,Vec<(usize,usize,usize)>)>) {
        let (mut arms,mut trimmed) = (Arms::new(),Vec::new());
        let ends: Vec<V> = self.pieces.iter().filter_map(|p| match p { Piece::Round(r @ Round {of:Some(_),..}) => Some([r.at(0.).0,r.at(1.).0]),
            _ => None }).flatten().collect();
        let near = |p: V,q: V| distance(p,q) <= 1e-7*self.scale;
        for (&(r,end),&dir) in sides {
            let Piece::Round(round) = &self.pieces[r] else { continue };
            if let Some(a) = arm(stations,rings,round,end,dir) { arms.insert((r,end),a); }
            let Some((mut at,mut d)) = arm(stations,rings,round,end,-dir) else { continue };
            let q = round.at(end as f64).0;
            let (mut walked,mut since,mut off) = (Vec::new(),0,false);
            for _ in 0..rings.iter().map(Vec::len).sum::<usize>() {
                let p = root(rings,at).position;
                off |= !near(p,q);
                if walked.contains(&at) || (off && ends.iter().any(|&e| near(p,e))) { break }
                walked.push(at);
                if root(rings,at).reach.is_some() { since = 0 } else { since += 1; if since == MARGIN { break } }
                match self.step(stations,rings,at,d,&Arms::new()) {
                    Step::Next(next,dd) | Step::Sharp(next,dd,_) => { at = next; d = dd }
                    Step::End(_) | Step::Concave => break,
                }
            }
            trimmed.push((r,walked));
        }
        (arms,trimmed)
    }

    /// S2 of the branches the rings in contact all round trim (#684 X): each root of one that reaches
    /// the blank (off its ring's ends), read in a half-plane through the turn's axis, lies within the
    /// zone of a ring that trims it — nearer the pole than the ring where the tool lies within the
    /// sphere there, farther where without — its normal facing the zone, and the line from it to the
    /// zone, straight away from the pole and ending within the zone's angles, crosses no other part of
    /// the characteristic's section. The tool's material lies behind it, and before it what the tool
    /// sweeps just under the zone, nothing of the boundary between: the branch is within the sweep.
    fn under(&self,order: &[(usize,usize,usize)],rings: &[Vec<Ring>],trimmed: &[(usize,Vec<(usize,usize,usize)>)]) -> Result<(),Failure> {
        let (screw,family) = (&self.screw,self.contacts.motion());
        let flat = |p: V| [screw.radius(p),screw.height(p)];
        let round = |k: usize| matches!(self.pieces[k],Piece::Round(_));
        let segments = |walked: &[(usize,usize,usize)]| walked.windows(2).map(|w| [flat(root(rings,w[0]).position),flat(root(rings,w[1]).position)])
            .collect::<Vec<_>>();
        // the walk's section but along a ring all round (whose section the zone is), and each trimmed branch's
        let walked: Vec<[[f64;2];2]> = order.windows(2).filter(|w| !(round(w[0].0) && round(w[1].0)))
            .map(|w| [flat(root(rings,w[0]).position),flat(root(rings,w[1]).position)]).collect();
        let branches: Vec<Vec<[[f64;2];2]>> = trimmed.iter().map(|(_,w)| segments(w)).collect();
        let crosses = |a: [f64;2],b: [f64;2],[c,d]: [[f64;2];2]| {
            let side = |p: [f64;2],q: [f64;2],x: [f64;2]| (q[0]-p[0])*(x[1]-p[1])-(q[1]-p[1])*(x[0]-p[0]);
            side(a,b,c)*side(a,b,d) < 0. && side(c,d,a)*side(c,d,b) < 0.
        };
        // whether branch `b`'s ring holds its root `w` within its zone
        let holds = |b: usize,w: usize| -> bool {
            let (r,walked_b) = (&trimmed[b].0,&trimmed[b].1);
            let Piece::Round(ring) = &self.pieces[*r] else { return false };
            let t = root(rings,walked_b[w]);
            let (top,bottom) = (ring.at(0.).0,ring.at(1.).0);
            let far = distance(top,ring.pole);
            let pole = flat(ring.pole);
            let heights = { let (a,b) = (screw.height(top),screw.height(bottom)); [a.min(b),a.max(b)] };
            let s = flat(t.position);
            let d = (s[0]-pole[0]).dhypot(s[1]-pole[1]);
            let out = [(s[0]-pole[0])/d,(s[1]-pole[1])/d];
            // the normal's parts away from the turn's axis and along it
            let q = sub(t.position,screw.origin);
            let radial = crate::util::space::unit(sub(q,scale(screw.axis,dot(q,screw.axis))));
            let m = [dot(t.normal,radial),dot(t.normal,screw.axis)];
            let inside = ring.support == Some(true);
            let g = [pole[0]+far*out[0],pole[1]+far*out[1]];
            (d < far) == inside && (m[0]*out[0]+m[1]*out[1] > 0.) == inside && g[1] >= heights[0] && g[1] <= heights[1]
                && !walked.iter().any(|&line| crosses(s,g,line))
                && !branches.iter().enumerate().any(|(c,lines)| lines.iter().enumerate().any(|(l,&line)| !(c == b && (l+1 == w || l == w))
                    && crosses(s,g,line)))
        };
        let ends: Vec<V> = trimmed.iter().filter_map(|(r,_)| match &self.pieces[*r] { Piece::Round(ring) => Some([ring.at(0.).0,ring.at(1.).0]),
            _ => None }).flatten().collect();
        for (b,(_,walked_b)) in trimmed.iter().enumerate() { for &x in walked_b {
            let t = root(rings,x);
            if t.reach.is_none() || ends.iter().any(|&e| distance(t.position,e) <= 1e-7*self.scale) { continue }
            // held by a ring that trims it: this branch's, or another's that runs through it too
            let by = trimmed.iter().enumerate().filter_map(|(c,(_,other))| other.iter().position(|&y| y == x).map(|v| (c,v)));
            if by.clone().any(|(c,v)| holds(c,v)) { continue }
            let Piece::Round(ring) = &self.pieces[trimmed[b].0] else { continue };
            return Err((Row::Once,format!("the characteristic on {} runs on where {} trims it, and the class does not \
                read it within the zone the ring sweeps",self.pieces[x.0].named(),ring.named),witness(family,t.reach,t.position)))
        } }
        Ok(())
    }

    /// The stations and their rings, with one more wherever the characteristic enters the blank between
    /// two whose roots both miss it (#699): the walk goes on `MARGIN` rings past the last that
    /// reaches, so a part of the blank thinner than the rings' spacing and clear of the rest was
    /// passed by. The ring found is put among the stations, for the walk to go on through or refuse.
    /// (Where one root reaches, the walk's sheet covers the curve between the two.)
    ///
    /// **What stands between is proven clear.** The motion is rigid, so where the whole path of a
    /// stretch's middle stands farther off the blank (`stands_off`) than the stretch reaches from
    /// it, none of the stretch enters (`halved`). Every stretch left is halved once before any is
    /// twice, so that all are read as finely, down to a `FINER`th of the rings' spacing or until
    /// `MOST_READS` reads are spent: the walk is refused then, not known to be one stretch, by the
    /// size of what was left. A stretch reaches from its middle as far as its ends do and half as
    /// far again, which holds the curve between them but where it bows out by more. A blank that
    /// does not say how far off it stands is read at the rings alone.
    fn met_between(&self,mut stations: Vec<Vec<f64>>,mut rings: Vec<Vec<Ring>>) -> Result<(Vec<Vec<f64>>,Vec<Vec<Ring>>),Failure> {
        let mut left: Vec<Between> = Vec::new();
        for (k,at) in stations.iter().enumerate() { for i in 1..at.len() {
            let (Ring::Roots(a),Ring::Roots(b)) = (&rings[k][i-1],&rings[k][i]) else { continue };
            for a in a {
                let Some(b) = nearest(b,a.position) else { continue };
                let apart = distance(a.position,b.position);
                // (rings that stand at one point: a fan's, on the path of its edge)
                if a.reach.is_some() || b.reach.is_some() || apart <= 1e-7*self.scale { continue }
                let Some(times) = self.near_blank(a.position,apart) else { continue };
                left.push(Between {place:(k,i),us:[at[i-1],at[i]],ends:[a.position,b.position],times:vec![times],parts:1});
            }
        } }
        let mut found: std::collections::BTreeMap<(usize,usize),(f64,V,f64)> = Default::default();
        let mut reads = 0;
        while !left.is_empty() {
            // (a few stretches take most of the reads: every one is given its share, and what is left is
            // shared again among those it was not enough for, while any is)
            let most = (MOST_READS.saturating_sub(reads)/left.len()).max(4);
            let mut read = crate::util::par::indices(left.len(),|m| self.halved(&left[m],most));
            reads += read.iter().map(|r| r.1).sum::<usize>();
            loop {
                let short: Vec<usize> = (0..left.len()).filter(|&m| matches!(read[m].0,Read::Spent)).collect();
                if short.is_empty() || reads >= MOST_READS { break }
                let most = ((MOST_READS-reads)/short.len()).max(4);
                for (&m,again) in short.iter().zip(crate::util::par::indices(short.len(),|k| self.halved(&left[short[k]],most))) {
                    reads += again.1;
                    read[m] = again;
                }
            }
            if reads > MOST_READS || read.iter().any(|r| matches!(r.0,Read::Spent)) { return Err(self.unproven(&left)) }
            let mut next = Vec::new();
            for (between,(read,_)) in left.iter().zip(read) {
                match read {
                    Read::Met(u,p,t) => { found.entry(between.place).or_insert((u,p,t)); }
                    Read::Left(halves) => next.extend(halves),
                    Read::Spent => {}
                }
            }
            next.retain(|b| !found.contains_key(&b.place));
            left = next;
        }
        // (from the last, so that the places before it stand)
        for (&(k,i),&(u,p,t)) in found.iter().rev() {
            let mut ring = self.ring_at(k,u);
            if let Ring::Roots(roots) = &mut ring {
                if let Some(root) = roots.iter_mut().min_by(|a,b| distance(a.position,p).total_cmp(&distance(b.position,p))) {
                    root.reach.get_or_insert(t);
                }
            }
            stations[k].insert(i,u);
            rings[k].insert(i,ring);
        }
        Ok((stations,rings))
    }

    /// The refusal where the reads are spent with these stretches left, not proven clear of the blank:
    /// by the longest of them, along the curve or along the roll, which the blank could be met within.
    fn unproven(&self,left: &[Between]) -> Failure {
        let size = |b: &Between| b.times.iter().map(|t| (t[1]-t[0])*norm(self.screw.velocity(b.ends[0])))
            .fold(distance(b.ends[0],b.ends[1]),f64::max);
        let longest = left.iter().max_by(|a,b| size(a).total_cmp(&size(b)));
        let named = longest.map(|b| self.pieces[b.place.0].named()).unwrap_or_default();
        (Row::Once,format!("the characteristic on {named} runs so close along the blank that a part of the blank thinner \
            than {:.2e} could be met between two reads of it, and is not ruled out",longest.map_or(0.,size)),
            longest.and_then(|b| witness(self.contacts.motion(),b.times.first().map(|t| t[0]),b.ends[0])))
    }

    /// The stretch of the roll in which a point within `by` of `p` can be in the blank, by how far
    /// the blank reaches along the screw's axis and from it: none where it never can.
    fn near_blank(&self,p: V,by: f64) -> Option<[f64;2]> {
        let (ask,screw) = (self.ask,&self.screw);
        if ask.radius.is_some_and(|r| screw.radius(p)-by > r) { return None }
        let [lo,hi] = match ask.heights {
            Some([x,y]) => {
                let [t0,t1] = screw.passing(p,[x.min(y)-by,x.max(y)+by])?;
                [t0.max(ask.roll[0]),t1.min(ask.roll[1])]
            }
            None => ask.roll,
        };
        (lo <= hi).then_some([lo,hi])
    }

    /// Piece `k`'s ring at `u`, and when each of its roots' paths enters the blank.
    fn ring_at(&self,k: usize,u: f64) -> Ring {
        ring(&self.pieces[k],u,self.motion,self.tolerance,&|p,n| outward(self.tool,p,n),
            &|p| entering(self.tool,self.contacts.motion(),&self.screw,self.ask,p))
    }

    /// How far off the blank the path of `p` stands over the times `t0` to `t1`: how far its chord
    /// does, less how far the path bows from it, `r Δθ²/8` for a turn by `Δθ` at `r` from the
    /// screw's axis and nothing for a slide. None where the blank does not say.
    fn stands_off(&self,p: V,[t0,t1]: [f64;2]) -> Option<f64> { stands_off(self.contacts.motion(),&self.screw,p,self.ask,[t0,t1]) }

    /// One stretch of the curve read at its middle, over the times left of it: where the middle
    /// enters the blank, or what is not proven clear, the stretch halved. A time whose path stands
    /// farther off than the stretch reaches from its middle is clear all over. One that does not is
    /// halved at once where that can tell more: where its own middle stands far enough off, or the
    /// path may enter somewhere in it. Else the tool runs beside the blank there, however long,
    /// and only a shorter stretch can. At most `most` reads are made, and how many were is said.
    fn halved(&self,b: &Between,most: usize) -> (Read,usize) {
        let (ask,family) = (self.ask,self.contacts.motion());
        let ([u0,u1],[p0,p1]) = (b.us,b.ends);
        let u = 0.5*(u0+u1);
        let clear = || Read::Left(Vec::new());
        // (a curve that has no root there turns back between the rings, which S1 asks of them)
        let Ring::Roots(roots) = ring(&self.pieces[b.place.0],u,self.motion,self.tolerance,&|_,n| n,&|_| None) else { return (clear(),1) };
        let Some(p) = nearest(&roots,crate::util::space::lerp(p0,p1,0.5)).map(|r| r.position) else { return (clear(),1) };
        let along = 1.5*distance(p,p0).max(distance(p,p1));
        // (a point of a face's chart off the tool, past a trim or hidden by another operand)
        let off = self.tool.value(p).abs();
        if off-1e-6 > along { return (clear(),1) }
        let speed = norm(self.screw.velocity(p));
        let (mut times,mut reads) = (Vec::new(),0);
        let mut asked: Vec<[f64;2]> = b.times.iter().rev().copied().collect();
        while let Some([t0,t1]) = asked.pop() {
            let t = 0.5*(t0+t1);
            reads += 1;
            if reads > most { return (Read::Spent,reads) }
            let Ok(pose) = family.at(t) else { continue };
            let Some(far) = self.stands_off(p,[t0,t1]) else { return (clear(),reads) };
            if far > along { continue }
            let q = pose.point(p);
            let Some(middle) = (ask.clear)(q,q) else { return (clear(),reads) };
            if off < 1e-6 && middle <= 0. && (ask.inside)(q) { return (Read::Met(u,p,t),reads) }
            if speed*(t1-t0) > along && (middle > along || far < -TOUCHING) { asked.extend([[t,t1],[t0,t]]) }
            else { times.push([t0,t1]) }
        }
        (if times.is_empty() || 2*b.parts >= FINER { clear() } else {
            Read::Left(vec![Between {us:[u0,u],ends:[p0,p],times:times.clone(),parts:2*b.parts,..*b},
                Between {us:[u,u1],ends:[p,p1],times,parts:2*b.parts,..*b}])
        },reads)
    }

    /// Sample each face's rings at its stations, and walk the stretch that reaches the blank from
    /// its first point to `MARGIN` rings past its last each way: S2 asked of every ring and of the
    /// stretch, and the walk's own end (a double point, a jump at a corner) refused as S1.
    fn pass(&self,stations: Vec<Vec<f64>>,sides: Option<&Sides>) -> Result<Pass,Failure> {
        let (ask,screw,family) = (self.ask,&self.screw,self.contacts.motion());
        let pieces = &self.pieces;
        let outward = |p: V,n: V| outward(self.tool,p,n);
        // where each ring's roots are, and whether each one's path enters the blank: on every core
        let rings: Vec<Vec<Ring>> = crate::util::par::indices(pieces.len(),|k| stations[k].iter().map(|&u|
            self.ring_at(k,u)).collect());
        // a revolution's face joined smoothly to a flat disc the motion keeps in its own plane (a
        // bull-nose's round to its flat end): its ring at the join is in contact all round, its
        // normals the flat's, and the characteristic runs on from the flat's line across it at the
        // line's two ends, which lie on the disc's rim, the join (#684 O)
        // (and a face's ring at an apex on the tool's axis, #721 G5: a point, where every normal of the
        // cone round it is the tool's, read as the roots the rings beside it come to there,
        // `apex_roots`, which the walk turns between, `Junction::Apex`)
        let mut rings = rings;
        let rooted = |position: V,normal: V,spread: f64| Root {position,normal,spread,reach:entering(self.tool,family,screw,ask,position)};
        for (k,junctions) in self.junctions.ends.iter().enumerate() { for (end,junction) in junctions.iter().enumerate() {
            let Some((at,_)) = entered(&stations,k,end as f64) else { continue };
            match (&pieces[k],junction) {
                (Piece::Face(..),Junction::Flat(l)) => {
                    let Piece::Flat(Flat {line:Ok(ends),normal,..}) = &pieces[*l] else { continue };
                    if !matches!(&rings[k][at],Ring::Degenerate(Unrooted::AllRound)) { continue }
                    rings[k][at] = Ring::Roots(ends.iter().map(|&p| rooted(p,*normal,1.)).collect());
                }
                (Piece::Face(_,surface),Junction::Apex) => rings[k][at] = match apex_roots(surface,end as f64,self.motion,self.tolerance,&outward) {
                    Ok(found) => Ring::Roots(found.into_iter().map(|(p,n,spread)| rooted(p,n,spread)).collect()),
                    Err(why) => Ring::Degenerate(why),
                },
                _ => {}
            }
        } }
        let (stations,rings) = self.met_between(stations,rings)?;
        // S2, ring by ring: two roots of one ring in the blank are two sheets over one station, but
        // where the walk runs from the one across a flat face to the other (asked once it is walked)
        let mut doubled: Vec<(usize,usize,[usize;2])> = Vec::new();
        for (k,face) in rings.iter().enumerate() { for (i,ring) in face.iter().enumerate() {
            let Ring::Roots(roots) = ring else { continue };
            let reaching: Vec<usize> = (0..roots.len()).filter(|&j| roots[j].reach.is_some()).collect();
            // (asked once the walk has run: two stretches parted at a concave corner may hold one each)
            if reaching.len() > 1 { doubled.push((k,i,[reaching[0],reaching[1]])); }
        } }
        let reaching: Vec<(usize,usize,usize)> = rings.iter().enumerate().flat_map(|(k,face)| face.iter().enumerate()
            .flat_map(move |(i,ring)| match ring { Ring::Roots(roots) => roots.iter().enumerate()
                .filter(|(_,r)| r.reach.is_some()).map(|(j,_)| (k,i,j)).collect::<Vec<_>>(),_ => Vec::new() })).collect();
        // each ring in contact all round under a turn (#684 X): which way on from each of its ends is
        // the boundary's (the coarse pass's, read again by the fine), the root that way, and the
        // branch the other way, which the ring trims and the walk does not begin on
        let sides = match sides { Some(sides) => sides.clone(),None => self.sides(&stations,&rings) };
        let (arms,trimmed) = self.arms(&stations,&rings,&sides);
        let cut = |x: &(usize,usize,usize)| trimmed.iter().any(|(_,walked)| walked.contains(x));
        let Some(&seed) = reaching.iter().find(|x| !cut(x)) else {
            return Err((Row::Reach,UNREACHED.into(),None))
        };
        let root = |x| root(&rings,x);
        // the walk each way from the seed, to MARGIN rings past the last that reaches; or round to
        // where it began, the seed or a root the walk the other way took (`met`), where the
        // characteristic closes on itself (#684 W): the step onto it is the walk's last, and how many
        // of `met` the loop keeps is given
        // (and whether it ended at a concave corner, where the stretch ends, #721 F1d)
        type Walked = (Vec<(usize,usize,usize)>,Vec<([(usize,usize,usize);2],Crossed)>,Option<usize>,bool);
        let walk = |seed: (usize,usize,usize),dir: isize,met: &[(usize,usize,usize)]| -> Result<Walked,Failure> {
            let (mut out,mut sharp) = (Vec::new(),Vec::new());
            let (mut at,mut dir) = (seed,dir);
            let mut since = 0;
            loop {
                let taken = self.step(&stations,&rings,at,dir,&arms);
                if let Step::Sharp(next,_,crossed) = taken { sharp.push(([at,next],crossed)) }
                match taken {
                    Step::Next(next,d) | Step::Sharp(next,d,_) => {
                        if next == seed { return Ok((out,sharp,Some(0),false)) }
                        if let Some(m) = met.iter().position(|&x| x == next) { return Ok((out,sharp,Some(m+1),false)) }
                        let duplicate = next.0 != at.0;
                        out.push(next);
                        at = next; dir = d;
                        if duplicate { continue }
                        if root(at).reach.is_some() { since = 0 } else { since += 1 }
                        if since == MARGIN { return Ok((out,sharp,None,false)) }
                    }
                    Step::Concave => return Ok((out,sharp,None,true)),
                    Step::End(why) => {
                        let last = out.iter().rev().chain(std::iter::once(&seed)).find(|&&x| root(x).reach.is_some()).copied().unwrap_or(seed);
                        return Err((Row::Regular,format!("the characteristic on {} {why} within {MARGIN} rings of the blank",
                            pieces[at.0].named()),witness(family,root(last).reach,root(last).position)))
                    }
                }
            }
        };
        // back first: where it comes round to the seed, the loop is the seed, what it took the other
        // way round, and the seed again, closing it; else ahead, which comes round onto the roots
        // back took where the loop leaves the blank for fewer rings than the two margins together,
        // and the loop is the seed, ahead's, those of back's it reached the other way round, and the
        // seed again
        let (back,mut sharp,closed,back_concave) = walk(seed,-1,&[])?;
        let (order,closed,ends) = if closed.is_some() {
            (std::iter::once(seed).chain(back.into_iter().rev()).chain(std::iter::once(seed)).collect::<Vec<_>>(),true,[false;2])
        } else {
            let (ahead,sharp_ahead,met,ahead_concave) = walk(seed,1,&back)?;
            sharp.extend(sharp_ahead);
            match met {
                Some(m) => (std::iter::once(seed).chain(ahead).chain(back[..m].iter().rev().copied())
                    .chain(std::iter::once(seed)).collect(),true,[false;2]),
                None => (back.into_iter().rev().chain(std::iter::once(seed)).chain(ahead).collect(),false,[back_concave,ahead_concave]),
            }
        };
        let mut concave = ends.contains(&true);
        // where a stretch ends at a concave corner, the roots in the blank no stretch holds yet begin
        // others, each walked both ways from its first, each ending at a concave corner or past the
        // blank (#721 F1d)
        let stood = |x: &(usize,usize,usize),sharp: &[([(usize,usize,usize);2],Crossed)]| sharp.iter().any(|&([a,_],crossed)| {
            let of = match crossed {
                Crossed::Fan(fan) => x.0 == fan,
                // All incident fan roots at this vertex belong to the same normal-cone
                // crossing, including a rim whose cap-normal root was not stepped onto.
                Crossed::Vertex(key) => self.junctions.vertices[x.0].contains(&Some(key)),
            };
            of && distance(root(*x).position,root(a).position) <= 1e-7*self.scale
        });
        let mut others: Vec<Stretch> = Vec::new();
        while concave {
            let held = |x: &(usize,usize,usize)| order.contains(x) || stood(x,&sharp)
                || others.iter().any(|(o,s,_)| o.contains(x) || stood(x,s));
            let Some(&next) = reaching.iter().find(|x| !held(x) && !cut(x)) else { break };
            let (back,mut steps,met,back_concave) = walk(next,-1,&[])?;
            let (ahead,more,_,ahead_concave) = if met.is_some() { (Vec::new(),Vec::new(),None,false) } else { walk(next,1,&back)? };
            steps.extend(more);
            if !(back_concave || ahead_concave) || met.is_some() { concave = false }
            others.push((back.into_iter().rev().chain(std::iter::once(next)).chain(ahead).collect(),steps,[back_concave,ahead_concave]));
        }
        // S2: a ring's two roots in the blank both on the walk, a flat face's line or a ring in contact
        // all round between them (#684 X), or either on a branch such a ring trims
        let apart = |x: (usize,usize,usize),y: (usize,usize,usize)| others.iter().map(|(o,..)| o).chain(std::iter::once(&order))
            .any(|o| o.contains(&x) && !o.contains(&y));
        for &(k,i,[a,b]) in &doubled {
            let (x,y) = (order.iter().position(|&w| w == (k,i,a)),order.iter().position(|&w| w == (k,i,b)));
            // (or an apex it turns at, the step between its ring's two roots there, #721 G5)
            let across = match (x,y) { (Some(x),Some(y)) => order[x.min(y)..x.max(y)].iter()
                .any(|w| matches!(pieces[w.0],Piece::Flat(_) | Piece::Round(_)))
                || order[x.min(y)..=x.max(y)].windows(2).any(|w| turns(w[0],w[1])),_ => cut(&(k,i,a)) || cut(&(k,i,b)) }
                // (two stretches parted at a concave corner, one point each)
                || apart((k,i,a),(k,i,b));
            if !across {
                let r = root((k,i,b));
                return Err((Row::Once,format!("both of a ring's characteristic points on {} reach the blank",pieces[k].named()),
                    witness(family,r.reach,r.position)))
            }
        }
        // S2: every ring point that reaches the blank is on this one stretch, but a root of a fan
        // the walk stepped straight across where it stands at one point, that point (#684 V)
        if let Some(&other) = reaching.iter().find(|x| !order.contains(x) && !stood(x,&sharp) && !cut(x)
            && !others.iter().any(|(o,s,_)| o.contains(x) || stood(x,s))) {
            return Err((Row::Once,format!("the characteristic reaches the blank in more than one stretch (again on {})",
                pieces[other.0].named()),witness(family,root(other).reach,root(other).position)))
        }
        // S2: what the rings in contact all round trim lies within what they sweep (#684 X)
        self.under(&order,&rings,&trimmed)?;
        Ok(Pass {stations,rings,order,sharp,closed,sides,concave:ends,others})
    }
}

impl Characteristic {
    /// Walk the characteristic of `contacts`' tool under its screw through the blank `ask.inside`
    /// reads, or refuse with the row it fails. A coarse pass, `rows` rings along every face, finds
    /// the stretch that reaches the blank; a fine pass then samples that stretch alone `rows` times
    /// across the reach, so the rows are asked as finely whether the reach is a whole face or a
    /// sliver of a large one.
    pub fn walk(contacts: &Sweep,ask: &Ask) -> Result<Characteristic,Failure> {
        let family = contacts.motion();
        let screw = twist_of(family).ok_or((Row::Motion,NO_TWIST.to_string(),None))?;
        let motion = family.at(ask.roll[0]).map_err(|e| (Row::Motion,e.msg,None))?;
        let tool = contacts.source_material();
        let scale = contacts.patches().iter().filter_map(|s| s.at(0.,0.).ok()).map(|s| norm(s.position)).fold(1_f64,f64::max);
        let tolerance = ask.root_tolerance*scale;
        // how fast the tool's points move, what a contact equation's size is read against
        let speed = contacts.patches().iter().filter_map(|s| s.at(0.5,0.5).ok()).map(|s| norm(motion.velocity(s.position)))
            .fold(0_f64,f64::max).max(f64::MIN_POSITIVE);
        let enters = |p: V| entering(tool,family,&screw,ask,p);
        // a revolution's faces, then the convex corners where two of them meet: a corner's fan is
        // walked where the characteristic jumps across it; then a prism's sides and corners, read
        // along their rulings (#684 M)
        // (a flat face the motion keeps in its own plane walked across its line, #684 O)
        let mut pieces: Vec<Piece> = Vec::new();
        for (k,s) in contacts.patches().iter().enumerate() {
            let Some(s) = s.revolved() else { continue };
            match revolved_flat(k,s,tool,motion,&screw,speed) {
                Some(flat) => {
                    let [v0,v1] = s.domain()[1];
                    unread_clear(&flat,&|u,v| s.at(u,v0+(v1-v0)*v).ok().map(|p| p.position),&enters,family)?;
                    pieces.push(Piece::Flat(flat));
                }
                None => pieces.push(Piece::Face(k,s.clone())),
            }
        }
        let flats: Vec<usize> = pieces.iter().filter_map(|p| match p { Piece::Flat(f) => Some(f.patch),_ => None }).collect();
        pieces.extend(corners(contacts,tool,motion,&flats).into_iter().map(Piece::Corner));
        pieces.extend(prism(contacts,tool,motion,&screw,speed,ask.caps,&enters)?);
        // the rings in contact all round under a turn about an axis the tool's meets (#684 X)
        let found = rounds(&pieces,motion,&screw,tool,scale);
        pieces.extend(found.into_iter().map(Piece::Round));
        // whether the turn's axis meets a revolved face's own (#684 X)
        let junctions = Junctions::new(contacts,&pieces,tolerance);
        let walker = Walker {contacts,pieces,junctions,ask,screw,motion,tool,scale,tolerance};
        let pieces = &walker.pieces;
        let n = ask.rows;
        // a slide along the tool's own axis: its ring of greatest radius in contact all round, the
        // characteristic that ring alone, closed on itself (#684 X)
        if let Some(found) = along_axis(contacts,pieces,&screw,motion,ask,scale,tolerance) { return found }
        // S1 of a prism: no ruling in contact all along it where its path enters the blank
        rulings(pieces,n,motion,&enters,family)?;
        let cut = |k: usize,stations: Vec<f64>| cut_at(&walker.junctions.along[k],stations);
        let coarse = walker.pass((0..pieces.len()).map(|k| cut(k,crossed(&pieces[k],(0..=n).map(|i| i as f64/n as f64).collect())))
            .collect(),None)?;
        let mut samples = coarse.samples();
        let reached = coarse.order.iter().filter(|&&x| coarse.root(x).reach.is_some()).count();
        // (every stretch's rings, where it parts at concave corners)
        let walked: Vec<&Vec<(usize,usize,usize)>> = std::iter::once(&coarse.order).chain(coarse.others.iter().map(|(o,..)| o)).collect();
        let fine = if reached >= n { coarse } else {
            // the stretch walked, each face's part widened a coarse ring, sampled about `rows` times
            // across the reach (never more coarsely than the coarse pass)
            let along = |a: (usize,usize,usize),b: (usize,usize,usize)| distance(coarse.root(a).position,coarse.root(b).position);
            let reach_length: f64 = walked.iter().flat_map(|o| o.windows(2)).filter(|w| coarse.root(w[0]).reach.is_some() || coarse.root(w[1]).reach.is_some())
                .map(|w| along(w[0],w[1])).sum();
            let step = (reach_length/n as f64).max(1e-12);
            let mut windows: Vec<Option<[f64;2]>> = vec![None;pieces.len()];
            let mut lengths = vec![0.;pieces.len()];
            for order in &walked { for (w,&(k,i,_)) in order.iter().enumerate() {
                let u = coarse.stations[k][i];
                let window = windows[k].get_or_insert([u,u]);
                window[0] = window[0].min(u); window[1] = window[1].max(u);
                if w > 0 && order[w-1].0 == k { lengths[k] += along(order[w-1],order[w]); }
            } }
            let stations = windows.iter().zip(&lengths).map(|(window,&length)| match *window {
                None => Vec::new(),
                Some([lo,hi]) => {
                    let widen = 1./n as f64;
                    let (lo,hi) = (if lo == 0. { 0. } else { (lo-widen).max(0.) },if hi == 1. { 1. } else { (hi+widen).min(1.) });
                    let count = ((length/step).ceil() as usize).max(((hi-lo)*n as f64).round() as usize).max(2);
                    (0..=count).map(|i| lo+(hi-lo)*i as f64/count as f64).collect()
                }
            }).enumerate().map(|(k,stations)| cut(k,crossed(&pieces[k],stations))).collect();
            let fine = walker.pass(stations,Some(&coarse.sides))?;
            samples += fine.samples();
            fine
        };
        let Pass {stations,rings,order,sharp: stepped,closed,concave,others,..} = fine;
        // each stretch's nodes, read off its roots, and the rows asked of it
        let stretch = |mut order: Vec<(usize,usize,usize)>,stepped: Vec<([(usize,usize,usize);2],Crossed)>,closed: bool,concave: [bool;2]|
            -> Result<Characteristic,Failure> {
        // S1: no ring the walk passes is in contact all round between its stations
        stationary(pieces,&stations,&order,motion,family,&screw,ask)?;
        let root = |x| root(&rings,x);
        let seed = *order.iter().find(|&&x| root(x).reach.is_some()).expect("a pass reaches");
        // a loop begun at a root within one piece's stretch (the root before it on the same piece),
        // on no fan, so that it neither starts on a crossing nor at a fan the nodes below drop
        if closed {
            let cycle = &order[..order.len()-1];
            let within = |r: usize| !pieces[cycle[r].0].fan() && cycle[(r+cycle.len()-1)%cycle.len()].0 == cycle[r].0;
            if let Some(r) = (0..cycle.len()).find(|&r| within(r)) {
                order = cycle[r..].iter().chain(&cycle[..=r]).copied().collect();
            }
        }
        // the nodes, a crossing's second point dropped (its station starts the next step). A step
        // straight across a convex corner whose fan stands at one point (`Step::Sharp`) is that fan
        // walked in no steps: a node of the fan at the point the walk stands at, which the rule
        // below for a fan standing at one point drops, creasing the node before it (#684 V). Such a
        // step is never the walk's last (a crossing does not count toward its margin), so the fan
        // stands between two faces' nodes, where the rule drops it
        let mut nodes: Vec<Node> = Vec::new();
        let mut from = None;
        for (w,&x) in order.iter().enumerate() {
            let (k,i,_) = x;
            let u = stations[k][i];
            let r = root(x);
            // the walk turning at an apex, from its ring's one root to the other at the same point:
            // the apex once, a crease, the step on starting there (#721 G5)
            if w > 0 && turns(order[w-1],x) {
                if let Some(last) = nodes.last_mut() { last.crease = Some(Crease::Apex) }
                continue
            }
            if let Some(&(_,crossed)) = stepped.iter().find(|(pair,_)| w > 0 && (*pair == [order[w-1],x] || *pair == [x,order[w-1]])) {
                match crossed {
                    Crossed::Fan(fan) => if let Some(&last) = nodes.last() { nodes.push(Node {patch:fan,sharp:None,crease:None,..last}) },
                    Crossed::Vertex(_) => if let Some(last) = nodes.last_mut() { last.crease = Some(Crease::Vertex) },
                }
            }
            if w > 0 && order[w-1].0 != k && nodes.last().is_some_and(|m: &Node| distance(m.position,r.position) <= 1e-7*scale) {
                // a crossing straight from one face to the next where they meet at an angle with no
                // fan between, a concave corner: the sheet is creased there (#721 F1d)
                if let Some(last) = nodes.last_mut() {
                    let face = |p: &Piece| matches!(p,Piece::Face(..) | Piece::Ruled(Ruled {ruling:Ruling::Side {..},..}));
                    if face(&pieces[last.patch]) && face(&pieces[k]) && dot(last.normal,r.normal).clamp(-1.,1.).dacos() > LEAST_TURN {
                        last.crease = Some(Crease::Concave)
                    }
                }
                // Several pieces can meet at one vertex. Each crossing replaces the
                // pending start with the latest chart's station; the vertex stays one node.
                from = Some(u); continue
            }
            let start = from.take().unwrap_or_else(|| nodes.last().map_or(u,|m| m.u));
            nodes.push(Node {patch:k,u,from:start,position:r.position,normal:r.normal,reach:r.reach,sharp:None,crease:None});
        }
        // a fan the walk runs round that stands at one point, from the node it runs onto it at to
        // its last: there the fan's edge runs along that point's velocity, every normal between its
        // faces is in contact at it, and the sweep has a sharp edge along its path (as where a lined
        // side's ruling under a turn, in a plane through the axis, meets a rim square to that plane,
        // or where the walk steps straight across a corner, above). Between two faces' nodes it is
        // that point, a crease (#684 V): its nodes are dropped, the node it runs onto it at marked. At
        // the walk's end, among its last `MARGIN` rings past the blank, it is where the walk ends:
        // its nodes are that point once, the face's beside it. (S1: one at the end that reaches the
        // blank, which the margin leaves none, is refused.)
        let mut w = 0;
        while w < nodes.len() {
            let k = nodes[w].patch;
            if !pieces[k].fan() { w += 1; continue }
            let onto = w;
            while w+1 < nodes.len() && nodes[w+1].patch == k { w += 1 }
            let start = onto.saturating_sub(1);
            let run = &nodes[start..=w];
            if !(run.len() > 1 && run.iter().all(|m| distance(m.position,run[0].position) <= 1e-7*scale)) { w += 1; continue }
            let between = onto > 0 && w+1 < nodes.len();
            if let (false,Some(at)) = (between,run.iter().find_map(|m| witness(family,m.reach,m.position))) {
                return Err((Row::Regular,format!("the characteristic on {} stands at one point all round its fan at the end \
                    of the walk, in the blank: the sweep has a sharp edge along that point's path, which the class builds only \
                    between two faces",pieces[k].named()),Some(at)))
            }
            if between {
                nodes.drain(onto..=w);
                nodes[start].sharp = Some(k);
                w = onto;
            } else if onto > 0 {
                nodes.truncate(onto);
            } else {
                // the walk starts on the fan: one node at its point, the face's after it as the
                // crossing's dropped point would have been, its station where that face's step starts
                let mut first = nodes[w];
                let next = nodes.get(w+1).copied();
                if let Some(next) = next { first = Node {patch:next.patch,u:next.from,from:next.from,..first} }
                nodes.splice(0..=w,std::iter::once(first));
                w = 1;
            }
        }
        if nodes.len() < 2 {
            return Err((Row::Regular,format!("the characteristic stands at one point, on {}: the sweep is that point's \
                path, no sheet",pieces[nodes[0].patch].named()),witness(family,root(seed).reach,root(seed).position)))
        }
        // a characteristic closed on itself (#684 W), its last node its first: begun again at a crease,
        // so that the sheet's first and last rows, one curve, meet where it has a sharp edge and is
        // cut and its fit creased anyway. One with no crease would close smoothly on itself, and one
        // turned a whole turn would close round the turn too, a sheet with no edge: refused by name.
        // The node begun again at is the loop's first and last: its crease is carried on the first
        if closed {
            let at = witness(family,root(seed).reach,root(seed).position);
            if contacts.whole() {
                return Err((Row::Regular,format!("the characteristic closes on itself through {} under a whole turn: \
                    the sheet would close both ways, a ring with no edge, {WHOLE_LOOP}",pieces[seed.0].named()),at))
            }
            let n = nodes.len()-1;
            let Some(&w) = creases(&nodes,pieces).first() else {
                return Err((Row::Regular,format!("the characteristic closes on itself through {} with no crease, {SMOOTH_LOOP}",
                    pieces[seed.0].named()),at))
            };
            nodes = nodes[w..=n].iter().chain(&nodes[1..=w]).copied().collect();
            nodes[n].sharp = None;
        }
        let (first,last) = if closed { (0,nodes.len()-1) } else {
            (nodes.iter().position(|m| m.reach.is_some()).expect("the seed reaches"),
             nodes.iter().rposition(|m| m.reach.is_some()).expect("the seed reaches"))
        };
        // S1: no ring within the reach and its margin is about to lose its two roots
        for x in &order {
            let r = root(*x);
            if r.spread < LEAST_SPREAD {
                return Err((Row::Regular,format!("the characteristic on {} turns back on a ring (its two points {:.1e} \
                    apart in angle)",pieces[x.0].named(),r.spread),witness(family,r.reach,r.position).or_else(|| witness(family,root(seed).reach,root(seed).position))))
            }
        }
        // S3: the characteristic is nowhere along the screw's velocity, where its sweep would fold.
        // Read at each node from the piece it stands on, in closed form (`Piece::edgewise`, #1119): on
        // a face its sign is `F″`'s, the tool at the instants beside holding the point off it or
        // over it, so a node past a fold is refused by itself, however the walk came to it.
        let mut least = f64::INFINITY;
        let creased = creases(&nodes,pieces);
        for w in first.max(1)..=last.min(nodes.len()-2) {
            // where the walk runs onto or off a flat face, or straight across a convex corner, the
            // sweep has a sharp edge, its normal turned there from the one face's to the other's,
            // whose sides are read either side (#684 O, V)
            if creased.contains(&w) { continue }
            // at a ring in contact all round's ends the characteristic turns along the motion's path,
            // the edge of the zone the ring sweeps, which is no fold (#684 X)
            let round = |w: usize| matches!(pieces[nodes[w].patch],Piece::Round(_));
            if round(w-1) != round(w) || round(w) != round(w+1) { continue }
            let factor = pieces[nodes[w].patch].edgewise(&nodes[w],&screw).ok_or_else(|| (Row::Regular,
                format!("the characteristic on {} has no tangent read",pieces[nodes[w].patch].named()),witness(family,nodes[w].reach,nodes[w].position)))?;
            if !(factor >= ask.least_factor) {
                let at = witness(family,nodes[w].reach.or(nodes[w-1].reach),nodes[w].position);
                return Err((Row::Edgewise,format!("the characteristic on {} runs along the screw's path, where its sweep folds: \
                    the sweep's area factor is {factor:.3e}{}",pieces[nodes[w].patch].named(),if factor < 0. { " and has turned its sign" } else { "" }),at))
            }
            least = least.min(factor);
        }
        let found = Characteristic {screw,nodes,reach:[first,last],least_factor:least,samples,whole:contacts.whole(),closed,
            others:Vec::new(),concave,pieces:walker.pieces.clone(),tool:contacts.tool.material.clone(),motion,tolerance};
        // S4: its section square to the axis is simple
        found.simple(family)?;
        Ok(found)
        };
        let mut found = stretch(order,stepped,closed,concave)?;
        found.others = others.into_iter().map(|(order,stepped,ends)| stretch(order,stepped,false,ends)).collect::<Result<_,_>>()?;
        Ok(found)
    }

    /// The point of the characteristic at `s` (0 to `nodes.len() - 1`) on the tool, and its normal.
    pub fn at(&self,s: f64) -> Result<(V,V),KernelError> {
        let last = self.nodes.len()-1;
        let s = s.clamp(0.,last as f64);
        let j = (s.ceil() as usize).max(1).min(last);
        let f = s-(j-1) as f64;
        let (a,b) = (&self.nodes[j-1],&self.nodes[j]);
        if f <= 0. { return Ok((a.position,a.normal)) }
        if f >= 1. { return Ok((b.position,b.normal)) }
        // a stretch whose ends are one point is that point: a closed face's seam, where the walk
        // steps from its last station to its first, which no station between stands for
        if distance(a.position,b.position) <= self.tolerance { return Ok(if f < 0.5 { (a.position,a.normal) } else { (b.position,b.normal) }) }
        let u = b.from+(b.u-b.from)*f;
        // the root nearest the chord between the two nodes: labels may change where a ring's
        // amplitude turns, positions do not jump
        let guess = crate::util::space::lerp(a.position,b.position,f);
        let Ring::Roots(roots) = ring(&self.pieces[b.patch],u,self.motion,self.tolerance,&|p,n| outward(&*self.tool,p,n),&|_| None) else {
            return Err(KernelError::failed(format!("the characteristic on {} has no regular ring at {u:.6}",self.pieces[b.patch].named())))
        };
        roots.iter().min_by(|x,y| distance(x.position,guess).total_cmp(&distance(y.position,guess)))
            .map(|r| (r.position,r.normal)).ok_or_else(|| KernelError::failed(format!("the characteristic on {} has no point at {u:.6}",self.pieces[b.patch].named())))
    }

    /// The convex corners whose fans the characteristic runs round, each as a message names it.
    pub fn fans(&self) -> Vec<String> { self.walked_named(Piece::fan) }

    /// The pieces `keep` picks whose stretches the characteristic walks, each once in a row and as a
    /// message names it.
    fn walked_named(&self,keep: impl Fn(&Piece) -> bool) -> Vec<String> {
        self.named_once(self.walked().iter().map(|m| m.patch).filter(|&k| keep(&self.pieces[k])))
    }

    /// The lined sides whose ruling in contact all along it the characteristic runs along (#684 AF),
    /// each as a message names it.
    pub fn lined(&self) -> Vec<String> { self.walked_named(|p| p.lined().is_some()) }

    /// The flat faces the motion keeps in their own planes that the characteristic runs across
    /// (#684 O), each as a message names it.
    pub fn flats(&self) -> Vec<String> { self.walked_named(|p| matches!(p,Piece::Flat(_))) }

    /// Where the characteristic is one ring all round under a slide (or a screw) along the tool's own
    /// axis (`along_axis`, #684 X): the ring's centre, the axis and its radius. Its sheet is the cylinder
    /// of that radius about the axis, written exactly.
    pub fn cylinder(&self) -> Option<(V,V,f64)> {
        let Piece::Round(Round {of:None,ring,..}) = &self.pieces[self.nodes.first()?.patch] else { return None };
        Some((ring.center,ring.axis,ring.radius))
    }

    /// The rings in contact all round that the characteristic runs round (#684 X), each as a message
    /// names it.
    pub fn rounds(&self) -> Vec<String> { self.walked_named(|p| matches!(p,Piece::Round(_))) }

    /// The nodes each of which ends a stretch of the walk on its piece: all of them, but a closed
    /// characteristic's first, which is its last (#684 W).
    fn walked(&self) -> &[Node] { if self.closed { &self.nodes[1..] } else { &self.nodes } }

    /// Where along the characteristic (`s`, a node's) it runs onto or off a flat face the motion
    /// keeps in its own plane (#684 O), or from one face to the next across a convex corner whose
    /// fan stands at one point (#684 V): the sweep has a sharp edge along that point's path, between
    /// the strip the flat sweeps in its plane and the face beside it, or between the two faces'
    /// sheets, so the sheet is creased there and cut into faces.
    pub fn creases(&self) -> Vec<f64> { creases(&self.nodes,&self.pieces).into_iter().map(|w| w as f64).collect() }

    /// The convex corners, rims and creases of the tool whose fans stand at one point where the
    /// characteristic passes them, the sheet creased along that point's path (#684 V), each as a
    /// message names it.
    pub fn sharp(&self) -> Vec<String> { self.named_once(self.nodes.iter().filter_map(|m| m.sharp)) }

    /// Whether the characteristic crosses a concave corner whose faces' points meet there, the sheet
    /// creased along that point's path (`Crease::Concave`, #721 F1d).
    pub fn concave(&self) -> bool { self.nodes.iter().any(|m| m.crease == Some(Crease::Concave)) }

    /// The faces at whose apex on the tool's axis the characteristic turns, the sheet creased along
    /// the apex's path (`Crease::Apex`, #721 G5), each as a message names it.
    pub fn apexes(&self) -> Vec<String> { self.creased(Crease::Apex) }

    /// The fans from which the characteristic goes round a vertex of the prism onto another's, the
    /// sheet creased along the vertex's path (`Crease::Vertex`, #721 G1), each as a message names it.
    pub fn vertices(&self) -> Vec<String> { self.creased(Crease::Vertex) }

    /// The pieces of the nodes creased for `why`, each once in a row and as a message names it.
    fn creased(&self,why: Crease) -> Vec<String> { self.named_once(self.nodes.iter().filter(|m| m.crease == Some(why)).map(|m| m.patch)) }

    /// The pieces `walked` names, each once in a row and as a message names it.
    fn named_once(&self,walked: impl Iterator<Item=usize>) -> Vec<String> {
        let mut walked: Vec<usize> = walked.collect();
        walked.dedup();
        walked.into_iter().map(|k| self.pieces[k].named()).collect()
    }

    /// Whether the stretch from node `w − 1` to node `w` runs round a convex corner's fan (it lies
    /// on the later node's piece).
    pub(crate) fn on_fan(&self,w: usize) -> bool { self.pieces[self.nodes[w].patch].fan() }

    /// Where along the characteristic (`s`, as `at` reads it) it runs onto or off a convex
    /// corner's fan, in order: a fan is the stretch between a face's last node and its own last.
    pub(crate) fn fan_ends(&self) -> Vec<f64> {
        (1..self.nodes.len()).filter(|&w| self.on_fan(w-1) != self.on_fan(w)).map(|w| (w-1) as f64).collect()
    }

    /// How far the normal turns over the fan whose end `fan_ends` gives at `s`: between that end
    /// and the fan's other (the walk's own end, where it starts or ends on the fan).
    pub(crate) fn fan_turn(&self,s: f64) -> f64 {
        let ends = self.fan_ends();
        let Some(k) = ends.iter().position(|&e| e == s) else { return 0. };
        // a fan runs from an end onto it to the next end off it
        let onto = |e: f64| self.on_fan(e as usize+1);
        let other = if onto(s) { ends.get(k+1).copied().unwrap_or((self.nodes.len()-1) as f64) }
            else { k.checked_sub(1).map_or(0.,|j| ends[j]) };
        dot(self.nodes[s as usize].normal,self.nodes[other as usize].normal).clamp(-1.,1.).dacos()
    }

    /// Which motion it is, as a report says it: a screw, a slide, a turn or a whole turn.
    pub fn kind(&self) -> &'static str { if self.whole { "a whole turn" } else { self.screw.kind() } }

    /// How each point's path through the blank was read, as a report says it.
    pub fn path_reading(&self) -> &'static str {
        if self.screw.is_slide() { "read in 360 steps" } else { "a degree of turn apart" }
    }

    /// The point at `s` carried along its path to `station` (`Screw::station`), and its normal
    /// turned with it: the sheet's section there, which is as smooth as the sheet is. (The
    /// characteristic itself is not: where the tool's profile changes curvature its direction
    /// jumps, by a step along the motion's path, which the sweep does not see.)
    pub(crate) fn on_section(&self,s: f64,station: f64) -> Result<(V,V),KernelError> {
        let (p,n) = self.at(s)?;
        let t = self.screw.time_to_station(p,station,0.);
        Ok((self.screw.carry(p,t),self.screw.turn(n,t)))
    }

    /// S4: the reach's section does not cross itself (a closed characteristic's read as a closed
    /// polygon, #684 W). The sheet is the same at every station but turned and raised (a screw's),
    /// raised (a slide's) or turned (a turn's), so two of its points meet exactly where two points
    /// of one section do. A turn's section is read in its half-plane, by radius and height.
    fn simple(&self,family: &Trajectory) -> Result<(),Failure> {
        let [first,last] = self.reach;
        let station = self.screw.station(self.nodes[first].position);
        let points: Vec<V> = (first..=last).map(|w| self.on_section(w as f64,station).map(|(p,_)| p)).collect::<Result<_,_>>()
            .map_err(|m| (Row::Motion,m.msg,None))?;
        let crate::geom::Frame {x:e1,y:e2,..} = crate::geom::Frame::about([0.;3],self.screw.axis);
        let flat: Vec<[f64;2]> = points.iter().map(|&p| if self.screw.is_turn() { [self.screw.radius(p),self.screw.height(p)] }
            else { [dot(p,e1),dot(p,e2)] }).collect();
        // (a closed characteristic's section a closed polygon, its last point its first: its first
        // and last segments neighbours, #684 W)
        if let Some((i,j)) = crossing_of(&flat,self.closed) {
            let p: V = std::array::from_fn(|k| 0.5*(points[i][k]+points[i+1][k]));
            let at = witness(family,self.nodes[i+first].reach,self.nodes[i+first].position);
            let within = if self.screw.is_turn() { "where its section in a half-plane through the axis" }
                else if self.screw.is_slide() { "where its section square to the slide" } else { "within a lead: its section square to the axis" };
            return Err((Row::Lead,format!("the sweep crosses itself {within} meets itself between the characteristic's \
                points {i} and {j}"),at.or(Some(p))))
        }
        Ok(())
    }
}

/// Whether the walk turns between `x` and `y`, one ring's two roots: at an apex on the tool's axis,
/// the only junction that steps from a root to another of the same ring (`Junction::Apex`, #721 G5).
fn turns(x: (usize,usize,usize),y: (usize,usize,usize)) -> bool { (x.0,x.1) == (y.0,y.1) && x != y }

/// The nodes at which the sweep is creased, in order: where the walk runs onto or off a flat face
/// the motion keeps in its own plane (#684 O), those `Node::sharp` marks, where it passes a fan
/// that stands at one point (#684 V), and those `Node::crease` marks (`Crease`): where it crosses a
/// concave corner whose faces' points meet (#721 F1d), turns at an apex on the tool's axis (#721
/// G5) or goes round a vertex of the prism (#721 G1).
fn creases(nodes: &[Node],pieces: &[Piece]) -> Vec<usize> {
    let flat = |w: usize| matches!(pieces[nodes[w].patch],Piece::Flat(_));
    (0..nodes.len()).filter(|&w| nodes[w].sharp.is_some() || nodes[w].crease.is_some() || (w+1 < nodes.len() && flat(w) != flat(w+1)))
        .collect()
}

/// S1 between the walk's stations: a ring in contact all round, every point of it on the
/// boundary, is where a characteristic branches. Under a turn about an axis that the tool's own
/// axis meets, the ring whose normals all pass through the point where they meet is one (found
/// before the walk and walked onto, `rounds`, #684 X: this row refuses one it missed); under a
/// slide square to the tool's axis, or a turn about one parallel to it, a ring whose normals all lie
/// along it, in a plane the motion keeps (a slide along the tool's axis touches only on such rings,
/// read whole by `along_axis`). Either way the
/// contact equation's amplitude turns right round as the walk passes it while its constant term
/// stays nought, and the roots it walks need not move, so a station need not fall on it: where
/// the amplitude turns more than a quarter turn between two of the walk's stations on a face, the
/// least of the ring's three coefficients between them is sought (`all_round`), and a ring found
/// in contact all round with a point whose path enters the blank is refused.
fn stationary(pieces: &[Piece],stations: &[Vec<f64>],order: &[(usize,usize,usize)],motion: Motion,family: &Trajectory,screw: &Screw,
    ask: &Ask) -> Result<(),Failure> {
    let coefficients = |k: usize,u: f64| pieces[k].coefficients(u,motion).ok();
    for w in order.windows(2) {
        let ((k,i,_),(l,j,_)) = (w[0],w[1]);
        if k != l || i == j { continue }
        let (u0,u1) = (stations[k][i],stations[k][j]);
        let (Some(x),Some(y)) = (coefficients(k,u0),coefficients(k,u1)) else { continue };
        let Some(u) = all_round(&pieces[k],motion,(u0,x),(u1,y)) else { continue };
        let entering = (0..64).filter_map(|m| pieces[k].around(u,m as f64/64.))
            .find_map(|p| reach(family,screw,p,ask).map(|t| (t,p)));
        if let Some((t,p)) = entering {
            return Err((Row::Regular,format!("a ring of {} is in contact all round, where the characteristic branches: \
                the tool's normals there all pass through the motion's axis, or all lie square to its slide",pieces[k].named()),
                witness(family,Some(t),p)))
        }
    }
    Ok(())
}

/// Under a slide along the tool's own axis (#684 X), the tool's characteristic, where every face of it
/// is a revolution about one line along the slide; else none. A screw about that line is read so too:
/// the turn carries each ring into itself, and each point's normal turns with it, so its contact is
/// the slide's alone. Each ring's normal makes the same
/// angle with the slide all round it, so a ring touches nowhere or, where its normal lies square to
/// the slide, all round: the walk finds no roots. The ring of greatest radius `R` is one, and it
/// sweeps the cylinder of that radius about the axis, every point of which is on the boundary where
/// the blank is swept within it. The characteristic is that ring alone, closed on itself (a
/// `Round`), and its sheet that cylinder, a tube, where two rows hold (each read from the faces'
/// points on the tool at `ROUND_READS` stations along each, as its samples):
///
/// - **S2.** The tool's shadow along the slide is its whole disc: the radii of its faces' points,
///   each stretch between two stations on one face covering at least what its ends' do, run from
///   its axis to `R` with no gap. The sweep is then every point within `R` the tool passes, and the
///   rings of lesser radius in contact all round (a cylinder's every ring, a torus's inner ring)
///   sweep cylinders within it. Where it is a ring, its least radius's ring sweeps a second wall.
/// - **E1.** The tool passes wholly through the blank's heights along the slide: every point of it
///   comes to them after the roll's start and leaves them before its end. Then every point of the
///   blank within `R` is passed by the tool point at its radius and angle, and none beyond `R` is.
///
/// What is removed is the blank within the cylinder, exactly.
fn along_axis(contacts: &Sweep,pieces: &[Piece],screw: &Screw,motion: Motion,ask: &Ask,size: f64,tolerance: f64)
    -> Option<Result<Characteristic,Failure>> {
    if screw.is_turn() { return None }
    let faces: Vec<&RevolvedSurface> = contacts.patches().iter().map(|s| s.revolved()).collect::<Option<_>>()?;
    let axis = faces.first()?.axis_direction();
    if norm(cross(axis,screw.axis)) > 1e-9 { return None }
    // a point of the tool's axis, the centre of a ring of its first face, and how far a point stands from it
    let centre = (0..=8).find_map(|i| faces[0].ring(i as f64/8.).ok())?.center;
    let off = |p: V| { let q = sub(p,centre); norm(sub(q,scale(axis,dot(q,axis)))) };
    if faces.iter().any(|s| norm(cross(s.axis_direction(),axis)) > 1e-9
        || (0..=8).filter_map(|i| s.ring(i as f64/8.).ok()).any(|r| off(r.center) > 1e-9*size)) { return None }
    // a screw turns the tool about its own axis as it slides, which moves no ring off itself: the
    // same sweep as the slide's (a drill fed as it turns)
    if !screw.is_slide() && off(screw.origin) > 1e-9*size { return None }
    let (family,tool) = (contacts.motion(),contacts.source_material());
    // each face's points at its stations, where they are on the tool (a face of an intersection may
    // run past it), with their radii
    let point = |s: &RevolvedSurface,u: f64| s.at(u,s.domain()[1][0]).ok().map(|p| p.position).filter(|&p| tool.value(p).abs() < 1e-6);
    let read: Vec<Vec<Option<(f64,V)>>> = faces.iter().map(|s| (0..=ROUND_READS).map(|i| point(s,i as f64/ROUND_READS as f64)
        .map(|p| (off(p),p))).collect()).collect();
    let samples = read.iter().map(Vec::len).sum();
    // the greatest radius, refined between the stations either side of where it is read greatest
    let (mut most,mut at,mut best) = (f64::NEG_INFINITY,[0.;3],None);
    for (k,face) in read.iter().enumerate() { for (i,x) in face.iter().enumerate() {
        if let Some((r,p)) = *x { if r > most { (most,at,best) = (r,p,Some((k,i))) } }
    } }
    if let Some((k,i)) = best {
        let step = 1./ROUND_READS as f64;
        let u = i as f64*step;
        let Least {at:v,value:least} = brent(&|v| point(faces[k],v).map_or(f64::INFINITY,|p| -off(p)),(u-step).max(0.),(u+step).min(1.),
            1e-14,100,|_,_| false);
        if -least > most { (most,at) = (-least,point(faces[k],v).expect("read on the tool")) }
    }
    if !(most > 0.) { return None }
    // S2: the faces' radii run from the axis to the greatest with no gap
    let mut spans: Vec<[f64;2]> = read.iter().flat_map(|face| face.windows(2).filter_map(|w| match (w[0],w[1]) {
        (Some((a,_)),Some((b,_))) => Some([a.min(b),a.max(b)]),_ => None })).collect();
    spans.sort_by(|a,b| a[0].total_cmp(&b[0]));
    let gap = 1e-9*size;
    let mut covered = 0.;
    let mut hole = (spans.first().map_or(most,|s| s[0]) > gap).then_some([0.,spans.first().map_or(most,|s| s[0])]);
    for s in &spans { if hole.is_none() && s[0] > covered+gap { hole = Some([covered,s[0]]) } covered = f64::max(covered,s[1]) }
    if let Some([lo,hi]) = hole {
        let p = read.iter().flatten().flatten().min_by(|a,b| (a.0-hi).abs().total_cmp(&(b.0-hi).abs())).map_or(at,|x| x.1);
        return Some(Err((Row::Once,format!("under a slide along its own axis, the tool's shadow along the slide is no whole \
            disc: none of it stands between {lo:.4} and {hi:.4} from its axis, where a ring of it in contact all round sweeps a \
            second wall within the cylinder its greatest radius's sweeps (not built)"),witness(family,reach(family,screw,p,ask),p))))
    }
    // E1: every point of the tool passes the blank's heights within the roll
    let Some(band) = ask.heights else {
        return Some(Err((Row::Clearance,"under a slide along its own axis, how far along the slide the blank reaches is not \
            known, so the tool is not read as passing wholly through it".into(),None)))
    };
    let roll = ask.roll;
    if let Some(&(_,p)) = read.iter().flatten().flatten().find(|(_,p)| screw.passing(*p,band).is_none_or(|[a,b]| !(a > roll[0] && b < roll[1]))) {
        let end = family.at(roll[1]).ok().map(|pose| pose.point(p));
        return Some(Err((Row::Clearance,"under a slide along its own axis, the tool does not pass wholly through the blank's \
            heights along the slide over the roll, which the class reads the sweep by: there its ring of greatest radius, in contact \
            all round, sweeps its cylinder through every point of the blank within it".into(),end)))
    }
    // the ring of greatest radius, from where it was read, round the axis
    let foot: V = { let q = sub(at,centre); std::array::from_fn(|k| centre[k]+axis[k]*dot(q,axis)) };
    let ring = RingFrame {center:foot,radius:most,radial:crate::util::space::unit(sub(at,foot)),axis};
    let round = Round {named:"the ring of the tool's greatest radius".into(),ring,normal:[1.,0.],turn:std::f64::consts::TAU,of:None,
        pole:foot,about:axis,support:Some(true)};
    let n = ask.rows.max(8);
    let patch = pieces.len();
    let mut nodes: Vec<Node> = (0..=n).map(|i| {
        let u = i as f64/n as f64;
        let (position,normal) = round.at(u);
        Node {patch,u,from:if i == 0 { 0. } else { (i-1) as f64/n as f64 },position,normal,reach:reach(family,screw,position,ask),sharp:None,
            crease:None}
    }).collect();
    nodes[n].position = nodes[0].position;
    nodes[n].normal = nodes[0].normal;
    if nodes.iter().all(|m| m.reach.is_none()) {
        return Some(Err((Row::Reach,UNREACHED.into(),None)))
    }
    // S3, of every node (the ring's tangent goes round the axis, square to the slide and to its normal)
    let ring = Piece::Round(round);
    let least = (1..n).filter_map(|w| ring.edgewise(&nodes[w],screw)).fold(f64::INFINITY,f64::min);
    let mut pieces = pieces.to_vec();
    pieces.push(ring);
    let found = Characteristic {screw:*screw,nodes,reach:[0,n],least_factor:least,samples,whole:false,closed:true,others:Vec::new(),concave:[false;2],pieces,
        tool:contacts.tool.material.clone(),motion,tolerance};
    Some(found.simple(family).map(|()| found))
}

/// How many stations along each face a slide along the tool's own axis reads it at (`along_axis`).
const ROUND_READS: usize = 400;

/// A piece's stations with those where its root crosses onto a cap's rim or a crease's fan
/// (`Ruled::crossings`) put among them, within the stretch they span: the walk steps onto the fan
/// from a station, and the root reaches it partway along the piece, not at its end (#684 AE, AG).
/// A station within `CROSSING_GAP` of a crossing gives way to it.
fn crossed(piece: &Piece,stations: Vec<f64>) -> Vec<f64> {
    let Piece::Ruled(ruled) = piece else { return stations };
    let (Some(&lo),Some(&hi)) = (stations.first(),stations.last()) else { return stations };
    put_among(stations,ruled.crossings.iter().copied().filter(|&u| u > lo+CROSSING_GAP && u < hi-CROSSING_GAP))
}

/// `stations` with each of `us` put among them, a station within `CROSSING_GAP` of one giving way
/// to it, in order.
fn put_among(mut stations: Vec<f64>,us: impl Iterator<Item=f64>) -> Vec<f64> {
    for u in us {
        stations.retain(|&s| (s-u).abs() > CROSSING_GAP);
        stations.push(u);
    }
    stations.sort_by(f64::total_cmp);
    stations
}

/// `stations` with the corners partway along the piece `along` is of among them (#721 F1d), where
/// they lie within the stretch the stations span: the walk stands on each, to read the corner.
fn cut_at(along: &Along,stations: Vec<f64>) -> Vec<f64> {
    let (Some(&lo),Some(&hi)) = (stations.first(),stations.last()) else { return stations };
    let mut cuts: Vec<f64> = along.cuts.iter().map(|&(u,_)| u).filter(|&u| u >= lo && u <= hi).collect();
    cuts.dedup();
    put_among(stations,cuts.into_iter())
}

/// How near a station stands to a crossing to give way to it (`crossed`).
const CROSSING_GAP: f64 = 1e-9;

/// Where `screw` is a turn the `roll` carries round a whole turn or more, the roll once round from
/// its start (#684 N): a sweep is its path's, so that is all it sweeps.
pub fn once_round(screw: &Screw,roll: [f64;2]) -> Option<[f64;2]> {
    (screw.is_turn() && roll[1]-roll[0] >= screw.period()*(1.-1e-12)).then(|| [roll[0],roll[0]+screw.period()])
}

/// The first pair of segments of a polyline that meet without being neighbours, by the index of
/// each one's first point: crossing, touching at a point, or overlapping along a line.
pub fn crossing(points: &[[f64;2]]) -> Option<(usize,usize)> { crossing_of(points,false) }

/// `crossing`, of a closed polygon where `closed` says so, its last point its first: there its
/// first and last segments are neighbours too, meeting at that point.
fn crossing_of(points: &[[f64;2]],closed: bool) -> Option<(usize,usize)> {
    let side = |a: [f64;2],b: [f64;2],c: [f64;2]| (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    // whether c, on the line through a and b, lies within the segment's box
    let within = |a: [f64;2],b: [f64;2],c: [f64;2]| c[0] >= a[0].min(b[0]) && c[0] <= a[0].max(b[0]) && c[1] >= a[1].min(b[1]) && c[1] <= a[1].max(b[1]);
    let meet = |a: [f64;2],b: [f64;2],c: [f64;2],d: [f64;2]| {
        let (d1,d2,d3,d4) = (side(a,b,c),side(a,b,d),side(c,d,a),side(c,d,b));
        if d1*d2 < 0. && d3*d4 < 0. { return true }
        (d1 == 0. && within(a,b,c)) || (d2 == 0. && within(a,b,d)) || (d3 == 0. && within(c,d,a)) || (d4 == 0. && within(c,d,b))
    };
    let n = points.len();
    for i in 0..n.saturating_sub(1) {
        for j in i+2..n.saturating_sub(1) {
            if closed && i == 0 && j+2 == n { continue }
            if meet(points[i],points[i+1],points[j],points[j+1]) { return Some((i,j)) }
        }
    }
    None
}

/// The roots of one ring of `piece` at station `u` under the twist `motion` gives, each with
/// the time its path first enters the blank (`reach`; none for a point not on the tool).
fn ring(piece: &Piece,u: f64,motion: Motion,tolerance: f64,outward: &dyn Fn(V,V) -> V,reach: &dyn Fn(V) -> Option<f64>) -> Ring {
    let root = |position: V,normal: V,spread: f64| Root {position,normal,spread,reach:reach(position)};
    // a revolution's ring, `a cos + b sin + c`: its roots, each with its point and outward normal
    let round = |found: &dyn Fn(Sinusoid) -> Result<Vec<(V,V)>,Error>| -> Ring {
        let k = match piece.coefficients(u,motion) { Ok(k) => k,Err(e) => return Ring::Degenerate(match piece {
            Piece::Face(_,surface) if apex(surface,u,tolerance) => Unrooted::Apex,
            Piece::Face(_,surface) if at_axis(surface,u,tolerance) => Unrooted::Pole,
            _ => Unrooted::Envelope(e),
        }) };
        let (amplitude,c) = (k.a.dhypot(k.b),k.c);
        let spread = (1.-(c/amplitude).dpowi(2)).max(0.).sqrt();
        match found(k) {
            Ok(found) => Ring::Roots(found.into_iter().map(|(position,normal)| root(position,normal,spread)).collect()),
            // (a ring of no radius, where a face meets its axis, is no ring in contact all round)
            Err(Error::Degenerate) => Ring::Degenerate(if amplitude <= tolerance && c.abs() <= tolerance { match piece {
                Piece::Face(_,surface) if at_axis(surface,u,tolerance) => if apex(surface,u,tolerance) { Unrooted::Apex }
                    else { Unrooted::Pole },
                _ => Unrooted::AllRound,
            } } else { Unrooted::DoublePoint }),
            Err(e) => Ring::Degenerate(Unrooted::Envelope(e)),
        }
    };
    match piece {
        Piece::Face(_,surface) => round(&|_| surface.contacts(u,motion,tolerance).map(|found| found.into_iter().filter_map(|r| {
            let s = surface.at(u,r.v).ok()?;
            Some((s.position,outward(s.position,envelope::contact(s,Motion::identity()).ok()?.normal)))
        }).collect())),
        Piece::Corner(corner) => round(&|k| corner.ring.roots(k,tolerance).map(|angles| angles.into_iter().map(|t| corner.at(u,t)).collect())),
        // a prism's ruling has one root, where its contact, linear along it, is nought (none on the
        // tool where that lies past a cap); a silhouette ruling is all root (#684 M)
        Piece::Ruled(ruled) => match ruled.root(u,motion) {
            Ok(found) => Ring::Roots(found.map(|(p,n)| root(p,n,1.)).into_iter().collect()),
            Err(why) => Ring::Degenerate(why),
        },
        Piece::Line(line) => Ring::Roots(vec![root(crate::util::space::lerp(line.ends[0],line.ends[1],u),line.normal,1.)]),
        // a flat face's line across it, all in contact (#684 O)
        Piece::Flat(flat) => match &flat.line {
            Ok([a,b]) => Ring::Roots(vec![root(crate::util::space::lerp(*a,*b,u),flat.normal,1.)]),
            Err(why) => Ring::Degenerate(Unrooted::Unread(why.msg.clone())),
        },
        // a ring in contact all round, read round it (#684 X)
        Piece::Round(round) => { let (p,n) = round.at(u); Ring::Roots(vec![root(p,n,1.)]) }
    }
}

/// The roots of revolved face `s`'s ring at its end `end`, an apex on its axis (#721 G5), under the
/// twist `motion` gives: each the apex, a normal of the cone of normals round it in contact there,
/// and the sine of the half angle between the two. The ring is a point, but the face's normals round
/// it are those of its meridian's tangent there turned about the axis, each square to that tangent
/// in its half-plane: the tangent `α a + β e(φ)` in the half-plane whose radial is `e(φ)`, its normal
/// along `β a − α e(φ)`: the ring's normal `nr e + nz a` with `nr = −α` and `nz = β`. With every
/// point of the ring the apex, it is a ring of no radius (`RingFrame::coefficients`), its contact a
/// sinusoid in the angle round the axis whose roots are read as any ring's are (`Sinusoid::roots`):
/// none, two, meeting (`DoublePoint`), or all round where the apex stands still. Each normal is
/// turned to the side the face's normal faces a thousandth of the meridian in (`outward`): the
/// material does not tell the outside at the apex itself, nor reliably within its probe's step.
fn apex_roots(s: &RevolvedSurface,end: f64,motion: Motion,tolerance: f64,outward: &dyn Fn(V,V) -> V) -> Result<Vec<(V,V,f64)>,Unrooted> {
    let a = unit(s.axis_direction());
    let v0 = s.domain()[1][0];
    let tip = s.at(end,v0).map_err(Unrooted::Envelope)?;
    let beside = s.at(if end == 0. { 1e-3 } else { 1.-1e-3 },v0).map_err(Unrooted::Envelope)?;
    // the radial of the chart's first half-plane, and the meridian's tangent there, at the apex: the
    // ring a point, its normal `β a − α e` away from the axis by `−α` and along it by `β`
    let e0 = { let q = sub(beside.position,tip.position); unit(sub(q,scale(a,dot(q,a)))) };
    let length = norm(tip.du);
    let (nr,nz) = (-dot(tip.du,a)/length,dot(tip.du,e0)/length);
    // which way out that normal is: as the face's beside the apex, in the first half-plane
    let n0 = { let (x,y) = (dot(beside.du,a),dot(beside.du,e0)); unit(sub(scale(a,y),scale(e0,x))) };
    let out = if dot(outward(beside.position,n0),n0) < 0. { -1. } else { 1. };
    let ring = RingFrame {center:tip.position,radius:0.,radial:e0,axis:a};
    let k = ring.coefficients(nr,nz,motion);
    match k.roots(tolerance) {
        RingRoots::None => Ok(Vec::new()),
        RingRoots::All => Err(Unrooted::AllRound),
        RingRoots::Double(_) => Err(Unrooted::DoublePoint),
        RingRoots::Two(angles) => {
            let spread = (1.-(k.c/k.a.dhypot(k.b)).dpowi(2)).max(0.).sqrt();
            Ok(angles.map(|phi| { let e = ring.at(phi).1; (tip.position,scale(add(scale(e,nr),scale(a,nz)),out),spread) }).to_vec())
        }
    }
}

/// `n` turned, if need be, to point out of the tool's material at `p`: the faces' parameters
/// orient their normals each its own way, and the class's signs read the tool's outside.
pub fn outward(tool: &dyn Material,p: V,n: V) -> V {
    let h = 1e-6*(1.+norm(p));
    let step = |k: f64| std::array::from_fn(|i| p[i]+k*h*n[i]);
    if tool.value(step(1.)) < tool.value(step(-1.)) { n.map(|x| -x) } else { n }
}

/// The first time within the roll at which the motion carries `p` into the blank: its path read a
/// degree of turn apart (a slide's, `1/PATH_STEP` steps along) over the stretch of the roll that
/// passes the blank's heights (`Screw::passing`). A turn keeps a point at its height and its
/// radius, so one that stands beyond the blank in either never enters it.
///
/// **Between its reads the path is proven clear, not taken to be** (#699): where the blank says how far off it
/// stands, the next read is that far on, or past a stretch of the path that stands clear of it all
/// over (`stands_off`), and the least step is `FINER` times finer than those. A
/// path read by steps alone passed a wall thinner than one of them (a slide's, of a 360th of the
/// blank's length), and the characteristic stopped short of what only that wall reached.
fn reach(family: &Trajectory,screw: &Screw,p: V,ask: &Ask) -> Option<f64> {
    if ask.radius.is_some_and(|r| screw.radius(p) > r) { return None }
    let [lo,hi] = match ask.heights {
        Some(band) => { let [x,y] = screw.passing(p,band)?; [x.max(ask.roll[0]),y.min(ask.roll[1])] }
        None => ask.roll,
    };
    if !(lo <= hi) { return None }
    let count = if screw.is_slide() { (1./PATH_STEP).round() as usize }
        else { ((hi-lo)*screw.ratio.abs()/(std::f64::consts::TAU*PATH_STEP)).ceil().max(1.) as usize };
    let (last,speed) = (count*FINER,norm(screw.velocity(p)));
    let step = speed*(hi-lo)/last as f64;
    let at = |k: usize| lo+(hi-lo)*k as f64/last as f64;
    let (mut k,mut ahead) = (0,last);
    loop {
        let t = at(k);
        let mut on = FINER;
        if let Ok(pose) = family.at(t) {
            let q = pose.point(p);
            if (ask.inside)(q) { return Some(t) }
            // (a point that does not move, or a roll of nothing, is read once)
            if let Some(clear) = (ask.clear)(q,q) { on = if step > 0. { ((clear.max(0.)/step) as usize).clamp(1,last) } else { last }; }
            // the path ahead, all that is left of it first, clear of the blank or only touching it:
            // a point carried along a wall never stands farther from it, and stands clear of it all
            // the way
            ahead = ahead.min(last-k);
            while ahead > on {
                if stands_off(family,screw,p,ask,[t,at(k+ahead)]).is_some_and(|far| far > -TOUCHING) { on = ahead; }
                else { ahead /= 2 }
            }
            ahead = 2*ahead.max(on);
        }
        if k == last { return None }
        k = (k+on).min(last);
    }
}

/// How far off the blank the path of `p` stands over the times `t0` to `t1` (`Walker::stands_off`).
fn stands_off(family: &Trajectory,screw: &Screw,p: V,ask: &Ask,[t0,t1]: [f64;2]) -> Option<f64> {
    let (a,b) = (family.at(t0).ok()?.point(p),family.at(t1).ok()?.point(p));
    let turned = screw.ratio*(t1-t0);
    let bow = if screw.is_slide() { 0. } else { screw.radius(p)*turned*turned/8. };
    (ask.clear)(a,b).map(|far| far-bow)
}

/// A stretch of a piece's characteristic between two of its rings, before station `place` (the piece,
/// the station): its ends' stations and points, the times at which it is not known clear, and how
/// many parts of the stretch between the two rings it is one of.
struct Between { place: (usize,usize),us: [f64;2],ends: [V;2],times: Vec<[f64;2]>,parts: usize }
/// What reading one gave: where it enters the blank (its station, point and time), what is left, or
/// that its reads ran out.
enum Read { Met(f64,V,f64),Left(Vec<Between>),Spent }

/// The root of `roots` nearest `p`.
fn nearest(roots: &[Root],p: V) -> Option<&Root> {
    roots.iter().min_by(|a,b| distance(a.position,p).total_cmp(&distance(b.position,p)))
}

/// When the path of `p` first enters the blank (`reach`), where `p` is a point of the tool: none
/// for a point of a face's chart off the tool (past a trim, or hidden by another operand).
fn entering(tool: &dyn Material,family: &Trajectory,screw: &Screw,ask: &Ask,p: V) -> Option<f64> {
    (tool.value(p).abs() < 1e-6).then(|| reach(family,screw,p,ask)).flatten()
}

/// The station at end `end` (0 or 1) of piece `l`, and the way on along the piece from there: none
/// where the stations do not reach that end.
fn entered(stations: &[Vec<f64>],l: usize,end: f64) -> Option<(usize,isize)> {
    let at = if end == 0. { 0 } else { stations[l].len().wrapping_sub(1) };
    (stations[l].get(at) == Some(&end)).then_some((at,if end == 0. { 1 } else { -1 }))
}

/// The root of `rings` the walk stands on (face, ring, root).
fn root(rings: &[Vec<Ring>],(k,i,j): (usize,usize,usize)) -> &Root {
    let Ring::Roots(r) = &rings[k][i] else { unreachable!("the walk stands on a root") };
    &r[j]
}

/// A tool point carried to the time `reach` its path first enters the blank, if it does.
fn witness(family: &Trajectory,reach: Option<f64>,p: V) -> Option<V> {
    reach.and_then(|t| family.at(t).ok()).map(|pose| pose.point(p))
}

/// A crossing recorded by the walk: a collapsed fan or a vertex's normal cone.
#[derive(Clone,Copy)]
enum Crossed { Fan(usize),Vertex([usize;3]) }

/// One step of the walk: the next ring's root and direction, or why there is none.
/// `Sharp` names what it crosses standing at that point: a fan (#684 V), or a vertex's normal
/// cone, recorded by the walk rather than inferred from coincident points when its nodes are
/// built (#721 G1b).
enum Step { Next((usize,usize,usize),isize),Sharp((usize,usize,usize),isize,Crossed),End(String),
    /// At a concave corner where the faces' points part: the stretch of the characteristic ends
    /// there, its sheet trimmed against the next stretch's (#721 F1d).
    Concave }

/// Where the walk goes on where it leaves a piece, read once from the pieces before any pass
/// (`Junctions::new`). Each names the pieces it joins and the end of each it joins at; a step reads
/// only which root of theirs is the point the walk stands at, which a pass's rings say.
#[derive(Clone,Debug)]
enum Junction {
    /// Onto the first of these pieces, at its end (0 or 1), whose root there is the walk's point;
    /// else the walk ends, at the first of them that could not be read, or for the reason given.
    Onto(Vec<(usize,f64)>,&'static str),
    /// Onto a prism's side, its piece, partway along it, at the station whose root is the walk's
    /// point, going on the way its root does (#684 AE, AG); else the walk ends (`OFF_FAN`).
    Side(usize),
    /// Onto a flat face's line, its piece, from whichever of its ends is the walk's point (#684 O).
    Flat(usize),
    /// Off a flat face's line: onto the line of the first of `flats` beside it that ends at the
    /// walk's point, else onto the first of `faces` beside it (each at its end) whose root there is
    /// the point (#684 O).
    Beside { flats: Vec<usize>,faces: Vec<(usize,f64)> },
    /// Across an edge of the profile onto face `next` at its end `end`: round the convex corner's fan
    /// between them, `fan` (its piece and the end the walk comes onto it at), where the faces' roots
    /// part at the corner, or straight across it where they meet at one point and the fan holds no
    /// ring in contact all round (`Along::rounds`, #684 V, X).
    Edge { next: usize,end: f64,fan: Option<(usize,f64)> },
    /// Off a ring in contact all round onto the branch the boundary takes there (`Arms`, #684 X).
    Arm,
    /// Round a vertex of the prism, every edge of which has a read fan or bounds a flat
    /// (#721 G1): onto the first of these other pieces with a root at the walk's point,
    /// going on the way its roots do; else the walk ends (`VERTEX`). Every normal of the cone
    /// between the faces meeting there is the tool's, and those square to the motion lie on one arc
    /// of it, from the fan the walk came along to the one it leaves along, all standing at the vertex.
    Vertex { key: [usize;3],pieces: Vec<usize> },
    /// At an apex of the profile on the tool's axis, a face of revolution meeting it at an angle:
    /// back along the same face from the ring's other root, which stands at the same point (#721
    /// G5). Every normal of the cone round the apex is the tool's, and the characteristic turns
    /// there from the one root of the rings beside it to the other, the sweep's sharp edge along the
    /// apex's path.
    Apex,
    /// The walk ends here, and why.
    End(&'static str),
}

/// What lies partway along a piece: the rings in contact all round of it, each its piece and its
/// station along this one (#684 X); the junction where its root runs off each end of its ruling
/// (`off`): a prism's side's onto the rims and creases it meets there (#684 AE, AG), a fan's round
/// the vertex of the prism there (`Junction::Vertex`, #721 G1), or why the walk ends there; and,
/// for a face of revolution, the corners partway along its meridian (#721 F1d: a face of one
/// surface read once over the span its faces reach), each its station and the junction across it
/// where the face goes no further at the walk's point.
#[derive(Clone,Debug)]
struct Along { rounds: Vec<(usize,f64)>,off: [Junction;2],cuts: Vec<(f64,Junction)> }

/// Every piece's junctions: at each of its ends (its first station's, 0, and its last's, 1), and
/// along it.
#[derive(Clone,Debug)]
struct Junctions { ends: Vec<[Junction;2]>,along: Vec<Along>,
    /// The prism vertices at the first and last end of a rib's or rim's fan,
    /// its whole ruling in contact, or a flat's line (`PrismVertices::ends`).
    vertices: Vec<[Option<[usize;3]>;2]> }

/// Why the walk ends where it runs off a rim's or a crease's fan and no root beyond takes it on.
const OFF_FAN: &str = "runs off its fan where no root of the face beyond takes it on";
/// Why it ends where the faces either side of a corner, or a corner's fan and its face, part.
const JUMPS: &str = "jumps at a corner of the profile";

/// The equivalence classes of a prism's side corners `[patch, profile end, ruling end]`.
/// Adjacent sides share their profile edge; drafted halves share their parting edge.
/// The least key names each vertex, so the reading is deterministic under every pass.
struct PrismVertices { keys: std::collections::BTreeMap<[usize;3],[usize;3]> }

impl PrismVertices {
    fn new(contacts: &Sweep) -> Self {
        // corner `[p,u,v]` is element `4p + 2u + v`, so the elements' order is the corners'
        let side = |p: usize| matches!(contacts.patches()[p],ToolSurface::Extruded(_));
        let mut sets = crate::util::union_find::UnionFind::new(4*contacts.patches().len());
        let mut join = |a: [usize;3],b: [usize;3]| if side(a[0]) && side(b[0]) {
            sets.union(4*a[0]+2*a[1]+a[2],4*b[0]+2*b[1]+b[2])
        };
        for e in contacts.edges() {
            if !e.ends.iter().all(|&u| u == 0. || u == 1.) { continue }
            for v in 0..2 { join([e.patches[0],e.ends[0] as usize,v],[e.patches[1],e.ends[1] as usize,v]); }
        }
        for &[below,above] in contacts.creases() {
            for u in 0..2 { join([below,u,1],[above,u,0]); }
        }
        // each class named by its least corner, the first met in order
        let mut least = std::collections::BTreeMap::new();
        let keys = (0..contacts.patches().len()).filter(|&p| side(p)).flat_map(|p| (0..4).map(move |i| [p,i/2,i%2]))
            .map(|corner| (corner,*least.entry(sets.find(4*corner[0]+2*corner[1]+corner[2])).or_insert(corner))).collect();
        Self {keys}
    }

    fn corners(&self,key: [usize;3]) -> Vec<[usize;3]> {
        self.keys.iter().filter_map(|(&corner,&vertex)| (vertex == key).then_some(corner)).collect()
    }

    fn ends(&self,piece: &Piece,contacts: &Sweep) -> [Option<[usize;3]>;2] {
        if let Piece::Flat(flat) = piece { return flat.vertices.map(|corner| corner.and_then(|c| self.keys.get(&c).copied())) }
        let Some(ruling) = piece.ruling() else { return [None;2] };
        let ends = match ruling {
            Ruling::Rib {edge,..} => {
                let e = &contacts.edges()[*edge];
                if e.ends[0] != 0. && e.ends[0] != 1. { return [None;2] }
                [0,1].map(|v| [e.patches[0],e.ends[0] as usize,v])
            }
            Ruling::Rim {side,end,..} => [0,1].map(|u| [*side,u,*end]),
            _ => return [None;2],
        };
        ends.map(|corner| self.keys.get(&corner).copied())
    }
}

impl Junctions {
    /// Read the junctions of `pieces`, the walk's, from how `contacts`' faces meet, a ring of no
    /// radius to `tolerance` read as meeting the tool's axis. Prism vertices are the
    /// equivalence classes of the profile corners and the paired drafted halves.
    fn new(contacts: &Sweep,pieces: &[Piece],tolerance: f64) -> Junctions {
        // the piece that is a face of the tool (`Tool::faces`)
        let face = |patch: usize| pieces.iter().position(|p| p.patch() == Some(patch));
        // the rims and creases side `patch` runs to, each with the end of it that meets the side
        let rims = |patch: usize| -> Vec<(usize,f64)> { pieces.iter().enumerate().filter_map(|(r,p)| p.rim_of(patch).map(|end| (r,end)))
            .collect() };
        // both ends of each piece `keep` picks
        let both = |keep: &dyn Fn(&Piece) -> bool| -> Vec<(usize,f64)> { pieces.iter().enumerate().filter(|(_,p)| keep(p))
            .flat_map(|(l,_)| [(l,0.),(l,1.)]).collect() };
        // side `patch` where the walk runs off a rim's or a crease's fan onto it: at the station
        // whose root is the walk's point, or where it is lined, onto its ruling in contact all along
        // it whose end the point is (#684 AF)
        let onto_side = |patch: usize| -> Junction {
            let lined = pieces.iter().any(|p| matches!(p,Piece::Ruled(Ruled {ruling:Ruling::Side {patch:q,..},lined:true,..}) if *q == patch));
            if lined { return Junction::Onto(both(&|p| p.lined() == Some(patch)),OFF_FAN) }
            face(patch).map_or(Junction::End(OFF_FAN),Junction::Side)
        };
        // across corner `edge` (`e`) from its side `s` onto the face beyond: round the corner's fan,
        // or onto a flat face the motion keeps in its own plane, a sharp edge along this point's path
        // (#684 O); none where the face beyond is no piece
        let across = |edge: usize,e: &PatchEdge,s: usize| -> Option<Junction> {
            let next = face(e.patches[1-s])?;
            if matches!(pieces[next],Piece::Flat(_)) { return Some(Junction::Flat(next)) }
            let fan = pieces.iter().position(|p| p.edge() == Some(edge));
            Some(Junction::Edge {next,end:e.ends[1-s],fan:fan.map(|fan| (fan,s as f64))})
        };
        // A prism vertex is a profile corner at an end of a side, identified by the
        // profile's edges and the pairing of drafted halves. No spatial matching: two
        // separate corners can be arbitrarily close without sharing a normal cone.
        let vertices = PrismVertices::new(contacts);
        let endpoints: Vec<_> = pieces.iter().map(|piece| vertices.ends(piece,contacts)).collect();
        let flat: Vec<bool> = (0..contacts.patches().len()).map(|patch|
            pieces.iter().any(|p| matches!(p,Piece::Flat(f) if f.patch == patch))).collect();
        // Fans omitted beside flats: read convexity once per rib, and which caps
        // have read rims once per prism. An unread parting crease stays refused.
        let flat_ribs: Vec<bool> = contacts.edges().iter().map(|e| e.patches.iter().any(|&p| flat[p])
            && contacts.corner(e).is_some_and(|(_,p)| contacts.tool.material().value(crate::util::space::lerp(p[0],p[1],0.5)) < 0.)).collect();
        let caps = [0,1].map(|v| pieces.iter().any(|p| matches!(p.ruling(),Some(Ruling::Rim {across:Across::Cap(c),..}) if *c == v)));
        let vertex = |k: usize,end: usize| -> Option<Junction> {
            let corner = match &pieces[k] { Piece::Line(Line {of:LineOf::Cap(_,corners),..}) => corners[end],_ => None };
            let key = match corner { Some(corner) => *vertices.keys.get(&corner)?,None => endpoints[k][end]? };
            let corners = vertices.corners(key);
            // Every edge at this vertex must have a fan or bound a flat whose
            // incident fan collapses there. A concave rib or unread round rim
            // must not be crossed as a convex normal cone.
            let incident: Vec<usize> = (0..pieces.len()).filter(|&f| endpoints[f].contains(&Some(key))).collect();
            let complete = corners.iter().all(|&[patch,u,v]| {
                let rib = contacts.edges().iter().enumerate().any(|(edge,e)| {
                    (0..2).any(|j| e.patches[j] == patch && e.ends[j] == u as f64)
                        && (flat_ribs[edge] || incident.iter().any(|&f| pieces[f].edge() == Some(edge)))
                });
                // A flat's incident fans collapse at the endpoint of its line. Its
                // cap rim is convex for a lone prism; a drafted parting edge must
                // still have a read fan (it can be concave).
                let rim = incident.iter().any(|&f| pieces[f].rim_end(patch) == Some(v))
                    || (flat[patch] && caps[v] && !contacts.creases().iter().any(|c| c[1-v] == patch));
                rib && rim
            });
            // With no flat, require three source fans, each counted once rather
            // than again for every whole ruling. A flat supplies the collapsed
            // fans beside it, whose convexity was checked above.
            let edges = incident.iter().filter(|&&f| matches!(pieces[f],Piece::Ruled(_))).count();
            (complete && (edges >= 3 || incident.iter().any(|&f| matches!(pieces[f],Piece::Flat(_)))))
                .then(|| Junction::Vertex {key,pieces:incident.into_iter().filter(|&f| f != k).collect()})
        };
        let at = |k: usize,end: f64| -> Junction {
            match &pieces[k] {
                // a whole rib's or rim's ruling in contact, or a cap's line ending at a profile
                // vertex: round the vertex's normal cone (#721 G1b)
                Piece::Line(Line {of,..}) if match of {
                    LineOf::Whole(ruling) => matches!(ruling,Ruling::Rib {..} | Ruling::Rim {..}),
                    LineOf::Cap(_,corners) => corners[end as usize].is_some(),
                } => return vertex(k,end as usize).unwrap_or(Junction::End(VERTEX)),
                // a rim's or a crease's fan: off its first end onto its side, off its last onto the
                // cap's contact line or the other half's side (onto a lined side's ruling, where it is one)
                Piece::Ruled(Ruled {ruling:Ruling::Rim {side,across,..},..}) => return if end == 0. { onto_side(*side) }
                    else { match *across {
                        Across::Cap(c) => Junction::Onto(both(&|p| p.cap() == Some(c)),OFF_FAN),
                        Across::Half(other) => onto_side(other),
                    } },
                // a lined side's ruling: off either end, at a cap or a crease, onto the fan of the rim or
                // the crease its side meets there (#684 AF)
                Piece::Line(Line {of:LineOf::Whole(Ruling::Side {patch,..}),..}) => return Junction::Onto(rims(*patch),OVER_CAP),
                // a cap's contact line: off either end onto the fan of the rim it meets there
                Piece::Line(Line {of:LineOf::Cap(c,_),..}) => return Junction::Onto(pieces.iter().enumerate()
                    .filter(|(_,p)| matches!(p,Piece::Ruled(Ruled {ruling:Ruling::Rim {across:Across::Cap(d),..},..}) if d == c))
                    .map(|(r,_)| (r,1.)).collect(),OFF_CAP),
                // a ring in contact all round: off either end onto the branch the boundary takes there (#684 X)
                Piece::Round(_) => return Junction::Arm,
                // a flat face's line: off either end onto a face beside it whose characteristic meets the
                // flat's edge there, at that face's end, or another flat's line (#684 O)
                Piece::Flat(Flat {patch,..}) => {
                    if let Some(junction) = vertex(k,end as usize) { return junction }
                    let beside: Vec<(usize,f64)> = contacts.edges().iter().filter_map(|e| (0..2).find(|&s| e.patches[s] == *patch)
                        .and_then(|s| face(e.patches[1-s]).map(|other| (other,e.ends[1-s])))).collect();
                    let flats = beside.iter().filter(|&&(other,_)| matches!(pieces[other],Piece::Flat(_))).map(|&(other,_)| other).collect();
                    return Junction::Beside {flats,faces:beside.into_iter().filter(|&(other,_)| !matches!(pieces[other],Piece::Flat(_))).collect()}
                }
                _ => {}
            }
            // a corner's fan: off its ends onto its faces
            if let Some(edge) = pieces[k].edge() {
                let (e,side) = (&contacts.edges()[edge],end as usize);
                return face(e.patches[side]).map_or(Junction::End(JUMPS),|other| Junction::Onto(vec![(other,e.ends[side])],JUMPS))
            }
            // a silhouette ruling's ends are the prism's caps
            let Some(patch) = pieces[k].patch() else { return Junction::End(SILHOUETTE_OVER_CAP) };
            // across the edge this end of the face shares with its neighbour in the profile
            // (or, where it meets no other face, at an apex on the tool's axis, #721 G5)
            let Some((edge,e,s)) = contacts.edges().iter().enumerate().find_map(|(m,e)| (0..2).find(|&s| e.patches[s] == patch && e.ends[s] == end)
                .map(|s| (m,e,s))) else { return match &pieces[k] {
                    Piece::Face(_,surface) if apex(surface,end,tolerance) => Junction::Apex,
                    _ => Junction::End("reaches the end of the tool's profile"),
                } };
            across(edge,e,s).unwrap_or(Junction::End(JUMPS))
        };
        let ends = (0..pieces.len()).map(|k| [at(k,0.),at(k,1.)]).collect();
        let along = pieces.iter().enumerate().map(|(k,piece)| {
            let rounds = pieces.iter().enumerate().filter_map(|(r,p)| match p {
                Piece::Round(Round {of:Some((of,u)),..}) if *of == k => Some((r,*u)),
                _ => None,
            }).collect();
            // where its root runs off each end of its ruling: a side's onto the rims and creases it
            // meets at that end, else over a cap or across a crease where its halves meet; a fan's
            // round the vertex there (#721 G1); any other's, why the walk ends
            let off = [0,1].map(|end| match piece {
                Piece::Ruled(Ruled {ruling:Ruling::Side {patch,..},..}) => {
                    let crease = contacts.creases().iter().any(|crease| crease[1-end] == *patch);
                    Junction::Onto(rims(*patch).into_iter().filter(|&(r,_)| pieces[r].rim_end(*patch) == Some(end)).collect(),
                        if crease { OVER_CREASE } else { OVER_CAP })
                }
                _ => vertex(k,end).unwrap_or_else(|| Junction::End(piece.off())),
            });
            // a face's corners partway along its meridian: across each onto the face beyond, round
            // the corner's fan where there is one, or onto a flat's line
            let cuts = match piece {
                Piece::Face(patch,_) => contacts.edges().iter().enumerate().filter_map(|(m,e)| {
                    let s = (0..2).find(|&s| e.patches[s] == *patch && e.ends[s] > 0. && e.ends[s] < 1.)?;
                    Some((e.ends[s],across(m,e,s)?))
                }).collect(),
                _ => Vec::new(),
            };
            Along {rounds,off,cuts}
        }).collect();
        Junctions {ends,along,vertices:endpoints}
    }
}

impl Walker<'_> {
    /// The root after `(piece, ring, root)` going `dir` along the piece's stations, or across the
    /// junction at the piece's end (`Junctions`) onto the root at the same point beyond it: across
    /// the edge a face shares with the next one in its profile, or, where the characteristic jumps
    /// at a convex corner, onto the end of the corner's fan; and off a fan's end onto the face
    /// beyond. A prism's side whose root reaches a ruling's end at a cap's rim or a crease steps onto
    /// that fan there, partway along the side, and off the fan's far end onto the cap's contact line
    /// or the other half's side (#684 AE, AG).
    fn step(&self,stations: &[Vec<f64>],rings: &[Vec<Ring>],(k,i,j): (usize,usize,usize),dir: isize,arms: &Arms) -> Step {
        let (pieces,scale) = (&self.pieces,self.scale);
        let along = &self.junctions.along[k];
        let here = *root(rings,(k,i,j));
        let near = |p: V| distance(p,here.position) <= 1e-7*scale;
        // the station at end `end` (0 or 1) of piece `l`, and the way on along it from there
        let entered = |l: usize,end: f64| entered(stations,l,end).ok_or_else(|| Step::End(UNSAMPLED.into()));
        // a ring of this piece in contact all round under a turn between this station and the next (#684
        // X): onto it at the end this root is at, half round to its other end, where it comes along the
        // branch the boundary takes there (`Walker::sides`); off its far end onto the boundary's branch
        // there (below)
        let ahead = usize::try_from(i as isize+dir).ok().filter(|&q| q < stations[k].len());
        if let Some(r) = ahead.and_then(|q| { let (u0,u1) = (stations[k][i],stations[k][q]);
            along.rounds.iter().find(|&&(_,u)| u != u0 && (u-u0)*(u-u1) <= 0.).map(|&(r,_)| r) }) {
            let Piece::Round(round) = &pieces[r] else { unreachable!("a ring in contact all round's piece") };
            let end = if distance(round.at(0.).0,here.position) <= distance(round.at(1.).0,here.position) { 0 } else { 1 };
            if round.support.is_none() { return Step::End(CROSSED.into()) }
            return match arms.get(&(r,end)) {
                None => Step::End(UNREAD_ARMS.into()),
                Some(&(_,way)) if way != -dir => Step::End(TRIMMED.into()),
                Some(_) => match entered(r,end as f64) { Ok((at,way)) => Step::Next((r,at,0),way),Err(ended) => ended },
            }
        }
        let at_here = |roots: &[Root]| roots.iter().position(|r| near(r.position));
        // the root of `other`'s ring at `their` end at this same point, and the way on along it; none
        // where the characteristic jumps there
        // (partway along a face, at its station there, on the way the face goes on from the point,
        // #721 F1d)
        let onto = |other: usize,their: f64| -> Option<Step> {
            let partway = their > 0. && their < 1.;
            let entry = if partway { stations[other].iter().position(|&u| u == their).map(|at| (at,0)) } else { entered(other,their).ok() };
            let Some((at,way)) = entry else { return Some(Step::End(UNSAMPLED.into())) };
            let Ring::Roots(roots) = &rings[other][at] else { return Some(Step::End("meets a degenerate ring where two faces join".into())) };
            let x = at_here(roots)?;
            if !partway { return Some(Step::Next((other,at,x),way)) }
            Some(match self.onward(other,their,roots[x].position) {
                Some(way) => Step::Next((other,at,x),way),
                None => Step::End(PARTWAY.into()),
            })
        };
        // the first of `candidates` (a piece and its end) whose root there is this point, else the
        // first that could not be read
        let first = |candidates: &[(usize,f64)]| taken(candidates.iter().map(|&(other,their)| onto(other,their)));
        // the line of flat face `l`, and which of its ends is this point, where one is
        let flat_end = |l: usize| -> (&Result<[V;2],KernelError>,Option<usize>) {
            let Piece::Flat(Flat {line,..}) = &pieces[l] else { unreachable!("a flat face's piece") };
            (line,line.as_ref().ok().and_then(|ends| ends.iter().position(|&p| near(p))))
        };
        // flat face `l`'s line from whichever of its ends is this point (#684 O): a face's
        // characteristic meets the flat's edge where the flat stands least or most across the motion's
        // sections, so elsewhere the class does not cross it
        let onto_flat = |l: usize| -> Step {
            let (line,end) = flat_end(l);
            if let Err(why) = line { return Step::End(why.msg.clone()) }
            let Some(end) = end else {
                return Step::End(format!("meets {} away from where it stands least or most across the motion's sections, where \
                    the class does not cross it",pieces[l].named()))
            };
            match entered(l,end as f64) { Ok((at,way)) => Step::Next((l,at,0),way),Err(ended) => ended }
        };
        // side `s` at the station whose root is this point, going on the way its root does: where
        // the walk crosses onto it off a cap's rim or a crease, partway along it
        let side_at = |s: usize| -> Option<Step> {
            let found = rings[s].iter().enumerate().find_map(|(m,ring)| match ring { Ring::Roots(roots) => at_here(roots).map(|x| (m,x)),
                _ => None });
            let Some((m,x)) = found else {
                return stations[s].is_empty().then(|| Step::End(UNSAMPLED.into()))
            };
            let rooted = |d: isize| (m as isize+d).try_into().ok().and_then(|q: usize| rings[s].get(q))
                .is_some_and(|ring| matches!(ring,Ring::Roots(roots) if !roots.is_empty()));
            Some(match (rooted(1),rooted(-1)) {
                (true,false) => Step::Next((s,m,x),1),
                (false,true) => Step::Next((s,m,x),-1),
                _ => Step::End(format!("meets {} at one point of it, where the class does not cross it",pieces[s].named())),
            })
        };
        // the end of this piece's ruling this point is nearer, where its root runs off the ruling
        let ruling_end = || -> usize { match &pieces[k] {
            Piece::Ruled(ruled) => ruled.line(stations[k][i])
                .map_or(0,|(a,b,_)| { let d = sub(b,a); (dot(sub(here.position,a),d) > 0.5*dot(d,d)) as usize }),
            _ => 0,
        } };
        // across a junction: at an end of the piece, or at a corner partway along a face
        let across = |junction: &Junction,end: f64| -> Step { match junction {
            Junction::Onto(candidates,none) => first(candidates).unwrap_or_else(|| Step::End((*none).into())),
            Junction::Side(s) => side_at(*s).unwrap_or_else(|| Step::End(OFF_FAN.into())),
            Junction::Vertex {key,pieces:incident} => match taken(incident.iter().map(|&f| {
                if matches!(pieces[f],Piece::Flat(_)) {
                    flat_end(f).1.map(|_| onto_flat(f))
                } else { side_at(f) }
            })) {
                Some(Step::Next(next,d)) => Step::Sharp(next,d,Crossed::Vertex(*key)),
                Some(other) => other,
                None => Step::End(VERTEX.into()),
            },
            Junction::Flat(l) => onto_flat(*l),
            Junction::Beside {flats,faces} => match flats.iter().find(|&&l| flat_end(l).1.is_some()) {
                Some(&l) => onto_flat(l),
                None => first(faces).unwrap_or_else(|| Step::End(OFF_FLAT.into())),
            },
            Junction::Edge {next,end,fan} => match (onto(*next,*end),*fan) {
                // both faces' characteristics meet the corner's circle at one point: every normal of its
                // fan is in contact there, and the sweep has a sharp edge along that point's path, the
                // sheet creased there (#684 V); but where the fan holds a ring in contact all round, it
                // is walked onto that ring (#684 X)
                (Some(Step::Next(next,d)),Some((fan,_))) if self.junctions.along[fan].rounds.is_empty() => Step::Sharp(next,d,Crossed::Fan(fan)),
                // the faces' points differ where they meet: the characteristic runs round the corner's fan
                (_,Some((fan,their))) => onto(fan,their).unwrap_or_else(|| Step::End(JUMPS.into())),
                (Some(next),None) => next,
                (None,None) => Step::Concave,
            },
            Junction::Arm => arms.get(&(k,end as usize)).map(|&(x,d)| Step::Next(x,d)).unwrap_or_else(|| Step::End(UNREAD_ARMS.into())),
            // the ring's other root at the apex, back the way the walk came (#721 G5)
            Junction::Apex => match &rings[k][i] {
                Ring::Roots(roots) if roots.len() == 2 => Step::Next((k,i,1-j),-dir),
                _ => Step::End(APEX.into()),
            },
            Junction::End(why) => Step::End((*why).into()),
        } };
        // a corner partway along a face the face goes no further past at this point (#721 F1d)
        if let Some(cuts) = self.partway(k,stations[k][i],here.position,dir) {
            return taken(cuts.map(|junction| Some(across(junction,stations[k][i])))).unwrap_or_else(|| Step::End(PARTWAY.into()))
        }
        let n = rings[k].len()-1;
        let next = i as isize+dir;
        if (0..=n as isize).contains(&next) {
            let next = next as usize;
            return match &rings[k][next] {
                Ring::Degenerate(why) => Step::End(why.says()),
                // its root running off an end of its ruling: across that end's junction, a side's onto
                // the cap's rim or the crease there, a fan's round the vertex there (#721 G1)
                Ring::Roots(roots) if roots.is_empty() => { let end = ruling_end(); across(&along.off[end],end as f64) }
                // the nearest root of the next ring: a label may turn where the amplitude does. Of roots
                // as near as each other, the one whose normal is nearest this one's: onto or off an apex
                // every root of the ring stands at it, or as far from it as the other (#721 G5)
                Ring::Roots(roots) => {
                    let away = |x: usize| distance(roots[x].position,here.position);
                    let least = (0..roots.len()).map(away).fold(f64::INFINITY,f64::min);
                    let m = (0..roots.len()).filter(|&x| away(x) <= least+1e-7*scale)
                        .max_by(|&x,&y| dot(roots[x].normal,here.normal).total_cmp(&dot(roots[y].normal,here.normal))).expect("a root");
                    Step::Next((k,next,m),dir)
                }
            }
        }
        let end = if dir > 0 { 1. } else { 0. };
        if stations[k][i] != end { return Step::End("runs past the stretch the coarse pass sampled".into()) }
        across(&self.junctions.ends[k][end as usize],end)
    }

    /// Where the walk stands at `here` on face `k` at station `u`, a corner partway along its
    /// meridian, and the face goes no further `dir` at that point (#721 F1d): the corner's
    /// junctions there, which the walk crosses by; none where the face goes on.
    fn partway(&self,k: usize,u: f64,here: V,dir: isize) -> Option<impl Iterator<Item=&Junction>> {
        let mut cuts = self.junctions.along[k].cuts.iter().filter(move |(c,_)| *c == u).map(|(_,j)| j).peekable();
        cuts.peek()?;
        (self.contacts.tool.on(here) && self.on_meridian(k,u+dir as f64*CUT_PROBE,here) == Some(false)).then_some(cuts)
    }

    /// Which way along face `k`'s meridian it goes on from `p`, a point of the corner at station `u`
    /// partway along it (#721 F1d): the way it is the tool's, where it is so one way only.
    fn onward(&self,k: usize,u: f64,p: V) -> Option<isize> {
        match (self.on_meridian(k,u-CUT_PROBE,p)?,self.on_meridian(k,u+CUT_PROBE,p)?) {
            (false,true) => Some(1),(true,false) => Some(-1),_ => None,
        }
    }

    /// Whether face `k`'s point at `u` along its meridian, in the half-plane through `p`, is the
    /// tool's; none where `k` is no face of revolution or `p` lies on its axis.
    fn on_meridian(&self,k: usize,u: f64,p: V) -> Option<bool> {
        let Piece::Face(_,surface) = &self.pieces[k] else { return None };
        Some(surface.at(u.clamp(0.,1.),surface.turn_of(p)?).is_ok_and(|q| self.contacts.tool.on(q.position)))
    }
}

/// The first of `steps` that takes the walk on (any but an end), else the first end, else none.
fn taken(steps: impl Iterator<Item=Option<Step>>) -> Option<Step> {
    let mut ended = None;
    for step in steps {
        match step {
            Some(Step::End(why)) => { ended.get_or_insert(Step::End(why)); }
            found @ Some(_) => return found,
            None => {}
        }
    }
    ended
}

/// How far along a meridian a corner partway along it is probed past (`Walker::partway`).
const CUT_PROBE: f64 = 1e-4;
/// Why the walk ends where it meets a corner partway along a face the face goes on past both ways.
const PARTWAY: &str = "meets a corner partway along a face where the face goes on past it both ways";

/// A piece of the tool's boundary the characteristic is walked over: a revolved face (patch `k` of
/// `Tool::faces`), its rings stations along its meridian; a convex corner where two
/// faces of its profile meet; a prism's side or convex corner read along its rulings (#684 M), or
/// a cap's rim or a crease read along its line (#684 AE, AG); or a line all of which is in
/// contact: a slide's silhouette ruling, or a cap's contact line (#684 AE).
#[derive(Clone,Debug)]
enum Piece { Face(usize,RevolvedSurface),Corner(Corner),Ruled(Ruled),Line(Line),Flat(Flat),Round(Round) }

/// A ring of a revolution in contact all round, every point of it on the boundary (#684 X): under a
/// slide along the tool's own axis, the ring of its greatest radius, whose normals all lie square
/// to the slide; under a turn about an axis the tool's own axis meets, a ring whose normals all pass
/// through `pole`, where the axes meet, at station `of.1` of piece `of.0` (`rounds`; none for the
/// slide's ring, `along_axis`). A station on it is the fraction of `turn` round `ring` from its
/// `radial`; its normal there is `normal`'s parts away from the axis and along it, the same all
/// round. Under a turn it is walked half round, from its highest point about the turn's axis `about`
/// (station 0, `radial` toward the turn's axis's way) to its lowest (1), both in the plane of the two axes, through which every
/// other ring's two roots pass; `support` says whether the tool lies within the sphere about `pole`
/// through it there (`Some(true)`), without it (`Some(false)`), or neither.
#[derive(Clone,Debug)]
struct Round { named: String,ring: RingFrame,normal: [f64;2],turn: f64,of: Option<(usize,f64)>,pole: V,about: V,
    support: Option<bool> }

impl Round {
    /// The ring's point at station `u`, and its normal there.
    fn at(&self,u: f64) -> (V,V) {
        let (position,e) = self.ring.at(self.turn*u);
        (position,std::array::from_fn(|k| self.normal[0]*e[k]+self.normal[1]*self.ring.axis[k]))
    }

    /// How a point `p` beside the end `end` of the ring leans from it, read about the pole in a
    /// half-plane through the turn's axis: the angle of its step from the end, in angle from the
    /// axis's way against in distance from the pole. The boundary goes on from the highest end (0)
    /// along the branch that leans least, from the lowest (1) along the one that leans most.
    fn lean(&self,p: V,end: usize) -> f64 {
        let q = self.at(end as f64).0;
        let from = |x: V| { let d = sub(x,self.pole); (dot(d,self.about)/norm(d)).clamp(-1.,1.).dacos() };
        (from(p)-from(q)).datan2((distance(p,self.pole)-distance(q,self.pole)).abs())
    }
}

/// Where the walk goes on from each end of each ring in contact all round under a turn (#684 X), by
/// the ring's piece and its end: the way along the piece it is a ring of (`Sides`), and the root it
/// steps onto that way and the way on (`Arms`).
type Sides = std::collections::BTreeMap<(usize,usize),isize>;
type Arms = std::collections::BTreeMap<(usize,usize),((usize,usize,usize),isize)>;

/// Why the walk ends at a ring in contact all round that the tool crosses there, lying both within
/// and without the sphere about the pole through it: the ring's zone lies within what the tool
/// sweeps, and the branch walked crosses it.
const CROSSED: &str = "meets a ring in contact all round that the tool crosses, lying both within and without the sphere \
    through it about the point where the turn's axis meets the tool's, where the characteristic runs on across the ring (not \
    built)";
/// Why it ends where it comes onto such a ring along the branch the ring trims.
const TRIMMED: &str = "comes onto a ring in contact all round along the branch the ring trims, which runs within the zone \
    the ring sweeps (not built)";
/// Why the class refuses a characteristic none of whose points' paths enter the blank.
const UNREACHED: &str = "no point of the tool's characteristic passes through the blank in the roll";
/// Why the walk ends where it would cross onto a piece the coarse pass did not sample there.
const UNSAMPLED: &str = "crosses onto a face the coarse pass did not reach";
/// Why it ends where the branches through an end of such a ring cannot be read either way.
const UNREAD_ARMS: &str = "meets a ring in contact all round where the branches through its ends cannot both be read \
    beside it (not built)";

/// Where between stations `u0` and `u1` of `piece`, its contact equation's coefficients `x` and `y`
/// there, a ring of it is in contact all round: where the amplitude turns more than a quarter turn
/// between them, the least of the three coefficients between them is sought (`roots::brent`), and
/// found nought against theirs. S1 `stationary` and `rounds` seek one alike.
fn all_round(piece: &Piece,motion: Motion,(u0,x): (f64,Sinusoid),(u1,y): (f64,Sinusoid)) -> Option<f64> {
    if x.a*y.a+x.b*y.b >= 0. { return None }
    let size = |k: Sinusoid| k.a.dhypot(k.b).dhypot(k.c);
    let at = |u: f64| piece.coefficients(u,motion).map_or(f64::INFINITY,size);
    let Least {at:u,value:least} = brent(&at,u0.min(u1),u0.max(u1),1e-14,100,|_,_| false);
    (least <= 1e-6*size(x).max(size(y))).then_some(u)
}

/// The rings in contact all round of `pieces` under a turn about an axis the tool's own axis meets
/// (#684 X): where a revolved face's or a convex corner's ring has the coefficients of its contact
/// equation all nought, its amplitude turning right round between two of `ROUND_READS` stations
/// along the piece and their least sought between them (`all_round`), and its normals meeting the tool's axis at a point of the turn's. Each is a `Round` walked
/// half round, between its points in the plane of the two axes; `support` reads the face a
/// thousandth of the way along it either side of the ring (a corner's fan is always within its
/// tangent plane, so on the side of the sphere its normal says).
fn rounds(pieces: &[Piece],motion: Motion,screw: &Screw,tool: &dyn Material,size: f64) -> Vec<Round> {
    if !screw.is_turn() { return Vec::new() }
    let mut found = Vec::new();
    for (k,piece) in pieces.iter().enumerate() {
        if !matches!(piece,Piece::Face(..) | Piece::Corner(_)) { continue }
        let coefficients = |u: f64| piece.coefficients(u,motion).ok();
        let read: Vec<Option<Sinusoid>> = (0..=ROUND_READS).map(|i| coefficients(i as f64/ROUND_READS as f64)).collect();
        for i in 0..ROUND_READS {
            let (Some(x),Some(y)) = (read[i],read[i+1]) else { continue };
            let (u0,u1) = (i as f64/ROUND_READS as f64,(i+1) as f64/ROUND_READS as f64);
            let Some(u) = all_round(piece,motion,(u0,x),(u1,y)) else { continue };
            // the ring there and its outward normal's parts away from its axis and along it
            let (ring,[nr,nz]) = match piece {
                Piece::Face(_,s) => {
                    let (Ok(ring),Ok(at)) = (s.ring(u),s.at(u,0.)) else { continue };
                    let Ok(c) = envelope::contact(at,Motion::identity()) else { continue };
                    let n = outward(tool,at.position,c.normal);
                    (ring,[dot(n,ring.radial),dot(n,ring.axis)])
                }
                Piece::Corner(c) => (c.ring,c.normal(u)),
                _ => continue,
            };
            // where its normals meet its axis, on the turn's; and the way along the turn's axis
            // square to the ring's, toward its highest point (none where the axes lie along each other)
            if nr.abs() <= 1e-9 { continue }
            let pole: V = std::array::from_fn(|m| ring.center[m]-ring.radius*nz/nr*ring.axis[m]);
            if screw.radius(pole) > 1e-7*size { continue }
            let across = sub(screw.axis,scale(ring.axis,dot(screw.axis,ring.axis)));
            if norm(across) <= 1e-9 { continue }
            let mut round = Round {named:format!("a ring of {} in contact all round",piece.named()),
                ring:RingFrame {radial:crate::util::space::unit(across),..ring},normal:[nr,nz],turn:std::f64::consts::PI,
                of:Some((k,u)),pole,about:screw.axis,support:None};
            let (q,n) = round.at(0.);
            let away = dot(n,sub(q,pole)) > 0.;
            round.support = match piece {
                Piece::Face(_,s) => {
                    let far = distance(q,pole);
                    let beside: Vec<f64> = [u-1e-3,u+1e-3].into_iter().filter(|w| (0. ..=1.).contains(w))
                        .filter_map(|w| s.at(w,0.).ok().map(|p| distance(p.position,pole)-far)).collect();
                    (!beside.is_empty() && beside.iter().all(|&d| (d < 0.) == away && d != 0.)).then_some(away)
                }
                _ => Some(away),
            };
            found.push(round);
        }
    }
    found
}

/// The root of `round`'s piece at its station next beyond the ring from the ring's end `end` going
/// `dir` along the piece, the one at that end, and the way on: where a branch through that end goes.
fn arm(stations: &[Vec<f64>],rings: &[Vec<Ring>],round: &Round,end: usize,dir: isize) -> Option<((usize,usize,usize),isize)> {
    let (k,u) = round.of?;
    let q = round.at(end as f64).0;
    let i = if dir > 0 { stations[k].iter().position(|&s| s > u)? } else { stations[k].iter().rposition(|&s| s < u)? };
    let Ring::Roots(roots) = &rings[k][i] else { return None };
    let j = (0..roots.len()).min_by(|&a,&b| distance(roots[a].position,q).total_cmp(&distance(roots[b].position,q)))?;
    Some(((k,i,j),dir))
}

/// A flat face the motion keeps in its own plane (#684 O): a revolution's disc square to its axis
/// under a turn about a line along that axis or a slide square to it, or a prism's plane side
/// square to a turn's axis. Its contact `n·v` is nought all over it, so every point of it is in
/// contact and what it sweeps is a region of its own plane. Each of its points is carried onto
/// the motion's section where it stands across the sections (`across`: its distance from a turn's
/// axis, its offset along the face square to a slide), so the section reads the face as the
/// stretch of a line between where it stands least and most across them, and any line on the
/// face between those two points is a characteristic of it: the straight `line` the walk takes,
/// its stations the fraction of the way from its first end to its second, its sweep a strip of the
/// face's plane. A face beside it meets it in a sharp edge along the path of the point where the
/// face's own characteristic meets the flat's edge, which is an end of `line` (the fan between
/// them is in contact at that one point all round it, so no piece: `corners`, `prism`). Where
/// there is no such line, `line` says why: a ring, its hole across it; a revolution only partway
/// round; a face a turn's axis passes through.
#[derive(Clone,Debug)]
struct Flat { patch: usize,named: String,line: Result<[V;2],KernelError>,normal: V,
    /// Side-chart corners at the line's endpoints, retained by `side_line`.
    /// An endpoint in the interior of an edge, or on a disc, has no vertex.
    vertices: [Option<[usize;3]>;2] }

/// Why the walk ends where a prism's characteristic runs off its side over a cap it does not walk.
const OVER_CAP: &str = "runs over a cap of the prism, which the class walks only across a rim that is a line, of a prism \
    standing alone as the tool or placed, its profile one loop";
/// Why it ends where it runs off a half of a drafted prism's side across the crease at its parting
/// plane, where the side is no line.
const OVER_CREASE: &str = "runs across the crease where the prism's halves meet at its parting plane, on a side that is no \
    line, which the class does not walk";
/// Why it ends where a silhouette ruling's end is reached: under a slide, or a screw along the
/// extrusion, a cap is in contact all over or nowhere, and its rims' silhouettes meet the sides' at
/// the prism's vertices.
const SILHOUETTE_OVER_CAP: &str = "runs over a cap of the prism, which the class does not walk under a slide, or a screw along \
    the prism's extrusion: there the silhouette turns at a vertex of the prism, a sharp edge of the sweep (not built)";
/// Why it ends where a corner's, a rim's or a crease's root runs off its line at a vertex some edge
/// of which is no fan the walk reads (a concave corner, a side no line, a cap it does not walk):
/// at one every edge of which is, it goes on round the vertex (`Junction::Vertex`, #721 G1).
const VERTEX: &str = "runs into a vertex of the prism, where a corner meets a cap or a crease, along whose path the sweep has \
    a sharp edge (not built)";
/// Why it ends where a flat face's line runs off it onto no face whose characteristic meets it there.
const OFF_FLAT: &str = "runs off the flat face's line where no face beyond it takes the characteristic on (a vertex of \
    the prism, or a face that does not touch there), which the class does not walk";
/// Why it ends where a cap's contact line meets the cap's edge but no rim the walk reads.
const OFF_CAP: &str = "leaves the cap's contact line at a vertex of the profile, or over the rim of a side that is no line, \
    which the class does not walk";

/// A corner of the profile between its faces `names`, as a message names it.
fn corner_named(names: &[String;2]) -> String { format!("the corner of `{}` and `{}`",names[0],names[1]) }

impl Piece {
    /// The piece as a message names it.
    fn named(&self) -> String {
        match self {
            Piece::Face(_,s) => format!("`{}`",s.name),
            Piece::Corner(c) => corner_named(&c.names),
            Piece::Ruled(r) => r.ruling.named(),
            Piece::Line(line) => line.named.clone(),
            Piece::Flat(flat) => flat.named.clone(),
            Piece::Round(round) => round.named.clone(),
        }
    }

    /// The edge or side carrying this piece, also for a whole ruling in contact.
    fn ruling(&self) -> Option<&Ruling> { match self {
        Piece::Ruled(r) => Some(&r.ruling),Piece::Line(Line {of:LineOf::Whole(r),..}) => Some(r),_ => None,
    } }

    /// **The sine of the angle between the characteristic and `screw`'s velocity at `node`** (S3,
    /// #1119), nought where the sweep folds, read in closed form from the piece alone: on a face its
    /// contact's own tangent there (`smooth::contact_tangent`) and signed by `F″`
    /// (`smooth::second_rate_of`), less than nothing where the tool at the instants beside holds the
    /// point within it, past a fold; along an edge, a line or a ring all in contact the piece's own
    /// way, and not signed — a fan's normals turn through it in no length, its `F″` unbounded above,
    /// and a line's or a ring's normals are its face's all along it. None where it is not defined.
    fn edgewise(&self,node: &Node,screw: &Screw) -> Option<f64> {
        let (p,v) = (node.position,screw.velocity(node.position));
        let sine = |t: V| { let x = norm(cross(t,v))/(norm(t)*norm(v)); x.is_finite().then_some(x) };
        let round = |ring: &RingFrame| sine(cross(ring.axis,sub(p,ring.center)));
        let curved = |s: envelope::SurfacePoint,second: (V,V,V),flip: bool| {
            let omega = scale(screw.axis,screw.ratio);
            let bend = super::smooth::second_rate_of([s.du,s.dv],|| second,v,[0.;3],omega)?;
            let sine = sine(super::smooth::contact_tangent([s.du,s.dv],second,v,omega)?)?;
            Some(if (bend < 0.) != flip { -sine } else { sine })
        };
        match self {
            Piece::Face(_,s) => {
                // (its chart's normal turned out of the tool, as the node's is)
                let s = s.full();
                let at = s.at(node.u,s.turn_of(p)?).ok()?;
                curved(at,s.second(node.u,s.turn_of(p)?,&at)?,dot(cross(at.du,at.dv),node.normal) < 0.)
            }
            Piece::Ruled(Ruled {ruling:Ruling::Side {surface,flip,..},..}) => {
                let u = self.parameter(node.u)?;
                let foot = surface.at(u,0.).ok()?;
                let v = (dot(sub(p,foot.position),foot.dv)/dot(foot.dv,foot.dv)).clamp(0.,1.);
                let at = surface.at(u,v).ok()?;
                curved(at,ToolSurface::Extruded(surface.clone()).second(u,v,&at)?,*flip)
            }
            Piece::Ruled(Ruled {ruling:Ruling::Rib {ends,..} | Ruling::Rim {ends,..},..}) | Piece::Line(Line {ends,..}) => sine(sub(ends[1],ends[0])),
            Piece::Flat(flat) => { let [a,b] = flat.line.as_ref().ok()?; sine(sub(*b,*a)) }
            Piece::Corner(corner) => round(&corner.ring),
            Piece::Round(ring) => round(&ring.ring),
        }
    }

    /// The parameter of its ruling at station `u`, where it is a ruled piece.
    fn parameter(&self,u: f64) -> Option<f64> { match self { Piece::Ruled(r) => Some(r.parameter(u)),_ => None } }

    /// The face of the tool it is (`Tool::faces`), where it is one.
    fn patch(&self) -> Option<usize> {
        match self {
            Piece::Face(k,_) | Piece::Ruled(Ruled {ruling:Ruling::Side {patch:k,..},..}) | Piece::Flat(Flat {patch:k,..}) => Some(*k),
            _ => None,
        }
    }

    /// Which cap's contact line it is (0 the prism's `start`, 1 its `end`), where it is one.
    fn cap(&self) -> Option<usize> { match self { Piece::Line(Line {of:LineOf::Cap(c,_),..}) => Some(*c),_ => None } }

    /// The lined side (`Ruled::lined`) whose ruling in contact all along it it is, where it is one.
    fn lined(&self) -> Option<usize> { match self {
        Piece::Line(Line {of:LineOf::Whole(Ruling::Side {patch,..}),..}) => Some(*patch),_ => None,
    } }

    /// Whether it is a fan: a convex corner's, a cap's rim's or a crease's, every normal between
    /// two faces' carried at its points.
    fn fan(&self) -> bool { matches!(self,Piece::Corner(_) | Piece::Ruled(Ruled {ruling:Ruling::Rib {..} | Ruling::Rim {..},..})) }

    /// The edge of `Tool::edges` whose convex corner's fan it is, where it is one.
    fn edge(&self) -> Option<usize> {
        match self {
            Piece::Corner(Corner {edge,..}) => Some(*edge),
            _ => match self.ruling() { Some(Ruling::Rib {edge,..}) => Some(*edge),_ => None },
        }
    }

    /// Which end of it (its first station's, 0, or its last's, 1) meets side `patch`, where it is
    /// a cap's rim or a crease that side runs to (#684 AE, AG).
    fn rim_of(&self,patch: usize) -> Option<f64> {
        match self.ruling() {
            Some(Ruling::Rim {side,across,..}) =>
                if *side == patch { Some(0.) } else if *across == Across::Half(patch) { Some(1.) } else { None },
            _ => None,
        }
    }

    /// Which end of side `patch`'s rulings (its `v`, 0 or 1) it meets, where it is a cap's rim or a
    /// crease that side runs to: a rim at the side's end it lies on, a crease at the half above's
    /// first (#684 AE, AG).
    fn rim_end(&self,patch: usize) -> Option<usize> {
        match self.ruling() {
            Some(Ruling::Rim {side,end,across,..}) =>
                if *side == patch { Some(*end) } else if *across == Across::Half(patch) { Some(0) } else { None },
            _ => None,
        }
    }

    /// Why the walk ends where a ring of the piece has no root: past a revolved face's rings, over
    /// a prism's cap, or at a vertex of the prism where a corner's, a rim's or a crease's root runs
    /// off its line.
    fn off(&self) -> &'static str {
        match self {
            Piece::Ruled(Ruled {ruling:Ruling::Side {..},..}) => OVER_CAP,
            Piece::Ruled(_) => VERTEX,
            Piece::Line(_) => SILHOUETTE_OVER_CAP,
            Piece::Flat(_) => OFF_FLAT,
            _ => "leaves its face's rings",
        }
    }

    /// The coefficients of the contact equation `a cos + b sin + c` of a revolution's ring at
    /// station `u` under `motion` (a corner's, under the walk's motion its fan was read at). A
    /// prism's piece has none: its ruling's contact is linear along it (`Ruled::root`, S1 `rulings`).
    fn coefficients(&self,u: f64,motion: Motion) -> Result<Sinusoid,Error> {
        match self {
            Piece::Face(_,s) => s.contact_coefficients(u,motion),
            Piece::Corner(c) => {
                let [nr,nz] = c.normal(u);
                let [r,z] = c.parts;
                Ok(Sinusoid {a:nr*r.a+nz*z.a,b:nr*r.b+nz*z.b,c:nr*r.c+nz*z.c})
            }
            Piece::Ruled(_) | Piece::Line(_) | Piece::Flat(_) | Piece::Round(_) => Err(Error::Degenerate),
        }
    }

    /// The point of a revolution's ring at station `u` a fraction `turn` of the way round it.
    fn around(&self,u: f64,turn: f64) -> Option<V> {
        match self {
            Piece::Face(_,s) => { let [v0,v1] = s.domain()[1]; s.at(u,v0+(v1-v0)*turn).ok().map(|p| p.position) }
            Piece::Corner(c) => Some(c.ring.at(std::f64::consts::TAU*turn).0),
            Piece::Ruled(_) | Piece::Line(_) | Piece::Flat(_) | Piece::Round(_) => None,
        }
    }
}

/// A prism's side or convex corner read ruling by ruling (#684 M): a side's rulings are the lines
/// along it from one cap to the other, one through each point of its edge; a corner's one ruling
/// is the line its two sides share, carrying every normal between theirs, a station on it a normal
/// of its fan as a revolution's corner's is. A ruling's points move as one affine field moves
/// them and its normal is one (a drafted side's too, #684 G), so the contact `n·v` is linear along
/// it: one root, where its values at the ruling's two ends say, or none on the tool where that
/// lies past a cap. Its stations are spread along the characteristic by length (`lengths`, read
/// at `RULED_READS` parameters, a point's root held a quarter of the ruling past either cap, and
/// each turn of its normal counted as the ruling's length over a half turn), so a root running out
/// along the rulings toward a cap, as a corner's does where its fan's normal turns toward one
/// square to the motion, is sampled as finely there as anywhere. `speed` is how fast the tool's
/// points move, what a contact is nought against (`NOUGHT`). `crossings` are the stations where a
/// side's root reaches a ruling's end at a cap's rim or a crease the walk crosses (#684 AE, AG).
/// A side is `lined` where the motion moves each of its rulings square to its normal alike: its
/// contact is the same all along each ruling, so no ruling has one root, and it touches along the
/// whole rulings where that is nought, each walked as a `Line` (#684 AF).
#[derive(Clone,Debug)]
struct Ruled { ruling: Ruling,speed: f64,lengths: Vec<f64>,crossings: Vec<f64>,lined: bool }

#[derive(Clone,Debug)]
enum Ruling {
    /// Patch `patch`, a side, its normal `du × dv` turned out of the tool where `flip` says.
    Side { patch: usize,surface: ExtrudedSurface,flip: bool },
    /// The convex corner edge `edge` of `Tool::edges` is: its sides' names, its ruling's
    /// ends (at the first side's `v` 0 and 1) and the outward normals of its sides there.
    Rib { edge: usize,names: [String;2],ends: [V;2],normals: [V;2] },
    /// A convex edge where a plane side `side` ends at its `v` = `end` (#684 AE, AG): a cap's rim,
    /// where the side meets the prism's cap, or a crease, where a drafted prism's half meets the
    /// other half at its parting plane. Its one ruling is the side's edge there, its stations the
    /// normals of its fan, turned from the side's (0) to the cap's or the other half's (1), as a
    /// corner's are.
    Rim { side: usize,end: usize,across: Across,names: [String;2],ends: [V;2],normals: [V;2] },
}

/// What a rim's fan turns onto from its side: cap `0` (the prism's `start`) or `1` (its `end`), or
/// the half of a drafted side beyond its parting plane, patch `usize`, at its `v` 0.
#[derive(Clone,Copy,Debug,PartialEq)]
enum Across { Cap(usize),Half(usize) }

/// How far either side of a ruling in contact all along it S1 reads the rulings beside it, in
/// stations (`rulings`): far enough that their contacts stand clear of `NOUGHT`.
const BESIDE: f64 = 1e-4;
/// How many parameters along a ruled piece its stations' lengths are read at.
const RULED_READS: usize = 256;
/// How small a ruling's contact is, against how fast the tool's points move, to read as nought.
const NOUGHT: f64 = 1e-9;

impl Ruling {
    /// The piece as a message names it.
    fn named(&self) -> String {
        match self {
            Ruling::Side {surface,..} => format!("`{}`",surface.name),
            Ruling::Rib {names,..} => corner_named(names),
            Ruling::Rim {names,across:Across::Cap(_),..} => format!("the rim where `{}` meets `{}`",names[0],names[1]),
            Ruling::Rim {names,across:Across::Half(_),..} => format!("the crease across `{}`",names[0]),
        }
    }

    /// A fixed edge whose endpoint contacts are positive multiples for every fan
    /// normal. It has no ordinary root on the edge: only whole rulings where both
    /// contacts vanish. Opposite multiples put a root inside the edge and branch
    /// there, so they stay with S1's refusal.
    fn isolated(&self,motion: Motion,speed: f64) -> bool {
        if !matches!(self,Ruling::Rib {..} | Ruling::Rim {..}) { return false }
        let (Some(a),Some(b)) = (self.line(0.),self.line(1.)) else { return false };
        let (a,b) = (contact(motion,a),contact(motion,b));
        // the contact at each end of the edge, a column per fan normal: parallel and alike in sign
        use crate::plane2::{cross,dot,norm};
        let (u,v) = ([a[0],b[0]],[a[1],b[1]]);
        let size = norm(u)*norm(v);
        size > NOUGHT*NOUGHT*speed*speed && dot(u,v) > 0. && cross(u,v).abs() <= 1e-12*size
    }

    /// The ruling at parameter `x` along the piece (its side's edge, or its fan's turn): its ends,
    /// and the outward normal along it.
    fn line(&self,x: f64) -> Option<(V,V,V)> {
        match self {
            Ruling::Side {surface,flip,..} => {
                let (a,b) = (surface.at(x,0.).ok()?,surface.at(x,1.).ok()?);
                let n = envelope::contact(a,Motion::identity()).ok()?.normal;
                Some((a.position,b.position,if *flip { n.map(|c| -c) } else { n }))
            }
            Ruling::Rib {ends,normals,..} | Ruling::Rim {ends,normals,..} =>
                Some((ends[0],ends[1],crate::util::space::slerp(normals[0],normals[1],x))),
        }
    }
}

/// The contact `n·v` under `motion` at the two ends `a` and `b` of a ruling whose normal is `n`.
fn contact(motion: Motion,(a,b,n): (V,V,V)) -> [f64;2] {
    let n = motion.vector(n);
    [a,b].map(|p| dot(n,motion.velocity(p)))
}

/// Where along a ruling its contact, `c` at its two ends and linear between, is nought: none where
/// it is the same all along.
fn nought_at(c: [f64;2]) -> Option<f64> { (c[0] != c[1]).then(|| c[0]/(c[0]-c[1])) }

impl Ruled {
    /// A piece, its stations spread along its characteristic under `motion`.
    fn new(ruling: Ruling,motion: Motion,speed: f64) -> Ruled {
        let lines: Vec<Option<(V,V,V)>> = (0..=RULED_READS).map(|i| ruling.line(i as f64/RULED_READS as f64)).collect();
        let size = lines.iter().flatten().map(|(a,b,_)| distance(*a,*b)).fold(0_f64,f64::max);
        // each ruling's root, held a quarter of the ruling past either cap, and its normal
        let points: Vec<Option<(V,V)>> = lines.into_iter().map(|line| line.map(|(a,b,n)| {
            let v = nought_at(contact(motion,(a,b,n))).unwrap_or(f64::INFINITY);
            (crate::util::space::lerp(a,b,v.clamp(-0.25,1.25)),n)
        })).collect();
        let mut lengths = vec![0.];
        for w in points.windows(2) {
            let step = match (w[0],w[1]) {
                (Some((p,m)),Some((q,n))) => distance(p,q)+size/std::f64::consts::PI*dot(m,n).clamp(-1.,1.).dacos(),
                _ => 0.,
            };
            lengths.push(lengths.last().expect("a length")+step+1e-3*size/RULED_READS as f64);
        }
        let total = *lengths.last().expect("a length");
        Ruled {ruling,speed,lengths:lengths.into_iter().map(|l| l/total).collect(),crossings:Vec::new(),lined:false}
    }

    /// The station at parameter `x` along the piece, as `parameter` reads it back.
    fn station(&self,x: f64) -> f64 {
        let f = (x*RULED_READS as f64).clamp(0.,RULED_READS as f64);
        let i = (f.floor() as usize).min(RULED_READS-1);
        self.lengths[i]+(self.lengths[i+1]-self.lengths[i])*(f-i as f64)
    }

    /// The piece with the stations where its root reaches its rulings' ends `ends` (each 0 or 1,
    /// a `v` of its side, or an end of a fan's ruling, a vertex of the prism, #721 G1) among its
    /// `crossings`: where the contact at that end is nought, read at `RULED_READS` parameters and
    /// refined between two that differ in sign.
    fn crossing(mut self,motion: Motion,ends: &[usize]) -> Ruled {
        for &end in ends {
            let at = |x: f64| self.ruling.line(x).map(|line| contact(motion,line)[end]);
            let found: Vec<f64> = noughts(&at).into_iter().map(|x| self.station(x)).collect();
            self.crossings.extend(found);
        }
        self.crossings.sort_by(f64::total_cmp);
        self.crossings.dedup();
        self
    }

    /// The parameter along the piece (its side's edge, or its fan's turn) at station `u`.
    fn parameter(&self,u: f64) -> f64 {
        if u <= 0. { return 0. }
        if u >= 1. { return 1. }
        let i = self.lengths.partition_point(|&l| l <= u).clamp(1,self.lengths.len()-1);
        let (a,b) = (self.lengths[i-1],self.lengths[i]);
        ((i-1) as f64+((u-a)/(b-a)).clamp(0.,1.))/RULED_READS as f64
    }

    /// The ruling at station `u`: its ends, and the outward normal along it.
    fn line(&self,u: f64) -> Option<(V,V,V)> { self.ruling.line(self.parameter(u)) }

    /// The contact `n·v` at the two ends of the ruling at station `u` under `motion`, each nought
    /// where it is within `NOUGHT` of it.
    fn contact(&self,u: f64,motion: Motion) -> Option<[f64;2]> {
        self.line(u).map(|line| contact(motion,line).map(|c| if c.abs() <= NOUGHT*self.speed { 0. } else { c }))
    }

    /// The root of the ruling at station `u`, and its normal: none where it lies past a cap, nor on
    /// a lined side (its contact is walked along its `Line`s), and refused where the whole ruling is
    /// in contact (S1 says where that is in the blank).
    fn root(&self,u: f64,motion: Motion) -> Result<Option<(V,V)>,Unrooted> {
        if self.lined { return Ok(None) }
        let (a,b,n) = self.line(u).ok_or(Unrooted::OffSide)?;
        let c = self.contact(u,motion).ok_or(Unrooted::OffSide)?;
        if c == [0.,0.] { return Err(Unrooted::Ruling) }
        Ok(nought_at(c).filter(|v| (-1e-12..=1.+1e-12).contains(v)).map(|v| (crate::util::space::lerp(a,b,v.clamp(0.,1.)),n)))
    }
}

/// A line of a prism every point of which is in contact: where the motion moves each ruling's
/// points alike (a slide; a screw along the prism's own extrusion), a side or a corner's fan is in
/// contact along the whole ruling at each root of `n·v` across it, the silhouette, and nowhere else
/// (#684 M); and on a cap, whose contact is linear across its plane, the stretch of the line where
/// that is nought within the profile, from one rim to another (`LineOf::Cap`, #684 AE); and on a
/// lined side (`Ruled::lined`), a ruling in contact all along it, from cap to cap (`LineOf::Whole`,
/// #684 AF). A station on it is the fraction of the way from its first end to its second. Whole ribs
/// and rims retain the same source topology as ruled fans (#721 G1b).
#[derive(Clone,Debug)]
struct Line { named: String,ends: [V;2],normal: V,of: LineOf }

/// What a `Line` lies on.
#[derive(Clone,Debug)]
enum LineOf {
    /// A cap's contact line: which cap it is on (0 the prism's `start`, 1 its `end`), and which of
    /// its ends are profile vertices, each a corner `[patch, profile end, ruling end]` in its side's
    /// chart.
    Cap(usize,[Option<[usize;3]>;2]),
    /// A whole ruling in contact: the side's, the corner's fan's or the rim's it is.
    Whole(Ruling),
}

/// The parameters of `[0, 1]` where `at` is nought: read at `RULED_READS` parameters, each a nought
/// read there or one refined between two that differ in sign, and none twice.
fn noughts(at: &dyn Fn(f64) -> Option<f64>) -> Vec<f64> {
    let x = |i: usize| i as f64/RULED_READS as f64;
    let read: Vec<Option<f64>> = (0..=RULED_READS).map(|i| at(x(i))).collect();
    let mut found = Vec::new();
    for i in 0..RULED_READS {
        let (Some(c0),Some(c1)) = (read[i],read[i+1]) else { continue };
        // a nought at a read parameter is the bracket's that ends there
        if c1 == 0. { found.push(x(i+1)) } else if c0 == 0. && i == 0 { found.push(x(0)) } else if c0*c1 < 0. {
            found.push(crate::util::roots::bracketed_root(at,x(i),c0,x(i+1),c1,1e-14))
        }
    }
    found
}

/// A convex corner of the tool's profile, turned to a circle: every normal between its two faces'
/// there is the tool's, so a point of the circle is on the boundary wherever one of them is square
/// to its velocity (the solver's `SweepContacts::at_point_normal_over` says the same for a moving point). Its
/// one ring is that circle, and a station on it `u` is a normal of the fan, turned from the first
/// face's outward normal (0) to the second's (1) in the plane through the axis: the ring's points
/// are the roots of the same `A cos θ + B sin θ + C = 0`, its coefficients the fan normal's
/// (`RingFrame::coefficients`). Where the two faces' characteristics meet the circle at different
/// points, the characteristic runs between them round the fan, and the sheet the fan makes is the
/// circle's own sweep, tangent to both faces' sheets.
#[derive(Clone,Debug)]
struct Corner {
    /// The edge of `Tool::edges` it is, and its two faces' names.
    edge: usize,
    names: [String;2],
    ring: RingFrame,
    /// The first face's outward normal's angle in the plane through the axis, from the radial
    /// direction toward the axis's, and how far the fan turns from it to the second's.
    from: f64,
    turn: f64,
    /// The ring's coefficients for a normal straight out from the axis and for one along it: a
    /// fan normal's are theirs in its two parts, the contact equation being linear in the normal.
    parts: [Sinusoid;2],
}

impl Corner {
    /// The fan's normal at station `u`, away from the axis and along it.
    fn normal(&self,u: f64) -> [f64;2] {
        let (s,c) = (self.from+self.turn*u).dsin_cos();
        [c,s]
    }

    /// The point of the circle at angle `theta`, and the fan's normal at station `u` there.
    fn at(&self,u: f64,theta: f64) -> (V,V) {
        let [nr,nz] = self.normal(u);
        let (position,e) = self.ring.at(theta);
        (position,std::array::from_fn(|k| nr*e[k]+nz*self.ring.axis[k]))
    }
}

/// The convex corners of the tool's profile, where two of its faces meet at an angle with the
/// tool's material within it: their normals there more than `LEAST_TURN` apart, and the chord of
/// `Tool::corner`'s probe in the material. A smooth join has no fan, and a concave
/// corner's sweep is no part of the boundary (T2 refuses one that reaches the blank); a corner on
/// the axis turns to no circle; and a corner beside one of `flats`, faces the motion keeps in their
/// own planes, is in contact at one point all round its fan or nowhere, a sharp edge of the sweep
/// the walk steps across (#684 O). Each corner's ring is read under `motion`, the walk's.
fn corners(contacts: &Sweep,tool: &dyn Material,motion: Motion,flats: &[usize]) -> Vec<Corner> {
    let normal = |s: &RevolvedSurface,u: f64,v: f64| -> Option<(V,V)> {
        let p = s.at(u,v).ok()?;
        Some((p.position,envelope::contact(p,Motion::identity()).ok()?.normal))
    };
    contacts.edges().iter().enumerate().filter_map(|(edge,e)| {
        let ([a,b],[ua,ub]) = (e.patches,e.ends);
        // beside a flat face the motion keeps in its own plane, the fan is in contact at one point
        // all round it, or nowhere (`Flat`): the sharp edge between the flat's sweep and the face's
        if flats.contains(&a) || flats.contains(&b) { return None }
        let (sa,sb) = (contacts.patches().get(a)?.revolved()?,contacts.patches().get(b)?.revolved()?);
        let ring = sa.ring(ua).ok()?;
        // each face's normal at the corner, in the half-plane of the ring's start, turned out of the
        // tool as it is in the face's middle, where nothing else is near: the chart orients it the
        // same way all along the face (the second face read in the first's half-plane, wherever its
        // chart starts, #721 F1d)
        let start = sa.at(ua,0.).ok()?.position;
        let out = |s: &RevolvedSurface,u: f64| -> Option<f64> {
            let v = s.turn_of(start)?;
            let (_,n) = normal(s,u,v)?;
            let (p,m) = normal(s,0.5,v)?;
            let n = if dot(outward(tool,p,m),m) < 0. { n.map(|x| -x) } else { n };
            Some(dot(n,ring.axis).datan2(dot(n,ring.radial)))
        };
        let (from,to) = (out(sa,ua)?,out(sb,ub)?);
        let turn = (to-from+std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)-std::f64::consts::PI;
        if turn.abs() <= LEAST_TURN { return None }
        let (_,[pa,pb]) = contacts.corner(e)?;
        let chord: V = std::array::from_fn(|k| 0.5*(pa[k]+pb[k]));
        if !(tool.value(chord) < 0.) { return None }
        let part = |nr: f64,nz: f64| ring.coefficients(nr,nz,motion);
        Some(Corner {edge,names:[sa.name.clone(),sb.name.clone()],ring,from,turn,parts:[part(1.,0.),part(0.,1.)]})
    }).collect()
}

/// Whether the plane face through `points` (three not on one line say it of the whole plane),
/// whose normal is `n`, is kept in its own plane by `motion`: its contact `n·v` nought at each,
/// against how fast the tool's points move.
fn kept(motion: Motion,points: &[V],n: V,speed: f64) -> bool {
    points.len() >= 3 && points.iter().all(|&p| contact(motion,(p,p,n))[0].abs() <= NOUGHT*speed)
}

/// How far across the motion's sections the point `p` of a flat face whose normal is `n` stands:
/// its distance from a turn's axis, or its offset along the face square to a slide.
fn across(screw: &Screw,n: V,p: V) -> f64 {
    if screw.is_turn() { screw.radius(p) } else { dot(p,crate::util::space::unit(cross(screw.axis,n))) }
}

/// Why a flat face a turn's axis passes through has no line across it.
const THROUGH: &str = "is kept in its own plane with the turn's axis through it, so it sweeps across the axis, which the \
    class does not read across";

/// Revolution `k`'s face `s` as a flat one `motion` keeps in its own plane (`Flat`), where it is
/// one: a disc, its line the diameter from where it stands least across the motion's sections to
/// where it stands most — square to a slide, or along the line from a turn's axis through its
/// centre. A ring, a revolution only partway round and a disc a turn's axis passes through have
/// no line (`Flat::line`).
fn revolved_flat(k: usize,s: &RevolvedSurface,tool: &dyn Material,motion: Motion,screw: &Screw,speed: f64) -> Option<Flat> {
    let (centre,axis,radii,whole) = s.flat()?;
    let [v0,v1] = s.domain()[1];
    let rim = if radii[1] >= radii[0] { 1. } else { 0. };
    let points: Vec<V> = [0.,1./3.,2./3.].iter().filter_map(|&v| s.at(rim,v0+(v1-v0)*v).ok().map(|p| p.position)).collect();
    if !kept(motion,&points,axis,speed) { return None }
    let middle = s.at(0.5,v0+(v1-v0)*0.5).ok()?.position;
    let normal = outward(tool,middle,axis);
    let radius = radii[0].max(radii[1]);
    let line = if !whole { Err(KernelError::failed("is kept in its own plane but turned only partway round, which the class does not read across")) }
        else if radii[0].min(radii[1]) > 1e-9*radius { Err(KernelError::failed("is a ring kept in its own plane, the line across it crossing its hole, \
            which the class does not read across")) }
        else {
            let w = if screw.is_turn() { let q = sub(centre,screw.origin); sub(q,scale(screw.axis,dot(q,screw.axis))) }
                else { cross(screw.axis,normal) };
            if screw.is_turn() && !(norm(w) > radius*(1.+1e-9)) { Err(KernelError::failed(THROUGH)) } else {
                let w = scale(crate::util::space::unit(w),radius);
                Ok([sub(centre,w),crate::util::space::add(centre,w)])
            }
        };
    Some(Flat {patch:k,named:format!("`{}`",s.name),line,normal,vertices:[None;2]})
}

/// A prism's plane side, its corners `q` in order round it and its outward normal `n`, as a flat
/// face the motion keeps in its own plane (`Flat`): its line from its point nearest a turn's axis
/// (on one of its edges, the axis passing outside it) to its corner farthest, or from its corner
/// least across a slide to its corner most. Every point between is on the side (it is convex),
/// and the line's distance from the axis only grows along it.
fn side_line(screw: &Screw,n: V,q: [V;4]) -> Result<([V;2],[Option<usize>;2]),KernelError> {
    let at = |p: V| across(screw,n,p);
    let far = (0..4).fold(0,|a,b| if at(q[b]) > at(q[a]) { b } else { a });
    if !screw.is_turn() {
        let near = (0..4).fold(0,|a,b| if at(q[b]) < at(q[a]) { b } else { a });
        return Ok(([q[near],q[far]],[Some(near),Some(far)]))
    }
    // the axis's foot in the side's plane, outside the side
    let foot = crate::util::space::add(screw.origin,scale(screw.axis,screw.height(q[0])));
    let sides: Vec<f64> = (0..4).map(|k| dot(cross(sub(q[(k+1)%4],q[k]),sub(foot,q[k])),n)).collect();
    if sides.iter().all(|&x| x >= 0.) || sides.iter().all(|&x| x <= 0.) { return Err(KernelError::failed(THROUGH)) }
    let nearest = (0..4).map(|k| {
        let next = (k+1)%4;
        let d = sub(q[next],q[k]);
        let t = dot(sub(foot,q[k]),d)/dot(d,d);
        if t <= 0. { (q[k],Some(k)) } else if t >= 1. { (q[next],Some(next)) }
        else { (add(q[k],scale(d,t)),None) }
    }).fold((q[0],Some(0)),|a,b| if distance(b.0,foot) < distance(a.0,foot) { b } else { a });
    Ok(([nearest.0,q[far]],[nearest.1,Some(far)]))
}

/// S1 of a flat face the motion keeps in its own plane that the walk cannot read across
/// (`Flat::line`): refused where a point of it (`at`, read across a 17 × 17 net of its parameters)
/// enters the blank; one clear of it is no part of the boundary there.
fn unread_clear(flat: &Flat,at: &dyn Fn(f64,f64) -> Option<V>,enters: &dyn Fn(V) -> Option<f64>,family: &Trajectory) -> Result<(),Failure> {
    let Err(why) = &flat.line else { return Ok(()) };
    let entering = (0..=16).flat_map(|i| (0..=16).map(move |j| (i as f64/16.,j as f64/16.))).filter_map(|(u,v)| at(u,v))
        .find_map(|p| enters(p).map(|t| (t,p)));
    match entering {
        Some((t,p)) => Err((Row::Regular,format!("{} {why}",flat.named),witness(family,Some(t),p))),
        None => Ok(()),
    }
}

/// A prism's pieces (#684 M): its sides (`ToolSurface::Extruded`, a drafted prism's too) and the
/// convex corners where two of them meet, their normals more than `LEAST_TURN` apart and the chord
/// just inside them halfway between the caps (`Tool::corner`) in the material (a concave
/// corner's sweep is no part of the boundary, and T2 refuses one that reaches the blank).
///
/// Under a turn or a screw about any line but the prism's own extrusion, each piece is read ruling
/// by ruling (`Ruled`), and the folds a side's root runs onto partway along it are pieces too, each
/// its line read as a corner's ruling is (`Ruling::Rim`): where a drafted prism runs both ways
/// from its parting plane, the convex crease across each plane side there, whose fan turns from
/// the half below's normal to the half above's (#684 AG); and where the tool is a prism standing
/// alone (`caps`), the rims where its plane sides meet its caps, and on each cap its contact line,
/// `n·v` being linear across the cap's plane, within the profile from rim to rim (#684 AE). A
/// side's stations take in those where its root reaches a ruling's end at such a fold
/// (`Ruled::crossing`), so the walk steps onto it there. Otherwise a cap is not walked: T1 asks
/// that it stay clear of the blank (the solver's admission, row T1). A plane side whose normal lies in the plane
/// of the axis and its rulings is lined (`Ruled::lined`): the motion moves each ruling square to its
/// normal alike, so each ruling's contact is the same all along it, and the side touches along the
/// whole rulings where that is nought, each a `Line` from cap to cap, walked onto off a rim's fan
/// and off onto one (#684 AF).
///
/// A plane side a turn keeps in its own plane, square to its axis, is a `Flat` walked across its
/// line (`side_line`), and no rib, rim or crease beside it is a piece: its fan is in contact at one
/// point all round, or nowhere (#684 O).
///
/// Where the motion moves every point of each ruling alike — a slide, or a screw along the
/// extrusion — the contact is the same all along each ruling, so the rulings in contact are whole:
/// the silhouette, a ruling at each root of `n·v` across each side and each corner's fan (`Line`),
/// read at `RULED_READS` parameters and refined between two that differ in sign. A piece in
/// contact all over there (a side along the slide, a corner moving along itself) is refused where
/// its path enters the blank (S1): every point of it is on the boundary, the face kept in its own
/// plane, whose line across the slide runs between vertices of the prism.
fn prism(contacts: &Sweep,tool: &dyn Material,motion: Motion,screw: &Screw,speed: f64,caps: bool,
    enters: &dyn Fn(V) -> Option<f64>) -> Result<Vec<Piece>,Failure> {
    let sides: Vec<(usize,&ExtrudedSurface)> = contacts.patches().iter().enumerate()
        .filter_map(|(k,s)| match s { ToolSurface::Extruded(e) => Some((k,e)),_ => None }).collect();
    if sides.is_empty() { return Ok(Vec::new()) }
    // each side's normal turned out of the tool as it is in the side's middle, where nothing else
    // is near: the chart orients it the same way all along the side
    let mut rulings: Vec<Ruling> = sides.iter().map(|&(patch,surface)| {
        let flip = surface.at(0.5,0.5).ok().and_then(|p| envelope::contact(p,Motion::identity()).ok()
            .map(|c| dot(outward(tool,p.position,c.normal),c.normal) < 0.)).unwrap_or(false);
        Ruling::Side {patch,surface:surface.clone(),flip}
    }).collect();
    // the motion moves a ruling's points alike where it turns nothing about any line across it:
    // `v(b) − v(a) = ω × (b − a)`, nought under a slide or for a ruling along the screw's axis
    let alike = screw.is_slide() || sides.iter().all(|(_,s)| [0.,0.5,1.].iter().all(|&x| match (s.at(x,0.),s.at(x,1.)) {
        (Ok(a),Ok(b)) => { let d = sub(b.position,a.position); norm(cross(screw.axis,d)) <= NOUGHT*norm(d) }
        _ => false,
    }));
    // the plane sides the motion keeps in their own planes, a turn's axis square to them (#684 O):
    // walked across their lines, and no fan beside one walked (under a slide, `silhouette` refuses
    // one in the blank)
    let flat: Vec<usize> = if alike { Vec::new() } else { rulings.iter().filter_map(|r| {
        let Ruling::Side {patch,surface,..} = r else { return None };
        let (Some((a,b,n)),Some((c,_,_))) = (r.line(0.),r.line(1.)) else { return None };
        (surface.straight() && kept(motion,&[a,b,c],n,speed)).then_some(*patch)
    }).collect() };
    for (edge,e) in contacts.edges().iter().enumerate() {
        let ([a,b],[ua,ub]) = (e.patches,e.ends);
        if flat.contains(&a) || flat.contains(&b) { continue }
        let (Some(ia),Some(ib)) = (sides.iter().position(|(k,_)| *k == a),sides.iter().position(|(k,_)| *k == b)) else { continue };
        let (Some((p0,p1,na)),Some((_,_,nb))) = (rulings[ia].line(ua),rulings[ib].line(ub)) else { continue };
        if dot(na,nb).clamp(-1.,1.).dacos() <= LEAST_TURN { continue }
        let Some((_,[pa,pb])) = contacts.corner(e) else { continue };
        if !(tool.value(crate::util::space::lerp(pa,pb,0.5)) < 0.) { continue }
        rulings.push(Ruling::Rib {edge,names:[sides[ia].1.name.clone(),sides[ib].1.name.clone()],ends:[p0,p1],normals:[na,nb]});
    }
    let mut lines: Vec<Line> = Vec::new();
    // a plane side's outward normal, the same all along it
    let normal = |patch: usize| rulings.iter().find(|r| matches!(r,Ruling::Side {patch:p,..} if *p == patch)).and_then(|r| r.line(0.5))
        .map(|(_,_,n)| n);
    let mut rims: Vec<Ruling> = Vec::new();
    // each crease where a drafted prism's halves meet at its parting plane, the half below's edge
    // at its `v = 1`, its fan turned from that half's normal to the half above's (#684 AG)
    for &[below,above] in contacts.creases() {
        let Some(&(_,s)) = sides.iter().find(|(k,_)| *k == below).filter(|_| !flat.contains(&below) && !flat.contains(&above)) else { continue };
        let (Some(na),Some(nb)) = (normal(below),normal(above)) else { continue };
        if !s.straight() || dot(na,nb).clamp(-1.,1.).dacos() <= LEAST_TURN { continue }
        let (Ok(a),Ok(b)) = (s.at(0.,1.),s.at(1.,1.)) else { continue };
        rims.push(Ruling::Rim {side:below,end:1,across:Across::Half(above),names:[s.name.clone(),s.name.clone()],
            ends:[a.position,b.position],normals:[na,nb]});
    }
    // a lone prism's caps (#684 AE): each plane side's rim on each, the side's edge at its `v` 0 or
    // 1, its fan turned from the side's normal to the cap's; and each cap's contact line
    if caps { for surface in contacts.patches() {
        let (ToolSurface::Cap(cap),Some(c)) = (surface,surface.cap()) else { continue };
        let Ok(p) = surface.at(0.5,0.5) else { continue };
        // `du × dv` is a cap's outward normal (`CapSurface`)
        let n = crate::util::space::unit(cross(p.du,p.dv));
        for &(patch,s) in sides.iter().filter(|(k,_)| !flat.contains(k)) {
            let Some(ns) = normal(patch).filter(|_| s.straight()) else { continue };
            let (Ok(a),Ok(b)) = (s.at(0.,c as f64),s.at(1.,c as f64)) else { continue };
            // (a side's edge on this cap's plane: a half of a prism drafted both ways ends at the
            // crease at its other `v`, #721 F1d)
            let off = |q: V| dot(sub(q,p.position),n).abs();
            if off(a.position).max(off(b.position)) > 1e-9*(1.+norm(a.position)+norm(b.position)) { continue }
            rims.push(Ruling::Rim {side:patch,end:c,across:Across::Cap(c),names:[s.name.clone(),cap.name.clone()],
                ends:[a.position,b.position],normals:[ns,n]});
        }
        lines.extend(cap_lines(tool,surface,c,n,&sides,motion));
    } }
    // Read a whole ruling wherever its contact is constant along its length, whether
    // the ruling belongs to a side, a rib, or a cap's rim. Keep its source as topology.
    let mut lined = Vec::new();
    for (k,r) in rulings.iter().chain(&rims).enumerate() {
        let reads = || (0..=RULED_READS).filter_map(|i| r.line(i as f64/RULED_READS as f64).map(|l| contact(motion,l)));
        if !reads().all(|c| (c[0]-c[1]).abs() <= NOUGHT*speed) && !r.isolated(motion,speed) { continue }
        if !alike && reads().all(|c| c[0].abs() <= NOUGHT*speed) { continue }
        for line in silhouette(contacts,r,motion,speed,enters)? {
            let near = 1e-9*distance(line.ends[0],line.ends[1]);
            if !lines.iter().any(|l| distance(l.ends[0],line.ends[0]) <= near && distance(l.ends[1],line.ends[1]) <= near) {
                lines.push(line);
            }
        }
        lined.push(k);
    }
    // each side's stations where its root reaches a rim or a crease above
    let ends = |patch: usize| -> Vec<usize> { rims.iter().filter_map(|r| match *r {
        Ruling::Rim {side,end,..} if side == patch => Some(end),
        Ruling::Rim {across:Across::Half(other),..} if other == patch => Some(0),
        _ => None,
    }).collect() };
    let mut pieces: Vec<Piece> = Vec::with_capacity(rulings.len()+rims.len()+lines.len());
    for (k,r) in rulings.into_iter().chain(rims.iter().cloned()).enumerate() { pieces.push(match r {
        // a flat side: its line from its point nearest the turn's axis to its corner farthest
        Ruling::Side {patch,ref surface,..} if flat.contains(&patch) => {
            let Some((_,_,n)) = r.line(0.5) else { continue };
            let corners = [(0.,0.),(1.,0.),(1.,1.),(0.,1.)].map(|(x,y)| surface.at(x,y).map(|p| p.position));
            let found = match corners { [Ok(a),Ok(b),Ok(c),Ok(d)] => side_line(screw,n,[a,b,c,d]),_ => Err(KernelError::failed("is read off its side")) };
            let vertices = found.as_ref().map_or([None;2],|(_,ends)| ends.map(|end| end.map(|i| {
                let [u,v] = [[0,0],[1,0],[1,1],[0,1]][i];
                [patch,u,v]
            })));
            let flat = Flat {patch,named:r.named(),line:found.map(|(line,_)| line),normal:n,vertices};
            unread_clear(&flat,&|x,y| surface.at(x,y).ok().map(|p| p.position),enters,contacts.motion())?;
            Piece::Flat(flat)
        }
        _ if lined.contains(&k) => Piece::Ruled(Ruled {lined:true,..Ruled::new(r,motion,speed)}),
        Ruling::Side {patch,..} => { let ends = ends(patch); Piece::Ruled(Ruled::new(r,motion,speed).crossing(motion,&ends)) }
        // (a corner's or a rim's ruling with the stations where its root reaches either end, a
        // vertex of the prism, among its crossings: the walk stands there and goes on round the
        // vertex, #721 G1)
        r => Piece::Ruled(Ruled::new(r,motion,speed).crossing(motion,&[0,1])),
    }) }
    pieces.extend(lines.into_iter().map(Piece::Line));
    Ok(pieces)
}

/// The silhouette of a prism under a motion that moves each ruling's points alike (`prism`): each
/// ruling's lines where `n·v`, the same all along each, is nought. The source ruling travels with
/// each line so its ends can connect to cap rims and crease fans.
fn silhouette(contacts: &Sweep,ruling: &Ruling,motion: Motion,speed: f64,enters: &dyn Fn(V) -> Option<f64>)
    -> Result<Vec<Line>,Failure> {
    let at = |x: f64| ruling.line(x).map(|line| contact(motion,line)[0]);
    if (0..=RULED_READS).filter_map(|i| at(i as f64/RULED_READS as f64)).all(|c| c.abs() <= NOUGHT*speed) {
        // a face moving in its own plane, read across a coarse net of its rulings
        let entering = (0..=16).filter_map(|i| ruling.line(i as f64/16.))
            .flat_map(|(a,b,_)| (0..=16).map(move |j| crate::util::space::lerp(a,b,j as f64/16.))).find_map(|p| enters(p).map(|t| (t,p)));
        if let Some((t,p)) = entering {
            return Err((Row::Regular,format!("{} moves along itself, every point of it in contact: the motion keeps \
                it in its own plane, which the class reads of a prism's side only under a turn (under a slide its line across \
                the slide runs between vertices of the prism, where a cap meets it)",ruling.named()),
                witness(contacts.motion(),Some(t),p)))
        }
        return Ok(Vec::new())
    }
    Ok(noughts(&at).into_iter().filter_map(|x| ruling.line(x)).map(|(a,b,n)| Line {named:ruling.named(),ends:[a,b],normal:n,
        of:LineOf::Whole(ruling.clone())}).collect())
}

/// Cap `c`'s contact lines (#684 AE), `n` its outward normal: its contact `n·v` is linear across its
/// plane, so it is nought along a line (the motion turns about a line across the cap's normal,
/// as `prism` reads it), and each stretch of that line within the profile, between two of the
/// points where it crosses the sides' edges there (each read as `noughts` reads a ruling's, in
/// order along the line, and paired where the stretch between lies on the tool), is a piece.
fn cap_lines(tool: &dyn Material,surface: &ToolSurface,c: usize,n: V,sides: &[(usize,&ExtrudedSurface)],
    motion: Motion) -> Vec<Line> {
    let f = |q: V| contact(motion,(q,q,n))[0];
    let corners: Vec<V> = [(0.,0.),(1.,0.),(0.,1.)].iter().filter_map(|&(u,v)| surface.at(u,v).ok().map(|s| s.position)).collect();
    let [o,a,b] = corners[..] else { return Vec::new() };
    // the line's direction in the cap's plane, square to the contact's gradient there
    let (fo,du,dv) = (f(o),sub(a,o),sub(b,o));
    let gradient = crate::util::space::add(scale(du,(f(a)-fo)/dot(du,du)),scale(dv,(f(b)-fo)/dot(dv,dv)));
    let along = cross(n,gradient);
    let size = norm(du).max(norm(dv));
    let mut crossed: Vec<(V,Option<[usize;3]>)> = Vec::new();
    for &(patch,s) in sides {
        let at = |x: f64| s.at(x,c as f64).ok().map(|q| f(q.position));
        for x in noughts(&at) {
            // a root at an end of the side's chart is the profile's corner there
            let (x,vertex) = if x <= 1e-12 { (0.,Some([patch,0,c])) } else if x >= 1.-1e-12 { (1.,Some([patch,1,c])) } else { (x,None) };
            let Ok(q) = s.at(x,c as f64) else { continue };
            if crossed.iter().all(|&(r,_)| distance(r,q.position) > 1e-9*size) { crossed.push((q.position,vertex)) }
        }
    }
    crossed.sort_by(|&(p,_),&(q,_)| dot(p,along).total_cmp(&dot(q,along)));
    crossed.windows(2).filter(|w| {
        let middle = crate::util::space::lerp(w[0].0,w[1].0,0.5);
        tool.value(sub(middle,scale(n,1e-6*(1.+norm(middle))))) < 0.
    }).map(|w| Line {named:format!("`{}`",surface.name()),ends:[w[0].0,w[1].0],normal:n,
        of:LineOf::Cap(c,[w[0].1,w[1].1])}).collect()
}

/// S1 of a prism read ruling by ruling (#684 M): no ruling in contact all along it where its path
/// enters the blank, but a lined side's (`Ruled::lined`), which the walk runs along (#684 AF).
/// Elsewhere the characteristic would run along the ruling off the walked stretch, which crosses
/// each ruling once: where the rulings either side have roots on the tool, as at a corner whose
/// fan holds a normal along a turn's axis, the walk crosses the ruling at one point and the
/// characteristic branches there (a plane side every ruling of which is in contact is a face the
/// motion keeps in its own plane, a `Flat`, #684 O, and no `Ruled` piece). A ruling's contact is
/// nought at both its ends there (`Ruled::contact`), so between two of `rows` stations across each
/// piece where
/// both ends' contacts change sign (or are nought), the least of the two together is sought
/// (`roots::brent`), and a ruling found in contact all along with a point whose path enters the
/// blank is refused. Asked before the walk, whose ring there is degenerate, so the row is named.
fn rulings(pieces: &[Piece],rows: usize,motion: Motion,enters: &dyn Fn(V) -> Option<f64>,family: &Trajectory) -> Result<(),Failure> {
    let station = |i: usize| i as f64/rows as f64;
    for piece in pieces {
        let Piece::Ruled(ruled) = piece else { continue };
        if ruled.lined { continue }
        let read: Vec<Option<[f64;2]>> = (0..=rows).map(|i| ruled.contact(station(i),motion)).collect();
        let size = |u: f64| ruled.contact(u,motion).map_or(f64::INFINITY,|[c0,c1]| c0.dhypot(c1));
        let whole = read.iter().all(|c| *c == Some([0.,0.]));
        // the rulings already read for a point that enters, each a station's or a window's least
        let mut asked = vec![false;rows+1];
        for i in 0..rows {
            let (Some([a0,a1]),Some([b0,b1])) = (read[i],read[i+1]) else { continue };
            if a0*b0 > 0. || a1*b1 > 0. { continue }
            let Least {at:u,value:least} = brent(&size,station(i),station(i+1),1e-12,80,|_,_| false);
            let mut candidates = Vec::new();
            for k in [i,i+1] { if read[k] == Some([0.,0.]) && !std::mem::replace(&mut asked[k],true) { candidates.push(station(k)) } }
            if least == 0. && !candidates.contains(&u) { candidates.push(u) }
            let entering = candidates.into_iter().filter_map(|u| ruled.line(u).map(|line| (u,line)))
                .flat_map(|(u,(a,b,_))| (0..=64).map(move |j| (u,crate::util::space::lerp(a,b,j as f64/64.))))
                .find_map(|(u,p)| enters(p).map(|t| (u,t,p)));
            let Some((u,t,p)) = entering else { continue };
            // the rulings just either side of it: a root on the tool on either is the walk crossing it
            let crossed = [u-BESIDE,u+BESIDE].iter().any(|&w| (0. ..=1.).contains(&w) && matches!(ruled.root(w,motion),Ok(Some(_))));
            let why = if whole { format!("{} is in contact all over: the motion keeps it in its own plane, which the class does not \
                sweep",piece.named()) } else if crossed { format!("a ruling of {} is in contact all along it, where the characteristic \
                branches: the walk crosses the ruling at one point, and the ruling's own sweep runs off it there, which the class does \
                not sweep",piece.named()) } else { format!("a ruling of {} is in contact all along it, where the characteristic runs \
                along the ruling, which the class walks only on a plane side whose every ruling's contact is the same at both its \
                ends",piece.named()) };
            return Err((Row::Regular,why,witness(family,Some(t),p)))
        }
    }
    Ok(())
}
