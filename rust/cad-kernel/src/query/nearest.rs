//! **How far a point stands from a solid, proved** (`Distances`): the distance to its boundary to
//! within a slack given, whatever surfaces its faces lie on.
//!
//! A plane, a cylinder, a cone, a sphere and a torus have their nearest point in closed form. A
//! sheet has none, and a foot found by Newton is a foot, not the nearest: a twisted wall has
//! several. So a sheet's nearest point is sought over its parameters, tile by tile, the nearest
//! first, each tile told by the sheet's own enclosure of its point `S` and its partials `D` over
//! it (`enclose`):
//!
//! * nothing on a tile is nearer `p` than its box; nor, `x` its middle's point and `n` the
//!   direction from `x` to `p`, than `|p − x| − Σ sup |n · D_k| h_k`, `h_k` half its width (the
//!   mean value of `n · S`): near a foot `n` is all but square to `D`, so this closes on the
//!   distance as the square of the tile's size, where a box closes as the size;
//! * a tile over which `(p − S) · D_k` has one sign, for either `k`, holds no foot: the distance
//!   runs one way across it, to the next tile, or to an edge, which is read as an edge;
//! * where the squared distance is convex over a tile, by the sheet's second partials enclosed over
//!   it (`bent`: a net's, a swept section's, and a face family's over a line or a round), its nearest
//!   point is walked to: a foot of it, its only one, or a point of its rim, whose nearest is what
//!   lies across it. Done either way, without closing in on it;
//! * the rest are halved, until no tile left can be nearer than the nearest point found by more
//!   than the slack.
//!
//! Each tile is read a hair past its sides, so that a crease a side lies along is read from both
//! sides of it. An edge's nearest point is sought the same way along its curve.
//!
//! Points near each other start from the same few tiles: those that may hold the nearest point of any
//! point of the cell of space they stand in (`Cell`), found once, by the same bounds.
//!
//! What is returned is always the distance of a point of the boundary: a foot walked to from a tile's
//! middle, or a point of an edge. The tiles prove that none is nearer by more than the slack.
use super::{Feature,Located,Nearest,Outline,Place};
use crate::enclose::{curve_second,dot3,Enclosed,Patch,I3};
use crate::geom::{Curve,Surface,Uv,V};
use crate::topo::{unwrap,Brep,EdgeCurve,Margin};
use crate::util::interval::Iv;
use crate::util::space::{add,distance,dot,norm,scale,sub};
use crate::KernelError;
use std::collections::{BinaryHeap,HashMap};
use std::sync::{Arc,Mutex};

/// How far past its sides a tile is read, as a part of its width.
const PAST: f64 = 1e-6;
/// How many tiles are kept, over all the solid's faces and edges: a tile is what it is whatever point
/// is read, and the next point read near reads it again. A tile halved more than `COMMON` times is
/// kept only in the first half of them: a point that wants many small ones leaves room for the rest.
const KEPT: usize = 1 << 18;
const COMMON: usize = 13;
/// How many cells of space the solid's box is across, and how many are kept before they are begun again.
const CELLS_ACROSS: f64 = 64.;
const CELLS: usize = 1 << 16;
/// A cell so many cells off is none: past it a double counts them no longer one by one.
const COUNTED: f64 = 1e15;
/// A cell's tiles are halved to its own size, no more than so many times, while they are no more than this.
const CUT: usize = 24;
const FEW: usize = 48;
/// How many times it is halved before its surface or curve is trusted to enclose it.
const ASKED: usize = 5;
/// How many times it is halved before a foot is walked to from a tile left, and how many more before
/// one is walked to again from a tile holding none.
const WALKED: usize = 6;
const AGAIN: usize = 3;
/// A foot is where the way to the point leans no more than this along the surface.
const SQUARE_TO: f64 = 1e-6;
/// The most steps walked to the nearest point of a tile the squared distance is convex over.
const BOTTOM: usize = 12;
/// A tile this part of its face's stretch either way is halved no more: past a double's reading.
const LEAST: f64 = 1e-13;
/// How far from a point, as a part of its distance from the boundary, it is asked its side again
/// where its own ray is not read: the open ball about it that reaches the boundary is on one side.
const BESIDE: f64 = 0.4;

/// What a face's surface or an edge's curve is asked: its enclosure over a box, its point and its
/// partials at a place, and its second partials over a box (`S_uu`, `S_uv`, `S_vv`; an edge's one)
/// where its kind encloses them and it is smooth there.
trait Asked<const P: usize> {
    fn held(&self,over: [[f64;2];P]) -> Patch<P>;
    fn at(&self,x: [f64;P]) -> (V,[V;P]);
    fn bent(&self,over: [[f64;2];P],held: &Patch<P>) -> Option<[I3;3]>;
}

impl Asked<2> for Surface {
    fn held(&self,over: [[f64;2];2]) -> Patch<2> { self.enclose(over) }
    fn at(&self,uv: Uv) -> (V,[V;2]) { let (x,su,sv) = self.d1(uv); (x,[su,sv]) }
    fn bent(&self,over: [[f64;2];2],held: &Patch<2>) -> Option<[I3;3]> {
        match self {
            Surface::Defined(_,d) => match d.of::<crate::family::Sheet>() {
                Some(sheet) => sheet.second_partials(over),
                None => d.of::<crate::blend::Blend>()?.second_partials(over),
            },
            Surface::BSpline(_,n) => {
                // (within one span each way: across a knot its rates may turn a corner)
                let within = |kn: &[f64],[a,b]: [f64;2]| kn.partition_point(|&k| k <= a) == kn.partition_point(|&k| k < b);
                (within(&n.uknots,over[0]) && within(&n.vknots,over[1])).then(|| n.second_partials(over[0],over[1],held))?
            }
            _ => None,
        }
    }
}

impl Asked<1> for Curve {
    fn held(&self,over: [[f64;2];1]) -> Patch<1> { self.enclose(over) }
    fn at(&self,[t]: [f64;1]) -> (V,[V;1]) { let (x,d) = self.d1(t); (x,[d]) }
    fn bent(&self,[t]: [[f64;2];1],held: &Patch<1>) -> Option<[I3;3]> {
        if !self.breaks(t).is_empty() { return None }
        // (a wall's rail bends as the wall does along it)
        let along = |u: f64| [[u,u],t];
        let rail = match self {
            Curve::Defined(d) => match (d.of::<crate::family::Rail>(),d.of::<crate::blend::Iso>()) {
                (Some(r),_) => r.sheet.second_partials(along(r.u)),
                (_,Some(r)) => r.blend.second_partials(along(r.u)),
                _ => None,
            },
            _ => None,
        };
        rail.map(|s| s[2]).or_else(|| curve_second(self,t,held)).map(|s| [s;3])
    }
}

/// A vector enclosed, as its middle and how far each coordinate may stand from it: read against a
/// point in plain numbers, their rounding allowed for (`ROUNDED`), where intervals cost ten times it.
#[derive(Clone,Copy,Debug)]
struct Ball { m: V,r: V }

impl Ball {
    fn of(x: &I3) -> Ball {
        let m = x.map(Iv::mid);
        Ball {m,r:std::array::from_fn(|k| (x[k].hi()-m[k]).max(m[k]-x[k].lo())*(1.+ROUNDED))}
    }
    /// The middle of `v · x` over the ball, and the most it may stand from it but for rounding.
    fn dot(&self,v: V) -> [f64;2] { [dot(v,self.m),dot(v.map(f64::abs),self.r)] }
    fn size(&self) -> f64 { norm(self.m)+norm(self.r) }
}

/// The second partials of a surface over a tile, and what their use wants with them: `D_i · D_j`,
/// its middle and how far it may stand from it.
#[derive(Clone,Copy,Debug)]
struct Bent { second: [Ball;3],square: [[f64;2];3] }

/// A stretch of the parameters of a face or an edge, and what it holds: enclosed over it a hair past
/// its sides (`at`, `rates`), at its middle (`x`, `d`), and its second partials where they are read.
#[derive(Clone,Copy,Debug)]
struct Tile<const P: usize> {
    over: [[f64;2];P],half: [f64;P],mid: [f64;P],x: V,d: [V;P],at: Ball,rates: [Ball;P],bent: Option<Bent>,depth: usize,
    /// Whether what it holds is bounded and proved.
    sound: bool,
}

impl<const P: usize> Tile<P> {
    fn new(over: [[f64;2];P],depth: usize,within: &Domain<P>,on: &dyn Asked<P>) -> Tile<P> {
        let grown = std::array::from_fn(|k| {
            let ([a,b],pad) = (over[k],PAST*(over[k][1]-over[k][0]));
            within[k].map_or([a-pad,b+pad],|[lo,hi]| [(a-pad).max(lo),(b+pad).min(hi)])
        });
        let mid = over.map(|[a,b]| 0.5*(a+b));
        let held = on.held(grown);
        let (x,d) = on.at(mid);
        let bent = on.bent(over,&held).map(|second| Bent {second:second.each_ref().map(Ball::of),square:std::array::from_fn(|k| {
            let (i,j) = [(0,0),(0,P-1),(P-1,P-1)][k];
            let g = dot3(held.d[i],held.d[j]);
            [g.mid(),(0.5*(g.hi()-g.lo()))*(1.+ROUNDED)+ROUNDED*g.mag()]
        })});
        Tile {over,half:over.map(|[a,b]| 0.5*(1.+3.*PAST)*(b-a)),mid,x,d,at:Ball::of(&held.at),rates:held.d.each_ref().map(Ball::of),
            bent,depth,sound:held.proved && held.bounded()}
    }

    /// No point of the tile is nearer `p` than this.
    fn gap(&self,p: V) -> f64 {
        let boxed = (0..3).map(|k| ((p[k]-self.at.m[k]).abs()-self.at.r[k]).max(0.)).map(|x| x*x).sum::<f64>().sqrt();
        let off = sub(p,self.x);
        let l = norm(off);
        if !(l > 0.) { return 0. }
        let n = scale(off,1./l);
        let drop: f64 = (0..P).map(|k| { let [m,r] = self.rates[k].dot(n); self.half[k]*(m.abs()+r+ROUNDED*self.rates[k].size()) }).sum();
        boxed.max(l-drop)-ROUNDED*(1.+norm(p)+norm(self.x))
    }

    /// The second partials of `φ = ½ |p − S|²` over the tile, `φ_ij = D_i · D_j − (p − S) · S_ij`: the
    /// middle of each and how far it may stand from it, for every point within `about` of `p`.
    fn curving(&self,p: V,about: f64) -> Option<[[f64;2];3]> {
        let bent = self.bent.as_ref()?;
        let off = sub(p,self.at.m);
        Some(std::array::from_fn(|k| {
            let (s,[g,wide]) = (&bent.second[k],bent.square[k]);
            let [m,r] = s.dot(off);
            let far = dot(self.at.r,std::array::from_fn(|i| s.m[i].abs()+s.r[i]));
            [g-m,wide+r+far+about*s.size()+4.*ROUNDED*(g.abs()+(1.+norm(p)+about+norm(self.at.m))*s.size())]
        }))
    }

    /// Whether the distance from `p` runs one way across the tile, so that no foot of it is within: by
    /// its partials over the tile, or by them at its middle and how fast they turn (`curving`). Said of
    /// every point within `about` of `p`, each its own way or not.
    fn runs(&self,p: V,about: f64,curving: &Option<[[f64;2];3]>) -> bool {
        let off = sub(p,self.at.m);
        let coarse = ROUNDED*(1.+norm(p)+about+norm(self.x))+0.25*about;
        if self.rates.iter().any(|d| {
            let [m,r] = d.dot(off);
            m.abs() > r+dot(self.at.r,std::array::from_fn(|i| d.m[i].abs()+d.r[i]))+4.*coarse*d.size()
        }) { return true }
        let Some(c) = curving else { return false };
        let off = sub(p,self.x);
        (0..P).any(|k| {
            let turned: f64 = (0..P).map(|j| { let [m,r] = c[k+j]; (m.abs()+r)*self.half[j] }).sum();
            dot(off,self.d[k]).abs() > turned*(1.+ROUNDED)+4.*coarse*norm(self.d[k])
        })
    }

    /// Whether `φ` bends down some way at every point of the tile (`curving`): it has no least within
    /// then, and its nearest point is on its rim.
    fn saddled(&self,curving: &Option<[[f64;2];3]>) -> bool {
        let Some([[a,ar],[b,br],[c,cr]]) = *curving else { return false };
        a < -ar || c < -cr || P > 1 && b.abs() > br
            && (a.abs()+ar)*(c.abs()+cr) < (b.abs()-br)*(b.abs()-br)*(1.-ROUNDED)
    }

    fn holds(&self,x: [f64;P]) -> bool { (0..P).all(|k| self.over[k][0] <= x[k] && x[k] <= self.over[k][1]) }

    /// The way it is longest in space.
    fn long(&self) -> usize {
        (0..P).max_by(|&a,&b| (self.half[a]*self.rates[a].size()).total_cmp(&(self.half[b]*self.rates[b].size()))).unwrap_or(0)
    }

    /// Its halves, neither told less of than the whole.
    fn halves(&self,within: &Domain<P>,on: &dyn Asked<P>) -> [Tile<P>;2] {
        let k = self.long();
        let [a,b] = self.over[k];
        [[a,self.mid[k]],[self.mid[k],b]].map(|side| {
            let mut over = self.over;
            over[k] = side;
            let mut t = Tile::new(over,self.depth+1,within,on);
            if !t.sound { (t.at,t.rates,t.bent,t.sound) = (self.at,self.rates,self.bent,self.sound) }
            t
        })
    }
}


/// The rounding of a distance read in plain floating point, as a part of the coordinates' size.
const ROUNDED: f64 = 1e-14;

/// Where each parameter ends.
type Domain<const P: usize> = [Option<[f64;2]>;P];

/// The place Newton's method comes to from `s` on the way to the point of `c` nearest `p`, held to
/// `t`, or `s` where that is nearer. (Any place on the edge is a point of the boundary: the tiles
/// prove how near it is to the nearest.)
fn along(c: &Curve,t: [f64;2],p: V,s: f64) -> f64 {
    let mut x = s;
    for _ in 0..BOTTOM {
        let (q,d,dd) = c.d2(x);
        let r = sub(q,p);
        let bend = dot(d,d)+dot(r,dd);
        if !(bend > 0.) { break }
        let next = (x-dot(r,d)/bend).clamp(t[0],t[1]);
        if next == x { break }
        x = next;
    }
    if distance(c.point(x),p) <= distance(c.point(s),p) { x } else { s }
}

/// A tile and its halves, read the first time they are asked for and kept (`KEPT`): they are the
/// same whatever is read first.
#[derive(Clone,Debug)]
struct Node<const P: usize> { tile: Tile<P>,two: std::sync::OnceLock<[Arc<Node<P>>;2]> }

impl<const P: usize> Node<P> {
    fn new(tile: Tile<P>) -> Arc<Node<P>> { Arc::new(Node {tile,two:std::sync::OnceLock::new()}) }
    fn halves(&self,within: &Domain<P>,on: &dyn Asked<P>) -> &[Arc<Node<P>>;2] {
        self.two.get_or_init(|| self.tile.halves(within,on).map(Node::new))
    }
}

/// The tiles of a face or an edge kept, from the stretches of its parameters it lies over.
#[derive(Clone,Debug)]
struct Kept<const P: usize> { within: Domain<P>,span: [f64;P],roots: Vec<Arc<Node<P>>> }

impl<const P: usize> Kept<P> {
    /// `None` where an enclosure does not bound a tile halved `ASKED` times, or is measured and not
    /// proved (a smaller one's is then no worse than its whole's, `Tile::halves`).
    fn new(over: Vec<[[f64;2];P]>,within: Domain<P>,on: &dyn Asked<P>) -> Option<Kept<P>> {
        let span = std::array::from_fn(|k| over.iter().map(|o| o[k][1]-o[k][0]).fold(0.,f64::max));
        for o in &over {
            let mut tiles = vec![Tile::new(*o,0,&within,on)];
            for _ in 0..=ASKED {
                if !tiles.iter().all(|t| t.sound) { return None }
                tiles = tiles.iter().flat_map(|t| t.halves(&within,on)).collect();
            }
        }
        Some(Kept {within,span,roots:over.into_iter().map(|o| Node::new(Tile::new(o,0,&within,on))).collect()})
    }
}

#[derive(Clone,Debug)]
enum Side {
    /// Its surface's nearest point is a closed form.
    Closed,
    /// Sought over the tiles of its parameters, its loops drawn in them within the slack.
    Tiled(Kept<2>,Outline),
}

#[derive(Clone,Debug)]
enum Run { Closed,Tiled(Kept<1>) }

/// **A solid's boundary as its distance is read** (the module's).
#[derive(Clone,Debug)]
pub struct Distances { at: Located<'static>,faces: Vec<Side>,edges: Vec<Run>,slack: f64,
    /// How many tiles are kept so far (`KEPT`).
    kept: Arc<std::sync::atomic::AtomicUsize>,
    /// What is near each cell of space read in (`Cell`), and how wide a cell is.
    cells: Arc<Mutex<HashMap<[i64;4],Arc<Cell>>>>,across: f64 }

/// **What may hold the nearest point of a cell of space's every point**: the tiles, the faces and the
/// edges in closed form and the ends of the others, no farther from its middle than the boundary is and
/// the cell is across. A sweep reads thousands of points in one: each starts from these, where it
/// would start from the whole of every face. The same whatever was read before, and so are the points
/// read from it.
#[derive(Clone,Debug,Default)]
struct Cell { near: Vec<Near> }
#[derive(Clone,Debug)]
enum Near { Whole(usize),Line(usize),End(usize,f64),Face(usize,Arc<Node<2>>),Edge(usize,Arc<Node<1>>) }

impl Near {
    /// What of it may hold the nearest point of a point within `r` of `c`, and whether to halve it
    /// further is no use, one walk finding the nearest of it from any of them: nothing of a tile the
    /// distance from each of them runs across, or of one past its face's edges.
    fn settled(&self,on: &Distances,c: V,r: f64) -> Option<bool> {
        match self {
            Near::Face(fi,n) => {
                let curving = n.tile.curving(c,r);
                let Side::Tiled(_,outline) = &on.faces[*fi] else { return Some(false) };
                if n.tile.runs(c,r,&curving) || n.tile.saddled(&curving) || on.past(*fi,&n.tile,outline) { return None }
                Some(convex(&curving))
            }
            Near::Edge(_,n) => {
                let curving = n.tile.curving(c,r);
                if n.tile.runs(c,r,&curving) || n.tile.saddled(&curving) { return None }
                Some(curving.is_some_and(|[[a,ar],..]| a > ar))
            }
            _ => Some(true),
        }
    }
    /// Its halves, where it is a tile wider than a ball of radius `r`.
    fn split(&self,on: &Distances,r: f64) -> Option<[Near;2]> {
        let b = &on.at.b;
        match self {
            Near::Face(fi,n) if norm(n.tile.at.r) > r && n.tile.depth < CUT => {
                let Side::Tiled(kept,_) = &on.faces[*fi] else { return None };
                Some(on.two(kept,n,&b.faces()[*fi].surface).map(|n| Near::Face(*fi,n)))
            }
            Near::Edge(ei,n) if norm(n.tile.at.r) > r && n.tile.depth < CUT => {
                let (Run::Tiled(kept),EdgeCurve::Curve(c)) = (&on.edges[*ei],&b.edges()[*ei].curve) else { return None };
                Some(on.two(kept,n,c).map(|n| Near::Edge(*ei,n)))
            }
            _ => None,
        }
    }
    /// No point of it is nearer `p` than this.
    fn gap(&self,on: &Distances,p: V) -> f64 {
        match self {
            Near::Whole(fi) => on.at.face_gap(*fi,p),
            Near::Line(ei) => on.at.nearest(*ei as u32,p).1,
            Near::End(ei,t) => distance(p,on.at.b.edges()[*ei].point(*t,on.at.b.vertices())),
            Near::Face(_,n) => n.tile.gap(p),
            Near::Edge(_,n) => n.tile.gap(p),
        }
    }
}

/// A tile being read: one kept, or one smaller.
enum Held<'a,const P: usize> { Kept(&'a Arc<Node<P>>),Own(Box<Tile<P>>) }
impl<const P: usize> std::ops::Deref for Held<'_,P> {
    type Target = Tile<P>;
    fn deref(&self) -> &Tile<P> { match self { Held::Kept(n) => &n.tile,Held::Own(t) => t } }
}

/// A tile waiting, the nearest first: a face's or an edge's, or a face whose nearest point is a
/// closed form.
struct Waiting<'a> { gap: f64,tile: Of<'a> }
enum Of<'a> { Face(usize,Held<'a,2>),Edge(usize,Held<'a,1>),Whole(usize) }
impl PartialEq for Waiting<'_> { fn eq(&self,o: &Self) -> bool { self.cmp(o).is_eq() } }
impl Eq for Waiting<'_> {}
impl PartialOrd for Waiting<'_> { fn partial_cmp(&self,o: &Self) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Waiting<'_> { fn cmp(&self,o: &Self) -> std::cmp::Ordering { o.gap.total_cmp(&self.gap) } }

impl Tile<2> {
    /// **The point of the tile nearest `p`, where `φ = ½ |p − S|²` is convex over it** (`curving`,
    /// positive definite in intervals): walked to from the tile's middle by Newton with `φ`'s second
    /// partials there, held to the tile. Convex, `φ ≥ φ(q) + ∇φ(q) · (x − q)` all over it, so nothing on
    /// the tile is nearer than `q` by more than the last term takes off; and at a foot it has no other.
    fn bottom(&self,s: &Surface,p: V,slack: f64,curving: &Option<[[f64;2];3]>) -> Bottom<2> {
        let Some([[a,_],[b,_],[c,_]]) = *curving else { return Bottom::Unknown };
        if !convex(curving) { return Bottom::Unknown }
        let mut uv = self.mid;
        for _ in 0..BOTTOM {
            let (q,su,sv) = s.d1(uv);
            let off = sub(p,q);
            let d = norm(off);
            let mut g = [dot(off,su),dot(off,sv)];
            // (a parameter held at a side the way down leads past stands still)
            let still: [bool;2] = std::array::from_fn(|k| (uv[k] <= self.over[k][0] && g[k] < 0.) || (uv[k] >= self.over[k][1] && g[k] > 0.));
            let square: [bool;2] = std::array::from_fn(|k| g[k].abs() <= square_to(d,p)*norm([su,sv][k]));
            // (the most `φ` can fall from here across the tile: nothing towards a side it is held at)
            let fall: f64 = (0..2).map(|k| {
                let [lo,hi] = self.over[k];
                (g[k]*(lo-uv[k])).max(g[k]*(hi-uv[k])).max(0.)+ROUNDED*d*norm([su,sv][k])*(hi-lo)
            }).sum();
            // (`d² − (d − slack)²`, halved; nothing is nearer than nought)
            if (d <= slack || fall <= slack*(d-0.5*slack)) && (0..2).all(|k| still[k] || square[k]) {
                return if square[0] && square[1] { Bottom::Foot(uv) } else { Bottom::Rim }
            }
            let b = if still[0] || still[1] { 0. } else { b };
            for k in 0..2 { if still[k] { g[k] = 0. } }
            let det = a*c-b*b;
            let step = [(c*g[0]-b*g[1])/det,(a*g[1]-b*g[0])/det];
            for k in 0..2 { uv[k] = (uv[k]+step[k]).clamp(self.over[k][0],self.over[k][1]) }
        }
        Bottom::Unknown
    }
}

impl Tile<1> {
    /// `bottom` for a stretch of an edge along `s`.
    fn bottom(&self,s: &Curve,p: V,slack: f64,curving: &Option<[[f64;2];3]>) -> Bottom<1> {
        let Some([[a,ar],..]) = *curving else { return Bottom::Unknown };
        if !(a > ar) { return Bottom::Unknown }
        let [lo,hi] = self.over[0];
        let mut t = self.mid[0];
        // (its bend by its middle's, and once two places are read, by theirs)
        let (mut bend,mut last) = (a,None::<[f64;2]>);
        for _ in 0..BOTTOM {
            let (q,d1) = s.d1(t);
            let off = sub(p,q);
            let (d,g) = (norm(off),dot(off,d1));
            let still = (t <= lo && g < 0.) || (t >= hi && g > 0.);
            let square = g.abs() <= square_to(d,p)*norm(d1);
            let fall = (g*(lo-t)).max(g*(hi-t)).max(0.)+ROUNDED*d*norm(d1)*(hi-lo);
            if (d <= slack || fall <= slack*(d-0.5*slack)) && (still || square) {
                return if square { Bottom::Foot([t]) } else { Bottom::Rim }
            }
            if let Some([t0,g0]) = last { let b = (g0-g)/(t-t0); if b >= a-ar && b <= a+ar { bend = b } }
            last = Some([t,g]);
            t = (t+g/bend).clamp(lo,hi);
        }
        Bottom::Unknown
    }
}

/// Where a tile is nearest a point.
enum Bottom<const P: usize> {
    /// At a foot of it.
    Foot([f64;P]),
    /// On its rim, no foot there: what lies across the rim, the tile beside it or the face's edge, is
    /// as near or nearer, and only that says which side of the solid the point stands.
    Rim,
    /// Not known: the distance is not proved convex over it, or the walk did not end.
    Unknown,
}

/// Whether `φ` is convex all over a face's tile, by its second partials there (`Tile::curving`).
fn convex(curving: &Option<[[f64;2];3]>) -> bool {
    curving.is_some_and(|[[a,ar],[b,br],[c,cr]]| a > ar && c > cr && (a-ar)*(c-cr)*(1.-ROUNDED) > (b.abs()+br)*(b.abs()+br))
}

/// How far along a surface the way to its point `d` off `p` may lean, that point a foot.
fn square_to(d: f64,p: V) -> f64 { SQUARE_TO*d+ROUNDED*(1.+norm(p)) }

/// The nearest point found so far: its distance, the feature it is on and the point.
type Best = (f64,Feature,V);

impl Distances {
    /// The boundary `b`, read to the tolerance `tol`, its distances proved to within `slack` or, where
    /// an edge stands farther off its faces by the B-rep's own measure, within that (`slack()`); refused
    /// by the kind of a face or an edge whose surface or curve no proved enclosure bounds.
    pub fn new(b: Brep,tol: f64,slack: f64) -> Result<Distances,KernelError> {
        let at = Located::owned(b,tol);
        let mut faces = Vec::with_capacity(at.b.faces().len());
        let mut proved = slack;
        for (fi,f) in at.b.faces().iter().enumerate() {
            if f.surface.nearest_foot() { faces.push(Side::Closed); continue }
            let refused = |what: &str| KernelError::failed(format!("a face on a {} surface {what}: how far a point \
                stands from it is not proved",f.surface.kind()));
            let within = super::domain(&f.surface).map_or([None;2],|d| d.map(Some));
            let over = stretches(at.b.parameters(f,Margin::Step),within,f.surface.periods());
            if over.iter().flatten().flatten().any(|x| !x.is_finite()) { return Err(refused("without end")) }
            let kept = Kept::new(over,within,&f.surface)
                .ok_or_else(|| refused("not enclosed"))?;
            let outline = at.outline(fi,slack/4.);
            // (an edge stands off the face as far as the B-rep says of it: where it does, that is as
            // near as the face's end is known)
            let known = f.loops.iter().flatten().map(|c| at.b.edges()[c.edge.index()].tol()).fold(slack,|m,t| m.max(tol+2.*t));
            if outline.sag() > known { return Err(refused(&format!("whose edges are drawn {:e} off it",outline.sag()))) }
            proved = proved.max(outline.sag());
            faces.push(Side::Tiled(kept,outline));
        }
        let mut edges = Vec::with_capacity(at.b.edges().len());
        for e in at.b.edges() {
            edges.push(match &e.curve {
                EdgeCurve::Degenerate | EdgeCurve::Curve(Curve::Line {..} | Curve::Circle(..)) => Run::Closed,
                EdgeCurve::Curve(c) => Run::Tiled(Kept::new(vec![[e.t]],[Some(e.t)],c)
                    .ok_or_else(|| KernelError::failed(format!("an edge on a {} not enclosed: how far a point stands from it \
                        is not proved",c.kind())))?),
            });
        }
        let across = { let (lo,hi) = at.whole(); distance(lo,hi)/CELLS_ACROSS };
        Ok(Distances {at,faces,edges,slack:proved,kept:Default::default(),cells:Default::default(),across})
    }

    /// The boundary, located.
    pub fn located(&self) -> &Located<'static> { &self.at }

    /// How far over the distance one read may be, at most: the slack asked, or what the edges' tolerances
    /// leave it.
    pub fn slack(&self) -> f64 { self.slack }

    /// **The point of the boundary nearest `p` to within the slack, and the distance there, signed**
    /// (negative inside): by the face's outward normal, or the faces' about an edge, or where the
    /// faces disagree by the side of the solid `p` stands on (`solid_place`). `None` where the solid
    /// has no face, or no reading of the side is proved.
    pub fn nearest(&self,p: V) -> Option<Nearest> {
        let (d,feature,at) = self.unsigned(p)?;
        let out = match feature {
            Feature::Face {face,uv} => {
                let f = &self.at.b.faces()[face];
                // (the face's normal says it at a foot, and nowhere else)
                f.surface.normal(uv).map(|n| dot(sub(p,at),n)).filter(|h| h.abs() >= 0.999*d).map(|h| (h >= 0.) != f.reversed)
            }
            Feature::Edge {edge,t} => self.at.edge_side(edge,t,sub(p,at)),
        };
        let out = match out { Some(out) => out,None => self.outside(p,d)? };
        Some(Nearest {signed:if out { d } else { -d },feature,at})
    }

    /// Whether `p`, `d` from the boundary, stands outside: by its own place, or where no ray from it
    /// is read, by that of a point of the ball about it which the boundary does not enter.
    fn outside(&self,p: V,d: f64) -> Option<bool> {
        if d <= self.slack.max(self.at.tol.length()) { return Some(true) }
        let r = BESIDE*(d-self.slack);
        const WAYS: [V;7] = [[0.;3],[0.61,0.32,0.72],[-0.52,0.77,0.37],[0.29,-0.83,0.47],[-0.71,-0.41,-0.57],[0.43,0.52,-0.74],[0.13,-0.27,0.95]];
        WAYS.iter().find_map(|w| match self.at.solid_place(add(p,scale(*w,r))) {
            Place::In => Some(false),Place::Out => Some(true),Place::On => None,
        })
    }

    /// The nearest point found, once no tile left can be nearer by more than the slack: from what is
    /// near `p`'s cell.
    fn unsigned(&self,p: V) -> Option<Best> {
        let out = super::gap(self.at.whole(),p);
        // (a cell twice as wide as far again off the solid: a far point's nearest is less its own)
        let (mut level,mut across) = (0i64,self.across);
        while level < 64 && out > 8.*(across-self.across) { level += 1; across *= 2.; }
        let key = p.map(|x| (x/across).floor());
        if !(self.across > 0.) || !key.iter().all(|k| k.abs() < COUNTED) { return self.nearest_of(&self.whole(),p) }
        let key = [key[0] as i64,key[1] as i64,key[2] as i64,level];
        let known = self.cells.lock().unwrap_or_else(|e| e.into_inner()).get(&key).cloned();
        let cell = match known {
            Some(c) => c,
            None => {
                let c = Arc::new(self.cell(std::array::from_fn(|k| (key[k] as f64+0.5)*across),0.5*across*3f64.sqrt())?);
                let mut cells = self.cells.lock().unwrap_or_else(|e| e.into_inner());
                if cells.len() >= CELLS { cells.clear() }
                cells.insert(key,c.clone());
                c
            }
        };
        self.nearest_of(&cell.near,p)
    }

    /// Everything the boundary is read by, whole.
    fn whole(&self) -> Vec<Near> {
        let mut near = Vec::new();
        for (fi,side) in self.faces.iter().enumerate() {
            match side {
                Side::Closed => near.push(Near::Whole(fi)),
                Side::Tiled(kept,_) => near.extend(kept.roots.iter().map(|r| Near::Face(fi,r.clone()))),
            }
        }
        for (ei,run) in self.edges.iter().enumerate() {
            match run {
                Run::Closed => near.push(Near::Line(ei)),
                Run::Tiled(kept) => {
                    near.extend(self.at.b.edges()[ei].t.map(|t| Near::End(ei,t)));
                    near.extend(kept.roots.iter().map(|r| Near::Edge(ei,r.clone())));
                }
            }
        }
        near
    }

    /// What may hold the nearest point of a point within `r` of `c`: such a point stands no farther from
    /// the boundary than `c` does and `r` more, and from a tile no nearer than `c` does and `r` less.
    fn cell(&self,c: V,r: f64) -> Option<Cell> {
        let mut near = self.whole();
        let reach = (self.nearest_of(&near,c)?.0+2.*r)*(1.+ROUNDED)+self.slack;
        near.retain(|n| n.gap(self,c) <= reach);
        let mut near: Vec<(Near,bool)> = near.into_iter().filter_map(|n| n.settled(self,c,r).map(|s| (n,s))).collect();
        // (halved a round at a time down to the ball's own size, while there are few)
        loop {
            let mut split = false;
            let mut next = Vec::with_capacity(2*near.len());
            for (n,settled) in near {
                match if settled { None } else { n.split(self,r) } {
                    Some(two) => {
                        split = true;
                        next.extend(two.into_iter().filter(|n| n.gap(self,c) <= reach).filter_map(|n| n.settled(self,c,r).map(|s| (n,s))));
                    }
                    None => next.push((n,settled)),
                }
            }
            near = next;
            if !split || near.len() > FEW { return Some(Cell {near:near.into_iter().map(|n| n.0).collect()}) }
        }
    }

    /// The nearest point of what is `near`.
    fn nearest_of(&self,near: &[Near],p: V) -> Option<Best> {
        let b = &self.at.b;
        let mut best: Option<Best> = None;
        let mut waiting: BinaryHeap<Waiting> = BinaryHeap::with_capacity(2*near.len());
        for n in near {
            match n {
                Near::Whole(fi) => waiting.push(Waiting {gap:n.gap(self,p),tile:Of::Whole(*fi)}),
                Near::Face(fi,t) => waiting.push(Waiting {gap:n.gap(self,p),tile:Of::Face(*fi,Held::Kept(t))}),
                Near::Edge(ei,t) => waiting.push(Waiting {gap:n.gap(self,p),tile:Of::Edge(*ei,Held::Kept(t))}),
                Near::Line(ei) => {
                    let (t,d) = self.at.nearest(*ei as u32,p);
                    nearer(&mut best,(d,Feature::Edge {edge:*ei,t},b.edges()[*ei].point(t,b.vertices())));
                }
                Near::End(ei,t) => {
                    let q = b.edges()[*ei].point(*t,b.vertices());
                    nearer(&mut best,(distance(p,q),Feature::Edge {edge:*ei,t:*t},q));
                }
            }
        }
        // the sheets' feet found, each with its face and whether that holds it
        let mut feet: Vec<(usize,Uv,bool)> = Vec::new();
        while let Some(Waiting {gap,tile}) = waiting.pop() {
            if best.as_ref().is_some_and(|b| gap >= b.0-self.slack) { break }
            match tile {
                Of::Whole(fi) => {
                    let f = &b.faces()[fi];
                    let uv = f.surface.inverse(p);
                    let q = f.surface.point(uv);
                    let d = distance(p,q);
                    if best.as_ref().is_none_or(|b| d < b.0) && self.at.face_place(fi,q) != Place::Out {
                        nearer(&mut best,(d,Feature::Face {face:fi,uv},q));
                    }
                }
                Of::Face(fi,t) => {
                    let Side::Tiled(kept,outline) = &self.faces[fi] else { continue };
                    let f = &b.faces()[fi];
                    let curving = t.curving(p,0.);
                    if t.runs(p,0.,&curving) { continue }
                    if t.saddled(&curving) { continue }
                    // whether the face holds the surface's point at `uv`: read there where it is a foot
                    let read = |uv: Uv,best: &mut Option<Best>| {
                        let held = self.held(fi,uv,outline);
                        if held {
                            let (q,su,sv) = f.surface.d1(uv);
                            let off = sub(p,q);
                            let d = norm(off);
                            if [su,sv].iter().all(|t| dot(off,*t).abs() <= square_to(d,p)*norm(*t)) {
                                nearer(best,(d,Feature::Face {face:fi,uv},q));
                            }
                        }
                        held
                    };
                    match t.bottom(&f.surface,p,self.slack,&curving) {
                        // (past the face's edges, what the face has nearest here is its edges')
                        Bottom::Foot(uv) => { read(uv,&mut best); continue }
                        Bottom::Rim => continue,
                        Bottom::Unknown => if walks(t.depth) && !feet.iter().any(|(f,uv,_)| *f == fi && t.holds(*uv)) {
                            let uv = f.surface.foot_from(p,t.mid).unwrap_or(t.mid);
                            let held = read(uv,&mut best);
                            feet.push((fi,uv,held));
                        }
                    }
                    // (a foot past the face's edges: the tile dropped once it is past them whole)
                    if t.depth >= WALKED && feet.iter().any(|(f,uv,held)| *f == fi && !held && t.holds(*uv)) && self.past(fi,&t,outline) { continue }
                    if (0..2).all(|k| t.over[k][1]-t.over[k][0] <= LEAST*kept.span[k]) {
                        if self.held(fi,t.mid,outline) { nearer(&mut best,(distance(p,t.x),Feature::Face {face:fi,uv:t.mid},t.x)) }
                        continue
                    }
                    self.halved(kept,t,&f.surface,p,&best,|gap,t| waiting.push(Waiting {gap,tile:Of::Face(fi,t)}));
                }
                Of::Edge(ei,t) => {
                    let (Run::Tiled(kept),EdgeCurve::Curve(c)) = (&self.edges[ei],&b.edges()[ei].curve) else { continue };
                    let curving = t.curving(p,0.);
                    if t.runs(p,0.,&curving) { continue }
                    if t.saddled(&curving) { continue }
                    match t.bottom(c,p,self.slack,&curving) {
                        Bottom::Foot([s]) => {
                            let q = c.point(s);
                            nearer(&mut best,(distance(p,q),Feature::Edge {edge:ei,t:s},q));
                            continue
                        }
                        Bottom::Rim => continue,
                        Bottom::Unknown => {}
                    }
                    if walks(t.depth) {
                        let s = along(c,b.edges()[ei].t,p,t.mid[0]);
                        let q = c.point(s);
                        nearer(&mut best,(distance(p,q),Feature::Edge {edge:ei,t:s},q));
                    }
                    if t.over[0][1]-t.over[0][0] <= LEAST*kept.span[0] { continue }
                    self.halved(kept,t,c,p,&best,|gap,t| waiting.push(Waiting {gap,tile:Of::Edge(ei,t)}));
                }
            }
        }
        best
    }

    /// Whether there is room to keep the halves of a tile halved `depth` times: counted, if there is.
    /// (What is read is the same either way; a clone counts with what it was cloned from.)
    fn keeps(&self,depth: usize) -> bool {
        use std::sync::atomic::Ordering::Relaxed;
        let room = self.kept.load(Relaxed) < if depth < COMMON { KEPT } else { KEPT/2 };
        if room { self.kept.fetch_add(2,Relaxed); }
        room
    }

    /// A kept tile's halves: the ones it keeps, or where there is no room for them, made.
    fn two<const P: usize>(&self,kept: &Kept<P>,n: &Node<P>,on: &dyn Asked<P>) -> [Arc<Node<P>>;2] {
        if n.two.get().is_some() || self.keeps(n.tile.depth) { return n.halves(&kept.within,on).clone() }
        n.tile.halves(&kept.within,on).map(Node::new)
    }

    /// `t`'s halves that may be nearer than the nearest found, each with its gap: the kept ones, or
    /// read afresh.
    fn halved<'a,const P: usize>(&self,kept: &Kept<P>,t: Held<'a,P>,on: &dyn Asked<P>,p: V,best: &Option<Best>,
        mut push: impl FnMut(f64,Held<'a,P>)) {
        let halves = match t {
            Held::Kept(n) if n.two.get().is_some() || self.keeps(n.tile.depth) => n.halves(&kept.within,on).each_ref().map(Held::Kept),
            t => t.halves(&kept.within,on).map(|t| Held::Own(Box::new(t))),
        };
        for h in halves {
            let gap = h.gap(p);
            if best.as_ref().is_none_or(|b| gap < b.0-self.slack) { push(gap,h) }
        }
    }

    /// Whether face `fi` holds its surface's point at `uv`, by its loops drawn to within the slack: a
    /// point read wrongly is that near an edge.
    fn held(&self,fi: usize,uv: Uv,outline: &Outline) -> bool {
        let f = &self.at.b.faces()[fi];
        let bx = self.at.drawn(fi).1;
        let mid = [0.5*(bx[0][0]+bx[1][0]),0.5*(bx[0][1]+bx[1][1])];
        let w = outline.winding(unwrap(uv,mid,f.surface.periods()));
        if f.reversed { w < 0 } else { w > 0 }
    }

    /// Whether the whole tile stands past the face's loops: its middle held by none, and no chord of
    /// them reaching it on any branch of the surface's periods.
    fn past(&self,fi: usize,t: &Tile<2>,outline: &Outline) -> bool {
        if self.held(fi,t.mid,outline) { return false }
        let periods = self.at.b.faces()[fi].surface.periods();
        outline.loops().iter().all(|l| (0..l.len()).all(|i| {
            let (a,z) = (l[i],l[(i+1)%l.len()]);
            (0..2).any(|k| {
                let (lo,hi) = (a[k].min(z[k]),a[k].max(z[k]));
                let [x,y] = t.over[k];
                match periods[k] {
                    None => hi < x || lo > y,
                    Some(per) => { let turn = ((t.mid[k]-0.5*(lo+hi))/per).round()*per; hi+turn < x || lo+turn > y }
                }
            })
        }))
    }
}

/// Whether a foot is walked to from a tile halved `depth` times.
fn walks(depth: usize) -> bool { depth >= WALKED && (depth-WALKED)%AGAIN == 0 }

/// `new` where it is nearer than `best`.
fn nearer(best: &mut Option<Best>,new: Best) { if new.0.is_finite() && best.as_ref().is_none_or(|b| new.0 < b.0) { *best = Some(new) } }

/// The stretches of a surface's parameters over `over` that lie within its `domain`: what reaches past
/// it cut off, or where the parameter comes round, read a turn back.
fn stretches(over: [[f64;2];2],domain: Domain<2>,periods: [Option<f64>;2]) -> Vec<[[f64;2];2]> {
    let mut parts = vec![over];
    for k in 0..2 {
        let Some([a,b]) = domain[k] else { continue };
        parts = parts.into_iter().flat_map(|o| {
            let with = |x: [f64;2]| { let mut q = o; q[k] = x; q };
            let [lo,hi] = o[k];
            match periods[k] {
                None => vec![with([lo.clamp(a,b),hi.clamp(a,b)])],
                Some(per) if hi-lo >= per => vec![with([a,b])],
                Some(per) => {
                    let turns = ((lo-a)/per).floor()*per;
                    let (lo,hi) = (lo-turns,hi-turns);
                    if hi <= b { vec![with([lo,hi])] } else { vec![with([lo.min(b),b]),with([a,(hi-per).max(a)])] }
                }
            }
        }).collect();
    }
    parts
}
