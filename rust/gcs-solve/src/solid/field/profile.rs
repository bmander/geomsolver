//! Planar material fields of closed profile loops of lines and circular arcs.
//! A convex loop is the exact intersection of its outward half-planes and
//! circular sectors, which is cheap and a true signed distance on each wall.
//! Any other simple loop is its signed boundary distance: the unsigned
//! distance to every wall is enclosed over a whole box, and a box that stays
//! clear of the boundary takes one sign, read by ray parity at its centre.
//! That field is one-Lipschitz by construction, whatever the winding, and a
//! hole is an ordinary loop subtracted. Snapshot construction reads solved
//! floating-point curves; interval evaluation does not certify that reading.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::{norm,min,point,Error,I,Node,PlanarField,RevolvedField};
use crate::solid::surface::{Edge,RevolvedRegion};
use std::f64::consts::{PI,TAU};

type P = [f64;2];
fn cross(a: P,b: P) -> f64 { a[0]*b[1]-a[1]*b[0] }
fn delta(a: P,b: P) -> P { [a[0]-b[0],a[1]-b[1]] }
fn distance(a: P,b: P) -> f64 { let (x,y) = (a[0]-b[0],a[1]-b[1]); (x*x+y*y).sqrt() }
fn failure(e: Error) -> String { format!("profile field: {e:?}") }

/// A box holding a loop's material, which lies within the convex hull of its boundary: its edges'
/// boxes', low corner and high.
fn boxed(edges: &[Edge]) -> [P;2] {
    edges.iter().map(Edge::boxed).fold([[f64::INFINITY;2],[f64::NEG_INFINITY;2]],|[lo,hi],[a,b]| {
        [[lo[0].min(a[0]),lo[1].min(a[1])],[hi[0].max(b[0]),hi[1].max(b[1])]]
    })
}

/// Boundary order and individual edge direction need not match a face's written
/// operand order. Reconstruct one loop before checking turning and convexity.
/// `join` is the distance an endpoint put on a revolution axis was moved by,
/// so the edges sharing that point join within it as well as within the
/// roundoff of the conversion.
pub(super) fn ordered(edges: &[Edge],join: f64) -> Result<Vec<Edge>,String> {
    let scale = edges.iter().map(Edge::reach).fold(0_f64,f64::max);
    let tolerance = (scale*f64::EPSILON*128.).max(join);
    if edges.is_empty() { return Err("empty material profile".into()); }
    // a loop read off in order (a curve's chords, a face walked) needs no search, which is
    // quadratic: each edge ends where the next begins, and the last where the first does
    let n = edges.len();
    if (0..n).all(|i| distance(edges[i].endpoints()[1],edges[(i+1)%n].endpoints()[0]) <= tolerance) {
        return Ok(edges.to_vec());
    }
    let mut remaining = edges.to_vec();
    let mut out = vec![remaining.remove(0)];
    while !remaining.is_empty() {
        let end = out.last().unwrap().endpoints()[1];
        let mut next = None;
        for (i,e) in remaining.iter().enumerate() {
            for (p,reverse) in e.endpoints().into_iter().zip([false,true]) {
                if distance(end,p) <= tolerance {
                    if next.is_some() { return Err("ambiguous material profile junction".into()); }
                    next = Some((i,reverse));
                }
            }
        }
        let (i,reverse) = next.ok_or_else(|| {
            let gap = remaining.iter().flat_map(|e| e.endpoints().map(|p| distance(end,p)))
                .fold(f64::INFINITY,f64::min);
            format!("material profile endpoints do not meet: gap {gap:e}, tolerance {tolerance:e}")
        })?;
        let edge = remaining.remove(i);
        out.push(if reverse { edge.reversed() } else { edge });
    }
    if distance(out[0].endpoints()[0],out.last().unwrap().endpoints()[1]) > tolerance {
        return Err("material profile is not closed".into());
    }
    Ok(out)
}

/// The loop's orientation (+1 counter-clockwise) and whether every arc and every
/// junction turns toward the material. A simple loop's tangent turns exactly
/// once, whichever way its corners go; anything else is not one loop.
fn turning(edges: &[Edge]) -> Result<(f64,bool),String> {
    let area = edges.iter().map(Edge::area_twice).sum::<f64>();
    if !area.is_finite() || area == 0. { return Err("degenerate material profile".into()); }
    let direction = area.signum();
    let mut convex = true;
    let mut turning = 0.;
    for (i,e) in edges.iter().enumerate() {
        if let Edge::Arc {sweep,..} = *e {
            if sweep*direction <= 0. { convex = false; }
            turning += sweep*direction;
        }
        // a conic's arc turns between its end tangents, within a half turn; the convex
        // construction has no field of its side, so the loop is read by its boundary distance
        if let Edge::Conic {..} = *e {
            convex = false;
            let (a,b) = (e.tangent(0.),e.tangent(1.));
            turning += (direction*cross(a,b)).datan2(a[0]*b[0]+a[1]*b[1]);
        }
        let a = e.tangent(1.); let b = edges[(i+1)%edges.len()].tangent(0.);
        let turn = (direction*cross(a,b)).datan2(a[0]*b[0]+a[1]*b[1]);
        // Tangent junctions inherit the solved source's floating-point residual.
        if turn < -1e-9 { convex = false; }
        turning += turn;
    }
    if (turning-TAU).abs() > 1e-8 {
        return Err("material profile does not make one turn".into());
    }
    Ok((direction,convex))
}

fn convex(edges: &[Edge],direction: f64,join: f64) -> Result<PlanarField,String> {
    let mut constraints = Vec::new();
    let mut radius = 0_f64;
    let circular_section =
        edges.iter().filter(|e| !matches!(e,Edge::Line {axis:true,..})).count() == 1;
    // a meridian's loop (it has an edge on the axis) lies where `r ≥ 0`: a sector's side along the
    // axis bounds only what no revolution reaches, and on the axis past it would read nothing
    let revolved = edges.iter().any(|e| matches!(e,Edge::Line {axis:true,..}));
    for e in edges {
        radius = radius.max(e.reach());
        let field = match *e {
            Edge::Line {a,b,axis} => {
                // Cylindrical radius is already nonnegative. The construction
                // diameter of a sphere/cylinder must not become a material wall.
                if axis { continue; }
                PlanarField::half_plane(a,[direction*(b[1]-a[1]),direction*(a[0]-b[0])])
                    .map_err(failure)?
            }
            Edge::Arc {center,radius:r,sweep,..} => {
                let disk = PlanarField::disk(center,r).map_err(failure)?;
                if sweep.abs() >= TAU || circular_section { disk }
                else {
                    let (a,b) = if direction > 0. { (e.at(0.),e.at(1.)) }
                        else { (e.at(1.),e.at(0.)) };
                    let on_axis = |p: [f64;2]| revolved && p[0].abs() <= join;
                    let along = |p: [f64;2]| center[0].abs() <= join && on_axis(p);
                    let (on_a,on_b) = (along(a),along(b));
                    let a = delta(a,center); let b = delta(b,center);
                    let before = PlanarField::half_plane(center,[-a[1],a[0]]).map_err(failure)?;
                    let after = PlanarField::half_plane(center,[b[1],-b[0]]).map_err(failure)?;
                    // The circle constrains its angular sector only. Extending
                    // the whole disk would cut away distant parts of a fillet's profile.
                    let outside = match (on_a,on_b) {
                        (true,true) => None,
                        (true,false) => Some(after),
                        (false,true) => Some(before),
                        _ if sweep.abs() <= PI => Some(before.union(after).map_err(failure)?),
                        _ => Some(before.intersection(after).map_err(failure)?),
                    };
                    let mut arc = match outside { Some(o) => disk.union(o).map_err(failure)?,None => disk };
                    // an end on the axis of an arc about a centre off it, a point's tip (an ogive):
                    // past the tip the sector's bounds leave the wedge between its radius there and
                    // the axis unbounded, which no wall closes (the axis is none), so the arc's
                    // tangent there bounds it too — a supporting line of the convex loop, which
                    // moves no boundary and leaves the distance within exact (#721 G5)
                    for tip in [e.at(0.),e.at(1.)] {
                        if !on_axis(tip) || along(tip) { continue }
                        arc = arc.intersection(PlanarField::half_plane(tip,delta(tip,center)).map_err(failure)?).map_err(failure)?;
                    }
                    arc
                }
            }
            Edge::Conic {..} => unreachable!("a loop with a conic is read by its boundary distance"),
        };
        constraints.push(field);
    }
    // Convex material lies in the convex hull of its boundary, hence this disk
    // contains it strictly. It also bounds profiles made solely of half-planes.
    // Intersected pairwise, a balanced tree: a loop of many chords (a spline's) stays well
    // within a field's depth, where one after another it would not.
    let mut level = vec![PlanarField::disk([0.;2],radius*2.).map_err(failure)?];
    level.extend(constraints);
    while level.len() > 1 {
        let mut next = Vec::with_capacity(level.len().div_ceil(2));
        let mut it = level.into_iter();
        while let Some(a) = it.next() {
            next.push(match it.next() { Some(b) => a.intersection(b).map_err(failure)?,None => a });
        }
        level = next;
    }
    // and within the loop's own box, which the disk about planar zero holds far wider where the
    // loop is drawn far from it
    let mut field = level.pop().expect("a convex field has its bounding disk");
    field.hull = Some(boxed(edges));
    Ok(field)
}

// One wall's distance, enclosed over a box by interval arithmetic. A segment is
// its perpendicular offset and the overshoot past either end; an arc is the
// ring distance where the box lies within its angular sector, the nearer
// endpoint where it lies wholly outside, and the ring's lower bound with the
// endpoints' upper bound between (the ring never exceeds an endpoint, which is
// on it). Sector membership is a pair of cross-product signs against the exact
// source vertices, so no trigonometry enters; a reflex sector is the complement
// of a convex one. Axis lines are no wall: they vanish in a full revolution.
#[derive(Clone,Debug)]
enum Wall {
    Segment {a:[I;2],direction:[I;2],length:I},
    Round {center:[I;2],radius:I,ends:[[I;2];2],from:[I;2],to:[I;2],reflex:bool},
    Circle {center:[I;2],radius:I},
    /// A conic's arc, enclosed by its pieces' control triangles (`Wall::conic`), halved once into
    /// a tree of them (`Conic`).
    Conic(std::sync::Arc<Conic>),
}

fn nonnegative(x: I) -> I { I::new(x.bounds()[0].max(0.),x.bounds()[1].max(0.)).unwrap() }
pub(super) fn magnitude(x: I) -> I {
    let [lo,hi] = x.bounds();
    if lo >= 0. { x } else if hi <= 0. { x.neg() } else { I::new(0.,(-lo).max(hi)).unwrap() }
}
fn wedge(a: [I;2],b: [I;2]) -> Result<I,Error> { a[0].mul(b[1])?.sub(a[1].mul(b[0])?) }
fn offset(p: [I;2],c: [I;2]) -> Result<[I;2],Error> { Ok([p[0].sub(c[0])?,p[1].sub(c[1])?]) }

impl Wall {
    fn of(edge: &Edge) -> Result<Option<Self>,Error> {
        Ok(Some(match *edge {
            Edge::Line {axis:true,..} => return Ok(None),
            Edge::Line {a,b,..} => {
                let (a,b) = (point(a)?,point(b)?);
                let chord = offset(b,a)?; let length = norm(chord)?;
                Self::Segment {a,direction:[chord[0].div(length)?,chord[1].div(length)?],length}
            }
            Edge::Arc {center,radius,sweep,..} if sweep.abs() >= TAU =>
                Self::Circle {center:point(center)?,radius:I::point(radius)?},
            Edge::Arc {center,radius,sweep,ends,..} => {
                let center = point(center)?; let radius = I::point(radius)?;
                let ccw = if sweep > 0. { [ends[0],ends[1]] } else { [ends[1],ends[0]] };
                let (from,to) = (offset(point(ccw[0])?,center)?,offset(point(ccw[1])?,center)?);
                // The arc's ends lie on its own circle along the vertices' directions.
                let on_circle = |v: [I;2]| -> Result<[I;2],Error> {
                    let scale = radius.div(norm(v)?)?;
                    Ok([center[0].add(v[0].mul(scale)?)?,center[1].add(v[1].mul(scale)?)?])
                };
                Self::Round {center,radius,ends:[on_circle(from)?,on_circle(to)?],from,to,
                    reflex:sweep.abs() > PI}
            }
            Edge::Conic {..} => Self::Conic(std::sync::Arc::new(Conic::new(&edge.conic()))),
        }))
    }

    /// A conic's arc's distance over a box `[lo, hi]`: above by the farthest corner from the
    /// nearest of its points sampled (each on the arc, read in floating point) and of the pieces'
    /// ends read, below by the nearest of its pieces' control triangles — the arc lies within each
    /// piece's triangle (positive weights), and the triangle within its bulge (its middle control
    /// point's height over the chord) of the arc, so a piece's gap is its distance to the arc less
    /// its bulge at most, which falls with the square of the piece's size. The pieces are read
    /// nearest first, each halved (off the tree halved once, `Conic`, and past it as it is reached),
    /// till the nearest left bulges no more than an eighth of the box or the rounding's slack, or is
    /// as deep as a piece goes: every piece left is no nearer, so its gap is the bound below. Read by
    /// discs about their triangles, whose gaps fall only as their size, a point's box (no width)
    /// halved every piece of a band about its nearest point to the deepest: the hypoid pinion's
    /// agreement probes read some 1 400 pieces a call, where they now read one or two.
    fn conic(c: &Conic,lo: P,hi: P) -> Result<I,Error> {
        let far2 = |q: P| { let (x,y) = ((q[0]-lo[0]).abs().max((q[0]-hi[0]).abs()),(q[1]-lo[1]).abs().max((q[1]-hi[1]).abs())); x*x+y*y };
        let mut upper2 = c.samples.iter().map(|&q| far2(q)).fold(f64::INFINITY,f64::min);
        let mut upper = upper2.sqrt();
        let fine = ((hi[0]-lo[0]).dhypot(hi[1]-lo[1])/8.).max(c.slack);
        type Open = std::collections::BinaryHeap<std::cmp::Reverse<(Gap,usize)>>;
        // the pieces met, each with its node in the tree (none past it), and the ones not yet read
        // by their gap, nearest first (the earlier met where two tie)
        let mut met: Vec<(ConicPiece,Option<usize>)> = Vec::with_capacity(64);
        let mut open: Open = std::collections::BinaryHeap::with_capacity(64);
        let meet = |piece: (ConicPiece,Option<usize>),met: &mut Vec<(ConicPiece,Option<usize>)>,open: &mut Open| {
            open.push(std::cmp::Reverse((Gap(triangle_gap(lo,hi,&piece.0.tri)),met.len())));
            met.push(piece);
        };
        meet((c.nodes[0],Some(0)),&mut met,&mut open);
        let mut lower = upper;
        while let Some(std::cmp::Reverse((Gap(gap),k))) = open.pop() {
            // every piece left is at least this far: so is the arc from the box
            if gap >= upper { break }
            let (ConicPiece {h,tri,bulge,depth},node) = met[k];
            let f2 = far2(tri[0]).min(far2(tri[2]));
            if f2 < upper2 { upper2 = f2; upper = f2.sqrt(); }
            if bulge+c.slack <= fine || depth >= 40 { lower = gap; break }
            let halves = match node {
                Some(i) if 2*i+2 < c.nodes.len() => [(c.nodes[2*i+1],Some(2*i+1)),(c.nodes[2*i+2],Some(2*i+2))],
                _ => Conic::halves(&h).map(|h| (Conic::piece(h,depth+1),None)),
            };
            for half in halves { meet(half,&mut met,&mut open) }
        }
        I::new((lower-c.slack).max(0.).min(upper),upper+c.slack)
    }

    fn distance(&self,p: [I;2]) -> Result<I,Error> {
        match self {
            Self::Segment {a,direction,length} => {
                let q = offset(p,*a)?;
                let along = q[0].mul(direction[0])?.add(q[1].mul(direction[1])?)?;
                let across = magnitude(wedge(q,*direction)?);
                let over = nonnegative(along.sub(*length)?);
                let under = nonnegative(along.neg());
                norm([across,over,under])
            }
            Self::Circle {center,radius} => Ok(magnitude(norm(offset(p,*center)?)?.sub(*radius)?)),
            Self::Round {center,radius,ends,from,to,reflex} => {
                let q = offset(p,*center)?;
                let ring = magnitude(norm(q)?.sub(*radius)?);
                let (first,second) = (wedge(*from,q)?.bounds(),wedge(q,*to)?.bounds());
                let (within,beyond) = if *reflex {
                    (first[0] >= 0. || second[0] >= 0.,first[1] < 0. && second[1] < 0.)
                } else {
                    (first[0] >= 0. && second[0] >= 0.,first[1] < 0. || second[1] < 0.)
                };
                if within { return Ok(ring); }
                let corners = min(norm(offset(p,ends[0])?)?,norm(offset(p,ends[1])?)?);
                if beyond { return Ok(corners); }
                let hi = corners.bounds()[1];
                I::new(ring.bounds()[0].min(hi),hi)
            }
            Self::Conic(c) => {
                let (x,y) = (p[0].bounds(),p[1].bounds());
                Self::conic(c,[x[0],y[0]],[x[1],y[1]])
            }
        }
    }
}

/// **A conic's arc halved once into a tree of pieces** (`Wall::conic`): its homogeneous control
/// net (`(x w, y w, w)`) halved by de Casteljau at a half `DEPTH` times, each piece kept with its
/// control triangle (its points; the first and last on the arc) and its bulge; and nine points on
/// the arc, the upper bound's samples. Pieces past the tree are halved as a box reaches them.
#[derive(Debug)]
struct Conic { nodes: Vec<ConicPiece>,samples: [P;9],slack: f64 }

/// A piece of a conic's arc: its homogeneous control net, its control triangle, how far its middle
/// control point stands off the chord, and how many halvings deep.
#[derive(Clone,Copy,Debug)]
struct ConicPiece { h: [[f64;3];3],tri: [P;3],bulge: f64,depth: usize }

/// A piece's gap from a box, ordered as `f64::total_cmp` orders it.
#[derive(Clone,Copy,PartialEq)]
struct Gap(f64);
impl Eq for Gap {}
impl PartialOrd for Gap { fn partial_cmp(&self,o: &Gap) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Gap { fn cmp(&self,o: &Gap) -> std::cmp::Ordering { self.0.total_cmp(&o.0) } }

/// **The distance from the box `[lo, hi]` to the triangle `t`**, both convex: nought where no axis
/// of either parts them (the box's two, the triangle's sides' normals), else the nearest of the
/// triangle's corners to the box and of the box's corners to the triangle's sides.
fn triangle_gap(lo: P,hi: P,t: &[P;3]) -> f64 {
    let corners = [lo,[hi[0],lo[1]],hi,[lo[0],hi[1]]];
    // parted along `n` where the two's projections do not overlap
    let parted = |n: P| {
        let along = |q: P| q[0]*n[0]+q[1]*n[1];
        let (a0,a1) = t.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),&q| (a.min(along(q)),b.max(along(q))));
        let (b0,b1) = corners.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),&q| (a.min(along(q)),b.max(along(q))));
        a1 < b0 || b1 < a0
    };
    let sides = [(t[0],t[1]),(t[1],t[2]),(t[2],t[0])];
    if !parted([1.,0.]) && !parted([0.,1.]) && sides.iter().all(|&(a,b)| !parted([a[1]-b[1],b[0]-a[0]])) { return 0. }
    let to_box = |q: P| { let (x,y) = ((lo[0]-q[0]).max(q[0]-hi[0]).max(0.),(lo[1]-q[1]).max(q[1]-hi[1]).max(0.)); x*x+y*y };
    let to_side = |q: P,(a,b): (P,P)| {
        let (d,r) = (delta(b,a),delta(q,a));
        let len2 = d[0]*d[0]+d[1]*d[1];
        let s = if len2 > 0. { ((r[0]*d[0]+r[1]*d[1])/len2).clamp(0.,1.) } else { 0. };
        let (x,y) = (r[0]-s*d[0],r[1]-s*d[1]);
        x*x+y*y
    };
    let mut nearest = t.iter().map(|&q| to_box(q)).fold(f64::INFINITY,f64::min);
    for &q in &corners { for &side in &sides { nearest = nearest.min(to_side(q,side)) } }
    nearest.sqrt()
}

impl Conic {
    /// How many times the tree halves the arc: 2¹⁰ pieces at its leaves.
    const DEPTH: usize = 10;

    fn new(seg: &crate::brep::planar::Seg) -> Conic {
        let crate::brep::planar::Seg::Conic {a,m,b,w} = *seg else { unreachable!("a conic's wall") };
        let scale = a[0].abs().max(a[1].abs()).max(b[0].abs()).max(b[1].abs()).max(m[0].abs()).max(m[1].abs());
        let slack = 64.*f64::EPSILON*(1.+scale);
        let samples = std::array::from_fn(|k| seg.point(k as f64/8.));
        let mut nodes: Vec<ConicPiece> = Vec::with_capacity((2 << Self::DEPTH)-1);
        nodes.push(Conic::piece([[a[0],a[1],1.],[w*m[0],w*m[1],w],[b[0],b[1],1.]],0));
        // breadth first, so a piece's halves are at `2 i + 1` and `2 i + 2`
        let mut i = 0;
        while nodes.len() < (2 << Self::DEPTH)-1 {
            let n = nodes[i];
            for half in Conic::halves(&n.h) { nodes.push(Conic::piece(half,n.depth+1)) }
            i += 1;
        }
        Conic {nodes,samples,slack}
    }

    /// A piece of the net `h`, `depth` halvings deep: its control triangle and its bulge, the
    /// middle control point's distance from the chord.
    fn piece(h: [[f64;3];3],depth: usize) -> ConicPiece {
        let at = |h: [f64;3]| [h[0]/h[2],h[1]/h[2]];
        let tri = [at(h[0]),at(h[1]),at(h[2])];
        let (d,r) = (delta(tri[2],tri[0]),delta(tri[1],tri[0]));
        let chord = (d[0]*d[0]+d[1]*d[1]).sqrt();
        let bulge = if chord > 0. { cross(d,r).abs()/chord } else { distance(tri[1],tri[0]) };
        ConicPiece {h,tri,bulge,depth}
    }

    /// A piece halved at its parameter's half, by de Casteljau in homogeneous coordinates.
    fn halves(h: &[[f64;3];3]) -> [[[f64;3];3];2] {
        let mid = |x: [f64;3],y: [f64;3]| -> [f64;3] { std::array::from_fn(|i| 0.5*(x[i]+y[i])) };
        let (l,r) = (mid(h[0],h[1]),mid(h[1],h[2]));
        let c = mid(l,r);
        [[h[0],l,c],[c,r,h[2]]]
    }
}

/// A box about every edge, in a hierarchy (`crate::bvh`): what lets a loop of thousands of chords
/// (a curve's) answer a point in the logarithm of its edges. Each box is its edge's own, grown by a
/// hair of the loop's reach, so a box passed by for being farther than the nearest edge found, or
/// clear of a point's ray, holds no edge that would have changed the answer: a point reads exactly
/// what a walk over every edge reads, ties to the earlier edge included. Over a box the enclosure
/// skips walls whose box lies past the least upper bound found, so it may be tighter than the
/// walk's, and is as sound: none of them can be nearer than that bound anywhere in the box.
#[derive(Clone,Debug)]
struct Boxes(std::sync::Arc<crate::bvh::Bvh<2>>);

impl Boxes {
    fn new(edges: &[Edge],reach: f64) -> Boxes {
        let grow = 1e-9*(1.+reach);
        Boxes(std::sync::Arc::new(crate::bvh::Bvh::new(edges.iter().map(|e| {
            let [lo,hi] = e.boxed();
            crate::bvh::Bounds {lo:[lo[0]-grow,lo[1]-grow],hi:[hi[0]+grow,hi[1]+grow]}
        }))))
    }

    /// The edge nearest `p` and its distance, the earlier edge where two tie.
    fn nearest(&self,edges: &[Edge],p: P) -> (f64,usize) {
        let best = std::cell::Cell::new((f64::INFINITY,usize::MAX));
        self.0.query_nearest(|b| b.gap(crate::bvh::Bounds {lo:p,hi:p}),|| best.get().0,|k| {
            let d = edges[k].distance(p);
            let (bd,bk) = best.get();
            if d < bd || (d == bd && k < bk) { best.set((d,k)) }
        });
        best.get()
    }

    /// Where the nearest edge's distance stands against `s` (at least 0), as `nearest`'s would:
    /// a box farther than `s` is passed by as one farther than the nearest found is, so only the
    /// edges within `s` are measured.
    fn nearest_side(&self,edges: &[Edge],p: P,s: f64) -> super::Side {
        let found = std::cell::Cell::new(f64::INFINITY);
        self.0.query_nearest(|b| b.gap(crate::bvh::Bounds {lo:p,hi:p}),|| found.get().min(s),|k| {
            let d = edges[k].distance(p);
            if d < found.get() { found.set(d) }
        });
        super::Side::of(found.get(),s)
    }

    /// How many of the edges `p`'s ray toward +x crosses.
    fn crossings(&self,edges: &[Edge],p: P) -> usize {
        let mut count = 0;
        self.0.query(|b| p[1] >= b.lo[1] && p[1] <= b.hi[1] && p[0] <= b.hi[0],|k| count += edges[k].crossings(p));
        count
    }

    /// Every wall's distance over box `p` folded by `min`, passing by a box farther than the least
    /// upper bound found: none of its walls could lower either end of the minimum.
    fn bounds(&self,walls: &[Option<Wall>],p: [I;2]) -> Result<Option<I>,Error> {
        let (lo,hi) = ([p[0].bounds()[0],p[1].bounds()[0]],[p[0].bounds()[1],p[1].bounds()[1]]);
        let nearest: std::cell::Cell<Option<I>> = std::cell::Cell::new(None);
        let mut failed = None;
        self.0.query_nearest(|b| b.gap(crate::bvh::Bounds {lo,hi})*(1.-1e-12),|| nearest.get().map_or(f64::INFINITY,|m| m.bounds()[1]),|k| {
            let Some(wall) = &walls[k] else { return };
            match wall.distance(p) {
                Ok(d) => nearest.set(Some(nearest.get().map_or(d,|m| min(m,d)))),
                Err(e) => failed = Some(e),
            }
        });
        match failed { Some(e) => Err(e),None => Ok(nearest.get()) }
    }
}

/// A simple closed loop as its signed boundary distance, interval-evaluable.
#[derive(Clone,Debug)]
pub(super) struct Profile { edges:Vec<Edge>,
    /// Per edge its wall, `None` for an axis line, which is no wall.
    walls:Vec<Option<Wall>>,reach:f64,boxes:Boxes,
    /// Per edge, whether the material lies on its left (a line) or inside its circle (an arc):
    /// read once off the loop a hair inside the edge's middle, for `carrier`.
    material:Vec<bool> }

impl Profile {
    fn new(edges: Vec<Edge>) -> Result<Self,String> {
        let walls = edges.iter().map(Wall::of).collect::<Result<Vec<_>,_>>().map_err(failure)?;
        if walls.iter().all(Option::is_none) { return Err("material profile has no wall".into()); }
        let reach = edges.iter().map(Edge::reach).fold(0_f64,f64::max);
        let boxes = Boxes::new(&edges,reach);
        let mut profile = Self {edges,walls,reach,boxes,material:Vec::new()};
        let eps = 1e-6*(1.+reach);
        profile.material = profile.edges.iter().map(|e| {
            let m = e.at(0.5);
            let probe = match *e {
                Edge::Line {a,b,..} => {
                    let d = [b[0]-a[0],b[1]-a[1]];
                    let l = (d[0]*d[0]+d[1]*d[1]).sqrt().max(f64::MIN_POSITIVE);
                    [m[0]-d[1]/l*eps,m[1]+d[0]/l*eps]
                }
                Edge::Arc {center,..} => {
                    let r = distance(m,center).max(f64::MIN_POSITIVE);
                    [m[0]+(center[0]-m[0])/r*eps,m[1]+(center[1]-m[1])/r*eps]
                }
                // as a line's: the left of travel
                Edge::Conic {..} => {
                    let d = e.tangent(0.5);
                    let l = (d[0]*d[0]+d[1]*d[1]).sqrt().max(f64::MIN_POSITIVE);
                    [m[0]-d[1]/l*eps,m[1]+d[0]/l*eps]
                }
            };
            profile.value(probe) < 0.
        }).collect();
        Ok(profile)
    }
    pub(super) fn reach(&self) -> f64 { self.reach }

    /// Whether every wall is a line or an arc.
    pub(super) fn straight_or_round(&self) -> bool { !self.edges.iter().any(|e| matches!(e,Edge::Conic {..})) }
    /// Whether `p` is inside the loop.
    pub(super) fn holds(&self,p: P) -> bool { self.boxes.crossings(&self.edges,p)%2 == 1 }
    /// The least of `wall`'s first number over the walls and the least of its second, `wall` the
    /// nearest and the farthest a wall is from the segment `[a, b]`: a wall whose box is past the
    /// least farthest found lowers neither.
    pub(super) fn over_walls(&self,a: P,b: P,wall: impl Fn(&Edge) -> [f64;2]) -> (f64,f64) {
        let about = crate::bvh::Bounds {lo:[a[0].min(b[0]),a[1].min(b[1])],hi:[a[0].max(b[0]),a[1].max(b[1])]};
        let best = std::cell::Cell::new((f64::INFINITY,f64::INFINITY));
        self.boxes.0.query_nearest(|x| x.gap(about),|| best.get().1,|k| {
            let ([n,f],(near,far)) = (wall(&self.edges[k]),best.get());
            best.set((near.min(n),far.min(f)));
        });
        best.get()
    }

    pub(super) fn edge_count(&self) -> usize { self.edges.len() }

    /// `value`, and the edge nearest the point, which decides it.
    pub(super) fn value_edge(&self,p: P) -> (f64,usize) {
        let (nearest,edge) = self.boxes.nearest(&self.edges,p);
        let inside = self.boxes.crossings(&self.edges,p)%2 == 1;
        (if inside { -nearest } else { nearest },if edge == usize::MAX { 0 } else { edge })
    }

    /// Edge `j`'s carrier, its whole line or circle, negative on the loop's material side of it
    /// (`Profile::material`).
    pub(super) fn carrier(&self,p: P,j: usize) -> f64 {
        let material = self.material[j];
        match self.edges[j] {
            Edge::Line {a,b,..} => {
                let d = [b[0]-a[0],b[1]-a[1]];
                let l = (d[0]*d[0]+d[1]*d[1]).sqrt().max(f64::MIN_POSITIVE);
                let left = (d[0]*(p[1]-a[1])-d[1]*(p[0]-a[0]))/l;
                if material { -left } else { left }
            }
            Edge::Arc {center,radius,..} => {
                let ring = distance(p,center)-radius;
                if material { ring } else { -ring }
            }
            // the conic's implicit form, a length to first order, turned positive on the left of
            // travel at its middle
            Edge::Conic {..} => {
                let seg = self.edges[j].conic();
                let (m,d) = (seg.point(0.5),seg.tangent(0.5));
                let k = 1e-6*(1.+self.reach)/(d[0]*d[0]+d[1]*d[1]).sqrt().max(f64::MIN_POSITIVE);
                let left = seg.implicit([m[0]-k*d[1],m[1]+k*d[0]]).signum()*seg.implicit(p);
                if material { -left } else { left }
            }
        }
    }

    /// The signed boundary distance at a point, in plain floating point.
    pub(super) fn value(&self,p: P) -> f64 { self.value_edge(p).0 }
    /// `Side::of(self.value(p), t)`: the ray's parity first, then the nearest edge sought only
    /// within the level, the value being the nearest distance outside and its negative inside.
    pub(super) fn side(&self,p: P,t: f64) -> super::Side {
        let inside = self.boxes.crossings(&self.edges,p)%2 == 1;
        let s = if inside { -t } else { t };
        // a distance is no less than 0
        let side = if s < 0. { super::Side::Above } else { self.boxes.nearest_side(&self.edges,p,s) };
        if inside { side.negated() } else { side }
    }

    pub(super) fn bounds(&self,p: [I;2]) -> Result<I,Error> {
        let nearest = self.boxes.bounds(&self.walls,p)?.expect("a profile keeps at least one wall");
        let [lo,hi] = nearest.bounds();
        // Clear of every wall, a connected box lies on one side of the loop.
        if lo > 0. {
            let centre = p.map(|v| { let [a,b] = v.bounds(); a*0.5+b*0.5 });
            let inside = self.boxes.crossings(&self.edges,centre)%2 == 1;
            return Ok(if inside { nearest.neg() } else { nearest });
        }
        I::new(-hi,hi)
    }
}

impl PlanarField {
    /// Any simple loop of lines and circular arcs, in any winding: the exact
    /// convex construction where it applies, the signed boundary distance elsewhere.
    pub(crate) fn from_loop(edges: &[Edge],join: f64) -> Result<Self,String> {
        let edges = ordered(edges,join)?;
        let (direction,is_convex) = turning(&edges)?;
        if is_convex { return convex(&edges,direction,join); }
        let hull = Some(boxed(&edges));
        let profile = Profile::new(edges)?;
        Ok(Self {node:Node::Profile(profile),depth:1,uses:[true;2],hull})
    }

    /// Whether moving this profile's field by a number moves each side as a draft does (#245):
    /// where every loop is convex and made of lines and whole circles, the field is the largest
    /// of exact distances from each side's line or circle (a hole's turned round), so its level
    /// `-d` is each side moved `d`. A concave corner's level would be rounded, and an arc's
    /// sector bounded by lines through its centre would move too: refused, naming why.
    pub(crate) fn draftable(loops: &[Vec<Edge>],join: f64) -> Result<(),String> {
        for l in loops {
            let edges = ordered(l,join)?;
            if !turning(&edges)?.1 {
                return Err("the field reads a drafted prism only where each of its loops is convex".into());
            }
            if edges.iter().any(|e| matches!(e,Edge::Conic {..}) || matches!(e,Edge::Arc {sweep,..} if sweep.abs() < TAU)) {
                return Err("the field reads a drafted prism only where its sides are lines and whole circles".into());
            }
        }
        Ok(())
    }

    /// One outer loop with every further loop subtracted as a hole.
    pub(crate) fn from_loops(loops: &[Vec<Edge>],join: f64) -> Result<Self,String> {
        let mut loops = loops.iter();
        let mut field = Self::from_loop(loops.next().ok_or("empty material profile")?,join)?;
        for hole in loops { field = field.difference(Self::from_loop(hole,join)?).map_err(failure)?; }
        Ok(field)
    }
}

impl RevolvedRegion {
    /// Convert the solved profile to an interval-evaluable material field. Each
    /// outer/hole loop is made of lines and circular arcs; hole loops are
    /// subtracted, regardless of winding. Axis edges are no wall.
    /// The field represents this snapshot; source-solve and axis-snapping error
    /// are separate from interval evaluation and are not certified by this conversion.
    pub fn field(&self) -> Result<RevolvedField,String> {
        if self.turn.is_some() { return Err("a revolution over part of a turn is its whole turn's field in common with a wedge (`spatial`)".into()) }
        RevolvedField::new(PlanarField::from_loops(&self.loops,self.axis_tolerance)?,self.origin,self.axis)
            .map_err(failure)
    }

    /// Its material in space: the field turned whole round, and over part of a turn in common with
    /// the wedge it turns through (#721 F1d) — a sector about the axis, from the half-plane its
    /// profile starts in through its turn, past the profile's reach, carried along the axis past
    /// its heights.
    pub fn spatial(&self) -> Result<super::SpatialField,String> {
        let whole: super::SpatialField = RevolvedField::new(PlanarField::from_loops(&self.loops,self.axis_tolerance)?,self.origin,
            self.axis).map_err(failure)?.into();
        let Some((start,toward,angle)) = self.turn else { return Ok(whole) };
        let r = 4.*self.loops.iter().flatten().map(Edge::reach).fold(1_f64,f64::max);
        let end = [r*angle.dcos(),r*angle.dsin()];
        let wedge = vec![Edge::Line {a:[0.,0.],b:[r,0.],axis:false},Edge::Arc {center:[0.,0.],radius:r,start:0.,sweep:angle,ends:[[r,0.],end]},
            Edge::Line {a:end,b:[0.,0.],axis:false}];
        let field = crate::solid::ExtrudedField::new(PlanarField::from_loops(&[wedge],0.)?,self.origin,start,toward,[-r,r]).map_err(failure)?;
        whole.intersection(field.into()).map_err(failure)
    }
}
