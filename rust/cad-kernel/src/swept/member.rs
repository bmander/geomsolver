//! **Whether a point is in a swept solid** (#721 X0, step 1): `x ∈ sweep(S, M)` exactly when the
//! point carried back, `M(t)⁻¹ x`, lies in the tool `S` for some roll `t` — the definition, read by
//! the kernel without the drawing. The tool is read off its B-rep, meshed within a bar
//! (`Solid`): its signed distance at a point is the distance to the nearest triangle, negative
//! where the triangles' generalised winding number says the point is inside (Jacobson, Kavan &
//! Sorkine-Hornung 2013), so a mesh that only nearly closes still classifies. Over the roll the
//! test is a branch and bound (`Swept::member`): at a roll the carried point stands at a signed
//! distance `d`; it moves no faster than the trajectory's speed bound `L`
//! (`Trajectory::inverse_point_speed_bound`), so over a stretch of half-width `h` about that roll
//! it stays outside where `d − sag > L h`, and it is inside where `d < −sag`. The stretches are read
//! best first, the one whose bound reaches deepest inside first (#810). A point the bound cannot
//! settle before the stretches shrink to `FINEST` of the roll stands within the mesh's sag of the
//! swept boundary, and is said so (`Unsettled`) rather than guessed.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::mesh::mesh;
use crate::topo::Brep;
use crate::trajectory::Trajectory;
use crate::util::bvh::{Bounds,Bvh};
use crate::util::interval::Interval;
use crate::util::space::{add,closest_on_triangle,cross,distance,dot,lerp,norm,sub};

type V = [f64;3];

/// The steps a path that encloses nothing is read at for its speed (`Swept::speed`): `closed::grain`'s.
const SAMPLED: usize = 4096;
/// The least stretch of the roll the bound halves to, as a part of the roll.
const FINEST: f64 = 1e-9;
/// The most stretches one point's test reads.
const MOST_READS: usize = 1 << 16;
/// The most instants of a run `Swept::deepest` reads exactly before it closes in on its turns.
const RUN_READS: usize = 32;
/// The most stretches `Swept::beyond` reads before it says `None`, the cautious answer: a ball near
/// the boundary whose proof would take more is left near, and its pairs met.
const BEYOND_READS: usize = 256;
/// How many reads of one point's test are charged to the meter together (`Charged`).
const CHARGED: u64 = 32;

/// **One point's reads charged to the build's meter `CHARGED` at a time**, and what is owed when the
/// test ends: one count shared by every thread, charged at each read, was a tenth of a raster's cut
/// in the contention on it. A build past its budget stops within `CHARGED` reads of where it went
/// past, in the same stage, at the same point.
struct Charged { x: V,owed: u64 }

impl Charged {
    /// A read taken: false once the build is to stop.
    fn read(&mut self) -> bool { self.owed += 1; self.owed < CHARGED || self.settle() }
    /// What is owed charged: false once the build is to stop.
    fn settle(&mut self) -> bool {
        let (x,n) = (self.x,std::mem::take(&mut self.owed));
        n == 0 || crate::util::meter::charge(crate::util::meter::Stage::Membership,n,|| (x,"membership".into()))
    }
}

impl Drop for Charged { fn drop(&mut self) { self.settle(); } }

/// A tool read for membership: its boundary meshed, scaled to the trajectory's units, a box
/// about each triangle, and how far the mesh may stand off the exact boundary (its measured sag,
/// and rounding's).
pub struct Solid { pts: Vec<V>,tris: Vec<[u32;3]>,tree: Bvh<3>,pub sag: f64,
    /// how far the mesh itself may stand off the boundary (`sag` is rounding's alone where the tool
    /// is read exactly, `exact`): what a line read on the mesh is held to (`line`)
    pub mesh_sag: f64,
    /// Each vertex's angle-weighted normal, where every edge at it bounds two triangles (`None` where
    /// not, the winding read instead), and each edge's, the sum of its two triangles' unit normals:
    /// the side of a point whose nearest point of the mesh is on a vertex or an edge read off it
    /// (Bærentzen & Aanæs 2005), exact for a closed mesh turned consistently outward.
    vertex_normals: Vec<Option<V>>,edge_normals: Vec<[Option<V>;3]>,
    /// a tool that is where every one of its faces' surfaces has it inside, each surface's implicit
    /// its signed distance (a ball, a torus, a drum, a wheel turned from a triangle): the surfaces,
    /// each with the sign its face reads outward, and the scale they are read at
    exact: Option<(Vec<(crate::geom::Surface,f64)>,f64)>,
    /// any other tool located exactly, its scale and its tolerance: where the mesh stands within
    /// twice its sag of a point, the point's distance read off the B-rep instead (`near_exact`)
    located: Option<(crate::query::Located<'static>,f64,f64)>,
    /// the tool located exactly whatever its kind, and its scale: where a burial is read
    /// (`Solid::nearest`)
    held: (crate::query::Located<'static>,f64),
    /// the mesh's box: what a slide of it can reach between two poses lies in the box of its
    /// corners at both (`Swept::clear_of`)
    bounds: (V,V) }

impl Solid {
    /// The B-rep `b` (its units) meshed within `bar` and read in units `1/scale` of its own (a
    /// millimetre B-rep read in a model's units of `scale` millimetres).
    pub fn new(b: &Brep,bar: f64,scale: f64) -> Result<Solid,KernelError> {
        let m = mesh(b,bar,0.1)?;
        let pts: Vec<V> = m.pts.iter().map(|p| p.map(|x| x/scale)).collect();
        if m.tris.is_empty() { return Err(KernelError::failed("the tool meshes to no triangle")) }
        let tree = Bvh::new(m.tris.iter().map(|t| {
            let [a,b,c] = t.map(|i| pts[i as usize]);
            Bounds {lo:std::array::from_fn(|k| a[k].min(b[k]).min(c[k])),hi:std::array::from_fn(|k| a[k].max(b[k]).max(c[k]))}
        }));
        // the sag measured on the mesh (none where every face is flat), and rounding's at its size
        let size = pts.iter().fold(0_f64,|r,p| r.max(norm(*p)));
        // (measured again over every side's middle and every middle, each against its face's surface:
        // the mesher's own measure reads its inner sides alone, and a point of the drafted slot's cone,
        // on the tool, stood 1.1e-3 off a mesh that measured 9.5e-4, which `beyond` then proved outside)
        // (where the tool is read exactly, `sag` is rounding's alone, and the measure is the mesh's
        // only, `mesh_sag`: what a line read on the mesh is held to)
        let exact = exactly(b,&m.pts).map(|faces| (faces,scale));
        let mesh_sag = {
            let off = |f: usize,x: V| b.faces()[f].surface.implicit(x).abs();
            // (spread over the cores: a free-form face's implicit is a search, and a fine mesh has
            // tens of thousands of triangles — read in runs of `RUN` neighbours, each run one item,
            // so a search starts warm from the foot found beside it (`util::warm`, forgotten at
            // every item): a screwed sheet's searched from cold at each of 77 000 points was a
            // fifth of a worm wheel's hobbing)
            const RUN: usize = 64;
            let measured = crate::util::par::indices(m.tris.len().div_ceil(RUN),|run| {
                (run*RUN..((run+1)*RUN).min(m.tris.len())).map(|i| {
                    let [p,q,r] = m.tris[i].map(|k| m.pts[k as usize]);
                    let centre = [(p[0]+q[0]+r[0])/3.,(p[1]+q[1]+r[1])/3.,(p[2]+q[2]+r[2])/3.];
                    [lerp(p,q,0.5),lerp(q,r,0.5),lerp(r,p,0.5),centre].into_iter().map(|x| off(m.of[i] as usize,x)).fold(0_f64,f64::max)
                }).fold(0_f64,f64::max)
            }).into_iter().fold(0_f64,f64::max);
            m.sag.max(measured)/scale+1e-12*(1.+size)
        };
        let sag = if exact.is_some() { 1e-12*(1.+size) } else { mesh_sag };
        let tol = crate::geom::tolerance(b.size());
        let located = if exact.is_some() { None } else {
            Some((crate::query::Located::owned(b.clone(),tol),scale,tol/scale))
        };
        let held = (crate::query::Located::owned(b.clone(),tol),scale);
        let (vertex_normals,edge_normals) = pseudo_normals(&pts,&m.tris);
        let bounds = pts.iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(l,h),p|
            (std::array::from_fn(|k| l[k].min(p[k])),std::array::from_fn(|k| h[k].max(p[k]))));
        Ok(Solid {pts,tris:m.tris,tree,sag,mesh_sag,vertex_normals,edge_normals,exact,located,held,bounds})
    }

    /// The signed distance at `p` read exactly (`exactly`): the greatest of the faces' signed distances.
    fn exact_at(&self,p: V) -> Option<f64> {
        let (faces,scale) = self.exact.as_ref()?;
        let q = p.map(|x| x*scale);
        Some(greatest(faces,q)/scale)
    }

    /// **The signed distance at `p` and how far it may stand off the boundary's own, read exactly
    /// where the mesh cannot**: the mesh's (`signed_near`) and its sag; but where that stands within
    /// twice the sag of the boundary and the tool is located (`located`), the B-rep's own
    /// (`Located::signed_near`), held to its tolerance — a point a hair off a sheet that another
    /// stands beside nearer than the mesh's sag (the tapered thread's flank and the wall of its
    /// group 4e-3 off it) read by the sweep's own boundary, not its mesh's.
    pub(crate) fn near_exact(&self,p: V) -> (f64,bool,f64) {
        let (d,inside) = self.signed_near(p);
        if d > 2.*self.sag { return (d,inside,self.sag) }
        let Some((located,scale,tol)) = &self.located else { return (d,inside,self.sag) };
        let q = p.map(|x| x*scale);
        match located.signed_near(q,(d+2.*self.sag)*scale) {
            Some(e) => ((e/scale).abs(),e < 0.,4.*tol),
            None if d <= *tol => (0.,false,4.*tol),
            None => (d,inside,self.sag),
        }
    }

    /// **The tool's exact signed distance at `p` (its units `1/scale`) within `reach`, and where on
    /// its boundary it is read** (`Located::nearest_feature`): the distance in `p`'s units, the
    /// feature and its point in the B-rep's own.
    pub fn nearest(&self,p: V,reach: f64) -> Option<crate::query::Nearest> {
        let (held,scale) = &self.held;
        let n = held.nearest_feature(p.map(|x| x*scale),reach*scale)?;
        Some(crate::query::Nearest {signed:n.signed/scale,..n})
    }

    /// **How far `p` stands from the boundary, where within `reach`**: `nearest`'s distance,
    /// unsigned, so read on an edge too, where `nearest` reads no side.
    pub(crate) fn near(&self,p: V,reach: f64) -> Option<f64> {
        let (held,scale) = &self.held;
        held.nearest_unsigned(p.map(|x| x*scale),reach*scale).map(|(d,_)| d/scale)
    }

    /// How many triangles the boundary is meshed in.
    pub(crate) fn triangles(&self) -> usize { self.tris.len() }

    /// How many of the mesh's vertices have a pseudo-normal: every edge at them bounding two triangles.
    pub fn manifold_vertices(&self) -> usize { self.vertex_normals.iter().filter(|n| n.is_some()).count() }

    /// How many vertices the boundary is meshed with.
    pub fn vertices(&self) -> usize { self.pts.len() }

    /// The distance from `p` to the meshed boundary.
    pub(crate) fn distance(&self,p: V) -> f64 {
        if let Some(d) = self.exact_at(p) { return d.abs() }
        let best = std::cell::Cell::new(f64::INFINITY);
        self.tree.query_nearest(|b| b.gap(Bounds {lo:p,hi:p}),|| best.get(),|i| {
            let [a,b,c] = self.tris[i].map(|k| self.pts[k as usize]);
            let d = distance(p,closest_on_triangle(p,a,b,c).0);
            if d < best.get() { best.set(d) }
        });
        best.get()
    }

    /// **The distance from `p` to the meshed boundary, and on which side `p` stands** (E1's zones):
    /// inside or not read off the nearest triangle's normal where the nearest point lies within that
    /// triangle — on a closed mesh turned outward, exactly the side — and off the winding number
    /// where it lies on a triangle's edge or corner, where the triangles there disagree.
    pub fn signed_near(&self,p: V) -> (f64,bool) {
        if let Some(d) = self.exact_at(p) { return (d.abs(),d < 0.) }
        let best = std::cell::Cell::new((f64::INFINITY,usize::MAX,[0.;3],crate::util::space::Region::Face));
        self.tree.query_nearest(|b| b.gap(Bounds {lo:p,hi:p}),|| best.get().0,|i| {
            let [a,b,c] = self.tris[i].map(|k| self.pts[k as usize]);
            let (q,region) = closest_on_triangle(p,a,b,c);
            let d = distance(p,q);
            if d < best.get().0 { best.set((d,i,q,region)) }
        });
        let (d,i,q,region) = best.get();
        if i == usize::MAX { return (d,false) }
        // on the face, its normal; on a vertex or an edge, its pseudo-normal where the mesh is a
        // closed manifold there
        use crate::util::space::Region;
        let n = match region {
            Region::Face => { let [a,b,c] = self.tris[i].map(|k| self.pts[k as usize]); Some(cross(sub(b,a),sub(c,a))) }
            Region::Vertex(k) => self.vertex_normals[self.tris[i][k as usize] as usize],
            Region::Edge(k) => self.edge_normals[i][k as usize],
        };
        if let Some(n) = n {
            let side = dot(sub(p,q),n);
            if side != 0. { return (d,side < 0.) }
        }
        (d,self.winding(p) > 0.5)
    }

    /// The generalised winding number at `p`: near 1 inside, near 0 outside.
    pub fn winding(&self,p: V) -> f64 {
        if let Some(d) = self.exact_at(p) { return if d < 0. { 1. } else { 0. } }
        let mut w = 0.;
        for t in &self.tris {
            let [a,b,c] = t.map(|k| sub(self.pts[k as usize],p));
            let (la,lb,lc) = (norm(a),norm(b),norm(c));
            let det = dot(a,cross(b,c));
            let div = la*lb*lc+dot(a,b)*lc+dot(b,c)*la+dot(c,a)*lb;
            w += 2.*det.datan2(div);
        }
        w/(4.*std::f64::consts::PI)
    }

    /// **Whether the line through `o` along the unit `d` meets the meshed tool** (a slide's shadow,
    /// `through`): the line cast through the triangles' boxes (`Bvh::query_ray`) and crossed with each
    /// triangle it enters (Möller–Trumbore); in where the middle of a stretch between two crossings
    /// stands inside deeper than the mesh's sag (`mesh_sag`), out where it crosses none and passes
    /// every triangle's side farther than the sag, and said to graze the boundary otherwise
    /// (`Unsettled::Near`, its parameter along the line). A line meets a bounded solid only by
    /// crossing its boundary, so no winding number is read.
    pub(crate) fn line(&self,o: V,d: V) -> Result<bool,Unsettled> {
        let (lo,hi) = self.bounds;
        let reach = distance(lo,hi)+distance(o,lerp(lo,hi,0.5));
        let sag = self.mesh_sag;
        let mut hits: Vec<f64> = Vec::new();
        self.tree.query_ray(o,d,-reach,reach,|i| {
            let [a,b,c] = self.tris[i].map(|k| self.pts[k as usize]);
            let (e1,e2) = (sub(b,a),sub(c,a));
            let q = cross(d,e2);
            let det = dot(e1,q);
            if det.abs() <= 1e-300 { return }
            let w = sub(o,a);
            let u = dot(w,q)/det;
            let r = cross(w,e1);
            let v = dot(d,r)/det;
            if u < 0. || v < 0. || u+v > 1. { return }
            hits.push(dot(e2,r)/det);
        });
        if hits.is_empty() {
            let (p,q) = (add(o,crate::util::space::scale(d,-reach)),add(o,crate::util::space::scale(d,reach)));
            // (whether the line meets a box grown by the sag: `query_ray`'s test, grown)
            let near = |b: Bounds<3>| {
                let (mut l,mut h) = (-reach,reach);
                for k in 0..3 {
                    let (b0,b1) = (b.lo[k]-sag,b.hi[k]+sag);
                    if d[k] == 0. { if o[k] < b0 || o[k] > b1 { return false } continue }
                    let (a,z) = ((b0-o[k])/d[k],(b1-o[k])/d[k]);
                    l = l.max(a.min(z));
                    h = h.min(a.max(z));
                    if h < l { return false }
                }
                true
            };
            let grazes = std::cell::Cell::new(false);
            self.tree.query(|b| !grazes.get() && near(b),|i| {
                let t = self.tris[i].map(|k| self.pts[k as usize]);
                if (0..3).any(|k| crate::util::space::segments_distance(p,q,t[k],t[(k+1)%3]) <= sag) { grazes.set(true) }
            });
            return if grazes.get() { Err(Unsettled::Near {at:0.}) } else { Ok(false) }
        }
        hits.sort_by(f64::total_cmp);
        for w in hits.windows(2) {
            let (depth,inside) = self.signed_near(add(o,crate::util::space::scale(d,0.5*(w[0]+w[1]))));
            if inside && depth > sag { return Ok(true) }
        }
        Err(Unsettled::Near {at:hits[0]})
    }

    /// The signed distance at `p`: negative inside.
    pub fn signed_distance(&self,p: V) -> f64 {
        let d = self.distance(p);
        if self.winding(p) > 0.5 { -d } else { d }
    }
}

/// **A tool read exactly** (#880 Q1b): where the tool is where every one of its faces' surfaces has it
/// inside — the surfaces a plane, a cylinder, a cone, a ball or a torus, each implicit its signed
/// distance — the greatest of those signed distances, each turned to read outward as its face does,
/// is 1-Lipschitz and nought on the boundary, negative inside and positive out: all membership's
/// proofs ask of a distance, with no sag. A mesh's sag (a hundredth of the tool on the screwed torus)
/// set the hair a trimmed piece's sides are read at, and two sheets touching along a path stand
/// within a thousandth of one another a centimetre off it, which no side read at that hair tells
/// apart. Taken only where every point of the tool's mesh (`boundary`) stands on the inner side of
/// every one of those surfaces — so no part of the tool is concave, the swept solid a turned ring
/// builds read so stood 12 inside where it was out — and held to the tool's own point location at
/// points over its box; `None` for any other tool, read off its mesh.
fn exactly(b: &Brep,boundary: &[V]) -> Option<Vec<(crate::geom::Surface,f64)>> {
    use crate::geom::Surface;
    let mut faces: Vec<(Surface,f64)> = Vec::new();
    for f in b.faces() {
        if !matches!(f.surface,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) { return None }
        // the sign that reads the face's outward side positive, at a point of the face
        let p = f.loops.iter().flatten().next().map(|c| { let e = &b.edges()[c.edge.index()]; e.point(0.5*(e.t[0]+e.t[1]),b.vertices()) })?;
        let n = f.outward(p)?;
        let g = f.surface.gradient(p);
        let sign = if crate::util::space::dot(n,g) < 0. { -1. } else { 1. };
        if !faces.iter().any(|(s,k)| *s == f.surface && *k == sign) { faces.push((f.surface.clone(),sign)) }
    }
    let size = b.size();
    let slack = 1e-6*(1.+size);
    if boundary.iter().any(|&p| greatest(&faces,p) > slack) { return None }
    // held to the tool's point location over its box grown by a quarter
    let located = crate::query::Located::new(b,1e-9*(1.+size));
    let (lo,hi) = b.bounds();
    let grow = 0.25*crate::util::space::distance(lo,hi);
    let mut rng = crate::util::rng::Rng::new(0x7001);
    for _ in 0..512 {
        let p: V = std::array::from_fn(|k| rng.uniform(lo[k]-grow,hi[k]+grow));
        let m = greatest(&faces,p);
        if m.abs() <= slack { continue }
        let inside = match located.solid_place(p) { crate::query::Place::In => true,crate::query::Place::Out => false,crate::query::Place::On => continue };
        if inside != (m < 0.) { return None }
    }
    Some(faces)
}

/// The greatest of the faces' signed distances at `p`, each turned to read outward (`exactly`).
fn greatest(faces: &[(crate::geom::Surface,f64)],p: V) -> f64 {
    faces.iter().map(|(s,sign)| sign*s.implicit(p)).fold(f64::NEG_INFINITY,f64::max)
}

/// Why a point's membership is not settled: it stands within the mesh's sag of the swept boundary
/// at roll `at`, or its trajectory could not be read or bounded, or the build asking stopped.
#[derive(Clone,Debug,PartialEq)]
pub enum Unsettled { Near { at: f64 },Unbounded,Unread(String),
    /// The build reading it went past its budget (`util::meter`): nothing more is read.
    Stopped }

/// A stretch of the roll membership is still to read (`Swept::member`): the least signed distance
/// its parent's reading allows over it, the order it was pushed in, and its ends. The heap takes
/// the least key first, and of equal keys the first pushed.
struct Stretch { key: f64,order: u64,lo: f64,hi: f64 }
impl PartialEq for Stretch { fn eq(&self,o: &Stretch) -> bool { self.cmp(o) == std::cmp::Ordering::Equal } }
impl Eq for Stretch {}
impl PartialOrd for Stretch { fn partial_cmp(&self,o: &Stretch) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Stretch {
    fn cmp(&self,o: &Stretch) -> std::cmp::Ordering { o.key.total_cmp(&self.key).then(o.order.cmp(&self.order)) }
}

/// A tool carried along a trajectory over a roll: what membership is read of. `sampled` asks for a
/// path that encloses nothing to be read at its sampled speed (`Swept::speed`) — no proof, and
/// asked for by name only (`swept::touched`'s entry, #942); otherwise such a path is `Unbounded`.
pub struct Swept<'a> { pub tool: &'a Solid,pub path: &'a Trajectory,pub roll: [f64;2],sampled: bool }

impl<'a> Swept<'a> {
    /// The tool carried along `path` over `roll`: a path that encloses nothing read as `Unbounded`.
    pub fn new(tool: &'a Solid,path: &'a Trajectory,roll: [f64;2]) -> Swept<'a> { Swept {tool,path,roll,sampled:false} }
    /// The same read at its sampled speed where its path encloses nothing (`sampled`).
    pub fn sampled(self) -> Swept<'a> { Swept {sampled:true,..self} }
}

impl Swept<'_> {
    /// Whether `x` stands more than `pad` past everything the tool reaches over `roll` along
    /// `path` where that is told by boxes alone: under a slide (a constant twist or one placed
    /// first) the tool's box carried to the roll's two ends and their hull, the sweep lying within it
    /// — so a path of pieces reads only the pieces near the point. Any other motion tells nothing.
    fn clear_of(&self,path: &Trajectory,[lo,hi]: [f64;2],x: V,pad: f64) -> bool {
        let (Trajectory::Twist(s) | Trajectory::Placed {twist:s,..}) = path else { return false };
        if !s.is_slide() { return false }
        let (Ok(p),Ok(q)) = (path.pose(lo),path.pose(hi)) else { return false };
        let (b0,b1) = self.tool.bounds;
        let pad = pad+self.tool.sag;
        let corners = (0..8).map(|k| std::array::from_fn(|i| if (k>>i)&1 == 0 { b0[i] } else { b1[i] }));
        let (mut l,mut h) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        for c in corners.flat_map(|c: V| [p.point(c),q.point(c)]) {
            for k in 0..3 { l[k] = l[k].min(c[k]); h[k] = h[k].max(c[k]); }
        }
        (0..3).any(|k| x[k] < l[k]-pad || x[k] > h[k]+pad)
    }

    /// **How fast `x` carried back moves over the roll**: the trajectory's bound
    /// (`Trajectory::inverse_point_speed_bound`) where it encloses its motion; where it is a path
    /// read only by evaluating it (`Trajectory::General` whose `Path` gives no `stretch`, the bench's
    /// runner's frame along its spline) and `sampled` is asked, the greatest of the carried point's own speed —
    /// `|v(M(t)⁻¹ x)|`, the frame's velocity there — over `SAMPLED` equal steps of the roll. That is
    /// no bound: membership along such a path is read as the depth trim reads it (#942), certain
    /// only as far as the path's speed does not rise between two steps past the greatest read.
    fn speed(&self,x: V,domain: Interval) -> Result<f64,Unsettled> {
        if let Ok(s) = self.path.inverse_point_speed_bound(x,domain) { return Ok(s) }
        let (true,Trajectory::General(p)) = (self.sampled,self.path) else { return Err(Unsettled::Unbounded) };
        if p.stretch(domain.bounds()[0],domain.bounds()[1]).is_some() { return Err(Unsettled::Unbounded) }
        let [a,b] = domain.bounds();
        let mut most = 0f64;
        for k in 0..=SAMPLED {
            let t = a+(b-a)*k as f64/SAMPLED as f64;
            let m = p.at(t).map_err(|e| Unsettled::Unread(e.msg))?;
            let q = p.pose(t).map_err(|e| Unsettled::Unread(e.msg))?.inverse().point(x);
            most = most.max(norm(m.velocity(q)));
        }
        if most.is_finite() { Ok(most) } else { Err(Unsettled::Unbounded) }
    }

    /// **Whether `x` is in the swept solid**, or why that is not settled (`Unsettled`). A path of
    /// pieces (K1) is read piece by piece over the stretch of the roll each holds, the sweep of a
    /// path its pieces' sweeps united: a member of any is one, and it is settled out only where every
    /// piece settles it so.
    ///
    /// **Read by the mesh first, and exactly only where that does not settle** (`near_exact`): the
    /// mesh's reading settles only where it stands clear of the boundary by its sag, where the exact
    /// one agrees with it, so the B-rep is read only where it can say more — every stretch near the
    /// tool read exactly cost the tapered thread's whole turn 1 850 core-seconds of membership, 8
    /// read by its mesh alone.
    pub fn member(&self,x: V) -> Result<bool,Unsettled> {
        match self.member_read(x,false) {
            Err(Unsettled::Near {..} | Unsettled::Unbounded) if self.tool.located.is_some() => self.member_read(x,true),
            read => read,
        }
    }

    /// `member`, the tool read by its mesh alone or, `exact`, exactly within its sag (`near_exact`).
    fn member_read(&self,x: V,exact: bool) -> Result<bool,Unsettled> {
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut unsettled = None;
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,0.) { continue }
                match (Swept {sampled:self.sampled,tool:self.tool,path:&piece.path,roll:[lo,hi]}).member(x) {
                    Ok(true) => return Ok(true),
                    Ok(false) => {}
                    Err(e) => { unsettled.get_or_insert(e); }
                }
            }
            return unsettled.map_or(Ok(false),Err)
        }
        let [a,b] = self.roll;
        let domain = Interval::new(a.min(b),a.max(b)).map_err(|_| Unsettled::Unbounded)?;
        let speed = self.speed(x,domain)?;
        // (and how fast the point carried back changes its speed, where the motion bounds that: a
        // stretch's reach is then also its speed read at the stretch's middle and that, `reach`)
        let accel = self.path.inverse_point_acceleration_bound(x,domain).ok().filter(|a| a.is_finite());
        let finest = FINEST*(b-a).abs().max(1e-300);
        // **best first** (#810): each stretch keyed by the least signed distance its parent's
        // reading allows over it, `d − L h`, the deepest first, ties in the order pushed — so a pose
        // where the point is inside is read before a stretch where it stands within the sag of the
        // boundary is halved down to `FINEST` (taken depth first, the left of the two, such a
        // stretch ran past `MOST_READS` before the right, where the point lay deep inside, was read)
        let mut frontier = std::collections::BinaryHeap::new();
        let mut pushed = 0u64;
        frontier.push(Stretch {key:f64::NEG_INFINITY,order:0,lo:a.min(b),hi:a.max(b)});
        let mut near: Option<f64> = None;
        let mut reads = 0;
        let mut charged = Charged {x,owed:0};
        while let Some(Stretch {lo,hi,..}) = frontier.pop() {
            reads += 1;
            // each stretch read counted against the build's budget (#777 V3), `CHARGED` at a time
            if !charged.read() { return Err(Unsettled::Stopped) }
            if reads > MOST_READS { return Err(near.map_or(Unsettled::Unbounded,|at| Unsettled::Near {at})) }
            let m = 0.5*(lo+hi);
            let pose = self.path.pose(m).map_err(|e| Unsettled::Unread(e.msg))?;
            // the side read off the nearest triangle's pseudo-normal, as `beyond` reads it, the
            // winding number only where the mesh is no closed manifold there (`signed_near`): the
            // winding number over every triangle at every stretch was nine tenths of a worm wheel's
            // hobbing (19 382 triangles, 28 s of 31)
            let back = pose.inverse().point(x);
            // (read exactly where the mesh stands within twice its sag, `near_exact`: its sag then
            // the tolerance's)
            let (mut d,inside,sag) = if exact { self.tool.near_exact(back) } else {
                let (d,inside) = self.tool.signed_near(back);
                (d,inside,self.tool.sag)
            };
            // (the mesh's own signed distance, its side read at any depth: the distance from it
            // within the sag is signed only for the bound below)
            let signed = if inside { -d } else { d };
            if d > sag && inside { d = -d }
            if d < -sag { return Ok(true) }
            let h = 0.5*(hi-lo);
            // **how far the point carried back strays from where it stands at the middle** over
            // the stretch: at most its speed bound times `h`, and — where the motion bounds its
            // acceleration `A` — at most its own speed there `|v(m)|` times `h` and `½ A h²` more
            // (Taylor's, the remainder bounded): near a point the tool passes close by, its depth a
            // quadratic dip, the bound's own speed past the point's own (85 for 30, the hypoid's
            // gear tooth turning about two skew axes) halved its stretches past `MOST_READS` before
            // the dip was cleared, where the speed it moves at there clears it in a third as many
            let mut reach = speed*h;
            if d-sag <= reach {
                if let Some(acc) = accel {
                    let v = self.path.at(m).map_err(|e| Unsettled::Unread(e.msg))?.inverse().velocity(x);
                    reach = reach.min(norm(v)*h+0.5*acc*h*h);
                }
            }
            if d-sag > reach { continue }
            // **once a pose has left the point within the sag, a stretch that cannot hold one
            // putting it inside by more is read no further**: the mesh's signed distance, which no
            // pose over the stretch takes below its middle's less the reach, never proves `x` in
            // there, so the stretch can only leave it unsettled again — the answer it leaves is
            // already this one. A point a hair off the swept boundary, within the sag of the tool
            // over a stretch of poses, was halved there down to `FINEST` until `MOST_READS` (each of
            // the bull-nose's ten candidates spent 131 074 reads on its first site)
            if near.is_some() && signed-reach >= -sag { continue }
            if h <= finest { near.get_or_insert(m); continue }
            let key = d-reach;
            for (lo,hi) in [(lo,m),(m,hi)] { pushed += 1; frontier.push(Stretch {key,order:pushed,lo,hi}) }
        }
        match near { Some(at) => Err(Unsettled::Near {at}),None => Ok(false) }
    }

    /// **Whether `x` stands more than `r` from the swept boundary, and on which side** (E1, #880;
    /// docs/swept-solid-design.md §12, P3): `Some(true)` where `m(x) < −r`, `m(x)` the least signed
    /// distance from the tool of `x` carried back over the roll — so every point within `r` of `x`
    /// is a member, `m` being 1-Lipschitz (a signed distance is, and a rigid motion keeps
    /// distances); `Some(false)` where `m(x) > r`, so none is; `None` where neither is proved. Read
    /// as `member` reads (the mesh's sag, the trajectory's speed bound `L` over each stretch), a
    /// stretch halved no further than `L h ≤ r/4` and no more than `BEYOND_READS` read, past which
    /// it proves nothing: `None` is the cautious answer, never a wrong one.
    pub(crate) fn beyond(&self,x: V,r: f64) -> Result<Option<bool>,Unsettled> {
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut out = Some(false);
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,r) { continue }
                match (Swept {sampled:self.sampled,tool:self.tool,path:&piece.path,roll:[lo,hi]}).beyond(x,r)? {
                    Some(true) => return Ok(Some(true)),
                    Some(false) => {}
                    None => out = None,
                }
            }
            return Ok(out)
        }
        let [a,b] = self.roll;
        let domain = Interval::new(a.min(b),a.max(b)).map_err(|_| Unsettled::Unbounded)?;
        let speed = self.speed(x,domain)?;
        let sag = self.tool.sag;
        let mut frontier = std::collections::BinaryHeap::new();
        let mut pushed = 0u64;
        frontier.push(Stretch {key:f64::NEG_INFINITY,order:0,lo:a.min(b),hi:a.max(b)});
        // whether some pose stands within `r` (and the sag) of the tool, so `m(x) > r` is not proved
        let mut near = false;
        let mut reads = 0;
        let mut charged = Charged {x,owed:0};
        while let Some(Stretch {lo,hi,key,..}) = frontier.pop() {
            // the deepest any stretch left may reach is short of proving `x` inside: nothing more
            if key >= -r-sag && near { return Ok(None) }
            reads += 1;
            if !charged.read() { return Err(Unsettled::Stopped) }
            if reads > BEYOND_READS { return Ok(None) }
            let m = 0.5*(lo+hi);
            let pose = self.path.pose(m).map_err(|e| Unsettled::Unread(e.msg))?;
            let back = pose.inverse().point(x);
            let (mut d,inside) = self.tool.signed_near(back);
            if d > r+sag && inside { d = -d }
            if d < -r-sag { return Ok(Some(true)) }
            if d <= r+sag { near = true }
            let h = 0.5*(hi-lo);
            if d-sag-speed*h > r { continue }
            if speed*h <= 0.25*r { near = true; continue }
            let key = d-sag-speed*h;
            for (lo,hi) in [(lo,m),(m,hi)] { pushed += 1; frontier.push(Stretch {key,order:pushed,lo,hi}) }
        }
        Ok(if near { None } else { Some(false) })
    }

    /// **What holds `x` deepest inside the tool over the roll, where something holds it by more
    /// than `eps`** (`Burial`; the trim in the sweep's coordinates, docs/exact-sheets-plan.md):
    /// `φ(s)`, the tool's signed distance at `M(s)⁻¹x`, sought below `−eps` best first over
    /// stretches of the roll, each stretch read at its middle and bounded below by that less the
    /// point's reach over it (`speed h`, or its own speed there and the acceleration's bound), the
    /// mesh's distance less its sag where that settles it and the tool's exact one where it is
    /// near (`Solid::nearest`); a stretch that cannot reach `−eps` is read no further. Where one
    /// does, the instant is polished to the least of `φ` about it (golden section over the stretch
    /// either side) and given with the feature of the tool there. A point of a candidate sheet lies
    /// on the tool at its own instant, where `φ` dips to nought and no further: so it is buried
    /// exactly where another instant holds it, read on the sheet itself. `None` where no instant
    /// holds `x` by more than `eps`; `Unbounded` past `MOST_READS`.
    pub fn buried(&self,x: V,eps: f64) -> Result<Option<Burial>,Unsettled> {
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut deepest: Option<Burial> = None;
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,0.) { continue }
                if let Some(found) = (Swept {sampled:self.sampled,tool:self.tool,path:&piece.path,roll:[lo,hi]}).buried(x,eps)? {
                    if deepest.is_none_or(|d| found.depth < d.depth) { deepest = Some(found) }
                }
            }
            return Ok(deepest)
        }
        let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
        self.bury_over(x,eps,&[[a,b]])
    }

    /// **The least of `φ` over the roll read at `samples` steps, and where it is** (`Burial`,
    /// whatever its sign; the trim in the sweep's coordinates, docs/exact-sheets-plan.md). The
    /// mesh's distance is read at the steps, a step whose reading stands clear by more than the
    /// sag stepping over those the point cannot have moved that far by (its speed there and the
    /// acceleration's bound): those are clear, `φ` above nought, by bound. Each run of steps where
    /// the reading comes within the sag and the point's reach over a half step is read exactly
    /// (`Located::nearest_warm`, each foot read on from the last) at a stride of its steps, and
    /// a least of `φ` closed in on where its rate — the point's speed along the distance's
    /// gradient — turns from falling to rising between two readings, or where it rises from the
    /// roll's start or falls to its end. A point of a candidate sheet sits on the tool at its own
    /// instant, where `φ` dips to nought, and beside it slides along the tool where its face is
    /// swept along itself (a thread's flank turned about its axis), `φ` within a sag of nought
    /// over a long stretch: no bound by the point's speed settles that stretch short of a step
    /// that moves the point a tolerance, and `buried` halves it past `MOST_READS`. Here it is read
    /// at the stride's resolution instead: a dip between two readings whose rates both fall, or
    /// both rise, is not sought. `None` where no step comes within reach of the tool.
    pub fn deepest(&self,x: V,samples: usize) -> Result<Option<Burial>,Unsettled> {
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut deepest: Option<Burial> = None;
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,0.) { continue }
                let n = ((samples as f64*(hi-lo)/(b-a)).ceil() as usize).max(2);
                if let Some(found) = (Swept {sampled:self.sampled,tool:self.tool,path:&piece.path,roll:[lo,hi]}).deepest(x,n)? {
                    if deepest.is_none_or(|d| found.depth < d.depth) { deepest = Some(found) }
                }
            }
            return Ok(deepest)
        }
        let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
        let n = samples.max(2);
        let h = (b-a)/n as f64;
        let domain = Interval::new(a,b).map_err(|_| Unsettled::Unbounded)?;
        let speed = self.speed(x,domain)?;
        let accel = self.path.inverse_point_acceleration_bound(x,domain).ok().filter(|a| a.is_finite());
        let back = |s: f64| -> Result<V,Unsettled> { Ok(self.path.pose(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().point(x)) };
        // (each instant's mesh distance, and how far the point moves over the half step either
        // side: by its own speed there and the acceleration's bound, else the speed's bound. An
        // instant whose mesh distance stands clear by more than its sag holds the instants on to
        // where the point could have moved that far clear too, which are stepped over, read as
        // clear; `NaN` for those)
        let reach = |s: f64| -> Result<(f64,f64),Unsettled> { Ok(match accel {
            Some(acc) => (norm(self.path.at(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().velocity(x)).min(speed),acc),
            None => (speed,0.),
        }) };
        let mut meshed = vec![f64::NAN;n+1];
        let mut moved = vec![0.;n+1];
        let mut i = 0;
        while i <= n {
            let s = a+h*i as f64;
            let (d,inside) = self.tool.signed_near(back(s)?);
            let m = if inside { -d } else { d };
            let (v,acc) = reach(s)?;
            meshed[i] = m;
            moved[i] = 0.5*v*h+0.125*acc*h*h;
            // (how far on the point cannot come within the sag: `v t + acc t²/2 = m − sag`)
            let clear = m-self.tool.sag;
            let far = if !(clear > 0.) { 0. } else if acc > 0. { (-(v)+(v*v+2.*acc*clear).sqrt())/acc } else { clear/v.max(1e-300) };
            i += ((far/h).floor() as usize).max(1);
        }
        let most = moved.iter().fold(0f64,|m,&r| m.max(r));
        let (located,scale) = &self.tool.held;
        let mut feet = crate::query::Feet::default();
        // (`φ` and its rate at an instant: the rate the point's speed along the distance's
        // gradient, read off the feature, `(q − at)/φ`)
        let mut read = |s: f64,within: f64| -> Result<Read,Unsettled> {
            let q = back(s)?;
            let Some(n) = located.nearest_warm(q.map(|c| c*scale),within*scale,&mut feet) else { return Ok(Read {s,phi:within,rate:f64::NAN,nearest:None}) };
            let v = self.path.at(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().velocity(x);
            let g = sub(q.map(|c| c*scale),n.at);
            let rate = if n.signed != 0. { dot(g,v)/n.signed } else { f64::NAN };
            Ok(Read {s,phi:n.signed/scale,rate,nearest:Some(crate::query::Nearest {signed:n.signed/scale,..n})})
        };
        let mut deepest: Option<Burial> = None;
        let keep = |r: &Read,deepest: &mut Option<Burial>| if let Some(nearest) = r.nearest {
            if deepest.is_none_or(|d| r.phi < d.depth) { *deepest = Some(Burial {at:r.s,depth:r.phi,nearest}) }
        };
        let finest = FINEST*(b-a).max(1e-300);
        let close = |i: usize| meshed[i] <= self.tool.sag+moved[i];
        let mut i = 0;
        while i <= n {
            if !close(i) { i += 1; continue }
            let start = i;
            while i <= n && close(i) { i += 1 }
            // (the run read exactly at a stride of its steps, `RUN_READS` readings at most, and its
            // ends; a least of `φ` lies where its rate turns from falling to rising between two,
            // or at an end of the roll it rises from or falls to)
            let stride = (i-start).div_ceil(RUN_READS).max(1);
            let mut at: Vec<usize> = (start..i).step_by(stride).collect();
            if at.last() != Some(&(i-1)) { at.push(i-1) }
            let reads: Vec<Read> = at.iter().map(|&k| read(a+h*k as f64,meshed[k].abs()+2.*self.tool.sag+moved[k])).collect::<Result<_,_>>()?;
            for r in &reads { keep(r,&mut deepest) }
            for w in reads.windows(2) {
                let (l,r) = (&w[0],&w[1]);
                if !(l.rate < 0. && r.rate > 0.) { continue }
                // (the turn closed in on by the secant of the rate, kept to its bracket, halved
                // where the secant stalls)
                let (mut l,mut r) = (l.clone(),r.clone());
                for k in 0..40 {
                    if r.s-l.s <= finest { break }
                    let t = if k % 3 == 2 { 0.5*(l.s+r.s) } else { l.s-l.rate*(r.s-l.s)/(r.rate-l.rate) };
                    let t = t.clamp(l.s+0.05*(r.s-l.s),r.s-0.05*(r.s-l.s));
                    let m = read(t,l.phi.abs().max(r.phi.abs())+2.*self.tool.sag+most)?;
                    keep(&m,&mut deepest);
                    if !m.rate.is_finite() { break }
                    if m.rate < 0. { l = m } else { r = m }
                }
            }
            // (the roll's ends, where `φ` rises from the first or falls to the last)
            if let Some(f) = reads.first() { if start == 0 && f.rate > 0. { keep(f,&mut deepest) } }
            if let Some(l) = reads.last() { if i-1 == n && l.rate < 0. { keep(l,&mut deepest) } }
        }
        Ok(deepest)
    }

    /// `buried`'s search over `stretches` of the roll.
    fn bury_over(&self,x: V,eps: f64,stretches: &[[f64;2]]) -> Result<Option<Burial>,Unsettled> {
        let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
        let domain = Interval::new(a,b).map_err(|_| Unsettled::Unbounded)?;
        let speed = self.speed(x,domain)?;
        let accel = self.path.inverse_point_acceleration_bound(x,domain).ok().filter(|a| a.is_finite());
        let sag = self.tool.sag;
        let finest = FINEST*(b-a).max(1e-300);
        // the exact signed distance at an instant, and where it is read
        let exact = |s: f64,reach: f64| -> Result<Option<crate::query::Nearest>,Unsettled> {
            let back = self.path.pose(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().point(x);
            Ok(self.tool.nearest(back,reach))
        };
        let mut frontier = std::collections::BinaryHeap::new();
        let mut pushed = 0u64;
        for &[lo,hi] in stretches { pushed += 1; frontier.push(Stretch {key:f64::NEG_INFINITY,order:pushed,lo,hi}) }
        let mut reads = 0;
        let mut charged = Charged {x,owed:0};
        let mut found: Option<(f64,f64)> = None;
        while let Some(Stretch {lo,hi,..}) = frontier.pop() {
            reads += 1;
            if !charged.read() { return Err(Unsettled::Stopped) }
            if reads > MOST_READS { return Err(Unsettled::Unbounded) }
            let m = 0.5*(lo+hi);
            let h = 0.5*(hi-lo);
            let back = self.path.pose(m).map_err(|e| Unsettled::Unread(e.msg))?.inverse().point(x);
            let (d,inside) = self.tool.signed_near(back);
            let mut reach = speed*h;
            if let Some(acc) = accel {
                let v = self.path.at(m).map_err(|e| Unsettled::Unread(e.msg))?.inverse().velocity(x);
                reach = reach.min(norm(v)*h+0.5*acc*h*h);
            }
            // (the mesh's distance, signed, bounds the exact one within its sag)
            let meshed = if inside { -d } else { d };
            if meshed-sag-reach >= -eps { continue }
            if meshed+sag < -eps { found = Some((m,h)); break }
            // (near the tool: its exact distance, which the mesh's stands within the sag of)
            let e = match self.tool.nearest(back,d+2.*sag) { Some(n) => n.signed,None => meshed };
            if e < -eps { found = Some((m,h)); break }
            if e-reach >= -eps || h <= finest { continue }
            for (lo,hi) in [(lo,m),(m,hi)] { pushed += 1; frontier.push(Stretch {key:e-reach,order:pushed,lo,hi}) }
        }
        let Some((m,h)) = found else { return Ok(None) };
        // (the least of `φ` about the instant found, by golden section over the stretch either side)
        // (read to any depth: the tool's own size)
        let reach = crate::util::space::distance(self.tool.bounds.0,self.tool.bounds.1)+eps;
        let phi = |s: f64| -> Result<f64,Unsettled> { Ok(exact(s,reach)?.map_or(f64::INFINITY,|n| n.signed)) };
        let (mut lo,mut hi) = ((m-2.*h).max(a),(m+2.*h).min(b));
        const G: f64 = 0.618_033_988_749_894_9;
        let (mut c,mut e) = (hi-G*(hi-lo),lo+G*(hi-lo));
        let (mut fc,mut fe) = (phi(c)?,phi(e)?);
        for _ in 0..80 {
            if hi-lo <= finest { break }
            if fc < fe { hi = e; e = c; fe = fc; c = hi-G*(hi-lo); fc = phi(c)? }
            else { lo = c; c = e; fc = fe; e = lo+G*(hi-lo); fe = phi(e)? }
        }
        let (mut at,mut best) = (m,phi(m)?);
        for (s,f) in [(c,fc),(e,fe)] { if f < best { (at,best) = (s,f) } }
        let _ = best;
        let Some(nearest) = exact(at,reach)? else { return Ok(None) };
        Ok((nearest.signed < -eps).then_some(Burial {at,depth:nearest.signed,nearest}))
    }
}

/// **What holds a point deepest inside the tool over the roll** (`Swept::buried`): the instant,
/// the tool's signed distance there (negative, in the trajectory's units) and where on the tool's
/// boundary that is read (`query::Nearest`, the feature and its point in the tool's own frame).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Burial { pub at: f64,pub depth: f64,pub nearest: crate::query::Nearest }

/// `φ` read exactly at an instant (`Swept::deepest`), its rate there, and the feature read.
#[derive(Clone,Copy,Debug)]
struct Read { s: f64,phi: f64,rate: f64,nearest: Option<crate::query::Nearest> }



/// **A mesh's pseudo-normals** (Bærentzen & Aanæs 2005): each vertex's, its triangles' unit normals
/// weighted by their angles there, and each triangle's edges' (`ab`, `bc`, `ca`, as
/// `Region::Edge` numbers them), the two triangles' on the edge summed — `None` at a vertex with an
/// edge not bounding exactly two triangles, and for such an edge, where the side is read by the
/// winding instead.
fn pseudo_normals(pts: &[V],tris: &[[u32;3]]) -> (Vec<Option<V>>,Vec<[Option<V>;3]>) {
    use crate::util::space::{add,scale,triangle_normal,normalised};
    let normals: Vec<V> = tris.iter().map(|t| { let [a,b,c] = t.map(|k| pts[k as usize]); triangle_normal(a,b,c).unwrap_or([0.;3]) }).collect();
    let mut vertex: Vec<V> = vec![[0.;3];pts.len()];
    let mut edges: std::collections::BTreeMap<(u32,u32),(V,u32)> = std::collections::BTreeMap::new();
    let key = |x: u32,y: u32| (x.min(y),x.max(y));
    for (t,&n) in tris.iter().zip(&normals) {
        let [a,b,c] = t.map(|k| pts[k as usize]);
        for (k,(p,q,r)) in [(a,b,c),(b,c,a),(c,a,b)].into_iter().enumerate() {
            let (Some(u),Some(v)) = (normalised(sub(q,p)),normalised(sub(r,p))) else { continue };
            vertex[t[k] as usize] = add(vertex[t[k] as usize],scale(n,dot(u,v).clamp(-1.,1.).acos()));
        }
        for (x,y) in [(t[0],t[1]),(t[1],t[2]),(t[2],t[0])] {
            let e = edges.entry(key(x,y)).or_insert(([0.;3],0));
            e.0 = add(e.0,n);
            e.1 += 1;
        }
    }
    let mut sound = vec![true;pts.len()];
    for (&(x,y),&(_,count)) in &edges { if count != 2 { sound[x as usize] = false; sound[y as usize] = false; } }
    let vertex = vertex.into_iter().zip(sound).map(|(n,ok)| (ok && norm(n) > 0.).then_some(n)).collect();
    let edge = |x: u32,y: u32| edges.get(&key(x,y)).filter(|(n,count)| *count == 2 && norm(*n) > 0.).map(|e| e.0);
    let per_triangle = tris.iter().map(|t| [edge(t[0],t[1]),edge(t[1],t[2]),edge(t[2],t[0])]).collect();
    (vertex,per_triangle)
}
