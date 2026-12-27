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
use crate::trajectory::{Motion,Pose,Trajectory};
use std::sync::OnceLock;
use crate::util::bvh::{Bounds,Bvh};
use crate::util::interval::Interval;
use crate::util::space::{add,closest_on_triangle,cross,distance,dot,lerp,norm,scale,sub};

pub(crate) mod band;
mod certificate;
mod runs;
pub(super) use runs::Depth;

type V = [f64;3];

/// The steps a path that encloses nothing is read at for its speed (`Swept::speed`): `closed::grain`'s.
const SAMPLED: usize = 4096;
/// The least stretch of the roll the bound halves to, as a part of the roll.
const FINEST: f64 = 1e-9;
/// The most stretches one point's test reads.
const MOST_READS: usize = 1 << 16;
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
pub struct Solid {
    // Outward supporting planes in trajectory units, if the whole shell
    // is their intersection. Shared by every constant-twist leg.
    planes: Option<Vec<(V,V)>>,
    /// whether every face is flat between straight edges, so its mesh is the tool itself (`round`)
    flat: bool,
    band: Option<band::Band>,
    pts: Vec<V>,tris: Vec<[u32;3]>,tree: Bvh<3>,pub sag: f64,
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
        let planes = if scale > 0. && scale.is_finite() {
            super::envelope::polyhedron::supports(b,1e-12*b.size()).map(|planes|
                planes.into_iter().map(|(p,n)| (p.map(|x| x/scale),n)).collect())
        } else { None };
        // A supporting-plane proof also supplies the exact distance
        // constraints. Avoid a second recognition by mesh and probes.
        let exact = if planes.is_some() {
            let faces = b.faces().iter().map(|f| (f.surface.clone(),if f.reversed { -1. } else { 1. })).collect();
            Some((faces,scale))
        } else { exactly(b,&m.pts).map(|faces| (faces,scale)) };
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
        let flat = b.faces().iter().all(|f| matches!(f.surface,crate::geom::Surface::Plane(_)))
            && b.edges().iter().all(|e| matches!(e.curve,crate::topo::EdgeCurve::Curve(crate::geom::Curve::Line {..})));
        Ok(Solid {planes,flat,band:band::Band::of(b),pts,tris:m.tris,tree,sag,mesh_sag,vertex_normals,edge_normals,exact,located,held,bounds})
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
        let (d,side) = self.sided(p);
        (d,side.unwrap_or_else(|| d < f64::INFINITY && self.winding(p) > 0.5))
    }

    /// **Whether a ball of `radius` about `p` is proved inside**: `signed_near`, with a point beside
    /// a corner that is no manifold there told no, and not read off the winding number, which costs
    /// every triangle.
    pub(in crate::swept) fn holds(&self,p: V,radius: f64) -> bool {
        let (lo,hi) = self.bounds;
        if (0..3).any(|k| p[k]-lo[k] < radius || hi[k]-p[k] < radius) { return false }
        if let Some(d) = self.exact_at(p) { return -d > radius+self.sag }
        matches!(self.sided(p),(d,Some(true)) if d > radius+self.sag)
    }

    /// The distance from `p` to the boundary as meshed, below nought inside. Beside a corner that is
    /// no manifold there it is taken for outside, and the winding number is not read.
    pub(in crate::swept) fn signed_beside(&self,p: V) -> f64 {
        if let Some(d) = self.exact_at(p) { return d }
        let (d,side) = self.sided(p);
        if side == Some(true) { -d } else { d }
    }

    /// The distance to the mesh, and the side where a normal tells it.
    fn sided(&self,p: V) -> (f64,Option<bool>) {
        let best = std::cell::Cell::new((f64::INFINITY,usize::MAX,[0.;3],crate::util::space::Region::Face));
        self.tree.query_nearest(|b| b.gap(Bounds {lo:p,hi:p}),|| best.get().0,|i| {
            let [a,b,c] = self.tris[i].map(|k| self.pts[k as usize]);
            let (q,region) = closest_on_triangle(p,a,b,c);
            let d = distance(p,q);
            if d < best.get().0 { best.set((d,i,q,region)) }
        });
        let (d,i,q,region) = best.get();
        if i == usize::MAX { return (d,None) }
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
            if side != 0. { return (d,Some(side < 0.)) }
        }
        (d,None)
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
    use crate::geom::Surface;
    // The same expressions as Surface::implicit. A plane needs
    // only its height, with no radial coordinate or section foot.
    faces.iter().map(|(s,sign)| sign*match s {
        Surface::Plane(f) => dot(sub(p,f.o),f.z),
        Surface::Cylinder(f,r) => {
            let q = sub(p,f.o);
            dot(q,f.x).dhypot(dot(q,f.y))-r
        }
        Surface::Sphere(f,r) => {
            let [x,y,z] = f.local(p);
            x.dhypot(y).dhypot(z)-r
        }
        Surface::Torus(f,r,h) => {
            let [x,y,z] = f.local(p);
            (x.dhypot(y)-r).dhypot(z)-h
        }
        _ => s.implicit(p),
    }).fold(f64::NEG_INFINITY,f64::max)
}

/// One convex constraint suffices to exclude the entire interval.
/// Its supporting plane at q bounds the signed field from below.
/// A reversed plane remains affine. Other reversed constraints and
/// torus faces have no such global support.
fn separates(faces: &[(crate::geom::Surface,f64)],k: f64,q: V,v: V,h: f64,margin: f64) -> bool {
    use crate::geom::Surface;
    faces.iter().any(|(f,sign)| {
        if !matches!(f,Surface::Plane(_)) && (*sign < 0. || matches!(f,Surface::Torus(..))) { return false }
        if let Surface::Cone(_,_,angle) = f {
            if angle.abs() > std::f64::consts::FRAC_PI_2 { return false }
        }
        let d = sign*f.implicit(q)/k;
        d > margin && d-dot(f.gradient(q),v).abs()*h > margin
    })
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
pub struct Swept<'a> {
    pub tool: &'a Solid,pub path: &'a Trajectory,pub roll: [f64;2],
    sampled: bool,
    speeds: OnceLock<Speeds>,
}

// A sampled spline path needs the same poses and rates at every
// query. Store both since Path may implement pose independently.
// The caller can replace the public path/roll on a Swept.
struct Speeds {
    path: std::sync::Arc<dyn crate::trajectory::Path>,roll: [f64;2],
    rows: Result<Vec<(Motion,Pose)>,Unsettled>,
}

impl<'a> Swept<'a> {
    /// The tool carried along `path` over `roll`: a path that encloses nothing read as `Unbounded`.
    pub fn new(tool: &'a Solid,path: &'a Trajectory,roll: [f64;2]) -> Swept<'a> { Swept {tool,path,roll,sampled:false,speeds:OnceLock::new()} }
    fn part(&self,path: &'a Trajectory,roll: [f64;2]) -> Self {
        Self {sampled:self.sampled,..Self::new(self.tool,path,roll)}
    }
    /// The same read at its sampled speed where its path encloses nothing (`sampled`).
    pub fn sampled(self) -> Swept<'a> { Swept {sampled:true,..self} }
}

impl Swept<'_> {
    fn fibre(&self,x: V,r: f64) -> Result<Option<bool>,Unsettled> {
        let (Some(planes),Some(s)) = (&self.tool.planes,self.path.screw()) else { return Ok(None) };
        // Charge each phase panel like a stretch of the inverse path.
        let mut work = 1;
        let side = super::envelope::fibre::read(planes,s,self.roll,x,r+8.*self.tool.sag,&mut work);
        if !crate::util::meter::charge(crate::util::meter::Stage::Membership,work,|| (x,"orbit intervals".into())) { return Err(Unsettled::Stopped) }
        Ok(side.map(|answer| matches!(answer,super::envelope::fibre::Reading::Covered(_))))
    }

    /// **Whether a turn carries a flat-faced tool over `x`, told in closed form**: carried back, `x`
    /// goes round a circle, and it is in the sweep where it starts inside the tool or its circle
    /// goes through a face. A flat-faced tool is its own mesh, so each triangle's crossing is a root
    /// of `A cos φ + B sin φ + C`. None where that is not told past rounding (the circle touching a
    /// face, or through an edge alone), and for any other tool or motion. Read a stretch at a time,
    /// a point a hair off a flat side the turn slides along itself takes a reading for every hair of
    /// the way round, and an ell turned square to its ends was not settled there.
    fn round(&self,x: V) -> Option<bool> {
        let (twist,at) = match self.path {
            Trajectory::Twist(s) => (s,None),
            Trajectory::Placed {twist,at} => (twist,Some(at.inverse())),
            _ => return None,
        };
        if !self.tool.flat || !twist.is_turn() { return None }
        let (a,b) = (self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1]));
        let q = self.path.pose(a).ok()?.inverse().point(x);
        let (o,w) = at.map_or((twist.origin,twist.axis),|m| (m.point(twist.origin),m.vector(twist.axis)));
        let w = crate::util::space::unit(w);
        let eps = 4.*self.tool.mesh_sag;
        let out = sub(q,o);
        let c = add(o,scale(w,dot(out,w)));
        let e1 = sub(q,c);
        let r = norm(e1);
        // (carried back, the point goes round against the turn)
        let e2 = scale(cross(w,e1),-twist.ratio.signum());
        let goes = twist.ratio.abs()*(b-a);
        if r <= eps || !goes.is_finite() { return None }
        let whole = goes >= std::f64::consts::TAU;
        let mut told = true;
        for t in &self.tool.tris {
            let p = t.map(|k| self.tool.pts[k as usize]);
            let n = cross(sub(p[1],p[0]),sub(p[2],p[0]));
            let l = norm(n);
            if !(l > 0.) { continue }
            let n = scale(n,1./l);
            let (ca,cb,cc) = (dot(n,e1),dot(n,e2),dot(n,sub(c,p[0])));
            let big = ca.dhypot(cb);
            if cc.abs() > big+eps { continue }
            // how far in the triangle a point of its plane is, below nought outside
            let depth = |y: V| (0..3).map(|k| {
                let e = sub(p[(k+1)%3],p[k]);
                dot(cross(n,e),sub(y,p[k]))/norm(e).max(1e-300)
            }).fold(f64::INFINITY,f64::min);
            if big <= eps { told = false; continue }
            let touches = cc.abs() >= big-eps;
            let (mid,half) = (cb.datan2(ca),(-cc/big).clamp(-1.,1.).dacos());
            for phi in [mid-half,mid+half] {
                let phi = phi.rem_euclid(std::f64::consts::TAU);
                let near_end = !whole && (phi*r <= eps || (std::f64::consts::TAU-phi)*r <= eps || (phi-goes).abs()*r <= eps);
                if !whole && phi > goes && !near_end { continue }
                let d = depth(add(c,add(scale(e1,phi.dcos()),scale(e2,phi.dsin()))));
                if d > eps && !touches && !near_end { return Some(true) }
                // (where it only touches, the root is known to the square root of rounding)
                let loose = if touches { (2.*eps*r).sqrt().max(eps) } else { eps };
                if d > -loose { told = false }
            }
        }
        if !told { return None }
        let (d,inside) = self.tool.signed_near(q);
        (d > eps).then_some(inside)
    }

    /// Whether `x` stands more than `pad` past everything the tool reaches over `roll` along
    /// `path` where that is told by boxes alone: under a slide (a constant twist or one placed
    /// first) the tool's box carried to the roll's two ends and their hull, the sweep lying within it
    /// — under a turn, the height along the axis and distance to the turn's origin
    /// are invariant. Compare both with the tool's box before it turns.
    fn clear_of(&self,path: &Trajectory,[lo,hi]: [f64;2],x: V,pad: f64) -> bool {
        let (Trajectory::Twist(s) | Trajectory::Placed {twist:s,..}) = path else { return false };
        let (b0,b1) = self.tool.bounds;
        if s.is_turn() {
            let pad = pad+self.tool.mesh_sag;
            let (o,w) = match path {
                Trajectory::Placed {at,..} => (at.inverse().point(s.origin),at.inverse().vector(s.axis)),
                _ => (s.origin,s.axis),
            };
            let h = dot(sub(x,s.origin),s.axis);
            let (mut low,mut high,mut near) = (0.,0.,0.);
            for k in 0..3 {
                let (a,b) = (b0[k]-o[k],b1[k]-o[k]);
                low += (a*w[k]).min(b*w[k]);
                high += (a*w[k]).max(b*w[k]);
                let d = a.max(-b).max(0.);
                near += d*d;
            }
            let far = norm(sub(x,s.origin))+pad;
            return h < low-pad || h > high+pad || far*far < near
        }
        if !s.is_slide() { return false }
        let pad = pad+self.tool.sag;
        let (Ok(p),Ok(q)) = (path.pose(lo),path.pose(hi)) else { return false };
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
        let prepare = || Speeds {path:p.clone(),roll:[a,b],rows:(0..=SAMPLED).map(|k| {
            let t = a+(b-a)*k as f64/SAMPLED as f64;
            let m = p.at(t).map_err(|e| Unsettled::Unread(e.msg))?;
            let inv = p.pose(t).map_err(|e| Unsettled::Unread(e.msg))?.inverse();
            Ok((m,inv))
        }).collect()};
        let cached = self.speeds.get_or_init(prepare);
        let fresh;
        let table = if std::sync::Arc::ptr_eq(&cached.path,p) && cached.roll == [a,b] { cached }
            else { fresh = prepare(); &fresh };
        let rows = table.rows.as_ref().map_err(Clone::clone)?;
        let mut most = 0f64;
        for (m,inv) in rows { most = most.max(norm(m.velocity(inv.point(x)))) }
        if most.is_finite() { Ok(most) } else { Err(Unsettled::Unbounded) }
    }

    fn rates(&self,x: V,domain: Interval) -> Result<(f64,Option<f64>),Unsettled> {
        match self.path.inverse_point_rates(x,domain) {
            Ok([v,a]) if a.is_finite() => Ok((v,Some(a))),
            _ => Ok((self.speed(x,domain)?,None)),
        }
    }

    /// **Whether `x` is in the swept solid**, or why that is not settled (`Unsettled`). A path of
    /// pieces (K1) is read piece by piece over the stretch of the roll each holds, the sweep of a
    /// path its pieces' sweeps united: a member of any is one, and it is settled out only where every
    /// piece settles it so.
    ///
    /// First try the orbit intervals of a convex polyhedron or the
    /// unwrapped inequalities of a helical band. Otherwise
    /// **read by the mesh first, and exactly only where that does not settle** (`near_exact`): the
    /// mesh's reading settles only where it stands clear of the boundary by its sag, where the exact
    /// one agrees with it, so the B-rep is read only where it can say more — every stretch near the
    /// tool read exactly cost the tapered thread's whole turn 1 850 core-seconds of membership, 8
    /// read by its mesh alone.
    pub fn member(&self,x: V) -> Result<bool,Unsettled> {
        if let Some(side) = self.closed_form(x)? { return Ok(side) }
        match self.member_read(x,false,MOST_READS) {
            Err(Unsettled::Near {..} | Unsettled::Unbounded) if self.tool.located.is_some() => self.member_read(x,true,MOST_READS),
            read => read,
        }
    }

    /// `member` where a form in closed form tells it.
    fn closed_form(&self,x: V) -> Result<Option<bool>,Unsettled> {
        if let Some(side) = self.fibre(x,0.)? { return Ok(Some(side)) }
        if let Some(side) = self.band_clearance(x,0.)? { return Ok(Some(side)) }
        Ok(self.round(x))
    }

    /// **`member` at a glance**: read by the mesh alone and in `reads` stretches at the most, none
    /// where that does not settle it. The stretch the point may be deepest in is read first, so a
    /// member is mostly found in a few, and what is left unsettled is mostly outside.
    pub(crate) fn glimpsed(&self,x: V,reads: usize) -> Option<bool> {
        if let Some(side) = self.closed_form(x).ok()? { return Some(side) }
        self.member_read(x,false,reads).ok()
    }

    /// `member`, the tool read by its mesh alone or, `exact`, exactly within its sag (`near_exact`),
    /// in `most` stretches at the most.
    fn member_read(&self,x: V,exact: bool,most: usize) -> Result<bool,Unsettled> {
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut unsettled = None;
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,0.) { continue }
                let part = self.part(&piece.path,[lo,hi]);
                let read = if most < MOST_READS { part.glimpsed(x,most).ok_or(Unsettled::Unbounded) } else { part.member(x) };
                match read {
                    Ok(true) => return Ok(true),
                    Ok(false) => {}
                    Err(e) => { unsettled.get_or_insert(e); }
                }
            }
            return unsettled.map_or(Ok(false),Err)
        }
        let [a,b] = self.roll;
        let domain = Interval::new(a.min(b),a.max(b)).map_err(|_| Unsettled::Unbounded)?;
        let (speed,accel) = self.rates(x,domain)?;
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
            if reads > most { return Err(near.map_or(Unsettled::Unbounded,|at| Unsettled::Near {at})) }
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
                    let sagitta = 0.5*acc*h*h;
                    reach = reach.min(norm(v)*h+sagitta);
                    // At a grazing contact the point can move far
                    // along a face but hardly at all into it. Its
                    // displacement from the tangent motion is bounded
                    // by the acceleration remainder in every direction.
                    if d-sag <= reach && d > sag+sagitta {
                        if let Some((faces,k)) = &self.tool.exact {
                            let q = back.map(|x| x*k);
                            if separates(faces,*k,q,v,h,sag+sagitta) { continue }
                        }
                    }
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
        if let Some(side) = self.fibre(x,r)? { return Ok(Some(side)) }
        // An unresolved ball stays near. This is a pruning query, so
        // no second search is needed when the band cannot separate it.
        if self.tool.band.is_some() && !matches!(self.path,Trajectory::Pieces(_)) {
            return self.band_clearance(x,r)
        }
        if let Trajectory::Pieces(pieces) = self.path {
            let [a,b] = [self.roll[0].min(self.roll[1]),self.roll[0].max(self.roll[1])];
            let mut out = Some(false);
            for piece in pieces.pieces() {
                let (lo,hi) = (piece.over[0].max(a),piece.over[1].min(b));
                if !(hi > lo) || self.clear_of(&piece.path,[lo,hi],x,r) { continue }
                match self.part(&piece.path,[lo,hi]).beyond(x,r)? {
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

    /// The deepest witness where the inverse trajectory enters the
    /// tool by more than `eps`. Clear stretches need only exclude that
    /// threshold. Once inside, refine to the same depth as `deepest`.
    pub fn buried(&self,x: V,eps: f64) -> Result<Option<Burial>,Unsettled> {
        let found = Depth::default().search(self,x,32,runs::Goal::Buried(eps),None)?;
        Ok(found.filter(|b| b.depth < -eps))
    }

    /// Least signed distance and its witness. The roll is subdivided by
    /// bounds. The former sample count is a capacity hint only. A point
    /// proved clear may return None.
    pub fn deepest(&self,x: V,samples: usize) -> Result<Option<Burial>,Unsettled> {
        Depth::default().search(self,x,samples,runs::Goal::Least,None)
    }
}

/// **What holds a point deepest inside the tool over the roll** (`Swept::buried`): the instant,
/// the tool's signed distance there (negative, in the trajectory's units) and where on the tool's
/// boundary that is read (`query::Nearest`, the feature and its point in the tool's own frame).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Burial { pub at: f64,pub depth: f64,pub nearest: crate::query::Nearest }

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
