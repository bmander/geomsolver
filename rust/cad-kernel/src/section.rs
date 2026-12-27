//! A solid made of revolutions about parallel lines, cut by a half-plane through one of them: the
//! section is a planar region (`brep::planar`) whose every step is a piece of one revolution's
//! meridian, plain where the revolution is about the half-plane's own line and carried in by a
//! `Chart` where it is about another. A spiral bevel gear's cutter is its crown bounded by its
//! neighbour, the inner crown turned about the gear's axis, which is parallel to the cutter's own:
//! its sections are exact this way, where a kernel cuts the solid with a plane at each station.
//! Each step is tagged with the face it bounds (its revolution and its meridian's edge), the same
//! at every station, and read exactly: its point and its surface's outward normal in space.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::V;
use super::planar::{boolean,Chart,Op,Region,Step};
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};
use std::collections::BTreeMap;

/// One revolution: a point of its line and its direction (`±` the section's), and its meridian
/// region in its own `(r, z)` (radius about its line, distance along it from that point), each
/// step tagged by its profile edge (`edge_tag`); the recipe node's name, and its edges' (#212).
#[derive(Clone,Debug)]
pub(crate) struct Leaf {
    pub(crate) o: V,pub(crate) a: V,pub(crate) region: Region,pub(crate) name: String,
    pub(crate) edges: Vec<Vec<String>> }

/// A profile edge's place, loop `l` and edge `k`, as a leaf's steps carry it and `tag` packs it.
pub(crate) fn edge_tag(l: usize,k: usize) -> u32 { ((l as u32) << 10) | k as u32 }

/// What each recipe node is: a revolution (by its index among the leaves), or a body.
#[derive(Clone,Debug)]
pub(crate) enum Term { Leaf(usize),Body { stock: i64,ops: Vec<(Op,i64)> } }

/// A solid of revolutions about lines parallel to its first's, ready to be cut by half-planes of
/// that line: read from its B-rep (`of_boundary`) here, or from a recipe of them
/// (`Sectioned::of`, the recipe's, which this layer does not read).
#[derive(Clone,Debug)]
pub struct Sectioned { pub origin: V,pub axis: V,pub(crate) leaves: Vec<Leaf>,pub(crate) nodes: Vec<(i64,Term)>,
    pub(crate) root: i64,pub(crate) tol: f64,
    /// Read from a B-rep (`of_boundary`): each step's face, by its solid's key and its own name,
    /// at the step's place (its tag's), and, where its faces are about more than one line or part
    /// of a turn, what each half-plane is sectioned from.
    pub(crate) faces: Vec<(String,String)>,pub(crate) cut: Option<Cut> }

/// A face of a B-rep cutter of revolutions as a half-plane sections it (`Sectioned::of_boundary`):
/// its meridian in the half-plane of its own `line` (a point of it and its direction), or, where it
/// has none, in the section's own `(s, z)` — a face about the section's line, or a plane's line
/// across it; whether it is a whole turn; and its face of the B-rep.
#[derive(Clone,Copy,Debug)]
struct Part { seg: super::planar::Seg,line: Option<(V,V)>,whole: bool,face: usize }

/// A B-rep cutter sectioned at each half-plane as it is asked: its faces' parts, and the B-rep
/// located, which tells the pieces of each that are its face.
#[derive(Clone)]
pub(crate) struct Cut { located: std::sync::Arc<crate::query::Located<'static>>,parts: Vec<Part> }

impl std::fmt::Debug for Cut {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { write!(f,"Cut {{ parts: {:?} }}",self.parts) }
}

impl Cut {
    /// The B-rep the cutter was read from, located.
    pub(crate) fn solid(&self) -> &crate::query::Located<'static> { &self.located }
}

/// Steps parted into loops, those whose ends meet within `close` together.
fn looped(steps: Vec<Step>,close: f64) -> Vec<Vec<Step>> {
    let near = |p: [f64;2],q: [f64;2]| (p[0]-q[0]).dhypot(p[1]-q[1]) <= close;
    let mut group: Vec<usize> = (0..steps.len()).collect();
    fn root(g: &[usize],mut i: usize) -> usize { while g[i] != i { i = g[i] } i }
    for i in 0..steps.len() { for j in i+1..steps.len() {
        let (a,c) = (&steps[i],&steps[j]);
        if [a.start(),a.end()].iter().any(|&p| near(p,c.start()) || near(p,c.end())) {
            let (x,y) = (root(&group,i),root(&group,j));
            group[x] = y;
        }
    } }
    let mut loops: BTreeMap<usize,Vec<Step>> = BTreeMap::new();
    for (i,st) in steps.into_iter().enumerate() { loops.entry(root(&group,i)).or_default().push(st) }
    loops.into_values().collect()
}

/// At how many places along an edge a face's span is read, and how far past what they say it is carried
/// where its end is no circle's, of itself (`Sectioned::of_boundary`).
const SPAN_READS: usize = 32;
const SPAN_PAST: f64 = 0.05;

/// Where a cutter's section is solid along its line: between the ends of its `steps` on the line that no
/// other step shares, paired up it.
fn on_axis(steps: &[Step],close: f64) -> Result<Vec<[f64;2]>,KernelError> {
    let ends: Vec<[f64;2]> = steps.iter().flat_map(|s| [s.start(),s.end()]).collect();
    let near = |p: [f64;2],q: [f64;2]| (p[0]-q[0]).dhypot(p[1]-q[1]) <= close;
    let mut alone: Vec<f64> = ends.iter().filter(|&&p| p[0].abs() <= close && ends.iter().filter(|&&q| near(p,q)).count() == 1)
        .map(|p| p[1]).collect();
    alone.sort_by(f64::total_cmp);
    if alone.len()%2 == 1 { return Err(KernelError::failed("its meridians do not close on its axis")) }
    Ok(alone.chunks(2).map(|w| [w[0],w[1]]).collect())
}

/// The fractions along a step at which it stands `r` from its own line.
fn standing(seg: &super::planar::Seg,r: f64) -> Vec<f64> {
    use super::planar::Seg;
    let at: Vec<f64> = match *seg {
        Seg::Line {a,b} => if a[0] == b[0] { Vec::new() } else { vec![(r-a[0])/(b[0]-a[0])] },
        Seg::Arc {c,r: radius,a0,sweep} => {
            let turn = std::f64::consts::TAU;
            let w = ((r-c[0])/radius).clamp(-1.,1.).dacos();
            // each angle at which it does, within a turn on from where the arc starts, the way it runs
            [w,-w].map(|w| ((w-a0)*sweep.signum()).rem_euclid(turn)/sweep.abs()).to_vec()
        }
        Seg::Conic {..} => Vec::new(),
    };
    at.into_iter().filter(|t| (0. ..=1.).contains(t)).collect()
}

/// The tag a revolution's meridian step bounds: its revolution, loop and place.
fn tag(leaf: usize,l: usize,k: usize) -> u32 { ((leaf as u32+1) << 16) | edge_tag(l,k) }

/// How far a meridian `region` reaches from a point `at` from its line's origin: its farthest
/// point in `(r, z)`, read at each step's ends and seven places between (an arc's farthest point
/// between two of them at most 8% farther), plus `at`.
pub(crate) fn reach(region: &Region,at: f64) -> f64 {
    let far = region.loops.iter().flatten()
        .flat_map(|st| (0..=8).map(move |i| st.point(i as f64/8.)))
        .map(|p| p[0].dhypot(p[1])).fold(0.,f64::max);
    far+at
}

/// `tag`'s inverse: the revolution (`None` for no leaf's), loop and place.
fn untag(tag: u32) -> (Option<usize>,usize,usize) {
    ((((tag >> 16) & 0x3ff) as usize).checked_sub(1),((tag >> 10) & 0x3f) as usize,(tag & 0x3ff) as usize)
}

/// A cutter's face's part met by a half-plane: the step it lies along there, which part, and where it
/// is split.
struct Met { step: Step,part: usize,splits: Vec<f64> }

impl Sectioned {
    /// **A cutter of revolutions read from its B-rep** (#721 F1d), not its recipe: every face of it
    /// a cylinder, cone, sphere, torus or revolution of a line or a circle about a line parallel to
    /// the first face's, or a plane square to them. Each face is read as its surface's meridian in
    /// the half-plane of its own line, over the span of it the face reaches, its ends on the circles
    /// its edges lie on, each named as its face. Where every face is a whole turn about one line,
    /// every half-plane's section is the same, the meridians joined end to end and closed along the
    /// line; else each half-plane is sectioned as it is asked (`Cut`): every face's meridian carried
    /// into it (a `Chart`), each plane's line across it, split where another meets it, and the
    /// pieces that lie on their faces of the B-rep kept, joined into loops — so a crown bounded by
    /// its neighbour (a spiral bevel's cutter) is sectioned by its faces as its recipe's Boolean is.
    /// Refused, saying why, for any other boundary: a face about a line not parallel to the first's,
    /// a plane along the lines, a face no closed form sections.
    pub fn of_boundary(b: &crate::topo::Brep) -> Result<Sectioned,KernelError> {
        use super::geom::{Curve,Surface};
        use super::planar::Seg;
        use crate::topo::{unwrap,EdgeCurve,FaceOrigin};
        let tol = super::geom::tolerance(b.size());
        let frame = b.faces().iter().find_map(|f| match &f.surface {
            Surface::Cylinder(fr,..) | Surface::Cone(fr,..) | Surface::Sphere(fr,..) | Surface::Torus(fr,..) | Surface::Revolution(fr,..) => Some(*fr),
            _ => None,
        }).ok_or_else(|| KernelError::failed("it has no face of revolution"))?;
        let (origin,axis) = (frame.o,unit(frame.z));
        let along = |p: V| dot(sub(p,origin),axis);
        let on_line = |p: V,o: V| norm(cross(sub(p,o),axis)) <= 1e2*tol;
        let reach = 2.*b.size()+norm(origin);
        // each face's piece: its meridian in its own line's half-plane `(r, z)` (`z` from the
        // line's point along its own direction), the line (none for a plane's line across the
        // half-plane, read in the section's own `(s, z)`), whether it is a whole turn, and its name
        let mut parts: Vec<Part> = Vec::new();
        let mut names: Vec<FaceOrigin> = Vec::new();
        for (fi,f) in b.faces().iter().enumerate() {
            let named = f.name.joined();
            // the face's parameters over its loops, each loop unwrapped along itself
            let mut span = [[f64::INFINITY,f64::NEG_INFINITY];2];
            for l in &f.loops {
                let mut last: Option<[f64;2]> = None;
                for c in l {
                    let e = &b.edges()[c.edge.index()];
                    for k in 0..=SPAN_READS {
                        let s = k as f64/SPAN_READS as f64;
                        let t = if c.reversed { e.t[1]-(e.t[1]-e.t[0])*s } else { e.t[0]+(e.t[1]-e.t[0])*s };
                        let mut uv = c.pcurve.at(t,e,&f.surface,b.vertices());
                        if let Some(near) = last { uv = unwrap(uv,near,f.surface.periods()) }
                        for i in 0..2 { span[i] = [span[i][0].min(uv[i]),span[i][1].max(uv[i])] }
                        last = Some(uv);
                    }
                }
            }
            let [[u0,u1],[v0,v1]] = span;
            let part = match &f.surface {
                Surface::Plane(fr) => {
                    if norm(cross(fr.z,axis)) > 1e-9 { return Err(KernelError::failed(format!("its face `{named}` is a plane not square to its axis"))) }
                    let z = along(fr.o);
                    // a disc or a ring about the first line: its radii; else its line across every
                    // half-plane, the B-rep telling where it is the face
                    let mut radii: Vec<f64> = Vec::new();
                    let circles = f.loops.iter().flatten().all(|c| match &b.edges()[c.edge.index()].curve {
                        EdgeCurve::Curve(Curve::Circle(cf,r)) if norm(cross(cf.z,axis)) <= 1e-9 && on_line(cf.o,origin) => { radii.push(*r); true }
                        _ => false,
                    });
                    if circles {
                        let inner = if f.loops.len() == 1 { 0. } else { radii.iter().copied().fold(f64::INFINITY,f64::min) };
                        let outer = radii.iter().copied().fold(0.,f64::max);
                        Part {seg:Seg::Line {a:[inner,z],b:[outer,z]},line:Some((origin,axis)),whole:true,face:fi}
                    } else {
                        Part {seg:Seg::Line {a:[0.,z],b:[reach,z]},line:None,whole:false,face:fi}
                    }
                }
                Surface::Cylinder(fr,..) | Surface::Cone(fr,..) | Surface::Sphere(fr,..) | Surface::Torus(fr,..) | Surface::Revolution(fr,..) => {
                    if norm(cross(fr.z,axis)) > 1e-9 { return Err(KernelError::failed(format!("its face `{named}` turns about a line not parallel to its first face's"))) }
                    let whole = u1-u0 >= std::f64::consts::TAU*(1.-1e-9);
                    let line = (fr.o,unit(fr.z));
                    // its meridian from `v0` to `v1`
                    let meridian = |v0: f64,v1: f64| -> Result<Seg,KernelError> {
                        Ok(match &f.surface {
                            Surface::Cylinder(_,r) => Seg::Line {a:[*r,v0],b:[*r,v1]},
                            Surface::Cone(_,r,alpha) => {
                                let (sn,cs) = alpha.dsin_cos();
                                Seg::Line {a:[r+v0*sn,v0*cs],b:[r+v1*sn,v1*cs]}
                            }
                            // `(r cos v, r sin v)` about the centre
                            Surface::Sphere(_,r) => Seg::Arc {c:[0.,0.],r:*r,a0:v0,sweep:v1-v0},
                            Surface::Torus(_,big,r) => Seg::Arc {c:[*big,0.],r:*r,a0:v0,sweep:v1-v0},
                            Surface::Revolution(_,c) => {
                                let at = |v: f64| { let l = fr.local(c.point(v)); [l[0],l[2]] };
                                match **c {
                                    Curve::Line {..} => Seg::Line {a:at(v0),b:at(v1)},
                                    Curve::Circle(cf,r) => {
                                        let l = fr.local(cf.o);
                                        let centre = [l[0],l[2]];
                                        let (p,q) = (at(v0),at(v0+1e-3*(v1-v0)));
                                        let (dp,dq) = ([p[0]-centre[0],p[1]-centre[1]],[q[0]-centre[0],q[1]-centre[1]]);
                                        let sense = (dp[0]*dq[1]-dp[1]*dq[0]).signum();
                                        Seg::Arc {c:centre,r,a0:dp[1].datan2(dp[0]),sweep:sense*(v1-v0)}
                                    }
                                    _ => return Err(KernelError::failed(format!("its face `{named}` turns {} {}, not a line or a circle",
                                        if c.kind().starts_with(['a','e','i','o','u']) { "an" } else { "a" },c.kind()))),
                                }
                            }
                            _ => unreachable!("a face of revolution"),
                        })
                    };
                    let seg = meridian(v0,v1)?;
                    // its ends on the circles about its line its edges lie on, exactly: the span
                    // read off its loops' parameter curves is only as near as they are
                    let rims: Vec<[f64;2]> = f.loops.iter().flatten().filter_map(|c| match &b.edges()[c.edge.index()].curve {
                        EdgeCurve::Curve(Curve::Circle(cf,r)) if norm(cross(cf.z,line.1)) <= 1e-9 && on_line(cf.o,line.0) =>
                            Some([*r,dot(sub(cf.o,line.0),line.1)]),
                        _ => None,
                    }).collect();
                    let snap = |p: [f64;2]| rims.iter().copied().filter(|q| (p[0]-q[0]).dhypot(p[1]-q[1]) <= 1e-4*(1.+b.size()))
                        .min_by(|x,y| (p[0]-x[0]).dhypot(p[1]-x[1]).total_cmp(&(p[0]-y[0]).dhypot(p[1]-y[1]))).unwrap_or(p);
                    // an end no such circle bounds is a point of a crooked edge, whose own farthest lies
                    // between two of the points read: carried past it, for the face beside it to part
                    let st = Step::from(seg);
                    let crooked = [st.start(),st.end()].map(|p| snap(p) == p && !rims.contains(&p));
                    let mut past = SPAN_PAST*(v1-v0);
                    if matches!(seg,Seg::Arc {..}) { past = past.min(0.5*(std::f64::consts::TAU-(v1-v0)).max(0.)) }
                    let seg = if !crooked[0] && !crooked[1] { seg } else { loop {
                        let on = |k: usize| if crooked[k] { past } else { 0. };
                        let longer = meridian(v0-on(0),v1+on(1))?;
                        let st = Step::from(longer);
                        // (never over the line)
                        if st.start()[0] >= 0. && st.end()[0] >= 0. { break longer }
                        if past < SPAN_PAST*1e-3*(v1-v0) { break seg }
                        past *= 0.5;
                    } };
                    let seg = match seg {
                        Seg::Line {a,b} => Seg::Line {a:snap(a),b:snap(b)},
                        Seg::Arc {c,r,sweep,..} => {
                            let st = super::planar::Step::from(seg);
                            let (p,q) = (snap(st.start()),snap(st.end()));
                            let (w0,w1) = ((p[1]-c[1]).datan2(p[0]-c[0]),(q[1]-c[1]).datan2(q[0]-c[0]));
                            // the turn from end to end the way and about as far as it ran
                            let turn = w1-w0+std::f64::consts::TAU*((sweep-(w1-w0))/std::f64::consts::TAU).round();
                            Seg::Arc {c,r,a0:w0,sweep:turn}
                        }
                        other => other,
                    };
                    Part {seg,line:Some(line),whole,face:fi}
                }
                other => return Err(KernelError::failed(format!("its face `{named}` is a {}, which no closed form sections",other.kind()))),
            };
            parts.push(part);
            names.push(f.name.clone());
        }
        if parts.len() >= 1 << 10 { return Err(KernelError::failed("its faces are too many to tag")) }
        let faces: Vec<(String,String)> = names.iter().map(|name| { let (key,face) = name.parts(); (key.to_string(),face.to_string()) }).collect();
        let coaxial = parts.iter().all(|p| p.whole && p.line.is_some_and(|(o,_)| on_line(o,origin)));
        if !coaxial {
            // a face about the first line read in its own `(s, z)`, carried by no chart
            let parts = parts.into_iter().map(|p| match p.line {
                Some((o,a)) if on_line(o,origin) => {
                    let (s,z0) = (dot(a,axis).signum(),along(o));
                    let lift = |q: [f64;2]| [q[0],z0+s*q[1]];
                    let seg = match p.seg {
                        Seg::Line {a,b} => Seg::Line {a:lift(a),b:lift(b)},
                        Seg::Arc {c,r,a0,sweep} => Seg::Arc {c:lift(c),r,a0:s*a0,sweep:s*sweep},
                        other => other,
                    };
                    Part {seg,line:None,..p}
                }
                _ => p,
            }).collect();
            let cut = Cut {located:std::sync::Arc::new(crate::query::Located::owned(b.clone(),tol)),parts};
            return Ok(Sectioned {origin,axis,leaves:Vec::new(),nodes:Vec::new(),root:0,tol,faces,cut:Some(cut)})
        }
        // one turn about one line: every meridian read about it, the same in every half-plane
        let mut pieces: Vec<Seg> = parts.iter().map(|p| {
            let (o,a) = p.line.expect("about the line");
            let (s,z0) = (dot(a,axis).signum(),along(o));
            let lift = |q: [f64;2]| [q[0],z0+s*q[1]];
            match p.seg {
                Seg::Line {a,b} => Seg::Line {a:lift(a),b:lift(b)},
                Seg::Arc {c,r,a0,sweep} => Seg::Arc {c:lift(c),r,a0:s*a0,sweep:s*sweep},
                other => other,
            }
        }).collect();
        // the line closing the meridians where they end on it: each end on it no other piece
        // shares, paired up the line
        let close = 1e2*tol;
        let mut faces = faces;
        for w in on_axis(&pieces.iter().map(|s| Step::from(*s)).collect::<Vec<_>>(),close)? {
            pieces.push(Seg::Line {a:[0.,w[0]],b:[0.,w[1]]});
            faces.push(Default::default())
        }
        let steps: Vec<Step> = pieces.iter().enumerate().map(|(k,s)| Step {seg:*s,chart:None,tag:edge_tag(0,k)}).collect();
        let mut region = Region::new(looped(steps,close));
        for l in &mut region.loops { if let Some(k) = (0..l.len()).min_by_key(|&k| l[k].tag) { l.rotate_left(k) } }
        Ok(Sectioned {origin,axis,leaves:vec![Leaf {o:origin,a:axis,region,name:String::new(),edges:Vec::new()}],nodes:vec![(0,Term::Leaf(0))],
            root:0,tol,faces,cut:None})
    }

    /// The section by the half-plane of the line towards `side` (unit, square to the line), in its
    /// `(s, z)`: along `side` from the line, and along the line from `origin`.
    pub fn section(&self,side: V) -> Result<Region,KernelError> {
        if let Some(cut) = &self.cut { return self.cut_section(cut,side) }
        let mut regions: BTreeMap<i64,Region> = BTreeMap::new();
        for (id,node) in &self.nodes {
            let region = match node {
                Term::Leaf(i) => {
                    let leaf = &self.leaves[*i];
                    let d = sub(self.origin,leaf.o);
                    let along = dot(d,self.axis);
                    let perp = sub(d,scale(self.axis,along));
                    let sign = dot(leaf.a,self.axis).signum();
                    // each step its revolution's and its profile edge's (`edge_tag`)
                    let t = |l: usize,k: usize| tag(*i,0,0) | leaf.region.loops[l][k].tag;
                    if norm(perp) <= self.tol && sign > 0. && along.abs() <= self.tol { leaf.region.tagged(&t) }
                    else { leaf.region.charted(Chart {beta:dot(side,perp),delta2:dot(perp,perp),shift:along,sign,near:false},&t) }
                }
                Term::Body {stock,ops} => {
                    let mut region = regions.get(stock).ok_or_else(|| KernelError::failed("recipe: a stock before its body"))?.clone();
                    for (op,x) in ops {
                        region = boolean(&region,regions.get(x).ok_or_else(|| KernelError::failed("recipe: an operand before its body"))?,*op,self.tol)?;
                    }
                    region
                }
            };
            regions.insert(*id,region);
        }
        regions.remove(&self.root).ok_or_else(|| KernelError::failed("recipe: no root"))
    }

    /// The half-plane toward `side` sectioned from a B-rep cutter's faces (`Cut`): each face's
    /// meridian carried into it, or its line across it, split where another's meets it; the
    /// pieces whose middles lie on their B-rep faces kept, and joined into loops, closed along the
    /// line where the cutter is solid at it. A face about a line the half-plane passes is met on
    /// both sides of it, going in and coming out (`Chart::near`); a wall it only grazes, no deeper
    /// than the tolerance, on neither: what it takes from the faces beside it is not told there. Refused
    /// where a loop is left open: a meridian there is met where none of these reads it.
    fn cut_section(&self,cut: &Cut,side: V) -> Result<Region,KernelError> {
        let close = 1e2*self.tol;
        let mut met = self.part_steps(cut,side);
        for i in 0..met.len() { for j in i+1..met.len() {
            // (a face's two meetings part where the chart's sides do, split at already)
            if met[i].part == met[j].part { continue }
            let (a,c) = super::planar::meets_steps(&met[i].step,&met[j].step,self.tol);
            met[i].splits.extend(a);
            met[j].splits.extend(c);
        } }
        let mut kept: Vec<Step> = met.into_iter().flat_map(|m| self.on_face(cut,m,side)).collect();
        // each loop begun at its first face about the section's own line, by the faces' order
        // (else its first face): where a recipe's Boolean began it, so a sheet's rows are laid as
        // they were
        for [a,b] in on_axis(&kept,close)? {
            kept.push(Step {seg:super::planar::Seg::Line {a:[0.,a],b:[0.,b]},chart:None,tag:edge_tag(0,cut.parts.len())});
        }
        let mut region = Region::new(looped(kept,close));
        // (where two faces meet tangent, how far along them they part is told only to the root of the
        // tolerance: a gap that runs along both, no longer than that, leaves no boundary out)
        let far = region.loops.iter().flatten().map(|s| s.start()).map(|p| p[0].dhypot(p[1])).fold(0.,f64::max);
        for l in &region.loops { for (i,s) in l.iter().enumerate() {
            let next = &l[(i+1)%l.len()];
            let (p,q) = (s.end(),next.start());
            let gap = [q[0]-p[0],q[1]-p[1]];
            let long = gap[0].dhypot(gap[1]);
            let along = |d: [f64;2]| (gap[0]*d[1]-gap[1]*d[0]).abs() <= close*d[0].dhypot(d[1]);
            if long > 2.*close && !(long <= (2.*far*self.tol).sqrt() && along(s.tangent(1.)) && along(next.tangent(0.))) {
                return Err(KernelError::failed(format!("a half-plane of its section is left open, from [{:.4}, {:.4}] to [{:.4}, {:.4}]",
                    p[0],p[1],q[0],q[1])))
            }
        } }
        for l in &mut region.loops {
            let first = (0..l.len()).min_by_key(|&k| (l[k].chart.is_some(),l[k].tag));
            if let Some(k) = first { l.rotate_left(k) }
        }
        Ok(region)
    }

    /// The steps a B-rep cutter's faces' parts lie along in the half-plane toward `side`, each split
    /// where its chart's sides part: a part about a line the half-plane passes one for each side it is
    /// met on, one it only grazes none.
    fn part_steps(&self,cut: &Cut,side: V) -> Vec<Met> {
        let mut out = Vec::new();
        for (part,p) in cut.parts.iter().enumerate() {
            let chart = p.line.map(|l| self.chart(l,side));
            let mut met = vec![chart];
            let mut splits = vec![0.,1.];
            if let Some(c) = chart {
                let [least,own] = c.bounds();
                if c.beta < 0. {
                    met.push(Some(Chart {near:true,..c}));
                    if let super::planar::Seg::Line {a,b} = p.seg {
                        let r = 0.5*(a[0]+b[0]);
                        if (a[0]-b[0]).abs() <= self.tol && r-least <= 2.*self.tol { continue }
                    }
                }
                splits.extend([least,own].iter().flat_map(|&r| standing(&p.seg,r)));
            }
            out.extend(met.into_iter().map(|chart| Met {step:Step {seg:p.seg,chart,tag:edge_tag(0,part)},part,splits:splits.clone()}));
        }
        out
    }

    /// The pieces of a part's step, split at its `splits`, that lie on its face and are longer than the
    /// tolerance.
    fn on_face(&self,cut: &Cut,met: Met,side: V) -> Vec<Step> {
        let Met {step,part,splits:mut ts} = met;
        let lift = |p: [f64;2]| add(self.origin,add(scale(side,p[0]),scale(self.axis,p[1])));
        let mut kept: Vec<Step> = Vec::new();
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x,y| (*x-*y).abs() <= 1e-12);
        // the stretches between meetings that lie on the face, each run of them one piece: a
        // meeting where another face's curve only crosses this one's beyond its face splits
        // nothing, as a Boolean's touch does not
        let mut run: Option<[f64;2]> = None;
        for w in ts.windows(2) {
            let (t0,t1) = (w[0],w[1]);
            let on = t1-t0 > 1e-9 && {
                let mid = step.point(0.5*(t0+t1));
                let reached = step.chart.is_none_or(|c| step.seg.point(0.5*(t0+t1))[0] >= c.bounds()[0]);
                reached && mid[0] >= -self.tol && cut.located.face_place(cut.parts[part].face,lift(mid)) != crate::query::Place::Out
            };
            match (on,run) {
                (true,Some([a,_])) => run = Some([a,t1]),
                (true,None) => run = Some([t0,t1]),
                (false,_) if t1-t0 <= 1e-9 => {}
                (false,Some([a,b])) => { kept.push(step.part(a,b)); run = None }
                (false,None) => {}
            }
        }
        if let Some([a,b]) = run { kept.push(step.part(a,b)) }
        // (and a wall that leans, where it is grazed)
        if let Some(c) = step.chart.filter(|c| c.beta < 0.) {
            let shallow = |p: &Step| [0.,0.5,1.].iter().all(|&t| p.seg.point(t)[0] <= c.bounds()[0]+self.tol);
            while kept.last().is_some_and(shallow) { kept.pop(); }
        }
        kept.retain(|p| p.length() > self.tol);
        kept
    }

    /// The one piece the face of `tag` has in the half-plane toward `side`, walked as its pieces at
    /// the stations either side (`beside`) are: what `section` has there, the rest of the section
    /// unread. None where the cutter is not read from its B-rep's faces, the face has not one piece
    /// there, or the two beside are walked opposite ways or met on other sides of the face's line.
    pub(crate) fn alone(&self,side: V,tag: u32,beside: [&Step;2]) -> Option<Step> {
        let cut = self.cut.as_ref()?;
        let i = tag as usize;
        let whole = cut.parts.get(i)?.seg;
        let near = |s: &Step| s.chart.is_some_and(|c| c.near);
        let [back,b] = beside.map(|s| whole.param(s.seg.point(0.)) > whole.param(s.seg.point(1.)));
        if back != b || near(beside[0]) != near(beside[1]) || beside.iter().any(|s| s.tag != tag) { return None }
        let (own,others): (Vec<Met>,Vec<Met>) = self.part_steps(cut,side).into_iter().partition(|m| m.part == i);
        let pieces: Vec<Step> = own.into_iter().flat_map(|mut m| {
            for o in &others {
                m.splits.extend(if m.part < o.part { super::planar::meets_steps(&m.step,&o.step,self.tol).0 }
                    else { super::planar::meets_steps(&o.step,&m.step,self.tol).1 });
            }
            self.on_face(cut,m,side)
        }).collect();
        let &[step] = pieces.as_slice() else { return None };
        if near(&step) != near(beside[0]) { return None }
        Some(if back { step.reversed() } else { step })
    }

    /// The chart carrying the half-plane toward `side` of `line`'s `(r, z)` into this one's.
    fn chart(&self,(o,a): (V,V),side: V) -> Chart {
        let d = sub(self.origin,o);
        let along = dot(d,self.axis);
        let perp = sub(d,scale(self.axis,along));
        Chart {beta:dot(side,perp),delta2:dot(perp,perp),shift:along,sign:dot(a,self.axis).signum(),near:false}
    }

    /// The face a section step's tag bounds (`tag`, its meeting bits aside): the recipe node of its
    /// revolution, by name, and its profile edge's name — empty where the profile names none.
    pub(crate) fn face_of(&self,tag: u32) -> Option<(String,String)> {
        let (leaf,l,k) = untag(tag);
        // read from a B-rep, each step's face its own (`of_boundary`): none for the axis
        if !self.faces.is_empty() { return self.faces.get(k).filter(|f| !f.0.is_empty() || !f.1.is_empty()).cloned() }
        let leaf = self.leaves.get(leaf?)?;
        Some((leaf.name.clone(),leaf.edges.get(l).and_then(|e| e.get(k)).cloned().unwrap_or_default()))
    }

    /// A section step's point at `t` in space, and its revolution's outward normal there.
    pub fn at(&self,side: V,step: &Step,t: f64) -> (V,V) {
        let p = step.point(t);
        let x = add(self.origin,add(scale(side,p[0]),scale(self.axis,p[1])));
        let [nr,nz] = step.own_normal(t);
        // the step's own line: its leaf's, or its face's read from a B-rep (a plane's none: its
        // normal is along the section's own)
        let (o,a) = match &self.cut {
            Some(cut) => cut.parts.get((step.tag & 0x3ff) as usize).and_then(|p| p.line).unwrap_or((self.origin,self.axis)),
            None => { let leaf = &self.leaves[((step.tag >> 16) as usize).saturating_sub(1).min(self.leaves.len()-1)]; (leaf.o,leaf.a) }
        };
        // the radial direction about the step's own line, and that line's direction
        let d = sub(x,o);
        let radial = sub(d,scale(self.axis,dot(d,self.axis)));
        let radial = if norm(radial) > 0. { unit(radial) } else { side };
        let a = if dot(a,self.axis) < 0. { scale(self.axis,-1.) } else { self.axis };
        (x,add(scale(radial,nr),scale(a,nz)))
    }
}
