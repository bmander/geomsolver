//! The primitives, built with their topology whole: a profile swept along its normal (a prism,
//! drafted or not), turned about a line in its plane (a revolution), or a ball's disc screwed along
//! a helix (a canal), from the loops of lines, arcs, circles and B-splines the CAD recipe carries
//! (`solid::cad::recipe`); the sphere, the cone and the torus by their numbers (`sphere`,
//! `cone`, `torus`), each its meridian turned; the convex hull of points (`hull`), a face for
//! each of its facets; and the convex hull of two circles (`hull_of_circles`), the developable
//! ruled between them.
use crate::plane_parallel::PlaneParallel;
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{tolerance,BSpline,Carry,Curve,Frame,Rigid,Surface,Uv,V};
use super::blend::Blend;
use family::Link;
use std::sync::Arc;
use super::topo::{reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Editor,Face,FaceId,Pcurve,VertexId};
use written::Writer;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
mod circles;
mod hull;
pub mod family;
pub mod written;
pub use circles::hull_of_circles;
pub use hull::hull;

const TAU: f64 = std::f64::consts::TAU;

/// One edge of a profile: a line, an arc (a whole circle where `span` is none) turning
/// counter-clockwise about its frame's `z` (the profile's normal or against it: a builder reads
/// it facing the normal, `Seg::facing`), or a B-spline whose
/// ends are its first and last poles.
#[derive(Clone,Debug)]
pub enum ProfileEdge { Line { a: V,b: V },Arc { frame: Frame,r: f64,span: Option<[f64;2]> },Spline(Arc<BSpline>),
    /// A curve read exactly in a frame over its own span, in the profile's plane (`turned::Exact`,
    /// `Curve::exact_span`): a turned contact's meridian (#780 C3), revolved only, or a slid torus's
    /// apparent contour (#805), swept along the profile's normal only — each refused by the other;
    /// or an ellipse (`Curve::Ellipse`), its whole turn, a loop of its own, swept or carried only.
    Exact(Curve) }

/// A planar region: an outer loop and its holes, each a closed walk of edges (listed in any
/// order and direction).
#[derive(Clone,Debug)]
pub struct Profile { pub origin: V,pub normal: V,pub loops: Vec<Vec<ProfileEdge>>,
    /// Each loop's edges' names, as the document spells them (`block.side_l`'s `side_l`): the face
    /// a sweep makes of an edge is named by it, as the faceted kernel names it. Empty where unnamed.
    pub names: Vec<Vec<String>> }

impl Profile {
    /// The same section carried by `m`.
    pub fn moved(&self,m: &Rigid) -> Profile {
        let loops = self.loops.iter().map(|l| l.iter().map(|e| match e {
            ProfileEdge::Line {a,b} => ProfileEdge::Line {a:m.point(*a),b:m.point(*b)},
            ProfileEdge::Arc {frame,r,span} => ProfileEdge::Arc {frame:frame.moved(m),r:*r,span:*span},
            ProfileEdge::Spline(b) => {
                let mut b = (**b).clone();
                b.poles = b.poles.iter().map(|p| m.point(*p)).collect();
                b.forget();
                ProfileEdge::Spline(Arc::new(b))
            }
            ProfileEdge::Exact(curve) => ProfileEdge::Exact(curve.moved(m)),
        }).collect()).collect();
        Profile {origin:m.point(self.origin),normal:m.vector(self.normal),loops,names:self.names.clone()}
    }
    /// The name of loop `l`'s edge `k`, or nothing.
    pub(crate) fn name(&self,l: usize,k: usize) -> String { self.names.get(l).and_then(|n| n.get(k)).cloned().unwrap_or_default() }
    /// A recipe's profile as this kernel reads it (millimetres): each arc's angles as the span it
    /// turns through counter-clockwise, its normal made unit.
    #[doc(hidden)]
    pub fn of(s: &written::Section) -> Result<Profile,KernelError> {
        use written::Stroke;
        let mut loops = Vec::new();
        let mut names = Vec::new();
        for l in &s.loops {
            let mut edges = Vec::new();
            names.push(l.iter().map(|e| e.name.clone()).collect());
            for e in l {
                edges.push(match &e.shape {
                    &Stroke::Line {start,end} => ProfileEdge::Line {a:start,b:end},
                    &Stroke::Circle {center,normal,x_dir,radius,angles} => {
                        let frame = Frame::new(center,normal,x_dir);
                        let span = angles.map(|[a0,a1]| {
                            let sweep = (a1-a0).rem_euclid(TAU);
                            [a0,a0+if sweep == 0. { TAU } else { sweep }]
                        });
                        ProfileEdge::Arc {frame,r:radius,span}
                    }
                    Stroke::BSpline {degree,knots,poles,weights} => {
                        let (degree,knots,poles) = (*degree,knots.clone(),poles.clone());
                        let b = match weights {
                            Some(w) => BSpline::rational(degree,knots,poles,w.clone()),
                            None => BSpline::new(degree,knots,poles),
                        };
                        ProfileEdge::Spline(Arc::new(b.map_err(|m| m.saying(|m| format!("profile: {m}")))?))
                    }
                    Stroke::Trochoid {origin,x_dir,y_dir,terms,span} => {
                        let (x,y) = (unit(*x_dir),unit(*y_dir));
                        let frame = Frame {o:*origin,x,y,z:unit(cross(x,y))};
                        let terms = terms.iter().map(|&[ar,ai,br,bi,w]| crate::trochoid::Term {a:[ar,ai],b:[br,bi],w}).collect();
                        ProfileEdge::Exact(crate::trochoid::Trochoid::of(frame,terms,*span,[0.;2]).curve())
                    }
                });
            }
            loops.push(edges);
        }
        Ok(Profile {origin:s.origin,normal:unit(s.normal),loops,names})
    }

    /// As a recipe writes it (`of`'s inverse; its lengths model units, written by `w`): lines,
    /// arcs, B-splines (their weights where rational) and trochoids, each named where it is; any
    /// other exact curve has no recipe's form.
    #[doc(hidden)]
    pub fn section(&self,w: &Writer) -> Result<written::Section,KernelError> {
        use written::{Edge,Section,Stroke};
        let scale = w.scale;
        let at = |p: V| w.moved(p.map(|x| x*scale));
        let mut loops = Vec::new();
        for (l,edges) in self.loops.iter().enumerate() {
            let mut out = Vec::new();
            for (k,e) in edges.iter().enumerate() {
                let shape = match *e {
                    ProfileEdge::Line {a,b} => Stroke::Line {start:at(a),end:at(b)},
                    ProfileEdge::Arc {frame,r,span} => Stroke::Circle {center:at(frame.o),normal:frame.z,x_dir:frame.x,
                        radius:r*scale,angles:span},
                    ProfileEdge::Spline(ref b) => Stroke::BSpline {degree:b.degree,knots:b.knots.clone(),
                        poles:b.poles.iter().map(|&p| at(p)).collect(),weights:b.weights.clone()},
                    ProfileEdge::Exact(Curve::Defined(ref d)) if let Some(t) = d.of::<crate::trochoid::Trochoid>() && t.planar() => {
                        let f = &t.frame;
                        // (each term's `a` and `b` lengths, scaled as points are; its rate not)
                        let terms = t.terms.iter().map(|q| [q.a[0]*scale,q.a[1]*scale,q.b[0]*scale,q.b[1]*scale,q.w]).collect();
                        Stroke::Trochoid {origin:at(f.o),x_dir:f.x,y_dir:f.y,terms,span:t.span}
                    }
                    ProfileEdge::Exact(ref curve) => return Err(KernelError::failed(format!("a {} curve has no recipe's form",curve.kind()))),
                };
                out.push(Edge {name:self.name(l,k),shape});
            }
            loops.push(out);
        }
        Ok(Section {origin:w.plane_origin(self.origin.map(|x| x*scale),self.normal),normal:self.normal,loops})
    }

    /// **The profile with each spline that is a circle's arc as that arc** (#718,
    /// `BSpline::circular_arc`), whatever sweeps it: a rational quadratic or cubic whose weights make
    /// it round is a cylinder's, a cone's, a torus's or a ball's section, and as a spline its sheet's
    /// every meeting was traced and fitted. The same points under the same names, the arc by its
    /// angle; a loop of one such spline closing is the whole circle.
    pub(crate) fn recognised(&self) -> std::borrow::Cow<'_,Profile> {
        let n = unit(self.normal);
        let mut out = std::borrow::Cow::Borrowed(self);
        for (l,edges) in self.loops.iter().enumerate() { for (k,e) in edges.iter().enumerate() {
            let ProfileEdge::Spline(b) = e else { continue };
            let Some((frame,r,angle)) = b.circular_arc(n) else { continue };
            out.to_mut().loops[l][k] = ProfileEdge::Arc {frame,r,span:(angle < TAU || edges.len() > 1).then_some([0.,angle])};
        } }
        out
    }

    /// A length the profile's tolerances are taken against.
    fn size(&self) -> f64 {
        let mut s: f64 = 0.;
        for l in &self.loops { for e in l { match *e {
            ProfileEdge::Line {a,b} => s = s.max(norm(sub(a,self.origin))).max(norm(sub(b,self.origin))),
            ProfileEdge::Arc {frame,r,..} => s = s.max(norm(sub(frame.o,self.origin))+r),
            ProfileEdge::Spline(ref b) => for &q in &b.poles { s = s.max(norm(sub(q,self.origin))) },
            ProfileEdge::Exact(ref curve) => for q in exact_points(curve) { s = s.max(norm(sub(q,self.origin))) },
        } } }
        s.max(1e-300)
    }
}

/// An exact profile edge's span (`Curve::exact_span`, an ellipse's whole turn; a profile holds no
/// other curve as one).
fn exact_span(c: &Curve) -> [f64;2] {
    match c { Curve::Ellipse(..) => [0.,TAU],_ => c.exact_span().expect("a curve read exactly in a frame") }
}

/// Seventeen points evenly along an exact profile edge's span.
fn exact_points(c: &Curve) -> Vec<V> {
    let [a,b] = exact_span(c);
    (0..=16).map(|k| c.point(a+(b-a)*k as f64/16.)).collect()
}

/// One step of a walk: a curve from `t[0]` to `t[1]` (either way round), and which of its loop's
/// edges (in written order) it is.
#[derive(Clone,Debug)]
pub struct Seg { pub curve: Curve,pub t: [f64;2],pub source: usize }

impl Seg {
    pub(crate) fn start(&self) -> V { self.curve.point(self.t[0]) }
    pub(crate) fn end(&self) -> V { self.curve.point(self.t[1]) }
    pub(crate) fn forward(&self) -> bool { self.t[1] > self.t[0] }
    /// The step's direction along the walk at its parameter `t`, unit.
    fn along(&self,t: f64) -> V { unit(scale(self.curve.tangent(t),if self.forward() { 1. } else { -1. })) }
    /// Its side into its material at `t`, in a walk about `n` with its material on its left.
    fn inward(&self,t: f64,n: V) -> V { cross(n,self.along(t)) }
    fn reversed(&self) -> Seg { Seg {curve:self.curve.clone(),t:[self.t[1],self.t[0]],source:self.source} }
    /// The edge's parameters, increasing.
    pub(crate) fn span(&self) -> [f64;2] { if self.forward() { self.t } else { [self.t[1],self.t[0]] } }
    /// The step with its circle's frame facing `n` (its `y` and `z` turned over and its angles
    /// negated where `z` faces away), the same points the same way: what a side carried along `n`
    /// reads its cylinder's parameters and its side off (an arc a caller drew facing the other way,
    /// a section's arc mirrored across an axis, stood its corner cylinder 80 off its edges).
    pub(crate) fn facing(self,n: V) -> Seg {
        match self.curve {
            Curve::Circle(f,r) if dot(f.z,n) < 0. => Seg {curve:Curve::Circle(Frame {o:f.o,x:f.x,y:scale(f.y,-1.),z:scale(f.z,-1.)},r),
                t:[-self.t[0],-self.t[1]],source:self.source},
            _ => self,
        }
    }
    /// How long the step is: a line's run, an arc's radius times its turn, and any other curve
    /// its widest chord among seventeen points along it — nothing only where they all coincide.
    /// A length, whatever the curve's parameter measures (an arc's is an angle).
    pub(crate) fn length(&self) -> f64 {
        match self.curve {
            Curve::Line {..} => (self.t[1]-self.t[0]).abs(),
            Curve::Circle(_,r) => r.abs()*(self.t[1]-self.t[0]).abs(),
            _ => {
                let q: Vec<V> = (0..=16).map(|k| self.curve.point(self.t[0]+(self.t[1]-self.t[0])*k as f64/16.)).collect();
                q.iter().map(|a| q.iter().map(|b| distance(*a,*b)).fold(0.,f64::max)).fold(0.,f64::max)
            }
        }
    }
    pub(crate) fn samples(&self,n: usize) -> impl Iterator<Item = V> + '_ {
        (0..n).map(move |j| self.curve.point(self.t[0]+(self.t[1]-self.t[0])*j as f64/n as f64))
    }
}

/// **Whether an edge `length` long has no length** in a profile of `size` (its reach from its
/// origin, as `Profile::size` reads it): within the profile's tolerance of nothing, where no walk
/// can tell its ends apart.  The one test, which `walks` refuses a loop by and a host asks of the
/// edges it draws before it hands them over, so the refusal is said in the host's terms (#962).
pub fn no_length(length: f64,size: f64) -> bool { !(length > tolerance(size)) }

/// Each loop of a profile as a closed walk, the outer one counter-clockwise in `(x, y)` and the
/// holes clockwise, where `coords` reads a point's coordinates in the plane.
pub(crate) fn walks(p: &Profile,coords: &dyn Fn(V) -> [f64;2]) -> Result<Vec<Vec<Seg>>,KernelError> {
    let size = p.size();
    let tol = tolerance(size);
    let mut out = Vec::new();
    for (li,l) in p.loops.iter().enumerate() {
        let segs: Vec<Seg> = l.iter().enumerate().flat_map(|(source,e)| match *e {
            ProfileEdge::Line {a,b} => {
                let d = sub(b,a);
                vec![Seg {curve:Curve::Line {p:a,d:unit(d)},t:[0.,norm(d)],source}]
            }
            ProfileEdge::Arc {frame,r,span} => vec![Seg {curve:Curve::Circle(frame,r),t:span.unwrap_or([0.,TAU]),source}],
            // (a spline that is a loop of its own and closes with no corner, read round as an
            // ellipse is: what runs along it runs on past its seam; one that closes at a corner
            // halved at its middle, so the corner is an edge two faces meet at and no face's seam
            // is a crease, which a face's offset and its rounds read as smooth)
            ProfileEdge::Spline(ref b) => match (l.len() == 1).then(|| b.looped()).flatten() {
                Some(round) => vec![Seg {t:round.domain(),curve:Curve::BSpline(Arc::new(round)),source}],
                None if l.len() == 1 && !b.periodic && distance(b.point(b.domain()[0]),b.point(b.domain()[1])) <= tol => {
                    let [t0,t1] = b.domain();
                    let m = 0.5*(t0+t1);
                    [[t0,m],[m,t1]].into_iter().map(|t| Seg {curve:Curve::BSpline(Arc::new(b.segment(t))),t,source}).collect()
                }
                None => vec![Seg {curve:Curve::BSpline(b.clone()),t:b.domain(),source}],
            },
            ProfileEdge::Exact(ref curve) => vec![Seg {curve:curve.clone(),t:exact_span(curve),source}],
        }).collect();
        if let Some(s) = segs.iter().find(|s| no_length(s.length(),size)) {
            let name = p.name(li,s.source);
            let edge = if name.is_empty() { format!("edge {}",s.source) } else { format!("edge `{name}`") };
            return Err(KernelError::failed(format!("loop {li}'s {edge} has no length")))
        }
        let mut used = vec![false;segs.len()];
        let mut walk = vec![segs[0].clone()];
        used[0] = true;
        while walk.len() < segs.len() {
            let end = walk.last().unwrap().end();
            let next = (0..segs.len()).filter(|&i| !used[i]).find_map(|i| {
                if distance(segs[i].start(),end) <= tol { Some((i,segs[i].clone())) }
                else if distance(segs[i].end(),end) <= tol { Some((i,segs[i].reversed())) }
                else { None }
            });
            let Some((i,s)) = next else { return Err(KernelError::failed(format!("loop {li} does not close: nothing continues it"))) };
            used[i] = true;
            walk.push(s);
        }
        if distance(walk.last().unwrap().end(),walk[0].start()) > tol { return Err(KernelError::failed(format!("loop {li} does not close"))) }
        let pts: Vec<[f64;2]> = walk.iter().flat_map(|s| s.samples(64)).map(|q| coords(q)).collect();
        let n = pts.len();
        let area = (0..n).map(|i| pts[i][0]*pts[(i+1)%n][1]-pts[i][1]*pts[(i+1)%n][0]).sum::<f64>()/2.;
        if area == 0. { return Err(KernelError::failed(format!("loop {li} encloses nothing"))) }
        if (area > 0.) != (li == 0) { walk = walk.iter().rev().map(Seg::reversed).collect(); }
        out.push(walk);
    }
    Ok(out)
}

/// The use of a walk's step in the walk's direction (`along`) or against it.
fn use_of(edge: EdgeId,s: &Seg,along: bool,pcurve: Pcurve) -> Coedge { Coedge {edge,reversed:s.forward() != along,pcurve} }

/// A plane's pcurve for an edge: its inverse (a plane has no branches).
fn on_plane() -> Pcurve { Pcurve::Inverse {a:[0.;2],b:[0.;2]} }

/// The profile swept along its normal from `from` to `to` (ordinates along the normal).
pub fn prism(p: &Profile,from: f64,to: f64) -> Result<Brep,KernelError> {
    let p = &*p.recognised();
    let (h0,h1) = (from.min(to),from.max(to));
    if !(h1 > h0) { return Err(KernelError::failed("a prism of no depth")) }
    let n = unit(p.normal);
    let plane = Frame::about(p.origin,n);
    let walks: Vec<Vec<Seg>> = walks(p,&|q| { let l = plane.local(q); [l[0],l[1]] })?
        .into_iter().map(|w| w.into_iter().map(|s| s.facing(n)).collect()).collect();
    let named = |li: usize,s: &Seg| p.name(li,s.source);
    let mut b = Brep::editor();
    let lift = |q: V,h: f64| add(q,scale(n,h));
    let (mut bottom_loops,mut top_loops) = (Vec::new(),Vec::new());
    for (li,walk) in walks.iter().enumerate() {
        let m = walk.len();
        let bv: Vec<VertexId> = walk.iter().map(|s| b.vertex(lift(s.start(),h0))).collect();
        let tv: Vec<VertexId> = walk.iter().map(|s| b.vertex(lift(s.start(),h1))).collect();
        let up: Vec<EdgeId> = (0..m).map(|k| b.edge(EdgeCurve::Curve(Curve::Line {p:walk[k].start(),d:n}),[h0,h1],[bv[k],tv[k]])).collect();
        let rim = |h: f64,v: &[VertexId],b: &mut Editor| -> Vec<EdgeId> { (0..m).map(|k| {
            let s = &walk[k];
            let curve = s.curve.moved(&Rigid {r:Rigid::identity().r,t:scale(n,h)});
            let ends = [v[k],v[(k+1)%m]];
            b.edge(EdgeCurve::Curve(curve),s.span(),if s.forward() { ends } else { [ends[1],ends[0]] })
        }).collect() };
        let bottom = rim(h0,&bv,&mut b);
        let top = rim(h1,&tv,&mut b);
        for k in 0..m {
            let s = walk[k].clone();
            let k1 = (k+1)%m;
            let (surface,reversed,u0,u1) = match s.curve {
                Curve::Line {..} => {
                    let d = unit(sub(s.end(),s.start()));
                    (Surface::Plane(Frame::new(s.start(),cross(d,n),d)),false,0.,distance(s.end(),s.start()))
                }
                Curve::Circle(f,r) => (Surface::Cylinder(f,r),!s.forward(),s.t[0],s.t[1]),
                // C(u) + v n: the step's tangent turned clockwise about n is its normal (an ellipse's
                // closed round it, as a file's elliptic cylinder is)
                Curve::Defined(ref d) if d.of::<crate::turned::Turned>().is_some() =>
                    return Err(KernelError::failed("a turned contact's meridian is turned, not swept along a line")),
                Curve::BSpline(_) | Curve::Defined(_) | Curve::Ellipse(..) =>
                    (Surface::Extrusion(plane,Arc::new(s.curve.clone())),!s.forward(),s.t[0],s.t[1]),
                Curve::Traced(..) | Curve::Affine(..) =>
                    unreachable!("a profile has only lines, circles, splines, ellipses and curves read exactly"),
            };
            // the side's parameters along the walk step, for the step's edge parameter
            let u_at = |t: f64| match s.curve { Curve::Line {..} => (t-s.t[0]).abs(),_ => t };
            let [ta,tb] = s.span();
            let side = vec![
                use_of(bottom[k],&s,true,Pcurve::Line {a:[u_at(ta),h0],b:[u_at(tb),h0]}),
                Coedge {edge:up[k1],reversed:false,pcurve:Pcurve::Line {a:[u1,h0],b:[u1,h1]}},
                use_of(top[k],&s,false,Pcurve::Line {a:[u_at(ta),h1],b:[u_at(tb),h1]}),
                Coedge {edge:up[k],reversed:true,pcurve:Pcurve::Line {a:[u0,h0],b:[u0,h1]}},
            ];
            b.face(Face {surface,reversed,loops:vec![side],name:named(li,&s).into()});
        }
        bottom_loops.push((0..m).rev().map(|k| use_of(bottom[k],&walk[k],false,on_plane())).collect::<Vec<_>>());
        top_loops.push((0..m).map(|k| use_of(top[k],&walk[k],true,on_plane())).collect::<Vec<_>>());
    }
    let cap = |h: f64| Surface::Plane(Frame {o:lift(plane.o,h),..plane});
    // named as the document names them: `near` the cap toward the viewer (along the normal), as
    // the faceted kernel and `against` read them
    b.face(Face {surface:cap(h0),reversed:true,loops:bottom_loops,name:"far".into()});
    b.face(Face {surface:cap(h1),reversed:false,loops:top_loops,name:"near".into()});
    Ok(super::query::certify_shells(b.finish()))
}

/// What names a drafted prism's section at its parting plane while its halves are built: gone once
/// they are glued there.
const PARTING: &str = "#parting";

/// The profile swept along its normal from `from` to `to`, its sides tapered by `draft` (radians)
/// from its own plane, the parting plane (#245): the section at ordinate `h` is the profile moved
/// `|h| tan draft` into its material (`offset`), so a straight side is a plane and a circle's a
/// cone, each leaning away from the plane either side of it. A prism crossing the plane is two
/// pieces (`ruled_by`), one each side, glued at the section they share; its sides there are two
/// faces of one name, its caps named as a prism's. Each corner's edge between a piece's sections is
/// the path the corner moves along (`Moving`): straight where two lines meet or the sides go on
/// tangent, and where an arc meets a side at an angle the conic its cone and the side's plane (or
/// the two cones) meet in, exact (#962). A section the draft takes a side to nothing in, or parts a
/// corner's sides in, is refused, saying how far from the parting plane it comes to that. A profile
/// that is one curve closing with no corner — an ellipse, a spline round on itself — is drafted by
/// its exact parallels (`drafted_round`); a spline among other sides is not drafted yet.
pub fn drafted(p: &Profile,from: f64,to: f64,draft: f64) -> Result<Brep,KernelError> {
    let p = &*p.recognised();
    if draft == 0. { return prism(p,from,to) }
    let (h0,h1) = (from.min(to),from.max(to));
    if !(h1 > h0) { return Err(KernelError::failed("a prism of no depth")) }
    let n = unit(p.normal);
    let taper = draft.dtan();
    if let Some(round) = closed_smooth(p) { return drafted_round(p,round,h0,h1,taper) }
    let (walks,moving) = movements(p)?;
    // every section between the ends is offset no further than the farther end's is (the offset
    // grows with |h|); where that one fails, the ordinate's size at which the failure begins
    if let Some((what,at)) = away_with(p,&walks,&moving,h0.abs().max(h1.abs()),taper) {
        return Err(KernelError::failed(format!("a draft {what} {at:.4} from the parting plane, the plane its face is drawn in, within the \
            prism's ordinates ({h0} to {h1})")))
    }
    let section = |h: f64| -> Result<(f64,Profile),KernelError> {
        let q = offset_with(p,&walks,&moving,h.abs()*taper)?;
        Ok((h,q.moved(&Rigid {r:Rigid::identity().r,t:scale(n,h)})))
    };
    let piece = |(a,start): &(f64,Profile),(b,end): &(f64,Profile)| -> Result<Brep,KernelError> {
        // within a piece the offset runs `kappa` a unit of ordinate: one sign of `h`
        let kappa = if a+b < 0. { -taper } else { taper };
        let rail = |li: usize,source: usize| -> Result<Option<Curve>,KernelError> {
            moving[li].get(source).ok_or_else(|| KernelError::failed("a drafted section's corner is not its profile's"))?.path(n,kappa,[*a,*b])
        };
        let mut s = ruled_by(start,end,Carry::Line {delta:scale(n,b-a)},Some(&rail))?.edit();
        let k = s.faces().len();
        s.set_face_name(FaceId::new(k-2),if *a == h0 { "far" } else { PARTING });
        s.set_face_name(FaceId::new(k-1),if *b == h1 { "near" } else { PARTING });
        Ok(super::query::certify_shells(s.finish()))
    };
    let (lo,hi) = (section(h0)?,section(h1)?);
    if !(h0 < 0. && h1 > 0.) { return piece(&lo,&hi) }
    let parting = section(0.)?;
    parted(&piece(&lo,&parting)?,&piece(&parting,&hi)?,tolerance(p.size()+h1-h0))
}

/// A drafted prism's two pieces, either side of its parting plane, glued at the section they share
/// there, the faces they cap it with gone.
fn parted(lo: &Brep,hi: &Brep,tol: f64) -> Result<Brep,KernelError> {
    let b = super::boolean::glued(lo,hi,tol).ok_or_else(|| KernelError::failed("a drafted prism's halves do not meet at its parting plane"))?;
    if b.faces().iter().any(|f| f.name == PARTING) { return Err(KernelError::failed("a drafted prism's halves meet across more than its parting plane")) }
    Ok(b)
}

/// The profile's one loop, where it is one curve closing on itself with no corner — an ellipse,
/// or a spline that closes smoothly — as a spline read round its domain (an ellipse's rational
/// one, the unit circle's whole turn stretched and placed), run counter-clockwise about the
/// profile's normal.
fn closed_smooth(p: &Profile) -> Option<BSpline> {
    let [ref l] = p.loops[..] else { return None };
    let [ref e] = l[..] else { return None };
    let round = match e {
        ProfileEdge::Exact(c) => super::drafts::round(c)?,
        ProfileEdge::Spline(b) => b.looped()?,
        _ => return None,
    };
    let n = unit(p.normal);
    // the turn about the normal, by the area its points sweep
    let [t0,t1] = round.domain();
    let q: Vec<V> = (0..256).map(|k| round.point(t0+(t1-t0)*k as f64/256.)).collect();
    let turn: f64 = (0..q.len()).map(|k| dot(cross(sub(q[k],p.origin),sub(q[(k+1)%q.len()],p.origin)),n)).sum();
    Some(if turn < 0. { round.reversed() } else { round })
}

/// **A drafted prism of a smooth closed curve** (#1065, item 10): the profile one curve closing
/// with no corner — an ellipse, a spline round on itself — `round` that curve run counter-clockwise
/// about the normal. Its section at ordinate `h` is the curve's parallel `|h| taper` into its
/// material: each point moved square to the curve, in its plane — the curve carried along the
/// normal of the sheet it sweeps along the profile's normal (`parallel::Parallel`), exactly, each point
/// at its own parameter. So each side between two ordinates is the ruled face between their sections
/// (`Blend`), its ruling at `t` the segment joining the two sections' points at `t`: the line the
/// draft leans each point's normal plane's side along, so the face is the drafted surface itself,
/// nothing fitted, its seam the ruling at the curve's start. Crossing the parting plane it is two
/// pieces glued at the section they share, as any drafted prism. Refused where a section would pass
/// a centre of the curve's curvature (an ellipse drafted in past `b²/a`), its parallel turning back
/// on itself there.
fn drafted_round(p: &Profile,round: BSpline,h0: f64,h1: f64,taper: f64) -> Result<Brep,KernelError> {
    use super::drafts::{turned_back,Draft};
    let n = unit(p.normal);
    let plane = Frame::about(p.origin,n);
    let [t0,t1] = round.domain();
    let curve = Curve::BSpline(Arc::new(round));
    // the sheet the curve sweeps along the normal (`C(t) + v n`), and the sign a move into the
    // material takes along its normal
    let base = Surface::Extrusion(plane,Arc::new(curve.clone()));
    let mid = 0.5*(t0+t1);
    let inward = cross(n,unit(curve.tangent(mid)));
    let into = dot(base.normal([mid,0.]).ok_or_else(|| KernelError::failed("a drafted curve with no normal"))?,inward).signum();
    // the draft between two ordinates on one side of the parting plane (`drafts::Draft`): its
    // section at ordinate `h` the curve moved `|h| taper` into its material
    let moved = |h: f64| into*h.abs()*taper;
    // the farthest section, moved past a centre of curvature, turns back on itself (and none
    // nearer does where it does not)
    let worst = h0.abs().max(h1.abs());
    if let Some((_,r)) = turned_back(&base,[t0,t1],moved(worst)).map_err(|()| KernelError::failed("a drafted curve's sheet has no curvature read"))? {
        return Err(KernelError::failed(format!("a draft moves the curve {} {} its material, past the centre of its sharpest bend (of radius {r} or \
            less): its section turns back on itself",(worst*taper).abs(),if taper > 0. { "into" } else { "out of" })))
    }
    let unread = || KernelError::failed("a drafted curve's sheet has no parallel");
    // one piece, between ordinates on one side of the parting plane
    let piece = |a: f64,b: f64| -> Result<Brep,KernelError> {
        let mut s = Brep::editor();
        let draft = Draft {base:base.clone(),t:[t0,t1],ends:[[a,moved(a)],[b,moved(b)]]};
        let blend = draft.blend().ok_or_else(unread)?;
        let (lo,hi) = (blend.a.clone(),draft.section(moved(b),b).ok_or_else(unread)?);
        let (pa,pb) = (lo.point(t0),hi.point(t0));
        let (va,vb) = (s.vertex(pa),s.vertex(pb));
        let rim_a = s.edge(EdgeCurve::Curve(lo.clone()),[t0,t1],[va,va]);
        let rim_b = s.edge(EdgeCurve::Curve(hi.clone()),[t0,t1],[vb,vb]);
        let seam = s.edge(EdgeCurve::Curve(Curve::Line {p:pa,d:unit(sub(pb,pa))}),[0.,distance(pa,pb)],[va,vb]);
        let surface = Surface::Defined(Frame::about(add(p.origin,scale(n,a)),n),crate::geom::DefinedSurface::new(blend));
        // (a parallel runs the curve's way: its side into the material is the curve's, at `u = ½`)
        let reversed = dot(surface.normal_raw([0.5,0.]),inward) > 0.;
        let face = Face {surface,reversed,loops:vec![],name:p.name(0,0).into()};
        let mut l = vec![
            Coedge {edge:rim_a,reversed:false,pcurve:Pcurve::Line {a:[0.,0.],b:[1.,0.]}},
            Coedge {edge:seam,reversed:false,pcurve:Pcurve::Line {a:[1.,0.],b:[1.,1.]}},
            Coedge {edge:rim_b,reversed:true,pcurve:Pcurve::Line {a:[0.,1.],b:[1.,1.]}},
            Coedge {edge:seam,reversed:true,pcurve:Pcurve::Line {a:[0.,0.],b:[0.,1.]}},
        ];
        if (s.loop_area(&face,&l) > 0.) == reversed { l = reverse_loop(l); }
        s.face(Face {loops:vec![l],..face});
        // the caps, the one below facing back along the normal
        for (h,rim,below) in [(a,rim_a,true),(b,rim_b,false)] {
            let name = if h == h0 { "far".into() } else if h == h1 { "near".into() } else { PARTING.into() };
            let face = Face {surface:Surface::Plane(Frame {o:add(plane.o,scale(n,h)),..plane}),reversed:below,loops:vec![],name};
            let mut l = vec![Coedge {edge:rim,reversed:false,pcurve:on_plane()}];
            if (s.loop_area(&face,&l) > 0.) == below { l = reverse_loop(l); }
            s.face(Face {loops:vec![l],..face});
        }
        // (left uncertified where the piece is not closed: `parted` and its caller check it)
        let _ = s.certify_single_shell();
        Ok(s.finish())
    };
    if !(h0 < 0. && h1 > 0.) { return piece(h0,h1) }
    parted(&piece(h0,0.)?,&piece(0.,h1)?,tolerance(p.size()+h1-h0))
}

/// A side of a profile as a draft moves it at a corner: a line through the corner along `t`, its
/// material toward `inward`, moved `d` along `inward`; or a circle about `o` of radius `r`, its
/// material inside it (`sigma` 1) or outside (−1), its radius moved to `r − sigma d`.
#[derive(Clone,Copy,Debug)]
enum Carrier { Line { t: V,inward: V },Circle { o: V,r: f64,sigma: f64 } }

impl Carrier {
    /// Step `s`'s carrier at its parameter `t`, in a walk about `n` (its material on its left).
    fn of(s: &Seg,t: f64,n: V) -> Carrier {
        match s.curve {
            Curve::Circle(f,r) => Carrier::Circle {o:f.o,r,sigma:-dot(s.inward(t,n),unit(sub(s.curve.point(t),f.o)))},
            _ => Carrier::Line {t:s.along(t),inward:s.inward(t,n)},
        }
    }
}

/// **How a drafted section's corner moves as the offset `d` grows** (#245, #962): where its moved
/// sides meet, in the profile's plane.
///
/// - Two lines meet in a point moving along a line, and so do sides going on tangent (square to
///   both): `Straight`, `c + m d`.
/// - A line meeting a circle at an angle: with the line through the corner `c` along `t`, its
///   material toward `n`, and the circle about `o` of radius `r` moved to `r − σd`, the moved line's
///   point `c + d n + s t` is on the moved circle where `(s + b)² = b² − 2d((c − o)·n + σr)` (`b =
///   (c − o)·t`, `|c − o| = r`): the square of `y = s + b` affine in `d`, a parabola.
/// - Two circles meeting at an angle: subtracting one moved circle's equation from the other's
///   leaves the line square to their centres' `x = x₀ + x₁ d` (`σ² = 1`, so `d²` cancels), and across
///   it `y² = (r₁ − σ₁d)² − x²`, quadratic in `d`: an ellipse, a parabola or a hyperbola.
///
/// So each is `Conic`: `o + d k + y e`, `y = sign √(q₀ + q₁ d + q₂ d²)` on the branch through the
/// drawn corner, and the corner's path in space, `(corner(|h| tan θ), h)`, an affine image of `(d,
/// y)`, the same conic in a plane: where the side's plane meets the cone (or two cones meet), exactly.
/// Where the square comes to nothing the moved sides part, touching there and missing beyond.
#[derive(Clone,Copy,Debug)]
enum Moving { Straight { c: V,m: V },Conic { o: V,k: V,e: V,q: [f64;3],sign: f64 } }

impl Moving {
    /// The corner where step `b` starts, after step `a` ends, in a walk about `n` (its material on
    /// its left), and how it moves; `named` says a step as the author does.
    fn of(a: &Seg,b: &Seg,n: V,named: &dyn Fn(&Seg) -> String) -> Result<Moving,KernelError> {
        let back = || KernelError::failed(format!("{} turns straight back at a corner",named(b)));
        let c = b.start();
        let (ta,tb) = (a.along(a.t[1]),b.along(b.t[0]));
        if norm(cross(ta,tb)) <= 1e-9 {
            if dot(ta,tb) > 0. { return Ok(Moving::Straight {c,m:b.inward(b.t[0],n)}) }
            return Err(back())
        }
        Ok(match (Carrier::of(a,a.t[1],n),Carrier::of(b,b.t[0],n)) {
            (Carrier::Line {t:ta,inward:na},Carrier::Line {t:tb,inward:nb}) => {
                // the moved lines, each through the corner moved square to it, crossing: a unit of
                // offset along `m` (`w` is `|ta × tb|` above 1e-9, both square to `n`)
                let w = dot(cross(ta,tb),n);
                Moving::Straight {c,m:add(na,scale(ta,dot(cross(sub(nb,na),tb),n)/w))}
            }
            (Carrier::Line {t,inward},Carrier::Circle {o,r,sigma}) | (Carrier::Circle {o,r,sigma},Carrier::Line {t,inward}) => {
                let w = sub(c,o);
                let b = dot(w,t);
                Moving::Conic {o:sub(c,scale(t,b)),k:inward,e:t,q:[b*b-dot(w,w)+r*r,-2.*(dot(w,inward)+sigma*r),0.],sign:b.signum()}
            }
            (Carrier::Circle {o:o1,r:r1,sigma:s1},Carrier::Circle {o:o2,r:r2,sigma:s2}) => {
                let between = sub(o2,o1);
                let dd = norm(between);
                // (concentric within the tolerance, their tangents can still stand up to about 2e-9 apart)
                if dd <= tolerance(r1+r2) { return Err(back()) }
                let e = scale(between,1./dd);
                let across = cross(n,e);
                let (x0,x1) = ((dd*dd+r1*r1-r2*r2)/(2.*dd),-(s1*r1-s2*r2)/dd);
                Moving::Conic {o:add(o1,scale(e,x0)),k:scale(e,x1),e:across,q:[r1*r1-x0*x0,-2.*s1*r1-2.*x0*x1,1.-x1*x1],
                    sign:dot(sub(c,o1),across).signum()}
            }
        })
    }

    /// The square `y²` at offset `d` (a conic's), and its rate.
    fn square(q: [f64;3],d: f64) -> (f64,f64) { (q[0]+d*(q[1]+d*q[2]),q[1]+2.*d*q[2]) }

    /// The corner moved `d`, or none where its moved sides have parted (or touch: no corner either
    /// side of it then).
    fn at(&self,d: f64) -> Option<V> {
        match *self {
            Moving::Straight {c,m} => Some(add(c,scale(m,d))),
            Moving::Conic {o,k,e,q,sign} => {
                let (y2,_) = Moving::square(q,d);
                (y2 > 0.).then(|| add(add(o,scale(k,d)),scale(e,sign*y2.sqrt())))
            }
        }
    }

    /// The corner's rate per unit of offset at `d` (none where it has none: its sides part there).
    fn rate(&self,d: f64) -> Option<V> {
        match *self {
            Moving::Straight {m,..} => Some(m),
            Moving::Conic {k,e,q,sign,..} => {
                let (y2,dy2) = Moving::square(q,d);
                (y2 > 0.).then(|| add(k,scale(e,sign*dy2/(2.*y2.sqrt()))))
            }
        }
    }

    /// Whether the moved sides keep meeting all the way between offsets `d0` and `d1`: the square
    /// stays above nothing at both and, where it turns between them, there too.
    fn holds(&self,d0: f64,d1: f64) -> bool {
        let Moving::Conic {q,..} = *self else { return true };
        let (lo,hi) = (d0.min(d1),d0.max(d1));
        let low = if q[2] > 0. { (-q[1]/(2.*q[2])).clamp(lo,hi) } else { lo };
        [lo,hi,low].iter().all(|&d| Moving::square(q,d).0 > 0.)
    }

    /// **The corner's edge between ordinates `h[0]` and `h[1]`** (one side of the parting plane, the
    /// offset `kappa h` along them), from the first to the second as the curve's parameter runs 0 to
    /// 1: none where it is straight (the caller's line between the sections' corners), else the
    /// conic as a rational quadratic Bézier — its ends the corner at each ordinate, its middle pole
    /// where their tangents cross, its weight `w` read off the corner halfway, whose barycentric
    /// coordinates `(α, β, γ)` against the poles have `β² = 4 w² α γ` on any such curve. A line
    /// meeting a circle moves along a parabola, which is the polynomial Bézier whose middle pole is
    /// `P₀ + Δh P′(h₀) |y₀| / (|y₀| + |y₁|)` (with `u = |y|` the parabola is quadratic in `u`, and `Δu
    /// = Δy²/(u₀ + u₁)`), read without the crossing of two near-parallel tangents.
    fn path(&self,n: V,kappa: f64,h: [f64;2]) -> Result<Option<Curve>,KernelError> {
        let Moving::Conic {q,..} = *self else { return Ok(None) };
        let parted = || KernelError::failed("a draft parts a corner's sides between its sections");
        if !self.holds(kappa*h[0],kappa*h[1]) { return Err(parted()) }
        let point = |h: f64| self.at(kappa*h).map(|c| add(c,scale(n,h))).ok_or_else(parted);
        let tangent = |h: f64| self.rate(kappa*h).map(|r| add(scale(r,kappa),n)).ok_or_else(parted);
        let (p0,p2) = (point(h[0])?,point(h[1])?);
        let (t0,t2) = (tangent(h[0])?,tangent(h[1])?);
        let curve = |poles: Vec<V>,weights: Option<Vec<f64>>| -> Result<Option<Curve>,KernelError> {
            let knots = vec![0.,0.,0.,1.,1.,1.];
            let b = match weights { Some(w) => BSpline::rational(2,knots,poles,w),None => BSpline::new(2,knots,poles) };
            Ok(Some(Curve::BSpline(Arc::new(b.map_err(|m| m.saying(|m| format!("a drafted corner's edge: {m}")))?))))
        };
        if q[2] == 0. {
            let u = |h: f64| Moving::square(q,kappa*h).0.sqrt();
            let (u0,u1) = (u(h[0]),u(h[1]));
            return curve(vec![p0,add(p0,scale(t0,(h[1]-h[0])*u0/(u0+u1))),p2],None)
        }
        // the tangents' crossing, by least squares in the conic's plane
        let chord = sub(p2,p0);
        let (aa,ab,bb) = (dot(t0,t0),-dot(t0,t2),dot(t2,t2));
        let (ra,rb) = (dot(t0,chord),-dot(t2,chord));
        let det = aa*bb-ab*ab;
        let mid = point((h[0]+h[1])/2.)?;
        // a path turning less than its numbers can say is its chord
        let off = norm(sub(sub(mid,p0),scale(chord,dot(sub(mid,p0),chord)/dot(chord,chord))));
        if !(det > 1e-24*aa*bb) || off <= 1e-12*norm(chord) { return Ok(None) }
        let (lam,mu) = ((ra*bb-ab*rb)/det,(aa*rb-ab*ra)/det);
        let p1 = scale(add(add(p0,scale(t0,lam)),add(p2,scale(t2,mu))),0.5);
        // the middle point's barycentric coordinates against the poles, by least squares
        let (e0,e2,s) = (sub(p0,p1),sub(p2,p1),sub(mid,p1));
        let (g00,g02,g22) = (dot(e0,e0),dot(e0,e2),dot(e2,e2));
        let g = g00*g22-g02*g02;
        let (al,ga) = ((dot(s,e0)*g22-dot(s,e2)*g02)/g,(dot(s,e2)*g00-dot(s,e0)*g02)/g);
        let be = 1.-al-ga;
        let w = be/(2.*(al*ga).sqrt());
        if !(lam > 0. && mu < 0. && al > 0. && ga > 0. && w.is_finite() && w > 0.) {
            return Err(KernelError::failed("a drafted corner's edge is no conic arc between its sections"))
        }
        curve(vec![p0,p1,p2],Some(vec![1.,w,1.]))
    }
}

/// Each loop of a profile walked with its material on its left (`walks` in its own plane), and how
/// each corner moves as a draft offsets it (`Moving`), the one where edge `source` starts at
/// `source`. Refused for a spline or an exact curve, and a walk turning straight back.
fn movements(p: &Profile) -> Result<(Vec<Vec<Seg>>,Vec<Vec<Moving>>),KernelError> {
    let n = unit(p.normal);
    let frame = Frame::about(p.origin,n);
    let walks = walks(p,&|q| { let l = frame.local(q); [l[0],l[1]] })?;
    let mut moving = Vec::new();
    for (li,walk) in walks.iter().enumerate() {
        let m = walk.len();
        let named = |s: &Seg| said(&p.name(li,s.source));
        for s in walk {
            if let ProfileEdge::Exact(ref curve) = p.loops[li][s.source] { return Err(KernelError::failed(format!("a {} curve is not drafted",curve.kind()))) }
            if !matches!(s.curve,Curve::Line {..} | Curve::Circle(..)) {
                return Err(KernelError::failed(format!("{}: a drafted side of a spline is not built yet",named(s))))
            }
        }
        // each corner, by the edge that starts there (a walk steps along every edge of its loop once)
        let mut corners = (0..m).map(|k| Ok((walk[k].source,Moving::of(&walk[(k+m-1)%m],&walk[k],n,&named)?)))
            .collect::<Result<Vec<_>,KernelError>>()?;
        corners.sort_by_key(|&(source,_)| source);
        moving.push(corners.into_iter().map(|(_,c)| c).collect());
    }
    Ok((walks,moving))
}

/// Whether every corner of the profile moves along a line as a draft offsets it — where two lines
/// meet, or the sides go on tangent — so that a section between two is their blend, as a drafted
/// tool's sections are read (`swept::cutter`); not where an arc meets a side at an angle (a conic).
pub(crate) fn corners_move_straight(p: &Profile) -> Result<bool,KernelError> {
    Ok(movements(&p.recognised())?.1.iter().flatten().all(|m| matches!(m,Moving::Straight {..})))
}

/// The profile moved `d` into its material, each side along its own normal (#245): a line moved
/// square to itself, a circle's radius less `d` where its material is inside it (more where it is
/// outside, a hole's), each corner where the moved sides either side of it meet (`Moving`): two
/// lines' crossing, square to both where the sides go on tangent, and where an arc meets a side at
/// an angle the point the moved line and circle (or the two moved circles) meet at, on the branch
/// through the drawn corner — at a reflex corner as at a convex one, the sides' carriers met beyond
/// their ends as two lines' are. Refused for a spline, a side the move takes to nothing, and a
/// corner whose moved sides part.
pub fn offset(p: &Profile,d: f64) -> Result<Profile,KernelError> {
    let p = &*p.recognised();
    if d == 0. { return Ok(p.clone()) }
    let (walks,moving) = movements(p)?;
    offset_with(p,&walks,&moving,d)
}

/// `offset`, the profile's walks and corners' movements (`movements`) in hand.
fn offset_with(p: &Profile,walks: &[Vec<Seg>],moving: &[Vec<Moving>],d: f64) -> Result<Profile,KernelError> {
    moved_with(p,walks,moving,d).map_err(|f| KernelError::failed(format!("a draft {}",f.said(""))))
}

/// Why a profile is not moved: a side the move takes to nothing, or a corner whose moved sides
/// part (each side by its name, empty where unnamed).
enum Away { Gone(String),Parts(String,String) }

impl Away {
    /// What the move does, in the author's terms: `takes `x` to nothing` (`side` before a named
    /// side, `takes the side `x` to nothing`), `parts `a` from `b` at their corner`; a side unnamed
    /// is `a side`.
    fn said(&self,side: &str) -> String {
        match self {
            Away::Gone(s) if s.is_empty() => format!("takes {} to nothing",said(s)),
            Away::Gone(s) => format!("takes {side}{} to nothing",said(s)),
            Away::Parts(a,b) => format!("parts {} from {} at their corner",said(a),said(b)),
        }
    }
}

/// A side's name as a refusal says it.
fn said(name: &str) -> String { if name.is_empty() { "a side".into() } else { format!("`{name}`") } }

/// **Where a draft first takes the profile's sides to nothing or parts a corner's**, moving it
/// `taper` a unit of ordinate as far as ordinate `reach` (its size): what it does, in the author's
/// terms (`takes the side `x` to nothing`, `parts `a` from `b` at their corner`), and the ordinate's
/// size at which it begins — none where every section within `reach` keeps its sides and corners.
/// The section's rule is `offset`'s, the one the kernel lofts and the field reads, so a corner
/// sliding along an arc eats the arc as the set does, never a tessellation's chords. Refused, as
/// `offset` refuses it, for a profile the rule does not move at all (a spline, an exact curve, a
/// walk turning straight back).
pub fn drafted_away(p: &Profile,reach: f64,taper: f64) -> Result<Option<(String,f64)>,KernelError> {
    let p = &*p.recognised();
    let (walks,moving) = movements(p)?;
    Ok(away_with(p,&walks,&moving,reach,taper))
}

/// `drafted_away`, the profile's walks and corners' movements in hand.
fn away_with(p: &Profile,walks: &[Vec<Seg>],moving: &[Vec<Moving>],reach: f64,taper: f64) -> Option<(String,f64)> {
    let moved = |h: f64| moved_with(p,walks,moving,h*taper);
    let Err(away) = moved(reach) else { return None };
    // the ordinate's size where the sections begin to fail, halved until the middle stops moving
    // (or sixty times: a corner parting at once is not followed into the subnormals)
    let (ok,bad) = crate::util::roots::bisect(0.,reach,|a,b| (a+b)/2.,
        |a,b| { let mid = (a+b)/2.; mid > a && mid < b && b-a > reach*2f64.dpowi(-60) },|h| moved(h).is_ok());
    Some((away.said("the side "),(ok+bad)/2.))
}

/// `offset`, the profile's walks and corners' movements in hand, saying why not as `Away`.
fn moved_with(p: &Profile,walks: &[Vec<Seg>],moving: &[Vec<Moving>],d: f64) -> Result<Profile,Away> {
    if d == 0. { return Ok(p.clone()) }
    let n = unit(p.normal);
    let tol = tolerance(p.size());
    let mut out = p.clone();
    for (li,walk) in walks.iter().enumerate() {
        let m = walk.len();
        let named = |s: &Seg| p.name(li,s.source);
        // each corner, where step `k` starts
        let corners: Vec<V> = (0..m).map(|k| {
            let corner = &moving[li][walk[k].source];
            corner.at(d).filter(|_| corner.holds(0.,d)).ok_or_else(|| Away::Parts(named(&walk[(k+m-1)%m]),named(&walk[k])))
        }).collect::<Result<_,_>>()?;
        for (k,s) in walk.iter().enumerate() {
            let (start,end) = (corners[k],corners[(k+1)%m]);
            let gone = || Away::Gone(named(s));
            out.loops[li][s.source] = match p.loops[li][s.source] {
                ProfileEdge::Line {a,b} => {
                    let (a2,b2) = if s.forward() { (start,end) } else { (end,start) };
                    if dot(sub(b2,a2),sub(b,a)) <= tol*tol { return Err(gone()) }
                    ProfileEdge::Line {a:a2,b:b2}
                }
                ProfileEdge::Arc {frame:f,r,span} => {
                    let Carrier::Circle {sigma,..} = Carrier::of(s,s.t[0],n) else { unreachable!("an arc's carrier is its circle") };
                    let r2 = r-d*sigma;
                    if !(r2 > tol) { return Err(gone()) }
                    let span = match span {
                        None => None,
                        Some([a0,a1]) => {
                            let angle = |q: V,near: f64| super::geom::around(Curve::Circle(f,r2).inverse(q),near-0.5*TAU,TAU);
                            let (q0,q1) = if s.forward() { (start,end) } else { (end,start) };
                            let (b0,b1) = (angle(q0,a0),angle(q1,a1));
                            if !(b1 > b0) { return Err(gone()) }
                            Some([b0,b1])
                        }
                    };
                    ProfileEdge::Arc {frame:f,r:r2,span}
                }
                ProfileEdge::Spline(_) | ProfileEdge::Exact(_) => unreachable!("refused by `movements`"),
            };
        }
    }
    Ok(out)
}

/// What a profile step sweeps as it turns about the axis.
#[derive(Clone,Copy,Debug,PartialEq)]
enum Swept { Axis,Disk,Cylinder,Cone,Sphere,Torus,Spline }

/// The profile turned about the line through `origin` along `axis` by `angle` (right-handed; a
/// negative angle turns the other way, and anything past a turn is a whole one).
pub fn revolve(p: &Profile,origin: V,axis: V,angle: f64) -> Result<Brep,KernelError> {
    let p = &*p.recognised();
    let z = scale(unit(axis),angle.signum());
    let theta = angle.abs().min(TAU);
    if !(theta > 0.) { return Err(KernelError::failed("a revolution through no angle")) }
    let full = theta >= TAU-1e-12;
    let tol = tolerance(p.size());
    let normal = unit(p.normal);
    if dot(normal,z).abs() > 1e-9 || dot(sub(origin,p.origin),normal).abs() > tol {
        return Err(KernelError::failed("a revolution's axis must lie in its profile's plane"))
    }
    // x: square to the axis in the profile's plane, toward the profile
    let mut x = unit(cross(z,normal));
    let far = p.loops.iter().flatten().flat_map(|e| match *e {
        ProfileEdge::Line {a,b} => vec![a,b],
        // points along the arc itself (its frame's x may lie along the axis: a semicircle's ends)
        ProfileEdge::Arc {frame,r,span} => {
            let [a0,a1] = span.unwrap_or([0.,TAU]);
            (0..=16).map(|k| { let t = a0+(a1-a0)*k as f64/16.; add(frame.o,add(scale(frame.x,r*t.dcos()),scale(frame.y,r*t.dsin()))) }).collect()
        }
        ProfileEdge::Spline(ref b) => b.poles.clone(),
        ProfileEdge::Exact(ref curve) => exact_points(curve),
    }).map(|q| dot(sub(q,origin),x)).fold(0.,|m: f64,v| if v.abs() > m.abs() { v } else { m });
    if far < 0. { x = scale(x,-1.); }
    let f = Frame::new(origin,z,x);
    let rz = |q: V| { let l = f.local(q); [l[0],l[2]] };
    let walks = walks(p,&rz)?;
    for s in walks.iter().flatten() {
        // (what a revolution turns: a line, a circle, a spline, a turned contact's meridian)
        if !(matches!(s.curve,Curve::Line {..} | Curve::Circle(..) | Curve::BSpline(_)) || s.curve.defined::<crate::turned::Turned>().is_some() || s.curve.defined::<PlaneParallel>().is_some()) {
            return Err(KernelError::failed(format!("a {} curve is not turned",s.curve.kind())))
        }
        if s.samples(64).chain([s.end()]).any(|q| rz(q)[0] < -tol) { return Err(KernelError::failed("a revolution's profile crosses its axis")) }
    }
    let turn = Rigid::turn(origin,z,theta);
    let mut b = Brep::editor();
    let (mut cap0,mut cap1) = (Vec::new(),Vec::new());
    for (li,walk) in walks.iter().enumerate() {
        let m = walk.len();
        let pts: Vec<V> = walk.iter().map(|s| s.start()).collect();
        let on_axis: Vec<bool> = pts.iter().map(|&q| rz(q)[0] <= tol).collect();
        let v0: Vec<VertexId> = pts.iter().map(|&q| b.vertex(q)).collect();
        let v1: Vec<VertexId> = (0..m).map(|k| if full || on_axis[k] { v0[k] } else { b.vertex(turn.point(pts[k])) }).collect();
        let kinds: Vec<Swept> = walk.iter().enumerate().map(|(k,s)| {
            // an end on the axis to the tolerance is on it: a cone placed at its apex has radius
            // zero there, never the rounding either side of it (a negative one no reader takes)
            let on = |r: f64| if r.abs() <= tol { 0. } else { r };
            let ([r0,z0],[r1,z1]) = (rz(s.start()),rz(s.end()));
            let (r0,r1) = (on(r0),on(r1));
            match &s.curve {
                Curve::Line {..} if on_axis[k] && on_axis[(k+1)%m] => Swept::Axis,
                Curve::Line {..} if (z0-z1).abs() <= tol => Swept::Disk,
                Curve::Line {..} if (r0-r1).abs() <= tol => Swept::Cylinder,
                Curve::Line {..} => Swept::Cone,
                Curve::Circle(c,_) if rz(c.o)[0].abs() <= tol => Swept::Sphere,
                Curve::BSpline(_) => Swept::Spline,
                Curve::Defined(_) => Swept::Spline,
                Curve::Circle(..) => Swept::Torus,
                _ => unreachable!("refused above"),
            }
        }).collect();
        // the circle each profile vertex off the axis turns through
        let circles: Vec<Option<EdgeId>> = (0..m).map(|k| (!on_axis[k]).then(|| {
            let [r,h] = rz(pts[k]);
            let c = Curve::Circle(Frame {o:f.at([0.,0.,h]),..f},r);
            b.edge(EdgeCurve::Curve(c),[0.,theta],[v0[k],v1[k]])
        })).collect();
        // each step where it starts (φ = 0) and, turned whole, where it ends (φ = θ)
        let needs = |k: usize| !full || !matches!(kinds[k],Swept::Disk | Swept::Axis);
        let first: Vec<Option<EdgeId>> = (0..m).map(|k| needs(k).then(|| {
            let s = &walk[k];
            let ends = [v0[k],v0[(k+1)%m]];
            b.edge(EdgeCurve::Curve(s.curve.clone()),s.span(),if s.forward() { ends } else { [ends[1],ends[0]] })
        })).collect();
        let last: Vec<Option<EdgeId>> = (0..m).map(|k| if full || kinds[k] == Swept::Axis { first[k] } else {
            let s = &walk[k];
            let ends = [v1[k],v1[(k+1)%m]];
            Some(b.edge(EdgeCurve::Curve(s.curve.moved(&turn)),s.span(),if s.forward() { ends } else { [ends[1],ends[0]] }))
        }).collect();
        for k in 0..m {
            let s = walk[k].clone();
            let k1 = (k+1)%m;
            // an end on the axis to the tolerance is on it: a cone placed at its apex has radius
            // zero there, never the rounding either side of it (a negative one no reader takes)
            let on = |r: f64| if r.abs() <= tol { 0. } else { r };
            let ([r0,z0],[r1,z1]) = (rz(s.start()),rz(s.end()));
            let (r0,r1) = (on(r0),on(r1));
            // the material's outward normal at the step's middle, in (ρ, z): right of the walk
            let mid = (s.t[0]+s.t[1])/2.;
            let (q,dq) = (s.curve.point(mid),s.curve.tangent(mid));
            let d = { let l = f.dir_local(dq); [l[0],l[2]] };
            let sense = if s.forward() { 1. } else { -1. };
            let out = [d[1]*sense,-d[0]*sense];
            let [rq,zq] = rz(q);
            let (surface,normal,v_of): (Surface,[f64;2],Box<dyn Fn(f64) -> f64>) = match kinds[k] {
                Swept::Axis => continue,
                Swept::Disk => (Surface::Plane(Frame {o:f.at([0.,0.,z0]),..f}),[0.,1.],Box::new(|_| 0.)),
                Swept::Cylinder => { let c = s.curve.clone(); (Surface::Cylinder(f,r0),[1.,0.],Box::new(move |t| rz(c.point(t))[1])) }
                Swept::Cone => {
                    let a = ((r1-r0)/(z1-z0)).datan();
                    (Surface::Cone(Frame {o:f.at([0.,0.,z0]),..f},r0,a),[a.dcos(),-a.dsin()],
                        { let c = s.curve.clone(); Box::new(move |t| (rz(c.point(t))[1]-z0)/a.dcos()) })
                }
                Swept::Spline => {
                    // C(v) turned by u: in (ρ, z) its normal is the tangent turned clockwise
                    let l = d[0].dhypot(d[1]);
                    (Surface::Revolution(f,Arc::new(s.curve.clone())),[d[1]/l,-d[0]/l],Box::new(|t| t))
                }
                Swept::Sphere | Swept::Torus => {
                    let Curve::Circle(c,r) = s.curve.clone() else { unreachable!() };
                    let [rc,zc] = rz(c.o);
                    let big = if kinds[k] == Swept::Sphere { 0. } else { rc };
                    let surface = if kinds[k] == Swept::Sphere { Surface::Sphere(Frame {o:f.at([0.,0.,zc]),..f},r) }
                        else { Surface::Torus(Frame {o:f.at([0.,0.,zc]),..f},big,r) };
                    // v at the step's start, and which way it runs with the circle's parameter
                    let [ra,za] = rz(s.start());
                    let va = (za-zc).datan2(ra-big);
                    let dt = { let l = f.dir_local(s.curve.tangent(s.t[0])); [l[0],l[2]] };
                    let sigma = ((ra-big)*dt[1]-(za-zc)*dt[0]).signum();
                    let t0 = s.t[0];
                    // a sphere's v held to its poles: run a rounding past one, its chart turns over
                    let pole = if kinds[k] == Swept::Sphere { std::f64::consts::FRAC_PI_2 } else { f64::INFINITY };
                    (surface,[(rq-big)/r,(zq-zc)/r],Box::new(move |t| (va+sigma*(t-t0)).clamp(-pole,pole)))
                }
            };
            let reversed = out[0]*normal[0]+out[1]*normal[1] < 0.;
            let [ta,tb] = s.span();
            let mut l = Vec::new();
            if kinds[k] == Swept::Disk {
                if full {
                    // an annulus or a disk: the outer circle, the inner as a hole
                    let (outer,inner) = if r0 > r1 { (k,k1) } else { (k1,k) };
                    let rim = |i: usize,outer: bool| Coedge {edge:circles[i].unwrap(),reversed:(outer == reversed),pcurve:on_plane()};
                    let mut loops = vec![vec![rim(outer,true)]];
                    if let Some(_) = circles[inner] { loops.push(vec![rim(inner,false)]); }
                    b.face(Face {surface,reversed,loops,name:p.name(li,s.source).into()});
                    continue;
                }
                l.push(use_of(first[k].unwrap(),&s,true,on_plane()));
                if let Some(c) = circles[k1] { l.push(Coedge {edge:c,reversed:false,pcurve:on_plane()}); }
                l.push(use_of(last[k].unwrap(),&s,false,on_plane()));
                if let Some(c) = circles[k] { l.push(Coedge {edge:c,reversed:true,pcurve:on_plane()}); }
            } else {
                let (va,vb) = (v_of(ta),v_of(tb));
                let (vs,ve) = (v_of(s.t[0]),v_of(s.t[1]));
                let rim = |i: usize,v: f64,reversed: bool,b: &mut Editor| -> Coedge {
                    let pcurve = Pcurve::Line {a:[0.,v],b:[theta,v]};
                    match circles[i] {
                        Some(c) => Coedge {edge:c,reversed,pcurve},
                        None => Coedge {edge:b.edge(EdgeCurve::Degenerate,[0.,theta],[v0[i],v0[i]]),reversed,pcurve},
                    }
                };
                l.push(use_of(first[k].unwrap(),&s,true,Pcurve::Line {a:[0.,va],b:[0.,vb]}));
                l.push(rim(k1,ve,false,&mut b));
                l.push(use_of(last[k].unwrap(),&s,false,Pcurve::Line {a:[theta,va],b:[theta,vb]}));
                l.push(rim(k,vs,true,&mut b));
            }
            let ccw = b.loop_area(&Face {surface:surface.clone(),reversed,loops:vec![],name:Default::default()},&l) > 0.;
            if ccw == reversed { l = reverse_loop(l); }
            b.face(Face {surface,reversed,loops:vec![l],name:p.name(li,s.source).into()});
        }
        if !full {
            cap0.push((0..m).map(|k| use_of(first[k].unwrap(),&walk[k],true,on_plane())).collect::<Vec<_>>());
            cap1.push((0..m).rev().map(|k| use_of(last[k].unwrap(),&walk[k],false,on_plane())).collect::<Vec<_>>());
        }
    }
    if !full {
        b.face(Face {surface:Surface::Plane(Frame::new(origin,cross(x,z),x)),reversed:false,loops:cap0,name:"start".into()});
        let fx = turn.vector(x);
        b.face(Face {surface:Surface::Plane(Frame::new(origin,cross(fx,z),fx)),reversed:true,loops:cap1,name:"end".into()});
    }
    Ok(super::query::certify_shells(b.finish()))
}

/// **The tube a ball sweeps** (#238): the ball of radius `r` about `c` carried by the screw about the
/// line through `origin` along `axis` — a turn by `angle` and a step of `advance` along it (none, a
/// turn; no turn, a slide, #684 D) — is the points within `r` of the path its centre runs, and
/// those are the ball's disc square to the path carried along it (a point's nearest point on the
/// path inside it lies in the disc there) with the ball where the path starts and where it ends:
/// the disc turned (a torus's stretch, a whole torus past a whole turn), carried along the helix to
/// its own image there (`ruled`, a screw's `Blend`) or along the line (a cylinder), each end's
/// half ball beyond its disc united with it. Every face is named `name`. The caller's to know the
/// tube meets itself nowhere: the path's centre stands off the axis by more than `r`, and a helix
/// of more than a turn climbs more than `2 r` a turn.
pub fn canal(c: V,r: f64,origin: V,axis: V,angle: f64,advance: f64,name: &str) -> Result<Brep,KernelError> {
    let a = unit(axis);
    let radial = sub(c,add(origin,scale(a,dot(sub(c,origin),a))));
    // the centre's velocity at the start, square to the radial line
    let rate = add(scale(cross(a,radial),angle),scale(a,advance));
    // a centre that does not move sweeps the ball itself
    if norm(rate) <= 1e-12*r.max(1.) { return Ok(named(sphere(c,a,r)?,name)) }
    let t = unit(rate);
    // where the disc's circle starts, so where the tube's seams run: turned off the radial line by
    // an angle no design's symmetry gives (on it, the arc the seam's vertex sweeps lies in the plane
    // of the centre's path, which a face often does — a groove's floor's block top)
    let x = seam(t,if norm(radial) > 0. { unit(radial) } else { Frame::about(c,t).x });
    let w = poles(t,x);
    let disc = Profile {origin:c,normal:t,loops:vec![vec![ProfileEdge::Arc {frame:Frame::new(c,t,x),r,span:None}]],names:Vec::new()};
    if advance == 0. && angle.abs() >= TAU-1e-12 {
        return Ok(named(revolve(&disc,origin,a,TAU*angle.signum())?,name))
    }
    let end = screw(origin,a,angle,advance);
    let tube = if advance == 0. { revolve(&disc,origin,a,angle)? }
        else if angle == 0. { ruled(&disc,&disc.moved(&end),Carry::Line {delta:scale(a,advance)})? }
        else { ruled(&disc,&disc.moved(&end),Carry::Screw {center:origin,axis:a,angle,advance})? };
    ended(tube,half_ball(c,scale(t,-1.),w,r)?,half_ball(c,t,w,r)?.moved(&end),name)
}

/// **The tube a ball sweeps along a chain of screws** (#880 K1): the ball of radius `r` about `c`
/// carried by each of `links` in turn, taken up where the one before it leaves the centre and
/// heading the way it does. Each link's stretch is its own exact wall (`canal`: a cylinder along a
/// slide, a torus's stretch along a turn, a `Blend` along a helix) and two meet in the disc's circle
/// where one hands on to the next: the disc is carried from the first link to the last as it stands,
/// so that circle, its seam's point and all, is one curve of both, and the walls are sewn there with
/// the half ball beyond either end, or, where the chain comes back to its start (`chain_closes`), the
/// last to the first, with no end. Refused where a link does not take up the last's heading; the
/// caller's to know the tube meets itself nowhere.
pub fn canal_along(c: V,r: f64,links: &[Link],name: &str) -> Result<Brep,KernelError> {
    let radial = |k: &Link,c: V| { let a = unit(k.axis); sub(c,add(k.origin,scale(a,dot(sub(c,k.origin),a)))) };
    let rate = |k: &Link,c: V| { let a = unit(k.axis); add(scale(cross(a,radial(k,c)),k.angle),scale(a,k.advance)) };
    let first = links.first().ok_or_else(|| KernelError::failed("a chain of no links carries no ball"))?;
    // the seam off the path's plane, as one screw's: from the first link that bends the path, the
    // slides before it carrying the disc as it stands
    let (mut c,mut x) = (c,None);
    {
        let mut at = c;
        for k in links {
            let out = radial(k,at);
            if k.angle != 0. && norm(out) > 0. { x = Some(unit(out)); break }
            at = screw(k.origin,unit(k.axis),k.angle,k.advance).point(at);
        }
    }
    let mut t = unit(rate(first,c));
    let mut x = seam(t,x.unwrap_or_else(|| Frame::about(c,t).x));
    let round = chain_closes(c,r,links);
    let start = half_ball(c,scale(t,-1.),poles(t,x),r)?;
    let mut walls = Vec::new();
    for k in links {
        let went = rate(k,c);
        if !(norm(went) > 1e-12*r.max(1.)) || norm(sub(unit(went),t)) > HEADED {
            return Err(KernelError::failed(format!("a chain's link does not take up the heading of the one before it at {c:?}")))
        }
        let disc = Profile {origin:c,normal:t,loops:vec![vec![ProfileEdge::Arc {frame:Frame::new(c,t,x),r,span:None}]],names:Vec::new()};
        let (a,end) = (unit(k.axis),screw(k.origin,unit(k.axis),k.angle,k.advance));
        walls.push(if k.advance == 0. { revolve(&disc,k.origin,a,k.angle)? }
            else if k.angle == 0. { ruled(&disc,&disc.moved(&end),Carry::Line {delta:scale(a,k.advance)})? }
            else { ruled(&disc,&disc.moved(&end),Carry::Screw {center:k.origin,axis:a,angle:k.angle,advance:k.advance})? });
        (c,t,x) = (end.point(c),unit(end.vector(t)),unit(end.vector(x)));
    }
    joined(walls,if round { None } else { Some([start,half_ball(c,t,poles(t,x),r)?]) },name)
}

/// **Whether a chain of screws carrying a ball of radius `r` about `c` closes on itself** (#1752): it
/// leaves the centre where it took it up and the disc square to its path as it stood, so its last
/// wall ends in the circle its first begins in, the seam's point and all. A chain out of a plane
/// brings the disc back turned about its path: the circle is the same and its seam is not, and the
/// walls do not meet there, so it is no ring.
pub(crate) fn chain_closes(c: V,r: f64,links: &[Link]) -> bool {
    let ends = |p: V| links.iter().fold(p,|p,k| screw(k.origin,unit(k.axis),k.angle,k.advance).point(p));
    let tol = tolerance(norm(c)+r);
    !links.is_empty() && [[0.;3],[r,0.,0.],[0.,r,0.],[0.,0.,r]].iter().all(|&d| distance(ends(add(c,d)),add(c,d)) <= tol)
}

/// How far off the last link's heading a chain's next may set out, the two unit tangents' distance:
/// rounding.
pub(crate) const HEADED: f64 = 1e-9;

/// **The solid `p` sweeps screwed about the line through `origin` along `axis`**: turned by `angle`
/// about it and stepped `advance` along it, both together (a screw, neither none). Its faces are the
/// section where it starts and where it ends and each edge's sheet between them, its rails the
/// screw's iso-curves (`ruled`'s `Blend`s), exact. The caller's to know it meets itself nowhere: a
/// section square to the axis never does, a helix crossing each level once.
pub fn screwed(p: &Profile,origin: V,axis: V,angle: f64,advance: f64) -> Result<Brep,KernelError> {
    if angle == 0. || advance == 0. { return Err(KernelError::failed("a screw turns and steps both")) }
    let a = unit(axis);
    ruled(p,&p.moved(&screw(origin,a,angle,advance)),Carry::Screw {center:origin,axis:a,angle,advance})
}

/// **The solid `p` sweeps screwed about the line through `origin` along `axis` while it slides out
/// along a cone** (a tapered thread, a spiroid worm's): turned by `angle` about the axis, each of
/// its points carried `advance` along the axis and `advance · tan taper` away from it over that
/// turn, all at steady rates, so each runs a conical helix — `(ρ + g ψ) e^{iψ}` lifted by
/// `h + k ψ` at the turn `ψ`, `k` the advance a radian and `g = k tan taper`. `p` is one loop of
/// lines in a half-plane through the axis; it moves rigidly at each `ψ`, though no one motion
/// carries it (its radius grows as it turns), so its sweep is no screw's and no `Blend` of the
/// whole. Read side by side, exactly: a side along the cone's generator, `(g, k)` in the section's
/// `(ρ, h)`, sweeps a cone about the axis (a cylinder where there is no taper); any other side's
/// line, slid along itself by `g / Δρ` a radian as it goes, is screwed at a rise of its own,
/// `k − g Δh / Δρ` a radian — its sheet a `Blend` under that screw, the section's edge on it a
/// sheared stretch of the line (its corners' parameters straight lines in the sheet's). The
/// corners run conical helices (`trochoid::Trochoid` lifted); the start and the end are the
/// section in its half-plane. Every face is cut each half turn, so none of the cones' runs round
/// once. A side parallel to the axis where the section tapers would sweep a spiral's cylinder, and
/// is refused, as is a section of other curves or of holes. The caller's to know it meets itself
/// nowhere: a section narrower along the axis than the advance a turn never does.
pub fn tapered(p: &Profile,origin: V,axis: V,angle: f64,advance: f64,taper: f64) -> Result<Brep,KernelError> {
    use crate::trochoid::{Term,Trochoid};
    if !(angle != 0. && advance != 0. && angle.is_finite() && advance.is_finite()) {
        return Err(KernelError::failed("a tapered screw turns and steps both"))
    }
    if !(taper.abs() < 0.5*std::f64::consts::PI) { return Err(KernelError::failed("a tapered screw's cone is no cone")) }
    if p.loops.len() != 1 { return Err(KernelError::failed("a tapered screw's section is one loop, with no holes")) }
    let z = unit(axis);
    let n = unit(p.normal);
    let [walk] = &walks(p,&|q| { let l = Frame::about(p.origin,n).local(q); [l[0],l[1]] })?[..] else {
        return Err(KernelError::failed("a tapered screw's section is one loop, with no holes"))
    };
    if walk.iter().any(|s| !matches!(s.curve,Curve::Line {..})) {
        return Err(KernelError::failed("a tapered screw's section is of lines only"))
    }
    let m = walk.len();
    let tol = tolerance(p.size());
    // the section's half-plane: square to it the axis's normal, and the side it stands on
    let w0 = sub(walk[0].start(),origin);
    let e0 = unit(sub(w0,scale(z,dot(w0,z))));
    let e1 = cross(z,e0);
    if dot(n,z).abs() > 1e-9 || walk.iter().any(|s| dot(sub(s.start(),origin),e1).abs() > 1e3*tol) {
        return Err(KernelError::failed("a tapered screw's section lies in a plane through its axis"))
    }
    // each corner's (ρ, h)
    let section: Vec<[f64;2]> = walk.iter().map(|s| { let w = sub(s.start(),origin); [dot(w,e0),dot(w,z)] }).collect();
    if section.iter().any(|c| c[0] <= 1e3*tol) {
        return Err(KernelError::failed("a tapered screw's section stands off its axis, on one side"))
    }
    let k = advance/angle;
    let g = k*taper.dtan();
    let pieces = ((angle.abs()/std::f64::consts::PI).ceil() as usize).max(1);
    let psi: Vec<f64> = (0..=pieces).map(|j| angle*j as f64/pieces as f64).collect();
    let radial = |s: f64| { let (sn,cs) = s.dsin_cos(); add(scale(e0,cs),scale(e1,sn)) };
    let at = |s: f64,[r,h]: [f64;2]| add(origin,add(scale(radial(s),r+g*s),scale(z,h+k*s)));
    // the walk's sense about the section's normal, carried with it
    let sense = dot(n,e1);
    let mut b = Brep::editor();
    let vertices: Vec<Vec<VertexId>> = psi.iter().map(|&s| section.iter().map(|&c| b.vertex(at(s,c))).collect()).collect();
    // each station's section edges, corner i to i + 1; each piece's rails, from its lower ψ
    let lengths: Vec<f64> = (0..m).map(|i| distance(at(0.,section[i]),at(0.,section[(i+1)%m]))).collect();
    let sections: Vec<Vec<EdgeId>> = psi.iter().enumerate().map(|(j,&s)| (0..m).map(|i| {
        let (pa,pb) = (at(s,section[i]),at(s,section[(i+1)%m]));
        b.edge(EdgeCurve::Curve(Curve::Line {p:pa,d:unit(sub(pb,pa))}),[0.,lengths[i]],[vertices[j][i],vertices[j][(i+1)%m]])
    }).collect()).collect();
    let rising = angle > 0.;
    let frame = Frame::new(origin,z,e0);
    let rails: Vec<Vec<EdgeId>> = (0..pieces).map(|j| (0..m).map(|i| {
        let span = [psi[j].min(psi[j+1]),psi[j].max(psi[j+1])];
        let helix = Trochoid::of(frame,vec![Term {a:[section[i][0],0.],b:[g,0.],w:1.}],span,[section[i][1],k]);
        let ends = if rising { [vertices[j][i],vertices[j+1][i]] } else { [vertices[j+1][i],vertices[j][i]] };
        b.edge(EdgeCurve::Curve(helix.curve()),span,ends)
    }).collect()).collect();
    for i in 0..m {
        let i1 = (i+1)%m;
        let ([ra,ha],[rb,hb]) = (section[i],section[i1]);
        let (dr,dh) = ((rb-ra)/lengths[i],(hb-ha)/lengths[i]);
        let along_cone = (g*dh-k*dr).abs() <= 1e-12*(g.abs()+k.abs());
        if !along_cone && g != 0. && dr.abs() <= 1e-9 {
            return Err(KernelError::failed("a tapered screw's side parallel to its axis would sweep a spiral's cylinder"))
        }
        for j in 0..pieces {
            let (s0,s1) = (psi[j],psi[j+1]);
            let d = add(scale(radial(s0),dr),scale(z,dh));
            // the face's surface, and the parameters of corner `c` (0 at i, 1 at i + 1) at the
            // piece's start (`v` 0) or end (1)
            let (surface,uv): (Surface,Box<dyn Fn(usize,usize) -> Uv>) = if along_cone {
                // about the axis, its generator rising along the frame's z; its frame's x at the
                // piece's start, so its turn runs from 0
                let sigma = k.signum();
                let (r0,h0) = (ra+g*s0,ha+k*s0);
                let f = Frame::new(add(origin,scale(z,h0)),scale(z,sigma),radial(s0));
                let alpha = g.datan2(k.abs());
                let surface = if g == 0. { Surface::Cylinder(f,r0) } else { Surface::Cone(f,r0,alpha) };
                let ca = alpha.dcos();
                let section = section.clone();
                (surface,Box::new(move |c: usize,v: usize| {
                    let s = if v == 0 { s0 } else { s1 };
                    let h = section[if c == 0 { i } else { i1 }][1]+k*s;
                    [sigma*(s-s0),sigma*(h-h0)/ca]
                }))
            } else {
                let slide = if g == 0. { 0. } else { g/dr };
                let rise = k-slide*dh;
                let step = s1-s0;
                let (lo,hi) = ((slide*step).min(0.),(lengths[i]+slide*step).max(lengths[i]));
                let line = Curve::Line {p:at(s0,section[i]),d};
                let blend = Blend::of(line.clone(),[lo,hi],line,[lo,hi],Carry::Screw {center:origin,axis:z,angle:step,advance:rise*step},false);
                let length = lengths[i];
                (Surface::Defined(Frame::new(at(s0,section[i]),z,radial(s0)),crate::geom::DefinedSurface::new(blend)),
                    Box::new(move |c: usize,v: usize| [(c as f64*length+slide*step*v as f64-lo)/(hi-lo),v as f64]))
            };
            let pc = |x: (usize,usize),y: (usize,usize)| Pcurve::Line {a:uv(x.0,x.1),b:uv(y.0,y.1)};
            // a rail from the piece's start to its end, along its edge or against it
            let rail = |c: usize,up: bool| {
                let edge = rails[j][if c == 0 { i } else { i1 }];
                let pcurve = if rising { pc((c,0),(c,1)) } else { pc((c,1),(c,0)) };
                Coedge {edge,reversed:up != rising,pcurve}
            };
            let mut l = vec![
                Coedge {edge:sections[j][i],reversed:false,pcurve:pc((0,0),(1,0))},
                rail(1,true),
                Coedge {edge:sections[j+1][i],reversed:true,pcurve:pc((0,1),(1,1))},
                rail(0,false),
            ];
            // out of the section, square to its side in its half-plane: right of a walk
            // counter-clockwise about its normal
            let outward = cross(d,scale(cross(z,radial(s0)),sense));
            let [u0,v0] = uv(0,0);
            let [u1,_] = uv(1,0);
            let reversed = dot(surface.normal_raw([0.5*(u0+u1),v0]),outward) < 0.;
            let face = Face {surface,reversed,loops:vec![],name:p.name(0,walk[i].source).into()};
            let ccw = b.loop_area(&face,&l) > 0.;
            if ccw == reversed { l = reverse_loop(l); }
            b.face(Face {loops:vec![l],..face});
        }
    }
    // the section where it starts, its material ahead the way it turns, and where it ends
    for (j,name) in [(0,"start"),(pieces,"end")] {
        let normal = cross(z,radial(psi[j]));
        let ahead = if (j == 0) == rising { -1. } else { 1. };
        let plane = Frame::about(at(psi[j],section[0]),normal);
        let flat = |q: V| { let l = plane.local(q); [l[0],l[1]] };
        let surface = Surface::Plane(plane);
        let reversed = ahead < 0.;
        let mut l: Vec<Coedge> = (0..m).map(|i| Coedge {edge:sections[j][i],reversed:false,
            pcurve:Pcurve::Line {a:flat(at(psi[j],section[i])),b:flat(at(psi[j],section[(i+1)%m]))}}).collect();
        let face = Face {surface,reversed,loops:vec![],name:name.into()};
        let ccw = b.loop_area(&face,&l) > 0.;
        if ccw == reversed { l = reverse_loop(l); }
        b.face(Face {loops:vec![l],..face});
    }
    Ok(super::query::certify_shells(b.finish()))
}

/// **The solid `p` sweeps carried by `carry`** (#846): a screw's (`screwed`), a turn's — a screw of
/// no advance (`turned`) — or a slide's, a step along a line
/// crossing the profile's plane (`ruled`). Its faces are the section where it starts (`start`) and
/// where it ends (`end`) and each edge's sheet between them, named by the edge. The caller's to know
/// it meets itself nowhere: a section square to a screw's axis never does, nor one a slide crosses.
pub fn carried(p: &Profile,carry: Carry) -> Result<Brep,KernelError> {
    match carry {
        Carry::Line {delta} => {
            if dot(delta,unit(p.normal)).abs() <= 1e-12*norm(delta) { return Err(KernelError::failed("a slide along its profile's plane sweeps no volume")) }
            ruled(p,&p.moved(&Rigid {r:Rigid::identity().r,t:delta}),carry)
        }
        Carry::Screw {axis,angle,advance,..} if angle == 0. => carried(p,Carry::Line {delta:scale(unit(axis),advance)}),
        Carry::Screw {center,axis,angle,advance} if advance == 0. => turned(p,center,axis,angle),
        Carry::Screw {center,axis,angle,advance} => screwed(p,center,axis,angle,advance),
    }
}

/// How near square a turn's axis stands to a profile's normal, or along it, to be read as that.
const FLAT: f64 = 1e-9;

/// How far the curve `s` reaches along `out`, a linear function, where either end of it is within or
/// past `tol` of nothing: each stretch is read by its poles, which hold it, and halved until they
/// are all on one side or the stretch is as short as `tol`, so what is said to reach nothing does.
fn spline_reach(s: &BSpline,out: &dyn Fn(V) -> f64,tol: f64) -> [f64;2] {
    let mut reach = [f64::INFINITY,f64::NEG_INFINITY];
    let mut open = vec![s.clone()];
    while let Some(b) = open.pop() {
        let v: Vec<f64> = b.poles.iter().map(|&q| out(q)).collect();
        let (lo,hi) = v.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),&x| (l.min(x),h.max(x)));
        let ends = [v[0],v[v.len()-1]];
        // its ends are on the curve: they stand either side of nothing, or it is all on one side
        let settled = lo > tol || hi < -tol || ends[0].min(ends[1]) <= tol && ends[0].max(ends[1]) >= -tol || hi-lo <= tol;
        let [a,c] = b.domain();
        match settled {
            true => reach = [reach[0].min(lo),reach[1].max(hi)],
            false => { let m = 0.5*(a+c); open.push(b.segment([a,m])); open.push(b.segment([m,c])) }
        }
    }
    reach
}

/// **The solid `p` sweeps turned about the line through `origin` along `axis`** by `angle`, the line
/// in its plane or off it (#49 item 8): in it, `revolve`'s.
///
/// Off it, each circle about the axis meets the plane in two points or none, mirror images in the
/// plane through the axis square to the profile's; so a profile clear of that plane (`e` the way out
/// of it, in the profile's plane) is met by each circle once a turn, and its sweep meets itself
/// nowhere. One that crosses it is refused, and one that touches it, whose wall there leaves along
/// its own end; so is a plane square to the axis, which slides on itself.
/// Through part of a turn it is the profile's sheets carried (`ruled`, the screw of no
/// advance). Through a whole one it is the solid its meridian turns (`revolve`): each edge read in
/// `(ρ, z)`, a line that is level, or runs along the axis or toward it, a line there, any other the
/// hyperbola's stretch it turns into (`turned::Line`), and an arc a sharp circle's (`turned::Rim`).
fn turned(p: &Profile,origin: V,axis: V,angle: f64) -> Result<Brep,KernelError> {
    let (z,n) = (unit(axis),unit(p.normal));
    let tol = tolerance(p.size()+distance(origin,p.origin));
    if dot(n,z).abs() <= FLAT && dot(sub(origin,p.origin),n).abs() <= tol { return revolve(p,origin,axis,angle) }
    let square = cross(z,n);
    if norm(square) <= FLAT { return Err(KernelError::failed("a profile turned in its own plane sweeps no volume")) }
    let mut e = unit(square);
    let out = |q: V| dot(sub(q,origin),e);
    // how far each way out the profile comes
    let mut reach = [f64::INFINITY,f64::NEG_INFINITY];
    let mut take = |v: f64| { reach = [reach[0].min(v),reach[1].max(v)] };
    for edge in p.loops.iter().flatten() {
        match edge {
            ProfileEdge::Line {a,b} => { take(out(*a)); take(out(*b)) }
            ProfileEdge::Arc {frame,r,span} => {
                let [a,b] = span.unwrap_or([0.,TAU]);
                let [a,b] = [a.min(b),a.max(b)];
                let at = |w: f64| out(add(frame.o,add(scale(frame.x,r*w.dcos()),scale(frame.y,r*w.dsin()))));
                let top = dot(frame.y,e).datan2(dot(frame.x,e));
                for w in [top,top+std::f64::consts::PI] { let w = a+(w-a).rem_euclid(TAU); if w <= b { take(at(w)) } }
                take(at(a)); take(at(b));
            }
            ProfileEdge::Spline(s) => for v in spline_reach(s,&out,tol) { take(v) },
            ProfileEdge::Exact(c) => return Err(KernelError::failed(format!("a {} curve is not turned about a line off its plane",c.kind()))),
        }
    }
    if reach[0] <= tol && reach[1] >= -tol {
        return Err(KernelError::failed("a profile turned about a line off its plane stands clear of the plane \
            through the line square to its own, on one side of it: past it, its sweep meets itself"))
    }
    if angle.abs() < TAU-1e-12 {
        return ruled(p,&p.moved(&screw(origin,z,angle,0.)),Carry::Screw {center:origin,axis:z,angle,advance:0.})
    }
    if reach[1] < 0. { e = scale(e,-1.) }
    let f = Frame::new(origin,z,e);
    let meridian = |q: V| { let l = f.local(q); f.at([l[0].dhypot(l[1]),0.,l[2]]) };
    let edge = |x: &ProfileEdge| Ok(match x {
        ProfileEdge::Line {a,b} => {
            let (la,lb) = (f.local(*a),f.local(*b));
            let d = sub(lb,la);
            let along = norm(d);
            // level, along the axis, or in one plane with it: its image is a line
            let flat = d[2].abs() <= tol || d[0].dhypot(d[1]) <= tol || (la[0]*lb[1]-la[1]*lb[0]).abs() <= tol*along;
            if flat { ProfileEdge::Line {a:meridian(*a),b:meridian(*b)} }
            else { ProfileEdge::Exact(crate::turned::Turned::line(f,crate::turned::Line {a:la,b:lb}).curve()) }
        }
        ProfileEdge::Arc {frame,r,span} => {
            let rim = crate::turned::Rim {o:f.local(frame.o),x:f.dir_local(frame.x),y:f.dir_local(frame.y),r:*r};
            ProfileEdge::Exact(crate::turned::Turned::rim(f,rim,span.unwrap_or([0.,TAU])).curve())
        }
        _ => return Err(KernelError::failed("a spline is not turned whole about a line off its plane")),
    });
    let loops = p.loops.iter().map(|l| l.iter().map(edge).collect::<Result<Vec<_>,KernelError>>()).collect::<Result<Vec<_>,_>>()?;
    revolve(&Profile {origin,normal:f.y,loops,names:p.names.clone()},origin,z,TAU*angle.signum())
}

/// **The tube a ball sweeps along a path no closed form carries** (#684 D): `tube`, the solid a face
/// family of the ball's disc square to the path bounds (`family`: its one round wall, `loops`, and
/// the discs where it starts and ends), united with the half ball of radius `r` beyond each end
/// disc, as `canal`'s are: each ball's poles leaning off the path toward the wall's seam, which the
/// disc's first radius vector names. Every face is named `name`. The caller's to know the tube
/// meets itself nowhere.
pub fn capped(tube: Brep,loops: &[Vec<family::FamilyWall>],r: f64,name: &str) -> Result<Brep,KernelError> {
    let [walls] = loops else { return Err(KernelError::failed("a ball's tube is one round wall")) };
    let [wall] = &walls[..] else { return Err(KernelError::failed("a ball's tube is one round wall")) };
    let [first,..,last] = &wall.nodes[..] else { return Err(KernelError::failed("a ball's tube has no stations")) };
    // the half ball beyond an end disc, `out` along the path's tangent there (the disc turns
    // counter-clockwise about it): its centre, its tangent and its first radius vector, where the
    // wall's seam runs
    let half = |n: &[f64],out: f64| -> Result<Brep,KernelError> {
        if n.len() != 10 { return Err(KernelError::failed("a ball's tube's wall is no round")) }
        let v = |k: usize| [n[k],n[k+1],n[k+2]];
        let t = scale(unit(cross(v(3),v(6))),n[9].signum());
        half_ball(v(0),scale(t,out),poles(t,unit(v(3))),r)
    };
    ended(tube,half(first,-1.)?,half(last,1.)?,name)
}

/// Every face of `b` named `name`.
pub(crate) fn named(mut b: Brep,name: impl Into<crate::topo::FaceOrigin>) -> Brep {
    let origin = name.into();
    b.rename_faces(|_,n| *n = origin.clone());
    b
}

/// A ball's `tube` united with the half balls beyond its two ends, every face named `name`. Each
/// half ball's flat face is the tube's end disc there, so the three are sewn where those discs were,
/// the discs left out (`sew::sewn`): nothing is met in space — united by the Boolean, the tube's wall
/// was traced against each disc's plane, which a coil's later turns cross again and again.
fn ended(tube: Brep,start: Brep,end: Brep,name: &str) -> Result<Brep,KernelError> { joined(vec![tube],Some([start,end]),name) }

/// `ended`, the tube in stretches, each one's end disc the next one's start disc: every disc left
/// out, the stretches' walls sewn to each other where they were — and, with no half ball beyond its
/// `ends`, the last to the first.
fn joined(tubes: Vec<Brep>,ends: Option<[Brep;2]>,name: &str) -> Result<Brep,KernelError> {
    let tol = tolerance(tubes.iter().chain(ends.iter().flatten()).map(Brep::size).sum::<f64>());
    // (the tube's discs its caps, "start" and "end", as every sweep of a section names them; a half
    // ball's its one flat face)
    let walls = |b: Brep,disc: &dyn Fn(&Face) -> bool| named(b.filter_faces(|_,f| !disc(f)),name);
    let cap = |f: &Face| f.name == "start" || f.name == "end";
    let flat = |f: &Face| matches!(f.surface,Surface::Plane(..));
    let mut pieces: Vec<Brep> = tubes.into_iter().map(|t| walls(t,&cap)).collect();
    pieces.extend(ends.into_iter().flatten().map(|b| walls(b,&flat)));
    super::sew::sewn(&pieces,tol)
}

/// Where a ball's tube's seam runs, square to the path's unit tangent `t`: the unit `x0` square to
/// it turned about it by `SEAM`.
pub fn seam(t: V,x0: V) -> V {
    let (s,k) = SEAM.dsin_cos();
    add(scale(x0,k),scale(cross(t,x0),s))
}

/// The axis through a half ball's poles: leaning off the path's tangent `t` by `SEAM`, toward the
/// seam `x`.
fn poles(t: V,x: V) -> V {
    let (s,k) = SEAM.dsin_cos();
    add(scale(t,k),scale(x,s))
}

/// How far round from the radial line a ball's tube's seams run (radians): the golden angle's
/// fraction of a turn, which no symmetry of a design's makes.
pub(crate) const SEAM: f64 = 0.6180339887498949;

/// **The ball** of radius `r` about `c`: a half disc turned once about the diameter along `axis`,
/// its poles where `axis` meets the sphere and its seam the half circle through them on the side
/// `Frame::about(c, axis)`'s `x` points to. One face, bounded by its seam and a degenerate edge at
/// each pole. A plane through a pole is a meeting this kernel's Booleans do not split, so a caller
/// lays `axis` off the planes the ball will meet.
pub fn sphere(c: V,axis: V,r: f64) -> Result<Brep,KernelError> {
    if !(r > 0. && r.is_finite()) { return Err(KernelError::failed(format!("a sphere's radius must be positive, not {r}"))) }
    if !(norm(axis) > 0.) { return Err(KernelError::failed("a sphere's axis has no direction")) }
    ball(&Frame::about(c,axis),r)
}

/// The ball of radius `r` about `f`'s origin, its poles on `f.z` and its seam on `f.x`'s side.
pub(crate) fn ball(f: &Frame,r: f64) -> Result<Brep,KernelError> {
    let c = f.o;
    let arc = ProfileEdge::Arc {frame:Frame::new(c,f.y,f.z),r,span:Some([0.,std::f64::consts::PI])};
    let shut = ProfileEdge::Line {a:f.at([0.,0.,-r]),b:f.at([0.,0.,r])};
    revolve(&Profile {origin:c,normal:f.y,loops:vec![vec![arc,shut]],names:Vec::new()},c,f.z,TAU)
}

/// **The ellipsoid** about `c` of semi-axes `semi`, along the axes of `Frame::new(c, axis, x)`: the
/// first along `x` (made square to `axis`), the second along `axis × x`, the third along `axis`.
/// The unit ball on that frame stretched by the three (`affine::Affine::stretch`, `Brep::mapped`):
/// one face, the sphere's image, its poles where `axis` meets it, each a degenerate edge, and its
/// seam the half ellipse through them on the side `x` points to (a sphere where the three are
/// equal). As there, a plane through a pole is a meeting the Booleans do not split.
pub fn ellipsoid(c: V,axis: V,x: V,semi: [f64;3]) -> Result<Brep,KernelError> {
    if !semi.iter().all(|e| *e > 0. && e.is_finite()) {
        return Err(KernelError::failed(format!("an ellipsoid's semi-axes must be positive, not {semi:?}")))
    }
    if !(norm(axis) > 0.) { return Err(KernelError::failed("an ellipsoid's axis has no direction")) }
    if !(norm(cross(axis,x)) > 1e-12*norm(axis)*norm(x)) {
        return Err(KernelError::failed("an ellipsoid's first axis lies along its third"))
    }
    let f = Frame::new(c,axis,x);
    Ok(ball(&f,1.)?.mapped(&super::affine::Affine::stretch(&f,semi)?))
}

/// **The cone** on the line through `o` along `axis`: radius `r0` at `o` and `r1` a height `h` along
/// `axis` from it, its meridian turned once (OCCT's `MakeCone`). Either radius may be nothing, an
/// apex there; equal radii make a cylinder. Its side's seam lies in the half plane
/// `Frame::about(o, axis)`'s `x` points to.
pub fn cone(o: V,axis: V,r0: f64,r1: f64,h: f64) -> Result<Brep,KernelError> {
    if !(r0 >= 0. && r1 >= 0. && r0.is_finite() && r1.is_finite()) {
        return Err(KernelError::failed(format!("a cone's radii must be positive or nothing, not {r0} and {r1}")))
    }
    if !(r0.max(r1) > 0.) { return Err(KernelError::failed("a cone with no radius at either end has no volume")) }
    if !(h > 0. && h.is_finite()) { return Err(KernelError::failed(format!("a cone's height must be positive, not {h}"))) }
    if !(norm(axis) > 0.) { return Err(KernelError::failed("a cone's axis has no direction")) }
    let f = Frame::about(o,axis);
    // the meridian in the plane of the axis and `x`: down the axis, out along the base, up the
    // side, back along the top; an end of no radius is its apex, on the axis
    let mut corners = vec![o];
    if r0 > 0. { corners.push(f.at([r0,0.,0.])); }
    if r1 > 0. { corners.push(f.at([r1,0.,h])); }
    corners.push(f.at([0.,0.,h]));
    let n = corners.len();
    let edges = (0..n).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%n]}).collect();
    revolve(&Profile {origin:o,normal:f.y,loops:vec![edges],names:Vec::new()},o,f.z,TAU)
}

/// **The torus** about the line through `c` along `axis`: its tube's middle circle of radius
/// `major` about `c` square to `axis`, its tube of radius `minor` (OCCT's `MakeTorus`). A ring
/// torus only: `minor` under `major`, so the tube clears the axis. One face, its two seams the
/// tube's circle on the side `Frame::about(c, axis)`'s `x` points to and the outer equator.
pub fn torus(c: V,axis: V,major: f64,minor: f64) -> Result<Brep,KernelError> {
    if !(minor > 0. && minor.is_finite()) { return Err(KernelError::failed(format!("a torus's tube's radius must be positive, not {minor}"))) }
    if !(major > minor && major.is_finite()) {
        return Err(KernelError::failed(format!("a torus's middle radius {major} must exceed its tube's {minor}: the tube would cross the axis")))
    }
    if !(norm(axis) > 0.) { return Err(KernelError::failed("a torus's axis has no direction")) }
    let f = Frame::about(c,axis);
    let centre = f.at([major,0.,0.]);
    let section = ProfileEdge::Arc {frame:Frame::new(centre,f.y,f.x),r:minor,span:None};
    revolve(&Profile {origin:centre,normal:f.y,loops:vec![vec![section]],names:Vec::new()},c,f.z,TAU)
}

/// The half of the ball of radius `r` about `c` on the side the unit `n` points to: the ball turned
/// about the unit `w` kept beyond the plane through `c` square to `n`. `w` leans off `n` and off
/// that plane, so neither of the sphere's poles is on the disc's circle or on the line through the
/// centre along the path — which lies in the path's plane, as a face of the design often does,
/// and a plane through a pole is a meeting this kernel's Booleans do not split.
fn half_ball(c: V,n: V,w: V,r: f64) -> Result<Brep,KernelError> {
    kept(&sphere(c,w,r)?,c,n,0.)
}

/// The screw about the line through `c` along the unit `a`: a turn by `angle` and a step of `advance`
/// along it.
fn screw(c: V,a: V,angle: f64,advance: f64) -> Rigid {
    Rigid::turn(c,a,angle).then(&Rigid {r:Rigid::identity().r,t:scale(a,advance)})
}

/// The solid `start` sweeps to `end` as `carry` takes it, `end` the start's own image edge for
/// edge — its offset (a drafted prism's next section) or itself screwed (a canal's disc): every
/// point of a start edge joined to the point of the edge it became at the same fraction of its own
/// parameter (an arc's by angle), blended while carried (`Blend`). Two sections drawn apart are no
/// input: what a section becomes along a path is the face family's to say (#243 L3). Carried along
/// a line, edges that are coplanar lines join in a plane and coaxial circles and arcs in step in a
/// cone or a cylinder, and the rails between them are straight; everything else is a `Blend`, and
/// screwed about an axis the rails are its iso-curves.
fn ruled(start: &Profile,end: &Profile,carry: Carry) -> Result<Brep,KernelError> { ruled_by(start,end,carry,None) }

/// What a drafted piece's corner edges are: for loop `l`'s corner where its edge `source` starts,
/// the curve from the start section's corner to the end's over parameters 0 to 1, or none for the
/// line between them.
type Rails<'a> = &'a dyn Fn(usize,usize) -> Result<Option<Curve>,KernelError>;

/// `ruled`, its corners' rails given (a drafted prism's, `Moving::path`) where they are not lines:
/// then each side is a plane or a cone along the carry, joined to its neighbours along those
/// rails, its ends at whatever angles the end section's corners stand (refused otherwise).
fn ruled_by(start: &Profile,end: &Profile,carry: Carry,given: Option<Rails>) -> Result<Brep,KernelError> {
    let n = unit(start.normal);
    // what carries the end section back to the start, and the direction a line carries along
    let (back,line) = match carry {
        Carry::Line {delta} => (Rigid {r:Rigid::identity().r,t:scale(delta,-1.)},Some(unit(delta))),
        Carry::Screw {center,axis,angle,advance} => (screw(center,axis,-angle,-advance),None),
    };
    let tol = tolerance(start.size()+end.size()+norm(sub(end.origin,start.origin)));
    let drafting = given.is_some();
    let frame = Frame::about(start.origin,n);
    let starts = walks(start,&|q| { let l = frame.local(q); [l[0],l[1]] })?;
    let ends = walks(end,&|q| { let l = frame.local(back.point(q)); [l[0],l[1]] })?;
    if starts.len() != ends.len() { return Err(KernelError::failed("a swept section's image has another number of holes")) }
    let mut b = Brep::editor();
    let (mut start_loops,mut end_loops) = (Vec::new(),Vec::new());
    for (li,(sw,ew)) in starts.iter().zip(&ends).enumerate() {
        let m = sw.len();
        if ew.len() != m { return Err(KernelError::failed(format!("a swept section's loop {li} has {} edges and its image {}",m,ew.len()))) }
        // the image's steps in the start walk's order, each edge by the edge it is the image of
        // (a whole circle's image keeps its frame, so it starts where the circle does)
        let ew: Vec<Seg> = sw.iter().map(|s| ew.iter().find(|x| x.source == s.source).cloned()
            .ok_or_else(|| KernelError::failed("a swept section's image has lost an edge"))).collect::<Result<_,_>>()?;
        for k in 0..m {
            if distance(ew[k].end(),ew[(k+1)%m].start()) > 1e3*tol {
                return Err(KernelError::failed("a swept section's image does not run edge for edge with it"))
            }
        }
        let pv: Vec<VertexId> = sw.iter().map(|s| b.vertex(s.start())).collect();
        let qv: Vec<VertexId> = ew.iter().map(|s| b.vertex(s.start())).collect();
        let curve_edge = |b: &mut Editor,s: &Seg,v: &[VertexId],k: usize| {
            let ends = [v[k],v[(k+1)%m]];
            b.edge(EdgeCurve::Curve(s.curve.clone()),s.span(),if s.forward() { ends } else { [ends[1],ends[0]] })
        };
        let se: Vec<EdgeId> = (0..m).map(|k| curve_edge(&mut b,&sw[k],&pv,k)).collect();
        let ee: Vec<EdgeId> = (0..m).map(|k| curve_edge(&mut b,&ew[k],&qv,k)).collect();
        let blend = |k: usize| Blend::of(sw[k].curve.clone(),sw[k].t,ew[k].curve.moved(&back),ew[k].t,carry,m == 1 && matches!(sw[k].curve,Curve::Circle(..)) && matches!(ew[k].curve,Curve::Circle(..)));
        // the rails, each where an edge of the start section begins: straight along a line, the
        // blend's own iso-curve turned about an axis
        let rails: Vec<EdgeId> = (0..m).map(|k| -> Result<EdgeId,KernelError> {
            let (p,q) = (sw[k].start(),ew[k].start());
            if let Some(curve) = given.map(|rail| rail(li,sw[k].source)).transpose()?.flatten() {
                if distance(curve.point(0.),p) > 1e3*tol || distance(curve.point(1.),q) > 1e3*tol {
                    return Err(KernelError::failed("a drafted corner's edge does not run between its sections' corners"))
                }
                return Ok(b.edge(EdgeCurve::Curve(curve),[0.,1.],[pv[k],qv[k]]))
            }
            Ok(match line {
                Some(_) => b.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(sub(q,p))}),[0.,distance(p,q)],[pv[k],qv[k]]),
                None => b.edge(EdgeCurve::Curve(crate::blend::Iso::curve(Arc::new(blend(k)),0.)),[0.,1.],[pv[k],qv[k]]),
            })
        }).collect::<Result<_,_>>()?;
        for k in 0..m {
            let (a,z) = (&sw[k],&ew[k]);
            let k1 = (k+1)%m;
            // outward, in the section's plane: right of a walk counter-clockwise about n
            let mid = (a.t[0]+a.t[1])/2.;
            let outward = cross(a.along(mid),n);
            let analytic = line.and_then(|e| analytic_ruled(a,z,e,outward,tol,drafting));
            if drafting && analytic.is_none() { return Err(KernelError::failed("a drafted side is neither a plane nor a cone")) }
            let (surface,mut l) = match analytic {
                Some((surface,rim)) => {
                    let at = |p: V| surface.inverse(p);
                    // the face's parameters at each corner, the rails at the arc's start (u = 0) and end;
                    // the end section's arc read by its own angles in the same frame where its ends
                    // stand elsewhere (a drafted arc meeting a side at an angle)
                    let e = line.unwrap();
                    let way = dot(match &a.curve { Curve::Circle(f,_) => f.z,_ => e },e);
                    let turn = if rim { (a.t[1]-a.t[0])*way } else { 0. };
                    let corner = |p: V,u: f64| { let mut uv = at(p); if rim { uv[0] = u; } uv };
                    let (v0,v1) = if drafting { ((z.t[0]-a.t[0])*way,(z.t[1]-a.t[0])*way) } else { (0.,turn) };
                    let (u_p0,u_p1,u_q0,u_q1) = (corner(a.start(),0.),corner(a.end(),turn),corner(z.start(),v0),corner(z.end(),v1));
                    let pc = |x: Uv,y: Uv| Pcurve::Inverse {a:x,b:y};
                    let edge_uv = |s: &Seg,first: Uv,last: Uv| if s.forward() { pc(first,last) } else { pc(last,first) };
                    (surface,vec![
                        Coedge {edge:se[k],reversed:!a.forward(),pcurve:edge_uv(a,u_p0,u_p1)},
                        Coedge {edge:rails[k1],reversed:false,pcurve:pc(u_p1,u_q1)},
                        Coedge {edge:ee[k],reversed:z.forward(),pcurve:edge_uv(z,u_q0,u_q1)},
                        Coedge {edge:rails[k],reversed:true,pcurve:pc(u_p0,u_q0)},
                    ])
                }
                None => {
                    // S(u, v) with u along the walk: an edge runs u forward where it is walked forward
                    let along = |s: &Seg,v: f64| if s.forward() { Pcurve::Line {a:[0.,v],b:[1.,v]} } else { Pcurve::Line {a:[1.,v],b:[0.,v]} };
                    (Surface::Defined(frame,crate::geom::DefinedSurface::new(blend(k))),vec![
                        Coedge {edge:se[k],reversed:!a.forward(),pcurve:along(a,0.)},
                        Coedge {edge:rails[k1],reversed:false,pcurve:Pcurve::Line {a:[1.,0.],b:[1.,1.]}},
                        Coedge {edge:ee[k],reversed:z.forward(),pcurve:along(z,1.)},
                        Coedge {edge:rails[k],reversed:true,pcurve:Pcurve::Line {a:[0.,0.],b:[0.,1.]}},
                    ])
                }
            };
            let reversed = match &surface {
                Surface::Plane(_) => false,
                // u along the walk, so the walk's middle is u = ½
                Surface::Defined(..) => dot(surface.normal_raw([0.5,0.]),outward) < 0.,
                _ => dot(surface.normal_raw(surface.inverse(a.curve.point(mid))),outward) < 0.,
            };
            let face = Face {surface,reversed,loops:vec![],name:start.name(li,a.source).into()};
            let ccw = b.loop_area(&face,&l) > 0.;
            if ccw == reversed { l = reverse_loop(l); }
            b.face(Face {loops:vec![l],..face});
        }
        start_loops.push((0..m).map(|k| use_of(se[k],&sw[k],true,on_plane())).collect::<Vec<_>>());
        end_loops.push((0..m).map(|k| use_of(ee[k],&ew[k],true,on_plane())).collect::<Vec<_>>());
    }
    // the caps: the start's material the way the carry moves it, the end's behind it (that way
    // read at one of the section's corners, off any axis)
    let corner = starts[0][0].start();
    let forward = {
        let step = sub(carry.at(corner,1e-6),corner);
        if dot(n,step) < 0. { scale(n,-1.) } else { n }
    };
    let cap = |origin: V,normal: V,outward: V,loops: Vec<Vec<Coedge>>,name: &str,b: &Brep| {
        let surface = Surface::Plane(Frame::about(origin,normal));
        let reversed = dot(normal,outward) < 0.;
        let face = Face {surface,reversed,loops:vec![],name:name.into()};
        let loops = loops.into_iter().enumerate().map(|(li,l)| {
            let ccw = b.loop_area(&face,&l) > 0.;
            // the outer loop turns with the face's sense, its holes against it
            if (li == 0) != (ccw != reversed) { reverse_loop(l) } else { l }
        }).collect();
        Face {loops,..face}
    };
    let start_cap = cap(start.origin,n,scale(forward,-1.),start_loops,"start",b.as_brep());
    let end_cap = cap(end.origin,unit(end.normal),carry.dir(forward,1.),end_loops,"end",b.as_brep());
    b.face(start_cap);
    b.face(end_cap);
    Ok(super::query::certify_shells(b.finish()))
}

/// The analytic face joining a start edge to its end edge along the line `e`, where there is one
/// (and whether its parameters run round an axis): a plane for coplanar lines, a cone or cylinder
/// for coaxial circles and arcs in step.
fn analytic_ruled(a: &Seg,z: &Seg,e: V,outward: V,tol: f64,free: bool) -> Option<(Surface,bool)> {
    match (&a.curve,&z.curve) {
        (Curve::Line {..},Curve::Line {..}) => {
            let (p0,p1,q0,q1) = (a.start(),a.end(),z.start(),z.end());
            let mut normal = cross(sub(p1,p0),sub(q0,p0));
            if norm(normal) <= tol*tol { normal = cross(sub(p1,p0),sub(q1,p0)); }
            let normal = crate::util::space::normalised(normal)?;
            if dot(sub(q1,p0),normal).abs() > 1e3*tol || dot(sub(q0,p0),normal).abs() > 1e3*tol { return None }
            let normal = if dot(normal,outward) < 0. { scale(normal,-1.) } else { normal };
            Some((Surface::Plane(Frame::new(p0,normal,sub(p1,p0))),false))
        }
        (Curve::Circle(fa,ra),Curve::Circle(fb,rb)) => {
            // coaxial along the line they are carried along, and joined at the same angles
            let h = dot(sub(fb.o,fa.o),e);
            let off = norm(sub(sub(fb.o,fa.o),scale(e,h)));
            let radial = |p: V,c: V| { let d = sub(p,c); unit(sub(d,scale(e,dot(d,e)))) };
            let aligned = |sa: V,sz: V| norm(cross(radial(sa,fa.o),radial(sz,fb.o))) <= 1e-9
                && dot(radial(sa,fa.o),radial(sz,fb.o)) > 0.;
            let mid = (a.t[0]+a.t[1])/2.;
            // (where the rails are given, a drafted arc's ends may move round it: free)
            if norm(cross(fa.z,e)) > 1e-9 || norm(cross(fb.z,e)) > 1e-9 || off > 1e3*tol || h <= 0.
                || !free && (!aligned(a.start(),z.start()) || !aligned(a.end(),z.end())
                    || !aligned(a.curve.point(mid),z.curve.point((z.t[0]+z.t[1])/2.))) { return None }
            let f = Frame::new(fa.o,e,radial(a.start(),fa.o));
            Some((if (ra-rb).abs() <= tol { Surface::Cylinder(f,*ra) } else { Surface::Cone(f,*ra,((rb-ra)/h).datan()) },true))
        }
        _ => None,
    }
}

/// A sheet of several faces (#212): B-spline surfaces one after another along `u`, each face's
/// last iso-`u` curve the next one's first (each a segment of one net, `Net::segment`, at a shared
/// `v` domain), each named. The faces share those edges and their ends — the first's curve standing
/// for both — so a split by it never meets their seams; each face's sense is its net's own.
pub(crate) fn sheets<N: Into<crate::topo::FaceOrigin>>(nets: Vec<(crate::nurbs::Net,N)>) -> Result<Brep,KernelError> {
    let Some((first,_)) = nets.first() else { return Err(KernelError::failed("a sheet of no faces")) };
    let [_,[v0,v1]] = first.domain();
    let row = |net: &crate::nurbs::Net,i: usize| Curve::BSpline(Arc::new(net.row(i)));
    let column = |net: &crate::nurbs::Net,j: usize| Curve::BSpline(Arc::new(net.column(j)));
    let mut b = Brep::editor();
    let [u0,_] = first.domain()[0];
    // the first face's first iso-u edge and its ends
    let mut low = [b.vertex(first.point(u0,v0)),b.vertex(first.point(u0,v1))];
    let mut iso = b.edge(EdgeCurve::Curve(row(first,0)),[v0,v1],low);
    let line = |a: [f64;2],z: [f64;2]| Pcurve::Line {a,b:z};
    for (net,name) in nets {
        let [[u0,u1],[w0,w1]] = net.domain();
        if (w0-v0).abs() > 1e-12*(1.+v0.abs()) || (w1-v1).abs() > 1e-12*(1.+v1.abs()) {
            return Err(KernelError::failed("a sheet's faces must share their v domain"))
        }
        let (last_u,last_v) = (net.poles.len()-1,net.poles[0].len()-1);
        let high = [b.vertex(net.point(u1,v0)),b.vertex(net.point(u1,v1))];
        let e0 = b.edge(EdgeCurve::Curve(column(&net,0)),[u0,u1],[low[0],high[0]]);
        let e1 = b.edge(EdgeCurve::Curve(row(&net,last_u)),[v0,v1],high);
        let e2 = b.edge(EdgeCurve::Curve(column(&net,last_v)),[u0,u1],[low[1],high[1]]);
        let lp = vec![
            Coedge {edge:e0,reversed:false,pcurve:line([u0,v0],[u1,v0])},
            Coedge {edge:e1,reversed:false,pcurve:line([u1,v0],[u1,v1])},
            Coedge {edge:e2,reversed:true,pcurve:line([u0,v1],[u1,v1])},
            Coedge {edge:iso,reversed:true,pcurve:line([u0,v0],[u0,v1])},
        ];
        b.face(Face {surface:Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net)),reversed:false,loops:vec![lp],name:name.into()});
        (low,iso) = (high,e1);
    }
    Ok(b.finish())
}

/// **Sheets in bands** (the smooth road's walls parted where a curve's fold enters it, `swept::smooth`):
/// bands one after another along `v`, each of runs of nets one after another along `u` as
/// `sheets`' are — each run's faces sharing their iso-`u` edges, a band's runs apart — each net named
/// and tagged with what it carries on: a net tagged as one of the band before, whose first corner is
/// its own already or comes with it, shares that net's last iso-`v` edge as its first, and so the
/// two bands are one sheet across the instant between them; any other starts an edge of its own.
/// Every net's domain along `v` is its band's; each face's sense is its net's own. Two corners within
/// `meet` of each other at one instant, the last of a band's runs or the first of the next's and
/// the last before it, are one vertex: where two sheets apart till then come to one corner, and
/// where a net carrying on none opens between two that carry on theirs (nought for none).
pub(crate) fn banded(bands: Vec<Vec<Vec<(crate::nurbs::Net,String,usize)>>>,meet: f64) -> Result<Brep,KernelError> {
    let row = |net: &crate::nurbs::Net,i: usize| Curve::BSpline(Arc::new(net.row(i)));
    let column = |net: &crate::nurbs::Net,j: usize| Curve::BSpline(Arc::new(net.column(j)));
    let line = |a: [f64;2],z: [f64;2]| Pcurve::Line {a,b:z};
    let mut b = Brep::editor();
    // a corner at a band's start or end, another's there where they meet
    let corner = |b: &mut crate::topo::Editor,there: &std::collections::BTreeMap<usize,(EdgeId,[VertexId;2])>,p: V| -> VertexId {
        if meet > 0. { if let Some(&v) = there.values().flat_map(|x| &x.1).find(|&&v| distance(b[v].point(),p) <= meet) { return v } }
        b.vertex(p)
    };
    // each tag's last iso-v edge in the band before, and its two corners
    let mut tops: std::collections::BTreeMap<usize,(EdgeId,[VertexId;2])> = std::collections::BTreeMap::new();
    for band in bands {
        let mut next: std::collections::BTreeMap<usize,(EdgeId,[VertexId;2])> = std::collections::BTreeMap::new();
        for run in band {
            // the face before's iso-u edge at its last u, and its two corners
            let mut before: Option<(EdgeId,[VertexId;2])> = None;
            for (net,name,tag) in run {
                let [[u0,u1],[v0,v1]] = net.domain();
                let (last_u,last_v) = (net.poles.len()-1,net.poles[0].len()-1);
                let bottom = tops.get(&tag).copied().filter(|&(_,c)| before.is_none_or(|(_,r)| r[0] == c[0]));
                // (a first or last row whose poles are all one point, where a wall pinches: that point,
                // one vertex and a degenerate edge, as `grid_sheet` lays a pole)
                let size = net.poles.iter().flatten().map(|&q| distance(q,net.poles[0][0])).fold(0.,f64::max);
                let pinched = |j: usize| net.poles.iter().all(|r| distance(r[j],net.poles[0][j]) <= 1e-12*size.max(1e-300));
                let (p0,p1) = (pinched(0),pinched(last_v));
                let a = match (before,bottom) { (Some((_,r)),_) => r[0],(None,Some((_,c))) => c[0],_ => corner(&mut b,&tops,net.point(u0,v0)) };
                let c = match before { Some((_,r)) => r[1],None => corner(&mut b,&next,net.point(u0,v1)) };
                let bb = match bottom { Some((_,k)) => k[1],None if p0 => a,None => corner(&mut b,&tops,net.point(u1,v0)) };
                let d = if p1 { c } else { corner(&mut b,&next,net.point(u1,v1)) };
                let across = |j: usize| if if j == 0 { p0 } else { p1 } { EdgeCurve::Degenerate } else { EdgeCurve::Curve(column(&net,j)) };
                let e0 = match bottom { Some((e,_)) => e,None => { let x = across(0); b.edge(x,[u0,u1],[a,bb]) } };
                let iso = match before { Some((e,_)) => e,None => b.edge(EdgeCurve::Curve(row(&net,0)),[v0,v1],[a,c]) };
                let e1 = b.edge(EdgeCurve::Curve(row(&net,last_u)),[v0,v1],[bb,d]);
                let e2 = { let x = across(last_v); b.edge(x,[u0,u1],[c,d]) };
                let lp = vec![
                    Coedge {edge:e0,reversed:false,pcurve:line([u0,v0],[u1,v0])},
                    Coedge {edge:e1,reversed:false,pcurve:line([u1,v0],[u1,v1])},
                    Coedge {edge:e2,reversed:true,pcurve:line([u0,v1],[u1,v1])},
                    Coedge {edge:iso,reversed:true,pcurve:line([u0,v0],[u0,v1])},
                ];
                b.face(Face {surface:Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net)),reversed:false,loops:vec![lp],name:name.into()});
                next.insert(tag,(e2,[c,d]));
                before = Some((e1,[bb,d]));
            }
        }
        tops = next;
    }
    if b.faces().is_empty() { return Err(KernelError::failed("a sheet of no faces")) }
    Ok(b.finish())
}

/// A sheet of one net cut into a grid of faces (#684 N): at the parameters `us` along `u` and `vs`
/// along `v`, each from its domain's start to its end, the faces of a band between two of `us`
/// named by `names`. Each face is the net's segment there (`Net::segment`); neighbours share their
/// edges and corners, so a split by it never meets a seam. `closed`, each way: along `u`, the net's
/// last iso-`u` curve is its first, as a sheet along a characteristic that closes on itself is
/// (#684 W), and the last band closes on the first's edges, a tube; along `v`, its last iso-`v`
/// curve is its first, as a sheet revolved a whole turn is, and the last faces along `v` close on
/// the first's edges, a ring. An iso-`v` curve that collapses to a point — a row of poles all at
/// one place, a sphere's pole — is that point: one vertex, and a degenerate edge in each face it
/// bounds, as `sew::sewn` makes a pole.
pub fn grid_sheet(net: &crate::nurbs::Net,us: &[f64],vs: &[f64],names: &[String],closed: [bool;2]) -> Result<Brep,KernelError> {
    grid_sheet_from(net,us,vs,&names.iter().map(|n| vec![n.clone().into();vs.len().max(2)-1]).collect::<Vec<_>>(),closed)
}

/// `grid_sheet`, each face by its own whole origin (`names[i][j]`, band `i` between `vs[j]` and
/// `vs[j+1]`): every name it answers to, where it is laid by a face two members have flush.
pub(crate) fn grid_sheet_from(net: &crate::nurbs::Net,us: &[f64],vs: &[f64],names: &[Vec<crate::topo::FaceOrigin>],closed: [bool;2]) -> Result<Brep,KernelError> {
    let (nu,nv) = (us.len().saturating_sub(1),vs.len().saturating_sub(1));
    if nu == 0 || nv == 0 || names.len() != nu { return Err(KernelError::failed("a sheet's grid of faces must have a face each way, and a name a band")) }
    if (closed[0] && nu < 2) || (closed[1] && nv < 2) { return Err(KernelError::failed("a closed sheet must have two faces round")) }
    // each band cut along u once, then round along v
    let nets: Vec<Vec<crate::nurbs::Net>> = (0..nu).map(|i| {
        let band = net.segment([us[i],us[i+1]],[vs[0],vs[nv]]);
        (0..nv).map(|j| band.segment([us[i],us[i+1]],[vs[j],vs[j+1]])).collect()
    }).collect();
    let curve = |b: BSpline| EdgeCurve::Curve(Curve::BSpline(Arc::new(b)));
    // the corners, and the edges along u at each of the `mv` distinct v and along v at each of the
    // `mu` distinct u (a closed way's last its first)
    let (mu,mv) = (if closed[0] { nu } else { nu+1 },if closed[1] { nv } else { nv+1 });
    let mut b = Brep::editor();
    // each iso-`v` curve's poles over the whole of `u`, and whether they are all one point
    let iso_u = |i: usize,j: usize| if j < nv { nets[i][j].column(0) } else { let n = &nets[i][nv-1]; n.column(n.poles[0].len()-1) };
    // (the tolerance of the net's size, read as the farthest a pole stands from its first, twice)
    let tol = tolerance(2.*net.poles.iter().flatten().map(|&p| distance(p,net.poles[0][0])).fold(0.,f64::max));
    let pole: Vec<bool> = (0..mv).map(|j| {
        let at = net.point(us[0],vs[j]);
        (0..nu).all(|i| iso_u(i,j).poles.iter().all(|&q| distance(q,at) <= tol))
    }).collect();
    let corners: Vec<Vec<VertexId>> = {
        let mut corners = vec![vec![VertexId(0);mv];mu];
        for j in 0..mv { for i in 0..mu {
            corners[i][j] = if pole[j] && i > 0 { corners[0][j] } else { b.vertex(net.point(us[i],vs[j])) };
        } }
        corners
    };
    let along_u: Vec<Vec<EdgeId>> = (0..nu).map(|i| (0..mv).map(|j| {
        let ends = [corners[i][j],corners[(i+1)%mu][j]];
        if pole[j] { b.edge(EdgeCurve::Degenerate,[us[i],us[i+1]],ends) } else { b.edge(curve(iso_u(i,j)),[us[i],us[i+1]],ends) }
    }).collect()).collect();
    let along_v: Vec<Vec<EdgeId>> = (0..mu).map(|i| (0..nv).map(|j| {
        let iso = if i < nu { nets[i][j].row(0) } else { let n = &nets[nu-1][j]; n.row(n.poles.len()-1) };
        b.edge(curve(iso),[vs[j],vs[j+1]],[corners[i][j],corners[i][(j+1)%mv]])
    }).collect()).collect();
    let line = |a: [f64;2],z: [f64;2]| Pcurve::Line {a,b:z};
    for (i,band) in nets.into_iter().enumerate() { for (j,net) in band.into_iter().enumerate() {
        let ([u0,u1],[v0,v1]) = ([us[i],us[i+1]],[vs[j],vs[j+1]]);
        let lp = vec![
            Coedge {edge:along_u[i][j],reversed:false,pcurve:line([u0,v0],[u1,v0])},
            Coedge {edge:along_v[(i+1)%mu][j],reversed:false,pcurve:line([u1,v0],[u1,v1])},
            Coedge {edge:along_u[i][(j+1)%mv],reversed:true,pcurve:line([u0,v1],[u1,v1])},
            Coedge {edge:along_v[i][j],reversed:true,pcurve:line([u0,v0],[u0,v1])},
        ];
        b.face(Face {surface:Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net)),reversed:false,loops:vec![lp],
            name:names[i][j].clone()});
    } }
    Ok(b.finish())
}

/// A solid lofted along a plane's normal (#607): each loop of its section a ring of B-spline
/// surfaces one after another along `u` — each net's last iso-`u` curve the next one's first, as
/// `sheets` joins them, and the last's the first's — with `v` running along `n` from the plane at
/// ordinate `h[0]` about `origin` to the one at `h[1]`, every net's first and last rows of poles in
/// those planes; capped by those planes. The first loop is the outer one, walked with the material
/// on its left (counter-clockwise about `n`), the rest its holes (clockwise).
pub fn lofted(origin: V,n: V,h: [f64;2],loops: Vec<Vec<crate::nurbs::Net>>) -> Result<Brep,KernelError> {
    let n = unit(n);
    let plane = Frame::about(origin,n);
    let mut b = Brep::editor();
    let row = |net: &crate::nurbs::Net,i: usize| -> Curve { Curve::BSpline(Arc::new(BSpline::of(net.dv,net.vknots.clone(),net.poles[i].clone(),None,false))) };
    // (a rational net's column carries its weights: a vault's arc stays the arc its face is)
    let column = |net: &crate::nurbs::Net,j: usize| -> Curve { Curve::BSpline(Arc::new(BSpline::of(net.du,net.uknots.clone(),net.poles.iter().map(|r| r[j]).collect(),net.weights.as_ref().map(|w| w.iter().map(|r| r[j]).collect()),false))) };
    let line = |a: [f64;2],z: [f64;2]| Pcurve::Line {a,b:z};
    let (mut bottom_loops,mut top_loops) = (Vec::new(),Vec::new());
    for nets in &loops {
        let m = nets.len();
        if m == 0 { return Err(KernelError::failed("a lofted loop of no faces")) }
        for net in nets { net.check()?; }
        let [_,[v0,v1]] = nets[0].domain();
        let bv: Vec<VertexId> = nets.iter().map(|net| { let [[u0,_],_] = net.domain(); b.vertex(net.point(u0,v0)) }).collect();
        let tv: Vec<VertexId> = nets.iter().map(|net| { let [[u0,_],_] = net.domain(); b.vertex(net.point(u0,v1)) }).collect();
        // the rails, each net's first iso-u curve; the last's last is the first's first
        let rails: Vec<EdgeId> = (0..m).map(|k| b.edge(EdgeCurve::Curve(row(&nets[k],0)),[v0,v1],[bv[k],tv[k]])).collect();
        let mut bottom = Vec::new();
        let mut top = Vec::new();
        for k in 0..m {
            let net = &nets[k];
            let [[u0,u1],[w0,w1]] = net.domain();
            if (w0-v0).abs() > 1e-12*(1.+v0.abs()) || (w1-v1).abs() > 1e-12*(1.+v1.abs()) {
                return Err(KernelError::failed("a lofted loop's faces must share their v domain"))
            }
            let k1 = (k+1)%m;
            let last = net.poles[0].len()-1;
            let e0 = b.edge(EdgeCurve::Curve(column(net,0)),[u0,u1],[bv[k],bv[k1]]);
            let e2 = b.edge(EdgeCurve::Curve(column(net,last)),[u0,u1],[tv[k],tv[k1]]);
            bottom.push(e0); top.push(e2);
            let lp = vec![
                Coedge {edge:e0,reversed:false,pcurve:line([u0,v0],[u1,v0])},
                Coedge {edge:rails[k1],reversed:false,pcurve:line([u1,v0],[u1,v1])},
                Coedge {edge:e2,reversed:true,pcurve:line([u0,v1],[u1,v1])},
                Coedge {edge:rails[k],reversed:true,pcurve:line([u0,v0],[u0,v1])},
            ];
            b.face(Face {surface:Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net.clone())),reversed:false,
                loops:vec![lp],name:Default::default()});
        }
        bottom_loops.push((0..m).rev().map(|k| Coedge {edge:bottom[k],reversed:true,pcurve:on_plane()}).collect::<Vec<_>>());
        top_loops.push((0..m).map(|k| Coedge {edge:top[k],reversed:false,pcurve:on_plane()}).collect::<Vec<_>>());
    }
    let cap = |at: f64| Surface::Plane(Frame {o:add(plane.o,scale(n,at)),..plane});
    b.face(Face {surface:cap(h[0]),reversed:true,loops:bottom_loops,name:"far".into()});
    b.face(Face {surface:cap(h[1]),reversed:false,loops:top_loops,name:"near".into()});
    Ok(super::query::certify_shells(b.finish()))
}

/// A sheet: the whole of a B-spline surface as one face, bounded by its four boundary curves
/// (each its net's outermost row or column of poles, exactly), its sense the net's own.
pub fn sheet(net: crate::nurbs::Net) -> Result<Brep,KernelError> {
    net.check()?;
    let [[u0,u1],[v0,v1]] = net.domain();
    // a rational net's boundary rows and columns weighed as the net weighs them
    let row = |i: usize| Curve::BSpline(Arc::new(net.row(i)));
    let column = |j: usize| Curve::BSpline(Arc::new(net.column(j)));
    let (last_u,last_v) = (net.poles.len()-1,net.poles[0].len()-1);
    let mut b = Brep::editor();
    let corner = [net.point(u0,v0),net.point(u1,v0),net.point(u1,v1),net.point(u0,v1)];
    let vs: Vec<VertexId> = corner.iter().map(|&p| b.vertex(p)).collect();
    // the loop u0v0 → u1v0 → u1v1 → u0v1 → back, counter-clockwise in (u, v)
    let e0 = b.edge(EdgeCurve::Curve(column(0)),[u0,u1],[vs[0],vs[1]]);
    let e1 = b.edge(EdgeCurve::Curve(row(last_u)),[v0,v1],[vs[1],vs[2]]);
    let e2 = b.edge(EdgeCurve::Curve(column(last_v)),[u0,u1],[vs[3],vs[2]]);
    let e3 = b.edge(EdgeCurve::Curve(row(0)),[v0,v1],[vs[0],vs[3]]);
    let line = |a: [f64;2],z: [f64;2]| Pcurve::Line {a,b:z};
    let lp = vec![
        Coedge {edge:e0,reversed:false,pcurve:line([u0,v0],[u1,v0])},
        Coedge {edge:e1,reversed:false,pcurve:line([u1,v0],[u1,v1])},
        Coedge {edge:e2,reversed:true,pcurve:line([u0,v1],[u1,v1])},
        Coedge {edge:e3,reversed:true,pcurve:line([u0,v0],[u0,v1])},
    ];
    b.face(Face {surface:Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net)),reversed:false,loops:vec![lp],name:Default::default()});
    Ok(b.finish())
}

/// A face: the profile's region of its plane, alone, its material normal the profile's normal —
/// a sheet of one planar face, bounded by the profile's edges exactly, to be sewn to others
/// (`sew::sewn`) as a disc closes a cone's side.
pub fn face(p: &Profile) -> Result<Brep,KernelError> {
    let p = &*p.recognised();
    let n = unit(p.normal);
    if !n.iter().all(|x| x.is_finite()) { return Err(KernelError::failed("a face's profile has no normal")) }
    let plane = Frame::about(p.origin,n);
    let walks = walks(p,&|q| { let l = plane.local(q); [l[0],l[1]] })?;
    let mut b = Brep::editor();
    let mut loops = Vec::new();
    for walk in &walks {
        let m = walk.len();
        let vs: Vec<VertexId> = walk.iter().map(|s| b.vertex(s.start())).collect();
        loops.push((0..m).map(|k| {
            let s = &walk[k];
            let ends = [vs[k],vs[(k+1)%m]];
            let e = b.edge(EdgeCurve::Curve(s.curve.clone()),s.span(),if s.forward() { ends } else { [ends[1],ends[0]] });
            use_of(e,s,true,on_plane())
        }).collect::<Vec<_>>());
    }
    b.face(Face {surface:Surface::Plane(plane),reversed:false,loops,name:Default::default()});
    Ok(b.finish())
}

/// The box from `lo` to `hi`, its faces square to the world's axes.
pub fn block(lo: V,hi: V) -> Result<Brep,KernelError> {
    let at = |x: f64,y: f64| [x,y,lo[2]];
    let corners = [at(lo[0],lo[1]),at(hi[0],lo[1]),at(hi[0],hi[1]),at(lo[0],hi[1])];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect();
    prism(&Profile {origin:lo,normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()},0.,hi[2]-lo[2])
}

/// The square on the plane through `o` square to the unit `n`, `half` from `o` along each of its
/// frame's axes (`Frame::about`): a block's section.
pub fn square(o: V,n: V,half: f64) -> Profile {
    let f = Frame::about(o,n);
    let at = |x: f64,y: f64| f.at([x,y,0.]);
    let corners = [at(-half,-half),at(half,-half),at(half,half),at(-half,half)];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect();
    Profile {origin:o,normal:n,loops:vec![edges],names:Vec::new()}
}

/// The cylinder of radius `r` about the line through `o` along the unit `n`, from `o` to `depth`
/// along `n`, open at both ends: a sheet of `pieces` faces round it, each a stretch of the one
/// cylinder between two lines along it, its edges at the ends arcs (a prism of the disc's arcs, its
/// caps left off). A tool slid along its own axis sweeps one (#684 X).
pub fn tube(o: V,n: V,r: f64,depth: f64,pieces: usize) -> Result<Brep,KernelError> {
    if pieces < 2 { return Err(KernelError::failed("a tube must have two faces round")) }
    let frame = Frame::about(o,unit(n));
    let step = std::f64::consts::TAU/pieces as f64;
    let arcs = (0..pieces).map(|k| ProfileEdge::Arc {frame,r,span:Some([k as f64*step,(k+1) as f64*step])}).collect();
    let mut b = prism(&Profile {origin:o,normal:unit(n),loops:vec![arcs],names:Vec::new()},0.,depth)?.edit();
    // the prism's two caps are its last faces
    b.truncate_faces(pieces);
    Ok(b.finish())
}

/// The disc of radius `r` about `o` square to `n`: a cylinder's or a frustum's section.
pub fn disc(o: V,n: V,r: f64) -> Profile {
    Profile {origin:o,normal:n,loops:vec![vec![ProfileEdge::Arc {frame:Frame::about(o,n),r,span:None}]],names:Vec::new()}
}

/// The half disc of the ball of radius `r` about `f.o` in `f`'s plane, on the side of `f.y` its `x`
/// points to, shut along `f.y`: turned once about the line through `f.o` along `f.y`, the ball.
pub fn ball_section(f: &Frame,r: f64) -> Profile {
    let arc = ProfileEdge::Arc {frame:Frame::new(f.o,f.z,f.y),r,span:Some([0.,std::f64::consts::PI])};
    let shut = ProfileEdge::Line {a:f.at([0.,-r,0.]),b:f.at([0.,r,0.])};
    Profile {origin:f.o,normal:f.z,loops:vec![vec![arc,shut]],names:Vec::new()}
}

/// `piece` kept on the side `keep` (a unit normal) of the plane through `o`: in common with a block
/// standing on the plane under the piece's middle, reaching past the piece on every other side.
pub fn kept(piece: &Brep,o: V,keep: V,floor: f64) -> Result<Brep,KernelError> {
    let block = half_space_block(piece,o,keep)?;
    super::boolean::combined(piece,&block,super::boolean::Op::Common,floor)
}

/// `kept` with a ceiling on the Boolean's working tolerance. The block represents a
/// half-space, so its size must not dictate the accuracy of a fitted flat's trim.
pub(crate) fn kept_to(piece: &Brep,o: V,keep: V,ceiling: crate::tolerant::Tol) -> Result<Brep,KernelError> {
    let block = half_space_block(piece,o,keep)?;
    let tol = crate::tolerant::Tol::new(tolerance(piece.size().max(block.size())).min(ceiling.length()));
    super::boolean::combined_at(piece,None,&block,super::boolean::Op::Common,tol).map(|(out,_)| out)
}

/// A block whose only face reaching the piece is the cutting plane.
fn half_space_block(piece: &Brep,o: V,keep: V) -> Result<Brep,KernelError> {
    let (lo,hi) = piece.bounds();
    if !lo[0].is_finite() { return Err(KernelError::failed("a piece of nothing cut off at a plane")) }
    let middle = scale(add(lo,hi),0.5);
    let foot = sub(middle,scale(keep,dot(sub(middle,o),keep)));
    let size = 2.*distance(lo,hi)+distance(middle,foot);
    prism(&square(foot,keep,size),0.,size)
}

/// `piece` less what lies behind the plane through `o` (against `keep`, a unit normal) within
/// `reach` of `o`: a block standing on the plane, `reach` deep and as wide either way — a rolled
/// run cut short at the section of the corner at its end, the cell taking what lies between there
/// and the vertex, and nothing of the run elsewhere (a rim round a hole comes back past the plane).
pub fn cut_before(piece: &Brep,o: V,keep: V,reach: f64,floor: f64) -> Result<Brep,KernelError> {
    let block = prism(&square(o,keep,reach),-reach,0.)?;
    Ok(super::boolean::combined(piece,&block,super::boolean::Op::Cut,floor)?)
}

/// `piece` kept within (`inside`) or outside the solid a cylinder, a cone, a sphere or an affine
/// image of one bounds: in common with it, or less it, the cylinder or the cone long enough to reach
/// past the piece either way (a cone short of its apex).
pub fn kept_by_solid(piece: &Brep,surface: &Surface,inside: bool,floor: f64) -> Result<Brep,KernelError> {
    let op = if inside { super::boolean::Op::Common } else { super::boolean::Op::Cut };
    Ok(super::boolean::combined(piece,&bounded_by(piece.bounds(),surface)?,op,floor)?)
}

/// How far `x` stands off the sheet `s` along its unit normal `S_u × S_v` at its foot, signed: the
/// side of a surface no closed form bounds (`kept_by_sheet`).
pub(crate) fn sheet_side(s: &Surface,x: V) -> f64 {
    let (q,su,sv) = s.d1(s.inverse(x));
    dot(sub(x,q),unit(cross(su,sv)))
}

/// **`piece` kept on one side of a sheet** — the side `keep` (a sign) of its normal `S_u × S_v`
/// (`sheet_side`): split by the sheet's exact net (`Surface::sheet_net`) over the parameters the
/// piece's box reaches, grown by half its size either way (`boolean::split`), the face on the
/// sheet's own surface where their parameters are one (a spline swept along a line), a sheet's
/// offset by the net's sheet moved onto it, and the cells on that side united. Refused for a
/// surface with no such net.
pub fn kept_by_sheet(piece: &Brep,surface: &Surface,keep: f64,floor: f64) -> Result<Brep,KernelError> {
    let (lo,hi) = piece.bounds();
    if !lo[0].is_finite() { return Err(KernelError::failed("a piece of nothing cut off at a sheet")) }
    let (net,off) = surface.sheet_net().ok_or_else(|| KernelError::failed(format!("a {} cuts nothing off yet",surface.kind())))?;
    // the parameters the piece's box, grown, reaches: its corners' and its vertices' feet
    let grow = 0.5*distance(lo,hi);
    let corners = (0..8).map(|i: usize| [0,1,2].map(|k| if i>>k&1 == 1 { hi[k]+grow } else { lo[k]-grow }));
    let mut reach = [[f64::INFINITY,f64::NEG_INFINITY];2];
    for x in corners.chain(piece.vertices().iter().map(|v| v.p)) {
        let uv = surface.inverse(x);
        for k in 0..2 { reach[k] = [reach[k][0].min(uv[k]),reach[k][1].max(uv[k])]; }
    }
    let domain = net.domain();
    // (a foot on the patch's own edge stands for one past it, which the run on reaches: the whole
    // run on that way)
    let own = super::query::domain(surface);
    let span = |k: usize| {
        let w = 0.25*(reach[k][1]-reach[k][0]);
        let edge = |i: usize| own.is_some_and(|d| (reach[k][i]-d[k][i]).abs() <= 1e-9*(1.+d[k][i].abs()));
        [if edge(0) { domain[k][0] } else { (reach[k][0]-w).max(domain[k][0]) },
            if edge(1) { domain[k][1] } else { (reach[k][1]+w).min(domain[k][1]) }]
    };
    let mut sheet = super::sheet(net.segment(span(0),span(1)))?;
    if let Surface::Extrusion(..) = surface {
        let mut ed = sheet.edit();
        ed.set_face_surface(FaceId::new(0),surface.clone());
        sheet = ed.finish();
    }
    if off != 0. {
        let moved = sheet.faces()[0].surface.parallel(off,0.).and_then(super::geom::Offset::surface)
            .ok_or_else(|| KernelError::failed("a sheet's offset is no surface"))?;
        sheet = super::offset::moved_face(&sheet,moved,off);
    }
    let tol = tolerance(piece.size()).max(floor);
    let cells = super::boolean::split(piece,&sheet,tol)?;
    // each cell's side: its vertex farthest off the sheet
    let side = |c: &Brep| c.vertices().iter().map(|v| sheet_side(surface,v.p)).max_by(|a,b| a.abs().total_cmp(&b.abs())).unwrap_or(0.);
    let mut kept = cells.into_iter().filter(|c| side(c)*keep > 0.);
    let first = kept.next().ok_or_else(|| KernelError::failed("a piece cut off at a sheet keeps nothing"))?;
    kept.try_fold(first,|all,c| Ok(super::boolean::combined(&all,&c,super::boolean::Op::Union,floor)?))
}

/// The solid `surface` bounds, reaching past the box `(lo, hi)` either way where it is unbounded:
/// an affine image's the image of its preimage's, reaching past the box carried back.
fn bounded_by((lo,hi): super::geom::Box3,surface: &Surface) -> Result<Brep,KernelError> {
    if !lo[0].is_finite() { return Err(KernelError::failed("a piece of nothing cut off at a curved face")) }
    if let Surface::Affine(m) = surface { return Ok(bounded_by(super::geom::boxed(&m.back,(lo,hi)),&m.of)?.mapped(&m.map)) }
    let middle = scale(add(lo,hi),0.5);
    Ok(match *surface {
        Surface::Cylinder(f,radius) => {
            // the circle in the plane square to the axis through the piece's middle's foot
            let foot = add(f.o,scale(f.z,dot(sub(middle,f.o),f.z)));
            let reach = distance(lo,hi)+radius;
            prism(&disc(foot,f.z,radius),-reach,reach)?
        }
        Surface::Sphere(f,radius) => {
            // a half disc turned once about a line through the centre
            revolve(&ball_section(&f,radius),f.o,f.y,TAU)?
        }
        Surface::Cone(f,radius,half) => {
            // a frustum of the cone's solid over the heights along its axis the piece reaches, and
            // as far again either way, short of the apex: its section in a meridian turned once
            let slope = half.dtan();
            let corners = [lo,hi].into_iter().flat_map(|a| [lo,hi].into_iter().flat_map(move |b| [lo,hi].into_iter()
                .map(move |c| [a[0],b[1],c[2]])));
            let heights: Vec<f64> = corners.map(|p| dot(sub(p,f.o),f.z)).collect();
            let (h0,h1) = heights.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),&h| (a.min(h),b.max(h)));
            let span = h1-h0;
            let (mut from,mut to) = (h0-span,h1+span);
            let apex = if slope.abs() > 1e-12 { -radius/slope } else { f64::NAN };
            if slope > 1e-12 { from = from.max(apex+1e-6*span.max(1.)) }
            if slope < -1e-12 { to = to.min(apex-1e-6*span.max(1.)) }
            if !(to > from) { return Err(KernelError::failed("a piece kept within a cone it does not reach")) }
            let at = |rho: f64,h: f64| add(f.o,add(scale(f.x,rho),scale(f.z,h)));
            let (r0,r1) = (radius+slope*from,radius+slope*to);
            let pts = [at(0.,from),at(r0,from),at(r1,to),at(0.,to)];
            let edges = (0..4).map(|k| ProfileEdge::Line {a:pts[k],b:pts[(k+1)%4]}).collect();
            let section = Profile {origin:f.o,normal:f.y,loops:vec![edges],names:Vec::new()};
            revolve(&section,f.o,f.z,TAU)?
        }
        _ => return Err(KernelError::failed(format!("a piece kept within a {}",surface.kind()))),
    })
}

/// The same cubic as an edge of a profile this kernel sweeps (`build::ProfileEdge`), its poles lifted
/// into space (millimetres).
pub(crate) fn spline_edge(poles: &[(f64,f64)],knots: &[f64],lift: &dyn Fn((f64,f64)) -> [f64;3])
    -> Result<ProfileEdge,KernelError> {
    let b = crate::nurbs::BSpline::new(crate::cubic::DEGREE,knots.to_vec(),poles.iter().map(|&c| lift(c)).collect())
        .map_err(|m| m.saying(|m| format!("profile: {m}")))?;
    Ok(ProfileEdge::Spline(std::sync::Arc::new(b)))
}
