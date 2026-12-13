//! A finite screw clips each endpoint to one travel limit. The
//! generator therefore sweeps at most two strips, one stationary in
//! angle and one helical. Only the wall whose slope changes gets a
//! new edge. The root and stock cylinders span all the strips.
use super::*;
use crate::{Carry,Coedge,DefinedSurface,EdgeId,Editor,Face,VertexId};
use crate::blend::{Blend,Iso};
use std::sync::Arc;

fn reverse(mut path: Vec<Coedge>) -> Vec<Coedge> {
    path.reverse();
    for c in &mut path { c.reversed = !c.reversed }
    path
}

fn uv(edge: EdgeId,a: [f64;2],b: [f64;2]) -> Coedge {
    Coedge {edge,reversed:false,pcurve:Pcurve::Line {a,b}}
}

fn flat(edge: EdgeId) -> Coedge {
    Coedge {edge,reversed:false,pcurve:Pcurve::Inverse {a:[0.;2],b:[0.;2]}}
}

fn face(ed: &mut Editor,surface: Surface,reversed: bool,rim: Vec<Coedge>) {
    ed.face(Face {surface,reversed,loops:vec![rim],name:"".into()});
}

fn line(ed: &mut Editor,a: VertexId,b: VertexId) -> EdgeId {
    let p = ed[a].p;
    let d = sub(ed[b].p,p);
    ed.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(d)}),[0.,norm(d)],[a,b])
}

/// The ordered crest vertices include the travel switches and the
/// two places where the stock rim disappears or reappears. The
/// same edge IDs trim both walls, including their curved portions.
#[derive(Default)]
struct Crest {
    nodes: Vec<(f64,VertexId)>,
    edges: Vec<EdgeId>,
}

fn ruled(p: V,d: V,carry: Carry) -> Blend {
    let c = Curve::Line {p,d:unit(d)};
    let span = [0.,norm(d)];
    Blend::of(c.clone(),span,c,span,carry,false)
}

impl Crest {
    fn at(&self,z: f64) -> Option<VertexId> {
        self.nodes.iter().find(|n| n.0 == z).map(|n| n.1)
    }

    /// For a single pair of generators the rim closes exactly when
    /// the available turn reaches the undilated gap there. Between
    /// switches that turn is affine in height. In the closed region
    /// the crest follows either a common screw, a vertical line, or
    /// the analytic cut of the moving sheet by the stationary plane.
    fn trace(ed: &mut Editor,f: Frame,gap: &Gap,heights: &[f64],limits: &impl Fn(f64)->[f64;2],
        guard: f64) -> Option<Self> {
        let [[l],[r]] = gap.sides.each_ref().map(Vec::as_slice) else { return None };
        let critical = TAU-angle(f.z,l.b,r.b);
        let radius = norm(l.b);
        let residual = |z| { let [lo,hi] = limits(z); hi-lo-critical };
        let at = |z| add(f.o,scale(f.z,z));
        let turns = |z| limits(z).map(|t| Rigid::turn([0.;3],f.z,t));
        let mut nodes = Vec::new();
        let mut prev = None;
        for &z in heights {
            let h = residual(z);
            if h.abs()*radius <= guard { return None }
            if let Some((a,ha)) = prev {
                if (ha > 0.) != (h > 0.) {
                    let t = a+(z-a)*ha/(ha-h);
                    if !(a+guard < t && t < z-guard) { return None }
                    let rot = turns(t);
                    if distance(rot[0].vector(l.b),rot[1].vector(r.b)) > guard { return None }
                    nodes.push((t,ed.vertex(add(at(t),rot[0].vector(l.b)))));
                }
            }
            if h > 0. {
                let [lo,hi] = limits(z);
                let xs = gap.crossings(f.z,&turns(z),hi-lo,guard)?;
                let [p] = xs.as_slice() else { return None };
                nodes.push((z,ed.vertex(add(at(z),*p))));
            }
            prev = Some((z,h));
        }
        if nodes.len() < 2 { return None }
        let mut edges = Vec::new();
        for w in nodes.windows(2) {
            let [(a,p),(b,q)] = [w[0],w[1]];
            if b-a <= guard { return None }
            let (u,v) = (limits(a),limits(b));
            let (dl,dr) = (v[0]-u[0],v[1]-u[1]);
            let carry = |angle| Carry::Screw {center:at(a),axis:f.z,angle,advance:b-a};
            let curve = if dl == 0. && dr == 0. {
                edges.push(line(ed,p,q));
                continue
            } else if dl != 0. && dr != 0. {
                Iso::curve(Arc::new(ruled(ed[p].p,f.x,carry(dl))),0.)
            } else {
                let (i,moving,fixed,angle) = if dl == 0. { (1,r,l,dr) } else { (0,l,r,dl) };
                let rot = turns(a);
                let n = unit(cross(f.z,rot[1-i].vector(fixed.d)));
                // The determinant is sinusoidal in relative angle.
                // Equal strict signs in less than a half turn rule out a pole.
                let det = |z| dot(n,turns(z)[i].vector(moving.d));
                if angle.abs() >= TAU/2. || det(a)*det(b) < 1e-12 { return None }
                let h = dot(n,add(at(a),rot[1-i].vector(fixed.a)));
                let blend = ruled(add(at(a),rot[i].vector(moving.a)),
                    rot[i].vector(sub(moving.b,moving.a)),carry(angle));
                crate::blend::SheetCut::new(Arc::new(blend),n,h,vec![])?.curve()
            };
            edges.push(ed.edge(EdgeCurve::Curve(curve),[0.,1.],[p,q]));
        }
        Some(Self {nodes,edges})
    }
}

struct Wall {
    // In order of increasing height. Section edges point outwards.
    ends: [Vec<Coedge>;2],
    root: Vec<Coedge>,
    rim: [Vec<Coedge>;2],
}

struct Row {
    z: f64,
    phase: f64,
    vertices: Vec<VertexId>,
    edges: Vec<Coedge>,
}

/// One endpoint chain. Use its own lifted angle for the two
/// cylinder pcurves, even if the opposite chain changes slope first.
fn wall(ed: &mut Editor,f: Frame,chain: &[Piece],poses: &[[f64;2]],left: bool,
    shared: [Option<VertexId>;2],crest: &Crest) -> Wall {
    let at = |z| add(f.o,scale(f.z,z));
    let row = |ed: &mut Editor,k: usize| {
        let [z,phase] = poses[k];
        let rot = Rigid::turn([0.;3],f.z,phase);
        let vertex = |ed: &mut Editor,p| ed.vertex(add(at(z),rot.vector(p)));
        let common = if k == 0 { shared[0] } else if k+1 == poses.len() { shared[1] } else { None };
        let mut vertices = vec![common.unwrap_or_else(|| vertex(ed,chain[0].a))];
        for (j,p) in chain.iter().enumerate() {
            let tip = if j+1 == chain.len() { crest.at(z) } else { None };
            vertices.push(tip.unwrap_or_else(|| vertex(ed,p.b)));
        }
        let edges = vertices.windows(2).map(|w| flat(line(ed,w[0],w[1]))).collect();
        Row {z,phase,vertices,edges}
    };
    let n = chain.len();
    let offset = angle(f.z,f.x,chain[n-1].b) + if left { TAU } else { 0. };
    let mut a = row(ed,0);
    let bottom = a.edges.clone();
    let (mut root,mut rim) = (Vec::new(),[Vec::new(),Vec::new()]);
    for k in 1..poses.len() {
        let b = row(ed,k);
        let twist = b.phase-a.phase;
        let carry = Carry::Screw {center:at(a.z),axis:f.z,angle:twist,advance:b.z-a.z};
        let blend = |ed: &Editor,i: usize| {
            let d = Rigid::turn([0.;3],f.z,a.phase).vector(sub(chain[i].b,chain[i].a));
            ruled(ed[a.vertices[i]].p,d,carry)
        };
        let rail = |ed: &mut Editor,i: usize,p,q,span| {
            if twist == 0. { return line(ed,p,q) }
            let c = Iso::curve(Arc::new(blend(ed,i.min(n-1))),if i == n { 1. } else { 0. });
            ed.edge(EdgeCurve::Curve(c),span,[p,q])
        };
        let rails: Vec<_> = (0..n).map(|i|
            rail(ed,i,a.vertices[i],b.vertices[i],[0.,1.])).collect();
        root.push(uv(rails[0],[a.phase,a.z],[b.phase,b.z]));
        // Partition only the outer rail, leaving the entire generator
        // on one carrier even when its visible length changes.
        let mut outside = Vec::new();
        let mut prev = (a.z,a.vertices[n]);
        let t = |z| (z-a.z)/(b.z-a.z);
        let length = distance(chain[n-1].a,chain[n-1].b);
        let along = |ed: &Editor,z,p: VertexId| {
            let rot = Rigid::turn([0.;3],f.z,a.phase+twist*t(z));
            distance(ed[p].p,add(at(z),rot.vector(chain[n-1].a)))/length
        };
        for (z,q) in crest.nodes.iter().copied()
            .filter(|node| a.z < node.0 && node.0 < b.z).chain([(b.z,b.vertices[n])]) {
            let (h,p) = prev;
            let span = [t(h),t(z)];
            if let Some(index) = crest.nodes.windows(2).position(|w| w[0].0 == h && w[1].0 == z) {
                let pc = Pcurve::Inverse {a:[along(ed,h,p),t(h)],b:[along(ed,z,q),t(z)]};
                outside.push(Coedge {edge:crest.edges[index],reversed:false,pcurve:pc});
            } else {
                let e = rail(ed,n,p,q,span);
                let chart = |z| [a.phase+twist*t(z)+offset,z];
                let after = crest.nodes.last().is_some_and(|node| node.0 <= h);
                rim[usize::from(after)].push(uv(e,chart(h),chart(z)));
                outside.push(uv(e,[1.,t(h)],[1.,t(z)]));
            }
            prev = (z,q);
        }
        for i in 0..n {
            let last = i+1 == n;
            let ua = if last { along(ed,a.z,a.vertices[n]) } else { 1. };
            let ub = if last { along(ed,b.z,b.vertices[n]) } else { 1. };
            let mut path = vec![uv(a.edges[i].edge,[0.,0.],[ua,0.])];
            if last { path.extend(outside.iter().cloned()) }
            else { path.push(uv(rails[i+1],[1.,0.],[1.,1.])) }
            path.extend(reverse(vec![uv(rails[i],[0.,0.],[0.,1.]),uv(b.edges[i].edge,[0.,1.],[ub,1.])]));
            let surface = if twist == 0. {
                let p = ed[a.vertices[i]].p;
                let d = sub(ed[a.vertices[i+1]].p,p);
                for co in &mut path { co.pcurve = flat(co.edge).pcurve }
                Surface::Plane(Frame::new(p,cross(d,f.z),d))
            } else {
                Surface::Defined(f,DefinedSurface::new(blend(ed,i)))
            };
            face(ed,surface,left,if left { reverse(path) } else { path });
        }
        a = b;
    }
    Wall {ends:[bottom,a.edges],root,rim}
}

/// A boundary in height. Return the paths across the two cylinders
/// in increasing angle. At an internal stop the root ends at a point
/// and the remaining height of the stock is a full cylinder. Its seam
/// is used twice, one turn apart in the lifted chart.
fn cap(ed: &mut Editor,f: Frame,r: f64,length: f64,walls: &[Wall;2],top: bool)
    -> Option<(Vec<Coedge>,Vec<Coedge>)> {
    let k = usize::from(top);
    let ends = |c: &Coedge| {
        let Pcurve::Line {a,b} = c.pcurve else { unreachable!() };
        (ed[c.edge].v[k],[a,b][k])
    };
    let [(l,[lo,z]),(h,[hi,_])] = walls.each_ref().map(|w| {
        ends(&w.root[if top { w.root.len()-1 } else { 0 }])
    });
    let [p,q] = walls.each_ref().map(|w| ed[w.ends[k][w.ends[k].len()-1].edge].v[1]);
    let phase = |w: &Wall| {
        if p == q { return Some(0.) }
        let mut rails = w.rim.iter().flatten();
        Some(ends(if top { rails.next_back()? } else { rails.next()? }).1[0])
    };
    let (u,v) = (phase(&walls[0])?,phase(&walls[1])?);
    let at = |z| Frame {o:add(f.o,scale(f.z,z)),..f};
    let arc = |ed: &mut Editor,z,r,t,a,b| ed.edge(EdgeCurve::Curve(Curve::Circle(at(z),r)),t,[a,b]);
    let mut path = walls[0].ends[k].clone();
    let back = reverse(walls[1].ends[k].clone());
    let (root,rim) = if l == h {
        let e = arc(ed,z,r,[u,v+TAU],p,q);
        path.push(flat(e));
        path.extend(back);
        let end = if top { length } else { 0. };
        let pole = ed.vertex(add(ed[q].p,scale(f.z,end-z)));
        let seam = line(ed,q,pole);
        let circle = arc(ed,end,r,[v,v+TAU],pole,pole);
        let ring = vec![flat(circle)];
        face(ed,Surface::Plane(at(end)),!top,if top { ring } else { reverse(ring) });
        let mut run = vec![uv(seam,[v,z],[v,end]),uv(circle,[v,end],[v+TAU,end]),
            uv(seam,[v+TAU,z],[v+TAU,end]),uv(e,[u,z],[v+TAU,z])];
        run[2].reversed = true;
        run[3].reversed = true;
        (vec![],run)
    } else {
        let inner = norm(sub(ed[l].p,at(z).o));
        let a = arc(ed,z,inner,[lo,hi],l,h);
        let mut outer = Vec::new();
        if p != q {
            let b = arc(ed,z,r,[v,u],q,p);
            path.extend(reverse(vec![flat(b)]));
            outer.push(uv(b,[v,z],[u,z]));
        }
        path.extend(back);
        path.extend(reverse(vec![flat(a)]));
        (vec![uv(a,[lo,z],[hi,z])],outer)
    };
    face(ed,Surface::Plane(at(z)),top == (l == h),if top { reverse(path) } else { path });
    Some((root,rim))
}

pub(super) fn cut(frame: Frame,r: f64,length: f64,gap: &Gap,[a,b]: [f64;2],
    [x,y]: [f64;2],rate: f64,tol: f64) -> Option<Brep> {
    // At z, the viable axial displacements are [x,y] ∩ [z-b,z-a].
    let guard = 16.*tol;
    let (start,end) = ((x+a).max(0.),(y+b).min(length));
    if !(end-start > guard && (x+a).abs() > guard && (y+b-length).abs() > guard) { return None }
    let limits = |z: f64| {
        let u = rate * if z <= x+b { x } else { z-b };
        let v = rate * if z >= y+a { y } else { z-a };
        [u.min(v),u.max(v)]
    };
    let mut switches = [x+b,y+a];
    if rate < 0. { switches.swap(0,1) }
    let poses = [0,1].map(|i| {
        let row = |z| [z,limits(z)[i]];
        let mut out = vec![row(start)];
        if start < switches[i] && switches[i] < end { out.push(row(switches[i])) }
        out.push(row(end));
        out
    });
    // The widest window dominates all others. If the gap can close
    // here the crest moves in radius during entry or exit.
    let inner = norm(gap.root());
    if inner <= guard { return None }
    let mut width: f64 = 0.;
    for rows in &poses {
        for &[z,t] in rows {
            let [lo,hi] = limits(z);
            if !(256.*f64::EPSILON*r*(1.+t.abs()) < tol) { return None }
            if (z == 0. || z == length) && (hi-lo)*inner <= guard { return None }
            width = width.max(hi-lo);
        }
        if rows.windows(2).any(|w| w[1][0]-w[0][0] < guard) { return None }
    }
    if !(width*inner > guard && (TAU-width)*inner > guard) { return None }
    let turn = [Rigid::identity(),Rigid::turn([0.;3],frame.z,width)];
    let f = Frame::new(frame.o,frame.z,gap.root());
    let mut ed = Brep::editor();
    let crest = if gap.crossings(frame.z,&turn,width,guard)?.is_empty() {
        Crest::default()
    } else {
        let mut heights = vec![start,end];
        heights.extend(switches.into_iter().filter(|&z| start < z && z < end));
        heights.sort_by(f64::total_cmp);
        heights.dedup();
        Crest::trace(&mut ed,f,gap,&heights,&limits,guard)?
    };
    let shared = [start,end].map(|z| {
        if z == 0. || z == length { return None }
        let p = Rigid::turn([0.;3],f.z,limits(z)[0]).vector(gap.root());
        Some(ed.vertex(add(add(f.o,scale(f.z,z)),p)))
    });
    let walls = [0,1].map(|i| wall(&mut ed,f,&gap.sides[i],&poses[i],i == 0,shared,&crest));
    let (mut root,mut rim) = cap(&mut ed,f,r,length,&walls,false)?;
    let (upper,outer) = cap(&mut ed,f,r,length,&walls,true)?;
    root.extend(walls[1].root.clone());
    root.extend(reverse(upper));
    root.extend(reverse(walls[0].root.clone()));
    face(&mut ed,Surface::Cylinder(f,inner),false,root);
    let mut top = reverse(outer);
    for i in 0..=usize::from(!crest.nodes.is_empty()) {
        rim.extend(walls[0].rim[i].clone());
        if i == 1 || crest.nodes.is_empty() { rim.append(&mut top) }
        rim.extend(reverse(walls[1].rim[i].clone()));
        if !rim.is_empty() { face(&mut ed,Surface::Cylinder(f,r),false,std::mem::take(&mut rim)) }
    }
    ed.measure_tolerances();
    ed.certify_single_shell().ok()?;
    ed.finish_checked(tol).ok()
}
