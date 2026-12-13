//! Clip each angular gap on its (radius, height) domain. Between
//! generator changes and travel switches the residual is monotone
//! in radius and affine in height. Each cell therefore has at most
//! one crest segment. Only edges between different carriers survive.
use super::*;
use crate::{Carry,Coedge,DefinedSurface,EdgeId,Editor,Face,VertexId};
use crate::blend::{Blend,Iso,SheetCut};
use std::collections::BTreeMap;
use std::sync::Arc;

fn line(ed: &mut Editor,a: VertexId,b: VertexId) -> EdgeId {
    let p = ed[a].p;
    let d = sub(ed[b].p,p);
    ed.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(d)}),[0.,norm(d)],[a,b])
}

fn ruled(p: V,d: V,carry: Carry) -> Blend {
    let c = Curve::Line {p,d:unit(d)};
    let span = [0.,norm(d)];
    Blend::of(c.clone(),span,c,span,carry,false)
}

fn uv(edge: EdgeId,a: [f64;2],b: [f64;2],reversed: bool) -> Coedge {
    Coedge {edge,reversed,pcurve:Pcurve::Line {a,b}}
}

fn flat(edge: EdgeId,reversed: bool) -> Coedge {
    Coedge {edge,reversed,pcurve:Pcurve::Inverse {a:[0.;2],b:[0.;2]}}
}

/// A carrier can have several disjoint patches. Walk them by exact
/// vertex identity. Keep a cylinder seam and its return in a single
/// run so there is no choice of successor at the periodic pole.
#[derive(Default)]
struct Paths(Vec<Vec<Coedge>>);

impl Paths {
    fn push(&mut self,c: Coedge) { self.0.push(vec![c]) }

    fn finish(self,ed: &mut Editor,surface: Surface,reversed: bool) -> Option<()> {
        let mut next = BTreeMap::new();
        for path in self.0 {
            let c = path.first()?;
            let start = ed[c.edge].v[usize::from(c.reversed)];
            if next.insert(start,path).is_some() { return None }
        }
        while let Some((start,mut path)) = next.pop_first() {
            loop {
                let c = path.last()?;
                let end = ed[c.edge].v[usize::from(!c.reversed)];
                if end == start { break }
                path.append(&mut next.remove(&end)?);
            }
            ed.face(Face {surface:surface.clone(),reversed,loops:vec![path],name:"".into()});
        }
        Some(())
    }
}

#[derive(Clone,Copy)]
struct Level { z: f64,phase: [f64;2] }

impl Level {
    fn width(self) -> f64 { self.phase[1]-self.phase[0] }
    fn origin(self,f: Frame) -> V { add(f.o,scale(f.z,self.z)) }
    fn rotate(self,f: Frame,k: usize,p: V) -> V { Rigid::turn([0.;3],f.z,self.phase[k]).vector(p) }
    fn point(self,f: Frame,k: usize,p: V) -> V { add(self.origin(f),self.rotate(f,k,p)) }
}

/// An event has one vertex per endpoint, or a single vertex shared
/// by both endpoints of a closing gap.
#[derive(Clone,Copy)]
struct Node { level: Level,v: [VertexId;2],residual: f64 }

impl Node {
    fn joint(ed: &mut Editor,level: Level,p: V) -> Self {
        Self {level,v:[ed.vertex(p);2],residual:0.}
    }
}

type Span = Option<[Node;2]>;

/// Clip a grid edge, oriented toward increasing radius or height.
/// A zero endpoint occurs at the birth of a split at a travel stop.
fn clip(a: Node,b: Node,meet: impl FnOnce()->Option<Node>) -> Option<Span> {
    match (a.residual > 0.,b.residual > 0.) {
        (true,true) => Some(Some([a,b])),
        (false,false) => Some(None),
        (true,false) => Some(Some([a,if b.residual == 0. { b } else { meet()? }])),
        (false,true) => Some(Some([if a.residual == 0. { a } else { meet()? },b])),
    }
}

/// The missing part of a cell perimeter is its crest. Walk the
/// remaining sides CCW in (r,z), returning the oriented closing edge.
fn closure(sides: [Span;4]) -> Option<Span> {
    let mut loose = None;
    let mut first = None;
    let mut last: Option<Node> = None;
    for (i,span) in sides.into_iter().enumerate() {
        let Some(pair) = span else { continue };
        let [a,b] = if i < 2 { pair } else { [pair[1],pair[0]] };
        if let Some(p) = last {
            if p.v != a.v && loose.replace([p,a]).is_some() { return None }
        } else { first = Some(a) }
        last = Some(b);
    }
    if let (Some(p),Some(q)) = (last,first) {
        if p.v != q.v && loose.replace([p,q]).is_some() { return None }
    }
    Some(loose)
}

fn rail(ed: &mut Editor,f: Frame,k: usize,[a,b]: [Node;2]) -> EdgeId {
    let twist = b.level.phase[k]-a.level.phase[k];
    let (p,q) = (a.v[k],b.v[k]);
    if twist == 0. { return line(ed,p,q) }
    let carry = Carry::Screw {center:a.level.origin(f),axis:f.z,angle:twist,advance:b.level.z-a.level.z};
    let c = Iso::curve(Arc::new(ruled(ed[p].p,f.x,carry)),0.);
    ed.edge(EdgeCurve::Curve(c),[0.,1.],[p,q])
}

/// Across a ramp one wall is fixed and one moves. At a split born
/// on a straight edge they initially hold the same ruling. SheetCut
/// evaluates the removable singularity using that ruling explicitly.
fn crest(ed: &mut Editor,f: Frame,pieces: [Piece;2],[a,b]: [Node;2]) -> Option<EdgeId> {
    if a.v[0] != a.v[1] || b.v[0] != b.v[1] { return None }
    let (s,t) = (a.level,b.level);
    let delta = [0,1].map(|i| t.phase[i]-s.phase[i]);
    if (delta[0] == 0.) == (delta[1] == 0.) { return Some(rail(ed,f,0,[a,b])) }
    let i = usize::from(delta[0] == 0.);
    let (moving,fixed) = (pieces[i],pieces[1-i]);
    let n = unit(cross(f.z,s.rotate(f,1-i,fixed.d)));
    let h = dot(n,s.point(f,1-i,fixed.a));
    // The determinant is sinusoidal. Strictly equal signs less than
    // half a turn apart exclude a pole between the two endpoints.
    if delta[i].abs() >= TAU/2. { return None }
    let det = |l: Level| dot(n,l.rotate(f,i,moving.d));
    let mut held = Vec::new();
    if det(s)*det(t) < 1e-12 {
        if norm(cross(moving.d,fixed.d)) > 1e-12 || moving.a != fixed.a { return None }
        if s.width() == 0. { held.push(0.) }
        else if t.width() == 0. { held.push(1.) }
        else { return None }
    }
    let carry = Carry::Screw {center:s.origin(f),axis:f.z,angle:delta[i],advance:t.z-s.z};
    let blend = ruled(s.point(f,i,moving.a),s.rotate(f,i,sub(moving.b,moving.a)),carry);
    let curve = SheetCut::new(Arc::new(blend),n,h,held)?.curve();
    Some(ed.edge(EdgeCurve::Curve(curve),[0.,1.],[a.v[0],b.v[0]]))
}

/// One generator over one of its two motion branches. The visible
/// height interval at each radius touches the same end of this branch
/// (the window width is monotone there). Each loop bounds a patch.
struct Wall { piece: Piece,range: [Level;2],paths: Paths }

impl Wall {
    fn edge(&mut self,ed: &Editor,f: Frame,k: usize,e: EdgeId,[a,b]: [Node;2],rev: bool,cut: bool) {
        let [s,t] = self.range;
        let reversed = rev != (k == 0);
        let co = if s.phase[k] == t.phase[k] { flat(e,reversed) } else {
            let along = |p: Node| {
                let u = distance(ed[p.v[k]].p,p.level.point(f,k,self.piece.a))/distance(self.piece.a,self.piece.b);
                [u,(p.level.z-s.z)/(t.z-s.z)]
            };
            let (a,b) = (along(a),along(b));
            if cut { Coedge {edge:e,reversed,pcurve:Pcurve::Inverse {a,b}} }
            else { uv(e,a,b,reversed) }
        };
        self.paths.push(co);
    }

    fn finish(self,ed: &mut Editor,f: Frame,k: usize) -> Option<()> {
        let [s,t] = self.range;
        let p = s.point(f,k,self.piece.a);
        let d = s.rotate(f,k,sub(self.piece.b,self.piece.a));
        let angle = t.phase[k]-s.phase[k];
        let surface = if angle == 0. {
            Surface::Plane(Frame::new(p,cross(d,f.z),d))
        } else {
            let carry = Carry::Screw {center:s.origin(f),axis:f.z,angle,advance:t.z-s.z};
            Surface::Defined(f,DefinedSurface::new(ruled(p,d,carry)))
        };
        self.paths.finish(ed,surface,k == 0)
    }
}

/// The stops collect all the gaps in one plane. The stock rim is
/// parameterised on a common angular lift for all of them.
#[derive(Default)]
struct Boundary {
    root: Paths,
    rim: Paths,
    tips: [Option<([VertexId;2],[f64;2])>;2],
}

struct Grid<'a> {
    f: Frame,
    levels: &'a [Level],
    switches: [f64;2],
    guard: f64,
}

impl Grid<'_> {
    fn corner(&self,ed: &mut Editor,level: Level,points: [V;2],first: bool,wrap: bool) -> Option<Node> {
        let [l,r] = points;
        let p = level.point(self.f,0,l);
        let residual = (if wrap { TAU } else { 0. }) - angle(self.f.z,l,r) - level.width();
        if first && level.width() == 0. {
            return Some(Node {level,v:[ed.vertex(p);2],residual:if wrap { TAU } else { 0. }})
        }
        if residual.abs()*norm(l) <= self.guard { return None }
        Some(Node {level,v:[ed.vertex(p),ed.vertex(level.point(self.f,1,r))],residual})
    }

    fn build(&self,ed: &mut Editor,gap: &Gap,ends: &mut [Paths;2]) -> Option<Boundary> {
        let (f,levels,guard) = (self.f,self.levels,self.guard);
        let mut out = Boundary::default();
        // Overlay the two sets of corner radii, keeping the original
        // generator indices so a change on one wall never splits the other.
        let mut radii = vec![norm(gap.root())];
        radii.extend(gap.sides.iter().flatten().map(|p| norm(p.b)));
        radii.sort_by(f64::total_cmp);
        radii.dedup_by(|a,b| (*a-*b).abs() <= guard*1e-6);
        if radii.len() < 2 { return None }
        let (n,m) = (radii.len()-1,levels.len()-1);
        let mut pairs = Vec::new();
        let mut idx = [0,0];
        for w in radii.windows(2) {
            if w[1]-w[0] <= guard { return None }
            for k in 0..2 {
                let side = &gap.sides[k];
                if norm(side.get(idx[k])?.b) < w[1]-guard*1e-6 { idx[k] += 1 }
                let piece = side.get(idx[k])?;
                if norm(piece.a) > w[0]+guard*1e-6 || norm(piece.b) < w[1]-guard*1e-6 { return None }
            }
            pairs.push(idx);
        }
        let pieces = |i: usize| [0,1].map(|k| gap.sides[k][pairs[i][k]]);
        let mut walls = BTreeMap::new();
        let key = |i: usize,j: usize,k: usize| (k,pairs[i][k],levels[j].z >= self.switches[k]);
        for i in 0..n {
            for j in 0..m {
                for k in 0..2 {
                    let w = walls.entry(key(i,j,k)).or_insert_with(|| Wall {
                        piece:pieces(i)[k],range:[levels[j];2],paths:Paths::default()
                    });
                    w.range[1] = levels[j+1];
                }
            }
        }
        // Each grid side is clipped once. The two neighbouring cells
        // read the same endpoint IDs. When the carrier does not
        // change, keep the event for clipping but emit no edge.
        let mut rows = Vec::new();
        let mut horizontal = Vec::new();
        for (j,&level) in levels.iter().enumerate() {
            let mut row = Vec::new();
            for (i,&r) in radii.iter().enumerate() {
                let points = if i == 0 { [gap.root();2] }
                    else { pieces(i-1).map(|p| p.at(r)) };
                row.push(self.corner(ed,level,points,i == 0,gap.wrap)?);
            }
            let mut spans = Vec::new();
            for i in 0..n {
                let span = clip(row[i],row[i+1],|| {
                    let turns = level.phase.map(|a| Rigid::turn([0.;3],f.z,a));
                    let x = crossing(f.z,&turns,pieces(i),[radii[i],radii[i+1]],guard)?;
                    Some(Node::joint(ed,level,add(level.origin(f),x)))
                })?;
                spans.push(span);
                let Some([a,b]) = span else { continue };
                for k in 0..2 {
                    if j > 0 && j < m && key(i,j-1,k) == key(i,j,k) { continue }
                    let e = line(ed,a.v[k],b.v[k]);
                    if j > 0 { walls.get_mut(&key(i,j-1,k))?.edge(ed,f,k,e,[a,b],true,false) }
                    if j < m { walls.get_mut(&key(i,j,k))?.edge(ed,f,k,e,[a,b],false,false) }
                    if j == 0 || j == m { ends[usize::from(j == m)].push(flat(e,(j == m) == (k == 0))) }
                }
            }
            if j == 0 || j == m {
                let last = row[n];
                if last.residual > 0. {
                    let angles = [0,1].map(|k| {
                        let offset = angle(f.z,f.x,pieces(n-1)[k].b);
                        offset+level.phase[k]+if k == 0 && gap.wrap { TAU } else { 0. }
                    });
                    out.tips[usize::from(j == m)] = Some((last.v,angles));
                }
                if gap.wrap && level.width() > 0. {
                    let [lo,hi] = level.phase;
                    let circle = Curve::Circle(Frame {o:level.origin(f),..f},radii[0]);
                    let e = ed.edge(EdgeCurve::Curve(circle),[lo,hi],row[0].v);
                    out.root.push(uv(e,[lo,level.z],[hi,level.z],j == m));
                    ends[usize::from(j == m)].push(flat(e,j == 0));
                }
            }
            rows.push(row);
            horizontal.push(spans);
        }

        for j in 0..m {
            let mut vertical = Vec::new();
            for i in 0..=n {
                let (a,b) = (rows[j][i],rows[j+1][i]);
                let span = clip(a,b,|| {
                    let t = a.residual/(a.residual-b.residual);
                    let interpolate = |x,y| x+t*(y-x);
                    let z = interpolate(a.level.z,b.level.z);
                    if z <= a.level.z+guard || z >= b.level.z-guard { return None }
                    let phase = [0,1].map(|k| interpolate(a.level.phase[k],b.level.phase[k]));
                    let level = Level {z,phase};
                    let pair = pieces(i.checked_sub(1)?);
                    let [p,q] = [0,1].map(|k| level.point(f,k,pair[k].at(radii[i])));
                    if distance(p,q) > guard { return None }
                    Some(Node::joint(ed,level,p))
                })?;
                vertical.push(span);
                let Some([a,b]) = span else { continue };
                for k in 0..2 {
                    if i > 0 && i < n && key(i-1,j,k) == key(i,j,k) { continue }
                    let e = rail(ed,f,k,[a,b]);
                    if i > 0 { walls.get_mut(&key(i-1,j,k))?.edge(ed,f,k,e,[a,b],false,false) }
                    if i < n { walls.get_mut(&key(i,j,k))?.edge(ed,f,k,e,[a,b],true,false) }
                    if i == 0 || i == n {
                        let mut offset = if i == 0 { 0. } else { angle(f.z,f.x,pieces(n-1)[k].b) };
                        if i == n && k == 0 && gap.wrap { offset += TAU }
                        let chart = |p: Node| [p.level.phase[k]+offset,p.level.z];
                        let co = uv(e,chart(a),chart(b),(i == 0) == (k == 0));
                        if i == 0 { out.root.push(co) } else { out.rim.push(co) }
                    }
                }
            }
            for i in 0..n {
                let Some([a,b]) = closure([horizontal[j][i],vertical[i+1],
                    horizontal[j+1][i],vertical[i]])? else { continue };
                let rev = a.level.z > b.level.z;
                let pair = if rev { [b,a] } else { [a,b] };
                if (a.level.z-b.level.z).abs() <= guard { return None }
                let e = crest(ed,f,pieces(i),pair)?;
                for k in 0..2 { walls.get_mut(&key(i,j,k))?.edge(ed,f,k,e,pair,rev,true) }
            }
        }
        for ((k,_,_),wall) in walls { wall.finish(ed,f,k)? }
        Some(out)
    }
}

/// At the end of the stock there is one cap per
/// surviving radial interval. At a travel stop the tool's footprint
/// bounds one plane. Walk the rim in angle order, alternating tool
/// arcs and surviving arcs. The latter are shared with the secondary
/// cylinders. Extend the primary cylinder to the uncut end disc.
fn cap(ed: &mut Editor,f: Frame,r: f64,level: Level,end: f64,k: usize,
    gaps: &mut [Boundary],mut plane: Paths) -> Option<()> {
    let top = k == 1;
    let z = level.z;
    let frame = Frame {o:level.origin(f),..f};
    let circle = |ed: &mut Editor,t,v| ed.edge(EdgeCurve::Curve(Curve::Circle(frame,r)),t,v);
    if z == end {
        for gap in gaps {
            let Some(([l,h],[a,b])) = gap.tips[k] else { continue };
            if a <= b { return None }
            let e = circle(ed,[b,a],[h,l]);
            gap.rim.push(uv(e,[b,z],[a,z],top));
            plane.push(flat(e,!top));
        }
        return plane.finish(ed,Surface::Plane(frame),!top)
    }
    let (main,rest) = gaps.split_first_mut()?;
    let ([l,h],[a,b]) = main.tips[k]?;
    rest.sort_by(|x,y| {
        let key = |g: &Boundary| g.tips[k].map(|(_,t)| t[1]).unwrap_or(f64::INFINITY);
        key(x).total_cmp(&key(y))
    });
    let mut across = Vec::new();
    let (mut p,mut u) = (l,a);
    for gap in rest {
        let ([left,right],[lo,hi]) = gap.tips[k]?;
        if !(u < hi+TAU && hi < lo) { return None }
        let cut = circle(ed,[u,hi+TAU],[p,right]);
        plane.push(flat(cut,top));
        across.push(uv(cut,[u,z],[hi+TAU,z],true));
        let keep = circle(ed,[hi,lo],[right,left]);
        gap.rim.push(uv(keep,[hi,z],[lo,z],top));
        across.push(uv(keep,[hi+TAU,z],[lo+TAU,z],true));
        (p,u) = (left,lo+TAU);
    }
    if u >= b+TAU { return None }
    let cut = circle(ed,[u,b+TAU],[p,h]);
    plane.push(flat(cut,top));
    across.push(uv(cut,[u,z],[b+TAU,z],true));
    plane.finish(ed,Surface::Plane(frame),top)?;

    let pole = ed.vertex(add(ed[h].p,scale(f.z,end-z)));
    let seam = line(ed,h,pole);
    let end_frame = Frame {o:add(f.o,scale(f.z,end)),..f};
    let disc = ed.edge(EdgeCurve::Curve(Curve::Circle(end_frame,r)),[b,b+TAU],[pole,pole]);
    ed.face(Face {surface:Surface::Plane(end_frame),reversed:!top,loops:vec![vec![flat(disc,!top)]],name:"".into()});
    let mut path = vec![uv(seam,[b,z],[b,end],false),uv(disc,[b,end],[b+TAU,end],false),
        uv(seam,[b+TAU,z],[b+TAU,end],true)];
    path.extend(across.into_iter().rev());
    if top { path = crate::topo::reverse_loop(path) }
    main.rim.0.push(path);
    Some(())
}

pub(super) fn cut(frame: Frame,r: f64,length: f64,gaps: &[Gap],[a,b]: [f64;2],
    [x,y]: [f64;2],rate: f64,tol: f64) -> Option<Brep> {
    let guard = 16.*tol;
    let inner = norm(gaps.first()?.root());
    let (start,end) = ((x+a).max(0.),(y+b).min(length));
    // An exact stop on a stock cap needs no extension cylinder.
    // Keep near coincidences with nonzero thickness out of this path.
    if !(inner > guard && end-start > guard) ||
        (start > 0. && start < guard) || (end < length && length-end < guard) { return None }
    let mut switches = [x+b,y+a];
    if rate < 0. { switches.swap(0,1) }
    let mut heights = vec![start,end];
    heights.extend(switches.into_iter().filter(|&z| start < z && z < end));
    heights.sort_by(f64::total_cmp);
    heights.dedup();
    if heights.windows(2).any(|w| w[1]-w[0] <= guard) { return None }
    let mut levels = Vec::new();
    for z in heights {
        // The viable displacements are [x,y] ∩ [z-b,z-a]. Use
        // the travel value exactly at each zero-width stop.
        let u = rate * if z <= x+b { x } else { z-b };
        let v = rate * if z >= y+a { y } else { z-a };
        let phase = if z == x+a { [rate*x;2] } else if z == y+b { [rate*y;2] }
            else { [u.min(v),u.max(v)] };
        let level = Level {z,phase};
        if !(256.*f64::EPSILON*r*(1.+u.abs()+v.abs()) < tol && (TAU-level.width())*inner > guard) ||
            (z != x+a && z != y+b && level.width()*inner <= guard) { return None }
        levels.push(level);
    }
    let f = Frame::new(frame.o,frame.z,gaps[0].root());
    let grid = Grid {f,levels:&levels,switches,guard};
    let mut ed = Brep::editor();
    let mut ends = [Paths::default(),Paths::default()];
    let mut boundaries = gaps.iter().map(|g| grid.build(&mut ed,g,&mut ends)).collect::<Option<Vec<_>>>()?;
    for (k,plane) in ends.into_iter().enumerate() {
        let level = if k == 0 { levels[0] } else { *levels.last()? };
        cap(&mut ed,f,r,level,[0.,length][k],k,&mut boundaries,plane)?;
    }
    for boundary in boundaries {
        boundary.root.finish(&mut ed,Surface::Cylinder(f,inner),false)?;
        boundary.rim.finish(&mut ed,Surface::Cylinder(f,r),false)?;
    }
    ed.compacted();
    ed.measure_tolerances();
    // Each removed section reaches the stock rim, so there are no
    // enclosed voids. Connectivity must be read after joining the
    // stops. Mid-stroke sections can have more pieces than the solid.
    let shells: Vec<_> = ed.as_brep().connected_shells().into_iter()
        .map(|faces| crate::Shell {faces,outward:true}).collect();
    let lumps = (0..shells.len()).map(|i| crate::Lump {outer:crate::ShellId::new(i),voids:vec![]}).collect();
    ed.set_shells(shells,lumps).ok()?;
    ed.finish_checked(tol).ok()
}
