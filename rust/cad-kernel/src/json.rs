//! A B-rep handed over as JSON by a native kernel (`gcs-cli/backend/dump.cpp`; phase 1 of
//! docs/rust-kernel-plan.md): its vertices, its edges on their curves, its faces on their surfaces
//! with loops of oriented uses, each use carrying its curve in the face's parameters, read at the
//! edge's own parameter (`Pcurve::Curve`). Each face is dumped as its forward self; a reversed one's
//! loops are turned here to run as this B-rep's do.
//!
//! Two things are turned as they are read. A placement whose axes are left-handed (the kernel
//! allows one) becomes right-handed: a plane's normal is `x × y`, which leaves its parameters as
//! they were; a surface of revolution keeps its axis and has `y = z × x`, which runs its `u` the
//! other way, so its pcurves' `u` is negated and the face's sense turned with it. And each edge's
//! tolerance is *measured* — the largest gap between its curve and its pcurves' images, and between
//! its curve's ends and its vertices — never taken from the kernel's own bookkeeping. A surface of
//! revolution is handed over as its meridian and turned here, its pcurves running in the angle.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{BSpline,Curve,Frame,Surface,V};
use super::nurbs::Net;
use super::topo::{reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve,VertexId};
use crate::util::json::Json;
use std::sync::Arc;

fn field<'a>(j: &'a Json,k: &str) -> Result<&'a Json,KernelError> { j.get(k).ok_or_else(|| KernelError::failed(format!("brep json: no `{k}`"))) }
/// Three numbers (`[x, y, z]`).
fn vec3(j: &Json) -> V { let a = j.arr(); [a[0].as_f64(),a[1].as_f64(),a[2].as_f64()] }
fn reals(j: &Json) -> Vec<f64> { j.arr().iter().map(Json::as_f64).collect() }

/// A placement's axes as written, right-handed or not (`Frame::right`).
fn axes(j: &Json) -> Result<Frame,KernelError> {
    let f = field(j,"frame")?;
    let (o,x,y,z) = (vec3(field(f,"o")?),vec3(field(f,"x")?),vec3(field(f,"y")?),vec3(field(f,"z")?));
    Ok(Frame {o,x,y,z})
}

fn curve(j: &Json) -> Result<Curve,KernelError> {
    Ok(match field(j,"kind")?.as_str() {
        "line" => Curve::Line {p:vec3(field(j,"p")?),d:vec3(field(j,"d")?)},
        "circle" => Curve::Circle(axes(j)?,field(j,"r")?.as_f64()),
        "ellipse" => Curve::Ellipse(axes(j)?,field(j,"a")?.as_f64(),field(j,"b")?.as_f64()),
        "bspline" => {
            let (degree,knots) = (field(j,"degree")?.as_f64() as usize,reals(field(j,"knots")?));
            let poles = field(j,"poles")?.arr().iter().map(vec3).collect();
            Curve::BSpline(Arc::new(match j.get("weights") {
                Some(w) => BSpline::rational(degree,knots,poles,reals(w))?,
                None => BSpline::new(degree,knots,poles)?,
            }))
        }
        k => return Err(KernelError::failed(format!("brep json: a curve of kind `{k}`"))),
    })
}

/// A surface, and whether its `u` runs against the written placement's (a left-handed placement
/// of a surface of revolution, turned right-handed).
fn surface(j: &Json) -> Result<(Surface,bool),KernelError> {
    let kind = field(j,"kind")?.as_str();
    if kind == "bspline" {
        let poles: Vec<Vec<V>> = field(j,"poles")?.arr().iter().map(|row| row.arr().iter().map(vec3).collect()).collect();
        let weights = j.get("weights").map(|w| w.arr().iter().map(reals).collect());
        let net = Net::of(field(j,"du")?.as_f64() as usize,field(j,"dv")?.as_f64() as usize,reals(field(j,"uknots")?),reals(field(j,"vknots")?),poles,weights);
        net.check().map_err(|m| m.saying(|m| format!("brep json: {m}")))?;
        return Ok((Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net)),false))
    }
    let f = axes(j)?;
    let num = |k: &str| field(j,k).map(Json::as_f64);
    // a left-handed placement made right-handed: a plane by its normal, a revolution by its y
    let (turned,flip) = f.rehanded(kind != "plane");
    let s = match kind {
        "plane" => Surface::Plane(turned),
        "cylinder" => Surface::Cylinder(turned,num("r")?),
        "cone" => Surface::Cone(turned,num("r")?,num("angle")?),
        "sphere" => Surface::Sphere(turned,num("r")?),
        "torus" => Surface::Torus(turned,num("big")?,num("r")?),
        "revolution" => Surface::Revolution(turned,Arc::new(curve(field(j,"meridian")?)?)),
        "extrusion" => Surface::Extrusion(turned,Arc::new(curve(field(j,"section")?)?)),
        k => return Err(KernelError::failed(format!("brep json: a surface of kind `{k}`"))),
    };
    Ok((s,flip))
}

/// A curve in a face's parameters, its `u` negated where the face's surface runs it the other way
/// (`Pcurve::u_negated`).
fn pcurve(j: &Json,flip: bool) -> Result<Pcurve,KernelError> {
    let c = Pcurve::Curve(Arc::new(curve(j)?));
    Ok(if flip { c.u_negated() } else { c })
}

/// The B-rep the JSON describes, each edge's tolerance measured.
pub fn read(text: &str) -> Result<Brep,KernelError> {
    let j = crate::util::json::parse(text)?;
    let mut b = Brep::editor();
    for v in field(&j,"vertices")?.arr() { b.vertex(vec3(field(v,"p")?)); }
    for e in field(&j,"edges")?.arr() {
        let v = field(e,"v")?.arr();
        let (v0,v1) = (v[0].as_i64() as u32,v[1].as_i64() as u32);
        if v0 as usize >= b.vertices().len() || v1 as usize >= b.vertices().len() { return Err(KernelError::failed("brep json: an edge's vertex out of range")) }
        let t = reals(field(e,"t")?);
        let c = if e.get("degenerate").is_some_and(Json::as_bool) { EdgeCurve::Degenerate } else { EdgeCurve::Curve(curve(field(e,"curve")?)?) };
        b.edge(c,[t[0],t[1]],[VertexId(v0),VertexId(v1)]);
    }
    for f in field(&j,"faces")?.arr() {
        let (s,flip) = surface(field(f,"surface")?)?;
        let reversed = field(f,"reversed")?.as_bool() != flip;
        let mut loops = Vec::new();
        for l in field(f,"loops")?.arr() {
            let mut found = Vec::new();
            for u in field(l,"uses")?.arr() {
                let edge = field(u,"edge")?.as_i64() as u32;
                if edge as usize >= b.edges().len() { return Err(KernelError::failed("brep json: a use's edge out of range")) }
                // a pole's edge has no curve in space: the line it is in the face's parameters is
                // all there is of it, and is what every measure of the face reads there
                let e = &b.edges()[edge as usize];
                let pcurve = match (&e.curve,pcurve(field(u,"pcurve")?,flip)?) {
                    (EdgeCurve::Degenerate,Pcurve::Curve(c)) if matches!(*c,Curve::Line {..}) => {
                        let [a,z] = e.t.map(|t| { let p = c.point(t); [p[0],p[1]] });
                        Pcurve::Line {a,b:z}
                    }
                    (_,p) => p,
                };
                found.push(Coedge {edge:EdgeId(edge),reversed:field(u,"reversed")?.as_bool(),pcurve});
            }
            let mut uses = chained(found,b.as_brep(),&s);
            // a reversed face's loops run the other way round from its forward self's, as dumped
            if field(f,"reversed")?.as_bool() {
                uses = reverse_loop(uses);
            }
            // the outer loop first
            if field(l,"outer")?.as_bool() { loops.insert(0,uses) } else { loops.push(uses) }
        }
        b.face(Face {surface:s,reversed,loops,name:Default::default()});
    }
    b.measure_tolerances();
    Ok(b.finish())
}

/// A loop's uses in walking order: each the next whose start is the last one's end vertex, the one
/// nearest it in the face's parameters where several are (a seam's two uses, a closed edge), since
/// the kernel's own order need not be a walk.
fn chained(mut left: Vec<Coedge>,b: &Brep,s: &Surface) -> Vec<Coedge> {
    let ends = |c: &Coedge| {
        let e = &b.edges()[c.edge.index()];
        let (t0,t1) = if c.reversed { (e.t[1],e.t[0]) } else { (e.t[0],e.t[1]) };
        let (v0,v1) = if c.reversed { (e.v[1],e.v[0]) } else { (e.v[0],e.v[1]) };
        ((v0,c.pcurve.at(t0,e,s,b.vertices())),(v1,c.pcurve.at(t1,e,s,b.vertices())))
    };
    let mut walk = Vec::with_capacity(left.len());
    if left.is_empty() { return walk }
    walk.push(left.remove(0));
    while !left.is_empty() {
        let (v,uv) = ends(walk.last().unwrap()).1;
        let gap = |c: &Coedge| { let (w,p) = ends(c).0; (w != v,(p[0]-uv[0]).dhypot(p[1]-uv[1])) };
        let k = (0..left.len()).min_by(|&i,&j| { let (a,b) = (gap(&left[i]),gap(&left[j])); a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)) }).unwrap();
        walk.push(left.remove(k));
    }
    walk
}
