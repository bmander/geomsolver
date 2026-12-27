//! **Dump, replay, reduce** (#777 V5): a closed build that fails writes what its arrangement was
//! given — the domain and every candidate solid, exactly, with the tolerance — where
//! `SOLVENT_SWEEP_DUMP` names a directory (`dump`), and the arrangement alone is run again from
//! those files (`replay`) in about a second, apart from the tool, the motion and the membership
//! that made them. A failure is then reduced to the smallest set of candidates whose arrangement
//! still fails (`reduce`), and that Boolean kept as a fast test before the failure is fixed
//! (docs/testing.md's first tier).
//!
//! The files are this kernel's own B-reps written whole (`write`/`read`): every vertex, edge and
//! use as it is, each curve and surface by its exact parameters, so a replay meets bit for bit what
//! the build met. Every surface and curve a closed build's candidates are made of is written: the
//! quadrics, the torus, a surface of revolution, a swept sheet (`Blend`), an affine image, a
//! B-spline, a face family's wall and the rails and rims along it (#942 F5), a chain of curves, a
//! lifted trochoid (a tapered thread's corner), a screwed line's sheet cut by a plane, and a trace
//! by its two surfaces and its points (#880 K1), with its parameters at them where it was carried
//! from another; any other kind is refused by name.
use crate::KernelError;
use crate::{topo::Given,boolean::{arrangement_reached,Op,Refused}};
use crate::complex::Complex;
use crate::geom::{Carry,Curve,Frame,Surface,V};
use crate::blend::Blend;
use crate::nurbs::{BSpline,Net};
use crate::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve};
use crate::util::json::{Json,object,parse};
use std::sync::Arc;
use crate::tolerant::Tol;

fn v3(v: V) -> Json { Json::Arr(v.iter().map(|&x| Json::Num(x)).collect()) }
fn reals(xs: &[f64]) -> Json { Json::Arr(xs.iter().map(|&x| Json::Num(x)).collect()) }
fn field<'a>(j: &'a Json,k: &str) -> Result<&'a Json,KernelError> { j.get(k).ok_or_else(|| KernelError::failed(format!("sweep dump: no `{k}`"))) }
fn rv3(j: &Json) -> V { let a = j.arr(); [a[0].as_f64(),a[1].as_f64(),a[2].as_f64()] }
fn rreals(j: &Json) -> Vec<f64> { j.arr().iter().map(Json::as_f64).collect() }
fn num(j: &Json,k: &str) -> Result<f64,KernelError> { Ok(field(j,k)?.as_f64()) }

fn frame(f: &Frame) -> Json { object([("o",v3(f.o)),("x",v3(f.x)),("y",v3(f.y)),("z",v3(f.z))]) }
fn rframe(j: &Json) -> Result<Frame,KernelError> {
    Ok(Frame {o:rv3(field(j,"o")?),x:rv3(field(j,"x")?),y:rv3(field(j,"y")?),z:rv3(field(j,"z")?)})
}

fn affine(a: &crate::affine::Affine) -> Json {
    object([("m",Json::Arr(a.m.iter().map(|r| reals(r)).collect())),("t",v3(a.t))])
}
fn raffine(j: &Json) -> Result<crate::affine::Affine,KernelError> {
    let m = field(j,"m")?.arr();
    let row = |k: usize| -> [f64;3] { let r = rreals(&m[k]); [r[0],r[1],r[2]] };
    crate::affine::Affine::new([row(0),row(1),row(2)],rv3(field(j,"t")?))
}

fn bspline(b: &BSpline) -> Json {
    let mut o = object([("degree",b.degree.into()),("knots",reals(&b.knots)),("poles",Json::Arr(b.poles.iter().map(|&p| v3(p)).collect()))]);
    if let Some(w) = &b.weights { o.set("weights",reals(w)) }
    o
}
fn rbspline(j: &Json) -> Result<BSpline,KernelError> {
    let (degree,knots) = (field(j,"degree")?.as_i64() as usize,rreals(field(j,"knots")?));
    let poles = field(j,"poles")?.arr().iter().map(rv3).collect();
    match j.get("weights") { Some(w) => BSpline::rational(degree,knots,poles,rreals(w)),None => BSpline::new(degree,knots,poles) }
}

fn blend(out: &mut Written,b: &Blend) -> Result<Json,KernelError> {
    let carry = match b.carry {
        Carry::Line {delta} => object([("kind","line".into()),("delta",v3(delta))]),
        Carry::Screw {center,axis,angle,advance} => object([("kind","screw".into()),("center",v3(center)),("axis",v3(axis)),
            ("angle",angle.into()),("advance",advance.into())]),
    };
    Ok(object([("a",curve(out,&b.a)?),("ta",reals(&b.ta)),("b",curve(out,&b.b)?),("tb",reals(&b.tb)),("carry",carry),("closed",b.closed.into())]))
}
fn rblend(r: &mut Read,j: &Json) -> Result<Blend,KernelError> {
    let c = field(j,"carry")?;
    let carry = match field(c,"kind")?.as_str() {
        "line" => Carry::Line {delta:rv3(field(c,"delta")?)},
        _ => Carry::Screw {center:rv3(field(c,"center")?),axis:rv3(field(c,"axis")?),angle:num(c,"angle")?,advance:num(c,"advance")?},
    };
    let two = |k: &str| -> Result<[f64;2],KernelError> { let r = rreals(field(j,k)?); Ok([r[0],r[1]]) };
    Ok(Blend::of(rcurve(r,field(j,"a")?)?,two("ta")?,rcurve(r,field(j,"b")?)?,two("tb")?,carry,field(j,"closed")?.as_bool()))
}

/// **A face family's wall by its numbers** (#942 F5): its run (a spline's degree, knots and
/// weights), its stations (the pieces and each piece's six nodes) and every node's numbers — what
/// `Sheet::new` makes it from, the rest (the stations' inverses, the pieces' boxes) made again as
/// it was.
fn sheet(out: &mut Written,w: &crate::family::Sheet) -> Result<Json,KernelError> {
    use crate::family::Run;
    let run = match &w.run {
        Run::Line => object([("kind","line".into())]),
        Run::Round => object([("kind","round".into())]),
        Run::Spline {degree,knots,weights} => {
            let mut o = object([("kind","spline".into()),("degree",(*degree).into()),("knots",reals(knots))]);
            if let Some(w) = weights { o.set("weights",reals(w)) }
            o
        }
        Run::Carried(c) => object([("kind","carried".into()),("curve",curve(out,c)?)]),
        Run::Contact(a) => object([("kind","contact".into()),("surface",surface(out,&a.surface)?),("along",a.along.into()),
            ("sides",Json::Arr(a.sides.iter().map(|(c,span)| object([("curve",bspline(c)),("span",reals(span))])).collect()))]),
    };
    let mut o = object([("run",run),("spans",Json::Arr(w.stations.spans.iter().map(|s| reals(s)).collect())),
        ("at",Json::Arr(w.stations.at.iter().map(|a| reals(a)).collect())),("nodes",Json::Arr(w.nodes.iter().map(|n| reals(n)).collect())),
        ("closed",w.closed.into())]);
    // (a run of a fan that passes back through itself, its feet sought with care: written where so)
    if w.is_layered() { o.set("layered",true.into()) }
    Ok(o)
}
fn rsheet(r: &mut Read,j: &Json) -> Result<crate::family::Sheet,KernelError> {
    use crate::family::{Run,Sheet,Stations};
    let ru = field(j,"run")?;
    let run = match field(ru,"kind")?.as_str() {
        "line" => Run::Line,
        "round" => Run::Round,
        "spline" => Run::Spline {degree:field(ru,"degree")?.as_i64() as usize,knots:rreals(field(ru,"knots")?),weights:ru.get("weights").map(rreals)},
        "carried" => Run::Carried(rcurve(r,field(ru,"curve")?)?),
        "contact" => {
            let side = |j: &Json| -> Result<(BSpline,[f64;2]),KernelError> { Ok((rbspline(field(j,"curve")?)?,pair(j,"span")?)) };
            let sides = field(ru,"sides")?.arr();
            Run::Contact(Arc::new(crate::family::Across {surface:rsurface(r,field(ru,"surface")?)?,along:field(ru,"along")?.as_i64() as usize,
                sides:[side(&sides[0])?,side(&sides[1])?]}))
        }
        k => return Err(KernelError::failed(format!("sweep dump: a face family's run of kind `{k}`"))),
    };
    let spans = field(j,"spans")?.arr().iter().map(|s| { let s = rreals(s); [s[0],s[1]] }).collect();
    let at = field(j,"at")?.arr().iter().map(|a| { let a = rreals(a); std::array::from_fn(|k| a[k]) }).collect();
    let nodes = field(j,"nodes")?.arr().iter().map(rreals).collect();
    let sheet = Sheet::new(run,Arc::new(Stations::new(spans,at)?),nodes,field(j,"closed")?.as_bool())?;
    Ok(if j.get("layered").is_some_and(|l| l.as_bool()) { sheet.layered() } else { sheet })
}

/// **The walls written so far in one dump**, by address: each one's place the number it is shared by
/// (`shared`). A dump's files are numbered as one; a brep written alone (`write`) numbers its own.
#[derive(Default)]
struct Written(Vec<usize>);

/// **The walls read so far in one load**, by the number they were written with (`rshared`).
#[derive(Default)]
struct Read(std::collections::BTreeMap<i64,Arc<crate::family::Sheet>>);

/// **A wall written with the number it is shared by** (#942 T1d-cube): one wall borne by several
/// faces and curves — a fan's run, the rails restricted to it — is one wall read back, as it was
/// built. A wall's inverse starts from the last foot found on it (`warm`), so walls read back apart
/// read their feet from other starts, to the rounding otherwise, and a trim replayed was not the
/// trim refused bit for bit.
fn shared(out: &mut Written,w: &Arc<crate::family::Sheet>) -> Result<Json,KernelError> {
    let at = Arc::as_ptr(w) as usize;
    let id = out.0.iter().position(|&p| p == at).unwrap_or_else(|| { out.0.push(at); out.0.len()-1 });
    let mut o = sheet(out,w)?;
    o.set("share",id.into());
    Ok(o)
}
/// A wall `shared` wrote, the one already read where its number was (a dump written before #942
/// T1d-cube shares none).
fn rshared(r: &mut Read,j: &Json) -> Result<Arc<crate::family::Sheet>,KernelError> {
    let Some(id) = j.get("share").map(Json::as_i64) else { return Ok(Arc::new(rsheet(r,j)?)) };
    if let Some(w) = r.0.get(&id) { return Ok(w.clone()) }
    let w = Arc::new(rsheet(r,j)?);
    r.0.insert(id,w.clone());
    Ok(w)
}

fn pair(j: &Json,k: &str) -> Result<[f64;2],KernelError> { let r = rreals(field(j,k)?); Ok([r[0],r[1]]) }
fn contact(c: &crate::turned::Contact) -> Json {
    object([("o",v3(c.o)),("a",v3(c.a)),("r",c.r.into()),("sa",c.sa.into()),("ca",c.ca.into()),("side",c.side.into())])
}
fn rcontact(j: &Json) -> Result<crate::turned::Contact,KernelError> {
    Ok(crate::turned::Contact {o:rv3(field(j,"o")?),a:rv3(field(j,"a")?),r:num(j,"r")?,sa:num(j,"sa")?,ca:num(j,"ca")?,side:num(j,"side")?})
}

/// A curve written by its exact parameters.
fn curve(out: &mut Written,c: &Curve) -> Result<Json,KernelError> {
    Ok(match c {
        Curve::Line {p,d} => object([("kind","line".into()),("p",v3(*p)),("d",v3(*d))]),
        Curve::Circle(f,r) => object([("kind","circle".into()),("frame",frame(f)),("r",(*r).into())]),
        Curve::Ellipse(f,a,b) => object([("kind","ellipse".into()),("frame",frame(f)),("a",(*a).into()),("b",(*b).into())]),
        Curve::BSpline(b) => { let mut o = bspline(b); o.set("kind","bspline".into()); o }
        Curve::Defined(d) if let Some(i) = d.of::<crate::blend::Iso>() =>
            object([("kind","iso".into()),("blend",blend(out,&i.blend)?),("u",i.u.into())]),
        Curve::Affine(m) => object([("kind","affine".into()),("map",affine(&m.map)),("of",curve(out,&m.of)?),("at",reals(&m.at))]),
        // each turned curve by its source's inputs, its derived readings made again as they were
        Curve::Defined(d) if let Some(t) = d.of::<crate::turned::Turned>() => {
            let mut o = match t.source {
                crate::turned::Source::Contact(c) => { let mut o = contact(&c); o.set("kind","turned".into()); o.set("posed",t.posed.into()); o }
                crate::turned::Source::Rim(c) =>
                    object([("kind","turned rim".into()),("o",v3(c.o)),("x",v3(c.x)),("y",v3(c.y)),("r",c.r.into())]),
                crate::turned::Source::Section(c) => {
                    let mut o = contact(&c.of);
                    for (k,v) in [("kind","turned section".into()),("n",v3(c.n)),("d",c.d.into()),("v",reals(&c.v))] { o.set(k,v) }
                    o
                }
                crate::turned::Source::Line(c) => object([("kind","turned line".into()),("a",v3(c.a)),("b",v3(c.b))]),
                crate::turned::Source::Crossing(c) =>
                    object([("kind","turned crossing".into()),("c",v3(c.c)),("e1",v3(c.e1)),("e2",v3(c.e2)),("a",v3(c.a)),("r",c.r.into())]),
                crate::turned::Source::Square(c) =>
                    object([("kind","turned square".into()),("c",v3(c.c)),("e1",v3(c.e1)),("e2",v3(c.e2)),("a",v3(c.a)),("r",c.r.into()),("side",c.side.into())]),
            };
            o.set("frame",frame(&t.frame));
            o.set("span",reals(&t.span));
            o
        }
        Curve::Defined(d) if let Some(t) = d.of::<crate::slid::Slid>() => { let c = &t.contact;
            object([("kind","slid".into()),("frame",frame(&t.frame)),("big",c.big.into()),("small",c.small.into()),("d",v3(c.d)),
                ("side",c.side.into()),("span",reals(&t.span)),("contour",t.contour.into())]) }
        Curve::Defined(d) if let Some(r) = d.of::<crate::family::Rail>() =>
            object([("kind","rail".into()),("sheet",shared(out,&r.sheet)?),("u",r.u.into())]),
        Curve::Defined(d) if let Some(r) = d.of::<crate::family::Rim>() =>
            object([("kind","rim".into()),("sheet",shared(out,&r.sheet)?),("s",r.s.into())]),
        // a screwed line's sheet cut by a plane, by the sheet, the plane and the rulings it holds
        Curve::Defined(d) if let Some(c) = d.of::<crate::blend::SheetCut>() =>
            object([("kind","sheet cut".into()),("blend",blend(out,&c.blend)?),("n",v3(c.n)),("h",c.h.into()),("held",reals(&c.held))]),
        // a lifted trochoid by its numbers (a tapered thread's corner, a conical helix)
        Curve::Defined(d) if let Some(t) = d.of::<crate::trochoid::Trochoid>() =>
            object([("kind","trochoid".into()),("frame",frame(&t.frame)),("span",reals(&t.span)),("lift",reals(&t.lift)),
                ("terms",Json::Arr(t.terms.iter().map(|x| object([("a",reals(&x.a)),("b",reals(&x.b)),("w",x.w.into())])).collect()))]),
        // a chain by its pieces, each a curve and its span (a sharp chain of the tool's edges)
        Curve::Defined(d) if let Some(c) = d.of::<crate::chained::Chained>() =>
            object([("kind","chain".into()),("pieces",Json::Arr(c.pieces.iter().map(|(x,span)| Ok(object([("curve",curve(out,x)?),("span",reals(span))])))
                .collect::<Result<Vec<_>,KernelError>>()?))]),
        // a trace by its two surfaces and its points, which are all it is (#880 K1: a built solid
        // kept whole, to be judged again apart from its build) — and, for one carried onto them
        // with another's parameters, those
        Curve::Traced(t) => {
            let mut o = object([("kind","traced".into()),("a",surface(out,&t.a)?),("b",surface(out,&t.b)?),
                ("pts",Json::Arr(t.pts.iter().map(|&p| v3(p)).collect())),("closed",t.closed.into())]);
            if let Some(at) = t.carried_at() { o.set("at",reals(at)) }
            o
        }
        other => return Err(KernelError::failed(format!("sweep dump: a {} curve is not written",other.kind()))),
    })
}
fn rcurve(r: &mut Read,j: &Json) -> Result<Curve,KernelError> {
    Ok(match field(j,"kind")?.as_str() {
        "line" => Curve::Line {p:rv3(field(j,"p")?),d:rv3(field(j,"d")?)},
        "circle" => Curve::Circle(rframe(field(j,"frame")?)?,num(j,"r")?),
        "ellipse" => Curve::Ellipse(rframe(field(j,"frame")?)?,num(j,"a")?,num(j,"b")?),
        "bspline" => Curve::BSpline(Arc::new(rbspline(j)?)),
        "iso" => crate::blend::Iso::curve(Arc::new(rblend(r,field(j,"blend")?)?),num(j,"u")?),
        "affine" => { let at = rreals(field(j,"at")?);
            Curve::Affine(Arc::new(crate::affine::MappedCurve::new(raffine(field(j,"map")?)?,rcurve(r,field(j,"of")?)?,[at[0],at[1]]))) }
        kind @ ("turned" | "turned rim" | "turned line" | "turned section" | "turned crossing" | "turned square") => {
            use crate::turned::{Crossing,Rim,Section,Source,Square,Turned};
            let (frame,span) = (rframe(field(j,"frame")?)?,pair(j,"span")?);
            let unread = || KernelError::failed(format!("sweep dump: a {kind} curve its inputs do not make"));
            let (source,posed) = match kind {
                "turned" => (Source::Contact(rcontact(j)?),j.get("posed").is_some_and(|p| p.as_bool())),
                "turned rim" => (Source::Rim(Rim {o:rv3(field(j,"o")?),x:rv3(field(j,"x")?),y:rv3(field(j,"y")?),r:num(j,"r")?}),false),
                "turned line" => (Source::Line(crate::turned::Line {a:rv3(field(j,"a")?),b:rv3(field(j,"b")?)}),false),
                "turned section" => (Source::Section(Section::new(rcontact(j)?,rv3(field(j,"n")?),num(j,"d")?,pair(j,"v")?).ok_or_else(unread)?.0),true),
                "turned square" => {
                    let side = num(j,"side")?;
                    let loops = Square::new(rv3(field(j,"c")?),rv3(field(j,"e1")?),rv3(field(j,"e2")?),rv3(field(j,"a")?),num(j,"r")?);
                    (Source::Square(loops.and_then(|l| l.into_iter().find(|l| l.side == side)).ok_or_else(unread)?),true)
                }
                _ => (Source::Crossing(Crossing::new(rv3(field(j,"c")?),rv3(field(j,"e1")?),rv3(field(j,"e2")?),rv3(field(j,"a")?),num(j,"r")?)
                    .ok_or_else(unread)?),true),
            };
            Turned::of(frame,source,span,posed).curve()
        }
        "slid" => { let span = rreals(field(j,"span")?);
            let contact = crate::slid::Contact {big:num(j,"big")?,small:num(j,"small")?,d:rv3(field(j,"d")?),side:num(j,"side")?};
            let contour = field(j,"contour")?.as_bool();
            crate::slid::Slid::of(rframe(field(j,"frame")?)?,contact,[span[0],span[1]],contour).curve() }
        "sheet cut" => {
            let cut = crate::blend::SheetCut::new(Arc::new(rblend(r,field(j,"blend")?)?),rv3(field(j,"n")?),num(j,"h")?,rreals(field(j,"held")?))
                .ok_or_else(|| KernelError::failed("sweep dump: a sheet cut of no screwed line's sheet"))?;
            Curve::Defined(crate::geom::Defined::new(cut))
        }
        "trochoid" => {
            let terms = field(j,"terms")?.arr().iter().map(|x| Ok(crate::trochoid::Term {a:pair(x,"a")?,b:pair(x,"b")?,w:num(x,"w")?}))
                .collect::<Result<Vec<_>,KernelError>>()?;
            crate::trochoid::Trochoid::of(rframe(field(j,"frame")?)?,terms,pair(j,"span")?,pair(j,"lift")?).curve()
        }
        "chain" => crate::chained::Chained::curve(field(j,"pieces")?.arr().iter().map(|x| Ok((rcurve(r,field(x,"curve")?)?,pair(x,"span")?)))
            .collect::<Result<Vec<_>,KernelError>>()?)?,
        "rail" => crate::family::Rail::curve(rshared(r,field(j,"sheet")?)?,num(j,"u")?),
        "rim" => crate::family::Rim::curve(rshared(r,field(j,"sheet")?)?,num(j,"s")?),
        "traced" => {
            let (a,b,closed) = (rsurface(r,field(j,"a")?)?,rsurface(r,field(j,"b")?)?,field(j,"closed")?.as_bool());
            let pts: Vec<V> = field(j,"pts")?.arr().iter().map(rv3).collect();
            Curve::Traced(Arc::new(match j.get("at").map(rreals) {
                Some(at) if at.len() == pts.len() => crate::geom::Traced::placed(a,b,pts,closed,at),
                Some(at) => return Err(KernelError::failed(format!("sweep dump: a trace of {} points and {} parameters",pts.len(),at.len()))),
                None => crate::geom::Traced::new(a,b,pts,closed),
            }))
        }
        k => return Err(KernelError::failed(format!("sweep dump: a curve of kind `{k}`"))),
    })
}

/// A sheet's net, by its degrees, knots, poles and weights.
fn net(n: &Net) -> Vec<(&'static str,Json)> {
    let mut o = vec![("du",n.du.into()),("dv",n.dv.into()),("uknots",reals(&n.uknots)),("vknots",reals(&n.vknots)),
        ("poles",Json::Arr(n.poles.iter().map(|r| Json::Arr(r.iter().map(|&p| v3(p)).collect())).collect()))];
    if let Some(w) = &n.weights { o.push(("weights",Json::Arr(w.iter().map(|r| reals(r)).collect()))) }
    o
}

/// A surface written by its exact parameters.
fn surface(out: &mut Written,s: &Surface) -> Result<Json,KernelError> {
    let with = |kind: &str,f: &Frame,more: Vec<(&str,Json)>| { let mut o = object([("kind",kind.into()),("frame",frame(f))]); for (k,v) in more { o.set(k,v) } o };
    Ok(match s {
        Surface::Plane(f) => with("plane",f,vec![]),
        Surface::Cylinder(f,r) => with("cylinder",f,vec![("r",(*r).into())]),
        Surface::Cone(f,r,a) => with("cone",f,vec![("r",(*r).into()),("angle",(*a).into())]),
        Surface::Sphere(f,r) => with("sphere",f,vec![("r",(*r).into())]),
        Surface::Torus(f,big,r) => with("torus",f,vec![("big",(*big).into()),("r",(*r).into())]),
        Surface::Extrusion(f,c) => with("extrusion",f,vec![("curve",curve(out,c)?)]),
        Surface::Revolution(f,c) => with("revolution",f,vec![("curve",curve(out,c)?)]),
        Surface::Defined(f,d) if let Some(b) = d.of::<crate::blend::Blend>() => with("blend",f,vec![("blend",blend(out,b)?)]),
        Surface::BSpline(f,n) => with("bspline",f,net(n)),
        Surface::Offset(f,n,d) => { let mut m = net(n); m.push(("by",(*d).into())); with("offset",f,m) }
        Surface::Affine(m) => object([("kind","affine".into()),("map",affine(&m.map)),("of",surface(out,&m.of)?)]),
        Surface::Defined(f,d) if let Some(w) = d.shared::<crate::family::Sheet>() => with("family",f,vec![("sheet",shared(out,&w)?)]),
        Surface::Tube(f,c,r) => with("tube",f,vec![("curve",curve(out,c)?),("r",(*r).into())]),
        Surface::Defined(_,d) => return Err(KernelError::failed(format!("sweep dump: a {} surface is not written",d.kind()))),
    })
}
fn rsurface(r: &mut Read,j: &Json) -> Result<Surface,KernelError> {
    let kind = field(j,"kind")?.as_str();
    if kind == "affine" { return Ok(Surface::Affine(Arc::new(crate::affine::Mapped::new(raffine(field(j,"map")?)?,rsurface(r,field(j,"of")?)?)))) }
    let f = rframe(field(j,"frame")?)?;
    Ok(match kind {
        "plane" => Surface::Plane(f),
        "cylinder" => Surface::Cylinder(f,num(j,"r")?),
        "cone" => Surface::Cone(f,num(j,"r")?,num(j,"angle")?),
        "sphere" => Surface::Sphere(f,num(j,"r")?),
        "torus" => Surface::Torus(f,num(j,"big")?,num(j,"r")?),
        "tube" => Surface::Tube(f,Arc::new(rcurve(r,field(j,"curve")?)?),num(j,"r")?),
        "extrusion" => Surface::Extrusion(f,Arc::new(rcurve(r,field(j,"curve")?)?)),
        "revolution" => Surface::Revolution(f,Arc::new(rcurve(r,field(j,"curve")?)?)),
        "blend" => Surface::Defined(f,crate::geom::DefinedSurface::new(rblend(r,field(j,"blend")?)?)),
        "family" => Surface::Defined(f,crate::geom::DefinedSurface::of_shared(rshared(r,field(j,"sheet")?)?)),
        k @ ("bspline" | "offset") => {
            let poles: Vec<Vec<V>> = field(j,"poles")?.arr().iter().map(|r| r.arr().iter().map(rv3).collect()).collect();
            let weights = j.get("weights").map(|w| w.arr().iter().map(rreals).collect());
            let net = Net::of(field(j,"du")?.as_i64() as usize,field(j,"dv")?.as_i64() as usize,rreals(field(j,"uknots")?),rreals(field(j,"vknots")?),poles,weights);
            net.check()?;
            if k == "offset" { Surface::Offset(f,Arc::new(net),num(j,"by")?) } else { Surface::BSpline(f,Arc::new(net)) }
        }
        k => return Err(KernelError::failed(format!("sweep dump: a surface of kind `{k}`"))),
    })
}

fn pcurve(out: &mut Written,p: &Pcurve) -> Result<Json,KernelError> {
    let uv = |a: [f64;2]| reals(&a);
    Ok(match p {
        Pcurve::Line {a,b} => object([("kind","line".into()),("a",uv(*a)),("b",uv(*b))]),
        Pcurve::Inverse {a,b} => object([("kind","inverse".into()),("a",uv(*a)),("b",uv(*b))]),
        Pcurve::Curve(c) => object([("kind","curve".into()),("curve",curve(out,c)?)]),
    })
}
fn rpcurve(r: &mut Read,j: &Json) -> Result<Pcurve,KernelError> {
    let uv = |k: &str| -> Result<[f64;2],KernelError> { let r = rreals(field(j,k)?); Ok([r[0],r[1]]) };
    Ok(match field(j,"kind")?.as_str() {
        "line" => Pcurve::Line {a:uv("a")?,b:uv("b")?},
        "inverse" => Pcurve::Inverse {a:uv("a")?,b:uv("b")?},
        _ => Pcurve::Curve(Arc::new(rcurve(r,field(j,"curve")?)?)),
    })
}

/// **A B-rep written whole**: every vertex, edge and use as it is, each curve and surface by its
/// exact parameters, the meetings of its surfaces known by construction (`Brep::given`) and that
/// its one shell is certified, where it is (`read` gives it back bit for bit).
pub fn write(b: &Brep) -> Result<String,KernelError> { written(&mut Written::default(),b) }

/// `write`, its walls numbered with the rest of the dump `w` is.
fn written(out: &mut Written,b: &Brep) -> Result<String,KernelError> {
    let vertices = Json::Arr(b.vertices().iter().map(|v| object([("p",v3(v.p)),("tol",v.tol().into())])).collect());
    let edges = b.edges().iter().map(|e| -> Result<Json,KernelError> {
        let c = match &e.curve { EdgeCurve::Curve(c) => curve(out,c)?,EdgeCurve::Degenerate => Json::Null };
        Ok(object([("curve",c),("t",reals(&e.t)),("v",Json::Arr(vec![e.v[0].raw().into(),e.v[1].raw().into()])),("tol",e.tol().into())]))
    }).collect::<Result<Vec<_>,_>>()?;
    let faces = b.faces().iter().map(|f| -> Result<Json,KernelError> {
        let loops = f.loops.iter().map(|l| -> Result<Json,KernelError> {
            Ok(Json::Arr(l.iter().map(|c| -> Result<Json,KernelError> {
                Ok(object([("edge",c.edge.raw().into()),("reversed",c.reversed.into()),("pcurve",pcurve(out,&c.pcurve)?)]))
            }).collect::<Result<Vec<_>,_>>()?))
        }).collect::<Result<Vec<_>,_>>()?;
        Ok(object([("surface",surface(out,&f.surface)?),("reversed",f.reversed.into()),("solid",f.name.solid.clone().into()),("name",f.name.face.clone().into()),("loops",Json::Arr(loops))]))
    }).collect::<Result<Vec<_>,_>>()?;
    let mut o = object([("vertices",vertices),("edges",Json::Arr(edges)),("faces",Json::Arr(faces))]);
    if !b.given().is_empty() { o.set("given",givens(out,b.given())?) }
    if !b.shells().is_empty() { o.set("certified",true.into()) }
    Ok(o.dump(None))
}

/// The B-rep `write` wrote.
pub fn read(text: &str) -> Result<Brep,KernelError> { read_in(&mut Read::default(),text) }

/// `read`, its walls numbered with the rest of the load `r` is.
fn read_in(r: &mut Read,text: &str) -> Result<Brep,KernelError> {
    let j = parse(text)?;
    let vertices = field(&j,"vertices")?.arr().iter().map(|v| Ok((rv3(field(v,"p")?),num(v,"tol")?))).collect::<Result<Vec<_>,KernelError>>()?;
    let edges = field(&j,"edges")?.arr().iter().map(|e| -> Result<(EdgeCurve,[f64;2],[u32;2],f64),KernelError> {
        let c = field(e,"curve")?;
        let curve = if matches!(c,Json::Null) { EdgeCurve::Degenerate } else { EdgeCurve::Curve(rcurve(r,c)?) };
        let (t,v) = (rreals(field(e,"t")?),field(e,"v")?.arr());
        Ok((curve,[t[0],t[1]],[v[0].as_i64() as u32,v[1].as_i64() as u32],num(e,"tol")?))
    }).collect::<Result<Vec<_>,_>>()?;
    let faces = field(&j,"faces")?.arr().iter().map(|f| -> Result<Face,KernelError> {
        let loops = field(f,"loops")?.arr().iter().map(|l| l.arr().iter().map(|c| -> Result<Coedge,KernelError> {
            Ok(Coedge {edge:EdgeId(field(c,"edge")?.as_i64() as u32),reversed:field(c,"reversed")?.as_bool(),pcurve:rpcurve(r,field(c,"pcurve")?)?})
        }).collect::<Result<Vec<_>,_>>()).collect::<Result<Vec<_>,_>>()?;
        let face_name = field(f,"name")?.as_str().to_string();
        let name = match f.get("solid") {
            Some(s) if !s.as_str().is_empty() => crate::topo::FaceOrigin::under(s.as_str(),face_name),
            _ => crate::topo::FaceOrigin::face(face_name),
        };
        Ok(Face {surface:rsurface(r,field(f,"surface")?)?,reversed:field(f,"reversed")?.as_bool(),loops,name})
    }).collect::<Result<Vec<_>,_>>()?;
    let mut b = crate::topo::Editor::from_dump(vertices,edges,faces);
    if let Some(g) = j.get("given") {
        let given = rgivens(r,g)?;
        let mut e = b.edit();
        e.set_given(given);
        b = e.finish();
    }
    Ok(if j.get("certified").is_some_and(Json::as_bool) { crate::query::certify_shells(b) } else { b })
}

/// What an arrangement was given: its domain, the reach its candidates were met within where they
/// were (#847, a sweep cut from a blank), its candidates, the meetings given it (#810) and its
/// tolerance.
#[derive(Clone,Debug)]
pub struct Arrangement { pub domain: Brep,pub reach: Option<Brep>,pub candidates: Vec<Brep>,pub given: Vec<Given>,pub tol: f64 }

impl Arrangement {
    /// The arrangement run again (`boolean::arrangement_given`, or `arrangement_reached` within its
    /// reach) over the candidates `keep` keeps, with the meetings given it.
    pub fn replay(&self,keep: &[usize]) -> Result<Complex,KernelError> {
        let refs: Vec<&Brep> = keep.iter().map(|&k| &self.candidates[k]).collect();
        crate::util::warm::fresh(|| arrangement_reached(&self.domain,self.reach.as_ref(),&refs,&self.given,Tol::new(self.tol)))
    }
    /// Every candidate's index.
    pub(crate) fn all(&self) -> Vec<usize> { (0..self.candidates.len()).collect() }
}

/// The meetings given an arrangement (#810), each by its two surfaces, its curves exactly, and the
/// points where the two touch beside them (#942 F3; none written where there are none).
fn givens(out: &mut Written,given: &[Given]) -> Result<Json,KernelError> {
    Ok(Json::Arr(given.iter().map(|g| -> Result<Json,KernelError> {
        let mut fields = vec![("surfaces",Json::Arr(vec![surface(out,&g.surfaces[0])?,surface(out,&g.surfaces[1])?])),
            ("curves",Json::Arr(g.curves.iter().map(|c| curve(out,c)).collect::<Result<Vec<_>,_>>()?))];
        if !g.touches.is_empty() { fields.push(("touches",Json::Arr(g.touches.iter().map(|&p| v3(p)).collect()))) }
        Ok(Json::Obj(fields.into_iter().map(|(k,v)| (k.to_string(),v)).collect()))
    }).collect::<Result<Vec<_>,_>>()?))
}
fn rgivens(r: &mut Read,j: &Json) -> Result<Vec<Given>,KernelError> {
    j.arr().iter().map(|g| -> Result<Given,KernelError> {
        let s = field(g,"surfaces")?.arr();
        let touches = g.get("touches").map_or(Vec::new(),|t| t.arr().iter().map(rv3).collect());
        Ok(Given {surfaces:[rsurface(r,&s[0])?,rsurface(r,&s[1])?],curves:field(g,"curves")?.arr().iter().map(|c| rcurve(r,c)).collect::<Result<_,_>>()?,touches})
    }).collect()
}

/// **The arrangement written into `dir`**: `domain.json`, `reach.json` where it was met within one,
/// `candidate-<k>.json` each, and `arrangement.json` (the tolerance, the count, the meetings given
/// it (#810) by their two surfaces and their curves exactly, and `why`, what the build was refused
/// for).
pub fn dump(dir: &std::path::Path,domain: &Brep,reach: Option<&Brep>,candidates: &[&Brep],given: &[Given],tol: f64,why: &str)
    -> Result<(),KernelError> {
    let io = |e: std::io::Error| KernelError::failed(format!("sweep dump: {e}"));
    let out = &mut Written::default();
    std::fs::create_dir_all(dir).map_err(io)?;
    std::fs::write(dir.join("domain.json"),written(out,domain)?).map_err(io)?;
    if let Some(reach) = reach { std::fs::write(dir.join("reach.json"),written(out,reach)?).map_err(io)? }
    for (k,c) in candidates.iter().enumerate() { std::fs::write(dir.join(format!("candidate-{k}.json")),written(out,c)?).map_err(io)? }
    let meta = object([("tol",tol.into()),("candidates",candidates.len().into()),("given",givens(out,given)?),("why",why.into())]);
    std::fs::write(dir.join("arrangement.json"),meta.dump(Some(2))).map_err(io)
}

/// **`context`, each Boolean refused under it written where it says a failed build is**
/// (`Context::dump`; as it came where it says none): one directory each, `boolean-<k>` in the order
/// they were refused, for `load_boolean`. A lowering tries more ways than one, so a build that ends
/// well may refuse some; the last is the build's own refusal.
pub fn refusals(context: crate::util::context::Context) -> crate::util::context::Context {
    let Some(dir) = context.dump().map(std::path::Path::to_path_buf) else { return context };
    context.watching(move |what| {
        let Some(r) = what.downcast_ref::<Refused>() else { return };
        // (the first name not taken: two threads refusing at once take two)
        let mut k = 0;
        let made = std::fs::create_dir_all(&dir).and_then(|()| loop {
            let at = dir.join(format!("boolean-{k:03}"));
            match std::fs::create_dir(&at) {
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => k += 1,
                made => break made.map(|()| at),
            }
        });
        let wrote = made.map_err(|e| KernelError::failed(e.to_string())).and_then(|at| dump_boolean(&at,r));
        if let Err(e) = wrote { eprintln!("a refused Boolean's operands not written: {e}") }
    })
}

/// **A refused Boolean written into `dir`**: `a.json` and `b.json` its operands, and `boolean.json`
/// the operation, the tolerance, the meetings each operand gives, exactly, and why.
fn dump_boolean(dir: &std::path::Path,r: &Refused) -> Result<(),KernelError> {
    let io = |e: std::io::Error| KernelError::failed(format!("sweep dump: {e}"));
    let out = &mut Written::default();
    for (b,name) in r.operands.iter().zip(["a","b"]) { std::fs::write(dir.join(format!("{name}.json")),written(out,b)?).map_err(io)? }
    let op = match r.op { Op::Union => "union",Op::Cut => "cut",Op::Common => "common" };
    let given = r.operands.iter().map(|b| givens(out,b.given())).collect::<Result<Vec<_>,_>>()?;
    let meta = object([("op",op.into()),("tol",r.tol.into()),("given",Json::Arr(given)),("why",r.why.as_str().into())]);
    std::fs::write(dir.join("boolean.json"),meta.dump(Some(2))).map_err(io)
}

/// The Boolean `refusals` wrote into `dir`: `Refused::replay` makes it again.
pub fn load_boolean(dir: &std::path::Path) -> Result<Refused,KernelError> {
    let text = |name: &str| std::fs::read_to_string(dir.join(name)).map_err(|e| KernelError::failed(format!("sweep dump: {}: {e}",dir.join(name).display())));
    let r = &mut Read::default();
    let [a,b] = [read_in(r,&text("a.json")?)?,read_in(r,&text("b.json")?)?];
    let meta = parse(&text("boolean.json")?)?;
    let op = match field(&meta,"op")?.as_str() {
        "union" => Op::Union,"cut" => Op::Cut,"common" => Op::Common,
        _ => return Err(KernelError::failed("sweep dump: a Boolean of no operation it knows")),
    };
    let given = field(&meta,"given")?.arr().iter().map(|g| rgivens(r,g)).collect::<Result<Vec<_>,_>>()?;
    let mut given = given.into_iter();
    let operands = [a,b].map(|b| { let mut e = b.edit(); e.set_given(given.next().unwrap_or_default()); e.finish() });
    Ok(Refused {operands,op,tol:field(&meta,"tol")?.as_f64(),why:field(&meta,"why")?.as_str().to_string()})
}

/// The arrangement `dump` wrote into `dir`.
pub fn load(dir: &std::path::Path) -> Result<Arrangement,KernelError> {
    let io = |e: std::io::Error| KernelError::failed(format!("sweep dump: {}: {e}",dir.display()));
    let r = &mut Read::default();
    let meta = parse(&std::fs::read_to_string(dir.join("arrangement.json")).map_err(io)?)?;
    let n = field(&meta,"candidates")?.as_i64() as usize;
    let domain = read_in(r,&std::fs::read_to_string(dir.join("domain.json")).map_err(io)?)?;
    // (an arrangement met within no reach, or dumped before #847, has none)
    let reach = match std::fs::read_to_string(dir.join("reach.json")) {
        Ok(text) => Some(read_in(r,&text)?),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(io(e)),
    };
    let candidates = (0..n).map(|k| read_in(r,&std::fs::read_to_string(dir.join(format!("candidate-{k}.json"))).map_err(io)?)).collect::<Result<Vec<_>,_>>()?;
    // (an arrangement dumped before #810 gave none)
    let given = match meta.get("given") { None => Vec::new(),Some(g) => rgivens(r,g)? };
    Ok(Arrangement {domain,reach,candidates,given,tol:num(&meta,"tol")?})
}

/// **The fewest candidates whose arrangement still fails** (`fails` says of a replay whether it
/// does): each candidate dropped in turn and kept out wherever the arrangement fails without it,
/// until no one can be dropped — a set none of whose candidates can be left out, the smallest
/// Boolean to keep as a fast test. Starts from every candidate, which must fail.
pub fn reduce(a: &Arrangement,fails: &dyn Fn(&Result<Complex,KernelError>) -> bool) -> Vec<usize> {
    let mut keep = a.all();
    if !fails(&a.replay(&keep)) { return keep }
    loop {
        let before = keep.len();
        let mut k = 0;
        while k < keep.len() {
            let trial: Vec<usize> = keep.iter().copied().enumerate().filter(|&(i,_)| i != k).map(|(_,c)| c).collect();
            if fails(&a.replay(&trial)) { keep = trial } else { k += 1 }
        }
        if keep.len() == before { return keep }
    }
}

/// Where the context names a directory (`Context::dumping_to`, `SOLVENT_SWEEP_DUMP`), a failed
/// build's arrangement is written there.
pub(crate) fn dump_dir() -> Option<std::path::PathBuf> { crate::util::context::current().dump().map(std::path::Path::to_path_buf) }

/// A constant twist by its numbers.
fn screw(s: &crate::trajectory::Screw) -> Json {
    object([("origin",v3(s.origin)),("axis",v3(s.axis)),("ratio",s.ratio.into()),("advance",s.advance.into())])
}
fn rscrew(j: &Json) -> Result<crate::trajectory::Screw,KernelError> {
    Ok(crate::trajectory::Screw {origin:rv3(field(j,"origin")?),axis:rv3(field(j,"axis")?),ratio:num(j,"ratio")?,advance:num(j,"advance")?})
}

/// **A trajectory by its structure** (#942 F5): a constant twist, one seen from another, a twist
/// placed at a pose, and a frame carried along a B-spline (#942 T1d-ring: its curve exactly, its
/// home, which frame and its name, the grid it is integrated over made again from them) — what it is
/// made of exactly. A path of pieces (its joins checked to a tolerance not kept), a pace and any
/// other path read only by evaluating it are refused by name.
fn trajectory(t: &crate::trajectory::Trajectory) -> Result<Json,KernelError> {
    use crate::trajectory::Trajectory;
    Ok(match t {
        Trajectory::Twist(s) => { let mut o = screw(s); o.set("kind","twist".into()); o }
        Trajectory::Relative {source,observer} => object([("kind","relative".into()),("source",trajectory(source)?),("observer",trajectory(observer)?)]),
        Trajectory::Placed {twist,at} => object([("kind","placed".into()),("twist",screw(twist)),
            ("r",Json::Arr(at.r.iter().map(|row| reals(row)).collect())),("p",v3(at.p))]),
        Trajectory::Pieces(_) => return Err(KernelError::failed("sweep dump: a path of pieces is not written")),
        Trajectory::Paced {..} => return Err(KernelError::failed("sweep dump: a paced path is not written")),
        // (a frame carried along a B-spline by its curve and the frame's inputs, made again as it
        // was, #942 T1d-ring; any other path read only by evaluating it is refused)
        Trajectory::General(p) => match p.along() {
            Some((curve,home,frenet,name)) =>
                object([("kind","along".into()),("curve",bspline(&curve)),("home",home.into()),("frenet",frenet.into()),("name",name.into())]),
            None => return Err(KernelError::failed(format!("sweep dump: a path read only by evaluating it ({p:?}) is not written"))),
        },
    })
}
fn rtrajectory(j: &Json) -> Result<crate::trajectory::Trajectory,KernelError> {
    use crate::trajectory::{Pose,Trajectory};
    Ok(match field(j,"kind")?.as_str() {
        "twist" => Trajectory::Twist(rscrew(j)?),
        "relative" => Trajectory::Relative {source:Box::new(rtrajectory(field(j,"source")?)?),observer:Box::new(rtrajectory(field(j,"observer")?)?)},
        "placed" => {
            let rows = field(j,"r")?.arr();
            let r = std::array::from_fn(|k| { let x = rreals(&rows[k]); [x[0],x[1],x[2]] });
            Trajectory::Placed {twist:rscrew(field(j,"twist")?)?,at:Pose {r,p:rv3(field(j,"p")?)}}
        }
        "along" => {
            use crate::trajectory::Along;
            let along = Along::from(rbspline(field(j,"curve")?)?,num(j,"home")?,field(j,"frenet")?.as_bool(),field(j,"name")?.as_str())
                .map_err(|e| e.saying(|m| format!("sweep dump: a frame along a curve not made again: {}",m)))?;
            Trajectory::General(Arc::new(along))
        }
        k => return Err(KernelError::failed(format!("sweep dump: a trajectory of kind `{k}`"))),
    })
}

/// **What a trim was given** (#942 F5): the tool, the motion and the roll membership reads the
/// sweep by, the candidates, the meetings given them, the bar the tool is meshed within, the
/// tolerance and how the trim reads (`trim::Trim`) — so a trim is run again apart from whatever made
/// its candidates (the general road's walls, a ring's fitted tubes, a fit of 100 s).
#[derive(Clone,Debug)]
pub struct Trimming {
    pub tool: Brep,pub path: crate::trajectory::Trajectory,pub roll: [f64;2],pub candidates: Vec<Brep>,pub given: Vec<Given>,
    pub bar: f64,pub tol: f64,pub trim: super::trim::Trim,
}

impl Trimming {
    /// The trim run again (`trim::trimmed`), checked and judged as the build was.
    pub fn replay(&self) -> Result<(Brep,super::trim::Report),super::closed::Unbuilt> {
        super::trim::trimmed(&self.tool,&self.path,self.roll,&self.candidates,&self.given,self.bar,self.tol,self.trim)
    }

    /// The candidates' faces whose surfaces pass within `within` of `p`, nearest first.
    pub(crate) fn faces_near(&self,p: V,within: f64) -> Vec<Near> {
        let mut out: Vec<Near> = self.candidates.iter().enumerate().flat_map(|(c,b)| b.faces().iter().enumerate().map(move |(f,face)| (c,f,face)))
            .filter_map(|(candidate,face,f)| {
                let off = f.surface.implicit(p);
                (off.abs() <= within).then(|| Near {candidate,face,kind:f.surface.kind(),name:f.name.joined(),off})
            }).collect();
        out.sort_by(|a,b| a.off.abs().total_cmp(&b.off.abs()));
        out
    }

    /// **Where the sweep's boundary crosses a line** (#942 F5): membership read at `steps` points
    /// along `at + s·dir`, `s` over `[−reach, reach]`; wherever it changes, the change halved to the
    /// tolerance, and the candidates' faces passing within a thousandth of `reach` of it — the surface
    /// the true boundary lies on, and how far each candidate stands off it.
    pub fn boundary_along(&self,at: V,dir: V,reach: f64,steps: usize) -> Result<Vec<Crossing>,KernelError> {
        use super::member::{Solid,Swept};
        use crate::util::space::{add,scale};
        let solid = Solid::new(&self.tool,self.bar,1.)?;
        let swept = Swept::new(&solid,&self.path,self.roll);
        let point = |s: f64| add(at,scale(dir,s));
        let read = |s: f64| swept.member(point(s)).ok();
        let steps = steps.max(1);
        let mut out = Vec::new();
        let mut last = (-reach,read(-reach));
        for k in 1..=steps {
            let s = -reach+2.*reach*k as f64/steps as f64;
            let here = read(s);
            if here != last.1 {
                let (mut lo,mut hi) = (last.0,s);
                while hi-lo > self.tol { let m = 0.5*(lo+hi); if read(m) == last.1 { lo = m } else { hi = m } }
                let x = point(0.5*(lo+hi));
                out.push(Crossing {at:x,from:last.1,to:here,on:self.faces_near(x,1e-3*reach)});
            }
            last = (s,here);
        }
        Ok(out)
    }

    /// **What passes near `p`** (#942 F5): the candidates' faces within `within` of it
    /// (`faces_near`), their edges within `within` (each by its nearest of 256 points along it), and
    /// the given meetings' curves within `within` (each by its own foot of `p`).
    pub fn through(&self,p: V,within: f64) -> Through {
        use crate::util::space::distance;
        let mut edges = Vec::new();
        for (c,b) in self.candidates.iter().enumerate() {
            for (e,edge) in b.edges().iter().enumerate() {
                let EdgeCurve::Curve(cv) = &edge.curve else { continue };
                let d = (0..=256).map(|k| distance(cv.point(edge.t[0]+(edge.t[1]-edge.t[0])*k as f64/256.),p)).fold(f64::INFINITY,f64::min);
                if d <= within { edges.push((c,e,cv.kind(),d)) }
            }
        }
        let mut given = Vec::new();
        for (g,m) in self.given.iter().enumerate() {
            for c in &m.curves {
                let d = distance(c.point(c.inverse(p)),p);
                if d <= within { given.push((g,[m.surfaces[0].kind(),m.surfaces[1].kind()],c.kind(),d)) }
            }
        }
        Through {faces:self.faces_near(p,within),edges,given}
    }
}

/// A candidate's face passing near a point: which candidate and face, its surface's kind, its name,
/// and the surface's signed distance there (`Surface::implicit`).
#[derive(Clone,Debug)]
pub struct Near { pub candidate: usize,pub face: usize,pub kind: &'static str,pub name: String,pub off: f64 }

/// Where membership changes along a line (`Trimming::boundary_along`): the point, membership before
/// and after it (`None` where it did not settle), and the faces passing near it.
#[derive(Clone,Debug)]
pub struct Crossing { pub at: V,pub from: Option<bool>,pub to: Option<bool>,pub on: Vec<Near> }

/// What passes near a point (`Trimming::through`): the candidates' faces, their edges (candidate,
/// edge, the curve's kind, how near) and the given meetings' curves (meeting, its two surfaces'
/// kinds, the curve's kind, how near).
#[derive(Clone,Debug)]
pub struct Through { pub faces: Vec<Near>,pub edges: Vec<(usize,usize,&'static str,f64)>,pub given: Vec<(usize,[&'static str;2],&'static str,f64)> }

/// **A trim written into `dir`**: `tool.json`, `candidate-<k>.json` each, and `trim.json` (the
/// tolerance, the bar, the roll, the trim's reading, the trajectory, the meetings given and `why`,
/// what the build was refused for).
#[allow(clippy::too_many_arguments)]
pub fn dump_trim(dir: &std::path::Path,tool: &Brep,path: &crate::trajectory::Trajectory,roll: [f64;2],candidates: &[Brep],given: &[Given],
    bar: f64,tol: f64,trim: super::trim::Trim,why: &str) -> Result<(),KernelError> {
    let io = |e: std::io::Error| KernelError::failed(format!("sweep dump: {e}"));
    let out = &mut Written::default();
    let path = trajectory(path)?;
    std::fs::create_dir_all(dir).map_err(io)?;
    std::fs::write(dir.join("tool.json"),written(out,tool)?).map_err(io)?;
    for (k,c) in candidates.iter().enumerate() { std::fs::write(dir.join(format!("candidate-{k}.json")),written(out,c)?).map_err(io)? }
    let reading = object([("resolution",trim.resolution.into()),("hair",trim.hair.into()),("plug",if trim.plug { 1. } else { 0. }.into()),
        ("by_burial",if trim.by_burial { 1. } else { 0. }.into()),
        ("reach",trim.reach.map_or(Json::Null,|r| match r {
            super::trim::Reach::Box(lo,hi) => Json::Arr(vec![v3(lo),v3(hi)]),
            super::trim::Reach::Turned {o,z,inner,r,span,lean} => object([("o",v3(o)),("z",v3(z)),("inner",inner.into()),("r",r.into()),("span",reals(&span)),
                ("lean",reals(&lean))]),
            super::trim::Reach::Sector {o,z,x,inner,r,span,lean,from,pitch} => object([("o",v3(o)),("z",v3(z)),("x",v3(x)),("inner",inner.into()),("r",r.into()),
                ("span",reals(&span)),("lean",reals(&lean)),("from",from.into()),("pitch",pitch.into())]),
            super::trim::Reach::Shell {o,z,x,inner,r} => object([("shell",true.into()),("o",v3(o)),("z",v3(z)),("x",v3(x)),("inner",inner.into()),("r",r.into())]),
        }))]);
    let meta = object([("tol",tol.into()),("bar",bar.into()),("roll",reals(&roll)),("trim",reading),("trajectory",path),
        ("candidates",candidates.len().into()),("given",givens(out,given)?),("why",why.into())]);
    std::fs::write(dir.join("trim.json"),meta.dump(Some(2))).map_err(io)
}

/// The trim `dump_trim` wrote into `dir`.
pub fn load_trim(dir: &std::path::Path) -> Result<Trimming,KernelError> {
    let io = |e: std::io::Error| KernelError::failed(format!("sweep dump: {}: {e}",dir.display()));
    let r = &mut Read::default();
    let meta = parse(&std::fs::read_to_string(dir.join("trim.json")).map_err(io)?)?;
    let n = field(&meta,"candidates")?.as_i64() as usize;
    let tool = read_in(r,&std::fs::read_to_string(dir.join("tool.json")).map_err(io)?)?;
    let candidates = (0..n).map(|k| read_in(r,&std::fs::read_to_string(dir.join(format!("candidate-{k}.json"))).map_err(io)?)).collect::<Result<Vec<_>,_>>()?;
    let t = field(&meta,"trim")?;
    // (a box its two corners; a cylinder about an axis its line, radius and span along it, and the
    // radius of its hole where it is a ring — none in a dump written before rings were — and the
    // lean of its ends, none in one written before they leaned)
    let reach = match field(t,"reach")? {
        Json::Null => None,
        r @ Json::Arr(_) => { let r = r.arr(); Some(super::trim::Reach::Box(rv3(&r[0]),rv3(&r[1]))) }
        r if field(r,"shell").is_ok() => Some(super::trim::Reach::Shell {o:rv3(field(r,"o")?),z:rv3(field(r,"z")?),x:rv3(field(r,"x")?),
            inner:num(r,"inner")?,r:num(r,"r")?}),
        r if field(r,"x").is_ok() => Some(super::trim::Reach::Sector {o:rv3(field(r,"o")?),z:rv3(field(r,"z")?),x:rv3(field(r,"x")?),
            inner:num(r,"inner").unwrap_or(0.),r:num(r,"r")?,span:pair(r,"span")?,lean:pair(r,"lean").unwrap_or([0.;2]),from:num(r,"from")?,pitch:num(r,"pitch")?}),
        r => Some(super::trim::Reach::Turned {o:rv3(field(r,"o")?),z:rv3(field(r,"z")?),inner:num(r,"inner").unwrap_or(0.),r:num(r,"r")?,
            span:pair(r,"span")?,lean:pair(r,"lean").unwrap_or([0.;2])}),
    };
    let trim = super::trim::Trim {resolution:num(t,"resolution")?,hair:num(t,"hair")?,reach,plug:num(t,"plug").is_ok_and(|x| x != 0.),
        by_burial:num(t,"by_burial").is_ok_and(|x| x != 0.)};
    Ok(Trimming {tool,path:rtrajectory(field(&meta,"trajectory")?)?,roll:pair(&meta,"roll")?,candidates,given:rgivens(r,field(&meta,"given")?)?,
        bar:num(&meta,"bar")?,tol:num(&meta,"tol")?,trim})
}
