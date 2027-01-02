//! A B-rep written as STEP (ISO 10303-21, AP214's advanced B-rep): the product and units a
//! reader expects (millimetres, radians), a manifold solid on one closed shell for each lump of
//! the body (`lumps`), its voids a `BREP_WITH_VOIDS`'s, its faces on their exact surfaces (a
//! surface swept or turned from a line, a conic or a spline as STEP's own) and its edges on their
//! exact curves; a traced curve written as the cubic
//! within `Fit::bar` of it, in as few pieces as that allows; every edge's curve in each face
//! that uses it (its pcurve, a seam's two) written beside it, so a reader need not project its
//! own, where it can be in at most `3 MOST + 1` points; a pole's degenerate edge left out of its
//! loop, as a reader rebuilds it; and an uncertainty stated no less than what it all holds.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
pub(crate) mod cusp;
use super::geom::{cone_written,Curve,Frame,Surface,V};
use std::sync::Arc;
use super::topo::{Brep,EdgeCurve,EdgeId,FaceId};
use crate::util::space::{add,cross,distance,dot,norm,scale};
use std::fmt::Write;
// a face's net and the fits of a loft, a tube and a family wall are the fit's (#1079), named here as
// they always were
pub use super::fit::{blend_net,face_net,family_net,tube_net,OnNet,EXACT,FIT};
pub(crate) use super::fit::{stretch,stretch_box,stretch_poles};

/// A real as STEP writes one: shortest round-trip digits, a decimal point, `E` for the exponent.
fn real(x: f64) -> String { let mut s = String::new(); push_real(&mut s,x); s }

/// `real`, written onto the end of `out`: a net's poles are millions of numbers (a sheet graded to
/// 944 × 849), each written where it goes rather than made and copied.
fn push_real(out: &mut String,x: f64) {
    let x = if x == 0. { 0. } else { x };
    let start = out.len();
    let _ = write!(out,"{x:?}");
    match out[start..].find('e') {
        Some(e) => {
            let e = start+e;
            let dot = out[start..e].contains('.');
            let exponent: String = out[e+1..].to_string();
            out.truncate(e);
            if !dot { out.push('.') }
            out.push('E');
            out.push_str(&exponent);
        }
        None => if !out[start..].contains('.') { out.push('.') },
    }
}

struct Out { text: String,next: usize }

impl Out {
    fn add(&mut self,entity: String) -> usize {
        let id = self.next;
        self.next += 1;
        let _ = writeln!(self.text,"#{id} = {entity};");
        id
    }
    /// An id kept for an entity written later (`put`): one others refer to before what it says
    /// is known (the context, whose uncertainty is the most the solids written in it hold).
    fn reserve(&mut self) -> usize { let id = self.next; self.next += 1; id }
    fn put(&mut self,id: usize,entity: String) { let _ = writeln!(self.text,"#{id} = {entity};"); }
    fn point(&mut self,p: V) -> usize {
        let id = self.next;
        self.next += 1;
        let _ = write!(self.text,"#{id} = CARTESIAN_POINT('',(");
        for (k,&x) in p.iter().enumerate() { if k > 0 { self.text.push(',') } push_real(&mut self.text,x) }
        self.text.push_str("));\n");
        id
    }
    fn direction(&mut self,d: V) -> usize { self.add(format!("DIRECTION('',({},{},{}))",real(d[0]),real(d[1]),real(d[2]))) }
    fn placement(&mut self,f: &Frame) -> usize {
        let (o,z,x) = (self.point(f.o),self.direction(f.z),self.direction(f.x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
    /// A surface written as itself, and how far the file's stands off it (a swept surface's fitted
    /// curve's miss; else nought).
    fn surface(&mut self,s: &Surface,fit: Fit) -> Result<(usize,f64),KernelError> {
        match s {
            Surface::Extrusion(f,c) => {
                let (c,off) = self.swept(c,fit)?;
                let d = self.direction(f.z);
                let v = self.add(format!("VECTOR('',#{d},1.)"));
                return Ok((self.add(format!("SURFACE_OF_LINEAR_EXTRUSION('',#{c},#{v})")),off))
            }
            Surface::Revolution(f,c) => {
                let (c,off) = self.swept(c,fit)?;
                let (o,z) = (self.point(f.o),self.direction(f.z));
                let a = self.add(format!("AXIS1_PLACEMENT('',#{o},#{z})"));
                return Ok((self.add(format!("SURFACE_OF_REVOLUTION('',#{c},#{a})")),off))
            }
            _ => {}
        }
        Ok((match *s {
            Surface::Plane(f) => { let a = self.placement(&f); self.add(format!("PLANE('',#{a})")) }
            Surface::Cylinder(f,r) => { let a = self.placement(&f); self.add(format!("CYLINDRICAL_SURFACE('',#{a},{})",real(r))) }
            Surface::Cone(f,r,a) => {
                // STEP's semi-angle and radius are no less than nothing (`cone_written`)
                let (f,r,_) = cone_written(f,r,a);
                let p = self.placement(&f);
                self.add(format!("CONICAL_SURFACE('',#{p},{},{})",real(r),real(a.abs())))
            }
            Surface::Sphere(f,r) => { let a = self.placement(&f); self.add(format!("SPHERICAL_SURFACE('',#{a},{})",real(r))) }
            // a toroidal surface's radii are positive lengths: the kernel's torus of negative major
            // radius, a spindle torus's lemon, is the standard's degenerate torus of major radius
            // `−big` whose inner part it is (`select_outer` false), its parameters `(u + π, π − v)`
            // and its normal turned (`step_uv`, `turned`)
            Surface::Torus(f,big,r) if big < 0. => {
                let a = self.placement(&f);
                self.add(format!("DEGENERATE_TOROIDAL_SURFACE('',#{a},{},{},.F.)",real(-big),real(r)))
            }
            Surface::Torus(f,big,r) => {
                let a = self.placement(&f);
                self.add(format!("TOROIDAL_SURFACE('',#{a},{},{})",real(big),real(r)))
            }
            // (written above, or as its face's net: `solid` writes a face here only where
            // `face_net` gives none, and it gives one for each of these)
            Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Defined(..) | Surface::BSpline(..)
                | Surface::Affine(..) | Surface::Tube(..) => return Err(KernelError::failed(format!("a {} written as no net",s.kind()))),
            // a sheet's offset read from a file (`OFFSET_SURFACE` of a net), written so again:
            // `S + d N`, `N` the unit `S_u × S_v`, as the standard's and the reader's
            Surface::Offset(_,ref n,d) => {
                let basis = self.net(n);
                self.add(format!("OFFSET_SURFACE('',#{basis},{},.F.)",real(d)))
            }
        },0.))
    }
    /// A B-spline surface, rational where it has weights: the complex entity, its parts in the
    /// alphabetical order the standard asks.
    fn net(&mut self,net: &super::nurbs::Net) -> usize {
        let rows: Vec<String> = net.poles.iter().map(|col| {
            let mut row = String::with_capacity(8*col.len()+2);
            row.push('(');
            for (k,&p) in col.iter().enumerate() { if k > 0 { row.push(',') } let _ = write!(row,"#{}",self.point(p)); }
            row.push(')');
            row
        }).collect();
        let (uk,vk) = (super::nurbs::distinct(&net.uknots),super::nurbs::distinct(&net.vknots));
        let list = |k: &[(f64,usize)],f: &dyn Fn(&(f64,usize)) -> String| k.iter().map(f).collect::<Vec<_>>().join(",");
        if let Some(w) = &net.weights {
            let w: Vec<String> = w.iter().map(|r| format!("({})",r.iter().map(|&w| real(w)).collect::<Vec<_>>().join(","))).collect();
            return self.add(format!("( BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},({}),.UNSPECIFIED.,.F.,.F.,.F.) \
                B_SPLINE_SURFACE_WITH_KNOTS(({}),({}),({}),({}),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() \
                RATIONAL_B_SPLINE_SURFACE(({})) REPRESENTATION_ITEM('') SURFACE() )",
                net.du,net.dv,rows.join(","),list(&uk,&|k| k.1.to_string()),list(&vk,&|k| k.1.to_string()),
                list(&uk,&|k| real(k.0)),list(&vk,&|k| real(k.0)),w.join(",")))
        }
        self.add(format!("B_SPLINE_SURFACE_WITH_KNOTS('',{},{},({}),.UNSPECIFIED.,.F.,.F.,.F.,({}),({}),({}),({}),.UNSPECIFIED.)",
            net.du,net.dv,rows.join(","),list(&uk,&|k| k.1.to_string()),list(&vk,&|k| k.1.to_string()),
            list(&uk,&|k| real(k.0)),list(&vk,&|k| real(k.0))))
    }
    /// **The curve a swept surface sweeps, written as itself** (#993 stage 2), and how far the
    /// file's stands off it: a B-spline (as a profile gives one), and a line, a circle or an
    /// ellipse (as a file read gives one: `SURFACE_OF_LINEAR_EXTRUSION` and
    /// `SURFACE_OF_REVOLUTION` take any curve, and sweep it over its own parameter as the kernel's
    /// `Extrusion` and `Revolution` do, so the face's parameters are the file's and its pcurves are
    /// written in them unchanged); refused for any other curve, which no reading or construction
    /// sweeps.
    fn swept(&mut self,c: &Curve,fit: Fit) -> Result<(usize,f64),KernelError> {
        // a curve read exactly in a frame (a turned contact's meridian, #780 C3; a slid torus's
        // contour, #805), which no entity of the standard writes: the cubic through it over its
        // span, fitted within `FIT` (an offset's within the tolerance asked, `tighter`), its knots its own
        // parameters
        if let Some(span) = c.exact_span() { return fitted(self,c,span,whose(c),tighter(fit,c)) }
        Ok((match c {
            Curve::BSpline(b) => {
                let ids: Vec<String> = b.poles.iter().map(|&p| format!("#{}",self.point(p))).collect();
                spline(self,b.degree,&ids,&b.knots,b.weights.as_deref())
            }
            // (its vector the line's own `d`, a unit direction and its length, so its parameter is
            // the line's: `p + t d`)
            Curve::Line {p,d} => {
                let l = norm(*d);
                if !(l > 0. && l.is_finite()) { return Err(KernelError::failed("a swept surface's line has no direction")) }
                let (p,d) = (self.point(*p),self.direction(scale(*d,1./l)));
                let v = self.add(format!("VECTOR('',#{d},{})",real(l)));
                self.add(format!("LINE('',#{p},#{v})"))
            }
            Curve::Circle(f,r) => { let a = self.placement(f); self.add(format!("CIRCLE('',#{a},{})",real(*r))) }
            Curve::Ellipse(f,a,b) => { let p = self.placement(f); self.add(format!("ELLIPSE('',#{p},{},{})",real(*a),real(*b))) }
            other => return Err(KernelError::failed(format!("a surface swept or turned from a {} curve has no entity of the standard to write it",other.kind()))),
        },0.))
    }
}

/// Whose curve `c` is, as a fitted curve's refusal names it.
fn whose(c: &Curve) -> &'static str {
    match c {
        Curve::Defined(d) => d.whose(),
        _ => "a face family's" }
}

/// The spline through `f` over `[0, 1]` and how far it misses: the cubic within `bar`, and where
/// none of `fit_curve`'s spans is (a helix of thirty turns and more), the quintic, which wants far
/// fewer; the cubic again where neither is.
fn smooth(f: &dyn Fn(f64) -> V,bar: f64) -> Option<(super::nurbs::BSpline,f64)> {
    let cubic = super::nurbs::fit_curve(f,3,8,bar)?;
    if cubic.1 <= bar { return Some(cubic) }
    match super::nurbs::fit_curve(f,5,8,bar) { Some(q) if q.1 <= bar => Some(q),_ => Some(cubic) }
}

/// **The bar an offset's curve is asked to first** (#2017): a tolerance stated, where it is finer than
/// `FIT`, of an edge moved with its face (`parallel`) and of the profile of a swept or turned face moved
/// (`plane_parallel`). None for any other curve, which `FIT` holds.
fn tighter(fit: Fit,c: &Curve) -> Option<f64> {
    let (Fit::Within(_),Curve::Defined(d)) = (fit,c) else { return None };
    let offset = d.of::<crate::parallel::Parallel>().is_some() || d.of::<crate::plane_parallel::PlaneParallel>().is_some();
    (offset && fit.bar() < FIT).then(|| fit.bar())
}

/// **`c` over `[t0, t1]` as the spline through it** (`smooth`), fitted within `FIT`, or `within` where one
/// is given and a spline holds it (a curve no entity of the standard writes: a family's rail or rim, an
/// affine image, a screwed sheet's cut, a turned contact's meridian), its knots the curve's own
/// parameters, and how far it was measured off; refused naming `whose` it is.
fn fitted(o: &mut Out,c: &Curve,t: [f64;2],whose: &str,within: Option<f64>) -> Result<(usize,f64),KernelError> {
    let (fit,miss) = match within.and_then(|bar| fitted_spline_to(c,t,whose,bar).ok()) {
        Some(fitted) => fitted,
        None => fitted_spline(c,t,whose)?,
    };
    let ids: Vec<String> = fit.poles.iter().map(|&p| format!("#{}",o.point(p))).collect();
    Ok((spline(o,fit.degree,&ids,&fit.knots,None),miss))
}

/// The spline `fitted` writes: `c` over `[t0, t1]` within `FIT`, its knots the curve's own
/// parameters, and how far it was measured off; what any other file that has no entity for a curve
/// (a DXF outline's) writes of it too. Refused naming `whose` it is.
pub fn fitted_spline(c: &Curve,t: [f64;2],whose: &str) -> Result<(super::nurbs::BSpline,f64),KernelError> {
    fitted_spline_to(c,t,whose,FIT)
}

fn fitted_spline_to(c: &Curve,[t0,t1]: [f64;2],whose: &str,bar: f64) -> Result<(super::nurbs::BSpline,f64),KernelError> {
    Ok(match smooth(&|f| c.point(t0+(t1-t0)*f),bar) {
        Some((mut fit,err)) if err <= bar => { for k in &mut fit.knots { *k = t0+(t1-t0)**k; } (fit,err) }
        // (a curve that turns at its breaks — a family's rail at its stations' joints — fitted
        // stretch by stretch between them, the stretches joined in value)
        Some((_,err)) => match fitted_stretches(c,[t0,t1],bar) {
            Some((fit,miss)) if miss <= bar => (fit,miss),
            _ => return Err(KernelError::failed(format!("{whose} {} is fitted no nearer than {err:.3e} mm, past the file's {bar:e}",c.kind()))),
        },
        None => return Err(KernelError::failed(format!("{whose} {} could not be fitted (it is degenerate)",c.kind()))),
    })
}

/// `c` over `[t0, t1]` as cubics fitted between its breaks (`Curve::breaks`), joined where they
/// meet with a triple knot (each stretch's end its point there), its knots the curve's own
/// parameters; and the most any stretch misses by. `None` where it has no break inside.
fn fitted_stretches(c: &Curve,[t0,t1]: [f64;2],bar: f64) -> Option<(super::nurbs::BSpline,f64)> {
    let mut stops: Vec<f64> = c.breaks([t0,t1]).into_iter().filter(|&k| k > t0 && k < t1).collect();
    if stops.is_empty() { return None }
    stops.sort_by(f64::total_cmp);
    stops.dedup();
    stops.insert(0,t0);
    stops.push(t1);
    let mut joined: Option<super::nurbs::BSpline> = None;
    let mut most = 0f64;
    for w in stops.windows(2) {
        let (a,z) = (w[0],w[1]);
        let (mut fit,err) = super::nurbs::fit_curve(&|f| c.point(a+(z-a)*f),3,4,bar)?;
        most = most.max(err);
        for k in &mut fit.knots { *k = a+(z-a)**k; }
        fit.forget();
        joined = Some(match joined {
            None => fit,
            Some(mut all) => {
                if all.degree != fit.degree { return None }
                let p = all.degree;
                all.knots.pop();
                all.knots.extend_from_slice(&fit.knots[p+1..]);
                all.poles.extend_from_slice(&fit.poles[1..]);
                all.forget();
                all
            }
        });
    }
    joined.map(|j| (j,most))
}

/// A B-spline of `degree` through the poles `ids` over the full knot vector `knots` (written as
/// its distinct knots and their multiplicities), rational where it has `weights`: the complex
/// entity, its parts in the alphabetical order the standard asks.
fn spline(o: &mut Out,degree: usize,ids: &[String],knots: &[f64],weights: Option<&[f64]>) -> usize {
    let distinct = super::nurbs::distinct(knots);
    let mults: Vec<String> = distinct.iter().map(|d| d.1.to_string()).collect();
    let ks: Vec<String> = distinct.iter().map(|d| real(d.0)).collect();
    if let Some(w) = weights {
        let w: Vec<String> = w.iter().map(|&w| real(w)).collect();
        return o.add(format!("( BOUNDED_CURVE() B_SPLINE_CURVE({degree},({}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({}),({}),.UNSPECIFIED.) \
            CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({})) REPRESENTATION_ITEM('') )",ids.join(","),mults.join(","),ks.join(","),w.join(",")))
    }
    o.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',{degree},({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
        ids.join(","),mults.join(","),ks.join(",")))
}

/// The parameters of a stretch of a curve at which `at` (a point, in space or in a face's
/// parameters) may be joined by chords mapped within `tol` of the curve at their quarters (where
/// the curve bends inside a chord its middle may lie on it) and at every mark of the curve they
/// span (`Curve::marks`; `off` measures a chord's point at a parameter): the curve's own breaks
/// between the ends (`Curve::breaks`; a traced curve's points), the eighths of any other, and more
/// wherever a chord strays.
/// `None` past `MOST` points: a polyline the file would carry in millions of points (a pcurve on
/// a toolpath's net within 1e-7 mm, 2.5 million) is not written.
fn samples(c: &Curve,t: [f64;2],tol: f64,off: &dyn Fn(f64,f64,f64) -> f64) -> Option<Vec<f64>> {
    let marks = c.marks(t);
    let mut ts: Vec<f64> = vec![t[0]];
    ts.extend(c.breaks(t));
    if !matches!(c,Curve::Traced(_)) {
        ts.extend((1..8).map(|k| t[0]+(t[1]-t[0])*k as f64/8.));
        ts.retain(|&x| x == t[0] || (x-t[0])*(t[1]-x) > 0.);
        ts.sort_by(|x,y| ((x-t[0])*(t[1]-t[0])).total_cmp(&((y-t[0])*(t[1]-t[0]))));
        ts.dedup();
    }
    ts.push(t[1]);
    let mut out = vec![t[0]];
    for w in ts.windows(2) {
        let mut stack = vec![(w[0],w[1],0)];
        while let Some((a,z,depth)) = stack.pop() {
            let m = (a+z)/2.;
            let spanned = &marks[marks.partition_point(|x| x.0 <= a)..marks.partition_point(|x| x.0 < z)];
            if depth < 24 && ([0.25,0.5,0.75].iter().any(|s| off(a,z,a+s*(z-a)) > tol) || spanned.iter().any(|x| off(a,z,x.0) > tol)) { stack.push((m,z,depth+1)); stack.push((a,m,depth+1)); }
            else { out.push(z); }
            if out.len()+stack.len() > MOST+1 { return None }
        }
    }
    Some(out)
}

/// **The most pieces a curve the file fits is written in** (#993 stage 1): a cubic's (`hermite_fit`,
/// three poles a piece) or a polyline's (`samples`, a point a piece). So no edge's curve, in space
/// or in a face's parameters, is written in more than `3 MOST + 1` points: past it a pcurve is
/// left out (a reader puts the edge on the face itself, as it does where a file writes none), and a
/// traced curve no cubic of `MOST` pieces holds within the fit's bar — one with a kink beside a
/// touch — is written as the cubic within the least bar `MOST` pieces hold, which the file then
/// states (`write_stating`). (#1034: it was a polyline there, and every trace fell to that while
/// its parameter stepped its pace at every point; it runs evenly along it now.)
pub const MOST: usize = 4096;

/// A B-spline surface's numbers as a reader of the file compares them: its degrees, the size of
/// its net, its distinct knots' counts, whether rational, the knots and their multiplicities along
/// `u` then `v`, then its poles by `u` then `v`, and a rational one's weights in the same order.
pub(crate) fn net_numbers(net: &super::nurbs::Net) -> Vec<f64> {
    let (uk,vk) = (super::nurbs::distinct(&net.uknots),super::nurbs::distinct(&net.vknots));
    let rational = if net.is_rational() { 1. } else { 0. };
    let mut out = vec![net.du as f64,net.dv as f64,net.poles.len() as f64,net.poles[0].len() as f64,uk.len() as f64,vk.len() as f64,rational];
    out.extend(uk.iter().map(|k| k.0)); out.extend(uk.iter().map(|k| k.1 as f64));
    out.extend(vk.iter().map(|k| k.0)); out.extend(vk.iter().map(|k| k.1 as f64));
    for col in &net.poles { for p in col { out.extend(p); } }
    if let Some(w) = &net.weights { for col in w { out.extend(col); } }
    out
}

/// A degree-one B-spline through `pts` with the knots `ts` (its parameter the curve's own).
fn bspline(o: &mut Out,pts: &[String],ts: &[f64]) -> usize {
    let n = pts.len();
    let knots: Vec<String> = ts.iter().map(|&t| real(t)).collect();
    let mults: Vec<String> = (0..n).map(|k| if k == 0 || k == n-1 { "2".into() } else { "1".into() }).collect();
    o.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',1,({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
        pts.join(","),mults.join(","),knots.join(",")))
}

/// **A face's parameters as STEP's surface reads them** (ISO 10303-42): the same, but on a cone.
/// The kernel's cone runs `v` along its generator (OCCT's `Geom_ConicalSurface`); the standard's
/// `conical_surface` runs it along the axis, `C + (R + v tan α)(cos u x + sin u y) + v z`, so the
/// file's `v` is the kernel's times `cos α`, less how far back the file places it
/// (`cone_written`) — and on a cone written about its reversed axis both run the other way. Each
/// is affine, so a line, a spline's poles and a fitted cubic's are carried exactly. (An affine image's parameters are its net's, `OnNet::uv`.)
/// A lemon (a torus of negative major radius `−B`) is written as the degenerate torus of major
/// radius `B`, whose point at `(u + π, π − v)` is the kernel's at `(u, v)`.
fn step_uv(s: &Surface,uv: super::geom::Uv) -> [f64;2] {
    use std::f64::consts::PI;
    match *s {
        Surface::Cone(f,r,a) => {
            let (c,(_,_,back)) = (a.dcos(),cone_written(f,r,a));
            let w = uv[1]*c-back;
            if a < 0. { [-uv[0],-w] } else { [uv[0],w] }
        }
        Surface::Torus(_,big,_) if big < 0. => [uv[0]+PI,PI-uv[1]],
        _ => uv,
    }
}

/// **Whether the surface the file writes for `s` runs against it**: its normal `S_u × S_v` the
/// kernel's turned, so a face on it is written with its sense turned — a lemon's degenerate torus,
/// whose `v` runs the other way (`step_uv`).
pub(crate) fn turned(s: &Surface) -> bool { matches!(*s,Surface::Torus(_,big,_) if big < 0.) }

/// **Every face's net as the file writes it** (`face_net`), **the faces on one sheet's net that
/// share no edge written on one stretch of it**, the least box holding theirs: each face's own
/// stretch of a net its window's faces lie on (#1013) wrote the poles where their boxes overlap
/// once a face — 242 thousand for the crossed tori's forward sweep, of 136 thousand in its nets.
/// Faces are taken in the order written (`written_order`), each into the first stretch of its net
/// none of whose faces it shares an edge with, where the stretch then holds no more poles than the
/// two apart; else a stretch of its own. Two faces sharing an edge are never on one surface: on a
/// sheet's double curve the edge's two pcurves lie on two layers of the net, and only their
/// surfaces tell a reader which is whose. Nor two faces of two lumps (`written_lumps`): each solid
/// is read on its own surfaces. Faces not on a sheet's net as `face_net` writes them.
pub fn face_nets(b: &Brep) -> Vec<Option<Result<OnNet,KernelError>>> {
    let mut out: Vec<Option<Result<OnNet,KernelError>>> = Vec::with_capacity(b.faces().len());
    // (each stretch: its net and frame, its faces' lump, the box, and its faces' edges)
    struct Stretch { net: Arc<super::nurbs::Net>,frame: Frame,lump: usize,at: Option<[[f64;2];2]>,edges: std::collections::BTreeSet<EdgeId> }
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut on: Vec<Option<usize>> = vec![None;b.faces().len()];
    let mut lump = vec![0;b.faces().len()];
    let lumps = written_lumps(b);
    for (k,l) in lumps.iter().enumerate() { for fi in l.faces() { lump[fi] = k; } }
    // (in the order the file writes them: the stretches the same however `b` orders its faces)
    for fi in lumps.iter().flat_map(Lump::faces) {
        let f = &b.faces()[fi];
        let Surface::BSpline(g,n) = &f.surface else { continue };
        let at = stretch_box(b,fi);
        let edges: std::collections::BTreeSet<EdgeId> = f.loops.iter().flatten().map(|c| c.edge).collect();
        let join = |a: Option<[[f64;2];2]>,b: Option<[[f64;2];2]>| -> Option<[[f64;2];2]> {
            let (a,b) = (a?,b?);
            Some(std::array::from_fn(|k| [a[k][0].min(b[k][0]),a[k][1].max(b[k][1])]))
        };
        let k = stretches.iter().position(|s| Arc::ptr_eq(&s.net,n) && s.frame == *g && s.lump == lump[fi] && s.edges.is_disjoint(&edges)
            && stretch_poles(n,join(s.at,at)) <= stretch_poles(n,s.at)+stretch_poles(n,at));
        match k {
            Some(k) => {
                let s = &mut stretches[k];
                s.at = join(s.at,at);
                s.edges.extend(edges);
                on[fi] = Some(k);
            }
            None => {
                on[fi] = Some(stretches.len());
                stretches.push(Stretch {net:n.clone(),frame:*g,lump:lump[fi],at,edges});
            }
        }
    }
    let written: Vec<OnNet> = stretches.iter().map(|s| stretch(s.frame,&s.net,s.at)).collect();
    for fi in 0..b.faces().len() {
        out.push(match on[fi] { Some(k) => Some(Ok(written[k].clone())),None => face_net(b,fi) });
    }
    out
}

/// The least uncertainty a file states (millimetres): a tolerance asked finer is written as this.
const LEAST_UNCERTAINTY: f64 = 1e-7;

/// **How near the exact geometry a curve the file fits is held** (#961): a traced edge's cubic and
/// every cubic pcurve. Two things the file says are kept apart here: the uncertainty it states
/// (`write`'s `tol`, what a reader may take two points to be one within, and the bar of a pcurve's
/// polyline written where no cubic closes in), and how near its fitted curves stand to the exact
/// ones. Where no tolerance was asked, the second is no licence of the first's size: the curves are
/// held to `EXACT`, so a reader measures the solid the kernel built (only a pcurve's polyline
/// written where no cubic closes in, the last resort, stands as far off as the stated uncertainty).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Fit {
    /// No tolerance stated: every fitted curve within `EXACT` of the exact one, on each face it
    /// trims, so a reader measuring the faces reads the solid's measures to the kernel's own
    /// (brep-bench's half torus, a ball bored off its centre, the saddle drums, the grazing
    /// cylinders: within some 1e-9 of their closed forms, as before #961).
    Exact,
    /// A tolerance the author stated, as the bar its fitted curves are held to (millimetres, no
    /// finer than `EXACT`): each face the file trims is trimmed within it of the exact meeting,
    /// measured on that face, and the file is the smaller for it (`Fit::stated`).
    Within(f64),
}

impl Fit {
    /// The bar the fitted curves are held to.
    pub fn bar(self) -> f64 { match self { Fit::Exact => EXACT,Fit::Within(b) => b.max(EXACT) } }
    /// The fit an export at a stated tolerance licenses, its file stating `uncertainty`: half of
    /// it, so the curve and each of its pcurves stand within the uncertainty of one another.
    pub fn stated(uncertainty: f64) -> Fit { Fit::Within(uncertainty.max(LEAST_UNCERTAINTY)/2.) }
    /// The bar of a polyline written where no cubic closes in: the stated uncertainty where no
    /// tolerance was asked (the polyline is the last resort), else the stated fit's.
    fn polyline(self,tol: f64) -> f64 { match self { Fit::Exact => tol.max(LEAST_UNCERTAINTY),Fit::Within(_) => self.bar() } }
}

/// The interior points a piece of a fitted cubic is measured at, as sixteenths of it: the middle
/// among them, where a Hermite cubic's error `s²(1 − s)²` is greatest, and enough beside it that
/// an error of another shape (a rate that steps inside the piece) is not read between them.
const MEASURED: usize = 16;

/// **A curve as a cubic B-spline within `bar` of it** over `[t0, t1]` of its parameter: piecewise
/// Hermite through its points and rates, each piece kept where its `MEASURED` points come within
/// `bar` of the curve's at the same parameter (`off`, a distance in space). The pieces are
/// marched from `t0`, stopping at every break (`breaks`: where the curve's derivatives may jump,
/// a spline's knots), each as long as the bar allows: a cubic's miss goes as the fourth power of
/// its length, so a piece that misses is shortened, and the next after one that holds lengthened,
/// by the fourth root of the bar over its miss (a tenth short, at most halved or doubled), the way
/// to the next stop shared evenly among the pieces it needs. A rate is the curve's own (`rate`)
/// except at a break or where it is not defined (a cone's apex in its parameters), where it is
/// the one-sided difference toward the piece; so two pieces meeting where the curve is smooth
/// share their rate there, and the joint is a double knot (the cubic `C¹`, its joint's pole
/// dropped), a triple one at a break. The pieces follow the bar, not the curve's own sampling: a
/// trace marched in a thousand points is written in the few pieces the bar needs. The ends are the
/// curve's own, exactly. `None` where a piece shortened to `2⁻³⁰` of the stretch still misses, past
/// `MOST` pieces, or where a rate cannot be read. With the poles and knots, the most any piece was
/// measured to miss by.
fn hermite_fit<const N: usize>(at: &dyn Fn(f64) -> [f64;N],rate: &dyn Fn(f64) -> [f64;N],off: &dyn Fn([f64;N],f64) -> f64,
    [t0,t1]: [f64;2],breaks: &[f64],marks: &[(f64,V)],bar: f64) -> Option<(Vec<[f64;N]>,Vec<f64>,f64)> {
    let finite = |d: &[f64;N]| d.iter().all(|x| x.is_finite()) && d.iter().any(|&x| x != 0.);
    // the rate at `x` as the piece running toward `y` sees it
    let rate = |x: f64,y: f64| -> Option<[f64;N]> {
        if !breaks.contains(&x) { let d = rate(x); if finite(&d) { return Some(d) } }
        // one-sided, second order: (−3 C(x) + 4 C(x + h) − C(x + 2h)) / 2h, `h` a ten-thousandth of
        // the piece
        let h = 1e-4*(y-x);
        let (p,q,r) = (at(x),at(x+h),at(x+2.*h));
        let d = std::array::from_fn(|k| (-3.*p[k]+4.*q[k]-r[k])/(2.*h));
        finite(&d).then_some(d)
    };
    let hermite = |a: f64,b: f64| -> Option<([[f64;N];4],[[f64;N];2])> {
        let (p,q) = (at(a),at(b));
        let (dp,dq) = (rate(a,b)?,rate(b,a)?);
        let h = (b-a)/3.;
        Some(([p,std::array::from_fn(|k| p[k]+h*dp[k]),std::array::from_fn(|k| q[k]-h*dq[k]),q],[dp,dq]))
    };
    let bezier = |c: &[[f64;N];4],s: f64| -> [f64;N] {
        let w = [(1.-s).dpowi(3),3.*s*(1.-s)*(1.-s),3.*s*s*(1.-s),s.dpowi(3)];
        std::array::from_fn(|k| (0..4).map(|j| w[j]*c[j][k]).sum())
    };
    // each piece: its end, its poles, and its rates at its ends — marched from `t0`, each piece
    // as long as the last one's miss says the bar allows (a cubic's misses as the fourth power
    // of its length), shortened the same way where it misses, and the stretch to the next stop
    // shared evenly among the pieces it needs
    let mut stops: Vec<f64> = breaks.iter().copied().filter(|&k| k > t0 && k < t1).collect();
    stops.sort_by(f64::total_cmp);
    stops.push(t1);
    let least = (t1-t0)*0.5f64.dpowi(30);
    let mut pieces: Vec<(f64,[[f64;N];4],[[f64;N];2])> = Vec::new();
    let mut most = 0f64;
    let (mut a,mut length,mut stop) = (t0,t1-t0,0);
    while a < t1 {
        while stops[stop] <= a { stop += 1; }
        let left = stops[stop]-a;
        let b = if length >= left { stops[stop] } else { a+left/(left/length).ceil() };
        let (c,d) = hermite(a,b)?;
        let mut miss = (1..MEASURED).map(|k| { let s = k as f64/MEASURED as f64; off(bezier(&c,s),a+(b-a)*s) }).fold(0.,f64::max);
        // (and at the curve's own marks where the piece spans more of them than it is measured at:
        // sixteen waves of a rim stand on their cubic, a straight line, at every even step)
        let spanned = &marks[marks.partition_point(|m| m.0 <= a)..marks.partition_point(|m| m.0 < b)];
        if miss <= bar && spanned.len() > MEASURED {
            for &(t,_) in spanned { miss = miss.max(off(bezier(&c,(t-a)/(b-a)),t)); if miss > bar { break } }
        }
        // the length the bar allows, by the fourth power, a tenth short of it
        let allowed = |most: f64| if miss > 0. { (0.9*(bar/miss).dpowf(0.25)).min(most) } else { most };
        if miss <= bar {
            pieces.push((b,c,d));
            most = most.max(miss);
            if pieces.len() > MOST { return None }
            length = (b-a)*allowed(2.);
            a = b;
        } else {
            length = (b-a)*allowed(0.5).max(0.1);
            if !(length >= least) { return None }
        }
    }
    let mut poles = vec![pieces.first()?.1[0]];
    let mut knots = vec![t0;4];
    for (i,(b,c,_)) in pieces.iter().enumerate() {
        // smooth where this piece starts at the rate the last one ended at: its joint pole dropped,
        // the joint's knot made double
        if i > 0 && pieces[i-1].2[1] == pieces[i].2[0] { poles.pop(); knots.pop(); }
        poles.extend_from_slice(&c[1..]);
        knots.extend(std::iter::repeat_n(*b,if i+1 == pieces.len() { 4 } else { 3 }));
    }
    Some((poles,knots,most))
}

/// **Where, over `[t0, t1]`, a curve the file fits may stop being smooth**, its ends among them
/// where they are such points, as `hermite_fit` reads them: its own breaks — a traced curve's the
/// points beside a stretch it reads on a parabola (`Traced::kinks`), across every other of which
/// it runs on smoothly, its pace too (#1034), so a cubic over several of them follows it; a
/// B-spline's knots where it is no more than once differentiable (as many times over as its
/// degree less one), across every other of which its rate and its curvature run on, so a cubic
/// over several of them follows it, its miss measured as every piece's is. Stopped at every knot,
/// a pcurve on a worm wheel's flank took a cubic of three poles to each span of its edge's cubic,
/// 290 poles beside the edge's 105, held to a bar it met thirty times over.
fn breaks_of(c: &Curve,[t0,t1]: [f64;2]) -> Vec<f64> {
    let w = 1e-9*(t1-t0).abs();
    let mut out = match c {
        Curve::Traced(tr) => tr.kinks([t0-w,t1+w]),
        Curve::BSpline(bs) => {
            let mut out: Vec<f64> = Vec::new();
            for k in c.breaks([t0-w,t1+w]) {
                let times = bs.knots.iter().filter(|&&x| x == k).count();
                if times+1 >= bs.degree { out.push(k) }
            }
            out
        }
        _ => c.breaks([t0-w,t1+w]),
    };
    for end in [t0,t1] { if out.iter().any(|&k| (k-end).abs() <= w) && !out.contains(&end) { out.push(end); } }
    out
}

/// A use's pcurve `uv(t)` as a cubic over the edge's parameter within `bar` of the edge (`hermite_fit`),
/// measured on `surface` against the edge's foot there, not the edge: a fitted intersection curve
/// stands off each of its surfaces by its own fit, which no pcurve can close. With the poles,
/// knots and miss, the most the edge was found standing off its foot.
fn bezier_pcurve(uv: &dyn Fn(f64) -> super::geom::Uv,duv: &dyn Fn(f64) -> super::geom::Uv,surface: &Surface,
    c: &Curve,t: [f64;2],bar: f64) -> Option<(Vec<[f64;2]>,Vec<f64>,f64,f64)> {
    // (and the most the edge stands off the surface at every point the fit reads: what a reader
    // measures it standing off the face by, at the pieces' joints among others)
    let gap = std::cell::Cell::new(0f64);
    let off = |q: [f64;2],s: f64| {
        let foot = surface.point(uv(s));
        gap.set(gap.get().max(distance(foot,c.point(s))));
        image_off(surface,q,foot)
    };
    // (at an end where the sheet is collapsed, the place and rate the pcurve comes in with; none
    // where it is collapsed on the way: `hermite_fit` reads it one-sided there)
    let mut breaks = breaks_of(c,t);
    let ends = [0,1].map(|k| arrival(uv,surface,c,&breaks,t[k],t[1-k]));
    breaks.retain(|b| (0..2).all(|k| ends[k].as_ref().is_none_or(|e| t[k] != *b && !e.holds(*b))));
    breaks.extend(ends.iter().flatten().filter(|e| e.narrow).map(|e| e.x+e.h));
    let end = |s: f64| ends.iter().flatten().find(|e| s == e.x || e.holds(s));
    let at = |s: f64| end(s).map_or_else(|| uv(s),|e| e.at(uv,s));
    let duv = |s: f64| if let Some(e) = end(s) { e.rate(duv,s) } else if collapsed(surface,uv(s)).is_some() { [f64::NAN;2] } else { duv(s) };
    // (where the sheet is narrower than the edge stands off it, the image is measured from the
    // edge, within a few of what the edge stands off anyway, and the file states that)
    let off = |q: [f64;2],s: f64| {
        let Some(e) = end(s).filter(|e| e.holds(s)) else { return off(q,s) };
        let d = image_off(surface,q,c.point(s));
        gap.set(gap.get().max(d));
        (d-4.*e.off).max(0.)
    };
    let (poles,knots,miss) = hermite_fit(&at,&duv,&off,t,&breaks,&c.marks(t),bar)?;
    Some((poles,knots,miss,gap.get()))
}

/// **How far the point a reader gives a fitted pcurve at `q` stands from `foot`**: a net's read past
/// its domain on its end spans' continuation (`Net::d2_continued`), as a reader evaluates the
/// surface it was given, where `Surface::point` holds the point at the domain's edge and so reads a
/// curve run off the sheet beside a corner it is collapsed at as standing on the corner. Off the
/// domain by more than `OUTSIDE` of its width no nearness counts: the face's region is bounded by
/// the curve in its parameters.
fn image_off(surface: &Surface,q: [f64;2],foot: V) -> f64 {
    let Surface::BSpline(_,n) = surface else { return distance(surface.point(q),foot) };
    let d = n.domain();
    if (0..2).any(|k| (d[k][0]-q[k]).max(q[k]-d[k][1]) > OUTSIDE*(d[k][1]-d[k][0])) { return f64::INFINITY }
    distance(n.d2_continued(q[0],q[1])[0],foot)
}

/// How far a fitted pcurve may leave its sheet's domain where it is measured, in the domain's width.
const OUTSIDE: f64 = 1e-6;

/// **Where an edge's pcurve arrives at its end `x`, and at what rate, where its sheet is collapsed
/// there**: along the row that is one point every parameter names the end, the foot found there is
/// whichever its search began at, and the pcurve's own is the limit of its feet on the way. Fitted to
/// the foot instead, a pcurve arriving at v = 0.99404 was given 0.99357 at its end and a rate from
/// the jump between them, a pole half the sheet's width off it (CADGenBench 242's fillets, 206's
/// and 238's alike).
struct Arrival {
    /// The end, and how far from it (signed, toward the other) the feet are read.
    x: f64,h: f64,
    /// The parameter that is no place at the end, and what it and the other are there and their rates.
    across: usize,p: [f64;2],d: [f64;2],
    /// Whether the sheet is narrower on the way than the edge stands off it (`off`, the most), so
    /// that a foot there is no place either: the pcurve then runs straight in from `x+h`.
    narrow: bool,off: f64,
}
impl Arrival {
    /// Whether `s` is on the stretch run straight in.
    fn holds(&self,s: f64) -> bool { self.narrow && (s-self.x)*(self.x+self.h-s) >= 0. && s != self.x+self.h }
    fn at(&self,uv: &dyn Fn(f64) -> super::geom::Uv,s: f64) -> [f64;2] {
        if s == self.x { return self.p }
        let mut q = uv(s);
        q[self.across] = self.p[self.across]+(s-self.x)*self.d[self.across];
        q
    }
    fn rate(&self,duv: &dyn Fn(f64) -> super::geom::Uv,s: f64) -> [f64;2] {
        if s == self.x { return self.d }
        let mut d = duv(s);
        d[self.across] = self.d[self.across];
        d
    }
}

/// An edge's `Arrival` at its end `x`, `None` where its sheet is not collapsed there: read from the
/// three nearest thousandths of the edge (closer where it breaks sooner), or, where the sheet is not
/// yet thirty times as wide there as the edge stands off it, from as far back as it is (at most an
/// eighth of the edge, and before it breaks).
fn arrival(uv: &dyn Fn(f64) -> super::geom::Uv,surface: &Surface,c: &Curve,breaks: &[f64],x: f64,toward: f64) -> Option<Arrival> {
    let foot = uv(x);
    let across = collapsed(surface,foot)?;
    let Surface::BSpline(_,n) = surface else { return None };
    let [lo,hi] = n.domain()[across];
    let way = (toward-x).signum();
    let nearest = breaks.iter().map(|b| (b-x)*way).filter(|&d| d > 0.).fold((toward-x).abs(),f64::min);
    let mut h = (1e-3*(toward-x).abs()).min(nearest/4.);
    let (mut narrow,mut most) = (false,0f64);
    loop {
        let q = uv(x+h*way);
        let (y,su,sv) = surface.d1(q);
        let (wide,off) = (norm(if across == 0 { su } else { sv })*(hi-lo),distance(y,c.point(x+h*way)));
        most = most.max(off);
        if wide >= 30.*off { break }
        if 1.5*h > nearest.min(0.375*(toward-x).abs())/3. { break }
        narrow = true;
        h *= 1.5;
    }
    let h = h*way;
    let q = [1.,2.,3.].map(|k| uv(x+k*h));
    let mut p = foot;
    p[across] = if narrow { 2.*q[0][across]-q[1][across] } else { 3.*q[0][across]-3.*q[1][across]+q[2][across] }.clamp(lo,hi);
    let mut d = std::array::from_fn(|k| (-3.*p[k]+4.*q[0][k]-q[1][k])/(2.*h));
    if narrow { d[across] = (q[0][across]-p[across])/h }
    // (from a border of the sheet the pcurve sets out into it, or along it)
    for (k,[lo,hi]) in n.domain().into_iter().enumerate() {
        if p[k] == lo && d[k]*way < 0. || p[k] == hi && d[k]*way > 0. { d[k] = 0. }
    }
    Some(Arrival {x,h,across,p,d,narrow,off:most})
}

/// Which of `surface`'s parameters is no place at `uv`, if one is: a net's rate along it under a
/// millionth of the other's over their domains, a row of its poles come to one point. A foot's
/// rate along that row is a quotient by next to nothing, finite and thousands of times what the
/// curve does.
fn collapsed(surface: &Surface,uv: super::geom::Uv) -> Option<usize> {
    let Surface::BSpline(_,n) = surface else { return None };
    let d = n.domain();
    let (_,su,sv) = surface.d1(uv);
    let (a,b) = (norm(su)*(d[0][1]-d[0][0]),norm(sv)*(d[1][1]-d[1][0]));
    (a.min(b) < 1e-6*a.max(b)).then_some(usize::from(b < a))
}

/// **A traced intersection as a cubic** over its own parameter (`hermite_fit`), which no entity
/// of the standard writes: within `bar` of the curve at the same parameter, and — what a reader measures, which
/// puts each loop on its face by the feet of the edge's curve there — the foot of each of its
/// points on either surface within `bar` of the meeting, along that surface. Where the two
/// surfaces meet at an angle `θ`, a point `δ` off the meeting in space has a foot as much as
/// `δ / sin θ` along the surface from it: two cylinders grazing at a few degrees, their cubic
/// held to `5e-5` in space, trimmed a face 1e-3 off its meeting (brep-bench's grazing cylinders,
/// their cushion's volume 1.2e-4 off). `None` for any other curve.
fn bezier_curve(c: &Curve,t: [f64;2],bar: f64) -> Option<(Vec<V>,Vec<f64>,f64)> {
    let Curve::Traced(tr) = c else { return None };
    // (a point and its rate read by one projection: the fit asks both of each parameter in turn)
    let last: std::cell::Cell<Option<(f64,(V,V))>> = std::cell::Cell::new(None);
    let d1 = |s: f64| match last.get() { Some((x,r)) if x == s => r,_ => { let r = c.d1(s); last.set(Some((s,r))); r } };
    let at = |s: f64| d1(s).0;
    let rate = |s: f64| d1(s).1;
    // the foot of `q` on `surface`, by Newton along its gradient (the surfaces' sides are signed
    // distances, so a step or two)
    let foot = |surface: &Surface,q: V| {
        let mut p = q;
        for _ in 0..8 {
            let (f,g) = surface.side(p);
            let gg = dot(g,g);
            if !(gg > 0.) || f.abs() <= 1e-15*(1.+norm(p)) { break }
            p = add(p,scale(g,-f/gg));
        }
        p
    };
    let off = |q: V,s: f64| {
        let mut d = distance(q,at(s));
        for surface in [&tr.a,&tr.b] { let p = foot(surface,q); d = d.max(distance(p,tr.project(p))); }
        d
    };
    hermite_fit(&at,&rate,&off,t,&breaks_of(c,t),&c.marks(t),bar)
}

/// **What a use's pcurve is written as** (`pcurve_plan`), read before anything is written: every
/// inversion onto the face and every fit, so the uses of a solid's edges are read on every core
/// (`solid`) and only written in order. Its points in the file's parameters.
enum PcurvePlan {
    /// A line through `origin` along `d` (its rate in the edge's parameter).
    Line { origin: [f64;2],d: [f64;2] },
    /// The kernel's own spline in the face's parameters, its poles as they are written, and how
    /// far it was measured off the edge.
    Own { degree: usize,poles: Vec<[f64;2]>,knots: Vec<f64>,weights: Option<Vec<f64>>,miss: f64 },
    /// A plane's circle: its centre, its axis's direction and radius.
    Circle { centre: [f64;2],x: [f64;2],r: f64 },
    /// A spline of its poles and knots: a plane's B-spline carried over, or a fitted cubic, with
    /// how far it was measured off the edge.
    Spline { degree: usize,poles: Vec<[f64;2]>,knots: Vec<f64>,weights: Option<Vec<f64>>,miss: f64 },
    /// The degree-one B-spline through its points at its knots, within its bar.
    Polyline { points: Vec<[f64;2]>,knots: Vec<f64>,within: f64 },
}

/// **The whole turns between an edge's parameter and the one a reader gives it**, which the
/// edge's pcurves are written over. A file states no parameter of an edge's ends: a reader finds
/// the first vertex's own on the curve, a circle's and an ellipse's within the first turn, and one
/// no more than `SNAPPED` short of the whole turn is the curve's own start to it, 0. Taken from
/// the parameter alone, an arc starting 6e-14 of a turn before 0 had its pcurves written over
/// `[2π, 2π + a]` where a reader gave the edge `[0, a]`, and the face trimmed by them read
/// invalid (#993). None for any other curve: a traced one's parameter is its own.
fn turns_read(c: &Curve,t0: f64,start: V) -> f64 {
    use std::f64::consts::TAU;
    if !matches!(c,Curve::Circle(..) | Curve::Ellipse(..)) { return 0. }
    ((t0-start_read(c,start))/TAU).round()*TAU
}

/// The parameter on a circle or an ellipse a reader starts an edge from `start` at (`turns_read`).
pub(crate) fn start_read(c: &Curve,start: V) -> f64 {
    let s = c.inverse(start);
    if (std::f64::consts::TAU-s)*norm(c.tangent(0.)) <= SNAPPED { 0. } else { s }
}

/// How near a closed curve's start, in millimetres, a reader takes a vertex to stand at it: OCCT's
/// confusion of two points.
const SNAPPED: f64 = 1e-7;

/// A use's pcurve, as a STEP `PCURVE` on the face's surface: a line where it is one, a circle
/// where a plane's edge is one turning the plane's way, otherwise the cubic within `fit`'s bar
/// of the edge (`bezier_pcurve`), over the edge's parameter; and where that does not close in, the degree-one B-spline through its parameters at points
/// chosen so each chord's middle maps within `Fit::polyline` of the edge. **A fitted pcurve is
/// held no nearer the edge's foot than the edge stands off the face** (its tolerance, where that
/// is past the bar): the foot of an edge standing off is the kernel's search, which a cubic held
/// to a thousandth of the edge's own distance chased into pieces of `2⁻³⁰` of the edge (the
/// drill's flutes, the toolpaths' nets: a rate read just past a joint some six times the feet's
/// own). Read before anything is written (`PcurvePlan`), and written by `pcurve_written`; `None`,
/// no pcurve written, where neither the cubic nor a polyline of `MOST` points holds it.
fn pcurve_plan(b: &Brep,fi: usize,u: &super::topo::Coedge,tol: f64,fit: Fit,net: Option<&OnNet>,gap: f64) -> Option<PcurvePlan> {
    use super::topo::Pcurve;
    let f = &b.faces()[fi];
    let e = &b.edges()[u.edge.index()];
    let EdgeCurve::Curve(c) = &e.curve else { unreachable!("a degenerate edge has no pcurve written") };
    // (each foot sought from the nearest found: the fits read hundreds near one another)
    let feet = super::topo::Feet::new(&u.pcurve,e,&f.surface,b.vertices());
    let at = |t: f64| {
        let uv = feet.at(t);
        match net { Some(n) => n.uv(uv).0,None => step_uv(&f.surface,uv) }
    };
    let (a,z) = (at(e.t[0]),at(e.t[1]));
    let shift = turns_read(c,e.t[0],b.vertices()[e.v[0].index()].p);
    // affine in the edge's parameter (a coaxial circle on a cylinder, a line along its axis),
    // read at sixteen fractions spread unevenly: at the eighths of a turn a net's arc parameter
    // equals the angle by symmetry, and a line read only there was written for a sheared torus's
    // circles 0.075 mm off between them
    // A piecewise linear change of parameter can bend between all
    // sixteen probes, even on a straight isoparametric edge.
    let affine = !piecewise(u) && (0..16).all(|k| {
        let s = (k as f64+0.381966)/16.;
        let q = at(e.t[0]+(e.t[1]-e.t[0])*s);
        (q[0]-(a[0]+s*(z[0]-a[0]))).abs().max((q[1]-(a[1]+s*(z[1]-a[1]))).abs()) <= 1e-12*(1.+a[0].abs().max(a[1].abs()))
    });
    // (held to the edge's own distance off the face where that is past the fit's bar)
    let bar = fit.bar().max(gap);
    Some(match (&u.pcurve,&f.surface,c) {
        // linear in the edge's parameter: a line through where it is at t = 0
        (Pcurve::Line {..},_,_) | (_,_,_) if affine && (z[0]-a[0]).dhypot(z[1]-a[1]) > 0. => {
            let d = [(z[0]-a[0])/(e.t[1]-e.t[0]),(z[1]-a[1])/(e.t[1]-e.t[0])];
            PcurvePlan::Line {origin:[a[0]-d[0]*(e.t[0]-shift),a[1]-d[1]*(e.t[0]-shift)],d}
        }
        // a kernel's own curve in the face's parameters (`brep::json`): its poles, exactly
        (Pcurve::Curve(pc),_,_) if matches!(**pc,Curve::BSpline(_)) && net.is_none_or(OnNet::plain) => {
            let Curve::BSpline(bs) = &**pc else { unreachable!() };
            PcurvePlan::Own {degree:bs.degree,poles:bs.poles.iter().map(|q| step_uv(&f.surface,[q[0],q[1]])).collect(),
                knots:bs.knots.iter().map(|k| k-shift).collect(),weights:bs.weights.clone(),
                miss:(own_miss(&f.surface,pc,bs,c,e.t)-gap).max(0.)}
        }
        (_,Surface::Plane(pl),Curve::Line {p,d}) => {
            let (l,dl) = (pl.local(*p),pl.dir_local(*d));
            PcurvePlan::Line {origin:[l[0],l[1]],d:[dl[0],dl[1]]}
        }
        (_,Surface::Plane(pl),Curve::Circle(cf,r)) if crate::util::space::dot(cf.z,pl.z) > 0. => {
            let (l,x) = (pl.local(cf.o),pl.dir_local(cf.x));
            PcurvePlan::Circle {centre:[l[0],l[1]],x:[x[0],x[1]],r:*r}
        }
        // a plane's parameters are an affine image of space: a B-spline's poles carried over
        (_,Surface::Plane(pl),Curve::BSpline(bs)) => PcurvePlan::Spline {degree:bs.degree,
            poles:bs.poles.iter().map(|&q| { let l = pl.local(q); [l[0],l[1]] }).collect(),knots:bs.knots.clone(),weights:bs.weights.clone(),miss:0.},
        // a cubic in the edge's parameter through its parameters and rates, its pieces as few as
        // map within `fit`'s bar of the edge (`hermite_fit`; a cubic's error changes sign about
        // the edge less than a chord's, which always cuts inside, so a reader measuring the face it
        // trims reads it nearer): in the parameters the file writes, measured on the surface it
        // writes — a net's, where they need be no affine image of the face's own
        _ if let Some((poles,knots,miss,off)) = match net {
            Some(n) => bezier_pcurve(&at,&|t| {
                let (uv,d) = feet.at_and_derivative(t);
                let rate = n.uv(uv).1;
                [rate[0]*d[0],rate[1]*d[1]]
            },&n.surface,c,e.t,bar),
            None => bezier_pcurve(&|t| feet.at(t),&|t| feet.derivative(t),
                &f.surface,c,e.t,bar).map(|(poles,knots,miss,off)| (poles.iter().map(|&q| step_uv(&f.surface,q)).collect(),knots,miss,off)),
        } => {
            // (the edge's distance off the face where the fit found it farther than `standing`)
            PcurvePlan::Spline {degree:3,poles,knots:knots.iter().map(|k| k-shift).collect(),weights:None,miss:miss+(off-gap).max(0.)}
        }
        _ => {
            let off = |ta: f64,tz: f64,t: f64| {
                let (ua,uz) = (feet.at(ta),feet.at(tz));
                let s = (t-ta)/(tz-ta);
                distance(f.surface.point([ua[0]+(uz[0]-ua[0])*s,ua[1]+(uz[1]-ua[1])*s]),c.point(t))
            };
            let within = fit.polyline(tol).max(gap);
            let ts = samples(c,e.t,within,&off)?;
            if super::debug() {
                let middle = crate::util::warm::kept(|| at((e.t[0]+e.t[1])/2.));
                eprintln!("step: a {} on a {} as {} points, ends {a:?} {z:?}, middle {middle:?}",c.kind(),f.surface.kind(),ts.len());
            }
            PcurvePlan::Polyline {points:ts.iter().map(|&t| at(t)).collect(),knots:ts.iter().map(|&t| t-shift).collect(),within}
        }
    })
}

/// **How far the kernel's own pcurve `pc`, written as it is, stands off its edge** at the same
/// parameter, at eight places between each two of its knots: a file read carries its curves within
/// its edges' tolerance and no nearer, and written again states what they hold (a spline 1.6e-5 mm
/// off its edge was written in a file stating 2e-7).
fn own_miss(surface: &Surface,pc: &Curve,bs: &crate::nurbs::BSpline,c: &Curve,t: [f64;2]) -> f64 {
    let (a,z) = (t[0].min(t[1]),t[0].max(t[1]));
    let at: Vec<f64> = std::iter::once(a).chain(crate::nurbs::distinct(&bs.knots).into_iter().map(|k| k.0).filter(|&k| k > a && k < z)).chain([z]).collect();
    at.windows(2).flat_map(|w| (0..=8).map(move |k| w[0]+(w[1]-w[0])*k as f64/8.)).map(|s| {
        let q = pc.point(s);
        distance(surface.point([q[0],q[1]]),c.point(s))
    }).fold(0.,f64::max)
}

// Preserve the stations of a nonuniform piecewise affine map.
// Inverting the curve at a uniform set of parameters can skip a
// break, losing the exact correspondence between the two faces.
fn piecewise(u: &super::topo::Coedge) -> bool {
    matches!(&u.pcurve,super::topo::Pcurve::Curve(c)
        if matches!(c.as_ref(),Curve::BSpline(b) if b.degree == 1 && b.poles.len() > 2))
}

/// **Whether a reader reads a use's pcurve off its edge's curve alone** (`solid`'s pcurves): the
/// edge walked onto its face as a reader walks it (the kernel's own, `step_read`'s `track`) — its
/// first point's foot sought over the whole surface, each next one's from the last, at `WALKED`
/// points — each foot within `tol` of the edge's point, its parameters the pcurve's own (a whole
/// period apart, on a surface closed round one). Where any is not — a sheet that pinches or passes
/// near itself, where the walk settles on another foot (a V wheel's groove, read back 0.49 mm off
/// its edge), or a net closed on itself with no period, its two sides one place — the pcurve is
/// the only thing that says where the edge is, and is written.
fn derivable(b: &Brep,fi: usize,u: &super::topo::Coedge,span: [f64;2],tol: f64) -> bool {
    const WALKED: usize = 64;
    let (f,e) = (&b.faces()[fi],&b.edges()[u.edge.index()]);
    let s = &f.surface;
    // A defined pcurve can carry a branch of a multi-valued inverse
    // (two generating times on one swept support). Preserve that
    // branch even when the native surface can recover it. The STEP
    // net may have a different nearest foot near a fold.
    if matches!(&u.pcurve,super::topo::Pcurve::Curve(c) if matches!(**c,Curve::Defined(..))) { return false }
    let periods = s.periods();
    let feet = super::topo::Feet::new(&u.pcurve,e,s,b.vertices());
    // (parameters a part of the face's own span apart, `span`: no foot is that near another of its own)
    let same = |w: super::geom::Uv,k: super::geom::Uv| (0..2).all(|i| {
        let mut d = w[i]-k[i];
        if let Some(p) = periods[i] { d -= p*(d/p).round() }
        d.abs() <= 1e-6*(span[i].abs()+1e-300)
    });
    let mut uv: Option<super::geom::Uv> = None;
    (0..=WALKED).all(|j| {
        let t = e.t[0]+(e.t[1]-e.t[0])*j as f64/WALKED as f64;
        let x = e.point(t,b.vertices());
        let w = match uv { None => s.inverse(x),Some(last) => s.inverse_near(x,last) };
        uv = Some(w);
        distance(s.point(w),x) <= tol.max(e.tol()) && same(w,feet.at(t))
    })
}

/// **Whether a use runs along the side its face's written net closes on** (#1933): the kernel's surface
/// has a period there, and its net in the file none, from one side of the closing round to the other.
/// The two sides are one place, a whole turn apart, and a reader walking the edge has nothing to say
/// which of them the face lies at, whatever `derivable` finds on the surface itself. (A tube about a
/// leaning hole's rim, grown: its foot on the plate ran along `v = 3π/2`, which its net ended at and,
/// a turn on, began at; written without its pcurve it was read at the other, its loop open by a
/// turn.) Read between the edge's ends: one that only comes to the closing is walked there.
fn along_closing(b: &Brep,fi: usize,u: &super::topo::Coedge,net: Option<&OnNet>) -> bool {
    const WALKED: usize = 16;
    let Some(net) = net else { return false };
    let (f,e) = (&b.faces()[fi],&b.edges()[u.edge.index()]);
    let (periods,over) = (f.surface.periods(),net.net.domain());
    if periods == [None;2] { return false }
    let feet = super::topo::Feet::new(&u.pcurve,e,&f.surface,b.vertices());
    (1..WALKED).any(|j| {
        let (uv,_) = net.uv(feet.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/WALKED as f64));
        (0..2).any(|k| {
            let [lo,hi] = over[k];
            if periods[k].is_none() || (uv[k]-lo).abs().min((hi-uv[k]).abs()) > 1e-6*(hi-lo) { return false }
            let [p,q] = [lo,hi].map(|x| { let mut at = uv; at[k] = x; net.surface.point(at) });
            distance(p,q) <= 1e-7*(1.+norm(p))
        })
    })
}

/// **Whether face `fi` comes to a fold of its sheet** (#1019): along one of its edges the sheet's two
/// rates run together (a sine under `FOLDED` between them at one of `WALKED` points), or its normal
/// turns about between two of them. There a foot is not fixed by its point — off the sheet by the
/// file's uncertainty, a point has its foot some root of it away, on either leaf — and past the fold
/// the net runs on back over the face, a second leaf beside its other edges: that this kernel's walk
/// finds a use's own foot there (`derivable`) says nothing of another reader's, so each of the face's
/// uses has its pcurve written.
fn folded(b: &Brep,fi: usize) -> bool {
    const WALKED: usize = 64;
    const FOLDED: f64 = 1e-2;
    let f = &b.faces()[fi];
    let s = &f.surface;
    if !matches!(s,Surface::BSpline(..) | Surface::Defined(..)) { return false }
    f.loops.iter().flatten().any(|u| {
        let e = &b.edges()[u.edge.index()];
        if !matches!(e.curve,EdgeCurve::Curve(_)) { return false }
        let feet = super::topo::Feet::new(&u.pcurve,e,s,b.vertices());
        let mut last: Option<V> = None;
        (0..=WALKED).any(|j| {
            let (_,su,sv) = s.d1(feet.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/WALKED as f64));
            let (n,sides) = (cross(su,sv),norm(su)*norm(sv));
            // (a rate of no length is a pole's, not a fold's)
            if !(sides > 0.) { return false }
            norm(n) < FOLDED*sides || last.replace(n).is_some_and(|m| dot(m,n) < 0.)
        })
    })
}

/// How far face `fi`'s parameters span, each way: its uses' pcurves' ends'.
fn parameter_span(b: &Brep,fi: usize) -> [f64;2] {
    let f = &b.faces()[fi];
    let (lo,hi) = f.loops.iter().flatten().flat_map(|c| { let e = &b.edges()[c.edge.index()];
        [c.pcurve.at(e.t[0],e,&f.surface,b.vertices()),c.pcurve.at(e.t[1],e,&f.surface,b.vertices())] })
        .fold(([f64::INFINITY;2],[f64::NEG_INFINITY;2]),|(l,h),x| ([l[0].min(x[0]),l[1].min(x[1])],[h[0].max(x[0]),h[1].max(x[1])]));
    [hi[0]-lo[0],hi[1]-lo[1]]
}

/// A use's pcurve as `pcurve_plan` read it, written: its id, how far its image was measured off
/// the edge's foot (nought where it is written exactly), and whether it is the kernel's own curve
/// in the face's parameters written as it is (`Pcurve::Curve`, a spline built there).
fn pcurve_written(o: &mut Out,plan: PcurvePlan,surface: usize,context2: usize) -> (usize,f64,bool) {
    let p2 = |o: &mut Out,p: [f64;2]| o.add(format!("CARTESIAN_POINT('',({},{}))",real(p[0]),real(p[1])));
    let written = |o: &mut Out,curve: usize| {
        let rep = o.add(format!("DEFINITIONAL_REPRESENTATION('',(#{curve}),#{context2})"));
        o.add(format!("PCURVE('',#{surface},#{rep})"))
    };
    let (curve,miss) = match plan {
        PcurvePlan::Line {origin,d} => {
            let l = d[0].dhypot(d[1]);
            let p = p2(o,origin);
            let dir = o.add(format!("DIRECTION('',({},{}))",real(d[0]/l),real(d[1]/l)));
            let v = o.add(format!("VECTOR('',#{dir},{})",real(l)));
            (o.add(format!("LINE('',#{p},#{v})")),0.)
        }
        PcurvePlan::Own {degree,poles,knots,weights,miss} => {
            let ids: Vec<String> = poles.iter().map(|&q| format!("#{}",p2(o,q))).collect();
            let own = spline(o,degree,&ids,&knots,weights.as_deref());
            return (written(o,own),miss,true)
        }
        PcurvePlan::Circle {centre,x,r} => {
            let p = p2(o,centre);
            let dir = o.add(format!("DIRECTION('',({},{}))",real(x[0]),real(x[1])));
            let ax = o.add(format!("AXIS2_PLACEMENT_2D('',#{p},#{dir})"));
            (o.add(format!("CIRCLE('',#{ax},{})",real(r))),0.)
        }
        PcurvePlan::Spline {degree,poles,knots,weights,miss} => {
            let ids: Vec<String> = poles.iter().map(|&q| format!("#{}",p2(o,q))).collect();
            (spline(o,degree,&ids,&knots,weights.as_deref()),miss)
        }
        PcurvePlan::Polyline {points,knots,within} => {
            let ids: Vec<String> = points.iter().map(|&q| format!("#{}",p2(o,q))).collect();
            (bspline(o,&ids,&knots),within)
        }
    };
    (written(o,curve),miss,false)
}

/// The solid as a STEP file, `name` its product's: stating the uncertainty `tol` (millimetres, no
/// finer than 1e-7) or, where its geometry holds no nearer, what it holds (`write_stating`), its
/// fitted curves held as `fit` says — `Fit::Exact` where no tolerance was asked. Refused where a
/// loft's face or rail cannot be fitted within `FIT`.
pub fn write(b: &Brep,name: &str,tol: f64,fit: Fit) -> Result<String,KernelError> { write_stating(b,name,tol,fit).map(|w| w.0) }

/// **`write`, and the uncertainty the file states** (millimetres). **The file never states less
/// than it holds** (#993 stage 1): it states `tol` (no finer than 1e-7) where that covers the most
/// a reader can measure anything written standing off what it stands for, and else what it holds
/// (`statement`) — each edge's own distance off its faces (its tolerance), and on the way from
/// its curve as written to the image of each of its curves in a face's parameters on the face's
/// surface as written, every fit's measured miss: the curve's, the surface's and the pcurve's; and
/// each vertex's own tolerance. A loft's net and rails are fitted within `FIT`, a micron, and a
/// solid's own edges may stand off their faces farther than any fit (`solid_sweeps/creased.sv`'s,
/// 2e-5 off its net): a file of either asked at 1e-7 states what it holds, and the caller is told
/// it here; and the lumps written (`lumps`), which a check of the file reads its faces by
/// (`step_check::Solid::of_lumps`).
pub fn write_stating(b: &Brep,name: &str,tol: f64,fit: Fit) -> Result<(String,f64,Vec<Lump>),KernelError> { write_marked(b,&[],name,None,tol,fit) }

/// **A curve carried with a part** (#1394): a line scored on it, a bend, an outline to weld to —
/// no edge of the solid, and nothing the solid is made of. `curve` over `span`, in the part's own
/// coordinates (millimetres): a line, a circle, an ellipse or a B-spline.
#[derive(Clone,Debug)]
pub struct Mark { pub name: String,pub curve: Curve,pub span: [f64;2] }

impl Mark {
    /// Whether it is the whole of a closed conic, written as the conic itself.
    pub(crate) fn whole(&self) -> bool {
        matches!(self.curve,Curve::Circle(..) | Curve::Ellipse(..)) && self.span[1]-self.span[0] >= std::f64::consts::TAU*(1.-1e-12)
    }
    /// Refused where it is no curve a file states exactly, or has no length.
    fn check(&self) -> Result<(),KernelError> {
        let exact = matches!(self.curve,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) | Curve::BSpline(_));
        if !exact { return Err(KernelError::failed(format!("the mark `{}` is on a {}, which a file states only fitted",self.name,self.curve.kind()))) }
        if !(self.span[0] < self.span[1] && self.span.iter().all(|t| t.is_finite())) {
            return Err(KernelError::failed(format!("the mark `{}` runs over {:?}, which is no stretch of its curve",self.name,self.span)))
        }
        Ok(())
    }
}

/// `write_stating`, with the curves `marks` carried beside the solid (`marked`), and **the solid in
/// the colour `colour`** (#668) where it is given one, its sRGB components in 0..=1: styled as a
/// coloured part of an assembly is (`write_assembly`), every lump of it. With none the file says
/// nothing of a colour.
pub fn write_marked(b: &Brep,marks: &[Mark],name: &str,colour: Option<[f64;3]>,tol: f64,fit: Fit) -> Result<(String,f64,Vec<Lump>),KernelError> {
    if let Some(c) = colour.filter(|c| !c.iter().all(|x| (0. ..=1.).contains(x))) {
        return Err(KernelError::failed(format!("the solid's colour {c:?} is not three numbers in 0..=1")))
    }
    let name = name.replace('\'',"''");
    let mut o = begun(&name);
    let context = application(&mut o);
    let pctx = o.add(format!("PRODUCT_CONTEXT('',#{context},'mechanical')"));
    let (_,shape) = product(&mut o,&name,context,pctx,&mut None);
    let gctx = geometric(&mut o);
    let (solids,held,lumps) = solid(&mut o,b,tol,fit)?;
    let origin = o.placement(&Frame::WORLD);
    let rep = o.add(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',({}),#{gctx})",items(origin,&solids)));
    o.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{shape},#{rep})"));
    marked(&mut o,marks,rep,&gctx)?;
    if let Some(c) = colour { presented(&mut o,&solids.iter().map(|&s| (s,c)).collect::<Vec<_>>(),&gctx); }
    if !held.is_finite() { return Err(KernelError::failed("the solid's geometry is not finite: no uncertainty covers it")) }
    let stated = statement(tol,held);
    gctx.state(&mut o,stated);
    Ok((ended(o),stated,lumps))
}

/// **A part's marks beside its solid**: one set of curves, the item of a geometrically bounded
/// wireframe representation related to the part's own, `rep`, in the same context and so in the
/// same coordinates — what a CAD reader shows as curves of the part, and no reader takes for its
/// boundary. Each is its curve trimmed by parameter (a line's in millimetres, a conic's in
/// radians), named as the mark, and a whole conic the conic itself.
fn marked(o: &mut Out,marks: &[Mark],rep: usize,gctx: &Geometric) -> Result<(),KernelError> {
    if marks.is_empty() { return Ok(()) }
    let mut ids = Vec::new();
    for m in marks {
        m.check()?;
        let whole = m.whole();
        let name = m.name.replace('\'',"''");
        let own = if whole { &name[..] } else { "" };
        let curve = match &m.curve {
            Curve::Line {p,d} => {
                let (p,d) = (o.point(*p),o.direction(*d));
                let v = o.add(format!("VECTOR('',#{d},1.)"));
                o.add(format!("LINE('',#{p},#{v})"))
            }
            Curve::Circle(f,r) => { let a = o.placement(f); o.add(format!("CIRCLE('{own}',#{a},{})",real(*r))) }
            Curve::Ellipse(f,a,b) => { let p = o.placement(f); o.add(format!("ELLIPSE('{own}',#{p},{},{})",real(*a),real(*b))) }
            Curve::BSpline(b) => {
                let poles: Vec<String> = b.poles.iter().map(|&p| format!("#{}",o.point(p))).collect();
                spline(o,b.degree,&poles,&b.knots,b.weights.as_deref())
            }
            _ => unreachable!("checked"),
        };
        ids.push(if whole { curve } else {
            o.add(format!("TRIMMED_CURVE('{name}',#{curve},(PARAMETER_VALUE({})),(PARAMETER_VALUE({})),.T.,.PARAMETER.)",real(m.span[0]),real(m.span[1])))
        });
    }
    let ids: Vec<String> = ids.iter().map(|i| format!("#{i}")).collect();
    let set = o.add(format!("GEOMETRIC_CURVE_SET('',({}))",ids.join(",")));
    let origin = o.placement(&Frame::WORLD);
    let wire = o.add(format!("GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION('',(#{origin},#{set}),#{gctx})"));
    o.add(format!("SHAPE_REPRESENTATION_RELATIONSHIP('','',#{rep},#{wire})"));
    Ok(())
}

/// **The uncertainty a file states** for a tolerance asked, `tol`, over solids whose written
/// geometry holds within `held` (`write_stating`): `tol` (no finer than 1e-7) where it covers a
/// quarter more than `held` (a fit's miss is measured at sixteen points a piece, the reader's at
/// others), else that, up to the next of 1, 2 and 5 times a power of ten.
pub(crate) fn statement(tol: f64,held: f64) -> f64 {
    let (asked,held) = (tol.max(LEAST_UNCERTAINTY),1.25*held);
    if !(held > asked) { return asked }
    // (a power of ten below one as a quotient, so 5e-6 is written as itself)
    let k = held.dlog10().floor() as i32;
    let at = |m: f64| if k < 0 { m/10f64.dpowi(-k) } else { m*10f64.dpowi(k) };
    [1.,2.,5.,10.,20.].into_iter().map(at).find(|&x| x >= held).unwrap_or(at(20.))
}

/// **An assembly as STEP's product structure** (AP214): products, each a part with its solid or an
/// assembly of others, and each use of a product in an assembly placed where it stands there. The
/// first product is the root; a product is used only by products before it, so the structure is
/// a tree laid out top down, and a part one definition however many times it is used.
pub struct Assembly { pub products: Vec<Product>,pub uses: Vec<Usage> }

/// A product: a part, its solid in its own coordinates (millimetres), or an assembly (`None`); a
/// part's colour, if it has one, its sRGB components in 0..=1 as `COLOUR_RGB` takes them (an
/// assembly has none); and the curves carried with a part (`Mark`), in its coordinates.
pub struct Product { pub name: String,pub solid: Option<Brep>,pub colour: Option<[f64;3]>,pub marks: Vec<Mark> }

/// A use of product `child` in the assembly `parent`, named, its own axes standing at `placement`
/// in the parent's (right-handed, orthonormal, millimetres).
pub struct Usage { pub parent: usize,pub child: usize,pub name: String,pub placement: Frame }

impl Assembly {
    /// Refused where it is not a tree laid out top down: a use of a product not after its
    /// parent, a part used as an assembly, a product other than the root no assembly uses, or an
    /// assembly with nothing in it; or where a colour is not a part's three numbers in 0..=1.
    pub fn check(&self) -> Result<(),KernelError> {
        let n = self.products.len();
        if n == 0 { return Err(KernelError::failed("an assembly has no product")) }
        for p in &self.products {
            if p.solid.is_none() && !p.marks.is_empty() {
                return Err(KernelError::failed(format!("the assembly `{}` is marked, and only a part is",p.name)))
            }
            match p.colour {
                Some(_) if p.solid.is_none() => return Err(KernelError::failed(format!("the assembly `{}` is coloured, and only a part is",p.name))),
                Some(c) if !c.iter().all(|x| (0. ..=1.).contains(x)) => {
                    return Err(KernelError::failed(format!("the part `{}`'s colour {c:?} is not three numbers in 0..=1",p.name)))
                }
                _ => {}
            }
        }
        let mut used = vec![false;n];
        let mut parent = vec![false;n];
        for u in &self.uses {
            if u.parent >= u.child || u.child >= n {
                return Err(KernelError::failed(format!("the use `{}` places product {} in product {}, which does not come before it",u.name,u.child,u.parent)))
            }
            if self.products[u.parent].solid.is_some() {
                return Err(KernelError::failed(format!("the part `{}` is used as an assembly, of `{}`",self.products[u.parent].name,self.products[u.child].name)))
            }
            used[u.child] = true;
            parent[u.parent] = true;
        }
        if let Some(k) = (1..n).find(|&k| !used[k]) { return Err(KernelError::failed(format!("`{}` is in no assembly",self.products[k].name))) }
        if let Some(k) = (0..n).find(|&k| self.products[k].solid.is_none() && !parent[k]) {
            return Err(KernelError::failed(format!("the assembly `{}` has nothing in it",self.products[k].name)))
        }
        Ok(())
    }
}

/// The assembly as a STEP file, `name` the file's own: every part's solid written once, as in
/// `write`, and every use as the next assembly usage occurrence of its product in its parent's,
/// its shape the transformation carrying the child's axes onto its placement among the parent's
/// (a part's representation and an assembly's each list its own axes, and an assembly's the
/// placement of each product it uses).  The products are written the last first, so each
/// child's representation is written before its parent's.  A coloured part's solid is the item
/// of a styled item, its surfaces filled with the colour on both sides (AP214's presentation, the
/// chain CAD readers take a part's colour from), the styles of one colour written once and
/// shared; the styled items are listed by one presentation representation in the shapes' context.
pub fn write_assembly(a: &Assembly,name: &str,tol: f64,fit: Fit) -> Result<String,KernelError> {
    a.check()?;
    let mut o = begun(&name.replace('\'',"''"));
    let context = application(&mut o);
    let pctx = o.add(format!("PRODUCT_CONTEXT('',#{context},'mechanical')"));
    let gctx = geometric(&mut o);
    let mut held = 0f64;
    let mut dctx = None;
    // each product's definition, representation and its own axes there, once written
    let mut written: Vec<(usize,usize,usize)> = vec![(0,0,0);a.products.len()];
    // each coloured part's solid, and its colour
    let mut coloured: Vec<(usize,[f64;3])> = Vec::new();
    for (k,p) in a.products.iter().enumerate().rev() {
        let (definition,shape) = product(&mut o,&p.name.replace('\'',"''"),context,pctx,&mut dctx);
        let origin = o.placement(&Frame::WORLD);
        let rep = match &p.solid {
            Some(b) => {
                let (solids,most,_) = solid(&mut o,b,tol,fit)?;
                held = held.max(most);
                if let Some(c) = p.colour { coloured.extend(solids.iter().map(|&s| (s,c))); }
                o.add(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',({}),#{gctx})",items(origin,&solids)))
            }
            None => {
                let uses: Vec<(&Usage,usize)> = a.uses.iter().filter(|u| u.parent == k).map(|u| (u,o.placement(&u.placement))).collect();
                let items: Vec<String> = std::iter::once(origin).chain(uses.iter().map(|&(_,at)| at)).map(|i| format!("#{i}")).collect();
                let rep = o.add(format!("SHAPE_REPRESENTATION('',({}),#{gctx})",items.join(",")));
                for (u,at) in uses {
                    let (child,child_rep,child_origin) = written[u.child];
                    let used = u.name.replace('\'',"''");
                    let moved = o.add(format!("ITEM_DEFINED_TRANSFORMATION('','',#{child_origin},#{at})"));
                    let relation = o.add(format!("( REPRESENTATION_RELATIONSHIP('','',#{child_rep},#{rep}) \
                        REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{moved}) SHAPE_REPRESENTATION_RELATIONSHIP() )"));
                    let occurrence = o.add(format!("NEXT_ASSEMBLY_USAGE_OCCURRENCE('{used}','{used}','',#{definition},#{child},$)"));
                    let occurrence_shape = o.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{occurrence})"));
                    o.add(format!("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation},#{occurrence_shape})"));
                }
                rep
            }
        };
        o.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{shape},#{rep})"));
        marked(&mut o,&p.marks,rep,&gctx)?;
        written[k] = (definition,rep,origin);
    }
    presented(&mut o,&coloured,&gctx);
    if !held.is_finite() { return Err(KernelError::failed("a part's geometry is not finite: no uncertainty covers it")) }
    gctx.state(&mut o,statement(tol,held));
    Ok(ended(o))
}

/// The colours `coloured` gives solids, by their ids: each colour's style assignment written once
/// (by its components' bits), a styled item a solid, and the presentation representation in the
/// shapes' context `gctx` that lists them. Nothing where no solid is coloured.
fn presented(o: &mut Out,coloured: &[(usize,[f64;3])],gctx: &Geometric) {
    let mut styles: std::collections::BTreeMap<[u64;3],usize> = Default::default();
    let mut styled: Vec<String> = Vec::new();
    for &(solid,c) in coloured {
        let style = *styles.entry(c.map(f64::to_bits)).or_insert_with(|| {
            let rgb = o.add(format!("COLOUR_RGB('',{},{},{})",real(c[0]),real(c[1]),real(c[2])));
            let fill = o.add(format!("FILL_AREA_STYLE_COLOUR('',#{rgb})"));
            let area = o.add(format!("FILL_AREA_STYLE('',(#{fill}))"));
            let surface = o.add(format!("SURFACE_STYLE_FILL_AREA(#{area})"));
            let side = o.add(format!("SURFACE_SIDE_STYLE('',(#{surface}))"));
            let usage = o.add(format!("SURFACE_STYLE_USAGE(.BOTH.,#{side})"));
            o.add(format!("PRESENTATION_STYLE_ASSIGNMENT((#{usage}))"))
        });
        styled.push(format!("#{}",o.add(format!("STYLED_ITEM('color',(#{style}),#{solid})"))));
    }
    if !styled.is_empty() {
        o.add(format!("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({}),#{gctx})",styled.join(",")));
    }
}

/// A shape representation's items: its axes, and its solids.
fn items(origin: usize,solids: &[usize]) -> String {
    std::iter::once(origin).chain(solids.iter().copied()).map(|i| format!("#{i}")).collect::<Vec<_>>().join(",")
}

/// The application a file's products are defined in (AP214's), its context's id.
fn application(o: &mut Out) -> usize {
    let context = o.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')".into());
    o.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{context})"));
    context
}

/// A product named `name` (escaped already), its definition and that definition's shape: their ids.
/// The definition's context is written beside the first product, and shared by every other.
fn product(o: &mut Out,name: &str,context: usize,pctx: usize,dctx: &mut Option<usize>) -> (usize,usize) {
    let product = o.add(format!("PRODUCT('{name}','{name}','',(#{pctx}))"));
    o.add(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{product}))"));
    let formation = o.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
    let dctx = *dctx.get_or_insert_with(|| o.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{context},'design')")));
    let definition = o.add(format!("PRODUCT_DEFINITION('design','',#{formation},#{dctx})"));
    let shape = o.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
    (definition,shape)
}

/// The context the geometry is written in: its units (millimetres, radians), written first, and
/// its id, kept for the context itself, written once its uncertainty is known (`Geometric::state`).
struct Geometric { id: usize,units: [usize;3] }

impl std::fmt::Display for Geometric {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { self.id.fmt(f) }
}

impl Geometric {
    /// The context, stating `uncertainty` (millimetres).
    fn state(&self,o: &mut Out,uncertainty: f64) {
        let [mm,rad,sr] = self.units;
        let u = o.add(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{mm},'distance_accuracy_value','confusion accuracy')",real(uncertainty)));
        o.put(self.id,format!("( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{u})) \
            GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )"));
    }
}

fn geometric(o: &mut Out) -> Geometric {
    let mm = o.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )".into());
    let rad = o.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )".into());
    let sr = o.add("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )".into());
    Geometric {id:o.reserve(),units:[mm,rad,sr]}
}

/// **A file's text begun**, `name` (escaped already) its own: its header and the opening of its data
/// section, which the entities are written after and `ended` closes — the file written in place,
/// where the entities written whole and then copied behind a header held a sheet's file twice over.
fn begun(name: &str) -> Out {
    Out {text:format!("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Solvent model'),'2;1');\nFILE_NAME('{name}','',(''),(''),'Solvent','Solvent','');\n\
        FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n"),next:1}
}

/// The file `begun` wrote, its data section closed and the file ended.
fn ended(mut o: Out) -> String {
    o.text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    o.text
}

/// **A lump of a solid as the file writes it** (`lumps`): the faces of its outer shell, and of each
/// of its voids' shells, by their indices in the `Brep`, each in its order there.
#[derive(Clone,Debug,PartialEq)]
pub struct Lump { pub outer: Vec<usize>,pub voids: Vec<Vec<usize>> }

/// **The lumps a `Brep` is written as** (#993 stage 2, #1081). ISO 10303-42 holds a `closed_shell`
/// to be a connected face set (its faces, edges and vertices together connected), a
/// `manifold_solid_brep` to be bounded by one outer closed shell, and a void to be an inner
/// shell of a `brep_with_voids`, disjoint from the others and inside its outer shell: so a
/// `Brep` of several shells (its faces' components by the edges they share) is not one closed
/// shell. Where `b` already carries certified shells and lumps (`Brep::lumps`), they are read
/// directly; otherwise its shells are nested by `query::nesting` (each facing out, a lump, or in,
/// a void; a void inside a lump), each lump written as one solid with its voids — the voids each
/// the void nearest inside it — and the lumps in the order of their first faces. A `Brep` of one
/// shell is one lump whatever it faces. Refused, never written as one shell, where its shells nest
/// as no solid's do.
pub fn lumps(b: &Brep) -> Result<Vec<Lump>,KernelError> {
    if !b.lumps().is_empty() {
        return Ok(b.lumps().iter().map(|l| Lump {
            outer:b[l.outer].faces.iter().map(|f| f.index()).collect(),
            voids:l.voids.iter().map(|&v| b[v].faces.iter().map(|f| f.index()).collect()).collect(),
        }).collect())
    }
    let ne = b.edges().len();
    if let Some(fi) = b.faces().iter().position(|f| f.loops.iter().flatten().any(|c| c.edge.index() >= ne)) {
        return Err(KernelError::failed(format!("face {fi} uses no edge of the solid")))
    }
    let shells = b.connected_shells();
    if shells.len() <= 1 { return Ok(vec![Lump {outer:(0..b.faces().len()).collect(),voids:Vec::new()}]) }
    let n = super::query::nesting(b,shells).map_err(|u| KernelError::from(u).saying(|m| format!("its shells nest as no solid's do: {m}")))?;
    Ok((0..n.shells.len()).filter(|&x| n.outward[x]).map(|x| Lump {outer:n.shells[x].iter().map(|f| f.index()).collect(),
        voids:(0..n.shells.len()).filter(|&y| !n.outward[y] && n.about[y] == Some(x)).map(|y| n.shells[y].iter().map(|f| f.index()).collect()).collect()}).collect())
}

impl Lump {
    /// Its faces in the order the file writes them: its outer shell's, then each void's.
    pub fn faces(&self) -> impl Iterator<Item = usize> + '_ { self.outer.iter().chain(self.voids.iter().flatten()).copied() }
}

/// **The lumps a check reads a file of `b` by** (`lumps`): or, for a solid the writer refuses,
/// whose file is never read, one lump of every face in its own order.
pub fn written_lumps(b: &Brep) -> Vec<Lump> {
    lumps(b).unwrap_or_else(|_| vec![Lump {outer:(0..b.faces().len()).collect(),voids:Vec::new()}])
}

/// **`b`'s faces in the order the writer writes them** (`written_lumps`): each lump's outer
/// shell's, then its voids'.
pub fn written_order(b: &Brep) -> Vec<usize> {
    written_lumps(b).iter().flat_map(Lump::faces).collect()
}

/// The solid's topology and geometry, bottom up, to its manifold solids (one a lump, `lumps`, its
/// voids a `BREP_WITH_VOIDS`'s): their ids, the most anything written stands off what it stands
/// for (`held`), and the lumps.
fn solid(o: &mut Out,b: &Brep,tol: f64,fit: Fit) -> Result<(Vec<usize>,f64,Vec<Lump>),KernelError> {
    // (every index in range: a `Brep` handed in from outside the kernel's own construction — read
    // from a file, from JSON — is refused, not followed past its arrays)
    let nv = b.vertices().len();
    if let Some(ei) = b.edges().iter().position(|e| e.v.iter().any(|&v| v.index() >= nv)) { return Err(KernelError::failed(format!("edge {ei} ends on no vertex of the solid"))) }
    // (and a face's edges, by `lumps`)
    let lumps = lumps(b)?;
    // Keep the returned lump indices relative to the caller's solid.
    // Only the interchange copy needs separate uses of a cusp.
    if let Some(copy) = cusp::separate(b)? {
        let (ids,held,_) = solid(o,&copy,tol,fit)?;
        return Ok((ids,held,lumps))
    }
    // the topology, bottom up
    // only the vertices a written edge ends at (a pole's degenerate edge is not written)
    let mut wanted = vec![false;b.vertices().len()];
    for e in b.edges() { if let EdgeCurve::Curve(_) = e.curve { for v in e.v { wanted[v.index()] = true; } } }
    let vertices: Vec<usize> = b.vertices().iter().zip(&wanted).map(|(v,&w)| if w {
        let p = o.point(v.p); o.add(format!("VERTEX_POINT('',#{p})"))
    } else { 0 }).collect();
    // (a vertex stands off its edges' ends by its own tolerance: every curve is written ending
    // where the edge's does)
    let mut held = b.vertices().iter().zip(&wanted).filter(|(_,&w)| w).map(|(v,_)| v.tol()).fold(0.,f64::max);
    let nets: Vec<Option<OnNet>> = face_nets(b).into_iter().map(Option::transpose).collect::<Result<_,_>>()?;
    // (a net several faces share, `face_nets`, written once)
    let mut once: Vec<(Arc<super::nurbs::Net>,usize)> = Vec::new();
    let (surfaces,sheets): (Vec<usize>,Vec<f64>) = b.faces().iter().zip(&nets).map(|(f,n)| match n {
        Some(n) => {
            if let Some(&(_,id)) = once.iter().find(|(m,_)| Arc::ptr_eq(m,&n.net)) { return Ok((id,n.fit)) }
            let id = o.net(&n.net);
            once.push((n.net.clone(),id));
            Ok((id,n.fit))
        }
        None => o.surface(&f.surface,fit),
    }).collect::<Result<Vec<_>,KernelError>>()?.into_iter().unzip();
    let context2 = o.add("( GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE','') )".into());
    // the edge's uses in the faces, each its face and coedge: a seam's two in one face, or one in each
    let mut uses_of: Vec<Vec<(usize,&super::topo::Coedge)>> = vec![Vec::new();b.edges().len()];
    for (fi,f) in b.faces().iter().enumerate() { for c in f.loops.iter().flatten() { if let Some(u) = uses_of.get_mut(c.edge.index()) { u.push((fi,c)) } } }
    // **a pcurve is written only where the curve in space does not say it** (#1045): a seam's two,
    // which alone say which side of the seam each use is; one a reader walking the edge onto its
    // face would not read (`derivable`, `along_closing`); and the kernel's own spline in a face's
    // parameters where the curve in space was fitted to it (the master representation, below).
    // Every other is the edge's curve read on the face, which a reader reads as the kernel does —
    // brep-bench measures each face by its edges' curves in space, and cadrs writes no pcurve —
    // and the worm wheel's were a fifth of its file, fitted within `EXACT` to what the file
    // already held exactly.
    let seam_of = |ei: usize| { let u = &uses_of[ei]; u.len() == 2 && u[0].0 == u[1].0 };

    // **each use's distance off its face and its pcurve read on every core** (`pcurve_plan`): the
    // inversions onto the faces and the fits are nine tenths of a fitted solid's writing (a worm
    // wheel's 180 faces, 3.5 s), and each use's are its own; only the writing is in order
    let flat: Vec<(usize,usize,&super::topo::Coedge)> = uses_of.iter().enumerate()
        .filter(|(ei,_)| matches!(b.edges()[*ei].curve,EdgeCurve::Curve(_)))
        .flat_map(|(ei,us)| us.iter().map(move |&(fi,u)| (ei,fi,u))).collect();
    let spans: Vec<[f64;2]> = crate::util::par::indices(b.faces().len(),|fi| parameter_span(b,fi));
    let folds: Vec<bool> = crate::util::par::indices(b.faces().len(),|fi| folded(b,fi));
    // (and whether each edge's every use is one a reader reads off its curve alone, `derivable`: an
    // edge one face needs its pcurve of is told in each of its faces, not half in space)
    let told: Vec<bool> = crate::util::par::indices(b.edges().len(),|ei| seam_of(ei) || !matches!(b.edges()[ei].curve,EdgeCurve::Curve(_))
        || uses_of[ei].iter().any(|&(fi,u)| folds[fi] || piecewise(u) || along_closing(b,fi,u,nets[fi].as_ref())
            || !derivable(b,fi,u,spans[fi],tol)));
    let read: Vec<(f64,bool,Option<PcurvePlan>)> = crate::util::par::map(&flat,|&(ei,fi,u)| {
        let gap = b.standing(FaceId::new(fi),u).max(b.edges()[ei].tol());
        let derived = !told[ei];
        let planned = !derived || matches!(u.pcurve,super::topo::Pcurve::Curve(_));
        (gap,derived,if planned { pcurve_plan(b,fi,u,tol,fit,nets[fi].as_ref(),gap) } else { None })
    });
    let mut read_of: Vec<Vec<(f64,bool,Option<PcurvePlan>)>> = (0..b.edges().len()).map(|_| Vec::new()).collect();
    for (&(ei,..),r) in flat.iter().zip(read) { read_of[ei].push(r) }
    let mut read_of = read_of.into_iter();
    let edges: Vec<Option<usize>> = b.edges().iter().enumerate().map(|(ei,e)| -> Result<Option<usize>,KernelError> {
        let read = read_of.next().expect("an edge's reading");
        let EdgeCurve::Curve(c) = &e.curve else { return Ok(None) };
        // the curve, and how far it was measured off the edge's
        let (curve,miss) = match c {
            Curve::Line {p,d} => {
                let (p,d) = (o.point(*p),o.direction(*d));
                let v = o.add(format!("VECTOR('',#{d},1.)"));
                (o.add(format!("LINE('',#{p},#{v})")),0.)
            }
            Curve::Circle(f,r) => { let a = o.placement(f); (o.add(format!("CIRCLE('',#{a},{})",real(*r))),0.) }
            Curve::Ellipse(f,a,bb) => { let p = o.placement(f); (o.add(format!("ELLIPSE('',#{p},{},{})",real(*a),real(*bb))),0.) }
            Curve::BSpline(bs) => {
                // (an edge running round a periodic spline's seam written on its own stretch, the
                // same points at the same parameters: a file's spline is not read round, and the
                // whole curve between the edge's vertices is the other stretch of it)
                let piece = bs.leaves(e.t).then(|| bs.segment([e.t[0].min(e.t[1]),e.t[0].max(e.t[1])]));
                let bs = piece.as_ref().unwrap_or(bs);
                let ids: Vec<String> = bs.poles.iter().map(|&p| format!("#{}",o.point(p))).collect();
                (spline(o,bs.degree,&ids,&bs.knots,bs.weights.as_deref()),0.)
            }
            // a loft's rail: the cubic through it, fitted within `FIT`, its parameter the rail's
            Curve::Defined(d) if let Some(&crate::blend::Iso {blend: ref bl,u,..}) = d.of::<crate::blend::Iso>() => {
                let (fit,err) = match smooth(&|v| bl.d1([u,v]).0,FIT) {
                    Some((fit,err)) if err <= FIT => (fit,err),
                    Some((_,err)) => return Err(KernelError::failed(format!("a loft's rail is fitted no nearer than {err:.3e} mm, past the file's {FIT:e}"))),
                    None => return Err(KernelError::failed("a loft's rail could not be fitted (it is degenerate)")),
                };
                let ids: Vec<String> = fit.poles.iter().map(|&p| format!("#{}",o.point(p))).collect();
                (spline(o,fit.degree,&ids,&fit.knots,None),err)
            }
            // a family's rail or rim likewise, its parameter the rail's or the rim's; an affine image
            // of a curve (a rail under a shear); and a plane's cut of a screwed sheet
            Curve::Affine(..) | Curve::Defined(..) => {
                fitted(o,c,e.t,whose(c),tighter(fit,c))?
            }
            // a traced curve: the cubic through its points and tangents within `fit`'s bar, as
            // its pcurves are (`bezier_pcurve`), over its own parameter, as any smooth curve
            // (#1034: its parameter runs evenly along it); where none holds it — a trace with a
            // kink beside a touch, where its point is read no nearer than the two surfaces part —
            // the cubic within the least bar from `Fit::polyline` on, doubled, a cubic of `MOST`
            // pieces holds, which the file then states (it was a polyline there)
            Curve::Traced(_) => {
                let mut within = fit.bar();
                let (poles,knots,miss) = loop {
                    if let Some(fitted) = bezier_curve(c,e.t,within) { break fitted }
                    within = if within < fit.polyline(tol) { fit.polyline(tol) } else { 2.*within };
                    if !(within <= 1e-2*e.tol().max(tol).max(1.)) {
                        return Err(KernelError::failed(format!("a traced curve could not be fitted in {MOST} pieces")))
                    }
                };
                let ids: Vec<String> = poles.iter().map(|&p| format!("#{}",o.point(p))).collect();
                (spline(o,3,&ids,&knots,None),miss)
            }
        };
        // the edge's curve in each face that uses it: a seam's two in one face, or one in each
        let uses = &uses_of[ei];
        let seam = seam_of(ei);
        let before = (o.text.len(),o.next);
        let gaps: Vec<f64> = read.iter().map(|r| r.0).collect();
        let (derived,plans): (Vec<bool>,Vec<Option<PcurvePlan>>) = read.into_iter().map(|r| (r.1,r.2)).unzip();
        // (the curve in space fitted: a pcurve of the kernel's own spline is then the exact one)
        let fitted = miss > 0. || !matches!(c,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) | Curve::BSpline(_));
        let kept = |fi: usize,derived: bool,plan: &PcurvePlan| seam || !derived || (fitted && sheets[fi] == 0. && matches!(plan,PcurvePlan::Own {..}));
        let mut pcurves: Vec<Option<(usize,f64,bool)>> = uses.iter().zip(derived).zip(plans)
            .map(|((&(fi,_),derived),plan)| plan.filter(|plan| kept(fi,derived,plan)).map(|plan| pcurve_written(o,plan,surfaces[fi],context2))).collect();
        // (a seam's two curves are written both or neither: one alone does not say which side of
        // the seam it is)
        if seam && pcurves.iter().any(Option::is_none) {
            o.text.truncate(before.0);
            o.next = before.1;
            pcurves = vec![None,None];
        }
        // what a reader measures the edge off its faces by, at most: its own distance off them,
        // its curve's miss, its faces' surfaces', and its pcurves' (each a distance along the
        // way from the file's curve to the image of the file's pcurve on the file's surface)
        let sheet = uses.iter().map(|&(fi,_)| sheets[fi]).fold(0.,f64::max);
        let drawn = pcurves.iter().flatten().map(|p| p.1).fold(0.,f64::max);
        held = held.max(gaps.iter().fold(0.,|a: f64,&g| a.max(g))+miss+sheet+drawn);
        // (a curve no pcurve is written for is the edge's geometry on its own, a reader putting it
        // on its faces as it does where a file writes none)
        let written: Vec<String> = pcurves.iter().flatten().map(|p| format!("#{}",p.0)).collect();
        // **the representation the file prefers is the exact one** (ISO 10303-42's
        // `master_representation`, which a reader takes where the three differ): the curve in
        // space wherever it is written as itself, and every pcurve but the kernel's own spline in
        // a face's parameters is fitted to it or read off it; a pcurve only where it is such a
        // spline, on a surface written exactly, and the curve in space was fitted (a curve built
        // in a surface's parameters, carried into space and traced or fitted there)
        let master = match uses.iter().zip(&pcurves).filter_map(|(&(fi,_),p)| p.map(|p| (fi,p))).position(|(fi,p)| p.2 && sheets[fi] == 0.) {
            Some(k) if fitted => format!(".PCURVE_S{}.",k+1),
            _ => ".CURVE_3D.".into(),
        };
        let geometry = if written.is_empty() { curve } else {
            o.add(format!("{}('',#{curve},({}),{master})",if seam { "SEAM_CURVE" } else { "SURFACE_CURVE" },written.join(",")))
        };
        Ok(Some(o.add(format!("EDGE_CURVE('',#{},#{},#{geometry},.T.)",vertices[e.v[0].index()],vertices[e.v[1].index()]))))
    }).collect::<Result<_,_>>()?;
    // each face, in its lump's order (its outer shell's faces, then each void's), turned where it
    // bounds a void — its sense and its loops: a void's closed shell is written facing out of the
    // void, a closed shell of its own as a solid of it would be, and its oriented shell (`.F.`)
    // turns it back, so each face's sense in the solid is the kernel's
    let mut faces = vec![String::new();b.faces().len()];
    let voided: Vec<bool> = { let mut v = vec![false;b.faces().len()]; for l in &lumps { for &fi in l.voids.iter().flatten() { v[fi] = true; } } v };
    for fi in lumps.iter().flat_map(Lump::faces) {
        let f = &b.faces()[fi];
        let surface = surfaces[fi];
        let mut bounds = Vec::new();
        for (li,l) in f.loops.iter().enumerate() {
            let mut uses: Vec<String> = Vec::new();
            // (a void's face, its sense turned in its shell, has its loops run the other way with
            // it: each its uses in the reverse order, each turned)
            let turn = voided[fi];
            let ordered: Box<dyn Iterator<Item = &super::topo::Coedge>> = if turn { Box::new(l.iter().rev()) } else { Box::new(l.iter()) };
            for c in ordered {
                let Some(e) = edges[c.edge.index()] else { continue };
                uses.push(format!("#{}",o.add(format!("ORIENTED_EDGE('',*,*,#{e},{})",if c.reversed != turn { ".F." } else { ".T." }))));
            }
            if uses.is_empty() { continue }
            let lp = o.add(format!("EDGE_LOOP('',({}))",uses.join(",")));
            bounds.push(format!("#{}",o.add(format!("{}('',#{lp},.T.)",if li == 0 { "FACE_OUTER_BOUND" } else { "FACE_BOUND" }))));
        }
        // against its surface where the solid reverses it, or where the file's surface runs against
        // the kernel's (`turned`), not both
        let against = (f.reversed != turned(&f.surface)) != voided[fi];
        faces[fi] = format!("#{}",o.add(format!("ADVANCED_FACE('',({}),#{surface},{})",bounds.join(","),if against { ".F." } else { ".T." })));
    }
    let shell = |o: &mut Out,s: &[usize]| o.add(format!("CLOSED_SHELL('',({}))",s.iter().map(|&fi| faces[fi].as_str()).collect::<Vec<_>>().join(",")));
    let solids = lumps.iter().map(|l| {
        let outer = shell(o,&l.outer);
        if l.voids.is_empty() { return o.add(format!("MANIFOLD_SOLID_BREP('',#{outer})")) }
        let voids: Vec<String> = l.voids.iter().map(|v| { let s = shell(o,v); format!("#{}",o.add(format!("ORIENTED_CLOSED_SHELL('',*,#{s},.F.)"))) }).collect();
        o.add(format!("BREP_WITH_VOIDS('',#{outer},({}))",voids.join(",")))
    }).collect();
    Ok((solids,held,lumps))
}
