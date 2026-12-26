//! The STEP file an export writes, verified against the solid it was written from without the
//! kernel's reader (docs/native-speed-plan.md, phase 6). The solid is a valid closed solid already
//! (the construction checked it); what is left to know is that the file says it. So the file is
//! parsed here, a run of entities on each core: every entity must parse and every `#` reference
//! resolve; the solid's topology is walked from the shape representation down (solids — one a
//! lump, a lump with voids a `BREP_WITH_VOIDS` whose voids are closed shells turned — shells,
//! faces, loops, oriented edges, edges, vertices), every edge used exactly twice by the closed
//! shells' faces, each count the solid's (`solvent_cad_brep_summary`) and no entity of those kinds
//! left out of the walk; the units are millimetres and radians; and each face, in the shells'
//! order, of the solid's face's sense (a void's shell's turned back) and on a surface of its kind
//! — with an elementary surface's placement, radii and angle, a B-spline's degrees, knots,
//! multiplicities, poles and weights, a swept surface's axis or direction and its curve's numbers,
//! and an offset's distance and basis, within `NEAR` of the solid's. It is not a check that a reader would rebuild the same solid (that
//! is `--verify-step full`, the kernel's own read-back); it is a check that the file carries this
//! solid's topology and surfaces, entity for entity, as the writer was given them — and that its
//! curves in its faces' parameters are where its edges are (`pcurves`).
use crate::{About,KernelError};
use std::collections::{BTreeMap,BTreeSet};
use super::step_file::{Entity,File,Value};

/// How near a written number must be to the solid's: the writer prints thirteen or fourteen
/// significant digits, so a relative billionth (and a billionth of a millimetre about zero).
const NEAR: f64 = 1e-9;


/// The solid a STEP file must describe (`solvent_cad_brep_summary`'s numbers read).
#[derive(Debug,Clone,PartialEq)]
pub struct Solid { pub solids: usize,pub shells: usize,pub edges: usize,pub vertices: usize,pub faces: Vec<Face> }

/// A face of it: its surface's kind (`GeomAbs_SurfaceType`'s number), whether the solid reverses
/// it, whether the surface the file writes runs against the solid's (`indirect`: a placement
/// left-handed, which the writer writes right-handed, or a lemon, written as its degenerate torus,
/// `step::turned` — the face's sense turned either way), and the surface's numbers
/// (`solvent_cad_brep_summary`; a torus's major radius signed, a lemon's negative).
#[derive(Debug,Clone,PartialEq)]
pub struct Face { pub kind: u8,pub reversed: bool,pub indirect: bool,pub numbers: Vec<f64> }

/// `GeomAbs_SurfaceType`'s numbers for the kinds compared.
const PLANE: u8 = 0;
const CYLINDER: u8 = 1;
const CONE: u8 = 2;
const SPHERE: u8 = 3;
const TORUS: u8 = 4;
const BSPLINE: u8 = 6;
const REVOLUTION: u8 = 7;
const EXTRUSION: u8 = 8;
const OFFSET: u8 = 9;

impl Solid {
    /// The solid a STEP file of the core's own B-rep must describe (`crate::step`): its
    /// counts (a solid a lump, a shell its outer one and each void's: `step::lumps`), and each
    /// face, in the order the writer writes them, its surface as that writer writes it.
    pub fn of(b: &crate::topo::Brep) -> Solid { Solid::of_lumps(b,&crate::step::written_lumps(b)) }
    /// `of`, `b` written as `lumps` (`step::written_lumps`, or what `step::write_stating` wrote:
    /// the same, read once).
    pub fn of_lumps(b: &crate::topo::Brep,lumps: &[crate::step::Lump]) -> Solid {
        // Count the export-only diagonals and faces at nonperiodic cusps.
        if let Ok(Some(copy)) = crate::step::cusp::separate(b) { return Self::of(&copy) }
        use crate::{geom::Surface,topo::EdgeCurve};
        // (in the order the writer writes them: each lump's outer shell's faces, then its voids')
        let mut nets = crate::step::face_nets(b);
        let faces = lumps.iter().flat_map(crate::step::Lump::faces).map(|fi| (fi,&b.faces()[fi])).map(|(fi,f)| {
            // a sheet, a loft's face, a family's wall and an affine image are written as nets (one
            // the writer could not fit was refused there, and has no numbers here)
            if let Some(net) = nets[fi].take() {
                let numbers = net.map(|n| crate::step::net_numbers(&n.net)).unwrap_or_default();
                return Face {kind:BSPLINE,reversed:f.reversed,indirect:false,numbers}
            }
            // a swept surface: its axis or direction, and its curve's numbers (`swept`)
            match &f.surface {
                Surface::Revolution(g,c) => {
                    let numbers = g.o.iter().chain(&g.z).copied().chain(curve_numbers(c)).collect();
                    return Face {kind:REVOLUTION,reversed:f.reversed,indirect:false,numbers}
                }
                Surface::Extrusion(g,c) => {
                    let numbers = g.z.iter().copied().chain([1.]).chain(curve_numbers(c)).collect();
                    return Face {kind:EXTRUSION,reversed:f.reversed,indirect:false,numbers}
                }
                // a sheet's offset (read from a file): its distance, and its basis net's numbers
                Surface::Offset(_,n,d) => {
                    let numbers = [*d].into_iter().chain(crate::step::net_numbers(n)).collect();
                    return Face {kind:OFFSET,reversed:f.reversed,indirect:false,numbers}
                }
                _ => {}
            }
            let (frame,scalars) = crate::geom::written(&f.surface);
            let kind = match f.surface { Surface::Plane(_) => PLANE,Surface::Cylinder(..) => CYLINDER,
                Surface::Cone(..) => CONE,Surface::Sphere(..) => SPHERE,Surface::Torus(..) => TORUS,
                Surface::Revolution(..) => REVOLUTION,Surface::Extrusion(..) => EXTRUSION,
                Surface::Defined(..) | Surface::BSpline(..) | Surface::Affine(..) | Surface::Tube(..) => BSPLINE,
                Surface::Offset(..) => OFFSET };
            let mut numbers: Vec<f64> = frame.o.iter().chain(&frame.z).chain(&frame.x).copied().collect();
            numbers.extend(scalars);
            Face {kind,reversed:f.reversed,indirect:crate::step::turned(&f.surface),numbers}
        }).collect();
        // a pole's degenerate edge is not written, nor a vertex only it ends at
        let written: Vec<&crate::topo::Edge> = b.edges().iter().filter(|e| matches!(e.curve,EdgeCurve::Curve(_))).collect();
        let mut used = vec![false;b.vertices().len()];
        for e in &written { for v in e.v { used[v.index()] = true; } }
        Solid {solids:lumps.len(),shells:lumps.iter().map(|l| 1+l.voids.len()).sum(),edges:written.len(),vertices:used.iter().filter(|&&u| u).count(),faces}
    }
    /// Read the kernel's summary.
    pub fn read(summary: &[f64]) -> Result<Solid,KernelError> {
        let bad = || KernelError::failed("a malformed solid summary");
        if summary.len() < 6 || summary[0] != 1. { return Err(bad()) }
        let n = |x: f64| x as usize;
        let mut faces = Vec::new();
        let mut at = 6;
        while at < summary.len() {
            let [kind,sense,count] = summary.get(at..at+3).ok_or_else(bad)?.try_into().unwrap();
            let numbers = summary.get(at+3..at+3+n(count)).ok_or_else(bad)?.to_vec();
            let sense = sense as u8;
            faces.push(Face {kind:kind as u8,reversed:sense & 1 != 0,indirect:sense & 2 != 0,numbers});
            at += 3+n(count);
        }
        if faces.len() != n(summary[3]) { return Err(bad()) }
        Ok(Solid {solids:n(summary[1]),shells:n(summary[2]),edges:n(summary[4]),vertices:n(summary[5]),faces})
    }
}

/// The numbers of the curve a swept surface sweeps as `crate::step`'s writer writes it (#993
/// stage 2), first a code: `0` a line, its point, its unit direction and its vector's length; `1` a
/// circle, its placement (origin, axis, reference direction) and radius; `2` an ellipse, the same
/// and its two semi-axes; `3` a B-spline, its degree, its poles' and distinct knots' counts,
/// whether rational, its poles, its knots' multiplicities and values, and its weights; `4` a curve
/// the writer fits a B-spline to (a turned contact's meridian, a slid contour), whose numbers are
/// the fit's and not compared; `5` any other, which the writer refuses.
fn curve_numbers(c: &crate::geom::Curve) -> Vec<f64> {
    use crate::geom::Curve;
    let frame = |f: &crate::geom::Frame| f.o.iter().chain(&f.z).chain(&f.x).copied().collect::<Vec<f64>>();
    if c.exact_span().is_some() { return vec![4.] }
    match c {
        Curve::Line {p,d} => {
            let l = crate::util::space::norm(*d);
            [0.].into_iter().chain(*p).chain(d.map(|x| x/l)).chain([l]).collect()
        }
        Curve::Circle(f,r) => [1.].into_iter().chain(frame(f)).chain([*r]).collect(),
        Curve::Ellipse(f,a,b) => [2.].into_iter().chain(frame(f)).chain([*a,*b]).collect(),
        Curve::BSpline(b) => {
            let k = crate::nurbs::distinct(&b.knots);
            let mut out = vec![3.,b.degree as f64,b.poles.len() as f64,k.len() as f64,if b.weights.is_some() { 1. } else { 0. }];
            out.extend(b.poles.iter().flatten());
            out.extend(k.iter().map(|k| k.1 as f64));
            out.extend(k.iter().map(|k| k.0));
            if let Some(w) = &b.weights { out.extend(w); }
            out
        }
        _ => vec![5.],
    }
}

/// What the verification found: the file's entity count and its solid's counts.
#[derive(Debug)]
pub struct Verified { pub entities: usize,pub faces: usize,pub edges: usize,pub vertices: usize,pub splines: usize }

fn near(a: f64,b: f64) -> bool { (a-b).abs() <= NEAR*(1.+a.abs().max(b.abs())) }

/// A file's entities (`step_file::File`), its units the millimetre and the radian: what the
/// kernel's own writer writes.
fn read<'a>(text: &'a str,lap: &dyn Fn(&str)) -> Result<File<'a>,KernelError> {
    let file = File::parse(text,lap)?;
    let entities = &file.entities;
    let unit = |kind: &str,prefix: Option<&str>,name: &str| entities.iter().any(|e| e.is(kind) && e.part("SI_UNIT").is_some_and(|v| v.len() == 2
        && v[0].word() == prefix && v[1].word() == Some(name)));
    if !unit("LENGTH_UNIT",Some("MILLI"),"METRE") { return Err(KernelError::failed("the file's length unit is not the millimetre")) }
    if !unit("PLANE_ANGLE_UNIT",None,"RADIAN") { return Err(KernelError::failed("the file's plane angle unit is not the radian")) }
    Ok(file)
}


/// The one entity `by` lists for `r`, else why not.
fn one(by: &BTreeMap<u32,Vec<u32>>,r: u32,what: &str) -> Result<u32,KernelError> {
    match by.get(&r).map(Vec::as_slice) {
        Some(&[x]) => Ok(x),
        Some(many) => Err(KernelError::failed(format!("{what}: {} of them for #{r}, not one",many.len()))),
        None => Err(KernelError::failed(format!("{what}: none for #{r}"))),
    }
}

/// What walking a solid's topology found: its faces, the edges and vertices they use, and how many
/// of its faces are on B-splines.
struct Walked { faces: usize,edges: BTreeSet<u32>,vertices: BTreeSet<u32>,splines: usize }

/// Verify a STEP file's text against the solid it was written from.
pub fn verify(text: &str,solid: &Solid) -> Result<Verified,KernelError> {
    let debug = crate::util::context::says(crate::util::context::Say::Step);
    let clock = crate::util::clock::Instant::now();
    let lap = |what: &str| if debug { eprintln!("step check: {what} {:?}",clock.elapsed()) };
    let file = read(text,&lap)?;
    // the topology, from the shape representation down
    let breps = solids(&file);
    let represented: BTreeSet<u32> = file.entities.iter().filter(|e| e.is("ADVANCED_BREP_SHAPE_REPRESENTATION"))
        .flat_map(|e| e.part("ADVANCED_BREP_SHAPE_REPRESENTATION").and_then(|v| v.get(1)).and_then(Value::list).unwrap_or(&[])
            .iter().filter_map(Value::reference).collect::<Vec<_>>()).collect();
    let shells_in_file = file.count("CLOSED_SHELL")+file.count("OPEN_SHELL");
    if breps.len() != solid.solids || shells_in_file != solid.shells || solids_counted(&file) != breps.len() {
        return Err(KernelError::failed(format!("the file has {} solids and {shells_in_file} shells, the solid {} and {}",breps.len(),solid.solids,solid.shells)));
    }
    for b in &breps {
        if !represented.contains(&b.id) { return Err(KernelError::failed(format!("the solid #{} is not an item of the shape representation",b.id))) }
    }
    let walked = walk(&file,&breps,solid,true,&lap)?;
    lap("walked");
    pcurves(&file)?;
    lap("curves in parameters");
    Ok(Verified {entities:file.entities.len(),faces:walked.faces,edges:walked.edges.len(),vertices:walked.vertices.len(),splines:walked.splines})
}

/// **Every curve in a face's parameters the file writes lies on its edge, and on its sheet's
/// domain** (`step`'s `pcurve_plan`), along the edge's stretch of its curve: at eight places between each two of its knots (thirty-two
/// along a line or a conic) its image stands within twice the uncertainty the file states of the
/// edge's curve at the same parameter, and on a net it leaves the domain by no more than
/// `OUTSIDE` of its width. The net is read past its domain as a reader reads it, on its end
/// spans' continuation, not held at the domain's edge as `Surface::point` holds it: a curve run
/// 4929 widths off a sheet beside the corner it is collapsed at read as standing on the corner,
/// and a file OCCT read as twice the solid's volume passed (CADGenBench 243 written again). A
/// surface read as another in its place (`Sheet::seat`), or whose parameters are no scaling of the
/// file's, is passed over.
fn pcurves(file: &File) -> Result<(),KernelError> {
    use crate::geom::{Curve,Surface};
    use crate::step_read::{context::Context,geometry::{Flat,Geometry}};
    let failed = |m: String| KernelError::failed(m);
    let stated = file.entities.iter().filter_map(|e| e.part("UNCERTAINTY_MEASURE_WITH_UNIT")?.first()?.measure()).fold(0.,f64::max);
    let g = Geometry {file,context:Context {entity:0,length:1.,angle:1.,uncertainty:Some(stated)}};
    let edges: Vec<(u32,&[Value])> = file.entities.iter().filter_map(|e| match e.simple() { Some(("EDGE_CURVE",v)) => Some((e.id,v)),_ => None }).collect();
    let one = |&(id,v): &(u32,&[Value])| -> Result<(),KernelError> {
        let refused = |r: crate::step_read::Refusal| failed(format!("the edge #{id}: {r}"));
        let Some(("SURFACE_CURVE" | "SEAM_CURVE",sc)) = v.get(3).and_then(Value::reference).and_then(|r| file.get(r).simple()) else { return Ok(()) };
        let spatial = g.curve(id,sc.get(1).and_then(Value::reference)).map_err(refused)?;
        let (c,rate) = (&spatial.curve,spatial.rate);
        let end = |k: usize| -> Result<_,KernelError> {
            let (_,x) = file.of(v.get(k).and_then(Value::reference),&["VERTEX_POINT"],&format!("the edge #{id}"))?;
            g.point(id,x.get(1).and_then(Value::reference)).map_err(refused)
        };
        // the edge's stretch of its curve, along the curve's own way: round a circle past where it
        // starts, and past a closed spline's joint in two
        let (mut from,mut to) = (end(1)?,end(2)?);
        if v.get(4).and_then(Value::logical) == Some(false) { (from,to) = (to,from) }
        // (an arc starting a hair before its circle's start is read from the start, as it is written)
        let round = matches!(c,Curve::Circle(..) | Curve::Ellipse(..));
        let (mut a,mut z) = (if round { crate::step::start_read(c,from) } else { c.inverse(from) },c.inverse(to));
        let stretches = match c {
            Curve::BSpline(b) => {
                let [lo,hi] = b.domain();
                let near = 1e-9*(hi-lo);
                let shut = crate::util::space::distance(c.point(lo),c.point(hi)) <= 2.*stated;
                if shut && hi-a <= near { a = lo }
                if shut && z-lo <= near { z = hi }
                if a < z { vec![[a,z]] } else if shut { vec![[a,hi],[lo,z]] } else { vec![[z,a]] }
            }
            _ => { if z <= a { if let Some(p) = c.period() { z += p } } vec![[a,z]] }
        };
        for pc in sc.get(2).and_then(Value::list).unwrap_or(&[]).iter().filter_map(Value::reference) {
            let (_,p) = file.of(Some(pc),&["PCURVE"],&format!("the edge #{id}"))?;
            let sheet = g.surface(pc,p.get(1).and_then(Value::reference)).map_err(refused)?;
            if sheet.seat.is_some() { continue }
            let rep = p.get(2).and_then(Value::reference);
            let (_,d) = file.of(rep,&["DEFINITIONAL_REPRESENTATION"],&format!("the curve #{pc}"))?;
            let item = d.get(1).and_then(Value::list).and_then(|l| l.first()).and_then(Value::reference);
            let Some(flat) = g.flat(pc,item).map_err(refused)?.scaled(sheet.scale) else { continue };
            // (its edge's stretch alone, the rest of its curve being no part of the solid, cut at
            // a spline's own knots)
            let mut at: Vec<Vec<f64>> = stretches.iter().map(|&[a,z]| (0..=4).map(|k| (a+(z-a)*k as f64/4.)/rate).collect()).collect();
            if let Flat::Curve(Curve::BSpline(b)) = &flat {
                let [lo,hi] = b.domain();
                for s in &mut at {
                    let [a,z] = [s[0].max(lo),s[s.len()-1].min(hi)];
                    *s = std::iter::once(a).chain(crate::nurbs::distinct(&b.knots).into_iter().map(|k| k.0).filter(|&k| k > a && k < z)).chain([z]).collect();
                }
            }
            let mut off = (0f64,0.);
            for w in at.iter().flat_map(|s| s.windows(2)) {
                for k in 0..=8 {
                    let t = w[0]+(w[1]-w[0])*((k as f64+0.381966)/8.).min(1.);
                    let q = flat.at(t);
                    let x = match &sheet.surface {
                        Surface::BSpline(_,n) => {
                            let d = n.domain();
                            let out = (0..2).map(|k| (d[k][0]-q[k]).max(q[k]-d[k][1])/(d[k][1]-d[k][0])).fold(0.,f64::max);
                            if !(out <= OUTSIDE) {
                                return Err(failed(format!("the edge #{id}'s curve #{pc} leaves its surface's domain, by {out:.3e} of its width at {t}")))
                            }
                            n.d2_continued(q[0],q[1])[0]
                        }
                        s => s.point(q),
                    };
                    let d = crate::util::space::distance(x,c.point(t*rate));
                    if !(d <= off.0) { off = (d,t) }
                }
            }
            if !(off.0 <= 2.*stated) {
                return Err(failed(format!("the edge #{id}'s curve #{pc} stands {:.3e} mm off it at {}, where the file states {stated:e}",off.0,off.1)))
            }
        }
        Ok(())
    };
    crate::util::par::indices(edges.len(),|k| one(&edges[k])).into_iter().collect()
}

/// How far off its net's domain `pcurves` lets a curve run, in the domain's width: a hundredth. A
/// curve a file gave is written again as it is, and those of sound parts run up to 1.6e-3 past their
/// sheets (CADGenBench 206 and 242); one run off beside a collapsed corner ran 0.12 and more.
const OUTSIDE: f64 = 1e-2;

/// The kinds of entity a solid is written as: a lump, and a lump with voids.
const SOLIDS: [&str;2] = ["MANIFOLD_SOLID_BREP","BREP_WITH_VOIDS"];

/// Whether `e` is a solid: a simple entity of a kind in `SOLIDS`.
fn is_solid(e: &Entity) -> bool { e.simple().is_some_and(|(n,_)| SOLIDS.contains(&n)) }

/// A file's solids (`is_solid`), in its order.
fn solids<'a,'b>(file: &'b File<'a>) -> Vec<&'b Entity<'a>> {
    file.entities.iter().filter(|e| is_solid(e)).collect()
}

/// How many of a file's entities are of a kind in `SOLIDS` (`File::count`, which counts a complex
/// entity of either too): as many as its `solids`, in a file the writer made.
fn solids_counted(file: &File) -> usize { SOLIDS.iter().map(|n| file.count(n)).sum() }

/// Walk the solids `breps` from their closed shells down against `solid`: each solid's outer
/// closed shell, and a `BREP_WITH_VOIDS`'s voids, each an `ORIENTED_CLOSED_SHELL` of a closed
/// shell turned (`.F.`: written facing out of its void, as a solid of it would); each face, in the
/// shells' order, bounded by loops of oriented edges or a pole's vertex, of the solid face's sense
/// (a void's turned back) and on its surface; every edge used twice; as many edges and vertices as
/// the solid. `whole` where they are the file's only solids, so the file has no face, edge or
/// vertex the walk leaves out.
fn walk(file: &File,breps: &[&Entity],solid: &Solid,whole: bool,lap: &dyn Fn(&str)) -> Result<Walked,KernelError> {
    let count = |name: &str| if whole { Some(file.count(name)) } else { None };
    // each face, and whether the shell it is listed in is turned (a void's)
    let mut faces: Vec<(u32,bool)> = Vec::new();
    let mut listed = |shell: Option<u32>,turned: bool,what: &str| -> Result<(),KernelError> {
        let (_,shell) = file.of(shell,&["CLOSED_SHELL"],what)?;
        for f in shell.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed("a closed shell without faces"))? {
            faces.push((f.reference().ok_or_else(|| KernelError::failed("a shell's face is not a reference"))?,turned));
        }
        Ok(())
    };
    for b in breps {
        let (kind,v) = b.simple().ok_or_else(|| KernelError::failed(format!("the solid #{} is a complex entity",b.id)))?;
        let what = format!("the solid #{}",b.id);
        listed(v.get(1).and_then(Value::reference),false,&what)?;
        if kind != "BREP_WITH_VOIDS" { continue }
        let voids = v.get(2).and_then(Value::list).filter(|l| !l.is_empty()).ok_or_else(|| KernelError::failed(format!("{what}: a solid with voids lists none")))?;
        for void in voids {
            let (_,o) = file.of(void.reference(),&["ORIENTED_CLOSED_SHELL"],&what)?;
            if o.get(3).and_then(Value::logical) != Some(false) { return Err(KernelError::failed(format!("{what}: a void's oriented shell not turned (.F.)"))) }
            listed(o.get(2).and_then(Value::reference),true,&what)?;
        }
    }
    let turned: Vec<bool> = faces.iter().map(|f| f.1).collect();
    let faces: Vec<u32> = faces.into_iter().map(|f| f.0).collect();
    if faces.len() != solid.faces.len() || count("ADVANCED_FACE").is_some_and(|n| n != faces.len()) {
        return Err(KernelError::failed(format!("the file's shells list {} faces of its {} faces, the solid has {}",faces.len(),file.count("ADVANCED_FACE"),solid.faces.len())));
    }
    lap("counted");
    let mut uses: BTreeMap<u32,u32> = BTreeMap::new();
    let mut vertices: BTreeSet<u32> = Default::default();
    let mut splines = 0;
    // the seam edges a whole torus's face leaves unwritten: a face on a toroidal surface bounded by
    // vertex loops alone is the whole closed surface (OCCT 7.6's writer writes a whole torus so),
    // its two seams, used by it alone, implied
    let mut implied = 0;
    for (k,(&f,expected)) in faces.iter().zip(&solid.faces).enumerate() {
        let what = format!("face {k} (#{f})");
        let (_,face) = file.of(Some(f),&["ADVANCED_FACE"],&what)?;
        let bounds = face.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("{what}: no bounds")))?;
        let only_vertices = !bounds.is_empty() && bounds.iter().all(|b| file.of(b.reference(),&["FACE_BOUND","FACE_OUTER_BOUND"],&what)
            .ok().and_then(|(_,b)| file.of(b.get(1).and_then(Value::reference),&["EDGE_LOOP","VERTEX_LOOP"],&what).ok())
            .is_some_and(|(kind,_)| kind == "VERTEX_LOOP"));
        if only_vertices && expected.kind == TORUS { implied += 2; }
        for bound in bounds {
            let (_,bound) = file.of(bound.reference(),&["FACE_BOUND","FACE_OUTER_BOUND"],&what)?;
            bound.get(2).and_then(Value::logical).ok_or_else(|| KernelError::failed(format!("{what}: a bound without an orientation")))?;
            // a loop of edges, or the one vertex a pole leaves (the writer writes no degenerate edge)
            let (kind,edge_loop) = file.of(bound.get(1).and_then(Value::reference),&["EDGE_LOOP","VERTEX_LOOP"],&what)?;
            if kind == "VERTEX_LOOP" {
                let vertex = edge_loop.get(1).and_then(Value::reference);
                let (_,point) = file.of(vertex,&["VERTEX_POINT"],&what)?;
                file.of(point.get(1).and_then(Value::reference),&["CARTESIAN_POINT"],&what)?;
                vertices.insert(vertex.unwrap());
                continue;
            }
            for oriented in edge_loop.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("{what}: an empty loop")))? {
                let (_,oriented) = file.of(oriented.reference(),&["ORIENTED_EDGE"],&what)?;
                oriented.get(4).and_then(Value::logical).ok_or_else(|| KernelError::failed(format!("{what}: an oriented edge without an orientation")))?;
                let edge = oriented.get(3).and_then(Value::reference);
                let (_,curve) = file.of(edge,&["EDGE_CURVE"],&what)?;
                *uses.entry(edge.unwrap()).or_insert(0) += 1;
                for v in [1,2] {
                    let vertex = curve.get(v).and_then(Value::reference);
                    let (_,point) = file.of(vertex,&["VERTEX_POINT"],&what)?;
                    file.of(point.get(1).and_then(Value::reference),&["CARTESIAN_POINT"],&what)?;
                    vertices.insert(vertex.unwrap());
                }
            }
        }
        let same_sense = face.get(3).and_then(Value::logical).ok_or_else(|| KernelError::failed(format!("{what}: no sense")))?;
        if (same_sense != turned[k]) != (expected.reversed == expected.indirect) { return Err(KernelError::failed(format!("{what}: its sense is {same_sense}{}, the solid's face \
            {}{}",if turned[k] { " in a void's shell turned" } else { "" },if expected.reversed { "reversed" } else { "forward" },
            if expected.indirect { " on a surface written against it" } else { "" }))) }
        let surface = face.get(2).and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("{what}: no surface")))?;
        if surface_matches(&|r| file.get(r),surface,expected).map_err(|e| e.saying(|e| format!("{what}: {e}")))? { splines += 1; }
    }
    if let Some((e,n)) = uses.iter().find(|(_,&n)| n != 2) { return Err(KernelError::failed(format!("the edge #{e} is used {n} times by the shell's faces, not twice"))) }
    if uses.len()+implied != solid.edges || count("EDGE_CURVE").is_some_and(|n| n != uses.len()) {
        return Err(KernelError::failed(format!("the file's faces use {} of its {} edges, the solid has {}",uses.len(),file.count("EDGE_CURVE"),solid.edges)));
    }
    if vertices.len() != solid.vertices || count("VERTEX_POINT").is_some_and(|n| n != vertices.len()) {
        return Err(KernelError::failed(format!("the file's edges end at {} of its {} vertices, the solid has {}",vertices.len(),file.count("VERTEX_POINT"),solid.vertices)));
    }
    Ok(Walked {faces:faces.len(),edges:uses.into_keys().collect(),vertices,splines})
}

/// A mark as its file must say it (`crate::step::Mark`): its name, its curve's numbers
/// (`curve_numbers`) and, where it is no whole conic, the parameters it is trimmed at.
#[derive(Clone,Debug)]
pub struct Marked { pub name: String,pub numbers: Vec<f64>,pub trims: Option<[f64;2]> }

impl Marked {
    /// What a file of the marks `marks` must say of each.
    pub fn of(marks: &[crate::step::Mark]) -> Vec<Marked> {
        marks.iter().map(|m| Marked {name:m.name.clone(),numbers:curve_numbers(&m.curve),trims:(!m.whole()).then_some(m.span)}).collect()
    }
}

/// Verify the marks of a file of one solid (`crate::step::write_marked`): `marks`, and no other.
pub fn verify_marks(text: &str,marks: &[Marked]) -> Result<(),KernelError> {
    let file = read(text,&|_| {})?;
    let reps = file.all("ADVANCED_BREP_SHAPE_REPRESENTATION");
    let [rep] = reps[..] else { return Err(KernelError::failed(format!("the file has {} solid representations, not one",reps.len()))) };
    marks_of(&file,rep.id,marks,"the part")?;
    let sets = file.count("GEOMETRIC_CURVE_SET");
    if sets != !marks.is_empty() as usize { return Err(KernelError::failed(format!("the file has {sets} sets of curves for {} marks",marks.len()))) }
    Ok(())
}

/// The marks of the part represented by `rep` are `marks`, in order: the one set of curves of the
/// one wireframe representation related to it, in its context.
fn marks_of(file: &File,rep: u32,marks: &[Marked],what: &str) -> Result<(),KernelError> {
    let refused = |m: String| Err(KernelError::failed(format!("{what}: {m}")));
    let related: Vec<u32> = file.all("SHAPE_REPRESENTATION_RELATIONSHIP").iter().filter_map(|e| {
        let (_,v) = e.simple()?;
        (v.get(2)?.reference() == Some(rep)).then(|| v.get(3)?.reference())?
    }).collect();
    if related.len() != !marks.is_empty() as usize { return refused(format!("{} wireframes are related to its shape, for {} marks",related.len(),marks.len())) }
    let Some(&wire) = related.first() else { return Ok(()) };
    let (_,w) = file.of(Some(wire),&["GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION"],what)?;
    let context = |r: u32| file.get(r).simple().and_then(|(_,v)| v.get(2)).and_then(Value::reference);
    if context(wire) != context(rep) { return refused("its marks are not in its shape's context".into()) }
    let sets: Vec<u32> = w.get(1).and_then(Value::list).unwrap_or(&[]).iter().filter_map(Value::reference)
        .filter(|&r| file.get(r).is("GEOMETRIC_CURVE_SET")).collect();
    let [set] = sets[..] else { return refused(format!("its wireframe has {} sets of curves",sets.len())) };
    let (_,s) = file.of(Some(set),&["GEOMETRIC_CURVE_SET"],what)?;
    let curves: Vec<u32> = s.get(1).and_then(Value::list).unwrap_or(&[]).iter().filter_map(Value::reference).collect();
    if curves.len() != marks.len() { return refused(format!("the file has {} marks of its {}",curves.len(),marks.len())) }
    let get = |r: u32| file.get(r);
    for (&r,m) in curves.iter().zip(marks) {
        let mut on = r;
        let mut trims = None;
        let named = file.get(r).simple().and_then(|(_,v)| v.first()).and_then(Value::text);
        if let Some(("TRIMMED_CURVE",v)) = file.get(r).simple() {
            let trim = |k: usize| v.get(k).and_then(Value::list).and_then(|l| l.first()).and_then(Value::measure);
            let (Some(a),Some(b),Some(true),Some(c)) = (trim(2),trim(3),v.get(4).and_then(Value::logical),v.get(1).and_then(Value::reference)) else {
                return refused(format!("the mark `{}` is trimmed by no two parameters",m.name))
            };
            (on,trims) = (c,Some([a,b]));
        }
        if named != Some(m.name.replace('\'',"''").as_str()) { return refused(format!("the mark `{}` is named {named:?}",m.name)) }
        let numbers = swept_curve(&get,Some(on))?;
        let same = |a: &[f64],b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(&a,&b)| near(a,b));
        let trimmed = match (trims,m.trims) { (None,None) => true,(Some(a),Some(b)) => same(&a,&b),_ => false };
        if !(same(&numbers,&m.numbers) && trimmed) { return refused(format!("the mark `{}` is written as another curve",m.name)) }
    }
    Ok(())
}

/// The product structure an assembly's STEP file must say (`crate::step::write_assembly`):
/// each product's name and, for a part, the solid it is and its colour if it has one (sRGB in
/// 0..=1); each use of a product in an assembly; and each product's marks.
pub struct Structure { pub products: Vec<(String,Option<Solid>,Option<[f64;3]>)>,pub uses: Vec<Use>,pub marks: Vec<Vec<Marked>> }

/// A use of product `child` in product `parent`, its axes standing at `placement` among the
/// parent's: its origin, its z and its x.
pub struct Use { pub parent: usize,pub child: usize,pub placement: [f64;9] }

impl Structure {
    /// The structure a STEP file of the assembly `a` must say.
    pub fn of(a: &crate::step::Assembly) -> Structure {
        Structure {
            products: a.products.iter().map(|p| (p.name.clone(),p.solid.as_ref().map(Solid::of),p.colour)).collect(),
            marks: a.products.iter().map(|p| Marked::of(&p.marks)).collect(),
            uses: a.uses.iter().map(|u| {
                let f = &u.placement;
                Use {parent:u.parent,child:u.child,placement:[f.o[0],f.o[1],f.o[2],f.z[0],f.z[1],f.z[2],f.x[0],f.x[1],f.x[2]]}
            }).collect(),
        }
    }
}

/// Verify an assembly's STEP file against the structure it was written from: each product by
/// name, written the last first, its definition's one shape represented once — a part's by an
/// advanced B-rep whose one solid is walked against the part's as `verify` walks one, an
/// assembly's by a shape representation; every face, edge and vertex in the file one part's; and
/// every next assembly usage occurrence one of the structure's uses, each once: its parent's and
/// its child's definitions, its shape the child's representation carried into the parent's by a
/// transformation from the child's own axes to the use's placement, each an item of its
/// representation; every coloured part's every solid the item of one styled item whose style
/// resolves to the part's colour, an uncoloured part's solids styled by nothing, and every styled
/// item a part's solid's, listed once by a presentation representation in that part's context.
/// What was counted is summed over the parts.
pub fn verify_assembly(text: &str,s: &Structure) -> Result<Verified,KernelError> {
    let file = read(text,&|_| {})?;
    let products = file.all("PRODUCT");
    if products.len() != s.products.len() {
        return Err(KernelError::failed(format!("the file has {} products, the assembly {}",products.len(),s.products.len())))
    }
    let defs = Definitions::of(&file);
    let n = s.products.len();
    let (mut defined,mut reps,mut contexts) = (vec![0u32;n],vec![0u32;n],vec![None;n]);
    let mut items: Vec<BTreeSet<u32>> = vec![BTreeSet::new();n];
    // each part's solids, walked, and the part each is
    let (mut walked,mut solids): (Vec<Walked>,usize) = (Vec::new(),0);
    let mut owner: BTreeMap<u32,usize> = BTreeMap::new();
    for (p,(k,(name,solid,_))) in products.iter().zip(s.products.iter().enumerate().rev()) {
        let what = format!("the product `{name}`");
        let written = p.simple().and_then(|(_,v)| v.get(1)).and_then(Value::text);
        if written != Some(name.replace('\'',"''").as_str()) { return Err(KernelError::failed(format!("{what}: the file's is named {written:?}"))) }
        let (definition,rep) = defs.represented(&file,p.id,&what)?;
        let kind = if solid.is_some() { "ADVANCED_BREP_SHAPE_REPRESENTATION" } else { "SHAPE_REPRESENTATION" };
        let (_,values) = file.of(Some(rep),&[kind],&format!("{what}'s representation"))?;
        items[k] = values.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("{what}: a representation without items")))?
            .iter().filter_map(Value::reference).collect();
        (defined[k],reps[k],contexts[k]) = (definition,rep,values.get(2).and_then(Value::reference));
        marks_of(&file,rep,s.marks.get(k).map_or(&[][..],|m| &m[..]),&what)?;
        let Some(solid) = solid else { continue };
        let breps: Vec<&Entity> = items[k].iter().map(|&r| file.get(r)).filter(|e| is_solid(e)).collect();
        if breps.len() != solid.solids { return Err(KernelError::failed(format!("{what}: its representation has {} solids, the part {}",breps.len(),solid.solids))) }
        walked.push(walk(&file,&breps,solid,false,&|_| {}).map_err(|e| e.saying(|e| format!("{what}: {e}")))?);
        solids += breps.len();
        owner.extend(breps.iter().map(|b| (b.id,k)));
    }
    // every face, edge and vertex is one part's
    let sum = |f: &dyn Fn(&Walked) -> usize| walked.iter().map(f).sum::<usize>();
    let (faces,splines,edge_uses,vertex_uses) = (sum(&|w| w.faces),sum(&|w| w.splines),sum(&|w| w.edges.len()),sum(&|w| w.vertices.len()));
    let edges: BTreeSet<u32> = walked.iter().flat_map(|w| w.edges.iter().copied()).collect();
    let vertices: BTreeSet<u32> = walked.iter().flat_map(|w| w.vertices.iter().copied()).collect();
    let in_file = solids_counted(&file);
    if solids != in_file { return Err(KernelError::failed(format!("the file has {in_file} solids, its parts {solids}"))) }
    if faces != file.count("ADVANCED_FACE") { return Err(KernelError::failed(format!("the file has {} faces, its parts {faces}",file.count("ADVANCED_FACE")))) }
    if edge_uses != edges.len() || edges.len() != file.count("EDGE_CURVE") {
        return Err(KernelError::failed(format!("the file has {} edges, its parts {edge_uses} ({} apart)",file.count("EDGE_CURVE"),edges.len())))
    }
    if vertex_uses != vertices.len() || vertices.len() != file.count("VERTEX_POINT") {
        return Err(KernelError::failed(format!("the file has {} vertices, its parts {vertex_uses} ({} apart)",file.count("VERTEX_POINT"),vertices.len())))
    }
    let (sets,marked) = (file.count("GEOMETRIC_CURVE_SET"),s.marks.iter().filter(|m| !m.is_empty()).count());
    if sets != marked { return Err(KernelError::failed(format!("the file has {sets} sets of curves, its parts {marked} marked"))) }
    // the uses
    let occurrences = file.all("NEXT_ASSEMBLY_USAGE_OCCURRENCE");
    if occurrences.len() != s.uses.len() { return Err(KernelError::failed(format!("the file has {} uses of a product, the assembly {}",occurrences.len(),s.uses.len()))) }
    let shown = file.referring("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",1);
    let mut placed = vec![false;s.uses.len()];
    for nauo in occurrences {
        let what = format!("the use #{}",nauo.id);
        let values = nauo.simple().unwrap().1;
        let product = |at: usize| values.get(at).and_then(Value::reference).and_then(|r| defined.iter().position(|&d| d == r))
            .ok_or_else(|| KernelError::failed(format!("{what}: its {} is no product's definition",if at == 3 { "assembly" } else { "product" })));
        let (parent,child) = (product(3)?,product(4)?);
        let shape = one(&defs.shapes,nauo.id,&format!("{what}'s shape"))?;
        let cdsr = one(&shown,shape,&format!("{what}'s representation"))?;
        let relation = file.get(cdsr).simple().and_then(|(_,v)| v.first()).and_then(Value::reference)
            .ok_or_else(|| KernelError::failed(format!("{what}: its representation is not a relationship")))?;
        let relation = file.get(relation);
        let related = relation.part("REPRESENTATION_RELATIONSHIP").filter(|_| relation.is("SHAPE_REPRESENTATION_RELATIONSHIP"))
            .ok_or_else(|| KernelError::failed(format!("{what}: #{} is not a shape representation relationship",relation.id)))?;
        if related.get(2).and_then(Value::reference) != Some(reps[child]) || related.get(3).and_then(Value::reference) != Some(reps[parent]) {
            return Err(KernelError::failed(format!("{what}: its relationship is not of `{}`'s representation to `{}`'s",s.products[child].0,s.products[parent].0)))
        }
        let moved = relation.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION").and_then(|v| v.first()).and_then(Value::reference);
        let (_,moved) = file.of(moved,&["ITEM_DEFINED_TRANSFORMATION"],&what)?;
        let [from,to] = [2,3].map(|k| moved.get(k).and_then(Value::reference));
        let (Some(from),Some(to)) = (from.filter(|r| items[child].contains(r)),to.filter(|r| items[parent].contains(r))) else {
            return Err(KernelError::failed(format!("{what}: its transformation is not between items of `{}`'s and `{}`'s representations",s.products[child].0,
                s.products[parent].0)))
        };
        if !placement(&file,from,&what)?.iter().zip([0.,0.,0.,0.,0.,1.,1.,0.,0.]).all(|(&a,b)| near(a,b)) {
            return Err(KernelError::failed(format!("{what}: its transformation is not from `{}`'s own axes",s.products[child].0)))
        }
        let at = placement(&file,to,&what)?;
        let Some(u) = (0..s.uses.len()).find(|&u| !placed[u] && s.uses[u].parent == parent && s.uses[u].child == child
            && s.uses[u].placement.iter().zip(&at).all(|(&a,&b)| near(a,b))) else {
            return Err(KernelError::failed(format!("{what}: `{}` in `{}` at {at:?} is not a use the assembly has",s.products[child].0,s.products[parent].0)))
        };
        placed[u] = true;
    }
    // the colours: a coloured part's every solid styled once, in its colour, and no other solid
    let styled = styled(&file)?;
    if let Some((item,on)) = styled.iter().find(|(item,_)| !owner.contains_key(item)) {
        return Err(KernelError::failed(format!("the styled item #{} styles #{item}, which is no part's solid",on[0].0)))
    }
    for (&b,&k) in &owner {
        let (name,_,colour) = &s.products[k];
        let what = format!("the part `{name}`'s solid #{b}");
        match (styled.get(&b).map_or(&[][..],|v| &v[..]),colour) {
            ([],None) => {}
            ([],Some(_)) => return Err(KernelError::failed(format!("{what} is styled by nothing, the part is coloured"))),
            ([(si,_)],None) => return Err(KernelError::failed(format!("{what} is styled (#{si}), the part has no colour"))),
            ([(si,c)],Some(e)) => if !c.iter().zip(e).all(|(&a,&b)| near(a,b)) {
                return Err(KernelError::failed(format!("{what} is styled (#{si}) in the colour {c:?}, the part's {e:?}")))
            },
            (many,_) => return Err(KernelError::failed(format!("{what} is styled {} times, not once",many.len()))),
        }
    }
    // each styled item listed once, by a presentation representation in its part's context
    let mut listed: BTreeMap<u32,Option<u32>> = BTreeMap::new();
    let presentations = file.all("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION");
    if presentations.len() != file.count("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION") {
        return Err(KernelError::failed("a presentation representation is a complex entity"))
    }
    for r in presentations {
        let v = r.simple().unwrap().1;
        let what = format!("the presentation representation #{}",r.id);
        for i in v.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("{what}: no items")))? {
            let i = i.reference().ok_or_else(|| KernelError::failed(format!("{what}: an item is not a reference")))?;
            if !file.get(i).simple().is_some_and(|(n,_)| n == "STYLED_ITEM") { return Err(KernelError::failed(format!("{what} lists #{i}, which is not a styled item"))) }
            if listed.insert(i,v.get(2).and_then(Value::reference)).is_some() {
                return Err(KernelError::failed(format!("the styled item #{i} is listed by two presentation representations")))
            }
        }
    }
    for (b,on) in &styled {
        let (si,_) = on[0];
        let context = contexts[owner[b]];
        match listed.get(&si) {
            None => return Err(KernelError::failed(format!("the styled item #{si} is listed by no presentation representation"))),
            Some(&c) if c != context => return Err(KernelError::failed(format!("the styled item #{si} is presented in {}, its part's shapes in {}",
                c.map_or("no context".into(),|c| format!("#{c}")),context.map_or("no context".into(),|c| format!("#{c}"))))),
            _ => {}
        }
    }
    pcurves(&file)?;
    Ok(Verified {entities:file.entities.len(),faces,edges:edges.len(),vertices:vertices.len(),splines})
}

/// A file's products' definitions, read as a product is found represented.
struct Definitions { formations: BTreeMap<u32,Vec<u32>>,definitions: BTreeMap<u32,Vec<u32>>,shapes: BTreeMap<u32,Vec<u32>>,
    represented: BTreeMap<u32,Vec<u32>> }

impl Definitions {
    fn of(file: &File) -> Definitions {
        Definitions {formations:file.referring("PRODUCT_DEFINITION_FORMATION",2),definitions:file.referring("PRODUCT_DEFINITION",2),
            shapes:file.referring("PRODUCT_DEFINITION_SHAPE",2),represented:file.referring("SHAPE_DEFINITION_REPRESENTATION",0)}
    }
    /// The product `p`'s one definition, and the representation of that definition's one shape.
    fn represented(&self,file: &File,p: u32,what: &str) -> Result<(u32,u32),KernelError> {
        let definition = one(&self.definitions,one(&self.formations,p,&format!("{what}'s formation"))?,&format!("{what}'s definition"))?;
        let shape = one(&self.shapes,definition,&format!("{what}'s shape"))?;
        let rep = one(&self.represented,shape,&format!("{what}'s representation"))?;
        let rep = file.get(rep).simple().and_then(|(_,v)| v.get(1)).and_then(Value::reference)
            .ok_or_else(|| KernelError::failed(format!("{what}: its shape's representation is not a reference")))?;
        Ok((definition,rep))
    }
}

/// Every styled item's colour, by the item it styles: the styled item, and the colour its style
/// resolves to through a chain of one each (`crate::step::write_assembly`'s) — a
/// presentation style assignment of one surface style usage, its side style of one fill area, that
/// area's style of one fill colour, an RGB in 0..=1.
fn styled(file: &File) -> Result<BTreeMap<u32,Vec<(u32,[f64;3])>>,KernelError> {
    let items = file.all("STYLED_ITEM");
    if items.len() != file.count("STYLED_ITEM") { return Err(KernelError::failed("a styled item is a complex entity")) }
    fn single(v: Option<&Value>,what: &str,of: &str) -> Result<Option<u32>,KernelError> {
        match v.and_then(Value::list) { Some([r]) => Ok(r.reference()),_ => Err(KernelError::failed(format!("{what}: its {of} are not one"))) }
    }
    let mut out: BTreeMap<u32,Vec<(u32,[f64;3])>> = BTreeMap::new();
    for si in items {
        let what = format!("the styled item #{}",si.id);
        let v = si.simple().unwrap().1;
        let (_,assignment) = file.of(single(v.get(1),&what,"styles")?,&["PRESENTATION_STYLE_ASSIGNMENT"],&what)?;
        let (_,usage) = file.of(single(assignment.first(),&what,"assignment's styles")?,&["SURFACE_STYLE_USAGE"],&what)?;
        if !usage.first().and_then(Value::word).is_some_and(|w| matches!(w,"BOTH" | "POSITIVE" | "NEGATIVE")) {
            return Err(KernelError::failed(format!("{what}: a surface style usage without a side")))
        }
        let (_,side) = file.of(usage.get(1).and_then(Value::reference),&["SURFACE_SIDE_STYLE"],&what)?;
        let (_,fill) = file.of(single(side.get(1),&what,"side's styles")?,&["SURFACE_STYLE_FILL_AREA"],&what)?;
        let (_,area) = file.of(fill.first().and_then(Value::reference),&["FILL_AREA_STYLE"],&what)?;
        let (_,colour) = file.of(single(area.get(1),&what,"fill area's styles")?,&["FILL_AREA_STYLE_COLOUR"],&what)?;
        let (_,rgb) = file.of(colour.get(1).and_then(Value::reference),&["COLOUR_RGB"],&what)?;
        let c: Vec<f64> = rgb.get(1..).unwrap_or(&[]).iter().filter_map(Value::number).collect();
        let c: [f64;3] = c.try_into().ok().filter(|c: &[f64;3]| rgb.len() == 4 && c.iter().all(|x| (0. ..=1.).contains(x)))
            .ok_or_else(|| KernelError::failed(format!("{what}: its colour is not three numbers in 0..=1")))?;
        let item = v.get(2).and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("{what}: its item is not a reference")))?;
        out.entry(item).or_default().push((si.id,c));
    }
    Ok(out)
}

/// The colours of an assembly's STEP file's parts (`crate::step::write_assembly`): each
/// product represented by an advanced B-rep whose solids are styled, its name and their colour, in
/// the file's order (the last product first). A part whose solids are styled by nothing is left
/// out; one whose solids are styled apart, or one twice, is refused.
pub fn colours(text: &str) -> Result<Vec<(String,[f64;3])>,KernelError> {
    let file = read(text,&|_| {})?;
    let (styled,defs) = (styled(&file)?,Definitions::of(&file));
    let mut out = Vec::new();
    for p in file.all("PRODUCT") {
        let name = p.simple().and_then(|(_,v)| v.get(1)).and_then(Value::text).ok_or_else(|| KernelError::failed(format!("the product #{} has no name",p.id)))?
            .replace("''","'");
        let what = format!("the product `{name}`");
        let (_,rep) = defs.represented(&file,p.id,&what)?;
        let Some(("ADVANCED_BREP_SHAPE_REPRESENTATION",values)) = file.get(rep).simple() else { continue };
        let mut colour: Option<[f64;3]> = None;
        for r in values.get(1).and_then(Value::list).unwrap_or(&[]).iter().filter_map(Value::reference) {
            if !SOLIDS.iter().any(|n| file.get(r).is(n)) { continue }
            match styled.get(&r).map_or(&[][..],|v| &v[..]) {
                [] => {}
                [(_,c)] if colour.is_none_or(|k| k == *c) => colour = Some(*c),
                [_] => return Err(KernelError::failed(format!("{what}: its solids are styled in different colours"))),
                many => return Err(KernelError::failed(format!("{what}: its solid #{r} is styled {} times, not once",many.len()))),
            }
        }
        if let Some(c) = colour { out.push((name,c)); }
    }
    Ok(out)
}

/// The axis placement `r`'s numbers: its origin, z and x.
fn placement(file: &File,r: u32,what: &str) -> Result<[f64;9],KernelError> {
    let (_,a) = file.of(Some(r),&["AXIS2_PLACEMENT_3D"],what)?;
    let mut out = [0.;9];
    for (k,(at,kind)) in [(1,"CARTESIAN_POINT"),(2,"DIRECTION"),(3,"DIRECTION")].into_iter().enumerate() {
        let (_,v) = file.of(a.get(at).and_then(Value::reference),&[kind],what)?;
        let xyz = v.get(1).and_then(Value::list).filter(|l| l.len() == 3).ok_or_else(|| KernelError::failed(format!("{what}: a {kind} without three numbers")))?;
        for (j,x) in xyz.iter().enumerate() { out[3*k+j] = x.number().ok_or_else(|| KernelError::failed(format!("{what}: a {kind}'s number expected")))?; }
    }
    Ok(out)
}

/// The three numbers of the `kind` (a `CARTESIAN_POINT` or a `DIRECTION`) `r` refers to.
fn triple<'a>(get: &dyn Fn(u32) -> &'a Entity<'a>,r: Option<u32>,kind: &str) -> Result<[f64;3],KernelError> {
    let r = r.ok_or_else(|| KernelError::failed(format!("a {kind} reference expected")))?;
    match get(r).simple() {
        Some((name,v)) if name == kind => {
            let x = v.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("#{r}: no coordinates")))?;
            let x = x.iter().map(|x| x.number().ok_or_else(|| KernelError::failed(format!("{kind}: a number expected"))))
                .collect::<Result<Vec<f64>,KernelError>>()?;
            x.try_into().map_err(|_| KernelError::failed(format!("#{r}: not three coordinates")).of(About::Entity(r)))
        }
        _ => Err(KernelError::failed(format!("#{r} is not a {kind}"))),
    }
}

/// The numbers of the axis placement `at` of the entity `owner`: its origin, axis and reference
/// direction.
fn placed<'a>(get: &dyn Fn(u32) -> &'a Entity<'a>,owner: u32,at: Option<&Value>) -> Result<Vec<f64>,KernelError> {
    let at = at.and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("#{owner}: no placement")))?;
    let Some(("AXIS2_PLACEMENT_3D",p)) = get(at).simple() else {
        return Err(KernelError::failed(format!("#{owner}'s placement #{at} is not an AXIS2_PLACEMENT_3D")))
    };
    let mut out = Vec::with_capacity(9);
    for (k,kind) in [(1,"CARTESIAN_POINT"),(2,"DIRECTION"),(3,"DIRECTION")] {
        out.extend(triple(get,p.get(k).and_then(Value::reference),kind)?);
    }
    Ok(out)
}

/// The numbers of the curve `r` a swept surface sweeps, as `curve_numbers` lays a solid's out: a
/// line, a circle, an ellipse or a B-spline (simple, or the complex entity with its weights).
fn swept_curve<'a>(get: &dyn Fn(u32) -> &'a Entity<'a>,r: Option<u32>) -> Result<Vec<f64>,KernelError> {
    let r = r.ok_or_else(|| KernelError::failed("a swept surface's curve: a reference expected"))?;
    let number = |v: Option<&Value>,what: &str| v.and_then(Value::number).ok_or_else(|| KernelError::failed(format!("#{r}: {what} expected")));
    let numbers = |v: Option<&Value>,what: &str| -> Result<Vec<f64>,KernelError> {
        v.and_then(Value::list).ok_or_else(|| KernelError::failed(format!("#{r}: {what} expected")))?.iter().map(|x| x.number().ok_or_else(|| KernelError::failed(format!("#{r}: {what}: a number expected")))).collect()
    };
    // a B-spline's degree, poles, multiplicities and knots, and weights
    let spline = |curve: &[Value],knots: &[Value],weights: Option<&[Value]>| -> Result<Vec<f64>,KernelError> {
        let degree = curve.first().and_then(Value::int).ok_or_else(|| KernelError::failed(format!("#{r}: a degree expected")))?;
        let poles = curve.get(1).and_then(Value::list).ok_or_else(|| KernelError::failed(format!("#{r}: no poles")))?;
        let (mults,values) = (numbers(knots.first(),"multiplicities")?,numbers(knots.get(1),"knots")?);
        let mut out = vec![3.,degree as f64,poles.len() as f64,values.len() as f64,if weights.is_some() { 1. } else { 0. }];
        for p in poles { out.extend(triple(get,p.reference(),"CARTESIAN_POINT")?); }
        out.extend(mults);
        out.extend(values);
        if let Some(w) = weights { out.extend(numbers(w.first(),"weights")?); }
        Ok(out)
    };
    let e = get(r);
    match e.simple() {
        Some(("LINE",v)) => {
            let at = v.get(2).and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("#{r}: no vector")))?;
            let Some(("VECTOR",w)) = get(at).simple() else { return Err(KernelError::failed(format!("#{r}'s #{at} is not a VECTOR"))) };
            let mut out = vec![0.];
            out.extend(triple(get,v.get(1).and_then(Value::reference),"CARTESIAN_POINT")?);
            out.extend(triple(get,w.get(1).and_then(Value::reference),"DIRECTION")?);
            out.push(number(w.get(2),"a vector's length")?);
            Ok(out)
        }
        Some(("CIRCLE",v)) => Ok([1.].into_iter().chain(placed(get,r,v.get(1))?).chain([number(v.get(2),"a radius")?]).collect()),
        Some(("ELLIPSE",v)) => Ok([2.].into_iter().chain(placed(get,r,v.get(1))?).chain([number(v.get(2),"a semi-axis")?,number(v.get(3),"a semi-axis")?]).collect()),
        Some(("B_SPLINE_CURVE_WITH_KNOTS",v)) if v.len() == 9 => spline(&v[1..6],&v[6..8],None),
        None => match (e.part("B_SPLINE_CURVE"),e.part("B_SPLINE_CURVE_WITH_KNOTS")) {
            (Some(c),Some(k)) if c.len() == 5 && k.len() == 3 => spline(c,&k[..2],e.part("RATIONAL_B_SPLINE_CURVE")),
            _ => Err(KernelError::failed(format!("#{r} is a complex entity that is not a B-spline curve"))),
        },
        _ => Err(KernelError::failed(format!("#{r}, a swept surface's curve, is {}, not a line, a conic or a B-spline",e.kinds()))),
    }
}

/// Whether the surface `r` is the solid's face's `expected`: an error where it is not, and
/// `Ok(true)` for a B-spline.
fn surface_matches<'a>(get: &dyn Fn(u32) -> &'a Entity<'a>,r: u32,expected: &Face) -> Result<bool,KernelError> {
    let e = get(r);
    let reals = |values: &[Value],what: &str| -> Result<Vec<f64>,KernelError> {
        values.iter().map(|v| v.number().ok_or_else(|| KernelError::failed(format!("{what}: a number expected")))).collect()
    };
    let compare = |what: &str,written: &[f64],solid: &[f64]| -> Result<(),KernelError> {
        if written.len() != solid.len() { return Err(KernelError::failed(format!("{what}: {} numbers written, the solid has {}",written.len(),solid.len()))) }
        match written.iter().zip(solid).position(|(a,b)| !near(*a,*b)) {
            Some(k) => Err(KernelError::failed(format!("{what}: {} written as its number {k}, the solid's {}{}",written[k],solid[k],
                if crate::util::context::says(crate::util::context::Say::Step) { format!(" (written {written:?}, the solid's {solid:?})") } else { String::new() }))),
            None => Ok(()),
        }
    };
    let elementary = |name: &str,kind: u8,scalars: usize| -> Result<bool,KernelError> {
        let Some((n,v)) = e.simple().filter(|(n,_)| *n == name) else { unreachable!() };
        if expected.kind != kind { return Err(KernelError::failed(format!("#{r} is a {n}, the solid's surface kind {}",expected.kind))) }
        // (its placement `v[1]`: its origin, axis and reference direction)
        let mut written = placed(get,r,v.get(1))?;
        if v.len() != 2+scalars { return Err(KernelError::failed(format!("#{r}: {} parameters",v.len()))) }
        written.extend(reals(&v[2..],n)?);
        compare(n,&written,&expected.numbers)?;
        Ok(false)
    };
    match e.simple().map(|(n,_)| n) {
        Some("PLANE") => return elementary("PLANE",PLANE,0),
        Some("CYLINDRICAL_SURFACE") => return elementary("CYLINDRICAL_SURFACE",CYLINDER,1),
        Some("CONICAL_SURFACE") => return elementary("CONICAL_SURFACE",CONE,2),
        Some("SPHERICAL_SURFACE") => return elementary("SPHERICAL_SURFACE",SPHERE,1),
        Some("TOROIDAL_SURFACE") => return elementary("TOROIDAL_SURFACE",TORUS,2),
        // a spindle torus's part, its major radius under its minor: its apple (`select_outer`) the
        // torus of that major radius, its lemon the solid's of the major radius negated
        Some("DEGENERATE_TOROIDAL_SURFACE") => {
            let Some((_,v)) = e.simple() else { unreachable!() };
            if expected.kind != TORUS { return Err(KernelError::failed(format!("#{r} is a DEGENERATE_TOROIDAL_SURFACE, the solid's surface kind {}",expected.kind))) }
            let outer = v.get(4).and_then(Value::logical).ok_or_else(|| KernelError::failed(format!("#{r}: no choice of its outer part")))?;
            let [big,minor] = [2,3].map(|k| v.get(k).and_then(Value::number));
            let (Some(big),Some(minor)) = (big,minor) else { return Err(KernelError::failed(format!("#{r}: its radii expected"))) };
            if !(big < minor) { return Err(KernelError::failed(format!("#{r}: a degenerate torus whose major radius {big} is not under its minor {minor}"))) }
            let mut written = placed(get,r,v.get(1))?;
            written.extend([if outer { big } else { -big },minor]);
            compare("DEGENERATE_TOROIDAL_SURFACE",&written,&expected.numbers)?;
            return Ok(false)
        }
        _ => {}
    }
    // a B-spline: simple, or complex with its rational weights
    let (surface,knots,weights) = match e.simple() {
        Some(("B_SPLINE_SURFACE_WITH_KNOTS",v)) if v.len() == 13 => (&v[1..8],&v[8..12],None),
        Some((name,v)) => {
            let kind = match name { "SURFACE_OF_REVOLUTION" => REVOLUTION,"SURFACE_OF_LINEAR_EXTRUSION" => EXTRUSION,"OFFSET_SURFACE" => OFFSET,"BEZIER_SURFACE" => 5,_ => 10 };
            if kind != expected.kind { return Err(KernelError::failed(format!("#{r} is a {name}, the solid's surface kind {}",expected.kind))) }
            // a swept surface: its axis (a revolution's point and direction) or its vector (an
            // extrusion's direction and length), and its curve, against the solid's (`Solid::of`);
            // a summary that gives none (OCCT's) is held to the kind alone
            if (kind == REVOLUTION || kind == EXTRUSION) && !expected.numbers.is_empty() {
                let (axis,parts) = if kind == REVOLUTION { ("AXIS1_PLACEMENT",["CARTESIAN_POINT","DIRECTION"]) } else { ("VECTOR",["DIRECTION",""]) };
                let at = v.get(2).and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("#{r}: no {axis}")))?;
                let Some((_,a)) = get(at).simple().filter(|(n,_)| *n == axis) else { return Err(KernelError::failed(format!("#{r}'s #{at} is not an {axis}"))) };
                let mut written: Vec<f64> = triple(get,a.get(1).and_then(Value::reference),parts[0])?.to_vec();
                if kind == REVOLUTION { written.extend(triple(get,a.get(2).and_then(Value::reference),parts[1])?); }
                else { written.push(a.get(2).and_then(Value::number).ok_or_else(|| KernelError::failed(format!("#{at}: a vector's length expected")))?); }
                let head = written.len();
                compare(name,&written,expected.numbers.get(..head).unwrap_or(&expected.numbers))?;
                let curve = swept_curve(get,v.get(1).and_then(Value::reference))?;
                let solid = &expected.numbers[head..];
                // (a curve the writer fits: a B-spline, its numbers the fit's)
                if solid.first() == Some(&4.) {
                    if curve.first() != Some(&3.) { return Err(KernelError::failed(format!("#{r}: its curve is not a B-spline, the solid's a curve the writer fits"))) }
                } else { compare(&format!("{name}'s curve"),&curve,solid)?; }
            }
            // an offset: its distance, and its basis the solid's net
            if kind == OFFSET && !expected.numbers.is_empty() {
                compare(name,&[v.get(2).and_then(Value::number).ok_or_else(|| KernelError::failed(format!("#{r}: an offset's distance expected")))?],&expected.numbers[..1])?;
                let basis = v.get(1).and_then(Value::reference).ok_or_else(|| KernelError::failed(format!("#{r}: no basis")))?;
                let net = Face {kind:BSPLINE,reversed:false,indirect:false,numbers:expected.numbers[1..].to_vec()};
                surface_matches(get,basis,&net).map_err(|e| e.saying(|e| format!("#{r}'s basis: {e}")))?;
            }
            return Ok(false);
        }
        None => match (e.part("B_SPLINE_SURFACE"),e.part("B_SPLINE_SURFACE_WITH_KNOTS")) {
            (Some(s),Some(k)) if s.len() == 7 && k.len() == 5 => (s,&k[..4],e.part("RATIONAL_B_SPLINE_SURFACE")),
            _ => return Err(KernelError::failed(format!("#{r} is a complex entity that is not a B-spline surface"))),
        },
    };
    if expected.kind != BSPLINE { return Err(KernelError::failed(format!("#{r} is a B-spline surface, the solid's surface kind {}",expected.kind))) }
    let int = |v: &Value,what: &str| v.int().ok_or_else(|| KernelError::failed(format!("#{r}: {what} is not an integer")));
    let (ud,vd) = (int(&surface[0],"a degree")?,int(&surface[1],"a degree")?);
    let rows = surface[2].list().ok_or_else(|| KernelError::failed(format!("#{r}: no control points")))?;
    let columns = rows.first().and_then(Value::list).map_or(0,|c| c.len());
    let lists = |v: &Value| -> Result<Vec<f64>,KernelError> { reals(v.list().ok_or_else(|| KernelError::failed(format!("#{r}: a list expected")))?,"a knot vector") };
    let (umults,vmults,uknots,vknots) = (lists(&knots[0])?,lists(&knots[1])?,lists(&knots[2])?,lists(&knots[3])?);
    let rational = weights.is_some();
    let mut written = vec![ud as f64,vd as f64,rows.len() as f64,columns as f64,uknots.len() as f64,vknots.len() as f64,if rational { 1. } else { 0. }];
    written.extend(&uknots); written.extend(&umults); written.extend(&vknots); written.extend(&vmults);
    let head = written.len();
    compare("the B-spline's degrees and knots",&written,expected.numbers.get(..head).unwrap_or(&expected.numbers))?;
    let mut poles = Vec::with_capacity(3*rows.len()*columns);
    for row in rows {
        let row = row.list().filter(|c| c.len() == columns).ok_or_else(|| KernelError::failed(format!("#{r}: the control points are not a grid")))?;
        for p in row { poles.extend(triple(get,p.reference(),"CARTESIAN_POINT")?); }
    }
    if let Some(w) = weights {
        let w = w.first().and_then(Value::list).ok_or_else(|| KernelError::failed(format!("#{r}: no weights")))?;
        for row in w { poles.extend(reals(row.list().ok_or_else(|| KernelError::failed(format!("#{r}: weights not a grid")))?,"a weight")?); }
    }
    compare("the B-spline's poles and weights",&poles,&expected.numbers[head..])?;
    Ok(true)
}

