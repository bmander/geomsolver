//! The Rust B-rep kernel held to OCCT (docs/rust-kernel-plan.md: OCCT as the test-only oracle):
//! every node of every corpus object's CAD recipe that the kernel builds, built by both, the
//! volumes equal, faces equal by kind and the boundary valid; every object against the core's
//! faceted kernel; every body written as STEP and parsed back against itself (read back by OCCT as
//! a valid solid with its faces, in the slow tier), and meshed closed within its bar. A node the kernel refuses by name (an intersection it
//! does not trace yet) is counted, never passed over silently.
#[path="../src/cad/native.rs"]
#[allow(dead_code)]
mod native;
#[path="../src/cad/progress.rs"]
#[allow(dead_code)]
mod progress;
#[path="../../cad-kernel/tests/common/step.rs"]
#[allow(dead_code)]
mod step_text;
use gcs_core::brep::{geom::Surface,props::volume,recipe};
use gcs_core::brep::recipe::Node;
use gcs_core::space::{cross,norm,sub as minus3};
use std::collections::BTreeMap;

/// An edge tolerance OCCT's result declares past its operands' (1e-7 mm): it approximated a meeting
/// it could not resolve to them. And how little ours may move with its tolerance there.
const DECLARED: f64 = 1e-6;
const CONVERGED: f64 = 1e-9;
/// How far OCCT's solid read back from its dump may stand from OCCT's measure of it.
const HANDED: f64 = 1e-6;

/// A whole revolution's volume by Pappus, where its profile is one loop of lines and arcs in a
/// plane through its axis: `2π ∬ s dA`, `s` the distance from the axis, by Green's theorem `∮ s²/2
/// dt` (`t` along the axis), each line's and arc's integral by Gauss–Legendre (a polynomial along a
/// line, a trigonometric one along an arc).
fn pappus(n: &Node) -> Option<f64> {
    use gcs_core::brep::recipe::Stroke;
    use gcs_core::space::{add,dot,normalised,scale};
    type V = [f64;3];
    let Node::Revolve {profile,origin,axis,angle} = n else { return None };
    if (angle.abs()-2.*std::f64::consts::PI).abs() > 1e-12 { return None }
    let loops = &profile.loops;
    if loops.len() != 1 { return None }
    let (o,a) = (*origin,normalised(*axis)?);
    // each piece as a point and its derivative over [0, 1], in the loop's order
    let mut pieces: Vec<Box<dyn Fn(f64) -> (V,V)>> = Vec::new();
    let mut last: Option<V> = None;
    let entries = &loops[0];
    for (k,e) in entries.iter().enumerate() {
        match e.shape {
            Stroke::Line {start:p,end:q} => {
                let d = minus3(q,p);
                pieces.push(Box::new(move |u| (add(p,scale(d,u)),d)));
                last = Some(q);
            }
            Stroke::Circle {center:c,normal:nn,x_dir:x,radius:r,angles} => {
                let y = cross(nn,x);
                let [a0,a1] = angles?;
                let at = move |th: f64| add(c,add(scale(x,r*th.cos()),scale(y,r*th.sin())));
                // walked from the end that meets its neighbour
                let next = entries.get(k+1).or(entries.first())
                    .and_then(|f| match f.shape { Stroke::Line {start,..} => Some(start),_ => None });
                let far = |p: V,q: V| { let d = minus3(q,p); dot(d,d) };
                let from_a0 = match (last,next) {
                    (Some(p),_) => far(at(a0),p) <= far(at(a1),p),
                    (None,Some(q)) => far(at(a1),q) <= far(at(a0),q),
                    _ => true,
                };
                let (s0,s1) = if from_a0 { (a0,a1) } else { (a1,a0) };
                pieces.push(Box::new(move |u| {
                    let th = s0+(s1-s0)*u;
                    (at(th),scale(add(scale(x,-r*th.sin()),scale(y,r*th.cos())),s1-s0))
                }));
                last = Some(at(s1));
            }
            _ => return None,
        }
    }
    // the side the profile stands on, across the axis in its plane
    let across = |p: V| { let d = minus3(p,o); minus3(d,scale(a,dot(d,a))) };
    let side = pieces.iter().map(|f| across(f(0.5).0)).max_by(|p,q| dot(*p,*p).total_cmp(&dot(*q,*q)))?;
    let e = normalised(side)?;
    // each piece by Gauss–Legendre's eight points on each of eight panels: a polynomial along a
    // line, a trigonometric one along an arc, exact to rounding at this order
    let panels = 8;
    let mut moment = 0.;
    for f in &pieces {
        for j in 0..panels {
            for &(xi,wi) in &gcs_core::integral::GAUSS8 {
                let (p,dp) = f((j as f64+0.5*(xi+1.))/panels as f64);
                let s = dot(minus3(p,o),e);
                moment += 0.5*wi/panels as f64*(-0.5*s*s*dot(dp,a));
            }
        }
    }
    Some(2.*std::f64::consts::PI*moment.abs())
}

/// A body node's volume built operand by operand by the Boolean at a tolerance `k` of its size: its
/// stock, plus what is `on` it, less what `cut`s it, within what `bound`s it (none late).
fn rebuilt(n: &Node,ours: &BTreeMap<i64,gcs_core::brep::topo::Brep>,k: f64) -> Result<f64,String> {
    use gcs_core::brep::boolean::{boolean,Op};
    let Node::Body(body) = n else { return Err("no body".into()) };
    if !body.on_late.is_empty() || !body.cut_late.is_empty() { return Err("late operands".into()) }
    let of = |i: i64| ours.get(&i).ok_or_else(|| format!("no operand {i}"));
    let mut b = of(body.stock)?.clone();
    for (ids,op) in [(&body.on,Op::Union),(&body.cut,Op::Cut),(&body.bound,Op::Common)] {
        for &i in ids {
            let other = of(i)?;
            b = boolean(&b,other,op,k*b.size().max(other.size()))?;
        }
    }
    Ok(volume(&b))
}

/// Whether solid `root` is a mirrored instance's, or reaches one among its operands (#578).
fn mirrored_within(sk: &gcs_core::model::Sketch,root: usize) -> bool {
    let (mut pending,mut seen) = (vec![root],std::collections::BTreeSet::new());
    while let Some(i) = pending.pop() {
        if !seen.insert(i) { continue }
        if sk.solids[i].binding.as_ref().is_some_and(|b| b.mirror.is_some()) { return true }
        pending.extend(sk.solids[i].operands().into_iter().map(|o| o as usize));
    }
    false
}

/// **Node `id` and what it is built of, alone**, in the recipe's order: OCCT stops at the first node
/// it does not build, so handed every node written before this one it refused a plain prism that only
/// comes after a face family (#63).
fn alone(nodes: &[recipe::Named],id: i64) -> recipe::Recipe {
    let mut wanted = std::collections::BTreeSet::from([id]);
    for (i,n) in nodes.iter().enumerate().rev() {
        if !wanted.contains(&n.id) { continue }
        // (one whose reading is not listed: every node before it)
        wanted.extend(recipe::plan::reads(&n.node).unwrap_or_else(|| nodes[..i].iter().map(|m| m.id).collect()));
    }
    recipe::Recipe {root:id,nodes:nodes.iter().filter(|n| wanted.contains(&n.id)).cloned().collect()}
}

#[test]
fn every_node_the_kernel_builds_is_occts() {
    let session = native::Session::new().unwrap();
    let (mut compared,mut by_occt,mut skipped) = (0,0,BTreeMap::<String,usize>::new());
    let mut mirrored = 0;
    let mut unbuilt = BTreeMap::<&'static str,usize>::new();
    let mut worst: f64 = 0.;
    let mut failures: Vec<String> = Vec::new();
    let mut refused: Vec<String> = Vec::new();
    let mut bodies = 0;
    for (name,e) in fixtures::examples() {
        // `BREP_ORACLE_ONLY=name` runs one example
        if std::env::var("BREP_ORACLE_ONLY").is_ok_and(|only| !name.contains(&only)) { continue }
        let Some(e) = e else { continue };
        if !e.ok() { continue }
        let mut sk = e.sketch.clone();
        gcs_core::solve::solve(&mut sk,gcs_core::solve::SolveOpts::default());
        for root in gcs_core::overview::objects(&sk) {
            // a mirrored instance's solid is published as its body's reflection, never by its recipe,
            // which writes the body where it stands unmirrored (`tests/mirror_oracle.rs` holds those)
            if mirrored_within(&sk,root) { mirrored += 1; continue }
            let Ok(r) = gcs_core::solid::cad::recipe(&sk,root) else { continue };
            let root_id = r.root;
            let nodes = &r.nodes;
            let names: BTreeMap<i64,String> = nodes.iter().map(|m| (m.id,m.called())).collect();
            let mut ours = BTreeMap::new();
            for named in nodes {
                let (id,n) = (named.id,&named.node);
                let label = format!("{name}: `{}` ({})",named.name,n.kind());
                let b = match recipe::node_named(n,&ours,&names,0.) {
                    Ok(b) => b,
                    // a refusal by name is the kernel saying what it does not build yet
                    Err(err) if err.msg.contains("not built yet") => { refused.push(format!("{label}: {err}")); continue }
                    // (nor a user of one so refused)
                    Err(err) if err.msg.contains("not built before") => {
                        eprintln!("skipped {label}: {err}");
                        *skipped.entry("an operand refused".into()).or_default() += 1; continue
                    }
                    Err(err) if matches!(n,Node::Body(_)) => { failures.push(format!("{label}: {err}")); continue }
                    Err(err) => { eprintln!("skipped {label}: {err}"); *skipped.entry(err.to_string()).or_default() += 1; continue }
                };
                let tol = 1e-9*b.size().max(1.);
                if let Err(err) = b.check(tol*10.) { failures.push(format!("{label}: {err}")); continue }
                let sub = alone(nodes,id);
                let (v,faces) = (volume(&b),b.faces().len());
                // OCCT builds no face family (#243 L10): for one (and what is built of it) the faceted
                // kernel is the reference
                let theirs = match session.built(&sub) {
                    Ok(t) => Some(t),
                    Err(err) if err.contains("face family") => { eprintln!("{label}: {v:.9} mm³ (OCCT builds no face families)"); None }
                    // nor a lowered round (`tests/fillet_oracle.rs` holds those to OCCT's fillet)
                    Err(err) if err.contains("lowered round") => { eprintln!("{label}: {v:.9} mm³ (OCCT builds no lowered rounds)"); None }
                    // nor a ball's tube (`tests/canal.rs` holds those to Pappus)
                    Err(err) if err.contains("ball's tube") => { eprintln!("{label}: {v:.9} mm³ (OCCT builds no balls' tubes)"); None }
                    // nor what its bridge refuses by name (a region, a carried face, a body grown, one a
                    // file gives, a drafted prism): held to the faceted kernel, and counted
                    Err(err) if err.contains("native CAD export does not build") || err.contains("unsupported CAD primitive") => {
                        *unbuilt.entry(n.kind()).or_default() += 1; None
                    }
                    Err(err) => { failures.push(format!("{label}: OCCT: {err}")); None }
                };
                if let Some(theirs) = theirs {
                by_occt += 1;
                let w = session.volume(theirs).unwrap();
                let their_faces = session.faces(theirs).unwrap().len();
                let rel = (v-w).abs()/w.abs();
                eprintln!("{label}: {v:.9} mm³ against {w:.9}, {rel:e}; {faces} faces against {their_faces}");
                worst = worst.max(rel);
                // a `through` prism's extent is its sources' box, which OCCT widens by its tolerances and,
                // about a spline face, takes from its poles, where this kernel samples the face: the
                // prism's depth is then a little different and nothing cut by it is
                let swept = |b: &gcs_core::brep::topo::Brep| b.faces().iter().any(|f| matches!(f.surface,Surface::Extrusion(..) | Surface::Revolution(..)));
                let through_splines = matches!(n,Node::Through {uses,..}
                    if uses.iter().flat_map(|u| &u.sources).any(|s| ours.get(s).is_some_and(swept)));
                // OCCT integrates a face swept from a spline (its adaptive rule asked for 1e-9) to a few
                // parts in a million, where this kernel's Gauss rule is exact on each knot span: on
                // `solid_tooth` fitted within 1e-7 mm this kernel meets the involute's closed form to
                // 1e-9 and OCCT is 4e-8 off; fitted within 1e-4 mm, OCCT is 2e-6 off (`tests/brep.rs`
                // and `brep_census.rs` hold this kernel to the closed forms)
                let bar = if through_splines { 1e-3 } else if swept(&b) { 1e-5 } else { 1e-7 };
                // handed over (`Session::brep_json`), OCCT's solid is the solid it is there: each edge on
                // its pcurves, and the volume its own (`handed`, our measure of it)
                let mut handed = None;
                if matches!(n,Node::Body(_)) {
                    match session.brep_json(theirs).and_then(|j| gcs_core::brep::json::read(&j).map_err(|e| e.to_string())) {
                        Err(err) => failures.push(format!("{label}: OCCT's dump not read: {err}")),
                        Ok(t) => {
                            let (u,gap) = (volume(&t),t.edges().iter().map(|e| e.tol()).fold(0.,f64::max));
                            let edge_tol = session.tolerances(theirs).unwrap()[1];
                            handed = Some(u);
                            if ((u-w)/w).abs() >= HANDED || gap > 10.*edge_tol.max(1e-6) {
                                failures.push(format!("{label}: OCCT's dump read as {u}, an edge {gap:.1e} mm off its face, against its {w}"));
                            }
                        }
                    }
                }
                if rel >= bar {
                    // a Boolean whose meeting OCCT approximates where it is ill-conditioned (two
                    // surfaces touching at a point, a traced meeting through it) and says so: its edges'
                    // tolerance grown far past its operands'. Its boundary is then only within that
                    // tolerance of the true one, so its volume within it times the boundary's area;
                    // and ours is held to itself, rebuilt at tolerances ten times either way, within
                    // `CONVERGED`
                    // or OCCT's faces do not close: its pcurves leave gaps at its corners, and its
                    // volume moves with the point it is taken about by as much as it is off ours. Its
                    // solid measured with those corners closed is then held to the same bar (the
                    // spiral bevel's whole gear: 1.8e-7 off, the closed measure 1.6e-8)
                    let spread = session.volume_spread(theirs).unwrap();
                    let closes = handed.filter(|u| spread >= (v-w).abs() && ((u-v)/v).abs() < bar);
                    // a whole revolution of lines and arcs: its volume is Pappus's, which decides
                    if let Some(closed) = pappus(n) {
                        let off = ((v-closed)/closed).abs();
                        if off >= CONVERGED { failures.push(format!("{label}: volume {v} against Pappus's {closed} ({off:.1e})")); continue }
                        eprintln!("{label}: OCCT {rel:.1e} off; ours Pappus's {closed:.9} mm³ within {off:.1e}");
                    } else if let Some(u) = closes {
                        eprintln!("{label}: OCCT's volume moves by {spread:.1e} mm³ with the point it is taken about; its solid closed is {u:.9} ({:.1e} of ours)",((u-v)/v).abs());
                    } else {
                    let [_,edge_tol,_] = session.tolerances(theirs).unwrap();
                    let area = gcs_core::brep::mesh::mesh(&b,1e-3*b.size(),0.2).map(|m| m.tris.iter().map(|t| {
                        let [p,q,r] = t.map(|i| m.pts[i as usize]);
                        0.5*norm(cross(minus3(q,p),minus3(r,p)))
                    }).sum::<f64>()).unwrap_or(f64::INFINITY);
                    let held = matches!(n,Node::Body(_)) && edge_tol > DECLARED
                        && (v-w).abs() <= edge_tol*area
                        && [1e-8,1e-10].iter().all(|&k| rebuilt(n,&ours,k).is_ok_and(|u| ((u-v)/v).abs() < CONVERGED));
                    if !held { failures.push(format!("{label}: volume {v} against OCCT's {w}")); continue }
                    eprintln!("{label}: OCCT declares its edges good to {edge_tol:.1e} mm (its bound on the volume {:.1e} mm³, off by \
                        {:.1e}); ours converged within {CONVERGED:e} at tolerances ten times either way",edge_tol*area,(v-w).abs());
                    }
                }
                // faces by the kind of their surface (OCCT's `GeomAbs_SurfaceType` order): OCCT may split
                // a plane along a line where another face only touches it, which this kernel does not
                let kinds = |ks: &mut Vec<i32>| { ks.sort(); ks.clone() };
                let our_kinds = kinds(&mut b.faces().iter().map(|f| match f.surface {
                    Surface::Plane(_) => 0,Surface::Cylinder(..) => 1,Surface::Cone(..) => 2,Surface::Sphere(..) => 3,Surface::Torus(..) => 4,
                    Surface::Revolution(..) => 7,Surface::Extrusion(..) => 8,Surface::Defined(..) | Surface::BSpline(..)
                        | Surface::Affine(..) | Surface::Tube(..) => 6,
                    Surface::Offset(..) => 9,
                }).collect());
                let their_kinds = kinds(&mut session.faces(theirs).unwrap().into_iter().map(|g| session.face_kind(g).unwrap()).collect());
                if our_kinds != their_kinds {
                    let extra_planes = their_kinds.iter().filter(|&&k| k != 0).eq(our_kinds.iter().filter(|&&k| k != 0))
                        && their_kinds.iter().filter(|&&k| k == 0).count() > our_kinds.iter().filter(|&&k| k == 0).count();
                    // or OCCT builds a general surface (a B-spline, a surface of revolution or of extrusion) for an
                    // analytic one of ours, one for one, lying on our surfaces within the face
                    // tolerance OCCT declares (the drill's wheel's nose, a torus OCCT does not read as one)
                    let minus = |a: &[i32],b: &[i32]| { let mut rest = b.to_vec(); a.iter().filter(|k| {
                        match rest.iter().position(|j| j == *k) { Some(i) => { rest.remove(i); false } None => true }
                    }).copied().collect::<Vec<i32>>() };
                    let (extra,missing) = (minus(&their_kinds,&our_kinds),minus(&our_kinds,&their_kinds));
                    let general = |k: &i32| (6..=8).contains(k);
                    // or OCCT splits a cylinder so, every one of its cylinders on one of ours
                    let split = missing.is_empty() && extra.iter().all(|&k| k <= 1) && {
                        let off = session.off_surfaces(theirs,&b,&|k| k == 1).unwrap();
                        eprintln!("  (OCCT splits a cylinder: {extra:?} beyond ours, its cylinders on our surfaces within {off:.1e} mm)");
                        off <= session.tolerances(theirs).unwrap()[0].max(1e-9)
                    };
                    let stood_in = !extra.is_empty() && extra.len() == missing.len() && extra.iter().all(general)
                        && !missing.iter().any(general) && {
                        let face_tol = session.tolerances(theirs).unwrap()[0].max(1e-9);
                        let off = session.off_surfaces(theirs,&b,&|k| general(&k)).unwrap();
                        eprintln!("  (OCCT builds {extra:?} for our {missing:?}, on our surfaces within {off:.1e} mm, its faces' tolerance {face_tol:.1e})");
                        off <= face_tol
                    };
                    if extra_planes { eprintln!("  (OCCT splits a plane along a line it only touches: {their_kinds:?} against our {our_kinds:?})"); }
                    if !extra_planes && !stood_in && !split {
                        failures.push(format!("{label}: faces by kind {our_kinds:?} against OCCT's {their_kinds:?}"));
                        continue
                    }
                }
                }
                let whole = matches!(n,Node::Body(_)) || id == root_id;
                if whole && !b.pinches().is_empty() {
                    // a solid touching itself at a point has no manifold file (OCCT's export of one refuses too)
                    refused.push(format!("{label}: pinches at {:?}",b.pinches()[0]));
                } else if whole {
                    // our STEP, parsed back and checked against our solid face by face
                    let text = match gcs_core::brep::step::write(&b,"oracle",1e-5,gcs_core::brep::step::Fit::Exact) {
                        Ok(text) => text,
                        Err(err) => { failures.push(format!("{label}: not written as STEP: {err}")); continue }
                    };
                    if let Err(err) = native::step_check::verify(&text,&native::step_check::Solid::of(&b)) {
                        failures.push(format!("{label}: our STEP does not describe it: {err}")); continue
                    }
                    // the slow tier: read back by OCCT as a valid solid with our faces. Its volume of the
                    // reading is only a check against gross misreading: the meter finds the file's faces
                    // on their surfaces exactly where OCCT's integration of it is 2e-4 off
                    if cfg!(feature="slow") {
                        let file = std::env::temp_dir().join(format!("solvent-brep-oracle-{}.step",std::process::id()));
                        std::fs::write(&file,&text).unwrap();
                        let read = session.read_step(file.to_str().unwrap());
                        let _ = std::fs::remove_file(&file);
                        let read = read.and_then(|r| session.validate(r).map(|_| r))
                            .and_then(|r| Ok((session.volume(r)?,session.faces(r)?.len())));
                        match read {
                            Ok((u,n)) if n == faces && ((u-v)/v).abs() < 1e-3 => {}
                            Ok((u,n)) => { failures.push(format!("{label}: our STEP reads back as {u} mm³ in {n} faces against {v} in {faces}")); continue }
                            Err(err) => { failures.push(format!("{label}: our STEP does not read back: {err}")); continue }
                        }
                    }
                    // our mesh: closed, within its bar
                    match gcs_core::brep::mesh::mesh(&b,0.01,0.2) {
                        Ok(m) if m.sag <= 0.01 => if let Err(err) = gcs_core::mesh::stl_shells(&gcs_core::mesh::stl_of(&m.triangles(),"oracle")) {
                            failures.push(format!("{label}: our mesh is not closed: {err}")); continue
                        },
                        Ok(m) => { failures.push(format!("{label}: our mesh sags {}",m.sag)); continue }
                        Err(err) => { failures.push(format!("{label}: not meshed: {err}")); continue }
                    }
                    bodies += 1;
                }
                // the object itself against the core's faceted kernel, cut as it cuts a mesh (its sagitta a
                // small fraction of the object's diagonal): to its faceting, a part in 200
                if id == root_id {
                    let scale = gcs_core::solid::cad::millimetres(&sk);
                    let facets = sk.evaluated_solid(root,gcs_core::solid::ApproximationPolicy::Mesh).map(|e| e.volume()*scale.powi(3));
                    match facets {
                        Ok(w) if ((v-w)/v).abs() < 5e-3 => {}
                        Ok(w) => { failures.push(format!("{label}: the faceted kernel's volume {w} against {v}")); continue }
                        Err(err) => eprintln!("  (not faceted: {err})"),
                    }
                }
                ours.insert(id,b);
                compared += 1;
            }
        }
    }
    eprintln!("{compared} nodes held, {by_occt} of them to OCCT, worst {worst:e}; {bodies} bodies written as STEP and checked (read back by OCCT in the slow tier), and meshed; not built: {skipped:?}; not OCCT's: {unbuilt:?}; {mirrored} objects read a mirrored solid");
    for r in &refused { eprintln!("refused {r}"); }
    for f in &failures { eprintln!("FAILED {f}"); }
    assert!(compared > 100 || std::env::var_os("BREP_ORACLE_ONLY").is_some(),"{compared}");
    assert!(failures.is_empty(),"{} failures",failures.len());
    assert!(refused.len() <= 8,"{} refused",refused.len());
}

/// Rational B-splines both ways through OCCT: solids turned from exact arcs (`nurbs::arc`), written
/// by our STEP writer as surfaces of revolution over rational curves (each arc drawn out into an
/// ellipse's, for an arc's own turn is written as the sphere or the torus it is) and read by OCCT as valid
/// solids of their closed-form volumes; then OCCT's reading handed back through its dump, where its
/// faces arrive as their rational meridians turned, read by `brep::json` into a solid of the same
/// volume. (Not a prism of a closed spline: OCCT reads one, rational or not, 3.6% over.)
#[test]
fn rational_solids_go_through_occt_and_back() {
    use gcs_core::brep::build::{revolve,Profile,ProfileEdge};
    use gcs_core::brep::geom::{Curve,Frame,Surface};
    use gcs_core::brep::nurbs::arc;
    use std::f64::consts::{FRAC_PI_2,PI,TAU};
    let session = native::Session::new().unwrap();
    // (an arc drawn out by half along z: an ellipse's, whose turn no sphere or torus is)
    let spline = |mut c: gcs_core::brep::nurbs::BSpline| {
        for p in &mut c.poles { p[2] *= 1.5 }
        ProfileEdge::Spline(std::sync::Arc::new(c))
    };
    let xz = [0.,1.,0.];
    let solids = [
        ("ball",revolve(&Profile {names:vec![],origin:[0.;3],normal:xz,loops:vec![vec![spline(arc(&Frame::new([0.;3],xz,[1.,0.,0.]),2.,[-FRAC_PI_2,FRAC_PI_2])),
            ProfileEdge::Line {a:[0.,0.,-3.],b:[0.,0.,3.]}]]},[0.;3],[0.,0.,1.],TAU).unwrap(),4./3.*PI*12.),
        ("ring",revolve(&Profile {names:vec![],origin:[0.;3],normal:xz,loops:vec![vec![spline(arc(&Frame::new([3.,0.,1.],xz,[1.,0.,0.]),1.,[0.,TAU]))]]},[0.;3],[0.,0.,1.],TAU).unwrap(),TAU*3.*PI*1.5),
    ];
    for (what,b,whole) in solids {
        let text = gcs_core::brep::step::write(&b,what,1e-5,gcs_core::brep::step::Fit::Exact).unwrap();
        assert!(text.contains("RATIONAL_B_SPLINE_CURVE"),"{what}: nothing rational written");
        let file = std::env::temp_dir().join(format!("solvent-rational-{what}-{}.step",std::process::id()));
        std::fs::write(&file,&text).unwrap();
        let read = session.read_step(file.to_str().unwrap());
        let _ = std::fs::remove_file(&file);
        let read = read.unwrap_or_else(|e| panic!("{what}: OCCT does not read our STEP: {e}"));
        session.validate(read).unwrap_or_else(|e| panic!("{what}: OCCT reads an invalid solid: {e}"));
        let theirs = session.volume(read).unwrap();
        eprintln!("{what}: OCCT reads {theirs:.9} mm³ against {whole:.9}");
        assert!(((theirs-whole)/whole).abs() < 1e-6,"{what}: OCCT reads {theirs} against {whole}");
        let ours = gcs_core::brep::json::read(&session.brep_json(read).unwrap()).unwrap_or_else(|e| panic!("{what}: OCCT's dump not read: {e}"));
        assert!(ours.faces().iter().any(|f| matches!(&f.surface,Surface::Revolution(_,m) if matches!(&**m,Curve::BSpline(c) if c.weights.is_some()))),
            "{what}: OCCT's reading carries no rational meridian");
        ours.check(1e-7).unwrap_or_else(|e| panic!("{what}: OCCT's dump read invalid: {e}"));
        let v = gcs_core::brep::props::volume(&ours);
        eprintln!("{what}: its dump read as {v:.12} mm³ ({:e})",(v-whole)/whole);
        assert!(((v-whole)/whole).abs() < 1e-9,"{what}: OCCT's dump read as {v} against {whole}");
    }
}

/// **A part read from a STEP file and written again is the same solid to OCCT**, by its plain
/// rule, which a program opening the file integrates with, and by its adaptive one: the horn, whose
/// sheet's last row of poles is one point its edges run to a micrometre off the sheet. Its curves in
/// the sheet's parameters once ran 56 widths off it there, and OCCT's adaptive rule read 8.47 mm³
/// of a part of 12.90 it called valid (its plain one 644,553 of CADGenBench 243's 297,163).
#[test]
fn a_part_with_a_collapsed_corner_written_again_is_the_same_to_occt() {
    use gcs_core::brep::step::{write,Fit};
    let session = native::Session::new().unwrap();
    for (bow,short) in [(1e-3,1e-8),(5e-3,1e-8),(5e-3,1e-10)] {
        let who = format!("bowed {bow:e}, {short:e} short");
        let given = gcs_core::brep::step_read::read(&step_text::horn(bow,short)).unwrap_or_else(|r| panic!("{who}: {r}"));
        let ours = volume(&given[0].brep);
        for fit in [Fit::Exact,Fit::stated(1e-2)] {
            let file = std::env::temp_dir().join(format!("solvent-horn-{}.step",std::process::id()));
            std::fs::write(&file,write(&given[0].brep,"horn",1e-2,fit).unwrap()).unwrap();
            let read = session.read_step(file.to_str().unwrap());
            let _ = std::fs::remove_file(&file);
            let read = read.unwrap_or_else(|e| panic!("{who}: OCCT does not read our STEP: {e}"));
            session.validate(read).unwrap_or_else(|e| panic!("{who}: OCCT reads an invalid solid: {e}"));
            for (rule,theirs) in [("plain",session.plain_volume(read,0.).unwrap()),("adaptive",session.plain_volume(read,1e-6).unwrap())] {
                eprintln!("{who}: OCCT's {rule} rule reads {theirs:.9} mm³ against {ours:.9}");
                assert!((theirs-ours).abs() <= 1e-3*ours,"{who}: OCCT's {rule} rule reads {theirs} against {ours}");
            }
        }
    }
}
