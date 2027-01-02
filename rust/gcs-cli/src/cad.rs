//! Exporting a solid: which body, whether its sweeps are admitted, how it is built, and the
//! one stager every output goes through (`output`). The native kernel is optional; the core
//! and WebAssembly have no OCCT dependency.
pub mod progress;
pub mod output;
pub mod measure;
// (the oracles in `tests/` read more of it than an export does)
#[cfg(feature="occt")]
#[allow(dead_code)]
mod native;
pub mod field_mesh;
pub mod brep;

pub use progress::{mark,Stage};
use gcs_core::{model::Sketch,solid::{admission::{self,Admission},cad,export::{ExportRefusal,Tolerance}}};

/// A body to export: its static recipe, read once, and — when it cuts continuous sweeps —
/// the admission that lets the native construction build them.
pub struct Body {
    pub index: usize,
    recipe: Result<cad::StaticRecipe,String>,
    admission: Option<Admission>,
}

impl Body {
    pub fn read(sk: &Sketch,index: usize) -> Body {
        // (no file is written of a tool with no end, #1966)
        let recipe = gcs_core::solid::endless::held(sk,index).and_then(|()| cad::recipe_static(sk,index));
        Body {index,recipe,admission:None}
    }

    /// Whether the body cuts continuous sweeps. A body whose recipe cannot be read is not
    /// said to; the export that needs the recipe reports why it cannot be read.
    pub fn swept(&self) -> bool { self.recipe.as_ref().is_ok_and(|r| !r.sweeps.is_empty()) }

    /// Admit the body's sweeps to the generating-sweep class (docs/generating-sweeps.md): a
    /// refusal names the row it fails and a point where, and nothing is built.
    pub fn admit(&mut self,sk: &Sketch) -> Result<(),ExportRefusal> {
        self.admission = Some(admitted(sk,self.index)?);
        Ok(())
    }
}

/// Which kernel builds a solid for STEP and STL: the core's own (`gcs_core::brep`, phase 5 of
/// docs/rust-kernel-plan.md), unless OCCT is asked for by name (`--kernel occt`, `--stl-backend
/// occt`, `SOLVENT_KERNEL=occt`), which a build with the `occt` feature keeps as the oracle.
static RUST_KERNEL: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether OCCT was asked for by name (`--kernel occt`, `--stl-backend occt`): a build without it
/// then refuses rather than export by another kernel.
static OCCT_ASKED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Ask for the core's own kernel (`--kernel rust`).
pub fn use_rust_kernel() { RUST_KERNEL.store(true,std::sync::atomic::Ordering::Relaxed); }

/// Ask for OCCT by name.
pub fn ask_occt() { OCCT_ASKED.store(true,std::sync::atomic::Ordering::Relaxed); }

/// Whether the core's own kernel builds this export.
pub fn rust_kernel() -> bool {
    RUST_KERNEL.load(std::sync::atomic::Ordering::Relaxed)
        || !(OCCT_ASKED.load(std::sync::atomic::Ordering::Relaxed) || std::env::var("SOLVENT_KERNEL").is_ok_and(|v| v == "occt"))
}

/// Verify every STEP file written in full: the kernel's read-back as well as the light check
/// (`--verify-step full`; `SOLVENT_STEP_VERIFY=full` asks the same).
pub fn verify_step_fully() {
    #[cfg(feature="occt")]
    native::step_check::ask_full();
}

/// The body `index` admitted to its sweeps' classes, or its refusal; what was checked said.
fn admitted(sk: &Sketch,index: usize) -> Result<Admission,ExportRefusal> {
    let a = admission::admit_body(sk,index,&admission::Options::default())?;
    mark(Stage::Admission);
    for s in a.sweeps() {
        let checked = s.placements.iter().filter(|p| p.equivalent_to.is_none()).count();
        let admission::Basis::Sampled {rows,columns} = s.basis;
        let alike = if s.placements.len() > checked {
            let why = match s.equivalence {
                admission::Equivalence::Revolved {..} => "turns of it about the axis the blank is a revolution about",
                admission::Equivalence::Sampled => "reading the blank alike",
            };
            format!(" ({checked} of {} placements checked, the rest {why})",s.placements.len())
        } else { String::new() };
        match &s.class {
            admission::Class::Generating => eprintln!("solventc: `{}` is in the generating-sweep class, sampled {rows}x{columns} per face{alike}",s.name),
            admission::Class::ConstantTwist(found) => eprintln!("solventc: `{}` is in the constant-twist class ({}), its characteristic \
                sampled at {} rings, {} across its reach, each path through the blank {}{alike}",s.name,found.kind(),s.samples,
                s.contacts,found.path_reading()),
            admission::Class::Planar(found) => eprintln!("solventc: `{}` is in the planar generating class, its pocket's inner \
                envelope {} pieces of {} contacts, the stock's wall read clear of the blank at {} points over {columns} poses{alike}",
                s.name,found.envelope.pieces.len(),s.contacts,s.samples),
            admission::Class::Capped(found) => eprintln!("solventc: `{}` is in the generating-sweep class, its prism's cap in the \
                blank sectioned across ({:.4}, {:.4}, {:.4}), the contacts reaching {:.4} to {:.4} mm of it, {:.4} mm clear of the \
                profile's corners and ends, sampled {rows}x{columns} per face{alike}",s.name,found.across[0],found.across[1],
                found.across[2],found.band[0],found.band[1],found.clearance),
            admission::Class::Subtraction(found) => eprintln!("solventc: `{}` is in the planar subtraction class, its swept region read \
                in {} slabs ({} loops) from {} candidates, {} kept stretches, each a quarter degree of the roll apart{alike}",s.name,
                found.slabs.len(),found.slabs.iter().flat_map(|x| x.stations.first()).map(|(_,r)| r.loops.len()).sum::<usize>(),
                s.samples,s.contacts),
            admission::Class::Closed(found) => {
                let flat = found.tool.faces().iter().all(|f| matches!(f.surface,gcs_core::brep::geom::Surface::Plane(_)));
                eprintln!("solventc: `{}` is in the closed class ({}), its tool's {} faces and {} edges read {}, to be cut from \
                    the blank on one arrangement{alike}",s.name,found.kind(),found.tool.faces().len(),found.tool.edges().len(),
                    if flat { "as planes and lines" } else { "from its boundary" })
            }
        }
        if std::env::var_os("SOLVENT_ADMISSION_TIMES").is_some() {
            eprintln!("admission: `{}`: {} samples, {} contacts, spacing {:e}, least area factor {:e}, {} near double roots, {} near tangent pairs",
                s.name,s.samples,s.contacts,s.spacing,s.least_area_factor,s.near_double_roots,s.near_tangent_pairs);
        }
    }
    Ok(a)
}

/// The mesher's angular deflection (radians) held to a tolerance, and how many times a mesh is made
/// finer before its sag refuses the export.
#[cfg(feature="occt")]
const ANGULAR: f64 = 0.2;
#[cfg(feature="occt")]
const MOST_MESHES: usize = 4;
/// The STEP of the solid `b` (the core's B-rep of what the kernel built), written by the core's writer
/// to `file` and verified: parsed back against `b` (`step_check`), and — with full verification —
/// read back by the kernel as a valid solid with as many faces, that reading handed back to the core
/// and its volume measured there the same as `b`'s to 1e-5. The reader repairs what it reads (its own
/// STEP of the pinion comes back 1.1e-6 smaller by the core's measure, ours 1.2e-6), and the kernel's
/// own volume is only good to about 1e-5 on spline faces (on the pinion it is 9e-6 off its own
/// sectors' sum), so that is held to 1e-4, a gross bar.
#[cfg(feature="occt")]
fn ours_step(session: &native::Session,b: &gcs_core::brep::topo::Brep,name: &str,tolerance: Option<Tolerance>,file: &str)
    -> Result<String,String> {
    let started = std::time::Instant::now();
    let (uncertainty,fit) = gcs_core::brep::export::step_accuracy(tolerance);
    let text = gcs_core::brep::step::write(b,name,uncertainty,fit)?;
    let verified = native::step_check::verify(&text,&native::step_check::Solid::of(b))
        .map_err(|e| format!("the STEP file does not describe the solid: {e}"))?;
    std::fs::write(file,&text).map_err(|e| format!("{file}: {e}"))?;
    let wrote = started.elapsed();
    let mut said = format!("{} entities; {} faces ({} on B-splines), {} edges and {} vertices, each the solid's",verified.entities,
        verified.faces,verified.splines,verified.edges,verified.vertices);
    if native::step_check::verification() == native::step_check::Verification::Full { said += &read_back(session,b,file)?; }
    Ok(format!("{said} (written {wrote:?}, verified {:?})",started.elapsed()-wrote))
}

/// A STEP file of the core's solid `b` read back by the kernel (full verification): a valid solid
/// with as many faces, that reading handed back to the core and its volume measured there the same
/// as `b`'s to 1e-5, and by the kernel's own measure to 1e-4 (`ours_step` says why). What was read,
/// said as the clause that follows the file's own check.
#[cfg(feature="occt")]
pub(crate) fn read_back(session: &native::Session,b: &gcs_core::brep::topo::Brep,file: &str) -> Result<String,String> {
    let read = session.read_step(file)?;
    session.validate(read).map_err(|e| format!("the STEP file, read back by the kernel, is not a valid solid: {e}"))?;
    let (faces,theirs) = (session.faces(read)?.len(),b.faces().len());
    if faces != theirs { return Err(format!("the STEP file, read back by the kernel, has {faces} faces against {theirs}")) }
    let ours = gcs_core::brep::props::volume(b);
    let text = session.brep_json(read)?;
    if let Ok(path) = std::env::var("SOLVENT_BREP_DUMP") { std::fs::write(format!("{path}.read"),&text).map_err(|e| e.to_string())?; }
    let reading = gcs_core::brep::json::read(&text)?;
    let read_ours = gcs_core::brep::props::volume(&reading);
    if (read_ours-ours).abs() > 1e-5*ours.abs() {
        return Err(format!("the STEP file, read back by the kernel, measures {read_ours:.6} mm³ against {ours:.6} mm³"))
    }
    let (after,before) = (session.volume(read)?,ours);
    if (after-before).abs() > 1e-4*before.abs() {
        return Err(format!("the STEP file, read back by the kernel, measures {after:.6} mm³ by the kernel against {before:.6} mm³"))
    }
    Ok(format!(", and read back by the kernel as a valid solid of {faces} faces, measuring {read_ours:.6} mm³ ({:.1e} of \
        the solid's; {:.1e} by the kernel's own measure)",(read_ours-ours).abs()/ours.abs(),(after-before).abs()/before.abs()))
}

/// Export `body` by the core's kernel (`brep::export`), or, where OCCT is asked for by name, build it
/// by OCCT, stage and check every requested format, then replace the outputs: a failure anywhere
/// leaves them all as they were. OCCT builds static solids alone, as the oracle: a body with swept
/// cuts is the core's kernel's, and is refused here by name (#699 F). The core's kernel gives what it
/// built to `seen`, the sketch the run's pictures read (#592).
pub fn export(sk: &Sketch,body: &Body,step: Option<&str>,stl: Option<&str>,colour: Option<[f64;3]>,tolerance: Option<Tolerance>,
    seen: Option<&Sketch>)
    -> Result<(),ExportRefusal> {
    if rust_kernel() { return brep::export(sk,body,step,stl,colour,tolerance,seen) }
    if body.swept() {
        return Err(ExportRefusal::at(Stage::Admission,format!("`{}` has swept cuts, which only the core's kernel builds: export \
            it with `--kernel rust`",sk.solids[body.index].name)))
    }
    #[cfg(feature="occt")]
    {
        use progress::stage;
        use gcs_core::solid::export::AtStage;
        // OCCT builds no B-rep of the core's to give the pictures, and writes no colour
        let _ = (seen,colour);
        progress::start();
        // the curves stated on its faces (#1394) are written by the core's kernel alone
        if step.is_some() && sk.marks_on(body.index).next().is_some() {
            return Err(ExportRefusal::at(Stage::Step,format!("`{}` has curves marked on it, which only the core's kernel writes: \
                export it with `--kernel rust`",sk.solid_name(body.index))))
        }
        let recipe = body.recipe.as_ref().map_err(Clone::clone).at(Stage::Blank)?;
        let session = native::Session::new().at(Stage::Blank)?;
        let mut staged = output::Staged::new();
        let utf8 = |p: &std::path::Path| p.to_str().map(str::to_owned).ok_or_else(|| "CAD path must be UTF-8".to_string());
        let step_file = step.map(|path| staged.file(path,"step").and_then(|t| utf8(&t))).transpose().at(Stage::Step)?;
        let stl_file = stl.map(|path| staged.file(path,"stl").and_then(|t| utf8(&t))).transpose().at(Stage::Stl)?;
        let solid_name = sk.solid_name(body.index);
        let solid = session.built(&recipe.recipe).at(Stage::Blank)?;
        // the finished shape handed over for the core's own B-rep (phase 1 of the Rust kernel plan):
        // `SOLVENT_BREP_DUMP=PATH` writes it as JSON
        if let Ok(path) = std::env::var("SOLVENT_BREP_DUMP") {
            session.brep_json(solid).and_then(|t| std::fs::write(&path,t).map_err(|e| e.to_string())).at(Stage::Step)?;
        }
        // `SOLVENT_WRITER=rust` (phases 1 and 2 of docs/rust-kernel-plan.md): the solid the kernel built
        // read into the core's own B-rep and its STEP and STL written from that, by our writer and mesher
        let converted = if std::env::var("SOLVENT_WRITER").is_ok_and(|v| v == "rust") {
            let started = std::time::Instant::now();
            let b = session.brep_json(solid).and_then(|t| Ok(gcs_core::brep::json::read(&t)?)).at(Stage::Step)?;
            b.check(1e-7).map_err(|e| format!("the kernel's solid, read into the core's B-rep, is invalid: {e}")).at(Stage::Step)?;
            let worst = b.edges().iter().map(|e| e.tol()).fold(0.,f64::max);
            stage(&format!("read the kernel's solid into the core's B-rep: {} faces, {} edges, each within {:.3} µm of its faces \
                ({:?})",b.faces().len(),b.edges().len(),worst*1e3,started.elapsed()));
            Some(b)
        } else { None };
        if let Some(file) = &step_file {
            if let Some(b) = &converted {
                let verified = ours_step(&session,b,&solid_name,tolerance,file).at(Stage::Step)?;
                stage(&format!("staged the STEP output by the core's writer: {verified}"));
            } else {
                let verified = session.step(solid,file).at(Stage::Step)?;
                stage(&format!("staged the STEP output: {verified}"));
            }
            mark(Stage::Step);
        }
        if let Some(file) = &stl_file {
            let bytes = match &converted {
                Some(b) => our_mesh(b,&solid_name,tolerance,file),
                None => native_mesh(&session,solid,tolerance,file),
            }.and_then(|()| std::fs::read(file).map_err(|e| e.to_string())).at(Stage::Stl)?;
            let started = std::time::Instant::now();
            output::check_stl(&bytes,"native float32 STL validation failed").at(Stage::Stl)?;
            stage(&format!("staged the STL output, its shells checked in {:?}",started.elapsed()));
            mark(Stage::Stl);
        }
        staged.commit().at(Stage::Written)?;
        mark(Stage::Written);
        Ok(())
    }
    #[cfg(not(feature="occt"))]
    {
        let _ = (sk,body,step,stl,tolerance,seen);
        Err(ExportRefusal::at(Stage::Blank,"CAD export by OCCT requires native OCCT support; build with `make solventc OCCT=1` \
            or Cargo's `--features occt`, or export by the core's kernel (`--kernel rust`)"))
    }
}

/// The core's B-rep `b` meshed by the core's mesher, which measures its sag: the bar is a bound, met
/// or refused.
#[cfg(feature="occt")]
fn our_mesh(b: &gcs_core::brep::topo::Brep,name: &str,tolerance: Option<Tolerance>,path: &str) -> Result<(),String> {
    let started = std::time::Instant::now();
    let bar = tolerance.map_or(0.01,|t| t.deflection());
    let m = gcs_core::brep::mesh::mesh(b,bar,ANGULAR)?;
    if m.sag > bar { return Err(format!("the mesh sags {:.3} µm against {:.3} µm",m.sag*1e3,bar*1e3)) }
    if m.turned > 0 { return Err(format!("the mesh has {} triangles facing against their surfaces",m.turned)) }
    let bytes = gcs_core::mesh::stl_of(&m.triangles(),name);
    let rounding = gcs_core::brep::export::written_within(&bytes,m.sag,bar).map_err(|e| e.to_string())?;
    std::fs::write(path,bytes).map_err(|e| format!("{path}: {e}"))?;
    progress::stage(&format!("meshed the solid by the core: {} triangles, sagging {:.3} µm at most and moved {:.3} µm at most by \
        float32, against {:.3} µm ({:?})",m.tris.len(),m.sag*1e3,rounding*1e3,bar*1e3,started.elapsed()));
    Ok(())
}

/// OCCT's own mesh of `solid`, written to `path`. Held to a `tolerance`, the mesh's absolute chordal
/// deflection is its share of it, and its angular one, which bounds how far a facet's normal turns from
/// its neighbours', is kept whatever the tolerance. The mesher's deflection is a control and not a
/// bound, so the mesh is read for the sag every triangle has (`mesh_sag`) and made again, finer,
/// until that is within its share.
#[cfg(feature="occt")]
fn native_mesh(session: &native::Session,solid: std::ffi::c_int,tolerance: Option<Tolerance>,path: &str) -> Result<(),String> {
    let Some(t) = tolerance else { return session.stl(solid,path) };
    let bar = t.deflection();
    let mut deflection = bar;
    let mut sagged = None;
    for _ in 0..MOST_MESHES {
        let started = std::time::Instant::now();
        session.remesh(solid,deflection,ANGULAR)?;
        let (sag,at) = session.mesh_sag(solid)?;
        let at = at.map(|x| (x*1e3).round()/1e3);
        progress::stage(&format!("meshed the solid at {:.2} µm deflection: it sags {:.2} µm at most, at {at:?}, against {:.2} µm ({:?})",
            deflection*1e3,sag*1e3,bar*1e3,started.elapsed()));
        sagged = Some((sag,at));
        if sag <= bar { break }
        // sag goes as the deflection where the mesher heeds it; never more than a quarter at once
        deflection *= (0.8*bar/sag).max(0.25);
    }
    let (sag,at) = sagged.expect("meshed at least once");
    if sag > bar {
        return Err(format!("the mesh still sags {:.2} µm at {at:?} after {MOST_MESHES} meshings, against {:.2} µm, half the {} µm \
            tolerance",sag*1e3,bar*1e3,t.millimetres*1e3));
    }
    session.stl_with(solid,path,deflection,ANGULAR)?;
    // the bar is about the surface written: float32 coordinates move it too
    let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    gcs_core::brep::export::written_within(&bytes,sag,bar).map_err(|e| e.to_string())?;
    Ok(())
}
