//! What OCCT is asked of a static solid it built: its faces and their points, its measures, the
//! files it is written as, and the rounds, lofts and offsets the oracles hold the core's kernel to.
use super::*;

extern "C" {
    fn solvent_cad_solids_samples(cad: *mut c_void,ids: *const c_int,count: c_int,output: *mut f64,capacity: c_int,measure: c_int,
        written: *mut c_int) -> c_int;
    fn solvent_cad_solid_contains(cad: *mut c_void,id: c_int,points: *const f64,count: c_int,tolerance: f64,
        output: *mut c_int) -> c_int;
    fn solvent_cad_volume(cad: *mut c_void,id: c_int,output: *mut f64) -> c_int;
    fn solvent_cad_plain_volume(cad: *mut c_void,id: c_int,eps: f64,output: *mut f64) -> c_int;
    fn solvent_cad_volume_spread(cad: *mut c_void,id: c_int,output: *mut f64) -> c_int;
    fn solvent_cad_tolerance(cad: *mut c_void,id: c_int,output: *mut f64) -> c_int;
    fn solvent_cad_faces(cad: *mut c_void,source: c_int,output: *mut c_int,capacity: c_int) -> c_int;
    fn solvent_cad_face_point(cad: *mut c_void,face: c_int,u: f64,v: f64,tolerance: f64,output: *mut f64) -> c_int;
    fn solvent_cad_face_seams(cad: *mut c_void,face: c_int,axes: *mut c_int) -> c_int;
    fn solvent_cad_surface_feet_near(cad: *mut c_void,face: c_int,points: *const f64,guesses: *const f64,count: c_int,
        trust: f64,output: *mut f64) -> c_int;
    fn solvent_cad_read_step(cad: *mut c_void,path: *const c_char) -> c_int;
    fn solvent_cad_face_kind(cad: *mut c_void,face: c_int) -> c_int;
    fn solvent_cad_round(cad: *mut c_void,id: c_int,count: c_int,points: *const f64,sizes: *const f64,chamfer: c_int) -> c_int;
    fn solvent_cad_opened(cad: *mut c_void,id: c_int,r: f64) -> c_int;
    fn solvent_cad_loft(cad: *mut c_void,sections: c_int,segments: c_int,count: c_int,points: *const f64) -> c_int;
    fn solvent_cad_surface_grid(cad: *mut c_void,face: c_int,nu: c_int,nv: c_int,output: *mut f64) -> c_int;
    fn solvent_cad_surface_points(cad: *mut c_void,face: c_int,nu: c_int,nv: c_int,output: *mut f64) -> c_int;
}

/// A point of a face: native millimetres, with the face's oriented unit normal.
pub(crate) struct FacePoint {
    pub position: [f64;3],
    pub normal: [f64;3],
    pub on_trim: bool,
}

impl Session {
    /// Up to `capacity` interior points of the cell with their measured distance
    /// to its boundary, farthest first, measured on at most `measure` spread
    /// candidates.
    pub(crate) fn samples(&self,solid: c_int,capacity: usize,measure: usize) -> Result<Vec<([f64;3],f64)>,String> {
        let mut data = vec![0.;4*capacity];
        let mut written = 0 as c_int;
        self.result(unsafe { solvent_cad_solids_samples(self.0,&solid,1,data.as_mut_ptr(),capacity as c_int,measure as c_int,
            &mut written) })?;
        Ok(data.chunks(4).take(written as usize).map(|d| ([d[0],d[1],d[2]],d[3])).collect())
    }
    /// The box about some shapes, lower corner then upper (mm).
    pub(crate) fn bounds(&self,ids: &[c_int]) -> Result<[[f64;3];2],String> {
        let mut b = [0.;6];
        self.result(unsafe { solvent_cad_bounds(self.0,ids.as_ptr(),ids.len() as c_int,b.as_mut_ptr()) })?;
        Ok([[b[0],b[1],b[2]],[b[3],b[4],b[5]]])
    }
    /// Per point: 0 outside, 1 inside, 2 within `tolerance` of the boundary.
    pub(crate) fn solid_contains(&self,solid: c_int,points: &[[f64;3]],tolerance: f64) -> Result<Vec<c_int>,String> {
        let mut states = vec![-1;points.len()];
        self.result(unsafe { solvent_cad_solid_contains(self.0,solid,points.as_ptr().cast(),
            points.len() as c_int,tolerance,states.as_mut_ptr()) })?;
        Ok(states)
    }
    /// `solid`'s edges through the points of `edges` rounded by OCCT's own fillet, each by the
    /// radius beside its point, or chamfered (`chamfer`) by a distance along both faces: the
    /// oracle of the rounds `gcs_core::solid::lowering` builds (`tests/fillet_oracle.rs`).
    #[allow(dead_code)]
    pub(crate) fn round(&self,solid: c_int,edges: &[([f64;3],f64)],chamfer: bool) -> Result<c_int,String> {
        let points: Vec<f64> = edges.iter().flat_map(|e| e.0).collect();
        let sizes: Vec<f64> = edges.iter().map(|e| e.1).collect();
        self.result(unsafe { solvent_cad_round(self.0,solid,edges.len() as c_int,points.as_ptr(),sizes.as_ptr(),chamfer as c_int) })
    }
    /// A convex solid rounded all over by OCCT's offsets: shrunk by `r`, then grown by it with round
    /// joins (`tests/fillet_oracle.rs`).
    #[allow(dead_code)]
    pub(crate) fn opened(&self,solid: c_int,r: f64) -> Result<c_int,String> {
        self.result(unsafe { solvent_cad_opened(self.0,solid,r) })
    }
    /// A solid lofted through closed sections, each `[segment][point]`, every segment interpolated
    /// through its points (`tests/fillet_oracle.rs`).
    #[allow(dead_code)]
    pub(crate) fn loft(&self,sections: &[Vec<Vec<[f64;3]>>]) -> Result<c_int,String> {
        let (segments,count) = (sections[0].len(),sections[0][0].len());
        if sections.iter().any(|s| s.len() != segments || s.iter().any(|g| g.len() != count)) {
            return Err("a loft's sections differ in shape".into());
        }
        let points: Vec<f64> = sections.iter().flatten().flatten().flatten().copied().collect();
        self.result(unsafe { solvent_cad_loft(self.0,sections.len() as c_int,segments as c_int,count as c_int,points.as_ptr()) })
    }
    /// How far the faces of `solid` whose surface kind `general` names (a B-spline OCCT fits, a
    /// general surface of revolution) stand off the surfaces of `ours`: the greatest distance of a
    /// 9 × 9 grid of each one's support from the nearest of `ours`'s faces' surfaces — the oracles'
    /// test of a surface OCCT builds in place of an analytic one (`tests/*_oracle.rs`).
    #[allow(dead_code)]
    pub(crate) fn off_surfaces(&self,solid: c_int,ours: &gcs_core::brep::topo::Brep,general: &dyn Fn(c_int) -> bool)
        -> Result<f64,String> {
        let mut worst: f64 = 0.;
        for f in self.faces(solid)? {
            if !general(self.face_kind(f)?) { continue }
            let mut grid = vec![[0.;3];81];
            self.result(unsafe { solvent_cad_surface_points(self.0,f,9,9,grid.as_mut_ptr().cast()) })?;
            for p in grid {
                let near = ours.faces().iter().map(|g| gcs_core::space::distance(g.surface.point(g.surface.inverse(p)),p))
                    .fold(f64::INFINITY,f64::min);
                worst = worst.max(near);
            }
        }
        Ok(worst)
    }
    pub(crate) fn volume(&self,solid: c_int) -> Result<f64,String> {
        let mut v = [0.];
        self.result(unsafe { solvent_cad_volume(self.0,solid,v.as_mut_ptr()) })?;
        Ok(v[0])
    }
    /// The volume as a program opening a file asks OCCT for it: by its fixed rule (`eps` 0), or its
    /// adaptive one to `eps`.
    pub(crate) fn plain_volume(&self,solid: c_int,eps: f64) -> Result<f64,String> {
        let mut v = [0.];
        self.result(unsafe { solvent_cad_plain_volume(self.0,solid,eps,v.as_mut_ptr()) })?;
        Ok(v[0])
    }
    /// How far `volume` moves with the point its faces' fluxes are taken about, a shape's size off:
    /// nought where its faces close.
    pub(crate) fn volume_spread(&self,solid: c_int) -> Result<f64,String> {
        let mut v = [0.];
        self.result(unsafe { solvent_cad_volume_spread(self.0,solid,v.as_mut_ptr()) })?;
        Ok(v[0])
    }
    /// Maximum vertex, edge and face tolerances the kernel carries on the shape.
    pub(crate) fn tolerances(&self,solid: c_int) -> Result<[f64;3],String> {
        let mut t = [0.;3];
        self.result(unsafe { solvent_cad_tolerance(self.0,solid,t.as_mut_ptr()) })?;
        Ok(t)
    }
    /// Write a solid's STEP file and verify it as `step_check::verification` says: its text parsed and
    /// checked against the solid (`step_check::verify`), and — `Full` — read back by the kernel,
    /// repaired as a consumer's reader repairs it, checked and measured. What was verified, said.
    pub(crate) fn step(&self,solid: c_int,path: &str) -> Result<String,String> {
        self.step_verified(solid,path,step_check::verification())
    }
    /// OCCT's checker on a shape: a valid solid, or why not.
    #[allow(dead_code)]
    pub(crate) fn validate(&self,solid: c_int) -> Result<(),String> {
        self.result(unsafe { solvent_cad_validate(self.0,solid) }).map(|_| ())
    }
    pub(crate) fn step_verified(&self,solid: c_int,path: &str,how: step_check::Verification) -> Result<String,String> {
        self.result(unsafe { solvent_cad_validate(self.0,solid) })?;
        let name = CString::new(path).map_err(|e| e.to_string())?;
        let full = how == step_check::Verification::Full;
        let started = std::time::Instant::now();
        // the solid's summary read while the kernel writes the file
        let (written,summary) = std::thread::scope(|scope| {
            let summary = scope.spawn(|| self.brep_summary(solid));
            let written = self.result(unsafe { solvent_cad_step(self.0,solid,name.as_ptr(),c_int::from(full)) });
            (written,summary.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
        });
        written?;
        let wrote = started.elapsed();
        let clock = std::time::Instant::now();
        let text = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
        let text = std::str::from_utf8(&text).map_err(|_| "the STEP file is not UTF-8 text".to_string())?;
        let verified = step_check::verify(text,&summary?).map_err(|e| {
            // (`SOLVENT_KEEP_REJECTED`: the refused file kept beside where a refused mesh is)
            if let Ok(kept) = std::env::var("SOLVENT_KEEP_REJECTED") { let _ = std::fs::write(format!("{kept}.step"),text); }
            format!("the STEP file does not describe the solid: {e}")
        })?;
        Ok(format!("{} entities; {} faces ({} on B-splines), {} edges and {} vertices, each the solid's{} (written {:?}, verified {:?})",
            verified.entities,verified.faces,verified.splines,verified.edges,verified.vertices,
            if full { ", and read back by the kernel as the solid" } else { "" },wrote,clock.elapsed()))
    }
    /// A stored shape as the core's own B-rep reads it (`backend/dump.cpp`, `gcs_core::brep::json`):
    /// phase 1 of docs/rust-kernel-plan.md, OCCT's finished shape handed over for our writer and
    /// mesher.
    pub(crate) fn brep_json(&self,shape: c_int) -> Result<String,String> {
        let text = unsafe { solvent_cad_brep_json(self.0,shape) };
        if text.is_null() { return Err(unsafe { CStr::from_ptr(solvent_cad_error(self.0)) }.to_string_lossy().into_owned()) }
        Ok(unsafe { CStr::from_ptr(text) }.to_string_lossy().into_owned())
    }
    /// What a STEP file of a stored solid must say of it (`solvent_cad_brep_summary`).
    pub(crate) fn brep_summary(&self,solid: c_int) -> Result<step_check::Solid,String> {
        let count = self.result(unsafe { solvent_cad_brep_summary(self.0,solid,std::ptr::null_mut(),0) })?;
        let mut data = vec![0.;count as usize];
        let actual = self.result(unsafe { solvent_cad_brep_summary(self.0,solid,data.as_mut_ptr(),count) })?;
        if actual != count { return Err("the solid's summary changed between count and retrieval".into()); }
        Ok(step_check::Solid::read(&data)?)
    }
    /// The mesh an export writes without a stated tolerance: 0.01 mm absolute deflection and
    /// 0.2 rad angular.
    pub(crate) fn stl(&self,solid: c_int,path: &str) -> Result<(),String> { self.stl_with(solid,path,0.01,0.2) }
    /// Mesh a shape afresh at an absolute chordal `deflection` (mm) and an `angular` one (radians).
    pub(crate) fn remesh(&self,solid: c_int,deflection: f64,angular: f64) -> Result<(),String> {
        self.result(unsafe { solvent_cad_remesh(self.0,solid,deflection,angular) }).map(|_| ())
    }
    /// The chordal sag a meshed shape has (mm), read at its triangles' centroids and edge midpoints
    /// against each face's surface at the same parameters, and where it is largest.
    pub(crate) fn mesh_sag(&self,solid: c_int) -> Result<(f64,[f64;3]),String> {
        let mut data = [0.;4];
        self.result(unsafe { solvent_cad_mesh_sag(self.0,solid,data.as_mut_ptr()) })?;
        Ok((data[0],[data[1],data[2],data[3]]))
    }
    /// An STL meshed at an absolute chordal `deflection` (mm) and an `angular` one (radians); a
    /// shape already meshed at least as finely keeps its mesh.
    pub(crate) fn stl_with(&self,solid: c_int,path: &str,deflection: f64,angular: f64) -> Result<(),String> {
        let name = CString::new(path).map_err(|e| e.to_string())?;
        self.result(unsafe { solvent_cad_stl(self.0,solid,name.as_ptr(),deflection,angular) })?;
        Ok(())
    }
    pub(crate) fn faces(&self,source: c_int) -> Result<Vec<c_int>,String> {
        let count = self.result(unsafe { solvent_cad_faces(self.0,source,std::ptr::null_mut(),0) })?;
        let mut faces = vec![-1;count as usize];
        let actual = self.result(unsafe { solvent_cad_faces(self.0,source,faces.as_mut_ptr(),count) })?;
        if actual != count { return Err("native face count changed during enumeration".into()); }
        Ok(faces)
    }
    /// Coordinates span this face's finite UV trim box, unlike supporting-surface
    /// queries. None means outside its trims (including holes), not a surface
    /// construction failure. Singular evaluations and unresolved classifiers
    /// remain errors.
    pub(crate) fn face_point(&self,face: c_int,u: f64,v: f64,tolerance: f64)
        -> Result<Option<FacePoint>,String> {
        let mut data = [0.;6];
        match self.result(unsafe { solvent_cad_face_point(self.0,face,u,v,tolerance,data.as_mut_ptr()) })? {
            0 => Ok(None),
            state @ (1 | 2) => Ok(Some(FacePoint {position:[data[0],data[1],data[2]],
                normal:[data[3],data[4],data[5]],on_trim:state == 2})),
            _ => Err("invalid native face membership".into()),
        }
    }
    pub(crate) fn face_seams(&self,face: c_int) -> Result<[bool;2],String> {
        let mut axes = [0;2];
        self.result(unsafe { solvent_cad_face_seams(self.0,face,axes.as_mut_ptr()) })?;
        Ok(axes.map(|v| v != 0))
    }
    /// A STEP file's shape, read as it was written: nothing validated or repaired.
    pub(crate) fn read_step(&self,path: &str) -> Result<c_int,String> {
        let name = CString::new(path).map_err(|e| e.to_string())?;
        self.result(unsafe { solvent_cad_read_step(self.0,name.as_ptr()) })
    }
    /// The kind of a face's supporting surface, in OCCT's `GeomAbs_SurfaceType` order.
    pub(crate) fn face_kind(&self,face: c_int) -> Result<c_int,String> {
        self.result(unsafe { solvent_cad_face_kind(self.0,face) })
    }
    /// A face's supporting surface on an even `nu` x `nv` grid over its UV box (u first): each
    /// point's position and oriented unit normal, without a trim test.
    pub(crate) fn surface_grid(&self,face: c_int,nu: usize,nv: usize) -> Result<Vec<([f64;3],[f64;3])>,String> {
        let mut data = vec![0.;6*nu*nv];
        self.result(unsafe { solvent_cad_surface_grid(self.0,face,nu as c_int,nv as c_int,data.as_mut_ptr()) })?;
        Ok(data.chunks(6).map(|d| ([d[0],d[1],d[2]],[d[3],d[4],d[5]])).collect())
    }
    /// For each point, the face's support normal (unoriented) at its nearest foot and the distance
    /// to it, None where no foot is found: each foot searched from a guess (`u`, `v` as fractions of
    /// the face's UV box, NaN for none), falling back to the global search where the local one does
    /// not improve on the guess or lands farther than `trust` (mm).
    pub(crate) fn surface_feet_near(&self,face: c_int,points: &[[f64;3]],guesses: &[[f64;2]],trust: f64)
        -> Result<Vec<Option<([f64;3],f64)>>,String> {
        if guesses.len() != points.len() { return Err("one guess a point".into()); }
        let mut data = vec![0.;4*points.len()];
        self.result(unsafe { solvent_cad_surface_feet_near(self.0,face,points.as_ptr().cast(),guesses.as_ptr().cast(),
            points.len() as c_int,trust,data.as_mut_ptr()) })?;
        Ok(feet(&data))
    }
}

/// The feet the kernel wrote, four doubles a point: the normal and the distance, NaN for none.
fn feet(data: &[f64]) -> Vec<Option<([f64;3],f64)>> {
    data.chunks(4).map(|d| d[3].is_finite().then(|| ([d[0],d[1],d[2]],d[3]))).collect()
}
