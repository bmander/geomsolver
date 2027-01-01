//! The native kernel (OCCT, through `backend/`): a session constructing the core's recipes,
//! kept as the oracle of the core's kernel for static solids. What is written, and whether, is
//! `cad::output`'s.
use gcs_core::brep::recipe::{Edge,Kept,Named,Node,Recipe,Stroke};
use std::{collections::BTreeMap,ffi::{c_char,c_int,c_void,CStr,CString}};

#[path="native/kernel.rs"]
pub(crate) mod kernel;
#[path="native/features.rs"]
pub(crate) mod features;
#[path="native/step_check.rs"]
pub(crate) mod step_check;

extern "C" {
    fn solvent_cad_new() -> *mut c_void;
    fn solvent_cad_free(cad: *mut c_void);
    fn solvent_cad_error(cad: *mut c_void) -> *const c_char;
    fn solvent_cad_line(cad: *mut c_void,a: *const f64,b: *const f64) -> c_int;
    fn solvent_cad_bspline(cad: *mut c_void,degree: c_int,count: c_int,poles: *const f64,knots: *const f64,weights: *const f64) -> c_int;
    fn solvent_cad_circle(cad: *mut c_void,c: *const f64,n: *const f64,x: *const f64,
        radius: f64,start: f64,end: f64) -> c_int;
    fn solvent_cad_face(cad: *mut c_void,edges: *const c_int,count: c_int) -> c_int;
    fn solvent_cad_prism(cad: *mut c_void,face: c_int,at: *const f64,by: *const f64) -> c_int;
    fn solvent_cad_revolve(cad: *mut c_void,face: c_int,at: *const f64,axis: *const f64,
        angle: f64) -> c_int;
    fn solvent_cad_boolean(cad: *mut c_void,a: c_int,b: c_int,operation: c_int) -> c_int;
    fn solvent_cad_transform(cad: *mut c_void,source: c_int,matrix: *const f64) -> c_int;
    fn solvent_cad_bounds(cad: *mut c_void,ids: *const c_int,count: c_int,out: *mut f64) -> c_int;
    fn solvent_cad_validate(cad: *mut c_void,id: c_int) -> c_int;
    fn solvent_cad_step(cad: *mut c_void,id: c_int,path: *const c_char,full: c_int) -> c_int;
    fn solvent_cad_brep_summary(cad: *mut c_void,id: c_int,output: *mut f64,capacity: c_int) -> c_int;
    fn solvent_cad_brep_json(cad: *mut c_void,id: c_int) -> *const c_char;
    fn solvent_cad_stl(cad: *mut c_void,id: c_int,path: *const c_char,deflection: f64,angular: f64) -> c_int;
    fn solvent_cad_remesh(cad: *mut c_void,id: c_int,deflection: f64,angular: f64) -> c_int;
    fn solvent_cad_mesh_sag(cad: *mut c_void,id: c_int,output: *mut f64) -> c_int;
}


pub(crate) struct Session(*mut c_void);
// A session is called from several threads at once, each building its own shapes and reading
// shared ones: the native side guards its tables and keeps each thread's last error
// (`backend/occt.hpp`).
unsafe impl Sync for Session {}
impl Drop for Session { fn drop(&mut self) { unsafe { solvent_cad_free(self.0); } } }
impl Session {
    pub(crate) fn new() -> Result<Self,String> {
        let context = unsafe { solvent_cad_new() };
        if context.is_null() { Err("cannot allocate native CAD session".into()) }
        else { Ok(Self(context)) }
    }
    /// The session's handle, for a test crate calling the backend's C ABI directly
    /// (`tests/native_boundary.rs`); the binary's own test build has no use for it.
    #[cfg(test)]
    #[allow(dead_code)]
    pub(crate) fn as_ptr(&self) -> *mut c_void { self.0 }
    pub(crate) fn result(&self,id: c_int) -> Result<c_int,String> {
        if id < 0 {
            Err(unsafe { CStr::from_ptr(solvent_cad_error(self.0)) }.to_string_lossy().into_owned())
        } else { Ok(id) }
    }
    /// `operation`: the body rule's word, `on` fusing, `cut` subtracting and
    /// `bound` keeping what the two share.
    fn boolean(&self,a: c_int,b: c_int,operation: &str) -> Result<c_int,String> {
        let kind = match operation { "on" => 0,"cut" => 1,"bound" => 2,_ => return Err(format!("unknown body operation `{operation}`")) };
        self.result(unsafe { solvent_cad_boolean(self.0,a,b,kind) })
    }
    fn face(&self,edges: &[Edge]) -> Result<c_int,String> {
        let mut ids = Vec::new();
        for edge in edges {
            let id = match &edge.shape {
                Stroke::Trochoid {..} => return Err("native CAD export does not build a trochoid; the core's kernel builds it \
                    exactly (`--kernel rust`)".into()),
                Stroke::Line {start,end} => unsafe { solvent_cad_line(self.0,start.as_ptr(),end.as_ptr()) },
                Stroke::Circle {center,normal,x_dir,radius,angles} => {
                    let [start,end] = angles.unwrap_or([0.,std::f64::consts::TAU]);
                    unsafe { solvent_cad_circle(self.0,center.as_ptr(),normal.as_ptr(),x_dir.as_ptr(),*radius,start,end) }
                }
                Stroke::BSpline {degree,knots,poles,weights} => {
                    let poles: Vec<f64> = poles.iter().flatten().copied().collect();
                    // a rational edge's weights, one per pole; null for a polynomial one
                    let w = weights.as_ref().map_or(std::ptr::null(),|w| w.as_ptr());
                    unsafe { solvent_cad_bspline(self.0,*degree as c_int,(poles.len()/3) as c_int,poles.as_ptr(),knots.as_ptr(),w) }
                }
            };
            ids.push(self.result(id)?);
        }
        self.result(unsafe { solvent_cad_face(self.0,ids.as_ptr(),ids.len() as c_int) })
    }
    /// Any node built from the nodes before it (`shapes`): a body's terms, a region, a body grown,
    /// pieces glued (fused here in turn), a placement, or a primitive — nested as a node may nest
    /// them (a shell's cavity, `solid::shelled`: a block less the body and its walls).
    fn solid(&self,node: &Node,shapes: &BTreeMap<i64,c_int>) -> Result<c_int,String> {
        Ok(match node {
            Node::Body(body) if !body.taken_out.is_empty() => return Err("native CAD export does not take a file's rounds \
                out of a body; the core's kernel does (`--kernel rust`)".into()),
            Node::Body(body) => {
                let mut id = shapes[&body.stock];
                // then what reads the faces the rest make, fills then cuts (the stratum)
                for (key,operands) in body.sets() {
                    let operation = match key { "on_late" => "on","cut_late" => "cut",key => key };
                    for operand in operands {
                        id = self.boolean(id,shapes[operand],operation)?;
                    }
                }
                id
            }
            Node::Region(pieces) => self.region(pieces,shapes)?,
            Node::Grown {body,pieces} => {
                // a region within reach of a body (`solid::grown`): the body and its pieces'
                // union, where the core's kernel glues them
                let mut id = shapes[body];
                for piece in pieces {
                    id = self.boolean(id,self.solid(piece,shapes)?,"on")?;
                }
                id
            }
            Node::Glued(parts) => {
                let mut id = None;
                for part in parts {
                    let p = self.solid(part,shapes)?;
                    id = Some(match id { None => p,Some(s) => self.boolean(s,p,"on")? });
                }
                id.ok_or("pieces glued of none")?
            }
            Node::Placed {source,matrix} => {
                self.result(unsafe { solvent_cad_transform(self.0,shapes[source],matrix.as_ptr()) })?
            }
            node => self.primitive(node,shapes)?,
        })
    }

    /// A region in general position (`solid::bounded`, #238), a grown body's piece cut back
    /// (`solid::grown`), or a shell's cavity (`solid::shelled`): the common of what it keeps
    /// within, less what it keeps outside.
    fn region(&self,pieces: &[Kept],shapes: &BTreeMap<i64,c_int>) -> Result<c_int,String> {
        let mut id = None;
        for piece in pieces {
            let p = self.solid(&piece.node,shapes)?;
            id = Some(match id { None => p,Some(s) => self.boolean(s,p,if piece.keep { "bound" } else { "cut" })? });
        }
        id.ok_or_else(|| "a region of no pieces".into())
    }

    fn primitive(&self,node: &Node,shapes: &BTreeMap<i64,c_int>) -> Result<c_int,String> {
        let (profile,start,end) = match node {
            Node::Canal {..} => return Err("native CAD export does not build a ball's tube (a ball swept along its centre's path); \
                the core's kernel builds it (`--kernel rust`), held to the sweep's field".into()),
            Node::Lowered(_) => return Err("native CAD export does not build a lowered round or chamfer; the core's kernel builds \
                them (`--kernel rust`), and `tests/fillet_oracle.rs` holds them to OCCT's own fillet".into()),
            Node::Family(_) => return Err("native CAD export does not build a face family; the core's kernel builds its \
                walls exactly (`--kernel rust`), and OCCT's lofts are its oracle only later (#243 L10)".into()),
            Node::Carried {..} => return Err("native CAD export does not build a face carried up a screw or along a slide; \
                the core's kernel builds it exactly (`--kernel rust`), held to its field (#846)".into()),
            Node::Offset {..} => return Err("native CAD export does not build a body grown, shrunk or shelled; the core's \
                kernel builds it by its own offsets (`--kernel rust`), held to its field".into()),
            Node::Given(_) => return Err("native CAD export does not build a body a file gives; the core's kernel hands \
                its B-rep through exactly as it was read (`--kernel rust`)".into()),
            Node::Prism {draft:Some(_),..} => return Err("native CAD export does not build a drafted prism; the core's kernel \
                builds it (`--kernel rust`)".into()),
            Node::Prism {profile,from,to,..} => (profile,*from,*to),
            // across the material of every body it is applied to, each read from where that
            // use's placement puts the profile (#737)
            Node::Through {profile,uses} => {
                let mut spans = Vec::with_capacity(uses.len());
                for u in uses {
                    let (origin,n) = u.frame(profile.origin,profile.normal);
                    spans.extend(u.reach.map(|b| (origin,n,b)));
                    if u.sources.is_empty() { continue }
                    let ids: Vec<_> = u.sources.iter().map(|i| shapes[i]).collect();
                    let mut b = [0.;6];
                    self.result(unsafe { solvent_cad_bounds(self.0,ids.as_ptr(),ids.len() as c_int,b.as_mut_ptr()) })?;
                    spans.push((origin,n,([b[0],b[1],b[2]],[b[3],b[4],b[5]])));
                }
                let (from,to) = gcs_core::brep::geom::through_span(spans)
                    .ok_or("a `through` prism applied to no material")?;
                (profile,from,to)
            }
            Node::Revolve {profile,..} => (profile,0.,0.),
            _ => return Err("unsupported CAD primitive".into()),
        };
        let n = profile.normal;
        let mut solid = None;
        for edges in &profile.loops {
            let face = self.face(edges)?;
            let id = if let Node::Revolve {origin,axis,angle,..} = node {
                unsafe { solvent_cad_revolve(self.0,face,origin.as_ptr(),axis.as_ptr(),*angle) }
            } else {
                unsafe { solvent_cad_prism(self.0,face,n.map(|x| x*start).as_ptr(),
                    n.map(|x| x*(end-start)).as_ptr()) }
            };
            let id = self.result(id)?;
            solid = Some(match solid { None => id,Some(outer) => self.boolean(outer,id,"cut")? });
        }
        solid.ok_or("empty CAD profile".into())
    }
    /// Every node of the recipe built in turn, each checked, and the root returned.
    pub(crate) fn built(&self,recipe: &Recipe) -> Result<c_int,String> {
        let mut shapes = BTreeMap::new();
        for Named {id,name,node,..} in &recipe.nodes {
            let make = || -> Result<c_int,String> {
                let id = self.solid(node,&shapes)?;
                self.result(unsafe { solvent_cad_validate(self.0,id) })?;
                Ok(id)
            };
            let clock = std::time::Instant::now();
            let made = make().map_err(|e| format!("{name}: {e}"))?;
            if std::env::var_os("SOLVENT_CONSTRUCT_DEBUG").is_some() {
                eprintln!("construct: `{name}` ({}) in {:?}",node.kind(),clock.elapsed());
            }
            shapes.insert(*id,made);
        }
        Ok(shapes[&recipe.root])
    }
}
