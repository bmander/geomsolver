//! Immutable material snapshots of ordinary Solvent solid definitions.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::{SpatialField,MaterialField,SweptField,ExtrudedField,PlanarField,BuiltField,I,V};
use crate::model::{EntKind,Sketch,SolidDef};
use crate::{motion::{Family,MotionBounds},plane::Basis,vocab::BodyWord};
use crate::solid::{surface::Edge,RevolvedRegion};
use std::collections::BTreeMap;
use std::f64::consts::TAU;

#[derive(Clone)]
enum Snapshot { Static(SpatialField), Swept(MaterialField) }

impl Snapshot {
    fn material(self) -> MaterialField {
        match self { Self::Static(f) => f.into(),Self::Swept(f) => f }
    }
    fn static_field(self) -> Result<SpatialField,String> {
        match self {
            Self::Static(f) => Ok(f),
            Self::Swept(_) => Err("a continuous sweep is no static material".into()),
        }
    }
    /// The tool of a sweep: static material, or material itself swept (#1548).
    fn tool(self) -> Result<SpatialField,String> {
        let tool = match self { Self::Static(f) => f,Self::Swept(f) => f.tool().map_err(|e| format!("material field: {e:?}"))? };
        if tool.sweeps() >= super::SWEEPS {
            return Err(format!("a sweep of a sweep is read {} deep at most, and this is {}",super::SWEEPS,tool.sweeps()+1));
        }
        Ok(tool)
    }
    fn transformed(self,under: &Family,at: f64) -> Result<Self,crate::interval::Error> {
        Ok(match self {
            Self::Static(f) => Self::Static(f.transformed(under,at)?),
            Self::Swept(f) => Self::Swept(f.transformed(under,at)?),
        })
    }
    /// It reflected, as a mirror image is: the field of the image is the field where it came from.
    fn reflected(self,axis: u8) -> Result<Self,crate::interval::Error> { self.posed(MotionBounds::reflection(axis)) }
    fn posed(self,pose: MotionBounds) -> Result<Self,crate::interval::Error> {
        Ok(match self {
            Self::Static(f) => Self::Static(f.posed(pose)?),
            Self::Swept(f) => Self::Swept(f.posed(pose)?),
        })
    }
    fn support_bounds(&self) -> Result<Option<V>,crate::interval::Error> {
        match self { Self::Static(f) => f.support_bounds(),Self::Swept(f) => f.support_bounds() }
    }
    fn combine(self,other: Self,word: BodyWord) -> Result<Self,crate::interval::Error> {
        Ok(match (self,other) {
            (Self::Static(a),Self::Static(b)) => Self::Static(match word {
                BodyWord::Union => a.union(b)?,
                BodyWord::Cut => a.difference(b)?,
                _ => a.intersection(b)?,
            }),
            (a,b) => {
                let (a,b) = (a.material(),b.material());
                Self::Swept(match word {
                    BodyWord::Union => a.union(b)?,
                    BodyWord::Cut => a.difference(b)?,
                    _ => a.intersection(b)?,
                })
            }
        })
    }
}

/// How near its curve a profile's chord passes, a share of the profile's reach.
pub const CHORD_SLACK: f64 = 1e-7;

/// A curve from `a` to `b` as chords whose middles and quarters lie within `tol` of it (a cubic
/// bends through its middle symmetrically, so the quarters are asked too), from 32 pieces.
fn within(at: &dyn Fn(f64) -> (f64,f64),a: f64,b: f64,tol: f64) -> Vec<(f64,f64)> {
    let off = |p: (f64,f64),q: (f64,f64),m: (f64,f64)| {
        let (dx,dy) = (q.0-p.0,q.1-p.1);
        let l = dx.dhypot(dy);
        if l > 0. { ((m.0-p.0)*dy-(m.1-p.1)*dx).abs()/l } else { (m.0-p.0).dhypot(m.1-p.1) }
    };
    let mut out = vec![at(a)];
    let mut stack: Vec<(f64,f64,u32)> = (0..32).rev().map(|k| (a+(b-a)*k as f64/32.,a+(b-a)*(k+1) as f64/32.,0)).collect();
    while let Some((x,z,depth)) = stack.pop() {
        let (p,q) = (at(x),at(z));
        let strays = [0.25,0.5,0.75].iter().any(|&f| off(p,q,at(x+(z-x)*f)) > tol);
        if depth < 30 && strays { let m = (x+z)/2.; stack.push((m,z,depth+1)); stack.push((x,m,depth+1)); }
        else { out.push(q); }
    }
    out
}

/// A planar face's basis and its loops as exact lines, arcs and circles in the
/// plane's own view coordinates: the same reading the faceted kernel tessellates
/// from, without the tessellation. The outer loop comes first, then each hole.
/// A spline or a stretch of a curve has no closed form here and enters as chords
/// within `CHORD_SLACK` of the loop's size of it, its ends the exact points its
/// neighbours share: the field is exact for those chords (the conversion from the
/// solved curve is not certified, as a solved line's is not).
fn face_loops(sk: &Sketch,face: usize) -> Result<(Basis,Vec<Vec<Edge>>),String> {
    face_loops_within(sk,face).map(|(b,loops,_)| (b,loops))
}

/// `face_loops`, and how far its curves may stand off their chords: nothing where every edge has a
/// closed form.
fn face_loops_within(sk: &Sketch,face: usize) -> Result<(Basis,Vec<Vec<Edge>>,f64),String> {
    let f = sk.faces.get(face).ok_or("no such face")?;
    let basis = match f.plane {
        Some(p) => {
            sk.frames.get(p as usize).ok_or("no such plane")?;
            sk.basis(p as usize)
        }
        None => Basis::page(),
    };
    let at = |q: (f64,f64)| [q.0,q.1];
    let view = |i: u32| at(sk.point_xy(i as usize));
    // how near its curve a chord must pass: a share of the whole face's reach
    let reach = f.boundaries().flat_map(|(edges,_)| edges.iter().flat_map(|&e| sk.children(e)))
        .filter(|c| c.kind == EntKind::Point).map(|c| { let q = view(c.idx); q[0].abs().max(q[1].abs()) })
        .fold(0_f64,f64::max);
    let slack = CHORD_SLACK*(1.+reach);
    let chords = |pts: Vec<(f64,f64)>,ends: [u32;2]| -> Vec<Edge> {
        let mut pts: Vec<[f64;2]> = pts.into_iter().map(at).collect();
        let n = pts.len();
        if n >= 2 { pts[0] = view(ends[0]); pts[n-1] = view(ends[1]); }
        pts.windows(2).map(|w| Edge::Line {a:w[0],b:w[1],axis:false}).collect()
    };
    let loops = f.boundaries().map(|(edges,_)| edges.iter().map(|e| Ok(match e.kind {
        EntKind::Spline => {
            let sp = &sk.splines[e.i()];
            let (a,b) = crate::curve::domain(sk,e.i());
            return Ok(chords(within(&|t| crate::curve::point_at(sk,e.i(),t),a,b,slack),[sp.ctrl[0],*sp.ctrl.last().unwrap()]))
        }
        EntKind::Curve => {
            let pts: Vec<(f64,f64)> = sk.curve_polyline_within(e.i(),slack).into_iter().map(|(_,q)| q).collect();
            let Some(ends) = sk.curve_ends(e.i()) else {
                // a closed curve is a whole loop: its chords end where they began
                if !sk.curve_closed(e.i()) { return Err("material fields read a curve only where a face trims it, or whole where it closes".into()) }
                let mut pts: Vec<[f64;2]> = pts.into_iter().map(at).collect();
                if let Some(&first) = pts.first() { *pts.last_mut().unwrap() = first; }
                return Ok(pts.windows(2).map(|w| Edge::Line {a:w[0],b:w[1],axis:false}).collect())
            };
            return Ok(chords(pts,[ends.0,ends.1]))
        }
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            vec![Edge::Line {a:view(l.p1),b:view(l.p2),axis:false}]
        }
        EntKind::Arc => {
            let arc = &sk.arcs[e.i()];
            let center = view(arc.center);
            let ends = [view(arc.start),view(arc.end)];
            let angle = |p: [f64;2]| (p[1]-center[1]).datan2(p[0]-center[0]);
            let start = angle(ends[0]);
            // An arc runs counter-clockwise from its start to its end.
            let mut sweep = angle(ends[1])-start;
            while sweep <= 0. { sweep += TAU; }
            let radius = (ends[0][0]-center[0]).dhypot(ends[0][1]-center[1]);
            vec![Edge::Arc {center,radius,start,sweep,ends}]
        }
        EntKind::Circle => {
            let c = &sk.circles[e.i()];
            let center = view(c.center);
            let radius = sk.params[c.radius as usize].value.abs();
            vec![Edge::Arc {center,radius,start:0.,sweep:TAU,ends:[[center[0]+radius,center[1]];2]}]
        }
        _ => return Err("material fields read planar lines, arcs, circles, splines and stretches of curves \
            as profile edges".to_string()),
    })).collect::<Result<Vec<Vec<Edge>>,String>>().map(|l| l.concat())).collect::<Result<Vec<_>,_>>()?;
    let chorded = f.boundaries().any(|(edges,_)| edges.iter().any(|e| matches!(e.kind,EntKind::Spline | EntKind::Curve)));
    Ok((basis,loops,if chorded { slack } else { 0. }))
}

/// **A drawn face read as a set** (#737 P1): its plane, and the field of its region there in the
/// plane's own view coordinates — negative within its loops — with the radius about the plane's
/// origin its material is within, where its construction knows one.
pub(crate) fn section(sk: &Sketch,face: usize) -> Result<(Basis,PlanarField,Option<f64>),String> {
    let (basis,loops) = face_loops(sk,face)?;
    let field = PlanarField::from_loops(&loops,0.)?;
    let reach = field.reach();
    Ok((basis,field,reach))
}

/// How far past its chords a drawn face may reach (`face_loops_within`), which `section_span` reads.
pub(crate) fn section_slack(sk: &Sketch,face: usize) -> f64 { face_loops_within(sk,face).map_or(0.,|(_,_,slack)| slack) }

/// **How far a drawn face reaches along each of `ways`** from `from`: the least and the greatest of
/// `way · (x − from)` over its loops' edges (`face_loops`, `Edge::bounds_along`), read once for
/// them all.  Its material lies within the convex hull of its boundary, so between them.
pub(crate) fn section_span<const N: usize>(sk: &Sketch,face: usize,from: [f64;3],
    ways: [[f64;3];N]) -> Result<[[f64;2];N],String> {
    let (b,loops) = face_loops(sk,face)?;
    if loops.iter().all(|l| l.is_empty()) {
        return Err("a face with no edge reaches nowhere".into());
    }
    Ok(ways.map(|w| {
        let at = crate::space::dot(crate::space::sub(b.o,from),w);
        let n = [crate::space::dot(b.u,w),crate::space::dot(b.v,w)];
        loops.iter().flatten().map(|e| e.bounds_along(n))
            .fold([f64::INFINITY,f64::NEG_INFINITY],|s,e| [s[0].min(at+e[0]),s[1].max(at+e[1])])
    }))
}

fn extruded(sk: &Sketch,face: usize,range: [f64;2],draft: f64) -> Result<ExtrudedField,String> {
    let (basis,loops) = face_loops(sk,face)?;
    let field = ExtrudedField::new(PlanarField::from_loops(&loops,0.)?,basis.o,basis.u,basis.v,range)
        .map_err(|e| format!("material field: {e:?}"))?;
    // a loop the profile's field moves as a draft does is read so, exactly; any other by its
    // sections (#607)
    match draft != 0. && PlanarField::draftable(&loops,0.).is_err() {
        true => field.drafted_sections(&loops,draft),
        false => Ok(field.drafted(draft)),
    }
}

/// The ordinates a prism through everything (#737) spans along its section's normal: across the
/// supports of the material of every body it is applied to, each read from where that use puts the
/// section (`document::through_span`).  A source that holds `nowhere` — what a round fills at an
/// edge it only cuts — spans nothing, as the exact recipe's walk leaves it out (#904 B7).
/// Refused where any other has no bounded support, or nothing is applied to.
fn through_range(sk: &Sketch,tool: usize,basis: &Basis,nowhere: &dyn Fn(u32) -> bool,
                 support: &dyn Fn(u32) -> Result<Option<V>,crate::interval::Error>)
    -> Result<[f64;2],String> {
    let bounds = |sources: &[u32]| -> Result<crate::solid::Box3,String> {
        let mut corners = Vec::new();
        for &o in sources {
            if nowhere(o) { continue; }
            let b = support(o).map_err(|e| format!("material field: {e:?}"))?
                .ok_or("a through extent needs every material source bounded")?;
            corners.extend([b.map(|x| x.bounds()[0]),b.map(|x| x.bounds()[1])]);
        }
        Ok(crate::solid::Box3::of(corners))
    };
    let (a,b) = crate::solid::document::through_span(sk,tool,basis.o,basis.normal(),bounds)?
        .ok_or("a through extent needs a material source")?;
    Ok([a,b])
}

/// **An operand built exactly is read by its own boundary** (#419): a body some of whose terms
/// read its faces (the stratum's late ones, `faces::stratum`: a round), with neither a sweep nor a
/// region only the field builds among what it reads (`solid::has_sweep`), that this kernel builds
/// (`Sketch::exact_solid`).  Its terms composed read a sheet of nothing where a round's cut lies on
/// the face it rounds; its boundary has none.  Anything else, or one refused, is composed of its
/// terms.  Who reads it is `read`'s to judge: never the solid read, nor a sweep's source.
fn built(sk: &Sketch,i: usize) -> Option<BuiltField> {
    let SolidDef::Body {on,through,..} = &sk.solids[i].def else { return None };
    sk.caches.built.get_or(i,crate::solid::MemoKey::of(sk,i),|| {
        let [_,_,on_late,through_late] = crate::solid::faces::stratum(sk,i,on.iter().copied(),through.iter().copied());
        if on_late.is_empty() && through_late.is_empty() || crate::solid::has_sweep(sk,i) { return None }
        sk.exact_preimage(i).ok().filter(|e| BuiltField::closed(e)).and_then(|e| BuiltField::new(&e).ok())
    })
}

/// Solid `i` — `what`, in a refusal — as the signed distance from its own exact boundary, or why it is
/// none: a face lies on a surface no distance is proved from.
fn boundary_field(sk: &Sketch,i: usize,what: &str) -> Result<Snapshot,String> {
    let e = sk.exact_preimage(i)?;
    let f = BuiltField::new(&e).map_err(|m| format!("{what} {m}, and is read as no material field"))?;
    Ok(Snapshot::Static(f.into()))
}

/// `f`, solid `o`'s field where its preimage stands, as the mirrored instance `o` is of publishes it
/// (`Sketch::mirror_plane`).
fn image(sk: &Sketch,o: usize,f: Snapshot) -> Result<Snapshot,String> {
    let (at,normal) = sk.mirror_plane(o).ok_or_else(|| format!("`{}`: its mirror's plane is not there",sk.solid_name(o)))?;
    MotionBounds::mirror(at,normal).and_then(|pose| f.posed(pose)).map_err(|e| format!("material field: {e:?}"))
}

/// Solid `o`'s field as solid `by` reads it: reflected where `o` is a mirrored instance's and `by`
/// none of its (`Sketch::reads_reflected`, #1835).
fn read_by(sk: &Sketch,by: usize,o: usize,axis_tolerance: f64) -> Result<Snapshot,String> {
    let f = read(sk,o,axis_tolerance,&Default::default())?;
    if sk.reads_reflected(o,by) { image(sk,o,f) } else { Ok(f) }
}

// Preserve static subgraphs as SpatialFields and promote only where a sweep
// appears. Both public readers share dependency ordering, naming and refusals.
// The swept solids `left_out` (and their placed copies) are no term of a body: the field of what
// the other cuts leave, as a body mixing a closed sweep with sheets judges its sheets' cells by
// before the closed sweep is cut (`brep::sweep::planned`).
fn read(sk: &Sketch,solid: usize,axis_tolerance: f64,left_out: &std::collections::BTreeSet<usize>) -> Result<Snapshot,String> {
    crate::solid::validate(sk,solid)?;
    let mut done: BTreeMap<usize,Snapshot> = BTreeMap::new();
    // the regions that hold nowhere (#183: a round over faces that never meet), no term of a body
    let mut empty: std::collections::BTreeSet<usize> = Default::default();
    // the sources of the sweeps met, which a sweep reads box by box over its roll: never whole
    let mut swept: std::collections::BTreeSet<usize> = Default::default();
    let mut pending = vec![(solid,false)];
    while let Some((i,ready)) = pending.pop() {
        if done.contains_key(&i) { continue; }
        let s = &sk.solids[i];
        if !ready {
            if let SolidDef::Swept {source,..} = s.def { swept.insert(source as usize); }
            // an operand built exactly, read whole: none of its terms is read
            if i != solid && !swept.contains(&i) {
                if let Some(f) = built(sk,i) { done.insert(i,Snapshot::Static(f.into())); continue; }
            }
            pending.push((i,true));
            let operands = crate::solid::document::evaluation_operands(sk,i)?;
            pending.extend(operands.into_iter().rev().map(|o| (o as usize,false)));
            continue;
        }
        let field = (|| {
            // an operand a mirrored instance made, read from outside it, is its image (#1835)
            let mut images: BTreeMap<u32,Snapshot> = BTreeMap::new();
            for o in crate::solid::document::evaluation_operands(sk,i)? {
                if sk.reads_reflected(o as usize,i) { images.insert(o,image(sk,o as usize,done[&(o as usize)].clone())?); }
            }
            let get = |i: u32| images.get(&i).unwrap_or_else(|| &done[&(i as usize)]).clone();
            let error = |e| format!("material field: {e:?}");
            Ok(match &s.def {
                // a region whose terms share no axis, read point by point (§6.21), whatever exact
                // construction builds it (`region::Route`); else its meridian turned
                SolidDef::Region {..} => match crate::solid::region::form(sk,i)? {
                    crate::solid::region::Form::General(f) => {
                        if f.is_empty() { empty.insert(i); }
                        Snapshot::Static(f.into())
                    }
                    crate::solid::region::Form::Meridian(_) =>
                        Snapshot::Static(RevolvedRegion::read(sk,i,axis_tolerance)?.field()?.into()),
                    crate::solid::region::Form::Sheet(_) => return Err(format!("`{}`: a developable \
                        panel's band is built from its rulings, not read as a material field",
                        sk.solid_name(i))),
                    // the inside of a closed shell (#953): its own exact boundary, read whole
                    crate::solid::region::Form::Enclosed(_) => {
                        let e = sk.exact_preimage(i)?;
                        let f = BuiltField::new(&e).map_err(|m| format!("`{}`: its sewn boundary {m}, \
                            and is read as no material field", sk.solid_name(i)))?;
                        Snapshot::Static(f.into())
                    }
                },
                SolidDef::Revolve {..} =>
                    Snapshot::Static(RevolvedRegion::read(sk,i,axis_tolerance)?.spatial()?),
                SolidDef::Prism {face,from,to,draft} => Snapshot::Static(extruded(sk,*face as usize,
                    [from.value,to.value],draft.as_ref().map_or(0.,|d| d.value))?.into()),
                SolidDef::Through {face} => {
                    let (basis,_) = face_loops(sk,*face as usize)?;
                    // (one `left_out` is material still, whose extent the profile spans)
                    let nowhere = |o: u32| empty.contains(&(o as usize)) && !left_out.contains(&(o as usize));
                    let range = through_range(sk,i,&basis,&nowhere,&|o| get(o).support_bounds())?;
                    Snapshot::Static(extruded(sk,*face as usize,range,0.)?.into())
                }
                SolidDef::Placed {source,motion,at} => get(*source)
                    .transformed(&Family::read(sk,*motion as usize)?,at.value).map_err(error)?,
                SolidDef::Mirrored {source,axis} => get(*source).reflected(*axis).map_err(error)?,
                SolidDef::Swept {source,motion,..} => {
                    let [from,to] = crate::solid::roll::interval(sk,i)?;
                    Snapshot::Swept(SweptField::new(get(*source).tool()?,
                        Family::read(sk,*motion as usize)?,I::new(from,to).map_err(error)?).into())
                }
                SolidDef::Body {stock,on,through,bound} => {
                    let mut body = get(*stock);
                    // **the stratum** (#183 F6): a term reading this body's faces acts on the body
                    // as its other terms make it — a round's fill after the cut whose edge it
                    // fills — so those are applied last, fills then cuts
                    let kept = |i: &u32| !empty.contains(&(*i as usize));
                    let [on,through,on_late,through_late] = crate::solid::faces::stratum(sk,i,
                        on.iter().copied().filter(kept),through.iter().copied().filter(kept));
                    for &i in &on { body = body.combine(get(i),BodyWord::Union).map_err(error)?; }
                    // Everything that cuts is one union, subtracted once: the same field as the
                    // cuts taken away in turn, max(max(s, -a), -b) being max(s, -min(a, b)), with
                    // the leaves in the same order; but the union keeps an indexed cut's copies
                    // together, where a mesher's query asks only those near it (`Spread`), and
                    // is folded in pairs, so a gear's forty-eight copies stand six unions deep.
                    let union = |ids: &[u32]| -> Result<Option<Snapshot>,String> {
                        let mut parts: Vec<Snapshot> = ids.iter().map(|&i| get(i)).collect();
                        while parts.len() > 1 {
                            let mut paired = Vec::with_capacity(parts.len().div_ceil(2));
                            let mut it = parts.into_iter();
                            while let Some(a) = it.next() {
                                paired.push(match it.next() { Some(b) => a.combine(b,BodyWord::Union).map_err(error)?, None => a });
                            }
                            parts = paired;
                        }
                        Ok(parts.pop())
                    };
                    if let Some(cut) = union(&through)? { body = body.combine(cut,BodyWord::Cut).map_err(error)?; }
                    for &i in bound { body = body.combine(get(i),BodyWord::Common).map_err(error)?; }
                    // the stratum's readers as the cuts are, one union each, so a body rounded all
                    // over stands no deeper than its terms' logarithm
                    if let Some(fill) = union(&on_late)? { body = body.combine(fill,BodyWord::Union).map_err(error)?; }
                    if let Some(cut) = union(&through_late)? { body = body.combine(cut,BodyWord::Cut).map_err(error)?; }
                    body
                }
                // a body a file gives (#993 stage 2): its own exact boundary, read whole where
                // the nearest point of every face's surface is a closed form; else refused, never
                // a field of some other solid
                SolidDef::Given(..) => boundary_field(sk,i,"the body its file gives")?,
                // a face family (#243): what its section sweeps, read whole as the shell it is
                // built as, where every wall of it is one of those surfaces too
                SolidDef::Family {..} => boundary_field(sk,i,"the face family")?,
                SolidDef::Empty => return Err(crate::model::EMPTY.into()),
            })
        })().map_err(|e: String| format!("`{}`: {e}",s.name))?;
        if left_out.contains(&i) || matches!(s.def,SolidDef::Placed {source,..} | SolidDef::Mirrored {source,..} if empty.contains(&(source as usize))) { empty.insert(i); }
        done.insert(i,field);
    }
    Ok(done.remove(&solid).unwrap())
}

impl SpatialField {
    /// Read prisms and revolutions (whole or over part of a turn) over analytic profile loops, their Boolean
    /// compositions and fixed motion instances. Unsupported sources fail rather
    /// than substituting a faceted shape. Values use the model's length units.
    pub fn read(sk: &Sketch,solid: usize,axis_tolerance: f64) -> Result<Self,String> {
        read(sk,solid,axis_tolerance,&Default::default())?.static_field()
    }
    /// `read`, solid `solid` as solid `by` reads it (`Sketch::reads_reflected`).
    pub(crate) fn read_by(sk: &Sketch,by: usize,solid: usize,axis_tolerance: f64) -> Result<Self,String> {
        read_by(sk,by,solid,axis_tolerance)?.static_field()
    }
}

impl MaterialField {
    /// The solid of `terms` as body `by` reads them, each put on, cut from or met with what the
    /// terms before it make: a static field, read as one, where every term is static, and swept only where one is swept (a
    /// ball's tube, which is static material to every sweep beside it: `admission::static_remainder`).
    pub(crate) fn of_terms(sk: &Sketch,by: usize,stock: usize,terms: &[(usize,BodyWord)],axis_tolerance: f64) -> Result<Self,String> {
        let one = |i: usize| read_by(sk,by,i,axis_tolerance);
        let mut body = one(stock)?;
        for &(i,word) in terms { body = body.combine(one(i)?,word).map_err(|e| format!("{e:?}"))?; }
        Ok(body.material())
    }
    /// Read ordinary static solids, continuous motion sweeps and their placed or
    /// Boolean combinations, a sweep of a sweep among them (`SWEEPS` deep). This owns
    /// one solved snapshot; no query rereads source parameters or samples a mesh.
    pub fn read(sk: &Sketch,solid: usize,axis_tolerance: f64) -> Result<Self,String> {
        Ok(read(sk,solid,axis_tolerance,&Default::default())?.material())
    }
    /// `read`, of the solid as it is published: a mirrored instance's reflected, which `read` reads
    /// where its preimage stands (#1835).  What a written file, standing where the solid does, is
    /// held to.
    pub fn published(sk: &Sketch,solid: usize,axis_tolerance: f64) -> Result<Self,String> {
        let f = read(sk,solid,axis_tolerance,&Default::default())?;
        let mirrored = sk.solids[solid].binding.as_ref().is_some_and(|b| b.mirror.is_some());
        Ok(if mirrored { image(sk,solid,f)? } else { f }.material())
    }
    /// `read`, the swept solids `left_out` and their placed copies taken out of every body's terms.
    pub fn read_less(sk: &Sketch,solid: usize,axis_tolerance: f64,left_out: &std::collections::BTreeSet<usize>) -> Result<Self,String> {
        Ok(read(sk,solid,axis_tolerance,left_out)?.material())
    }
}

impl SweptField {
    /// Sweep an ordinary source solid continuously under a named model motion.
    /// Roll bounds are radians. Evaluator budgets remain separate from geometry.
    pub fn read(sk: &Sketch,source: usize,motion: usize,domain: I,axis_tolerance: f64)
        -> Result<Self,String> {
        Ok(Self::new(read(sk,source,axis_tolerance,&Default::default())?.tool()?,Family::read(sk,motion)?,domain))
    }
}
