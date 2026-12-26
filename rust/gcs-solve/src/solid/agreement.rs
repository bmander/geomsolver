//! Whether a triangle mesh of a solid agrees with the solid's own material field: a point a
//! little inside each sampled triangle must not be exterior by the field, nor one a little
//! outside be material. This is the check that found the traced-sheet arrangement wrong on a
//! fifth to a third of its surface while its volume and its closed shell passed, so it is the
//! acceptance of every swept export (docs/generating-sweeps.md, Acceptance). It is sampled,
//! and a probe the field cannot decide is counted apart and never taken as agreement.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::MaterialEvaluator;
use crate::interval::{Interval,minimum::{self,Stop}};
use crate::space::{sub,cross,dot,norm};
use std::collections::BTreeMap;

type V = [f64;3];

#[derive(Clone,Copy,Debug)]
pub struct Options {
    /// How far off each triangle, along its normal, a probe stands (model units).
    pub offset: f64,
    /// How far past zero the field at the triangle's own centroid must read, on the side the
    /// disagreeing probe found, for the disagreement to stand. A triangle lying on the true
    /// boundary has its centroid within its chordal deviation of zero, so a probe beside it that
    /// disagrees has passed through another face (beside an edge, across a thin wall); a
    /// triangle standing off the boundary has its centroid on the wrong side itself. Keep it
    /// above the mesh's chordal deviation, or faceting reads as a fault.
    pub confirm: f64,
    /// Triangles probed at most.
    pub triangles: usize,
    /// Choose them by area, stratified over the surface, so each probe answers for an equal
    /// share of it; by count, a patch of microscopic triangles draws probes out of all
    /// proportion to the surface it is. By index when false.
    pub by_area: bool,
    pub value_tolerance: f64,
    pub max_evaluations: usize,
}

impl Default for Options {
    fn default() -> Self { Options {offset:0.1,confirm:0.025,triangles:1000,by_area:true,value_tolerance:0.02,max_evaluations:20000} }
}

/// A probe the field decides the other way from the mesh.
#[derive(Clone,Copy,Debug)]
pub struct Disagreement {
    pub point: V,
    /// Which side of the mesh the probe stands on.
    pub inside_mesh: bool,
    pub field: [f64;2],
}

#[derive(Clone,Debug,Default)]
pub struct Agreement {
    pub triangles: usize,
    pub probed_triangles: usize,
    pub probes: usize,
    /// Probes whose field enclosure contains zero: the field could not say.
    pub unresolved: usize,
    /// Disagreements whose triangle's centroid reads on the boundary: a probe through another face.
    pub withdrawn: usize,
    pub disagreements: Vec<Disagreement>,
}

impl Agreement {
    pub fn agrees(&self) -> bool { self.disagreements.is_empty() }
}

/// Probe `triangles` over `vertices` against `material`, both in the same units, the triangles
/// wound outward.
pub fn of_triangles(vertices: &[V],triangles: &[[u32;3]],material: &mut MaterialEvaluator,options: &Options)
    -> Result<Agreement,String> {
    of_triangles_observed(vertices,triangles,material,options,&mut |_| {})
}

/// The same, telling `observe` the report so far after every triangle probed, for a caller
/// that shows progress; the core itself prints nothing.
pub fn of_triangles_observed(vertices: &[V],triangles: &[[u32;3]],material: &mut MaterialEvaluator,options: &Options,
    observe: &mut dyn FnMut(&Agreement)) -> Result<Agreement,String> {
    let mut report = Agreement {triangles:triangles.len(),..Default::default()};
    for t in sample(vertices,triangles,options) {
        observe(&report);
        report.add(probe(vertices,t,material,options)?);
    }
    Ok(report)
}

/// The same report, the triangles probed on every core, each thread reading `field` through an
/// evaluator of its own (poses cached `cache` a sweep): what an evaluator has cached changes how
/// fast it answers, never what, so the report is the one a single evaluator gives.
pub fn of_triangles_parallel(vertices: &[V],triangles: &[[u32;3]],field: &super::MaterialField,cache: usize,options: &Options)
    -> Result<Agreement,String> {
    let chosen = sample(vertices,triangles,options);
    let outcomes = crate::par::indices_with(chosen.len(),|| field.evaluator(cache),
        |material,i| probe(vertices,chosen[i],material,options));
    let mut report = Agreement {triangles:triangles.len(),..Default::default()};
    for outcome in outcomes { report.add(outcome?); }
    Ok(report)
}

/// **The gate** an exact construction of a solid stands by (the lowering table's, a region built
/// as the common of its terms, a ball's tube): it stands only where the solid's own `field`
/// agrees with its boundary `b` — every probe a little inside it material by the field, every one
/// a little outside not, sampled by area — probed a five-hundredth of `b`'s size either side, so
/// meshed no coarser than a twentieth of that.  `back`, where `b` is built in millimetres (`mm` of
/// them a model unit), brings the mesh's points into the field's units; `what` says what
/// disagrees, in the refusal.
pub fn gate(field: &super::MaterialField,b: &crate::brep::topo::Brep,back: Option<(&dyn Fn(V) -> V,f64)>,
    what: &str) -> Result<(),String> {
    gate_meshed(field,b,&gate_mesh(b)?,back,what)
}

/// `gate` of the recipe node `node`, written about the world's origin in model units
/// (`Writer::world(1.0)`), against solid `solid`'s own field: the gate an exact construction of a
/// region stands by (`bounded`, `carried`).
pub fn gate_node(sk: &crate::model::Sketch,solid: usize,node: &crate::brep::recipe::Node) -> Result<(),String> {
    let brep = crate::brep::recipe::node(node,&Default::default())?;
    let field = super::MaterialField::read(sk,solid,super::cad::AXIS_TOLERANCE)?;
    gate(&field,&brep,None,"its exact construction disagrees with the field")
}

/// `gate` of a recipe node built over a body's boundary as its faces read it (`faces`, read under
/// the id `source`): `node` written about that boundary's origin in its millimetres, against solid
/// `solid`'s own field — the gate a body grown or shelled by the kernel's offsets stands by.
pub fn gate_over(sk: &crate::model::Sketch,solid: usize,faces: &super::faces::BodyFaces,source: i64,
    node: impl FnOnce(&crate::brep::recipe::Writer) -> crate::brep::recipe::Node) -> Result<(),String> {
    let (b,mm,origin) = faces.brep();
    let w = crate::brep::recipe::Writer::about(mm,origin.map(|x| x*mm));
    let built = std::collections::BTreeMap::from([(source,b.clone())]);
    let brep = crate::brep::recipe::node(&node(&w),&built)?;
    let field = super::MaterialField::read(sk,solid,super::cad::AXIS_TOLERANCE)?;
    let back = |p: V| faces.back(p);
    gate(&field,&brep,Some((&back,mm)),"its exact construction disagrees with the field")
}

/// `b` meshed as `gate` probes it: no coarser than a twentieth of the probes' offset.
pub fn gate_mesh(b: &crate::brep::topo::Brep) -> Result<crate::brep::mesh::Mesh,String> {
    let size = b.size().max(f64::MIN_POSITIVE);
    crate::brep::mesh::mesh(b,2e-3*size/20.0,crate::brep::export::ANGULAR).map_err(String::from)
}

/// `gate` over `b` already meshed (`gate_mesh`): what a construction gated for several solids
/// meshes once.
pub fn gate_meshed(field: &super::MaterialField,b: &crate::brep::topo::Brep,m: &crate::brep::mesh::Mesh,
    back: Option<(&dyn Fn(V) -> V,f64)>,what: &str) -> Result<(),String> {
    let mut offset = 2e-3*b.size().max(f64::MIN_POSITIVE);
    let moved: Vec<V>;
    let pts = match back {
        Some((back,mm)) => {
            moved = m.pts.iter().map(|&p| back(p)).collect();
            offset /= mm;
            &moved
        }
        None => &m.pts,
    };
    let options = Options {offset,confirm:offset/4.0,value_tolerance:offset/5.0,triangles:400,..Default::default()};
    let report = of_triangles_parallel(pts,&m.tris,field,1,&options)?;
    match report.disagreements.first() {
        None => Ok(()),
        Some(d) => Err(format!("{what} at [{:.6}, {:.6}, {:.6}] ({} of {} probes)",d.point[0],d.point[1],d.point[2],
            report.disagreements.len(),report.probes)),
    }
}

/// An indexed body's turn: the line it turns about (a point and a unit direction) and how many
/// turns by a pitch make the whole, as the body's construction read it off its placements.
#[derive(Clone,Copy,Debug)]
pub struct Indexed { pub origin: V,pub axis: V,pub count: usize }

/// How the probes of an indexed body were read (`of_triangles_indexed`).
#[derive(Clone,Debug,Default)]
pub struct Folding {
    /// Whether the field read alike under the turn at every point it was checked at; when not,
    /// every probe read the whole field where it stands.
    pub alike: bool,
    /// The cut operands, and those kept for the sector every probe is turned into.
    pub operands: usize,
    pub kept: usize,
    /// The boxes covering that sector, over which each operand left out was proved positive.
    pub cells: usize,
    /// Probes read with the whole field where they stand, being outside those boxes.
    pub whole: usize,
}

/// The side of the grid of boxes the turned probes are read in, in boxes across the body's support.
const COVER: usize = 96;
/// The evaluations a proof that an operand is positive over a box may take: an operand that reaches
/// the box is never proved so, and one not proved within them is kept.
const PROOF_EVALUATIONS: usize = 400;
/// Points the field is compared at with their turns, to take it as indexed.
const ALIKE_SAMPLES: usize = 16;

/// `of_triangles_parallel` for an indexed body: each probe turned by whole pitches into one sector
/// and read there, by the field with the cut operands left out that are proved positive over the box
/// of a grid it is in (`Sector`). The triangles probed, and each probe's point, are
/// `of_triangles_parallel`'s; where the field does not read alike under the turn, every probe reads
/// the whole field where it stands.
pub fn of_triangles_indexed(vertices: &[V],triangles: &[[u32;3]],field: &super::MaterialField,indexed: Indexed,cache: usize,
    options: &Options) -> Result<(Agreement,Folding),String> {
    let chosen = sample(vertices,triangles,options);
    let points: Vec<V> = chosen.iter().flat_map(|t| probe_points(vertices,t,options)).collect();
    let Some(sector) = Sector::new(field,indexed,&points,cache,options)? else {
        return of_triangles_parallel(vertices,triangles,field,cache,options).map(|a| (a,Folding::default()));
    };
    let clock = crate::clock::Instant::now();
    let outcomes = crate::par::indices_with(chosen.len(),|| sector.state(),|state,i| {
        let before = state.whole;
        let probed = probe_with(vertices,chosen[i],options,&mut |p,stop,tolerance| sector.read(state,p,stop,tolerance));
        probed.map(|p| (p,state.whole-before))
    });
    if std::env::var_os("SOLVENT_AGREEMENT_TIMES").is_some() { eprintln!("agreement: probed in {:?}",clock.elapsed()); }
    let mut report = Agreement {triangles:triangles.len(),..Default::default()};
    let mut folding = sector.folding.clone();
    for outcome in outcomes { let (p,whole) = outcome?; report.add(p); folding.whole += whole; }
    Ok((report,folding))
}

/// An indexed body's field read in one sector (`of_triangles_indexed`): a point turned by whole
/// pitches into the sector about angle zero, and read there by the field with the cut operands left
/// out (`MaterialField::without_cuts`) that are proved positive over the box of a grid over the
/// support the turned point is in — each box its own set, boxes with one set sharing a field. A turned
/// point reads what it would where it stands only where the field is alike under the turn, which is
/// checked first at points spread over the body's support and at their turns (a reading, sampled):
/// where it is not, there is no `Sector`. An operand left out that is positive over the box a point
/// is in changes no verdict — the field left is the same wherever the operand is positive, and
/// nowhere higher — so a point in no box of the grid reads the whole field where it stands.
pub struct Sector {
    field: super::MaterialField,
    cache: usize,
    max_evaluations: usize,
    origin: V,axis: V,e1: V,e2: V,pitch: f64,
    lo: V,step: V,
    /// Each box the points given were in, the set of operands kept there, and each set's field.
    boxes: BTreeMap<[usize;3],usize>,
    fields: Vec<super::MaterialField>,
    pub folding: Folding,
}

/// One thread's evaluators for a `Sector`, and how many points it read where they stand.
pub struct SectorState { sets: BTreeMap<usize,MaterialEvaluator>,full: MaterialEvaluator,pub whole: usize }

impl Sector {
    /// The sector the points `points` are read in once turned into it, its boxes the grid's that hold
    /// them; none where the field is not alike under the turn or has no support.
    pub fn new(field: &super::MaterialField,indexed: Indexed,points: &[V],cache: usize,options: &Options) -> Result<Option<Sector>,String> {
        let mut folding = Folding::default();
        let Indexed {origin,axis,count} = indexed;
        let n = norm(axis);
        if count < 2 || !(n > 0.) { return Ok(None); }
        let axis = axis.map(|x| x/n);
        let pitch = std::f64::consts::TAU/count as f64;
        let Some(support) = field.support_bounds().map_err(|e| format!("{e:?}"))? else { return Ok(None) };
        let [lo,hi] = [0,1].map(|k| support.map(|x| x.bounds()[k]));
        let size = crate::space::box_centre_diagonal(&support).1;
        let e1 = { let seed = if axis[0].abs() < 0.6 { [1.,0.,0.] } else { [0.,1.,0.] }; let c = cross(axis,seed); c.map(|x| x/norm(c)) };
        let e2 = cross(axis,e1);
        let pad = options.offset*2.;
        let (lo,hi): (V,V) = (std::array::from_fn(|k| lo[k]-pad),std::array::from_fn(|k| hi[k]+pad));
        let step: V = std::array::from_fn(|k| (hi[k]-lo[k])/COVER as f64);
        let mut sector = Sector {field:field.clone(),cache,max_evaluations:options.max_evaluations,origin,axis,e1,e2,pitch,lo,step,
            boxes:BTreeMap::new(),fields:Vec::new(),folding:Folding::default()};
        // the field alike under the turn
        let mut rng = crate::rng::Rng::new(0xf01d);
        let alike = (0..ALIKE_SAMPLES).all(|s| {
            let p: V = std::array::from_fn(|k| rng.uniform(lo[k],hi[k]));
            let k = 1+(s as i64)%(count as i64-1);
            let (a,b) = (field.reading(p).value,field.reading(sector.turn(p,k)).value);
            (a-b).abs() <= 1e-9*size.max(1.)
        });
        if !alike { return Ok(None); }
        folding.alike = true;
        let clock = crate::clock::Instant::now();
        let mut cells: Vec<[usize;3]> = Vec::new();
        for &p in points { if let Some(c) = sector.cell(sector.fold(p)) { if !cells.contains(&c) { cells.push(c); } } }
        folding.cells = cells.len();
        let boxed = |c: [usize;3]| -> Result<[Interval;3],String> {
            let mut out = [Interval::ZERO;3];
            for k in 0..3 {
                let a = lo[k]+step[k]*c[k] as f64;
                out[k] = Interval::new(a,a+step[k]).map_err(|e| format!("{e:?}"))?;
            }
            Ok(out)
        };
        let operands = field.cut_operands();
        folding.operands = operands.len();
        // an operand kept in a box unless proved positive over it, every operand and box on every core
        let pairs: Vec<(usize,usize)> = (0..cells.len()).flat_map(|c| (0..operands.len()).map(move |o| (c,o))).collect();
        let keep = crate::par::indices_with(pairs.len(),|| BTreeMap::<usize,MaterialEvaluator>::new(),|evaluators,i| -> Result<bool,String> {
            let (c,o) = pairs[i];
            let material = evaluators.entry(o).or_insert_with(|| operands[o].evaluator(cache));
            let bounds = material.query(boxed(cells[c])?,Stop::Outside(Interval::ZERO),
                minimum::Options {value_tolerance:options.value_tolerance,max_evaluations:PROOF_EVALUATIONS},None)
                .map_err(|e| format!("{e:?}"))?;
            Ok(!(bounds.value.bounds()[0] > 0.))
        }).into_iter().collect::<Result<Vec<bool>,String>>()?;
        // one field for each set of operands kept, and the set of each box
        let mut sets: Vec<Vec<bool>> = Vec::new();
        for (c,&cell) in cells.iter().enumerate() {
            let kept = keep[c*operands.len()..(c+1)*operands.len()].to_vec();
            let k = match sets.iter().position(|s| *s == kept) { Some(k) => k,None => { sets.push(kept); sets.len()-1 } };
            sector.boxes.insert(cell,k);
        }
        folding.kept = sets.iter().map(|s| s.iter().filter(|k| **k).count()).max().unwrap_or(0);
        sector.fields = sets.iter().map(|kept| {
            let mut next = kept.iter();
            field.without_cuts(&mut |_| *next.next().expect("one answer an operand")).map_err(|e| format!("{e:?}"))
        }).collect::<Result<Vec<_>,String>>()?;
        if std::env::var_os("SOLVENT_AGREEMENT_TIMES").is_some() {
            eprintln!("agreement: {} boxes, {} sets, proved in {:?}",cells.len(),sets.len(),clock.elapsed());
        }
        sector.folding = folding;
        Ok(Some(sector))
    }

    /// `p` turned by `k` pitches about the axis.
    fn turn(&self,p: V,k: i64) -> V {
        crate::envelope::Motion::rotation(self.axis,k as f64*self.pitch,0.).map(|m| {
            let q = m.point(sub(p,self.origin)); std::array::from_fn(|i| q[i]+self.origin[i])
        }).unwrap_or(p)
    }

    /// `p` turned by whole pitches into the sector about angle zero.
    pub fn fold(&self,p: V) -> V {
        let d = sub(p,self.origin);
        let angle = crate::space::dot(d,self.e2).datan2(crate::space::dot(d,self.e1));
        self.turn(p,-(angle/self.pitch).round() as i64)
    }

    /// The box of the grid a point is in, if any.
    fn cell(&self,q: V) -> Option<[usize;3]> {
        let c: [f64;3] = std::array::from_fn(|k| ((q[k]-self.lo[k])/self.step[k]).floor());
        c.iter().all(|&x| x >= 0. && x < COVER as f64).then(|| c.map(|x| x as usize))
    }

    /// A thread's evaluators.
    pub fn state(&self) -> SectorState { SectorState {sets:BTreeMap::new(),full:self.field.evaluator(self.cache),whole:0} }

    /// The field's enclosure at `p`, read turned into the sector where its box has a set, and where
    /// it stands otherwise, each sweep stopping as `stop` says at `tolerance`.
    pub fn read(&self,state: &mut SectorState,p: V,stop: Stop,tolerance: f64) -> Result<[f64;2],String> {
        let q = self.fold(p);
        let set = self.cell(q).and_then(|c| self.boxes.get(&c).copied());
        let (at,evaluator) = match set {
            Some(k) => (q,state.sets.entry(k).or_insert_with(|| self.fields[k].evaluator(self.cache))),
            None => { state.whole += 1; (p,&mut state.full) }
        };
        let bounds = evaluator.query(at.map(|x| Interval::point(x).unwrap()),stop,
            minimum::Options {value_tolerance:tolerance,max_evaluations:self.max_evaluations},None)
            .map_err(|e| format!("{e:?}"))?;
        Ok(bounds.value.bounds())
    }
}

/// Every point `probe_with` may read at a triangle: its centroid and the points off each side.
fn probe_points(vertices: &[V],t: &[u32;3],options: &Options) -> Vec<V> {
    let [a,b,c] = t.map(|i| vertices[i as usize]);
    let n = cross(sub(b,a),sub(c,a));
    let length = norm(n);
    if !(length > 0.) || !length.is_finite() { return Vec::new(); }
    let centroid: V = std::array::from_fn(|k| (a[k]+b[k]+c[k])/3.);
    [0.,-options.offset,options.offset].iter().map(|&d| std::array::from_fn(|k| centroid[k]+d*n[k]/length)).collect()
}

/// What probing one triangle found.
#[derive(Default)]
struct Probed { probed: bool,probes: usize,unresolved: usize,withdrawn: bool,disagreements: Vec<Disagreement> }

impl Agreement {
    fn add(&mut self,p: Probed) {
        self.probed_triangles += usize::from(p.probed);
        self.probes += p.probes; self.unresolved += p.unresolved;
        self.withdrawn += usize::from(p.withdrawn);
        self.disagreements.extend(p.disagreements);
    }
}

/// Probe one triangle: a point `offset` inside it and one outside, and, where one side alone
/// disagrees, its centroid.
fn probe(vertices: &[V],t: &[u32;3],material: &mut MaterialEvaluator,options: &Options) -> Result<Probed,String> {
    probe_with(vertices,t,options,&mut |point,stop,tolerance| {
        // (which side of nothing a region stands on, its terms read no further than settles it)
        let side = matches!(stop,Stop::Outside(band) if band == Interval::ZERO);
        if let Some(bounds) = side.then(|| material.field().side_bounds(point)).flatten() { return Ok(bounds); }
        let bounds = material.query(point.map(|x| Interval::point(x).unwrap()),stop,
            minimum::Options {value_tolerance:tolerance,max_evaluations:options.max_evaluations},None)
            .map_err(|e| format!("{e:?}"))?;
        Ok(bounds.value.bounds())
    })
}

/// `probe`, the field's enclosure at a point read by `read` (the point, the stop, the value tolerance).
fn probe_with(vertices: &[V],t: &[u32;3],options: &Options,read: &mut dyn FnMut(V,Stop,f64) -> Result<[f64;2],String>)
    -> Result<Probed,String> {
    let mut report = Probed::default();
    {
        let [a,b,c] = t.map(|i| vertices[i as usize]);
        let n = cross(sub(b,a),sub(c,a));
        let length = norm(n);
        if !(length > 0.) || !length.is_finite() { return Ok(report); }
        report.probed = true;
        let centroid: V = std::array::from_fn(|k| (a[k]+b[k]+c[k])/3.);
        // A probe asks only a sign, so every swept operand stops once its enclosure leaves
        // zero (a far sweep at once); the centroid asks only whether it lies within `confirm`.
        // Minima and maxima of enclosures each clear of a band are clear of it, so the answer
        // is the one full convergence would give, without refining what cannot change it.
        let mut ask = |distance: f64,stop: Stop,tolerance: f64| -> Result<(V,[f64;2]),String> {
            let point: V = std::array::from_fn(|k| centroid[k]+distance*n[k]/length);
            Ok((point,read(point,stop,tolerance)?))
        };
        let mut found = Vec::new();
        for (distance,inside_mesh) in [(-options.offset,true),(options.offset,false)] {
            let (point,[lo,hi]) = ask(distance,Stop::Outside(Interval::ZERO),options.value_tolerance)?;
            report.probes += 1;
            if lo <= 0. && hi >= 0. { report.unresolved += 1; continue; }
            if (inside_mesh && lo > 0.) || (!inside_mesh && hi < 0.) {
                found.push(Disagreement {point,inside_mesh,field:[lo,hi]});
            }
        }
        // Both sides wrong is the triangle facing the wrong way, and stands whatever its
        // centroid reads. One side wrong stands only if the centroid is off the boundary too;
        // withdrawn only on the field's word, which an enclosure wider than `confirm` does not give.
        if found.len() == 1 {
            let band = Interval::new(-options.confirm,options.confirm).map_err(|e| format!("{e:?}"))?;
            let (_,[c_lo,c_hi]) = ask(0.,Stop::Decided(band),options.confirm/4.)?;
            if c_lo >= -options.confirm && c_hi <= options.confirm { report.withdrawn = true; return Ok(report); }
        }
        report.disagreements.extend(found);
    }
    Ok(report)
}

/// The triangles to probe: stratified by area (the one whose share of the cumulative area
/// holds each of `options.triangles` evenly spaced marks, each at most once), or every n-th.
fn sample<'a>(vertices: &[V],triangles: &'a [[u32;3]],options: &Options) -> Vec<&'a [u32;3]> {
    chosen(vertices,triangles,options).into_iter().map(|i| &triangles[i]).collect()
}

/// `sample`'s choice, as indices into `triangles`.
pub(crate) fn chosen(vertices: &[V],triangles: &[[u32;3]],options: &Options) -> Vec<usize> {
    let wanted = options.triangles.max(1);
    if !options.by_area {
        let step = (triangles.len()/wanted).max(1);
        return (0..triangles.len()).step_by(step).collect();
    }
    let mut cumulative = Vec::with_capacity(triangles.len());
    let mut total = 0.;
    for t in triangles {
        let [a,b,c] = t.map(|i| vertices[i as usize]);
        let area = 0.5*norm(cross(sub(b,a),sub(c,a)));
        if area.is_finite() { total += area; }
        cumulative.push(total);
    }
    if !(total > 0.) { return Vec::new(); }
    let mut chosen: Vec<usize> = (0..wanted).map(|k| {
        let mark = total*(k as f64+0.5)/wanted as f64;
        cumulative.partition_point(|&c| c < mark).min(triangles.len()-1)
    }).collect();
    chosen.dedup();
    chosen
}

/// The triangles of a binary STL, its coordinates divided by `scale` into model units.
pub fn stl_triangles(bytes: &[u8],scale: f64) -> Result<(Vec<V>,Vec<[u32;3]>),String> {
    if bytes.len() < 84 { return Err("an STL shorter than its header".into()); }
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    if bytes.len() != 84+50*count { return Err("an STL whose length does not match its triangle count".into()); }
    let mut vertices = Vec::with_capacity(3*count);
    let mut triangles = Vec::with_capacity(count);
    for i in 0..count {
        let base = 84+50*i+12;
        let mut t = [0u32;3];
        for (k,corner) in t.iter_mut().enumerate() {
            let at = |j: usize| f32::from_le_bytes(bytes[base+12*k+4*j..base+12*k+4*j+4].try_into().unwrap()) as f64/scale;
            *corner = vertices.len() as u32;
            vertices.push([at(0),at(1),at(2)]);
        }
        triangles.push(t);
    }
    Ok((vertices,triangles))
}

/// Probes laid off a blank's faces, and through its box, at about which `missing` spaces them.
const BLANK_PROBES: f64 = 2000.;
/// Probes `missing` asks the bounded field about at a time, the deepest first.
const CONFIRMED: usize = 64;

/// What `missing` found (mm).
#[derive(Clone,Debug,Default)]
pub struct Missing {
    pub probes: usize,
    /// How far any point of a blank's faces may stand from a probe's foot, and the box's lattice.
    pub spacing: [f64;2],
    /// Points of material outside the solid, proved by the field's enclosure, and how deep each is in
    /// the material at least: the first found, not all.
    pub absent: Vec<(V,f64)>,
    /// Points the field first read so that its enclosure could not decide.
    pub unresolved: usize,
}

/// **A piece missing from a solid cut by sweeps** (#699): points of its `blanks` (mm) the solid does
/// not hold and `field` (`scale` mm a unit) says are material, deeper than `options.confirm`. The
/// probes stand `options.offset` in from the blanks' faces, for what a cut leaves standing keeps some
/// of the blank's own faces, and on a lattice through each blank's box, for a piece that keeps none.
/// Whether the solid holds a point is asked of its `mesh` first, a crossing count a point against its
/// B-rep's many; then the field is read as it draws, which reads nothing removed that is material;
/// and of a point both leave, the solid itself and the field's enclosure, which alone finds it
/// missing. A point the mesh holds and the solid does not is within the mesh's sag of its boundary.
///
/// Sampled: a piece is sure to be found where it holds, at the offset under a face of the blank and
/// deeper than `confirm`, every point of that face within the first spacing of one of them, or a ball
/// within it of nine tenths the second spacing.
pub fn missing(blanks: &[&crate::brep::topo::Brep],solid: &crate::brep::query::Located,mesh: &crate::brep::mesh::Mesh,
    field: &super::MaterialField,scale: f64,options: &Options) -> Result<Missing,String> {
    let mut out = Missing::default();
    let mut points: Vec<V> = Vec::new();
    for b in blanks {
        let mesh = crate::brep::mesh::mesh(b,options.offset/4.,0.5).map_err(String::from)?;
        let (off,within) = off_faces(&mesh.pts,&mesh.tris,options.offset);
        points.extend(off);
        let (through,step) = lattice(b.bounds());
        points.extend(through);
        out.spacing = [out.spacing[0].max(within),out.spacing[1].max(step)];
    }
    out.probes = points.len();
    let within = Within::of(&mesh.pts,&mesh.tris);
    let mut found: Vec<(V,f64)> = crate::par::indices(points.len(),|i| {
        let p = points[i];
        if within.holds(p) == Some(true) { return None }
        let deep = -field.value(p.map(|x| x/scale))*scale;
        (deep > options.confirm && solid.solid_place(p) == crate::brep::query::Place::Out).then_some((p,deep))
    }).into_iter().flatten().collect();
    found.sort_by(|a,b| b.1.total_cmp(&a.1));
    let band = Interval::point(-options.confirm/scale).map_err(|e| format!("{e:?}"))?;
    let within = minimum::Options {value_tolerance:options.value_tolerance/scale,max_evaluations:options.max_evaluations};
    for some in found.chunks(CONFIRMED) {
        let read = crate::par::indices_with(some.len(),|| field.evaluator(super::cad::POSE_CACHE),|material,i| {
            material.query(some[i].0.map(|x| Interval::point(x/scale).unwrap()),Stop::Outside(band),within,None)
                .map(|b| b.value.bounds()).map_err(|e| format!("{e:?}"))
        });
        for ((p,_),read) in some.iter().zip(read) {
            let [lo,hi] = read?.map(|x| x*scale);
            if hi < -options.confirm { out.absent.push((*p,-hi)) } else if lo <= -options.confirm { out.unresolved += 1 }
        }
        if !out.absent.is_empty() { break }
    }
    Ok(out)
}

/// **Whether a closed mesh holds a point**: how many times its triangles are crossed by a ray from it,
/// out of them less into them.
pub struct Within<'a> { pts: &'a [V],tris: &'a [[u32;3]],tree: crate::bvh::Bvh<3> }

/// How near a triangle's edge, as a part of it, a ray crosses it and is taken for another: at the edge
/// itself both triangles beside it, or neither, may count the crossing.
const ON_EDGE: f64 = 1e-9;

impl<'a> Within<'a> {
    pub fn of(pts: &'a [V],tris: &'a [[u32;3]]) -> Within<'a> {
        let tree = crate::bvh::Bvh::new(tris.iter().map(|t| {
            let v = t.map(|i| pts[i as usize]);
            crate::bvh::Bounds {lo:std::array::from_fn(|k| v[0][k].min(v[1][k]).min(v[2][k])),hi:std::array::from_fn(|k| v[0][k].max(v[1][k]).max(v[2][k]))}
        }));
        Within {pts,tris,tree}
    }
    /// Whether it holds `p`, and none where every ray tried passes along a triangle or by its edge.
    pub fn holds(&self,p: V) -> Option<bool> {
        const WAYS: [V;4] = [[0.5773,0.6124,0.5402],[-0.3172,0.8123,-0.4893],[0.7071,-0.3162,0.6325],[0.1234,-0.4321,-0.8934]];
        WAYS.iter().find_map(|&d| {
            let (mut wound,mut read) = (0_i64,true);
            self.tree.query_ray(p,d,0.,f64::INFINITY,|i| {
                if !read { return }
                let [a,b,c] = self.tris[i].map(|i| sub(self.pts[i as usize],p));
                // the ray's sides of the three edges, twice the areas the triangle shows it
                let across = [dot(d,cross(b,c)),dot(d,cross(c,a)),dot(d,cross(a,b))];
                let shown: f64 = across.iter().sum();
                let bar = ON_EDGE*across.iter().map(|x| x.abs()).sum::<f64>();
                if across.iter().any(|x| *x > bar) && across.iter().any(|x| *x < -bar) { return }
                if across.iter().any(|x| x.abs() <= bar) { read = false; return }
                // (its plane met ahead, not behind)
                if dot(a,cross(sub(b,a),sub(c,a)))*shown > 0. { wound += shown.signum() as i64 }
            });
            read.then_some(wound > 0)
        })
    }
}

/// About `BLANK_PROBES` points on a lattice through a box, and how far apart its layers stand: along
/// a side thinner than that, one layer, the others' spacing made for them alone (a sheet a thousandth
/// as thick as it is wide is laid a hundred times as many otherwise).
pub fn lattice((lo,hi): (V,V)) -> (Vec<V>,f64) {
    let side: V = std::array::from_fn(|k| hi[k]-lo[k]);
    let mut across: Vec<f64> = side.to_vec();
    across.sort_by(|a,b| b.total_cmp(a));
    let step = loop {
        let step = (across.iter().product::<f64>()/BLANK_PROBES).powf(1./across.len() as f64);
        if across.len() == 1 || across[across.len()-1] >= step { break step }
        across.pop();
    };
    let n: [usize;3] = std::array::from_fn(|k| (side[k]/step).ceil().max(1.) as usize);
    // (set off by no simple part of a step, so no plane of the drawing's own stands on it)
    let at = |k: usize,i: usize| lo[k]+side[k]*(i as f64+[0.5237,0.4811,0.5139][k])/n[k] as f64;
    ((0..n[0]*n[1]*n[2]).map(|i| [at(0,i%n[0]),at(1,i/n[0]%n[1]),at(2,i/n[0]/n[1])]).collect(),step)
}

/// Points `offset` in from a closed mesh's triangles, and how far any point of them may stand from
/// one's foot. Each triangle is read in rows along its shortest side, each row and each point of a row
/// a step apart at most, so a triangle is within a step of its own; then one point is kept of those
/// facing one way in a cube of half a step.
fn off_faces(pts: &[V],tris: &[[u32;3]],offset: f64) -> (Vec<V>,f64) {
    let corners = |t: &[u32;3]| t.map(|i| pts[i as usize]);
    let normal = |[a,b,c]: [V;3]| cross(sub(b,a),sub(c,a));
    let area: f64 = tris.iter().map(|t| norm(normal(corners(t)))/2.).sum();
    let step = (area/BLANK_PROBES).sqrt();
    let mut kept: BTreeMap<([i64;3],[i8;3]),V> = BTreeMap::new();
    for t in tris {
        let v = corners(t);
        let n = normal(v);
        let length = norm(n);
        if !(length > 0.) || !(step > 0.) { continue }
        let n = n.map(|x| x/length);
        let short = (0..3).min_by(|&i,&j| norm(sub(v[(i+1)%3],v[i])).total_cmp(&norm(sub(v[(j+1)%3],v[j])))).unwrap();
        let (a,b,apex) = (v[short],v[(short+1)%3],v[(short+2)%3]);
        let rows = (norm(sub(a,apex)).max(norm(sub(b,apex)))/step).ceil().max(1.) as usize;
        for r in 0..rows {
            let f = (r as f64+0.5)/rows as f64;
            let columns = (norm(sub(b,a))*f/step).ceil().max(1.) as usize;
            for c in 0..columns {
                let g = (c as f64+0.5)/columns as f64;
                let p: V = std::array::from_fn(|k| apex[k]+f*(a[k]+g*(b[k]-a[k])-apex[k]));
                let key = (p.map(|x| (2.*x/step).floor() as i64),n.map(|x| (2.*x).round() as i8));
                kept.entry(key).or_insert_with(|| std::array::from_fn(|k| p[k]-offset*n[k]));
            }
        }
    }
    (kept.into_values().collect(),1.9*step)
}
