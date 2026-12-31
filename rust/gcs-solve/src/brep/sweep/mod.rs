//! A body with swept cuts of the generating class built by this kernel alone (phase 5 of
//! docs/rust-kernel-plan.md): each distinct sweep's sheet traced and fitted (`sheet`), the body
//! built as one sector split by its sides and its sheets and judged by the material field
//! (`sector`), and that sector patterned round its axis (`brep::pattern`). What a native host did
//! with its kernel's shapes is done here with this kernel's, so the export needs no native kernel,
//! and runs where the core does — in the browser's worker too.
pub mod closed;
pub mod extruded;
pub mod helical;
pub mod planar;
pub mod sector;
pub mod sheet;
pub mod subtraction;

use crate::brep::pattern::{self,Built as Patterned};
use crate::brep::recipe::plan as graph;
use crate::model::Sketch;
use crate::solid::admission::Admission;
use crate::solid::cad::{self,StaticRecipe};
use crate::solid::export::{AtStage,ExportRefusal,Stage,Tolerance};
use crate::solid::{MaterialField,Millimetres};

/// How the pipeline speaks: a line of progress, and the stage just passed.
pub struct Say<'a> { pub stage: &'a (dyn Fn(&str)+Sync),pub mark: &'a (dyn Fn(Stage)+Sync) }

impl Say<'_> {
    /// `f` handed this voice as the kernel's sheet speaks (`brep::swept::sheet::Say`), its stages
    /// marked as the export's.
    pub fn kernel<R>(&self,f: impl FnOnce(&crate::brep::swept::sheet::Say) -> R) -> R {
        let mark = |s: crate::brep::swept::sheet::Stage| (self.mark)(s.into());
        f(&crate::brep::swept::sheet::Say {stage:self.stage,mark:&mark})
    }
}

/// A swept body built: as one sector, and the sector patterned into the whole (its B-rep, its mesh),
/// or whole where a sector's premises do not hold.
pub enum Built { Sector { sector: sector::Sector,pattern: Patterned },Whole(crate::brep::topo::Brep) }

impl Built {
    /// The whole solid: the pattern's, or the one built whole.
    pub fn solid(&self) -> &crate::brep::topo::Brep { match self { Built::Sector {pattern,..} => &pattern.solid,Built::Whole(s) => s } }
    /// The whole solid: the pattern's, or the one built whole.
    pub fn into_solid(self) -> crate::brep::topo::Brep { match self { Built::Sector {pattern,..} => pattern.solid,Built::Whole(s) => s } }
    /// The body carried by the rigid motion `m` (mm): a placed body's, the body it places moved (#619).
    pub fn moved(self,m: &crate::brep::geom::Rigid) -> Built {
        match self {
            Built::Sector {sector,pattern} => Built::Sector {sector:sector::Sector {piece:sector.piece.moved(m),origin:m.point(sector.origin),
                axis:m.vector(sector.axis),..sector},pattern:pattern.moved(m)},
            Built::Whole(s) => Built::Whole(s.moved(m)),
        }
    }
}

/// **The rule a swept cut is built by** (#1068 G4, #699 D): each class `dispatch::sweep` admits a
/// sweep to is a rule of the plan that builds the body's graph (`plan::Rules`, `Drawn`), its
/// precondition the class's rows — read where the sweep reaches the blank, at every placement —
/// and its build what the class's road makes of the blank: a planar motion's pocketed prism by its
/// envelope (`Envelope`, rows P1–P5, `planar::cut`), one constant twist's tool standing along a
/// direction it keeps by its swept region (`Region`, P1 and Q1–Q4, `subtraction::cut`), and the
/// generating class and the constant twist by their sheets fitted only where the contacts pass
/// through the blank, as one sector patterned where the drawing proves the turns (`Sheet`, M1–E4,
/// T1–T3, S1–S4; the generated gears stay here: inside the blank their sweep is one clean sheet,
/// and whole it folds everywhere). A sweep whose rows fail is no refusal yet: the next class is
/// asked (`dispatch::sweep`'s order), the closed class last, and the first class's refusal stands
/// only where none takes it. The closed class (C1–C3) is none of these: its sweeps are left to the
/// kernel's own rules, from what the others left (`None`).
pub fn rule(class: &crate::solid::admission::Class) -> Option<graph::Rule> {
    use crate::solid::admission::Class;
    match class {
        Class::Planar(_) => Some(graph::Rule::Envelope),
        Class::Subtraction(_) => Some(graph::Rule::Region),
        Class::Generating | Class::ConstantTwist(_) | Class::Capped(_) => Some(graph::Rule::Sheet),
        Class::Closed(_) => None,
    }
}

/// The rows a class's rule reads as its precondition, by their codes in the scope document.
pub fn precondition(class: &crate::solid::admission::Class) -> &'static str {
    match rule(class) {
        Some(graph::Rule::Envelope) => "P1–P5",Some(graph::Rule::Region) => "P1, Q1–Q4",Some(_) => "M1–E4, T1–T3, S1–S4",None => "C1–C3",
    }
}

/// How near a sector's far side's vertex must be to its near side's turned for the pattern to
/// take them for one (mm): the far side is the near one turned, so they agree to rounding.
const PATTERN_MATCH: f64 = 1e-6;

/// What every stage of a swept body's build reads: the static remainder's analytic field (asked in
/// mm, its scale what the motions are read by) and the box it lies in (model units), the distinct
/// sweeps, their cuts and the class each was admitted to, and the blank (mm).
pub struct Prepared { field: Millimetres<MaterialField>,bounds: Option<([f64;3],[f64;3])>,distinct: Vec<usize>,
    cuts: Vec<sheet::SweptCut>,classes: Vec<crate::solid::admission::Class>,blank: crate::brep::topo::Brep }

impl Prepared {
    /// How many distinct sweeps the body cuts, each one sheet.
    pub fn sweeps(&self) -> usize { self.cuts.len() }
    /// Which distinct sweep the cut by node `id` of the body's graph is, where it is one.
    pub fn sweep_at(&self,sk: &Sketch,id: i64) -> Option<usize> {
        let cut = (id >= 0).then(|| cad::swept_cut(sk,id as usize).ok().flatten()).flatten()?;
        self.distinct.iter().position(|&d| d == cut.swept)
    }
    /// The document's name of sweep `k`.
    pub fn sweep_name<'a>(&self,sk: &'a Sketch,k: usize) -> &'a str { &sk.solids[self.distinct[k]].name }
    /// Which points (mm) the static blank holds, as every sheet asks.
    fn inside(&self,points: &[[f64;3]]) -> Result<Vec<bool>,crate::brep::KernelError> {
        Ok(points.iter().map(|&p| self.field.value(p) < 0.).collect())
    }
}

/// The first stage: the body's field, its sweeps and its blank, by its meridian where it is a solid
/// of revolution. `admission` must be this body's (which only `admission::admit_body` makes).
pub fn prepare(sk: &Sketch,body: usize,recipe: &StaticRecipe,admission: &Admission,say: &Say) -> Result<Prepared,ExportRefusal> {
    let name = sk.solids[body].name.clone();
    if admission.body() != body {
        return Err(ExportRefusal::at(Stage::Admission,format!("`{name}`: the admission presented is another body's")))
    }
    let (field,_) = Millimetres::static_remainder(sk,body,cad::AXIS_TOLERANCE).at(Stage::Blank)?;
    let mut distinct: Vec<usize> = recipe.sweeps.iter().map(|s| s.swept).collect();
    distinct.sort(); distinct.dedup();
    let cuts = distinct.iter().map(|&swept| sheet::SweptCut::read(sk,swept)).collect::<Result<Vec<_>,_>>()?;
    let classes = distinct.iter().map(|&swept| admission.sweeps().iter().find(|e| e.sweep == swept).map(|e| e.class.clone())
        .ok_or_else(|| ExportRefusal::at(Stage::Admission,format!("`{name}`: `{}` was not admitted",sk.solids[swept].name))))
        .collect::<Result<Vec<_>,_>>()?;
    // a closed sweep is cut on one arrangement from what the other classes' sweeps leave (`mixed`);
    // but one sweep read as several (a union's members) whose members fall to the closed class and
    // another is one cut the two roads would each take part of: not yet built
    let closed = |c: &crate::solid::admission::Class| matches!(c,crate::solid::admission::Class::Closed(_));
    for &swept in &distinct {
        let members: Vec<bool> = admission.sweeps().iter().filter(|e| e.sweep == swept).map(|e| closed(&e.class)).collect();
        if members.iter().any(|&c| c) && !members.iter().all(|&c| c) {
            return Err(ExportRefusal::at(Stage::Admission,format!("`{name}` cuts a sweep of the closed class beside sweeps of another, \
                which are not yet built together")))
        }
    }
    let bounds = field.in_model_units().support_bounds().ok().flatten().map(|b| (b.map(|x| x.bounds()[0]),b.map(|x| x.bounds()[1])));
    let started = crate::clock::Instant::now();
    let read = &recipe.recipe;
    let blank = match read.meridian([1.,0.,0.]) {
        Ok((b,..)) => b,
        Err(e) if e.kind == crate::brep::Kind::Refused => read.build().at(Stage::Blank)?,
        Err(e) => return Err(e).at(Stage::Blank),
    };
    (say.stage)(&format!("`{name}`: the static blank by this kernel: {:.6} mm³, {} faces ({:?})",crate::brep::props::volume(&blank),
        blank.faces().len(),started.elapsed()));
    (say.mark)(Stage::Blank);
    for (k,&swept) in distinct.iter().enumerate() {
        let by = match rule(&classes[k]) {
            Some(rule) => format!("the {rule:?} rule"),
            None => "the kernel's rules, a node of its graph".to_string(),
        };
        (say.stage)(&format!("`{name}` less `{}` by {by} (its precondition rows {})",sk.solids[swept].name,
            precondition(&classes[k])));
    }
    Ok(Prepared {field,bounds,distinct,cuts,classes,blank})
}

/// The body built whole with no stage of its own for a sheet, where its sweeps cut the blank by
/// their own roads: a planar sweep's envelope, a subtraction sweep's swept region, or any closed
/// sweep among them — its graph built by its plan (`planned`). `None` where every sweep is cut by
/// its sheet, which a staged build fits a sweep at a time (`sheet`, `plan`, `cut`, `finish`).
pub fn whole(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,tolerance: Option<Tolerance>,say: &Say)
    -> Option<Result<crate::brep::topo::Brep,ExportRefusal>> {
    let closed = prepared.classes.iter().any(|c| rule(c).is_none());
    (planar::all(prepared) || subtraction::all(prepared) || closed)
        .then(|| planned(sk,body,recipe,prepared,tolerance,say).map(Built::into_solid))
}

/// **The body's graph built by its plan** (#1068 G4): `recipe.graph` — the body's stock its static
/// remainder, each sweep a node at each placement — built from its root (`plan::Plan`), the
/// drawing's rules asked first (`Drawn`: the envelope's, the region's and the sheet's, each sweep
/// by its class's), then the kernel's for what they leave (the closed class's sweeps). Where the
/// drawing's rules took every sweep, what they built is the body (a sector patterned, kept); else
/// the plan's solid. The export says the rule each sweep was taken by.
pub fn planned(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,tolerance: Option<Tolerance>,say: &Say)
    -> Result<Built,ExportRefusal> {
    let name = &sk.solids[body].name;
    let g = recipe.graph.as_ref().map_err(|e| ExportRefusal::at(Stage::Blank,format!("`{name}`: {e}")))?;
    let clock = crate::clock::Instant::now();
    let drawn = Drawn {sk,body,recipe,prepared,tolerance,say,answer:Default::default()};
    let mut plan = graph::Plan::new(g,graph::Mode::asked()).rules(&drawn);
    let answer = |drawn: Drawn| drawn.answer.into_inner();
    let solid = match plan.built() {
        Ok(solid) => solid,
        Err(r) => return Err(match answer(drawn) { Some(Err(refused)) => refused,_ => closed::refused(sk,body,prepared,r) }),
    };
    // each cut of a sweep, or a node of one, and the rule it was answered by
    let nodes: std::collections::BTreeMap<i64,&crate::brep::recipe::Named> = g.nodes.iter().map(|n| (n.id,n)).collect();
    let root = match g.nodes.last().map(|n| &n.node) { Some(crate::brep::recipe::Node::Body(b)) => Some(b),_ => None };
    let chain = |id: i64| matches!(nodes.get(&id).map(|n| &n.node),Some(crate::brep::recipe::Node::Swept(_)))
        || root.is_some_and(|b| b.cut.contains(&id));
    let by: Vec<String> = plan.taken().iter().filter(|t| chain(t.node)).map(|t| {
        let of = nodes.get(&t.node).map_or(String::new(),|n| n.called());
        format!("{of} by {}",match t.by { graph::By::Own => "its own road".to_string(),graph::By::Rule(r) => format!("{r:?}") })
    }).collect();
    (say.stage)(&format!("`{name}` built as its graph by its plan ({}): {} faces ({:?})",by.join(", "),solid.faces().len(),clock.elapsed()));
    (say.mark)(Stage::Reach);
    (say.mark)(Stage::Split);
    // where no sweep is the closed class's, the drawing's rules took every one: what they built
    // is the body, its sector kept
    let every = prepared.classes.iter().all(|c| rule(c).is_some());
    Ok(match answer(drawn) {
        Some(Ok(built)) if every => built,
        _ => Built::Whole(solid),
    })
}

/// **The drawing's rules** (`plan::Rules`, #1068 G4): at the root of a body's graph, its stock and
/// its cuts by sweeps the envelope's, the region's or the sheet's rule takes (`rule`, each sweep by
/// the class admission found for it), answered at once by their roads from the blank as the drawing
/// builds it (`Prepared::blank`, by its meridian where it is a solid of revolution) — the stock
/// alone where every sweep is the closed class's. The closed class's sweeps are left to the
/// kernel's rules, from what the others left: a sweep's cut is the same set whatever was cut before
/// it, and the others' cells are judged by the body's field less the closed sweeps
/// (`MaterialField::read_less`, `sector::left_out`), read with them, a cell a closed sweep would
/// split read both material and removed (the twist drill's flute wheel too steep for its helix
/// beside the body clearance's sheet, #880 T1c).
struct Drawn<'a> {
    sk: &'a Sketch,
    body: usize,
    recipe: &'a StaticRecipe,
    prepared: &'a Prepared,
    tolerance: Option<Tolerance>,
    say: &'a Say<'a>,
    /// What the rules built, its sector kept, or their refusal in the export's words, which the
    /// plan's stands for.
    answer: std::cell::OnceCell<Result<Built,ExportRefusal>>,
}

impl graph::Rules for Drawn<'_> {
    fn body(&self,id: i64,b: &crate::brep::recipe::Body) -> Option<Result<graph::Brought,crate::brep::KernelError>> {
        if id != self.body as i64 || b.stock != cad::static_id(self.body) { return None }
        let mut cuts = Vec::new();
        for &c in &b.cut {
            let k = self.prepared.sweep_at(self.sk,c)?;
            if let Some(rule) = rule(&self.prepared.classes[k]) { cuts.push((c,rule)) }
        }
        if cuts.is_empty() { return Some(Ok(graph::Brought {solid:self.prepared.blank.clone(),cuts})) }
        let solid = match self.answer.get_or_init(|| self.others()) {
            Ok(built) => Ok(built.solid().clone()),
            Err(r) => Err(crate::brep::KernelError::new(crate::brep::Kind::Refused,r.message.clone())),
        };
        Some(solid.map(|solid| graph::Brought {solid,cuts}))
    }
}

impl Drawn<'_> {
    /// The blank less every sweep the drawing's rules take, by their roads: within the envelope
    /// where every one is planar, less the swept regions where every one is a subtraction, else
    /// each one's sheet fitted and the blank cut by them, as one sector patterned or whole.
    fn others(&self) -> Result<Built,ExportRefusal> {
        let (sk,body,recipe,prepared,tolerance,say) = (self.sk,self.body,self.recipe,self.prepared,self.tolerance,self.say);
        let keep: Vec<usize> = (0..prepared.distinct.len()).filter(|&k| rule(&prepared.classes[k]).is_some()).collect();
        let rest = match keep.len() == prepared.distinct.len() {
            true => None,
            false => Some(Prepared {field:prepared.field.clone(),bounds:prepared.bounds,distinct:keep.iter().map(|&k| prepared.distinct[k]).collect(),
                cuts:keep.iter().map(|&k| prepared.cuts[k].clone()).collect(),
                classes:keep.iter().map(|&k| prepared.classes[k].clone()).collect(),blank:prepared.blank.clone()}),
        };
        let rest = rest.as_ref().unwrap_or(prepared);
        if planar::all(rest) { return Ok(Built::Whole(planar::cut(sk,body,recipe,rest,tolerance,say)?)) }
        if subtraction::all(rest) { return Ok(Built::Whole(subtraction::cut(sk,body,recipe,rest,tolerance,say)?)) }
        let sheets = crate::par::indices(rest.sweeps(),|k| sheet(rest,k,tolerance,say)).into_iter().collect::<Result<Vec<_>,_>>()?;
        let plan = plan(sk,body,recipe,rest,&sheets,say);
        finish(cut(sk,body,recipe,rest,&sheets,plan,tolerance,say)?,say)
    }
}

/// Sweep `k`'s sheet fitted against the blank: a prism's under a motion keeping its profile's
/// plane, its profile's planar envelope extruded (`extruded::planar_sheet`); a prism leaned along a
/// rack's slide under its roll, its section's envelope carried up a helix (`extruded::screwed_sheet`,
/// #826); traced, under any other
/// relative rotation (`sheet::swept_sheet`), at sections across a prism whose cap reaches the blank
/// (`sheet::capped_sheet`); or its characteristic carried, under a screw (`helical::helical_sheet`).
pub fn sheet(prepared: &Prepared,k: usize,tolerance: Option<Tolerance>,say: &Say) -> Result<sheet::Fitted,ExportRefusal> {
    let (inside,near) = (|p: &[[f64;3]]| prepared.inside(p),|p: [f64;3]| prepared.field.value(p));
    match &prepared.classes[k] {
        crate::solid::admission::Class::Generating => match extruded::planar_sheet(&prepared.cuts[k],&near,tolerance,say) {
            Some(fitted) => fitted,
            None => match extruded::screwed_sheet(&prepared.cuts[k],&near,tolerance,say) {
                Some(fitted) => fitted,
                None => sheet::swept_sheet(&prepared.cuts[k],&inside,&near,tolerance,say),
            },
        },
        // a prism's cap in the blank: its sections across its profile traced (#684 F)
        crate::solid::admission::Class::Capped(capped) => sheet::capped_sheet(&prepared.cuts[k],capped,&inside,&near,tolerance,say),
        crate::solid::admission::Class::ConstantTwist(found) => {
            let heights = prepared.bounds.map(|(lo,hi)| found.screw.extent(lo,hi,crate::envelope::Motion::identity()).0);
            helical::helical_sheet(&prepared.cuts[k],found,heights,&inside,&near,tolerance,say)
        }
        // what a planar sweep leaves is the blank within its envelope's prism (`planar::cut`)
        crate::solid::admission::Class::Planar(_) => Err(ExportRefusal::at(Stage::Reach,
            format!("`{}`: a planar sweep is built by its envelope, not a sheet",prepared.cuts[k].name))),
        // what a subtraction sweep removes is its swept region's prism (`subtraction::cut`)
        crate::solid::admission::Class::Subtraction(_) => Err(ExportRefusal::at(Stage::Reach,
            format!("`{}`: a planar subtraction sweep is built by its swept region, not a sheet",prepared.cuts[k].name))),
        // what a closed sweep leaves is the kernel's rules' to build, a node of the body's graph (`planned`)
        crate::solid::admission::Class::Closed(_) => Err(ExportRefusal::at(Stage::Reach,
            format!("`{}`: a closed sweep is built on one arrangement with the blank, not a sheet",prepared.cuts[k].name))),
    }
}

/// Sweep `k`'s sheet traced, as every generating sweep but a prism's under a motion keeping its
/// profile's plane is built (kept for that one too, so that the two can be compared).
pub fn traced(prepared: &Prepared,k: usize,tolerance: Option<Tolerance>,say: &Say) -> Result<sheet::Fitted,ExportRefusal> {
    sheet::swept_sheet(&prepared.cuts[k],&|p: &[[f64;3]]| prepared.inside(p),&|p| prepared.field.value(p),tolerance,say)
}

/// Sweep `k`'s sheet traced with the grid its cutter's band is read on turned `phase` round its axis
/// (`sheet::swept_sheet_turned`, #904 A4): what no sheet may depend on.
pub fn traced_turned(prepared: &Prepared,k: usize,phase: f64,tolerance: Option<Tolerance>,say: &Say) -> Result<sheet::Fitted,ExportRefusal> {
    sheet::swept_sheet_turned(&prepared.cuts[k],phase,&|p: &[[f64;3]]| prepared.inside(p),&|p| prepared.field.value(p),tolerance,say)
}

/// How the body is cut from its blank: as one sector, its premises holding, or whole, and why.
pub enum Plan { Sector(sector::Premises),Whole(String) }

/// Whether the body's sweeps are turns of one placement about one axis with a side through their
/// gaps (`sector::premises`), or it is built whole.
pub fn plan(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,sheets: &[sheet::Fitted],say: &Say) -> Plan {
    if sheets.iter().any(|s| !s.parted.is_empty() || !s.patches.is_empty()) { return Plan::Whole("a sweep of several sheets is arranged with the blank whole".into()) }
    match sector::premises(sk,body,recipe,&prepared.blank,&prepared.field,&prepared.distinct,sheets,say) {
        Ok(premises) => Plan::Sector(premises),
        Err(why) => { (say.stage)(&format!("built whole, not as one sector: {why}")); Plan::Whole(why) }
    }
}

/// The body's material by its plan: the sector cut from the blank by its sides and sheets, its cells
/// judged, or the whole blank so cut (the `Whole` built already).  A small cell removed is shown to
/// be the drawing's own against the bar its sheets were fitted to, so by none held to no tolerance
/// (`contracts::cells`).
pub fn cut(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,sheets: &[sheet::Fitted],plan: Plan,
    tolerance: Option<Tolerance>,say: &Say) -> Result<Cut,ExportRefusal> {
    let bar = tolerance.map_or(f64::INFINITY,|t| t.fit());
    let of = |why: String| format!("`{}`: {why}",sk.solid_said(body));
    Ok(match plan {
        Plan::Sector(premises) => Cut::Sector(sector::construct(recipe,&prepared.distinct,premises,bar,say).map_err(of).at(Stage::Split)?),
        Plan::Whole(_) => Cut::Whole(sector::whole(sk,body,recipe,&prepared.blank,&prepared.distinct,sheets,prepared.field.scale(),bar,say)
            .map_err(of).at(Stage::Split)?),
    })
}

/// The material cut: one sector, or the whole body.
pub enum Cut { Sector(sector::Sector),Whole(crate::brep::topo::Brep) }

/// The body built from its cut material: a sector patterned round its axis, or the whole as it is.
pub fn finish(cut: Cut,say: &Say) -> Result<Built,ExportRefusal> {
    let sector = match cut { Cut::Sector(sector) => sector,Cut::Whole(solid) => return Ok(Built::Whole(solid)) };
    let started = crate::clock::Instant::now();
    let mut pattern = pattern::pattern(&sector.piece,sector.origin,sector.axis,sector.count,PATTERN_MATCH).at(Stage::Fuse)?;
    (say.stage)(&format!("turned the sector into {} copies: its sides faces {} and {}, their vertices matched within {:.1e} mm ({:?})",
        sector.count,pattern.sides[0],pattern.sides[1],pattern.matched,started.elapsed()));
    // each copy's cut faces under the placement that stands there, as the body built whole names
    // them (#212): turned with the sector they would all be the one placement's
    let step = pattern.step;
    pattern.rename(|k,name| if let Some(key) = sector.key_of(&name.solid,k,step) { name.place_under(key); });
    (say.mark)(Stage::Fuse);
    Ok(Built::Sector {sector,pattern})
}

/// `body` (its static recipe and its admission to the generating-sweep class, which only
/// `admission::admit_body` makes) built as its graph by its plan (`planned`): as one sector
/// patterned where the sheets took every sweep, or — where a sector's premises do not hold, which
/// is said — whole, or refused with the stage that refused it: the stages above in turn, each
/// sweep's sheet side by side where the target has threads. With it the blank it was cut from (mm).
pub fn build(sk: &Sketch,body: usize,recipe: &StaticRecipe,admission: &Admission,tolerance: Option<Tolerance>,say: &Say)
    -> Result<(Built,crate::brep::topo::Brep),ExportRefusal> {
    let prepared = prepare(sk,body,recipe,admission,say)?;
    Ok((planned(sk,body,recipe,&prepared,tolerance,say)?,prepared.blank))
}

