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
use crate::model::Sketch;
use crate::solid::admission::Admission;
use crate::solid::cad::{self,StaticRecipe};
use crate::solid::export::{AtStage,ExportRefusal,Stage,Tolerance};
use crate::solid::{Millimetres,SpatialField};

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
/// sweep to is a rule of the body's plan, its precondition the class's rows — read where the sweep
/// reaches the blank, at every placement — and its build what the class's road makes of the blank.
/// A sweep whose rows fail is no refusal yet: the next class is asked (`dispatch::sweep`'s order),
/// the closed class last, and the first class's refusal stands only where none takes it. A body's
/// rules are taken in this order: the envelope's and the region's, which cut the blank themselves,
/// or the sheet's, all its sweeps' sheets at once; then the graph's, from what those left.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Rule {
    /// A planar motion's pocketed prism (rows P1–P5): the blank less its envelope's prism
    /// (`planar::cut`).
    Envelope,
    /// One constant twist's tool standing along a direction it keeps (rows P1, Q1–Q4): the blank
    /// less its swept region's prism (`subtraction::cut`).
    Region,
    /// The generating class (M1–E4, T1–T3) and the constant twist's (S1–S4): a sheet fitted only
    /// where the contacts pass through the blank, the blank split by it and its cells judged by the
    /// material field, as one sector patterned where the drawing proves the turns. The generated
    /// gears stay here: inside the blank their sweep is one clean sheet, and whole it folds everywhere.
    Sheet,
    /// The closed class (C1–C3): the sweep a `Swept` node of the body's graph, built by its plan
    /// (`closed::graph`) only where what is left of the blank reaches.
    Graph,
}

impl Rule {
    /// The rule a sweep admitted to `class` is built by.
    pub fn of(class: &crate::solid::admission::Class) -> Rule {
        use crate::solid::admission::Class;
        match class {
            Class::Planar(_) => Rule::Envelope,
            Class::Subtraction(_) => Rule::Region,
            Class::Generating | Class::ConstantTwist(_) | Class::Capped(_) => Rule::Sheet,
            Class::Closed(_) => Rule::Graph,
        }
    }
    /// The rows its precondition reads, by their codes in the scope document.
    pub fn precondition(self) -> &'static str {
        match self {
            Rule::Envelope => "P1–P5",Rule::Region => "P1, Q1–Q4",Rule::Sheet => "M1–E4, T1–T3, S1–S4",Rule::Graph => "C1–C3",
        }
    }
}

/// How near a sector's far side's vertex must be to its near side's turned for the pattern to
/// take them for one (mm): the far side is the near one turned, so they agree to rounding.
const PATTERN_MATCH: f64 = 1e-6;

/// What every stage of a swept body's build reads: the static remainder's analytic field (asked in
/// mm, its scale what the motions are read by) and the box it lies in (model units), the distinct
/// sweeps, their cuts and the class each was admitted to, and the blank (mm).
pub struct Prepared { field: Millimetres<SpatialField>,bounds: Option<([f64;3],[f64;3])>,distinct: Vec<usize>,
    cuts: Vec<sheet::SweptCut>,classes: Vec<crate::solid::admission::Class>,blank: crate::brep::topo::Brep }

impl Prepared {
    /// How many distinct sweeps the body cuts, each one sheet.
    pub fn sweeps(&self) -> usize { self.cuts.len() }
    /// The rule each distinct sweep is built by (`Rule::of` its class), in the order of `distinct`.
    pub fn rules(&self) -> Vec<Rule> { self.classes.iter().map(Rule::of).collect() }
    /// The document's name of sweep `k`.
    pub fn sweep_name<'a>(&self,sk: &'a Sketch,k: usize) -> &'a str { &sk.solids[self.distinct[k]].name }
    /// Which points (mm) the static blank holds, as every sheet asks.
    fn inside(&self,points: &[[f64;3]]) -> Result<Vec<bool>,String> {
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
        blank.faces.len(),started.elapsed()));
    (say.mark)(Stage::Blank);
    for (k,&swept) in distinct.iter().enumerate() {
        let rule = Rule::of(&classes[k]);
        (say.stage)(&format!("`{name}` less `{}` by the {rule:?} rule (its precondition rows {})",sk.solids[swept].name,
            rule.precondition()));
    }
    Ok(Prepared {field,bounds,distinct,cuts,classes,blank})
}

/// The body built whole with no sheet, where every sweep is of one class that cuts the blank
/// itself: a planar sweep's envelope (`planar::cut`), a subtraction sweep's swept region
/// (`subtraction::cut`), or a closed sweep on one arrangement with the blank (`closed::cut`).
pub fn whole(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,tolerance: Option<Tolerance>,say: &Say)
    -> Option<Result<crate::brep::topo::Brep,ExportRefusal>> {
    if planar::all(prepared) { Some(planar::cut(sk,body,recipe,prepared,tolerance,say)) }
    else if subtraction::all(prepared) { Some(subtraction::cut(sk,body,recipe,prepared,tolerance,say)) }
    else if closed::all(prepared) { Some(closed::cut(sk,body,recipe,prepared,tolerance,say)) }
    else if mixed(prepared) { Some(mixed_cut(sk,body,recipe,prepared,tolerance,say)) }
    else { None }
}

/// Whether the body cuts sweeps of the closed class beside sweeps of another.
fn mixed(prepared: &Prepared) -> bool {
    let closed = |c: &crate::solid::admission::Class| matches!(c,crate::solid::admission::Class::Closed(_));
    prepared.classes.iter().any(closed) && !prepared.classes.iter().all(closed)
}

/// **A body whose sweeps fall to the closed class and to others**: built by the others' road first
/// — the body as `prepared` less its closed sweeps, whole or by sector and pattern — and then each
/// closed sweep cut from that on one arrangement (`closed::cut_on`), as from a blank: a sweep's
/// cut is the same set whatever was cut before it. The others' cells are judged by the body's
/// field less the closed sweeps (`MaterialField::read_less`, `sector::left_out`): read with them, a
/// cell a closed sweep would split read both material and removed (the twist drill's flute wheel
/// too steep for its helix beside the body clearance's sheet, #880 T1c).
fn mixed_cut(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,tolerance: Option<Tolerance>,say: &Say)
    -> Result<crate::brep::topo::Brep,ExportRefusal> {
    let keep: Vec<usize> = (0..prepared.distinct.len()).filter(|&k| !matches!(prepared.classes[k],crate::solid::admission::Class::Closed(_))).collect();
    let rest = Prepared {field:prepared.field.clone(),bounds:prepared.bounds,distinct:keep.iter().map(|&k| prepared.distinct[k]).collect(),
        cuts:keep.iter().map(|&k| sheet::SweptCut::read(sk,prepared.distinct[k])).collect::<Result<Vec<_>,_>>()?,
        classes:keep.iter().map(|&k| prepared.classes[k].clone()).collect(),blank:prepared.blank.clone()};
    let first = match whole(sk,body,recipe,&rest,tolerance,say) {
        Some(solid) => solid?,
        None => {
            let sheets = crate::par::indices(rest.sweeps(),|k| sheet(&rest,k,tolerance,say)).into_iter().collect::<Result<Vec<_>,_>>()?;
            let plan = plan(sk,body,recipe,&rest,&sheets,say);
            finish(cut(sk,body,recipe,&rest,&sheets,plan,say)?,say)?.into_solid()
        }
    };
    closed::cut_on(sk,body,recipe,prepared,first,say)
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
        crate::solid::admission::Class::Generating => match extruded::planar_sheet(&prepared.cuts[k],&inside,tolerance,say) {
            Some(fitted) => fitted,
            None => match extruded::screwed_sheet(&prepared.cuts[k],&inside,tolerance,say) {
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
        // what a closed sweep leaves is the blank's cells no member of it (`closed::cut`)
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
    match sector::premises(sk,body,recipe,&prepared.blank,&prepared.field,&prepared.distinct,sheets,say) {
        Ok(premises) => Plan::Sector(premises),
        Err(why) => { (say.stage)(&format!("built whole, not as one sector: {why}")); Plan::Whole(why) }
    }
}

/// The body's material by its plan: the sector cut from the blank by its sides and sheets, its cells
/// judged, or the whole blank so cut (the `Whole` built already).
pub fn cut(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,sheets: &[sheet::Fitted],plan: Plan,say: &Say)
    -> Result<Cut,ExportRefusal> {
    Ok(match plan {
        Plan::Sector(premises) => Cut::Sector(sector::construct(recipe,&prepared.distinct,premises,say).at(Stage::Split)?),
        Plan::Whole(_) => Cut::Whole(sector::whole(sk,body,recipe,&prepared.blank,&prepared.distinct,sheets,prepared.field.scale(),say)
            .at(Stage::Split)?),
    })
}

/// The material cut: one sector, or the whole body.
pub enum Cut { Sector(sector::Sector),Whole(crate::brep::topo::Brep) }

/// The body built from its cut material: a sector patterned round its axis, or the whole as it is.
pub fn finish(cut: Cut,say: &Say) -> Result<Built,ExportRefusal> {
    let sector = match cut { Cut::Sector(sector) => sector,Cut::Whole(solid) => return Ok(Built::Whole(solid)) };
    let started = crate::clock::Instant::now();
    let pattern = pattern::pattern(&sector.piece,sector.origin,sector.axis,sector.count,PATTERN_MATCH).at(Stage::Fuse)?;
    (say.stage)(&format!("turned the sector into {} copies: its sides faces {} and {}, their vertices matched within {:.1e} mm ({:?})",
        sector.count,pattern.sides[0],pattern.sides[1],pattern.matched,started.elapsed()));
    (say.mark)(Stage::Fuse);
    Ok(Built::Sector {sector,pattern})
}

/// `body` (its static recipe and its admission to the generating-sweep class, which only
/// `admission::admit_body` makes) built as one sector patterned, or — where a sector's premises do
/// not hold, which is said — whole, or refused with the stage that refused it: the stages above in
/// turn, each sweep's sheet side by side where the target has threads.
pub fn build(sk: &Sketch,body: usize,recipe: &StaticRecipe,admission: &Admission,tolerance: Option<Tolerance>,say: &Say)
    -> Result<Built,ExportRefusal> {
    let prepared = prepare(sk,body,recipe,admission,say)?;
    if let Some(solid) = whole(sk,body,recipe,&prepared,tolerance,say) { return Ok(Built::Whole(solid?)) }
    let sheets = crate::par::indices(prepared.sweeps(),|k| sheet(&prepared,k,tolerance,say)).into_iter().collect::<Result<Vec<_>,_>>()?;
    let plan = plan(sk,body,recipe,&prepared,&sheets,say);
    finish(cut(sk,body,recipe,&prepared,&sheets,plan,say)?,say)
}

