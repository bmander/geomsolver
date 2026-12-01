//! **What a file says its own shapes measure**: the geometric validation properties of the
//! CAx-IF's recommended practice, which a writer puts beside its shapes so that a reader can check
//! what it read. Each is a `PROPERTY_DEFINITION('geometric validation property', description,
//! of)`, `of` a product's shape or an aspect of it (a solid, a body), represented by
//! `PROPERTY_DEFINITION_REPRESENTATION`s whose `REPRESENTATION`s list its measures: a
//! `MEASURE_REPRESENTATION_ITEM` named `volume measure` (a `VOLUME_MEASURE`), one named
//! `surface area measure` or `wetted area measure` (an `AREA_MEASURE`), and a `CARTESIAN_POINT`
//! named `centre point`, the centroid. Other items of the practice (bounding boxes, curve lengths,
//! the area of independent surfaces, a point set's centre, counts) are passed over.
//!
//! Every measure is in the unit it names, read and converted (`context::unit`): a volume or an
//! area in a derived unit of length cubed or squared (an inch file's `DERIVED_UNIT` of
//! `INCH` to the third), a point in the length unit of its representation's context. What is
//! returned is in millimetres, as the solids `step_read::read` gives are.
//!
//! The values are the writer's measures of what it wrote, to its own integration's accuracy,
//! never this reader's: what they are good for is a reading held to them (NIST's CTC test parts,
//! rust/gcs-core/tests/nist_ctc.rs).
use super::context::{self,Quantity};
use super::Refusal;
use crate::geom::V;
use crate::step_file::{Entity,File,Value};

/// A geometric validation property: what it is of, and the measures it states, in millimetres.
#[derive(Clone,Debug,PartialEq)]
pub struct Property {
    /// The `PROPERTY_DEFINITION`.
    pub entity: u32,
    /// What it is of: a `PRODUCT_DEFINITION_SHAPE`, or a `SHAPE_ASPECT` of one.
    pub of: u32,
    /// Its description, as the file says it (`volume of solid in …`; often empty).
    pub description: String,
    /// The volume (mm³), the surface area (mm²) and the centroid (mm), where it states them.
    pub volume: Option<f64>,
    pub area: Option<f64>,
    pub centroid: Option<V>,
}

/// Every geometric validation property `text` states, in the file's order; refused, naming the
/// entity, where one cannot be read (a measure that is no number, a unit that is no power of a
/// length, a representation without its context).
pub fn properties(text: &str) -> Result<Vec<Property>,Refusal> {
    let file = context::parse(text)?;
    let representing = file.referring("PROPERTY_DEFINITION_REPRESENTATION",0);
    let mut out = Vec::new();
    for e in file.all("PROPERTY_DEFINITION") {
        let Some((_,v)) = e.simple() else { continue };
        if v.first().and_then(Value::name).as_deref() != Some("geometric validation property") { continue }
        let of = v.get(2).and_then(Value::reference)
            .ok_or_else(|| Refusal::malformed(e.id,"a validation property that is of nothing"))?;
        let mut p = Property {entity:e.id,of,description:v.get(1).and_then(Value::name).unwrap_or_default(),
            volume:None,area:None,centroid:None};
        for &pdr in representing.get(&e.id).map(|v| &v[..]).unwrap_or(&[]) {
            let rep = file.get(pdr).simple().and_then(|(_,v)| v.get(1)).and_then(Value::reference)
                .ok_or_else(|| Refusal::malformed(pdr,"a property's representation that names none"))?;
            measures(&file,rep,&mut p)?;
        }
        out.push(p);
    }
    Ok(out)
}

/// The measures the representation `#rep` lists, put into `p`; a measure stated twice must agree.
fn measures(file: &File,rep: u32,p: &mut Property) -> Result<(),Refusal> {
    let e = file.get(rep);
    let v = representation(e).ok_or_else(|| Refusal::malformed(rep,format!("a property represented by {}",e.kinds())))?;
    let items = v.get(1).and_then(Value::list).ok_or_else(|| Refusal::malformed(rep,"a representation without its items"))?;
    let mut length = None;
    for item in items {
        let i = item.reference().ok_or_else(|| Refusal::malformed(rep,"a representation's item that is no reference"))?;
        let ie = file.get(i);
        let Some((kind,iv)) = ie.simple() else { continue };
        let name = iv.first().and_then(Value::name).unwrap_or_default();
        match (kind,name.as_str()) {
            ("MEASURE_REPRESENTATION_ITEM","volume measure") => {
                let x = measure(file,i,iv,"VOLUME_MEASURE",3)?;
                put(&mut p.volume,x,i)?;
            }
            ("MEASURE_REPRESENTATION_ITEM","surface area measure" | "wetted area measure") => {
                let x = measure(file,i,iv,"AREA_MEASURE",2)?;
                put(&mut p.area,x,i)?;
            }
            ("CARTESIAN_POINT","centre point") => {
                let mm = match length { Some(l) => l,None => *length.insert(context_length(file,v.get(2),rep)?) };
                let c = iv.get(1).and_then(Value::list).filter(|c| c.len() == 3)
                    .ok_or_else(|| Refusal::malformed(i,"a centre point of other than three coordinates"))?;
                let x: V = std::array::from_fn(|k| c[k].number().unwrap_or(f64::NAN)*mm);
                if x.iter().any(|x| !x.is_finite()) { return Err(Refusal::malformed(i,"a centre point whose coordinates are no numbers")) }
                match p.centroid {
                    Some(c) if c != x => return Err(Refusal::malformed(i,"a centroid stated twice, otherwise")),
                    _ => p.centroid = Some(x),
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// A measure stated once, or again the same.
fn put(slot: &mut Option<f64>,x: f64,i: u32) -> Result<(),Refusal> {
    match *slot {
        Some(y) if y != x => Err(Refusal::malformed(i,format!("a measure stated twice, {y} and {x}"))),
        _ => { *slot = Some(x); Ok(()) }
    }
}

/// A representation's parameters (`name, items, context`), whatever subtype it is.
fn representation<'a,'b>(e: &'b Entity<'a>) -> Option<&'b [Value<'a>]> {
    e.parts.iter().find(|(n,v)| n.ends_with("REPRESENTATION") && v.len() == 3).map(|(_,v)| &v[..])
}

/// The measure item `#i` (`name, value, unit`) of the typed measure `kind`, in millimetres to the
/// power `power`.
fn measure(file: &File,i: u32,v: &[Value],kind: &str,power: i32) -> Result<f64,Refusal> {
    let x = match v.get(1) {
        Some(Value::Typed(k,x)) if *k == kind && x.len() == 1 => x[0].number(),
        _ => None,
    }.filter(|x| x.is_finite()).ok_or_else(|| Refusal::malformed(i,format!("a measure that is no {kind}")))?;
    let u = v.get(2).and_then(Value::reference).ok_or_else(|| Refusal::malformed(i,"a measure that names no unit"))?;
    Ok(x*power_of_length(file,u,power)?)
}

/// Millimetres to the power `power` in the unit `#u`: a derived unit (`DERIVED_UNIT`, `AREA_UNIT`,
/// `VOLUME_UNIT`) whose elements are lengths whose exponents sum to `power`, or a unit of length
/// itself where `power` is 1.
fn power_of_length(file: &File,u: u32,power: i32) -> Result<f64,Refusal> {
    let e = file.get(u);
    let Some(elements) = e.parts.iter().find(|(n,_)| ["DERIVED_UNIT","AREA_UNIT","VOLUME_UNIT"].contains(n))
        .and_then(|(_,v)| v.first()).and_then(Value::list) else {
        let unit = context::unit(file,u)?;
        if unit.quantity != Quantity::Length || power != 1 {
            return Err(Refusal::unsupported(u,format!("a unit ({}) that is no length to the power {power}",e.kinds())))
        }
        return Ok(unit.si*1e3)
    };
    let (mut scale,mut sum) = (1.,0.);
    for el in elements {
        let r = el.reference().ok_or_else(|| Refusal::malformed(u,"a derived unit's element that is no reference"))?;
        let (_,ev) = file.of(Some(r),&["DERIVED_UNIT_ELEMENT"],"a derived unit's element").map_err(|m| Refusal::malformed(r,m))?;
        let named = ev.first().and_then(Value::reference).ok_or_else(|| Refusal::malformed(r,"a derived unit's element without its unit"))?;
        let k = ev.get(1).and_then(Value::number).ok_or_else(|| Refusal::malformed(r,"a derived unit's element without its exponent"))?;
        let unit = context::unit(file,named)?;
        if unit.quantity != Quantity::Length { return Err(Refusal::unsupported(named,"a derived unit of other than lengths")) }
        scale *= (unit.si*1e3).powf(k);
        sum += k;
    }
    if sum != power as f64 { return Err(Refusal::unsupported(u,format!("a derived unit of length to the power {sum}, where {power} is measured"))) }
    Ok(scale)
}

/// Millimetres to the unit of length of the context `ctx` names.
fn context_length(file: &File,ctx: Option<&Value>,rep: u32) -> Result<f64,Refusal> {
    let c = ctx.and_then(Value::reference).ok_or_else(|| Refusal::malformed(rep,"a representation without its context"))?;
    let units = file.get(c).part("GLOBAL_UNIT_ASSIGNED_CONTEXT").and_then(|v| v.first()).and_then(Value::list)
        .ok_or_else(|| Refusal::malformed(c,"a point's representation context that assigns no units"))?;
    let mut length = None;
    for v in units {
        let Some(u) = v.reference() else { return Err(Refusal::malformed(c,"a representation context's unit that is no reference")) };
        if let Ok(unit) = context::unit(file,u) {
            if unit.quantity == Quantity::Length {
                if length.is_some() { return Err(Refusal::malformed(c,"a representation context with two units of length")) }
                length = Some(unit.si*1e3);
            }
        }
    }
    length.ok_or_else(|| Refusal::malformed(c,"a point's representation context without a unit of length"))
}
