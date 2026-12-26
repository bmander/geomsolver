//! **The parts of a file of several solids, each by its name** (#1610): what a document reading one
//! may write, what the file calls it, and where the file stands it — which of four bolts
//! `gearbox.bolt[2]` is.  Asked of the file and not of the drawing, whose solids are only those it
//! reads.
use super::faces::{number, triple};
use crate::json::{object, Json};
use crate::syntax::Program;

/// One part, its lengths in the document's unit, and its place by the file's own origin and axes.
#[derive(Clone, Debug, PartialEq)]
pub struct PartRead {
    /// As the document writes it: `gearbox.input.gear`, `gearbox.bolt[2]`.
    pub name: String,
    /// What the file calls it, and what the last of `name` is made from.
    pub written: String,
    pub volume: f64,
    /// The centre of its volume.
    pub about: [f64; 3],
}

/// The parts of the files `p`'s document uses whose names `asked` takes, in each file's order.
pub fn given_parts(p: &Program, units: crate::units::Units, asked: &dyn Fn(&str) -> bool)
    -> Vec<PartRead> {
    let mm = units.mm_per();
    let mut out = Vec::new();
    if !crate::solid::EVALUATES { return out }
    for name in p.uses_of(None) {
        let Some(g) = p.module_named(name).and_then(|k| p.modules[k].given.as_ref()) else { continue };
        for part in g.parts.iter().filter(|part| part.solid) {
            let name = part.under(name);
            if !asked(&name) { continue }
            let Ok(body) = part.given.body() else { continue };
            // the moments about a point of its own, in its own size, so none is lost to its place
            let (b, h) = (body.brep(), body.brep().size().max(f64::MIN_POSITIVE));
            let c = b.vertices().first().map_or([0.0; 3], |v| v.point());
            let m = crate::brep::props::moments(b, c, h, std::array::from_fn(|k| k < 4));
            // nearer nought than the reading is good to is nought
            let about = std::array::from_fn(|k| match c[k] + h * m[k + 1] / m[0] {
                x if x.abs() < 1e-9 * h => 0.0,
                x => x / mm,
            });
            out.push(PartRead { name, written: part.written.clone(), volume: m[0] / mm.powi(3),
                                about });
        }
    }
    out
}

/// One part in a line: `gearbox.bolt[2], "M6 x 20" in the file; volume 565.5 about (20, 15, 10)`.
pub fn part_text(p: &PartRead) -> String {
    let written = if p.written.is_empty() { "unnamed".to_string() } else { format!("\"{}\"", p.written) };
    format!("{}, {written} in the file; volume {} about {}", p.name, number(p.volume), triple(p.about))
}

pub fn given_parts_json(of: &[PartRead]) -> Json {
    Json::Arr(of.iter().map(|p| object([("name", p.name.as_str().into()),
        ("written", p.written.as_str().into()), ("volume", Json::Num(p.volume)),
        ("about", Json::Arr(p.about.iter().map(|x| Json::Num(*x)).collect()))])).collect())
}
