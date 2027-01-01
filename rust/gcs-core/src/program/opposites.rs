//! Axes and lines read turned round (#1897), `-std.x` — `flatten::opposites` says what the source
//! writes and what each is known by.  Each is an entity of the drawing worked out from the one it
//! is of (`Sketch::oppose`): no unknown, no row, and never drawn.

use super::resolve::{follow, Resolver};
use super::source_map::SourceMap;
use super::{Code, Diag};
use crate::flatten::Opposite;
use crate::model::{EntKind, EntRef, Sketch};
use crate::syntax::{Name, Named, Ref, Seg};
use std::collections::BTreeMap;

/// The ends of a line turned round, from its first: the line's second, then its first.
pub(super) fn ends(o: &Opposite) -> [Ref; 2] {
    ["p2", "p1"].map(|end| {
        let mut r = o.of.clone();
        r.path.push(Seg::Field(Name::new(end)));
        r
    })
}

/// Each opposite of `kind`, made after everything declared of it, in the order `names` counted
/// them: a line over its line's two points, and an axis that stands as its own once the holds are
/// in (`of`).  One whose line was not built is unbound with it.
pub(super) fn made(sk: &mut Sketch, res: &mut Resolver, map: &mut SourceMap, kind: EntKind,
                   opposites: &BTreeMap<String, Opposite>) {
    for (key, o) in opposites.iter().filter(|(_, o)| o.kind == kind) {
        let e = match kind {
            EntKind::Line => {
                let of = res.lookup(&o.of).filter(|e| e.kind == kind && e.i() < sk.lines.len());
                let Some(of) = of else {
                    res.forget(key);
                    continue;
                };
                let (a, b) = (sk.lines[of.i()].p1 as usize, sk.lines[of.i()].p2 as usize);
                let e = EntRef::line(sk.line(b, a));
                sk.oppose(e, of);
                e
            }
            _ => EntRef::axis(sk.axis([0.0, 0.0, 1.0], key)),
        };
        map.bind(key, e, Named::No);
        res.of.insert(key.clone(), e);
    }
}

/// An axis read turned round that waits for what it is of.
pub(super) struct Waiting<'o> {
    axis: EntRef,
    o: &'o Opposite,
}

/// Each axis read turned round, standing as the one it is of does: those whose own is not made
/// yet, an image's, returned.
pub(super) fn of<'o>(sk: &mut Sketch, res: &Resolver, opposites: &'o BTreeMap<String, Opposite>)
    -> Vec<Waiting<'o>> {
    let axes = opposites.iter().filter(|(_, o)| o.kind == EntKind::Axis);
    axes.filter_map(|(key, o)| {
        let axis = *res.of.get(key)?;
        match axis_of(sk, res, o) {
            Ok(Some(of)) => {
                sk.oppose(axis, of);
                None
            }
            _ => Some(Waiting { axis, o }),
        }
    }).collect()
}

/// `of` those left, a mirrored instance's axes made: one whose own is no axis is said where it is
/// read, unless what it names was refused already.
pub(super) fn of_images(sk: &mut Sketch, res: &Resolver, left: Vec<Waiting>,
                        diags: &mut Vec<Diag>) {
    for w in left {
        let why = match axis_of(sk, res, w.o) {
            Ok(Some(of)) => {
                sk.oppose(w.axis, of);
                continue;
            }
            Ok(None) if diags.iter().any(|d| d.severity() == super::Severity::Error) => continue,
            Ok(None) => "it is not made".to_string(),
            Err(why) => why,
        };
        let what = super::source_map::public_path(&crate::syntax::ref_text(&w.o.of));
        Diag::once(diags, Code::E040, w.o.span, format!("`-{what}` turns no axis round: {why}"));
    }
}

/// The axis `o` is of: `None` where nothing by its name is made, and why it is none.
fn axis_of(sk: &Sketch, res: &Resolver, o: &Opposite) -> Result<Option<EntRef>, String> {
    let Some(e) = res.lookup(&o.of) else { return Ok(None) };
    let e = follow(sk, e, &o.of.path)?;
    match e.kind {
        EntKind::Axis => Ok(Some(e)),
        k => Err(format!("it is {}", k.a())),
    }
}
