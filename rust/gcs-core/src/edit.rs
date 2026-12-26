//! Editing a program: what a gesture on the drawing does to the source.
//!
//! This is the module that makes the source the *document* rather than a view of one.  Every edit
//! here is a **splice** — a few characters replaced in the text somebody wrote — and never a
//! reprint.  That distinction is the whole design:
//!
//! * a reprint would flatten a hand-written `component` into the entities it elaborates to, throw
//!   away every comment, and reflow every line, on the first drag;
//! * a splice rewrites the six characters of one seed and leaves the rest of the file alone.
//!
//! So a gear written as a `Tooth` in a `cycle` stays written that way while its points are
//! dragged, and the panel shows what the author wrote rather than what the solver made of it.
//!
//! Splices run **back to front**, so a span computed before the edit is still valid when its turn
//! comes.  Nothing here re-parses: the caller applies the returned text and elaborates once.

use std::collections::{BTreeMap, BTreeSet};

use crate::lowering::Shape;
use crate::model::{EntKind, EntRef, Sketch};
use crate::program::{Elaborated, Made, Site};
use crate::syntax::{self, num, Decl, Program, Span, Stmt, StmtKind};

mod seeds;
mod unkept;
mod append;
mod entities;
mod solids;
mod datums;
mod remove;
mod dimension;
mod reconcile;
mod component;
mod requests;
mod rebind;
mod words;
mod paste;

pub use seeds::*;
pub use unkept::let_go;
pub use append::*;
pub use entities::*;
pub use solids::*;
pub use datums::*;
pub use remove::*;
pub use dimension::*;
pub use reconcile::*;
pub use component::make_component;
pub use requests::*;
pub use rebind::{binds, rebind, Rebound};
pub use paste::{copy, paste, Clip};
pub use words::{word_text, write_word, WordRequest};

/// What an edit did to the document, and what it costs to take up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Statements were added or removed: the sketch has to be built again.
    Structural,
    /// Only numbers a solve is allowed to move changed.  The topology is untouched, so a caller
    /// holding a compiled plan may keep it.
    Numeric,
    /// Nothing to do, or nothing this edit is able to do.
    None,
}

impl Kind {
    /// The kind's name as a binding reads it: `structural`, `numeric` or `none`.
    pub fn as_str(self) -> &'static str {
        match self {
            Kind::Structural => "structural",
            Kind::Numeric => "numeric",
            Kind::None => "none",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Edit {
    pub text: String,
    pub kind: Kind,
    /// The names a declaration was given, in the order they were made.
    pub names: Vec<String>,
    /// Why, when an edit could not be made.
    pub refused: Option<String>,
    /// Of a gesture let go (`let_go`): what moved that the source cannot record, said with why.
    /// The edit stands: what it can record, it does.
    pub unkept: Option<String>,
    /// What a removal was asked to take and left standing: entities a component made, which have
    /// no statement of their own to delete.
    pub kept: usize,
}

impl Edit {
    fn none(prog: &Program, why: Option<String>) -> Edit {
        Edit {
            text: prog.text().to_string(),
            kind: Kind::None,
            names: Vec::new(),
            refused: why,
            unkept: None,
            kept: 0,
        }
    }

    /// What a gesture's edit came to: the edit, or the document untouched with why it was
    /// refused.  The one shape of every public gesture over a `Result`-returning body.
    fn refused_or(prog: &Program, r: Result<Edit, String>) -> Edit {
        r.unwrap_or_else(|why| Edit::none(prog, Some(why)))
    }

    /// The source with `edits` applied, an edit of the class `kind`.
    fn spliced(prog: &Program, edits: Vec<Splice>, kind: Kind) -> Edit {
        Edit { text: splice(prog.text(), edits), kind, names: Vec::new(), refused: None, unkept: None, kept: 0 }
    }
}

/// Whether a seed is a number a solve may write over: a literal, or one in notation (`3 1/8`,
/// `30deg`) — not an expression, which is the author's arithmetic.
fn writable_seed(text: &str) -> bool {
    crate::expr::is_literal(text)
}

/// A seed written `text` as a solve that left it at `v` (in `units`, an angle in degrees) writes
/// it back: in the unit it was written in, a bare number bare, and the text itself where it reads
/// as `v` already, so a number the solve did not move keeps its spelling (`3/16"`, `3 1/8`).
/// `None` for an expression, which is the author's arithmetic (`writable_seed`).
fn seed_literal(text: &str, v: f64, units: crate::units::Units) -> Option<String> {
    // digits alone are said as every number is (`num`)
    if crate::expr::literal(text).is_some() {
        return Some(num(v));
    }
    let was = crate::expr::literal_in(text, units)?;
    if (was.value - v).abs() <= 1e-12 * was.value.abs().max(v.abs()) {
        return Some(text.to_string());
    }
    Some(match was.unit {
        Some((unit, one)) => format!("{}{unit}", num(v / one)),
        None => num(v),
    })
}

/// One replacement in the source.
#[derive(Clone)]
struct Splice {
    at: Span,
    with: String,
}

impl Splice {
    /// `with` written at `at`, said as a replacement of the whole of `outer`, which holds it — so
    /// where it lands (`splice_landing`) is where `outer` stands in the new text.
    fn within(text: &str, outer: Span, at: Span, with: &str) -> Splice {
        let (lo, hi) = (outer.lo as usize, outer.hi as usize);
        let (a, b) = (at.lo as usize, at.hi as usize);
        Splice { at: outer, with: format!("{}{with}{}", &text[lo..a], &text[b..hi]) }
    }
}

/// Apply a set of replacements, back to front so earlier spans stay valid.
fn splice(text: &str, edits: Vec<Splice>) -> String {
    splice_landing(text, edits).0
}

/// `splice`, and where each replacement landed in the new text, in the order `edits` gave them:
/// its text's span there, or `None` where its span named no place in `text`.  Two at one place
/// stand in the new text the other way round from the order given.
fn splice_landing(text: &str, edits: Vec<Splice>) -> (String, Vec<Option<Span>>) {
    let mut order: Vec<usize> = (0..edits.len()).collect();
    order.sort_by_key(|&k| std::cmp::Reverse(edits[k].at.lo));
    let mut out = text.to_string();
    let mut landed: Vec<Option<Span>> = vec![None; edits.len()];
    for k in order {
        let e = &edits[k];
        let (lo, hi) = (e.at.lo as usize, e.at.hi as usize);
        if lo > hi || hi > out.len() || !out.is_char_boundary(lo) || !out.is_char_boundary(hi) {
            continue; // a span that does not name a place in this text edits nothing
        }
        out.replace_range(lo..hi, &e.with);
        // every replacement made so far stands at or past this one's end: moved by what it grew
        let by = e.with.len() as i64 - (hi - lo) as i64;
        for l in landed.iter_mut().flatten() {
            *l = Span::new((l.lo as i64 + by) as usize, (l.hi as i64 + by) as usize);
        }
        landed[k] = Some(Span::new(lo, lo + e.with.len()));
    }
    (out, landed)
}

/// Where the line holding byte `at` of `text` starts.
fn line_start(text: &str, at: usize) -> usize {
    text[..at].rfind('\n').map_or(0, |k| k + 1)
}

/// Whether a statement is one of the root component's own.
///
/// Not the same question as "is it reached once".  A component instantiated a single time makes
/// one entity, so its pose is unambiguous and a seed *can* be written back — but the statement is
/// the *component's*, and deleting it would edit a reusable thing on behalf of a gesture that
/// named one entity.  So writeback asks "reached once" and deletion asks this.
fn in_root(prog: &Program, id: crate::syntax::StmtId) -> bool {
    prog.root().body.iter().any(|s| s.id == id)
}

fn decl_of<'a>(prog: &'a Program, site: &Site) -> Option<&'a Decl> {
    match &prog.stmt(site.stmt)?.kind {
        StmtKind::Decl(d) => Some(d),
        _ => None,
    }
}
