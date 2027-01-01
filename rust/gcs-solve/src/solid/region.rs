//! **A region as a solid** (§6.9, §6.21): `solid(R)` is the points inside the set `R`, each bound
//! its body put on the probe one term (`SolidDef::Region`).  Its terms share one axis, so the solid
//! is a revolution of one region in the half-plane through that axis — the **meridian**, made by
//! the kernel's exact line-and-arc Booleans (`brep::planar`) — and every evaluator reads that:
//! the exact solid a `revolve` of its profile (`brep::recipe::region_profile`), the field its
//! revolved region (`RevolvedRegion::of_meridian`), the facets its polygon turned once.
//!
//! A region whose terms share no axis is read point by point instead (`general`), and either may be
//! built exactly another way (`Route`): this module says which, and remembers each reading.
use crate::model::{Sketch, SolidDef};
use std::rc::Rc;

pub(super) mod general;
mod meridian;
pub mod offsets;
pub use general::general;
pub(crate) use general::{closes, line_of, measure_at, measure_of, planes_about};
pub use meridian::{Meridian, Refusal};
pub(crate) use meridian::face_polys;

/// The meridian of region solid `solid`, from its terms as the drawing stands: refused where its
/// terms share no axis (a ball off it, a cone about another line, a plane not square to it),
/// where they leave no material, or where they leave material without end.  Remembered against
/// what it reads (`Caches::meridian`).
pub fn meridian(sk: &Sketch, solid: usize) -> Result<Rc<Meridian>, String> {
    folded(sk, solid).map_err(|r| r.why)
}

/// `meridian`, with its refusal said whole.
fn folded(sk: &Sketch, solid: usize) -> Result<Rc<Meridian>, Refusal> {
    // a region reading a body's faces is refused by its own terms, whatever the body: its key
    // need not walk the body, and through it every other round of it (#197)
    let faces = matches!(&sk.solids.get(solid).map(|s| &s.def), Some(SolidDef::Region { terms, .. })
        if super::faces::terms_read_faces(terms));
    let key = if faces {
        super::MemoKey::own(sk, solid, Vec::new())
    } else {
        super::MemoKey::of(sk, solid)
    };
    sk.caches.meridian.get_or(solid, key, || meridian::fold(sk, solid).map(Rc::new))
}

/// Region solid `solid` read in general position, where its meridian refused for a reason a
/// reading point by point answers (its terms share no axis): that reading, or why it is none.
/// `None` where the meridian reads it or refuses it outright.  Remembered against what it reads
/// (`Caches::general`): its own terms and the strata of the bodies whose faces it reads
/// (`faces::cached`'s) — a key over the bodies' every term
/// walks each other round of them, for each (#197).
pub(crate) fn in_general_position(sk: &Sketch, solid: usize)
    -> Option<Result<crate::solid::field::RegionField, String>> {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(solid).map(|s| &s.def) else {
        return None;
    };
    // a set with no end kept with a body is read point by point, its end the body's (#953,
    // #1870): never folded about an axis, where it would be refused for having none
    if super::defined::kept_endless(sk, solid) {
        return Some(general(sk, solid));
    }
    let key = match super::faces::strata(sk, terms) {
        Ok(strata) => super::MemoKey::own(sk, solid, strata),
        Err(_) => super::MemoKey::of(sk, solid),
    };
    sk.caches.general.get_or(solid, key, || match folded(sk, solid) {
        Ok(_) => None,
        Err(r) if r.outright => None,
        Err(_) => Some(general(sk, solid)),
    })
}

/// Whether region solid `solid` is read in general position, and that reading made.
pub fn in_general(sk: &Sketch, solid: usize) -> bool {
    in_general_position(sk, solid).is_some_and(|g| g.is_ok())
}

/// A region solid's reading as `validate` asks it: its meridian, or else its reading in general
/// position, or the meridian's refusal.  What a round took off a body is read by the construction
/// that takes them all off it, which reads each region where it holds the body to them
/// (`unrounded::gate`): once built (`unrounded::known`), it is readable, and is not read a second
/// time, which over a file's splines is most of the work.
pub fn readable(sk: &Sketch, solid: usize) -> Result<(), String> {
    if super::unrounded::known(sk, solid) {
        return Ok(());
    }
    form(sk, solid).map(|_| ())
}

/// How region solid `solid` is read, as the field and the facets ask it: its meridian, or else
/// point by point (`general`); refused where neither reads it, with the meridian's refusal or the
/// reading's.
pub enum Form {
    Meridian(Rc<Meridian>),
    General(crate::solid::field::RegionField),
    /// A developable panel's band (#645), built from the panel's rulings (`solid::sheet`).
    Sheet(Rc<super::sheet::Band>),
    /// The inside of a closed shell (#953), its panels and faces sewn (`solid::enclosed`).
    Enclosed(Rc<super::enclosed::Shell>),
}

/// Region solid `solid`'s `Form`.
pub fn form(sk: &Sketch, solid: usize) -> Result<Form, String> {
    if let Some(band) = super::sheet::band(sk, solid, super::REPORT_UNIT) {
        return band.map(Form::Sheet);
    }
    if let Some(shell) = super::enclosed::built(sk, solid, super::REPORT_UNIT) {
        return shell.map(Form::Enclosed);
    }
    match in_general_position(sk, solid) {
        Some(g) => g.map(Form::General),
        None => meridian(sk, solid).map(Form::Meridian),
    }
}

/// **Which construction builds a region solid** — the one answer every reader of it matches: the
/// recipe (`cad`), whether its boundary is the field's (`has_sweep`), the facets (`document`).
/// A region on one axis is its meridian turned; one read in general position that is a face
/// carried over an interval of a constant twist is the kernel's carried profile (#846); else one
/// is built by an entry of the lowering table where one recognises it (a region over a body's
/// faces, #194), else by the common of its terms where each is a primitive (#238), else by the
/// field alone.  An entry that recognises a region and refuses it leaves it the field's, its
/// refusal said.
#[derive(Clone)]
pub enum Route {
    /// Its terms share an axis: its meridian, turned once about it.
    Meridian(Rc<Meridian>),
    /// Over a body's faces: the lowering table's pieces (none: it holds nowhere), or why the
    /// entry that recognised it refuses it.
    Lowered(Result<Rc<Vec<super::lowering::Piece>>, super::lowering::Refusal>),
    /// In general position: the common of its terms' primitives, or why that construction
    /// refuses it.
    Bounded(Result<Rc<super::bounded::Bounded>, String>),
    /// Within reach of a body: the body and what lies within reach of each face, edge and corner
    /// glued to it, or why that construction refuses it.
    Grown(Result<Rc<super::grown::Grown>, String>),
    /// In general position, read by the field alone: why no exact construction is made of it.
    Field(String),
    /// A developable panel's band (#645): faceted from the panel's rulings, its exact ruled walls
    /// not yet written to STEP.
    Sheet(Rc<super::sheet::Band>),
    /// A face carried over an interval of a constant twist (#846): the kernel's carried profile,
    /// or why it is refused.
    Carried(Result<Rc<super::carried::Carried>, String>),
    /// The inside of a closed shell (#953): its panels and faces sewn.
    Enclosed(Rc<super::enclosed::Shell>),
    /// What a round took off a body's edge, or filled of a foot (#993): given back or taken away with
    /// every other round taken off that body, by one construction of the body (`unrounded`), or why
    /// that construction refuses it.
    Unrounded(Result<Rc<super::unrounded::Unrounded>, String>),
}

impl Route {
    /// Whether its boundary is the field's alone: no exact construction builds it.
    pub fn field_only(&self) -> bool {
        self.refusal().is_some()
    }

    /// Why no exact construction builds it, where none does (`field_only`): the refusal of the
    /// entry that recognised it, or that none recognises it.
    pub fn refusal(&self) -> Option<&str> {
        match self {
            Route::Lowered(Err(e)) => Some(&e.why),
            Route::Field(why) | Route::Bounded(Err(why)) | Route::Grown(Err(why))
                | Route::Carried(Err(why)) | Route::Unrounded(Err(why)) => Some(why),
            _ => None,
        }
    }

    /// Whether what refused it showed that no such shape exists (`lowering::Refusal`).
    pub fn impossible(&self) -> bool {
        matches!(self, Route::Lowered(Err(e)) if e.impossible)
    }

    /// The solid whose recipe node its own reads, where it reads one: a body grown's body, but
    /// where that is given built (`grown::Grown`).
    pub fn built_on(&self) -> Option<u32> {
        match self {
            Route::Grown(Ok(g)) => g.body(),
            _ => None,
        }
    }

    /// The lowering table's pieces, where it is that entry's and built.
    pub fn pieces(&self) -> Option<&Rc<Vec<super::lowering::Piece>>> {
        match self {
            Route::Lowered(Ok(p)) => Some(p),
            _ => None,
        }
    }
}

/// Whether solid `solid` is a region lowered to nothing, a term of no body: a round over faces that
/// never meet, or the fill of an edge that is convex.
pub(crate) fn nowhere(sk: &Sketch, solid: usize) -> bool {
    matches!(sk.solids[solid].def, SolidDef::Region { .. })
        && route(sk, solid).ok().is_some_and(|r| r.pieces().is_some_and(|p| p.is_empty()))
}

/// Region solid `solid`'s `Route`; refused where it is not read at all (`readable`'s refusal), or
/// is no region.  Each construction is remembered where it is built (`Caches::meridian`,
/// `Caches::general`, `Caches::lowering`, `Caches::bounded`).
pub fn route(sk: &Sketch, solid: usize) -> Result<Route, String> {
    let s = sk.solids.get(solid).ok_or("no such solid")?;
    let SolidDef::Region { terms, .. } = &s.def else {
        return Err(format!("`{}` is not a region", s.name));
    };
    match form(sk, solid)? {
        Form::Meridian(m) => Ok(Route::Meridian(m)),
        Form::Sheet(b) => Ok(Route::Sheet(b)),
        // the inside of a closed shell (#953): sewn, never read point by point
        Form::Enclosed(s) => Ok(Route::Enclosed(s)),
        Form::General(_) => {
            if let Some(c) = super::carried::built(sk, solid) {
                return Ok(Route::Carried(c));
            }
            if let Some(u) = super::unrounded::built(sk, solid) {
                return Ok(Route::Unrounded(u));
            }
            if let Some(l) = super::lowering::lowered(sk, solid) {
                return Ok(Route::Lowered(l));
            }
            if let Some(g) = super::grown::built(sk, solid) {
                return Ok(Route::Grown(g));
            }
            if let Some(b) = super::bounded::built(sk, solid) {
                return Ok(Route::Bounded(b));
            }
            let what = if super::faces::terms_read_faces(terms) {
                "a region over a body's faces that no entry of the lowering table builds"
            } else {
                "a region in general position over a sum of measurements, an offset or a wide cone"
            };
            Ok(Route::Field(format!("{what} is read by the field; no exact construction is made of \
                                     it yet")))
        }
    }
}
