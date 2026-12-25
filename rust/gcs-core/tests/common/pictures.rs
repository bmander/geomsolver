//! Pictures asked of an elaborated document's solids: what a host pushes on the sketch
//! (`Sketch::derived`), the way `drawing::preview` does, for the tests of what such a picture
//! draws.  A model asks for none, and a `.svd` view is `drawing::render`'s.
use gcs_core::model::DerivedE;
use gcs_core::program::Elaborated;

/// `solid` seen in `plane`, each by its name in the document.
pub fn view(e: &mut Elaborated, solid: &str, plane: &str) {
    ask(e, solid, None, plane, false);
}

/// `solid` cut at the plane `at` and seen in `plane`.
pub fn section(e: &mut Elaborated, solid: &str, at: &str, plane: &str) {
    ask(e, solid, Some(at), plane, false);
}

/// `solid` seen in `plane` with the dimensions that follow from it.
pub fn dimensions(e: &mut Elaborated, solid: &str, plane: &str) {
    ask(e, solid, None, plane, true);
}

fn ask(e: &mut Elaborated, solid: &str, at: Option<&str>, plane: &str, dims: bool) {
    let named = |n: &str| e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`")).idx;
    let (solid, at, plane) = (named(solid), at.map(named), Some(named(plane)));
    let name = format!("picture {}", e.sketch.derived.len());
    e.sketch.derived.push(DerivedE { solid, plane, at, dims, name, class: Default::default() });
}
