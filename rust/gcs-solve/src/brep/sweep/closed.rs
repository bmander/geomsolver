//! A body's sweeps of the closed class (`solid::closed_class`, #721) built by this kernel: nodes of
//! the body's own graph (`cad::StaticRecipe::graph`, #1068 G4) — each sweep a `Swept` node over its
//! tool's, each placement a `Placed` node over it, the body cutting them — which the plan builds
//! only where what is left of the blank reaches, by the first of the kernel's rules whose
//! precondition holds (the toolpath's pieces, the one arrangement of #735, the shadow, the clip,
//! the reach trim) or its own road. No sheet is fitted, no sector laid out. What is here is the
//! bar and tolerance the drawing writes such a node at, and a refusal said in the drawing's words.
use super::Prepared;
use crate::brep::recipe::plan;
use crate::model::Sketch;
use crate::solid::admission::Class;
use crate::solid::closed_class;
use crate::solid::export::{ExportRefusal,Stage};

/// How finely the tool is meshed for its membership (mm): a polyhedral tool's mesh is its faces, so
/// the bar is a cell's margin of doubt about its boundary, not a fit.
pub const MEMBERSHIP_BAR: f64 = 2e-3;
/// The arrangement's tolerance (mm): the kernel's split's own (`swept::sector::SPLIT_TOL`).
pub const ARRANGED: f64 = crate::solid::sector::SPLIT_TOL;

/// **A refusal of body `body`'s graph said in the drawing's words** (`plan::Refusal`): at a node
/// of a closed sweep's chain, the sweep's own refusal by the class's row and its witness — or, for a
/// tool admitted for the contact's road which refuses it too, the refusal of the class asked first,
/// which names what stops it; any other the kernel's, by the body.
pub fn refused(sk: &Sketch,body: usize,prepared: &Prepared,r: plan::Refusal) -> ExportRefusal {
    let of = prepared.sweep_at(sk,r.node);
    let Some((k,Class::Closed(found))) = of.map(|k| (k,&prepared.classes[k])) else {
        return ExportRefusal::at(Stage::Split,format!("`{}`: {r}",sk.solids[body].name))
    };
    let name = &sk.solids[prepared.distinct[k]].name;
    let u = match r.why {
        plan::Why::Swept(u) => u,
        plan::Why::Kernel(e) => return ExportRefusal::at(Stage::Split,format!("`{}`: less `{name}`: {}",sk.solids[body].name,e.msg)),
    };
    // (a tool admitted for the contact's road, which refuses it too: the refusal of the class
    // asked first stands, which names what stops it)
    if let (crate::brep::swept::closed::Unbuilt::Curved {..} | crate::brep::swept::closed::Unbuilt::Folded {..},Some(first)) = (&u,&found.first) {
        return ExportRefusal::from(crate::solid::admission::Error::Refused(first.clone()))
    }
    let (condition,message,at) = closed_class::said(u,&found.tool_name);
    let at = at.filter(|p| p.iter().all(|x| x.is_finite()))
        .map_or(String::new(),|p| format!(" at ({:.4}, {:.4}, {:.4}) mm",p[0],p[1],p[2]));
    ExportRefusal::at(Stage::Split,format!("`{}`: less `{name}` ({}: {}): {message}{at}",sk.solids[body].name,
        condition.code(),crate::solid::admission::rule(condition)))
}

/// **Sweep `swept` built whole, as a solid of its own** (#243): its recipe, the sweep's node over its
/// tool's (`cad::recipe_static`), built by the kernel's own door; a refusal said as a cut of it is,
/// at its witness where it has one.
pub fn alone(sk: &Sketch,swept: usize,recipe: &crate::brep::recipe::Recipe) -> Result<crate::brep::topo::Brep,ExportRefusal> {
    plan::Plan::new(recipe,plan::Mode::asked()).built().map_err(|r| {
        let name = &sk.solids[swept].name;
        let (u,tool) = match (&r.why,&sk.solids[swept].def) {
            (plan::Why::Swept(u),crate::model::SolidDef::Swept {source,..}) => (u.clone(),&sk.solids[*source as usize].name),
            _ => return ExportRefusal::at(Stage::Blank,format!("`{name}`: {r}")),
        };
        let (_,message,at) = closed_class::said(u,tool);
        let at = at.filter(|p| p.iter().all(|x| x.is_finite()))
            .map_or(String::new(),|p| format!(" at ({:.4}, {:.4}, {:.4}) mm",p[0],p[1],p[2]));
        ExportRefusal::at(Stage::Blank,format!("`{name}`: {message}{at}"))
    })
}
