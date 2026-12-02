//! A body cut by sweeps of the closed class (`solid::closed_class`, #721) built by this kernel: its
//! sweeps written as nodes of one graph (#1068 G4) — the blank so far a leaf, each closed sweep a
//! `Swept` node at each placement, the body cutting them its root — and the graph built by what its
//! root needs (`brep::recipe::plan`): each sweep built only where the blank reaches, by the first
//! rule whose precondition holds (the toolpath's pieces, the one arrangement of #735, the shadow,
//! the clip, the reach trim) or its own road. No sheet is fitted, no sector laid out.
use super::{Prepared,Say};
use crate::brep::recipe::{self,plan,Named,Node,Recipe};
use crate::brep::topo::Brep;
use crate::model::Sketch;
use crate::solid::admission::Class;
use crate::solid::cad::StaticRecipe;
use crate::solid::closed_class;
use crate::solid::export::{ExportRefusal,Stage,Tolerance};
use std::sync::Arc;

/// How finely the tool is meshed for its membership (mm): a polyhedral tool's mesh is its faces, so
/// the bar is a cell's margin of doubt about its boundary, not a fit.
const MEMBERSHIP_BAR: f64 = 2e-3;
/// The arrangement's tolerance (mm): the kernel's split's own (`swept::sector::SPLIT_TOL`).
const ARRANGED: f64 = crate::solid::sector::SPLIT_TOL;

/// Whether every sweep of the body was admitted to the closed class.
pub fn all(prepared: &Prepared) -> bool { prepared.classes.iter().all(|c| matches!(c,Class::Closed(_))) }

/// The body: its blank less each closed sweep, at each placement, the graph built by its plan.
pub fn cut(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,_tolerance: Option<Tolerance>,say: &Say)
    -> Result<Brep,ExportRefusal> {
    if !all(prepared) { return Err(ExportRefusal::at(Stage::Admission,format!("`{}` cuts a sweep of no closed class",sk.solids[body].name))) }
    cut_on(sk,body,recipe,prepared,prepared.blank.clone(),say)
}

/// Which closed sweep of `prepared` a node of `Graph::recipe` cuts: its index among the distinct
/// sweeps, and the sweep's solid.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub struct Of { pub k: usize,pub swept: usize }

/// **A body's closed sweeps as nodes** (#1068 G4): `solid` — the blank, or the body as the other
/// classes' sweeps left it — a leaf (node 0), and for each closed sweep at each of its placements, in
/// the order the recipe lists them, its tool a leaf and its sweep a `Swept` node: under a constant
/// twist the tool and its screw placed where the body cuts it, the blank left where it stands;
/// under any other motion the sweep in its own frame and a `Placed` node carrying it there (the plan
/// carries the blank back into the sweep's frame, cuts there and carries the answer out, #880 K2).
/// The root, last, the body cutting each in turn.
pub struct Graph { pub recipe: Recipe,pub of: std::collections::BTreeMap<i64,Of> }

/// `solid` less the closed sweeps of `prepared` as one graph (`Graph`).
pub fn graph(sk: &Sketch,recipe: &StaticRecipe,prepared: &Prepared,solid: Brep) -> Graph {
    let scale = prepared.field.scale();
    let leaf = |id: i64,name: String,b: Brep| Named {id,name,said:None,
        node:Node::Given(recipe::Given {digest:plan::digest(&b),brep:Arc::new(b),by:[0.;3]})};
    let mut nodes = vec![leaf(0,"blank".into(),solid)];
    let (mut cut,mut of) = (Vec::new(),std::collections::BTreeMap::new());
    for (k,&swept) in prepared.distinct.iter().enumerate() {
        let Class::Closed(found) = &prepared.classes[k] else { continue };
        let name = &sk.solids[swept].name;
        for (j,c) in recipe.sweeps.iter().filter(|c| c.swept == swept).enumerate() {
            let id = nodes.len() as i64;
            let matrix = crate::solid::cad::placement_matrix(c.pose,scale);
            let place = crate::brep::geom::Rigid::from_rows(&matrix);
            let (tool,path,placed) = match found.screw() {
                Some(screw) => (found.tool.moved(&place),crate::brep::trajectory::Trajectory::Twist(screw.moved(&place)),false),
                None => (found.tool.clone(),found.path.clone(),true),
            };
            nodes.push(leaf(id,format!("{}.{j}",found.tool_name),tool));
            nodes.push(Named {id:id+1,name:format!("{name}.{j}"),said:None,node:Node::Swept(recipe::Swept {tool:id,path,
                roll:found.roll,bar:Some(MEMBERSHIP_BAR),tol:ARRANGED})});
            let last = match placed {
                true => {
                    nodes.push(Named {id:id+2,name:format!("{name}.{j}.placed"),said:None,node:Node::Placed {source:id+1,matrix}});
                    id+2
                }
                false => id+1,
            };
            for n in id..=last { of.insert(n,Of {k,swept}); }
            cut.push(last);
        }
    }
    let root = nodes.len() as i64;
    nodes.push(Named {id:root,name:"body".into(),said:None,
        node:Node::Body(recipe::Body {stock:0,cut,floor:ARRANGED,..Default::default()})});
    Graph {recipe:Recipe {root,nodes},of}
}

/// `solid` — the blank, or the body as the other classes' sweeps left it — less each closed sweep
/// of the body, at each placement: the graph (`graph`) built by its plan, each sweep only where
/// what is left of the blank reaches.
pub fn cut_on(sk: &Sketch,body: usize,recipe: &StaticRecipe,prepared: &Prepared,solid: Brep,say: &Say)
    -> Result<Brep,ExportRefusal> {
    let clock = crate::clock::Instant::now();
    let graph = graph(sk,recipe,prepared,solid);
    // (the faces named as the tool's: the export names them by the document's statements)
    let mut built = plan::Plan::new(&graph.recipe,plan::Mode::asked()).unnamed();
    let solid = built.built().map_err(|r| {
        let Some(&Of {k,swept}) = graph.of.get(&r.node) else {
            return ExportRefusal::at(Stage::Split,format!("`{}`: {r}",sk.solids[body].name))
        };
        let (name,Class::Closed(found)) = (&sk.solids[swept].name,&prepared.classes[k]) else { unreachable!("a closed sweep") };
        let u = match r.why {
            plan::Why::Swept(u) => u,
            plan::Why::Kernel(e) => return ExportRefusal::at(Stage::Split,format!("`{}`: less `{name}`: {}",
                sk.solids[body].name,e.msg)),
        };
        // (a tool admitted for the contact's road, which refuses it too: the refusal of the
        // class asked first stands, which names what stops it)
        if let (crate::brep::swept::closed::Unbuilt::Curved {..} | crate::brep::swept::closed::Unbuilt::Folded {..},Some(first)) = (&u,&found.first) {
            return ExportRefusal::from(crate::solid::admission::Error::Refused(first.clone()))
        }
        let (condition,message,at) = closed_class::said(u,&found.tool_name);
        let at = at.map_or(String::new(),|p| format!(" at ({:.4}, {:.4}, {:.4}) mm",p[0],p[1],p[2]));
        ExportRefusal::at(Stage::Split,format!("`{}`: less `{name}` ({}: {}): {message}{at}",sk.solids[body].name,
            condition.code(),crate::solid::admission::rule(condition)))
    })?;
    let by: Vec<String> = built.taken().iter().filter(|t| graph.of.contains_key(&t.node))
        .map(|t| format!("{}: {}",graph.recipe.nodes[t.node as usize].name,match t.by {
            plan::By::Own => "its own road".to_string(),plan::By::Rule(r) => format!("{r:?}"),
        })).collect();
    (say.stage)(&format!("{} closed cuts made as one graph ({}): {} faces ({:?})",graph.recipe.nodes.last().map_or(0,|n| match &n.node {
        Node::Body(b) => b.cut.len(),_ => 0 }),by.join(", "),solid.faces.len(),clock.elapsed()));
    (say.mark)(Stage::Reach);
    (say.mark)(Stage::Split);
    Ok(solid)
}
