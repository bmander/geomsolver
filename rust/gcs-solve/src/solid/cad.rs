//! Solved analytic construction data for a native CAD host. No meshed surfaces,
//! filesystem access or kernel dependency enters the core through this interface.
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{EntKind,EntRef,Sense,Sketch,SolidDef};
use crate::brep::recipe::{self as recipe,Edge,Node,Recipe,Section,Stroke,Writer};
use std::collections::{BTreeMap,BTreeSet};

/// How far from a revolution's axis an endpoint is read as on it, whenever an export reads the
/// solved model into fields, contacts or its admission (the tolerance a revolved snapshot takes).
pub const AXIS_TOLERANCE: f64 = 1e-10;
/// Poses a material evaluator caches per sweep while an export judges its cells and its mesh.
pub const POSE_CACHE: usize = 4096;

/// Model length units to millimetres, which every native export is written in.
pub fn millimetres(sk: &Sketch) -> f64 { sk.units.mm_per() }

/// A motion that carries a section (model units), as the recipe writes it by `w`: a point moved
/// and scaled, a direction as it is, a length scaled (a family's `carry`, a carried profile's, #846).
pub(super) fn carry(c: crate::brep::geom::Carry,w: &Writer) -> crate::brep::geom::Carry {
    use crate::brep::geom::Carry;
    match c {
        Carry::Screw {center,axis,angle,advance} => Carry::Screw {center:w.point(center),axis,angle,advance:advance*w.scale},
        Carry::Line {delta} => Carry::Line {delta:delta.map(|x| x*w.scale)},
    }
}
fn ids(v: &[u32]) -> Vec<i64> { v.iter().map(|&o| o as i64).collect() }

/// Row-major 3x4 native placement. Rotation is dimensionless; only the
/// translation changes from model length units to millimetres.
pub fn placement_matrix(pose: crate::envelope::Motion,scale: f64) -> [f64;12] {
    let columns: [[f64;3];3] = std::array::from_fn(|i| {
        let mut v = [0.;3]; v[i] = 1.; pose.vector(v)
    });
    let origin = pose.point([0.;3]);
    std::array::from_fn(|i| {
        let (row,column) = (i/4,i%4);
        if column == 3 { origin[row]*scale } else { columns[column][row] }
    })
}

/// An immutable, millimetre-valued DAG of the selected solid's current solved
/// geometry. Unsupported operations fail before a host receives a partial recipe.
/// Native construction must additionally validate its analytic profiles and solids.
pub fn recipe(sk: &Sketch,root: usize) -> Result<Recipe,String> {
    Ok(recipe_with(sk,root,false,None)?.recipe)
}

/// **Sweep `swept`'s tool as the kernel reads it** (#721 F1c): its recipe built into a B-rep
/// (millimetres), the tool every class reads, remembered against what the tool reads
/// (`Caches::tool`, by the tool: every sweep of it shares it, and a sweep's motion or roll moved
/// keeps it); a mirrored instance's, swept from outside it, its image (`image`, #1835); why not where
/// the drawing writes no recipe of it or the kernel builds none.
pub fn tool_brep(sk: &Sketch,swept: usize) -> Result<std::sync::Arc<crate::brep::topo::Brep>,String> {
    let SolidDef::Swept {source,..} = &sk.solids[swept].def else { return Err(format!("`{}` is no sweep",sk.solids[swept].name)) };
    let source = *source as usize;
    if sk.reads_reflected(source,swept) { return image(sk,source) }
    sk.caches.tool.get_or(source,super::MemoKey::of(sk,source),|| {
        let name = &sk.solids[source].name;
        built(sk,source,RecipeOf::default(),|r| crate::brep::recipe::build(r))?.map(std::sync::Arc::new)
            .map_err(|e| format!("`{name}` builds no boundary to read: {e}"))
    })
}

/// **Mirrored solid `o` as whatever stands outside its instance reads it** (#1835, millimetres): the
/// B-rep its recipe builds where its preimage stands, reflected as the instance is published
/// (`Sketch::mirror_of`).  A recipe writes it as the solid it is (`Walk::emit`), a sweep reads it as
/// its tool.  Refused where a sweep is in it: one is not reflected yet.
pub(crate) fn image(sk: &Sketch,o: usize) -> Result<std::sync::Arc<crate::brep::topo::Brep>,String> {
    let name = || sk.solid_name(o);
    if contains_sweep(sk,o) { return Err(unreflected(&name())) }
    let m = reflection(sk,o).ok_or_else(|| format!("`{}`: its mirror's plane is not there",name()))?;
    sk.caches.image.get_or(o,super::MemoKey::image(sk,o,&m),|| {
        let built = built(sk,o,RecipeOf::default(),|r| crate::brep::recipe::build(r))?.map_err(|e| format!("`{}` builds no boundary to read: {e}",name()))?;
        built.reflected(&m).map(std::sync::Arc::new).map_err(|e| format!("`{}` mirrored: {e}",name()))
    })
}

/// The recipe of sweep `swept`'s tool `source`, one node of its image where it is read reflected.
pub(crate) fn tool_recipe(sk: &Sketch,swept: usize,source: usize) -> Result<Recipe,String> {
    if !sk.reads_reflected(source,swept) { return recipe(sk,source) }
    let node = Node::Given(recipe::Given::of(image(sk,source)?));
    Ok(Recipe {root:source as i64,nodes:vec![recipe::Named {id:source as i64,name:sk.solids[source].name.clone(),said:None,node}]})
}

/// The reflection mirrored solid `o` is published by (`Sketch::mirror_of`), in millimetres.
pub(crate) fn reflection(sk: &Sketch,o: usize) -> Option<crate::brep::geom::Rigid> {
    let scale = millimetres(sk);
    sk.mirror_of(o).map(|m| crate::brep::geom::Rigid {r:m.r,t:m.t.map(|x| x*scale)})
}

/// Why a mirrored instance's solid `name` with a sweep in it is not built.
pub(crate) fn unreflected(name: &str) -> String {
    format!("`{name}` is a mirrored instance's solid with a sweep in it, and a sweep is not reflected yet")
}

/// `recipe` written about another origin: every point it carries less `by` (millimetres) — a
/// profile's edges' ends, centres and poles, a placement's translation (`t + R by − by`) — and
/// every direction as it was; a point that only places a plane or a line put where its plane or
/// line comes nearest the new origin (`brep::recipe::Writer`). A kernel building a solid far from
/// the world's origin builds it about its own instead.
pub fn recipe_about(sk: &Sketch,root: usize,by: [f64;3]) -> Result<Recipe,String> {
    Ok(recipe_with(sk,root,false,Some(by))?.recipe)
}

/// `recipe_about` of body `root` as its statements write it (#961): its stock, unions, cuts and
/// commons, and what reads its faces (a round's fill and cut, the stratum) left out — never
/// lowered, so a body rounded all over is read as cheaply as one with no round.
pub fn recipe_of_terms(sk: &Sketch,root: usize,by: [f64;3]) -> Result<Recipe,String> {
    Ok(recipe_walk(sk,root,RecipeOf {about:Some(by),terms:true,..Default::default()})?.0.recipe)
}

/// One continuous sweep a static recipe left out of a body's cuts: the swept
/// solid and the pose (model units) at which the body subtracts it, composed
/// from the placements between the body and the sweep.
#[derive(Clone,Debug)]
pub struct SweptCut {
    pub swept: usize,
    pub pose: crate::envelope::Motion,
    /// What the faces this cut leaves are named under (`brep::topo::NAMED`): the cut operand's
    /// own name, the outermost placement's, as `solid::exact` keys a placed copy (#212).
    pub key: String,
}

/// **A body's graph, and its static remainder read off it** (#1068 G4). The drawing's lowering
/// writes every cut that is a continuous sweep, or a placed copy of one, as nodes of the body's
/// graph (`graph`): the sweep a `Swept` node over its tool's (`sweep_node`), each placement a
/// `Placed` node over it, and the body cutting them a body whose stock is the body as its other
/// terms make it (`static_id`). What a host that builds the sweeps another way reads is that
/// stock's own graph (`recipe`, its root the body's id), and the cuts the body makes of sweeps,
/// each as the drawing places it (`sweeps`, in the order the body cuts them). The root and its
/// stock must be static, and a sweep may not be added to a body, since material this host
/// classifies is only ever removed from a static blank. `graph` says why where a sweep cannot be
/// written as a node (its motion has no trajectory the kernel reads): the static remainder is
/// read all the same.
#[derive(Clone,Debug)]
pub struct StaticRecipe {
    pub recipe: Recipe,
    pub sweeps: Vec<SweptCut>,
    pub graph: Result<Recipe,String>,
}

impl Default for StaticRecipe {
    fn default() -> StaticRecipe {
        StaticRecipe {recipe:Recipe::default(),sweeps:Vec::new(),graph:Err("no body was lowered".into())}
    }
}

/// The id of body `body`'s stock in its graph, where it cuts sweeps (`StaticRecipe::graph`): the
/// body as its other terms make it, which no solid of the drawing is, so no solid's id.
pub fn static_id(body: usize) -> i64 { -(body as i64)-1 }

pub fn recipe_static(sk: &Sketch,root: usize) -> Result<StaticRecipe,String> {
    recipe_with(sk,root,true,None)
}

/// Body `body`'s late set `v` with the lowered regions a recipe builds as one together (`Walk::lump`),
/// each beside those it stands for (itself among them; none, a term of its own), for `recipe_over`.
pub(crate) fn lumped(sk: &Sketch,body: usize,v: Vec<u32>) -> Vec<(u32,Vec<u32>)> {
    let mut walk = Walk::new(sk,true);
    walk.lump(body,v).into_iter().map(|o| (o,walk.groups.remove(&(o as usize)).unwrap_or_default())).collect()
}

/// A late term of body `of` (a round of its edges) built on its own (`recipe_over`): `made`, the body as
/// its other terms make it (millimetres), and the regions the term stands for (`lumped`).
#[derive(Clone,Copy)]
pub(crate) struct Over<'a> { pub of: usize,pub made: &'a std::sync::Arc<crate::brep::topo::Brep>,pub members: &'a [u32] }

/// **The recipe of `root`, a late term of a body** that the body's own recipe does not hold — a body of
/// swept material is no recipe (`export::combine`): the body `over` made stands in it as the solid it
/// was built, for a rolled round to be rolled against (#904).
pub(crate) fn recipe_over(sk: &Sketch,root: usize,over: Over) -> Result<Recipe,String> {
    let (body,made) = (over.of,over.made);
    let mut recipe = recipe_walk(sk,root,RecipeOf {static_only:true,over:Some(over),..Default::default()})?.0.recipe;
    let reads = |n: &recipe::Named| matches!(&n.node,Node::Lowered(l) if l.stratum.as_ref().is_some_and(|b| b.stock == static_id(body)));
    if recipe.nodes.iter().any(reads) {
        recipe.nodes.insert(0,recipe::Named {id:static_id(body),name:sk.solids[body].name.clone(),said:None,
            node:Node::Given(recipe::Given::of(made.clone()))});
    }
    Ok(recipe)
}

/// Whether solid `i` holds a continuous sweep among its operands that only the generating class
/// or the field builds: a ball's sweep built as its tube (`canal`, #238) is static material.
pub(crate) fn contains_sweep(sk: &Sketch,i: usize) -> bool {
    matches!(sk.solids[i].def,SolidDef::Swept {..}) && !super::canal::is_canal(sk,i)
        || sk.solids[i].operands().into_iter().any(|o| contains_sweep(sk,o as usize))
}

/// Whether solid `i` is a body built of sweeps, or a chain of placements ending in one: swept
/// material, which a body it cuts subtracts by the kernel's Boolean (#818), as against a sweep,
/// which a class reads (`swept_cut`).
pub(crate) fn swept_body(sk: &Sketch,i: usize) -> bool {
    match &sk.solids[i].def {
        SolidDef::Body {..} => contains_sweep(sk,i),
        SolidDef::Placed {source,..} | SolidDef::Mirrored {source,..} => swept_body(sk,*source as usize),
        _ => false,
    }
}

/// The operands of body `i` that hold swept material where a sweep is not cut: its stock, what is
/// put on it, what bounds it, and what cuts it where that is a body built of sweeps (`swept_body`;
/// #818: a gear rack-cut, cut from a ring's blank). A body with any is built from swept material
/// (`drill := solid(fluted)`), each such operand by its own construction, not one a sweep is cut
/// from.
pub(crate) fn swept_operands(sk: &Sketch,i: usize) -> Vec<usize> {
    let SolidDef::Body {stock,on,through,bound} = &sk.solids[i].def else { return Vec::new() };
    let cuts = through.iter().filter(|&&o| swept_body(sk,o as usize));
    std::iter::once(stock).chain(on).chain(bound).map(|&o| o as usize).filter(|&o| contains_sweep(sk,o))
        .chain(cuts.map(|&o| o as usize)).collect()
}

/// **The solid a chain of placements ends in** (`x at f`, `x at(…) τ`) and the pose (model units) the
/// chain stands it at; none where solid `i` is no placement.  A rigid motion moves a solid and makes
/// nothing of it, so what it places is the same body, built once and moved.
pub(crate) fn placed(sk: &Sketch,i: usize) -> Result<Option<(usize,crate::envelope::Motion)>,String> {
    chained(sk,i,false)
}

/// `placed`, and through a mirror image (`x mirrored(front)`), whose pose reflects, where `images`.
fn chained(sk: &Sketch,i: usize,images: bool) -> Result<Option<(usize,crate::envelope::Motion)>,String> {
    let (source,outer) = match &sk.solids[i].def {
        SolidDef::Placed {source,motion,at} => (*source,crate::motion::Family::read(sk,*motion as usize)?.at(at.value)?),
        SolidDef::Mirrored {source,axis} if images => (*source,super::document::reflection(*axis)),
        _ => return Ok(None),
    };
    Ok(Some(match chained(sk,source as usize,images)? {
        Some((inner,pose)) => (inner,pose.then(outer)),
        None => (source as usize,outer),
    }))
}

/// `placed`, an image a placement too, where the solid the chain ends in holds a continuous sweep: the
/// body built is the solid it places, moved or reflected, its boundary not built again (#619).
pub(crate) fn placed_swept(sk: &Sketch,i: usize) -> Result<Option<(usize,crate::envelope::Motion)>,String> {
    Ok(chained(sk,i,true)?.filter(|&(inner,_)| contains_sweep(sk,inner)))
}

/// The sweeps solid `i` is a chain of, each the tool of the one before it through whatever placements
/// stand it (#1548), and whether `i` is one at all: the tool the last sweeps is no sweep.
fn tool_chain(sk: &Sketch,mut i: usize) -> (Vec<usize>,bool) {
    let mut out = Vec::new();
    loop {
        match &sk.solids[i].def {
            SolidDef::Swept {source,..} => { out.push(i); i = *source as usize }
            SolidDef::Placed {source,..} => i = *source as usize,
            _ => { let any = !out.is_empty() && !contains_sweep(sk,i); return (out,any) }
        }
    }
}

/// Why sweep `i`, or the first sweep under it of a body with a sweep in it, has no exact build (#1548):
/// a sweep's recipe is its node over its tool's, a sweep's tool too, and a body's cuts by sweeps are its
/// own graph's.
pub(crate) fn swept_twice(sk: &Sketch,i: usize) -> Option<String> {
    if let SolidDef::Swept {source,..} = &sk.solids[i].def {
        let tool = tool_chain(sk,*source as usize);
        if !super::canal::is_canal(sk,i) && !tool.1 && contains_sweep(sk,*source as usize) {
            return Some(format!("`{}` sweeps `{}`, a body with a sweep in it, which no exact build reads yet: only \
                its field is read",sk.solid_name(i),sk.solid_name(*source as usize)));
        }
    }
    sk.solids[i].operands().into_iter().find_map(|o| swept_twice(sk,o as usize))
}

/// A cut operand that is a sweep or a chain of placements ending in one.
pub(crate) fn swept_cut(sk: &Sketch,i: usize) -> Result<Option<SweptCut>,String> {
    let solid = &sk.solids[i];
    match &solid.def {
        SolidDef::Swept {..} if !super::canal::is_canal(sk,i) => {
            if let Some(why) = swept_twice(sk,i) { return Err(why) }
            Ok(Some(SweptCut {swept:i,pose:crate::envelope::Motion::identity(),key:solid.name.clone()}))
        }
        SolidDef::Placed {source,motion,at} => match swept_cut(sk,*source as usize)? {
            Some(inner) => {
                let outer = crate::motion::Family::read(sk,*motion as usize)?.at(at.value)?;
                Ok(Some(SweptCut {swept:inner.swept,pose:inner.pose.then(outer),key:solid.name.clone()}))
            }
            None => Ok(None),
        },
        SolidDef::Mirrored {source,..} if contains_sweep(sk,*source as usize) && !swept_body(sk,i) => Err(format!(
            "`{}` is the mirror image of a sweep, which cuts nothing yet: mirror the body it is cut from",sk.solid_name(i))),
        // a body built of sweeps is built by its own road and subtracted (`swept_operands`), which
        // only the core's kernel does: a recipe, the native path's, holds none
        _ if swept_body(sk,i) => Err(format!("`{}` is a body built of sweeps, which only the core's kernel cuts from \
            another body: export it with `--kernel rust`",solid.name)),
        _ if contains_sweep(sk,i) => Err(format!(
            "`{}`: a continuous sweep may only be cut from a body directly or through placements",solid.name)),
        _ => Ok(None),
    }
}

fn recipe_with(sk: &Sketch,root: usize,static_only: bool,about: Option<[f64;3]>) -> Result<StaticRecipe,String> {
    Ok(recipe_walk(sk,root,RecipeOf {static_only,about,..Default::default()})?.0)
}

/// Which recipe of a solid is written: its sweeps' cuts left to its graph (`recipe_static`), about
/// another origin (`recipe_about`), its late sets left out (`recipe_of_terms`), or as a late term of
/// the body `over` (`recipe_over`).
#[derive(Clone,Copy,Default)]
pub(crate) struct RecipeOf<'a> { pub static_only: bool,pub about: Option<[f64;3]>,pub terms: bool,pub over: Option<Over<'a>> }

/// **What `make` builds of solid `root`'s recipe** (#1912), or why the recipe is not written.  Where it
/// builds nothing, the recipe is written again with its tools of no end ended apart (`document::Apart`),
/// where that ends one otherwise: a body beside `root` that the kernel refuses is then none of it.
pub(crate) fn built<T,E>(sk: &Sketch,root: usize,of: RecipeOf,mut make: impl FnMut(&Recipe) -> Result<T,E>)
    -> Result<Result<T,E>,String> {
    let (written,apart) = recipe_walk(sk,root,of)?;
    let made = make(&written.recipe);
    if made.is_ok() || apart { return Ok(made) }
    Ok(match recipe_once(sk,root,of,true) { Ok((again,true)) => make(&again.recipe),_ => made })
}

/// Solid `root`'s recipe, and whether its tools of no end are ended apart in it: only where it is not
/// written, or its graph is not, with each ended by every body it is applied to (#1912).
fn recipe_walk(sk: &Sketch,root: usize,of: RecipeOf) -> Result<(StaticRecipe,bool),String> {
    let first = recipe_once(sk,root,of,false);
    if first.as_ref().is_ok_and(|(r,_)| r.graph.is_ok()) || !(0..sk.solids.len()).any(|i| super::document::ends_nowhere(sk,i)) {
        return first;
    }
    match (first,recipe_once(sk,root,of,true)) {
        (Err(_),Ok((again,true))) => Ok((again,true)),
        // (what is refused of it still is its own to say)
        (Err(_),Err(why)) => Err(why),
        (Ok(_),Ok((again,true))) if again.graph.is_ok() => Ok((again,true)),
        (first,_) => first,
    }
}

/// `recipe_walk` written one way: each tool of no end ended by every body it is applied to, or
/// `apart` by those `root` is made of (`document::Apart`), and whether any was.
fn recipe_once(sk: &Sketch,root: usize,of: RecipeOf,apart: bool) -> Result<(StaticRecipe,bool),String> {
    let RecipeOf {static_only,about,terms,over} = of;
    // (every solid under the root read, each by its key: held still, what a face family reads is
    // written out once, not at every region of every body it is a wall of)
    let _holding = sk.caches.held.open();
    super::validate(sk,root)?;
    if let Some(why) = swept_twice(sk,root) { return Err(why) }
    let scale = millimetres(sk);
    let w = Writer {scale,about};
    let mut walk = Walk::new(sk,static_only);
    walk.terms_of = terms.then_some(root);
    walk.among = apart.then(|| super::document::Apart::of(sk,root));
    if matches!(sk.solids[root].def,SolidDef::Swept {..}) { walk.own = tool_chain(sk,root).0; }
    if let Some(o) = over {
        walk.over = Some(o.of);
        if !o.members.is_empty() { walk.groups.insert(root,o.members.to_vec()); }
    }
    let mut seen = BTreeSet::new();
    let mut nodes = Vec::new();
    // each shell's cavity built (`shelled`), asked once a solid: its node stands for the solids it
    // is made of, and reads those its construction does (the cuts, or the body's other terms)
    let mut shells: BTreeMap<usize,Option<std::rc::Rc<super::shelled::Shelled>>> = BTreeMap::new();
    // the body as its other terms make it, its sweeps' cuts left to its graph
    walk.emit(vec![root],false,&mut seen,&mut shells,&mut nodes,&w)?;
    let recipe = Recipe {root:root as i64,nodes};
    // **the body's graph** (#1068 G4): its stock that remainder, renumbered, and each cut of a
    // sweep the nodes of its chain of placements, its sweep and its tool, then the body cutting
    // them; a body that cuts none its remainder
    let graph = match walk.chains.remove(&root) {
        None => Ok(recipe.clone()),
        Some(chains) => {
            let mut nodes = recipe.nodes.clone();
            if let Some(last) = nodes.last_mut() { last.id = static_id(root) }
            let stock = walk.emit(chains.iter().map(|&c| c as usize).collect(),true,&mut seen,&mut shells,&mut nodes,&w);
            stock.map(|()| {
                let solid = &sk.solids[root];
                let steps = chains.iter().map(|&o| (o as i64,super::step_through(solid,&sk.solids[o as usize]))).collect();
                nodes.push(recipe::Named {id:root as i64,name:solid.name.clone(),said:None,node:Node::Body(recipe::Body {
                    stock:static_id(root),cut:ids(&chains),steps,floor:crate::brep::sweep::closed::ARRANGED,..Default::default()})});
                Recipe {root:root as i64,nodes}
            })
        }
    };
    // a body other than the root that cuts a sweep has no graph of it yet
    let graph = match walk.chains.keys().next() {
        Some(&other) => Err(format!("`{}` cuts a sweep inside the body `{}` is built of, which is not yet written as one \
            graph",sk.solids[other].name,sk.solids[root].name)),
        None => graph,
    };
    Ok((StaticRecipe {recipe,sweeps:walk.sweeps,graph},walk.apart.get()))
}

impl Walk<'_> {
    /// The solids `starts` and every solid each depends on not yet `seen`, written as their nodes
    /// after what they read (`nodes`): a sweep among them as its node where they are the chains a
    /// body cuts (`chained`), as a body's graph writes them; else refused.  One a mirrored instance
    /// made, read from outside it, is its image, given built (`image`, #1835) — but about another
    /// origin, where the caller reads each such leaf as the drawing publishes it (`exact::nodes`).
    fn emit(&mut self,starts: Vec<usize>,chained: bool,seen: &mut BTreeSet<usize>,
        shells: &mut BTreeMap<usize,Option<std::rc::Rc<super::shelled::Shelled>>>,nodes: &mut Vec<recipe::Named>,w: &Writer)
        -> Result<(),String> {
        let (sk,walk) = (self.sk,self);
        let mut pending: Vec<(usize,bool)> = starts.into_iter().rev().map(|i| (i,false)).collect();
        while let Some((i,ready)) = pending.pop() {
            if seen.contains(&i) { continue; }
            let shell = match shells.get(&i) {
                Some(s) => s.clone(),
                None => {
                    let s = super::shelled::built(sk,i).transpose().map_err(|why| said(sk,i,why))?;
                    shells.insert(i,s.clone());
                    s
                }
            };
            // a body no tool was ended for is none to write (`Apart` holds every one there is)
            if walk.among.as_ref().is_some_and(|a| !a.among.contains(&i)) && matches!(sk.solids[i].def,SolidDef::Body {..}) {
                return Err(format!("`{}` is no part of the solid its recipe is written for",sk.solid_name(i)));
            }
            let dependencies = match &sk.solids[i].def {
                _ if let Some(s) = &shell => s.reads(),
                SolidDef::Body {..} if !ready => walk.sets(i)?,
                SolidDef::Body {..} => Vec::new(),
                // a tool through a body reads its material, and a region lowered to nothing is none of
                // it: a convex edge's fill beside a flat cut `through:` the body it rounds; nor one built
                // with others as one (`lump`), which the first of them stands for; nor a rolled
                // round, built after what it is rolled on is cut (`rolled`)
                _ => {
                    let operands = sk.solids[i].operands();
                    let mut on: Vec<u32> = walk.evaluated_over(i)?.into_iter().filter(|o| !walk.nowhere(o)
                        && !walk.stood_for(*o) && (operands.contains(o) || !walk.rolled(*o))).collect();
                    // a body grown is built on the body's own boundary
                    on.extend(walk.route(i).and_then(|r| r.built_on()));
                    on
                }
            };
            if !ready {
                pending.push((i,true));
                let mut dependencies = dependencies;
                if w.about.is_none() {
                    for &o in dependencies.iter().filter(|&&o| sk.reads_reflected(o as usize,i)) {
                        if !seen.insert(o as usize) { continue }
                        let node = Node::Given(recipe::Given::of(image(sk,o as usize)?));
                        nodes.push(recipe::Named {id:o as i64,name:sk.solids[o as usize].name.clone(),node,said:None});
                    }
                    dependencies.retain(|&o| !sk.reads_reflected(o as usize,i));
                }
                pending.extend(dependencies.iter().rev().map(|&i| (i as usize,false)));
                continue;
            }
            let (node,said) = match &shell { Some(s) => (s.node(w),None),None => walk.node(i,&dependencies,chained,w)? };
            nodes.push(recipe::Named {id:i as i64,name:sk.solids[i].name.clone(),node,said});
            seen.insert(i);
        }
        Ok(())
    }
}

/// A recipe's walk over the solids (`recipe_with`): each body's sets gathered on its first visit
/// (`sets`), and each solid written as its node on its second (`node`).
struct Walk<'a> {
    sk: &'a Sketch,
    /// Whether the body's swept cuts are listed (`sweeps`), left out of its static remainder and
    /// written as nodes of its graph (`StaticRecipe`); else a sweep is refused.
    static_only: bool,
    /// The solid the static recipe is of: where that is a sweep, it is written as its node.
    own: Vec<usize>,
    /// How many solids take each as an operand.
    users: BTreeMap<u32,usize>,
    /// The lowered regions the first of each group stands for.
    groups: BTreeMap<usize,Vec<u32>>,
    /// Each region's route (`region::route`, #194), asked once a recipe; none for any other solid.
    routes: std::cell::RefCell<BTreeMap<usize,Option<super::region::Route>>>,
    /// Each body's sets, read on its first visit and written on its second, and its cuts of sweeps
    /// (each the operand cut, and the sweep it places).
    bodies: BTreeMap<usize,([Vec<u32>;4],Vec<(u32,SweptCut)>)>,
    /// The cuts of sweeps the static remainder leaves to the graph, each listed once, on the
    /// emitting visit (`StaticRecipe::sweeps`).
    sweeps: Vec<SweptCut>,
    /// Each body's cuts of sweeps, by the operand cut: the chains its graph writes.
    chains: BTreeMap<usize,Vec<u32>>,
    /// Each body's rounds taken off (`unrounded`), read on its first visit.
    unrounded: BTreeMap<usize,std::rc::Rc<super::unrounded::Unrounded>>,
    /// The body written as its terms alone (`recipe_of_terms`): what reads its faces left out.
    terms_of: Option<usize>,
    /// The body whose late term the root is, built on its own over that body as its other terms make
    /// it (`recipe_over`): what a rolled round of the root is rolled against, the node `static_id`.
    over: Option<usize>,
    /// What the root is made of, where the tools of no end are ended by those bodies alone (#1912): none
    /// where each is ended by every body it is applied to.
    among: Option<super::document::Apart>,
    /// Whether a tool was ended by fewer bodies than it is applied to.
    apart: std::cell::Cell<bool>,
}

impl<'a> Walk<'a> {
    fn new(sk: &'a Sketch,static_only: bool) -> Walk<'a> {
        let mut users: BTreeMap<u32,usize> = Default::default();
        for s in &sk.solids { for o in s.operands() { *users.entry(o).or_default() += 1; } }
        Walk {sk,static_only,users,groups:Default::default(),routes:Default::default(),bodies:Default::default(),sweeps:Vec::new(),
            chains:Default::default(),unrounded:Default::default(),terms_of:None,own:Vec::new(),over:None,
            among:None,apart:Default::default()}
    }

    /// The bodies tool `i` is ended by in this recipe where not by all it is applied to (`Apart::ended`).
    fn ended_apart(&self,i: usize) -> Option<Vec<u32>> {
        let own = self.among.as_ref()?.ended(self.sk,i)?;
        self.apart.set(true);
        Some(own)
    }

    /// The solids solid `i` is evaluated over (`evaluation_operands`), those of a tool of no end the
    /// material of the bodies this recipe ends it by.
    fn evaluated_over(&self,i: usize) -> Result<Vec<u32>,String> {
        match self.ended_apart(i) {
            Some(bodies) => super::document::ended_by(self.sk,i,&bodies),
            None => super::evaluation_operands(self.sk,i),
        }
    }

    /// Solid `o`'s route, where it is a region.
    fn route(&self,o: usize) -> Option<super::region::Route> {
        self.routes.borrow_mut().entry(o).or_insert_with(|| super::region::route(self.sk,o).ok()).clone()
    }
    /// The lowering table's pieces of region `o`; none for any other solid.
    fn pieces_of(&self,o: u32) -> std::rc::Rc<Vec<super::lowering::Piece>> {
        self.route(o as usize).as_ref().and_then(|r| r.pieces().cloned()).unwrap_or_default()
    }
    /// Whether `o` is a region lowered to nothing, a term of no body: a round over faces that never
    /// meet.
    fn nowhere(&self,o: &u32) -> bool {
        self.route(*o as usize).as_ref().and_then(|r| r.pieces().map(|p| p.is_empty())).unwrap_or(false)
    }

    /// Whether region `o` is built as one with others that the first of them stands for (`lump`).
    fn stood_for(&self,o: u32) -> bool {
        self.groups.iter().any(|(&first,members)| first != o as usize && members.contains(&o))
    }

    /// **Whether region `o`, with those it stands for, is built with a ball rolled or a flat cut along a
    /// traced run** (#1891): built against the body it rounds as that body's other terms make it, its
    /// cuts among them, so never the material a tool cutting that body is ended by — the tool would
    /// wait on the round and the round on the tool.  The tool is ended no shorter for it: what a ball
    /// adds lies between the ball and the faces it touches, and is farthest any way at a point of one
    /// of those faces, never on the ball's own side, which the ball lies beyond; so it is within the
    /// box of the body it rounds, whose material the tool is ended by.
    fn rolled(&self,o: u32) -> bool {
        let members = self.groups.get(&(o as usize)).map_or(std::slice::from_ref(&o),|m| &m[..]);
        members.iter().any(|&m| self.pieces_of(m).iter().any(|p| matches!(p,super::lowering::Piece::Rolled(_))))
    }

    /// Body `i`'s sets, read on its first visit: its swept cuts listed apart where only static
    /// material is asked for, what reads its faces split off to act last (the stratum), its lowered
    /// regions in each late set lumped as one; and the solids it depends on, in order.
    fn sets(&mut self,i: usize) -> Result<Vec<u32>,String> {
        let sk = self.sk;
        let SolidDef::Body {stock,on,through,bound} = &sk.solids[i].def else { unreachable!("a body's sets") };
        if let Some(o) = std::iter::once(stock).chain(bound).find(|&o| self.nowhere(o)) {
            return Err(format!("`{}`: `{}` holds nowhere, so the body has no material",sk.solids[i].name,
                sk.solid_name(*o as usize)));
        }
        // a body written as its terms: what reads its faces never asked of (`nowhere` lowers it)
        let terms = self.terms_of == Some(i);
        let readers = if terms { super::faces::readers_of(sk,i) } else { BTreeSet::new() };
        let early = |all: &[u32]| -> Vec<u32> {
            all.iter().copied().filter(|o| !readers.contains(&(*o as usize))).collect()
        };
        let (on,through) = (&early(on),&early(through));
        // each term read (a round's region lowered and checked against its field, the long part
        // of a body rounded all over) said on the build's gauge as it is reached (#994); what they
        // are checked by built together, `TOGETHER` at a time
        let all: Vec<u32> = on.iter().chain(through).copied().collect();
        let mut none = BTreeSet::new();
        for (k,few) in all.chunks(super::lowering::TOGETHER).enumerate() {
            let said = |n: usize| crate::progress::gauge(|| format!("now at term {} of {} of `{}`",
                k*super::lowering::TOGETHER+n+1,all.len(),sk.solid_name(i)));
            said(0);
            super::lowering::ahead(sk,few);
            for (n,o) in few.iter().enumerate() {
                said(n);
                if self.nowhere(o) { none.insert(*o); }
            }
        }
        let nowhere = |o: &u32| none.contains(o);
        let mut cut: Vec<u32> = through.iter().copied().filter(|o| !nowhere(o)).collect();
        // The static remainder of a body: its swept cuts are listed, not built.
        let mut swept = Vec::new();
        if self.static_only {
            if contains_sweep(sk,*stock as usize) {
                return Err(format!("`{}`: a body's stock may not contain a continuous sweep",sk.solids[i].name));
            }
            if let Some(&o) = on.iter().chain(bound).find(|&&o| contains_sweep(sk,o as usize)) {
                return Err(format!("`{}`: only a `cut` may hold swept material for now (`{}`)",
                    sk.solids[i].name,sk.solids[o as usize].name));
            }
            let mut kept = Vec::new();
            for c in cut {
                match swept_cut(sk,c as usize)? { Some(sweep) => swept.push((c,sweep)),None => kept.push(c) }
            }
            cut = kept;
        }
        // **the stratum** (#183 F6): what reads the body's faces acts on the body its other
        // terms make, after them, fills then cuts, as the field applies them
        let [on,cut,on_late,cut_late] = super::faces::stratum(sk,i,on.iter().copied().filter(|o| !nowhere(o)),cut);
        let (on_late,cut_late) = match terms {
            true => (Vec::new(),Vec::new()),
            false => (self.lump(i,on_late),self.lump(i,cut_late)),
        };
        // the rounds taken off the body its other terms make are one construction of it
        // (`unrounded`), no operand of a Boolean; a body cutting a sweep takes them off its
        // static remainder, which is that body only where nothing of the sweep reaches them
        let taken = |o: &u32| super::unrounded::of_body(sk,*o as usize) == Some(i);
        if on_late.iter().chain(&cut_late).any(taken) {
            if !swept.is_empty() {
                return Err(format!("`{}`: a body a sweep cuts has its rounds taken off before it is cut: write the cut over the \
                    body this makes",sk.solid_name(i)))
            }
            let u = super::unrounded::taken_off(sk,i).expect("a term says so").map_err(|e| said(sk,i,e))?;
            self.unrounded.insert(i,u);
        }
        let [on_late,cut_late] = [on_late,cut_late].map(|v| v.into_iter().filter(|o| !taken(o)).collect::<Vec<u32>>());
        let dependencies = std::iter::once(*stock).chain(on.iter().copied()).chain(cut.iter().copied())
            .chain(bound.iter().copied()).chain(on_late.iter().copied()).chain(cut_late.iter().copied()).collect();
        self.bodies.insert(i,([on,cut,on_late,cut_late],swept));
        Ok(dependencies)
    }

    /// A body's late set with its lowered regions built as one (`lowering::assemble`): the first
    /// stands for the rest, which are no operands of their own.  Lumped by the labels their faces
    /// are named under (`step_labels`, [0.149]): a named round's pieces stand apart from another's,
    /// so each keeps its faces' names, and those of the rounds no name was given stand as one.
    fn lump(&mut self,body: usize,v: Vec<u32>) -> Vec<u32> {
        let mut by: BTreeMap<String,BTreeSet<u32>> = BTreeMap::new();
        for &o in &v {
            if self.users.get(&o) == Some(&1) && !self.pieces_of(o).is_empty() {
                let labels = super::step_labels(&self.sk.solids[body],&self.sk.solids[o as usize]);
                by.entry(labels).or_default().insert(o);
            }
        }
        let mut stood_for = BTreeSet::new();
        for low in by.into_values() {
            let Some(&first) = low.first().filter(|_| low.len() > 1) else { continue };
            self.groups.insert(first as usize,low.iter().copied().collect());
            stood_for.extend(low.into_iter().filter(|&o| o != first));
        }
        v.into_iter().filter(|o| !stood_for.contains(o)).collect()
    }

    /// Solid `i` written as its recipe node by `w`, every solid it depends on (`dependencies`)
    /// written before it, and what a failure to build it calls it where its name is none the
    /// document wrote (`recipe::Named::said`).
    fn node(&mut self,i: usize,dependencies: &[u32],chained: bool,w: &Writer) -> Result<(Node,Option<String>),String> {
        let (sk,scale) = (self.sk,w.scale);
        let solid = &sk.solids[i];
        let mut called = None;
        let node = match &solid.def {
            // a ball under one turn: the tube about its centre's path (#238)
            SolidDef::Swept {..} if let Some(c) = super::canal::built(sk,i) => c?.node(w),
            // a sweep a body's graph cuts (#1068 G4), or one asked for itself (#243); one another
            // solid reads any other way is built by its own recipe (`swept_operands`), no node here
            SolidDef::Swept {..} if chained || self.own.contains(&i) => sweep_node(sk,i,w)?,
            SolidDef::Swept {..} => return Err(format!(
                "`{}`: a continuous sweep is built as a solid of its own or cut from a body, and is no part of another \
                 solid's recipe",solid.name)),
            SolidDef::Placed { source, motion, at } => {
                let pose = crate::motion::Family::read(sk,*motion as usize)?.at(at.value)?;
                Node::Placed {source:*source as i64,matrix:w.matrix(placement_matrix(pose,scale))}
            }
            SolidDef::Mirrored { source, axis } => Node::Placed {source:*source as i64,
                matrix:w.matrix(placement_matrix(super::document::reflection(*axis),scale))},
            SolidDef::Body {stock,bound,..} => {
                let ([on,cut,on_late,cut_late],swept) = self.bodies.remove(&i).expect("a body's sets, read on its first visit");
                // (each sweep listed once, on the emitting visit, and its chain left to the graph)
                if !swept.is_empty() { self.chains.insert(i,swept.iter().map(|(c,_)| *c).collect()); }
                self.sweeps.extend(swept.into_iter().map(|(_,s)| s));
                // the step each operand adds to its faces' routes through this body (#760)
                let all = std::iter::once(stock).chain(&on).chain(&cut).chain(bound)
                    .chain(&on_late).chain(&cut_late);
                let steps = all.map(|&o| (o as i64,super::step_through(solid,&sk.solids[o as usize]))).collect();
                let taken_out = self.unrounded.get(&i).map_or(Vec::new(),|u| u.out.iter().map(|&p| w.point(p)).collect());
                Node::Body(recipe::Body {taken_out,on_late:ids(&on_late),cut_late:ids(&cut_late),steps,
                    ..body_terms(*stock,&on,&cut,bound)})
            }
            // a region: built as its route says (`region::route`)
            SolidDef::Region {..} => match self.route(i).map_or_else(|| super::region::route(sk,i),Ok)? {
                // over a body's faces, an entry of the lowering table (#194): its pieces, with those
                // of the regions it stands for in its body's set
                super::region::Route::Lowered(l) => {
                    if l.map_err(|e| refused(sk,i,&e))?.is_empty() {
                        return Err(format!("`{}` holds nowhere",sk.solid_said(i)))
                    }
                    let members = self.groups.get(&i).cloned().unwrap_or_else(|| vec![i as u32]);
                    let pieces: Vec<_> = members.into_iter().map(|o| self.pieces_of(o)).collect();
                    let assembly = super::lowering::assemble(pieces.iter().flat_map(|p| p.iter()));
                    // the body it rounds: the one whose late sets take it, read before this
                    let late = |sets: &[Vec<u32>;4]| sets[2..].iter().any(|s| s.contains(&(i as u32)));
                    let body = self.bodies.iter().find(|(_,(sets,_))| late(sets));
                    // its solid is named by the use of the word that made it (`#17.u0.….taken`),
                    // which no document wrote: a failure to build it says the body it rounds and
                    // the step its faces are named by there (#879)
                    // and where it ends on a face flush with another only to the drawing's numbers,
                    // that, which the Boolean joining it to its body may not read (#962 item 4)
                    let flush = assembly.runs.iter().find_map(|r| r.flush.as_ref())
                        .map_or(String::new(),|f| format!(", which ends {f}"));
                    if let Some(b) = body.map(|(&b,_)| b).or(self.over) {
                        let of = &sk.solids[b];
                        called = Some(format!("`{}`'s round or chamfer `{}`{flush}",
                            crate::vocab::public_path(of.written_name()),super::step_through(of,solid)));
                    }
                    // a refusal of the assembly is the round's, said by the body it rounds and the
                    // step its faces are named by there (#962): a face a run ends on reaching back
                    // over a seam by the faces it is of, any other in the assembly's own words
                    let named = |e: String| match &called { Some(c) => format!("{c}: {e}"), None => said(sk,i,e) };
                    if let Some(b) = &assembly.across {
                        return Err(named(super::lowering::back_over_said(sk,i,b)));
                    }
                    let mut lowered = assembly.node(w).map_err(named)?;
                    // a ball rolled along a traced run is rolled against the body as its terms but the
                    // late ones make it, all built before this (they come first in its dependencies)
                    if !assembly.rolled.is_empty() {
                        lowered.stratum = Some(match (body,self.over) {
                            (Some((&b,(sets,_))),_) => {
                                let SolidDef::Body {stock,bound,..} = &sk.solids[b].def else { unreachable!("a body's sets") };
                                body_terms(*stock,&sets[0],&sets[1],bound)
                            }
                            // (the late term of a body of swept material, given as it was built)
                            (None,Some(b)) => recipe::Body {stock:static_id(b),..Default::default()},
                            (None,None) => return Err(format!("`{}`: a rolled round is built against the body it rounds",sk.solid_said(i))),
                        });
                    }
                    Node::Lowered(lowered)
                }
                // in general position: the common of its terms' primitives, where they are ones that
                // construction makes (#238)
                super::region::Route::Bounded(b) => b.map_err(|e| said(sk,i,e))?.node(sk,w,&match super::defined::kept_endless(sk,i) {
                    true => ended_by(sk,i,w,dependencies,self.ended_apart(i).as_deref())?,
                    false => Vec::new(),
                })?,
                // within reach of a body: the body and what lies within reach of each face, edge
                // and corner, glued to it
                super::region::Route::Grown(g) => g.map_err(|e| said(sk,i,e))?.node(w),
                super::region::Route::Unrounded(u) => return Err(said(sk,i,u.err().unwrap_or_else(||
                    "a round taken off is built with the body it is taken off, not alone".into()))),
                super::region::Route::Field(why) => return Err(said(sk,i,why)),
                // the inside of a closed shell (#953): its faces and panels sewn
                super::region::Route::Enclosed(s) => s.node(sk,w)?,
                // a face carried over an interval of a constant twist (#846): its profile where the
                // interval begins, carried to where it ends
                super::region::Route::Carried(c) => c.map_err(|e| said(sk,i,e))?.node(sk,w)?,
                // a panel's band (#645): its ruled walls are not yet written exactly
                super::region::Route::Sheet(_) => return Err(said(sk,i,"a developable panel's \
                    band is faceted from its rulings; its exact ruled walls are not yet written \
                    to STEP")),
                // on one axis: its meridian turned once about it (§6.21)
                super::region::Route::Meridian(m) => {
                    let name = |t: u32| m.name(t);
                    let p = crate::brep::recipe::region_profile(&m.region,m.origin,m.seam,m.axis,&name);
                    Node::Revolve {profile:p.section(w)?,origin:w.line_origin(m.origin.map(|v| v*scale),m.axis),
                        axis:m.axis,angle:std::f64::consts::TAU}
                }
            },
            SolidDef::Prism {face,from,to,draft} => {
                // its sides tapered from the profile's plane (#245), an angle in radians
                Node::Prism {profile:profile(sk,*face as usize,w)?,from:from.value*scale,to:to.value*scale,
                    draft:draft.as_ref().map(|d| d.value)}
            }
            // through everything (#737): ended by the material of each body it is applied to
            SolidDef::Through {face} =>
                Node::Through {profile:profile(sk,*face as usize,w)?,uses:ended_by(sk,i,w,dependencies,self.ended_apart(i).as_deref())?},
            SolidDef::Revolve {face,axis,sweep,sense} => {
                // Use the profile's frame for both axis endpoints, as the solid
                // evaluator does; a line need not have its own plane membership.
                let p = super::face_poly(sk,*face as usize,super::REPORT_UNIT)
                    .ok_or("invalid revolution profile")?;
                let (a2,b2) = sk.revolve_axis(*face,*axis)
                    .ok_or("the revolution axis does not lie in the profile's plane")?;
                let a = p.basis.lift(a2.0,a2.1);
                let b = p.basis.lift(b2.0,b2.1);
                let along = std::array::from_fn(|k| b[k]-a[k]);
                Node::Revolve {profile:profile(sk,*face as usize,w)?,origin:w.line_origin(a.map(|v| v*scale),along),
                    axis:along,angle:sweep.value.min(std::f64::consts::TAU)*if *sense == Sense::Cw { -1. } else { 1. }}
            }
            // its walls exact (#243 L2): the interval's pieces, the stations each is solved at, and
            // each wall's edge's numbers at every one of them
            // a body a file gives (#993 stage 2): its B-rep handed through, in millimetres, moved
            // only where it stands in a frame or a ring's copy (stage 5), or the recipe is written
            // about another origin than the world's
            SolidDef::Given(g,at) => Node::Given(g.node(sk.stood(at)
                .ok_or_else(|| format!("`{}`: the frame it stands in is not there",solid.name))?,w.about)),
            SolidDef::Empty => return Err(format!("`{}`: {}",solid.name,crate::model::EMPTY)),
            SolidDef::Family {..} => Node::Family(super::family::family(&super::family::walls(sk,i)
                .map_err(|e| format!("`{}`: {e}",solid.name))?,w)),
        };
        Ok((node,called))
    }
}

/// **What ends tool `i`, one with no end of its own, as its node says it** (`document::ends`): its
/// material as the walk keeps it (`written`, the solids written before it), and where the tool
/// stands among it.  Only the bodies `by`, where not every one it is applied to (`Walk::ended_apart`).
pub(super) fn ended_by(sk: &Sketch,i: usize,w: &Writer,written: &[u32],by: Option<&[u32]>) -> Result<Vec<recipe::Use>,String> {
    Ok(super::document::ends(sk,i,by)?.into_iter().map(|e| {
        let sources: Vec<u32> = e.sources.into_iter().filter(|o| written.contains(o)).collect();
        recipe::Use {sources:ids(&sources),matrix:e.pose.map(|pose| w.matrix(placement_matrix(pose,w.scale))),
            reach:e.reach.map(|b| (w.point(b.lo),w.point(b.hi)))}
    }).collect())
}

/// **A sweep as a node of its body's graph** (#1068 G4): its tool's node, its motion's trajectory
/// unpaced (a sweep is its path's, not its pace's, #684 L) and read in millimetres, the roll that
/// stands it so, and the closed class's membership bar and tolerance (`brep::sweep::closed`) —
/// what the door builds it whole by, and the kernel's rules read it within the body by.
fn sweep_node(sk: &Sketch,i: usize,w: &Writer) -> Result<Node,String> {
    let solid = &sk.solids[i];
    if w.about.is_some() { return Err(format!("`{}`: a sweep is written where it stands, not about another origin",solid.name)) }
    let SolidDef::Swept {source,..} = &solid.def else { unreachable!("a sweep") };
    let (_,path,roll) = swept_path(sk,i)?;
    let (path,roll) = path.unpaced(roll).map_err(|e| format!("`{}`: {}",solid.name,e.msg))?;
    Ok(Node::Swept(recipe::Swept {tool:*source as i64,path:path.scaled(w.scale),roll,
        bar:Some(crate::brep::sweep::closed::MEMBERSHIP_BAR),tol:crate::brep::sweep::closed::ARRANGED}))
}

/// Sweep `i`'s motion, the trajectory it reads and the roll that stands the sweep on it: what
/// admission hands the kernel's dispatch and the body's graph writes the sweep's node by.
pub(super) fn swept_path(sk: &Sketch,i: usize)
    -> Result<(crate::motion::Family,crate::brep::trajectory::Trajectory,[f64;2]),String> {
    let SolidDef::Swept {motion,..} = &sk.solids[i].def else { return Err(format!("`{}` is no sweep",sk.solids[i].name)) };
    let family = crate::motion::Family::read(sk,*motion as usize)?;
    let (path,roll) = family.swept_over(super::roll::interval(sk,i)?)?;
    Ok((family,path,roll))
}

/// A body's terms but the late ones — its stock, what is on it, what cuts it, what bounds it — as
/// the recipe's `body` reads them: the body node's, and the stratum a rolled round is rolled against.
pub(super) fn body_terms(stock: u32,on: &[u32],cut: &[u32],bound: &[u32]) -> recipe::Body {
    recipe::Body {stock:stock as i64,on:ids(on),cut:ids(cut),bound:ids(bound),..Default::default()}
}

/// How near its curve a fitted stretch must pass (millimetres).
pub const FIT_MM: f64 = 1e-4;

/// How near its curve a profile's fitted stretch is held where its fit closes in (millimetres):
/// the kernel's bar for a surface it fits (`step::FIT`), since the stretch is what the solid's face
/// is carried along or turned from, and a reader measures the solid by that face — a hyperbola
/// turned, fitted within `FIT_MM` alone, read 1.03e-6 off its closed form and within this 1.7e-9.
pub const HELD_MM: f64 = crate::brep::step::FIT;

/// The cubic B-spline through a curve's samples (Piegl and Tiller's global interpolation,
/// `curve::interpolating_ctrl_at`) in the curve's own coordinates, over its interval from first end
/// to second, its parameter the fraction of the curve's at every sample: the samples doubled until
/// every sample halfway between two it passes through is within `held` of it, measured by
/// projecting that sample onto the fit, or, where the fit stops closing in on the curve
/// (`brep::cubic::fit_held`), the nearest met within `tol`. A trimmed stretch's or a free curve's
/// first and last poles are its end points themselves, which its neighbours share. The poles, the
/// knots and the error measured; `None` where no fit of up to 4096 samples is within `tol`.
pub fn fit_curve(sk: &Sketch,i: usize,held: f64,tol: f64) -> Option<(Vec<(f64,f64)>,Vec<f64>,f64)> {
    let (a,b) = sk.curve_domain(i);
    let ends = sk.curve_ends(i).map(|(p,q)| (sk.point_xy(p as usize),sk.point_xy(q as usize)));
    fit_stretch(sk,i,(a,b),ends,held,tol)
}

/// The curve over `(a, b)` (decreasing where the stretch runs against the curve) as a cubic
/// B-spline held within `held` and never further off than `tol`, its two ends put exactly at
/// `ends` where given.
fn fit_stretch(sk: &Sketch,i: usize,(a,b): (f64,f64),ends: Option<((f64,f64),(f64,f64))>,held: f64,tol: f64)
    -> Option<(Vec<(f64,f64)>,Vec<f64>,f64)> {
    crate::brep::cubic::fit_held(&|lo,hi,n| sk.curve_sweep(i,lo,hi,n),(a,b),ends,held,tol)
}

/// A planar stretch sampled, fitted as a cubic B-spline within a tolerance, is the kernel's
/// (`brep::cubic::fit_sampled`).
pub use crate::brep::cubic::fit_sampled;

/// A profile's cubic B-spline edge as a recipe writes it is the kernel's (`brep::build::written::bspline_edge`).
pub(crate) use crate::brep::build::written::bspline_edge;

/// **Closed curve `i` of the drawing as its exact path, in two halves** (#721 F1d): where it is a
/// point's envelope under turns and slides at steady rates (`generate::point_path`), each half of
/// its roll a trochoid edge (`brep::trochoid::Trochoid`) in the plane of `basis` as `lift` carries it (model
/// units to the recipe's millimetres, `scale` a unit), carried into the B-rep exactly where a fit
/// would stand within `FIT_MM` of it. None for any other curve.
fn trochoid_halves(sk: &Sketch,i: usize,basis: &crate::plane::Basis,lift: &dyn Fn((f64,f64)) -> [f64;3],scale: f64) -> Option<Vec<Stroke>> {
    let crate::model::CurveBody::Envelope(g) = &sk.curve_defs[sk.curves[i].def as usize].body else { return None };
    let attached = sk.generated_flat(i,&g.flat).ok()?;
    let flat = attached.as_deref().map_or(&g.flat[..],|v| &v[..]);
    let (a,b) = sk.curve_domain(i);
    let terms = crate::generate::point_path(flat,&sk.curve_vars(i,a))?;
    let o = lift((0.,0.));
    let terms: Vec<[f64;5]> = terms.iter().map(|t| [t.a[0]*scale,t.a[1]*scale,t.b[0]*scale,t.b[1]*scale,t.w]).collect();
    let m = 0.5*(a+b);
    Some([[a,m],[m,b]].iter().map(|&span| Stroke::Trochoid {origin:o,x_dir:basis.u,y_dir:basis.v,terms:terms.clone(),span})
        .collect())
}

/// **An arc as its circle's centre, its radius and its angles, run through the points it is drawn
/// between** (#63): none where it passes both within `open` as the solve left it, nor where it
/// misses one by more than `solved`, which no solved drawing's does: that corner is the kernel's to
/// refuse.  An arc and the edge after it share a point of the drawing, and the solve holds each to
/// that point by its own rows, to a tolerance the whole drawing's size sets; a kernel closes the
/// corner to one the profile's size sets.  A chimney's cap in a boat was left open so, by 1.1e-8 mm
/// against 1.0e-8, and refused.  So its corners are the drawing's points, as a line's and a fitted
/// curve's are: the circle through both ends whose centre stands nearest the solved one's, wherever
/// that moves no point of the arc farther than a few times what it misses by (an arc all but a whole
/// turn, its ends too near each other to say where its centre lies, is left as it was solved).
#[allow(clippy::type_complexity)]
fn arc_through((o,r,(a0,a1)): ((f64,f64),f64,(f64,f64)),[s,e]: [(f64,f64);2],[open,solved]: [f64;2])
    -> Option<((f64,f64),f64,(f64,f64))> {
    const FARTHER: f64 = 4.;
    let from = |c: (f64,f64),q: (f64,f64)| (q.0-c.0).dhypot(q.1-c.1);
    let missed = (from(o,s)-r).abs().max((from(o,e)-r).abs());
    if !(missed > open && missed <= solved) { return None }
    let (dx,dy) = (e.0-s.0,e.1-s.1);
    let along = (dx*dx+dy*dy).sqrt();
    if !(along > 0.) { return None }
    let (dx,dy) = (dx/along,dy/along);
    // the centre put on the line both ends stand as far from
    let off = (0.5*(s.0+e.0)-o.0)*dx+(0.5*(s.1+e.1)-o.1)*dy;
    let c = (o.0+off*dx,o.1+off*dy);
    let radius = 0.5*(from(c,s)+from(c,e));
    let at = |q: (f64,f64)| (q.1-c.1).datan2(q.0-c.0);
    let (b0,mut b1) = (at(s),at(e));
    if b1 <= b0 { b1 += std::f64::consts::TAU }
    let on = |o: (f64,f64),r: f64,t: f64| (o.0+r*t.dcos(),o.1+r*t.dsin());
    (0..=4).all(|k| {
        let f = k as f64/4.;
        from(on(o,r,a0+(a1-a0)*f),on(c,radius,b0+(b1-b0)*f)) <= FARTHER*missed
    }).then_some((c,radius,(b0,b1)))
}

pub(super) fn profile(sk: &Sketch,index: usize,w: &Writer) -> Result<Section,String> {
    let face = &sk.faces[index];
    let p = super::face_poly(sk,index,super::REPORT_UNIT).ok_or("invalid CAD profile")?;
    let scale = w.scale;
    // a point of the profile, in millimetres as written
    let lift = |q: (f64,f64)| w.point(p.basis.lift(q.0,q.1));
    let x_dir = p.basis.u;
    // how far an arc may miss a point it ends at: a quarter of the kernel's tolerance of the outline,
    // so that two arcs meeting there leave no corner open wherever the profile stands, and how far one
    // of a drawing that is solved may (`arc_through`)
    let across = p.pts.iter().map(|q| (q.0-p.pts[0].0).dhypot(q.1-p.pts[0].1)).fold(0.,f64::max);
    let open = [0.25*crate::brep::geom::tolerance(across),crate::solve::SOLVED*sk.extent()];
    // an edge's pieces in a profile: one, or a closed curve's smooth stretches
    let edge = |e: EntRef| -> Result<Vec<Stroke>,String> {
        Ok(vec![match e.kind {
            EntKind::Line => {
                let l = &sk.lines[e.i()];
                Stroke::Line {start:lift(sk.point_xy(l.p1 as usize)),end:lift(sk.point_xy(l.p2 as usize))}
            }
            EntKind::Circle | EntKind::Arc => {
                // a radius solves to either sign (its rows read it squared or by a point's distance),
                // and the angles are its ends' own, so the circle written is the one of its magnitude
                let (center,radius,angles) = if e.kind == EntKind::Circle {
                    let c = &sk.circles[e.i()];
                    (sk.point_xy(c.center as usize),sk.params[c.radius as usize].value.abs(),None)
                } else {
                    let a = &sk.arcs[e.i()];
                    let solved = (sk.point_xy(a.center as usize),sk.params[a.radius as usize].value.abs(),sk.arc_angles(e.i()));
                    let ends = [a.start,a.end].map(|q| sk.point_xy(q as usize));
                    let (o,r,(start,end)) = arc_through(solved,ends,open).unwrap_or(solved);
                    (o,r,Some([start,end]))
                };
                Stroke::Circle {center:lift(center),normal:p.basis.normal(),x_dir,radius:radius*scale,angles}
            }
            EntKind::Spline => {
                // a clamped cubic B-spline: its knots and its control points, lifted
                let sp = &sk.splines[e.i()];
                // a rational one's weights: the same curve exactly, in either kernel
                Stroke::BSpline {degree:crate::curve::DEGREE,knots:sp.knots.clone(),
                    poles:sp.ctrl.iter().map(|&c| lift(sk.point_xy(c as usize))).collect(),weights:sp.weights.clone()}
            }
            EntKind::Curve => {
                // a stretch of a traced or formula curve: the cubic B-spline through it, fitted
                // until it is within `HELD_MM` of the curve or, where its fit stops closing in,
                // the nearest met within `FIT_MM`, and what the fit measured
                let fitted = |(poles,knots,_): (Vec<(f64,f64)>,Vec<f64>,f64)| bspline_edge(&poles,&knots,&lift);
                let unfitted = || format!("`{}`: a curve in its profile could not be fitted within {FIT_MM} mm",face.name);
                if sk.curve_ends(e.i()).is_none() {
                    // a closed curve standing alone: two halves meeting at two vertices, so no side
                    // of the prism is a closed surface with a seam for a Boolean to arrange
                    if !sk.curve_closed(e.i()) {
                        return Err(format!("`{}`: its curve does not come back to where it started",face.name));
                    }
                    // a point's path under turns and slides, each half exact (#721 F1d)
                    if let Some(halves) = trochoid_halves(sk,e.i(),&p.basis,&lift,scale) { return Ok(halves) }
                    let (a,b) = sk.curve_domain(e.i());
                    let m = 0.5*(a+b);
                    let (start,middle) = (sk.curve_point(e.i(),a),sk.curve_point(e.i(),m));
                    let half = |stretch,ends| fit_stretch(sk,e.i(),stretch,Some(ends),HELD_MM/scale,FIT_MM/scale)
                        .ok_or_else(unfitted).map(fitted);
                    return Ok(vec![half((a,m),(start,middle))?,half((m,b),(middle,start))?]);
                }
                fitted(fit_curve(sk,e.i(),HELD_MM/scale,FIT_MM/scale).ok_or_else(unfitted)?)
            }
            _ => return Err(format!("`{}`: CAD profiles currently require lines, arcs, circles, splines or stretches of curves",face.name)),
        }])
    };
    // each edge with its name, where the document gives it one: the name of the face a sweep makes
    // of it, which a kernel building the solid gives that face (`brep::build`)
    // (a closed curve's stretches each named as the curve is)
    let loops = face.boundaries().map(|(edges,names)|
        edges.iter().enumerate().map(|(k,&e)| edge(e).map(|pieces| pieces.into_iter().map(|shape| {
            Edge {name:names.get(k).cloned().unwrap_or_default(),shape}
        }).collect::<Vec<_>>())).collect::<Result<Vec<_>,_>>().map(|l| l.concat()))
        .collect::<Result<Vec<_>,_>>()?;
    Ok(Section {loops,origin:w.plane_origin(p.basis.o.map(|v| v*scale),p.basis.normal()),normal:p.basis.normal()})
}

/// **Face `face` of the drawing alone, exactly**: the region of its plane its edges bound, holes and
/// all, as a sheet of one planar face (`brep::build::face`) in millimetres, its edges the profile's
/// a prism over it would be built from.  What measures it reads (`measured`, #312).
pub(crate) fn face_brep(sk: &Sketch,face: usize) -> Result<crate::brep::Brep,String> {
    let name = |why: String| if why.starts_with('`') { why } else { format!("`{}`: {why}",sk.faces[face].name) };
    if let Some(fault) = super::profile::edge_of_no_length(sk,face) { return Err(name(fault.words(sk,face))) }
    let section = profile(sk,face,&Writer::world(sk.units.mm_per())).map_err(name)?;
    let p = crate::brep::build::Profile::of(&section).map_err(|e| name(String::from(e)))?;
    crate::brep::build::face(&p).map_err(|e| name(String::from(e)))
}

/// What a lowered region `i` is refused by, as `said` says it: of naming the statements that left its
/// faces under one name but where the face its run ends on is the cause (`Refusal::by_end`, #1886).
pub(super) fn refused(sk: &Sketch,i: usize,e: &super::lowering::Refusal) -> String { said_of(sk,i,&e.why,!e.by_end) }

/// A refusal of solid `i` in its words: `` `name`: why `` (`Sketch::solid_said`), its name not
/// said again where `why` begins with the solid's key already — a region's refusal names its
/// solid, and a chain reads `` `x`: x: `` (#948).
pub(super) fn said(sk: &Sketch,i: usize,why: impl std::fmt::Display) -> String { said_of(sk,i,why,true) }

/// `said`, and of a name its faces share only where `naming`.
fn said_of(sk: &Sketch,i: usize,why: impl std::fmt::Display,naming: bool) -> String {
    let why = why.to_string();
    let key = format!("{}: ",sk.solids[i].name);
    let why = why.strip_prefix(&key).unwrap_or(&why);
    let (faces,shared) = faces_said(sk,i).map_or((String::new(),String::new()),|(faces,shared)| {
        (format!(" (where {faces} meet)"),shared.filter(|_| naming).map_or(String::new(),|s| format!("; {s}")))
    });
    format!("`{}`{faces}: {why}{shared}",sk.solid_said(i))
}

/// The faces a region over a body's faces stands on, each by the body's name for it
/// (`part.block.edge3`), as the author wrote them — what a round or a chamfer no document named
/// (`#42.0.….taken`, a word's use) is said by where it is not built (#962): the edge or the corner
/// it is, so a statement over many faces can leave that one out.  `None` for any other solid.
fn faces_said(sk: &Sketch,i: usize) -> Option<(String,Option<String>)> {
    let SolidDef::Region {terms,..} = &sk.solids.get(i)?.def else { return None };
    let mut faces: Vec<String> = Vec::new();
    // a name the rounds of several statements written bare each leave faces under (#962): read as
    // one face in pieces on their several surfaces, where each statement's own is what is meant
    let mut shared: Vec<String> = Vec::new();
    for t in terms {
        if let crate::model::RegionShape::FaceSide {face} = &t.shape {
            let path = face.path.said(&sk.solid_name(face.solid as usize));
            if face.path.paths().iter().any(|p| super::faces::uses_naming(sk,face.solid as usize,p) > 1) && !shared.contains(&path) {
                shared.push(path.clone())
            }
            if !faces.contains(&path) { faces.push(path) }
        }
    }
    if faces.len() < 2 {
        return None;
    }
    let said = crate::vocab::all_of(&crate::vocab::faces_quoted(&faces));
    Some((said,match &shared[..] {
        [] => None,
        named => Some(format!("{} the faces of rounds or chamfers of several statements written bare under one \
            name, read as one face in pieces on their several surfaces: name each of those statements (`inside := \
            round(r: …) …`) so that each one's faces are read apart",
            named.iter().map(|f| format!("`{f}`")).collect::<Vec<_>>().join(" and ")
                + if named.len() > 1 { " name" } else { " names" })),
    }))
}
