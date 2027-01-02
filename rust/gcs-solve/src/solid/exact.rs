//! A static solid read through this kernel's B-rep (rung 3 of docs/rust-kernel-plan.md): its CAD
//! recipe built node by node, every face named by the path the faceted kernel gives it —
//! `bore.wall`, a placed copy's `placed.bore.wall` — so a body's surviving faces, its provenance
//! and its round features read the same whichever kernel evaluated it. A boolean never renames:
//! a face keeps the name of the operand face it is a piece of.
use super::*;
use crate::brep::geom;
use crate::model::Naming;
use crate::brep::topo::{Brep, FaceOrigin};
use crate::brep::recipe::Recipe;
use std::collections::BTreeSet;

/// A static solid's exact B-rep, in millimetres (`mm` of them a model unit, `cad::millimetres`)
/// about `origin` (model units, the point the facet term is evaluated about too), each face named
/// by its structured origin ([`FaceOrigin`]).
#[derive(Clone, Debug)]
pub struct Exact {
    pub brep: Brep,
    pub mm: f64,
    pub origin: [f64; 3],
    /// The faces whose facets lead, as the facet term's do — a prism's caps and a sweep's — so an
    /// edge between two faces, named by the face that leads, is named as it was.
    pub leading: BTreeSet<String>,
    /// Each face's name in its two halves, beside `brep.faces`: the primitive it is a piece of,
    /// keyed as `document::operand_primitives` keys it, and the face's own name in it (#188);
    /// empty for a swept solid supplied whole.
    pub named: Vec<(String, String)>,
}

impl Exact {
    /// Its B-rep moved by `by`, each face's origin set to its two halves (`named`): what a build
    /// that names faces by their halves takes as an operand built already (#760: a shared leaf's
    /// joined names read as no primitive's, and a round over them as none).  Moved nowhere, it is
    /// itself, to the bit.
    pub(crate) fn halved(&self, by: &geom::Rigid) -> Brep {
        let still = *by == geom::Rigid::identity();
        let mut brep = if still { self.brep.clone() } else { self.brep.moved(by) };
        let also: Vec<FaceOrigin> = brep.faces().iter().map(|f| f.name.clone()).collect();
        brep.rename_faces(|i, name| {
            let (of, face) = &self.named[i.index()];
            *name = FaceOrigin::under(of.as_str(), face.as_str());
            also[i.index()].others().iter().for_each(|n| name.answer_to(n));
        });
        brep
    }

    /// The same B-rep under names `re` rewrites (#566): its faces', their halves' and the leading
    /// ones'.
    pub(crate) fn renamed(&self, re: &Naming) -> Exact {
        self.with(self.brep.clone(), self.origin, re)
    }

    /// **Another instance's solid of the same binding** (#566): this B-rep moved by `motion` and
    /// renamed as `names` says, about its origin moved — nothing built again.
    /// A motion that reflects (a mirrored instance's, #578) reflects the B-rep (`Brep::reflected`),
    /// or says why it cannot.
    pub(crate) fn placed(&self, motion: &Rigid, names: &Naming) -> Result<Exact, String> {
        // the B-rep is about its origin, in millimetres: the origin takes the motion's
        // translation, and the B-rep its turn alone
        let turn = geom::Rigid { r: motion.r, t: [0.0; 3] };
        let brep = match motion.improper() {
            true => self.brep.reflected(&turn)?,
            false => self.brep.moved(&turn),
        };
        Ok(self.with(brep, motion.point(self.origin), names))
    }

    /// The same B-rep moved whole by `motion`, a rigid one, its origin left where it is: a body
    /// supplied about no origin (#1371).
    pub(crate) fn carried(&self, motion: &Rigid) -> Exact {
        let by = geom::Rigid { r: motion.r, t: motion.t.map(|x| x * self.mm) };
        Exact { brep: self.brep.moved(&by), ..self.clone() }
    }

    /// `brep` about `origin`, under this one's names rewritten by `re`.
    fn with(&self, mut brep: Brep, origin: [f64; 3], re: &Naming) -> Exact {
        brep.rename_faces(|_, name| {
            if !name.solid.is_empty() {
                name.solid = re.name(&name.solid);
            } else if !name.face.is_empty() {
                name.face = re.name(&name.face);
            }
        });
        Exact {
            brep,
            mm: self.mm,
            origin,
            leading: self.leading.iter().map(|f| re.name(f)).collect(),
            named: self.named.iter().map(|(of, face)| (re.name(of), face.clone())).collect(),
        }
    }
}

/// Solid `si`'s exact B-rep, or why this kernel does not build it (no length unit, a sweep, a
/// recipe node it refuses) — a caller then evaluates the facet term instead.
pub(crate) fn build(sk: &Sketch, si: usize) -> Result<Exact, String> {
    Ok(build_stratum(sk, si, false)?.0)
}

/// `build`, and — where `offer` and its root is a body — that body's written terms as it built
/// them, offered (`recipe::Offered`): the stratum the body's rounds read, which its own build then
/// goes on from (#996).  Only the reading of a body's faces offers one.
pub(crate) fn build_stratum(sk: &Sketch, si: usize, offer: bool)
    -> Result<(Exact, Option<crate::brep::recipe::Offered>), String> {
    if !super::EVALUATES {
        return Err(super::UNEVALUATED.into());
    }
    let _holding = sk.caches.held.open();
    crate::progress::made(crate::progress::Made::Built, || sk.solids[si].name.clone());
    let mm = cad::millimetres(sk);
    let origin = frame_origin(sk, si, REPORT_UNIT);
    let about = cad::RecipeOf { about: Some(origin.map(|x| x * mm)), ..Default::default() };
    let mut stratum = None;
    let ex = cad::built(sk, si, about, |recipe| {
        let mut build = || {
            let (mut built, leading, offered) = nodes(sk, si, recipe, origin, None, offer)?;
            stratum = offered;
            let brep = built.remove(&recipe.root).ok_or("recipe: no root")?;
            Ok(named(brep, mm, origin, leading))
        };
        // (one read back offers no stratum: the body's own build, where it too is not read back, makes
        // the terms again)
        match &sk.caches.incremental {
            Some(cache) => cache.body(sk, si, recipe, mm, origin, build),
            None => build(),
        }
    })??;
    Ok((ex, stratum))
}

/// **Solid `si`'s written terms, built where it is** (#961): the nodes its root body's stock,
/// unions, cuts and commons need — what reads its faces (a round's fill and cut) left unbuilt —
/// each as `build` builds it about `si`'s origin (millimetres), by the node's id: what a reading
/// of the body's terms against one another classifies, with no Boolean of the body made.  Where
/// a needed node reads others no walk here lists, every node but the root is built.
pub(crate) fn operands(sk: &Sketch, si: usize) -> Result<(Recipe, BTreeMap<i64, Brep>), String> {
    use crate::brep::recipe::Node;
    let mm = cad::millimetres(sk);
    let origin = frame_origin(sk, si, REPORT_UNIT);
    let recipe = cad::recipe_of_terms(sk, si, origin.map(|x| x * mm))?;
    let of: BTreeMap<i64, &Node> = recipe.nodes.iter().map(|n| (n.id, &n.node)).collect();
    let mut wanted: Option<BTreeSet<i64>> = match of.get(&recipe.root) {
        Some(Node::Body(b)) => Some(std::iter::once(b.stock)
            .chain(b.on.iter().chain(&b.cut).chain(&b.bound).copied()).collect()),
        _ => None,
    };
    // every node those read, all the way down
    let mut pending: Vec<i64> = wanted.iter().flatten().copied().collect();
    while let (Some(id), Some(w)) = (pending.pop(), wanted.as_mut()) {
        // a body is built as its own (`nodes`), reading nothing here
        let reads = crate::brep::recipe::plan::reads;
        match of.get(&id).filter(|n| !matches!(n, Node::Body(_))).map(|n| reads(n)) {
            Some(Some(more)) => pending.extend(more.into_iter().filter(|m| w.insert(*m))),
            Some(None) => wanted = None,
            None => {}
        }
    }
    let wanted =
        wanted.unwrap_or_else(|| of.keys().copied().filter(|&id| id != recipe.root).collect());
    let (built, _, _) = nodes(sk, si, &recipe, origin, Some(&wanted), false)?;
    Ok((recipe, built))
}

/// The least tolerance (mm) a solid built about `origin` (model units, each `mm` millimetres)
/// is built to: the rounding of coordinates read where it stands, before the shift — a few units in
/// the last place of the largest.  What gates a round of it builds to the same (`lowering::Making`),
/// so the piece it was held to is the piece the body takes.
pub(crate) fn floor(origin: [f64; 3], mm: f64) -> f64 {
    16.0 * f64::EPSILON * origin.iter().fold(0.0f64, |m, x| m.max(x.abs())) * mm
}

/// How many bodies one on the next are made each asking for the one below it (`nodes`): 512 empty
/// ones so asked overflowed a test's stack of two megabytes.
const DEEP: usize = 32;

/// `recipe`'s nodes built about `origin` (model units) for solid `si` — those of `only` where it
/// says (the root then not among them), else every one — the faces whose facets lead, and the
/// root body's written terms offered (`recipe::Offered`), where `offer` and the root is a body.
#[allow(clippy::type_complexity)]
fn nodes(sk: &Sketch, si: usize, recipe: &Recipe, origin: [f64; 3],
         only: Option<&BTreeSet<i64>>, offer: bool)
    -> Result<(BTreeMap<i64, Brep>, BTreeSet<String>, Option<crate::brep::recipe::Offered>), String> {
    use crate::brep::recipe::{self as recipe_, Node};
    // no order builds a node made of itself, and a body among the nodes is asked of its own recipe,
    // which would ask for this one's again (#1891): refused by its solid first
    if let Some(refused) = recipe_::plan::cyclic(recipe, [recipe.root]) {
        return Err(refused.to_string());
    }
    let mm = cad::millimetres(sk);
    let floor = floor(origin, mm);
    let mut built = BTreeMap::new();
    let mut leading = BTreeSet::new();
    // each node as what a body built of it says calls it
    let names: BTreeMap<i64, String> = recipe.nodes.iter().map(|n| (n.id, n.called())).collect();
    // a body's written terms built once, however many of its rounds roll against them (#996), each
    // known by the identities of the nodes it is made of (#1068 G5)
    let mut strata = recipe_::Strata::of(recipe);
    // an operand of one binding with others is its representative's B-rep, built once and placed
    // (#566), moved into this one's place; its faces are named already.  One of this solid's own
    // instance is read where this one is built, its preimage (#578); a mirrored one of another
    // instance is read as it is published, reflected.  And a body among them is its own build,
    // remembered (`Sketch::exact_solid`): what reads a body reads it once, however many are built
    // of it one on the next — a boat's hull, its well cut, what stands on it united, its rooms
    // opened, each a body of the last, made every one before it again, its rounds rolled again
    // with it
    let bound = |i: usize| sk.solids[i].binding.as_ref();
    let made = |n: &recipe_::Named| {
        let i = n.id as usize;
        let body = matches!(n.node, Node::Body(_));
        let own = bound(i).zip(bound(si)).is_some_and(|(a, b)| a.at == b.at);
        let mirrored = bound(i).is_some_and(|b| b.mirror.is_some());
        // a body's rounds and chamfers its own node here (`cad::Walk::lump`): the first stands for
        // every one no name was given, and its own build is its own pieces alone, so read as that
        // the body lost the rest (#904 A16)
        let shared = sk.shared(i) && !matches!(n.node, Node::Lowered(_));
        let leaf = if i == si {
            None
        } else if own {
            (shared || body).then(|| sk.exact_preimage(i))
        } else {
            (shared || mirrored || body).then(|| sk.exact_part(i))
        };
        leaf.and_then(Result::ok)
    };
    // a body asks the one it stands on, which asks the next: where they stand deeper than the stack
    // is to be spent on, every `DEEP`th is made first, from the lowest up, and each stops at the
    // one below it made already
    let mut depth: BTreeMap<i64, usize> = BTreeMap::new();
    for n in &recipe.nodes {
        let under = recipe_::plan::reads(&n.node).into_iter().flatten().filter_map(|m| depth.get(&m)).max();
        let d = under.copied().unwrap_or(0) + matches!(n.node, Node::Body(_)) as usize;
        depth.insert(n.id, d);
        if d > 0 && d % DEEP == 0 && matches!(n.node, Node::Body(_)) {
            made(n);
        }
    }
    // **only what the root is built of is built**: walked down from it, stopping at each node made
    // already, so what such a node was itself made of is not made again to be read by nothing — a
    // deck with thirty rounds rolled on it, rounded once more, rolled the thirty again
    let of: BTreeMap<i64, &recipe_::Named> = recipe.nodes.iter().map(|n| (n.id, n)).collect();
    let mut leaves = BTreeMap::new();
    let mut wanted: BTreeSet<i64> = only.map_or_else(|| BTreeSet::from([recipe.root]), |w| w.iter().copied().collect());
    let mut pending: Vec<i64> = wanted.iter().copied().collect();
    while let Some(id) = pending.pop() {
        let Some(n) = of.get(&id) else { continue };
        if let Some(x) = made(n) {
            leaves.insert(id, x);
            continue;
        }
        match recipe_::plan::reads(&n.node) {
            Some(more) => pending.extend(more.into_iter().filter(|m| wanted.insert(*m))),
            // (a node whose reading no walk lists: every node)
            None => pending.extend(of.keys().copied().filter(|m| wanted.insert(*m))),
        }
    }
    // the root body, where the root is one, to offer its stratum once it is built
    let mut root: Option<&recipe_::Body> = None;
    for n in &recipe.nodes {
        let id = n.id;
        if !wanted.contains(&id) || only.is_some() && id == recipe.root {
            continue;
        }
        if let Some(x) = leaves.get(&id) {
            let t = std::array::from_fn(|k| (x.origin[k] - origin[k]) * mm);
            built.insert(id, x.halved(&geom::Rigid { t, ..geom::Rigid::identity() }));
            leading.extend(x.leading.iter().cloned());
            continue;
        }
        // the stratum a body's rounds read, made once for the drawing (`faces::cached`), is what
        // the body goes on from to make them and what a round rolls a ball against, wherever it is
        // made of what this build made (#996): never made again for the body, nor for each round
        let stratum = match &n.node {
            Node::Body(body) if id == recipe.root => {
                root = Some(body);
                (!body.is_written()).then(|| (body, vec![si]))
            }
            Node::Lowered(l) => l.stratum.as_ref().map(|body| (body, super::faces::bodies_read(sk, id as usize))),
            _ => None,
        };
        if let Some((body, of)) = stratum {
            // one another build made of the same nodes, by their identities
            for o in of {
                let Some(offered) = super::faces::stratum_made(sk, o) else { continue };
                if recipe_::known_stratum(&mut strata, body, floor, &offered) {
                    break;
                }
            }
        }
        // a stratum to offer is kept as it is made (a body with no late terms is otherwise built
        // straight into its own B-rep)
        if let (true, Some(body)) = (offer && id == recipe.root, root) {
            recipe_::written(body, &built, &names, floor, &mut strata)?;
        }
        // a set with no end kept with a body (#953, #1870) is refused by the name of the solid it is a
        // term of, which its statement is found by (#1869)
        let mut b = n.node.built_among(&built, &names, floor, &mut strata).map_err(|e| {
            let kept = super::defined::kept_endless(sk, id as usize);
            if kept { cad::said(sk, id as usize, e) } else { e.to_string() }
        })?;
        let sol = &sk.solids[id as usize];
        match &sol.def {
            SolidDef::Placed { source, .. } | SolidDef::Mirrored { source, .. } => {
                let paths = operand_paths(sk, *source as usize);
                b.rename_faces(|_, name| {
                    let (of, face) = name.parts();
                    let path = paths.get(of).map(String::as_str).unwrap_or(of);
                    let placed = super::document::placed_name(&sol.name, path);
                    if leading.contains(&format!("{of}.{face}")) {
                        leading.insert(format!("{placed}.{face}"));
                    }
                    *name = FaceOrigin::under(placed, face);
                });
            }
            // a body's faces are its operands', named as they were — where its node is a body's (a
            // shell's cavity is one construction standing for the solids it is made of, `shelled`)
            SolidDef::Body { .. } if matches!(n.node, crate::brep::recipe::Node::Body(_)) => {}
            _ => {
                // a turn's ends do not lead
                let caps = if matches!(sol.def, SolidDef::Revolve { .. }) { &[][..] } else { sol.caps() };
                b.rename_faces(|_, name| {
                    let own = name.joined();
                    if caps.contains(&own.as_str()) {
                        leading.insert(format!("{}.{}", sol.name, own));
                    }
                    *name = FaceOrigin::under(&sol.name, own);
                });
            }
        }
        built.insert(id, b);
    }
    let offered = root.filter(|_| offer).and_then(|body| recipe_::offered(&strata, body, floor));
    Ok((built, leading, offered))
}

/// A B-rep whose faces carry structured origins ([`FaceOrigin`]: a recipe's, a swept body's), as
/// an `Exact`: each face's halves recorded in `named`.
pub(crate) fn named(brep: Brep, mm: f64, origin: [f64; 3], leading: BTreeSet<String>) -> Exact {
    let named = brep.faces().iter().map(|f| {
        let (of, face) = f.name.parts();
        (of.to_string(), face.to_string())
    }).collect();
    Exact { brep, mm, origin, leading, named }
}

/// A face's origin formatted with a dot between solid key and face name.
pub(crate) fn joined(name: &FaceOrigin) -> String { name.joined() }

/// Static solid `si`'s B-rep as an export built it where it stands (millimetres,
/// `brep::export::exact`), as an `Exact` about the solid's origin, as `build` stands one (#592).
pub(crate) fn about_origin(sk: &Sketch, si: usize, world: &Brep) -> Exact {
    let mm = cad::millimetres(sk);
    let origin = frame_origin(sk, si, REPORT_UNIT);
    let t = origin.map(|x| -x * mm);
    named(world.moved(&geom::Rigid { t, ..geom::Rigid::identity() }), mm, origin, BTreeSet::new())
}

/// Swept body `si`'s exact B-rep as this kernel builds it (`brep::export::exact`, at the gross
/// bars), about the origin, each face named as `build` names a static solid's (#212): the blank's
/// by its primitive, a cut's by the placement that cuts it and the cutter's face that made it.
pub(crate) fn swept(sk: &Sketch, si: usize) -> Result<Exact, String> {
    let mm = cad::millimetres(sk);
    if let Some(x) = sk.supplied_exact_solid(si).filter(|x| !x.named.is_empty()) {
        return Ok((*x).clone());
    }
    let say = crate::brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
    let built = crate::brep::export::exact_part(sk, si, None, None, &say).map_err(|r| r.message)?;
    Ok(named(built.solid, mm, [0.0; 3], BTreeSet::new()))
}

/// Swept body `si`'s exact B-rep as its faces are read (#1974), named as `swept` names it: the body a
/// file of it has, each fitted face within the tolerance a file is held to where none is stated
/// (`brep::export::held_to`), and not at the gross bars a picture is drawn at, where a face may stand
/// a quarter of a millimetre off its surface with nothing said.
pub(crate) fn swept_as_made(sk: &Sketch, si: usize) -> Result<Exact, String> {
    let built = crate::brep::export::made(sk, si).map_err(|r| r.message)?;
    Ok(named(built.solid, cad::millimetres(sk), [0.0; 3], BTreeSet::new()))
}
