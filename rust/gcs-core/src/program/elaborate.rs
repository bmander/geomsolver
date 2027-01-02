//! One pass of the elaboration (`program::elaborate`), phase by phase over one context (`Elab`):
//! the document's unit, the checks of its text, the flattener's expansion, names, geometry,
//! memberships and holds, motions and generated profiles, seeds, constraints, the planes' places,
//! solids, expressions and root choices — each phase a function, in the order they run.

use super::entities::{self, build, crosses_views, settle_deferred, Deferred};
use super::gauges::{self, Gauges};
use super::regions::{self, Probes};
use super::relations::{self, constrain, repeated};
use super::resolve::{self, Resolver};
use super::solids::{solid_claims, solids};
use super::{
    defined_twice, envelopes, generated, motions, opposites, planes, rings, shadowing, surfaces,
    least, variational, views, words, stations,
};
use super::{Again, Code, Diag, Elaborated, Made, SourceMap};
use crate::expr;
use crate::flatten::{Directions, Expansion, Listed, Named, Opposite};
use crate::ir::{Operation as StmtKind, Statement};
use crate::model::{entity_name, EntKind, EntRef, Sketch};
use crate::syntax::{Program, StmtId};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

/// **What an elaboration pass writes**, carried through every phase and into each relation it
/// states (`constrain`, `apply_gauge`): the document read, the sketch it comes to, the names
/// resolved and the source map, the diagnostics, and what statements gather before it is applied
/// — each tangency's derivative by the key the flattener gave its use, every gauge (applied once
/// all are in, #113) and each region solid's terms by its probe.
pub(super) struct Elab<'p> {
    pub(super) doc: &'p Program,
    pub(super) sk: Sketch,
    pub(super) res: Resolver,
    pub(super) map: SourceMap,
    pub(super) diags: Vec<Diag>,
    pub(super) duals: BTreeMap<String, usize>,
    /// Each use of a set that puts a point on it, by the key the flattener gave it, into
    /// `Sketch::set_uses` (`set_uses::record`), and what the relation being stated came to.
    pub(super) set_uses: BTreeMap<String, usize>,
    pub(super) came_to: super::set_uses::CameTo,
    pub(super) gauges: Gauges,
    pub(super) probes: Probes,
    /// The points bound along drawn curves (#74), by the point.
    pub(super) ranging: super::ranging::Ranging,
    /// Each `claim { … }` block (#460), by its id and the path of the copy it was written in,
    /// to the index its relations carry (`Constraint::witness`): one claim per block per copy.
    pub(super) witnesses: BTreeMap<(StmtId, Vec<crate::ir::PathStep>), u32>,
    /// The planes placed in this `elaborate`'s passes, by what they were placed from.
    pub(super) placing: &'p views::PlaceMemo,
    /// The contacts with a spline whose place along it nothing wrote, each sought where the curve
    /// passed nearest its point as it was stated (`entities::sheet_seeds`).
    pub(super) sought: BTreeSet<u32>,
    /// The sweep of each claim over measurements a `claim every t: …` holds (#74), by its place in
    /// `Expansion::measured_claims`.
    pub(super) swept: Vec<(u32, crate::model::Sweep)>,
    /// The planar profiles whose tool waits for the rows (#70, `generated::late`).
    pub(super) late: Vec<generated::Late>,
}

impl Elab<'_> {
    /// The index of the `claim { … }` block `k` written at `path` (#460), minted the first time
    /// it is asked.  A witness a defined word's body made stands under the use's path as well,
    /// where the word's relations were stamped as the use's: a block holds no instance, so the
    /// trailing instances of such a path are applications, and the block is found past them.
    pub(super) fn witness_block(&mut self, k: StmtId, path: &[crate::ir::PathStep]) -> u32 {
        let mut at = path.len();
        while at > 0
            && !self.witnesses.contains_key(&(k, path[..at].to_vec()))
            && matches!(path[at - 1], crate::ir::PathStep::Instance(_))
        {
            at -= 1;
        }
        let key = if self.witnesses.contains_key(&(k, path[..at].to_vec())) {
            (k, path[..at].to_vec())
        } else {
            (k, path.to_vec())
        };
        let n = self.witnesses.len() as u32;
        *self.witnesses.entry(key).or_insert(n)
    }
}

/// The flattener's statements, as the phases read them: every one (`body`), those that state
/// something (`stating`: every statement but a `ring`'s turned copy's, whose relations, holds and
/// claims are its representative's turned, §12.4 — its declarations are built), and the
/// redeclarations skipped (`names`).
struct Flat<'a> {
    expansion: &'a Expansion,
    body: Vec<&'a Statement>,
    stating: Vec<&'a Statement>,
    skip: BTreeSet<StmtId>,
}

/// `elaborate`, with the sets in `refused` walked as sets and the instances in `standing` given no
/// frame of their own — or `Err` naming the sets drawn as
/// elements that are none, for another pass.
/// `crossed`: points a bound carried across in a pass before, by key, and the numbers that pass
/// gave them, written over their seeds (`elaborate`).  `pose`: where a pass before solved, by
/// key, where the faces a block runs over are read (`at_solve::stands`, `at_solve::at_solve`):
/// empty, at the seeds; none, not worked out yet, so a pass that would read one reads none and
/// says so (`SourceMap::unfaced`).
pub(super) fn elaborate_in(
    p: &Program,
    refused: &BTreeSet<String>,
    standing: &BTreeSet<String>,
    crossed: &BTreeMap<String, Vec<f64>>,
    corners: &BTreeMap<String, Vec<f64>>,
    named: &Named,
    faces_settled: bool,
    pose: Option<&super::Stood>,
    placing: &views::PlaceMemo,
    carried: &std::cell::RefCell<crate::model::Caches>,
) -> Result<Elaborated, Again> {
    let mut cx = Elab {
        doc: p,
        sk: Sketch::new(),
        res: Resolver::default(),
        map: SourceMap::default(),
        diags: Vec::new(),
        duals: BTreeMap::new(),
        set_uses: BTreeMap::new(),
        came_to: Default::default(),
        gauges: Gauges::default(),
        probes: Probes::default(),
        ranging: Default::default(),
        witnesses: BTreeMap::new(),
        placing,
        sought: BTreeSet::new(),
        swept: Vec::new(),
        late: Vec::new(),
    };
    // what the pass before built of its solids, each entry keyed by all it read (#994)
    cx.sk.caches = std::mem::take(&mut *carried.borrow_mut());
    unit(&mut cx);
    check_text(&mut cx);
    let expansion = expand(&mut cx, refused, standing, named);
    let body: Vec<&Statement> = expansion.flat.iter().collect();
    // a turned copy's relation stating a bound of its own region solid's probe states it: never a
    // row, it is the copy's solid's term, read over the copy's turned points — and so does one of
    // any other point its set is read at, whatever its key, and a bound on its distances from
    // sets (a countersink's, #948)
    let probes: BTreeSet<&str> = expansion.probes.iter().map(String::as_str).collect();
    let reads_probe = |st: &Statement| match &st.kind {
        crate::ir::Operation::Relation(r) => r.form.written().is_some_and(|w| {
            w.ops.iter().any(|o| {
                crate::flatten::is_probe(&o.root.text) || probes.contains(o.root.text.as_str())
            })
        }),
        // a bound on measurements is a term of the region solid whose point it reads, never a
        // row: the copy's own solid's, over its turned sets — an equation of integrals is the
        // drawing's (§6.25)
        crate::ir::Operation::Measured(m) => !m.integrates(),
        _ => false,
    };
    stray_units(&mut cx, &body);
    let skip = names(&mut cx, &body, &expansion.opposites);
    // nothing stated of what `names` left unmade either (a round it refused, #948)
    let stating: Vec<&Statement> = body.iter().copied()
        .filter(|st| !skip.contains(&st.id) && (!st.turned || reads_probe(st)))
        .collect();
    let flat = Flat { expansion: &expansion, body, stating, skip };
    let deferred = geometry(&mut cx, &flat);
    // a plane a valued frame's block draws in is shown as the source reads it (#823)
    for (key, said) in &expansion.carried_planes {
        if let Some(f) = cx.res.of.get(key).filter(|e| e.kind == crate::model::EntKind::Frame) {
            cx.sk.plane_names.insert(f.i() as u32, said.clone());
        }
    }
    // a curve between an arc and another edge takes that arc's weights (0.379)
    for (key, pair) in &expansion.beside {
        let of = |n: &str| cx.res.of.get(n).copied();
        if let (Some(e), [Some(a), Some(b)]) = (of(key), [0, 1].map(|i| of(&pair[i]))) {
            if e.kind == EntKind::Spline {
                cx.sk.splines[e.i()].beside = Some([a, b]);
            }
        }
    }
    super::developed::panels(&mut cx, &expansion.panels);
    station_reads(&mut cx, &flat);
    let (drawn, kept_off) = memberships(&mut cx, &flat, &deferred)?;
    // a development's laid rails, curves over what the geometry built, once the plane it is laid
    // in is known (#645)
    super::developed::developments(&mut cx, &expansion.developed, &flat.body);
    // and each band's term at its probe (#645)
    super::developed::sheets(&mut cx, &expansion.sheets);
    // and each closed shell's inside at its probe (#953)
    super::developed::enclosed(&mut cx, &expansion.shells);
    let held = holds(&mut cx, &flat, &deferred, crossed, corners);
    // a statement that drew a point states nothing more, so the point is drawn there still: what
    // gives a point its place after the memberships is to say so to `planes::incidences` (#141)
    debug_assert!(cx.map.drawn.iter().all(|(&p, &v)| cx.sk.plane_of(p) == Some(v)),
                  "a point a statement drew in a plane was placed elsewhere");
    let planar = motions(&mut cx, &flat);
    seen_by_blocks(&mut cx, &flat);
    let settled = seeds(&mut cx, &deferred, &held);
    let extruded = prism_sides(&mut cx, &flat);
    let (generated, held_in_space) = held_envelopes(&mut cx, &flat, &planar, &extruded);
    let (after_solids, on_followed) = constraints(&mut cx, &flat, &drawn, &kept_off);
    stations::beside(&mut cx, &expansion.stations_beside);
    // a plane whose axes the relations just stated hold through one point stands there (#850)
    entities::stood_on_points(&mut cx.sk);
    walked(&mut cx, &flat.body, &deferred, &held);
    super::rounds::rounds(&mut cx, &flat.body, &deferred, &held);
    // a round at a right turn is drawn from its end
    super::curves::over_turned_arcs(&mut cx.sk, &cx.res, &flat.body, cx.doc,
                                    &flat.expansion.instances, &mut cx.diags);
    twins(&mut cx, &flat);
    let in_frames = entities::stated_in_frames(&mut cx.sk, &deferred, &held);
    if entities::stated_on_curves(&mut cx.sk, &deferred, &held, false) || in_frames {
        settle_deferred(&mut cx.sk, &cx.res, &deferred, &held, &mut Vec::new());
        views::relift(&mut cx.sk);
    }
    place_planes(&mut cx, &deferred, &held, settled);
    if entities::stated_on_curves(&mut cx.sk, &deferred, &held, true) {
        // what was said of a seed was said where it was first read (`seeds`)
        settle_deferred(&mut cx.sk, &cx.res, &deferred, &held, &mut Vec::new());
    }
    let Elab { sk, map, doc, sought, .. } = &mut cx;
    entities::sheet_seeds(sk, &held, sought, |c| map.site_of_constraint(c)
        .and_then(|s| doc.stmt(s.stmt)).is_some_and(crate::syntax::Stmt::reads_at));
    cx.sk.weigh_beside();
    stations::links_begun(&mut cx, &expansion.links_wanted, carried)?;
    let made = solids_and_surfaces(&mut cx, &flat, named, faces_settled, pose, &generated,
                                   &held_in_space);
    // the solids built to name their faces are the next pass's to start from (#994): handed over
    // where this pass ends here, copied where it goes on
    *carried.borrow_mut() = match &made {
        Err(_) => std::mem::take(&mut cx.sk.caches),
        Ok(()) => cx.sk.caches.clone(),
    }.carried();
    made?;
    expressions(&mut cx, &flat, &on_followed);
    regions_read(&mut cx, &flat, &after_solids);
    stations::reads_still(&mut cx, &flat.body);
    stations::begun(&mut cx, &expansion.stations_beside);
    // what nothing seeded, once every seed is in: the seeds say no side of it (#904 A13)
    cx.map.unseeded = entities::unseeded(&cx.sk, &deferred);
    Ok(finish(cx, &flat))
}

/// **The numbers of the geometry a face family's stations read** (#243 L1), once the geometry is
/// built and before any expression is worked out: each held as its scalar stands, so it is no
/// unknown of the drawing and every station reads it where the drawing put it.
fn station_reads(cx: &mut Elab<'_>, flat: &Flat<'_>) {
    use crate::model::{HELD_R, HELD_X, HELD_Y, HELD_Z};
    for (read, abs, rest) in &flat.expansion.reads {
        let found = cx.res.of.get(abs).copied().and_then(|e| {
            let (last, path) = rest.split_last()?;
            let path: Vec<crate::syntax::Seg> = path.iter()
                .map(|f| crate::syntax::Seg::Field(crate::syntax::Name::new(f.as_str())))
                .collect();
            let e = resolve::follow(&cx.sk, e, &path).ok()?;
            let field = match (e.kind, last.as_str()) {
                (EntKind::Point, "x") => HELD_X,
                (EntKind::Point, "y") => HELD_Y,
                (EntKind::Point, "z") => HELD_Z,
                (EntKind::Circle | EntKind::Arc, "r") => HELD_R,
                _ => return None,
            };
            Some((e, field, cx.sk.held_read(e, field)?))
        });
        let Some((e, field, value)) = found else {
            let at = cx.res.declared_at.get(abs).copied().unwrap_or_default();
            cx.diags.push(Diag::new(Code::E103, at, None, format!(
                "`{read}` is no number of the geometry a station can read: a point's `x`, `y` or \
                 `z`, or a circle's or an arc's `r`")));
            continue;
        };
        cx.sk.hold(read, value, crate::units::Dim::LENGTH);
        if let Some(h) = cx.sk.held.get_mut(read) {
            h.reads = Some((e, field));
        }
    }
}

/// **Phase 0: the document's unit**, before *anything* reads a number.
///
/// A literal with a unit on it converts to this one, and a document that names none is in
/// millimetres (spec §3.3.2, [0.93]).  It is read from the **unexpanded root** because a unit is
/// document preamble and a component is reusable: a `unit` line anywhere else is refused
/// (`style_sheet`) rather than quietly doing nothing.  It comes before the curve families,
/// because a family's body is a number-bearing text like any other.
fn unit(cx: &mut Elab<'_>) {
    let mut said = false;
    for st in &cx.doc.root().body {
        let crate::syntax::StmtKind::Unit(n) = &st.kind else { continue };
        if said {
            cx.diags.push(Diag::within(
                Code::E040,
                n.span,
                st.id,
                "the document's unit is already stated above — one document, one \
                 unit"
                    .to_string(),
            ));
            continue;
        }
        said = true;
        match crate::units::Units::with_length(&n.text) {
            Ok(u) => cx.sk.units = u,
            Err(message) => {
                cx.diags.push(Diag::within(Code::E040, n.span, st.id, message))
            }
        }
    }
}

/// What is asked of the text before anything is expanded: a name a document declares over a
/// built-in, before anything reads either; a component defined twice; every relation word and
/// import, as written (§9.9, §14.4); every interface and the types naming one (§8.1 [0.84]).
fn check_text(cx: &mut Elab<'_>) {
    shadowing(cx.doc, &mut cx.diags);
    defined_twice(cx.doc, &mut cx.diags);
    words::check(cx.doc, &mut cx.diags);
    crate::flatten::interface_faults(cx.doc, &mut cx.diags);
    super::lying_points(cx.doc, &mut cx.diags);
}

/// **Phase 1a: the flattener's expansion**, its diagnostics said and the unknowns the source
/// declared handed to the sketch — a solved fold and the expression graph read their seeds and
/// dimensions as they are built.
fn expand(
    cx: &mut Elab<'_>,
    refused: &BTreeSet<String>,
    standing: &BTreeSet<String>,
    named: &Named,
) -> Expansion {
    let mut expansion = crate::flatten::expand_faces(cx.doc, cx.sk.units, refused, standing, named);
    // an expansion cut short at its limit is no drawing: what was made of it reads names the
    // rest would have made, so nothing is built, and its one E103 is all that is said (#625)
    if expansion.overflowed {
        expansion.flat.clear();
    }
    cx.map.private_names = expansion.private_names.clone();
    cx.map.apart = std::mem::take(&mut expansion.apart);
    cx.map.flush = std::mem::take(&mut expansion.flush);
    cx.map.pruned = std::mem::take(&mut expansion.pruned);
    cx.map.unmade = std::mem::take(&mut expansion.unmade);
    cx.map.along = std::mem::take(&mut expansion.along);
    cx.map.every = std::mem::take(&mut expansion.every);
    cx.map.unread = std::mem::take(&mut expansion.unread);
    cx.map.counted = std::mem::take(&mut expansion.counted);
    cx.map.unbuilt = std::mem::take(&mut expansion.unbuilt);
    cx.map.sets = std::mem::take(&mut expansion.sets);
    cx.map.made_of = std::mem::take(&mut expansion.made_of);
    // an instance drawn has its path; one cut short (a recursion refused) has none and is not one
    cx.map.called = expansion.aliases.clone();
    cx.map.instances = expansion.instances.iter().filter(|i| !i.drawn || !i.path.is_empty())
        .map(|i| super::Instanced { path: super::InstPath(i.path.clone()), prefix: i.prefix.clone(),
                                    comp: i.comp, drawn: i.drawn })
        .collect();
    cx.sk.declared = std::mem::take(&mut expansion.unknowns);
    cx.sk.limits = std::mem::take(&mut expansion.limits);
    cx.sk.parameters = std::mem::take(&mut expansion.parameters);
    cx.sk.materials = std::mem::take(&mut expansion.materials);
    // each face family's running number, held where its drawn station stands (#243 L1)
    for (name, &(dim, at)) in &expansion.held {
        cx.sk.hold(name, at, dim);
    }
    // what a declaration needs made first stands above it, wherever it is written (P2)
    expansion.flat = super::ordered::ordered(std::mem::take(&mut expansion.flat),
                                             super::ordered::Needs::Drawing(&expansion.instances));
    cx.diags.extend(expansion.diagnostics.iter().cloned());
    // each joint's value written in where it is read (#398 D), before anything reads a number
    let reads = std::mem::take(&mut expansion.joint_reads);
    cx.res.moved =
        super::joint_values::settle(&cx.sk, &mut expansion.flat, &reads, &mut cx.diags);
    cx.res.normals = expansion.normals.clone();
    cx.res.charts = expansion.charts.clone();
    cx.res.joints = expansion.joints.clone();
    cx.res.misplaced = expansion.misplaced.clone();
    expansion
}

/// A `unit` the expansion carried out of a component or a block, refused.
fn stray_units(cx: &mut Elab<'_>, body: &[&Statement]) {
    for st in body {
        // a `unit` inside a component or a block is expanded into the flat list and read by
        // nobody — phase 0 takes the root's alone, a component being reusable and a unit being
        // the document's.  Silence there is exactly what §13.1 forbids, so it is a diagnostic.
        if let StmtKind::Unit(n) = &st.kind {
            if !cx.doc.root().body.iter().any(|r| r.id == st.id) {
                cx.diags.push(Diag::within(
                    Code::E040,
                    n.span,
                    st.id,
                    "a document's unit is stated once, at the top — not inside a \
                     component or a block"
                        .to_string(),
                ));
            }
        }
    }
}

/// **Phase 1b: names, in one pre-pass.**  Indices come from declaration order within a kind,
/// which is `primitives()` order, which is the order phase 2 builds in.  The statements skipped,
/// returned: a redeclaration is skipped rather than merged, and *which* statement was skipped is
/// remembered — inferring it later from the name would find the one that won.
fn names(cx: &mut Elab<'_>, body: &[&Statement], opposites: &BTreeMap<String, Opposite>)
    -> BTreeSet<StmtId> {
    let (p, res) = (cx.doc, &mut cx.res);
    let mut count: BTreeMap<EntKind, u32> = BTreeMap::new();
    let mut skip: BTreeSet<StmtId> = BTreeSet::new();
    let mut unmade: BTreeSet<&str> = BTreeSet::new();
    let mut late: Vec<String> = Vec::new();
    // what each name is declared as, where a corner round asks of its curves (#948): before
    // any is counted, so one declared after the round is known too
    let rounded = body.iter().any(|st| super::rounds::is_round(st));
    let declared: BTreeMap<&str, EntKind> = match rounded {
        true => body.iter().rev().filter_map(|st| match &st.kind {
            StmtKind::Decl(d) => Some((d.name.key().text.as_str(), d.kind)),
            _ => None,
        }).collect(),
        false => BTreeMap::new(),
    };
    // the statements that declare again what one before them declared: none of what such a one makes
    // is counted, the points a curve read off a sheet brings with it standing before the curve's own
    // name, as phase 2 makes none of it
    let mut said: BTreeSet<&str> = BTreeSet::new();
    let again: BTreeSet<StmtId> = body.iter().filter_map(|st| match &st.kind {
        StmtKind::Decl(d) => (!said.insert(&d.name.key().text)).then_some(st.id),
        StmtKind::Chain(c) => (!said.insert(&c.name.key().text)).then_some(st.id),
        _ => None,
    }).collect();
    for st in body {
        let (name, kind, round) = match &st.kind {
            StmtKind::Decl(d) => (&d.name, d.kind, d.round.as_deref()),
            StmtKind::Chain(c) => (&c.name, EntKind::Face, None),
            _ => continue,
        };
        // the *key*, which is resolution's question: an anonymous key is its own offset and a
        // copy's carries its prefix, so only a name the source wrote twice can actually collide
        let key = &name.key().text;
        // a corner round beside a curve that is neither a line nor an arc, or beside an arc
        // declared apart from the chain (#948, #962): said once, at the round, and nothing of it
        // made — the parser, which cannot know a name's kind, wrote the round's ends as a line's
        // (`re.p2`, `re.p1`), which an arc has none of, and each row of it would be one over an
        // arc never built.  An arc declared in the chain has its ends named as an arc's.
        let named = match &st.kind {
            StmtKind::Decl(d) if round.is_some() => [1, 2].map(|slot| {
                let r = d.children.get(slot).and_then(|g| g.first()).and_then(|k| k.as_ref())?;
                match r.path.last() {
                    Some(crate::syntax::Seg::Field(n)) => Some(n.text.clone()),
                    _ => None,
                }
            }),
            _ => [None, None],
        };
        let refused = |r: &crate::syntax::Ref, end: &Option<String>| {
            let kind = *declared.get(r.root.text.as_str()).filter(|_| r.path.is_empty())?;
            let as_line = end.as_deref().is_some_and(|f| matches!(f, "p1" | "p2"));
            match kind {
                EntKind::Line => None,
                EntKind::Arc if !as_line => None,
                EntKind::Arc => Some(format!(
                    "a round names the ends of a side it is not declared with as a line's, and \
                     `{}` is an arc declared apart from the chain: declare it in the chain, \
                     `(…) -> round(…) ({} := arc(…))`, where the round reads its ends",
                    crate::syntax::ref_text(r), crate::syntax::ref_text(r))),
                other => Some(format!(
                    "{}: round a curve's edge by a round of the solid it bounds",
                    super::rounds::not_sides(&crate::syntax::ref_text(r), &other.a()))),
            }
        };
        let curve = round.and_then(|k| {
            [(&k.from, &named[0]), (&k.to, &named[1])].into_iter().find_map(|(r, e)| refused(r, e))
        });
        if let Some(why) = curve {
            cx.diags.push(Diag::within(Code::E040, st.span, st.id, why));
            skip.insert(st.id);
            unmade.insert(key.as_str());
            continue;
        }
        if let Some(&was) = res.declared_at.get(key) {
            // …but the message shows what the source calls it, and spells the kind where it
            // calls it nothing, so a key cannot leak here even if that argument ever breaks
            let who = name.shown().map_or_else(
                || crate::syntax::decl_head(kind, name),
                |n| n.text.clone(),
            );
            cx.diags.push(Diag::within(
                Code::E001,
                name.span(),
                st.id,
                format!(
                    "`{who}` is declared twice; the first is at line {}",
                    p.line_col(was.lo as usize).0
                ),
            ));
            skip.insert(st.id);
            continue; // the second, so every later reference still resolves to the first
        }
        if again.contains(&st.id) {
            skip.insert(st.id);
            continue;
        }
        res.declared_at.insert(key.clone(), name.span());
        if let StmtKind::Chain(c) = &st.kind {
            res.chains.insert(key.clone(), c.clone());
            if !c.closed {
                continue; // an open traversal binds a name but allocates no face
            }
        }
        if let StmtKind::Decl(d) = &st.kind {
            res.kids.insert(
                key.clone(),
                d.children.iter().map(|g| match g.first() {
                    Some(crate::ir::Kid::Ref(r)) if g.len() == 1 => Some(r.clone()),
                    _ => None,
                }).collect(),
            );
        }
        // a corner round's arc is counted, and built, after every other arc (#962): its ends
        // are its sides' — an arc's among them, which mints its own as it is built
        if round.is_some() {
            late.push(key.clone());
            continue;
        }
        let n = count.entry(kind).or_insert(0);
        res.of.insert(key.clone(), EntRef::new(kind, *n as usize));
        *n += 1;
        // a plane's origin is a point minted with the points, in statement order — and a
        // frame's declared bare where its axes are read (#383)
        let charted = |d: &crate::ir::Decl| !d.bare || res.charts.contains(&d.name.key().text);
        if kind == EntKind::Frame && matches!(&st.kind, StmtKind::Decl(d) if charted(d)) {
            let n = count.entry(EntKind::Point).or_insert(0);
            res.origins.insert(key.clone(), *n as usize);
            *n += 1;
        }
    }
    for key in late {
        let n = count.entry(EntKind::Arc).or_insert(0);
        res.of.insert(key, EntRef::new(EntKind::Arc, *n as usize));
        *n += 1;
    }
    // each axis and line read turned round (#1897), after every one declared: a line's ends its
    // own, the other way about
    for (key, o) in opposites {
        let n = count.entry(o.kind).or_insert(0);
        res.of.insert(key.clone(), EntRef::new(o.kind, *n as usize));
        *n += 1;
        if o.kind == EntKind::Line {
            res.kids.insert(key.clone(), opposites::ends(o).map(Some).to_vec());
        }
    }
    // and what states a row of a round left unmade
    for other in body.iter().filter(|_| !unmade.is_empty()) {
        let StmtKind::Relation(rel) = &other.kind else { continue };
        let reads = rel.form.written().is_some_and(|w| {
            w.ops.iter().any(|o| unmade.contains(o.root.text.as_str()))
        });
        if reads {
            skip.insert(other.id);
        }
    }
    skip
}

/// **Phase 2: geometry, per kind in `primitives()` order.**  The same walk `io::from_json` makes,
/// through the same constructors, so the two produce the same parameter vector. The seeds that
/// read geometry are returned, to be settled once every declaration has a seed of its own.
fn geometry(cx: &mut Elab<'_>, flat: &Flat<'_>) -> Vec<Deferred> {
    let Elab { doc: p, sk, res, map, diags, .. } = cx;
    let mut deferred: Vec<Deferred> = Vec::new();
    // `primitives()` order, and **curves last**: a curve is written over other entities, so
    // every kind it may name has to exist before it does.  The same reason `graft` grafts
    // them last.
    for kind in [
        EntKind::Point,
        EntKind::Line,
        EntKind::Circle,
        EntKind::Arc,
        EntKind::Spline,
        // a plane is built over its axes
        EntKind::Axis,
        EntKind::Frame,
        EntKind::Curve,
    ] {
        // a corner round's arc after every other arc (#962), as `names` counted it: an arc it
        // rounds mints the end the round names
        let decls = flat.body.iter().filter(|st| match &st.kind {
            StmtKind::Decl(d) => kind != EntKind::Arc || d.round.is_none(),
            _ => true,
        });
        let rounds = flat.body.iter().filter(|st| {
            kind == EntKind::Arc && matches!(&st.kind, StmtKind::Decl(d) if d.round.is_some())
        });
        for st in decls.chain(rounds) {
            let StmtKind::Decl(d) = &st.kind else { continue };
            // a plane's origin, minted with the points in statement order (`Resolver::origins`)
            if kind == EntKind::Point && d.kind == EntKind::Frame && !flat.skip.contains(&st.id)
                && (!d.bare || res.charts.contains(&d.name.key().text))
            {
                let key = &d.name.key().text;
                let o = sk.point(0.0, 0.0, true, &format!("{key}.origin"));
                debug_assert_eq!(res.origins.get(key), Some(&o));
                // bound and recorded with its plane, after it (`build_plane`), so the plane is
                // the first thing its statement made
                continue;
            }
            if d.kind != kind || flat.skip.contains(&st.id) {
                continue;
            }
            let mut anon: Vec<(String, EntRef)> = Vec::new();
            let insts = &flat.expansion.instances;
            match build(sk, res, d, st, diags, &mut anon, &mut deferred, p, insts) {
                // a curve traced in space is built as a traced body (#326): its name takes it,
                // and every later curve sits one index below where phase 1 put it
                Some(e) if e.kind != d.kind => {
                    if let Some(gone) = res.of.insert(d.name.key().text.clone(), e) {
                        for x in res.of.values_mut() {
                            if x.kind == gone.kind && x.idx > gone.idx {
                                x.idx -= 1;
                            }
                        }
                    }
                    map.bind(&d.name.key().text, e, d.name.named());
                    map.record(st, Made::Ent(e));
                }
                Some(e) => {
                    map.bind(&d.name.key().text, e, d.name.named());
                    map.record(st, Made::Ent(e));
                    // an anonymous child's name *is* its dotted path, so it is bound like any
                    // other: that is what lets a dimension name it, a selection survive a
                    // re-elaboration, and a drag of it find the slot it came from.  Whether it
                    // is a name anyone may *say* is the declaration's answer, not its own —
                    // `l.p1` under a named line, nothing under an anonymous one
                    for (name, k) in anon {
                        map.bind(&name, k, d.name.named());
                        map.record(st, Made::Ent(k));
                    }
                }
                None => {
                    // a declaration that could not be built leaves its name unbound, so every
                    // reference to it is reported where the reference is (`Resolver::forget`)
                    res.forget(&d.name.key().text);
                }
            }
        }
        // and what is read turned round of its kind (#1897)
        opposites::made(sk, res, map, kind, &flat.expansion.opposites);
    }
    entities::stated_radii(sk, res, &flat.stating, &mut deferred);
    deferred
}

/// **Memberships**, once every kind is built and before anything reads one: the points drawn in
/// further planes with their twins, the region solids' probes, `in` (`point a in top` names a
/// plane built after the point, and `project` infers its planes from these), `q coincident P` of
/// a point in space as its membership of `P` said another way — the statements so drawn, and
/// those of points kept in space (`planes::incidences`), returned — and the sets drawn as
/// elements judged (`lowering`), a pass ending where one is none.
fn memberships(
    cx: &mut Elab<'_>,
    flat: &Flat<'_>,
    deferred: &[Deferred],
) -> Result<(BTreeSet<usize>, BTreeSet<usize>), Again> {
    let expansion = flat.expansion;
    // the points drawn in further planes, each with its twins (§6.7): read by the memberships
    // below, so a reader drawn in one of those planes takes the point's twin there
    for (point, twin) in &expansion.twins {
        if let (Some(p), Some(t)) = (cx.res.of.get(point), cx.res.of.get(twin)) {
            cx.sk.twins.entry(p.i()).or_default().push(t.i());
            cx.map.twin_of.insert(*t, *p);
        }
    }
    // the points region solids' sets are applied to, whose bounds are the solids' terms (§6.21)
    cx.probes = Probes {
        terms: expansion.probes.iter().filter_map(|key| cx.res.of.get(key))
            .map(|p| (p.i(), Vec::new()))
            .collect(),
        refused: expansion.refused.iter().filter_map(|key| Some(cx.res.of.get(key)?.i()))
            .collect(),
        surfaces: expansion.surfaces.iter()
            .filter_map(|((key, set), told)| Some(((cx.res.of.get(key)?.i(), set.clone()), told.clone())))
            .collect(),
        ..Default::default()
    };
    cx.ranging = super::ranging::bound(&cx.res, &expansion.ranging);
    for (key, said) in &expansion.pieces {
        if let Some(&line) = cx.res.of.get(key) {
            cx.map.set_of.insert(line, said.clone());
        }
    }
    // the points `some` binds ([0.212]), each with its quantifier and the set's point it reads
    let mut groups: BTreeMap<&str, usize> = BTreeMap::new();
    for (key, (group, owner)) in &expansion.binders {
        let (Some(p), Some(o)) = (cx.res.of.get(key), cx.res.of.get(owner)) else { continue };
        let n = groups.len();
        let g = *groups.entry(group.as_str()).or_insert(n);
        if g == n {
            let quantifier = super::regions::Bound { owner: o.i(), stated: Vec::new(), at: None };
            cx.probes.bound.push(quantifier);
        }
        cx.probes.binders.insert(p.i(), g);
    }
    // memberships, once every kind is built and before anything reads one: `point a in top`
    // names a plane built after the point, and `project` infers its planes from these — and then
    // every point no `in` reached stands in space (`places`), and a plane written over a drawn
    // line has its hidden axis held along it
    planes::memberships(&mut cx.sk, &cx.res, &cx.map, &flat.body, &flat.skip, &mut cx.diags);
    // and `q coincident P` of a point in space is its membership of `P`, said another way — as
    // is a point on a curve drawn in `P`, where one kept in space is refused (`kept_off`)
    let (drawn, kept_off) = planes::incidences(
        &mut cx.sk, &cx.res, &mut cx.map, &flat.body, &flat.stating, deferred, &expansion.rings,
        &expansion.reflected, &mut cx.diags,
    );
    // and the normal of the plane a point is drawn in, where `o.plane.normal` reads it
    planes::drawn_normals(&mut cx.sk, &cx.res);
    // and a set drawn as an element is one only where what it reads says so (`lowering`)
    let (sk, res) = (&cx.sk, &cx.res);
    let ent = |r: &crate::syntax::Ref| {
        res.lookup(r).and_then(|e| resolve::follow(sk, e, &r.path).ok())
    };
    let more = crate::lowering::refused(sk, &expansion.lowered, ent, |k| res.of.get(k).copied());
    if !more.is_empty() {
        return Err(Again::Refused(more));
    }
    Ok((drawn, kept_off))
}

/// **Places and holds**: every point no `in` reached stands in space; a point a bound carried
/// across in a pass before stands where it was carried; then the numbers `fix` holds, the planes
/// over held axes, the axes along drawn lines and the rings' copies. The parameters the carried
/// points hold, returned: a seed never writes them.
fn holds(
    cx: &mut Elab<'_>,
    flat: &Flat<'_>,
    deferred: &[Deferred],
    crossed: &BTreeMap<String, Vec<f64>>,
    corners: &BTreeMap<String, Vec<f64>>,
) -> BTreeSet<u32> {
    super::mirrors::drawn_as(&mut cx.sk, &cx.res, &flat.expansion.reflected);
    entities::places(&mut cx.sk, deferred, &mut cx.diags);
    // a round's corner nothing seeded starts where a pass before found the statements put it
    // (`rounds::placed`), as a hint there would have it: a seed, and never held
    super::stand(&mut cx.sk, &cx.map, corners);
    // a point a bound carried across in a pass before stands where it was carried, whatever its
    // own seed says — before anything is placed through it or seeded from it (§9.6, `elaborate`)
    let held: BTreeSet<u32> =
        super::stand(&mut cx.sk, &cx.map, crossed).into_iter().map(|(q, _)| q).collect();
    // the numbers `fix` holds, once every point has its place and before anything reads one: a
    // held number is its own seed, so nothing that holds one needs a `hint` saying it again — an
    // axis along a line, a motion, a place reading a held point all read where it is held, and
    // a seed never writes a held number (`settle_deferred`).  Every gauge gathered before any is
    // applied, so neither statement order nor a second hold decides what is held (#113)
    for st in &flat.stating {
        let StmtKind::Relation(r) = &st.kind else { continue };
        // a joint's value is read off the statement and holds no number (#391 S3)
        if let Some(r) = gauges::is_fix(r).then(|| motions::holding(r)).flatten() {
            constrain(cx, r.as_ref(), st);
        }
    }
    cx.gauges.hold_all(&mut cx.sk, &mut cx.diags);
    // an axis read turned round is held where the one it is of is, and stands as that does (#1897)
    let waiting = opposites::of(&mut cx.sk, &cx.res, &flat.expansion.opposites);
    // an instance's own frame starts where the frame around its call stands (#548), once that
    // one's holds are in
    views::instance_frames(&mut cx.sk, &cx.res);
    // a plane whose axes are held stands where they meet (#84), and one held elsewhere takes
    // its free axes with it
    cx.diags.extend(views::origins_on_axes(&mut cx.sk, &cx.map));
    views::stand_axes(&mut cx.sk);
    cx.sk.settle_opposites();
    // the images of what is mirrored by name, before a curve over them is asked where it is drawn
    let turned = super::mirrors::reflected(&mut cx.sk, &cx.res, &flat.expansion.reflected,
                                           &mut cx.diags);
    entities::splines_in_space(&mut cx.sk, &mut cx.res, &mut cx.map);
    entities::ropes_in_space(&mut cx.sk, &mut cx.res, &mut cx.map);
    let back = entities::walked_back(&cx.sk, &cx.res, &mut cx.diags);
    entities::arcs_in_space(&mut cx.sk, &cx.map, deferred, [&back, &turned], &mut cx.diags);
    super::curves::over_turned_arcs(&mut cx.sk, &cx.res, &flat.body, cx.doc,
                                    &flat.expansion.instances, &mut cx.diags);
    entities::circles_in_space(&mut cx.sk, &cx.res, &cx.map, deferred, &mut cx.diags);
    entities::drawn_in_planes(&cx.sk, &cx.map, &mut cx.diags);
    entities::axes_along(&mut cx.sk, deferred);
    // each normal read turned along its plane as the holds and the lines have stood it
    cx.sk.seed_normals();
    cx.sk.settle_opposites();
    // a ring's copies, turns of its representative: after the holds, which a copy may not have
    rings::rings(&mut cx.sk, &cx.res, &cx.map, &flat.expansion.rings, &cx.probes, &mut cx.diags);
    // a mirrored instance's images, over its preimage and the rings' copies in it (#578)
    super::mirrors::mirrors(&mut cx.sk, &mut cx.res, &mut cx.map, &flat.expansion.instances,
                            &flat.expansion.standing, &mut cx.diags);
    // and what is read turned round of those, which nothing above names
    opposites::of_images(&mut cx.sk, &cx.res, waiting, &mut cx.diags);
    held
}

/// **Motions**, once every line and point they are written over is built — and before the
/// profiles a planar motion generates, which are curves of the drawing a contact may name
/// (§6.15.1).  A motion is evaluated after the solve wherever it is read in space; building it
/// here only resolves what it is written over. The statements of the planar envelopes built,
/// returned.
fn motions(cx: &mut Elab<'_>, flat: &Flat<'_>) -> BTreeSet<StmtId> {
    let Elab { sk, res, map, diags, late, .. } = cx;
    motions::values(sk, res, &flat.body, &flat.skip, diags);
    motions::motions(sk, res, map, &flat.body, &flat.skip, &flat.expansion.on_paths, diags);
    generated::planar_envelopes(sk, res, map, &flat.body, &flat.skip, diags, late)
}

/// The frame each region solid's motions are seen from, where its blocks say one (#398 E): read
/// once the joints and the values are, before any relation puts a term on its probe.
fn seen_by_blocks(cx: &mut Elab<'_>, flat: &Flat<'_>) {
    let probed = |st: &&Statement| {
        let crate::ir::Operation::Decl(d) = &st.kind else { return None };
        let Some(crate::syntax::Sweep::Region { probe }) = &d.sweep else { return None };
        let seen = match super::motions::seen(&cx.sk, &cx.res, d) {
            Ok(s) => Ok(s.by.filter(|_| s.block)?.clone()),
            Err(why) => Err(why),
        };
        Some((cx.res.lookup(probe)?.i(), seen))
    };
    cx.probes.seen = flat.body.iter().filter_map(probed).collect();
}

/// **Seeds named by geometry**, once every entity has a seed to be read: a seed that reads a seed
/// read from a third is settled after both, wherever each is written (§6.4). Where their findings
/// stand among the diagnostics, returned: each later reading's stand there (`place_planes`).
fn seeds(cx: &mut Elab<'_>, deferred: &[Deferred], held: &BTreeSet<u32>) -> Range<usize> {
    let first = cx.diags.len();
    let mut said = Vec::new();
    settle_deferred(&mut cx.sk, &cx.res, deferred, held, &mut said);
    super::no_run::behind(cx, deferred, &mut said);
    cx.diags.append(&mut said);
    first..cx.diags.len()
}

/// The plane each face of a solid used as a set is drawn in, and its sides' axes (§6.21); then a
/// prism's side generating under a motion that keeps its view, which stands for a surface the
/// solve can hold a point to: built with the drawing, once the memberships say the view. The
/// statements of those envelopes, returned.
fn prism_sides(cx: &mut Elab<'_>, flat: &Flat<'_>) -> BTreeSet<StmtId> {
    let Elab { sk, res, map, diags, .. } = cx;
    planes::face_planes(sk, res, &flat.expansion.face_planes, &flat.expansion.face_axes, diags);
    planes::curve_places(sk, res, &flat.expansion.curve_places);
    planes::round_sides(sk, res, &flat.expansion.round_sides, &flat.expansion.face_planes);
    generated::extruded_envelopes(sk, res, map, &flat.body, &flat.skip, diags)
}

/// Every other envelope — in space — with what the solve reads of its source, so a contact may
/// name it (#283). The statements of the envelopes generated in the drawing (and those skipped),
/// and of those held in space, returned.
fn held_envelopes(
    cx: &mut Elab<'_>, flat: &Flat<'_>, planar: &BTreeSet<StmtId>, extruded: &BTreeSet<StmtId>,
) -> (BTreeSet<StmtId>, BTreeSet<StmtId>) {
    let Elab { doc, sk, res, map, diags, .. } = cx;
    // the bodies traced in space, which a meshing may turn and a relation may hold to (#326)
    super::traced::traced_bodies(sk, res, &flat.body, doc, &flat.expansion.instances, diags);
    let generated: BTreeSet<StmtId> =
        flat.skip.iter().chain(planar).chain(extruded).copied().collect();
    let held = envelopes::held_envelopes(sk, res, map, &flat.body, &generated);
    envelopes::held_meshings(sk, res, map, &flat.body, &flat.skip, diags);
    (generated, held)
}

/// **Phase 3: constraints, in statement order** — but the holds, stated already (`holds`), and
/// the incidences drawn as memberships or kept in space (`memberships`).
fn constraints(
    cx: &mut Elab<'_>, flat: &Flat<'_>, drawn: &BTreeSet<usize>, kept_off: &BTreeSet<usize>,
) -> (Vec<usize>, Vec<usize>) {
    let mut arrays = BTreeSet::new();
    let mut later = Vec::new();
    let mut on_followed = Vec::new();
    for (i, st) in flat.stating.iter().enumerate() {
        // the least of a declared number (§9.13, #74)
        if let StmtKind::Least(of) = &st.kind {
            least::state(&mut cx.sk, of, st, &mut cx.map, &mut cx.diags);
            continue;
        }
        // an energy's terms are constraints of their own, stationary together (#121)
        if let StmtKind::Minimize(m) = &st.kind {
            variational::state(&mut cx.sk, &cx.res, m, st, &mut cx.map, &mut cx.diags);
            continue;
        }
        // a bound on measurements is a term of the region solid whose point it reads (#183 F3)
        // — and an equation of integrals is stated once the beams are read (§6.25, `measures`)
        if let StmtKind::Measured(m) = &st.kind {
            if !m.integrates() {
                regions::measured_term(&cx.sk, &cx.res, m, st, &mut cx.probes, &mut cx.diags);
            }
            continue;
        }
        let StmtKind::Relation(r) = &st.kind else { continue };
        if gauges::is_fix(r) || drawn.contains(&i) || kept_off.contains(&i)
            || cx.res.guides.contains(&st.id) {
            continue;
        }
        // a relation reading a region's terms is stated once the solids hold them (#345)
        if r.form.written().is_some_and(|w| crate::constraints::reads_regions(&w.word.text)) {
            later.push(i);
            continue;
        }
        // a relation held to a point followed along a parameter is stated once the drawing it is
        // followed with is lowered (#398 A, `held_to_followed`), and so is one held to a profile
        // whose tool waits for the rows (#70)
        if !followed_operands(cx, r).is_empty() || super::moved_points::waits(cx, r, st) {
            on_followed.push(i);
            continue;
        }
        state(cx, r, st, &mut arrays);
    }
    (later, on_followed)
}

/// The points followed along a parameter (`trace(m over t)`) a relation names among its operands, and
/// the profiles still to be generated.
fn followed_operands(cx: &Elab<'_>, r: &crate::ir::Relation) -> Vec<EntRef> {
    let written = r.form.written().into_iter().flat_map(|w| w.ops.iter());
    let canonical = r.form.canonical_args().iter().filter_map(|a| match a {
        Some(crate::syntax::Arg::Ref(rf)) => Some(rf),
        _ => None,
    });
    written.chain(canonical).filter_map(|rf| cx.res.entity(&cx.sk, rf))
        .filter(|e| e.kind == EntKind::Curve
            && (cx.sk.curve_followed(e.i()) || cx.sk.curve_ungenerated(e.i())))
        .collect()
}

/// **The relations held to a point followed along a parameter** (#398 A), once every other row of
/// the drawing is stated and the unknowns their numbers read are bound: each followed point they
/// name lowered to the locus the solve holds to (`followed::lower`), a point a moving frame
/// carries first traced as one (`moved_points`), and then each relation stated — or refused
/// (E061), naming why its point could not be lowered.  Every point is lowered before any relation
/// is stated, so none is lowered over the ties of another's.  The profiles that waited for the
/// same rows are generated first (#70, `generated::late`), or refused (E080), and nothing is held
/// to one refused.
fn held_to_followed(cx: &mut Elab<'_>, flat: &Flat<'_>, on_followed: &[usize]) {
    use super::moved_points::{self, Carry, Plan};
    let mut lowered: BTreeMap<usize, Result<Option<usize>, String>> = BTreeMap::new();
    let mut traced: BTreeMap<Carry, usize> = BTreeMap::new();
    let mut from: Vec<(Carry, usize)> = Vec::new();
    let mut known = super::motions::Moved::new();
    let mut ready: Vec<(usize, Option<Plan>)> = Vec::new();
    let late = std::mem::take(&mut cx.late);
    for l in &late {
        let st = flat.body[l.at];
        let StmtKind::Decl(d) = &st.kind else { continue };
        let mut cuts = Ok(());
        if l.tool.kind == EntKind::Curve && cx.sk.curve_followed(l.tool.i()) {
            // (one no plane holds is lowered to a curve in space, which no plane's profile reads)
            let flat = cx.sk.curves[l.tool.i()].args.first()
                .is_some_and(|p| p.kind != EntKind::Point || cx.sk.plane_of(p.i()).is_some());
            cuts = match flat {
                false => Err("no plane holds it, and a profile is cut in one".to_string()),
                true => lowered.entry(l.tool.i())
                    .or_insert_with(|| crate::followed::lower(&mut cx.sk, l.tool.i(), false))
                    .clone().map(|_| ()),
            }.map_err(|m| format!("the point traced cannot cut: {m}"));
        }
        if let Err(m) = cuts.and_then(|()| generated::late(&mut cx.sk, d, l)) {
            cx.diags.push(Diag::on(Code::E080, st, m));
        }
    }
    'held: for &i in on_followed {
        let st = flat.stating[i];
        let StmtKind::Relation(r) = &st.kind else { continue };
        let mut refused = None;
        let held = followed_operands(cx, r);
        // a profile refused above has said why
        if held.iter().any(|e| cx.sk.curve_ungenerated(e.i())) {
            continue;
        }
        for e in held {
            let why = lowered.entry(e.i())
                .or_insert_with(|| crate::followed::lower(&mut cx.sk, e.i(), false));
            match why {
                Err(m) => {
                    refused.get_or_insert((e, m.clone()));
                }
                // in space it is held to, and drawn, as the curve traced in space it is lowered to
                Ok(Some(t)) => {
                    let traced = EntRef::new(EntKind::Traced, *t);
                    let name = cx.map.name_of(e).cloned().unwrap_or_else(|| entity_name(e));
                    cx.sk.traced[*t].name = name;
                    for x in cx.res.of.values_mut().filter(|x| **x == e) {
                        *x = traced;
                    }
                    cx.map.moved(e, traced);
                }
                Ok(None) => {}
            }
        }
        if let Some((e, m)) = refused {
            let name = cx.map.name_of(e).cloned().unwrap_or_else(|| entity_name(e));
            let over = &cx.sk.curve_defs[cx.sk.curves[e.i()].def as usize].param;
            let side = cx.res.of.iter().filter(|(_, x)| **x == e)
                .find_map(|(k, _)| crate::flatten::swept_edge(k));
            let message = match side {
                Some(edge) => format!("no plane touches what `{edge}` sweeps yet: {m}"),
                None => format!("{name} is traced as `{over}` runs, and the solve cannot hold to \
                                 it: {m}"),
            };
            cx.diags.push(Diag::on(Code::E061, st, message));
            continue;
        }
        let plan = match moved_points::plan(cx, r, st, &mut known) {
            Ok(plan) => plan,
            Err(why) => {
                cx.diags.push(Diag::on(Code::E080, st, why));
                continue;
            }
        };
        for c in plan.iter().flat_map(Plan::carries).filter(|c| !traced.contains_key(c))
            .cloned().collect::<Vec<_>>() {
            let curve = moved_points::trace(cx, &c);
            match crate::followed::lower(&mut cx.sk, curve, true) {
                Ok(t) => {
                    traced.insert(c.clone(), t.expect("held in space"));
                    from.push((c, i));
                }
                Err(m) => {
                    cx.diags.push(Diag::on(Code::E061, st, moved_points::refusal(cx, &c, &m)));
                    continue 'held;
                }
            }
        }
        ready.push((i, plan));
    }
    for (c, i) in &from {
        moved_points::tie(cx, c, traced[c], flat.stating[*i]);
    }
    let mut arrays = BTreeSet::new();
    for (i, plan) in ready {
        let st = flat.stating[i];
        let StmtKind::Relation(r) = &st.kind else { continue };
        let Some(plan) = plan else {
            state(cx, r, st, &mut arrays);
            continue;
        };
        for r in moved_points::stated(cx, r, &plan, &traced, st) {
            state(cx, &r, st, &mut arrays);
        }
    }
}

/// A relation constrained, and what it made recorded against its statement.
fn state(
    cx: &mut Elab<'_>, r: &crate::ir::Relation, st: &Statement,
    arrays: &mut BTreeSet<(crate::syntax::StmtId, Vec<crate::ir::PathStep>, String)>,
) {
    let said = cx.diags.len();
    if let Some(id) = constrain(cx, r, st) {
        cx.map.record(st, Made::Con(id));
        if let Some(place) = r.place {
            cx.sk.placements.insert(id, place);
        }
        repeated(&mut cx.sk, id, st, arrays);
    } else if cx.diags[said..].iter().any(|d| d.severity() == super::Severity::Error) {
        // the set it was asked of is refused with it, said once
        let points: Vec<usize> = r.form.written().into_iter().flat_map(|w| &w.ops)
            .filter_map(|o| cx.res.entity(&cx.sk, o)).filter(|e| e.kind == EntKind::Point)
            .map(|e| e.i()).collect();
        cx.probes.refused.extend(points);
    }
}

/// **The relations that read a region's terms** (#345: a flank regular within a blank), stated
/// once the solids are built and hold them, and the unknowns their numbers read are bound.
fn regions_read(cx: &mut Elab<'_>, flat: &Flat<'_>, later: &[usize]) {
    let mut arrays = BTreeSet::new();
    for &i in later {
        let st = flat.stating[i];
        let StmtKind::Relation(r) = &st.kind else { continue };
        let before = cx.sk.constraints.len();
        state(cx, r, st, &mut arrays);
        // its number, written as an expression, is worked out now the drawing's unknowns are
        // bound — as `expr::evaluate` worked out every number stated before it
        for ci in before..cx.sk.constraints.len() {
            let c = &cx.sk.constraints[ci];
            let Some(at) = c.kind.dimension_slot() else { continue };
            let crate::constraints::Arg::Expr(e) = &c.args[at] else { continue };
            let (id, text, written) = (c.id, e.text.clone(), c.written.clone());
            let name = c.kind.spec()[at].0;
            let said = expr::set_dimension(&mut cx.sk, id, name, &text);
            if let Some(c) = cx.sk.constraint_mut(id) {
                c.written = written;
            }
            // a number reading an unknown is the row's last column (#904): two flanks held to
            // one unknown are held to each other
            if let Err(m) | Ok(Some(m)) = said {
                cx.diags.push(Diag::on(Code::E040, st, format!("`{text}`: {m}")));
            }
        }
    }
}

/// **The corners a walk of steps places**, seeded where the steps say once their relations are
/// stated and read (`walk_seeds`, #330): after every written seed, so a seed reading a corner
/// reads its provisional start, as one reading a seed written below does.
fn walked(cx: &mut Elab<'_>, body: &[&Statement], deferred: &[Deferred],
          held: &BTreeSet<u32>) {
    let rounds: BTreeSet<usize> = body.iter().filter(|st| super::rounds::is_round(st))
        .filter_map(|st| match &st.kind {
            StmtKind::Decl(d) => cx.res.of.get(&d.name.key().text).map(|e| e.i()),
            _ => None,
        })
        .collect();
    entities::walk_seeds(&mut cx.sk, &cx.map, &cx.res, deferred, held, &rounds);
}

/// Once the relations are stated: what each `path` formal was given runs along something, and
/// each tangent at a point reads a contact's place there (#251); each point drawn in further
/// planes tied to its twins, once the holds say which planes are fixed and the relations what
/// else holds it on each (§6.7); the rings' contacts; and each tangency at a point gauging its
/// directions where the point stands (§6.21).
fn twins(cx: &mut Elab<'_>, flat: &Flat<'_>) {
    relations::kinds(&cx.sk, &cx.map, &flat.expansion.kinds, &mut cx.diags);
    relations::tangents_at(&cx.sk, &cx.map, &mut cx.diags);
    planes::tie_twins(&mut cx.sk, &cx.map, &mut cx.diags);
    cx.sk.hold_twins();
    rings::contacts(&cx.sk, &cx.map, &mut cx.diags);
    cx.sk.choose_charts();
}

/// **Where the planes stand**, from the statements that say so, before the drawing in them is
/// read through them: a place drawn in another plane is read in space, through that plane's
/// pose, so the seeds are settled again, in statement order, once the planes are placed.  Only
/// then — a document whose places are all in their own planes settles once.  A plane placed over
/// seeds read through another plane is read through in turn, so the two alternate until the
/// seeds stand still — a few rounds, one per plane a chain of them crosses.
fn place_planes(
    cx: &mut Elab<'_>, deferred: &[Deferred], held: &BTreeSet<u32>, mut settled: Range<usize>,
) {
    entities::stated_directions(&mut cx.sk);
    cx.placing.pass();
    let place = |cx: &mut Elab<'_>| {
        let unseeded = entities::unseeded(&cx.sk, deferred);
        views::place(&mut cx.sk, cx.placing, &unseeded)
    };
    let mut placed = place(cx);
    // each point a motion carries to a stated roll where the motion carries it, from the planes
    // placed, and the planes drawn over such points placed again — a carried frame's over its
    // carried frame's in turn (#366)
    for _ in 0..4 {
        // a joint held to a frame's axis turns about it as that frame now stands
        cx.sk.seed_joints();
        if !cx.sk.seed_carried() {
            break;
        }
        views::relift(&mut cx.sk);
        placed = place(cx);
    }
    if crosses_views(&cx.sk, &cx.res, deferred) {
        for _ in 0..4 {
            let before: Vec<f64> = cx.sk.params.iter().map(|p| p.value).collect();
            // each reading's findings stand where the first's did
            let mut again = Vec::new();
            settle_deferred(&mut cx.sk, &cx.res, deferred, held, &mut again);
            super::no_run::behind(cx, deferred, &mut again);
            let found = settled.start..settled.start + again.len();
            cx.diags.splice(settled, again);
            settled = found;
            // and the planes placed again over the points the seeds moved, where they moved any
            let moved = cx.sk.params.iter().zip(&before)
                .any(|(p, &b)| (p.value - b).abs() > 1e-12 * (1.0 + b.abs()));
            if !moved {
                break;
            }
            placed = place(cx);
        }
    }
    // a point drawn in planes that never meet is on none of them at once (§6.7): judged of the
    // planes placed, and of the rest where the solve leaves them (`views::degenerate`)
    // and tied as the planes stand, two of them as one among them (`Sketch::one_plane`)
    cx.sk.hold_twins();
    planes::parallel_twins(&cx.sk, &cx.map, &placed, &mut cx.diags);
    // a ring's copies where their representatives' seeds put them, whatever a seed said of a copy
    cx.sk.settle_turns();
    cx.sk.seed_normals();
    cx.sk.seed_joints();
}

/// **Phase 3b: faces, then solids** (§6.8, §6.9).  **After every other kind and after the
/// constraints**, because a face is written over edges the drawing already has and a solid over
/// faces and other solids; and *evaluated* rather than solved, because nothing about either is an
/// unknown.  This is the stratification as a phase: everything above it is the drawing,
/// everything below reads what the drawing came to.  (Motions were built with the primitives:
/// solids retain their indices.)  Then the analytic surfaces and what is written over them; a
/// pass ends where a block runs over faces not yet named — or, until the faces have `settled`,
/// over faces named before that the solids now give otherwise: a block over the faces a round
/// makes runs over them once that round is made, a pass after it (#183 F4, [0.149]).
fn solids_and_surfaces(
    cx: &mut Elab<'_>,
    flat: &Flat<'_>,
    named: &Named,
    settled: bool,
    pose: Option<&super::Stood>,
    generated: &BTreeSet<StmtId>,
    held: &BTreeSet<StmtId>,
) -> Result<(), Again> {
    // what each `some`'s relation put the set's point in, a term of it ([0.212])
    super::regions::settle_bound(&cx.sk, &mut cx.probes, &mut cx.diags);
    let Elab { doc, sk, res, map, diags, probes, .. } = cx;
    let (body, skip) = (&flat.body, &flat.skip);
    solids(doc, sk, res, map, body, skip, probes, &flat.expansion.instances, diags);
    // and what a definition written as a path past one names (#1876)
    named_past(sk, res, &flat.expansion.named_past, diags);
    // each stamped with its binding (#566) before a body's faces are read: a round meets what a
    // mirrored instance made where its image is (#578)
    super::bound::stamp(sk, res, &flat.expansion.instances, &flat.expansion.rings);
    super::solids::carry_legs(sk);
    // faces of two solids a set asked whether they meet (#961), said where the bodies are known
    super::solids::across(sk, res, &flat.expansion.across, diags);
    // the faces of the solids a block runs over, named for the next pass (#183 F4)
    // (named again too where its rounds have come to stand in other layers, #879: which faces
    // meet is read in the layer a round stands in)
    // (nothing read before the drawing is solved: the bodies built to name their faces stand where
    // the drawing stands them, so what is built of them is built once, `at_solve::stands`)
    let Some(pose) = pose else {
        let unnamed = flat.expansion.face_repeats.iter()
            .any(|abs| res.of.get(abs).is_some_and(|e| e.kind == EntKind::Solid));
        map.unfaced = unnamed || !flat.expansion.directions_wanted.is_empty();
        if !map.unfaced {
            made_with(&flat.expansion.face_sets, diags);
            past_no_face(sk, res, &flat.expansion.set_paths, diags);
        }
        surfaces::surfaces(sk, res, map, body, skip, diags);
        envelopes::envelopes(sk, res, map, body, generated, held, diags);
        return Ok(());
    };
    // each read held still (#994): a body's stratum and each solid's key worked out once
    let read: &crate::model::Sketch = sk;
    let holding = read.caches.held.open();
    // (one a sweep cuts is named without being built, and read once a condition asks of it, #1974)
    let left = |abs: &String| named.faces.get(abs)
        .is_some_and(|l| matches!(l.read, Err(crate::solid::faces::Unread::Swept)));
    let asked = |abs: &String| flat.expansion.faces_asked.contains(abs)
        || named.faces.contains_key(abs) && !left(abs);
    let to_build = |abs: &String| left(abs) && asked(abs);
    let mut unnamed: Vec<(String, Vec<_>, crate::solid::faces::Layers)> = flat.expansion
        .face_repeats.iter()
        .filter(|abs| to_build(abs) || !(settled && named.faces.contains_key(*abs)))
        .filter_map(|abs| {
            res.of.get(abs).filter(|e| e.kind == EntKind::Solid && e.i() < read.solids.len())
                .map(|e| (abs.clone(), crate::solid::faces::face_paths(read, e.i()),
                          crate::solid::faces::Layers::of(read, e.i())))
        })
        .filter(|(abs, now, layers)| to_build(abs) || !named.faces.get(abs)
            .is_some_and(|l| &l.paths == now && l.layers.same_uses(layers)))
        .collect();
    drop(holding);
    // (from the bottom up: a body standing on one first named here is as that one's rounds, made of
    // the faces it is given now, leave it — read by the pass that makes them, once, and not built
    // here without them; one standing on a body named again has its rounds beneath it already)
    let first: BTreeSet<usize> = unnamed.iter().filter(|(abs, ..)| !named.faces.contains_key(abs))
        .filter_map(|(abs, ..)| res.of.get(abs)).map(|e| e.i()).collect();
    unnamed.retain(|(abs, ..)| !res.of.get(abs).is_some_and(|e| stands_on(read, e.i(), &first)));
    // and each direction a set held a face against and was not given (#763), or was before
    // the faces were cleared to be named at another pose: read with them
    let wanted: BTreeSet<&String> = flat.expansion.directions_wanted.iter().chain(&named.asked)
        .filter(|name| !named.directions.contains_key(*name)).collect();
    // which of them meet, how each lies and where each direction runs, read where the drawing is
    // seeded (#625, #763) — or where a pass before solved, once a pair read apart at the seeds met
    // there or a block over faces read along a direction came out the other way (#761): checked
    // again where it is solved (`program::at_solve`)
    let stood = !unnamed.is_empty() || !wanted.is_empty();
    let was = if stood { super::stand(sk, map, pose) } else { Vec::new() };
    let stood: &crate::model::Sketch = sk;
    let holding = stood.caches.held.open();
    let unnamed: BTreeMap<String, Listed> = unnamed.into_iter()
        .map(|(abs, paths, layers)| {
            let read = crate::solid::faces::Layered::named(stood, &layers, &paths, asked(&abs));
            (abs, Listed { paths, layers, read })
        })
        .collect();
    drop(holding);
    let drawn: Directions = wanted.into_iter().filter_map(|name| {
        Some((name.clone(), super::at_solve::drawn(sk, |n| res.of.get(n).copied(), name)?))
    }).collect();
    for (q, v) in was {
        sk.params[q as usize].value = v;
    }
    if !unnamed.is_empty() || !drawn.is_empty() {
        return Err(Again::Faces(Named { faces: unnamed, directions: drawn, ..Named::default() }));
    }
    made_with(&flat.expansion.face_sets, diags);
    past_no_face(sk, res, &flat.expansion.set_paths, diags);
    surfaces::surfaces(sk, res, map, body, skip, diags);
    envelopes::envelopes(sk, res, map, body, generated, held, diags);
    Ok(())
}

/// **A set of the faces of a solid made with it** (#993): what stands of the sets no pass could make
/// (`Expansion::face_sets`) once no more faces are to be named, each said once — the solid is made
/// only once the set is, and its faces are there only once it is made.  Nothing where something else
/// was refused, which is why the solid is not there.
fn made_with(waiting: &[crate::flatten::Waiting], diags: &mut Vec<Diag>) {
    if diags.iter().any(|d| d.severity() == super::Severity::Error) {
        return;
    }
    for w in waiting {
        if !diags.iter().any(|d| d.span == w.at && d.code == Code::E003) {
            diags.push(Diag::new(Code::E003, w.at, None, format!(
                "`{}` is of the faces of `{1}`, and `{1}` is made with it: a set of faces is of a \
                 solid made without it", w.called, super::public_path(&w.solid))));
        }
    }
}

/// **A set over a path that names no face** (W116, #993): `{ p | p in part.edges }` holds no point,
/// and said nothing until something was made of it.
fn past_no_face(sk: &crate::model::Sketch, res: &Resolver, read: &[crate::flatten::FacePast],
                diags: &mut Vec<Diag>) {
    let mut paths: BTreeMap<usize, Vec<crate::solid::faces::FacePath>> = BTreeMap::new();
    for p in read {
        let Some(e) = res.of.get(&p.of)
            .filter(|e| e.kind == EntKind::Solid && e.i() < sk.solids.len()) else { continue };
        let listed = paths.entry(e.i())
            .or_insert_with(|| crate::solid::faces::face_paths(sk, e.i()));
        // (E101 where a nested copy's index is left out, [0.322])
        let why = crate::flatten::names_no_face(&super::public_path(&p.of), &p.path, listed);
        if let Some((code, why)) = why.filter(|_| !diags.iter().any(|d| d.span == p.at)) {
            diags.push(Diag::new(code, p.at, None, why));
        }
    }
}

/// **A definition naming a face, or a body reached through another** (#1876): `side :=
/// part.block.r`, which the flattener refused as no number, is refused as `O := std.origin` is —
/// what it names, that `:=` gives it no second name, and what to write.  Each is read off the
/// solid's definitions (`face_paths`), nothing built; a path naming neither is left as it was
/// said.
fn named_past(sk: &crate::model::Sketch, res: &Resolver, named: &[crate::flatten::NamedPast],
              diags: &mut [Diag]) {
    for n in named {
        let Some(e) = res.of.get(&n.past.of)
            .filter(|e| e.kind == EntKind::Solid && e.i() < sk.solids.len()) else { continue };
        let (name, w) = (&n.name, &n.written);
        let chosen = |faces: &str| format!(
            "write `{w}` where it is read, hand it to a component as an argument, or name it \
             as a set of faces, `{name} := {{ a | a in {w}{faces} }}`");
        let past = super::solids::Past::of(sk, e.i(), &n.past.path);
        let write = match past {
            super::solids::Past::Nothing => continue,
            super::solids::Past::Set => chosen(""),
            super::solids::Past::Body(_) => format!("write `{w}` where its faces are read, or hand it \
                to a component as an argument, and use the body's own name in a `cut`, a `union` or \
                a `common`"),
            super::solids::Past::Face | super::solids::Past::Faces => chosen(".faces"),
        };
        let what = past.a();
        for d in diags.iter_mut().filter(|d| d.span == n.past.at && d.code == Code::E103) {
            d.message = format!("`{w}` is {what}, and `{name} := …` gives it no second name: \
                {write}");
        }
    }
}

/// Whether solid `i` reaches one of `these` among its operands, however far down: another body,
/// not a layer of its own (a body of its name).
fn stands_on(sk: &crate::model::Sketch, i: usize, these: &BTreeSet<usize>) -> bool {
    let (mut pending, mut seen) = (vec![i], BTreeSet::new());
    while let Some(j) = pending.pop() {
        if j != i && these.contains(&j) && sk.solids[j].name != sk.solids[i].name {
            return true;
        }
        if seen.insert(j) {
            pending.extend(sk.solids[j].operands().into_iter().map(|o| o as usize));
        }
    }
    false
}

/// **Phase 4: every expression against the whole document, once** (per-statement evaluation
/// would be quadratic in the expression count).  The claims about solids read the free variables
/// `evaluate` allocates, so they come after it — the one pass of the elaboration that is *below*
/// the expressions.
fn expressions(cx: &mut Elab<'_>, flat: &Flat<'_>, on_followed: &[usize]) {
    let mut post_expr = expr::evaluate(&mut cx.sk);
    // what is held to a followed point is lowered over the unknowns just bound, and its own
    // numbers worked out with the rest's again
    if !on_followed.is_empty() || !cx.late.is_empty() {
        held_to_followed(cx, flat, on_followed);
        post_expr = expr::evaluate(&mut cx.sk);
    }
    let Elab { sk, res, map, diags, swept, .. } = cx;
    // each motion through a frame the drawing moves, now the rows say which it moves (#398 F)
    super::motions::settle(sk, res, map, &flat.body, diags);
    // every free curve's energy, once every row it may be held by is stated — a length an
    // unknown sets included (#121, #144)
    variational::settle(sk, map, diags);
    *swept = solid_claims(sk, res, map, &flat.stating, &flat.skip, diags);
    for item in post_expr {
        let span = map.site_of_constraint(item.id).map(|s| s.span).unwrap_or_default();
        let stmt = map.site_of_constraint(item.id).map(|s| s.stmt);
        if let Some(err) = &item.error {
            // what the fault *is* decides what is said (#43.11): a number that is not what its
            // slot takes is the E103 every `param` already gets — §3.3 names `distance(45deg)`
            // as an error — and a claim binding a free name is the E040 §9.7 promises;
            // only an expression that would not compute is a warning, since the last number
            // stands and the drawing goes on
            let (code, tail) = match err.fault {
                expr::Fault::Dimension => (Code::E103, ""),
                expr::Fault::ClaimFree => (Code::E040, ""),
                expr::Fault::Uncomputable => (Code::W110, " — the last number stands"),
                expr::Fault::Measure => (Code::E107, ""),
                expr::Fault::Place => (Code::E040, ""),
            };
            diags.push(Diag::new(code, span, stmt, format!("`{}`: {err}{tail}", item.text)));
        }
    }

    // a curve written over a number its drawn instance left unknown reads that unknown as a
    // column, and only the expression graph allocates one — when a dimension of the drawing
    // reads it.  One nothing reads would leave the curve a column short: it is said, and held where
    // it was seeded, for the page solves and draws a drawing that says something wrong
    let mut unread: BTreeSet<String> = BTreeSet::new();
    for (i, cv) in sk.curves.iter().enumerate() {
        for n in cv.unknowns.iter().filter(|n| sk.free_number(n).is_none()) {
            unread.insert(n.clone());
            let site = map.site_of(EntRef::new(EntKind::Curve, i));
            diags.push(Diag::new(
                Code::E103,
                site.map(|s| s.span).unwrap_or_default(),
                site.map(|s| s.stmt),
                format!(
                    "`{n}` is left unknown, and nothing on the sheet reads it: give the \
                     instance a number for it, or state what it is"
                ),
            ));
        }
    }
    unread.retain(|n| !sk.free_vars.contains_key(n));
    for n in unread {
        let seed = sk.declared.get(&n).and_then(|d| d.seed).unwrap_or(0.0);
        let p = expr::bind_free(sk, &n, seed);
        sk.params[p as usize].fixed = true;
    }
}

/// **Phase 5: a root choice under a key no triple of points spells**, kept verbatim, and every
/// root choice applied; the roles each statement gave what it made; the diagnostics' last words
/// — and the pass's drawing.
fn finish(mut cx: Elab<'_>, flat: &Flat<'_>) -> Elaborated {
    for st in &flat.stating {
        if let StmtKind::Branch(b) = &st.kind {
            cx.gauges.branch(b, st);
        }
    }
    cx.gauges.choose_all(&mut cx.sk, &mut cx.diags);
    super::ranging::settle(&mut cx);
    super::set_uses::settle(&mut cx);
    super::set_uses::start_contacts(&mut cx);

    // Roles follow creation provenance, including unnamed children. Referenced geometry
    // belongs to its own declaration, even when a construction component borrows it.
    let roles: BTreeMap<_, _> = flat.body.iter().filter_map(|st| {
        let roles = match &st.kind {
            StmtKind::Decl(d) => d.roles,
            StmtKind::Chain(c) => c.annotations.roles,
            _ => return None,
        };
        (roles != Default::default()).then_some(((st.id, st.path.clone()), roles))
    }).collect();
    let sites: Vec<_> = cx.map.of_entity.iter()
        .filter_map(|(&e, site)| Some((e, *roles.get(&(site.stmt, site.path.0.clone()))?, site)))
        .map(|(e, r, site)| (e, r, site.path.0.clone()))
        .collect();
    for (entity, mut roles, path) in sites {
        // a witness's block, from the parser's statement id to its index per copy (#460)
        roles.witness = roles.witness.map(|k| cx.witness_block(StmtId(k), &path));
        cx.sk.roles.insert(entity, roles);
    }
    super::mirrors::roles(&mut cx.sk, &cx.res, &flat.expansion.reflected);
    cx.map.unseen = flat.body.iter().filter_map(|st| {
        let crate::ir::Operation::Decl(d) = &st.kind else { return None };
        super::motions::unseen(&cx.sk, &cx.res, &cx.map, st, d)
    }).collect();
    // a claim's witnesses (#460), held while the drawing solves: no row of it reads one
    super::witnessed::hold(&mut cx.sk, &cx.map, &mut cx.diags);
    // a dimension a part's own file draws (`Constraint::elsewhere`): its statement, or an
    // instance it is reached through, written in a module with a drawing of its own
    let p = cx.doc;
    let previewed = |span: crate::syntax::Span| {
        matches!(p.source_at(span.lo as usize), (Some(k), _) if p.modules[k].previewed)
    };
    // where each statement is, gathered once: a search of the program per constraint is
    // quadratic in an assembly's instances (#405) — and nothing to ask where no module is previewed
    if p.modules.iter().any(|m| m.previewed) {
        let spans = super::source_map::spans(p);
        for (&id, site) in &cx.map.of_constraint {
            let through = site.path.0.iter().filter_map(|s| match s {
                crate::ir::PathStep::Instance(st) => spans.get(st).copied(),
                crate::ir::PathStep::Copy { .. } => None,
            });
            if previewed(site.span) || through.into_iter().any(previewed) {
                if let Some(c) = cx.sk.constraint_mut(id) {
                    c.elsewhere = true;
                }
            }
        }
    }
    // a measurement read before the solve is one refusal wherever it stood — a param, a seed, a
    // constraint's number, an extent — and every one of those paths says it in the same words
    // (`expr::measure_refusal`), so the code is given once, here, the way the flattener sorts
    // its plain errors by message
    for d in &mut cx.diags {
        if d.message.contains(expr::MEASURE_MARK) {
            d.code = Code::E107;
        }
    }
    // a declaration reading a formal whose argument was said to name nothing is not said again
    // where the body reads it (#253): the argument is where the fault is
    let quiet = &flat.expansion.quiet;
    cx.diags.retain(|d| !(d.code == Code::E101 && d.stmt.is_some() && quiet.contains(&d.span)));
    // a frame's members (#510 S0), then the load scenarios, read over the drawing once every
    // solid is built (#510 P4)
    cx.sk.beams = super::beams::beams(&cx.sk, &cx.res, &flat.body, &mut cx.diags);
    cx.res.beams = cx.sk.beams.iter().enumerate().map(|(i, b)| (b.name.clone(), i)).collect();
    // what a beam or a solid is made of, stated of the drawing (#510): read once the beams are
    let before = cx.diags.len();
    let measures = super::measures::measures(&mut cx.sk, &cx.res, &mut cx.map, &flat.stating,
                                             &mut cx.diags);
    let mut scenarios = super::scenarios::scenarios(&cx.sk, &cx.res, &flat.body, &mut cx.diags);
    // a driving deflection of a frame is a row (#510 S1), and the unknowns its sections read
    // are then bound: one a section reads that nothing binds is said
    super::scenarios::drive(&mut cx.sk, &mut cx.map, &flat.body, &mut scenarios, &mut cx.diags);
    // — unless a row that would bind one was refused, which is what is wrong (#1723)
    if !cx.diags[before..].iter().any(|d| d.code == Code::E040) {
        super::beams::sized(&cx.sk, &flat.body, &mut cx.diags);
    }
    // each solid a closed instance made, stamped with its binding (#566), any made since included
    super::bound::stamp(&mut cx.sk, &cx.res, &flat.expansion.instances, &flat.expansion.rings);
    // a claim over measurements names geometry that has the measure it asks (#940)
    let mut measured_claims = flat.expansion.measured_claims.clone();
    for (k, over) in std::mem::take(&mut cx.swept) {
        measured_claims[k as usize].over = Some(over);
    }
    let claimed = super::claimed::checked(&cx.sk, &cx.map, &measured_claims);
    cx.diags.extend(claimed);
    super::solids::said_once(&cx.res, &mut cx.diags);
    crate::modules::localize(p, &mut cx.diags);
    Elaborated {
        sketch: cx.sk, map: cx.map, diags: cx.diags, scenarios, measures,
        values: flat.expansion.values.clone(),
        value_claims: flat.expansion.value_claims.clone(),
        measured_claims,
        face_claims: flat.expansion.face_claims.clone(),
        program: p.clone(), taken: false, held: Vec::new(),
    }
}
