//! Elaborate Solvent into a sketch, preserving partial geometry alongside diagnostics.
//!
//! Build in registry order through model constructors, matching JSON parameter order.
//! Evaluate expressions once after all declarations and constraints are built.

mod alone;
mod curves;
mod cutters;
mod developed;
mod diagnostics;
mod drift;
mod elaborate;
mod entities;
mod gauges;
mod lift;
mod ordered;
mod planes;
mod views;
mod reading;
pub(crate) use reading::{as_drawn, origin_of_another};
pub(crate) use mirrors::datum_basis;
mod ranging;
mod regions;
mod relations;
mod resolve;
mod solids;
mod surfaces;
mod joint_values;
mod motions;
mod opposites;
mod moved_points;
mod envelopes;
mod generated;
mod rings;
mod rounds;
mod scenarios;
mod measures;
mod claimed;
mod at_solve;
mod judging;
mod least;
pub use judging::{stated_json, ClaimsJudge};
pub use at_solve::{faces_read, judge_faces, FacesJudged};
mod laid;
mod counted;
mod mated;
mod standing;
mod stations;
mod beams;
mod bends;
mod bound;
mod mirrors;
mod no_run;
mod set_uses;
mod source_map;
mod refused;
mod unkept;
mod variational;
mod witnessed;
mod words;
mod traced;

pub(crate) use diagnostics::through;
pub use diagnostics::{Code, Diag, Severity};
pub use refused::{refusal_cause, refusal_site, with_free, Free};
pub use cutters::cutters;
pub use views::{parts_solved, PartsSolved};
pub use alone::lint;
pub use drift::{drift, DRIFT};
pub use scenarios::{Line, Stated};
pub use measures::MeasureStated;
pub use claimed::{judge_measured, length, measure_of, MeasuredJudged};
pub(crate) use regions::{measured_from, not_measured_from};
pub(crate) use solids::never_extended;

/// The line a front end says `solid_diagnostics` under when the solve did not settle (#571).  A
/// failed solve stops anywhere, and a profile straddling its axis there blames a statement
/// nothing is wrong with: what the solids say of that pose is said after the solve's own report
/// and its diagnosis, as notes under this line, and is never the document's error or its exit.
pub const NOT_BUILT: &str = "not built: the drawing did not solve";

/// Geometry diagnostics belong after solving: a poor hint is not an invalid final profile.
///
/// One cause is said once (#572, `refused`): a solid refused because a solid it is built on is
/// refused is said by its statement, once, as not built (N080), never by every piece of a region
/// it made.  `p` is the program `map`'s spans index: what a word of a module made is said at the
/// document's statement that used it.
pub fn solid_diagnostics(sk: &crate::model::Sketch, map: &SourceMap, p: &Program) -> Vec<Diag> {
    solids_said(sk, map, p, true)
}

/// The errors of `solid_diagnostics`, for a caller that says no warning: what only a warning would
/// come of — a Boolean of a body's members, or of a union and a cut (W119, W124) — is not asked.
pub fn solid_errors(sk: &crate::model::Sketch, map: &SourceMap, p: &Program) -> Vec<Diag> {
    let mut said = solids_said(sk, map, p, false);
    said.retain(|d| d.severity() == Severity::Error);
    said
}

/// **The warnings of `solid_diagnostics` alone** (W113, W118, W119, W123, W124, W125): what is said of a
/// drawing that solved and builds, and is seldom the one meant.  A page's worker asks them
/// once the drawing has settled: a Boolean may have to be made (`unkept`).  None where `may_warn` is
/// false.
pub fn solved_warnings(sk: &crate::model::Sketch, map: &SourceMap, p: &Program) -> Vec<Diag> {
    let _holding = sk.caches.held.open();
    let mut diags = warnings(sk, map, &refused::Placing::new(p));
    crate::modules::localize(p, &mut diags);
    diags
}

/// Whether `solved_warnings` could say anything, read off the drawing without a solid made: an arc a
/// face may turn into or an outline loop at, two planes one relation reads that lie on one another, or a body with both a
/// union and a cut.
pub fn may_warn(sk: &crate::model::Sketch) -> bool {
    !crate::least::stated(sk).is_empty() || !sk.arcs.is_empty() || crate::solid::joined_and_cut(sk) || !views::lying(sk).is_empty()
}

fn warnings(sk: &crate::model::Sketch, map: &SourceMap, place: &refused::Placing) -> Vec<Diag> {
    let mut diags = views::coplanar(sk, map, place);
    diags.extend(solids::arcs_turned_in(sk, map, place));
    diags.extend(solids::arcs_looped(sk, map, place));
    // a union a body keeps none of, its cuts taking all it would add (#961)
    diags.extend(unkept::unions(sk, map, place));
    // one joined after the cuts, filling one (#993)
    diags.extend(unkept::refilled(sk, map, place));
    // a least of a number nothing moves (#74)
    diags.extend(least::unmoved(sk, map, place));
    diags
}

fn solids_said(sk: &crate::model::Sketch, map: &SourceMap, p: &Program, warned: bool) -> Vec<Diag> {
    // every solid's refusal read over one reading held still (#994): each body's stratum and each
    // solid's key worked out once, not once for each region of a body rounded all over
    let _holding = sk.caches.held.open();
    let place = refused::Placing::new(p);
    let mut diags = Vec::new();
    let refuse = |e: EntRef, message: String| {
        let (span, stmt, message) = place.said(map.site_of(e), message);
        Diag::new(Code::E080, span, stmt, message)
    };
    // a curve read of a sheet between two edges whose angles or planes let there be none (0.379),
    // before the solids it leaves unbuilt
    for i in 0..sk.splines.len() {
        if let Some(message) = sk.beside_refused(i) {
            diags.push(refuse(EntRef::spline(i), message));
        }
    }
    diags.extend(refused::solids(sk, map, &place));
    // a prism's side is read in the drawing, where its envelope stands for it (`extruded_envelopes`)
    let prism = |i: usize| matches!(sk.solids[sk.surfaces[i].solid as usize].def, crate::model::SolidDef::Prism { .. });
    for i in (0..sk.surfaces.len()).filter(|&i| !prism(i)) {
        if let Err(message) = <crate::solid::RevolvedSurface as crate::solid::ReadRevolved>::named(sk,i) {
            diags.push(refuse(EntRef::new(crate::model::EntKind::Surface, i), message));
        }
    }
    for i in 0..sk.motions.len() {
        let read = match &sk.motions[i].def {
            // a drive over a number that is no angle is read over the roll by nothing (#398 B): a
            // reading that would is refused where it is made (`motions::reading_of`), and what is
            // drawn in the frame reads the joint at its value, followed as the number runs
            crate::model::MotionDef::Driven { over, .. } if sk.parameters.get(over)
                .is_some_and(|p| p.dim != crate::units::Dim::ANGLE) => continue,
            // a frame along a path is read over its path's parameter, which need not reach 0
            crate::model::MotionDef::Guided { .. } => crate::motion::Family::read(sk,i).map(|_| ()),
            // a frame the drawing moves is read over its parameter, which need not reach 0, and so
            // is what is read through one
            _ if motions::followed_in(sk, i).is_some() =>
                crate::motion::Family::read(sk,i).map(|_| ()),
            _ => crate::motion::evaluate(sk,i,0.).map(|_| ()),
        };
        if let Err(message) = read {
            diags.push(refuse(EntRef::new(crate::model::EntKind::Motion, i), message));
        }
    }
    // made in the block of a frame the drawing moves, and seen from the world (#398 E)
    for (&e, (f, over)) in &map.unseen {
        if crate::motion::moves(sk, *f, over) {
            let name = |e: EntRef| map.name_of(e).cloned()
                .unwrap_or_else(|| crate::model::entity_name(e));
            let (e_name, f) = (name(e), name(EntRef::frame(*f)));
            diags.push(refuse(e, format!("`{e_name}` is made in the block of `{f}`, which the \
                drawing moves as `{over}` runs, and what is made there is not read as `{f}` sees \
                it yet: name it, `seen_from: {f}`")));
        }
    }
    // a profile cut under a frame the drawing moves, read in its plane (#398 F)
    for i in 0..sk.curves.len() {
        let crate::model::CurveBody::Envelope(g) = &sk.curve_defs[sk.curves[i].def as usize].body
        else { continue };
        if let Err(message) = sk.generated_flat(i,&g.flat) {
            diags.push(refuse(EntRef::new(crate::model::EntKind::Curve, i), message));
        }
    }
    // a development whose panel cannot be built (#645): said once, at its laid `a`
    for i in 0..sk.curves.len() {
        let crate::model::CurveBody::Developed(dev) = &sk.curve_defs[sk.curves[i].def as usize].body
        else { continue };
        if dev.which != 0 { continue; }
        let refusal = match dev.consts(sk) {
            Err(m) => Some(m),
            Ok(k) => crate::developable::developed(&k)
                .and_then(|d| d.as_ref().as_ref().err().map(|r| r.to_string())),
        };
        if let Some(why) = refusal {
            diags.push(refuse(EntRef::new(crate::model::EntKind::Curve, i),
                              format!("the panel is not laid flat: {why}")));
        }
    }
    diags.extend(traced::homeless(sk, map, &place));
    diags.extend(views::degenerate(sk, map));
    if warned { diags.extend(warnings(sk, map, &place)); }
    for i in 0..sk.envelopes.len() {
        // a set's envelope has no side to read after the solve: its contacts are its rows (#283)
        if sk.envelopes[i].surface.is_none() { continue; }
        if let Err(message) = crate::envelope::GeneratedEnvelope::named(sk,i) {
            diags.push(refuse(EntRef::new(crate::model::EntKind::Envelope, i), message));
        }
    }
    // faces read apart where the drawing was decided that meet where it is solved (#625), and a
    // block over faces read along a direction that comes out the other way there (#763)
    let again = at_solve::read_again(sk, map);
    // and a round or a chamfer whose faces meet in no edge there (#962): never at a statement
    // those have said
    diags.extend(at_solve::unmade(sk, map, &place, &again));
    // and a surface run on past its own end where a round of it is taken off (#993)
    diags.extend(at_solve::run_on(sk, map, &place));
    // and a point asked of a solid's faces that is on none of them (#993)
    diags.extend(at_solve::off_every_face(sk, map, &again));
    diags.extend(again);
    // a module's own place, where no statement of the document made it
    crate::modules::localize(p, &mut diags);
    diags
}
pub use lift::{dumps, to_program};
pub use source_map::{public_path, Elaborated, InstPath, Instanced, Made, Site, SourceMap,
                     WordUse};

use crate::expr;
use crate::model::{EntRef, Sketch};
use crate::syntax::{Name, Program, Span, Stmt, StmtId, StmtKind};
use elaborate::{elaborate_in, Elab};
pub(crate) use entities::{child_names, member_takes, on_rail};
use entities::Deferred;
pub(crate) use lift::{
    holds_except, lift_decl, lift_gauge, lift_relation, point_len, written_children,
};
pub(crate) use planes::{drawn_plane, plane_of_entity, plane_of_entity_by};
pub(crate) use relations::{along_a_plane, an_instance, no_direction, settle, written_zero, wrong_kind,
                           NO_INSIDE};
pub(crate) use words::defines;
pub(crate) use resolve::{no_field, NORMAL};
use std::collections::{BTreeMap, BTreeSet};

/// Warn when a declaration shadows a built-in name; expressions still read the
/// built-in. Check nested bodies and formals as well as root declarations.
fn shadowing(p: &Program, diags: &mut Vec<Diag>) {
    fn say(name: &Name, what: &str, stmt: Option<StmtId>, diags: &mut Vec<Diag>) {
        let Some(kind) = expr::builtin(&name.text) else { return };
        diags.push(Diag::new(
            Code::W112,
            name.span,
            stmt,
            format!(
                "`{}` is {kind}, and {what} of that name does not shadow it — an expression \
                 reads the built-in wherever a number is worked out (§3.3), so this name is \
                 read two ways.  Rename it.",
                name.text
            ),
        ));
    }
    fn body(stmts: &[Stmt], diags: &mut Vec<Diag>) {
        for st in stmts {
            match &st.kind {
                StmtKind::Param(d) => say(&d.name, "a `param`", Some(st.id), diags),
                StmtKind::Group(d) => say(&d.name, "a `group`", Some(st.id), diags),
                StmtKind::Set(d) => say(&d.name, "a set", Some(st.id), diags),
                StmtKind::Faces(d) => say(&d.name, "a set of faces", Some(st.id), diags),
                StmtKind::Block(b) => {
                    if let Some(i) = &b.binder {
                        say(i, "a block's index", Some(st.id), diags);
                    }
                    for (var, _) in b.over.iter().flat_map(|o| o.walks()) {
                        say(var, "a block's edge", Some(st.id), diags);
                    }
                    if let Some(items) = &b.items {
                        say(&items.var, "a block's item", Some(st.id), diags);
                    }
                    body(&b.body, diags);
                }
                _ => {}
            }
        }
    }
    // the root stands among the components, and a module's components with it; what a module's
    // own body adds is its exported top-level values (§6.3)
    let mut said: Vec<Diag> = Vec::new();
    for c in &p.components {
        for f in &c.formals {
            say(&f.name, "a formal", None, &mut said);
        }
        body(&c.body, &mut said);
    }
    for m in &p.modules {
        body(&m.root.body, &mut said);
    }
    // in the order a reader meets them: the components come out of the program in link order,
    // and a document is read down the page
    said.sort_by_key(|d| d.span.lo);
    diags.append(&mut said);
}

/// **A set of points asked how its point lies** (#993), `{ a | a in flats; a perpendicular std.z }`:
/// what is asked of a face, whose set is of `flats.faces`.  A set's body is read where the set is
/// used, so one nothing used said nothing; no use of it could be right, and it is said once here,
/// the statement left out of the set (`SetLit::lies`).
fn lying_points(doc: &Program, diags: &mut Vec<Diag>) {
    let named = doc.stmts().filter_map(|st| match &st.kind {
        StmtKind::Set(d) => Some(&d.lit),
        _ => None,
    });
    for lit in doc.components.iter().filter_map(|c| c.set.as_ref()).chain(named) {
        for (st, w) in lit.body.iter().filter_map(|st| Some((st, lit.lies(st)?))) {
            let p = &lit.bound.text;
            let of = lit.body.iter().find_map(|st| match &st.kind {
                StmtKind::Relation(r) => r.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Set
                    && w.ops.len() == 2 && crate::syntax::ref_text(&w.ops[0]) == *p),
                _ => None,
            }).map_or("X".to_string(), |w| crate::syntax::ref_text(&w.ops[1]));
            diags.push(Diag::within(Code::E040, w.word.span, st.id, format!(
                "`{p}` is a point of the set, and `{}` asks how a face lies: a set of faces is of \
                 `.faces`, `{{ {p} | {p} in {of}.faces; … }}`", w.word.text)));
        }
    }
}

/// **A component defined twice in the document is E071**, as one defined twice in a module is
/// (`modules::link`): the first stands, so every call still reads one definition, and the second
/// is said where it is written.  Asked of the text, like `shadowing`.
fn defined_twice(p: &Program, diags: &mut Vec<Diag>) {
    let mut first: BTreeMap<&str, Span> = BTreeMap::new();
    for c in p.components.iter().filter(|c| c.module.is_none()) {
        let Some(n) = &c.name else { continue };
        match first.get(n.text.as_str()) {
            Some(&was) => diags.push(defined_again(p, n, was)),
            None => {
                first.insert(&n.text, n.span);
            }
        }
    }
}

/// E071 at `n`, defined in its file already at `was`.
pub(crate) fn defined_again(p: &Program, n: &crate::syntax::Name, was: Span) -> Diag {
    let line = p.line_col(was.lo as usize).0;
    let message = format!("`{}` is defined twice; the first is at line {line}", n.text);
    Diag::new(Code::E071, n.span, None, message)
}

pub fn elaborate(p: &Program) -> Elaborated {
    elaborate_with(p, None)
}

/// Elaborate a fresh drawing, optionally sharing the constructions whose inputs are known
/// across edits. Every pass still starts with its own names, spans, bindings and diagnostics.
pub fn elaborate_with(p: &Program, incremental: Option<std::rc::Rc<crate::solid::Incremental>>)
    -> Elaborated {
    // an argument that is an axis or a line turned round is read as one, by its formal (#1897)
    if let Some(q) = crate::flatten::opposites::given(p) {
        let mut e = elaborate_homed(&q, incremental);
        e.program = p.clone();
        return e;
    }
    elaborate_homed(p, incremental)
}

/// `elaborate_with`, of a program each of whose arguments is read as its formal takes it.
fn elaborate_homed(p: &Program, incremental: Option<std::rc::Rc<crate::solid::Incremental>>)
    -> Elaborated {
    // a part's numbers are its own file's (#61, [0.383])
    if let Some(q) = crate::own_units::said(p) {
        return crate::own_units::of(p, elaborate_written(&q, incremental));
    }
    elaborate_written(p, incremental)
}

/// `elaborate_with`, of a program each of whose numbers says whose it is.
fn elaborate_written(p: &Program, incremental: Option<std::rc::Rc<crate::solid::Incremental>>)
    -> Elaborated {
    // a call of a function of numbers is the expression it stands for (#825)
    let mut e = match crate::numbers::written_out(p) {
        Some(out) => {
            let e = elaborate_calls(&out.program, incremental);
            out.of(p, e)
        }
        None => elaborate_calls(p, incremental),
    };
    unnamed_dropped(&mut e.diags);
    e
}

/// **A missing entity only the elaborator named is no error of its own** (#1723): a face refused
/// in its own words is looked for by the solid made of it, whose name for it, `#a801`, is
/// nowhere in the document.  Dropped where another error says what is wrong; alone, it is kept.
fn unnamed_dropped(diags: &mut Vec<Diag>) {
    let unnamed = |d: &Diag| {
        d.code == Code::E101
            && d.message.split_once("no such entity: `").is_some_and(|(_, n)| crate::syntax::hidden(n))
    };
    if diags.iter().any(|d| d.severity() == Severity::Error && !unnamed(d)) {
        diags.retain(|d| !unnamed(d));
    }
}

/// `elaborate_with`, of a program no function of numbers is called in.
fn elaborate_calls(p: &Program, incremental: Option<std::rc::Rc<crate::solid::Incremental>>)
    -> Elaborated {
    // a set the flattener drew as an element that is none here is walked again as a set, until
    // every element drawn is one (`lowering`): whether one is can rest on what another set's use
    // draws, so it is judged after the expansion, and a pass ends at the judgment, before any
    // constraint is stated.  Each pass refuses at least one more set, and a refusal is final
    let mut refused = BTreeSet::new();
    // **a bound chooses the seed's side** (§9.6): where the seeds break one, the point it
    // measures is carried across its edge (an orientation the document states, a point of its
    // triangle across the line through the other two, #157) and the document elaborated again
    // from there, its numbers written over its seed — as if the source had seeded it on the
    // bound's side, so what is seeded from it, the views folded through it and every seed read
    // through those views stand where they would have.  Once: a seed is where a solve begins,
    // and the solve steers what is left (`System::steer`)
    let mut crossed = BTreeMap::new();
    // **a round's corner stands where the statements put it** (#904 B14): where nothing seeded a
    // corner and its turn was read the other way round than the drawing's own rows turn it, the
    // document is elaborated again with the corner started there (`rounds::placed`) — once
    let mut corners = None::<Stood>;
    // **a block over a solid's faces** (#183 F4) runs over them once the solid is built: its
    // faces named, and the document elaborated again — with the directions a `when` holds a
    // face against (#763)
    let mut named = crate::flatten::Named::default();
    // named again while a pass's solids give them otherwise — a round over another's faces, once
    // that one is made (#183 F4, [0.149]) — but no more than a few times: rounds that name each
    // other, refused, would give more every pass
    let mut renamed = 0;
    // **faces that meet are read where the drawing solves** (#761): where a pair `meets` read
    // apart at the seeds meets once the drawing is solved, or a block over faces read along a
    // direction comes out the other way there (#763), every solid's faces and the directions are
    // named again, read where that solve put each entity (`at_solve::at_solve`) — once
    // — and from the start where the drawing solves without them: a body built to name its faces is
    // then the drawing's own (`at_solve::stands`)
    let (mut pose, mut again) = (None::<Stood>, false);
    // each pass places the planes of a fresh drawing of the same document: from the same input,
    // once (`views::PlaceMemo`)
    let placing = views::PlaceMemo::default();
    // and starts from the solids the pass before built (`Caches::carried`, #994): a body built to
    // name its faces is the same body in the next pass, which only runs blocks over them
    let mut caches = crate::model::Caches::default();
    caches.incremental = incremental;
    // and read to the last bit, as a drawing read back from an object file would build them (#1980)
    caches.to_the_bit = true;
    let carried = std::cell::RefCell::new(caches);
    // **a block's count may measure the drawing** (#1056): read where a pass solved, and the
    // document elaborated again from the start with that many copies (`counted`)
    let (mut unread, mut reread) = (0, 0);
    // **an instance nothing places stands where it stands alone** (#1983): read where a pass
    // solved, every statement there, and the document elaborated again from the start with no
    // frame made for it (`standing`).  Each reading finds at least one more, and one found is final
    let mut standing = BTreeSet::new();
    loop {
        match elaborate_in(p, &refused, &standing, &crossed,
                           corners.as_ref().unwrap_or(&BTreeMap::new()), &named,
                           renamed >= FACE_PASSES, pose.as_ref(), &placing, &carried) {
            Ok(mut e) => {
                e.sketch.read_at = pose.as_ref().filter(|p| !p.is_empty())
                    .map(|p| stood_at(&e.sketch, &e.map, p));
                if corners.is_none() && e.ok() {
                    let put = rounds::placed(&e);
                    if !corners.insert(put).is_empty() {
                        continue;
                    }
                }
                // a part mated by what it made starts solved alone and placed whole (#904 A5),
                // before its seeds are read against its bounds or the drawing solved for its faces
                if e.ok() {
                    mated::seat(&mut e);
                }
                if crossed.is_empty() {
                    crossed = crossed_seeds(&e);
                    if !crossed.is_empty() {
                        continue;
                    }
                }
                if counted::unread(&e, &mut named.counts, unread) {
                    unread += 1;
                    (pose, again, renamed, corners) = (None, false, 0, None);
                    refused.clear();
                    crossed.clear();
                    named.clear();
                    continue;
                }
                if e.map.unfaced {
                    pose = Some(at_solve::stands(&e));
                    continue;
                }
                // (a body that mirrors in the world's planes is refused only for standing in a frame)
                let read = e.diags.iter()
                    .all(|d| d.severity() != Severity::Error || d.code == Code::E112);
                let unplaced = if read { standing::read(&e) } else { Default::default() };
                if !unplaced.stand.is_empty() {
                    standing.extend(unplaced.stand);
                    (pose, again, renamed, corners) = (None, false, 0, None);
                    refused.clear();
                    crossed.clear();
                    named.clear();
                    continue;
                }
                if !again {
                    let stood = at_solve::at_solve(&mut e);
                    if !stood.is_empty() {
                        (pose, again) = (Some(stood), true);
                        // named again from nothing there, so with every pass the first naming had
                        // (#879): a count carried over left the faces half named, a round over
                        // another's faces naming none
                        named.clear();
                        renamed = 0;
                        continue;
                    }
                }
                match counted::read_again(&e, &mut named.counts, reread) {
                    counted::Again::Stands => {}
                    counted::Again::Read => {
                        reread += 1;
                        (pose, again, renamed, corners) = (None, false, 0, None);
                        refused.clear();
                        crossed.clear();
                        named.clear();
                        continue;
                    }
                    counted::Again::Refused(mut faults) => {
                        crate::modules::localize(p, &mut faults);
                        e.diags.extend(faults);
                    }
                }
                // and a curve laid on a face it is held to already states nothing more (#1394)
                if e.ok() {
                    let mut faults = laid::settle(&mut e);
                    crate::modules::localize(p, &mut faults);
                    e.diags.extend(faults);
                }
                // parts mated round a ring with none held: nothing says which stands still (#1937)
                if e.ok() {
                    let at = refused::Placing::new(p);
                    let mut said = views::unheld(&e.sketch, &e.map, &at);
                    // and one turned either of two ways as near, by nothing said (#1976)
                    said.extend(views::unsaid(&placing, &e.sketch, &e.map, &at));
                    // and parts nothing places, with one put on them that cannot be on all (#1983)
                    said.extend(standing::forked(&unplaced, &e.map, &at));
                    crate::modules::localize(p, &mut said);
                    e.diags.extend(said);
                }
                // a part is held to being a function of what it is given (#461), judged on a
                // document that elaborated: over one that did not, its rows are not all there
                if e.ok() {
                    let mut faults = crate::parts::check(&e);
                    crate::modules::localize(p, &mut faults);
                    e.diags.extend(faults);
                }
                e.sketch.caches = std::mem::take(&mut e.sketch.caches).settled(&e.sketch.solids);
                e.sketch.stepped_from = e.sketch.caches.stepping.started();
                return e;
            }
            Err(Again::Refused(more)) => refused.extend(more),
            Err(Again::Faces(more)) => {
                let again = more.faces.keys().filter(|k| named.faces.contains_key(*k));
                renamed += again.count().min(1);
                named.extend(more);
            }
        }
    }
}

/// How many passes may name a solid's faces again (`elaborate`): one for each round over the faces
/// of another, nested.
const FACE_PASSES: usize = 8;

/// Why a pass of `elaborate` ends before a drawing is made: sets drawn as elements that are
/// none, or solids a block runs over the faces of, named — with each direction a `when` held a
/// face against and was not given, as the pass left it (#763).
enum Again {
    Refused(BTreeSet<String>),
    Faces(crate::flatten::Named),
}

/// The points whose seeds break a bound, or an orientation the document states (#157), carried
/// across (`solve::cross_bounds`): each by the key it is bound under, with the numbers it now has.
/// An orientation is carried across a line its seeds draw — not one through a point nothing
/// seeded (`SourceMap::unseeded`, #904 A13), whose bearing is its creation order's.
fn crossed_seeds(e: &Elaborated) -> BTreeMap<String, Vec<f64>> {
    // read before anything is copied: most drawings' seeds break none
    let tol = crate::solve::bound_tol(&e.sketch);
    let reads = |c| crate::solve::bound_reading(&e.sketch, c, tol);
    if !e.sketch.constraints.iter().any(|c| reads(c).is_some_and(|r| !r.holds))
        && crate::solve::orientations_hold(&e.sketch)
    {
        return BTreeMap::new();
    }
    let mut sk = e.sketch.clone();
    let moved = crate::solve::cross_bounds(&mut sk, &e.map.unseeded);
    moved.into_iter().filter_map(|p| {
        let ent = EntRef::point(p);
        let key = e.map.keys().find(|&(_, x)| x == ent).map(|(k, _)| k.clone())?;
        Some((key, own_values(&sk, ent)))
    }).collect()
}

/// Numbers by the key each entity is bound under, in its `own_params` order: where a pass stood
/// it (`crossed_seeds`, `at_solve::at_solve`), for a later pass to stand it there again (`stand`).
type Stood = BTreeMap<String, Vec<f64>>;

/// The numbers `e` has in `sk`, in its `own_params` order.
fn own_values(sk: &Sketch, e: EntRef) -> Vec<f64> {
    sk.own_params(e).iter().map(|&q| sk.params[q as usize].value).collect()
}

/// Each entity `map` names under a key of `stood` given its numbers there, where it has as many:
/// the parameters written, each with the number it had.  An entity no key names — one only this
/// pass made — keeps its own.
fn stand(sk: &mut Sketch, map: &SourceMap, stood: &Stood) -> Vec<(u32, f64)> {
    stood_values(sk, map, stood).into_iter()
        .map(|(q, v)| (q, std::mem::replace(&mut sk.params[q as usize].value, v))).collect()
}

/// What `stand` writes: each parameter and its number, in order.
fn stood_values(sk: &Sketch, map: &SourceMap, stood: &Stood) -> Vec<(u32, f64)> {
    stood.iter().filter_map(|(key, values)| {
        let own = sk.own_params(map.ent_named(key)?);
        (own.len() == values.len()).then(|| own.into_iter().zip(values.iter().copied()))
    }).flatten().collect()
}

/// Every parameter of `sk` as `stand` puts it.
fn stood_at(sk: &Sketch, map: &SourceMap, stood: &Stood) -> Vec<f64> {
    let mut x = sk.get_x();
    for (q, v) in stood_values(sk, map, stood) {
        x[q as usize] = v;
    }
    x
}

/// An angle a declaration is bounded by (`from:`, `to:`), in degrees: written as an angle,
/// bound to a number and finite, each refused naming `what` — a surface's span, an envelope's
/// roll.  The one reader of such a bound.
fn bound_angle(sk: &Sketch, a: &crate::syntax::Arg, what: &str) -> Result<f64, String> {
    let crate::syntax::Arg::Dim { text, .. } = a else { return Err(format!("a {what} needs an angle")) };
    let value = crate::flatten::value_aff(text, &BTreeMap::new(), sk.units)?;
    value.dim.require(crate::units::Dim::ANGLE, what)?;
    let value = value.number().ok_or_else(|| format!("a {what} must be bound"))?;
    if !value.is_finite() {
        return Err(format!("a {what} must be finite"));
    }
    Ok(value)
}
