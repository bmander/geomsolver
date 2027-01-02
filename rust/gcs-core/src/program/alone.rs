//! **What the lint reads past the document's own drawing** (#1985): the components of its file
//! that nothing draws, and the files it imports.
//!
//! A definition is read where an instance of it is made, so a file of components nothing in it
//! uses elaborates whatever their bodies say.  Here each is **drawn once for the check**, in a
//! copy of the program that is then dropped, where a call may leave its inputs out (`left_out`).
//! A call chooses what the definition does not say: whether the instance stands in space or in a
//! view, and what its numbers are.  So it is called each of those ways until one draws it
//! (`WAYS`), and **a fault is what every way says**: a number refused for having no value, or a
//! circle for having no plane, is the call's and not the definition's.  One that no way draws and
//! that no fault is found in, or whose inputs a call must give, is not checked, and the lint says
//! so (N082) rather than pass it over.
//!
//! A file the document imports, but for the library's, is linted **as a document of its own**:
//! its text (`drift`), and what its preview and its components come to.  What has been drawn
//! already is not drawn again, so a part is read once, where it is first used.
//!
//! Asked for (`solventc --lint`), like `drift`.

use super::{drift, elaborate, Code, Diag, Elaborated};
use crate::modules;
use crate::solve::{solve, SolveOpts};
use crate::syntax::{self, Component, Formal, InstArg, InstVal, Instance, Membership, Name, Program,
    Ref, Span, Stmt, StmtId, StmtKind, Ty, Use};
use std::collections::{BTreeMap, BTreeSet};

/// The components drawn so far: the file each is of (`None` the document), and its name.
type Drawn = BTreeSet<(Option<String>, String)>;

/// **Everything the lint says of `p`'s text**, `e` what it elaborated to: where the document's own
/// text drifts, what the components it never draws come to, and the same of each file it imports.
/// A finding in an imported file is at the `use` that brought the file in, with its own name, line
/// and column in front.  `library` says which modules the host took from the library and not from
/// beside the document: those are not read.  A document that did not elaborate is read as text
/// alone, since what its drawing would have drawn is not known.
pub fn lint(p: &Program, e: &Elaborated, library: &dyn Fn(&str) -> bool) -> Vec<Diag> {
    let draw = e.ok();
    let mut drawn = Drawn::new();
    add_drawn(p, None, e, &mut drawn);
    let mut out = drift(p);
    if draw {
        out.extend(undrawn(p, None, &mut drawn));
    }
    for (k, m) in p.modules.iter().enumerate() {
        if m.given.is_some() || library(&m.name) {
            continue;
        }
        // as the document it is when it is opened, its modules the ones in hand.  What it does
        // not parse or link as was said when it was linked here
        let (mut q, errs) = syntax::parse(&m.text);
        let linked = modules::relink(&mut q, p);
        let mut said = drift(&q);
        if draw && errs.is_empty() && linked.is_empty() {
            said.extend(undrawn(&q, Some(&m.name), &mut drawn));
        }
        out.extend(said.into_iter().map(|d| brought(p, k, d)));
    }
    let mut seen = BTreeSet::new();
    out.retain(|d| seen.insert((d.span.lo, d.code.as_str(), d.message.clone())));
    out
}

/// A finding of module `k` read as a document, shown to a reader of `p`: as `localize` shows one,
/// but for one of a module further in, which has said where it is already.
fn brought(p: &Program, k: usize, mut d: Diag) -> Diag {
    let further = p.modules.iter().find(|m| {
        let at = d.message.strip_prefix(&m.name).and_then(|r| r.strip_prefix(':'));
        at.is_some_and(|r| r.starts_with(|c: char| c.is_ascii_digit()))
    });
    match further {
        Some(m) => {
            d.span = m.via;
            d.stmt = None;
        }
        None => {
            let base = p.modules[k].base as u32;
            d.span = syntax::Span { lo: d.span.lo + base, hi: d.span.hi + base };
            modules::localize(p, std::slice::from_mut(&mut d));
        }
    }
    d
}

/// The components `e` made an instance of, added to `drawn`; `p`'s own are `file`'s.
fn add_drawn(p: &Program, file: Option<&str>, e: &Elaborated, drawn: &mut Drawn) {
    for i in &e.map.instances {
        let Some(c) = p.components.get(i.comp) else { continue };
        let Some(n) = &c.name else { continue };
        let of = c.module.map_or(file, |k| Some(p.modules[k].name.as_str()));
        drawn.insert((of.map(str::to_string), n.text.clone()));
    }
}

/// Where a check's instance stands, and whether it is given its numbers: the ways a component is
/// called, in turn, until one draws it.  As it is written at the root of a document first.
const WAYS: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];

/// **The components of `p`'s own file not in `drawn`, drawn**: what that says, then a note of those
/// left.  `file` is the module `p` was read as, and `None` for the document, which has been drawn.
/// A component another one left calls is drawn by it, and alone only where that one is not
/// drawn.  A function of numbers makes no instance, and is judged wherever it is defined
/// (`numbers`).
fn undrawn(p: &Program, file: Option<&str>, drawn: &mut Drawn) -> Vec<Diag> {
    let key = |k: usize| {
        let name = p.components[k].name.as_ref().map_or(String::new(), |n| n.text.clone());
        (file.map(str::to_string), name)
    };
    let own: Vec<usize> = (0..p.components.len()).filter(|&k| {
        let c = &p.components[k];
        c.module.is_none() && c.name.is_some() && c.number.is_none()
    }).collect();
    let mut out: Vec<Diag> = Vec::new();
    if own.iter().all(|&k| drawn.contains(&key(k))) {
        return out;
    }
    // what the file draws of itself, where that is not the drawing in hand
    if file.is_some() && p.root().body.iter().any(|st| !stated(st)) {
        let e = elaborate(p);
        add_drawn(p, file, &e, drawn);
        out.extend(e.diags);
    }
    let calls: BTreeMap<usize, BTreeSet<usize>> = own.iter().map(|&k| (k, called(p, k))).collect();
    // its file's numbers, which a body reads, and nothing it draws
    let p = &with_views(p);
    let mut bare = p.clone();
    if let Some(root) = bare.components.last_mut() {
        root.body.retain(stated);
    }
    let (mut tried, mut faulty) = (BTreeSet::new(), BTreeSet::new());
    loop {
        let open: Vec<usize> = own.iter().copied().filter(|&k| {
            !tried.contains(&k) && !drawn.contains(&key(k))
                && p.components[k].formals.iter().all(left_out)
        }).collect();
        // components that call one another are refused for it, whichever is drawn
        let top = open.iter().find(|k| !open.iter().any(|o| o != *k && calls[o].contains(k)));
        let Some(&k) = top.or(open.first()) else { break };
        tried.insert(k);
        match alone(p, &bare, k) {
            Alone::Drawn(q, e, said) => {
                add_drawn(&q, file, &e, drawn);
                out.extend(said);
            }
            Alone::Faulty(said) => {
                faulty.insert(k);
                out.extend(said);
            }
            Alone::Unknown => {}
        }
    }
    // one fault is said once, however many of the components drawn come to it
    let mut seen = BTreeSet::new();
    out.retain(|d| seen.insert(at(p, d)));
    let left: Vec<usize> = own.into_iter()
        .filter(|&k| !drawn.contains(&key(k)) && !faulty.contains(&k)).collect();
    if !left.is_empty() {
        out.push(not_drawn(p, &left));
    }
    out
}

/// What a finding is the same as another by: its place and code, and, of one in another file, which
/// stands at the `use`, its words.
fn at(p: &Program, d: &Diag) -> (u32, &'static str, String) {
    let words = match p.uses.iter().any(|u| u.span.contains(d.span.lo)) {
        true => d.message.clone(),
        false => String::new(),
    };
    (d.span.lo, d.code.as_str(), words)
}

/// What came of calling one component every way it may be.
enum Alone {
    /// The program that drew it and what that came to, with what it says.
    Drawn(Box<Program>, Box<Elaborated>, Vec<Diag>),
    /// What every way of calling it refuses.
    Faulty(Vec<Diag>),
    /// No way draws it, and no two agree why: it asks something of its call.
    Unknown,
}

/// Component `k` of `p` called alone, `bare` being `p` with nothing drawn at its root.
fn alone(p: &Program, bare: &Program, k: usize) -> Alone {
    let c = &p.components[k];
    let within = |d: &Diag| !p.root().body.iter().any(|st| st.span.contains(d.span.lo));
    let free = c.formals.iter().any(|f| given(f, 0).is_some());
    let mut faults: Option<Vec<Diag>> = None;
    for (view, numbers) in WAYS.into_iter().filter(|w| free || !w.1) {
        let (q, e) = called_alone(bare, k, view, numbers);
        // what the file's own numbers say with nothing drawn is no fault of this
        let errors: Vec<Diag> = e.errors().filter(|d| within(d)).map(|d| read(p, &q, d)).collect();
        if errors.is_empty() {
            let mut said: Vec<Diag> = e.diags.iter().filter(|d| !numbers && within(d))
                .map(|d| read(p, &q, d)).collect();
            if !free {
                said.extend(solved(p, &q, &e, c));
            }
            return Alone::Drawn(Box::new(q), Box::new(e), said);
        }
        agreed(p, &mut faults, errors);
    }
    // and over the whole file, which a number of it may be read from
    if faults.as_ref().is_some_and(|f| !f.is_empty()) {
        let (q, e) = called_alone(p, k, false, false);
        agreed(p, &mut faults, e.errors().map(|d| read(p, &q, d)).collect());
    }
    match faults {
        Some(f) if !f.is_empty() => Alone::Faulty(f),
        _ => Alone::Unknown,
    }
}

/// The faults so far that one more way says too.
fn agreed(p: &Program, faults: &mut Option<Vec<Diag>>, said: Vec<Diag>) {
    match faults {
        None => *faults = Some(said),
        Some(f) => {
            let again: BTreeSet<_> = said.iter().map(|d| at(p, d)).collect();
            f.retain(|d| again.contains(&at(p, d)));
        }
    }
}

/// A finding of a check's drawing `q`, in the names the definition is written in, at a statement
/// of `p`.
fn read(p: &Program, q: &Program, d: &Diag) -> Diag {
    let mut d = d.clone();
    d.message = d.message.replace(&format!("#i{}.", q.next_stmt() - 1), "");
    d.stmt = d.stmt.filter(|&id| p.stmt(id).is_some());
    d
}

/// What a component with every number it needs comes to where it is solved: the solids it makes
/// that are refused, or that its own rows are not met (W209).
fn solved(p: &Program, q: &Program, e: &Elaborated, c: &Component) -> Vec<Diag> {
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    if r.settled() {
        return super::solid_errors(&sk, &e.map, &e.program).iter().map(|d| read(p, q, d)).collect();
    }
    let Some(name) = &c.name else { return Vec::new() };
    vec![Diag::new(Code::W209, name.span, None, format!(
        "`{}`, drawn alone for the check, does not solve: {}", name.text, r.message))]
}

/// Whether a statement of a file's top level states a number of the file rather than drawing.
fn stated(st: &Stmt) -> bool {
    match &st.kind {
        StmtKind::Param(d) => d.over().is_none(),
        StmtKind::Unit(_) | StmtKind::Group(_) => true,
        _ => false,
    }
}

/// Whether a call may leave `f` out (Solvent §5): a number, which is then an unknown or its
/// default, a side, and a `frame` formal, the instance's own.  A count and a quantity are given
/// and never solved for, and a point drawn in a plane formal waits for the plane.
fn left_out(f: &Formal) -> bool {
    f.default.is_some() || f.frame || match f.ty {
        Ty::Scalar | Ty::Length | Ty::Angle | Ty::Side => true,
        Ty::Int | Ty::Quantity(_) | Ty::Group | Ty::Set | Ty::Path => false,
        Ty::Ent(_) => f.within.is_some(),
    }
}

/// What a check gives the `i`th input, a number a call may leave an unknown: each its own, since
/// two ends given one value are no extent.
fn given(f: &Formal, i: usize) -> Option<String> {
    if f.default.is_some() {
        return None;
    }
    let n = i + 1;
    match f.ty {
        Ty::Scalar => Some(format!("{}", n + 1)),
        Ty::Length => Some(format!("{}mm", 10 * n)),
        Ty::Angle => Some(format!("{}deg", 20 + 10 * n)),
        _ => None,
    }
}

/// The components of its own file the body of `k` calls.
fn called(p: &Program, k: usize) -> BTreeSet<usize> {
    let c = &p.components[k];
    let mut out = BTreeSet::new();
    let text = c.span.slice(p.text());
    for u in syntax::name_uses(text).iter().filter(|u| u.called && u.parts.len() == 1) {
        if let Ok(j) = p.resolve_component(&u.parts[0].0, c.module) {
            if j != k {
                out.insert(j);
            }
        }
    }
    out
}

/// `p` reading `std` if it does not, whose front view a check's instance may be drawn in: linked
/// as it was, and as it was where that cannot be.
fn with_views(p: &Program) -> Program {
    if p.uses.iter().any(|u| u.name == "std") {
        return p.clone();
    }
    let (mut q, errs) = syntax::parse(p.text());
    q.uses.push(Use { name: "std".to_string(), span: Span::default(), names: Vec::new() });
    match errs.is_empty() && modules::relink(&mut q, p).is_empty() {
        true => q,
        false => p.clone(),
    }
}

/// `p` with an instance of component `k` at its root, standing where the component is named: in the
/// front view or in space, its numbers given or left to the drawing.  And what that comes to.
fn called_alone(p: &Program, k: usize, view: bool, numbers: bool) -> (Program, Elaborated) {
    let mut q = p.clone();
    let Some(name) = p.components[k].name.clone() else { return (q, elaborate(p)) };
    let id = q.next_stmt();
    q.set_next_stmt(id + 1);
    let span = name.span;
    let args = p.components[k].formals.iter().enumerate().filter(|_| numbers)
        .filter_map(|(i, f)| Some(InstArg {
            label: Some(f.name.clone()),
            value: InstVal::Expr(given(f, i)?),
            span,
        })).collect();
    let inst = Instance {
        annotations: Default::default(),
        name: Name { text: format!("#i{id}"), span },
        component: name,
        args,
        span,
        membership: match view {
            true => Membership::lifted(Ref::dotted("std.front", span)),
            false => Membership::default(),
        },
        class: Default::default(),
        mirror: None,
    };
    if let Some(root) = q.components.last_mut() {
        root.body.push(Stmt {
            id: StmtId(id), kind: StmtKind::Instance(inst), span, chained: syntax::Chained::No,
        });
    }
    let e = elaborate(&q);
    (q, e)
}

/// How many of the components not drawn a note names before it counts the rest.
const NAMED: usize = 8;

/// **N082**: the components `left` was not read past their text, with what each needs of its call.
fn not_drawn(p: &Program, left: &[usize]) -> Diag {
    let why = |k: usize| {
        let c = &p.components[k];
        let named = |which: &dyn Fn(&Formal) -> bool| -> Vec<String> {
            c.formals.iter().filter(|f| which(f)).map(|f| format!("`{}`", f.name.text)).collect()
        };
        let must = named(&|f| !left_out(f));
        // one that was called, and refused: for want of a number, where it takes one
        let must = if must.is_empty() { named(&|f| given(f, 0).is_some()) } else { must };
        let name = c.name.as_ref().map_or("", |n| n.text.as_str());
        match must.is_empty() {
            true => format!("`{name}` (refused alone, in space and in a view for different \
                             reasons)"),
            false => format!("`{name}` (needs {})", must.join(", ")),
        }
    };
    let mut names: Vec<String> = left.iter().take(NAMED).map(|&k| why(k)).collect();
    if left.len() > NAMED {
        names.push(format!("{} more", left.len() - NAMED));
    }
    let (n, were, them) = match left.len() {
        1 => ("1 component".to_string(), "was", "it"),
        n => (format!("{n} components"), "were", "them"),
    };
    let at = p.components[left[0]].name.as_ref().map_or_else(Span::default, |n| n.span);
    Diag::new(Code::N082, at, None, format!(
        "{n} of this file {were} not drawn, so not checked past the text: {}.  Nothing drawn here \
         uses {them}, and the check cannot give what a call does: an instance in the file's \
         `preview {{ … }}` is checked",
        names.join(", ")))
}
