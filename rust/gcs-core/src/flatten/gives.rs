//! **What a component gives** (§8.3 [0.414], #2015): `component Shaft(…) gives (nose: face, seat:
//! Seat) { … }`.  From outside, an instance of it has the names it gives, each as far as its type
//! goes, and its own frame (`shaft.std`); any other is E101, as a member an interface does not
//! declare is.  Its own body, and the blocks of it, read all of it; so do the report, a drawing
//! and the tools.
//!
//! What a component gives is a `Shape`, as an interface is (`given_shapes`).  A read is judged as
//! written, by each name it goes through (`Lookup::given`), as `private`'s is: where a name is an
//! alias — a formal, a group's member — the reader is handed what it stands for, which was judged
//! where that was written, and answers for what it reads past it.  What it was handed carries the
//! type it was given by (`Access::views`), so a group handed on shows no more than it did.  A
//! number is read by its text and not by a reference, so one not given never enters the numbers
//! of the body that writes the call (`instance_numbers`, `Vals::withheld`).
//!
//! **A file's `preview` reads its own file's components whole** ([0.415]): a statement written in
//! it (`Scope::whole`) stops at nothing a component of the same file does not give (`Given::own`),
//! as that component's body does not.  It is not handed on: a component the preview gives such a thing
//! to reads it as it would anywhere.

use super::interfaces::{Member, Shape};
use super::resolve::{dotted, Aliases, Lookup};
use super::table::Table;
use super::{Code, Scope, Vals, Walk};
use crate::model::EntKind;
use crate::syntax::{ref_text, BlockKind, Component, Instance, Program, Ref, Seg, Span, Stmt,
                    StmtKind, Ty};
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// What a statement may name of what stands outside it (`Scope::access`).
#[derive(Clone, Default)]
pub(super) struct Access {
    /// Each private name, to the component that declares it (§13.3).
    pub private: BTreeMap<String, String>,
    /// What each instance of a component that `gives` has from outside, by its prefix (`shaft.`).
    pub gives: BTreeMap<String, Given>,
    /// What an alias's reader was handed it as, by the alias's key: an interface's member typed
    /// `solid`, or what was given under a type and handed on.  Each binds it.
    pub views: BTreeMap<String, Vec<View>>,
}

/// What a component gives, for one that says.
#[derive(Clone)]
pub(super) struct Given {
    pub shape: Rc<Shape>,
    /// Whether it is a component of the document's own file, which its `preview` reads whole.
    pub own: bool,
}

/// What binds the reader of something by the type it was given under.
#[derive(Clone)]
pub(super) struct View {
    pub member: Member,
    /// Whether what gave it is the document's own (`Given::own`), so its preview is not bound.
    pub own: bool,
}

/// Where a read stops: the name it may not read, and what of it there is.
pub(super) enum Stop {
    /// A name of an instance that its component does not give.
    NotGiven { name: String, by: Rc<Shape> },
    /// A member the interface something was given under does not declare.
    Undeclared { name: String, shape: String },
    /// A face read by a path past a solid that was given.
    PastSolid { name: String },
}

/// The words every refusal of a name not given holds (`values::code_of`).
pub(super) const NOT_GIVEN: &str = " does not give: it gives ";

impl Stop {
    /// E101's words, for the reference written `r`.
    pub(super) fn says(&self, r: &str) -> String {
        match self {
            Stop::NotGiven { name, by } => {
                let gives = match &by.members[..] {
                    [] => "nothing".to_string(),
                    all => all.iter().map(|(n, _)| format!("`{n}`")).collect::<Vec<_>>().join(", "),
                };
                format!("`{r}` reads `{name}`, which `{}`{NOT_GIVEN}{gives}", by.name)
            }
            Stop::Undeclared { name, shape } => format!(
                "`{r}` reads `{name}`, which `{shape}` does not declare: it was given as a \
                 `{shape}` and has no more"),
            Stop::PastSolid { name } => format!(
                "`{r}` reads `{name}` past a solid, which is given whole: a face of it is given \
                 as a member of a group, of the type `face`"),
        }
    }
}

/// A name of the walk's own past what one is read of, which no source writes.
fn hidden(name: &str) -> bool {
    name.starts_with('#')
}

impl Member {
    /// What is named by `path` past something of this kind: what binds the reader of it in turn,
    /// or `None` where nothing does (a point's own field, a member of an untyped group).
    fn past(&self, path: &[&str]) -> Result<Option<Member>, Stop> {
        let Some((name, rest)) = path.split_first() else { return Ok(Some(self.clone())) };
        match self {
            _ if hidden(name) => Ok(None),
            Member::Group(Some(shape)) => {
                let plain = name.split('#').next().unwrap_or(name);
                match shape.members.iter().find(|(n, _)| n == plain) {
                    Some((_, m)) => m.past(rest),
                    None => Err(Stop::Undeclared { name: name.to_string(),
                                                   shape: shape.name.clone() }),
                }
            }
            // (the set of its faces is a member of the solid, and names none of them)
            Member::Entity(Ty::Ent(EntKind::Solid)) if rest.is_empty() && *name == super::FACES => {
                Ok(None)
            }
            Member::Entity(Ty::Ent(EntKind::Solid)) => Err(Stop::PastSolid {
                name: name.to_string() }),
            _ => Ok(None),
        }
    }
}

/// What `path` names of an instance of a component that gives `shape`, read from outside it.
fn from_outside(shape: &Rc<Shape>, path: &[&str]) -> Result<Option<Member>, Stop> {
    match path {
        [] | ["std", ..] => Ok(None),
        [name, ..] => Member::Group(Some(shape.clone())).past(path).map_err(|stop| match stop {
            Stop::Undeclared { name: n, .. } if n == *name
                && !shape.members.iter().any(|(m, _)| m == name) => {
                Stop::NotGiven { name: n, by: shape.clone() }
            }
            stop => stop,
        }),
    }
}

/// Where `path`, read from outside an instance of the component `k`, stops for not being given:
/// by `k`, or by the component of an instance the path goes into.  The first `whole` names of it
/// are read by the document's preview, which a component of its own file does not stop; what is
/// read past them, by a body the preview hands it to, is bound by the type of what was handed.
pub(super) fn withheld(p: &Program, gives: &[Option<Given>], k: usize, path: &[&str], whole: usize)
    -> Option<Stop> {
    let mut k = k;
    for at in 0..path.len() {
        if let Some(g) = &gives[k] {
            let past = || at < whole && g.own && from_outside(&g.shape, &path[at..whole]).is_err();
            if let Some(stop) = from_outside(&g.shape, &path[at..]).err().filter(|_| !past()) {
                return Some(stop);
            }
        }
        let comp = &p.components[k];
        k = comp.body.iter().find_map(|st| match &st.kind {
            StmtKind::Instance(i) if i.name.text == path[at] => {
                p.resolve_component(&i.component.text, comp.module).ok()
            }
            _ => None,
        })?;
    }
    None
}

impl Lookup<'_> {
    /// **What `r` names, read in `sc`, as far as its reader was given it**: the types binding what
    /// is read past it, or where it reads what was not given.
    pub(super) fn given(&self, r: &Ref, sc: &Scope, access: &Access) -> Result<Vec<View>, Stop> {
        if sc.found || (access.gives.is_empty() && access.views.is_empty()) {
            return Ok(Vec::new());
        }
        let fields = |path: &[Seg]| -> Vec<String> {
            path.iter().map_while(|s| match s {
                Seg::Field(f) => Some(f.text.clone()),
                _ => None,
            }).collect()
        };
        let mut from = sc.prefixes.clone();
        if !sc.closed {
            from.push(String::new());
        }
        // a copy stands where its index finds it: the name it is a copy of is judged, and then
        // what is read past the copy
        let at = r.path.iter().rposition(|s| matches!(s, Seg::Index(_)));
        let segs = match at {
            Some(at) => {
                let named = r.path[..at].iter().rposition(|s| !matches!(s, Seg::Index(_)))
                    .map_or(0, |i| i + 1);
                self.given(&Ref { path: r.path[..named].to_vec(), ..r.clone() }, sc, access)?;
                let copy = Ref { path: r.path[..=at].to_vec(), ..r.clone() };
                let Some((abs, rest)) = self.raw(&copy, sc) else { return Ok(Vec::new()) };
                from = vec![format!("{}.", dotted(abs, rest))];
                fields(&r.path[at + 1..])
            }
            None => {
                let mut segs = vec![r.root.text.clone()];
                segs.extend(fields(&r.path));
                // `next` and `prev` are read in the sibling copy
                if let Some(c) = sc.block.cyc.as_ref()
                    .filter(|_| segs.len() > 1 && (segs[0] == "next" || segs[0] == "prev")) {
                    let k = if segs[0] == "next" { c.k + 1 } else { c.k + c.n - 1 } % c.n;
                    segs.remove(0);
                    from = vec![format!("{}{k}.", c.prefix)];
                }
                segs
            }
        };
        let segs: Vec<&str> = segs.iter().map(String::as_str).collect();
        let mut rest = &segs[..];
        let mut views: Vec<View> = Vec::new();
        for _ in 0..super::MAX_DEPTH {
            if rest.is_empty() {
                return Ok(views);
            }
            let Some((take, at, to)) = self.handed_at(rest, &from) else {
                let at = (1..=rest.len()).rev()
                    .find_map(|k| from.iter().find(|p| {
                        self.names.contains(&format!("{p}{}", rest[..k].join(".")))
                    }))
                    .or(from.first()).cloned().unwrap_or_default();
                return step(&at, rest, &views, sc, access);
            };
            let key = format!("{at}{}", rest[..take].join("."));
            views = step(&at, &rest[..take], &views, sc, access)?;
            views.extend(access.views.get(&key).into_iter().flatten().cloned());
            rest = &rest[take..];
            from = vec![format!("{to}.")];
        }
        Ok(views)
    }

    /// Why `r`, read in `sc`, reads what it was not given, where it does.
    pub(super) fn not_given(&self, r: &Ref, sc: &Scope) -> Option<String> {
        self.given(r, sc, &sc.access).err().map(|stop| stop.says(&ref_text(r)))
    }
}

/// `path` read from the place under `at` (a prefix), which binds its reader by `views`: what
/// binds the reader of what it names, by those and by each instance it goes into from outside.
/// The preview of a file is bound by nothing the file's own components say (`Scope::whole`).
fn step(at: &str, path: &[&str], views: &[View], sc: &Scope, access: &Access)
    -> Result<Vec<View>, Stop> {
    let mut out = Vec::new();
    let mut bind = |read: Result<Option<Member>, Stop>, own: bool| {
        match read {
            Err(_) if sc.whole && own => {}
            read => out.extend(read?.map(|member| View { member, own })),
        }
        Ok(())
    };
    for v in views {
        bind(v.member.past(path), v.own)?;
    }
    let name = format!("{at}{}.", path.join("."));
    for (dot, _) in name.match_indices('.').filter(|(dot, _)| dot + 1 >= at.len()) {
        let (instance, past) = name.split_at(dot + 1);
        let Some(given) = access.gives.get(instance) else { continue };
        if past.is_empty() || sc.owner.starts_with(instance) {
            continue;
        }
        let past: Vec<&str> = past.trim_end_matches('.').split('.').collect();
        bind(from_outside(&given.shape, &past), given.own)?;
    }
    Ok(out)
}

/// What each of the program's components gives, for the ones that say: a shape as an interface
/// is, whose own are `shapes`.
pub(super) fn given_shapes(p: &Program, shapes: &[Rc<Shape>]) -> Vec<Option<Given>> {
    p.components.iter().map(|c| {
        let given = c.gives.as_ref()?;
        let members = given.iter().map(|f| {
            let interface = |n: &crate::syntax::Name| p.resolve_interface(&n.text, c.module).ok()
                .and_then(|i| shapes.get(i).cloned());
            (f.name.text.clone(), Member::of(f, interface))
        }).collect();
        let name = c.name.as_ref().map_or_else(String::new, |n| n.text.clone());
        Some(Given { shape: Rc::new(Shape { name, members }), own: c.module.is_none() })
    }).collect()
}

/// What a body makes of a name it gives, asked of its text.
enum Made {
    Yes,
    /// Made private to it.
    Private,
    /// Made in a block of this kind, and not beside it.
    In(BlockKind),
    No,
}

fn made(body: &[Stmt], name: &str) -> Made {
    for st in body {
        if st.kind.bound_name().is_some_and(|n| n.text == name) {
            let private = match &st.kind {
                StmtKind::Decl(d) => d.annotations.private,
                StmtKind::Chain(c) => c.annotations.private,
                StmtKind::Instance(i) => i.annotations.private,
                _ => false,
            };
            return if private { Made::Private } else { Made::Yes };
        }
    }
    let block = body.iter().find_map(|st| match &st.kind {
        StmtKind::Block(b) if !matches!(made(&b.body, name), Made::No) => Some(b.kind),
        _ => None,
    });
    block.map_or(Made::No, Made::In)
}

/// **What is wrong with what a component says it gives, asked of its text** (§8.3): a name given
/// twice, a side, and a name its body does not define or defines only in a block or as private —
/// whether or not anything draws it.
pub(super) fn faults(c: &Component, say: &mut dyn FnMut(Code, Span, String)) {
    let comp = c.name.as_ref().map_or("", |n| n.text.as_str());
    let mut seen: Vec<&str> = Vec::new();
    for g in c.gives.iter().flatten() {
        let name = g.name.text.as_str();
        if seen.contains(&name) {
            say(Code::E001, g.name.span, format!("`{name}` is given twice"));
            continue;
        }
        seen.push(name);
        if g.ty == Ty::Side && g.interface.is_none() {
            say(Code::E103, g.span, format!("`{name}`: a side is a word a component is given; what \
                it gives is a number, an entity, a set or a group"));
            continue;
        }
        if c.formals.iter().any(|f| f.name.text == name) {
            continue;
        }
        match made(&c.body, name) {
            Made::Yes => {}
            Made::No => say(Code::E101, g.name.span, format!(
                "`{comp}` gives `{name}`, and its body defines nothing by that name")),
            Made::Private => say(Code::E103, g.name.span, format!(
                "`{comp}` gives `{name}`, which its body makes `private`: it is one or the other")),
            Made::In(BlockKind::When) => say(Code::E103, g.name.span, format!(
                "`{comp}` gives `{name}`, which its body makes only under a `when`: an instance \
                 whose condition does not hold would have none")),
            Made::In(kind) => say(Code::E103, g.name.span, format!(
                "`{comp}` gives `{name}`, which its body makes in a `{}`, a copy at a time: give \
                 the one meant a name of its own", match kind {
                    BlockKind::Repeat => "repeat",
                    BlockKind::Cycle => "cycle",
                    BlockKind::Ring => "ring",
                    BlockKind::When => "when",
                })),
        }
    }
}

impl Walk<'_> {
    /// An instance's name registered with what its component gives.
    pub(super) fn keep_gives(&mut self, instance: &str, k: usize) {
        if let Some(given) = self.gives[k].clone() {
            Rc::make_mut(&mut self.access).gives.insert(format!("{instance}."), given);
        }
    }

    /// Whether what is written at `span`, read in `sc`, reads the file's own components whole: it
    /// stands in the document's `preview` (§14.4).
    pub(super) fn whole(&self, sc: &Scope, span: Span) -> bool {
        sc.whole || !sc.closed && sc.owner.is_empty() && sc.module.is_none() && span.lo < span.hi
            && self.prog.preview.is_some_and(|p| p.contains(span.lo))
    }

    /// Whether the instance `inst`, written in place, has `read` of it from outside, said where it
    /// has not: no name of a body, it is registered with nothing.
    pub(super) fn gives_point(&mut self, inst: &Instance, read: &Ref, scope: &Scope) -> bool {
        let Ok(k) = self.prog.resolve_component(&inst.component.text, scope.module) else {
            return true;
        };
        let path = ref_text(read);
        let parts: Vec<&str> = path.split('.').collect();
        let Some(stop) = withheld(self.prog, &self.gives, k, &parts,
                                       if scope.whole { parts.len() } else { 0 }) else {
            return true;
        };
        let written = format!("{}(…).{path}", inst.component.text);
        self.once(Code::E101, read.span, stop.says(&written));
        false
    }

    /// What binds the reader of each alias, by its key (`Access::views`): what its formal says it
    /// is (`Walk::views`), and what the argument was given as where it was written.
    pub(super) fn handed_views(&self, alias: &dyn Aliases) -> BTreeMap<String, Vec<View>> {
        let mut access = Access { views: self.views.clone(), gives: self.access.gives.clone(),
                                  ..Access::default() };
        if access.gives.is_empty() && access.views.is_empty() {
            return BTreeMap::new();
        }
        // one handed on through an alias made after it is read again, until nothing is added
        for _ in 0..super::MAX_DEPTH {
            let mut moved = false;
            for (key, r, sc) in &self.aliases {
                let Ok(mut given) = self.look(alias).given(r, sc, &access) else { continue };
                given.extend(self.views.get(key).into_iter().flatten().cloned());
                if given.len() > access.views.get(key).map_or(0, Vec::len) {
                    access.views.insert(key.clone(), given);
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        access.views
    }

    /// What is given, as it stands before every name is resolved: for the passes that put a
    /// reference in absolute names before `resolve` judges it (`reads_past`).
    pub(super) fn access_now(&self, alias: &dyn Aliases) -> Access {
        Access { gives: self.access.gives.clone(), views: self.handed_views(alias),
                 ..Access::default() }
    }

    /// Whether the statement `k`, read in `sc`, reads what it was not given.  A pass that would
    /// write it anew leaves it as it is, and `resolve` says so.
    pub(super) fn reads_past(&self, k: &StmtKind, sc: &Scope, access: &Access,
                             alias: &dyn Aliases) -> bool {
        if access.gives.is_empty() && access.views.is_empty() {
            return false;
        }
        let past = |r: &Ref| self.look(alias).given(r, sc, access).is_err();
        match k {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.ops.iter().any(past)
                || w.binders().any(|(_, d)| past(d))),
            StmtKind::Measured(m) => m.refs().into_iter().any(past),
            StmtKind::SolidRel(r) => past(&r.what) || past(&r.body),
            _ => false,
        }
    }

    /// The numbers the component `comp` gives, judged once the body of an instance of it has
    /// made them (`vals`): each of its type, one of an interface's groups among them.  Said at
    /// the definition.
    pub(super) fn given_numbers(&mut self, comp: &Component, vals: &Vals, sc: &Scope) {
        let Some(k) = self.prog.components.iter().position(|c| std::ptr::eq(c, comp)) else {
            return;
        };
        let Some(Given { shape, .. }) = self.gives[k].clone().filter(|_| self.sym.is_none()) else {
            return;
        };
        for (g, (name, member)) in comp.gives.iter().flatten().zip(&shape.members) {
            let mut numbers = Vec::new();
            member.numbers(name, &mut numbers);
            for (path, ty) in numbers {
                if vals.failed(&path) || vals.failed(name) || self.not_made(comp, name) {
                    continue;
                }
                let value = match vals.get(&path) {
                    Some(v) => Ok(v.clone()),
                    // a number of an instance the body writes, which the body need not read
                    None => match self.number_within(comp, &path, vals, sc) {
                        Some(v) => v,
                        None => Err(format!("`{path}` is no number, and `{}` gives {}", shape.name,
                                            crate::model::article(ty.word().unwrap_or_default()))),
                    },
                };
                if let Err(why) = value.and_then(|v| super::values::typed(v, ty, &path)) {
                    self.once(Code::E103, g.span, why);
                }
            }
        }
    }

    /// The number `path` names past an instance `comp`'s body writes, where it names one.
    fn number_within(&mut self, comp: &Component, path: &str, vals: &Vals, sc: &Scope)
        -> Option<Result<crate::expr::Aff, String>> {
        let (head, member) = path.split_once('.')?;
        let inst = comp.body.iter().find_map(|st| match &st.kind {
            StmtKind::Instance(i) if i.name.text == head => Some(i),
            _ => None,
        })?;
        let k = self.prog.resolve_component(&inst.component.text, comp.module).ok()?;
        let parts: Vec<&str> = member.split('.').collect();
        if let Some(stop) = withheld(self.prog, &self.gives, k, &parts, 0) {
            return Some(Err(stop.says(path)));
        }
        super::members::offers(self.prog, &self.prog.components[k], &parts, 0)?;
        Some(self.instance_value(inst, member, vals, sc))
    }

    /// Whether `faults` has said of the name `comp` gives that its body does not make it.
    fn not_made(&self, comp: &Component, name: &str) -> bool {
        !comp.formals.iter().any(|f| f.name.text == name)
            && !matches!(made(&comp.body, name), Made::Yes)
    }

    /// **What each instance gives is what its component says** (§8.3), once every name is known:
    /// each name there and of its type, as an argument is held to an interface (`conform`), and
    /// said at the definition, once however many instances there are.
    pub(super) fn check_given(&mut self, alias: &BTreeMap<String, String>,
                              failed: &BTreeSet<String>) {
        let prog = self.prog;
        let instances: Vec<(String, usize)> = self.instances.iter().filter(|i| i.drawn)
            .filter(|i| self.gives[i.comp].is_some()).map(|i| (i.prefix.clone(), i.comp)).collect();
        for (prefix, k) in instances {
            let (comp, shape) = (&prog.components[k],
                                 self.gives[k].as_ref().expect("one gives").shape.clone());
            for (g, (name, member)) in comp.gives.iter().flatten().zip(&shape.members) {
                let key = format!("{prefix}{name}");
                if self.not_made(comp, name) || failed.contains(&key) {
                    continue;
                }
                self.conform_member(super::interfaces::Asker::Component(&shape.name), &key, name,
                                    member, alias, g.span);
            }
        }
    }
}
