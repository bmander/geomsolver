//! **What a component gives** (§8.3 [0.415], #2015): `component Shaft(…) gives (nose: face, seat:
//! Seat) { … }`.  From outside, an instance of it has the names it gives, each as far as its type
//! goes, and its own frame (`shaft.std`); any other is E101, as a member an interface does not
//! declare is, and a component that says nothing of what it gives is closed but for that frame
//! ([0.417]).  Its own body, and the blocks of it, read all of it; so do the report, a drawing and
//! the tools.
//!
//! What a component gives is a `Shape`, as an interface is (`given_shapes`).  A read is judged as
//! written, by each name it goes through (`Lookup::given`): where a name is an
//! alias — a formal, a group's member — the reader is handed what it stands for, which was judged
//! where that was written, and answers for what it reads past it.  What it was handed carries the
//! type it was given by (`Access::views`), so a group handed on shows no more than it did.  A
//! number is read by its text and not by a reference, so one not given never enters the numbers
//! of the body that writes the call (`instance_numbers`, `Vals::withheld`).
//!
//! **A file's `preview` reads its own file's components whole** ([0.416]): a statement written in
//! it (`Scope::whole`) stops at nothing a component of the same file does not give (`Given::own`),
//! as that component's body does not.  It is not handed on: a component the preview gives such a thing
//! to reads it as it would anywhere.

use super::interfaces::{Member, Shape};
use super::resolve::{copies_in, dotted, Aliases, Lookup};
use super::table::Table;
use super::{Code, Scope, Vals, Walk};
use crate::model::EntKind;
use crate::syntax::{ref_text, BlockKind, Component, Instance, Member as Past, Program, Ref, Seg,
                    Span, Stmt, StmtKind, Ty};
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// What a statement may name of what stands outside it (`Scope::access`).
#[derive(Clone, Default)]
pub(super) struct Access {
    /// Each name of geometry the compiler made for an instance (a spline's spare points, a held
    /// frame's), to the component it is in, which alone may read it.
    pub private: BTreeMap<String, String>,
    /// What each instance of a component has from outside, by its prefix (`shaft.`).
    pub gives: BTreeMap<String, Given>,
    /// What an alias's reader was handed it as, by the alias's key: an interface's member typed
    /// `solid`, or what was given under a type and handed on.  Each binds it.
    pub views: BTreeMap<String, Vec<View>>,
}

/// What a component gives: nothing, for one that does not say.
#[derive(Clone)]
pub(super) struct Given {
    pub shape: Rc<Shape>,
    /// Whether it is a component of the document's own file, which its `preview` reads whole.
    pub own: bool,
    /// Whether it is a family of sets, whose instance is the set.
    set: bool,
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
            // (the set of its faces, its surface and its inside are the solid's own)
            Member::Entity(Ty::Ent(EntKind::Solid)) if rest.is_empty() && (*name == super::FACES
                || matches!(Past::of(name), Some(Past::Surface | Past::Body))) => Ok(None),
            Member::Entity(Ty::Ent(EntKind::Solid)) => Err(Stop::PastSolid {
                name: name.to_string() }),
            _ => Ok(None),
        }
    }
}

impl Given {
    /// What `path` names of an instance of the component, read from outside it.
    fn read(&self, path: &[&str]) -> Result<Option<Member>, Stop> {
        let shape = &self.shape;
        match path {
            [] | ["std", ..] => Ok(None),
            // (a name the walk made, which no source reads: what it stands for was judged where
            // that was written)
            path if path.iter().any(|n| hidden(n)) => Ok(None),
            // (a set family's instance is its set, whose surface is the set's own)
            [name] if self.set && Past::of(name) == Some(Past::Surface) => Ok(None),
            [name, ..] => Member::Group(Some(shape.clone())).past(path).map_err(|stop| match stop {
                Stop::Undeclared { name: n, .. } if n == *name
                    && !shape.members.iter().any(|(m, _)| m == name) => {
                    Stop::NotGiven { name: n, by: shape.clone() }
                }
                stop => stop,
            }),
        }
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
            let past = || at < whole && g.own && g.read(&path[at..whole]).is_err();
            if let Some(stop) = g.read(&path[at..]).err().filter(|_| !past()) {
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

/// **Why a statement in the body of `within` — the document's root, for `None` — may not read
/// `path`** (`pair.bar.tip`), where it may not: asked of the text alone, for the editor and for
/// what a message tells a reader to write.
pub(crate) fn why_not_given(p: &Program, within: Option<usize>, path: &str) -> Option<String> {
    fn called<'s>(body: &'s [Stmt], name: &str) -> Option<&'s Instance> {
        body.iter().find_map(|st| match &st.kind {
            StmtKind::Instance(i) if i.name.text == name => Some(i),
            StmtKind::Block(b) => called(&b.body, name),
            _ => None,
        })
    }
    let comp = within.map_or_else(|| p.root(), |k| &p.components[k]);
    let parts: Vec<&str> = path.split('.').collect();
    let (head, rest) = parts.split_first().filter(|(_, rest)| !rest.is_empty())?;
    let inst = called(&comp.body, head)?;
    let k = p.resolve_component(&inst.component.text, comp.module).ok()?;
    let gives = given_shapes(p, &super::interfaces::shapes(p));
    withheld(p, &gives, k, rest, 0).map(|stop| stop.says(path))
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
        bind(given.read(&past), given.own)?;
    }
    Ok(out)
}

/// What each of the program's components gives: a shape as an interface is, whose own are
/// `shapes`.  A document's root and a function of numbers have no instance to read.
pub(super) fn given_shapes(p: &Program, shapes: &[Rc<Shape>]) -> Vec<Option<Given>> {
    p.components.iter().map(|c| {
        if c.name.is_none() || c.number.is_some() {
            return None;
        }
        let members = c.gives.iter().flatten().map(|f| {
            let interface = |n: &crate::syntax::Name| p.resolve_interface(&n.text, c.module).ok()
                .and_then(|i| shapes.get(i).cloned());
            (f.name.text.clone(), Member::of(f, interface))
        }).collect();
        let name = c.name.as_ref().map_or_else(String::new, |n| n.text.clone());
        Some(Given { shape: Rc::new(Shape { name, members }), own: c.module.is_none(),
                     set: c.set.is_some() })
    }).collect()
}

/// What a body makes of a name it gives, asked of its text.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Made {
    /// By a statement of its own.
    Yes,
    /// Under a `when`, so by the instances whose conditions come to it.
    When,
    /// In a block that repeats, a copy at a time.
    Copies,
    No,
}

fn made(body: &[Stmt], name: &str) -> Made {
    // (a face a map carries is a block of its edges, under the face's name)
    let named = |k: &StmtKind| match k {
        StmtKind::Block(b) => b.image.as_ref().is_some_and(|f| f.name.text == name),
        k => k.bound_name().is_some_and(|n| n.text == name),
    };
    if body.iter().any(|st| named(&st.kind)) {
        return Made::Yes;
    }
    body.iter().find_map(|st| match &st.kind {
        StmtKind::Block(b) => match (made(&b.body, name), b.kind) {
            (Made::No, _) => None,
            (Made::Copies, _) => Some(Made::Copies),
            (_, BlockKind::When) => Some(Made::When),
            _ => Some(Made::Copies),
        },
        _ => None,
    }).unwrap_or(Made::No)
}

/// E103's words where an instance of `comp` makes no `name`, which it gives.
fn unmade(comp: &str, name: &str) -> String {
    format!("`{comp}` gives `{name}`, which its body makes only under a `when`, and an instance \
             of it is made whose conditions come to none: every instance has what its component \
             gives")
}

/// What the component `c` makes of `name`: its body, or a set family's its set's, where what reads
/// the set's point is made at each point and is no one thing.
fn makes(c: &Component, name: &str) -> Made {
    match made(c.set.as_ref().map_or(&c.body, |set| &set.body), name) {
        Made::No if super::developable::development_makes(c, name) => Made::Yes,
        made => made,
    }
}

/// **What is wrong with what a component says it gives, asked of its text** (§8.3): a name given
/// twice, a side, and a name its body does not define — whether or not anything draws it.  One
/// it makes under a `when` is judged at each instance (`check_given`).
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
        match makes(c, name) {
            Made::No => say(Code::E101, g.name.span, format!(
                "`{comp}` gives `{name}`, and its body defines nothing by that name")),
            Made::Copies | Made::When if g.ty.number() => say(Code::E103, g.name.span, format!(
                "`{comp}` gives `{name}`, a number worked out in a block of its body, which has no \
                 value outside the block: work it out beside the block")),
            _ => {}
        }
    }
}

impl Walk<'_> {
    /// `key`, a formal or an interface's member typed `solid`, read as a solid and no more (§8.3).
    pub(super) fn given_whole(&mut self, key: &str) {
        let member = Member::Entity(Ty::Ent(EntKind::Solid));
        self.views.insert(key.to_string(), vec![View { member, own: false }]);
    }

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
        let whole = if scope.whole { parts.len() } else { 0 };
        let Some(stop) = withheld(self.prog, &self.gives, k, &parts, whole) else {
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
                if vals.failed(&path) || vals.failed(name) {
                    continue;
                }
                match makes(comp, name) {
                    // (one it was given is of the type it was given as, a number or an unknown)
                    _ if comp.formals.iter().any(|f| f.name.text == *name && f.ty == ty) => continue,
                    _ if comp.formals.iter().any(|f| f.name.text == *name) => {}
                    Made::Yes => {}
                    // (one made in a block has no number outside it: `faults`)
                    Made::When | Made::Copies | Made::No => continue,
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

    /// Every copy of `name` the blocks of the instance under `prefix` make, by absolute key.
    fn given_copies(&self, prefix: &str, name: &str) -> Vec<String> {
        let from = format!("{prefix}#");
        self.names.range(from.clone()..).take_while(|n| n.starts_with(&from))
            .filter(|n| copies_in(&n[prefix.len()..])
                .is_some_and(|(_, leaf)| leaf == name))
            .cloned().collect()
    }

    /// **What each instance gives is what its component says** (§8.3), once every name is known:
    /// each name there and of its type, as an argument is held to an interface (`conform`), and
    /// said at the definition, once however many instances there are.
    pub(super) fn check_given(&mut self, alias: &BTreeMap<String, String>,
                              failed: &BTreeSet<String>) {
        let prog = self.prog;
        // (one not made, for what its call gives it, was said there)
        let void = self.void_instances();
        let instances: Vec<(String, usize)> = self.instances.iter().filter(|i| i.drawn)
            .filter(|i| !void.contains(i.prefix.trim_end_matches('.')))
            .filter(|i| self.gives[i.comp].is_some()).map(|i| (i.prefix.clone(), i.comp)).collect();
        for (prefix, k) in instances {
            let (comp, shape) = (&prog.components[k],
                                 self.gives[k].as_ref().expect("one gives").shape.clone());
            for (g, (name, member)) in comp.gives.iter().flatten().zip(&shape.members) {
                let key = format!("{prefix}{name}");
                let formal = comp.formals.iter().find(|f| f.name.text == *name);
                // (one it was given is judged at the call, as the type it gives it as)
                let as_given = |f: &crate::syntax::Formal| f.ty == g.ty
                    && f.interface.as_ref().map(|n| &n.text) == g.interface.as_ref().map(|n| &n.text);
                if formal.is_some_and(as_given) {
                    continue;
                }
                let made = if formal.is_some() { Made::Yes } else { makes(comp, name) };
                // (each copy of a block its body makes it in is one of its type, however many)
                let keys = match made {
                    Made::No => continue,
                    Made::Yes | Made::When => vec![key],
                    Made::Copies => self.given_copies(&prefix, name),
                };
                for key in keys {
                    if failed.contains(&key) {
                        continue;
                    }
                    let number = matches!(member, Member::Number(_));
                    if made == Made::When && !number && !self.named_at(&key, alias) {
                        self.once(Code::E103, g.name.span, unmade(&shape.name, name));
                        continue;
                    }
                    self.conform_member(super::interfaces::Asker::Component(&shape.name), &key,
                                        name, member, alias, g.span);
                }
            }
        }
    }
}
