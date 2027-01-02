//! **What a body asks of the numbers a use gives it** (#1970).  A component's formal is declared
//! a `Length` or an `Angle` and its call held to that; a relation word's parameter is declared
//! nothing, so what it is, is what the word's body reads it as: `r` of `A round(r) B` is the
//! length each `Run(a, b, r: r)` takes.  A use is held to that at the number it was given, and
//! what the body would make of the mistake, in its own words and once a call, is not made.
//!
//! The body is read over dimensions alone, its parameters' as given: where that is refused, and
//! refused no longer with one of them of another dimension, that one is the mistake.  **Where no
//! dimension of any parameter mends it, it is the body's own**, and is said where the body is
//! written, as it is with nothing given.  A `when`'s body is asked nothing, since a use of another
//! number may be why it is there; what it is *given* wrong is said where it is made.

use super::*;
use super::words::{param_kinds, word_args, Param};
use crate::constraints::{builtin_word, infix_op, prefix_op, Fixity};
use crate::model::EntKind;
use crate::syntax::{Arg, Measured, OpArg, Written};
use crate::units::{Dim, Quantity};

/// What each number a body reads is, by its name there; a name it does not hold is of a dimension
/// nothing here knows, and refuses nothing.
type Dims = BTreeMap<String, Dim>;

/// A use's numbers as they were asked of: the word, and what each parameter was given.
type Given = (usize, Vec<(String, String)>);

/// What a word's uses were found to give wrong (`Walk::misgiven`), by what they gave: one reading
/// of the body for however many uses give alike.
#[derive(Default)]
pub(super) struct Asked(std::cell::RefCell<BTreeMap<Given, std::rc::Rc<Vec<(String, Dim)>>>>);

/// The body is refused over the dimensions it was read with.
struct Refused;

impl Walk<'_> {
    /// Which of the numbers `given` to the word `k` are not what its body reads them as, and what
    /// it reads each as.
    pub(super) fn misgiven(&self, k: usize, given: &Dims) -> std::rc::Rc<Vec<(String, Dim)>> {
        let key = (k, given.iter().map(|(n, d)| (n.clone(), d.name())).collect());
        if let Some(found) = self.words.asked.0.borrow().get(&key) {
            return found.clone();
        }
        let found = std::rc::Rc::new(self.misread(k, given));
        self.words.asked.0.borrow_mut().insert(key, found.clone());
        found
    }

    fn misread(&self, k: usize, given: &Dims) -> Vec<(String, Dim)> {
        let refused = |dims: &Dims| self.asks_word(k, dims, 0).is_err();
        // (with nothing known of them, what is refused is the body's own)
        if !refused(given) || refused(&Dims::new()) {
            return Vec::new();
        }
        let (mut known, mut wrong) = (Dims::new(), Vec::new());
        for (name, is) in given {
            known.insert(name.clone(), *is);
            if !refused(&known) {
                continue;
            }
            // a plain number last, since it fills any slot
            let mut asked = [Dim::LENGTH, Dim::ANGLE].into_iter()
                .chain(Quantity::all().map(|q| q.dim())).chain([Dim::SCALAR]);
            let mends = asked.find(|d| {
                known.insert(name.clone(), *d);
                !refused(&known)
            });
            known.remove(name);
            match mends {
                Some(d) => wrong.push((name.clone(), d)),
                // read as two things: the body's own
                None => return Vec::new(),
            }
        }
        wrong
    }

    /// What the relation `w`, whose operands are not known, states that is not what its word takes
    /// whatever it relates, and where it is written.  Of its numbers reading no name: what an
    /// unknown is, is its declaration's.
    pub(super) fn misstated(&self, w: &Written) -> Vec<(Span, String)> {
        let Some((wants, slot)) = states(w) else { return Vec::new() };
        w.args.iter().filter_map(|a| match a {
            OpArg::Dim(t, at) | OpArg::Bound { hi: Some((t, at)), .. } => Some((t, *at)),
            _ => None,
        }).filter_map(|(text, at)| {
            let a = expr::eval(&expr::parse_in(text, self.units).ok()?.body, &BTreeMap::new());
            let why = a.ok().filter(|a| a.free.is_none())?.dim.require(wants, slot).err()?;
            Some((at, format!("`{}`: {why}", expr::unhomed(text))))
        }).collect()
    }

    /// The body of the word `k` read over `dims`.
    fn asks_word(&self, k: usize, dims: &Dims, depth: usize) -> Result<(), Refused> {
        let def = &self.prog.words[k];
        match depth < MAX_DEPTH {
            true => self.asks_body(&def.body, def.module, dims.clone(), depth),
            // (said where it is applied)
            false => Ok(()),
        }
    }

    fn asks_body(&self, body: &[Stmt], module: Option<usize>, mut dims: Dims, depth: usize)
        -> Result<(), Refused>
    {
        for st in body {
            match &st.kind {
                StmtKind::Param(p) => {
                    let ty = p.input.as_ref().and_then(|i| i.ty).filter(|t| t.number());
                    let is = self.comes_to(&p.text, &dims)?;
                    match ty.map(|t| t.dim()).or(is) {
                        Some(d) => dims.insert(p.name.text.clone(), d),
                        None => dims.remove(&p.name.text),
                    };
                }
                StmtKind::Instance(i) => self.asks_call(i, module, &dims)?,
                StmtKind::Relation(r) => if let Some(w) = r.form.written() {
                    match builtin_word(&w.word.text, w.fixity) {
                        true => self.asks_relation(w, &dims)?,
                        false => self.asks_use(w, module, &dims, depth)?,
                    }
                },
                StmtKind::Measured(m) => self.asks_bound(m, &dims)?,
                StmtKind::Set(s) => self.asks_body(&s.lit.body, module, dims.clone(), depth)?,
                StmtKind::Block(b) if b.kind != BlockKind::When => {
                    let mut inner = dims.clone();
                    for n in b.binder.iter().chain(b.items.iter().map(|i| &i.var)) {
                        inner.remove(&n.text);
                    }
                    self.asks_body(&b.body, module, inner, depth)?
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// What `text` comes to, `None` where that is not known.
    fn comes_to(&self, text: &str, dims: &Dims) -> Result<Option<Dim>, Refused> {
        match expr::parse_in(text, self.units) {
            Ok(p) => expr::dimension(&p.body, &|n| dims.get(n).copied()).map_err(|_| Refused),
            Err(_) => Ok(None),
        }
    }

    /// `text` in a slot of dimension `wants`, where that is known.
    fn fills(&self, text: &str, wants: Option<Dim>, dims: &Dims) -> Result<(), Refused> {
        let is = self.comes_to(text, dims)?;
        match is.zip(wants) {
            Some((is, wants)) if !is.fits(wants) => Err(Refused),
            _ => Ok(()),
        }
    }

    /// The numbers a call gives, each held to its formal's type.
    fn asks_call(&self, inst: &crate::syntax::Instance, module: Option<usize>, dims: &Dims)
        -> Result<(), Refused>
    {
        let Ok(c) = self.prog.resolve_component(&inst.component.text, module) else {
            return Ok(());
        };
        for (f, a) in bindings::formals_of(&self.prog.components[c], inst) {
            let Some(f) = f.filter(|f| f.ty.number()) else { continue };
            match &a.value {
                crate::syntax::InstVal::Expr(t) => self.fills(t, Some(f.ty.dim()), dims)?,
                crate::syntax::InstVal::Ref(r) =>
                    self.fills(&ref_text(r), Some(f.ty.dim()), dims)?,
                _ => {}
            }
        }
        Ok(())
    }

    /// The numbers a relation in the language's own words states.
    fn asks_relation(&self, w: &Written, dims: &Dims) -> Result<(), Refused> {
        let states = states(w).map(|(d, _)| d);
        for a in &w.args {
            match a {
                OpArg::Dim(t, _) => self.fills(t, states, dims)?,
                OpArg::Bound { hi: Some((t, _)), .. } => self.fills(t, states, dims)?,
                OpArg::Named(_, Arg::Dim { text, .. })
                | OpArg::Slot { arg: Arg::Dim { text, .. }, .. } => {
                    self.comes_to(text, dims)?;
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// The numbers a use of a defined word gives, as that word's body reads them.
    fn asks_use(&self, w: &Written, module: Option<usize>, dims: &Dims, depth: usize)
        -> Result<(), Refused>
    {
        let Some(k) = self.prog.resolve_word(&w.word.text, w.fixity, module) else {
            return Ok(());
        };
        let def = &self.prog.words[k];
        let Ok(kinds) = param_kinds(def) else { return Ok(()) };
        let Ok((values, _)) = word_args(def, &kinds, w) else { return Ok(()) };
        let mut inner = Dims::new();
        for (name, (text, _)) in &values {
            if matches!(kinds.get(name), Some(Param::Number | Param::Passed)) {
                if let Some(d) = self.comes_to(text, dims)? {
                    inner.insert(name.clone(), d);
                }
            }
        }
        // (nothing known of what it is given, it is asked where it is written)
        match inner.is_empty() {
            true => Ok(()),
            false => self.asks_word(k, &inner, depth + 1),
        }
    }

    /// A bound on measurements, its two sides one dimension.
    fn asks_bound(&self, m: &Measured, dims: &Dims) -> Result<(), Refused> {
        for t in m.numbers() {
            self.comes_to(t, dims)?;
        }
        m.dimension(&|t| self.comes_to(t, dims).ok().flatten()).map(|_| ()).map_err(|_| Refused)
    }
}

/// The kinds a body's names are, as far as they are known, and the numbers a `when` of it reads.
type Kinds = BTreeMap<String, EntKind>;

/// What a thing of the kind `is` is read as by a formal declared a `wants`: a closed curve given
/// for a face is the face it bounds (`Walk::bounded_faces`).
fn read_for(wants: EntKind, is: EntKind) -> EntKind {
    match is {
        EntKind::Circle | EntKind::Curve if wants == EntKind::Face => wants,
        _ => is,
    }
}

/// Whether a solid `body` makes is of a set of points in a line, a curve or a plane, itself or
/// through the sets that read it: `{ c | c in B }` of a circle `B` is the circle, which a point may
/// be in (#1922) and which has no inside to be a solid's (`program::regions`).
fn made_of_no_inside(body: &[Stmt], kind: &dyn Fn(&Ref) -> Option<EntKind>) -> bool {
    let mut reached: Vec<&str> = body.iter().filter_map(|st| match &st.kind {
        StmtKind::Decl(d) if d.kind == EntKind::Solid => Some(d),
        _ => None,
    }).flat_map(|d| d.children.iter().flatten().flat_map(crate::syntax::Kid::refs))
        .map(|r| r.root.text.as_str()).collect();
    let mut at = 0;
    while let Some(&name) = reached.get(at) {
        at += 1;
        let set = body.iter().find_map(|st| match &st.kind {
            StmtKind::Set(s) if s.name.text == name => Some(s),
            _ => None,
        });
        for st in set.into_iter().flat_map(|s| &s.lit.body) {
            let refs: Vec<&Ref> = match &st.kind {
                StmtKind::Relation(rel) => {
                    let Some(w) = rel.form.written() else { continue };
                    if w.member() == Some(crate::syntax::Cmp::Le)
                        && w.ops.get(1).and_then(kind).is_some_and(|k| k.holds_points()) {
                        return true;
                    }
                    w.ops.iter().collect()
                }
                StmtKind::Measured(m) => m.refs(),
                _ => continue,
            };
            for r in refs {
                if !reached.contains(&r.root.text.as_str()) {
                    reached.push(&r.root.text);
                }
            }
        }
    }
    false
}

impl Walk<'_> {
    /// **Which formals of `comp` are `given` a kind of thing its body relates nothing of** (#1952,
    /// #1970), and the kind each is declared: what its statements would be refused for, in the
    /// body's words and each in turn, is the one argument's.  A kind the body takes as well is
    /// taken, whatever the formal is declared: an axis for a line.  A body that takes what it
    /// declares no better is its own mistake, and says so where it is written.
    pub(super) fn unsuited(&self, comp: &crate::syntax::Component, given: &Kinds,
                           vals: &BTreeMap<String, Aff>) -> Vec<(String, EntKind)> {
        let mut kinds = declared(comp);
        // (what is evaluated rather than drawn, a region reads as no statement does)
        let drawn = |k: EntKind| matches!(k, EntKind::Point | EntKind::Line | EntKind::Circle
            | EntKind::Arc | EntKind::Axis | EntKind::Frame | EntKind::Spline);
        let other: Vec<(&String, EntKind, EntKind)> = given.iter().filter(|(_, is)| drawn(**is))
            .filter_map(|(f, is)| kinds.get(f).map(|&wants| (f, read_for(wants, *is), wants)))
            .filter(|(_, is, wants)| is != wants).collect();
        if other.is_empty() || self.takes(comp, kinds.clone(), vals, 0).is_err() {
            return Vec::new();
        }
        let mut wrong = Vec::new();
        for (f, is, wants) in other {
            kinds.insert(f.clone(), is);
            if self.takes(comp, kinds.clone(), vals, 0).is_err() {
                kinds.insert(f.clone(), wants);
                wrong.push((f.clone(), wants));
            }
        }
        wrong
    }

    /// The body of `comp` read over the kinds its formals are.
    fn takes(&self, comp: &crate::syntax::Component, mut kinds: Kinds, vals: &BTreeMap<String, Aff>,
             depth: usize) -> Result<(), Refused> {
        if depth >= MAX_DEPTH {
            return Ok(());
        }
        match &comp.set {
            Some(lit) => {
                kinds.insert(lit.bound.text.clone(), EntKind::Point);
                self.relates(&lit.body, comp.module, kinds, vals, depth)
            }
            None => self.relates(&comp.body, comp.module, kinds, vals, depth),
        }
    }

    fn relates(&self, body: &[Stmt], module: Option<usize>, mut kinds: Kinds,
               vals: &BTreeMap<String, Aff>, depth: usize) -> Result<(), Refused> {
        // what it declares is that, whatever is called so outside it
        for st in body {
            match &st.kind {
                StmtKind::Decl(d) if d.carried.is_none() => {
                    kinds.insert(d.name.key().text.clone(), d.kind);
                }
                k => if let Some(n) = k.bound_name() {
                    kinds.remove(&n.text);
                },
            }
        }
        // what a name is, `Err` where it is a part its kind has none of
        let kind = |r: &Ref| -> Result<Option<EntKind>, ()> {
            let Some(&root) = kinds.get(&r.root.text) else { return Ok(None) };
            let rest: Option<Vec<String>> = r.path.iter().map(|s| match s {
                Seg::Field(f) => Some(f.text.clone()),
                _ => None,
            }).collect();
            let Some(rest) = rest else { return Ok(None) };
            match super::resolve::past(root, &rest) {
                Ok(k) => Ok(Some(k)),
                Err((k, at)) if super::set_kinds::may_have(k, &rest[at]) => Ok(None),
                Err(_) => Err(()),
            }
        };
        if made_of_no_inside(body, &|r| kind(r).ok().flatten()) {
            return Err(Refused);
        }
        for st in body {
            match &st.kind {
                StmtKind::Relation(rel) => {
                    let Some(w) = rel.form.written() else { continue };
                    if builtin_word(&w.word.text, w.fixity) {
                        if settled_by_kinds(w) && super::set_kinds::refuses(&st.kind, &kind) {
                            return Err(Refused);
                        }
                        continue;
                    }
                    let Some(k) = self.prog.resolve_word(&w.word.text, w.fixity, module) else {
                        continue;
                    };
                    let def = &self.prog.words[k];
                    let mut inner = Kinds::new();
                    for (o, r) in def.operands.iter().zip(&w.ops) {
                        if let Some(k) = kind(r).map_err(|()| Refused)? {
                            inner.insert(o.text.clone(), k);
                        }
                    }
                    if depth < MAX_DEPTH {
                        self.relates(&def.body, def.module, inner, &BTreeMap::new(), depth + 1)?;
                    }
                }
                StmtKind::Instance(i) => {
                    let Ok(c) = self.prog.resolve_component(&i.component.text, module) else {
                        continue;
                    };
                    let comp = &self.prog.components[c];
                    let own = declared(comp);
                    let mut inner = own.clone();
                    for (f, a) in bindings::formals_of(comp, i) {
                        let (Some(f), crate::syntax::InstVal::Ref(r)) = (f, &a.value) else {
                            continue;
                        };
                        let Some(&wants) = own.get(&f.name.text) else { continue };
                        match kind(r).map_err(|()| Refused)? {
                            Some(k) => inner.insert(f.name.text.clone(), read_for(wants, k)),
                            None => inner.remove(&f.name.text),
                        };
                    }
                    if inner.iter().any(|(f, k)| own[f] != *k) {
                        self.takes(comp, inner, &BTreeMap::new(), depth + 1)?;
                    }
                }
                StmtKind::Set(s) => {
                    let mut inner = kinds.clone();
                    inner.insert(s.lit.bound.text.clone(), EntKind::Point);
                    self.relates(&s.lit.body, module, inner, vals, depth)?;
                }
                StmtKind::Block(b) => {
                    // (a `when` not known to hold may be why another kind is given)
                    let holds = || crate::expr::parse_face_condition_in(&b.count, self.units).ok()
                        .and_then(|c| crate::expr::decide_in(&c, vals).ok()) == Some(true);
                    if b.kind == BlockKind::When && !holds() {
                        continue;
                    }
                    let mut inner = kinds.clone();
                    for n in b.binder.iter().chain(b.items.iter().map(|i| &i.var))
                        .chain(b.over.iter().flat_map(|o| o.walks()).map(|(n, _)| n)) {
                        inner.remove(&n.text);
                    }
                    self.relates(&b.body, module, inner, vals, depth)?;
                }
                // (an integral's points range over what it is over, whatever that is)
                StmtKind::Measured(m) if m.integrates() => {}
                k => if super::set_kinds::refuses(k, &kind) {
                    return Err(Refused);
                },
            }
        }
        Ok(())
    }
}

/// The kind each entity formal of `comp` is declared.
fn declared(comp: &crate::syntax::Component) -> Kinds {
    comp.formals.iter().filter_map(|f| match f.ty {
        Ty::Ent(k) => Some((f.name.text.clone(), k)),
        _ => None,
    }).collect()
}

/// Whether what the relation `w` is, is said by the kinds of its operands alone: a sweep, a rate, a
/// quantifier and a reading under a frame are settled by what stands about them.
fn settled_by_kinds(w: &Written) -> bool {
    w.rates.is_empty() && w.word.text != crate::syntax::MARKER && !w.args.iter().any(|a| match a {
        OpArg::Over { .. } | OpArg::Within { .. } | OpArg::Some { .. } | OpArg::Through(_) => true,
        OpArg::Named(n, _) => matches!(n.text.as_str(), "under" | "seen_from" | "sense"),
        _ => false,
    })
}

/// What the number a relation states is, and what it is called, where every meaning its word has
/// over operands of any kind states the same: `distance` a length, whatever it is from.
pub(super) fn states(w: &Written) -> Option<(Dim, &'static str)> {
    use std::sync::OnceLock;
    static TABLE: OnceLock<Vec<(&'static str, bool, (Dim, &'static str))>> = OnceLock::new();
    let table = TABLE.get_or_init(|| {
        let mut out = Vec::new();
        for &word in crate::constraints::OPERATORS.iter() {
            let kinds = EntKind::ALL.iter();
            let between = || kinds.clone().flat_map(|&a| EntKind::ALL.iter()
                .filter_map(move |&b| infix_op(word, a, b, &|_| None)));
            let before = || kinds.clone().filter_map(|&a| prefix_op(word, a));
            let one = |found: &mut dyn Iterator<Item = crate::constraints::CKind>| {
                let mut slots = found.filter_map(|k| k.dimension_slot().map(|i| k.spec()[i]));
                let (name, first) = slots.next()?;
                slots.all(|(_, k)| k.dim() == first.dim()).then_some((first.dim(), name))
            };
            out.extend(one(&mut between()).map(|d| (word, true, d)));
            out.extend(one(&mut before()).map(|d| (word, false, d)));
        }
        out
    });
    // (a selector may make another relation of it)
    let plain = w.rates.is_empty() && !w.args.iter().any(|a| match a {
        OpArg::Named(n, _) => n.text != "along",
        OpArg::Ent(_) | OpArg::Over { .. } | OpArg::Within { .. } | OpArg::Some { .. }
        | OpArg::Through(_) => true,
        _ => false,
    });
    let infix = w.fixity == Fixity::Infix;
    table.iter().find(|(word, i, _)| plain && *word == w.word.text && *i == infix)
        .map(|(.., d)| *d)
}
