//! **Functions of numbers** (#825): `component inv(a: Angle) := tan(a) * 1rad - a`.
//!
//! A call means what writing the function's expression out where the call stands would mean, so
//! that is what is done, once, before anything is read (`written_out`): each call in an
//! expression becomes the body, in parentheses, its formals the arguments given.  Nothing after
//! it knows a function was called — a body may read an unknown of the drawing where its call
//! may, and no instance is made.
//!
//! What writing out by hand gets wrong is a name.  A body's own names are its file's, wherever
//! it is called: where the call stands in another file, or where a nearer name hides one, it is
//! written as its file's by a name no source can spell (`#file.w`, `#file2.w`), which the
//! flattener reads in that file's numbers (`Walk::called_numbers`).  And each argument is of the
//! type its formal declares (`expr::Ast::As`).
//!
//! The walk is the object schema's (`archive::Wire::each`), which the compiler holds to every
//! field of every statement, so no place a number may be written is missed.

use crate::archive::Wire;
use crate::expr;
use crate::program::{Code, Diag, Elaborated};
use crate::syntax::{self, Component, InstVal, Instance, Name, Program, Ref, Span, Stmt, StmtKind};
use std::any::Any;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// The names function bodies read of a file, by the file whose texts they were written into.
#[derive(Clone, Debug, Default)]
pub(crate) struct Written {
    /// Written as another's name (`#file2.w`).
    aliases: BTreeMap<Option<usize>, BTreeSet<String>>,
    /// Written as they are, in the file's own top level, whose source does not spell them.
    plain: BTreeMap<Option<usize>, BTreeSet<String>>,
}

impl Written {
    /// The names written into `file`'s texts that are some file's numbers: the name, whose file's
    /// and the number's own name there.
    pub fn aliases(&self, file: Option<usize>) -> impl Iterator<Item = (&str, Option<usize>, &str)> {
        self.aliases.get(&file).into_iter().flatten()
            .filter_map(|a| of_file(a).map(|(f, x)| (a.as_str(), f, x)))
    }

    /// The names of `file`'s own numbers its top level reads through a call.
    pub fn plain(&self, file: Option<usize>) -> impl Iterator<Item = &str> {
        self.plain.get(&file).into_iter().flatten().map(String::as_str)
    }
}

/// How a number of a file is named where its own name is not enough.
const FILE: &str = "#file";

fn alias(file: Option<usize>, name: &str) -> String {
    match file {
        None => format!("{FILE}.{name}"),
        Some(k) => format!("{FILE}{k}.{name}"),
    }
}

/// The file and the number `alias` names; `None` for any other name.
pub(crate) fn of_file(name: &str) -> Option<(Option<usize>, &str)> {
    let (file, own) = name.strip_prefix(FILE)?.split_once('.')?;
    match file {
        "" => Some((None, own)),
        k => Some((Some(k.parse().ok()?), own)),
    }
}

/// `text` as a reader is shown it: an argument's type and a name's file, which no source writes,
/// taken off.
pub(crate) fn shown(text: &str) -> String {
    let text = &expr::unhomed(text);
    if !text.contains(expr::AS) && !text.contains(FILE) {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    let mut at = 0;
    for n in expr::names_in(text) {
        out.push_str(&text[at..n.lo]);
        let word = &text[n.lo..n.hi];
        if !word.starts_with(expr::AS) {
            out.push_str(of_file(word).map_or(word, |(_, own)| own));
        }
        at = n.hi;
    }
    out.push_str(&text[at..]);
    out
}

/// A function read for its calls: its body, every call in it written out, and what each formal
/// left out of a call is given.  Names in both are the function's own file's.
struct Function {
    file: Option<usize>,
    body: String,
    defaults: Vec<Option<String>>,
}

/// Where a text stands: what a name in it is read as.
#[derive(Clone, Default)]
struct Place {
    file: Option<usize>,
    /// In a definition's body, which reads only its file's constants.
    closed: bool,
    /// In a function's own body, not written into a text of the drawing yet.
    function: bool,
    /// The names nearer than the file's.
    nearer: Rc<BTreeSet<String>>,
}

struct Pass<'p> {
    p: &'p Program,
    made: BTreeMap<usize, Option<Rc<Function>>>,
    busy: BTreeSet<usize>,
    numbers: BTreeMap<Option<usize>, Rc<BTreeSet<String>>>,
    written: Written,
    diags: Vec<Diag>,
    /// The functions a call of which was refused, by the name it was called by.
    refused: BTreeSet<String>,
    /// The calls written in place as arguments that are numbers: their text, by their key.
    held: BTreeMap<String, String>,
    /// Each text written out, and the text the source has.
    quotes: BTreeMap<String, String>,
}

/// What `written_out` made: the program with no call of a function left in it, and what is wrong
/// with the functions and their calls.
pub(crate) struct Out {
    pub program: Program,
    faults: Vec<Diag>,
    refused: BTreeSet<String>,
    quotes: BTreeMap<String, String>,
}

impl Out {
    /// A message or a text as said of the source: each text written out quoted as the source has
    /// it, and no name in it the source could not write.
    fn quoted(&self, text: &str) -> String {
        let mut out = text.to_string();
        for (written, source) in &self.quotes {
            if out.contains(written.as_str()) {
                out = out.replace(written.as_str(), source);
            }
        }
        shown(&out)
    }

    /// What the elaboration of `program` made, as made of `source`: with the faults found here,
    /// without what only follows from them, and saying what the source says.
    pub fn of(self, source: &Program, mut e: Elaborated) -> Elaborated {
        let follows = |d: &Diag| self.refused.iter()
            .any(|f| d.message.contains(&format!("unknown function `{f}`")));
        let said = std::mem::take(&mut e.diags);
        e.diags = self.faults.clone();
        e.diags.extend(said.into_iter().filter(|d| !follows(d)).map(|mut d| {
            d.message = self.quoted(&d.message);
            d
        }));
        for c in &mut e.value_claims {
            c.text = self.quoted(&c.text);
        }
        for c in &mut e.measured_claims {
            c.text = self.quoted(&c.text);
        }
        for c in &mut e.face_claims {
            c.text = self.quoted(&c.text);
        }
        e.program = source.clone();
        e
    }
}

/// Whether component `name`, called from `file`, is a function of numbers.
fn function(p: &Program, name: &str, file: Option<usize>) -> Option<usize> {
    p.resolve_component(name, file).ok().filter(|&k| p.components[k].number.is_some())
}

/// `p` with every call of a function of numbers written out; `None` where it defines none.
pub(crate) fn written_out(p: &Program) -> Option<Out> {
    if p.components.iter().all(|c| c.number.is_none()) {
        return None;
    }
    let mut pass = Pass {
        p,
        made: BTreeMap::new(),
        busy: BTreeSet::new(),
        numbers: BTreeMap::new(),
        written: Written::default(),
        diags: Vec::new(),
        refused: BTreeSet::new(),
        held: BTreeMap::new(),
        quotes: BTreeMap::new(),
    };
    // each definition judged, called or not
    for k in (0..p.components.len()).filter(|&k| p.components[k].number.is_some()) {
        pass.made(k);
    }
    let mut q = p.clone();
    for c in &mut q.components {
        pass.hold(&mut c.body, c.module);
    }
    for (k, m) in q.modules.iter_mut().enumerate() {
        pass.hold(&mut m.root.body, Some(k));
    }
    for w in &mut q.words {
        pass.hold(&mut w.body, w.module);
    }
    let root = q.components.len().saturating_sub(1);
    for (k, c) in q.components.iter_mut().enumerate() {
        match k == root {
            true => pass.top(&mut c.body, None),
            false if c.number.is_none() => pass.definition(c),
            false => {}
        }
    }
    for (k, m) in q.modules.iter_mut().enumerate() {
        pass.top(&mut m.root.body, Some(k));
    }
    for w in &mut q.words {
        let mut nearer = bound(&mut w.body);
        nearer.extend(w.operands.iter().chain(&w.params).map(|n| n.text.clone()));
        let place = Place { file: w.module, closed: true, nearer: Rc::new(nearer),
                            ..Place::default() };
        pass.rewrite(&mut w.body, w.span, &place);
    }
    for i in &mut q.interfaces {
        let place = Place { file: i.module, closed: true, ..Place::default() };
        pass.rewrite(&mut i.members, i.span, &place);
    }
    q.written = pass.written;
    Some(Out { program: q, faults: pass.diags, refused: pass.refused, quotes: pass.quotes })
}

/// The names a piece of syntax may bind: each written in it but as a reference's.
fn bound(x: &mut (impl Wire + 'static)) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let mut read = 0;
    x.each(&mut |any: &mut dyn Any| {
        if let Some(r) = any.downcast_ref::<Ref>() {
            // the names of the reference itself come next
            read = 1 + r.path.iter().filter(|s| matches!(s, syntax::Seg::Field(_))).count();
        } else if let Some(n) = any.downcast_ref::<Name>() {
            if read > 0 {
                read -= 1;
            } else {
                out.insert(n.text.clone());
            }
        }
    });
    out
}

/// What a name is within: `dims` of `dims.w`.
fn head(name: &str) -> &str {
    name.split('.').next().unwrap_or(name)
}

/// The words of a condition, which name nothing.
fn joins(word: &str) -> bool {
    matches!(word, "and" | "or" | "not" | "in" | "meets" | "parallel" | "perpendicular")
}

impl Pass<'_> {
    fn fault(&mut self, code: Code, span: Span, message: String) {
        Diag::once(&mut self.diags, code, span, message);
    }

    /// The numbers of a file a body of it may read by name.
    fn numbers(&mut self, file: Option<usize>) -> Rc<BTreeSet<String>> {
        let p = self.p;
        self.numbers.entry(file).or_insert_with(|| {
            let mut out = crate::flatten::file_number_names(p, file);
            let root = match file {
                None => p.root(),
                Some(k) => &p.modules[k].root,
            };
            for st in &root.body {
                match &st.kind {
                    // what runs is no number: it is read where it runs
                    StmtKind::Param(d) if d.over().is_some() => { out.remove(&d.name.text); }
                    // an instance's numbers are its file's (`ball.r`)
                    StmtKind::Instance(i) => { out.insert(i.name.text.clone()); }
                    _ => {}
                }
            }
            Rc::new(out)
        }).clone()
    }

    /// Function `k`, read once; `None`, said, for one that is wrong.
    fn made(&mut self, k: usize) -> Option<Rc<Function>> {
        if let Some(f) = self.made.get(&k) {
            return f.clone();
        }
        let p = self.p;
        let c = &p.components[k];
        let name = c.name.as_ref()?;
        if !self.busy.insert(k) {
            self.fault(Code::E041, name.span, format!("`{}` is defined in terms of itself",
                                                      name.text));
            return None;
        }
        // each is read within the one that calls it, on the stack, and written within it in
        // brackets: a chain longer than an expression nests is none, and is not followed (#1987)
        if self.busy.len() > expr::MAX_DEPTH {
            self.busy.remove(&k);
            self.fault(Code::E103, name.span, format!(
                "`{}` is called more than {} functions deep, each by the next: give a part of it \
                 a name", name.text, expr::MAX_DEPTH));
            return None;
        }
        let f = self.read_function(c, name).map(Rc::new);
        self.busy.remove(&k);
        self.made.insert(k, f.clone());
        f
    }

    fn read_function(&mut self, c: &Component, name: &Name) -> Option<Function> {
        let (text, span) = c.number.as_ref()?;
        let said = self.diags.len();
        if let Some(what) = own_word(&name.text) {
            self.fault(Code::E071, name.span, format!(
                "`{}` is {what}, and no function may be defined as it", name.text));
        }
        if c.formals.is_empty() {
            self.fault(Code::E103, name.span, format!(
                "`{}` is given no number, so it is one: `{} := …`", name.text, name.text));
        }
        let mut formals = BTreeSet::new();
        for f in &c.formals {
            if !f.ty.number() {
                self.fault(Code::E040, f.span, format!(
                    "`{}` is no number, and `{}` is a function of numbers: a component that \
                     takes geometry has a body, `component {}(…) {{ … }}`",
                    f.name.text, name.text, name.text));
            }
            if let Some(what) = own_word(&f.name.text) {
                self.fault(Code::E071, f.name.span, format!(
                    "`{}` is {what}, and an expression reads that by the name", f.name.text));
            }
            if !formals.insert(f.name.text.clone()) {
                self.fault(Code::E001, f.name.span, format!("`{}` names two of `{}`'s numbers",
                                                            f.name.text, name.text));
            }
        }
        // a name nothing of the file is, said here and not at each call
        let numbers = self.numbers(c.module);
        let root = match c.module {
            None => self.p.root(),
            Some(m) => &self.p.modules[m].root,
        };
        let drawn: BTreeSet<&str> =
            root.body.iter().filter_map(|st| st.kind.bound_name()).map(|n| n.text.as_str())
                .collect();
        for n in expr::names_in(text) {
            let word = &text[n.lo..n.hi];
            let at = Span::new(span.lo as usize + n.lo, span.lo as usize + n.hi);
            if n.call.is_some() || formals.contains(head(word)) || own_word(word).is_some() {
                continue;
            }
            let known = crate::flatten::among(&numbers, word) || drawn.contains(head(word))
                || joins(word) || text[n.hi..].trim_start().starts_with(':');
            if !known {
                self.fault(Code::E101, at, format!(
                    "`{word}` is neither given to `{}` nor a number of its file", name.text));
            }
        }
        let place = Place { file: c.module, closed: true, function: true,
                            nearer: Rc::new(formals) };
        let body = self.text(text, *span, &place).unwrap_or_else(|| text.clone());
        let mut defaults = Vec::new();
        for f in &c.formals {
            defaults.push(f.default.as_ref().map(|(t, at)| {
                self.text(t, *at, &Place { nearer: Rc::default(), ..place.clone() })
                    .unwrap_or_else(|| t.clone())
            }));
        }
        if self.diags.len() == said && !self.calls_left(&body, c.module) {
            // read as an expression, whatever its numbers are: one that is none is said here
            if let Err(e) = expr::parse_in(&body, crate::units::Units::default()) {
                self.fault(Code::E103, *span, format!("`{}`: {}", name.text, shown(&e)));
            }
        }
        (self.diags.len() == said).then_some(Function { file: c.module, body, defaults })
    }

    /// Whether a text still calls a function: one refused where it was called.
    fn calls_left(&self, text: &str, file: Option<usize>) -> bool {
        expr::names_in(text).iter()
            .any(|n| n.call.is_some() && function(self.p, &text[n.lo..n.hi], file).is_some())
    }

    /// The calls of functions `body` writes in place as arguments (`#i…`), and the ones named
    /// (`x := inv(a)`), whose texts are read back from the source: a call there is parsed as an
    /// instance's before what it names is known.
    fn hold(&mut self, body: &mut Vec<Stmt>, file: Option<usize>) {
        let (p, held) = (self.p, &mut self.held);
        body.each(&mut |any: &mut dyn Any| {
            let Some(st) = any.downcast_ref::<Stmt>() else { return };
            let StmtKind::Instance(i) = &st.kind else { return };
            if matches!(st.chained, syntax::Chained::InPlace(_))
                && function(p, &i.component.text, file).is_some()
            {
                let text = p.homes.wrap(file, i.span, &call_text(p, i));
                held.insert(i.name.text.clone(), text);
            }
        });
    }

    /// A definition's own texts: its formals' defaults and its body.
    fn definition(&mut self, c: &mut Component) {
        let mut nearer = bound(&mut c.body);
        nearer.extend(c.formals.iter().map(|f| f.name.text.clone()));
        if let Some(set) = &mut c.set {
            nearer.extend(bound(set));
        }
        let place = Place { file: c.module, closed: true, nearer: Rc::new(nearer),
                            ..Place::default() };
        self.rewrite(&mut c.formals, c.span, &place);
        self.rewrite(&mut c.body, c.span, &place);
        self.rewrite(&mut c.set, c.span, &place);
    }

    /// A file's top level, each statement over the names it binds within itself.
    fn top(&mut self, body: &mut Vec<Stmt>, file: Option<usize>) {
        for st in body.iter_mut() {
            let nearer = match &st.kind {
                // these write numbers where the file's names are all there are
                StmtKind::Param(_) | StmtKind::Group(_) | StmtKind::Instance(_)
                | StmtKind::Unit(_) | StmtKind::Scenario(_) | StmtKind::Beam(_)
                | StmtKind::ValueClaim(_) => BTreeSet::new(),
                kind => {
                    let own = kind.bound_name().map(|n| n.text.clone());
                    let mut names = bound(st);
                    if let Some(own) = own {
                        names.remove(&own);
                    }
                    names
                }
            };
            let place = Place { file, nearer: Rc::new(nearer), ..Place::default() };
            let span = st.span;
            self.rewrite(st, span, &place);
        }
        self.drop_held(body);
    }

    fn drop_held(&self, body: &mut Vec<Stmt>) {
        body.retain(|st| !matches!(&st.kind, StmtKind::Instance(i)
                                   if self.held.contains_key(&i.name.text)));
    }

    /// Every number written in `x`, with its calls written out.
    fn rewrite(&mut self, x: &mut (impl Wire + 'static), span: Span, place: &Place) {
        let mut at = span;
        x.each(&mut |any: &mut dyn Any| {
            if let Some(body) = any.downcast_mut::<Vec<Stmt>>() {
                self.drop_held(body);
            } else if let Some(st) = any.downcast_mut::<Stmt>() {
                at = st.span;
                self.named(st, place);
            } else if let Some(v) = any.downcast_mut::<InstVal>() {
                if let InstVal::Ref(r) = v {
                    if let Some(text) = self.held.get(&r.root.text).filter(|_| r.path.is_empty()) {
                        *v = InstVal::Expr(text.clone());
                    }
                }
            } else if let Some(r) = any.downcast_ref::<Ref>() {
                if let Some(call) = self.held.get(&r.root.text) {
                    let message = format!("`{call}` is a number, and this reads geometry");
                    self.fault(Code::E103, r.span, message);
                }
            } else if let Some(i) = any.downcast_ref::<Instance>() {
                if function(self.p, &i.component.text, place.file).is_some()
                    && !self.held.contains_key(&i.name.text)
                {
                    self.fault(Code::E103, i.span, no_instance(i));
                }
            } else if let Some(m) = any.downcast_ref::<syntax::Measuring>() {
                if let syntax::Measuring::Call(f, _) = m {
                    if function(self.p, &f.text, place.file).is_some() {
                        self.refused.insert(f.text.clone());
                        self.fault(Code::E103, f.span, format!(
                            "`{}` is a function of numbers, and it is given a measurement here",
                            f.text));
                    }
                }
            } else if let Some(text) = any.downcast_mut::<String>() {
                if let Some(t) = self.text(text, at, place) {
                    self.quotes.insert(t.clone(), std::mem::replace(text, t));
                }
            }
        });
    }

    /// `x := inv(20deg)`, read as an instance until what it calls is known: a number so named.
    fn named(&mut self, st: &mut Stmt, place: &Place) {
        let StmtKind::Instance(i) = &st.kind else { return };
        if function(self.p, &i.component.text, place.file).is_none()
            || self.held.contains_key(&i.name.text)
        {
            return;
        }
        // a call standing as a statement names nothing (`#i…`), and no number does
        let bare = syntax::hidden(&i.name.text);
        if bare || i.membership.plane().is_some() || i.mirror.is_some() || !i.class.0.is_empty()
            || i.annotations.private
        {
            self.fault(Code::E103, i.span, no_instance(i));
        }
        let text = call_text(self.p, i);
        let lo = i.component.span.lo as usize;
        let span = Span::new(lo, lo + text.len());
        let text = self.p.homes.wrap(place.file, i.span, &text);
        st.kind = StmtKind::Param(syntax::ParamDecl { name: i.name.clone(), text, span,
                                                      input: None });
    }

    /// `text` with its calls written out; `None` where it makes none.
    fn text(&mut self, text: &str, at: Span, place: &Place) -> Option<String> {
        if !text.contains('(') {
            return None;
        }
        let mut out = String::new();
        let mut done = 0;
        for n in expr::names_in(text) {
            let Some(open) = n.call.filter(|_| n.lo >= done) else { continue };
            let word = &text[n.lo..n.hi];
            if own_word(word).is_some() {
                continue;
            }
            let Some(k) = function(self.p, word, place.file) else { continue };
            let Some((close, commas)) = expr::call_ends(text, open) else { continue };
            let mut cuts = vec![open];
            cuts.extend(commas);
            cuts.push(close);
            let args: Vec<&str> = cuts.windows(2).map(|w| text[w[0] + 1..w[1]].trim()).collect();
            let args = if args == [""] { Vec::new() } else { args };
            let call = &text[n.lo..=close];
            let Some(written) = self.call(k, word, &args, self.within(at, call), place) else {
                self.refused.insert(word.to_string());
                continue;
            };
            out.push_str(&text[done..n.lo]);
            out.push_str(&written);
            done = close + 1;
        }
        if done == 0 {
            return None;
        }
        out.push_str(&text[done..]);
        Some(out)
    }

    /// Where `call` stands in the source at `at`, or `at` whole.
    fn within(&self, at: Span, call: &str) -> Span {
        let found = self.p.span_text(at).and_then(|t| t.find(call));
        found.map_or(at, |k| Span::new(at.lo as usize + k, at.lo as usize + k + call.len()))
    }

    /// One call, written out: the function's body over its arguments.
    fn call(&mut self, k: usize, called: &str, args: &[&str], at: Span, place: &Place)
        -> Option<String> {
        let p = self.p;
        let formals = &p.components[k].formals;
        let f = self.made(k)?;
        let said = self.diags.len();
        let mut given: Vec<Option<String>> = vec![None; formals.len()];
        let mut labelled = false;
        for (i, arg) in args.iter().enumerate() {
            let label = arg.split_once(':').filter(|(l, _)| syntax::is_name(l.trim()));
            let (slot, value) = match label {
                Some((l, v)) => {
                    labelled = true;
                    (formals.iter().position(|f| f.name.text == l.trim()), v.trim())
                }
                None if labelled => {
                    self.fault(Code::E004, at, format!(
                        "`{called}`: a number after a labelled one carries a label too (§4.1)"));
                    continue;
                }
                None => ((i < formals.len()).then_some(i), *arg),
            };
            let Some(slot) = slot else {
                self.fault(Code::E103, at, match label {
                    Some((l, _)) => format!("`{called}` takes no `{}`", l.trim()),
                    None => format!("`{called}` takes {} number(s), and is given {}",
                                    formals.len(), args.len()),
                });
                continue;
            };
            if given[slot].is_some() {
                self.fault(Code::E103, at, format!("argument `{}` is given twice",
                                                   formals[slot].name.text));
                continue;
            }
            if value.is_empty() {
                self.fault(Code::E103, at, format!("`{called}` is given nothing for `{}`",
                                                   formals[slot].name.text));
                continue;
            }
            // what is given is said where the call is, and the body it goes into in its own file
            let value = self.text(value, at, place).unwrap_or_else(|| value.to_string());
            given[slot] = Some(p.homes.wrap(place.file, at, &value));
        }
        let none = BTreeMap::new();
        for (slot, formal) in formals.iter().enumerate() {
            if given[slot].is_some() || self.diags.len() > said {
                continue;
            }
            match &f.defaults[slot] {
                Some(d) => given[slot] = self.land(&f, d, &none, called, at, place),
                None => self.fault(Code::E103, at, format!("`{called}` is given no `{}`",
                                                           formal.name.text)),
            }
        }
        if self.diags.len() > said {
            return None;
        }
        // each held to its formal's type, as a component's argument is
        let given: BTreeMap<&str, String> = formals.iter().zip(given).filter_map(|(f, text)| {
            let ty = f.ty.word()?;
            Some((f.name.text.as_str(), format!("{}{ty}.{called}.{}({})", expr::AS, f.name.text,
                                                text?)))
        }).collect();
        let written = self.land(&f, &f.body, &given, called, at, place)?;
        if written.len() + 2 > expr::MAX_WRITTEN {
            self.fault(Code::E104, at, format!(
                "`{called}` written out is longer than {} characters: give a part of it a name",
                expr::MAX_WRITTEN));
            return None;
        }
        Some(format!("({written})"))
    }

    /// A text of function `f` written where its call stands: the formals as `given`, and each
    /// other name still the one it was in `f`'s file.
    fn land(&mut self, f: &Function, text: &str, given: &BTreeMap<&str, String>, called: &str,
            at: Span, place: &Place) -> Option<String> {
        let mut out = String::with_capacity(text.len());
        let mut done = 0;
        // the end of a measurement whose arguments are being read, names of geometry
        let mut measured = 0;
        for n in expr::names_in(text) {
            let word = &text[n.lo..n.hi];
            if n.lo >= measured {
                if let Some(value) = given.get(word) {
                    out.push_str(&text[done..n.lo]);
                    out.push_str(value);
                    done = n.hi;
                    continue;
                }
                if let Some(open) = n.call {
                    if expr::MEASURES.iter().any(|m| m.0 == word) {
                        measured = expr::call_ends(text, open)
                            .map_or(text.len(), |(close, _)| close);
                    }
                    continue;
                }
                if own_word(word).is_some() {
                    continue;
                }
            } else if given.contains_key(head(word)) {
                self.fault(Code::E103, at, format!(
                    "`{called}` measures `{word}`, a number it is given"));
                return None;
            }
            // whose it is: a function's own file's, or the one a call in it already said
            let (file, own) = of_file(word).unwrap_or((f.file, word));
            let number = n.lo >= measured && {
                let numbers = self.numbers(file);
                crate::flatten::among(&numbers, own)
            };
            if !number && joins(word) {
                continue;
            }
            let nearer = place.nearer.contains(head(own));
            if file == place.file && !nearer {
                // at the top of its own file a name is what it was, geometry too; in a
                // definition, what a definition may read of its file
                if !place.closed && number {
                    self.written.plain.entry(file).or_default().insert(own.to_string());
                }
                if place.closed && !place.function && !number {
                    self.geometry(called, word, at);
                    return None;
                }
                out.push_str(&text[done..n.lo]);
                out.push_str(own);
                done = n.hi;
                continue;
            }
            if !number {
                self.geometry(called, word, at);
                return None;
            }
            let name = alias(file, own);
            self.reads(&name, place);
            out.push_str(&text[done..n.lo]);
            out.push_str(&name);
            done = n.hi;
        }
        out.push_str(&text[done..]);
        Some(out)
    }

    fn geometry(&mut self, called: &str, word: &str, at: Span) {
        self.fault(Code::E103, at, format!(
            "`{called}` reads `{word}` of its own file's drawing, which is out of reach here: \
             give it the number"));
    }

    /// Another name for a number, read in a text at `place`: recorded once it is the drawing's.
    fn reads(&mut self, name: &str, place: &Place) {
        if !place.function {
            self.written.aliases.entry(place.file).or_default().insert(name.to_string());
        }
    }
}

/// What the expression language keeps a name for: a constant, a function, a measurement or `if`.
fn own_word(word: &str) -> Option<&'static str> {
    expr::builtin(word)
        .or_else(|| expr::MEASURES.iter().any(|m| m.0 == word).then_some("a measurement"))
        .or_else(|| (word == "if").then_some("a choice between numbers"))
}

/// A call as its source writes it.
fn call_text(p: &Program, i: &Instance) -> String {
    let span = Span::new(i.component.span.lo as usize, i.span.hi as usize);
    let text = p.span_text(span).unwrap_or_default();
    let end = text.find('(').and_then(|open| expr::call_ends(text, open));
    end.map_or(text, |(close, _)| &text[..=close]).to_string()
}

fn no_instance(i: &Instance) -> String {
    format!("`{}` is a function of numbers: a call of it is a number, which stands in an \
             expression or is named, `x := {}(…)`, and there is no instance to draw or follow",
            i.component.text, i.component.text)
}
