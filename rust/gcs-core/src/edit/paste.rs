//! **Copy and paste of traced curves.**  A curve a component traces is a statement calling that
//! component, so what is copied is the figure and, beside it, the text of the definitions the
//! curve is written over (`Clip::source`, a document of definitions and nothing drawn).  A paste
//! writes into the document the definitions it lacks and then the figure, as `reconcile` writes
//! any new geometry, and is held to the figure that was copied: a text is read again where it
//! lands (never converted), so a curve that does not come out as it was is refused.

use super::component::{definition_at, Values};
use super::*;
use crate::expr::Aff;
use crate::graft;
use crate::model::{CurveDef, Home};
use crate::syntax::{name_uses, names_bound, slots};
use crate::units::{Dim, Units};
use std::collections::{BTreeMap, BTreeSet};

/// What a copy puts on the clipboard.
#[derive(Clone, Debug)]
pub struct Clip {
    /// The figure, as a sketch of its own.
    pub sketch: Sketch,
    /// The definitions its traced curves are written over, as a document; empty where it has no
    /// traced curve.
    pub source: String,
    /// The curves picked that no statement can say apart from the drawing they are of — a free
    /// curve, an envelope, a point followed as the drawing runs — left out of the copy.
    pub left: usize,
}

/// One definition a document writes: what it is called, where, and the names in its text that
/// are its own and not the file's.
struct Definition {
    name: String,
    span: Span,
    own: BTreeSet<String>,
}

/// The document's own definitions: its components, relation words, interfaces and top-level
/// numbers, groups and sets, in the order it writes them.
fn definitions(prog: &Program) -> Vec<Definition> {
    let text = prog.text();
    let mut out = Vec::new();
    let mut add = |name: &str, span: Span, formals: Vec<&syntax::Name>| {
        let mut own = names_bound(span.slice(text));
        own.extend(formals.iter().map(|n| n.text.clone()));
        own.remove(name);
        out.push(Definition { name: name.to_string(), span, own });
    };
    for c in prog.components.iter().filter(|c| c.module.is_none()) {
        if let Some(n) = &c.name {
            add(&n.text, c.span, c.formals.iter().map(|f| &f.name).collect());
        }
    }
    for w in prog.words.iter().filter(|w| w.module.is_none()) {
        add(&w.word.text, w.span, w.operands.iter().chain(&w.params).collect());
    }
    for i in prog.interfaces.iter().filter(|i| i.module.is_none()) {
        add(&i.name.text, i.span, i.members.iter().map(|f| &f.name).collect());
    }
    for st in &prog.root().body {
        if let (StmtKind::Param(_) | StmtKind::Group(_) | StmtKind::Set(_), Some(n))
            = (&st.kind, st.kind.bound_name())
        {
            if n.span.lo >= st.span.lo && st.span.hi as usize <= text.len() {
                add(&n.text, st.span, Vec::new());
            }
        }
    }
    out.sort_by_key(|d| d.span.lo);
    out
}

/// The selection as a clipboard: `graft::copy`, each traced curve in it standing alone — every
/// number it was drawn at written as the number it is — with the definitions it calls.
pub fn copy(e: &Elaborated, sk: &Sketch, entities: &[EntRef]) -> Clip {
    let picked = |r: &EntRef| r.kind == EntKind::Curve;
    let (kept, left): (Vec<EntRef>, Vec<EntRef>) = entities.iter()
        .partition(|r| !picked(r) || alone(sk, r.i()).is_some());
    let (mut sketch, went) = graft::copied(sk, &kept);
    let mut called = BTreeSet::new();
    let mut lost = left.len();
    let mut gone = Vec::new();
    for &(from, to) in went.pairs().iter().filter(|(from, _)| picked(from)) {
        // one an edge of what was picked is a stretch of comes with it, as it always has
        let Some((def, values, home)) = alone(sk, from.i()) else { continue };
        let at = sketch.curve_defs.iter().position(|d| d.name == def.name).unwrap_or_else(|| {
            sketch.curve_defs.push(def.clone());
            sketch.curve_defs.len() - 1
        });
        let cv = &mut sketch.curves[to.i()];
        (cv.def, cv.values, cv.home) = (at as u32, values, home);
        cv.unknowns.clear();
        cv.pose.clear();
        // written in place it starts from the component's own seeds, and a drawn one from its
        // pose: another assembly of the same mechanism is another curve
        if same(sk, from.i(), &sketch, to.i(), 1.0, (0.0, 0.0)) {
            called.insert(def.component);
        } else {
            gone.push(to);
            lost += 1;
        }
    }
    if !gone.is_empty() {
        sketch = graft::without(&sketch, &gone, &[]);
    }
    let source = if called.is_empty() { String::new() } else { source(&e.program, sk, &called) };
    Clip { sketch, source, left: lost }
}

/// A traced curve as a call written in place would make it: the numbers it leaves to the drawing
/// (`leg.h`) and the place it is drawn at given as they stand.  `None` for any other curve.
fn alone(sk: &Sketch, i: usize) -> Option<(CurveDef, Vec<f64>, Home)> {
    let cv = &sk.curves[i];
    let mut def = sk.curve_defs[cv.def as usize].clone();
    let free = |n: &String| sk.free_vars.get(n).map(|&p| sk.params[p as usize].value);
    let mut values = cv.unknowns.iter().map(free).collect::<Option<Vec<f64>>>()?;
    values.extend(&cv.values);
    if !matches!(def.body, crate::model::CurveBody::Exprs { .. } | crate::model::CurveBody::Trace(_))
        || def.component.is_empty() || def.home || cv.trim.is_some() || cv.extrusion
    {
        return None;
    }
    // the columns stand before the values in the variable table, so the body reads as it did
    def.name = def.renamed(&def.component, &[]);
    let columns = std::mem::take(&mut def.columns);
    def.values.splice(0..0, columns);
    Some((def, values, Home::At(sk.curve_home(i))))
}

/// Whether curve `i` of `a`, its lengths `k` times as long and moved `by`, is curve `j` of `b`:
/// read at stations along both.  A coordinate the curve writes over no point of its own
/// (`y: u / 2`) is the drawing's, and is where it was.
fn same(a: &Sketch, i: usize, b: &Sketch, j: usize, k: f64, by: (f64, f64)) -> bool {
    const STATIONS: usize = 24;
    let read = |sk: &Sketch, c: usize| -> [Vec<f64>; 2] {
        let (from, to) = sk.curve_domain(c);
        (0..=STATIONS)
            .map(|s| sk.curve_point(c, from + (to - from) * s as f64 / STATIONS as f64)).unzip()
            .into()
    };
    let (p, q) = (read(a, i).map(|c| c.into_iter().map(|v| v * k).collect::<Vec<f64>>()),
                  read(b, j));
    let far = p.iter().flat_map(|c| c.iter().map(move |v| (v - c[0]).abs())).fold(0.0, f64::max);
    // the seeds a figure is written with are rounded, by far less than this
    let tol = 1e-3 * f64::max(far, f64::MIN_POSITIVE);
    p.iter().zip(&q).zip([by.0, by.1]).all(|((m, n), by)| [by, 0.0].iter()
        .any(|by| m.iter().zip(n).all(|(u, v)| (u + by - v).abs() <= tol)))
}

/// The document of definitions the components `called` are written over: theirs and each one
/// theirs read, with the `use` of every module any of them names.
fn source(prog: &Program, sk: &Sketch, called: &BTreeSet<String>) -> String {
    let text = prog.text();
    let defs = definitions(prog);
    let mut uses: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    let mut taken: BTreeSet<usize> = BTreeSet::new();
    let mut todo: Vec<usize> = Vec::new();
    for id in called {
        match (id.rsplit_once('.'), defs.iter().position(|d| d.name == *id)) {
            (Some((module, _)), _) => { uses.entry(module).or_default(); }
            (None, Some(k)) => todo.push(k),
            (None, None) => {}
        }
    }
    while let Some(k) = todo.pop() {
        if !taken.insert(k) {
            continue;
        }
        let d = &defs[k];
        for u in name_uses(d.span.slice(text)) {
            let root = &u.parts[0].0;
            if d.own.contains(root) {
                continue;
            }
            todo.extend(defs.iter().enumerate().filter(|(_, o)| o.name == *root).map(|(i, _)| i));
            let path = u.parts.iter().map(|p| p.0.as_str()).collect::<Vec<_>>().join(".");
            for m in &prog.uses {
                if path.starts_with(&m.name) && path[m.name.len()..].starts_with('.') {
                    uses.entry(&m.name).or_default();
                }
                if let Some(n) = m.names.iter().find(|n| n.text == *root) {
                    uses.entry(&m.name).or_default().insert(&n.text);
                }
            }
        }
    }
    let mut out = String::new();
    if let Some(unit) = sk.units.stated() {
        out.push_str(&format!("unit {unit}\n"));
    }
    for (module, names) in uses {
        out.push_str(&format!("use {module}"));
        if !names.is_empty() {
            out.push_str(&format!(" ({})", names.into_iter().collect::<Vec<_>>().join(", ")));
        }
        out.push('\n');
    }
    for k in taken {
        out.push_str(defs[k].span.slice(text).trim_end());
        out.push_str("\n\n");
    }
    out.truncate(out.trim_end().len());
    out.push('\n');
    out
}

/// **Paste a clipboard with traced curves in it**, moved by `(dx, dy)`: the definitions the
/// document lacks written into it, then the figure.  A definition it has already, word for word,
/// is the one called; one whose name it uses for something else comes under a fresh name.  The
/// edit's `names` are the pasted entities'.  `units` are the document's, whose sketch the page
/// may have taken out of `e`.
pub fn paste(e: &Elaborated, units: Units, clip: &Clip, dx: f64, dy: f64) -> Edit {
    Edit::refused_or(&e.program, pasted(e, units, clip, dx, dy))
}

fn pasted(e: &Elaborated, to: Units, clip: &Clip, dx: f64, dy: f64) -> Result<Edit, String> {
    let from = clip.sketch.units;
    let edit = written(e, clip, &clip.source, dx, dy);
    if edit.is_ok() || from.mm_per() == to.mm_per() {
        return edit;
    }
    let said = stated(e, clip);
    written(e, clip, &said, dx, dy).map_err(|why| format!(
        "{why} (what the curve is traced by was written in {} and is read here in {}: give its \
         numbers their units)", from.name(), to.name()))
}

/// The clip's definitions with each length they write as a bare number given the unit it was read
/// in: an expression that is a plain number (`5`, `2 * 1.5`, and not `t / 2` over a length `t`),
/// where every expression still comes to what it may (`Read::may_be`) and, in a document of the
/// clip's own unit, the figure stands and is the same.  What an angle or a ratio may not be is
/// asked here, before the copy is elaborated: a traced body's check says nothing of what takes a
/// value to say (`t ^ n`), and refuses the document, not the one number.
fn stated(e: &Elaborated, clip: &Clip) -> String {
    /// Past this many plain numbers the text is a table, and is left as it is.
    const TRIED: usize = 64;
    let units = clip.sketch.units;
    let source = clip.source.as_str();
    let home = units.stated().map_or(String::new(), |u| format!("unit {u}\n")) + "use std\n";
    let (Ok(home), Ok(prog)) = (read(&home, &e.program), read(source, &e.program)) else {
        return source.to_string();
    };
    let home = crate::program::elaborate(&home);
    let mut as_read = expressions(&prog, units);
    let plain: Vec<Span> = as_read.iter().flat_map(|r| r.plain.iter().copied()).collect();
    if !home.ok() || plain.len() > TRIED {
        return source.to_string();
    }
    let mut said: Vec<Splice> = Vec::new();
    let mut end = 0;
    for at in plain {
        // within one that has its unit
        if at.lo < end {
            continue;
        }
        let text = at.slice(source);
        let with = match crate::expr::literal(text) {
            Some(_) => format!("{text}{}", units.name()),
            None => format!("({text}) * 1{}", units.name()),
        };
        let mut tried = said.clone();
        tried.push(Splice { at, with });
        let text = splice(source, tried.clone());
        let Ok(prog) = read(&text, &e.program) else { continue };
        let now = expressions(&prog, units);
        if now.len() == as_read.len() && now.iter().zip(&as_read).all(|(n, was)| n.may_be(was))
            && written(&home, clip, &text, 0.0, 0.0).is_ok()
        {
            (said, as_read) = (tried, now);
            end = at.hi;
        }
    }
    splice(source, said)
}

/// An outermost expression of a definition: what it comes to, whether it is an angle's, and
/// where in it a plain number is written, an outer one before those within it.
struct Read {
    dim: Dim,
    angle: bool,
    plain: Vec<Span>,
}

impl Read {
    /// Whether an expression that came to `was` may come to this once a number in it is a
    /// length: what it was, or a length where one is not an angle.
    fn may_be(&self, was: &Read) -> bool {
        self.dim == was.dim || self.dim == Dim::LENGTH && !self.angle
    }
}

/// The expressions of `prog`'s definitions.
fn expressions(prog: &Program, units: Units) -> Vec<Read> {
    let text = prog.text();
    let values = Values::new(prog, units);
    let mut out: Vec<Read> = Vec::new();
    for d in definitions(prog) {
        let body = d.span.slice(text);
        let mut env: BTreeMap<String, Aff> = values.dims()
            .filter(|(n, _)| !d.own.contains(*n))
            .map(|(n, dim)| (n.to_string(), Aff::of_dim(1.0, dim))).collect();
        let formals = prog.components.iter().filter(|c| c.span == d.span).flat_map(|c| &c.formals);
        env.extend(formals.map(|f| (f.name.text.clone(), Aff::of_dim(1.0, f.ty.dim()))));
        // a coordinate or a radius of what it draws or is written over
        env.extend(body.split(|c: char| !(c.is_alphanumeric() || c == '_' || c == '.'))
            .filter(|w| [".x", ".y", ".r"].iter().any(|own| w.ends_with(own)))
            .map(|w| (w.to_string(), Aff::of_dim(1.0, Dim::LENGTH))));
        let mut end = 0;
        for s in slots(body) {
            let at = Span::new((d.span.lo + s.at.lo) as usize, (d.span.lo + s.at.hi) as usize);
            let Ok(v) = crate::flatten::value_minted(at.slice(text), &env, units, "") else {
                continue;
            };
            if at.lo >= end {
                end = at.hi;
                let angle = s.word.as_deref() == Some("angle");
                out.push(Read { dim: v.dim, angle, plain: Vec::new() });
            }
            if s.number && v.dim == Dim::SCALAR {
                out.last_mut().expect("the one it is within").plain.push(at);
            }
        }
    }
    out
}

/// `text` parsed and linked as `like` is, or its first error.
fn read(text: &str, like: &Program) -> Result<Program, String> {
    let (mut p, errs) = syntax::parse(text);
    if let Some(err) = errs.first() {
        return Err(err.message.clone());
    }
    crate::modules::relink(&mut p, like);
    Ok(p)
}

/// The document with the figure in it, its curves over the definitions of `source`.
fn written(e: &Elaborated, clip: &Clip, source: &str, dx: f64, dy: f64) -> Result<Edit, String> {
    let had: BTreeSet<String> = e.errors().map(|d| d.message.clone()).collect();
    let sound = |x: &Elaborated| {
        let new = x.errors().find(|d| !had.contains(&d.message));
        new.map_or(Ok(()), |d| Err(d.message.clone()))
    };
    let (prog, renamed) = defined(&e.program, &read(source, &e.program)?)?;
    let mut doc = crate::program::elaborate(&prog);
    sound(&doc)?;
    let mut figure = clip.sketch.clone();
    for d in &mut figure.curve_defs {
        if let Some(n) = renamed.get(&d.component) {
            d.name = d.renamed(n, &d.columns);
            d.component = n.clone();
        }
    }
    let (from, to) = (figure.units, doc.sketch.units);
    if from.mm_per() != to.mm_per() {
        convert(&mut figure, &prog, from, to);
    }
    let mut sk = doc.sketch.clone();
    let made: Vec<EntRef> = graft::paste(&mut sk, &figure, dx, dy).into_iter()
        .filter(|r| r.kind == EntKind::Curve).collect();
    if made.len() != figure.curves.len() {
        return Err("a curve on the clipboard is written over what is not there".into());
    }
    let edit = reconcile(&mut doc, &sk);
    if let Some(why) = edit.refused {
        return Err(why);
    }
    let after = crate::program::elaborate(&read(&edit.text, &prog)?);
    sound(&after)?;
    for (i, r) in made.iter().enumerate() {
        let name = doc.map.name_of(*r).ok_or("a curve on the clipboard has no statement")?;
        let there = after.map.ent_named(name).filter(|r| r.kind == EntKind::Curve);
        if !there.is_some_and(|r| same(&clip.sketch, i, &after.sketch, r.i(),
                                       from.mm_per() / to.mm_per(), (dx, dy))) {
            let by = &clip.sketch.curve_defs[clip.sketch.curves[i].def as usize].component;
            return Err(format!("the curve `{by}` traces does not come out here as it was copied"));
        }
    }
    let (text, names) = (edit.text, edit.names);
    Ok(Edit { text, kind: Kind::Structural, names, refused: None, unkept: None, kept: 0 })
}

/// Every number a traced curve is given, in the unit it lands in.
fn convert(figure: &mut Sketch, prog: &Program, from: Units, to: Units) {
    // a figure's twelve digits: `76.2`, and not the product's last bit
    let there = |v: f64, dim: Dim| {
        let v = to.from_si(from.to_si(v, dim), dim);
        format!("{v:.11e}").parse().unwrap_or(v)
    };
    for cv in &mut figure.curves {
        let def = &figure.curve_defs[cv.def as usize];
        let Ok(k) = prog.resolve_component(&def.component, None) else { continue };
        let formals = &prog.components[k].formals;
        for (n, v) in def.values.iter().zip(&mut cv.values) {
            if let Some(f) = formals.iter().find(|f| f.name.text == *n) {
                *v = there(*v, f.ty.dim());
            }
        }
        let dim = cv.over.dim;
        (cv.over.from, cv.over.to) = (there(cv.over.from, dim), there(cv.over.to, dim));
        if let Home::At(u) = &mut cv.home {
            *u = there(*u, dim);
        }
    }
}

/// `prog` with every definition of `from` it lacks, and what each that came under another name
/// is called in it.
fn defined(prog: &Program, from: &Program) -> Result<(Program, BTreeMap<String, String>), String> {
    let (here, theirs) = (definitions(prog), definitions(from));
    let said = |p: &Program, d: &Definition| d.span.slice(p.text()).trim().to_string();
    let reads = |d: &Definition| -> BTreeSet<String> {
        name_uses(d.span.slice(from.text())).iter().map(|u| u.parts[0].0.clone())
            .filter(|n| !d.own.contains(n) && *n != d.name).collect()
    };
    // what the document says already, word for word, and of the same things
    let mut held: BTreeSet<&str> = theirs.iter()
        .filter(|d| here.iter().any(|h| h.name == d.name && said(prog, h) == said(from, d)))
        .map(|d| d.name.as_str()).collect();
    while let Some(d) = theirs.iter().find(|d| held.contains(d.name.as_str())
        && theirs.iter().any(|o| !held.contains(o.name.as_str()) && reads(d).contains(&o.name)))
    {
        held.remove(d.name.as_str());
    }
    let mut taken = taken_names(prog);
    taken.extend(here.iter().map(|d| d.name.clone()));
    taken.extend(prog.uses.iter().flat_map(|u| u.names.iter().map(|n| n.text.clone())
        .chain(u.name.split('.').next().map(str::to_string))));
    let mut renamed = BTreeMap::new();
    for d in theirs.iter().filter(|d| !held.contains(d.name.as_str())) {
        if taken.contains(&d.name) {
            let fresh = (2..).map(|i| format!("{}{i}", d.name))
                .find(|n| !taken.contains(n) && !theirs.iter().any(|o| o.name == *n
                    || o.own.contains(n)))
                .expect("an unbounded sequence always holds a fresh name");
            taken.insert(fresh.clone());
            renamed.insert(d.name.clone(), fresh);
        }
    }
    let texts: Vec<String> = theirs.iter().filter(|d| !held.contains(d.name.as_str()))
        .map(|d| {
            let text = d.span.slice(from.text());
            let mut at: BTreeSet<(u32, u32)> = name_uses(text).iter()
                .filter(|u| u.parts[0].0 == d.name || !d.own.contains(&u.parts[0].0))
                .filter(|u| renamed.contains_key(&u.parts[0].0))
                .map(|u| (u.parts[0].1.lo, u.parts[0].1.hi)).collect();
            // `w := 3mm` names itself where no name is read
            if renamed.contains_key(&d.name) && text.starts_with(d.name.as_str()) {
                at.insert((0, d.name.len() as u32));
            }
            let edits = at.into_iter().map(|(lo, hi)| Splice {
                at: Span::new(lo as usize, hi as usize),
                with: renamed[&text[lo as usize..hi as usize]].clone(),
            }).collect();
            splice(text, edits).trim_end().to_string()
        }).collect();
    let mut next = prog.clone();
    for u in &from.uses {
        let names: Vec<&str> = u.names.iter().map(|n| n.text.as_str()).collect();
        let text = splice(next.text(), vec![imported(&next, &u.name, &names)]);
        next = read(&text, prog)?;
    }
    if !texts.is_empty() {
        let (at, with) = definition_at(&next, next.text(), &texts.join("\n\n"));
        let text = splice(next.text(), vec![Splice { at: Span::new(at, at), with }]);
        next = read(&text, prog)?;
    }
    Ok((next, renamed))
}
