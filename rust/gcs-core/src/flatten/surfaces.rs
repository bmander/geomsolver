//! **A surface is no solid's set** (#1954): what the document wrote a surface as, for the refusal to
//! say the set with an inside in its own words (`program::regions::bounds_nothing`, which knows by
//! the constraint's kind which surface it is).

use super::*;
use crate::program::public_path;
use crate::syntax::{inst_val_text, Arg, Member, OpArg, Seg, Sweep};

/// The surface a set states, as the document wrote it.
#[derive(Clone, Debug, PartialEq)]
pub enum Told {
    /// `boundary(S)`, by `S`'s name: the set with an inside is `S`.
    Within(String),
    /// What its number is measured from, the line it is measured along where there is one, and the
    /// number: `std.sets.Sphere(c, r: 5mm)` is `c` and `5mm`.
    Measured { from: String, along: Option<String>, number: String },
}

impl Walk<'_> {
    /// **The surface the set `abs` states** (#1954), read off its one equality, each formal of a
    /// family written as its call gives it.  `None` where the body makes what it measures from, or
    /// its number is no one argument: the set with an inside is then told by its formals.
    pub(super) fn surface_told(&self, abs: &str) -> Option<Told> {
        if let (of, true) = keys::surface_of(abs) {
            return Some(Told::Within(self.in_words(of)));
        }
        let site = self.sets.made.get(abs)?;
        let body = &site.lit().body;
        let mut equalities = body.iter().filter_map(super::sets::written_of)
            .filter(|w| w.dim().is_some() && w.bound().is_none());
        let (Some(w), None) = (equalities.next(), equalities.next()) else { return None };
        let bound = &site.lit().bound.text;
        let own = |name: &str| name == bound || body.iter().any(|st| match &st.kind {
            StmtKind::Decl(d) => d.name.key().text == name,
            StmtKind::Param(p) => p.name.text == name,
            _ => false,
        });
        let formals = match site.call() {
            None => None,
            Some((call, at)) => {
                let k = self.prog.resolve_component(&call.component.text, at.module).ok()?;
                Some((call, &self.prog.components[k].formals))
            }
        };
        // a name of the body where the set is made: itself, or what the call gives it
        let given = |name: &str| -> Option<String> {
            let text = match &formals {
                _ if own(name) => return None,
                None => name.to_string(),
                Some((call, formals)) => {
                    let place = formals.iter().position(|f| f.name.text == name)?;
                    let arg = call.args.iter().enumerate().find(|(i, a)| match &a.label {
                        Some(l) => l.text == name,
                        None => *i == place,
                    })?;
                    crate::expr::bare(&inst_val_text(&arg.1.value))
                }
            };
            (!text.contains('#')).then_some(text)
        };
        let told = |r: &Ref| Some(format!("{}{}", given(&r.root.text)?,
                                          &ref_text(r)[r.root.text.len()..]));
        let along = w.args.iter().find_map(|a| match a {
            OpArg::Named(n, v) if n.text == "along" => Some(v),
            _ => None,
        });
        let along = match along {
            None => None,
            Some(Arg::Ref(r)) => Some(told(r)?),
            // a direction of the sheet, and no line
            Some(Arg::Word(d)) if !matches!(d.as_str(), "n" | "u" | "v") => Some(given(d)?),
            Some(_) => return None,
        };
        // an ordinate runs from its first operand, and any other number is between the two alike
        let from = match along {
            Some(_) => told(w.ops.first()?)?,
            None => w.ops.iter().find_map(told)?,
        };
        let text = crate::expr::bare(w.dim()?.0);
        let number = match &formals {
            None => Some(text).filter(|t| !own(t))?,
            // a formal as the call gives it, or a number that reads no name of the family's
            Some(_) => given(&text).or_else(|| {
                let named = std::cell::Cell::new(false);
                super::values::substitute_with(&text, |_| { named.set(true); None });
                (!named.get()).then_some(text)
            })?,
        };
        Some(Told::Measured { from, along, number })
    }

    /// What the document calls the set `abs`: its name, and one written in place by its call or its
    /// text, never the key it is hoisted under.
    fn in_words(&self, abs: &str) -> String {
        match self.sets.made.get(abs).filter(|_| abs.contains('#')) {
            None => public_path(abs),
            Some(site) => match site.call() {
                Some((call, _)) => crate::syntax::instance_call_text(call),
                None => self.prog.span_text(site.lit().span).unwrap_or_default()
                    .split_whitespace().collect::<Vec<_>>().join(" "),
            },
        }
    }

    /// `shell := solid(boundary(S))` is refused, naming `S`, and its solid left unmade, so what
    /// reads it says nothing more.  Whether `d` is one.
    pub(super) fn solid_of_a_boundary(&mut self, d: &Decl, abs: &str, sc: &Scope) -> bool {
        let Some([Kid::Ref(of)]) = d.children.first().map(Vec::as_slice) else { return false };
        let surface = matches!(of.path.last(), Some(Seg::Field(n))
            if Member::of(&n.text) == Some(Member::Surface));
        if !surface || d.kind != crate::model::EntKind::Solid || !matches!(d.sweep, Some(Sweep::Body)) {
            return false;
        }
        let mut whole = of.clone();
        whole.path.pop();
        let alias = self.alias_table();
        let hoisted = self.look(&alias).raw(&whole, sc)
            .filter(|(abs, rest)| rest.is_empty() && self.sets.made.contains_key(abs));
        let text = match hoisted.filter(|_| whole.root.text.starts_with('#')) {
            Some((abs, _)) => self.in_words(&abs),
            None => ref_text(&whole),
        };
        let m = format!("`boundary({text})` is a surface, which bounds nothing, and a solid is the \
            inside of a set: the points within it are `{text}`");
        self.once(Code::E040, of.span, m);
        self.sets.unplaced.insert(abs.to_string());
        true
    }
}
