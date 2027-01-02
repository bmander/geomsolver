//! The numbers in force where a statement stands (`Scope::vals`), as frames read outward (#405).
//!
//! A body, a block's copy, a `when` that holds and a word's application each add a frame of only
//! the names they make — the binder, the body's `param`s, its instances' numbers — over the table
//! in force around them, which they share and never copy.  The document's root holds every
//! instance's numbers (`P0.w`), so a copy of it per block copy or per `when` is quadratic in the
//! assembly; a frame costs what it adds.  A name is read innermost frame first, and **a name a
//! frame binds is bound whole** (#1865): the innermost frame to bind the first segment of `dims.h`
//! answers for it, so a group, a list or an instance hides everything of its name further out,
//! what it lacks (`dims.h` of a `dims` of `w` alone) included, and so does a number, or a formal of
//! any kind.  A thing a body draws hides the members of its name and not a number of it: a line
//! `gasket` has no number of its own to be read by that name alone, and the file's `gasket` is.
//! The depth is how many blocks nest inside one instance — an instance's table starts afresh,
//! with what its call gave it — so bounded by `MAX_DEPTH`.

use super::values::head;
use crate::expr::{self, Aff};
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// What a text's names are worked out against while elaborating: the walk's table (`Vals`), a
/// seed's view of it (`expand::Seeded`), or a plain map where a caller outside the walk has one.
pub(crate) trait Table: expr::Env {
    /// Whether `name` has a value here.
    fn has(&self, name: &str) -> bool;
    /// Whether some value here is affine in the drawing's unknown `unknown` (a formal left
    /// unbound, a `param` with no value, or one written over either).
    fn binds(&self, unknown: &str) -> bool;
    /// Every name under `prefix` (`o.` reads `o.x` and `o.y`), each with the value it has here.
    fn under(&self, prefix: &str) -> BTreeMap<String, Aff>;
    /// Whether `name` is a definition here that did not work out (#824): what is wrong with it
    /// was said where it is defined, so a text reading it is refused without a word more.
    fn failed(&self, _name: &str) -> bool {
        false
    }
    /// Why `name`, a number of an instance here, is not read (§8.3), where its component does not
    /// give it.
    fn not_given(&self, _name: &str) -> Option<String> {
        None
    }
}

impl Table for BTreeMap<String, Aff> {
    fn has(&self, name: &str) -> bool {
        self.contains_key(name)
    }

    fn binds(&self, unknown: &str) -> bool {
        self.values().any(|v| v.free.as_deref() == Some(unknown))
    }

    fn under(&self, prefix: &str) -> BTreeMap<String, Aff> {
        prefixed(self, prefix).map(|(k, v)| (k.clone(), v.clone())).collect()
    }
}

/// The entries of `m` whose names start with `prefix`, in order.
pub(crate) fn prefixed<'m, V>(m: &'m BTreeMap<String, V>, prefix: &'m str)
    -> impl Iterator<Item = (&'m String, &'m V)> {
    use std::ops::Bound;
    m.range::<str, _>((Bound::Included(prefix), Bound::Unbounded))
        .take_while(move |(k, _)| k.starts_with(prefix))
}

/// The numbers in force: a frame of names of its own over the table it was made in.
#[derive(Clone, Default, Debug)]
pub(crate) struct Vals {
    own: BTreeMap<String, Aff>,
    /// The names in `own` whose value is affine in each unknown, by the unknown: what `binds`
    /// asks without reading every value in force.
    unknowns: BTreeMap<String, BTreeSet<String>>,
    /// The definitions of this frame that did not work out — see `Table::failed`.
    failed: BTreeSet<String>,
    /// The numbers of this body's instances their components do not give (§8.3), what reading each
    /// is told, and whether the document's preview reads it all the same.
    withheld: BTreeMap<String, (String, bool)>,
    /// The numbers a call here hands on that what it was handed does not give, by the call and then
    /// the name its body has for each, with what reading it there is told.
    kept: BTreeMap<String, BTreeMap<String, String>>,
    /// The names this frame binds, each a name's first segment — those of its numbers, and those
    /// that have none here (`bind`) — and whether the name alone is hidden further out as its
    /// members are, or is drawn here and is not.  Kept only over a frame further out.
    bound: BTreeMap<String, bool>,
    /// Numbers of the document a text written into this scope reads by their own names (`carry`):
    /// read by the whole name and binding nothing.
    carried: BTreeMap<String, Aff>,
    outer: Option<Rc<Vals>>,
}

impl Vals {
    /// A frame of its own over `outer`, holding nothing yet.
    pub(crate) fn over(outer: Rc<Vals>) -> Vals {
        Vals { outer: Some(outer), ..Vals::default() }
    }

    /// A table of `own` and nothing further out: an instance's, given its call's numbers.
    pub(crate) fn of(own: BTreeMap<String, Aff>) -> Vals {
        Vals::given(Vals::default(), own)
    }

    /// `own` in a frame over `outer`: a body's numbers over the constants of its file (#461).
    pub(crate) fn over_with(outer: Rc<Vals>, own: BTreeMap<String, Aff>) -> Vals {
        Vals::given(Vals::over(outer), own)
    }

    /// `t` with `own` put in its frame.
    fn given(mut t: Vals, own: BTreeMap<String, Aff>) -> Vals {
        for (k, v) in own {
            t.insert(k, v);
        }
        t
    }

    /// The frames, innermost first.
    fn frames(&self) -> impl Iterator<Item = &Vals> {
        std::iter::successors(Some(self), |t| t.outer.as_deref())
    }

    /// The value `name` has here: the innermost frame's to bind its first segment — none where
    /// that frame gives it none, or could not work it out, whatever one further out has.
    pub(crate) fn get(&self, name: &str) -> Option<&Aff> {
        let mut frames = self.frames();
        for t in frames.by_ref() {
            if let Some(v) = t.here(name) {
                return Some(v);
            }
            if t.binds_here(name) {
                // (what a use wrote in is the document's by its whole name, whoever has the first)
                return frames.find_map(|t| t.carried.get(name));
            }
        }
        None
    }

    /// The value this frame gives `name`, and nothing further out.
    fn here(&self, name: &str) -> Option<&Aff> {
        self.own.get(name).or_else(|| self.carried.get(name))
    }

    /// `name`, a name of this scope whatever it is — a group, a number, a formal given anything —
    /// so nothing further out is read by it, or by a member of it, from here in.
    pub(crate) fn bind(&mut self, name: &str) {
        self.bind_as(name, true);
    }

    /// `name`, a thing drawn in this scope: nothing further out is read by a member of it.
    pub(crate) fn draw(&mut self, name: &str) {
        self.bind_as(name, false);
    }

    fn bind_as(&mut self, name: &str, whole: bool) {
        let name = head(name);
        if self.outer.is_none() {
            return;
        }
        match self.bound.get_mut(name) {
            Some(was) => *was |= whole,
            None => {
                self.bound.insert(name.to_string(), whole);
            }
        }
    }

    /// Whether this frame, one over another, binds `name`, or what it is a member of.
    pub(crate) fn binds_here(&self, name: &str) -> bool {
        !self.bound.is_empty() && {
            let of = head(name);
            self.bound.get(of).is_some_and(|&whole| whole || of.len() < name.len())
        }
    }

    /// Whether a frame over the outermost — a file's own numbers — binds `name` or what it is a
    /// member of, so that the file's is not what is read by it.
    pub(crate) fn hides(&self, name: &str) -> bool {
        self.frames().any(|t| t.binds_here(name))
    }

    /// Whether a frame over the outermost gives `name` a value.
    pub(crate) fn has_inside(&self, name: &str) -> bool {
        self.hides(name) && self.contains_key(name)
    }

    /// Whether `name` did not work out in this frame: by its own name, or as a member of what did
    /// not (`rotor.w` of a call not made, #317).
    fn fails(&self, name: &str) -> bool {
        !self.failed.is_empty() && (self.failed.contains(name)
            || name.match_indices('.').any(|(i, _)| self.failed.contains(&name[..i])))
    }

    pub(crate) fn contains_key(&self, name: &str) -> bool {
        self.get(name).is_some()
    }

    /// `name` given `value` in this frame, over whatever it had further out.
    pub(crate) fn insert(&mut self, name: String, value: Aff) {
        self.forget(&name);
        self.bind(&name);
        self.index(&name, &value);
        self.own.insert(name, value);
    }

    /// `name` in the index of the unknown `value` is affine in, where it is in one.
    fn index(&mut self, name: &str, value: &Aff) {
        if let Some(u) = &value.free {
            self.unknowns.entry(u.clone()).or_default().insert(name.to_string());
        }
    }

    /// `name`, a number of the document (`leg.theta`) that a text written into this scope from
    /// where the scope is used reads by its own name, given its value for it.  It is no name of
    /// this scope: a `leg` here, further in or further out is read by its own members all the
    /// same, and this by its own name past them.
    pub(crate) fn carry(&mut self, name: String, value: Aff) {
        if !self.own.contains_key(&name) {
            self.index(&name, &value);
            self.carried.insert(name, value);
        }
    }

    /// `name` taken out of this frame's own.
    fn forget(&mut self, name: &str) {
        let Some(u) = self.own.remove(name).and_then(|v| v.free) else { return };
        if let Some(names) = self.unknowns.get_mut(&u) {
            names.remove(name);
            if names.is_empty() {
                self.unknowns.remove(&u);
            }
        }
    }

    /// `name` given `value` where nothing here has one yet.
    pub(crate) fn or_insert(&mut self, name: String, value: Aff) {
        if !self.contains_key(&name) {
            self.insert(name, value);
        }
    }

    /// `name`, a definition of this frame, did not work out (`Table::failed`).
    pub(crate) fn fail(&mut self, name: String) {
        self.forget(&name);
        self.bind(&name);
        self.failed.insert(name);
    }

    /// `name`, a number of an instance that its component does not give: reading it is told `why`,
    /// but, where it is the document's `own` component, in the document's preview.
    pub(crate) fn withhold(&mut self, name: String, why: String, own: bool) {
        self.withheld.insert(name, (why, own));
    }

    /// What reading `name` is told where it is withheld here (`withhold`), from a statement of the
    /// preview (`whole`) or not.
    pub(crate) fn withheld(&self, name: &str, whole: bool) -> Option<&String> {
        self.frames().find_map(|t| t.withheld.get(name)).filter(|(_, own)| !(whole && *own))
            .map(|(why, _)| why)
    }

    /// `name`, read by the body of the call `taker` of what it is handed, is none of its numbers:
    /// reading it there is told `why`.
    pub(crate) fn keep(&mut self, taker: String, name: String, why: String) {
        self.kept.entry(taker).or_default().insert(name, why);
    }

    /// What the call `taker` does not hand on (`keep`), and of what is handed to this body and on
    /// by the call, each name here with its name there in `handed`, what was withheld here.
    pub(crate) fn kept(&self, taker: &str, handed: &[(String, String)]) -> Vec<(String, String)> {
        let mut out: Vec<_> = self.frames().find_map(|t| t.kept.get(taker)).into_iter().flatten()
            .map(|(name, why)| (name.clone(), why.clone())).collect();
        for (there, here) in handed {
            let under = format!("{here}.");
            out.extend(self.frames().flat_map(|t| prefixed(&t.withheld, &under))
                .filter(|(_, (_, own))| !own)
                .map(|(name, (why, _))| (format!("{there}.{}", &name[under.len()..]), why.clone())));
        }
        out
    }

    /// Whether any number here is the preview's alone to read.
    pub(crate) fn withholds_own(&self) -> bool {
        self.withheld.values().any(|(_, own)| *own)
    }

    /// The numbers here as the document's preview reads them: none of its own components' withheld.
    pub(crate) fn with_own(&self) -> Vals {
        let mut t = self.clone();
        t.withheld.retain(|_, (_, own)| !*own);
        t
    }

    /// The numbers here but for those that are the preview's alone to read.
    pub(crate) fn without_own(&self) -> Vals {
        let mut t = self.clone();
        self.withheld.iter().filter(|(_, (_, own))| *own).for_each(|(name, _)| t.forget(name));
        t
    }

    /// Every definition in force that did not work out, by its own name.
    pub(crate) fn failures(&self) -> impl Iterator<Item = &String> {
        self.frames().flat_map(|t| &t.failed).filter(|n| Table::failed(self, n))
    }

    /// Whether any name in force starts with `prefix`, nothing copied (`under` copies).
    pub(crate) fn has_under(&self, prefix: &str) -> bool {
        for t in self.frames() {
            if prefixed(&t.own, prefix).next().is_some() {
                return true;
            }
            if t.binds_here(prefix) {
                return false;
            }
        }
        false
    }

    /// Every name in force, each frame's in order, a name a frame inside hides given again.
    pub(crate) fn names(&self) -> impl Iterator<Item = &String> {
        self.frames().flat_map(|t| t.own.keys())
    }

    /// This frame's own names, and nothing further out.
    pub(crate) fn own(&self) -> &BTreeMap<String, Aff> {
        &self.own
    }

    /// `own`, taken.
    pub(crate) fn into_own(self) -> BTreeMap<String, Aff> {
        self.own
    }

    /// Whether any value in force is affine in an unknown of the drawing: a name some frame
    /// indexed as one, whose value here — a frame inside may hide it — still is.
    pub(crate) fn any_unknown(&self) -> bool {
        self.frames().any(|t| t.unknowns.values().flatten()
            .any(|name| self.get(name).is_some_and(|v| v.free.is_some())))
    }
}

impl expr::Env for Vals {
    fn value(&self, name: &str) -> Option<Aff> {
        self.get(name).cloned()
    }
}

impl Table for Vals {
    fn has(&self, name: &str) -> bool {
        self.contains_key(name)
    }

    fn binds(&self, unknown: &str) -> bool {
        self.frames().any(|t| t.unknowns.get(unknown).into_iter().flatten()
            .any(|name| self.get(name).is_some_and(|v| v.free.as_deref() == Some(unknown))))
    }

    fn under(&self, prefix: &str) -> BTreeMap<String, Aff> {
        let mut out = BTreeMap::new();
        if prefix.contains('.') {
            // all of one name: the innermost frame's to bind it
            for t in self.frames() {
                out.extend(prefixed(&t.own, prefix).map(|(k, v)| (k.clone(), v.clone())));
                if t.binds_here(prefix) {
                    break;
                }
            }
            return out;
        }
        for (depth, t) in self.frames().enumerate() {
            let hidden = |k: &str| self.frames().take(depth).any(|inner| inner.binds_here(k));
            out.extend(prefixed(&t.own, prefix).filter(|(k, _)| !hidden(k))
                .map(|(k, v)| (k.clone(), v.clone())));
        }
        out
    }

    /// In the innermost frame that binds it: one worked out further in hides one that was not.
    fn failed(&self, name: &str) -> bool {
        self.frames().find(|t| t.here(name).is_some() || t.binds_here(name) || t.fails(name))
            .is_some_and(|t| t.here(name).is_none() && t.fails(name))
    }

    fn not_given(&self, name: &str) -> Option<String> {
        self.withheld(name, false).cloned()
    }
}
