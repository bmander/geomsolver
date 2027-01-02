//! **Sets of faces** (§6.21, #993): `top := { a | a in part.faces; a parallel datum }`, the faces
//! of a solid — or of a path of it, or of another such set — of which every condition of the body
//! holds: whether two meet, how one lies, whether a point is on it, which of the faces another
//! name is — what no `when` asks (`asks_faces`).  What each reads is kept (`Heard`), to be read
//! again where the drawing solves.
//!
//! A set is made where the walk meets it once its solid's faces are named, and else set aside with
//! the blocks over faces (`Walk::expand_pending`): in the pass before the elaborator names them, it
//! is unmade, and what reads it unmade with it and nothing said (`Walk::unmade_by_refusal`).  Its
//! members keep the solid's own order, and a block over it numbers its copies along the set, as one
//! over a path does along the faces the path names.

use super::expand::{Asked, Bound, Overs};
use super::resolve::{names_no_face, Lazy};
use super::table::Vals;
use super::{keys, FaceState, Listed, Scope, Truth, Waiting, Walk};
use crate::program::{public_path, Code};
use crate::solid::faces::{FacePath, Unread};
use crate::ir::PathStep;
use crate::syntax::{ref_text, FaceSet, Member, Name, Ref, Seg, Span, StmtKind};
use crate::vocab::face_quoted;
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

/// The member `X.faces` is: the faces of a solid or a path of one, or a set of faces' own.
pub(crate) const FACES: &str = "faces";

/// A claim over a set of faces, as the walk met it (`Aside::claims`).
pub(super) struct Claim {
    pub text: String,
    pub span: Span,
    pub stmt: crate::syntax::StmtId,
    pub scope: Scope,
    /// The document's statement it was met under.
    pub at: Span,
}

/// A set of faces the walk met and has not made.
#[derive(Clone)]
pub(super) struct Query {
    set: FaceSet,
    /// Its absolute name.
    abs: String,
    /// What it is called: its name, or as it is written where it stands in place.
    called: String,
    scope: Scope,
    /// The document's statement it was met under (`FaceState::at`), and what its faces are judged
    /// under (`FaceState::judged`).
    pub(super) at: Span,
    pub(super) by: super::By,
    /// Whether it stands in a copy of a block, one set for each.
    copied: bool,
}

/// **The faces in a set**, once it is made.
#[derive(Clone, Debug)]
pub(super) struct Members {
    pub solid: String,
    /// See `Query::called`.
    pub called: String,
    /// Each by its name from the solid, in the order the solid lists them.
    pub faces: Vec<String>,
    /// Each by its place in the solid's list.
    places: BTreeSet<usize>,
    /// Whether they lie on more than one surface, so that no one side is theirs.
    pub several: bool,
    /// See `Listing::within`.
    within: Option<u32>,
}

/// What a block, a condition or a set reads the faces of, by name.
pub(super) struct Listing {
    pub solid: String,
    /// What it is called: the path from the solid, or the set's name.
    pub called: String,
    pub faces: Vec<String>,
    /// Why there are none, where a path names none (W116, or E101: `names_no_face`).
    pub nothing: Option<(Code, String)>,
    /// Of a set chosen in a copy of a block over faces, under the application that block is of (the
    /// `b`s of a round's `B` that meet its `a`): which (`By::nth`), what that ranges over being
    /// what the set is chosen of.
    pub within: Option<u32>,
}

/// How far a set of faces can be made.
enum Settled {
    Made,
    /// Its solid's faces are not named yet, and the elaborator is to name them.
    Waits(String),
    /// The set of faces of this name is not made, and it is of that set, or asks for it.
    Reads(String),
    /// Not as things stand, and why.
    Not(Code, Span, String),
    /// What it is of names nothing: the reference, its scope, and why (`Checks::missing`).
    Missing(Ref, Box<Scope>, (Code, String)),
}

/// What a condition over faces came to, with everything it read of them as it was decided.
pub(super) struct Heard {
    pub decided: Result<bool, (Code, String)>,
    /// Which of the conditions asked held, one by one.
    held: Vec<bool>,
    /// The condition as a truth over `reads`, where it is to be decided again.
    truth: Option<Truth>,
    reads: Vec<super::FaceRead>,
    /// The pairs read apart, where they alone left it not holding.
    apart: Vec<(String, [String; 2], usize)>,
    /// Whether it read a face at all.
    faced: bool,
    wanted: Vec<String>,
    unread: bool,
    unbuilt: Vec<(String, String)>,
    across: Option<super::Across>,
    /// The first set of faces it asked for that is not made.
    unmade: Option<String>,
    /// The first solid it asked the faces of that are not named.
    unnamed: Option<String>,
    /// The first path past a set of faces it asked for (`Asked::past_set`).
    past_set: Option<super::expand::PastSet>,
    /// Of each condition that is an `every` that did not hold, the name its face stands under and
    /// the first face that broke it.
    broken_by: Vec<Option<(String, String)>>,
}

/// Each name `c` asks of as faces, with the comparison that asks it, but those an `every` binds:
/// either side of a `meets`, what is asked whether a face is in it or runs over, what lies along a
/// direction, and what such a face is compared with (`b != side`).
fn asked_of<'c>(c: &'c crate::expr::Cond, inner: &mut Vec<&'c str>,
    out: &mut Vec<(&'c str, &'c crate::expr::Cond)>) {
    use crate::expr::Cond;
    let mut one = |n: &'c str, inner: &[&str]| {
        if !inner.contains(&n.split('.').next().unwrap_or(n)) {
            out.push((n, c));
        }
    };
    match c {
        Cond::And(a, b) | Cond::Or(a, b) => {
            asked_of(a, inner, out);
            asked_of(b, inner, out);
        }
        Cond::Not(a) => asked_of(a, inner, out),
        Cond::Every { name, of, cond, .. } => {
            one(of, inner);
            inner.push(name);
            asked_of(cond, inner, out);
            inner.pop();
        }
        Cond::Meets(a, b) => {
            one(a, inner);
            one(b, inner);
        }
        Cond::In(_, b) => one(b, inner),
        Cond::Along(_, a, _) => one(a, inner),
        Cond::Cmp(..) => {
            if let [(a, _), (b, _)] = c.compared()[..] {
                if inner.contains(&a) {
                    one(b, inner);
                } else if inner.contains(&b) {
                    one(a, inner);
                }
            }
        }
    }
}

/// A set the document writes as the points of a solid's faces (`Walk::points_of_faces`).
struct PointsOf {
    span: Span,
    /// The set's name and what it is of, as written.
    name: String,
    of: String,
    /// The set of the faces themselves, as it is written.
    faces: String,
}

/// Why `given`, which is `what`, is not what a word that asks of faces takes (#1908).
fn takes_faces(given: &Ref, what: &str) -> String {
    format!("`{}` is {what}, and the word it is given to takes faces: name a solid or a path past \
             one (`part.plate.near`), or a set of faces (`{{ a | a in part.faces; … }}`)",
            ref_text(given))
}

/// The face nearest being in a set: its place, which conditions hold of it, and `Heard::broken_by`.
type Near = (usize, Vec<bool>, Vec<Option<(String, String)>>);

/// Whether `faces` of the solid `given` lies on more than one surface, read in the layer under
/// the prefix `at`: `false` where its boundary is not read.
fn several(given: &Listed, faces: &[String], at: &str) -> bool {
    // (a build that evaluates no solid reads none's boundary)
    if faces.len() < 2 || !crate::solid::EVALUATES {
        return false;
    }
    let want: BTreeSet<&String> = faces.iter().collect();
    let read: Vec<&FacePath> = given.paths.iter().filter(|p| want.contains(&p.text())).collect();
    given.read.as_ref()
        .is_ok_and(|r| !r.faces(given.layers.layer(at, &read)).one_surface(faces))
}

/// **A reference to a set of faces, read** (#993) as every other reference is (`resolve::rewrite`):
/// a set by its name, or `X.faces`, as the paths of the faces in it past their solid — one face's
/// own path, which is that face wherever a path is read, or the paths of several
/// (`Seg::Faces`).
pub(super) struct Read<'f> {
    faces: &'f FaceState,
    /// What was read before its solid's faces are named: what it is called, the solid, and where.
    waits: RefCell<Vec<Waiting>>,
    /// The references that lie on several surfaces, by where they stand.
    several: RefCell<BTreeSet<Span>>,
    /// Each unmade name a statement read (`Read::hit`).
    hits: RefCell<BTreeSet<String>>,
}

impl<'f> Read<'f> {
    pub(super) fn of(faces: &'f FaceState) -> Self {
        Read { faces, waits: RefCell::default(), several: RefCell::default(),
               hits: RefCell::default() }
    }

    /// The sets not made.
    pub(super) fn unmade(&self) -> impl Iterator<Item = String> + 'f {
        self.faces.sets.iter().filter(|(_, m)| m.is_none()).map(|(n, _)| n.clone())
    }

    /// Whether a relation among `stated` may read the faces of a solid not named yet: one written
    /// with `.faces`.
    pub(super) fn waits_on<'k>(&self, mut stated: impl Iterator<Item = &'k StmtKind>) -> bool {
        stated.any(|k| match k {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.ops.iter().any(|r| {
                r.path.iter().any(|s| matches!(s, Seg::Field(f) if f.text == FACES))
            })),
            _ => false,
        })
    }

    pub(super) fn clear(&self) { self.hits.borrow_mut().clear(); }

    pub(super) fn hit(&self, abs: String) { self.hits.borrow_mut().insert(abs); }

    /// Whether the statement read anything unmade, as a set of faces waited for is.
    pub(super) fn waited(&self) -> bool { !self.hits.borrow().is_empty() }

    /// Whether everything unmade the statement read waits on the faces of `solid` alone.
    pub(super) fn only_of(&self, solid: &str) -> bool {
        let hits = self.hits.borrow();
        !hits.is_empty() && hits.iter().all(|h| match self.faces.waiting.iter().find(|w| w.set == *h) {
            Some(w) => w.solid == solid,
            None => h.strip_suffix(FACES).and_then(|n| n.strip_suffix('.')) == Some(solid),
        })
    }

    /// What was read before its solid's faces are named.
    pub(super) fn waiting(self) -> Vec<Waiting> { self.waits.into_inner() }

    /// Whether `rest` past `abs` names a set of faces.
    pub(super) fn names(&self, abs: &str, rest: &[String]) -> bool {
        self.faces.sets.contains_key(abs) || self.split(abs, rest).is_some()
    }

    /// `rest` past the solid `abs` read as `X.faces` and a member after it, if it is that.
    fn split<'r>(&self, abs: &str, rest: &'r [String]) -> Option<(&'r [String], Option<Member>)> {
        let (path, member) = parted(rest);
        let (last, path) = path.split_last().filter(|(l, _)| *l == FACES)?;
        // a face listed under the name is itself
        let own = self.faces.given.get(abs).is_some_and(|g| {
            let whole: Vec<String> = path.iter().chain([last]).cloned().collect();
            g.paths.iter().any(|f| f.matches(&whole))
        });
        (!own).then_some((path, member))
    }

    /// That the set `abs` has nothing by the name `past`.
    fn has_no(&self, abs: &str, past: &str) -> (Code, String) {
        (Code::E101, format!(
            "`{0}` is a set of faces, and has no `{past}`: a face in it is put a name to by \
             `repeat a in {0}`, or by a set of its own", self.called(abs)))
    }

    /// What the set `abs` is called.
    fn called(&self, abs: &str) -> String {
        match self.faces.sets.get(abs) {
            Some(Some(m)) => m.called.clone(),
            _ => public_path(abs),
        }
    }

    /// The solid and the path past it `r` reads, resolved to `rest` past `abs`: `None` where the
    /// faces are not named yet, or why not.
    pub(super) fn read(&self, abs: &str, rest: &[String], r: &Ref, sc: &Scope)
        -> Result<Option<(String, Vec<Seg>)>, (Code, String)> {
        let (solid, name, faces, on_several, member) = match self.faces.sets.get(abs) {
            Some(set) => {
                let (path, member) = past_set(rest);
                if path == ["side"] {
                    return Err((Code::E040, format!(
                        "the side of a set of faces is asked of a set's point, `p in {}.side`",
                        self.called(abs))));
                }
                if let Some(past) = path.first() {
                    return Err(self.has_no(abs, past));
                }
                let Some(set) = set else { return Ok(None) };
                (set.solid.clone(), set.called.clone(), set.faces.clone(), set.several, member)
            }
            None => {
                let Some((path, member)) = self.split(abs, rest) else { return Ok(None) };
                let Some(given) = self.faces.given.get(abs) else {
                    let called = format!("{abs}.{FACES}");
                    self.waits.borrow_mut().push(Waiting {
                        set: called.clone(), called: public_path(&called), solid: abs.to_string(),
                        at: r.span,
                    });
                    self.hit(called);
                    return Ok(None);
                };
                let faces: Vec<String> = given.paths.iter().filter(|f| f.listed_by(path, sc.prefix()))
                    .map(|f| f.text()).collect();
                let on = several(given, &faces, sc.prefix());
                let whole = std::iter::once(abs).chain(path.iter().map(String::as_str)).chain([FACES])
                    .collect::<Vec<_>>().join(".");
                (abs.to_string(), public_path(&whole), faces, on, member)
            }
        };
        if faces.is_empty() {
            return Err((Code::E080, format!("`{name}` holds no face, so nothing is read off it")));
        }
        if on_several && member == Some(Member::Surface) {
            return Err(no_side(&name));
        }
        if on_several && member.is_none() {
            self.several.borrow_mut().insert(r.span);
        }
        let split = |f: &String| f.split('.').map(str::to_string).collect::<Vec<_>>();
        let path: Vec<Seg> = match &faces[..] {
            // what a face stands in is the body it is of, whichever face
            _ if member == Some(Member::Body) => split(&faces[0]).into_iter()
                .map(|f| Seg::Field(Name::new(f))).collect(),
            [one] => split(one).into_iter().map(|f| Seg::Field(Name::new(f))).collect(),
            _ => vec![Seg::Faces(name, faces.iter().map(split).collect())],
        };
        Ok(Some((solid, path.into_iter().chain(member.map(Seg::Member)).collect())))
    }

    /// Why a side is not read off `r`, a set of faces on several surfaces.
    pub(super) fn sideless(&self, r: &Ref) -> Option<(Code, Span, String)> {
        let Some(Seg::Faces(name, _)) = r.path.first() else { return None };
        self.several.borrow().contains(&r.span).then(|| {
            let (code, m) = no_side(name);
            (code, r.span, m)
        })
    }
}

impl PointsOf {
    /// What the condition `by`, which asks of the set under the name `n` as faces, is told: that it
    /// is points, the set of the faces to write, and how the condition is asked of the faces in it
    /// where it is asked of one face and not of a set (`every`).
    fn asked(&self, n: &str, by: &crate::expr::Cond) -> String {
        use crate::expr::Cond;
        let one = |x: &str| if x == "c" { "d" } else { "c" };
        let (text, then) = match by {
            Cond::Meets(a, b) => {
                let x = if a == n { b } else { a };
                let c = one(x);
                (format!("`{a} meets {b}`"), format!(", and ask of each face in it whether it \
                    meets, `not (every {c} in {n}.faces: not ({x} meets {c}))`"))
            }
            Cond::Along(w, _, l) => (format!("`{n} {} {l}`", w.word()), format!(", and ask of each \
                face in it, `every c in {n}.faces: c {} {l}`", w.word())),
            Cond::In(a, _) => (format!("`{a} in {n}`"), String::new()),
            // one face is compared with another, and is in a set or not
            Cond::Cmp(op, ..) => {
                let names = by.compared();
                let (a, b) = (names[0].0, names[1].0);
                let x = if a.strip_suffix(".faces").unwrap_or(a) == n { b } else { a };
                let word = if *op == crate::expr::Cmp::Eq { "in" } else { "not in" };
                (format!("`{a} {} {b}`", op.text()), format!(", and ask of the face whether it is \
                    in it, `{x} {word} {n}`"))
            }
            _ => (format!("`every … in {n}.faces`"), String::new()),
        };
        format!("{text} asks of faces, and `{}` is a set of points, those in `{}`: a set of faces \
                 is of `.faces`, so write `{}`{then}", self.name, self.of, self.faces)
    }
}

/// `rest` without the member of a face it ends in (`.side`'s surface, `.smooth`, `.body`).
fn parted(rest: &[String]) -> (&[String], Option<Member>) {
    match rest.split_last().and_then(|(l, p)| Some((p, Member::of(l)?))) {
        Some((path, m)) if !m.of_edge() => (path, Some(m)),
        _ => (rest, None),
    }
}

/// `rest` read past a set of faces, the set's own `.faces` off, and the member it ends in: nothing
/// is left of what names the set or a member of its faces.
fn past_set(rest: &[String]) -> (&[String], Option<Member>) {
    let (path, member) = parted(rest);
    (match path { [f, path @ ..] if f == FACES => path, _ => path }, member)
}

impl Walk<'_> {
    /// **Why `rest` past `abs` is no operand** (#1890): a path past a set of faces (`skin.r`),
    /// which names nothing, made or not.  A member of the set's faces, or its side, is one: what
    /// it may be read for is the reader's to say.
    pub(super) fn past_face_set(&self, abs: &str, rest: &[String]) -> Option<(Code, String)> {
        if !self.is_face_set(abs) {
            return None;
        }
        let (path, _) = past_set(rest);
        let past = path.first().filter(|_| path != ["side"])?;
        Some(Read::of(&self.faces).has_no(abs, past))
    }

    /// **Why `rest` past `abs` names no faces to run over or choose from** (#1890): a path past a
    /// set of faces, or a member of its faces (`skin.smooth`).  `None` for the set itself, which
    /// is said where it is written where it is not made, and for what is no set.
    pub(super) fn no_faces_past(&self, abs: &str, rest: &[String]) -> Option<(Code, String)> {
        self.past_face_set(abs, rest).or_else(|| {
            let past = match rest { [f, past @ ..] if f == FACES => past, _ => rest };
            if past.is_empty() || !self.is_face_set(abs) {
                return None;
            }
            let set = Read::of(&self.faces).called(abs);
            Some((Code::E101, format!("`{set}.{}` names no faces: they are those of `{set}`",
                                      past.join("."))))
        })
    }

    /// **What a condition names that nothing is** (#1908): the first name `conds` reads in `sc`,
    /// but `bound`'s, that is a path past a set of faces (`skin.nosuch`), or past anything else drawn
    /// that has no such part.  A comparison of two names holds or not whatever they are, so read as
    /// a name like another it was unlike everything, `a != skin.nosuch` true of each face and
    /// nothing said; and a number past one (`area(a) > g.nosuch`) was said to be drawn (#1917).
    /// Where no face is asked, `unasked`, a name nothing gives is found here too,
    /// the conditions never decided.
    pub(super) fn misnamed(&self, conds: &[&str], vals: &Vals, sc: &Scope, bound: Option<&str>,
        unasked: bool) -> Option<super::expand::PastSet> {
        let alias = Lazy::new(self);
        conds.iter().find_map(|text| {
            let c = crate::expr::parse_face_condition_in(text, self.units).ok()?;
            let measured = c.measures();
            let mut names: Vec<&str> = c.compared().into_iter().map(|(n, _)| n)
                .chain(measured.iter().flat_map(|(_, of)| of).map(String::as_str)).collect();
            let numbers = c.deps();
            let compared = names.len();
            names.extend(numbers.iter().map(String::as_str)
                .filter(|n| unasked || n.contains('.')));
            names.into_iter().enumerate().find_map(|(k, n)| {
                let own = bound.and_then(|b| n.strip_prefix(b))
                    .is_some_and(|rest| rest.is_empty() || rest.starts_with('.'));
                if own || vals.contains_key(n) {
                    return None;
                }
                let r = Ref::indexed(n, Span::default());
                if let Some(why) = vals.withheld(n, sc.whole) {
                    return Some((r, sc.clone(), (Code::E101, why.clone())));
                }
                let why = match self.look(&alias).find(&r, sc) {
                    Some((abs, rest)) => self.past_face_set(&abs, &rest).or_else(|| {
                        self.no_part(&abs, &rest, &alias).then(|| {
                            let number = if k < compared { None } else {
                                super::values::no_member(n, vals, &BTreeMap::new())
                            };
                            number.map_or_else(|| self.look(&alias).missing(&r, sc),
                                               |why| (Code::E101, why))
                        })
                    })?,
                    None if !unasked || crate::expr::builtin(n).is_some() => return None,
                    // (a list of faces is no number: what an `every` runs over)
                    None if n.ends_with(".faces") => self.look(&alias).missing(&r, sc),
                    None => {
                        let (code, why) = super::values::no_number(n, vals, sc);
                        (code, format!("`{text}`: {why}"))
                    }
                };
                Some((r, sc.clone(), why))
            })
        })
    }

    /// Whether `rest` past `abs`, which is drawn, is nothing of it: a member no instance or group
    /// has, a part of a set written out, or one no point, line, circle, arc, spline or chain has.
    /// Never of a solid, whose faces the elaborator names, nor of anything a block, a set or a
    /// curve set aside may yet make.
    pub(super) fn no_part(&self, abs: &str, rest: &[String],
                          alias: &dyn super::resolve::Aliases) -> bool {
        use crate::model::EntKind as K;
        let Some(first) = rest.first().map(String::as_str) else { return false };
        if self.names_solid(abs) || first == "std" || first == FACES
            || Member::of(first).is_some() {
            return false;
        }
        // (a set written out has its points and no part of it named)
        if self.sets.made.get(abs).is_some_and(|s| s.written().is_some())
            && !self.sets.lowered.contains_key(abs) {
            return true;
        }
        if self.group_names.contains(abs) {
            return self.aside.blocks.is_empty() && !self.curves_waiting();
        }
        if let Some(links) = self.links_of(abs) {
            return !links.iter().any(|(l, sc)| self.look(alias).find(l, sc)
                .is_some_and(|(to, _)| to.rsplit('.').next() == Some(first)));
        }
        // (the numbers a relation reads of one, and which way it faces, are no fields of it)
        let read = ["length", "angle", "radius", "normal"];
        self.part_kind(abs, &[]).is_some_and(|k| {
            matches!(k, K::Point | K::Line | K::Circle | K::Arc | K::Spline)
                && !read.contains(&first) && !k.fields().iter().any(|(f, _)| *f == first)
        })
    }

    /// The links of the chain `abs`, each in the scope it is named in; `None` where it is none.
    pub(super) fn links_of(&self, abs: &str) -> Option<Vec<(Ref, Scope)>> {
        self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Chain(c) if c.name.key().text == abs => {
                let sc = Scope { access: self.access.clone(), ..sc.clone() };
                Some(c.links.iter().map(|l| (l.clone(), sc.clone())).collect())
            }
            _ => None,
        })
    }

    /// The paths past a solid that `conds` only compare (`a != part.nosuch`), kept for the
    /// elaborator to say which names no face of it (`past_no_face`).
    fn compared_past(&mut self, conds: &[&str], vals: &Vals, sc: &Scope, bound: Option<&str>,
        at: Span) {
        let alias = Lazy::new(self);
        let mut found = Vec::new();
        let read = |t: &&str| crate::expr::parse_face_condition_in(t, self.units).ok();
        for c in conds.iter().filter_map(read) {
            for (n, _) in c.compared().into_iter()
                .filter(|(n, asks)| !asks && !vals.contains_key(n)) {
                if bound.and_then(|b| n.strip_prefix(b))
                    .is_some_and(|rest| rest.is_empty() || rest.starts_with('.')) {
                    continue;
                }
                let r = Ref::indexed(n, Span::default());
                let Some((of, rest)) = self.look(&alias).find(&r, sc) else { continue };
                let path = self.past_faces(&of, &rest).to_vec();
                if !path.is_empty() && self.names_solid(&of) {
                    found.push(super::FacePast { of, path, at });
                }
            }
        }
        drop(alias);
        for p in found {
            if !self.faces.compared.contains(&p) {
                self.faces.compared.push(p);
            }
        }
    }

    /// Where a name written at `span` and read under the document's statement at `at` is said:
    /// itself, or for a line of a module's the statement.
    pub(super) fn said_at(&self, span: Span, at: Span) -> Span {
        if self.prog.owns(span) { span } else { at }
    }

    /// `Expansion::set_paths`: of the sets drawn, one of a region solid's body being refused where
    /// the solid is built.
    pub(super) fn set_paths(&self) -> Vec<super::FacePast> {
        let alias = self.alias_table();
        let mut out: Vec<super::FacePast> = self.faces.compared.clone();
        for site in self.sets.made.values() {
            for op in site.lit().body.iter().filter_map(|st| match &st.kind {
                StmtKind::Relation(r) => r.form.written().filter(|w| super::sets::may_use(w)),
                _ => None,
            }).flat_map(|w| w.ops.iter().skip(1)) {
                let Some((of, rest)) = self.look(&alias).raw(op, site.scope()) else { continue };
                // the face's own path, its members off: `F.side`, and `F.side`'s surface
                let mut path = self.past_faces(&of, &rest);
                while let (less, Some(_)) = parted(path) {
                    path = less;
                }
                let path = path.to_vec();
                if !path.is_empty() && !self.is_face_set(&of) {
                    out.push(super::FacePast { of, path, at: op.span });
                }
            }
        }
        out
    }
}

/// That a set of faces on several surfaces has no side (§6.21).
fn no_side(name: &str) -> (Code, String) {
    (Code::E040, format!("`{name}` has no one side: its faces lie on more than one surface, and a \
                          side is one surface's — name a face of it, or `repeat a in {name}` for the \
                          side of each"))
}

impl Walk<'_> {
    /// `conds` decided together in `scope`, `bound` the set's name standing for the face it is
    /// asked of, or none where a claim asks; `at` is where they are written.  Nothing is kept of it
    /// until it is heard (`hear`), but for each solid it waits to be built (`FaceState::asked`).
    fn ask_faces(&self, conds: &[&str], vals: &Vals, scope: &Scope, bound: Option<Bound>,
        over: &Overs, at: Span) -> Heard {
        let names = Asked::new(self, scope, bound, over, self.of_library(at));
        let decide = || super::values::decided_all(conds, vals, scope, self.units, &names);
        let truths = decide();
        // faces read apart where the drawing is seeded that alone left the block out, to be read
        // again where it is solved (#625)
        let apart = names.apart.take();
        // and what it read of faces, as first asked (#763), before any asking again: a condition
        // that read one along a direction kept as a truth over them all, to be decided again so too
        let reads = names.reads.take();
        let faced = names.faced.get();
        // what it asked of a body not built yet is no answer: asked again once it is (#1974)
        let truths = match names.unbuilt_yet.take() {
            Some(solid) if truths.is_ok() => {
                self.faces.asked.borrow_mut().insert(solid.clone());
                let m = format!("`{}` is not built where its faces are read", public_path(&solid));
                names.unnamed.borrow_mut().get_or_insert(solid);
                Err((Code::E103, m))
            }
            _ => truths,
        };
        let held: Vec<bool> = truths.iter().flatten().map(Truth::value).collect();
        let decided = truths.as_ref().map(|_| held.iter().all(|h| *h)).map_err(Clone::clone);
        let broken_by = truths.iter().flatten().map(|t| match t {
            Truth::Read(k, false) => match &reads[*k] {
                super::FaceRead::Every(e) => {
                    let f = &self.faces.every.borrow()[e.over].faces[e.broke?];
                    Some((e.bound.clone(), f.name.clone()))
                }
                _ => None,
            },
            _ => None,
        }).collect();
        let truth = truths.ok().and_then(|all| all.into_iter()
            .reduce(|a, b| Truth::And(Box::new(a), Box::new(b))));
        let alone = matches!(decided, Ok(false)) && !apart.is_empty() && {
            names.every.set(true);
            decide().is_ok_and(|all| all.iter().all(Truth::value))
        };
        Heard {
            decided, held, truth, reads, faced,
            apart: if alone { apart } else { Vec::new() },
            wanted: names.wanted.take(),
            unread: names.unread.get(),
            unbuilt: names.unbuilt.take(),
            across: names.across.take(),
            unmade: names.unmade.take(),
            unnamed: names.unnamed.take(),
            past_set: names.past_set.take(),
            broken_by,
        }
    }

    /// **What a condition read of faces, kept** for what the elaborator asks of it once the drawing
    /// is solved — under the document's statement being walked, `head` where the set of faces it is
    /// of is written and `set` what that is called: whether it holds, `None` where it was refused
    /// or is said later.
    fn hear(&mut self, heard: Heard, head: Span, set: &str) -> Option<bool> {
        use super::FaceRead;
        let at = self.faces.at;
        let Heard { decided, truth, reads, apart, faced, wanted, unread, unbuilt, across, unmade,
                    .. } = heard;
        // a set that waits, or was refused where it is written
        if decided.is_err() && unmade.is_some() {
            return None;
        }
        // for what the statement selects to be read (#962)
        if faced {
            let by = self.faces.judged.clone();
            let s = self.selecting(&by);
            s.asked = true;
            s.unsure |= decided.is_err() || reads.iter().any(|r| matches!(r, FaceRead::Fixed(_)));
            s.pairs.extend(reads.iter().filter_map(|r| match r {
                FaceRead::Meets { solid, faces, layer, .. } | FaceRead::Taken { solid, faces, layer } => {
                    Some((solid.clone(), faces.clone(), *layer))
                }
                _ => None,
            }));
        }
        self.faces.apart.extend(apart.into_iter()
            .map(|(solid, faces, layer)| super::Apart { solid, faces, layer, at }));
        if let Some(truth) = truth.filter(|_| reads.iter()
            .any(|r| matches!(r, FaceRead::Along(_) | FaceRead::Through(_) | FaceRead::Measured(_)
                | FaceRead::Every(_)))) {
            self.faces.along.push(super::SetRead { at, set: set.to_string(), truth, reads });
        }
        self.faces.wanted.extend(wanted);
        if unread {
            self.faces.unread.insert(head);
        }
        // a solid not built where the drawing stands: read again where it solves, and its
        // statement not built if it is not built there either (#994)
        for (solid, why) in unbuilt {
            self.faces.unread.insert(at);
            let u = super::Unbuilt { at, solid, why };
            if !self.faces.unbuilt.contains(&u) {
                self.faces.unbuilt.push(u);
            }
        }
        match decided {
            Ok(held) => Some(held),
            // faces of two solids asked whether they meet: said by the elaborator, which knows the
            // bodies, at the document's statement (#961)
            Err(_) if across.is_some() => {
                let across = across?;
                if !self.faces.across.iter().any(|a| a.at == across.at) {
                    self.faces.across.push(across);
                }
                None
            }
            Err((code, message)) => {
                self.once(code, head, message);
                None
            }
        }
    }

    /// A set of faces met by the walk: made now where it can be, else set aside.
    pub(super) fn faces_met(&mut self, set: &FaceSet, abs: String, scope: &Scope,
        path: &[PathStep]) {
        self.names.insert(abs.clone());
        self.faces.sets.insert(abs.clone(), None);
        let called = match set.name.text.starts_with('#') {
            true => {
                let mut text = String::new();
                crate::syntax::write_faces(&mut text, set);
                text
            }
            // (in a call with no name of its own, by the set's alone)
            false => Some(public_path(&abs)).filter(|p| !p.contains('#'))
                .unwrap_or_else(|| set.name.text.clone()),
        };
        let q = Query { set: set.clone(), abs, called, scope: scope.clone(), at: self.faces.at,
                        by: self.faces.judged.clone(),
                        copied: path.iter().any(|s| matches!(s, PathStep::Copy { .. })) };
        if !matches!(self.query(&q, false), Settled::Made) {
            self.aside.queries.push(q);
        }
    }

    /// Every set of faces set aside that can be made now, made: one is of another, or names it, so
    /// until none more is.
    pub(super) fn settle_queries(&mut self) {
        loop {
            let before = self.aside.queries.len();
            for q in std::mem::take(&mut self.aside.queries) {
                if !matches!(self.query(&q, false), Settled::Made) {
                    self.aside.queries.push(q);
                }
            }
            if self.aside.queries.len() == before {
                return;
            }
        }
    }

    /// Each set written in a block over the document's that no copy of it put a face in (W116).
    fn say_empty(&mut self) {
        for (at, m) in std::mem::take(&mut self.faces.empty) {
            if let Some(m) = m {
                self.once(Code::W116, at, m);
            }
        }
    }

    /// The sets of faces nothing more can make: each whose solid the elaborator is to name the
    /// faces of asked for, sets that read one another said, and any other refused as it is.
    pub(super) fn last_queries(&mut self) {
        self.say_empty();
        let mut left = std::mem::take(&mut self.aside.queries);
        while !left.is_empty() {
            let names: BTreeSet<String> = left.iter().map(|q| q.abs.clone()).collect();
            let before = left.len();
            for q in std::mem::take(&mut left) {
                match self.query(&q, true) {
                    Settled::Reads(set) if names.contains(&set) => left.push(q),
                    // of a set that waits, or was refused
                    Settled::Reads(set) => {
                        if let Some(w) = self.faces.waiting.iter().find(|w| w.set == set).cloned() {
                            self.waits(&q, w.solid);
                        }
                    }
                    Settled::Waits(solid) => self.waits(&q, solid),
                    Settled::Not(code, span, m) => self.once(code, span, m),
                    Settled::Missing(r, sc, why) => self.checks.missing.push((r, *sc, why)),
                    Settled::Made => {}
                }
            }
            if left.len() == before {
                // each reads another of them
                for q in left {
                    let m = format!("`{}` is defined in terms of itself", q.called);
                    self.once(Code::E003, q.set.span, m);
                }
                return;
            }
        }
    }

    /// **The claims over a set of faces** (#993), `claim every b in S.faces: COND`, each read as a
    /// set's own condition is but of no face asking: once every set is made, for its lists to be
    /// had, and the claim kept for the drawing solved (`Expansion::face_claims`).
    pub(super) fn claim_faces(&mut self) {
        self.faces.claiming = true;
        for c in std::mem::take(&mut self.aside.claims) {
            let vals = Vals::over(c.scope.vals.clone());
            let mark = std::mem::replace(&mut self.faces.at, c.at);
            if let Some((at, m)) = self.no_faces_asked(&[&c.text], &c.scope, None, c.span) {
                self.once(Code::E103, at, m);
                self.faces.at = mark;
                continue;
            }
            if self.prog.owns(c.span) {
                self.compared_past(&[&c.text], &vals, &c.scope, None, c.span);
            }
            let mut heard = self.ask_faces(&[&c.text], &vals, &c.scope, None, &Overs::default(), c.span);
            let misnamed = self.misnamed(&[&c.text], &vals, &c.scope, None, false);
            if let Some((r, sc, why)) = heard.past_set.take().or(misnamed) {
                self.checks.missing.push((Ref { span: self.said_at(c.span, c.at), ..r }, sc, why));
                self.faces.at = mark;
                continue;
            }
            // of a set that waits, or was refused where it is written
            let unmade = heard.unmade.as_ref()
                .and_then(|set| self.faces.waiting.iter().find(|w| w.set == *set));
            let solid = unmade.map(|w| w.solid.clone())
                .or_else(|| heard.unnamed.clone().filter(|_| heard.decided.is_err()));
            if let Some(solid) = solid {
                self.faces.repeats.insert(solid.clone());
                self.faces.waiting.push(Waiting { set: String::new(), called: c.text, solid,
                                                  at: c.span });
            } else {
                // judged by itself: no set of it turns, and no statement selects by it
                let read = heard.reads.drain(..).find_map(|r| match r {
                    super::FaceRead::Every(read) => Some(read),
                    _ => None,
                });
                (heard.truth, heard.faced) = (None, false);
                heard.apart.clear();
                if let (Some(_), Some(read)) = (self.hear(heard, c.span, &c.text), read) {
                    self.face_claims.push(super::FacesClaimed {
                        text: c.text, span: c.span, stmt: c.stmt, read,
                    });
                }
            }
            self.faces.at = mark;
        }
        self.faces.claiming = false;
    }

    fn waits(&mut self, q: &Query, solid: String) {
        self.faces.repeats.insert(solid.clone());
        self.faces.waiting.push(Waiting { set: q.abs.clone(), called: q.called.clone(), solid,
                                          at: q.set.span });
    }

    /// What a block over faces under the application `by` ran over, kept once (#962).
    pub(super) fn ran_over(&mut self, by: &super::By, list: Listing) {
        let blocks = &mut self.selecting(by).blocks;
        let block = (list.solid, list.called, list.faces);
        if !blocks.contains(&block) {
            blocks.push(block);
        }
    }

    /// **Why the `when` `b` is refused, asking of faces** (E100, #993): what a condition asks of
    /// them — `meets`, how one lies, `in`, which of them two names are — is a set of faces' to ask,
    /// and a `when` decides on numbers, or on which of what is drawn two names are.
    pub(super) fn asks_faces(&self, b: &crate::syntax::Block, scope: &Scope) -> Option<String> {
        let c = crate::expr::parse_face_condition_in(&b.count, self.units).ok()?;
        let measured = c.measures();
        let mut names = c.compared();
        names.extend(measured.iter().filter(|(m, _)| m.of_a_face())
            .flat_map(|(_, of)| of).map(|n| (n.as_str(), false)));
        if names.is_empty() {
            return None;
        }
        let alias = Lazy::new(self);
        let face = |n: &str| self.look(&alias).find(&Ref::dotted(n, Span::default()), scope)
            .is_some_and(|(abs, rest)| self.is_face_set(&abs)
                || !rest.is_empty() && self.names_solid(&abs));
        names.iter().find(|(n, asks)| *asks || face(n))?;
        // the face a set would be asked for: a name of one step, as a block calls it
        let set = |n: &str| self.look(&alias).find(&Ref::dotted(n, Span::default()), scope)
            .is_some_and(|(abs, _)| self.is_face_set(&abs));
        let var = names.iter().map(|(n, _)| *n).find(|n| !n.contains('.') && face(n) && !set(n))
            .unwrap_or("a");
        Some(format!(
            "`{}` asks of faces, and a `when` no longer does: it is a set of them that is asked, \
             `chosen := {{ {var} | {var} in X.faces; {} }}`, `X` the solid or the path they are \
             faces of, and `repeat {var} in chosen` runs over it", b.count, b.count))
    }

    /// **What is run over as faces, or as edges, and has none** (#1892): `r`, read in `sc`, which
    /// names `abs`.  A set of the points of a face, `side := { a | a in part.block.r }`, wants
    /// `.faces`, and is said where it is defined: any other reading of it, a distance from it say,
    /// is right, so only what runs over it tells.  Anything else a word was given is said at its
    /// use, never at the word's own line; `None` for a name read where it is written.
    pub(super) fn no_faces(&self, r: &Ref, sc: &Scope, abs: &str, alias: &dyn super::resolve::Aliases)
        -> Option<(Span, String)> {
        self.points_of_faces(abs, alias).map(|p| (p.span, format!("`{}` is a set of points, those \
            in `{}`, and it is run over as a set of faces, which is of `.faces`: write `{}`",
            p.name, p.of, p.faces))).or_else(|| {
            let given = super::apply::given_a_word(&self.aliases, &self.words.use_aliases, r, sc)?;
            let whole = self.look(alias).find(r, sc).is_some_and(|(_, rest)| rest.is_empty());
            if let Some(what) = whole.then(|| self.edges_of(abs, alias)).flatten() {
                return Some((given.span, takes_faces(&given, &what)));
            }
            let what = match self.sets.made.contains_key(abs) {
                true => "is a set of points, and the word it is given to runs over faces or edges",
                false => "has no faces nor edges, and the word it is given to runs over them",
            };
            Some((given.span, format!("`{}` {what}: name a solid or a path past one \
                (`part.plate.near`), a set of faces (`{{ a | a in part.faces; … }}`), or a chain",
                ref_text(&given))))
        })
    }

    /// **A list or a group a word was given and takes the body of** (`A.body`, #1917), which has
    /// none: where the use wrote it, and why it is refused.  `None` for any other reference.
    pub(super) fn no_body(&self, r: &Ref, sc: &Scope, alias: &dyn super::resolve::Aliases)
        -> Option<(Span, String)> {
        let mut whole = r.clone();
        let of_it = match whole.path.pop()? {
            Seg::Member(m) => m == Member::Body,
            Seg::Field(f) => Member::of(&f.text) == Some(Member::Body),
            _ => false,
        };
        let (abs, rest) = self.look(alias).find(&whole, sc).filter(|_| of_it)?;
        (rest.is_empty() && self.group_names.contains(&abs))
            .then(|| self.no_faces(&whole, sc, &abs, alias)).flatten()
    }

    /// The set `abs`, where the document writes it as the points of a solid's faces: where it is
    /// written, and what to write for the faces themselves.
    fn points_of_faces(&self, abs: &str, alias: &dyn super::resolve::Aliases) -> Option<PointsOf> {
        let site = self.sets.made.get(abs)?;
        let (name, lit) = (site.written()?, site.lit());
        let p = &lit.bound.text;
        let (first, more) = lit.body.split_first()?;
        let StmtKind::Relation(rel) = &first.kind else { return None };
        let w = rel.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Set
            && w.ops.len() == 2 && ref_text(&w.ops[0]) == *p
            && matches!(w.side(), Some((crate::syntax::Cmp::Le, None))))?;
        let (of, rest) = self.look(alias).find(&w.ops[1], site.scope())?;
        if !self.names_solid(&of) || parted(&rest).1.is_some() {
            return None;
        }
        let x = ref_text(&w.ops[1]);
        let more = if more.is_empty() { "" } else { "; …" };
        Some(PointsOf { span: lit.span, name: name.to_string(),
                        faces: format!("{name} := {{ {p} | {p} in {x}.faces{more} }}"), of: x })
    }

    /// What `abs` is, where a block runs over it and gives no face (#1908): a chain or a face
    /// drawn, whose edges are walked, or a list with something in it that is no face.
    fn edges_of(&self, abs: &str, alias: &dyn super::resolve::Aliases) -> Option<String> {
        let drawn = |abs: &str| match self.links_of(abs) {
            Some(_) => Some("a chain".to_string()),
            None => self.part_kind(abs, &[]).filter(|k| *k != crate::model::EntKind::Solid)
                .map(|k| k.a().to_string()),
        };
        if self.part_kind(abs, &[]) == Some(crate::model::EntKind::Face) {
            return Some("a face drawn, of no solid".to_string());
        }
        if self.links_of(abs).is_some() {
            return drawn(abs);
        }
        (0..).map_while(|k| alias.alias(&format!("{abs}.{k}"))).find_map(|of| {
            let what = match self.names_solid(&of) && self.part_kind(&of, &[]).is_some() {
                true => crate::model::EntKind::Solid.a().to_string(),
                false => drawn(&of)?,
            };
            Some(format!("a list, and `{}` in it is {what}", public_path(&of)))
        })
    }

    /// **A block a word runs over a chain's edges, and asks of faces** (#1908): `loop round(r) B`,
    /// whose word runs over what it is given, an edge as well as a face, and asks which faces of
    /// `B` each meets.  Where the use wrote it and why it is refused, before a copy is made, so it is
    /// never said at the word's own line; `None` for a block that asks nothing of its edges.
    pub(super) fn edges_asked(&self, b: &crate::syntax::Block, sc: &Scope,
        alias: &dyn super::resolve::Aliases) -> Option<(Span, String)> {
        fn asks(body: &[crate::syntax::Stmt], var: &str, units: crate::units::Units) -> bool {
            body.iter().any(|st| match &st.kind {
                StmtKind::Faces(s) => s.conds.iter().any(|(c, _)| {
                    let c = crate::expr::parse_face_condition_in(c, units);
                    let Ok(c) = c else { return false };
                    let mut of = Vec::new();
                    asked_of(&c, &mut Vec::new(), &mut of);
                    of.iter().any(|(n, by)| *n == var && !matches!(by, crate::expr::Cond::Cmp(..)))
                }),
                StmtKind::Block(b) => asks(&b.body, var, units),
                _ => false,
            })
        }
        b.over.as_ref()?.walks().find_map(|(var, r)| {
            let given = super::apply::given_a_word(&self.aliases, &self.words.use_aliases, r, sc)?;
            let (abs, rest) = self.look(alias).find(r, sc)?;
            let what = self.edges_of(&abs, alias).filter(|_| rest.is_empty())?;
            asks(&b.body, &var.text, self.units)
                .then(|| (given.span, takes_faces(&given, &what)))
        })
    }

    /// **What `conds` ask of as faces and is none** (#1908), where what to write instead is known:
    /// what a word was given, said at its use as it is where it is run over (`no_faces`), and a set
    /// of the points of faces (`side := { a | a in part.block.r }`), said at `at`, where the
    /// condition stands.
    fn no_faces_asked(&self, conds: &[&str], sc: &Scope, bound: Option<&str>, at: Span)
        -> Option<(Span, String)> {
        let alias = Lazy::new(self);
        conds.iter().find_map(|text| {
            let c = crate::expr::parse_face_condition_in(text, self.units).ok()?;
            let mut of = Vec::new();
            asked_of(&c, &mut bound.into_iter().collect(), &mut of);
            of.into_iter().find_map(|(n, by)| {
                let r = Ref::indexed(n, Span::default());
                let (abs, rest) = self.look(&alias).find(&r, sc)?;
                if self.is_face_set(&abs) || self.names_solid(&abs) {
                    return None;
                }
                // two things drawn are compared whatever they are: only a set of the points of
                // faces, itself, is told what was meant
                let compared = matches!(by, crate::expr::Cond::Cmp(..));
                if compared && (self.points_of_faces(&abs, &alias).is_none()
                    || !matches!(&rest[..], [] | [_]) || rest.iter().any(|f| f != FACES)) {
                    return None;
                }
                let given = super::apply::given_a_word(&self.aliases, &self.words.use_aliases,
                                                       &r, sc);
                let Some(given) = given else {
                    let p = self.points_of_faces(&abs, &alias)?;
                    return Some((at, p.asked(n.strip_suffix(".faces").unwrap_or(n), by)));
                };
                if self.points_of_faces(&abs, &alias).is_some() || self.group_names.contains(&abs) {
                    return self.no_faces(&r, sc, &abs, &alias);
                }
                let what = self.edges_of(&abs, &alias).or_else(|| match self.sets.made.get(&abs) {
                    Some(_) => Some("a set of points".to_string()),
                    None => self.part_kind(&abs, &[]).map(|k| k.a().to_string()),
                })?;
                Some((given.span, takes_faces(&given, &what)))
            })
        })
    }

    /// Whether `abs` is a set of faces, made or not.
    pub(super) fn is_face_set(&self, abs: &str) -> bool { self.faces.sets.contains_key(abs) }

    /// `rest`, read past solid `abs`, without the member `.faces` where it ends in it: a face the
    /// solid lists under that name is itself.
    pub(super) fn past_faces<'r>(&self, abs: &str, rest: &'r [String]) -> &'r [String] {
        match rest.split_last() {
            Some((last, path)) if last == FACES && !self.faces.given.get(abs)
                .is_some_and(|g| g.paths.iter().any(|f| f.matches(rest))) => path,
            _ => rest,
        }
    }

    /// The faces `rest` read past `abs` names, asked under the prefix `at`: a solid's by a path
    /// (`FacePath::listed_by`), or a set's.  `None` where it names no faces, or none yet.  A face two of
    /// the names are of is listed once, by the first of them (#1930): a set holds a thing once.  A claim's
    /// list has each name, told apart where the claim is judged (`EveryRead::each`).
    pub(super) fn listing(&self, abs: &str, rest: &[String], at: &str) -> Option<Listing> {
        let rest = self.past_faces(abs, rest);
        if let Some(set) = self.faces.sets.get(abs) {
            let set = set.as_ref().filter(|_| rest.is_empty())?;
            return Some(Listing { solid: set.solid.clone(), called: set.called.clone(),
                                  faces: set.faces.clone(), nothing: None, within: set.within });
        }
        let given = self.faces.given.get(abs)?;
        let paths = &given.paths;
        let mut met = BTreeSet::new();
        let faces: Vec<String> = paths.iter().filter(|f| f.listed_by(rest, at))
            .map(|f| (given.layers.layer(at, &[f]), f.text()))
            .filter(|(layer, f)| self.faces.claiming || self.flush(abs, given, *layer).and_then(|x| x.shared(f))
                .is_none_or(|face| met.insert((*layer, face))))
            .map(|(_, f)| f).collect();
        let nothing = faces.is_empty().then(|| names_no_face(abs, rest, paths)).flatten();
        let called = std::iter::once(abs).chain(rest.iter().map(String::as_str))
            .collect::<Vec<_>>().join(".");
        Some(Listing { solid: abs.to_string(), called, faces, nothing, within: None })
    }

    /// Whether the set of faces `abs` holds the face at place `k` of the list of solid `solid`:
    /// `None` where it is not made.
    pub(super) fn in_set(&self, abs: &str, solid: &str, k: Option<usize>) -> Option<bool> {
        let set = self.faces.sets.get(abs)?.as_ref()?;
        Some(set.solid == solid && k.is_some_and(|k| set.places.contains(&k)))
    }

    /// **One set of faces made**, where it can be: nothing is kept of a try that does not make it,
    /// but for the `last`, whose refusal is said with what it read.
    fn query(&mut self, q: &Query, last: bool) -> Settled {
        let of = &q.set.of;
        let sc = Scope { access: self.access.clone(), ..q.scope.clone() };
        let alias = Lazy::new(self);
        let Some((abs, rest)) = self.look(&alias).find(of, &sc) else {
            let why = self.look(&alias).missing(of, &sc);
            return Settled::Missing(of.clone(), Box::new(sc), why);
        };
        if let Some(why) = self.no_faces_past(&abs, &rest) {
            let r = Ref { span: self.said_at(of.span, q.at), ..of.clone() };
            return Settled::Missing(r, Box::new(sc), why);
        }
        let Some(list) = self.listing(&abs, &rest, sc.prefix()) else {
            return match self.faces.sets.get(&abs) {
                Some(None) => Settled::Reads(abs),
                _ if self.names_solid(&abs) => Settled::Waits(abs),
                _ => {
                    let (at, m) = self.no_faces(of, &sc, &abs, &alias).unwrap_or_else(|| (of.span,
                        format!("`{0}.faces` is no solid's faces: a set of faces is of a solid \
                            (`part.faces`), of a path naming faces of one (`part.plate.faces`), or \
                            of another such set", ref_text(of))));
                    Settled::Not(Code::E103, at, m)
                }
            };
        };
        drop(alias);
        let conds: Vec<&str> = q.set.conds.iter().map(|(c, _)| c.as_str()).collect();
        let vals = Vals::over(sc.vals.clone());
        let bound = Some(q.set.bound.text.as_str());
        let unasked = list.faces.is_empty() && list.nothing.is_none();
        if let Some((r, sc, why)) = self.misnamed(&conds, &vals, &sc, bound, unasked) {
            let r = Ref { span: self.said_at(q.set.span, q.at), ..r };
            return Settled::Missing(r, Box::new(sc), why);
        }
        if let Some((at, m)) = self.no_faces_asked(&conds, &sc, bound, q.set.span) {
            return Settled::Not(Code::E103, at, m);
        }
        if self.prog.owns(q.set.span) {
            self.compared_past(&conds, &vals, &sc, bound, q.set.span);
        }
        self.make_set(q, &sc, list, last)
    }

    /// Whether `abs` names a solid the elaborator can name the faces of: declared, or given.
    pub(super) fn names_solid(&self, abs: &str) -> bool {
        self.faces.solids.contains(abs) || self.solid_named(abs)
            || self.standard.given.gives(abs)
    }

    /// The set `q` of the faces `list`, its conditions asked of each.
    fn make_set(&mut self, q: &Query, sc: &Scope, list: Listing, last: bool) -> Settled {
        let conds: Vec<&str> = q.set.conds.iter().map(|(c, _)| c.as_str()).collect();
        let mark = std::mem::replace(&mut self.faces.at, q.at);
        let name = &q.set.bound.text;
        // only the faces that meet the one a condition asks `a meets b` of (#994)
        let adjacent = conds.iter().find_map(|c| {
            let cond = crate::expr::parse_face_condition_in(c, self.units).ok()?;
            let other = super::expand::met_by(&cond, name)?.to_string();
            self.apart_from(&other, sc, sc.prefix(), &list.solid, &list.faces)
        });
        let skip: BTreeSet<usize> = adjacent.iter().flat_map(|(_, a)| a).map(|&(k, _)| k as usize)
            .collect();
        let vals = Vals::over(sc.vals.clone());
        let mut asked: Vec<(usize, Heard)> = Vec::new();
        let over = Overs::default();
        for (k, f) in list.faces.iter().enumerate().filter(|(k, _)| !skip.contains(k)) {
            let face = format!("{}.{f}", list.solid);
            let heard = self.ask_faces(&conds, &vals, sc, Some(Bound { name, face: &face }), &over,
                                       q.set.span);
            if let Err((code, m)) = &heard.decided {
                if let Some((r, sc, why)) = heard.past_set {
                    self.faces.at = mark;
                    let r = Ref { span: self.said_at(q.set.span, q.at), ..r };
                    return Settled::Missing(r, Box::new(sc), why);
                }
                if let Some(set) = heard.unmade {
                    self.faces.at = mark;
                    return Settled::Reads(set);
                }
                if let Some(solid) = heard.unnamed {
                    self.faces.at = mark;
                    return Settled::Waits(solid);
                }
                if !last {
                    self.faces.at = mark;
                    return Settled::Not(*code, q.set.span, m.clone());
                }
            }
            asked.push((k, heard));
        }
        // what it read is kept with it, and it is made
        if let Some((face, apart)) = adjacent {
            self.prune(q, &list.solid, face, &list.faces, apart);
        }
        let sure = asked.iter().all(|(_, h)| h.decided.is_ok() && !h.unread && h.unbuilt.is_empty());
        let off = asked.iter().flat_map(|(_, h)| &h.reads).filter_map(|r| match r {
            super::FaceRead::Through(t) => Some(t.held),
            _ => None,
        }).reduce(|a, b| a || b) == Some(false);
        let nearest = asked.iter().min_by_key(|(_, h)| h.held.iter().filter(|x| !**x).count())
            .map(|(k, h)| (*k, h.held.clone(), h.broken_by.clone()));
        let mut made = Vec::new();
        let mut refused = false;
        let was = std::mem::replace(&mut self.faces.judged, q.by.clone());
        for (k, heard) in asked {
            match self.hear(heard, q.set.span, &q.called) {
                Some(true) => made.push(k),
                Some(false) => {}
                None => refused = true,
            }
        }
        self.faces.judged = was;
        self.faces.at = mark;
        if refused {
            // said, or to be asked again: what reads it is unmade with it
            return Settled::Made;
        }
        // an application's blocks over faces range over what a set in one is chosen of (#962)
        let within = q.copied && self.faces.selecting.get(&q.by.nth)
            .is_some_and(|s| !s.blocks.is_empty());
        // a module's set is its word's affair, whose statement here is judged as it stands (W120)
        let ours = self.prog.owns(q.set.span);
        if let Some((code, m)) = &list.nothing {
            let at = if within || !ours { q.at } else { q.set.span };
            self.once(*code, at, m.clone());
            self.selecting(&q.by).unsure |= within || !ours;
        } else if q.copied {
            // one that is empty in some copies is an answer; in all of them, a set the document
            // writes in its own statement chose nothing
            if q.at.lo <= q.set.span.lo && q.set.span.hi <= q.at.hi {
                let m = (made.is_empty() && sure && !off && !list.faces.is_empty()).then(|| format!(
                    "`{}` holds none of the faces of `{}` in any copy of the block it is written \
                     in, so nothing is made of it",
                    if q.set.name.text.starts_with('#') { &q.called } else { &q.set.name.text },
                    public_path(&list.called)));
                let said = self.faces.empty.entry(q.set.span).or_insert_with(|| m.clone());
                if m.is_none() {
                    *said = None;
                }
            }
        // a point on no face is said with how far off it is (W122)
        } else if ours && made.is_empty() && sure && !off && !list.faces.is_empty() {
            let m = self.holds_none(q, &list, nearest);
            self.once(Code::W116, q.set.span, m);
        }
        if within && !list.faces.is_empty() {
            self.ran_over(&q.by, Listing { faces: list.faces.clone(), called: list.called.clone(),
                                           solid: list.solid.clone(), nothing: None, within: None });
        }
        let faces: Vec<String> = made.iter().map(|&k| list.faces[k].clone()).collect();
        let index = self.faces.index.get(&list.solid);
        let places = faces.iter().filter_map(|f| index?.get(f).copied()).collect();
        let given = self.faces.given.get(&list.solid);
        // read in the layer the set is, as its conditions are; and again where the drawing solves,
        // the solid not built where it stands now
        let several = given.is_some_and(|g| several(g, &faces, sc.prefix()));
        if faces.len() > 1 && given.is_some_and(|g| matches!(&g.read, Err(Unread::Unbuilt(..) | Unread::Uncut(..)))) {
            self.faces.unread.insert(q.at);
        }
        let made = Members { solid: list.solid, called: q.called.clone(), faces, places, several,
                             within: within.then_some(q.by.nth) };
        self.faces.sets.insert(q.abs.clone(), Some(made));
        Settled::Made
    }

    /// Why the set `q` of the faces `list` holds none (W116): the face nearest being in it, by how
    /// many of the conditions it breaks, and which.
    fn holds_none(&self, q: &Query, list: &Listing, nearest: Option<Near>) -> String {
        let of = public_path(&list.called);
        let head = format!("`{}` holds none of the faces of `{of}`, so nothing is made of it",
                           q.called);
        let Some((k, held, by)) = nearest else { return head };
        let broken: Vec<String> = q.set.conds.iter().zip(held.iter().zip(by)).filter(|(_, (h, _))| !**h)
            .map(|((c, _), (_, by))| match by {
                // which of the others it is that breaks it
                Some((b, face)) => format!("`{c}` (`{b}` being {})", face_quoted(&face)),
                None => format!("`{c}`"),
            }).collect();
        format!("{head}: the nearest to it is {}, of which {} not hold",
                face_quoted(&format!("{}.{}", list.solid, list.faces[k])),
                match broken.len() {
                    1 => format!("{} does", broken[0]),
                    _ => format!("{} do", crate::vocab::all_of(&broken)),
                })
    }

    /// The prefix the copies of a block at `scope`, statement `id`, are read under.
    pub(super) fn copy_prefix(scope: &Scope, id: u32) -> String {
        format!("{}0.", keys::block(scope.prefix(), id))
    }

    /// **The faces of `listed` that `meets` reads apart from the face `y` names** (#994), by place
    /// with the layer each was read in under the prefix `at`, and that face by its name from the
    /// solid: never the first, which is asked whatever it meets, so a condition that cannot be
    /// decided is said.  `None` where `y` is no face of `solid`, its boundary cannot say, or every
    /// face meets it.
    pub(super) fn apart_from(&self, y: &str, sc: &Scope, at: &str, solid: &str, listed: &[String])
        -> Option<(String, Vec<(u32, u32)>)> {
        if listed.len() < 2 {
            return None;
        }
        let y = self.stands_for(&Ref::dotted(y, Span::default()), sc, &Lazy::new(self))?;
        let (of, ry, py, given) = self.face(&y)?;
        if of != solid {
            return None;
        }
        let layered = given.read.as_ref().ok()?;
        let index = self.faces.index.get(solid)?;
        let mut apart = Vec::new();
        for (k, rz) in listed.iter().enumerate().skip(1) {
            let pz = &given.paths[*index.get(rz)?];
            let layer = given.layers.layer(at, &[py, pz]);
            if !layered.meets(layer).meets(ry, rz) {
                apart.push((k as u32, layer as u32));
            }
        }
        (!apart.is_empty()).then(|| (ry.to_string(), apart))
    }
}
