//! **A spline over curves is a sheet** (Solvent [0.235]): `side := spline(keel, w1, w2, sheer)
//! knots [...]`, each item a spline of as many control points over the same knots and weights, is
//! the tensor-product surface `S(u, v) = Σᵢ Nᵢ(v) cᵢ(u)` — a spline whose control points are
//! curves, as a loftsman's waterlines are faired into a hull.  Since every item reads one basis
//! along `u`, the surface is `Σⱼ Mⱼ(u) rⱼ(v)`: its **rails** `rⱼ`, each the spline (the sheet's
//! knots and weights) over the items' `j`-th control points, run up through the curves.
//!
//! It is short for ordinary splines and relations, made here once every curve is known (a body is
//! a set: the sheet may be written before its curves):
//!
//! * a rail `side.r0` … `side.rn` for each control point of the items — a spline over control
//!   points drawn in planes of their own is a curve in space (0.234);
//! * and `sec := side at v` is the curve of the sheet at `v` — its control points `sec.k0` …
//!   `sec.kn`, each `sec.kj coincident(t == v) side.rj`, drawn where `sec` is (in a plane where it
//!   is written in one), and `sec := spline(sec.k0, …, sec.kn)` over the items' knots and weights.
//!   So a face family's station reads it: `in lv { sec := side at v … f := face(sec, …) }` and
//!   `solid({ p | some v: p in f at v })` sweep the sheet's sections.  A rail over the control
//!   points another rail is over is the same curve, so curves read at one roll in one plane share
//!   their point on it: a port and a starboard side meeting at the stem close a face.
//! * Over two curves the sheet is ruled (0.237): each rail the line between the two items' `j`-th
//!   control points, so the curve at `v` is the loft between two sections (a spline is cubic, and
//!   two items could make no rail else); it takes no knots or weights.
//!
//! * Over two **edges**, each a line or an arc (#243, [0.379]), it is ruled too, between the edges
//!   as they are written: corner to corner, and between the corners by the weights of an arc.  An
//!   arc is a cubic of four control points over weights its angle gives, a line beside it a cubic
//!   over the same weights, and each control point is joined to the other edge's.  The two inner
//!   ones an edge has are points `side.a1`, `side.a2` (`side.b1`, …) in its own plane, held to it
//!   by `CKind::ArcPole` or `CKind::LinePole`; a curve read of the sheet is a spline whose weights
//!   are the arc's (`SplineE::beside`).  Two lines need none of it: two rails, and the line between.
//! * **A point the block holds on a straight rail, in the plane a curve is read in, is the curve's
//!   point there** ([0.379], `Walk::held_on_rails`): the rail crosses the plane once, so there is
//!   one point to draw.  Its place is what the block states of it, and the reading states none.
//!
//! Refused (E103): an item that is no spline, or a spline through a chain's corners (its control
//! points are made, not named); items of different numbers of control points, knots or weights;
//! a sheet read at anything but a number of its rails' parameter.

use super::*;
use crate::constraints::CKind;
use crate::model::EntKind;
use crate::syntax::{Arg, AtRef, DeclName, OpArg, Relation, RelationForm, Seg, Written};

/// A spline whose items may be curves, set aside: the declaration, where the walk met it, and
/// the prefix its name takes.  An item was a curve when it was met, or was not yet named: it is a
/// sheet or a spline once every name is known.
pub(super) struct Sheet {
    pub(super) d: Decl,
    pub(super) st: Stmt,
    pub(super) scope: Scope,
    pub(super) path: Vec<PathStep>,
    pub(super) prefix: String,
}

impl Sheet {
    /// The absolute name declared.
    fn name(&self) -> String {
        format!("{}{}", self.prefix, self.d.name.key().text)
    }
}

/// What is made once every curve is known: a spline set aside, and what is mirrored by name.
enum Curves {
    Spline(Sheet),
    Image(super::reflected::Reflection),
}

impl Curves {
    /// The absolute name declared.
    fn name(&self) -> String {
        match self {
            Curves::Spline(s) => s.name(),
            Curves::Image(m) => m.name(),
        }
    }

    /// What it is made over, each with the scope it is read in.
    fn reads(&self) -> impl Iterator<Item = (&Ref, &Scope)> {
        let (kids, source, sc) = match self {
            Curves::Spline(s) => (&s.d.children[0][..], None, &s.scope),
            Curves::Image(m) => (&[][..], Some(m.source()), &m.scope),
        };
        kids.iter().filter_map(|k| match k {
            Kid::Ref(r) => Some(r),
            _ => None,
        }).chain(source).map(move |r| (r, sc))
    }
}

/// A reading at an instant whose source may be a sheet (`side at v`), kept until the readings
/// are settled: its declaration, where it was met, and its reading's index.
pub(super) struct SheetRead {
    pub(super) d: Decl,
    pub(super) st: Stmt,
    pub(super) scope: Scope,
    pub(super) path: Vec<PathStep>,
    pub(super) prefix: String,
    pub(super) k: usize,
}

/// A sheet once made: the absolute name, how many control points each item has, and the items'
/// knots and weights (along `u`), which a curve read of it at an instant is drawn over.
#[derive(Clone, Debug)]
pub(super) struct Made {
    pub(super) poles: usize,
    pub(super) knots: Option<Vec<f64>>,
    pub(super) weights: Option<Vec<crate::syntax::Weight>>,
    /// The first item's control points by absolute name, where a curve read of the sheet is
    /// seeded: the sheet at the start of its rails' domain.
    pub(super) seeds: Vec<String>,
    /// The two edges it runs between, by absolute name, where one is an arc: whose weights a curve
    /// read of it takes.
    pub(super) beside: Option<[String; 2]>,
    /// Each rail's control points by absolute name: two rails over the same points are one
    /// curve, so the curves read of them at one roll share the point there.
    pub(super) columns: Vec<Vec<String>>,
}

/// What an item of a spline names, so far as the walk has gone.
enum Item {
    Curve,
    Other,
    Unknown,
}

/// The points a block holds on sheets' straight rails: by the rail's two ends and the plane the
/// point is drawn in, each its absolute name.
pub(super) type OnRails = BTreeMap<(Vec<String>, String), String>;

/// The end of an edge a walk leaves it by (`k` 1) or enters it at (0), as its kind names it.
fn end_of(kind: EntKind, k: usize) -> &'static str {
    match kind {
        EntKind::Arc => ["start", "end"][k],
        _ => ["p1", "p2"][k],
    }
}

/// `a word(args) b`, said at `at`.
fn infix(word: &str, ops: [Ref; 2], args: Vec<OpArg>, at: Span) -> Relation {
    Relation::of(RelationForm::Written(Written {
        word: Name { text: word.to_string(), span: at },
        fixity: crate::constraints::Fixity::Infix,
        ops: ops.to_vec(),
        args,
        span: at,
        rates: Vec::new(),
        lowered: crate::syntax::Lowered::No,
    }))
}

impl Walk<'_> {
    /// The absolute name `r` reads in `scope`, where it names a declaration in full.
    pub(super) fn named_in_full(&self, alias: &BTreeMap<String, String>, r: &Ref, scope: &Scope)
        -> Option<String> {
        let (t, rest) = self.look(alias).find(r, scope)?;
        Some(std::iter::once(t).chain(rest).collect::<Vec<_>>().join("."))
    }

    /// The spline declared as `abs` and the scope it was written in, as the walk has made it.
    fn spline_named(&self, abs: &str) -> Option<(Decl, Scope)> {
        self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Spline && d.name.key().text == abs =>
                Some((d.clone(), sc.clone())),
            _ => None,
        })
    }

    /// Whether `abs` is a spline through a chain's corners not yet made.
    fn fit_named(&self, abs: &str) -> bool {
        self.aside.fits.iter().any(|f| format!("{}{}", f.prefix, f.d.name.key().text) == abs)
    }

    /// Whether `abs` is a curve set aside until what it is made of is named: a spline through a
    /// chain's corners, one over items not all told yet, or a curve's image.
    pub(super) fn curve_waiting(&self, abs: &str) -> bool {
        self.fit_named(abs) || self.aside.sheets.iter().any(|s| s.name() == abs)
            || self.aside.reflections.iter().any(|m| m.name() == abs)
    }

    /// Whether any is.
    pub(super) fn curves_waiting(&self) -> bool {
        !(self.aside.fits.is_empty() && self.aside.sheets.is_empty()
            && self.aside.reflections.is_empty())
    }

    /// What `r` names: a curve, anything else, or nothing yet.
    fn item(&self, alias: &BTreeMap<String, String>, r: &Ref, scope: &Scope) -> Item {
        match self.named_in_full(alias, r, scope) {
            None => Item::Unknown,
            Some(abs) if self.spline_names.contains(&abs) || self.fit_named(&abs) => Item::Curve,
            // one set aside itself, a spline over what was not named yet or an image, is told
            // when it is made
            Some(abs) if self.aside.sheets.iter().any(|s| s.name() == abs)
                || self.aside.reflections.iter().any(|m| m.name() == abs) => Item::Unknown,
            Some(abs) if self.edge_names.contains_key(&abs) => Item::Curve,
            Some(abs) if self.names.contains(&abs) => Item::Other,
            // a member of an instance not walked yet
            Some(_) => Item::Unknown,
        }
    }

    /// **A spline met in the walk**: whether to set it aside as a sheet, or as one whose items
    /// are not all named yet (`true`), or to walk it now as the spline it is (`false`).
    pub(super) fn sheet_aside(&mut self, d: &Decl, st: &Stmt, scope: &Scope, path: &[PathStep],
                              prefix: &str) -> bool {
        if d.kind != EntKind::Spline || d.children.len() != 1 || self.aside.sheets_settling {
            return false;
        }
        let refs: Vec<&Ref> = d.children[0].iter().filter_map(|k| match k {
            Kid::Ref(r) => Some(r),
            _ => None,
        }).collect();
        if refs.len() != d.children[0].len() || refs.is_empty() {
            return false;
        }
        // read past no alias first: a spline over points the walk has met, the common case, is
        // told without the walk's aliases resolved
        let none = BTreeMap::new();
        if refs.iter().all(|r| matches!(self.item(&none, r, scope), Item::Other)) {
            return false;
        }
        let alias = self.alias_table();
        let items: Vec<Item> = refs.iter().map(|r| self.item(&alias, r, scope)).collect();
        let curve = items.iter().any(|i| matches!(i, Item::Curve));
        let unknown = items.iter().any(|i| matches!(i, Item::Unknown));
        if !curve && !unknown {
            return false;
        }
        self.aside.sheets.push(Sheet {
            d: d.clone(),
            st: st.clone(),
            scope: scope.clone(),
            path: path.to_vec(),
            prefix: prefix.to_string(),
        });
        true
    }

    /// Every spline set aside, now that its items are named: a sheet made, or the spline walked.
    pub(super) fn expand_sheets(&mut self) {
        self.aside.sheets_settling = true;
        let mut left: Vec<Curves> = std::mem::take(&mut self.aside.sheets).into_iter()
            .map(Curves::Spline)
            .chain(std::mem::take(&mut self.aside.reflections).into_iter().map(Curves::Image))
            .collect();
        while !left.is_empty() {
            let alias = self.alias_table();
            // a spline over a block's copies reads them one by one ([0.238])
            for c in &mut left {
                let Curves::Spline(s) = c else { continue };
                let kids = &mut s.d.children[0];
                *kids = std::mem::take(kids).into_iter().flat_map(|k| match &k {
                    Kid::Ref(r) => match self.copies_of(&alias, r, &s.scope) {
                        Some(copies) => copies.into_iter().map(Kid::Ref).collect(),
                        None => vec![k],
                    },
                    _ => vec![k],
                }).collect();
            }
            // one over curves set aside with it waits for those, whichever is written first; a
            // round in which all wait is one of curves over themselves, each refused as made
            let waiting: BTreeSet<String> = left.iter().map(Curves::name).collect();
            // — an instance's image for every one of the instance's own, and one of a member of an
            // image for that image
            let waits_for = |n: String| waiting.contains(&n)
                || waiting.range(format!("{n}.")..).next()
                    .is_some_and(|w| w.starts_with(&format!("{n}.")))
                || n.match_indices('.').any(|(k, _)| waiting.contains(&n[..k]));
            let waits = |c: &Curves| c.reads().any(|(r, sc)|
                self.named_in_full(&alias, r, sc).is_some_and(waits_for));
            let (later, now): (Vec<Curves>, Vec<Curves>) = left.into_iter().partition(waits);
            let (later, now) = if now.is_empty() { (now, later) } else { (later, now) };
            left = later;
            for c in now {
                match c {
                    Curves::Spline(s) => self.sheet(s),
                    Curves::Image(m) => self.reflect(m),
                }
            }
        }
        self.aside.sheets_settling = false;
    }

    /// One spline set aside: walked as a spline where no item is a curve, else its rails made.
    fn sheet(&mut self, s: Sheet) {
        let alias = self.alias_table();
        let refs: Vec<Ref> = s.d.children[0].iter().filter_map(|k| match k {
            Kid::Ref(r) => Some(r.clone()),
            _ => None,
        }).collect();
        let named: Vec<Option<String>> =
            refs.iter().map(|r| self.named_in_full(&alias, r, &s.scope)).collect();
        let curves: Vec<Option<(Decl, Scope)>> =
            named.iter().map(|n| n.as_deref().and_then(|n| self.spline_named(n))).collect();
        let edges: Vec<Option<EntKind>> = named.iter().map(|n| n.as_ref()
            .and_then(|n| self.edge_names.get(n).copied())).collect();
        if let ([a, b], [Some(ka), Some(kb)]) = (&refs[..], &edges[..]) {
            self.edge_sheet(&s, &alias, [a, b], [*ka, *kb]);
            return;
        }
        if curves.iter().all(Option::is_none) && edges.iter().all(Option::is_none) {
            // no item is a curve: the spline it was written as, walked where it waits no longer
            self.walk_decl(&s.d, &s.st, &s.scope, &s.scope.vals, &s.path, &s.prefix);
            return;
        }
        let at = s.d.name.span();
        // every item a spline named in full, of one number of control points, knots and weights
        let mut items = Vec::new();
        for ((r, n), c) in refs.iter().zip(&named).zip(&curves) {
            match c {
                Some(c) if c.0.children.len() == 1 && !c.0.children[0].is_empty() => items.push(c),
                _ => {
                    let what = if n.as_deref().is_some_and(|n| self.fit_named(n)) {
                        "a spline through a chain's corners, whose control points it makes"
                    } else {
                        "no spline"
                    };
                    self.err(Code::E103, r.span, format!("a sheet is a spline over curves, \
                        `spline(keel, w1, sheer)`, each a spline, or over two edges, each a line \
                        or an arc, and `{}` is {what}", ref_text(r)));
                    return;
                }
            }
        }
        let (first, _) = items[0];
        let poles = first.children[0].len();
        let weights = |d: &Decl| d.weights.as_ref().map(|w| w.iter().map(|w| w.value)
            .collect::<Vec<f64>>());
        for (r, (c, _)) in refs.iter().zip(&items).skip(1) {
            if c.children[0].len() != poles || c.knots != first.knots
                || weights(c) != weights(first) {
                self.err(Code::E103, r.span, format!("a sheet's curves share one basis — as many \
                    control points, the same knots and weights — and `{}` has {} control points \
                    where `{}` has {poles}, or other knots or weights", ref_text(r),
                    c.children[0].len(), ref_text(&refs[0])));
                return;
            }
        }
        // each item's control points as the sheet's scope reads them
        let mut columns: Vec<Vec<Ref>> = vec![Vec::new(); poles];
        let mut fulls: Vec<Vec<String>> = vec![Vec::new(); poles];
        let mut seeds = Vec::new();
        for (i, (c, sc)) in items.iter().enumerate() {
            for (j, k) in c.children[0].iter().enumerate() {
                let read = match k {
                    Kid::Ref(p) => self.link_read(&alias, p, sc, &s.scope),
                    _ => None,
                };
                let Some((full, local)) = read else {
                    self.err(Code::E103, at, format!("a sheet's curves are splines over named \
                        control points, and `{}`'s are not all ones `{}` can name",
                        c.name.key().text, s.d.name.key().text));
                    return;
                };
                if i == 0 {
                    seeds.push(full.clone());
                }
                fulls[j].push(full);
                columns[j].push(Ref::dotted(&local, at));
            }
        }
        // over two curves the sheet is ruled: each rail the line from one item's control point to
        // the other's, its parameter the sheet's across, and it takes no knots or weights
        let ruled = items.len() == 2;
        if ruled && (s.d.knots.is_some() || s.d.weights.is_some()) {
            self.err(Code::E103, at, format!("a sheet over two curves is ruled, its rails lines \
                from one curve's control points to the other's, and `{}` takes no knots or weights",
                s.d.name.key().text));
            return;
        }
        let own = s.d.name.key().text.clone();
        for (j, column) in columns.into_iter().enumerate() {
            let mut rail = s.d.clone();
            rail.name = DeclName::Written(Name { text: format!("{own}.r{j}"), span: at });
            rail.children = vec![column.into_iter().map(Kid::Ref).collect()];
            if ruled {
                rail.kind = EntKind::Line;
            }
            rail.annotations.roles.construction = true;
            self.walk_decl(&rail, &s.st, &s.scope, &s.scope.vals, &s.path, &s.prefix);
        }
        self.sheets.insert(format!("{}{own}", s.prefix), Made {
            poles,
            knots: first.knots.clone(),
            weights: first.weights.clone(),
            beside: None,
            seeds,
            columns: fulls,
        });
    }

    /// The absolute name of end `k` of the edge `abs`: the point its declaration names there, so
    /// two edges over one corner say it alike, else its own.
    fn corner_named(&self, alias: &BTreeMap<String, String>, abs: &str, kind: EntKind, k: usize)
        -> String {
        let own = format!("{abs}.{}", end_of(kind, k));
        let child = self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == abs => {
                // an arc's children are its centre, then its two ends
                let at = if kind == EntKind::Arc { k + 1 } else { k };
                Some((d.children.get(at)?.first()?.clone(), sc))
            }
            _ => None,
        });
        match child {
            Some((Kid::Ref(r), sc)) => self.named_in_full(alias, &r, sc).unwrap_or(own),
            _ => own,
        }
    }

    /// **The sheet between two edges** ([0.379]), each a line or an arc: its rails join corner to
    /// corner, and where one is an arc, control point to control point of the cubics the two are
    /// over the arc's weights.
    fn edge_sheet(&mut self, s: &Sheet, alias: &BTreeMap<String, String>, items: [&Ref; 2],
                  kinds: [EntKind; 2]) {
        let (at, own) = (s.d.name.span(), s.d.name.key().text.clone());
        if let Some(k) = kinds.iter().position(|&k| k == EntKind::Circle) {
            self.err(Code::E103, items[k].span, format!("`{}` is a whole circle, which has no \
                corner to join to the other's: draw it as arcs, one an edge of what it is joined \
                to (four for a square)", self.stands_for(items[k], &s.scope, alias)
                    .map_or_else(|| ref_text(items[k]), |a| crate::program::public_path(&a))));
            return;
        }
        if s.d.knots.is_some() || s.d.weights.is_some() {
            self.err(Code::E103, at, format!("a sheet over two edges is ruled from one to the \
                other, and `{own}` takes no knots or weights"));
            return;
        }
        let member = |r: &Ref, f: &str| {
            let mut r = r.clone();
            r.path.push(Seg::Field(Name { text: f.to_string(), span: r.span }));
            r
        };
        let abs = items.map(|r| self.named_in_full(alias, r, &s.scope)
            .expect("an item whose kind is known is named"));
        let corner = |k: usize| [0, 1].map(|i| member(items[i], end_of(kinds[i], k)));
        let ends = [0, 1].map(|k| [0, 1].map(|i| self.corner_named(alias, &abs[i], kinds[i], k)));
        let mut columns = vec![corner(0), corner(1)];
        let mut fulls = vec![ends[0].to_vec(), ends[1].to_vec()];
        let arc = kinds.iter().position(|&k| k == EntKind::Arc);
        if let Some(arc) = arc {
            // each edge's two inner control points, in the plane it is drawn in
            // (`planes::incidences`), next to each of its ends
            let inner = [1, 2].map(|j| [0, 1].map(|i| {
                let name = format!("{own}.{}{j}", ["a", "b"][i]);
                let end = member(items[i], end_of(kinds[i], j - 1));
                let mut p = Decl::point(DeclName::Written(Name { text: name.clone(), span: at }),
                                        [0.0; 2], Some(AtRef::at(end.clone())));
                p.annotations.roles.construction = true;
                self.walk_decl(&p, &s.st, &s.scope, &s.scope.vals, &s.path, &s.prefix);
                let p = Arg::Ref(Ref::dotted(&name, at));
                let (kind, mut args) = match kinds[i] {
                    EntKind::Arc => (CKind::ArcPole, vec![p, Arg::Ref(items[i].clone())]),
                    _ => (CKind::LinePole, vec![p, Arg::Ref(items[i].clone())]),
                };
                args.push(Arg::Ref(end));
                if kind == CKind::LinePole {
                    args.push(Arg::Ref(items[arc].clone()));
                }
                let held = Relation::of(RelationForm::Canonical {
                    kind, args: args.into_iter().map(Some).collect(), bound: None });
                if let Some(h) = self.settle_relation(&held, &s.scope.vals, &s.scope) {
                    self.emit(StmtKind::Relation(h), &s.st, &s.scope, &s.path);
                }
                name
            }));
            for (j, names) in inner.into_iter().enumerate() {
                columns.insert(1 + j, [0, 1].map(|i| Ref::dotted(&names[i], at)));
                fulls.insert(1 + j, names.iter().map(|n| format!("{}{n}", s.prefix)).collect());
            }
        }
        for (j, [a, b]) in columns.into_iter().enumerate() {
            let mut rail = Decl::line(
                DeclName::Written(Name { text: format!("{own}.r{j}"), span: at }), a, b,
                Default::default());
            rail.annotations = s.d.annotations;
            rail.annotations.roles.construction = true;
            self.walk_decl(&rail, &s.st, &s.scope, &s.scope.vals, &s.path, &s.prefix);
        }
        self.sheets.insert(format!("{}{own}", s.prefix), Made {
            poles: fulls.len(),
            knots: None,
            weights: None,
            beside: arc.map(|_| abs),
            seeds: fulls.iter().map(|c| c[0].clone()).collect(),
            columns: fulls,
        });
    }

    /// **Every point a block holds on a straight rail of a sheet** ([0.379]), `q coincident
    /// skin.r0` with `q` drawn in a plane: by the rail's ends and the plane.
    pub(super) fn held_on_rails(&self, alias: &BTreeMap<String, String>) -> OnRails {
        let mut held = OnRails::new();
        if self.sheets.is_empty() {
            return held;
        }
        let points: BTreeMap<&str, (&Decl, &Scope)> = self.out.iter()
            .filter_map(|(st, _, sc)| match &st.kind {
                StmtKind::Decl(d) if d.kind == EntKind::Point =>
                    Some((d.name.key().text.as_str(), (d, sc))),
                _ => None,
            }).collect();
        for (st, _, sc) in self.out.iter() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written().filter(|w| !r.claim && w.word.text == "coincident"
                && w.ops.len() == 2 && w.args.is_empty()) else { continue };
            let Some(rail) = self.named_in_full(alias, &w.ops[1], sc) else { continue };
            let column = rail.rsplit_once(".r").and_then(|(sheet, j)|
                self.sheets.get(sheet)?.columns.get(j.parse::<usize>().ok()?));
            let Some(column) = column.filter(|c| c.len() == 2) else { continue };
            let Some(q) = self.named_in_full(alias, &w.ops[0], sc) else { continue };
            let Some(plane) = points.get(q.as_str())
                .and_then(|(d, dsc)| self.named_in_full(alias, d.membership.plane()?, dsc))
            else { continue };
            held.entry((column.clone(), plane)).or_insert(q);
        }
        held
    }

    /// A reading at an instant whose source names a sheet, made the curve of the sheet there:
    /// its control points held on the rails at the roll, and the spline over them.
    pub(super) fn sheet_read(&mut self, r: SheetRead, made: &Made, held: &OnRails,
                             alias: &BTreeMap<String, String>) {
        let c = r.d.carried.as_ref().expect("a reading at an instant");
        let at = c.word.span;
        let roll = c.args.iter().find_map(|a| match a {
            OpArg::Dim(text, span) => Some((text.clone(), *span)),
            _ => None,
        });
        let Some((roll, roll_span)) = roll.filter(|_| c.args.len() == 1) else {
            self.err(Code::E103, at, format!("`{}` is a sheet, read at a number of its rails' \
                parameter, `{} at v`: it rides on no frame", ref_text(&c.source),
                ref_text(&c.source)));
            return;
        };
        let own = r.d.name.key().text.clone();
        let source = ref_text(&c.source);
        let drawn_in = r.d.membership.plane().and_then(|p| self.named_in_full(alias, p, &r.scope));
        let mut poles = Vec::new();
        for j in 0..made.poles {
            // the point the block holds on this rail, in this plane: the rail crosses it once
            let q = drawn_in.as_ref()
                .and_then(|p| held.get(&(made.columns[j].clone(), p.clone())));
            if let Some(q) = q {
                self.aliases.push((format!("{}{own}.k{j}", r.prefix), Ref::dotted(q, at),
                                   Scope::absolute()));
                poles.push(Kid::Ref(Ref::dotted(&format!("{own}.k{j}"), at)));
                continue;
            }
            // a column already read at this roll where this curve is drawn: its point
            let key = (made.columns[j].clone(), roll.clone(), r.prefix.clone(),
                       format!("{:?}", r.d.membership));
            if let Some(shared) = self.sheet_points.get(&key) {
                let shared = Ref::dotted(shared, at);
                // called by this curve's name for it too, whichever of them was read first (P2)
                self.aliases.push((format!("{}{own}.k{j}", r.prefix), shared.clone(),
                                   r.scope.clone()));
                poles.push(Kid::Ref(shared));
                continue;
            }
            let name = format!("{own}.k{j}");
            self.sheet_points.insert(key, name.clone());
            let rail = Ref::dotted(&format!("{source}.r{j}"), c.source.span);
            let seed = made.seeds.get(j).and_then(|full| r.scope.prefixes.iter()
                .find_map(|p| full.strip_prefix(p.as_str()).filter(|n| !n.is_empty())))
                .map(|local| AtRef::at(Ref::dotted(local, at)));
            let mut p = Decl::point(DeclName::Written(Name { text: name.clone(), span: at }),
                                    [0.0; 2], seed);
            p.membership = r.d.membership.clone();
            p.annotations.roles.construction = true;
            self.walk_decl(&p, &r.st, &r.scope, &r.scope.vals, &r.path, &r.prefix);
            // an inner control point between an arc and another edge is where the plane it is drawn
            // in meets its rail: the plane is parallel to both edges' (`Sketch::beside_refused`), so
            // that is at the roll, and saying the roll too would be a row past the point's two
            let met = made.beside.is_some() && (1..made.poles - 1).contains(&j) && drawn_in.is_some();
            let place = OpArg::Slot {
                key: Name { text: "t".into(), span: at },
                arg: Arg::SeedExpr { text: roll.clone(), pinned: true, span: roll_span },
            };
            let held = infix("coincident", [Ref::dotted(&name, at), rail],
                             (!met).then_some(place).into_iter().collect(), at);
            if let Some(h) = self.settle_relation(&held, &r.scope.vals, &r.scope) {
                self.emit(StmtKind::Relation(h), &r.st, &r.scope, &r.path);
            }
            poles.push(Kid::Ref(Ref::dotted(&name, at)));
        }
        let mut d = Decl::point(DeclName::Written(Name { text: own, span: r.d.name.span() }),
                                [0.0; 2], None);
        d.seed = Vec::new();
        d.seed_text = Vec::new();
        // between two lines the curve is the line between its two points
        if poles.len() == 2 {
            d.kind = EntKind::Line;
            d.children = poles.into_iter().map(|p| vec![p]).collect();
        } else {
            d.kind = EntKind::Spline;
            d.children = vec![poles];
        }
        d.knots = made.knots.clone();
        d.weights = made.weights.clone();
        if let Some(pair) = &made.beside {
            self.beside.push((format!("{}{}", r.prefix, d.name.key().text), pair.clone()));
        }
        d.membership = r.d.membership.clone();
        d.annotations = r.d.annotations;
        d.class = r.d.class.clone();
        d.class_span = r.d.class_span;
        self.walk_decl(&d, &r.st, &r.scope, &r.scope.vals, &r.path, &r.prefix);
    }
}
