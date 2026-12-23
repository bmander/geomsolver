//! **A named thing mirrored** (Solvent [0.238]): `starboard := port mirrored(front)`, the image of
//! a point, a line, a spline or a sheet in one of the world's datum planes — what
//! `C(…) mirrored(front)` is of all a component draws (`program::mirrors`), of one thing the body
//! already has.
//!
//! It is short for the declaration of its kind over the images of its points, made here once every
//! name is known: a line between its ends' images, a spline over its control points' (its knots
//! and weights its own), a sheet whose rails run over its rails' points' images, so `starboard at
//! v` is the image of `port at v`.  An image point is a point of the document whose numbers are
//! its representative's, the mirrored one negated (`model::Mirror`), so it adds no unknown and no
//! row, and what it is the image of is drawn beside it.
//!
//! **A point held on the mirror is its own image**: one a `fix` holds at nothing across the plane,
//! standing in space or drawn in a datum plane, names itself.  So a hull's two sides share their
//! stem, and the curves read of both at one level close a face there.  A point's image is made
//! once: two curves over one point have images over one point.
//!
//! Refused (E112): anything else named (a circle, a face, a solid, an instance: it is mirrored
//! where it is called, `C(…) mirrored(front)`); one written in a plane's block, or in a body that
//! stands in a frame of its own or is mirrored itself, whose datums are not the world's.

use super::*;
use crate::model::EntKind;
use crate::syntax::{Arg, DeclName, Mirrored, OpArg};

/// `b := a mirrored(D)` set aside until what `a` names is known: the declaration, where the walk
/// met it, and the prefix its name takes.
pub(super) struct Reflection {
    pub(super) d: Decl,
    pub(super) st: Stmt,
    pub(super) scope: Scope,
    pub(super) path: Vec<PathStep>,
    pub(super) prefix: String,
}

/// An image point the document has: its absolute name, its representative's, the axis of the
/// world it is reflected along, and where the reflection is written.
#[derive(Clone, Debug)]
pub struct Reflected {
    pub copy: String,
    pub rep: String,
    pub axis: u8,
    pub span: Span,
}

/// What `fix` holds of each point it holds whole: its numbers, by the point's absolute name.
type Held = BTreeMap<String, Vec<f64>>;

impl Reflection {
    /// The absolute name declared.
    pub(super) fn name(&self) -> String {
        format!("{}{}", self.prefix, self.d.name.key().text)
    }

    /// What is mirrored.
    pub(super) fn source(&self) -> &Ref {
        &self.d.carried.as_ref().expect("a mirrored thing").source
    }
}

impl Walk<'_> {
    /// `b := a mirrored(D)` met in the walk: its name taken, the rest left until `a` is known.
    pub(super) fn reflection_aside(&mut self, d: &Decl, st: &Stmt, scope: &Scope,
                                   path: &[PathStep], prefix: &str) {
        let abs = format!("{prefix}{}", d.name.key().text);
        self.names.insert(abs.clone());
        if d.annotations.private {
            self.private_names.insert(abs, scope.owner.clone());
        }
        self.aside.reflections.push(Reflection {
            d: d.clone(), st: st.clone(), scope: scope.clone(), path: path.to_vec(),
            prefix: prefix.to_string(),
        });
    }

    /// The points `fix` holds whole, in the walk so far.
    fn held_points(&self, alias: &BTreeMap<String, String>) -> Held {
        self.out.iter().filter_map(|(st, _, sc)| {
            let StmtKind::Relation(r) = &st.kind else { return None };
            let w = r.form.written().filter(|w| w.word.text == "fix")?;
            let parts = w.args.iter().find_map(|a| match a {
                OpArg::Vector { key: None, parts, .. } => Some(parts),
                _ => None,
            })?;
            let numbers = parts.iter().map(|p| match p {
                Arg::Seed { value, .. } => Some(*value),
                _ => None,
            }).collect::<Option<Vec<f64>>>()?;
            Some((self.named_in_full(alias, w.ops.first()?, sc)?, numbers))
        }).collect()
    }

    /// The datum plane point `abs` is drawn in, `None` in space, where it is one or the other.
    fn drawn_in_datum(&self, alias: &BTreeMap<String, String>, abs: &str)
        -> Option<Option<String>> {
        let (d, sc) = self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Point && d.name.key().text == abs =>
                Some((d, sc)),
            _ => None,
        })?;
        if d.membership.path().next().is_none() {
            return Some(None);
        }
        let plane = d.membership.plane().filter(|_| d.membership.path().count() == 1)?;
        let named = self.named_in_full(alias, plane, sc)?;
        Some(Some(named.strip_prefix("std.")?.to_string()))
    }

    /// Whether point `abs` is held on the mirror across the world's `axis`, its own image.
    fn on_mirror(&self, alias: &BTreeMap<String, String>, held: &Held, abs: &str, axis: u8)
        -> bool {
        let Some(at) = held.get(abs) else { return false };
        let across = match self.drawn_in_datum(alias, abs) {
            Some(None) if at.len() == 3 => Some(axis as usize),
            Some(Some(d)) if at.len() == 2 => crate::program::datum_basis(&d)
                .and_then(|b| b.iter().position(|&k| k == axis as usize)),
            _ => return false,
        };
        // drawn in the mirror itself, nothing of it is across
        across.is_none_or(|k| at[k] == 0.0)
    }

    /// The image of point `full`, as `m`'s scope reads it: itself on the mirror, the one already
    /// made of it, or a point made now by the name `own`.
    fn image_point(&mut self, m: &Reflection, alias: &BTreeMap<String, String>, held: &Held,
                   axis: u8, full: &str, own: String, construction: bool) -> Option<String> {
        let made = match self.on_mirror(alias, held, full, axis) {
            true => Some(full.to_string()),
            false => self.reflected_points.get(&(full.to_string(), axis)).cloned(),
        };
        let local = |abs: &str| m.scope.prefixes.iter()
            .find_map(|p| abs.strip_prefix(p.as_str()).filter(|n| !n.is_empty()))
            .map(str::to_string);
        if let Some(l) = made.as_deref().and_then(local) {
            return Some(l);
        }
        let at = m.d.name.span();
        let mut p = Decl::point(DeclName::Written(Name { text: own.clone(), span: at }),
                                [0.0; 2], None);
        p.annotations = m.d.annotations;
        p.annotations.roles.construction |= construction;
        if !construction {
            (p.class, p.class_span) = (m.d.class.clone(), m.d.class_span);
        }
        let abs = format!("{}{own}", m.prefix);
        self.walk_decl(&p, &m.st, &m.scope, &m.scope.vals, &m.path, &m.prefix);
        self.reflected_points.insert((full.to_string(), axis), abs.clone());
        let span = m.d.carried.as_ref().expect("a mirrored thing").word.span;
        self.reflected.push(Reflected { copy: abs, rep: full.to_string(), axis, span });
        Some(own)
    }

    /// The absolute names of the points a line or a spline runs over, in order: each as it was
    /// written, or the one the declaration made for an end left out.
    fn points_of(&self, alias: &BTreeMap<String, String>, d: &Decl, sc: &Scope)
        -> Option<Vec<String>> {
        let abs = &d.name.key().text;
        let ends = ["p1", "p2"];
        match d.kind {
            EntKind::Point => Some(vec![abs.clone()]),
            EntKind::Line => ends.iter().enumerate().map(|(k, end)| {
                match d.children.get(k).and_then(|c| c.first()) {
                    Some(Kid::Ref(r)) => self.named_in_full(alias, r, sc),
                    _ => Some(format!("{abs}.{end}")),
                }
            }).collect(),
            EntKind::Spline => d.children.first()?.iter().map(|k| match k {
                Kid::Ref(r) => self.named_in_full(alias, r, sc),
                _ => None,
            }).collect(),
            _ => None,
        }
    }

    /// One mirrored thing made, what it is the image of now known.
    pub(super) fn reflect(&mut self, m: Reflection) {
        let c = m.d.carried.clone().expect("a mirrored thing");
        let (own, word) = (m.d.name.key().text.clone(), c.word.span);
        let Some(axis) = c.args.iter().find_map(|a| match a {
            OpArg::Ent(p) => Mirrored { plane: p.root.clone(), span: p.span }.axis(),
            _ => None,
        }) else { return };
        // the datums it names are the world's
        let within = |p: &String| self.standard.frames
            .contains_key(&keys::instance_frame(p.trim_end_matches('.')));
        if m.d.membership.path().next().is_some() || m.scope.stamps.plane.is_some()
            || m.scope.prefixes.iter().any(|p| within(p)
                || self.standard.mirrored.iter().any(|q| p.starts_with(q.as_str()))) {
            self.err(Code::E112, word, format!("`{own}` is mirrored in the world's datum planes, \
                and stands in a plane, a frame or a mirrored body, whose own they are not: write \
                it outside"));
            return;
        }
        let alias = self.alias_table();
        let Some(abs) = self.named_in_full(&alias, &c.source, &m.scope) else {
            let (code, why) = self.look(&alias).missing(&c.source, &m.scope);
            self.err(code, c.source.span, why);
            return;
        };
        let held = self.held_points(&alias);
        if let Some(made) = self.sheets.get(&abs).cloned() {
            self.reflect_sheet(&m, &alias, &held, axis, &abs, &made);
            return;
        }
        let drawn = self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == abs => Some((d.clone(), sc.clone())),
            _ => None,
        });
        let points = drawn.as_ref().and_then(|(d, sc)| self.points_of(&alias, d, sc));
        let inside = self.standard.mirrored.iter().any(|p| abs.starts_with(p.as_str()));
        let (Some((d, _)), Some(points), false) = (&drawn, points, inside) else {
            let what = match &drawn {
                _ if inside => "drawn in a mirrored body, and an image is not reflected again yet"
                    .to_string(),
                Some((d, _)) => format!("{}, and what is mirrored by name is a point, a line, a \
                    spline or a sheet: anything else is mirrored where it is called, `C(…) \
                    mirrored(front)`", d.kind.a()),
                None => "no point, line, spline or sheet: an instance is mirrored where it is \
                    called, `C(…) mirrored(front)`".to_string(),
            };
            self.err(Code::E112, c.source.span, format!("`{}` is {what}", ref_text(&c.source)));
            return;
        };
        if d.kind == EntKind::Point {
            match self.on_mirror(&alias, &held, &abs, axis) {
                // another name for the point it is of
                true => {
                    self.names.remove(&m.name());
                    self.aliases.push((m.name(), c.source.clone(), m.scope.clone()));
                }
                false => {
                    self.reflected_points.remove(&(abs.clone(), axis));
                    self.image_point(&m, &alias, &held, axis, &abs, own, false);
                }
            }
            return;
        }
        let ends = ["p1", "p2"];
        let of = |k: usize| match d.kind {
            EntKind::Line => format!("{own}.{}", ends[k]),
            _ => format!("{own}.k{k}"),
        };
        let images: Option<Vec<String>> = points.iter().enumerate()
            .map(|(k, p)| self.image_point(&m, &alias, &held, axis, p, of(k), false)).collect();
        if let Some(images) = images {
            self.image_over(&m, d, own.clone(), images, false);
        }
    }

    /// The image of line or spline `of` over the points `images`, by the name `name`.
    fn image_over(&mut self, m: &Reflection, of: &Decl, name: String, images: Vec<String>,
                  construction: bool) {
        let at = m.d.name.span();
        let mut d = of.clone();
        d.name = DeclName::Written(Name { text: name, span: at });
        d.membership = m.d.membership.clone();
        d.annotations = m.d.annotations;
        d.annotations.roles.construction |= construction;
        (d.class, d.class_span) = (m.d.class.clone(), m.d.class_span);
        let kid = |n: &String| Kid::Ref(Ref::dotted(n, at));
        d.children = match of.kind {
            EntKind::Line => images.iter().map(|n| vec![kid(n)]).collect(),
            _ => vec![images.iter().map(kid).collect()],
        };
        self.walk_decl(&d, &m.st, &m.scope, &m.scope.vals, &m.path, &m.prefix);
    }

    /// The image of sheet `abs`: its rails over their points' images, and what a curve is read of
    /// it by, theirs.
    fn reflect_sheet(&mut self, m: &Reflection, alias: &BTreeMap<String, String>, held: &Held,
                     axis: u8, abs: &str, made: &sheets::Made) {
        let own = m.d.name.key().text.clone();
        let mut columns = Vec::with_capacity(made.poles);
        for (j, column) in made.columns.iter().enumerate() {
            let images: Option<Vec<String>> = column.iter().enumerate().map(|(i, p)| {
                self.image_point(m, alias, held, axis, p, format!("{own}.#r{j}k{i}"), true)
            }).collect();
            let rail = format!("{abs}.r{j}");
            let of = self.out.iter().find_map(|(st, _, _)| match &st.kind {
                StmtKind::Decl(d) if d.name.key().text == rail => Some(d.clone()),
                _ => None,
            });
            let (Some(images), Some(of)) = (images, of) else { return };
            columns.push(images.iter().map(|n| self.declared(n, &m.scope)).collect::<Vec<_>>());
            self.image_over(m, &of, format!("{own}.r{j}"), images, true);
        }
        let seeds = columns.iter().map(|c| c[0].clone()).collect();
        self.sheets.insert(m.name(), sheets::Made { seeds, columns, ..made.clone() });
    }

    /// The absolute name a name `scope` reads is declared by.
    fn declared(&self, local: &str, scope: &Scope) -> String {
        scope.prefixes.iter().map(|p| format!("{p}{local}")).find(|n| self.names.contains(n))
            .unwrap_or_else(|| local.to_string())
    }
}
