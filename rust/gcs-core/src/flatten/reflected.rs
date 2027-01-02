//! **A named thing mirrored** (Solvent [0.238], [0.310]): `starboard := left mirrored(side)`, the
//! image of what the body already has in one of the world's datum planes: a point, a line, an arc,
//! a circle, a spline, a sheet, a solid, or an instance and all it drew.
//!
//! It is short for the declaration of its kind over the images of its points, made here once every
//! name is known: a line between its ends' images, a spline over its control points' (its knots
//! and weights its own), a sheet whose rails run over its rails' points' images, so `starboard at
//! v` is the image of `left at v`.  An image point is a point of the document whose numbers are
//! its representative's, the mirrored one negated (`model::Mirror`), so it adds no unknown and no
//! row, and what it is the image of is drawn beside it.
//!
//! **A point held on the mirror is its own image**: one a `fix` holds at nothing across the plane,
//! standing in space or drawn in a datum plane, names itself.  So a hull's two sides share their
//! stem, and the curves read of both at one level close a face there.  A point's image is made
//! once: two curves over one point have images over one point.
//!
//! **A solid's image** is a solid of its own, `model::SolidDef::Mirrored`: the set the solid is as
//! every statement of the document leaves it, reflected.
//!
//! **An instance's image** ([0.310]) is the image of every declaration its body made, by the name
//! it has there: `starboard.nose` of `left.nose`, `starboard.rib[2]` of `left.rib[2]`,
//! `starboard.body` of `left.body`.  It is what was drawn that is mirrored, so what the instance
//! was given may be geometry, where `C(sill, plate) mirrored(side)` is refused.  A face, a plane,
//! an axis and a number of it have no image by name; a curve, a surface or an envelope of it is
//! refused, since a figure less one of its curves is another figure.
//!
//! Refused (E112): anything else named (a face, a frame, a curve); one written in a plane's block,
//! or in a body that stands in a frame of its own or is mirrored itself, whose datums are not the
//! world's; and what a call's own `mirrored(…)` drew, an image already.

use super::*;
use crate::model::EntKind;
use crate::syntax::{Arg, DeclName, Mirrored, OpArg, Sweep};

/// `b := a mirrored(D)` set aside until what `a` names is known: the declaration, where the walk
/// met it, and the prefix its name takes.
pub(super) struct Reflection {
    pub(super) d: Decl,
    pub(super) st: Stmt,
    pub(super) scope: Scope,
    pub(super) path: Vec<PathStep>,
    pub(super) prefix: String,
    /// Whether it is one of what an instance's image is made of (`Walk::reflect_instance`).
    pub(super) within: bool,
}

/// An image the document has — a point, what is drawn over image points, or a solid: its absolute
/// name, its representative's, the axis of the world it is reflected along, and where the
/// reflection is written; `within` where it is one of what an instance drew.
#[derive(Clone, Debug)]
pub struct Reflected {
    pub copy: String,
    pub rep: String,
    pub axis: u8,
    pub span: Span,
    pub within: bool,
}

/// What a statement mirrors by name, as a refusal lists it.
const MIRRORS: &str = "a point, a line, an arc, a circle, a spline, a sheet, a solid or an instance";

/// The names a declaration of this kind gives the points it is drawn over, in order.
fn ends(kind: EntKind) -> &'static [&'static str] {
    match kind {
        EntKind::Line => &["p1", "p2"],
        EntKind::Circle => &["center"],
        EntKind::Arc => &["center", "start", "end"],
        _ => &[],
    }
}

/// What the image of the `k`th point under `own`, an image of this kind, is called.
fn image_end(kind: EntKind, own: &str, k: usize) -> String {
    match ends(kind).get(k) {
        Some(end) => format!("{own}.{end}"),
        None => format!("{own}.k{k}"),
    }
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
            self.keep_private(abs, scope);
        }
        self.aside.reflections.push(Reflection {
            d: d.clone(), st: st.clone(), scope: scope.clone(), path: path.to_vec(),
            prefix: prefix.to_string(), within: false,
        });
    }

    /// What `abs` is the image of, where the image is not made yet: the thing mirrored by that name,
    /// or its member.  An image of an image not made is followed to what both are of, `None` for
    /// one of itself.
    pub(super) fn imaged_by(&self, abs: &str, alias: &BTreeMap<String, String>) -> Option<String> {
        let mut at = abs.to_string();
        for _ in 0..=self.aside.reflections.len() {
            let of = self.aside.reflections.iter().find_map(|m| {
                let rest = at.strip_prefix(&m.name()).filter(|r| r.is_empty() || r.starts_with('.'))?;
                Some(format!("{}{rest}", self.named_in_full(alias, m.source(), &m.scope)?))
            });
            match of {
                Some(of) => at = of,
                None => return (at != abs).then_some(at),
            }
        }
        None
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
        let mut p = Decl::point(m.d.name.prefixed(own.clone(), false), [0.0; 2], None);

        p.annotations = m.d.annotations;
        p.annotations.roles.construction |= construction;
        if !construction {
            (p.class, p.class_span) = (m.d.class.clone(), m.d.class_span);
        }
        let abs = format!("{}{own}", m.prefix);
        self.walk_decl(&p, &m.st, &m.scope, &m.scope.vals, &m.path, &m.prefix);
        self.reflected_points.insert((full.to_string(), axis), abs.clone());
        let span = m.d.carried.as_ref().expect("a mirrored thing").word.span;
        let within = m.within;
        self.reflected.push(Reflected { copy: abs, rep: full.to_string(), axis, span, within });
        Some(own)
    }

    /// The absolute names of the points a line, a circle, an arc or a spline runs over, in order:
    /// each as it was written, or the one the declaration made for an end left out.
    fn points_of(&self, alias: &BTreeMap<String, String>, d: &Decl, sc: &Scope)
        -> Option<Vec<String>> {
        let abs = &d.name.key().text;
        match d.kind {
            EntKind::Point => Some(vec![abs.clone()]),
            EntKind::Line | EntKind::Circle | EntKind::Arc => ends(d.kind).iter().enumerate()
                .map(|(k, end)| {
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
        // an instance: all it drew, once every reading in it is settled
        let under = format!("{abs}.");
        if self.instances.iter().any(|i| i.prefix == under) || self.reflected_groups.contains(&under)
        {
            if self.out.iter().any(|(st, _, sc)| sc.reading.is_some() && matches!(&st.kind,
                StmtKind::Decl(d) if d.name.key().text.starts_with(&under))) {
                self.aside.reflections.push(m);
                return;
            }
            self.reflect_instance(m, &alias, axis, &abs);
            return;
        }
        if self.out.iter().any(|(st, _, sc)| sc.reading.is_some()
            && matches!(&st.kind, StmtKind::Decl(d) if d.name.key().text == abs)) {
            self.aside.reflections.push(m);
            return;
        }
        let inside = self.standard.mirrored.iter().any(|p| abs.starts_with(p.as_str()));
        if self.solid_names.contains(&abs) && !inside {
            self.reflect_solid(&m, &c.source, axis);
            return;
        }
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
        let (Some((d, _)), Some(points), false) = (&drawn, points, inside) else {
            let what = match &drawn {
                _ if inside => "drawn in a mirrored body, and an image is not reflected again yet"
                    .to_string(),
                Some((d, _)) => format!("{}, and what is mirrored by name is {MIRRORS}",
                                        d.kind.a()),
                None => format!("none of what is mirrored by name: {MIRRORS}"),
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
        if !self.planar_round(d, &m, &c.source) {
            return;
        }
        let images: Option<Vec<String>> = points.iter().enumerate()
            .map(|(k, p)| self.image_point(&m, &alias, &held, axis, p, image_end(d.kind, &own, k),
                                           false)).collect();
        if let Some(images) = images {
            self.image_over(&m, d, own.clone(), images, false);
            self.told(&m, &abs, axis, m.name(), false);
        }
    }

    /// Whether circle or arc `d` is one an image is made of: a circle whose plane its `normal:`
    /// says is refused at `source`, the plane its image is drawn in being no point's.
    fn planar_round(&mut self, d: &Decl, m: &Reflection, source: &Ref) -> bool {
        if d.normal.is_none() {
            return true;
        }
        self.err(Code::E112, source.span, format!("`{}` mirrors {}, whose plane its `normal:` \
            says, which is not reflected yet: draw it `in` a plane", m.d.name.key().text,
            d.kind.a()));
        false
    }

    /// `copy` told as the image of `rep` at `axis`, for what the program settles of it: a circle's
    /// radius, an arc's sense and radius (`program::mirrors::reflected`), and what an image
    /// `within` an instance's is drawn as (`program::mirrors::roles`).
    fn told(&mut self, m: &Reflection, rep: &str, axis: u8, copy: String, within: bool) {
        let span = m.d.carried.as_ref().expect("a mirrored thing").word.span;
        self.reflected.push(Reflected { copy, rep: rep.to_string(), axis, span, within });
    }

    /// The image of the solid `source` names, by `m`'s name (`Sweep::Mirrored`): what it is made of
    /// is what `source` is.
    fn reflect_solid(&mut self, m: &Reflection, source: &Ref, axis: u8) {
        let mut d = Decl {
            annotations: m.d.annotations,
            kind: EntKind::Solid,
            children: vec![vec![Kid::Ref(source.clone())]],
            seed: Vec::new(),
            seed_text: Vec::new(),
            class: m.d.class.clone(),
            class_span: m.d.class_span,
            material: m.d.material.clone(),
            sweep: Some(Sweep::Mirrored { axis }),
            ..Decl::point(m.d.name.clone(), [0.0; 2], None)
        };
        d.list_span = source.span;
        self.walk_decl(&d, &m.st, &m.scope, &m.scope.vals, &m.path, &m.prefix);
    }

    /// **All that instance `abs` drew, imaged** ([0.310]) under `m`'s name, each by its own name
    /// there: its points, what is drawn over them, its sheets and its solids; and every other
    /// name it reads one of those by.
    fn reflect_instance(&mut self, m: Reflection, alias: &BTreeMap<String, String>, axis: u8,
                        abs: &str) {
        let source = m.source().clone();
        let (from, to) = (format!("{abs}."), format!("{}.", m.name()));
        let imaged = |name: &str|
            name.strip_prefix(from.as_str()).map(|rest| format!("{to}{rest}"));
        if self.standard.mirrored.iter().any(|p| from.starts_with(p.as_str())
            || p.starts_with(from.as_str())) {
            self.err(Code::E112, source.span, format!("`{}` draws a mirrored body, and an image is \
                not reflected again yet", ref_text(&source)));
            return;
        }
        let drawn: Vec<(Decl, Scope)> = self.out.iter().filter_map(|(st, _, sc)| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text.starts_with(&from) =>
                Some((d.clone(), sc.clone())),
            _ => None,
        }).collect();
        // a figure less one of its curves is another figure
        if let Some((d, _)) = drawn.iter().find(|(d, _)| d.name.shown().is_some()
            && matches!(d.kind, EntKind::Curve | EntKind::Traced | EntKind::Surface
                        | EntKind::Envelope | EntKind::Meshing)) {
            self.err(Code::E112, source.span, format!("`{}` draws {}, `{}`, which is not reflected \
                yet", ref_text(&source), d.kind.a(),
                crate::program::public_path(&d.name.key().text)));
            return;
        }
        let held = self.held_points(alias);
        let sheets: Vec<(String, sheets::Made)> = self.sheets.iter()
            .filter(|(n, _)| n.starts_with(&from)).map(|(n, s)| (n.clone(), s.clone())).collect();
        self.reflected_groups.insert(to.clone());
        // what each image is called and said to be is what its original is; every name absolute
        let made = |name: String, d: &Decl, material: Option<Ref>| Reflection {
            d: Decl {
                name: match d.name.prefixed(name, false) {
                    DeclName::Written(n) => DeclName::Written(Name { span: m.d.name.span(), ..n }),
                    other => other,
                },
                annotations: d.annotations,
                class: if m.d.class.is_empty() { d.class.clone() } else { m.d.class.clone() },
                class_span: m.d.class_span,
                material,
                ..m.d.clone()
            },
            st: m.st.clone(),
            scope: Scope { vals: m.scope.vals.clone(), ..Scope::absolute() },
            path: m.path.clone(),
            prefix: String::new(),
            within: true,
        };
        let at = m.d.name.span();
        let reach = |walk: &mut Self, r: &Reflection, point: &str, own: String| {
            let image = walk.image_point(r, alias, &held, axis, point, own.clone(), false)?;
            // one made already, or on the mirror, by the name it has in the image too
            if image != own && !walk.names.contains(&own) {
                // a block's copy is looked for among the names, by its index
                if own.contains('#') {
                    walk.names.insert(own.clone());
                }
                walk.aliases.push((own, Ref::dotted(&image, at), Scope::absolute()));
            }
            Some(image)
        };
        for (d, _) in drawn.iter().filter(|(d, _)| d.kind == EntKind::Point) {
            let name = &d.name.key().text;
            let own = imaged(name).expect("one of the instance's");
            reach(self, &made(own.clone(), d, None), name, own);
        }
        let rail = |n: &str| sheets.iter().any(|(s, _)| n.strip_prefix(s.as_str())
            .is_some_and(|rest| rest.starts_with(".r")));
        for (d, sc) in &drawn {
            let name = &d.name.key().text;
            if !matches!(d.kind, EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Spline)
                || rail(name) {
                continue;
            }
            let own = imaged(name).expect("one of the instance's");
            let r = made(own.clone(), d, None);
            let Some(points) = self.points_of(alias, d, sc) else { continue };
            if !self.planar_round(d, &r, &source) {
                continue;
            }
            let images: Option<Vec<String>> = points.iter().enumerate().map(|(k, p)| {
                let as_named = imaged(p).unwrap_or_else(|| image_end(d.kind, &own, k));
                reach(self, &r, p, as_named)
            }).collect();
            if let Some(images) = images {
                self.image_over(&r, d, own.clone(), images, false);
                self.told(&r, name, axis, own, true);
            }
        }
        for (name, sheet) in &sheets {
            let own = imaged(name).expect("one of the instance's");
            self.names.insert(own.clone());
            let r = made(own, &m.d, None);
            self.reflect_sheet(&r, alias, &held, axis, name, sheet);
        }
        // the words' own terms are its solids' already, and are named by no reader
        for (d, sc) in drawn.iter().filter(|(d, _)| d.kind == EntKind::Solid
            && d.name.shown().is_some()) {
            let name = &d.name.key().text;
            let own = imaged(name).expect("one of the instance's");
            let of = d.material.as_ref().and_then(|m| self.named_in_full(alias, m, sc))
                .map(|m| Ref::dotted(&m, at));
            let r = made(own.clone(), d, of);
            self.reflect_solid(&r, &Ref::dotted(name, source.span), axis);
            self.told(&r, name, axis, own, true);
        }
        // what else it is read by: a group's member, an argument named, a chain's end — and none
        // of a word's operands, which are read in the word's own body (`#12.0.x`, where a block's
        // copy, `#12.0.p`, is one of the names drawn)
        let hidden = |n: &str| n.rfind('#').map(|at| {
            let within = n[at..].splitn(3, '.').take(2).map(str::len).sum::<usize>();
            n[..at + within + 1].to_string()
        });
        let copies: BTreeSet<String> = drawn.iter()
            .filter(|(d, _)| matches!(d.name, DeclName::Copy(_)))
            .filter_map(|(d, _)| hidden(&d.name.key().text)).collect();
        for (name, of) in alias {
            if hidden(name).is_some_and(|h| h.len() > from.len() && !copies.contains(&h)) {
                continue;
            }
            let Some(own) = imaged(name).filter(|n| !self.names.contains(n)) else { continue };
            let image = imaged(of).filter(|n| self.names.contains(n))
                .or_else(|| self.reflected_points.get(&(of.clone(), axis)).cloned());
            if let Some(image) = image {
                self.aliases.push((own, Ref::dotted(&image, at), Scope::absolute()));
            }
        }
        // the instances and the groups it is made of, and who may name its members
        let groups: Vec<String> = self.group_names.iter().filter_map(|n| imaged(n)).collect();
        self.names.extend(groups.iter().cloned());
        self.group_names.extend(groups);
        self.group_names.insert(m.name());
        let access = std::rc::Rc::make_mut(&mut self.access);
        let private: Vec<_> = access.private.iter()
            .filter_map(|(n, owner)| Some((imaged(n)?, owner.clone()))).collect();
        access.private.extend(private);
        let gives: Vec<_> = access.gives.iter()
            .filter_map(|(n, shape)| {
                Some((format!("{}.", imaged(n.trim_end_matches('.'))?), shape.clone()))
            }).collect();
        access.gives.extend(gives);
    }

    /// The image of line or spline `of` over the points `images`, by the name `name`.
    fn image_over(&mut self, m: &Reflection, of: &Decl, name: String, images: Vec<String>,
                  construction: bool) {
        let at = m.d.name.span();
        let mut d = of.clone();
        d.name = m.d.name.prefixed(name, false);
        d.round = None;
        d.membership = m.d.membership.clone();
        d.annotations = m.d.annotations;
        d.annotations.roles.construction |= construction;
        (d.class, d.class_span) = (m.d.class.clone(), m.d.class_span);
        let kid = |n: &String| Kid::Ref(Ref::dotted(n, at));
        d.children = match of.kind {
            EntKind::Line | EntKind::Circle | EntKind::Arc => {
                images.iter().map(|n| vec![kid(n)]).collect()
            }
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
