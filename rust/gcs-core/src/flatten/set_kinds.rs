//! **What a set's body gives a relation that is the wrong kind of thing** (#1934): a circle for a
//! number, an angle for a length, a plane's `nosuch` for a direction, a number for a place.  Each name
//! has one reading, what it is (`Says::what`), and each is held to what the relation asks for: the
//! relation is settled as a statement's is (`program::settle`), by the kinds of its operands, and its
//! arguments are held to its `spec`.  Said in the words a statement's are refused in, by the
//! functions that say those.
//!
//! What nothing here knows the kind of — a set, a solid, a face, what only a use makes — is held to
//! nothing: what those may be given is the use's to say.

use super::opposites::undirected;
use super::resolve::{has_number, past};
use super::set_names::Says;
use super::values::value_aff;
use crate::constraints::{kind_matches, SpecKind};
use crate::model::EntKind;
use crate::program::{self, Code};
use crate::syntax::{hidden, ref_text, Arg, Cmp, Component, Formal, Instance, InstVal, Kid, Lowered,
                    Measured, Name, OpArg, Ref, Seg, Stmt, StmtKind, Written, OPPOSITE};
use crate::units::Dim;

/// What a name in a set's body is.
enum What {
    /// Drawn, of this kind, or a part of what is.
    Drawn(EntKind),
    /// A path past what is drawn to a part that kind has none of.
    Past(EntKind, String),
    /// What has no direction, turned round: `-ring` (#1897).
    Turned,
    Number,
    /// A group or a list.
    Group,
    /// An instance, by the prefix its names start with.
    Instance(String),
    Set,
    Solid,
    Unknown,
}

impl Says<'_, '_, '_> {
    fn what(&self, r: &Ref) -> What {
        let root = &r.root.text;
        let walk = self.walk;
        let of = |kind: EntKind, rest: &[String]| match past(kind, rest) {
            Ok(k) => What::Drawn(k),
            Err((_, at)) if rest[at] == OPPOSITE => What::Turned,
            Err((k, at)) => What::Past(k, rest[at].clone()),
        };
        if self.own.contains(root) || hidden(root) {
            let rest: Option<Vec<String>> = r.path.iter().map(|s| match s {
                Seg::Field(f) => Some(f.text.clone()),
                _ => None,
            }).collect();
            return match (self.own_kind(root), rest) {
                (Some(k), Some(rest)) => of(k, &rest),
                _ => What::Unknown,
            };
        }
        if r.path.iter().any(|s| matches!(s, Seg::Index(_))) || self.through_nothing(root) {
            return What::Unknown;
        }
        let Some((abs, rest)) = walk.look(self.alias).find(r, self.sc) else {
            return match self.sc.vals.contains_key(&ref_text(r)) {
                true => What::Number,
                false => What::Unknown,
            };
        };
        let (set, solid) = (walk.sets.made.contains_key(&abs), walk.names_solid(&abs));
        if (set || solid) && *rest == [OPPOSITE] {
            return What::Turned;
        }
        if set || walk.is_face_set(&abs) {
            return if rest.is_empty() { What::Set } else { What::Unknown };
        }
        if solid {
            return if rest.is_empty() { What::Solid } else { What::Unknown };
        }
        if let Some(kind) = self.declared_as(&abs) {
            return of(kind, &rest);
        }
        match rest.is_empty() && walk.group_names.contains(&abs) {
            true => {
                let prefix = format!("{abs}.");
                match walk.instances.iter().any(|i| i.prefix == prefix) {
                    true => What::Instance(prefix),
                    false => What::Group,
                }
            }
            false => What::Unknown,
        }
    }

    /// The kind of what the body itself draws by the name `root`: its point, or a declaration.
    pub(super) fn own_kind(&self, root: &str) -> Option<EntKind> {
        if *root == self.lit.bound.text {
            return Some(EntKind::Point);
        }
        drawn_in(&self.lit.body, root)
    }

    /// What a relation in the language's own words is given, held to what it asks for.
    pub(super) fn kinds(&self, w: &Written) {
        let entities = w.args.iter().filter_map(|a| match a {
            OpArg::Ent(r) => Some(r),
            _ => None,
        });
        if w.ops.iter().chain(entities).filter(|r| self.drawn_thing(r)).count() > 0 {
            return;
        }
        // (of a face, and of what else is evaluated, a region reads what no statement does)
        use EntKind as K;
        let kind_of = |r: &Ref| match self.what(r) {
            What::Drawn(k @ (K::Point | K::Line | K::Circle | K::Arc | K::Axis | K::Frame
                             | K::Spline)) => Some(k),
            _ => None,
        };
        // a sweep, a rate and a quantifier are settled by what a use makes of them, and a panel's
        // `sense:` beside the other lines of its body
        let plain = w.rates.is_empty() && w.word.text != crate::syntax::MARKER
            && !w.args.iter().any(|a| match a {
                OpArg::Over { .. } | OpArg::Within { .. } | OpArg::Some { .. }
                | OpArg::Through(_) => true,
                OpArg::Named(n, _) => matches!(n.text.as_str(), "under" | "seen_from" | "sense"),
                _ => false,
            });
        let kinds: Option<Vec<EntKind>> = w.ops.iter().map(kind_of).collect();
        let (mut wants, mut settled) = (None, false);
        if let Some(kinds) = kinds.filter(|_| plain) {
            if w.lowered.any() {
                return self.membership(w, &kinds);
            }
            match program::settle(w, &kind_of) {
                Ok((kind, args)) => {
                    settled = true;
                    wants = kind.dimension_slot()
                        .map(|i| (kind.spec()[i].1.dim(), kind.spec()[i].0));
                    for ((name, slot), a) in kind.spec().iter().zip(&args) {
                        let Some(Arg::Ref(r)) = a else { continue };
                        // (`along:` is a direction, whatever is measured: `direction`)
                        let named = w.args.iter().any(|a| matches!(a, OpArg::Named(n, Arg::Ref(at))
                            if at.span == r.span && n.text != "along"));
                        if named {
                            self.slot(name, *slot, r);
                        }
                    }
                }
                Err((at, why)) => return self.say(at, Code::E040, why),
            }
        }
        // (from a set, a solid or a face too, a distance is a length and an angle an angle)
        let wants = wants.or(match w.word.text.as_str() {
            "distance" if !settled => Some((Dim::LENGTH, "d")),
            "angle" if !settled => Some((Dim::ANGLE, "theta")),
            _ => None,
        });
        let Some((dim, slot)) = wants else { return };
        for a in &w.args {
            let (one, two) = match a {
                OpArg::Dim(t, at) => (Some((t, *at)), None),
                OpArg::Bound { hi: Some((t, at)), .. } => (None, Some((t, *at))),
                _ => continue,
            };
            for (text, at) in one.into_iter().chain(two) {
                if let Some(why) = self.misfit(text, dim, slot) {
                    let text = self.walk.settle_text(text, self.vals, self.sc)
                        .unwrap_or_else(|_| text.clone());
                    self.say(at, Code::E103, format!("`{text}`: {why}"));
                }
            }
        }
    }

    /// Why the number `text` comes to does not fill `slot`, of dimension `dim`; `None` where it
    /// does, or comes to none here.
    pub(super) fn misfit(&self, text: &str, dim: Dim, slot: &str) -> Option<String> {
        let a = value_aff(text, self.vals, self.walk.units).ok()?;
        a.dim.require(dim, slot).err()
    }

    /// What the call `inst` of `comp` gives for its formals that is the wrong kind of thing, each
    /// said where it is given (`Walk::unsuited`, #1952, #1970).
    pub(super) fn asked(&self, inst: &Instance, comp: &Component) {
        let given: Vec<(&Formal, &Ref, EntKind)> = super::bindings::formals_of(comp, inst)
            .into_iter().filter_map(|(f, a)| match (f, &a.value) {
                (Some(f), InstVal::Ref(r)) => match self.what(r) {
                    What::Drawn(k) => Some((f, r, k)),
                    _ => None,
                },
                _ => None,
            }).collect();
        let kinds = given.iter().map(|(f, _, k)| (f.name.text.clone(), *k)).collect();
        for (f, wants) in self.walk.unsuited(comp, &kinds, &Default::default()) {
            let (_, r, is) = given.iter().find(|(x, ..)| x.name.text == f).expect("a given");
            self.say(r.span, Code::E040,
                     unsuited(&ref_text(r), *is, (&f, wants), &inst.component.text));
        }
    }

    /// `r`, which stands where something drawn is wanted: said, where it is known to be nothing
    /// drawn, and whether it was.
    pub(super) fn drawn_thing(&self, r: &Ref) -> bool {
        let (code, why) = match self.what(r) {
            What::Number | What::Group => self.walk.look(self.alias).missing(r, self.sc),
            What::Turned => undirected(&ref_text(r)),
            What::Instance(prefix) => {
                let mut solids: Vec<String> = self.walk.solid_names.iter()
                    .filter_map(|s| s.strip_prefix(&prefix))
                    .filter(|s| !s.contains('.') && !hidden(s)).map(str::to_string).collect();
                if solids.iter().any(|s| s == "body") {
                    solids = vec!["body".to_string()];
                }
                (Code::E040, program::an_instance(&ref_text(r), &solids))
            }
            // (past any other kind it is said as a name for nothing, `Says::name`)
            What::Past(k @ (EntKind::Frame | EntKind::Axis), f) if !may_have(k, &f) =>
                (Code::E040, program::no_field(k, &f)),
            _ => return false,
        };
        self.say(r.span, code, why);
        true
    }

    /// Why `r`, a path past what is drawn given for the formal `f`, names no part of it, as any
    /// name for nothing is told (#1970).
    pub(super) fn past_drawn(&self, f: &str, r: &Ref) -> Option<(Code, String)> {
        match self.what(r) {
            What::Past(k, n) if has_number(k, std::slice::from_ref(&n)) =>
                Some((Code::E103, super::bindings::no_entity(f, &ref_text(r)))),
            What::Past(k, f) if !may_have(k, &f) =>
                Some(self.walk.look(self.alias).missing(r, self.sc)),
            _ => None,
        }
    }

    /// `r`, given to a defined word for something drawn: said, where it is a number, or
    /// turned round and has no direction.
    pub(super) fn no_number_drawn(&self, r: &Ref) {
        if let What::Number | What::Turned = self.what(r) {
            self.drawn_thing(r);
        }
    }

    /// `p in x`, each of whose operands is drawn: of a point, which nothing is in, and `p not in x`
    /// of a line, a curve or a plane, which nothing is outside (#1922).
    fn membership(&self, w: &Written, kinds: &[EntKind]) {
        let [_, is] = kinds else { return };
        if w.lowered != Lowered::Set || w.ops[0].root.text != self.lit.bound.text {
            return;
        }
        let on = &w.ops[1];
        let outside = w.word.text == "outside" || matches!(w.side(), Some((Cmp::Ge, None)));
        if let Some(why) = w.like_things(EntKind::Point, *is) {
            self.say(on.span, Code::E040, why);
        } else if outside && is.holds_points() {
            self.say(on.span, Code::E040, program::NO_INSIDE.to_string());
        }
    }

    /// What a bound on measurements measures the set's point from, `distance(p, x) <= 3mm`.
    pub(super) fn measured(&self, m: &Measured) {
        if m.integrates() {
            return;
        }
        // its two sides one dimension (#1952): the number a sum of distances is bounded by is a
        // length, as the number of the word `distance` is
        let units = self.walk.units;
        let dims = m.dimension(&|text| value_aff(text, self.vals, units).ok().map(|a| a.dim));
        if let Err((at, why)) = dims {
            self.say(at, Code::E103, why);
        }
        let bound = |r: &Ref| r.path.is_empty() && r.root.text == self.lit.bound.text;
        for x in m.lhs.measures().into_iter().chain(m.rhs.measures()) {
            if x.measure != crate::expr::Measure::Distance || !x.args.iter().any(bound) {
                continue;
            }
            for r in x.args.iter().filter(|r| !bound(r) && !self.drawn_thing(r)) {
                match self.what(r) {
                    What::Drawn(k) if !program::measured_from(k) =>
                        self.say(r.span, Code::E040, program::not_measured_from(k)),
                    _ => {}
                }
            }
        }
    }

    /// The direction a distance is measured along, `along: r`, `r` the name of something.
    pub(super) fn direction(&self, key: &Name, r: &Ref, w: &Written) {
        match self.what(r) {
            What::Past(k, f) if may_have(k, &f) => {}
            What::Turned => {
                self.drawn_thing(r);
            }
            What::Past(..) | What::Group | What::Instance(_) | What::Set | What::Number =>
                self.say(r.span, Code::E040, program::no_direction(&ref_text(r), Some(w))),
            What::Drawn(EntKind::Frame) => self.say(key.span, Code::E040,
                program::along_a_plane("distance(…, along: n)")),
            What::Drawn(_) => self.slot("t", SpecKind::Along, r),
            What::Solid => self.say(r.span, Code::E040, format!("t: {}",
                program::wrong_kind(&ref_text(r), EntKind::Solid, SpecKind::Along))),
            What::Unknown => {}
        }
    }

    /// `r`, given for the slot `name`, held to the kind it takes.
    fn slot(&self, name: &str, wants: SpecKind, r: &Ref) {
        match self.what(r) {
            What::Drawn(k) if wants.is_entity() && !kind_matches(wants, k) => self.say(r.span,
                Code::E040, format!("{name}: {}", program::wrong_kind(&ref_text(r), k, wants))),
            What::Past(k @ (EntKind::Frame | EntKind::Axis), f) if !may_have(k, &f) =>
                self.say(r.span, Code::E040, format!("{name}: {}", program::no_field(k, &f))),
            What::Turned => {
                self.drawn_thing(r);
            }
            What::Number | What::Group | What::Instance(_) => {
                let (code, why) = self.walk.look(self.alias).missing(r, self.sc);
                self.say(r.span, code, format!("{name}: {why}"));
            }
            _ => {}
        }
    }
}

/// Why `what`, a thing of the kind `is`, is not what the formal `f` of `comp` takes, which is
/// declared a `wants`.
pub(super) fn unsuited(what: &str, is: EntKind, (f, wants): (&str, EntKind), comp: &str) -> String {
    format!("`{what}` is {}, and `{f}` of `{comp}` is {}", is.a(), wants.a())
}

/// The kind of what `body` declares by the name `root`.
fn drawn_in(body: &[Stmt], root: &str) -> Option<EntKind> {
    body.iter().find_map(|st| match &st.kind {
        StmtKind::Decl(d) if d.name.key().text == root && d.carried.is_none() => Some(d.kind),
        _ => None,
    })
}

/// Whether the statement `k` of a body relates nothing of the kinds `kind` says its names
/// are, each settled as `Says::kinds` settles one.
pub(super) fn refuses(k: &StmtKind, kind: &dyn Fn(&Ref) -> Result<Option<EntKind>, ()>) -> bool {
    match k {
        StmtKind::Relation(rel) => {
            let Some(w) = rel.form.written() else { return false };
            let along = w.args.iter().any(|a| matches!(a, OpArg::Named(n, Arg::Ref(r))
                if n.text == "along" && r.direction_word().is_none() && match kind(r) {
                    Ok(k) => k.is_some_and(|k| !kind_matches(SpecKind::Along, k)),
                    Err(()) => true,
                }));
            let Ok(kinds) = w.ops.iter().map(kind).collect::<Result<Option<Vec<_>>, ()>>() else {
                return true;
            };
            let Some(kinds) = kinds else { return along };
            if w.lowered.any() {
                // (nothing is in a point, and nothing outside what is drawn: `Says::membership`)
                let beyond = w.lowered == Lowered::Side || w.member() == Some(Cmp::Ge);
                return along || matches!(kinds[..], [_, is] if is == EntKind::Point
                                                            || beyond && is.holds_points());
            }
            let of = |r: &Ref| kind(r).ok().flatten();
            let plain = w.rates.is_empty() && !kinds.contains(&EntKind::Face);
            along || plain && program::settle(w, &of).is_err()
        }
        StmtKind::Measured(m) => m.refs().into_iter().any(|r| match kind(r) {
            Ok(k) => k.is_some_and(|k| k != EntKind::Face && !program::measured_from(k)),
            Err(()) => true,
        }),
        // (each is drawn from points)
        StmtKind::Decl(d) if matches!(d.kind, EntKind::Line | EntKind::Arc | EntKind::Circle) =>
            d.children.iter().flatten().flat_map(Kid::refs).any(|r| match kind(r) {
                Ok(k) => k.is_some_and(|k| k != EntKind::Point),
                Err(()) => true,
            }),
        _ => false,
    }
}

/// Whether a path past an entity of kind `k` may read `f` of it, which is no field of its
/// declaration: a frame's datums and its joint's axis, the plane of a point.
pub(super) fn may_have(k: EntKind, f: &str) -> bool {
    match k {
        EntKind::Frame => matches!(f, "std" | "axis"),
        EntKind::Point => f == "plane",
        EntKind::Spline | EntKind::Curve | EntKind::Face | EntKind::Solid | EntKind::Surface
        | EntKind::Motion | EntKind::Envelope | EntKind::Meshing | EntKind::Traced => true,
        EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Axis => false,
    }
}
