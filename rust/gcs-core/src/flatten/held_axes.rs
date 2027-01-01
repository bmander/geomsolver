//! **A direction or a place held in a body is held in the frame the body stands in** (#1900):
//! `fix(dir == (0, 1, 0), origin == (0, 0, 5)) hole` in a definition whose instance stands in a
//! frame says of `hole` what `std.y` and a point held at `(0, 0, 5)` say there — the frame's
//! numbers, and the axis goes where the frame does.
//!
//! An axis's own numbers, and a plane's place, are the world's, as every reader of them reads
//! them, so a number of the frame's is no number of theirs to hold.  It is held of a point drawn
//! in the frame, whose numbers are the frame's, and the axis is related to it.  Written out here,
//! once every name is known, as the statements a person would write (`carried` does the same for a
//! frame read at an instant), for each axis `t` so held:
//!
//! * `t#to`, a point in the frame the `dir` numbers are held of, and `t` running as the line to it
//!   from `t#from`, held at the frame's origin; held in part only, it stands a unit away, as a
//!   direction's three numbers are a unit vector's;
//! * `t#at`, a point in the frame the `origin` numbers are held of, on the axis — and nearest the
//!   frame's origin wherever they and the direction are not both held whole, as an axis's place is
//!   its point nearest the world's.  Both held whole, it is any point of the axis, there as at the
//!   root.
//!
//! A plane's place is held of its `#at` alone, its origin coincident with it, and its `P.u` and
//! `P.v` are axes.  Whose frame it is, the declaration says and not the `fix`: as with a point,
//! an axis handed to a word or a definition, or held from outside its instance, is held in the
//! frame it was declared in.  An instance standing in no frame (`Lookup::stood_in`), and a
//! statement outside every definition, hold the world's numbers, as written.

use super::*;
use crate::constraints::Fixity::{Infix, Prefix};
use crate::model::EntKind;
use crate::semantics::{Annotations, GeometryRoles};
use crate::syntax::{Arg, DeclName, Kid, Membership, OpArg, Seg};

/// What the held numbers of `Held` are of: an axis, by its direction and its place, or a plane,
/// by its place alone.
struct Held {
    /// The axis or the plane, by its absolute name.
    of: Ref,
    plane: bool,
    /// The frame it was declared in, and the scope its declaration was read at.
    frame: String,
    scope: Scope,
    /// The numbers held, of its direction and of its place.
    dir: [Option<f64>; 3],
    origin: [Option<f64>; 3],
    /// The axis's own `hint(dir: (…))`, numbers of the frame as the held ones are: where the
    /// point a direction held in part is held of starts, which says the way it runs.
    seed: Option<Decl>,
    /// The first statement holding any, whose words the relations are said at.
    at: Span,
}

impl Held {
    /// The hidden point `part` of what is held (`keys::held`).
    fn key(&self, part: &str) -> String { keys::held(&ref_text(&self.of), part) }
}

/// The numbers a `fix` holds, by the vector they are of: `Some` where every one was worked out.
fn numbers(w: &crate::syntax::Written, vector: &str) -> Option<Vec<(usize, f64)>> {
    w.slots().filter_map(|(key, arg)| {
        let k = ["x", "y", "z"].iter().position(|c| key.text == format!("{vector}.{c}"))?;
        Some(match arg {
            Arg::Seed { value, .. } => Some((k, *value)),
            _ => None,
        })
    }).collect()
}

/// The argument `a` where it holds a number of `vector`, as the point `at` a `fix` holds takes it:
/// `dir == (…)` as `(…)`, `dir.x == …` as `x == …`.
fn of_point(a: &OpArg, vector: &str) -> Option<OpArg> {
    match a {
        OpArg::Vector { key: Some(k), parts, span } if k.text == vector =>
            Some(OpArg::Vector { key: None, parts: parts.clone(), span: *span }),
        OpArg::Slot { key, arg } => {
            let (of, member) = key.text.split_once('.')?;
            let key = Name { text: member.to_string(), span: key.span };
            (of == vector).then(|| OpArg::Slot { key, arg: arg.clone() })
        }
        _ => None,
    }
}

impl Walk<'_> {
    /// Each `fix` of an axis's or a plane's numbers in a body standing in a frame, written out as
    /// the module says.
    pub(super) fn held_in_frames(&mut self, alias: &BTreeMap<String, String>) {
        // a traced body is solved for its point and stands in no frame
        if self.sym.is_some() || self.standard.frames.is_empty() {
            return;
        }
        let mut held: BTreeMap<String, Held> = BTreeMap::new();
        // the statements a number is held by, each with what it holds
        let mut said: BTreeMap<usize, String> = BTreeMap::new();
        {
            let look = self.look(alias);
            let decls: BTreeMap<&str, (&Decl, &Scope)> = self.out.iter()
                .filter_map(|(st, _, sc)| match &st.kind {
                    StmtKind::Decl(d) if matches!(d.kind, EntKind::Axis | EntKind::Frame) =>
                        Some((d.name.key().text.as_str(), (d, sc))),
                    _ => None,
                }).collect();
            for (i, (st, _, sc)) in self.out.iter().enumerate() {
                let StmtKind::Relation(r) = &st.kind else { continue };
                let Some(w) = r.form.written().filter(|w| w.word.text == "fix" && !r.claim)
                    else { continue };
                let [op] = &w.ops[..] else { continue };
                let (Some(dir), Some(origin)) = (numbers(w, "dir"), numbers(w, "origin"))
                    else { continue };
                // a direction of no length points nowhere, and is left to be said so
                if dir.is_empty() && origin.is_empty()
                    || dir.len() == 3 && dir.iter().all(|&(_, v)| v == 0.0) {
                    continue;
                }
                let Some((of, plane, at)) = look.find(op, sc)
                    .and_then(|found| declared(&look, &decls, found, 0)) else { continue };
                if plane && !dir.is_empty() {
                    continue; // a plane has no direction of its own: said where it is held
                }
                // a mirrored part standing in a frame may declare no axis or plane, which `mirrors`
                // says (E112): nothing is written out beside one
                let key = ref_text(&of);
                if self.standard.mirrored.iter().any(|m| key.starts_with(m.as_str())) {
                    continue;
                }
                let seed = decls.get(key.as_str()).map(|&(d, _)| d).filter(|d| {
                    d.kind == EntKind::Axis && d.seed_text.iter().take(3).all(Option::is_none)
                        && d.seed.iter().take(3).any(|&v| v != 0.0)
                });
                let stands = at.stands.as_ref().filter(|_| at.closed);
                let Some(frame) = stands.and_then(|s| look.stood_in(s, at)) else { continue };
                let h = held.entry(key.clone()).or_insert_with(|| Held {
                    of, plane, frame, scope: at.clone(),
                    dir: [None; 3], origin: [None; 3], at: w.span, seed: seed.cloned(),
                });
                dir.into_iter().for_each(|(k, v)| h.dir[k] = Some(v));
                origin.into_iter().for_each(|(k, v)| h.origin[k] = Some(v));
                said.insert(i, key);
            }
        }
        if said.is_empty() {
            return;
        }
        let mut made: BTreeSet<String> = BTreeSet::new();
        for (i, one) in std::mem::take(&mut self.out).into_held().enumerate() {
            let Some(key) = said.get(&i) else {
                self.out.push_held(one);
                continue;
            };
            let h = &held[key];
            let (mut st, path, sc) = *one;
            if made.insert(key.clone()) {
                self.points_held(h, &st, &path);
            }
            let StmtKind::Relation(r) = &mut st.kind else { unreachable!("a `fix`") };
            let w = r.form.written_mut().expect("a `fix` as written");
            let mut held_of = Vec::new();
            for (vector, part) in [("dir", keys::HELD_TO), ("origin", keys::HELD_AT)] {
                let args: Vec<OpArg> = w.args.iter().filter_map(|a| of_point(a, vector)).collect();
                if !args.is_empty() {
                    let point = Ref::dotted(&h.key(part), w.ops[0].span);
                    let hold = sets::relation(("fix", w.word.span), Prefix, vec![point], args,
                                              w.span);
                    held_of.push(Stmt { id: st.id, kind: StmtKind::Relation(hold), span: st.span,
                                        chained: st.chained });
                }
            }
            let local = Scope { block: sc.block.clone(), ..beside(&h.scope) };
            self.out.extend(held_of.into_iter().map(|st| (st, path.clone(), local.clone())));
            // what else it holds (a joint's numbers) is the frame's own, and stays as written
            w.args.retain(|a| of_point(a, "dir").or_else(|| of_point(a, "origin")).is_none());
            if !w.args.is_empty() {
                self.out.push((st, path, sc));
            }
        }
    }

    /// The points `h`'s numbers are held of, drawn in its frame, and what relates it to them.
    fn points_held(&mut self, h: &Held, st: &Stmt, path: &[PathStep]) {
        let at = h.at;
        let scope = beside(&h.scope);
        let roles = GeometryRoles { construction: true, ..GeometryRoles::default() };
        let hidden = Annotations { private: true, roles };
        let named = |part: &str| DeclName::Key(Name { text: h.key(part), span: at });
        let here = |part: &str| Ref::dotted(&h.key(part), at);
        let point = |part: &str| StmtKind::Decl(Decl {
            annotations: hidden,
            membership: Membership::written_at(Ref::dotted(&h.frame, at), at),
            ..Decl::point(named(part), [0.0; 2], None)
        });
        let related = |word: &str, ops: Vec<Ref>, args: Vec<OpArg>|
            StmtKind::Relation(sets::relation((word, at), Infix, ops, args, at));
        let any = |v: &[Option<f64>; 3]| v.iter().any(Option::is_some);
        let whole = |v: &[Option<f64>; 3]| v.iter().all(Option::is_some);
        let nowhere = h.origin.iter().all(|&v| v == Some(0.0));
        // its place is its point nearest the frame's origin, which a place held at the origin is,
        // and one held whole beside its direction need not be
        let nearest = !h.plane && any(&h.origin) && !nowhere
            && !(whole(&h.origin) && whole(&h.dir));
        let mut made: Vec<(&str, StmtKind)> = Vec::new();
        if any(&h.dir) || nearest {
            made.push((keys::HELD_FROM, point(keys::HELD_FROM)));
            let place = OpArg::Vector {
                key: None, parts: vec![Arg::seed(0.0, true); 3], span: at,
            };
            made.push(("", StmtKind::Relation(sets::relation(
                ("fix", at), Prefix, vec![here(keys::HELD_FROM)], vec![place], at))));
        }
        if any(&h.dir) {
            let mut to = point(keys::HELD_TO);
            if let (StmtKind::Decl(p), Some(d)) = (&mut to, h.seed.as_ref()) {
                p.seed = d.seed.iter().take(3).copied().collect();
                p.seed_text = vec![None; p.seed.len()];
                p.seed_spans = d.seed_spans.iter().take(3).copied().collect();
                p.hint_span = d.hint_span;
            }
            made.push((keys::HELD_TO, to));
            let mut line = Decl::line(named(keys::HELD_ALONG), here(keys::HELD_FROM),
                                      here(keys::HELD_TO), Default::default());
            line.annotations = hidden;
            made.push((keys::HELD_ALONG, StmtKind::Decl(line)));
            if !whole(&h.dir) {
                made.push(("", related("distance", vec![here(keys::HELD_FROM), here(keys::HELD_TO)],
                                       vec![OpArg::Dim("1".into(), at)])));
            }
            let sense = Name { text: "sense".into(), span: at };
            let same = OpArg::Named(sense, Arg::Word("same".into()));
            made.push(("", related("parallel", vec![h.of.clone(), here(keys::HELD_ALONG)],
                                   vec![same])));
        }
        if any(&h.origin) {
            made.push((keys::HELD_AT, point(keys::HELD_AT)));
            let mut of = h.of.clone();
            if h.plane {
                of.path.push(Seg::Field(Name { text: "origin".into(), span: at }));
            }
            made.push(("", related("coincident", vec![here(keys::HELD_AT), of], Vec::new())));
        }
        if nearest {
            made.push(("", related("level", vec![here(keys::HELD_AT), here(keys::HELD_FROM)],
                                   vec![OpArg::Ent(h.of.clone())])));
        }
        for (part, kind) in made {
            if !part.is_empty() {
                self.names.insert(h.key(part));
            }
            let made = Stmt { id: st.id, kind, span: st.span, chained: crate::syntax::Chained::No };
            self.out.push((made, path.to_vec(), scope.clone()));
        }
    }
}

/// `sc`, a declaration's scope, reading absolute names: what the statements written out beside it
/// name, none of which a source wrote.
fn beside(sc: &Scope) -> Scope {
    Scope { prefixes: vec![String::new()], closed: false, found: true, stands: None, ..sc.clone() }
}

/// The declaration a held name reaches — an axis's own, or the plane whose origin, `u` or `v` it
/// is — with the name of it there, whether it is the plane itself, and the scope it is read at:
/// `P.u` a plane's own axis where the plane was given none, and the axis it was given where it was.
fn declared<'d>(
    look: &Lookup<'_>, decls: &BTreeMap<&str, (&'d Decl, &'d Scope)>,
    (abs, rest): (String, Vec<String>), deep: usize,
) -> Option<(Ref, bool, &'d Scope)> {
    let &(d, sc) = decls.get(abs.as_str())?;
    let of = Ref::dotted(&abs, d.name.span());
    match (d.kind, &rest.iter().map(String::as_str).collect::<Vec<_>>()[..]) {
        (EntKind::Axis | EntKind::Frame, []) => Some((of, d.kind == EntKind::Frame, sc)),
        (EntKind::Frame, [slot @ ("u" | "v")]) => {
            let kid = d.children.get(usize::from(*slot == "v")).and_then(|k| k.first());
            match kid {
                Some(Kid::Ref(given)) if deep < MAX_DEPTH =>
                    declared(look, decls, look.find(given, sc)?, deep + 1),
                Some(Kid::Ref(_)) => None,
                _ => {
                    let mut of = of;
                    of.path.push(Seg::Field(Name { text: slot.to_string(), span: d.name.span() }));
                    Some((of, false, sc))
                }
            }
        }
        _ => None,
    }
}
