//! **A condition asked of every face of a set** (§6.21, #993): `every b in S.faces: COND` in a set
//! of faces' condition, `{ a | a in flats.faces; every b in flats.faces: area(b) <= area(a) }`.  It
//! is one read of faces, whatever it ranges over (`FaceRead::Every`): what each name of its
//! condition stands for is found once for the face the set asks of, and the condition decided face
//! by face over what the body has of `S`, up to the first that breaks it.  So a set keeps one
//! record for each face it is asked of, the faces each `S` holds kept once for them all (`List`),
//! and `EveryRead::decide` is the one rule where the drawing is seeded and where it solves.

use std::collections::BTreeMap;

use super::{Drawn, FaceAt, MeasuredRead};
use crate::expr::{Ast, Cmp, Cond, Measure};
use crate::solid::faces::Layered;
use crate::syntax::Span;

/// The faces an `every` ranges over, each by its absolute name (`FaceAt::name`), in the order the
/// set holds them.
#[derive(Clone, Debug, PartialEq)]
pub struct List {
    pub faces: Vec<FaceAt>,
    /// Their places in name order: what one is looked up by.
    order: Vec<usize>,
}

impl List {
    pub fn new(faces: Vec<FaceAt>) -> List {
        let mut order: Vec<usize> = (0..faces.len()).collect();
        order.sort_by(|&a, &b| faces[a].name.cmp(&faces[b].name));
        List { faces, order }
    }

    fn holds(&self, name: &str) -> bool {
        self.order.binary_search_by(|&k| self.faces[k].name.as_str().cmp(name)).is_ok()
    }
}

/// What a name of the condition stands for, but the ones an `every` binds.
#[derive(Clone, Debug, PartialEq)]
pub enum Stands {
    Face(FaceAt),
    /// The faces of a set or a path, by place in the lists.
    Faces(usize),
    /// What is drawn, by its absolute name.
    Drawn(String),
}

/// **What `every b in S: COND` read of faces**: the condition with every number the document names
/// written in it, what each other name of it stands for, and how it came out.
#[derive(Clone, Debug, PartialEq)]
pub struct EveryRead {
    /// As it is written.
    pub text: String,
    /// The name each face of the list stands under.
    pub bound: String,
    /// What it ranges over, by place in the lists.
    pub over: usize,
    pub cond: Cond,
    pub names: BTreeMap<String, Stands>,
    /// The face the set asks it of; none where it is claimed (`FacesClaimed`).
    pub on: Option<FaceAt>,
    /// The first face that broke it where the drawing is seeded, by place in its list: none where
    /// it held.
    pub broke: Option<usize>,
}

/// **A claim over a set of faces** (§9.7, #993), `claim every b in S.faces: COND`: what it reads,
/// judged where the drawing solves (`program::judge_faces`).
#[derive(Clone, Debug)]
pub struct FacesClaimed {
    pub text: String,
    pub span: Span,
    /// The statement it is.
    pub stmt: crate::syntax::StmtId,
    pub read: EveryRead,
}

/// What the faces and the names of a read are read off, where the drawing stands.
pub trait Pose {
    fn solid(&self, name: &str) -> Option<&Layered>;
    fn drawn(&self, name: &str) -> Option<Drawn>;
}

impl EveryRead {
    /// Every solid whose faces it reads.
    pub fn solids<'r>(&'r self, lists: &'r [List]) -> Vec<&'r str> {
        let over = [self.over].into_iter().chain(self.names.values().filter_map(|s| match s {
            Stands::Faces(k) => Some(*k),
            _ => None,
        }));
        // (each list is of one solid)
        over.filter_map(|k| Some(lists[k].faces.first()?.solid.as_str()))
            .chain(self.names.values().filter_map(|s| match s {
                Stands::Face(f) => Some(f.solid.as_str()),
                _ => None,
            })).collect()
    }

    /// The first face of its list its condition does not hold of, by place, or `None` where it
    /// holds of them all; the place of one it cannot be read of as `Err`.
    pub fn decide(&self, lists: &[List], pose: &dyn Pose) -> Result<Option<usize>, usize> {
        for (k, held) in self.each(lists, pose) {
            if !held.ok_or(k)? {
                return Ok(Some(k));
            }
        }
        Ok(None)
    }

    /// Each face of its list there is any of, once however many names it goes by, by place, with whether its condition holds of it:
    /// `None` where it cannot be read of it.
    pub fn each<'r>(&'r self, lists: &'r [List], pose: &'r dyn Pose)
        -> impl Iterator<Item = (usize, Option<bool>)> + 'r {
        let at = Reading { names: &self.names, lists, pose };
        let list = &lists[self.over].faces;
        list.iter().enumerate().filter_map(move |(k, f)| (at.there(f) && !at.again(&list[..k], f))
            .then(|| (k, at.holds(&self.cond, &mut vec![(self.bound.as_str(), f)]))))
    }

    /// What each measurement the condition makes comes to with face `k` of its list under its name,
    /// as written: `None` of a face that has none.  Not those of a face an `every` in it names.
    pub fn measured(&self, lists: &[List], pose: &dyn Pose, k: usize)
        -> Vec<(String, Measure, Option<f64>)> {
        let at = Reading { names: &self.names, lists, pose };
        let bound = [(self.bound.as_str(), &lists[self.over].faces[k])];
        let mut out: Vec<(String, Measure, Option<f64>)> = Vec::new();
        for (m, of) in self.cond.measures() {
            let text = m.text(&of);
            let Some(f) = at.face(&of[0], &bound) else { continue };
            let read = pose.solid(&f.solid).and_then(|s| s.faces(f.layer).measures(&f.face, m));
            if let (Some(Ok(v)), false) = (read, out.iter().any(|(t, ..)| *t == text)) {
                out.push((text, m, v));
            }
        }
        out
    }
}

struct Reading<'r> {
    names: &'r BTreeMap<String, Stands>,
    lists: &'r [List],
    pose: &'r dyn Pose,
}

impl<'r> Reading<'r> {
    /// Whether anything is left of the face: one the body's other terms took in is listed, and is
    /// no face of it to ask of.
    fn there(&self, f: &FaceAt) -> bool {
        self.pose.solid(&f.solid).is_none_or(|s| !s.faces(f.layer).eaten(&f.face))
    }

    /// The face `name` stands for: the innermost it is bound to, or its own.
    fn face(&self, name: &str, bound: &[(&'r str, &'r FaceAt)]) -> Option<&'r FaceAt> {
        bound.iter().rev().find(|(n, _)| *n == name).map(|(_, f)| *f)
            .or_else(|| match self.names.get(name)? {
                Stands::Face(f) => Some(f),
                _ => None,
            })
    }

    /// Whether two names are one face's: the same name, or two operands' faces flush (#1930).
    fn one(&self, p: &FaceAt, q: &FaceAt) -> bool {
        p.name == q.name || p.solid == q.solid && self.pose.solid(&p.solid)
            .is_some_and(|s| s.flush(p.layer.max(q.layer)).one(&p.face, &q.face))
    }

    /// Whether one of the names `before` is the face `f`'s too.
    fn again(&self, before: &[FaceAt], f: &FaceAt) -> bool {
        self.pose.solid(&f.solid).is_some_and(|s| s.flush(f.layer).shared(&f.face).is_some())
            && before.iter().any(|g| self.one(g, f))
    }

    /// Whether `c` holds, `None` where it cannot be read.
    fn holds(&self, c: &'r Cond, bound: &mut Vec<(&'r str, &'r FaceAt)>) -> Option<bool> {
        Some(match c {
            Cond::And(a, b) => self.holds(a, bound)? && self.holds(b, bound)?,
            Cond::Or(a, b) => self.holds(a, bound)? || self.holds(b, bound)?,
            Cond::Not(a) => !self.holds(a, bound)?,
            Cond::Every { name, of, cond, .. } => {
                let Stands::Faces(over) = self.names.get(of)? else { return None };
                let mut all = true;
                for f in self.lists[*over].faces.iter().filter(|f| self.there(f)) {
                    bound.push((name, f));
                    let held = self.holds(cond, bound);
                    bound.pop();
                    all = held?;
                    if !all {
                        break;
                    }
                }
                all
            }
            // two names, for what they stand for
            Cond::Cmp(op @ (Cmp::Eq | Cmp::Ne), Ast::Var(x), Ast::Var(y)) => {
                let same = match (self.face(x, bound), self.face(y, bound)) {
                    (Some(p), Some(q)) => self.one(p, q),
                    (None, None) => self.names.get(x)? == self.names.get(y)?,
                    _ => false,
                };
                same == (*op == Cmp::Eq)
            }
            Cond::Cmp(..) => MeasuredRead::decide(c, &|by, name| {
                let f = self.face(name, bound).ok_or("no face")?;
                self.pose.solid(&f.solid).and_then(|s| s.faces(f.layer).measures(&f.face, by))
                    .ok_or("no face")?
            }).ok()?,
            Cond::In(x, y) => match (self.face(x, bound), self.face(y, bound)) {
                (Some(p), Some(q)) => self.one(p, q),
                (Some(p), None) => {
                    let Stands::Faces(of) = self.names.get(y)? else { return None };
                    let of = &self.lists[*of];
                    of.holds(&p.name) || of.faces.first().is_some_and(|f| f.solid == p.solid)
                        && self.pose.solid(&p.solid).is_some_and(|s| s.flush(p.layer)
                            .among(&p.face, of.faces.iter().map(|f| f.face.as_str())))
                }
                (None, Some(f)) => {
                    let Stands::Drawn(p) = self.names.get(x)? else { return None };
                    let Drawn::Point(p) = self.pose.drawn(p)? else { return None };
                    self.pose.solid(&f.solid)?.faces(f.layer).through(&f.face, p)?.ok()?
                }
                (None, None) => return None,
            },
            // a pair is read in the later of the layers its faces are (`Layers::layer`)
            Cond::Meets(x, y) => {
                let (p, q) = (self.face(x, bound)?, self.face(y, bound)?);
                if p.solid != q.solid {
                    return None;
                }
                let (read, layer) = (self.pose.solid(&p.solid)?, p.layer.max(q.layer));
                // (one the boundary has under no name of its own is told of by none)
                if [p, q].iter().any(|f| read.faces(layer).unnamed(&f.face).is_some()) { return None }
                read.meets(layer).meets(&p.face, &q.face)
            }
            Cond::Along(w, x, line) => {
                let (f, Stands::Drawn(line)) = (self.face(x, bound)?, self.names.get(line)?) else {
                    return None;
                };
                let Drawn::Direction(d) = self.pose.drawn(line)? else { return None };
                self.pose.solid(&f.solid)?.lays(f.layer).holds(&f.face, *w, d)?.ok()?
            }
        })
    }
}

// Object file schema.
crate::record!(FacesClaimed { text, span, stmt, read });
crate::record!(List { faces, order });
crate::choice!(Stands { Face(a0), Faces(a0), Drawn(a0) });
crate::record!(EveryRead { text, bound, over, cond, names, on, broke });
