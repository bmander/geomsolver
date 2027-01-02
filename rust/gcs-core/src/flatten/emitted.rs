//! What the walk has emitted, in source order.

use super::{PathStep, Scope};
use crate::model::EntKind;
use crate::syntax::{Stmt, StmtKind};
use std::cell::RefCell;
use std::collections::BTreeSet;

/// One statement emitted: the copy it is under, and the scope its references are read in.
pub(super) type One = (Stmt, Vec<PathStep>, Scope);

/// **The statements emitted so far, each held by a pointer**: a block over a chain's edges or a
/// solid's faces stands among the others, and its copies are spliced in where it stood, so each
/// moves whatever stands after it.  A statement and its scope are kilobytes and a drawing's
/// expansion tens of thousands of them, so moved whole they cost a copy of the whole drawing for
/// every block.
#[derive(Default)]
pub(super) struct Emitted {
    held: Vec<Box<One>>,
    /// How many of them are read for the solids they declare, and those by name
    /// (`Emitted::declares_solid`).
    solids: RefCell<(usize, BTreeSet<String>)>,
}

impl Emitted {
    /// Those held, to be changed in place: what was read of them is read again.
    fn changed(&mut self) -> &mut Vec<Box<One>> {
        *self.solids.get_mut() = Default::default();
        &mut self.held
    }

    /// Whether one of them declares a solid by the absolute name `abs`: each read once, those
    /// pushed since the last asking as it is asked (#1986).
    pub(super) fn declares_solid(&self, abs: &str) -> bool {
        let (read, solids) = &mut *self.solids.borrow_mut();
        solids.extend(self.held[*read..].iter().filter_map(|one| match &one.0.kind {
            StmtKind::Decl(d) if d.kind == EntKind::Solid => Some(d.name.key().text.clone()),
            _ => None,
        }));
        *read = self.held.len();
        solids.contains(abs)
    }

    pub(super) fn len(&self) -> usize { self.held.len() }

    pub(super) fn push(&mut self, one: One) { self.held.push(Box::new(one)); }

    /// One already held, moved as it stands.
    pub(super) fn push_held(&mut self, one: Box<One>) { self.held.push(one); }

    pub(super) fn iter(&self) -> impl DoubleEndedIterator<Item = &One> + ExactSizeIterator {
        self.held.iter().map(|b| &**b)
    }

    pub(super) fn iter_mut(&mut self) -> impl DoubleEndedIterator<Item = &mut One> + ExactSizeIterator {
        self.changed().iter_mut().map(|b| &mut **b)
    }

    /// Each as it is held, in order.
    pub(super) fn into_held(self) -> std::vec::IntoIter<Box<One>> { self.held.into_iter() }

    pub(super) fn retain(&mut self, keep: impl Fn(&One) -> bool) {
        self.changed().retain(|b| keep(b));
    }

    pub(super) fn remove(&mut self, at: usize) { self.changed().remove(at); }

    /// Those of `made`, put in before what stands at `at`.
    pub(super) fn splice(&mut self, at: usize, made: Emitted) {
        self.changed().splice(at..at, made.held);
    }

    /// Those of `made` after these, `made` left empty.
    pub(super) fn append(&mut self, made: &mut Emitted) { self.held.append(made.changed()); }

    /// Those from `from` on, taken out.
    pub(super) fn take_from(&mut self, from: usize) -> Emitted {
        Emitted { held: self.changed().split_off(from), ..Emitted::default() }
    }
}

impl std::ops::Index<usize> for Emitted {
    type Output = One;
    fn index(&self, i: usize) -> &One { &self.held[i] }
}

impl std::ops::IndexMut<usize> for Emitted {
    fn index_mut(&mut self, i: usize) -> &mut One { &mut self.changed()[i] }
}

impl Extend<One> for Emitted {
    fn extend<I: IntoIterator<Item = One>>(&mut self, of: I) {
        self.held.extend(of.into_iter().map(Box::new));
    }
}
