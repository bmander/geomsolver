//! What the walk has emitted, in source order.

use super::{PathStep, Scope};
use crate::syntax::Stmt;

/// One statement emitted: the copy it is under, and the scope its references are read in.
pub(super) type One = (Stmt, Vec<PathStep>, Scope);

/// **The statements emitted so far, each held by a pointer**: a block over a chain's edges or a
/// solid's faces stands among the others, and its copies are spliced in where it stood, so each
/// moves whatever stands after it.  A statement and its scope are kilobytes and a drawing's
/// expansion tens of thousands of them, so moved whole they cost a copy of the whole drawing for
/// every block.
#[derive(Default)]
pub(super) struct Emitted(Vec<Box<One>>);

impl Emitted {
    pub(super) fn len(&self) -> usize { self.0.len() }

    pub(super) fn push(&mut self, one: One) { self.0.push(Box::new(one)); }

    /// One already held, moved as it stands.
    pub(super) fn push_held(&mut self, one: Box<One>) { self.0.push(one); }

    pub(super) fn iter(&self) -> impl DoubleEndedIterator<Item = &One> + ExactSizeIterator {
        self.0.iter().map(|b| &**b)
    }

    pub(super) fn iter_mut(&mut self) -> impl DoubleEndedIterator<Item = &mut One> + ExactSizeIterator {
        self.0.iter_mut().map(|b| &mut **b)
    }

    /// Each as it is held, in order.
    pub(super) fn into_held(self) -> std::vec::IntoIter<Box<One>> { self.0.into_iter() }

    pub(super) fn retain(&mut self, keep: impl Fn(&One) -> bool) { self.0.retain(|b| keep(b)); }

    pub(super) fn remove(&mut self, at: usize) { self.0.remove(at); }

    /// Those of `made`, put in before what stands at `at`.
    pub(super) fn splice(&mut self, at: usize, made: Emitted) { self.0.splice(at..at, made.0); }

    /// Those of `made` after these, `made` left empty.
    pub(super) fn append(&mut self, made: &mut Emitted) { self.0.append(&mut made.0); }

    /// Those from `from` on, taken out.
    pub(super) fn take_from(&mut self, from: usize) -> Emitted { Emitted(self.0.split_off(from)) }
}

impl std::ops::Index<usize> for Emitted {
    type Output = One;
    fn index(&self, i: usize) -> &One { &self.0[i] }
}

impl std::ops::IndexMut<usize> for Emitted {
    fn index_mut(&mut self, i: usize) -> &mut One { &mut self.0[i] }
}

impl Extend<One> for Emitted {
    fn extend<I: IntoIterator<Item = One>>(&mut self, of: I) { self.0.extend(of.into_iter().map(Box::new)); }
}
