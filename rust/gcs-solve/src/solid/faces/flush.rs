//! **Which names of a body are names of one face** (#1930): a face on the boundary of two of a body's
//! operands answers to its name in each (`BodyFaces::names`), so what a set or a `when` asks of a name
//! (`a == b`, `c in B`) is asked of the face, and comes out alike by either.
use super::ListedFaces;
use std::collections::{BTreeMap, BTreeSet};

/// The listed faces (`face_paths`) that share a patch of the boundary with another, each by its name
/// from the solid and its patches: none where no two operands' faces are flush.  A round's cap lying on
/// a face (`BodyFaces::with_caps`) is that round's alone, and shares none.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Flush {
    faces: BTreeMap<String, BTreeSet<usize>>,
}

impl Flush {
    /// The faces of `listed` that share a patch.
    pub fn of(listed: &ListedFaces) -> Flush {
        let own = || listed.faces.iter().filter_map(|(name, own)| {
            Some((name, own.as_ref()?.iter().copied().filter(|&k| !listed.read.is_cap(k))))
        });
        let mut named = vec![0; listed.read.paths().len()];
        own().flat_map(|(_, own)| own).for_each(|k| named[k] += 1);
        let faces = own().map(|(name, own)| (name, own.collect::<BTreeSet<usize>>()))
            .filter(|(_, own)| own.iter().any(|&k| named[k] > 1))
            .map(|(name, own)| (name.clone(), own)).collect();
        Flush { faces }
    }

    /// Whether `a` and `b` name one face: the same patches, and no others.
    pub fn one(&self, a: &str, b: &str) -> bool {
        a == b || self.faces.get(a).is_some_and(|x| self.faces.get(b) == Some(x))
    }

    /// Whether the whole of face `a` is among the faces `of`.
    pub fn among<'s>(&self, a: &str, of: impl IntoIterator<Item = &'s str>) -> bool {
        let Some(own) = self.faces.get(a) else { return of.into_iter().any(|b| b == a) };
        let held: BTreeSet<usize> = of.into_iter().filter_map(|b| self.faces.get(b)).flatten()
            .copied().collect();
        own.is_subset(&held)
    }

    /// The patches of the face `a` names, where it shares one with another name: what it is known by.
    pub fn shared(&self, a: &str) -> Option<&BTreeSet<usize>> { self.faces.get(a) }

    /// The first name, in order, of the face `a` names.
    pub fn first<'s>(&'s self, a: &'s str) -> &'s str {
        let Some(own) = self.faces.get(a) else { return a };
        self.faces.iter().find(|(_, x)| *x == own).map_or(a, |(name, _)| name)
    }

    /// Two faces one patch is a part of that `other` has on no patch together, or the other way round:
    /// none where each name shares with the same names in both.
    pub fn apart_from(&self, other: &Flush) -> Option<[String; 2]> {
        let pairs = |f: &Flush| -> BTreeMap<[String; 2], (bool, bool)> {
            let mut by: BTreeMap<usize, Vec<&String>> = BTreeMap::new();
            f.faces.iter().for_each(|(n, own)| own.iter().for_each(|&k| by.entry(k).or_default().push(n)));
            by.values().flat_map(|ns| ns.iter().enumerate().flat_map(move |(i, a)| ns[i + 1..].iter().map(move |b| (*a, *b))))
                .map(|(a, b)| {
                    let (x, y) = (&f.faces[a], &f.faces[b]);
                    ([a.clone(), b.clone()], (x.is_subset(y), y.is_subset(x)))
                }).collect()
        };
        let (a, b) = (pairs(self), pairs(other));
        a.iter().find(|(k, v)| b.get(*k) != Some(v)).or_else(|| b.iter().find(|(k, v)| a.get(*k) != Some(v)))
            .map(|(k, _)| k.clone())
    }
}

crate::record!(Flush { faces });
