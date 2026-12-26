//! Disjoint sets with path halving: which of `n` elements have been joined.

use std::collections::BTreeSet;

pub struct UnionFind {
    pub parent: Vec<i32>,
}

impl UnionFind {
    pub fn new(n: usize) -> UnionFind {
        UnionFind { parent: (0..n as i32).collect() }
    }

    pub fn find(&mut self, a: usize) -> usize {
        let mut a = a;
        while self.parent[a] as usize != a {
            let g = self.parent[self.parent[a] as usize];
            self.parent[a] = g;
            a = g as usize;
        }
        a
    }

    pub fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.parent[rb] = ra as i32;
        }
    }

    /// Dense component label per element (0..k-1 in first-seen order) and k.
    pub fn labels(&mut self) -> (Vec<usize>, usize) {
        let n = self.parent.len();
        let mut roots: Vec<(usize, usize)> = Vec::new();
        let mut label = vec![0usize; n];
        for i in 0..n {
            let r = self.find(i);
            let l = match roots.iter().find(|&&(k, _)| k == r) {
                Some(&(_, v)) => v,
                None => {
                    let v = roots.len();
                    roots.push((r, v));
                    v
                }
            };
            label[i] = l;
        }
        (label, roots.len())
    }
}

/// Of the pairs `near` (how far apart, and which two of `n`), those to join beside the pairs `joined`
/// already holds, put after them, **no group left with two that one owner owns** (`whose`, each owned
/// one and its owner). Two of one owner's could be joined through a third, each pair allowed: so the
/// nearest pair is taken first, and one whose two groups each hold something of one owner's is left out.
///
/// **Where joining every pair would put no two of an owner's in one group, the groups are those of joining
/// every pair**: a group made on the way is part of one of those, so none holds two of an owner's, and no
/// pair is left out but one already joined. The order changes nothing then.
pub fn joined_apart<O: Ord+Copy>(mut near: Vec<(f64,usize,usize)>,whose: impl IntoIterator<Item=(usize,O)>,n: usize,joined: &mut Vec<(u32,u32)>) {
    near.sort_by(|a,b| a.0.total_cmp(&b.0).then((a.1,a.2).cmp(&(b.1,b.2))));
    let mut group = UnionFind::new(n);
    for &(v,w) in &*joined { group.union(v as usize,w as usize); }
    let mut owners = vec![BTreeSet::new();n];
    for (v,o) in whose { owners[group.find(v)].insert(o); }
    for (_,v,w) in near {
        let (a,b) = (group.find(v),group.find(w));
        if a == b || !owners[a].is_disjoint(&owners[b]) { continue }
        group.union(a,b);
        let more = std::mem::take(&mut owners[b]);
        owners[a].extend(more);
        joined.push((v as u32,w as u32));
    }
}
