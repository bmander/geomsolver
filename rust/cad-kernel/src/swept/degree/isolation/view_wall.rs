//! Pair visits on the common part of every internal cut in one
//! rectangular source chart. ViewTransfer.wall transports the
//! target identity via the common source root.
use super::*;
use std::collections::BTreeMap;

/// The two region indices are ordered by increasing source coordinate
/// across the cut. The entire overlap is the intersection of their
/// closed boxes. Visits are paired by rank in the requested stack.
#[derive(Debug)]
pub struct ViewWall {
    pub regions: [usize; 2],
    pub axis: usize,
    /// False if either side is incomplete, or if identity, orientation
    /// or integer counts cannot be transported over the whole wall.
    pub matched: bool,
}

fn agrees(index: &SectionIndex, dir: V, poses: &PoseCache, a: &ViewRegion, b: &ViewRegion) -> bool {
    let (Ok(left), Ok(right)) = (&a.checks, &b.checks) else {
        return false;
    };
    if left.len() != right.len() {
        return false;
    }
    let origins = [0, 1, 2].map(|k| Iv::new(a.lo[k].max(b.lo[k]), a.hi[k].min(b.hi[k])));
    let line = Query::new(origins, dir, None, &[]).projection;
    let inside = |mut r: RootBox, q: RootBox| {
        if contains_lift(index, q.unique, r.within) {
            return true;
        }
        Equations {
            index,
            line: &line,
            cell: r.unique,
            shared: true,
            poses,
        }
        .restrict(&mut r);
        contains_lift(index, q.unique, r.within)
    };
    left.iter().zip(right).all(|(p, q)| {
        let (Ok(u), Ok(v)) = (&p.target, &q.target) else {
            return false;
        };
        let (x, y) = (p.visit, q.visit);
        x.before == y.before
            && x.after == y.after
            && u.reversed == v.reversed
            && x.root.unique.generator == y.root.unique.generator
            && x.root.unique.on_sheet == y.root.unique.on_sheet
            && (inside(x.root, y.root) || inside(y.root, x.root))
    })
}

// The regions are leaves of a single rectangular partition. On each
// plane the upper and lower edges separately have disjoint interiors.
// Merge the two lists to include every positive-length overlap, also
// where one edge is met by multiple smaller edges.
pub(super) fn walls(
    cover: &RegionCover,
    regions: &[ViewRegion],
    poses: &PoseCache,
) -> Option<Vec<ViewWall>> {
    let root = &cover.nodes[0];
    let axes: Vec<_> = (0..3).filter(|&k| root.lo[k] < root.hi[k]).collect();
    let &[u, v] = axes.as_slice() else {
        return None;
    };
    let mut result = Vec::new();
    for (axis, along) in [(u, v), (v, u)] {
        let mut cuts = BTreeMap::new();
        for (i, r) in regions.iter().enumerate() {
            for (side, at) in [r.hi[axis], r.lo[axis]].into_iter().enumerate() {
                if at != root.lo[axis] && at != root.hi[axis] {
                    cuts.entry(limit_bits(at))
                        .or_insert_with(|| [Vec::new(), Vec::new()])[side]
                        .push(i);
                }
            }
        }
        for [mut lower, mut upper] in cuts.into_values() {
            for side in [&mut lower, &mut upper] {
                side.sort_unstable_by(|&i, &j| {
                    regions[i].lo[along].total_cmp(&regions[j].lo[along])
                });
            }
            let (mut l, mut h) = (0, 0);
            while l < lower.len() && h < upper.len() {
                let pair = [lower[l], upper[h]];
                let [a, b] = pair.map(|i| &regions[i]);
                if a.hi[along] > b.lo[along] && b.hi[along] > a.lo[along] {
                    result.push(ViewWall {
                        regions: pair,
                        axis,
                        matched: agrees(cover.index, cover.dir, poses, a, b),
                    });
                }
                l += usize::from(a.hi[along] <= b.hi[along]);
                h += usize::from(b.hi[along] <= a.hi[along]);
            }
        }
    }
    Some(result)
}
