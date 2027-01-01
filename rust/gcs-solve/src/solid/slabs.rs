//! Facets cut into slabs, and the tree of their boxes that rays are culled by.
//!
//! A drilled face is triangulated in long thin triangles, and the box round one that runs across
//! the part covers much of the part: the boxes over any one place grew with the holes, and with
//! them what a ray was tried against (#1905).  So a long facet is boxed in several pieces, each
//! the box round what a slab square to its longest side holds of it.  Only the boxes are cut: what
//! a ray meets is still asked of the whole facet.
//!
//! The tree is split where the boxes' surfaces are least, not at the middle one (`bvh::Bvh`): a
//! long slab beside a hundred small facets otherwise makes the node of its eight as long as it is.
use super::Box3;

/// Into how many slabs to cut each region, by how much its box holds beside it (`waste`).
///
/// A region of waste `w` cut in `k` leaves about `w / k`, so the total left by a given number of
/// pieces is least where each region has them as the root of its waste.  They are dealt so that
/// there are never more than twice as many pieces as regions, one at least to each.
pub fn pieces(waste: &[f64]) -> Vec<usize> {
    let roots: Vec<f64> = waste.iter().map(|w| w.max(0.0).sqrt()).collect();
    let mean = roots.iter().sum::<f64>() / roots.len().max(1) as f64;
    roots.iter().map(|r| if mean > 0.0 && mean.is_finite() { ((r / mean) as usize).max(1) } else { 1 })
        .collect()
}

/// What a box of a flat region of this area and unit normal `n` holds beside the region, seen
/// along the three axes and added up: nothing for a rectangle square to them.
pub fn waste(b: &Box3, n: [f64; 3], area: f64) -> f64 {
    half_surface(b) - area * (n[0].abs() + n[1].abs() + n[2].abs())
}

/// The boxes round what each of `count` equal slabs, square to the longest side of the box `of`
/// the segments, holds of them, the empty ones left out.  A region bounded by the segments has its
/// part in a slab in that slab's box.  Exact but for the rounding of a point worked out along a
/// segment, which the caller's margin covers.
pub fn slabs(segments: &[[[f64; 3]; 2]], of: &Box3, count: usize) -> Vec<Box3> {
    let axis = (0..3).max_by(|&a, &b| (of.hi[a] - of.lo[a]).total_cmp(&(of.hi[b] - of.lo[b])))
        .expect("three axes");
    let (lo, width) = (of.lo[axis], of.hi[axis] - of.lo[axis]);
    let wall = |i: usize| if i == count { of.hi[axis] } else { lo + width * (i as f64 / count as f64) };
    let mut out = vec![Box3::empty(); count];
    for &[a, b] in segments {
        let (a, b) = if a[axis] <= b[axis] { (a, b) } else { (b, a) };
        // (one to either side, for the rounding: a slab the segment misses is passed by)
        let slab = |x: f64| ((x - lo) / width * count as f64) as usize;
        for i in slab(a[axis]).saturating_sub(1)..=(slab(b[axis]) + 1).min(count - 1) {
            let (from, to) = (wall(i), wall(i + 1));
            if b[axis] < from || a[axis] > to { continue }
            let at = |x: f64| {
                let t = (x - a[axis]) / (b[axis] - a[axis]);
                std::array::from_fn(|k| if k == axis { x } else { a[k] + t * (b[k] - a[k]) })
            };
            out[i].add(if a[axis] >= from { a } else { at(from) });
            out[i].add(if b[axis] <= to { b } else { at(to) });
        }
    }
    out.retain(|b| !b.is_empty());
    out
}

/// A tree over boxes, each of an item (several of one, where it is cut), asked by rays alone.
#[derive(Clone, Debug)]
pub struct Tree {
    nodes: Vec<Node>,
    items: Vec<(usize, Box3)>,
}

/// A node and its subtree, in preorder: `end` is the node past it.  A leaf's items are `count`
/// from `first`; an inner node has none.
#[derive(Clone, Debug)]
struct Node {
    bounds: Box3,
    end: usize,
    first: usize,
    count: usize,
}

/// The most items of a leaf.
const LEAF: usize = 8;
/// The slices a node's items are counted in along each axis, one of whose walls divides it.
const SLICES: usize = 16;
/// The depth past which a node is halved, so that no arrangement of boxes grows a deep tree.
const DEEP: usize = 48;

impl Tree {
    pub fn new(mut items: Vec<(usize, Box3)>) -> Self {
        let mut nodes = Vec::new();
        if !items.is_empty() { grow(&mut items, 0, 0, &mut nodes); }
        Self { nodes, items }
    }

    /// Visit the item of each box the ray `p + t·d` meets for `t` from `near` to `far`: at least
    /// each as `Box3::meets` says.  A `None` from `f` stops it.
    pub fn visit(&self, p: [f64; 3], d: [f64; 3], near: f64, far: f64,
                 mut f: impl FnMut(usize) -> Option<()>) -> Option<()> {
        let mut i = 0;
        while i < self.nodes.len() {
            let node = &self.nodes[i];
            if !meets(&node.bounds, p, d, near, far) {
                i = node.end;
                continue;
            }
            for (item, b) in &self.items[node.first..node.first + node.count] {
                if meets(b, p, d, near, far) { f(*item)?; }
            }
            i += 1;
        }
        Some(())
    }
}

/// `Box3::meets`, its arithmetic, as far as `far`.
fn meets(b: &Box3, p: [f64; 3], d: [f64; 3], mut near: f64, mut far: f64) -> bool {
    for k in 0..3 {
        if d[k] == 0.0 {
            if p[k] < b.lo[k] || p[k] > b.hi[k] { return false }
        } else {
            let a = (b.lo[k] - p[k]) / d[k];
            let z = (b.hi[k] - p[k]) / d[k];
            near = near.max(a.min(z));
            far = far.min(a.max(z));
            if far < near { return false }
        }
    }
    true
}

fn join(a: &mut Box3, b: &Box3) {
    a.add(b.lo);
    a.add(b.hi);
}

fn half_surface(b: &Box3) -> f64 {
    let d: [f64; 3] = std::array::from_fn(|k| b.hi[k] - b.lo[k]);
    d[1] * d[2] + d[2] * d[0] + d[0] * d[1]
}

fn grow(items: &mut [(usize, Box3)], first: usize, depth: usize, nodes: &mut Vec<Node>) {
    let mut bounds = Box3::empty();
    for (_, b) in items.iter() { join(&mut bounds, b); }
    let slot = nodes.len();
    nodes.push(Node { bounds, end: slot + 1, first, count: items.len() });
    if items.len() <= LEAF { return }
    nodes[slot].count = 0;
    let at = match depth < DEEP { true => divide(items), false => None };
    let at = at.unwrap_or_else(|| {
        let side = |k: usize| bounds.hi[k] - bounds.lo[k];
        let axis = (0..3).max_by(|&a, &b| side(a).total_cmp(&side(b))).expect("three axes");
        let mid = items.len() / 2;
        items.select_nth_unstable_by(mid, |(i, a), (j, b)| {
            middle(a, axis).total_cmp(&middle(b, axis)).then(i.cmp(j))
        });
        mid
    });
    let (left, right) = items.split_at_mut(at);
    grow(left, first, depth + 1, nodes);
    grow(right, first + at, depth + 1, nodes);
    nodes[slot].end = nodes.len();
}

fn middle(b: &Box3, axis: usize) -> f64 { b.lo[axis] * 0.5 + b.hi[axis] * 0.5 }

/// The items put in order about the wall that leaves the least surface times items on its two
/// sides, and how many are before it; `None` where no wall parts their middles.
fn divide(items: &mut [(usize, Box3)]) -> Option<usize> {
    let mut middles = Box3::empty();
    for (_, b) in items.iter() { middles.add(std::array::from_fn(|k| middle(b, k))); }
    let slice = |b: &Box3, axis: usize| {
        let (lo, hi) = (middles.lo[axis], middles.hi[axis]);
        (((middle(b, axis) - lo) / (hi - lo) * SLICES as f64) as usize).min(SLICES - 1)
    };
    let mut best: Option<(f64, usize, usize)> = None;
    for axis in 0..3 {
        let width = middles.hi[axis] - middles.lo[axis];
        if !(width > 0.0 && width.is_finite()) { continue }
        let mut slices = [(Box3::empty(), 0usize); SLICES];
        for (_, b) in items.iter() {
            let s = &mut slices[slice(b, axis)];
            join(&mut s.0, b);
            s.1 += 1;
        }
        // what lies past each wall, from the last back, then what lies before it
        let cost = |(b, n): &(Box3, usize)| half_surface(b) * *n as f64;
        let add = |a: &mut (Box3, usize), b: &(Box3, usize)| {
            if b.1 > 0 { join(&mut a.0, &b.0); a.1 += b.1; }
        };
        let mut past = [0.0; SLICES];
        let mut side = (Box3::empty(), 0);
        for i in (1..SLICES).rev() {
            add(&mut side, &slices[i]);
            past[i] = if side.1 > 0 { cost(&side) } else { f64::INFINITY };
        }
        let mut side = (Box3::empty(), 0);
        for wall in 1..SLICES {
            add(&mut side, &slices[wall - 1]);
            let total = cost(&side) + past[wall];
            if side.1 > 0 && total < best.map_or(f64::INFINITY, |b| b.0) { best = Some((total, axis, wall)); }
        }
    }
    let (_, axis, wall) = best?;
    let (before, after): (Vec<_>, Vec<_>) = items.iter().partition(|(_, b)| slice(b, axis) < wall);
    items[..before.len()].copy_from_slice(&before);
    items[before.len()..].copy_from_slice(&after);
    Some(before.len())
}
