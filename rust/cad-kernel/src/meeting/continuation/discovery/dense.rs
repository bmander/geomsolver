//! Search two parameter trees together. Each split belongs to one
//! surface, so all its partners reuse both the enclosure and the center.
//! No product of the two sets of knot spans is materialized.
use super::{columns, graph, possible, Cell};
use crate::enclose::{
    c3, cross3, dot3, sub3,
    tiles::{halves, position, Rect, Tile},
    Enclosed, Patch, I3,
};
use crate::geom::{Box3, Surface, V};
use crate::util::{
    interval::Iv,
    space::{cross, dot},
};
use std::cell::OnceCell;

// Work limits, never criteria for excluding a cell.
const PAIRS: usize = 49_152;
const GRAPHS: usize = 128;
const DEPTH: usize = 80;

// The fine tree is private to a search. Dropping it also drops all
// narrow enclosures, including those built on an unsuccessful search.
struct Node<'a> {
    rect: Rect,
    patch: Patch<2>,
    coarse: Option<&'a [Tile; 2]>,
    axis: usize,
    size: f64,
    center: OnceCell<Option<I3>>,
    children: OnceCell<Option<Box<[Node<'a>; 2]>>>,
}

impl<'a> Node<'a> {
    fn root(s: &'a Surface, rect: Rect) -> Option<Self> {
        match s {
            Surface::BSpline(_, n) => Self::tile(Tile::root(n)?),
            _ => Self::new(rect, s.enclose(rect), None),
        }
    }
    fn tile(t: &'a Tile) -> Option<Self> {
        Self::new(t.rect, t.patch, t.children.as_deref())
    }
    fn new(rect: Rect, patch: Patch<2>, coarse: Option<&'a [Tile; 2]>) -> Option<Self> {
        if !patch.proved || !patch.bounded() {
            return None;
        }
        let reach = [0, 1].map(|k| {
            (rect[k][1] - rect[k][0]) * patch.d[k].map(Iv::mag).into_iter().fold(0., f64::max)
        });
        let axis = usize::from(reach[1] > reach[0]);
        let size = patch
            .at
            .map(|x| x.hi() - x.lo())
            .into_iter()
            .fold(0., f64::max)
            .min(reach[axis]);
        Some(Self {
            rect,
            patch,
            coarse,
            axis,
            size,
            center: OnceCell::new(),
            children: OnceCell::new(),
        })
    }
    fn split(&self, s: &Surface) -> Option<&[Self; 2]> {
        self.children
            .get_or_init(|| {
                if let Some([a, b]) = self.coarse {
                    return Some(Box::new([Self::tile(a)?, Self::tile(b)?]));
                }
                let [a, b] = halves(self.rect, self.axis)?;
                let child = |rect| Self::new(rect, s.enclose(rect), None);
                Some(Box::new([child(a)?, child(b)?]))
            })
            .as_deref()
    }
    fn middle(&self, s: &Surface) -> Option<I3> {
        *self.center.get_or_init(|| {
            let mid = self.rect.map(|[l, h]| l + 0.5 * (h - l));
            if let Surface::BSpline(_, n) = s {
                if let Some(at) = position(n, mid) {
                    return Some(at);
                }
            }
            let p = s.enclose(mid.map(|x| [x; 2]));
            (p.proved && p.bounded()).then_some(p.at)
        })
    }
}

// Project the centered mean-value equation onto normals of all six
// column pairs. Cross-sheet pairs separate skew strips that overlap in
// both tangent planes. The floating-point test merely chooses directions.
// Only the outward-rounded projection can discard a box.
fn separated(residual: I3, bx: Cell, j: [I3; 4]) -> bool {
    let delta = bx.map(|[l, h]| Iv::new(l, h) - Iv::point(l + 0.5 * (h - l)));
    let vectors = j.map(|v| v.map(Iv::mid));
    let hint = residual.map(Iv::mid);
    let spans = delta.map(Iv::mag);
    [(0, 1), (2, 3), (0, 2), (0, 3), (1, 2), (1, 3)]
        .iter()
        .any(|&(i, k)| {
            let normal = cross(vectors[i], vectors[k]);
            let mut margin = dot(normal, hint).abs();
            for l in 0..4 {
                if l != i && l != k {
                    margin -= dot(normal, vectors[l]).abs() * spans[l];
                }
            }
            if margin <= 0. {
                return false;
            }
            let n = c3(normal);
            !(0..4)
                .fold(dot3(n, residual), |s, k| s + dot3(n, j[k]) * delta[k])
                .has_zero()
        })
}

// A plane imposes one scalar height equation on A. Search only A's
// parameter tree. At a candidate minimum recover the two plane coordinates
// by the dual basis, then use the ordinary four-parameter graph proof.
fn plane(
    a: &Surface,
    b: &Surface,
    root: &Node,
    domain: Cell,
    shared: Box3,
    tol: f64,
) -> Option<Vec<V>> {
    let Surface::Plane(f) = b else { return None };
    let (x, y) = (c3(f.x), c3(f.y));
    let normal = cross3(x, y);
    let det = dot3(normal, normal);
    let dual = [cross3(y, normal), cross3(normal, x)].map(|v| v.map(|x| x / det));
    let mut stack = vec![(root, 0)];
    let mut seeds = Vec::new();
    let mut graphs = 0;
    for _ in 0..PAIRS {
        let Some((u, depth)) = stack.pop() else {
            return Some(seeds);
        };
        let p = u.patch;
        if (0..3).any(|k| p.at[k].hi() < shared.0[k] || p.at[k].lo() > shared.1[k])
            || !dot3(normal, p.d[1]).has_zero()
            || !dot3(normal, sub3(p.at, c3(f.o))).has_zero()
        {
            continue;
        }
        let center = sub3(u.middle(a)?, c3(f.o));
        let delta = u
            .rect
            .map(|[l, h]| Iv::new(l, h) - Iv::point(l + 0.5 * (h - l)));
        let project = |dir| (0..2).fold(dot3(dir, center), |s, k| s + dot3(dir, p.d[k]) * delta[k]);
        if !project(normal).has_zero() {
            continue;
        }
        if !dot3(normal, p.d[0]).has_zero() {
            graphs += 1;
            if graphs > GRAPHS {
                return None;
            }
            let [Some(w), Some(z)] = dual.map(|dir| project(dir).bounds()) else {
                return None;
            };
            let clip = |[l, h]: [f64; 2], [a, b]: [f64; 2]| {
                let clipped = [l.max(a), h.min(b)];
                (clipped[0] < clipped[1]).then_some(clipped)
            };
            let (w, z) = (clip(w, domain[2])?, clip(z, domain[3])?);
            let bx = [u.rect[0], u.rect[1], w, z];
            if let Some(pt) = graph(a, b, bx, domain, columns(p, b.enclose([w, z])), tol) {
                seeds.push(pt);
                continue;
            }
        }
        if depth >= DEPTH {
            return None;
        }
        stack.extend(u.split(a)?.iter().map(|s| (s, depth + 1)));
    }
    stack.is_empty().then_some(seeds)
}

pub(super) fn search(
    a: &Surface,
    b: &Surface,
    domain: Cell,
    shared: Box3,
    tol: f64,
) -> Option<Vec<V>> {
    let x = Node::root(a, [domain[0], domain[1]])?;
    if matches!(b, Surface::Plane(_)) {
        return plane(a, b, &x, domain, shared, tol);
    }
    let y = Node::root(b, [domain[2], domain[3]])?;
    let mut stack = vec![(&x, &y, 0)];
    let mut seeds = Vec::new();
    let mut graphs = 0;
    for _ in 0..PAIRS {
        let Some((u, v, depth)) = stack.pop() else {
            return Some(seeds);
        };
        if !possible(u.patch, v.patch, shared) {
            continue;
        }
        let bx = [u.rect[0], u.rect[1], v.rect[0], v.rect[1]];
        let j = columns(u.patch, v.patch);
        // With comparable parameter speeds, eight splits give about
        // four strips per parameter. Before that the normal bounds are
        // usually too wide to justify reading two additional points.
        if depth >= 8 && separated(sub3(u.middle(a)?, v.middle(b)?), bx, j) {
            continue;
        }
        // Delay Newton and its graph proof until roughly nine halvings
        // per coordinate. On graded nets early proposals often span too
        // many knots for the continuation window. This is scheduling only.
        if depth >= 36 {
            if graphs >= GRAPHS {
                return None;
            }
            graphs += 1;
            if let Some(p) = graph(a, b, bx, domain, j, tol) {
                seeds.push(p);
                continue;
            }
        }
        if depth >= DEPTH {
            return None;
        }
        if u.size >= v.size {
            stack.extend(u.split(a)?.iter().map(|s| (s, v, depth + 1)))
        } else {
            stack.extend(v.split(b)?.iter().map(|s| (u, s, depth + 1)))
        }
    }
    stack.is_empty().then_some(seeds)
}
