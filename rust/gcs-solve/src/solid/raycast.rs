//! Conservative ray culling over immutable primitive facets. Classification still uses the
//! original polygons and the same ray directions; the tree only skips impossible crossings.
use super::{slabs, Box3, Facet, Prim, SNAP};
use crate::plane;

#[derive(Clone, Debug)]
pub(crate) struct RayIndex {
    tree: slabs::Tree,
    /// The facets boxed in more than one piece.
    cut: Vec<bool>,
}

impl RayIndex {
    pub(crate) fn new(prim: &Prim) -> Self {
        let boxes: Vec<(Box3, f64)> = prim.facets.iter().map(|f| {
            let b = f.bbox();
            // The polygon test admits points a tolerance away from an edge. Its longest
            // edge is at most the box diagonal, which is less than twice its widest span.
            (b, 2.0 * b.side().max(1e-12) * SNAP)
        }).collect();
        let waste: Vec<f64> = prim.facets.iter().zip(&boxes).map(|(f, (b, _))| {
            slabs::waste(b, f.n, plane::norm(super::area_vector(&f.pts)) / 2.0)
        }).collect();
        let mut faces = Vec::with_capacity(boxes.len());
        let mut several = Vec::with_capacity(boxes.len());
        for (facet, (&(b, margin), count)) in boxes.iter().zip(slabs::pieces(&waste)).enumerate() {
            let whole = b.grown(margin);
            let facets = if count == 1 { vec![whole] } else {
                cut(&prim.facets[facet], &whole, margin, count, waste[facet])
            };
            several.push(facets.len() > 1);
            faces.extend(facets.into_iter().map(|b| (facet, b)));
        }
        Self { tree: slabs::Tree::new(faces), cut: several }
    }

    /// Visit every possible forward crossing, each facet once. None propagates an ambiguous polygon
    /// hit so the classifier can retry with its next deterministic ray direction.
    pub(crate) fn visit(&self, p: [f64; 3], d: [f64; 3],
                       f: &mut impl FnMut(usize) -> Option<()>) -> Option<()> {
        // (the facets met by a slab: a count of crossings may not have one twice)
        let mut met: Vec<usize> = Vec::new();
        self.tree.visit(p, d, 0.0, f64::INFINITY, |facet| {
            if self.cut[facet] {
                if met.contains(&facet) { return Some(()) }
                met.push(facet);
            }
            f(facet)
        })
    }
}

/// Facet `f`, whose box grown by `margin` is `whole` and holds `waste` beside it, boxed in about
/// `count` pieces, no box reaching past `whole`.
///
/// Wherever in `whole` the polygon test (`in_facet`) says anything but `Out`, some piece's box
/// holds the point, so a ray is answered as it is with the facet boxed whole.  That is the facet
/// and, about the line of each of its edges *past the edge's ends too*, a tolerance to either side,
/// where the test calls a ray ambiguous.  What a line has past an edge is boxed apart from the
/// facet: the short side of a long thin triangle, carried on along it, is far from its tip.
fn cut(f: &Facet, whole: &Box3, margin: f64, count: usize, waste: f64) -> Vec<Box3> {
    // the test reads the corners along the normal, so where they stand on the facet's plane
    let (w, nn) = (f.offset(), plane::dot(f.n, f.n));
    let flat = |v: [f64; 3], off: f64| -> [f64; 3] { std::array::from_fn(|k| v[k] - off / nn * f.n[k]) };
    let room = whole.grown(2.0 * margin);
    let mut edges = Vec::with_capacity(f.pts.len());
    let mut past = Vec::new();
    for (i, &a) in f.pts.iter().enumerate() {
        let b = f.pts[(i + 1) % f.pts.len()];
        let e: [f64; 3] = std::array::from_fn(|k| b[k] - a[k]);
        let along = flat(e, plane::dot(f.n, e));
        let (a, b) = (flat(a, plane::dot(f.n, a) - w), flat(b, plane::dot(f.n, b) - w));
        // a side of no length, or along the normal, or a corner off the plane: no line of it says
        // where the test is `Out`
        if !(plane::norm(along) > 0.5 * plane::norm(e) && room.holds(a)) { return vec![*whole] }
        edges.push([a, b]);
        let [from, to] = line_within(a, along, &room);
        past.extend([[from, a], [b, to]]);
    }
    let mut out = slabs::slabs(&edges, &room, count);
    for s in past {
        let of = Box3::of(s);
        let beside = slabs::waste(&of, f.n, 0.0);
        let count = (count as f64 * (beside / waste).sqrt()).ceil().clamp(1.0, count as f64);
        out.extend(slabs::slabs(&[s], &of, count as usize));
    }
    out.into_iter().filter_map(|b| {
        let b = b.grown(2.0 * margin);
        let b = Box3 {
            lo: std::array::from_fn(|k| b.lo[k].max(whole.lo[k])),
            hi: std::array::from_fn(|k| b.hi[k].min(whole.hi[k])),
        };
        (0..3).all(|k| b.lo[k] <= b.hi[k]).then_some(b)
    }).collect()
}

/// The ends of what the box holds of the line through its point `a` along `e`.
fn line_within(a: [f64; 3], e: [f64; 3], room: &Box3) -> [[f64; 3]; 2] {
    let (mut from, mut to) = (f64::NEG_INFINITY, f64::INFINITY);
    for k in (0..3).filter(|&k| e[k] != 0.0) {
        let (s, t) = ((room.lo[k] - a[k]) / e[k], (room.hi[k] - a[k]) / e[k]);
        from = from.max(s.min(t));
        to = to.min(s.max(t));
    }
    [from, to].map(|t| std::array::from_fn(|k| if e[k] == 0.0 { a[k] } else { a[k] + t * e[k] }))
}
