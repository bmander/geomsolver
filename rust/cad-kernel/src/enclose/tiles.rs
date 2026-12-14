//! A coarse parameter hierarchy for repeated searches of a polynomial net.
//! The hull of the children encloses the parent, so the large rectangles
//! never need separate scans. Only this bounded, immutable part is shared.
use super::{Net, Patch};

pub(crate) type Rect = [[f64; 2]; 2];
pub(crate) struct Tile {
    pub rect: Rect,
    pub patch: Patch<2>,
    pub children: Option<Box<[Tile; 2]>>,
}

pub(crate) fn halves(rect: Rect, k: usize) -> Option<[Rect; 2]> {
    let [l, h] = rect[k];
    let m = l + 0.5 * (h - l);
    if !(l < m && m < h) {
        return None;
    }
    Some([[l, m], [m, h]].map(|side| {
        let mut child = rect;
        child[k] = side;
        child
    }))
}

impl Tile {
    pub fn root(n: &Net) -> Option<&Self> {
        n.kept()
            .tiles
            .get(|| {
                let mut remaining = 16384;
                if n.weights.is_some() {
                    return None;
                }
                Self::build(n, n.domain(), 0, &mut remaining).map(Box::new)
            })
            .as_deref()
    }

    fn build(n: &Net, rect: Rect, depth: usize, left: &mut usize) -> Option<Self> {
        if depth > 48 || *left == 0 {
            return None;
        }
        *left -= 1;
        // Positive-width spans meeting the rectangle's interior. The
        // caller requires C1, so their limits cover the closed ends too.
        let [[i, j], [k, l]] = [(&n.uknots, rect[0]), (&n.vknots, rect[1])].map(|(kn, [a, b])| {
            [
                kn.partition_point(|&v| v <= a) - 1,
                kn.partition_point(|&v| v < b) - 1,
            ]
        });
        let spans = [j - i, l - k];
        let axis = usize::from(spans[1] > spans[0]);
        if spans[axis] < 48 {
            let patch = n.hulled([i - n.du, j], [k - n.dv, l], false, false);
            return patch.bounded().then_some(Self {
                rect,
                patch,
                children: None,
            });
        }
        let [a, b] = halves(rect, axis)?;
        let children = Box::new([
            Self::build(n, a, depth + 1, left)?,
            Self::build(n, b, depth + 1, left)?,
        ]);
        let patch = children[0].patch.hull(children[1].patch);
        Some(Self {
            rect,
            patch,
            children: Some(children),
        })
    }
}

// Position only, as in Net::restricted on a singleton rectangle. Every
// output pole would be identical. Read just one, with the same rounding
// bound, and avoid constructing either difference net.
pub(crate) fn position(n: &Net, [u, v]: [f64; 2]) -> Option<super::I3> {
    use super::{grown, rounding, span, BEZIER};
    use crate::nurbs::blossom;
    if n.du >= BEZIER || n.dv >= BEZIER || n.weights.is_some() {
        return None;
    }
    let i = span(n.du, &n.uknots, n.poles.len(), u);
    let j = span(n.dv, &n.vknots, n.poles[0].len(), v);
    let mut rows = [[0.; 3]; BEZIER];
    let mut m = 0f64;
    for (out, row) in rows.iter_mut().zip(&n.poles[i - n.du..=i]) {
        let poles = &row[j - n.dv..=j];
        for x in poles.iter().flatten() {
            m = m.max(x.abs());
        }
        *out = blossom(&n.vknots, poles, j, n.dv, [v, v], 0);
    }
    let point = blossom(&n.uknots, &rows, i, n.du, [u, u], 0);
    let at = grown((point, point), rounding(n.du + n.dv, m));
    at.iter().all(|x| x.bounds().is_some()).then_some(at)
}
