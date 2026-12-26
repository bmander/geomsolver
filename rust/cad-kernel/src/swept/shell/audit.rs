//! Whether the motion covers a finished sheet somewhere.
//!
//! The tracer starts from lines a unit apart, and a sheet that dives under
//! another between them, by a few micrometres over a millimetre or two, is
//! drawn whole: its trims close without the ones about the dip. A sheet is
//! therefore read inside its trims too. A point of it that some pose of the
//! tool holds is under the boundary, and between it and a neighbour that
//! none holds runs a trim that was missed.
use super::piece::{within, Arcs, Material};
use super::solve::{align, Leaf};
use crate::{
    query::Located,
    swept::{degree::Missed, member::Depth},
    util::space::*,
    V,
};

/// How far apart a sheet is read, as a part of the tool's size.
const APART: f64 = 0.02;

/// How many readings at least and at most along either side of a chart.
const COUNT: [f64; 2] = [4., 24.];

/// Where a leaf is covered by more than `deep`, each with a place beside it
/// that is not.
pub fn covered(m: &Material, arcs: &Arcs, leaf: &Leaf, source: &Located, deep: f64) -> Vec<Missed> {
    let flat: Vec<_> = leaf.piece.rings.iter().map(|r| m.flatten(arcs, r)).collect();
    let mut loops: Vec<Vec<V>> = flat.iter().map(|f| f.iter().map(|a| a.args).collect()).collect();
    align(m, &mut loops);
    let rings: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .zip(&flat)
        .map(|(l, f)| l.iter().zip(f).map(|(x, a)| leaf.plane(*x, a.world)).collect())
        .collect();
    let mut domain = [[f64::MAX, f64::MIN]; 2];
    for p in rings.iter().flatten() {
        for k in 0..2 {
            domain[k] = [domain[k][0].min(p[k]), domain[k][1].max(p[k])];
        }
    }
    let middle = domain.map(|[a, b]| 0.5 * (a + b));
    let tangents = leaf.tangents(middle);
    let step = APART * m.src.tool.size();
    let n = [0, 1].map(|k| {
        let length = norm(tangents[k]) * (domain[k][1] - domain[k][0]);
        (length / step).ceil().clamp(COUNT[0], COUNT[1]) as usize
    });
    let at = |i: usize, j: usize| {
        let f = [(i as f64 + 0.5) / n[0] as f64, (j as f64 + 0.5) / n[1] as f64];
        [0, 1].map(|k| domain[k][0] + f[k] * (domain[k][1] - domain[k][0]))
    };
    let mut depth = Depth::default();
    let mut read = |ab: [f64; 2]| {
        if rings.iter().filter(|r| within(ab, r)).count() % 2 == 0 {
            return None;
        }
        let p = leaf.point(ab);
        let near = flat.iter().flatten().min_by(|a, b| distance(a.world, p).total_cmp(&distance(b.world, p)))?;
        let found = depth.cover(source, m.src.path, [0., 1.], p, deep, near.args[2].clamp(0., 1.));
        Some((p, matches!(found, Ok(Some(_)))))
    };
    let mut seen = vec![None; n[0] * n[1]];
    for i in 0..n[0] {
        for j in 0..n[1] {
            seen[i * n[1] + j] = read(at(i, j));
        }
    }
    let mut out = vec![];
    for i in 0..n[0] {
        for j in 0..n[1] {
            let Some((p, true)) = seen[i * n[1] + j] else { continue };
            let [a, b] = leaf.tangents(at(i, j));
            let Some(normal) = normalised(cross(a, b)) else { continue };
            let beside = [(i.wrapping_sub(1), j), (i + 1, j), (i, j.wrapping_sub(1)), (i, j + 1)];
            let clear = beside.into_iter().filter(|x| x.0 < n[0] && x.1 < n[1]).filter_map(|x| match seen[x.0 * n[1] + x.1] {
                Some((q, false)) => Some(q),
                _ => None,
            });
            let clear: Vec<V> = clear.collect();
            out.push(Missed { under: p, clear, normal });
        }
    }
    out
}
