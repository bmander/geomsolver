//! Project the oriented product of the source skin with time. Keep the
//! boundary of the positive cells plus the initial solid. See
//! lean/SweepCoverage.lean for the signs and cancellation identities.
use crate::util::space::{cross, dot, sub};
use crate::{mesh::Mesh, trajectory::Motion, KernelError, V};
use std::collections::BTreeMap;

struct Triangle {
    vertices: [usize; 3],
    sign: i8,
}

/// A side is shared by two prisms, with opposite coefficients. Which
/// two tetrahedra meet it depends on the rank of the missing vertex.
struct Side {
    vertices: [usize; 2],
    left: [usize; 2],
    right: [usize; 2],
}

pub(super) struct Skin {
    triangles: Vec<Triangle>,
    sides: Vec<Side>,
}

impl Skin {
    pub(super) fn new(mesh: &Mesh) -> Result<Self, KernelError> {
        let mut triangles = Vec::new();
        let mut edges = BTreeMap::new();
        let mut sides = Vec::new();
        for t in &mesh.tris {
            let [i, j, k] = t.map(|x| x as usize);
            let sign = if (i > j) ^ (j > k) ^ (i > k) { -1 } else { 1 };
            let mut vertices = [i, j, k];
            vertices.sort_unstable();
            let [a, b, c] = vertices;
            let h = triangles.len() * 3;
            for (edge, pair, s) in [
                ([a, b], [h + 1, h + 2], sign),
                ([a, c], [h, h + 2], -sign),
                ([b, c], [h, h + 1], sign),
            ] {
                if let Some((other, dir)) = edges.remove(&edge) {
                    if dir == s {
                        return Err(KernelError::failed("inconsistent sweep skin orientation"));
                    }
                    let (left, right) = if s > 0 { (pair, other) } else { (other, pair) };
                    sides.push(Side {
                        vertices: edge,
                        left,
                        right,
                    });
                } else {
                    edges.insert(edge, (pair, s));
                }
            }
            triangles.push(Triangle { vertices, sign });
        }
        if !edges.is_empty() || triangles.is_empty() {
            return Err(KernelError::failed("open or empty sweep skin"));
        }
        Ok(Self { triangles, sides })
    }

    pub(super) fn project(
        &self,
        pts: &[V],
        poses: &[Motion],
        first: usize,
        last: usize,
        mut emit: impl FnMut(V, V, V, i8),
    ) {
        let mut old = vec![[0.; 3]; pts.len()];
        let mut new = old.clone();
        let mut cells = vec![0i8; self.triangles.len() * 3];
        let mut prior = vec![1i8; self.triangles.len()];
        let begin = first.saturating_sub(1);
        for (d, &x) in old.iter_mut().zip(pts) {
            *d = poses[begin].point(x)
        }
        for step in begin..last {
            for (d, &x) in new.iter_mut().zip(pts) {
                *d = poses[step + 1].point(x)
            }
            for ((tri, was), cell) in self
                .triangles
                .iter()
                .zip(&mut prior)
                .zip(cells.chunks_exact_mut(3))
            {
                let [a, b, c] = tri.vertices.map(|i| old[i]);
                let [x, y, z] = tri.vertices.map(|i| new[i]);
                // abcC, abBC (reversed), aABC. Moving the shared
                // vertex across the two fixed edges gives each sign.
                let s = tri.sign;
                let entering = |u, v, w| (dot(cross(u, v), w) * s as f64 > 0.) as i8;
                let p = entering(sub(b, a), sub(c, a), sub(z, c));
                let q = entering(sub(b, a), sub(z, y), sub(y, b));
                let r = entering(sub(y, x), sub(z, x), sub(x, a));
                if step >= first {
                    if *was != p {
                        emit(a, b, c, s * (*was - p))
                    }
                    if p != q {
                        emit(a, b, z, s * (p - q))
                    }
                    if q != r {
                        emit(a, y, z, s * (q - r))
                    }
                    if step + 2 == poses.len() && r != 0 {
                        emit(x, y, z, s)
                    }
                }
                cell.copy_from_slice(&[p, q, r]);
                *was = r;
            }
            if step >= first {
                for &Side {
                    vertices: [a, b],
                    left: [p, q],
                    right: [r, s],
                } in &self.sides
                {
                    let lo = cells[p] - cells[r];
                    let hi = cells[s] - cells[q];
                    if lo != 0 {
                        emit(old[a], old[b], new[b], lo)
                    }
                    if hi != 0 {
                        emit(old[a], new[a], new[b], hi)
                    }
                }
            }
            std::mem::swap(&mut old, &mut new);
        }
    }
}
